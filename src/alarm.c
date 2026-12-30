/*
 * alarm.c —— 报警判定、状态机与平台下行处理
 *
 * 融合 01 离线基线（本板实测阈值 + 本地联动）与 03 平台框架（下行指令/应答/拨号）：
 *   app 线程 1s 调用 alarm_update(sensor_t*, alarm_state_t*)
 *   -> 生成 0x0200 报警标志/状态位 -> 蜂鸣器/风扇联动 + 报警电话；
 *   返回 1 时 main 立即上报 0x0200，无变化时每 10s 周期上报。
 *   net 线程收到平台下行 -> alarm_handle_downlink(msg_id, serial, body, body_len)
 *   -> 执行指令并回 0x0001 / 0x0019 应答。
 */

#include <stdio.h>
#include <string.h>
#include <pthread.h>

#include "alarm.h"
#include "output.h"
#include "proto.h"
#include "net.h"

/* 本板实测校准阈值（与 01 离线基线一致） */
#define FLAME_THRESHOLD_V    1.50f
#define GAS_THRESHOLD_V      1.50f
#define ALCOHOL_THRESHOLD_V  1.50f
#define LIGHT_LOW_V          0.25f
#define LIGHT_HIGH_V         1.20f
#define TEMP_HIGH_C          32.0f
#define TEMP_LOW_C           10.0f
#define CONFIRM_TICKS        2       /* 2s 防抖 */

#define DEFAULT_TEMP_UPPER   3200    /* 1/100 ℃，与基线 32.0℃ 一致 */
#define DEFAULT_TEMP_LOWER   1000    /* 1/100 ℃，与基线 10.0℃ 一致 */
/* 默认报警电话：平台无法配置 0x8813 时使用，运行中收到合法 0x8813 可覆盖 */
#define DEFAULT_ALARM_PHONE  "17798056168"

#define WORK_STATE_NONE      0
#define WORK_STATE_FATIGUE   1
#define WORK_STATE_OVERTIME  2

static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;
static alarm_state_t g_state;
static char g_phone[13];
static int  g_temp_upper = DEFAULT_TEMP_UPPER;
static int  g_temp_lower = DEFAULT_TEMP_LOWER;
static int  g_work_state = WORK_STATE_NONE;
static int  g_sample_door = 0;
static int  g_access_ok = 0;
static int  g_lock_state = 0;
static int  g_fan_manual_off = 0;
static int  g_dialing = 0;
static int  g_c_flame, g_c_gas, g_c_alcohol, g_c_light, g_c_temp;

/* 大端读 2 字节 */
static unsigned short rd16(const unsigned char *p)
{
    return (unsigned short)(((unsigned short)p[0] << 8) | p[1]);
}

/* 2 秒防抖：连续 2 次成立才置位，连续 2 次不成立才清零 */
static int debounce(int *cnt, int raw)
{
    if (raw) {
        if (*cnt < CONFIRM_TICKS) (*cnt)++;
    } else {
        if (*cnt > 0) (*cnt)--;
    }
    return (*cnt >= CONFIRM_TICKS);
}

/* 复位报警状态：清报警标志/状态位/计数器，电话恢复默认号码 */
void alarm_state_init(void)
{
    pthread_mutex_lock(&g_lock);
    memset(&g_state, 0, sizeof(g_state));
    memset(g_phone, 0, sizeof(g_phone));
    snprintf(g_phone, sizeof(g_phone), "%s", DEFAULT_ALARM_PHONE);
    g_temp_upper = DEFAULT_TEMP_UPPER;
    g_temp_lower = DEFAULT_TEMP_LOWER;
    g_work_state = WORK_STATE_NONE;
    g_sample_door = 0;
    g_access_ok = 0;
    g_lock_state = 0;
    g_fan_manual_off = 0;
    g_dialing = 0;
    g_c_flame = g_c_gas = g_c_alcohol = g_c_light = g_c_temp = 0;
    pthread_mutex_unlock(&g_lock);
}

/* 线程安全地取出报警状态快照 */
void alarm_get_state(alarm_state_t *out)
{
    if (!out) return;
    pthread_mutex_lock(&g_lock);
    *out = g_state;
    pthread_mutex_unlock(&g_lock);
}

/* 是否处于报警中：1=是 0=否 */
int alarm_is_active(void)
{
    int v;
    pthread_mutex_lock(&g_lock);
    v = g_state.alarm_active;
    pthread_mutex_unlock(&g_lock);
    return v;
}

/* 当前报警电话号码 */
const char *alarm_get_phone_number(void)
{
    return g_phone;
}

/* 当前温度上限（0.01℃） */
int alarm_get_temp_upper(void)
{
    int v;
    pthread_mutex_lock(&g_lock);
    v = g_temp_upper;
    pthread_mutex_unlock(&g_lock);
    return v;
}

/* 当前温度下限（0.01℃） */
int alarm_get_temp_lower(void)
{
    int v;
    pthread_mutex_lock(&g_lock);
    v = g_temp_lower;
    pthread_mutex_unlock(&g_lock);
    return v;
}

/* 当前作业状态：0=解除 1=疲劳 2=野外超时 */
int alarm_get_work_state(void)
{
    int v;
    pthread_mutex_lock(&g_lock);
    v = g_work_state;
    pthread_mutex_unlock(&g_lock);
    return v;
}

/* 每秒执行：判报警→联动蜂鸣器/风扇/拨号→状态变化返回 1 */
int alarm_update(const sensor_t *s, alarm_state_t *st)
{
    unsigned int alarm = 0, status = 0;
    int flame, gas, alcohol, light_ab, temp_alarm;
    int active, fan_should, changed;
    int up, low, work, door, access, manual_off, dialing;
    char phone[13];
    int need_dial = 0, need_hangup = 0;
    int t100;

    if (!s || !st) return 0;

    pthread_mutex_lock(&g_lock);
    up = g_temp_upper;
    low = g_temp_lower;
    work = g_work_state;
    door = g_sample_door;
    access = g_access_ok;
    manual_off = g_fan_manual_off;
    dialing = g_dialing;
    memcpy(phone, g_phone, sizeof(phone));
    pthread_mutex_unlock(&g_lock);

    flame    = debounce(&g_c_flame, s->flame >= FLAME_THRESHOLD_V);
    gas      = debounce(&g_c_gas, s->gas >= GAS_THRESHOLD_V);
    alcohol  = debounce(&g_c_alcohol, s->alcohol >= ALCOHOL_THRESHOLD_V);
    /* 全0表示 ADC 尚未成功采集，不判为光照过低 */
    light_ab = debounce(&g_c_light,
                        (s->light > 0.0f && s->light <= LIGHT_LOW_V) ||
                         s->light >= LIGHT_HIGH_V);
    t100 = (int)(s->temp * 100.0f + (s->temp >= 0 ? 0.5f : -0.5f));
    /* 温度全0表示 LM75A 尚未成功采集，不判低温 */
    temp_alarm = debounce(&g_c_temp,
                          (s->temp > 0.0f && t100 < low) || t100 > up);

    if (flame)
        alarm |= ALARM_FLAG_FLAME;
    if (gas)
        alarm |= ALARM_FLAG_GAS;
    if (alcohol)
        alarm |= ALARM_FLAG_ALCOHOL;
    if (light_ab)
        alarm |= ALARM_FLAG_LIGHT_ABNORM;
    if (temp_alarm)
        alarm |= ALARM_FLAG_TEMP_ABNORM;
    if (work != WORK_STATE_NONE)
        alarm |= ALARM_FLAG_FATIGUE;

    active = (alarm & ALARM_EVENT_MASK) ? 1 : 0;
    if (active)
        alarm |= ALARM_FLAG_BUZZER | ALARM_FLAG_LIGHT_FLASH;

    if (s->gps_ok) status |= STATUS_FLAG_LOCATED;
    if (door)      status |= STATUS_FLAG_SAMPLE_DOOR;
    if (access)    status |= STATUS_FLAG_ACCESS_OK;
    if (s->lat < 0) status |= STATUS_FLAG_SOUTH;
    if (s->lon < 0) status |= STATUS_FLAG_WEST;

    if (active && !alarm_is_active()) manual_off = 0; /* 新报警清手工关风扇标记 */
    if (!active) manual_off = 0;
    fan_should = (active && !manual_off);
    if (fan_should) {
        status |= STATUS_FLAG_FAN | STATUS_FLAG_RELAY;
    }

    if (active) {
        if (!dialing && phone[0]) need_dial = 1;
    } else {
        if (dialing) need_hangup = 1;
    }

    pthread_mutex_lock(&g_lock);
    changed = (g_state.alarm_active != active) ||
              (g_state.alarm_flags != alarm) ||
              (g_state.status_flags != status);
    g_state.alarm_flags = alarm;
    g_state.status_flags = status;
    g_state.alarm_active = active;
    g_state.fan_on = fan_should;
    g_state.buzzer_on = active;
    g_fan_manual_off = manual_off;
    if (need_dial)   g_dialing = 1;
    if (need_hangup) g_dialing = 0;
    *st = g_state;
    pthread_mutex_unlock(&g_lock);

    buzzer_set(active);
    fan_set(fan_should);
    if (need_dial)   dial_alarm_phone(phone);
    if (need_hangup) hangup_phone();

    if (changed) {
        notify_log("[报警] %s，报警标志=0x%08x，风扇=%s，蜂鸣器=%s",
                   active ? "触发" : "解除", alarm,
                   fan_should ? "开" : "关", active ? "响" : "停");
        if (active) {
            /* 明确列出触发源，便于排查“未知原因报警” */
            notify_log("[报警源] 火焰=%.2fV(%s) 气体=%.2fV(%s) 酒精=%.2fV(%s) "
                       "光照=%.2fV(%s) 温度=%.1f℃(%s) 作业状态=%d(%s)",
                       (double)s->flame, flame ? "超限" : "正常",
                       (double)s->gas, gas ? "超限" : "正常",
                       (double)s->alcohol, alcohol ? "超限" : "正常",
                       (double)s->light, light_ab ? "异常" : "正常",
                       (double)s->temp, temp_alarm ? "越界" : "正常",
                       work, work ? "异常" : "正常");
        }
    }
    return changed;
}

/* 回平台 0x0001/0x0019 应答 */
static void send_ack(unsigned short ack_serial, unsigned short ack_id,
                     unsigned char result)
{
    unsigned char frame[PROTO_MAX_FRAME];
    int up, low, len;

    up = alarm_get_temp_upper();
    low = alarm_get_temp_lower();
    net_tx_lock();
    len = proto_build_ack(ack_serial, ack_id, result, up, low,
                          frame, (int)sizeof(frame));
    if (len > 0)
        net_send_data(frame, len);
    net_tx_unlock();
}

/* 平台下行处理 */
void alarm_handle_downlink(unsigned short msg_id, unsigned short serial,
                           const unsigned char *body, int body_len)
{
    int on, result, nock, changed;
    int up, low;

    switch (msg_id) {
    case 0x8001:
        if (body && body_len >= 5 && g_log_verbose) {
            notify_log("[state] 0x8001 平台应答: 流水号=%u ID=0x%04X 结果=%u",
                       (unsigned int)rd16(body), (unsigned int)rd16(body + 2), body[4]);
        }
        break;

    case 0x8811:   /* 样品箱门开报警 */
        if (!body || body_len < 1) break;
        on = body[0] ? 1 : 0;
        pthread_mutex_lock(&g_lock);
        changed = (g_sample_door != on);
        g_sample_door = on;
        pthread_mutex_unlock(&g_lock);
        /* 平台会周期性重发同一状态，仅在状态变化时打印，避免刷屏 */
        if (changed || g_log_verbose)
            notify_log("[state] 0x8811 样品箱门报警: %s", on ? "开报警" : "解除");
        send_ack(serial, 0x8811, 0);
        break;

    case 0x8812:   /* 风扇开关
                    * 标准带校验帧（文档/模拟平台）：body 1=开 0=关（兼容 ASCII '0'/'1'）
                    * 真实平台无校验帧：页面“关闭风扇”按钮下发 body=0x01，语义相反：1=关 0=开 */
        if (!body || body_len < 1) break;
        nock = proto_last_frame_nock();
        if (nock)
            on = body[0] ? 0 : 1;
        else
            on = (body[0] == '0') ? 0 : (body[0] ? 1 : 0);
        pthread_mutex_lock(&g_lock);
        g_fan_manual_off = on ? 0 : 1;
        g_state.fan_on = on;
        if (on) g_state.status_flags |= (STATUS_FLAG_FAN | STATUS_FLAG_RELAY);
        else    g_state.status_flags &= ~(STATUS_FLAG_FAN | STATUS_FLAG_RELAY);
        pthread_mutex_unlock(&g_lock);
        fan_set(on);
        notify_log("[state] 0x8812 风扇: %s%s", on ? "开" : "关",
                   nock ? "（平台无校验帧，1=关）" : "");
        send_ack(serial, 0x8812, 0);
        break;

    case 0x8813:   /* 电话号码 BYTE[12] ASCII 数字，不足补 00 */
        if (!body || body_len < 1) break;
        {
            char num[13];
            char hex[64];
            int k = 0, j, pos = 0, valid = 1;

            memset(num, 0, sizeof(num));
            memset(hex, 0, sizeof(hex));
            for (j = 0; j < body_len && j < 12; j++) {
                unsigned char c = body[j];
                if (c == 0) break;
                if (c < '0' || c > '9') valid = 0;
                else if (k < 12) num[k++] = (char)c;
                if (pos < (int)sizeof(hex) - 4)
                    pos += snprintf(hex + pos, sizeof(hex) - (size_t)pos, "%02X ", c);
            }
            if (!valid || k == 0) {
                /* 非文档格式（如平台下发的乱码/非 ASCII），不覆盖已有号码，避免拨出错误号码 */
                notify_log("[state] 0x8813 报警电话数据非 ASCII 数字，已忽略（原值 HEX: %s）", hex);
                send_ack(serial, 0x8813, 1);
                break;
            }
            pthread_mutex_lock(&g_lock);
            memset(g_phone, 0, sizeof(g_phone));
            memcpy(g_phone, num, (size_t)k);
            pthread_mutex_unlock(&g_lock);
            notify_log("[state] 0x8813 报警电话: %s", num);
            send_ack(serial, 0x8813, 0);
        }
        break;

    case 0x8816:   /* 准入认证应答 */
        if (!body || body_len < 1) break;
        on = body[0] ? 1 : 0;
        pthread_mutex_lock(&g_lock);
        g_access_ok = on;
        pthread_mutex_unlock(&g_lock);
        send_ack(serial, 0x8816, 0);
        break;

    case 0x8817:   /* 解锁/锁车 */
        if (!body || body_len < 1) break;
        on = body[0] ? 1 : 0;
        pthread_mutex_lock(&g_lock);
        g_lock_state = on;
        pthread_mutex_unlock(&g_lock);
        send_ack(serial, 0x8817, 0);
        break;

    case 0x8818:   /* 疲劳/野外超时作业状态：文档 0=解除 1=疲劳驾驶 2=野外超时作业 */
        if (!body || body_len < 1) break;
        on = (int)body[0];
        if (on > 2) {
            /* 实测真实平台会下发 16/30/5 等非文档值，不能当作业异常，否则会误触发持续报警 */
            notify_log("[state] 0x8818 作业状态原始值 %d(0x%02X) 非文档定义(0/1/2)，按解除处理",
                       on, (unsigned int)body[0]);
            on = 0;
        } else {
            notify_log("[state] 0x8818 作业状态: %d（%s）", on,
                       on == 0 ? "解除" : (on == 1 ? "疲劳驾驶" : "野外超时作业"));
        }
        pthread_mutex_lock(&g_lock);
        g_work_state = on;
        pthread_mutex_unlock(&g_lock);
        send_ack(serial, 0x8818, 0);
        break;

    case 0x8819:   /* 温度阈值设置 */
        if (!body || body_len < 4) break;
        up = (int)(int16_t)rd16(body);
        low = (int)(int16_t)rd16(body + 2);
        if (up <= low) {
            result = 1;
        } else {
            pthread_mutex_lock(&g_lock);
            g_temp_upper = up;
            g_temp_lower = low;
            pthread_mutex_unlock(&g_lock);
            result = 0;
        }
        notify_log("[state] 0x8819 温度阈值: 上限 %.2f℃ 下限 %.2f℃ -> %s",
                   up / 100.0, low / 100.0, result == 0 ? "成功" : "失败");
        send_ack(serial, 0x8819, (unsigned char)result);
        break;

    default:
        notify_log("[state] 未处理的下行消息 0x%04X (%d bytes)", msg_id, body_len);
        break;
    }
}
