/*
 * hmi.c —— 本地人机交互：ZLG72128 矩阵键盘 + LED 数码管
 *
 * 硬件（本板实测）：
 *   驱动    : key-zlg72128.ko（SW8=A8/A9）
 *   按键    : input 子系统，设备名 "i2cKEY"，读 /dev/input/eventX
 *   数码管  : /dev/zlg72128-0，通过 ioctl 写 8 位段码
 *             - ZLG72128_DIGITRON_DISPBUF_SET：一次写 8 个段码（本工程驱动已补）
 *             - 若旧驱动不支持，则回退到 RESET + DISP_NUM 逐位追加
 *
 * 功能（需求 FR-06）：
 *   - 数字键 1~9、0 直接选择 01~10 项（1=火焰、2=可燃气体、3=酒精、4=光照、
 *     5=温度、6=GPS、7=网络、8=风扇、9=蜂鸣器、0=报警）；* 前翻、# 后翻仍保留；
 *     数码管显示“项目编号-数值”，控制台同步打印中文类型和值；
 *   - 启动显示第 01 项；10 秒无按键后进入缺省轮播，每项显示 3 秒；
 *   - 轮播期间只刷新数码管，不打印控制台；
 *   - 任一按键退出轮播、恢复手动模式并重新计时 10 秒。
 */

#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <poll.h>
#include <sys/time.h>
#include <sys/ioctl.h>
#include <linux/input.h>

#include "hmi.h"

#define HMI_IDLE_TIMEOUT_MS   10000
#define HMI_SCROLL_MS         3000
#define HMI_REFRESH_MS        1000
#define HMI_POLL_MS           100
#define HMI_KEY_DEBOUNCE_MS   150

/* ZLG72128 驱动键码（来自 key-zlg72128 测试程序） */
#define HMI_KEY_PREV          0x04   /* 矩阵键盘 * ：前翻 */
#define HMI_KEY_NEXT          0x02   /* 矩阵键盘 # ：后翻 */

/* 数字键 1~9、0 直接选择 01~10 项（键码来自 zlg72128_key_test_auto.c 实测映射） */
static int key_to_item(unsigned int code)
{
    switch (code) {
    case 0xf7: return HMI_ITEM_FLAME;    /* 1 -> 01 火焰 */
    case 0xfb: return HMI_ITEM_GAS;      /* 2 -> 02 可燃气体 */
    case 0xfd: return HMI_ITEM_ALCOHOL;  /* 3 -> 03 酒精 */
    case 0x14: return HMI_ITEM_LIGHT;    /* 4 -> 04 光照 */
    case 0x13: return HMI_ITEM_TEMP;     /* 5 -> 05 温度 */
    case 0x12: return HMI_ITEM_GPS;      /* 6 -> 06 GPS */
    case 0x0c: return HMI_ITEM_NET;      /* 7 -> 07 网络 */
    case 0x0b: return HMI_ITEM_FAN;      /* 8 -> 08 风扇 */
    case 0x0a: return HMI_ITEM_BUZZER;   /* 9 -> 09 蜂鸣器 */
    case 0x03: return HMI_ITEM_ALARM;    /* 0 -> 10 报警 */
    default:   return -1;
    }
}

#define ZLG72128_DEV          "/dev/zlg72128-0"
#define ZLG72128_MAGIC        'F'
#define ZLG72128_DISP_NUM     _IOC(_IOC_WRITE, ZLG72128_MAGIC, 3, 0)
#define ZLG72128_DISPBUF_SET  _IOC(_IOC_WRITE, ZLG72128_MAGIC, 4, 0)
#define ZLG72128_DISP_RESET   _IOC(_IOC_WRITE, ZLG72128_MAGIC, 9, 0)

static int g_evt_fd = -1;
static int g_seg_fd = -1;
static int g_inited = 0;
static long long g_last_key_ms = 0;

/* 当前毫秒时间戳 */
static long long now_ms(void)
{
    struct timeval tv;

    gettimeofday(&tv, NULL);
    return (long long)tv.tv_sec * 1000LL + tv.tv_usec / 1000;
}

/* 在 /dev/input/event0..15 中按设备名查找 ZLG72128 键盘 */
static int find_zlg_keypad(char *path, size_t path_len)
{
    int i;

    for (i = 0; i < 16; i++) {
        char dev[64];
        char name[256];
        int fd;

        snprintf(dev, sizeof(dev), "/dev/input/event%d", i);
        fd = open(dev, O_RDONLY | O_NONBLOCK);
        if (fd < 0)
            continue;
        memset(name, 0, sizeof(name));
        if (ioctl(fd, EVIOCGNAME(sizeof(name)), name) >= 0) {
            if (strstr(name, "i2cKEY") != NULL ||
                strstr(name, "zlg72128") != NULL ||
                strstr(name, "ZLG72128") != NULL) {
                if (path != NULL && path_len > 0)
                    snprintf(path, path_len, "%s", dev);
                return fd;
            }
        }
        close(fd);
    }
    return -1;
}

/* 打开按键(event)与数码管设备 */
int hmi_init(void)
{
    char path[64];

    if (g_inited) {
        if (g_evt_fd >= 0 || g_seg_fd >= 0)
            return 0;
        return -1;
    }

    path[0] = '\0';
    g_evt_fd = find_zlg_keypad(path, sizeof(path));
    if (g_evt_fd >= 0) {
        printf("[人机交互] 按键设备: %s（i2cKEY）\n", path);
    } else {
        fprintf(stderr, "[人机交互] 未找到 ZLG72128 按键设备（请确认已 insmod key-zlg72128.ko）\n");
    }

    g_seg_fd = open(ZLG72128_DEV, O_RDWR);
    if (g_seg_fd >= 0) {
        printf("[人机交互] 数码管设备: %s\n", ZLG72128_DEV);
        ioctl(g_seg_fd, ZLG72128_DISP_RESET, 0);
    } else {
        fprintf(stderr, "[人机交互] 打开 %s 失败：%s\n",
                ZLG72128_DEV, strerror(errno));
    }

    g_inited = 1;
    g_last_key_ms = now_ms();

    if (g_evt_fd < 0 && g_seg_fd < 0)
        return -1;
    return 0;
}

/* 单个字符 -> 7 段码（共阴数码管段码与课件一致） */
static unsigned char seg_code(char c)
{
    switch (c) {
    case '0': return 0x3f;
    case '1': return 0x06;
    case '2': return 0x5b;
    case '3': return 0x4f;
    case '4': return 0x66;
    case '5': return 0x6d;
    case '6': return 0x7d;
    case '7': return 0x07;
    case '8': return 0x7f;
    case '9': return 0x6f;
    case '-': return 0x40;
    case ' ': return 0x00;
    default:  return 0x00;
    }
}

/*
 * 把最多 8 位字符转成 8 字节段码并写数码管。
 * '.' 不占独立位，而是把前一位段码或上 0x80 小数点；剩余位补空白。
 */
/* 把最多 8 位字符显示到数码管 */
static void zlg72128_display_text(const char *text)
{
    unsigned char segs[8];
    int i, out = 0;

    if (g_seg_fd < 0 || text == NULL)
        return;

    memset(segs, 0, sizeof(segs));
    for (i = 0; text[i] != '\0' && out < 8; i++) {
        char c = text[i];
        if (c == '.') {
            if (out > 0)
                segs[out - 1] |= 0x80;
            continue;
        }
        segs[out++] = seg_code(c);
    }

    if (ioctl(g_seg_fd, ZLG72128_DISPBUF_SET, segs) == 0)
        return;

    /* 兼容未实现 DISPBUF_SET 的旧驱动：清屏后逐位追加 */
    ioctl(g_seg_fd, ZLG72128_DISP_RESET, 0);
    for (i = 0; i < out; i++)
        ioctl(g_seg_fd, ZLG72128_DISP_NUM, segs[i]);
}

/* 重置 10 秒无按键计时 */
void hmi_reset_idle_timer(void)
{
    g_last_key_ms = now_ms();
}

/* 数码管显示一项并（可选）控制台打印类型和值 */
void hmi_show_item(hmi_item_t item, int force_console)
{
    sensor_t s;
    alarm_state_t st;
    char disp[16];
    char text[12];
    char con[256];
    size_t len;
    int id;

    memset(&s, 0, sizeof(s));
    memset(&st, 0, sizeof(st));
    memset(disp, 0, sizeof(disp));
    memset(text, 0, sizeof(text));
    memset(con, 0, sizeof(con));

    if ((int)item < 0 || (int)item >= (int)HMI_ITEM_COUNT)
        item = HMI_ITEM_FLAME;

    sensors_get_snapshot(&s);
    alarm_get_state(&st);

    id = (int)item + 1;

    switch (item) {
    case HMI_ITEM_FLAME:
        snprintf(text, sizeof(text), "%02d-%.2f", id, s.flame);
        snprintf(con, sizeof(con), "火焰: %.2f V", s.flame);
        break;
    case HMI_ITEM_GAS:
        snprintf(text, sizeof(text), "%02d-%.2f", id, s.gas);
        snprintf(con, sizeof(con), "可燃气体: %.2f V", s.gas);
        break;
    case HMI_ITEM_ALCOHOL:
        snprintf(text, sizeof(text), "%02d-%.2f", id, s.alcohol);
        snprintf(con, sizeof(con), "酒精: %.2f V", s.alcohol);
        break;
    case HMI_ITEM_LIGHT:
        snprintf(text, sizeof(text), "%02d-%.2f", id, s.light);
        snprintf(con, sizeof(con), "光照: %.2f V", s.light);
        break;
    case HMI_ITEM_TEMP:
        snprintf(text, sizeof(text), "%02d-%.1f", id, s.temp);
        snprintf(con, sizeof(con), "温度: %.2f ℃", s.temp);
        break;
    case HMI_ITEM_GPS:
        snprintf(text, sizeof(text), "%02d-%d", id, s.gps_ok ? 1 : 0);
        snprintf(con, sizeof(con), "GPS: %s", s.gps_ok ? "已定位" : "未定位");
        break;
    case HMI_ITEM_NET:
        snprintf(text, sizeof(text), "%02d-%d", id, s.net_ok ? 1 : 0);
        snprintf(con, sizeof(con), "网络: %s", s.net_ok ? "在线" : "离线");
        break;
    case HMI_ITEM_FAN:
        snprintf(text, sizeof(text), "%02d-%d", id, st.fan_on ? 1 : 0);
        snprintf(con, sizeof(con), "风扇: %s", st.fan_on ? "运行" : "停止");
        break;
    case HMI_ITEM_BUZZER:
        snprintf(text, sizeof(text), "%02d-%d", id, st.buzzer_on ? 1 : 0);
        snprintf(con, sizeof(con), "蜂鸣器: %s", st.buzzer_on ? "响" : "停");
        break;
    case HMI_ITEM_ALARM:
        snprintf(text, sizeof(text), "%02d-%d", id, st.alarm_active ? 1 : 0);
        snprintf(con, sizeof(con), "报警: %s，报警标志=0x%08x，状态位=0x%08x",
                 st.alarm_active ? "报警中" : "正常",
                 st.alarm_flags, st.status_flags);
        break;
    default:
        snprintf(text, sizeof(text), "%02d-0", id);
        snprintf(con, sizeof(con), "未知项");
        break;
    }

    /* 数码管固定 8 位，左对齐，不足补空白 */
    len = strlen(text);
    if (len > 8)
        len = 8;
    memcpy(disp, text, len);
    while (len < 8)
        disp[len++] = ' ';
    disp[8] = '\0';

    zlg72128_display_text(disp);

    if (force_console) {
        printf("[人机交互] %02d %s\n", id, con);
        fflush(stdout);
    }
}

/* 处理一次按键：数字键直选、* 前翻、# 后翻 */
static void handle_key(unsigned int code, int *cur, int *auto_mode,
                       long long *last_key_ms, long long *last_refresh_ms,
                       long long *last_event_ms, unsigned int *last_code)
{
    long long now = now_ms();

    if (code == *last_code &&
        now - *last_event_ms < HMI_KEY_DEBOUNCE_MS)
        return;

    *last_code = code;
    *last_event_ms = now;
    *last_key_ms = now;
    g_last_key_ms = now;
    *auto_mode = 0;

    if (code == HMI_KEY_PREV) {
        *cur = (*cur + HMI_ITEM_COUNT - 1) % HMI_ITEM_COUNT;
        hmi_show_item((hmi_item_t)(*cur), 1);
        *last_refresh_ms = now;
    } else if (code == HMI_KEY_NEXT) {
        *cur = (*cur + 1) % HMI_ITEM_COUNT;
        hmi_show_item((hmi_item_t)(*cur), 1);
        *last_refresh_ms = now;
    } else if (key_to_item(code) >= 0) {
        /* 数字键：直接跳到对应项并打印一次 */
        *cur = key_to_item(code);
        hmi_show_item((hmi_item_t)(*cur), 1);
        *last_refresh_ms = now;
    } else {
        /* 其它键：退出轮播并重置 10 秒计时，不翻页、不打印 */
        hmi_show_item((hmi_item_t)(*cur), 0);
        *last_refresh_ms = now;
    }
}

/* 键盘扫描线程：按键处理 + 10 秒自动轮播（3 秒一项） */
void hmi_key_scan_thread(void)
{
    int cur = HMI_ITEM_FLAME;
    int auto_mode = 0;
    long long last_key_ms;
    long long last_scroll_ms;
    long long last_refresh_ms;
    long long last_event_ms = 0;
    unsigned int last_code = 0;
    struct pollfd pfd;
    struct input_event ev;
    ssize_t n;

    if (hmi_init() != 0)
        fprintf(stderr, "[人机交互] 按键/数码管设备不可用，仍按缺省流程运行\n");

    last_refresh_ms = now_ms();
    last_key_ms = last_refresh_ms;
    g_last_key_ms = last_refresh_ms;
    last_scroll_ms = last_refresh_ms;

    /* 启动先显示第 01 项，10 秒无按键后进入缺省轮播 */
    hmi_show_item((hmi_item_t)cur, 0);

    while (1) {
        int ready = 0;

        pfd.fd = g_evt_fd;
        pfd.events = POLLIN;
        pfd.revents = 0;

        if (pfd.fd >= 0) {
            ready = poll(&pfd, 1, HMI_POLL_MS);
            if (ready < 0 && errno == EINTR)
                ready = 0;
        } else {
            usleep(HMI_POLL_MS * 1000);
        }

        if (ready > 0 && (pfd.revents & POLLIN) && g_evt_fd >= 0) {
            while ((n = read(g_evt_fd, &ev, sizeof(ev))) == sizeof(ev)) {
                if (ev.type != EV_KEY || ev.value != 1)
                    continue;
                handle_key(ev.code, &cur, &auto_mode, &last_key_ms,
                           &last_refresh_ms, &last_event_ms, &last_code);
            }
        }

        {
            long long now = now_ms();

            if (!auto_mode) {
                if (now - last_key_ms >= HMI_IDLE_TIMEOUT_MS) {
                    /* 进入缺省轮播：不打印，避免与命令行/报警输出冲突 */
                    auto_mode = 1;
                    cur = HMI_ITEM_FLAME;
                    last_scroll_ms = now;
                    last_refresh_ms = now;
                    hmi_show_item((hmi_item_t)cur, 0);
                } else if (now - last_refresh_ms >= HMI_REFRESH_MS) {
                    hmi_show_item((hmi_item_t)cur, 0);
                    last_refresh_ms = now;
                }
            } else {
                if (now - last_scroll_ms >= HMI_SCROLL_MS) {
                    cur = (cur + 1) % HMI_ITEM_COUNT;
                    last_scroll_ms = now;
                    last_refresh_ms = now;
                    hmi_show_item((hmi_item_t)cur, 0);
                } else if (now - last_refresh_ms >= HMI_REFRESH_MS) {
                    hmi_show_item((hmi_item_t)cur, 0);
                    last_refresh_ms = now;
                }
            }
        }
    }
}
