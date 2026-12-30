/*
 * protocol.c —— 车载定位数据协议 V2.1 编解码
 *
 * 帧结构：7E | 消息头(22B) | 消息体(n) | 校验码(1B) | 7E
 *   - 校验码：从消息ID起逐字节异或至校验码前一字节（首尾 7E 不参与）
 *   - 转义：7E -> 7D 02、7D -> 7D 01
 *   - 0x0200 时间：按平台实测规则填 UTC（北京时间 -8），平台入库自动 +8 显示
 */

#include <stdio.h>
#include <string.h>
#include <time.h>

#include "proto.h"

#define FRAME_HEAD   0x7E
#define ESCAPE_FLAG  0x7D
#define ESCAPE_7E    0x02
#define ESCAPE_7D    0x01
#define HEAD_LEN     22

static unsigned short g_serial = 0;
/* 最近一次成功解析的帧是否来自“无校验”兜底解析（真实平台下发帧） */
static int g_last_nock = 0;

/* 十进制数转两位 BCD */
static unsigned char bcd(int v)
{
    v %= 100;
    if (v < 0) v += 100;
    return (unsigned char)(((v / 10) << 4) | (v % 10));
}

/* 大端写 4 字节 */
static void put_u32(unsigned char *p, unsigned int v)
{
    p[0] = (unsigned char)((v >> 24) & 0xff);
    p[1] = (unsigned char)((v >> 16) & 0xff);
    p[2] = (unsigned char)((v >> 8) & 0xff);
    p[3] = (unsigned char)(v & 0xff);
}

/* 大端写 2 字节 */
static void put_u16(unsigned char *p, unsigned int v)
{
    p[0] = (unsigned char)((v >> 8) & 0xff);
    p[1] = (unsigned char)(v & 0xff);
}

/* 大端读 2 字节 */
static unsigned int rd16(const unsigned char *p)
{
    return (unsigned int)(((unsigned int)p[0] << 8) | p[1]);
}

/* 把 TERMINAL_PHONE_STR 转成 6 字节 BCD */
static int terminal_bcd(unsigned char out[6])
{
    const char *s = TERMINAL_PHONE_STR;
    int i, a, b;

    if (strlen(s) != 12)
        return -1;
    for (i = 0; i < 6; i++) {
        a = s[i * 2]     - '0';
        b = s[i * 2 + 1] - '0';
        if (a < 0 || a > 9 || b < 0 || b > 9)
            return -1;
        out[i] = (unsigned char)((a << 4) | b);
    }
    return 0;
}

/* 组装消息头（22B，不含首尾 7E） */
static void build_header(unsigned char *hdr, unsigned short msg_id,
                         int body_len, unsigned short serial)
{
    unsigned char phone[6];

    memset(phone, 0, sizeof(phone));
    terminal_bcd(phone);

    put_u16(hdr + 0, (unsigned int)msg_id);
    put_u16(hdr + 2, (unsigned int)(body_len & 0x03ff)); /* 低10位为消息体长度 */
    memcpy(hdr + 4, phone, 6);      /* 终端手机号 BCD[6] */
    memcpy(hdr + 10, phone, 6);     /* 终端 ID BCD[6] */
    put_u16(hdr + 16, (unsigned int)serial);
    hdr[18] = 0; hdr[19] = 0;       /* 消息总包数 */
    hdr[20] = 0; hdr[21] = 0;       /* 包序号 */
}

/* 对 header+body 计算异或校验、转义并输出完整 7E 帧 */
static int finish_frame(unsigned short msg_id,
                        const unsigned char *body, int body_len,
                        unsigned char *out, int out_size)
{
    unsigned char raw[PROTO_MAX_FRAME];
    int raw_len, i, j, need;
    unsigned char chk = 0;

    if (body_len < 0 || HEAD_LEN + body_len + 3 > (int)sizeof(raw))
        return -1;

    g_serial++;
    build_header(raw, msg_id, body_len, g_serial);
    if (body_len > 0)
        memcpy(raw + HEAD_LEN, body, (size_t)body_len);

    raw_len = HEAD_LEN + body_len;
    for (i = 0; i < raw_len; i++)
        chk ^= raw[i];
    raw[raw_len++] = chk;

    /* 最坏情况：raw 内每个字节都需要转义 */
    need = 2 + raw_len * 2;
    if (need > out_size || need > PROTO_MAX_FRAME)
        return -1;

    out[0] = FRAME_HEAD;
    for (i = 0, j = 1; i < raw_len; i++) {
        if (raw[i] == FRAME_HEAD) {
            out[j++] = ESCAPE_FLAG;
            out[j++] = ESCAPE_7E;
        } else if (raw[i] == ESCAPE_FLAG) {
            out[j++] = ESCAPE_FLAG;
            out[j++] = ESCAPE_7D;
        } else {
            out[j++] = raw[i];
        }
    }
    out[j++] = FRAME_HEAD;
    return j;
}

/* 某年某月的天数（时间减 8 小时跨天用） */
static int days_in_month(int y, int m)
{
    static const int dm[] = {31,28,31,30,31,30,31,31,30,31,30,31};
    if (m < 1 || m > 12) return 30;
    if (m == 2 && ((y % 4 == 0 && y % 100 != 0) || (y % 400 == 0)))
        return 29;
    return dm[m - 1];
}

/*
 * 计算 0x0200 时间字段（UTC BCD6 = YYMMDDhhmmss）
 * 优先级：uppath 回放(北京时间减8h) > GPS UTC 日期/时间 > 系统当前 UTC 时间
 */
/* 生成 UTC 时间 BCD[6]：uppath 回放 > GPS 时间 > 系统时间 */
static void make_utc_bcd6(const sensor_t *s, unsigned char bcd6[6])
{
    int y = 2026, m = 12, d = 26, hh = 0, mm = 0, ss = 0;
    long date;
    long t;

    if (s != NULL && s->time_override) {
        /* uppath 文件时间是北京时间，减 8 小时转 UTC */
        y = s->year; m = s->month; d = s->day;
        hh = s->hour - 8;
        while (hh < 0) {
            hh += 24;
            d--;
            if (d < 1) {
                m--;
                if (m < 1) { m = 12; y--; }
                d = days_in_month(y, m);
            }
        }
        mm = s->minute;
        ss = s->second;
    } else if (s != NULL && s->gps_date_yymmdd > 0 && s->gps_time_hhmmss > 0) {
        /* GPRMC 日期 YYMMDD + GPGGA UTC 时间 HHMMSS.sss */
        date = s->gps_date_yymmdd;
        y = (int)(date / 10000) + 2000;
        m = (int)(date / 100 % 100);
        d = (int)(date % 100);
        t = (long)s->gps_time_hhmmss;
        hh = (int)(t / 10000);
        mm = (int)(t / 100 % 100);
        ss = (int)(t % 100);
    } else {
        time_t now = time(NULL);
        struct tm *utc = gmtime(&now);
        if (utc != NULL) {
            y = utc->tm_year + 1900;
            m = utc->tm_mon + 1;
            d = utc->tm_mday;
            hh = utc->tm_hour;
            mm = utc->tm_min;
            ss = utc->tm_sec;
        }
    }

    bcd6[0] = bcd(y % 100);
    bcd6[1] = bcd(m);
    bcd6[2] = bcd(d);
    bcd6[3] = bcd(hh);
    bcd6[4] = bcd(mm);
    bcd6[5] = bcd(ss);
}

/* 封装 0x0200 位置报警汇报 */
int proto_build_0200(const sensor_t *s, const alarm_state_t *st,
                     unsigned char *out, int out_size)
{
    unsigned char body[256];
    int blen = 0;
    unsigned int lat, lon, mileage10;
    int alt, speed10, course;
    short temp100;
    unsigned int alm = 0, status = 0;
    unsigned char bcd6[6];

    if (s == NULL || st == NULL || out == NULL || out_size < 64)
        return -1;
    memset(body, 0, sizeof(body));

    alm = st->alarm_flags;
    status = st->status_flags;
    if (s->lat < 0) status |= STATUS_FLAG_SOUTH;
    if (s->lon < 0) status |= STATUS_FLAG_WEST;
    if (s->gps_ok)  status |= STATUS_FLAG_LOCATED;

    /* 位置基本信息 28B */
    put_u32(body + 0, alm);
    put_u32(body + 4, status);
    lat = (unsigned int)((s->lat >= 0 ? s->lat : -s->lat) * 1000000.0);
    lon = (unsigned int)((s->lon >= 0 ? s->lon : -s->lon) * 1000000.0);
    put_u32(body + 8, lat);
    put_u32(body + 12, lon);

    alt = (s->alt > 0) ? (int)s->alt : 0;
    if (alt > 65535) alt = 65535;
    speed10 = (int)(s->speed * 10.0 + 0.5);
    if (speed10 < 0) speed10 = 0;
    if (speed10 > 65535) speed10 = 65535;
    course = s->course;
    if (course < 0) course = 0;
    if (course > 359) course = 359;
    put_u16(body + 16, (unsigned int)alt);
    put_u16(body + 18, (unsigned int)speed10);
    put_u16(body + 20, (unsigned int)course);

    make_utc_bcd6(s, bcd6);
    memcpy(body + 22, bcd6, 6);
    blen = 28;

    /* 附加项 0x01：里程 DWORD，1/10 km */
    body[blen++] = ATTACH_ID_MILEAGE;
    body[blen++] = 0x04;
    mileage10 = (unsigned int)(s->mileage * 10.0 + 0.5);
    put_u32(body + blen, mileage10);
    blen += 4;

    /* 附加项 0xE1：样品箱温度 WORD，有符号 1/100℃ 补码 */
    body[blen++] = ATTACH_ID_SAMPLE_TEMP;
    body[blen++] = 0x02;
    temp100 = (short)(s->temp * 100.0f + (s->temp >= 0 ? 0.5f : -0.5f));
    put_u16(body + blen, (unsigned int)(unsigned short)temp100);
    blen += 2;

    /* 附加项 0x03：扩展状态 DWORD（与第5课时已验证帧保持兼容） */
    body[blen++] = ATTACH_ID_EXT_STATUS;
    body[blen++] = 0x04;
    put_u32(body + blen, 0x00000010u);
    blen += 4;

    return finish_frame(0x0200, body, blen, out, out_size);
}

/* 封装 0x0001 通用应答 / 0x0019 温度阈值设置应答 */
int proto_build_ack(unsigned short ack_serial, unsigned short ack_id,
                    unsigned char result, int temp_upper, int temp_lower,
                    unsigned char *out, int out_size)
{
    unsigned char body[16];
    int blen = 0;
    unsigned short msg_id = 0x0001;

    if (out == NULL)
        return -1;

    put_u16(body + 0, ack_serial);
    put_u16(body + 2, ack_id);
    body[4] = result;
    blen = 5;

    if (ack_id == 0x8819) {
        msg_id = 0x0019;
        put_u16(body + 5, (unsigned int)(unsigned short)temp_upper);
        put_u16(body + 7, (unsigned int)(unsigned short)temp_lower);
        blen = 9;
    }
    return finish_frame(msg_id, body, blen, out, out_size);
}

/* 封装 0x0002 终端心跳（无消息体） */
int proto_build_heartbeat(unsigned char *out, int out_size)
{
    return finish_frame(0x0002, NULL, 0, out, out_size);
}

/* 解析一条完整 7E 帧：反转义 -> 异或校验 -> 提取消息ID/流水号/消息体 */
int proto_parse_frame(const unsigned char *frame, int len,
                      unsigned short *msg_id, unsigned short *serial,
                      unsigned char *body, int *body_len, int body_cap)
{
    unsigned char raw[PROTO_MAX_FRAME];
    int i, rlen = 0, blen;
    unsigned char chk = 0;

    if (frame == NULL || len < 25 || len > PROTO_MAX_FRAME)
        return -1;
    if (frame[0] != FRAME_HEAD || frame[len - 1] != FRAME_HEAD)
        return -1;

    raw[rlen++] = FRAME_HEAD;
    for (i = 1; i < len - 1; i++) {
        if (frame[i] == ESCAPE_FLAG) {
            if (i + 1 >= len - 1 || rlen + 1 >= (int)sizeof(raw))
                return -1;
            i++;
            if (frame[i] == ESCAPE_7E)      raw[rlen++] = FRAME_HEAD;
            else if (frame[i] == ESCAPE_7D) raw[rlen++] = ESCAPE_FLAG;
            else                            return -1;
        } else {
            raw[rlen++] = frame[i];
        }
    }
    raw[rlen++] = FRAME_HEAD;

    /* 校验：raw[1 .. rlen-3]，校验位在 raw[rlen-2] */
    for (i = 1; i < rlen - 2; i++)
        chk ^= raw[i];
    if (chk != raw[rlen - 2])
        return -1;

    blen = rlen - HEAD_LEN - 3;   /* 减去首7E、头22B、校验1B、尾7E */
    if (blen < 0)
        return -1;
    if (msg_id) *msg_id = (unsigned short)rd16(raw + 1);
    if (serial) *serial = (unsigned short)rd16(raw + 17);
    if (body_len) *body_len = blen;
    if (body != NULL) {
        if (blen > body_cap)
            return -1;
        memcpy(body, raw + 1 + HEAD_LEN, (size_t)blen);
    }
    g_last_nock = 0;
    return 0;
}

/*
 * 兼容解析平台下发的“无校验”命令帧：
 *   7E | 22B 消息头 | 消息体(body_len) | 7E
 * 实测真实平台 0x8812/0x8813 下行帧不带 1B 异或校验、也不做 7D 转义，
 * 帧长恰为 24 + body_len；消息ID 高字节为 0x88（平台命令类）。
 * 仅在标准解析失败时作为兜底使用，避免误判标准帧。
 */
int proto_parse_frame_nock(const unsigned char *frame, int len,
                           unsigned short *msg_id, unsigned short *serial,
                           unsigned char *body, int *body_len, int body_cap)
{
    unsigned int id, blen;
    int i;

    if (frame == NULL || len < 24 || len > PROTO_MAX_FRAME)
        return -1;
    if (frame[0] != FRAME_HEAD || frame[len - 1] != FRAME_HEAD)
        return -1;

    id   = ((unsigned int)frame[1] << 8) | frame[2];
    blen = (((unsigned int)frame[3] & 0x03) << 8) | frame[4];
    if ((id & 0xFF00u) != 0x8800u)       /* 只接受平台下发命令 0x88xx */
        return -1;
    if ((int)(24u + blen) != len)        /* 无校验帧的精确长度 */
        return -1;
    if (blen > (unsigned int)body_cap)
        return -1;
    /* 帧内若出现 0x7D 转义字节，说明这更可能是被转义过的标准帧残片，不按无校验解析 */
    for (i = 1; i < len - 1; i++) {
        if (frame[i] == ESCAPE_FLAG)
            return -1;
    }

    if (msg_id)   *msg_id   = (unsigned short)id;
    if (serial)   *serial   = (unsigned short)rd16(frame + 17);
    if (body_len) *body_len = (int)blen;
    if (body != NULL && blen > 0)
        memcpy(body, frame + 23, (size_t)blen);
    g_last_nock = 1;
    return 0;
}

/* 最近一帧是否由 proto_parse_frame_nock 解析成功（仅 net 线程解析后立即调用有效） */
int proto_last_frame_nock(void)
{
    return g_last_nock;
}
