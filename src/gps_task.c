/*
 * gps_task.c —— EC20 GNSS (NMEA) 解析与采集线程
 *
 * 基于已上板验证的 car_terminal/gps_handle.c：
 *   - 手动解析 $GPGGA / $GPGSV / $GPRMC，double 精度，修复日期写死问题；
 *   - 每秒打印中文定位信息（保留原实验输出格式）；
 *   - 通过 sensors_set_gnss() 把经纬度、高程、卫星数与 UTC 日期时间写入快照，
 *     供 0x0200 组包、命令行 info 与数码管使用。
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <errno.h>
#include <sys/select.h>
#include <time.h>

#include "gps_task.h"
#include "sensor.h"
#include "net.h"

#define GPS_DEV  "/dev/ttyUSB1"

gps_position_t g_pos;
static int g_gps_fd = -1;
static time_t g_last_fix = 0;
static char g_disp[512];
static int g_disp_ok = 0;
static int g_wait_reported = 0;

/* 打开 /dev/ttyUSB1 并设为 115200 8N1 */
int gps_dev_init(void)
{
    struct termios opt;

    if (g_gps_fd >= 0) {
        close(g_gps_fd);
        g_gps_fd = -1;
    }
    g_gps_fd = open(GPS_DEV, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (g_gps_fd < 0) {
        fprintf(stderr, "[GPS] open %s error: %s\n", GPS_DEV, strerror(errno));
        return -1;
    }
    memset(&opt, 0, sizeof(opt));
    cfsetispeed(&opt, B115200);
    cfsetospeed(&opt, B115200);
    opt.c_cflag |= (CLOCAL | CREAD | CS8);
    opt.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS);
    opt.c_iflag |= IGNPAR;
    opt.c_oflag = 0;
    opt.c_lflag = 0;
    tcsetattr(g_gps_fd, TCSANOW, &opt);
    tcflush(g_gps_fd, TCIOFLUSH);
    return g_gps_fd;
}

/* 返回 GPS 串口句柄 */
int gps_dev_fd(void)
{
    return g_gps_fd;
}

/* 关闭 GPS 串口 */
void gps_dev_close(void)
{
    if (g_gps_fd >= 0) {
        close(g_gps_fd);
        g_gps_fd = -1;
    }
}

/* 从缓冲中取出一条以 tag 开头的 NMEA 语句 */
static int extract_sentence(const char *src, const char *tag, char *out, int maxlen)
{
    const char *p = strstr(src, tag);
    int i = 0;
    if (!p) return -1;
    while (i < maxlen - 1 && p[i] != '\0' && p[i] != '\n' && p[i] != '\r') {
        out[i] = p[i];
        i++;
    }
    out[i] = '\0';
    return (i > 0) ? 0 : -1;
}

/* 按逗号拆分 NMEA 字段 */
static int split_fields(char *sentence, char fields[][32], int maxfields)
{
    int n = 0, k = 0;
    char *p = sentence;

    memset(fields, 0, (size_t)(32 * maxfields));
    while (*p && n < maxfields) {
        if (*p == ',') {
            fields[n][k] = '\0';
            n++;
            k = 0;
        } else {
            if (k < 31) fields[n][k++] = *p;
        }
        p++;
    }
    if (n < maxfields) {
        fields[n][k] = '\0';
        n++;
    }
    return n;
}

/* NMEA 的 ddmm.mmmm 转十进制经纬度 */
static double ddmm_to_deg(const char *s)
{
    double v = atof(s);
    int deg = (int)(v / 100);
    return deg + (v - deg * 100) / 60.0;
}

/* 解析 NMEA 数据，更新全局 g_pos，并生成中文显示字符串 */
int gps_data_analysys(char *nmea_data, char *disp_buf, int disp_size)
{
    char gga[160], gsv[160], rmc[160];
    char str[32][32], str_gsv[32][32], str_rmc[32][32];
    int n_gga, n_gsv, n_rmc;
    int state, h;
    char hour[3] = "00", min[3] = "00", sec[3] = "00";
    static long last_date = 261226;

    if (!nmea_data) return -1;
    memset(gga, 0, sizeof(gga));
    memset(gsv, 0, sizeof(gsv));
    memset(rmc, 0, sizeof(rmc));
    memset(&g_pos, 0, sizeof(g_pos));
    g_pos.date_yymmdd = last_date;

    if (extract_sentence(nmea_data, "$GPGGA", gga, sizeof(gga)) < 0)
        return -1;
    n_gga = split_fields(gga, str, 32);
    if (n_gga < 10) return -1;

    state = atoi(str[6]);
    if (state == 0) return -1;        /* 未定位 */
    g_pos.state = state;
    g_pos.sats_used = atoi(str[7]);
    g_pos.altitude = atof(str[9]);
    g_pos.ns = str[3][0];
    g_pos.ew = str[5][0];
    g_pos.time_hhmmss = atof(str[1]);

    strncpy(hour, str[1], 2); hour[2] = '\0';
    strncpy(min, str[1] + 2, 2); min[2] = '\0';
    strncpy(sec, str[1] + 4, 2); sec[2] = '\0';
    h = atoi(hour) + 8;               /* UTC -> 北京时间，仅用于打印 */
    if (h > 23) h -= 24;

    g_pos.lat_ddmm = atof(str[2]);
    g_pos.lon_ddmm = atof(str[4]);
    g_pos.lat_dec = ddmm_to_deg(str[2]);
    g_pos.lon_dec = ddmm_to_deg(str[4]);
    if (g_pos.ns == 'S') g_pos.lat_dec = -g_pos.lat_dec;
    if (g_pos.ew == 'W') g_pos.lon_dec = -g_pos.lon_dec;

    if (extract_sentence(nmea_data, "$GPGSV", gsv, sizeof(gsv)) == 0) {
        n_gsv = split_fields(gsv, str_gsv, 32);
        if (n_gsv > 3) g_pos.sats_view = atoi(str_gsv[3]);
    }

    /* $GPRMC 取真实日期 DDMMYY */
    if (extract_sentence(nmea_data, "$GPRMC", rmc, sizeof(rmc)) == 0) {
        n_rmc = split_fields(rmc, str_rmc, 32);
        if (n_rmc > 9 && strlen(str_rmc[9]) == 6) {
            char d[3] = {str_rmc[9][0], str_rmc[9][1], '\0'};
            char m[3] = {str_rmc[9][2], str_rmc[9][3], '\0'};
            char y[3] = {str_rmc[9][4], str_rmc[9][5], '\0'};
            last_date = (long)atoi(y) * 10000 + atoi(m) * 100 + atoi(d);
            g_pos.date_yymmdd = last_date;
        }
    }

    snprintf(disp_buf, disp_size,
             "当前时间：%02d:%s:%s\n"
             "GPS状态:%s\n"
             "当前纬度：%08.4f(%c)\n"
             "当前经度：%08.4f(%c)\n"
             "海拔高度:%.1f\n"
             "可视卫星总数：%d\n"
             "解算位置卫星数：%d\n"
             "日期(UTC):%ld\n",
             h, min, sec,
             state == 1 ? "非差分定位" : (state == 2 ? "差分定位" : (state == 6 ? "正在估值" : "定位中")),
             g_pos.lat_dec, g_pos.ns,
             g_pos.lon_dec, g_pos.ew,
             g_pos.altitude, g_pos.sats_view, g_pos.sats_used,
             g_pos.date_yymmdd);

    g_pos.valid = 1;
    return 0;
}

/* GPS 采集线程：1s 解析并刷新 sensor 快照 */
void gps_thread(void)
{
    char nmea[2048], disp[512];
    struct timeval tv;
    fd_set rfds;
    time_t now, last_print;
    int n, has_data = 0;
    int open_reported = 0;
    int gps_enabled = 0;

    memset(nmea, 0, sizeof(nmea));
    last_print = time(NULL);

    while (1) {
        if (g_gps_fd < 0) {
            /* 先通过 /dev/ttyUSB2 打开 EC20 GNSS（AT+QGPS=1），再读 NMEA 口 */
            if (!gps_enabled && net_gps_enable() == 0) {
                notify_log("[GPS] AT+QGPS=1 OK");
                gps_enabled = 1;
            }
            if (gps_dev_init() < 0) {
                if (!open_reported) {
                    fprintf(stderr, "[GPS] %s 不可用，等待 EC20 枚举后重试\n", GPS_DEV);
                    open_reported = 1;
                }
                sleep(3);
                continue;
            }
            open_reported = 0;
            notify_log("[GPS] %s 已就绪", GPS_DEV);
        }

        tv.tv_sec = 0;
        tv.tv_usec = 200000;
        FD_ZERO(&rfds);
        FD_SET(g_gps_fd, &rfds);
        if (select(g_gps_fd + 1, &rfds, NULL, NULL, &tv) > 0) {
            int len = (int)strlen(nmea);
            n = (int)read(g_gps_fd, nmea + len, sizeof(nmea) - len - 1);
            if (n > 0) {
                nmea[len + n] = '\0';
                has_data = 1;
            }
        }

        now = time(NULL);
        if (now - last_print >= 1) {
            last_print = now;
            if (has_data && gps_data_analysys(nmea, disp, sizeof(disp)) == 0) {
                /* 不再周期刷屏：仅缓存最近一次定位结果，供 cmd 的 gps 命令按需输出 */
                snprintf(g_disp, sizeof(g_disp), "%s", disp);
                g_disp_ok = 1;
                g_wait_reported = 0;
                sensors_set_gnss(g_pos.lat_dec, g_pos.lon_dec, 1,
                                 g_pos.altitude, 0.0, 0,
                                 g_pos.date_yymmdd, g_pos.time_hhmmss);
                g_last_fix = now;
            } else if (has_data && !g_wait_reported) {
                g_wait_reported = 1;
                notify_log("[GPS] 等待定位... (请确认 GPS 天线在空旷处)");
            }
            /* 缓存超过 2KB 时丢弃，避免无换行数据撑满缓冲 */
            if (strlen(nmea) > sizeof(nmea) - 128)
                memset(nmea, 0, sizeof(nmea));
            has_data = 0;
        }

        /* 超过 15 秒没有有效定位则清除定位标志 */
        if (g_last_fix > 0 && now - g_last_fix > 15) {
            sensors_set_gps(0.0, 0.0, 0);
            g_last_fix = 0;
            g_disp_ok = 0;
        }
    }
}

/* 供命令行 gps 命令调用：打印最近一次有效定位明细 */
void gps_print_status(void)
{
    if (g_disp_ok && g_last_fix > 0 && (time(NULL) - g_last_fix) <= 15) {
        printf("---------- GPS ----------\n%s", g_disp);
    } else {
        printf("[GPS] 当前未定位（请确认 GPS 天线已接且在空旷处）\n");
    }
    fflush(stdout);
}
