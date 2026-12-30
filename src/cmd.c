/*
 * cmd.c —— 命令行接口（主线程读 stdin，uppath 在独立上传线程执行）
 *
 * 命令：help/?、info、uppath [文件名]、quit/exit
 * 融合 01 基线的中文 info 显示与 03 框架的 uppath 历史路径回放。
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <unistd.h>
#include <errno.h>
#include <pthread.h>

#include "cmd.h"
#include "sensor.h"
#include "alarm.h"
#include "led_status.h"
#include "proto.h"
#include "net.h"
#include "gps_task.h"
#include "sim_platform.h"

#define DEFAULT_UPPATH_FILE  "museum_mid.txt"

static int g_quit = 0;

int g_log_verbose = 0;

/* 异步事件日志：自动换行并重绘 cmd> 提示符，避免与命令行输入混在一行 */
void notify_log(const char *fmt, ...)
{
    va_list ap;

    va_start(ap, fmt);
    printf("\r\n");
    vprintf(fmt, ap);
    va_end(ap);
    if (fmt[0] != '\0' && fmt[strlen(fmt) - 1] != '\n')
        printf("\n");
    printf("cmd> ");
    fflush(stdout);
}

static pthread_mutex_t g_job_mtx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t  g_job_cv  = PTHREAD_COND_INITIALIZER;
static pthread_t g_upload_tid;
static int  g_upload_started = 0;
static int  g_upload_stop = 0;
static int  g_job_pending = 0;
static int  g_job_running = 0;
static char g_job_file[512];

/* 状态灯模式转中文名 */
static const char *led_mode_name(led_mode_t mode)
{
    switch (mode) {
    case LED_MODE_STARTUP:       return "启动状态";
    case LED_MODE_NORMAL:        return "正常运行";
    case LED_MODE_ALARM:         return "报警状态";
    case LED_MODE_ALARM_OFFLINE: return "报警且无网络/GPS";
    default:                     return "未知";
    }
}

/* 打印 help 命令帮助 */
static void print_help(void)
{
    printf("\n========== 可用命令 ==========\n");
    printf("  help 或 ?               显示本帮助\n");
    printf("  info                    查看传感器、报警、风扇、蜂鸣器、状态灯当前值\n");
    printf("  gps                     查看当前 GPS 定位明细（按需输出，不刷屏）\n");
    printf("  uppath [坐标文件名]      上传历史路径文本到平台（0x0200 序列）\n");
    printf("                           缺省文件名: %s\n", DEFAULT_UPPATH_FILE);
    printf("  sim <子命令>             内置模拟平台下发（local 模式）：\n");
    printf("                            sim door_on|door_off | fan_on|fan_off\n");
    printf("                            sim phone <号码> | temp <上限> <下限> | work <0|1|2>\n");
    printf("  log on | off            显示/关闭收帧、平台应答、AT 回显等调试日志\n");
    printf("  quit 或 exit            退出终端\n");
    printf("--------------------------------\n");
    printf("  uppath 文件列序: 日期(YYMMDD) 时间(hhmmss,北京时间) 经度 纬度 高程(m) 速度(km/h) 航向(°) 卫星数 累计里程(km)\n");
    printf("  文件查找: 纯文件名先查程序目录再查当前目录；带路径按路径查找\n");
    printf("  例: uppath\n      uppath %s\n", DEFAULT_UPPATH_FILE);
    printf("==============================\n\n");
}

/* 打印 info：传感器、GPS、网络、报警、风扇等当前状态 */
static void print_info(void)
{
    sensor_t s;
    alarm_state_t st;
    int up = alarm_get_temp_upper();
    int low = alarm_get_temp_lower();
    const char *phone = alarm_get_phone_number();

    memset(&s, 0, sizeof(s));
    memset(&st, 0, sizeof(st));
    sensors_get_snapshot(&s);
    alarm_get_state(&st);

    printf("\n========== 终端当前状态 ==========\n");
    printf("火焰电压：    %.3f V\n", s.flame);
    printf("气体电压：    %.3f V\n", s.gas);
    printf("酒精电压：    %.3f V\n", s.alcohol);
    printf("光照电压：    %.3f V\n", s.light);
    printf("温度：        %.2f ℃（阈值 %.2f ~ %.2f ℃）\n",
           s.temp, low / 100.0, up / 100.0);
    printf("GPS状态：     %s（纬度=%.6f 经度=%.6f 海拔=%.1fm）\n",
           s.gps_ok ? "已定位" : "未定位", s.lat, s.lon, s.alt);
    {
        int age = net_last_rx_age();
        if (net_is_online() && age >= 0)
            printf("网络状态：    在线（平台 已连接，最后收到平台数据 %d 秒前）\n", age);
        else
            printf("网络状态：    %s（平台 %s）\n",
                   (s.net_ok || net_is_online()) ? "在线" : "离线",
                   net_is_online() ? "已连接" : "未连接");
    }
    printf("报警状态：    %s\n", st.alarm_active ? "报警中" : "正常");
    printf("报警标志：    0x%08x   状态位：0x%08x\n", st.alarm_flags, st.status_flags);
    printf("风扇：        %s    蜂鸣器：%s\n",
           st.fan_on ? "运行" : "停止", st.buzzer_on ? "响" : "停");
    printf("状态灯模式：  %s\n", led_mode_name(status_led_get()));
    printf("报警电话：    %s\n", (phone && phone[0]) ? phone : "(未设置)");
    printf("作业状态：    %d (0=解除 1=疲劳 2=野外超时)\n", alarm_get_work_state());
    printf("==================================\n\n");
}

#ifdef __linux__
/* 在程序所在目录（/team/）打开文件 */
static FILE *open_from_exe_dir(const char *filename, char *fullpath, int fullsz)
{
    char exe[1024];
    char *slash;
    ssize_t n;

    n = readlink("/proc/self/exe", exe, sizeof(exe) - 1);
    if (n <= 0) return NULL;
    exe[n] = '\0';
    slash = strrchr(exe, '/');
    if (!slash) return NULL;
    *slash = '\0';
    snprintf(fullpath, (size_t)fullsz, "%s/%s", exe, filename);
    return fopen(fullpath, "r");
}
#endif

/* 查找并打开路径文件：绝对/相对路径、程序目录、当前目录 */
static FILE *open_path_file(const char *filename, char *fullpath, int fullsz)
{
    FILE *fp;

    if (filename[0] == '/') {
        fp = fopen(filename, "r");
        if (fp) snprintf(fullpath, (size_t)fullsz, "%s", filename);
        return fp;
    }
    if (strchr(filename, '/') != NULL) {
        fp = fopen(filename, "r");
        if (fp) {
            snprintf(fullpath, (size_t)fullsz, "%s", filename);
            return fp;
        }
#ifdef __linux__
        return open_from_exe_dir(filename, fullpath, fullsz);
#else
        return NULL;
#endif
    }
#ifdef __linux__
    fp = open_from_exe_dir(filename, fullpath, fullsz);
    if (fp) return fp;
#endif
    fp = fopen(filename, "r");
    if (fp) snprintf(fullpath, (size_t)fullsz, "%s", filename);
    return fp;
}

/* 逐行读取历史路径文件，每行坐标组一个 0x0200 帧上传 */
static int handle_uppath(const char *filename)
{
    FILE *fp;
    char path[1200];
    char line[512];
    int ok = 0, total = 0, skipped = 0, lineno = 0;

    fp = open_path_file(filename, path, (int)sizeof(path));
    if (!fp) {
        printf("[uppath] 打开文件失败: %s (%s)\n", filename, strerror(errno));
        printf("用法: uppath [坐标文件名]（程序目录下默认 %s）\n",
               DEFAULT_UPPATH_FILE);
        return -1;
    }
    printf("[uppath] 读取 %s ...\n", path);

    while (fgets(line, sizeof(line), fp) != NULL) {
        long date = 0, tim = 0;
        double lon = 0, lat = 0, alt = 0, speed = 0, mileage = 0;
        int course = 0, sats = 0;
        int n;
        sensor_t s;
        alarm_state_t st;
        unsigned char frame[PROTO_MAX_FRAME];
        int len;

        lineno++;
        n = sscanf(line, "%ld %ld %lf %lf %lf %lf %d %d %lf",
                   &date, &tim, &lon, &lat, &alt, &speed,
                   &course, &sats, &mileage);
        if (n < 6 || date <= 0 || tim < 0 ||
            lat < -90.0 || lat > 90.0 || lon < -180.0 || lon > 180.0) {
            skipped++;
            continue;
        }
        (void)sats;
        total++;

        memset(&s, 0, sizeof(s));
        memset(&st, 0, sizeof(st));
        s.lat = lat;
        s.lon = lon;
        s.alt = alt;
        s.speed = speed;
        s.course = course;
        s.mileage = mileage;
        s.gps_ok = 1;
        s.net_ok = net_is_online();

        /* 历史时间覆盖：文件为北京时间，protocol.c 减 8h 转 UTC */
        s.time_override = 1;
        s.year   = (int)(date / 10000) + 2000;
        s.month  = (int)(date / 100 % 100);
        s.day    = (int)(date % 100);
        s.hour   = (int)(tim / 10000);
        s.minute = (int)(tim / 100 % 100);
        s.second = (int)(tim % 100);

        st.status_flags = STATUS_FLAG_LOCATED;
        st.alarm_flags = 0;
        st.alarm_active = 0;

        net_tx_lock();
        len = proto_build_0200(&s, &st, frame, (int)sizeof(frame));
        if (len > 0 && net_send_data(frame, len) == len)
            ok++;
        else
            printf("[uppath] 第 %d 行组帧/发送失败\n", lineno);
        net_tx_unlock();
        usleep(50000);      /* 50ms 间隔，避免突发 */
    }

    fclose(fp);
    if (skipped > 0)
        printf("[uppath] 跳过 %d 行（表头/空行/非法行）\n", skipped);
    printf("[uppath] 完成: 共 %d 条，成功 %d 条\n", total, ok);
    fflush(stdout);
    return 0;
}

/* uppath 上传线程：等待任务并逐行发送 */
static void *upload_thread_main(void *arg)
{
    (void)arg;
    for (;;) {
        char filename[512];

        pthread_mutex_lock(&g_job_mtx);
        while (!g_job_pending && !g_upload_stop)
            pthread_cond_wait(&g_job_cv, &g_job_mtx);
        if (!g_job_pending && g_upload_stop) {
            pthread_mutex_unlock(&g_job_mtx);
            break;
        }
        memcpy(filename, g_job_file, sizeof(filename));
        filename[sizeof(filename) - 1] = '\0';
        g_job_pending = 0;
        g_job_running = 1;
        pthread_mutex_unlock(&g_job_mtx);

        handle_uppath(filename);
        fflush(stdout);

        pthread_mutex_lock(&g_job_mtx);
        g_job_running = 0;
        pthread_mutex_unlock(&g_job_mtx);

        printf("\ncmd> ");
        fflush(stdout);
    }
    return NULL;
}

/* 提交一个 uppath 任务（同一时间只允许一个） */
static int cmd_upload_start(const char *filename)
{
    pthread_mutex_lock(&g_job_mtx);
    if (g_job_pending || g_job_running) {
        pthread_mutex_unlock(&g_job_mtx);
        printf("[uppath] 已有上传任务正在执行，请等待完成后再试\n");
        fflush(stdout);
        return -1;
    }
    if (!g_upload_started) {
        g_upload_stop = 0;
        if (pthread_create(&g_upload_tid, NULL, upload_thread_main, NULL) != 0) {
            pthread_mutex_unlock(&g_job_mtx);
            printf("[uppath] 创建上传线程失败\n");
            fflush(stdout);
            return -1;
        }
        g_upload_started = 1;
    }
    snprintf(g_job_file, sizeof(g_job_file), "%s", filename);
    g_job_pending = 1;
    pthread_cond_signal(&g_job_cv);
    pthread_mutex_unlock(&g_job_mtx);

    printf("[uppath] 已提交上传任务: %s\n", filename);
    fflush(stdout);
    return 0;
}

/* 启动 uppath 上传线程 */
int cmd_init(void)
{
    int ret = 0;

    pthread_mutex_lock(&g_job_mtx);
    if (!g_upload_started) {
        g_upload_stop = 0;
        if (pthread_create(&g_upload_tid, NULL, upload_thread_main, NULL) != 0)
            ret = -1;
        else
            g_upload_started = 1;
    }
    pthread_mutex_unlock(&g_job_mtx);
    return ret;
}

/* 停止上传线程并等待退出 */
void cmd_shutdown(void)
{
    pthread_t tid;
    int started;

    pthread_mutex_lock(&g_job_mtx);
    g_upload_stop = 1;
    started = g_upload_started;
    tid = g_upload_tid;
    g_upload_started = 0;
    pthread_cond_broadcast(&g_job_cv);
    pthread_mutex_unlock(&g_job_mtx);

    if (started) pthread_join(tid, NULL);
}

/* 是否有 uppath 任务在跑（app 线程据此暂停周期上报） */
int cmd_is_uploading(void)
{
    int busy;
    pthread_mutex_lock(&g_job_mtx);
    busy = (g_job_pending || g_job_running);
    pthread_mutex_unlock(&g_job_mtx);
    return busy;
}

/* 打印 sim 子命令帮助 */
static void print_sim_help(void)
{
    printf("\n========== 内置模拟平台（C 实现，local 模式）==========\n");
    printf("  sim door_on | door_off       0x8811 样品箱门开报警 / 解除\n");
    printf("  sim fan_on | fan_off         0x8812 风扇开 / 关\n");
    printf("  sim phone <号码>             0x8813 报警电话（最多 12 位数字）\n");
    printf("  sim temp <上限> <下限>       0x8819 温度阈值，单位 0.01℃，如 sim temp 1500 1000\n");
    printf("  sim work <0|1|2>             0x8818 作业状态 0=解除 1=疲劳 2=野外超时\n");
    printf("====================================================\n\n");
}

/* 判断字符串是否全为数字 */
static int all_digits(const char *s)
{
    if (s == NULL || *s == '\0')
        return 0;
    while (*s) {
        if (*s < '0' || *s > '9')
            return 0;
        s++;
    }
    return 1;
}

/* 处理 sim 子命令：组下行帧交给内置模拟平台 */
static int handle_sim(const char *arg)
{
    char sub[32] = {0}, a1[32] = {0}, a2[32] = {0};
    unsigned char body[16];
    unsigned short msg_id = 0;
    int blen = 0, n;

    if (!arg || *arg == '\0' || strcmp(arg, "help") == 0) {
        print_sim_help();
        return 0;
    }
    memset(body, 0, sizeof(body));
    n = sscanf(arg, "%31s %31s %31s", sub, a1, a2);

    if (strcmp(sub, "door_on") == 0) {
        msg_id = 0x8811; body[0] = 1; blen = 1;
    } else if (strcmp(sub, "door_off") == 0) {
        msg_id = 0x8811; body[0] = 0; blen = 1;
    } else if (strcmp(sub, "fan_on") == 0) {
        msg_id = 0x8812; body[0] = 1; blen = 1;
    } else if (strcmp(sub, "fan_off") == 0) {
        msg_id = 0x8812; body[0] = 0; blen = 1;
    } else if (strcmp(sub, "phone") == 0) {
        if (n < 2 || !all_digits(a1) || strlen(a1) > 12) {
            printf("[模拟平台] 用法: sim phone <最多12位数字>\n");
            return -1;
        }
        msg_id = 0x8813;
        memcpy(body, a1, strlen(a1));
        blen = 12;
    } else if (strcmp(sub, "temp") == 0) {
        int up, low;
        if (n < 3) {
            printf("[模拟平台] 用法: sim temp <上限x100> <下限x100>，如 sim temp 1500 1000\n");
            return -1;
        }
        up = atoi(a1);
        low = atoi(a2);
        msg_id = 0x8819;
        body[0] = (unsigned char)((up >> 8) & 0xff);
        body[1] = (unsigned char)(up & 0xff);
        body[2] = (unsigned char)((low >> 8) & 0xff);
        body[3] = (unsigned char)(low & 0xff);
        blen = 4;
    } else if (strcmp(sub, "work") == 0) {
        int ws;
        if (n < 2 || !all_digits(a1)) {
            printf("[模拟平台] 用法: sim work <0|1|2>\n");
            return -1;
        }
        ws = atoi(a1);
        if (ws < 0 || ws > 2) {
            printf("[模拟平台] 用法: sim work <0|1|2>\n");
            return -1;
        }
        msg_id = 0x8818;
        body[0] = (unsigned char)ws;
        blen = 1;
    } else {
        printf("[模拟平台] 未知子命令: %s\n", sub);
        print_sim_help();
        return -1;
    }

    if (sim_platform_send(msg_id, body, blen) != 0) {
        printf("[模拟平台] 下发失败：终端尚未接入内置模拟平台\n");
        printf("           请用 local 模式启动：sh /team/board_run.sh local\n");
        return -1;
    }

    switch (msg_id) {
    case 0x8811:
        printf("[模拟平台] 已下发 0x8811 样品箱门报警: %s\n", body[0] ? "开报警" : "解除");
        break;
    case 0x8812:
        printf("[模拟平台] 已下发 0x8812 风扇: %s\n", body[0] ? "开" : "关");
        break;
    case 0x8813:
        printf("[模拟平台] 已下发 0x8813 报警电话: %s\n", a1);
        break;
    case 0x8819:
        printf("[模拟平台] 已下发 0x8819 温度阈值: 上限=%.2f℃ 下限=%.2f℃\n",
               atoi(a1) / 100.0, atoi(a2) / 100.0);
        break;
    case 0x8818:
        printf("[模拟平台] 已下发 0x8818 作业状态: %d\n", atoi(a1));
        break;
    default:
        printf("[模拟平台] 已下发 0x%04X\n", msg_id);
        break;
    }
    return 0;
}

/* 解析并执行一行命令，返回 0 成功 */
int cmd_handle_line(char *line)
{
    char *p, *cmd, *arg;
    size_t len;

    if (!line) return 0;
    p = line;
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
    if (*p == '\0') return 0;

    len = strlen(p);
    while (len > 0 && (p[len - 1] == '\n' || p[len - 1] == '\r' ||
                       p[len - 1] == ' ' || p[len - 1] == '\t'))
        p[--len] = '\0';

    cmd = p;
    arg = p;
    while (*arg && *arg != ' ' && *arg != '\t') arg++;
    if (*arg) {
        *arg++ = '\0';
        while (*arg == ' ' || *arg == '\t') arg++;
    }

    if (strcmp(cmd, "help") == 0 || strcmp(cmd, "?") == 0) {
        print_help();
        return 0;
    }
    if (strcmp(cmd, "info") == 0) {
        print_info();
        return 0;
    }
    if (strcmp(cmd, "uppath") == 0) {
        const char *file = (*arg != '\0') ? arg : DEFAULT_UPPATH_FILE;
        return cmd_upload_start(file);
    }
    if (strcmp(cmd, "gps") == 0) {
        gps_print_status();
        return 0;
    }
    if (strcmp(cmd, "log") == 0) {
        if (strcmp(arg, "on") == 0) {
            g_log_verbose = 1;
            printf("[日志] 调试日志已开启（显示收帧/平台应答/AT 回显/模拟平台回收）\n");
        } else if (strcmp(arg, "off") == 0) {
            g_log_verbose = 0;
            printf("[日志] 调试日志已关闭\n");
        } else {
            printf("[日志] 当前=%s，用法: log on | log off\n", g_log_verbose ? "on" : "off");
        }
        return 0;
    }
    if (strcmp(cmd, "sim") == 0) {
        return handle_sim(arg);
    }
    if (strcmp(cmd, "quit") == 0 || strcmp(cmd, "exit") == 0) {
        g_quit = 1;
        return 0;
    }

    printf("未知命令: %s（输入 help 查看帮助）\n", cmd);
    return -1;
}

/* 主线程命令循环：读 stdin，直到 quit/exit 或 EOF */
void cmd_loop(void)
{
    char line[512];

    g_quit = 0;
    printf("命令行已就绪，输入 help 查看命令。\n");
    while (!g_quit) {
        printf("cmd> ");
        fflush(stdout);
        if (fgets(line, sizeof(line), stdin) == NULL) break;
        cmd_handle_line(line);
        fflush(stdout);
    }
}
