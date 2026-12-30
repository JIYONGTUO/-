/*
 * 勘探现场安全监控终端 —— 整合版主程序
 *
 * 线程模型（需求 FR-07）：
 *   主线程：初始化各模块 -> 创建子线程 -> 进入 cmd_loop() 等待命令
 *   子线程：led（状态灯时序）、net（4G 收包/重连/心跳）、gps（NMEA 解析）、
 *           hmi（按键数码管）、app（1s 采集 + 报警判定 + 0x0200 上报）
 *
 * 平台地址默认 120.27.12.200:15343，可用参数覆盖：
 *   ./safety_monitor [平台IP] [平台端口] [nodial|local]
 * 第三个参数：
 *   nodial = 由外部会话前台运行 quectel-CM，本程序不拨号；
 *   local  = 启动内置 C 模拟平台（本机回环 127.0.0.1:端口），用 cmd 的 sim 命令下发。
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <unistd.h>
#include <dirent.h>
#include <pthread.h>
#include <time.h>

#include "common.h"
#include "sensor.h"
#include "alarm.h"
#include "led_status.h"
#include "output.h"
#include "proto.h"
#include "net.h"
#include "gps_task.h"
#include "hmi.h"
#include "cmd.h"
#include "sim_platform.h"

#define APP_VERSION          "V2.0-整合版"
#define DEFAULT_PLATFORM_IP  "120.27.12.200"
#define DEFAULT_PLATFORM_PORT 15343
#define SAMPLE_INTERVAL_SEC  1
#define REPORT_INTERVAL_SEC  10

static volatile sig_atomic_t g_running = 1;

/* Ctrl+C/SIGTERM：直接退出 */
static void on_signal(int sig)
{
    (void)sig;
    g_running = 0;
    /* 各子线程为常驻循环，主线程阻塞在 stdin，直接退出以确保 Ctrl+C 能结束程序
       （退出后 TCP 断开、平台随之离线，属正常现象） */
    _exit(0);
}

/* 状态灯线程入口 */
static void *thread_led(void *arg)
{
    (void)arg;
    status_led_thread();
    return NULL;
}

/* 键盘/数码管线程入口 */
static void *thread_hmi(void *arg)
{
    (void)arg;
    hmi_key_scan_thread();
    return NULL;
}

/* GPS 采集线程入口 */
static void *thread_gps(void *arg)
{
    (void)arg;
    gps_thread();
    return NULL;
}

/* 4G/平台通信线程入口 */
static void *thread_net(void *arg)
{
    (void)arg;
    net_thread();
    return NULL;
}

/* 采集 -> 报警状态机 -> 0x0200 上报 -> 状态灯切换 */
static void *thread_app(void *arg)
{
    sensor_t snap;
    alarm_state_t st;
    unsigned char frame[PROTO_MAX_FRAME];
    time_t last_report = 0;
    time_t now;
    double last_lat = 0.0, last_lon = 0.0;
    int have_pos = 0;
    int changed, len;

    (void)arg;
    memset(&snap, 0, sizeof(snap));
    memset(&st, 0, sizeof(st));

    sleep(1);   /* 让启动状态灯先完整运行一次 */

    while (g_running) {
        if (sensors_read_all(&snap) != 0)
            sensors_get_snapshot(&snap);

        if (snap.gps_ok) {
            last_lat = snap.lat;
            last_lon = snap.lon;
            have_pos = 1;
        }

        changed = alarm_update(&snap, &st);
        now = time(NULL);

        /* 正常每 10s 一包；报警/状态变化立即上报；uppath 回放期间暂停周期包。
           GPS 未定位时周期包跳过，但报警变化强制上报 0x0200：沿用上次有效坐标、
           清定位位 bit1、置 GNSS 故障 bit4，避免报警被压住或把平台拉到 (0,0)。 */
        if (changed || last_report == 0 ||
            ((now - last_report) >= REPORT_INTERVAL_SEC && !cmd_is_uploading())) {
            int force = changed;
            if (snap.gps_ok || force) {
                sensor_t tx_s = snap;
                alarm_state_t tx_st = st;
                if (!tx_s.gps_ok) {
                    if (have_pos) {
                        tx_s.lat = last_lat;
                        tx_s.lon = last_lon;
                    }
                    tx_st.alarm_flags |= ALARM_FLAG_GNSS_FAULT;
                    tx_st.status_flags &= ~STATUS_FLAG_LOCATED;
                }
                net_tx_lock();
                len = proto_build_0200(&tx_s, &tx_st, frame, (int)sizeof(frame));
                if (len > 0) {
                    if (net_send_data(frame, len) == len) {
                        if (force || g_log_verbose) notify_log("[MAIN] 上报位置: 纬度=%.4f 经度=%.4f 报警=0x%08x%s\n",
                               tx_s.lat, tx_s.lon, tx_st.alarm_flags,
                               tx_s.gps_ok ? "" : " (GPS未定位,强制报警上报)");
                    }
                }
                net_tx_unlock();
            }
            last_report = now;
        }

        if (st.alarm_active) {
            if (snap.net_ok && snap.gps_ok)
                status_led_set(LED_MODE_ALARM);
            else
                status_led_set(LED_MODE_ALARM_OFFLINE);
        } else {
            status_led_set(LED_MODE_NORMAL);
        }

        sleep(SAMPLE_INTERVAL_SEC);
    }
    return NULL;
}

/* 网络层解析出一条下行消息后回调到这里 */
static void on_downlink(unsigned short msg_id, unsigned short serial,
                        const unsigned char *body, int body_len)
{
    alarm_handle_downlink(msg_id, serial, body, body_len);
}

/* 关掉内核控制台 printk（adc/触摸驱动 retry 的 Failed to request cadc's irq(73)），
   只保留 KERN_ERR 以下级别不打印，避免串口被内核日志淹没 */
static void silence_kernel_console(void)
{
    FILE *fp = fopen("/proc/sys/kernel/printk", "w");
    if (fp != NULL) {
        fputs("3 4 1 7\n", fp);
        fclose(fp);
    } else {
        system("dmesg -n 3 >/dev/null 2>&1");
    }
}

/* 目标外设节点：被残留实例占用会导致 open 返回 Device or resource busy */
static int is_target_dev(const char *path)
{
    static const char *devs[] = {
        "/dev/adc", "/dev/beep", "/dev/dc_motor", "/dev/relay",
        "/dev/led", "/dev/zlg72128-0"
    };
    int i;

    for (i = 0; i < (int)(sizeof(devs) / sizeof(devs[0])); i++) {
        if (strcmp(path, devs[i]) == 0)
            return 1;
    }
    return 0;
}

/* 检查 pid 是否打开了上述任一外设节点，命中则把节点路径写入 hit */
static int pid_holds_target_dev(int pid, char *hit, size_t hit_sz)
{
    char dir[64], path[128], link[256];
    DIR *d;
    struct dirent *de;
    int found = 0;

    snprintf(dir, sizeof(dir), "/proc/%d/fd", pid);
    d = opendir(dir);
    if (!d)
        return 0;
    while ((de = readdir(d)) != NULL) {
        ssize_t n;
        if (de->d_name[0] == '.')
            continue;
        snprintf(path, sizeof(path), "%s/%s", dir, de->d_name);
        n = readlink(path, link, sizeof(link) - 1);
        if (n <= 0)
            continue;
        link[n] = '\0';
        if (is_target_dev(link)) {
            snprintf(hit, hit_sz, "%s", link);
            found = 1;
            break;
        }
    }
    closedir(d);
    return found;
}

/*
 * 结束占用外设节点的残留实例（除自身外）。
 * 调用时机：程序启动时（防止多实例导致 EBUSY）与 quit/exit 退出时（自动清理残留）。
 */
static void kill_stale_holders(const char *reason)
{
    DIR *pd = opendir("/proc");
    struct dirent *pe;
    int self = (int)getpid();
    int killed = 0;

    if (!pd) {
        printf("[清理] %s：无法读取 /proc\n", reason);
        fflush(stdout);
        return;
    }
    while ((pe = readdir(pd)) != NULL) {
        int pid;
        char hit[64] = {0};
        char comm[64] = {0};
        char path[128];
        FILE *fp;

        if (pe->d_name[0] < '0' || pe->d_name[0] > '9')
            continue;
        pid = atoi(pe->d_name);
        if (pid == self)
            continue;
        if (!pid_holds_target_dev(pid, hit, sizeof(hit)))
            continue;

        snprintf(path, sizeof(path), "/proc/%d/comm", pid);
        fp = fopen(path, "r");
        if (fp) {
            if (fgets(comm, sizeof(comm), fp) != NULL) {
                char *nl = strchr(comm, '\n');
                if (nl) *nl = '\0';
            }
            fclose(fp);
        }
        if (pid <= 1) {
            printf("[清理] 警告：PID %d (%s) 占用 %s，无法结束，请重启板子\n",
                   pid, comm[0] ? comm : "?", hit);
            fflush(stdout);
            continue;
        }
        if (kill(pid, SIGKILL) == 0) {
            printf("[清理] %s：结束占用 %s 的残留进程 PID=%d (%s)\n",
                   reason, hit, pid, comm[0] ? comm : "?");
            killed++;
        } else {
            printf("[清理] %s：结束 PID=%d (%s) 失败\n", reason, pid,
                   comm[0] ? comm : "?");
        }
        fflush(stdout);
    }
    closedir(pd);
    if (killed > 0) {
        usleep(200000);   /* 等内核释放设备节点 */
        printf("[清理] 共结束 %d 个残留实例\n", killed);
    } else {
        printf("[清理] %s：未发现占用外设节点的残留实例\n", reason);
    }
    fflush(stdout);
}

/* 程序入口：解析参数→初始化→起子线程→主线程等命令 */
int main(int argc, char **argv)
{
    const char *ip = DEFAULT_PLATFORM_IP;
    int port = DEFAULT_PLATFORM_PORT;
    int local_sim = 0;
    pthread_t tid_led, tid_net, tid_gps, tid_hmi, tid_app;

    silence_kernel_console();

    if (argc > 1) ip = argv[1];
    if (argc > 2) port = atoi(argv[2]);
    if (argc > 3 && strcmp(argv[3], "nodial") == 0)
        net_set_manual_dial(1);
    if (argc > 3 && strcmp(argv[3], "local") == 0) {
        local_sim = 1;
        ip = "127.0.0.1";
        net_set_local_mode(1);
        if (sim_platform_start(port) == 0)
            printf("[SIM] 内置模拟平台已启动（本机回环 127.0.0.1:%d），用 sim 命令下发\n", port);
        else
            fprintf(stderr, "[SIM] 内置模拟平台启动失败（端口 %d 可能被占用）\n", port);
    }

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
#ifdef SIGPIPE
    signal(SIGPIPE, SIG_IGN);
#endif

    printf("==============================================\n");
    printf(" 勘探现场安全监控终端 %s\n", APP_VERSION);
    printf(" 平台: %s:%d  终端ID: %s  模式: %s\n",
           ip, port, TERMINAL_ID_STR, local_sim ? "local 模拟平台" : "真实平台");
    printf(" 采集 / 报警联动 / 数码管 / 4G GPS 7E 上报\n");
    printf("==============================================\n");

    kill_stale_holders("启动自检");

    alarm_state_init();

    if (status_led_init() != 0)
        fprintf(stderr, "[MAIN] 状态灯初始化失败，其他功能继续运行\n");
    status_led_set(LED_MODE_STARTUP);

    if (alarm_output_init() != 0)
        fprintf(stderr, "[MAIN] 蜂鸣器/风扇初始化失败，其他功能继续运行\n");

    if (hmi_init() != 0)
        fprintf(stderr, "[MAIN] 按键设备不可用，将仅执行自动轮播\n");

    net_set_downlink_callback(on_downlink);
    net_set_server(ip, port);   /* 拨号与 TCP 连接放到 net 线程异步进行，启动立即可见 */

    if (pthread_create(&tid_led, NULL, thread_led, NULL) != 0) {
        perror("pthread_create led");
    } else pthread_detach(tid_led);

    if (pthread_create(&tid_hmi, NULL, thread_hmi, NULL) != 0) {
        perror("pthread_create hmi");
    } else pthread_detach(tid_hmi);

    if (pthread_create(&tid_gps, NULL, thread_gps, NULL) != 0) {
        perror("pthread_create gps");
    } else pthread_detach(tid_gps);

    if (pthread_create(&tid_net, NULL, thread_net, NULL) != 0) {
        perror("pthread_create net");
    } else pthread_detach(tid_net);

    if (pthread_create(&tid_app, NULL, thread_app, NULL) != 0) {
        perror("pthread_create app");
    } else pthread_detach(tid_app);

    if (cmd_init() != 0)
        perror("cmd_init");

    printf("[MAIN] 线程已启动，输入 help 查看命令\n");
    cmd_loop();

    g_running = 0;
    cmd_shutdown();
    buzzer_set(0);
    fan_set(0);
    gps_dev_close();
    kill_stale_holders("退出清理");
    printf("[MAIN] 已退出\n");
    return 0;
}
