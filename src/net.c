/*
 * net.c —— 4G 联网、平台 TCP 长连接、下行帧接收与报警电话
 *
 * 基于已上板验证的 net_task.c 改造：
 *   - 兼容 EC20 GobiNet 的 usb0 与 QMI 的 wwan0；
 *   - quectel-CM 用 fork()+setsid() 守护拉起，避免 Xshell 串口 SIGHUP 杀死；
 *   - connect_timeout 非阻塞 + select 超时；SO_KEEPALIVE；MSG_NOSIGNAL；
 *   - 不在周期循环里查 AT+CEREG?（避免与 GPS 抢 /dev/ttyUSB2），仅启动打印一次；
 *   - net_poll 非阻塞读平台下行帧，按 7E 拆帧并交给 proto_parse_frame + 回调。
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <termios.h>
#include <signal.h>
#include <time.h>
#include <sys/socket.h>
#include <sys/select.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <arpa/inet.h>
#include <netdb.h>
#include <pthread.h>

#include "net.h"
#include "proto.h"
#include "sensor.h"

#define AT_PORT          "/dev/ttyUSB2"
#define QUECTEL_CM       "/app/quectel-CM"
#define CONNECT_TIMEOUT  8
#define RECV_BUF_SIZE    2048
/* 超过该秒数没收到平台任何数据（含 0x8001 应答）即判定 TCP 链路已失效 */
#define RX_TIMEOUT_SEC   90

static int g_sock = -1;
static time_t g_last_rx = 0;       /* 最近一次收到平台数据的时刻 */
static int g_manual_dial = 0;      /* 1 = 外部会话前台运行 quectel-CM */
static int g_local_sim = 0;        /* 1 = 本机回环内置模拟平台，跳过 4G 网卡检查 */
static int g_port = 15343;
static char g_ip[64] = "120.27.12.200";
static net_downlink_cb_t g_cb = NULL;
static pthread_mutex_t g_at_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t g_send_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t g_tx_lock = PTHREAD_MUTEX_INITIALIZER;
static int g_modem_info_done = 0;

void net_tx_lock(void)   { pthread_mutex_lock(&g_tx_lock); }
void net_tx_unlock(void) { pthread_mutex_unlock(&g_tx_lock); }

void net_set_manual_dial(int on)
{
    g_manual_dial = on ? 1 : 0;
}

void net_set_local_mode(int on)
{
    g_local_sim = on ? 1 : 0;
}

/* 通过 /dev/ttyUSB2 发送一条 AT 命令并读取响应 */
static int at_query(const char *cmd, char *resp, int resp_size)
{
    int fd, n;
    struct termios opt;
    fd_set rfds;
    struct timeval tv;

    pthread_mutex_lock(&g_at_lock);

    fd = open(AT_PORT, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        pthread_mutex_unlock(&g_at_lock);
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
    tcsetattr(fd, TCSANOW, &opt);
    tcflush(fd, TCIOFLUSH);

    if (write(fd, cmd, strlen(cmd)) < 0) {
        close(fd);
        pthread_mutex_unlock(&g_at_lock);
        return -1;
    }
    memset(resp, 0, (size_t)resp_size);
    {
        int total = 0, elapsed = 0;
        while (elapsed < 2000 && total < resp_size - 1) {
            tv.tv_sec = 0;
            tv.tv_usec = 200000;
            FD_ZERO(&rfds);
            FD_SET(fd, &rfds);
            if (select(fd + 1, &rfds, NULL, NULL, &tv) > 0) {
                n = (int)read(fd, resp + total, (size_t)(resp_size - 1 - total));
                if (n > 0) {
                    total += n;
                    resp[total] = '\0';
                    if (strstr(resp, "ERROR"))
                        break;
                    if (strstr(resp, "OK")) {
                        /* 拨号时 NO CARRIER 可能紧随 OK 到达，稍等片刻一并收齐，
                           避免把“语音被拒”误判成呼出成功 */
                        if (strncmp(cmd, "ATD", 3) == 0 && elapsed < 600 &&
                            strstr(resp, "NO CARRIER") == NULL) {
                            elapsed += 200;
                            continue;
                        }
                        break;
                    }
                }
            }
            elapsed += 200;
        }
    }
    close(fd);
    pthread_mutex_unlock(&g_at_lock);
    return (strstr(resp, "OK") != NULL) ? 0 : -1;
}

/* 获取 4G 网卡 IPv4 地址，兼容 usb0 / wwan0 */
static int get_wwan_ip(char *ip, int size)
{
    const char *ifnames[] = {"usb0", "wwan0"};
    char line[256], addr[32], cmd[96];
    int k, got = -1;

    for (k = 0; k < 2; k++) {
        FILE *fp;
        snprintf(cmd, sizeof(cmd), "ip -4 addr show %s 2>/dev/null", ifnames[k]);
        fp = popen(cmd, "r");
        if (!fp) continue;
        while (fgets(line, sizeof(line), fp)) {
            char *p = strstr(line, "inet ");
            char *q;
            if (!p) continue;
            p += 5;
            q = strchr(p, '/');
            if (!q) q = strchr(p, ' ');
            if (!q) q = p + strlen(p);
            if (q > p && (q - p) < (int)sizeof(addr)) {
                memcpy(addr, p, (size_t)(q - p));
                addr[q - p] = '\0';
                strncpy(ip, addr, (size_t)(size - 1));
                ip[size - 1] = '\0';
                got = 0;
                break;
            }
        }
        pclose(fp);
        if (got == 0) return 0;
    }
    return -1;
}

/* 以独立会话守护方式启动 quectel-CM */
static void launch_quectel_daemon(void)
{
    pid_t pid = fork();
    int devnull, logfd;

    if (pid < 0) return;
    if (pid > 0) return;

    setsid();
    devnull = open("/dev/null", O_RDONLY);
    if (devnull >= 0) {
        dup2(devnull, STDIN_FILENO);
        if (devnull > 2) close(devnull);
    }
    logfd = open("/tmp/quectel-CM.log", O_CREAT | O_WRONLY | O_TRUNC, 0644);
    if (logfd >= 0) {
        dup2(logfd, STDOUT_FILENO);
        dup2(logfd, STDERR_FILENO);
        if (logfd > 2) close(logfd);
    }
    execl(QUECTEL_CM, "quectel-CM", (char *)NULL);
    _exit(127);
}

/* 确保 4G 已拨号获取 IP，必要时启动 quectel-CM */
static int start_quectel(void)
{
    char ip[32] = {0};
    int i;

    if (get_wwan_ip(ip, sizeof(ip)) == 0) {
        notify_log("[NET] usb0/wwan0 already up: %s", ip);
        return 0;
    }
    if (g_manual_dial) {
        fprintf(stderr, "[NET] 4G 网卡无 IP；请在另一会话前台运行 quectel-CM\n");
        return -1;
    }
    notify_log("[NET] starting quectel-CM ...");
    system("killall quectel-CM >/dev/null 2>&1");
    sleep(1);
    launch_quectel_daemon();
    for (i = 0; i < 30; i++) {
        sleep(1);
        if (get_wwan_ip(ip, sizeof(ip)) == 0) {
            notify_log("[NET] 4G got IP: %s", ip);
            return 0;
        }
    }
    fprintf(stderr, "[NET] quectel-CM failed to get IP\n");
    return -1;
}

/* 带超时的 TCP 连接 */
static int connect_timeout(const char *ip, int port, int sec)
{
    int fd, ret = -1, err = 0, flags;
    struct sockaddr_in addr;
    fd_set wfds;
    struct timeval tv;

    fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return -1;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons((unsigned short)port);
    if (inet_aton(ip, &addr.sin_addr) == 0) {
        struct hostent *he = gethostbyname(ip);
        if (!he) { close(fd); return -1; }
        memcpy(&addr.sin_addr, he->h_addr_list[0], (size_t)he->h_length);
    }
    flags = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    if (connect(fd, (struct sockaddr *)&addr, sizeof(addr)) == 0) {
        ret = 0;
    } else if (errno == EINPROGRESS) {
        FD_ZERO(&wfds);
        FD_SET(fd, &wfds);
        tv.tv_sec = sec;
        tv.tv_usec = 0;
        if (select(fd + 1, NULL, &wfds, NULL, &tv) > 0) {
            socklen_t len = sizeof(err);
            if (getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &len) == 0 && err == 0)
                ret = 0;
        }
    }
    fcntl(fd, F_SETFL, flags);
    if (ret != 0) { close(fd); return -1; }
    {
        int on = 1;
        int idle = 10, intvl = 5, cnt = 3;
        setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &on, sizeof(on));
        /* 默认 keepalive 要 2 小时才探测，4G NAT 断链后无法及时感知；
           这里改成 10s 空闲 + 5s 间隔 ×3 次，约 25s 发现对端失联 */
        setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
        setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &intvl, sizeof(intvl));
        setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &cnt, sizeof(cnt));
#ifdef TCP_USER_TIMEOUT
        {
            unsigned int uto = 30000;   /* 发送数据 30s 无确认即判定超时 */
            setsockopt(fd, IPPROTO_TCP, TCP_USER_TIMEOUT, &uto, sizeof(uto));
        }
#endif
    }
    return fd;
}

/* 关闭平台连接并置网络状态为离线 */
static void net_close(void)
{
    pthread_mutex_lock(&g_send_lock);
    if (g_sock >= 0) {
        close(g_sock);
        g_sock = -1;
    }
    g_last_rx = 0;
    pthread_mutex_unlock(&g_send_lock);
    sensors_set_net(0);
}

/* 仅在启动时打印一次 4G 注册/信号/地址信息 */
static void net_modem_info(void)
{
    char resp[256];
    if (at_query("AT+CEREG?\r", resp, sizeof(resp)) == 0)
        printf("[NET] %s", resp);
    if (at_query("AT+CSQ\r", resp, sizeof(resp)) == 0)
        printf("[NET] %s", resp);
    if (at_query("AT+CGPADDR=1\r", resp, sizeof(resp)) == 0)
        printf("[NET] %s", resp);
}

/* 设置平台地址与端口 */
void net_set_server(const char *ip, int port)
{
    g_port = port;
    /* 禁止把 g_ip 自身当源地址做 snprintf（自拷贝属未定义行为，
       会把平台地址冲成空串导致 "connecting to :15343"）；
       ip == NULL 表示保持当前地址不变 */
    if (ip != NULL && ip != g_ip)
        snprintf(g_ip, sizeof(g_ip), "%s", ip);
}

/* 启动 EC20 GNSS（AT+QGPS=1），与 AT 查询共用互斥锁避免抢 /dev/ttyUSB2 */
int net_gps_enable(void)
{
    char resp[256];
    return at_query("AT+QGPS=1\r", resp, sizeof(resp));
}

/* 连接平台：必要时拨号、TCP 连接、置在线 */
int net_init(int port, const char *ip)
{
    net_close();
    net_set_server(ip, port);

    if (!g_local_sim && start_quectel() < 0)
        return -1;

    if (g_log_verbose)
        notify_log("[NET] connecting to %s:%d ...", g_ip, g_port);
    pthread_mutex_lock(&g_send_lock);
    g_sock = connect_timeout(g_ip, g_port, CONNECT_TIMEOUT);
    pthread_mutex_unlock(&g_send_lock);
    if (g_sock < 0) {
        if (g_log_verbose)
            notify_log("[NET] connect failed: %s", strerror(errno));
        sensors_set_net(0);
        return -1;
    }
    notify_log("[NET] connected to platform %s:%d", g_ip, g_port);
    g_last_rx = time(NULL);
    sensors_set_net(1);
    if (!g_local_sim && !g_modem_info_done) {
        g_modem_info_done = 1;
        net_modem_info();
    }
    return 0;
}

/* 线程安全地发送数据到平台，失败断开并返回 -1 */
int net_send_data(const unsigned char *data, int dlen)
{
    int n;

    if (data == NULL || dlen <= 0)
        return -1;
    pthread_mutex_lock(&g_send_lock);
    if (g_sock < 0) {
        pthread_mutex_unlock(&g_send_lock);
        return -1;
    }
#ifdef MSG_NOSIGNAL
    n = (int)send(g_sock, data, (size_t)dlen, MSG_NOSIGNAL);
#else
    n = (int)send(g_sock, data, (size_t)dlen, 0);
#endif
    if (n <= 0) {
        fprintf(stderr, "[NET] send failed: %s\n", strerror(errno));
        close(g_sock);
        g_sock = -1;
        pthread_mutex_unlock(&g_send_lock);
        sensors_set_net(0);
        return -1;
    }
    pthread_mutex_unlock(&g_send_lock);
    return n;
}

int net_is_online(void)
{
    return (g_sock >= 0);
}

/* 距离上次收到平台数据已过去多少秒；未连接/未收到过返回 -1 */
int net_last_rx_age(void)
{
    int sock = g_sock;
    time_t t = g_last_rx;
    if (sock < 0 || t <= 0)
        return -1;
    return (int)(time(NULL) - t);
}

/* 逐行打印 AT 回显（去掉 CR），仅 log on 时输出，便于在串口核实拨号结果 */
static void print_at_resp(const char *tag, const char *resp)
{
    const char *p = resp;
    if (!g_log_verbose)
        return;
    while (p && *p) {
        const char *e = strchr(p, '\n');
        size_t n = e ? (size_t)(e - p) : strlen(p);
        char line[128];
        if (n >= sizeof(line)) n = sizeof(line) - 1;
        memcpy(line, p, n);
        line[n] = '\0';
        while (n > 0 && (line[n - 1] == '\r' || line[n - 1] == ' '))
            line[--n] = '\0';
        if (n > 0)
            notify_log("[NET] %s: %s", tag, line);
        if (!e) break;
        p = e + 1;
    }
    fflush(stdout);
}

/* ATD 拨打报警电话 */
int dial_alarm_phone(const char *number)
{
    char cmd[64], resp[256];
    int ret;

    if (number == NULL || number[0] == '\0')
        return -1;
    snprintf(cmd, sizeof(cmd), "ATD%s;\r", number);
    notify_log("[NET] 发出报警拨号: ATD%s;", number);
    ret = at_query(cmd, resp, sizeof(resp));
    print_at_resp("ATD 回显", resp);
    if (strstr(resp, "NO CARRIER"))
        notify_log("[NET] 拨号被网络拒绝(NO CARRIER)，请检查 SIM 是否开通语音主叫");
    fflush(stdout);
    return ret;
}

/* ATH 挂断报警电话 */
int hangup_phone(void)
{
    char resp[256];
    int ret = at_query("ATH\r", resp, sizeof(resp));
    notify_log("[NET] 报警解除，已挂断 ATH");
    print_at_resp("ATH 回显", resp);
    return ret;
}

/* 注册平台下行帧回调 */
void net_set_downlink_callback(net_downlink_cb_t cb)
{
    g_cb = cb;
}

/* 调试用：打印一帧原始十六进制，定位平台下行帧格式/校验问题 */
static void dump_frame_hex(const char *tag, const unsigned char *buf, int len)
{
    char line[256];
    int i, pos = 0;

    pos += snprintf(line + pos, sizeof(line) - pos, "%s len=%d:", tag, len);
    for (i = 0; i < len && i < 64 && pos < (int)sizeof(line) - 4; i++)
        pos += snprintf(line + pos, sizeof(line) - pos, " %02X", buf[i]);
    notify_log("%s", line);
}

/* 以 buf[0] 为起始 7E，依次尝试每个后续 7E 作为帧尾解析。
 * 1) 先按标准帧解析（22B头 + body + XOR校验 + 7E，支持 7D 转义）；
 * 2) 失败则按平台实测“无校验命令帧”解析（7E + 22B头 + body + 7E）。
 * 平台下行帧可能把校验字节 0x7E 原样发出而未转义，此时首个 7E 只是数据
 * 字节而非帧尾，因此需向后继续尝试。
 * 解析成功返回帧尾下标 end；失败返回 -1。*need_more=1 表示尚待后续字节。 */
static int find_frame_end(const unsigned char *buf, int len,
                          unsigned short *msg_id, unsigned short *serial,
                          unsigned char *body, int *body_len, int body_cap,
                          int *need_more)
{
    int end, i, cand = 1, tries = 0;

    *need_more = 0;
    for (;;) {
        end = -1;
        for (i = cand; i < len; i++) {
            if (buf[i] == 0x7E) { end = i; break; }
        }
        if (end < 0) {
            *need_more = 1;
            return -1;
        }
        if (proto_parse_frame(buf, end + 1, msg_id, serial,
                              body, body_len, body_cap) == 0 ||
            proto_parse_frame_nock(buf, end + 1, msg_id, serial,
                                   body, body_len, body_cap) == 0)
            return end;
        cand = end + 1;
        tries++;
        if (tries >= 8 || cand >= PROTO_MAX_FRAME)
            return -1;   /* 尝试次数/窗口超限，交由调用方重新同步 */
    }
}

/* 把接收缓冲中完整的 7E 帧逐一解析并回调 */
static void process_rx_buffer(unsigned char *buf, int *plen)
{
    int start, end, i, need_more;
    unsigned short msg_id = 0, serial = 0;
    unsigned char body[512];
    int body_len = 0;
    static int last_wait_len = -1;

    while (*plen > 0) {
        start = -1;
        for (i = 0; i < *plen; i++) {
            if (buf[i] == 0x7E) { start = i; break; }
        }
        if (start < 0) {
            *plen = 0;
            return;
        }
        if (start > 0) {
            memmove(buf, buf + start, (size_t)(*plen - start));
            *plen -= start;
        }
        /* 起始处连续两个 7E（上一帧残留帧尾 + 本帧帧头）：跳过多余的一个重新同步 */
        if (*plen >= 2 && buf[0] == 0x7E && buf[1] == 0x7E) {
            memmove(buf, buf + 1, (size_t)(*plen - 1));
            (*plen)--;
            last_wait_len = -1;
            continue;
        }

        end = find_frame_end(buf, *plen, &msg_id, &serial,
                             body, &body_len, (int)sizeof(body), &need_more);
        if (end < 0) {
            if (need_more) {
                if (g_log_verbose && last_wait_len != *plen) {
                    last_wait_len = *plen;
                    dump_frame_hex("[NET] 帧未收全或校验不符，等待后续数据", buf, *plen);
                }
                if (*plen > RECV_BUF_SIZE / 2) {
                    memmove(buf, buf + *plen - 1, 1);
                    *plen = 1;
                }
                return;
            }
            /* 无法解析且无可用帧尾：丢弃起始 7E，前移 1 字节重新同步 */
            memmove(buf, buf + 1, (size_t)(*plen - 1));
            (*plen)--;
            last_wait_len = -1;
            continue;
        }

        last_wait_len = -1;
        if (g_log_verbose) {
            notify_log("[NET] recv frame id=0x%04X serial=%u body=%d",
                       msg_id, (unsigned int)serial, body_len);
            if (body_len > 0)
                dump_frame_hex("[NET] recv body", body, body_len);
        }
        if (g_cb != NULL)
            g_cb(msg_id, serial, body, body_len);
        memmove(buf, buf + end + 1, (size_t)(*plen - end - 1));
        *plen -= (end + 1);
    }
}

/* 重新连接平台：无 4G IP 时先重启 quectel-CM */
static int net_reconnect(void)
{
    char ip[32] = {0};

    if (g_log_verbose)
        notify_log("[NET] reconnecting ...");
    net_close();
    if (!g_local_sim && !g_manual_dial && get_wwan_ip(ip, sizeof(ip)) != 0) {
        if (g_log_verbose)
            notify_log("[NET] 4G 网卡无 IP，重启 quectel-CM");
        system("killall quectel-CM >/dev/null 2>&1");
        sleep(2);
    }
    return net_init(g_port, NULL);   /* 保持原平台 IP，避免自拷贝 */
}

/* 收包 / 重连 / 心跳线程主体 */
void net_thread(void)
{
    unsigned char rx[RECV_BUF_SIZE];
    int rx_len = 0;
    unsigned char hb[PROTO_MAX_FRAME];
    time_t last_hb = 0;
    struct timeval tv;
    fd_set rfds;
    int n, maxfd;

    memset(rx, 0, sizeof(rx));

    while (1) {
        if (g_sock < 0) {
            if (net_reconnect() != 0) {
                sleep(3);
                continue;
            }
            sleep(1);   /* 等待平台侧状态同步 */
        }

        maxfd = (g_sock >= 0) ? g_sock + 1 : 0;
        if (maxfd == 0) { sleep(1); continue; }

        FD_ZERO(&rfds);
        pthread_mutex_lock(&g_send_lock);
        if (g_sock >= 0) FD_SET(g_sock, &rfds);
        pthread_mutex_unlock(&g_send_lock);

        tv.tv_sec = 0;
        tv.tv_usec = 200000;
        n = select(maxfd, &rfds, NULL, NULL, &tv);
        if (n > 0) {
            pthread_mutex_lock(&g_send_lock);
            if (g_sock >= 0 && FD_ISSET(g_sock, &rfds)) {
                n = (int)recv(g_sock, rx + rx_len,
                              (size_t)(RECV_BUF_SIZE - rx_len - 1), 0);
            } else {
                n = 0;
            }
            pthread_mutex_unlock(&g_send_lock);

            if (n == 0) {
                notify_log("[NET] platform closed the connection");
                net_close();
                sleep(1);
                continue;
            }
            if (n < 0) {
                if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                    if (g_log_verbose)
                        notify_log("[NET] recv error: %s", strerror(errno));
                    net_close();
                }
            } else {
                g_last_rx = time(NULL);
                rx_len += n;
                rx[rx_len] = '\0';
                process_rx_buffer(rx, &rx_len);
            }
        }

        /* 4G NAT 掉线时对端不会发 FIN，本地 send() 仍成功、socket 看似正常；
           若长时间收不到平台任何应答（0x8001 等），主动断开重连 */
        if (!g_local_sim && net_is_online() && g_last_rx > 0) {
            time_t now = time(NULL);
            if (now - g_last_rx > RX_TIMEOUT_SEC) {
                notify_log("[NET] 超过 %d 秒未收到平台任何数据（最后 %ld 秒前），判定链路失效，主动重连",
                           RX_TIMEOUT_SEC, (long)(now - g_last_rx));
                net_close();
                sleep(1);
                continue;
            }
        }

        /* 每 30s 发一次 0x0002 心跳，保持平台在线与链路探测 */
        if (net_is_online()) {
            time_t now = time(NULL);
            if (last_hb == 0 || now - last_hb >= 30) {
                int hlen = proto_build_heartbeat(hb, (int)sizeof(hb));
                if (hlen > 0 && net_send_data(hb, hlen) == hlen) {
                    last_hb = now;
                    if (g_log_verbose)
                        notify_log("[NET] heartbeat 0x0002 sent");
                }
            }
        } else {
            last_hb = 0;
        }
    }
}
