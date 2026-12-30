/*
 * sim_platform.c —— 内置模拟平台（C 实现，替代原 Python 脚本）
 *
 * 与原 tools/mock_platform.py 行为一致：
 *   帧结构 7E | 22B 头 | body | XOR 校验 | 7E，大端，7E->7D 02、7D->7D 01 转义；
 *   终端手机号/ID BCD 取 TERMINAL_PHONE_STR（091111222200）。
 * 区别：作为安全监控终端进程内的线程运行，无需虚拟机、无需额外进程，
 *       Xshell 的 cmd> 即可下发全部模拟平台指令。
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <pthread.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

#include "sim_platform.h"
#include "common.h"
#include "proto.h"

#define FRAME_HEAD   0x7E
#define ESCAPE_FLAG  0x7D

static int g_srv_fd = -1;
static int g_cli_fd = -1;
static unsigned short g_serial = 0x0100;
static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;

/* 大端写 2 字节 */
static void put_u16(unsigned char *p, unsigned int v)
{
    p[0] = (unsigned char)((v >> 8) & 0xff);
    p[1] = (unsigned char)(v & 0xff);
}

/* 把终端号字符串转 6 字节 BCD */
static int terminal_bcd(unsigned char out[6])
{
    const char *s = TERMINAL_PHONE_STR;
    int i, a, b;

    if (strlen(s) != 12)
        return -1;
    for (i = 0; i < 6; i++) {
        a = s[i * 2] - '0';
        b = s[i * 2 + 1] - '0';
        if (a < 0 || a > 9 || b < 0 || b > 9)
            return -1;
        out[i] = (unsigned char)((a << 4) | b);
    }
    return 0;
}

/* 组一帧 7E | 22B头 | body | XOR | 7E（含转义），返回帧长，失败 -1 */
static int build_frame(unsigned short msg_id, const unsigned char *body,
                       int body_len, unsigned char *out, int out_size)
{
    unsigned char raw[512];
    unsigned char phone[6];
    unsigned char chk = 0;
    int raw_len, i, j;

    if (body_len < 0 || 22 + body_len + 3 > (int)sizeof(raw))
        return -1;
    memset(phone, 0, sizeof(phone));
    terminal_bcd(phone);

    pthread_mutex_lock(&g_lock);
    g_serial++;
    put_u16(raw + 0, msg_id);
    put_u16(raw + 2, (unsigned int)body_len);
    memcpy(raw + 4, phone, 6);
    memcpy(raw + 10, phone, 6);
    put_u16(raw + 16, g_serial);
    memset(raw + 18, 0, 4);
    pthread_mutex_unlock(&g_lock);
    if (body_len > 0)
        memcpy(raw + 22, body, (size_t)body_len);

    raw_len = 22 + body_len;
    for (i = 0; i < raw_len; i++)
        chk ^= raw[i];
    raw[raw_len++] = chk;

    if (2 + raw_len * 2 > out_size)
        return -1;
    out[0] = FRAME_HEAD;
    for (i = 0, j = 1; i < raw_len; i++) {
        if (raw[i] == FRAME_HEAD) {
            out[j++] = ESCAPE_FLAG;
            out[j++] = 0x02;
        } else if (raw[i] == ESCAPE_FLAG) {
            out[j++] = ESCAPE_FLAG;
            out[j++] = 0x01;
        } else {
            out[j++] = raw[i];
        }
    }
    out[j++] = FRAME_HEAD;
    return j;
}

/* 向已接入的终端发一帧下行消息 */
int sim_platform_send(unsigned short msg_id, const unsigned char *body, int body_len)
{
    unsigned char frame[PROTO_MAX_FRAME];
    int len, n, fd;

    len = build_frame(msg_id, body, body_len, frame, (int)sizeof(frame));
    if (len <= 0)
        return -1;
    pthread_mutex_lock(&g_lock);
    fd = g_cli_fd;
    if (fd >= 0)
        n = (int)send(fd, frame, (size_t)len, 0);
    else
        n = -1;
    pthread_mutex_unlock(&g_lock);
    return (n == len) ? 0 : -1;
}

/* 终端是否已接入模拟平台 */
int sim_platform_connected(void)
{
    int on;
    pthread_mutex_lock(&g_lock);
    on = (g_cli_fd >= 0);
    pthread_mutex_unlock(&g_lock);
    return on;
}

/* 回收终端上行帧：默认静默，log on 时打印简要信息 */
static void sim_rx_loop(int fd)
{
    unsigned char buf[2048];
    int len = 0;
    int i, start, end;
    unsigned char body[512];
    unsigned short msg_id, serial;
    int body_len;

    while (1) {
        int n = (int)recv(fd, buf + len, sizeof(buf) - (size_t)len - 1, 0);
        if (n <= 0)
            break;
        len += n;
        while (1) {
            start = -1;
            for (i = 0; i < len; i++) {
                if (buf[i] == FRAME_HEAD) { start = i; break; }
            }
            if (start < 0) { len = 0; break; }
            if (start > 0) {
                memmove(buf, buf + start, (size_t)(len - start));
                len -= start;
            }
            end = -1;
            for (i = 1; i < len; i++) {
                if (buf[i] == FRAME_HEAD) { end = i; break; }
            }
            if (end < 0) {
                if (len > 1024) len = 0;
                break;
            }
            /* 把完整 7E 帧（含转义）直接交给协议解析器 */
            {
                unsigned char fr[1100];
                int flen = end - start + 1;
                if (flen > (int)sizeof(fr)) flen = (int)sizeof(fr);
                memcpy(fr, buf + start, (size_t)flen);
                if (proto_parse_frame(fr, flen, &msg_id, &serial,
                                      body, &body_len, (int)sizeof(body)) == 0 &&
                    g_log_verbose) {
                    if (msg_id == 0x0001 || msg_id == 0x0019) {
                        if (body_len >= 5)
                            notify_log("[模拟平台] 收到应答 0x%04X ack_id=0x%04X result=%u",
                                       msg_id,
                                       (unsigned int)((body[2] << 8) | body[3]),
                                       (unsigned int)body[4]);
                        else
                            notify_log("[模拟平台] 收到应答 0x%04X", msg_id);
                    } else if (msg_id == 0x0200 && body_len >= 8) {
                        unsigned int alarm = ((unsigned int)body[0] << 24) |
                                             ((unsigned int)body[1] << 16) |
                                             ((unsigned int)body[2] << 8) | body[3];
                        unsigned int status = ((unsigned int)body[4] << 24) |
                                              ((unsigned int)body[5] << 16) |
                                              ((unsigned int)body[6] << 8) | body[7];
                        notify_log("[模拟平台] 收到 0x0200 alarm=0x%08x status=0x%08x",
                                   alarm, status);
                    } else {
                        notify_log("[模拟平台] 收到 0x%04X serial=%u body=%d",
                                   msg_id, (unsigned int)serial, body_len);
                    }
                }
            }
            memmove(buf, buf + end + 1, (size_t)(len - end - 1));
            len -= (end + 1);
        }
    }
}

/* 模拟平台线程：accept 终端并循环收帧 */
static void *sim_thread_main(void *arg)
{
    (void)arg;
    while (1) {
        int fd = accept(g_srv_fd, NULL, NULL);
        if (fd < 0) {
            if (errno == EINTR) continue;
            usleep(200000);
            continue;
        }
        pthread_mutex_lock(&g_lock);
        g_cli_fd = fd;
        pthread_mutex_unlock(&g_lock);
        notify_log("[模拟平台] 终端已接入");
        sim_rx_loop(fd);
        pthread_mutex_lock(&g_lock);
        if (g_cli_fd == fd) g_cli_fd = -1;
        pthread_mutex_unlock(&g_lock);
        close(fd);
    }
    return NULL;
}

/* 在 127.0.0.1:port 启动模拟平台服务端 */
int sim_platform_start(int port)
{
    struct sockaddr_in addr;
    int on = 1;
    pthread_t tid;

    if (g_srv_fd >= 0)
        return 0;
    g_srv_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (g_srv_fd < 0)
        return -1;
    setsockopt(g_srv_fd, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons((unsigned short)port);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (bind(g_srv_fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        close(g_srv_fd);
        g_srv_fd = -1;
        return -1;
    }
    if (listen(g_srv_fd, 1) < 0) {
        close(g_srv_fd);
        g_srv_fd = -1;
        return -1;
    }
    if (pthread_create(&tid, NULL, sim_thread_main, NULL) != 0) {
        close(g_srv_fd);
        g_srv_fd = -1;
        return -1;
    }
    pthread_detach(tid);
    return 0;
}

/* 关闭模拟平台服务端与客户端连接 */
void sim_platform_stop(void)
{
    pthread_mutex_lock(&g_lock);
    if (g_cli_fd >= 0) { close(g_cli_fd); g_cli_fd = -1; }
    if (g_srv_fd >= 0) { close(g_srv_fd); g_srv_fd = -1; }
    pthread_mutex_unlock(&g_lock);
}
