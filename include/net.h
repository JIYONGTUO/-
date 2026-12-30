#ifndef SAFETY_NET_H
#define SAFETY_NET_H

/*
 * net.h —— 4G 网络通信、平台 TCP 长连接与报警电话
 *
 * 约定：
 *   - 平台为 TCP 服务器端（120.27.12.200:15343），本终端为客户端；
 *   - net_thread() 维护连接、断线重连、接收 7E 下行帧并回调；
 *   - 联网状态变化时调用 sensors_set_net() 供状态灯/协议使用。
 */

#include "common.h"

/* 下行帧回调：msg_id/serial 来自消息头，body/body_len 为已反转义、校验通过的消息体 */
typedef void (*net_downlink_cb_t)(unsigned short msg_id, unsigned short serial,
                                  const unsigned char *body, int body_len);

int  net_init(int port, const char *ip);
void net_set_server(const char *ip, int port);
int  net_gps_enable(void);
int  net_send_data(const unsigned char *data, int dlen);
int  net_is_online(void);
int  net_last_rx_age(void);   /* 距上次收到平台数据秒数；未连接/未收到返回 -1 */
int  dial_alarm_phone(const char *number);
int  hangup_phone(void);
void net_set_downlink_callback(net_downlink_cb_t cb);
void net_set_manual_dial(int on);
void net_set_local_mode(int on);   /* 1=本机回环模拟平台，跳过 4G 网卡检查/拨号 */
void net_thread(void);

/* 组帧+发送互斥锁，避免 app 周期上报与 uppath 回放交错 */
void net_tx_lock(void);
void net_tx_unlock(void);

#endif /* SAFETY_NET_H */
