#ifndef SAFETY_SIM_PLATFORM_H
#define SAFETY_SIM_PLATFORM_H

/*
 * sim_platform.h —— 内置模拟平台（C 实现，替代原 tools/mock_platform.py）
 *
 * 仅在 local 模式（/team/safety_monitor 127.0.0.1 15343 local）下启动：
 *   - 监听 127.0.0.1:15343，等待本程序 net 线程回环接入；
 *   - cmd 中 sim <子命令> 组装 7E 下行帧（0x8811/0x8812/0x8813/0x8818/0x8819）
 *     发给本程序，由 net 线程解析并触发 alarm_handle_downlink()；
 *   - 同时回收终端上行的 0x0200/0x0001/0x0019/0x0002，便于 log on 时查看。
 */

int  sim_platform_start(int port);              /* 启动模拟平台服务端 */
int  sim_platform_send(unsigned short msg_id, const unsigned char *body, int body_len); /* 下发一帧 */
int  sim_platform_connected(void);              /* 终端是否已接入 */
void sim_platform_stop(void);                   /* 停止模拟平台 */

#endif /* SAFETY_SIM_PLATFORM_H */
