#ifndef SAFETY_PROTO_H
#define SAFETY_PROTO_H

/*
 * proto.h —— 车载定位数据协议 V2.1 编解码（protocol.c）
 *
 * 帧结构：7E | 消息头(22B) | 消息体(n) | 校验码(1B) | 7E
 *   - 字节序：大端
 *   - 校验码：从消息ID起逐字节异或，到校验码前一字节（首尾 7E 不参与）
 *   - 转义：发送时 7E -> 7D 02、7D -> 7D 01；接收时反向还原
 *   - 消息头：消息ID(2) 消息体属性(2) 终端手机号BCD(6) 终端ID BCD(6)
 *             消息流水号(2) 消息包封装项(4，无分包填 0)
 *   - 终端号：见 common.h（默认 091111222200，可编译切换 091111222201）
 */

#include "common.h"
#include "sensor.h"
#include "alarm.h"

#define PROTO_MAX_FRAME  1024   /* 单帧最大长度（含转义后） */

/*
 * 封装 0x0200 位置报警汇报并完成 校验+转义，输出完整 7E 帧。
 * 消息体：位置基本信息 28B（报警标志/状态/纬度/经度/高程/速度/方向/时间 BCD6）
 *        + 附加信息项（0x01 里程 DWORD、0xE1 样品箱温度 WORD 有符号 1/100℃ 补码）
 * 时间来源：GPS UTC 日期/时间优先；uppath 回放时把北京时间减 8h 转 UTC；
 *          否则取系统当前 UTC 时间。
 * 返回：帧长度（>0）；失败 -1。建议 out_size >= 256。
 */
int proto_build_0200(const sensor_t *s, const alarm_state_t *st,
                     unsigned char *out, int out_size);

/*
 * 封装应答类消息，输出完整 7E 帧：
 *   ack_id = 0x0019 -> 输出 0x0019 温度阈值设置应答
 *       （体长 9：应答流水号WORD + 应答ID WORD(8819) + 结果BYTE + 上限WORD + 下限WORD）
 *   ack_id 为其它值 -> 输出 0x0001 终端通用应答（体长 5：流水号 + 应答ID + 结果）
 * 返回：帧长度（>0）；失败 -1。
 */
int proto_build_ack(unsigned short ack_serial, unsigned short ack_id,
                    unsigned char result, int temp_upper, int temp_lower,
                    unsigned char *out, int out_size);

/* 封装 0x0002 终端心跳（无消息体）；返回帧长度，失败 -1 */
int proto_build_heartbeat(unsigned char *out, int out_size);

/*
 * 解析一条完整 7E 帧（首字节 7E、末字节 7E）：
 *   反转义 -> 校验校验码 -> 提取 消息ID / 消息流水号 / 消息体
 * 返回：0 成功；-1 帧格式/校验/长度错误。
 */
int proto_parse_frame(const unsigned char *frame, int len,
                      unsigned short *msg_id, unsigned short *serial,
                      unsigned char *body, int *body_len, int body_cap);

/*
 * 兼容解析平台下发的“无校验”命令帧（实测平台 0x8811~0x8819 下行如此）：
 *   7E | 22B 消息头 | 消息体(body_len) | 7E   （无 1B 校验、无 7D 转义）
 * 判据：消息ID 高字节必须为 0x88，且帧长 == 24 + body_len。
 * 返回：0 成功；-1 不匹配。
 */
int proto_parse_frame_nock(const unsigned char *frame, int len,
                           unsigned short *msg_id, unsigned short *serial,
                           unsigned char *body, int *body_len, int body_cap);

/* 最近一次成功解析是否走了无校验兜底（真实平台下发帧）；标准帧返回 0 */
int proto_last_frame_nock(void);

#endif /* SAFETY_PROTO_H */
