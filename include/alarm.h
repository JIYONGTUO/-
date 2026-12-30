#ifndef SAFETY_ALARM_H
#define SAFETY_ALARM_H

/*
 * alarm.h —— 报警判定、状态机与平台下行处理
 *
 * 数据流：
 *   app 线程每秒调用 alarm_update(sensor_t*, alarm_state_t*)
 *   -> 按本板实测阈值生成 0x0200 报警标志/状态位
 *   -> 联动本地输出（蜂鸣器/风扇）与报警电话；返回 1 时立即上报 0x0200
 *   net 线程收到平台下行 -> proto_parse_frame -> alarm_handle_downlink()
 *   -> 执行指令并回 0x0001 / 0x0019 应答
 */

#include "common.h"
#include "sensor.h"

typedef struct {
    unsigned int alarm_flags;   /* 报警标志，位定义见 common.h */
    unsigned int status_flags;  /* 状态位 */
    int  alarm_active;          /* 1=至少有一个报警事件 */
    int  fan_on;                /* 1=风扇已打开 */
    int  buzzer_on;             /* 1=蜂鸣器正在响 */
} alarm_state_t;

void alarm_state_init(void);

/* 周期调用：更新报警状态和本地输出；返回1表示状态发生变化 */
int  alarm_update(const sensor_t *s, alarm_state_t *st);

void alarm_get_state(alarm_state_t *out);
int  alarm_is_active(void);

/* 平台下行接入点：msg_id/serial 来自消息头，body/body_len 为已校验反转义的消息体 */
void alarm_handle_downlink(unsigned short msg_id, unsigned short serial,
                           const unsigned char *body, int body_len);

/* 平台下发/本地配置接口 */
const char *alarm_get_phone_number(void);  /* 当前报警电话 */
int alarm_get_temp_upper(void);            /* 温度上限（0.01℃） */
int alarm_get_temp_lower(void);            /* 温度下限（0.01℃） */
int alarm_get_work_state(void);            /* 作业状态 0/1/2 */

#endif /* SAFETY_ALARM_H */
