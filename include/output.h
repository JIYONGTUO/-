#ifndef SAFETY_OUTPUT_H
#define SAFETY_OUTPUT_H

/*
 * output.h —— 本地声报警 / 执行器输出（成员4 实现，alarm_output.c）
 *
 *   - 蜂鸣器：fs6818_pwm（/dev/pwm）或 Arduino beep_driver
 *   - 风扇/继电器：relay_driver（misc 设备 /dev/relay，PG8）
 *
 * 调用方：成员1 的报警状态机（alarm_update / alarm_handle_downlink）、main 初始化。
 */

#include "common.h"

/* 打开蜂鸣器/继电器设备，失败返回 -1 */
int  alarm_output_init(void);

/* 蜂鸣器：1=响，0=停 */
void buzzer_set(int on);
int  buzzer_is_on(void);

/* 风扇/继电器：1=打开（通风/消防联动），0=关闭 */
void fan_set(int on);
int  fan_is_on(void);

#endif /* SAFETY_OUTPUT_H */
