#ifndef SAFETY_LED_STATUS_H
#define SAFETY_LED_STATUS_H

/*
 * led_status.h —— 运行状态指示灯（成员4 实现）
 *
 * 使用 RGB 三色灯驱动 /dev/led（fs6818_led.ko，主设备号 500），
 * 通过 ioctl(LED_ON/LED_OFF, &color) 控制颜色与亮灭。
 *
 * 四种模式（严格按需求 FR-08，单位 ms）：
 *   STARTUP:       绿 200 -> 灭 300
 *   NORMAL:        绿 200 -> 灭 1000
 *   ALARM:         红100->灭50->红100->灭50->绿100->灭50->绿100->灭50
 *                  ->蓝100->灭50->蓝100->灭350
 *   ALARM_OFFLINE: 红300->灭200->绿300->灭200->蓝300->灭200
 *
 * 优先级：ALARM_OFFLINE > ALARM > NORMAL > STARTUP。
 */

#include "common.h"

typedef enum {
    LED_MODE_STARTUP = 0,       /* ① 启动状态 */
    LED_MODE_NORMAL,            /* ② 正常运行 */
    LED_MODE_ALARM,             /* ③ 报警状态 */
    LED_MODE_ALARM_OFFLINE      /* ④ 报警且无网络 / GPS 采集不到 */
} led_mode_t;

/* 打开 /dev/led（失败返回 -1，打印原因） */
int  status_led_init(void);

/* 切换状态灯模式（任意线程可调用，立即生效） */
void status_led_set(led_mode_t mode);

/* 查询当前模式 */
led_mode_t status_led_get(void);

/* 状态灯时序循环线程主体（由 main 以 pthread 启动，内部死循环） */
void status_led_thread(void);

#endif /* SAFETY_LED_STATUS_H */
