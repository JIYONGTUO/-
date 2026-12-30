#ifndef SAFETY_HMI_H
#define SAFETY_HMI_H

/*
 * hmi.h —— 本地人机交互：按键 + LED 数码管（成员5 实现）
 *
 * 硬件：ZLG72128（I2C，SW8=A8/A9），insmod key-zlg72128.ko，
 *       按键 input 子系统 /dev/input/eventX（设备名 i2cKEY），
 *       数码管字符设备 /dev/zlg72128-0（ioctl 写段码）。
 * 功能（需求 FR-06）：
 *   - 按键 * 前翻 / # 后翻，数码管显示对应传感器/执行器状态项；
 *   - 数码管不能显示汉字/字母 -> 翻页时控制台同步打印“数据类型 + 数据值”；
 *   - 10 秒无按键 -> 缺省轮播：每项显示 3 秒，轮播期间控制台不输出；
 *   - 任一按键后退出缺省、恢复手动翻页并重新计时。
 */

#include "common.h"
#include "sensor.h"
#include "alarm.h"

/* 数码管显示项（顺序即缺省轮播顺序；可按需增删，但保持 HMI_ITEM_COUNT 在末尾） */
typedef enum {
    HMI_ITEM_FLAME = 0,   /* 火焰 */
    HMI_ITEM_GAS,         /* 可燃气体 */
    HMI_ITEM_ALCOHOL,     /* 酒精 */
    HMI_ITEM_LIGHT,       /* 光照 */
    HMI_ITEM_TEMP,        /* 温度 */
    HMI_ITEM_GPS,         /* GPS 状态/经纬度 */
    HMI_ITEM_NET,         /* 网络状态 */
    HMI_ITEM_FAN,         /* 风扇/继电器 */
    HMI_ITEM_BUZZER,      /* 蜂鸣器 */
    HMI_ITEM_ALARM,       /* 报警状态/报警标志 */
    HMI_ITEM_COUNT
} hmi_item_t;

/* 初始化按键/数码管设备（打开 input 设备等），成功 0，失败 -1 */
int  hmi_init(void);

/* 按键扫描 + 数码管显示线程主体（由 main 以 pthread 启动，内部死循环） */
void hmi_key_scan_thread(void);

/* 显示指定项：force_console=1 时同步在控制台打印类型与值（翻页/手动模式） */
void hmi_show_item(hmi_item_t item, int force_console);

/* 重置 10s 空闲计时器（有按键时调用） */
void hmi_reset_idle_timer(void);

#endif /* SAFETY_HMI_H */
