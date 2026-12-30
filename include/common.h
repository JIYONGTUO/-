#ifndef SAFETY_COMMON_H
#define SAFETY_COMMON_H

/*
 * 勘探现场安全监控终端 —— 公共定义（成员1 冻结，全员引用）
 * 依据：地质勘探版 - 车载定位数据协议 V2.1 / 数据指令_地质勘探版.txt
 *
 * 整合说明（2026-12-26）：
 *   终端号默认沿用已在平台 120.27.12.200:15343 实测在线的 091111222200；
 *   如需按 V2.1 文档末字节 01（091111222201），编译时加 -DUSE_TERMINAL_201。
 *   0x0200 时间字段按已验证的平台规则填 UTC（北京时间 -8），平台入库自动 +8 显示，
 *   与《数据指令_地质勘探版.txt》注8一致。
 */

#include <stdint.h>
#include <stddef.h>

#ifdef USE_TERMINAL_201
#define TERMINAL_PHONE_STR   "091111222201"
#define TERMINAL_ID_STR      "091111222201"
#else
#define TERMINAL_PHONE_STR   "091111222200"
#define TERMINAL_ID_STR      "091111222200"
#endif

/* ---------------- 0x0200 报警标志位（DWORD） ---------------- */
#define ALARM_FLAG_EMERGENCY     (1u << 0)   /* 紧急报警 */
#define ALARM_FLAG_OVERSPEED     (1u << 1)   /* 超速报警 */
#define ALARM_FLAG_FATIGUE       (1u << 2)   /* 疲劳驾驶 */
#define ALARM_FLAG_GNSS_FAULT    (1u << 4)   /* GNSS 模块故障 */
#define ALARM_FLAG_GNSS_ANT_OPEN (1u << 5)   /* GNSS 天线未接 */
#define ALARM_FLAG_BUZZER        (1u << 15)  /* 蜂鸣器报警 */
#define ALARM_FLAG_LIGHT_FLASH   (1u << 16)  /* 光闪烁 */
#define ALARM_FLAG_FLAME         (1u << 17)  /* 火焰报警 */
#define ALARM_FLAG_GAS           (1u << 18)  /* 可燃气体报警 */
#define ALARM_FLAG_ALCOHOL       (1u << 19)  /* 酒精报警 */
#define ALARM_FLAG_LIGHT_ABNORM  (1u << 20)  /* 光照异常 */
#define ALARM_FLAG_TEMP_ABNORM   (1u << 21)  /* 温度异常（本地扩展） */

/* 本课题的报警事件掩码（用于 alarm_active 判定） */
#define ALARM_EVENT_MASK (ALARM_FLAG_EMERGENCY  | ALARM_FLAG_FATIGUE     | \
                          ALARM_FLAG_FLAME      | ALARM_FLAG_GAS         | \
                          ALARM_FLAG_ALCOHOL    | ALARM_FLAG_LIGHT_ABNORM | \
                          ALARM_FLAG_TEMP_ABNORM)

/* ---------------- 0x0200 状态位（DWORD） ---------------- */
#define STATUS_FLAG_ACC          (1u << 0)   /* ACC 关/开 */
#define STATUS_FLAG_LOCATED      (1u << 1)   /* 1=定位 */
#define STATUS_FLAG_SOUTH        (1u << 2)   /* 1=南纬 */
#define STATUS_FLAG_WEST         (1u << 3)   /* 1=西经 */
#define STATUS_FLAG_IDLE         (1u << 4)   /* 1=停运状态 */
#define STATUS_FLAG_ENCRYPTED    (1u << 5)   /* 经纬度加密 */
#define STATUS_FLAG_SAMPLE_DOOR  (1u << 22)  /* 样品箱门打开 */
#define STATUS_FLAG_FAN          (1u << 23)  /* 风扇（通风排险） */
#define STATUS_FLAG_RELAY        (1u << 24)  /* 继电器（消防联动） */
#define STATUS_FLAG_ACCESS_OK    (1u << 25)  /* 准入通过 */
#define STATUS_FLAG_CABIN_DOOR   (1u << 26)  /* 仪器舱门打开 */
#define STATUS_FLAG_CORE_LOCK    (1u << 27)  /* 岩芯箱锁打开 */

/* ---------------- 附加信息项 ID ---------------- */
#define ATTACH_ID_MILEAGE        0x01        /* 里程，DWORD，1/10 km */
#define ATTACH_ID_EXT_STATUS     0x03        /* 第5课时扩展字段，DWORD */
#define ATTACH_ID_SAMPLE_TEMP    0xE1        /* 样品箱温度，WORD，有符号 1/100 ℃ 补码 */

#define SAFETY_ARRAY_SIZE(a)     (sizeof(a) / sizeof((a)[0]))

/* 调试日志开关（cmd 中 log on/off 控制，默认 0）：
   0 = 仅命令输出与事件日志（报警/拨号/下行指令），无周期刷屏；
   1 = 额外显示收帧、平台应答、AT 回显等调试信息 */
extern int g_log_verbose;

/* 异步事件日志：从子线程输出时自动换行并重绘 cmd> 提示符 */
void notify_log(const char *fmt, ...);

#endif /* SAFETY_COMMON_H */
