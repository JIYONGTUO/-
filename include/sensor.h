#ifndef SAFETY_SENSOR_H
#define SAFETY_SENSOR_H

/*
 * sensor.h —— 传感器采集模块（成员5 实现）
 *
 * 采集对象：
 *   火焰  AD3（adc_driver，adc_test 选项 F）
 *   烟雾/可燃气体 AD4（选项 S）
 *   酒精  AD1（选项 A）
 *   光照  AD2（选项 L）
 *   温度  LM75A（I2C）
 *   GPS 由 gps_task 线程通过 sensors_set_gnss() 更新
 *   网络状态由 net 模块通过 sensors_set_net() 更新
 *
 * 线程约定：本模块内部加锁保证快照读写安全。
 */

#include "common.h"

typedef struct {
    float  flame;    /* 火焰传感器（AD3），换算后数值（默认 0~1.8V） */
    float  gas;      /* MQ-5 烟雾/可燃气体（AD4），电压 V */
    float  alcohol;  /* MQ3 酒精（AD1），电压 V */
    float  light;    /* 光敏（AD2），电压 V */
    float  temp;     /* LM75A 样品箱温度，℃ */
    int    gps_ok;   /* 1=GPS 定位有效，0=未定位 */
    double lat;      /* 纬度，十进制度（北纬为正） */
    double lon;      /* 经度，十进制度（东经为正） */
    int    net_ok;   /* 1=4G 网络在线，0=离线 */

    /* ---- 0x0200 位置报文扩展，默认 0；uppath 回放时由 cmd.c 填充 ---- */
    double alt;      /* 高程，m */
    double speed;    /* 速度，km/h */
    int    course;   /* 航向/方向，0~359 */
    double mileage;  /* 累计里程，km（附加项 0x01 按 1/10km 上报） */

    /* GPS UTC 日期与时间（由 gps_task 更新，优先于系统时间用于 0x0200） */
    long   gps_date_yymmdd;   /* YYMMDD，如 261226 */
    double gps_time_hhmmss;   /* UTC 时间 HHMMSS.sss，如 65817.0 */

    /* 历史路径回放时间覆盖：time_override=1 时用以下北京时间作为 0x0200 时间字段，
       protocol.c 会减 8 小时换算成 UTC 后编码 BCD6 */
    int    time_override;
    int    year;     /* 4 位年份，如 2026 */
    int    month;
    int    day;
    int    hour;
    int    minute;
    int    second;
} sensor_t;

/*
 * 采集一次全部本地传感器（ADC 四路 + LM75A），并刷新内部快照。
 * 仅更新 flame/gas/alcohol/light/temp；gps_* 与 net_ok 保留最近一次 set 的值。
 * 返回 0 成功；-1 失败（调用方可保留上次快照）。
 */
int  sensors_read_all(sensor_t *out);

/* 取最近一次采集的完整快照（线程安全） */
void sensors_get_snapshot(sensor_t *out);

/* GPS 线程调用：更新经纬度、高程/速度/航向、UTC 日期时间与定位标志 */
void sensors_set_gnss(double lat, double lon, int gps_ok,
                      double alt, double speed, int course,
                      long utc_date_yymmdd, double utc_time_hhmmss);

/* 兼容成员5 冻结接口 */
void sensors_set_gps(double lat, double lon, int gps_ok);

/* 网络模块调用：更新联网状态（成员2） */
void sensors_set_net(int net_ok);

#endif /* SAFETY_SENSOR_H */
