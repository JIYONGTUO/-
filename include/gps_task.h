#ifndef SAFETY_GPS_TASK_H
#define SAFETY_GPS_TASK_H

/*
 * gps_task.h —— EC20 GNSS (NMEA) 解析与上报线程
 * 设备节点：/dev/ttyUSB1 (115200 8N1)，由 gps_task 线程周期读取。
 */

typedef struct {
    double lat_ddmm;      /* GPGGA 纬度原始度分格式, 如 3802.3914 */
    double lon_ddmm;      /* GPGGA 经度原始度分格式, 如 11430.0397 */
    double lat_dec;       /* 十进制度 */
    double lon_dec;       /* 十进制度 */
    long   date_yymmdd;   /* GPRMC 日期 YYMMDD, 如 261226 */
    double time_hhmmss;   /* GPGGA UTC 时间 HHMMSS.sss */
    int    state;         /* 定位质量 0=未定位 1=非差分 2=差分 6=估值 */
    int    sats_used;     /* 解算卫星数 */
    int    sats_view;     /* 可见卫星总数 */
    double altitude;      /* 海拔 */
    char   ns;            /* N / S */
    char   ew;            /* E / W */
    int    valid;         /* 1=本次解析有效 */
} gps_position_t;

extern gps_position_t g_pos;

int  gps_dev_init(void);       /* 打开 GPS 串口 */
int  gps_dev_fd(void);         /* 取 GPS 串口句柄 */
void gps_dev_close(void);      /* 关闭 GPS 串口 */
int  gps_data_analysys(char *nmea_data, char *disp_buf, int disp_size); /* 解析 NMEA 并刷新 g_pos */

/* GPS 采集线程主体（由 main 以 pthread 启动，内部死循环；不再周期打印） */
void gps_thread(void);

/* 命令行 gps 命令调用：按需打印最近一次定位明细 */
void gps_print_status(void);

#endif /* SAFETY_GPS_TASK_H */
