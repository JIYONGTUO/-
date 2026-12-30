/*
 * sensor.c —— 传感器采集模块（成员5）
 *
 * 采集对象与设备：
 *   火焰   AD3  -> /dev/adc 通道 6（adc_driver，adc_test 选项 F）
 *   烟雾   AD4  -> /dev/adc 通道 5（选项 S）
 *   酒精   AD1  -> /dev/adc 通道 7（选项 A）
 *   光照   AD2  -> /dev/adc 通道 6（选项 L）
 *   温度   LM75A-> /dev/i2c-2，从机地址 0x4f（SW8=A8/A9）
 *
 * 说明：
 *   1) 四路 ADC 共用 /dev/adc，靠 ioctl(SET_CHANNEL) 切换通道后 read 取值；
 *      实际接入哪一路传感器由实验箱拨码 AD1~AD4 决定，代码无法自动识别。
 *   2) LM75A 11 位补码，分辨率 0.125℃（原课件 lm75_temprature.c 只输出整数度，
 *      这里按 0.125℃ 精度换算）。
 *   3) 本模块内部加锁，供采集线程与 hmi/命令行并发读取快照。
 */

#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <stdint.h>
#include <pthread.h>
#include <sys/ioctl.h>

#include "sensor.h"

/* ---------------- ADC（/dev/adc） ---------------- */
#define ADC_DEV_PATH    "/dev/adc"
#define ADC_SET_CHANNEL _IO('A', 0)     /* 与 adc_driver.h 的 SET_CHANNEL 一致 */
#define ADC_REF_V       1.8f            /* 参考电压 1.8V */
#define ADC_FULL_SCALE  4096            /* 12bit */

/* 通道号与 adc_driver.h（CONFIG_FS6818M4）保持一致 */
#define ADC_CH_ALCOHOL  7               /* 拨码 AD1 */
#define ADC_CH_LIGHT    6               /* 拨码 AD2 */
#define ADC_CH_FLAME    6               /* 拨码 AD3（与光敏同为通道 6，靠拨码区分） */
#define ADC_CH_SMOKE    5               /* 拨码 AD4 */

/* ---------------- LM75A（/dev/i2c-2） ---------------- */
#define LM75_DEV_PATH   "/dev/i2c-2"
#define LM75_ADDR       0x4f

#define I2C_RETRIES     0x0701
#define I2C_TIMEOUT     0x0702
#define I2C_RDWR        0x0707

/* 与内核 i2c-dev.h 定义保持一致，避免依赖头文件版本 */
struct hmi_i2c_msg {
    unsigned short addr;
    unsigned short flags;
    unsigned short len;
    unsigned char *buf;
};

struct hmi_i2c_rdwr_ioctl_data {
    struct hmi_i2c_msg *msgs;
    int nmsgs;
};

#define HMI_I2C_M_RD    0x0001

/* ---------------- 模块内部状态 ---------------- */
static int g_adc_fd = -1;
static int g_i2c_fd = -1;
static int g_adc_open_reported = 0;
static int g_i2c_open_reported = 0;

static sensor_t        g_snap;
static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;

/* 打开 /dev/adc（首次使用时打开，失败返回 -1） */
static int adc_open(void)
{
    if (g_adc_fd >= 0)
        return 0;

    g_adc_fd = open(ADC_DEV_PATH, O_RDWR);
    if (g_adc_fd < 0) {
        if (!g_adc_open_reported) {
            fprintf(stderr, "[采集] 打开 %s 失败：%s（后续静默重试）\n",
                    ADC_DEV_PATH, strerror(errno));
            g_adc_open_reported = 1;
        }
        return -1;
    }
    g_adc_open_reported = 0;
    return 0;
}

/* 选通道并读一次电压值（V） */
static int adc_read_voltage(int channel, float *vol)
{
    int data = 0;
    ssize_t n;

    if (vol == NULL)
        return -1;
    if (adc_open() != 0)
        return -1;

    if (ioctl(g_adc_fd, ADC_SET_CHANNEL, channel) < 0) {
        fprintf(stderr, "[sensor] ioctl SET_CHANNEL(%d) failed: %s\n",
                channel, strerror(errno));
        return -1;
    }

    n = read(g_adc_fd, &data, sizeof(data));
    if (n != (ssize_t)sizeof(data)) {
        fprintf(stderr, "[sensor] read adc(ch%d) failed: %s\n",
                channel, strerror(errno));
        return -1;
    }

    *vol = ADC_REF_V * (float)data / (float)ADC_FULL_SCALE;
    return 0;
}

/* 打开 /dev/i2c-2 */
static int lm75_open(void)
{
    if (g_i2c_fd >= 0)
        return 0;

    g_i2c_fd = open(LM75_DEV_PATH, O_RDWR);
    if (g_i2c_fd < 0) {
        if (!g_i2c_open_reported) {
            fprintf(stderr, "[采集] 打开 %s 失败：%s（后续静默重试）\n",
                    LM75_DEV_PATH, strerror(errno));
            g_i2c_open_reported = 1;
        }
        return -1;
    }
    g_i2c_open_reported = 0;

    ioctl(g_i2c_fd, I2C_TIMEOUT, 1);
    ioctl(g_i2c_fd, I2C_RETRIES, 2);
    return 0;
}

/* 读 LM75A 温度（℃），11 位补码，分辨率 0.125℃ */
static int lm75_read_temp(float *temp)
{
    struct hmi_i2c_rdwr_ioctl_data data;
    struct hmi_i2c_msg msg[2];
    unsigned char cmd = 0x00;      /* 温度寄存器地址 */
    unsigned char rx[2] = {0, 0};
    int16_t raw;

    if (temp == NULL)
        return -1;
    if (lm75_open() != 0)
        return -1;

    msg[0].addr  = LM75_ADDR;
    msg[0].flags = 0;              /* 写：指定要读的寄存器 */
    msg[0].len   = 1;
    msg[0].buf   = &cmd;

    msg[1].addr  = LM75_ADDR;
    msg[1].flags = HMI_I2C_M_RD;   /* 读：两个字节 */
    msg[1].len   = 2;
    msg[1].buf   = rx;

    data.msgs  = msg;
    data.nmsgs = 2;

    if (ioctl(g_i2c_fd, I2C_RDWR, (unsigned long)&data) < 0) {
        fprintf(stderr, "[sensor] lm75 i2c read failed: %s\n", strerror(errno));
        return -1;
    }

    raw = (int16_t)(((unsigned int)rx[0] << 8) | rx[1]);
    /* 高 11 位为温度值，单位 0.125℃ */
    *temp = (float)(raw >> 5) * 0.125f;
    return 0;
}

/*
 * 采集一次全部本地传感器并刷新快照。
 * 单路失败不影响其他路：失败的那一项保留上一次的值。
 */
int sensors_read_all(sensor_t *out)
{
    sensor_t tmp;
    float v;
    int ok = 0;

    pthread_mutex_lock(&g_lock);
    tmp = g_snap;
    pthread_mutex_unlock(&g_lock);

    if (adc_read_voltage(ADC_CH_FLAME, &v) == 0) {
        tmp.flame = v;
        ok++;
    }
    if (adc_read_voltage(ADC_CH_SMOKE, &v) == 0) {
        tmp.gas = v;
        ok++;
    }
    if (adc_read_voltage(ADC_CH_ALCOHOL, &v) == 0) {
        tmp.alcohol = v;
        ok++;
    }
    if (adc_read_voltage(ADC_CH_LIGHT, &v) == 0) {
        tmp.light = v;
        ok++;
    }
    if (lm75_read_temp(&v) == 0) {
        tmp.temp = v;
        ok++;
    }

    /* 只回写本地传感器字段，避免覆盖 GPS/网络线程刚写入的快照 */
    pthread_mutex_lock(&g_lock);
    g_snap.flame   = tmp.flame;
    g_snap.gas     = tmp.gas;
    g_snap.alcohol = tmp.alcohol;
    g_snap.light   = tmp.light;
    g_snap.temp    = tmp.temp;
    if (out != NULL)
        *out = g_snap;
    pthread_mutex_unlock(&g_lock);

    return (ok > 0) ? 0 : -1;
}

/* 取传感器快照 */
void sensors_get_snapshot(sensor_t *out)
{
    if (out == NULL)
        return;

    pthread_mutex_lock(&g_lock);
    *out = g_snap;
    pthread_mutex_unlock(&g_lock);
}

/* GPS 线程写入定位/时间 */
void sensors_set_gnss(double lat, double lon, int gps_ok,
                      double alt, double speed, int course,
                      long utc_date_yymmdd, double utc_time_hhmmss)
{
    pthread_mutex_lock(&g_lock);
    g_snap.lat              = lat;
    g_snap.lon              = lon;
    g_snap.gps_ok           = gps_ok ? 1 : 0;
    g_snap.alt              = alt;
    g_snap.speed            = speed;
    g_snap.course           = course;
    g_snap.gps_date_yymmdd  = utc_date_yymmdd;
    g_snap.gps_time_hhmmss  = utc_time_hhmmss;
    pthread_mutex_unlock(&g_lock);
}

/* 更新定位经纬度与有效标志 */
void sensors_set_gps(double lat, double lon, int gps_ok)
{
    pthread_mutex_lock(&g_lock);
    g_snap.lat    = lat;
    g_snap.lon    = lon;
    g_snap.gps_ok = gps_ok ? 1 : 0;
    pthread_mutex_unlock(&g_lock);
}

/* 更新网络在线标志 */
void sensors_set_net(int net_ok)
{
    pthread_mutex_lock(&g_lock);
    g_snap.net_ok = net_ok ? 1 : 0;
    pthread_mutex_unlock(&g_lock);
}
