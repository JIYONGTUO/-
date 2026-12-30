/*
 * alarm_output.c —— 本地声报警与执行器输出（成员4 实现）
 *
 * 蜂鸣器：/dev/beep    （beep_driver.ko，拨码 D15 ON，引脚 GPIOC29）
 * 风扇：  /dev/dc_motor（dc_motor_driver.ko，拨码 D12/D13 ON，
 *                        L9110 驱动，引脚 GPIOC30 / GPIOC6）
 *
 * 实测结论（上板验证）：
 *   本板风扇接在 L9110 电机输出口，继电器虽然能吸合发出咔哒声，
 *   但控制不到风扇。因此风扇必须走直流电机驱动。
 *   为兼容风扇接继电器的板子，若 /dev/dc_motor 打不开则回退 /dev/relay。
 *
 * 驱动接口取自官方测试程序：
 *   蜂鸣器 magic 'B'：BEEP_ON / BEEP_OFF / SET_FREQUENCY(0~100)
 *   继电器 magic 'R'：RELAY_ON / RELAY_OFF / RELAY_STATE
 *   电机   magic 'D'：DC_MOTOR_ON / OFF / DIR / RATE(0~255)
 *
 * 说明：
 *   1. 官方 relay.c / beep.c / dc_motor_test.c 里含 main()，不能 #include
 *      进本工程，因此这里重新声明宏，取值必须与驱动保持一致。
 *   2. 只在状态真正变化时打印一行，避免干扰主线程的 CLI 输出。
 */

#include <stdio.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>

#include "output.h"

/* ---------------- 与驱动一致的 ioctl 定义 ---------------- */

#define BEEP_MAGIC      'B'
#define BEEP_ON         _IO(BEEP_MAGIC, 0)
#define BEEP_OFF        _IO(BEEP_MAGIC, 1)
#define SET_FREQUENCY   _IOW(BEEP_MAGIC, 2, int)

#define RELAY_MAGIC     'R'
#define RELAY_ON        _IO(RELAY_MAGIC, 0)
#define RELAY_OFF       _IO(RELAY_MAGIC, 1)
#define RELAY_STATE     _IOR(RELAY_MAGIC, 2, int)

#define MOTOR_MAGIC     'D'
#define DC_MOTOR_ON     _IO(MOTOR_MAGIC, 0)
#define DC_MOTOR_OFF    _IO(MOTOR_MAGIC, 1)
#define DC_MOTOR_DIR    _IOW(MOTOR_MAGIC, 2, int)   /* 1=正转 0=反转 */
#define DC_MOTOR_RATE   _IOW(MOTOR_MAGIC, 3, int)   /* 0~255 */

#define BEEP_DEV        "/dev/beep"
#define RELAY_DEV       "/dev/relay"
#define MOTOR_DEV       "/dev/dc_motor"

/* 蜂鸣器默认音调（0~100），取中间值辨识度较好 */
#define BEEP_DEFAULT_FREQ   50

/* 风扇转速：0~255，实测 200（约 78%）能稳定吹风，低于 50 转不动 */
#define FAN_RATE_DEFAULT    200
/* 风扇转向：1=正转。若装了实际风向相反，改成 0 */
#define FAN_DIR_DEFAULT     1

static int g_beep_fd  = -1;
static int g_relay_fd = -1;     /* 仅当电机设备不可用时作为风扇的后备通道 */
static int g_motor_fd = -1;

static volatile int g_beep_on = 0;
static volatile int g_fan_on  = 0;

/* ---------------- 初始化 ---------------- */

/* 初始化蜂鸣器/风扇设备，打开失败返回 -1 */
int alarm_output_init(void)
{
    int ret = 0;

    g_beep_fd = open(BEEP_DEV, O_RDWR);
    if (g_beep_fd < 0) {
        /* 常见原因：beep_driver.ko 没 insmod，或拨码 D15 未打开 */
        perror("[alarm_output] open " BEEP_DEV);
        ret = -1;
    }

    /* 风扇优先走 L9110 电机；本板实测继电器控制不到风扇 */
    g_motor_fd = open(MOTOR_DEV, O_RDWR);
    if (g_motor_fd < 0) {
        g_relay_fd = open(RELAY_DEV, O_RDWR);
        if (g_relay_fd < 0) {
            perror("[alarm_output] open " MOTOR_DEV " / " RELAY_DEV);
            ret = -1;
        } else {
            printf("[alarm_output] 风扇改用继电器通道（未找到 %s）\n",
                   MOTOR_DEV);
        }
    }

    /* 上电先确保执行器都是关闭状态，避免残留在响/转 */
    if (g_beep_fd >= 0)
        ioctl(g_beep_fd, BEEP_OFF);
    if (g_motor_fd >= 0)
        ioctl(g_motor_fd, DC_MOTOR_OFF);
    if (g_relay_fd >= 0)
        ioctl(g_relay_fd, RELAY_OFF);

    g_beep_on = 0;
    g_fan_on  = 0;

    if (ret == 0)
        printf("[alarm_output] 蜂鸣器与风扇设备就绪\n");

    return ret;
}

/* ---------------- 蜂鸣器 ---------------- */

/* 控制蜂鸣器：开=设音调并鸣叫，关=停 */
void buzzer_set(int on)
{
    int want = on ? 1 : 0;

    if (want == g_beep_on)
        return;                 /* 无变化不重复下发，也不重复打印 */

    if (g_beep_fd >= 0) {
        if (want) {
            int freq = BEEP_DEFAULT_FREQ;

            /* 先设音调再鸣叫：驱动里 SET_FREQUENCY 只改周期，不发声 */
            ioctl(g_beep_fd, SET_FREQUENCY, &freq);
            ioctl(g_beep_fd, BEEP_ON);
        } else {
            ioctl(g_beep_fd, BEEP_OFF);
        }
    }

    g_beep_on = want;
    printf("[alarm_output] 蜂鸣器 %s\n", want ? "响" : "停");
}

/* 返回蜂鸣器当前状态 */
int buzzer_is_on(void)
{
    return g_beep_on;
}

/* ---------------- 风扇（L9110 直流电机） ---------------- */

/* 控制风扇/继电器：开=使能+转速+方向，关=停 */
void fan_set(int on)
{
    int want = on ? 1 : 0;

    if (want == g_fan_on)
        return;

    if (g_motor_fd >= 0) {
        if (want) {
            int rate = FAN_RATE_DEFAULT;
            int dir  = FAN_DIR_DEFAULT;

            /* 顺序很重要：先使能，再设转速，最后给方向。
             * 只给方向不设转速时驱动内部 rate 仍为 0，电机不会转。 */
            ioctl(g_motor_fd, DC_MOTOR_ON);
            ioctl(g_motor_fd, DC_MOTOR_RATE, &rate);
            ioctl(g_motor_fd, DC_MOTOR_DIR, &dir);
        } else {
            ioctl(g_motor_fd, DC_MOTOR_OFF);
        }
    } else if (g_relay_fd >= 0) {
        if (want)
            ioctl(g_relay_fd, RELAY_ON);
        else
            ioctl(g_relay_fd, RELAY_OFF);
    }

    g_fan_on = want;
    printf("[alarm_output] 风扇 %s\n", want ? "开（通风）" : "关");
}

/* 返回风扇当前状态 */
int fan_is_on(void)
{
    return g_fan_on;
}
