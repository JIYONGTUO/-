/*
 * led_status.c —— 运行状态指示灯（成员4 实现）
 *
 * 严格按需求文档 FR-08 的四种时序，ms 级精度。
 * 驱动接口：/dev/led（fs6818_led.ko，主设备号 500）
 *
 * 关键事实（已核对 fs6818_led.c 源码）：
 *   1. 颜色与引脚：红=GPA28，绿=GPB12，蓝=GPE13
 *      （需求文档把绿/蓝的引脚写反了，此处以驱动为准）
 *   2. ioctl 内部是 copy_from_user，必须传「指针」：
 *      ioctl(fd, LED_ON, &color)  ← 传值不会亮
 *
 * 优先级 ④>③>②>① 由 main.c 的判定顺序保证：
 *   它先判 alarm_active，再在报警态下区分 net_ok && gps_ok，
 *   因此这里只需「后写覆盖先写」，切换即时生效。
 */

#include <stdio.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/time.h>

#include "led_status.h"

/* 与 fs6818_led.h 保持一致。
 * 不直接 #include 驱动头文件，是因为驱动目录里的 .c 含 main()，
 * 混进本工程会导致链接冲突。 */
#define LED_MAGIC   'L'
#define LED_ON      _IOW(LED_MAGIC, 0, int)
#define LED_OFF     _IOW(LED_MAGIC, 1, int)

#define RED_LED     'r'
/*
 * 颜色参数说明：
 *   驱动 fs6818_led 的 'g'/'b' 原本与物理灯相反（绿灯实际接 GPE13），
 *   已在驱动侧修正（fs6818_led.c: GREEN_LED→GPE13, BLUE_LED→GPB12），
 *   因此这里直接使用标准语义即可，无需在应用层再做交换。
 */
#define GREEN_LED   'g'
#define BLUE_LED    'b'

#define LED_DEV     "/dev/led"

/* 单步动作：color 为 0 表示「全灭」，否则点亮该颜色并保持 ms 毫秒 */
typedef struct {
    int color;
    int ms;
} led_step_t;

/* ---------------- 四种时序（需求 FR-08） ---------------- */

/* ① 启动：绿 200 → 灭 300 */
static const led_step_t SEQ_STARTUP[] = {
    { GREEN_LED, 200 },
    { 0,         300 },
};

/* ② 正常：绿 200 → 灭 1000 */
static const led_step_t SEQ_NORMAL[] = {
    { GREEN_LED, 200 },
    { 0,         1000 },
};

/* ③ 报警：红100/灭50/红100/灭50/绿100/灭50/绿100/灭50/蓝100/灭50/蓝100/灭350 */
static const led_step_t SEQ_ALARM[] = {
    { RED_LED,   100 }, { 0,  50 },
    { RED_LED,   100 }, { 0,  50 },
    { GREEN_LED, 100 }, { 0,  50 },
    { GREEN_LED, 100 }, { 0,  50 },
    { BLUE_LED,  100 }, { 0,  50 },
    { BLUE_LED,  100 }, { 0, 350 },
};

/* ④ 报警且无网络/GPS：红300/灭200/绿300/灭200/蓝300/灭200 */
static const led_step_t SEQ_ALARM_OFFLINE[] = {
    { RED_LED,   300 }, { 0, 200 },
    { GREEN_LED, 300 }, { 0, 200 },
    { BLUE_LED,  300 }, { 0, 200 },
};

#define SEQ_CNT(a)  ((int)(sizeof(a) / sizeof((a)[0])))

static const led_step_t *const g_seqs[] = {
    SEQ_STARTUP,
    SEQ_NORMAL,
    SEQ_ALARM,
    SEQ_ALARM_OFFLINE,
};

static const int g_seq_len[] = {
    SEQ_CNT(SEQ_STARTUP),
    SEQ_CNT(SEQ_NORMAL),
    SEQ_CNT(SEQ_ALARM),
    SEQ_CNT(SEQ_ALARM_OFFLINE),
};

static int g_led_fd = -1;

/* 当前模式。单 int 读写，子线程只读、外部只写，加 volatile 足够 */
static volatile int g_mode = LED_MODE_STARTUP;

/* ---------------- 底层动作 ---------------- */

/* 点亮/熄灭指定颜色 LED */
static void led_color(int color, int on)
{
    int c = color;

    if (g_led_fd < 0)
        return;
    /* 注意：驱动用 copy_from_user，必须取地址传指针 */
    ioctl(g_led_fd, on ? LED_ON : LED_OFF, &c);
}

/* 三色全灭 */
static void led_all_off(void)
{
    led_color(RED_LED, 0);
    led_color(GREEN_LED, 0);
    led_color(BLUE_LED, 0);
}

/* 单调递增的毫秒计时（gettimeofday，不依赖 -lrt） */
static long now_ms(void)
{
    struct timeval tv;

    gettimeofday(&tv, NULL);
    return (long)tv.tv_sec * 1000L + (long)tv.tv_usec / 1000L;
}

/*
 * 可打断的毫秒延时：每 10ms 检查一次模式是否变化。
 * 返回 0 正常睡完；返回 -1 表示模式已切换，调用方应立刻重开序列。
 *
 * 用「绝对截止时间」而非「递减计数」：usleep 每次实际都会多睡一点，
 * 若按 10ms 切片递减，100 次累积会造成约 15% 的时序漂移
 * （实测 1.0s 变成 1.15s）。改为对照 deadline，误差不累积。
 */
/* 可被模式切换打断的毫秒延时 */
static int sleep_ms_breakable(int ms, int mode)
{
    long deadline = now_ms() + (long)ms;

    while (1) {
        long left = deadline - now_ms();

        if (left <= 0)
            break;
        usleep((useconds_t)((left > 10 ? 10 : left) * 1000));
        if (g_mode != mode)
            return -1;
    }
    return 0;
}

/* ---------------- 对外接口 ---------------- */

/* 打开 /dev/led 并全灭 */
int status_led_init(void)
{
    g_led_fd = open(LED_DEV, O_RDWR);
    if (g_led_fd < 0) {
        /* 常见原因：驱动没 insmod，或忘了 mknod /dev/led c 500 0 */
        perror("[led_status] open " LED_DEV);
        return -1;
    }
    led_all_off();
    return 0;
}

/* 切换状态灯模式 */
void status_led_set(led_mode_t mode)
{
    /* led_mode_t 为无符号枚举，只需判上界；下界由枚举定义保证 */
    if (mode > LED_MODE_ALARM_OFFLINE)
        return;
    if ((int)mode == g_mode)
        return;

    g_mode = (int)mode;
}

/* 读取当前状态灯模式 */
led_mode_t status_led_get(void)
{
    return (led_mode_t)g_mode;
}

/* 状态灯线程：按当前模式的时序循环闪灯 */
void status_led_thread(void)
{
    int cur = -1;
    int idx = 0;
    int lit = 0;        /* 当前点亮的颜色，0 表示三色全灭 */

    if (g_led_fd < 0) {
        /* 设备不可用时不空转刷日志，只保持模式跟踪 */
        printf("[led_status] /dev/led 未就绪，状态灯线程降级运行\n");
    }

    while (1) {
        int m = g_mode;
        const led_step_t *seq;
        int len;
        int color;

        if (m < LED_MODE_STARTUP || m > LED_MODE_ALARM_OFFLINE)
            m = LED_MODE_NORMAL;

        /* 模式切换：从头开始，并先全灭，避免上一个模式的颜色残留 */
        if (m != cur) {
            cur = m;
            idx = 0;
            led_all_off();
            lit = 0;
        }

        seq = g_seqs[cur];
        len = g_seq_len[cur];
        if (idx >= len)
            idx = 0;

        /*
         * 只关闭"当前亮着的那一色"，而不是每次都 all_off。
         * 原因：fs6818_led 驱动每收到一次 ioctl 就 printk 一行
         *      （"red led / LED OFF"），若每步都关三色，
         *      串口会被 6 行无意义日志淹没，命令行交互基本不可用。
         */
        color = seq[idx].color;
        if (color) {
            if (lit != 0 && lit != color)
                led_color(lit, 0);
            if (lit != color)
                led_color(color, 1);
            lit = color;
        } else if (lit != 0) {
            led_color(lit, 0);
            lit = 0;
        }

        if (sleep_ms_breakable(seq[idx].ms, cur) != 0)
            continue;       /* 模式变了，重新从新序列的第 0 步开始 */

        idx = (idx + 1) % len;
    }
}
