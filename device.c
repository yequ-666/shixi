#include "common.h"
#include "device.h"
#include <sys/ioctl.h>
#include <poll.h>
#include <linux/input.h>
#include <fcntl.h>
#include <unistd.h>

/* =====================================================================
 *  硬件设备封装实现
 * ===================================================================== */

/* ---------------- RGB LED ---------------- */
#define LED_MAGIC 'L'
#define LED_ON    _IOW(LED_MAGIC, 0, int)
#define LED_OFF   _IOW(LED_MAGIC, 1, int)
static int g_led_fd = -1;

int led_open(void) {
#ifdef SIMULATION
    return 0;
#else
    if (g_led_fd >= 0) return 0;
    g_led_fd = open(DEV_LED, O_RDWR);
    return g_led_fd;
#endif
}

void led_close(void) {
#ifndef SIMULATION
    if (g_led_fd >= 0) { close(g_led_fd); g_led_fd = -1; }
#endif
}

void led_set(char color, int on) {
#ifdef SIMULATION
    (void)color; (void)on;
#else
    int c = color;
    if (g_led_fd >= 0)
        ioctl(g_led_fd, on ? LED_ON : LED_OFF, &c);
#endif
}

/* ---------------- PWM蜂鸣器 fs6818_pwm.ko (/dev/pwm) ---------------- */
#define PWM_ON   _IO('K', 0)
#define PWM_OFF  _IO('K', 1)
#define SET_PRE  _IOW('K', 2, int)
#define SET_CNT  _IOW('K', 3, int)
#define PCLK     0x4200000
#define BEEP_PITCH  500

static int g_beep_fd = -1;

int buzzer_open(void)
{
#ifdef SIMULATION
    return 0;
#else
    if (g_beep_fd >= 0) return 0;

    g_beep_fd = open("/dev/pwm", O_RDWR | O_NONBLOCK);
    if (g_beep_fd < 0) {
        perror("buzzer open /dev/pwm fail");
        return -1;
    }

    {
        int pre = 255;
        ioctl(g_beep_fd, SET_PRE, &pre);
        ioctl(g_beep_fd, PWM_OFF);
    }

    printf("[蜂鸣器] 打开 /dev/pwm 成功\n");
    return g_beep_fd;
#endif
}

void buzzer_close(void)
{
#ifndef SIMULATION
    if (g_beep_fd >= 0) {
        ioctl(g_beep_fd, PWM_OFF);
        close(g_beep_fd);
        g_beep_fd = -1;
    }
#endif
}

void buzzer_on(void)
{
#ifndef SIMULATION
    if (g_exit) return;
    if (g_beep_fd >= 0) {
        int div = (PCLK / 256 / 4) / BEEP_PITCH;
        ioctl(g_beep_fd, SET_CNT, &div);
        ioctl(g_beep_fd, PWM_ON);
    }
#endif
}

void buzzer_off(void)
{
#ifndef SIMULATION
    if (g_beep_fd >= 0) {
        ioctl(g_beep_fd, PWM_OFF);
    }
#endif
}

/* ---------------- 风扇(直流电机) ---------------- */
#define DC_MAGIC  'D'
#define DC_ON     _IO(DC_MAGIC, 0)
#define DC_OFF    _IO(DC_MAGIC, 1)
#define DC_DIR    _IOW(DC_MAGIC, 2, int)
#define DC_RATE   _IOW(DC_MAGIC, 3, int)
#define FAN_DEFAULT_RATE 200

static int g_fan_fd = -1;

int fan_open(void) {
#ifdef SIMULATION
    return 0;
#else
    if (g_fan_fd >= 0) return 0;
    g_fan_fd = open(DEV_FAN, O_RDWR);
    if (g_fan_fd < 0)
        perror("fan open /dev/dc_motor fail");
    return g_fan_fd;
#endif
}

void fan_close(void) {
#ifndef SIMULATION
    if (g_fan_fd >= 0) {
        ioctl(g_fan_fd, DC_OFF);
        close(g_fan_fd);
        g_fan_fd = -1;
    }
#endif
}

void fan_on(void) {
#ifndef SIMULATION
    if (g_fan_fd >= 0) {
        int rate = FAN_DEFAULT_RATE;
        int dir  = 1;
        ioctl(g_fan_fd, DC_RATE, &rate);
        ioctl(g_fan_fd, DC_ON);
        ioctl(g_fan_fd, DC_DIR, &dir);
    }
#endif
}

void fan_off(void) {
#ifndef SIMULATION
    if (g_fan_fd >= 0) ioctl(g_fan_fd, DC_OFF);
#endif
}

/* ---------------- LM75 温度传感器 ---------------- */
#define I2C_RETRIES 0x0701
#define I2C_TIMEOUT 0x0702
#define I2C_RDWR    0x0707
#define I2C_M_RD    0x0001
#define LM75_ADDR   0x4f

struct i2c_msg {
    unsigned short addr;
    unsigned short flags;
    unsigned short len;
    unsigned char *buf;
};

struct i2c_rdwr_ioctl_data {
    struct i2c_msg *msgs;
    int nmsgs;
};

static int g_i2c_fd = -1;

int temp_open(void) {
#ifdef SIMULATION
    return 0;
#else
    if (g_i2c_fd >= 0) return 0;
    g_i2c_fd = open(DEV_I2C, O_RDWR);
    if (g_i2c_fd >= 0) {
        ioctl(g_i2c_fd, I2C_TIMEOUT, 1);
        ioctl(g_i2c_fd, I2C_RETRIES, 2);
    }
    return g_i2c_fd;
#endif
}

void temp_close(void) {
#ifndef SIMULATION
    if (g_i2c_fd >= 0) { close(g_i2c_fd); g_i2c_fd = -1; }
#endif
}

int temp_read_100(void) {
#ifdef SIMULATION
    static int base = 1100;
    static int dir = 1;
    base += dir * 15;
    if (base > 1400) dir = -1;
    if (base < -700) dir = 1;
    return base;
#else
    struct i2c_msg msgs[2];
    struct i2c_rdwr_ioctl_data data;
    unsigned char reg = 0x00;
    unsigned char rd[2] = {0, 0};
    int16_t raw;

    if (g_i2c_fd < 0) return 0;

    msgs[0].addr = LM75_ADDR; msgs[0].flags = 0;
    msgs[0].len = 1;          msgs[0].buf = &reg;
    msgs[1].addr = LM75_ADDR; msgs[1].flags = I2C_M_RD;
    msgs[1].len = 2;          msgs[1].buf = rd;
    data.msgs = msgs;         data.nmsgs = 2;

    if (ioctl(g_i2c_fd, I2C_RDWR, &data) < 0)
        return 0;

    raw = (int16_t)((rd[0] << 8) | rd[1]);
    return (raw >> 7) * 50;
#endif
}

/* ---------------- 光电开关(样品箱门) ---------------- */
static int g_door_fd = -1;

int door_open(void) {
#ifdef SIMULATION
    return 0;
#else
    if (g_door_fd >= 0) return 0;
    g_door_fd = open(DEV_DOOR, O_RDWR);
    return g_door_fd;
#endif
}

void door_close(void) {
#ifndef SIMULATION
    if (g_door_fd >= 0) { close(g_door_fd); g_door_fd = -1; }
#endif
}

int door_read_state(void) {
#ifdef SIMULATION
    return ((time(NULL) / 25) % 2);
#else
    int buf = 0;
    ssize_t n;
    if (g_door_fd < 0) return -1;
    n = read(g_door_fd, &buf, sizeof(int));
    if (n <= 0) return -1;
    return buf;
#endif
}

/* ---------------- LED 数码管 ----------------
 * 驱动只实现 ZLG72128_DIGITRON_DISP_NUM：
 *  - 每次写新段码到 DISPBUF0，旧数据右移；
 *  - 若 DISPBUF0==0，则只覆盖 DISPBUF0，不再移位。
 * 因此固定写满 8 位非零段码，不足补数字 0(0x3f)，
 * 逆序写入，保证从左到右显示正确，同时旧数据被完全挤出。
 * ------------------------------------------------ */
#define ZLG72128_MAGIC 'F'
#define ZLG72128_DIGITRON_DISP_NUM  _IOC(_IOC_WRITE, ZLG72128_MAGIC, 3, 0)

static const unsigned char SEGCODE[10] = {
    0x3f, 0x06, 0x5b, 0x4f, 0x66, 0x6d, 0x7d, 0x07, 0x7f, 0x6f
};
static int g_digitron_fd = -1;

int digitron_open(void) {
#ifdef SIMULATION
    return 0;
#else
    if (g_digitron_fd >= 0) return 0;
    g_digitron_fd = open(DEV_DIGITRON, O_RDWR);
    return g_digitron_fd;
#endif
}

void digitron_close(void) {
#ifndef SIMULATION
    if (g_digitron_fd >= 0) { close(g_digitron_fd); g_digitron_fd = -1; }
#endif
}

void digitron_clear(void)
{
#ifndef SIMULATION
    int i;
    if (g_digitron_fd < 0) return;
    for (i = 0; i < 8; i++)
        ioctl(g_digitron_fd, ZLG72128_DIGITRON_DISP_NUM, 0x00);
#endif
}

void digitron_show(const char *text) {
#ifdef SIMULATION
    printf("[数码管] %s\n", text);
#else
    unsigned char segs[8];
    int n = 0;
    int i;
    if (g_digitron_fd < 0) return;

    for (i = 0; i < 8; i++)
        segs[i] = SEGCODE[0];   /* 不足补 0 */

    if (text) {
        for (i = 0; text[i] != '\0' && n < 8; i++) {
            if (text[i] == '.')
                continue;       /* 小数点附加在前一数字上 */

            if (text[i] >= '0' && text[i] <= '9') {
                unsigned char seg = SEGCODE[text[i] - '0'];
                if (text[i + 1] == '.')
                    seg |= 0x80;
                segs[n++] = seg;
            } else if (text[i] == '-') {
                segs[n++] = 0x40;
            }
        }
    }

    /* 逆序写入：最后一位先写，最左位最后写，最终最左在 DISPBUF0 */
    for (i = 7; i >= 0; i--)
        ioctl(g_digitron_fd, ZLG72128_DIGITRON_DISP_NUM, segs[i]);
#endif
}

/* ---------------- 键盘 ----------------
 * 自动扫描 /dev/input/event0~31，打开所有支持 EV_KEY 的设备，
 * 不再写死 /dev/input/event0（不同驱动加载顺序下按键 event 号会变化）。
 * 每个设备单次最多读 64 个事件，避免事件流把显示线程卡死。
 * 若按键设备上报的是 ZLG72128 原始键号 1~24，则转成 KEY_1~KEY_7 的键码。
 * ------------------------------------------------ */
#include <ctype.h>

#define KEY_MAX_FDS   8
#define KEY_EVQ_SIZE  32
#define KEY_BITS_BYTES ((KEY_MAX + 1 + 7) / 8)

typedef struct {
    int  fd;
    int  raw_number;   /* 1=上报原始键号 1~24，需要 +1 转成 KEY_1~KEY_7 */
    char name[64];
} key_dev_t;

static key_dev_t g_key_dev[KEY_MAX_FDS];
static int g_key_dev_cnt = 0;
static int g_key_evq[KEY_EVQ_SIZE];
static int g_key_q_head = 0, g_key_q_tail = 0;

static void key_evq_push(int code)
{
    int next = (g_key_q_tail + 1) % KEY_EVQ_SIZE;
    if (next == g_key_q_head) return;   /* 队列满，丢弃最旧之后的 */
    g_key_evq[g_key_q_tail] = code;
    g_key_q_tail = next;
}

static int key_evq_pop(void)
{
    int code;
    if (g_key_q_head == g_key_q_tail) return -1;
    code = g_key_evq[g_key_q_head];
    g_key_q_head = (g_key_q_head + 1) % KEY_EVQ_SIZE;
    return code;
}

static int key_name_is_zlg(const char *name)
{
    char low[64];
    int i;
    for (i = 0; name[i] && i < (int)sizeof(low) - 1; i++)
        low[i] = (char)tolower((unsigned char)name[i]);
    low[i] = '\0';
    if (strstr(low, "zlg") || strstr(low, "72128"))
        return 1;
    if (strstr(low, "key") || strstr(low, "button"))
        return 1;
    return 0;
}

int key_open(void) {
#ifdef SIMULATION
    printf("[按键] 仿真模式：不读取物理按键设备\n");
    return 0;
#else
    int i;

    if (g_key_dev_cnt > 0) return 0;

    for (i = 0; i < 32 && g_key_dev_cnt < KEY_MAX_FDS; i++) {
        char path[64];
        char name[64] = "";
        unsigned long evbits = 0;
        uint8_t keybits[KEY_BITS_BYTES];
        int fd, has_ev_key = 0, raw = 0, has_hi = 0, has_esc = 0, k;

        snprintf(path, sizeof(path), "/dev/input/event%d", i);
        fd = open(path, O_RDONLY | O_NONBLOCK);
        if (fd < 0) {
            if (i == 0) continue;
            continue;
        }

        if (ioctl(fd, EVIOCGBIT(0, sizeof(evbits)), &evbits) < 0) {
            close(fd);
            continue;
        }
        if (evbits & (1UL << EV_KEY)) has_ev_key = 1;
        if (!has_ev_key) {
            close(fd);
            continue;
        }

        if (ioctl(fd, EVIOCGNAME(sizeof(name) - 1), name) < 0)
            snprintf(name, sizeof(name), "unknown");
        name[sizeof(name) - 1] = '\0';

        memset(keybits, 0, sizeof(keybits));
        ioctl(fd, EVIOCGBIT(EV_KEY, sizeof(keybits)), keybits);
        has_esc = (keybits[1 / 8] >> (1 % 8)) & 1;
        for (k = 25; k <= KEY_MAX; k++) {
            if (keybits[k / 8] & (1u << (k % 8))) { has_hi = 1; break; }
        }
        /* 名字带 zlg 且键位只在 1~24（且含 1 号键）→ 原始键号 1~24 */
        if (key_name_is_zlg(name) && has_esc && !has_hi)
            raw = 1;

        g_key_dev[g_key_dev_cnt].fd = fd;
        g_key_dev[g_key_dev_cnt].raw_number = raw;
        snprintf(g_key_dev[g_key_dev_cnt].name, sizeof(g_key_dev[0].name), "%s", name);
        printf("[按键] 已打开 %s，设备名称：%s\n", path, name);
        g_key_dev_cnt++;
    }

    if (g_key_dev_cnt == 0) {
        int fd = open(DEV_KEY_EVENT, O_RDONLY | O_NONBLOCK);
        if (fd < 0) {
            perror("[按键] 打开 " DEV_KEY_EVENT " 失败");
            return -1;
        }
        g_key_dev[0].fd = fd;
        g_key_dev[0].raw_number = 0;
        snprintf(g_key_dev[0].name, sizeof(g_key_dev[0].name), "event0-fallback");
        g_key_dev_cnt = 1;
        printf("[按键] 已打开 %s（兜底）\n", DEV_KEY_EVENT);
    }
    return 0;
#endif
}

void key_close(void) {
#ifndef SIMULATION
    int i;
    for (i = 0; i < g_key_dev_cnt; i++) {
        if (g_key_dev[i].fd >= 0) close(g_key_dev[i].fd);
        g_key_dev[i].fd = -1;
    }
    g_key_dev_cnt = 0;
    g_key_q_head = g_key_q_tail = 0;
#endif
}

/* 非阻塞读取按键：返回键码(KEY_1~KEY_7 / ASCII / 原项目键码)，无按键返回 -1 */
int key_read_once(void) {
#ifdef SIMULATION
    return -1;
#else
    struct input_event ev;
    int i, code;

    code = key_evq_pop();
    if (code >= 0) return code;

    for (i = 0; i < g_key_dev_cnt; i++) {
        int guard = 0;
        while (guard++ < 64 &&
               read(g_key_dev[i].fd, &ev, sizeof(ev)) == (ssize_t)sizeof(ev)) {
            int c;
            if (ev.type != EV_KEY || ev.value != 1) continue;
            c = (int)ev.code;          /* 直接使用驱动上报的 Linux 键码 */
            key_evq_push(c);
        }
    }
    return key_evq_pop();
#endif
}
