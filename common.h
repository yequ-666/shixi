#ifndef __COMMON_H__
#define __COMMON_H__

#define _GNU_SOURCE 1

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <time.h>
#include <stdint.h>
#include <pthread.h>
#include <signal.h>

#include "proto.h"

/* ================= 编译选项 ================= */
/* #define SIMULATION */

/* ================= 设备节点 ================= */
#define DEV_LED        "/dev/led"
#define DEV_BEEP       "/dev/pwm"
#define DEV_FAN        "/dev/dc_motor"
#define DEV_DOOR       "/dev/light_E"
#define DEV_I2C        "/dev/i2c-2"
#define DEV_DIGITRON   "/dev/zlg72128-0"
#define DEV_KEY_EVENT  "/dev/input/event0"
#define DEV_GPS        "/dev/ttyUSB1"
#define DEV_GPRS       "/dev/ttyUSB2"

/* ================= 平台网络配置 ================= */
#define SERVER_IP      "120.27.12.200"
#define SERVER_PORT    15343

/* ================= 终端身份 ================= */
#define TERM_PHONE     "015908432923"
#define TERM_ID        "000000000014"

#define TERM_PHONE_BCD {0x01, 0x59, 0x08, 0x43, 0x29, 0x23}
#define TERM_ID_BCD    {0x00, 0x00, 0x00, 0x00, 0x00, 0x14}

/* ================= 业务参数 ================= */
#define DEFAULT_TEMP_UPPER_100   3000    /* 30.00℃ */
#define DEFAULT_TEMP_LOWER_100   -600    /* -6.00℃ */
#define TEMP_SAMPLE_INTERVAL_US  1000000
#define DOOR_OPEN_TIMEOUT_SEC    60
#define HEARTBEAT_INTERVAL_SEC   10      /* 心跳 10s，提高上报频率 */
#define GPS_SAMPLE_INTERVAL_SEC  1       /* GPS 采样 1s */
#define STATUS_REPORT_INTERVAL_SEC 5     /* 状态上报 5s */

/* ================= 运行状态指示灯模式 ================= */
enum led_mode {
    LED_MODE_STARTUP = 0,
    LED_MODE_NORMAL,
    LED_MODE_ALARM,
    LED_MODE_NO_NET
};

/* ================= 全局终端状态 ================= */
typedef struct {
    pthread_mutex_t lock;

    int  temp_100;
    int  temp_upper_100;
    int  temp_lower_100;
    int  temp_alarm;

    int  door_open;
    int  door_alarm;
    time_t door_open_since;

    int  fire_alarm;
    int  gas_alarm;
    int  fatigue_alarm;

    int  fan_on;
    int  fan_auto;

    int  buzzer_on;

    int  gps_fix;
    double latitude;
    double longitude;
    int  gps_year, gps_mon, gps_day;
    int  gps_hour, gps_min, gps_sec;

    int  net_connected;

    int  any_alarm;

    int  upload_pending;
    char upload_file[256];
} terminal_t;

extern terminal_t g_state;
extern proto_ctx_t g_ctx;
extern volatile sig_atomic_t g_exit;

void state_lock(void);
void state_unlock(void);

extern pthread_mutex_t g_proto_lock;
void proto_lock(void);
void proto_unlock(void);

extern int g_sockfd;

void upload_status(void);

/* 统一重算报警汇总与蜂鸣器(调用者需已持有 state_lock) */
static inline void recalc_alarm_locked(void)
{
    g_state.any_alarm = g_state.temp_alarm || g_state.door_alarm ||
                        g_state.fire_alarm || g_state.gas_alarm ||
                        g_state.fatigue_alarm;
    if (g_state.any_alarm)
        g_state.buzzer_on = 1;
    else
        g_state.buzzer_on = 0;
}

#endif /* __COMMON_H__ */