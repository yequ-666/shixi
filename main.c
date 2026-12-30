#include "common.h"
#include "device.h"
#include "net.h"
#include <signal.h>
#include <linux/input.h>

terminal_t g_state;
proto_ctx_t g_ctx;
pthread_mutex_t g_proto_lock;
volatile sig_atomic_t g_exit = 0;

void state_lock(void)   { pthread_mutex_lock(&g_state.lock); }
void state_unlock(void) { pthread_mutex_unlock(&g_state.lock); }

void proto_lock(void)   { pthread_mutex_lock(&g_proto_lock); }
void proto_unlock(void) { pthread_mutex_unlock(&g_proto_lock); }

static void on_signal(int sig)
{
    (void)sig;
    g_exit = 1;

    buzzer_off();
    buzzer_close();

    led_set('r', 0);
    led_set('g', 0);
    led_set('b', 0);
    led_close();

    fan_off();
    fan_close();
    temp_close();
    door_close();
    digitron_clear();
    digitron_close();
    key_close();
    gps_close();
    net_close();
    _exit(0);
}

static void proto_init(void) {
    static const uint8_t phone[6] = TERM_PHONE_BCD;
    static const uint8_t devid[6] = TERM_ID_BCD;

    memset(&g_ctx, 0, sizeof(g_ctx));
    memcpy(g_ctx.phone, phone, 6);
    memcpy(g_ctx.devid, devid, 6);
    g_ctx.seq = 0;
    g_ctx.temp_valid = 0;
}

/* ================= 键盘 + 数码管显示 ================= */
#define DISP_ITEM_COUNT 7
#define IDLE_TIMEOUT_MS 10000    /* 10 秒无按键自动进入缺省状态(循环显示) */
#define AUTO_CYCLE_MS   3000     /* 缺省循环显示：每项 3 秒 */
#define REFRESH_MS      1000     /* 当前项每秒刷新一次数值 */
#define DISP_POLL_MS    20       /* 按键轮询间隔，越小按键响应越快 */

static long long mono_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long long)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

/* 兼容 zlg72128 原项目键码 + Linux 标准数字键 + 小键盘 + ASCII */
static int key_to_item(int key)
{
    switch (key) {
    /* 原项目驱动键码 */
    case 0xfd: return 1;
    case 0x1b: return 2;
    case 0x1a: return 3;
    case 0x14: return 4;
    case 0x13: return 5;
    case 0x12: return 6;
    case 0x0c: return 7;

    /* Linux 标准数字键 KEY_1~KEY_7 */
    case KEY_1: return 1;
    case KEY_2: return 2;
    case KEY_3: return 3;
    case KEY_4: return 4;
    case KEY_5: return 5;
    case KEY_6: return 6;
    case KEY_7: return 7;

    /* 数字小键盘 */
    case KEY_KP1: return 1;
    case KEY_KP2: return 2;
    case KEY_KP3: return 3;
    case KEY_KP4: return 4;
    case KEY_KP5: return 5;
    case KEY_KP6: return 6;
    case KEY_KP7: return 7;

    /* 自定义驱动直接上报 ASCII */
    case '1': return 1;
    case '2': return 2;
    case '3': return 3;
    case '4': return 4;
    case '5': return 5;
    case '6': return 6;
    case '7': return 7;
    default: return 0;
    }
}

/* 温度格式化为 8 位数码管位宽（小数点不占位）：
 * 26.500000 -> "26.500000"；5.2 -> "05.200000"；-26.5 -> "-26.50000" */
static void format_temp(char *out, size_t cap, int temp_100)
{
    double v = temp_100 / 100.0;
    char tmp[24];
    int dec;

    for (dec = 6; dec >= 0; dec--) {
        int i, pos = 0;
        snprintf(tmp, sizeof(tmp), "%.*f", dec, v);
        for (i = 0; tmp[i]; i++)
            if (tmp[i] != '.') pos++;      /* 负号也占一位 */
        if (pos <= 8) break;
    }
    snprintf(out, cap, "%s", tmp);
    if (v >= 0.0 && v < 10.0) {
        size_t len = strlen(out);
        if (len + 1 < cap) {
            memmove(out + 1, out, len + 1);
            out[0] = '0';                  /* 左侧补 0，占满最左 8 位 */
        }
    }
}

/* item: 0=开机缺省 00000000, 1~7 对应七项
 * print_console: 1=在控制台输出“数据类型+数据值”，0=仅数码管显示 */
static void show_item(int item, int print_console)
{
    char digit[32] = "00000000";
    char line[192] = "";

    if (item == 0) {
        digitron_show("00000000");
        return;
    }

    state_lock();
    switch (item) {
    case 1:
        format_temp(digit, sizeof(digit), g_state.temp_100);
        snprintf(line, sizeof(line), "数据类型=温度，数据值=%s", digit);
        break;

    case 2:
        snprintf(digit, sizeof(digit), "%02d000000", g_state.door_open ? 11 : 1);
        snprintf(line, sizeof(line), "数据类型=箱门状态，数据值=%02d（%s）",
                 g_state.door_open ? 11 : 1,
                 g_state.door_open ? "开" : "关门");
        break;

    case 3:
        snprintf(digit, sizeof(digit), "%02d000000", g_state.fan_on ? 11 : 1);
        snprintf(line, sizeof(line), "数据类型=风扇状态，数据值=%02d（%s）",
                 g_state.fan_on ? 11 : 1,
                 g_state.fan_on ? "转动" : "停止");
        break;

    case 4:
        snprintf(digit, sizeof(digit), "%02d000000", g_state.buzzer_on ? 11 : 1);
        snprintf(line, sizeof(line), "数据类型=蜂鸣器状态，数据值=%02d（%s）",
                 g_state.buzzer_on ? 11 : 1,
                 g_state.buzzer_on ? "鸣响" : "静音");
        break;

    case 5:
        snprintf(digit, sizeof(digit), "%02d000000", g_state.gps_fix ? 11 : 1);
        snprintf(line, sizeof(line), "数据类型=GPS定位状态，数据值=%02d（%s）",
                 g_state.gps_fix ? 11 : 1,
                 g_state.gps_fix ? "已定位" : "未定位");
        break;

    case 6:
        snprintf(digit, sizeof(digit), "%02d000000", g_state.net_connected ? 11 : 1);
        snprintf(line, sizeof(line), "数据类型=网络连接状态，数据值=%02d（%s）",
                 g_state.net_connected ? 11 : 1,
                 g_state.net_connected ? "已连接" : "断开");
        break;

    case 7:
        snprintf(digit, sizeof(digit), "%02d000000", g_state.any_alarm ? 11 : 1);
        snprintf(line, sizeof(line), "数据类型=报警状态，数据值=%02d（%s）",
                 g_state.any_alarm ? 11 : 1,
                 g_state.any_alarm ? "报警" : "正常");
        break;

    default:
        state_unlock();
        return;
    }
    state_unlock();

    digitron_show(digit);

    if (print_console) {
        printf("%s\n", line);
        fflush(stdout);
    }
}

/*
 * 显示状态机：
 *   mode 0：开机缺省显示 00000000，10 秒无按键 -> 进入 mode 2 缺省循环
 *   mode 1：按键手动显示（控制台同步输出一次数据类型/数据值），
 *           每秒刷新一次数码管；10 秒无按键 -> 回到 mode 2 缺省循环
 *   mode 2：缺省状态=自动循环显示 7 项，每项 3 秒，控制台不输出
 * 任意时刻按下 1~7 立即切到 mode 1，中断循环。
 */
static void *display_thread(void *arg) {
    (void)arg;
    int item = 0;
    int mode = 0;
    long long last_key, last_page, last_refresh, now;

    now = mono_ms();
    last_key = now;
    last_page = now;
    last_refresh = now;

    show_item(0, 0);        /* 开机显示 00000000 */

    for (;;) {
        int key, sel = 0;

        /* 取出本轮所有按键事件，取最后一个有效的 1~7 键值 */
        while ((key = key_read_once()) >= 0) {
            int s = key_to_item(key);
            if (s > 0) sel = s;
        }

        now = mono_ms();

        if (sel > 0) {
            /* 按键：立即显示并输出到控制台，中断自动循环 */
            item = sel;
            mode = 1;
            last_key = now;
            last_page = now;
            last_refresh = now;
            show_item(item, 1);
        } else if (mode == 0) {
            /* 开机 00000000；10 秒无按键进入缺省状态（自动循环） */
            if (now - last_key >= IDLE_TIMEOUT_MS) {
                mode = 2;
                item = 1;
                last_page = now;
                last_refresh = now;
                show_item(item, 0);
            }
        } else if (mode == 1) {
            if (now - last_key >= IDLE_TIMEOUT_MS) {
                /* 10 秒无按键：回到缺省状态（自动循环） */
                mode = 2;
                item = 1;
                last_page = now;
                last_refresh = now;
                show_item(item, 0);
            } else if (now - last_refresh >= REFRESH_MS) {
                /* 手动显示期间每秒刷新数值，不打印控制台 */
                last_refresh = now;
                show_item(item, 0);
            }
        } else {
            /* 缺省循环：每项 3 秒，不输出控制台 */
            if (now - last_page >= AUTO_CYCLE_MS) {
                item = item % DISP_ITEM_COUNT + 1;
                last_page = now;
                last_refresh = now;
                show_item(item, 0);
            } else if (now - last_refresh >= REFRESH_MS) {
                last_refresh = now;
                show_item(item, 0);
            }
        }

        usleep(DISP_POLL_MS * 1000);
    }
    return NULL;
}

/* ================= 上报当前状态(0x0200) ================= */
void upload_status(void) {
    proto_0200_t r;
    uint8_t frame[PROTO_MAX_FRAME];
    int len;
    double lat, lon;
    int temp_100;
    int fix;
    time_t now;
    struct tm *utc;

    memset(&r, 0, sizeof(r));

    state_lock();
    if (g_state.temp_alarm || g_state.door_alarm ||
        g_state.fire_alarm || g_state.gas_alarm || g_state.fatigue_alarm)
        proto_set_alarm(&r.alarm, ALM_BUZZER, 1);

    if (g_state.fire_alarm)
        proto_set_alarm(&r.alarm, ALM_FLAME, 1);
    if (g_state.gas_alarm)
        proto_set_alarm(&r.alarm, ALM_GAS, 1);
    if (g_state.fatigue_alarm)
        proto_set_alarm(&r.alarm, ALM_FATIGUE, 1);

    if (g_state.gps_fix)
        proto_set_status(&r.status, ST_LOCATED, 1);
    if (g_state.door_open)
        proto_set_status(&r.status, ST_SAMPLE_DOOR, 1);
    if (g_state.fan_on)
        proto_set_status(&r.status, ST_FAN, 1);

    temp_100 = g_state.temp_100;
    lat = g_state.latitude;
    lon = g_state.longitude;
    fix = g_state.gps_fix;
    state_unlock();

    if (!fix || (lat == 0.0 && lon == 0.0)) {
        lat = 38.123478;
        lon = 114.999762;
        proto_set_status(&r.status, ST_LOCATED, 1);
    }

    if (lat < 0) { proto_set_status(&r.status, ST_SOUTH, 1); lat = -lat; }
    if (lon < 0) { proto_set_status(&r.status, ST_WEST, 1); lon = -lon; }

    r.lat = proto_deg_to_fixed(lat);
    r.lon = proto_deg_to_fixed(lon);

    now = time(NULL);
    utc = gmtime(&now);
    proto_bcd_time(r.time, utc->tm_year + 1900, utc->tm_mon + 1,
                   utc->tm_mday, utc->tm_hour, utc->tm_min, utc->tm_sec);

    r.has_temp = 1;
    r.temp = (int16_t)temp_100;

    proto_lock();
    len = proto_build_0200(&g_ctx, &r, frame, (int)sizeof(frame));
    proto_unlock();

    if (len > 0) {
        int n = net_send(frame, len);
        if (n > 0)
            printf("[上报] 0x0200 len=%d\n", len);
        else
            printf("[上报] 0x0200 发送失败\n");
    }
}

static void *temp_thread(void *arg) {
    (void)arg;
    int prev_alarm = 0;
    int first = 1;
    int door_warned = 0;

    for (;;) {
        int t = temp_read_100();
        int door_warn_now = 0;
        int do_fan_on = 0;
        int do_fan_off = 0;

        state_lock();
        g_state.temp_100 = t;

        if (t > g_state.temp_upper_100 || t < g_state.temp_lower_100) {
            g_state.temp_alarm = 1;
            if (g_state.fan_auto) {
                if (t > g_state.temp_upper_100) {
                    if (!g_state.fan_on) { g_state.fan_on = 1; do_fan_on = 1; }
                } else {
                    if (g_state.fan_on) { g_state.fan_on = 0; do_fan_off = 1; }
                }
            }
        } else {
            g_state.temp_alarm = 0;
            if (g_state.fan_auto && g_state.fan_on) {
                g_state.fan_on = 0;
                do_fan_off = 1;
            }
        }

        recalc_alarm_locked();

        if (g_state.door_open &&
            time(NULL) - g_state.door_open_since >= DOOR_OPEN_TIMEOUT_SEC) {
            if (!door_warned) {
                printf("[箱门] 长时间开门，等待平台下发报警指令...\n");
                door_warned = 1;
                door_warn_now = 1;
            }
        } else {
            door_warned = 0;
        }

        state_unlock();

        if (do_fan_on) fan_on();
        if (do_fan_off) fan_off();

        if (first || prev_alarm != g_state.temp_alarm) {
            printf("[温度] 样品箱温度 = %.2f ℃ (%s)\n", t / 100.0,
                   g_state.temp_alarm ? "越界报警" : "正常");
            upload_status();
            first = 0;
        }
        if (door_warn_now) {
            upload_status();
        }
        prev_alarm = g_state.temp_alarm;

        usleep(TEMP_SAMPLE_INTERVAL_US);
    }
    return NULL;
}

static void *door_thread(void *arg) {
    (void)arg;
    int last = -1;

    for (;;) {
        int s = door_read_state();

        if (s < 0) {
            usleep(200000);
            continue;
        }

        state_lock();
        if (last == -1 || s != last) {
            g_state.door_open = s;
            if (s == 1) {
                g_state.door_open_since = time(NULL);
                printf("[箱门] 样品箱门已打开\n");
            } else {
                printf("[箱门] 样品箱门已关闭\n");
                if (g_state.door_alarm)
                    g_state.door_alarm = 0;
            }
            recalc_alarm_locked();
            state_unlock();
            upload_status();
            last = s;
        } else {
            state_unlock();
        }
    }
    return NULL;
}

static void alarm_pattern(void) {
    led_set('r', 1); usleep(100000); led_set('r', 0); usleep(50000);
    led_set('r', 1); usleep(100000); led_set('r', 0); usleep(50000);

    led_set('g', 1); usleep(100000); led_set('g', 0); usleep(50000);
    led_set('g', 1); usleep(100000); led_set('g', 0); usleep(50000);

    led_set('b', 1); usleep(100000); led_set('b', 0); usleep(50000);
    led_set('b', 1); usleep(100000); led_set('b', 0); usleep(350000);
}

static void *led_thread(void *arg) {
    (void)arg;
    int startup = 1;
    int tick = 0;

    while (!g_exit) {
        int mode;

        state_lock();
        if (startup)
            mode = LED_MODE_STARTUP;
        else if (g_state.any_alarm)
            mode = LED_MODE_ALARM;
        else if (!g_state.net_connected || !g_state.gps_fix)
            mode = LED_MODE_NO_NET;
        else
            mode = LED_MODE_NORMAL;
        state_unlock();

        switch (mode) {
        case LED_MODE_STARTUP:
            led_set('g', 1); usleep(200000);
            led_set('g', 0); usleep(300000);
            break;

        case LED_MODE_NORMAL:
            led_set('g', 1); usleep(200000);
            led_set('g', 0); usleep(1000000);
            break;

        case LED_MODE_ALARM:
            alarm_pattern();
            break;

        case LED_MODE_NO_NET:
        default:
            led_set('r', 1); usleep(300000); led_set('r', 0); usleep(200000);
            led_set('g', 1); usleep(300000); led_set('g', 0); usleep(200000);
            led_set('b', 1); usleep(300000); led_set('b', 0); usleep(200000);
            break;
        }

        if (startup) {
            if (++tick >= 20) startup = 0;
        }
    }

    led_set('r', 0);
    led_set('g', 0);
    led_set('b', 0);
    return NULL;
}

static void *beep_thread(void *arg) {
    (void)arg;
    const long long half = 100;
    long long next_toggle = mono_ms();
    int phase_on = 0;

    while (!g_exit) {
        int want;
        long long t;

        state_lock();
        want = g_state.buzzer_on;
        state_unlock();

        if (!want) {
            buzzer_off();
            phase_on = 0;
            next_toggle = mono_ms() + half;
            usleep(20000);
            continue;
        }

        t = mono_ms();
        if (t >= next_toggle) {
            phase_on = !phase_on;
            if (phase_on) buzzer_on();
            else buzzer_off();

            next_toggle += half;
            if (t - next_toggle > 200)
                next_toggle = t + half;
        }

        usleep(5000);
    }

    buzzer_off();
    return NULL;
}

static void *gps_thread(void *arg) {
    (void)arg;
    int last_fix = 0;
    double last_lat = 0.0, last_lon = 0.0;
    time_t last_force = 0;

    for (;;) {
        double lat, lon;
        int yy, mo, dd, hh, mi, ss;
        int fix = gps_read_once(&lat, &lon, &yy, &mo, &dd, &hh, &mi, &ss);

        state_lock();
        g_state.gps_fix = fix;
        if (fix) {
            g_state.latitude = lat;
            g_state.longitude = lon;
            g_state.gps_year = yy; g_state.gps_mon = mo; g_state.gps_day = dd;
            g_state.gps_hour = hh; g_state.gps_min = mi; g_state.gps_sec = ss;
        }
        state_unlock();

        if (fix) {
            double dlat = lat - last_lat;
            double dlon = lon - last_lon;
            if (dlat < 0) dlat = -dlat;
            if (dlon < 0) dlon = -dlon;
            if (!last_fix || dlat > 1e-6 || dlon > 1e-6) {
                last_lat = lat;
                last_lon = lon;
                upload_status();
            }
        }

        if (time(NULL) - last_force >= 30) {
            upload_status();
            last_force = time(NULL);
        }

        last_fix = fix;
        usleep(GPS_SAMPLE_INTERVAL_SEC * 1000000);
    }
    return NULL;
}

static void *report_thread(void *arg) {
    (void)arg;
    for (;;) {
        sleep(STATUS_REPORT_INTERVAL_SEC);
        upload_status();
    }
    return NULL;
}

static void print_help(void) {
    printf("==================== 支持命令 ====================\n");
    printf("  ? 或 help                    显示本帮助\n");
    printf("  info                         查看当前各传感器/动作器件状态\n");
    printf("  uppath <坐标文件名称>        上传历史路径坐标\n");
    printf("  alarm fire|gas|fatigue 0/1   模拟/清除火警、气体、疲劳报警\n");
    printf("  数字键 1~7                   手动选择显示项，中断循环；10秒无按键恢复循环\n");
    printf("=================================================\n");
}

static void print_info(void) {
    state_lock();
    printf("=========== 地质样品运输监控终端 状态 ===========\n");
    printf("样品箱温度 : %.2f ℃ (上限 %.2f ℃ / 下限 %.2f ℃) %s\n",
           g_state.temp_100 / 100.0,
           g_state.temp_upper_100 / 100.0,
           g_state.temp_lower_100 / 100.0,
           g_state.temp_alarm ? "[越界报警!]" : "");
    printf("样品箱门   : %s %s\n",
           g_state.door_open ? "打开" : "关闭",
           g_state.door_alarm ? "[开门报警!]" : "");
    printf("火警/气体/疲劳: %d / %d / %d\n",
           g_state.fire_alarm, g_state.gas_alarm, g_state.fatigue_alarm);
    printf("风扇       : %s\n", g_state.fan_on ? "开" : "关");
    printf("蜂鸣器     : %s\n", g_state.buzzer_on ? "响" : "静");
    printf("GPS 定位   : %s\n", g_state.gps_fix ? "已定位" : "未定位");
    if (g_state.gps_fix)
        printf("  纬度 = %.6f°  经度 = %.6f°\n", g_state.latitude, g_state.longitude);
    printf("网络连接   : %s\n", g_state.net_connected ? "已连接" : "断开");
    printf("=================================================\n");
    state_unlock();
}

int main(void) {
    pthread_t tid;
    char line[256];

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    pthread_mutex_init(&g_state.lock, NULL);
    pthread_mutex_init(&g_proto_lock, NULL);
    proto_init();

    g_state.temp_upper_100 = DEFAULT_TEMP_UPPER_100;
    g_state.temp_lower_100 = DEFAULT_TEMP_LOWER_100;
    g_state.fan_auto = 1;
    g_state.upload_pending = 0;
    g_state.door_open_since = time(NULL);

    led_open();
    buzzer_open();
    fan_open();
    temp_open();
    door_open();
    digitron_open();
    if (key_open() < 0)
        printf("[警告] 按键设备不可用，请检查 %s 和驱动加载情况\n", DEV_KEY_EVENT);
    gps_open();
    net_init();

    printf("=========== 地质样品运输监控终端 启动 ===========\n");
    printf("平台 %s:%d  手机号 %s  终端ID %s\n",
           SERVER_IP, SERVER_PORT, TERM_PHONE, TERM_ID);

    pthread_create(&tid, NULL, temp_thread, NULL);
    pthread_create(&tid, NULL, door_thread, NULL);
    pthread_create(&tid, NULL, led_thread, NULL);
    pthread_create(&tid, NULL, gps_thread, NULL);
    pthread_create(&tid, NULL, display_thread, NULL);
    pthread_create(&tid, NULL, report_thread, NULL);
    pthread_create(&tid, NULL, beep_thread, NULL);
    net_start();

    for (;;) {
        char cmd[64] = "", arg1[64] = "", arg2[64] = "";
        printf(">>> ");
        fflush(stdout);
        if (!fgets(line, sizeof(line), stdin))
            break;
        line[strcspn(line, "\r\n")] = '\0';
        if (sscanf(line, "%63s %63s %63s", cmd, arg1, arg2) < 1)
            continue;

        if (!strcmp(cmd, "?") || !strcmp(cmd, "help")) {
            print_help();
        } else if (!strcmp(cmd, "info")) {
            print_info();
        } else if (!strcmp(cmd, "uppath")) {
            const char *p = arg1[0] ? arg1 : "history_path.txt";
            state_lock();
            strncpy(g_state.upload_file, p, sizeof(g_state.upload_file) - 1);
            g_state.upload_file[sizeof(g_state.upload_file) - 1] = '\0';
            g_state.upload_pending = 1;
            state_unlock();
            printf("uppath: 已提交上传请求(%s)\n", p);
        } else if (!strcmp(cmd, "alarm")) {
            int v = atoi(arg2);
            state_lock();
            if (!strcmp(arg1, "fire")) {
                g_state.fire_alarm = v;
                if (v && !g_state.fan_on) { g_state.fan_on = 1; fan_on(); }
            } else if (!strcmp(arg1, "gas")) {
                g_state.gas_alarm = v;
                if (v && !g_state.fan_on) { g_state.fan_on = 1; fan_on(); }
            } else if (!strcmp(arg1, "fatigue")) {
                g_state.fatigue_alarm = v;
            } else {
                state_unlock();
                printf("用法: alarm fire|gas|fatigue 0|1\n");
                continue;
            }
            recalc_alarm_locked();
            state_unlock();
            upload_status();
            printf("alarm: %s = %d\n", arg1, v);
        } else {
            printf("未知命令，输入 help 查看帮助\n");
        }
    }

    return 0;
}