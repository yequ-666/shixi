#include "common.h"
#include "net.h"
#include "device.h"

#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <poll.h>
#include <termios.h>

int g_sockfd = -1;
static pthread_mutex_t g_sock_lock = PTHREAD_MUTEX_INITIALIZER;

static int parse_gga(char *line, double *lat, double *lon,
                     int *yy, int *mo, int *dd, int *hh, int *mi, int *ss);

/* ---------------- 网络 ---------------- */
int net_connect(void) {
#ifdef SIMULATION
    g_sockfd = 1;
    state_lock(); g_state.net_connected = 1; state_unlock();
    return 1;
#else
    struct sockaddr_in addr;
    int fd, ret;
    struct pollfd pfd;

    fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        perror("socket");
        return 0;
    }

    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(SERVER_PORT);
    addr.sin_addr.s_addr = inet_addr(SERVER_IP);

    fcntl(fd, F_SETFL, O_NONBLOCK);

    ret = connect(fd, (struct sockaddr *)&addr, sizeof(addr));
    if (ret < 0 && errno != EINPROGRESS) {
        perror("connect");
        close(fd);
        return 0;
    }

    pfd.fd = fd;
    pfd.events = POLLOUT;
    if (poll(&pfd, 1, 3000) <= 0) {
        printf("[网络] connect 超时\n");
        close(fd);
        return 0;
    }

    {
        int err = 0;
        socklen_t len = sizeof(err);
        if (getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &len) < 0 || err != 0) {
            printf("[网络] connect 失败: %s\n", strerror(err));
            close(fd);
            return 0;
        }
    }

    pthread_mutex_lock(&g_sock_lock);
    if (g_sockfd >= 0) close(g_sockfd);
    g_sockfd = fd;
    pthread_mutex_unlock(&g_sock_lock);

    state_lock();
    g_state.net_connected = 1;
    state_unlock();
    return 1;
#endif
}

int net_init(void) {
    return 0;
}

void net_close(void) {
    pthread_mutex_lock(&g_sock_lock);
    if (g_sockfd >= 0) { close(g_sockfd); g_sockfd = -1; }
    pthread_mutex_unlock(&g_sock_lock);

    state_lock();
    g_state.net_connected = 0;
    state_unlock();
}

int net_send(const uint8_t *frame, int len) {
#ifdef SIMULATION
    int i;
    printf("[上报 %d 字节] ", len);
    for (i = 0; i < len; i++) printf("%02X ", frame[i]);
    printf("\n");
    return len;
#else
    int total = 0, n;
    int failed = 0;

    pthread_mutex_lock(&g_sock_lock);
    if (g_sockfd < 0) {
        pthread_mutex_unlock(&g_sock_lock);
        state_lock();
        g_state.net_connected = 0;
        state_unlock();
        return -1;
    }

    while (total < len) {
        n = send(g_sockfd, frame + total, len - total, 0);
        if (n > 0) {
            total += n;
        } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
            usleep(10000);
            continue;
        } else {
            close(g_sockfd);
            g_sockfd = -1;
            failed = 1;
            break;
        }
    }
    pthread_mutex_unlock(&g_sock_lock);

    if (failed) {
        state_lock();
        g_state.net_connected = 0;
        state_unlock();
        return -1;
    }
    return (total == len) ? total : -1;
#endif
}

static void apply_downlink(const proto_down_t *d, uint8_t *reply, int rlen) {
    if (rlen > 0)
        net_send(reply, rlen);

    switch (d->msg_id) {
    case MSG_PLAT_ACK:
        printf("[平台应答] 0x8001 ack_seq=%u ack_id=0x%04X result=%u\n",
               d->u.ack.ack_seq, d->u.ack.ack_id, d->u.ack.result);
        break;

    case MSG_DOOR_ALARM:
        state_lock();
        if (d->u.value == 1) {
            g_state.door_alarm = 1;
            printf("[平台下发] 样品箱门长时间开门，蜂鸣器报警\n");
        } else {
            g_state.door_alarm = 0;
            printf("[平台下发] 样品箱门报警解除\n");
        }
        recalc_alarm_locked();
        state_unlock();
        break;

    case MSG_FAN_SW:
        state_lock();
        g_state.fan_auto = 0;
        g_state.fan_on = d->u.value;
        if (d->u.value) fan_on(); else fan_off();
        printf("[平台下发] 风扇%s\n", d->u.value ? "打开" : "关闭");
        state_unlock();
        break;

    case MSG_TEMP_SET:
        state_lock();
        if (d->u.temp.hi > d->u.temp.lo) {
            g_state.temp_upper_100 = d->u.temp.hi;
            g_state.temp_lower_100 = d->u.temp.lo;
            printf("[平台下发] 温度阈值 上限=%.2f℃ 下限=%.2f℃\n",
                   d->u.temp.hi / 100.0, d->u.temp.lo / 100.0);
        } else {
            printf("[平台下发] 温度阈值非法(上限<=下限)，保持旧阈值\n");
        }
        state_unlock();
        break;

    case MSG_PHONE_SET:
        printf("[平台下发] 电话号码 = %s\n", (const char *)d->u.phone);
        break;

    case MSG_ACCESS_RSP:
        printf("[平台下发] 准入认证 = %s\n", d->u.value ? "通过" : "失败");
        break;

    case MSG_LOCK_CTRL:
        printf("[平台下发] %s\n", d->u.value == 1 ? "解锁" : "锁车");
        break;

    case MSG_WORK_STATE:
        state_lock();
        if (d->u.value == 1 || d->u.value == 2) {
            g_state.fatigue_alarm = 1;
            printf("[平台下发] %s，蜂鸣器报警\n",
                   d->u.value == 1 ? "疲劳驾驶" : "野外超时作业");
        } else {
            g_state.fatigue_alarm = 0;
            printf("[平台下发] 作业状态解除\n");
        }
        recalc_alarm_locked();
        state_unlock();
        break;

    default:
        printf("[平台下发] 未处理消息 ID=0x%04X\n", d->msg_id);
        break;
    }
}

static void *net_thread(void *arg) {
    (void)arg;
    uint8_t rx[PROTO_MAX_FRAME * 2];
    int rx_len = 0;
    time_t last_hb = 0;

    for (;;) {
        if (g_sockfd < 0) {
            state_lock();
            g_state.net_connected = 0;
            state_unlock();

            if (!net_connect()) {
                sleep(3);
                continue;
            }

            printf("[网络] 已连接平台 %s:%d\n", SERVER_IP, SERVER_PORT);
            upload_status();
        }

        if (time(NULL) - last_hb >= HEARTBEAT_INTERVAL_SEC) {
            uint8_t frame[PROTO_MAX_FRAME];
            int len;
            proto_lock();
            len = proto_build_0002(&g_ctx, frame, (int)sizeof(frame));
            proto_unlock();
            if (len > 0) net_send(frame, len);
            last_hb = time(NULL);
        }

        state_lock();
        if (g_state.upload_pending) {
            char f[256];
            strncpy(f, g_state.upload_file, sizeof(f) - 1);
            f[sizeof(f) - 1] = '\0';
            g_state.upload_pending = 0;
            state_unlock();
            upload_history_path(f);
        } else {
            state_unlock();
        }

#ifdef SIMULATION
        sleep(2);
#else
        {
            int fd, n;

            pthread_mutex_lock(&g_sock_lock);
            fd = g_sockfd;
            pthread_mutex_unlock(&g_sock_lock);
            if (fd < 0)
                continue;

            {
                struct pollfd pfd = { fd, POLLIN, 0 };
                if (poll(&pfd, 1, 100) <= 0)   /* 100ms，提高下行处理速度 */
                    continue;
            }

            n = recv(fd, rx + rx_len, (int)sizeof(rx) - rx_len, 0);
            if (n <= 0) {
                pthread_mutex_lock(&g_sock_lock);
                if (g_sockfd == fd) { close(g_sockfd); g_sockfd = -1; }
                pthread_mutex_unlock(&g_sock_lock);

                state_lock();
                g_state.net_connected = 0;
                state_unlock();

                rx_len = 0;
                continue;
            }
            rx_len += n;

            while (rx_len > 0) {
                proto_msg_t m;
                int r = proto_parse(rx, rx_len, &m);

                if (r == 0) break;
                if (r < 0) { rx_len = 0; break; }

                if (m.msg_id >= 0x8000) {
                    proto_down_t d;
                    uint8_t reply[PROTO_MAX_FRAME];
                    int rl;
                    proto_lock();
                    rl = proto_handle_down(&g_ctx, &m, &d,
                                           reply, (int)sizeof(reply));
                    proto_unlock();
                    apply_downlink(&d, reply, rl);
                }

                rx_len -= r;
                memmove(rx, rx + r, (size_t)rx_len);
            }
        }
#endif
    }
    return NULL;
}

/* ---------------- GPS ---------------- */
static int g_gps_fd = -1;

static void gps_uart_config(int fd) {
    struct termios opt;
    tcgetattr(fd, &opt);
    cfsetispeed(&opt, B115200);
    cfsetospeed(&opt, B115200);
    opt.c_cflag |= (CLOCAL | CREAD);
    opt.c_cflag &= ~CSIZE;  opt.c_cflag |= CS8;
    opt.c_cflag &= ~CSTOPB; opt.c_cflag &= ~PARENB;
    opt.c_cflag &= ~CRTSCTS;
    opt.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON);
    opt.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
    opt.c_oflag &= ~OPOST;
    opt.c_cc[VMIN] = 0;
    opt.c_cc[VTIME] = 1;
    tcsetattr(fd, TCSANOW, &opt);
}

int gps_open(void) {
#ifdef SIMULATION
    return 0;
#else
    if (g_gps_fd >= 0) return 0;
    g_gps_fd = open(DEV_GPS, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (g_gps_fd >= 0) gps_uart_config(g_gps_fd);
    return g_gps_fd;
#endif
}

void gps_close(void) {
#ifndef SIMULATION
    if (g_gps_fd >= 0) { close(g_gps_fd); g_gps_fd = -1; }
#endif
}

#define NMEA_BUF_SZ 1024
static char g_nmea_buf[NMEA_BUF_SZ];
static int  g_nmea_len = 0;

int gps_read_once(double *lat, double *lon,
                  int *yy, int *mo, int *dd, int *hh, int *mi, int *ss) {
#ifdef SIMULATION
    *lat = 38.123478; *lon = 114.999762;
    *yy = 26; *mo = 12; *dd = 12; *hh = 5; *mi = 29; *ss = 20;
    return 1;
#else
    int n;

    if (g_gps_fd < 0) return 0;

    n = read(g_gps_fd, g_nmea_buf + g_nmea_len, NMEA_BUF_SZ - 1 - g_nmea_len);
    if (n <= 0) return 0;
    g_nmea_len += n;
    g_nmea_buf[g_nmea_len] = '\0';

    for (;;) {
        char line[128];
        char *nl = strchr(g_nmea_buf, '\n');
        int raw_len, linelen;

        if (!nl) {
            if (g_nmea_len >= NMEA_BUF_SZ - 1)
                g_nmea_len = 0;
            return 0;
        }

        raw_len = (int)(nl - g_nmea_buf);
        linelen = raw_len;
        if (linelen >= (int)sizeof(line)) linelen = (int)sizeof(line) - 1;
        memcpy(line, g_nmea_buf, (size_t)linelen);
        line[linelen] = '\0';
        if (linelen > 0 && line[linelen - 1] == '\r')
            line[--linelen] = '\0';

        memmove(g_nmea_buf, nl + 1, (size_t)(g_nmea_len - raw_len - 1));
        g_nmea_len -= raw_len + 1;
        g_nmea_buf[g_nmea_len] = '\0';

        if (strncmp(line, "$GPGGA", 6) == 0)
            return parse_gga(line, lat, lon, yy, mo, dd, hh, mi, ss);
    }
#endif
}

static int parse_gga(char *line, double *lat, double *lon,
                     int *yy, int *mo, int *dd, int *hh, int *mi, int *ss) {
    char *tok[16];
    int cnt = 0;
    char *p = line;

    while ((tok[cnt] = strtok(cnt == 0 ? p : NULL, ",")) != NULL && cnt < 15)
        cnt++;

    if (cnt < 10) return 0;
    if (tok[6][0] == '0') return 0;

    {
        double lat_raw = atof(tok[2]);
        double lon_raw = atof(tok[4]);
        int lat_d = (int)(lat_raw / 100.0);
        int lon_d = (int)(lon_raw / 100.0);
        double lat_m = lat_raw - lat_d * 100.0;
        double lon_m = lon_raw - lon_d * 100.0;
        *lat = lat_d + lat_m / 60.0;
        *lon = lon_d + lon_m / 60.0;
        if (tok[3][0] == 'S') *lat = -*lat;
        if (tok[5][0] == 'W') *lon = -*lon;
    }

    if (strlen(tok[1]) >= 6) {
        *hh = (tok[1][0]-'0')*10 + (tok[1][1]-'0');
        *mi = (tok[1][2]-'0')*10 + (tok[1][3]-'0');
        *ss = (tok[1][4]-'0')*10 + (tok[1][5]-'0');
    }
    (void)yy; (void)mo; (void)dd;
    return 1;
}

void upload_history_path(const char *path) {
    FILE *fp;
    char line[256];
    uint8_t frame[PROTO_MAX_FRAME];
    int cnt = 0;

    fp = fopen(path, "r");
    if (!fp) {
        printf("uppath: 无法打开文件 %s\n", path);
        return;
    }

    printf("uppath: 开始上传历史路径 %s ...\n", path);

    while (fgets(line, sizeof(line), fp)) {
        double lon = 0, lat = 0, alt = 0, speed = 0, dir = 0, km = 0;
        int sats = 0;
        char d[16] = "", t[16] = "";
        int n;

        n = sscanf(line, "%15s %15s %lf %lf %lf %lf %lf %d %lf",
                   d, t, &lon, &lat, &alt, &speed, &dir, &sats, &km);

        if (n < 4)
            continue;
        if (lon < -180 || lon > 180 || lat < -90 || lat > 90)
            continue;

        {
            proto_0200_t r;
            int len;
            int temp_100;

            memset(&r, 0, sizeof(r));
            proto_set_status(&r.status, ST_LOCATED, 1);

            if (lat < 0) { proto_set_status(&r.status, ST_SOUTH, 1); lat = -lat; }
            if (lon < 0) { proto_set_status(&r.status, ST_WEST, 1); lon = -lon; }

            r.lat   = proto_deg_to_fixed(lat);
            r.lon   = proto_deg_to_fixed(lon);
            r.alt   = (uint16_t)(alt > 0 ? alt + 0.5 : 0);
            r.speed = (uint16_t)(speed * 10.0 + 0.5);
            r.dir   = (uint16_t)(dir >= 0 ? dir : 0);

            r.has_mile = 1;
            r.mile = (uint32_t)(km * 10.0 + 0.5);

            if (strlen(d) >= 6 && strlen(t) >= 6) {
                int yy = (d[0]-'0')*10 + (d[1]-'0');
                int mo = (d[2]-'0')*10 + (d[3]-'0');
                int dd = (d[4]-'0')*10 + (d[5]-'0');
                int hh = (t[0]-'0')*10 + (t[1]-'0');
                int mi = (t[2]-'0')*10 + (t[3]-'0');
                int ss = (t[4]-'0')*10 + (t[5]-'0');

                proto_bcd_time(r.time, 2000 + yy, mo, dd, hh, mi, ss);
                proto_beijing_to_utc(r.time);
            } else {
                time_t now = time(NULL);
                struct tm *utc = gmtime(&now);
                proto_bcd_time(r.time, utc->tm_year + 1900, utc->tm_mon + 1,
                               utc->tm_mday, utc->tm_hour, utc->tm_min, utc->tm_sec);
            }

            state_lock();
            temp_100 = g_state.temp_100;
            state_unlock();
            r.has_temp = 1;
            r.temp = (int16_t)temp_100;

            proto_lock();
            len = proto_build_0200(&g_ctx, &r, frame, (int)sizeof(frame));
            proto_unlock();

            if (len > 0) {
                if (net_send(frame, len) > 0)
                    printf("uppath: [%d] %s %s lat=%.6f lon=%.6f\n",
                           cnt + 1, d, t, lat, lon);
                else
                    printf("uppath: [%d] 发送失败\n", cnt + 1);
            }
        }

        cnt++;
        usleep(100000);
    }

    fclose(fp);
    printf("uppath: 历史路径上传完成，共 %d 个坐标点\n", cnt);
}

pthread_t net_start(void) {
    pthread_t tid;
    pthread_create(&tid, NULL, net_thread, NULL);
    return tid;
}