#ifndef __NET_H__
#define __NET_H__

#include <stdint.h>
#include <pthread.h>

/* =====================================================================
 *  网络通信(TCP 上报平台) 与 GPS 定位封装
 * ===================================================================== */

/* ---- 网络 ---- */
int  net_init(void);                       /* 创建并连接平台套接字 */
int  net_connect(void);                    /* (重)连接平台，成功返回 1 */
void net_close(void);
int  net_send(const uint8_t *frame, int len);  /* 发送完整帧，成功返回字节数 */
pthread_t net_start(void);                 /* 启动网络接收线程 */

/* ---- GPS ---- */
int  gps_open(void);                       /* 打开并配置 GPS 串口 */
void gps_close(void);
/* 非阻塞读取并解析 $GPGGA，定位成功返回 1 并填充经纬度/时间(UTC)，否则 0 */
int  gps_read_once(double *lat, double *lon,
                   int *yy, int *mo, int *dd, int *hh, int *mi, int *ss);

/* ---- uppath 历史路径上传(供网络线程调用) ---- */
void upload_history_path(const char *path);

#endif /* __NET_H__ */
