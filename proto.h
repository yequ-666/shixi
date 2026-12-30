#ifndef PROTO_H
#define PROTO_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------- 缓冲区大小 ---------- */
#define PROTO_MAX_BODY   256
#define PROTO_MAX_FRAME  600   /* 22头 + 256体 + 1校验，转义后最坏翻倍 + 首尾7E */

/* ---------- 结果码（0x0001 / 0x0019 消息体中的“结果”字段） ---------- */
#define PROTO_OK        0   /* 成功/确认 */
#define PROTO_FAIL      1   /* 失败 */
#define PROTO_FORMAT    2   /* 消息有误 */
#define PROTO_UNSUP     3   /* 不支持 */

/* ---------- 消息 ID ---------- */
#define MSG_TERM_ACK    0x0001  /* 终端通用应答（上行） */
#define MSG_HEARTBEAT   0x0002  /* 终端心跳（上行） */
#define MSG_TEMP_ACK    0x0019  /* 终端温度阈值设置应答（上行） */
#define MSG_ID_VERIFY   0x0066  /* 勘探队员身份验证（上行） */
#define MSG_POS_REPORT  0x0200  /* 位置报警汇报（上行） */
#define MSG_PLAT_ACK    0x8001  /* 平台通用应答（下行） */
#define MSG_DOOR_ALARM  0x8811  /* 平台下发样品箱门开报警（下行） */
#define MSG_FAN_SW      0x8812  /* 平台下发风扇开关（下行） */
#define MSG_PHONE_SET   0x8813  /* 平台下发电话号码（下行） */
#define MSG_ACCESS_RSP  0x8816  /* 平台下发准入认证应答（下行） */
#define MSG_LOCK_CTRL   0x8817  /* 平台下发解锁/锁车（下行） */
#define MSG_WORK_STATE  0x8818  /* 平台下发疲劳驾驶/野外超时状态（下行） */
#define MSG_TEMP_SET    0x8819  /* 平台下发温度阈值设置（下行） */

/* ---------- 0x0200 报警标志位（消息体偏移 0 的 DWORD） ---------- */
#define ALM_EMERGENCY     0   /* 紧急报警 */
#define ALM_OVERSPEED     1   /* 超速 */
#define ALM_FATIGUE       2   /* 疲劳驾驶 */
#define ALM_WARN          3   /* 预警 */
#define ALM_GNSS_FAULT    4   /* GNSS 模块故障 */
#define ALM_GNSS_ANT_OPEN 5   /* GNSS 天线未接/被剪断 */
#define ALM_GNSS_ANT_SHORT 6  /* GNSS 天线短路 */
#define ALM_BUZZER        15  /* 蜂鸣器报警 */
#define ALM_LIGHT_FLASH   16  /* 光闪烁报警 */
#define ALM_FLAME         17  /* 火焰检测报警 */
#define ALM_GAS           18  /* 可燃气体检测报警 */
#define ALM_ALCOHOL       19  /* 酒精检测报警 */
#define ALM_LIGHT_ABN     20  /* 光照异常检测报警 */
#define ALM_ILLEGAL_DOOR  31  /* 非法开门 */

/* ---------- 0x0200 状态位（消息体偏移 4 的 DWORD） ---------- */
#define ST_ACC            0   /* 1=ACC 开 */
#define ST_LOCATED        1   /* 1=定位 */
#define ST_SOUTH          2   /* 1=南纬 */
#define ST_WEST           3   /* 1=西经 */
#define ST_DOOR_LOCK      12  /* 1=车门加锁 */
#define ST_SAMPLE_DOOR    22  /* 1=样品箱门开/异常 */
#define ST_FAN            23  /* 1=风扇开 */
#define ST_RELAY          24  /* 1=继电器开 */
#define ST_ACCESS_OK      25  /* 1=准入通过 */
#define ST_INSTR_DOOR     26  /* 1=仪器舱门开 */
#define ST_CORE_LOCK      27  /* 1=岩芯箱锁开 */

/* ---------- 协议上下文（终端号、流水号、温度阈值） ---------- */
typedef struct {
    uint8_t  phone[6];    /* 终端手机号 BCD[6]，如 09 11 11 22 22 01 */
    uint8_t  devid[6];    /* 终端 ID BCD[6] */
    uint16_t seq;         /* 下一个上行流水号，组帧时自动 +1 */
    int16_t  temp_hi;     /* 当前生效温度上限，1/100℃，有符号 */
    int16_t  temp_lo;     /* 当前生效温度下限，1/100℃，有符号 */
    uint8_t  temp_valid;  /* 1=已由 0x8819 设置过阈值 */
} proto_ctx_t;

/* ---------- 解析出来的一帧 ---------- */
typedef struct {
    uint16_t msg_id;
    uint16_t attr;        /* 消息体属性原值 */
    uint16_t seq;         /* 消息流水号 */
    uint8_t  phone[6];    /* 消息头中的手机号 BCD[6] */
    uint8_t  devid[6];    /* 消息头中的终端 ID BCD[6] */
    int      body_len;
    uint8_t  body[PROTO_MAX_BODY];
} proto_msg_t;

/* ---------- 0x0200 位置报警汇报 ---------- */
typedef struct {
    uint32_t alarm;       /* 报警标志，用 ALM_xxx 位号 */
    uint32_t status;      /* 状态位，用 ST_xxx 位号 */
    uint32_t lat;         /* 纬度：度×10^6，无符号；南纬由 ST_SOUTH 表示 */
    uint32_t lon;         /* 经度：度×10^6，无符号；西经由 ST_WEST 表示 */
    uint16_t alt;         /* 高程，米 */
    uint16_t speed;       /* 速度，0.1 km/h */
    uint16_t dir;         /* 方向，0-359，正北为 0 */
    uint8_t  time[6];     /* BCD[6] YYMMDDhhmmss，UTC 时间 */
    uint8_t  has_mile;    /* 1=带 0x01 里程附加项 */
    uint32_t mile;        /* 里程，0.1 km */
    uint8_t  has_temp;    /* 1=带 0xE1 样品箱温度附加项 */
    int16_t  temp;        /* 温度，1/100℃，有符号（补码上报） */
} proto_0200_t;

/* ---------- 下行消息解析结果 ---------- */
typedef struct {
    uint16_t msg_id;
    uint16_t seq;         /* 下行帧自身的流水号 */
    union {
        struct { uint16_t ack_seq, ack_id; uint8_t result; } ack; /* 0x8001 */
        uint8_t  value;       /* 0x8811/8812/8816/8817/8818 的 1 字节参数 */
        uint8_t  phone[13];   /* 0x8813 电话号码，ASCII，末尾补 '\0' */
        struct { int16_t hi, lo; } temp;  /* 0x8819 上限/下限，1/100℃ */
    } u;
} proto_down_t;

/* ---------- 组帧 / 解析 ---------- */

/* 组一帧：自动填头、算校验、转义、加首尾 7E；ctx->seq 自动 +1。
 * 返回帧总长度（>0），失败返回 -1。 */
int proto_frame(proto_ctx_t *ctx, uint16_t msg_id, const uint8_t *body, int body_len,
                uint8_t *out, int cap);

/* 从接收缓冲解析一帧（处理半包/粘包/7E转义）。
 * 返回 >0：解析出一帧，返回值 = 消耗的字节数（含前导垃圾，可继续循环解析后续帧）
 * 返回  0：数据不全（半包），需继续接收
 * 返回 -1：本缓冲内没有可用帧（垃圾/坏帧/超长），out 未被修改；调用方清空缓冲
 *          或丢到下一个 7E 再试。坏帧后紧跟好帧时会跳过坏帧解析出好帧 */
int proto_parse(uint8_t *buf, int len, proto_msg_t *out);

/* ---------- 上行组包（返回帧长度，失败 -1） ---------- */
int proto_build_0002(proto_ctx_t *ctx, uint8_t *out, int cap);
int proto_build_0066(proto_ctx_t *ctx, const uint8_t card[4], const char code[3],
                     uint8_t *out, int cap);
int proto_build_0001(proto_ctx_t *ctx, uint16_t ack_seq, uint16_t ack_id, uint8_t result,
                     uint8_t *out, int cap);
int proto_build_0019(proto_ctx_t *ctx, uint16_t ack_seq, uint8_t result,
                     int16_t hi, int16_t lo, uint8_t *out, int cap);
int proto_build_0200(proto_ctx_t *ctx, const proto_0200_t *r, uint8_t *out, int cap);

/* 把 0x0200 的消息体解析成结构体；成功返回 0，失败 -1（含未知附加项时跳过） */
int proto_parse_0200(const proto_msg_t *m, proto_0200_t *r);

/* ---------- 下行处理 ---------- */

/* 只解析不产生应答，成功 0 / 失败 -1 */
int proto_parse_down(const proto_msg_t *m, proto_down_t *d);

/* 下行统一入口：解析 + 更新阈值状态 + 生成应答复帧。
 * 返回应答复帧长度（写入 reply）；返回 0 表示本条无需应答（0x8001）；
 * 返回 -1 表示参数错误。 */
int proto_handle_down(proto_ctx_t *ctx, const proto_msg_t *m, proto_down_t *d,
                      uint8_t *reply, int cap);

/* ---------- 工具 ---------- */
void proto_set_alarm(uint32_t *alarm, int bit, int on);
void proto_set_status(uint32_t *status, int bit, int on);
uint32_t proto_deg_to_fixed(double deg);          /* 38.123478 -> 38123478 */
void proto_bcd_time(uint8_t t[6], int yy, int mm, int dd, int hh, int mi, int ss);
void proto_beijing_to_utc(uint8_t t[6]);          /* 原地北京时间 BCD 减 8 小时 */

#ifdef __cplusplus
}
#endif

#endif /* PROTO_H */

