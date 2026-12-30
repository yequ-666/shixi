#include "proto.h"
#include <string.h>

/* ============================================================
 * 第 2 步 基础层（全部 static，仅供本文件内部使用）
 * ============================================================ */

/* ---------- 1. 大端读写 ---------- */
static void put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)(v & 0xFF);
}

static void put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)(v & 0xFF);
}

static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static uint32_t get32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8)  | (uint32_t)p[3];
}

/* ---------- 2. 异或校验：从消息ID首字节起逐字节异或 ---------- */
static uint8_t checksum(const uint8_t *p, int n)
{
    uint8_t x = 0;
    int i;
    for (i = 0; i < n; i++)
        x ^= p[i];
    return x;
}

/* ---------- 3. 转义：7E -> 7D 02，7D -> 7D 01 ---------- */
static int escape(const uint8_t *in, int n, uint8_t *out, int cap)
{
    int i, o = 0;
    for (i = 0; i < n; i++) {
        uint8_t c = in[i];
        if (c == 0x7E || c == 0x7D) {
            if (o + 2 > cap) return -1;
            out[o++] = 0x7D;
            out[o++] = (c == 0x7E) ? 0x02 : 0x01;
        } else {
            if (o + 1 > cap) return -1;
            out[o++] = c;
        }
    }
    return o;
}

/* ---------- 4. 反转义：7D 02 -> 7E，7D 01 -> 7D ---------- */
static int unescape(const uint8_t *in, int n, uint8_t *out, int cap)
{
    int i, o = 0;
    for (i = 0; i < n; i++) {
        uint8_t c = in[i];
        if (c == 0x7D) {
            if (i + 1 >= n) return -1;      /* 7D 后面没字节，半截转义 */
            c = in[++i];
            if (c == 0x02)      c = 0x7E;
            else if (c == 0x01) c = 0x7D;
            else                return -1;  /* 非法转义 */
        } else if (c == 0x7E) {
            return -1;                      /* 帧内出现未转义的 7E */
        }
        if (o + 1 > cap) return -1;
        out[o++] = c;
    }
    return o;
}

/* ---------- 5. BCD 互转：1 字节装两位十进制 ---------- */
static int bcd2bin(uint8_t b)
{
    return ((b >> 4) & 0x0F) * 10 + (b & 0x0F);
}

static uint8_t bin2bcd(int v)
{
    return (uint8_t)(((v / 10) << 4) | (v % 10));
}
/* ============================================================
 * 第 3 步 组帧 proto_frame
 * ============================================================ */
int proto_frame(proto_ctx_t *ctx, uint16_t msg_id, const uint8_t *body, int body_len,
                uint8_t *out, int cap)
{
    uint8_t raw[22 + PROTO_MAX_BODY + 1];   /* 头 + 体 + 校验，未转义 */
    uint8_t esc[PROTO_MAX_BODY * 2 + 64];   /* 转义后的内容 */
    int raw_len, esc_len;

    if (!ctx || !out || body_len < 0 || body_len > PROTO_MAX_BODY)
        return -1;
    if (body_len > 0 && !body)
        return -1;

    raw_len = 22 + body_len + 1;

    /* 1. 填 22 字节消息头 */
    put16(raw + 0, msg_id);                      /* 消息 ID */
    put16(raw + 2, (uint16_t)(body_len & 0x03FF)); /* 消息体属性：只留低 10 位长度 */
    memcpy(raw + 4, ctx->phone, 6);              /* 手机号 BCD[6] */
    memcpy(raw + 10, ctx->devid, 6);             /* 终端 ID BCD[6] */
    put16(raw + 16, ctx->seq);                   /* 流水号 */
    put32(raw + 18, 0);                          /* 封装项：不分包填 0 */

    /* 2. 拼消息体 */
    if (body_len > 0)
        memcpy(raw + 22, body, (size_t)body_len);

    /* 3. 算校验：消息ID首字节起，到消息体末尾 */
    raw[22 + body_len] = checksum(raw, 22 + body_len);

    /* 4. 对 头+体+校验 整段转义 */
    esc_len = escape(raw, raw_len, esc, (int)sizeof(esc));
    if (esc_len < 0)
        return -1;
    if (esc_len + 2 > cap)
        return -1;

    /* 5. 首尾加 7E，输出 */
    out[0] = 0x7E;
    memcpy(out + 1, esc, (size_t)esc_len);
    out[esc_len + 1] = 0x7E;

    ctx->seq++;                                  /* 流水号自增，留给下一帧 */
    return esc_len + 2;
}
/* ============================================================
 * 第 4 步 解析 proto_parse
 * 返回 >0：解析出一帧，返回值 = 消耗的字节数（含前导垃圾，调用方 buf += r 继续循环）
 * 返回  0：数据不够（半包，帧头 7E 之后还没有结束 7E），等待更多数据
 * 返回 -1：本缓冲内没有可用帧（全是垃圾/坏帧/超长），out 不写入，调用方清空或
 *          丢到下一个 7E 再试；坏帧后面若紧跟好帧，会跳过坏帧直接解析出好帧
 * ============================================================ */
int proto_parse(uint8_t *buf, int len, proto_msg_t *out)
{
    int pos = 0;

    if (!buf || !out || len <= 0)
        return 0;

    while (pos < len) {
        int start, i, end, raw_len, blen;
        uint16_t attr;
        uint8_t tmp[22 + PROTO_MAX_BODY + 1];

        /* 1. 找帧起始 7E；前面的垃圾算已消费 */
        while (pos < len && buf[pos] != 0x7E)
            pos++;
        if (pos >= len)
            return -1;                                /* 全是垃圾，无帧起始 */

        start = pos;

        /* 2. 找结束 7E：7D 后面一字节是转义内容，不能当结束符 */
        for (i = start + 1; i < len; i++) {
            if (buf[i] == 0x7D) { i++; continue; }
            if (buf[i] == 0x7E) break;
        }
        if (i >= len) {
            if (start > 0) return start;              /* 先把前面垃圾消费掉 */
            if (len > PROTO_MAX_FRAME) return -1;     /* 超长不可能是合法帧 */
            return 0;                                 /* 半包，等更多数据 */
        }
        end = i;

        /* 3. 反转义（7D02→7E，7D01→7D；非法转义返回 -1） */
        raw_len = unescape(buf + start + 1, end - start - 1,
                           tmp, (int)sizeof(tmp));

        /* 4. 长度与校验 */
        if (raw_len >= 23) {
            attr = get16(tmp + 2);
            blen = (int)(attr & 0x03FF);
            if (raw_len == 22 + blen + 1 &&
                checksum(tmp, 22 + blen) == tmp[22 + blen]) {
                out->msg_id   = get16(tmp + 0);
                out->attr     = attr;
                memcpy(out->phone, tmp + 4, 6);
                memcpy(out->devid, tmp + 10, 6);
                out->seq      = get16(tmp + 16);
                out->body_len = blen;
                if (blen > 0)
                    memcpy(out->body, tmp + 22, (size_t)blen);
                return end + 1;                       /* 消费到本帧结束 7E */
            }
        }

        /* 5. 候选帧不合法（空帧/转义错/长度错/校验错）：跳过它 */
        pos = end + 1;
    }
    return -1;                                        /* 全是坏帧，无可用帧 */
}


/* ============================================================
 * 第 5 步 上行 5 条：0002 / 0066 / 0001 / 0019 / 0200 + parse_0200
 * ============================================================ */

/* 0x0002 终端心跳：消息体为空（长 0） */
int proto_build_0002(proto_ctx_t *ctx, uint8_t *out, int cap)
{
    return proto_frame(ctx, MSG_HEARTBEAT, NULL, 0, out, cap);
}

/* 0x0066 勘探队员身份验证：队员卡 BYTE[4] + 授权码 BYTE[3]（ASCII/原值） */
int proto_build_0066(proto_ctx_t *ctx, const uint8_t card[4], const char code[3],
                     uint8_t *out, int cap)
{
    uint8_t body[7];

    if (!card || !code)
        return -1;
    memcpy(body, card, 4);
    memcpy(body + 4, code, 3);
    return proto_frame(ctx, MSG_ID_VERIFY, body, 7, out, cap);
}

/* 0x0001 终端通用应答：应答流水号(2) + 应答ID(2) + 结果(1) */
int proto_build_0001(proto_ctx_t *ctx, uint16_t ack_seq, uint16_t ack_id, uint8_t result,
                     uint8_t *out, int cap)
{
    uint8_t body[5];

    put16(body + 0, ack_seq);
    put16(body + 2, ack_id);
    body[4] = result;
    return proto_frame(ctx, MSG_TERM_ACK, body, 5, out, cap);
}

/* 0x0019 温度阈值设置应答：
 * 应答流水号(2) + 应答ID(2，固定 0x8819) + 结果(1) + 上限(2) + 下限(2) */
int proto_build_0019(proto_ctx_t *ctx, uint16_t ack_seq, uint8_t result,
                     int16_t hi, int16_t lo, uint8_t *out, int cap)
{
    uint8_t body[9];

    put16(body + 0, ack_seq);
    put16(body + 2, MSG_TEMP_SET);
    body[4] = result;
    put16(body + 5, (uint16_t)hi);
    put16(body + 7, (uint16_t)lo);
    return proto_frame(ctx, MSG_TEMP_ACK, body, 9, out, cap);
}

/* 0x0200 位置报警汇报：基本体 28 字节 + 可选附加项 0x01 里程 / 0xE1 温度 */
int proto_build_0200(proto_ctx_t *ctx, const proto_0200_t *r, uint8_t *out, int cap)
{
    uint8_t body[28 + 6 + 4];
    int n = 28;

    if (!ctx || !r)
        return -1;

    put32(body + 0, r->alarm);
    put32(body + 4, r->status);
    put32(body + 8, r->lat);
    put32(body + 12, r->lon);
    put16(body + 16, r->alt);
    put16(body + 18, r->speed);
    put16(body + 20, r->dir);
    memcpy(body + 22, r->time, 6);

    if (r->has_mile) {
        body[n++] = 0x01;
        body[n++] = 0x04;
        put32(body + n, r->mile);
        n += 4;
    }
    if (r->has_temp) {
        body[n++] = 0xE1;
        body[n++] = 0x02;
        put16(body + n, (uint16_t)r->temp);   /* 负温按 int16 补码 */
        n += 2;
    }
    return proto_frame(ctx, MSG_POS_REPORT, body, n, out, cap);
}

/* 把 0x0200 的消息体解析成结构体：
 * 少于 28 字节返回 -1；已知附加项 0x01(4B 里程)/0xE1(2B 温度)，
 * 其他 ID 按“ID + 长度”跳过；长度越界返回 -1 */
int proto_parse_0200(const proto_msg_t *m, proto_0200_t *r)
{
    int pos;

    if (!m || !r || m->body_len < 28)
        return -1;

    memset(r, 0, sizeof(*r));
    r->alarm  = get32(m->body + 0);
    r->status = get32(m->body + 4);
    r->lat    = get32(m->body + 8);
    r->lon    = get32(m->body + 12);
    r->alt    = get16(m->body + 16);
    r->speed  = get16(m->body + 18);
    r->dir    = get16(m->body + 20);
    memcpy(r->time, m->body + 22, 6);

    pos = 28;
    while (pos < m->body_len) {
        uint8_t id, len;

        if (pos + 2 > m->body_len)
            return -1;
        id  = m->body[pos];
        len = m->body[pos + 1];
        if (pos + 2 + (int)len > m->body_len)
            return -1;

        if (id == 0x01 && len == 4) {
            r->has_mile = 1;
            r->mile = get32(m->body + pos + 2);
        } else if (id == 0xE1 && len == 2) {
            r->has_temp = 1;
            r->temp = (int16_t)get16(m->body + pos + 2);
        }
        /* 未知附加项：按长度跳过 */
        pos += 2 + (int)len;
    }
    return 0;
}

/* ============================================================
 * 第 6 步 下行 8 条解析 + 统一应答
 * ============================================================ */

/* 是否已知下行消息 ID */
static int is_down_msg(uint16_t id)
{
    switch (id) {
    case MSG_PLAT_ACK:
    case MSG_DOOR_ALARM:
    case MSG_FAN_SW:
    case MSG_PHONE_SET:
    case MSG_ACCESS_RSP:
    case MSG_LOCK_CTRL:
    case MSG_WORK_STATE:
    case MSG_TEMP_SET:
        return 1;
    default:
        return 0;
    }
}

/* 只解析下行消息体（不生成应答），成功 0 / 失败 -1
 * 已知 ID 但消息体长度不对也返回 -1，由调用方区分“格式错/未知 ID” */
int proto_parse_down(const proto_msg_t *m, proto_down_t *d)
{
    if (!m || !d)
        return -1;

    memset(d, 0, sizeof(*d));
    d->msg_id = m->msg_id;
    d->seq    = m->seq;

    switch (m->msg_id) {
    case MSG_PLAT_ACK:                        /* 0x8001：应答流水号(2)+应答ID(2)+结果(1) */
        if (m->body_len != 5)
            return -1;
        d->u.ack.ack_seq = get16(m->body + 0);
        d->u.ack.ack_id  = get16(m->body + 2);
        d->u.ack.result  = m->body[4];
        return 0;

    case MSG_DOOR_ALARM:                      /* 0x8811：报警 1 字节 */
    case MSG_FAN_SW:                          /* 0x8812：开关 1 字节 */
    case MSG_ACCESS_RSP:                      /* 0x8816：认证应答 1 字节 */
    case MSG_LOCK_CTRL:                       /* 0x8817：解锁/锁车 1 字节 */
    case MSG_WORK_STATE:                      /* 0x8818：作业状态 1 字节 */
        if (m->body_len != 1)
            return -1;
        d->u.value = m->body[0];
        return 0;

    case MSG_PHONE_SET:                       /* 0x8813：电话号码 ASCII[12]，不足补 00 */
        if (m->body_len != 12)
            return -1;
        memcpy(d->u.phone, m->body, 12);
        d->u.phone[12] = '\0';
        return 0;

    case MSG_TEMP_SET:                        /* 0x8819：上限 WORD + 下限 WORD（int16 补码） */
        if (m->body_len != 4)
            return -1;
        d->u.temp.hi = (int16_t)get16(m->body + 0);
        d->u.temp.lo = (int16_t)get16(m->body + 2);
        return 0;

    default:
        return -1;
    }
}

/* 下行统一处理入口：解析 + 更新温度阈值 + 生成应答复帧
 * 返回应答复帧长度（写入 reply）；0 = 本条无需应答（0x8001）；-1 = 参数错误。
 * 规则：
 *   - 分包位 bit13 / 加密位 bit10~12 非 0        → 0001 结果 3（不支持）
 *   - 已知 ID 但长度/格式不对                    → 0001 结果 2（消息有误）
 *   - 未知消息 ID                                → 0001 结果 3（不支持）
 *   - 0x8001                                     → 不应答，结果码放 d->u.ack.result
 *   - 0x8819 上限>下限：更新 ctx，回 0x0019 结果 0 + 新值
 *            上限<=下限：不改 ctx，回 0x0019 结果 1 + 旧值（没设置过填 0）
 *   - 其余已知下行（8811/8812/8813/8816/8817/8818）→ 0001 结果 0
 */
int proto_handle_down(proto_ctx_t *ctx, const proto_msg_t *m, proto_down_t *d,
                      uint8_t *reply, int cap)
{
    if (!ctx || !m || !d || !reply || cap <= 0)
        return -1;

    /* 先记下下行帧的 ID / 流水号（即使后面格式错，调用方也能看到） */
    memset(d, 0, sizeof(*d));
    d->msg_id = m->msg_id;
    d->seq    = m->seq;

    /* 1. 分包 / 加密：本实验不支持，直接回结果 3 */
    if (m->attr & 0x3C00u)
        return proto_build_0001(ctx, m->seq, m->msg_id, PROTO_UNSUP, reply, cap);

    /* 2. 解析消息体；失败时区分“已知 ID 格式错”和“未知 ID” */
    if (proto_parse_down(m, d) != 0) {
        uint8_t result = is_down_msg(m->msg_id) ? PROTO_FORMAT : PROTO_UNSUP;
        return proto_build_0001(ctx, m->seq, m->msg_id, result, reply, cap);
    }

    /* 3. 0x8001 平台通用应答：不回包，结果码留在 d->u.ack.result */
    if (m->msg_id == MSG_PLAT_ACK)
        return 0;

    /* 4. 0x8819 温度阈值设置：只回 0x0019，不再回 0x0001 */
    if (m->msg_id == MSG_TEMP_SET) {
        int16_t hi = d->u.temp.hi;
        int16_t lo = d->u.temp.lo;

        if (hi > lo) {                        /* 合法：更新并回新值 */
            ctx->temp_hi = hi;
            ctx->temp_lo = lo;
            ctx->temp_valid = 1;
            return proto_build_0019(ctx, m->seq, PROTO_OK, hi, lo, reply, cap);
        }
        if (ctx->temp_valid)                  /* 非法：不改，回旧值 */
            return proto_build_0019(ctx, m->seq, PROTO_FAIL,
                                    ctx->temp_hi, ctx->temp_lo, reply, cap);
        return proto_build_0019(ctx, m->seq, PROTO_FAIL, 0, 0, reply, cap);
    }

    /* 5. 其余已解析成功的下行：回 0001 结果 0 */
    return proto_build_0001(ctx, m->seq, m->msg_id, PROTO_OK, reply, cap);
}

/* ============================================================
 * 第 7 步 工具函数：位设置 / 角度换算 / BCD 时间 / 北京时间转 UTC
 * ============================================================ */

/* 把 32 位 DWORD 的第 bit 位置 1 或清 0（bit 范围 0~31） */
static void set_bit32(uint32_t *dw, int bit, int on)
{
    if (!dw || bit < 0 || bit > 31)
        return;
    if (on)
        *dw |= (1u << bit);
    else
        *dw &= ~(1u << bit);
}

void proto_set_alarm(uint32_t *alarm, int bit, int on)
{
    set_bit32(alarm, bit, on);
}

void proto_set_status(uint32_t *status, int bit, int on)
{
    set_bit32(status, bit, on);
}

/* 度 -> 度×10^6（四舍五入取整）；南纬/西经由调用方取绝对值后用状态位表示 */
uint32_t proto_deg_to_fixed(double deg)
{
    double scaled = deg * 1000000.0 + (deg >= 0.0 ? 0.5 : -0.5);
    return (uint32_t)(int32_t)scaled;
}

/* 6 个整数 -> BCD[6]：YY MM DD hh mm ss */
void proto_bcd_time(uint8_t t[6], int yy, int mm, int dd, int hh, int mi, int ss)
{
    if (!t)
        return;
    t[0] = bin2bcd(yy % 100);
    t[1] = bin2bcd(mm);
    t[2] = bin2bcd(dd);
    t[3] = bin2bcd(hh);
    t[4] = bin2bcd(mi);
    t[5] = bin2bcd(ss);
}

/* 某年某月的天数（处理闰年：4 年一闰，100 年不闰，400 年再闰） */
static int days_in_month(int year, int month)
{
    switch (month) {
    case 1: case 3: case 5: case 7: case 8: case 10: case 12:
        return 31;
    case 4: case 6: case 9: case 11:
        return 30;
    case 2:
        return ((year % 4 == 0 && year % 100 != 0) || year % 400 == 0) ? 29 : 28;
    default:
        return 0;
    }
}

/* 原地把北京时间 BCD[6] 减 8 小时得到 UTC；处理跨日/跨月/跨年/闰年 */
void proto_beijing_to_utc(uint8_t t[6])
{
    int yy, mm, dd, hh, mi, ss;

    if (!t)
        return;
    yy = bcd2bin(t[0]);
    mm = bcd2bin(t[1]);
    dd = bcd2bin(t[2]);
    hh = bcd2bin(t[3]);
    mi = bcd2bin(t[4]);
    ss = bcd2bin(t[5]);

    hh -= 8;
    if (hh < 0) {
        hh += 24;
        dd -= 1;
        if (dd < 1) {
            mm -= 1;
            if (mm < 1) {
                mm = 12;
                yy = (yy + 99) % 100;       /* 年份退 1（00 -> 99） */
            }
            dd = days_in_month(2000 + yy, mm);
            if (dd == 0) dd = 1;            /* 输入月份非法时兜底，不产生 0 日 */
        }
    }

    t[0] = bin2bcd(yy % 100);
    t[1] = bin2bcd(mm);
    t[2] = bin2bcd(dd);
    t[3] = bin2bcd(hh);
    t[4] = bin2bcd(mi);
    t[5] = bin2bcd(ss);
}
