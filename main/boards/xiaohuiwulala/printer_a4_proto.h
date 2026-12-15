/**
 * A4 打印指令协议 v1.2（去掉压缩）
 * 文档：docs/printer-a4-protocol-v1.2.md
 * 来源：A4打印指令说明-v1.2（去掉压缩）(1).pdf
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------- 通用帧头 10 22 ---------- */
#define A4_PROTO_SYNC0              0x10
#define A4_PROTO_SYNC1              0x22

#define A4_PROTO_CMD_IMG            0x00  /* 原始图像 */
#define A4_PROTO_CMD_IMG_ALT        0x04  /* 图像（说明书流程中的可选命令字） */
#define A4_PROTO_CMD_CTRL           0x81

#define A4_PROTO_CTRL_START         0x30  /* 打印前定位 */
#define A4_PROTO_CTRL_END           0x40  /* 打印后定位 */
#define A4_PROTO_ACK_OK             0x00

/* ---------- 状态查询 10 04 05 → B1 B2 ---------- */
#define A4_PROTO_STATUS_B0          0x10
#define A4_PROTO_STATUS_B1          0x04
#define A4_PROTO_STATUS_B2          0x05

#define A4_STATUS_NO_PAPER          (1u << 0)
#define A4_STATUS_OVERHEAT          (1u << 1)
#define A4_STATUS_BATTERY_LOW_A     (1u << 2)
#define A4_STATUS_PRINTING          (1u << 3)
#define A4_STATUS_COVER_OPEN        (1u << 4)
#define A4_STATUS_BATTERY_LOW_B     (1u << 5)
#define A4_STATUS_A4_DONE           (1u << 6)  /* A4 纸打印完成 */
#define A4_STATUS_JAM_OR_PAUSE      (1u << 7)

/* ---------- 黑度 / 速度 / 电量（可选配置用） ---------- */
#define A4_PROTO_DENSITY_PREFIX     0x10, 0x02, 0x15, 0x57, 0x01
#define A4_PROTO_SPEED_PREFIX       0x10, 0x02, 0x16, 0x57, 0x01
#define A4_PROTO_BATTERY_CMD        0x10, 0x18, 0x03

static inline bool a4_proto_is_img_cmd(uint8_t cmd)
{
    return cmd == A4_PROTO_CMD_IMG || cmd == A4_PROTO_CMD_IMG_ALT;
}

static inline bool a4_proto_is_ctrl_start(const uint8_t *p, size_t n)
{
    return n >= 4 && p[0] == A4_PROTO_SYNC0 && p[1] == A4_PROTO_SYNC1 &&
           p[2] == A4_PROTO_CMD_CTRL && p[3] == A4_PROTO_CTRL_START;
}

static inline bool a4_proto_is_ctrl_end(const uint8_t *p, size_t n)
{
    return n >= 4 && p[0] == A4_PROTO_SYNC0 && p[1] == A4_PROTO_SYNC1 &&
           p[2] == A4_PROTO_CMD_CTRL && p[3] == A4_PROTO_CTRL_END;
}

static inline bool a4_proto_job_has_end_frame(const uint8_t *body, size_t total)
{
    return total >= 4 && a4_proto_is_ctrl_end(body + total - 4, 4);
}

/** 黑度 10 02 15 57 01 D / 速度 10 02 16 57 01 D → 6 字节；否则 0 */
static inline size_t a4_proto_config_cmd_length(const uint8_t *p, size_t n)
{
    if (p == NULL || n < 6 || p[0] != 0x10 || p[1] != 0x02 || p[4] != 0x01) {
        return 0;
    }
    if (p[2] == 0x15 && p[3] == 0x57) {
        return 6; /* density */
    }
    if (p[2] == 0x16 && p[3] == 0x57) {
        return 6; /* speed */
    }
    return 0;
}

/**
 * 云端 bin 可能以黑度/速度命令开头，再跟 10 22 81 30。
 * 返回成帧起点偏移；找不到开始帧返回 (size_t)-1。
 */
static inline size_t a4_proto_framed_offset(const uint8_t *body, size_t total)
{
    if (body == NULL) {
        return (size_t)-1;
    }
    size_t off = 0;
    while (off < total) {
        if (a4_proto_is_ctrl_start(body + off, total - off)) {
            return off;
        }
        const size_t cfg = a4_proto_config_cmd_length(body + off, total - off);
        if (cfg == 0) {
            return (size_t)-1;
        }
        off += cfg;
    }
    return (size_t)-1;
}

static inline bool a4_proto_is_framed_job(const uint8_t *body, size_t total)
{
    return a4_proto_framed_offset(body, total) != (size_t)-1 &&
           a4_proto_job_has_end_frame(body, total);
}

/**
 * 解析一帧长度。
 * 配置：10 02 15/16 57 01 D → 6
 * 控制帧：10 22 81 xx → 4
 * 图像帧：10 22 00/04 Wl Wh Hl Hh Ll Lh + L 字节数据 → 9+L
 * 非法或不完整返回 0。
 */
static inline size_t a4_proto_packet_length(const uint8_t *data, size_t remain)
{
    if (data == NULL || remain < 4) {
        return 0;
    }
    const size_t cfg = a4_proto_config_cmd_length(data, remain);
    if (cfg != 0) {
        return cfg;
    }
    if (data[0] != A4_PROTO_SYNC0 || data[1] != A4_PROTO_SYNC1) {
        return 0;
    }
    if (data[2] == A4_PROTO_CMD_CTRL) {
        return 4;
    }
    if (a4_proto_is_img_cmd(data[2])) {
        if (remain < 9) {
            return 0;
        }
        const uint16_t w = (uint16_t)data[3] | ((uint16_t)data[4] << 8);
        const uint16_t h = (uint16_t)data[5] | ((uint16_t)data[6] << 8);
        const uint16_t L = (uint16_t)data[7] | ((uint16_t)data[8] << 8);
        if (w == 0 || h == 0) {
            return 0;
        }
        /* 说明书要求 L == W*H；若云端偶发不一致，仍按 L 取包长以免卡死 */
        const size_t expect = (size_t)w * (size_t)h;
        if (L != 0 && (size_t)L != expect) {
            /* 允许继续按 L 切包，由调用方打日志 */
        }
        const size_t pkt = 9u + (size_t)L;
        return (remain >= pkt) ? pkt : 0;
    }
    return 0;
}

static inline bool a4_proto_status_a4_done(uint8_t b1)
{
    return (b1 & A4_STATUS_A4_DONE) != 0;
}

static inline bool a4_proto_status_no_paper(uint8_t b1)
{
    return (b1 & A4_STATUS_NO_PAPER) != 0;
}

static inline bool a4_proto_status_printing(uint8_t b1)
{
    return (b1 & A4_STATUS_PRINTING) != 0;
}

/**
 * A4 完成：必须 A4_DONE，且不再处于 printing（避免走纸未完就开下一单）。
 * 单页纸型可再要求缺纸（吐完）。
 */
static inline bool a4_proto_status_job_complete(uint8_t b1, bool require_no_paper)
{
    if (!a4_proto_status_a4_done(b1) || a4_proto_status_printing(b1)) {
        return false;
    }
    if (require_no_paper && !a4_proto_status_no_paper(b1)) {
        return false;
    }
    return true;
}

/** 可开下一单：非打印中，且（若检查有纸）未报缺纸。 */
static inline bool a4_proto_status_ready_for_next(uint8_t b1, bool require_paper)
{
    if (a4_proto_status_printing(b1)) {
        return false;
    }
    if (require_paper && a4_proto_status_no_paper(b1)) {
        return false;
    }
    return true;
}

#ifdef __cplusplus
}
#endif
