// zdt_driver.cpp —— L2 事务层实现(见 zdt_driver.h 头注释)
#include <string.h>
#include "zdt_proto.h"
#include "zdt_driver.h"

namespace zdt {

namespace {

// 0..k 连续齐的包数(bit0 必为 1 时至少 1)
uint8_t contig_packs(const Driver* d)
{
    uint8_t k = 0;
    while (k < MAX_RX_PACKS && (d->got_mask & (1u << k)) != 0) ++k;
    return k;
}

// 响应是否组齐: pack0 已到, 且 0..k 连续齐的末包以 0x6B 结尾
int is_complete(const Driver* d)
{
    if ((d->got_mask & 1u) == 0) return 0;   // pack0 未到
    uint8_t k = contig_packs(d);
    if (k == 0) return 0;
    const CanFrame* f = &d->packs[k - 1];
    return f->dlc > 0 && f->data[f->dlc - 1] == TAIL;
}

// 拼接 + 校验(功能码回显一致 + 末包尾 0x6B), 与 python 一致保留每包功能码回显
int finish(Driver* d, uint8_t npacks)
{
    uint8_t total = 0;
    for (uint8_t p = 0; p < npacks; ++p) {
        const CanFrame* f = &d->packs[p];
        if (f->dlc == 0 || f->data[0] != d->func) {
            ++d->bad_resp_cnt;
            d->rx_len = 0;
            d->busy = 0;
            return RES_BAD_RESP;
        }
        for (uint8_t i = 0; i < f->dlc; ++i) {
            if (total < MAX_RX_BYTES) d->rx_buf[total] = f->data[i];
            ++total;
        }
    }
    if (total == 0 || total > MAX_RX_BYTES || d->rx_buf[total - 1] != TAIL) {
        ++d->bad_resp_cnt;
        d->rx_len = 0;
        d->busy = 0;
        return RES_BAD_RESP;
    }
    d->rx_len = total;
    d->busy = 0;
    return RES_OK;
}

}  // namespace

void init(Driver* d, HalCan* hal, uint32_t (*now_ms)(void), uint16_t addr)
{
    memset(d, 0, sizeof(Driver));
    d->hal = hal;
    d->now_ms = now_ms;
    d->addr = addr;
}

int begin(Driver* d, uint8_t func, const uint8_t* params, uint8_t n)
{
    if (d == 0 || d->hal == 0 || d->now_ms == 0) return RES_TX_FAIL;
    if (d->busy) return RES_TX_BUSY;
    CanFrame frames[MAX_FRAMES];
    int nf = encode(func, params, n, d->addr, frames, MAX_FRAMES);
    if (nf <= 0) return RES_TX_FAIL;
    for (int i = 0; i < nf; ++i) {
        if (d->hal->send(d->hal, &frames[i]) != 0) {
            ++d->tx_fail_cnt;
            return RES_TX_FAIL;   // 中止剩余帧(部分请求不发)
        }
    }
    d->func = func;
    d->got_mask = 0;
    d->rx_len = 0;
    d->deadline = d->now_ms() + TX_TIMEOUT_MS;
    d->busy = 1;
    return RES_OK;
}

int poll(Driver* d)
{
    if (!d->busy) return RES_BUSY;
    CanFrame f;
    while (d->hal->recv(d->hal, &f) == 1) {
        if ((f.ext_id >> 8) != d->addr) continue;        // 非本地址忽略
        uint8_t p = (uint8_t)(f.ext_id & 0xFF);
        if (p >= MAX_RX_PACKS) continue;
        if ((d->got_mask & (1u << p)) != 0) continue;    // 重复包忽略
        d->packs[p] = f;
        d->got_mask |= (1u << p);
        if (p == 0 && d->got_mask == 1u && f.dlc < 8) return finish(d, 1);  // 单包短响应提前返回
        if (is_complete(d)) return finish(d, contig_packs(d));
        d->deadline = d->now_ms() + PACK_EXTEND_MS;      // 每收一包延后 50ms
    }
    if ((int32_t)(d->now_ms() - d->deadline) >= 0) {
        ++d->timeout_cnt;
        d->rx_len = 0;
        d->busy = 0;
        return RES_TIMEOUT;
    }
    return RES_BUSY;
}

int run(Driver* d, uint8_t func, const uint8_t* params, uint8_t n, uint32_t timeout_ms)
{
    int r = begin(d, func, params, n);
    if (r != RES_OK) return r;
    if (timeout_ms != 0) d->deadline = d->now_ms() + timeout_ms;
    for (;;) {
        r = poll(d);
        if (r != RES_BUSY) return r;
    }
}

void abort(Driver* d)
{
    d->busy = 0;
    d->got_mask = 0;
    d->rx_len = 0;
}

// ---- 命令 helper ----

int set_enable(Driver* d, uint8_t on)
{
    uint8_t p[3];
    p[0] = AUX_ENABLE;
    p[1] = on ? 1 : 0;
    p[2] = 0;
    return begin(d, FUNC_ENABLE, p, 3);
}

int stop(Driver* d, uint8_t sync)
{
    uint8_t p[2];
    p[0] = 0x98;
    p[1] = sync;
    return begin(d, FUNC_STOP, p, 2);
}

int set_speed(Driver* d, uint8_t dir, uint16_t vel_deci_rpm)
{
    // 与 zdt_probe.py cmd_jog 的 >BHHB 打包一致: [dir, 0, vel, 0]
    uint8_t p[6];
    p[0] = dir;
    p[1] = 0;
    p[2] = 0;
    p[3] = (uint8_t)(vel_deci_rpm >> 8);
    p[4] = (uint8_t)vel_deci_rpm;
    p[5] = 0;
    return begin(d, FUNC_SPEED, p, 6);
}

int set_torque(Driver* d, uint8_t neg, uint16_t ramp, uint16_t ma)
{
    uint8_t p[6];
    p[0] = neg;
    p[1] = (uint8_t)(ramp >> 8);
    p[2] = (uint8_t)ramp;
    p[3] = (uint8_t)(ma >> 8);
    p[4] = (uint8_t)ma;
    p[5] = 0;
    return begin(d, FUNC_TORQUE, p, 6);
}

int move_trap(Driver* d, uint8_t dir, uint16_t acc, uint16_t dec,
              uint16_t vel_deci_rpm, uint32_t pos_deci, uint8_t rel, uint8_t sync)
{
    // 与 zdt_probe.py cmd_move 的 >BHHHIBB 打包一致, 13 参数 -> 2 帧
    uint8_t p[13];
    p[0] = dir;
    p[1] = (uint8_t)(acc >> 8);
    p[2] = (uint8_t)acc;
    p[3] = (uint8_t)(dec >> 8);
    p[4] = (uint8_t)dec;
    p[5] = (uint8_t)(vel_deci_rpm >> 8);
    p[6] = (uint8_t)vel_deci_rpm;
    p[7] = (uint8_t)(pos_deci >> 24);
    p[8] = (uint8_t)(pos_deci >> 16);
    p[9] = (uint8_t)(pos_deci >> 8);
    p[10] = (uint8_t)pos_deci;
    p[11] = rel;
    p[12] = sync;
    return begin(d, FUNC_MOVE_TRAP, p, 13);
}

int move_bypass(Driver* d, uint8_t dir, uint16_t vel_deci_rpm,
                uint32_t pos_deci, uint8_t rel, uint8_t sync)
{
    // 与 zdt_probe.py cmd_bypass 的 >BHIBB 打包一致, 9 参数 -> 2 帧
    uint8_t p[9];
    p[0] = dir;
    p[1] = (uint8_t)(vel_deci_rpm >> 8);
    p[2] = (uint8_t)vel_deci_rpm;
    p[3] = (uint8_t)(pos_deci >> 24);
    p[4] = (uint8_t)(pos_deci >> 16);
    p[5] = (uint8_t)(pos_deci >> 8);
    p[6] = (uint8_t)pos_deci;
    p[7] = rel;
    p[8] = sync;
    return begin(d, FUNC_MOVE_BYPASS, p, 9);
}

int home(Driver* d, uint8_t mode, uint8_t sync)
{
    uint8_t p[2];
    p[0] = mode;
    p[1] = sync;
    return begin(d, FUNC_HOME, p, 2);
}

int read_reg(Driver* d, uint8_t reg)
{
    return begin(d, reg, 0, 0);   // 读命令无参数
}

int get_conf(Driver* d)
{
    uint8_t p[1] = {0x6C};
    return begin(d, FUNC_CONF, p, 1);
}

int get_state(Driver* d)
{
    uint8_t p[1] = {0x7A};
    return begin(d, FUNC_STATE, p, 1);
}

int clear_pos(Driver* d)
{
    uint8_t p[1] = {0x6D};
    return begin(d, FUNC_CLEAR_POS, p, 1);
}

int unclog(Driver* d)
{
    uint8_t p[1] = {0x52};
    return begin(d, FUNC_UNCLOG, p, 1);
}

int home_set(Driver* d)
{
    uint8_t p[2] = {0x88, 0x01};
    return begin(d, FUNC_HOME_SET, p, 2);
}

uint8_t resp_status(const Driver* d)
{
    if (d->rx_len < 2) return ST_NONE;
    return d->rx_buf[1];
}

}  // namespace zdt
