// joint_axis.cpp —— L3 轴状态机实现(见 joint_axis.h 头注释)
//
// 内部操作序列:
//   PEND_ENABLE  -> OP_ENABLE(使能) -> OP_HOME(回零命令) -> 轮询 oflag 至回零完成 -> READY
//   PEND_MOVE    -> OP_MOVE(梯形位置) -> 轮询 vel/cpos 交替直至 vel==0×2 且位置入容差 -> READY
//   PEND_DISABLE -> OP_DISABLE(失能) -> DISABLED
#include <string.h>
#include "joint_axis.h"
#include "zdt_proto.h"   // REG_*/ST_* 常量与 decode_reg

namespace jx {

namespace {

enum {
    POLL_THROTTLE_MS = 100,       // 状态轮询节流
    DEFAULT_SETTLE_TOL = 10,      // 1.0° 电机侧
    DEFAULT_HOME_TIMEOUT_MS = 15000,
    DEFAULT_MOVE_TIMEOUT_MS = 30000,
    OFLAG_HOMING = 0x04,          // bit2 正在回零
    OFLAG_HOME_FAIL = 0x08,       // bit3 回零失败
};

// 内部操作与子阶段
enum {
    OP_NONE = 0, OP_ENABLE, OP_HOME, OP_MOVE, OP_DISABLE,
};
enum {
    SUB_SEND = 0,      // 发送命令/等待响应
    SUB_POLL = 1,      // 节流轮询(回零: oflag)
    SUB_POLL_VEL = 2,  // 节流轮询(运动: vel)
    SUB_POLL_CPOS = 3, // 节流轮询(运动: cpos)
    SUB_HOME_SET = 4,  // 回零 E2 -> 补设单圈零点(0x93)后重试
};

uint8_t g_bus_owner = 0xFF;   // 总线仲裁: 0xFF=空闲, 否则=持有事务的轴 idx

void fail(Axis* a, uint16_t reason)
{
    a->state = ST_FAULT;
    a->fault = reason;
    a->op = OP_NONE;
    a->sub = SUB_SEND;
    a->pending = PEND_NONE;
    g_bus_owner = 0xFF;
}

// 按 op/sub 发起下一笔事务并占用总线; 失败时置 FAULT
int begin_tx(Axis* a)
{
    if (g_bus_owner != 0xFF) return 0;
    int r = zdt::RES_OK;
    switch (a->op) {
    case OP_ENABLE:
        r = zdt::set_enable(&a->drv, 1);
        break;
    case OP_HOME:
        if (a->sub == SUB_SEND) r = zdt::home(&a->drv, 0, 0);   // 单圈就近回零
        else if (a->sub == SUB_HOME_SET) r = zdt::home_set(&a->drv);
        else r = zdt::read_reg(&a->drv, zdt::REG_OFLAG);
        break;
    case OP_MOVE:
        if (a->sub == SUB_SEND) {
            /* 相对位移 = 目标绝对位置 - 当前绝对位置(下发时快照) */
            int32_t dist = a->target_motor - a->pos_motor;
            uint8_t mdir = dist < 0 ? 1 : 0;
            uint32_t ud = dist < 0 ? (uint32_t)(-dist) : (uint32_t)dist;
            r = zdt::move_trap(&a->drv, mdir, a->move_acc, a->move_dec,
                               (uint16_t)(a->move_vel * 10u), ud, 1, 0);
        } else if (a->sub == SUB_POLL_VEL) {
            r = zdt::read_reg(&a->drv, zdt::REG_VEL);
        } else {
            r = zdt::read_reg(&a->drv, zdt::REG_CPOS);
        }
        break;
    case OP_DISABLE:
        r = zdt::set_enable(&a->drv, 0);
        break;
    default:
        return 0;
    }
    if (r != zdt::RES_OK) { fail(a, FAULT_TX); return 0; }
    g_bus_owner = a->idx;
    return 1;
}

// 总线空闲时该操作是否要发起下一笔事务
int needs_tx(const Axis* a, uint32_t now)
{
    if (a->sub == SUB_SEND || a->sub == SUB_HOME_SET) return 1;  // 链式下一事务立即发起
    return (int32_t)(now - a->t_next) >= 0;             // 轮询节流到期
}

void start_op(Axis* a, uint32_t now)
{
    a->t_op_start = now;
    switch (a->pending) {
    case PEND_ENABLE:
        a->state = ST_HOMING;
        a->op = OP_ENABLE;
        break;
    case PEND_DISABLE:
        a->op = OP_DISABLE;
        break;
    case PEND_MOVE:
        a->state = ST_MOVING;
        a->op = OP_MOVE;
        a->vel_zero = 0;
        break;
    default:
        return;
    }
    a->sub = SUB_SEND;
    a->pending = PEND_NONE;
    begin_tx(a);
}

// 事务成功完成后推进操作状态机
void on_tx_done(Axis* a, uint32_t now)
{
    uint8_t st;
    uint8_t ok = 0;
    int32_t v;
    switch (a->op) {
    case OP_ENABLE:
        st = zdt::resp_status(&a->drv);
        /* OK=使能成功; E2=驱动器已使能(故障恢复路径, 未失能过) -> 同样进入回零。
           若真未使能(如电源异常), 回零命令同样会被 E2 拒 -> FAULT_DENIED */
        if (st == zdt::ST_OK || st == zdt::ST_COND) { a->op = OP_HOME; a->sub = SUB_SEND; }
        else fail(a, FAULT_BAD_RESP);
        break;
    case OP_HOME:
        if (a->sub == SUB_SEND) {
            st = zdt::resp_status(&a->drv);
            if (st == zdt::ST_OK || st == zdt::ST_HOME_DONE) {
                a->sub = SUB_POLL;
                a->t_next = now + POLL_THROTTLE_MS;
            } else if (st == zdt::ST_COND) {
                /* E2: 无单圈零点可回(台架实测: 未 home-set 过的轴回零被拒)。
                   补设零点(0x93, 存储)后重试一次; 仍 E2 则真故障 -> DENIED */
                if (!a->home_set_done) {
                    a->home_set_done = 1;
                    a->sub = SUB_HOME_SET;
                } else {
                    fail(a, FAULT_DENIED);
                }
            } else fail(a, FAULT_BAD_RESP);
        } else if (a->sub == SUB_HOME_SET) {
            st = zdt::resp_status(&a->drv);
            if (st == zdt::ST_OK || st == zdt::ST_HOME_DONE) a->sub = SUB_SEND;  // 零点已设, 重发回零
            else if (st == zdt::ST_COND) fail(a, FAULT_DENIED);
            else fail(a, FAULT_BAD_RESP);
        } else {
            v = zdt::decode_reg(zdt::REG_OFLAG, a->drv.rx_buf, a->drv.rx_len, &ok);
            if (!ok) { fail(a, FAULT_BAD_RESP); break; }
            if ((uint8_t)v & OFLAG_HOME_FAIL) { fail(a, FAULT_HOME_FAIL); break; }
            if (((uint8_t)v & OFLAG_HOMING) == 0) {
                a->state = ST_READY;
                a->op = OP_NONE;
                a->cpos_joint = 0;   // 单圈回零完成后 cpos 归零(台架实测)
                a->pos_motor = 0;
            } else {
                a->t_next = now + POLL_THROTTLE_MS;   // 回零仍在进行
            }
        }
        break;
    case OP_MOVE:
        if (a->sub == SUB_SEND) {
            st = zdt::resp_status(&a->drv);
            if (st == zdt::ST_OK) {
                a->sub = SUB_POLL_VEL;
                a->t_next = now + POLL_THROTTLE_MS;
            } else if (st == zdt::ST_COND) fail(a, FAULT_DENIED);
            else fail(a, FAULT_BAD_RESP);
        } else if (a->sub == SUB_POLL_VEL) {
            v = zdt::decode_reg(zdt::REG_VEL, a->drv.rx_buf, a->drv.rx_len, &ok);
            if (!ok) { fail(a, FAULT_BAD_RESP); break; }
            a->vel_rpm = (int16_t)(v / 10);
            if (a->vel_rpm == 0) ++a->vel_zero; else a->vel_zero = 0;
            a->sub = SUB_POLL_CPOS;
            a->t_next = now + POLL_THROTTLE_MS;
        } else {
            v = zdt::decode_reg(zdt::REG_CPOS, a->drv.rx_buf, a->drv.rx_len, &ok);
            if (!ok) { fail(a, FAULT_BAD_RESP); break; }
            a->pos_motor = v;
            a->cpos_joint = motor2joint(v, a->cfg.dir, a->cfg.ratio);
            if (a->vel_zero >= 2) {
                int32_t d = v - a->target_motor;
                if (d < 0) d = -d;
                if (d <= (int32_t)a->cfg.settle_tol) {
                    a->state = ST_READY;
                    a->op = OP_NONE;
                    break;
                }
            }
            a->sub = SUB_POLL_VEL;
            a->t_next = now + POLL_THROTTLE_MS;
        }
        break;
    case OP_DISABLE:
        a->state = ST_DISABLED;   // 响应任意(超时已在驱动层判为 FAULT)
        a->op = OP_NONE;
        break;
    }
}

}  // namespace

void init(Axis* a, uint8_t idx, HalCan* hal, uint32_t (*now_ms)(void), const Config* cfg)
{
    memset(a, 0, sizeof(Axis));
    a->cfg = *cfg;
    a->idx = idx;
    a->state = ST_DISABLED;
    if (a->cfg.settle_tol == 0) a->cfg.settle_tol = DEFAULT_SETTLE_TOL;
    if (a->cfg.home_timeout_ms == 0) a->cfg.home_timeout_ms = DEFAULT_HOME_TIMEOUT_MS;
    if (a->cfg.move_timeout_ms == 0) a->cfg.move_timeout_ms = DEFAULT_MOVE_TIMEOUT_MS;
    if (hal) a->last_err = hal->err_count(hal);
    zdt::init(&a->drv, hal, now_ms, cfg->addr);
}

int enable(Axis* a)
{
    if (a->state != ST_DISABLED) return ERR_STATE;
    a->pending = PEND_ENABLE;
    return OK;
}

int disable(Axis* a)
{
    if (a->state != ST_READY && a->state != ST_MOVING) return ERR_STATE;
    a->pending = PEND_DISABLE;
    return OK;
}

int move(Axis* a, int32_t target_joint, uint16_t vel_rpm, uint16_t acc, uint16_t dec)
{
    if (a->state != ST_READY) return ERR_STATE;
    // 软限位越界: 拒绝且不发帧
    if (target_joint < a->cfg.soft_min || target_joint > a->cfg.soft_max) return ERR_LIMIT;
    a->target_joint = target_joint;
    // 目标绝对位置 = 当前绝对位置 + 位移(move_trap rel=1 相对运动, 判定需绝对目标)
    a->target_motor = a->pos_motor + joint2motor(target_joint, a->cfg.dir, a->cfg.ratio);
    a->move_vel = vel_rpm;
    a->move_acc = acc;
    a->move_dec = dec;
    a->pending = PEND_MOVE;
    return OK;
}

void poll(Axis* a, uint32_t now)
{
    if (g_bus_owner == a->idx) {
        // 本轴事务在途
        uint32_t e = a->drv.hal->err_count(a->drv.hal);
        if (e != a->last_err) {
            a->last_err = e;
            g_bus_owner = 0xFF;
            fail(a, FAULT_BUS);
            return;
        }
        int r = zdt::poll(&a->drv);
        if (r == zdt::RES_BUSY) return;
        g_bus_owner = 0xFF;
        if (r != zdt::RES_OK) {
            fail(a, r == zdt::RES_TIMEOUT ? FAULT_TIMEOUT
                     : (r == zdt::RES_TX_FAIL ? FAULT_TX : FAULT_BAD_RESP));
            return;
        }
        on_tx_done(a, now);
        if (a->state == ST_FAULT) return;
        // 链式下一事务(如使能响应后立即发回零)
        if ((a->state == ST_HOMING || a->state == ST_MOVING) && needs_tx(a, now)) begin_tx(a);
        return;
    }
    if (g_bus_owner != 0xFF) return;   // 其他轴在用总线

    // 总线空闲
    if (a->state == ST_DISABLED || a->state == ST_READY) {
        if (a->pending == PEND_NONE) return;
        start_op(a, now);
        return;
    }
    if (a->state == ST_HOMING || a->state == ST_MOVING) {
        uint32_t tmo = (a->state == ST_HOMING) ? a->cfg.home_timeout_ms : a->cfg.move_timeout_ms;
        if ((int32_t)(now - a->t_op_start) >= (int32_t)tmo) {
            fail(a, a->state == ST_HOMING ? FAULT_HOME_TIMEOUT : FAULT_MOVE_TIMEOUT);
            return;
        }
        if (needs_tx(a, now)) begin_tx(a);
    }
}

void clear_fault(Axis* a)
{
    /* 注意: 不发失能帧。故障路径驱动器仍使能, 恢复时使能命令会被 E2 拒,
       由 OP_ENABLE 的 E2 容忍路径跳过使能直接回零(见 on_tx_done);
       fire-and-forget 失能帧的响应会残留污染下一个事务(台架实测), 故不用。
       调用方应确保总线空闲(bus_free), 避免 flush 误伤他轴在途响应 */
    zdt::abort(&a->drv);
    if (g_bus_owner == a->idx) g_bus_owner = 0xFF;
    a->drv.hal->flush(a->drv.hal);
    a->state = ST_DISABLED;
    a->op = OP_NONE;
    a->sub = SUB_SEND;
    a->pending = PEND_NONE;
    a->fault = 0;
    a->home_set_done = 0;
}

uint8_t bus_free(void)
{
    return g_bus_owner == 0xFF;
}

int32_t motor2joint(int32_t motor_deci, int8_t dir, uint16_t ratio)
{
    if (ratio == 0) return 0;
    int32_t y = motor_deci * dir;
    if (y >= 0) return (y + (int32_t)ratio / 2) / (int32_t)ratio;
    return (y - (int32_t)ratio / 2) / (int32_t)ratio;
}

int32_t joint2motor(int32_t joint_deci, int8_t dir, uint16_t ratio)
{
    return joint_deci * dir * (int32_t)ratio;
}

}  // namespace jx
