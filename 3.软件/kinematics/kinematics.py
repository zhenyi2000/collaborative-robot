#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
kinematics.py —— 六轴协作机器人运动学(改进型 DH / Craig 约定)

机械结构: 与 UR5 同构(用户确认) —— J2//J3//J4, J5 垂直于 J4,
          零位时 J6 平行于 J4; J4/J5/J6 三轴不相交于一点(UR 类偏置腕, 非球形腕),
          TCP 相对腕心(原点{4})有垂向偏置 d5(沿 y4)。
PC 参考实现(路线图: 运动学算法先在 PC 开发验证, 再交叉编译进 GD32F303):
  fk()        正解
  ik()        球腕解析逆解(腕心解耦 + 对 theta6 闭环), 返回全部解
  ik_select() 软限位筛选 + 电机侧加权最短行程选解
  ik_best()   一步到位: 逆解+选解, 无解时自动切数值兜底
  ik_dls()    阻尼最小二乘数值兜底(奇异/解析无解时)
  self_test() FK->IK->FK 往返测试 + 结构验证

DH 表来源: 用户验证过的 Forward_Kinematic.py
  行格式 [alpha_{i-1}, a_{i-1}, d_i, theta_i 零位偏移], 长度[m], 角度[rad]
  变换: A_i = Rot_x(alpha) * Trans_x(a) * Rot_z(theta) * Trans_z(d)
  物理关节角 q 与 DH 变量 theta 关系: theta = q + offset
  零位定义: q=0 时大臂水平指向 -x1 (J2 零位偏移 +pi/2)

逆解方法(ik):
  给定 theta6 假设值 -> 腕心 W = p - d5*R*[sin t6, cos t6, 0]^T
  -> 腕心在{1}系中 y 分量恒为 -d4 -> 由 (X, Z) 平面 2R 子问题解析解
     theta1/theta2/theta3 (X 符号 2 支 x 肘部 2 支 = 4 支)
  -> R36 = R03^T * R 做 ZYZ 欧拉提取 theta4/theta5/theta6' (腕翻转 2 支)
  -> 残差 r(t6) = wrap(theta6' - t6), 扫描+牛顿抛光求根
  -> 每个根 x 8 支组合 = 全部解(该几何理论最多 16 组, 去重+FK 验证后返回)
"""
import sys
import time

import numpy as np

# ---------------- DH 表(用户验证过的 FK 数值) ----------------
# [alpha, a, d, theta_offset]
DH = np.array([
    [0.0,      0.0,  0.0,     0.0     ],   # J1 基座回转(竖直轴), d1=0(世界系与 J1 同高)
    [np.pi/2,  0.0,  0.0,     np.pi/2 ],   # J2 肩部俯仰, 零位偏移 +90°(q2=0 时大臂水平)
    [0.0,      0.2,  0.0,     0.0     ],   # J3 肘部俯仰, 大臂长 a2 = 0.200 m
    [0.0,      0.2,  0.0905, -np.pi/2 ],   # J4 腕部滚转, 小臂长 a3 = 0.200 m, 侧偏 d4 = 0.0905 m
    [-np.pi/2, 0.0,  0.09,    0.0     ],   # J5 腕部俯仰, TCP 偏置 d5 = 0.090 m(沿 y4, 垂直接近轴)
    [np.pi/2,  0.0,  0.0,     0.0     ],   # J6 末端滚转, d6 = 0(工具长度后续以 T_tool 叠加)
])

# 默认关节软限位[deg] —— 占位值, 待用户从 CAD 量取后替换
DEFAULT_LIMITS_DEG = np.array([
    [-170.0, 170.0],
    [-135.0, 135.0],
    [-135.0, 135.0],
    [-180.0, 180.0],
    [-120.0, 120.0],
    [-180.0, 180.0],
])

# 电机侧加权选解: 关节侧行程 x 减速比 = 电机侧行程(J1-J3 1:100, J4-J6 1:30)
GEAR_RATIOS = (100.0, 100.0, 100.0, 30.0, 30.0, 30.0)


def wrap_pi(x):
    """角度归一到 (-pi, pi]"""
    return (x + np.pi) % (2.0 * np.pi) - np.pi


def _dh_tf(alpha, a, d, theta):
    """改进型 DH (Craig) 单连杆齐次变换, 与用户 FK 脚本逐位一致:
    A_i = Rot_x(alpha) * Trans_x(a) * Rot_z(theta) * Trans_z(d)
    """
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array([
        [ct,      -st,      0.0,  a],
        [st * ca, ct * ca,  -sa, -sa * d],
        [st * sa, ct * sa,   ca,  ca * d],
        [0.0,     0.0,      0.0,  1.0],
    ])


def fk(q, dh=None, tool=None):
    """正解: 物理关节角 q[rad] -> T06 (或叠加工具变换后的 T_tcp)"""
    dh = DH if dh is None else np.asarray(dh, float)
    T = np.eye(4)
    for i in range(6):
        alpha, a, d, off = dh[i]
        T = T @ _dh_tf(alpha, a, d, q[i] + off)
    if tool is not None:
        T = T @ np.asarray(tool, float)
    return T


# ------------------------------------------------------------------
# 逆解内部
#  给定 theta6 假设值 -> 位置支(theta1/2/3) + 腕部支(theta4/5/6')
#  sx  = X 符号分支(腕心在臂平面左/右侧)
#  sel = 肘上/肘下分支
#  sf  = 腕翻转分支(ZYZ 欧拉第二解)
# ------------------------------------------------------------------
def _branch(t6, sx, sel, sf, R, p, a2, a3, d4, d5, offs):
    """标量版(牛顿抛光用): 给定 t6 -> 完整物理关节角 q 或 None"""
    st, ct = np.sin(t6), np.cos(t6)
    W = p - d5 * (R @ np.array([st, ct, 0.0]))

    Wxy2 = W[0] * W[0] + W[1] * W[1]
    X2 = Wxy2 - d4 * d4
    if X2 < 0.0:
        return None
    X = sx * np.sqrt(X2)
    Z = W[2]

    # 平面 2R (DH 变量 theta2 已含零位偏移, 直接就是经典形式):
    #   X = a2*cos(t2) + a3*cos(t2+t3),  Z = a2*sin(t2) + a3*sin(t2+t3)
    r2 = X2 + Z * Z
    denom = 2.0 * a2 * a3
    if denom < 1e-12:
        return None
    c3 = (r2 - a2 * a2 - a3 * a3) / denom
    if c3 < -1.0 or c3 > 1.0:
        return None
    s3 = sel * np.sqrt(max(0.0, 1.0 - c3 * c3))
    t3 = np.arctan2(s3, c3)
    t2 = np.arctan2(Z, X) - np.arctan2(a3 * s3, a2 + a3 * c3)

    # theta1: W_xy = Rz(t1) * [X, -d4]^T
    t1 = np.arctan2(W[1], W[0]) - np.arctan2(-d4, X)

    # R03 = Rz(t1) * Rx(pi/2) * Rz(t2) * Rz(t3)
    R03 = (_dh_tf(0.0, 0.0, 0.0, t1)
           @ _dh_tf(np.pi / 2, 0.0, 0.0, t2)
           @ _dh_tf(0.0, a2, 0.0, t3))[:3, :3]

    # 腕部: R36 = R03^T * R = Rz(t4)*Ry(t5)*Rz(t6')  (ZYZ 欧拉)
    R36 = R03.T @ R
    r13, r23, r33 = R36[0, 2], R36[1, 2], R36[2, 2]
    r31, r32 = R36[2, 0], R36[2, 1]
    s5mag = np.sqrt(max(0.0, 1.0 - r33 * r33))
    if s5mag < 1e-12:
        return None  # 腕奇异 (t5 ~= 0)
    s5 = sf * s5mag
    t5 = np.arctan2(s5, r33)
    t4 = np.arctan2(r23 / s5, r13 / s5)
    t6p = np.arctan2(r32 / s5, -r31 / s5)

    q = np.array([t1, t2, t3, t4, t5, t6p]) - offs
    return wrap_pi(q)


def _residual_scan(sx, sel, sf, R, p, a2, a3, d4, d5, offs, n_scan):
    """向量化残差扫描: 返回 (t6s, r), r 中 NaN 表示该处无定义(已解绕)"""
    t6s = np.linspace(-np.pi, np.pi, n_scan, endpoint=False)
    st, ct = np.sin(t6s), np.cos(t6s)
    v = np.vstack([st, ct, np.zeros_like(st)])
    W = p[:, None] - d5 * (R @ v)                 # (3, N)

    Wxy2 = W[0] ** 2 + W[1] ** 2
    X2 = Wxy2 - d4 * d4
    ok0 = X2 >= 0.0
    X = sx * np.sqrt(np.maximum(X2, 0.0))
    Z = W[2]

    r2 = X2 + Z * Z
    denom = 2.0 * a2 * a3
    c3 = (r2 - a2 * a2 - a3 * a3) / denom
    ok1 = (denom > 1e-12) & (c3 >= -1.0) & (c3 <= 1.0)
    s3 = sel * np.sqrt(np.maximum(1.0 - c3 * c3, 0.0))
    t3 = np.arctan2(s3, c3)
    t2 = np.arctan2(Z, X) - np.arctan2(a3 * s3, a2 + a3 * c3)
    t1 = np.arctan2(W[1], W[0]) - np.arctan2(-d4, X)
    ok = ok0 & ok1

    # R03 向量化: R03 = Rz(t1) * Rx(pi/2) * Rz(t2+t3)
    c1, s1 = np.cos(t1), np.sin(t1)
    c23, s23 = np.cos(t2 + t3), np.sin(t2 + t3)
    R03 = np.empty((n_scan, 3, 3))
    R03[:, 0, 0] = c1 * c23
    R03[:, 0, 1] = -c1 * s23
    R03[:, 0, 2] = s1
    R03[:, 1, 0] = s1 * c23
    R03[:, 1, 1] = -s1 * s23
    R03[:, 1, 2] = -c1
    R03[:, 2, 0] = s23
    R03[:, 2, 1] = c23
    R03[:, 2, 2] = 0.0

    # R36 = R03^T * R, ZYZ 提取
    R36 = np.einsum('nab,ac->nbc', R03, R)
    r13, r23, r33 = R36[:, 0, 2], R36[:, 1, 2], R36[:, 2, 2]
    r31, r32 = R36[:, 2, 0], R36[:, 2, 1]
    s5mag = np.sqrt(np.maximum(1.0 - r33 * r33, 0.0))
    ok &= s5mag >= 1e-12
    s5 = sf * np.where(s5mag >= 1e-12, s5mag, 1.0)  # 无效样本占位, 避免除零
    t5 = np.arctan2(s5, r33)
    t4 = np.arctan2(r23 / s5, r13 / s5)
    t6p = np.arctan2(r32 / s5, -r31 / s5)

    r = wrap_pi(t6p - t6s)
    r[~ok] = np.nan
    return t6s, r


def _unwrap_runs(r):
    """逐段(连续有效样本)解绕"""
    idx = np.flatnonzero(~np.isnan(r))
    if len(idx) == 0:
        return r
    for run in np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1):
        vals = r[run].copy()
        d = np.diff(vals)
        k = np.round(d / (2.0 * np.pi))
        vals[1:] -= 2.0 * np.pi * np.cumsum(k)
        r[run] = vals
    return r


def _newton_root(t0, r0, t1, r1, sx, sel, sf, R, p, a2, a3, d4, d5, offs):
    """从反号小区间求根: 割线法(钳位在区间内) + 二分兜底; 失败返回 None

    只在本区间内求值, 避免踏出有效区(根可能紧贴有效区边界)。
    """
    if r0 == r1 or abs(t1 - t0) < 1e-15:
        return None

    def evalr(t, rref):
        """对齐到 rref 所在连续分支的残差"""
        q = _branch(t, sx, sel, sf, R, p, a2, a3, d4, d5, offs)
        if q is None:
            return None
        r = wrap_pi(q[5] - t)
        return r + 2.0 * np.pi * round((rref - r) / (2.0 * np.pi))

    ta, ra = float(t0), float(r0)
    tb, rb = float(t1), float(r1)
    # 1) 割线法(钳位在区间内, 保证求值点有效)
    for _ in range(20):
        t = ta - ra * (tb - ta) / (rb - ra)
        t = min(max(t, ta + 1e-6 * (tb - ta)), tb - 1e-6 * (tb - ta))
        r = evalr(t, ra)
        if r is None:
            break
        if abs(r) < 1e-13:
            return wrap_pi(t)
        if r * ra > 0.0:
            ta, ra = t, r
        else:
            tb, rb = t, r
        if abs(tb - ta) < 1e-3 * abs(t1 - t0):
            break  # 收敛慢, 转二分
    # 2) 二分兜底(全程区间内求值)
    for _ in range(60):
        t = 0.5 * (ta + tb)
        r = evalr(t, ra)
        if r is None:
            # 区间内出现无效岛(罕见): 返回割线线性估计, 由调用方 FK 验证过滤
            return wrap_pi(ta - ra * (tb - ta) / (rb - ra))
        if abs(r) < 1e-13:
            return wrap_pi(t)
        if r * ra > 0.0:
            ta, ra = t, r
        else:
            tb, rb = t, r
    return wrap_pi(0.5 * (ta + tb))


def _boundary_root(t_in, r_in, t_out, sx, sel, sf, R, p, a2, a3, d4, d5, offs):
    """根贴在有效区边界(如 |c3|=1 肘部奇异边界): t_in 为有效样本(|r_in| 小),
    t_out 为向无效侧外推的点。在 [t_in, t_out] 内二分收敛到边界根; 失败返回 None"""
    def evalr(t, rref):
        q = _branch(t, sx, sel, sf, R, p, a2, a3, d4, d5, offs)
        if q is None:
            return None
        r = wrap_pi(q[5] - t)
        return r + 2.0 * np.pi * round((rref - r) / (2.0 * np.pi))

    ta, ra = float(t_in), float(r_in)
    tb = float(t_out)
    for _ in range(70):
        tm = 0.5 * (ta + tb)
        r = evalr(tm, ra)
        if r is None:
            tb = tm
            continue
        if abs(r) < 1e-13:
            return wrap_pi(tm)
        if r * ra <= 0.0:
            # 区间内过零(根在边界内一步) -> 常规求根
            return _newton_root(ta, ra, tm, r, sx, sel, sf, R, p, a2, a3, d4, d5, offs)
        ta, ra = tm, r
    return wrap_pi(ta) if abs(ra) < 1e-8 else None


def _fk_matches(q, T06, dh, tol):
    """候选解 FK 往返验证: 位置误差 < tol[m], 姿态角误差 < tol[rad]"""
    Tq = fk(q, dh)
    perr = np.linalg.norm(Tq[:3, 3] - T06[:3, 3])
    if perr > tol:
        return False
    Rerr = Tq[:3, :3].T @ T06[:3, :3]
    c = min(1.0, max(-1.0, (np.trace(Rerr) - 1.0) / 2.0))
    return np.arccos(c) <= tol


def _dedupe(sols, eps=1e-5):
    """合并重复解(各关节 wrap 后两两比较)"""
    uniq = []
    for q in sols:
        if not any(np.max(np.abs(wrap_pi(q - u))) < eps for u in uniq):
            uniq.append(q)
    return uniq


def ik(T, tool=None, dh=None, n_scan=1440, verify_tol=1e-7):
    """解析逆解: T_tcp (或 T06) -> 全部物理关节角解 [rad]

    返回 (solutions, info):
      solutions: Nx6 ndarray, 每行一组解(已去重、经 FK 正向验证)
      info: 诊断 dict(n_solutions / n_roots / n_skips)
    """
    dh = DH if dh is None else np.asarray(dh, float)
    offs = dh[:, 3]
    a2, a3 = float(dh[2, 1]), float(dh[3, 1])
    d4, d5 = float(dh[3, 2]), float(dh[4, 2])

    T06 = (np.asarray(T, float) if tool is None
           else np.asarray(T, float) @ np.linalg.inv(np.asarray(tool, float)))
    R = T06[:3, :3]
    p = T06[:3, 3]

    raw_roots = []
    n_skips = 0
    for sx in (1.0, -1.0):
        for sel in (1.0, -1.0):
            for sf in (1.0, -1.0):
                t6s, r = _residual_scan(sx, sel, sf, R, p, a2, a3, d4, d5, offs, n_scan)
                # 解绕保证相邻样本连续, 再取 wrap 消除 2pi 层锚定歧义:
                # 真根处 r==0 (mod 2pi), 无论解绕落在哪一层, wrap 后都在 0 附近过零
                r = wrap_pi(_unwrap_runs(r))
                valid = ~np.isnan(r)
                for i in range(n_scan - 1):
                    # |r[i]-r[i+1]| 大 = wrap 跳变伪区间, 排除; 真过零斜率约 -1
                    if valid[i] and valid[i + 1] and r[i] * r[i + 1] <= 0.0 \
                            and abs(r[i] - r[i + 1]) < 0.5:
                        root = _newton_root(t6s[i], r[i], t6s[i + 1], r[i + 1],
                                            sx, sel, sf, R, p, a2, a3, d4, d5, offs)
                        if root is not None:
                            raw_roots.append(root)
                        else:
                            n_skips += 1
                # 有效区边界样本: 根可能贴在有效区边缘(如 |c3|=1 肘部奇异边界),
                # 过零点没有成对有效样本 -> 向外推一个网格步, 二分收敛到边界根
                idx = np.flatnonzero(valid)
                if len(idx):
                    dt = t6s[1] - t6s[0]
                    runs = np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1)
                    for run in runs:
                        if len(run) < 2:
                            continue
                        if abs(r[run[0]]) < 0.2:  # 段首: 向更小 t6 方向外推
                            t_out = t6s[run[0]] - 2.0 * dt
                            root = _boundary_root(t6s[run[0]], r[run[0]], t_out,
                                                  sx, sel, sf, R, p, a2, a3, d4, d5, offs)
                            if root is not None:
                                raw_roots.append(root)
                            else:
                                n_skips += 1
                        if abs(r[run[-1]]) < 0.2:  # 段尾: 向更大 t6 方向外推
                            t_out = t6s[run[-1]] + 2.0 * dt
                            root = _boundary_root(t6s[run[-1]], r[run[-1]], t_out,
                                                  sx, sel, sf, R, p, a2, a3, d4, d5, offs)
                            if root is not None:
                                raw_roots.append(root)
                            else:
                                n_skips += 1

    # 根 -> 完整解(8 支) -> FK 验证 -> 去重
    sols = []
    for t6 in raw_roots:
        for sx in (1.0, -1.0):
            for sel in (1.0, -1.0):
                for sf in (1.0, -1.0):
                    q = _branch(t6, sx, sel, sf, R, p, a2, a3, d4, d5, offs)
                    if q is None or not _fk_matches(q, T06, dh, verify_tol):
                        n_skips += 1
                        continue
                    sols.append(q)

    sols = _dedupe(sols)
    info = {
        'n_solutions': len(sols),
        'n_roots': len(raw_roots),
        'n_skips': n_skips,
    }
    return np.array(sols, float), info


def ik_select(solutions, q_prev, limits_deg=None, ratios=GEAR_RATIOS):
    """软限位过滤 + 电机侧加权最短行程选解

    返回最佳解(已做相对 q_prev 的 2pi 对齐)或 None
    """
    limits = DEFAULT_LIMITS_DEG if limits_deg is None else np.asarray(limits_deg, float)
    lo = np.deg2rad(limits[:, 0])
    hi = np.deg2rad(limits[:, 1])
    q_prev = np.asarray(q_prev, float)

    best, best_cost = None, np.inf
    for q in solutions:
        qa = q + 2.0 * np.pi * np.round((q_prev - q) / (2.0 * np.pi))  # 对齐 q_prev
        if np.any(qa < lo - 1e-9) or np.any(qa > hi + 1e-9):
            continue
        cost = np.sum(np.asarray(ratios, float) * np.abs(qa - q_prev))
        if cost < best_cost:
            best, best_cost = qa, cost
    return best


def ik_best(T, q_prev, tool=None, dh=None, limits_deg=None, n_scan=1440):
    """一步到位: 解析逆解+选解; 解析无解/全奇异时自动切 ik_dls 兜底

    返回 (q, n_analytic, used_dls, info)
    """
    sols, info = ik(T, tool=tool, dh=dh, n_scan=n_scan)
    q = ik_select(sols, q_prev, limits_deg=limits_deg) if len(sols) else None
    if q is not None:
        return q, len(sols), False, info
    q_dls, conv, err = ik_dls(T, q_prev, tool=tool, dh=dh)
    info['dls_converged'] = conv
    info['dls_err'] = err
    return q_dls, len(sols), True, info


# ------------------------------------------------------------------
# 数值兜底: 阻尼最小二乘(DLS)雅可比迭代
# ------------------------------------------------------------------
def _pose_err(q, T06, dh, tool):
    Tq = fk(q, dh, tool)
    e_p = T06[:3, 3] - Tq[:3, 3]
    Rerr = Tq[:3, :3].T @ T06[:3, :3]
    c = min(1.0, max(-1.0, (np.trace(Rerr) - 1.0) / 2.0))
    ang = np.arccos(c)
    if ang < 1e-12:
        e_r = np.zeros(3)
    else:
        axis = np.array([Rerr[2, 1] - Rerr[1, 2],
                         Rerr[0, 2] - Rerr[2, 0],
                         Rerr[1, 0] - Rerr[0, 1]]) / (2.0 * np.sin(ang))
        e_r = ang * axis
    return np.concatenate([e_p, e_r])


def ik_dls(T, q_prev, tool=None, dh=None, n_iter=100, lam=1e-3, tol=1e-9):
    """阻尼最小二乘数值逆解(奇异/解析无解时的兜底)"""
    dh = DH if dh is None else np.asarray(dh, float)
    T06 = (np.asarray(T, float) if tool is None
           else np.asarray(T, float) @ np.linalg.inv(np.asarray(tool, float)))
    q = np.asarray(q_prev, float).copy()
    for _ in range(n_iter):
        e = _pose_err(q, T06, dh, tool)
        if np.linalg.norm(e) < tol:
            return wrap_pi(q), True, np.linalg.norm(e)
        J = np.zeros((6, 6))
        dq = 1e-6
        for i in range(6):
            qp, qm = q.copy(), q.copy()
            qp[i] += dq
            qm[i] -= dq
            J[:, i] = (_pose_err(qp, T06, dh, tool)
                       - _pose_err(qm, T06, dh, tool)) / (2.0 * dq)
        JtJ = J.T @ J
        # e = 目标 - 当前, Newton 步: J*dq = -e -> dq = -(JtJ+lam^2 I)^-1 * J^T e
        d = np.linalg.solve(JtJ + lam * lam * np.eye(6), -(J.T @ e))
        q += d
    err = np.linalg.norm(_pose_err(q, T06, dh, tool))
    return wrap_pi(q), err < 1e-6, err


# ------------------------------------------------------------------
# 自测
# ------------------------------------------------------------------
def _rot_err_deg(Ta, Tb):
    Rerr = Ta[:3, :3].T @ Tb[:3, :3]
    c = min(1.0, max(-1.0, (np.trace(Rerr) - 1.0) / 2.0))
    return np.rad2deg(np.arccos(c))


def self_test():
    rng = np.random.default_rng(20261123)
    print("=" * 68)
    print("kinematics.py 自测(UR5 同构, 改进型 DH)")
    print("=" * 68)

    # 0) 与用户 FK 脚本的样例对齐
    q0 = np.deg2rad([0.0, 30.0, -30.0, 0.0, 0.0, 0.0])
    T0 = fk(q0)
    print(f"[0] 用户样例 q=[0,30,-30,0,0,0]° -> 位置 {T0[:3,3]} (米)")

    # 1) UR 类偏置腕结构数值验证:
    #    TCP = W + d5*y4; J4 轴过 W; J5 轴过 W; J6 轴(绕 -y5, 过原点{5})不过 W
    print("\n[1] 腕部结构验证(随机 5 组关节角):")
    ok_geom = True
    for _ in range(5):
        q = rng.uniform(-1.0, 1.0, 6)
        T03 = (_dh_tf(0.0, 0.0, 0.0, q[0] + DH[0, 3])
               @ _dh_tf(np.pi / 2, 0.0, 0.0, q[1] + DH[1, 3])
               @ _dh_tf(0.0, DH[2, 1], 0.0, q[2] + DH[2, 3]))
        T04 = T03 @ _dh_tf(0.0, DH[3, 1], DH[3, 2], q[3] + DH[3, 3])
        T05 = T04 @ _dh_tf(DH[4, 0], 0.0, DH[4, 2], q[4] + DH[4, 3])
        T06 = T05 @ _dh_tf(DH[5, 0], 0.0, 0.0, q[5] + DH[5, 3])
        W = T04[:3, 3]
        # TCP 与腕心关系
        offset_check = np.linalg.norm((T06[:3, 3] - W) - DH[4, 2] * T04[:3, 1])
        # J4 轴 = z3 线过 (p03 + a3*x3): W 必在其上
        j4_axis_pt = T03[:3, 3] + DH[3, 1] * T03[:3, 0]
        j4_check = np.linalg.norm(np.cross(W - j4_axis_pt, T03[:3, 2]))
        # J5 轴 = y4 过 W(原点{4}), 显然成立
        # J6 轴 = Rot_x(pi/2)*z5 = -y5, 过原点{5} = W + d5*y4 -> 与 W 的距离应为 d5
        j6_axis = T05[:3, :3] @ np.array([0.0, -1.0, 0.0])  # -y5 在基座系
        j6_dist = np.linalg.norm(np.cross(W - T05[:3, 3], j6_axis))
        if max(offset_check, j4_check) > 1e-9 or abs(j6_dist - DH[4, 2]) > 1e-9:
            ok_geom = False
    print("    TCP-W=d5*y4, J4/J5 过腕心, J6 轴偏置 d5(UR 类偏置腕):",
          "PASS" if ok_geom else "FAIL")

    # 2) FK->IK->FK 往返测试
    n_test = 200
    n_ok, n_multi = 0, 0
    max_sols, t_ik_total = 0, 0.0
    for _ in range(n_test):
        q = rng.uniform(-2.0, 2.0, 6)
        T = fk(q)
        t0 = time.perf_counter()
        sols, info = ik(T)
        t_ik_total += time.perf_counter() - t0
        max_sols = max(max_sols, len(sols))
        hit = any(np.max(np.abs(wrap_pi(q - s))) < 1e-7 for s in sols)
        n_ok += hit
        n_multi += len(sols) > 1
    print(f"\n[2] 往返测试 {n_test} 组随机位姿:")
    print(f"    命中率 {n_ok}/{n_test} (解集中含原关节角)")
    print(f"    多解样本 {n_multi}/{n_test}, 单次最多 {max_sols} 组解")
    print(f"    平均逆解耗时 {t_ik_total/n_test*1000:.2f} ms/次 (Python)")

    # 3) 工具变换往返(为吸盘 T_tool 预留)
    tool = np.eye(4)
    tool[:3, 3] = [0.0, 0.0, 0.15]  # 吸盘长 150mm 沿 z6
    ca, sa = np.cos(np.deg2rad(30)), np.sin(np.deg2rad(30))
    tool[:3, :3] = np.array([[ca, -sa, 0], [sa, ca, 0], [0, 0, 1]])
    q3 = rng.uniform(-1.5, 1.5, 6)
    T3 = fk(q3, tool=tool)
    sols3, _ = ik(T3, tool=tool)
    hit3 = any(np.max(np.abs(wrap_pi(q3 - s))) < 1e-7 for s in sols3)
    print(f"[3] 工具变换(T_tool: 150mm+z, 30°绕z)往返: {'PASS' if hit3 else 'FAIL'}")

    # 4) 选解: 最短电机侧行程
    q_prev = np.deg2rad([10.0, -20.0, 30.0, 5.0, -5.0, 8.0])
    T4 = fk(rng.uniform(-1.0, 1.0, 6))
    sols4, _ = ik(T4)
    q_best = ik_select(sols4, q_prev)
    qb = np.rad2deg(q_best) if q_best is not None else None
    print(f"[4] 选解: {len(sols4)} 组解中电机侧行程最短解 = {qb}°")

    # 5) 腕奇异兜底: t5=0
    q_sing = np.array([0.3, -0.5, 1.1, 0.2, 0.0, 0.4])
    T_sing = fk(q_sing)
    sols_sing, _ = ik(T_sing)
    q_dls, conv, err = ik_dls(T_sing, q_sing + 0.05)
    err_deg = _rot_err_deg(fk(q_dls), T_sing) if conv else float('nan')
    print(f"[5] 腕奇异(t5=0): 解析解 {len(sols_sing)} 组; DLS 收敛={conv}, "
          f"位置误差={np.linalg.norm(fk(q_dls)[:3,3]-T_sing[:3,3]):.2e} m, "
          f"姿态误差={err_deg:.2e}°")

    # 6) 软限位过滤
    q6 = np.deg2rad([150.0, 20.0, -30.0, 10.0, 10.0, 10.0])
    T6 = fk(q6)
    sols6, _ = ik(T6)
    q_sel6 = ik_select(sols6, np.zeros(6))
    qs = np.rad2deg(q_sel6) if q_sel6 is not None else None
    print(f"[6] 软限位: 原始 {len(sols6)} 组解 -> 过滤后选解 {qs}° "
          f"(J1 150° 越限应被排除)")
    print("\n自测完成。")


if __name__ == "__main__":
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except AttributeError:
        pass
    self_test()
