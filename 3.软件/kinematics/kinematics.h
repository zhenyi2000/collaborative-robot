/* kinematics.h —— 六轴机器人运动学 C 实现(主线固件 C++03 与 QPC 固件共用)
 *
 * 单位约定:
 *   角度: 度 (deg)  —— 与固件链路一致(软限位/0.1°位置/回零), 逆解输出 x10 取整即 0.1°
 *   长度: 米 (m)    —— 与 PC 参考 kinematics.py 一致
 *   浮点: 单精度 float —— GD32F303 单精度 FPU 硬加速
 *
 * 机械结构: 与 UR5 同构, 改进型 DH (Craig 约定), 详见 kinematics/README.md
 *   A_i = Rot_x(alpha) * Trans_x(a) * Rot_z(theta) * Trans_z(d)
 *   物理关节角 q 与 DH 变量 theta: theta = q + offset
 */
#ifndef KINEMATICS_H
#define KINEMATICS_H

#ifdef __cplusplus
extern "C" {
#endif

#define KIN_NUM_JOINTS 6

/* kin_fk: 正解
 *   q[6]  输入: 6 个物理关节角(度)
 *   T[4][4] 输出: 末端(TCP)齐次变换, 行主序, 最后一行恒为 [0,0,0,1]
 *                T[0..2][3] = 位置 x/y/z (米), T[0..2][0..2] = 姿态旋转阵
 */
void kin_fk(const float q[KIN_NUM_JOINTS], float T[4][4]);

/* kin_ik_pos: 逆解位置支(第 2 步: 假设 theta6 -> 腕心 -> 平面2R -> theta1/2/3)
 *   T[4][4] 输入: 目标位姿(已扣除工具变换的 T06)
 *   q6_deg 输入: 假设的物理关节角 J6(度; J6 零位偏移为 0, 物理角==DH变量)
 *   sx     输入: X 符号分支, +1 / -1 (腕心在臂平面左/右侧)
 *   sel    输入: 肘部分支, +1 = sin(theta3)>0 / -1 反之
 *   q123_deg[3] 输出: 物理关节角 J1/J2/J3(度; 不 wrap, 保持 atan2 自然值)
 *   返回: 1 = 有解; 0 = 无解(该 q6 假设下腕心不可达: X2<0 或 |c3|>1)
 */
int kin_ik_pos(const float T[4][4], float q6_deg, int sx, int sel,
               float q123_deg[3]);

#ifdef __cplusplus
}
#endif

#endif /* KINEMATICS_H */
