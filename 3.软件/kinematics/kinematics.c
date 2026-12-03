/* kinematics.c —— 正解(第 1 步: 仅 kin_fk)
 *
 * 与 PC 参考 kinematics.py 逐值一致:
 *   行格式 [alpha_{i-1}, a_{i-1}, d_i, theta_i 零位偏移], 角度度制/长度米制
 *   变换 A_i = Rot_x(alpha)*Trans_x(a)*Rot_z(theta)*Trans_z(d)
 *   theta = q + offset (物理关节角加零位偏移)
 */
#include "kinematics.h"
#include <math.h>

/* 度 <-> 弧度 (float) */
#define KIN_DEG2RAD (0.01745329252f)
#define KIN_RAD2DEG (57.29577951f)

/* 改进型 DH 表, 与 kinematics.py 的 DH 一致(角度换度制) */
static const float DH[KIN_NUM_JOINTS][4] = {
    /*  alpha(deg)  a(m)    d(m)     theta零位偏移(deg) */
    {   0.0f,      0.0f,   0.0f,     0.0f },  /* J1 基座回转 */
    {  90.0f,      0.0f,   0.0f,    90.0f },  /* J2 肩部俯仰, 零位偏移 +90° */
    {   0.0f,      0.2f,   0.0f,     0.0f },  /* J3 肘部俯仰, 大臂长 a2=0.2 */
    {   0.0f,      0.2f,   0.0905f, -90.0f },  /* J4 腕部滚转, 小臂长 a3=0.2, 侧偏 d4 */
    { -90.0f,      0.0f,   0.09f,    0.0f },  /* J5 腕部俯仰, TCP 偏置 d5 */
    {  90.0f,      0.0f,   0.0f,     0.0f },  /* J6 末端滚转, d6=0 */
};

/* 单连杆齐次变换, 与 Python _dh_tf 逐元素一致 */
static void kin_dh_tf(float alpha_deg, float a, float d, float theta_deg,
                      float T[4][4])
{
    float ar = alpha_deg * KIN_DEG2RAD;
    float tr = theta_deg * KIN_DEG2RAD;
    float ct = cosf(tr), st = sinf(tr);
    float ca = cosf(ar), sa = sinf(ar);

    T[0][0] = ct;      T[0][1] = -st;        T[0][2] = 0.0f;  T[0][3] = a;
    T[1][0] = st * ca; T[1][1] = ct * ca;    T[1][2] = -sa;   T[1][3] = -sa * d;
    T[2][0] = st * sa; T[2][1] = ct * sa;    T[2][2] = ca;    T[2][3] = ca * d;
    T[3][0] = 0.0f;    T[3][1] = 0.0f;       T[3][2] = 0.0f;  T[3][3] = 1.0f;
}

void kin_fk(const float q[KIN_NUM_JOINTS], float T[4][4])
{
    float acc[4][4];   /* 累乘结果 */
    int i, r, c, k;

    /* acc = 单位阵 */
    for (r = 0; r < 4; ++r) {
        for (c = 0; c < 4; ++c) {
            acc[r][c] = (r == c) ? 1.0f : 0.0f;
        }
    }

    /* T = A1 * A2 * ... * A6 */
    for (i = 0; i < KIN_NUM_JOINTS; ++i) {
        float A[4][4];
        float M[4][4];

        kin_dh_tf(DH[i][0], DH[i][1], DH[i][2],
                  q[i] + DH[i][3], A);   /* theta = q + 零位偏移 */

        /* M = acc * A (4x4 矩阵乘, 行主序) */
        for (r = 0; r < 4; ++r) {
            for (c = 0; c < 4; ++c) {
                float s = 0.0f;
                for (k = 0; k < 4; ++k) {
                    s += acc[r][k] * A[k][c];
                }
                M[r][c] = s;
            }
        }
        for (r = 0; r < 4; ++r) {
            for (c = 0; c < 4; ++c) {
                acc[r][c] = M[r][c];
            }
        }
    }

    for (r = 0; r < 4; ++r) {
        for (c = 0; c < 4; ++c) {
            T[r][c] = acc[r][c];
        }
    }
}

/* ------------------------------------------------------------------ */
/* 逆解位置支(第 2 步): 假设 theta6 -> 腕心 -> 平面2R -> theta1/2/3      */
/* 数学依据(与 kinematics.py 的 _branch 前半段一致, 已数值验证):        */
/*   y4 在{6}系中的坐标 = (sin q6, cos q6, 0)                          */
/*   -> 腕心 W = p - d5*R*[sin q6, cos q6, 0]^T                        */
/*   -> 腕心在{1}系中 y 分量恒为 -d4(肘部侧偏)                          */
/*   -> X^2 = Wxy^2 - d4^2, X = sx*sqrt(X2), Z = Wz                    */
/*   -> (X,Z) 是经典平面2R:                                            */
/*        X = a2*cos t2 + a3*cos(t2+t3), Z = a2*sin t2 + a3*sin(t2+t3) */
/*   -> t1 = atan2(Wy,Wx) - atan2(-d4,X)                               */
/* ------------------------------------------------------------------ */
int kin_ik_pos(const float T[4][4], float q6_deg, int sx, int sel,
               float q123_deg[3])
{
    float a2 = DH[2][1], a3 = DH[3][1];   /* 单一数据源: 直接取 DH 表 */
    float d4 = DH[3][2], d5 = DH[4][2];
    float t6 = q6_deg * KIN_DEG2RAD;      /* J6 零位偏移 = 0, 物理角 == DH变量 */
    float st6 = sinf(t6), ct6 = cosf(t6);
    float W[3], X2, X, Z, r2, c3, s3;
    float t1, t2, t3;                     /* DH 变量(度) */

    /* W = p - d5*(sin q6 * x6 + cos q6 * y6); x6/y6 = T 的第 0/1 列 */
    W[0] = T[0][3] - d5 * (T[0][0] * st6 + T[0][1] * ct6);
    W[1] = T[1][3] - d5 * (T[1][0] * st6 + T[1][1] * ct6);
    W[2] = T[2][3] - d5 * (T[2][0] * st6 + T[2][1] * ct6);

    X2 = W[0] * W[0] + W[1] * W[1] - d4 * d4;
    if (X2 < 0.0f) {
        return 0;                         /* 腕心水平距离小于侧偏 d4: 不可达 */
    }
    X = (float)sx * sqrtf(X2);
    Z = W[2];

    r2 = X2 + Z * Z;
    c3 = (r2 - a2 * a2 - a3 * a3) / (2.0f * a2 * a3);
    if (c3 < -1.0f || c3 > 1.0f) {
        return 0;                         /* 2R 距离超程: 不可达 */
    }
    s3 = (float)sel * sqrtf(1.0f - c3 * c3);
    t3 = atan2f(s3, c3) * KIN_RAD2DEG;
    t2 = (atan2f(Z, X) - atan2f(a3 * s3, a2 + a3 * c3)) * KIN_RAD2DEG;
    t1 = (atan2f(W[1], W[0]) - atan2f(-d4, X)) * KIN_RAD2DEG;

    /* 物理角 = DH变量 - 零位偏移 */
    q123_deg[0] = t1 - DH[0][3];
    q123_deg[1] = t2 - DH[1][3];
    q123_deg[2] = t3 - DH[2][3];
    return 1;
}
