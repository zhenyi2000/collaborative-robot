/* test_kin_fk.c —— kin_fk 正解 PC 单测 (参考值来自 kinematics.py, float64 计算)
 *
 * 编译(与 build.bat 同等严度; C99: cosf/sinf 等单精度数学函数为 C99 引入):
 *   gcc -std=c99 -Wall -Wextra -pedantic -I..\kinematics test_kin_fk.c ..\kinematics\kinematics.c -o test_kin_fk.exe
 * 容差 1e-5: float32 经 6 次 4x4 矩阵累乘的舍入误差上限约 1e-6, 1e-5 留有 10 倍余量,
 * 仍足以捕捉任何写错的行/符号。
 */
#include <stdio.h>
#include <math.h>
#include "kinematics.h"

static int near(float a, float b, float tol)
{
    return fabsf(a - b) <= tol;
}

static int check_case(const char *name, const float q[6],
                      const float pos_ref[3], const float R_ref[9])
{
    float T[4][4];
    int i, j, ok = 1;

    kin_fk(q, T);

    for (i = 0; i < 3; ++i) {
        if (!near(T[i][3], pos_ref[i], 1e-5f)) {
            ok = 0;
        }
    }
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            if (!near(T[i][j], R_ref[i * 3 + j], 1e-5f)) {
                ok = 0;
            }
        }
    }
    printf("[%s] %s\n", ok ? "PASS" : "FAIL", name);
    if (!ok) {
        printf("  pos = [%.8f, %.8f, %.8f]\n", T[0][3], T[1][3], T[2][3]);
        printf("  R   = [%.8f, %.8f, %.8f / %.8f, %.8f, %.8f / %.8f, %.8f, %.8f]\n",
               T[0][0], T[0][1], T[0][2],
               T[1][0], T[1][1], T[1][2],
               T[2][0], T[2][1], T[2][2]);
    }
    return ok;
}

int main(void)
{
    int ok = 1;

    /* 用例 1: 用户 FK 脚本样例 q=[0,30,-30,0,0,0]° */
    {
        const float q[6]    = {0.0f, 30.0f, -30.0f, 0.0f, 0.0f, 0.0f};
        const float pos[3]  = {-0.10000000f, -0.09050000f, 0.46320508f};
        const float R[9]    = {1.0f, 0.0f, 0.0f,
                               0.0f, 0.0f, -1.0f,
                               0.0f, 1.0f, 0.0f};
        ok &= check_case("用户样例 q=[0,30,-30,0,0,0]度", q, pos, R);
    }

    /* 用例 2: 全零位 */
    {
        const float q[6]    = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
        const float pos[3]  = {0.00000000f, -0.09050000f, 0.49000000f};
        const float R[9]    = {1.0f, 0.0f, 0.0f,
                               0.0f, 0.0f, -1.0f,
                               0.0f, 1.0f, 0.0f};
        ok &= check_case("全零位", q, pos, R);
    }

    /* 用例 3: 随机位形 q=[45,-60,90,30,45,-30]° */
    {
        const float q[6]    = {45.0f, -60.0f, 90.0f, 30.0f, 45.0f, -30.0f};
        const float pos[3]  = {0.06064345f, -0.06734287f, 0.31820508f};
        const float R[9]    = {0.08967987f, -0.65533009f, 0.75000000f,
                               0.95570527f, -0.15533009f, -0.25000000f,
                               0.28033009f, 0.73919892f, 0.61237244f};
        ok &= check_case("随机位形 q=[45,-60,90,30,45,-30]度", q, pos, R);
    }

    printf(ok ? "FK ALL PASS\n" : "FK TEST FAILED\n");
    return ok ? 0 : 1;
}
