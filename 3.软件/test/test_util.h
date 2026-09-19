// test_util.h —— 极简断言宏(无第三方框架)
// 用法: 每个测试 exe 单个 TU, main 末尾检查 g_fail
#ifndef TEST_UTIL_H
#define TEST_UTIL_H

#include <stdio.h>

static int g_fail = 0;

#define CHECK(cond) do { \
    if (!(cond)) { ++g_fail; printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); } \
} while (0)

#define CHECK_EQ(a, b) do { \
    long _va = (long)(a), _vb = (long)(b); \
    if (_va != _vb) { ++g_fail; printf("FAIL %s:%d  %s == %s  (%ld vs %ld)\n", \
                                       __FILE__, __LINE__, #a, #b, _va, _vb); } \
} while (0)

#endif  // TEST_UTIL_H
