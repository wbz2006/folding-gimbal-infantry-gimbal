/**
 ******************************************************************************
 * @file	 user_lib.c
 * @author  Wang Hongxi
 * @author  modified by neozng
 * @version 0.2 beta
 * @date    2021/2/18
 * @brief
 ******************************************************************************
 * @attention
 *
 ******************************************************************************
 */
#include "stdlib.h"
#include "memory.h"
#include "user_lib.h"
#include "math.h"
#include "main.h"

#ifdef _CMSIS_OS_H
#define user_malloc pvPortMalloc
#else
#define user_malloc malloc
#endif

void *zmalloc(size_t size)
{
    void *ptr = malloc(size);
    if (ptr != NULL)
        memset(ptr, 0, size);
    return ptr;
}

// 开方（直接使用浮点标准库/硬件 VSQRT，避免手写牛顿迭代在极小或极大值发散）
float Sqrt(float x)
{
    if (!isfinite(x) || x <= 0.0f)
        return 0.0f;
    return sqrtf(x);
}

// 绝对值限制
float abs_limit(float num, float Limit)
{
    if (num > Limit)
    {
        num = Limit;
    }
    else if (num < -Limit)
    {
        num = -Limit;
    }
    return num;
}

// 判断符号位
float sign(float value)
{
    if (value >= 0.0f)
    {
        return 1.0f;
    }
    else
    {
        return -1.0f;
    }
}

// 浮点死区
float float_deadband(float Value, float minValue, float maxValue)
{
    if (Value < maxValue && Value > minValue)
    {
        Value = 0.0f;
    }
    return Value;
}

// 限幅函数
float float_constrain(float Value, float minValue, float maxValue)
{
    if (!isfinite(Value))
        return (minValue <= 0.0f && maxValue >= 0.0f) ? 0.0f : minValue;
    if (Value < minValue)
        return minValue;
    else if (Value > maxValue)
        return maxValue;
    else
        return Value;
}

// 限幅函数
int16_t int16_constrain(int16_t Value, int16_t minValue, int16_t maxValue)
{
    if (Value < minValue)
        return minValue;
    else if (Value > maxValue)
        return maxValue;
    else
        return Value;
}

// 循环限幅函数
float loop_float_constrain(float Input, float minValue, float maxValue)
{
    if (!isfinite(Input) || !isfinite(minValue) || !isfinite(maxValue) || maxValue <= minValue)
    {
        return minValue;
    }

    float len = maxValue - minValue;
    float offset = fmodf(Input - minValue, len);
    if (offset < 0.0f)
        offset += len;
    return minValue + offset;
}

// 弧度格式化为-PI~PI

// 角度格式化为-180~180
float theta_format(float Ang)
{
    Ang = fmodf(Ang, 360.0f);
    if (Ang > 180.0f)
        Ang -= 360.0f;
    else if (Ang < -180.0f)
        Ang += 360.0f;
    return Ang;
}

int float_rounding(float raw)
{
    if (!isfinite(raw))
        return 0;
    return (raw >= 0.0f) ? (int)(raw + 0.5f) : (int)(raw - 0.5f);
}

// 三维向量归一化
float *Norm3d(float *v)
{
    if (v == NULL)
        return NULL;
    float len = Sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    if (!isfinite(len) || len <= 1e-12f)
        return v;
    v[0] /= len;
    v[1] /= len;
    v[2] /= len;
    return v;
}

// 计算模长
float NormOf3d(float *v)
{
    return Sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

// 三维向量叉乘v1 x v2
void Cross3d(float *v1, float *v2, float *res)
{
    res[0] = v1[1] * v2[2] - v1[2] * v2[1];
    res[1] = v1[2] * v2[0] - v1[0] * v2[2];
    res[2] = v1[0] * v2[1] - v1[1] * v2[0];
}

// 三维向量点乘
float Dot3d(float *v1, float *v2)
{
    return v1[0] * v2[0] + v1[1] * v2[1] + v1[2] * v2[2];
}

// 均值滤波,删除buffer中的最后一个元素,填入新的元素并求平均值
float AverageFilter(float new_data, float *buf, uint8_t len)
{
    if (buf == NULL || len == 0)
        return new_data;
    float sum = 0.0f;
    for (uint8_t i = 0; i < (uint8_t)(len - 1); i++)
    {
        buf[i] = buf[i + 1];
        sum += buf[i];
    }
    buf[len - 1] = new_data;
    sum += new_data;
    return sum / (float)len;
}

void MatInit(mat *m, uint8_t row, uint8_t col)
{
    m->numCols = col;
    m->numRows = row;
    m->pData = (float *)zmalloc(row * col * sizeof(float));
}
