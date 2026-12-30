#ifndef VISION_CRC_H
#define VISION_CRC_H

#include <stdint.h>

/**
 * @brief 计算 SP 视觉协议 CRC16 校验值（多项式 0x1021 反射查表）
 *
 * @param pchMessage 待校验数据首地址
 * @param dwLength   待校验字节数（不含末尾 2 字节校验和）
 * @param wCRC       初始值（标准协议传 0xFFFF）
 * @return uint16_t  计算得到的 16 位 CRC 校验值
 */
uint16_t Vision_Get_CRC16_Check_Sum(const uint8_t *pchMessage, uint32_t dwLength, uint16_t wCRC);

/**
 * @brief 在协议帧末尾 2 字节按小端序写入 CRC16 校验码
 *
 * @param pchMessage 协议帧缓冲区首地址
 * @param dwLength   协议帧总长度（含末尾 2 字节校验码）
 */
void Vision_Append_CRC16_Check_Sum(uint8_t *pchMessage, uint32_t dwLength);

/**
 * @brief 校验协议帧末尾 2 字节 CRC16 是否正确
 *
 * @param pchMessage 协议帧缓冲区首地址
 * @param dwLength   协议帧总长度（含末尾 2 字节校验码）
 * @return uint8_t   1 表示校验通过，0 表示失败或参数非法
 */
uint8_t Vision_Verify_CRC16_Check_Sum(const uint8_t *pchMessage, uint32_t dwLength);

#endif /* VISION_CRC_H */
