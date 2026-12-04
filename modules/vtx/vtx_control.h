#ifndef VTX_CONTROL_H
#define VTX_CONTROL_H

#include "remote_control.h"

typedef enum
{
    VTX_MODULE_VT02 = 2,
    VTX_MODULE_VT03 = 3,
} Vtx_Module_e;

typedef struct
{
    struct
    {
        int16_t x;
        int16_t y;
        int16_t z;
        uint8_t press_l;
        uint8_t press_r;
    } mouse;
    Key_t key[3];
    uint8_t key_count[3][16];
} Vtx_Ctrl_t;

// 注册所选型号的串口键鼠输入，不接管 VT03 摇杆。
Vtx_Ctrl_t *VtxControlInit(UART_HandleTypeDef *usart_handle, Vtx_Module_e module);
// 首次有效控制帧前及超过 100ms 未收到有效控制帧时返回 0。
uint8_t VtxControlIsOnline(void);

#endif
