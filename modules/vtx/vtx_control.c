#include "vtx_control.h"
#include "bsp_usart.h"
#include "crc_ref.h"
#include "daemon.h"
#include "string.h"

#define VTX_RX_BUFFER_SIZE 256U
#define VT02_HEADER_SIZE 5U
#define VT02_FRAME_OVERHEAD 9U
#define VT02_CONTROL_CMD_ID 0x0304U
#define VT02_CONTROL_DATA_SIZE 12U
#define VT03_FRAME_SIZE 21U

static Vtx_Ctrl_t vtx_ctrl;
static Vtx_Module_e vtx_module;
static USARTInstance *vtx_usart;
static DaemonInstance *vtx_daemon;
static uint16_t vtx_last_key_value[3];
static uint8_t vtx_stream[VTX_RX_BUFFER_SIZE];
static uint16_t vtx_stream_length;

static uint16_t VtxReadUint16(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8U);
}

static void VtxUpdateControl(const uint8_t *mouse, uint8_t left, uint8_t right, uint16_t keyboard)
{
    vtx_ctrl.mouse.x = (int16_t)VtxReadUint16(mouse);
    vtx_ctrl.mouse.y = (int16_t)VtxReadUint16(mouse + 2U);
    vtx_ctrl.mouse.z = (int16_t)VtxReadUint16(mouse + 4U);
    vtx_ctrl.mouse.press_l = left;
    vtx_ctrl.mouse.press_r = right;

    // 两种图传协议均为 bit2=A、bit3=D，工程 Key_t 的顺序相反。
    keyboard = (keyboard & (uint16_t)~0x0cU) | ((keyboard & 0x04U) << 1U) | ((keyboard & 0x08U) >> 1U);
    vtx_ctrl.key[KEY_PRESS].keys = keyboard;
    vtx_ctrl.key[KEY_PRESS_WITH_CTRL].keys = vtx_ctrl.key[KEY_PRESS].ctrl ? keyboard : 0U;
    vtx_ctrl.key[KEY_PRESS_WITH_SHIFT].keys = vtx_ctrl.key[KEY_PRESS].shift ? keyboard : 0U;

    for (uint8_t group = 0U; group < 3U; ++group)
    {
        uint16_t rising = vtx_ctrl.key[group].keys & (uint16_t)~vtx_last_key_value[group];
        if (group == KEY_PRESS)
            rising &= (uint16_t)~(vtx_ctrl.key[KEY_PRESS_WITH_CTRL].keys | vtx_ctrl.key[KEY_PRESS_WITH_SHIFT].keys);
        for (uint8_t key = 0U; key < 16U; ++key)
            if ((rising & (1U << key)) != 0U && ++vtx_ctrl.key_count[group][key] >= 240U)
                vtx_ctrl.key_count[group][key] = 0U;
        vtx_last_key_value[group] = vtx_ctrl.key[group].keys;
    }
    DaemonReload(vtx_daemon);
}

static uint16_t VtxReadFrames(void)
{
    uint16_t offset = 0U;
    while (offset < vtx_stream_length)
    {
        uint8_t *frame = vtx_stream + offset;
        uint16_t remaining = vtx_stream_length - offset;
        uint16_t frame_length;
        if (vtx_module == VTX_MODULE_VT02)
        {
            if (frame[0] != 0xa5U)
            {
                ++offset;
                continue;
            }
            if (remaining < VT02_HEADER_SIZE)
                break;
            uint16_t data_length = VtxReadUint16(frame + 1U);
            if (!Verify_CRC8_Check_Sum(frame, VT02_HEADER_SIZE) ||
                data_length > VTX_RX_BUFFER_SIZE - VT02_FRAME_OVERHEAD)
            {
                ++offset;
                continue;
            }
            frame_length = data_length + VT02_FRAME_OVERHEAD;
            if (remaining < frame_length)
                break;
            if (!Verify_CRC16_Check_Sum(frame, frame_length))
            {
                ++offset;
                continue;
            }
            if (data_length == VT02_CONTROL_DATA_SIZE && VtxReadUint16(frame + 5U) == VT02_CONTROL_CMD_ID &&
                frame[13] <= 1U && frame[14] <= 1U)
                VtxUpdateControl(frame + 7U, frame[13], frame[14], VtxReadUint16(frame + 15U));
        }
        else
        {
            if (frame[0] != 0xa9U)
            {
                ++offset;
                continue;
            }
            if (remaining < 2U)
                break;
            if (frame[1] != 0x53U)
            {
                ++offset;
                continue;
            }
            frame_length = VT03_FRAME_SIZE;
            if (remaining < frame_length)
                break;
            // 手册的 CCITT-FALSE 与官方 Example_Code_for_Data_Frame_and_Validation.c 不一致，此处以官方示例为准。
            if (!Verify_CRC16_Check_Sum(frame, frame_length))
            {
                ++offset;
                continue;
            }
            uint8_t left = frame[16] & 0x03U;
            uint8_t right = (frame[16] >> 2U) & 0x03U;
            if (left <= 1U && right <= 1U)
                VtxUpdateControl(frame + 10U, left, right, VtxReadUint16(frame + 17U));
        }
        offset += frame_length;
    }
    return offset;
}

static void VtxRxCallback(void)
{
    if (vtx_usart->recv_len > vtx_usart->recv_buff_size)
        return;
    for (uint16_t i = 0U; i < vtx_usart->recv_len; ++i)
    {
        vtx_stream[vtx_stream_length++] = vtx_usart->recv_buff[i];
        uint16_t consumed = VtxReadFrames();
        if (consumed != 0U)
        {
            vtx_stream_length -= consumed;
            memmove(vtx_stream, vtx_stream + consumed, vtx_stream_length);
        }
    }
}

static void VtxLostCallback(void *id)
{
    (void)id;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (!DaemonIsOnline(vtx_daemon))
    {
        memset(&vtx_ctrl.mouse, 0, sizeof(vtx_ctrl.mouse));
        memset(vtx_ctrl.key, 0, sizeof(vtx_ctrl.key));
        // 保留切换计数和上一有效按键，重连后仍按住的键不重复触发上升沿。
    }
    __set_PRIMASK(primask);
}

Vtx_Ctrl_t *VtxControlInit(UART_HandleTypeDef *usart_handle, Vtx_Module_e module)
{
    vtx_module = module;
    USARTSetBaudRate(usart_handle, module == VTX_MODULE_VT02 ? 115200U : 921600U);
    Daemon_Init_Config_s daemon_conf = {
        .reload_count = DAEMON_COUNT_FROM_MS(100U),
        .callback = VtxLostCallback,
        .require_first_reload = 1U,
    };
    vtx_daemon = DaemonRegister(&daemon_conf);
    USART_Init_Config_s usart_conf = {
        .module_callback = VtxRxCallback,
        .usart_handle = usart_handle,
        .recv_buff_size = VTX_RX_BUFFER_SIZE - 1U,
    };
    vtx_usart = USARTRegister(&usart_conf);
    return &vtx_ctrl;
}

uint8_t VtxControlIsOnline(void)
{
    return DaemonIsOnline(vtx_daemon);
}
