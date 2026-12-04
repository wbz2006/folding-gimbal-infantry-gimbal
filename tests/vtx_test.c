#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "vtx_control.h"
#include "bsp_usart.h"
#include "crc_ref.h"
#include "daemon.h"

UART_HandleTypeDef huart1, huart5, huart9;
static USARTInstance receiver;
static void (*receive_callback)(void);
static Vtx_Module_e module;
static Vtx_Ctrl_t *control;
static uint32_t configured_baud_rate;

enum { SAMPLE_A, SAMPLE_D, NEUTRAL, KEY_F, CTRL_F, SHIFT_F, BAD_BUTTON };

static const struct
{
    int16_t x, y, z;
    uint8_t left, right;
    uint16_t keys;
} samples[] = {
    {-123, 456, -7, 1, 0, 0x0005},
    {321, -222, 8, 0, 1, 0x0008},
    {0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0x0200},
    {0, 0, 0, 0, 0, 0x0220},
    {0, 0, 0, 0, 0, 0x0210},
    {0, 0, 0, 2, 0, 0},
};

/* CRC fixtures generated independently with binascii.crc_hqx and input/output bit reflection. */
static const uint8_t vt03_frames[][21] = {
    {0xa9, 0x53, 0x00, 0x04, 0x20, 0x00, 0x01, 0x18, 0x00, 0x08, 0x85, 0xff, 0xc8, 0x01, 0xf9, 0xff, 0x01, 0x05, 0x00, 0x1c, 0x7c},
    {0xa9, 0x53, 0x00, 0x04, 0x20, 0x00, 0x01, 0x18, 0x00, 0x08, 0x41, 0x01, 0x22, 0xff, 0x08, 0x00, 0x04, 0x08, 0x00, 0xe0, 0xf8},
    {0xa9, 0x53, 0x00, 0x04, 0x20, 0x00, 0x01, 0x18, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x52, 0x8c},
    {0xa9, 0x53, 0x00, 0x04, 0x20, 0x00, 0x01, 0x18, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x40, 0xaf},
    {0xa9, 0x53, 0x00, 0x04, 0x20, 0x00, 0x01, 0x18, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x02, 0x73, 0x8c},
    {0xa9, 0x53, 0x00, 0x04, 0x20, 0x00, 0x01, 0x18, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0x02, 0xd1, 0x3a},
    {0xa9, 0x53, 0x00, 0x04, 0x20, 0x00, 0x01, 0x18, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0xea, 0x39},
};

uint32_t __get_PRIMASK(void) { return 0; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t value) { (void)value; }
void CANServiceTask(void) {}

void USARTSetBaudRate(UART_HandleTypeDef *usart_handle, uint32_t baud_rate)
{
    assert(usart_handle == &huart1);
    configured_baud_rate = baud_rate;
}

USARTInstance *USARTRegister(USART_Init_Config_s *config)
{
    assert(config->usart_handle == &huart1);
    assert(configured_baud_rate == (module == VTX_MODULE_VT02 ? 115200U : 921600U));
    assert(config->recv_buff_size >= 21);
    receive_callback = config->module_callback;
    receiver.recv_buff_size = config->recv_buff_size;
    return &receiver;
}

void USARTServiceInit(USARTInstance *instance) { assert(instance == &receiver); }

static void MakeFrame(unsigned sample, uint8_t frame[21])
{
    if (module == VTX_MODULE_VT03)
    {
        memcpy(frame, vt03_frames[sample], 21);
        return;
    }
    memset(frame, 0, 21);
    frame[0] = 0xa5;
    frame[1] = 12;
    frame[5] = 4;
    frame[6] = 3;
    const uint16_t words[] = {(uint16_t)samples[sample].x,
                              (uint16_t)samples[sample].y,
                              (uint16_t)samples[sample].z};
    for (unsigned i = 0; i < 3; ++i)
    {
        frame[7 + i * 2] = words[i];
        frame[8 + i * 2] = words[i] >> 8;
    }
    frame[13] = samples[sample].left;
    frame[14] = samples[sample].right;
    frame[15] = samples[sample].keys;
    frame[16] = samples[sample].keys >> 8;
    Append_CRC8_Check_Sum(frame, 5);
    Append_CRC16_Check_Sum(frame, 21);
}

static void Receive(const uint8_t *data, unsigned length)
{
    assert(length <= sizeof(receiver.recv_buff));
    memcpy(receiver.recv_buff, data, length);
    receiver.recv_len = length;
    receive_callback();
}

static void SendSample(unsigned sample)
{
    uint8_t frame[21];
    MakeFrame(sample, frame);
    Receive(frame, sizeof(frame));
}

static void CheckSample(unsigned sample)
{
    assert(control->mouse.x == samples[sample].x);
    assert(control->mouse.y == samples[sample].y);
    assert(control->mouse.z == samples[sample].z);
    assert(control->mouse.press_l == samples[sample].left);
    assert(control->mouse.press_r == samples[sample].right);
}

int main(void)
{
    module = TEST_VTX_MODULE;
    assert(!VtxControlIsOnline());
    control = VtxControlInit(&huart1, module);
    assert(!VtxControlIsOnline());

    uint8_t frame[21], bad[32];
    MakeFrame(SAMPLE_A, frame);
    memcpy(bad, frame, 21);
    bad[20] ^= 0x80;
    Receive(bad, 21);
    assert(!VtxControlIsOnline());
    SendSample(BAD_BUTTON);
    assert(!VtxControlIsOnline());
    if (module == VTX_MODULE_VT02)
    {
        memcpy(bad, frame, 21);
        bad[5] = 5;
        Append_CRC16_Check_Sum(bad, 21);
        Receive(bad, 21);
        assert(!VtxControlIsOnline());
        for (unsigned length = 11; length <= 13; length += 2)
        {
            memset(bad, 0, sizeof(bad));
            bad[0] = 0xa5;
            bad[1] = length;
            bad[5] = 4;
            bad[6] = 3;
            Append_CRC8_Check_Sum(bad, 5);
            Append_CRC16_Check_Sum(bad, length + 9);
            Receive(bad, length + 9);
            assert(!VtxControlIsOnline());
        }
    }

    SendSample(SAMPLE_A);
    assert(VtxControlIsOnline());
    CheckSample(SAMPLE_A);
    assert(control->key[KEY_PRESS].w && control->key[KEY_PRESS].a);
    assert(!control->key[KEY_PRESS].d);
    const uint8_t w_rises = control->key_count[KEY_PRESS][Key_W];
    for (unsigned i = 0; i < 6; ++i)
        SendSample(SAMPLE_A);
    assert(control->key_count[KEY_PRESS][Key_W] == w_rises);
    SendSample(SAMPLE_D);
    CheckSample(SAMPLE_D);
    assert(control->key[KEY_PRESS].d && !control->key[KEY_PRESS].a);

    SendSample(KEY_F);
    const uint8_t plain_f_rises = control->key_count[KEY_PRESS][Key_F];
    SendSample(CTRL_F);
    assert(control->key[KEY_PRESS_WITH_CTRL].f);
    assert(!control->key[KEY_PRESS_WITH_SHIFT].f);
    assert(control->key_count[KEY_PRESS_WITH_CTRL][Key_F] == 1);
    SendSample(CTRL_F);
    assert(control->key_count[KEY_PRESS_WITH_CTRL][Key_F] == 1);
    SendSample(SHIFT_F);
    assert(control->key[KEY_PRESS_WITH_SHIFT].f);
    assert(!control->key[KEY_PRESS_WITH_CTRL].f);
    assert(control->key_count[KEY_PRESS_WITH_SHIFT][Key_F] == 1);
    assert(control->key_count[KEY_PRESS][Key_F] == plain_f_rises);
    for (unsigned i = 0; i < 240; ++i)
    {
        SendSample(NEUTRAL);
        SendSample(KEY_F);
    }
    assert(control->key_count[KEY_PRESS][Key_F] == plain_f_rises);

    for (unsigned split = 0; split <= 21; ++split)
    {
        SendSample(NEUTRAL);
        MakeFrame(SAMPLE_A, frame);
        Receive(frame, split);
        if (split < 21)
            CheckSample(NEUTRAL);
        Receive(frame + split, 21 - split);
        CheckSample(SAMPLE_A);
    }
    uint8_t stream[64] = {0x55, 0xff, 0x00};
    MakeFrame(SAMPLE_A, stream + 3);
    MakeFrame(SAMPLE_D, stream + 24);
    Receive(stream, 45);
    CheckSample(SAMPLE_D);

    if (module == VTX_MODULE_VT02)
    {
        uint8_t huge_header[5] = {0xa5, 0xff, 0xff, 0, 0};
        Append_CRC8_Check_Sum(huge_header, sizeof(huge_header));
        Receive(huge_header, sizeof(huge_header));
        SendSample(SAMPLE_A);
        CheckSample(SAMPLE_A);
    }

    MakeFrame(SAMPLE_D, frame);
    frame[20] ^= 1;
    Vtx_Ctrl_t saved = *control;
    for (unsigned tick = 0; tick < DAEMON_COUNT_FROM_MS(100); ++tick)
    {
        Receive(frame, 21);
        assert(memcmp(control, &saved, sizeof(saved)) == 0);
        DaemonTask();
    }
    assert(!VtxControlIsOnline());
    DaemonTask();
    assert(control->mouse.x == 0 && control->mouse.y == 0);
    assert(!control->mouse.press_l && !control->mouse.press_r);
    assert(control->key[KEY_PRESS].keys == 0);
    SendSample(SAMPLE_D);
    assert(VtxControlIsOnline());
    CheckSample(SAMPLE_D);
    printf("PASS VT%02d production parser: fields, A/D mapping, keys, split/coalesced frames, CRC rejection, timeout and recovery\n", module);
}
