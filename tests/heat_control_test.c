#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "heat_control.h"

static float delta_t;

float DWT_GetDeltaT(uint32_t *count) { ++*count; return delta_t; }
uint32_t __get_PRIMASK(void) { return 0; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t value) { (void)value; }

#define NEAR(actual, expected) assert(fabsf((actual) - (expected)) < 0.001f)

int main(void)
{
    HeatControlInstance heat;
    HeatControlInit(&heat, NULL);
    Publisher_t *publisher = PubRegister(HEAT_CONTROL_DATA_TOPIC, sizeof(HeatControlData_s));
    NEAR(HeatControlCalculate(&heat, 1), 0);
    HeatControlData_s data = {.current_heat = 50, .heat_limit = 200, .cooling_rate = 20, .valid = 1};
    PubPushMessage(publisher, &data);
    NEAR(HeatControlCalculate(&heat, 1), 29.6f);

    data.current_heat = 188;
    PubPushMessage(publisher, &data);
    delta_t = 0.04f;
    NEAR(HeatControlCalculate(&heat, 1), 29.6f);
    delta_t = 0.059f;
    NEAR(HeatControlCalculate(&heat, 1), 29.6f);
    delta_t = 0.002f;
    NEAR(HeatControlCalculate(&heat, 1), 2.0f);

    data.current_heat = 200;
    PubPushMessage(publisher, &data);
    delta_t = 0;
    NEAR(HeatControlCalculate(&heat, 1), 0);
    data.current_heat = 0;
    PubPushMessage(publisher, &data);
    NEAR(HeatControlCalculate(&heat, 1), 30);
    NEAR(HeatControlCalculate(&heat, 0), 0);
    data.current_heat = 50;
    PubPushMessage(publisher, &data);
    NEAR(HeatControlCalculate(&heat, 1), 29.6f);

    data.valid = 0;
    PubPushMessage(publisher, &data);
    NEAR(HeatControlCalculate(&heat, 1), 0);
    data.valid = 1;
    data.heat_limit = 0;
    PubPushMessage(publisher, &data);
    NEAR(HeatControlCalculate(&heat, 1), 0);
    data.heat_limit = 200;
    data.current_heat = 198;
    PubPushMessage(publisher, &data);
    NEAR(HeatControlCalculate(&heat, 1), 0);

    data.current_heat = 50;
    PubPushMessage(publisher, &data);
    delta_t = 0.35f;
    NEAR(HeatControlCalculate(&heat, 1), 29.6f);
    data.current_heat = 188;
    PubPushMessage(publisher, &data);
    delta_t = 0.04f;
    NEAR(HeatControlCalculate(&heat, 1), 29.6f);
    delta_t = 0.011f;
    NEAR(HeatControlCalculate(&heat, 1), 2.0f);

    HeatControlInstance custom;
    const HeatControl_Init_Config_s config = {.bullet_heat = 20, .max_shoot_rate = 8};
    HeatControlInit(&custom, &config);
    data.current_heat = 50;
    PubPushMessage(publisher, &data);
    delta_t = 0;
    NEAR(HeatControlCalculate(&custom, 1), 8);
    data.current_heat = 181;
    PubPushMessage(publisher, &data);
    delta_t = 0.1f;
    NEAR(HeatControlCalculate(&custom, 1), 0.7f);
    puts("PASS production heat control: real message delivery, immediate start/stop, 100 ms cadence, reserve/cooling, limits and custom configuration");
}
