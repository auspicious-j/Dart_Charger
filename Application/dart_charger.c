#include "dart_charger.h"
#include "charger_adc.h"
#include "cmsis_os.h"

float vbus_v = 0.0f;
Dart Darts[DART_COUNT];

/* 控制飞镖mcu供电开关。 */
static void set_en(uint8_t index, GPIO_PinState state)
{
    switch (index) {
    case 0:
        HAL_GPIO_WritePin(EN_1_GPIO_Port, EN_1_Pin, state);
        break;
    case 1:
        HAL_GPIO_WritePin(EN_2_GPIO_Port, EN_2_Pin, state);
        break;
    case 2:
        HAL_GPIO_WritePin(EN_3_GPIO_Port, EN_3_Pin, state);
        break;
    case 3:
        HAL_GPIO_WritePin(EN_4_GPIO_Port, EN_4_Pin, state);
        break;
    default:
        break;
    }
}

/* 控制飞镖充电 MOS。 */
static void set_mos(uint8_t index, GPIO_PinState state)
{
    switch (index) {
    case 0:
        HAL_GPIO_WritePin(POWER_EN1_GPIO_Port, POWER_EN1_Pin, state);
        break;
    case 1:
        HAL_GPIO_WritePin(POWER_EN2_GPIO_Port, POWER_EN2_Pin, state);
        break;
    case 2:
        HAL_GPIO_WritePin(POWER_EN3_GPIO_Port, POWER_EN3_Pin, state);
        break;
    case 3:
        HAL_GPIO_WritePin(POWER_EN4_GPIO_Port, POWER_EN4_Pin, state);
        break;
    default:
        break;
    }
}

void DartCharger_Init(void)
{
    for (uint8_t i = 0; i < DART_COUNT; ++i) {
        Darts[i].connected = 0;
        Darts[i].charging = 0;
        Darts[i].mos_enabled = 0;
        Darts[i].en_enabled = 0;
        Darts[i].full = 0;
        Darts[i].voltage_v = 0.0f;
        Darts[i].accel_threshold = 1.0f;
        Darts[i].pid_kp = 1.0f;
        Darts[i].pid_ki = 0.0f;
        Darts[i].pid_kd = 0.0f;
        Darts[i].detect_tick = 0;
        set_mos(i, GPIO_PIN_RESET);
        set_en(i, GPIO_PIN_RESET);
    }
    HAL_GPIO_WritePin(POWER_5V_EN_GPIO_Port, POWER_5V_EN_Pin, GPIO_PIN_RESET);
}

void DartCharger_Update(void)
{
    uint8_t any_charging = 0;
    /* 每次更新时检测一次 VBUS，作为所有新充电任务的启动条件。 */
    ChargerAdc_ReadVbusV(&vbus_v);

    for (uint8_t i = 0; i < DART_COUNT; ++i) {
        float voltage_v = 0.0f;
        ChargerAdc_ReadDartV(i, &voltage_v);
        Darts[i].voltage_v = voltage_v;

        /* 飞镖移除后立即关闭两个输出，并清除该路状态。 */
        if (voltage_v < DART_PRESENT_V) {
            Darts[i].connected = 0;
            Darts[i].charging = 0;
            Darts[i].mos_enabled = 0;
            Darts[i].en_enabled = 0;
            Darts[i].full = 0;
            Darts[i].detect_tick = 0;
            // set_mos(i, GPIO_PIN_RESET);
            // set_en(i, GPIO_PIN_RESET);
            continue;
        }

        /* 检测到新接入的飞镖后，重新开始一秒钟确认计时。 */
        if (Darts[i].connected == 0) {
            Darts[i].connected = 1;
            Darts[i].charging = 0;
            Darts[i].mos_enabled = 0;
            Darts[i].en_enabled = 0;
            Darts[i].full = 0;
            Darts[i].detect_tick = HAL_GetTick();
        }
        /* 只有确认延时结束且 24 V 输入正常时，才允许开始充电。 */
        if (Darts[i].charging == 0 && Darts[i].full == 0 &&
            (HAL_GetTick() - Darts[i].detect_tick) >= DETECT_DELAY_MS &&
            vbus_v >= VBUS_PRESENT_V) {
            Darts[i].charging = 1;
            Darts[i].mos_enabled = 1;
            Darts[i].en_enabled = 1;
            //set_mos(i, GPIO_PIN_SET);
            //set_en(i, GPIO_PIN_SET);
        }
        /* 当前通道达到充满电压后停止充电。 */
        if (Darts[i].charging != 0) {
            if (voltage_v >= DART_FULL_V) {
                Darts[i].charging = 0;
                Darts[i].mos_enabled = 0;
                Darts[i].en_enabled = 0;
                Darts[i].full = 1;
                // set_mos(i, GPIO_PIN_RESET);
                // set_en(i, GPIO_PIN_RESET);
            } 
            else {
                any_charging = 1;
            }
        }
    }
    set_mos(0, GPIO_PIN_SET);
    set_en(0, GPIO_PIN_SET);
    /* 只要还有一路飞镖充电，就保持共用的 5 V DC-DC 使能。 */
    HAL_GPIO_WritePin(POWER_5V_EN_GPIO_Port, POWER_5V_EN_Pin,
                      any_charging != 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void OS_ChargeCallback(void const * argument)
{
    for (;;)
    {
        DartCharger_Update();
        osDelay(10);
    }

}

