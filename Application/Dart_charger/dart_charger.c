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

/* 读取 DECT 接入检测脚，低电平表示飞镖已经接入。 */
static GPIO_PinState read_dect(uint8_t index)
{
    switch (index) {
    case 0: return HAL_GPIO_ReadPin(DECT_1_GPIO_Port, DECT_1_Pin);
    case 1: return HAL_GPIO_ReadPin(DECT_2_GPIO_Port, DECT_2_Pin);
    case 2: return HAL_GPIO_ReadPin(DECT_3_GPIO_Port, DECT_3_Pin);
    case 3: return HAL_GPIO_ReadPin(DECT_4_GPIO_Port, DECT_4_Pin);
    default: return GPIO_PIN_SET;
    }
}

uint8_t DartCharger_SelectUart(uint8_t dart_id)
{
    GPIO_PinState add0;
    GPIO_PinState add1;

    if (dart_id >= DART_COUNT) return 1;
    /* ADD0 为低位、ADD1 为高位：Dart1=00、Dart2=01、Dart3=10、Dart4=11。 */
    add0 = (dart_id & 1) != 0 ? GPIO_PIN_SET : GPIO_PIN_RESET;
    add1 = (dart_id & 2) != 0 ? GPIO_PIN_SET : GPIO_PIN_RESET;
    HAL_GPIO_WritePin(ADD0_GPIO_Port, ADD0_Pin, add0);
    HAL_GPIO_WritePin(ADD1_GPIO_Port, ADD1_Pin, add1);
    return 0;
}

void DartCharger_Init(void)
{
    for (uint8_t i = 0; i < DART_COUNT; ++i) {
        Darts[i].connected = 0;
        Darts[i].charging = 0;
        Darts[i].mos_enabled = 0;
        Darts[i].en_enabled = 0;
        Darts[i].charge_fault = 0;
        Darts[i].voltage_v = 0.0f;
        Darts[i].accel_threshold = 1.0f;
        Darts[i].pid_kp = 1.0f;
        Darts[i].pid_ki = 0.0f;
        Darts[i].pid_kd = 0.0f;
        Darts[i].detect_tick = 0;
        Darts[i].zero_voltage_count = 0;
        set_mos(i, GPIO_PIN_RESET);
        set_en(i, GPIO_PIN_RESET);
    }
    HAL_GPIO_WritePin(POWER_5V_EN_GPIO_Port, POWER_5V_EN_Pin, GPIO_PIN_RESET);
    (void)DartCharger_SelectUart(0);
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

        /* DECT 为高电平时表示飞镖未接入，立即关闭该路输出。 */
        if (read_dect(i) != GPIO_PIN_RESET) {
            Darts[i].connected = 0;
            Darts[i].charging = 0;
            Darts[i].mos_enabled = 0;
            Darts[i].en_enabled = 0;
            Darts[i].charge_fault = 0;
            Darts[i].detect_tick = 0;
            Darts[i].zero_voltage_count = 0;
            set_mos(i, GPIO_PIN_RESET);
            set_en(i, GPIO_PIN_RESET);
            continue;
        }

        /* DECT 低电平表示接入，首次检测后开始稳定时间计时。 */
        if (Darts[i].connected == 0) {
            Darts[i].connected = 1;
            Darts[i].charging = 0;
            Darts[i].mos_enabled = 0;
            Darts[i].en_enabled = 0;
            Darts[i].charge_fault = 0;
            Darts[i].detect_tick = HAL_GetTick();
        }
        /* DECT 低电平持续一秒且输入电压正常后，打开充电和 MCU。 */
        if (Darts[i].charging == 0 &&
            Darts[i].charge_fault == 0 &&
            (HAL_GetTick() - Darts[i].detect_tick) >= DETECT_DELAY_MS &&
            vbus_v >= VBUS_PRESENT_V) {
            /* UART 片选由板间通信任务负责，避免打断其他飞镖的应答。 */
            Darts[i].charging = 1;
            Darts[i].mos_enabled = 1;
            Darts[i].en_enabled = 1;
            Darts[i].zero_voltage_count = 0;
            set_mos(i, GPIO_PIN_SET);
            set_en(i, GPIO_PIN_SET);
        }
        /* 连续低电压达到确认次数后才判定充电异常。 */
        if (Darts[i].charging != 0) {
            if (voltage_v <= DART_ZERO_V) {
                if (Darts[i].zero_voltage_count < DART_ZERO_CONFIRM_COUNT) {
                    ++Darts[i].zero_voltage_count;
                }
            } else {
                Darts[i].zero_voltage_count = 0;
            }
            if (Darts[i].zero_voltage_count >= DART_ZERO_CONFIRM_COUNT) {
                Darts[i].charging = 0;
                Darts[i].mos_enabled = 0;
                Darts[i].en_enabled = 0;
                Darts[i].charge_fault = 1;
                set_mos(i, GPIO_PIN_RESET);
                set_en(i, GPIO_PIN_RESET);
            } else {
                any_charging = 1;
            }
        } else {
            Darts[i].zero_voltage_count = 0;
        }
    }
    /* 只要还有一路飞镖充电，就保持共用的 5 V DC-DC 使能。 */
    HAL_GPIO_WritePin(POWER_5V_EN_GPIO_Port, POWER_5V_EN_Pin,
                      any_charging != 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void OS_ChargeCallback(void const * argument)
{
    for (;;)
    {
        DartCharger_Update();
        osDelay(CHARGE_TASK_PERIOD_MS);
    }
}
