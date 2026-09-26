#include "charger_adc.h"

volatile uint16_t charger_adc_dma_buf[6];
static uint8_t adc_dma_ready;

static const uint32_t channels[] = {
    /* DART1=PA5，DART2=PA4，DART3=PA0，DART4=PA1，VBUS=PA2，5V=PA3。 */
    ADC_CHANNEL_5,
    ADC_CHANNEL_4,
    ADC_CHANNEL_0,
    ADC_CHANNEL_1,
    ADC_CHANNEL_2,
    ADC_CHANNEL_3
};

uint8_t ChargerAdc_Start(void)
{
    if (adc_dma_ready != 0) return 0;

    /* 先清空旧数据，避免启动失败时使用上一次残留值。 */
    for (uint8_t i = 0; i < 6; ++i) charger_adc_dma_buf[i] = 0;
    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)charger_adc_dma_buf, 6) != HAL_OK) {
        (void)HAL_ADC_Stop_DMA(&hadc1);
        (void)HAL_ADC_Stop(&hadc1);
        adc_dma_ready = 0;
        return 1;
    }

    /* 循环采样不需要半传输回调，只保留传输完成和错误处理。 */
    if (hadc1.DMA_Handle != NULL) {
        __HAL_DMA_DISABLE_IT(hadc1.DMA_Handle, DMA_IT_HT);
    }
    adc_dma_ready = 1;
    return 0;
}

void ChargerAdc_ReadRaw(ChargerAdcChannel channel, uint32_t *raw)
{
    ADC_ChannelConfTypeDef config = {0};
    if (raw == NULL) {
        return;
    }

    /* BSP 接口为 void，采样失败时使用 0 作为错误结果。 */
    *raw = 0;
    if (channel > CHARGER_ADC_5V) {
        return;
    }

    config.Channel = channels[channel];
    config.Rank = 1;
    /* 使用较长采样时间，给分压电阻网络足够的稳定时间。 */
    config.SamplingTime = ADC_SAMPLETIME_84CYCLES;
    if (HAL_ADC_ConfigChannel(&hadc1, &config) != HAL_OK) {
        return;
    }
    if (HAL_ADC_Start(&hadc1) != HAL_OK) {
        return;
    }
    if (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK) {
        *raw = HAL_ADC_GetValue(&hadc1);
    }
    (void)HAL_ADC_Stop(&hadc1);
}

static void read_scaled(ChargerAdcChannel channel, uint32_t multiplier, float *voltage_v)
{
    if (voltage_v == NULL) {
        return;
    }

    uint32_t raw;

    if (adc_dma_ready != 0) {
        raw = charger_adc_dma_buf[channel];
    } else {
        /* DMA 不可用时退回单次轮询，保证充电控制仍然可工作。 */
        ChargerAdc_ReadRaw(channel, &raw);
    }
    /* 先将 ADC 数值换算为引脚电压，再还原分压倍率得到实际伏特值。 */
    *voltage_v = ((float)raw * CHARGER_ADC_VREF_V * (float)multiplier) / 4095.0f;
}

void ChargerAdc_ReadDartV(uint8_t index, float *voltage_v)
{
    if (index < 4) {
        read_scaled((ChargerAdcChannel)index, CHARGER_DART_DIVIDER_GAIN, voltage_v);
    } else if (voltage_v != NULL) {
        *voltage_v = 0.0f;
    }
}

void ChargerAdc_ReadVbusV(float *voltage_v)
{
    read_scaled(CHARGER_ADC_VBUS, CHARGER_BUS_DIVIDER_GAIN, voltage_v);
}

void ChargerAdc_Read5vV(float *voltage_v)
{
    read_scaled(CHARGER_ADC_5V, CHARGER_BUS_DIVIDER_GAIN, voltage_v);
}
