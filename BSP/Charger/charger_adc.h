#ifndef CHARGER_ADC_H
#define CHARGER_ADC_H

#include "adc.h"

extern volatile uint16_t charger_adc_dma_buf[6];

/* 启动 ADC 循环 DMA。返回 0 表示成功，返回 1 表示失败。 */
uint8_t ChargerAdc_Start(void);


#ifndef CHARGER_ADC_VREF_V
#define CHARGER_ADC_VREF_V 3.3f
#endif

/* 分压倍率 = (R_TOP + R_BOTTOM) / R_BOTTOM。飞镖输入使用 10k/10k，
 * VBUS 和 5V 输入使用 100k/10k。 */
#ifndef CHARGER_DART_DIVIDER_GAIN
#define CHARGER_DART_DIVIDER_GAIN 2
#endif
#ifndef CHARGER_BUS_DIVIDER_GAIN
#define CHARGER_BUS_DIVIDER_GAIN 11
#endif

typedef enum {
    /* 此顺序必须与 charger_adc.c 中的 ADC 输入顺序保持一致。 */
    CHARGER_ADC_DART1 = 0,
    CHARGER_ADC_DART2,
    CHARGER_ADC_DART3,
    CHARGER_ADC_DART4,
    CHARGER_ADC_VBUS,
    CHARGER_ADC_5V
} ChargerAdcChannel;

void ChargerAdc_ReadRaw(ChargerAdcChannel channel, uint32_t *raw);
void ChargerAdc_ReadDartV(uint8_t index, float *voltage_v);
void ChargerAdc_ReadVbusV(float *voltage_v);
void ChargerAdc_Read5vV(float *voltage_v);

#endif
