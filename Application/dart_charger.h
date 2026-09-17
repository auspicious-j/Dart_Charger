#ifndef DART_CHARGER_H
#define DART_CHARGER_H

#include "main.h"

/* 充电策略阈值，电压单位均为伏特。 */
#define DART_COUNT          4
#define DART_PRESENT_V      1.0f
#define DART_FULL_V         4.15f
#define VBUS_PRESENT_V      20.0f
#define DETECT_DELAY_MS     1000

typedef struct {
    uint8_t connected;       /* 电池电压高于接入判定阈值 1为已接入 */
    uint8_t charging;        /* 当前是否处于充电状态 */
    uint8_t mos_enabled;     /* 充电 MOS 是否打开 */
    uint8_t en_enabled;      /* 飞镖 EN 开关是否打开 */
    uint8_t full;            /* 电池达到 4.15 V，停止充电 */
    float voltage_v;         /* 最近一次采集到的飞镖电池电压 */
    uint32_t detect_tick;    /* 首次检测到飞镖时的系统 tick */
    float accel_threshold;
    float pid_kp;
    float pid_ki;
    float pid_kd;
} Dart;

extern Dart Darts[DART_COUNT];

void DartCharger_Init(void);
void DartCharger_Update(void);

#endif
