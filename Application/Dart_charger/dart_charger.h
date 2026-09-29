#ifndef DART_CHARGER_H
#define DART_CHARGER_H

#include "main.h"

/* 充电策略阈值，电压单位均为伏特。 */
#define DART_COUNT          4
#define VBUS_PRESENT_V      20.0f
#define DETECT_DELAY_MS     1000
#define DART_ZERO_V         0.05f
#define CHARGE_TASK_PERIOD_MS 10
#define DART_ZERO_CONFIRM_MS 500
#define DART_ZERO_CONFIRM_COUNT \
    (DART_ZERO_CONFIRM_MS / CHARGE_TASK_PERIOD_MS)

typedef struct {
    uint8_t connected;       /* DECT 为低电平，表示飞镖已经接入 */
    uint8_t charging;        /* 当前是否处于充电状态 */
    uint8_t mos_enabled;     /* 充电 MOS 是否打开 */
    uint8_t en_enabled;      /* 飞镖 EN 开关是否打开 */
    uint8_t charge_fault;    /* 充电时电压为零，表示充电异常 */
    float voltage_v;         /* 最近一次采集到的飞镖电池电压 */
    uint32_t detect_tick;    /* 首次检测到飞镖时的系统 tick */
    uint16_t zero_voltage_count; /* 连续低电压采样次数 */
    float accel_threshold;
    float pid_kp;
    float pid_ki;
    float pid_kd;
} Dart;

extern Dart Darts[DART_COUNT];

void DartCharger_Init(void);
void DartCharger_Update(void);
uint8_t DartCharger_SelectUart(uint8_t dart_id);

#endif
