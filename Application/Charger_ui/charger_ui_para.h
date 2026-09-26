#ifndef CHARGER_UI_PARA_H
#define CHARGER_UI_PARA_H

#include "USER_RC.h"
#include "dart_charger.h"
#include <stdint.h>

typedef struct {
    float kp;
    float ki;
    float kd;
    float accel_threshold;
} UiPidParams;

typedef enum {
    UI_PID_KP = 0,
    UI_PID_KI,
    UI_PID_KD,
    UI_PID_ACCEL_THRESHOLD,
    UI_PID_PARAMETER_COUNT
} UiPidParameter;

typedef enum {
    UI_PID_RESULT_NONE = 0,
    UI_PID_RESULT_SENT,
    UI_PID_RESULT_FAILED
} UiPidResult;

typedef struct {
    UiPidParams draft;
    uint8_t dart_id;
    UiPidParameter parameter;
    uint8_t confirm_latched;
    uint8_t send_seen;
    int8_t ch1_zone;
    int8_t ch2_zone;
    uint8_t digit_position;
    uint8_t dirty;
    UiPidResult result;
} UiPidEditor;

void UiPidEditor_Init(UiPidEditor *editor);
void UiPidEditor_Begin(UiPidEditor *editor, uint8_t dart_id, const Dart *dart);
void UiPidEditor_Update(UiPidEditor *editor, const FSi6_RC_t *rc);
void UiPidEditor_SelectPrevious(UiPidEditor *editor);
void UiPidEditor_SelectNext(UiPidEditor *editor);
uint8_t UiPidEditor_Commit(UiPidEditor *editor, Dart *dart);
const char *UiPidEditor_Name(UiPidParameter parameter);
float UiPidEditor_Value(const UiPidEditor *editor);

/* 根据飞镖编号设置 ADD0/ADD1 硬件地址。 */
uint8_t Dart_SetAddress(uint8_t dart_id);

/* 设置 ADD0/ADD1，并打包、发送 PID 与加速度阈值参数帧。 */
uint8_t Pid_SendParams(uint8_t dart_id, const UiPidParams *params);
uint16_t Pid_PackParams(uint8_t dart_id, const UiPidParams *params,
                        uint8_t *frame, uint16_t capacity);

#endif
