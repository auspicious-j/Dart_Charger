#ifndef CHARGER_UI_PARA_H
#define CHARGER_UI_PARA_H

#include "USER_RC.h"
#include "dart_charger.h"
#include "User_B2B.h"
#include <stdint.h>

typedef enum {
    UI_PID_KP = 0,
    UI_PID_KI,
    UI_PID_KD,
    UI_PID_ACCEL_THRESHOLD,
    UI_PID_PARAMETER_COUNT
} UiPidParameter;

typedef struct {
    Dart_Para_t draft;
    uint8_t dart_id;
    UiPidParameter parameter;
    uint8_t confirm_latched;
    uint8_t send_seen;
    int8_t ch1_zone;
    int8_t ch2_zone;
    uint8_t digit_position;
    uint8_t dirty;
    uint8_t locked;
} UiPidEditor;

void UiPidEditor_Init(UiPidEditor *editor);
void UiPidEditor_Begin(UiPidEditor *editor, uint8_t dart_id, const Dart *dart);
void UiPidEditor_Update(UiPidEditor *editor, const FSi6_RC_t *rc);
void UiPidEditor_SelectPrevious(UiPidEditor *editor);
void UiPidEditor_SelectNext(UiPidEditor *editor);
uint8_t UiPidEditor_Commit(UiPidEditor *editor, Dart *dart);
const char *UiPidEditor_Name(UiPidParameter parameter);

/* 编辑器状态同步和安全锁接口。 */
void UiPidEditor_Lock(UiPidEditor *editor);
void UiPidEditor_Sync(UiPidEditor *editor, const Dart_Para_t *params);

#endif
