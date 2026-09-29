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

/* 飞镖参数同步状态。 */
typedef enum {
    UI_PARA_IDLE = 0,
    UI_PARA_READING,
    UI_PARA_READY,
    UI_PARA_WRITING,
    UI_PARA_VERIFYING,
    UI_PARA_ERROR
} UiParaState;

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
    uint8_t locked;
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
/* 打包 11 字节发送帧；dart_id 仅用于编号合法性检查，不写入帧中。 */
uint16_t Pid_PackParams(uint8_t dart_id, const UiPidParams *params,
                        uint8_t *frame, uint16_t capacity);

/* 参数读取、写入和回读校验接口。 */
void UiPara_Init(void);
void UiPara_Process(void);
UiParaState UiPara_GetState(void);
uint8_t UiPara_GetDart(void);
uint8_t UiPara_RequestRead(uint8_t dart_id);
uint8_t UiPara_StartWrite(uint8_t dart_id, const UiPidParams *params);
uint8_t UiPara_TakeParams(uint8_t dart_id, UiPidParams *params);
const char *UiPara_StateText(UiParaState state);
void UiPara_UartRestartReceive(void);

/* 编辑器状态同步和安全锁接口。 */
void UiPidEditor_Lock(UiPidEditor *editor);
void UiPidEditor_Sync(UiPidEditor *editor, const UiPidParams *params,
                      UiPidResult result);

#endif
