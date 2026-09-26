#include "charger_ui_para.h"
#include "main.h"
#include "usart.h"
#include <math.h>

/* 参数编辑摇杆阈值。 */
#define PID_EDIT_LOW (-400)          /* CH2 低于此值时减少参数。 */
#define PID_EDIT_HIGH 400            /* CH2 高于此值时增加参数。 */
#define PID_DIGIT_LOW (-400)         /* CH1 向下拨动，选择上一个数字位。 */
#define PID_DIGIT_HIGH 400           /* CH1 向上拨动，选择下一个数字位。 */
#define PID_DIGIT_COUNT 3            /* 个位、十分位、百分位。 */
#define PID_SEND_SWITCH SWITCH_DOWN  /* SWB 向下沿触发确认发送。 */

/* Kp、Ki、Kd、accel_threshold 的编辑范围和单次步进。 */
#define PID_KP_MIN 0.0f
#define PID_KP_MAX 20.0f
#define PID_KP_STEP 0.1f
#define PID_KI_MIN 0.0f
#define PID_KI_MAX 20.0f
#define PID_KI_STEP 0.1f
#define PID_KD_MIN 0.0f
#define PID_KD_MAX 20.0f
#define PID_KD_STEP 0.1f
#define PID_ACCEL_MIN 0.0f
#define PID_ACCEL_MAX 20.0f
#define PID_ACCEL_STEP 0.1f

/* USART3 协议常量：08 | CMD | ADD | Kp | Ki | Kd | Accel | XOR | 80。 */
#define PID_FRAME_HEAD 0x08
#define PID_FRAME_TAIL 0x80
#define PID_CMD_SET_PARAMS 0x01
#define PID_FRAME_SIZE 13
#define PID_XOR_OFFSET 1
#define PID_XOR_LENGTH 10
#define PID_VALUE_SCALE 100.0f
#define PID_VALUE_MIN -327.68f
#define PID_VALUE_MAX 327.67f
#define PID_UART_TIMEOUT_MS 20

static float *UiPidEditor_Current(UiPidEditor *editor)
{
    if (editor->parameter == UI_PID_KI) return &editor->draft.ki;
    if (editor->parameter == UI_PID_KD) return &editor->draft.kd;
    if (editor->parameter == UI_PID_ACCEL_THRESHOLD) {
        return &editor->draft.accel_threshold;
    }
    return &editor->draft.kp;
}

static void UiPidEditor_Limits(UiPidParameter parameter, float *minimum,
                               float *maximum, float *step)
{
    if (parameter == UI_PID_KI) {
        *minimum = PID_KI_MIN;
        *maximum = PID_KI_MAX;
        *step = PID_KI_STEP;
    } else if (parameter == UI_PID_KD) {
        *minimum = PID_KD_MIN;
        *maximum = PID_KD_MAX;
        *step = PID_KD_STEP;
    } else if (parameter == UI_PID_ACCEL_THRESHOLD) {
        *minimum = PID_ACCEL_MIN;
        *maximum = PID_ACCEL_MAX;
        *step = PID_ACCEL_STEP;
    } else {
        *minimum = PID_KP_MIN;
        *maximum = PID_KP_MAX;
        *step = PID_KP_STEP;
    }
}

void UiPidEditor_Init(UiPidEditor *editor)
{
    if (editor == NULL) return;
    editor->draft.kp = 0.0f;
    editor->draft.ki = 0.0f;
    editor->draft.kd = 0.0f;
    editor->draft.accel_threshold = 0.0f;
    editor->dart_id = 0;
    editor->parameter = UI_PID_KP;
    editor->confirm_latched = 0;
    editor->send_seen = 0;
    editor->ch1_zone = 0;
    editor->ch2_zone = 0;
    editor->digit_position = 0;
    editor->dirty = 0;
    editor->result = UI_PID_RESULT_NONE;
}

void UiPidEditor_Begin(UiPidEditor *editor, uint8_t dart_id, const Dart *dart)
{
    if (editor == NULL || dart == NULL || dart_id >= DART_COUNT) return;
    editor->draft.kp = dart->pid_kp;
    editor->draft.ki = dart->pid_ki;
    editor->draft.kd = dart->pid_kd;
    editor->draft.accel_threshold = dart->accel_threshold;
    editor->dart_id = dart_id;
    editor->parameter = UI_PID_KP;
    editor->confirm_latched = 0;
    editor->send_seen = 0;
    editor->ch1_zone = 0;
    editor->ch2_zone = 0;
    editor->digit_position = 0;
    editor->dirty = 0;
    editor->result = UI_PID_RESULT_NONE;
}

void UiPidEditor_Update(UiPidEditor *editor, const FSi6_RC_t *rc)
{
    float minimum;
    float maximum;
    float step;
    float *value;
    int8_t zone = 0;

    if (editor == NULL || rc == NULL) return;
    /* CH1 依次选择个位、十分位、百分位，只在越过阈值时切换。 */
    if (rc->ch1 > PID_DIGIT_HIGH) zone = 1;
    else if (rc->ch1 < PID_DIGIT_LOW) zone = -1;
    else zone = 0;
    if (zone != 0 && editor->ch1_zone == 0) {
        if (zone > 0) {
            editor->digit_position =
                (editor->digit_position + 1) % PID_DIGIT_COUNT;
        } else {
            editor->digit_position = editor->digit_position == 0 ?
                                     PID_DIGIT_COUNT - 1 :
                                     editor->digit_position - 1;
        }
    }
    editor->ch1_zone = zone;

    /* CH2 上下拨动一次只调整一个步进。 */
    if (rc->ch2 > PID_EDIT_HIGH) zone = 1;
    else if (rc->ch2 < PID_EDIT_LOW) zone = -1;
    else zone = 0;
    UiPidEditor_Limits(editor->parameter, &minimum, &maximum, &step);
    value = UiPidEditor_Current(editor);
    if (zone != 0 && editor->ch2_zone == 0) {
        float digit_step;

        if (editor->digit_position == 0) digit_step = step * 10.0f;
        else if (editor->digit_position == 1) digit_step = step;
        else digit_step = step * 0.1f;
        if (zone > 0) *value += digit_step;
        else *value -= digit_step;
        if (*value < minimum) *value = minimum;
        if (*value > maximum) *value = maximum;
        editor->dirty = 1;
    }
    editor->ch2_zone = zone;

    /* SWB 向下只产生一次发送请求，实际发送仍在确认函数中完成。 */
    if (rc->SWB == PID_SEND_SWITCH) {
        if (editor->send_seen == 0) editor->confirm_latched = 1;
        editor->send_seen = 1;
    } else {
        editor->send_seen = 0;
    }
}

void UiPidEditor_SelectPrevious(UiPidEditor *editor)
{
    if (editor == NULL) return;
    editor->parameter = editor->parameter == UI_PID_KP ?
                        UI_PID_ACCEL_THRESHOLD :
                        (UiPidParameter)(editor->parameter - 1);
}

void UiPidEditor_SelectNext(UiPidEditor *editor)
{
    if (editor == NULL) return;
    editor->parameter = (UiPidParameter)((editor->parameter + 1) %
                                          UI_PID_PARAMETER_COUNT);
}

uint8_t UiPidEditor_Commit(UiPidEditor *editor, Dart *dart)
{
    if (editor == NULL || dart == NULL || editor->confirm_latched == 0 ||
        editor->dirty == 0) return 0;
    if (Pid_SendParams(editor->dart_id, &editor->draft) != 0) {
        editor->result = UI_PID_RESULT_FAILED;
        editor->confirm_latched = 0;
        return 0;
    }
    dart->pid_kp = editor->draft.kp;
    dart->pid_ki = editor->draft.ki;
    dart->pid_kd = editor->draft.kd;
    dart->accel_threshold = editor->draft.accel_threshold;
    editor->dirty = 0;
    editor->result = UI_PID_RESULT_SENT;
    editor->confirm_latched = 0;
    return 1;
}

const char *UiPidEditor_Name(UiPidParameter parameter)
{
    if (parameter == UI_PID_KI) return "Ki";
    if (parameter == UI_PID_KD) return "Kd";
    if (parameter == UI_PID_ACCEL_THRESHOLD) return "AT";
    return "Kp";
}

float UiPidEditor_Value(const UiPidEditor *editor)
{
    if (editor == NULL) return NAN;
    if (editor->parameter == UI_PID_KI) return editor->draft.ki;
    if (editor->parameter == UI_PID_KD) return editor->draft.kd;
    if (editor->parameter == UI_PID_ACCEL_THRESHOLD) {
        return editor->draft.accel_threshold;
    }
    return editor->draft.kp;
}

static uint16_t Pid_EncodeValue(float value)
{
    int32_t scaled;

    if (!isfinite(value)) value = 0.0f;
    if (value < PID_VALUE_MIN) value = PID_VALUE_MIN;
    if (value > PID_VALUE_MAX) value = PID_VALUE_MAX;
    scaled = (int32_t)(value * PID_VALUE_SCALE +
                       (value >= 0.0f ? 0.5f : -0.5f));
    return (uint16_t)(int16_t)scaled;
}

static uint8_t Pid_Xor(const uint8_t *data, uint16_t length)
{
    uint8_t crc = 0;
    uint16_t i;

    for (i = 0; i < length; ++i) crc ^= data[i];
    return crc;
}

uint16_t Pid_PackParams(uint8_t dart_id, const UiPidParams *params,
                        uint8_t *frame, uint16_t capacity)
{
    uint16_t kp;
    uint16_t ki;
    uint16_t kd;
    uint16_t accel;

    if (params == NULL || frame == NULL || capacity < PID_FRAME_SIZE ||
        dart_id >= DART_COUNT) return 0;
    kp = Pid_EncodeValue(params->kp);
    ki = Pid_EncodeValue(params->ki);
    kd = Pid_EncodeValue(params->kd);
    accel = Pid_EncodeValue(params->accel_threshold);
    frame[0] = PID_FRAME_HEAD;
    frame[1] = PID_CMD_SET_PARAMS;
    frame[2] = dart_id;
    frame[3] = (uint8_t)(kp >> 8);
    frame[4] = (uint8_t)kp;
    frame[5] = (uint8_t)(ki >> 8);
    frame[6] = (uint8_t)ki;
    frame[7] = (uint8_t)(kd >> 8);
    frame[8] = (uint8_t)kd;
    frame[9] = (uint8_t)(accel >> 8);
    frame[10] = (uint8_t)accel;
    frame[11] = Pid_Xor(&frame[PID_XOR_OFFSET], PID_XOR_LENGTH);
    frame[12] = PID_FRAME_TAIL;
    return PID_FRAME_SIZE;
}

uint8_t Dart_SetAddress(uint8_t dart_id)
{
    GPIO_PinState add0;
    GPIO_PinState add1;

    if (dart_id >= DART_COUNT) return 1;
    /* ADD0 为低位，ADD1 为高位：Dart1=00、Dart2=01、Dart3=10、Dart4=11。 */
    add0 = (dart_id & 1) != 0 ? GPIO_PIN_SET : GPIO_PIN_RESET;
    add1 = (dart_id & 2) != 0 ? GPIO_PIN_SET : GPIO_PIN_RESET;
    HAL_GPIO_WritePin(ADD0_GPIO_Port, ADD0_Pin, add0);
    HAL_GPIO_WritePin(ADD1_GPIO_Port, ADD1_Pin, add1);
    return 0;
}

uint8_t Pid_SendParams(uint8_t dart_id, const UiPidParams *params)
{
    uint8_t frame[PID_FRAME_SIZE];
    uint16_t length;

    if (Dart_SetAddress(dart_id) != 0) return 1;
    length = Pid_PackParams(dart_id, params, frame, sizeof(frame));
    if (length == 0) return 1;
    return HAL_UART_Transmit(&huart3, frame, length, PID_UART_TIMEOUT_MS) == HAL_OK ? 0 : 1;
}
