#include "charger_ui_para.h"
#include "main.h"
#include "usart.h"
#include <math.h>
#include <string.h>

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

/* USART3 收发格式：08 | CMD | Kp | Ki | Kd | Accel | 80。
 * 收发均无校验字节；参数仍为放大 100 倍的有符号双字节大端数。
 */
#define PID_FRAME_HEAD 0x08
#define PID_FRAME_TAIL 0x80
#define PID_CMD_SET_PARAMS 0x01       /* 写入参数命令。 */
#define PID_CMD_READ_PARAMS 0x02      /* 读取参数命令。 */
#define PID_TX_FRAME_SIZE 11          /* 发送帧长度，不包含地址和校验字节。 */
#define PID_RX_FRAME_SIZE 11          /* 接收帧长度，不包含地址和校验字节。 */
#define PID_VALUE_SCALE 100.0f        /* 浮点参数转定点整数的倍率。 */
#define PID_VALUE_MIN -327.68f        /* 协议定点数的最小可表示值。 */
#define PID_VALUE_MAX 327.67f         /* 协议定点数的最大可表示值。 */
#define PID_UART_TIMEOUT_MS 20        /* 单次 UART 发送超时时间。 */
#define PID_RESPONSE_TIMEOUT_MS 120   /* 等待飞镖应答的超时时间。 */
#define PID_MAX_RETRY 2               /* 单次操作的最大重试次数。 */

typedef struct {
    volatile uint8_t frame_ready;
    volatile uint8_t rx_byte;
    uint8_t frame[PID_RX_FRAME_SIZE];
    uint8_t assembling[PID_RX_FRAME_SIZE];
    uint8_t assembling_length;
    UiParaState state;
    uint8_t dart_id;
    uint8_t retry_count;
    uint32_t deadline;
    UiPidParams expected;
    UiPidParams latest;
    uint8_t latest_valid;
} UiParaContext;

static UiParaContext ui_para;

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
    editor->locked = 0;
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
    editor->locked = 0;
    editor->result = UI_PID_RESULT_NONE;
}

void UiPidEditor_Lock(UiPidEditor *editor)
{
    if (editor == NULL) return;
    editor->locked = 1;
    editor->ch1_zone = 0;
    editor->ch2_zone = 0;
    editor->confirm_latched = 0;
    editor->send_seen = 0;
}

void UiPidEditor_Sync(UiPidEditor *editor, const UiPidParams *params,
                      UiPidResult result)
{
    if (editor == NULL || params == NULL) return;
    editor->draft = *params;
    editor->dirty = 0;
    editor->confirm_latched = 0;
    editor->send_seen = 0;
    editor->ch1_zone = 0;
    editor->ch2_zone = 0;
    editor->locked = 0;
    editor->result = result;
}

void UiPidEditor_Update(UiPidEditor *editor, const FSi6_RC_t *rc)
{
    float minimum;
    float maximum;
    float step;
    float *value;
    int8_t zone = 0;

    if (editor == NULL || rc == NULL) return;
    if (rc->SWD == SWITCH_DOWN) {
        UiPidEditor_Lock(editor);
        return;
    }
    editor->locked = 0;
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
    (void)dart;
    if (editor == NULL || dart == NULL || editor->confirm_latched == 0 ||
        editor->dirty == 0 || editor->locked != 0) return 0;
    if (UiPara_StartWrite(editor->dart_id, &editor->draft) != 0) {
        editor->result = UI_PID_RESULT_FAILED;
        editor->confirm_latched = 0;
        return 0;
    }
    editor->result = UI_PID_RESULT_NONE;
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

static uint16_t Pid_PackFrame(uint8_t command, uint8_t dart_id,
                              const UiPidParams *params,
                              uint8_t *frame, uint16_t capacity)
{
    uint16_t kp;
    uint16_t ki;
    uint16_t kd;
    uint16_t accel;

    if (params == NULL || frame == NULL || capacity < PID_TX_FRAME_SIZE ||
        dart_id >= DART_COUNT) return 0;
    kp = Pid_EncodeValue(params->kp);
    ki = Pid_EncodeValue(params->ki);
    kd = Pid_EncodeValue(params->kd);
    accel = Pid_EncodeValue(params->accel_threshold);
    frame[0] = PID_FRAME_HEAD;
    frame[1] = command;
    frame[2] = (uint8_t)(kp >> 8);
    frame[3] = (uint8_t)kp;
    frame[4] = (uint8_t)(ki >> 8);
    frame[5] = (uint8_t)ki;
    frame[6] = (uint8_t)(kd >> 8);
    frame[7] = (uint8_t)kd;
    frame[8] = (uint8_t)(accel >> 8);
    frame[9] = (uint8_t)accel;
    frame[10] = PID_FRAME_TAIL;
    return PID_TX_FRAME_SIZE;
}

uint16_t Pid_PackParams(uint8_t dart_id, const UiPidParams *params,
                        uint8_t *frame, uint16_t capacity)
{
    return Pid_PackFrame(PID_CMD_SET_PARAMS, dart_id, params,
                         frame, capacity);
}

uint8_t Dart_SetAddress(uint8_t dart_id)
{
    return DartCharger_SelectUart(dart_id);
}

uint8_t Pid_SendParams(uint8_t dart_id, const UiPidParams *params)
{
    uint8_t frame[PID_TX_FRAME_SIZE];
    uint16_t length;

    if (Dart_SetAddress(dart_id) != 0) return 1;
    length = Pid_PackParams(dart_id, params, frame, sizeof(frame));
    if (length == 0) return 1;
    return HAL_UART_Transmit(&huart3, frame, length, PID_UART_TIMEOUT_MS) == HAL_OK ? 0 : 1;
}

static uint8_t Pid_SendRead(uint8_t dart_id)
{
    uint8_t frame[PID_TX_FRAME_SIZE];
    UiPidParams empty = {0.0f, 0.0f, 0.0f, 0.0f};
    uint16_t length;

    if (Dart_SetAddress(dart_id) != 0) return 1;
    length = Pid_PackFrame(PID_CMD_READ_PARAMS, dart_id, &empty,
                           frame, sizeof(frame));
    if (length == 0) return 1;
    return HAL_UART_Transmit(&huart3, frame, length, PID_UART_TIMEOUT_MS) == HAL_OK ? 0 : 1;
}

static int32_t Pid_Quantize(float value)
{
    return (int32_t)(Pid_EncodeValue(value));
}

static float Pid_DecodeValue(uint8_t high, uint8_t low)
{
    int16_t scaled = (int16_t)(((uint16_t)high << 8) | low);
    return (float)scaled / PID_VALUE_SCALE;
}

static void Pid_DecodeFrame(const uint8_t *frame, UiPidParams *params)
{
    if (frame == NULL || params == NULL) return;
    params->kp = Pid_DecodeValue(frame[2], frame[3]);
    params->ki = Pid_DecodeValue(frame[4], frame[5]);
    params->kd = Pid_DecodeValue(frame[6], frame[7]);
    params->accel_threshold = Pid_DecodeValue(frame[8], frame[9]);
}

static uint8_t Pid_ParamsEqual(const UiPidParams *left,
                               const UiPidParams *right)
{
    if (left == NULL || right == NULL) return 0;
    return Pid_Quantize(left->kp) == Pid_Quantize(right->kp) &&
           Pid_Quantize(left->ki) == Pid_Quantize(right->ki) &&
           Pid_Quantize(left->kd) == Pid_Quantize(right->kd) &&
           Pid_Quantize(left->accel_threshold) ==
           Pid_Quantize(right->accel_threshold);
}

static uint8_t UiPara_FrameValid(const uint8_t *frame)
{
    if (frame == NULL || frame[0] != PID_FRAME_HEAD ||
        frame[PID_RX_FRAME_SIZE - 1] != PID_FRAME_TAIL) return 0;
    return 1;
}

static void UiPara_RxByte(uint8_t byte)
{
    if (ui_para.assembling_length == 0) {
        if (byte != PID_FRAME_HEAD) return;
    }
    if (ui_para.assembling_length < PID_RX_FRAME_SIZE) {
        ui_para.assembling[ui_para.assembling_length++] = byte;
    }
    if (ui_para.assembling_length == PID_RX_FRAME_SIZE) {
        if (UiPara_FrameValid(ui_para.assembling) != 0) {
            memcpy((void *)ui_para.frame, ui_para.assembling, PID_RX_FRAME_SIZE);
            ui_para.frame_ready = 1;
        }
        ui_para.assembling_length = 0;
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart3) return;
    UiPara_RxByte(ui_para.rx_byte);
    (void)HAL_UART_Receive_IT(&huart3, (uint8_t *)&ui_para.rx_byte, 1);
}

void UiPara_UartRestartReceive(void)
{
    ui_para.assembling_length = 0;
    (void)HAL_UART_Receive_IT(&huart3, (uint8_t *)&ui_para.rx_byte, 1);
}

void UiPara_Init(void)
{
    memset(&ui_para, 0, sizeof(ui_para));
    ui_para.dart_id = DART_COUNT;
    ui_para.state = UI_PARA_IDLE;
    UiPara_UartRestartReceive();
}

UiParaState UiPara_GetState(void)
{
    return ui_para.state;
}

uint8_t UiPara_GetDart(void)
{
    return ui_para.dart_id;
}

const char *UiPara_StateText(UiParaState state)
{
    switch (state) {
    case UI_PARA_READING:   return "READ";
    case UI_PARA_READY:     return "OK";
    case UI_PARA_WRITING:   return "WR";
    case UI_PARA_VERIFYING: return "VER";
    case UI_PARA_ERROR:     return "FAIL";
    case UI_PARA_IDLE:
    default:                return "-";
    }
}

static void UiPara_SetDeadline(void)
{
    ui_para.deadline = HAL_GetTick() + PID_RESPONSE_TIMEOUT_MS;
}

uint8_t UiPara_RequestRead(uint8_t dart_id)
{
    if (dart_id >= DART_COUNT) return 1;
    ui_para.frame_ready = 0;
    ui_para.assembling_length = 0;
    if (Pid_SendRead(dart_id) != 0) {
        ui_para.state = UI_PARA_ERROR;
        ui_para.dart_id = dart_id;
        return 1;
    }
    ui_para.dart_id = dart_id;
    ui_para.retry_count = 0;
    ui_para.latest_valid = 0;
    ui_para.state = UI_PARA_READING;
    UiPara_SetDeadline();
    return 0;
}

uint8_t UiPara_StartWrite(uint8_t dart_id, const UiPidParams *params)
{
    if (dart_id >= DART_COUNT || params == NULL ||
        ui_para.state != UI_PARA_READY || ui_para.dart_id != dart_id) return 1;
    ui_para.frame_ready = 0;
    ui_para.assembling_length = 0;
    if (Pid_SendParams(dart_id, params) != 0) {
        ui_para.state = UI_PARA_ERROR;
        return 1;
    }
    ui_para.expected = *params;
    ui_para.retry_count = 0;
    ui_para.state = UI_PARA_WRITING;
    UiPara_SetDeadline();
    return 0;
}

uint8_t UiPara_TakeParams(uint8_t dart_id, UiPidParams *params)
{
    if (params == NULL || ui_para.latest_valid == 0 ||
        ui_para.dart_id != dart_id) return 0;
    *params = ui_para.latest;
    ui_para.latest_valid = 0;
    return 1;
}

static void UiPara_HandleFrame(void)
{
    uint8_t command;
    UiPidParams received;

    if (ui_para.frame_ready == 0) return;
    ui_para.frame_ready = 0;
    /* 应答归属当前通信目标，帧内不再携带飞镖地址。 */
    command = ui_para.frame[1];
    Pid_DecodeFrame(ui_para.frame, &received);
    if (ui_para.state == UI_PARA_READING && command == PID_CMD_READ_PARAMS) {
        ui_para.latest = received;
        ui_para.latest_valid = 1;
        ui_para.state = UI_PARA_READY;
    } else if (ui_para.state == UI_PARA_WRITING &&
               command == PID_CMD_SET_PARAMS) {
        ui_para.state = UI_PARA_VERIFYING;
        ui_para.retry_count = 0;
        if (Pid_SendRead(ui_para.dart_id) != 0) {
            ui_para.state = UI_PARA_ERROR;
        } else {
            UiPara_SetDeadline();
        }
    } else if (ui_para.state == UI_PARA_VERIFYING &&
               command == PID_CMD_READ_PARAMS) {
        if (Pid_ParamsEqual(&received, &ui_para.expected) != 0) {
            ui_para.latest = received;
            ui_para.latest_valid = 1;
            ui_para.state = UI_PARA_READY;
        } else {
            ui_para.state = UI_PARA_ERROR;
        }
    }
}

static void UiPara_RetryOrFail(void)
{
    uint8_t result = 1;

    if (ui_para.retry_count >= PID_MAX_RETRY) {
        ui_para.state = UI_PARA_ERROR;
        return;
    }
    ++ui_para.retry_count;
    if (ui_para.state == UI_PARA_READING) {
        result = Pid_SendRead(ui_para.dart_id);
    } else if (ui_para.state == UI_PARA_WRITING) {
        result = Pid_SendParams(ui_para.dart_id, &ui_para.expected);
    } else if (ui_para.state == UI_PARA_VERIFYING) {
        result = Pid_SendRead(ui_para.dart_id);
    }
    if (result != 0) ui_para.state = UI_PARA_ERROR;
    else UiPara_SetDeadline();
}

void UiPara_Process(void)
{
    UiPara_HandleFrame();
    if ((ui_para.state == UI_PARA_READING ||
         ui_para.state == UI_PARA_WRITING ||
         ui_para.state == UI_PARA_VERIFYING) &&
        (int32_t)(HAL_GetTick() - ui_para.deadline) >= 0) {
        UiPara_RetryOrFail();
    }
}
