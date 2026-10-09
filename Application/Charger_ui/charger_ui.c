#include "charger_ui.h"
#include "charger_ui_navigation.h"
#include "dart_charger.h"
#include "USER_RC.h"
#include "driver_ssd1309_basic.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define UI_LINE_COUNT     5    /* OLED 一帧显示的行数。 */
#define UI_LINE_LENGTH    22   /* 每行字符缓冲区长度，包含结尾的 '\0'。 */
#define UI_LINE_HEIGHT    12   /* 12 号字体对应的行间距，单位为像素。 */
#define UI_REFRESH_PERIOD 100  /* UI 任务轮询周期，单位为毫秒。 */
#define UI_PID_BLINK_PERIOD 400 /* 当前编辑位闪烁周期，单位为毫秒。 */

/* UI 内部的数据模型、状态模型和显示帧模型。 */
typedef enum {
    UI_DART_NONE = 0,
    UI_DART_CHARGING,
    UI_DART_ERROR
} UiDartState;

typedef struct {
    Dart darts[DART_COUNT];
    FSi6_RC_t rc;
    B2B_Status communication;
} ChargerUiData;

typedef struct {
    char lines[UI_LINE_COUNT][UI_LINE_LENGTH];
} UiFrame;

UiFrame ui_frame;
static UiFrame last_frame;
static UiState ui_state;
static uint8_t have_last_frame;
static uint8_t swd_was_down;

static UiDartState Ui_GetDartState(const Dart *dart)
{
    if (dart->connected == 0) return UI_DART_NONE;
    if (dart->charge_fault != 0) return UI_DART_ERROR;
    return UI_DART_CHARGING;
}

static const char *Ui_DartStateText(UiDartState state)
{
    switch (state) {
    case UI_DART_CHARGING: return "CHG";
    case UI_DART_ERROR:    return "ERR";
    case UI_DART_NONE:
    default:               return "NONE";
    }
}

/* 通信状态的显示文本属于 UI，通信模块只提供状态枚举。 */
static const char *Ui_CommunicationText(B2B_State state)
{
    switch (state) {
    case B2B_READING:   return "READ";
    case B2B_READY:     return "OK";
    case B2B_WRITING:   return "WR";
    case B2B_VERIFYING: return "VER";
    case B2B_ERROR:     return "FAIL";
    case B2B_IDLE:
    default:           return "-";
    }
}

/* 使用定点格式化，避免依赖 printf 的浮点支持。 */
static void Ui_FormatFixed2(char *text, size_t size, float value)
{
    int32_t scaled;
    uint32_t magnitude;

    if (text == NULL || size == 0) return;
    if (!isfinite(value) || value > 999.99f || value < -999.99f) {
        (void)snprintf(text, size, "--");
        return;
    }
    scaled = (int32_t)(value * 100.0f + (value >= 0.0f ? 0.5f : -0.5f));
    magnitude = (uint32_t)(scaled < 0 ? -scaled : scaled);
    (void)snprintf(text, size, "%s%lu.%02lu", scaled < 0 ? "-" : "",
                   (unsigned long)(magnitude / 100),
                   (unsigned long)(magnitude % 100));
}

/* 当闪烁处于隐藏阶段时，将指定数字位替换为空格。 */
static void Ui_HideDigit(char *text, uint8_t digit_position)
{
    char *dot;
    size_t index;

    if (text == NULL || digit_position >= 3) return;
    dot = strchr(text, '.');
    if (dot == NULL || dot == text) return;
    if (digit_position == 0) index = (size_t)(dot - text) - 1;
    else index = (size_t)(dot - text) + digit_position;
    if (text[index] >= '0' && text[index] <= '9') text[index] = ' ';
}

static const char *Ui_DigitText(uint8_t digit_position)
{
    if (digit_position == 0) return "INT";
    if (digit_position == 1) return "TENTH";
    return "HUND";
}

/* 在临界区内只复制共享数据，禁止执行 I2C、格式化和复杂计算。 */
static void Ui_CopyDataSnapshot(ChargerUiData *data)
{
    if (data == NULL) return;
    taskENTER_CRITICAL();
    memcpy(data->darts, Darts, sizeof(data->darts));
    memcpy(&data->rc, &rcInfo_FS_i6, sizeof(data->rc));
    data->communication = B2B_Info;
    B2B_Info.updated = 0;
    taskEXIT_CRITICAL();
}

static void Ui_RenderOverview(const ChargerUiData *data, const UiState *state,
                              UiFrame *frame)
{
    uint8_t i;

    (void)snprintf(frame->lines[0], UI_LINE_LENGTH, "ALL LEFT:UP");
    for (i = 0; i < DART_COUNT; ++i) {
        (void)snprintf(frame->lines[i + 1], UI_LINE_LENGTH,
                       "%c D%u: %s",
                       i == state->selected_dart ? '>' : ' ',
                       (unsigned)(i + 1),
                       Ui_DartStateText(Ui_GetDartState(&data->darts[i])));
    }
}

/* PID 单独占一行，统一处理数值格式化、选中标记与数字位闪烁。 */
static void Ui_RenderParameterLine(char *line, const UiState *state,
                                   UiPidParameter parameter, float value,
                                   uint8_t blink_hide)
{
    char text[12];
    uint8_t selected = state->editor_initialized != 0 &&
                       state->editor.parameter == parameter;

    Ui_FormatFixed2(text, sizeof(text), value);
    if (selected != 0 && blink_hide != 0) {
        Ui_HideDigit(text, state->editor.digit_position);
    }
    (void)snprintf(line, UI_LINE_LENGTH, "%c%s: %s",
                   selected != 0 ? '*' : ' ', UiPidEditor_Name(parameter), text);
}

static void Ui_RenderDetail(const ChargerUiData *data, const UiState *state,
                            UiFrame *frame)
{
    const Dart *dart;
    char value[12];
    char accel[12];
    uint8_t index = state->selected_dart;
    uint8_t blink_hide = 0;

    if (index >= DART_COUNT) index = 0;
    dart = &data->darts[index];
    if (state->editor_initialized != 0 && state->editor.locked == 0 &&
        data->rc.SWD != SWITCH_DOWN &&
        ((HAL_GetTick() / UI_PID_BLINK_PERIOD) % 2) != 0) {
        blink_hide = 1;
    }
    (void)snprintf(frame->lines[0], UI_LINE_LENGTH, "D%u %s %s %s%c%c",
                   (unsigned)(index + 1),
                   Ui_DartStateText(Ui_GetDartState(dart)),
                   state->editor_initialized ? Ui_DigitText(state->editor.digit_position) : "INT",
                   Ui_CommunicationText(data->communication.state),
                   data->rc.SWD == SWITCH_DOWN ? 'L' : ' ',
                   state->editor_initialized && state->editor.dirty ? '*' : ' ');
    Ui_FormatFixed2(value, sizeof(value), dart->voltage_v);
    Ui_FormatFixed2(accel, sizeof(accel),
                    state->editor_initialized ? state->editor.draft.Accel_threshold :
                                                 dart->accel_threshold);
    if (state->editor_initialized && data->rc.SWD != SWITCH_DOWN &&
        state->editor.parameter == UI_PID_ACCEL_THRESHOLD && blink_hide != 0) {
        Ui_HideDigit(accel, state->editor.digit_position);
    }
    (void)snprintf(frame->lines[1], UI_LINE_LENGTH, "V:%.6s %cAT:%.6s", value,
                   state->editor_initialized &&
                   state->editor.parameter == UI_PID_ACCEL_THRESHOLD ? '*' : ' ',
                   accel);
    Ui_RenderParameterLine(frame->lines[2], state, UI_PID_KP,
                           state->editor_initialized ? state->editor.draft.Kp : dart->pid_kp,
                           blink_hide);
    Ui_RenderParameterLine(frame->lines[3], state, UI_PID_KI,
                           state->editor_initialized ? state->editor.draft.Ki : dart->pid_ki,
                           blink_hide);
    Ui_RenderParameterLine(frame->lines[4], state, UI_PID_KD,
                           state->editor_initialized ? state->editor.draft.Kd : dart->pid_kd,
                           blink_hide);
}

static void Ui_RenderPage(const ChargerUiData *data,
                          const UiState *state,
                          UiFrame *frame)
{
    memset(frame, 0, sizeof(*frame));
    if (state->page == UI_PAGE_DETAIL) {
        Ui_RenderDetail(data, state, frame);
    } else {
        Ui_RenderOverview(data, state, frame);
    }
}

/* 比较、绘制和刷新一整帧，只有刷新成功后才提交上一帧缓存。 */
static void Ui_DisplayFrame(const UiFrame *frame)
{
    uint8_t i;

    if (frame == NULL) return;
    if (have_last_frame != 0 &&
        memcmp(&last_frame, frame, sizeof(last_frame)) == 0) {
        return;
    }
    if (ssd1309_basic_clear_no_update() != 0) return;
    for (i = 0; i < UI_LINE_COUNT; ++i) {
        if (ssd1309_basic_string_no_update(
                0, (uint8_t)(i * UI_LINE_HEIGHT),
                (char *)frame->lines[i],
                (uint16_t)strlen(frame->lines[i]), 1,
                SSD1309_FONT_12) != 0) {
            return;
        }
    }
    if (ssd1309_basic_update() != 0) return;
    memcpy(&last_frame, frame, sizeof(last_frame));
    have_last_frame = 1;
}

void ChargerUi_Init(void)
{
    memset(&ui_frame, 0, sizeof(ui_frame));
    memset(&last_frame, 0, sizeof(last_frame));
    have_last_frame = 0;
    swd_was_down = 0;
    UiNavigation_Init(&ui_state);
}

void ChargerUi_Update(void)
{
    ChargerUiData data;
    uint8_t selected;
    uint8_t swd_down;
    UiPage previous_page = ui_state.page;

    Ui_CopyDataSnapshot(&data);
    UiNavigation_Update(&ui_state, &data.rc);
    if (ui_state.selected_dart >= DART_COUNT) ui_state.selected_dart = 0;
    selected = ui_state.selected_dart;
    swd_down = data.rc.SWD == SWITCH_DOWN;
    if (ui_state.page == UI_PAGE_DETAIL) {
        /* 遥控器进入详情或解除锁定时读取一次；失败后重新进入即可重试。 */
        if (previous_page != UI_PAGE_DETAIL || data.communication.dart_id != selected ||
            data.communication.state == B2B_IDLE || (!swd_down && swd_was_down)) {
            if (B2B_Request(selected, B2B_CMD_READ, NULL) == 0) {
                ui_state.editor_initialized = 0;
                data.communication.state = B2B_READING;
                data.communication.dart_id = selected;
                data.communication.updated = 0;
            }
        }

        if (data.communication.state == B2B_READY &&
            data.communication.dart_id == selected) {
            if (!ui_state.editor_initialized && !swd_down) {
                UiPidEditor_Begin(&ui_state.editor, selected, &data.darts[selected]);
                ui_state.editor.send_seen = data.rc.SWB == SWITCH_DOWN;
                ui_state.editor_initialized = 1;
            } else if (ui_state.editor_initialized && data.communication.updated) {
                Dart_Para_t synced = {
                    data.darts[selected].pid_kp,
                    data.darts[selected].pid_ki,
                    data.darts[selected].pid_kd,
                    data.darts[selected].accel_threshold
                };
                UiPidEditor_Sync(&ui_state.editor, &synced);
            }
            if (ui_state.editor_initialized) {
                UiPidEditor_Update(&ui_state.editor, &data.rc);
                if (UiPidEditor_Commit(&ui_state.editor, &data.darts[selected])) {
                    data.communication.state = B2B_WRITING;
                    UiPidEditor_Lock(&ui_state.editor);
                }
            }
        } else {
            /* 通信期间停止编辑和闪烁，持续按住 SWB 不会重复发送。 */
            UiPidEditor_Lock(&ui_state.editor);
            ui_state.editor.send_seen = data.rc.SWB == SWITCH_DOWN;
        }
    } else {
        ui_state.editor_initialized = 0;
    }
    swd_was_down = swd_down;
    Ui_RenderPage(&data, &ui_state, &ui_frame);
    Ui_DisplayFrame(&ui_frame);
}

void OS_OledCallback(void const *argument)
{
    (void)argument;
    ChargerUi_Init();
    for (;;) {
        ChargerUi_Update();
        osDelay(UI_REFRESH_PERIOD);
    }
}
