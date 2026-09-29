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
    taskEXIT_CRITICAL();
}

static void Ui_RenderOverview(const ChargerUiData *data,const UiState *state,UiFrame *frame)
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

static void Ui_RenderDetail(const ChargerUiData *data,const UiState *state,UiFrame *frame)
{
    const Dart *dart;
    char value[12];
    char accel[12];
    uint8_t index = state->selected_dart;
    uint8_t blink_hide = 0;

    if (index >= DART_COUNT) index = 0;
    dart = &data->darts[index];
    if (state->editor_initialized != 0 && data->rc.SWD != SWITCH_DOWN &&
        ((HAL_GetTick() / UI_PID_BLINK_PERIOD) % 2) != 0) {
        blink_hide = 1;
    }
    (void)snprintf(frame->lines[0], UI_LINE_LENGTH, "D%u %s %s-%s R:%s",
                   (unsigned)(index + 1),
                   Ui_DartStateText(Ui_GetDartState(dart)),
                   state->editor_initialized ? UiPidEditor_Name(state->editor.parameter) : "Kp",
                   state->editor_initialized ? Ui_DigitText(state->editor.digit_position) : "INT",
                   data->rc.SWD == SWITCH_DOWN ? "LOCK" :
                   UiPara_StateText(UiPara_GetState()));
    Ui_FormatFixed2(value, sizeof(value), dart->voltage_v);
    Ui_FormatFixed2(accel, sizeof(accel),
                    state->editor_initialized ? state->editor.draft.accel_threshold :
                                                 dart->accel_threshold);
    if (state->editor_initialized && data->rc.SWD != SWITCH_DOWN &&
        state->editor.parameter == UI_PID_ACCEL_THRESHOLD && blink_hide != 0) {
        Ui_HideDigit(accel, state->editor.digit_position);
    }
    (void)snprintf(frame->lines[1], UI_LINE_LENGTH, "V:%.6s %cAT:%.6s", value,
                   state->editor_initialized &&
                   state->editor.parameter == UI_PID_ACCEL_THRESHOLD ? '*' : ' ',
                   accel);
    Ui_FormatFixed2(value, sizeof(value),
                    state->editor_initialized ? state->editor.draft.kp : dart->pid_kp);
    if (state->editor_initialized && data->rc.SWD != SWITCH_DOWN &&
        state->editor.parameter == UI_PID_KP &&
        blink_hide != 0) {
        Ui_HideDigit(value, state->editor.digit_position);
    }
    (void)snprintf(frame->lines[2], UI_LINE_LENGTH, "%cKp: %s",
                   state->editor_initialized && state->editor.parameter == UI_PID_KP ? '*' : ' ', value);
    Ui_FormatFixed2(value, sizeof(value),
                    state->editor_initialized ? state->editor.draft.ki : dart->pid_ki);
    if (state->editor_initialized && data->rc.SWD != SWITCH_DOWN &&
        state->editor.parameter == UI_PID_KI &&
        blink_hide != 0) {
        Ui_HideDigit(value, state->editor.digit_position);
    }
    (void)snprintf(frame->lines[3], UI_LINE_LENGTH, "%cKi: %s",
                   state->editor_initialized && state->editor.parameter == UI_PID_KI ? '*' : ' ', value);
    Ui_FormatFixed2(value, sizeof(value),
                    state->editor_initialized ? state->editor.draft.kd : dart->pid_kd);
    if (state->editor_initialized && data->rc.SWD != SWITCH_DOWN &&
        state->editor.parameter == UI_PID_KD &&
        blink_hide != 0) {
        Ui_HideDigit(value, state->editor.digit_position);
    }
    (void)snprintf(frame->lines[4], UI_LINE_LENGTH, "%cKd: %s",
                   state->editor_initialized && state->editor.parameter == UI_PID_KD ? '*' : ' ', value);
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
    UiPara_Init();
}

void ChargerUi_Update(void)
{
    ChargerUiData data;
    UiPidParams synced;
    uint8_t selected;
    uint8_t had_editor;
    uint8_t had_dirty;
    uint8_t swd_down;

    Ui_CopyDataSnapshot(&data);
    UiNavigation_Update(&ui_state, &data.rc);
    UiPara_Process();
    selected = ui_state.selected_dart;
    swd_down = data.rc.SWD == SWITCH_DOWN;
    if (ui_state.page == UI_PAGE_DETAIL) {
        if (UiPara_GetDart() != selected || UiPara_GetState() == UI_PARA_IDLE ||
            (!swd_down && swd_was_down)) {
            (void)UiPara_RequestRead(selected);
            ui_state.editor_initialized = 0;
        }

        if (UiPara_TakeParams(selected, &synced) != 0) {
            had_editor = ui_state.editor_initialized;
            had_dirty = had_editor != 0 ? ui_state.editor.dirty : 0;
            taskENTER_CRITICAL();
            Darts[selected].pid_kp = synced.kp;
            Darts[selected].pid_ki = synced.ki;
            Darts[selected].pid_kd = synced.kd;
            Darts[selected].accel_threshold = synced.accel_threshold;
            taskEXIT_CRITICAL();
            data.darts[selected].pid_kp = synced.kp;
            data.darts[selected].pid_ki = synced.ki;
            data.darts[selected].pid_kd = synced.kd;
            data.darts[selected].accel_threshold = synced.accel_threshold;
            if (had_editor != 0) {
                UiPidEditor_Sync(&ui_state.editor, &synced,
                                 had_dirty != 0 ? UI_PID_RESULT_SENT :
                                                  UI_PID_RESULT_NONE);
            }
        }

        if (ui_state.editor_initialized == 0 &&
            UiPara_GetState() == UI_PARA_READY && !swd_down) {
            UiPidEditor_Begin(&ui_state.editor, selected, &data.darts[selected]);
            ui_state.editor_initialized = 1;
        }
        if (ui_state.editor_initialized != 0) {
            UiPidEditor_Update(&ui_state.editor, &data.rc);
            (void)UiPidEditor_Commit(&ui_state.editor, &data.darts[selected]);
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
