#include "charger_ui_para.h"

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

static float *UiPidEditor_Current(UiPidEditor *editor)
{
    if (editor->parameter == UI_PID_KI) return &editor->draft.Ki;
    if (editor->parameter == UI_PID_KD) return &editor->draft.Kd;
    if (editor->parameter == UI_PID_ACCEL_THRESHOLD) {
        return &editor->draft.Accel_threshold;
    }
    return &editor->draft.Kp;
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
    /* 零初始化对应 Kp、个位以及未编辑状态。 */
    *editor = (UiPidEditor){0};
}

void UiPidEditor_Begin(UiPidEditor *editor, uint8_t dart_id, const Dart *dart)
{
    if (editor == NULL || dart == NULL || dart_id >= DART_COUNT) return;
    UiPidEditor_Init(editor);
    editor->draft.Kp = dart->pid_kp;
    editor->draft.Ki = dart->pid_ki;
    editor->draft.Kd = dart->pid_kd;
    editor->draft.Accel_threshold = dart->accel_threshold;
    editor->dart_id = dart_id;
}

void UiPidEditor_Lock(UiPidEditor *editor)
{
    if (editor == NULL) return;
    editor->locked = 1;
    editor->ch1_zone = 0;
    editor->ch2_zone = 0;
    editor->confirm_latched = 0;
}

void UiPidEditor_Sync(UiPidEditor *editor, const Dart_Para_t *params)
{
    if (editor == NULL || params == NULL) return;
    /* 回读只同步参数和输入状态，保留当前编辑项与数字位。 */
    editor->draft = *params;
    editor->dirty = 0;
    editor->confirm_latched = 0;
    editor->ch1_zone = 0;
    editor->ch2_zone = 0;
    editor->locked = 0;
}

void UiPidEditor_Update(UiPidEditor *editor, const FSi6_RC_t *rc)
{
    float minimum;
    float maximum;
    float step;
    float *value;
    int8_t zone = 0;

    if (editor == NULL || rc == NULL) return;
    editor->confirm_latched = 0;
    if (rc->SWD == SWITCH_DOWN) {
        editor->send_seen = rc->SWB == PID_SEND_SWITCH;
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
    if (editor == NULL || dart == NULL || !editor->confirm_latched) return 0;
    editor->confirm_latched = 0; /* 无修改或发送被拒绝，也必须消费本次确认。 */
    if (!editor->dirty || editor->locked) return 0;
    return B2B_Request(editor->dart_id, B2B_CMD_WRITE, &editor->draft) == 0;
}

const char *UiPidEditor_Name(UiPidParameter parameter)
{
    if (parameter == UI_PID_KI) return "Ki";
    if (parameter == UI_PID_KD) return "Kd";
    if (parameter == UI_PID_ACCEL_THRESHOLD) return "AT";
    return "Kp";
}
