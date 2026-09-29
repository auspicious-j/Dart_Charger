#include "charger_ui_navigation.h"

/* 遥控器通道和导航阈值。 */
#define UI_RC_SELECT_THRESHOLD     400   /* CH3 越过该值才触发一次选择。 */
#define UI_RC_DART_HYSTERESIS      40    /* CH3 回中迟滞，抑制抖动。 */
#define UI_NAV_STABLE_SAMPLES      2    /* 导航输入连续稳定的采样次数。 */
#define UI_DART_COUNT              4    /* 导航模块支持的飞镖数量。 */

void UiNavigation_Init(UiState *state)
{
    if (state == NULL) return;
    state->selected_dart = 0;
    state->candidate_dart = 0;
    state->page = UI_PAGE_OVERVIEW;
    state->candidate_page = UI_PAGE_OVERVIEW;
    state->dart_stable_samples = 0;
    state->page_stable_samples = 0;
    state->ch3_zone = 0;
    UiPidEditor_Init(&state->editor);
    state->editor_initialized = 0;
}

void UiNavigation_Update(UiState *state, const FSi6_RC_t *rc)
{
    int16_t stick;
    int8_t zone;
    UiPage candidate_page;

    if (state == NULL || rc == NULL) return;
    stick = rc->ch3;
    if (stick > UI_RC_SELECT_THRESHOLD) zone = 1;
    else if (stick < -UI_RC_SELECT_THRESHOLD) zone = -1;
    else if (stick > UI_RC_DART_HYSTERESIS || stick < -UI_RC_DART_HYSTERESIS) {
        zone = state->ch3_zone;
    } else {
        zone = 0;
    }

    /* 只有从回中区进入上/下拨区时才改变一次选择。 */
    if (zone != 0 && state->ch3_zone == 0) {
        if (state->page == UI_PAGE_OVERVIEW) {
            if (zone > 0 && state->selected_dart > 0) --state->selected_dart;
            if (zone < 0 && state->selected_dart < UI_DART_COUNT - 1) ++state->selected_dart;
        } else if (rc->SWD != SWITCH_DOWN) {
            if (zone > 0) UiPidEditor_SelectPrevious(&state->editor);
            if (zone < 0) UiPidEditor_SelectNext(&state->editor);
        }
    }
    state->ch3_zone = zone;

    /* 左侧开关直接决定页面：向上总览，向下详情，中位保持当前页。 */
    if (rc->SWA == SWITCH_UP) {
        candidate_page = UI_PAGE_OVERVIEW;
    } else if (rc->SWA == SWITCH_DOWN) {
        candidate_page = UI_PAGE_DETAIL;
    } else {
        candidate_page = state->page;
    }
    if (candidate_page != state->candidate_page) {
        state->candidate_page = candidate_page;
        state->page_stable_samples = 1;
    } else if (state->page_stable_samples < UI_NAV_STABLE_SAMPLES) {
        ++state->page_stable_samples;
    }
    if (state->page_stable_samples >= UI_NAV_STABLE_SAMPLES) {
        state->page = state->candidate_page;
    }
}
