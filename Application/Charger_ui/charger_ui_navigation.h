#ifndef CHARGER_UI_NAVIGATION_H
#define CHARGER_UI_NAVIGATION_H

#include "USER_RC.h"
#include "charger_ui_para.h"
#include <stdint.h>

typedef enum {
    UI_PAGE_OVERVIEW = 0,
    UI_PAGE_DETAIL = 1
} UiPage;

typedef struct {
    uint8_t selected_dart;
    uint8_t candidate_dart;
    UiPage page;
    UiPage candidate_page;
    uint8_t dart_stable_samples;
    uint8_t page_stable_samples;
    int8_t ch3_zone;
    UiPidEditor editor;
    uint8_t editor_initialized;
} UiState;

void UiNavigation_Init(UiState *state);
void UiNavigation_Update(UiState *state, const FSi6_RC_t *rc);

#endif
