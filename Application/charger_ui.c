#include "charger_ui.h"
#include "dart_charger.h"
#include "USER_RC.h"
#include "driver_ssd1309_basic.h"
#include "cmsis_os.h"
#include <stdio.h>
#include <string.h>

static uint8_t selected_dart;

static void format_fixed_1(char *text, size_t size, float value)
{
    if (value > 99.9f) value = 99.9f;
    if (value < -99.9f) value = -99.9f;
    int32_t scaled = (int32_t)(value * 10.0f + (value >= 0.0f ? 0.5f : -0.5f));
    uint32_t magnitude = (uint32_t)(scaled < 0 ? -scaled : scaled);
    snprintf(text, size, "%s%lu.%lu", scaled < 0 ? "-" : "",
             (unsigned long)(magnitude / 10),
             (unsigned long)(magnitude % 10));
}

static void format_fixed_2(char *text, size_t size, float value)
{
    if (value > 99.99f) value = 99.99f;
    if (value < -99.99f) value = -99.99f;
    int32_t scaled = (int32_t)(value * 100.0f + (value >= 0.0f ? 0.5f : -0.5f));
    uint32_t magnitude = (uint32_t)(scaled < 0 ? -scaled : scaled);
    snprintf(text, size, "%s%lu.%02lu", scaled < 0 ? "-" : "",
             (unsigned long)(magnitude / 100),
             (unsigned long)(magnitude % 100));
}

void ChargerUi_Init(void)
{
    selected_dart = 0;
}

static uint8_t get_selected_dart(void)
{
    int16_t selector = rcInfo_FS_i6.ch[6]; /* FS-i6 CH7, four-position selector */

    if (selector < 512) return 0;
    if (selector < 1024) return 1;
    if (selector < 1536) return 2;
    return 3;
}

void ChargerUi_Update(void)
{
    char line[32];
    const Dart *dart;
    const char *link;
    const char *state;
    char voltage[10];
    char accel[10];
    char kp[10];
    char ki[10];
    char kd[10];

    selected_dart = get_selected_dart();
    dart = &Darts[selected_dart];
    link = dart->connected ? "ON" : "OFF";
    if (dart->charging) state = "CHARGE";
    else if (dart->full) state = "FULL";
    else state = "IDLE";

    if (ssd1309_basic_clear() != 0) return;

    snprintf(line, sizeof(line), "DART %u/4 L:%s",
             (unsigned)(selected_dart + 1), link);
    if (ssd1309_basic_string(0, 0, line, (uint16_t)strlen(line), 1, SSD1309_FONT_12) != 0) return;

    format_fixed_2(voltage, sizeof(voltage), dart->voltage_v);
    snprintf(line, sizeof(line), "S:%s V:%sV", state, voltage);
    if (ssd1309_basic_string(0, 12, line, (uint16_t)strlen(line), 1, SSD1309_FONT_12) != 0) return;

    format_fixed_1(accel, sizeof(accel), dart->accel_threshold);
    format_fixed_1(kp, sizeof(kp), dart->pid_kp);
    snprintf(line, sizeof(line), "A:%s Kp:%s", accel, kp);
    if (ssd1309_basic_string(0, 24, line, (uint16_t)strlen(line), 1, SSD1309_FONT_12) != 0) return;

    format_fixed_1(ki, sizeof(ki), dart->pid_ki);
    format_fixed_1(kd, sizeof(kd), dart->pid_kd);
    snprintf(line, sizeof(line), "Ki:%s Kd:%s", ki, kd);
    if (ssd1309_basic_string(0, 36, line, (uint16_t)strlen(line), 1, SSD1309_FONT_12) != 0) return;
}

void OS_OledCallback(void const *argument)
{
    ChargerUi_Init();
    for (;;)
    {
        ChargerUi_Update();
        osDelay(100);
    }
}
