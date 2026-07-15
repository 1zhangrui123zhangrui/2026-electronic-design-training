#ifndef OLED_UI_H
#define OLED_UI_H

#ifdef __cplusplus
extern "C" {
#endif

#include "ssd1306_fonts.h"
#include <stdbool.h>
#include <stdint.h>

#define OLED_UI_MAX_MENU_ITEMS 8U
#define OLED_UI_MAX_PAGES 4U
#define OLED_UI_CHART_POINTS 64U

typedef enum {
    OLED_UI_EVENT_NONE = 0U,
    OLED_UI_EVENT_UP = 1U << 0,
    OLED_UI_EVENT_DOWN = 1U << 1,
    OLED_UI_EVENT_LEFT = 1U << 2,
    OLED_UI_EVENT_RIGHT = 1U << 3,
    OLED_UI_EVENT_SELECT = 1U << 4,
    OLED_UI_EVENT_BACK = 1U << 5
} OLED_UI_Event;

typedef enum {
    OLED_UI_PAGE_CUSTOM = 0,
    OLED_UI_PAGE_STATUS,
    OLED_UI_PAGE_MENU,
    OLED_UI_PAGE_MESSAGE
} OLED_UI_PageType;

typedef struct {
    const char *title;
    const char *items[OLED_UI_MAX_MENU_ITEMS];
    uint8_t item_count;
    uint8_t selected;
} OLED_UI_Menu;

typedef struct {
    int16_t values[OLED_UI_CHART_POINTS];
    uint8_t count;
    int16_t min_value;
    int16_t max_value;
} OLED_UI_Chart;

typedef struct {
    const char *title;
    const char *line1;
    const char *line2;
    uint32_t expires_at_ms;
} OLED_UI_Message;

typedef struct {
    SSD1306_Handle *display;
    OLED_UI_PageType page;
    uint8_t page_count;
    uint8_t active_page;
    OLED_UI_Event pending_events;
    OLED_UI_Menu menu;
    OLED_UI_Chart chart;
    OLED_UI_Message message;
    bool dirty;
    bool initialized;
} OLED_UI_Handle;

bool OLED_UI_Init(OLED_UI_Handle *ui, SSD1306_Handle *display);
void OLED_UI_SetPage(OLED_UI_Handle *ui, OLED_UI_PageType page);
void OLED_UI_SetPageCount(OLED_UI_Handle *ui, uint8_t page_count);
void OLED_UI_NextPage(OLED_UI_Handle *ui);
void OLED_UI_PreviousPage(OLED_UI_Handle *ui);
void OLED_UI_PostEvent(OLED_UI_Handle *ui, OLED_UI_Event event);
OLED_UI_Event OLED_UI_TakeEvents(OLED_UI_Handle *ui);
void OLED_UI_HandleEvent(OLED_UI_Handle *ui, OLED_UI_Event event);
void OLED_UI_Invalidate(OLED_UI_Handle *ui);
bool OLED_UI_IsDirty(const OLED_UI_Handle *ui);
void OLED_UI_ClearDirty(OLED_UI_Handle *ui);

void OLED_UI_SetMenu(OLED_UI_Handle *ui, const char *title,
                     const char *const *items, uint8_t item_count);
uint8_t OLED_UI_GetSelectedItem(const OLED_UI_Handle *ui);
void OLED_UI_SetSelectedItem(OLED_UI_Handle *ui, uint8_t selected);
void OLED_UI_ShowMessage(OLED_UI_Handle *ui, const char *title,
                         const char *line1, const char *line2,
                         uint32_t now_ms, uint32_t duration_ms);
void OLED_UI_SetChartRange(OLED_UI_Handle *ui, int16_t min_value,
                           int16_t max_value);
void OLED_UI_ChartClear(OLED_UI_Handle *ui);
void OLED_UI_ChartPush(OLED_UI_Handle *ui, int16_t value);

void OLED_UI_Render(OLED_UI_Handle *ui, uint32_t now_ms);
void OLED_UI_RenderStatus(OLED_UI_Handle *ui, const char *title,
                          const char *line1, const char *line2,
                          uint8_t progress_percent);
void OLED_UI_RenderMenu(OLED_UI_Handle *ui);
void OLED_UI_RenderMessage(OLED_UI_Handle *ui, uint32_t now_ms);
void OLED_UI_RenderChart(OLED_UI_Handle *ui, const char *title);

#ifdef __cplusplus
}
#endif

#endif
