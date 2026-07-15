#include "oled_ui.h"

#include <string.h>

static void UI_DrawHeader(SSD1306_Handle *display, const char *title)
{
    SSD1306_FillRectangle(display, 0, 0, SSD1306_WIDTH, 10U, SSD1306_COLOR_BLACK);
    (void)SSD1306_FontDrawUtf8(display, 0, 1, title == NULL ? "" : title,
                               SSD1306_FONT_5X7, SSD1306_COLOR_WHITE);
    SSD1306_DrawLine(display, 0, 10, 127, 10, SSD1306_COLOR_WHITE);
}

bool OLED_UI_Init(OLED_UI_Handle *ui, SSD1306_Handle *display)
{
    if (ui == NULL || display == NULL || !display->initialized) return false;
    memset(ui, 0, sizeof(*ui));
    ui->display = display;
    ui->page = OLED_UI_PAGE_STATUS;
    ui->page_count = 1U;
    ui->chart.min_value = 0;
    ui->chart.max_value = 100;
    ui->dirty = true;
    ui->initialized = true;
    return true;
}

void OLED_UI_SetPage(OLED_UI_Handle *ui, OLED_UI_PageType page)
{
    if (ui == NULL || !ui->initialized || page > OLED_UI_PAGE_MESSAGE) return;
    ui->page = page;
    ui->dirty = true;
}

void OLED_UI_SetPageCount(OLED_UI_Handle *ui, uint8_t page_count)
{
    if (ui == NULL || !ui->initialized) return;
    if (page_count == 0U) page_count = 1U;
    if (page_count > OLED_UI_MAX_PAGES) page_count = OLED_UI_MAX_PAGES;
    ui->page_count = page_count;
    if (ui->active_page >= page_count) ui->active_page = 0U;
    ui->dirty = true;
}

void OLED_UI_NextPage(OLED_UI_Handle *ui)
{
    if (ui == NULL || !ui->initialized || ui->page_count <= 1U) return;
    ui->active_page = (uint8_t)((ui->active_page + 1U) % ui->page_count);
    ui->dirty = true;
}

void OLED_UI_PreviousPage(OLED_UI_Handle *ui)
{
    if (ui == NULL || !ui->initialized || ui->page_count <= 1U) return;
    ui->active_page = ui->active_page == 0U
                          ? (uint8_t)(ui->page_count - 1U)
                          : (uint8_t)(ui->active_page - 1U);
    ui->dirty = true;
}

void OLED_UI_PostEvent(OLED_UI_Handle *ui, OLED_UI_Event event)
{
    if (ui == NULL || !ui->initialized) return;
    ui->pending_events = (OLED_UI_Event)(ui->pending_events | event);
}

OLED_UI_Event OLED_UI_TakeEvents(OLED_UI_Handle *ui)
{
    OLED_UI_Event event;
    if (ui == NULL || !ui->initialized) return OLED_UI_EVENT_NONE;
    event = ui->pending_events;
    ui->pending_events = OLED_UI_EVENT_NONE;
    return event;
}

void OLED_UI_HandleEvent(OLED_UI_Handle *ui, OLED_UI_Event event)
{
    if (ui == NULL || !ui->initialized) return;
    if (ui->page == OLED_UI_PAGE_MENU && ui->menu.item_count > 0U) {
        if ((event & OLED_UI_EVENT_UP) != 0U) {
            ui->menu.selected = ui->menu.selected == 0U
                                    ? (uint8_t)(ui->menu.item_count - 1U)
                                    : (uint8_t)(ui->menu.selected - 1U);
            ui->dirty = true;
        }
        if ((event & OLED_UI_EVENT_DOWN) != 0U) {
            ui->menu.selected = (uint8_t)((ui->menu.selected + 1U) %
                                          ui->menu.item_count);
            ui->dirty = true;
        }
        if ((event & OLED_UI_EVENT_BACK) != 0U) {
            ui->page = OLED_UI_PAGE_STATUS;
            ui->dirty = true;
        }
    }
}

void OLED_UI_Invalidate(OLED_UI_Handle *ui)
{
    if (ui != NULL && ui->initialized) ui->dirty = true;
}

bool OLED_UI_IsDirty(const OLED_UI_Handle *ui)
{
    return ui != NULL && ui->initialized && ui->dirty;
}

void OLED_UI_ClearDirty(OLED_UI_Handle *ui)
{
    if (ui != NULL) ui->dirty = false;
}

void OLED_UI_SetMenu(OLED_UI_Handle *ui, const char *title,
                     const char *const *items, uint8_t item_count)
{
    uint32_t i;
    if (ui == NULL || !ui->initialized || items == NULL || item_count == 0U ||
        item_count > OLED_UI_MAX_MENU_ITEMS) return;
    ui->menu.title = title;
    ui->menu.item_count = item_count;
    for (i = 0U; i < item_count; ++i) ui->menu.items[i] = items[i];
    if (ui->menu.selected >= item_count) ui->menu.selected = 0U;
    ui->page = OLED_UI_PAGE_MENU;
    ui->dirty = true;
}

uint8_t OLED_UI_GetSelectedItem(const OLED_UI_Handle *ui)
{
    return ui == NULL ? 0U : ui->menu.selected;
}

void OLED_UI_SetSelectedItem(OLED_UI_Handle *ui, uint8_t selected)
{
    if (ui == NULL || !ui->initialized || ui->menu.item_count == 0U) return;
    if (selected >= ui->menu.item_count) selected = (uint8_t)(ui->menu.item_count - 1U);
    ui->menu.selected = selected;
    ui->dirty = true;
}

void OLED_UI_ShowMessage(OLED_UI_Handle *ui, const char *title,
                         const char *line1, const char *line2,
                         uint32_t now_ms, uint32_t duration_ms)
{
    if (ui == NULL || !ui->initialized) return;
    ui->message.title = title;
    ui->message.line1 = line1;
    ui->message.line2 = line2;
    ui->message.expires_at_ms = now_ms + duration_ms;
    ui->page = OLED_UI_PAGE_MESSAGE;
    ui->dirty = true;
}

void OLED_UI_SetChartRange(OLED_UI_Handle *ui, int16_t min_value, int16_t max_value)
{
    if (ui == NULL || !ui->initialized || min_value >= max_value) return;
    ui->chart.min_value = min_value;
    ui->chart.max_value = max_value;
    ui->dirty = true;
}

void OLED_UI_ChartClear(OLED_UI_Handle *ui)
{
    if (ui == NULL || !ui->initialized) return;
    ui->chart.count = 0U;
    memset(ui->chart.values, 0, sizeof(ui->chart.values));
    ui->dirty = true;
}

void OLED_UI_ChartPush(OLED_UI_Handle *ui, int16_t value)
{
    uint32_t i;
    if (ui == NULL || !ui->initialized) return;
    if (ui->chart.count < OLED_UI_CHART_POINTS) {
        ui->chart.values[ui->chart.count++] = value;
    } else {
        for (i = 1U; i < OLED_UI_CHART_POINTS; ++i)
            ui->chart.values[i - 1U] = ui->chart.values[i];
        ui->chart.values[OLED_UI_CHART_POINTS - 1U] = value;
    }
    ui->dirty = true;
}

void OLED_UI_RenderStatus(OLED_UI_Handle *ui, const char *title,
                          const char *line1, const char *line2,
                          uint8_t progress_percent)
{
    if (ui == NULL || !ui->initialized) return;
    SSD1306_Fill(ui->display, SSD1306_COLOR_BLACK);
    UI_DrawHeader(ui->display, title);
    (void)SSD1306_FontDrawUtf8(ui->display, 0, 18, line1 == NULL ? "" : line1,
                               SSD1306_FONT_8X16, SSD1306_COLOR_WHITE);
    (void)SSD1306_FontDrawUtf8(ui->display, 0, 38, line2 == NULL ? "" : line2,
                               SSD1306_FONT_5X7, SSD1306_COLOR_WHITE);
    SSD1306_DrawProgressBar(ui->display, 0, 52, 128, 10, progress_percent);
    ui->dirty = false;
}

void OLED_UI_RenderMenu(OLED_UI_Handle *ui)
{
    uint32_t i;
    uint8_t first_item = 0U;
    if (ui == NULL || !ui->initialized) return;
    SSD1306_Fill(ui->display, SSD1306_COLOR_BLACK);
    UI_DrawHeader(ui->display, ui->menu.title);
    if (ui->menu.selected >= 5U)
        first_item = (uint8_t)(ui->menu.selected - 4U);
    for (i = first_item; i < ui->menu.item_count && i < (uint32_t)first_item + 5U; ++i) {
        uint8_t row = (uint8_t)(i - first_item);
        uint8_t y = (uint8_t)(14U + row * 10U);
        if (i == ui->menu.selected)
            SSD1306_FillRectangle(ui->display, 0, y, 128, 9U, SSD1306_COLOR_WHITE);
        (void)SSD1306_FontDrawUtf8(ui->display, 2, (uint8_t)(y + 1U),
                                   ui->menu.items[i] == NULL ? "" : ui->menu.items[i],
                                   SSD1306_FONT_5X7,
                                   i == ui->menu.selected ? SSD1306_COLOR_BLACK
                                                          : SSD1306_COLOR_WHITE);
    }
    ui->dirty = false;
}

void OLED_UI_RenderMessage(OLED_UI_Handle *ui, uint32_t now_ms)
{
    if (ui == NULL || !ui->initialized) return;
    SSD1306_Fill(ui->display, SSD1306_COLOR_BLACK);
    UI_DrawHeader(ui->display, ui->message.title);
    (void)SSD1306_FontDrawUtf8(ui->display, 0, 20,
                               ui->message.line1 == NULL ? "" : ui->message.line1,
                               SSD1306_FONT_5X7, SSD1306_COLOR_WHITE);
    (void)SSD1306_FontDrawUtf8(ui->display, 0, 36,
                               ui->message.line2 == NULL ? "" : ui->message.line2,
                               SSD1306_FONT_5X7, SSD1306_COLOR_WHITE);
    ui->dirty = false;
    if ((int32_t)(now_ms - ui->message.expires_at_ms) >= 0) {
        ui->page = OLED_UI_PAGE_STATUS;
        ui->dirty = true;
    }
}

void OLED_UI_RenderChart(OLED_UI_Handle *ui, const char *title)
{
    uint32_t i;
    if (ui == NULL || !ui->initialized) return;
    SSD1306_Fill(ui->display, SSD1306_COLOR_BLACK);
    UI_DrawHeader(ui->display, title);
    SSD1306_DrawRectangle(ui->display, 0, 12, 128, 52, SSD1306_COLOR_WHITE);
    if (ui->chart.count > 1U) {
        for (i = 1U; i < ui->chart.count; ++i) {
            int32_t x0 = (int32_t)(1U + (i - 1U) * 126U / (OLED_UI_CHART_POINTS - 1U));
            int32_t x1 = (int32_t)(1U + i * 126U / (OLED_UI_CHART_POINTS - 1U));
            int32_t y0 = 62 - ((int32_t)(ui->chart.values[i - 1U] - ui->chart.min_value) * 48 /
                               (ui->chart.max_value - ui->chart.min_value));
            int32_t y1 = 62 - ((int32_t)(ui->chart.values[i] - ui->chart.min_value) * 48 /
                               (ui->chart.max_value - ui->chart.min_value));
            SSD1306_DrawLine(ui->display, (int16_t)x0, (int16_t)y0,
                             (int16_t)x1, (int16_t)y1, SSD1306_COLOR_WHITE);
        }
    }
    ui->dirty = false;
}

void OLED_UI_Render(OLED_UI_Handle *ui, uint32_t now_ms)
{
    if (ui == NULL || !ui->initialized || !ui->dirty) return;
    switch (ui->page) {
    case OLED_UI_PAGE_MENU: OLED_UI_RenderMenu(ui); break;
    case OLED_UI_PAGE_MESSAGE: OLED_UI_RenderMessage(ui, now_ms); break;
    case OLED_UI_PAGE_STATUS:
        OLED_UI_RenderStatus(ui, "STATUS", "READY", "", 0U);
        break;
    case OLED_UI_PAGE_CUSTOM:
    default:
        ui->dirty = false;
        break;
    }
}
