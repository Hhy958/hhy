#include "GUI.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

static SemaphoreHandle_t xQueueMutex = NULL;
static SemaphoreHandle_t xSemaEvent  = NULL;

int GUI_X_GetTime(void)
{
    return (int)xTaskGetTickCount();       /* 1 tick = 1 ms */
}

void GUI_X_Delay(int ms)
{
    if (ms > 0)
    {
        vTaskDelay((TickType_t)(ms / portTICK_PERIOD_MS));
    }
}

void GUI_X_Init(void)
{
}

void GUI_X_ExecIdle(void)
{
    GUI_X_Delay(1);
}

void GUI_X_InitOS(void)
{
    if (xQueueMutex == NULL)
    {
        xQueueMutex = xSemaphoreCreateMutex();
        configASSERT(xQueueMutex != NULL);
    }
    if (xSemaEvent == NULL)
    {
        xSemaEvent = xSemaphoreCreateBinary();
        configASSERT(xSemaEvent != NULL);
    }
}

void GUI_X_Lock(void)
{
    if (xQueueMutex == NULL)
    {
        GUI_X_InitOS();
    }
    (void)xSemaphoreTake(xQueueMutex, portMAX_DELAY);
}

void GUI_X_Unlock(void)
{
    (void)xSemaphoreGive(xQueueMutex);
}

U32 GUI_X_GetTaskId(void)
{
    return (U32)(uintptr_t)xTaskGetCurrentTaskHandle();
}

void GUI_X_WaitEvent(void)
{
    while (xSemaphoreTake(xSemaEvent, portMAX_DELAY) != pdTRUE)
    {
    }
}

void GUI_X_SignalEvent(void)
{
    (void)xSemaphoreGive(xSemaEvent);
}

void GUI_X_Log(const char *s)       { (void)s; }
void GUI_X_Warn(const char *s)      { (void)s; }
void GUI_X_ErrorOut(const char *s)  { (void)s; }
