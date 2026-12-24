#pragma once
#include "freertos/FreeRTOS.h"
typedef void (*TaskFunction_t)(void *);
BaseType_t xTaskCreatePinnedToCore(TaskFunction_t, const char *, uint32_t, void *, UBaseType_t, TaskHandle_t *, int);
void vTaskDelay(TickType_t);
void vTaskDelayUntil(TickType_t *, TickType_t);
TickType_t xTaskGetTickCount();
void vTaskDelete(TaskHandle_t);
