#pragma once
#include <cstdint>
#include <cstddef>
typedef uint32_t TickType_t;
typedef void *TaskHandle_t;
typedef void *SemaphoreHandle_t;
typedef int BaseType_t;
typedef unsigned int UBaseType_t;
typedef int portMUX_TYPE;
constexpr portMUX_TYPE portMUX_INITIALIZER_UNLOCKED = 0;
#define portENTER_CRITICAL(x) ((void)(x))
#define portEXIT_CRITICAL(x) ((void)(x))
constexpr BaseType_t pdTRUE = 1;
constexpr BaseType_t pdPASS = 1;
constexpr uint32_t pdMS_TO_TICKS(uint32_t ms) { return ms; }
