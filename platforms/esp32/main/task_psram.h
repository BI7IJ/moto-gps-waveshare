#pragma once

#include <cstdint>

#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"

// Creates a task whose stack and TCB live in PSRAM.
//
// Internal RAM is the scarce resource on this board: the BLE controller and the
// WiFi driver both need large contiguous internal blocks, while PSRAM has
// several megabytes free. Any task that is never entered from an interrupt can
// safely run on a PSRAM stack, so every long-lived worker here does. Falls back
// to internal RAM, so a PSRAM-less build keeps working.
inline TaskHandle_t create_task_in_psram(TaskFunction_t entry, const char *name,
                                         std::uint32_t stack_bytes, void *arg,
                                         UBaseType_t priority,
                                         TaskHandle_t *handle = nullptr) {
  TaskHandle_t created = nullptr;
  if (xTaskCreateWithCaps(entry, name, stack_bytes, arg, priority, &created,
                          MALLOC_CAP_SPIRAM) != pdPASS) {
    created = nullptr;
    if (xTaskCreate(entry, name, stack_bytes, arg, priority, &created) !=
        pdPASS) {
      return nullptr;
    }
  }
  if (handle != nullptr) *handle = created;
  return created;
}
