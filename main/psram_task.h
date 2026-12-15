#ifndef _PSRAM_TASK_H_
#define _PSRAM_TASK_H_

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/idf_additions.h>
#include <esp_heap_caps.h>
#include <esp_memory_utils.h>

// 栈放 PSRAM 的任务，省内部 SRAM。限制：
// - 任务里不能读写 NVS / flash（写 flash 时缓存关闭，栈不可访问，spi_flash 会断言复位）；
// - 不能把栈上的缓冲直接交给 DMA。
// PSRAM 申请不到时退回内部 RAM。任务结束必须用 PsramTaskDeleteSelf()。
inline BaseType_t PsramTaskCreate(TaskFunction_t fn, const char* name, uint32_t stack_bytes,
                                  void* arg, UBaseType_t priority, TaskHandle_t* out) {
    if (xTaskCreatePinnedToCoreWithCaps(fn, name, stack_bytes, arg, priority, out, tskNO_AFFINITY,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) == pdPASS) {
        return pdPASS;
    }
    return xTaskCreate(fn, name, stack_bytes, arg, priority, out);
}

// vTaskDeleteWithCaps(NULL) 建不出清理任务会 abort；这里建不出就挂起，漏一块 PSRAM 也不复位。
inline void PsramTaskDeleteSelf() {
    TaskHandle_t self = xTaskGetCurrentTaskHandle();
    if (!esp_ptr_external_ram(xTaskGetStackStart(self))) {
        vTaskDelete(nullptr);
        return;
    }
    xTaskCreatePinnedToCore([](void* handle) {
        vTaskDeleteWithCaps(static_cast<TaskHandle_t>(handle));
        vTaskDelete(nullptr);
    }, "psram_reap", 2048, self, uxTaskPriorityGet(nullptr), nullptr, xPortGetCoreID());
    vTaskSuspend(nullptr);
}

#endif // _PSRAM_TASK_H_
