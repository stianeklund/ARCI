#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

/**
 * @brief Joins a task whose TCB and stack live inside the object that owns it.
 *
 * vTaskDelete() on a task that is running on the other core only queues it for the
 * idle task and returns; freeing the owner's memory then pulls the stack out from
 * under the running task. The owner instead asks the task to stop (its own signal),
 * the task calls park() as its last action, and the owner calls join(), which
 * returns once the task is suspended and deleted, so the memory is free to go.
 */
class StaticTaskJoin {
public:
    StaticTaskJoin() : parked_(xSemaphoreCreateBinaryStatic(&parkedBuffer_)) {}
    ~StaticTaskJoin() { vSemaphoreDelete(parked_); }

    StaticTaskJoin(const StaticTaskJoin &) = delete;
    StaticTaskJoin &operator=(const StaticTaskJoin &) = delete;

    /// Task side, last action: signal the owner and suspend for good.
    [[noreturn]] void park()
    {
        xSemaphoreGive(parked_);
        for (;;) {
            vTaskSuspend(nullptr);
        }
    }

    /// Owner side, after asking the task to stop: wait for park(), then delete.
    void join(const TaskHandle_t task)
    {
        xSemaphoreTake(parked_, portMAX_DELAY);
        // After the give the task only has vTaskSuspend() left to run; wait until
        // it is off the CPU before deleting it.
        while (eTaskGetState(task) != eSuspended) {
            vTaskDelay(1);
        }
        vTaskDelete(task);
    }

private:
    StaticSemaphore_t parkedBuffer_{};
    SemaphoreHandle_t parked_;
};
