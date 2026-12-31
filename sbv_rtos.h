#ifndef SBV_RTOS_H
#define SBV_RTOS_H

#include "sbv.h"

#if defined(STM32F1xx) || defined(STM32F4xx)
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"
#include "timers.h"
#include "FreeRTOSConfig.h"
#include "event_groups.h"
#include "list.h"
#include "message_buffer.h"
#include "stream_buffer.h"
#include "queue.h"
#include "semphr.h"

#else
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/timers.h"
#include "freertos/FreeRTOSConfig.h"
#include "freertos/event_groups.h"
#include "freertos/list.h"
#include "freertos/message_buffer.h"
#include "freertos/stream_buffer.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#endif

#define STACK_SIZE_BASE         256

#define sbv_rtos_ms_to_tick     pdMS_TO_TICKS
#define sbv_rtos_tick_to_ms     pdTICKS_TO_MS
#define SBV_RTOS_MAX_DELAY      portMAX_DELAY
#define SBV_RTOS_FALSE          pdFALSE
#define SBV_RTOS_TRUE           pdTRUE
#define SBV_RTOS_PASS           pdPASS
#define SBV_RTOS_MAX_DELAY_MS   (UINT32_MAX)

typedef StackType_t             sbv_rtos_stack_type_t;
typedef SemaphoreHandle_t       sbv_rtos_mutex_t;
typedef BaseType_t              sbv_rtos_base_type_t;
typedef TickType_t              sbv_rtos_tick_type_t;
typedef TaskHandle_t            sbv_rtos_task_handle_t;
typedef TimeOut_t               sbv_rtos_timeout_t;
typedef EventGroupHandle_t      sbv_event_group_handle_t;
typedef EventBits_t             sbv_rtos_event_bits_t;
typedef QueueHandle_t           sbv_rtos_queue_handle_t;
typedef StaticTask_t            sbv_rtos_static_task_t;
typedef TimerHandle_t           sbv_rtos_timer_handle_t;

#define sbv_rtos_mutex_create(M)  \
        M = xSemaphoreCreateMutex()

#define sbv_rtos_mutex_delete(M)  \
        vSemaphoreDelete(M)

#define sbv_rtos_mutex_lock(M)  \
        xSemaphoreTake(M, SBV_RTOS_MAX_DELAY)

#define sbv_rtos_mutex_unlock(M)  \
        xSemaphoreGive(M)

#define sbv_rtos_malloc(S)  \
        pvPortMalloc(S)

#define sbv_rtos_free(P)  \
        vPortFree(P)

#define sbv_rtos_notify_give_fromISR(T, W)  \
        vTaskNotifyGiveFromISR(T, W)

#define sbv_rtos_notify_take(S, T)  \
        ulTaskNotifyTake(S, T)

#define sbv_rtos_get_current_task_handle()  \
        xTaskGetCurrentTaskHandle()

#define sbv_rtos_set_timeout_state(T)  \
        vTaskSetTimeOutState(T)

#define sbv_rtos_check_for_timeout(T, W)  \
        xTaskCheckForTimeOut(T, W)

#define sbv_rtos_port_yield_fromISR(H)  \
        portYIELD_FROM_ISR(H)

#define sbv_rtos_task_create_static(Function, Name, Stack_depth, Param, Priority, Stack_buffer, TaskHandle)  \
        xTaskCreateStatic(Function, Name, Stack_depth, Param, Priority, Stack_buffer, TaskHandle)

#define sbv_rtos_task_create(Function, Name, Stack_depth, Param, Priority, TaskHandle) \
        xTaskCreate(Function, Name, Stack_depth, Param, Priority, TaskHandle)

#define sbv_rtos_task_delete(Task_handle)  \
        vTaskDelete(Task_handle)

#define sbv_rtos_task_delay(T)  \
        vTaskDelay(T)

#define sbv_rtos_task_delay_until(T, D)  \
        vTaskDelayUntil((T), (D))

#define sbv_rtos_start_task_scheduler()  \
        vTaskStartScheduler()

#define sbv_rtos_get_task_name(N) \
        pcTaskGetName(N)

#define sbv_rtos_event_group_create()  \
        xEventGroupCreate()

#define sbv_rtos_event_group_set_bits(G, B)  \
        xEventGroupSetBits(G, B)

#define sbv_rtos_event_group_wait_bits(G, B, Clear, All, T)  \
        xEventGroupWaitBits(G, B, Clear, All, T)

#define sbv_rtos_event_group_delete(G)  \
        vEventGroupDelete(G)

#define sbv_rtos_get_tick() \
        xTaskGetTickCount()

#define sbv_rtos_create_queue(L, S) \
        xQueueCreate(L,S)

#define sbv_rtos_queue_delete(Q) \
        vQueueDelete(Q)

#define sbv_rtos_queue_send(Q, I, T) \
        xQueueSendToBack(Q, I, T)

#define sbv_rtos_queue_rcv(Q, B, T)  \
        xQueueReceive(Q, B, T)

#define sbv_rtos_timer_create(Name, Ticks, Is_reload, ID, Cb) \
        xTimerCreate(Name, Ticks, Is_reload, ID, Cb)

#define sbv_rtos_timer_start(Timer, Ticks_to_wait) \
        xTimerStart(Timer, Ticks_to_wait)

#define sbv_rtos_timer_stop(Timer, Ticks_to_wait) \
        xTimerStop(Timer, Ticks_to_wait)

#define sbv_rtos_timer_reset(Timer, Ticks_to_wait) \
        xTimerReset(Timer, Ticks_to_wait)

#define sbv_rtos_timer_change_period(Timer, New_period, Ticks_to_wait) \
        xTimerChangePeriod(Timer, New_period, Ticks_to_wait)

#define sbv_rtos_timer_delete(Timer, Ticks_to_wait) \
        xTimerDelete(Timer, Ticks_to_wait)

#define sbv_rtos_timer_is_active(Timer) \
        xTimerIsTimerActive(Timer)

#define sbv_rtos_timer_get_id(Timer) \
        pvTimerGetTimerID(Timer)

#endif  /*SBV_RTOS_H*/