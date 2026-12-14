/*////////////////////////////////////////////////////////////////////////////////
    task_watch.c    Show FreeRTOS task & heap status
////////////////////////////////////////////////////////////////////////////////*/
#include <stdio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_heap_caps.h>

#include "app_config.h"
#include "task_watch.h"

void task_watch_print_stats(void)
{
    UBaseType_t task_count = uxTaskGetNumberOfTasks();
    TaskStatus_t *task_status_array = pvPortMalloc(task_count * sizeof(TaskStatus_t));
    uint32_t total_run_time = 0;

    if (task_status_array == NULL)
    {
        return;
    }

    task_count = uxTaskGetSystemState(task_status_array, task_count, &total_run_time);

    printf("\n--- Task Stats %10lu ms -------------------------------------------\n",
           (unsigned long)app_millis());
    printf("%-16s | %-10s | %-10s | %-10s\n",
           "Task Name", "Status", "MinFreeStack", "Priority");
    printf("------------------------------------------------------------------------\n");

    for (UBaseType_t i = 0; i < task_count; i++)
    {
        const char *status;
        switch (task_status_array[i].eCurrentState)
        {
        case eRunning:
            status = "Running";
            break;
        case eReady:
            status = "Ready";
            break;
        case eBlocked:
            status = "Blocked";
            break;
        case eSuspended:
            status = "Suspended";
            break;
        case eDeleted:
            status = "Deleted";
            break;
        default:
            status = "Unknown";
            break;
        }

        printf("%-16s | %-10s | %-12u | %-10u\n",
               task_status_array[i].pcTaskName,
               status,
               (unsigned int)task_status_array[i].usStackHighWaterMark,
               (unsigned int)task_status_array[i].uxCurrentPriority);
    }
    vPortFree(task_status_array);

    size_t total_free = heap_caps_get_free_size(MALLOC_CAP_8BIT);
    size_t min_free = heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT);
    size_t max_block = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
    size_t internal_free = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);

    printf("--- Heap Stats ---------------------------------------------------------\n");
    printf("Total Free Heap  : %7zu bytes\n", total_free);
    printf("Internal RAM Free: %7zu bytes\n", internal_free);
    printf("Minimum Ever Free: %7zu bytes\n", min_free);
    printf("Largest Free Blk : %7zu bytes\n", max_block);
    printf("------------------------------------------------------------------------\n\n");
}
