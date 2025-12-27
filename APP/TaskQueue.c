#include "TaskQueue.h"
#include <stdatomic.h>

typedef struct _TaskQueue
{
    atomic_uchar index;
    atomic_uchar count[2];
    Task_t tasks[2][TASK_QUEUE_SIZE];
} TaskQueue_t;

static TaskQueue_t Queue = {
    .index = ATOMIC_VAR_INIT(0),
    .count = { ATOMIC_VAR_INIT(0), ATOMIC_VAR_INIT(0) },
};

/// @brief 添加任务到任务队列
/// @param func 任务函数指针
/// @param arg 任务函数参数指针
void TaskAdd(TaskFunc_t func, void* arg)
{
    if(func == NULL) return;
    uint8_t index = atomic_load_explicit(&Queue.index, memory_order_acquire);
    uint8_t count = atomic_fetch_add_explicit(&Queue.count[index], 1, memory_order_acq_rel);
    if(count < TASK_QUEUE_SIZE)
    {
        Queue.tasks[index][count].func = func;
        Queue.tasks[index][count].arg = arg;
    }
}

/// @brief 任务调度器
/// @return 执行的任务数量
/// @note 非线程安全,只能在单线程环境下调用
uint8_t TaskScheduler(void)
{
    uint8_t index = atomic_fetch_xor_explicit(&Queue.index, 0x01, memory_order_acq_rel);
    uint8_t count = atomic_exchange_explicit(&Queue.count[index], 0, memory_order_acq_rel);
    Task_t* tasks = Queue.tasks[index];
    for(uint8_t i = 0; i < count; i++)
    {
        if(Queue.tasks[index][i].func != NULL)
        {
            tasks[i].func(tasks[i].arg);
            tasks[i].func = NULL;
            tasks[i].arg = NULL;
        }
    }
    return count;
}
