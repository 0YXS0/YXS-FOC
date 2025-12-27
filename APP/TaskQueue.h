#ifndef __TASK_QUEUE_H
#define __TASK_QUEUE_H

#include <stdint.h>

#define TASK_QUEUE_SIZE 8
_Static_assert(TASK_QUEUE_SIZE > 0 && TASK_QUEUE_SIZE < UINT8_MAX, "TASK_QUEUE_SIZE must be less than 256");

typedef void (*TaskFunc_t)(void*);
typedef struct _Task
{
    TaskFunc_t func;
    void* arg;
}Task_t;

void TaskAdd(TaskFunc_t func, void* arg);
uint8_t TaskScheduler(void);

#endif  // __TASK_QUEUE_H
