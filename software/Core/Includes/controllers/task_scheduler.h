#ifndef CONTROLLERS_TASK_SCHEDULER_H_
#define CONTROLLERS_TASK_SCHEDULER_H_

#include <stdbool.h>
#include <stdint.h>

#define TASK_SCHEDULER_MAX_TASKS 8U

typedef enum
{
    TASK_SCHEDULER_EVENT = 0,
    TASK_SCHEDULER_PERIODIC
} task_scheduler_trigger_t;

typedef enum
{
    TASK_SCHEDULER_CONTEXT_FOREGROUND = 0,
    TASK_SCHEDULER_CONTEXT_ISR
} task_scheduler_context_t;

typedef enum
{
    TASK_SCHEDULER_PRIORITY_CRITICAL = 0,
    TASK_SCHEDULER_PRIORITY_CONTROL,
    TASK_SCHEDULER_PRIORITY_NORMAL,
    TASK_SCHEDULER_PRIORITY_BACKGROUND
} task_scheduler_priority_t;

typedef struct
{
    void (*run)(void *context, uint32_t sequence, uint32_t missed);
    void *context;
    task_scheduler_trigger_t trigger;
    task_scheduler_context_t execution_context;
    task_scheduler_priority_t priority;
    uint32_t input_rate_hz;
    uint32_t period_ticks;
    uint32_t response_deadline_ticks;
    uint32_t wcet_budget_ticks;
    uint32_t initial_sequence;
} task_scheduler_task_config_t;

typedef uint32_t (*task_scheduler_clock_fn)(void *context);

typedef struct
{
    task_scheduler_task_config_t config;
    volatile uint32_t notified_sequence;
    volatile uint32_t notification_tick;
    uint32_t completed_sequence;
    uint32_t next_release_tick;
    uint32_t execution_count;
    uint32_t missed_samples;
    uint32_t missed_deadlines;
    uint32_t wcet_overruns;
    uint32_t max_execution_ticks;
    bool registered;
} task_scheduler_task_t;

typedef struct
{
    task_scheduler_task_t tasks[TASK_SCHEDULER_MAX_TASKS];
    uint32_t task_count;
    task_scheduler_clock_fn read_clock;
    void *clock_context;
} task_scheduler_t;

typedef enum
{
    TASK_SCHEDULER_OK = 0,
    TASK_SCHEDULER_INVALID_ARGUMENT,
    TASK_SCHEDULER_FULL,
    TASK_SCHEDULER_NOT_FOUND,
    TASK_SCHEDULER_NOT_READY
} task_scheduler_result_t;

void TASK_SCHEDULER_INIT(task_scheduler_t *scheduler,
                         task_scheduler_clock_fn read_clock,
                         void *clock_context);

task_scheduler_result_t TASK_SCHEDULER_REGISTER(
    task_scheduler_t *scheduler,
    const task_scheduler_task_config_t *config,
    uint32_t now);

/* ISR-safe publication only: no task code runs here. Sequence is sample-based. */
task_scheduler_result_t TASK_SCHEDULER_NOTIFY_EVENT_ISR(
    task_scheduler_t *scheduler,
    uint32_t task_index,
    uint32_t sequence,
    uint32_t event_tick);

/* Runs at most one eligible foreground task. Call repeatedly from the loop. */
task_scheduler_result_t TASK_SCHEDULER_RUN_ONE(task_scheduler_t *scheduler,
                                               uint32_t now);

bool TASK_SCHEDULER_HAS_READY(const task_scheduler_t *scheduler,
                             uint32_t now,
                             task_scheduler_priority_t priority_limit);

/* Explicit ISR dispatch for tasks whose registered context is ISR. */
task_scheduler_result_t TASK_SCHEDULER_DISPATCH_ISR(task_scheduler_t *scheduler,
                                                    uint32_t task_index,
                                                    uint32_t now);

#endif
