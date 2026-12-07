#include "controllers/task_scheduler.h"

#include <stddef.h>
#include <string.h>

static bool tick_reached(uint32_t now, uint32_t deadline)
{
    return (int32_t)(now - deadline) >= 0;
}

static uint32_t tick_lateness(uint32_t now, uint32_t deadline)
{
    return tick_reached(now, deadline) ? now - deadline : 0U;
}

static task_scheduler_task_t *get_task(task_scheduler_t *scheduler,
                                       uint32_t task_index)
{
    if ((scheduler == NULL) || (task_index >= scheduler->task_count))
    {
        return NULL;
    }

    return &scheduler->tasks[task_index];
}

static bool task_ready(const task_scheduler_task_t *task, uint32_t now)
{
    if (!task->registered)
    {
        return false;
    }

    if (task->config.trigger == TASK_SCHEDULER_EVENT)
    {
        return task->notified_sequence != task->completed_sequence;
    }

    return tick_reached(now, task->next_release_tick);
}

static uint32_t prepare_task(task_scheduler_task_t *task,
                             uint32_t now,
                             uint32_t *event_tick,
                             uint32_t *missed_out)
{
    uint32_t missed;

    if (task->config.trigger == TASK_SCHEDULER_EVENT)
    {
        const uint32_t sequence = task->notified_sequence;
        const uint32_t previous = task->completed_sequence;

        *event_tick = task->notification_tick;
        missed = sequence - previous - 1U;
        task->completed_sequence = sequence;
        task->missed_samples += missed;
        *missed_out = missed;
        return sequence;
    }

    {
        const uint32_t lateness = now - task->next_release_tick;
        missed = lateness / task->config.period_ticks;
        *event_tick = task->next_release_tick;
        task->next_release_tick += (missed + 1U) * task->config.period_ticks;
        task->missed_samples += missed;
        *missed_out = missed;
        return 0U;
    }
}

static void execute_task(task_scheduler_t *scheduler,
                         task_scheduler_task_t *task,
                         uint32_t sequence,
                         uint32_t missed,
                         uint32_t event_tick,
                         uint32_t now)
{
    const uint32_t start = scheduler->read_clock(scheduler->clock_context);
    const uint32_t lateness = tick_lateness(now, event_tick);
    uint32_t elapsed;

    if (lateness > task->config.response_deadline_ticks)
    {
        task->missed_deadlines++;
    }

    task->config.run(task->config.context, sequence, missed);
    elapsed = scheduler->read_clock(scheduler->clock_context) - start;
    if (elapsed > task->max_execution_ticks)
    {
        task->max_execution_ticks = elapsed;
    }
    if (elapsed > task->config.wcet_budget_ticks)
    {
        task->wcet_overruns++;
    }
    task->execution_count++;
}

void TASK_SCHEDULER_INIT(task_scheduler_t *scheduler,
                         task_scheduler_clock_fn read_clock,
                         void *clock_context)
{
    if (scheduler == NULL)
    {
        return;
    }

    memset(scheduler, 0, sizeof(*scheduler));
    scheduler->read_clock = read_clock;
    scheduler->clock_context = clock_context;
}

task_scheduler_result_t TASK_SCHEDULER_REGISTER(
    task_scheduler_t *scheduler,
    const task_scheduler_task_config_t *config,
    uint32_t now)
{
    task_scheduler_task_t *task;

    if ((scheduler == NULL) || (config == NULL) || (config->run == NULL) ||
        (scheduler->read_clock == NULL) ||
        ((uint32_t)config->trigger > (uint32_t)TASK_SCHEDULER_PERIODIC) ||
        ((uint32_t)config->execution_context > (uint32_t)TASK_SCHEDULER_CONTEXT_ISR) ||
        ((uint32_t)config->priority > (uint32_t)TASK_SCHEDULER_PRIORITY_BACKGROUND) ||
        (config->response_deadline_ticks == 0U) ||
        (config->response_deadline_ticks > INT32_MAX) ||
        (config->wcet_budget_ticks == 0U) ||
        (config->wcet_budget_ticks > INT32_MAX) ||
        ((config->trigger == TASK_SCHEDULER_PERIODIC) &&
         ((config->period_ticks == 0U) || (config->period_ticks > INT32_MAX))) ||
        ((config->trigger == TASK_SCHEDULER_EVENT) &&
         (config->input_rate_hz == 0U)))
    {
        return TASK_SCHEDULER_INVALID_ARGUMENT;
    }
    if (scheduler->task_count >= TASK_SCHEDULER_MAX_TASKS)
    {
        return TASK_SCHEDULER_FULL;
    }

    task = &scheduler->tasks[scheduler->task_count++];
    memset(task, 0, sizeof(*task));
    task->config = *config;
    task->notified_sequence = config->initial_sequence;
    task->completed_sequence = config->initial_sequence;
    task->next_release_tick = now + config->period_ticks;
    task->registered = true;
    return TASK_SCHEDULER_OK;
}

task_scheduler_result_t TASK_SCHEDULER_NOTIFY_EVENT_ISR(
    task_scheduler_t *scheduler,
    uint32_t task_index,
    uint32_t sequence,
    uint32_t event_tick)
{
    task_scheduler_task_t *task = get_task(scheduler, task_index);

    if (task == NULL)
    {
        return TASK_SCHEDULER_NOT_FOUND;
    }
    if (task->config.trigger != TASK_SCHEDULER_EVENT)
    {
        return TASK_SCHEDULER_INVALID_ARGUMENT;
    }
    if (task->notified_sequence != sequence)
    {
        task->notification_tick = event_tick;
        task->notified_sequence = sequence;
    }
    return TASK_SCHEDULER_OK;
}

task_scheduler_result_t TASK_SCHEDULER_RUN_ONE(task_scheduler_t *scheduler,
                                               uint32_t now)
{
    task_scheduler_task_t *selected = NULL;
    uint32_t i;

    if ((scheduler == NULL) || (scheduler->read_clock == NULL))
    {
        return TASK_SCHEDULER_INVALID_ARGUMENT;
    }

    for (i = 0U; i < scheduler->task_count; i++)
    {
        task_scheduler_task_t *candidate = &scheduler->tasks[i];

        if ((candidate->config.execution_context == TASK_SCHEDULER_CONTEXT_FOREGROUND) &&
            task_ready(candidate, now) &&
            ((selected == NULL) ||
             (candidate->config.priority < selected->config.priority)))
        {
            selected = candidate;
        }
    }
    if (selected == NULL)
    {
        return TASK_SCHEDULER_NOT_READY;
    }

    {
        uint32_t event_tick;
        uint32_t missed;
        const uint32_t sequence =
            prepare_task(selected, now, &event_tick, &missed);

        execute_task(scheduler, selected, sequence, missed, event_tick, now);
    }
    return TASK_SCHEDULER_OK;
}

bool TASK_SCHEDULER_HAS_READY(const task_scheduler_t *scheduler,
                              uint32_t now,
                              task_scheduler_priority_t priority_limit)
{
    uint32_t i;

    if ((scheduler == NULL) ||
        ((uint32_t)priority_limit > (uint32_t)TASK_SCHEDULER_PRIORITY_BACKGROUND))
    {
        return false;
    }

    for (i = 0U; i < scheduler->task_count; i++)
    {
        const task_scheduler_task_t *task = &scheduler->tasks[i];

        if ((task->config.execution_context == TASK_SCHEDULER_CONTEXT_FOREGROUND) &&
            (task->config.priority <= priority_limit) &&
            task_ready(task, now))
        {
            return true;
        }
    }
    return false;
}

task_scheduler_result_t TASK_SCHEDULER_DISPATCH_ISR(task_scheduler_t *scheduler,
                                                    uint32_t task_index,
                                                    uint32_t now)
{
    task_scheduler_task_t *task = get_task(scheduler, task_index);

    if ((scheduler == NULL) || (scheduler->read_clock == NULL))
    {
        return TASK_SCHEDULER_INVALID_ARGUMENT;
    }
    if (task == NULL)
    {
        return TASK_SCHEDULER_NOT_FOUND;
    }
    if (task->config.execution_context != TASK_SCHEDULER_CONTEXT_ISR)
    {
        return TASK_SCHEDULER_INVALID_ARGUMENT;
    }
    if (!task_ready(task, now))
    {
        return TASK_SCHEDULER_NOT_READY;
    }

    {
        uint32_t event_tick;
        uint32_t missed;
        const uint32_t sequence =
            prepare_task(task, now, &event_tick, &missed);
        execute_task(scheduler, task, sequence, missed, event_tick, now);
    }
    return TASK_SCHEDULER_OK;
}
