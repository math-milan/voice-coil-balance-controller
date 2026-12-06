#include "controllers/task_scheduler.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

static uint32_t fake_clock;
static uint32_t last_sequence;
static uint32_t last_missed;
static uint32_t call_order[8];
static uint32_t call_count;
static uint32_t callback_runtime;

static uint32_t read_clock(void *context)
{
    (void)context;
    return fake_clock;
}

static void record_task(void *context, uint32_t sequence, uint32_t missed)
{
    const uint32_t id = (uint32_t)(uintptr_t)context;
    last_sequence = sequence;
    last_missed = missed;
    call_order[call_count++] = id;
    fake_clock += callback_runtime;
}

static task_scheduler_task_config_t event_config(void *context,
                                                 task_scheduler_priority_t priority,
                                                 uint32_t initial_sequence)
{
    task_scheduler_task_config_t config = {0};

    config.run = record_task;
    config.context = context;
    config.trigger = TASK_SCHEDULER_EVENT;
    config.execution_context = TASK_SCHEDULER_CONTEXT_FOREGROUND;
    config.priority = priority;
    config.input_rate_hz = 10000U;
    config.response_deadline_ticks = 10U;
    config.wcet_budget_ticks = 4U;
    config.initial_sequence = initial_sequence;
    return config;
}

static void test_priority_and_event_deduplication(void)
{
    task_scheduler_t scheduler;
    task_scheduler_task_config_t config;

    fake_clock = 100U;
    call_count = 0U;
    callback_runtime = 0U;
    TASK_SCHEDULER_INIT(&scheduler, read_clock, NULL);

    config = event_config((void *)(uintptr_t)1U, TASK_SCHEDULER_PRIORITY_CONTROL, 0U);
    assert(TASK_SCHEDULER_REGISTER(&scheduler, &config, fake_clock) == TASK_SCHEDULER_OK);
    config = event_config((void *)(uintptr_t)3U, TASK_SCHEDULER_PRIORITY_BACKGROUND, 0U);
    assert(TASK_SCHEDULER_REGISTER(&scheduler, &config, fake_clock) == TASK_SCHEDULER_OK);
    config = event_config((void *)(uintptr_t)2U, TASK_SCHEDULER_PRIORITY_CRITICAL, 0U);
    assert(TASK_SCHEDULER_REGISTER(&scheduler, &config, fake_clock) == TASK_SCHEDULER_OK);

    assert(TASK_SCHEDULER_NOTIFY_EVENT_ISR(&scheduler, 0U, 1U, 101U) == TASK_SCHEDULER_OK);
    assert(TASK_SCHEDULER_NOTIFY_EVENT_ISR(&scheduler, 0U, 1U, 101U) == TASK_SCHEDULER_OK);
    assert(TASK_SCHEDULER_NOTIFY_EVENT_ISR(&scheduler, 1U, 1U, 101U) == TASK_SCHEDULER_OK);
    assert(TASK_SCHEDULER_NOTIFY_EVENT_ISR(&scheduler, 2U, 1U, 101U) == TASK_SCHEDULER_OK);
    assert(TASK_SCHEDULER_RUN_ONE(&scheduler, 101U) == TASK_SCHEDULER_OK);
    assert(call_order[0] == 2U);
    assert(TASK_SCHEDULER_RUN_ONE(&scheduler, 101U) == TASK_SCHEDULER_OK);
    assert(call_order[1] == 1U);
    assert(TASK_SCHEDULER_RUN_ONE(&scheduler, 101U) == TASK_SCHEDULER_OK);
    assert(call_order[2] == 3U);
    assert(TASK_SCHEDULER_RUN_ONE(&scheduler, 101U) == TASK_SCHEDULER_NOT_READY);
    assert(scheduler.tasks[0].execution_count == 1U);
}

static void test_sequence_and_tick_wraparound(void)
{
    task_scheduler_t scheduler;
    task_scheduler_task_config_t config;

    fake_clock = UINT32_MAX - 2U;
    call_count = 0U;
    callback_runtime = 0U;
    TASK_SCHEDULER_INIT(&scheduler, read_clock, NULL);
    config = event_config((void *)(uintptr_t)3U, TASK_SCHEDULER_PRIORITY_CRITICAL,
                          UINT32_MAX - 1U);
    assert(TASK_SCHEDULER_REGISTER(&scheduler, &config, fake_clock) == TASK_SCHEDULER_OK);
    assert(TASK_SCHEDULER_NOTIFY_EVENT_ISR(&scheduler, 0U, UINT32_MAX, UINT32_MAX - 1U) == TASK_SCHEDULER_OK);
    assert(TASK_SCHEDULER_NOTIFY_EVENT_ISR(&scheduler, 0U, 0U, 1U) == TASK_SCHEDULER_OK);
    assert(TASK_SCHEDULER_RUN_ONE(&scheduler, 2U) == TASK_SCHEDULER_OK);
    assert(last_sequence == 0U);
    assert(last_missed == 1U);
    assert(scheduler.tasks[0].missed_samples == 1U);

    config.response_deadline_ticks = 1U;
    TASK_SCHEDULER_INIT(&scheduler, read_clock, NULL);
    assert(TASK_SCHEDULER_REGISTER(&scheduler, &config, UINT32_MAX - 2U) == TASK_SCHEDULER_OK);
    assert(TASK_SCHEDULER_NOTIFY_EVENT_ISR(&scheduler, 0U, UINT32_MAX, UINT32_MAX - 2U) == TASK_SCHEDULER_OK);
    assert(TASK_SCHEDULER_RUN_ONE(&scheduler, 1U) == TASK_SCHEDULER_OK);
    assert(scheduler.tasks[0].missed_deadlines == 1U);
}

static void test_periodic_miss_and_wcet_overrun(void)
{
    task_scheduler_t scheduler;
    task_scheduler_task_config_t config = {0};

    fake_clock = 0U;
    call_count = 0U;
    callback_runtime = 5U;
    TASK_SCHEDULER_INIT(&scheduler, read_clock, NULL);
    config.run = record_task;
    config.context = (void *)(uintptr_t)4U;
    config.trigger = TASK_SCHEDULER_PERIODIC;
    config.execution_context = TASK_SCHEDULER_CONTEXT_FOREGROUND;
    config.priority = TASK_SCHEDULER_PRIORITY_NORMAL;
    config.period_ticks = 10U;
    config.response_deadline_ticks = 5U;
    config.wcet_budget_ticks = 4U;
    assert(TASK_SCHEDULER_REGISTER(&scheduler, &config, UINT32_MAX - 5U) == TASK_SCHEDULER_OK);

    assert(TASK_SCHEDULER_RUN_ONE(&scheduler, 3U) == TASK_SCHEDULER_NOT_READY);
    assert(TASK_SCHEDULER_RUN_ONE(&scheduler, 35U) == TASK_SCHEDULER_OK);
    assert(last_missed == 3U);
    assert(scheduler.tasks[0].missed_samples == 3U);
    assert(scheduler.tasks[0].missed_deadlines == 1U);
    assert(scheduler.tasks[0].wcet_overruns == 1U);
    assert(scheduler.tasks[0].max_execution_ticks == 5U);
}

static void test_isr_context_is_explicit(void)
{
    task_scheduler_t scheduler;
    task_scheduler_task_config_t config;

    fake_clock = 10U;
    call_count = 0U;
    callback_runtime = 0U;
    TASK_SCHEDULER_INIT(&scheduler, read_clock, NULL);
    config = event_config((void *)(uintptr_t)5U, TASK_SCHEDULER_PRIORITY_CRITICAL, 0U);
    config.execution_context = TASK_SCHEDULER_CONTEXT_ISR;
    assert(TASK_SCHEDULER_REGISTER(&scheduler, &config, fake_clock) == TASK_SCHEDULER_OK);
    assert(TASK_SCHEDULER_NOTIFY_EVENT_ISR(&scheduler, 0U, 1U, 11U) == TASK_SCHEDULER_OK);
    assert(TASK_SCHEDULER_RUN_ONE(&scheduler, 11U) == TASK_SCHEDULER_NOT_READY);
    assert(TASK_SCHEDULER_DISPATCH_ISR(&scheduler, 0U, 11U) == TASK_SCHEDULER_OK);
    assert(call_order[0] == 5U);
}

int main(void)
{
    test_priority_and_event_deduplication();
    test_sequence_and_tick_wraparound();
    test_periodic_miss_and_wcet_overrun();
    test_isr_context_is_explicit();
    puts("task_scheduler_test: PASS");
    return 0;
}
