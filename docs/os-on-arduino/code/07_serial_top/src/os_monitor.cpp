// os_monitor.cpp — CPU 使用率とスタックの計測（第7章 シリアル top 版）
//
// CPU 使用率の数え方は 07_led_matrix_v2 の os_display と同じ。SysTick が
// 走っていたタスクに TIME_SLICE_MS ずつ計上した cpu_ticks の差分を、
// 経過時間の差分で割る。
//
// スタックの最大深さは「塗っておいて、塗りが剥げた所まで使った」と数える
// (stack painting)。計測タスクが最初に動いたとき、各タスクのスタックの
// まだ使っていない部分（保存された SP より下）を STACK_PAINT で埋める。

#include "os_monitor.h"
#include <Arduino.h>
#include <string.h>

#define STACK_PAINT        0xDEADBEEFu
// 計測タスク自身のスタックは、いま実行中の関数のすぐ下までは塗らない。
// この関数から呼ぶ関数のフレームと、割り込みの例外フレームが入る分の余白
#define SELF_PAINT_MARGIN  128u

static uint8_t load_percent = 0;
static uint8_t task_percent[MAX_TASKS];
static int8_t history[MONITOR_HISTORY_LEN];
static int history_head = 0;               // 次に書く位置
static volatile uint32_t sample_count = 0;

// スタックの領域は [stack_base - stack_size, stack_base)。上端から下へ伸びる
static uint32_t *stack_bottom(int id)
{
    return g_tasks[id].stack_base - (g_tasks[id].stack_size + 3) / 4;
}

static void paint_stacks(void)
{
    int self = os_get_current_task();
    uint32_t psp = __get_PSP();

    // 塗っている間に他のタスクが走って SP が動くと、使用中の領域を塗りかねない
    __disable_irq();
    for (int i = 0; i < os_get_task_count(); i++) {
        uint32_t *lo = stack_bottom(i);
        uint32_t *hi = (i == self)
                     ? (uint32_t *)(psp - SELF_PAINT_MARGIN)
                     : g_tasks[i].sp;      // 保存された SP より下は未使用
        for (uint32_t *p = lo; p < hi; p++) {
            *p = STACK_PAINT;
        }
    }
    __enable_irq();
}

static void sample(void)
{
    static uint32_t last_total = 0;
    static uint32_t last_ticks[MAX_TASKS];

    uint32_t total = os_get_tick();
    uint32_t d_total = total - last_total;
    last_total = total;

    uint32_t d_ticks[MAX_TASKS];
    int n = os_get_task_count();
    for (int i = 0; i < n; i++) {
        uint32_t t = os_get_task_cpu_ticks(i);
        d_ticks[i] = t - last_ticks[i];
        last_ticks[i] = t;
    }
    if (d_total == 0) return;

    load_percent = (uint8_t)(100u - (d_ticks[0] * 100u) / d_total);  // idle 以外
    for (int i = 0; i < n; i++) {
        task_percent[i] = (uint8_t)((d_ticks[i] * 100u) / d_total);
    }

    history[history_head] = (int8_t)load_percent;
    history_head = (history_head + 1) % MONITOR_HISTORY_LEN;
    sample_count++;
}

void monitor_task(void)
{
    memset(history, -1, sizeof(history));
    memset(task_percent, 0, sizeof(task_percent));
    paint_stacks();
    while (1) {
        sample();
        os_sleep(MONITOR_SAMPLE_MS);
    }
}

int monitor_get_load(void) { return load_percent; }

int monitor_get_task_percent(int id)
{
    return (id >= 0 && id < MAX_TASKS) ? task_percent[id] : 0;
}

uint32_t monitor_get_sample_count(void) { return sample_count; }

int monitor_get_history(int age)
{
    if (age < 0 || age >= MONITOR_HISTORY_LEN) return -1;
    int idx = (history_head - 1 - age + 2 * MONITOR_HISTORY_LEN) % MONITOR_HISTORY_LEN;
    return history[idx];
}

uint32_t monitor_stack_now(int id)
{
    if (id < 0 || id >= os_get_task_count()) return 0;
    uint32_t sp = (id == os_get_current_task()) ? __get_PSP()
                                                : (uint32_t)g_tasks[id].sp;
    return (uint32_t)g_tasks[id].stack_base - sp;
}

uint32_t monitor_stack_peak(int id)
{
    if (id < 0 || id >= os_get_task_count()) return 0;
    uint32_t *lo = stack_bottom(id);
    uint32_t *p = lo;
    while (p < g_tasks[id].stack_base && *p == STACK_PAINT) p++;
    return (uint32_t)((uint8_t *)g_tasks[id].stack_base - (uint8_t *)p);
}
