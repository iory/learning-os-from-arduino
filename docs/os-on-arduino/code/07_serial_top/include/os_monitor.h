// os_monitor.h — CPU 使用率とスタックの計測（第7章 シリアル top 版）
//
// 07_led_matrix_v2 の os_display から、LED マトリクスへの描画を取り除いて
// 計測だけを残したもの。描くのは top_view（シリアル端末）が受け持つ。

#ifndef OS_MONITOR_H
#define OS_MONITOR_H

#include <stdint.h>
#include "os_kernel.h"

#define MONITOR_SAMPLE_MS   500   // 0.5 秒ごとに測り直す（htop の既定 1.5 秒より細かく）
#define MONITOR_HISTORY_LEN 60    // CPU 負荷の履歴。60 × 0.5 秒 = 30 秒

// 計測タスク。os_create_task() に渡す
void monitor_task(void);

// 直近の計測窓の値。ps の os_get_cpu_usage() とは別に、生のカウンタから差分を取る
int monitor_get_load(void);              // 全体の CPU 負荷 [%]（idle 以外）
int monitor_get_task_percent(int id);    // タスク id の CPU 使用率 [%]
uint32_t monitor_get_sample_count(void); // 計測するたびに 1 増える

// CPU 負荷の履歴。age = 0 が最新、age が増えるほど古い。まだ無い所は -1
int monitor_get_history(int age);

// スタック [byte]
uint32_t monitor_stack_now(int id);      // いま使っている深さ
uint32_t monitor_stack_peak(int id);     // 計測を始めてからの最大の深さ

#endif // OS_MONITOR_H
