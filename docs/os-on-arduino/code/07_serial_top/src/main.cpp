// 第7章 シリアル top 版 — LED マトリクスの代わりに、端末に htop 風の画面を出す
//
// タスクは 07_led_matrix_v2 と同じ。違うのは表示先だけで、Display タスクの
// 代わりに Monitor タスクが 0.5 秒ごとに CPU 使用率を測り、シェルが端末に描く。
// LED マトリクスの無い UNO R4 Minima でも、第7章の「OS の中身を見る」ができる。

#include <Arduino.h>
#include "os_kernel.h"
#include "os_monitor.h"
#include "shell.h"

// 基板上の "L" LED。UNO R4 WiFi では P102、Minima では P111 だが、
// どちらも LED_BUILTIN (D13) で指せる
#define LED_PIN LED_BUILTIN

// タスク1: LED点滅（軽い）
void task_led(void)
{
    pinMode(LED_PIN, OUTPUT);
    while (1) {
        digitalWrite(LED_PIN, !digitalRead(LED_PIN));
        os_sleep(200);
    }
}

// 自分の CPU 時間を ms ぶん使い切るまで計算する。
// 壁時計ではなく自分の CPU 時間で数えるので、ほかのタスクと取り合っても
// 仕事の量は変わらない。
static void burn_cpu_ms(uint32_t ms)
{
    int self = os_get_current_task();
    uint32_t start = os_get_task_cpu_ticks(self);
    volatile long sum = 0;
    while (os_get_task_cpu_ticks(self) - start < ms) {
        sum += 1;
    }
}

// タスク2: 軽い計算（CPU を 20 ms 使っては 60 ms 眠る）
void task_light(void)
{
    while (1) {
        burn_cpu_ms(20);
        os_sleep(60);
    }
}

// タスク3: 重い計算（CPU負荷高い）
void task_heavy(void)
{
    while (1) {
        volatile long sum = 0;
        for (long i = 0; i < 500000; i++) {
            sum += i;
        }
        // os_sleep なし：CPUをずっと使う
    }
}

void setup()
{
    Serial.begin(115200);
    while (!Serial) { }

    os_init();

    os_create_task(task_led, "LED", 512);
    os_create_task(task_light, "Light", 512);
    os_create_task(task_heavy, "Heavy", 512);
    os_create_task(shell_task, "Shell", 1024);
    os_create_task(monitor_task, "Monitor", 512);

    os_start();
}

void loop() { }
