/**
 * shell.cpp - Interactive Shell（第7章 シリアル top 版）
 *
 * 07_led_matrix_v2 のシェルとの違い:
 *   - 起動するとすぐ top の画面になる（LED マトリクスの代わりに端末が表示装置）
 *   - top の画面は top_view.cpp が描く。q か top で抜け、top でまた入る
 *   - top の表示中に打った kill / exec の結果は、画面の下の 1 行に残す。
 *     普通に print すると 0.5 秒後の描き直しで消えてしまうため
 */

#include "shell.h"
#include "os_kernel.h"
#include "os_fault.h"
#include "os_monitor.h"
#include "top_view.h"
#include <Arduino.h>
#include <string.h>
#include <stdlib.h>

#define CMD_BUF_SIZE 64
#define MSG_BUF_SIZE 80

static char cmd_buf[CMD_BUF_SIZE];
static int cmd_pos = 0;

static bool top_on = true;
static uint32_t top_drawn = 0;
static char last_msg[MSG_BUF_SIZE];

// メッセージを組み立てる。top の表示中は画面の下に残し、そうでなければすぐ出す
static void msg_begin(void) { last_msg[0] = '\0'; }

static void msg_add(const char *s)
{
    strncat(last_msg, s, MSG_BUF_SIZE - strlen(last_msg) - 1);
}

static void msg_add_int(int v)
{
    char tmp[12];
    itoa(v, tmp, 10);
    msg_add(tmp);
}

static void msg_end(void)
{
    if (top_on) {
        top_drawn = monitor_get_sample_count();
        top_view_draw(last_msg, "");
    } else {
        Serial.println(last_msg);
    }
}

static const char* state_to_str(TaskState state)
{
    switch (state) {
        case TASK_READY:      return "READY";
        case TASK_RUNNING:    return "RUNNING";
        case TASK_BLOCKED:    return "BLOCKED";
        case TASK_SUSPENDED:  return "SUSPEND";
        case TASK_TERMINATED: return "TERM";
        default:              return "?";
    }
}

static void cmd_help(void)
{
    Serial.println("Available commands:");
    Serial.println("  top     - htop-like live view (q or top to leave)");
    Serial.println("  ps      - List all tasks");
    Serial.println("  kill N  - Suspend task N");
    Serial.println("  exec N  - Resume task N");
    Serial.println("  info    - System information");
    Serial.println("  reboot  - Reboot system");
    Serial.println("  help    - Show this help");
}

static void cmd_ps(void)
{
    Serial.println();
    Serial.println("ID  NAME           STATE      CPU%");
    Serial.println("--  ----           -----      ----");

    for (int i = 0; i < os_get_task_count(); i++) {
        Serial.print(i);
        Serial.print("   ");

        const char *name = os_get_task_name(i);
        Serial.print(name);
        for (int j = strlen(name); j < 15; j++) Serial.print(" ");

        Serial.print(state_to_str(os_get_task_state(i)));
        for (int j = strlen(state_to_str(os_get_task_state(i))); j < 10; j++) Serial.print(" ");

        Serial.print(os_get_cpu_usage(i));
        Serial.println("%");
    }
    Serial.println();
}

static void top_enter(void)
{
    top_on = true;
    last_msg[0] = '\0';
    top_drawn = monitor_get_sample_count();
    Serial.print("\x1b[H\x1b[2J");
    top_view_draw(last_msg, cmd_buf);
}

static void top_leave(void)
{
    top_on = false;
    top_view_leave();
}

// kill と exec の共通部分
static void cmd_task_control(int id, bool resume)
{
    msg_begin();
    if (id <= 0 || id >= os_get_task_count()) {
        msg_add(id == 0 ? "Error: Cannot stop/resume idle task (ID 0)"
                        : "Error: Invalid task ID");
        msg_end();
        return;
    }

    if (resume) os_resume_task(id);
    else        os_suspend_task(id);

    msg_add("Task ");
    msg_add_int(id);
    msg_add(" (");
    msg_add(os_get_task_name(id));
    msg_add(resume ? ") resumed." : ") suspended.");
    msg_end();
}

static void cmd_info(void)
{
    Serial.println();
    Serial.println("=== System Information ===");
    Serial.print("System Ticks:  ");
    Serial.println(os_get_tick());
    Serial.print("Uptime:        ");
    Serial.print(os_get_tick() / 1000);
    Serial.println(" s");
    Serial.print("Task Count:    ");
    Serial.println(os_get_task_count());
    Serial.print("Time Slice:    ");
    Serial.print(TIME_SLICE_MS);
    Serial.println(" ms");
    Serial.println();
}

static void cmd_reboot(void)
{
    Serial.println("Rebooting...");
    delay(100);
    NVIC_SystemReset();
}

void shell_process_command(char *cmd)
{
    // Trim whitespace
    while (*cmd == ' ') cmd++;
    char *end = cmd + strlen(cmd) - 1;
    while (end > cmd && *end == ' ') *end-- = '\0';

    if (strlen(cmd) == 0) return;

    if (strcmp(cmd, "top") == 0) {
        if (top_on) top_leave();
        else        top_enter();
        return;
    }
    if (strcmp(cmd, "q") == 0) {
        if (top_on) top_leave();
        return;
    }
    if (strncmp(cmd, "kill ", 5) == 0) {
        cmd_task_control(atoi(cmd + 5), false);
        return;
    }
    if (strncmp(cmd, "exec ", 5) == 0) {
        cmd_task_control(atoi(cmd + 5), true);
        return;
    }

    // ここから下は複数行を出すコマンド。top の画面の上には書けないので、
    // top を抜けてから出す
    if (top_on) top_leave();

    if (strcmp(cmd, "help") == 0 || strcmp(cmd, "?") == 0) {
        cmd_help();
    } else if (strcmp(cmd, "ps") == 0) {
        cmd_ps();
    } else if (strcmp(cmd, "info") == 0) {
        cmd_info();
    } else if (strcmp(cmd, "reboot") == 0) {
        cmd_reboot();
    } else {
        Serial.print("Unknown command: ");
        Serial.println(cmd);
        Serial.println("Type 'help' for available commands.");
    }
}

void shell_task(void)
{
    if (top_on) {
        top_enter();
    } else {
        Serial.println();
        Serial.println("Mini OS Shell");
        Serial.println("Type 'help' for commands.");
    }

    while (1) {
        // 保留中のフォルト情報をタスク文脈で表示する (第6章 6.3)
        fault_print_pending();

        if (!top_on) Serial.print("> ");

        cmd_pos = 0;
        memset(cmd_buf, 0, CMD_BUF_SIZE);

        bool entered = false;
        while (!entered) {
            // 届いている文字はまとめて読む。1 周に 1 文字だと、間に画面の描き直し
            // （UART の速さによっては数百 ms〜数秒）が挟まって、コマンドが遅れて届く
            while (Serial.available()) {
                char ch = Serial.read();

                if (ch == '\r' || ch == '\n') {
                    if (!top_on) Serial.println();
                    entered = true;
                    break;
                } else if (ch == '\b' || ch == 127) {
                    if (cmd_pos > 0) {
                        cmd_pos--;
                        cmd_buf[cmd_pos] = '\0';
                        Serial.print("\b \b");
                    }
                } else if (ch >= ' ' && cmd_pos < CMD_BUF_SIZE - 1) {
                    cmd_buf[cmd_pos++] = ch;
                    Serial.print(ch);
                }
            }
            if (entered) break;
            if (top_on && monitor_get_sample_count() != top_drawn) {
                top_drawn = monitor_get_sample_count();
                top_view_draw(last_msg, cmd_buf);
            }
            os_sleep(10);
        }

        shell_process_command(cmd_buf);
    }
}
