// top_view.cpp — htop 風の画面をシリアル端末に描く（第7章 シリアル top 版）
//
// LED マトリクスの代わりに、PC の端末を表示装置として使う。ANSI エスケープ
// シーケンス (ESC [ ...) でカーソルを左上に戻し、画面を上書きする。
// 全消去 (ESC [2J) を毎回やるとちらつくので、各行の末尾だけ消す (ESC [K)。
//
// 呼ぶのはシェルのタスクで、そのスタックは 1 KB しかない。snprintf は
// 数百バイトのスタックを使うので使わず、バッファに小さな関数で書き足していく。
// 組み立てた画面は Serial.write() 1 回で送る。

#include "top_view.h"
#include "os_kernel.h"
#include "os_monitor.h"
#include <Arduino.h>
#include <string.h>

#define SCREEN_BUF_SIZE 4096
#define BAR_WIDTH       40     // CPU[...] の中身の幅（数字を含む）
#define TASK_BAR_WIDTH  12
#define GRAPH_ROWS      3      // 履歴グラフの高さ [行]。1 行で 8 段階

// ANSI エスケープシーケンス
#define ESC_HOME     "\x1b[H"
#define ESC_EOL      "\x1b[K\r\n"   // 行末まで消して改行
#define ESC_EOS      "\x1b[J"       // カーソルから画面の最後まで消す
#define ESC_CLEAR    "\x1b[H\x1b[2J"
#define C_RESET      "\x1b[0m"
#define C_BOLD       "\x1b[1m"
#define C_DIM        "\x1b[2m"
#define C_RED        "\x1b[31m"
#define C_GREEN      "\x1b[32m"
#define C_YELLOW     "\x1b[33m"
#define C_BLUE       "\x1b[34m"
#define C_CYAN       "\x1b[36m"
#define C_HEADER     "\x1b[30;42m"  // htop の見出しと同じ、緑地に黒
#define C_KEY        "\x1b[30;46m"  // 最下行のキー

static char buf[SCREEN_BUF_SIZE];
static int len;

// ---- バッファに書き足す小さな関数 ------------------------------------------

static void put(const char *s)
{
    while (*s && len < SCREEN_BUF_SIZE - 1) buf[len++] = *s++;
}

static void put_char(char c, int n)
{
    while (n-- > 0 && len < SCREEN_BUF_SIZE - 1) buf[len++] = c;
}

// 文字列を幅 width に左寄せ（はみ出す分は切る）
static void put_left(const char *s, int width)
{
    int n = 0;
    while (s[n] && n < width) n++;
    for (int i = 0; i < n && len < SCREEN_BUF_SIZE - 1; i++) buf[len++] = s[i];
    put_char(' ', width - n);
}

// 符号なし整数を幅 width に右寄せ。zero_pad で 0 埋め
static void put_uint(uint32_t v, int width, bool zero_pad)
{
    char tmp[11];
    int n = 0;
    do {
        tmp[n++] = (char)('0' + v % 10);
        v /= 10;
    } while (v > 0);
    put_char(zero_pad ? '0' : ' ', width - n);
    while (n > 0 && len < SCREEN_BUF_SIZE - 1) buf[len++] = tmp[--n];
}

// 符号なし整数を 10 進の文字列にして dst に書く。書いた文字数を返す（終端は付けない）
static int fmt_uint(char *dst, uint32_t v)
{
    char tmp[10];
    int n = 0;
    do {
        tmp[n++] = (char)('0' + v % 10);
        v /= 10;
    } while (v > 0);
    for (int i = 0; i < n; i++) dst[i] = tmp[n - 1 - i];
    return n;
}

// ---- 部品 -------------------------------------------------------------------

static const char *load_color(int percent)
{
    if (percent >= 80) return C_RED;
    if (percent >= 50) return C_YELLOW;
    return C_GREEN;
}

static int bar_fill(int percent, int width)
{
    int fill = (percent * width + 99) / 100;   // 少しでも使っていれば 1 本は出す
    return (fill > width) ? width : fill;
}

// htop のメーター: 「CPU[||||||      58%]」。数字は棒の右端に重ねる
static void put_meter(const char *label, int percent, const char *text)
{
    int text_len = (int)strlen(text);
    int fill = bar_fill(percent, BAR_WIDTH);
    put("  " C_CYAN C_BOLD);
    put(label);
    put(C_RESET "[");
    put(load_color(percent));
    for (int i = 0; i < BAR_WIDTH - text_len; i++) {
        put_char(i < fill ? '|' : ' ', 1);
    }
    put(C_RESET C_DIM);
    put(text);
    put(C_RESET "]");
}

static const char *state_name(TaskState s)
{
    switch (s) {
        case TASK_READY:      return "READY";
        case TASK_RUNNING:    return "RUNNING";
        case TASK_BLOCKED:    return "SLEEP";
        case TASK_SUSPENDED:  return "STOPPED";
        case TASK_TERMINATED: return "DEAD";
        default:              return "?";
    }
}

static const char *state_color(TaskState s)
{
    switch (s) {
        case TASK_RUNNING:    return C_GREEN C_BOLD;
        case TASK_BLOCKED:    return C_DIM;
        case TASK_SUSPENDED:  return C_YELLOW;
        case TASK_TERMINATED: return C_RED;
        default:              return "";
    }
}

// CPU 時間を htop の TIME+ と同じ「分:秒.百分の一秒」で
static void put_time(uint32_t ms)
{
    uint32_t cs = ms / 10;
    put_uint(cs / 6000, 3, false);
    put(":");
    put_uint((cs / 100) % 60, 2, true);
    put(".");
    put_uint(cs % 100, 2, true);
}

// CPU 負荷の履歴。下の行から順に 8 段階ずつ、Unicode のブロック要素で埋める
static void put_history(void)
{
    static const char *const blocks[9] = {
        " ", "\xe2\x96\x81", "\xe2\x96\x82", "\xe2\x96\x83", "\xe2\x96\x84",
        "\xe2\x96\x85", "\xe2\x96\x86", "\xe2\x96\x87", "\xe2\x96\x88",
    };
    const int levels = GRAPH_ROWS * 8;

    put("  " C_BOLD "CPU load, last ");
    put_uint(MONITOR_HISTORY_LEN * MONITOR_SAMPLE_MS / 1000, 0, false);
    put(" s" C_RESET C_DIM "  (newest at right)" C_RESET ESC_EOL);

    for (int row = GRAPH_ROWS - 1; row >= 0; row--) {
        if (row == GRAPH_ROWS - 1)  put("  100% \xe2\x94\xa4");   // ┤
        else if (row == 0)          put("    0% \xe2\x94\xa4");
        else                        put("       \xe2\x94\x82");   // │
        for (int age = MONITOR_HISTORY_LEN - 1; age >= 0; age--) {
            int v = monitor_get_history(age);
            if (v < 0) {
                put(C_DIM "\xc2\xb7" C_RESET);                     // ·（まだ無い）
                continue;
            }
            int level = (v * levels + 50) / 100;
            int cell = level - row * 8;
            if (cell < 0) cell = 0;
            if (cell > 8) cell = 8;
            put(load_color(v));
            put(blocks[cell]);
        }
        put(C_RESET ESC_EOL);
    }
}

static void put_task_row(int id)
{
    TaskState st = os_get_task_state(id);
    int pct = monitor_get_task_percent(id);
    uint32_t now = monitor_stack_now(id);
    uint32_t peak = monitor_stack_peak(id);
    uint32_t size = g_tasks[id].stack_size;

    put(" ");
    put_uint((uint32_t)id, 4, false);
    put(" ");
    put_left(os_get_task_name(id), 9);
    put(state_color(st));
    put_left(state_name(st), 8);
    put(C_RESET);
    put_uint((uint32_t)pct, 5, false);
    put("  ");
    put_uint(now, 4, false);
    put(" ");
    // 最大深さがサイズの 8 割を超えたら赤。スタックあふれの一歩手前
    if (peak * 10 > size * 8) put(C_RED C_BOLD);
    put_uint(peak, 4, false);
    put(C_RESET C_DIM "/");
    put_uint(size, 4, false);
    put(C_RESET "  ");
    put_time(os_get_task_cpu_ticks(id));
    put("  ");
    int fill = bar_fill(pct, TASK_BAR_WIDTH);
    // idle の CPU% は「暇だった割合」なので、高くても警告の色にしない
    put(id == 0 ? C_BLUE : load_color(pct));
    put_char('|', fill);
    put(C_RESET);
    put(ESC_EOL);
}

// ---- 画面 -------------------------------------------------------------------

void top_view_draw(const char *message, const char *input)
{
    len = 0;
    put(ESC_HOME);

    // 各行は 80 桁に収める（メーター 47 桁 + 右側 30 桁）。状態ごとの内訳は下の表で見える
    int n = os_get_task_count();
    int running = 0;
    uint32_t stack_peak = 0, stack_total = 0;
    for (int i = 0; i < n; i++) {
        if (os_get_task_state(i) == TASK_RUNNING) running++;
        stack_peak += monitor_stack_peak(i);
        stack_total += g_tasks[i].stack_size;
    }

    // 1 行目: CPU メーターとタスク数
    int load = monitor_get_load();
    char text[24];
    int k = fmt_uint(text, (uint32_t)load);
    text[k++] = '%';
    text[k] = '\0';
    put_meter("CPU", load, text);
    put("   " C_BOLD "Tasks: " C_RESET);
    put_uint((uint32_t)n, 0, false);
    put(", " C_GREEN);
    put_uint((uint32_t)running, 0, false);
    put(" running" C_RESET ESC_EOL);

    // 2 行目: スタックの最大深さの合計（htop の Mem の代わり）と稼働時間
    int stack_pct = (stack_total == 0) ? 0 : (int)(stack_peak * 100u / stack_total);
    k = fmt_uint(text, stack_peak);          // 「1234/5632B」
    text[k++] = '/';
    k += fmt_uint(text + k, stack_total);
    text[k++] = 'B';
    text[k] = '\0';
    put_meter("Stk", stack_pct, text);
    uint32_t up = os_get_tick() / 1000;
    put("   " C_BOLD "Uptime: " C_RESET);
    put_uint(up / 3600, 2, true);
    put(":");
    put_uint((up / 60) % 60, 2, true);
    put(":");
    put_uint(up % 60, 2, true);
    put(ESC_EOL);

    // 3 行目: スケジューラの設定
    put_char(' ', 2 + 3 + 2 + BAR_WIDTH + 3);
    put(C_BOLD "Slice: " C_RESET);
    put_uint(TIME_SLICE_MS, 0, false);
    put(" ms, sample ");
    put_uint(MONITOR_SAMPLE_MS, 0, false);
    put(" ms" ESC_EOL);
    put(ESC_EOL);

    put_history();
    put(ESC_EOL);

    // タスクの表
    put(C_HEADER "  PID NAME     STATE     CPU%   NOW  MAX/SIZE      TIME+  CPU");
    put_char(' ', 80 - 63);
    put(C_RESET ESC_EOL);
    for (int i = 0; i < n; i++) {
        put_task_row(i);
    }
    put(ESC_EOL);

    // 最後に実行したコマンドの結果
    if (message && message[0]) {
        put("  ");
        put(message);
    }
    put(ESC_EOL);

    // htop の F キー行の代わりに、打てるコマンド
    put(C_KEY "kill N" C_RESET " stop  "
        C_KEY "exec N" C_RESET " resume  "
        C_KEY "q" C_RESET " quit top" ESC_EOL);
    put(C_BOLD "> " C_RESET);
    put(input);
    put(ESC_EOS);   // 入力行より下に前の画面の残りがあれば消す

    // 出力の最後でカーソルがプロンプトの後ろに来るので、入力はそこに続く
    Serial.write((const uint8_t *)buf, (size_t)len);
}

void top_view_leave(void)
{
    Serial.print(C_RESET ESC_CLEAR);
}
