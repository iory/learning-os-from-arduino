# 07_serial_top — LED マトリクスの代わりに、端末へ htop 風の画面を出す

第7章の、**書籍には載っていない**派生版です。`07_led_matrix_v2` と同じカーネル・
タスクのまま、LED マトリクスの代わりに PC の端末を表示装置にします。マトリクスの
無い **UNO R4 Minima** でも、第7章の「OS の中で何が起きているかを見る」ができます。
UNO R4 WiFi でも同じように動きます。

![UNO R4 Minima の実機で 07_serial_top を動かし、kill / exec で CPU の棒と履歴グラフが動く様子](../../docs/ja/source/_static/ch07_serial_top.gif)

## 書き込む

```bash
cd build-your-own-arduino-rtos/code
uv run pio run -d 07_serial_top -e uno_r4_minima -t upload   # WiFi なら -e uno_r4_wifi
uv run pio device monitor -d 07_serial_top
```

`-d 07_serial_top` を付けると、`platformio.ini` の `monitor_filters = direct` が効きます。
付けないと `pio device monitor` は既定のフィルタで ESC を `␛` という文字に置き換えるので、
画面が崩れます。ANSI の色と UTF-8 が出せる端末が要ります（macOS の
ターミナル、`screen` など）。80 桁 × 24 行に収まるようにしてあります。
シリアルを開くまで起動しない（`setup()` の `while (!Serial)`）のは他の章と同じです。

## 画面

起動するとすぐ、この画面が 0.5 秒ごとに描き直されます（UNO R4 Minima の実機で
`kill 3` を打った直後に端末へ出たもの。実際は色付き）。

```text
  CPU[||||||||                             20%]   Tasks: 6, 1 running
  Stk[|||||||||||                    880/3328B]   Uptime: 00:00:07
                                                  Slice: 10 ms, sample 500 ms

  CPU load, last 30 s  (newest at right)
  100% ┤············································
       │············································█▆▆▆▆▆▆▆▆▆▆▃
    0% ┤············································████████████▅▅▅▅

  PID NAME     STATE     CPU%   NOW  MAX/SIZE      TIME+  CPU
    0 idle     READY      80    68   68/ 256    0:04.00  ||||||||||
    1 LED      SLEEP       0   100  100/ 512    0:00.00
    2 Light    SLEEP      20   108  108/ 512    0:01.34  |||
    3 Heavy    STOPPED     0    76   76/ 512    0:02.24
    4 Shell    RUNNING     0   120  360/1024    0:00.00
    5 Monitor  SLEEP       0   132  168/ 512    0:00.00

  Task 3 (Heavy) suspended.
kill N stop  exec N resume  q quit top
>
```

| 場所 | 中身 |
|---|---|
| `CPU[...]` | CPU 全体の負荷（idle 以外）。50% 以上で黄、80% 以上で赤 |
| `Stk[...]` | 全タスクのスタックの最大深さの合計 / 割り当てた合計。htop の `Mem` の代わり |
| `CPU load` | CPU 全体の負荷の履歴。0.5 秒ごとに 1 列、右が最新。`·` はまだ測っていない所 |
| `CPU%` | 直近 0.5 秒のうち、そのタスクが使った割合 |
| `NOW` | いまのスタックの深さ [byte] |
| `MAX/SIZE` | スタックの最大深さ / 割り当てたサイズ [byte]。8 割を超えると赤 |
| `TIME+` | 起動からそのタスクが使った CPU 時間（分:秒.百分の一秒） |

## 打てるコマンド

| コマンド | 動き |
|---|---|
| `kill N` / `exec N` | タスク N を止める / 再開する。結果は画面の下に残る |
| `q` / `top` | top を抜けて普通のシェルに戻る。`top` でまた入る |
| `ps` / `info` / `help` | top を抜けてから、いつもの表を出す |

| 操作 | CPU 全体（Minima 実機） |
|---|---|
| 起動直後 | 約 58%（Light 16%、Heavy 42%） |
| `kill 3` | 約 20%（Light だけ） |
| `exec 3` | 元に戻る |

## しくみ

- **計測（`os_monitor.cpp`）**: `Monitor` タスクが 0.5 秒ごとに、タスクごとの
  `cpu_ticks`（SysTick のたびに走っていたタスクへ 10 ms ずつ足される）の差分を取ります。
  数え方は `07_led_matrix_v2` の `os_display.cpp` と同じです。
- **スタックの最大深さ**: `Monitor` が最初に動いたとき、各タスクのスタックの
  未使用部分（保存された SP より下）を `0xDEADBEEF` で塗ります。塗りが剥げている
  所までが使われた深さです（stack painting）。塗る前に使った深さは数えないので、
  起動直後の最大値は小さめに出ることがあります。
- **描画（`top_view.cpp`）**: 画面全体を 4 KB のバッファに組み立ててから
  `Serial.write()` 1 回で送ります。描き直しのたびに全消去 (`ESC[2J`) すると
  ちらつくので、カーソルを左上に戻して (`ESC[H`) 上書きし、各行の末尾だけを
  消します (`ESC[K`)。シェルのスタックは 1 KB しかないので、数百バイトのスタックを
  使う `snprintf` は使わず、小さな整形関数で書き足しています。

## 見えないもの

- `Shell` と `LED` の CPU% は 0 のままです。SysTick（10 ms ごと）の瞬間に走っていた
  タスクにだけ CPU 時間を足す数え方なので、tick と tick の間に終わる短い仕事は
  数えられません（第7章のコラム「`top` と `htop`」と同じ理由）。画面を描く
  コストも同じ理由で Shell の欄には出ません。
