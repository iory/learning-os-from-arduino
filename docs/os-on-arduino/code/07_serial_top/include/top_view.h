// top_view.h — htop 風の画面をシリアル端末に描く（第7章 シリアル top 版）

#ifndef TOP_VIEW_H
#define TOP_VIEW_H

// 画面全体を描き直す。message は最後に実行したコマンドの結果（空なら出さない）、
// input はプロンプトの後ろに描き直す入力途中の文字列
void top_view_draw(const char *message, const char *input);

// top を抜けるときに呼ぶ。色を戻し、画面を消す
void top_view_leave(void);

#endif // TOP_VIEW_H
