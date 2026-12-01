// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: colours, fonts and the small widgets every module card uses (switches, labelled sliders, sections, chips).
#pragma once
#include "imgui.h"

namespace sw {

namespace col {
constexpr ImU32 rgb(int r, int g, int b, int a = 255) { return IM_COL32(r, g, b, a); }
extern const ImU32 bg, panel, card, cardHi, border, text, dim, faint, accent, accentDim, pre, good, warn, bad;
extern const ImU32 sigIq, sigAudio, sigDecoder, sigOut, sigTool;   // the kinds of signal (stage 9)
ImVec4 v(ImU32 c);
}  // namespace col

struct UiFonts {
    ImFont* body = nullptr;
    ImFont* bold = nullptr;
    ImFont* mono = nullptr;
};
UiFonts setupUi(float dpiScale);
const UiFonts& fonts();

namespace ui {
constexpr float kLabelW = 170.f;
bool toggle(const char* id, bool* v);
void help(const char* text);
void label(const char* text);
bool sliderF(const char* text, const char* id, float* v, float lo, float hi, const char* fmt, ImGuiSliderFlags fl = 0);
bool sliderI(const char* text, const char* id, int* v, int lo, int hi, const char* fmt = "%d");
bool percent(const char* text, const char* id, float* v01);
bool comboI(const char* text, const char* id, int* v, const char* const* names, int n);
template <class E> bool combo(const char* text, const char* id, E* v, const char* const* names, int n) {
    int i = (int)*v;
    const bool ch = comboI(text, id, &i, names, n);
    if (ch) *v = (E)i;
    return ch;
}
bool sectionBegin(const char* id, const char* name, bool* on, const char* helpText);
void sectionEnd();
void chip(const char* text, ImU32 c, bool filled);
void heading(const char* text);
}  // namespace ui

}  // namespace sw
