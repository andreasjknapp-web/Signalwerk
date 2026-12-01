// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: colours, fonts and small widgets (see widgets.h). Taken from the Filter program.
#include "widgets.h"
#include "fonts_embedded.h"
#include <algorithm>
#include <cmath>

namespace sw {

namespace col {
// stage 9: a calm neutral grey; colour only says what kind of signal it is (see sig*)
const ImU32 bg = rgb(17, 18, 21), panel = rgb(24, 25, 29), card = rgb(30, 32, 36), cardHi = rgb(37, 39, 45), border = rgb(45, 47, 53);
const ImU32 text = rgb(236, 237, 240), dim = rgb(142, 146, 155), faint = rgb(92, 96, 104);
const ImU32 sigIq = rgb(140, 126, 255), sigAudio = rgb(45, 212, 191), sigDecoder = rgb(250, 204, 21), sigOut = rgb(251, 146, 60), sigTool = rgb(160, 166, 178);
const ImU32 accent = rgb(45, 212, 191), accentDim = rgb(45, 212, 191, 70), pre = rgb(120, 130, 148), good = rgb(76, 201, 120), warn = rgb(240, 180, 60), bad = rgb(235, 87, 87);
ImVec4 v(ImU32 c) { return ImGui::ColorConvertU32ToFloat4(c); }
}  // namespace col

static UiFonts g_fonts;
const UiFonts& fonts() { return g_fonts; }

UiFonts setupUi(float dpi) {
    ImGuiIO& io = ImGui::GetIO();
    ImFontConfig cfg;
    cfg.FontDataOwnedByAtlas = false;
    cfg.OversampleH = 2; cfg.OversampleV = 1;
    UiFonts& f = g_fonts;
    f.body = io.Fonts->AddFontFromMemoryTTF((void*)kFontInterRegular, (int)kFontInterRegularSize, 15.f, &cfg);
    f.bold = io.Fonts->AddFontFromMemoryTTF((void*)kFontInterSemiBold, (int)kFontInterSemiBoldSize, 15.f, &cfg);
    f.mono = io.Fonts->AddFontFromMemoryTTF((void*)kFontJetBrainsMono, (int)kFontJetBrainsMonoSize, 13.f, &cfg);
    io.FontDefault = f.body;

    ImGuiStyle& st = ImGui::GetStyle();
    st = ImGuiStyle();
    st.WindowPadding = ImVec2(14, 12); st.FramePadding = ImVec2(9, 5); st.ItemSpacing = ImVec2(10, 8); st.ItemInnerSpacing = ImVec2(8, 6);
    st.WindowRounding = 0; st.ChildRounding = 8; st.FrameRounding = 6; st.PopupRounding = 6; st.GrabRounding = 6; st.ScrollbarRounding = 6;
    st.WindowBorderSize = 0; st.ChildBorderSize = 1; st.FrameBorderSize = 0; st.PopupBorderSize = 1;
    st.GrabMinSize = 12; st.ScrollbarSize = 12;
    ImVec4* c = st.Colors;
    c[ImGuiCol_Text] = col::v(col::text); c[ImGuiCol_TextDisabled] = col::v(col::faint);
    c[ImGuiCol_WindowBg] = col::v(col::bg); c[ImGuiCol_ChildBg] = col::v(col::card); c[ImGuiCol_PopupBg] = col::v(col::panel);
    c[ImGuiCol_Border] = col::v(col::border); c[ImGuiCol_BorderShadow] = ImVec4(0, 0, 0, 0);
    c[ImGuiCol_FrameBg] = col::v(col::rgb(40, 42, 48)); c[ImGuiCol_FrameBgHovered] = col::v(col::rgb(48, 50, 57)); c[ImGuiCol_FrameBgActive] = col::v(col::rgb(55, 58, 66));
    c[ImGuiCol_TitleBg] = col::v(col::panel); c[ImGuiCol_TitleBgActive] = col::v(col::panel);
    c[ImGuiCol_ScrollbarBg] = ImVec4(0, 0, 0, 0); c[ImGuiCol_ScrollbarGrab] = col::v(col::border); c[ImGuiCol_ScrollbarGrabHovered] = col::v(col::faint);
    c[ImGuiCol_SliderGrab] = col::v(col::accent); c[ImGuiCol_SliderGrabActive] = col::v(col::rgb(94, 234, 212));
    c[ImGuiCol_CheckMark] = col::v(col::accent);
    c[ImGuiCol_Button] = col::v(col::rgb(42, 44, 50)); c[ImGuiCol_ButtonHovered] = col::v(col::rgb(52, 55, 62)); c[ImGuiCol_ButtonActive] = col::v(col::rgb(62, 65, 74));
    c[ImGuiCol_Header] = col::v(col::rgb(42, 44, 50)); c[ImGuiCol_HeaderHovered] = col::v(col::rgb(52, 55, 62)); c[ImGuiCol_HeaderActive] = col::v(col::rgb(62, 65, 74));
    c[ImGuiCol_Separator] = col::v(col::border); c[ImGuiCol_Tab] = col::v(col::panel);
    st.ScaleAllSizes(dpi);
    st.FontScaleDpi = dpi;
    return f;
}

// ---------------------------------------------------------------- small widgets

namespace ui {



bool toggle(const char* id, bool* v) {
    ImGuiStyle& st = ImGui::GetStyle();
    const float h = ImGui::GetFrameHeight() * 0.78f, w = h * 1.8f;
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const float dy = (ImGui::GetFrameHeight() - h) * 0.5f;
    ImGui::InvisibleButton(id, ImVec2(w, ImGui::GetFrameHeight()));
    bool clicked = ImGui::IsItemClicked();
    if (clicked) *v = !*v;
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const bool hov = ImGui::IsItemHovered();
    const ImU32 track = *v ? col::accent : (hov ? col::rgb(72, 75, 84) : col::rgb(58, 61, 69));
    dl->AddRectFilled(ImVec2(p.x, p.y + dy), ImVec2(p.x + w, p.y + dy + h), track, h * 0.5f);
    const float r = h * 0.5f - 2.5f, cx = *v ? p.x + w - h * 0.5f : p.x + h * 0.5f;
    dl->AddCircleFilled(ImVec2(cx, p.y + dy + h * 0.5f), r, col::rgb(245, 247, 250));
    (void)st;
    return clicked;
}

void help(const char* text) {
    if (!text) return;
    ImGui::SameLine(0, 6);
    ImGui::PushStyleColor(ImGuiCol_Text, col::faint);
    ImGui::TextUnformatted("(?)");
    ImGui::PopStyleColor();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort)) {
        ImGui::BeginTooltip();
        ImGui::PushTextWrapPos(ImGui::GetFontSize() * 26.f);
        ImGui::TextUnformatted(text);
        ImGui::PopTextWrapPos();
        ImGui::EndTooltip();
    }
}

void label(const char* text) {
    ImGui::AlignTextToFramePadding();
    ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
    ImGui::TextUnformatted(text);
    ImGui::PopStyleColor();
    ImGui::SameLine(kLabelW * ImGui::GetStyle().FontScaleDpi);
    ImGui::SetNextItemWidth(-1);
}

bool sliderF(const char* text, const char* id, float* v, float lo, float hi, const char* fmt, ImGuiSliderFlags fl) {
    label(text);
    return ImGui::SliderFloat(id, v, lo, hi, fmt, fl | ImGuiSliderFlags_AlwaysClamp);
}

bool sliderI(const char* text, const char* id, int* v, int lo, int hi, const char* fmt) {
    label(text);
    return ImGui::SliderInt(id, v, lo, hi, fmt, ImGuiSliderFlags_AlwaysClamp);
}

bool percent(const char* text, const char* id, float* v01) {
    float p = *v01 * 100.f;
    label(text);
    const bool ch = ImGui::SliderFloat(id, &p, 0.f, 100.f, "%.0f %%", ImGuiSliderFlags_AlwaysClamp);
    if (ch) *v01 = p / 100.f;
    return ch;
}

bool comboI(const char* text, const char* id, int* v, const char* const* names, int n) {
    label(text);
    return ImGui::Combo(id, v, names, n);
}

// a section inside a card: switch, name, explanation; the controls below it are greyed out while it is off
bool sectionBegin(const char* id, const char* name, bool* on, const char* helpText) {
    ImFont* bold = fonts().bold;
    ImGui::PushID(id);
    const bool ch = toggle("##on", on);
    ImGui::SameLine(0, 10);
    ImGui::AlignTextToFramePadding();
    ImGui::PushFont(bold, 0.f);
    ImGui::TextUnformatted(name);
    ImGui::PopFont();
    help(helpText);
    ImGui::Indent(ImGui::GetFrameHeight() * 1.8f + 10.f);
    ImGui::BeginDisabled(!*on);
    return ch;
}
void sectionEnd() {
    ImGui::EndDisabled();
    ImGui::Unindent(ImGui::GetFrameHeight() * 1.8f + 10.f);
    ImGui::PopID();
    ImGui::Dummy(ImVec2(0, 2));
}

void chip(const char* text, ImU32 c, bool filled) {
    const ImVec2 ts = ImGui::CalcTextSize(text);
    const ImVec2 pad(9, 3), p = ImGui::GetCursorScreenPos();
    const ImVec2 sz(ts.x + pad.x * 2, ts.y + pad.y * 2);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec4 cv = ImGui::ColorConvertU32ToFloat4(c);
    if (filled) dl->AddRectFilled(p, ImVec2(p.x + sz.x, p.y + sz.y), ImGui::ColorConvertFloat4ToU32(ImVec4(cv.x, cv.y, cv.z, 0.18f)), sz.y * 0.5f);
    dl->AddRect(p, ImVec2(p.x + sz.x, p.y + sz.y), ImGui::ColorConvertFloat4ToU32(ImVec4(cv.x, cv.y, cv.z, 0.55f)), sz.y * 0.5f);
    dl->AddText(ImVec2(p.x + pad.x, p.y + pad.y), c, text);
    ImGui::Dummy(sz);
}

void heading(const char* text) {
    ImGui::PushFont(fonts().bold, 0.f);
    ImGui::TextUnformatted(text);
    ImGui::PopFont();
}

}  // namespace ui
}  // namespace sw
