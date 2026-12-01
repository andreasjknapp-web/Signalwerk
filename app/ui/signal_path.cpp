// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk stage 9: the signal-path view ("Bühne + Signalweg").
//   - below: the chain as rows of cards; the order is the connection, branches are rows of their own under the module they come from
//   - above: the stage, the selected module large (its main view and its settings beside it), a big frequency for receivers and SDRs
//   - left: the library, one button per group; a module from it goes behind the selected one
// The cables stay what they always were: this view only lays them out and edits them (core/chain.h). The rack view shows the same chain.
#include "rack_ui.h"
#include "core/chain.h"
#include "core/rigctl.h"
#include "modules/modules.h"
#include "imgui_internal.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace sw {
namespace {

// the groups of the library: label in the rail, registry categories, colour
struct Group { const char* label; std::vector<std::string> cats; ImU32 colour; };
const std::vector<Group>& groups() {
    static const std::vector<Group> g = {
        {"Quellen", {"Quellen"}, col::sigIq},
        {"Bearbeiten", {"Signalbearbeitung"}, col::sigAudio},
        {"Werkzeuge", {"Werkzeuge"}, col::sigTool},
        {"Messen", {"Messgeräte", "Störungssuche"}, col::sigTool},
        {"Decoder", {"Decoder"}, col::sigDecoder},
        {"Ziele", {"Ziele"}, col::sigOut},
    };
    return g;
}

// the cut of a text to a width, with an ellipsis
std::string fit(std::string t, float maxW) {
    if (ImGui::CalcTextSize(t.c_str()).x <= maxW) return t;
    while (t.size() > 2 && ImGui::CalcTextSize((t + "…").c_str()).x > maxW) {
        t.pop_back();
        while (!t.empty() && ((unsigned char)t.back() & 0xC0) == 0x80) t.pop_back();
    }
    return t + "…";
}

// a module's status, split for a card: the main value large, the rest small ("7.1500 MHz  ±512 kHz" -> "7.1500 MHz" + "±512 kHz")
void splitStatus(const std::string& st, std::string& big, std::string& small) {
    size_t cut = std::string::npos, skip = 0;
    for (const char* sep : {"  ·  ", " · ", "  ", " – "}) {
        const size_t p = st.find(sep);
        if (p != std::string::npos && p > 0 && (cut == std::string::npos || p < cut)) { cut = p; skip = std::char_traits<char>::length(sep); }
    }
    if (cut == std::string::npos) { big = st; small.clear(); return; }
    big = st.substr(0, cut);
    small = st.substr(cut + skip);
    while (!small.empty() && small.front() == ' ') small.erase(small.begin());
}

// 7150000 -> "7.150,000 kHz"
std::string fmtKhz(double hz) {
    const long long h = std::llround(hz);
    const long long khz = h / 1000, frac = std::llabs(h % 1000);
    std::string k = std::to_string(khz), g;
    for (size_t i = 0; i < k.size(); i++) { if (i && (k.size() - i) % 3 == 0) g += '.'; g += k[i]; }
    char t[48]; std::snprintf(t, sizeof t, "%s,%03lld kHz", g.c_str(), frac);
    return t;
}

void arrow(ImDrawList* dl, ImVec2 a, ImVec2 b, ImU32 c, float dpi) {
    dl->AddLine(a, ImVec2(b.x - 6 * dpi, b.y), c, 2 * dpi);
    dl->AddTriangleFilled(ImVec2(b.x - 8 * dpi, b.y - 5 * dpi), b, ImVec2(b.x - 8 * dpi, b.y + 5 * dpi), c);
}

}  // namespace

ImU32 RackUi::sigColour(Module* m) const {
    const ModuleInfo* info = findModuleType(m->typeId());
    if (info) {
        if (info->category == "Decoder") return col::sigDecoder;
        if (info->category == "Ziele") return col::sigOut;
    }
    const auto outs = m->outputs();
    const auto ins = m->inputs();
    const PortType t = !outs.empty() ? outs[0].type : !ins.empty() ? ins[0].type : PortType::Audio;
    return t == PortType::IQ ? col::sigIq : col::sigAudio;
}

// ---------------------------------------------------------------- the library (popup content)
void RackUi::libraryList(const std::vector<std::string>& cats, int anchor) {
    for (const auto& t : moduleTypes()) {
        if (std::find(cats.begin(), cats.end(), t.category) == cats.end()) continue;
        if (ImGui::MenuItem(t.name.c_str())) {
            std::string note;
            // a source starts a row of its own; everything else goes behind the anchor
            Module* probe = t.make ? t.make() : nullptr;
            const bool source = probe && probe->inputs().empty();
            delete probe;
            if (Module* m = insertAfter(rack_, source ? 0 : anchor, t.typeId, &note)) {
                selected = m->id;
                notify(note.empty() ? t.name + " hinzugefügt" : t.name + " hinzugefügt – " + note);
            }
        }
        if (ImGui::IsItemHovered() && !t.description.empty()) ImGui::SetTooltip("%s", t.description.c_str());
    }
}
void RackUi::libraryMenu(int anchor) {
    for (const Group& g : groups()) {
        if (!ImGui::BeginMenu(g.label)) continue;
        libraryList(g.cats, anchor);
        ImGui::EndMenu();
    }
}

void RackUi::rail(float h) {
    const float dpi = ImGui::GetStyle().FontScaleDpi;
    const float w = 76 * dpi;
    ImGui::PushStyleColor(ImGuiCol_ChildBg, col::bg);
    ImGui::BeginChild("##rail", ImVec2(w, h), ImGuiChildFlags_None, ImGuiWindowFlags_NoScrollbar);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 p0 = ImGui::GetWindowPos();
    dl->AddLine(ImVec2(p0.x + w - 1, p0.y), ImVec2(p0.x + w - 1, p0.y + h), col::border);
    float y = p0.y + 18 * dpi;
    for (size_t i = 0; i < groups().size(); i++) {
        const Group& g = groups()[i];
        const ImVec2 a(p0.x + 16 * dpi, y), b(p0.x + w - 17 * dpi, y + 42 * dpi);
        ImGui::SetCursorScreenPos(a);
        ImGui::PushID((int)i);
        const bool click = ImGui::InvisibleButton("##g", ImVec2(b.x - a.x, b.y - a.y + 18 * dpi));
        const bool hov = ImGui::IsItemHovered();
        dl->AddRectFilled(a, b, hov ? col::cardHi : col::card, 10 * dpi);
        const ImVec2 c((a.x + b.x) * 0.5f, (a.y + b.y) * 0.5f);
        dl->AddCircle(c, 6.5f * dpi, g.colour, 0, 2 * dpi);
        ImGui::PushFont(nullptr, ImGui::GetStyle().FontSizeBase * 0.72f);
        const ImVec2 ts = ImGui::CalcTextSize(g.label);
        dl->AddText(ImVec2(c.x - ts.x * 0.5f, b.y + 4 * dpi), hov ? col::text : col::dim, g.label);
        ImGui::PopFont();
        if (click) ImGui::OpenPopup("##grp");
        if (hov) ImGui::SetTooltip("%s: Modul hinter „%s“ einfügen", g.label, selected && rack_.find(selected) ? rack_.find(selected)->title.c_str() : "…");
        if (ImGui::BeginPopup("##grp")) {
            ImGui::PushFont(fonts().bold, 0.f); ImGui::TextUnformatted(g.label); ImGui::PopFont();
            ImGui::Separator();
            libraryList(g.cats, selected);
            ImGui::EndPopup();
        }
        ImGui::PopID();
        y += 72 * dpi;
    }
    // the rack view for experts
    {
        const ImVec2 a(p0.x + 16 * dpi, p0.y + h - 74 * dpi), b(p0.x + w - 17 * dpi, p0.y + h - 32 * dpi);
        ImGui::SetCursorScreenPos(a);
        const bool click = ImGui::InvisibleButton("##rackv", ImVec2(b.x - a.x, b.y - a.y + 18 * dpi));
        const bool hov = ImGui::IsItemHovered();
        dl->AddRect(a, b, hov ? col::dim : col::border, 10 * dpi, 0, 1.f * dpi);
        const ImVec2 c((a.x + b.x) * 0.5f, (a.y + b.y) * 0.5f);
        for (int k = 0; k < 3; k++) dl->AddRectFilled(ImVec2(c.x - 9 * dpi + k * 6.5f * dpi, c.y - 4 * dpi), ImVec2(c.x - 5 * dpi + k * 6.5f * dpi, c.y + 4 * dpi), col::dim, 1.f);
        ImGui::PushFont(nullptr, ImGui::GetStyle().FontSizeBase * 0.72f);
        const ImVec2 ts = ImGui::CalcTextSize("Rack");
        dl->AddText(ImVec2(c.x - ts.x * 0.5f, b.y + 4 * dpi), col::dim, "Rack");
        ImGui::PopFont();
        if (hov) ImGui::SetTooltip("Rack-Ansicht: Module frei anordnen und verkabeln");
        if (click) s_.view = 1;
    }
    ImGui::EndChild();
    ImGui::PopStyleColor();
}

// ---------------------------------------------------------------- the big frequency (receiver, SDR): mouse wheel on a digit tunes
void RackUi::freqDisplay(RigTarget* t, ImDrawList* dl, ImVec2 at, float size) {
    const float dpi = ImGui::GetStyle().FontScaleDpi;
    const double hz = t->rigFreq();
    char raw[32];
    std::snprintf(raw, sizeof raw, "%.0f", std::max(0.0, std::round(hz)));
    std::string digits = raw;
    while (digits.size() < 7) digits = "0" + digits;
    ImGui::PushFont(fonts().mono, size);
    const float dw = ImGui::CalcTextSize("0").x, dotW = ImGui::CalcTextSize(".").x * 0.8f, th = ImGui::GetFontSize();
    float x = at.x;
    const int n = (int)digits.size();
    const ImGuiIO& io = ImGui::GetIO();
    bool leading = true;
    for (int i = 0; i < n; i++) {
        const int place = n - 1 - i;   // 10^place
        const char ch[2] = {digits[(size_t)i], 0};
        if (ch[0] != '0') leading = false;
        if (place == 0) leading = false;
        const ImVec2 a(x, at.y), b(x + dw, at.y + th);
        const bool hov = ImGui::IsMouseHoveringRect(a, b) && ImGui::IsWindowHovered(ImGuiHoveredFlags_ChildWindows);
        dl->AddText(a, leading ? col::faint : col::text, ch);
        if (hov) {
            dl->AddLine(ImVec2(a.x + 1, b.y + 2 * dpi), ImVec2(b.x - 1, b.y + 2 * dpi), col::accent, 2 * dpi);
            double step = std::pow(10.0, place);
            int dir = 0;
            if (io.MouseWheel > 0) dir = 1;
            if (io.MouseWheel < 0) dir = -1;
            if (ImGui::IsMouseClicked(ImGuiMouseButton_Left)) dir = io.MousePos.y < (a.y + b.y) * 0.5f ? 1 : -1;
            if (dir) {
                std::string why;
                const double nf = std::max(1.0, hz + dir * step);
                if (!t->rigSetFreq(nf, &why) && !why.empty()) notify(why);
                rack_.changed.store(true);
            }
            ImGui::SetTooltip("Mausrad oder Klick oben/unten: ±%s", place >= 6 ? (std::to_string((long long)(step / 1e6)) + " MHz").c_str() : place >= 3 ? (std::to_string((long long)(step / 1e3)) + " kHz").c_str() : (std::to_string((long long)step) + " Hz").c_str());
        }
        x += dw;
        if (place > 0 && place % 3 == 0) { dl->AddText(ImVec2(x - dotW * 0.1f, at.y), leading ? col::faint : col::dim, "."); x += dotW; }
    }
    ImGui::PopFont();
    dl->AddText(ImVec2(x + 8 * dpi, at.y + th - ImGui::GetFontSize() - 4 * dpi), col::dim, "Hz");
    freqRight_ = x + 8 * dpi + ImGui::CalcTextSize("Hz").x;
}

// ---------------------------------------------------------------- the stage
void RackUi::stage(float w, float h) {
    const float dpi = ImGui::GetStyle().FontScaleDpi;
    Module* m = selected ? rack_.find(selected) : nullptr;
    ImGui::PushStyleColor(ImGuiCol_ChildBg, col::panel);
    ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, 14 * dpi);
    ImGui::BeginChild("##stage", ImVec2(w, h), ImGuiChildFlags_None, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 p0 = ImGui::GetWindowPos();
    const float pad = 22 * dpi;
    if (!m) {
        const char* t1 = rack_.modules().empty() ? "Noch keine Module" : "Kein Modul gewählt";
        const char* t2 = rack_.modules().empty() ? "Links eine Quelle wählen – zum Beispiel „Audioeingang“ für ein Radio oder „RTL-SDR-Stick“."
                                                 : "Unten im Signalweg ein Modul anklicken: Es erscheint hier groß.";
        ImGui::PushFont(fonts().bold, ImGui::GetStyle().FontSizeBase * 1.4f);
        const ImVec2 s1 = ImGui::CalcTextSize(t1);
        dl->AddText(ImVec2(p0.x + (w - s1.x) * 0.5f, p0.y + h * 0.42f), col::text, t1);
        ImGui::PopFont();
        const ImVec2 s2 = ImGui::CalcTextSize(t2);
        dl->AddText(ImVec2(p0.x + (w - s2.x) * 0.5f, p0.y + h * 0.42f + s1.y + 12 * dpi), col::dim, t2);
        ImGui::EndChild();
        ImGui::PopStyleVar();
        ImGui::PopStyleColor();
        return;
    }
    const ModuleInfo* info = findModuleType(m->typeId());
    const ImU32 sc = sigColour(m);
    // ---- header: kind, name, status; on the right on/off and remove
    float y = p0.y + 18 * dpi;
    {
        std::string kind = info ? info->name : m->typeId();
        for (size_t i = 0; i < kind.size(); i++) {
            unsigned char c = (unsigned char)kind[i];
            if (c >= 'a' && c <= 'z') kind[i] = (char)(c - 32);
            else if (c == 0xC3 && i + 1 < kind.size()) { unsigned char d = (unsigned char)kind[i + 1]; if (d >= 0xA0 && d <= 0xBE && d != 0xB7) kind[i + 1] = (char)(d - 0x20); i++; }
        }
        ImGui::PushFont(fonts().bold, ImGui::GetStyle().FontSizeBase * 0.74f);
        dl->AddText(ImVec2(p0.x + pad, y), sc, kind.c_str());
        ImGui::PopFont();
    }
    y += 16 * dpi;
    RigTarget* rig = dynamic_cast<RigTarget*>(m);
    float headH;
    if (rig) {
        // a receiver / SDR: the frequency is the headline
        freqDisplay(rig, dl, ImVec2(p0.x + pad, y), ImGui::GetStyle().FontSizeBase * 2.9f);
        const std::string mode = rig->rigMode();
        float x = freqRight_ + 18 * dpi;
        const bool showMode = std::string(m->typeId()) == "receiver";
        if (showMode) {
            const ImVec2 ms = ImGui::CalcTextSize(mode.c_str());
            dl->AddRectFilled(ImVec2(x, y + 14 * dpi), ImVec2(x + ms.x + 20 * dpi, y + 14 * dpi + ms.y + 10 * dpi), col::cardHi, 6 * dpi);
            ImGui::PushFont(fonts().bold, 0.f);
            dl->AddText(ImVec2(x + 10 * dpi, y + 19 * dpi), col::sigAudio, mode.c_str());
            ImGui::PopFont();
            x += ms.x + 34 * dpi;
        }
        std::string st = m->bypass.load() ? "umgangen" : m->status();
        dl->AddText(ImVec2(x, y + 19 * dpi), col::dim, fit(st, p0.x + w - 260 * dpi - x).c_str());
        dl->AddText(ImVec2(p0.x + pad, y + 50 * dpi), col::faint, m->title.c_str());
        headH = 92 * dpi;
    } else {
        if (renameId_ == m->id) {
            ImGui::SetCursorScreenPos(ImVec2(p0.x + pad, y));
            ImGui::SetNextItemWidth(320 * dpi);
            ImGui::SetKeyboardFocusHere();
            if (ImGui::InputText("##rename", renameBuf_, sizeof renameBuf_, ImGuiInputTextFlags_EnterReturnsTrue | ImGuiInputTextFlags_AutoSelectAll)) {
                if (renameBuf_[0]) { m->title = renameBuf_; rack_.changed.store(true); }
                renameId_ = 0;
            }
            if (ImGui::IsItemDeactivated()) renameId_ = 0;
        } else {
            ImGui::PushFont(fonts().bold, ImGui::GetStyle().FontSizeBase * 1.6f);
            dl->AddText(ImVec2(p0.x + pad, y), col::text, m->title.c_str());
            const ImVec2 ts = ImGui::CalcTextSize(m->title.c_str());
            ImGui::PopFont();
            ImGui::SetCursorScreenPos(ImVec2(p0.x + pad, y));
            if (ImGui::InvisibleButton("##title", ts)) { renameId_ = m->id; std::snprintf(renameBuf_, sizeof renameBuf_, "%s", m->title.c_str()); }
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("Klicken zum Umbenennen");
        }
        const std::string st = m->bypass.load() ? "umgangen – das Signal geht unverändert durch" : m->status();
        dl->AddText(ImVec2(p0.x + pad, y + 34 * dpi), m->hasProblem() ? col::bad : col::dim, fit(st, w - 300 * dpi).c_str());
        headH = 74 * dpi;
    }
    // right: on/off, remove
    {
        const float bw = ImGui::CalcTextSize("Entfernen").x + 24 * dpi;
        ImGui::SetCursorScreenPos(ImVec2(p0.x + w - pad - bw, p0.y + 16 * dpi));
        ImGui::PushStyleColor(ImGuiCol_Button, col::rgb(0, 0, 0, 0));
        ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
        if (ImGui::Button("Entfernen", ImVec2(bw, 0))) pendingRemove_ = m->id;
        ImGui::PopStyleColor(2);
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("Modul entfernen – die Kette schließt sich wieder");
        if (m->canBypass()) {
            bool on = !m->bypass.load();
            ImGui::SetCursorScreenPos(ImVec2(p0.x + w - pad - bw - 120 * dpi, p0.y + 18 * dpi));
            if (ui::toggle("##stbyp", &on)) { m->bypass.store(!on); rack_.changed.store(true); }
            ImGui::SameLine(0, 8 * dpi);
            ImGui::AlignTextToFramePadding();
            ImGui::TextColored(col::v(on ? col::text : col::dim), on ? "Ein" : "Umgangen");
        }
    }
    // ---- body: the big view and the settings beside it, or the settings with the description beside them
    const float bodyY = p0.y + 18 * dpi + 16 * dpi + headH;
    const float bodyH = p0.y + h - pad * 0.8f - bodyY;
    const float setW = std::clamp(w * 0.27f, 300 * dpi, 400 * dpi);
    ImGui::BeginDisabled(m->bypass.load() && m->canBypass());
    if (m->hasStage()) {
        const float vw = w - 2 * pad - setW - 18 * dpi;
        ImGui::SetCursorScreenPos(ImVec2(p0.x + pad, bodyY));
        ImGui::PushID(m->id);
        if (m->drawStage(vw, bodyH)) rack_.changed.store(true);
        ImGui::PopID();
        dl->AddLine(ImVec2(p0.x + w - pad - setW - 1, bodyY), ImVec2(p0.x + w - pad - setW - 1, bodyY + bodyH), col::border);
        ImGui::SetCursorScreenPos(ImVec2(p0.x + w - pad - setW + 12 * dpi, bodyY));
        ImGui::BeginChild("##stset", ImVec2(setW - 12 * dpi, bodyH), ImGuiChildFlags_None, 0);
        m->onStage = true;
        ImGui::PushID(m->id);
        if (m->drawSettings()) rack_.changed.store(true);
        ImGui::PopID();
        m->onStage = false;
        ImGui::EndChild();
    } else {
        const float sw = std::min(w - 2 * pad - setW - 24 * dpi, 760 * dpi);
        ImGui::SetCursorScreenPos(ImVec2(p0.x + pad, bodyY));
        ImGui::BeginChild("##stset", ImVec2(sw, bodyH), ImGuiChildFlags_None, 0);
        m->onStage = true;
        ImGui::PushID(m->id);
        if (m->drawSettings()) rack_.changed.store(true);
        ImGui::PopID();
        m->onStage = false;
        ImGui::EndChild();
        // beside: what the module does, its connections
        ImGui::SetCursorScreenPos(ImVec2(p0.x + w - pad - setW + 12 * dpi, bodyY));
        ImGui::BeginChild("##stinfo", ImVec2(setW - 12 * dpi, bodyH), ImGuiChildFlags_None, 0);
        dl->AddLine(ImVec2(p0.x + w - pad - setW - 1, bodyY), ImVec2(p0.x + w - pad - setW - 1, bodyY + bodyH), col::border);
        ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
        if (info) ImGui::TextWrapped("%s", info->description.c_str());
        ImGui::PopStyleColor();
        ImGui::Spacing();
        Module* f = rack_.feederOf(m->id, 0);
        ImGui::PushStyleColor(ImGuiCol_Text, col::faint);
        if (!m->inputs().empty()) ImGui::TextWrapped("Eingang: %s", f ? f->title.c_str() : "nicht verbunden");
        ImGui::PopStyleColor();
        ImGui::EndChild();
    }
    ImGui::EndDisabled();
    ImGui::EndChild();
    ImGui::PopStyleVar();
    ImGui::PopStyleColor();
}

// ---------------------------------------------------------------- the signal path
void RackUi::lanesArea(float w, float h) {
    const float dpi = ImGui::GetStyle().FontScaleDpi;
    const float cw = 186 * dpi, ch = 104 * dpi, gx = 30 * dpi, gy = 22 * dpi, x0 = 2 * dpi, top = 30 * dpi;
    ImGui::PushStyleColor(ImGuiCol_ChildBg, col::bg);
    ImGui::BeginChild("##lanes", ImVec2(w, h), ImGuiChildFlags_None, ImGuiWindowFlags_HorizontalScrollbar);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 o = ImGui::GetCursorScreenPos();
    ImGui::PushFont(fonts().bold, ImGui::GetStyle().FontSizeBase * 0.72f);
    dl->AddText(ImVec2(o.x + x0, o.y + 6 * dpi), col::faint, "SIGNALWEG");
    ImGui::PopFont();
    ImGui::PushFont(nullptr, ImGui::GetStyle().FontSizeBase * 0.82f);
    dl->AddText(ImVec2(o.x + x0 + 82 * dpi, o.y + 5 * dpi), col::faint, "Klick: groß zeigen  ·  Rechtsklick: einfügen, verschieben, umgehen, entfernen  ·  links: Module aus der Bibliothek");
    ImGui::PopFont();

    lanes_ = layoutLanes(rack_);
    // where each card is
    std::map<int, ImVec2> pos;
    std::vector<float> laneX(lanes_.size(), 0.f);
    float maxX = 0, maxY = 0;
    for (size_t li = 0; li < lanes_.size(); li++) {
        const Lane& L = lanes_[li];
        float sx = x0;
        if (L.parent && pos.count(L.parent)) sx = pos[L.parent].x - o.x + 56 * dpi;
        laneX[li] = sx;
        const float yy = top + li * (ch + gy);
        for (size_t i = 0; i < L.ids.size(); i++) pos[L.ids[i]] = ImVec2(o.x + sx + i * (cw + gx), o.y + yy);
        maxX = std::max(maxX, sx + L.ids.size() * (cw + gx) + 18 * dpi);
        maxY = std::max(maxY, yy + ch);
    }
    // connections first (under the cards)
    for (size_t li = 0; li < lanes_.size(); li++) {
        const Lane& L = lanes_[li];
        for (size_t i = 0; i + 1 < L.ids.size(); i++) {
            const ImVec2 a = pos[L.ids[i]], b = pos[L.ids[i + 1]];
            arrow(dl, ImVec2(a.x + cw + 4 * dpi, a.y + ch * 0.5f), ImVec2(b.x - 4 * dpi, b.y + ch * 0.5f), sigColour(rack_.find(L.ids[i])) == col::sigIq ? col::sigIq : col::sigAudio, dpi);
        }
        if (L.parent && pos.count(L.parent) && !L.ids.empty()) {
            const ImVec2 pp = pos[L.parent], fb = pos[L.ids[0]];
            Module* pm = rack_.find(L.parent);
            const ImU32 c = pm && sigColour(pm) == col::sigIq ? col::sigIq : col::sigAudio;
            const ImVec2 s(pp.x + 26 * dpi, pp.y + ch);
            dl->AddCircleFilled(s, 4 * dpi, c);
            dl->AddLine(s, ImVec2(s.x, fb.y + ch * 0.5f), c, 2 * dpi);
            arrow(dl, ImVec2(s.x, fb.y + ch * 0.5f), ImVec2(fb.x - 4 * dpi, fb.y + ch * 0.5f), c, dpi);
        }
    }
    // the cards
    int menuFor = 0;
    for (Module* m : rack_.modules()) {
        if (!pos.count(m->id)) continue;
        const ImVec2 a = pos[m->id], b(a.x + cw, a.y + ch);
        const bool sel = m->id == selected, problem = m->hasProblem(), off = m->bypass.load() || m->abBypass.load();
        const ImU32 sc = sigColour(m);
        ImGui::PushID(m->id);
        ImGui::SetCursorScreenPos(a);
        ImGui::SetNextItemAllowOverlap();
        ImGui::InvisibleButton("##card", ImVec2(cw, ch), ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight);
        const bool hov = ImGui::IsItemHovered();
        if (ImGui::IsItemClicked(ImGuiMouseButton_Left)) selected = m->id;
        if (ImGui::IsItemClicked(ImGuiMouseButton_Right)) { selected = m->id; menuFor = m->id; }
        dl->AddRectFilled(a, b, sel ? col::cardHi : hov ? col::rgb(34, 36, 41) : col::card, 12 * dpi);
        dl->AddRect(a, b, problem ? col::bad : sel ? col::text : col::border, 12 * dpi, 0, (sel || problem ? 2.f : 1.f) * dpi);
        dl->AddRectFilled(ImVec2(a.x + 14 * dpi, a.y + 16 * dpi), ImVec2(a.x + 22 * dpi, a.y + 24 * dpi), off ? col::faint : sc, 2 * dpi);
        ImGui::PushFont(fonts().bold, 0.f);
        dl->AddText(ImVec2(a.x + 30 * dpi, a.y + 11 * dpi), off ? col::faint : col::text, fit(m->title, cw - (m->canBypass() ? 86 : 44) * dpi).c_str());
        ImGui::PopFont();
        if (m->canBypass()) {
            ImGui::SetCursorScreenPos(ImVec2(b.x - 50 * dpi, a.y + 10 * dpi));
            bool on = !off;
            if (ui::toggle("##on", &on)) { m->bypass.store(!on); rack_.changed.store(true); }
            if (ImGui::IsItemHovered()) ImGui::SetTooltip(on ? "Ein (Klick: umgehen)" : "Umgangen (Klick: einschalten)");
        }
        std::string big, small;
        splitStatus(m->abBypass.load() ? "Vorher: aus" : off ? "umgangen" : m->status(), big, small);
        if (RigTarget* rt = off ? nullptr : dynamic_cast<RigTarget*>(m)) {   // receivers and SDRs: the frequency
            small = (std::string(m->typeId()) != "receiver" ? std::string() : rt->rigMode() + "  ·  ") + big + (small.empty() ? "" : "  ·  " + small);
            big = fmtKhz(rt->rigFreq());
        }
        ImGui::PushFont(fonts().mono, ImGui::GetStyle().FontSizeBase * 1.18f);
        dl->AddText(ImVec2(a.x + 14 * dpi, a.y + 40 * dpi), off ? col::faint : problem ? col::bad : col::text, fit(big, cw - 28 * dpi).c_str());
        ImGui::PopFont();
        ImGui::PushFont(nullptr, ImGui::GetStyle().FontSizeBase * 0.8f);
        dl->AddText(ImVec2(a.x + 14 * dpi, a.y + 66 * dpi), col::dim, fit(small, cw - 28 * dpi).c_str());
        ImGui::PopFont();
        if (!m->outputs().empty()) {
            const float db = rack_.outputPeakDb(m->id, 0);
            const float lv = std::clamp((db + 60.f) / 60.f, 0.f, 1.f);
            const ImVec2 la(a.x + 14 * dpi, b.y - 14 * dpi), lb(b.x - 14 * dpi, b.y - 10 * dpi);
            dl->AddRectFilled(la, lb, col::rgb(44, 46, 52), 2 * dpi);
            if (lv > 0) dl->AddRectFilled(la, ImVec2(la.x + (lb.x - la.x) * lv, lb.y), db > -3.f ? col::bad : sc, 2 * dpi);
        }
        ImGui::PopID();
    }
    // "+" at the end of every row
    for (size_t li = 0; li < lanes_.size(); li++) {
        const Lane& L = lanes_[li];
        if (L.ids.empty()) continue;
        const ImVec2 last = pos[L.ids.back()];
        const ImVec2 a(last.x + cw + 14 * dpi, last.y + ch * 0.5f - 16 * dpi), b(a.x + 32 * dpi, a.y + 32 * dpi);
        ImGui::SetCursorScreenPos(a);
        ImGui::PushID((int)(10000 + li));
        if (ImGui::InvisibleButton("##plus", ImVec2(32 * dpi, 32 * dpi))) { addAnchor_ = L.ids.back(); ImGui::OpenPopup("##addafter"); }
        const bool hov = ImGui::IsItemHovered();
        dl->AddRect(a, b, hov ? col::dim : col::border, 8 * dpi, 0, 1.f * dpi);
        const ImVec2 c((a.x + b.x) * 0.5f, (a.y + b.y) * 0.5f);
        dl->AddLine(ImVec2(c.x - 6 * dpi, c.y), ImVec2(c.x + 6 * dpi, c.y), hov ? col::text : col::dim, 1.5f * dpi);
        dl->AddLine(ImVec2(c.x, c.y - 6 * dpi), ImVec2(c.x, c.y + 6 * dpi), hov ? col::text : col::dim, 1.5f * dpi);
        if (hov) ImGui::SetTooltip("Modul anhängen");
        if (ImGui::BeginPopup("##addafter")) {
            ImGui::PushFont(fonts().bold, 0.f); ImGui::TextUnformatted("Anhängen"); ImGui::PopFont();
            ImGui::Separator();
            libraryMenu(addAnchor_);
            ImGui::EndPopup();
        }
        ImGui::PopID();
    }
    // the card menu
    if (menuFor) { menuId_ = menuFor; ImGui::OpenPopup("##cardmenu"); }
    if (ImGui::BeginPopup("##cardmenu")) {
        Module* m = rack_.find(menuId_);
        if (m) {
            ImGui::PushFont(fonts().bold, 0.f); ImGui::TextUnformatted(m->title.c_str()); ImGui::PopFont();
            ImGui::Separator();
            if (ImGui::BeginMenu("Danach einfügen")) { libraryMenu(m->id); ImGui::EndMenu(); }
            if (ImGui::MenuItem("Nach links")) { if (!moveInLane(rack_, m->id, -1)) notify("Lässt sich nicht verschieben (Anfang der Reihe oder andere Signalart)"); }
            if (ImGui::MenuItem("Nach rechts")) { if (!moveInLane(rack_, m->id, +1)) notify("Lässt sich nicht verschieben (Ende der Reihe oder andere Signalart)"); }
            if (m->canBypass()) { bool by = m->bypass.load(); if (ImGui::MenuItem("Umgehen", nullptr, by)) { m->bypass.store(!by); rack_.changed.store(true); } }
            if (ImGui::MenuItem("Umbenennen")) { selected = m->id; renameId_ = m->id; std::snprintf(renameBuf_, sizeof renameBuf_, "%s", m->title.c_str()); }
            ImGui::Separator();
            if (ImGui::MenuItem("Entfernen")) pendingRemove_ = m->id;
        }
        ImGui::EndPopup();
    }
    if (lanes_.empty()) {
        const char* t = "Der Signalweg ist leer – links unter „Quellen“ anfangen.";
        dl->AddText(ImVec2(o.x + x0, o.y + top + 12 * dpi), col::dim, t);
    }
    // the scroll area
    ImGui::SetCursorScreenPos(ImVec2(o.x, o.y));
    ImGui::Dummy(ImVec2(std::min(maxX, std::max(maxX, 1.f)), std::max(maxY + 4 * dpi, 10.f)));
    ImGui::EndChild();
    ImGui::PopStyleColor();
}

void RackUi::signalView(float w, float h) {
    const float dpi = ImGui::GetStyle().FontScaleDpi;
    if (selected && !rack_.find(selected)) selected = 0;
    if (!selected) {   // show something: the first module that has a big view, else the first one
        for (Module* m : rack_.modules()) if (m->hasStage() || dynamic_cast<RigTarget*>(m)) { selected = m->id; break; }
        if (!selected && !rack_.modules().empty()) selected = rack_.modules().front()->id;
    }
    const ImVec2 p = ImGui::GetCursorScreenPos();
    rail(h);
    const float rw = 76 * dpi, m = 18 * dpi;
    // rows: as many as there are, the stage keeps at least half the height
    const size_t nl = std::max<size_t>(1, layoutLanes(rack_).size());
    const float lanesH = std::min(30 * dpi + nl * (104 + 22) * dpi + 4 * dpi, std::max(h * 0.34f, (30 + 104 + 22 + 4) * dpi));   // more rows: scroll
    const float sw = w - rw - 2 * m;
    ImGui::SetCursorScreenPos(ImVec2(p.x + rw + m, p.y + m));
    stage(sw, h - lanesH - 2 * m - 6 * dpi);
    ImGui::SetCursorScreenPos(ImVec2(p.x + rw + m, p.y + h - lanesH - 6 * dpi));
    lanesArea(sw, lanesH);
    if (selected && ImGui::IsKeyPressed(ImGuiKey_Delete) && !ImGui::GetIO().WantTextInput) pendingRemove_ = selected;
    if (pendingRemove_) {
        const int id = pendingRemove_;
        pendingRemove_ = 0;
        if (selected == id) selected = 0;
        if (renameId_ == id) renameId_ = 0;
        removeHealed(rack_, id);
    }
}

}  // namespace sw
