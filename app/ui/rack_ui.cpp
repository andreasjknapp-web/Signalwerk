// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: the main window (see rack_ui.h).
#include "rack_ui.h"
#include "ui/stick_ui.h"
#include "core/rigctl.h"
#include "core/devices.h"
#include "modules/modules.h"
#include "imgui_internal.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>

namespace sw {
namespace fs = std::filesystem;

// ---------------------------------------------------------------- files

std::string appDataDir() {
    fs::path dir;
#ifdef _WIN32
    if (const char* ad = std::getenv("APPDATA")) dir = fs::path(ad) / "Signalwerk";
#else
    if (const char* xdg = std::getenv("XDG_CONFIG_HOME")) dir = fs::path(xdg) / "signalwerk";
    else if (const char* home = std::getenv("HOME")) dir = fs::path(home) / ".config" / "signalwerk";
#endif
    if (dir.empty()) dir = fs::current_path() / "signalwerk";
    std::error_code ec;
    fs::create_directories(dir, ec);
    return dir.string();
}
std::string chainsDir() {
    const fs::path d = fs::path(appDataDir()) / "Ketten";
    std::error_code ec;
    fs::create_directories(d, ec);
    return d.string();
}
static std::string chainPath(const std::string& name) { return (fs::path(chainsDir()) / (name + ".swk")).string(); }
static std::string workPath() { return (fs::path(appDataDir()) / "zuletzt.swk").string(); }
static std::string previousPath() { return (fs::path(appDataDir()) / "vorherige_sitzung.swk").string(); }   // the last session, kept when starting fresh

bool loadAppSettings(AppSettings& s) {
    std::ifstream in((fs::path(appDataDir()) / "signalwerk.ini").string());
    if (!in) return false;
    std::string line;
    while (std::getline(in, line)) {
        const size_t eq = line.find('=');
        if (eq == std::string::npos) continue;
        std::string k = line.substr(0, eq), v = line.substr(eq + 1);
        while (!k.empty() && k.back() == ' ') k.pop_back();
        while (!v.empty() && (v.front() == ' ')) v.erase(v.begin());
        while (!v.empty() && (v.back() == '\r' || v.back() == ' ')) v.pop_back();
        try {
            if (k == "puffer_ms") s.bufferMs = std::clamp(std::stoi(v), 10, 500);
            else if (k == "autostart") s.autoStart = v == "1";
            else if (k == "start_werkseinstellung") s.startDefault = v == "1";
            else if (k == "rigctl") s.rigOn = v == "1";
            else if (k == "rigctl_netz") s.rigAny = v == "1";
            else if (k == "rigctl_port") s.rigPort = std::clamp(std::stoi(v), 1, 65535);
            else if (k == "kette") s.chainName = v;
            else if (k == "ansicht") s.view = v == "rack" ? 1 : 0;
            else if (k == "fenster_b") s.winW = std::clamp(std::stoi(v), 640, 8000);
            else if (k == "fenster_h") s.winH = std::clamp(std::stoi(v), 480, 8000);
        } catch (...) {}
    }
    return true;
}
bool saveAppSettings(const AppSettings& s) {
    std::ofstream out((fs::path(appDataDir()) / "signalwerk.ini").string(), std::ios::trunc);
    if (!out) return false;
    out << "# Signalwerk - Einstellungen\npuffer_ms = " << s.bufferMs << "\nautostart = " << (s.autoStart ? 1 : 0) << "\nstart_werkseinstellung = " << (s.startDefault ? 1 : 0) << "\nrigctl = " << (s.rigOn ? 1 : 0) << "\nrigctl_netz = " << (s.rigAny ? 1 : 0) << "\nrigctl_port = " << s.rigPort << "\nkette = " << s.chainName
        << "\nfenster_b = " << s.winW << "\nfenster_h = " << s.winH << "\nansicht = " << (s.view == 1 ? "rack" : "signalweg") << "\n";
    return (bool)out;
}
std::vector<std::string> listChains() {
    std::vector<std::string> v;
    std::error_code ec;
    for (const auto& e : fs::directory_iterator(chainsDir(), ec))
        if (e.path().extension() == ".swk") v.push_back(e.path().stem().string());
    std::sort(v.begin(), v.end());
    return v;
}

// ---------------------------------------------------------------- the window

RackUi::RackUi(Rack& rack, AppSettings& settings) : rack_(rack), s_(settings) {
    // the IQ source in front of a module: walk the cables into input 0 until a module that can be tuned (at most 16 steps)
    gIqSourceOf = [this](int id) -> Module* {
        Module* m = rack_.feederOf(id, 0);
        for (int i = 0; m && i < 16; i++) {
            if (dynamic_cast<IqTunable*>(m)) return m;
            m = rack_.feederOf(m->id, 0);
        }
        return nullptr;
    };
    Devices::get().bufferMs.store(s_.bufferMs);
    std::string err;
    if (s_.startDefault) {
        // "Werkseinstellungen": the standard chain every time; the last session stays loadable (Kette -> Vorherige Sitzung laden)
        std::error_code ec;
        if (std::filesystem::exists(workPath())) std::filesystem::copy_file(workPath(), previousPath(), std::filesystem::copy_options::overwrite_existing, ec);
        rack_.makeDefaultChain();
        s_.chainName = "Meine Kette";
    } else if (!std::filesystem::exists(workPath()) || !rack_.load(workPath(), &err) || rack_.modules().empty()) rack_.makeDefaultChain();
    else if (!err.empty()) notify(err);
    const auto mods = rack_.modules();
    if (!mods.empty() && s_.view == 1) selected = mods.front()->id;   // the signal path picks a module with a big view itself
    if (s_.rigOn) { std::string e; if (!rigctl::start(s_.rigPort, s_.rigAny, &e)) { rigErr_ = e; s_.rigOn = false; } }
}

// the module rigctl talks to: the one chosen, else the first general receiver, else the first SDR
void RackUi::rigService() {
    RigTarget* t = nullptr;
    std::string name;
    Module* chosen = s_.rigTarget ? rack_.find(s_.rigTarget) : nullptr;
    if (chosen && dynamic_cast<RigTarget*>(chosen)) { t = dynamic_cast<RigTarget*>(chosen); name = chosen->title; }
    if (!t) for (Module* m : rack_.modules()) if (std::string(m->typeId()) == "receiver") { t = dynamic_cast<RigTarget*>(m); name = m->title; if (t) break; }
    if (!t) for (Module* m : rack_.modules()) if ((t = dynamic_cast<RigTarget*>(m))) { name = m->title; break; }
    rigctl::setTarget(t, name);
    rigctl::service();
}

void RackUi::notify(const std::string& m) { message = m; messageTime = ImGui::GetTime(); }

void RackUi::startRack() {
    std::string err;
    if (!rack_.start(&err) && !err.empty()) notify(err);
}

void RackUi::autosave(double now) {
    if (rack_.changed.load()) {
        if (lastChange_ < 0) lastChange_ = now;
        if (now - lastChange_ > 3.0) { rack_.save(workPath()); rack_.changed.store(true); lastChange_ = -1; }
    }
}
void RackUi::saveOnExit() {
    const bool unsaved = rack_.changed.load();
    rack_.save(workPath());
    rack_.changed.store(unsaved);
    saveAppSettings(s_);
}

void RackUi::draw() {
    rigService();
    const ImGuiViewport* vp = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(vp->WorkPos);
    ImGui::SetNextWindowSize(vp->WorkSize);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
    ImGui::Begin("Signalwerk", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_NoScrollbar);
    ImGui::PopStyleVar();
    topBar();
    const float dpi = ImGui::GetStyle().FontScaleDpi;
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    if (s_.view == 0) signalView(avail.x, avail.y);
    else {
        const float inspW = std::clamp(avail.x * 0.30f, 360.f * dpi, 500.f * dpi);
        canvas(avail.x - inspW, avail.y);
        ImGui::SameLine(0, 0);
        inspector(inspW, avail.y);
    }
    // notice
    if (ImGui::GetTime() - messageTime < 4.0 && !message.empty()) {
        const ImVec2 ts = ImGui::CalcTextSize(message.c_str());
        const ImVec2 p(vp->WorkPos.x + 18 * dpi, vp->WorkPos.y + vp->WorkSize.y - ts.y - 30 * dpi);
        ImDrawList* fg = ImGui::GetForegroundDrawList();
        fg->AddRectFilled(ImVec2(p.x - 10 * dpi, p.y - 7 * dpi), ImVec2(p.x + ts.x + 10 * dpi, p.y + ts.y + 7 * dpi), col::rgb(44, 50, 61, 240), 6 * dpi);
        fg->AddText(p, col::text, message.c_str());
    }
    ImGui::End();
    // the modules' own windows (a large spectrum explorer and the like)
    for (Module* m : rack_.modules()) m->drawWindows();
}

void RackUi::topBar() {
    const float dpi = ImGui::GetStyle().FontScaleDpi;
    const float h = 54.f * dpi;
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 p = ImGui::GetCursorScreenPos(), w = ImGui::GetContentRegionAvail();
    dl->AddRectFilled(p, ImVec2(p.x + w.x, p.y + h), col::bg);
    dl->AddLine(ImVec2(p.x, p.y + h - 1), ImVec2(p.x + w.x, p.y + h - 1), col::border);
    // the mark: a signal in a frame
    const float lx = p.x + 20 * dpi, ly = p.y + h * 0.5f;
    dl->AddRect(ImVec2(lx, ly - 12 * dpi), ImVec2(lx + 24 * dpi, ly + 12 * dpi), col::accent, 6 * dpi, 0, 2 * dpi);
    const ImVec2 sig[4] = {ImVec2(lx + 5 * dpi, ly + 4 * dpi), ImVec2(lx + 10 * dpi, ly - 5 * dpi), ImVec2(lx + 15 * dpi, ly + 5 * dpi), ImVec2(lx + 19 * dpi, ly - 2 * dpi)};
    dl->AddPolyline(sig, 4, col::accent, 0, 2 * dpi);
    ImGui::PushFont(fonts().bold, ImGui::GetStyle().FontSizeBase * 1.12f);
    const float th = ImGui::GetFontSize();
    dl->AddText(ImVec2(lx + 36 * dpi, ly - th * 0.5f), col::text, "Signalwerk");
    const float nameEnd = lx + 36 * dpi + ImGui::CalcTextSize("Signalwerk").x;
    ImGui::PopFont();

    const float y = p.y + (h - ImGui::GetFrameHeight()) * 0.5f;
    float x = nameEnd + 22 * dpi;
    ImGui::SetCursorScreenPos(ImVec2(x, y));
    {
        std::string lab = s_.chainName + (rack_.changed.load() ? "  •" : "") + "      ##chainbtn";
        ImGui::PushStyleColor(ImGuiCol_Button, col::card);
        if (ImGui::Button(lab.c_str())) ImGui::OpenPopup("##chain");
        ImGui::PopStyleColor();
        {   // a small chevron
            const ImVec2 r1 = ImGui::GetItemRectMax(), r0 = ImGui::GetItemRectMin();
            const float cx = r1.x - 14 * dpi, cy = (r0.y + r1.y) * 0.5f;
            dl->AddTriangleFilled(ImVec2(cx - 4 * dpi, cy - 2 * dpi), ImVec2(cx + 4 * dpi, cy - 2 * dpi), ImVec2(cx, cy + 3 * dpi), col::dim);
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip(rack_.changed.load() ? "Kette: speichern, laden … (• = nicht gespeichert)" : "Kette: speichern, laden …");
    }
    // the view: signal path | rack
    ImGui::SameLine(0, 18 * dpi);
    {
        const char* names[2] = {"Signalweg", "Rack"};
        const ImVec2 a = ImGui::GetCursorScreenPos();
        float segW[2], tot = 0;
        for (int i = 0; i < 2; i++) { segW[i] = ImGui::CalcTextSize(names[i]).x + 26 * dpi; tot += segW[i]; }
        const float fh = ImGui::GetFrameHeight();
        dl->AddRectFilled(a, ImVec2(a.x + tot + 6 * dpi, a.y + fh), col::card, 8 * dpi);
        float sx = a.x + 3 * dpi;
        for (int i = 0; i < 2; i++) {
            ImGui::SetCursorScreenPos(ImVec2(sx, a.y));
            ImGui::PushID(i);
            if (ImGui::InvisibleButton("##view", ImVec2(segW[i], fh))) s_.view = i;
            const bool hov = ImGui::IsItemHovered();
            ImGui::PopID();
            if (s_.view == i) dl->AddRectFilled(ImVec2(sx, a.y + 3 * dpi), ImVec2(sx + segW[i], a.y + fh - 3 * dpi), col::cardHi, 6 * dpi);
            dl->AddText(ImVec2(sx + 13 * dpi, a.y + (fh - ImGui::GetFontSize()) * 0.5f), s_.view == i ? col::text : hov ? col::text : col::dim, names[i]);
            sx += segW[i];
        }
        ImGui::SetCursorScreenPos(ImVec2(a.x + tot + 6 * dpi, a.y));
    }
    if (s_.view == 1) {
        ImGui::SameLine(0, 18 * dpi);
        if (ImGui::Button("+ Modul")) ImGui::OpenPopup("##add");
    }
    // the before/after key: all sound filters off at once, to hear what they do (F2)
    {
        static const char* const filters[] = {"cleanup", "control", "wdsp_nr", "deepfilter", "sprachprozessor"};
        int n = 0;
        for (Module* m : rack_.modules())
            for (const char* f : filters) if (std::string(m->typeId()) == f) { n++; break; }
        if (n > 0) {
            ImGui::SameLine(0, 18 * dpi);
            if (ImGui::IsKeyPressed(ImGuiKey_F2) && !ImGui::GetIO().WantTextInput) abOff_ = !abOff_;
            ImGui::PushStyleColor(ImGuiCol_Button, abOff_ ? col::rgb(120, 80, 20) : col::card);
            ImGui::PushStyleColor(ImGuiCol_Text, abOff_ ? col::rgb(255, 220, 150) : col::text);
            if (ImGui::Button(abOff_ ? "Vorher (ohne Filter)" : "Nachher (mit Filtern)")) abOff_ = !abOff_;
            ImGui::PopStyleColor(2);
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("Vorher/Nachher-Vergleich (F2): schaltet alle %d Klangfilter auf einmal aus und wieder ein.\nGespeicherte Einstellungen bleiben, wie sie sind.", n);
        } else abOff_ = false;
        for (Module* m : rack_.modules()) {
            bool isF = false;
            for (const char* f : filters) if (std::string(m->typeId()) == f) isF = true;
            m->abBypass.store(isF && abOff_);
        }
    }
    addMenu();
    // chain menu
    if (ImGui::BeginPopup("##chain")) {
        ImGui::PushFont(fonts().bold, 0.f); ImGui::TextUnformatted("Kette"); ImGui::PopFont();
        if (ImGui::MenuItem("Speichern", nullptr, false, !s_.chainName.empty())) {
            notify(rack_.save(chainPath(s_.chainName)) ? "Gespeichert: " + s_.chainName : "Speichern fehlgeschlagen");
            rack_.save(workPath());
        }
        ImGui::Separator();
        ImGui::TextUnformatted("Speichern unter");
        ImGui::SetNextItemWidth(220 * dpi);
        const bool enter = ImGui::InputText("##name", nameBuf_, sizeof nameBuf_, ImGuiInputTextFlags_EnterReturnsTrue);
        ImGui::SameLine();
        if ((ImGui::Button("OK") || enter) && nameBuf_[0]) {
            std::string n = nameBuf_;
            for (char& c : n) if (std::string("\\/:*?\"<>|").find(c) != std::string::npos) c = '_';
            s_.chainName = n;
            notify(rack_.save(chainPath(n)) ? "Gespeichert: " + n : "Speichern fehlgeschlagen");
            rack_.save(workPath());
            nameBuf_[0] = 0;
            ImGui::CloseCurrentPopup();
        }
        ImGui::Separator();
        const auto list = listChains();
        if (ImGui::BeginMenu("Laden", !list.empty())) {
            for (const auto& n : list) if (ImGui::MenuItem(n.c_str())) {
                std::string err;
                if (rack_.load(chainPath(n), &err)) { s_.chainName = n; selected = 0; notify(err.empty() ? "Geladen: " + n : err); }
                else notify("Laden fehlgeschlagen: " + err);
            }
            ImGui::EndMenu();
        }
        if (ImGui::BeginMenu("Löschen", !list.empty())) {
            for (const auto& n : list) if (ImGui::MenuItem(n.c_str())) { std::error_code ec; fs::remove(chainPath(n), ec); notify("Gelöscht: " + n); }
            ImGui::EndMenu();
        }
        ImGui::Separator();
        if (ImGui::MenuItem("Neue Standardkette")) { rack_.makeDefaultChain(); s_.chainName = "Meine Kette"; selected = 0; }
        if (ImGui::MenuItem("Vorherige Sitzung laden", nullptr, false, s_.startDefault && std::filesystem::exists(previousPath()))) {
            if (rack_.running()) rack_.stop();
            std::string e;
            if (rack_.load(previousPath(), &e)) { notify("Vorherige Sitzung geladen"); const auto ms = rack_.modules(); selected = ms.empty() ? 0 : ms.front()->id; }
            else notify("Vorherige Sitzung ließ sich nicht laden: " + e);
        }
        if (ImGui::MenuItem("Alles entfernen")) { rack_.clear(); selected = 0; }
        ImGui::EndPopup();
    }
    ImGui::SetCursorScreenPos(ImVec2(p.x + w.x - 18 * dpi - (ImGui::CalcTextSize("Einstellungen").x + ImGui::GetStyle().FramePadding.x * 2), y));
    ImGui::PushStyleColor(ImGuiCol_Button, col::rgb(0, 0, 0, 0));
    if (ImGui::Button("Einstellungen")) ImGui::OpenPopup("##prefs");
    ImGui::PopStyleColor();
    if (ImGui::BeginPopup("##prefs")) {
        ImGui::PushFont(fonts().bold, 0.f); ImGui::TextUnformatted("Einstellungen"); ImGui::PopFont();
        ImGui::SetNextItemWidth(220 * dpi);
        if (ImGui::SliderInt("Puffer je Gerät", &s_.bufferMs, 20, 300, "%d ms", ImGuiSliderFlags_AlwaysClamp)) Devices::get().bufferMs.store(s_.bufferMs);
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("Wie viel Ton an jedem Ein- und Ausgang gepuffert wird.\nKleiner = direkter, größer = sicherer gegen Aussetzer.");
        ui::toggle("##auto", &s_.autoStart); ImGui::SameLine(); ImGui::AlignTextToFramePadding(); ImGui::TextUnformatted("Beim Programmstart automatisch starten");
        ui::toggle("##fresh", &s_.startDefault); ImGui::SameLine(); ImGui::AlignTextToFramePadding(); ImGui::TextUnformatted("Immer mit Werkseinstellungen (Standardkette) starten");
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("An: jeder Start beginnt mit der Standardkette; die letzte Sitzung lässt sich unter Kette → „Vorherige Sitzung laden“ zurückholen.\nAus: Signalwerk startet mit der zuletzt benutzten Kette.");
        if (ImGui::Button("Audiogeräte neu suchen")) Devices::get().refresh();
        ImGui::Separator();
        ImGui::PushFont(fonts().bold, 0.f); ImGui::TextUnformatted("rigctl-Server (WSJT-X, fldigi, Logprogramme)"); ImGui::PopFont();
        {
            bool on = rigctl::running();
            if (ui::toggle("##rig", &on)) {
                rigErr_.clear();
                if (on) { if (!rigctl::start(s_.rigPort, s_.rigAny, &rigErr_)) on = false; }
                else rigctl::stop();
                s_.rigOn = on;
            }
            ImGui::SameLine(); ImGui::AlignTextToFramePadding();
            ImGui::TextUnformatted(on ? "an" : "aus");
            ImGui::SameLine(); ImGui::SetNextItemWidth(90 * dpi);
            ImGui::BeginDisabled(on);
            ImGui::InputInt("Port##rigport", &s_.rigPort, 0);
            s_.rigPort = std::clamp(s_.rigPort, 1, 65535);
            ImGui::SameLine();
            ui::toggle("##rigany", &s_.rigAny); ImGui::SameLine(); ImGui::AlignTextToFramePadding(); ImGui::TextUnformatted("aus dem Netz erreichbar");
            ImGui::EndDisabled();
            // which module
            std::string cur = "automatisch (erster Empfänger)";
            for (Module* m : rack_.modules()) if (m->id == s_.rigTarget && dynamic_cast<RigTarget*>(m)) cur = m->title;
            ImGui::SetNextItemWidth(260 * dpi);
            if (ImGui::BeginCombo("Ziel##rigt", cur.c_str())) {
                if (ImGui::Selectable("automatisch (erster Empfänger)", s_.rigTarget == 0)) s_.rigTarget = 0;
                for (Module* m : rack_.modules()) if (dynamic_cast<RigTarget*>(m)) if (ImGui::Selectable((m->title + "##" + std::to_string(m->id)).c_str(), m->id == s_.rigTarget)) s_.rigTarget = m->id;
                ImGui::EndCombo();
            }
            ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
            if (on) ImGui::TextWrapped("Port %d  ·  %d Programm(e) verbunden  ·  Ziel: %s%s", s_.rigPort, rigctl::clients(), rigctl::targetName().empty() ? "keins in der Kette" : rigctl::targetName().c_str(),
                                       rigctl::lastCommand().empty() ? "" : ("  ·  zuletzt: " + rigctl::lastCommand()).c_str());
            else ImGui::TextWrapped("Im anderen Programm als Funkgerät „Hamlib NET rigctl“ mit Adresse 127.0.0.1:%d wählen. Signalwerk sendet nie: PTT bleibt aus.", s_.rigPort);
            ImGui::PopStyleColor();
            if (!rigErr_.empty()) ImGui::TextColored(col::v(col::bad), "%s", rigErr_.c_str());
        }
        ImGui::Separator();
        ui::sticksSection();
        ImGui::EndPopup();
    }

    // feedback: a loopback source taking from the device a speaker plays on
    {
        std::vector<std::string> taps, outs;
        for (Module* m : rack_.modules()) {
            if (std::string(m->typeId()) == "loopback_in") taps.push_back(deviceOfModule(m));
            if (std::string(m->typeId()) == "speaker") outs.push_back(deviceOfModule(m));
        }
        bool fb = false;
        for (const auto& t : taps) for (const auto& o : outs) if (t == o) fb = true;
        if (fb) {
            ImGui::SetCursorScreenPos(ImVec2(x, p.y + h + 6 * dpi));
            ImGui::AlignTextToFramePadding();
            ImGui::TextColored(col::v(col::bad), "Rückkopplung: „Ton abgreifen“ und „Lautsprecher“ nutzen dasselbe Gerät");
        }
    }

    // the middle: start / stop with the running time; right: the load
    {
        const bool run = rack_.running();
        const double now = ImGui::GetTime();
        if (run && runStart_ < 0) runStart_ = now;
        if (!run) runStart_ = -1;
        char t[32];
        if (run) { const int sec = (int)(now - runStart_); std::snprintf(t, sizeof t, "%02d:%02d:%02d", sec / 3600, sec / 60 % 60, sec % 60); }
        else std::snprintf(t, sizeof t, "gestoppt");
        ImGui::PushFont(fonts().mono, 0.f);
        const float tw = ImGui::CalcTextSize(t).x;
        ImGui::PopFont();
        const float fh = ImGui::GetFrameHeight();
        const float pillW = fh + 16 * dpi + tw + 34 * dpi;
        const ImVec2 a(p.x + (w.x - pillW) * 0.5f, y - 2 * dpi);
        dl->AddRectFilled(a, ImVec2(a.x + pillW, a.y + fh + 4 * dpi), col::card, (fh + 4 * dpi) * 0.5f);
        ImGui::SetCursorScreenPos(a);
        if (ImGui::InvisibleButton("##run", ImVec2(pillW, fh + 4 * dpi))) { if (run) rack_.stop(); else startRack(); }
        const bool hov = ImGui::IsItemHovered();
        if (hov) ImGui::SetTooltip(run ? "Stoppen" : "Starten");
        const ImVec2 c(a.x + 4 * dpi + fh * 0.5f, a.y + (fh + 4 * dpi) * 0.5f);
        dl->AddCircleFilled(c, fh * 0.5f - 1 * dpi, run ? col::text : col::accent);
        if (run) dl->AddRectFilled(ImVec2(c.x - 4.5f * dpi, c.y - 4.5f * dpi), ImVec2(c.x + 4.5f * dpi, c.y + 4.5f * dpi), col::bg, 1.5f * dpi);
        else dl->AddTriangleFilled(ImVec2(c.x - 3.5f * dpi, c.y - 6 * dpi), ImVec2(c.x - 3.5f * dpi, c.y + 6 * dpi), ImVec2(c.x + 6.5f * dpi, c.y), col::bg);
        ImGui::PushFont(fonts().mono, 0.f);
        dl->AddText(ImVec2(c.x + fh * 0.5f + 12 * dpi, c.y - ImGui::GetFontSize() * 0.5f), run ? col::text : (hov ? col::text : col::dim), t);
        ImGui::PopFont();
        if (run) dl->AddCircleFilled(ImVec2(a.x + pillW - 16 * dpi, c.y), 4 * dpi, rack_.lateBlocks.load() ? col::warn : col::good);
        if (run) {
            char l[48]; std::snprintf(l, sizeof l, "Auslastung %.0f %%", rack_.loadPercent.load());
            const float lw = ImGui::CalcTextSize(l).x;
            dl->AddText(ImVec2(p.x + w.x - 18 * dpi - (ImGui::CalcTextSize("Einstellungen").x + ImGui::GetStyle().FramePadding.x * 2) - 18 * dpi - lw, p.y + (h - ImGui::GetFontSize()) * 0.5f), col::faint, l);
        }
    }
    ImGui::SetCursorScreenPos(ImVec2(p.x, p.y + h));
}

void RackUi::addMenu() {
    if (!ImGui::BeginPopup("##add")) return;
    // one sub-menu per category, in the order of the registry
    std::vector<std::string> cats;
    for (const auto& t : moduleTypes()) if (std::find(cats.begin(), cats.end(), t.category) == cats.end()) cats.push_back(t.category);
    for (const std::string& cat : cats) {
        if (!ImGui::BeginMenu(cat.c_str())) continue;
        for (const auto& t : moduleTypes()) {
            if (t.category != cat) continue;
            if (ImGui::MenuItem(t.name.c_str())) {
                // place it right of the rightmost box in view
                float mx = 40.f, my = 40.f;
                for (Module* m : rack_.modules()) { if (m->x + 245.f > mx) { mx = m->x + 245.f; my = m->y; } }
                if (mx > 1400.f) { mx = 40.f; my += 260.f; }
                if (Module* m = rack_.add(t.typeId, mx, my)) { selected = m->id; notify(t.name + " hinzugefügt"); }
            }
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", t.description.c_str());
        }
        ImGui::EndMenu();
    }
    ImGui::EndPopup();
}

void RackUi::canvas(float w, float h) {
    const float dpi = ImGui::GetStyle().FontScaleDpi;
    ImGui::PushStyleColor(ImGuiCol_ChildBg, col::bg);
    ImGui::BeginChild("##canvas", ImVec2(w, h), ImGuiChildFlags_None, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 c0 = ImGui::GetCursorScreenPos();
    const ImVec2 c1(c0.x + w, c0.y + h);
    // background: drag to pan, click to deselect
    ImGui::SetCursorScreenPos(c0);
    // the background lies under everything: without AllowOverlap it would take the mouse from the boxes' headers and switches
    // (ImGui gives the hover to the first item submitted), and a box could not be dragged
    ImGui::SetNextItemAllowOverlap();
    ImGui::InvisibleButton("##bg", ImVec2(w, h), ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight | ImGuiButtonFlags_MouseButtonMiddle);
    const bool bgHovered = ImGui::IsItemHovered();
    if (ImGui::IsItemActive() && (ImGui::IsMouseDragging(ImGuiMouseButton_Right) || ImGui::IsMouseDragging(ImGuiMouseButton_Middle) || ImGui::IsMouseDragging(ImGuiMouseButton_Left))) {
        pan_.x += ImGui::GetIO().MouseDelta.x; pan_.y += ImGui::GetIO().MouseDelta.y;
    }
    if (ImGui::IsItemClicked(ImGuiMouseButton_Left)) selected = 0;
    // grid
    const float g = 28.f * dpi;
    for (float x = std::fmod(pan_.x, g); x < w; x += g) dl->AddLine(ImVec2(c0.x + x, c0.y), ImVec2(c0.x + x, c1.y), col::rgb(24, 27, 33));
    for (float y = std::fmod(pan_.y, g); y < h; y += g) dl->AddLine(ImVec2(c0.x, c0.y + y), ImVec2(c1.x, c0.y + y), col::rgb(24, 27, 33));
    dl->PushClipRect(c0, c1, true);

    const float boxW = 210.f * dpi, rowH = 24.f * dpi, headH = 52.f * dpi, rad = 6.f * dpi;
    const auto mods = rack_.modules();
    const auto cables = rack_.cables();
    inPos_.clear(); outPos_.clear();
    int removeId = 0;
    // boxes first (to know the port positions), cables over the boxes' edges afterwards
    for (Module* m : mods) {
        const auto ins = m->inputs(), outs = m->outputs();
        const float viewH = m->boxViewHeight() * dpi;
        const int rows = (int)std::max(ins.size(), outs.size());
        const float bh = headH + (viewH > 0 ? viewH + 8 * dpi : 0.f) + rows * rowH + 10 * dpi;
        const ImVec2 a(c0.x + pan_.x + m->x * dpi, c0.y + pan_.y + m->y * dpi), b(a.x + boxW, a.y + bh);
        const bool sel = m->id == selected;
        const bool problem = m->hasProblem();
        dl->AddRectFilled(ImVec2(a.x + 3 * dpi, a.y + 4 * dpi), ImVec2(b.x + 3 * dpi, b.y + 4 * dpi), col::rgb(0, 0, 0, 70), 9 * dpi);
        dl->AddRectFilled(a, b, sel ? col::cardHi : col::card, 9 * dpi);
        dl->AddRect(a, b, problem ? col::bad : sel ? col::accent : col::border, 9 * dpi, 0, sel || problem ? 2.f * dpi : 1.f);
        // category stripe
        const ModuleInfo* info = findModuleType(m->typeId());
        ImU32 stripe = col::accent;
        if (info) {
            if (info->category == "Quellen") stripe = col::rgb(96, 165, 250);
            else if (info->category == "Werkzeuge" || info->category == "Messgeräte" || info->category == "Störungssuche") stripe = col::rgb(192, 132, 252);
            else if (info->category == "Ziele") stripe = col::rgb(251, 191, 36);
        }
        dl->AddRectFilled(ImVec2(a.x, a.y), ImVec2(a.x + 4 * dpi, b.y), stripe, 9 * dpi, ImDrawFlags_RoundCornersLeft);
        // header: drag handle, select, context menu
        ImGui::PushID(m->id);
        ImGui::SetCursorScreenPos(a);
        ImGui::InvisibleButton("##head", ImVec2(boxW - 50 * dpi, headH));
        if (ImGui::IsItemClicked(ImGuiMouseButton_Left)) selected = m->id;
        if (ImGui::IsItemActive() && ImGui::IsMouseDragging(ImGuiMouseButton_Left)) {
            m->x += ImGui::GetIO().MouseDelta.x / dpi; m->y += ImGui::GetIO().MouseDelta.y / dpi;
            rack_.changed.store(true);
        }
        if (ImGui::BeginPopupContextItem("##ctx")) {
            selected = m->id;
            if (ImGui::MenuItem("Umbenennen")) { renameId_ = m->id; std::snprintf(renameBuf_, sizeof renameBuf_, "%s", m->title.c_str()); }
            if (m->canBypass()) { bool by = m->bypass.load(); if (ImGui::MenuItem("Umgehen", nullptr, by)) { m->bypass.store(!by); rack_.changed.store(true); } }
            ImGui::Separator();
            if (ImGui::MenuItem("Entfernen")) removeId = m->id;
            ImGui::EndPopup();
        }
        ImGui::PushFont(fonts().bold, 0.f);
        {
            std::string t = m->title;
            const float maxW = boxW - (m->canBypass() ? 70.f : 24.f) * dpi;
            while (t.size() > 4 && ImGui::CalcTextSize(t.c_str()).x > maxW) { t.pop_back(); while (!t.empty() && ((unsigned char)t.back() & 0xC0) == 0x80) t.pop_back(); }
            if (t.size() < m->title.size()) t += "…";
            dl->AddText(ImVec2(a.x + 14 * dpi, a.y + 9 * dpi), m->bypass.load() ? col::faint : col::text, t.c_str());
        }
        ImGui::PopFont();
        std::string st = m->bypass.load() ? "umgangen" : m->status();
        if (!st.empty()) {
            ImGui::PushFont(nullptr, ImGui::GetStyle().FontSizeBase * 0.87f);
            const float maxW = boxW - 24 * dpi;
            bool cut = false;
            while (st.size() > 4 && ImGui::CalcTextSize((st + (cut ? "…" : "")).c_str()).x > maxW) { st.pop_back(); while (!st.empty() && ((unsigned char)st.back() & 0xC0) == 0x80) st.pop_back(); cut = true; }
            if (cut) st += "…";
            dl->AddText(ImVec2(a.x + 14 * dpi, a.y + 30 * dpi), problem ? col::bad : col::dim, st.c_str());
            ImGui::PopFont();
        }
        // on/off (bypass) switch in the header
        if (m->canBypass()) {
            ImGui::SetCursorScreenPos(ImVec2(b.x - 46 * dpi, a.y + 8 * dpi));
            bool on = !m->bypass.load();
            if (ui::toggle("##on", &on)) { m->bypass.store(!on); rack_.changed.store(true); }
            if (ImGui::IsItemHovered()) ImGui::SetTooltip(on ? "Ein (Klick: umgehen)" : "Umgangen (Klick: einschalten)");
        }
        float yy = a.y + headH;
        if (viewH > 0) {
            m->drawBox(dl, a.x + 12 * dpi, yy, b.x - 12 * dpi, yy + viewH);
            yy += viewH + 8 * dpi;
        }
        // ports
        for (int r = 0; r < rows; r++) {
            const float py = yy + r * rowH + rowH * 0.5f;
            if (r < (int)ins.size()) {
                const ImVec2 pp(a.x, py);
                inPos_[{m->id, r}] = {pp, ins[(size_t)r].type};
                dl->AddCircleFilled(pp, 6 * dpi, col::bg);
                dl->AddCircle(pp, 6 * dpi, col::accent, 0, 2 * dpi);
                dl->AddText(ImVec2(a.x + 14 * dpi, py - ImGui::GetFontSize() * 0.5f), col::dim, ins[(size_t)r].name.c_str());
            }
            if (r < (int)outs.size()) {
                const ImVec2 pp(b.x, py);
                outPos_[{m->id, r}] = {pp, outs[(size_t)r].type};
                const float db = rack_.outputPeakDb(m->id, r);
                dl->AddCircleFilled(pp, 6 * dpi, db > -70.f ? col::accent : col::rgb(56, 189, 172, 110));
                const char* n = outs[(size_t)r].name.c_str();
                dl->AddText(ImVec2(b.x - 14 * dpi - ImGui::CalcTextSize(n).x, py - ImGui::GetFontSize() * 0.5f), col::dim, n);
                // tiny level bar
                const float lv = std::clamp((db + 60.f) / 60.f, 0.f, 1.f);
                dl->AddRectFilled(ImVec2(a.x + 70 * dpi, py - 2 * dpi), ImVec2(b.x - 80 * dpi, py + 2 * dpi), col::rgb(37, 42, 52), 2 * dpi);
                if (lv > 0) dl->AddRectFilled(ImVec2(a.x + 70 * dpi, py - 2 * dpi), ImVec2(a.x + 70 * dpi + (b.x - a.x - 150 * dpi) * lv, py + 2 * dpi), db > -3.f ? col::bad : col::good, 2 * dpi);
            }
        }
        ImGui::PopID();
    }
    // cables
    auto bez = [&](ImVec2 p, ImVec2 q, ImU32 c, float th) {
        const float dx = std::max(40.f * dpi, std::fabs(q.x - p.x) * 0.5f);
        dl->AddBezierCubic(p, ImVec2(p.x + dx, p.y), ImVec2(q.x - dx, q.y), q, c, th);
    };
    for (const auto& c : cables) {
        auto a = outPos_.find({c.fromModule, c.fromPort});
        auto b = inPos_.find({c.toModule, c.toPort});
        if (a == outPos_.end() || b == inPos_.end()) continue;
        const bool live = rack_.outputPeakDb(c.fromModule, c.fromPort) > -70.f;
        bez(a->second.p, b->second.p, col::rgb(0, 0, 0, 90), 5 * dpi);
        bez(a->second.p, b->second.p, live ? col::accent : col::rgb(56, 189, 172, 120), 2.5f * dpi);
    }
    // ports: start and finish cable drags, unplug on click
    const ImVec2 mouse = ImGui::GetIO().MousePos;
    const float hit = 11.f * dpi;
    auto near = [&](ImVec2 p) { return std::fabs(mouse.x - p.x) < hit && std::fabs(mouse.y - p.y) < hit; };
    if (!dragging_ && ImGui::IsMouseClicked(ImGuiMouseButton_Left) && ImGui::IsWindowHovered(ImGuiHoveredFlags_AllowWhenBlockedByActiveItem)) {
        for (auto& [k, v] : outPos_) if (near(v.p)) { dragging_ = true; dragModule_ = k.first; dragPort_ = k.second; ImGui::ClearActiveID(); break; }
        if (!dragging_) for (auto& [k, v] : inPos_) if (near(v.p) && rack_.inputConnected(k.first, k.second)) {
            // pick up the cable from this input: it hangs on its output again
            for (const auto& c : cables) if (c.toModule == k.first && c.toPort == k.second) { dragging_ = true; dragModule_ = c.fromModule; dragPort_ = c.fromPort; }
            rack_.disconnectInput(k.first, k.second);
            ImGui::ClearActiveID();
            break;
        }
    }
    if (dragging_) {
        auto a = outPos_.find({dragModule_, dragPort_});
        if (a != outPos_.end()) bez(a->second.p, mouse, col::text, 2.f * dpi);
        for (auto& [k, v] : inPos_) if (near(v.p)) dl->AddCircle(v.p, 10 * dpi, col::text, 0, 2 * dpi);
        if (!ImGui::IsMouseDown(ImGuiMouseButton_Left)) {
            for (auto& [k, v] : inPos_) if (near(v.p)) {
                std::string why;
                if (!rack_.connect(dragModule_, dragPort_, k.first, k.second, &why)) notify(why);
                break;
            }
            dragging_ = false;
        }
    }
    for (auto& [k, v] : outPos_) if (near(v.p)) { ImGui::SetMouseCursor(ImGuiMouseCursor_Hand); ImGui::SetTooltip("Ausgang %s: zu einem Eingang ziehen", portTypeName(v.type)); }
    for (auto& [k, v] : inPos_) if (near(v.p) && !dragging_) { ImGui::SetMouseCursor(ImGuiMouseCursor_Hand); ImGui::SetTooltip(rack_.inputConnected(k.first, k.second) ? "Eingang: Kabel abziehen" : "Eingang %s", portTypeName(v.type)); }

    if (mods.empty()) {
        const char* t1 = "Noch keine Module.";
        const char* t2 = "Oben auf „+ Modul“ klicken – oder unter „Kette“ die Standardkette laden.";
        const ImVec2 s1 = ImGui::CalcTextSize(t1), s2 = ImGui::CalcTextSize(t2);
        dl->AddText(ImVec2(c0.x + (w - s1.x) * 0.5f, c0.y + h * 0.45f), col::dim, t1);
        dl->AddText(ImVec2(c0.x + (w - s2.x) * 0.5f, c0.y + h * 0.45f + s1.y + 6 * dpi), col::faint, t2);
    }
    // a hint in the corner
    {
        const char* hint = "Kopf ziehen: verschieben  ·  Ausgang → Eingang ziehen: verbinden  ·  Eingang anklicken: Kabel lösen  ·  Hintergrund ziehen: Ansicht schieben";
        ImGui::PushFont(nullptr, ImGui::GetStyle().FontSizeBase * 0.85f);
        dl->AddText(ImVec2(c0.x + 14 * dpi, c1.y - ImGui::GetFontSize() - 10 * dpi), col::faint, hint);
        ImGui::PopFont();
    }
    dl->PopClipRect();
    (void)bgHovered;
    if (removeId) { rack_.remove(removeId); if (selected == removeId) selected = 0; }
    if (selected && ImGui::IsKeyPressed(ImGuiKey_Delete) && !ImGui::GetIO().WantTextInput) { rack_.remove(selected); selected = 0; }
    ImGui::EndChild();
    ImGui::PopStyleColor();
}

void RackUi::inspector(float w, float h) {
    const float dpi = ImGui::GetStyle().FontScaleDpi;
    ImGui::PushStyleColor(ImGuiCol_ChildBg, col::panel);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(18 * dpi, 16 * dpi));
    ImGui::BeginChild("##insp", ImVec2(w, h), ImGuiChildFlags_AlwaysUseWindowPadding, 0);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 wp = ImGui::GetWindowPos();
    dl->AddLine(wp, ImVec2(wp.x, wp.y + h), col::border);
    Module* m = selected ? rack_.find(selected) : nullptr;
    if (!m) {
        ui::heading("So funktioniert Signalwerk");
        ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
        ImGui::TextWrapped("Links liegen die Module. Jedes hat Eingänge (links) und Ausgänge (rechts). Zieh vom Ausgang eines Moduls zum Eingang "
                           "des nächsten, um sie zu verbinden – der Ton fließt entlang der Kabel.");
        ImGui::Spacing();
        ImGui::TextWrapped("Klick auf ein Modul zeigt hier seine Einstellungen. Der Schalter oben rechts im Modul umgeht es (zum Vergleichen). "
                           "Rechtsklick auf den Modulkopf: umbenennen, umgehen, entfernen.");
        ImGui::Spacing();
        ImGui::TextWrapped("Unter „Kette“ speicherst du deine Verkabelung unter einem Namen und lädst sie später wieder.");
        ImGui::PopStyleColor();
        ImGui::Spacing(); ImGui::Separator(); ImGui::Spacing();
        ui::heading("Beispiel: KW-Radio");
        ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
        ImGui::TextWrapped("Audioeingang (Line-In) → Klangbereinigung → Filterkette → Lautsprecher, dazu ein Spektrum am Ausgang der Filterkette. "
                           "Das ist die Standardkette.");
        ImGui::PopStyleColor();
    } else {
        const ModuleInfo* info = findModuleType(m->typeId());
        if (renameId_ == m->id) {
            ImGui::SetNextItemWidth(-1);
            ImGui::SetKeyboardFocusHere();
            if (ImGui::InputText("##rename", renameBuf_, sizeof renameBuf_, ImGuiInputTextFlags_EnterReturnsTrue | ImGuiInputTextFlags_AutoSelectAll)) {
                if (renameBuf_[0]) { m->title = renameBuf_; rack_.changed.store(true); }
                renameId_ = 0;
            }
            if (ImGui::IsItemDeactivated()) renameId_ = 0;
        } else {
            ImGui::PushFont(fonts().bold, ImGui::GetStyle().FontSizeBase * 1.3f);
            ImGui::TextUnformatted(m->title.c_str());
            ImGui::PopFont();
            if (ImGui::IsItemClicked()) { renameId_ = m->id; std::snprintf(renameBuf_, sizeof renameBuf_, "%s", m->title.c_str()); }
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("Klicken zum Umbenennen");
        }
        if (info) {
            ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
            ImGui::TextWrapped("%s", info->description.c_str());
            ImGui::PopStyleColor();
        }
        if (m->canBypass()) {
            bool on = !m->bypass.load();
            if (ui::toggle("##byp", &on)) { m->bypass.store(!on); rack_.changed.store(true); }
            ImGui::SameLine(0, 10); ImGui::AlignTextToFramePadding();
            ImGui::TextUnformatted(on ? "Eingeschaltet" : "Umgangen – der Ton geht unverändert durch");
        }
        ImGui::Separator();
        ImGui::Spacing();
        ImGui::BeginDisabled(m->bypass.load() && m->canBypass());
        if (m->drawSettings()) rack_.changed.store(true);
        ImGui::EndDisabled();
        ImGui::Spacing(); ImGui::Separator(); ImGui::Spacing();
        ImGui::PushStyleColor(ImGuiCol_Button, col::rgb(70, 40, 44));
        if (ImGui::Button("Modul entfernen")) { const int id = m->id; selected = 0; rack_.remove(id); }
        ImGui::PopStyleColor();
    }
    ImGui::Dummy(ImVec2(0, 10 * dpi));
    ImGui::PushStyleColor(ImGuiCol_Text, col::faint);
    ImGui::TextWrapped("Signalwerk nutzt Module aus OnAir (github.com/adswill/OnAir, GPLv3) mit Fehlerbehebungen, dazu RNNoise (BSD), Dear ImGui (MIT) "
                       "und miniaudio (MIT-0).");
    ImGui::PopStyleColor();
    ImGui::EndChild();
    ImGui::PopStyleVar();
    ImGui::PopStyleColor();
}

}  // namespace sw
