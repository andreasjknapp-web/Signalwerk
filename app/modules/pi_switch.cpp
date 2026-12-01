// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk Paket 10b: see pi_switch.h. The commands run on a worker thread (switching takes a few seconds on the Pi).
#include "pi_switch.h"
#include "dect2/ism/ism_netin.h"
#include "ui/widgets.h"
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <map>
#include <mutex>
#include <thread>

namespace sw::pi {
namespace {
struct State { std::string mode, msg; bool busy = false; double asked = -1e9; };
std::mutex mu;
std::condition_variable cv;
std::map<std::string, State> states;
std::deque<std::pair<std::string, std::string>> jobs;   // (host, command)
std::thread worker;
bool quit = false;
struct Stop { ~Stop() { { std::lock_guard<std::mutex> lk(mu); quit = true; } cv.notify_all(); if (worker.joinable()) worker.join(); } } stopAtExit;

void run() {
    for (;;) {
        std::pair<std::string, std::string> j;
        {
            std::unique_lock<std::mutex> lk(mu);
            cv.wait(lk, [] { return quit || !jobs.empty(); });
            if (quit) return;
            j = jobs.front();
            jobs.pop_front();
        }
        std::string reply, err;
        const bool ok = dect2::piHelperCommand(j.first, j.second, reply, err);
        std::lock_guard<std::mutex> lk(mu);
        State& s = states[j.first];
        s.busy = false;
        if (!ok) { s.mode.clear(); s.msg = "nicht erreichbar: " + err; continue; }
        // "MODE adsb running" / "MODE ism running" / "ERR ..."
        if (reply.rfind("MODE ", 0) == 0) {
            const size_t sp = reply.find(' ', 5);
            s.mode = reply.substr(5, sp == std::string::npos ? std::string::npos : sp - 5);
            s.msg = reply.find("running") != std::string::npos ? "läuft" : reply.substr(sp == std::string::npos ? reply.size() : sp + 1);
        } else { s.msg = reply; }
    }
}
void ask(const std::string& host, const std::string& cmd) {
    std::lock_guard<std::mutex> lk(mu);
    if (!worker.joinable()) worker = std::thread(run);
    states[host].busy = true;
    jobs.emplace_back(host, cmd);
    cv.notify_one();
}
}  // namespace

std::string modeOf(const std::string& host) { std::lock_guard<std::mutex> lk(mu); auto it = states.find(host); return it == states.end() ? "" : it->second.mode; }

bool switchRow(std::string& host) {
    const float dpi = ImGui::GetStyle().FontScaleDpi;
    bool ch = false;
    ui::label("Pi-Empfänger");
    char buf[128];
    std::snprintf(buf, sizeof buf, "%s", host.c_str());
    ImGui::SetNextItemWidth(170 * dpi);
    if (ImGui::InputTextWithHint("##pihost", "raspberrypi.local", buf, sizeof buf, ImGuiInputTextFlags_EnterReturnsTrue) || ImGui::IsItemDeactivatedAfterEdit()) {
        if (host != buf) { host = buf; ch = true; }
    }
    if (host.empty()) { ImGui::SameLine(); ui::help("Adresse des Raspberry Pi mit dem Signalwerk-Helfer (Anleitung „Pi-Empfänger“). Dann lässt sich hier zwischen ADS-B und 433 MHz umschalten."); return ch; }
    State s;
    const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    bool askNow = false;
    {
        std::lock_guard<std::mutex> lk(mu);
        State& st = states[host];
        if (!st.busy && now - st.asked > 15) { st.asked = now; askNow = true; }   // the mode is asked every 15 s while the row is shown
        s = st;
    }
    if (askNow) ask(host, "STATUS");
    ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::kLabelW * dpi);
    ImGui::BeginDisabled(s.busy);
    auto modeBtn = [&](const char* label, const char* mode) {
        const bool on = s.mode == mode;
        if (on) ImGui::PushStyleColor(ImGuiCol_Button, col::v(col::accent));
        if (ImGui::Button(label) && !on) ask(host, std::string("MODE ") + mode);
        if (on) ImGui::PopStyleColor();
    };
    modeBtn("ADS-B (Flugzeuge)", "adsb");
    ImGui::SameLine();
    modeBtn("433 MHz (Sensoren)", "ism");
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::PushStyleColor(ImGuiCol_Text, s.mode.empty() ? col::warn : col::dim);
    ImGui::TextUnformatted(s.busy ? "schaltet …" : s.msg.empty() ? "frage nach …" : s.msg.c_str());
    ImGui::PopStyleColor();
    return ch;
}

}  // namespace sw::pi
