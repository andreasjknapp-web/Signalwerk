// SPDX-License-Identifier: GPL-3.0-or-later
#include "ui/stick_ui.h"
#include "core/sticks.h"
#include "ui/widgets.h"
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <string>

namespace sw::ui {

bool stickPanel(int index) {
    const float dpi = ImGui::GetStyle().FontScaleDpi;
    bool ch = false;
    ImGui::PushID(index);
    sticks::Config c = sticks::config(index);
    std::string prod, key;
    for (const auto& x : sticks::list()) if (x.index == index) { prod = x.name + (x.serial.empty() ? "" : "  ·  Seriennummer " + x.serial); key = x.key; }
    ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
    ImGui::TextWrapped("%s", prod.empty() ? "nicht angesteckt" : prod.c_str());
    ImGui::PopStyleColor();
    const std::string user = sticks::userOf(index);
    ui::label("benutzt von");
    if (user.empty()) ImGui::TextColored(col::v(col::good), "frei");
    else {
        ImGui::TextUnformatted(user.c_str());
        ImGui::SameLine();
        if (ImGui::SmallButton("freigeben")) sticks::requestRelease(index);
        ImGui::SameLine(); ui::help("Das Modul schließt den Stick; ein anderes Modul kann ihn dann nehmen.");
    }
    ui::label("eigener Name");
    char buf[64];
    std::snprintf(buf, sizeof buf, "%s", c.label.c_str());
    ImGui::SetNextItemWidth(std::min(ImGui::GetContentRegionAvail().x, 240 * dpi));
    if (ImGui::InputTextWithHint("##name", "z. B. Dachantenne", buf, sizeof buf)) { c.label = buf; ch = true; }
    ui::label("Korrektur");
    ImGui::SetNextItemWidth(std::min(ImGui::GetContentRegionAvail().x, 240 * dpi));
    if (ImGui::SliderInt("##ppm", &c.ppm, -100, 100, "%d ppm", ImGuiSliderFlags_AlwaysClamp)) ch = true;
    ImGui::SameLine(); ui::help("Gleicht die Ungenauigkeit des Quarzes im Stick aus. Am einfachsten an einem bekannten Sender ausmessen "
                                "(z. B. einem UKW-Sender, der genau auf seiner Frequenz liegen muss). RTL-SDR Blog V3/V4 und NESDR mit TCXO: meist 0 bis 2 ppm.");
    ui::label("Verstärkung");
    const auto& gs = sticks::standardGains();
    int sel = 0;   // 0 automatic, 1.. the steps
    if (c.gainTenth >= 0) { sel = 1; for (int i = 0; i < (int)gs.size(); i++) if (std::abs(gs[(size_t)i] - c.gainTenth) < std::abs(gs[(size_t)sel - 1] - c.gainTenth)) sel = i + 1; }
    char shown[32];
    if (sel == 0) std::snprintf(shown, sizeof shown, "automatisch"); else std::snprintf(shown, sizeof shown, "%.1f dB", gs[(size_t)sel - 1] / 10.0);
    ImGui::SetNextItemWidth(std::min(ImGui::GetContentRegionAvail().x, 240 * dpi));
    if (ImGui::BeginCombo("##gain", shown)) {
        if (ImGui::Selectable("automatisch", sel == 0)) { c.gainTenth = -1; ch = true; }
        for (int i = 0; i < (int)gs.size(); i++) {
            char t[24]; std::snprintf(t, sizeof t, "%.1f dB", gs[(size_t)i] / 10.0);
            if (ImGui::Selectable(t, sel == i + 1)) { c.gainTenth = gs[(size_t)i]; ch = true; }
        }
        ImGui::EndCombo();
    }
    ImGui::SameLine(); ui::help("Gilt für alle Module, deren Verstärkung auf „wie Stick“ steht.");
    ui::label("Bias-T (5 V)");
    if (ui::toggle("##bias", &c.bias)) ch = true;
    ImGui::SameLine(); ui::help("Speist einen aktiven Antennenverstärker oder ein LNA über das Antennenkabel. Nur einschalten, wenn einer dran ist – "
                                "eine passive Antenne mit Gleichstrom-Kurzschluss (z. B. manche Loops) kann den Stick sonst überlasten.");
    if (c.bias) { ImGui::SameLine(); ImGui::TextColored(col::v(col::warn), "an"); }
    if (ch) sticks::setConfig(index, c);
    ImGui::PopID();
    return ch;
}

void sticksSection() {
    const float dpi = ImGui::GetStyle().FontScaleDpi;
    ImGui::PushFont(fonts().bold, 0.f); ImGui::TextUnformatted("RTL-SDR-Sticks"); ImGui::PopFont();
    ImGui::SameLine();
    const bool rescan = ImGui::SmallButton("neu suchen");
    const auto list = sticks::list(rescan);
    if (list.empty()) {
        ImGui::PushStyleColor(ImGuiCol_Text, col::faint);
        ImGui::TextWrapped("Kein Stick gefunden. Unter Windows braucht jeder Stick einmal den WinUSB-Treiber (mit Zadig, siehe LIESMICH).");
        ImGui::PopStyleColor();
        return;
    }
    for (const auto& x : list) {
        ImGui::Spacing();
        ImGui::PushFont(fonts().bold, 0.f);
        ImGui::Text("%d  %s", x.index + 1, sticks::displayName(x.index).c_str());
        ImGui::PopFont();
        ImGui::Indent(12 * dpi);
        stickPanel(x.index);
        ImGui::Unindent(12 * dpi);
    }
}

}  // namespace sw::ui
