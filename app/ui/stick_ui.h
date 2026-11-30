// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: the settings of one RTL-SDR stick (own name, frequency correction, default gain, bias-T, who uses it),
// shown in "Einstellungen" for every stick and in the RTL-SDR source and the spectrum analyser for theirs.
#pragma once

namespace sw::ui {
bool stickPanel(int index);   // true: something changed
void sticksSection();         // all sticks, with "neu suchen" (the settings popup)
}  // namespace sw::ui
