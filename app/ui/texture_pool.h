// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: textures the modules draw into (waterfalls, spectrograms). ImGui 1.92 uploads them through the renderer backend; they
// stay registered for the life of the program, and a released one is reused by the next module that asks for the same size.
#pragma once
#include "imgui.h"

namespace sw::ui {
ImTextureData* takeTexture(int w, int h);              // cleared to transparent black
void releaseTexture(ImTextureData* t);
void queueTextureRows(ImTextureData* t, int y, int h);  // rows y .. y + h changed: upload them
}
