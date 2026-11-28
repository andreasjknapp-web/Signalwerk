// SPDX-License-Identifier: GPL-3.0-or-later
#include "ui/texture_pool.h"
#include "imgui_internal.h"   // RegisterUserTexture
#include <algorithm>
#include <cstring>
#include <vector>

namespace sw::ui {
namespace {
std::vector<ImTextureData*> gFree;
}

void queueTextureRows(ImTextureData* t, int y, int h) {
    if (t->Status == ImTextureStatus_WantCreate) return;   // the whole texture goes up anyway
    ImTextureRect r{0, (unsigned short)y, (unsigned short)t->Width, (unsigned short)h};
    if (t->Status != ImTextureStatus_WantUpdates) { t->Updates.resize(0); t->UpdateRect = r; t->SetStatus(ImTextureStatus_WantUpdates); }
    else {
        const int y0 = std::min<int>(t->UpdateRect.y, y), y1 = std::max<int>(t->UpdateRect.y + t->UpdateRect.h, y + h);
        t->UpdateRect.x = 0; t->UpdateRect.y = (unsigned short)y0; t->UpdateRect.w = (unsigned short)t->Width; t->UpdateRect.h = (unsigned short)(y1 - y0);
    }
    t->Updates.push_back(r);
}

ImTextureData* takeTexture(int w, int h) {
    for (size_t i = 0; i < gFree.size(); i++) {
        ImTextureData* t = gFree[i];
        if (t->Width != w || t->Height != h) continue;
        gFree.erase(gFree.begin() + (long)i);
        std::memset(t->Pixels, 0, (size_t)t->GetSizeInBytes());
        queueTextureRows(t, 0, t->Height);
        return t;
    }
    auto* t = IM_NEW(ImTextureData)();
    t->Create(ImTextureFormat_RGBA32, w, h);
    ImGui::RegisterUserTexture(t);
    return t;
}

void releaseTexture(ImTextureData* t) { if (t) gFree.push_back(t); }

}  // namespace sw::ui
