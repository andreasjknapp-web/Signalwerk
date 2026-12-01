// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: the main window: top bar, the canvas with module boxes and cables, and the inspector with the selected module's settings.
#pragma once
#include "core/rack.h"
#include "core/chain.h"
#include "core/rigctl.h"
#include "widgets.h"
#include <map>
#include <string>
#include <vector>

namespace sw {

struct AppSettings {
    int bufferMs = 40;
    bool autoStart = false;
    bool startDefault = true;
    bool rigOn = false, rigAny = false;   // the rigctl server (WSJT-X, fldigi ...); rigAny: reachable from the network, not only this computer
    int rigPort = 4532, rigTarget = 0;    // rigTarget: the module id (0 = the first receiver)   // start with the standard chain ("Werkseinstellungen"), not the last one
    std::string chainName = "Meine Kette";
    int winW = 1440, winH = 900;
    int view = 0;                          // 0: signal path (stage 9), 1: rack with cables
};

std::string appDataDir();                       // %APPDATA%\Signalwerk or ~/.config/signalwerk
std::string chainsDir();                        // <appdata>/Ketten
bool loadAppSettings(AppSettings& s);
bool saveAppSettings(const AppSettings& s);
std::vector<std::string> listChains();          // names of the saved chains (without .swk)

class RackUi {
public:
    void rigService();   // rigctl: the target module, the queued commands (every frame)
    std::string rigErr_;
    RackUi(Rack& rack, AppSettings& settings);
    void draw();
    void autosave(double now);                  // saves the working chain a few seconds after a change
    void saveOnExit();
    void startRack();
    int selected = 0;                           // module id shown in the inspector
    std::string message;                        // short notice at the bottom (cable refused, chain saved, ...)
    double messageTime = -100.0;

private:
    void topBar();
    void canvas(float w, float h);
    void inspector(float w, float h);
    void addMenu();
    void notify(const std::string& m);
    // stage 9: the signal-path view (signal_path.cpp)
    void signalView(float w, float h);
    void rail(float h);
    void stage(float w, float h);
    void lanesArea(float w, float h);
    void libraryList(const std::vector<std::string>& cats, int anchor);
    void libraryMenu(int anchor);
    void freqDisplay(RigTarget* t, ImDrawList* dl, ImVec2 at, float size);
    ImU32 sigColour(Module* m) const;
    std::vector<Lane> lanes_;
    int addAnchor_ = 0, menuId_ = 0, pendingRemove_ = 0;
    float freqRight_ = 0;
    double runStart_ = -1;
    bool abOff_ = false;   // the before/after key: the sound filters off

    Rack& rack_;
    AppSettings& s_;
    ImVec2 pan_{0, 0};
    // cable being dragged: from an output (module, port)
    bool dragging_ = false;
    int dragModule_ = 0, dragPort_ = 0;
    struct PortPos { ImVec2 p; PortType type; };
    std::map<std::pair<int, int>, PortPos> inPos_, outPos_;
    double lastChange_ = -1.0;
    char nameBuf_[128] = {};
    char renameBuf_[128] = {};
    int renameId_ = 0;
};

}  // namespace sw
