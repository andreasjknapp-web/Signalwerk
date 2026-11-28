// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: the module types built into the program (registry.cpp lists them for "Modul hinzufügen").
#pragma once
#include "core/module.h"
#include <string>
#include <utility>
#include <vector>

namespace sw {

Module* makeAudioIn();
Module* makeLoopbackIn();
Module* makeSpeaker();
Module* makeCleanup();
Module* makeControl();
Module* makeSpectrum();
Module* makeTestSignal();
Module* makeLevelMeter();
Module* makeRecorder();
Module* makeFilePlayer();
Module* makeCwKeying();
Module* makeFskAnalysis();
Module* makeAfskAnalysis();
Module* makeRtlSdr();
Module* makeIqTestSignal();
Module* makeIqNoiseBlanker();
Module* makeReceiver();
Module* makeIqExplorer();
void addIqMeterTypes(std::vector<ModuleInfo>& v);   // the 22 IQ instruments and interference finders (iq_meters.cpp)
std::string iqMeterHeadline(Module* m);
std::vector<std::pair<std::string, std::string>> iqMeterFacts(Module* m);
std::vector<std::string> iqMeterRows(Module* m);
void iqMeterSetFreq(Module* m, double hz);

// where the receivers listen: they publish it every frame, spectrum explorers draw it (UI thread)
struct RxMark {
    int id = 0;
    double hz = 0, lo = 0, hi = 0;   // tuned frequency and channel edges relative to it
    std::string label;
};
void publishRxMark(const RxMark& m);
void dropRxMark(int id);
std::vector<RxMark> rxMarks();

// file dialogs: set by the Windows program (main_win32.cpp); without them the modules show a text field only
using FileDialogFn = std::string (*)(const char* title);
using OpenFolderFn = void (*)(const std::string& folder);
extern FileDialogFn gFileDialog;
extern OpenFolderFn gOpenFolder;

// for tests
std::string meterHeadline(Module* m);
std::vector<std::pair<std::string, std::string>> meterFacts(Module* m);
bool recorderStart(Module* m, const std::string& folder, int format, bool mono, std::string* file);
void recorderStop(Module* m);
bool filePlayerLoad(Module* m, const std::string& path, bool loop);
bool filePlayerAtEnd(Module* m);
void receiverSetForTest(Module* m, int mode, double hz);   // mode: 0 AM, 1 USB, 2 LSB, 3 CW, 4 NFM, 5 WFM
void iqTestSetup(Module* m, int rateIdx, double centreHz);
void explorerClick(Module* m, double hz);

std::string deviceOfModule(Module* m);   // the sound device a source or speaker uses ("" = default or not a device module)

}  // namespace sw
