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

std::string deviceOfModule(Module* m);   // the sound device a source or speaker uses ("" = default or not a device module)

}  // namespace sw
