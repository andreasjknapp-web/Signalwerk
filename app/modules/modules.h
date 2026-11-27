// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: the module types built into the program (registry.cpp lists them for "Modul hinzufügen").
#pragma once
#include "core/module.h"
#include <string>

namespace sw {

Module* makeAudioIn();
Module* makeLoopbackIn();
Module* makeSpeaker();
Module* makeCleanup();
Module* makeControl();
Module* makeSpectrum();
Module* makeTestSignal();

std::string deviceOfModule(Module* m);   // the sound device a source or speaker uses ("" = default or not a device module)

}  // namespace sw
