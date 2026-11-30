// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: OnAir's network radios (lib/src/dec/source/source_kiwisdr.cpp, source_rtltcp.cpp, source_spyserver.cpp) for the app.
// The declarations are OnAir's own (native_common.h), which is private to the library.
#pragma once
#include "dect2/source/source.h"
#include <memory>
#include <string>

namespace dect2::native {
DeviceInfo kiwiSdrDevice(const std::string& host, int port);
std::unique_ptr<IqSource> makeKiwiSdr(const DeviceInfo& d);
DeviceInfo rtlTcpDevice(const std::string& host, int port);
std::unique_ptr<IqSource> makeRtlTcp(const DeviceInfo& d);
DeviceInfo spyServerDevice(const std::string& host, int port);
std::unique_ptr<IqSource> makeSpyServer(const DeviceInfo& d);
}  // namespace dect2::native
