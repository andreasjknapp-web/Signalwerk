// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk stage 7: what OnAir's network radios (KiwiSDR, rtl_tcp, SpyServer) need from the rest of OnAir.
//  - the descriptors of a radio's own settings (OnAir's source.cpp, copied: the three small builders),
//  - the capability readers of radios Signalwerk does not offer (SDR++ server, NRSP-ST, TCI): nothing to add.
#include "dect2/net/net_proto.h"
#include "dect2/net/remote_api.h"
#include "dect2/source/source.h"

namespace dect2 {

RadioSetting ppmSetting(double step) {
    RadioSetting r;
    r.type = RadioSetting::Number;
    r.key = "ppm";
    r.label = "Frequency correction";
    r.help = "The radio's clock error in ppm (parts per million).";
    r.minV = -200; r.maxV = 200; r.step = step > 0 ? step : 0.1; r.unit = "ppm";
    r.def = "0";
    return r;
}
RadioSetting boolSetting(const std::string& key, const std::string& label, const std::string& help, bool def, bool restart) {
    RadioSetting r;
    r.type = RadioSetting::Bool;
    r.key = key; r.label = label; r.help = help;
    r.def = def ? "1" : "0";
    r.restart = restart;
    return r;
}
RadioSetting choiceSetting(const std::string& key, const std::string& label, const std::string& help, std::vector<std::string> values,
                           std::vector<std::string> names, const std::string& def, bool restart) {
    RadioSetting r;
    r.type = RadioSetting::Choice;
    r.key = key; r.label = label; r.help = help;
    r.values = std::move(values); r.names = std::move(names);
    if (r.names.size() != r.values.size()) r.names = r.values;
    r.def = def;
    r.restart = restart;
    return r;
}

// the WebSocket handshake key (OnAir: remote_api.cpp, a thin wrapper over the Rust protocol code)
std::string wsAcceptKey(const std::string& key) { return netp::wsAcceptKey(key); }

namespace native {
void sdrppCaps(DeviceInfo&) {}
void nrspStCaps(DeviceInfo&) {}
void tciCaps(DeviceInfo&) {}
}  // namespace native

}  // namespace dect2
