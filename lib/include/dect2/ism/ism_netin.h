// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk Paket 10b: sensors from the network – rtl_433 on another computer (the Raspberry Pi on the attic) sends one JSON object
// per line ("rtl_433 -F json -M level -M time:unix"), here over TCP from the Pi helper (pi/signalwerk-pi.py, port 30433).
// Also the Pi helper's control line (port 30100): "STATUS" / "MODE adsb" / "MODE ism".
#pragma once
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace dect2 {

struct IsmNetField { std::string key, name, unit, text; double value = 0; int decimals = 1; };
struct IsmNetReading {
    int64_t wall = 0;            // Unix time (rtl_433's "time", else now)
    std::string model, id, channel, type;   // type: rtl_433's "type" (e.g. "TPMS"), may be empty
    int battery = -1;            // 1 ok, 0 low, -1 not sent
    std::vector<IsmNetField> fields;
    float rssiDb = -200, snrDb = -200, noiseDb = -200;   // with -M level
    double freqHz = 0;
    int source = 0;              // 1 for the first network source
};
// one line of rtl_433 JSON; false when it is not a reading (no model)
bool ismParseRtl433Json(const std::string& line, IsmNetReading& r);

struct IsmNetSourceInfo { std::string name, error; int state = 0; uint64_t lines = 0; };

class IsmNetIn {
public:
    IsmNetIn();
    ~IsmNetIn();
    void setCallback(std::function<void(const IsmNetReading&)> cb);   // from the connection threads
    void setSources(const std::vector<std::string>& hostPorts, bool allowNonLan);   // host:port (default port 30433)
    std::vector<IsmNetSourceInfo> info() const;
    void stop();
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

// the Pi helper's control line: one command, one reply line ("MODE adsb running"); false with err
bool piHelperCommand(const std::string& hostPort, const std::string& cmd, std::string& reply, std::string& err, int timeoutMs = 4000);

} // namespace dect2
