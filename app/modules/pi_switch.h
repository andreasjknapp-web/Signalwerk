// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk Paket 10b: the switch for the Pi universal receiver (one stick on the Pi: ADS-B with readsb or 433 MHz with rtl_433, by
// hand). The Pi helper (pi/signalwerk-pi.py) listens on port 30100. The same row stands in the ADS-B and the sensor module.
#pragma once
#include <string>

namespace sw::pi {
// the row: address, the mode now, the two buttons; true when the address changed (to be saved)
bool switchRow(std::string& host);
// the mode the helper reported last ("adsb", "ism", "" unknown) and the message
std::string modeOf(const std::string& host);
}  // namespace sw::pi
