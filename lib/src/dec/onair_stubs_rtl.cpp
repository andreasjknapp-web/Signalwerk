// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk stage 6b: what OnAir's RTL-SDR decoders call outside the decoding itself, as quiet placeholders.
// The rule engine, the data feeds (SBS, Beast, AIS / APRS-IS forwarding, KISS), the Wireshark output, the session statistics,
// the marine incident board, external ADS-B sources and satellite orbits are parts of OnAir that Signalwerk does not have:
// each call does nothing (and every "is anyone listening" question answers no), so the decoders do only what they decode.
#include "dect2/adsb/adsb_feedin.h"
#include "dect2/automation/engine.h"
#include "dect2/geo/passes.h"
#include "dect2/marine/marine_incident.h"
#include "dect2/net/feed_targets.h"
#include "dect2/net/feeds.h"
#include "dect2/session/mode_adapters.h"
#include "dect2/wirecap/wire.h"

namespace dect2 {

namespace automation {
struct Engine::Impl {};
Engine::Engine() {}
Engine::~Engine() {}
void Engine::submit(Event&&) {}
Engine& global() { static Engine e; return e; }
}  // namespace automation

struct Feeds::Impl {};
Feeds::Feeds() { for (auto& w : want_) w.store(false); }
Feeds::~Feeds() {}
Feeds& Feeds::get() { static Feeds f; return f; }
void Feeds::adsb(const FeedAdsbFrame&) {}
void Feeds::ais(const std::vector<std::string>&) {}
void Feeds::aprs(const std::vector<uint8_t>&, const std::string&, const std::string&, const std::string&, const std::string&, bool) {}
void Feeds::kiss(const uint8_t*, size_t) {}

struct FeedTargets::Impl {};
FeedTargets::FeedTargets() {}
FeedTargets& FeedTargets::get() { static FeedTargets t; return t; }
bool FeedTargets::wantAdsb() const { return false; }
bool FeedTargets::wantAis() const { return false; }

namespace wire {
struct Hub::Impl {};
Hub::Hub() { for (auto& o : on_) o.store(false); }
Hub::~Hub() {}
Hub& Hub::get() { static Hub h; return h; }
void Hub::publish(Chan, const uint8_t*, size_t, int64_t) {}
}  // namespace wire

namespace sess {
void observeAdsb(const AdsbTelemetry&, uint16_t) {}
void observeAis(const AisTelemetry&, uint16_t) {}
void observePacket(const PacketTelemetry&, uint16_t) {}
void observePager(const PagerTelemetry&, uint16_t) {}
}  // namespace sess

namespace marine {
IncidentBoard& IncidentBoard::global() { static IncidentBoard b; return b; }
void IncidentBoard::onAis(const AisVessel&, double) {}
void incidentFlush(const std::function<void(const std::string&)>&) {}
}  // namespace marine

// external ADS-B sources (network): none
struct AdsbFeedIn::Impl {};
AdsbFeedIn::AdsbFeedIn() {}
AdsbFeedIn::~AdsbFeedIn() {}
void AdsbFeedIn::setSink(Sink) {}
void AdsbFeedIn::setSources(const std::vector<std::string>&, bool) {}
std::vector<AdsbSourceInfo> AdsbFeedIn::info() const { return {}; }
void AdsbFeedIn::stop() {}

// satellite AIS (orbit prediction): not used on the ground
bool Sgp4::init(const Tle&) { return false; }
bool lookAt(const Sgp4&, const Observer&, double, Look&) { return false; }
double dopplerHz(double, double) { return 0; }

}  // namespace dect2
