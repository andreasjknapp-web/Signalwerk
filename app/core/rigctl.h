// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk stage 8: a Hamlib "rigctld" (NET rigctl, model 2) for other programs: WSJT-X, JTDX, fldigi, loggers, gpredict ask the frequency
// and the mode of a module of the rack (the general receiver or the SDR module) and set them, as if Signalwerk were a radio.
// Listens on 127.0.0.1 (or, when allowed, on every network interface) at port 4532. The network threads only read and queue; every command
// that changes something runs on the UI thread (RackUi calls service() each frame), so the modules see no foreign threads.
// Signalwerk never transmits: PTT is accepted (some programs insist) and stays off.
#pragma once
#include <string>

namespace sw {
class Module;

// what a module offers to rigctl (implemented by the receiver and the SDR module)
class RigTarget {
public:
    virtual ~RigTarget() = default;
    virtual double rigFreq() const = 0;
    virtual bool rigSetFreq(double hz, std::string* why) = 0;   // UI thread
    virtual std::string rigMode() const { return "USB"; }        // Hamlib names: USB LSB CW AM FM WFM
    virtual int rigPassband() const { return 0; }
    virtual bool rigSetMode(const std::string& mode, int passband) { (void)mode; (void)passband; return false; }   // UI thread
};

namespace rigctl {
bool start(int port, bool anyInterface, std::string* err);   // false: the port is taken (err says)
void stop();
bool running();
int clients();
std::string lastCommand();                                   // for the settings ("F 14074000")
// the module the commands go to (0: the first RigTarget in the rack); found by the rack window
void setTarget(RigTarget* t, const std::string& name);
std::string targetName();
void service();                                              // UI thread: runs the queued commands
std::string handle(const std::string& line);                 // one command line -> the answer (tests; runs set commands at once)
}  // namespace rigctl
}  // namespace sw
