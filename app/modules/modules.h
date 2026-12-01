// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: the module types built into the program (registry.cpp lists them for "Modul hinzufügen").
#pragma once
#include <functional>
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
Module* makeRtlSdr();   // the SDR module (RTL-SDR stick, KiwiSDR, rtl_tcp, SpyServer); type id "rtl_sdr" kept for the chain files

// an IQ source that others may tune: the decoders' "SDR hierher stellen", a double click in the spectrum explorer
class IqTunable {
public:
    virtual ~IqTunable() = default;
    // centre the band on centreHz with at least minRateHz samples a second (0: keep the rate); false with the reason when it cannot
    virtual bool tuneTo(double centreHz, double minRateHz, std::string* why) = 0;
    virtual std::string tunableName() const = 0;
};
// the IQ source in front of a module: along the cable into its input 0, through modules that pass IQ on (set by the rack window)
extern std::function<Module*(int moduleId)> gIqSourceOf;
IqTunable* iqTunableFor(int moduleId);
// stage 8: WDSP noise reduction (wdsp_nr.cpp)
Module* makeWdspNr();
void wdspTestSet(Module* m, bool nr2, bool nr1, bool anf, int agc);   // tests
// Vorrang (1.12.2026): DeepFilterNet and the speech processor
Module* makeDeepFilter();
bool deepFilterTestReady(Module* m, int ms, std::string* why);   // tests: waits for the model; false with the reason when it is missing
void deepFilterTestSet(Module* m, bool automatic, float limDb);
Module* makeSpeechProcessor();
float speechTestFloor(Module* m);
// Paket 10a: the weather fax gallery (decoders.cpp): the film's pictures (labels), sel < 0 counts from the newest
std::vector<std::string> faxTestFilm(const std::string& dir, int sel, bool sameSlot);
// previews: the new views
void faxTestGallery(Module* m, const std::string& dir, int sel);
void ismTestView(Module* m, int tab, int sel);
void aisTestView(Module* m, int tab, uint32_t sel);
// Paket 10a: the station alarm (wecker.cpp)
Module* makeWecker();
void weckerTestSet(Module* m, const std::string& entries, float thrDb);   // "name~khz~mode~action~times~on|..."
void weckerTestTick(Module* m, double now, int utcMinute);
std::vector<std::string> weckerTestAlerts(Module* m);
bool weckerTestInWindow(const std::string& times, int minute);
// a notice outside the window (Windows: a sound and a flashing task bar button), set by main
using NotifyFn = void (*)(const std::string& title, const std::string& text);
extern NotifyFn gNotify;
// stage 8: the frequency scanner (scanner.cpp)
Module* makeScanner();
void scannerTestSet(Module* m, int mode, double startKHz, double stopKHz, double stepKHz, const std::string& list, int bwIdx, float sqlDb, float hangS);
void scannerTestTick(Module* m, double now);
void scannerTestSkip(Module* m);
std::vector<std::pair<double, std::string>> scannerTestHits(Module* m);
std::string scannerTestStatus(Module* m);
// tests (sdr.cpp)
void sdrTestSetSource(Module* m, int kind, const std::string& host, int port);   // kind 0 USB, 1 KiwiSDR, 2 rtl_tcp, 3 SpyServer
bool sdrTestTune(Module* m, double centre, double minRate, std::string* why);
double sdrTestFreq(Module* m);
double sdrTestRate(Module* m);
double sdrTestLiveRate(Module* m);
Module* makeIqTestSignal();
Module* makeIqNoiseBlanker();
Module* makeReceiver();
Module* makeIqExplorer();
Module* makeIqRecorder();
Module* makeIqFilePlayer();
void iqRecorderSetup(Module* m, const std::string& folder, int format);   // format 0 SigMF, 1 IQ WAV
bool iqRecorderStart(Module* m);
std::string iqRecorderStop(Module* m);
bool iqFileLoad(Module* m, const std::string& path);
bool iqFileAtEnd(Module* m);
Module* makeAnalyser();
void analyserUseFake(Module* m, double lo, double hi);   // a synthetic band instead of the stick (tests, preview)
int analyserSweeps(Module* m);
std::vector<std::pair<double, double>> analyserSignals(Module* m);   // frequency, dB over the noise
Module* makeWorkbench();
bool workbenchOpen(Module* m, const std::string& path);
bool workbenchSnapshot(Module* m);
void workbenchShowTab(Module* m, int tab);   // 0 Messen, 1 Demodulieren, 2 Bits, 3 Export
void workbenchSelect(Module* m, uint64_t t0, uint64_t t1, double f0, double f1);
std::string workbenchMeasureText(Module* m, double* obw, double* baud);
size_t workbenchDemodBits(Module* m, int kind, double baud, std::vector<uint8_t>* bits);
// stage 6a: decoders for the sound of a short-wave receiver (decoders.cpp)
Module* makeFax();
Module* makeNavtex();
Module* makeRtty();
Module* makeKbd();
Module* makePsk();
Module* makeCwDecoder();
std::string decoderText(Module* m);   // tests: the decoded text
void rttyTestSet(Module* m, int baud, int shift, bool aut);
void kbdTestSet(Module* m, int fam, int tonesIdx, int bwIdx, double centre);
void navtexTestCentre(Module* m, double hz);
bool faxTestImage(Module* m, int* state, int* lines, int* width);
// stage 6b: decoders on the IQ band of an RTL-SDR stick (rtl_decoders.cpp)
Module* makeAdsb();
Module* makeAis();
Module* makeAprs();
Module* makePager();
Module* makeIsm();
void rtlDecoderSync(Module* m);                 // tests: wait until the queued IQ is decoded
std::string rtlDecoderText(Module* m);          // tests: what was decoded
void rtlDecoderSetFreq(Module* m, double hz);
void ismTestRealtime(Module* m, bool on);
void adsbTestReference(Module* m, double lat, double lon);
bool adsbTestInfo(Module* m, uint32_t icao, double* distKm, double* bearing, int* trackPoints, unsigned long long* positions);
void adsbTestSelect(Module* m, uint32_t icao, int zoom, int tab = -1);   // tab 0 table, 1 map, 2 weather, 3 range, 4 warnings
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
enum FileKind { FileAudio = 0, FileIq = 1, FileAny = 2, FileCsv = 3 };
using FileDialogFn = std::string (*)(const char* title, int kind);                          // open; "" when cancelled
using SaveDialogFn = std::string (*)(const char* title, const char* defaultName, int kind);  // save as; "" when cancelled
using OpenFolderFn = void (*)(const std::string& folder);
extern FileDialogFn gFileDialog;
extern SaveDialogFn gSaveDialog;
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
