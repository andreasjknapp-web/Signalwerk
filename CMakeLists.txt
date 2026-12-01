cmake_minimum_required(VERSION 3.20)
project(Signalwerk LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(MSVC)
  add_compile_definitions(_USE_MATH_DEFINES NOMINMAX)
  add_compile_options(/utf-8)
  # static C/C++ runtime: Signalwerk.exe runs without the Visual C++ redistributable
  set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
endif()

# ---------------------------------------------------------------- libraries
# RNNoise (BSD-3-Clause, Xiph.Org / Mozilla), vendored as in OnAir
add_library(rnnoise STATIC
  third_party/rnnoise/src/denoise.c third_party/rnnoise/src/rnn.c third_party/rnnoise/src/rnn_data.c
  third_party/rnnoise/src/pitch.c third_party/rnnoise/src/kiss_fft.c third_party/rnnoise/src/celt_lpc.c)
target_include_directories(rnnoise PUBLIC third_party/rnnoise/include PRIVATE third_party/rnnoise/src)
if(NOT MSVC)
  target_link_libraries(rnnoise PUBLIC m)
endif()

# the signal processing taken from OnAir (filters so far; receivers and decoders follow)
add_library(swdsp STATIC
  lib/src/audio_cleanup.cpp lib/src/audio_control.cpp lib/src/neural_nr.cpp lib/src/am_proc.cpp
  lib/src/tones_proto.cpp lib/src/noise_blanker.cpp lib/src/dsp_compat.cpp lib/src/exact_resampler.cpp lib/src/iq_dsp.cpp
  lib/src/iq_file.cpp lib/src/files_proto_sw.cpp lib/src/sweep.cpp lib/src/sweep_io.cpp lib/src/wb/wb_bits.cpp lib/src/wb/wb_demod.cpp lib/src/wb/wb_dsp.cpp
  lib/src/wb/wb_export.cpp lib/src/wb/wb_gen.cpp lib/src/wb/wb_measure.cpp lib/src/wb/wb_source.cpp lib/src/wb/wb_view.cpp
  lib/src/x40/x40_cwkeying.cpp lib/src/x40/x40_fskan.cpp lib/src/x40/x40_afsk.cpp
  lib/src/x40/x40_evm.cpp lib/src/x40/x40_freqacc.cpp lib/src/x40/x40_pttlog.cpp lib/src/x40/x40_inputhealth.cpp lib/src/x40/x40_phasenoise.cpp lib/src/x40/x40_ssbtest.cpp lib/src/x40/x40_sinad.cpp lib/src/x40/x40_yfactor.cpp lib/src/x40/x40_noisefloor.cpp lib/src/x40/x40_nfmdev.cpp lib/src/x40/x40_txstability.cpp lib/src/x40/x40_papr.cpp lib/src/x40/x40_occbw.cpp lib/src/x40/x40_glitch.cpp lib/src/x40/x40_plnoise.cpp lib/src/x40/x40_occupancy.cpp lib/src/x40/x40_intermod.cpp lib/src/x40/x40_spur.cpp lib/src/x40/x40_hop.cpp lib/src/x40/x40_birdie.cpp lib/src/x40/x40_burst.cpp lib/src/x40/x40_speckurt.cpp)
target_include_directories(swdsp PUBLIC lib/include lib/src/x40)
target_link_libraries(swdsp PUBLIC rnnoise)

# libusb (LGPL-2.1) and the RTL-SDR Blog driver (GPL-2.0-or-later), vendored and linked statically: no rtlsdr.dll to install.
# On Windows the stick needs the WinUSB driver (Zadig) once.
set(LUSB third_party/libusb/libusb)
add_library(usb1 STATIC ${LUSB}/core.c ${LUSB}/descriptor.c ${LUSB}/hotplug.c ${LUSB}/io.c ${LUSB}/strerror.c ${LUSB}/sync.c)
target_include_directories(usb1 PUBLIC ${LUSB})
if(WIN32)
  target_sources(usb1 PRIVATE ${LUSB}/os/events_windows.c ${LUSB}/os/threads_windows.c ${LUSB}/os/windows_common.c
    ${LUSB}/os/windows_usbdk.c ${LUSB}/os/windows_winusb.c)
  target_include_directories(usb1 PRIVATE third_party/libusb/msvc)
else()
  target_sources(usb1 PRIVATE ${LUSB}/os/events_posix.c ${LUSB}/os/threads_posix.c ${LUSB}/os/linux_usbfs.c ${LUSB}/os/linux_netlink.c)
  target_include_directories(usb1 PRIVATE third_party/libusb/posix)
  find_package(Threads REQUIRED)
  target_link_libraries(usb1 PUBLIC Threads::Threads)
endif()
add_library(rtlsdr STATIC
  third_party/rtl-sdr-blog/src/librtlsdr.c third_party/rtl-sdr-blog/src/tuner_e4k.c third_party/rtl-sdr-blog/src/tuner_fc0012.c
  third_party/rtl-sdr-blog/src/tuner_fc0013.c third_party/rtl-sdr-blog/src/tuner_fc2580.c third_party/rtl-sdr-blog/src/tuner_r82xx.c)
target_include_directories(rtlsdr PUBLIC third_party/rtl-sdr-blog/include)
target_compile_definitions(rtlsdr PUBLIC rtlsdr_STATIC)
target_link_libraries(rtlsdr PUBLIC usb1)
if(MSVC)
  target_compile_options(usb1 PRIVATE /wd4996 /wd4200)
  target_compile_options(rtlsdr PRIVATE /wd4996 /wd4244 /wd4267)
else()
  target_compile_options(usb1 PRIVATE -w)
  target_compile_options(rtlsdr PRIVATE -w)
endif()

# Stage 6: the decoders taken over from OnAir (lib/src/dec), with stand-ins for what they call outside themselves (onair_stubs.cpp)
# OnAir's Rust protocol layers (ADS-B messages, AIS/NMEA, AX.25/APRS, POCSAG/FLEX): third_party/onair_rs, one no_std static library.
# Needs cargo/rustc >= 1.70; nothing is downloaded (no external crates).
find_program(SW_CARGO cargo HINTS $ENV{HOME}/.cargo/bin $ENV{USERPROFILE}/.cargo/bin REQUIRED)
set(SW_RS_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/onair_rs)
set(SW_RS_TARGET ${CMAKE_BINARY_DIR}/rust)
if(MSVC)
  set(SW_RS_LIB ${SW_RS_TARGET}/release/onair_rs.lib)
else()
  set(SW_RS_LIB ${SW_RS_TARGET}/release/libonair_rs.a)
endif()
file(GLOB_RECURSE SW_RS_SRC CONFIGURE_DEPENDS ${SW_RS_DIR}/*.rs ${SW_RS_DIR}/*.toml)
add_custom_command(OUTPUT ${SW_RS_LIB}
  COMMAND ${CMAKE_COMMAND} -E env --unset=MAKEFLAGS --unset=MFLAGS --unset=CARGO_MAKEFLAGS CARGO_TARGET_DIR=${SW_RS_TARGET}
          ${SW_CARGO} build --release --offline --manifest-path ${SW_RS_DIR}/Cargo.toml -p onair --features bare
  DEPENDS ${SW_RS_SRC} COMMENT "cargo build onair_rs" VERBATIM)
add_custom_target(onair_rs_cargo DEPENDS ${SW_RS_LIB})
add_library(onair_rs STATIC IMPORTED GLOBAL)
set_target_properties(onair_rs PROPERTIES IMPORTED_LOCATION ${SW_RS_LIB})
add_dependencies(onair_rs onair_rs_cargo)

# WDSP (Warren Pratt NR0V, OpenHPSDR; the C++ adaptation in SDRangel by F4EXB): spectral and LMS noise reduction, automatic notch, AGC.
# Only the parts Signalwerk uses; FFTW is replaced by third_party/wdsp/fftw3.h.
add_library(wdsp STATIC third_party/wdsp/emnr.cpp third_party/wdsp/anr.cpp third_party/wdsp/anf.cpp third_party/wdsp/wcpAGC.cpp third_party/wdsp/calculus.cpp)
target_include_directories(wdsp PUBLIC third_party/wdsp)
if(MSVC)
  target_compile_options(wdsp PRIVATE /W0 /bigobj)
else()
  target_compile_options(wdsp PRIVATE -w)
endif()

file(GLOB_RECURSE SW_DEC_SRC CONFIGURE_DEPENDS lib/src/dec/*.cpp)
add_library(swdec STATIC ${SW_DEC_SRC} third_party/karn_rs/init_rs_char.c third_party/karn_rs/decode_rs_char.c)   # Phil Karn's Reed-Solomon (APRS FX.25, LGPL)
target_include_directories(swdec PUBLIC lib/include PRIVATE third_party/imgui)
target_link_libraries(swdec PUBLIC swdsp onair_rs)
if(WIN32)
  target_link_libraries(swdec PUBLIC ws2_32 iphlpapi)   # the network radios (KiwiSDR, rtl_tcp, SpyServer)
endif()
if(MSVC)
  target_compile_options(swdec PUBLIC /Zc:preprocessor)   # __VA_OPT__ in OnAir's diag.h
  target_compile_options(swdec PRIVATE /wd4244 /wd4267 /wd4305 /wd4146)
endif()

include(cmake/embed.cmake)
set(GEN ${CMAKE_BINARY_DIR}/generated)
file(MAKE_DIRECTORY ${GEN})
filter_embed_fonts(${GEN})
filter_embed_assets(${GEN})

add_library(imgui STATIC
  third_party/imgui/imgui.cpp third_party/imgui/imgui_draw.cpp third_party/imgui/imgui_tables.cpp third_party/imgui/imgui_widgets.cpp)
target_include_directories(imgui PUBLIC third_party/imgui third_party/imgui/backends)

# ---------------------------------------------------------------- the rack, the modules, the UI
file(GLOB SW_MODULES CONFIGURE_DEPENDS app/modules/*.cpp)
add_library(swapp STATIC
  app/core/rack.cpp app/core/sticks.cpp app/core/http.cpp app/core/rigctl.cpp app/core/chain.cpp app/core/devices.cpp app/core/miniaudio_impl.c app/core/audio_decode.cpp
  ${SW_MODULES}
  app/ui/widgets.cpp app/ui/rack_ui.cpp app/ui/texture_pool.cpp app/ui/map_view.cpp app/ui/stick_ui.cpp app/ui/signal_path.cpp
  ${GEN}/fonts_embedded.cpp ${GEN}/assets_embedded.cpp)
target_include_directories(swapp PUBLIC app ${GEN} third_party/miniaudio)
target_include_directories(swapp PRIVATE third_party/stb)
target_link_libraries(swapp PUBLIC swdec swdsp imgui rtlsdr wdsp)
if(WIN32)
  target_link_libraries(swapp PUBLIC winmm winhttp ws2_32)
else()
  find_package(Threads REQUIRED)
  target_link_libraries(swapp PUBLIC Threads::Threads ${CMAKE_DL_LIBS} m)
endif()

if(WIN32)
  add_executable(Signalwerk WIN32 app/main_win32.cpp app/signalwerk.rc
    third_party/imgui/backends/imgui_impl_win32.cpp third_party/imgui/backends/imgui_impl_dx11.cpp)
  target_link_libraries(Signalwerk PRIVATE swapp d3d11 dxgi d3dcompiler dwmapi comdlg32 shell32)
else()
  add_executable(signalwerk_preview tools/preview.cpp)
  target_include_directories(signalwerk_preview PRIVATE third_party/stb)
  target_link_libraries(signalwerk_preview PRIVATE swapp)
endif()

# ---------------------------------------------------------------- tests
enable_testing()
file(GLOB SW_TESTS CONFIGURE_DEPENDS tests/test_*.cpp tests/onair/test_*.cpp)   # tests/onair: OnAir's own tests of what was taken over
foreach(t ${SW_TESTS})
  get_filename_component(name ${t} NAME_WE)
  add_executable(${name} ${t})
  target_include_directories(${name} PRIVATE third_party/stb)
  target_link_libraries(${name} PRIVATE swapp)
  add_test(NAME ${name} COMMAND ${name})
endforeach()
