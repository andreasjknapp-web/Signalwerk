// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: the Windows program. A Win32 window with Direct3D 11, Dear ImGui on top (based on Dear ImGui's example_win32_directx11, MIT).
#include <windows.h>
#include <algorithm>
#include "ui/map_view.h"
#include "core/rigctl.h"
#include "core/devices.h"
#include "core/rack.h"
#include "ui/rack_ui.h"
#include "ui/widgets.h"
#include "modules/modules.h"
#include <commdlg.h>
#include <shellapi.h>
#include <string>
#include "imgui.h"
#include "imgui_impl_dx11.h"
#include "imgui_impl_win32.h"
#include <d3d11.h>
#include <dwmapi.h>

static ID3D11Device* g_dev = nullptr;
static ID3D11DeviceContext* g_ctx = nullptr;
static IDXGISwapChain* g_swap = nullptr;
static bool g_occluded = false;
static UINT g_resizeW = 0, g_resizeH = 0;
static ID3D11RenderTargetView* g_rtv = nullptr;
static int g_winW = 0, g_winH = 0;

static void createRenderTarget() {
    ID3D11Texture2D* back = nullptr;
    g_swap->GetBuffer(0, IID_PPV_ARGS(&back));
    if (back) { g_dev->CreateRenderTargetView(back, nullptr, &g_rtv); back->Release(); }
}
static void cleanupRenderTarget() { if (g_rtv) { g_rtv->Release(); g_rtv = nullptr; } }

static bool createDevice(HWND hwnd) {
    DXGI_SWAP_CHAIN_DESC sd{};
    sd.BufferCount = 2;
    sd.BufferDesc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    sd.BufferDesc.RefreshRate.Numerator = 60; sd.BufferDesc.RefreshRate.Denominator = 1;
    sd.Flags = DXGI_SWAP_CHAIN_FLAG_ALLOW_MODE_SWITCH;
    sd.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
    sd.OutputWindow = hwnd;
    sd.SampleDesc.Count = 1;
    sd.Windowed = TRUE;
    sd.SwapEffect = DXGI_SWAP_EFFECT_DISCARD;
    D3D_FEATURE_LEVEL fl;
    const D3D_FEATURE_LEVEL levels[2] = {D3D_FEATURE_LEVEL_11_0, D3D_FEATURE_LEVEL_10_0};
    HRESULT r = D3D11CreateDeviceAndSwapChain(nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, 0, levels, 2, D3D11_SDK_VERSION, &sd, &g_swap, &g_dev, &fl, &g_ctx);
    if (r == DXGI_ERROR_UNSUPPORTED) r = D3D11CreateDeviceAndSwapChain(nullptr, D3D_DRIVER_TYPE_WARP, nullptr, 0, levels, 2, D3D11_SDK_VERSION, &sd, &g_swap, &g_dev, &fl, &g_ctx);
    if (r != S_OK) return false;
    createRenderTarget();
    return true;
}
static void cleanupDevice() {
    cleanupRenderTarget();
    if (g_swap) { g_swap->Release(); g_swap = nullptr; }
    if (g_ctx) { g_ctx->Release(); g_ctx = nullptr; }
    if (g_dev) { g_dev->Release(); g_dev = nullptr; }
}

static HWND g_hwnd = nullptr;
static std::string toUtf8(const std::wstring& w) {
    const int n = WideCharToMultiByte(CP_UTF8, 0, w.c_str(), -1, nullptr, 0, nullptr, nullptr);
    std::string s((size_t)std::max(0, n - 1), '\0');
    WideCharToMultiByte(CP_UTF8, 0, w.c_str(), -1, s.data(), n, nullptr, nullptr);
    return s;
}
static std::wstring toWide(const std::string& s) {
    const int n = MultiByteToWideChar(CP_UTF8, 0, s.c_str(), -1, nullptr, 0);
    std::wstring w((size_t)std::max(0, n - 1), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, s.c_str(), -1, w.data(), n);
    return w;
}
// the file dialogs the modules ask for (sw::gFileDialog, sw::gOpenFolder)
static const wchar_t* fileFilter(int kind) {
    switch (kind) {
    case sw::FileIq: return L"IQ-Aufnahmen (WAV, SigMF, cu8, cs8, cs16, cf32)\0*.wav;*.sigmf-meta;*.sigmf-data;*.cu8;*.cs8;*.ci8;*.cs16;*.ci16;*.cu16;*.cf32;*.fc32;*.cfile;*.raw;*.bin;*.iq\0"
                         L"Audiodateien (WAV, FLAC, MP3)\0*.wav;*.flac;*.mp3\0Alle Dateien\0*.*\0";
    case sw::FileCsv: return L"CSV-Tabelle\0*.csv\0Alle Dateien\0*.*\0";
    case sw::FileAny: return L"Alle Dateien\0*.*\0";
    default: return L"Audiodateien (WAV, FLAC, MP3)\0*.wav;*.flac;*.mp3\0Alle Dateien\0*.*\0";
    }
}
static std::string openFileDialog(const char* title, int kind) {
    wchar_t file[4096] = L"";
    const std::wstring t = toWide(title);
    OPENFILENAMEW o{};
    o.lStructSize = sizeof o; o.hwndOwner = g_hwnd; o.lpstrFile = file; o.nMaxFile = 4096; o.lpstrTitle = t.c_str();
    o.lpstrFilter = fileFilter(kind);
    o.Flags = OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR;
    return GetOpenFileNameW(&o) ? toUtf8(file) : std::string();
}
static std::string saveFileDialog(const char* title, const char* defaultName, int kind) {
    wchar_t file[4096] = L"";
    const std::wstring d = toWide(defaultName ? defaultName : "");
    wcsncpy_s(file, d.c_str(), _TRUNCATE);
    const std::wstring t = toWide(title);
    OPENFILENAMEW o{};
    o.lStructSize = sizeof o; o.hwndOwner = g_hwnd; o.lpstrFile = file; o.nMaxFile = 4096; o.lpstrTitle = t.c_str();
    o.lpstrFilter = fileFilter(kind);
    o.Flags = OFN_OVERWRITEPROMPT | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR;
    return GetSaveFileNameW(&o) ? toUtf8(file) : std::string();
}
static void openFolder(const std::string& folder) {
    CreateDirectoryW(toWide(folder).c_str(), nullptr);
    ShellExecuteW(nullptr, L"open", toWide(folder).c_str(), nullptr, nullptr, SW_SHOWNORMAL);
}

// the station alarm and others: a sound and the task bar button flashing until the window comes to the front
static void notify(const std::string&, const std::string&) {
    MessageBeep(MB_ICONASTERISK);
    if (GetForegroundWindow() != g_hwnd) { FLASHWINFO f{sizeof f, g_hwnd, FLASHW_ALL | FLASHW_TIMERNOFG, 0, 0}; FlashWindowEx(&f); }
}

extern IMGUI_IMPL_API LRESULT ImGui_ImplWin32_WndProcHandler(HWND hWnd, UINT msg, WPARAM wParam, LPARAM lParam);

static LRESULT WINAPI wndProc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    if (ImGui_ImplWin32_WndProcHandler(hwnd, msg, wp, lp)) return true;
    switch (msg) {
    case WM_SIZE:
        if (wp == SIZE_MINIMIZED) return 0;
        g_resizeW = (UINT)LOWORD(lp); g_resizeH = (UINT)HIWORD(lp);
        if (wp != SIZE_MAXIMIZED) { RECT rc; GetWindowRect(hwnd, &rc); g_winW = rc.right - rc.left; g_winH = rc.bottom - rc.top; }
        return 0;
    case WM_GETMINMAXINFO: {
        auto* mm = reinterpret_cast<MINMAXINFO*>(lp);
        mm->ptMinTrackSize.x = 960; mm->ptMinTrackSize.y = 620;
        return 0;
    }
    case WM_SYSCOMMAND:
        if ((wp & 0xfff0) == SC_KEYMENU) return 0;
        break;
    case WM_DESTROY:
        PostQuitMessage(0);
        return 0;
    }
    return DefWindowProcW(hwnd, msg, wp, lp);
}

int WINAPI WinMain(HINSTANCE inst, HINSTANCE, LPSTR, int) {
    ImGui_ImplWin32_EnableDpiAwareness();
    const float dpi = ImGui_ImplWin32_GetDpiScaleForMonitor(MonitorFromPoint(POINT{0, 0}, MONITOR_DEFAULTTOPRIMARY));

    sw::AppSettings settings;
    if (!sw::loadAppSettings(settings)) { settings.winW = (int)(settings.winW * dpi); settings.winH = (int)(settings.winH * dpi); }

    WNDCLASSEXW wc = {sizeof(wc), CS_CLASSDC, wndProc, 0L, 0L, inst, LoadIconW(inst, L"IDI_APP"), LoadCursorW(nullptr, (LPCWSTR)IDC_ARROW), nullptr, nullptr, L"SignalwerkWindow", nullptr};
    RegisterClassExW(&wc);
    g_winW = settings.winW; g_winH = settings.winH;
    HWND hwnd = CreateWindowW(wc.lpszClassName, L"Signalwerk", WS_OVERLAPPEDWINDOW, CW_USEDEFAULT, CW_USEDEFAULT, g_winW, g_winH, nullptr, nullptr, inst, nullptr);
    g_hwnd = hwnd;
    sw::gFileDialog = openFileDialog;
    sw::gSaveDialog = saveFileDialog;
    sw::gOpenFolder = openFolder;
    sw::gNotify = notify;
    const BOOL dark = TRUE;
    DwmSetWindowAttribute(hwnd, 20 /* DWMWA_USE_IMMERSIVE_DARK_MODE */, &dark, sizeof dark);
    if (!createDevice(hwnd)) {
        cleanupDevice(); UnregisterClassW(wc.lpszClassName, wc.hInstance);
        MessageBoxW(nullptr, L"Direct3D 11 konnte nicht gestartet werden.", L"Signalwerk", MB_ICONERROR);
        return 1;
    }
    ShowWindow(hwnd, SW_SHOWDEFAULT);
    UpdateWindow(hwnd);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;   // Signalwerk keeps its own settings files
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    sw::setupUi(dpi);
    ImGui_ImplWin32_Init(hwnd);
    ImGui_ImplDX11_Init(g_dev, g_ctx);

    sw::Rack rack;
    sw::RackUi ui(rack, settings);
    if (settings.autoStart) ui.startRack();

    const float clear[4] = {15 / 255.f, 17 / 255.f, 21 / 255.f, 1.f};
    bool done = false;
    while (!done) {
        MSG msg;
        while (PeekMessage(&msg, nullptr, 0U, 0U, PM_REMOVE)) {
            TranslateMessage(&msg);
            DispatchMessage(&msg);
            if (msg.message == WM_QUIT) done = true;
        }
        if (done) break;
        if (g_occluded && g_swap->Present(0, DXGI_PRESENT_TEST) == DXGI_STATUS_OCCLUDED) { Sleep(15); continue; }
        g_occluded = false;
        if (g_resizeW != 0 && g_resizeH != 0) {
            cleanupRenderTarget();
            g_swap->ResizeBuffers(0, g_resizeW, g_resizeH, DXGI_FORMAT_UNKNOWN, 0);
            g_resizeW = g_resizeH = 0;
            createRenderTarget();
        }
        ImGui_ImplDX11_NewFrame();
        ImGui_ImplWin32_NewFrame();
        ImGui::NewFrame();
        ui.draw();
        ImGui::Render();
        g_ctx->OMSetRenderTargets(1, &g_rtv, nullptr);
        g_ctx->ClearRenderTargetView(g_rtv, clear);
        ImGui_ImplDX11_RenderDrawData(ImGui::GetDrawData());
        const HRESULT hr = g_swap->Present(1, 0);
        g_occluded = hr == DXGI_STATUS_OCCLUDED;

        ui.autosave(ImGui::GetTime());   // the working chain is saved a few seconds after a change
    }
    rack.stop();
    settings.winW = g_winW; settings.winH = g_winH;
    ui.saveOnExit();

    ImGui_ImplDX11_Shutdown();
    ImGui_ImplWin32_Shutdown();
    sw::map::shutdown();   // the tile downloader
    sw::rigctl::stop();
    ImGui::DestroyContext();
    cleanupDevice();
    DestroyWindow(hwnd);
    UnregisterClassW(wc.lpszClassName, wc.hInstance);
    return 0;
}
