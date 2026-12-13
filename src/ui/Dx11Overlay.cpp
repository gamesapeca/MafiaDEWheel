#include "Dx11Overlay.hpp"
#include "config/Config.hpp"
#include "core/Logger.hpp"
#include "game/CarSteerProbe.hpp"
#include "game/HavokVehicleBridge.hpp"
#include "game/VehicleScanner.hpp"
#include "input/DirectInputWheel.hpp"

#include <d3d11.h>
#include <dxgi.h>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <imgui.h>
#include <imgui_impl_dx11.h>
#include <imgui_impl_win32.h>
#include <MinHook.h>

extern IMGUI_IMPL_API LRESULT ImGui_ImplWin32_WndProcHandler(HWND hWnd, UINT msg, WPARAM wParam, LPARAM lParam);

namespace MafiaWheel::UI {

namespace {

using PresentFn = HRESULT(STDMETHODCALLTYPE*)(IDXGISwapChain*, UINT, UINT);
using ResizeBuffersFn = HRESULT(STDMETHODCALLTYPE*)(IDXGISwapChain*, UINT, UINT, UINT, DXGI_FORMAT, UINT);

PresentFn g_origPresent = nullptr;
ResizeBuffersFn g_origResizeBuffers = nullptr;
void* g_presentTarget = nullptr;
void* g_resizeTarget = nullptr;

ID3D11Device* g_device = nullptr;
ID3D11DeviceContext* g_context = nullptr;
ID3D11RenderTargetView* g_rtv = nullptr;
HWND g_hwnd = nullptr;
WNDPROC g_origWndProc = nullptr;

bool g_imguiReady = false;
std::atomic<bool> g_open{false};
int g_selectedCurveAxis = 0;
ULONGLONG g_savedFeedbackUntil = 0;

void ReleaseRenderTarget() {
    if (g_rtv) {
        g_rtv->Release();
        g_rtv = nullptr;
    }
}

void CreateRenderTarget(IDXGISwapChain* swapChain) {
    ID3D11Texture2D* backBuffer = nullptr;
    if (SUCCEEDED(swapChain->GetBuffer(0, IID_PPV_ARGS(&backBuffer))) && backBuffer) {
        g_device->CreateRenderTargetView(backBuffer, nullptr, &g_rtv);
        backBuffer->Release();
    }
}

LRESULT CALLBACK HookedWndProc(HWND hWnd, UINT msg, WPARAM wParam, LPARAM lParam) {
    if (msg == WM_KEYDOWN && (wParam == VK_INSERT || wParam == VK_F9)) {
        const bool next = !g_open.load(std::memory_order_relaxed);
        g_open.store(next, std::memory_order_relaxed);
        return 0;
    }

    if (g_open.load(std::memory_order_relaxed) && g_imguiReady) {
        if (ImGui_ImplWin32_WndProcHandler(hWnd, msg, wParam, lParam)) {
            return 1;
        }
        const ImGuiIO& io = ImGui::GetIO();
        if (io.WantCaptureMouse && (msg >= WM_MOUSEFIRST && msg <= WM_MOUSELAST)) {
            return 1;
        }
        if (io.WantCaptureKeyboard && (msg >= WM_KEYFIRST && msg <= WM_KEYLAST)) {
            return 1;
        }
    }

    return CallWindowProcW(g_origWndProc, hWnd, msg, wParam, lParam);
}

void DrawDevicesTab() {
    auto& wheel = Input::DirectInputWheel::Instance();
    auto& cfg = Config::ConfigManager::Get();
    const auto devices = wheel.GetDevicesSnapshot();
    const auto state = wheel.GetLastStateSnapshot();

    if (ImGui::Button("Atualizar Dispositivos USB")) {
        wheel.RefreshDevices();
    }
    ImGui::SameLine();
    if (ImGui::Button("Salvar Config (.ini)")) {
        if (Config::ConfigManager::Save()) {
            g_savedFeedbackUntil = GetTickCount64() + 2500;
        }
    }
    ImGui::SameLine();
    if (ImGui::Button("Recarregar (.ini)")) {
        Config::ConfigManager::Load();
    }
    if (GetTickCount64() < g_savedFeedbackUntil) {
        ImGui::SameLine();
        ImGui::TextColored(ImVec4(0.4f, 0.95f, 0.4f, 1.0f), "Salvo!");
    }

    ImGui::Separator();
    ImGui::Text("Dispositivos DirectInput detectados (%zu):", devices.size());
    for (const auto& d : devices) {
        const bool isFfbTarget = (cfg.ffbDeviceGuid == d.guidStr);
        ImGui::BulletText("%s %s%s",
                          d.name.c_str(),
                          d.hasFfb ? "[FFB]" : (d.isGamepad ? "[Gamepad/Ignorado]" : "[USB]"),
                          isFfbTarget ? " (ATIVO)" : "");
        if (d.hasFfb && !isFfbTarget) {
            ImGui::SameLine();
            std::string btnLabel = "Usar FFB##" + d.guidStr;
            if (ImGui::SmallButton(btnLabel.c_str())) {
                wheel.SetFfbDevice(d.guidStr, g_hwnd);
            }
        }
    }

    ImGui::Separator();
    ImGui::SliderFloat("Rotacao do Volante (graus)", &cfg.wheelRotationDegrees, 180.0f, 1080.0f, "%.0f graus");
    ImGui::Checkbox("Direcao Direta 1:1 (Sem Assistencia de Velocidade)", &cfg.overrideAutoCountersteer);

    // Live axis bars
    const float steerDeg = state.steering * (cfg.wheelRotationDegrees * 0.5f);
    ImGui::Text("Volante: %+.1f graus (%.2f)", steerDeg, state.steering);
    ImGui::ProgressBar((state.steering + 1.0f) * 0.5f, ImVec2(-1.0f, 14.0f));
    ImGui::ProgressBar(state.throttle, ImVec2(170.0f, 14.0f), "Acelerador");
    ImGui::SameLine();
    ImGui::ProgressBar(state.brake, ImVec2(170.0f, 14.0f), "Freio");
    ImGui::SameLine();
    ImGui::ProgressBar(state.clutch, ImVec2(170.0f, 14.0f), "Embreagem");

    ImGui::Separator();
    Config::AxisRole capAxis{};
    const bool capturingAxis = wheel.IsCapturingAxis(&capAxis);
    if (capturingAxis) {
        ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "Mexa o eixo desejado para: %s ...", Config::ModConfig::AxisRoleLabelPtBr(capAxis));
        ImGui::SameLine();
        if (ImGui::SmallButton("Cancelar")) wheel.CancelCapture();
    }

    for (int i = 0; i < static_cast<int>(Config::AxisRole::Count); ++i) {
        const auto role = static_cast<Config::AxisRole>(i);
        auto& b = cfg.axes[static_cast<size_t>(i)];
        ImGui::PushID(i);
        if (ImGui::Button("Mapear")) {
            wheel.BeginAxisCapture(role);
        }
        ImGui::SameLine();
        ImGui::Checkbox("Inv", &b.invert);
        ImGui::SameLine();
        ImGui::Text("%-18s -> Eixo %d", Config::ModConfig::AxisRoleLabelPtBr(role), b.axisIndex);
        ImGui::SameLine();
        if (ImGui::SmallButton("Curva")) {
            g_selectedCurveAxis = i;
        }
        ImGui::PopID();
    }

    // Selected axis curve editor + live plot
    auto& sel = cfg.axes[static_cast<size_t>(g_selectedCurveAxis)];
    ImGui::Separator();
    ImGui::Text("Curva de Resposta: %s", Config::ModConfig::AxisRoleLabelPtBr(static_cast<Config::AxisRole>(g_selectedCurveAxis)));
    ImGui::SliderFloat("Zona Morta Interna", &sel.insideDeadzone, 0.0f, 0.40f, "%.2f");
    ImGui::SliderFloat("Zona Morta Externa", &sel.outsideDeadzone, 0.0f, 0.40f, "%.2f");
    ImGui::SliderFloat("Linearidade (Gamma)", &sel.linearity, 0.25f, 3.0f, "%.2f");

    float curveSamples[64]{};
    Config::AxisBinding preview = sel;
    preview.invert = false;
    preview.rawMin = 0;
    preview.rawMax = 65535;
    for (int s = 0; s < 64; ++s) {
        const int raw = static_cast<int>((static_cast<float>(s) / 63.0f) * 65535.0f);
        curveSamples[s] = Input::DirectInputWheel::EvaluateAxisCurve(raw, preview, g_selectedCurveAxis == 0);
    }
    ImGui::PlotLines("Curva", curveSamples, 64, 0, nullptr, g_selectedCurveAxis == 0 ? -1.0f : 0.0f, 1.0f, ImVec2(-1.0f, 70.0f));
}

void DrawShifterTab() {
    auto& wheel = Input::DirectInputWheel::Instance();
    auto& cfg = Config::ConfigManager::Get();
    const auto state = wheel.GetLastStateSnapshot();

    Config::ButtonRole capBtn{};
    if (wheel.IsCapturingButton(&capBtn)) {
        ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "Pressione/engate: %s ...", Config::ModConfig::ButtonRoleLabelPtBr(capBtn));
        ImGui::SameLine();
        if (ImGui::SmallButton("Cancelar##btn")) wheel.CancelCapture();
    }

    const auto car = Game::CarSteerProbe::GetSnapshot();
    const std::string simGearStr = (car.simGear == -1) ? "R" : ((car.simGear == 0) ? "N" : std::to_string(car.simGear));
    const std::string hGearStr = (state.hShifterGear == -1) ? "R" : ((state.hShifterGear == 0) ? "N" : std::to_string(state.hShifterGear));
    const char* engStatus = !car.simIgnitionOn
        ? "DESLIGADO (Ignicao)"
        : (car.simStalled ? (car.simCranking ? "PARTIDA..." : "AFOGADO (Ignicao, Embr+Acel, N+Acel ou Tranco)") : "LIGADO");
    const float rpmDisplay = car.simEngineAv * 9.5493f;
    ImGui::Text("Marcha H: %s | Sim: %s (Max %d) | Embr: %.0f%% | Tq: %+.0f Nm",
                hGearStr.c_str(),
                car.manualActive ? simGearStr.c_str() : "Auto",
                car.motorMaxGears,
                car.simClutchRatio * 100.0f,
                car.simClutchTorqueNm);
    ImGui::Text("RPM Sim: %.0f | Motor: %s | Hooks Motor: %s",
                car.manualActive ? rpmDisplay : (car.engineRpmNorm * car.motorMaxAv * 9.5493f),
                car.manualActive ? engStatus : (car.engineOn ? "LIGADO" : "DESLIGADO"),
                car.motorHooksReady ? "OK" : "PARCIAL");
    if (car.simGrinding) {
        ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.2f, 1.0f), "ARRANHANDO MARCHA! Pise na embreagem ou iguale o RPM.");
    }
    {
        const auto devs = wheel.GetDevicesSnapshot();
        std::string activeBtns;
        for (const auto& d : devs) {
            if (d.isGamepad) continue;
            for (int b = 0; b < 128; ++b) {
                if (d.buttons[static_cast<size_t>(b)]) {
                    if (!activeBtns.empty()) activeBtns += ", ";
                    activeBtns += std::to_string(b);
                }
            }
        }
        ImGui::TextDisabled("Botoes ativos no volante/cambio agora: %s", activeBtns.empty() ? "Nenhum" : activeBtns.c_str());
    }
    ImGui::Separator();

    auto formatBtn = [](int idx) -> const char* {
        switch (idx) {
            case -1:  return "Nao mapeado";
            case 128: return "Seta Cima";
            case 129: return "Seta Direita";
            case 130: return "Seta Baixo";
            case 131: return "Seta Esquerda";
            default:  return nullptr;
        }
    };

    auto drawBtnRow = [&](Config::ButtonRole role) {
        const int i = static_cast<int>(role);
        const auto& b = cfg.buttons[static_cast<size_t>(i)];
        ImGui::PushID(1000 + i);
        if (ImGui::Button("Mapear")) {
            wheel.BeginButtonCapture(role);
        }
        ImGui::SameLine();
        const char* special = formatBtn(b.buttonIndex);
        if (special) {
            ImGui::Text("%-18s -> %s", Config::ModConfig::ButtonRoleLabelPtBr(role), special);
        } else {
            ImGui::Text("%-18s -> Botao %d", Config::ModConfig::ButtonRoleLabelPtBr(role), b.buttonIndex);
        }
        ImGui::PopID();
    };

    if (ImGui::BeginTable("ShifterAndButtonsTable", 2, ImGuiTableFlags_SizingStretchSame)) {
        ImGui::TableNextColumn();
        ImGui::TextColored(ImVec4(0.95f, 0.80f, 0.35f, 1.0f), "Cambio H");
        drawBtnRow(Config::ButtonRole::GearR);
        drawBtnRow(Config::ButtonRole::Gear1);
        drawBtnRow(Config::ButtonRole::Gear2);
        drawBtnRow(Config::ButtonRole::Gear3);
        drawBtnRow(Config::ButtonRole::Gear4);
        drawBtnRow(Config::ButtonRole::Gear5);
        drawBtnRow(Config::ButtonRole::Gear6);

        ImGui::TableNextColumn();
        ImGui::TextColored(ImVec4(0.95f, 0.80f, 0.35f, 1.0f), "Botoes do Volante");
        drawBtnRow(Config::ButtonRole::Ignition);
        drawBtnRow(Config::ButtonRole::HandbrakeButton);
        drawBtnRow(Config::ButtonRole::ShiftUp);
        drawBtnRow(Config::ButtonRole::ShiftDown);
        drawBtnRow(Config::ButtonRole::SpeedLimiter);
        drawBtnRow(Config::ButtonRole::CameraToggle);
        drawBtnRow(Config::ButtonRole::LookLeft);
        drawBtnRow(Config::ButtonRole::LookRight);
        drawBtnRow(Config::ButtonRole::LookBack);
        ImGui::EndTable();
    }
}

void DrawFfbTab() {
    auto& wheel = Input::DirectInputWheel::Instance();
    auto& cfg = Config::ConfigManager::Get();
    const auto ffb = wheel.GetLastFfbSnapshot();

    ImGui::Checkbox("Ativar Force Feedback", &cfg.ffbEnabled);
    ImGui::SameLine();
    ImGui::Checkbox("Inverter Force Feedback", &cfg.invertFfb);
    ImGui::SliderFloat("Forca Geral (Master)", &cfg.masterGain, 0.0f, 2.0f, "%.2f");
    ImGui::SliderFloat("Trilha Mecanica (Caster)", &cfg.mechanicalGain, 0.0f, 2.0f, "%.2f");
    ImGui::SliderFloat("Trilha Pneumatica (Grip)", &cfg.pneumaticGain, 0.0f, 2.0f, "%.2f");
    ImGui::SliderFloat("Sensibilidade a Carga", &cfg.loadSensitivity, 0.0f, 2.0f, "%.2f");
    ImGui::SliderFloat("Amortecedor (Damper)", &cfg.damperGain, 0.0f, 1.5f, "%.2f");
    ImGui::SliderFloat("Textura do Terreno", &cfg.surfaceGain, 0.0f, 1.5f, "%.2f");
    ImGui::SliderFloat("Impactos / Colisoes", &cfg.collisionGain, 0.0f, 1.5f, "%.2f");

    static bool showAdvancedFfb = false;
    if (ImGui::Button(showAdvancedFfb ? "Ocultar Configuracoes Avancadas ▲" : "Configuracoes Avancadas (Fisica por Carro) ▼")) {
        showAdvancedFfb = !showAdvancedFfb;
    }
    if (showAdvancedFfb) {
        ImGui::Indent(12.0f);
        ImGui::Checkbox("Usar Perfil de Fisica por Veiculo (51 carros)", &cfg.useVehiclePhysicsProfile);
        ImGui::SliderFloat("Forca Minima (Resposta Centro)", &cfg.minForce, 0.00f, 0.25f, "%.3f");
        ImGui::SliderFloat("Suavizacao FFB (Smoothing)", &cfg.ffbSmoothing, 20.0f, 450.0f, "%.0f");
        ImGui::SliderFloat("Forca G Lateral (G-Force)", &cfg.gforceCoef, 0.00f, 1.00f, "%.2f");
        ImGui::SliderFloat("Batente Suave (Softlock)", &cfg.softlockGain, 0.00f, 1.00f, "%.2f");
        ImGui::SliderFloat("Escala de Massa / Peso Real", &cfg.massFfbScale, 0.50f, 2.00f, "%.2fx");
        ImGui::SliderFloat("Escala de Caster (Geometria)", &cfg.casterScale, 0.50f, 2.00f, "%.2fx");
        ImGui::SliderFloat("Escala de Rigidez do Pneu", &cfg.tyreStiffnessScale, 0.50f, 2.00f, "%.2fx");
        ImGui::SliderFloat("Escala de Suspensao / Bump Steer", &cfg.suspensionBumpScale, 0.00f, 2.50f, "%.2fx");
        ImGui::SliderFloat("Vibracao no Pico de Grip", &cfg.gripLimitVibGain, 0.00f, 2.50f, "%.2fx");
        ImGui::SliderFloat("Partida do Motor & Dano Direcao", &cfg.starterDamageGain, 0.00f, 2.50f, "%.2fx");
        ImGui::Separator();
        static const char* kLockTypes[] = { "0: Desativado", "1: 1:1 Literal", "2: Mais Rapido nas Pontas", "3: 1:1 Automatico" };
        ImGui::Combo("Casamento Angulo (lockType)", &cfg.steeringLockType, kLockTypes, 4);
        ImGui::Checkbox("Taxa USB Adaptativa", &cfg.adaptiveUsbRate);
        ImGui::SameLine();
        ImGui::Text("(%d Hz | %.2f ms)", wheel.GetAdaptiveFfbHz(), wheel.GetFfbSendMs());
        ImGui::Checkbox("Usar Curva LUT Externa (wheel.lut)", &cfg.useLutCurve);
        ImGui::SameLine();
        if (ImGui::SmallButton("Recarregar LUT")) {
            wheel.ReloadLut();
        }
        ImGui::SameLine();
        ImGui::Text(wheel.IsLutLoaded() ? "[Carregada]" : "[Nao encontrada]");
        ImGui::Checkbox("FFB 100% ConstantForce (Sem Damper Hardware)", &cfg.pureConstantForceFfb);
        ImGui::Checkbox("Auto Punta-Taco (Auto-Blip em Reducoes)", &cfg.autoHeelToe);
        ImGui::SliderFloat("Arrasto Solo Fofo (Terra/Lama)", &cfg.softGroundDragGain, 0.00f, 2.00f, "%.2fx");
        ImGui::Separator();
        ImGui::SliderFloat("Freio 2 Estagios (Ponto Divisao)", &cfg.brakeInputSplit, 0.30f, 1.00f, "%.2f");
        ImGui::SliderFloat("Freio 2 Estagios (Ganho Final)", &cfg.brakeSplitCoef, 0.70f, 2.00f, "%.2fx");
        ImGui::SliderFloat("Atraso Hidraulico Freio (ms)", &cfg.brakeDelayMs, 0.0f, 80.0f, "%.0f ms");
        ImGui::SliderFloat("Mapa Progressivo Acelerador", &cfg.throttleMapGain, 0.00f, 1.00f, "%.2f");
        if (ImGui::SmallButton("Restaurar Padroes Avancados")) {
            cfg.useVehiclePhysicsProfile = true;
            cfg.minForce = 0.045f;
            cfg.ffbSmoothing = 150.0f;
            cfg.gforceCoef = 0.15f;
            cfg.softlockGain = 0.75f;
            cfg.massFfbScale = 1.00f;
            cfg.casterScale = 1.00f;
            cfg.tyreStiffnessScale = 1.00f;
            cfg.suspensionBumpScale = 1.00f;
            cfg.gripLimitVibGain = 1.00f;
            cfg.starterDamageGain = 1.00f;
            cfg.steeringLockType = 2;
            cfg.adaptiveUsbRate = true;
            cfg.useLutCurve = false;
            cfg.pureConstantForceFfb = false;
            cfg.autoHeelToe = false;
            cfg.softGroundDragGain = 1.00f;
            cfg.brakeInputSplit = 1.00f;
            cfg.brakeSplitCoef = 1.00f;
            cfg.brakeDelayMs = 0.0f;
            cfg.throttleMapGain = 0.00f;
        }
        ImGui::Unindent(12.0f);
    }

    ImGui::Separator();
    ImGui::Text("Medidor de Saida FFB (Bruto: %+.2f | Comprimido: %+.2f)", ffb.rawPreClip, ffb.outputPostClip);
    ImGui::ProgressBar(std::abs(ffb.outputPostClip), ImVec2(-1.0f, 16.0f));

    if (ImGui::Button("Testar Esquerda (50%)")) wheel.SetManualTestForce(-0.50f, 0.1f, 350);
    ImGui::SameLine();
    if (ImGui::Button("Testar Direita (50%)")) wheel.SetManualTestForce(0.50f, 0.1f, 350);
    ImGui::SameLine();
    if (ImGui::Button("Testar Damper (80%)")) wheel.SetManualTestForce(0.0f, 0.8f, 800);
    ImGui::SameLine();
    if (ImGui::Button("Parar Teste")) wheel.SetManualTestForce(0.0f, 0.0f, 0);
}

void RenderDiagnosticsWindow() {
    ImGui::SetNextWindowSize(ImVec2(620.0f, 520.0f), ImGuiCond_FirstUseEver);
    bool open = g_open.load(std::memory_order_relaxed);
    if (!ImGui::Begin("Mafia: DE — Wheel & FFB", &open)) {
        ImGui::End();
        g_open.store(open, std::memory_order_relaxed);
        return;
    }
    g_open.store(open, std::memory_order_relaxed);

    if (ImGui::BeginTabBar("MainTabs")) {
        if (ImGui::BeginTabItem("Dispositivos & Eixos")) {
            DrawDevicesTab();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Cambio H & Botoes")) {
            DrawShifterTab();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Force Feedback")) {
            DrawFfbTab();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Diagnostico")) {
            ImGui::Text("FPS: %.1f", ImGui::GetIO().Framerate);
            ImGui::Text("Atalho: Insert ou F9 para abrir/fechar");
            ImGui::Checkbox("Gravar telemetria de FFB (CSV em %LOCALAPPDATA%\\MafiaDEWheel)", &Config::ConfigManager::Get().recordTelemetry);
            ImGui::Separator();

            const auto probe = Game::CarSteerProbe::GetSnapshot();
            ImGui::Text("Hooks -> Steer:%s | Throttle:%s | Brake:%s | Handbrake:%s | InputCtrl:%s | DirectSteer:%s | Vib:%s",
                        probe.steerHooked ? "OK" : "--",
                        probe.throttleHooked ? "OK" : "--",
                        probe.brakeHooked ? "OK" : "--",
                        probe.handbrakeHooked ? "OK" : "--",
                        probe.playerInputHooked ? "OK" : "--",
                        probe.directSteerHooked ? "OK" : "--",
                        probe.vibrationHooked ? "OK" : "--");
            if (probe.playerActive) {
                ImGui::TextColored(ImVec4(0.4f, 0.95f, 0.4f, 1.0f),
                                   "%s (%d rodas) (0x%llX) | %.1f km/h | RPM: %.0f%% | Marcha: %d | Motor: %s",
                                   probe.isMotorcycle ? "MOTO" : "CARRO",
                                   probe.wheelCount,
                                   static_cast<unsigned long long>(probe.playerVehicleSelf),
                                   probe.speedKmh, probe.engineRpmNorm * 100.0f, probe.currentGear,
                                   probe.engineOn ? "ON" : "OFF");
                ImGui::Text("Injetado -> Steer: %+.2f | Acel: %.2f | Freio: %.2f | Slip: %+.1f deg | vLat: %+.1f m/s",
                            probe.appliedSteer, probe.appliedThrottle, probe.appliedBrake,
                            probe.slipAngleRad * 57.29578f, probe.vLateral);
                const auto ffbDiag = Input::DirectInputWheel::Instance().GetLastFfbSnapshot();
                ImGui::Text("Rodas -> Carga FL/FR: %.0f / %.0f | Omega F/R: %.1f / %.1f | Rumble L/R: %.2f/%.2f | FFB: %+.2f",
                            probe.frontLeftLoad, probe.frontRightLoad,
                            probe.frontWheelOmega, probe.rearWheelOmega,
                            probe.gameRumbleLow, probe.gameRumbleHigh, ffbDiag.outputPostClip);
                if (probe.profile) {
                    ImGui::Text("Perfil -> %s | Massa: %.0f kg | Caster: %.1f deg | Mola: %.0f | EstercoMax: %.0f deg",
                                probe.profile->id, probe.profile->massKg, probe.profile->kpCaster,
                                probe.profile->frontSpringK, probe.profile->steerAngleMaxLo);
                }
            } else {
                ImGui::TextDisabled("Jogador: A pe / Menu (entre em um carro)");
            }
            for (size_t i = 0; i < probe.entryCount; ++i) {
                const auto& e = probe.entries[i];
                ImGui::BulletText("Carro[%zu] self=0x%llX rva=0x%llX | %.1f km/h | in=%+.2f | proc=%+.2f | calls=%u",
                                  i, static_cast<unsigned long long>(e.self), static_cast<unsigned long long>(e.callerRva),
                                  e.speedKmh, e.lastInput, e.processed, e.calls);
            }
            ImGui::Separator();
            ImGui::Text("Scanner RTTI Havok (Fase 3B):");
            const auto tables = Game::VehicleScanner::GetResolvedSnapshot();
            for (const auto& t : tables) {
                if (t.vtable) {
                    ImGui::TextColored(ImVec4(0.4f, 0.9f, 0.4f, 1.0f), "[OK] %-34s -> 0x%llX (%zu slots)",
                                       t.label.c_str(), static_cast<unsigned long long>(t.vtable), t.slots);
                } else {
                    ImGui::TextColored(ImVec4(0.95f, 0.35f, 0.35f, 1.0f), "[--] %-34s -> Nao encontrado", t.label.c_str());
                }
            }
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }

    ImGui::End();
}

HRESULT STDMETHODCALLTYPE HookedPresent(IDXGISwapChain* swapChain, UINT syncInterval, UINT flags) {
    if (!g_imguiReady) {
        if (SUCCEEDED(swapChain->GetDevice(IID_PPV_ARGS(&g_device))) && g_device) {
            g_device->GetImmediateContext(&g_context);
            DXGI_SWAP_CHAIN_DESC desc{};
            swapChain->GetDesc(&desc);
            g_hwnd = desc.OutputWindow;

            CreateRenderTarget(swapChain);
            g_origWndProc = reinterpret_cast<WNDPROC>(SetWindowLongPtrW(g_hwnd, GWLP_WNDPROC, reinterpret_cast<LONG_PTR>(HookedWndProc)));

            IMGUI_CHECKVERSION();
            ImGui::CreateContext();
            ImGuiIO& io = ImGui::GetIO();
            io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
            ImGui::StyleColorsDark();

            ImGui_ImplWin32_Init(g_hwnd);
            ImGui_ImplDX11_Init(g_device, g_context);
            g_imguiReady = true;
            Core::Logger::Info("DX11 ImGui overlay initialized (HWND=0x%p).", g_hwnd);

            Input::DirectInputWheel::Instance().Initialize(g_hwnd);
            Input::DirectInputWheel::Instance().RefreshDevices();
        }
    }

    if (g_imguiReady && g_open.load(std::memory_order_relaxed)) {
        if (!g_rtv) {
            CreateRenderTarget(swapChain);
        }

        ImGui::GetIO().MouseDrawCursor = true;
        ImGui_ImplDX11_NewFrame();
        ImGui_ImplWin32_NewFrame();
        ImGui::NewFrame();

        RenderDiagnosticsWindow();

        ImGui::Render();
        if (g_rtv) {
            g_context->OMSetRenderTargets(1, &g_rtv, nullptr);
            ImGui_ImplDX11_RenderDrawData(ImGui::GetDrawData());
        }
    } else if (g_imguiReady) {
        ImGui::GetIO().MouseDrawCursor = false;
    }

    return g_origPresent(swapChain, syncInterval, flags);
}

HRESULT STDMETHODCALLTYPE HookedResizeBuffers(IDXGISwapChain* swapChain, UINT bufferCount, UINT width, UINT height, DXGI_FORMAT format, UINT flags) {
    ReleaseRenderTarget();
    return g_origResizeBuffers(swapChain, bufferCount, width, height, format, flags);
}

bool GetSwapChainVTable(void** outVTable, size_t count) {
    WNDCLASSEXW wc{ sizeof(WNDCLASSEXW), CS_CLASSDC, DefWindowProcW, 0, 0, GetModuleHandleW(nullptr), nullptr, nullptr, nullptr, nullptr, L"MafiaWheelDummy", nullptr };
    RegisterClassExW(&wc);
    HWND dummyHwnd = CreateWindowExW(0, wc.lpszClassName, L"", WS_OVERLAPPEDWINDOW, 0, 0, 100, 100, nullptr, nullptr, wc.hInstance, nullptr);

    DXGI_SWAP_CHAIN_DESC sd{};
    sd.BufferCount = 1;
    sd.BufferDesc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    sd.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
    sd.OutputWindow = dummyHwnd;
    sd.SampleDesc.Count = 1;
    sd.Windowed = TRUE;
    sd.SwapEffect = DXGI_SWAP_EFFECT_DISCARD;

    IDXGISwapChain* swapChain = nullptr;
    ID3D11Device* device = nullptr;
    ID3D11DeviceContext* context = nullptr;
    D3D_FEATURE_LEVEL featureLevel{};

    const HRESULT hr = D3D11CreateDeviceAndSwapChain(
        nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, 0, nullptr, 0, D3D11_SDK_VERSION,
        &sd, &swapChain, &device, &featureLevel, &context);

    bool ok = false;
    if (SUCCEEDED(hr) && swapChain) {
        void** vtable = *reinterpret_cast<void***>(swapChain);
        for (size_t i = 0; i < count; ++i) {
            outVTable[i] = vtable[i];
        }
        ok = true;
    }

    if (swapChain) swapChain->Release();
    if (context) context->Release();
    if (device) device->Release();
    DestroyWindow(dummyHwnd);
    UnregisterClassW(wc.lpszClassName, wc.hInstance);
    return ok;
}

} // namespace

bool Dx11Overlay::Initialize() {
    void* vtable[18]{};
    if (!GetSwapChainVTable(vtable, 18)) {
        Core::Logger::Error("Failed to obtain DX11 SwapChain VTable.");
        return false;
    }

    g_presentTarget = vtable[8];
    g_resizeTarget = vtable[13];

    if (MH_CreateHook(g_presentTarget, reinterpret_cast<void*>(&HookedPresent), reinterpret_cast<void**>(&g_origPresent)) != MH_OK ||
        MH_EnableHook(g_presentTarget) != MH_OK) {
        Core::Logger::Error("Failed to hook IDXGISwapChain::Present.");
        return false;
    }

    if (MH_CreateHook(g_resizeTarget, reinterpret_cast<void*>(&HookedResizeBuffers), reinterpret_cast<void**>(&g_origResizeBuffers)) != MH_OK ||
        MH_EnableHook(g_resizeTarget) != MH_OK) {
        Core::Logger::Error("Failed to hook IDXGISwapChain::ResizeBuffers.");
        return false;
    }

    Core::Logger::Info("DX11 Present/ResizeBuffers hooks installed.");
    return true;
}

void Dx11Overlay::Shutdown() {
    g_open.store(false, std::memory_order_relaxed);

    if (g_presentTarget) {
        MH_DisableHook(g_presentTarget);
        MH_RemoveHook(g_presentTarget);
        g_presentTarget = nullptr;
    }
    if (g_resizeTarget) {
        MH_DisableHook(g_resizeTarget);
        MH_RemoveHook(g_resizeTarget);
        g_resizeTarget = nullptr;
    }

    if (g_hwnd && g_origWndProc) {
        SetWindowLongPtrW(g_hwnd, GWLP_WNDPROC, reinterpret_cast<LONG_PTR>(g_origWndProc));
        g_origWndProc = nullptr;
    }

    if (g_imguiReady) {
        ImGui_ImplDX11_Shutdown();
        ImGui_ImplWin32_Shutdown();
        ImGui::DestroyContext();
        g_imguiReady = false;
    }

    ReleaseRenderTarget();
    if (g_context) {
        g_context->Release();
        g_context = nullptr;
    }
    if (g_device) {
        g_device->Release();
        g_device = nullptr;
    }
}

bool Dx11Overlay::IsOpen() {
    return g_open.load(std::memory_order_relaxed);
}

void Dx11Overlay::SetOpen(bool open) {
    g_open.store(open, std::memory_order_relaxed);
}

} // namespace MafiaWheel::UI
