# MafiaDEWheel — Steering Wheel, Force Feedback & Manual Transmission for Mafia: Definitive Edition

<img src="docs/social-preview.png" alt="MafiaDEWheel — steering wheel support, physics-based force feedback and a realistic manual transmission for Mafia: Definitive Edition" width="100%">
A native C++ mod (x64 ASI plugin) that adds full steering wheel support to **Mafia: Definitive Edition**: DirectInput wheels, pedals and H-shifters, physics-based force feedback, 1:1 steering, and a realistic manual transmission with a progressive clutch — built for the game's 1930s cars, with no modern driving assists.

> **Status: v0.9.0 (beta).** The mod is fully playable and in daily use by the author. It is not 1.0 yet: the driving behaviour of some cars is still being refined, car by car.

## Features

- **Universal DirectInput support** — wheel, pedals and shifter as separate devices, 900°+ rotation, per-device GUID configuration.
- **Physics-based force feedback** — self-aligning torque computed from per-wheel load and suspension compression read from the game's own Havok vehicle physics, plus surface, collision and damper components. Not canned effects.
- **1:1 steering** — the game's steering assist and auto-countersteer are disabled; what your wheel does is what the front wheels do.
- **Realistic manual transmission** — H-pattern and sequential shifting with a simulated clutch:
  - progressive bite point, not an on/off switch;
  - the engine **stalls** if you let the revs drop;
  - sloppy shifts **grind** and can miss the gear;
  - strong cars can pull away on idle revs alone, weak ones can't;
  - engine lugging and bucking are transmitted through the wheel.
- **Arcade auto-brake removed** — the game normally holds the car braked when stopped. That behaviour was located and disabled by reverse engineering, so the car now rolls on hills like a real 1930s car.
- **Per-vehicle physics profiles** — mass, engine, gearing, steering, springs and brakes tuned per model.
- **Native integration** — settings live in the game's own options menu (patched in), plus a lightweight overlay.
- **Period-correct by design** — no ABS, no traction control, no launch control. None of that existed on these cars.

## Requirements

- Mafia: Definitive Edition (PC).
- An ASI loader (e.g. Ultimate ASI Loader) installed in the game folder.

## Installation

1. Download `MafiaDEWheel_v0.9.0.zip` from the [latest release](../../releases).
2. Extract `MafiaDEWheel.asi` and `MafiaDEWheel.ini` into the game's `scripts` folder:
   `...\Steam\steamapps\common\Mafia Definitive Edition\scripts\`
3. Launch the game. On first run, open the options menu to calibrate your wheel, pedals and shifter — the mod writes your device GUIDs into the `.ini`.

To uninstall, delete the two files.

## Configuration

Everything is in `MafiaDEWheel.ini`: FFB gains (master, self-aligning, damper, surface, collision), wheel rotation, clutch and H-shifter toggles, and per-vehicle profiles.

## Building from source

- Visual Studio 2022 (MSVC, C++20, x64), then run `build.bat`, or use CMake (`CMakeLists.txt`).
- Output: `build\MafiaDEWheel.asi`.

## Project layout

- `src/input/` — DirectInput layer and FFB output (constant force, damper, spring).
- `src/sim/` — transmission, clutch and force-feedback simulation.
- `src/game/` — bridge into the game's vehicle structures (Havok): telemetry, steering, per-car data.
- `src/ui/` — native options-menu patching and the DX11/ImGui overlay.
- `src/config/` — INI configuration and per-vehicle profiles.

## References & credits

- Force-feedback and vehicle-behaviour models were informed by studying **BeamNG.drive**'s readable Lua/JBeam implementation (steering lock, two-stage braking, FFB LUT shaping, clutch torque) and re-implemented from scratch in C++ for this game. No BeamNG code or assets are included.
- [Dear ImGui](https://github.com/ocornut/imgui) (MIT) and [MinHook](https://github.com/TsudaKageyu/minhook) (BSD) are vendored under `third_party/` and remain under their own licenses.

## Disclaimer

Unofficial fan mod. Not affiliated with 2K Games or Hangar 13. Use at your own risk.

## License

MIT — see `LICENSE`. Third-party components keep their own licenses.
