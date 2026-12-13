@echo off
setlocal
set "MSVC=C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Tools\MSVC\14.44.35207"
set "SDK_INC=C:\Program Files (x86)\Windows Kits\10\Include\10.0.26100.0"
set "SDK_LIB=C:\Program Files (x86)\Windows Kits\10\Lib\10.0.26100.0"
set "SDK_BIN=C:\Program Files (x86)\Windows Kits\10\bin\10.0.26100.0\x64"

set "PATH=%MSVC%\bin\Hostx64\x64;%SDK_BIN%;%PATH%"
set "INCLUDE=%MSVC%\include;%SDK_INC%\ucrt;%SDK_INC%\um;%SDK_INC%\shared;%SDK_INC%\winrt"
set "LIB=%MSVC%\lib\x64;%SDK_LIB%\ucrt\x64;%SDK_LIB%\um\x64"

if not exist "%~dp0build" mkdir "%~dp0build"
if not exist "%~dp0build\obj" mkdir "%~dp0build\obj"

cl /nologo /std:c++20 /EHsc /W4 /utf-8 /O2 /LD ^
  /I"%~dp0src" ^
  /I"%~dp0third_party\minhook\include" ^
  /I"%~dp0third_party\imgui" ^
  "%~dp0src\main.cpp" ^
  "%~dp0src\config\Config.cpp" ^
  "%~dp0src\core\Logger.cpp" ^
  "%~dp0src\game\CarSteerProbe.cpp" ^
  "%~dp0src\game\HavokVehicleBridge.cpp" ^
  "%~dp0src\game\RttiScanner.cpp" ^
  "%~dp0src\game\VehicleScanner.cpp" ^
  "%~dp0src\input\DirectInputWheel.cpp" ^
  "%~dp0src\ui\Dx11Overlay.cpp" ^
  "%~dp0src\ui\MenuOptionsAbcPatcher.cpp" ^
  "%~dp0src\ui\NativeOptionsMenu.cpp" ^
  "%~dp0third_party\minhook\src\buffer.c" ^
  "%~dp0third_party\minhook\src\hook.c" ^
  "%~dp0third_party\minhook\src\trampoline.c" ^
  "%~dp0third_party\minhook\src\hde\hde32.c" ^
  "%~dp0third_party\minhook\src\hde\hde64.c" ^
  "%~dp0third_party\imgui\imgui.cpp" ^
  "%~dp0third_party\imgui\imgui_draw.cpp" ^
  "%~dp0third_party\imgui\imgui_tables.cpp" ^
  "%~dp0third_party\imgui\imgui_widgets.cpp" ^
  "%~dp0third_party\imgui\imgui_impl_win32.cpp" ^
  "%~dp0third_party\imgui\imgui_impl_dx11.cpp" ^
  /Fo"%~dp0build\obj\\" ^
  /Fe"%~dp0build\MafiaDEWheel.asi" ^
  /link /MANIFEST:NO d3d11.lib dxgi.lib dinput8.lib dxguid.lib user32.lib winmm.lib

if errorlevel 1 exit /b %errorlevel%

set "GAME_SCRIPTS=C:\Program Files (x86)\Steam\steamapps\common\Mafia Definitive Edition\scripts"
if exist "%GAME_SCRIPTS%" (
  copy /Y "%~dp0build\MafiaDEWheel.asi" "%GAME_SCRIPTS%\MafiaDEWheel.asi" >nul
  copy /Y "%~dp0config\MafiaDEWheel.ini" "%GAME_SCRIPTS%\MafiaDEWheel.ini" >nul
  echo Deployed to "%GAME_SCRIPTS%"
)
