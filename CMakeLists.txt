cmake_minimum_required(VERSION 3.20)
project(MafiaDEWheel LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(MafiaDEWheel SHARED
    src/main.cpp
    src/config/Config.cpp
    src/core/Logger.cpp
    src/game/CarSteerProbe.cpp
    src/game/HavokVehicleBridge.cpp
    src/game/RttiScanner.cpp
    src/game/VehicleScanner.cpp
    src/input/DirectInputWheel.cpp
    src/ui/Dx11Overlay.cpp
    src/ui/MenuOptionsAbcPatcher.cpp
    src/ui/NativeOptionsMenu.cpp
    third_party/minhook/src/buffer.c
    third_party/minhook/src/hook.c
    third_party/minhook/src/trampoline.c
    third_party/minhook/src/hde/hde32.c
    third_party/minhook/src/hde/hde64.c
    third_party/imgui/imgui.cpp
    third_party/imgui/imgui_draw.cpp
    third_party/imgui/imgui_tables.cpp
    third_party/imgui/imgui_widgets.cpp
    third_party/imgui/imgui_impl_win32.cpp
    third_party/imgui/imgui_impl_dx11.cpp
)

set_target_properties(MafiaDEWheel PROPERTIES
    SUFFIX ".asi"
    PREFIX ""
)

target_include_directories(MafiaDEWheel PRIVATE
    src
    third_party/minhook/include
    third_party/imgui
)

if(MSVC)
    target_compile_options(MafiaDEWheel PRIVATE /W4 /utf-8)
endif()

target_link_libraries(MafiaDEWheel PRIVATE
    d3d11
    dxgi
    dinput8
    dxguid
    user32
)
