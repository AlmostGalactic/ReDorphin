cmake_minimum_required(VERSION 3.24)
project(ReDorphin VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>DLL")

option(REDORPHIN_BUILD_APP "Build the editor application" ON)

include(FetchContent)
set(FETCHCONTENT_QUIET OFF)

set(USE_STATIC_MSVC_RUNTIME_LIBRARY OFF CACHE BOOL "" FORCE)
set(CROSS_PLATFORM_DETERMINISTIC ON CACHE BOOL "" FORCE)
set(ENABLE_OBJECT_STREAM OFF CACHE BOOL "" FORCE)
set(DEBUG_RENDERER_IN_DEBUG_AND_RELEASE OFF CACHE BOOL "" FORCE)
set(PROFILER_IN_DEBUG_AND_RELEASE OFF CACHE BOOL "" FORCE)
set(INTERPROCEDURAL_OPTIMIZATION OFF CACHE BOOL "" FORCE)
FetchContent_Declare(JoltPhysics
    GIT_REPOSITORY https://github.com/jrouwe/JoltPhysics.git
    GIT_TAG v5.7.0
    GIT_SHALLOW TRUE
    SOURCE_SUBDIR Build)

FetchContent_Declare(json
    URL https://github.com/nlohmann/json/releases/download/v3.12.0/json.tar.xz)

FetchContent_MakeAvailable(JoltPhysics json)

add_library(redorphin_core STATIC
    src/core/MathUtil.cpp
    src/character/CharacterDef.cpp
    src/character/StandardCharacter.cpp
    src/character/Rig.cpp
    src/character/Pose.cpp
    src/sim/PhysicsWorld.cpp
    src/sim/SimCharacter.cpp
    src/sim/Scene.cpp
    src/sim/Simulator.cpp
    src/sim/Events.cpp
    src/behaviours/Behaviour.cpp
    src/behaviours/BehaviourLibrary.cpp
    src/behaviours/Motor.cpp
    src/behaviours/Reflexes.cpp
    src/behaviours/Stiffness.cpp
    src/behaviours/ArmPoses.cpp
    src/behaviours/Oscillators.cpp
    src/behaviours/Balance.cpp
    src/behaviours/Falling.cpp
    src/behaviours/Effects.cpp
    src/io/SceneIO.cpp
    src/anim/Clip.cpp
    src/io/BvhExport.cpp
)
target_include_directories(redorphin_core PUBLIC src)
target_link_libraries(redorphin_core PUBLIC Jolt nlohmann_json::nlohmann_json)
if(MSVC)
    target_compile_options(redorphin_core PRIVATE /W4 /permissive- /wd4100)
    add_compile_definitions(_CRT_SECURE_NO_WARNINGS)
else()
    target_compile_options(redorphin_core PRIVATE -Wall -Wextra -Wno-unused-parameter)
endif()

add_executable(redorphin-cli src/cli/main.cpp)
target_link_libraries(redorphin-cli PRIVATE redorphin_core)

# Double-click ReDorphin.exe in the checkout to update, build and open the editor.
add_executable(redorphin-launcher src/launcher/main.cpp)
target_compile_definitions(redorphin-launcher PRIVATE REDORPHIN_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
add_custom_command(TARGET redorphin-launcher POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_FILE:redorphin-launcher> ${CMAKE_CURRENT_SOURCE_DIR}/ReDorphin$<TARGET_FILE_SUFFIX:redorphin-launcher>)

if(REDORPHIN_BUILD_APP)
    set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(glfw
        GIT_REPOSITORY https://github.com/glfw/glfw.git
        GIT_TAG 3.4
        GIT_SHALLOW TRUE)
    FetchContent_Declare(imgui
        GIT_REPOSITORY https://github.com/ocornut/imgui.git
        GIT_TAG v1.92.9-docking
        GIT_SHALLOW TRUE)
    FetchContent_Declare(stb
        GIT_REPOSITORY https://github.com/nothings/stb.git
        GIT_TAG 21866938dc8288aec83f31bb02e655a0d3847cd7)
    FetchContent_Declare(cgltf
        GIT_REPOSITORY https://github.com/jkuhlmann/cgltf.git
        GIT_TAG v1.15
        GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(glfw imgui stb cgltf)

    add_library(imgui STATIC
        ${imgui_SOURCE_DIR}/imgui.cpp
        ${imgui_SOURCE_DIR}/imgui_draw.cpp
        ${imgui_SOURCE_DIR}/imgui_tables.cpp
        ${imgui_SOURCE_DIR}/imgui_widgets.cpp
        ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
        ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp)
    target_include_directories(imgui PUBLIC ${imgui_SOURCE_DIR} ${imgui_SOURCE_DIR}/backends)
    target_link_libraries(imgui PUBLIC glfw)

    add_executable(redorphin WIN32
        src/app/main.cpp
        src/app/App.cpp
        src/app/Camera.cpp
        src/app/Editor.cpp
        src/app/FileDialog.cpp
        src/app/RigSetup.cpp
        src/app/Theme.cpp
        src/app/render/CharacterMesh.cpp
        src/app/render/RigModel.cpp
        src/app/render/GL.cpp
        src/app/render/Meshes.cpp
        src/app/render/Renderer.cpp
        src/app/render/SceneDraw.cpp
        src/app/panels/Viewport.cpp
        src/app/panels/Timeline.cpp
        src/app/panels/Properties.cpp
        src/app/panels/Outliner.cpp
        src/app/panels/Library.cpp
    )
    target_include_directories(redorphin PRIVATE src/app ${stb_SOURCE_DIR} ${cgltf_SOURCE_DIR})
    target_compile_definitions(redorphin PRIVATE GLFW_INCLUDE_NONE
                                                 REDORPHIN_ASSET_DIR="${CMAKE_CURRENT_SOURCE_DIR}/assets")
    add_custom_command(TARGET redorphin POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_directory ${CMAKE_CURRENT_SOURCE_DIR}/assets $<TARGET_FILE_DIR:redorphin>/assets)
    if(NOT WIN32)
        set_target_properties(redorphin PROPERTIES WIN32_EXECUTABLE OFF)
    endif()
    target_link_libraries(redorphin PRIVATE redorphin_core imgui glfw)
    if(MSVC)
        target_link_options(redorphin PRIVATE /ENTRY:mainCRTStartup)
        target_compile_options(redorphin PRIVATE /W4 /permissive- /wd4100)
    endif()
    if(WIN32)
        target_link_libraries(redorphin PRIVATE opengl32)
    endif()
endif()
