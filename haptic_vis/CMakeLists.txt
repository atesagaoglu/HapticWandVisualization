cmake_minimum_required(VERSION 3.11)
project(haptic_vis)

set(CMAKE_CXX_STANDARD 17)

# Enable both Wayland and X11 support
set(USE_WAYLAND ON CACHE BOOL "Use Wayland" FORCE)
set(GLFW_BUILD_WAYLAND ON CACHE BOOL "Build GLFW with Wayland support" FORCE)
set(GLFW_BUILD_X11 ON CACHE BOOL "Build GLFW with X11 support" FORCE)

include(FetchContent)

FetchContent_Declare(
    raylib
    URL https://github.com/raysan5/raylib/archive/master.tar.gz
)

FetchContent_MakeAvailable(raylib)

# raygui is a header-only library, we can just download the header
file(DOWNLOAD https://raw.githubusercontent.com/raysan5/raygui/master/src/raygui.h ${CMAKE_BINARY_DIR}/raygui.h)
include_directories(${CMAKE_BINARY_DIR})

add_executable(haptic_vis main.cpp kinematics.cpp)
target_link_libraries(haptic_vis raylib)

# Copy the asset to the build directory so relative path works
file(COPY "${CMAKE_CURRENT_SOURCE_DIR}/object_0.glb" DESTINATION "${CMAKE_BINARY_DIR}")

add_executable(encoder_plotter encoder_plotter.cpp)
target_link_libraries(encoder_plotter raylib)
