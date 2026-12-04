cmake_minimum_required(VERSION 3.20)
project(SUNSHINE LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(glfw3 3.3 REQUIRED)
find_package(OpenGL REQUIRED)

file(GLOB_RECURSE BOX2D_SOURCES CONFIGURE_DEPENDS src/box2d/*.cpp)

add_library(box2d STATIC ${BOX2D_SOURCES})
target_include_directories(box2d PUBLIC include PRIVATE src/box2d)

add_executable(SUNSHINE
        src/main.cpp
        src/draw.cpp
        src/game/beam.cpp
        src/game/level.cpp
        src/render/garden_renderer.cpp
        src/glad.c
        src/core/glfw_context.cpp
        src/core/input.cpp
        src/core/window.cpp
)
target_include_directories(SUNSHINE PRIVATE include src)
target_link_libraries(SUNSHINE PRIVATE box2d glfw OpenGL::GL)
