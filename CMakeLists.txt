cmake_minimum_required(VERSION 3.20)
project(SUNSHINE LANGUAGES C CXX)

include(CTest)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

file(GLOB_RECURSE SUNSHINE_ASSET_FILES CONFIGURE_DEPENDS
        "${CMAKE_CURRENT_SOURCE_DIR}/assets/*")
add_custom_target(sunshine_assets ALL
        COMMAND ${CMAKE_COMMAND} -E copy_directory
                "${CMAKE_CURRENT_SOURCE_DIR}/assets" "${CMAKE_BINARY_DIR}/assets"
        DEPENDS ${SUNSHINE_ASSET_FILES}
        VERBATIM)

find_package(glfw3 3.3 REQUIRED)
find_package(OpenGL REQUIRED)
find_package(Threads REQUIRED)

file(GLOB_RECURSE BOX2D_SOURCES CONFIGURE_DEPENDS src/box2d/*.cpp)

add_library(box2d STATIC ${BOX2D_SOURCES})
target_include_directories(box2d PUBLIC include PRIVATE src/box2d)

add_library(sunshine_engine STATIC
        src/core/application.cpp
        src/core/audio_manager.cpp
        src/core/glfw_context.cpp
        src/core/input.cpp
        src/core/scene_manager.cpp
        src/core/window.cpp
        src/core/miniaudio_impl.c
        src/draw.cpp
        src/glad.c
)
target_include_directories(sunshine_engine PUBLIC include src)
target_include_directories(sunshine_engine PRIVATE third_party/miniaudio)
target_link_libraries(sunshine_engine PRIVATE glfw OpenGL::GL Threads::Threads ${CMAKE_DL_LIBS})

add_library(sunshine_game STATIC
        src/game/beam.cpp
        src/game/garden_game.cpp
        src/game/garden_systems.cpp
        src/game/level.cpp
        src/game/title_scene.cpp
        src/render/garden_renderer.cpp
)
target_include_directories(sunshine_game PUBLIC include src)
target_link_libraries(sunshine_game PUBLIC sunshine_engine box2d)

add_executable(SUNSHINE src/main.cpp)
target_link_libraries(SUNSHINE PRIVATE sunshine_game)
add_dependencies(SUNSHINE sunshine_assets)

if(BUILD_TESTING)
    add_executable(engine_lifecycle_test
            tests/engine_lifecycle_test.cpp
            src/core/scene_manager.cpp
    )
    target_include_directories(engine_lifecycle_test PRIVATE src)
    add_dependencies(engine_lifecycle_test sunshine_assets)
    add_test(NAME engine_lifecycle_test COMMAND engine_lifecycle_test)

    add_executable(audio_manager_test tests/audio_manager_test.cpp)
    target_link_libraries(audio_manager_test PRIVATE sunshine_engine)
    add_dependencies(audio_manager_test sunshine_assets)
    add_test(NAME audio_manager_test COMMAND audio_manager_test)

    add_executable(garden_level_test
            tests/garden_level_test.cpp
            src/game/beam.cpp
            src/game/garden_systems.cpp
            src/game/level.cpp
    )
    target_include_directories(garden_level_test PRIVATE include src)
    target_link_libraries(garden_level_test PRIVATE box2d)
    add_test(NAME garden_level_test COMMAND garden_level_test)
endif()
