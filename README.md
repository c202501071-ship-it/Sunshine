# SUNSHINE

SUNSHINE is a C++20 2D light-routing puzzle game. It uses a small project-owned engine layer around GLFW and OpenGL, with Box2D providing the underlying physics simulation.

## Build and run

Requirements: CMake 3.20 or newer, a C++20 compiler, GLFW 3.3, and OpenGL development libraries. Box2D and GLAD sources are included in this repository.

```sh
cmake -S . -B build
cmake --build build --parallel
./build/SUNSHINE
```

In CLion, open this directory as a CMake project and run the `SUNSHINE` target.

## Architecture

```text
SUNSHINE (src/main.cpp)
    -> sunshine_game (garden rules, levels, beam and garden rendering)
        -> sunshine_engine (application loop, scenes, objects, window, input and drawing API)
        -> Box2D (physics simulation and collision detection)
```

- `sunshine_engine` is a CMake library. `gfx::Application` owns GLFW initialization, window lifetime, input polling, frame timing, drawing initialization, and buffer presentation. `gfx::Window` provides typed key and mouse input without exposing GLFW key codes to game code. The drawing API keeps OpenGL calls behind `gfx` functions.
- `gfx::Scene` defines enter, update, render, and exit lifecycle hooks. `gfx::SceneManager` owns the active scene and applies requested transitions after updates; SUNSHINE uses it to move from the title scene into the garden scene.
- `gfx::ObjectManager<T>` owns a typed collection of runtime objects and centralizes creation, removal, and clearing. SUNSHINE uses it for lenses, pedestals, plants, pests, and weeds, while keeping their domain-specific physics and rendering in the game layer.
- `sunshine_game` contains garden-specific gameplay and level definitions. `GameState` handles play, win, and loss flow; each `LevelDefinition` describes a level, and the level-loading routine rebuilds the Box2D world for starts, restarts, and progression. `GardenContactListener` implements Box2D contact callbacks for garden interactions.
- Physics is stepped at a fixed 1/60-second interval with a capped frame delta. The game uses Box2D bodies, joints, sensors, collision filters, contact callbacks, and raycasts.

## Engine systems and current scope

| System | Current implementation |
| --- | --- |
| Core and game loop | `gfx::Application` initialization, frame timing, callbacks, and orderly shutdown. |
| Window and input | RAII-managed GLFW window with typed game-facing input. |
| Rendering | Project-owned OpenGL drawing and bitmap text API; garden-specific scene drawing remains in the game target. |
| Physics and collision | Vendored Box2D library used by the garden game for bodies, joints, contacts, and raycasts. |
| Scenes and states | Engine-owned scene lifecycle and deferred scene transitions; garden win/loss remain states within the gameplay scene. |
| Object management | Engine-owned typed object collections used for garden entity creation, iteration, removal, and reset. |
| Assets | No external asset loader; the current visuals and bitmap font are generated procedurally. |
| Audio | Not implemented. |

The engine/game boundary is an ongoing foundation, not a claim that every guideline system is complete. Asset loading is not present because all current visuals and text are procedural; audio is intentionally excluded from this project pass.

## OOP examples

- `gfx::Application` composes and owns the GLFW context and window, and coordinates their lifecycle.
- `gfx::Window` encapsulates the native window handle and exposes a smaller platform-facing API.
- `GardenContactListener` derives from Box2D's contact-listener interface and overrides contact behavior for this game.
- Level definitions and runtime entities are composed from focused data types; game-specific behavior is kept out of the reusable engine target.

GLFW/OpenGL provide low-level windowing and graphics services; Box2D provides the physics solver. The project-owned engine layer supplies the application lifecycle, typed input/window wrapper, and drawing API, while SUNSHINE supplies the puzzle rules and content.

## Sustainable Development Goal connection

SUNSHINE connects to **United Nations Sustainable Development Goal 15: Life on Land**. Its puzzles ask players to protect plant life, restore an infected plant, and manage hazards that threaten a garden. This is a fictional, educational theme rather than a claim that playing the game directly produces real-world conservation outcomes.