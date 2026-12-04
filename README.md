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
    -> sunshine_game (title/garden scenes, garden systems, levels and rendering)
        -> sunshine_engine (application loop, scenes, objects, window, input and drawing API)
        -> Box2D (physics simulation and collision detection)
```

- `sunshine_engine` is a CMake library. `gfx::Application` owns GLFW initialization, window lifetime, input polling, frame timing, drawing initialization, and buffer presentation. `gfx::Window` provides typed key and mouse input without exposing GLFW key codes to game code. The drawing API keeps OpenGL calls behind `gfx` functions.
- `gfx::Scene` defines enter, update, render, and exit lifecycle hooks. `gfx::SceneManager` owns the active scene and applies requested transitions after updates. The game has distinct `TitleScene` and `GardenScene` implementations.
- `gfx::ObjectManager<T>` owns typed runtime objects at stable addresses and centralizes creation, per-frame callback updates, removal, and clearing. SUNSHINE uses it for lenses, pedestals, plants, pests, weeds, and clouds; Box2D body destruction remains coordinated by the garden session.
- `gfx::AssetManager` loads and caches text resources. The engine renderer uses it to load its GLSL shaders from `assets/shaders/`; CMake copies these resources beside the build output.
- `gfx::AudioManager` owns optional `miniaudio` playback. Garden gameplay requests semantic one-shot cues and shared progress loops; failure to open an audio device or load a sound does not stop the game.
- `sunshine_game` contains garden-specific gameplay and level definitions. `GardenScene` owns a `GardenSession`, which manages the Box2D world, gameplay state, rendering, and level rebuilds. `garden_systems` holds focused plant, weed, pest, and cloud simulation operations; `GardenContactListener` implements game-specific Box2D callbacks.
- Physics is stepped at a fixed 1/60-second interval with a capped frame delta. The game uses Box2D bodies, joints, sensors, collision filters, contact callbacks, and raycasts.

## Engine systems and current scope

| System | Current implementation |
| --- | --- |
| Core and game loop | `gfx::Application` initialization, frame timing, callbacks, and orderly shutdown. |
| Window and input | RAII-managed GLFW window with typed game-facing input. |
| Rendering | Project-owned OpenGL drawing and bitmap text API; garden-specific scene drawing remains in the game target. |
| Physics and collision | Vendored Box2D library used by the garden game for bodies, joints, contacts, and raycasts. |
| Scenes and states | Engine-owned scene lifecycle and deferred transitions; title selection is isolated in `TitleScene`, while garden win/loss remain states within gameplay. |
| Object management | Engine-owned typed collections with stable addresses; game code coordinates related Box2D body/joint lifetimes. |
| Assets | Engine text-asset loading and caching for external GLSL shaders; garden art and bitmap font remain procedural, with no unused image-texture loader. |
| Audio | Engine-owned `miniaudio` playback for original WAV cues covering pest removal, lens interactions, plant/weed progress, and completion. |

The engine/game boundary separates reusable runtime services from garden rules and content. Asset management covers shader text and audio files; image and font files are unnecessary for the procedural art. `miniaudio` 0.11.23 is vendored under `third_party/miniaudio` under its MIT license. Audio-device and individual file failures are non-fatal. The original, synthesized WAV cues can be regenerated with `python3 scripts/generate_audio_assets.py`.

## OOP examples

- `gfx::Application` composes and owns the GLFW context and window, and coordinates their lifecycle.
- `gfx::AssetManager` encapsulates file loading and caching for renderer shader resources.
- `gfx::AudioManager` encapsulates audio device, sound playback, loop, and shutdown ownership.
- `gfx::Window` encapsulates the native window handle and exposes a smaller platform-facing API.
- `TitleScene` and `GardenScene` implement the engine lifecycle for level selection and gameplay; `GardenContactListener` derives from Box2D's contact-listener interface for game-specific contact behavior.
- Level definitions and runtime entities are composed from focused data types; game-specific behavior is kept out of the reusable engine target.

The engine owns reusable application, window/input, drawing, scene-lifecycle, and typed object-collection services. SUNSHINE owns its scenes, garden session and systems, puzzle rules, levels, and renderer; it continues to use Box2D directly for game-specific physics. The garden session rebuilds level bodies and centralizes entity cleanup after physics stepping.

## Sustainable Development Goal connection

SUNSHINE connects to **United Nations Sustainable Development Goal 15: Life on Land**. Its puzzles ask players to protect plant life, restore an infected plant, and manage hazards that threaten a garden. This is a fictional, educational theme rather than a claim that playing the game directly produces real-world conservation outcomes.