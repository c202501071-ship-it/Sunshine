#include "level.h"

namespace game {

const std::vector<LevelDefinition>& levelDefinitions() {
    constexpr float groundTop = 2.75f;
    constexpr float sideWeedAngle = 1.5707963f;
    constexpr float oppositeSideWeedAngle = -1.5707963f;
    constexpr float diagonalPlatformAngle = 0.36f;

    // Each layout changes its traversal route, available optics, targets, and hazard entry.
    static const std::vector<LevelDefinition> levels = {
            // Three mirrors guide sunlight from the left shelf, across the gap, and to the floor.
            {"Garden 1 - The Threefold Path", groundTop, 12.5f, 0.5f, 7.0f, 14.2f,
             {{{3.7f, 7.15f}, {3.7f, 0.28f}},
              {{21.3f, 7.15f}, {3.7f, 0.28f}},
              {{12.5f, 10.15f}, {2.6f, 0.35f}}},
             {{{3.125f, 9.06f}, false}, {{22.0f, 9.06f}, false},
              {{12.5f, 4.38f}, false}},
             {{{3.125f, 9.06f}, -0.7853982f, 0},
              {{22.0f, 9.06f}, -1.266f, 1},
              {{12.5f, 4.38f}, -1.266f, 2}},
             {{1.5f, 7.43f, false}, {19.4f, 7.43f, true},
              {23.5f, groundTop, false}},
             {}, 0, 17.0f, 23.5f, 18.45f, false, kPestSpawnInterval, false},
            // This original opening layout now follows the new tutorial level.
            {"Garden 2 - The Split Garden", groundTop, 10.4f, 0.45f, 6.6f, 14.15f, {},
             {{{3.2f, 4.38f}, false}, {{10.4f, 12.4f}, true}},
             {{{3.2f, 4.38f}, -0.35f, 0}, {{10.4f, 12.4f}, 0.35f, 1}},
             {{6.0f, groundTop, false}, {17.5f, groundTop, true}},
             {{{25.0f, 15.5f}, sideWeedAngle}}, 0, 18.5f, 23.5f, 18.45f},
            // The Lightwell keeps its shelf maze and faster pest pressure as Garden 3.
            {"Garden 3 - The Lightwell", 3.75f, 11.0f, 0.5f, 7.0f, 14.2f,
             {{{13.55f, 10.72f}, {6.45f, 0.38f}},
              {{4.45f, 6.2f}, {3.15f, 0.35f}},
              {{22.3f, 9.92f}, {2.95f, 0.38f}, diagonalPlatformAngle}},
             {{{12.5f, 14.5f}, false}, {{1.61f, 14.5f}, false, -1.5707963f},
              {{23.39f, 8.0f}, false, 1.5707963f}, {{10.1f, 5.38f}, false}},
             {{{12.5f, 14.5f}, 0.0f, 0},
              {{1.61f, 14.5f}, 1.5707963f, 1},
              {{23.39f, 8.0f}, 1.5707963f, 2},
              {{10.1f, 5.38f}, 0.0f, 3}},
             {{12.6f, 11.1f, true}, {4.5f, 6.55f, false},
              {20.5f, 3.75f, false}},
             {{{0.0f, 8.5f}, oppositeSideWeedAngle},
              {{15.5f, 11.1f}, 0.0f},
              {{19.3f, 3.75f}, 0.0f}},
             0, 17.5f, 22.5f, 12.4f, false, 0.75f},
            // Sunlight crosses a moving cloud before it reaches the floor-level mirror.
            {"Garden 4 - Passing Shadows", groundTop, 12.5f, 0.5f, 7.0f, 14.2f,
             {{{22.5f, 11.45f}, {2.5f, 0.35f}}},
             {{{22.8f, 9.6f}, true}, {{23.4f, 4.38f}, false}},
             {{{22.8f, 9.6f}, 0.0f, 0}, {{23.4f, 4.38f}, -0.75f, 1}},
             {{2.0f, groundTop, false}},
             {{{5.2f, groundTop}, 0.0f}},
             1, 12.0f, 18.5f, groundTop + 4.0f, false, kPestSpawnInterval, true,
             {{{11.2f, 11.25f}, {2.0f, 0.65f}, 7.0f, 17.0f, 2.4f}}},
    };
    return levels;
}

}  // namespace game