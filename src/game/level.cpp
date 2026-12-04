#include "level.h"

#include <utility>

namespace game {
namespace {

constexpr float kGroundTop = 2.75f;
constexpr float kPiOverTwo = 1.5707963f;

LevelDefinition makeLevel(std::string name, float wallX, float wallHalfWidth,
                          float lowerWallHeight, float upperWallBottom,
                          b2Vec2 lowerPedestal, b2Vec2 upperPedestal,
                          float healthyPlantX, float infectedPlantX,
                          b2Vec2 weedRoot) {
    return {
            std::move(name),
            kGroundTop,
            wallX,
            wallHalfWidth,
            lowerWallHeight,
            upperWallBottom,
            {{lowerPedestal, false}, {upperPedestal, true}},
            {{lowerPedestal, -0.35f, 0}, {upperPedestal, 0.35f, 1}},
            {{healthyPlantX, false}, {infectedPlantX, true}},
            weedRoot,
            kPiOverTwo,
            0,
    };
}

}  // namespace

const std::vector<LevelDefinition>& levelDefinitions() {
    // Keep layouts here so new levels only add data, not another gameplay implementation.
    static const std::vector<LevelDefinition> levels = {
            makeLevel("Garden 1", 10.4f, 0.45f, 6.6f, 14.15f,
                      b2Vec2(3.2f, 4.38f), b2Vec2(10.4f, 12.4f),
                      6.0f, 17.5f, b2Vec2(25.0f, 15.5f)),
            makeLevel("Garden 2", 11.5f, 0.55f, 7.2f, 13.8f,
                      b2Vec2(4.0f, 4.45f), b2Vec2(11.5f, 12.0f),
                      7.0f, 18.5f, b2Vec2(24.8f, 15.0f)),
            makeLevel("Garden 3", 9.2f, 0.40f, 5.8f, 14.5f,
                      b2Vec2(2.8f, 4.8f), b2Vec2(9.2f, 12.6f),
                      5.6f, 17.0f, b2Vec2(24.8f, 16.0f)),
            makeLevel("Garden 4", 12.0f, 0.60f, 7.4f, 13.6f,
                      b2Vec2(4.5f, 4.1f), b2Vec2(12.0f, 11.8f),
                      7.2f, 19.0f, b2Vec2(24.8f, 14.8f)),
            makeLevel("Garden 5", 8.8f, 0.50f, 6.2f, 14.2f,
                      b2Vec2(3.5f, 4.4f), b2Vec2(8.8f, 12.3f),
                      5.4f, 17.8f, b2Vec2(24.8f, 15.8f)),
    };
    return levels;
}

}  // namespace game