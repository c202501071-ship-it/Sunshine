#pragma once

#include <box2d/box2d.h>

#include <string>
#include <vector>

namespace game {

struct LensDefinition {
    b2Vec2 position;
    float angle;
    int pedestalIndex;
};

struct PedestalDefinition {
    b2Vec2 anchor;
    bool inverted;
};

struct PlantDefinition {
    float x;
    bool infected;
};

struct LevelDefinition {
    std::string name;
    float groundTop;
    float centralWallX;
    float centralWallHalfWidth;
    float lowerWallHeight;
    float upperWallBottom;
    std::vector<PedestalDefinition> pedestals;
    std::vector<LensDefinition> lenses;
    std::vector<PlantDefinition> plants;
    b2Vec2 weedRoot;
    float weedAngle;
    int sunlightTargetPedestal;
};

const std::vector<LevelDefinition>& levelDefinitions();

}  // namespace game