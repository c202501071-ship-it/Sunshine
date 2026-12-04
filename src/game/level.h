#pragma once

#include <box2d/box2d.h>

#include "game_types.h"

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
    float angle = 0.0f;
};

struct PlantDefinition {
    float x;
    float baseY;
    bool infected;
};

struct TerrainDefinition {
    b2Vec2 center;
    b2Vec2 halfSize;
    float angle = 0.0f;
};

struct WeedDefinition {
    b2Vec2 root;
    float angle;
};

struct CloudDefinition {
    b2Vec2 center;
    b2Vec2 halfSize;
    float minCenterX;
    float maxCenterX;
    float speed;
};

struct LevelDefinition {
    std::string name;
    float groundTop;
    float centralWallX;
    float centralWallHalfWidth;
    float lowerWallHeight;
    float upperWallBottom;
    std::vector<TerrainDefinition> terrain;
    std::vector<PedestalDefinition> pedestals;
    std::vector<LensDefinition> lenses;
    std::vector<PlantDefinition> plants;
    std::vector<WeedDefinition> weeds;
    int sunlightTargetPedestal;
    float pestSpawnMinX;
    float pestSpawnMaxX;
    float pestSpawnY;
    bool hasCentralWall = true;
    float pestSpawnInterval = kPestSpawnInterval;
    bool hasPests = true;
    std::vector<CloudDefinition> clouds;
};

const std::vector<LevelDefinition>& levelDefinitions();

}  // namespace game