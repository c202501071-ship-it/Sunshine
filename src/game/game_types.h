#pragma once

#include <box2d/box2d.h>

#include <algorithm>
#include <vector>

namespace game {

inline constexpr int kWindowWidth = 800;
inline constexpr int kWindowHeight = 600;
inline constexpr float kPixelsPerMeter = 32.0f;
inline constexpr float kSunScreenX = 100.0f;
inline constexpr float kSunScreenY = 92.0f;
inline constexpr float kStepSeconds = 1.0f / 60.0f;
inline constexpr float kLensHalfWidth = 0.9f;
inline constexpr float kLensHalfHeight = 0.16f;
inline constexpr float kLensMotorSpeed = 0.5f;
inline constexpr float kPlantStartingHeight = 0.25f;
inline constexpr float kPlantMaxHeight = 2.5f;
inline constexpr float kPlantGrowthSeconds = 12.0f;
inline constexpr float kPlantCureSeconds = 6.0f;
inline constexpr float kPlantHalfWidth = 0.75f;
inline constexpr float kBeamHalfWidth = 0.05f;
inline constexpr int kPlantMaxHealth = 3;
inline constexpr float kPestSpeed = 0.6f;
inline constexpr float kPestRadius = 0.18f;
inline constexpr uint16 kPestCollisionCategory = 0x0002;
inline constexpr int kMaxPestCount = 5;
inline constexpr float kPestSpawnInterval = 1.5f;
inline constexpr float kWeedHalfWidth = 0.25f;
inline constexpr float kWeedStartingHeight = 0.45f;

inline b2Filter weedCollisionFilter(float growthMeters) {
    b2Filter filter;
    if (growthMeters <= 0.0f) {
        filter.maskBits = static_cast<uint16>(filter.maskBits & ~kPestCollisionCategory);
    }
    return filter;
}

struct BeamSegment {
    b2Vec2 start;
    b2Vec2 end;
};

struct BeamPath {
    std::vector<BeamSegment> segments;
    std::vector<const b2Body*> hitBodies;
};

struct Lens {
    b2Body* body = nullptr;
    b2Fixture* fixture = nullptr;
    b2MouseJoint* dragJoint = nullptr;
    b2RevoluteJoint* pedestalJoint = nullptr;
    int pedestalIndex = -1;
};

struct Pedestal {
    b2Body* base = nullptr;
    b2Body* stem = nullptr;
    b2Vec2 anchor = b2Vec2_zero;
    bool inverted = false;
};

struct Plant {
    float x = 0.0f;
    float baseY = 0.0f;
    bool infected = false;
    float growth = 0.0f;
    float cure = 0.0f;
    int health = kPlantMaxHealth;
    b2Body* body = nullptr;

    float height() const {
        const float boundedGrowth = std::clamp(growth, 0.0f, 1.0f);
        return kPlantStartingHeight + boundedGrowth * (kPlantMaxHeight - kPlantStartingHeight);
    }
};

struct Weed {
    b2Vec2 root = b2Vec2_zero;
    float angle = 0.0f;
    float growthMeters = 0.0f;
    float colliderHeight = 0.0f;
    b2Body* body = nullptr;
    b2Fixture* fixture = nullptr;

    float height() const {
        return kWeedStartingHeight + growthMeters;
    }
};

struct Pest {
    b2Body* body = nullptr;
    float direction = 1.0f;
};

struct MovingCloud {
    b2Body* body = nullptr;
    b2Vec2 halfSize = b2Vec2_zero;
    float minCenterX = 0.0f;
    float maxCenterX = 0.0f;
    float speed = 0.0f;
};

enum class GameState {
    Title,
    Playing,
    Won,
    Lost,
};

}  // namespace game