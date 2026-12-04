#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <box2d/box2d.h>
#include <box2d/b2_distance.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#include "core/glfw_context.h"
#include "core/input.h"
#include "core/window.h"
#include "draw.h"

namespace {

constexpr int kWindowWidth = 800;
constexpr int kWindowHeight = 600;
constexpr float kPixelsPerMeter = 32.0f;
constexpr float kSunScreenX = 100.0f;
constexpr float kSunScreenY = 92.0f;
constexpr float kStepSeconds = 1.0f / 60.0f;
constexpr float kLensHalfWidth = 0.9f;
constexpr float kLensHalfHeight = 0.16f;
constexpr float kLensMotorSpeed = 0.5f;
constexpr int kLensCount = 2;
constexpr int kPedestalCount = 2;
constexpr int kPlantCount = 2;
constexpr float kGroundTop = 2.75f;
constexpr float kPlantBaseY = kGroundTop;
constexpr float kHealthyPlantX = 6.0f;
constexpr float kInfectedPlantX = 17.5f;
constexpr float kPlantStartingHeight = 0.25f;
constexpr float kPlantMaxHeight = 2.5f;
constexpr float kPlantGrowthSeconds = 12.0f;
constexpr float kPlantCureSeconds = 6.0f;
constexpr float kPlantHalfWidth = 0.75f;
constexpr float kBeamHalfWidth = 0.05f;
constexpr int kPlantMaxHealth = 3;
constexpr float kPestSpeed = 0.6f;
constexpr float kPestRadius = 0.18f;
constexpr int kMaxPestCount = 5;
constexpr float kPestSpawnInterval = 1.5f;
constexpr float kPestSpawnY = kWindowHeight / kPixelsPerMeter - 0.3f;
constexpr float kWeedRootX = kWindowWidth / kPixelsPerMeter;
constexpr float kWeedRootY = 15.5f;
constexpr float kWeedAngle = 1.5707963f;
constexpr float kWeedHalfWidth = 0.25f;
constexpr float kWeedStartingHeight = 0.45f;
constexpr float kCentralWallX = 10.4f;
constexpr float kCentralWallHalfWidth = 0.45f;
constexpr float kLowerWallHeight = 6.6f;
constexpr float kUpperWallBottom = 14.15f;

struct BeamSegment {
    b2Vec2 start;
    b2Vec2 end;
};

struct BeamPath {
    BeamSegment segments[kLensCount + 1]{};
    const b2Body* hitBodies[kLensCount + 1]{};
    int segmentCount = 0;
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
    float x;
    bool infected;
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

enum class GameState {
    Title,
    Playing,
    Won,
    Lost,
};

class GardenContactListener final : public b2ContactListener {
public:
    GardenContactListener(Plant* plants, std::vector<Pest>& pests,
                          const b2Body* lowerWall, const b2Body* upperWall)
        : plants_(plants), pests_(&pests), lowerWall_(lowerWall), upperWall_(upperWall) {}

    void BeginContact(b2Contact* contact) override {
        const b2Body* bodyA = contact->GetFixtureA()->GetBody();
        const b2Body* bodyB = contact->GetFixtureB()->GetBody();

        for (int i = 0; i < kPlantCount; ++i) {
            const bool plantAndPest =
                    (bodyA == plants_[i].body && isPest(bodyB)) ||
                    (bodyB == plants_[i].body && isPest(bodyA));
            if (plantAndPest && plants_[i].health > 0) {
                --plants_[i].health;
                return;
            }
        }
    }

    void PreSolve(b2Contact* contact, const b2Manifold*) override {
        const b2Body* bodyA = contact->GetFixtureA()->GetBody();
        const b2Body* bodyB = contact->GetFixtureB()->GetBody();
        if (!isWall(bodyA) && !isWall(bodyB)) {
            return;
        }

        Pest* pest = findPest(bodyA);
        const bool pestIsBodyA = pest != nullptr;
        if (!pest) {
            pest = findPest(bodyB);
        }
        if (!pest) {
            return;
        }

        b2WorldManifold worldManifold;
        contact->GetWorldManifold(&worldManifold);
        if (std::abs(worldManifold.normal.x) < 0.5f) {
            return;
        }

        // Turn away only when a pest meets a vertical face of the central wall.
        const float directionAwayFromWall = pestIsBodyA ? -worldManifold.normal.x
                                                         : worldManifold.normal.x;
        pest->direction = directionAwayFromWall > 0.0f ? 1.0f : -1.0f;
    }

private:
    bool isPest(const b2Body* body) const {
        return findPest(body) != nullptr;
    }

    Pest* findPest(const b2Body* body) const {
        for (Pest& pest : *pests_) {
            if (body == pest.body) {
                return &pest;
            }
        }
        return nullptr;
    }

    bool isWall(const b2Body* body) const {
        return body == lowerWall_ || body == upperWall_;
    }

    Plant* plants_;
    std::vector<Pest>* pests_;
    const b2Body* lowerWall_;
    const b2Body* upperWall_;
};

class BeamRayCastCallback final : public b2RayCastCallback {
public:
    explicit BeamRayCastCallback(const b2Fixture* ignoredFixture = nullptr)
        : ignoredFixture_(ignoredFixture) {}

    float ReportFixture(b2Fixture* fixture, const b2Vec2& point, const b2Vec2& normal,
                        float fraction) override {
        // Sensor fixtures are clipped against plant bounds after the physics raycast.
        if (fixture == ignoredFixture_ || fixture->IsSensor()) {
            return -1.0f;
        }

        hitPoint_ = point;
        hitNormal_ = normal;
        hitFixture_ = fixture;
        hasHit_ = true;
        return fraction;
    }

    bool hasHit() const { return hasHit_; }
    b2Vec2 hitPoint() const { return hitPoint_; }
    b2Vec2 hitNormal() const { return hitNormal_; }
    const b2Fixture* hitFixture() const { return hitFixture_; }
    const b2Body* hitBody() const { return hitFixture_ ? hitFixture_->GetBody() : nullptr; }

private:
    const b2Fixture* ignoredFixture_;
    b2Vec2 hitPoint_ = b2Vec2_zero;
    b2Vec2 hitNormal_ = b2Vec2_zero;
    const b2Fixture* hitFixture_ = nullptr;
    bool hasHit_ = false;
};

BeamPath traceBeam(const b2World& world, const b2Vec2& pedestalTarget,
                   const Lens* lenses, int lensCount) {
    // Keep the sunlight path fixed; any lens along it can reflect the beam.
    BeamPath path;
    b2Vec2 rayStart(kSunScreenX / kPixelsPerMeter,
                    (kWindowHeight - kSunScreenY) / kPixelsPerMeter);
    b2Vec2 rayEnd = pedestalTarget;
    const b2Fixture* ignoredFixture = nullptr;
    const b2Fixture* reflectedLenses[kLensCount]{};
    int reflectedLensCount = 0;

    // Each lens can redirect the beam once, so tracing always has a fixed upper bound.
    for (int segmentIndex = 0; segmentIndex <= lensCount; ++segmentIndex) {
        BeamRayCastCallback callback(ignoredFixture);
        world.RayCast(&callback, rayStart, rayEnd);
        path.segments[segmentIndex] = {
                rayStart, callback.hasHit() ? callback.hitPoint() : rayEnd};
        path.hitBodies[segmentIndex] = callback.hitBody();
        ++path.segmentCount;

        int lensIndex = -1;
        for (int i = 0; i < lensCount; ++i) {
            if (callback.hitFixture() == lenses[i].fixture) {
                lensIndex = i;
                break;
            }
        }
        if (lensIndex < 0 || segmentIndex == lensCount) {
            break;
        }

        bool alreadyReflected = false;
        for (int i = 0; i < reflectedLensCount; ++i) {
            alreadyReflected = alreadyReflected || reflectedLenses[i] == lenses[lensIndex].fixture;
        }
        if (alreadyReflected) {
            break;
        }

        reflectedLenses[reflectedLensCount++] = lenses[lensIndex].fixture;
        b2Vec2 incomingDirection = rayEnd - rayStart;
        incomingDirection.Normalize();
        const b2Vec2 normal = callback.hitNormal();
        b2Vec2 reflectedDirection = incomingDirection -
                                    2.0f * b2Dot(incomingDirection, normal) * normal;
        reflectedDirection.Normalize();
        rayStart = callback.hitPoint();
        rayEnd = rayStart + 30.0f * reflectedDirection;
        ignoredFixture = lenses[lensIndex].fixture;
    }

    return path;
}

b2Vec2 screenToWorld(double x, double y) {
    return b2Vec2(static_cast<float>(x) / kPixelsPerMeter,
                  (kWindowHeight - static_cast<float>(y)) / kPixelsPerMeter);
}

void drawBody(const b2Body* body, float halfWidth, float halfHeight, float r, float g, float b) {
    const b2Vec2 position = body->GetPosition();
    gfx::drawBox(position.x * kPixelsPerMeter,
                 kWindowHeight - position.y * kPixelsPerMeter,
                 halfWidth * 2.0f * kPixelsPerMeter,
                 halfHeight * 2.0f * kPixelsPerMeter, -body->GetAngle(), r, g, b);
}

void drawCloud(float x, float y, float scale) {
    constexpr float cloudRed = 0.91f;
    constexpr float cloudGreen = 0.97f;
    constexpr float cloudBlue = 1.0f;
    gfx::drawBox(x, y, 72.0f * scale, 22.0f * scale, 0.0f,
                 cloudRed, cloudGreen, cloudBlue);
    gfx::drawBox(x - 18.0f * scale, y - 5.0f * scale, 30.0f * scale, 22.0f * scale,
                 0.0f, cloudRed, cloudGreen, cloudBlue);
    gfx::drawBox(x + 3.0f * scale, y - 13.0f * scale, 36.0f * scale, 32.0f * scale,
                 0.0f, cloudRed, cloudGreen, cloudBlue);
    gfx::drawBox(x + 29.0f * scale, y - 4.0f * scale, 30.0f * scale, 20.0f * scale,
                 0.0f, cloudRed, cloudGreen, cloudBlue);
}

// Draw a bright, blocky sun whose center is also the sunlight ray's origin.
void drawSun() {
    gfx::drawBox(kSunScreenX, kSunScreenY - 49.0f, 14.0f, 20.0f, 0.0f,
                 1.0f, 0.73f, 0.18f);
    gfx::drawBox(kSunScreenX, kSunScreenY + 49.0f, 14.0f, 20.0f, 0.0f,
                 1.0f, 0.73f, 0.18f);
    gfx::drawBox(kSunScreenX - 49.0f, kSunScreenY, 20.0f, 14.0f, 0.0f,
                 1.0f, 0.73f, 0.18f);
    gfx::drawBox(kSunScreenX + 49.0f, kSunScreenY, 20.0f, 14.0f, 0.0f,
                 1.0f, 0.73f, 0.18f);
    gfx::drawBox(kSunScreenX, kSunScreenY, 62.0f, 62.0f, 0.0f,
                 0.98f, 0.66f, 0.14f);
    gfx::drawBox(kSunScreenX, kSunScreenY, 46.0f, 46.0f, 0.0f,
                 1.0f, 0.86f, 0.30f);
}

// Layer the sky, distant clouds, and a grassy soil floor behind the level.
void drawGardenBackdrop() {
    glClearColor(0.36f, 0.69f, 0.91f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    gfx::drawBox(400.0f, 430.0f, 800.0f, 180.0f, 0.0f,
                 0.56f, 0.80f, 0.91f);
    drawCloud(284.0f, 125.0f, 0.92f);
    drawCloud(470.0f, 213.0f, 1.15f);
    drawCloud(690.0f, 111.0f, 0.95f);
    drawCloud(660.0f, 330.0f, 0.78f);
    drawSun();

    const float groundTop = kWindowHeight - kGroundTop * kPixelsPerMeter;
    gfx::drawBox(400.0f, (groundTop + kWindowHeight) * 0.5f,
                 800.0f, kWindowHeight - groundTop, 0.0f,
                 0.43f, 0.27f, 0.15f);
    gfx::drawBox(400.0f, 583.0f, 800.0f, 28.0f, 0.0f,
                 0.36f, 0.21f, 0.12f);
    for (int i = 0; i < 20; ++i) {
        const float x = 20.0f + i * 41.0f;
        const float y = 532.0f + (i % 3) * 19.0f;
        gfx::drawBox(x, y, 7.0f + (i % 2) * 3.0f, 3.0f, 0.0f,
                     0.55f, 0.37f, 0.22f);
    }

    gfx::drawBox(400.0f, groundTop - 4.0f, 800.0f, 8.0f, 0.0f,
                 0.25f, 0.58f, 0.19f);
    for (int i = 0; i < 36; ++i) {
        const float bladeHeight = 9.0f + (i % 3) * 3.0f;
        gfx::drawBox(11.0f + i * 22.0f, groundTop - bladeHeight * 0.5f,
                     4.0f, bladeHeight, 0.0f,
                     (i % 2 == 0) ? 0.34f : 0.29f, 0.70f, 0.22f);
    }
}

void drawBeamSegment(const BeamSegment& beam, float r, float g, float b) {
    const b2Vec2 delta = beam.end - beam.start;
    const b2Vec2 center = 0.5f * (beam.start + beam.end);
    gfx::drawBox(center.x * kPixelsPerMeter,
                 kWindowHeight - center.y * kPixelsPerMeter,
                 delta.Length() * kPixelsPerMeter, 3.0f,
                 -std::atan2(delta.y, delta.x), r, g, b);
}

void drawWeed(const Weed& weed) {
    const float height = weed.height() * kPixelsPerMeter;
    const b2Vec2 root(kWeedRootX, kWeedRootY);
    const b2Vec2 growthAxis(-std::sin(kWeedAngle), std::cos(kWeedAngle));
    const b2Vec2 sideAxis(std::cos(kWeedAngle), std::sin(kWeedAngle));
    const auto toScreen = [](const b2Vec2& point) {
        return b2Vec2(point.x * kPixelsPerMeter,
                      kWindowHeight - point.y * kPixelsPerMeter);
    };
    const b2Vec2 stemCenter = toScreen(root + (weed.height() * 0.5f) * growthAxis);
    const b2Vec2 firstLeaf = toScreen(root + (weed.height() * 0.58f) * growthAxis -
                                      (5.0f / kPixelsPerMeter) * sideAxis);
    const b2Vec2 secondLeaf = toScreen(root + (weed.height() * 0.78f) * growthAxis +
                                       (5.0f / kPixelsPerMeter) * sideAxis);

    gfx::drawBox(stemCenter.x, stemCenter.y, 4.0f, height, kWeedAngle,
                 0.22f, 0.42f, 0.12f);
    gfx::drawBox(firstLeaf.x, firstLeaf.y, 11.0f, 4.0f, kWeedAngle + 0.45f,
                 0.18f, 0.55f, 0.12f);
    gfx::drawBox(secondLeaf.x, secondLeaf.y, 11.0f, 4.0f, kWeedAngle - 0.45f,
                 0.18f, 0.55f, 0.12f);
}

// Find how far the weed can extend before hitting a fixture or the window edge.
float maximumWeedHeight(const b2World& world, const Weed& weed) {
    const b2Vec2 root(kWeedRootX, kWeedRootY);
    const b2Vec2 growthAxis(-std::sin(kWeedAngle), std::cos(kWeedAngle));
    const b2Vec2 sideAxis(std::cos(kWeedAngle), std::sin(kWeedAngle));
    float maximumHeight = std::numeric_limits<float>::max();

    const auto limitToWindow = [&maximumHeight](float origin, float direction, float side,
                                                float minimum, float maximum) {
        const float sideExtent = kWeedHalfWidth * std::abs(side);
        if (direction > 0.000001f) {
            maximumHeight = std::min(maximumHeight,
                                     (maximum - origin - sideExtent) / direction);
        } else if (direction < -0.000001f) {
            maximumHeight = std::min(maximumHeight,
                                     (origin - minimum - sideExtent) / -direction);
        } else if (origin - sideExtent < minimum || origin + sideExtent > maximum) {
            maximumHeight = 0.0f;
        }
    };
    limitToWindow(root.x, growthAxis.x, sideAxis.x, 0.0f,
                  kWindowWidth / kPixelsPerMeter);
    limitToWindow(root.y, growthAxis.y, sideAxis.y, 0.0f,
                  kWindowHeight / kPixelsPerMeter);

    constexpr float tipHalfLength = 0.01f;
    const float castDistance = std::max(0.0f, maximumHeight - 2.0f * tipHalfLength);
    if (castDistance == 0.0f) {
        return maximumHeight;
    }

    b2PolygonShape weedShape;
    weedShape.SetAsBox(kWeedHalfWidth, tipHalfLength);
    b2Transform weedTransform;
    weedTransform.Set(root + tipHalfLength * growthAxis, kWeedAngle);

    b2ShapeCastInput castInput;
    castInput.proxyB.Set(&weedShape, 0);
    castInput.transformB = weedTransform;
    castInput.translationB = castDistance * growthAxis;

    for (const b2Body* body = world.GetBodyList(); body; body = body->GetNext()) {
        if (body == weed.body) {
            continue;
        }
        for (const b2Fixture* fixture = body->GetFixtureList(); fixture;
             fixture = fixture->GetNext()) {
            if (fixture->IsSensor()) {
                continue;
            }

            const b2Shape* obstacleShape = fixture->GetShape();
            for (int child = 0; child < obstacleShape->GetChildCount(); ++child) {
                castInput.proxyA.Set(obstacleShape, child);
                castInput.transformA = body->GetTransform();
                b2ShapeCastOutput output;
                if (b2ShapeCast(&output, &castInput)) {
                    maximumHeight = std::min(maximumHeight,
                                            2.0f * tipHalfLength +
                                                    castDistance * output.lambda);
                }
            }
        }
    }
    return maximumHeight;
}

// Keep the weed's light-blocking collider aligned with its visible, capped height.
void updateWeedCollider(b2World& world, Weed& weed, float maximumHeight) {
    const float height = std::min(weed.height(), maximumHeight);
    if (weed.body && std::abs(height - weed.colliderHeight) < 0.001f) {
        return;
    }

    const b2Vec2 growthAxis(-std::sin(kWeedAngle), std::cos(kWeedAngle));
    const b2Vec2 center = b2Vec2(kWeedRootX, kWeedRootY) + (height * 0.5f) * growthAxis;
    if (!weed.body) {
        b2BodyDef bodyDef;
        bodyDef.position = center;
        bodyDef.angle = kWeedAngle;
        weed.body = world.CreateBody(&bodyDef);
    } else {
        weed.body->SetTransform(center, kWeedAngle);
        weed.body->DestroyFixture(weed.fixture);
    }

    b2PolygonShape shape;
    shape.SetAsBox(kWeedHalfWidth, height * 0.5f);
    weed.fixture = weed.body->CreateFixture(&shape, 0.0f);
    weed.colliderHeight = height;
}

void drawPest(const Pest& pest) {
    if (!pest.body) {
        return;
    }
    const b2Vec2 position = pest.body->GetPosition();
    const float x = position.x * kPixelsPerMeter;
    const float y = kWindowHeight - position.y * kPixelsPerMeter;
    drawBody(pest.body, kPestRadius, kPestRadius, 0.72f, 0.16f, 0.12f);
    gfx::drawBox(x, y - 5.0f, 18.0f, 4.0f, 0.0f, 0.22f, 0.12f, 0.10f);
}

// Find the first point where a beam enters an axis-aligned obstacle.
bool beamEntryFraction(const BeamSegment& beam, float minX, float maxX,
                       float minY, float maxY, float& entryFraction) {
    const b2Vec2 delta = beam.end - beam.start;
    float entry = 0.0f;
    float exit = 1.0f;

    const auto clipAxis = [&entry, &exit](float start, float direction, float minimum,
                                          float maximum) {
        if (std::abs(direction) < 0.000001f) {
            return start >= minimum && start <= maximum;
        }

        float first = (minimum - start) / direction;
        float second = (maximum - start) / direction;
        if (first > second) {
            std::swap(first, second);
        }
        entry = std::max(entry, first);
        exit = std::min(exit, second);
        return entry <= exit;
    };

    if (!clipAxis(beam.start.x, delta.x, minX, maxX) ||
        !clipAxis(beam.start.y, delta.y, minY, maxY) || exit < 0.0f || entry > 1.0f) {
        return false;
    }

    entryFraction = entry;
    return true;
}

// Plants and the single weed block light at whichever obstacle it reaches first.
bool clipBeamAtObstacles(BeamSegment& beam, const Plant* plants, const Weed& weed,
                         bool* plantInBeam, bool& weedInBeam, int plantCount) {
    const BeamSegment originalBeam = beam;
    const b2Vec2 direction = originalBeam.end - originalBeam.start;
    float closestFraction = 2.0f;
    int closestPlant = -1;
    bool closestIsWeed = false;

    for (int i = 0; i < plantCount; ++i) {
        if (plants[i].health == 0) {
            continue;
        }

        float fraction = 0.0f;
        if (!beamEntryFraction(originalBeam,
                               plants[i].x - kPlantHalfWidth - kBeamHalfWidth,
                               plants[i].x + kPlantHalfWidth + kBeamHalfWidth,
                               kPlantBaseY - kBeamHalfWidth,
                               kPlantBaseY + plants[i].height() + 0.2f + kBeamHalfWidth,
                               fraction)) {
            continue;
        }
        if (fraction < closestFraction) {
            closestFraction = fraction;
            closestPlant = i;
            closestIsWeed = false;
        }
    }

    const b2Vec2 weedCenter = b2Vec2(kWeedRootX, kWeedRootY) +
                              (weed.height() * 0.5f) *
                                      b2Vec2(-std::sin(kWeedAngle), std::cos(kWeedAngle));
    const auto toWeedLocal = [&weedCenter](const b2Vec2& point) {
        const b2Vec2 relative = point - weedCenter;
        const float cosine = std::cos(kWeedAngle);
        const float sine = std::sin(kWeedAngle);
        return b2Vec2(cosine * relative.x + sine * relative.y,
                      -sine * relative.x + cosine * relative.y);
    };
    const BeamSegment localWeedBeam{toWeedLocal(originalBeam.start),
                                    toWeedLocal(originalBeam.end)};
    float weedFraction = 0.0f;
    if (beamEntryFraction(localWeedBeam,
                          -kWeedHalfWidth - kBeamHalfWidth,
                          kWeedHalfWidth + kBeamHalfWidth,
                          -weed.height() * 0.5f - kBeamHalfWidth,
                          weed.height() * 0.5f + kBeamHalfWidth,
                          weedFraction) && weedFraction < closestFraction) {
        closestFraction = weedFraction;
        closestPlant = -1;
        closestIsWeed = true;
    }

    if (closestPlant >= 0 || closestIsWeed) {
        beam.end = originalBeam.start + closestFraction * direction;
        if (closestIsWeed) {
            weedInBeam = true;
        } else {
            plantInBeam[closestPlant] = true;
        }
        return true;
    }

    return false;
}

void drawPlant(const Plant& plant) {
    if (plant.health == 0) {
        return;
    }
    // Keep the stem and leaves healthy-colored while the infected bulb cures from purple to yellow.
    constexpr float kBrownRed = 0.42f;
    constexpr float kBrownGreen = 0.24f;
    constexpr float kBrownBlue = 0.12f;
    constexpr float kLeafRed = 0.16f;
    constexpr float kLeafGreen = 0.58f;
    constexpr float kLeafBlue = 0.20f;
    constexpr float kPurpleRed = 0.58f;
    constexpr float kPurpleGreen = 0.16f;
    constexpr float kPurpleBlue = 0.78f;
    constexpr float kYellowRed = 1.0f;
    constexpr float kYellowGreen = 0.82f;
    constexpr float kYellowBlue = 0.12f;

    const float bulbProgress = plant.infected ? std::clamp(plant.cure, 0.0f, 1.0f) : 1.0f;
    const float bulbRed = kPurpleRed + (kYellowRed - kPurpleRed) * bulbProgress;
    const float bulbGreen = kPurpleGreen + (kYellowGreen - kPurpleGreen) * bulbProgress;
    const float bulbBlue = kPurpleBlue + (kYellowBlue - kPurpleBlue) * bulbProgress;
    const float x = plant.x * kPixelsPerMeter;
    const float baseY = kWindowHeight - kPlantBaseY * kPixelsPerMeter;
    const float height = plant.height() * kPixelsPerMeter;
    const float leafWidth = (18.0f + 18.0f * plant.growth);
    const float stemHeight = std::max(height - 10.0f, 3.0f);
    const float bulbY = baseY - height + 9.0f;

    // Show each remaining health point as a green segment above the plant.
    constexpr float kHealthSegmentWidth = 8.0f;
    constexpr float kHealthSegmentGap = 2.0f;
    const float healthBarWidth = kPlantMaxHealth * kHealthSegmentWidth +
                                 (kPlantMaxHealth - 1) * kHealthSegmentGap;
    const float healthBarY = baseY - height - 12.0f;
    for (int i = 0; i < kPlantMaxHealth; ++i) {
        const float segmentX = x - healthBarWidth * 0.5f + kHealthSegmentWidth * 0.5f +
                               i * (kHealthSegmentWidth + kHealthSegmentGap);
        const bool hasHealth = i < plant.health;
        gfx::drawBox(segmentX, healthBarY, kHealthSegmentWidth, 5.0f, 0.0f,
                     hasHealth ? 0.20f : 0.25f,
                     hasHealth ? 0.78f : 0.25f,
                     hasHealth ? 0.24f : 0.25f);
    }

    gfx::drawBox(x, baseY - stemHeight * 0.5f, 8.0f, stemHeight, 0.0f,
                 kBrownRed, kBrownGreen, kBrownBlue);
    gfx::drawBox(x, baseY - height * 0.52f, leafWidth, 8.0f, 0.45f,
                 kLeafRed, kLeafGreen, kLeafBlue);
    gfx::drawBox(x, baseY - height * 0.72f, leafWidth, 8.0f, -0.45f,
                 kLeafRed, kLeafGreen, kLeafBlue);

    // Three stacked boxes make a compact, tapered bulb with the current health color.
    gfx::drawBox(x, bulbY - 7.0f, 10.0f, 5.0f, 0.0f, bulbRed, bulbGreen, bulbBlue);
    gfx::drawBox(x, bulbY, 20.0f, 10.0f, 0.0f, bulbRed, bulbGreen, bulbBlue);
    gfx::drawBox(x, bulbY + 7.0f, 12.0f, 5.0f, 0.0f, bulbRed, bulbGreen, bulbBlue);
}

// Show the game name, core instructions, and controls before the level starts.
void drawTitleScreen() {
    drawGardenBackdrop();
    gfx::drawBox(400.0f, 300.0f, 730.0f, 500.0f, 0.0f, 0.13f, 0.24f, 0.18f);
    gfx::drawText("SUNSHINE", 280.0f, 115.0f, 5.0f, 1.0f, 0.88f, 0.28f);
    gfx::drawText("A PHYSICS LIGHT-ROUTING PUZZLE", 164.0f, 190.0f, 2.0f,
                  0.86f, 0.94f, 0.84f);
    gfx::drawText("DRAG LENSES TO PLACE THEM ON THE STANDS", 140.0f, 250.0f, 2.0f,
                  0.86f, 0.94f, 0.84f);
    gfx::drawText("CLICK A LENS THEN USE A/D OR ARROWS TO ROTATE", 116.0f, 290.0f, 2.0f,
                  0.86f, 0.94f, 0.84f);
    gfx::drawText("SPACE SWITCHES BETWEEN SUNLIGHT AND UV", 164.0f, 330.0f, 2.0f,
                  0.86f, 0.94f, 0.84f);
    gfx::drawText("GROW EVERY PLANT AND CURE THE INFECTED ONE", 140.0f, 370.0f, 2.0f,
                  0.86f, 0.94f, 0.84f);
    gfx::drawText("AVOID PESTS TO PROTECT YOUR PLANTS", 140.0f, 410.0f, 2.0f,
                  0.86f, 0.94f, 0.84f);
    gfx::drawText("R RESTARTS  |  ESC QUITS", 262.0f, 445.0f, 2.0f,
                  0.86f, 0.94f, 0.84f);
    gfx::drawText("LEFT CLICK TO START", 286.0f, 485.0f, 2.0f, 1.0f, 0.88f, 0.28f);
}

// Keep progression, health, hazards, and the active beam mode visible during play.
void drawHud(const Plant* plants, int curedPlants, int pestCount, bool uvMode) {
    gfx::drawBox(178.0f, 55.0f, 350.0f, 96.0f, 0.0f, 0.10f, 0.16f, 0.13f);
    const float beamRed = uvMode ? 0.70f : 1.0f;
    const float beamGreen = uvMode ? 0.78f : 0.90f;
    const float beamBlue = uvMode ? 1.0f : 0.42f;
    gfx::drawText("CURED: " + std::to_string(curedPlants) + "/2  BEAM: " +
                          (uvMode ? "UV" : "SUN"),
                  16.0f, 18.0f, 1.8f, beamRed, beamGreen, beamBlue);
    gfx::drawText("HEALTH: L " + std::to_string(plants[0].health) + "/3  R " +
                          std::to_string(plants[1].health) + "/3",
                  16.0f, 40.0f, 1.8f, 0.88f, 0.94f, 0.84f);
    gfx::drawText("PESTS: " + std::to_string(pestCount),
                  16.0f, 62.0f, 1.8f, 0.88f, 0.94f, 0.84f);
}

void drawResultOverlay(GameState state, const std::string& reason) {
    gfx::drawBox(400.0f, 300.0f, 650.0f, 190.0f, 0.0f, 0.08f, 0.12f, 0.10f);
    gfx::drawText(state == GameState::Won ? "YOU WIN!" : "GARDEN LOST",
                  state == GameState::Won ? 304.0f : 274.0f, 250.0f, 4.0f,
                  1.0f, 0.88f, 0.28f);
    gfx::drawText(reason, 400.0f - reason.size() * 6.0f, 320.0f, 2.0f,
                  0.90f, 0.94f, 0.88f);
    gfx::drawText("R RESTARTS  |  ESC QUITS", 262.0f, 370.0f, 2.0f,
                  0.90f, 0.94f, 0.88f);
}

}  // namespace

int main() {
    try {
        gfx::GlfwContext glfw;
        glfwWindowHint(GLFW_RESIZABLE, GLFW_FALSE);
        gfx::Window window({.width = kWindowWidth,
                           .height = kWindowHeight,
                           .title = "SUNSHINE | Drag lens; A/D rotate; Space switches sunlight/UV"});
        gfx::initDraw(kWindowWidth, kWindowHeight);

        b2World world(b2Vec2(0.0f, -9.81f));

        // Lift the floor into view so the level has room for both the lower garden and upper stand.
        b2BodyDef groundDef;
        groundDef.position.Set(12.5f, kGroundTop - 0.25f);
        b2Body* ground = world.CreateBody(&groundDef);
        b2PolygonShape groundShape;
        groundShape.SetAsBox(12.5f, 0.25f);
        ground->CreateFixture(&groundShape, 0.0f);

        // A two-part central wall leaves a gap for the elevated, upside-down stand.
        b2BodyDef lowerWallDef;
        lowerWallDef.position.Set(kCentralWallX, kGroundTop + kLowerWallHeight * 0.5f);
        b2Body* lowerWall = world.CreateBody(&lowerWallDef);
        b2PolygonShape lowerWallShape;
        lowerWallShape.SetAsBox(kCentralWallHalfWidth, kLowerWallHeight * 0.5f);
        lowerWall->CreateFixture(&lowerWallShape, 0.0f);

        b2BodyDef upperWallDef;
        const float viewHeight = kWindowHeight / kPixelsPerMeter;
        upperWallDef.position.Set(kCentralWallX,
                                  (kUpperWallBottom + viewHeight) * 0.5f);
        b2Body* upperWall = world.CreateBody(&upperWallDef);
        b2PolygonShape upperWallShape;
        upperWallShape.SetAsBox(kCentralWallHalfWidth,
                                (viewHeight - kUpperWallBottom) * 0.5f);
        upperWall->CreateFixture(&upperWallShape, 0.0f);

        // The lower stand rises from the floor; the upper stand hangs down from the wall.
        const b2Vec2 pedestalAnchors[kPedestalCount] = {
                b2Vec2(3.2f, kGroundTop + 1.63f), b2Vec2(10.4f, 12.4f)};
        Pedestal pedestals[kPedestalCount]{};
        b2PolygonShape pedestalBaseShape;
        pedestalBaseShape.SetAsBox(0.75f, 0.18f);
        b2PolygonShape pedestalStemShape;
        pedestalStemShape.SetAsBox(0.13f, 0.65f);
        for (int i = 0; i < kPedestalCount; ++i) {
            Pedestal& pedestal = pedestals[i];
            pedestal.anchor = pedestalAnchors[i];
            pedestal.inverted = i == 1;

            b2BodyDef baseDef;
            b2BodyDef stemDef;
            const float direction = pedestal.inverted ? 1.0f : -1.0f;
            baseDef.position = pedestal.anchor + b2Vec2(0.0f, direction * 1.45f);
            stemDef.position = pedestal.anchor + b2Vec2(0.0f, direction * 0.65f);
            pedestal.base = world.CreateBody(&baseDef);
            pedestal.base->CreateFixture(&pedestalBaseShape, 0.0f);
            pedestal.stem = world.CreateBody(&stemDef);
            b2FixtureDef stemFixtureDef;
            stemFixtureDef.shape = &pedestalStemShape;
            stemFixtureDef.friction = 0.7f;
            stemFixtureDef.filter.groupIndex = -1;
            pedestal.stem->CreateFixture(&stemFixtureDef);
        }

        // Each lens has independent Box2D joints so either one can be selected and moved.
        b2PolygonShape lensShape;
        lensShape.SetAsBox(kLensHalfWidth, kLensHalfHeight);
        b2FixtureDef lensFixtureDef;
        lensFixtureDef.shape = &lensShape;
        lensFixtureDef.density = 1.0f;
        lensFixtureDef.friction = 0.5f;
        lensFixtureDef.filter.groupIndex = -1;
        const float lensAngles[kLensCount] = {-0.35f, 0.35f};
        Lens lenses[kLensCount]{};
        for (int i = 0; i < kLensCount; ++i) {
            b2BodyDef lensDef;
            lensDef.type = b2_dynamicBody;
            lensDef.position = pedestalAnchors[i];
            lensDef.angle = lensAngles[i];
            lensDef.angularDamping = 1.5f;
            lenses[i].body = world.CreateBody(&lensDef);
            lenses[i].fixture = lenses[i].body->CreateFixture(&lensFixtureDef);
        }

        b2BodyDef jointAnchorDef;
        b2Body* jointAnchor = world.CreateBody(&jointAnchorDef);
        Lens* selectedLens = nullptr;
        Lens* draggedLens = nullptr;

        // Each lens has its own unrestricted pivot, so both stands remain usable.
        auto attachLensToPedestal = [&](Lens& lens, int pedestalIndex) {
            b2RevoluteJointDef jointDef;
            jointDef.Initialize(pedestals[pedestalIndex].stem, lens.body,
                                pedestals[pedestalIndex].anchor);
            jointDef.enableMotor = true;
            jointDef.maxMotorTorque = 20.0f;
            lens.pedestalJoint = static_cast<b2RevoluteJoint*>(world.CreateJoint(&jointDef));
            lens.pedestalIndex = pedestalIndex;
        };
        for (int i = 0; i < kLensCount; ++i) {
            attachLensToPedestal(lenses[i], i);
        }

        // Plant sensors track pest contacts; the routed beam is clipped to their visible bounds.
        Plant plants[kPlantCount] = {
                {kHealthyPlantX, false, 0.0f, 1.0f},
                {kInfectedPlantX, true, 0.0f, 0.0f},
        };
        Weed weed;
        updateWeedCollider(world, weed, maximumWeedHeight(world, weed));
        const float plantCollisionHeight = kPlantMaxHeight + 0.2f;
        const auto createPlantBody = [&](Plant& plant) {
            b2BodyDef plantBodyDef;
            plantBodyDef.type = b2_dynamicBody;
            plantBodyDef.position.Set(plant.x, kPlantBaseY + plantCollisionHeight * 0.5f);
            plantBodyDef.gravityScale = 0.0f;
            plantBodyDef.fixedRotation = true;
            plant.body = world.CreateBody(&plantBodyDef);

            b2PolygonShape plantShape;
            plantShape.SetAsBox(kPlantHalfWidth, plantCollisionHeight * 0.5f);
            b2FixtureDef plantFixtureDef;
            plantFixtureDef.shape = &plantShape;
            plantFixtureDef.density = 1.0f;
            plantFixtureDef.isSensor = true;
            plant.body->CreateFixture(&plantFixtureDef);
        };
        for (Plant& plant : plants) {
            createPlantBody(plant);
        }

        // Spawn pests across the upper-right area, alternating their travel direction.
        std::vector<Pest> pests;
        int pestSpawnIndex = 0;
        const auto spawnPest = [&]() {
            const int spawnSlot = pestSpawnIndex % kMaxPestCount;
            const bool spawnFromLeft = spawnSlot % 2 == 0;
            Pest pest;
            pest.direction = spawnFromLeft ? -1.0f : 1.0f;

            b2BodyDef pestBodyDef;
            pestBodyDef.type = b2_dynamicBody;
            const float spawnX = 18.5f + spawnSlot * (5.0f / (kMaxPestCount - 1));
            pestBodyDef.position.Set(spawnX, kPestSpawnY);
            pestBodyDef.gravityScale = 1.0f;
            pestBodyDef.fixedRotation = true;
            pestBodyDef.linearVelocity.Set(kPestSpeed * pest.direction, 0.0f);
            pest.body = world.CreateBody(&pestBodyDef);

            b2CircleShape pestShape;
            pestShape.m_radius = kPestRadius;
            b2FixtureDef pestFixtureDef;
            pestFixtureDef.shape = &pestShape;
            // Positive density gives Box2D's gravity integration a nonzero mass.
            pestFixtureDef.density = 1.0f;
            // Pests in the same negative group pass through each other.
            pestFixtureDef.filter.groupIndex = -2;
            pest.body->CreateFixture(&pestFixtureDef);
            pests.push_back(pest);
            ++pestSpawnIndex;
        };
        spawnPest();

        GardenContactListener contactListener(plants, pests, lowerWall, upperWall);
        world.SetContactListener(&contactListener);

        glClearColor(0.72f, 0.84f, 0.75f, 1.0f);
        double previousTime = glfwGetTime();
        float accumulator = 0.0f;
        float pestSpawnTimer = 0.0f;
        GameState gameState = GameState::Title;
        std::string terminalReason;
        BeamPath beam;
        int curedPlants = 0;
        bool mouseWasDown = false;
        bool beamModeKeyWasDown = false;
        bool restartKeyWasDown = false;
        bool uvMode = false;

        // Restart restores every mutable object while keeping the static level intact.
        const auto resetGame = [&]() {
            for (Lens& lens : lenses) {
                if (lens.dragJoint) {
                    world.DestroyJoint(lens.dragJoint);
                    lens.dragJoint = nullptr;
                }
                if (lens.pedestalJoint) {
                    world.DestroyJoint(lens.pedestalJoint);
                    lens.pedestalJoint = nullptr;
                }
                lens.pedestalIndex = -1;
            }
            selectedLens = nullptr;
            draggedLens = nullptr;
            for (int i = 0; i < kLensCount; ++i) {
                lenses[i].body->SetTransform(pedestalAnchors[i], lensAngles[i]);
                lenses[i].body->SetLinearVelocity(b2Vec2_zero);
                lenses[i].body->SetAngularVelocity(0.0f);
                attachLensToPedestal(lenses[i], i);
            }

            for (Plant& plant : plants) {
                plant.growth = 0.0f;
                plant.cure = plant.infected ? 0.0f : 1.0f;
                plant.health = kPlantMaxHealth;
                if (!plant.body) {
                    createPlantBody(plant);
                }
            }
            weed.growthMeters = 0.0f;

            for (const Pest& pest : pests) {
                if (pest.body) {
                    world.DestroyBody(pest.body);
                }
            }
            pests.clear();
            pestSpawnIndex = 0;
            updateWeedCollider(world, weed, maximumWeedHeight(world, weed));
            spawnPest();

            pestSpawnTimer = 0.0f;
            accumulator = 0.0f;
            uvMode = false;
            beamModeKeyWasDown = window.isKeyPressed(GLFW_KEY_SPACE);
            beam = BeamPath{};
            curedPlants = 0;
            terminalReason.clear();
            gameState = GameState::Playing;
        };

        // Keep the same final garden frame visible behind the HUD and end-state panel.
        const auto renderGame = [&]() {
            drawGardenBackdrop();
            drawBody(lowerWall, kCentralWallHalfWidth, kLowerWallHeight * 0.5f,
                     0.22f, 0.25f, 0.28f);
            drawBody(upperWall, kCentralWallHalfWidth,
                     (viewHeight - kUpperWallBottom) * 0.5f, 0.22f, 0.25f, 0.28f);
            for (const Pedestal& pedestal : pedestals) {
                drawBody(pedestal.base, 0.75f, 0.18f, 0.48f, 0.34f, 0.20f);
                drawBody(pedestal.stem, 0.13f, 0.65f, 0.48f, 0.34f, 0.20f);
            }
            const float beamRed = uvMode ? 0.76f : 1.0f;
            const float beamGreen = uvMode ? 0.32f : 0.88f;
            for (int i = 0; i < beam.segmentCount; ++i) {
                drawBeamSegment(beam.segments[i], beamRed, beamGreen, 1.0f);
            }
            drawWeed(weed);
            for (const Plant& plant : plants) {
                drawPlant(plant);
            }
            for (const Pest& pest : pests) {
                if (pest.body) {
                    drawPest(pest);
                }
            }
            for (Lens& lens : lenses) {
                const bool lensControlled = &lens == selectedLens &&
                                            (lens.dragJoint || lens.pedestalJoint);
                if (lensControlled) {
                    drawBody(lens.body, kLensHalfWidth + 0.12f, kLensHalfHeight + 0.11f,
                             1.0f, 0.88f, 0.18f);
                }
                drawBody(lens.body, kLensHalfWidth, kLensHalfHeight,
                         lensControlled ? 0.35f : 0.12f,
                         lensControlled ? 0.75f : 0.38f,
                         lensControlled ? 1.0f : 0.88f);
            }
            for (const Pedestal& pedestal : pedestals) {
                gfx::drawBox(pedestal.anchor.x * kPixelsPerMeter,
                             kWindowHeight - pedestal.anchor.y * kPixelsPerMeter,
                             8.0f, 8.0f, 0.0f, 1.0f, 0.82f, 0.25f);
            }
            drawHud(plants, curedPlants, static_cast<int>(pests.size()), uvMode);
            if (gameState == GameState::Won || gameState == GameState::Lost) {
                drawResultOverlay(gameState, terminalReason);
            }
        };
        const auto updateWindowTitle = [&]() {
            if (gameState == GameState::Won) {
                window.setTitle("SUNSHINE | WIN");
            } else if (gameState == GameState::Lost) {
                window.setTitle("SUNSHINE | LOSE: " + terminalReason);
            } else {
                window.setTitle("SUNSHINE | Playing");
            }
        };

        while (!window.shouldClose()) {
            gfx::processInput(window);

            const double now = glfwGetTime();
            const float frameTime = std::min(static_cast<float>(now - previousTime), 0.05f);
            previousTime = now;
            const bool mouseDown = window.isMouseButtonPressed(GLFW_MOUSE_BUTTON_LEFT);
            const bool restartKeyDown = window.isKeyPressed(GLFW_KEY_R);

            if (gameState == GameState::Title) {
                if (mouseDown && !mouseWasDown) {
                    gameState = GameState::Playing;
                    mouseWasDown = true;
                } else {
                    drawTitleScreen();
                    window.setTitle("SUNSHINE | Left click to start");
                    window.swapBuffers();
                    window.pollEvents();
                    mouseWasDown = mouseDown;
                    restartKeyWasDown = restartKeyDown;
                    continue;
                }
            }

            if (restartKeyDown && !restartKeyWasDown) {
                resetGame();
                mouseWasDown = mouseDown;
            }
            restartKeyWasDown = restartKeyDown;

            if (gameState != GameState::Playing) {
                renderGame();
                updateWindowTitle();
                window.swapBuffers();
                window.pollEvents();
                mouseWasDown = mouseDown;
                continue;
            }

            // Space switches the color-coded ray between sunlight and UV modes.
            const bool beamModeKeyDown = window.isKeyPressed(GLFW_KEY_SPACE);
            if (beamModeKeyDown && !beamModeKeyWasDown) {
                uvMode = !uvMode;
            }
            beamModeKeyWasDown = beamModeKeyDown;

            // Refill a vacancy after a short delay without exceeding the population cap.
            if (pests.size() < kMaxPestCount) {
                pestSpawnTimer += frameTime;
                if (pestSpawnTimer >= kPestSpawnInterval) {
                    spawnPest();
                    pestSpawnTimer = 0.0f;
                }
            } else {
                pestSpawnTimer = 0.0f;
            }

            double mouseX = 0.0;
            double mouseY = 0.0;
            window.getCursorPosition(mouseX, mouseY);
            const b2Vec2 cursor = screenToWorld(mouseX, mouseY);

            // A mouse joint selects either lens without bypassing Box2D physics.
            if (mouseDown && !mouseWasDown) {
                for (Lens& lens : lenses) {
                    if (!lens.fixture->TestPoint(cursor)) {
                        continue;
                    }

                    selectedLens = &lens;
                    if (lens.pedestalJoint) {
                        world.DestroyJoint(lens.pedestalJoint);
                        lens.pedestalJoint = nullptr;
                        lens.pedestalIndex = -1;
                    }

                    b2MouseJointDef dragDef;
                    dragDef.bodyA = jointAnchor;
                    dragDef.bodyB = lens.body;
                    dragDef.target = cursor;
                    dragDef.maxForce = 1000.0f * lens.body->GetMass();
                    b2LinearStiffness(dragDef.stiffness, dragDef.damping, 5.0f, 0.7f,
                                      dragDef.bodyA, dragDef.bodyB);
                    lens.dragJoint = static_cast<b2MouseJoint*>(world.CreateJoint(&dragDef));
                    draggedLens = &lens;
                    break;
                }
            }

            if (mouseDown && draggedLens && draggedLens->dragJoint) {
                draggedLens->dragJoint->SetTarget(cursor);
            } else if (!mouseDown && mouseWasDown && draggedLens && draggedLens->dragJoint) {
                Lens* releasedLens = draggedLens;
                world.DestroyJoint(releasedLens->dragJoint);
                releasedLens->dragJoint = nullptr;
                draggedLens = nullptr;

                // Releasing near an empty stand attaches the lens to that rotating pivot.
                for (int i = 0; i < kPedestalCount; ++i) {
                    bool pedestalOccupied = false;
                    for (const Lens& lens : lenses) {
                        pedestalOccupied = pedestalOccupied ||
                                           (&lens != releasedLens && lens.pedestalIndex == i);
                    }
                    if (pedestalOccupied ||
                        (releasedLens->body->GetPosition() - pedestals[i].anchor).Length() >= 1.0f) {
                        continue;
                    }

                    const float angle = releasedLens->body->GetAngle();
                    releasedLens->body->SetTransform(pedestals[i].anchor, angle);
                    releasedLens->body->SetLinearVelocity(b2Vec2_zero);
                    releasedLens->body->SetAngularVelocity(0.0f);
                    attachLensToPedestal(*releasedLens, i);
                    break;
                }
            }
            mouseWasDown = mouseDown;

            for (Lens& lens : lenses) {
                if (lens.pedestalJoint) {
                    lens.pedestalJoint->SetMotorSpeed(0.0f);
                }
            }
            if (selectedLens && selectedLens->pedestalJoint) {
                const bool rotateLeft = window.isKeyPressed(GLFW_KEY_A) ||
                                        window.isKeyPressed(GLFW_KEY_LEFT);
                const bool rotateRight = window.isKeyPressed(GLFW_KEY_D) ||
                                         window.isKeyPressed(GLFW_KEY_RIGHT);
                const float direction = static_cast<float>(rotateLeft) -
                                        static_cast<float>(rotateRight);
                selectedLens->pedestalJoint->SetMotorSpeed(direction * kLensMotorSpeed);
            }

            for (Pest& pest : pests) {
                if (!pest.body) {
                    continue;
                }
                const b2Vec2 position = pest.body->GetPosition();
                const float leftWindowEdge = kPestRadius;
                const float rightWindowEdge = kWindowWidth / kPixelsPerMeter - kPestRadius;
                if ((position.x <= leftWindowEdge && pest.direction < 0.0f) ||
                    (position.x >= rightWindowEdge && pest.direction > 0.0f)) {
                    pest.direction *= -1.0f;
                    b2Vec2 clampedPosition = position;
                    clampedPosition.x = std::clamp(position.x, leftWindowEdge, rightWindowEdge);
                    pest.body->SetTransform(clampedPosition, pest.body->GetAngle());
                }
                const float verticalSpeed = pest.body->GetLinearVelocity().y;
                pest.body->SetLinearVelocity(
                        b2Vec2(kPestSpeed * pest.direction, verticalSpeed));
            }

            accumulator += frameTime;
            while (accumulator >= kStepSeconds) {
                world.Step(kStepSeconds, 8, 3);
                accumulator -= kStepSeconds;
            }

            // Remove depleted plants from pest contacts and beam clipping.
            for (Plant& plant : plants) {
                if (plant.health == 0 && plant.body) {
                    world.DestroyBody(plant.body);
                    plant.body = nullptr;
                }
            }

            // Trace after stepping so reflection follows the lens's latest position and angle.
            beam = traceBeam(world, pedestals[0].anchor, lenses, kLensCount);
            bool plantInBeam[2] = {false, false};
            bool weedInBeam = false;
            for (int i = 0; i < beam.segmentCount; ++i) {
                if (clipBeamAtObstacles(beam.segments[i], plants, weed, plantInBeam,
                                        weedInBeam, kPlantCount)) {
                    beam.hitBodies[i] = nullptr;
                    beam.segmentCount = i + 1;
                    break;
                }
            }

            // Destroy any pest struck along the full chain of light segments.
            for (Pest& pest : pests) {
                if (!pest.body) {
                    continue;
                }
                for (int i = 0; i < beam.segmentCount; ++i) {
                    if (beam.hitBodies[i] == pest.body) {
                        world.DestroyBody(pest.body);
                        pest.body = nullptr;
                        break;
                    }
                }
            }
            std::erase_if(pests, [](const Pest& pest) { return !pest.body; });

            // The single weed grows under sunlight, stopping at its nearest boundary.
            const float maxWeedHeight = maximumWeedHeight(world, weed);
            if (weedInBeam && !uvMode) {
                const float growthRate = (kPlantMaxHeight - kPlantStartingHeight) /
                                         (kPlantGrowthSeconds * 0.3f);
                const float maximumGrowth = std::max(0.0f, maxWeedHeight -
                                                              kWeedStartingHeight);
                weed.growthMeters = std::min(weed.growthMeters + frameTime * growthRate,
                                             maximumGrowth);
            }
            updateWeedCollider(world, weed, maxWeedHeight);

            // Growth advances linearly; destroyed plants no longer grow or cure.
            for (int i = 0; i < kPlantCount; ++i) {
                if (!plantInBeam[i] || plants[i].health == 0) {
                    continue;
                }

                if (uvMode && plants[i].infected) {
                    plants[i].cure = std::min(plants[i].cure + frameTime / kPlantCureSeconds, 1.0f);
                } else if (!uvMode) {
                    plants[i].growth = std::min(plants[i].growth + frameTime / kPlantGrowthSeconds,
                                                1.0f);
                }
            }

            bool gardenDestroyed = true;
            bool allTargetsComplete = true;
            curedPlants = 0;
            for (const Plant& plant : plants) {
                if (plant.health > 0) {
                    gardenDestroyed = false;
                }
                const bool plantCured = plant.health > 0 &&
                                        (!plant.infected || plant.cure >= 1.0f);
                if (plantCured) {
                    ++curedPlants;
                }
                if (!plantCured || plant.growth < 1.0f) {
                    allTargetsComplete = false;
                }
            }

            if (gardenDestroyed) {
                gameState = GameState::Lost;
                terminalReason = "ALL PLANTS DESTROYED";
            } else if (allTargetsComplete) {
                gameState = GameState::Won;
                terminalReason = "EVERY PLANT IS GROWN AND CURED";
            }
            updateWindowTitle();
            renderGame();

            window.swapBuffers();
            window.pollEvents();
        }

        gfx::shutdownDraw();
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}
