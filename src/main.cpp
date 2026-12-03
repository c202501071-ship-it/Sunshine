#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <box2d/box2d.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <string>

#include "core/glfw_context.h"
#include "core/input.h"
#include "core/window.h"
#include "draw.h"

namespace {

constexpr int kWindowWidth = 800;
constexpr int kWindowHeight = 600;
constexpr float kPixelsPerMeter = 32.0f;
constexpr float kStepSeconds = 1.0f / 60.0f;
constexpr float kLensHalfWidth = 0.9f;
constexpr float kLensHalfHeight = 0.16f;
constexpr float kLensMotorSpeed = 0.5f;
constexpr int kLensCount = 2;
constexpr int kPlantCount = 2;
constexpr int kPestCount = 2;
constexpr float kHealthyPlantX = 4.0f;
constexpr float kInfectedPlantX = 21.0f;
constexpr float kPlantBaseY = 0.5f;
constexpr float kPlantStartingHeight = 0.25f;
constexpr float kPlantMaxHeight = 2.5f;
constexpr float kPlantGrowthSeconds = 12.0f;
constexpr float kPlantCureSeconds = 6.0f;
constexpr float kPlantHalfWidth = 0.75f;
constexpr float kBeamHalfWidth = 0.05f;
constexpr int kPlantMaxHealth = 3;
constexpr float kPestSpeed = 2.0f;
constexpr float kPestY = 0.68f;
constexpr float kPestRadius = 0.18f;
constexpr float kPestMinX = 0.8f;
constexpr float kPestMaxX = 24.2f;
constexpr float kWeedX = 16.75f;
constexpr float kWeedHalfWidth = 0.25f;
constexpr float kWeedStartingHeight = 0.45f;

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

    float height() const {
        return kWeedStartingHeight + growthMeters;
    }
};

struct Pest {
    b2Body* body = nullptr;
    float direction = 1.0f;
};

class GardenContactListener final : public b2ContactListener {
public:
    GardenContactListener(Plant* plants, const Pest* pests)
        : plants_(plants), pests_(pests) {}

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

private:
    bool isPest(const b2Body* body) const {
        for (int i = 0; i < kPestCount; ++i) {
            if (body == pests_[i].body) {
                return true;
            }
        }
        return false;
    }

    Plant* plants_;
    const Pest* pests_;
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
    b2Vec2 rayStart(0.0f, kWindowHeight / kPixelsPerMeter);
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

void drawBeamSegment(const BeamSegment& beam, float r, float g, float b) {
    const b2Vec2 delta = beam.end - beam.start;
    const b2Vec2 center = 0.5f * (beam.start + beam.end);
    gfx::drawBox(center.x * kPixelsPerMeter,
                 kWindowHeight - center.y * kPixelsPerMeter,
                 delta.Length() * kPixelsPerMeter, 3.0f,
                 -std::atan2(delta.y, delta.x), r, g, b);
}

void drawWeed(const Weed& weed) {
    const float x = kWeedX * kPixelsPerMeter;
    const float groundY = kWindowHeight - kPlantBaseY * kPixelsPerMeter;
    const float height = weed.height() * kPixelsPerMeter;
    gfx::drawBox(x, groundY - height * 0.5f, 4.0f, height, 0.0f,
                 0.22f, 0.42f, 0.12f);
    gfx::drawBox(x - 5.0f, groundY - height * 0.58f, 11.0f, 4.0f, 0.45f,
                 0.18f, 0.55f, 0.12f);
    gfx::drawBox(x + 5.0f, groundY - height * 0.78f, 11.0f, 4.0f, -0.45f,
                 0.18f, 0.55f, 0.12f);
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

    float weedFraction = 0.0f;
    if (beamEntryFraction(originalBeam,
                          kWeedX - kWeedHalfWidth - kBeamHalfWidth,
                          kWeedX + kWeedHalfWidth + kBeamHalfWidth,
                          kPlantBaseY - kBeamHalfWidth,
                          kPlantBaseY + weed.height() + kBeamHalfWidth,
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

        // The ground and pedestal are static fixtures that give the lens a physical place to rest.
        b2BodyDef groundDef;
        groundDef.position.Set(12.5f, 0.25f);
        b2Body* ground = world.CreateBody(&groundDef);
        b2PolygonShape groundShape;
        groundShape.SetAsBox(12.5f, 0.25f);
        ground->CreateFixture(&groundShape, 0.0f);

        // The pedestal's wide foot and upright stem meet directly below the lens pivot.
        const b2Vec2 pedestalAnchor(12.5f, 2.13f);
        b2BodyDef pedestalBaseDef;
        pedestalBaseDef.position.Set(12.5f, 0.68f);
        b2Body* pedestalBase = world.CreateBody(&pedestalBaseDef);
        b2PolygonShape pedestalBaseShape;
        pedestalBaseShape.SetAsBox(0.75f, 0.18f);
        pedestalBase->CreateFixture(&pedestalBaseShape, 0.0f);

        b2BodyDef pedestalStemDef;
        pedestalStemDef.position.Set(12.5f, 1.48f);
        b2Body* pedestalStem = world.CreateBody(&pedestalStemDef);
        b2PolygonShape pedestalStemShape;
        pedestalStemShape.SetAsBox(0.13f, 0.65f);
        b2FixtureDef pedestalStemFixtureDef;
        pedestalStemFixtureDef.shape = &pedestalStemShape;
        pedestalStemFixtureDef.friction = 0.7f;
        pedestalStemFixtureDef.filter.groupIndex = -1;
        pedestalStem->CreateFixture(&pedestalStemFixtureDef);

        // Each lens has independent Box2D joints so either one can be selected and moved.
        b2PolygonShape lensShape;
        lensShape.SetAsBox(kLensHalfWidth, kLensHalfHeight);
        b2FixtureDef lensFixtureDef;
        lensFixtureDef.shape = &lensShape;
        lensFixtureDef.density = 1.0f;
        lensFixtureDef.friction = 0.5f;
        lensFixtureDef.filter.groupIndex = -1;
        const b2Vec2 lensStarts[kLensCount] = {b2Vec2(5.0f, 3.0f), b2Vec2(8.0f, 4.0f)};
        Lens lenses[kLensCount]{};
        for (int i = 0; i < kLensCount; ++i) {
            b2BodyDef lensDef;
            lensDef.type = b2_dynamicBody;
            lensDef.position = lensStarts[i];
            lensDef.angularDamping = 1.5f;
            lenses[i].body = world.CreateBody(&lensDef);
            lenses[i].fixture = lenses[i].body->CreateFixture(&lensFixtureDef);
        }

        b2BodyDef jointAnchorDef;
        b2Body* jointAnchor = world.CreateBody(&jointAnchorDef);
        Lens* selectedLens = nullptr;
        Lens* draggedLens = nullptr;

        // The stem anchors the lens at its tip; with no joint limits it can rotate continuously.
        auto attachLensToPedestal = [&](Lens& lens) {
            b2RevoluteJointDef jointDef;
            jointDef.Initialize(pedestalStem, lens.body, pedestalAnchor);
            jointDef.enableMotor = true;
            jointDef.maxMotorTorque = 20.0f;
            lens.pedestalJoint = static_cast<b2RevoluteJoint*>(world.CreateJoint(&jointDef));
        };

        // Plant sensors track pest contacts; the routed beam is clipped to their visible bounds.
        Plant plants[kPlantCount] = {
                {kHealthyPlantX, false, 0.0f, 1.0f},
                {kInfectedPlantX, true, 0.0f, 0.0f},
        };
        Weed weed;
        const float plantCollisionHeight = kPlantMaxHeight + 0.2f;
        for (Plant& plant : plants) {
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
        }

        // Kinematic pests patrol the garden without falling under gravity.
        Pest pests[kPestCount] = {{nullptr, 1.0f}, {nullptr, -1.0f}};
        for (int i = 0; i < kPestCount; ++i) {
            b2BodyDef pestBodyDef;
            pestBodyDef.type = b2_kinematicBody;
            pestBodyDef.position.Set(i == 0 ? 1.0f : 24.0f, kPestY);
            pestBodyDef.linearVelocity.Set(kPestSpeed * pests[i].direction, 0.0f);
            pests[i].body = world.CreateBody(&pestBodyDef);

            b2CircleShape pestShape;
            pestShape.m_radius = kPestRadius;
            b2FixtureDef pestFixtureDef;
            pestFixtureDef.shape = &pestShape;
            pests[i].body->CreateFixture(&pestFixtureDef);
        }

        GardenContactListener contactListener(plants, pests);
        world.SetContactListener(&contactListener);

        glClearColor(0.72f, 0.84f, 0.75f, 1.0f);
        double previousTime = glfwGetTime();
        float accumulator = 0.0f;
        bool mouseWasDown = false;
        bool beamModeKeyWasDown = false;
        bool uvMode = false;

        while (!window.shouldClose()) {
            gfx::processInput(window);

            // Space switches the color-coded ray between sunlight and UV modes.
            const bool beamModeKeyDown = window.isKeyPressed(GLFW_KEY_SPACE);
            if (beamModeKeyDown && !beamModeKeyWasDown) {
                uvMode = !uvMode;
            }
            beamModeKeyWasDown = beamModeKeyDown;

            const double now = glfwGetTime();
            const float frameTime = std::min(static_cast<float>(now - previousTime), 0.05f);
            previousTime = now;

            double mouseX = 0.0;
            double mouseY = 0.0;
            window.getCursorPosition(mouseX, mouseY);
            const b2Vec2 cursor = screenToWorld(mouseX, mouseY);
            const bool mouseDown = window.isMouseButtonPressed(GLFW_MOUSE_BUTTON_LEFT);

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

                bool pedestalOccupied = false;
                for (const Lens& lens : lenses) {
                    pedestalOccupied = pedestalOccupied ||
                                       (&lens != releasedLens && lens.pedestalJoint);
                }

                // Releasing near an empty stand fixes the lens at its rotating pivot.
                if (!pedestalOccupied &&
                    (releasedLens->body->GetPosition() - pedestalAnchor).Length() < 1.0f) {
                    const float angle = releasedLens->body->GetAngle();
                    releasedLens->body->SetTransform(pedestalAnchor, angle);
                    releasedLens->body->SetLinearVelocity(b2Vec2_zero);
                    releasedLens->body->SetAngularVelocity(0.0f);
                    attachLensToPedestal(*releasedLens);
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
                const float x = pest.body->GetPosition().x;
                if ((x <= kPestMinX && pest.direction < 0.0f) ||
                    (x >= kPestMaxX && pest.direction > 0.0f)) {
                    pest.direction *= -1.0f;
                    pest.body->SetLinearVelocity(
                            b2Vec2(kPestSpeed * pest.direction, 0.0f));
                }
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
            BeamPath beam = traceBeam(world, pedestalAnchor, lenses, kLensCount);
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

            // The single weed grows linearly under sunlight and blocks either beam mode.
            if (weedInBeam && !uvMode) {
                weed.growthMeters += frameTime *
                                    (kPlantMaxHeight - kPlantStartingHeight) /
                                    kPlantGrowthSeconds;
            }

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
            int healthyPlants = 0;
            for (const Plant& plant : plants) {
                if (plant.health > 0) {
                    gardenDestroyed = false;
                }
                if (plant.health > 0 && (!plant.infected || plant.cure >= 1.0f)) {
                    ++healthyPlants;
                }
            }
            std::string title =
                    "SUNSHINE | Drag either lens; A/D rotate mounted lens; Space: sun/UV | L " +
                    std::to_string(static_cast<int>(plants[0].growth * 100.0f)) + "% R " +
                    std::to_string(static_cast<int>(plants[1].growth * 100.0f)) +
                    "% | Healthy " + std::to_string(healthyPlants) + "/2 | UV " +
                    std::to_string(static_cast<int>(plants[1].cure * 100.0f)) + "% | HP " +
                    std::to_string(plants[0].health) + "/" +
                    std::to_string(plants[1].health) + " | Pests ";
            int livingPestCount = 0;
            for (const Pest& pest : pests) {
                livingPestCount += pest.body != nullptr;
            }
            title += std::to_string(livingPestCount);
            if (gardenDestroyed) {
                title += " | LOSE: garden destroyed";
            }
            window.setTitle(title);

            glClearColor(0.72f, 0.84f, 0.75f, 1.0f);
            glClear(GL_COLOR_BUFFER_BIT);
            drawBody(ground, 12.5f, 0.25f, 0.35f, 0.48f, 0.30f);
            drawBody(pedestalBase, 0.75f, 0.18f, 0.48f, 0.34f, 0.20f);
            drawBody(pedestalStem, 0.13f, 0.65f, 0.48f, 0.34f, 0.20f);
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
            // Highlight only the selected lens while it is being dragged or mounted.
            for (Lens& lens : lenses) {
                const bool lensControlled = &lens == selectedLens &&
                                            (lens.dragJoint || lens.pedestalJoint);
                if (lensControlled) {
                    drawBody(lens.body, kLensHalfWidth + 0.12f, kLensHalfHeight + 0.11f,
                             1.0f, 0.88f, 0.18f);
                }
                drawBody(lens.body, kLensHalfWidth, kLensHalfHeight,
                         lensControlled ? 1.0f : 0.25f,
                         lensControlled ? 0.75f : 0.8f, 0.95f);
            }
            gfx::drawBox(pedestalAnchor.x * kPixelsPerMeter,
                         kWindowHeight - pedestalAnchor.y * kPixelsPerMeter,
                         8.0f, 8.0f, 0.0f, 1.0f, 0.82f, 0.25f);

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
