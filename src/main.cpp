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
#include "game/beam.h"
#include "game/game_types.h"
#include "game/level.h"
#include "render/garden_renderer.h"

namespace {

using namespace game;
using namespace game::render;

class GardenContactListener final : public b2ContactListener {
public:
    GardenContactListener(std::vector<Plant>& plants, std::vector<Pest>& pests,
                          const b2Body* lowerWall, const b2Body* upperWall)
        : plants_(&plants), pests_(&pests), lowerWall_(lowerWall), upperWall_(upperWall) {}

    void BeginContact(b2Contact* contact) override {
        const b2Body* bodyA = contact->GetFixtureA()->GetBody();
        const b2Body* bodyB = contact->GetFixtureB()->GetBody();

        for (Plant& plant : *plants_) {
            const bool plantAndPest =
                    (bodyA == plant.body && isPest(bodyB)) ||
                    (bodyB == plant.body && isPest(bodyA));
            if (plantAndPest && plant.health > 0) {
                --plant.health;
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

    void setWalls(const b2Body* lowerWall, const b2Body* upperWall) {
        lowerWall_ = lowerWall;
        upperWall_ = upperWall;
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

    std::vector<Plant>* plants_;
    std::vector<Pest>* pests_;
    const b2Body* lowerWall_;
    const b2Body* upperWall_;
};

b2Vec2 screenToWorld(double x, double y) {
    return b2Vec2(static_cast<float>(x) / kPixelsPerMeter,
                  (kWindowHeight - static_cast<float>(y)) / kPixelsPerMeter);
}


// Find how far the weed can extend before hitting a fixture or the window edge.
float maximumWeedHeight(const b2World& world, const Weed& weed) {
    const b2Vec2 root = weed.root;
    const b2Vec2 growthAxis(-std::sin(weed.angle), std::cos(weed.angle));
    const b2Vec2 sideAxis(std::cos(weed.angle), std::sin(weed.angle));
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
    weedTransform.Set(root + tipHalfLength * growthAxis, weed.angle);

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

    const b2Vec2 growthAxis(-std::sin(weed.angle), std::cos(weed.angle));
    const b2Vec2 center = weed.root + (height * 0.5f) * growthAxis;
    if (!weed.body) {
        b2BodyDef bodyDef;
        bodyDef.position = center;
        bodyDef.angle = weed.angle;
        weed.body = world.CreateBody(&bodyDef);
    } else {
        weed.body->SetTransform(center, weed.angle);
        weed.body->DestroyFixture(weed.fixture);
    }

    b2PolygonShape shape;
    shape.SetAsBox(kWeedHalfWidth, height * 0.5f);
    weed.fixture = weed.body->CreateFixture(&shape, 0.0f);
    weed.colliderHeight = height;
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

        const std::vector<LevelDefinition>& levels = levelDefinitions();
        std::size_t activeLevelIndex = 0;
        const LevelDefinition* activeLevel = &levels[activeLevelIndex];
        b2World world(b2Vec2(0.0f, -9.81f));
        b2Body* lowerWall = nullptr;
        b2Body* upperWall = nullptr;
        b2Body* jointAnchor = nullptr;
        std::vector<Pedestal> pedestals;
        std::vector<Lens> lenses;
        std::vector<Plant> plants;
        std::vector<Pest> pests;
        Weed weed;
        Lens* selectedLens = nullptr;
        Lens* draggedLens = nullptr;
        GardenContactListener contactListener(plants, pests, nullptr, nullptr);
        double previousTime = glfwGetTime();
        float accumulator = 0.0f;
        float pestSpawnTimer = 0.0f;
        GameState gameState = GameState::Title;
        std::string terminalReason;
        BeamPath beam;
        int curedPlants = 0;
        int pestSpawnIndex = 0;
        bool mouseWasDown = false;
        bool beamModeKeyWasDown = false;
        bool restartKeyWasDown = false;
        bool nextLevelKeyWasDown = false;
        bool uvMode = false;

        auto attachLensToPedestal = [&](Lens& lens, int pedestalIndex) {
            if (pedestalIndex < 0 || static_cast<std::size_t>(pedestalIndex) >= pedestals.size()) {
                return;
            }
            b2RevoluteJointDef jointDef;
            jointDef.Initialize(pedestals[pedestalIndex].stem, lens.body,
                                pedestals[pedestalIndex].anchor);
            jointDef.enableMotor = true;
            jointDef.maxMotorTorque = 20.0f;
            lens.pedestalJoint = static_cast<b2RevoluteJoint*>(world.CreateJoint(&jointDef));
            lens.pedestalIndex = pedestalIndex;
        };
        const auto createPlantBody = [&](Plant& plant) {
            const float collisionHeight = kPlantMaxHeight + 0.2f;
            b2BodyDef bodyDef;
            bodyDef.type = b2_dynamicBody;
            bodyDef.position.Set(plant.x, plant.baseY + collisionHeight * 0.5f);
            bodyDef.gravityScale = 0.0f;
            bodyDef.fixedRotation = true;
            plant.body = world.CreateBody(&bodyDef);

            b2PolygonShape shape;
            shape.SetAsBox(kPlantHalfWidth, collisionHeight * 0.5f);
            b2FixtureDef fixtureDef;
            fixtureDef.shape = &shape;
            fixtureDef.density = 1.0f;
            fixtureDef.isSensor = true;
            plant.body->CreateFixture(&fixtureDef);
        };
        const auto spawnPest = [&]() {
            const int spawnSlot = pestSpawnIndex % kMaxPestCount;
            Pest pest;
            pest.direction = (spawnSlot % 2 == 0) ? -1.0f : 1.0f;

            b2BodyDef bodyDef;
            bodyDef.type = b2_dynamicBody;
            bodyDef.position.Set(18.5f + spawnSlot * (5.0f / (kMaxPestCount - 1)),
                                 kWindowHeight / kPixelsPerMeter - 0.3f);
            bodyDef.gravityScale = 1.0f;
            bodyDef.fixedRotation = true;
            bodyDef.linearVelocity.Set(kPestSpeed * pest.direction, 0.0f);
            pest.body = world.CreateBody(&bodyDef);

            b2CircleShape shape;
            shape.m_radius = kPestRadius;
            b2FixtureDef fixtureDef;
            fixtureDef.shape = &shape;
            fixtureDef.density = 1.0f;
            fixtureDef.filter.groupIndex = -2;
            pest.body->CreateFixture(&fixtureDef);
            pests.push_back(pest);
            ++pestSpawnIndex;
        };
        const auto loadLevel = [&](std::size_t levelIndex) {
            // Destroy the previous scene so restart and progression share a clean reset path.
            world.SetContactListener(nullptr);
            for (b2Body* body = world.GetBodyList(); body;) {
                b2Body* next = body->GetNext();
                world.DestroyBody(body);
                body = next;
            }

            activeLevelIndex = levelIndex;
            activeLevel = &levels[activeLevelIndex];
            selectedLens = nullptr;
            draggedLens = nullptr;
            pedestals.clear();
            lenses.clear();
            plants.clear();
            pests.clear();
            pestSpawnIndex = 0;

            // Build the floor and split wall from this level's geometry data.
            b2BodyDef groundDef;
            groundDef.position.Set(12.5f, activeLevel->groundTop - 0.25f);
            b2Body* ground = world.CreateBody(&groundDef);
            b2PolygonShape groundShape;
            groundShape.SetAsBox(12.5f, 0.25f);
            ground->CreateFixture(&groundShape, 0.0f);

            b2BodyDef lowerWallDef;
            lowerWallDef.position.Set(activeLevel->centralWallX,
                                      activeLevel->groundTop +
                                              activeLevel->lowerWallHeight * 0.5f);
            lowerWall = world.CreateBody(&lowerWallDef);
            b2PolygonShape lowerWallShape;
            lowerWallShape.SetAsBox(activeLevel->centralWallHalfWidth,
                                    activeLevel->lowerWallHeight * 0.5f);
            lowerWall->CreateFixture(&lowerWallShape, 0.0f);

            const float viewHeight = kWindowHeight / kPixelsPerMeter;
            b2BodyDef upperWallDef;
            upperWallDef.position.Set(activeLevel->centralWallX,
                                      (activeLevel->upperWallBottom + viewHeight) * 0.5f);
            upperWall = world.CreateBody(&upperWallDef);
            b2PolygonShape upperWallShape;
            upperWallShape.SetAsBox(activeLevel->centralWallHalfWidth,
                                    (viewHeight - activeLevel->upperWallBottom) * 0.5f);
            upperWall->CreateFixture(&upperWallShape, 0.0f);

            // Construct each stand with its level-specific orientation and anchor.
            b2PolygonShape pedestalBaseShape;
            pedestalBaseShape.SetAsBox(0.75f, 0.18f);
            b2PolygonShape pedestalStemShape;
            pedestalStemShape.SetAsBox(0.13f, 0.65f);
            for (const PedestalDefinition& definition : activeLevel->pedestals) {
                Pedestal pedestal;
                pedestal.anchor = definition.anchor;
                pedestal.inverted = definition.inverted;
                const float direction = pedestal.inverted ? 1.0f : -1.0f;

                b2BodyDef baseDef;
                baseDef.position = pedestal.anchor + b2Vec2(0.0f, direction * 1.45f);
                pedestal.base = world.CreateBody(&baseDef);
                pedestal.base->CreateFixture(&pedestalBaseShape, 0.0f);
                b2BodyDef stemDef;
                stemDef.position = pedestal.anchor + b2Vec2(0.0f, direction * 0.65f);
                pedestal.stem = world.CreateBody(&stemDef);
                b2FixtureDef stemFixtureDef;
                stemFixtureDef.shape = &pedestalStemShape;
                stemFixtureDef.friction = 0.7f;
                stemFixtureDef.filter.groupIndex = -1;
                pedestal.stem->CreateFixture(&stemFixtureDef);
                pedestals.push_back(pedestal);
            }

            b2PolygonShape lensShape;
            lensShape.SetAsBox(kLensHalfWidth, kLensHalfHeight);
            b2FixtureDef lensFixtureDef;
            lensFixtureDef.shape = &lensShape;
            lensFixtureDef.density = 1.0f;
            lensFixtureDef.friction = 0.5f;
            lensFixtureDef.filter.groupIndex = -1;
            for (const LensDefinition& definition : activeLevel->lenses) {
                Lens lens;
                b2BodyDef lensDef;
                lensDef.type = b2_dynamicBody;
                lensDef.position = definition.position;
                lensDef.angle = definition.angle;
                lensDef.angularDamping = 1.5f;
                lens.body = world.CreateBody(&lensDef);
                lens.fixture = lens.body->CreateFixture(&lensFixtureDef);
                lens.pedestalIndex = definition.pedestalIndex;
                lenses.push_back(lens);
            }

            b2BodyDef jointAnchorDef;
            jointAnchor = world.CreateBody(&jointAnchorDef);
            for (Lens& lens : lenses) {
                attachLensToPedestal(lens, lens.pedestalIndex);
            }

            // Plant sensors and the weed collider are rebuilt alongside the visible entities.
            for (const PlantDefinition& definition : activeLevel->plants) {
                Plant plant;
                plant.x = definition.x;
                plant.baseY = activeLevel->groundTop;
                plant.infected = definition.infected;
                plant.cure = definition.infected ? 0.0f : 1.0f;
                plants.push_back(plant);
                createPlantBody(plants.back());
            }

            weed = Weed{};
            weed.root = activeLevel->weedRoot;
            weed.angle = activeLevel->weedAngle;
            updateWeedCollider(world, weed, maximumWeedHeight(world, weed));
            // Start with one bug; the gameplay timer replenishes the level's bounded population.
            spawnPest();
            contactListener.setWalls(lowerWall, upperWall);
            world.SetContactListener(&contactListener);
            accumulator = 0.0f;
            pestSpawnTimer = 0.0f;
            uvMode = false;
            beamModeKeyWasDown = window.isKeyPressed(GLFW_KEY_SPACE);
            beam = BeamPath{};
            curedPlants = 0;
            terminalReason.clear();
        };
        loadLevel(activeLevelIndex);

        // Restart rebuilds the active definition so no mutable state leaks into a new run.
        const auto resetGame = [&]() {
            loadLevel(activeLevelIndex);
            gameState = GameState::Playing;
        };

        const auto renderGame = [&]() {
            drawGardenScene(*activeLevel, lowerWall, upperWall, pedestals, lenses, plants,
                            pests, weed, beam, selectedLens, gameState, terminalReason,
                            curedPlants, uvMode, activeLevelIndex, levels.size());
        };
        const auto updateWindowTitle = [&]() {
            const std::string levelTitle = "SUNSHINE | " + activeLevel->name;
            if (gameState == GameState::Won) {
                window.setTitle(levelTitle + " | WIN");
            } else if (gameState == GameState::Lost) {
                window.setTitle(levelTitle + " | LOSE: " + terminalReason);
            } else {
                window.setTitle(levelTitle + " | Playing");
            }
        };

        while (!window.shouldClose()) {
            gfx::processInput(window);

            const double now = glfwGetTime();
            const float frameTime = std::min(static_cast<float>(now - previousTime), 0.05f);
            previousTime = now;
            const bool mouseDown = window.isMouseButtonPressed(GLFW_MOUSE_BUTTON_LEFT);
            const bool restartKeyDown = window.isKeyPressed(GLFW_KEY_R);
            const bool nextLevelKeyDown = window.isKeyPressed(GLFW_KEY_N);

            if (gameState == GameState::Title) {
                if (mouseDown && !mouseWasDown) {
                    gameState = GameState::Playing;
                    mouseWasDown = true;
                } else {
                    drawTitleScreen(activeLevel->groundTop, activeLevel->name,
                                    activeLevelIndex, levels.size());
                    window.setTitle("SUNSHINE | " + activeLevel->name + " | Left click to start");
                    window.swapBuffers();
                    window.pollEvents();
                    mouseWasDown = mouseDown;
                    restartKeyWasDown = restartKeyDown;
                    nextLevelKeyWasDown = nextLevelKeyDown;
                    continue;
                }
            }

            if (restartKeyDown && !restartKeyWasDown) {
                resetGame();
                mouseWasDown = mouseDown;
            }
            restartKeyWasDown = restartKeyDown;

            if (gameState == GameState::Won && nextLevelKeyDown && !nextLevelKeyWasDown &&
                activeLevelIndex + 1 < levels.size()) {
                loadLevel(activeLevelIndex + 1);
                gameState = GameState::Title;
                mouseWasDown = mouseDown;
            }
            nextLevelKeyWasDown = nextLevelKeyDown;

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
                for (std::size_t i = 0; i < pedestals.size(); ++i) {
                    bool pedestalOccupied = false;
                    for (const Lens& lens : lenses) {
                        pedestalOccupied = pedestalOccupied ||
                                           (&lens != releasedLens &&
                                            lens.pedestalIndex == static_cast<int>(i));
                    }
                    if (pedestalOccupied ||
                        (releasedLens->body->GetPosition() - pedestals[i].anchor).Length() >= 1.0f) {
                        continue;
                    }

                    const float angle = releasedLens->body->GetAngle();
                    releasedLens->body->SetTransform(pedestals[i].anchor, angle);
                    releasedLens->body->SetLinearVelocity(b2Vec2_zero);
                    releasedLens->body->SetAngularVelocity(0.0f);
                    attachLensToPedestal(*releasedLens, static_cast<int>(i));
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
            if (activeLevel->sunlightTargetPedestal >= 0 &&
                static_cast<std::size_t>(activeLevel->sunlightTargetPedestal) <
                        pedestals.size()) {
                beam = traceBeam(world,
                                 pedestals[activeLevel->sunlightTargetPedestal].anchor,
                                 lenses);
            } else {
                beam = BeamPath{};
            }
            std::vector<unsigned char> plantInBeam(plants.size(), 0);
            bool weedInBeam = false;
            for (std::size_t i = 0; i < beam.segments.size(); ++i) {
                if (clipBeamAtObstacles(beam.segments[i], plants, weed, plantInBeam,
                                        weedInBeam)) {
                    beam.hitBodies[i] = nullptr;
                    beam.segments.resize(i + 1);
                    beam.hitBodies.resize(i + 1);
                    break;
                }
            }

            // Destroy any pest struck along the full chain of light segments.
            for (Pest& pest : pests) {
                if (!pest.body) {
                    continue;
                }
                for (std::size_t i = 0; i < beam.hitBodies.size(); ++i) {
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
            for (std::size_t i = 0; i < plants.size(); ++i) {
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
                terminalReason = activeLevelIndex + 1 == levels.size()
                                         ? "CAMPAIGN COMPLETE"
                                         : "EVERY PLANT IS GROWN AND CURED";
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
