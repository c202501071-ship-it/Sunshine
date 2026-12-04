#include <box2d/box2d.h>
#include <box2d/b2_distance.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "core/application.h"
#include "core/object_manager.h"
#include "core/scene_manager.h"
#include "core/window.h"
#include "draw.h"
#include "game/beam.h"
#include "game/garden_game.h"
#include "game/game_types.h"
#include "game/level.h"
#include "game/garden_systems.h"
#include "game/title_scene.h"
#include "render/garden_renderer.h"

namespace game {
namespace {

struct GardenSession;
b2Vec2 screenToWorld(double x, double y);

class GardenScene final : public gfx::Scene {
public:
    explicit GardenScene(std::shared_ptr<GardenSession> session)
        : session_(std::move(session)) {}

    void onEnter() override;
    void update(float deltaTime) override;
    void render() override;
    void onExit() override;

private:
    std::shared_ptr<GardenSession> session_;
};

class GardenContactListener final : public b2ContactListener {
public:
    GardenContactListener(gfx::ObjectManager<Plant>& plants,
                          gfx::ObjectManager<Pest>& pests,
                          const std::vector<const b2Body*>& pestBarriers,
                          gfx::AudioManager& audio)
        : plants_(&plants), pests_(&pests), pestBarriers_(&pestBarriers), audio_(audio) {}

    void BeginContact(b2Contact* contact) override {
        const b2Body* bodyA = contact->GetFixtureA()->GetBody();
        const b2Body* bodyB = contact->GetFixtureB()->GetBody();

        for (Plant& plant : *plants_) {
            const bool plantAndPest =
                    (bodyA == plant.body && isPest(bodyB)) ||
                    (bodyB == plant.body && isPest(bodyA));
            if (plantAndPest && plant.health > 0) {
                --plant.health;
                audio_.play(gfx::SoundCue::PlantDamaged);
                return;
            }
        }
    }

    void PreSolve(b2Contact* contact, const b2Manifold*) override {
        const b2Body* bodyA = contact->GetFixtureA()->GetBody();
        const b2Body* bodyB = contact->GetFixtureB()->GetBody();
        if (!isBarrier(bodyA) && !isBarrier(bodyB)) {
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

        // Turn away when a pest meets a vertical face of terrain or the weed.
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

    bool isBarrier(const b2Body* body) const {
        return std::find(pestBarriers_->begin(), pestBarriers_->end(), body) !=
               pestBarriers_->end();
    }

    gfx::ObjectManager<Plant>* plants_;
    gfx::ObjectManager<Pest>* pests_;
    const std::vector<const b2Body*>* pestBarriers_;
    gfx::AudioManager& audio_;
};

// The active scene keeps this session alive with its Box2D world and entity collections.
struct GardenSession {
    GardenSession(gfx::Window& gameWindow, gfx::AudioManager& gameAudio,
                  const std::vector<LevelDefinition>& levelList)
        : window(gameWindow), audio(gameAudio), levels(levelList), activeLevel(&levels.front()),
          world(b2Vec2(0.0f, -9.81f)), contactListener(plants, pests, pestBarriers, audio) {}

    gfx::Window& window;
    gfx::AudioManager& audio;
    const std::vector<LevelDefinition>& levels;
    std::size_t activeLevelIndex = 0;
    const LevelDefinition* activeLevel;
    b2World world;
    b2Body* lowerWall = nullptr;
    b2Body* upperWall = nullptr;
    b2Body* jointAnchor = nullptr;
    gfx::ObjectManager<Pedestal> pedestals;
    gfx::ObjectManager<Lens> lenses;
    std::vector<b2Body*> terrainBodies;
    std::vector<const b2Body*> pestBarriers;
    gfx::ObjectManager<Plant> plants;
    gfx::ObjectManager<Pest> pests;
    gfx::ObjectManager<Weed> weeds;
    gfx::ObjectManager<MovingCloud> clouds;
    Lens* selectedLens = nullptr;
    Lens* draggedLens = nullptr;
    GardenContactListener contactListener;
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
    float rotationCueTimer = 0.0f;

    void stopProgressSounds() {
        audio.stopLoops();
    }

    void attachLensToPedestal(Lens& lens, int pedestalIndex) {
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
    }

    void createPlantBody(Plant& plant) {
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
    }

    void spawnPest() {
        const int spawnSlot = pestSpawnIndex % kMaxPestCount;
        Pest pest;
        pest.direction = (spawnSlot % 2 == 0) ? -1.0f : 1.0f;

        b2BodyDef bodyDef;
        bodyDef.type = b2_dynamicBody;
        const float spawnRange = activeLevel->pestSpawnMaxX - activeLevel->pestSpawnMinX;
        bodyDef.position.Set(activeLevel->pestSpawnMinX +
                                     spawnSlot * (spawnRange / (kMaxPestCount - 1)),
                             activeLevel->pestSpawnY);
        bodyDef.gravityScale = 1.0f;
        bodyDef.fixedRotation = true;
        bodyDef.linearVelocity.Set(kPestSpeed * pest.direction, 0.0f);
        pest.body = world.CreateBody(&bodyDef);

        b2CircleShape shape;
        shape.m_radius = kPestRadius;
        b2FixtureDef fixtureDef;
        fixtureDef.shape = &shape;
        fixtureDef.density = 1.0f;
        fixtureDef.filter.categoryBits = kPestCollisionCategory;
        fixtureDef.filter.groupIndex = -2;
        pest.body->CreateFixture(&fixtureDef);
        pests.add(std::move(pest));
        ++pestSpawnIndex;
    }

    // Rebuild every Box2D body from immutable level data for starts and restarts.
    void loadLevel(std::size_t levelIndex) {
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
        lowerWall = nullptr;
        upperWall = nullptr;
        pedestals.clear();
        lenses.clear();
        terrainBodies.clear();
        pestBarriers.clear();
        plants.clear();
        pests.clear();
        weeds.clear();
        clouds.clear();
        pestSpawnIndex = 0;

        b2BodyDef groundDef;
        groundDef.position.Set(12.5f, activeLevel->groundTop - 0.25f);
        b2Body* ground = world.CreateBody(&groundDef);
        b2PolygonShape groundShape;
        groundShape.SetAsBox(12.5f, 0.25f);
        ground->CreateFixture(&groundShape, 0.0f);

        if (activeLevel->hasCentralWall) {
            b2BodyDef lowerWallDef;
            lowerWallDef.position.Set(activeLevel->centralWallX,
                                      activeLevel->groundTop +
                                              activeLevel->lowerWallHeight * 0.5f);
            lowerWall = world.CreateBody(&lowerWallDef);
            b2PolygonShape lowerWallShape;
            lowerWallShape.SetAsBox(activeLevel->centralWallHalfWidth,
                                    activeLevel->lowerWallHeight * 0.5f);
            lowerWall->CreateFixture(&lowerWallShape, 0.0f);
            pestBarriers.push_back(lowerWall);

            const float viewHeight = kWindowHeight / kPixelsPerMeter;
            b2BodyDef upperWallDef;
            upperWallDef.position.Set(activeLevel->centralWallX,
                                      (activeLevel->upperWallBottom + viewHeight) * 0.5f);
            upperWall = world.CreateBody(&upperWallDef);
            b2PolygonShape upperWallShape;
            upperWallShape.SetAsBox(activeLevel->centralWallHalfWidth,
                                    (viewHeight - activeLevel->upperWallBottom) * 0.5f);
            upperWall->CreateFixture(&upperWallShape, 0.0f);
            pestBarriers.push_back(upperWall);
        }

        for (const TerrainDefinition& definition : activeLevel->terrain) {
            b2BodyDef terrainDef;
            terrainDef.position = definition.center;
            terrainDef.angle = definition.angle;
            b2Body* terrainBody = world.CreateBody(&terrainDef);
            b2PolygonShape terrainShape;
            terrainShape.SetAsBox(definition.halfSize.x, definition.halfSize.y);
            terrainBody->CreateFixture(&terrainShape, 0.0f);
            terrainBodies.push_back(terrainBody);
            pestBarriers.push_back(terrainBody);
        }

        // The kinematic cloud blocks raycasts but is filtered out of pest contacts.
        for (const CloudDefinition& definition : activeLevel->clouds) {
            MovingCloud cloud;
            cloud.halfSize = definition.halfSize;
            cloud.minCenterX = definition.minCenterX;
            cloud.maxCenterX = definition.maxCenterX;
            cloud.speed = definition.speed;

            b2BodyDef cloudDef;
            cloudDef.type = b2_kinematicBody;
            cloudDef.position = definition.center;
            cloudDef.linearVelocity.Set(cloud.speed, 0.0f);
            cloud.body = world.CreateBody(&cloudDef);
            b2PolygonShape cloudShape;
            cloudShape.SetAsBox(cloud.halfSize.x, cloud.halfSize.y);
            b2FixtureDef cloudFixture;
            cloudFixture.shape = &cloudShape;
            cloudFixture.filter.maskBits = 0;
            cloud.body->CreateFixture(&cloudFixture);
            clouds.add(std::move(cloud));
        }

        b2PolygonShape pedestalBaseShape;
        pedestalBaseShape.SetAsBox(0.75f, 0.18f);
        b2PolygonShape pedestalStemShape;
        pedestalStemShape.SetAsBox(0.13f, 0.65f);
        for (const PedestalDefinition& definition : activeLevel->pedestals) {
            Pedestal pedestal;
            pedestal.anchor = definition.anchor;
            pedestal.inverted = definition.inverted;
            const float direction = pedestal.inverted ? 1.0f : -1.0f;
            const b2Vec2 stemDirection(-std::sin(definition.angle),
                                       std::cos(definition.angle));

            b2BodyDef baseDef;
            baseDef.position = pedestal.anchor + direction * 1.45f * stemDirection;
            baseDef.angle = definition.angle;
            pedestal.base = world.CreateBody(&baseDef);
            pedestal.base->CreateFixture(&pedestalBaseShape, 0.0f);
            b2BodyDef stemDef;
            stemDef.position = pedestal.anchor + direction * 0.65f * stemDirection;
            stemDef.angle = definition.angle;
            pedestal.stem = world.CreateBody(&stemDef);
            b2FixtureDef stemFixtureDef;
            stemFixtureDef.shape = &pedestalStemShape;
            stemFixtureDef.friction = 0.7f;
            stemFixtureDef.filter.groupIndex = -1;
            pedestal.stem->CreateFixture(&stemFixtureDef);
            pedestals.add(std::move(pedestal));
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
            lenses.add(std::move(lens));
        }

        b2BodyDef jointAnchorDef;
        jointAnchor = world.CreateBody(&jointAnchorDef);
        for (Lens& lens : lenses) {
            attachLensToPedestal(lens, lens.pedestalIndex);
        }

        for (const PlantDefinition& definition : activeLevel->plants) {
            Plant plant;
            plant.x = definition.x;
            plant.baseY = definition.baseY;
            plant.infected = definition.infected;
            plant.cure = definition.infected ? 0.0f : 1.0f;
            createPlantBody(plants.add(std::move(plant)));
        }

        for (const WeedDefinition& definition : activeLevel->weeds) {
            Weed weed;
            weed.root = definition.root;
            weed.angle = definition.angle;
            initializeWeedCollider(world, weed);
            pestBarriers.push_back(weed.body);
            weeds.add(std::move(weed));
        }
        if (activeLevel->hasPests) {
            spawnPest();
        }
        world.SetContactListener(&contactListener);
        accumulator = 0.0f;
        pestSpawnTimer = 0.0f;
        uvMode = false;
        beamModeKeyWasDown = window.isKeyPressed(gfx::Key::Space);
        beam = BeamPath{};
        curedPlants = 0;
        terminalReason.clear();
    }

    void startLevel(std::size_t levelIndex) {
        stopProgressSounds();
        loadLevel(levelIndex);
        gameState = GameState::Playing;
        mouseWasDown = window.isMouseButtonPressed(gfx::MouseButton::Left);
        restartKeyWasDown = window.isKeyPressed(gfx::Key::R);
        nextLevelKeyWasDown = window.isKeyPressed(gfx::Key::N);
    }

    void render() const {
        render::drawGardenScene(*activeLevel, lowerWall, upperWall, terrainBodies, pedestals,
                                lenses, plants, pests, weeds, clouds, beam, selectedLens,
                                gameState, terminalReason, curedPlants, uvMode,
                                activeLevelIndex, levels.size());
    }

    void removeDestroyedPlants() {
        for (Plant& plant : plants) {
            if (plant.health == 0 && plant.body) {
                world.DestroyBody(plant.body);
                plant.body = nullptr;
            }
        }
    }

    void removePestsHitByBeam() {
        for (Pest& pest : pests) {
            if (!pest.body) {
                continue;
            }
            for (const b2Body* hitBody : beam.hitBodies) {
                if (hitBody == pest.body) {
                    world.DestroyBody(pest.body);
                    pest.body = nullptr;
                    audio.play(gfx::SoundCue::BugRemoved);
                    break;
                }
            }
        }
        pests.removeIf([](const Pest& pest) { return !pest.body; });
    }

    void update(float frameTime) {
        const bool mouseDown = window.isMouseButtonPressed(gfx::MouseButton::Left);
        const bool restartKeyDown = window.isKeyPressed(gfx::Key::R);
        const bool nextLevelKeyDown = window.isKeyPressed(gfx::Key::N);

        if (restartKeyDown && !restartKeyWasDown) {
            audio.play(gfx::SoundCue::UiButton);
            startLevel(activeLevelIndex);
            mouseWasDown = mouseDown;
        }
        restartKeyWasDown = restartKeyDown;

        if (gameState == GameState::Won && nextLevelKeyDown && !nextLevelKeyWasDown &&
            activeLevelIndex + 1 < levels.size()) {
            audio.play(gfx::SoundCue::UiButton);
            startLevel(activeLevelIndex + 1);
            mouseWasDown = mouseDown;
        }
        nextLevelKeyWasDown = nextLevelKeyDown;

        if (gameState != GameState::Playing) {
            stopProgressSounds();
            mouseWasDown = mouseDown;
            return;
        }

        const bool beamModeKeyDown = window.isKeyPressed(gfx::Key::Space);
        if (beamModeKeyDown && !beamModeKeyWasDown) {
            uvMode = !uvMode;
        }
        beamModeKeyWasDown = beamModeKeyDown;

        if (activeLevel->hasPests && pests.size() < kMaxPestCount) {
            pestSpawnTimer += frameTime;
            if (pestSpawnTimer >= activeLevel->pestSpawnInterval) {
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

        // Mouse joints make both mounted and loose lenses selectable and movable.
        if (mouseDown && !mouseWasDown) {
            for (Lens& lens : lenses) {
                if (!lens.fixture->TestPoint(cursor)) {
                    continue;
                }
                selectedLens = &lens;
                if (lens.pedestalJoint) {
                    audio.play(gfx::SoundCue::LensRemoved);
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
                audio.play(gfx::SoundCue::LensPlaced);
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
            const bool rotateLeft = window.isKeyPressed(gfx::Key::A) ||
                                    window.isKeyPressed(gfx::Key::Left);
            const bool rotateRight = window.isKeyPressed(gfx::Key::D) ||
                                     window.isKeyPressed(gfx::Key::Right);
            const float direction = static_cast<float>(rotateLeft) -
                                    static_cast<float>(rotateRight);
            selectedLens->pedestalJoint->SetMotorSpeed(direction * kLensMotorSpeed);
            if (direction != 0.0f) {
                rotationCueTimer -= frameTime;
                if (rotationCueTimer <= 0.0f) {
                    audio.play(gfx::SoundCue::LensRotated);
                    rotationCueTimer = 0.16f;
                }
            } else {
                rotationCueTimer = 0.0f;
            }
        } else {
            rotationCueTimer = 0.0f;
        }

        updatePestMovement(pests);
        updateCloudMovement(clouds);
        accumulator += frameTime;
        while (accumulator >= kStepSeconds) {
            world.Step(kStepSeconds, 8, 3);
            accumulator -= kStepSeconds;
        }

        removeDestroyedPlants();
        if (activeLevel->sunlightTargetPedestal >= 0 &&
            static_cast<std::size_t>(activeLevel->sunlightTargetPedestal) < pedestals.size()) {
            beam = traceBeam(world, pedestals[activeLevel->sunlightTargetPedestal].anchor, lenses);
        } else {
            beam = BeamPath{};
        }
        std::vector<unsigned char> plantInBeam(plants.size(), 0);
        std::vector<unsigned char> weedInBeam(weeds.size(), 0);
        for (std::size_t i = 0; i < beam.segments.size(); ++i) {
            if (clipBeamAtObstacles(beam.segments[i], plants, weeds, plantInBeam, weedInBeam)) {
                beam.hitBodies[i] = nullptr;
                beam.segments.resize(i + 1);
                beam.hitBodies.resize(i + 1);
                break;
            }
        }

        removePestsHitByBeam();
        std::vector<float> previousPlantGrowth;
        std::vector<float> previousPlantCure;
        std::vector<float> previousWeedGrowth;
        previousPlantGrowth.reserve(plants.size());
        previousPlantCure.reserve(plants.size());
        previousWeedGrowth.reserve(weeds.size());
        for (const Plant& plant : plants) {
            previousPlantGrowth.push_back(plant.growth);
            previousPlantCure.push_back(plant.cure);
        }
        for (const Weed& weed : weeds) {
            previousWeedGrowth.push_back(weed.growthMeters);
        }
        advanceWeeds(world, weeds, pestBarriers, weedInBeam, uvMode, frameTime);
        advancePlants(plants, plantInBeam, uvMode, frameTime);

        bool plantsGrowing = false;
        bool plantsCuring = false;
        bool weedsGrowing = false;
        for (std::size_t i = 0; i < plants.size(); ++i) {
            const Plant& plant = plants[i];
            if (plant.growth > previousPlantGrowth[i]) {
                plantsGrowing = true;
                if (previousPlantGrowth[i] < 1.0f && plant.growth >= 1.0f) {
                    audio.play(gfx::SoundCue::PlantFullyGrown);
                }
            }
            if (plant.cure > previousPlantCure[i]) {
                plantsCuring = true;
                if (previousPlantCure[i] < 1.0f && plant.cure >= 1.0f) {
                    audio.play(gfx::SoundCue::PlantCured);
                }
            }
        }
        for (std::size_t i = 0; i < weeds.size(); ++i) {
            weedsGrowing = weedsGrowing || weeds[i].growthMeters > previousWeedGrowth[i];
        }
        audio.setLoop(gfx::SoundCue::PlantGrowing, plantsGrowing);
        audio.setLoop(gfx::SoundCue::WeedGrowing, weedsGrowing);
        audio.setLoop(gfx::SoundCue::PlantCuring, plantsCuring);

        bool plantDestroyed = false;
        bool allTargetsComplete = true;
        curedPlants = 0;
        for (const Plant& plant : plants) {
            plantDestroyed = plantDestroyed || plant.health == 0;
            const bool plantCured = plant.health > 0 && (!plant.infected || plant.cure >= 1.0f);
            if (plantCured) {
                ++curedPlants;
            }
            if (!plantCured || plant.growth < 1.0f) {
                allTargetsComplete = false;
            }
        }
        if (plantDestroyed) {
            gameState = GameState::Lost;
            terminalReason = "A PLANT WAS DESTROYED";
            audio.play(gfx::SoundCue::GameLost);
        } else if (allTargetsComplete) {
            gameState = GameState::Won;
            terminalReason = activeLevelIndex + 1 == levels.size()
                                     ? "CAMPAIGN COMPLETE"
                                     : "EVERY PLANT IS GROWN AND CURED";
            audio.play(gfx::SoundCue::GameWon);
        }
        if (gameState != GameState::Playing) {
            stopProgressSounds();
        }
    }
};

void GardenScene::onEnter() {
    session_->world.SetContactListener(&session_->contactListener);
}

void GardenScene::update(float deltaTime) {
    session_->update(deltaTime);
}

void GardenScene::render() {
    session_->render();
}

void GardenScene::onExit() {
    session_->world.SetContactListener(nullptr);
}

b2Vec2 screenToWorld(double x, double y) {
    return b2Vec2(static_cast<float>(x) / kPixelsPerMeter,
                  (kWindowHeight - static_cast<float>(y)) / kPixelsPerMeter);
}


}  // namespace

int runGardenGame() {
    try {
        gfx::Application application({.width = kWindowWidth,
                                      .height = kWindowHeight,
                                      .title = "SUNSHINE",
                                      .resizable = false});
        gfx::Window& window = application.window();

        const std::vector<LevelDefinition>& levels = levelDefinitions();
        auto session = std::make_shared<GardenSession>(window, application.audio(), levels);
        gfx::SceneManager scenes;
        session->loadLevel(session->activeLevelIndex);

        const auto startGarden = [&](std::size_t selectedLevel) {
            session->startLevel(selectedLevel);
            scenes.requestSceneChange(std::make_unique<GardenScene>(session));
        };
        scenes.setInitialScene(
                std::make_unique<TitleScene>(window, application.audio(), levels,
                                             session->activeLevelIndex,
                                             startGarden));
        application.run([&](gfx::Window&, float frameTime) {
            scenes.update(frameTime);
            scenes.render();
        });
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}

}  // namespace game
