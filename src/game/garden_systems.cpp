#include "game/garden_systems.h"

#include <box2d/b2_distance.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace game {
namespace {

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
    constexpr float castStartOffset = 0.04f;
    const float castDistance = std::max(
            0.0f, maximumHeight - castStartOffset - 2.0f * tipHalfLength);
    if (castDistance == 0.0f) {
        return maximumHeight;
    }

    b2PolygonShape weedShape;
    weedShape.SetAsBox(kWeedHalfWidth, tipHalfLength);
    b2Transform weedTransform;
    // Start just beyond the supporting surface so its contact does not block growth.
    weedTransform.Set(root + (castStartOffset + tipHalfLength) * growthAxis, weed.angle);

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
                    maximumHeight = std::min(
                            maximumHeight, castStartOffset + 2.0f * tipHalfLength +
                                                  castDistance * output.lambda);
                }
            }
        }
    }
    return maximumHeight;
}

void updateWeedCollider(b2World& world, Weed& weed, float maximumHeight) {
    const float height = std::min(weed.height(), maximumHeight);
    const b2Filter desiredFilter = weedCollisionFilter(weed.growthMeters);
    bool collisionFilterChanged = false;
    if (weed.fixture) {
        const b2Filter currentFilter = weed.fixture->GetFilterData();
        collisionFilterChanged = currentFilter.maskBits != desiredFilter.maskBits;
    }
    if (weed.body && std::abs(height - weed.colliderHeight) < 0.001f &&
        !collisionFilterChanged) {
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
    b2FixtureDef fixtureDef;
    fixtureDef.shape = &shape;
    fixtureDef.filter = desiredFilter;
    weed.fixture = weed.body->CreateFixture(&fixtureDef);
    weed.colliderHeight = height;
}

}  // namespace

void updatePestMovement(gfx::ObjectManager<Pest>& pests) {
    pests.updateAll([](Pest& pest) {
        if (!pest.body) {
            return;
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
        pest.body->SetLinearVelocity(b2Vec2(kPestSpeed * pest.direction, verticalSpeed));
    });
}

void updatePestDirectionAtBarrierContact(
        b2Contact* contact, gfx::ObjectManager<Pest>& pests,
        const std::vector<const b2Body*>& pestBarriers) {
    const b2Body* bodyA = contact->GetFixtureA()->GetBody();
    const b2Body* bodyB = contact->GetFixtureB()->GetBody();
    const auto isBarrier = [&pestBarriers](const b2Body* body) {
        return std::find(pestBarriers.begin(), pestBarriers.end(), body) != pestBarriers.end();
    };
    if (!isBarrier(bodyA) && !isBarrier(bodyB)) {
        return;
    }

    Pest* pest = nullptr;
    bool pestIsBodyA = false;
    for (Pest& candidate : pests) {
        if (candidate.body == bodyA) {
            pest = &candidate;
            pestIsBodyA = true;
            break;
        }
        if (candidate.body == bodyB) {
            pest = &candidate;
            break;
        }
    }
    if (!pest) {
        return;
    }

    b2WorldManifold worldManifold;
    contact->GetWorldManifold(&worldManifold);
    if (std::abs(worldManifold.normal.x) < 0.5f) {
        return;
    }

    // Orient Box2D's fixture-to-fixture normal from the barrier toward the pest.
    const float directionAwayFromBarrier = pestIsBodyA ? -worldManifold.normal.x
                                                        : worldManifold.normal.x;
    pest->direction = directionAwayFromBarrier > 0.0f ? 1.0f : -1.0f;
}

void updateCloudMovement(gfx::ObjectManager<MovingCloud>& clouds) {
    // Reverse the cloud at its level-defined horizontal limits.
    clouds.updateAll([](MovingCloud& cloud) {
        const b2Vec2 position = cloud.body->GetPosition();
        const b2Vec2 velocity = cloud.body->GetLinearVelocity();
        const bool hitLeftLimit = position.x <= cloud.minCenterX && velocity.x < 0.0f;
        const bool hitRightLimit = position.x >= cloud.maxCenterX && velocity.x > 0.0f;
        if (hitLeftLimit || hitRightLimit) {
            b2Vec2 clampedPosition = position;
            clampedPosition.x = hitLeftLimit ? cloud.minCenterX : cloud.maxCenterX;
            cloud.body->SetTransform(clampedPosition, cloud.body->GetAngle());
            cloud.body->SetLinearVelocity(
                    b2Vec2(hitLeftLimit ? cloud.speed : -cloud.speed, 0.0f));
        }
    });
}

void initializeWeedCollider(b2World& world, Weed& weed) {
    updateWeedCollider(world, weed, maximumWeedHeight(world, weed));
}

void advanceWeeds(b2World& world, gfx::ObjectManager<Weed>& weeds,
                  std::vector<const b2Body*>& pestBarriers,
                  const std::vector<unsigned char>& weedsInBeam, bool uvMode, float deltaTime) {
    std::size_t weedIndex = 0;
    weeds.updateAll(deltaTime, [&](Weed& weed, float elapsed) {
        const std::size_t i = weedIndex++;
        const float maxWeedHeight = maximumWeedHeight(world, weed);
        if (weedsInBeam[i] && !uvMode) {
            const float growthRate = (kPlantMaxHeight - kPlantStartingHeight) /
                                     (kPlantGrowthSeconds * 0.3f);
            const float maximumGrowth = std::max(0.0f, maxWeedHeight - kWeedStartingHeight);
            weed.growthMeters = std::min(weed.growthMeters + elapsed * growthRate,
                                         maximumGrowth);
        }
        const b2Body* previousBody = weed.body;
        updateWeedCollider(world, weed, maxWeedHeight);
        if (weed.body != previousBody) {
            const auto barrier = std::find(pestBarriers.begin(), pestBarriers.end(), previousBody);
            if (barrier != pestBarriers.end()) {
                *barrier = weed.body;
            }
        }
    });
}

void advancePlants(gfx::ObjectManager<Plant>& plants,
                   const std::vector<unsigned char>& plantsInBeam, bool uvMode, float deltaTime) {
    std::size_t plantIndex = 0;
    plants.updateAll(deltaTime, [&](Plant& plant, float elapsed) {
        const std::size_t i = plantIndex++;
        if (!plantsInBeam[i] || plant.health == 0) {
            return;
        }
        if (uvMode && plant.infected) {
            plant.cure = std::min(plant.cure + elapsed / kPlantCureSeconds, 1.0f);
        } else if (!uvMode) {
            plant.growth = std::min(plant.growth + elapsed / kPlantGrowthSeconds, 1.0f);
        }
    });
}

}  // namespace game