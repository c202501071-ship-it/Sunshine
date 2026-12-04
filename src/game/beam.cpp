#include "beam.h"

#include <box2d/b2_distance.h>

#include <algorithm>
#include <cmath>

namespace game {
namespace {

class BeamRayCastCallback final : public b2RayCastCallback {
public:
    explicit BeamRayCastCallback(const b2Fixture* ignoredFixture = nullptr)
        : ignoredFixture_(ignoredFixture) {}

    float ReportFixture(b2Fixture* fixture, const b2Vec2& point, const b2Vec2& normal,
                        float fraction) override {
        // Plant sensors use explicit visible bounds; solid fixtures block the raycast.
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

}  // namespace

BeamPath traceBeam(const b2World& world, const b2Vec2& target,
                   const gfx::ObjectManager<Lens>& lenses) {
    // Keep sunlight fixed on the first target; any lens along the path can reflect it.
    BeamPath path;
    b2Vec2 rayStart(kSunScreenX / kPixelsPerMeter,
                    (kWindowHeight - kSunScreenY) / kPixelsPerMeter);
    b2Vec2 rayEnd = target;
    const b2Fixture* ignoredFixture = nullptr;
    std::vector<const b2Fixture*> reflectedLenses;

    // Each lens can redirect the ray once, so the path is bounded by the lens count.
    for (std::size_t segmentIndex = 0; segmentIndex <= lenses.size(); ++segmentIndex) {
        BeamRayCastCallback callback(ignoredFixture);
        world.RayCast(&callback, rayStart, rayEnd);
        path.segments.push_back({rayStart, callback.hasHit() ? callback.hitPoint() : rayEnd});
        path.hitBodies.push_back(callback.hitBody());

        int lensIndex = -1;
        for (std::size_t i = 0; i < lenses.size(); ++i) {
            if (callback.hitFixture() == lenses[i].fixture) {
                lensIndex = static_cast<int>(i);
                break;
            }
        }
        if (lensIndex < 0 || segmentIndex == lenses.size()) {
            break;
        }
        if (std::find(reflectedLenses.begin(), reflectedLenses.end(),
                      lenses[lensIndex].fixture) != reflectedLenses.end()) {
            break;
        }

        reflectedLenses.push_back(lenses[lensIndex].fixture);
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

bool clipBeamAtObstacles(BeamSegment& beam, const gfx::ObjectManager<Plant>& plants,
                         const gfx::ObjectManager<Weed>& weeds,
                         std::vector<unsigned char>& plantInBeam,
                         std::vector<unsigned char>& weedInBeam) {
    const BeamSegment originalBeam = beam;
    const b2Vec2 direction = originalBeam.end - originalBeam.start;
    float closestFraction = 2.0f;
    int closestPlant = -1;
    int closestWeed = -1;

    for (std::size_t i = 0; i < plants.size(); ++i) {
        if (plants[i].health == 0) {
            continue;
        }

        float fraction = 0.0f;
        if (!beamEntryFraction(originalBeam,
                               plants[i].x - kPlantHalfWidth - kBeamHalfWidth,
                               plants[i].x + kPlantHalfWidth + kBeamHalfWidth,
                               plants[i].baseY - kBeamHalfWidth,
                               plants[i].baseY + plants[i].height() + 0.2f + kBeamHalfWidth,
                               fraction)) {
            continue;
        }
        if (fraction < closestFraction) {
            closestFraction = fraction;
            closestPlant = static_cast<int>(i);
            closestWeed = -1;
        }
    }

    for (std::size_t i = 0; i < weeds.size(); ++i) {
        const Weed& weed = weeds[i];
        const b2Vec2 weedCenter = weed.root +
                                  (weed.height() * 0.5f) *
                                          b2Vec2(-std::sin(weed.angle), std::cos(weed.angle));
        const auto toWeedLocal = [&weedCenter, angle = weed.angle](const b2Vec2& point) {
            const b2Vec2 relative = point - weedCenter;
            const float cosine = std::cos(angle);
            const float sine = std::sin(angle);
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
            closestWeed = static_cast<int>(i);
        }
    }

    if (closestPlant >= 0 || closestWeed >= 0) {
        beam.end = originalBeam.start + closestFraction * direction;
        if (closestPlant >= 0) {
            plantInBeam[closestPlant] = true;
        } else {
            weedInBeam[closestWeed] = true;
        }
        return true;
    }

    return false;
}

}  // namespace game