#include "game/beam.h"
#include "game/level.h"

#include <stdexcept>
#include <vector>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void testFourthLevelDefinition() {
    const std::vector<game::LevelDefinition>& levels = game::levelDefinitions();
    require(levels.size() == 4, "The campaign should contain four levels");

    const game::LevelDefinition& level = levels[3];
    require(level.name == "Garden 4 - Passing Shadows", "Garden 4 should have its new name");
    require(level.pedestals.size() == 2 && level.lenses.size() == 2,
            "Garden 4 should have one lens per pedestal");
    require(level.clouds.size() == 1, "Garden 4 should define one moving cloud");
    require(level.hasPests, "Garden 4 should include the bug wave shown in the sketch");
}

void testKinematicCloudBlocksOnlyWhenCrossingTheRay() {
    const game::CloudDefinition& definition = game::levelDefinitions()[3].clouds[0];
    b2World world(b2Vec2_zero);
    b2BodyDef bodyDefinition;
    bodyDefinition.type = b2_kinematicBody;
    bodyDefinition.position = definition.center;
    bodyDefinition.linearVelocity.Set(definition.speed, 0.0f);
    b2Body* cloudBody = world.CreateBody(&bodyDefinition);

    b2PolygonShape cloudShape;
    cloudShape.SetAsBox(definition.halfSize.x, definition.halfSize.y);
    b2FixtureDef fixtureDefinition;
    fixtureDefinition.shape = &cloudShape;
    fixtureDefinition.filter.maskBits = 0;
    cloudBody->CreateFixture(&fixtureDefinition);

    gfx::ObjectManager<game::Lens> lenses;
    const b2Vec2 target = game::levelDefinitions()[3].pedestals[1].anchor;
    const game::BeamPath blockedPath = game::traceBeam(world, target, lenses);
    require(!blockedPath.hitBodies.empty() && blockedPath.hitBodies[0] == cloudBody,
            "The cloud should stop the sunlight ray when crossing its path");

    cloudBody->SetTransform(b2Vec2(definition.minCenterX, definition.center.y), 0.0f);
    const game::BeamPath clearPath = game::traceBeam(world, target, lenses);
    require(!clearPath.hitBodies.empty() && clearPath.hitBodies[0] == nullptr,
            "The ray should continue when the cloud moves clear of its path");
}

}  // namespace

int main() {
    testFourthLevelDefinition();
    testKinematicCloudBlocksOnlyWhenCrossingTheRay();
}