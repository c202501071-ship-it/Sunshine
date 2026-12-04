#pragma once

#include <box2d/box2d.h>

#include <vector>

#include "core/object_manager.h"
#include "game/game_types.h"

namespace game {

void updatePestMovement(gfx::ObjectManager<Pest>& pests);
void updatePestDirectionAtBarrierContact(
        b2Contact* contact, gfx::ObjectManager<Pest>& pests,
        const std::vector<const b2Body*>& pestBarriers);
void updateCloudMovement(gfx::ObjectManager<MovingCloud>& clouds);
void initializeWeedCollider(b2World& world, Weed& weed);
void advanceWeeds(b2World& world, gfx::ObjectManager<Weed>& weeds,
                  std::vector<const b2Body*>& pestBarriers,
                  const std::vector<unsigned char>& weedsInBeam, bool uvMode, float deltaTime);
void advancePlants(gfx::ObjectManager<Plant>& plants,
                   const std::vector<unsigned char>& plantsInBeam, bool uvMode, float deltaTime);

}  // namespace game