#pragma once

#include "game_types.h"
#include "core/object_manager.h"

#include <vector>

namespace game {

BeamPath traceBeam(const b2World& world, const b2Vec2& target,
                   const gfx::ObjectManager<Lens>& lenses);
bool clipBeamAtObstacles(BeamSegment& beam, const gfx::ObjectManager<Plant>& plants,
                         const gfx::ObjectManager<Weed>& weeds,
                         std::vector<unsigned char>& plantInBeam,
                         std::vector<unsigned char>& weedInBeam);

}  // namespace game