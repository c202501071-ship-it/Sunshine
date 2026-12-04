#pragma once

#include "game_types.h"

#include <vector>

namespace game {

BeamPath traceBeam(const b2World& world, const b2Vec2& target,
                   const std::vector<Lens>& lenses);
bool clipBeamAtObstacles(BeamSegment& beam, const std::vector<Plant>& plants,
                         const std::vector<Weed>& weeds,
                         std::vector<unsigned char>& plantInBeam,
                         std::vector<unsigned char>& weedInBeam);

}  // namespace game