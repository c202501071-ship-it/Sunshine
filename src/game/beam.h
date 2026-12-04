#pragma once

#include "game_types.h"

#include <vector>

namespace game {

BeamPath traceBeam(const b2World& world, const b2Vec2& target,
                   const std::vector<Lens>& lenses);
bool clipBeamAtObstacles(BeamSegment& beam, const std::vector<Plant>& plants,
                         const Weed& weed, std::vector<unsigned char>& plantInBeam,
                         bool& weedInBeam);

}  // namespace game