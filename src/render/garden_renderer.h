#pragma once

#include "game/game_types.h"
#include "game/level.h"

#include <cstddef>
#include <string>
#include <vector>

namespace game::render {

void drawBody(const b2Body* body, float halfWidth, float halfHeight,
              float red, float green, float blue);
void drawGardenBackdrop(float groundTopMeters);
void drawBeamSegment(const BeamSegment& beam, float red, float green, float blue);
void drawWeed(const Weed& weed);
void drawPest(const Pest& pest);
void drawPlant(const Plant& plant);
void drawTitleScreen(float groundTop, const std::string& levelName,
                     std::size_t levelIndex, std::size_t levelCount);
void drawHud(const std::string& levelName, const std::vector<Plant>& plants,
             int curedPlants, int pestCount, bool uvMode, std::size_t levelIndex,
             std::size_t levelCount);
void drawResultOverlay(GameState state, const std::string& reason, bool canAdvance);
void drawGardenScene(const LevelDefinition& level, const b2Body* lowerWall,
                     const b2Body* upperWall, const std::vector<b2Body*>& terrainBodies,
                     const std::vector<Pedestal>& pedestals,
                     const std::vector<Lens>& lenses, const std::vector<Plant>& plants,
                     const std::vector<Pest>& pests, const std::vector<Weed>& weeds,
                     const BeamPath& beam,
                     const Lens* selectedLens, GameState state,
                     const std::string& terminalReason, int curedPlants, bool uvMode,
                     std::size_t levelIndex, std::size_t levelCount);

}  // namespace game::render