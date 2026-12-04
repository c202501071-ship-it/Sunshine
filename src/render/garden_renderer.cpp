#include "garden_renderer.h"

#include <algorithm>
#include <cmath>

#include "draw.h"

namespace game::render {
namespace {

void drawCloud(float x, float y, float scale) {
    constexpr float cloudRed = 0.91f;
    constexpr float cloudGreen = 0.97f;
    constexpr float cloudBlue = 1.0f;
    gfx::drawBox(x, y, 72.0f * scale, 22.0f * scale, 0.0f,
                 cloudRed, cloudGreen, cloudBlue);
    gfx::drawBox(x - 18.0f * scale, y - 5.0f * scale, 30.0f * scale, 22.0f * scale,
                 0.0f, cloudRed, cloudGreen, cloudBlue);
    gfx::drawBox(x + 3.0f * scale, y - 13.0f * scale, 36.0f * scale, 32.0f * scale,
                 0.0f, cloudRed, cloudGreen, cloudBlue);
    gfx::drawBox(x + 29.0f * scale, y - 4.0f * scale, 30.0f * scale, 20.0f * scale,
                 0.0f, cloudRed, cloudGreen, cloudBlue);
}

void drawSun() {
    gfx::drawBox(kSunScreenX, kSunScreenY - 49.0f, 14.0f, 20.0f, 0.0f,
                 1.0f, 0.73f, 0.18f);
    gfx::drawBox(kSunScreenX, kSunScreenY + 49.0f, 14.0f, 20.0f, 0.0f,
                 1.0f, 0.73f, 0.18f);
    gfx::drawBox(kSunScreenX - 49.0f, kSunScreenY, 20.0f, 14.0f, 0.0f,
                 1.0f, 0.73f, 0.18f);
    gfx::drawBox(kSunScreenX + 49.0f, kSunScreenY, 20.0f, 14.0f, 0.0f,
                 1.0f, 0.73f, 0.18f);
    gfx::drawBox(kSunScreenX, kSunScreenY, 62.0f, 62.0f, 0.0f,
                 0.98f, 0.66f, 0.14f);
    gfx::drawBox(kSunScreenX, kSunScreenY, 46.0f, 46.0f, 0.0f,
                 1.0f, 0.86f, 0.30f);
}

}  // namespace

void drawBody(const b2Body* body, float halfWidth, float halfHeight,
              float red, float green, float blue) {
    const b2Vec2 position = body->GetPosition();
    gfx::drawBox(position.x * kPixelsPerMeter,
                 kWindowHeight - position.y * kPixelsPerMeter,
                 halfWidth * 2.0f * kPixelsPerMeter,
                 halfHeight * 2.0f * kPixelsPerMeter, -body->GetAngle(), red, green, blue);
}

void drawGardenBackdrop(float groundTopMeters) {
    gfx::clear(0.36f, 0.69f, 0.91f);
    gfx::drawBox(400.0f, 430.0f, 800.0f, 180.0f, 0.0f,
                 0.56f, 0.80f, 0.91f);
    drawCloud(284.0f, 125.0f, 0.92f);
    drawCloud(470.0f, 213.0f, 1.15f);
    drawCloud(690.0f, 111.0f, 0.95f);
    drawCloud(660.0f, 330.0f, 0.78f);
    drawSun();

    const float groundTop = kWindowHeight - groundTopMeters * kPixelsPerMeter;
    gfx::drawBox(400.0f, (groundTop + kWindowHeight) * 0.5f,
                 800.0f, kWindowHeight - groundTop, 0.0f,
                 0.43f, 0.27f, 0.15f);
    gfx::drawBox(400.0f, 583.0f, 800.0f, 28.0f, 0.0f,
                 0.36f, 0.21f, 0.12f);
    for (int i = 0; i < 20; ++i) {
        const float x = 20.0f + i * 41.0f;
        const float y = 532.0f + (i % 3) * 19.0f;
        gfx::drawBox(x, y, 7.0f + (i % 2) * 3.0f, 3.0f, 0.0f,
                     0.55f, 0.37f, 0.22f);
    }

    gfx::drawBox(400.0f, groundTop - 4.0f, 800.0f, 8.0f, 0.0f,
                 0.25f, 0.58f, 0.19f);
    for (int i = 0; i < 36; ++i) {
        const float bladeHeight = 9.0f + (i % 3) * 3.0f;
        gfx::drawBox(11.0f + i * 22.0f, groundTop - bladeHeight * 0.5f,
                     4.0f, bladeHeight, 0.0f,
                     (i % 2 == 0) ? 0.34f : 0.29f, 0.70f, 0.22f);
    }
}

void drawBeamSegment(const BeamSegment& beam, float red, float green, float blue) {
    const b2Vec2 delta = beam.end - beam.start;
    const b2Vec2 center = 0.5f * (beam.start + beam.end);
    gfx::drawBox(center.x * kPixelsPerMeter,
                 kWindowHeight - center.y * kPixelsPerMeter,
                 delta.Length() * kPixelsPerMeter, 3.0f,
                 -std::atan2(delta.y, delta.x), red, green, blue);
}

void drawWeed(const Weed& weed) {
    const float height = weed.height() * kPixelsPerMeter;
    const b2Vec2 root = weed.root;
    const b2Vec2 growthAxis(-std::sin(weed.angle), std::cos(weed.angle));
    const b2Vec2 sideAxis(std::cos(weed.angle), std::sin(weed.angle));
    const auto toScreen = [](const b2Vec2& point) {
        return b2Vec2(point.x * kPixelsPerMeter,
                      kWindowHeight - point.y * kPixelsPerMeter);
    };
    const b2Vec2 stemCenter = toScreen(root + (weed.height() * 0.5f) * growthAxis);
    const b2Vec2 firstLeaf = toScreen(root + (weed.height() * 0.58f) * growthAxis -
                                      (5.0f / kPixelsPerMeter) * sideAxis);
    const b2Vec2 secondLeaf = toScreen(root + (weed.height() * 0.78f) * growthAxis +
                                       (5.0f / kPixelsPerMeter) * sideAxis);

    gfx::drawBox(stemCenter.x, stemCenter.y, 4.0f, height, weed.angle,
                 0.22f, 0.42f, 0.12f);
    gfx::drawBox(firstLeaf.x, firstLeaf.y, 11.0f, 4.0f, weed.angle + 0.45f,
                 0.18f, 0.55f, 0.12f);
    gfx::drawBox(secondLeaf.x, secondLeaf.y, 11.0f, 4.0f, weed.angle - 0.45f,
                 0.18f, 0.55f, 0.12f);
}

void drawPest(const Pest& pest) {
    if (!pest.body) {
        return;
    }
    const b2Vec2 position = pest.body->GetPosition();
    const float x = position.x * kPixelsPerMeter;
    const float y = kWindowHeight - position.y * kPixelsPerMeter;
    drawBody(pest.body, kPestRadius, kPestRadius, 0.72f, 0.16f, 0.12f);
    gfx::drawBox(x, y - 5.0f, 18.0f, 4.0f, 0.0f, 0.22f, 0.12f, 0.10f);
}

void drawMovingCloud(const MovingCloud& cloud) {
    const b2Vec2 position = cloud.body->GetPosition();
    const float x = position.x * kPixelsPerMeter;
    const float y = kWindowHeight - position.y * kPixelsPerMeter;
    const float width = cloud.halfSize.x * 2.0f * kPixelsPerMeter;
    const float height = cloud.halfSize.y * 2.0f * kPixelsPerMeter;
    constexpr float red = 0.77f;
    constexpr float green = 0.92f;
    constexpr float blue = 0.97f;

    gfx::drawBox(x, y, width * 0.88f, height * 0.58f, 0.0f, red, green, blue);
    gfx::drawBox(x - width * 0.23f, y - height * 0.08f, width * 0.46f,
                 height * 0.72f, 0.0f, red, green, blue);
    gfx::drawBox(x + width * 0.08f, y - height * 0.10f, width * 0.44f,
                 height * 0.80f, 0.0f, red, green, blue);
    gfx::drawBox(x + width * 0.32f, y - height * 0.04f, width * 0.32f,
                 height * 0.60f, 0.0f, red, green, blue);
}

void drawPlant(const Plant& plant) {
    if (plant.health == 0) {
        return;
    }
    constexpr float kBrownRed = 0.42f;
    constexpr float kBrownGreen = 0.24f;
    constexpr float kBrownBlue = 0.12f;
    constexpr float kLeafRed = 0.16f;
    constexpr float kLeafGreen = 0.58f;
    constexpr float kLeafBlue = 0.20f;
    constexpr float kPurpleRed = 0.58f;
    constexpr float kPurpleGreen = 0.16f;
    constexpr float kPurpleBlue = 0.78f;
    constexpr float kYellowRed = 1.0f;
    constexpr float kYellowGreen = 0.82f;
    constexpr float kYellowBlue = 0.12f;

    const float bulbProgress = plant.infected ? std::clamp(plant.cure, 0.0f, 1.0f) : 1.0f;
    const float bulbRed = kPurpleRed + (kYellowRed - kPurpleRed) * bulbProgress;
    const float bulbGreen = kPurpleGreen + (kYellowGreen - kPurpleGreen) * bulbProgress;
    const float bulbBlue = kPurpleBlue + (kYellowBlue - kPurpleBlue) * bulbProgress;
    const float x = plant.x * kPixelsPerMeter;
    const float baseY = kWindowHeight - plant.baseY * kPixelsPerMeter;
    const float height = plant.height() * kPixelsPerMeter;
    const float leafWidth = 18.0f + 18.0f * plant.growth;
    const float stemHeight = std::max(height - 10.0f, 3.0f);
    const float bulbY = baseY - height + 9.0f;

    constexpr float kHealthSegmentWidth = 8.0f;
    constexpr float kHealthSegmentGap = 2.0f;
    const float healthBarWidth = kPlantMaxHealth * kHealthSegmentWidth +
                                 (kPlantMaxHealth - 1) * kHealthSegmentGap;
    const float healthBarY = baseY - height - 12.0f;
    for (int i = 0; i < kPlantMaxHealth; ++i) {
        const float segmentX = x - healthBarWidth * 0.5f + kHealthSegmentWidth * 0.5f +
                               i * (kHealthSegmentWidth + kHealthSegmentGap);
        const bool hasHealth = i < plant.health;
        gfx::drawBox(segmentX, healthBarY, kHealthSegmentWidth, 5.0f, 0.0f,
                     hasHealth ? 0.20f : 0.25f,
                     hasHealth ? 0.78f : 0.25f,
                     hasHealth ? 0.24f : 0.25f);
    }

    gfx::drawBox(x, baseY - stemHeight * 0.5f, 8.0f, stemHeight, 0.0f,
                 kBrownRed, kBrownGreen, kBrownBlue);
    gfx::drawBox(x, baseY - height * 0.52f, leafWidth, 8.0f, 0.45f,
                 kLeafRed, kLeafGreen, kLeafBlue);
    gfx::drawBox(x, baseY - height * 0.72f, leafWidth, 8.0f, -0.45f,
                 kLeafRed, kLeafGreen, kLeafBlue);
    gfx::drawBox(x, bulbY - 7.0f, 10.0f, 5.0f, 0.0f, bulbRed, bulbGreen, bulbBlue);
    gfx::drawBox(x, bulbY, 20.0f, 10.0f, 0.0f, bulbRed, bulbGreen, bulbBlue);
    gfx::drawBox(x, bulbY + 7.0f, 12.0f, 5.0f, 0.0f, bulbRed, bulbGreen, bulbBlue);
}

void drawTitleScreen(float groundTop, const std::string& levelName,
                     std::size_t levelIndex, std::size_t levelCount) {
    drawGardenBackdrop(groundTop);
    gfx::drawBox(400.0f, 300.0f, 730.0f, 500.0f, 0.0f, 0.13f, 0.24f, 0.18f);
    gfx::drawText("SUNSHINE", 280.0f, 115.0f, 5.0f, 1.0f, 0.88f, 0.28f);
    gfx::drawText("A PHYSICS LIGHT-ROUTING PUZZLE", 164.0f, 190.0f, 2.0f,
                  0.86f, 0.94f, 0.84f);
    const std::string selectedLevel = levelName + "  " + std::to_string(levelIndex + 1) + "/" +
                                      std::to_string(levelCount);
    const float selectedLevelX = 400.0f - static_cast<float>(selectedLevel.size()) * 6.0f;
    gfx::drawBox(140.0f, 228.0f, 112.0f, 38.0f, 0.0f, 0.25f, 0.39f, 0.28f);
    gfx::drawBox(660.0f, 228.0f, 112.0f, 38.0f, 0.0f, 0.25f, 0.39f, 0.28f);
    gfx::drawText("PREV", 116.0f, 221.0f, 2.0f, 0.95f, 0.97f, 0.90f);
    gfx::drawText("NEXT", 636.0f, 221.0f, 2.0f, 0.95f, 0.97f, 0.90f);
    gfx::drawText(selectedLevel, selectedLevelX, 221.0f, 2.0f, 1.0f, 0.88f, 0.28f);
    gfx::drawText("USE LEFT/RIGHT OR CLICK THE ARROWS TO SELECT", 166.0f, 253.0f, 2.0f,
                  0.86f, 0.94f, 0.84f);
    gfx::drawText("DRAG LENSES TO PLACE THEM ON THE STANDS", 140.0f, 283.0f, 2.0f,
                  0.86f, 0.94f, 0.84f);
    gfx::drawText("CLICK A LENS THEN USE A/D OR ARROWS TO ROTATE", 116.0f, 315.0f, 2.0f,
                  0.86f, 0.94f, 0.84f);
    gfx::drawText("SPACE SWITCHES BETWEEN SUNLIGHT AND UV", 164.0f, 347.0f, 2.0f,
                  0.86f, 0.94f, 0.84f);
    gfx::drawText("GROW EVERY PLANT AND CURE THE INFECTED ONE", 140.0f, 379.0f, 2.0f,
                  0.86f, 0.94f, 0.84f);
    gfx::drawText("AVOID PESTS TO PROTECT YOUR PLANTS", 140.0f, 411.0f, 2.0f,
                  0.86f, 0.94f, 0.84f);
    gfx::drawText("ENTER OR CLICK START  |  R RESTARTS  |  ESC QUITS", 100.0f, 443.0f, 2.0f,
                  0.86f, 0.94f, 0.84f);
    gfx::drawBox(400.0f, 510.0f, 260.0f, 42.0f, 0.0f, 0.43f, 0.38f, 0.14f);
    gfx::drawText("START GAME", 340.0f, 503.0f, 2.0f, 1.0f, 0.88f, 0.28f);
}

void drawHud(const std::string& levelName, const gfx::ObjectManager<Plant>& plants,
             int curedPlants, int pestCount, bool uvMode, std::size_t levelIndex,
             std::size_t levelCount) {
    gfx::drawBox(225.0f, 67.0f, 440.0f, 120.0f, 0.0f, 0.10f, 0.16f, 0.13f);
    const float beamRed = uvMode ? 0.70f : 1.0f;
    const float beamGreen = uvMode ? 0.78f : 0.90f;
    const float beamBlue = uvMode ? 1.0f : 0.42f;
    gfx::drawText("LEVEL: " + std::to_string(levelIndex + 1) + "/" +
                          std::to_string(levelCount) + "  CURED: " +
                          std::to_string(curedPlants) + "/" + std::to_string(plants.size()) +
                          "  BEAM: " + (uvMode ? "UV" : "SUN"),
                  16.0f, 18.0f, 1.8f, beamRed, beamGreen, beamBlue);
    gfx::drawText(levelName, 16.0f, 40.0f, 1.8f, 0.88f, 0.94f, 0.84f);
    std::string healthText = "HEALTH:";
    for (std::size_t i = 0; i < plants.size(); ++i) {
        healthText += " P" + std::to_string(i + 1) + " " +
                      std::to_string(plants[i].health) + "/" +
                      std::to_string(kPlantMaxHealth);
    }
    gfx::drawText(healthText, 16.0f, 62.0f, 1.8f, 0.88f, 0.94f, 0.84f);
    gfx::drawText("PESTS: " + std::to_string(pestCount),
                  16.0f, 84.0f, 1.8f, 0.88f, 0.94f, 0.84f);
}

void drawResultOverlay(GameState state, const std::string& reason, bool canAdvance) {
    gfx::drawBox(400.0f, 300.0f, 650.0f, 190.0f, 0.0f, 0.08f, 0.12f, 0.10f);
    gfx::drawText(state == GameState::Won ? "YOU WIN!" : "GARDEN LOST",
                  state == GameState::Won ? 304.0f : 274.0f, 250.0f, 4.0f,
                  1.0f, 0.88f, 0.28f);
    gfx::drawText(reason, 400.0f - reason.size() * 6.0f, 320.0f, 2.0f,
                  0.90f, 0.94f, 0.88f);
    gfx::drawText(canAdvance ? "N NEXT LEVEL  |  R RESTARTS" : "R RESTARTS  |  ESC QUITS",
                  canAdvance ? 250.0f : 262.0f, 370.0f, 2.0f,
                  0.90f, 0.94f, 0.88f);
}

void drawGardenScene(const LevelDefinition& level, const b2Body* lowerWall,
                     const b2Body* upperWall, const std::vector<b2Body*>& terrainBodies,
                     const gfx::ObjectManager<Pedestal>& pedestals,
                     const gfx::ObjectManager<Lens>& lenses,
                     const gfx::ObjectManager<Plant>& plants,
                     const gfx::ObjectManager<Pest>& pests,
                     const gfx::ObjectManager<Weed>& weeds,
                     const gfx::ObjectManager<MovingCloud>& clouds,
                     const BeamPath& beam,
                     const Lens* selectedLens, GameState state,
                     const std::string& terminalReason, int curedPlants, bool uvMode,
                     std::size_t levelIndex, std::size_t levelCount) {
    drawGardenBackdrop(level.groundTop);
    const float viewHeight = kWindowHeight / kPixelsPerMeter;
    if (level.hasCentralWall) {
        drawBody(lowerWall, level.centralWallHalfWidth, level.lowerWallHeight * 0.5f,
                 0.22f, 0.25f, 0.28f);
        drawBody(upperWall, level.centralWallHalfWidth,
                 (viewHeight - level.upperWallBottom) * 0.5f, 0.22f, 0.25f, 0.28f);
    }
    for (std::size_t i = 0; i < terrainBodies.size(); ++i) {
        drawBody(terrainBodies[i], level.terrain[i].halfSize.x,
                 level.terrain[i].halfSize.y, 0.34f, 0.29f, 0.20f);
    }
    for (const Pedestal& pedestal : pedestals) {
        drawBody(pedestal.base, 0.75f, 0.18f, 0.48f, 0.34f, 0.20f);
        drawBody(pedestal.stem, 0.13f, 0.65f, 0.48f, 0.34f, 0.20f);
    }

    const float beamRed = uvMode ? 0.76f : 1.0f;
    const float beamGreen = uvMode ? 0.32f : 0.88f;
    for (const BeamSegment& segment : beam.segments) {
        drawBeamSegment(segment, beamRed, beamGreen, 1.0f);
    }
    for (const MovingCloud& cloud : clouds) {
        drawMovingCloud(cloud);
    }
    for (const Weed& weed : weeds) {
        drawWeed(weed);
    }
    for (const Plant& plant : plants) {
        drawPlant(plant);
    }
    for (const Pest& pest : pests) {
        drawPest(pest);
    }
    for (const Lens& lens : lenses) {
        const bool lensControlled = &lens == selectedLens &&
                                    (lens.dragJoint || lens.pedestalJoint);
        if (lensControlled) {
            drawBody(lens.body, kLensHalfWidth + 0.12f, kLensHalfHeight + 0.11f,
                     1.0f, 0.88f, 0.18f);
        }
        drawBody(lens.body, kLensHalfWidth, kLensHalfHeight,
                 lensControlled ? 0.35f : 0.12f,
                 lensControlled ? 0.75f : 0.38f,
                 lensControlled ? 1.0f : 0.88f);
    }
    for (const Pedestal& pedestal : pedestals) {
        gfx::drawBox(pedestal.anchor.x * kPixelsPerMeter,
                     kWindowHeight - pedestal.anchor.y * kPixelsPerMeter,
                     8.0f, 8.0f, 0.0f, 1.0f, 0.82f, 0.25f);
    }

    drawHud(level.name, plants, curedPlants, static_cast<int>(pests.size()), uvMode,
            levelIndex, levelCount);
    if (state == GameState::Won || state == GameState::Lost) {
        const bool canAdvance = state == GameState::Won && levelIndex + 1 < levelCount;
        drawResultOverlay(state, terminalReason, canAdvance);
    }
}

}  // namespace game::render