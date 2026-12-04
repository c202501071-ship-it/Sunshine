#pragma once

#include <string>

namespace gfx {

void initDraw(int screenWidth, int screenHeight);
void shutdownDraw();
void clear(float red, float green, float blue);

void drawBox(float x, float y, float width, float height, float angleRadians, float r, float g,
             float b);
void drawText(const std::string& text, float x, float y, float pixelSize, float r, float g,
              float b);

}  // namespace gfx
