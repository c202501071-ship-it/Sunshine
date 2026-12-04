#include "core/input.h"

#include "core/window.h"

namespace gfx {

void processInput(Window& window) {
    if (window.isKeyPressed(Key::Escape)) {
        window.close();
    }
}

}  // namespace gfx
