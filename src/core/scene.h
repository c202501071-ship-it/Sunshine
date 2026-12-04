#pragma once

namespace gfx {

class Scene {
public:
    virtual ~Scene() = default;

    virtual void onEnter() {}
    virtual void update(float deltaTime) = 0;
    virtual void render() = 0;
    virtual void onExit() {}
};

}  // namespace gfx