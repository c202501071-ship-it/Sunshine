#include "core/asset_manager.h"
#include "core/object_manager.h"
#include "core/scene_manager.h"

#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

class TestScene final : public gfx::Scene {
public:
    TestScene(std::string name, std::vector<std::string>& events,
              gfx::SceneManager* manager = nullptr, std::unique_ptr<gfx::Scene> next = nullptr)
        : name_(std::move(name)), events_(&events), manager_(manager), next_(std::move(next)) {}

    void onEnter() override { events_->push_back(name_ + ".enter"); }

    void update(float) override {
        events_->push_back(name_ + ".update");
        if (manager_ && next_) {
            manager_->requestSceneChange(std::move(next_));
        }
    }

    void render() override { events_->push_back(name_ + ".render"); }
    void onExit() override { events_->push_back(name_ + ".exit"); }

private:
    std::string name_;
    std::vector<std::string>* events_;
    gfx::SceneManager* manager_;
    std::unique_ptr<gfx::Scene> next_;
};

void testSceneTransitions() {
    std::vector<std::string> events;
    {
        gfx::SceneManager manager;
        auto garden = std::make_unique<TestScene>("garden", events);
        auto title = std::make_unique<TestScene>("title", events, &manager, std::move(garden));
        manager.setInitialScene(std::move(title));
        manager.update(1.0f / 60.0f);
        manager.render();
    }

    const std::vector<std::string> expected{
            "title.enter", "title.update", "title.exit", "garden.enter", "garden.render",
            "garden.exit"};
    if (events != expected) {
        throw std::runtime_error("Scene lifecycle or deferred transition order is incorrect");
    }
}

void testObjectManagement() {
    gfx::ObjectManager<int> objects;
    objects.create(3);
    objects.add(5);
    objects.add(8);
    objects.removeIf([](int value) { return value == 3; });
    if (objects.size() != 2 || objects[0] != 5 || objects[1] != 8) {
        throw std::runtime_error("Object removal did not preserve the remaining object");
    }
    int& stable = objects[0];
    objects.add(13);
    if (&stable != &objects[0] || stable != 5) {
        throw std::runtime_error("Adding an object invalidated existing object references");
    }
    int updateCount = 0;
    objects.updateAll(0.25f, [&updateCount](int& value, float deltaTime) {
        value += static_cast<int>(deltaTime * 4.0f);
        ++updateCount;
    });
    if (updateCount != 3 || objects[0] != 6 || objects[1] != 9 || objects[2] != 14) {
        throw std::runtime_error("Object manager did not update each object with frame time");
    }
    objects.clear();
    if (!objects.empty()) {
        throw std::runtime_error("Object manager did not clear its owned objects");
    }
}

void testTextAssetManagement() {
    gfx::AssetManager assets;
    const std::string& vertexShader = assets.loadText("assets/shaders/box.vert");
    const std::string& cachedShader = assets.loadText("assets/shaders/box.vert");
    if (&vertexShader != &cachedShader || vertexShader.find("#version 330 core") == std::string::npos ||
        assets.size() != 1) {
        throw std::runtime_error("Text assets were not loaded and cached correctly");
    }
    assets.clear();
    if (assets.size() != 0) {
        throw std::runtime_error("Asset manager did not release its cached resources");
    }
}

void testRejectsNullScene() {
    gfx::SceneManager manager;
    try {
        manager.requestSceneChange(nullptr);
    } catch (const std::invalid_argument&) {
        return;
    }
    throw std::runtime_error("Scene manager accepted a null transition target");
}

}  // namespace

int main() {
    testSceneTransitions();
    testObjectManagement();
    testTextAssetManagement();
    testRejectsNullScene();
}