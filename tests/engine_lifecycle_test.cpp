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
    objects.removeIf([](int value) { return value == 3; });
    if (objects.size() != 1 || objects[0] != 5) {
        throw std::runtime_error("Object removal did not preserve the remaining object");
    }
    objects.clear();
    if (!objects.empty()) {
        throw std::runtime_error("Object manager did not clear its owned objects");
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
    testRejectsNullScene();
}