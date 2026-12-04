#pragma once

#include <algorithm>
#include <cstddef>
#include <iterator>
#include <list>
#include <utility>

namespace gfx {

// Owns runtime objects at stable addresses and provides a shared create/remove lifecycle.
template <typename T>
class ObjectManager {
public:
    template <typename... Args>
    T& create(Args&&... args) {
        objects_.emplace_back(std::forward<Args>(args)...);
        return objects_.back();
    }

    T& add(T object) {
        objects_.push_back(std::move(object));
        return objects_.back();
    }

    template <typename Update>
    void updateAll(float deltaTime, Update update) {
        for (T& object : objects_) {
            update(object, deltaTime);
        }
    }

    template <typename Update>
    void updateAll(Update update) {
        for (T& object : objects_) {
            update(object);
        }
    }

    template <typename Predicate>
    void removeIf(Predicate predicate) {
        std::erase_if(objects_, predicate);
    }

    void clear() { objects_.clear(); }
    std::size_t size() const { return objects_.size(); }
    bool empty() const { return objects_.empty(); }
    T& operator[](std::size_t index) { return *std::next(objects_.begin(), index); }
    const T& operator[](std::size_t index) const {
        return *std::next(objects_.begin(), index);
    }

    auto begin() { return objects_.begin(); }
    auto end() { return objects_.end(); }
    auto begin() const { return objects_.begin(); }
    auto end() const { return objects_.end(); }

private:
    std::list<T> objects_;
};

}  // namespace gfx