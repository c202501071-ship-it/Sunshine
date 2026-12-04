#pragma once

#include <algorithm>
#include <cstddef>
#include <utility>
#include <vector>

namespace gfx {

// Owns one type of runtime object and provides a shared create/remove lifecycle.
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

    template <typename Predicate>
    void removeIf(Predicate predicate) {
        std::erase_if(objects_, predicate);
    }

    void clear() { objects_.clear(); }
    std::size_t size() const { return objects_.size(); }
    bool empty() const { return objects_.empty(); }
    T& operator[](std::size_t index) { return objects_[index]; }
    const T& operator[](std::size_t index) const { return objects_[index]; }

    auto begin() { return objects_.begin(); }
    auto end() { return objects_.end(); }
    auto begin() const { return objects_.begin(); }
    auto end() const { return objects_.end(); }

private:
    std::vector<T> objects_;
};

}  // namespace gfx