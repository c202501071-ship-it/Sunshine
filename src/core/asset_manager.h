#pragma once

#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>

namespace gfx {

// Loads text resources once and keeps their contents available for the engine's lifetime.
class AssetManager {
public:
    const std::string& loadText(const std::filesystem::path& path) {
        const std::string key = path.lexically_normal().generic_string();
        const auto cached = textAssets_.find(key);
        if (cached != textAssets_.end()) {
            return cached->second;
        }

        std::ifstream file(path, std::ios::binary);
        if (!file) {
            throw std::runtime_error("Unable to load text asset: " + key);
        }
        std::string contents{std::istreambuf_iterator<char>(file),
                             std::istreambuf_iterator<char>()};
        return textAssets_.emplace(key, std::move(contents)).first->second;
    }

    void clear() { textAssets_.clear(); }
    std::size_t size() const { return textAssets_.size(); }

private:
    std::unordered_map<std::string, std::string> textAssets_;
};

}  // namespace gfx