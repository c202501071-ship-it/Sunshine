#include "core/audio_manager.h"

#include <array>
#include <cstddef>

#include <miniaudio.h>

namespace gfx {
namespace {

constexpr std::size_t kCueCount = static_cast<std::size_t>(SoundCue::Count);
constexpr std::size_t kOneShotVoices = 3;

struct CueDefinition {
    const char* file;
    bool loops;
    float volume;
};

constexpr std::array<CueDefinition, kCueCount> kCues{{
        {"assets/audio/bug_removed.wav", false, 0.75f},
        {"assets/audio/plant_damaged.wav", false, 0.62f},
        {"assets/audio/lens_placed.wav", false, 0.7f},
        {"assets/audio/lens_removed.wav", false, 0.65f},
        {"assets/audio/lens_rotated.wav", false, 0.42f},
        {"assets/audio/plant_growing.wav", true, 0.22f},
        {"assets/audio/weed_growing.wav", true, 0.2f},
        {"assets/audio/plant_curing.wav", true, 0.2f},
        {"assets/audio/plant_cured.wav", false, 0.75f},
        {"assets/audio/plant_fully_grown.wav", false, 0.75f},
        {"assets/audio/ui_button.wav", false, 0.55f},
        {"assets/audio/game_won.wav", false, 0.8f},
        {"assets/audio/game_lost.wav", false, 0.75f},
}};

}  // namespace

struct AudioManager::Impl {
    ma_engine engine{};
    bool engineInitialized = false;
    std::array<std::array<ma_sound, kOneShotVoices>, kCueCount> sounds{};
    std::array<std::array<bool, kOneShotVoices>, kCueCount> soundInitialized{};
    std::array<std::size_t, kCueCount> nextVoice{};

    Impl() {
        if (ma_engine_init(nullptr, &engine) != MA_SUCCESS) {
            return;
        }
        engineInitialized = true;

        for (std::size_t cue = 0; cue < kCueCount; ++cue) {
            const std::size_t voiceCount = kCues[cue].loops ? 1 : kOneShotVoices;
            for (std::size_t voice = 0; voice < voiceCount; ++voice) {
                if (ma_sound_init_from_file(&engine, kCues[cue].file, MA_SOUND_FLAG_DECODE,
                                            nullptr, nullptr, &sounds[cue][voice]) != MA_SUCCESS) {
                    continue;
                }
                soundInitialized[cue][voice] = true;
                ma_sound_set_volume(&sounds[cue][voice], kCues[cue].volume);
                if (kCues[cue].loops) {
                    ma_sound_set_looping(&sounds[cue][voice], MA_TRUE);
                }
            }
        }
    }

    ~Impl() {
        if (!engineInitialized) {
            return;
        }
        for (std::size_t cue = 0; cue < kCueCount; ++cue) {
            for (std::size_t voice = 0; voice < kOneShotVoices; ++voice) {
                if (soundInitialized[cue][voice]) {
                    ma_sound_uninit(&sounds[cue][voice]);
                }
            }
        }
        ma_engine_uninit(&engine);
    }

    void play(SoundCue cue) {
        const std::size_t index = static_cast<std::size_t>(cue);
        if (!engineInitialized || index >= kCueCount || kCues[index].loops) {
            return;
        }

        for (std::size_t attempt = 0; attempt < kOneShotVoices; ++attempt) {
            const std::size_t voice = (nextVoice[index] + attempt) % kOneShotVoices;
            if (!soundInitialized[index][voice]) {
                continue;
            }
            nextVoice[index] = (voice + 1) % kOneShotVoices;
            ma_sound_stop(&sounds[index][voice]);
            ma_sound_seek_to_pcm_frame(&sounds[index][voice], 0);
            ma_sound_start(&sounds[index][voice]);
            return;
        }
    }

    void setLoop(SoundCue cue, bool enabled) {
        const std::size_t index = static_cast<std::size_t>(cue);
        if (!engineInitialized || index >= kCueCount || !kCues[index].loops ||
            !soundInitialized[index][0]) {
            return;
        }

        ma_sound& sound = sounds[index][0];
        if (enabled && !ma_sound_is_playing(&sound)) {
            ma_sound_seek_to_pcm_frame(&sound, 0);
            ma_sound_start(&sound);
        } else if (!enabled && ma_sound_is_playing(&sound)) {
            ma_sound_stop(&sound);
            ma_sound_seek_to_pcm_frame(&sound, 0);
        }
    }
};

AudioManager::AudioManager() : impl_(std::make_unique<Impl>()) {}

AudioManager::~AudioManager() = default;

bool AudioManager::available() const {
    return impl_ && impl_->engineInitialized;
}

void AudioManager::play(SoundCue cue) {
    if (impl_) {
        impl_->play(cue);
    }
}

void AudioManager::setLoop(SoundCue cue, bool enabled) {
    if (impl_) {
        impl_->setLoop(cue, enabled);
    }
}

void AudioManager::stopLoops() {
    setLoop(SoundCue::PlantGrowing, false);
    setLoop(SoundCue::WeedGrowing, false);
    setLoop(SoundCue::PlantCuring, false);
}

}  // namespace gfx