#ifndef CORE_LIBS_PRX_LIBSCEPAD_PADRUMBLEENVELOPE_HPP
#define CORE_LIBS_PRX_LIBSCEPAD_PADRUMBLEENVELOPE_HPP

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>

// Audio haptics on a rumble motor: a steady haptic hum fades out, changes drive the motor at half strength.
class PadRumbleEnvelope {
    static constexpr float kGain = 0.5f;
    static constexpr float kTimeConstantSeconds = 0.4f;
    std::array<float, 2> baseline{};
    std::chrono::steady_clock::time_point last{};
    bool started = false;

public:
    std::array<std::uint8_t, 2> Apply(std::chrono::steady_clock::time_point now, std::array<std::uint8_t, 2> level) {
        const float seconds = started ? std::chrono::duration<float>(now - last).count() : 0.0f;
        started = true;
        last = now;
        const float follow = 1.0f - std::exp(-std::max(0.0f, seconds) / kTimeConstantSeconds);
        std::array<std::uint8_t, 2> result{};
        for (std::size_t channel = 0; channel < level.size(); ++channel) {
            const float above = std::max(0.0f, static_cast<float>(level[channel]) - baseline[channel]);
            result[channel] = static_cast<std::uint8_t>(std::lround(above * kGain));
            baseline[channel] += (static_cast<float>(level[channel]) - baseline[channel]) * follow;
        }
        return result;
    }
};

#endif
