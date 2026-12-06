#include "prx/libScePad/include/PadState.hpp"
#include "prx/libScePad/include/PadAudioHapticQueue.hpp"
#include "prx/libScePad/include/PadRumbleEnvelope.hpp"
#include "prx/libScePad/include/Pad.hpp"
#include "prx/libScePad/include/InputCommandFile.hpp"
#ifndef _WIN32
#include "prx/libScePad/include/PadControl.hpp"
#endif
#include "prx/libkernel/Time/include/Time.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <memory>
#include <mutex>
#include <stdexcept>

namespace {
    struct Quat { float w = 1.0f, x = 0.0f, y = 0.0f, z = 0.0f; };
    constexpr std::uint64_t kLatchExpiry = 100000;
    constexpr std::uint64_t kLatchExpiryLimit = 500000;
    constexpr std::uint32_t kInterceptedButton = 0x80000000;
    constexpr float kTiltTurnRate = 3.0f; // rad/s, about 170 degrees a second
    std::uint64_t injectedTimestamp = 0;

    // The game's last scePadSetTriggerEffect command per trigger, which its state follows.
    struct TriggerEffectCommand {
        std::uint32_t mode = 0;
        std::array<std::uint8_t, 11> data{};
    };

    // scePadGetTriggerEffectState values.
    enum TriggerEffectState : std::int32_t {
        kFeedbackNoForce = 1,
        kFeedbackIsPushing = 2,
        kWeaponNotPressed = 3,
        kWeaponAlmostPressed = 4,
        kWeaponFullyPressed = 5,
        kVibrationNotFiring = 6,
        kVibrationIsFiring = 7,
    };
    // Travel below which a trigger counts as released (analog rest noise).
    constexpr int kTriggerPressedMin = 8;

    // What a DualSense reports for the effect at this travel: 0..255 maps to the effect's positions 0..9.
    std::int32_t EffectState(const TriggerEffectCommand& command, int travel) {
        const int pos = travel * 10 / 256;
        const bool pressed = travel >= kTriggerPressedMin;
        const auto& d = command.data;
        switch (command.mode) {
            case 1: return pressed && d[1] != 0 && pos >= d[0] ? kFeedbackIsPushing : kFeedbackNoForce;
            case 2:
                if (pos >= d[1]) return kWeaponFullyPressed;
                return pos >= d[0] ? kWeaponAlmostPressed : kWeaponNotPressed;
            case 3: return pressed && d[1] != 0 && d[2] != 0 && pos >= d[0] ? kVibrationIsFiring : kVibrationNotFiring;
            case 4: return pressed && d[pos] != 0 ? kFeedbackIsPushing : kFeedbackNoForce;
            case 5: return pressed && pos >= d[0] ? kFeedbackIsPushing : kFeedbackNoForce;
            case 6: return pressed && d[0] != 0 && d[1 + pos] != 0 ? kVibrationIsFiring : kVibrationNotFiring;
            default: return 0;
        }
    }

    struct QueuedInput {
        PadInputState input;
        std::uint64_t timestamp = 0;
    };
    constexpr std::size_t kQueueCapacity = 64;

    struct PadSlot {
        PadInputState state;
        PadOutputState output;
        std::deque<QueuedInput> queue;
        Quat orientation;
        bool injectedTilt = false;
        std::uint64_t lastFuseTime = 0;
        float biasIntegral[3] = {0.0f, 0.0f, 0.0f};
        bool tiltCorrection = true;
        bool angularVelocityDeadband = false;
        std::uint8_t nextTouchId = 0;
        bool prevTouchActive[2] = {false, false};
        std::uint8_t touchIds[2] = {0, 0};
        std::chrono::steady_clock::time_point audioHapticEnd{};
        std::array<std::uint8_t, 2> audioHapticRumble{};
        PadAudioHapticQueue legacyHaptics;
        PadRumbleEnvelope audioHapticEnvelope;
        std::uint64_t timestamp = 0;
        std::uint32_t pressedSinceRead = 0;
        std::uint8_t pressedAnalogL2 = 0;
        std::uint8_t pressedAnalogR2 = 0;
        std::uint64_t pressedAt = 0;
        std::uint64_t lastReadAt = 0;
        std::uint64_t readInterval = 0;
        bool connected = false;
        std::array<TriggerEffectCommand, 2> triggerEffect{};
        std::array<std::uint8_t, 2> triggerTravel{};
    };

    // APS5_PAD_TRACE=1: once a second, what port 0 reported to the guest and through which call.
    struct PadTrace {
        bool enabled = std::getenv("APS5_PAD_TRACE") != nullptr;
        std::uint64_t windowStart = 0;
        unsigned reads = 0;
        unsigned readStates = 0;
        float peakGyro = 0.0f;
        int maxAsked = 0;
        std::size_t maxQueued = 0;
        unsigned returned = 0;

        void Drain(int asked, std::size_t queued, int count) {
            if (!enabled) return;
            maxAsked = std::max(maxAsked, asked);
            maxQueued = std::max(maxQueued, queued);
            returned += static_cast<unsigned>(count);
        }

        void Record(std::uint64_t now, bool viaReadState, const PadData& data, const PadSlot& slot,
                    const Pad::InputCommandFile::Input& injected) {
            if (!enabled) return;
            ++(viaReadState ? readStates : reads);
            peakGyro = std::max(peakGyro, std::sqrt(data.angular_velocity_x * data.angular_velocity_x +
                                                    data.angular_velocity_y * data.angular_velocity_y +
                                                    data.angular_velocity_z * data.angular_velocity_z));
            if (windowStart == 0) windowStart = now;
            if (now - windowStart < 1000000) return;
            std::fprintf(stderr,
                         "[pad] 1s: Read %u (asked up to %d, %u states returned, queue up to %zu) ReadState %u motion %d tilt %d(%u,%u) buttons 0x%x "
                         "orient (%.3f %.3f %.3f %.3f) gyro (%.3f %.3f %.3f) peak %.2f rad/s accel (%.3f %.3f %.3f) "
                         "rumble %u/%u audio %u/%u triggers mode %u/%u fallback %u/%u\n",
                         reads, maxAsked, returned, maxQueued, readStates, slot.output.motionEnabled ? 1 : 0, injected.hasTilt ? 1 : 0,
                         injected.tilt[0], injected.tilt[1], data.buttons, data.orientation_w,
                         data.orientation_x, data.orientation_y, data.orientation_z,
                         data.angular_velocity_x, data.angular_velocity_y, data.angular_velocity_z, peakGyro,
                         data.acceleration_x, data.acceleration_y, data.acceleration_z,
                         slot.output.vibrationLarge, slot.output.vibrationSmall, slot.output.audioVibrationLarge,
                         slot.output.audioVibrationSmall, slot.triggerEffect[0].mode, slot.triggerEffect[1].mode,
                         slot.output.trigger[0].fallback, slot.output.trigger[1].fallback);
            windowStart = now;
            reads = readStates = 0;
            peakGyro = 0.0f;
            maxAsked = 0;
            maxQueued = 0;
            returned = 0;
        }
    };
    PadTrace trace;

    std::mutex stateMutex;
    std::array<PadSlot, PAD_MAX_CONTROLLERS> slots = [] {
        std::array<PadSlot, PAD_MAX_CONTROLLERS> initialSlots{};
        initialSlots[0].connected = true;
        return initialSlots;
    }();
    std::exception_ptr failure;
    bool initialized = false;
#ifndef _WIN32
    std::unique_ptr<Pad::PadControl> control;
#endif
    constexpr float kAngularVelocityDeadband = 0.017453292f;

    bool RefreshAudioHaptics(PadSlot& slot) {
        if (std::chrono::steady_clock::now() >= slot.audioHapticEnd) slot.audioHapticRumble = {};
        const auto legacy = slot.legacyHaptics.Read(sceKernelGetProcessTime());
        const auto rumble = slot.audioHapticEnvelope.Apply(std::chrono::steady_clock::now(),
            {std::max(slot.audioHapticRumble[0], legacy[0]), std::max(slot.audioHapticRumble[1], legacy[1])});
        const auto large = rumble[0];
        const auto small = rumble[1];
        if (slot.output.audioVibrationLarge == large && slot.output.audioVibrationSmall == small) return false;
        slot.output.audioVibrationLarge = large;
        slot.output.audioVibrationSmall = small;
        return true;
    }

    void normalize(Quat& q) {
        const float n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
        if (n < 1e-6f) { q = Quat{}; return; }
        q.w /= n; q.x /= n; q.y /= n; q.z /= n;
    }

    void fuse(PadSlot& slot, float dt, const std::array<float, 3>& accel, const std::array<float, 3>& gyro) {
        float gx = gyro[0], gy = gyro[1], gz = gyro[2];
        const float an = std::sqrt(accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]);
        if (slot.tiltCorrection && an > 1.0f) {
            const float ax = accel[0] / an, ay = accel[1] / an, az = accel[2] / an;
            const float vx = 2.0f * (slot.orientation.x * slot.orientation.y + slot.orientation.w * slot.orientation.z);
            const float vy = slot.orientation.w * slot.orientation.w - slot.orientation.x * slot.orientation.x + slot.orientation.y * slot.orientation.y - slot.orientation.z * slot.orientation.z;
            const float vz = 2.0f * (slot.orientation.y * slot.orientation.z - slot.orientation.w * slot.orientation.x);
            const float ex = ay * vz - az * vy;
            const float ey = az * vx - ax * vz;
            const float ez = ax * vy - ay * vx;
            constexpr float kp = 1.5f;
            constexpr float ki = 0.02f;
            slot.biasIntegral[0] += ki * ex * dt;
            slot.biasIntegral[1] += ki * ey * dt;
            slot.biasIntegral[2] += ki * ez * dt;
            gx += kp * ex + slot.biasIntegral[0];
            gy += kp * ey + slot.biasIntegral[1];
            gz += kp * ez + slot.biasIntegral[2];
        }
        const float hx = 0.5f * gx * dt, hy = 0.5f * gy * dt, hz = 0.5f * gz * dt;
        const Quat q = slot.orientation;
        slot.orientation.w = q.w - q.x * hx - q.y * hy - q.z * hz;
        slot.orientation.x = q.x + q.w * hx + q.y * hz - q.z * hy;
        slot.orientation.y = q.y + q.w * hy - q.x * hz + q.z * hx;
        slot.orientation.z = q.z + q.w * hz + q.x * hy - q.y * hx;
        normalize(slot.orientation);
    }

    // Injected tilt: pitch about the pad's X axis (forward/back), then roll about its Z axis (left/right).
    Quat tiltOrientation(const std::array<std::uint8_t, 2>& tilt) {
        constexpr float kMaxAngle = 0.7853982f;
        const auto angle = [](std::uint8_t value) { return std::clamp((static_cast<int>(value) - 128) / 127.0f, -1.0f, 1.0f) * kMaxAngle; };
        const float pitch = angle(tilt[0]) * 0.5f;
        const float roll = angle(tilt[1]) * 0.5f;
        const Quat qx{std::cos(pitch), std::sin(pitch), 0.0f, 0.0f};
        const Quat qz{std::cos(roll), 0.0f, 0.0f, std::sin(roll)};
        return Quat{qz.w * qx.w, qz.w * qx.x, qz.z * qx.x, qz.z * qx.w};
    }

    // What the accelerometer reads at rest in that orientation: world up (+Y) in the pad's frame.
    std::array<float, 3> gravityIn(const Quat& q) {
        constexpr float g = 9.80665f;
        return {g * 2.0f * (q.x * q.y + q.w * q.z),
                g * (q.w * q.w - q.x * q.x + q.y * q.y - q.z * q.z),
                g * 2.0f * (q.y * q.z - q.w * q.x)};
    }

    // Body-frame angular velocity that turns `from` into `to` over dt seconds.
    std::array<float, 3> angularVelocity(const Quat& from, const Quat& to, float dt) {
        const Quat d{from.w * to.w + from.x * to.x + from.y * to.y + from.z * to.z,
                     from.w * to.x - from.x * to.w - from.y * to.z + from.z * to.y,
                     from.w * to.y + from.x * to.z - from.y * to.w - from.z * to.x,
                     from.w * to.z - from.x * to.y + from.y * to.x - from.z * to.w};
        const float sign = d.w < 0.0f ? -1.0f : 1.0f;
        return {2.0f * sign * d.x / dt, 2.0f * sign * d.y / dt, 2.0f * sign * d.z / dt};
    }

    // At most `maxAngle` radians of the way from `from` to `to`, as a hand turns the pad.
    Quat turnToward(const Quat& from, const Quat& to, float maxAngle) {
        float dot = from.w * to.w + from.x * to.x + from.y * to.y + from.z * to.z;
        const float sign = dot < 0.0f ? -1.0f : 1.0f;
        dot = std::min(std::abs(dot), 1.0f);
        const float angle = 2.0f * std::acos(dot);
        if (angle <= maxAngle || angle < 1e-6f) return to;
        const float half = angle * 0.5f;
        const float t = maxAngle / angle;
        const float a = std::sin((1.0f - t) * half) / std::sin(half);
        const float b = sign * std::sin(t * half) / std::sin(half);
        return Quat{a * from.w + b * to.w, a * from.x + b * to.x, a * from.y + b * to.y, a * from.z + b * to.z};
    }

    void encodeZones(std::uint8_t* dst, std::uint8_t mode, const std::uint8_t* strengths, int count, std::uint8_t frequency) {
        std::uint16_t zones = 0;
        std::uint32_t packed = 0;
        for (int i = 0; i < count && i < 10; ++i) {
            const std::uint8_t s = strengths[i];
            if (s == 0 || s > 8) continue;
            zones |= static_cast<std::uint16_t>(1u << i);
            packed |= static_cast<std::uint32_t>(s - 1) << (i * 3);
        }
        if (zones == 0 || (mode == 0x26 && frequency == 0)) { dst[0] = 0x05; return; }
        dst[0] = mode;
        dst[1] = static_cast<std::uint8_t>(zones & 0xFF);
        dst[2] = static_cast<std::uint8_t>(zones >> 8);
        std::memcpy(dst + 3, &packed, 4);
        dst[9] = frequency;
    }

    std::uint8_t maxOf(const std::uint8_t* v, int n) {
        std::uint8_t m = 0;
        for (int i = 0; i < n; ++i) m = std::max(m, v[i]);
        return m;
    }

    std::uint8_t scaleStrength(std::uint8_t s) {
        return s == 0 ? 0 : static_cast<std::uint8_t>(std::min(255, 32 * std::min<int>(s, 8)));
    }
}

void Pad::Initialize() {
    std::lock_guard lock(stateMutex);
    if (failure) std::rethrow_exception(failure);
    if (!initialized) {
        const std::uint64_t now = sceKernelGetProcessTime();
        for (std::size_t i = 0; i < slots.size(); ++i) {
            slots[i].timestamp = now;
            slots[i].lastFuseTime = now;
            slots[i].queue.clear();
            slots[i].pressedSinceRead = 0;
            slots[i].lastReadAt = 0;
            slots[i].readInterval = 0;
        }
#ifndef _WIN32
        if (const auto* path = std::getenv("APS5_PAD_CONTROL"); path != nullptr && control == nullptr) {
            control = std::make_unique<Pad::PadControl>(path);
        }
#endif
    }
    initialized = true;
}

bool Pad::IsInitialized() {
    std::lock_guard lock(stateMutex);
    return initialized;
}

namespace {
PadData BuildData(PadSlot& slot, const PadInputState& state, std::uint64_t changeTime, std::uint64_t now, const Pad::InputCommandFile::Input& injected, int port) {
    PadData data{};
    const bool intercepted = state.intercepted;
    data.buttons = intercepted ? kInterceptedButton : state.buttons | injected.buttons;
    const auto& sticks = !intercepted && injected.hasSticks ? injected.sticks : state.sticks;
    data.left_stick_x = sticks[0];
    data.left_stick_y = sticks[1];
    data.right_stick_x = sticks[2];
    data.right_stick_y = sticks[3];
    const auto trigger = [&](std::uint8_t analog, std::uint32_t bit) -> std::uint8_t {
        return (!intercepted && (injected.buttons & bit) != 0) || (analog == 0 && (state.buttons & bit) != 0) ? 255 : analog;
    };
    data.analog_buttons_l2 = trigger(state.analogButtonsL2, 0x100);
    data.analog_buttons_r2 = trigger(state.analogButtonsR2, 0x200);
    slot.triggerTravel = {data.analog_buttons_l2, data.analog_buttons_r2};

    const bool live = state.hasMotion && slot.output.motionEnabled;
    const std::array<float, 3> rest{0.0f, 9.80665f, 0.0f};
    const std::array<float, 3>& accel = live ? state.accel : rest;
    std::array<float, 3> gyro = live ? state.gyro : std::array<float, 3>{0.0f, 0.0f, 0.0f};
    if (slot.angularVelocityDeadband) {
        for (float& axis : gyro) {
            if (axis < kAngularVelocityDeadband && axis > -kAngularVelocityDeadband) axis = 0.0f;
        }
    }
    // An injected tilt turns the pad toward it, and back to level once released.
    const bool tilted = !intercepted && slot.output.motionEnabled && (injected.hasTilt || slot.injectedTilt);
    std::array<float, 3> tiltAccel = rest;
    if (tilted) {
        float dt = slot.lastFuseTime != 0 && now > slot.lastFuseTime ? static_cast<float>(now - slot.lastFuseTime) * 1e-6f : 0.0f;
        dt = std::min(dt, 0.1f);
        const Quat target = injected.hasTilt ? tiltOrientation(injected.tilt) : Quat{};
        const Quat next = turnToward(slot.orientation, target, kTiltTurnRate * dt);
        gyro = dt > 0.0f ? angularVelocity(slot.orientation, next, dt) : std::array<float, 3>{0.0f, 0.0f, 0.0f};
        slot.orientation = next;
        tiltAccel = gravityIn(next);
        slot.biasIntegral[0] = slot.biasIntegral[1] = slot.biasIntegral[2] = 0.0f;
    } else if (live) {
        float dt = slot.lastFuseTime != 0 && now > slot.lastFuseTime ? static_cast<float>(now - slot.lastFuseTime) * 1e-6f : 0.0f;
        dt = std::min(dt, 0.1f);
        fuse(slot, dt, accel, gyro);
    } else {
        slot.orientation = Quat{};
        slot.biasIntegral[0] = slot.biasIntegral[1] = slot.biasIntegral[2] = 0.0f;
    }
    const bool level = slot.orientation.x == 0.0f && slot.orientation.y == 0.0f && slot.orientation.z == 0.0f;
    slot.injectedTilt = tilted && (injected.hasTilt || !level);
    slot.lastFuseTime = now;
    data.orientation_x = slot.orientation.x;
    data.orientation_y = slot.orientation.y;
    data.orientation_z = slot.orientation.z;
    data.orientation_w = slot.orientation.w;
    constexpr float kGravity = 9.80665f;
    const std::array<float, 3>& reported = tilted ? tiltAccel : accel;
    data.acceleration_x = reported[0] / kGravity;
    data.acceleration_y = reported[1] / kGravity;
    data.acceleration_z = reported[2] / kGravity;
    data.angular_velocity_x = gyro[0];
    data.angular_velocity_y = gyro[1];
    data.angular_velocity_z = gyro[2];

    std::uint8_t connectedCount = 0;
    for (const auto& s : slots) {
        if (s.connected) ++connectedCount;
    }
    data.connected = slot.connected;
    data.connected_count = connectedCount > 0 ? connectedCount : 1;
    data.timestamp = changeTime;

    std::uint8_t touchNum = 0;
    const bool injectedContact = !intercepted && injected.hasTouch;
    if (injectedContact && injected.touchActive) {
        touchNum = 1;
        data.touch_data_touch0_x = injected.touchX;
        data.touch_data_touch0_y = injected.touchY;
        data.touch_data_touch0_id = injected.touchId;
    }
    for (int i = 0; i < 2; ++i) {
        const PadTouchPoint& tp = state.touch[i];
        if (!tp.active) { slot.prevTouchActive[i] = false; continue; }
        if (!slot.prevTouchActive[i]) slot.touchIds[i] = static_cast<std::uint8_t>(slot.nextTouchId++ & 0x7F);
        slot.prevTouchActive[i] = true;
        if (injectedContact) continue;
        if (touchNum == 0) {
            data.touch_data_touch0_x = tp.x; data.touch_data_touch0_y = tp.y; data.touch_data_touch0_id = slot.touchIds[i];
        } else {
            data.touch_data_touch1_x = tp.x; data.touch_data_touch1_y = tp.y; data.touch_data_touch1_id = slot.touchIds[i];
        }
        ++touchNum;
    }
    const bool injectedTouch = !intercepted && (injected.touchLeft || injected.touchRight);
    if (!injectedContact && touchNum == 0 && (state.touchLeft || state.touchRight || injectedTouch)) {
        data.buttons |= 0x100000;
        touchNum = 1;
        data.touch_data_touch0_x = state.touchRight || (!intercepted && injected.touchRight) ? kTouchPadWidth * 3 / 4 : kTouchPadWidth / 4;
        data.touch_data_touch0_y = kTouchPadHeight / 2;
        data.touch_data_touch0_id = 0;
    }
    data.touch_data_touch_num = touchNum;
    return data;
}

Pad::InputCommandFile::Input InjectedInput(std::uint64_t now) {
    static Pad::InputCommandFile commands([] {
#ifdef _WIN32
        const auto* path = _wgetenv(L"APS5_PAD_INPUT_FILE");
#else
        const auto* path = std::getenv("APS5_PAD_INPUT_FILE");
#endif
        return path ? std::filesystem::path(path) : std::filesystem::path{};
    }());
    static Pad::InputCommandFile::Input lastInjected;
    auto injected = commands.Poll(now);
#ifndef _WIN32
    if (control) {
        if (const auto controlled = control->OnRead(); controlled != Pad::InputCommandFile::Input{}) injected = controlled;
    }
#endif
    if (injected != lastInjected) {
        lastInjected = injected;
        slots[0].timestamp = now;
        injectedTimestamp = now;
    }
    return injected;
}

std::uint64_t LatchExpiry(const PadSlot& slot) {
    return std::clamp(slot.readInterval + slot.readInterval / 2, kLatchExpiry, kLatchExpiryLimit);
}
}

PadData Pad::ReadState(int port) {
    if (port < 0 || port >= PAD_MAX_CONTROLLERS) throw std::invalid_argument("Pad: invalid port");
    std::lock_guard lock(stateMutex);
    if (failure) std::rethrow_exception(failure);
    if (!initialized) throw std::runtime_error("Pad: read before initialization");
    const std::uint64_t now = sceKernelGetProcessTime();
    const auto injected = port == 0 ? InjectedInput(now) : Pad::InputCommandFile::Input{};
    auto& slot = slots[port];
    PadData data = BuildData(slot, slot.state, slot.timestamp, now, injected, port);
    if (port == 0) trace.Record(now, true, data, slot, injected);
    if (slot.pressedSinceRead != 0 && now - slot.pressedAt <= LatchExpiry(slot)) {
        data.buttons |= slot.pressedSinceRead;
        if (slot.pressedSinceRead & 0x100u) data.analog_buttons_l2 = std::max(data.analog_buttons_l2, slot.pressedAnalogL2);
        if (slot.pressedSinceRead & 0x200u) data.analog_buttons_r2 = std::max(data.analog_buttons_r2, slot.pressedAnalogR2);
    }
    slot.pressedSinceRead = 0;
    if (slot.lastReadAt != 0) slot.readInterval = now - slot.lastReadAt;
    slot.lastReadAt = now;
    return data;
}

int Pad::Read(PadData* data, int num, int port) {
    if (data == nullptr || num <= 0) throw std::invalid_argument("Pad: invalid read buffer");
    if (port < 0 || port >= PAD_MAX_CONTROLLERS) throw std::invalid_argument("Pad: invalid port");
    std::lock_guard lock(stateMutex);
    if (failure) std::rethrow_exception(failure);
    if (!initialized) throw std::runtime_error("Pad: read before initialization");
    auto& slot = slots[port];
    slot.pressedSinceRead = 0;
    const std::uint64_t now = sceKernelGetProcessTime();
    const auto injected = port == 0 ? InjectedInput(now) : Pad::InputCommandFile::Input{};
    if (port == 0) trace.Drain(num, slot.queue.size(), slot.queue.empty() ? 1 : static_cast<int>(std::min<std::size_t>(num, slot.queue.size())));
    if (slot.queue.empty()) {
        data[0] = BuildData(slot, slot.state, slot.timestamp, now, injected, port);
        if (port == 0) trace.Record(now, false, data[0], slot, injected);
        return 1;
    }
    int count = 0;
    while (count < num && !slot.queue.empty()) {
        const QueuedInput& entry = slot.queue.front();
        data[count++] = BuildData(slot, entry.input, port == 0 ? std::max(entry.timestamp, injectedTimestamp) : entry.timestamp, now, injected, port);
        slot.queue.pop_front();
    }
    if (port == 0) trace.Record(now, false, data[count - 1], slot, injected);
    return count;
}

void Pad::SetVibration(int port, std::uint8_t large, std::uint8_t small) {
    if (port < 0 || port >= PAD_MAX_CONTROLLERS) return;
    std::lock_guard lock(stateMutex);
    auto& output = slots[port].output;
    if (output.vibrationLarge == large && output.vibrationSmall == small) return;
    output.vibrationLarge = large;
    output.vibrationSmall = small;
    ++output.sequence;
}

void Pad::SetVibration(std::uint8_t large, std::uint8_t small) {
    SetVibration(0, large, small);
}

void Pad::SetVibrationMode(int port, int mode) {
    if (port < 0 || port >= PAD_MAX_CONTROLLERS) return;
    std::lock_guard lock(stateMutex);
    auto& output = slots[port].output;
    if (output.vibrationMode == mode) return;
    output.vibrationMode = mode;
    ++output.sequence;
}

void Pad::SetVibrationMode(int mode) {
    SetVibrationMode(0, mode);
}

void Pad::SetLightBar(int port, bool valid, std::uint8_t r, std::uint8_t g, std::uint8_t b) {
    if (port < 0 || port >= PAD_MAX_CONTROLLERS) return;
    std::lock_guard lock(stateMutex);
    auto& output = slots[port].output;
    output.lightBarValid = valid;
    output.lightBar[0] = r;
    output.lightBar[1] = g;
    output.lightBar[2] = b;
    ++output.sequence;
}

void Pad::SetLightBar(bool valid, std::uint8_t r, std::uint8_t g, std::uint8_t b) {
    SetLightBar(0, valid, r, g, b);
}

void Pad::SetTriggerCommand(int port, int trigger, const std::uint8_t* command) {
    if (port < 0 || port >= PAD_MAX_CONTROLLERS || trigger < 0 || trigger > 1 || command == nullptr) return;
    std::uint32_t mode = 0;
    std::memcpy(&mode, command, 4);
    const std::uint8_t* p = command + 8;
    PadTriggerRequest req;
    req.mode = mode;
    req.effect[0] = 0x05;
    // Only vibration effects (3, 6) fall back to trigger rumble; resistance has no rumble equivalent.
    switch (mode) {
        case 1: {
            std::uint8_t strengths[10] = {};
            if (p[0] <= 9 && p[1] >= 1 && p[1] <= 8) for (int i = p[0]; i < 10; ++i) strengths[i] = p[1];
            encodeZones(req.effect, 0x21, strengths, 10, 0);
            break;
        }
        case 2: {
            if (p[0] >= 2 && p[0] <= 7 && p[1] > p[0] && p[1] <= 8 && p[2] >= 1 && p[2] <= 8) {
                const std::uint16_t zones = static_cast<std::uint16_t>((1u << p[0]) | (1u << p[1]));
                req.effect[0] = 0x25;
                req.effect[1] = static_cast<std::uint8_t>(zones & 0xFF);
                req.effect[2] = static_cast<std::uint8_t>(zones >> 8);
                req.effect[3] = static_cast<std::uint8_t>(p[2] - 1);
            }
            break;
        }
        case 3: {
            std::uint8_t strengths[10] = {};
            if (p[0] <= 9 && p[1] >= 1 && p[1] <= 8) for (int i = p[0]; i < 10; ++i) strengths[i] = p[1];
            encodeZones(req.effect, 0x26, strengths, 10, p[2]);
            req.fallback = scaleStrength(p[1]);
            break;
        }
        case 4:
            encodeZones(req.effect, 0x21, p, 10, 0);
            break;
        case 5: {
            std::uint8_t strengths[10] = {};
            if (p[0] <= 8 && p[1] > p[0] && p[1] <= 9 && p[2] >= 1 && p[2] <= 8 && p[3] >= 1 && p[3] <= 8) {
                const int dist = p[1] - p[0];
                for (int i = p[0]; i < 10; ++i)
                    strengths[i] = i <= p[1] ? static_cast<std::uint8_t>(std::lround(p[2] + (p[3] - p[2]) * (i - p[0]) / static_cast<double>(dist))) : p[3];
            }
            encodeZones(req.effect, 0x21, strengths, 10, 0);
            break;
        }
        case 6:
            encodeZones(req.effect, 0x26, p + 1, 10, p[0]);
            req.fallback = p[0] == 0 ? 0 : scaleStrength(maxOf(p + 1, 10));
            break;
        default: break;
    }
    req.valid = req.effect[0] != 0x05;
    if (!req.valid) req.fallback = 0;
    std::lock_guard lock(stateMutex);
    auto& effect = slots[port].triggerEffect[trigger];
    effect.mode = mode;
    std::memcpy(effect.data.data(), p, effect.data.size());
    auto& output = slots[port].output;
    output.trigger[trigger] = req;
    output.triggerTouched = true;
    ++output.sequence;
}

void Pad::GetTriggerEffectState(int port, std::int32_t* state) {
    if (port < 0 || port >= PAD_MAX_CONTROLLERS || state == nullptr) return;
    std::lock_guard lock(stateMutex);
    const auto& slot = slots[port];
    for (int trigger = 0; trigger < 2; ++trigger) state[trigger] = EffectState(slot.triggerEffect[trigger], slot.triggerTravel[trigger]);
}

void Pad::SetTriggerCommand(int trigger, const std::uint8_t* command) {
    SetTriggerCommand(0, trigger, command);
}

void Pad::ResetOrientation(int port) {
    if (port < 0 || port >= PAD_MAX_CONTROLLERS) return;
    std::lock_guard lock(stateMutex);
    slots[port].orientation = Quat{};
    slots[port].biasIntegral[0] = slots[port].biasIntegral[1] = slots[port].biasIntegral[2] = 0.0f;
}

void Pad::SetTiltCorrection(int port, bool enabled) {
    if (port < 0 || port >= PAD_MAX_CONTROLLERS) return;
    std::lock_guard lock(stateMutex);
    slots[port].tiltCorrection = enabled;
    slots[port].biasIntegral[0] = slots[port].biasIntegral[1] = slots[port].biasIntegral[2] = 0.0f;
}

void Pad::SetTiltCorrection(bool enabled) {
    SetTiltCorrection(0, enabled);
}

void Pad::SetAngularVelocityDeadband(int port, bool enabled) {
    if (port < 0 || port >= PAD_MAX_CONTROLLERS) return;
    std::lock_guard lock(stateMutex);
    slots[port].angularVelocityDeadband = enabled;
}

void Pad::SetAngularVelocityDeadband(bool enabled) {
    SetAngularVelocityDeadband(0, enabled);
}

void Pad::SetMotionEnabled(int port, bool enabled) {
    if (port < 0 || port >= PAD_MAX_CONTROLLERS) return;
    std::lock_guard lock(stateMutex);
    auto& output = slots[port].output;
    if (output.motionEnabled == enabled) return;
    output.motionEnabled = enabled;
    ++output.sequence;
}

void Pad::SetMotionEnabled(bool enabled) {
    SetMotionEnabled(0, enabled);
}

void Pad::SetConnected(int port, bool connected) {
    if (port < 0 || port >= PAD_MAX_CONTROLLERS) return;
    std::lock_guard lock(stateMutex);
    slots[port].connected = connected;
}

bool Pad::IsConnected(int port) {
    if (port < 0 || port >= PAD_MAX_CONTROLLERS) return false;
    std::lock_guard lock(stateMutex);
    return slots[port].connected;
}

extern "C" void PadPublishInputForPort_nid_postfix(int port, const PadInputState& input) {
    if (port < 0 || port >= PAD_MAX_CONTROLLERS) return;
    std::lock_guard lock(stateMutex);
    if (failure) std::rethrow_exception(failure);
    auto& slot = slots[port];
    if (slot.state.buttons == input.buttons && slot.state.sticks == input.sticks &&
        slot.state.analogButtonsL2 == input.analogButtonsL2 && slot.state.analogButtonsR2 == input.analogButtonsR2 &&
        slot.state.touchLeft == input.touchLeft && slot.state.touchRight == input.touchRight &&
        slot.state.hasMotion == input.hasMotion && slot.state.accel == input.accel && slot.state.gyro == input.gyro &&
        slot.state.touch == input.touch && slot.state.deviceKind == input.deviceKind && slot.state.intercepted == input.intercepted) return;
    if (input.intercepted) {
        slot.pressedSinceRead = 0;
        if (!slot.state.intercepted) slot.queue.clear();
    }
    const std::uint32_t pressed = input.buttons & ~slot.state.buttons;
    slot.timestamp = sceKernelGetProcessTime();
    if (pressed != 0) {
        if (slot.pressedSinceRead != 0 && slot.timestamp - slot.pressedAt > LatchExpiry(slot)) slot.pressedSinceRead = 0;
        slot.pressedSinceRead |= pressed;
        slot.pressedAt = slot.timestamp;
        if (pressed & 0x100u) slot.pressedAnalogL2 = input.analogButtonsL2;
        if (pressed & 0x200u) slot.pressedAnalogR2 = input.analogButtonsR2;
    }
    slot.state = input;
    if (slot.queue.size() == kQueueCapacity) slot.queue.pop_front();
    slot.queue.push_back({input, slot.timestamp});
}

extern "C" void PadPublishInput_nid_postfix(const PadInputState& input) {
    PadPublishInputForPort_nid_postfix(0, input);
}

extern "C" void PadReportInputFailure_nid_postfix(std::exception_ptr error) {
    if (!error) throw std::invalid_argument("Pad: missing input failure");
    std::lock_guard lock(stateMutex);
    if (!failure) failure = error;
}

extern "C" bool PadFetchOutputForPort_nid_postfix(int port, std::uint32_t* seenSequence, PadOutputState* out) {
    if (port < 0 || port >= PAD_MAX_CONTROLLERS) return false;
    std::lock_guard lock(stateMutex);
    auto& slot = slots[port];
    if (RefreshAudioHaptics(slot)) ++slot.output.sequence;
    if (seenSequence == nullptr || out == nullptr || *seenSequence == slot.output.sequence) return false;
    *seenSequence = slot.output.sequence;
    *out = slot.output;
    return true;
}

extern "C" bool PadFetchOutput_nid_postfix(std::uint32_t* seenSequence, PadOutputState* out) {
    return PadFetchOutputForPort_nid_postfix(0, seenSequence, out);
}

extern "C" void PadSubmitAudioHapticsForPort_nid_postfix(int port, std::uint8_t large, std::uint8_t small) {
    if (port < 0 || port >= PAD_MAX_CONTROLLERS) return;
    std::lock_guard lock(stateMutex);
    if (large == 0 && small == 0) return;
    const auto now = std::chrono::steady_clock::now();
    auto& slot = slots[port];
    if (now >= slot.audioHapticEnd) slot.audioHapticRumble = {};
    slot.audioHapticRumble[0] = std::max(slot.audioHapticRumble[0], large);
    slot.audioHapticRumble[1] = std::max(slot.audioHapticRumble[1], small);
    slot.audioHapticEnd = now + std::chrono::milliseconds(80);
    static_cast<void>(RefreshAudioHaptics(slot));
    ++slot.output.sequence;
}

extern "C" void PadQueueLegacyAudioHaptics_nid_postfix(int source, std::uint64_t begin, std::uint64_t end, std::uint8_t large, std::uint8_t small) {
    std::lock_guard lock(stateMutex);
    slots[0].legacyHaptics.Queue(source, begin, end, large, small);
    if (RefreshAudioHaptics(slots[0])) ++slots[0].output.sequence;
}

extern "C" void PadClearLegacyAudioHaptics_nid_postfix(int source) {
    std::lock_guard lock(stateMutex);
    slots[0].legacyHaptics.Clear(source);
    if (RefreshAudioHaptics(slots[0])) ++slots[0].output.sequence;
}

extern "C" void PadSubmitAudioHaptics_nid_postfix(std::uint8_t large, std::uint8_t small) {
    PadSubmitAudioHapticsForPort_nid_postfix(0, large, small);
}

extern "C" void PadSetPortConnected_nid_postfix(int port, bool connected) {
    Pad::SetConnected(port, connected);
}
