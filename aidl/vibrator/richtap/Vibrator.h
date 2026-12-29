/*
 * SPDX-FileCopyrightText: 2025 The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <aidl/android/hardware/vibrator/BnVibrator.h>
#include <aidl/android/hardware/vibrator/FrequencyAccelerationMapEntry.h>

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

namespace aidl {
namespace android {
namespace hardware {
namespace vibrator {

// One target point of a piecewise-linear envelope (PWLE) waveform. The vibrator
// linearly interpolates amplitude and frequency from the previous point to this
// point over timeMillis milliseconds. The first point is typically an
// instantaneous (timeMillis == 0) initial condition.
struct PwlePoint {
    float amplitude = 0.0f;
    float frequencyHz = 0.0f;
    int32_t timeMillis = 0;
};

class Vibrator : public BnVibrator {
  public:
    Vibrator();
    ~Vibrator();

    ndk::ScopedAStatus getCapabilities(int32_t* _aidl_return) override;
    ndk::ScopedAStatus off() override;
    ndk::ScopedAStatus on(int32_t timeoutMs,
                          const std::shared_ptr<IVibratorCallback>& callback) override;
    ndk::ScopedAStatus perform(Effect effect, EffectStrength strength,
                               const std::shared_ptr<IVibratorCallback>& callback,
                               int32_t* _aidl_return) override;
    ndk::ScopedAStatus getSupportedEffects(std::vector<Effect>* _aidl_return) override;
    ndk::ScopedAStatus setAmplitude(float amplitude) override;
    ndk::ScopedAStatus setExternalControl(bool enabled) override;
    ndk::ScopedAStatus getCompositionDelayMax(int32_t* maxDelayMs) override;
    ndk::ScopedAStatus getCompositionSizeMax(int32_t* maxSize) override;
    ndk::ScopedAStatus getSupportedPrimitives(std::vector<CompositePrimitive>* supported) override;
    ndk::ScopedAStatus getPrimitiveDuration(CompositePrimitive primitive,
                                            int32_t* durationMs) override;
    ndk::ScopedAStatus compose(const std::vector<CompositeEffect>& composite,
                               const std::shared_ptr<IVibratorCallback>& callback) override;
    ndk::ScopedAStatus getSupportedAlwaysOnEffects(std::vector<Effect>* _aidl_return) override;
    ndk::ScopedAStatus alwaysOnEnable(int32_t id, Effect effect, EffectStrength strength) override;
    ndk::ScopedAStatus alwaysOnDisable(int32_t id) override;
    ndk::ScopedAStatus getResonantFrequency(float* resonantFreqHz) override;
    ndk::ScopedAStatus getQFactor(float* qFactor) override;
    ndk::ScopedAStatus getFrequencyResolution(float* freqResolutionHz) override;
    ndk::ScopedAStatus getFrequencyMinimum(float* freqMinimumHz) override;
    ndk::ScopedAStatus getBandwidthAmplitudeMap(std::vector<float>* _aidl_return) override;
    ndk::ScopedAStatus getPwlePrimitiveDurationMax(int32_t* durationMs) override;
    ndk::ScopedAStatus getPwleCompositionSizeMax(int32_t* maxSize) override;
    ndk::ScopedAStatus getSupportedBraking(std::vector<Braking>* supported) override;
    ndk::ScopedAStatus composePwle(const std::vector<PrimitivePwle>& composite,
                                   const std::shared_ptr<IVibratorCallback>& callback) override;
    ndk::ScopedAStatus performVendorEffect(
            const VendorEffect& vendorEffect,
            const std::shared_ptr<IVibratorCallback>& callback) override;
    ndk::ScopedAStatus getFrequencyToOutputAccelerationMap(
            std::vector<FrequencyAccelerationMapEntry>* _aidl_return) override;
    ndk::ScopedAStatus getPwleV2PrimitiveDurationMaxMillis(int32_t* durationMs) override;
    ndk::ScopedAStatus getPwleV2CompositionSizeMax(int32_t* maxSize) override;
    ndk::ScopedAStatus getPwleV2PrimitiveDurationMinMillis(int32_t* durationMs) override;
    ndk::ScopedAStatus composePwleV2(const CompositePwleV2& composite,
                                     const std::shared_ptr<IVibratorCallback>& callback) override;

  private:
    void cancelComposition();
    void stopPwleStream();
    void startPwleStream(std::vector<PwlePoint> points,
                         const std::shared_ptr<IVibratorCallback>& callback);
    void runPwleStream(const std::vector<PwlePoint>& points,
                       const std::shared_ptr<IVibratorCallback>& callback);
    void initFrequencyProfile();

    std::atomic<uint64_t> mCompositionSeq{0};
    std::atomic<uint8_t> mAmplitude{0xff};
    std::mutex mCancelMutex;
    std::condition_variable mCancelCv;
    std::mutex mCompositionThreadMutex;
    std::thread mCompositionThread;

    // PWLE V2 / frequency-controlled synthesis stream state.
    std::mutex mStreamMutex;
    std::thread mStreamThread;
    std::atomic<bool> mStreamCancel{false};
    std::atomic<bool> mStreamActive{false};
    float mResonantFreqHz{205.0f};
    float mQFactor{11.0f};
    std::vector<FrequencyAccelerationMapEntry> mFrequencyMap;
};

}  // namespace vibrator
}  // namespace hardware
}  // namespace android
}  // namespace aidl
