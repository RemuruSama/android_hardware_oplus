/*
 * SPDX-FileCopyrightText: 2025 The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include "Vibrator.h"

#include <cutils/properties.h>
#include <inttypes.h>
#include <log/log.h>

#ifdef USE_RICHTAP_V4_EFFECTS
#include <algorithm>
#include <chrono>
#include <cmath>
#endif
#include <thread>

#include "aac_vibra_function.h"

#define RICHTAP_LIGHT_STRENGTH 69
#define RICHTAP_MEDIUM_STRENGTH 89
#define RICHTAP_STRONG_STRENGTH 99

#ifdef USE_RICHTAP_V4_EFFECTS
// RichTap v4 (aac_richtap.config) prebaked table: 0x1000 (28ms heavy) .. 0x100a (10ms micro-tick)
#define RICHTAP_EFFECT_MAX_HEAVY 0x1000   // 28ms strongest heavy click
#define RICHTAP_EFFECT_SLOW_RISE 0x1001   // 26ms deep thud / slow rise
#define RICHTAP_EFFECT_SPIN 0x1004        // 19ms spin / soft detent
#define RICHTAP_EFFECT_QUICK_RISE 0x1006  // 20ms quick rise / pop
#define RICHTAP_EFFECT_CLICK 0x1007       // 14ms crisp click
#define RICHTAP_EFFECT_POP 0x1008         // 13ms crisp micro-detent / tick
#define RICHTAP_EFFECT_MICRO_TICK 0x100a  // 10ms tight micro-tick
#define COMPOSE_DELAY_MAX_MS 1000
#define COMPOSE_SIZE_MAX 128

namespace {

using aidl::android::hardware::vibrator::CompositePrimitive;
using aidl::android::hardware::vibrator::Effect;

bool mapPrimitive(CompositePrimitive primitive, uint32_t* effectId, int32_t* durationMs) {
    switch (primitive) {
        case CompositePrimitive::CLICK:
            *effectId = RICHTAP_EFFECT_CLICK;
            *durationMs = 14;
            return true;
        case CompositePrimitive::THUD:
            *effectId = RICHTAP_EFFECT_SLOW_RISE;
            *durationMs = 26;
            return true;
        case CompositePrimitive::SPIN:
            *effectId = RICHTAP_EFFECT_SPIN;
            *durationMs = 19;
            return true;
        case CompositePrimitive::QUICK_RISE:
            *effectId = RICHTAP_EFFECT_QUICK_RISE;
            *durationMs = 20;
            return true;
        case CompositePrimitive::SLOW_RISE:
            *effectId = RICHTAP_EFFECT_SLOW_RISE;
            *durationMs = 26;
            return true;
        case CompositePrimitive::QUICK_FALL:
            *effectId = RICHTAP_EFFECT_POP;
            *durationMs = 13;
            return true;
        case CompositePrimitive::LIGHT_TICK:
            *effectId = RICHTAP_EFFECT_POP;
            *durationMs = 13;
            return true;
        case CompositePrimitive::LOW_TICK:
            *effectId = RICHTAP_EFFECT_POP;
            // Report 4ms so continuous slider drag textures (5x LOW_TICK) trigger
            // cleanly every ~20ms (proportional to finger speed) instead of sparse bursts.
            *durationMs = 4;
            return true;
        default:
            return false;
    }
}

int32_t scaleToStrength(float scale __unused) {
    // Use STRONG waveform profile as crisp baseline and let hardware gain (setAmplitude)
    // control perceived intensity smoothly without weak attenuation.
    return RICHTAP_STRONG_STRENGTH;
}

uint8_t scaleToAmplitude(float scale) {
    float clamped = std::clamp(scale, 0.0f, 1.0f);
    // Balanced stock-like tactile curve (~80%..100% hardware gain) so slider detents
    // feel crisp and clearly noticeable while preserving strong contrast at bookends.
    int amp = static_cast<int>(std::lround(190.0f + std::pow(clamped, 0.5f) * 65.0f));
    return static_cast<uint8_t>(std::clamp(amp, 190, 255));
}

}  // namespace
#endif  // USE_RICHTAP_V4_EFFECTS

namespace aidl {
namespace android {
namespace hardware {
namespace vibrator {

Vibrator::Vibrator() {
    uint32_t deviceType = 0;

    int32_t ret = aac_vibra_init(&deviceType);
    if (ret) {
        ALOGE("AAC init failed: %d\n", ret);
        return;
    }

    aac_vibra_looper_start();

    ALOGI("AAC init success: %u\n", deviceType);
}

#ifdef USE_RICHTAP_V4_EFFECTS
Vibrator::~Vibrator() {
    cancelComposition();
}

void Vibrator::cancelComposition() {
    {
        std::lock_guard<std::mutex> lock(mCancelMutex);
        mCompositionSeq.fetch_add(1, std::memory_order_release);
    }
    mCancelCv.notify_all();
}
#endif

ndk::ScopedAStatus Vibrator::getCapabilities(int32_t* _aidl_return) {
    *_aidl_return = IVibrator::CAP_ON_CALLBACK | IVibrator::CAP_PERFORM_CALLBACK |
                    IVibrator::CAP_AMPLITUDE_CONTROL;
#ifdef USE_RICHTAP_V4_EFFECTS
    *_aidl_return |= IVibrator::CAP_COMPOSE_EFFECTS;
#endif

    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::off() {
#ifdef USE_RICHTAP_V4_EFFECTS
    cancelComposition();
#endif

    int32_t ret = aac_vibra_off();
    if (ret) {
        ALOGE("AAC off failed: %d\n", ret);
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_SERVICE_SPECIFIC));
    }

    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::on(int32_t timeoutMs,
                                const std::shared_ptr<IVibratorCallback>& callback) {
#ifdef USE_RICHTAP_V4_EFFECTS
    cancelComposition();
    aac_vibra_setAmplitude(mAmplitude.load(std::memory_order_acquire));
#endif

    int32_t ret = aac_vibra_looper_on(timeoutMs);
    if (ret < 0) {
        ALOGE("AAC on failed: %d\n", ret);
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_SERVICE_SPECIFIC));
    }

    if (callback != nullptr) {
        std::thread([=] {
            usleep(ret * 1000);
            callback->onComplete();
        }).detach();
    }

    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::perform(Effect effect, EffectStrength es,
                                     const std::shared_ptr<IVibratorCallback>& callback,
                                     int32_t* _aidl_return) {
    int32_t strength;
    uint32_t effectId;
#ifdef USE_RICHTAP_V4_EFFECTS
    bool isDoubleClick = false;

    switch (effect) {
        case Effect::CLICK:
            effectId = RICHTAP_EFFECT_CLICK;
            break;
        case Effect::DOUBLE_CLICK:
            effectId = RICHTAP_EFFECT_CLICK;
            isDoubleClick = true;
            break;
        case Effect::TICK:
            effectId = RICHTAP_EFFECT_MICRO_TICK;
            break;
        case Effect::THUD:
            effectId = RICHTAP_EFFECT_SLOW_RISE;
            break;
        case Effect::POP:
            effectId = RICHTAP_EFFECT_QUICK_RISE;
            break;
        case Effect::HEAVY_CLICK:
            effectId = RICHTAP_EFFECT_MAX_HEAVY;
            break;
        case Effect::TEXTURE_TICK:
            effectId = RICHTAP_EFFECT_MICRO_TICK;
            break;
        default:
            return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
    }
#else
    if (effect < Effect::CLICK || effect > Effect::HEAVY_CLICK)
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
    effectId = static_cast<uint32_t>(effect);
#endif

    switch (es) {
        case EffectStrength::LIGHT:
            strength = RICHTAP_LIGHT_STRENGTH;
            break;
        case EffectStrength::MEDIUM:
            strength = RICHTAP_MEDIUM_STRENGTH;
            break;
        case EffectStrength::STRONG:
            strength = RICHTAP_STRONG_STRENGTH;
            break;
        default:
            return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
    }

#ifdef USE_RICHTAP_V4_EFFECTS
    cancelComposition();
    uint8_t performAmp = 0xff;
    if (es == EffectStrength::LIGHT) {
        performAmp = 210;
    } else if (es == EffectStrength::MEDIUM) {
        performAmp = 235;
    }
    aac_vibra_setAmplitude(performAmp);

    if (isDoubleClick) {
        uint64_t seq;
        {
            std::lock_guard<std::mutex> lock(mCancelMutex);
            seq = mCompositionSeq.fetch_add(1, std::memory_order_release) + 1;
        }
        mCancelCv.notify_all();

        int32_t firstMs = aac_vibra_looper_prebaked_effect(effectId, strength);
        if (firstMs < 0) {
            ALOGE("AAC perform double click failed: %d\n", firstMs);
            return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_SERVICE_SPECIFIC));
        }
        constexpr int32_t kDoubleClickGapMs = 60;
        int32_t totalMs = firstMs + kDoubleClickGapMs + firstMs;

        std::thread([this, effectId, strength, firstMs, callback, seq] {
            std::unique_lock<std::mutex> lock(mCancelMutex);
            if (mCancelCv.wait_for(
                        lock, std::chrono::milliseconds(firstMs + kDoubleClickGapMs),
                        [&] { return mCompositionSeq.load(std::memory_order_acquire) != seq; })) {
                return;
            }
            lock.unlock();

            int32_t secondMs = aac_vibra_looper_prebaked_effect(effectId, strength);
            int32_t waitMs = secondMs > 0 ? secondMs : firstMs;
            lock.lock();
            if (mCancelCv.wait_for(lock, std::chrono::milliseconds(waitMs), [&] {
                    return mCompositionSeq.load(std::memory_order_acquire) != seq;
                })) {
                return;
            }
            if (callback != nullptr) {
                callback->onComplete();
            }
        }).detach();

        *_aidl_return = totalMs;
        return ndk::ScopedAStatus::ok();
    }
#endif

    int32_t ret = aac_vibra_looper_prebaked_effect(effectId, strength);
    if (ret < 0) {
        ALOGE("AAC perform failed: %d\n", ret);
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_SERVICE_SPECIFIC));
    }

    if (callback != nullptr) {
        std::thread([=] {
            usleep(ret * 1000);
            callback->onComplete();
        }).detach();
    }

    *_aidl_return = ret;

    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::getSupportedEffects(std::vector<Effect>* _aidl_return) {
#ifdef USE_RICHTAP_V4_EFFECTS
    *_aidl_return = {Effect::CLICK, Effect::DOUBLE_CLICK, Effect::TICK,        Effect::THUD,
                     Effect::POP,   Effect::HEAVY_CLICK,  Effect::TEXTURE_TICK};
#else
    *_aidl_return = {Effect::CLICK, Effect::DOUBLE_CLICK, Effect::TICK,
                     Effect::THUD,  Effect::POP,          Effect::HEAVY_CLICK};
#endif

    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::setAmplitude(float amplitude) {
    uint8_t tmp = (uint8_t)(amplitude * 0xff);
#ifdef USE_RICHTAP_V4_EFFECTS
    mAmplitude.store(tmp, std::memory_order_release);
#endif

    int32_t ret = aac_vibra_setAmplitude(tmp);
    if (ret) {
        ALOGE("AAC set amplitude failed: %d\n", ret);
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_SERVICE_SPECIFIC));
    }

    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::setExternalControl(bool enabled __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

#ifdef USE_RICHTAP_V4_EFFECTS
ndk::ScopedAStatus Vibrator::getCompositionDelayMax(int32_t* maxDelayMs) {
    *maxDelayMs = COMPOSE_DELAY_MAX_MS;
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::getCompositionSizeMax(int32_t* maxSize) {
    *maxSize = COMPOSE_SIZE_MAX;
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::getSupportedPrimitives(std::vector<CompositePrimitive>* supported) {
    *supported = {
            CompositePrimitive::CLICK,      CompositePrimitive::THUD,
            CompositePrimitive::SPIN,       CompositePrimitive::QUICK_RISE,
            CompositePrimitive::SLOW_RISE,  CompositePrimitive::QUICK_FALL,
            CompositePrimitive::LIGHT_TICK, CompositePrimitive::LOW_TICK,
    };
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::getPrimitiveDuration(CompositePrimitive primitive,
                                                  int32_t* durationMs) {
    uint32_t effectId = 0;
    if (!mapPrimitive(primitive, &effectId, durationMs)) {
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
    }
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::compose(const std::vector<CompositeEffect>& composite,
                                     const std::shared_ptr<IVibratorCallback>& callback) {
    if (composite.empty() || composite.size() > COMPOSE_SIZE_MAX) {
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_ILLEGAL_ARGUMENT));
    }

    for (const auto& e : composite) {
        if (e.delayMs < 0 || e.delayMs > COMPOSE_DELAY_MAX_MS || e.scale < 0.0f || e.scale > 1.0f) {
            return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_ILLEGAL_ARGUMENT));
        }
        if (e.primitive != CompositePrimitive::NOOP) {
            uint32_t effectId = 0;
            int32_t durationMs = 0;
            if (!mapPrimitive(e.primitive, &effectId, &durationMs)) {
                return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
            }
        }
    }

    // AOSP SliderHapticFeedbackProvider emits bursts of 5 identical zero-delay LOW_TICKs
    // per slider detent, which causes audible stutter on discrete RTP playback. Collapse
    // a pure zero-delay LOW_TICK burst into a single crisp micro-detent tick.
    std::vector<CompositeEffect> effectiveComposite = composite;
    bool isSliderBurst =
            effectiveComposite.size() > 1 &&
            std::all_of(effectiveComposite.begin(), effectiveComposite.end(),
                        [](const CompositeEffect& e) {
                            return e.primitive == CompositePrimitive::LOW_TICK && e.delayMs == 0;
                        });
    if (isSliderBurst) {
        effectiveComposite.resize(1);
    }

    uint64_t seq;
    {
        std::lock_guard<std::mutex> lock(mCancelMutex);
        seq = mCompositionSeq.fetch_add(1, std::memory_order_release) + 1;
    }
    mCancelCv.notify_all();

    std::thread([this, composite = std::move(effectiveComposite), callback, seq, isSliderBurst] {
        for (const auto& e : composite) {
            if (e.delayMs > 0) {
                std::unique_lock<std::mutex> lock(mCancelMutex);
                if (mCancelCv.wait_for(lock, std::chrono::milliseconds(e.delayMs), [&] {
                        return mCompositionSeq.load(std::memory_order_acquire) != seq;
                    })) {
                    return;
                }
            }

            if (mCompositionSeq.load(std::memory_order_acquire) != seq) {
                return;
            }

            if (e.primitive == CompositePrimitive::NOOP || e.scale <= 0.0f) {
                continue;
            }

            uint32_t effectId = 0;
            int32_t durationMs = 0;
            if (!mapPrimitive(e.primitive, &effectId, &durationMs)) {
                continue;
            }

            uint8_t amp;
            int32_t strength;
            if (isSliderBurst) {
                // Preserve exact tuned brightness/volume slider feel.
                amp = scaleToAmplitude(e.scale);
                strength = scaleToStrength(e.scale);
            } else if (e.primitive == CompositePrimitive::LOW_TICK) {
                // Single LOW_TICK (e.g. Recents card scrolling): rounder, gentler medium-edge
                // pulse.
                effectId = RICHTAP_EFFECT_SPIN;
                durationMs = 19;
                amp = static_cast<uint8_t>(std::clamp(
                        static_cast<int>(std::lround(150.0f + e.scale * 30.0f)), 150, 185));
                strength = RICHTAP_MEDIUM_STRENGTH;
            } else if (e.primitive == CompositePrimitive::LIGHT_TICK) {
                amp = static_cast<uint8_t>(std::clamp(
                        static_cast<int>(std::lround(160.0f + e.scale * 35.0f)), 160, 195));
                strength = RICHTAP_STRONG_STRENGTH;
            } else if (e.primitive == CompositePrimitive::CLICK) {
                effectId = RICHTAP_EFFECT_CLICK;
                durationMs = 14;
                if (e.scale > 0.8f) {
                    // Slider bookends / strong click accent
                    amp = scaleToAmplitude(e.scale);
                } else {
                    // Recents / crisp UI click without excessive punch
                    amp = static_cast<uint8_t>(std::clamp(
                            static_cast<int>(std::lround(145.0f + e.scale * 45.0f)), 145, 185));
                }
                strength = RICHTAP_STRONG_STRENGTH;
            } else {
                amp = scaleToAmplitude(e.scale);
                strength = scaleToStrength(e.scale);
            }

            aac_vibra_setAmplitude(amp);
            int32_t ret = aac_vibra_looper_prebaked_effect(effectId, strength);
            int32_t waitMs = ret > 0 ? ret : durationMs;

            std::unique_lock<std::mutex> lock(mCancelMutex);
            if (mCancelCv.wait_for(lock, std::chrono::milliseconds(waitMs), [&] {
                    return mCompositionSeq.load(std::memory_order_acquire) != seq;
                })) {
                return;
            }
        }

        if (mCompositionSeq.load(std::memory_order_acquire) == seq) {
            aac_vibra_setAmplitude(mAmplitude.load(std::memory_order_acquire));
            if (callback != nullptr) {
                callback->onComplete();
            }
        }
    }).detach();

    return ndk::ScopedAStatus::ok();
}
#else
ndk::ScopedAStatus Vibrator::getCompositionDelayMax(int32_t* maxDelayMs __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::getCompositionSizeMax(int32_t* maxSize __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::getSupportedPrimitives(
        std::vector<CompositePrimitive>* supported __unused) {
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::getPrimitiveDuration(CompositePrimitive primitive __unused,
                                                  int32_t* durationMs __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::compose(const std::vector<CompositeEffect>& composite __unused,
                                     const std::shared_ptr<IVibratorCallback>& callback __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}
#endif  // USE_RICHTAP_V4_EFFECTS

ndk::ScopedAStatus Vibrator::getSupportedAlwaysOnEffects(
        std::vector<Effect>* _aidl_return __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::alwaysOnEnable(int32_t id __unused, Effect effect __unused,
                                            EffectStrength strength __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::alwaysOnDisable(int32_t id __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::getResonantFrequency(float* resonantFreqHz __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::getQFactor(float* qFactor __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::getFrequencyResolution(float* freqResolutionHz __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::getFrequencyMinimum(float* freqMinimumHz __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::getBandwidthAmplitudeMap(std::vector<float>* _aidl_return __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::getPwlePrimitiveDurationMax(int32_t* durationMs __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::getPwleCompositionSizeMax(int32_t* maxSize __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::getSupportedBraking(std::vector<Braking>* supported __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::composePwle(const std::vector<PrimitivePwle>& composite __unused,
                                         const std::shared_ptr<IVibratorCallback>& callback
                                                 __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

}  // namespace vibrator
}  // namespace hardware
}  // namespace android
}  // namespace aidl
