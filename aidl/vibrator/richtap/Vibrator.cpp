/*
 * SPDX-FileCopyrightText: 2025 The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include "Vibrator.h"

#include <cutils/properties.h>
#include <inttypes.h>
#include <log/log.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <memory>
#include <mutex>
#include <system_error>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>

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
            *effectId = RICHTAP_EFFECT_MICRO_TICK;
            *durationMs = 10;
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
    if (clamped <= 0.01f) {
        return 0;
    }
    // Crisp flagship tactile curve (~76%..100% hardware gain) so SystemUI's low
    // slider scales (0.06..0.26) stay sharp and clearly felt while keeping smooth
    // monotonic contrast up to full-strength clicks and bookends.
    int amp = static_cast<int>(std::lround(195.0f + std::pow(clamped, 0.45f) * 60.0f));
    return static_cast<uint8_t>(std::clamp(amp, 195, 255));
}

}  // namespace
#endif  // USE_RICHTAP_V4_EFFECTS

namespace aidl {
namespace android {
namespace hardware {
namespace vibrator {

namespace {

constexpr float kFrequencyMinHz = 50.0f;
constexpr float kFrequencyMaxHz = 500.0f;
constexpr float kFrequencyResolutionHz = 5.0f;
constexpr float kPeakAccelerationG = 3.0f;
constexpr float kDefaultResonantHz = 205.0f;
constexpr float kDefaultQFactor = 11.0f;
constexpr int32_t kPwleV2PrimitiveDurationMaxMs = 1000;
constexpr int32_t kPwleV2PrimitiveDurationMinMs = 20;
constexpr int32_t kPwleV2CompositionSizeMax = 16;
constexpr int32_t kLegacyPwlePrimitiveDurationMaxMs = 16383;
constexpr int32_t kLegacyPwleCompositionSizeMax = 127;
constexpr int32_t kSampleRateHz = 24000;
constexpr int32_t kSamplesPerMs = kSampleRateHz / 1000;
constexpr int32_t kMmapBufSize = 1000;
constexpr int32_t kMmapBufCount = 16;
constexpr uint8_t kBufStatusValid = 0x55;
constexpr uint8_t kBufStatusInvalid = 0xff;
constexpr unsigned long kIoctlSettingGain = _IO(0x52, 0x05);
constexpr unsigned long kIoctlStreamMode = _IO(0x52, 0x0a);
constexpr unsigned long kIoctlStopMode = _IO(0x52, 0x12);
constexpr unsigned long kIoctlGetF0 = _IO(0x52, 0x11);
constexpr double kTwoPi = 6.283185307179586476925286766559;

#pragma pack(push, 4)
struct MmapBuf {
    uint8_t status;
    uint8_t bit;
    int16_t length;
    uint32_t reserve;
    MmapBuf* kernel_next;
    MmapBuf* user_next;
    uint8_t data[kMmapBufSize];
};
#pragma pack(pop)

static_assert(sizeof(MmapBuf) == 1024, "Unexpected RichTap mmap buffer size");
static_assert(offsetof(MmapBuf, status) == 0, "Unexpected status offset");
static_assert(offsetof(MmapBuf, length) == 2, "Unexpected length offset");
static_assert(offsetof(MmapBuf, kernel_next) == 8, "Unexpected kernel_next offset");
static_assert(offsetof(MmapBuf, user_next) == 16, "Unexpected user_next offset");
static_assert(offsetof(MmapBuf, data) == 24, "Unexpected data offset");
static_assert(kMmapBufCount * sizeof(MmapBuf) == 16384, "Unexpected ring size");

const char* richtapDevicePath() {
    const char* path = getenv("RICHTAP_DEVICE_PATH");
    if (path != nullptr && path[0] != '\0') {
        return path;
    }
    return "/dev/awinic_haptic";
}

int readHardwareGain() {
    int fd = open("/sys/class/leds/vibrator/gain", O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        return 0x80;
    }
    char buf[32] = {};
    ssize_t n = read(fd, buf, sizeof(buf) - 1);
    close(fd);
    if (n <= 0) {
        return 0x80;
    }
    buf[n] = '\0';
    char* end = nullptr;
    long value = strtol(buf, &end, 0);
    if (end == buf || value < 0 || value > 255) {
        return 0x80;
    }
    return static_cast<int>(value);
}

float lraResponse(float frequencyHz, float resonantHz, float qFactor) {
    if (!(frequencyHz > 0.0f) || !(resonantHz > 0.0f) || !(qFactor > 0.0f)) {
        return 0.0f;
    }
    float r = frequencyHz / resonantHz;
    float r2 = r * r;
    float numerator = r2 / qFactor;
    float d1 = 1.0f - r2;
    float d2 = r / qFactor;
    float denominator = std::sqrt(d1 * d1 + d2 * d2);
    if (!(denominator > 0.0f)) {
        return 0.0f;
    }
    return numerator / denominator;
}

class PwleSynth {
  public:
    explicit PwleSynth(const std::vector<PwlePoint>& points) : mPoints(points) {
        if (mPoints.empty()) {
            return;
        }
        mCurAmp = std::clamp(mPoints[0].amplitude, 0.0f, 1.0f);
        mCurFreq = mPoints[0].frequencyHz;
        mNextIndex = 1;
        if (mPoints[0].timeMillis > 0) {
            mSegStartAmp = mCurAmp;
            mSegStartFreq = mCurFreq;
            mSegEndAmp = mCurAmp;
            mSegEndFreq = mCurFreq;
            mSegTotalSamples = static_cast<int64_t>(mPoints[0].timeMillis) * kSamplesPerMs;
            mInSegment = mSegTotalSamples > 0;
        }
    }

    int generate(int8_t* out, int maxSamples) {
        int produced = 0;
        while (produced < maxSamples) {
            if (!mInSegment) {
                if (!startNextSegment()) {
                    break;
                }
            }
            double u = static_cast<double>(mSegSampleIndex) /
                       static_cast<double>(mSegTotalSamples);
            float amp = mSegStartAmp + (mSegEndAmp - mSegStartAmp) * static_cast<float>(u);
            float freq = mSegStartFreq + (mSegEndFreq - mSegStartFreq) * static_cast<float>(u);
            double value = std::sin(mPhase) * static_cast<double>(amp) * 127.0;
            long rounded = std::lround(value);
            long clamped = std::clamp<long>(rounded, -128, 127);
            out[produced++] = static_cast<int8_t>(clamped);
            mPhase += kTwoPi * static_cast<double>(freq) / static_cast<double>(kSampleRateHz);
            if (mPhase >= kTwoPi) {
                mPhase = std::fmod(mPhase, kTwoPi);
            }
            mSegSampleIndex++;
            if (mSegSampleIndex >= mSegTotalSamples) {
                mCurAmp = mSegEndAmp;
                mCurFreq = mSegEndFreq;
                mInSegment = false;
            }
        }
        return produced;
    }

  private:
    bool startNextSegment() {
        while (mNextIndex < mPoints.size()) {
            const PwlePoint& point = mPoints[mNextIndex++];
            if (point.timeMillis <= 0) {
                mCurAmp = std::clamp(point.amplitude, 0.0f, 1.0f);
                mCurFreq = point.frequencyHz;
                continue;
            }
            mSegStartAmp = mCurAmp;
            mSegStartFreq = mCurFreq;
            mSegEndAmp = std::clamp(point.amplitude, 0.0f, 1.0f);
            mSegEndFreq = point.frequencyHz;
            mSegTotalSamples = static_cast<int64_t>(point.timeMillis) * kSamplesPerMs;
            mSegSampleIndex = 0;
            mInSegment = mSegTotalSamples > 0;
            if (mInSegment) {
                return true;
            }
        }
        return false;
    }

    const std::vector<PwlePoint>& mPoints;
    size_t mNextIndex = 0;
    float mCurAmp = 0.0f;
    float mCurFreq = 0.0f;
    float mSegStartAmp = 0.0f;
    float mSegStartFreq = 0.0f;
    float mSegEndAmp = 0.0f;
    float mSegEndFreq = 0.0f;
    int64_t mSegTotalSamples = 0;
    int64_t mSegSampleIndex = 0;
    bool mInSegment = false;
    double mPhase = 0.0;
};

}  // namespace

Vibrator::Vibrator() {
#ifdef USE_RICHTAP_V4_EFFECTS
    initFrequencyProfile();
#endif

    uint32_t deviceType = 0;

    int32_t ret = aac_vibra_init(&deviceType);
    if (ret) {
        ALOGE("AAC init failed: %d\n", ret);
        return;
    }

    aac_vibra_looper_start();

    ALOGI("AAC init success: %u\n", deviceType);
}

Vibrator::~Vibrator() {
    cancelComposition();
    stopPwleStream();
}

void Vibrator::cancelComposition() {
    {
        std::lock_guard<std::mutex> lock(mCancelMutex);
        mCompositionSeq.fetch_add(1, std::memory_order_release);
    }
    mCancelCv.notify_all();
    std::lock_guard<std::mutex> threadLock(mCompositionThreadMutex);
    if (mCompositionThread.joinable()) {
        mCompositionThread.join();
    }
}

void Vibrator::initFrequencyProfile() {
    mQFactor = kDefaultQFactor;
    float detected = 0.0f;
    const char* path = richtapDevicePath();
    int fd = open(path, O_RDWR | O_CLOEXEC);
    if (fd >= 0) {
        uint32_t rawF0 = 0;
        if (ioctl(fd, kIoctlGetF0, &rawF0) == 0) {
            float hz = static_cast<float>(rawF0) / 10.0f;
            if (std::isfinite(hz) && hz >= kFrequencyMinHz && hz <= kFrequencyMaxHz) {
                detected = hz;
            } else {
                ALOGW("RichTap unexpected f0 raw=%u (%.1f Hz)", rawF0, static_cast<double>(hz));
            }
        } else {
            ALOGW("RichTap GET_F0 failed: %s", strerror(errno));
        }
        close(fd);
    } else {
        ALOGW("RichTap open %s for f0 failed: %s", path, strerror(errno));
    }

    if (detected <= 0.0f) {
        int sfd = open("/sys/class/leds/vibrator/f0", O_RDONLY | O_CLOEXEC);
        if (sfd >= 0) {
            char buf[32] = {};
            ssize_t n = read(sfd, buf, sizeof(buf) - 1);
            close(sfd);
            if (n > 0) {
                buf[n] = '\0';
                char* end = nullptr;
                long raw = strtol(buf, &end, 0);
                float hz = static_cast<float>(raw) / 10.0f;
                if (end != buf && std::isfinite(hz) && hz >= kFrequencyMinHz &&
                    hz <= kFrequencyMaxHz) {
                    detected = hz;
                }
            }
        }
    }

    mResonantFreqHz = detected > 0.0f ? detected : kDefaultResonantHz;
    mFrequencyMap.clear();

    std::vector<float> frequencies;
    frequencies.reserve(92);
    for (float f = kFrequencyMinHz; f <= kFrequencyMaxHz + 0.001f;
         f += kFrequencyResolutionHz) {
        frequencies.push_back(f);
    }
    bool f0OnGrid = false;
    for (float f : frequencies) {
        if (std::fabs(f - mResonantFreqHz) < 0.01f) {
            f0OnGrid = true;
            break;
        }
    }
    if (!f0OnGrid) {
        frequencies.push_back(mResonantFreqHz);
    }
    std::sort(frequencies.begin(), frequencies.end());
    frequencies.erase(std::unique(frequencies.begin(), frequencies.end(),
                                   [](float a, float b) { return std::fabs(a - b) < 0.001f; }),
                      frequencies.end());

    for (float f : frequencies) {
        float response = std::fabs(f - mResonantFreqHz) < 0.01f
                                 ? 1.0f
                                 : lraResponse(f, mResonantFreqHz, mQFactor);
        float accel = kPeakAccelerationG * std::clamp(response, 0.0f, 1.0f);
        mFrequencyMap.push_back(FrequencyAccelerationMapEntry(f, accel));
    }

    ALOGI("RichTap frequency profile: f0=%.1f Hz, Q=%.1f, %zu entries (%.1f..%.1f Hz)",
          static_cast<double>(mResonantFreqHz), static_cast<double>(mQFactor),
          mFrequencyMap.size(), static_cast<double>(mFrequencyMap.front().frequencyHz),
          static_cast<double>(mFrequencyMap.back().frequencyHz));
}

void Vibrator::stopPwleStream() {
    std::lock_guard<std::mutex> lock(mStreamMutex);
    mStreamCancel.store(true, std::memory_order_release);
    if (mStreamThread.joinable()) {
        if (mStreamThread.get_id() == std::this_thread::get_id()) {
            mStreamThread.detach();
        } else {
            mStreamThread.join();
        }
    }
    mStreamActive.store(false, std::memory_order_release);
}

void Vibrator::startPwleStream(std::vector<PwlePoint> points,
                               const std::shared_ptr<IVibratorCallback>& callback) {
    cancelComposition();

    std::lock_guard<std::mutex> lock(mStreamMutex);
    mStreamCancel.store(true, std::memory_order_release);
    if (mStreamThread.joinable()) {
        if (mStreamThread.get_id() == std::this_thread::get_id()) {
            mStreamThread.detach();
        } else {
            mStreamThread.join();
        }
    }
    mStreamCancel.store(false, std::memory_order_release);
    mStreamActive.store(true, std::memory_order_release);

    mStreamThread = std::thread([this, points = std::move(points), callback]() {
        runPwleStream(points, callback);
    });
}

void Vibrator::runPwleStream(const std::vector<PwlePoint>& points,
                             const std::shared_ptr<IVibratorCallback>& callback) {
    int64_t totalMs = 0;
    for (const auto& point : points) {
        totalMs += std::max<int32_t>(0, point.timeMillis);
    }

    if (points.empty() || totalMs <= 0 ||
        mStreamCancel.load(std::memory_order_acquire)) {
        mStreamActive.store(false, std::memory_order_release);
        if (callback != nullptr) {
            callback->onComplete();
        }
        return;
    }

    const char* path = richtapDevicePath();
    int fd = open(path, O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        ALOGE("PWLE stream: open %s failed: %s", path, strerror(errno));
        mStreamActive.store(false, std::memory_order_release);
        if (callback != nullptr) {
            callback->onComplete();
        }
        return;
    }

    long pageSize = sysconf(_SC_PAGESIZE);
    size_t mapLen = (pageSize > 0 ? static_cast<size_t>(pageSize) : 4096u) << 2;
    void* mapped = mmap(nullptr, mapLen, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (mapped == MAP_FAILED) {
        ALOGE("PWLE stream: mmap failed: %s", strerror(errno));
        close(fd);
        mStreamActive.store(false, std::memory_order_release);
        if (callback != nullptr) {
            callback->onComplete();
        }
        return;
    }
    if (mapLen < kMmapBufCount * sizeof(MmapBuf)) {
        ALOGE("PWLE stream: unexpected mmap size %zu", mapLen);
        munmap(mapped, mapLen);
        close(fd);
        mStreamActive.store(false, std::memory_order_release);
        if (callback != nullptr) {
            callback->onComplete();
        }
        return;
    }

    MmapBuf* bufs = static_cast<MmapBuf*>(mapped);
    int savedGain = readHardwareGain();
    bool gainSet = false;
    bool streamStarted = false;

    auto finish = [&]() {
        if (streamStarted) {
            ioctl(fd, kIoctlStopMode, 0);
        }
        if (gainSet) {
            ioctl(fd, kIoctlSettingGain, static_cast<unsigned long>(savedGain));
        }
        for (int i = 0; i < kMmapBufCount; i++) {
            __atomic_store_n(&bufs[i].status, kBufStatusInvalid, __ATOMIC_RELEASE);
        }
        munmap(mapped, mapLen);
        close(fd);
        mStreamActive.store(false, std::memory_order_release);
        if (callback != nullptr) {
            callback->onComplete();
        }
    };

    for (int i = 0; i < kMmapBufCount; i++) {
        __atomic_store_n(&bufs[i].status, kBufStatusInvalid, __ATOMIC_RELEASE);
    }

    PwleSynth synth(points);
    int8_t chunk[kMmapBufSize];
    int prefillCount = 0;
    bool generatorDone = false;
    for (int i = 0; i < kMmapBufCount; i++) {
        int n = synth.generate(chunk, kMmapBufSize);
        if (n <= 0) {
            generatorDone = true;
            break;
        }
        memcpy(bufs[i].data, chunk, static_cast<size_t>(n));
        bufs[i].length = static_cast<int16_t>(n);
        prefillCount++;
        if (n < kMmapBufSize) {
            generatorDone = true;
            break;
        }
    }
    if (prefillCount == 0) {
        finish();
        return;
    }

    if (ioctl(fd, kIoctlSettingGain, static_cast<unsigned long>(0xff)) == 0) {
        gainSet = true;
    } else {
        ALOGW("PWLE stream: failed to raise hardware gain: %s", strerror(errno));
    }
    if (ioctl(fd, kIoctlStreamMode, 0) != 0) {
        ALOGE("PWLE stream: RICHTAP_STREAM_MODE failed: %s", strerror(errno));
        finish();
        return;
    }
    streamStarted = true;

    auto streamStart = std::chrono::steady_clock::now();
    __atomic_store_n(&bufs[0].status, kBufStatusValid, __ATOMIC_RELEASE);
    for (int i = 1; i < prefillCount; i++) {
        __atomic_store_n(&bufs[i].status, kBufStatusValid, __ATOMIC_RELEASE);
    }

    int enqueuedChunks = prefillCount;
    int lastChunkLen = bufs[prefillCount - 1].length;
    int nextSlot = prefillCount % kMmapBufCount;
    bool cancelled = false;
    bool timedOut = false;
    auto overallDeadline = streamStart + std::chrono::milliseconds(totalMs) +
                           std::chrono::milliseconds(200);

    while (!generatorDone && !cancelled && !timedOut) {
        if (mStreamCancel.load(std::memory_order_acquire)) {
            cancelled = true;
            break;
        }

        int n = synth.generate(chunk, kMmapBufSize);
        if (n <= 0) {
            generatorDone = true;
            break;
        }

        auto slotWaitStart = std::chrono::steady_clock::now();
        while (__atomic_load_n(&bufs[nextSlot].status, __ATOMIC_ACQUIRE) ==
               kBufStatusValid) {
            if (mStreamCancel.load(std::memory_order_acquire)) {
                cancelled = true;
                break;
            }
            auto now = std::chrono::steady_clock::now();
            if (now - slotWaitStart > std::chrono::milliseconds(500) ||
                now > overallDeadline + std::chrono::milliseconds(500)) {
                ALOGW("PWLE stream: timeout waiting for RTP ring slot %d", nextSlot);
                timedOut = true;
                break;
            }
            usleep(1000);
        }
        if (cancelled || timedOut) {
            break;
        }

        memcpy(bufs[nextSlot].data, chunk, static_cast<size_t>(n));
        bufs[nextSlot].length = static_cast<int16_t>(n);
        __atomic_store_n(&bufs[nextSlot].status, kBufStatusValid, __ATOMIC_RELEASE);
        enqueuedChunks++;
        lastChunkLen = n;
        nextSlot = (nextSlot + 1) % kMmapBufCount;
        if (n < kMmapBufSize) {
            generatorDone = true;
        }
    }

    if (!cancelled && !timedOut) {
        int lastSlot = (enqueuedChunks - 1) % kMmapBufCount;
        bool lastConsumed = false;
        auto consumeDeadline = overallDeadline + std::chrono::milliseconds(500);
        while (!lastConsumed) {
            if (mStreamCancel.load(std::memory_order_acquire)) {
                cancelled = true;
                break;
            }
            if (__atomic_load_n(&bufs[lastSlot].status, __ATOMIC_ACQUIRE) !=
                kBufStatusValid) {
                lastConsumed = true;
                break;
            }
            if (std::chrono::steady_clock::now() > consumeDeadline) {
                ALOGW("PWLE stream: timeout waiting for last RTP buffer");
                timedOut = true;
                break;
            }
            usleep(1000);
        }

        if (!cancelled && !timedOut && lastConsumed) {
            auto lastConsumedAt = std::chrono::steady_clock::now();
            auto minEnd = streamStart + std::chrono::milliseconds(totalMs) +
                          std::chrono::milliseconds(20);
            int64_t tailMs =
                    (static_cast<int64_t>(lastChunkLen) * 1000 + kSampleRateHz - 1) /
                            kSampleRateHz +
                    20;
            auto tailEnd = lastConsumedAt + std::chrono::milliseconds(tailMs);
            auto endTime = std::max(minEnd, tailEnd);
            while (std::chrono::steady_clock::now() < endTime) {
                if (mStreamCancel.load(std::memory_order_acquire)) {
                    cancelled = true;
                    break;
                }
                usleep(1000);
            }
        }
    }

    finish();
}

ndk::ScopedAStatus Vibrator::getCapabilities(int32_t* _aidl_return) {
    *_aidl_return = IVibrator::CAP_ON_CALLBACK | IVibrator::CAP_PERFORM_CALLBACK |
                    IVibrator::CAP_AMPLITUDE_CONTROL;
#ifdef USE_RICHTAP_V4_EFFECTS
    *_aidl_return |= IVibrator::CAP_COMPOSE_EFFECTS | IVibrator::CAP_GET_RESONANT_FREQUENCY |
                     IVibrator::CAP_GET_Q_FACTOR | IVibrator::CAP_FREQUENCY_CONTROL |
                     IVibrator::CAP_COMPOSE_PWLE_EFFECTS |
                     IVibrator::CAP_COMPOSE_PWLE_EFFECTS_V2;
#endif

    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::off() {
    cancelComposition();
    stopPwleStream();

    int32_t ret = aac_vibra_off();
    if (ret) {
        ALOGE("AAC off failed: %d\n", ret);
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_SERVICE_SPECIFIC));
    }

    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::on(int32_t timeoutMs,
                                const std::shared_ptr<IVibratorCallback>& callback) {
    cancelComposition();
    stopPwleStream();
#ifdef USE_RICHTAP_V4_EFFECTS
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

    cancelComposition();
    stopPwleStream();

#ifdef USE_RICHTAP_V4_EFFECTS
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

            int32_t waitMs = firstMs;
            {
                std::lock_guard<std::mutex> streamLock(mStreamMutex);
                if (mStreamActive.load(std::memory_order_acquire) ||
                    mCompositionSeq.load(std::memory_order_acquire) != seq) {
                    return;
                }
                int32_t secondMs = aac_vibra_looper_prebaked_effect(effectId, strength);
                if (secondMs > 0) {
                    waitMs = secondMs;
                }
            }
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

    if (effect == Effect::HEAVY_CLICK) {
        aac_vibra_setAmplitude(0xff);
        int32_t onMs = aac_vibra_looper_on(25);
        if (onMs > 0) {
            if (callback != nullptr) {
                std::thread([callback, onMs] {
                    usleep(onMs * 1000);
                    callback->onComplete();
                }).detach();
            }
            *_aidl_return = onMs;
            return ndk::ScopedAStatus::ok();
        }
    }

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
    float clamped = std::clamp(amplitude, 0.0f, 1.0f);
    uint8_t tmp = static_cast<uint8_t>(clamped * 0xff);
    mAmplitude.store(tmp, std::memory_order_release);

    std::lock_guard<std::mutex> lock(mStreamMutex);
    if (mStreamActive.load(std::memory_order_acquire)) {
        // Hardware gain is forced to maximum during synthesized PWLE playback.
        return ndk::ScopedAStatus::ok();
    }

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

    stopPwleStream();

    cancelComposition();
    uint64_t seq;
    {
        std::lock_guard<std::mutex> lock(mCancelMutex);
        seq = mCompositionSeq.fetch_add(1, std::memory_order_release) + 1;
    }

    std::lock_guard<std::mutex> threadLock(mCompositionThreadMutex);
    mCompositionThread = std::thread([this, composite = std::move(effectiveComposite), callback, seq, isSliderBurst] {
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
                amp = scaleToAmplitude(e.scale);
                strength = RICHTAP_STRONG_STRENGTH;
            } else if (e.primitive == CompositePrimitive::LIGHT_TICK) {
                amp = scaleToAmplitude(e.scale);
                strength = RICHTAP_STRONG_STRENGTH;
            } else if (e.primitive == CompositePrimitive::CLICK) {
                effectId = RICHTAP_EFFECT_CLICK;
                durationMs = 14;
                amp = scaleToAmplitude(e.scale);
                strength = RICHTAP_STRONG_STRENGTH;
            } else {
                amp = scaleToAmplitude(e.scale);
                strength = scaleToStrength(e.scale);
            }

            int32_t waitMs = durationMs;
            {
                std::lock_guard<std::mutex> streamLock(mStreamMutex);
                if (mStreamActive.load(std::memory_order_acquire) ||
                    mCompositionSeq.load(std::memory_order_acquire) != seq) {
                    return;
                }
                aac_vibra_setAmplitude(amp);
                int32_t ret = aac_vibra_looper_prebaked_effect(effectId, strength);
                if (ret > 0) {
                    waitMs = ret;
                }
            }

            std::unique_lock<std::mutex> lock(mCancelMutex);
            if (mCancelCv.wait_for(lock, std::chrono::milliseconds(waitMs), [&] {
                    return mCompositionSeq.load(std::memory_order_acquire) != seq;
                })) {
                return;
            }
        }

        bool completed = false;
        {
            std::lock_guard<std::mutex> streamLock(mStreamMutex);
            if (!mStreamActive.load(std::memory_order_acquire) &&
                mCompositionSeq.load(std::memory_order_acquire) == seq) {
                aac_vibra_setAmplitude(mAmplitude.load(std::memory_order_acquire));
                completed = true;
            }
        }
        if (completed && callback != nullptr) {
            callback->onComplete();
        }
    });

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

ndk::ScopedAStatus Vibrator::getResonantFrequency(float* resonantFreqHz) {
#ifdef USE_RICHTAP_V4_EFFECTS
    *resonantFreqHz = mResonantFreqHz;
    return ndk::ScopedAStatus::ok();
#else
    (void)resonantFreqHz;
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
#endif
}

ndk::ScopedAStatus Vibrator::getQFactor(float* qFactor) {
#ifdef USE_RICHTAP_V4_EFFECTS
    *qFactor = mQFactor;
    return ndk::ScopedAStatus::ok();
#else
    (void)qFactor;
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
#endif
}

ndk::ScopedAStatus Vibrator::getFrequencyResolution(float* freqResolutionHz) {
#ifdef USE_RICHTAP_V4_EFFECTS
    *freqResolutionHz = kFrequencyResolutionHz;
    return ndk::ScopedAStatus::ok();
#else
    (void)freqResolutionHz;
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
#endif
}

ndk::ScopedAStatus Vibrator::getFrequencyMinimum(float* freqMinimumHz) {
#ifdef USE_RICHTAP_V4_EFFECTS
    *freqMinimumHz = kFrequencyMinHz;
    return ndk::ScopedAStatus::ok();
#else
    (void)freqMinimumHz;
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
#endif
}

ndk::ScopedAStatus Vibrator::getBandwidthAmplitudeMap(std::vector<float>* _aidl_return) {
#ifdef USE_RICHTAP_V4_EFFECTS
    _aidl_return->clear();
    _aidl_return->reserve(91);
    for (float f = kFrequencyMinHz; f <= kFrequencyMaxHz + 0.001f;
         f += kFrequencyResolutionHz) {
        float response = lraResponse(f, mResonantFreqHz, mQFactor);
        _aidl_return->push_back(std::clamp(response, 0.0f, 1.0f));
    }
    return ndk::ScopedAStatus::ok();
#else
    (void)_aidl_return;
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
#endif
}

ndk::ScopedAStatus Vibrator::getPwlePrimitiveDurationMax(int32_t* durationMs) {
#ifdef USE_RICHTAP_V4_EFFECTS
    *durationMs = kLegacyPwlePrimitiveDurationMaxMs;
    return ndk::ScopedAStatus::ok();
#else
    (void)durationMs;
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
#endif
}

ndk::ScopedAStatus Vibrator::getPwleCompositionSizeMax(int32_t* maxSize) {
#ifdef USE_RICHTAP_V4_EFFECTS
    *maxSize = kLegacyPwleCompositionSizeMax;
    return ndk::ScopedAStatus::ok();
#else
    (void)maxSize;
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
#endif
}

ndk::ScopedAStatus Vibrator::getSupportedBraking(std::vector<Braking>* supported) {
#ifdef USE_RICHTAP_V4_EFFECTS
    *supported = {Braking::NONE, Braking::CLAB};
    return ndk::ScopedAStatus::ok();
#else
    (void)supported;
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
#endif
}

ndk::ScopedAStatus Vibrator::composePwle(const std::vector<PrimitivePwle>& composite,
                                         const std::shared_ptr<IVibratorCallback>& callback) {
#ifdef USE_RICHTAP_V4_EFFECTS
    if (composite.empty() || composite.size() > kLegacyPwleCompositionSizeMax) {
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_ILLEGAL_ARGUMENT));
    }

    std::vector<PwlePoint> points;
    points.reserve(composite.size() * 2 + 1);
    bool hasPrev = false;
    float prevAmp = 0.0f;
    float prevFreq = mResonantFreqHz;

    for (const auto& e : composite) {
        switch (e.getTag()) {
            case PrimitivePwle::active: {
                ActivePwle active = e.get<PrimitivePwle::active>();
                if (active.duration < 0 ||
                    active.duration > kLegacyPwlePrimitiveDurationMaxMs) {
                    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_ILLEGAL_ARGUMENT));
                }
                if (!std::isfinite(active.startAmplitude) || !std::isfinite(active.endAmplitude) ||
                    active.startAmplitude < 0.0f || active.startAmplitude > 1.0f ||
                    active.endAmplitude < 0.0f || active.endAmplitude > 1.0f) {
                    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_ILLEGAL_ARGUMENT));
                }
                if (!std::isfinite(active.startFrequency) || !std::isfinite(active.endFrequency) ||
                    active.startFrequency < kFrequencyMinHz ||
                    active.startFrequency > kFrequencyMaxHz ||
                    active.endFrequency < kFrequencyMinHz || active.endFrequency > kFrequencyMaxHz) {
                    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_ILLEGAL_ARGUMENT));
                }

                if (!hasPrev || active.startAmplitude != prevAmp ||
                    active.startFrequency != prevFreq) {
                    points.push_back(
                            PwlePoint{active.startAmplitude, active.startFrequency, 0});
                }
                points.push_back(
                        PwlePoint{active.endAmplitude, active.endFrequency, active.duration});
                prevAmp = active.endAmplitude;
                prevFreq = active.endFrequency;
                hasPrev = true;
                break;
            }
            case PrimitivePwle::braking: {
                BrakingPwle braking = e.get<PrimitivePwle::braking>();
                if (braking.braking != Braking::NONE && braking.braking != Braking::CLAB) {
                    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_ILLEGAL_ARGUMENT));
                }
                if (braking.duration < 0 ||
                    braking.duration > kLegacyPwlePrimitiveDurationMaxMs) {
                    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_ILLEGAL_ARGUMENT));
                }

                float holdFreq = hasPrev ? prevFreq : mResonantFreqHz;
                if (!hasPrev || prevAmp != 0.0f) {
                    points.push_back(PwlePoint{0.0f, holdFreq, 0});
                }
                points.push_back(PwlePoint{0.0f, holdFreq, braking.duration});
                prevAmp = 0.0f;
                prevFreq = holdFreq;
                hasPrev = true;
                break;
            }
            default:
                return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_ILLEGAL_ARGUMENT));
        }
    }

    startPwleStream(std::move(points), callback);
    return ndk::ScopedAStatus::ok();
#else
    (void)composite;
    (void)callback;
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
#endif
}

ndk::ScopedAStatus Vibrator::performVendorEffect(
        const VendorEffect& vendorEffect __unused,
        const std::shared_ptr<IVibratorCallback>& callback __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::getFrequencyToOutputAccelerationMap(
        std::vector<FrequencyAccelerationMapEntry>* _aidl_return) {
#ifdef USE_RICHTAP_V4_EFFECTS
    *_aidl_return = mFrequencyMap;
    return ndk::ScopedAStatus::ok();
#else
    (void)_aidl_return;
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
#endif
}

ndk::ScopedAStatus Vibrator::getPwleV2PrimitiveDurationMaxMillis(int32_t* durationMs) {
#ifdef USE_RICHTAP_V4_EFFECTS
    *durationMs = kPwleV2PrimitiveDurationMaxMs;
    return ndk::ScopedAStatus::ok();
#else
    (void)durationMs;
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
#endif
}

ndk::ScopedAStatus Vibrator::getPwleV2CompositionSizeMax(int32_t* maxSize) {
#ifdef USE_RICHTAP_V4_EFFECTS
    *maxSize = kPwleV2CompositionSizeMax;
    return ndk::ScopedAStatus::ok();
#else
    (void)maxSize;
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
#endif
}

ndk::ScopedAStatus Vibrator::getPwleV2PrimitiveDurationMinMillis(int32_t* durationMs) {
#ifdef USE_RICHTAP_V4_EFFECTS
    *durationMs = kPwleV2PrimitiveDurationMinMs;
    return ndk::ScopedAStatus::ok();
#else
    (void)durationMs;
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
#endif
}

ndk::ScopedAStatus Vibrator::composePwleV2(const CompositePwleV2& composite,
                                           const std::shared_ptr<IVibratorCallback>& callback) {
#ifdef USE_RICHTAP_V4_EFFECTS
    if (composite.pwlePrimitives.empty() ||
        composite.pwlePrimitives.size() > kPwleV2CompositionSizeMax) {
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_ILLEGAL_ARGUMENT));
    }

    std::vector<PwlePoint> points;
    points.reserve(composite.pwlePrimitives.size());
    for (const auto& primitive : composite.pwlePrimitives) {
        if (!std::isfinite(primitive.amplitude) || primitive.amplitude < 0.0f ||
            primitive.amplitude > 1.0f) {
            return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_ILLEGAL_ARGUMENT));
        }
        if (!std::isfinite(primitive.frequencyHz) ||
            primitive.frequencyHz < kFrequencyMinHz ||
            primitive.frequencyHz > kFrequencyMaxHz) {
            return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_ILLEGAL_ARGUMENT));
        }
        if (primitive.timeMillis < 0 ||
            primitive.timeMillis > kPwleV2PrimitiveDurationMaxMs) {
            return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_ILLEGAL_ARGUMENT));
        }
        points.push_back(PwlePoint{primitive.amplitude, primitive.frequencyHz,
                                   primitive.timeMillis});
    }

    startPwleStream(std::move(points), callback);
    return ndk::ScopedAStatus::ok();
#else
    (void)composite;
    (void)callback;
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
#endif
}

}  // namespace vibrator
}  // namespace hardware
}  // namespace android
}  // namespace aidl
