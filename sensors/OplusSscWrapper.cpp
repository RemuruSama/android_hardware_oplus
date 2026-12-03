/*
 * Copyright (C) 2026 The LineageOS Project
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "sensors.ssc_oplus"

#include <V2_1/SubHal.h>
#include <android-base/logging.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <unistd.h>
#include <utils/SystemClock.h>
#include <vendor/oplus/hardware/cwb/1.0/ICwbService.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <deque>
#include <mutex>
#include <string_view>
#include <thread>
#include <unordered_set>
#include <vector>

namespace {

using ::android::sp;
using ::android::hardware::hidl_handle;
using ::android::hardware::hidl_string;
using ::android::hardware::hidl_vec;
using ::android::hardware::Return;
using ::android::hardware::sensors::V1_0::EventPayload;
using ::android::hardware::sensors::V1_0::MetaDataEventType;
using ::android::hardware::sensors::V1_0::OperationMode;
using ::android::hardware::sensors::V1_0::RateLevel;
using ::android::hardware::sensors::V1_0::Result;
using ::android::hardware::sensors::V1_0::SharedMemInfo;
using ::android::hardware::sensors::V2_0::implementation::ScopedWakelock;
using ::android::hardware::sensors::V2_1::Event;
using ::android::hardware::sensors::V2_1::SensorInfo;
using ::android::hardware::sensors::V2_1::SensorType;
using ::android::hardware::sensors::V2_1::implementation::IHalProxyCallback;
using ::android::hardware::sensors::V2_1::implementation::ISensorsSubHal;
using ::vendor::oplus::hardware::cwb::V1_0::CwbRect;
using ::vendor::oplus::hardware::cwb::V1_0::Error;
using ::vendor::oplus::hardware::cwb::V1_0::ICwbService;
using ::vendor::oplus::hardware::cwb::V1_0::Rgb;

constexpr char kSscSubHalLib[] = "sensors.ssc.so";
constexpr char kBacklightPath[] = "/sys/class/backlight/panel0-backlight/brightness";
constexpr char kWiseLightType[] = "qti.sensor.wise_light";
constexpr int32_t kWiseLightTypeId = 33171103;
constexpr int64_t kCwbRefreshIntervalNs = 180000000LL;  // 180 ms
constexpr int64_t kCwbCacheStaleNs = 500000000LL;       // 500 ms
constexpr int64_t kCwbErrorBackoffNs = 500000000LL;     // 500 ms

struct ChannelPoly {
    float maxVal;
    float maxCal;
    float c1;
    float c2;
    float c3;
    float del;
};

struct FusionProfile {
    ChannelPoly r;
    ChannelPoly g;
    ChannelPoly b;
    ChannelPoly w;
    float grayR;
    float grayG;
    float grayB;
    float pwmSep1;
    float pwmSep2;
    float pwmSep3;
    float pwmP1;
    float pwmP2;
    float pwmP3;
    float pwmP4;
    float pwmP5;
    float pwmP6;
    float pwmP7;
    float pwmP8;
    float pwmP9;
    CwbRect roi;
};

// Calibration profiles for project 23683 from stock oplus_fusion_light_args*.xml
constexpr FusionProfile kStk2600Profile = {
        .r = {1150.0f, 1150.0f, -0.000008f, 0.015591f, 0.370995f, 0.0f},
        .g = {1850.0f, 1850.0f, -0.000021f, 0.024686f, 2.005894f, 0.0f},
        .b = {458.0f, 458.0f, 0.000002f, 0.005974f, -0.1613f, 0.0f},
        .w = {290.0f, 290.0f, -0.000027f, 0.01398f, -2.3889f, 0.0f},
        .grayR = 0.291f,
        .grayG = 0.63f,
        .grayB = 0.079f,
        .pwmSep1 = 8.0f,
        .pwmSep2 = 1200.0f,
        .pwmSep3 = 2100.0f,
        .pwmP1 = 0.000088f,
        .pwmP2 = -0.0064f,
        .pwmP3 = 15.549f,
        .pwmP4 = 0.000080f,
        .pwmP5 = -0.00375f,
        .pwmP6 = 16.444f,
        .pwmP7 = 0.000074f,
        .pwmP8 = 0.0131f,
        .pwmP9 = 18.049f,
        .roi = {779, 35, 803, 59},
};

constexpr FusionProfile kTcs3701Profile = {
        .r = {1250.0f, 1250.0f, 0.000019f, 0.0129f, 0.5552f, 0.0f},
        .g = {1179.0f, 1179.0f, 0.000013f, 0.0153f, -0.1211f, 0.0f},
        .b = {525.0f, 525.0f, 0.000007f, 0.0065f, -0.0506f, 0.0f},
        .w = {275.0f, 275.0f, 0.000004f, 0.0032f, 0.005f, 0.0f},
        .grayR = 0.48f,
        .grayG = 0.361f,
        .grayB = 0.159f,
        .pwmSep1 = 120.0f,
        .pwmSep2 = 900.0f,
        .pwmSep3 = 2350.0f,
        .pwmP1 = 0.00007f,
        .pwmP2 = -0.0056f,
        .pwmP3 = 9.808f,
        .pwmP4 = 0.000085f,
        .pwmP5 = -0.0186f,
        .pwmP6 = 9.627f,
        .pwmP7 = 0.000063f,
        .pwmP8 = 0.1149f,
        .pwmP9 = -182.95f,
        .roi = {774, 30, 808, 64},
};

float evalScaledPoly(const ChannelPoly& p, float v, float scale) {
    const float poly = p.c1 * v * v * v + p.c2 * v * v + p.c3 * v + p.del;
    return std::max(0.0f, poly * scale);
}

float evalPwmScale(const FusionProfile& prof, int32_t blLevel) {
    if (blLevel <= 0) {
        return 0.0f;
    }
    const float bl = std::max(static_cast<float>(blLevel), prof.pwmSep1);
    float rawPwm = 0.0f;
    if (bl < prof.pwmSep2) {
        rawPwm = prof.pwmP1 * bl * bl + prof.pwmP2 * bl + prof.pwmP3;
    } else if (bl < prof.pwmSep3) {
        rawPwm = prof.pwmP4 * bl * bl + prof.pwmP5 * bl + prof.pwmP6;
    } else {
        rawPwm = prof.pwmP7 * bl * bl + prof.pwmP8 * bl + prof.pwmP9;
    }
    return std::max(0.0f, rawPwm) / 1000.0f;
}

float computeLeakLux(const FusionProfile& prof, int32_t blLevel, uint8_t r, uint8_t g, uint8_t b) {
    if (blLevel <= 0) {
        return 0.0f;
    }
    const float rf = static_cast<float>(r);
    const float gf = static_cast<float>(g);
    const float bf = static_cast<float>(b);
    const float wf = prof.grayR * rf + prof.grayG * gf + prof.grayB * bf;
    const float wScale =
            (prof.r.maxVal + prof.g.maxVal + prof.b.maxVal - prof.w.maxVal) / prof.w.maxCal;
    const float base = evalScaledPoly(prof.r, rf, prof.r.maxVal / prof.r.maxCal) +
                       evalScaledPoly(prof.g, gf, prof.g.maxVal / prof.g.maxCal) +
                       evalScaledPoly(prof.b, bf, prof.b.maxVal / prof.b.maxCal) -
                       evalScaledPoly(prof.w, wf, wScale);
    if (base <= 0.0f) {
        return 0.0f;
    }
    return base * evalPwmScale(prof, blLevel);
}

class BacklightReader {
  public:
    ~BacklightReader() { closeLocked(); }

    int32_t read() {
        std::lock_guard<std::mutex> lock(mMutex);
        char buf[32] = {};
        ssize_t n = -1;
        for (int attempt = 0; attempt < 2; ++attempt) {
            if (mFd < 0) {
                mFd = TEMP_FAILURE_RETRY(open(kBacklightPath, O_RDONLY | O_CLOEXEC));
                if (mFd < 0) {
                    return -1;
                }
            }
            n = TEMP_FAILURE_RETRY(pread(mFd, buf, sizeof(buf) - 1, 0));
            if (n > 0) {
                buf[n] = '\0';
                break;
            }
            closeLocked();
        }
        if (n <= 0) {
            return -1;
        }
        char* endptr = nullptr;
        const long val = std::strtol(buf, &endptr, 10);
        if (endptr == buf || val < 0) {
            return -1;
        }
        return static_cast<int32_t>(val);
    }

  private:
    void closeLocked() {
        if (mFd >= 0) {
            close(mFd);
            mFd = -1;
        }
    }

    std::mutex mMutex;
    int mFd = -1;
};

class OplusSscSubHal : public ISensorsSubHal {
  public:
    explicit OplusSscSubHal(ISensorsSubHal* impl) : mImpl(impl) {
        mWorkerThread = std::thread(&OplusSscSubHal::cwbWorkerLoop, this);
    }

    ~OplusSscSubHal() override {
        {
            std::lock_guard<std::mutex> lock(mWorkerMutex);
            mStopWorker = true;
        }
        mWorkerCv.notify_all();
        if (mWorkerThread.joinable()) {
            mWorkerThread.join();
        }
    }

    Return<void> getSensorsList_2_1(getSensorsList_2_1_cb _hidl_cb) override {
        std::vector<SensorInfo> outList;
        mImpl->getSensorsList_2_1([&](const hidl_vec<SensorInfo>& list) {
            std::lock_guard<std::mutex> lock(mStateMutex);
            std::unordered_set<int32_t> usedHandles;
            bool hasStdLight = false;
            bool foundWise = false;
            SensorInfo wiseInfo{};

            outList.reserve(list.size() + 1);
            for (const auto& info : list) {
                outList.push_back(info);
                usedHandles.insert(info.sensorHandle);
                if (info.type == SensorType::LIGHT) {
                    hasStdLight = true;
                }
                if (info.typeAsString == kWiseLightType ||
                    static_cast<int32_t>(info.type) == kWiseLightTypeId) {
                    foundWise = true;
                    wiseInfo = info;
                }
            }

            if (foundWise) {
                mWiseHandle = wiseInfo.sensorHandle;
                mWiseHandleAtomic.store(mWiseHandle, std::memory_order_release);
                const std::string_view wiseName(wiseInfo.name.c_str(), wiseInfo.name.size());
                if (wiseName.find("tcs3701") != std::string_view::npos ||
                    wiseName.find("TCS3701") != std::string_view::npos) {
                    mProfile = &kTcs3701Profile;
                } else {
                    mProfile = &kStk2600Profile;
                }

                if (!hasStdLight) {
                    if (mSynthLightHandle < 0) {
                        auto wrapHandle = [](int32_t handle) {
                            handle &= 0x00FFFFFF;
                            return handle == 0 ? 1 : handle;
                        };
                        int32_t candidate = wrapHandle(mWiseHandle + 0x100);
                        while (usedHandles.count(candidate) > 0) {
                            candidate = wrapHandle(candidate + 1);
                        }
                        mSynthLightHandle = candidate;
                    }
                    SensorInfo synth = wiseInfo;
                    synth.sensorHandle = mSynthLightHandle;
                    synth.name = "Oplus Compensated Ambient Light Sensor";
                    synth.type = SensorType::LIGHT;
                    synth.typeAsString = "android.sensor.light";
                    outList.push_back(std::move(synth));
                }
            }
        });
        _hidl_cb(outList);
        return Return<void>();
    }

    Return<Result> setOperationMode(OperationMode mode) override {
        return mImpl->setOperationMode(mode);
    }

    Return<Result> activate(int32_t sensorHandle, bool enabled) override {
        int32_t targetHandle = sensorHandle;
        bool needForward = true;
        bool forwardEnabled = enabled;
        bool prevWise = false;
        bool prevSynth = false;
        bool isAls = false;
        int64_t batchPeriod = 0;
        int64_t batchLatency = 0;
        bool applyBatch = false;

        {
            std::lock_guard<std::mutex> lock(mStateMutex);
            if (mWiseHandle >= 0 &&
                (sensorHandle == mWiseHandle || sensorHandle == mSynthLightHandle)) {
                isAls = true;
                prevWise = mWiseEnabled;
                prevSynth = mSynthEnabled;
                const bool prevCombined = prevWise || prevSynth;
                if (sensorHandle == mSynthLightHandle) {
                    mSynthEnabled = enabled;
                } else {
                    mWiseEnabled = enabled;
                }
                const bool nextCombined = mWiseEnabled || mSynthEnabled;
                targetHandle = mWiseHandle;
                needForward = (prevCombined != nextCombined);
                forwardEnabled = nextCombined;

                if (nextCombined) {
                    batchPeriod = effectivePeriodLocked();
                    batchLatency = effectiveLatencyLocked();
                    applyBatch = (batchPeriod >= 0) && (batchPeriod != mAppliedPeriodNs ||
                                                        batchLatency != mAppliedLatencyNs);
                }
            }
        }

        if (isAls) {
            if (!needForward) {
                if (forwardEnabled && applyBatch) {
                    applyAlsBatch(targetHandle, batchPeriod, batchLatency);
                }
                return Result::OK;
            }
            if (forwardEnabled && applyBatch) {
                applyAlsBatch(targetHandle, batchPeriod, batchLatency);
            }
            Result res = mImpl->activate(targetHandle, forwardEnabled);
            if (res == Result::OK) {
                bool activeNow = false;
                {
                    std::lock_guard<std::mutex> lock(mStateMutex);
                    activeNow = mWiseEnabled || mSynthEnabled;
                    if (!activeNow) {
                        mAppliedPeriodNs = -1;
                        mAppliedLatencyNs = 0;
                    }
                }
                if (activeNow && forwardEnabled) {
                    clearRgbError();
                    setWorkerActive(true, true);
                } else if (!activeNow) {
                    setWorkerActive(false, false);
                    invalidateRgbCache(true);
                }
            } else {
                bool rollbackActive = false;
                {
                    std::lock_guard<std::mutex> lock(mStateMutex);
                    mWiseEnabled = prevWise;
                    mSynthEnabled = prevSynth;
                    rollbackActive = mWiseEnabled || mSynthEnabled;
                }
                setWorkerActive(rollbackActive, false);
                return res;
            }
            return Result::OK;
        }

        return mImpl->activate(targetHandle, enabled);
    }

    Return<Result> batch(int32_t sensorHandle, int64_t samplingPeriodNs,
                         int64_t maxReportLatencyNs) override {
        int32_t targetHandle = sensorHandle;
        int64_t period = samplingPeriodNs;
        int64_t latency = maxReportLatencyNs;
        bool isAls = false;
        bool alreadyApplied = false;

        {
            std::lock_guard<std::mutex> lock(mStateMutex);
            if (mWiseHandle >= 0 &&
                (sensorHandle == mWiseHandle || sensorHandle == mSynthLightHandle)) {
                if (samplingPeriodNs < 0 || maxReportLatencyNs < 0) {
                    return Result::BAD_VALUE;
                }
                isAls = true;
                targetHandle = mWiseHandle;
                if (sensorHandle == mSynthLightHandle) {
                    mSynthPeriodNs = samplingPeriodNs;
                    mSynthLatencyNs = maxReportLatencyNs;
                } else {
                    mWisePeriodNs = samplingPeriodNs;
                    mWiseLatencyNs = maxReportLatencyNs;
                }
                if (mWiseEnabled || mSynthEnabled) {
                    period = effectivePeriodLocked();
                    latency = effectiveLatencyLocked();
                } else {
                    period = samplingPeriodNs;
                    latency = maxReportLatencyNs;
                }
                alreadyApplied = (mAppliedPeriodNs == period && mAppliedLatencyNs == latency);
            }
        }
        if (isAls) {
            if (alreadyApplied) {
                return Result::OK;
            }
            return applyAlsBatch(targetHandle, period, latency);
        }
        return mImpl->batch(targetHandle, period, latency);
    }

    Return<Result> flush(int32_t sensorHandle) override {
        bool isSynth = false;
        bool isWise = false;
        int32_t targetHandle = sensorHandle;
        {
            std::lock_guard<std::mutex> lock(mStateMutex);
            if (mSynthLightHandle >= 0 && sensorHandle == mSynthLightHandle) {
                if (!mSynthEnabled || mWiseHandle < 0) {
                    return Result::BAD_VALUE;
                }
                isSynth = true;
                targetHandle = mWiseHandle;
                mPendingFlushes.push_back(true);
            } else if (mWiseHandle >= 0 && sensorHandle == mWiseHandle) {
                if (!mWiseEnabled) {
                    return Result::BAD_VALUE;
                }
                isWise = true;
                mPendingFlushes.push_back(false);
            }
        }

        Result res = mImpl->flush(targetHandle);
        if (res != Result::OK && (isSynth || isWise)) {
            std::lock_guard<std::mutex> lock(mStateMutex);
            for (auto it = mPendingFlushes.rbegin(); it != mPendingFlushes.rend(); ++it) {
                if (*it == isSynth) {
                    mPendingFlushes.erase(std::next(it).base());
                    break;
                }
            }
        }
        return res;
    }

    Return<Result> injectSensorData_2_1(const Event& event) override {
        return mImpl->injectSensorData_2_1(event);
    }

    Return<void> registerDirectChannel(const SharedMemInfo& mem,
                                       registerDirectChannel_cb _hidl_cb) override {
        return mImpl->registerDirectChannel(mem, _hidl_cb);
    }

    Return<Result> unregisterDirectChannel(int32_t channelHandle) override {
        return mImpl->unregisterDirectChannel(channelHandle);
    }

    Return<void> configDirectReport(int32_t sensorHandle, int32_t channelHandle, RateLevel rate,
                                    configDirectReport_cb _hidl_cb) override {
        return mImpl->configDirectReport(sensorHandle, channelHandle, rate, _hidl_cb);
    }

    Return<void> debug(const hidl_handle& fd, const hidl_vec<hidl_string>& args) override {
        return mImpl->debug(fd, args);
    }

    const std::string getName() override { return mImpl->getName(); }

    Return<Result> initialize(const sp<IHalProxyCallback>& halProxyCallback) override {
        const sp<CallbackProxy> callbackProxy = new CallbackProxy(this, halProxyCallback);
        {
            std::lock_guard<std::mutex> lock(mStateMutex);
            mWiseEnabled = false;
            mSynthEnabled = false;
            mWisePeriodNs = -1;
            mSynthPeriodNs = -1;
            mWiseLatencyNs = 0;
            mSynthLatencyNs = 0;
            mAppliedPeriodNs = -1;
            mAppliedLatencyNs = 0;
            mPendingFlushes.clear();
            mCallbackProxy = callbackProxy;
        }
        invalidateRgbCache(true);
        setWorkerActive(false, false);
        return mImpl->initialize(callbackProxy);
    }

  private:
    void setWorkerActive(bool active, bool pollNow) {
        {
            std::lock_guard<std::mutex> lock(mWorkerMutex);
            mWorkerActive = active;
            if (pollNow) {
                mPollRequested = true;
            }
        }
        mWorkerCv.notify_one();
    }

    void requestWorkerPoll() {
        {
            std::lock_guard<std::mutex> lock(mWorkerMutex);
            mPollRequested = true;
        }
        mWorkerCv.notify_one();
    }
    class CallbackProxy : public IHalProxyCallback {
      public:
        CallbackProxy(OplusSscSubHal* parent, const sp<IHalProxyCallback>& realCb)
            : mParent(parent), mRealCb(realCb) {}

        Return<void> onDynamicSensorsConnected(
                const hidl_vec<::android::hardware::sensors::V1_0::SensorInfo>& infos) override {
            return mRealCb->onDynamicSensorsConnected(infos);
        }

        Return<void> onDynamicSensorsDisconnected(const hidl_vec<int32_t>& handles) override {
            return mRealCb->onDynamicSensorsDisconnected(handles);
        }

        Return<void> onDynamicSensorsConnected_2_1(const hidl_vec<SensorInfo>& infos) override {
            return mRealCb->onDynamicSensorsConnected_2_1(infos);
        }

        void postEvents(const std::vector<Event>& events, ScopedWakelock wakelock) override {
            mParent->handlePostEvents(mRealCb, events, std::move(wakelock));
        }

        ScopedWakelock createScopedWakelock(bool lock) override {
            return mRealCb->createScopedWakelock(lock);
        }

      private:
        OplusSscSubHal* mParent;
        sp<IHalProxyCallback> mRealCb;
    };

    int64_t effectivePeriodLocked() const {
        if (mWiseEnabled && mSynthEnabled) {
            if (mWisePeriodNs >= 0 && mSynthPeriodNs >= 0) {
                return std::min(mWisePeriodNs, mSynthPeriodNs);
            }
            return std::max(mWisePeriodNs, mSynthPeriodNs);
        }
        if (mSynthEnabled) {
            return mSynthPeriodNs;
        }
        if (mWiseEnabled) {
            return mWisePeriodNs;
        }
        return -1;
    }

    int64_t effectiveLatencyLocked() const {
        if (mWiseEnabled && mSynthEnabled) {
            return std::min(mWiseLatencyNs, mSynthLatencyNs);
        }
        return mSynthEnabled ? mSynthLatencyNs : mWiseLatencyNs;
    }

    void invalidateRgbCache(bool clearError = false) {
        std::lock_guard<std::mutex> cacheLock(mRgbMutex);
        mRgbCacheValid = false;
        mRgbCacheMaybeValid.store(false, std::memory_order_release);
        mRgbR = 0;
        mRgbG = 0;
        mRgbB = 0;
        mRgbTimestampNs = 0;
        if (clearError) {
            mLastCwbErrorNs = 0;
        }
    }

    void clearRgbError() {
        std::lock_guard<std::mutex> cacheLock(mRgbMutex);
        mLastCwbErrorNs = 0;
    }

    void recordRgbError(int64_t errorNs) {
        std::lock_guard<std::mutex> cacheLock(mRgbMutex);
        mRgbCacheValid = false;
        mRgbCacheMaybeValid.store(false, std::memory_order_release);
        mLastCwbErrorNs = errorNs;
    }

    Result applyAlsBatch(int32_t targetHandle, int64_t period, int64_t latency) {
        const Result res = mImpl->batch(targetHandle, period, latency);
        if (res == Result::OK) {
            std::lock_guard<std::mutex> lock(mStateMutex);
            const int64_t activePeriod = effectivePeriodLocked();
            const int64_t activeLatency = effectiveLatencyLocked();
            if (activePeriod < 0 || (activePeriod == period && activeLatency == latency)) {
                mAppliedPeriodNs = period;
                mAppliedLatencyNs = latency;
            }
        }
        return res;
    }

    void handlePostEvents(const sp<IHalProxyCallback>& realCb, const std::vector<Event>& events,
                          ScopedWakelock wakelock) {
        const int32_t wiseHandleFast = mWiseHandleAtomic.load(std::memory_order_acquire);
        bool hasWiseEvent = false;
        if (wiseHandleFast >= 0) {
            for (const auto& ev : events) {
                if (ev.sensorHandle == wiseHandleFast) {
                    hasWiseEvent = true;
                    break;
                }
            }
        }

        if (!hasWiseEvent) {
            realCb->postEvents(events, std::move(wakelock));
            return;
        }

        int32_t wiseHandle = -1;
        int32_t synthHandle = -1;
        bool wiseEnabled = false;
        bool synthEnabled = false;
        const FusionProfile* profile = nullptr;

        {
            std::lock_guard<std::mutex> lock(mStateMutex);
            wiseHandle = mWiseHandle;
            synthHandle = mSynthLightHandle;
            wiseEnabled = mWiseEnabled;
            synthEnabled = mSynthEnabled;
            profile = mProfile;
        }

        thread_local std::vector<Event> outEvents;
        outEvents.clear();
        outEvents.reserve(events.size() * 2);

        for (const auto& ev : events) {
            if (ev.sensorHandle != wiseHandle) {
                outEvents.push_back(ev);
                continue;
            }

            if (ev.sensorType == SensorType::META_DATA &&
                ev.u.meta.what == MetaDataEventType::META_DATA_FLUSH_COMPLETE) {
                bool emitWise = false;
                bool emitSynth = false;
                {
                    std::lock_guard<std::mutex> lock(mStateMutex);
                    if (!mPendingFlushes.empty()) {
                        const bool targetSynth = mPendingFlushes.front();
                        mPendingFlushes.pop_front();
                        emitSynth = targetSynth;
                        emitWise = !targetSynth;
                    } else if (mWiseEnabled) {
                        emitWise = true;
                    } else if (mSynthEnabled) {
                        emitSynth = true;
                    }
                }
                if (emitWise) {
                    outEvents.push_back(ev);
                }
                if (emitSynth && synthHandle >= 0) {
                    Event synthFlush = ev;
                    synthFlush.sensorHandle = synthHandle;
                    outEvents.push_back(synthFlush);
                }
                continue;
            }

            if (ev.sensorType == SensorType::META_DATA) {
                if (wiseEnabled) {
                    outEvents.push_back(ev);
                }
                if (synthEnabled && synthHandle >= 0) {
                    Event synthMeta = ev;
                    synthMeta.sensorHandle = synthHandle;
                    outEvents.push_back(synthMeta);
                }
                continue;
            }

            float compLux = 0.0f;
            const int32_t blLevel = mBacklightReader.read();
            if (blLevel > 0 && profile != nullptr) {
                uint8_t r = 0;
                uint8_t g = 0;
                uint8_t b = 0;
                bool rgbOk = false;
                bool needRefresh = false;
                const int64_t nowNs = ::android::elapsedRealtimeNano();
                {
                    std::lock_guard<std::mutex> cacheLock(mRgbMutex);
                    const int64_t ageNs = nowNs - mRgbTimestampNs;
                    if (mRgbCacheValid && ageNs <= kCwbCacheStaleNs) {
                        r = mRgbR;
                        g = mRgbG;
                        b = mRgbB;
                        rgbOk = true;
                    }
                    const bool errorReady = (mLastCwbErrorNs == 0) ||
                                            (nowNs - mLastCwbErrorNs) >= kCwbErrorBackoffNs;
                    if ((!mRgbCacheValid || ageNs >= kCwbRefreshIntervalNs) && errorReady) {
                        needRefresh = true;
                    }
                }
                if (needRefresh) {
                    requestWorkerPoll();
                }
                if (rgbOk) {
                    compLux = computeLeakLux(*profile, blLevel, r, g, b);
                }
            } else if (blLevel == 0 && mRgbCacheMaybeValid.load(std::memory_order_acquire)) {
                invalidateRgbCache(false);
            }

            const float netLux = std::max(0.0f, ev.u.data[0] - compLux);

            if (wiseEnabled) {
                Event wiseOut = ev;
                wiseOut.u.data[0] = netLux;
                outEvents.push_back(wiseOut);
            }
            if (synthEnabled && synthHandle >= 0) {
                Event synthOut{};
                synthOut.timestamp = ev.timestamp;
                synthOut.sensorHandle = synthHandle;
                synthOut.sensorType = SensorType::LIGHT;
                synthOut.u = EventPayload{};
                synthOut.u.scalar = netLux;
                outEvents.push_back(synthOut);
            }
        }

        if (!outEvents.empty()) {
            realCb->postEvents(outEvents, std::move(wakelock));
        }
    }

    void cwbWorkerLoop() {
        sp<ICwbService> cwbService;
        bool cwbEnabled = false;

        while (true) {
            CwbRect roi = kStk2600Profile.roi;
            {
                std::unique_lock<std::mutex> lock(mWorkerMutex);
                mWorkerCv.wait(lock,
                               [&] { return mStopWorker || (mWorkerActive && mPollRequested); });
                if (mStopWorker) {
                    break;
                }
                mPollRequested = false;
            }

            {
                std::lock_guard<std::mutex> stateLock(mStateMutex);
                if (mProfile != nullptr) {
                    roi = mProfile->roi;
                }
            }

            const int32_t blLevel = mBacklightReader.read();
            if (blLevel <= 0) {
                if (blLevel == 0 && mRgbCacheMaybeValid.load(std::memory_order_acquire)) {
                    invalidateRgbCache(false);
                }
                continue;
            }

            if (cwbService == nullptr) {
                cwbService = ICwbService::tryGetService();
                cwbEnabled = false;
                if (cwbService == nullptr) {
                    recordRgbError(::android::elapsedRealtimeNano());
                    continue;
                }
            }

            if (!cwbEnabled) {
                auto enableRet = cwbService->enable();
                if (!enableRet.isOk() || !static_cast<bool>(enableRet)) {
                    cwbService = nullptr;
                    recordRgbError(::android::elapsedRealtimeNano());
                    continue;
                }
                cwbEnabled = true;
            }

            Error cwbErr = Error::RESOUCE_BUSY;
            Rgb rgb{};
            auto ret = cwbService->getRGBValue(roi, [&](Error err, const Rgb& outRgb) {
                cwbErr = err;
                rgb = outRgb;
            });

            if (!ret.isOk()) {
                cwbService = nullptr;
                cwbEnabled = false;
                recordRgbError(::android::elapsedRealtimeNano());
                continue;
            }

            const int64_t nowNs = ::android::elapsedRealtimeNano();
            if (cwbErr == Error::NONE) {
                std::lock_guard<std::mutex> cacheLock(mRgbMutex);
                mRgbR = rgb[0];
                mRgbG = rgb[1];
                mRgbB = rgb[2];
                mRgbTimestampNs = nowNs;
                mRgbCacheValid = true;
                mRgbCacheMaybeValid.store(true, std::memory_order_release);
                mLastCwbErrorNs = 0;
            } else {
                recordRgbError(nowNs);
            }
        }
    }

    ISensorsSubHal* mImpl;
    std::atomic<int32_t> mWiseHandleAtomic{-1};
    BacklightReader mBacklightReader;
    std::mutex mStateMutex;
    sp<CallbackProxy> mCallbackProxy;
    int32_t mWiseHandle = -1;
    int32_t mSynthLightHandle = -1;
    bool mWiseEnabled = false;
    bool mSynthEnabled = false;
    int64_t mWisePeriodNs = -1;
    int64_t mSynthPeriodNs = -1;
    int64_t mWiseLatencyNs = 0;
    int64_t mSynthLatencyNs = 0;
    int64_t mAppliedPeriodNs = -1;
    int64_t mAppliedLatencyNs = 0;
    std::deque<bool> mPendingFlushes;
    const FusionProfile* mProfile = &kStk2600Profile;

    std::mutex mRgbMutex;
    std::atomic<bool> mRgbCacheMaybeValid{false};
    bool mRgbCacheValid = false;
    uint8_t mRgbR = 0;
    uint8_t mRgbG = 0;
    uint8_t mRgbB = 0;
    int64_t mRgbTimestampNs = 0;
    int64_t mLastCwbErrorNs = 0;

    std::mutex mWorkerMutex;
    std::condition_variable mWorkerCv;
    bool mStopWorker = false;
    bool mWorkerActive = false;
    bool mPollRequested = false;
    std::thread mWorkerThread;
};

}  // namespace

extern "C" __attribute__((visibility("default"))) ISensorsSubHal* sensorsHalGetSubHal_2_1(
        uint32_t* version) {
    static ISensorsSubHal* wrappedSubHal = [&]() -> ISensorsSubHal* {
        void* handle = dlopen(kSscSubHalLib, RTLD_NOW);
        if (handle == nullptr) {
            LOG(ERROR) << "Failed to dlopen " << kSscSubHalLib << ": " << dlerror();
            return nullptr;
        }
        auto origGetSubHal = reinterpret_cast<decltype(&sensorsHalGetSubHal_2_1)>(
                dlsym(handle, "sensorsHalGetSubHal_2_1"));
        if (origGetSubHal == nullptr) {
            LOG(ERROR) << "Failed to resolve sensorsHalGetSubHal_2_1 in " << kSscSubHalLib;
            return nullptr;
        }
        uint32_t origVersion = 0;
        ISensorsSubHal* origSubHal = origGetSubHal(&origVersion);
        if (origSubHal == nullptr || origVersion != SUB_HAL_2_1_VERSION) {
            LOG(ERROR) << "Unexpected SSC sub-HAL version: 0x" << std::hex << origVersion;
            return nullptr;
        }
        static OplusSscSubHal wrapper(origSubHal);
        return &wrapper;
    }();

    if (version != nullptr) {
        *version = SUB_HAL_2_1_VERSION;
    }
    return wrappedSubHal;
}
