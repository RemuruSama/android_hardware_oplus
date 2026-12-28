/*
 * Copyright (C) 2026 The LineageOS Project
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "sensors.ssc_oplus"

#include <V2_1/SubHal.h>
#include <android-base/file.h>
#include <android-base/logging.h>
#include <android-base/properties.h>
#include <android-base/strings.h>
#include <android/hardware_buffer.h>
#include <vndk/hardware_buffer.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <unistd.h>
#include <utils/SystemClock.h>
#include <vendor/display/config/2.0/IDisplayConfig.h>
#include <vendor/display/config/2.0/IDisplayConfigCallback.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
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
using ::android::hardware::Void;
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
using ::vendor::display::config::V2_0::IDisplayConfig;
using ::vendor::display::config::V2_0::IDisplayConfigCallback;

struct CwbRect {
    int32_t left;
    int32_t top;
    int32_t right;
    int32_t bottom;
};

using Rgb = std::array<uint8_t, 3>;

struct QtiCwbRect {
    uint32_t left;
    uint32_t top;
    uint32_t right;
    uint32_t bottom;
};

struct QtiCwbBufferParams {
    uint32_t disp_id;
    QtiCwbRect rect;
    bool post_processed;
};

constexpr uint32_t kQtiOpSetCwbOutputBuffer = 32;
constexpr uint32_t kQtiOpDestroy = 0xFFFF;

class CafCwbCallback : public IDisplayConfigCallback {
  public:
    Return<void> perform(uint32_t op_code, const hidl_vec<uint8_t>& input_params,
                         const hidl_vec<hidl_handle>& /*input_handles*/) override {
        if (op_code == kQtiOpSetCwbOutputBuffer) {
            int32_t err = -1;
            if (input_params.size() >= sizeof(int32_t)) {
                err = *reinterpret_cast<const int32_t*>(input_params.data());
            }
            {
                std::lock_guard<std::mutex> lock(mMutex);
                mError = err;
                mDone = true;
            }
            mCv.notify_all();
        }
        return Void();
    }

    void reset() {
        std::lock_guard<std::mutex> lock(mMutex);
        mDone = false;
        mError = -1;
    }

    bool waitDone(int64_t timeoutMs, int32_t* outError) {
        std::unique_lock<std::mutex> lock(mMutex);
        if (!mCv.wait_for(lock, std::chrono::milliseconds(timeoutMs), [&] { return mDone; })) {
            return false;
        }
        if (outError != nullptr) {
            *outError = mError;
        }
        return true;
    }

  private:
    std::mutex mMutex;
    std::condition_variable mCv;
    bool mDone = false;
    int32_t mError = -1;
};

class CafCwbClient {
  public:
    ~CafCwbClient() { disconnect(); }

    bool ensureConnected(uint32_t width, uint32_t height) {
        if (mDisplayConfig == nullptr) {
            mDisplayConfig = IDisplayConfig::tryGetService();
            if (mDisplayConfig == nullptr) {
                return false;
            }
            mCallback = new CafCwbCallback();
            int32_t regErr = -1;
            uint64_t handle = 0;
            auto ret = mDisplayConfig->registerClient(
                    "OplusSsc", mCallback, [&](int32_t err, uint64_t clientHandle) {
                        regErr = err;
                        handle = clientHandle;
                    });
            if (!ret.isOk() || regErr != 0) {
                mDisplayConfig = nullptr;
                mCallback = nullptr;
                return false;
            }
            mClientHandle = handle;
        }

        if (mBuffer == nullptr || mBufWidth != width || mBufHeight != height) {
            releaseBuffer();
            AHardwareBuffer_Desc desc{};
            desc.width = width;
            desc.height = height;
            desc.layers = 1;
            desc.format = AHARDWAREBUFFER_FORMAT_R8G8B8A8_UNORM;
            desc.usage = AHARDWAREBUFFER_USAGE_CPU_READ_OFTEN |
                         AHARDWAREBUFFER_USAGE_GPU_SAMPLED_IMAGE |
                         AHARDWAREBUFFER_USAGE_COMPOSER_OVERLAY;
            if (AHardwareBuffer_allocate(&desc, &mBuffer) != 0 || mBuffer == nullptr) {
                mBuffer = nullptr;
                return false;
            }
            mBufWidth = width;
            mBufHeight = height;
        }
        return true;
    }

    void disconnect() {
        if (mDisplayConfig != nullptr && mClientHandle != 0) {
            mDisplayConfig->perform(mClientHandle, kQtiOpDestroy, {}, {},
                                    [](int32_t, const hidl_vec<uint8_t>&,
                                       const hidl_vec<hidl_handle>&) {});
        }
        mClientHandle = 0;
        mDisplayConfig = nullptr;
        mCallback = nullptr;
        releaseBuffer();
    }

    bool capture(const CwbRect& roi, const std::vector<CwbRect>& cells,
                 std::array<Rgb, 40>& outCells, size_t& outCount) {
        outCount = 0;
        if (roi.right <= roi.left || roi.bottom <= roi.top || cells.empty() ||
            cells.size() > outCells.size()) {
            return false;
        }
        const uint32_t w = static_cast<uint32_t>(roi.right - roi.left);
        const uint32_t h = static_cast<uint32_t>(roi.bottom - roi.top);
        if (!ensureConnected(w, h)) {
            return false;
        }

        const native_handle_t* nativeHandle = AHardwareBuffer_getNativeHandle(mBuffer);
        if (nativeHandle == nullptr) {
            return false;
        }

        QtiCwbBufferParams params{};
        params.disp_id = 1;  // DisplayConfig::DisplayType::kPrimary
        params.rect = {static_cast<uint32_t>(roi.left), static_cast<uint32_t>(roi.top),
                       static_cast<uint32_t>(roi.right), static_cast<uint32_t>(roi.bottom)};
        params.post_processed = true;

        hidl_vec<uint8_t> inputParams;
        inputParams.setToExternal(reinterpret_cast<uint8_t*>(&params), sizeof(params));
        std::vector<hidl_handle> handleVec;
        handleVec.emplace_back(nativeHandle);
        hidl_vec<hidl_handle> inputHandles(handleVec);

        mCallback->reset();
        int32_t callErr = -1;
        auto ret = mDisplayConfig->perform(
                mClientHandle, kQtiOpSetCwbOutputBuffer, inputParams, inputHandles,
                [&](int32_t err, const hidl_vec<uint8_t>&, const hidl_vec<hidl_handle>&) {
                    callErr = err;
                });
        if (!ret.isOk()) {
            disconnect();
            return false;
        }
        if (callErr != 0) {
            return false;
        }

        int32_t cbErr = -1;
        if (!mCallback->waitDone(85, &cbErr) || cbErr != 0) {
            return false;
        }

        void* vaddr = nullptr;
        if (AHardwareBuffer_lock(mBuffer, AHARDWAREBUFFER_USAGE_CPU_READ_OFTEN, -1, nullptr,
                                 &vaddr) != 0 ||
            vaddr == nullptr) {
            return false;
        }

        AHardwareBuffer_Desc desc{};
        AHardwareBuffer_describe(mBuffer, &desc);
        const auto* base = static_cast<const uint8_t*>(vaddr);
        const uint32_t stridePx = desc.stride > 0 ? desc.stride : w;

        for (size_t i = 0; i < cells.size(); ++i) {
            const int32_t x0 = std::max(0, cells[i].left - roi.left);
            const int32_t y0 = std::max(0, cells[i].top - roi.top);
            const int32_t x1 = std::min(static_cast<int32_t>(w), cells[i].right - roi.left);
            const int32_t y1 = std::min(static_cast<int32_t>(h), cells[i].bottom - roi.top);
            uint64_t sumR = 0, sumG = 0, sumB = 0, cnt = 0;
            for (int32_t y = y0; y < y1; ++y) {
                const uint8_t* row = base + static_cast<size_t>(y) * stridePx * 4;
                for (int32_t x = x0; x < x1; ++x) {
                    const uint8_t* px = row + static_cast<size_t>(x) * 4;
                    sumR += px[0];
                    sumG += px[1];
                    sumB += px[2];
                    ++cnt;
                }
            }
            if (cnt > 0) {
                outCells[i] = {static_cast<uint8_t>((sumR + cnt / 2) / cnt),
                               static_cast<uint8_t>((sumG + cnt / 2) / cnt),
                               static_cast<uint8_t>((sumB + cnt / 2) / cnt)};
            } else {
                outCells[i] = {0, 0, 0};
            }
        }
        outCount = cells.size();
        AHardwareBuffer_unlock(mBuffer, nullptr);
        return true;
    }

  private:
    void releaseBuffer() {
        if (mBuffer != nullptr) {
            AHardwareBuffer_release(mBuffer);
            mBuffer = nullptr;
        }
        mBufWidth = 0;
        mBufHeight = 0;
    }

    sp<IDisplayConfig> mDisplayConfig;
    sp<CafCwbCallback> mCallback;
    uint64_t mClientHandle = 0;
    AHardwareBuffer* mBuffer = nullptr;
    uint32_t mBufWidth = 0;
    uint32_t mBufHeight = 0;
};

constexpr char kSscSubHalLib[] = "sensors.ssc.so";
constexpr char kBacklightPath[] = "/sys/class/backlight/panel0-backlight/brightness";
constexpr char kWiseLightType[] = "qti.sensor.wise_light";
constexpr int32_t kWiseLightTypeId = 33171103;
constexpr int64_t kCwbRefreshIntervalNs = 60000000LL;  // 60 ms
constexpr int64_t kCwbFallbackMaxNs = 3000000000LL;    // 3 s fallback on transient CWB error
constexpr int64_t kCwbErrorBackoffNs = 100000000LL;    // 100 ms
constexpr int64_t kCwbSyncWaitMs = 85;                 // Max wait for fresh CWB sample
constexpr size_t kMaxGridCells = 40;
constexpr float kCwbLutGamma = 2.20f;
constexpr float kContrastHetGain = 0.85f;
constexpr float kContrastHetScale = 140.0f;

struct ChannelPoly {
    float maxVal;
    float maxCal;
    float c1;
    float c2;
    float c3;
    float del;
};

struct PolyColorModel {
    ChannelPoly r;
    ChannelPoly g;
    ChannelPoly b;
    ChannelPoly w;
    float grayR;
    float grayG;
    float grayB;
};

struct PwmCurve {
    float sep1;
    float sep2;
    float sep3;
    float p1;
    float p2;
    float p3;
    float p4;
    float p5;
    float p6;
    float p7;
    float p8;
    float p9;
};

struct PolyLeakModel {
    PolyColorModel color;
    PwmCurve pwm;
};

struct RgbLeakKnot {
    float bl;
    float whiteLux;
    float whiteSlope;
    float weightR;
    float weightG;
    float weightB;
    float gamma;
    float linearMix;
    float crossRG;
    float crossGB;
    float crossRB;
    float crossRGB;
};

struct RgbKnotLeakModel {
    float calR;
    float calG;
    float calB;
    float crossGamma;
    const RgbLeakKnot* knots;
    size_t knotCount;
};

struct SpatialGrid {
    int32_t left;
    int32_t top;
    int32_t cellW;
    int32_t cellH;
    size_t cols;
    size_t rows;
    const float* weights;
};

struct FusionProfile {
    const PolyLeakModel* polyModel;
    const RgbKnotLeakModel* knotModel;
    CwbRect roi;
    const SpatialGrid* grid;
};

// Empirical optical leakage knots for STK2600 (project 23683, BOE AB727).
// Captures measured channel weights, drive-level gamma shift, pairwise/3-way OLED current droop,
// and monotone PCHIP white-emission tangents across panel0-backlight [8..3514].
constexpr RgbLeakKnot kStk2600Knots[] = {
        {8.0f, 31.80f, 0.025000f, 0.15625f, 0.53125f, 0.09375f, 1.4925f, 0.1400f, -0.21875f,
         0.00000f, 0.00000f, 0.00000f},
        {15.0f, 32.00f, 0.040000f, 0.15625f, 0.53125f, 0.09375f, 1.4925f, 0.1400f, -0.21875f,
         0.00000f, 0.00000f, 0.00000f},
        {25.0f, 32.55f, 0.062000f, 0.15625f, 0.53125f, 0.09375f, 1.4925f, 0.1400f, -0.21875f,
         0.00000f, 0.00000f, 0.00000f},
        {58.0f, 34.95f, 0.069000f, 0.17647f, 0.55882f, 0.08824f, 1.4278f, 0.1400f, -0.19118f,
         0.01471f, 0.00000f, 0.00000f},
        {90.0f, 37.00f, 0.072000f, 0.19444f, 0.55556f, 0.08333f, 1.4497f, 0.1400f, -0.16667f,
         0.00000f, 0.00000f, 0.00000f},
        {254.0f, 50.95f, 0.097142f, 0.18002f, 0.56001f, 0.10001f, 1.5263f, 0.1091f, -0.15996f,
         0.02004f, -0.01996f, 0.00023f},
        {397.0f, 66.0f, 0.143361f, 0.19697f, 0.54256f, 0.10606f, 1.5707f, 0.1281f, -0.14215f,
         -0.00578f, -0.01079f, -0.00721f},
        {581.0f, 104.0f, 0.265557f, 0.22109f, 0.53840f, 0.11533f, 1.7005f, 0.1000f, -0.11561f,
         -0.00983f, -0.00022f, -0.00082f},
        {764.0f, 172.0f, 0.391526f, 0.23837f, 0.54654f, 0.12791f, 1.8324f, 0.1174f, -0.08134f,
         0.00587f, 0.00002f, 0.01175f},
        {969.0f, 257.0f, 0.453736f, 0.25298f, 0.55648f, 0.13235f, 1.9727f, 0.1315f, -0.05818f,
         0.01575f, -0.00371f, 0.01145f},
        {1234.0f, 391.0f, 0.585725f, 0.26598f, 0.55319f, 0.13555f, 1.9929f, 0.1406f, -0.04451f,
         0.01431f, 0.00106f, 0.01435f},
        {1520.0f, 591.0f, 0.758604f, 0.27584f, 0.56011f, 0.13709f, 2.1150f, 0.1500f, -0.03372f,
         0.01873f, 0.00181f, 0.01334f},
        {1786.0f, 811.0f, 0.886360f, 0.28360f, 0.56394f, 0.14057f, 2.0931f, 0.1252f, -0.02254f,
         0.02185f, 0.00433f, 0.01473f},
        {2051.0f, 1064.0f, 0.979075f, 0.29046f, 0.56677f, 0.14572f, 2.1106f, 0.1120f, -0.01491f,
         0.02926f, 0.00670f, 0.01765f},
        {2297.0f, 1311.0f, 1.071594f, 0.29825f, 0.56897f, 0.15027f, 2.0879f, 0.0968f, -0.00698f,
         0.03116f, 0.00959f, 0.01546f},
        {2562.0f, 1616.0f, 1.242496f, 0.30512f, 0.57554f, 0.15474f, 2.1029f, 0.0865f, 0.00012f,
         0.03911f, 0.01374f, 0.01716f},
        {2820.0f, 1964.0f, 1.369811f, 0.31161f, 0.58059f, 0.15784f, 2.0707f, 0.0733f, 0.00690f,
         0.04305f, 0.01620f, 0.01524f},
        {3073.0f, 2316.0f, 1.458197f, 0.31696f, 0.58725f, 0.16195f, 2.0918f, 0.0645f, 0.01347f,
         0.05147f, 0.01995f, 0.01842f},
        {3298.0f, 2660.0f, 1.575807f, 0.32368f, 0.59407f, 0.16541f, 2.0601f, 0.0498f, 0.02010f,
         0.05619f, 0.02402f, 0.01685f},
        {3514.0f, 3011.0f, 1.672075f, 0.32882f, 0.60148f, 0.16674f, 2.0583f, 0.0422f, 0.02364f,
         0.06350f, 0.02863f, 0.01851f},
};

constexpr RgbKnotLeakModel kStk2600LeakModel = {
        .calR = 246.0f,
        .calG = 253.0f,
        .calB = 255.0f,
        .crossGamma = 1.20f,
        .knots = kStk2600Knots,
        .knotCount = sizeof(kStk2600Knots) / sizeof(kStk2600Knots[0]),
};

// Empirically measured 2D optical aperture PSF weights over 8x5 sub-cells (10x12 px each)
// spanning [754, 17, 834, 77] around the photodiode centroid (793.2, 46.2). Using an 8x5 grid
// eliminates NotificationShade top-padding dilution, aligns column width (10px) across CWB's 3x3
// sampling phase, and prevents single-ROI averaging artifacts on high-contrast status-bar UIs.
constexpr float kStk2600GridWeights[kMaxGridCells] = {
        0.000170f, 0.000830f, 0.005633f, 0.014521f, 0.014109f, 0.005152f, 0.000727f, 0.000165f,
        0.000370f, 0.005735f, 0.037836f, 0.086587f, 0.084536f, 0.034883f, 0.004937f, 0.000323f,
        0.000599f, 0.010764f, 0.066401f, 0.139920f, 0.137159f, 0.061519f, 0.009286f, 0.000504f,
        0.000354f, 0.005365f, 0.035596f, 0.081997f, 0.080032f, 0.032803f, 0.004618f, 0.000310f,
        0.000167f, 0.000736f, 0.004924f, 0.012742f, 0.012378f, 0.004503f, 0.000647f, 0.000162f,
};

constexpr SpatialGrid kStk2600Grid = {
        .left = 754,
        .top = 17,
        .cellW = 10,
        .cellH = 12,
        .cols = 8,
        .rows = 5,
        .weights = kStk2600GridWeights,
};

constexpr FusionProfile kStk2600Profile = {
        .polyModel = nullptr,
        .knotModel = &kStk2600LeakModel,
        .roi = {754, 17, 834, 77},
        .grid = &kStk2600Grid,
};

// Calibration profile for project 23683 TCS3701 variant from stock oplus_fusion_light_args*.xml
constexpr PolyLeakModel kTcs3701LeakModel = {
        .color =
                {
                        .r = {1250.0f, 1250.0f, 0.000019f, 0.0129f, 0.5552f, 0.0f},
                        .g = {1179.0f, 1179.0f, 0.000013f, 0.0153f, -0.1211f, 0.0f},
                        .b = {525.0f, 525.0f, 0.000007f, 0.0065f, -0.0506f, 0.0f},
                        .w = {275.0f, 275.0f, 0.000004f, 0.0032f, 0.005f, 0.0f},
                        .grayR = 0.48f,
                        .grayG = 0.361f,
                        .grayB = 0.159f,
                },
        .pwm =
                {
                        .sep1 = 120.0f,
                        .sep2 = 900.0f,
                        .sep3 = 2350.0f,
                        .p1 = 0.00007f,
                        .p2 = -0.0056f,
                        .p3 = 9.808f,
                        .p4 = 0.000085f,
                        .p5 = -0.0186f,
                        .p6 = 9.627f,
                        .p7 = 0.000063f,
                        .p8 = 0.1149f,
                        .p9 = -182.95f,
                },
};

constexpr FusionProfile kTcs3701Profile = {
        .polyModel = &kTcs3701LeakModel,
        .knotModel = nullptr,
        .roi = {774, 30, 808, 64},
        .grid = nullptr,
};

float lerp(float a, float b, float t) {
    return a + (b - a) * t;
}

float evalScaledPoly(const ChannelPoly& p, float v, float scale) {
    const float poly = p.c1 * v * v * v + p.c2 * v * v + p.c3 * v + p.del;
    return std::max(0.0f, poly * scale);
}

float evalPolyLeakLux(const PolyLeakModel& model, int32_t blLevel, uint8_t r, uint8_t g,
                      uint8_t b) {
    const PolyColorModel& cm = model.color;
    const float rf = static_cast<float>(r);
    const float gf = static_cast<float>(g);
    const float bf = static_cast<float>(b);
    const float wf = cm.grayR * rf + cm.grayG * gf + cm.grayB * bf;
    const float wScale = (cm.r.maxVal + cm.g.maxVal + cm.b.maxVal - cm.w.maxVal) / cm.w.maxCal;
    const float base = evalScaledPoly(cm.r, rf, cm.r.maxVal / cm.r.maxCal) +
                       evalScaledPoly(cm.g, gf, cm.g.maxVal / cm.g.maxCal) +
                       evalScaledPoly(cm.b, bf, cm.b.maxVal / cm.b.maxCal) -
                       evalScaledPoly(cm.w, wf, wScale);
    if (base <= 0.0f) {
        return 0.0f;
    }

    const PwmCurve& pwm = model.pwm;
    const float bl = std::max(static_cast<float>(blLevel), pwm.sep1);
    float rawPwm = 0.0f;
    if (bl < pwm.sep2) {
        rawPwm = pwm.p1 * bl * bl + pwm.p2 * bl + pwm.p3;
    } else if (bl < pwm.sep3) {
        rawPwm = pwm.p4 * bl * bl + pwm.p5 * bl + pwm.p6;
    } else {
        rawPwm = pwm.p7 * bl * bl + pwm.p8 * bl + pwm.p9;
    }
    return base * (std::max(0.0f, rawPwm) / 1000.0f);
}

float evalPchipSegment(const RgbLeakKnot& lo, const RgbLeakKnot& hi, float bl) {
    const float h = hi.bl - lo.bl;
    const float t = (bl - lo.bl) / h;
    const float t2 = t * t;
    const float t3 = t2 * t;
    const float h00 = 2.0f * t3 - 3.0f * t2 + 1.0f;
    const float h10 = t3 - 2.0f * t2 + t;
    const float h01 = -2.0f * t3 + 3.0f * t2;
    const float h11 = t3 - t2;
    return h00 * lo.whiteLux + h10 * h * lo.whiteSlope + h01 * hi.whiteLux +
           h11 * h * hi.whiteSlope;
}

bool interpolateKnot(const RgbKnotLeakModel& model, int32_t blLevel, RgbLeakKnot& interp) {
    if (model.knotCount == 0) {
        return false;
    }

    const float bl = static_cast<float>(blLevel);
    const RgbLeakKnot& first = model.knots[0];
    const RgbLeakKnot& last = model.knots[model.knotCount - 1];

    if (bl <= first.bl) {
        interp = first;
        interp.whiteLux = std::max(0.0f, first.whiteLux + first.whiteSlope * (bl - first.bl));
    } else if (bl >= last.bl) {
        interp = last;
        interp.whiteLux = last.whiteLux + last.whiteSlope * (bl - last.bl);
    } else {
        size_t idx = 0;
        while (idx + 1 < model.knotCount && model.knots[idx + 1].bl < bl) {
            ++idx;
        }
        const RgbLeakKnot& lo = model.knots[idx];
        const RgbLeakKnot& hi = model.knots[idx + 1];
        const float u = (bl - lo.bl) / (hi.bl - lo.bl);
        interp.bl = bl;
        interp.whiteLux = evalPchipSegment(lo, hi, bl);
        interp.whiteSlope = 0.0f;
        interp.weightR = lerp(lo.weightR, hi.weightR, u);
        interp.weightG = lerp(lo.weightG, hi.weightG, u);
        interp.weightB = lerp(lo.weightB, hi.weightB, u);
        interp.gamma = lerp(lo.gamma, hi.gamma, u);
        interp.linearMix = lerp(lo.linearMix, hi.linearMix, u);
        interp.crossRG = lerp(lo.crossRG, hi.crossRG, u);
        interp.crossGB = lerp(lo.crossGB, hi.crossGB, u);
        interp.crossRB = lerp(lo.crossRB, hi.crossRB, u);
        interp.crossRGB = lerp(lo.crossRGB, hi.crossRGB, u);
    }
    return interp.whiteLux > 0.0f;
}

float evalInterpolatedKnotLux(const RgbKnotLeakModel& model, const RgbLeakKnot& interp, uint8_t r,
                              uint8_t g, uint8_t b, float het) {
    if (r == 0 && g == 0 && b == 0) {
        return 0.0f;
    }

    auto channelDrive = [&](uint8_t val, float cal, float& crossOut) {
        if (val == 0) {
            crossOut = 0.0f;
            return 0.0f;
        }
        const float x = std::min(1.0f, static_cast<float>(val) / cal);
        crossOut = std::pow(x, model.crossGamma);
        const float fSolid =
                interp.linearMix * x + (1.0f - interp.linearMix) * std::pow(x, interp.gamma);
        if (het <= 0.0f) {
            return fSolid;
        }
        // CWB averages pixels via a ~2.20 gamma LUT, so mixed black+bright cells carry less linear
        // emission than an equivalent solid gray color at low/mid drive gamma.
        const float fLut = std::pow(x, kCwbLutGamma);
        return lerp(fSolid, fLut, het);
    };

    float xr = 0.0f;
    float xg = 0.0f;
    float xb = 0.0f;
    const float fr = channelDrive(r, model.calR, xr);
    const float fg = channelDrive(g, model.calG, xg);
    const float fb = channelDrive(b, model.calB, xb);

    const float rel =
            (interp.weightR * fr + interp.weightG * fg + interp.weightB * fb) -
            (interp.crossRG * xr * xg + interp.crossGB * xg * xb + interp.crossRB * xr * xb) +
            interp.crossRGB * xr * xg * xb;
    return std::max(0.0f, interp.whiteLux * rel);
}

std::vector<CwbRect> buildProfileRects(const FusionProfile& prof) {
    if (prof.grid == nullptr) {
        return {prof.roi};
    }
    const SpatialGrid& g = *prof.grid;
    std::vector<CwbRect> rects;
    rects.reserve(g.rows * g.cols);
    for (size_t iy = 0; iy < g.rows; ++iy) {
        const int32_t top = g.top + static_cast<int32_t>(iy) * g.cellH;
        const int32_t bottom = top + g.cellH;
        for (size_t ix = 0; ix < g.cols; ++ix) {
            const int32_t left = g.left + static_cast<int32_t>(ix) * g.cellW;
            rects.push_back({left, top, left + g.cellW, bottom});
        }
    }
    return rects;
}

float computeProfileLeakLux(const FusionProfile& prof, int32_t blLevel, const Rgb* cells,
                            size_t count) {
    if (blLevel <= 0 || cells == nullptr || count == 0) {
        return 0.0f;
    }

    if (prof.grid != nullptr && prof.knotModel != nullptr &&
        count == prof.grid->rows * prof.grid->cols) {
        RgbLeakKnot interp{};
        if (!interpolateKnot(*prof.knotModel, blLevel, interp)) {
            return 0.0f;
        }
        const SpatialGrid& grid = *prof.grid;
        float totalLux = 0.0f;
        auto channelMaxDiff = [](const Rgb& a, const Rgb& b) {
            int32_t diff = 0;
            for (size_t ch = 0; ch < 3; ++ch) {
                diff = std::max(
                        diff, std::abs(static_cast<int32_t>(a[ch]) - static_cast<int32_t>(b[ch])));
            }
            return diff;
        };

        for (size_t iy = 0; iy < grid.rows; ++iy) {
            for (size_t ix = 0; ix < grid.cols; ++ix) {
                const size_t idx = iy * grid.cols + ix;
                const Rgb& c = cells[idx];
                int32_t maxDiff = 0;
                auto updateDiff = [&](size_t ny, size_t nx) {
                    maxDiff = std::max(maxDiff, channelMaxDiff(c, cells[ny * grid.cols + nx]));
                };
                if (iy > 0) {
                    updateDiff(iy - 1, ix);
                }
                if (iy + 1 < grid.rows) {
                    updateDiff(iy + 1, ix);
                }
                if (ix > 0) {
                    updateDiff(iy, ix - 1);
                }
                if (ix + 1 < grid.cols) {
                    updateDiff(iy, ix + 1);
                }
                const float het = kContrastHetGain *
                                  std::min(1.0f, static_cast<float>(maxDiff) / kContrastHetScale);
                totalLux += grid.weights[idx] *
                            evalInterpolatedKnotLux(*prof.knotModel, interp, c[0], c[1], c[2], het);
            }
        }
        return totalLux;
    }

    const Rgb& single = cells[0];
    if (prof.knotModel != nullptr) {
        RgbLeakKnot interp{};
        if (!interpolateKnot(*prof.knotModel, blLevel, interp)) {
            return 0.0f;
        }
        return evalInterpolatedKnotLux(*prof.knotModel, interp, single[0], single[1], single[2],
                                       0.0f);
    }
    if (prof.polyModel != nullptr) {
        return evalPolyLeakLux(*prof.polyModel, blLevel, single[0], single[1], single[2]);
    }
    return 0.0f;
}

class BacklightReader {
  public:
    explicit BacklightReader(const char* path = kBacklightPath) : mPath(path) {}
    ~BacklightReader() { closeLocked(); }

    int32_t read() {
        std::lock_guard<std::mutex> lock(mMutex);
        char buf[32] = {};
        ssize_t n = -1;
        for (int attempt = 0; attempt < 2; ++attempt) {
            if (mFd < 0) {
                mFd = TEMP_FAILURE_RETRY(open(mPath, O_RDONLY | O_CLOEXEC));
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
    const char* mPath;
    int mFd = -1;
};


bool isAlsCompensationEnabled() {
    const std::string prop = android::base::GetProperty("persist.vendor.oplus.als_compensation", "");
    if (prop == "false" || prop == "0") {
        return false;
    }
    if (prop == "true" || prop == "1") {
        return true;
    }
    static const bool kDefaultEnabled = []() {
        std::string prj;
        if (android::base::ReadFileToString("/proc/oplusVersion/prjName", &prj)) {
            prj = android::base::Trim(prj);
            // kStk2600Profile is calibrated for project 23683 (BOE AB727).
            // Disable CWB leakage subtraction on project 23682 (Tianma ILI7838A)
            // to prevent over-subtraction to 0.0 lux and 5 Hz SDM CWB teardown spam.
            if (prj == "23682") {
                LOG(INFO) << "Disabling CWB ALS compensation for project " << prj;
                return false;
            }
        }
        return true;
    }();
    return kDefaultEnabled;
}

class OplusSscSubHal : public ISensorsSubHal {
  public:
    explicit OplusSscSubHal(ISensorsSubHal* impl) : mImpl(impl) {
        mWorkerThread = std::thread(&OplusSscSubHal::cwbWorkerLoop, this);
    }

    ~OplusSscSubHal() override {
        {
            std::lock_guard<std::mutex> lock(mWorkerMutex);
            mStopWorker = true;
            mWorkerRunnableAtomic.store(false, std::memory_order_release);
        }
        mWorkerCv.notify_all();
        mRgbCv.notify_all();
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
        if (active && !isAlsCompensationEnabled()) {
            active = false;
            pollNow = false;
        }
        bool needWake = false;
        {
            std::lock_guard<std::mutex> lock(mWorkerMutex);
            mWorkerActive = active;
            mWorkerRunnableAtomic.store(active && !mStopWorker, std::memory_order_release);
            if (active) {
                mDisableRequested = false;
                if (pollNow) {
                    mPollRequested = true;
                    needWake = true;
                }
            } else {
                mPollRequested = false;
                if (mCwbEnabledAtomic.load(std::memory_order_acquire)) {
                    mDisableRequested = true;
                    needWake = true;
                }
            }
        }
        if (needWake) {
            mWorkerCv.notify_one();
        }
        if (!active) {
            mRgbCv.notify_all();
        }
    }

    bool requestWorkerPoll() {
        bool active = false;
        {
            std::lock_guard<std::mutex> lock(mWorkerMutex);
            active = mWorkerActive && !mStopWorker;
            if (active) {
                mDisableRequested = false;
                mPollRequested = true;
            }
        }
        if (active) {
            mWorkerCv.notify_one();
        }
        return active;
    }

    void requestWorkerDisable() {
        {
            std::lock_guard<std::mutex> lock(mWorkerMutex);
            mPollRequested = false;
            mDisableRequested = true;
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
        {
            std::lock_guard<std::mutex> cacheLock(mRgbMutex);
            mRgbCacheValid = false;
            mRgbCacheMaybeValid.store(false, std::memory_order_release);
            mRgbCount = 0;
            mRgbTimestampNs = 0;
            if (clearError) {
                mLastCwbErrorNs = 0;
            }
            ++mRgbAttemptSeq;
        }
        mRgbCv.notify_all();
    }

    void clearRgbError() {
        std::lock_guard<std::mutex> cacheLock(mRgbMutex);
        mLastCwbErrorNs = 0;
    }

    void recordRgbError(int64_t errorNs) {
        {
            std::lock_guard<std::mutex> cacheLock(mRgbMutex);
            // Keep last valid RGB across transient CWB errors until kCwbFallbackMaxNs expires
            // instead of dropping compensation to zero on a single failed frame readback.
            mLastCwbErrorNs = errorNs;
            ++mRgbAttemptSeq;
        }
        mRgbCv.notify_all();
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

            float netLux = std::max(0.0f, ev.u.data[0]);
            if (isAlsCompensationEnabled()) {
                bool cwbUnavailable = false;
                const float compLux = samplePanelLeakLux(profile, &cwbUnavailable);
                netLux = std::max(0.0f, ev.u.data[0] - compLux);
                if (cwbUnavailable && mHasLastValidNetLux) {
                    netLux = mLastValidNetLux;
                } else if (!cwbUnavailable) {
                    mLastValidNetLux = netLux;
                    mHasLastValidNetLux = true;
                }
            }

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

    void handleZeroBacklight() {
        if (mRgbCacheMaybeValid.load(std::memory_order_acquire)) {
            invalidateRgbCache(false);
        }
        if (mCwbEnabledAtomic.load(std::memory_order_acquire)) {
            requestWorkerDisable();
        }
    }

    float samplePanelLeakLux(const FusionProfile* profile, bool* cwbUnavailable) {
        if (cwbUnavailable != nullptr) {
            *cwbUnavailable = false;
        }
        if (mDimAlphaReader.read() > 0) {
            if (cwbUnavailable != nullptr) {
                *cwbUnavailable = true;
            }
            return 0.0f;
        }
        int32_t blLevel = mBacklightReader.read();
        if (blLevel <= 0 || profile == nullptr) {
            if (blLevel == 0) {
                handleZeroBacklight();
            }
            return 0.0f;
        }

        const size_t expectedCount =
                (profile->grid != nullptr) ? (profile->grid->rows * profile->grid->cols) : 1;
        std::array<Rgb, kMaxGridCells> cells{};
        size_t cellCount = 0;
        bool rgbOk = false;
        bool needSyncWait = false;
        uint64_t waitStartSeq = 0;
        const int64_t nowNs = ::android::elapsedRealtimeNano();
        auto readCachedRgbLocked = [&](int64_t tsNs, int64_t maxAgeNs) {
            if (!mRgbCacheValid || mRgbCount != expectedCount || mRgbCount > kMaxGridCells ||
                (tsNs - mRgbTimestampNs) > maxAgeNs) {
                return false;
            }
            cellCount = mRgbCount;
            std::copy_n(mRgbCells.begin(), cellCount, cells.begin());
            return true;
        };

        {
            std::lock_guard<std::mutex> cacheLock(mRgbMutex);
            const bool errorReady =
                    (mLastCwbErrorNs == 0) || (nowNs - mLastCwbErrorNs) >= kCwbErrorBackoffNs;
            if (readCachedRgbLocked(nowNs, kCwbRefreshIntervalNs - 1)) {
                rgbOk = true;
            } else if (errorReady) {
                needSyncWait = true;
                waitStartSeq = mRgbAttemptSeq;
            } else {
                rgbOk = readCachedRgbLocked(nowNs, kCwbFallbackMaxNs);
            }
        }

        if (needSyncWait) {
            const bool workerActive = requestWorkerPoll();
            std::unique_lock<std::mutex> cacheLock(mRgbMutex);
            if (workerActive) {
                mRgbCv.wait_for(cacheLock, std::chrono::milliseconds(kCwbSyncWaitMs), [&] {
                    return mRgbAttemptSeq != waitStartSeq ||
                           !mWorkerRunnableAtomic.load(std::memory_order_acquire);
                });
            }
            rgbOk = readCachedRgbLocked(::android::elapsedRealtimeNano(), kCwbFallbackMaxNs);
            cacheLock.unlock();
            const int32_t postBl = mBacklightReader.read();
            if (postBl >= 0) {
                blLevel = postBl;
            }
        }

        if (blLevel == 0) {
            handleZeroBacklight();
            return 0.0f;
        }
        if (rgbOk && blLevel > 0) {
            return computeProfileLeakLux(*profile, blLevel, cells.data(), cellCount);
        }
        if (cwbUnavailable != nullptr && blLevel > 0) {
            std::lock_guard<std::mutex> cacheLock(mRgbMutex);
            if (mLastCwbErrorNs != 0) {
                *cwbUnavailable = true;
            }
        }
        return 0.0f;
    }

    void disableCwbIfNeeded(CafCwbClient& cwbClient, bool& cwbEnabled) {
        if (!cwbEnabled) {
            return;
        }
        cwbClient.disconnect();
        cwbEnabled = false;
        mCwbEnabledAtomic.store(false, std::memory_order_release);
    }

    void cwbWorkerLoop() {
        CafCwbClient cwbClient;
        bool cwbEnabled = false;
        const FusionProfile* cachedProfile = nullptr;
        std::vector<CwbRect> cachedRects;

        while (true) {
            const FusionProfile* prof = &kStk2600Profile;
            bool doDisable = false;
            {
                std::unique_lock<std::mutex> lock(mWorkerMutex);
                mWorkerCv.wait(lock, [&] {
                    return mStopWorker || mDisableRequested || (mWorkerActive && mPollRequested);
                });
                if (mStopWorker) {
                    break;
                }
                doDisable = mDisableRequested || !mWorkerActive;
                mDisableRequested = false;
                mPollRequested = false;
            }
            if (doDisable) {
                disableCwbIfNeeded(cwbClient, cwbEnabled);
                invalidateRgbCache(false);
                continue;
            }

            {
                std::lock_guard<std::mutex> stateLock(mStateMutex);
                if (mProfile != nullptr) {
                    prof = mProfile;
                }
            }

            const int32_t blLevel = mBacklightReader.read();
            if (blLevel <= 0) {
                if (blLevel == 0) {
                    disableCwbIfNeeded(cwbClient, cwbEnabled);
                }
                invalidateRgbCache(false);
                continue;
            }

            if (prof != cachedProfile) {
                cachedRects = buildProfileRects(*prof);
                cachedProfile = prof;
            }
            if (cachedRects.empty() || cachedRects.size() > kMaxGridCells) {
                recordRgbError(::android::elapsedRealtimeNano());
                continue;
            }

            std::array<Rgb, kMaxGridCells> fetchedCells{};
            size_t fetchedCount = 0;
            const bool ok = cwbClient.capture(prof->roi, cachedRects, fetchedCells, fetchedCount);
            const int64_t nowNs = ::android::elapsedRealtimeNano();

            if (ok && fetchedCount == cachedRects.size()) {
                cwbEnabled = true;
                mCwbEnabledAtomic.store(true, std::memory_order_release);
                {
                    std::lock_guard<std::mutex> cacheLock(mRgbMutex);
                    std::copy_n(fetchedCells.begin(), fetchedCount, mRgbCells.begin());
                    mRgbCount = fetchedCount;
                    mRgbTimestampNs = nowNs;
                    mRgbCacheValid = true;
                    mRgbCacheMaybeValid.store(true, std::memory_order_release);
                    mLastCwbErrorNs = 0;
                    ++mRgbAttemptSeq;
                }
                mRgbCv.notify_all();
            } else {
                recordRgbError(nowNs);
            }
        }
        disableCwbIfNeeded(cwbClient, cwbEnabled);
    }

    ISensorsSubHal* mImpl;
    std::atomic<int32_t> mWiseHandleAtomic{-1};
    BacklightReader mBacklightReader;
    BacklightReader mDimAlphaReader{"/sys/kernel/oplus_display/dim_alpha"};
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
    std::condition_variable mRgbCv;
    std::atomic<bool> mRgbCacheMaybeValid{false};
    bool mRgbCacheValid = false;
    std::array<Rgb, kMaxGridCells> mRgbCells{};
    size_t mRgbCount = 0;
    int64_t mRgbTimestampNs = 0;
    int64_t mLastCwbErrorNs = 0;
    uint64_t mRgbAttemptSeq = 0;
    float mLastValidNetLux = 0.0f;
    bool mHasLastValidNetLux = false;

    std::mutex mWorkerMutex;
    std::condition_variable mWorkerCv;
    std::atomic<bool> mWorkerRunnableAtomic{false};
    std::atomic<bool> mCwbEnabledAtomic{false};
    bool mStopWorker = false;
    bool mWorkerActive = false;
    bool mPollRequested = false;
    bool mDisableRequested = false;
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
