#pragma once

// FSM settle times, from B185 (2026-10-28: mean position on UNIFORM3D and FERMAT) and B228 (rig 2026-11-08:
// frame-for-frame background cancellation). The acquisition program (irimas-tdm-acquisition src/scan_schedule.cpp)
// uses the same scan tiers when FSM_SETTLE_MS is not set.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace fsm_settle {

// Scan acquisitions: the camera is software-triggered the settle time after each DAC command.
// 5 ms matched 300 ms on UNIFORM3D, whose steps were 0.40-0.46 V (95 %) and at most 0.73 V; FERMAT jumps of 1 V and
// more were still 5-14 % short at 5 ms, and nothing resolved 0.5-1 V. So 5 ms needs both bounds.
constexpr double kSmallStepV = 0.75;          // largest step
constexpr double kSmallTypicalStepV = 0.5;    // 95th percentile of the steps
constexpr double kTypicalQuantile = 0.95;
// B228: larger jumps at 10 ms do not repeat frame for frame, so static scatter does not cancel. At live pupil limits,
// ring FERMAT 400 reaches 0.85 V (NA_COND_LIM 0.965) / 0.88 V (1), UNIFORM3D 200 0.98 V (1); UNIFORM3D 400 stays 5 ms.
// 1.0 V keeps these scans at 10 ms or less with margin for recalibrated limits; 0.80-1.0 V at 10 ms is extrapolated
// from smooth-scan controls.
constexpr double kScanStepV = 1.0;
// B185's mean-position criterion: a fresh live frame needs the mean position, not run-to-run repetition.
constexpr double kLiveStepV = 6.1;
constexpr int kSmallStepMs = 5;
constexpr int kMs = 10;
// B228: repeated on random jumps up to 5.9 V; also used for the never-measured (0, 8 V) intensity-reference move
// and an unknown plan.
constexpr int kLargeStepMs = 100;

// The Auto settle of a scan from its largest consecutive command step and the 95th percentile of its steps.
inline int scanMs(double max_step_v, double typical_step_v) {
    if (!(max_step_v >= 0)) return kLargeStepMs;
    if (max_step_v <= kSmallStepV && typical_step_v <= kSmallTypicalStepV) return kSmallStepMs;
    return max_step_v <= kScanStepV ? kMs : kLargeStepMs;
}

// Include the centre in command_count. An unknown plan needs the conservative wait.
inline int scanPlanMs(std::size_t command_count, double max_step_v, double typical_step_v) {
    return command_count == 0 ? kLargeStepMs : scanMs(max_step_v, typical_step_v);
}

// The step below which `fraction` of the steps lie (nearest rank); 0 without steps.
inline double stepQuantile(std::vector<double> steps, double fraction) {
    if (steps.empty()) return 0;
    const double n = static_cast<double>(steps.size());
    const std::size_t rank =
        static_cast<std::size_t>(std::min(std::max(std::ceil(fraction * n), 1.0), n)) - 1;
    std::nth_element(steps.begin(), steps.begin() + rank, steps.end());
    return steps[rank];
}

// Live tools move the FSM, wait, then take a fresh camera frame. Guided recording and the centre levelling (liveMs)
// take a free-running frame after the wait, with one frame period for transfer: a frame arriving just after the wait
// started its exposure about (one frame period - transfer + exposure) before it; the transfer takes at most about one
// frame period, so every move waits the settle plus the exposure, and moves over 0.55 V one frame period more (margin
// for host queueing and a lagging frame-rate estimate).
// The exposure sweep (liveStepMs per Euclidean command step) runs on the FSM probe driver (fsm_probe.h), as the other
// probe loops: B423, it takes the first frame exposed after the wait (the camera's exposure-start timestamp, and the
// software trigger fired when the wait ends; without a timestamp, a frame that arrived one frame period after it); the
// wait keeps the exposure and the large-step frame period of liveMs.
constexpr double kLiveLargeStepV = 0.55;
constexpr int kUnknownFrameMs = 100;  // frame-period fallback when the camera's frame rate is unknown

inline int frameMs(double fps) { return fps > 0 ? int(std::ceil(1000.0 / fps)) : kUnknownFrameMs; }
inline int exposureMs(double exposure_us) { return exposure_us > 0 ? int(std::ceil(exposure_us * 1e-3)) : 0; }

// A live tool's wait after a move (before its own one-frame fence): settle (10 ms or the Fixed value) + exposure,
// + one frame period for a large move or one of unknown size.
inline int liveMs(int settle_ms, double exposure_us, double fps, bool large) {
    return std::max(0, settle_ms) + exposureMs(exposure_us) + (large ? frameMs(fps) : 0);
}

// A sweep knows each Euclidean command step: Auto uses the mean-position tiers; an unknown step keeps 100 ms.
// The probe driver then takes the first frame exposed after this wait (no frame period added for transfer).
inline int liveStepMs(double step_v, int fixed_settle_ms, double exposure_us, double fps) {
    const int settle = fixed_settle_ms >= 0 ? fixed_settle_ms :
        !(step_v >= 0) || step_v > kLiveStepV ? kLargeStepMs :
        step_v <= kSmallTypicalStepV ? kSmallStepMs : kMs;
    return liveMs(settle, exposure_us, fps, !(step_v >= 0) || step_v > kLiveLargeStepV);
}

// The Live reference after an FSM move (Auto-ref on angle, Follow) takes the latest frame, which may have arrived up to
// one frame period before the delay ended after a transfer of up to another: the delay used is at least this (ms).
inline int referenceDelayFloorMs(int settle_ms, double exposure_us, double fps) {
    return std::max(0, settle_ms) + exposureMs(exposure_us) + 2 * frameMs(fps) + 5;
}

}  // namespace fsm_settle
