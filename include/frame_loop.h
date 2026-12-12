#pragma once

#include "frame_timing.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <sstream>

struct FrameLoopOptions {
    // Cooperative cancellation, checked between frames. The current frame is saved and every
    // buffer is returned before finish(rows, false, ...) writes partial timing and stops acquisition.
    std::function<bool()> stop_requested;
    bool overlap = false;
    bool requested_overlap = false;
    std::string fallback_reason;
    int margin_us = 500;
    int settle_ms = 0;
    // An FSM schedule (B199): frame k waits frame_settle_ms[k] after its DAC write instead of settle_ms, and its timing
    // row records it. The loop is then sequential whatever overlap says (fsm_schedule_sequential_reason). Empty: every
    // frame waits settle_ms.
    std::vector<int> frame_settle_ms;
    double exposure_us = 0;
    // Finite and > 0 with overlap: the pipelined overlap loop (B425), each trigger at least this long after the previous
    // trigger call returned (the camera's frame period, frame_trigger_spacing_ms). NaN: the in-order overlap loop.
    double trigger_spacing_ms = std::numeric_limits<double>::quiet_NaN();
    // Why an overlap run does not pipeline (frame_trigger_spacing_ms); the summary's pipeline_fallback_reason.
    std::string pipeline_fallback_reason;
};

inline FrameTimingSummary check_frame_timing(std::vector<FrameTiming>& rows, const FrameLoopOptions& options,
                                             const FrameClockMapping& clock = FrameClockMapping(),
                                             bool scan_complete = true)
{
    FrameTimingSummary summary = check_frame_timing(rows, options.overlap, options.settle_ms,
                                                    options.exposure_us, options.margin_us, clock, scan_complete,
                                                    options.overlap ? options.trigger_spacing_ms :
                                                                      std::numeric_limits<double>::quiet_NaN());
    summary.requested_overlap = options.requested_overlap || options.overlap;
    summary.fallback_reason = options.fallback_reason;
    summary.pipeline_fallback_reason = options.overlap ? options.pipeline_fallback_reason : std::string();
    return summary;
}

// Pipelined overlap (B425): trigger k + 1 goes out while frame k is still read out. The camera starts no exposure sooner
// than its frame period after the previous one and drops a trigger that would need it (no frame, no id gap, no error),
// so each trigger waits that period after the previous trigger call returned: the camera ran trigger k no later than
// its call returned and runs trigger k + 1 no sooner than its call starts. Only a period from 12 ms (B258's tested
// spacing at 2048 x 2048 Mono8) to 1 s pipelines; anything else keeps the in-order overlap loop, which pops frame k
// before trigger k + 1 and so cannot overtrigger.
constexpr double frame_pipeline_min_spacing_ms = 12.0, frame_pipeline_max_spacing_ms = 1000.0;
// The live sync check's allowance on the post-scan spacing interval (frame_sync_error), and the extra distance the
// schedule guard keeps between the two frames the check must tell apart.
constexpr double frame_sync_tolerance_ms = 2.0, frame_sync_guard_ms = 0.5;

// The trigger spacing of a pipelined loop from the camera's SensorReadoutTime (us) and ResultingFrameRate (Hz): the
// camera's frame period, max(readout, 1 / rate), in ms. NaN with the reason when either is not a finite positive number
// or the period is outside [frame_pipeline_min_spacing_ms, frame_pipeline_max_spacing_ms]; reason is empty otherwise.
inline double frame_trigger_spacing_ms(double sensor_readout_us, double resulting_frame_rate_hz, std::string& reason)
{
    reason.clear();
    const double none = std::numeric_limits<double>::quiet_NaN();
    if (!std::isfinite(sensor_readout_us) || sensor_readout_us <= 0 || !std::isfinite(resulting_frame_rate_hz) ||
        resulting_frame_rate_hz <= 0) {
        reason = "camera reports no SensorReadoutTime or ResultingFrameRate";
        return none;
    }
    const double period_ms = std::max(sensor_readout_us, 1e6 / resulting_frame_rate_hz) / 1000;
    char text[160];
    if (!(period_ms >= frame_pipeline_min_spacing_ms)) {
        std::snprintf(text, sizeof text, "camera frame period %.3f ms is below %.3f ms", period_ms,
                      frame_pipeline_min_spacing_ms);
        reason = text;
        return none;
    }
    if (!(period_ms <= frame_pipeline_max_spacing_ms)) {
        std::snprintf(text, sizeof text, "camera frame period %.3f ms is above %.0f ms", period_ms,
                      frame_pipeline_max_spacing_ms);
        reason = text;
        return none;
    }
    return period_ms;
}

// The live sync check of a pipelined scan: is `row`, popped after `previous` (already verified), the frame of its own
// trigger? Empty when it is, else why not. Frame j is popped after trigger j + 1 was issued, so the oldest frame in
// flight is trigger j's or, if the camera dropped trigger j, trigger j + 1's. In order:
// 1. the camera frame id must follow the previous one;
// 2. with `next`, the row of trigger call j + 1 when that call was made: the two candidates' spacing intervals against
//    `previous` must lie more than 2 frame_sync_tolerance_ms apart (they are apart by next's start - row's return -
//    previous's call duration), else a long previous call leaves the frame ambiguous. The schedule guard of
//    run_frame_loop keeps them 2 frame_sync_tolerance_ms + frame_sync_guard_ms apart, so this cannot fire unless the
//    schedule changes;
// 3. the camera spacing must lie in the post-scan rule's trigger-call interval [row's start - previous's return, row's
//    return - previous's start] (check_frame_timing) widened by frame_sync_tolerance_ms. A camera spacing is the gap
//    between the calls plus `post` (previous's return after its exposure start) plus `pre` (row's exposure start after
//    its call started): a call that stalls before the camera runs its trigger widens the interval of the next frame by
//    that stall. Each exposure starts inside its own call, so with the schedule guard the frame of trigger j + 1 lies
//    at least frame_sync_tolerance_ms + frame_sync_guard_ms beyond the widened interval of frame j, whatever any call
//    did: a dropped trigger always fails here.
inline std::string frame_sync_error(const FrameTiming& previous, const FrameTiming& row, const FrameTiming* next = NULL)
{
    char text[200];
    if (row.frame_id <= previous.frame_id || row.frame_id - previous.frame_id != 1) {
        std::snprintf(text, sizeof text, "camera frame id %llu after %llu", (unsigned long long)row.frame_id,
                      (unsigned long long)previous.frame_id);
        return text;
    }
    const double previous_call_ms = previous.trigger_done_ms - previous.trigger_start_ms;
    if (next && next->trigger_start_ms - row.trigger_done_ms - previous_call_ms < 2 * frame_sync_tolerance_ms) {
        std::snprintf(text, sizeof text,
                      "the previous trigger call took %.3f ms: this frame cannot be told from the next one",
                      previous_call_ms);
        return text;
    }
    const double spacing = camera_delta_ms(row.camera_timestamp_ns, previous.camera_timestamp_ns);
    const double minimum = row.trigger_start_ms - previous.trigger_done_ms;
    const double maximum = row.trigger_done_ms - previous.trigger_start_ms;
    if (spacing < minimum - frame_sync_tolerance_ms || spacing > maximum + frame_sync_tolerance_ms) {
        std::snprintf(text, sizeof text, "camera spacing %.3f ms outside the trigger interval [%.3f, %.3f] ms", spacing,
                      minimum, maximum);
        return text;
    }
    return std::string();
}

// The row of trigger call j + 1 of a pipelined scan's rows when that call was made, else NULL: the `next` of
// frame_sync_error for frame j, from the recorded rows (a call's trigger_start_ms is set just before it; host times
// count from before the first DAC command, so a call made has one above 0, a row commanded but not triggered 0).
inline const FrameTiming* frame_sync_next(const std::vector<FrameTiming>& rows, std::size_t j)
{
    return j + 1 < rows.size() && rows[j + 1].trigger_start_ms > 0 ? &rows[j + 1] : NULL;
}

// The run's error when frame `image` failed the live sync check with `error` (frame_sync_error).
inline std::string frame_sync_message(std::size_t image, const std::string& error)
{
    char name[32];
    std::snprintf(name, sizeof name, "i%03zu", image);
    return std::string("frame ") + name + " arrived out of step with its trigger (" + error +
           "): a trigger was dropped or a frame was lost; frames from " + name + " on were not saved";
}

// In overlap the trigger also waits for the previous frame's transfer, so a short settle would not be the real wait: the
// probe of B199 measures settles of 2-20 ms. The summary's fallback_reason when overlap was requested.
constexpr const char* fsm_schedule_sequential_reason =
    "FSM schedule: sequential loop, each frame waits its own settle after its DAC write";

inline std::string frame_exposure_diagnostic(bool overlap_requested, const std::string& reason)
{
    return (overlap_requested ? "Warning: " : "Note: ") + reason +
           (overlap_requested ? "; using sequential frame loop" : "; exposure not fixed: slack checks skipped");
}

inline bool parse_frame_loop_options(const std::string& overlap, const std::string& margin,
                                     FrameLoopOptions& options, std::string& error)
{
    options.overlap = false;
    options.requested_overlap = false;
    options.fallback_reason.clear();
    options.margin_us = 500;
    error.clear();
    // get_string already drops an inline "# comment" from config lines; a command-line value is passed as given, so
    // drop one here too.
    const std::string values[] = {overlap.substr(0, overlap.find('#')), margin.substr(0, margin.find('#'))};
    const char* messages[] = {"FSM_OVERLAP must be 0 or 1",
                             "FSM_OVERLAP_MARGIN_US must be between 0 and 100000"};
    for (int i = 0; i < 2; ++i) {
        if (values[i].empty())
            continue;
        std::istringstream input(values[i]);
        int value;
        if (!(input >> value) || !(input >> std::ws).eof() || value < 0 || value > (i == 0 ? 1 : 100000)) {
            error = messages[i];
            return false;
        }
        if (i == 0) options.overlap = value == 1;
        else options.margin_us = value;
    }
    options.requested_overlap = options.overlap;
    return true;
}

// IO owns the hardware and clock. Buffer is a nullable handle, kept until write returns.
// command returns false when a DAC write failed (it is then repeated once).
// finish saves timing and stops acquisition after every handle is returned, including on failure.
// A settle per frame (options.frame_settle_ms) must have one value >= 0 per frame: otherwise nothing is commanded. It runs
// the sequential loop: requested overlap falls back (fsm_schedule_sequential_reason).
template<class IO>
bool run_frame_loop(std::size_t count, FrameLoopOptions options, IO& io,
                    std::vector<FrameTiming>& rows)
{
    options.requested_overlap = options.requested_overlap || options.overlap;
    if (options.overlap && !options.frame_settle_ms.empty()) {
        options.overlap = false;
        options.fallback_reason = fsm_schedule_sequential_reason;
    }
    if (options.overlap && (!std::isfinite(options.exposure_us) || options.exposure_us <= 0)) {
        options.overlap = false;
        options.fallback_reason = "invalid exposure: overlap requires a finite positive exposure_us";
    }
    if (!options.overlap) {   // pipelining is a kind of overlap
        options.trigger_spacing_ms = std::numeric_limits<double>::quiet_NaN();
        options.pipeline_fallback_reason.clear();
    }
    typedef typename IO::Buffer Buffer;
    Buffer held = Buffer();
    Buffer current = Buffer();
    rows.clear();
    rows.reserve(count);
    auto finish = [&](bool success) {
        if (current) io.push(current);
        if (held) io.push(held);
        current = held = Buffer();
        io.finish(rows, success, options);
        return success;
    };
    const bool per_frame = !options.frame_settle_ms.empty();
    if (per_frame && options.frame_settle_ms.size() != count) {
        std::fprintf(stderr, "FSM schedule: %zu settle values for %zu frames: nothing moved\n",
                     options.frame_settle_ms.size(), count);
        return finish(false);
    }
    if (per_frame && *std::min_element(options.frame_settle_ms.begin(), options.frame_settle_ms.end()) < 0) {
        std::fprintf(stderr, "FSM schedule: a negative settle: nothing moved\n");
        return finish(false);
    }
    auto settle = [&](std::size_t k) { return per_frame ? options.frame_settle_ms[k] : options.settle_ms; };
    // A failed DAC write is repeated once, immediately. dac_start_ms stays the first attempt's start; dac_done_ms
    // follows the last attempt, so the settle wait counts from the write that landed. A second failure stops the scan.
    auto command = [&](std::size_t k) {
        rows.push_back(FrameTiming());
        rows[k].image_index = k;
        if (per_frame)
            rows[k].settle_ms = options.frame_settle_ms[k];
        rows[k].dac_start_ms = io.now_ms();
        bool written = io.command(k);
        if (!written) {
            rows[k].dac_retried = true;
            written = io.command(k);
        }
        rows[k].dac_done_ms = io.now_ms();
        if (!written) {
            rows[k].dac_failed = true;
            std::fprintf(stderr, "FSM DAC write failed twice at image %zu: stopping; "
                                 "check the LabJack U3 USB connection\n", k);
        }
        return written;
    };
    auto write = [&](std::size_t k, Buffer buffer) {
        if (!io.write(k, buffer))
            return false;
        rows[k].written_ms = io.now_ms();
        io.progress(k, buffer);
        return true;
    };
    bool stop_latched = false;
    auto stopped = [&]() {
        stop_latched = stop_latched || (options.stop_requested && options.stop_requested());
        return stop_latched;
    };
    if (stopped())
        return finish(false);
    if (options.overlap && std::isfinite(options.trigger_spacing_ms) && options.trigger_spacing_ms > 0) {
        // Pipelined overlap (B425): frame 0 is popped before trigger 1 (the anchor: only trigger 0 is out, so the frame
        // that arrives is its frame); from then on frame k - 1 is popped after trigger k and DAC k + 1, and is
        // written only once frame_sync_error says it is the frame of trigger k - 1. Frames [0, taken) are saved,
        // [taken, triggered) are in flight; `called` counts the trigger calls made, also one that reported failure
        // (it may still have fired).
        std::size_t taken = 0, triggered = 0, called = 0;
        auto take = [&](std::size_t j) {   // the oldest frame in flight must be trigger j's: check, save, return
            current = io.pop(j);
            if (!current)
                return false;
            rows[j].buffer_ms = io.now_ms();
            io.describe(current, rows[j]);
            if (!io.complete(current))
                return false;
            if (j > 0 && !frame_sync_error(rows[j - 1], rows[j], j + 1 < called ? &rows[j + 1] : NULL).empty()) {
                rows[j].sync_lost = true;   // not written; nothing after it is (finish returns the buffer)
                return false;
            }
            if (!write(j, current))
                return false;
            io.push(current);
            current = Buffer();
            taken = j + 1;
            return true;
        };
        // Frames already exposed are kept, each checked; the first that fails ends it.
        auto drain = [&]() {
            while (taken < triggered)
                if (!take(taken))
                    return false;
            return true;
        };
        if (count > 0)
            command(0);
        for (std::size_t k = 0; k < count; ++k) {
            // A stop latched before command(k) short-circuits before rows[k] is read.
            if (stopped() || rows[k].dac_failed) {
                drain();
                return finish(false);
            }
            double start = rows[k].dac_done_ms + options.settle_ms;
            if (k > 0)
                start = std::max(start, rows[k - 1].trigger_done_ms + options.trigger_spacing_ms);
            // The schedule guard (I9): trigger k at least the previous-but-one call's duration plus
            // 2 frame_sync_tolerance_ms + frame_sync_guard_ms after call k - 1 returned, so that a frame of trigger
            // k - 1 and one of trigger k never both fit frame k - 1's sync window (frame_sync_error). It only delays a
            // trigger after its DAC write and settle.
            if (k > 1)
                start = std::max(start, rows[k - 1].trigger_done_ms +
                                            (rows[k - 2].trigger_done_ms - rows[k - 2].trigger_start_ms) +
                                            2 * frame_sync_tolerance_ms + frame_sync_guard_ms);
            io.sleep_until_ms(start);
            rows[k].trigger_start_ms = io.now_ms();
            called = k + 1;
            const bool fired = io.trigger(k);
            rows[k].trigger_done_ms = io.now_ms();
            if (!fired) {
                drain();
                return finish(false);
            }
            triggered = k + 1;
            io.sleep_until_ms(rows[k].trigger_done_ms + (options.exposure_us + options.margin_us) / 1000.0);
            if (k + 1 < count && !stopped())
                command(k + 1);   // a failed write stops the scan at the next iteration, after the frames in flight
            while (taken < (k == 0 ? 1 : k))   // frame 0 in order, then one behind
                if (!take(taken))
                    return finish(false);
        }
        if (!drain())
            return finish(false);
        return finish(!stopped());
    }
    if (options.overlap && count > 0)
        command(0);
    for (std::size_t k = 0; k < count; ++k) {
        if (stopped()) {
            if (held)
                write(k - 1, held);
            return finish(false);
        }
        if (options.overlap) {
            // Command k failed after frame k - 1's exposure: keep that frame, as a failed trigger k would.
            if (rows[k].dac_failed) {
                if (held)
                    write(k - 1, held);
                return finish(false);
            }
            io.sleep_until_ms(rows[k].dac_done_ms + settle(k));
        } else {
            if (!command(k))
                return finish(false);
            io.sleep_for_ms(settle(k)); // Preserve the sequential mode's relative wait.
        }
        rows[k].trigger_start_ms = io.now_ms();
        const bool triggered = io.trigger(k);
        rows[k].trigger_done_ms = io.now_ms();
        if (!triggered) {
            if (held)
                write(k - 1, held); // Preserve the previous complete frame even when this trigger fails.
            return finish(false);
        }
        if (options.overlap) {
            io.sleep_until_ms(rows[k].trigger_done_ms + (options.exposure_us + options.margin_us) / 1000.0);
            if (k + 1 < count && !stopped())
                command(k + 1); // A failed write stops the scan at the next iteration, after frame k is saved.
            if (held) {
                if (!write(k - 1, held))
                    return finish(false);
                io.push(held);
                held = Buffer();
            }
        }
        current = io.pop(k);
        if (!current)
            return finish(false);
        rows[k].buffer_ms = io.now_ms();
        io.describe(current, rows[k]);
        if (!io.complete(current))
            return finish(false);
        if (options.overlap) {
            held = current;
            current = Buffer();
        } else {
            if (!write(k, current))
                return finish(false);
            io.push(current);
            current = Buffer();
        }
    }
    if (held && !write(count - 1, held))
        return finish(false);
    return finish(!stopped());
}
