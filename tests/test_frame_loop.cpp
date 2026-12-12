#include "frame_loop.h"

#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <iterator>
#include <set>
#include <unistd.h>

namespace {

// Only reader round trips need a file; production writers are text builders.
bool write_fixture(const std::string& path, const std::string& text)
{
    std::ofstream out(path.c_str(), std::ios::binary);
    out << text;
    out.close();
    return out.good();
}

// The fake camera (B425): a FIFO of accepted frames, popped oldest first, whatever index the loop asks for. A frame's
// exposure starts when its trigger call returns (after any stall) and it is ready exposure_ms + transfer_ms later; its
// frame id counts the accepted frames. By default every trigger is accepted and exposure_ms is 0 (the transfer counts
// from the call's return), which gives the in-order loops the frames, ids and timestamps they always had.
struct FakeIO {
    struct Image { std::size_t index; double start = 0, ready = 0; std::uint64_t id = 0; };
    typedef Image* Buffer;
    std::vector<Image> images;
    std::deque<Buffer> in_flight;
    std::vector<std::string> events;
    std::vector<std::size_t> written;
    std::set<Buffer> held;
    std::vector<int> pushes;
    std::vector<FrameTiming> saved;
    FrameLoopOptions saved_options;
    double time = 0;
    double transfer_ms = 12;
    double write_ms = 1.4;
    double ready = 0;
    int timeout_at = -1, write_failure_at = -1, trigger_failure_at = -1, incomplete_at = -1;
    int dac_failure_at = -1, dac_failures = 0; // The first dac_failures writes of image dac_failure_at fail.
    // The camera model: a trigger whose exposure would start less than camera_min_spacing_ms (> 0) after the last
    // accepted one, and trigger drop_at, give no frame (no id, no error). trigger_stall_ms is spent inside call
    // trigger_stall_at before its exposure starts. A failed trigger call fires nothing unless failed_trigger_fires.
    double camera_min_spacing_ms = 0, exposure_ms = 0, trigger_stall_ms = 0;
    int drop_at = -1, trigger_stall_at = -1;
    bool failed_trigger_fires = false;
    // A schedule that is not the loop's: sleep_until call number early_sleep (from 0) wakes early_ms early.
    int early_sleep = -1, sleeps = 0;
    double early_ms = 0;
    double last_start = NAN;
    std::uint64_t next_id = 10;
    int finishes = 0;
    bool finished_ok = false;

    explicit FakeIO(std::size_t count) : images(count), pushes(count, 0) {
        for (std::size_t k = 0; k < count; ++k) images[k].index = k;
    }
    void event(const char* name, std::size_t k) { events.push_back(std::string(name) + std::to_string(k)); }
    double now_ms() { return time; }
    void sleep_for_ms(int delay) { events.push_back("sleep_for"); time += delay; }
    void sleep_until_ms(double deadline) {
        assert(std::isfinite(deadline));
        events.push_back("sleep_until");
        if (sleeps++ == early_sleep)
            deadline -= early_ms;
        time = std::max(time, deadline);
    }
    bool command(std::size_t k) {
        event("dac", k);
        time += 1.18;
        if (static_cast<int>(k) != dac_failure_at || dac_failures == 0)
            return true;
        --dac_failures;
        return false;
    }
    bool trigger(std::size_t k) {
        event("trigger", k);
        if (static_cast<int>(k) == trigger_stall_at) time += trigger_stall_ms;
        time += 0.28;
        ready = time + exposure_ms + transfer_ms;
        const bool fired = static_cast<int>(k) != trigger_failure_at;
        const bool dropped = static_cast<int>(k) == drop_at ||
                             (camera_min_spacing_ms > 0 && std::isfinite(last_start) &&
                              time - last_start < camera_min_spacing_ms);
        if ((fired || failed_trigger_fires) && !dropped) {
            images[k].start = last_start = time;
            images[k].ready = ready;
            images[k].id = next_id++;
            in_flight.push_back(&images[k]);
        }
        return fired;
    }
    Buffer pop(std::size_t k) {
        event("pop", k);
        if (in_flight.empty()) {   // nothing in flight: the grab timeout
            time += 5000;
            return NULL;
        }
        Buffer buffer = in_flight.front();
        in_flight.pop_front();
        time = std::max(time, buffer->ready);
        if (static_cast<int>(k) == timeout_at) return NULL;
        assert(held.insert(buffer).second);
        return buffer;
    }
    void describe(Buffer buffer, FrameTiming& row) {
        row.frame_id = buffer->id;
        row.camera_timestamp_ns = static_cast<std::uint64_t>(buffer->start * 1000000);
    }
    bool complete(Buffer buffer) { return static_cast<int>(buffer->index) != incomplete_at; }
    bool write(std::size_t k, Buffer buffer) {
        assert(buffer->index == k && held.count(buffer));
        event("write", k);
        time += write_ms;
        if (static_cast<int>(k) == write_failure_at) return false;
        assert(std::find(written.begin(), written.end(), k) == written.end());
        written.push_back(k);
        return true;
    }
    void progress(std::size_t k, Buffer) { event("progress", k); }
    void push(Buffer buffer) {
        assert(held.erase(buffer) == 1);
        assert(++pushes[buffer->index] == 1);
        event("push", buffer->index);
    }
    void finish(std::vector<FrameTiming>& rows, bool success, const FrameLoopOptions& effective_options) {
        assert(held.empty());
        events.push_back("save_timing");
        saved = rows;
        saved_options = effective_options;
        events.push_back("stop");
        ++finishes;
        finished_ok = success;
    }
};

std::size_t position(const FakeIO& io, const std::string& event)
{
    const auto found = std::find(io.events.begin(), io.events.end(), event);
    assert(found != io.events.end());
    return found - io.events.begin();
}

// spacing: the pipelined loop's trigger spacing (NaN: the in-order loops).
FrameLoopOptions options(bool overlap, double spacing = NAN)
{
    FrameLoopOptions result;
    result.overlap = overlap;
    result.settle_ms = 5;
    result.exposure_us = 244;
    result.trigger_spacing_ms = spacing;
    return result;
}

// The fake camera clock is its host clock in ns: an exact latch, so the settle and slack checks run.
FrameClockMapping fake_clock()
{
    FrameClockLatch first, last;
    first.valid = last.valid = true;
    last.camera_ns = 1000000000000ULL;
    last.host_before_ms = last.host_after_ms = 1000000;
    return frame_clock_mapping(first, last, true);
}

std::string summary_json(const FrameTimingSummary& summary);
std::vector<FrameTiming> synthetic_rows();

bool near(double a, double b) { return std::abs(a - b) < 1e-8; }
bool contains(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

void check_success(bool overlap, std::size_t count, double transfer = 12, double write = 1.4)
{
    FakeIO io(count);
    io.transfer_ms = transfer;
    io.write_ms = write;
    std::vector<FrameTiming> rows;
    const FrameLoopOptions config = options(overlap);
    assert(run_frame_loop(count, config, io, rows));
    assert(io.saved_options.overlap == overlap && io.saved_options.requested_overlap == overlap);
    assert(io.saved_options.fallback_reason.empty());
    assert(io.finishes == 1 && io.finished_ok && io.saved.size() == count);
    assert(io.written.size() == count && rows.size() == count);
    for (std::size_t k = 0; k < count; ++k) {
        const std::string n = std::to_string(k);
        assert(io.written[k] == k && io.pushes[k] == 1);
        assert(rows[k].trigger_start_ms >= rows[k].dac_done_ms + config.settle_ms - 1e-9);
        assert(rows[k].written_ms >= rows[k].buffer_ms);
        assert(position(io, "dac" + n) < position(io, "trigger" + n));
        assert(position(io, "trigger" + n) < position(io, "pop" + n));
        assert(position(io, "pop" + n) < position(io, "write" + n));
        assert(position(io, "write" + n) < position(io, "push" + n));
        if (k + 1 < count) {
            const std::string next = std::to_string(k + 1);
            assert(position(io, "pop" + n) < position(io, "trigger" + next));
            assert(rows[k + 1].trigger_start_ms >= rows[k].buffer_ms);
            if (overlap) {
                assert(rows[k + 1].dac_start_ms >= rows[k].trigger_done_ms + 0.744 - 1e-9);
                assert(position(io, "trigger" + n) < position(io, "dac" + next));
                assert(position(io, "dac" + next) < position(io, "pop" + n));
                assert(position(io, "trigger" + next) < position(io, "write" + n));
                assert(position(io, "write" + n) < position(io, "pop" + next));
                if (k + 2 < count)
                    assert(position(io, "dac" + std::to_string(k + 2)) < position(io, "write" + n));
            } else {
                assert(position(io, "push" + n) < position(io, "dac" + next));
            }
        }
    }
    std::vector<std::string> expected;
    if (!overlap) {
        for (std::size_t k = 0; k < count; ++k) {
            const std::string n = std::to_string(k);
            const std::string per_frame[] = {"dac" + n, "sleep_for", "trigger" + n, "pop" + n,
                                              "write" + n, "progress" + n, "push" + n};
            expected.insert(expected.end(), per_frame, per_frame + 7);
        }
    } else {
        if (count)
            expected.push_back("dac0");
        for (std::size_t k = 0; k < count; ++k) {
            const std::string n = std::to_string(k), previous = std::to_string(k - 1);
            const std::string start[] = {"sleep_until", "trigger" + n, "sleep_until"};
            expected.insert(expected.end(), start, start + 3);
            if (k + 1 < count)
                expected.push_back("dac" + std::to_string(k + 1));
            if (k > 0) {
                const std::string flush[] = {"write" + previous, "progress" + previous, "push" + previous};
                expected.insert(expected.end(), flush, flush + 3);
            }
            expected.push_back("pop" + n);
        }
        if (count) {
            const std::string last = std::to_string(count - 1);
            const std::string flush[] = {"write" + last, "progress" + last, "push" + last};
            expected.insert(expected.end(), flush, flush + 3);
        }
    }
    expected.push_back("save_timing");
    expected.push_back("stop");
    assert(io.events == expected);
    // Good path: one write per image and the DAC interval of that one write; the new summary keys are zero.
    for (std::size_t k = 0; k < count; ++k)
        assert(!rows[k].dac_retried && !rows[k].dac_failed && near(rows[k].dac_done_ms - rows[k].dac_start_ms, 1.18));
    const FrameTimingSummary summary = check_frame_timing(rows, io.saved_options, fake_clock());
    assert(!summary.suspect && summary.frames == count);
    assert(summary.dac_write_retries == 0 && summary.dac_retry_images.empty() && !summary.dac_write_failed);
    assert(contains(frame_timing_summary_line(summary), " id_gaps=0 dac_retries=0 spacing_dev_max_ms="));
    const std::string json = summary_json(summary);
    assert(contains(json, "\"dac_write_retries\": 0,") && contains(json, "\"dac_write_failed\": false,"));
    assert(contains(json, "\"dac_retry_images\": []\n}"));
}

// One failed DAC write at image `at`, then a good repeat: the scan completes and the retry is recorded.
void check_dac_retry(bool overlap, std::size_t at, double spacing = NAN)
{
    const std::size_t count = 5;
    const FrameLoopOptions config = options(overlap, spacing);
    FakeIO clean(count);
    std::vector<FrameTiming> clean_rows;
    assert(run_frame_loop(count, config, clean, clean_rows));
    FakeIO io(count);
    io.dac_failure_at = static_cast<int>(at);
    io.dac_failures = 1;
    std::vector<FrameTiming> rows;
    assert(run_frame_loop(count, config, io, rows));
    assert(io.finishes == 1 && io.finished_ok && io.held.empty() && rows.size() == count);
    assert((io.written == std::vector<std::size_t>{0, 1, 2, 3, 4}));
    const std::string n = std::to_string(at);
    assert(std::count(io.events.begin(), io.events.end(), "dac" + n) == 2);
    const std::size_t first = position(io, "dac" + n);
    assert(io.events[first + 1] == "dac" + n); // Repeated at once.
    // Apart from the repeat, the order is the good path's.
    std::vector<std::string> events = io.events;
    events.erase(events.begin() + first);
    assert(events == clean.events);
    if (overlap && at > 0) {
        const std::string previous = std::to_string(at - 1);
        assert(position(io, "trigger" + previous) < first && first + 1 < position(io, "pop" + previous));
    }
    for (std::size_t k = 0; k < count; ++k) {
        assert(rows[k].dac_retried == (k == at) && !rows[k].dac_failed);
        // dac_start_ms is the first attempt's start, dac_done_ms the repeat's end; the settle counts from it.
        assert(near(rows[k].dac_done_ms - rows[k].dac_start_ms, k == at ? 2.36 : 1.18));
        assert(rows[k].trigger_start_ms >= rows[k].dac_done_ms + config.settle_ms - 1e-9);
    }
    const FrameTimingSummary summary = check_frame_timing(rows, io.saved_options, fake_clock());
    const FrameTimingSummary clean_summary = check_frame_timing(clean_rows, clean.saved_options, fake_clock());
    assert(summary.dac_write_retries == 1 && summary.dac_retry_images == std::vector<std::size_t>{at});
    assert(!summary.dac_write_failed && summary.frames == count);
    assert(!summary.suspect && summary.suspect == clean_summary.suspect); // A retry alone keeps the verdict.
    assert(summary.unsettled_frames == 0 && summary.negative_slack_frames == 0 && summary.overlap_violations == 0);
    const std::string line = frame_timing_summary_line(summary);
    assert(contains(line, " dac_retries=1 ") && contains(line, " verdict=ok"));
    const std::string json = summary_json(summary);
    assert(contains(json, "\"dac_write_retries\": 1,") && contains(json, "\"dac_write_failed\": false,"));
    assert(contains(json, "\"dac_retry_images\": [" + n + "]") && contains(json, "\"verdict\": \"ok\""));
}

// Both DAC writes of image `at` fail: the scan stops there, like a failed trigger, and the timing is suspect.
void check_dac_failure(bool overlap, std::size_t at, double spacing = NAN)
{
    const std::size_t count = 5;
    FakeIO io(count);
    io.dac_failure_at = static_cast<int>(at);
    io.dac_failures = 2;
    std::vector<FrameTiming> rows;
    // The loop's stderr line is captured and checked.
    // A unique file: two checkouts may run make test at the same time.
    char log_template[] = "/tmp/tdm_frame_loop_stderr_XXXXXX";
    const int log_fd = mkstemp(log_template);
    const std::string log_path = log_template;
    std::fflush(stderr);
    const int saved_stderr = dup(2);
    std::FILE* log = log_fd >= 0 ? fdopen(log_fd, "w") : nullptr;
    assert(saved_stderr >= 0 && log && dup2(fileno(log), 2) == 2);
    const bool completed = run_frame_loop(count, options(overlap, spacing), io, rows);
    std::fflush(stderr);
    assert(dup2(saved_stderr, 2) == 2 && close(saved_stderr) == 0 && std::fclose(log) == 0);
    std::ifstream log_input(log_path.c_str());
    const std::string logged((std::istreambuf_iterator<char>(log_input)), std::istreambuf_iterator<char>());
    std::remove(log_path.c_str());
    assert(logged == "FSM DAC write failed twice at image " + std::to_string(at) +
                     ": stopping; check the LabJack U3 USB connection\n");
    assert(!completed && io.finishes == 1 && !io.finished_ok && io.held.empty());
    assert(rows.size() == at + 1 && io.saved.size() == rows.size());
    const std::string n = std::to_string(at);
    assert(std::count(io.events.begin(), io.events.end(), "dac" + n) == 2);
    assert(std::find(io.events.begin(), io.events.end(), "trigger" + n) == io.events.end());
    // Every frame before `at` is saved; in overlap frame at - 1 was exposed before the failed write.
    std::vector<std::size_t> saved;
    for (std::size_t k = 0; k < at; ++k)
        saved.push_back(k);
    assert(io.written == saved);
    for (std::size_t k = 0; k < count; ++k)
        assert(io.pushes[k] == (k < at ? 1 : 0));
    if (overlap && at > 0)
        assert(position(io, "dac" + n) < position(io, "write" + std::to_string(at - 1)));
    for (std::size_t k = 0; k < rows.size(); ++k)
        assert(rows[k].dac_retried == (k == at) && rows[k].dac_failed == (k == at));
    assert(rows[at].buffer_ms < 0 && rows[at].written_ms < 0);
    assert(near(rows[at].dac_done_ms - rows[at].dac_start_ms, 2.36));
    const FrameTimingSummary summary = check_frame_timing(rows, io.saved_options, fake_clock(), false);
    assert(summary.dac_write_failed && summary.suspect && summary.frames == at);
    assert(summary.dac_write_retries == 0 && summary.dac_retry_images.empty());   // the failed retry is not a retry
    assert(contains(frame_timing_summary_line(summary), " dac_retries=0 "));
    const std::string json = summary_json(summary);
    assert(contains(json, "\"dac_write_failed\": true,") && contains(json, "\"verdict\": \"suspect\""));
}

// dac_write_failed alone makes the summary suspect; a retry alone does not.
void check_dac_summary()
{
    auto rows = synthetic_rows();
    assert(!check_frame_timing(rows, false, 5, 244, 500).suspect);
    rows[1].dac_retried = rows[2].dac_retried = true;
    FrameTimingSummary summary = check_frame_timing(rows, true, 5, 244, 500);
    assert(!summary.suspect && summary.dac_write_retries == 2 && !summary.dac_write_failed);
    assert((summary.dac_retry_images == std::vector<std::size_t>{1, 2}));
    assert(contains(summary_json(summary), "\"dac_retry_images\": [1, 2]"));
    rows[2].dac_failed = true;
    summary = check_frame_timing(rows, false, 5, 244, 500);
    assert(summary.suspect && summary.dac_write_failed && summary.dac_write_retries == 1);
    assert((summary.dac_retry_images == std::vector<std::size_t>{1}));
}

void check_failure(bool overlap, int kind, double spacing = NAN)
{
    FakeIO io(5);
    if (kind == 0) io.timeout_at = 2;
    if (kind == 1) io.write_failure_at = 1;
    if (kind == 2) io.trigger_failure_at = 2;
    if (kind == 3) io.incomplete_at = 2;
    if (kind == 4) io.write_failure_at = 4; // final flush
    if (kind == 5) { io.trigger_failure_at = 2; io.write_failure_at = 1; }
    if (kind == 6) io.trigger_failure_at = 0;
    std::vector<FrameTiming> rows;
    assert(!run_frame_loop(5, options(overlap, spacing), io, rows));
    assert(io.finishes == 1 && !io.finished_ok && io.held.empty());
    assert(io.saved.size() == rows.size());
    if (kind == 2) {
        assert((io.written == std::vector<std::size_t>{0, 1}));
        assert(std::count(io.events.begin(), io.events.end(), "write1") == 1);
        assert(io.saved[1].written_ms >= io.saved[1].buffer_ms);
        if (overlap) {
            assert(position(io, "trigger2") < position(io, "write1"));
            assert(position(io, "write1") < position(io, "push1"));
            assert(position(io, "push1") < position(io, "save_timing"));
        }
    }
    if (kind == 5 && overlap) {
        assert(io.written == std::vector<std::size_t>{0});
        assert(position(io, "trigger2") < position(io, "write1"));
        assert(std::count(io.events.begin(), io.events.end(), "write1") == 1);
        assert(io.saved[1].written_ms == -1 && io.pushes[1] == 1);
    }
    if (kind == 6)
        assert(io.written.empty() && rows.size() == 1);
    for (std::size_t k = 0; k < rows.size(); ++k) {
        assert(io.pushes[k] == (rows[k].buffer_ms >= 0 ? 1 : 0));
        assert(io.saved[k].written_ms == rows[k].written_ms);
        const bool written = std::find(io.written.begin(), io.written.end(), k) != io.written.end();
        assert(written == (rows[k].written_ms >= 0));
    }
    // I6: the frames written are a prefix 0..n-1.
    for (std::size_t k = 0; k < io.written.size(); ++k)
        assert(io.written[k] == k);
    assert(position(io, "save_timing") + 1 == position(io, "stop"));
}

void check_config()
{
    FrameLoopOptions config;
    std::string error;
    assert(parse_frame_loop_options("", "", config, error));
    assert(!config.overlap && !config.requested_overlap && config.margin_us == 500 && error.empty());
    assert(parse_frame_loop_options("1", "0", config, error) && config.overlap && config.margin_us == 0);
    assert(config.requested_overlap);
    assert(parse_frame_loop_options("0", "100000", config, error) && !config.overlap && config.margin_us == 100000);
    assert(!config.requested_overlap);
    // An inline comment after the value (a command-line value is passed as given) is ignored.
    assert(parse_frame_loop_options("1               # B192 test", "250 # us", config, error));
    assert(config.overlap && config.margin_us == 250);
    const char* invalid_modes[] = {"2", "-1", "0.5", "true", "1x", "999999999999999999999999", " "};
    for (const char* value : invalid_modes) {
        assert(!parse_frame_loop_options(value, "", config, error));
        assert(error == "FSM_OVERLAP must be 0 or 1");
    }
    const char* invalid_margins[] = {"-1", "100001", "1.5", "abc", "500us", "999999999999999999999999", " "};
    for (const char* value : invalid_margins) {
        assert(!parse_frame_loop_options("", value, config, error));
        assert(error == "FSM_OVERLAP_MARGIN_US must be between 0 and 100000");
    }
}

void check_exposure_diagnostics()
{
    const char* reasons[] = {"cannot read camera exposure: invalid ExposureTime",
                             "camera exposure auto is not known to be off: ExposureAuto enabled",
                             "camera sequencer is not known to be off: On",
                             "camera sequencer is not known to be off: unreadable SequencerMode",
                             "camera TriggerDelay is not known to be zero: 100.000000"};
    for (const char* reason : reasons) {
        const std::string fallback = frame_exposure_diagnostic(true, reason);
        assert(fallback == std::string("Warning: ") + reason + "; using sequential frame loop");
        const std::string sequential = frame_exposure_diagnostic(false, reason);
        assert(sequential == std::string("Note: ") + reason + "; exposure not fixed: slack checks skipped");
        assert(sequential.find("using sequential") == std::string::npos);
    }
}

std::vector<FrameTiming> synthetic_rows()
{
    std::vector<FrameTiming> rows(3);
    for (std::size_t k = 0; k < rows.size(); ++k) {
        rows[k].image_index = k;
        rows[k].frame_id = 100 + k;
        rows[k].camera_timestamp_ns = 1006000000ULL + k * 20000000ULL;
        rows[k].dac_start_ms = k == 0 ? 0 : 7 + (k - 1) * 20;
        rows[k].dac_done_ms = rows[k].dac_start_ms + 1;
        rows[k].trigger_start_ms = 5.8 + k * 20;
        rows[k].trigger_done_ms = 6 + k * 20;
        rows[k].buffer_ms = 18 + k * 20;
        rows[k].written_ms = 28 + k * 20;
    }
    return rows;
}

std::string summary_json(const FrameTimingSummary& summary)
{
    return frame_timing_summary_json(summary);
}

void check_invalid_overlap_exposure()
{
    FakeIO sequential(3);
    std::vector<FrameTiming> sequential_rows;
    assert(run_frame_loop(3, options(false), sequential, sequential_rows));
    const double invalid[] = {0, -1, NAN, INFINITY, -INFINITY};
    for (double exposure : invalid) {
        FakeIO io(3);
        auto config = options(true);
        config.exposure_us = exposure;
        std::vector<FrameTiming> rows;
        assert(run_frame_loop(3, config, io, rows));
        assert(io.events == sequential.events && io.written == sequential.written && io.pushes == sequential.pushes);
        assert(!io.saved_options.overlap && io.saved_options.requested_overlap);
        assert(io.saved_options.fallback_reason.find("finite positive exposure_us") != std::string::npos);
        auto summary = check_frame_timing(rows, io.saved_options);
        const std::string json = summary_json(summary);
        assert(json.find("\"requested_mode\": \"overlap\"") != std::string::npos);
        assert(json.find("\"mode\": \"sequential\"") != std::string::npos);
        assert(json.find("\"fallback_reason\": \"invalid exposure:") != std::string::npos);
        if (!std::isfinite(exposure))
            assert(json.find("\"exposure_us\": null") != std::string::npos);
    }
}

void check_summary_context()
{
    for (bool overlap : {false, true}) {
        auto config = options(overlap);
        config.settle_ms = 7;
        config.exposure_us = 321;
        config.margin_us = 1000;
        auto rows = synthetic_rows();
        auto summary = check_frame_timing(rows, config);
        const std::string json = summary_json(summary);
        const std::string mode = overlap ? "overlap" : "sequential";
        assert(json.find("\"mode\": \"" + mode + "\"") != std::string::npos);
        assert(json.find("\"requested_mode\": \"" + mode + "\"") != std::string::npos);
        assert(json.find("\"fallback_reason\": null") != std::string::npos);
        assert(json.find("\"settle_ms\": 7") != std::string::npos);
        assert(json.find("\"exposure_us\": 321.000000") != std::string::npos);
        assert(json.find("\"margin_us\": 1000") != std::string::npos);
    }
    auto config = options(false);
    config.requested_overlap = true;
    config.fallback_reason = "cannot read \"TriggerDelay\": device\\error\n";
    auto rows = synthetic_rows();
    const std::string json = summary_json(check_frame_timing(rows, config));
    assert(json.find("\"requested_mode\": \"overlap\"") != std::string::npos);
    assert(json.find("\"mode\": \"sequential\"") != std::string::npos);
    assert(json.find("\"fallback_reason\": \"cannot read \\\"TriggerDelay\\\": device\\\\error\\u000a\"") != std::string::npos);
}

void check_latch_quality()
{
    FrameClockLatch first, last;
    first.valid = last.valid = true;
    first.camera_ns = 1000000000ULL;
    last.camera_ns = 1100000000ULL;
    for (bool overlap : {false, true}) {
        for (double uncertainty : {0.249, 0.25, 0.251, 0.4, 0.499, 0.5, 0.501, 1.5}) {
            first.host_before_ms = -uncertainty;
            first.host_after_ms = uncertainty;
            last.host_before_ms = 100 - uncertainty;
            last.host_after_ms = 100 + uncertainty;
            const auto clock = frame_clock_mapping(first, last, true);
            auto rows = synthetic_rows();
            const auto summary = check_frame_timing(rows, overlap, 5, 244, 500, clock);
            const bool suspect = uncertainty > 0.5;
            assert(summary.latch_uncertain == suspect && summary.suspect == suspect);
            // Equal windows and no drift: the interpolation decides, every frame's uncertainty is the half-window.
            assert(clock.drift_bounded && near(summary.latch_uncertainty_ms, uncertainty));
            const std::string line = frame_timing_summary_line(summary);
            assert((line.find("note=latch_uncertain") != std::string::npos) == suspect);
            const std::string json = summary_json(summary);
            assert(json.find(std::string("\"latch_uncertain\": ") + (suspect ? "true" : "false")) != std::string::npos);
            assert((json.find("latch checks are inconclusive") != std::string::npos) == suspect);
            if (uncertainty > 0.5) {
                rows.resize(1); // The cap still applies when there is no next-DAC slack.
                assert(check_frame_timing(rows, true, 5, 244, 2000, clock).latch_uncertain);
            }
        }
    }
    auto rows = synthetic_rows();
    rows[0].dac_done_ms = 2; // A slow latch must not hide a 1 ms settle/slack violation behind an OK verdict.
    rows[1].dac_start_ms = 5.244;
    const auto wide_clock = frame_clock_mapping(first, last, true);
    auto summary = check_frame_timing(rows, false, 5, 244, 500, wide_clock);
    assert(summary.latch_uncertain && summary.suspect && near(summary.min_slack_ms, -1));
    assert(!summary.unsettled_frames && !summary.negative_slack_frames);

    const FrameClockLatch missing;
    const FrameClockMapping mappings[] = {frame_clock_mapping(missing, missing),
        frame_clock_mapping(missing, missing, true), frame_clock_mapping(first, missing, true),
        frame_clock_mapping(missing, last, true), frame_clock_mapping(first, first, true)};
    for (std::size_t i = 0; i < 5; ++i) {
        rows = synthetic_rows();
        summary = check_frame_timing(rows, false, 5, 244, 500, mappings[i]);
        const std::string status = i == 0 ? "absent" : "failed";
        assert(!mappings[i].valid && summary.suspect == (i != 0));
        assert(frame_timing_summary_line(summary).find(" latch=" + status) != std::string::npos);
        assert(summary_json(summary).find("\"latch\": \"" + status + "\"") != std::string::npos);
        assert(std::isnan(rows[0].exposure_start_host_ms));
    }
}

// Camera time 1.0 s at host 0 ms, no drift, both latch windows of half-width uncertainty_ms: exposure k of
// synthetic_rows() maps to 6 + 20 k ms with that uncertainty (equal windows: the interpolation decides).
FrameClockMapping symmetric_clock(double uncertainty_ms)
{
    FrameClockLatch first, last;
    first.valid = last.valid = true;
    first.camera_ns = 1000000000ULL;
    first.host_before_ms = -uncertainty_ms;
    first.host_after_ms = uncertainty_ms;
    last.camera_ns = 1100000000ULL;
    last.host_before_ms = 100 - uncertainty_ms;
    last.host_after_ms = 100 + uncertainty_ms;
    return frame_clock_mapping(first, last, true);
}

void check_slack_uncertainty()
{
    FrameClockMapping clock = symmetric_clock(0.4);
    for (bool overlap : {false, true}) {
        for (double slack : {0.0, 0.1, 0.399, 0.401}) {
            auto rows = synthetic_rows();
            rows[1].dac_start_ms = 6.25 + slack;
            // Zero margin isolates latch quality from the loop's overlap rule.
            const auto summary = check_frame_timing(rows, overlap, 5, 250, 0, clock);
            assert(near(summary.min_slack_ms, slack) && near(summary.latch_uncertainty_ms, 0.4));
            assert(summary.latch_uncertain == (slack < summary.latch_uncertainty_ms));
            assert(summary.suspect == summary.latch_uncertain);
            assert(!summary.negative_slack_frames && !summary.overlap_violations && !summary.unsettled_frames);
        }
        // The boundaries, probed 1e-6 ms to each side (the mapping's own rounding is far below that): a slack of u or
        // more is conclusive, one in [-u, u) inconclusive, one below -u a negative-slack frame.
        clock = symmetric_clock(0.5);
        auto rows = synthetic_rows();
        rows[1].dac_start_ms = 6.75 + 1e-6;
        const auto summary = check_frame_timing(rows, overlap, 5, 250, 500, clock);
        assert(std::abs(summary.min_slack_ms - 0.5) < 2e-6 && near(summary.latch_uncertainty_ms, 0.5));
        assert(!summary.latch_uncertain && !summary.suspect);
        rows[1].dac_start_ms = 6.75 - 1e-6;
        const auto inside = check_frame_timing(rows, false, 5, 250, 500, clock);
        assert(inside.latch_uncertain && inside.suspect && !inside.negative_slack_frames);
        rows[1].dac_start_ms = 5.75 + 1e-6; // Just above -u: inconclusive, not a negative-slack frame.
        const auto boundary = check_frame_timing(rows, false, 5, 250, 500, clock);
        assert(std::abs(boundary.min_slack_ms + 0.5) < 2e-6);
        assert(boundary.latch_uncertain && boundary.suspect && !boundary.negative_slack_frames);
        rows[1].dac_start_ms = 5.75 - 1e-6;
        const auto negative = check_frame_timing(rows, false, 5, 250, 500, clock);
        assert(negative.suspect && !negative.latch_uncertain && negative.negative_slack_frames == 1);
        assert(negative.negative_slack_images == std::vector<std::size_t>{0});
        clock = symmetric_clock(0.4);
    }
    const double invalid_exposures[] = {0, NAN, INFINITY};
    for (double exposure : invalid_exposures) {
        auto rows = synthetic_rows();
        const auto summary = check_frame_timing(rows, false, 5, exposure, 500, clock);
        assert(std::isnan(summary.min_slack_ms));
        assert(!summary.latch_uncertain && !summary.suspect);
    }
}

FrameClockLatch recorded_latch(std::uint64_t camera_ns, double before_ms, double after_ms)
{
    FrameClockLatch latch;
    latch.valid = true;
    latch.camera_ns = camera_ns;
    latch.host_before_ms = before_ms;
    latch.host_after_ms = after_ms;
    return latch;
}

bool estimate_is(const FrameClockMapping& clock, std::uint64_t camera_ns, double host_ms, double uncertainty_ms,
                 double tolerance_ms = 1e-6)
{
    const FrameClockEstimate estimate = clock.at(camera_ns);
    return std::abs(estimate.host_ms - host_ms) < tolerance_ms &&
           std::abs(estimate.uncertainty_ms - uncertainty_ms) < tolerance_ms;
}

// The interval mapping's worked values (B429, rules 3; drift bounds -130 / +90 ppm). Each estimate is the middle and
// the half-width of the intersection of (i) the interpolated windows, (ii) the first window and (iii) the last window
// carried at a drift inside the bounds.
void check_interval_mapping()
{
    assert(frame_clock_drift_min_ppm == -130 && frame_clock_drift_max_ppm == 90);
    const std::uint64_t second = 1000000000ULL;
    const FrameClockLatch first = recorded_latch(second, -0.1, 0.1);
    // A 2 ms last window 5 s later: (ii) alone decides, 0.1 ms + 110 ppm of the distance to the first latch.
    FrameClockMapping clock = frame_clock_mapping(first, recorded_latch(6 * second, 4998.85, 5000.85), true);
    assert(clock.valid && clock.drift_bounded);
    assert(estimate_is(clock, second, 0, 0.1) && estimate_is(clock, 3500000000ULL, 2499.95, 0.375));
    assert(estimate_is(clock, 6 * second, 4999.9, 0.65));
    assert(estimate_is(clock, 500000000ULL, -499.99, 0.155) && estimate_is(clock, 7 * second, 5999.88, 0.76));
    assert(near(clock.host_ms(3500000000ULL), clock.at(3500000000ULL).host_ms));
    // A slow last latch whose instant is near the window's start: (i), (ii) and (iii) each cut.
    clock = frame_clock_mapping(first, recorded_latch(6 * second, 4999.6, 5001.2), true);
    assert(clock.valid && clock.drift_bounded);
    assert(estimate_is(clock, 3500000000ULL, 2500.0375, 0.2875) && estimate_is(clock, 5 * second, 4000.06, 0.4));
    assert(estimate_is(clock, 6 * second, 5000.075, 0.475));
    // (i) decides towards the last latch.
    clock = frame_clock_mapping(first, recorded_latch(6 * second, 4999.3, 5000.5), true);
    assert(clock.valid && clock.drift_bounded);
    assert(estimate_is(clock, 5 * second, 3999.92, 0.5) && estimate_is(clock, 6 * second, 4999.9, 0.6));
    // Windows that contradict the bounds (4000 to 6000 ppm): the interpolation alone, which needs the windows only.
    clock = frame_clock_mapping(first, recorded_latch(1100000000ULL, 100.4, 100.6), true);
    assert(clock.valid && !clock.drift_bounded && estimate_is(clock, 1050000000ULL, 50.25, 0.1));
    // Two wide windows whose drift range only just meets the bounds: the intersection is a sliver (0.0025 ms in
    // half), the uncertainty stays at the narrower half-window and the scan is inconclusive.
    clock = frame_clock_mapping(recorded_latch(second, 0, 6), recorded_latch(6 * second, 4991.355, 4999.355), true);
    assert(clock.valid && clock.drift_bounded && estimate_is(clock, 3500000000ULL, 2499.6775, 3.0));
    auto rows = synthetic_rows();
    const FrameTimingSummary summary = check_frame_timing(rows, true, 5, 244, 500, clock);
    assert(summary.latch_uncertain && summary.suspect && summary.latch_uncertainty_ms >= 3);
    assert(!summary.unsettled_frames && !summary.negative_slack_frames);
    // No frame arrived: the uncertainty at the first latch.
    rows = synthetic_rows();
    for (FrameTiming& row : rows)
        row.buffer_ms = -1;
    assert(near(check_frame_timing(rows, true, 5, 244, 500, clock).latch_uncertainty_ms, 3));
    // A pair of windows exactly at a drift bound is inside it. Binary-exact values: 3125 ms of camera time, 90 ppm of
    // it 0.28125 ms, 130 ppm 0.40625 ms; the first window [0, 0.125]. At mid-span the bounded interval is one point,
    // where (ii) from the first window meets (iii) from the last, and the uncertainty is the floor (the narrower
    // half-window), not the interpolation's 0.53125 ms.
    const FrameClockLatch narrow = recorded_latch(second, 0, 0.125);
    const std::uint64_t end = second + 3125000000ULL, middle = second + 1562500000ULL;
    // The least host span between the windows is +90 ppm: 3125.40625 - 0.125 = 3125.28125 ms.
    clock = frame_clock_mapping(narrow, recorded_latch(end, 3125.40625, 3127.40625), true);
    assert(clock.valid && clock.drift_bounded && estimate_is(clock, middle, 1562.765625, 0.0625, 1e-9));
    // The largest host span is -130 ppm: 3124.59375 - 0 ms.
    clock = frame_clock_mapping(narrow, recorded_latch(end, 3122.59375, 3124.59375), true);
    assert(clock.valid && clock.drift_bounded && estimate_is(clock, middle, 1562.296875, 0.0625, 1e-9));
    // 1 ppm beyond each bound (+91 and -131 ppm) the windows contradict the bounds: the interpolation alone.
    clock = frame_clock_mapping(narrow, recorded_latch(end, 3125.409375, 3127.409375), true);
    assert(clock.valid && !clock.drift_bounded && estimate_is(clock, middle, 1563.2359375, 0.53125, 1e-9));
    clock = frame_clock_mapping(narrow, recorded_latch(end, 3122.590625, 3124.590625), true);
    assert(clock.valid && !clock.drift_bounded && estimate_is(clock, middle, 1561.8265625, 0.53125, 1e-9));
    // The zero-drift identity maps exactly, with no uncertainty: a frame whose exposure starts exactly its settle
    // after dac_done is settled, and one that starts 1 ns of host time earlier is not.
    const FrameClockMapping identity = fake_clock();
    assert(identity.valid && identity.drift_bounded);
    for (std::uint64_t ms = 0; ms <= 1000; ++ms) {
        const FrameClockEstimate exact = identity.at(ms * 1000000ULL);
        assert(exact.host_ms == static_cast<double>(ms) && exact.uncertainty_ms == 0);
    }
    assert(identity.at(249000000ULL).host_ms == 249 && identity.host_ms(249000000ULL) == 249);
    std::vector<FrameTiming> settled(1);
    settled[0].frame_id = 100;
    settled[0].camera_timestamp_ns = 249000000ULL;
    settled[0].dac_start_ms = 243;
    settled[0].dac_done_ms = 244;
    settled[0].trigger_start_ms = 249;
    settled[0].trigger_done_ms = 249.2;
    settled[0].buffer_ms = 261;
    settled[0].written_ms = 271;
    FrameTimingSummary exact_summary = check_frame_timing(settled, false, 5, 244, 500, identity);
    assert(settled[0].exposure_start_host_ms == 249 && exact_summary.latch_uncertainty_ms == 0);
    assert(exact_summary.unsettled_frames == 0 && exact_summary.unsettled_images.empty() && !exact_summary.suspect);
    settled[0].dac_done_ms = 244.000001;
    exact_summary = check_frame_timing(settled, false, 5, 244, 500, identity);
    assert(exact_summary.unsettled_frames == 1 && exact_summary.suspect);
    // An invalid mapping has no estimate.
    const FrameClockMapping invalid = frame_clock_mapping(first, FrameClockLatch(), true);
    assert(!invalid.valid && invalid.failed && !invalid.drift_bounded);
    assert(std::isnan(invalid.at(second).host_ms) && std::isnan(invalid.at(second).uncertainty_ms));
    assert(std::isnan(invalid.host_ms(second)));
}

// Containment: with the true drift inside the bounds and each latch instant anywhere in its window, the true host time
// of a camera time lies within the estimate's uncertainty, which never falls below the narrower half-window.
void check_interval_containment()
{
    std::uint64_t state = 20261202;
    const auto unit = [&state]() -> double {   // deterministic, in [0, 1]
        state = state * 6364136223846793005ULL + 1442695040888963407ULL;
        return (state >> 11) / 9007199254740991.0;
    };
    const std::uint64_t spans_ns[] = {100000000ULL, 5000000000ULL, 20000000000ULL};
    const double windows_ms[][2] = {{0.2, 1.5}, {1.5, 0.2}, {0.2, 0.2}, {5, 8}};
    std::size_t cases = 0;
    for (std::uint64_t span_ns : spans_ns) {
        for (const auto& windows : windows_ms) {
            for (int n = 0; n < 200; ++n) {
                // The first eight cases are the corners: a drift bound, each latch at an end of its window (two of
                // them have the windows' least or largest host span exactly at the bound).
                const bool corner = n < 8;
                const double drift_ppm = corner ? (n & 1 ? frame_clock_drift_max_ppm : frame_clock_drift_min_ppm) :
                    frame_clock_drift_min_ppm + unit() * (frame_clock_drift_max_ppm - frame_clock_drift_min_ppm);
                const double first_at = corner ? ((n >> 1) & 1) : unit();   // where in its window the latch happened
                const double last_at = corner ? ((n >> 2) & 1) : unit();
                const std::uint64_t first_ns = 1396447530493455ULL + static_cast<std::uint64_t>(unit() * 1e9);
                const double rate = 1 + drift_ppm * 1e-6;
                const double first_host_ms = 1000 * unit();
                const double last_host_ms = first_host_ms + span_ns / 1e6 * rate;
                const FrameClockLatch first = recorded_latch(first_ns, first_host_ms - first_at * windows[0],
                                                             first_host_ms + (1 - first_at) * windows[0]);
                const FrameClockLatch last = recorded_latch(first_ns + span_ns, last_host_ms - last_at * windows[1],
                                                            last_host_ms + (1 - last_at) * windows[1]);
                const FrameClockMapping clock = frame_clock_mapping(first, last, true);
                assert(clock.valid && clock.drift_bounded);   // the corners at a drift bound included
                const double floor_ms = std::min(first.host_after_ms - first.host_before_ms,
                                                 last.host_after_ms - last.host_before_ms) / 2;
                for (std::uint64_t quarter = 0; quarter <= 4; ++quarter) {
                    const std::uint64_t offset_ns = span_ns / 4 * quarter;
                    const FrameClockEstimate estimate = clock.at(first_ns + offset_ns);
                    const double true_host_ms = first_host_ms + offset_ns / 1e6 * rate;
                    assert(std::abs(estimate.host_ms - true_host_ms) <= estimate.uncertainty_ms + 1e-9);
                    assert(estimate.uncertainty_ms >= floor_ms - 1e-12);
                }
                ++cases;
            }
        }
    }
    assert(cases >= 2000);
}

// narrowest_clock_latch through a scripted take(): one host window per call (ms; negative: the latch command failed,
// NaN: a latch with a host time that is not finite). Attempt k has camera time k ms.
FrameClockLatch scripted_latch(const std::vector<double>& script, std::vector<double>& windows_ms, std::size_t& calls)
{
    calls = 0;
    return narrowest_clock_latch([&script, &calls]() -> FrameClockLatch {
        assert(calls < script.size());   // no call after the one that had to be the last
        const double window_ms = script[calls];
        FrameClockLatch latch;
        latch.valid = !(window_ms < 0);
        latch.camera_ns = calls * 1000000ULL;
        latch.host_before_ms = calls;
        latch.host_after_ms = window_ms < 0 ? calls : calls + window_ms;
        ++calls;
        return latch;
    }, &windows_ms);
}

void check_latch_retries()
{
    assert(frame_clock_latch_attempts == 5 && frame_clock_latch_good_window_ms == 0.25);
    std::vector<double> windows;
    std::size_t calls = 0;
    // A window of at most 0.25 ms ends the attempts.
    FrameClockLatch latch = scripted_latch({1.712, 0.305, 0.192}, windows, calls);
    assert(latch.valid && latch.camera_ns == 2000000ULL && latch.attempts == 3 && calls == 3);
    assert(windows.size() == 3 && near(windows[0], 1.712) && near(windows[1], 0.305) && near(windows[2], 0.192));
    assert(frame_clock_latch_line("before", latch, windows) ==
           "[frame-timing] latch_before attempts=3 kept_window_ms=0.192 windows_ms=1.712,0.305,0.192");
    // Five attempts at most; the narrowest is kept, wherever it came.
    latch = scripted_latch({0.6, 0.5, 0.4, 0.45, 0.41}, windows, calls);
    assert(latch.valid && latch.camera_ns == 2000000ULL && latch.attempts == 5 && calls == 5 && windows.size() == 5);
    assert(near(latch.host_after_ms - latch.host_before_ms, 0.4) && near(windows[4], 0.41));
    latch = scripted_latch({0.2}, windows, calls);
    assert(latch.valid && latch.camera_ns == 0 && latch.attempts == 1 && calls == 1 && windows.size() == 1);
    latch = scripted_latch({0.5, 0.25, 0.125}, windows, calls);   // exactly 0.25 ms is good enough
    assert(latch.valid && latch.camera_ns == 1000000ULL && latch.attempts == 2 && calls == 2);
    latch = scripted_latch({0.5, 0.5, 0.5, 0.5, 0.5, 0.125}, windows, calls);   // a tie keeps the earlier attempt
    assert(latch.valid && latch.camera_ns == 0 && latch.attempts == 5 && calls == 5);
    // A failed attempt ends them: the camera is not asked again, what was kept stays.
    latch = scripted_latch({0.8, -1, 0.125}, windows, calls);
    assert(latch.valid && latch.camera_ns == 0 && latch.attempts == 2 && calls == 2);
    assert(windows.size() == 2 && near(windows[0], 0.8) && std::isnan(windows[1]));
    assert(frame_clock_latch_line("after", latch, windows) ==
           "[frame-timing] latch_after attempts=2 kept_window_ms=0.800 windows_ms=0.800,failed");
    latch = scripted_latch({0.8, NAN, 0.125}, windows, calls);
    assert(latch.valid && latch.camera_ns == 0 && latch.attempts == 2 && calls == 2 && std::isnan(windows[1]));
    latch = scripted_latch({-1, 0.125}, windows, calls);
    assert(!latch.valid && latch.attempts == 1 && calls == 1 && windows.size() == 1 && std::isnan(windows[0]));
    assert(frame_clock_latch_line("before", latch, windows) ==
           "[frame-timing] latch_before attempts=1 kept_window_ms=na windows_ms=failed");
    // Without the list of windows.
    std::size_t taken = 0;
    latch = narrowest_clock_latch([&taken]() -> FrameClockLatch {
        ++taken;
        return recorded_latch(taken, 0, 1.0 / taken);
    });
    assert(latch.valid && latch.camera_ns == 4 && latch.attempts == 4 && taken == 4);
    // The mapping carries the count into the summary.
    assert(frame_clock_mapping(recorded_latch(1, 0, 0.5), latch, true).last.attempts == 4);
}

// The scan of 30 Nov 2026 16:25:35 (630 nm; overlap, settle 5 ms, exposure 177 us, margin 500 us), unmodified CSV and
// latch windows from ~/Documents/acquisitions/20261130_162104/background/018_20261130_162535_diatom_630nm/acquis/.
// Its last latch took 2.3 ms: rules 2 read "suspect" (uncertainty 1.143 ms, above the cap, and 175 slacks within it)
// with no fault count. Under rules 3 the 0.158 ms first window carried at the drift bounds decides.
void check_wide_latch_replay()
{
    const char* path = "tests/fixtures/frame_timing_20261130_162535_630nm.csv";
    const FrameClockLatch first = recorded_latch(1396447530493455ULL, 0.211180, 0.369179);
    const FrameClockLatch last = recorded_latch(1396452897579942ULL, 5365.157375, 5367.443482);
    std::vector<FrameTiming> recorded;
    int settle = -1;
    std::string error;
    assert(read_frame_timing_csv(path, recorded, settle, error) && error.empty());
    assert(settle == 5 && recorded.size() == 400);
    auto rows = recorded;
    FrameTimingSummary summary = recheck_frame_timing(rows, true, settle, 177, 500, first, last);
    assert(summary.clock.valid && summary.clock.drift_bounded);
    assert(std::abs(summary.clock.drift_ppm + 200.5256) < 0.001);   // the midpoint line, a diagnostic
    assert(!summary.suspect && !summary.latch_uncertain && summary.frames == 400);
    assert(!summary.unsettled_frames && !summary.negative_slack_frames && !summary.overlap_violations);
    assert(std::abs(summary.latch_uncertainty_ms - 0.4155) < 0.002);
    assert(std::abs(summary.min_slack_ms - 0.6794) < 0.002);
    // Negative, inside the uncertainty: the estimate is the middle of the interval.
    assert(std::abs(summary.trigger_start_delay.min_ms + 0.1123) < 0.002 && !summary.timestamp_meaning_suspect);
    assert(contains(frame_timing_summary_line(summary), " latch=ok verdict=ok"));
    // The same scan with a real fault stays suspect, by its count: a DAC command 1.5 ms early...
    rows = recorded;
    rows[201].dac_start_ms -= 1.5;
    summary = recheck_frame_timing(rows, true, settle, 177, 500, first, last);
    assert(summary.suspect && summary.negative_slack_frames == 1 && summary.overlap_violations == 1);
    assert(summary.negative_slack_images == std::vector<std::size_t>{200});
    // ... and a DAC write that ended 7 ms late.
    rows = recorded;
    rows[100].dac_done_ms += 7.0;
    summary = recheck_frame_timing(rows, true, settle, 177, 500, first, last);
    assert(summary.suspect && summary.unsettled_frames == 1 && summary.unsettled_images == std::vector<std::size_t>{100});
}

// B425 T7: real 450 nm pipelined rig scan of 12 Dec 2026 16:54:21 (overlap, pipelined, trigger_spacing_ms 12.374,
// settle 5 ms, exposure 7412 us, margin 500 us), unmodified CSV and latch windows from the B425 rig check (c3-n2).
void check_pipelined_replay()
{
    const char* path = "tests/fixtures/frame_timing_20261212_165421_450nm_pipelined.csv";
    const FrameClockLatch first = recorded_latch(198090793054701ULL, 0.792121, 0.958095);
    const FrameClockLatch last = recorded_latch(198097541948376ULL, 6749.543498, 6749.754681);
    std::vector<FrameTiming> recorded;
    int settle = -1;
    std::string error;
    assert(read_frame_timing_csv(path, recorded, settle, error) && error.empty());
    assert(settle == 5 && recorded.size() == 400);
    auto rows = recorded;
    FrameTimingSummary summary = recheck_frame_timing(rows, true, settle, 7412, 500, first, last, 12.374);
    assert(summary.clock.valid && summary.clock.drift_bounded && summary.pipelined);
    assert(!summary.suspect && !summary.latch_uncertain && !summary.timestamp_meaning_suspect && summary.frames == 400);
    assert(!summary.trigger_spacing_violations && !summary.overlap_violations && !summary.negative_slack_frames &&
           !summary.unsettled_frames && summary.spacing_dev_max_ms <= 0.5);
    assert(contains(frame_timing_summary_line(summary), " latch=ok verdict=ok"));
    // Trigger 200 moved 1 ms below trigger_spacing_ms: 1 trigger spacing violation, suspect.
    rows = recorded;
    rows[200].trigger_start_ms = rows[199].trigger_done_ms + 11.374;
    summary = recheck_frame_timing(rows, true, settle, 7412, 500, first, last, 12.374);
    assert(summary.suspect && summary.trigger_spacing_violations == 1);
    // DAC write 100 ending 7 ms late: 1 unsettled frame, suspect.
    rows = recorded;
    rows[100].dac_done_ms += 7.0;
    summary = recheck_frame_timing(rows, true, settle, 7412, 500, first, last, 12.374);
    assert(summary.suspect && summary.unsettled_frames == 1);
}

void check_real_timing_replays()
{
    // Unmodified schema-2 CSVs and latch windows from frame_timing_summary.json in:
    // ~/Documents/acquisitions/20261029_094638/background/000_20261029_094812/acquis/
    // ~/Documents/acquisitions/20261029_095359/background/000_20261029_100403_633nm/acquis/
    // ~/Documents/acquisitions/20261029_095359/background/002_20261029_100423_488nm/acquis/
    struct Replay {
        const char* path;
        int settle_ms;
        double exposure_us;
        FrameClockLatch first, last;
    };
    const Replay replays[] = {
        {"tests/fixtures/frame_timing_20261029_094812.csv", 10, 380,
         recorded_latch(1796563079453673ULL, 0.001046, 0.680537),
         recorded_latch(1796568354389997ULL, 5274.974296, 5275.145752)},
        {"tests/fixtures/frame_timing_20261029_100403_633nm.csv", 5, 326,
         recorded_latch(1797514428185208ULL, 0.002628, 0.361268),
         recorded_latch(1797520817183166ULL, 6389.011181, 6389.225117)},
        {"tests/fixtures/frame_timing_20261029_100423_488nm.csv", 5, 4575,
         recorded_latch(1797534852169995ULL, 0.004805, 0.195373),
         recorded_latch(1797542750144007ULL, 7897.833191, 7898.049090)}
    };
    for (std::size_t i = 0; i < 3; ++i) {
        const Replay& replay = replays[i];
        std::vector<FrameTiming> rows;
        int settle = -1;
        std::string error;
        assert(read_frame_timing_csv(replay.path, rows, settle, error) && error.empty());
        assert(settle == replay.settle_ms && rows.size() == 400 && rows[399].image_index == 399);
        // The derived columns as the program wrote them (the recheck recomputes them).
        assert(std::isfinite(rows[0].exposure_start_host_ms) && std::isfinite(rows[0].next_dac_slack_ms));
        assert(std::isnan(rows[399].next_dac_slack_ms));
        const auto summary = recheck_frame_timing(rows, true, settle, replay.exposure_us, 500, replay.first, replay.last);
        const FrameClockMapping& clock = summary.clock;
        assert(clock.valid);
        assert(!summary.suspect && !summary.latch_uncertain && summary.frames == 400);
        assert(near(summary.spacing_dev_max_ms, 0) && summary.min_slack_ms > summary.latch_uncertainty_ms);
        // Rules 3: the largest per-frame uncertainty (rules 2 gave the larger half-window: 0.3397, 0.1793, 0.1079).
        const double replay_uncertainty_ms[] = {0.3392, 0.1792, 0.1079};
        assert(clock.drift_bounded && std::abs(summary.latch_uncertainty_ms - replay_uncertainty_ms[i]) < 0.0005);
        double old_spacing_max_ms = 0;
        double start_spacing_max_ms = 0;
        for (std::size_t k = 1; k < rows.size(); ++k) {
            const double deviation = camera_delta_ms(rows[k].camera_timestamp_ns, rows[k - 1].camera_timestamp_ns) -
                                     (rows[k].trigger_done_ms - rows[k - 1].trigger_done_ms);
            old_spacing_max_ms = std::max(old_spacing_max_ms, std::abs(deviation));
            const double start_deviation = camera_delta_ms(rows[k].camera_timestamp_ns, rows[k - 1].camera_timestamp_ns) -
                                           (rows[k].trigger_start_ms - rows[k - 1].trigger_start_ms);
            start_spacing_max_ms = std::max(start_spacing_max_ms, std::abs(start_deviation));
        }
        if (i == 0) {
            assert(summary.latch_uncertainty_ms > 0.25 && summary.latch_uncertainty_ms < 0.5);
            assert(old_spacing_max_ms < 0.5); // Previously suspect solely from the overlap latch rule.
        } else if (i == 1) {
            assert(summary.latch_uncertainty_ms < 0.25);
            assert(old_spacing_max_ms > 17); // Previously suspect solely from delayed trigger returns.
        } else {
            assert(start_spacing_max_ms > 2.7); // Exposure moved inside a long trigger call.
        }
    }
}

// frame_timing_csv -> fixture -> read_frame_timing_csv gives the rows back (times to the 3 decimals written, derived columns
// to 6, empty ones NaN) and the settle; any other file is refused with its reason.
void check_csv_round_trip(const std::string& path, const std::vector<FrameTiming>& written)
{
    std::vector<FrameTiming> rows;
    int settle = -1;
    std::string error;
    assert(read_frame_timing_csv(path, rows, settle, error) && error.empty());
    assert(settle == 5 && rows.size() == written.size());
    for (std::size_t k = 0; k < rows.size(); ++k) {
        const FrameTiming& a = rows[k];
        const FrameTiming& b = written[k];
        assert(a.image_index == b.image_index && a.frame_id == b.frame_id);
        assert(a.camera_timestamp_ns == b.camera_timestamp_ns && a.system_timestamp_ns == b.system_timestamp_ns);
        const double times[][2] = {{a.dac_start_ms, b.dac_start_ms}, {a.dac_done_ms, b.dac_done_ms},
                                   {a.trigger_start_ms, b.trigger_start_ms}, {a.trigger_done_ms, b.trigger_done_ms},
                                   {a.buffer_ms, b.buffer_ms}, {a.written_ms, b.written_ms}};
        for (const auto& pair : times)
            assert(std::abs(pair[0] - pair[1]) <= 0.0005);
        for (const auto& pair : {std::make_pair(a.exposure_start_host_ms, b.exposure_start_host_ms),
                                 std::make_pair(a.next_dac_slack_ms, b.next_dac_slack_ms)})
            assert(std::isnan(pair.first) == std::isnan(pair.second) &&
                   (std::isnan(pair.first) || std::abs(pair.first - pair.second) <= 5e-7));
        assert(!a.dac_retried && !a.dac_failed);
    }
    // A camera that lost frame 1: buffer and written -1, no exposure columns.
    std::vector<FrameTiming> lost = written;
    lost[1].buffer_ms = lost[1].written_ms = -1;
    lost[1].exposure_start_host_ms = lost[1].next_dac_slack_ms = NAN;
    assert(write_fixture(path, frame_timing_csv(lost, 5)));
    assert(read_frame_timing_csv(path, rows, settle, error) && rows.size() == lost.size());
    assert(near(rows[1].buffer_ms, -1) && near(rows[1].written_ms, -1) && std::isnan(rows[1].exposure_start_host_ms));
    // CRLF line ends read the same.
    std::ifstream input(path.c_str());
    std::string text((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
    std::string crlf;
    for (char c : text) crlf += c == '\n' ? std::string("\r\n") : std::string(1, c);
    const std::string header = text.substr(0, text.find('\n') + 1);
    const std::string row0 = text.substr(header.size(), text.find('\n', header.size()) + 1 - header.size());
    auto refused = [&](const std::string& content, const char* reason) {
        std::ofstream(path.c_str(), std::ios::binary) << content;
        std::vector<FrameTiming> out(1);
        int out_settle = -1;
        std::string out_error;
        const bool read = read_frame_timing_csv(path, out, out_settle, out_error);
        assert(!read && out.empty() && out_settle == 0 && contains(out_error, reason));
        (void)read;
    };
    std::ofstream(path.c_str(), std::ios::binary) << crlf;
    assert(read_frame_timing_csv(path, rows, settle, error) && rows.size() == lost.size() && settle == 5);
    // Header only: no rows, no error.
    std::ofstream(path.c_str(), std::ios::binary) << header;
    assert(read_frame_timing_csv(path, rows, settle, error) && rows.empty());
    auto replace = [](std::string value, const std::string& from, const std::string& to) {
        value.replace(value.find(from), from.size(), to);
        return value;
    };
    refused("", "empty file");
    refused("image_index,settle_ms,dac_start_ms\n0,5,0.5\n", "not a schema 2");   // schema 1
    refused(header + replace(row0, "2,0,5,", "1,0,5,"), "malformed row 2");          // another schema in a row
    refused(header + replace(row0, "2,0,5,", "2,1,5,"), "malformed row 2");          // not image 0
    refused(header + row0 + row0, "malformed row 3");                                // image 0 twice
    // A settle that changes from row to row (an FSM schedule): every row carries its own, settle is -1.
    std::ofstream(path.c_str(), std::ios::binary) << header + replace(row0, "2,0,5,", "2,0,7,") +
                                                     text.substr(header.size() + row0.size());
    assert(read_frame_timing_csv(path, rows, settle, error) && settle == -1 && rows.size() == lost.size());
    assert(rows[0].settle_ms == 7 && rows[1].settle_ms == 5 && rows[2].settle_ms == 5);
    // One settle in every row: the rows keep -1, as before.
    assert(write_fixture(path, frame_timing_csv(lost, 5)));
    assert(read_frame_timing_csv(path, rows, settle, error) && settle == 5);
    for (const FrameTiming& row : rows)
        assert(row.settle_ms == -1);
    refused(header + replace(row0, "2,0,5,0.000", "2,0,5,abc"), "malformed row 2");  // a number that is not one
    refused(header + row0.substr(0, 20) + "\n", "malformed row 2");                  // a short row
    refused(header + replace(row0, ",100,", ",-100,"), "malformed row 2");            // a negative frame id
    std::remove(path.c_str());
    assert(!read_frame_timing_csv(path, rows, settle, error) && rows.empty() && contains(error, "No such file"));
}

void check_timing()
{
    assert(near(camera_delta_ms(1000000ULL, 2000000ULL), -1));
    assert(near(camera_delta_ms(2000000ULL, 1000000ULL), 1));
    FrameClockLatch first, last;
    first.valid = last.valid = true;
    first.camera_ns = 1000000000ULL;
    first.host_before_ms = -0.1;
    first.host_after_ms = 0.1;
    last.camera_ns = 1100000000ULL;
    last.host_before_ms = 99.8;
    last.host_after_ms = 100.2;
    const FrameClockMapping clock = frame_clock_mapping(first, last);
    // The line through the window midpoints (diagnostics): no drift.
    assert(clock.valid && near(clock.offset_ms, -1000) && near(clock.drift_ppm, 0) && clock.drift_bounded);
    // The narrower first window carried at the drift bounds decides near it: the estimate is the middle of
    // [-0.1 + x (1 - 130e-6), 0.1 + x (1 + 90e-6)] at x ms after the first latch, -20 ppm x off the midpoint line.
    assert(estimate_is(clock, 1020000000ULL, 19.9996, 0.1022));
    assert(near(clock.host_ms(1020000000ULL), 19.9996));
    assert(estimate_is(clock, first.camera_ns - 1000000ULL, -0.99998, 0.10011));
    auto rows = synthetic_rows();
    auto summary = check_frame_timing(rows, true, 5, 244, 500, clock);
    assert(!summary.suspect && summary.frames == 3 && summary.id_gaps == 0);
    // Exposures 6, 26 and 46 ms after the first latch: 5.99988 +- 0.10066, 25.99948 +- 0.10286, 45.99908 +- 0.10506.
    assert(near(rows[0].exposure_start_host_ms, 5.99988) && near(rows[1].exposure_start_host_ms, 25.99948));
    assert(near(summary.latch_uncertainty_ms, 0.10506));
    assert(near(summary.min_slack_ms, 0.75612) && near(rows[0].next_dac_slack_ms, 0.75612));
    assert(std::isnan(rows.back().next_dac_slack_ms));
    assert(near(summary.spacing_dev_median_ms, 0) && near(summary.spacing_dev_max_ms, 0));
    assert(near(summary.trigger_start_delay.median_ms, 0.19948) && near(summary.trigger_start_delay.min_ms, 0.19908) &&
           near(summary.trigger_start_delay.max_ms, 0.19988));
    assert(near(summary.trigger_done_delay.median_ms, -0.00052) && near(summary.trigger_done_delay.min_ms, -0.00092) &&
           near(summary.trigger_done_delay.max_ms, -0.00012) && !summary.timestamp_meaning_suspect);

    rows[1].trigger_done_ms += 17;
    summary = check_frame_timing(rows, false, 5, 244, 500, clock);
    assert(!summary.suspect && near(summary.spacing_dev_max_ms, 0));
    // Exposure can move inside a long trigger call without a clock mapping.
    rows = synthetic_rows();
    rows[1].camera_timestamp_ns += 2700000;
    rows[1].trigger_done_ms += 4.75;
    summary = check_frame_timing(rows, false, 5, 244, 500);
    assert(!summary.suspect && near(summary.spacing_dev_max_ms, 0));
    // Camera spacing outside the trigger-call intervals still warns.
    rows = synthetic_rows();
    rows[1].camera_timestamp_ns += 800000;
    summary = check_frame_timing(rows, false, 5, 244, 500);
    assert(summary.suspect && near(summary.spacing_dev_max_ms, 0.6));

    rows = synthetic_rows();
    rows[1].frame_id += 1; // skipped id, followed by a duplicate
    summary = check_frame_timing(rows, true, 5, 244, 500, clock);
    assert(summary.suspect && summary.id_gaps == 2 && summary.id_gap_after_images[0] == 0);
    rows = synthetic_rows();
    rows[1].camera_timestamp_ns += 2000000;
    summary = check_frame_timing(rows, false, 5, 244, 500);
    assert(summary.suspect && near(summary.spacing_dev_max_ms, 1.8) && near(summary.spacing_dev_median_ms, 0));
    assert(std::isnan(summary.min_slack_ms) && std::isnan(rows[0].exposure_start_host_ms));
    assert(std::isnan(summary.trigger_start_delay.median_ms) && std::isnan(summary.trigger_done_delay.min_ms));
    rows[2].camera_timestamp_ns = rows[1].camera_timestamp_ns;
    assert(check_frame_timing(rows, false, 5, 244, 500).timestamp_errors == 1);
    rows = synthetic_rows();
    rows[1].camera_timestamp_ns = rows[0].camera_timestamp_ns - 1000000ULL;
    rows[2].camera_timestamp_ns = rows[1].camera_timestamp_ns + 20000000ULL;
    summary = check_frame_timing(rows, false, 5, 244, 500);
    assert(summary.timestamp_errors == 1 && near(summary.spacing_dev_max_ms, 20.8));
    assert(near(summary.spacing_dev_median_ms, -10.4));

    rows = synthetic_rows();
    rows[1].dac_start_ms = 6.2;
    summary = check_frame_timing(rows, true, 5, 244, 500, clock);
    assert(summary.suspect && summary.overlap_violations == 1 && summary.negative_slack_frames == 0);
    assert(summary.negative_slack_images.empty());
    assert(near(summary.min_slack_ms, -0.04388));
    rows = synthetic_rows();
    rows[0].dac_done_ms = 1.3;
    summary = check_frame_timing(rows, true, 5, 244, 500, clock);
    assert(summary.suspect && summary.unsettled_frames == 1);
    assert(summary.unsettled_images == std::vector<std::size_t>{0});
    // Slack within the frame's uncertainty is inconclusive; a slack below minus it stays a violation. The deficit is
    // what the first exposure lacks, 1 us to each side of its own uncertainty.
    const FrameClockEstimate first_start = clock.at(rows[0].camera_timestamp_ns);
    for (double beyond : {-0.001, 0.001}) {
        const double deficit = first_start.uncertainty_ms + beyond;
        rows = synthetic_rows();
        rows[0].dac_done_ms = first_start.host_ms - 5 + deficit;
        summary = check_frame_timing(rows, false, 5, 244, 500, clock);
        assert(summary.unsettled_frames == (beyond > 0 ? 1U : 0U));
        assert(summary.suspect == (beyond > 0));
        rows = synthetic_rows();
        rows[1].dac_start_ms = first_start.host_ms + 0.244 - deficit;
        summary = check_frame_timing(rows, false, 5, 244, 500, clock);
        assert(near(summary.min_slack_ms, -deficit));
        assert(summary.negative_slack_frames == (beyond > 0 ? 1U : 0U));
        assert(summary.latch_uncertain == (beyond <= 0) && summary.suspect);
        assert((frame_timing_summary_line(summary).find("note=latch_uncertain") != std::string::npos) ==
               (beyond <= 0));
    }
    rows = synthetic_rows();
    const double start_delays[] = {0.1, 0.4, 0.2};
    const double done_delays[] = {-0.1, -0.2, -0.3};
    for (std::size_t k = 0; k < rows.size(); ++k) {
        const double exposure_start = clock.host_ms(rows[k].camera_timestamp_ns);
        rows[k].trigger_start_ms = exposure_start - start_delays[k];
        rows[k].trigger_done_ms = exposure_start - done_delays[k];
    }
    summary = check_frame_timing(rows, false, 5, 244, 500, clock);
    assert(!summary.suspect && near(summary.trigger_start_delay.median_ms, 0.2));
    assert(near(summary.trigger_start_delay.min_ms, 0.1) && near(summary.trigger_start_delay.max_ms, 0.4));
    assert(near(summary.trigger_done_delay.median_ms, -0.2) && near(summary.trigger_done_delay.min_ms, -0.3) &&
           near(summary.trigger_done_delay.max_ms, -0.1));
    assert(near(frame_delay_statistics(std::vector<double>{0.1, 0.3}).median_ms, 0.2));
    // Median delay from trigger start must be within [-uncertainty, median call duration + uncertainty + 1 ms]: the
    // exposure's interval [-0.1 + x (1 - 130e-6), 0.1 + x (1 + 90e-6)] must reach the trigger start (5.8 ms: x >=
    // 5.699487) and begin at most 1 ms after the trigger return (7 ms: x <= 7.100923). The shifts are 1 us to each
    // side of both limits (x = 6 ms without a shift).
    const int timestamp_shifts_ns[] = {-301513, -299513, 1099923, 1101923};
    for (int shift : timestamp_shifts_ns) {
        rows = synthetic_rows();
        rows.resize(1);
        rows[0].dac_done_ms = 0; // Isolate the timestamp-meaning check from settling and next-DAC slack.
        rows[0].camera_timestamp_ns = static_cast<std::uint64_t>(1006000000LL + shift);
        summary = check_frame_timing(rows, false, 5, 244, 500, clock);
        const bool suspect = shift == -301513 || shift == 1101923;
        assert(summary.timestamp_meaning_suspect == suspect && summary.suspect == suspect);
        assert(!summary.unsettled_frames && !summary.negative_slack_frames);
        assert((frame_timing_summary_line(summary).find("slack_checks_untrustworthy") != std::string::npos) == suspect);
    }
    rows = synthetic_rows();
    assert(check_frame_timing(rows, false, 5, 244, 500, clock, false).suspect);
    rows[2].buffer_ms = -1;
    summary = check_frame_timing(rows, true, 5, 244, 500, clock);
    assert(summary.suspect && summary.frames == 2 && summary.id_gaps == 0);
    std::vector<FrameTiming> empty;
    assert(!check_frame_timing(empty, true, 5, 244, 500).suspect);

    last.host_before_ms += 0.01;
    last.host_after_ms += 0.01;
    const auto drifting = frame_clock_mapping(first, last);
    // The midpoint line drifts by 100 ppm, but windows this wide also allow a drift inside the bounds.
    assert(drifting.valid && near(drifting.drift_ppm, 100) && drifting.drift_bounded);
    assert(estimate_is(drifting, 1050000000ULL, 49.999, 0.1055));
    last.camera_ns = first.camera_ns;
    assert(!frame_clock_mapping(first, last).valid);
    last.valid = false;
    assert(!frame_clock_mapping(first, last).valid);

    rows = synthetic_rows();
    summary = check_frame_timing(rows, true, 5, 244, 500, clock);
    assert(frame_timing_summary_line(summary) ==
           "[frame-timing] mode=overlap frames=3 id_gaps=0 dac_retries=0 spacing_dev_max_ms=0.000000 "
           "min_slack_ms=0.756120 trigger_start_delay_median_ms=0.199480 trigger_start_delay_min_ms=0.199080 "
           "trigger_start_delay_max_ms=0.199880 trigger_done_delay_median_ms=-0.000520 "
           "trigger_done_delay_min_ms=-0.000920 trigger_done_delay_max_ms=-0.000120 "
           "latch_uncertainty_ms=0.105060 latch=ok verdict=ok");
    const std::string path = "/tmp/tdm_frame_loop_summary.json";
    std::string error;
    assert(write_fixture(path, frame_timing_summary_json(summary)));
    std::ifstream input(path.c_str());
    const std::string json((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
    assert(json.find("\"min_slack_ms\": 0.756120") != std::string::npos);
    assert(json.find("\"latch\": \"ok\"") != std::string::npos);
    assert(json.find("\"verdict\": \"ok\"") != std::string::npos);
    assert(json.find("\"latch_before\": {\"camera_timestamp_ns\": 1000000000, \"host_before_ms\": -0.100000, "
                     "\"host_after_ms\": 0.100000, \"attempts\": 1},\n") != std::string::npos);
    assert(json.find("\"latch_after\": {\"camera_timestamp_ns\": 1100000000, \"host_before_ms\": 99.800000, "
                     "\"host_after_ms\": 100.200000, \"attempts\": 1},\n") != std::string::npos);
    assert(json.find("\"trigger_start_delay_median_ms\": 0.199480") != std::string::npos);
    assert(json.find("\"trigger_start_delay_min_ms\": 0.199080") != std::string::npos);
    assert(json.find("\"trigger_start_delay_max_ms\": 0.199880") != std::string::npos);
    assert(json.find("\"trigger_done_delay_median_ms\": -0.000520") != std::string::npos);
    assert(json.find("\"trigger_done_delay_min_ms\": -0.000920") != std::string::npos);
    assert(json.find("\"trigger_done_delay_max_ms\": -0.000120") != std::string::npos);
    // clock_drift_bounded follows clock_drift_ppm; the uncertainty is the largest of the frames'.
    const std::size_t drift_key = json.find(",\n  \"clock_drift_ppm\": ");
    assert(drift_key != std::string::npos);
    const std::string after_drift =
        ",\n  \"clock_drift_bounded\": true,\n  \"latch_uncertainty_ms\": 0.105060,\n";
    assert(json.compare(json.find(",\n", drift_key + 1), after_drift.size(), after_drift) == 0);
    assert(json.find("\"timestamp_meaning_suspect\": false") != std::string::npos);
    assert(json.find("{\n  \"rules_version\": 4,\n  \"mode\": \"overlap\",\n") == 0 && frame_timing_rules_version == 4);
    // The number of latch commands behind each latch is recorded; a mapping that contradicts the bounds says so.
    FrameTimingSummary retried = summary;
    retried.clock.first.attempts = 3;
    retried.clock.drift_bounded = false;
    const std::string retried_json = frame_timing_summary_json(retried);
    assert(contains(retried_json, "\"host_after_ms\": 0.100000, \"attempts\": 3},\n"));
    assert(contains(retried_json, ",\n  \"clock_drift_bounded\": false,\n"));
    std::remove(path.c_str());
    summary = check_frame_timing(rows, false, 5, 244, 500);
    assert(write_fixture(path, frame_timing_summary_json(summary)));
    std::ifstream absent_input(path.c_str());
    const std::string absent_json((std::istreambuf_iterator<char>(absent_input)), std::istreambuf_iterator<char>());
    assert(absent_json.find("\"min_slack_ms\": null") != std::string::npos);
    assert(absent_json.find("\"latch\": \"absent\"") != std::string::npos);
    assert(absent_json.find("\"latch_before\": null") != std::string::npos);
    assert(absent_json.find("\"trigger_start_delay_median_ms\": null") != std::string::npos);
    assert(absent_json.find("\"trigger_done_delay_median_ms\": null") != std::string::npos);
    assert(absent_json.find("\"latch_uncertainty_ms\": null") != std::string::npos);
    assert(absent_json.find("\"clock_drift_bounded\": null") != std::string::npos);
    assert(std::isnan(summary.latch_uncertainty_ms));
    assert(contains(frame_timing_summary_line(summary), " latch_uncertainty_ms=na "));
    std::remove(path.c_str());
    assert(!write_fixture("/nonexistent-dir/summary.json", frame_timing_summary_json(summary)));
    check_frame_timing(rows, true, 5, 244, 500, clock);
    const std::string csv_path = "/tmp/tdm_frame_loop.csv";
    assert(write_fixture(csv_path, frame_timing_csv(rows, 5)));
    std::ifstream csv(csv_path.c_str());
    std::string line;
    std::getline(csv, line);
    std::getline(csv, line);
    assert(line.substr(line.size() - 18) == ",5.999880,0.756120");
    std::getline(csv, line);
    std::getline(csv, line);
    assert(line.substr(line.size() - 11) == ",45.999080,");
    check_csv_round_trip(csv_path, rows);
    std::remove(csv_path.c_str());
    rows.resize(1);
    rows[0].camera_timestamp_ns += 2000000ULL;
    summary = check_frame_timing(rows, false, 5, 244, 500, clock);
    assert(write_fixture(path, frame_timing_summary_json(summary)));
    std::ifstream suspect_input(path.c_str());
    const std::string suspect_json((std::istreambuf_iterator<char>(suspect_input)), std::istreambuf_iterator<char>());
    assert(suspect_json.find("\"timestamp_meaning_suspect\": true") != std::string::npos);
    assert(suspect_json.find("timestamp meaning is not the exposure start; slack checks are not trustworthy") != std::string::npos);
    std::remove(path.c_str());
}

// B199: an FSM schedule gives each frame its own settle: the frame sleeps it after its DAC write and its row records it.
// The loop is sequential also when overlap was requested (in overlap the trigger also waits for the previous frame's
// transfer, so a short settle would not be the real wait): the steps are the constant-settle sequential loop's, and the
// summary says sequential, overlap requested, with the schedule as the fallback reason.
void check_schedule_settle(bool overlap)
{
    const std::size_t count = 5;
    const int settles[] = {3, 20, 0, 7, 1000};
    FrameLoopOptions config = options(overlap);
    config.frame_settle_ms.assign(settles, settles + count);
    FakeIO io(count);
    std::vector<FrameTiming> rows;
    assert(run_frame_loop(count, config, io, rows));
    assert(io.finishes == 1 && io.finished_ok && io.held.empty() && rows.size() == count);
    assert((io.written == std::vector<std::size_t>{0, 1, 2, 3, 4}));
    FakeIO constant(count);
    std::vector<FrameTiming> constant_rows;
    assert(run_frame_loop(count, options(false), constant, constant_rows));
    assert(io.events == constant.events);   // the sequential loop's order, whatever overlap said
    for (std::size_t k = 0; k < count; ++k) {
        assert(rows[k].settle_ms == settles[k] && constant_rows[k].settle_ms == -1);
        assert(near(rows[k].trigger_start_ms - rows[k].dac_done_ms, settles[k]));   // exactly the frame's sleep
        if (k > 0)
            assert(rows[k].dac_start_ms >= rows[k - 1].written_ms);   // no move before the previous frame is saved
    }
    assert(!io.saved_options.overlap && io.saved_options.requested_overlap == overlap);
    assert(io.saved_options.fallback_reason == (overlap ? fsm_schedule_sequential_reason : ""));
    assert(io.saved_options.frame_settle_ms == config.frame_settle_ms);
    FrameTimingSummary summary = check_frame_timing(rows, io.saved_options, fake_clock());
    assert(!summary.suspect && summary.unsettled_frames == 0 && summary.frames == count && summary.overlap_violations == 0);
    assert(summary.settle_per_frame && summary.settle_ms_min == 0 && summary.settle_ms_max == 1000);
    std::string json = summary_json(summary);
    assert(contains(json, "\"settle_ms\": null,\n  \"settle_ms_min\": 0,\n  \"settle_ms_max\": 1000,\n  \"exposure_us\""));
    assert(contains(json, "\"mode\": \"sequential\""));
    assert(contains(json, std::string("\"requested_mode\": \"") + (overlap ? "overlap" : "sequential") + "\""));
    assert(contains(json, overlap ? "\"fallback_reason\": \"FSM schedule: sequential loop" : "\"fallback_reason\": null"));
    // The constant run's summary is the old one: settle_ms, no range keys.
    const FrameTimingSummary constant_summary = check_frame_timing(constant_rows, constant.saved_options, fake_clock());
    assert(!constant_summary.settle_per_frame && !constant_summary.suspect);
    const std::string constant_json = summary_json(constant_summary);
    assert(contains(constant_json, "\"settle_ms\": 5,\n  \"exposure_us\"") && !contains(constant_json, "settle_ms_min"));
    // The CSV records each frame's settle; it reads back per frame and re-checks to the same verdict.
    const std::string path = "/tmp/tdm_frame_loop_schedule_" + std::to_string(getpid()) + ".csv";
    std::string error;
    assert(write_fixture(path, frame_timing_csv(rows, config.settle_ms)));
    std::ifstream input(path.c_str());
    std::string line;
    std::getline(input, line);
    for (std::size_t k = 0; k < count; ++k) {
        std::getline(input, line);
        assert(line.compare(0, 4 + std::to_string(k).size() + std::to_string(settles[k]).size(),
                            "2," + std::to_string(k) + "," + std::to_string(settles[k]) + ",") == 0);
    }
    std::vector<FrameTiming> read;
    int settle = 0;
    assert(read_frame_timing_csv(path, read, settle, error) && settle == -1 && read.size() == count);
    for (std::size_t k = 0; k < count; ++k)
        assert(read[k].settle_ms == settles[k]);
    const FrameClockMapping clock = fake_clock();
    summary = recheck_frame_timing(read, false, settle, config.exposure_us, config.margin_us, clock.first, clock.last);
    assert(!summary.suspect && summary.unsettled_frames == 0 && summary.settle_ms_min == 0 && summary.settle_ms_max == 1000);
    std::remove(path.c_str());
}

// A settle per frame that does not fit the frames is refused before any DAC write.
void check_schedule_refused()
{
    for (bool overlap : {false, true}) {
        for (int kind = 0; kind < 2; ++kind) {
            FrameLoopOptions config = options(overlap);
            config.frame_settle_ms = kind == 0 ? std::vector<int>{5, 5, 5} : std::vector<int>{5, -1, 5, 5};
            FakeIO io(4);
            std::vector<FrameTiming> rows;
            char log_template[] = "/tmp/tdm_frame_loop_stderr_XXXXXX";
            const int log_fd = mkstemp(log_template);
            const std::string log_path = log_template;
            std::fflush(stderr);
            const int saved_stderr = dup(2);
            assert(log_fd >= 0 && saved_stderr >= 0 && dup2(log_fd, 2) == 2);
            const bool completed = run_frame_loop(4, config, io, rows);
            std::fflush(stderr);
            assert(dup2(saved_stderr, 2) == 2 && close(saved_stderr) == 0 && close(log_fd) == 0);
            std::ifstream log_input(log_path.c_str());
            const std::string logged((std::istreambuf_iterator<char>(log_input)), std::istreambuf_iterator<char>());
            std::remove(log_path.c_str());
            assert(logged == (kind == 0 ? "FSM schedule: 3 settle values for 4 frames: nothing moved\n"
                                        : "FSM schedule: a negative settle: nothing moved\n"));
            assert(!completed && io.finishes == 1 && !io.finished_ok && rows.empty() && io.written.empty());
            assert((io.events == std::vector<std::string>{"save_timing", "stop"}));
        }
    }
}

// The unsettled check uses each row's own settle: a frame exposed 3 ms after its DAC write is unsettled with a 5 ms
// settle of its own and settled with a 2 ms one, whatever the run's settle; rows without their own keep the run's.
void check_schedule_unsettled()
{
    // check_timing's clock: exposure k starts at about 6 + 20 k ms (0.2 ms after its trigger start), uncertainty
    // about 0.1 ms.
    FrameClockLatch first, last;
    first.valid = last.valid = true;
    first.camera_ns = 1000000000ULL;
    first.host_before_ms = -0.1;
    first.host_after_ms = 0.1;
    last.camera_ns = 1100000000ULL;
    last.host_before_ms = 99.8;
    last.host_after_ms = 100.2;
    const FrameClockMapping clock = frame_clock_mapping(first, last);
    auto rows = synthetic_rows();
    for (FrameTiming& row : rows)
        row.dac_done_ms = row.trigger_start_ms + 0.2 - 3;   // each exposure starts 3 ms after its DAC write
    assert(check_frame_timing(rows, false, 2, 244, 500, clock).unsettled_frames == 0);
    assert(check_frame_timing(rows, false, 5, 244, 500, clock).unsettled_frames == 3);
    rows[1].settle_ms = 2;
    auto summary = check_frame_timing(rows, false, 5, 244, 500, clock);
    assert(summary.unsettled_frames == 2 && (summary.unsettled_images == std::vector<std::size_t>{0, 2}));
    assert(summary.settle_per_frame && summary.settle_ms_min == 2 && summary.settle_ms_max == 2);
    rows[0].settle_ms = 5;
    rows[2].settle_ms = 0;
    summary = check_frame_timing(rows, false, 2, 244, 500, clock);
    assert(summary.unsettled_frames == 1 && summary.unsettled_images == std::vector<std::size_t>{0});
    assert(summary.suspect && summary.settle_ms_min == 0 && summary.settle_ms_max == 5);
    // The same settle in every row's own field: the verdict of the constant run.
    for (int settle : {2, 5}) {
        auto constant = synthetic_rows(), own = synthetic_rows();
        for (std::size_t k = 0; k < constant.size(); ++k) {
            constant[k].dac_done_ms = own[k].dac_done_ms = constant[k].trigger_start_ms + 0.2 - 3;
            own[k].settle_ms = settle;
        }
        const auto a = check_frame_timing(constant, true, settle, 244, 500, clock);
        const auto b = check_frame_timing(own, true, 99, 244, 500, clock);
        assert(a.suspect == b.suspect && a.unsettled_images == b.unsettled_images);
    }
}

// A stop arriving during frame acquisition saves that frame, returns every buffer and finishes
// partial timing. In overlap a speculative next DAC row is allowed, but never another trigger.
void check_stop(bool overlap)
{
    FakeIO io(5);
    FrameLoopOptions config = options(overlap);
    bool delivered = false;
    config.stop_requested = [&]() {
        if (!delivered && std::find(io.events.begin(), io.events.end(), "trigger1") != io.events.end()) {
            delivered = true;
            return true; // Even a one-shot stop request must be latched until finish.
        }
        return false;
    };
    std::vector<FrameTiming> rows;
    assert(!run_frame_loop(5, config, io, rows));
    assert(io.finishes == 1 && !io.finished_ok && io.held.empty());
    assert((io.written == std::vector<std::size_t>{0, 1}));
    assert(io.pushes[0] == 1 && io.pushes[1] == 1 && io.pushes[2] == 0);
    assert(std::find(io.events.begin(), io.events.end(), "trigger2") == io.events.end());
    assert(io.saved.size() == rows.size() && rows[1].written_ms >= 0);
    assert(position(io, "push1") < position(io, "save_timing"));
    assert(position(io, "save_timing") < position(io, "stop"));
    io.events.clear(); io.written.clear(); io.pushes.assign(5, 0); io.time = io.ready = 0;
    assert(run_frame_loop(5, config, io, rows)); // The previous loop's stop latch must be fresh.
    assert(io.finishes == 2 && io.held.empty() && io.written.size() == 5 && rows.size() == 5);
    FakeIO idle(5);
    config.stop_requested = []() { return true; };
    assert(!run_frame_loop(5, config, idle, rows));
    assert(rows.empty() && idle.held.empty() && idle.finishes == 1);
    assert((idle.events == std::vector<std::string>{"save_timing", "stop"}));
}

// The generic loop has no retained rows, held buffer or command index when reused on one IO.
// Production uses a new adapter (and hence clock/latches) for each run on the same connection.
void check_repeated_loops(bool overlap)
{
    FakeIO io(3);
    std::vector<FrameTiming> rows;
    const auto config = options(overlap);
    assert(run_frame_loop(3, config, io, rows));
    const auto first = rows;
    assert(io.held.empty());
    io.events.clear(); io.written.clear(); io.pushes.assign(3, 0);
    io.time = 0; io.ready = 0;
    assert(run_frame_loop(3, config, io, rows));
    assert(io.finishes == 2 && io.held.empty() && rows.size() == first.size());
    for (std::size_t k = 0; k < rows.size(); ++k) {
        assert(rows[k].image_index == k && rows[k].dac_start_ms == first[k].dac_start_ms);
        assert(rows[k].buffer_ms == first[k].buffer_ms && rows[k].written_ms == first[k].written_ms);
        assert(rows[k].camera_timestamp_ns == first[k].camera_timestamp_ns && io.pushes[k] == 1);
    }
}

// B425, rules 4: the trigger-spacing rule (pipelined scans only), the sync-lost key and the new JSON keys.
// Rows whose trigger k starts `gaps[k]` ms after call k - 1 returned; each call takes 0.3 ms, each exposure starts
// 0.2 ms into its call, 5.1 ms after its DAC write: settled, no overlap violation, spacing deviation 0.
std::vector<FrameTiming> spaced_rows(const std::vector<double>& gaps)
{
    std::vector<FrameTiming> rows(gaps.size() + 1);
    double start = 10;
    for (std::size_t k = 0; k < rows.size(); ++k) {
        if (k > 0)
            start = rows[k - 1].trigger_done_ms + gaps[k - 1];
        rows[k].image_index = k;
        rows[k].frame_id = 100 + k;
        rows[k].trigger_start_ms = start;
        rows[k].trigger_done_ms = start + 0.3;
        rows[k].camera_timestamp_ns = static_cast<std::uint64_t>(std::llround((start + 0.2) * 1000000));
        rows[k].dac_done_ms = start - 5.1;
        rows[k].dac_start_ms = rows[k].dac_done_ms - 1;
        rows[k].buffer_ms = start + 14;
        rows[k].written_ms = start + 15;
    }
    return rows;
}

void check_rules_4()
{
    static_assert(frame_timing_rules_recheck_below <= frame_timing_rules_version, "re-check bound above the rules");
    assert(frame_timing_rules_recheck_below == 3 && frame_trigger_spacing_tolerance_ms == 0.002);
    // (a) The default call: not pipelined, every new key at its empty value, in its place.
    auto rows = synthetic_rows();
    FrameTimingSummary summary = check_frame_timing(rows, true, 5, 244, 500);
    assert(!summary.pipelined && std::isnan(summary.trigger_spacing_ms) && summary.pipeline_fallback_reason.empty());
    assert(summary.trigger_spacing_violations == 0 && summary.sync_lost_image == -1 && !summary.suspect);
    std::string json = summary_json(summary);
    assert(contains(json, "\"margin_us\": 500,\n  \"pipelined\": false,\n  \"trigger_spacing_ms\": null,\n"
                          "  \"pipeline_fallback_reason\": null,\n  \"frames\": 3,"));
    assert(contains(json, "\"overlap_violations\": 0,\n  \"trigger_spacing_violations\": 0,\n  \"negative_slack_frames\""));
    assert(contains(json, "\"dac_write_failed\": false,\n  \"sync_lost_at_image\": null,\n  \"clock_offset_ms\""));
    assert(contains(json, "\"dac_retry_images\": []\n}"));
    // (b) Pipelined at the rig's frame period: gaps of exactly the spacing pass; 12.371 ms is a violation; 12.3725 ms
    // is inside the CSV-rounding tolerance.
    const double spacing = 12.374;
    rows = spaced_rows({12.374, 12.374, 12.374});
    summary = check_frame_timing(rows, true, 5, 244, 500, FrameClockMapping(), true, spacing);
    assert(summary.pipelined && near(summary.trigger_spacing_ms, spacing) && summary.trigger_spacing_violations == 0);
    assert(!summary.suspect && near(summary.spacing_dev_max_ms, 0) && summary.overlap_violations == 0);
    json = summary_json(summary);
    assert(contains(json, "\"pipelined\": true,\n  \"trigger_spacing_ms\": 12.374000,\n  \"pipeline_fallback_reason\": null,"));
    assert(contains(json, "\"verdict\": \"ok\""));
    rows = spaced_rows({12.374, 12.371, 12.374});
    summary = check_frame_timing(rows, true, 5, 244, 500, FrameClockMapping(), true, spacing);
    assert(summary.trigger_spacing_violations == 1 && summary.suspect && near(summary.spacing_dev_max_ms, 0));
    assert(contains(summary_json(summary), "\"trigger_spacing_violations\": 1,") &&
           contains(summary_json(summary), "\"verdict\": \"suspect\""));
    rows = spaced_rows({12.374, 12.3725, 12.374});
    summary = check_frame_timing(rows, true, 5, 244, 500, FrameClockMapping(), true, spacing);
    assert(summary.trigger_spacing_violations == 0 && !summary.suspect);
    // (c) Not pipelined (spacing NaN, 0 or negative, or a sequential scan): no rule, whatever the gaps.
    rows = spaced_rows({7.0, 8.0, 12.371});   // each short of the spacing, none an overlap violation
    for (double none : {static_cast<double>(NAN), 0.0, -12.374}) {
        summary = check_frame_timing(rows, true, 5, 244, 500, FrameClockMapping(), true, none);
        assert(!summary.pipelined && summary.trigger_spacing_violations == 0 && !summary.suspect);
        assert(contains(summary_json(summary), "\"pipelined\": false,\n  \"trigger_spacing_ms\": null,"));
    }
    summary = check_frame_timing(rows, false, 5, 244, 500, FrameClockMapping(), true, spacing);
    assert(!summary.pipelined && std::isnan(summary.trigger_spacing_ms) && summary.trigger_spacing_violations == 0);
    assert(!summary.suspect);
    // A row that did not arrive is not compared (the spacing rule sits with the spacing check, on arrived frames).
    rows = spaced_rows({12.374, 7.0, 12.374});
    rows[2].buffer_ms = rows[2].written_ms = -1;
    summary = check_frame_timing(rows, true, 5, 244, 500, FrameClockMapping(), true, spacing);
    assert(summary.trigger_spacing_violations == 0 && summary.suspect);
    // (d) A frame that lost its sync: its index, suspect; only the first one counts.
    rows = spaced_rows({12.374, 12.374, 12.374});
    rows[2].sync_lost = true;
    rows[2].written_ms = rows[3].buffer_ms = rows[3].written_ms = -1;
    summary = check_frame_timing(rows, true, 5, 244, 500, FrameClockMapping(), false, spacing);
    assert(summary.sync_lost_image == 2 && summary.suspect && summary.frames == 3);
    assert(contains(summary_json(summary), "\"dac_write_failed\": false,\n  \"sync_lost_at_image\": 2,\n"));
    rows[2].written_ms = 30;   // even a complete, written scan: a sync loss alone makes it suspect
    rows[3].buffer_ms = rows[3].written_ms = 40;
    rows[3].sync_lost = true;
    summary = check_frame_timing(rows, true, 5, 244, 500, FrameClockMapping(), true, spacing);
    assert(summary.sync_lost_image == 2 && summary.suspect && summary.trigger_spacing_violations == 0);
    // The options wrapper: the spacing and the fallback reason only for overlap.
    FrameLoopOptions config = options(true, spacing);
    rows = spaced_rows({12.374, 12.371});
    summary = check_frame_timing(rows, config);
    assert(summary.pipelined && summary.trigger_spacing_violations == 1);
    config = options(true);
    config.pipeline_fallback_reason = "camera reports no SensorReadoutTime or ResultingFrameRate";
    summary = check_frame_timing(rows, config);
    assert(!summary.pipelined && summary.pipeline_fallback_reason == config.pipeline_fallback_reason);
    assert(contains(summary_json(summary), "\"pipeline_fallback_reason\": \"camera reports no SensorReadoutTime or "
                                           "ResultingFrameRate\",\n  \"frames\""));
    config = options(false, spacing);
    config.pipeline_fallback_reason = "ignored";
    summary = check_frame_timing(rows, config);
    assert(!summary.pipelined && summary.pipeline_fallback_reason.empty() && summary.trigger_spacing_violations == 0);
    // recheck_frame_timing passes the spacing through.
    const FrameClockMapping clock = fake_clock();
    rows = spaced_rows({12.374, 12.371});
    summary = recheck_frame_timing(rows, true, 5, 244, 500, clock.first, clock.last, spacing);
    assert(summary.pipelined && summary.trigger_spacing_violations == 1);
    summary = recheck_frame_timing(rows, true, 5, 244, 500, clock.first, clock.last);
    assert(!summary.pipelined && summary.trigger_spacing_violations == 0);
}

constexpr double rig_spacing_ms = 12.374;   // the rig camera's frame period at 2048 x 2048 Mono8 (B258)

// The camera frame period and the live sync check, as pure functions.
void check_trigger_spacing()
{
    std::string reason = "stale";
    // 1 / 80.8146 Hz is 12374.002 us: the rate's own rounding.
    assert(std::abs(frame_trigger_spacing_ms(12374, 80.8146, reason) - 12.374) < 0.0005 && reason.empty());
    assert(frame_trigger_spacing_ms(12374, 80.8146, reason) >= frame_pipeline_min_spacing_ms);
    // Full sensor: the link limit (ResultingFrameRate) is longer than the readout.
    assert(std::abs(frame_trigger_spacing_ms(12421, 71.053, reason) - 14.074) < 0.0005 && reason.empty());
    // Smaller ROIs keep the in-order loop.
    assert(std::isnan(frame_trigger_spacing_ms(6306, 158.579, reason)));
    assert(reason == "camera frame period 6.306 ms is below 12.000 ms");
    assert(std::isnan(frame_trigger_spacing_ms(1755, 569.8, reason)));
    assert(reason == "camera frame period 1.755 ms is below 12.000 ms");
    assert(near(frame_trigger_spacing_ms(12000, 1e6 / 12000, reason), 12.0) && reason.empty());
    for (const auto& nodes : {std::make_pair(static_cast<double>(NAN), 80.8146), std::make_pair(12374.0, 0.0),
                              std::make_pair(-12374.0, 80.8146), std::make_pair(12374.0, -80.8146),
                              std::make_pair(0.0, 80.8146), std::make_pair(12374.0, static_cast<double>(NAN)),
                              std::make_pair(static_cast<double>(INFINITY), 80.8146)}) {
        assert(std::isnan(frame_trigger_spacing_ms(nodes.first, nodes.second, reason)));
        assert(reason == "camera reports no SensorReadoutTime or ResultingFrameRate");
    }
    assert(std::isnan(frame_trigger_spacing_ms(2e6, 0.4, reason)));
    assert(reason == "camera frame period 2500.000 ms is above 1000 ms");
    assert(near(frame_trigger_spacing_ms(1e6, 1.0, reason), 1000) && reason.empty());

    // frame_sync_error: previous exposure at 0.2 ms; the row's call [12.674, 12.974] ms: interval [12.374, 12.974].
    FrameTiming previous, row;
    previous.frame_id = 41;
    previous.trigger_start_ms = 0;
    previous.trigger_done_ms = 0.3;
    previous.camera_timestamp_ns = 200000;
    row.frame_id = 42;
    row.trigger_start_ms = 12.674;
    row.trigger_done_ms = 12.974;
    auto at = [&](double spacing_ms) {
        row.camera_timestamp_ns = previous.camera_timestamp_ns + static_cast<std::uint64_t>(std::llround(spacing_ms * 1e6));
        return frame_sync_error(previous, row);
    };
    for (double inside : {12.6, 12.374, 12.974, 12.374 - 1.9, 12.974 + 1.9})
        assert(at(inside).empty());
    assert(at(12.374 - 2.1) == "camera spacing 10.274 ms outside the trigger interval [12.374, 12.974] ms");
    assert(at(12.974 + 2.1) == "camera spacing 15.074 ms outside the trigger interval [12.374, 12.974] ms");
    at(12.6);
    row.frame_id = 41;
    assert(frame_sync_error(previous, row) == "camera frame id 41 after 41");
    row.frame_id = 43;
    assert(frame_sync_error(previous, row) == "camera frame id 43 after 41");
    row.frame_id = 40;
    assert(frame_sync_error(previous, row) == "camera frame id 40 after 41");
    row.frame_id = 42;
    assert(frame_sync_error(previous, row).empty());

    // A1, the hole: plan check table, 0.2 ms row. Call 11 stalled 12.566 ms before its exposure started (12.689 ms
    // call); trigger 12 (call 12.689 + 12.374 after its start, 0.341 ms) was dropped, so the frame popped as 12 is
    // trigger 13's, started 0.271 ms into a call 12.374 ms after call 12 returned (the spacing rule alone).
    FrameTiming eleven, twelve, thirteen;
    eleven.frame_id = 111;
    eleven.trigger_start_ms = 0;
    eleven.trigger_done_ms = 12.689;
    eleven.camera_timestamp_ns = 12566000;
    twelve.frame_id = 112;   // a drop leaves no id gap
    twelve.trigger_start_ms = eleven.trigger_done_ms + rig_spacing_ms;
    twelve.trigger_done_ms = twelve.trigger_start_ms + 0.341;
    thirteen.trigger_start_ms = twelve.trigger_done_ms + rig_spacing_ms;
    thirteen.trigger_done_ms = thirteen.trigger_start_ms + 0.391;
    twelve.camera_timestamp_ns = static_cast<std::uint64_t>(std::llround((thirteen.trigger_start_ms + 0.271) * 1e6));
    // The window [10.374, 27.404] ms holds the shifted frame (25.483 ms): without `next` the check passes it ...
    assert(frame_sync_error(eleven, twelve).empty());
    assert(std::abs(camera_delta_ms(twelve.camera_timestamp_ns, eleven.camera_timestamp_ns) - 25.483) < 0.0005);
    // ... with the row of call 13, made 12.374 ms after call 12 returned, it is refused as ambiguous.
    assert(frame_sync_error(eleven, twelve, &thirteen) ==
           "the previous trigger call took 12.689 ms: this frame cannot be told from the next one");
    // The schedule guard would have started call 13 at least 12.689 + 4.5 ms after call 12 returned: no ambiguity,
    // and the frame of trigger 13 is then outside the window.
    thirteen.trigger_start_ms = twelve.trigger_done_ms + 12.689 + 2 * frame_sync_tolerance_ms + frame_sync_guard_ms;
    assert(frame_sync_error(eleven, twelve, &thirteen).empty());   // its timestamp is still the old one
    twelve.camera_timestamp_ns = static_cast<std::uint64_t>(std::llround((thirteen.trigger_start_ms + 0.271) * 1e6));
    assert(contains(frame_sync_error(eleven, twelve, &thirteen), "outside the trigger interval [12.374, 25.404] ms"));
    thirteen.trigger_start_ms -= 0.501;   // 3.999 ms of distance: ambiguous
    assert(contains(frame_sync_error(eleven, twelve, &thirteen), "cannot be told from the next one"));
    // The id test comes first.
    twelve.frame_id = 113;
    assert(frame_sync_error(eleven, twelve, &thirteen) == "camera frame id 113 after 111");

    assert(frame_sync_message(12, "why") == "frame i012 arrived out of step with its trigger (why): a trigger was "
                                            "dropped or a frame was lost; frames from i012 on were not saved");
    assert(frame_sync_message(1234, "x").find("frame i1234 arrived") == 0);
    std::vector<FrameTiming> recorded(3);
    recorded[1].trigger_start_ms = 20;
    assert(frame_sync_next(recorded, 0) == &recorded[1] && frame_sync_next(recorded, 1) == NULL);
    assert(frame_sync_next(recorded, 2) == NULL && frame_sync_next(recorded, 5) == NULL);
}

// I1 (spacing, settle), I9 (the schedule guard) and I5 (no DAC write during an exposure) on the rows of the first
// `called` trigger calls of a pipelined loop.
void check_pipelined_schedule(const std::vector<FrameTiming>& rows, const FrameLoopOptions& config, std::size_t called)
{
    assert(2 * frame_sync_tolerance_ms + frame_sync_guard_ms == 4.5);
    for (std::size_t k = 0; k < called; ++k) {
        assert(rows[k].trigger_start_ms >= rows[k].dac_done_ms + config.settle_ms - 1e-9);
        if (k > 0)
            assert(rows[k].trigger_start_ms >= rows[k - 1].trigger_done_ms + config.trigger_spacing_ms - 1e-9);
        if (k > 1)
            assert(rows[k].trigger_start_ms >= rows[k - 1].trigger_done_ms +
                                               (rows[k - 2].trigger_done_ms - rows[k - 2].trigger_start_ms) + 4.5 - 1e-9);
        if (k + 1 < rows.size())
            assert(rows[k + 1].dac_start_ms >=
                   rows[k].trigger_done_ms + (config.exposure_us + config.margin_us) / 1000 - 1e-9);
    }
}

// The pipelined loop's events: dac0; per frame k sleep, trigger k, sleep (exposure + margin), DAC k + 1, then frame 0
// in iteration 0 and frame k - 1 from iteration 2 on; the last frame after the loop.
std::vector<std::string> pipelined_events(std::size_t count)
{
    std::vector<std::string> expected;
    auto take = [&expected](std::size_t j) {
        const std::string n = std::to_string(j);
        const std::string steps[] = {"pop" + n, "write" + n, "progress" + n, "push" + n};
        expected.insert(expected.end(), steps, steps + 4);
    };
    if (count)
        expected.push_back("dac0");
    for (std::size_t k = 0; k < count; ++k) {
        const std::string steps[] = {"sleep_until", "trigger" + std::to_string(k), "sleep_until"};
        expected.insert(expected.end(), steps, steps + 3);
        if (k + 1 < count)
            expected.push_back("dac" + std::to_string(k + 1));
        if (k == 0)
            take(0);
        else if (k >= 2)
            take(k - 1);
    }
    if (count >= 2)
        take(count - 1);
    expected.push_back("save_timing");
    expected.push_back("stop");
    return expected;
}

void check_pipelined_success(std::size_t count)
{
    FakeIO io(count);
    std::vector<FrameTiming> rows;
    const FrameLoopOptions config = options(true, rig_spacing_ms);
    assert(run_frame_loop(count, config, io, rows));
    assert(io.saved_options.overlap && near(io.saved_options.trigger_spacing_ms, rig_spacing_ms));
    assert(io.saved_options.pipeline_fallback_reason.empty());
    assert(io.finishes == 1 && io.finished_ok && io.held.empty() && io.in_flight.empty());
    assert(io.saved.size() == count && io.written.size() == count && rows.size() == count);
    for (std::size_t k = 0; k < count; ++k) {
        assert(io.written[k] == k && io.pushes[k] == 1 && !rows[k].sync_lost);
        assert(rows[k].written_ms >= rows[k].buffer_ms && rows[k].frame_id == 10 + k);
    }
    check_pipelined_schedule(rows, config, count);
    if (count > 1)
        assert(position(io, "pop0") < position(io, "trigger1"));   // I2, the anchor
    for (std::size_t k = 2; k < count; ++k)   // one behind: frame k - 1 is popped after trigger k and DAC k + 1
        assert(position(io, "trigger" + std::to_string(k)) < position(io, "pop" + std::to_string(k - 1)));
    for (std::size_t k = 2; k + 1 < count; ++k)
        assert(position(io, "dac" + std::to_string(k + 1)) < position(io, "pop" + std::to_string(k - 1)));
    assert(io.events == pipelined_events(count));
    if (count == 5) {
        const std::vector<std::string> head = {"dac0", "sleep_until", "trigger0", "sleep_until", "dac1", "pop0",
            "write0", "progress0", "push0", "sleep_until", "trigger1", "sleep_until", "dac2", "sleep_until", "trigger2",
            "sleep_until", "dac3", "pop1", "write1"};
        assert(std::equal(head.begin(), head.end(), io.events.begin()));
        const std::vector<std::string> tail = {"pop4", "write4", "progress4", "push4", "save_timing", "stop"};
        assert(std::equal(tail.begin(), tail.end(), io.events.end() - tail.size()));
    }
    const FrameTimingSummary summary = check_frame_timing(rows, io.saved_options, fake_clock());
    assert(!summary.suspect && summary.frames == count && summary.pipelined);
    assert(near(summary.trigger_spacing_ms, rig_spacing_ms) && summary.trigger_spacing_violations == 0);
    assert(summary.sync_lost_image == -1 && summary.overlap_violations == 0 && summary.unsettled_frames == 0);
    const std::string json = summary_json(summary);
    assert(contains(json, "\"pipelined\": true,\n  \"trigger_spacing_ms\": 12.374000,\n  \"pipeline_fallback_reason\": null,"));
    assert(contains(json, "\"trigger_spacing_violations\": 0,") && contains(json, "\"sync_lost_at_image\": null,"));
}

// The steady period (trigger start to trigger start, from frame 2 on) of a loop on the fake camera with the exposure
// counted before the 12 ms transfer, settle 5 ms.
double steady_period_ms(double exposure_us, double spacing)
{
    const std::size_t count = 9;
    FakeIO io(count);
    io.transfer_ms = 12;
    io.exposure_ms = exposure_us / 1000;
    FrameLoopOptions config = options(true, spacing);
    config.exposure_us = exposure_us;
    std::vector<FrameTiming> rows;
    assert(run_frame_loop(count, config, io, rows) && io.written.size() == count);
    const double period = rows[count - 1].trigger_start_ms - rows[count - 2].trigger_start_ms;
    for (std::size_t k = 3; k < count; ++k)
        assert(std::abs(rows[k].trigger_start_ms - rows[k - 1].trigger_start_ms - period) < 1e-6);
    if (std::isfinite(spacing))
        check_pipelined_schedule(rows, config, count);
    return period;
}

void check_pipelined_period()
{
    // Camera-limited: the spacing after the 0.28 ms call.
    assert(near(steady_period_ms(244, rig_spacing_ms), rig_spacing_ms + 0.28));
    // Chain-limited: exposure + margin + DAC + settle + call; the in-order loop waits the exposure and the transfer.
    const double pipelined = steady_period_ms(11750, rig_spacing_ms);
    const double in_order = steady_period_ms(11750, NAN);
    assert(near(pipelined, 11.75 + 0.5 + 1.18 + 5 + 0.28) && near(in_order, 11.75 + 12 + 0.28));
    assert(pipelined + 5 <= in_order);
}

// The camera drops trigger 2 (12.654 ms after trigger 1, below its 13.5 ms): the frame popped as 2 is trigger 3's,
// caught by the sync check before it is written. A drop of the last trigger leaves the final pop to time out.
void check_pipelined_drop()
{
    FakeIO io(5);
    io.camera_min_spacing_ms = 13.5;
    std::vector<FrameTiming> rows;
    assert(!run_frame_loop(5, options(true, rig_spacing_ms), io, rows));
    assert(near(io.images[1].start - io.images[0].start, 13.68) && io.images[1].id == 11);   // after the anchor's pop
    assert(near(rows[2].trigger_done_ms - rows[1].trigger_done_ms, 12.654) && io.images[2].id == 0);   // dropped
    assert(io.images[3].id == 12);   // no id gap
    assert(io.finishes == 1 && !io.finished_ok && io.held.empty());
    assert((io.written == std::vector<std::size_t>{0, 1}));
    assert(!rows[0].sync_lost && !rows[1].sync_lost && rows[2].sync_lost);
    assert(rows[2].buffer_ms >= 0 && rows[2].written_ms == -1 && rows[2].frame_id == 12);
    for (const char* event : {"write2", "write3", "write4", "trigger4"})
        assert(std::find(io.events.begin(), io.events.end(), event) == io.events.end());
    assert(io.pushes[3] == 1 && io.pushes[2] == 0 && io.pushes[4] == 0);   // trigger 3's frame went back unwritten
    const FrameTimingSummary summary = check_frame_timing(rows, io.saved_options, fake_clock(), false);
    assert(summary.suspect && summary.sync_lost_image == 2 && summary.trigger_spacing_violations == 0);
    assert(contains(summary_json(summary), "\"sync_lost_at_image\": 2,"));
    // What the program reports (AcquisitionFrameIO::finish).
    assert(frame_sync_message(2, frame_sync_error(rows[1], rows[2], frame_sync_next(rows, 2))) ==
           "frame i002 arrived out of step with its trigger (camera spacing 25.308 ms outside the trigger interval "
           "[12.374, 12.934] ms): a trigger was dropped or a frame was lost; frames from i002 on were not saved");

    for (std::size_t count : {1, 2, 5}) {
        FakeIO last(count);
        last.drop_at = static_cast<int>(count - 1);
        assert(!run_frame_loop(count, options(true, rig_spacing_ms), last, rows));
        assert(last.finishes == 1 && !last.finished_ok && last.held.empty() && rows.size() == count);
        assert(last.written.size() == count - 1 && rows[count - 1].buffer_ms < 0 && !rows[count - 1].sync_lost);
        for (std::size_t k = 0; k + 1 < count; ++k)
            assert(last.written[k] == k);
        assert(near(last.time - rows[count - 1].trigger_done_ms, 0.744 + 5000) ||
               last.time - rows[count - 1].trigger_done_ms > 5000);   // the grab timeout
    }
}

// A1: call 2 stalls 12.6 ms before the camera runs its trigger (a 12.88 ms call). The schedule guard starts trigger 4
// at least call 2 + 4.5 ms after call 3 returned, so when the camera drops trigger 3 the frame popped as 3 (trigger
// 4's) is outside frame 3's window; without the guard it would be inside and written as i003.
void check_pipelined_stalled_drop()
{
    FakeIO io(6);
    io.trigger_stall_at = 2;
    io.trigger_stall_ms = 12.6;
    io.drop_at = 3;
    const FrameLoopOptions config = options(true, rig_spacing_ms);
    std::vector<FrameTiming> rows;
    assert(!run_frame_loop(6, config, io, rows));
    const double call2 = rows[2].trigger_done_ms - rows[2].trigger_start_ms;
    assert(near(call2, 12.88));
    assert(rows[4].trigger_start_ms - rows[3].trigger_done_ms >= call2 + 4.5 - 1e-9);
    assert(io.finishes == 1 && !io.finished_ok && io.held.empty());
    assert((io.written == std::vector<std::size_t>{0, 1, 2}));
    assert(rows[3].sync_lost && rows[3].written_ms == -1 && rows[3].frame_id == 13);
    for (const char* event : {"write3", "write4", "write5", "trigger5"})
        assert(std::find(io.events.begin(), io.events.end(), event) == io.events.end());
    check_pipelined_schedule(rows, config, 5);
    assert(contains(frame_sync_error(rows[2], rows[3], frame_sync_next(rows, 3)), "outside the trigger interval"));
    const FrameTimingSummary summary = check_frame_timing(rows, io.saved_options, fake_clock(), false);
    assert(summary.suspect && summary.sync_lost_image == 3 && summary.trigger_spacing_violations == 0);
}

// The assertion behind the guard: with the guard defeated (the sleep before trigger 4 wakes at the spacing alone) the
// frame of trigger 4 fits frame 3's window, and only the ambiguity test, given the row of call 4, refuses it. Also
// when call 4 reports a failure but fires: the drain then takes frame 3 with that call's row too (calls made count,
// not calls that succeeded). Without it the FakeIO's write would see trigger 4's frame written as i003.
void check_pipelined_ambiguous()
{
    for (bool failed_call : {false, true}) {
        FakeIO io(6);
        io.trigger_stall_at = 2;
        io.trigger_stall_ms = 12.6;
        io.drop_at = 3;
        io.early_sleep = 8;   // two sleeps per iteration: the one before trigger 4
        io.early_ms = 12.88 + 4.5 - rig_spacing_ms;
        if (failed_call) {
            io.trigger_failure_at = 4;
            io.failed_trigger_fires = true;
        }
        std::vector<FrameTiming> rows;
        assert(!run_frame_loop(6, options(true, rig_spacing_ms), io, rows));
        assert(near(rows[4].trigger_start_ms - rows[3].trigger_done_ms, rig_spacing_ms));   // no guard
        assert(io.images[4].id == 13);   // trigger 4's frame came, as the 4th
        assert(frame_sync_error(rows[2], rows[3]).empty());   // the window alone would take it
        assert(frame_sync_error(rows[2], rows[3], &rows[4]) ==
               "the previous trigger call took 12.880 ms: this frame cannot be told from the next one");
        assert(io.finishes == 1 && !io.finished_ok && io.held.empty());
        assert((io.written == std::vector<std::size_t>{0, 1, 2}) && rows[3].sync_lost && rows[3].written_ms == -1);
        assert(frame_sync_next(rows, 3) == &rows[4]);   // what AcquisitionFrameIO::finish reports with
        const FrameTimingSummary summary = check_frame_timing(rows, io.saved_options, fake_clock(), false);
        assert(summary.suspect && summary.sync_lost_image == 3);
    }
}

// The same stall without a drop: the guard only stretches trigger 4; the scan completes and its timing is ok.
void check_pipelined_stall_only()
{
    FakeIO io(6);
    io.trigger_stall_at = 2;
    io.trigger_stall_ms = 12.6;
    const FrameLoopOptions config = options(true, rig_spacing_ms);
    std::vector<FrameTiming> rows;
    assert(run_frame_loop(6, config, io, rows));
    assert(io.finishes == 1 && io.finished_ok && io.held.empty() && io.in_flight.empty());
    assert((io.written == std::vector<std::size_t>{0, 1, 2, 3, 4, 5}));
    check_pipelined_schedule(rows, config, 6);
    assert(rows[4].trigger_start_ms - rows[3].trigger_done_ms >= 12.88 + 4.5 - 1e-9);   // stretched by the guard
    assert(near(rows[5].trigger_start_ms - rows[4].trigger_done_ms, rig_spacing_ms));   // and only that trigger
    const FrameTimingSummary summary = check_frame_timing(rows, io.saved_options, fake_clock());
    assert(!summary.suspect && summary.frames == 6 && summary.trigger_spacing_violations == 0);
    assert(summary.sync_lost_image == -1 && near(summary.spacing_dev_max_ms, 0));
}

// A stop after trigger 1: the frames in flight (0 and 1) are checked and saved, no trigger 2; the IO runs again.
void check_pipelined_stop()
{
    FakeIO io(5);
    FrameLoopOptions config = options(true, rig_spacing_ms);
    bool delivered = false;
    config.stop_requested = [&]() {
        if (!delivered && std::find(io.events.begin(), io.events.end(), "trigger1") != io.events.end()) {
            delivered = true;
            return true;   // latched until finish
        }
        return false;
    };
    std::vector<FrameTiming> rows;
    assert(!run_frame_loop(5, config, io, rows));
    assert(io.finishes == 1 && !io.finished_ok && io.held.empty() && io.in_flight.empty());
    assert((io.written == std::vector<std::size_t>{0, 1}));
    assert(io.pushes[0] == 1 && io.pushes[1] == 1 && io.pushes[2] == 0 && rows.size() == 2);
    assert(std::find(io.events.begin(), io.events.end(), "trigger2") == io.events.end());
    assert(std::find(io.events.begin(), io.events.end(), "dac2") == io.events.end());
    assert(position(io, "push1") < position(io, "save_timing"));
    io.events.clear(); io.written.clear(); io.pushes.assign(5, 0); io.time = io.ready = 0;
    assert(run_frame_loop(5, config, io, rows));   // the stop latch is the loop's own
    assert(io.finishes == 2 && io.held.empty() && io.written.size() == 5 && rows.size() == 5);
    FakeIO idle(5);
    config.stop_requested = []() { return true; };
    assert(!run_frame_loop(5, config, idle, rows));
    assert(rows.empty() && idle.held.empty() && idle.finishes == 1);
    assert((idle.events == std::vector<std::string>{"save_timing", "stop"}));
}

// I8: a spacing does not pipeline a sequential run, an FSM schedule or an invalid exposure (their loops are unchanged,
// the saved spacing NaN); overlap without a spacing runs the in-order loop and records why.
void check_pipelined_fallbacks()
{
    const std::size_t count = 4;
    FakeIO sequential(count);
    std::vector<FrameTiming> rows;
    assert(run_frame_loop(count, options(false), sequential, rows));
    FakeIO in_order(count);
    assert(run_frame_loop(count, options(true), in_order, rows));
    for (int kind = 0; kind < 3; ++kind) {
        FrameLoopOptions config = options(kind != 0, rig_spacing_ms);
        config.pipeline_fallback_reason = "stale";
        if (kind == 1)
            config.frame_settle_ms.assign(count, 5);
        if (kind == 2)
            config.exposure_us = 0;
        FakeIO io(count);
        assert(run_frame_loop(count, config, io, rows));
        assert(io.events == sequential.events && !io.saved_options.overlap);
        assert(std::isnan(io.saved_options.trigger_spacing_ms) && io.saved_options.pipeline_fallback_reason.empty());
        const FrameTimingSummary summary = check_frame_timing(rows, io.saved_options, fake_clock());
        assert(!summary.pipelined && !summary.suspect);
        assert(contains(summary_json(summary), "\"pipelined\": false,\n  \"trigger_spacing_ms\": null,\n"
                                               "  \"pipeline_fallback_reason\": null,"));
    }
    FrameLoopOptions config = options(true);
    config.pipeline_fallback_reason = "camera reports no SensorReadoutTime or ResultingFrameRate";
    FakeIO io(count);
    assert(run_frame_loop(count, config, io, rows));
    assert(io.events == in_order.events && io.saved_options.overlap);
    assert(io.saved_options.pipeline_fallback_reason == config.pipeline_fallback_reason);
    const FrameTimingSummary summary = check_frame_timing(rows, io.saved_options, fake_clock());
    assert(!summary.pipelined && !summary.suspect);
    assert(contains(summary_json(summary), "\"pipeline_fallback_reason\": \"camera reports no SensorReadoutTime or "
                                           "ResultingFrameRate\","));
}

} // namespace

int main()
{
    check_config();
    check_exposure_diagnostics();
    check_invalid_overlap_exposure();
    check_summary_context();
    check_latch_quality();
    check_slack_uncertainty();
    check_real_timing_replays();
    check_interval_mapping();
    check_interval_containment();
    check_latch_retries();
    check_wide_latch_replay();
    for (bool overlap : {false, true}) {
        check_success(overlap, 0);
        check_success(overlap, 1);
        check_success(overlap, 5);
        check_success(overlap, 5, 0.1, 20); // Transfer shorter than guard; disk longer than transfer.
        for (int kind = 0; kind < 7; ++kind) check_failure(overlap, kind);
        for (std::size_t at : {0, 2, 4}) {
            check_dac_retry(overlap, at);
            check_dac_failure(overlap, at);
        }
    }
    check_dac_summary();
    check_timing();
    check_rules_4();
    check_pipelined_replay();
    // B425: the pipelined overlap loop.
    check_trigger_spacing();
    for (std::size_t count : {0, 1, 2, 5})
        check_pipelined_success(count);
    check_pipelined_period();
    check_pipelined_drop();
    check_pipelined_stalled_drop();
    check_pipelined_stall_only();
    check_pipelined_ambiguous();
    for (int kind = 0; kind < 7; ++kind)
        check_failure(true, kind, rig_spacing_ms);
    for (std::size_t at : {0, 2, 4}) {
        check_dac_retry(true, at, rig_spacing_ms);
        check_dac_failure(true, at, rig_spacing_ms);
    }
    check_pipelined_stop();
    check_pipelined_fallbacks();
    for (bool overlap : {false, true})
        check_schedule_settle(overlap);
    check_schedule_refused();
    check_schedule_unsettled();
    for (bool overlap : {false, true}) { check_stop(overlap); check_repeated_loops(overlap); }
    return 0;
}
