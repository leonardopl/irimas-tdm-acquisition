// The JPEG XL frame format (frame_jxl.h) and the writer's queue (frame_writer.h), without a camera.
#include "frame_jxl.h"
#include "frame_writer.h"

#include <opencv2/core/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include <atomic>
#include <cassert>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <iterator>
#include <map>
#include <new>
#include <memory>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>

// Allocation failures on demand: the n-th allocation this thread makes from now on throws; 0 never. Every other
// allocation of the program (OpenCV's and libjxl's too) goes to malloc as usual.
static thread_local long fail_allocation_in = 0;

void* operator new(std::size_t size)
{
    if (fail_allocation_in > 0 && --fail_allocation_in == 0) throw std::bad_alloc();
    if (void* memory = std::malloc(size ? size : 1)) return memory;
    throw std::bad_alloc();
}
void operator delete(void* memory) noexcept { std::free(memory); }

namespace {

typedef std::vector<unsigned char> Bytes;

// A stuck queue must fail the test, not hang it.
template <typename Condition>
void wait_for(Condition condition, const char* what)
{
    const std::chrono::steady_clock::time_point deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
    while (!condition()) {
        if (std::chrono::steady_clock::now() > deadline) {
            std::fprintf(stderr, "timeout: %s\n", what);
            std::abort();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

// Offset of the first box of one of the given types in a JPEG XL container, or npos.
std::size_t box_offset(const Bytes& file, const std::vector<std::string>& types, std::size_t* length = NULL)
{
    std::size_t offset = 0;
    while (offset + 8 <= file.size()) {
        const std::size_t size = (std::size_t(file[offset]) << 24) | (std::size_t(file[offset + 1]) << 16) |
                                 (std::size_t(file[offset + 2]) << 8) | std::size_t(file[offset + 3]);
        const std::string type(reinterpret_cast<const char*>(&file[offset + 4]), 4);
        for (const std::string& wanted : types)
            if (type == wanted) {
                if (length) *length = size;
                return offset;
            }
        if (size < 8) break; // 0: the last box. No 64-bit lengths before the codestream.
        offset += size;
    }
    return std::string::npos;
}

// Encode a host-order frame, check the layout, decode it and compare with what the PGM path writes.
void check_round_trip(const cv::Mat& frame, int effort)
{
    const unsigned width = frame.cols, height = frame.rows, depth = frame.depth() == CV_8U ? 8 : 16;
    assert(frame.isContinuous() && frame.channels() == 1 && (frame.depth() == CV_8U || frame.depth() == CV_16U));
    Bytes pgm;
    assert(cv::imencode(".pgm", frame, pgm));
    const std::string header = frame_jxl::pgm_header(width, height, depth);
    const std::size_t bytes = std::size_t(width) * height * (depth / 8);
    assert(pgm.size() == header.size() + bytes && !std::memcmp(pgm.data(), header.data(), header.size()));

    Bytes file;
    std::string error = "stale";
    assert(frame_jxl::encode(frame.data, width, height, depth, effort, file, error));
    assert(error.empty() && !file.empty());
    // pgmh, uncompressed, before the first codestream box and after the signature.
    std::size_t header_box_size = 0;
    const std::size_t header_box = box_offset(file, {"pgmh"}, &header_box_size);
    const std::size_t codestream = box_offset(file, {"jxlc", "jxlp"});
    assert(header_box != std::string::npos && codestream != std::string::npos && header_box < codestream);
    assert(header_box >= 12 && !std::memcmp(file.data() + 4, "JXL ", 4));
    assert(header_box_size == 8 + header.size() && codestream == header_box + header_box_size);
    assert(!std::memcmp(file.data() + header_box + 8, header.data(), header.size()));

    unsigned decoded_width = 0, decoded_height = 0, decoded_depth = 0;
    std::string decoded_header;
    Bytes pixels;
    assert(frame_jxl::decode(file.data(), file.size(), decoded_width, decoded_height, decoded_depth,
                             decoded_header, pixels, error));
    assert(decoded_width == width && decoded_height == height && decoded_depth == depth && decoded_header == header);
    assert(pixels.size() == bytes && !std::memcmp(pixels.data(), frame.data, bytes));
    // What --restore-frames rebuilds: the stored header, then the samples big-endian as PGM has them.
    Bytes restored(decoded_header.begin(), decoded_header.end());
    if (depth == 8) restored.insert(restored.end(), pixels.begin(), pixels.end());
    else {
        for (std::size_t i = 0; i < bytes; i += 2) {
            unsigned short value;
            std::memcpy(&value, &pixels[i], 2);
            restored.push_back(static_cast<unsigned char>(value >> 8));
            restored.push_back(static_cast<unsigned char>(value & 255));
        }
    }
    assert(restored == pgm);

    // A cut file is refused, never returned as a frame.
    assert(!frame_jxl::decode(file.data(), file.size() - 7, decoded_width, decoded_height, decoded_depth,
                              decoded_header, pixels, error) && !error.empty());
}

// Both efforts the acquisition accepts (FRAME_JXL_EFFORT) are lossless.
void check_round_trip(const cv::Mat& frame)
{
    check_round_trip(frame, 1);
    check_round_trip(frame, 2);
}

void check_frame_jxl()
{
    assert(frame_jxl::pgm_header(2048, 2048, 8) == "P5\n2048 2048\n255\n");
    assert(frame_jxl::pgm_header(37, 23, 16) == "P5\n37 23\n65535\n");
    assert(frame_jxl::acquisition_effort == 2);
    assert(frame_jxl::acquisition_effort_allowed(1) && frame_jxl::acquisition_effort_allowed(2));
    assert(!frame_jxl::acquisition_effort_allowed(0) && !frame_jxl::acquisition_effort_allowed(3) &&
           !frame_jxl::acquisition_effort_allowed(7));
    // Half the hardware threads, 2 to 64; 8 when unknown.
    assert(frame_jxl::acquisition_workers(24) == 12 && frame_jxl::acquisition_workers(32) == 16 && frame_jxl::acquisition_workers(0) == 8);
    assert(frame_jxl::acquisition_workers(1) == 2 && frame_jxl::acquisition_workers(3) == 2);
    assert(frame_jxl::acquisition_workers(100) == 50 && frame_jxl::acquisition_workers(300) == 64);
    unsigned state = 12345;
    auto random = [&]() { state = state * 1664525u + 1013904223u; return state >> 8; };
    {
        cv::Mat frame(23, 37, CV_8UC1); // Odd width and height.
        for (int y = 0; y < frame.rows; ++y)
            for (int x = 0; x < frame.cols; ++x) frame.at<unsigned char>(y, x) = static_cast<unsigned char>(random());
        frame.at<unsigned char>(0, 0) = 0;
        frame.at<unsigned char>(22, 36) = 255;
        check_round_trip(frame);
    }
    {
        cv::Mat frame(23, 37, CV_16UC1);
        for (int y = 0; y < frame.rows; ++y)
            for (int x = 0; x < frame.cols; ++x) frame.at<unsigned short>(y, x) = static_cast<unsigned short>(random());
        frame.at<unsigned short>(0, 0) = 0;
        frame.at<unsigned short>(0, 1) = 65535;
        frame.at<unsigned short>(0, 2) = 0x0102; // The two bytes differ: a byte swap cannot pass.
        check_round_trip(frame);
    }
    {
        cv::Mat frame(256, 256, CV_16UC1); // Every 16-bit value once, scattered.
        for (unsigned i = 0; i < 65536; ++i)
            frame.at<unsigned short>(i / 256, i % 256) = static_cast<unsigned short>((i * 40503u + 4099u) & 65535u);
        check_round_trip(frame);
    }
    {
        cv::Mat frame(2048, 2048, CV_8UC1); // The rig's frame size: fringes plus noise.
        for (int y = 0; y < frame.rows; ++y)
            for (int x = 0; x < frame.cols; ++x)
                frame.at<unsigned char>(y, x) = static_cast<unsigned char>(((x + 2 * y) % 16) * 12 + random() % 32);
        check_round_trip(frame);
    }
    Bytes file(3, 1);
    std::string error;
    const unsigned char pixel[2] = {0, 0};
    assert(!frame_jxl::encode(pixel, 1, 1, 12, 2, file, error) && file.empty() && !error.empty());
    assert(!frame_jxl::encode(pixel, 0, 1, 8, 2, file, error) && !error.empty());
    assert(!frame_jxl::encode(NULL, 1, 1, 8, 2, file, error) && !error.empty());
    unsigned width, height, depth;
    std::string header;
    Bytes pixels;
    const unsigned char garbage[16] = {'P', '5', '\n', '1', ' ', '1', '\n', '2', '5', '5', '\n', 0, 0, 0, 0, 0};
    assert(!frame_jxl::decode(garbage, sizeof(garbage), width, height, depth, header, pixels, error) && !error.empty());
}

FrameJob job(std::size_t index, std::size_t bytes = 64)
{
    FrameJob result;
    result.index = index;
    char name[32];
    std::snprintf(name, sizeof(name), "i%03zu.jxl", index);
    result.name = name;
    result.width = static_cast<unsigned>(bytes);
    result.height = 1;
    result.depth = 8;
    result.pixels.assign(bytes, static_cast<unsigned char>(index));
    result.time.tv_sec = 1700000000 + static_cast<time_t>(index);
    result.time.tv_nsec = 999999999 - static_cast<long>(index);
    return result;
}

// The injected steps: "encoding" copies the pixels, "writing" stores them by name.
struct Sink {
    std::mutex mutex;
    std::condition_variable changed;
    std::map<std::string, Bytes> files;
    std::map<std::string, FrameJob> jobs;    // What each write was given.
    std::vector<std::size_t> encode_order;
    std::vector<int> nice_values;
    std::size_t write_calls = 0, writes_allowed = 0;
    bool gated = false;                      // A write waits for writes_allowed.
    long gated_index = -1;                   // With gated: only this index waits.
    long fail_write_at = -1, fail_encode_at = -1, throw_at = -1;
    std::function<int(std::size_t)> encode_delay_ms;

    FrameWriter::Encode encode() {
        return [this](const FrameJob& job, Bytes& encoded, std::string& error) {
            {
                std::lock_guard<std::mutex> lock(mutex);
                encode_order.push_back(job.index);
                nice_values.push_back(getpriority(PRIO_PROCESS, static_cast<id_t>(syscall(SYS_gettid))));
            }
            if (encode_delay_ms) std::this_thread::sleep_for(std::chrono::milliseconds(encode_delay_ms(job.index)));
            if (static_cast<long>(job.index) == throw_at) throw std::runtime_error("thrown by the encoder");
            if (static_cast<long>(job.index) == fail_encode_at) { error = job.name + ": injected encode failure"; return false; }
            encoded = job.pixels;
            encoded.push_back(static_cast<unsigned char>(job.index)); // Tells the "file" from the pixels.
            return true;
        };
    }
    FrameWriter::Write write() {
        return [this](const FrameJob& job, const Bytes& bytes, std::string& error) {
            const std::string& name = job.name;
            std::unique_lock<std::mutex> lock(mutex);
            ++write_calls;
            jobs[name] = job;
            changed.notify_all();
            const long index = std::atol(name.c_str() + 1);
            if (gated && (gated_index < 0 || gated_index == index)) {
                changed.wait(lock, [&]() { return writes_allowed > 0; });
                --writes_allowed;
            }
            if (index == fail_write_at) { error = name + ": injected write failure"; return false; }
            files[name] = bytes;
            return true;
        };
    }
    void allow(std::size_t count) {
        { std::lock_guard<std::mutex> lock(mutex); writes_allowed += count; }
        changed.notify_all();
    }
    std::size_t calls() { std::lock_guard<std::mutex> lock(mutex); return write_calls; }
    bool holds(std::size_t index, std::size_t bytes = 64) {
        std::lock_guard<std::mutex> lock(mutex);
        const FrameJob expected = job(index, bytes);
        const std::map<std::string, Bytes>::const_iterator file = files.find(expected.name);
        return file != files.end() && file->second.size() == bytes + 1 &&
               !std::memcmp(file->second.data(), expected.pixels.data(), bytes) &&
               file->second.back() == static_cast<unsigned char>(index);
    }
};

// (a) Every frame is written whatever the order the workers finish in.
void check_all_written()
{
    const std::size_t count = 48;
    Sink sink;
    sink.encode_delay_ms = [count](std::size_t index) { return static_cast<int>((count - index) % 7); }; // Later frames finish first.
    const int own_nice = getpriority(PRIO_PROCESS, static_cast<id_t>(syscall(SYS_gettid)));
    FrameWriter writer(4, frame_writer_max_bytes, sink.encode(), sink.write(), 19);
    for (std::size_t k = 0; k < count; ++k) assert(writer.submit(job(k)));
    writer.drain();
    writer.drain(); // Idempotent.
    assert(writer.written() == count && !writer.failed() && writer.failed_indices().empty() &&
           writer.failures().empty() && writer.first_error().empty());
    assert(sink.files.size() == count);
    for (std::size_t k = 0; k < count; ++k) assert(sink.holds(k));
    // Raising a thread's nice value is always allowed: every worker ran at 19, this thread kept its own.
    for (int value : sink.nice_values) assert(value == 19);
    assert(getpriority(PRIO_PROCESS, static_cast<id_t>(syscall(SYS_gettid))) == own_nice);

    // One worker: jobs are taken in submission order.
    Sink ordered;
    {
        FrameWriter single(1, frame_writer_max_bytes, ordered.encode(), ordered.write(), 19);
        for (std::size_t k : {5, 3, 9, 0, 7}) assert(single.submit(job(k)));
    } // The destructor drains.
    assert((ordered.encode_order == std::vector<std::size_t>{5, 3, 9, 0, 7}) && ordered.files.size() == 5);
}

// The write step gets the submitted job itself (index, name and the time the frame left the loop), whichever worker
// encoded it and whatever the finishing order: the acquisition sets the file's times from it.
void check_write_gets_job()
{
    const std::size_t count = 24;
    Sink sink;
    sink.encode_delay_ms = [count](std::size_t index) { return static_cast<int>((count - index) % 5); };
    std::vector<FrameJob> submitted;
    {
        FrameWriter writer(4, frame_writer_max_bytes, sink.encode(), sink.write(), 19);
        for (std::size_t k = 0; k < count; ++k) {
            FrameJob frame = job(k);
            frame.name = "frame-" + std::to_string(k * 3) + ".jxl"; // Not derivable from the index.
            frame.time.tv_sec = 1764288000 + static_cast<time_t>(k / 4);
            frame.time.tv_nsec = static_cast<long>((k * 250000007ul) % 1000000000ul);
            submitted.push_back(frame);
            assert(writer.submit(std::move(frame)));
        }
        writer.drain();
        assert(writer.written() == count);
    }
    assert(sink.jobs.size() == count);
    for (const FrameJob& frame : submitted) {
        const std::map<std::string, FrameJob>::const_iterator given = sink.jobs.find(frame.name);
        assert(given != sink.jobs.end());
        assert(given->second.index == frame.index && given->second.name == frame.name &&
               given->second.time.tv_sec == frame.time.tv_sec && given->second.time.tv_nsec == frame.time.tv_nsec &&
               given->second.width == frame.width && given->second.height == frame.height &&
               given->second.depth == frame.depth && given->second.pixels == frame.pixels);
    }
}

// (b) A full queue blocks submit(), which goes on once a job has finished.
void check_full_queue_blocks()
{
    Sink sink;
    sink.gated = true;
    FrameWriter writer(2, 2 * 64, sink.encode(), sink.write(), 19); // Room for two jobs' bytes.
    assert(writer.submit(job(0)) && writer.submit(job(1)));
    wait_for([&]() { return sink.calls() == 2; }, "both jobs reach the blocked write");
    std::atomic<int> third(-1);
    std::thread submitter([&]() { third = writer.submit(job(2)) ? 1 : 0; });
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    assert(third == -1 && sink.calls() == 2); // Still waiting: the bytes are held until a write returns.
    sink.allow(1);
    wait_for([&]() { return third != -1; }, "submit continues after one job finished");
    submitter.join();
    assert(third == 1);
    sink.allow(2);
    writer.drain();
    assert(writer.written() == 3 && !writer.failed());
    for (std::size_t k = 0; k < 3; ++k) assert(sink.holds(k));
}

// (c) A failed write: that frame is reported, the queued ones are still written, later submits are refused.
void check_failure()
{
    const std::size_t count = 10, failing = 3;
    {
        Sink sink;
        sink.gated = true;
        sink.gated_index = failing; // The failing write returns only once every job is queued behind it.
        sink.fail_write_at = failing;
        FrameWriter writer(1, frame_writer_max_bytes, sink.encode(), sink.write(), 19);
        for (std::size_t k = 0; k < count; ++k) assert(writer.submit(job(k)));
        assert(!writer.failed());
        sink.allow(1);
        writer.drain();
        assert(writer.failed() && (writer.failed_indices() == std::vector<std::size_t>{failing}));
        assert(writer.first_error() == "i003.jxl: injected write failure");
        assert(writer.written() == count - 1 && sink.files.size() == count - 1);
        for (std::size_t k = 0; k < count; ++k) assert(sink.holds(k) == (k != failing));
        const std::size_t calls = sink.calls();
        assert(!writer.submit(job(count)) && !writer.submit(job(count + 1)));
        writer.drain();
        assert(sink.calls() == calls && writer.written() == count - 1 && sink.files.size() == count - 1);
    }
    {
        // A failure of each kind; the first error is the lowest index's, not the earliest (frame 8 fails first).
        Sink sink;
        sink.gated = true;
        sink.gated_index = 8;
        sink.fail_write_at = 8;
        sink.fail_encode_at = 2;
        sink.throw_at = 5;
        FrameWriter writer(1, frame_writer_max_bytes, sink.encode(), sink.write(), 19);
        for (std::size_t k : {8, 0, 1, 2, 3, 4, 5, 6, 7, 9}) assert(writer.submit(job(k)));
        sink.allow(1);
        writer.drain();
        assert((writer.failed_indices() == std::vector<std::size_t>{2, 5, 8}) && writer.written() == 7);
        assert(writer.first_error() == "i002.jxl: injected encode failure");
        const std::vector<std::pair<std::size_t, std::string> > failures = writer.failures();
        assert(failures.size() == 3 && failures[1].first == 5 &&
               failures[1].second.find("thrown by the encoder") != std::string::npos &&
               failures[2].second == "i008.jxl: injected write failure");
        assert(!sink.files.count("i002.jxl") && !sink.files.count("i005.jxl") && !sink.files.count("i008.jxl"));
    }
    {
        // A submit that was waiting for room is refused when a job fails meanwhile.
        Sink sink;
        sink.gated = true;
        sink.fail_write_at = 0;
        FrameWriter writer(2, 64, sink.encode(), sink.write(), 19);
        assert(writer.submit(job(0)));
        std::atomic<int> second(-1);
        std::thread submitter([&]() { second = writer.submit(job(1)) ? 1 : 0; });
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        assert(second == -1);
        sink.allow(1);
        submitter.join();
        assert(second == 0);
        writer.drain();
        assert(writer.written() == 0 && (writer.failed_indices() == std::vector<std::size_t>{0}) && sink.files.empty());
    }
}

// (d) A scan that stops early: drain() and the destructor keep every queued frame.
void check_partial_drain()
{
    Sink sink;
    sink.encode_delay_ms = [](std::size_t) { return 5; };
    {
        FrameWriter writer(2, frame_writer_max_bytes, sink.encode(), sink.write(), 19);
        for (std::size_t k = 0; k < 7; ++k) assert(writer.submit(job(k))); // Of a 20-frame scan.
        writer.drain();
        assert(writer.written() == 7 && sink.files.size() == 7 && !writer.failed());
        for (std::size_t k = 7; k < 12; ++k) assert(writer.submit(job(k)));
    } // No drain: an exception unwinding the run still ends here.
    assert(sink.files.size() == 12);
    for (std::size_t k = 0; k < 12; ++k) assert(sink.holds(k));
    {
        FrameWriter idle(3, 1, sink.encode(), sink.write(), 19); // Nothing submitted: drain and stop return.
        idle.drain();
        assert(idle.written() == 0 && !idle.failed());
    }
}

// (e) A frame larger than the bound is admitted when nothing is held, instead of waiting for ever.
void check_oversized()
{
    Sink sink;
    FrameWriter writer(2, 10, sink.encode(), sink.write(), 19);
    std::atomic<int> submitted(0);
    std::thread submitter([&]() {
        for (std::size_t k = 0; k < 3; ++k) { if (!writer.submit(job(k, 1000))) return; ++submitted; }
    });
    wait_for([&]() { return submitted == 3; }, "oversized jobs are admitted one at a time");
    submitter.join();
    writer.drain();
    assert(writer.written() == 3);
    for (std::size_t k = 0; k < 3; ++k) assert(sink.holds(k, 1000));
}

// The figures the acquisition reports: the mean time of the encode calls that returned true, the bytes of the jobs
// written, the threads started.
void check_figures()
{
    {
        Sink unused;
        FrameWriter idle(5, frame_writer_max_bytes, unused.encode(), unused.write(), 19);
        assert(idle.workers() == 5);
        FrameWriter none(0, frame_writer_max_bytes, unused.encode(), unused.write(), 19);
        none.drain();
        assert(none.workers() == 1 && none.encode_ms_mean() == 0 && none.written_bytes() == 0);
    }
    Sink sink;
    sink.gated = true;
    sink.gated_index = 4; // One worker: every job is queued behind frame 4's write before anything fails.
    sink.fail_write_at = 4; // Encoded, not written: its encode counts, its bytes do not.
    sink.fail_encode_at = 6;
    sink.throw_at = 8;
    // Frame 4's encode raises the mean of the counted encodes to 7.5 ms at least; the two failed encodes would
    // raise it above 50 ms.
    sink.encode_delay_ms = [](std::size_t index) { return index == 4 ? 25 : index == 6 || index == 8 ? 300 : 5; };
    FrameWriter writer(1, frame_writer_max_bytes, sink.encode(), sink.write(), 19);
    for (std::size_t k = 0; k < 10; ++k) assert(writer.submit(job(k, 64 + k))); // Encoded: 65 + k bytes.
    sink.allow(1);
    writer.drain();
    assert((writer.failed_indices() == std::vector<std::size_t>{4, 6, 8}) && writer.written() == 7);
    assert(writer.workers() == 1);
    const double mean = writer.encode_ms_mean();
    assert(mean >= 7.5 && mean < 50);
    std::uint64_t files = 0;
    for (const std::pair<const std::string, Bytes>& file : sink.files) files += file.second.size();
    assert(sink.files.size() == 7 && files == 7 * 65 + (0 + 1 + 2 + 3 + 5 + 7 + 9));
    assert(writer.written_bytes() == files);
}

// A refused nice value warns once and the frames are still written.
void check_priority_refused()
{
    struct rlimit limit;
    if (geteuid() == 0 || (getrlimit(RLIMIT_NICE, &limit) == 0 && limit.rlim_cur >= 40)) {
        std::printf("SKIP assertion: this process may lower a nice value; the refused-priority case is skipped.\n");
        return;
    }
    char path[] = "/tmp/tdm_frame_writer_XXXXXX";
    const int log = mkstemp(path);
    assert(log >= 0);
    std::fflush(stderr);
    const int saved = dup(STDERR_FILENO);
    assert(saved >= 0 && dup2(log, STDERR_FILENO) >= 0);
    close(log);
    Sink sink;
    {
        FrameWriter writer(4, frame_writer_max_bytes, sink.encode(), sink.write(), -20);
        for (std::size_t k = 0; k < 6; ++k) assert(writer.submit(job(k)));
        writer.drain();
        assert(writer.written() == 6);
    }
    std::fflush(stderr);
    dup2(saved, STDERR_FILENO);
    close(saved);
    std::ifstream file(path);
    const std::string text((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
    unlink(path);
    const std::string warning = "Warning: frame writer threads keep their priority";
    const std::size_t first = text.find(warning);
    assert(first != std::string::npos && text.find(warning, first + 1) == std::string::npos);
}

// A submit that cannot allocate its queue entry throws and leaves the writer as it was: nothing is counted as
// unfinished or held, so drain() returns. (Counted first, the job that no worker ever gets would make drain(),
// and with it the end of the run, wait for ever.)
void check_submit_allocation_failure()
{
    Sink sink;
    sink.gated = true; // The jobs stay queued behind the first write.
    FrameWriter writer(1, frame_writer_max_bytes, sink.encode(), sink.write(), 19);
    std::size_t accepted = 0, thrown = 0;
    for (std::size_t k = 0; k < 32; ++k) {
        FrameJob next = job(k);
        // The queue allocates once every few entries: each submit runs with its first allocation failing.
        fail_allocation_in = 1;
        try {
            const bool queued = writer.submit(std::move(next));
            fail_allocation_in = 0;
            assert(queued);
            ++accepted;
        } catch (const std::bad_alloc&) {
            fail_allocation_in = 0;
            ++thrown;
        }
    }
    assert(thrown >= 1 && accepted >= 1 && accepted + thrown == 32);
    sink.allow(accepted);
    std::atomic<bool> drained(false);
    std::thread drainer([&]() { writer.drain(); drained = true; });
    wait_for([&]() { return drained.load(); }, "drain after a submit that could not allocate");
    drainer.join();
    assert(writer.written() == accepted && !writer.failed() && sink.files.size() == accepted);
    assert(writer.submit(job(40)));
    sink.allow(1);
    writer.drain();
    assert(writer.written() == accepted + 1);
}

// A pool that cannot allocate while it starts throws to its caller, whichever allocation fails; it never ends the
// program (a started thread left joinable in a temporary would call std::terminate).
void check_pool_allocation_failure()
{
    std::size_t refused = 0, built = 0;
    for (long n = 1; n <= 16; ++n) {
        Sink sink;
        const FrameWriter::Encode encode = sink.encode();
        const FrameWriter::Write write = sink.write();
        std::unique_ptr<FrameWriter> writer;
        fail_allocation_in = n;
        try {
            writer.reset(new FrameWriter(4, frame_writer_max_bytes, encode, write, 19));
            fail_allocation_in = 0;
            ++built;
        } catch (const std::bad_alloc&) {
            fail_allocation_in = 0;
            ++refused;
            continue;
        }
        for (std::size_t k = 0; k < 6; ++k) assert(writer->submit(job(k)));
        writer->drain();
        assert(writer->written() == 6 && sink.files.size() == 6);
    }
    // The handles' storage and each thread's state are allocations of the constructor: at least those fail.
    assert(refused >= 5 && built >= 1);
}

} // namespace

int main()
{
    assert(frame_writer_max_bytes == (2ull << 30) && frame_writer_nice == 10);
    check_frame_jxl();
    check_all_written();
    check_write_gets_job();
    check_full_queue_blocks();
    check_failure();
    check_partial_drain();
    check_oversized();
    check_figures();
    check_priority_refused();
    check_submit_allocation_failure();
    check_pool_allocation_failure();
    std::printf("Frame writer and JPEG XL frame tests passed.\n");
    return 0;
}
