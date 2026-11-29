#pragma once

// Frames leave the frame loop as copies and are encoded and written here, on worker threads: the camera buffer
// goes back to the camera at once. Independent of Aravis, OpenCV and the file format (both steps are injected).
// Nothing is dropped: a full queue blocks submit(), a stop or a failure keeps every queued frame.

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <time.h>
#include <utility>
#include <vector>

struct FrameJob {
    std::size_t index;
    std::string name;
    unsigned width, height, depth;
    std::vector<unsigned char> pixels;
    // Wall clock (CLOCK_REALTIME) when the frame left the camera buffer, before any wait on a full queue: the Write
    // step gives it to the file, whose own times would be those of the encode's end, late and out of index order.
    struct timespec time;
};

// 2 GiB is 512 Mono8 frames at 2048 x 2048. The acquisition's thread count: frame_jxl::acquisition_workers.
const std::size_t frame_writer_max_bytes = 2ull << 30;
// The frame loop's thread (nice 0) wins the CPU over the encoders.
const int frame_writer_nice = 10;

class FrameWriter {
public:
    typedef std::function<bool(const FrameJob&, std::vector<unsigned char>& encoded, std::string& error)> Encode;
    typedef std::function<bool(const FrameJob& job, const std::vector<unsigned char>& bytes, std::string& error)> Write;

    FrameWriter(std::size_t workers, std::size_t max_bytes, Encode encode, Write write, int worker_nice);
    // Drains, then stops and joins the workers.
    ~FrameWriter();
    FrameWriter(const FrameWriter&) = delete;
    FrameWriter& operator=(const FrameWriter&) = delete;

    // Blocks while the pixel bytes held (queued, being encoded or being written) plus this job's exceed max_bytes;
    // a job is always admitted when nothing is held. False, without queueing, once any job has failed. A queue that
    // cannot grow throws (std::bad_alloc) with nothing queued or counted: drain() still returns.
    bool submit(FrameJob job);
    // Returns when every submitted job has finished (written or failed).
    void drain();
    bool failed() const;

    // Results, complete after drain().
    std::size_t written() const;
    std::vector<std::size_t> failed_indices() const; // Sorted.
    // Each failed job's index and error, sorted by index.
    std::vector<std::pair<std::size_t, std::string> > failures() const;
    // The error of the failed job with the lowest index; empty without a failure.
    std::string first_error() const;
    // Mean wall time in milliseconds of one encode call, over the jobs whose encode returned true; 0 without one.
    double encode_ms_mean() const;
    // Total size of the encoded bytes of the jobs written (encoded and written).
    std::uint64_t written_bytes() const;
    // The threads started (1 for a request of 0).
    std::size_t workers() const;

private:
    void work();
    void stop();

    const std::size_t max_bytes_;
    const Encode encode_;
    const Write write_;
    const int worker_nice_;
    mutable std::mutex mutex_;
    std::condition_variable work_;     // A job was queued, or the workers must stop.
    std::condition_variable finished_; // A job finished: room for submit(), progress for drain().
    std::deque<FrameJob> queue_;
    std::size_t held_bytes_, unfinished_, written_;
    std::size_t encoded_;    // Jobs whose encode returned true,
    double encode_ms_total_; // and the sum of their encode times.
    std::uint64_t written_bytes_;
    std::vector<std::pair<std::size_t, std::string> > failures_;
    bool stopping_, priority_warned_;
    std::vector<std::thread> threads_;
};
