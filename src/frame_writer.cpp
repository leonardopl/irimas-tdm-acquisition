#include "frame_writer.h"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <exception>
#include <signal.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>

FrameWriter::FrameWriter(std::size_t workers, std::size_t max_bytes, Encode encode, Write write, int worker_nice)
    : max_bytes_(max_bytes), encode_(std::move(encode)), write_(std::move(write)), worker_nice_(worker_nice),
      held_bytes_(0), unfinished_(0), written_(0), encoded_(0), encode_ms_total_(0), written_bytes_(0),
      stopping_(false), priority_warned_(false)
{
    // The workers start with SIGINT and SIGTERM blocked (a thread inherits its creator's mask): the program's stop
    // signals keep reaching the threads that got them before the pool existed.
    sigset_t stop_signals, previous;
    sigemptyset(&stop_signals);
    sigaddset(&stop_signals, SIGINT);
    sigaddset(&stop_signals, SIGTERM);
    const bool masked = pthread_sigmask(SIG_BLOCK, &stop_signals, &previous) == 0;
    try {
        // Room for every handle first: growing the vector around a started thread could throw with that thread
        // joinable in a temporary, which terminates the program.
        const std::size_t count = std::max<std::size_t>(workers, 1);
        threads_.reserve(count);
        for (std::size_t i = 0; i < count; ++i)
            threads_.emplace_back(&FrameWriter::work, this);
    } catch (...) {
        if (masked) pthread_sigmask(SIG_SETMASK, &previous, NULL);
        stop();
        throw;
    }
    if (masked) pthread_sigmask(SIG_SETMASK, &previous, NULL);
}

FrameWriter::~FrameWriter()
{
    drain();
    stop();
}

void FrameWriter::stop()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stopping_ = true;
    }
    work_.notify_all();
    for (std::thread& thread : threads_)
        if (thread.joinable()) thread.join();
}

bool FrameWriter::submit(FrameJob job)
{
    const std::size_t bytes = job.pixels.size();
    std::unique_lock<std::mutex> lock(mutex_);
    finished_.wait(lock, [&]() {
        return !failures_.empty() || unfinished_ == 0 || (bytes <= max_bytes_ && held_bytes_ <= max_bytes_ - bytes);
    });
    if (!failures_.empty()) return false;
    queue_.push_back(std::move(job)); // May throw: the counters, which only a worker's job releases, come after.
    held_bytes_ += bytes;
    ++unfinished_;
    lock.unlock();
    work_.notify_one();
    return true;
}

void FrameWriter::drain()
{
    std::unique_lock<std::mutex> lock(mutex_);
    finished_.wait(lock, [&]() { return unfinished_ == 0; });
}

bool FrameWriter::failed() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return !failures_.empty();
}

std::size_t FrameWriter::written() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return written_;
}

std::vector<std::pair<std::size_t, std::string> > FrameWriter::failures() const
{
    std::vector<std::pair<std::size_t, std::string> > result;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        result = failures_;
    }
    std::sort(result.begin(), result.end());
    return result;
}

std::vector<std::size_t> FrameWriter::failed_indices() const
{
    std::vector<std::size_t> indices;
    for (const std::pair<std::size_t, std::string>& failure : failures())
        indices.push_back(failure.first);
    return indices;
}

std::string FrameWriter::first_error() const
{
    const std::vector<std::pair<std::size_t, std::string> > all = failures();
    return all.empty() ? std::string() : all.front().second;
}

double FrameWriter::encode_ms_mean() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return encoded_ ? encode_ms_total_ / encoded_ : 0;
}

std::uint64_t FrameWriter::written_bytes() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return written_bytes_;
}

std::size_t FrameWriter::workers() const
{
    return threads_.size(); // Set by the constructor only.
}

void FrameWriter::work()
{
    // Linux gives each thread its own nice value: PRIO_PROCESS with a thread id sets this thread's only.
    if (setpriority(PRIO_PROCESS, static_cast<id_t>(syscall(SYS_gettid)), worker_nice_) != 0) {
        const int code = errno;
        std::lock_guard<std::mutex> lock(mutex_);
        if (!priority_warned_)
            std::fprintf(stderr, "Warning: frame writer threads keep their priority (nice %d refused: %s)\n",
                         worker_nice_, std::strerror(code));
        priority_warned_ = true;
    }
    std::vector<unsigned char> encoded;
    for (;;) {
        FrameJob job;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            work_.wait(lock, [&]() { return stopping_ || !queue_.empty(); });
            if (queue_.empty()) return;
            job = std::move(queue_.front()); // Submission order.
            queue_.pop_front();
        }
        std::string error;
        bool encoded_ok = false, done = false;
        double encode_ms = 0;
        try {
            // Only the encode call is timed, under no lock.
            const std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
            encoded_ok = encode_(job, encoded, error);
            encode_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
            done = encoded_ok && write_(job, encoded, error);
            if (!done && error.empty()) error = job.name + ": frame not written";
        } catch (const std::exception& exception) {
            error = job.name + ": " + exception.what();
        } catch (...) {
            error = job.name + ": frame not written";
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            held_bytes_ -= job.pixels.size();
            --unfinished_;
            if (encoded_ok) {
                ++encoded_;
                encode_ms_total_ += encode_ms;
            }
            if (done) {
                ++written_;
                written_bytes_ += encoded.size();
            } else
                failures_.push_back(std::make_pair(job.index, error));
        }
        finished_.notify_all();
    }
}
