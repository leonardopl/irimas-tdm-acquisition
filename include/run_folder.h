#pragma once

#include <cstddef>
#include <string>
#include <time.h>
#ifdef TDM_RUN_FOLDER_TEST
#include <functional>
#endif

// One directory descriptor for cleanup and every output of a run, even if its path is later replaced.
// Failed writes/publications leave incomplete files or .tmp entries for the next run's cleanup: the name may
// already refer to another process's entry. A successful linkat publication removes its .tmp link once;
// failure to remove that link still fails the run, without retrying the deletion.
class RunFolder {
public:
    enum class Failure { none, taken, io };

    explicit RunFolder(const std::string& path);
    ~RunFolder();
    RunFolder(const RunFolder&) = delete;
    RunFolder& operator=(const RunFolder&) = delete;

    int fd() const { return fd_; }
    int open_error() const { return open_error_; }
    const std::string& path() const { return path_; }

    // times (access, modification), when given, are set on the written file through its open descriptor; a refusal
    // fails the call like a failed write ("cannot set the frame time"), the file staying for the next run's cleanup.
    bool create(const std::string& name, const void* bytes, std::size_t size,
                std::string& error, Failure* failure = NULL, const struct timespec* times = NULL) const;
    bool publish(const std::string& name, const std::string& bytes,
                 std::string& error, Failure* failure = NULL) const;

#ifdef TDM_RUN_FOLDER_TEST
    void force_linkat_for_test() { force_linkat_ = true; }
    // Called by create() between the last write and the setting of the times.
    void before_times_for_test(const std::function<void()>& hook) { before_times_ = hook; }
#endif

private:
    const std::string path_;
    int fd_, open_error_;
#ifdef TDM_RUN_FOLDER_TEST
    bool force_linkat_ = false;
    std::function<void()> before_times_;
#endif
    bool fail(const std::string& name, int code, std::string& error, Failure* failure) const;
};
