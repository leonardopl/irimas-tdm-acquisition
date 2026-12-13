// Exercise the real entry point in child processes, injecting only a simulated LabJack.
// Aravis is isolated to Fake before every entry; production has no simulation launch switch.
#define TDM_ACQUISITION_TEST 1
#define main acquisition_main
#include "../main.cpp"
#undef main
#include <dirent.h>
#include <ftw.h>
#include <new>
#include <sys/wait.h>

// The calling thread's next allocation throws std::bad_alloc while this is above zero (bufferChecks). One counter
// per thread: the writer threads and a child's other threads never see it.
static __thread int failing_allocations = 0;
void* operator new(std::size_t size)
{
    if (failing_allocations > 0) { --failing_allocations; throw std::bad_alloc(); }
    if (void* memory = std::malloc(size ? size : 1)) return memory;
    throw std::bad_alloc();
}
void operator delete(void* memory) noexcept { std::free(memory); }

static void require(bool condition, const string& message)
{
    if (!condition) throw runtime_error(message);
}

static string contents(const string& path)
{
    ifstream file(path.c_str(), ios::binary);
    return string(istreambuf_iterator<char>(file), istreambuf_iterator<char>());
}

static void put(const string& path, const string& text)
{
    ofstream file(path.c_str());
    file << text;
    require(file.good(), "cannot write fixture " + path);
}

static bool exists(const string& path) { return access(path.c_str(), F_OK) == 0; }
static int remove_entry(const char* path, const struct stat*, int, struct FTW*) { return remove(path); }

struct Scratch {
    string path, config;
    Scratch() {
        char name[] = "/tmp/tdm_session_XXXXXX";
        char* made = mkdtemp(name);
        require(made != NULL, "mkdtemp failed");
        path = made;
        config = directory("config");
        directory(".config"); directory("cache"); directory("data"); directory("default");
        put(path + "/.config/gui_tomo.conf", "CHEMIN_CONFIG " + config + "\nCHEMIN_ACQUIS " + path + "/default\n");
        writeConfig(false);
        put(config + "/processing.conf", "AMPLI_REF 0\n");
    }
    string directory(const string& name) {
        const string result = path + "/" + name;
        require(mkdir(result.c_str(), 0700) == 0, "mkdir failed: " + result);
        return result;
    }
    // The tests written for PGM frames keep them through the config's FRAME_FORMAT pgm; jxlFrames() covers the
    // default (no key: JPEG XL).
    void writeConfig(bool no_roi, const string& frame_format = "pgm") {
        put(config + "/acquisition.conf", string("CONFIG_SCHEMA 3\nDIM_ROI ") + (no_roi ? "-1" : "32") +
            "\nOFFSET_ROI_X " + (no_roi ? "-1" : "0") + "\nOFFSET_ROI_Y " + (no_roi ? "-1" : "0") +
            "\nPIXEL_FORMAT Mono8\nNXMAX 8\nNB_HOLO 3\nSCAN_PATTERN FERMAT\nSCAN_SEED 42\n"
            "NB_CIRCLES_ANNULAR 2\nNA_COND_LIM 1\nVXMIN -1\nVXMAX 1\nVYMIN -1\nVYMAX 1\n"
            "AMPLI_REF 0\nFSM_SETTLE_MS 0\nFSM_OVERLAP 0\nFSM_OVERLAP_MARGIN_US 500\n" +
            (frame_format.empty() ? string() : "FRAME_FORMAT " + frame_format + "\n"));
    }
    ~Scratch() { if (!path.empty()) nftw(path.c_str(), remove_entry, 32, FTW_DEPTH | FTW_PHYS); }
};

static void fakeOnly()
{
    for (unsigned int i = 0; i < arv_get_n_interfaces(); ++i) {
        const string id = arv_get_interface_id(i);
        if (id != "Fake") arv_disable_interface(id.c_str());
    }
    arv_disable_interface("USB3Vision");
    arv_disable_interface("GigEVision");
    arv_enable_interface("Fake");
}

struct Child {
    pid_t pid = -1;
    int input = -1, output = -1;
    string audit, log;
    acquisition_protocol::LineReader framing;
    deque<string> lines;
    bool eof = false;

    Child(const Scratch& scratch, const string& name, const vector<string>& args, bool driver_exit = false,
          const string& fail_image_path = "", const function<void()>& setup = {}) {
        audit = scratch.path + "/" + name + ".audit";
        log = scratch.path + "/" + name + ".log";
        int in[2], out[2];
        require(pipe(in) == 0 && pipe(out) == 0, "pipe failed");
        cout.flush(); cerr.flush(); fflush(NULL);
        pid = fork();
        require(pid >= 0, "fork failed");
        if (pid == 0) {
            close(in[1]); close(out[0]);
            dup2(in[0], STDIN_FILENO); dup2(out[1], STDOUT_FILENO);
            close(in[0]); close(out[1]);
            const int diagnostic = open(log.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0600);
            dup2(diagnostic, STDERR_FILENO); close(diagnostic);
            setenv("HOME", scratch.path.c_str(), 1);
            setenv("XDG_CONFIG_HOME", (scratch.path + "/.config").c_str(), 1);
            setenv("XDG_CACHE_HOME", (scratch.path + "/cache").c_str(), 1);
            setenv("XDG_DATA_HOME", (scratch.path + "/data").c_str(), 1);
            fakeOnly();
            int result;
            {
                Ljack simulated(true);
                simulated.set_simulate(0);
                test_labjack = &simulated;
                if (driver_exit) test_after_dac_open = []() { std::exit(1); };
                bool image_failure_injected = false;
                test_hardware_event = [&](const string& event, double x, double y) {
                    ofstream file(audit.c_str(), ios::app);
                    file << event << " " << setprecision(17) << x << " " << y << "\n";
                    // Inject after clearing, at the centre move, so clearing cannot remove it.
                    if (!fail_image_path.empty() && !image_failure_injected && event == "dac") {
                        require(mkdir(fail_image_path.c_str(), 0700) == 0, "cannot inject image-write failure");
                        image_failure_injected = true;
                    }
                };
                if (setup) setup();
                vector<string> words = {"tdm_acquisition"};
                words.insert(words.end(), args.begin(), args.end());
                vector<char*> argv;
                for (string& word : words) argv.push_back(&word[0]);
                argv.push_back(NULL);
                result = acquisition_main(static_cast<int>(words.size()), argv.data());
                test_labjack = NULL;
                test_hardware_event = {};
            }
            cout.flush(); cerr.flush(); fflush(NULL);
            _exit(result);
        }
        close(in[0]); close(out[1]);
        input = in[1]; output = out[0];
    }
    void sendRaw(const string& text) {
        size_t done = 0;
        while (done < text.size()) {
            const ssize_t n = write(input, text.data() + done, text.size() - done);
            if (n < 0 && errno == EINTR) continue;
            require(n > 0, "cannot write to child; " + contents(log));
            done += n;
        }
    }
    void send(const vector<string>& words) { sendRaw(acquisition_protocol::joinWords(words) + "\n"); }
    void closeInput() { if (input >= 0) { close(input); input = -1; } }
    bool readMore(int timeout = 10000) {
        pollfd fd = {output, POLLIN, 0};
        int ready;
        do { ready = poll(&fd, 1, timeout); } while (ready < 0 && errno == EINTR);
        require(ready > 0, "child reply timeout; " + contents(log));
        char bytes[4096];
        const ssize_t n = read(output, bytes, sizeof(bytes));
        require(n >= 0, "read child failed");
        if (!n) {
            string incomplete;
            require(framing.finish(incomplete), "child produced incomplete reply: " + incomplete);
            eof = true;
            return false;
        }
        const auto complete = framing.append(bytes, static_cast<size_t>(n));
        lines.insert(lines.end(), complete.begin(), complete.end());
        return true;
    }
    acquisition_protocol::Reply reply(const string& keyword) {
        while (lines.empty() && readMore()) {}
        require(!lines.empty(), "unexpected child EOF; " + contents(log));
        const string line = lines.front(); lines.pop_front();
        acquisition_protocol::Reply result;
        string error;
        require(acquisition_protocol::parseReply(line, result, error), "non-protocol stdout: " + line + "; " + error);
        require(result.keyword == keyword, "expected " + keyword + ", received " + line + "; " + contents(log));
        return result;
    }
    void expectEof() {
        require(lines.empty(), "unexpected replies after stop");
        while (!eof) { readMore(); require(lines.empty(), "unexpected reply before EOF"); }
    }
    int wait() {
        const auto deadline = chrono::steady_clock::now() + chrono::seconds(10);
        int status = 0;
        while (waitpid(pid, &status, WNOHANG) == 0) {
            require(chrono::steady_clock::now() < deadline, "child failed to exit; " + contents(log));
            this_thread::sleep_for(chrono::milliseconds(10));
        }
        pid = -1;
        require(WIFEXITED(status), "child terminated without normal cleanup; " + contents(log));
        return WEXITSTATUS(status);
    }
    void cleaned() const {
        const string events = contents(audit);
        const string cleanup = "dac 0 0\nfree_run 1 0\n";
        require(events.size() >= cleanup.size() && events.substr(events.size() - cleanup.size()) == cleanup,
                "DAC not parked before camera teardown: " + events);
        require(events.find("free_run 0") == string::npos, "free-run restore failed");
    }
    ~Child() {
        closeInput();
        if (output >= 0) close(output);
        if (pid > 0) { kill(pid, SIGKILL); waitpid(pid, NULL, 0); }
    }
};

static vector<string> launch(const string& identity, const string& format = "Mono8")
{
    return {"--SESSION", "1", "--CAMERA_ID", identity, "--DIM_ROI", "32", "--OFFSET_ROI_X", "0",
            "--OFFSET_ROI_Y", "0", "--PIXEL_FORMAT", format};
}

static vector<string> run(const string& folder, int count = 3, int settle = 0)
{
    return {"RUN", "--CHEMIN_ACQUIS", folder, "--NXMAX", "8", "--NB_HOLO", to_string(count),
            "--FSM_SETTLE_MS", to_string(settle)};
}

static set<string> files(const string& folder)
{
    DIR* directory = opendir(folder.c_str());
    require(directory != NULL, "cannot list output");
    set<string> names;
    while (dirent* entry = readdir(directory)) {
        const string name = entry->d_name;
        if (name != "." && name != "..") names.insert(name);
    }
    closedir(directory);
    return names;
}

static string stdoutText(Child& child)
{
    string result;
    while (!child.eof) {
        child.readMore();
        while (!child.lines.empty()) { result += child.lines.front() + '\n'; child.lines.pop_front(); }
    }
    return result;
}

static void argumentSafety(Scratch& scratch)
{
    const string explicit_folder = scratch.directory("argument-safety");
    const string default_sentinel = scratch.path + "/default/i777.pgm";
    const string explicit_sentinel = explicit_folder + "/i777.pgm";
    put(default_sentinel, "default untouched"); put(explicit_sentinel, "explicit untouched");
    const vector<vector<string>> helps = {{"--help"}, {"-h"}, {"--NB_HOLO", "3", "--help"},
        {"--CHEMIN_ACQUIS", explicit_folder, "--NB_HOLO", "3", "--help"},
        {"--CHEMIN_ACQUIS", "-h"}, {"bare", "--SESSION", "0", "--help"}, {"--SESSION", "1", "--help"}};
    int index = 0;
    auto untouched = [&](const Child& child) {
        require(contents(child.audit).empty(), "argument handling wrote the DAC");
        require(contents(default_sentinel) == "default untouched" && contents(explicit_sentinel) == "explicit untouched",
                "argument handling cleared an output folder");
        require(files(scratch.path + "/default") == set<string>{"i777.pgm"} &&
                files(explicit_folder) == set<string>{"i777.pgm"}, "argument handling wrote output files");
    };
    for (const auto& words : helps) {
        Child child(scratch, "help-" + to_string(index++), words);
        const string output = stdoutText(child);
        require(child.wait() == 0 && output.find("Usage") != string::npos, "help did not exit 0 with usage");
        require(output.find("\nIRIMAS_CORE_VERSION=1\n") != string::npos, "missing core version");
        for (const auto& key : acquisition_protocol::argumentKeys())
            require(output.find(std::string("--") + key.name) != string::npos, "help omitted a table key");
        require(output.find("Reading paths") == string::npos && contents(child.log).empty(), "help read configuration");
        untouched(child);
    }
    struct BadLaunch { vector<string> words; string bad; bool session; };
    const vector<BadLaunch> bad_launches = {
        {{"--NB_HOLO"}, "--NB_HOLO", false},
        {{"bare"}, "bare", false}, {{"-x", "1"}, "-x", false},
        {{"--CHEMIN_ACQUIS", "--NB_HOLO", "3"}, "--CHEMIN_ACQUIS", false},
        {{"--FOO", "1"}, "--FOO", false}, {{"--NB_HOLO=3"}, "--NB_HOLO=3", false},
        {{"--NB_HOLO", "3", "--NB_HOLO", "4"}, "--NB_HOLO", false},
        {{"--SESSION", "0"}, "0", false},
        {{"--SESSION", "1", "--DIM_ROI", "32", "--NB_HOLO", "3"}, "--NB_HOLO", true},
        {{"--SESSION", "1", "--CAMERA_ID"}, "--CAMERA_ID", true},
        {{"--CHEMIN_ACQUIS", explicit_folder, "--NB_HOLO"}, "--NB_HOLO", false}
    };
    for (const auto& test : bad_launches) {
        Child child(scratch, "bad-argument-" + to_string(index++), test.words);
        const string output = stdoutText(child);
        require(child.wait() == 2, "invalid launch did not exit 2 before startup");
        const string error = contents(child.log);
        const string valid = "valid keys: " + acquisition_protocol::validKeys(acquisition_protocol::ArgumentOrigin::Launch, test.session);
        require(error.find("tdm_acquisition: ") == 0 && error.find(test.bad) != string::npos &&
                error.find(valid) != string::npos &&
                error.find("(--help lists the keys)") != string::npos, "usage error omitted bad word, valid keys or hint");
        if (test.session) {
            // The GUI's session client reads only stdout: exactly one ERROR reply, the same error as stderr.
            acquisition_protocol::Reply reply;
            string reply_error;
            require(count(output.begin(), output.end(), '\n') == 1 &&
                    acquisition_protocol::parseReply(output.substr(0, output.size() - 1), reply, reply_error) &&
                    reply.keyword == "ERROR" && reply.values.size() == 1 && reply.values.count("message"),
                    "session usage error did not reply one ERROR on stdout: " + output);
            const string& message = reply.values.at("message");
            require(message.find(test.bad) != string::npos && message.find(valid) != string::npos &&
                    error.find("tdm_acquisition: " + message + " (--help lists the keys)") == 0,
                    "session usage ERROR omitted the bad word or valid keys: " + message);
        } else
            require(output.empty(), "one-shot usage error wrote to stdout: " + output);
        untouched(child);
    }
    // B278: a one-shot launch names its output folder; gui_tomo.conf's default (live: /ramdisk) is never cleared.
    const vector<vector<string>> no_folder = {{}, {"--NB_HOLO", "3"}, {"--CHEMIN_ACQUIS", ""}};
    for (const auto& words : no_folder) {
        Child child(scratch, "no-folder-" + to_string(index++), words);
        const string output = stdoutText(child);
        require(child.wait() == 2, "one-shot launch without --CHEMIN_ACQUIS did not exit 2");
        const string error = contents(child.log);
        require(error.find("tdm_acquisition: ") == 0 && error.find("--CHEMIN_ACQUIS") != string::npos &&
                error.find("--help") != string::npos && count(error.begin(), error.end(), '\n') == 1,
                "missing-folder error did not name --CHEMIN_ACQUIS and --help on one line: " + error);
        require(output.empty(), "missing-folder usage error wrote to stdout: " + output);
        untouched(child);
    }
}

static long long wallNs(const struct timespec& time) { return time.tv_sec * 1000000000LL + time.tv_nsec; }

// A JPEG XL frame as the acquisition writes it: one lossless frame whose pgmh box is the header imencode gives it.
static cv::Mat jxlFrame(const string& path)
{
    const string file = contents(path);
    unsigned width = 0, height = 0, depth = 0;
    string header, error;
    vector<unsigned char> pixels;
    require(frame_jxl::decode(reinterpret_cast<const unsigned char*>(file.data()), file.size(), width, height, depth,
                              header, pixels, error), path + ": " + error);
    const cv::Mat image = cv::Mat(height, width, depth == 8 ? CV_8UC1 : CV_16UC1, pixels.data()).clone();
    vector<uchar> pgm;
    require(imencode(".pgm", image, pgm), "cannot encode the reference PGM");
    require(!header.empty() && header == frame_jxl::pgm_header(width, height, depth) && pgm.size() > header.size() &&
            string(pgm.begin(), pgm.begin() + header.size()) == header, "pgmh is not imencode's PGM header: " + path);
    const size_t box = file.find("pgmh"), codestream = min(file.find("jxlc"), file.find("jxlp"));
    require(box != string::npos && box < codestream, "pgmh does not precede the codestream: " + path);
    return image;
}

// Every entry of the folder must be an expected output (a regular file) or one of the entries the test seeded there.
static vector<FrameTiming> outputs(const string& folder, int count, int dimension = 32, bool reference = false,
                                   int cv_type = CV_8UC1, const set<string>& seeded = {}, bool jxl = false)
{
    set<string> expected = {"fsm_frame_commands.csv", "frame_timing.csv", "frame_timing_summary.json"};
    for (int k = 0; k < count; ++k) {
        const string name = cv::format(jxl ? "i%03d.jxl" : "i%03d.pgm", k);
        expected.insert(name);
        const cv::Mat image = jxl ? jxlFrame(folder + "/" + name) : imread(folder + "/" + name, IMREAD_UNCHANGED);
        require(!image.empty() && image.rows == dimension && image.cols == dimension && image.type() == cv_type, "wrong frame geometry: " + name);
    }
    if (reference) expected.insert("Intensite_ref.pgm");
    for (const string& name : expected) {
        struct stat info;
        require(lstat((folder + "/" + name).c_str(), &info) == 0 && S_ISREG(info.st_mode), "missing output " + name + " in " + folder);
    }
    for (const string& name : files(folder))
        require(expected.count(name) || seeded.count(name), "unexpected entry " + name + " in " + folder);
    vector<FrameTiming> rows;
    string error;
    int settle;
    require(read_frame_timing_csv(folder + "/frame_timing.csv", rows, settle, error), error);
    require(rows.size() == static_cast<size_t>(count), "incorrect per-run timing row count");
    require(rows.front().image_index == 0 && rows.front().dac_start_ms < 50, "clock/index did not restart");
    for (int k = 0; k < count; ++k)
        require(rows[k].image_index == static_cast<size_t>(k) && rows[k].written_ms >= 0, "missing saved frame timing");
    require(contents(folder + "/frame_timing_summary.json").find("\"frames\": " + to_string(count)) != string::npos,
            "wrong frame summary count");
    return rows;
}

static acquisition_protocol::Reply done(Child& child, int status, int count)
{
    const auto reply = child.reply("DONE");
    require(stoi(reply.values.at("status")) == status && stoi(reply.values.at("frames")) == count,
            "incorrect DONE result; " + contents(child.log));
    require((status == 0) == reply.values.at("error").empty(), "incorrect DONE error");
    return reply;
}

// The size of the folder's iNNN.jxl frames together.
static unsigned long long jxlBytes(const string& folder)
{
    unsigned long long total = 0;
    for (const string& name : files(folder)) {
        if (!is_acquisition_output(name) || name.size() < 4 || name.compare(name.size() - 4, 4, ".jxl") != 0) continue;
        struct stat info;
        require(lstat((folder + "/" + name).c_str(), &info) == 0 && S_ISREG(info.st_mode), "cannot stat " + name);
        total += static_cast<unsigned long long>(info.st_size);
    }
    return total;
}

// A number DONE writes with one decimal.
static double oneDecimal(const acquisition_protocol::Reply& reply, const string& key)
{
    const string& text = reply.values.at(key);
    const size_t point = text.find('.');
    require(point != string::npos && point > 0 && point + 2 == text.size() &&
            text.find_first_not_of("0123456789.") == string::npos, "DONE " + key + " is not one decimal: " + text);
    return stod(text);
}

static const char* const writer_fields[] = {"effort", "workers", "encode_ms", "drain_ms", "bytes"};

// A JPEG XL run's DONE: the writer's effort and threads, its mean encode time, the wait for the last frames and the
// frame files' size. A 32 x 32 frame encodes in ~0.07 ms, close to 0.0 at one decimal: encode_ms > 0 is checked on
// larger frames (jxlFrames).
static void writerFigures(Child& child, const acquisition_protocol::Reply& reply, int effort, const string& folder)
{
    for (const char* key : writer_fields)
        require(reply.values.count(key), string("DONE of a JPEG XL run lacks ") + key + "; " + contents(child.log));
    require(reply.values.at("effort") == to_string(effort), "DONE effort is not " + to_string(effort));
    require(reply.values.at("workers") == to_string(frame_jxl::acquisition_workers(thread::hardware_concurrency())),
            "DONE workers is not acquisition_workers(hardware threads): " + reply.values.at("workers"));
    require(oneDecimal(reply, "encode_ms") >= 0 && oneDecimal(reply, "drain_ms") >= 0, "DONE writer times out of range");
    require(reply.values.at("bytes") == to_string(jxlBytes(folder)),
            "DONE bytes is not the frame files' size: " + reply.values.at("bytes"));
}

static void noWriterFigures(const acquisition_protocol::Reply& reply)
{
    for (const char* key : writer_fields)
        require(!reply.values.count(key), string("DONE without a JPEG XL writer has ") + key);
}

static void fermatRuns(Scratch& scratch, const string& identity)
{
    const string folder = scratch.directory("fermat"), config = scratch.config + "/acquisition.conf";
    const string original = contents(config);
    put(config, original + "FERMAT_SHIFT 0.25\nFERMAT_TURN_DEG 22\nFERMAT_STRIDE 7\n");
    put(folder + "/i000.pgm", "untouched");
    Child child(scratch, "fermat", launch(identity));
    child.reply("HELLO");
    for (auto args : vector<vector<string>>{{"--FERMAT_SHIFT", "1"}, {"--FERMAT_STRIDE", "3.0"},
            {"--FERMAT_TURN_DEG", "0x1p1"}, {"--FERMAT_SHIFT", "0.5", "--FSM_SCHEDULE", "unused"},
            {"--SCAN_PATTERN", "UNIFORM3D", "--FERMAT_STRIDE", "2"}}) {
        auto command = run(folder, 400);
        command.insert(command.end(), args.begin(), args.end());
        child.send(command);
        require(child.reply("ERROR").values.at("message").find("nothing moved") != string::npos &&
                files(folder) == set<string>{"i000.pgm"} && contents(folder + "/i000.pgm") == "untouched" &&
                contents(child.audit).empty(), "invalid FERMAT RUN touched files or hardware");
    }
    for (int stride : {1, 3, 0}) {
        auto command = run(folder, 400);
        if (stride) command.insert(command.end(), {"--FERMAT_SHIFT", "0.500000", "--FERMAT_TURN_DEG", "137.507764",
                                                    "--FERMAT_STRIDE", to_string(stride)});
        child.send(command);
        // 400 frames take longer than the ordinary short-run reply timeout on the Fake camera.
        child.readMore(45000);
        done(child, 0, 400);
        const string suffix = stride == 3 ? "_band1of3_stride3" : stride == 1 ? "_band1of3" : "";
        istringstream fixture(contents("tests/fixtures/fermat_rings_rig_400" + suffix + ".csv"));
        istringstream recorded(contents(folder + "/fsm_frame_commands.csv"));
        string expected, actual;
        for (int i = 0; i <= 400; ++i) {
            require(getline(fixture, expected) && getline(recorded, actual), "short FERMAT table");
            // Compare through normalized Y. The simulated camera uses different voltage limits.
            for (int col = 0; col < 2; ++col) {
                expected.erase(expected.rfind(','));
                actual.erase(actual.rfind(','));
            }
            require(expected == actual, "FERMAT RUN table differs at row " + to_string(i));
        }
    }
    auto unturned = run(folder, 3);
    unturned.insert(unturned.end(), {"--SCAN_PATTERN", "ROSACE", "--FERMAT_SHIFT", "0",
                                     "--FERMAT_TURN_DEG", "0.0", "--FERMAT_STRIDE", "1"});
    child.send(unturned);
    done(child, 0, 3);
    child.send({"QUIT"});
    child.reply("BYE");
    require(child.wait() == 0, "FERMAT session failed");
    child.cleaned();
    put(config, original);
}

static void protocolRuns(Scratch& scratch, const string& identity, double expected_exposure_us)
{
    const string first = scratch.directory("first run µ"), second = scratch.directory("second"), third = scratch.directory("third");
    put(first + "/sentinel", "keep until RUN");
    Child child(scratch, "protocol", launch(identity));
    const auto hello = child.reply("HELLO");
    require(hello.values.at("protocol") == "5" && hello.values.at("core_version") == "1" &&
            hello.values.at("camera") == identity &&
            hello.values.at("roi") == "32,0,0" && hello.values.at("format") == "Mono8", "incorrect HELLO");
    const double exposure_us = stod(hello.values.at("exposure_us"));
    require(std::isfinite(exposure_us) && exposure_us > 0 && exposure_us == expected_exposure_us,
            "HELLO exposure did not match the Fake camera");
    require(exists(first + "/sentinel") && contents(child.audit).empty(), "startup cleared files or moved DAC");
    child.send({"EXPOSURE", "1234.6"});
    auto exposure = child.reply("EXPOSURE");
    require(stod(exposure.values.at("us")) == 1234 && exposure.values.at("auto") == "0" &&
            exposure.values.at("error").empty(), "exposure did not use camera read-back");
    child.send({"EXPOSURE", "nan"});
    exposure = child.reply("EXPOSURE");
    require(!exposure.values.at("error").empty() && stod(exposure.values.at("us")) == 1234, "failed exposure lacked reply");
    const string command = acquisition_protocol::joinWords(run(first));
    child.sendRaw(command.substr(0, command.size()/2));
    pollfd fd = {child.output, POLLIN, 0};
    require(poll(&fd, 1, 40) == 0 && exists(first + "/sentinel"), "partial command was executed");
    child.sendRaw(command.substr(command.size()/2) + "\r\n");
    done(child, 0, 3);
    const auto first_rows = outputs(first, 3, 32, false, CV_8UC1, {"sentinel"});
    require(contents(first + "/sentinel") == "keep until RUN", "successful RUN removed the user's sentinel");
    // Every geometry/format mismatch is refused before clearing or any DAC write (including parks).
    for (const auto& mismatch : vector<pair<string,string>>{{"DIM_ROI", "16"}, {"DIM_ROI", "-1"}, {"OFFSET_ROI_X", "1"},
            {"OFFSET_ROI_Y", "1"}, {"PIXEL_FORMAT", "Mono16"}}) {
        put(second + "/sentinel", "untouched");
        const string before = contents(child.audit);
        auto command = run(second); command.push_back("--" + mismatch.first); command.push_back(mismatch.second);
        child.send(command); done(child, 1, 0);
        require(contents(second + "/sentinel") == "untouched" && files(second).size() == 1 && contents(child.audit) == before,
                "refused RUN cleared files or moved hardware");
    }
    child.sendRaw("\"unterminated\nUNKNOWN\nRUN --NB_HOLO\nQUIT extra\n");
    for (int i = 0; i < 4; ++i) child.reply("ERROR");
    for (const auto& bad : vector<pair<vector<string>, string>>{
            {{"RUN", "--FOO", "1"}, "--FOO"},
            {{"RUN", "--NB_HOLO", "3", "--NB_HOLO", "4"}, "--NB_HOLO"},
            {{"RUN", "--SESSION", "1"}, "--SESSION"}}) {
        const string before = contents(child.audit);
        child.send(bad.first);
        const string message = child.reply("ERROR").values.at("message");
        require(message.find(bad.second) != string::npos &&
                message.find("valid keys: " + acquisition_protocol::validKeys(acquisition_protocol::ArgumentOrigin::Run)) != string::npos,
                "RUN argument error omitted bad word or valid keys");
        require(contents(child.audit) == before && files(second) == set<string>{"sentinel"},
                "malformed RUN touched files or hardware");
    }
    // Queue exposure, another RUN and QUIT during a RUN. Replies must retain command order.
    child.send(run(second, 4, 20));
    child.send({"EXPOSURE", "2000.75"});
    auto reference = run(third, 2); reference.insert(reference.end(), {"--AMPLI_REF", "1"});
    child.send(reference);
    child.send({"QUIT"});
    done(child, 0, 4);
    exposure = child.reply("EXPOSURE");
    require(stod(exposure.values.at("us")) == 2000 && exposure.values.at("error").empty(), "queued exposure failed");
    done(child, 0, 2);
    child.reply("BYE"); child.expectEof();
    require(child.wait() == 0, "QUIT exit was nonzero"); child.cleaned();
    const auto second_rows = outputs(second, 4, 32, false, CV_8UC1, {"sentinel"});
    require(contents(second + "/sentinel") == "untouched", "queued RUN removed the user's sentinel");
    outputs(third, 2, 32, true);
    require(first_rows.back().frame_id != second_rows.front().frame_id, "buffer crossed RUN boundaries");
}

static void idleEof(Scratch& scratch, const string& identity, bool incomplete)
{
    const string name = incomplete ? "incomplete" : "idle";
    Child child(scratch, name, launch(identity));
    child.reply("HELLO");
    if (incomplete) child.sendRaw("RUN --CHEMIN_ACQUIS \"unfinished");
    child.closeInput(); child.expectEof();
    require(child.wait() == 0, "idle EOF exit was nonzero"); child.cleaned();
    require(contents(child.audit) == "dac 0 0\nfree_run 1 0\n", "idle EOF did not park before camera teardown");
}

static void deferredRunConfig(Scratch& scratch, const string& identity)
{
    const string valid_config = contents(scratch.config + "/acquisition.conf");
    const vector<pair<string, string>> invalid_settings = {
        {"NXMAX 8\n", ""}, // Missing optics make derivation impossible without the RUN's --NXMAX.
        {"SCAN_PATTERN FERMAT\n", "SCAN_PATTERN invalid\n"},
        {"FSM_SETTLE_MS 0\n", "FSM_SETTLE_MS -2\n"},
        {"FSM_OVERLAP 0\n", "FSM_OVERLAP 2\n"},
        {"FSM_OVERLAP_MARGIN_US 500\n", "FSM_OVERLAP_MARGIN_US -1\n"}
    };
    for (size_t i = 0; i < invalid_settings.size(); ++i) {
        string config = valid_config;
        const auto& setting = invalid_settings[i];
        const size_t position = config.find(setting.first);
        require(position != string::npos, "missing fixture setting " + setting.first);
        config.replace(position, setting.first.size(), setting.second);
        put(scratch.config + "/acquisition.conf", config);
        const string name = "deferred-config-" + to_string(i), folder = scratch.directory(name);
        put(folder + "/sentinel", "untouched");
        // Exercise both launch overrides and settings taken from the live config.
        const vector<string> args = i % 2 == 0 ? launch(identity)
            : vector<string>{"--SESSION", "1", "--CAMERA_ID", identity};
        Child child(scratch, name, args);
        const auto hello = child.reply("HELLO");
        require(hello.values.at("roi") == "32,0,0" && hello.values.at("format") == "Mono8",
                "invalid live run setting blocked connection setup");
        require(contents(child.audit).empty() && exists(folder + "/sentinel"),
                "startup cleared files or moved the DAC");
        // Invalid live values must still be refused by RUN before any files or hardware change.
        child.send({"RUN", "--CHEMIN_ACQUIS", folder}); done(child, 1, 0);
        require(contents(folder + "/sentinel") == "untouched" && files(folder).size() == 1 && contents(child.audit).empty(),
                "invalid RUN cleared files or moved hardware");
        auto command = run(folder);
        command.insert(command.end(), {"--SCAN_PATTERN", "FERMAT", "--FSM_OVERLAP", "0", "--FSM_OVERLAP_MARGIN_US", "500"});
        child.send(command); done(child, 0, 3);
        child.send({"QUIT"}); child.reply("BYE"); child.expectEof();
        require(child.wait() == 0, "overridden RUN poisoned the session"); child.cleaned();
        outputs(folder, 3, 32, false, CV_8UC1, {"sentinel"});
        require(contents(folder + "/sentinel") == "untouched", "overridden RUN removed the user's sentinel");
    }
    scratch.writeConfig(false);
}

static void randomPolarStops(Scratch& scratch, const string& identity)
{
    vector<ScanFrameCommand> commands;
    string error;
    int checks = 0;
    require(!build_scan_frame_commands("RANDOM_POLAR", 64, Var2D{8, 8}, 3,
                -1, 1, -1, 1, 1, 42, 0, 0, 1, commands, error, [&]() { return ++checks == 8; }) &&
            checks == 8 && commands.empty() && error.find("stopped") != string::npos,
            "RANDOM_POLAR retry loop ignored the stop predicate");

    const string folder = scratch.directory("random-polar-limit");
    put(folder + "/sentinel", "untouched");
    Child child(scratch, "random-polar-limit", launch(identity));
    child.reply("HELLO");
    auto command = run(folder, 64);
    command[4] = "4"; // Replace run()'s NXMAX rather than providing a duplicate key.
    command.insert(command.end(), {"--SCAN_PATTERN", "RANDOM_POLAR"});
    const string before = contents(child.audit);
    child.send(command);
    const auto reply = child.reply("DONE");
    require(reply.values.at("status") == "1" && reply.values.at("frames") == "0" &&
            reply.values.at("error").find("RANDOM_POLAR exhausted its sampling attempt limit") != string::npos,
            "unreachable RANDOM_POLAR count did not fail with a clear error");
    require(contents(folder + "/sentinel") == "untouched" && files(folder).size() == 1 &&
            contents(child.audit) == before, "RANDOM_POLAR failure cleared files or moved hardware");
    child.send({"QUIT"}); child.reply("BYE"); child.expectEof();
    require(child.wait() == 0, "RANDOM_POLAR failure poisoned the session"); child.cleaned();
}

// The commanded voltages of a run's fsm_frame_commands.csv, one pair per row.
static vector<pair<double, double>> commandVolts(const string& folder)
{
    istringstream table(contents(folder + "/fsm_frame_commands.csv"));
    string line;
    require(static_cast<bool>(getline(table, line)) && line.find(",command_vx_v,command_vy_v") != string::npos,
            "no frame command table in " + folder);
    vector<pair<double, double>> volts;
    while (getline(table, line)) {
        std::replace(line.begin(), line.end(), ',', ' ');
        istringstream fields(line);
        double skipped = 0, x = NAN, y = NAN;
        require(static_cast<bool>(fields >> skipped >> skipped >> skipped >> skipped >> skipped >> x >> y),
                "bad frame command row in " + folder + ": " + line);
        volts.push_back(make_pair(x, y));
    }
    return volts;
}

// B430, session protocol 4: two RUN lines that differ only in NA_COND_LIM start the mirror at the same centre, the
// limits' middle, and scale every command's distance from it by NA_COND_LIM.
static void scanCentreRuns(Scratch& scratch, const string& identity)
{
    const string wide = scratch.directory("scan-centre-0.965"), narrow = scratch.directory("scan-centre-0.62");
    Child child(scratch, "scan-centre", launch(identity));
    child.reply("HELLO");
    vector<pair<double, double>> centre_moves;
    for (const pair<string, string>& folder_na : {make_pair(wide, string("0.965")), make_pair(narrow, string("0.62"))}) {
        auto command = run(folder_na.first, 5);
        command.insert(command.end(), {"--VXMIN", "-4.1542", "--VXMAX", "3.558", "--VYMIN", "-3.128", "--VYMAX", "2.2485",
                                       "--NA_COND_LIM", folder_na.second});
        const size_t before = contents(child.audit).size();
        child.send(command);
        done(child, 0, 5);
        outputs(folder_na.first, 5);
        istringstream events(contents(child.audit).substr(before));
        string event;
        double x = NAN, y = NAN;
        require(static_cast<bool>(events >> event >> x >> y) && event == "dac", "RUN did not start with a DAC write");
        centre_moves.push_back(make_pair(x, y));
    }
    // The limits are compared as doubles: float would read 4.0000001..4 as a fixed X axis and run (Astra F2).
    const string reversed = scratch.directory("scan-centre-reversed");
    put(reversed + "/sentinel", "untouched");
    auto command = run(reversed, 5);
    command.insert(command.end(), {"--VXMIN", "4.0000001", "--VXMAX", "4"});
    const string before = contents(child.audit);
    child.send(command);
    const string refusal = done(child, 1, 0).values.at("error");
    require(refusal.find("VXMIN..VXMAX (") != string::npos && refusal.find("is not a range") != string::npos,
            "limits reversed by less than float resolution were not refused: " + refusal);
    require(contents(reversed + "/sentinel") == "untouched" && files(reversed).size() == 1 &&
            contents(child.audit) == before, "the reversed-limit RUN cleared files or moved hardware");
    child.send({"QUIT"}); child.reply("BYE"); child.expectEof();
    require(child.wait() == 0, "scan-centre session failed"); child.cleaned();
    const vector<pair<double, double>> a = commandVolts(wide), b = commandVolts(narrow);
    require(a.size() == 5 && b.size() == 5, "scan-centre runs wrote the wrong row count");
    require(a[0] == b[0], "NA_COND_LIM moved the scan centre");
    require(std::abs(a[0].first - -0.2981) < 1e-6 && std::abs(a[0].second - -0.43975) < 1e-6,
            "the scan centre is not the limits' middle");
    for (const pair<double, double>& move : centre_moves)
        require(std::abs(move.first - a[0].first) < 1e-6 && std::abs(move.second - a[0].second) < 1e-6,
                "the mirror did not start at the scan centre");
    const double ratio = 0.62 / 0.965;
    for (size_t row = 1; row < a.size(); ++row)
        require(std::abs((b[row].first - b[0].first) - ratio * (a[row].first - a[0].first)) <= 1e-6 &&
                std::abs((b[row].second - b[0].second) - ratio * (a[row].second - a[0].second)) <= 1e-6,
                "NA_COND_LIM did not scale row " + to_string(row) + "'s distance from the scan centre");
}

static void cliPromptStop(Scratch& scratch)
{
    const string folder = scratch.directory("cli-prompt-stop");
    auto args = run(folder); args.erase(args.begin());
    Child child(scratch, "cli-prompt-stop", args, false, "", []() {
        // Fake exposes one camera; exercise the multiple-camera prompt while the
        // real CLI stack owns its open DAC, so its signal cleanup is also checked.
        test_after_dac_open = []() { PromptCameraSelection(2); };
    });
    const auto deadline = chrono::steady_clock::now() + chrono::seconds(5);
    string diagnostic;
    while (diagnostic.find("Select camera [0-1]: ") == string::npos) {
        require(chrono::steady_clock::now() < deadline, "CLI did not reach camera prompt");
        // The prompt has no newline; read raw CLI diagnostics until it is visible.
        pollfd fd = {child.output, POLLIN, 0};
        const int ready = poll(&fd, 1, 50);
        if (ready < 0 && errno == EINTR) continue;
        require(ready >= 0, "cannot wait for camera prompt");
        if (!ready) continue;
        char bytes[4096];
        const ssize_t count = read(child.output, bytes, sizeof(bytes));
        require(count > 0, "CLI exited before camera prompt; " + contents(child.log));
        diagnostic.append(bytes, static_cast<size_t>(count));
    }
    child.sendRaw(" 1"); // Partial formatted input must not bypass the stop checks.
    require(kill(child.pid, SIGTERM) == 0, "cannot stop camera prompt");
    while (!child.eof) { child.readMore(); child.lines.clear(); }
    require(child.wait() == 1, "camera prompt stop did not return status 1");
    require(contents(child.audit) == "dac 0 0\n", "camera prompt stop did not park the open DAC");
}

static void eofAfterRun(Scratch& scratch, const string& identity)
{
    const string folder = scratch.directory("eof-after-run"), ready = scratch.path + "/before-done";
    Child child(scratch, "eof-after-run", launch(identity), false, "", [&]() {
        test_before_done = [&]() {
            put(ready, "ready");
            const auto deadline = chrono::steady_clock::now() + chrono::seconds(5);
            while (!StopRequested()) {
                require(chrono::steady_clock::now() < deadline, "EOF did not arrive before DONE");
                this_thread::sleep_for(chrono::milliseconds(1));
            }
        };
    });
    child.reply("HELLO"); child.send(run(folder));
    const auto deadline = chrono::steady_clock::now() + chrono::seconds(5);
    while (!exists(ready)) {
        require(chrono::steady_clock::now() < deadline, "RUN did not reach DONE");
        this_thread::sleep_for(chrono::milliseconds(1));
    }
    child.closeInput();
    done(child, 0, 3); child.expectEof();
    require(child.wait() == 0, "EOF after RUN changed the idle exit status");
    child.cleaned(); outputs(folder, 3);
}

static void waitForFrame(const string& folder)
{
    const auto deadline = chrono::steady_clock::now() + chrono::seconds(5);
    while (!exists(folder + "/i000.pgm")) {
        require(chrono::steady_clock::now() < deadline, "RUN did not produce its first frame");
        this_thread::sleep_for(chrono::milliseconds(2));
    }
}

static void activeStop(Scratch& scratch, const string& identity, int signal_number, bool cli = false, bool broken_pipe = false)
{
    const string name = cli ? "cli-stop" : (broken_pipe ? "broken-pipe" : (signal_number ? "signal" : "active-eof"));
    const string folder = scratch.directory(name);
    vector<string> args = cli ? run(folder, 100, 30) : launch(identity);
    if (cli) args.erase(args.begin());
    Child child(scratch, name, args);
    if (!cli) { child.reply("HELLO"); child.send(run(folder, 100, 30)); }
    waitForFrame(folder);
    if (broken_pipe) { close(child.output); child.output = -1; }
    if (signal_number) require(kill(child.pid, signal_number) == 0, "kill failed");
    else child.closeInput();
    int frames = 0;
    if (broken_pipe) {
        require(child.wait() == 1, "broken reply pipe bypassed normal stop");
        for (const auto& name : files(folder)) if (name.size() >= 5 && name.substr(name.size()-4) == ".pgm") ++frames;
    } else if (!cli) {
        const auto reply = child.reply("DONE");
        frames = stoi(reply.values.at("frames"));
        require(reply.values.at("status") == "1" && frames > 0 && frames < 100 &&
                reply.values.at("error") == "acquisition stopped",
                "active stop did not return partial DONE status 1: " + reply.values.at("error"));
        child.expectEof();
    } else {
        while (!child.eof) { child.readMore(); child.lines.clear(); } // CLI diagnostics use stdout.
        for (const auto& name : files(folder)) if (name.size() >= 5 && name.substr(name.size()-4) == ".pgm") ++frames;
    }
    if (!broken_pipe) require(child.wait() == 1, "active stop did not preserve original SIGINT exit status");
    child.cleaned();
    vector<FrameTiming> rows;
    int settle;
    string error;
    require(read_frame_timing_csv(folder + "/frame_timing.csv", rows, settle, error), "partial timing missing: " + error);
    require(rows.size() >= static_cast<size_t>(frames) && rows.size() < 100, "incorrect partial timing");
    require(exists(folder + "/frame_timing_summary.json"), "partial summary missing");
}

// A write failure keeps the original -1 -> shell 255 mapping, then leaves the session usable.
static void failedRun(Scratch& scratch, const string& identity)
{
    const string failed = scratch.directory("write-failure"), valid = scratch.directory("after-failure");
    Child child(scratch, "failed-run", launch(identity), false, failed + "/i000.pgm");
    child.reply("HELLO");
    child.send(run(failed)); done(child, 255, 0);
    require(exists(failed + "/frame_timing.csv") && exists(failed + "/frame_timing_summary.json"), "failure timing absent");
    child.send(run(valid)); done(child, 0, 3);
    const string probe = scratch.directory("probe"), schedule = scratch.path + "/probe.csv";
    const string schedule_text = "vx_v,vy_v,settle_ms,label\n0.2,0.1,2,first\n-0.2,-0.1,3,second\n";
    put(schedule, schedule_text);
    auto command = run(probe);
    command.insert(command.end(), {"--FSM_SCHEDULE", schedule, "--FSM_OVERLAP", "1", "--AMPLI_REF", "1",
                                   "--FERMAT_SHIFT", "0.000000", "--FERMAT_TURN_DEG", "0", "--FERMAT_STRIDE", "1"});
    child.send(command); done(child, 0, 2);
    require(contents(probe + "/fsm_schedule.csv") == schedule_text, "session probe changed the schedule copy");
    require((files(probe) == set<string>{"fsm_schedule.csv", "fsm_frame_commands.csv", "frame_timing.csv",
            "frame_timing_summary.json", "i000.pgm", "i001.pgm"}), "incorrect probe file list/reference suppression");
    vector<FrameTiming> rows;
    string error;
    int settle;
    require(read_frame_timing_csv(probe + "/frame_timing.csv", rows, settle, error) && rows.size() == 2 &&
            rows[0].settle_ms == 2 && rows[1].settle_ms == 3, "probe lost per-frame settles");
    require(contents(probe + "/frame_timing_summary.json").find(fsm_schedule_sequential_reason) != string::npos,
            "probe did not force sequential capture");
    // A schedule never pipelines, and the camera's frame period is not read for it (B425).
    require(contents(probe + "/frame_timing_summary.json").find("\"pipelined\": false,\n  \"trigger_spacing_ms\": null,\n"
                                                                "  \"pipeline_fallback_reason\": null,") != string::npos,
            "an FSM schedule run has pipeline keys");
    child.send({"QUIT"}); child.reply("BYE"); child.expectEof();
    require(child.wait() == 0, "failed RUN poisoned the session"); child.cleaned(); outputs(valid, 3);
}

// Inject after cleanup, using an arm file outside the run folder between RUNs.
static void takenOutputs(Scratch& scratch, const string& identity)
{
    const string folder = scratch.directory("taken-outputs"), arm = scratch.path + "/arm-output";
    const vector<string> names = {"i001.pgm", "frame_timing.csv", "fsm_frame_commands.csv",
                                  "Intensite_ref.pgm", "frame_timing_summary.json", "fsm_schedule.csv"};
    const string schedule = scratch.path + "/taken-schedule.csv";
    put(schedule, "vx_v,vy_v,settle_ms,label\n0,0,0,centre\n0.1,0.1,0,step\n");
    Child child(scratch, "taken-outputs", launch(identity), false, "", [&]() {
        const auto audit_event = test_hardware_event;
        test_hardware_event = [&, audit_event](const string& event, double x, double y) {
            audit_event(event, x, y);
            if (event != "dac" || !exists(arm)) return;
            istringstream names(contents(arm));
            require(unlink(arm.c_str()) == 0, "cannot disarm injection");
            string name;
            while (getline(names, name))
                require(symlink((scratch.path + "/outside-" + name).c_str(), (folder + "/" + name).c_str()) == 0,
                        "cannot plant output symlink");
        };
    });
    child.reply("HELLO");
    for (const string& name : names) {
        const string outside = scratch.path + "/outside-" + name;
        put(outside, "outside content " + name);
        put(arm, name);
        auto command = run(folder);
        if (name == "Intensite_ref.pgm") command.insert(command.end(), {"--AMPLI_REF", "1"});
        if (name == "fsm_schedule.csv") command.insert(command.end(), {"--FSM_SCHEDULE", schedule});
        child.send(command);
        const auto reply = child.reply("DONE");
        const bool before_camera = name == "fsm_frame_commands.csv" || name == "fsm_schedule.csv";
        require(reply.values.at("status") == (before_camera ? "1" : "255") &&
                reply.values.at("error").find(folder + "/" + name) != string::npos &&
                reply.values.at("error").find("nothing was overwritten") != string::npos,
                "taken output lacked its failure/name: " + contents(child.log));
        require(contents(outside) == "outside content " + name, "output write followed symlink " + name);
        struct stat info;
        require(lstat((folder + "/" + name).c_str(), &info) == 0 && S_ISLNK(info.st_mode),
                "output write replaced symlink " + name);
        child.send(run(folder)); done(child, 0, 3);
        outputs(folder, 3);
    }
    // Keep the first scan error and still warn about timing collisions after a failed scan.
    put(arm, "i001.pgm\nframe_timing.csv\nframe_timing_summary.json");
    child.send(run(folder));
    const auto reply = child.reply("DONE");
    require(reply.values.at("status") == "255" && reply.values.at("frames") == "1" &&
            reply.values.at("error").find("i001.pgm") != string::npos,
            "timing collision replaced the first scan error");
    const string log = contents(child.log);
    for (const string& name : {"frame_timing.csv", "frame_timing_summary.json"}) {
        const string label = name == "frame_timing.csv" ? "frame timing" : "frame timing summary";
        require(log.find("Warning: cannot write the " + label + ": refusing to write \"" + folder + "/" + name) != string::npos,
                "timing collision after scan failure did not warn");
    }
    for (const string& name : names)
        require(contents(scratch.path + "/outside-" + name) == "outside content " + name,
                "failed scan changed outside content " + name);
    child.send(run(folder)); done(child, 0, 3); outputs(folder, 3);
    child.send({"QUIT"}); child.reply("BYE"); child.expectEof();
    require(child.wait() == 0, "taken output poisoned session"); child.cleaned();
}

static void cliClearRefusal(Scratch& scratch, const string& folder, const string& name)
{
    auto args = run(folder); args.erase(args.begin());
    Child child(scratch, name, args);
    string diagnostic;
    while (!child.eof) {
        child.readMore();
        while (!child.lines.empty()) { diagnostic += child.lines.front() + '\n'; child.lines.pop_front(); }
    }
    require(child.wait() == 1, "CLI did not refuse the failed clear with exit 1");
    require(contents(child.log).find(folder) != string::npos, "CLI clear error omitted the folder");
    require(contents(child.audit).empty(), "CLI opened/moved hardware after a failed clear");
}

static void cleanupPreservation(Scratch& scratch, const string& identity)
{
    for (bool session : {false, true}) {
        const string name = session ? "session-cleanup" : "cli-cleanup", folder = scratch.directory(name);
        const vector<string> stale = {"i007.pgm", "i0000.pgm", "i000.jxl", "i0123.jxl", "Intensite_ref.pgm", "frame_timing.csv",
            "frame_timing_summary.json", "fsm_frame_commands.csv", "fsm_frame_commands.csv.tmp",
            "fsm_schedule.csv", "fsm_schedule.csv.tmp"};
        for (const string& file : stale) put(folder + "/" + file, "stale");
        set<string> kept = {"notes.txt", "Mask.png", ".hidden", "i01.pgm", "i000.pgm.bak", "i01.jxl", "i000.jxl.bak",
            "acquisition.conf", "processing.conf", "config/", "user-link"};
        for (const string& file : {"notes.txt", "Mask.png", ".hidden", "i01.pgm", "i000.pgm.bak", "i01.jxl", "i000.jxl.bak",
                "acquisition.conf", "processing.conf"}) put(folder + "/" + file, "user content");
        require(mkdir((folder + "/config").c_str(), 0700) == 0, "cannot make preserved directory");
        put(folder + "/config/inside", "nested content");
        const string target = scratch.path + "/" + name + "-target";
        put(target, "outside target");
        require(symlink(target.c_str(), (folder + "/i009.pgm").c_str()) == 0, "cannot create own-output symlink");
        require(symlink("notes.txt", (folder + "/user-link").c_str()) == 0, "cannot create user symlink");
        require(symlink("missing-target", (folder + "/i011.pgm").c_str()) == 0, "cannot create dangling own-output symlink");
        require(symlink(target.c_str(), (folder + "/i012.jxl").c_str()) == 0, "cannot create own-output JPEG XL symlink");
        // Exercise warning sorting and the limit without hiding any of the named user entries above.
        for (int k = 0; k < 25; ++k) {
            const string file = cv::format("z-user-%02d", k);
            put(folder + "/" + file, "user content"); kept.insert(file);
        }
        auto args = run(folder); args.erase(args.begin());
        Child child(scratch, name, session ? launch(identity) : args);
        if (session) {
            child.reply("HELLO"); child.send(run(folder)); done(child, 0, 3);
            child.send({"QUIT"}); child.reply("BYE"); child.expectEof();
        } else stdoutText(child);
        require(child.wait() == 0, "cleanup preservation run failed: " + contents(child.log)); child.cleaned();
        set<string> seeded;
        for (const string& entry : kept) seeded.insert(entry.back() == '/' ? entry.substr(0, entry.size() - 1) : entry);
        outputs(folder, 3, 32, false, CV_8UC1, seeded);
        for (const string& file : {"i007.pgm", "i0000.pgm", "i000.jxl", "i0123.jxl", "Intensite_ref.pgm", "fsm_frame_commands.csv.tmp",
                "fsm_schedule.csv", "fsm_schedule.csv.tmp", "i009.pgm", "i011.pgm", "i012.jxl"}) {
            struct stat info;
            require(lstat((folder + "/" + file).c_str(), &info) != 0 && errno == ENOENT, "stale output survived: " + file);
        }
        require(contents(target) == "outside target", "cleanup followed an own-output symlink");
        for (const string& entry : kept) {
            const string path = folder + "/" + entry;
            struct stat info;
            require(lstat(path.c_str(), &info) == 0, "user entry disappeared: " + entry);
            if (entry.back() == '/') require(contents(path + "inside") == "nested content", "nested user file changed");
            else require(contents(path) == "user content", "user file changed: " + entry);
        }
        const string log = contents(child.log), prefix = "Warning: kept entries in \"" + folder + "\": ";
        string expected = prefix;
        size_t count = 0;
        for (const string& entry : kept) {
            if (count == 20) break;
            if (count++) expected += ", ";
            expected += '"' + entry + '"';
        }
        expected += ", ... and " + to_string(kept.size() - 20) + " more\n";
        const size_t position = log.find(expected);
        require(position != string::npos && log.find(prefix, position + expected.size()) == string::npos,
                "kept-entry warning was missing, unsorted, repeated or unbounded: " + log);
    }
    // CHEMIN_ACQUIS through a symlink: the cleanup works in the target folder and keeps its user files.
    const string target = scratch.directory("linked-cleanup-target"), link = scratch.path + "/linked-cleanup";
    require(symlink(target.c_str(), link.c_str()) == 0, "cannot create folder symlink");
    for (const string& file : {"i007.pgm", "frame_timing.csv"}) put(target + "/" + file, "stale");
    put(target + "/notes.txt", "user content");
    auto args = run(link); args.erase(args.begin());
    Child child(scratch, "linked-cleanup", args);
    stdoutText(child);
    require(child.wait() == 0, "cleanup through a folder symlink failed: " + contents(child.log)); child.cleaned();
    outputs(target, 3, 32, false, CV_8UC1, {"notes.txt"});
    struct stat info;
    require(lstat((target + "/i007.pgm").c_str(), &info) != 0 && errno == ENOENT,
            "stale output survived behind the symlink");
    require(contents(target + "/notes.txt") == "user content" && lstat(link.c_str(), &info) == 0 &&
            S_ISLNK(info.st_mode), "cleanup through a folder symlink changed a user file or the link");
}

static void clearRefusals(Scratch& scratch, const string& identity)
{
    const string valid = scratch.directory("after-clear-refusal");
    Child child(scratch, "clear-refusal", launch(identity));
    child.reply("HELLO");
    auto refused = [&](const string& folder, const string& reason) {
        const string before = contents(child.audit);
        child.send(run(folder));
        const auto reply = child.reply("DONE");
        require(reply.values.at("status") == "1" && reply.values.at("frames") == "0" &&
                reply.values.at("error").find(folder) != string::npos &&
                reply.values.at("error").find(reason) != string::npos, "failed clear lacked DONE status 1/folder/reason");
        require(contents(child.audit) == before, "failed clear moved hardware");
    };
    for (const string& archived : {"i003.png"}) {
        const string folder = scratch.directory("archived-" + archived);
        put(folder + "/" + archived, "archived frame");
        put(folder + "/i000.pgm", "earlier frame"); // Sorts before the PNG; must not be removed first.
        put(folder + "/i000.jxl", "earlier JPEG XL frame"); // An own output since FRAME_FORMAT jxl; kept by a refusal too.
        put(folder + "/frame_timing.csv", "earlier timing");
        refused(folder, '"' + archived + "\"; choose an empty folder");
        cliClearRefusal(scratch, folder, "cli-archived-" + archived);
        require(contents(folder + "/" + archived) == "archived frame" &&
                contents(folder + "/i000.pgm") == "earlier frame" &&
                contents(folder + "/i000.jxl") == "earlier JPEG XL frame" &&
                contents(folder + "/frame_timing.csv") == "earlier timing" && files(folder).size() == 4,
                "archive refusal deleted or wrote files");
    }
    // An own-output name that is not a regular file or symlink would be written by the run: refused, nothing deleted.
    for (const string& blocker : {"i008.pgm", "i010.pgm", "frame_timing.csv"}) {
        const string folder = scratch.directory("not-regular-" + blocker);
        put(folder + "/i000.pgm", "earlier frame"); // Sorts first and is deletable; must survive the refusal.
        put(folder + "/notes.txt", "user content");
        const bool directory = blocker == "i008.pgm";
        if (directory) {
            require(mkdir((folder + "/" + blocker).c_str(), 0700) == 0, "cannot make own-output directory");
            put(folder + "/" + blocker + "/inside", "nested content");
        } else require(mkfifo((folder + "/" + blocker).c_str(), 0600) == 0, "cannot create own-output FIFO");
        refused(folder, "own output name \"" + blocker + "\" is not a regular file; choose an empty folder");
        cliClearRefusal(scratch, folder, "cli-not-regular-" + blocker);
        struct stat info;
        require(lstat((folder + "/" + blocker).c_str(), &info) == 0 &&
                (directory ? S_ISDIR(info.st_mode) && contents(folder + "/" + blocker + "/inside") == "nested content"
                           : S_ISFIFO(info.st_mode)) &&
                contents(folder + "/i000.pgm") == "earlier frame" && contents(folder + "/notes.txt") == "user content" &&
                files(folder).size() == 3, "not-regular own-output refusal deleted or wrote entries");
        require(contents(scratch.path + "/cli-not-regular-" + blocker + ".log").find("Warning: kept entries") == string::npos,
                "a refused cleanup printed a partial kept-entry warning");
    }
    refused(scratch.path + "/missing-folder", "opendir");
    cliClearRefusal(scratch, scratch.path + "/missing-folder", "cli-missing-folder");
    if (geteuid() != 0) {
        const string unreadable = scratch.directory("unreadable");
        put(unreadable + "/sentinel", "untouched");
        {
            struct RestoreMode {
                const string& path;
                ~RestoreMode() { chmod(path.c_str(), 0700); }
            } restore{unreadable};
            require(chmod(unreadable.c_str(), 0) == 0, "cannot make folder unreadable");
            refused(unreadable, "opendir");
            cliClearRefusal(scratch, unreadable, "cli-unreadable");
        }
        require(contents(unreadable + "/sentinel") == "untouched", "unreadable folder was cleared");
        const string blocked = scratch.directory("failed-removal");
        put(blocked + "/i007.pgm", "stale frame");
        {
            struct RestoreMode {
                const string& path;
                ~RestoreMode() { chmod(path.c_str(), 0700); }
            } restore{blocked};
            require(chmod(blocked.c_str(), 0500) == 0, "cannot make folder unwritable");
            refused(blocked, "i007.pgm");
            cliClearRefusal(scratch, blocked, "cli-failed-removal");
        }
        require(contents(blocked + "/i007.pgm") == "stale frame" && files(blocked).size() == 1,
                "failed unlink continued the run");
    } else {
        cout << "SKIP assertion: root bypasses folder permission checks.\n";
    }
    // A folder-open failure leaves the connection usable for a successful RUN and normal cleanup.
    child.send(run(valid)); done(child, 0, 3);
    child.send({"QUIT"}); child.reply("BYE"); child.expectEof();
    require(child.wait() == 0, "failed clear poisoned the session"); child.cleaned(); outputs(valid, 3);
}

static void startupCases(Scratch& scratch, const string& identity, const string& device_id)
{
    {
        Child child(scratch, "driver-exit", launch(identity), true);
        require(child.reply("ERROR").values.at("message").find("hardware driver") != string::npos,
                "direct driver exit omitted startup ERROR");
        child.expectEof(); require(child.wait() == 1, "direct driver exit changed status");
        require(contents(child.audit) == "dac 0 0\n", "direct driver exit skipped the DAC park");
    }
    {
        auto args = launch(identity); args.erase(args.begin() + 2, args.begin() + 4);
        Child child(scratch, "single-no-id", args);
        require(child.reply("HELLO").values.at("camera") == identity, "single-camera selection failed");
        child.send({"QUIT"}); child.reply("BYE"); child.expectEof();
        require(child.wait() == 0, "single-camera session failed"); child.cleaned();
    }
    {
        Child child(scratch, "missing-id", launch("does-not-exist"));
        require(child.reply("ERROR").values.at("message") == "selected camera does-not-exist not found",
                "startup camera selection failure lacks the requested identity");
        child.expectEof(); require(child.wait() == 255, "camera failure exit code changed");
        require(contents(child.audit) == "dac 0 0\n", "startup camera failure did not park DAC");
    }
    {
        // Path resolution is still required before opening the connection.
        put(scratch.config + "/config_manip.txt", "DIM_ROI 32\n");
        Child child(scratch, "invalid-config", launch(identity));
        child.reply("ERROR"); child.expectEof();
        require(child.wait() == 1 && contents(child.audit).empty(), "invalid startup config opened hardware");
        require(remove((scratch.config + "/config_manip.txt").c_str()) == 0, "cannot remove ambiguous config");
    }
    {
        const string folder = scratch.directory("mono16");
        Child child(scratch, "device-id-mono16", launch(device_id, "Mono16"));
        const auto hello = child.reply("HELLO");
        require(hello.values.at("camera") == identity && hello.values.at("format") == "Mono16", "device-id/format selection failed");
        auto command = run(folder); command.insert(command.end(), {"--PIXEL_FORMAT", "Mono16"});
        child.send(command); done(child, 0, 3);
        child.send({"QUIT"}); child.reply("BYE"); child.expectEof();
        require(child.wait() == 0, "Mono16 session failed"); child.cleaned();
        outputs(folder, 3, 32, false, CV_16UC1);
    }
}

// One frame of the parent's Fake camera in the given format. The caller unrefs it.
static ArvBuffer* fakeFrame(ArvCamera* camera, ArvPixelFormat format)
{
    GError* error = NULL;
    arv_camera_set_pixel_format(camera, format, &error);
    require(!error, "Fake camera refused a pixel format");
    ArvBuffer* buffer = arv_camera_acquisition(camera, 5000000, &error);
    require(buffer && !error && arv_buffer_get_status(buffer) == ARV_BUFFER_STATUS_SUCCESS &&
            arv_buffer_get_image_pixel_format(buffer) == format, "Fake camera gave no frame in the requested format");
    return buffer;
}

static void adapterFreshness(ArvCamera* camera)
{
    const RunFolder folder(".");
    const vector<ScanFrameCommand> commands;
    FrameLoopOptions options;
    AcquisitionFrameIO first(camera, NULL, NULL, folder, commands, options, 1, CV_8UC1, "Mono8", FrameFormat::pgm,
                             frame_jxl::acquisition_effort);
    first.first_latch.valid = true; first.first_latch.camera_ns = 12345;
    first.frames = 7; first.doodle_index = 4;
    this_thread::sleep_for(chrono::milliseconds(2));
    AcquisitionFrameIO second(camera, NULL, NULL, folder, commands, options, 1, CV_8UC1, "Mono8", FrameFormat::pgm,
                              frame_jxl::acquisition_effort);
    require(second.origin > first.origin && second.now_ms() < first.now_ms(), "run adapter reused the clock origin");
    require(!second.first_latch.valid && second.first_latch.camera_ns == 0 && second.frames == 0 && second.doodle_index == 0,
            "run adapter retained latch/progress state");
}

static void timingOutputFailures(Scratch& scratch, ArvCamera* camera)
{
    const vector<ScanFrameCommand> commands;
    FrameLoopOptions options;
    options.exposure_us = 1000;
    vector<FrameTiming> rows(3);
    for (size_t k = 0; k < rows.size(); ++k) {
        FrameTiming& row = rows[k];
        row.image_index = k;
        row.frame_id = k + 1;
        row.camera_timestamp_ns = 1000000000ULL + k * 10000000ULL;
        row.dac_start_ms = k * 10;
        row.dac_done_ms = row.dac_start_ms + 0.5;
        row.trigger_start_ms = row.dac_start_ms + 1;
        row.trigger_done_ms = row.dac_start_ms + 1.1;
        row.buffer_ms = row.dac_start_ms + 3;
        row.written_ms = row.dac_start_ms + 4;
    }
    require(!check_frame_timing(rows, options).suspect, "timing output fixture has invalid rows");
    auto finish = [&](AcquisitionFrameIO& io, bool success) {
        const string log = scratch.path + "/timing-finish.log";
        {
            cerr.flush(); fflush(stderr);
            const int saved = dup(STDERR_FILENO);
            require(saved >= 0, "cannot save stderr for timing test");
            struct RestoreStderr {
                int fd;
                ~RestoreStderr() { cerr.flush(); fflush(stderr); dup2(fd, STDERR_FILENO); close(fd); }
            } restore{saved};
            const int output = open(log.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0600);
            require(output >= 0, "cannot open timing test log");
            const int redirected = dup2(output, STDERR_FILENO);
            close(output);
            require(redirected >= 0, "cannot redirect timing test stderr");
            io.finish(rows, success, options);
        }
        return contents(log);
    };
    {
        const string path = scratch.directory("timing-read-only");
        const RunFolder folder(path);
        require(folder.fd() >= 0, "cannot open read-only timing test folder");
        struct RestoreMode {
            const string& path;
            ~RestoreMode() { chmod(path.c_str(), 0700); }
        } restore{path};
        require(chmod(path.c_str(), 0500) == 0, "cannot make timing folder read-only");
        const int probe = openat(folder.fd(), "permission-probe", O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW, 0600);
        if (probe >= 0) {
            close(probe);
            require(unlinkat(folder.fd(), "permission-probe", 0) == 0, "cannot remove timing permission probe");
            cout << "SKIP assertion: process can write to a 0500 directory (root/permission override); timing I/O case skipped.\n";
        } else {
            require(errno == EACCES, "timing permission probe failed for a reason other than EACCES");
            AcquisitionFrameIO io(camera, NULL, NULL, folder, commands, options, 1, CV_8UC1, "Mono8", FrameFormat::pgm,
                                  frame_jxl::acquisition_effort);
            const string log = finish(io, true);
            require(io.output_error.empty(), "timing I/O warning failed an otherwise completed scan");
            for (const string& label : {"frame timing", "frame timing summary"})
                require(log.find("Warning: cannot write the " + label + ": ") != string::npos,
                        "timing I/O error omitted warning for " + label);
            require(log.find(strerror(EACCES)) != string::npos && files(path).empty(),
                    "read-only timing failure did not report EACCES or created output files");
        }
    }
    {
        const string path = scratch.directory("timing-taken"), outside = scratch.path + "/timing-outside";
        put(outside, "outside timing sentinel");
        require(symlink(outside.c_str(), (path + "/frame_timing.csv").c_str()) == 0, "cannot plant timing symlink");
        const RunFolder folder(path);
        require(folder.fd() >= 0, "cannot open taken timing test folder");
        AcquisitionFrameIO io(camera, NULL, NULL, folder, commands, options, 1, CV_8UC1, "Mono8", FrameFormat::pgm,
                              frame_jxl::acquisition_effort);
        finish(io, true);
        require(io.output_error.find(path + "/frame_timing.csv") != string::npos && io.output_failed &&
                io.output_error.find("nothing was overwritten") != string::npos, "taken timing name did not fail the scan");
        require(contents(outside) == "outside timing sentinel", "timing write changed outside target");
        require(files(path) == set<string>{"frame_timing.csv", "frame_timing_summary.json"} &&
                contents(path + "/frame_timing_summary.json").find("\"frames\": 3") != string::npos,
                "taken CSV prevented timing summary from being written");
    }
    {
        const RunFolder folder(scratch.directory("timing-incomplete"));
        require(folder.fd() >= 0, "cannot open incomplete timing test folder");
        AcquisitionFrameIO io(camera, NULL, NULL, folder, commands, options, 1, CV_8UC1, "Mono8", FrameFormat::pgm,
                              frame_jxl::acquisition_effort);
        require(io.output_error.empty(), "fresh timing adapter retained an error");
        finish(io, false);
        // The default error names no frame or output file: a stopped run reports the stop alone (runOnce).
        require(io.output_error == "hologram acquisition did not complete" && !io.output_failed,
                "failed scan lost its default error");
    }
    {
        // JPEG XL: finish() waits for the writer threads. A frame they could not write is marked not written in the
        // timing rows, fails the run with its error and is not counted; the frames queued after it are still written.
        const string path = scratch.directory("timing-jxl-failure");
        put(path + "/i001.jxl", "taken");
        const RunFolder folder(path);
        require(folder.fd() >= 0, "cannot open JPEG XL timing test folder");
        const vector<FrameTiming> saved = rows;
        AcquisitionFrameIO io(camera, NULL, NULL, folder, commands, options, 1, CV_8UC1, "Mono8", FrameFormat::jxl,
                              frame_jxl::acquisition_effort);
        require(io.writer && io.frames == 0, "JPEG XL adapter has no writer");
        auto job = [](size_t k) {
            FrameJob result;
            result.index = k; result.name = cv::format("i%03zu.jxl", k);
            result.width = 8; result.height = 4; result.depth = 8;
            result.pixels.assign(32, static_cast<unsigned char>(40 + k));
            clock_gettime(CLOCK_REALTIME, &result.time);
            return result;
        };
        require(io.writer->submit(job(1)), "first JPEG XL job refused");
        const auto deadline = chrono::steady_clock::now() + chrono::seconds(5);
        while (!io.writer->failed()) {
            require(chrono::steady_clock::now() < deadline, "the taken JPEG XL frame name did not fail");
            this_thread::sleep_for(chrono::milliseconds(1));
        }
        require(!io.writer->submit(job(3)), "a submit after a failed frame was accepted");
        const string log = finish(io, true);
        const string failure = "refusing to write \"" + path + "/i001.jxl\"";
        require(io.frames == 0 && rows[1].written_ms == -1 && rows[0].written_ms == saved[0].written_ms &&
                rows[2].written_ms == saved[2].written_ms, "failed JPEG XL frame was not marked/counted as unwritten");
        require(io.output_error.find(failure) == 0 && io.output_error.find("nothing was overwritten") != string::npos &&
                log.find("Image write error: " + failure) != string::npos, "JPEG XL write failure was not the run's error");
        vector<FrameTiming> stored;
        string error;
        int settle;
        require(read_frame_timing_csv(path + "/frame_timing.csv", stored, settle, error) && stored.size() == 3 &&
                stored[0].written_ms >= 0 && stored[1].written_ms == -1 && stored[2].written_ms >= 0,
                "frame_timing.csv does not mark the failed JPEG XL frame: " + error);
        require(contents(path + "/i001.jxl") == "taken" && files(path) == (set<string>{"i001.jxl", "frame_timing.csv",
                "frame_timing_summary.json"}), "failed JPEG XL write changed the folder");
        rows = saved;
    }
    {
        // A JPEG XL frame's file carries the job's time (when the frame left the loop), to the nanosecond, as both
        // its modification and access time. A frame whose time cannot be set fails like a failed write.
        const string path = scratch.directory("timing-jxl-time");
        const RunFolder folder(path);
        require(folder.fd() >= 0, "cannot open JPEG XL frame time test folder");
        const vector<FrameTiming> saved = rows;
        AcquisitionFrameIO io(camera, NULL, NULL, folder, commands, options, 1, CV_8UC1, "Mono8", FrameFormat::jxl,
                              frame_jxl::acquisition_effort);
        for (size_t k : {0, 1}) {
            FrameJob job;
            job.index = k; job.name = cv::format("i%03zu.jxl", k);
            job.width = 8; job.height = 4; job.depth = 8;
            job.pixels.assign(32, static_cast<unsigned char>(90 + k));
            job.time.tv_sec = 1764288000;                  // Not now: the file's own times would differ.
            job.time.tv_nsec = k == 0 ? 123456789 : 2000000000; // Frame 1: no such nanosecond, utimensat refuses it.
            require(io.writer->submit(job), "JPEG XL job refused before any failure");
            io.writer->drain();
        }
        const string log = finish(io, true);
        struct stat info;
        require(lstat((path + "/i000.jxl").c_str(), &info) == 0 && S_ISREG(info.st_mode) &&
                info.st_mtim.tv_sec == 1764288000 && info.st_mtim.tv_nsec == 123456789 &&
                info.st_atim.tv_sec == 1764288000 && info.st_atim.tv_nsec == 123456789,
                "JPEG XL frame file does not carry its job's time");
        const string failure = "\"" + path + "/i001.jxl\": cannot set the frame time: " + strerror(EINVAL);
        require(io.frames == 1 && rows[1].written_ms == -1 && rows[0].written_ms == saved[0].written_ms &&
                rows[2].written_ms == saved[2].written_ms, "JPEG XL frame without its time was not marked/counted as unwritten");
        require(io.output_error == failure && log.find("Image write error: " + failure) != string::npos,
                "an unset JPEG XL frame time was not the run's error: " + io.output_error);
        vector<FrameTiming> stored;
        string error;
        int settle;
        require(read_frame_timing_csv(path + "/frame_timing.csv", stored, settle, error) && stored.size() == 3 &&
                stored[0].written_ms >= 0 && stored[1].written_ms == -1 && stored[2].written_ms >= 0,
                "frame_timing.csv does not mark the JPEG XL frame without its time: " + error);
        jxlFrame(path + "/i000.jxl");
        rows = saved;
    }
    {
        // The frames queued behind a failing one are still encoded and written, and counted.
        const string path = scratch.directory("timing-jxl-queued");
        const RunFolder folder(path);
        require(folder.fd() >= 0, "cannot open JPEG XL queue test folder");
        require(mkdir((path + "/i000.jxl").c_str(), 0700) == 0, "cannot block a JPEG XL frame name");
        const vector<FrameTiming> saved = rows;
        {
            AcquisitionFrameIO io(camera, NULL, NULL, folder, commands, options, 2, CV_16UC1, "Mono16", FrameFormat::jxl,
                                  frame_jxl::acquisition_effort);
            vector<unsigned short> values(12 * 5);
            for (size_t i = 0; i < values.size(); ++i) values[i] = static_cast<unsigned short>(i * 1093 + 7);
            for (size_t k : {2, 0, 1}) { // Frame 0 fails; 1 may be refused if that failure is already known.
                FrameJob job;
                job.index = k; job.name = cv::format("i%03zu.jxl", k);
                job.width = 12; job.height = 5; job.depth = 16;
                const unsigned char* bytes = reinterpret_cast<const unsigned char*>(values.data());
                job.pixels.assign(bytes, bytes + 2 * values.size());
                clock_gettime(CLOCK_REALTIME, &job.time);
                const bool queued = io.writer->submit(job);
                require(queued || k == 1, "JPEG XL job refused before any failure");
            }
            finish(io, true);
            const bool second = exists(path + "/i001.jxl");
            require(io.frames == (second ? 2u : 1u) && rows[0].written_ms == -1 && rows[2].written_ms == saved[2].written_ms &&
                    io.output_error.find(path + "/i000.jxl") != string::npos, "queued JPEG XL frames were lost with a failure");
            const cv::Mat image = jxlFrame(path + "/i002.jxl");
            require(image.type() == CV_16UC1 && image.cols == 12 && image.rows == 5 &&
                    !memcmp(image.data, values.data(), 2 * values.size()), "16-bit JPEG XL frame changed its values");
        }
        rows = saved;
    }
    {
        // The first error of a run is the lowest failed frame's, known only once every queued frame has finished.
        // An injected writer holds frame 0 in its write step: frame 2 fails meanwhile, the scan's next frame is
        // refused with frame 2's error, then frame 0 fails and finish() reports it.
        const string path = scratch.directory("timing-jxl-first-error");
        const RunFolder folder(path);
        require(folder.fd() >= 0, "cannot open JPEG XL first error test folder");
        const vector<FrameTiming> saved = rows;
        ArvBuffer* buffer = fakeFrame(camera, ARV_PIXEL_FORMAT_MONO_8);
        mutex gate_mutex;
        condition_variable gate;
        bool held = false, released = false; // Frame 0 is in its write step; it may fail now.
        AcquisitionFrameIO io(camera, NULL, NULL, folder, commands, options, 1, CV_8UC1, "Mono8", FrameFormat::jxl,
                              frame_jxl::acquisition_effort);
        io.writer.reset(new FrameWriter(2, frame_writer_max_bytes,
            [](const FrameJob& job, vector<unsigned char>& bytes, string&) { bytes = job.pixels; return true; },
            [&](const FrameJob& job, const vector<unsigned char>&, string& error) {
                if (job.index == 0) {
                    unique_lock<mutex> lock(gate_mutex);
                    held = true;
                    gate.notify_all();
                    gate.wait(lock, [&]() { return released; });
                }
                error = "injected failure of " + job.name;
                return false;
            }, 0));
        struct Release { // Before the writer is destroyed, also when a check fails: its destructor waits for frame 0.
            mutex& gate_mutex; condition_variable& gate; bool& released;
            void operator()() { { lock_guard<mutex> lock(gate_mutex); released = true; } gate.notify_all(); }
            ~Release() { (*this)(); }
        } release{gate_mutex, gate, released};
        auto job = [](size_t k) {
            FrameJob result;
            result.index = k; result.name = cv::format("i%03zu.jxl", k);
            result.width = 8; result.height = 4; result.depth = 8;
            result.pixels.assign(32, 7);
            clock_gettime(CLOCK_REALTIME, &result.time);
            return result;
        };
        require(io.writer->submit(job(0)), "JPEG XL job refused before any failure");
        {
            unique_lock<mutex> lock(gate_mutex);
            gate.wait(lock, [&]() { return held; });
        }
        require(!io.writer->failed() && io.writer->submit(job(2)), "JPEG XL job refused before any failure");
        // Frame 0 cannot fail before the release below: the failure waited for here is frame 2's. The deadline only
        // keeps a broken writer from hanging the test.
        const auto deadline = chrono::steady_clock::now() + chrono::seconds(120);
        while (!io.writer->failed()) {
            require(chrono::steady_clock::now() < deadline, "the injected JPEG XL frame failure was not recorded");
            this_thread::yield();
        }
        require(!io.write(1, buffer), "a frame was queued after a failed one");
        g_object_unref(buffer);
        require(io.output_error == "injected failure of i002.jxl" && io.writer_error && io.output_failed,
                "a refused frame did not record the writer's error: " + io.output_error);
        release();
        finish(io, true);
        require(io.output_error == "injected failure of i000.jxl" && io.output_failed,
                "the run's error is not its lowest failed frame's: " + io.output_error);
        require(io.frames == 0 && rows[0].written_ms == -1 && rows[2].written_ms == -1 && rows[1].written_ms == saved[1].written_ms,
                "failed JPEG XL frames were not all marked");
        rows = saved;
    }
    {
        // An error that did not come from the writer (here the buffer check) is the run's, whatever fails later in the queue.
        const string path = scratch.directory("timing-jxl-own-error");
        const RunFolder folder(path);
        require(folder.fd() >= 0, "cannot open JPEG XL own error test folder");
        put(path + "/i000.jxl", "taken");
        const vector<FrameTiming> saved = rows;
        ArvBuffer* buffer = fakeFrame(camera, ARV_PIXEL_FORMAT_MONO_16);
        AcquisitionFrameIO io(camera, NULL, NULL, folder, commands, options, 1, CV_8UC1, "Mono8", FrameFormat::jxl,
                              frame_jxl::acquisition_effort);
        require(!io.write(1, buffer), "a Mono16 buffer was queued for a Mono8 run");
        g_object_unref(buffer);
        const string check = "\"" + path + "/i001.jxl\": camera buffer is Mono16, the run asked for Mono8";
        require(io.output_error == check, "wrong buffer format error: " + io.output_error);
        FrameJob job;
        job.index = 0; job.name = "i000.jxl";
        job.width = 8; job.height = 4; job.depth = 8;
        job.pixels.assign(32, 9);
        clock_gettime(CLOCK_REALTIME, &job.time);
        require(io.writer->submit(std::move(job)), "JPEG XL job refused before any failure");
        const string log = finish(io, false);
        require(io.output_error == check && io.output_failed && !io.writer_error && rows[0].written_ms == -1 &&
                log.find("Image write error: refusing to write \"" + path + "/i000.jxl\"") != string::npos,
                "a later writer failure replaced the run's first error: " + io.output_error);
        rows = saved;
    }
    {
        // The other order: a queued frame has already failed when the buffer check refuses a later frame. The run's
        // error is the writer's, the first failure.
        const string path = scratch.directory("timing-jxl-writer-first");
        const RunFolder folder(path);
        require(folder.fd() >= 0, "cannot open JPEG XL writer first test folder");
        put(path + "/i000.jxl", "taken");
        const vector<FrameTiming> saved = rows;
        ArvBuffer* buffer = fakeFrame(camera, ARV_PIXEL_FORMAT_MONO_16);
        AcquisitionFrameIO io(camera, NULL, NULL, folder, commands, options, 1, CV_8UC1, "Mono8", FrameFormat::jxl,
                              frame_jxl::acquisition_effort);
        FrameJob job;
        job.index = 0; job.name = "i000.jxl";
        job.width = 8; job.height = 4; job.depth = 8;
        job.pixels.assign(32, 9);
        clock_gettime(CLOCK_REALTIME, &job.time);
        require(io.writer->submit(std::move(job)), "JPEG XL job refused before any failure");
        io.writer->drain(); // Frame 0 has failed.
        require(io.writer->failed() && io.output_error.empty() && !io.output_failed, "the taken JPEG XL frame name did not fail");
        require(!io.write(1, buffer), "a Mono16 buffer was queued for a Mono8 run");
        g_object_unref(buffer);
        require(io.output_error == "\"" + path + "/i001.jxl\": camera buffer is Mono16, the run asked for Mono8" &&
                io.output_failed && io.writer_error, "wrong buffer format error: " + io.output_error);
        finish(io, false);
        require(io.output_error.find("refusing to write \"" + path + "/i000.jxl\"") == 0 && io.output_failed &&
                rows[0].written_ms == -1, "a later buffer error hid the writer's earlier failure: " + io.output_error);
        rows = saved;
    }
}

// Both frame paths check the camera buffer before storing it: its pixel format is the run's and its rows are not
// padded. Padding cannot be had from the Fake camera: its message is checked on the helper alone.
static void bufferChecks(Scratch& scratch, ArvCamera* camera)
{
    string error;
    require(FrameBufferMatches(ARV_PIXEL_FORMAT_MONO_8, 0, "Mono8", error) &&
            FrameBufferMatches(ARV_PIXEL_FORMAT_MONO_12, 0, "Mono12", error) &&
            FrameBufferMatches(ARV_PIXEL_FORMAT_MONO_16, 0, "Mono16", error) && error.empty(),
            "a buffer in the requested format was refused: " + error);
    struct Case { ArvPixelFormat actual; int padding; const char* requested; const char* message; };
    const Case cases[] = {
        {ARV_PIXEL_FORMAT_MONO_16, 0, "Mono8", "camera buffer is Mono16, the run asked for Mono8"},
        {ARV_PIXEL_FORMAT_MONO_8, 0, "Mono12", "camera buffer is Mono8, the run asked for Mono12"},
        {ARV_PIXEL_FORMAT_MONO_8, 0, "Mono16", "camera buffer is Mono8, the run asked for Mono16"},
        // Same container, other values: 12 significant bits are not 16.
        {ARV_PIXEL_FORMAT_MONO_12, 0, "Mono16", "camera buffer is Mono12, the run asked for Mono16"},
        {ARV_PIXEL_FORMAT_MONO_16, 0, "Mono12", "camera buffer is Mono16, the run asked for Mono12"},
        {ARV_PIXEL_FORMAT_MONO_12_PACKED, 0, "Mono12", "camera buffer is Mono12Packed, the run asked for Mono12"},
        {ARV_PIXEL_FORMAT_BAYER_GR_8, 0, "Mono8", "camera buffer is 0x01080008, the run asked for Mono8"},
        {ARV_PIXEL_FORMAT_MONO_8, 0, "Mono10", "camera buffer is Mono8, the run asked for Mono10"}, // Not a format the program stores.
        {ARV_PIXEL_FORMAT_MONO_8, 1, "Mono8", "camera rows are padded by 1 bytes"},
        {ARV_PIXEL_FORMAT_MONO_16, 6, "Mono16", "camera rows are padded by 6 bytes"},
        {ARV_PIXEL_FORMAT_MONO_16, 2, "Mono8", "camera buffer is Mono16, the run asked for Mono8"},
    };
    for (const Case& test : cases)
        require(!FrameBufferMatches(test.actual, test.padding, test.requested, error) && error == test.message,
                string("buffer check: expected ") + test.message + ", got " + error);

    // Real buffers: a matching one is stored as before by both paths, one in another format by neither.
    const vector<ScanFrameCommand> commands;
    const FrameLoopOptions options;
    const string path = scratch.directory("buffer-checks");
    const RunFolder folder(path);
    require(folder.fd() >= 0, "cannot open buffer check test folder");
    ArvBuffer* mono8 = fakeFrame(camera, ARV_PIXEL_FORMAT_MONO_8);
    ArvBuffer* mono16 = fakeFrame(camera, ARV_PIXEL_FORMAT_MONO_16);
    gint padding_x = -1, padding_y = -1;
    arv_buffer_get_image_padding(mono8, &padding_x, &padding_y);
    require(padding_x == 0, "Fake rows are padded; extend the fixture");
    const int width = arv_buffer_get_image_width(mono8), height = arv_buffer_get_image_height(mono8);
    size_t size = 0;
    const cv::Mat frame(height, width, CV_8UC1, const_cast<void*>(arv_buffer_get_image_data(mono8, &size)));
    require(size >= static_cast<size_t>(width) * height && cv::norm(frame, cv::NORM_INF) > 0, "Fake frame is empty; extend the fixture");
    for (FrameFormat frame_format : {FrameFormat::pgm, FrameFormat::jxl}) {
        const string extension = frame_format == FrameFormat::pgm ? ".pgm" : ".jxl";
        AcquisitionFrameIO io(camera, NULL, NULL, folder, commands, options, 1, CV_8UC1, "Mono8", frame_format,
                              frame_jxl::acquisition_effort);
        require(io.write(0, mono8) && io.output_error.empty(), "a Mono8 buffer was refused by a Mono8 run: " + io.output_error);
        if (io.writer) io.writer->drain();
        vector<uchar> encoded;
        require(imencode(".pgm", frame, encoded), "cannot encode the reference frame");
        if (frame_format == FrameFormat::pgm)
            require(contents(path + "/i000.pgm") == string(encoded.begin(), encoded.end()), "PGM frame bytes changed");
        else
            require(cv::norm(jxlFrame(path + "/i000.jxl"), frame, cv::NORM_INF) == 0, "JPEG XL frame differs from the buffer");
        require(!io.write(1, mono16), "a Mono16 buffer was stored by a Mono8 run");
        require(io.output_error == "\"" + path + "/i001" + extension + "\": camera buffer is Mono16, the run asked for Mono8",
                "wrong buffer format error: " + io.output_error);
        if (io.writer) io.writer->drain();
        require(!exists(path + "/i001" + extension) && (!io.writer || !io.writer->failed()), "a refused buffer reached the folder");
    }
    for (FrameFormat frame_format : {FrameFormat::pgm, FrameFormat::jxl}) {
        // No memory for the refusal's message: the frame fails by name through the write path's own handler, as
        // any exception in it does, and nothing is thrown into the frame loop.
        const string extension = frame_format == FrameFormat::pgm ? ".pgm" : ".jxl";
        AcquisitionFrameIO io(camera, NULL, NULL, folder, commands, options, 1, CV_8UC1, "Mono8", frame_format,
                              frame_jxl::acquisition_effort);
        bool refused = false, thrown = false;
        failing_allocations = 1;
        try { refused = !io.write(4, mono16); } catch (const std::bad_alloc&) { thrown = true; }
        const int unused = failing_allocations;
        failing_allocations = 0;
        require(unused == 0, "the buffer check allocated nothing; extend the fixture");
        require(refused && !thrown && io.output_failed && io.output_error == "\"" + path + "/i004" + extension + "\": std::bad_alloc",
                string("an exception in the buffer check ") + (thrown ? "left the write path" : "was not the frame's error: " + io.output_error));
        if (io.writer) io.writer->drain();
        require(!exists(path + "/i004" + extension), "a refused buffer reached the folder");
    }
    {
        // The 16-bit direction: a Mono8 buffer holds half the bytes a Mono16 frame is read as.
        AcquisitionFrameIO io(camera, NULL, NULL, folder, commands, options, 2, CV_16UC1, "Mono16", FrameFormat::pgm,
                              frame_jxl::acquisition_effort);
        require(!io.write(2, mono8) && io.output_error == "\"" + path + "/i002.pgm\": camera buffer is Mono8, the run asked for Mono16" &&
                !exists(path + "/i002.pgm"), "a Mono8 buffer was stored by a Mono16 run: " + io.output_error);
        require(io.write(3, mono16) && io.output_error.empty() && imread(path + "/i003.pgm", IMREAD_UNCHANGED).type() == CV_16UC1,
                "a Mono16 buffer was refused by a Mono16 run: " + io.output_error);
    }
    require(files(path) == (set<string>{"i000.pgm", "i000.jxl", "i003.pgm"}), "buffer checks left unexpected files");
    g_object_unref(mono8); g_object_unref(mono16);
}

// The default frame format: lossless JPEG XL frames written by the worker threads (FRAME_FORMAT absent or jxl).
static void jxlFrames(Scratch& scratch, const string& identity, const string& device_id)
{
    scratch.writeConfig(false, ""); // No FRAME_FORMAT in the config and none on the command lines below.
    {
        // One-shot runs of the same command: the default, then the PGM opt-out into another folder.
        const string jxl = scratch.directory("jxl-default"), pgm = scratch.directory("jxl-pgm-twin");
        const string command_times = scratch.path + "/jxl-default.command-times";
        struct timespec before, after;
        for (const string& folder : {jxl, pgm}) {
            auto args = run(folder, 5); args.erase(args.begin());
            if (folder == pgm) args.insert(args.end(), {"--FRAME_FORMAT", "pgm"});
            if (folder == jxl) clock_gettime(CLOCK_REALTIME, &before);
            Child child(scratch, folder == jxl ? "jxl-default" : "jxl-pgm-twin", args, false, "", [&]() {
                if (folder != jxl) return;
                // The wall-clock time of every mirror command of the JPEG XL run, taken on the frame loop's thread.
                const auto audit_event = test_hardware_event;
                test_hardware_event = [&, audit_event](const string& event, double x, double y) {
                    audit_event(event, x, y);
                    if (event != "dac") return;
                    struct timespec now;
                    clock_gettime(CLOCK_REALTIME, &now);
                    ofstream file(command_times.c_str(), ios::app);
                    file << wallNs(now) << "\n";
                };
            });
            const string diagnostic = stdoutText(child);
            require(child.wait() == 0, "one-shot frame format run failed: " + diagnostic + contents(child.log)); child.cleaned();
            if (folder == jxl) clock_gettime(CLOCK_REALTIME, &after);
            // A JPEG XL run prints what the writer did once it has drained, once; a PGM run has no writer.
            const size_t at = diagnostic.find("Frame writer:");
            require((folder == jxl) == (at != string::npos) && diagnostic.find("Frame writer:", at + 1) == string::npos,
                    "not one Frame writer line in a JPEG XL run, or one in a PGM run: " + diagnostic);
            if (folder == jxl) {
                const string line = diagnostic.substr(at, diagnostic.find('\n', at) - at);
                const string start = "Frame writer: effort=2 workers=" +
                    to_string(frame_jxl::acquisition_workers(thread::hardware_concurrency())) + " frames=5 encode_ms=";
                const string end = " bytes=" + to_string(jxlBytes(jxl));
                require(line.compare(0, start.size(), start) == 0 && line.find(" drain_ms=") != string::npos &&
                        line.size() > end.size() && line.compare(line.size() - end.size(), end.size(), end) == 0,
                        "wrong Frame writer line: " + line);
            }
        }
        {
            // A JPEG XL frame's file times are the moment it left the frame loop, not the end of its encode on a
            // worker: within the run, in index order, and with a mirror command (the next frame's, sent on the
            // loop's thread once this frame is queued) between two successive frames. Read before anything opens
            // the files: a read moves the access time.
            vector<long long> commands;
            istringstream stream(contents(command_times));
            for (long long time; stream >> time;) commands.push_back(time);
            require(commands.size() >= 5, "the mirror commands of the JPEG XL run were not timed");
            long long previous = wallNs(before);
            for (int k = 0; k < 5; ++k) {
                struct stat info;
                const string name = cv::format("i%03d.jxl", k);
                require(lstat((jxl + "/" + name).c_str(), &info) == 0 && S_ISREG(info.st_mode), "missing JPEG XL frame " + name);
                const long long modified = wallNs(info.st_mtim);
                require(wallNs(info.st_atim) == modified, "JPEG XL frame access and modification times differ: " + name);
                require(modified >= previous && modified <= wallNs(after),
                        "JPEG XL frame time is outside the run or before the previous frame's: " + name);
                bool commanded = false;
                for (long long command : commands) commanded = commanded || (command >= previous && command <= modified);
                require(commanded, "no mirror command between the previous frame's time and that of " + name);
                previous = modified;
            }
        }
        // Only iNNN.jxl: an iNNN.pgm would be an unexpected entry.
        const auto jxl_rows = outputs(jxl, 5, 32, false, CV_8UC1, {}, true), pgm_rows = outputs(pgm, 5);
        require(cv::norm(jxlFrame(jxl + "/i000.jxl"), jxlFrame(jxl + "/i001.jxl"), cv::NORM_INF) != 0,
                "Fake frames no longer differ from one another; extend the fixture");
        for (int k = 0; k < 5; ++k) {
            // The Fake camera's pattern depends on the frame id, which a fresh process counts from the same start:
            // same pixels in both runs, and the PGM is the stored header followed by the decoded pixels (what the
            // app's --restore-frames rebuilds).
            require(jxl_rows[k].frame_id == pgm_rows[k].frame_id, "Fake frame ids differ between identical runs; extend the fixture");
            const cv::Mat frame = jxlFrame(jxl + cv::format("/i%03d.jxl", k));
            const string file = contents(pgm + cv::format("/i%03d.pgm", k));
            const string header = frame_jxl::pgm_header(32, 32, 8);
            require(frame.type() == CV_8UC1 && frame.isContinuous() && file.size() == header.size() + 32 * 32 &&
                    file.substr(0, header.size()) == header && !memcmp(file.data() + header.size(), frame.data, 32 * 32),
                    "JPEG XL frame differs from the PGM frame of the same run command");
        }
    }
    {
        Child child(scratch, "jxl-session", launch(identity));
        child.reply("HELLO");
        const string folder = scratch.directory("jxl-session");
        child.send(run(folder, 4)); writerFigures(child, done(child, 0, 4), 2, folder); // No key: effort 2.
        outputs(folder, 4, 32, false, CV_8UC1, {}, true);
        // An unknown format is refused before the folder is cleared or anything moves.
        // An empty value is a value: only an absent key means the default.
        for (const string& bad : {"bad", "JXL", "png", ""}) {
            const string before = contents(child.audit), frame = contents(folder + "/i003.jxl");
            const set<string> entries = files(folder);
            auto command = run(folder); command.insert(command.end(), {"--FRAME_FORMAT", bad});
            child.send(command);
            const auto reply = child.reply("DONE");
            require(reply.values.at("status") == "1" && reply.values.at("frames") == "0" &&
                    reply.values.at("error") == "FRAME_FORMAT must be jxl or pgm", "bad FRAME_FORMAT was not refused by name");
            require(files(folder) == entries && contents(folder + "/i003.jxl") == frame && contents(child.audit) == before,
                    "bad FRAME_FORMAT cleared files or moved hardware");
        }
        // FRAME_JXL_EFFORT: 1 or 2, the empty value refused too, checked with pgm as well; refused like FRAME_FORMAT.
        for (const auto& bad : vector<pair<string, string> >{{"jxl", "3"}, {"jxl", "0"}, {"jxl", ""}, {"", "7"}, {"pgm", "3"}}) {
            const string before = contents(child.audit), frame = contents(folder + "/i003.jxl");
            const set<string> entries = files(folder);
            auto command = run(folder);
            if (!bad.first.empty()) command.insert(command.end(), {"--FRAME_FORMAT", bad.first});
            command.insert(command.end(), {"--FRAME_JXL_EFFORT", bad.second});
            child.send(command);
            const auto reply = child.reply("DONE");
            require(reply.values.at("status") == "1" && reply.values.at("frames") == "0" &&
                    reply.values.at("error") == "FRAME_JXL_EFFORT must be 1 or 2",
                    "bad FRAME_JXL_EFFORT \"" + bad.second + "\" was not refused by name");
            noWriterFigures(reply);
            require(files(folder) == entries && contents(folder + "/i003.jxl") == frame && contents(child.audit) == before,
                    "bad FRAME_JXL_EFFORT cleared files or moved hardware");
        }
        // A shorter re-run replaces the earlier JPEG XL frames; so does a run in the other format, both ways.
        child.send(run(folder, 2)); done(child, 0, 2);
        outputs(folder, 2, 32, false, CV_8UC1, {}, true);
        auto command = run(folder); command.insert(command.end(), {"--FRAME_FORMAT", "pgm"});
        child.send(command); noWriterFigures(done(child, 0, 3));
        outputs(folder, 3);
        // Explicit jxl, overlap order (the held frame is queued one iteration later) and the PGM intensity reference.
        command = run(folder, 4); command.insert(command.end(), {"--FRAME_FORMAT", "jxl", "--FSM_OVERLAP", "1", "--AMPLI_REF", "1"});
        child.send(command); writerFigures(child, done(child, 0, 4), 2, folder); // bytes: the frames, not the reference.
        outputs(folder, 4, 32, true, CV_8UC1, {}, true);
        // The Fake camera has no SensorReadoutTime or ResultingFrameRate: overlap keeps the in-order loop (B425).
        const string pipeline_reason = "camera reports no SensorReadoutTime or ResultingFrameRate";
        require(contents(folder + "/frame_timing_summary.json").find(
                    "\"mode\": \"overlap\"") != string::npos &&
                contents(folder + "/frame_timing_summary.json").find(
                    "\"pipelined\": false,\n  \"trigger_spacing_ms\": null,\n  \"pipeline_fallback_reason\": \"" +
                    pipeline_reason + "\",") != string::npos &&
                contents(folder + "/frame_timing_summary.json").find("\"sync_lost_at_image\": null,") != string::npos,
                "the Fake camera's overlap run is not an in-order run with its pipeline fallback reason");
        require(contents(child.log).find("Frame loop pipelined=0 (" + pipeline_reason +
                                         ") sensor_readout_us=na resulting_frame_rate_hz=na\n") != string::npos,
                "no Frame loop pipelined=0 line in the session log");
        require(!imread(folder + "/Intensite_ref.pgm", IMREAD_UNCHANGED).empty(), "the intensity reference is not a PGM");
        child.send({"QUIT"}); child.reply("BYE"); child.expectEof();
        require(child.wait() == 0, "JPEG XL session failed"); child.cleaned();
    }
    {
        // FRAME_JXL_EFFORT 1 on 256 x 256 frames (their mean encode time is well above 0.0 at one decimal), against
        // the PGM frames of an identical session, where the effort is checked and unused: lossless.
        const string jxl = scratch.directory("jxl-effort-1"), pgm = scratch.directory("jxl-effort-1-pgm");
        for (const string& folder : {jxl, pgm}) {
            Child child(scratch, folder == jxl ? "jxl-effort-1" : "jxl-effort-1-pgm",
                        {"--SESSION", "1", "--CAMERA_ID", identity, "--DIM_ROI", "256", "--OFFSET_ROI_X", "0",
                         "--OFFSET_ROI_Y", "0", "--PIXEL_FORMAT", "Mono8"});
            require(child.reply("HELLO").values.at("roi") == "256,0,0", "the Fake camera refused a 256 x 256 ROI");
            auto command = run(folder);
            command.insert(command.end(), {"--DIM_ROI", "256", "--FRAME_FORMAT", folder == jxl ? "jxl" : "pgm",
                                           "--FRAME_JXL_EFFORT", "1"});
            child.send(command);
            const auto reply = done(child, 0, 3);
            if (folder == jxl) {
                writerFigures(child, reply, 1, folder);
                require(oneDecimal(reply, "encode_ms") > 0, "DONE encode_ms of 256 x 256 frames is 0.0");
                require(contents(child.log).find("Frame writer: effort=1 workers=" + reply.values.at("workers") +
                                                 " frames=3 ") != string::npos, "no Frame writer line in the session log");
            } else {
                noWriterFigures(reply);
            }
            child.send({"QUIT"}); child.reply("BYE"); child.expectEof();
            require(child.wait() == 0, "JPEG XL effort 1 session failed"); child.cleaned();
        }
        const auto jxl_rows = outputs(jxl, 3, 256, false, CV_8UC1, {}, true), pgm_rows = outputs(pgm, 3, 256);
        for (int k = 0; k < 3; ++k) {
            require(jxl_rows[k].frame_id == pgm_rows[k].frame_id, "Fake frame ids differ between identical sessions; extend the fixture");
            const string name = jxl + cv::format("/i%03d.jxl", k);
            const cv::Mat frame = jxlFrame(name);
            require(cv::norm(frame, imread(pgm + cv::format("/i%03d.pgm", k), IMREAD_UNCHANGED), cv::NORM_INF) == 0,
                    "effort 1 JPEG XL frame differs from the PGM frame");
            // The file is the encoder's output at effort 1 (libjxl on one thread is deterministic), not at effort 2.
            vector<unsigned char> effort_1, effort_2;
            string error;
            require(frame.isContinuous() && frame_jxl::encode(frame.data, 256, 256, 8, 1, effort_1, error) &&
                    frame_jxl::encode(frame.data, 256, 256, 8, 2, effort_2, error), error);
            require(effort_1 != effort_2, "efforts 1 and 2 encode the Fake frame alike; extend the fixture");
            require(contents(name) == string(effort_1.begin(), effort_1.end()), "the frame was not encoded at effort 1");
        }
    }
    {
        // 16-bit frames keep the camera's values (Mono16 in the 16-bit container, as PGM has it).
        const string jxl = scratch.directory("jxl-mono16"), pgm = scratch.directory("jxl-mono16-pgm");
        for (const string& folder : {jxl, pgm}) {
            Child child(scratch, folder == jxl ? "jxl-mono16" : "jxl-mono16-pgm", launch(device_id, "Mono16"));
            require(child.reply("HELLO").values.at("format") == "Mono16", "Mono16 selection failed");
            auto command = run(folder); command.insert(command.end(), {"--PIXEL_FORMAT", "Mono16"});
            if (folder == pgm) command.insert(command.end(), {"--FRAME_FORMAT", "pgm"});
            child.send(command); done(child, 0, 3);
            child.send({"QUIT"}); child.reply("BYE"); child.expectEof();
            require(child.wait() == 0, "Mono16 frame format session failed"); child.cleaned();
        }
        const auto jxl_rows = outputs(jxl, 3, 32, false, CV_16UC1, {}, true), pgm_rows = outputs(pgm, 3, 32, false, CV_16UC1);
        for (int k = 0; k < 3; ++k) {
            require(jxl_rows[k].frame_id == pgm_rows[k].frame_id, "Fake frame ids differ between identical sessions; extend the fixture");
            const cv::Mat frame = jxlFrame(jxl + cv::format("/i%03d.jxl", k));
            const cv::Mat reference = imread(pgm + cv::format("/i%03d.pgm", k), IMREAD_UNCHANGED);
            require(frame.type() == CV_16UC1 && reference.type() == CV_16UC1 && frame.size() == reference.size() &&
                    cv::norm(frame, reference, cv::NORM_INF) == 0, "16-bit JPEG XL frame differs from the PGM frame");
            vector<uchar> encoded;
            require(imencode(".pgm", frame, encoded) && contents(pgm + cv::format("/i%03d.pgm", k)) ==
                    string(encoded.begin(), encoded.end()), "16-bit PGM cannot be rebuilt from the JPEG XL frame");
        }
    }
    {
        // A frame name taken during the run: that frame fails on its writer thread, the run reports it and stops.
        const string folder = scratch.directory("jxl-taken"), arm = scratch.path + "/arm-jxl", outside = scratch.path + "/outside-jxl";
        put(outside, "outside content");
        Child child(scratch, "jxl-taken", launch(identity), false, "", [&]() {
            const auto audit_event = test_hardware_event;
            test_hardware_event = [&, audit_event](const string& event, double x, double y) {
                audit_event(event, x, y);
                if (event != "dac" || !exists(arm)) return;
                require(unlink(arm.c_str()) == 0, "cannot disarm injection");
                require(symlink(outside.c_str(), (folder + "/i001.jxl").c_str()) == 0, "cannot plant frame symlink");
            };
        });
        child.reply("HELLO");
        put(arm, "armed");
        child.send(run(folder, 6, 20));
        const auto reply = child.reply("DONE");
        const int frames = stoi(reply.values.at("frames"));
        require(reply.values.at("status") == "255" && reply.values.at("error").find(folder + "/i001.jxl") != string::npos &&
                reply.values.at("error").find("nothing was overwritten") != string::npos,
                "taken JPEG XL frame lacked its failure/name: " + contents(child.log));
        struct stat info;
        require(contents(outside) == "outside content" && lstat((folder + "/i001.jxl").c_str(), &info) == 0 &&
                S_ISLNK(info.st_mode), "JPEG XL frame write followed or replaced a symlink");
        int written = 0;
        for (const auto& name : files(folder))
            if (name.size() == 8 && name.substr(4) == ".jxl" && name != "i001.jxl") { jxlFrame(folder + "/" + name); ++written; }
        // The scan stops at the first frame queued after the failure is known; when a writer thread gets to frame 1
        // is not the test's to say, so every frame may have been queued (the writer's own test covers the refusal).
        require(frames == written && frames >= 1 && frames <= 5 && !exists(folder + "/i006.jxl"),
                "DONE frames is not the number of JPEG XL frames on disk");
        vector<FrameTiming> rows;
        string error;
        int settle;
        require(read_frame_timing_csv(folder + "/frame_timing.csv", rows, settle, error), "timing of the failed run missing: " + error);
        int marked = 0;
        for (const FrameTiming& row : rows) marked += row.written_ms >= 0;
        require(rows.size() >= 2 && rows.size() <= 6 && rows[0].written_ms >= 0 && rows[1].written_ms == -1 && marked == frames,
                "frame_timing.csv does not mark the failed JPEG XL frame");
        require(contents(child.log).find("Image write error: refusing to write \"" + folder + "/i001.jxl\"") != string::npos,
                "the JPEG XL write failure was not printed");
        // The planted symlink is an own-output name: the next run replaces it.
        child.send(run(folder)); done(child, 0, 3);
        outputs(folder, 3, 32, false, CV_8UC1, {}, true);
        require(contents(outside) == "outside content", "re-run wrote through the planted symlink");
        child.send({"QUIT"}); child.reply("BYE"); child.expectEof();
        require(child.wait() == 0, "JPEG XL write failure poisoned the session"); child.cleaned();
    }
    {
        // A stop while a queued frame fails: DONE keeps the stop's status and names the frame beside it.
        const string folder = scratch.directory("jxl-stop-failure"), arm = scratch.path + "/arm-jxl-stop",
                     outside = scratch.path + "/outside-jxl-stop";
        put(outside, "outside content");
        Child child(scratch, "jxl-stop-failure", launch(identity), false, "", [&]() {
            const auto audit_event = test_hardware_event;
            const shared_ptr<int> commands = make_shared<int>(-1); // Mirror commands since the centre move; -1 before it.
            test_hardware_event = [&, audit_event, commands](const string& event, double x, double y) {
                audit_event(event, x, y);
                if (event != "dac") return;
                if (*commands < 0) {
                    if (!exists(arm)) return;
                    require(unlink(arm.c_str()) == 0, "cannot disarm injection");
                    require(symlink(outside.c_str(), (folder + "/i001.jxl").c_str()) == 0, "cannot plant frame symlink");
                    *commands = 0;
                    return;
                }
                // Frame 2's command: frame 1 has been queued (no earlier frame can fail, so it was not refused) and
                // fails now or while the stopped run drains.
                if (++*commands == 3) kill(getpid(), SIGTERM);
            };
        });
        child.reply("HELLO");
        put(arm, "armed");
        child.send(run(folder, 8));
        const auto reply = child.reply("DONE");
        const int frames = stoi(reply.values.at("frames"));
        const string error = reply.values.at("error");
        require(reply.values.at("status") == "1" &&
                error.find("acquisition stopped; refusing to write \"" + folder + "/i001.jxl\"") == 0 &&
                error.find("nothing was overwritten") != string::npos,
                "a stopped run lost its frame failure: " + error + contents(child.log));
        int written = 0;
        for (const auto& name : files(folder))
            if (name.size() == 8 && name.substr(4) == ".jxl" && name != "i001.jxl") { jxlFrame(folder + "/" + name); ++written; }
        require(frames == written && frames >= 1 && frames <= 2 && contents(outside) == "outside content",
                "stopped run with a failed frame miscounted its JPEG XL frames");
        child.expectEof();
        require(child.wait() == 1, "a frame failure changed the stop's exit status"); child.cleaned();
    }
    {
        // A stop with an exception that is no frame's or output file's failure (here thrown from frame 2's mirror
        // command): DONE reports the stop alone. A frame queued before it is still written.
        const string folder = scratch.directory("jxl-stop-exception"), arm = scratch.path + "/arm-jxl-exception";
        Child child(scratch, "jxl-stop-exception", launch(identity), false, "", [&]() {
            const auto audit_event = test_hardware_event;
            const shared_ptr<int> commands = make_shared<int>(-1); // Mirror commands since the centre move; -1 before it.
            test_hardware_event = [&, audit_event, commands](const string& event, double x, double y) {
                audit_event(event, x, y);
                if (event != "dac") return;
                if (*commands < 0) {
                    if (!exists(arm)) return;
                    require(unlink(arm.c_str()) == 0, "cannot disarm injection");
                    *commands = 0;
                    return;
                }
                if (++*commands == 3) {
                    raise(SIGTERM); // Handled on this thread before raise returns.
                    throw runtime_error("injected hardware exception");
                }
            };
        });
        child.reply("HELLO");
        put(arm, "armed");
        child.send(run(folder, 8));
        const auto reply = child.reply("DONE");
        require(reply.values.at("status") == "1" && reply.values.at("error") == "acquisition stopped",
                "a stopped run reported an exception that names no frame: " + reply.values.at("error") + contents(child.log));
        jxlFrame(folder + "/i000.jxl");
        require(!exists(folder + "/i002.jxl"), "a frame was stored after the injected exception");
        child.expectEof();
        require(child.wait() == 1, "an exception changed the stop's exit status"); child.cleaned();
    }
    for (const string& frame_format : {"jxl", "pgm"}) {
        // A one-shot run does not read the camera's format back: the Fake camera refuses Mono12 and stays in Mono8.
        // Its first buffer fails the run by name; nothing is stored as the 16-bit frame it is not.
        const string name = "format-refused-" + frame_format, folder = scratch.directory(name);
        auto args = run(folder); args.erase(args.begin());
        args.insert(args.end(), {"--PIXEL_FORMAT", "Mono12", "--FRAME_FORMAT", frame_format});
        Child child(scratch, name, args);
        const string diagnostic = stdoutText(child);
        const string failure = "Image write error: \"" + folder + "/i000." + frame_format +
                               "\": camera buffer is Mono8, the run asked for Mono12";
        require(child.wait() == 255 && contents(child.log).find(failure) != string::npos,
                "a run in another pixel format than requested did not fail by name: " + diagnostic + contents(child.log));
        child.cleaned();
        require(files(folder) == (set<string>{"fsm_frame_commands.csv", "frame_timing.csv", "frame_timing_summary.json"}),
                "a refused camera buffer left a frame");
    }
    {
        // A config line with the key and no value is refused like an empty argument, before anything is cleared;
        // an argument still overrides it.
        scratch.writeConfig(false, " ");
        const string folder = scratch.directory("jxl-bare-config");
        put(folder + "/i000.jxl", "earlier frame");
        auto args = run(folder); args.erase(args.begin());
        {
            Child child(scratch, "jxl-bare-config", args);
            const string diagnostic = stdoutText(child);
            require(child.wait() == 1 && contents(child.log).find("FRAME_FORMAT must be jxl or pgm") != string::npos,
                    "a FRAME_FORMAT line without a value was not refused: " + diagnostic + contents(child.log));
            require(files(folder) == set<string>{"i000.jxl"} && contents(folder + "/i000.jxl") == "earlier frame" &&
                    contents(child.audit).empty(), "a refused FRAME_FORMAT line cleared files or moved hardware");
        }
        args.insert(args.end(), {"--FRAME_FORMAT", "pgm"});
        Child child(scratch, "jxl-bare-config-override", args);
        const string diagnostic = stdoutText(child);
        require(child.wait() == 0, "FRAME_FORMAT argument did not override a config line without a value: " + diagnostic + contents(child.log));
        child.cleaned();
        outputs(folder, 3);
        scratch.writeConfig(false, "");
    }
    {
        // A stop keeps every queued frame: DONE comes after the last one is on disk.
        const string folder = scratch.directory("jxl-stop");
        Child child(scratch, "jxl-stop", launch(identity));
        child.reply("HELLO"); child.send(run(folder, 100, 30));
        const auto deadline = chrono::steady_clock::now() + chrono::seconds(5);
        while (!exists(folder + "/i000.jxl")) {
            require(chrono::steady_clock::now() < deadline, "RUN did not produce its first JPEG XL frame");
            this_thread::sleep_for(chrono::milliseconds(2));
        }
        require(kill(child.pid, SIGTERM) == 0, "kill failed");
        const auto reply = child.reply("DONE");
        const int frames = stoi(reply.values.at("frames"));
        require(reply.values.at("status") == "1" && frames > 0 && frames < 100 &&
                reply.values.at("error") == "acquisition stopped",
                "active JPEG XL stop did not return partial DONE status 1: " + reply.values.at("error"));
        int written = 0;
        for (const auto& name : files(folder))
            if (name.size() == 8 && name.substr(4) == ".jxl") { jxlFrame(folder + "/" + name); ++written; }
        require(written == frames, "a stopped run lost queued JPEG XL frames");
        require(reply.values.count("effort") && reply.values.at("effort") == "2" &&
                reply.values.at("bytes") == to_string(jxlBytes(folder)), "a stopped run's DONE lacks the writer figures");
        child.expectEof();
        require(child.wait() == 1, "active JPEG XL stop changed the exit status"); child.cleaned();
        vector<FrameTiming> rows;
        string error;
        int settle;
        require(read_frame_timing_csv(folder + "/frame_timing.csv", rows, settle, error), "partial timing missing: " + error);
        int marked = 0;
        for (const FrameTiming& row : rows) marked += row.written_ms >= 0;
        require(marked == frames && rows.size() < 100, "stopped JPEG XL run's timing rows disagree with its frames");
    }
    scratch.writeConfig(false);
}

static void cliRun(Scratch& scratch, bool no_roi)
{
    scratch.writeConfig(no_roi);
    const string name = no_roi ? "cli-roi-free" : "cli";
    const string folder = scratch.directory(name);
    auto args = run(folder); args.erase(args.begin());
    Child child(scratch, name, args);
    string diagnostic;
    while (!child.eof) {
        child.readMore();
        while (!child.lines.empty()) { diagnostic += child.lines.front() + '\n'; child.lines.pop_front(); }
    }
    require(child.wait() == 0, "CLI acquisition failed: " + diagnostic + contents(child.log)); child.cleaned();
    outputs(folder, 3, no_roi ? 512 : 32);
    // The named folder is the only output: gui_tomo.conf's CHEMIN_ACQUIS keeps argumentSafety's sentinel alone.
    require(files(scratch.path + "/default") == set<string>{"i777.pgm"} &&
            contents(scratch.path + "/default/i777.pgm") == "default untouched", "CLI run touched gui_tomo.conf's folder");
    if (no_roi) require(diagnostic.find("keeping camera's current ROI") != string::npos, "ROI-free behavior changed");
    scratch.writeConfig(false);
}

int main()
{
    try {
        signal(SIGPIPE, SIG_IGN);
        Scratch scratch;
        setenv("HOME", scratch.path.c_str(), 1);
        setenv("XDG_CONFIG_HOME", (scratch.path + "/.config").c_str(), 1);
        setenv("XDG_CACHE_HOME", (scratch.path + "/cache").c_str(), 1);
        setenv("XDG_DATA_HOME", (scratch.path + "/data").c_str(), 1);
        argumentSafety(scratch);
        bool has_fake = false;
        for (unsigned int i = 0; i < arv_get_n_interfaces(); ++i)
            has_fake = has_fake || string(arv_get_interface_id(i)) == "Fake";
        if (!has_fake) { cout << "SKIP: Aravis Fake interface missing\n"; return 77; }
        fakeOnly(); arv_update_device_list();
        require(arv_get_n_devices() == 1, "Fake interface did not expose exactly one camera");
        const string identity = arv_get_device_serial_nbr(0), device_id = arv_get_device_id(0);
        GError* error = NULL;
        ArvCamera* camera = arv_camera_new(device_id.c_str(), &error);
        require(camera && !error, "cannot open Fake camera");
        const double exposure_us = arv_camera_get_exposure_time(camera, &error);
        require(!error && std::isfinite(exposure_us) && exposure_us > 0, "cannot read Fake camera exposure");
        adapterFreshness(camera);
        timingOutputFailures(scratch, camera);
        bufferChecks(scratch, camera);
        arv_camera_set_pixel_format_from_string(camera, "Mono12", &error);
        require(error != NULL, "Fake camera accepts Mono12: the refused-format runs need another format; extend the fixture");
        g_clear_error(&error);
        require(!arv_device_get_feature(arv_camera_get_device(camera), "ExposureAuto") &&
                !arv_device_get_feature(arv_camera_get_device(camera), "TimestampLatch"), "Fake capabilities changed; extend the fixture");
        g_object_unref(camera);
        arv_shutdown();
        startupCases(scratch, identity, device_id);
        protocolRuns(scratch, identity, exposure_us);
        fermatRuns(scratch, identity);
        deferredRunConfig(scratch, identity);
        randomPolarStops(scratch, identity);
        scanCentreRuns(scratch, identity);
        cliPromptStop(scratch);
        eofAfterRun(scratch, identity);
        clearRefusals(scratch, identity);
        cleanupPreservation(scratch, identity);
        jxlFrames(scratch, identity, device_id);
        failedRun(scratch, identity);
        takenOutputs(scratch, identity);
        idleEof(scratch, identity, false);
        idleEof(scratch, identity, true);
        activeStop(scratch, identity, 0);
        activeStop(scratch, identity, 0, false, true);
        activeStop(scratch, identity, SIGTERM);
        activeStop(scratch, identity, SIGINT, true);
        cliRun(scratch, false);
        cliRun(scratch, true);
        cout << "Session/CLI tests passed with Aravis Fake and simulated LabJack.\n"
             << "Fake lacks ExposureAuto and TimestampLatch/Value: absent auto is reported off; latch checks use the absent-node path.\n";
    } catch (const exception& error) { cerr << error.what() << '\n'; return 1; }
}
