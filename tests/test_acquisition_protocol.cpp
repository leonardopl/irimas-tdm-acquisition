#include "acquisition_protocol.h" // Must compile without any other includes first.
#include <cassert>
#include <climits>
#include <cmath>
#include <sys/wait.h>
#include <unistd.h>

using namespace acquisition_protocol;

static void arguments()
{
    std::map<std::string, std::string> args;
    std::string error;
    for (ArgumentOrigin origin : {ArgumentOrigin::Launch, ArgumentOrigin::Run}) {
        assert(parseArguments({}, origin, args, error) && args.empty() && error.empty());
        assert(parseArguments({"--CHEMIN_CONFIG", " /tmp/a # b \t", "--VXMIN", "-3.7", "--PIXEL_FORMAT", ""},
            origin, args, error));
        assert(args.at("CHEMIN_CONFIG") == " /tmp/a # b \t" && args.at("VXMIN") == "-3.7" && args.at("PIXEL_FORMAT").empty());
    }
    assert(parseArguments({"--CAMERA_ID", "id", "--SESSION", "1", "--DIM_ROI", "32"}, ArgumentOrigin::Launch, args, error));
    assert(args.at("SESSION") == "1" && args.at("CAMERA_ID") == "id");
    // Every table entry is accepted in exactly its advertised contexts.
    for (const auto& key : argumentKeys()) {
        const std::string word = std::string("--") + key.name;
        const std::string value = key.scope == KeyScope::LaunchOnly ? "1" : "value";
        assert(parseArguments({word, value}, ArgumentOrigin::Launch, args, error));
        const bool run_ok = parseArguments({word, value}, ArgumentOrigin::Run, args, error);
        assert(run_ok == (key.scope != KeyScope::LaunchOnly));
        if (key.scope == KeyScope::LaunchOnly) continue;
        const bool session_ok = parseArguments({word, value, "--SESSION", "1"}, ArgumentOrigin::Launch, args, error);
        assert(session_ok == (key.scope == KeyScope::Connection));
        if (!session_ok) assert(error.find("belongs to RUN") != std::string::npos);
    }
    struct Refusal {
        std::vector<std::string> words;
        ArgumentOrigin origin;
        const char* bad;
        const char* reason;
        bool session;
    };
    const Refusal refusals[] = {
        {{"bare"}, ArgumentOrigin::Launch, "bare", "--KEY VALUE", false},
        {{"-x", "1"}, ArgumentOrigin::Launch, "-x", "--KEY VALUE", false},
        {{"--FOO", "1"}, ArgumentOrigin::Launch, "--FOO", "--KEY VALUE", false},
        {{"--NB_HOLO=3"}, ArgumentOrigin::Launch, "--NB_HOLO=3", "--KEY VALUE", false},
        {{"--NB_HOLO"}, ArgumentOrigin::Launch, "--NB_HOLO", "missing value", false},
        {{"--CHEMIN_ACQUIS", "--NB_HOLO", "3"}, ArgumentOrigin::Launch, "--CHEMIN_ACQUIS", "missing value", false},
        {{"--NB_HOLO", "3", "--NB_HOLO", "4"}, ArgumentOrigin::Launch, "--NB_HOLO", "duplicate", false},
        {{"--SESSION", "0"}, ArgumentOrigin::Launch, "0", "expected 1", false},
        {{"--SESSION", "01"}, ArgumentOrigin::Launch, "01", "expected 1", false},
        {{"--SESSION", ""}, ArgumentOrigin::Launch, "--SESSION", "expected 1", false},
        {{"--SESSION", "1", "--NB_HOLO", "3"}, ArgumentOrigin::Launch, "--NB_HOLO", "belongs to RUN", true},
        {{"--NB_HOLO", "3", "--SESSION", "1"}, ArgumentOrigin::Launch, "--NB_HOLO", "belongs to RUN", true},
        {{"--SESSION", "1"}, ArgumentOrigin::Run, "--SESSION", "launch only", false},
        {{"--FOO", "1"}, ArgumentOrigin::Run, "--FOO", "--KEY VALUE", false},
        {{"--NB_HOLO", "3", "--NB_HOLO", "4"}, ArgumentOrigin::Run, "--NB_HOLO", "duplicate", false},
        {{"--NB_HOLO"}, ArgumentOrigin::Run, "--NB_HOLO", "missing value", false},
        {{"--NB_HOLO", "3", "bare"}, ArgumentOrigin::Run, "bare", "--KEY VALUE", false}
    };
    for (const auto& refusal : refusals) {
        args = {{"old", "value"}};
        assert(!parseArguments(refusal.words, refusal.origin, args, error) && args.empty());
        assert(error.find(refusal.bad) != std::string::npos && error.find(refusal.reason) != std::string::npos);
        assert(error.find("valid keys: " + validKeys(refusal.origin, refusal.session)) != std::string::npos);
    }
    assert(helpRequested({"--help"}) && helpRequested({"-h"}));
    assert(helpRequested({"--NB_HOLO", "3", "--help"}) && helpRequested({"--PIXEL_FORMAT", "-h"}));
    assert(helpRequested({"bare", "--help", "--SESSION", "0"}));
    assert(!helpRequested({}) && !helpRequested({"--HELP", "--help=1", "help"}));
    assert(sessionRequested({"--SESSION", "1"}) && sessionRequested({"--DIM_ROI", "32", "--SESSION", "1", "--NB_HOLO", "3"}));
    assert(!sessionRequested({}) && !sessionRequested({"--SESSION"}) && !sessionRequested({"--SESSION", "0"}));
    // --SESSION in a value position does not count, as in parseArguments' session-launch scope.
    assert(!sessionRequested({"--CAMERA_ID", "--SESSION"}) && !sessionRequested({"--CAMERA_ID", "--SESSION", "1"}));
    assert(!parseArguments({"bad\nword"}, ArgumentOrigin::Launch, args, error));
    assert(error.find('\n') == std::string::npos);
}

static bool near(double a, double b) { return std::abs(a - b) <= 1e-12; }

// B430: protocol 4 scans NA_COND_LIM of the limits about their middle; zero_scaled replays the runs recorded before.
static void scanMaps()
{
    const ScanMap middle = scanMap(-4.1542, 3.558, -3.128, 2.2485, 0.62);
    assert(near(middle.factor_x, 0.2390782) && near(middle.factor_y, 0.1666715));
    assert(near(middle.centre_x, -0.2981) && near(middle.centre_y, -0.43975));
    const ScanMap zero = scanMap(-4.1542, 3.558, -3.128, 2.2485, 0.62, ScanCentre::zero_scaled);
    assert(near(zero.factor_x, 0.2390782) && near(zero.factor_y, 0.1666715));
    assert(near(zero.centre_x, -0.184822) && near(zero.centre_y, -0.272645));
    // Limits symmetric about 0 V: both models give the same commands.
    const ScanMap symmetric = scanMap(-3.4, 3.4, -2.5, 2.5, 0.9);
    const ScanMap symmetric_zero = scanMap(-3.4, 3.4, -2.5, 2.5, 0.9, ScanCentre::zero_scaled);
    assert(near(symmetric.factor_x, symmetric_zero.factor_x) && near(symmetric.factor_y, symmetric_zero.factor_y));
    assert(near(symmetric.centre_x, symmetric_zero.centre_x) && near(symmetric.centre_y, symmetric_zero.centre_y));
    assert(near(symmetric.centre_x, 0) && near(symmetric.centre_y, 0));
    // A same-sign axis: the middle and the width scale; the old model's sum of magnitudes is kept for replay.
    const double na = 0.8;
    const ScanMap same_sign = scanMap(0.5, 4.0, -1.0, 1.0, na);
    assert(near(same_sign.factor_x, 3.5 * na / 20) && near(same_sign.centre_x, 2.25));
    assert(near(scanMap(0.5, 4.0, -1.0, 1.0, na, ScanCentre::zero_scaled).factor_x, 4.5 * na / 20));
}

int main()
{
    arguments();
    assert(session_protocol_version == 5);
    assert(std::string(session_protocol_marker) == "TDM_SESSION_PROTOCOL=5");
    scanMaps();
    assert(fermatPatternValid(0, 0, 1) && fermatPatternValid(0.999999, 359.999999, 1000));
    assert(!fermatPatternValid(NAN, 1, 1) && !fermatPatternValid(0, INFINITY, 1));
    FermatPattern pattern;
    assert(parseFermatPattern(".5", "1.37507764e2", "3", pattern).empty());
    assert(pattern.shift == 0.5 && pattern.turn_deg == 137.507764 && pattern.stride == 3);
    for (auto bad : {"", " 0", "1 ", "nan", "inf", "0x1p-1", "0,2", "0.5junk", "-0", "-0.0", "-1", "1e309"}) {
        assert(parseFermatPattern(bad, "0", "1", pattern) == "FERMAT_SHIFT");
        assert(parseFermatPattern("0", bad, "1", pattern) == "FERMAT_TURN_DEG");
    }
    for (auto bad : {"", "+1", "-1", "0", "2.0", "2e0", "3x", "1001", "1234567890123456789"})
        assert(parseFermatPattern("0", "0", bad, pattern) == "FERMAT_STRIDE");
    const std::vector<std::string> words = {"plain", "two words", "quote\"here", "back\\slash", "", "µλ波長", "a\tb", "="};
    std::string error;
    std::vector<std::string> parsed;
    assert(splitWords(joinWords(words), parsed, error) && error.empty() && parsed == words);
    for (const auto& word : words) {
        assert(splitWords(quoteWord(word), parsed, error));
        assert(parsed == std::vector<std::string>{word});
    }
    assert(quoteWord("plain") == "plain" && quoteWord("") == "\"\"");
    assert(splitWords(" \t  ", parsed, error) && parsed.empty());
    assert(splitWords("a\tb  c", parsed, error) && (parsed == std::vector<std::string>{"a", "b", "c"}));
    for (const std::string line : {"\"unfinished", "\"slash\\", "trailing\\", "a\\b", "\"a\"glued", "a\"b\"", "\"bad\\n\"", "\"bad\\t\"", "\"bad\\q\""}) {
        parsed = {"previous"};
        assert(!splitWords(line, parsed, error) && parsed.empty() && !error.empty());
    }
    for (int c = 0; c <= 127; ++c) {
        if (!(c < 32 || c == 127) || c == '\t') continue;
        const std::string bad = "a" + std::string(1, static_cast<char>(c)) + "b";
        bool threw = false;
        try { quoteWord(bad); } catch (const std::invalid_argument&) { threw = true; }
        assert(threw);
        assert(!splitWords(bad, parsed, error));
        assert(!splitWords('"' + bad + '"', parsed, error));
    }
    LineReader reader;
    assert(reader.append("HE").empty());
    assert((reader.append("LLO\r\nRUN \"two ") == std::vector<std::string>{"HELLO"}));
    assert(reader.append("words\"").empty());
    assert((reader.append("\n\nQUIT\r\nleft") == std::vector<std::string>{"RUN \"two words\"", "", "QUIT"}));
    std::string incomplete;
    assert(!reader.finish(incomplete) && incomplete == "left");
    assert(reader.finish(incomplete) && incomplete.empty());
    assert(reader.append("\r").empty());
    assert(!reader.finish(incomplete) && incomplete == "\r");
    assert((reader.append("a\r\r\n") == std::vector<std::string>{"a\r"}));
    assert(!splitWords("a\r", parsed, error)); // Only one CR is removed.

    Reply reply;
    assert(parseReply("DONE status=255 frames=2 error=\"two words\" future=\"a\\\"b\\\\c\"", reply, error));
    assert(reply.keyword == "DONE" && reply.values.size() == 4 && reply.values.at("future") == "a\"b\\c");
    assert(reply.values.at("error") == "two words");
    const auto values = reply.values;
    assert(parseReply(formatReply("DONE", values), reply, error) && reply.values == values);
    assert(parseReply("EXPOSURE us=1234 auto=0 error=\"\"", reply, error) && reply.values.at("error").empty());
    assert(parseReply("BYE", reply, error) && reply.keyword == "BYE" && reply.values.empty());
    for (const std::string line : {"", "1BAD", "DONE status", "DONE =0", "DONE 1key=0", "DONE key=", "DONE key=\"a\"b", "DONE key=\"a", "DONE key=bad\\", "DONE key=\"bad\\x\"", "DONE key=x key=y", "DONE key=x key=\"x\"", "DONE bad-key=x", "DONE key=\n"}) {
        assert(!parseReply(line, reply, error) && !error.empty() && reply.keyword.empty() && reply.values.empty());
    }
    for (const std::string key : {"", "two words", "a=b", "bad-key", "1key"}) {
        bool threw = false;
        try { formatReply("DONE", {{key, "value"}}); } catch (const std::invalid_argument&) { threw = true; }
        assert(threw);
        threw = false;
        try { formatReply(key); } catch (const std::invalid_argument&) { threw = true; }
        assert(threw);
    }
    assert(doneStatus(-1) == 255 && doneStatus(0) == 0 && doneStatus(1) == 1);
    assert(doneStatus(256) == 0 && doneStatus(257) == 1 && doneStatus(-257) == 255);
    // Verify the mapping against actual process exit decoding, including values outside 0..255.
    for (int code : {-1, 0, 1, 255, 256, 257, -257, INT_MIN, INT_MAX}) {
        const pid_t child = fork();
        assert(child >= 0);
        if (child == 0) _exit(code);
        int status = 0;
        assert(waitpid(child, &status, 0) == child && WIFEXITED(status));
        assert(doneStatus(code) == WEXITSTATUS(status));
    }
}
