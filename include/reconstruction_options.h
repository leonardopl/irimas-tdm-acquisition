#ifndef IRIMAS_RECONSTRUCTION_OPTIONS_H
#define IRIMAS_RECONSTRUCTION_OPTIONS_H

#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>

// Keep this dependency-free header identical in the GUI and reconstruction repos.
namespace recon {
static const char* const capability = "RECON_SYNTHESIS_V1";
struct Options {
    int mode = 0;  // NNI, FDR, PSW, FRW
    int normalization = 0;  // global (paper), local adaptation
};
inline const char* modeName(int mode) {
    static const char* names[] = {"nni", "fdr", "psw", "frw"};
    if (mode < 0 || mode > 3) throw std::runtime_error("Invalid RECON_SYNTHESIS_MODE (expected 0..3)");
    return names[mode];
}
inline const char* normalizationName(const Options& o) {
    return o.mode == 0 ? "legacy" : (o.normalization == 0 ? "global" : "local");
}
inline std::string keyOf(std::string line) {
    const size_t comment = line.find('#');
    if (comment != std::string::npos) line.erase(comment);
    for (char& c : line) if (c == '=') c = ' ';
    std::istringstream in(line);
    std::string key;
    in >> key;
    return key;
}
inline Options readOptions(const std::string& path) {
    std::ifstream file(path);
    if (!file) throw std::runtime_error("Cannot read reconstruction config: " + path);
    Options o;
    bool seenMode = false, seenNorm = false;
    std::string line;
    while (std::getline(file, line)) {
        const std::string key = keyOf(line);
        const bool mode = key == "RECON_SYNTHESIS_MODE";
        if (!mode && key != "RECON_SYNTHESIS_NORMALIZATION") continue;
        bool& seen = mode ? seenMode : seenNorm;
        if (seen) throw std::runtime_error("Duplicate config key: " + key);
        seen = true;
        const size_t comment = line.find('#');
        if (comment != std::string::npos) line.erase(comment);
        for (char& c : line) if (c == '=') c = ' ';
        std::istringstream in(line);
        std::string ignored, extra;
        int value;
        if (!(in >> ignored >> value) || (in >> extra) || value < 0 || value > (mode ? 3 : 1))
            throw std::runtime_error("Invalid " + key + " in " + path);
        (mode ? o.mode : o.normalization) = value;
    }
    return o;
}
inline void stageOptions(const std::string& source, const std::string& dest, const Options& o) {
    modeName(o.mode);
    if (o.normalization < 0 || o.normalization > 1) throw std::runtime_error("Invalid normalization");
    // Validate first, and read before opening destination (source may equal dest).
    readOptions(source);
    std::ifstream in(source);
    std::ostringstream content;
    std::string line;
    while (std::getline(in, line)) {
        const std::string key = keyOf(line);
        if (key != "RECON_SYNTHESIS_MODE" && key != "RECON_SYNTHESIS_NORMALIZATION") content << line << '\n';
    }
    content << "RECON_SYNTHESIS_MODE " << o.mode << '\n'
            << "RECON_SYNTHESIS_NORMALIZATION " << o.normalization << '\n';
    std::ofstream out(dest, std::ios::trunc);
    out << content.str();
    out.close();
    if (!out) throw std::runtime_error("Cannot stage reconstruction config: " + dest);
}
} // namespace recon
#endif
