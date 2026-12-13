#ifndef IRIMAS_SCIENTIFIC_NUMERICS_H
#define IRIMAS_SCIENTIFIC_NUMERICS_H
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>

// Keep identical in the preprocessing and reconstruction repositories.
namespace scientific {
constexpr double pi = 3.141592653589793238462643383279502884;
// 16: QWLSI NM (mounting medium); identical to 15 without NM
// 17: off-axis v1 potential-to-index conversion uses NM; QWLSI identical to 16
// 18: QWLSI tab_posSpec in the saved field's spectrum frame
//     (conjugate by default, B113); off-axis identical to 17
// 19: QWLSI_FIELD_AMPLITUDE codes 0 full (default), 1 phase-only, 2 both;
//     records carry QWLSI_FIELD_CODES 2
// 20: reconstruction Ewald radius n L / LAMBDA from the optics, not rounded (B126);
//     records without optical keys keep round(NXMAX n / NA) with a warning
// 21: QWLSI_GAIN_CORRECTION (B129, per-pixel tilt gain from the background's
//     gain map, opt-in); identical to 20 when off
// 22: QWLSI reconstruction deposits only |k - k_inc| < NXMAX (the demodulated band; B169);
//     off-axis identical to 21
// 23: opt-in QWLSI_PHASE_METHOD 3 (Volkov6, MTD 701823e) and ABER_POLY_DEGREE;
//     identical to 22 at defaults
// 24: QWLSI_PROCESSING_DIM defaults to auto; configs without the key: pixel BG
//     keys keep their camera-grid size; identical to 23 when the key is set
// 25: direct-gradient phase (QWLSI_PHASE_METHOD 0) floors |U|^2 at
//     AMP_PHASE_FLOOR_REL^2 x the frame's median (default 0.03; 0 = 24; B241)
// 26: not used in main (the unmerged B240 hard-crop study build carried it)
// 27: ABER_FIT_HULL: Part 2 aberration backgrounds outside the convex hull of the
//     fit samples continue the samples' LS plane from the nearest hull point
//     (default 1 for QWLSI, 0 off-axis; 0 = 25; B243)
// 28: QWLSI normal incidence at the limits' middle (the pupil centre): the frames of a scan recorded about 0 V
//     (before session protocol 4) move by the centre command's distance from the middle; scans recorded about
//     the middle and limits symmetric about 0 V: identical to 27 (B430)
// 29: QWLSI_PHASE_SCALE scan and the gain map of QWLSI_GAIN_CORRECTION leave out the scan
//     frames that lost a PhiMask first order (the fringe check's order pass; B414);
//     identical to 28 with QWLSI_PHASE_SCALE configured and QWLSI_GAIN_CORRECTION 0, and
//     on scans where no frame is left out
// 30: QWLSI phase-scale and gain-map drift times from the run's frame_timing.csv (camera timestamps, else trigger
//     times; B446), not the frame files' modification times; runs without a usable file: identical to 29
// 31: the fringe check's order pass (fringe check 5, grating-order rules 2; B461) also judges a frame lost when its
//     main-harmonic contrast is below 1.56 x its larger pair contrast, at a carrier period of 3.2 px or less (the 1x
//     relay), so the QWLSI_PHASE_SCALE scan and the gain map leave out more frames on such scans; identical to 30 on
//     scans where no further frame is judged lost, and on scans of longer carrier periods
// 32: QWLSI_PHASE_SCALE scan refuses a scan whose phase-scale fit leaves more than 0.30 rad of residual RMS on H1 or
//     H2 (B440); every run that is processed: identical to 31
// 33: QWLSI batch Part 1 in single precision by default (QWLSI_PART1_PRECISION 32; B487): the camera-grid FFTs,
//     harmonic crops, phases, gradients and CGM integration in f32/c32, the rest in f64; identical to 32 with
//     QWLSI_PART1_PRECISION 64, with QWLSI_HARMONIC_ORDER 4 or 8, with QWLSI_INTEGRATION other than 0, and off-axis
constexpr int revision = 33;
// Camera- and processing-grid QWLSI frame apodization, shared by batch and GUI.
constexpr double qwlsi_frame_tukey_alpha = 0.025;
constexpr const char* capability = "NUMERICS_FP64_PI_V1";
// Reconstruction deposits only the QWLSI demodulated band (revision 22, B169)
constexpr const char* qwlsi_band_capability = "QWLSI_DEMODULATED_BAND_V1";
constexpr double metresFromNanometres(double v) { return v * 1e-9; }
constexpr double nanometresFromMetres(double v) { return v * 1e9; }
constexpr double metresFromMicrometres(double v) { return v * 1e-6; }
constexpr double micrometresFromMetres(double v) { return v * 1e6; }
constexpr double metresFromMillimetres(double v) { return v * 1e-3; }
constexpr double millimetresFromMetres(double v) { return v * 1e3; }
inline double parseDouble(std::string text, const std::string& key) {
    text = text.substr(0, text.find('#'));
    std::istringstream input(text);
    double value;
    std::string extra;
    if (!(input >> value) || (input >> extra) || !std::isfinite(value))
        throw std::runtime_error("Invalid numeric value for " + key + ": " + text);
    return value;
}
inline std::string number(double value) {
    if (!std::isfinite(value)) throw std::runtime_error("Cannot save nonfinite scientific value");
    std::ostringstream out;
    out << std::setprecision(std::numeric_limits<double>::max_digits10) << value;
    return out.str();
}
}
#endif
