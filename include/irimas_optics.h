#ifndef IRIMAS_OPTICS_H
#define IRIMAS_OPTICS_H

// Standalone C++11 Layer 1 scalar optics leaf (ADR-001, ADR-003, CONTRACT.md §2.1).
//
// Zero dependency on qwlsi_geometry.h, fft_size.h, crop_na.h, fsm_settle.h, GUI, OpenGL,
// OpenCV, or ArrayFire. Must remain strictly C++11-compatible (no std::clamp, std::gcd,
// std::optional, inline constexpr variables, or structured bindings) so it can be shared
// across qwlsi-gui (C++20), irimas-tdm-acquisition (C++11), and irimas-tdm-reconstruction (C++11).
//
// Operation order, units, and sign conventions are part of the contract: existing datasets,
// acquisition NXMAX derivation, and revision-33 processing numerics depend on exact IEEE-754
// evaluation order.

#include "scientific_numerics.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace irimas_optics {

// ---- Magnification & sample pitch ------------------------------------------------------------

// Total optical magnification Gt = (F_TUBE / F_OBJ) / RF (dimensionless).
// Exact IEEE-754 evaluation order matching src/manip.cpp:199,202 (G = f_tube / f_obj; Gt = G / rf),
// include/crop_na.h:17-18, and irimas-tdm-acquisition src/functions.cpp:137.
inline double totalMagnification(double f_tube, double f_obj, double rf) {
    return (f_tube / f_obj) / rf;
}

// Camera-grid sample pitch [m] from camera pixel pitch TPCAM [m] and total magnification Gt.
// Exact evaluation order matching src/manip.cpp:225 (hologram_pitch_m = TpCam / Gt).
inline double samplePitchMetres(double tpcam, double gt) {
    return tpcam / gt;
}

// Camera-grid sample pitch [m] from TPCAM [m], F_TUBE [m], F_OBJ [m], and inverse relay RF.
// Uses manip's evaluation order: tpcam / ((f_tube / f_obj) / rf).
// WARNING (S1.2b migration): parameter order is (tpcam, f_tube, f_obj, rf) per CONTRACT.md §2.1,
// which SWAPS (f_tube, rf) relative to legacyMultispectralSamplePitchMetres() and crop_na::samplePitch()
// (both take (tpcam, rf, f_obj, f_tube)). Double-check argument order at every migrated call site.
inline double samplePitchMetres(double tpcam, double f_tube, double f_obj, double rf) {
    return samplePitchMetres(tpcam, totalMagnification(f_tube, f_obj, rf));
}

// Legacy schema-1/2 multispectral sample pitch [m]: TPCAM * RF * F_OBJ / F_TUBE.
// Preserved explicitly for bit-exactness with src/multispectral.cpp:828 (B1 counterexample #1:
// this left-to-right product order can differ by 1 ULP from tpcam / ((f_tube / f_obj) / rf),
// which moves a half-integer reference pupil across std::round and changes scaled NXMAX by 1 bin).
// New code must use samplePitchMetres() instead. Note parameter order (tpcam, rf, f_obj, f_tube).
inline double legacyMultispectralSamplePitchMetres(double tpcam, double rf, double f_obj, double f_tube) {
    return tpcam * rf * f_obj / f_tube;
}

// ---- Pupil / crop radius (NXMAX) & resampled grid pitch --------------------------------------

// Unrounded pupil/crop radius in Fourier bins of the native camera FOV:
//   na / lambda_m * native_sample_pitch_m * n_native
// Exact left-to-right evaluation order matching include/qwlsi_geometry.h:17,
// irimas-tdm-acquisition src/functions.cpp:142, and src/multispectral.cpp:828.
// Units: na [dimensionless], lambda_m [m], native_sample_pitch_m [m], n_native [camera ROI px].
inline double unroundedPupilRadiusBins(double na, double lambda_m, double native_sample_pitch_m, int n_native) {
    return na / lambda_m * native_sample_pitch_m * n_native;
}

// Pupil / harmonic-crop radius in Fourier bins, retaining both n_native (camera FOV defining bin
// spacing 1 / (n_native * native_sample_pitch_m)) and n_grid (processing FFT side whose Nyquist
// half-width n_grid / 2 caps the radius; they differ under resampling, B2).
//
// Validates finite positive na, lambda_m, native_sample_pitch_m, n_native > 0, n_grid >= 2,
// and a finite unrounded result (throwing std::invalid_argument otherwise). Rounds with std::round
// and bounds to [1.0, double(n_grid / 2)] in double BEFORE converting to int (no signed-int
// overflow UB on large finite values).
// Note: legacy qwlsi_geometry::pupilRadiusBins did not validate inputs and clamped NA == 0 to 1.
inline int pupilRadiusBins(double na, double lambda_m, double native_sample_pitch_m,
                           int n_native, int n_grid) {
    if (!std::isfinite(na) || na <= 0.0 ||
        !std::isfinite(lambda_m) || lambda_m <= 0.0 ||
        !std::isfinite(native_sample_pitch_m) || native_sample_pitch_m <= 0.0 ||
        n_native <= 0 || n_grid < 2) {
        throw std::invalid_argument(
            "pupilRadiusBins requires finite positive NA, lambda_m, native_sample_pitch_m, "
            "n_native > 0, and n_grid >= 2");
    }
    const double unrounded = unroundedPupilRadiusBins(na, lambda_m, native_sample_pitch_m, n_native);
    if (!std::isfinite(unrounded)) {
        throw std::invalid_argument("pupilRadiusBins overflowed to a non-finite bin count");
    }
    const double rounded = std::round(unrounded);
    const double bounded = std::max(1.0, std::min(rounded, static_cast<double>(n_grid / 2)));
    return static_cast<int>(bounded);
}

// Resampled processing-grid sample pitch [m] preserving native FOV:
//   native_sample_pitch_m * n_native / n_grid
// Exact evaluation order matching include/qwlsi_geometry.h:21.
inline double processingSamplePitchMetres(double native_sample_pitch_m, int n_native, int n_grid) {
    return native_sample_pitch_m * n_native / n_grid;
}

// ---- Illumination NA voltage model -----------------------------------------------------------

// Normalized FSM scan command full scale (commands lie in [-10, +10]).
// Matches include/fsm_na_orientation.h:17, src/fsm_manager.cpp:827 (rho = 10.0f),
// and irimas-tdm-acquisition src/scan_schedule.cpp:17 (kNormalizedLimit = 10.0).
#if __cplusplus >= 201703L
inline
#endif
constexpr double kNormalizedFullScale = 10.0;

// Voltage-model illumination NA on one axis for a normalized FSM command in [-10, +10],
// before applying QWLSI_FSM_NA_SIGN:
//   na_cond_lim * na * normalized_cmd / kNormalizedFullScale
// Exact evaluation order matching include/fsm_na_orientation.h:16-18 (note: fsm_na_orientation
// declares its first two parameters as (na, na_cond_lim) while evaluating na_cond_lim * na * ...).
inline double voltageModelNa(double na_cond_lim, double na, double normalized_cmd) {
    return na_cond_lim * na * normalized_cmd / kNormalizedFullScale;
}

// Specular spectrum-bin scale [bins per normalized command unit] for FSMManager::tabPosSpecScale
// (src/fsm_manager.cpp:825-833):
//   na_cond_lim * na_obj * dim_roi * sample_pitch_m / (kNormalizedFullScale * lambda_m)
// Callers storing na_cond_lim as float (FSMManager) pass static_cast<double>(na_cond_lim) to
// preserve exact float->double promotion and division order (I2).
inline double tabPosSpecScale(double na_cond_lim, double na_obj, int dim_roi,
                              double sample_pitch_m, double lambda_m) {
    return na_cond_lim * na_obj * dim_roi * sample_pitch_m / (kNormalizedFullScale * lambda_m);
}

// ---- QWLSI slope-to-distance, alpha, and expected fringe response ----------------------------

// QWLSI wavefront-gradient scale factor alpha = period_m / (2 * pi * distance_m) [dimensionless / rad].
// Units: period_m [m] (camera-side selected harmonic-pair fringe period), distance_m [m] (signed
// camera-side grating distance). Exact match to include/QWLSI_fonctions.h:16-18.
inline double qwlsiAlpha(double period_m, double distance_m) {
    return period_m / (2.0 * scientific::pi * distance_m);
}

// Unsigned camera-side distance scale per unit phase-vs-NA slope [m / (rad / NA)]:
//   period_m * gt / (2 * pi)
// Units: period_m [m] (camera-side selected harmonic-pair fringe period; callers with period_px
// pass period_px * pixel_m, matching src/mask_alignment.cpp:628 and src/qwlsi_phase_scale.cpp:1109).
inline double distancePerUnitSlopeMetres(double period_m, double gt) {
    return period_m * gt / (2.0 * scientific::pi);
}

// Unsigned camera-side distance scale per unit phase-vs-NA slope [m / (rad / NA)] preserving
// src/illumination_calibration.cpp's exact hoisted-scale IEEE-754 multiplication grouping:
//   period_px * (pixel_m * gt) / (2 * pi)
// Can differ from distancePerUnitSlopeMetres(period_px * pixel_m, gt) by 1 ULP
// (e.g. period_px = 6, pixel_m = 3.45e-6, gt = 200), which can cross threshold boundaries.
inline double distancePerUnitSlopeFromPixelsMetres(double period_px, double pixel_m, double gt) {
    return period_px * (pixel_m * gt) / (2.0 * scientific::pi);
}

// Signed camera-side grating distance [m] from the phase-scale linear slope [rad / NA]:
//   -slope_rad_per_na * distancePerUnitSlopeMetres(period_m, gt)
// Explicitly preserves the negative-slope sign convention of src/qwlsi_phase_scale.cpp:1127,
// where phase_j = -(2 * pi * d_j / (p * Gt)) * c_j . NA_ill + drift_j(t).
inline double distanceFromNegativePhaseSlopeMetres(double slope_rad_per_na, double period_m, double gt) {
    return -slope_rad_per_na * distancePerUnitSlopeMetres(period_m, gt);
}

// Expected fringe-check phase response magnitude [rad per normalized command unit]:
//   2 * pi * |d| / (period_m * gt) * na_volts_term
// Units: abs_distance_m [m] (camera-side grating distance magnitude |d|; std::abs applied
// defensively), period_m [m] (camera-side selected harmonic-pair fringe period), gt [dimensionless],
// na_volts_term [NA per normalized command unit, i.e. voltageModelNa(na_cond_lim, na, 1.0)].
// Uses scientific::pi (bit-identical to IEEE-754 M_PI) and exact evaluation order of src/run_optics.cpp:42.
inline double expectedFringeResponseRadPerVolt(double abs_distance_m, double period_m, double gt,
                                               double na_volts_term) {
    return 2.0 * scientific::pi * std::abs(abs_distance_m) / (period_m * gt) * na_volts_term;
}

// ---- Grating camera/mask relay conversions ---------------------------------------------------

// Valid signed grating distance [m]: finite and nonzero. Matches include/qwlsi_grating_config.h:8-10.
inline bool validGratingDistance(double distance_m) {
    return std::isfinite(distance_m) && distance_m != 0.0;
}

// Camera-side main fringe period [m] from physical PhiMask pitch [um] and inverse relay RF:
//   (metresFromMicrometres(mask_period_um) / 2.0) / rf
// Exact sequential evaluation order matching include/qwlsi_grating_config.h:14-16.
inline double cameraGratingPeriod(double mask_period_um, double rf) {
    return (scientific::metresFromMicrometres(mask_period_um) / 2.0) / rf;
}

// Camera-side signed grating distance [m] from physical mask distance [m] and inverse relay RF:
//   (mask_distance_m / rf) / rf
// Sequential division avoids overflow/underflow of rf*rf. Matches include/qwlsi_grating_config.h:17-19.
inline double cameraGratingDistance(double mask_distance_m, double rf) {
    return (mask_distance_m / rf) / rf;
}

// Physical PhiMask pitch [m] from camera-side main fringe period [m] and inverse relay RF:
//   camera_period_m * 2.0 * rf
// Exact evaluation order matching include/qwlsi_grating_config.h:20-22.
inline double maskGratingPeriod(double camera_period_m, double rf) {
    return camera_period_m * 2.0 * rf;
}

// Physical signed mask distance [m] from camera-side grating distance [m] and inverse relay RF:
//   (camera_distance_m * rf) * rf
// Sequential multiplication avoids overflow/underflow of rf*rf. Matches include/qwlsi_grating_config.h:23-25.
inline double maskGratingDistance(double camera_distance_m, double rf) {
    return (camera_distance_m * rf) * rf;
}

} // namespace irimas_optics

#endif // IRIMAS_OPTICS_H
