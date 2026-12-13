#include "scientific_numerics.h"
#ifndef IRIMAS_OFFAXIS_OPTICS_H
#define IRIMAS_OFFAXIS_OPTICS_H

#include <cmath>
#include <initializer_list>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <stdexcept>

// Kept identical in preprocessing and reconstruction. Version zero retains each
// backend's historical optical model; one uses pinned-reference optics. Both take
// the reconstruction's Ewald radius from ewaldRadius below (revision 20, B126). The
// numerical precision revision applies to both optical profiles.
namespace offaxis {
// V2 (revision 17): potential-to-index conversion uses NM, as upstream since 92fd48f.
// The snapshot profile stays OFFAXIS_OPTICS_VERSION 1.
static const char* const capability = "OFFAXIS_NM_V2";
static const char* const referenceRevision = "701823e84936b4d7b745fe372c0734747a4c0fef";
inline double numericSetting(const std::string& path, const std::string& key,
                             double fallback = std::numeric_limits<double>::quiet_NaN()) {
    std::ifstream file(path); std::string line; bool found = false; double result = fallback;
    if (!file) throw std::runtime_error("Cannot read optical configuration: " + path);
    while (std::getline(file, line)) {
        line = line.substr(0, line.find('#'));
        for (char& c : line) if (c == '=') c = ' ';
        std::istringstream in(line); std::string name, extra; double value;
        if (!(in >> name) || name != key) continue;
        if (!(in >> value) || (in >> extra) || !std::isfinite(value) || (found && result != value))
            throw std::runtime_error("Invalid or conflicting optical setting " + key);
        found = true; result = value;
    }
    if (!std::isfinite(result)) throw std::runtime_error("Missing optical setting " + key);
    return result;
}
// Reconstruction Ewald radius in field-spectrum bins (revision 20, B126), for every
// profile and QWLSI. The spectrum's bin is 1/L (L = roi * pitch, the hologram field of
// view), so the medium's Ewald sphere has radius index * L / wavelength, not rounded:
// each deposit rounds its own altitude and array sizes come from DIM_FINAL and NXMAX.
// Upstream's round(crop * index / NA) is within rounding of it only when the crop is
// the configured NA's pupil and is kept, with a warning, only when the optics cannot
// decide: optical keys missing from a legacy record (read as 0), or a crop that reaches
// index * L / wavelength (NXMAX or the optical keys are wrong). The backend advertises
// ewaldCapability; the GUI requires it for every reconstruction, so its DIM_FINAL check
// and parametres.raw use this rule.
static const char* const ewaldCapability = "EWALD_RADIUS_OPTICS_V1";
enum class RadiusSource { Optics, ConfiguredNAFallback };
struct EwaldRadius { double radius, optics; RadiusSource source; };  // optics: NaN when unknown
inline EwaldRadius ewaldRadius(double crop, double index, double na, double roi,
                               double pitch, double wavelength) {
    for (double v : {crop, index, na})
        if (!std::isfinite(v) || v <= 0) throw std::runtime_error("Ewald radius parameters must be finite and positive");
    const double reference = std::round(crop * index / na);
    if (!std::isfinite(reference) || reference <= 0) throw std::runtime_error("Invalid Ewald radius round(NXMAX*n/NA)");
    for (double v : {roi, pitch, wavelength})
        if (!std::isfinite(v) || v <= 0)
            return {reference, std::numeric_limits<double>::quiet_NaN(), RadiusSource::ConfiguredNAFallback};
    const double optics = roi * pitch * index / wavelength;
    if (!std::isfinite(optics)) throw std::runtime_error("Non-finite Ewald radius from the optics");
    if (crop < optics) return {optics, optics, RadiusSource::Optics};
    return {reference, optics, RadiusSource::ConfiguredNAFallback};
}
struct Optics {
    double oil, medium, na, wavelength, pitch, roi, crop;
    void validate() const {
        for (double v : {oil, medium, na, wavelength, pitch, roi, crop})
            if (!std::isfinite(v) || v <= 0) throw std::runtime_error("Optical parameters must be finite and positive");
        if (na > oil || na > medium) throw std::runtime_error("NA must not exceed N0 or NM for transmission processing");
        if (std::floor(roi) != roi || std::floor(crop) != crop || 2 * crop > roi)
            throw std::runtime_error("Invalid off-axis ROI or crop size");
    }
    double preprocessingRadius() const { validate(); return roi * pitch * medium / wavelength; }
    double reconstructionRadius() const {
        validate(); return ewaldRadius(crop, medium, na, roi, pitch, wavelength).radius;
    }
    double mediumWaveNumber() const { validate(); return 2 * scientific::pi * medium / wavelength; }
    double indexConversion() const {
        validate(); const double kv = 2 * scientific::pi / wavelength;
        return -1 / (2 * medium * kv * kv);
    }
};
}
#endif
