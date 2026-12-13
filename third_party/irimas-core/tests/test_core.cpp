#include "acquisition_protocol.h"
#include "frame_timing.h"
#include "fsm_settle.h"
#include "irimas_core_version.h"
#include "irimas_optics.h"
#include "scan.h"

#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

static_assert(irimas_core::version == 1, "core release");
static_assert(scientific::revision == 33, "processing revision");
static_assert(acquisition_protocol::session_protocol_version == 5, "session protocol");
static_assert(frame_timing_rules_version == 4 && frame_timing_rules_recheck_below == 3, "timing rules");

static void checkSettle() {
    using namespace fsm_settle;
    assert(scanMs(0, 0) == 5);
    assert(scanPlanMs(0, 0, 0) == 100);
    assert(scanPlanMs(1, 0, 0) == 5 && scanPlanMs(2, 0, 0) == 5);
    assert(stepQuantile({}, kTypicalQuantile) == 0 && stepQuantile({0.7}, kTypicalQuantile) == 0.7);
    std::vector<double> steps(20, 0.4);
    steps[3] = 0.74;
    assert(stepQuantile(steps, kTypicalQuantile) == 0.4);
    assert(scanPlanMs(21, 0.74, stepQuantile(steps, kTypicalQuantile)) == 5);
    steps[10] = 0.74;
    assert(stepQuantile(steps, kTypicalQuantile) == 0.74);
    assert(scanPlanMs(21, 0.74, stepQuantile(steps, kTypicalQuantile)) == 10);
    for (int fraction : {-1, 0, 1, 2})
        assert(stepQuantile(steps, fraction) == (fraction <= 0 ? 0.4 : 0.74));
    assert(scanMs(0.75, 0.5) == 5);
    assert(scanMs(std::nextafter(0.75, 1.0), 0.5) == 10);
    assert(scanMs(0.75, std::nextafter(0.5, 1.0)) == 10);
    assert(scanMs(1, 0.6) == 10 && scanMs(std::nextafter(1.0, 2.0), 0.6) == 100);
    assert(scanMs(-1, 0) == 100 && scanMs(NAN, 0) == 100 && scanMs(INFINITY, 0) == 100);
    assert(scanMs(0.5, NAN) == 10);
}

static std::uint32_t bits(float value) {
    std::uint32_t result;
    static_assert(sizeof result == sizeof value, "32-bit coordinates");
    std::memcpy(&result, &value, sizeof result);
    return result;
}

static void checkScans() {
    // Second point of each 40-frame baseline buffer, including STAR's negative zero.
    const std::uint32_t expected[][2] = {
        {0x40ffb2b9, 0x3fa1fe92}, {0x3fd5489d, 0x400b186a}, {0xbf3e2d58, 0xbfa12fd8},
        {0x4113d21b, 0x4074eadb}, {0x402d2ec9, 0x402d2ec9}, {0xc1076276, 0x80000000}
    };
    for (int n : {40, 400}) {
        for (int i = 0; i < 6; ++i) {
            std::vector<float2D> points(n);
            switch (i) {
            case 0: scan_rose(10, n, points); break;
            case 1: scan_fermat(10, n, points, {146, 146}); break;
            case 2: scan_spiralOS(10, n, points, 4); break;
            case 3: scan_annular(10, 4, n, points); break;
            case 4: scan_uniform3D(10, n, points); break;
            case 5: scan_star(10, n, 3, points); break;
            }
            for (const auto& p : points)
                assert(std::abs(p.x) <= 10 && std::abs(p.y) <= 10);
            if (i == 1)
                assert(bits(points.back().x) == 0 && bits(points.back().y) == 0);
            if (n == 40)
                assert(bits(points[1].x) == expected[i][0] && bits(points[1].y) == expected[i][1]);
        }
    }
}

int main() {
    checkSettle();
    checkScans();
    const double pitch = irimas_optics::samplePitchMetres(3.45e-6, 0.2, 0.002, 0.5);
    assert(irimas_optics::pupilRadiusBins(0.5413552989130435, 4.500000e-07, pitch, 2048, 2048) == 43);
}
