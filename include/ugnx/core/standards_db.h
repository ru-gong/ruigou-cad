#pragma once

#include "ugnx/core/types.h"
#include <string>
#include <vector>

namespace ugnx {

// GB/T 196 / ISO 261 Metric Coarse & Fine Thread + Pipe Thread + GB/T 70 Counterbore/Countersink Table
struct MetricThreadSpec {
    std::string designation;          // e.g. "M3", "M6", "M8", "M8x1", "M10", "M12", "G1/4"
    double nominalDiaMm = 8.0;
    double pitchMm = 1.25;
    bool isCoarse = true;
    bool isPipeThread = false;
    double tapDrillDiaMm = 6.8;       // Recommended cutting-tap pilot drill
    double minorDiaMm = 6.647;        // Basic internal thread minor diameter D1
    double pitchDiaMm = 7.188;
    double clearanceCloseMm = 8.4;    // GB/T 5277 fine clearance hole, H12
    double clearanceMediumMm = 9.0;   // GB/T 5277 medium clearance hole, H13
    double cboreDiaSocketMm = 14.5;   // Suggested socket cap counterbore diameter
    double cboreDepthSocketMm = 8.4;  // Suggested socket cap counterbore depth
    double csinkDia90Mm = 16.5;       // Suggested 90-degree countersink diameter
    double hexAcrossFlatsMm = 13.0;   // GB/T 5783 / GB/T 6170 wrench size s
    double hexHeadHeightMm = 5.3;     // GB/T 5783 bolt head height k
    double nutThicknessMm = 6.8;      // GB/T 6170 nut thickness m
    double socketHeadDiaMm = 13.0;    // GB/T 70.1 socket head outer diameter dk
    double socketKeyAcrossFlatsMm = 6.0; // GB/T 70.1 hex key size s
    double washerOuterDiaMm = 16.0;   // GB/T 97.1 flat washer OD
    double washerThicknessMm = 1.6;   // GB/T 97.1 flat washer thickness
    // Head dimensions (dk, k) in mm. Zero denotes unavailable data.
    // For sizes below each GB/T range, see the miniature series in allThreads().
    double socketHeadHeightMm = 0.0;  // GB/T 70.1 from M1.6
    double countersunkHeadDiaMm = 0.0; // GB/T 70.3 from M2, actual maximum
    double countersunkHeadHeightMm = 0.0; // Reference maximum
    double panHeadDiaMm = 0.0;        // GB/T 818 from M1.6
    double panHeadHeightMm = 0.0;
};

// ISO 286 / GB/T 1800 Limits & Fits Result (0..3150 mm, IT01..IT18, Holes A..ZC, Shafts a..zc)
struct IsoFitResult {
    bool valid = false;
    double nominalMm = 0.0;
    std::string symbol;               // e.g. "H7", "g6", "js6", "p6"
    bool isHole = true;
    int itGrade = 7;
    double toleranceZoneUm = 0.0;     // Standard tolerance IT in micrometers
    double upperDeviationMm = 0.0;    // ES or es in mm (e.g. +0.025)
    double lowerDeviationMm = 0.0;    // EI or ei in mm (e.g. 0.000)
    std::string upperStr;             // Formatted e.g. "+0.025" or "0"
    std::string lowerStr;             // Formatted e.g. "0" or "-0.009"
};

struct PairedFitResult {
    bool valid = false;
    IsoFitResult hole;
    IsoFitResult shaft;
    double maxClearanceMm = 0.0;      // Positive = clearance, Negative = interference
    double minClearanceMm = 0.0;
    std::string fitCategoryZh;        // "间隙配合", "过渡配合", "过盈配合"
    std::string summaryTextZh;
};

// GB/T 276 Deep-Groove Ball Bearing Standard Table (6000 / 6200 / 6300 series)
struct BearingSpec {
    std::string code;                 // e.g. "6004", "6204", "6305"
    double innerBoreMm = 20.0;        // d
    double outerDiaMm = 47.0;         // D
    double widthMm = 14.0;            // B
    double chamferRminMm = 1.0;       // r_min
};

// GB/T 1096 Flat Key & Keyway Standard Table
struct KeywaySpec {
    double shaftMinMm = 17.0;
    double shaftMaxMm = 22.0;
    double keyWidthBMm = 6.0;         // b
    double keyHeightHMm = 6.0;        // h
    double shaftGrooveDepthT1Mm = 3.5;// t1
    double hubGrooveDepthT2Mm = 2.8;  // t2
};

// GB/T 706 & Industrial Aluminum Extrusion Structural Section Profiles
enum class StructuralProfileKind {
    EqualAngle_GB706,                 // 等边角钢 L
    Channel_GB706,                    // 热轧槽钢 [
    IBeam_GB706,                      // 热轧工字钢 I
    SquareHollowTube,                 // 方矩管 □
    TSlotAluminum,                    // 工业铝型材 2020 / 3030 / 4040
};

struct StructuralProfileSpec {
    StructuralProfileKind kind = StructuralProfileKind::TSlotAluminum;
    std::string code;                 // e.g. "L50x5", "[10", "I16", "□60x60x4", "4040铝型材"
    double heightMm = 40.0;
    double widthMm = 40.0;
    double webThicknessMm = 4.0;
    double flangeThicknessMm = 4.0;
};

class StandardsDb {
public:
    // Threads & Fastener Counterbore/Clearance Lookup
    static const std::vector<MetricThreadSpec>& allThreads();
    static MetricThreadSpec findThread(const std::string& designation);
    static MetricThreadSpec findClosestMetricCoarse(double nominalDiaMm);
    // Basic internal diameter D1, before selecting a stock tap drill.
    static constexpr double metricMinorDiameterMm(double nominalDiaMm, double pitchMm) noexcept {
        return nominalDiaMm - 1.08253175 * pitchMm;
    }
    // Parse a positive decimal diameter and optional pitch, without snapping to a
    // catalog size. An omitted pitch yields 0. Outputs are unchanged on failure.
    static bool parseMetricThread(const std::string& designation, double& diameterMm, double& pitchMm);
    // Exact lookup returns an empty designation on a miss. findThread retains
    // the legacy nearest-coarse / M8 fallback for existing callers.
    static MetricThreadSpec lookupThreadSpec(const std::string& designation);
    static MetricThreadSpec findNearestThread(double nominalDiaMm) {
        return findClosestMetricCoarse(nominalDiaMm);
    }

    // ISO 286 / GB/T 1800 Fundamental Deviations & IT Grades Calculator
    static IsoFitResult computeIsoFit(double nominalMm, const std::string& fitCode);
    static PairedFitResult computePairedFit(double nominalMm, const std::string& holeCode, const std::string& shaftCode);
    static std::vector<std::string> commonHoleFitCodes();
    static std::vector<std::string> commonShaftFitCodes();
    static std::vector<std::string> commonPairedFitCodes();

    // Standard Bearings, Keys & Structural Profiles
    static const std::vector<BearingSpec>& allBearings();
    static BearingSpec findBearing(const std::string& code);
    static BearingSpec findClosestBearingByBore(double boreMm);
    static KeywaySpec findFlatKeyGB1096(double shaftDiaMm);

    static const std::vector<StructuralProfileSpec>& allStructuralProfiles();
    static StructuralProfileSpec findStructuralProfile(const std::string& code);
    static std::vector<std::vector<Vec2>> buildStructuralProfileLoopsUV(const StructuralProfileSpec& spec);
};

} // namespace ugnx
