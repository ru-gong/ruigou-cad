#include "ugnx/core/standards_db.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <string_view>
#include <utility>

namespace ugnx {

namespace {

constexpr double kPi = 3.14159265358979323846;

std::string trimAscii(const std::string& s) {
    std::size_t first = 0;
    while (first < s.size() && std::isspace(static_cast<unsigned char>(s[first]))) {
        ++first;
    }
    std::size_t last = s.size();
    while (last > first && std::isspace(static_cast<unsigned char>(s[last - 1]))) {
        --last;
    }
    return s.substr(first, last - first);
}

std::string normalizeCodeKey(const std::string& raw) {
    std::string trimmed = trimAscii(raw);
    std::string out;
    out.reserve(trimmed.size());
    for (std::size_t i = 0; i < trimmed.size(); ++i) {
        // Replace UTF-8 multiplication sign "×" (0xC3 0x97) with 'X'
        if (i + 1 < trimmed.size() &&
            static_cast<unsigned char>(trimmed[i]) == 0xC3 &&
            static_cast<unsigned char>(trimmed[i + 1]) == 0x97) {
            out.push_back('X');
            ++i;
            continue;
        }
        const unsigned char ch = static_cast<unsigned char>(trimmed[i]);
        if (std::isspace(ch)) {
            continue;
        }
        if (ch == '*') {
            out.push_back('X');
        } else if (ch < 128) {
            out.push_back(static_cast<char>(std::toupper(ch)));
        } else {
            out.push_back(trimmed[i]);
        }
    }
    return out;
}

std::string formatDeviationMm(double devMm) {
    if (std::abs(devMm) < 1e-7) {
        return "0";
    }
    const char sign = (devMm > 0.0) ? '+' : '-';
    const double absVal = std::abs(devMm);

    // Half of IT01 can be 0.15 µm. Keep up to five mm decimals.
    std::ostringstream oss;
    oss.imbue(std::locale::classic());
    oss << sign << std::fixed << std::setprecision(5) << absVal;
    std::string str = oss.str();
    const auto minLength = str.find('.') + 4;
    while (str.size() > minLength && str.back() == '0') str.pop_back();
    return str;
}

std::string formatNumberClean(double v, int maxDecimals = 3) {
    std::ostringstream oss;
    oss.imbue(std::locale::classic());
    oss << std::fixed << std::setprecision(maxDecimals) << v;
    std::string s = oss.str();
    if (s.find('.') != std::string::npos) {
        while (!s.empty() && s.back() == '0') {
            s.pop_back();
        }
        if (!s.empty() && s.back() == '.') {
            s.pop_back();
        }
    }
    return (s.empty() || s == "-0") ? "0" : s;
}

// ============================================================================
// ISO 286-1 / GB/T 1800.1-2020 Standard Tolerance Grades & Fundamental Deviations
// ============================================================================

struct DiaRangeStep {
    double dMin; // Exclusive (except 0.0 -> >0)
    double dMax; // Inclusive
};

// 21 Standard Diameter Steps (0..3150 mm) from ISO 286-1:2010 Table 1
constexpr std::array<DiaRangeStep, 21> kIso286MainSteps = {{
    {0.0, 3.0},       {3.0, 6.0},       {6.0, 10.0},      {10.0, 18.0},     {18.0, 30.0},
    {30.0, 50.0},     {50.0, 80.0},     {80.0, 120.0},    {120.0, 180.0},   {180.0, 250.0},
    {250.0, 315.0},   {315.0, 400.0},   {400.0, 500.0},   {500.0, 630.0},   {630.0, 800.0},
    {800.0, 1000.0},  {1000.0, 1250.0}, {1250.0, 1600.0}, {1600.0, 2000.0}, {2000.0, 2500.0},
    {2500.0, 3150.0},
}};

// Columns: IT01(0), IT0(1), IT1(2), IT2(3), IT3(4), IT4(5), IT5(6), IT6(7), IT7(8), IT8(9),
//          IT9(10), IT10(11), IT11(12), IT12(13), IT13(14), IT14(15), IT15(16), IT16(17), IT17(18), IT18(19)
// Values in micrometers (um) per ISO 286-1 Table 1. Zero means undefined.
constexpr double kIso286ItTableUm[21][20] = {
    // 0..3
    {0.3, 0.5, 0.8, 1.2, 2.0, 3.0, 4.0, 6.0, 10.0, 14.0, 25.0, 40.0, 60.0, 100.0, 140.0, 250.0, 400.0, 600.0, 1000.0, 1400.0},
    // 3..6
    {0.4, 0.6, 1.0, 1.5, 2.5, 4.0, 5.0, 8.0, 12.0, 18.0, 30.0, 48.0, 75.0, 120.0, 180.0, 300.0, 480.0, 750.0, 1200.0, 1800.0},
    // 6..10
    {0.4, 0.6, 1.0, 1.5, 2.5, 4.0, 6.0, 9.0, 15.0, 22.0, 36.0, 58.0, 90.0, 150.0, 220.0, 360.0, 580.0, 900.0, 1500.0, 2200.0},
    // 10..18
    {0.5, 0.8, 1.2, 2.0, 3.0, 5.0, 8.0, 11.0, 18.0, 27.0, 43.0, 70.0, 110.0, 180.0, 270.0, 430.0, 700.0, 1100.0, 1800.0, 2700.0},
    // 18..30
    {0.6, 1.0, 1.5, 2.5, 4.0, 6.0, 9.0, 13.0, 21.0, 33.0, 52.0, 84.0, 130.0, 210.0, 330.0, 520.0, 840.0, 1300.0, 2100.0, 3300.0},
    // 30..50
    {0.6, 1.0, 1.5, 2.5, 4.0, 7.0, 11.0, 16.0, 25.0, 39.0, 62.0, 100.0, 160.0, 250.0, 390.0, 620.0, 1000.0, 1600.0, 2500.0, 3900.0},
    // 50..80
    {0.8, 1.2, 2.0, 3.0, 5.0, 8.0, 13.0, 19.0, 30.0, 46.0, 74.0, 120.0, 190.0, 300.0, 460.0, 740.0, 1200.0, 1900.0, 3000.0, 4600.0},
    // 80..120
    {1.0, 1.5, 2.5, 4.0, 6.0, 10.0, 15.0, 22.0, 35.0, 54.0, 87.0, 140.0, 220.0, 350.0, 540.0, 870.0, 1400.0, 2200.0, 3500.0, 5400.0},
    // 120..180
    {1.2, 2.0, 3.5, 5.0, 8.0, 12.0, 18.0, 25.0, 40.0, 63.0, 100.0, 160.0, 250.0, 400.0, 630.0, 1000.0, 1600.0, 2500.0, 4000.0, 6300.0},
    // 180..250
    {2.0, 3.0, 4.5, 7.0, 10.0, 14.0, 20.0, 29.0, 46.0, 72.0, 115.0, 185.0, 290.0, 460.0, 720.0, 1150.0, 1850.0, 2900.0, 4600.0, 7200.0},
    // 250..315
    {2.5, 4.0, 6.0, 8.0, 12.0, 16.0, 23.0, 32.0, 52.0, 81.0, 130.0, 210.0, 320.0, 520.0, 810.0, 1300.0, 2100.0, 3200.0, 5200.0, 8100.0},
    // 315..400
    {3.0, 5.0, 7.0, 9.0, 13.0, 18.0, 25.0, 36.0, 57.0, 89.0, 140.0, 230.0, 360.0, 570.0, 890.0, 1400.0, 2300.0, 3600.0, 5700.0, 8900.0},
    // 400..500
    {4.0, 6.0, 8.0, 10.0, 15.0, 20.0, 27.0, 40.0, 63.0, 97.0, 155.0, 250.0, 400.0, 630.0, 970.0, 1550.0, 2500.0, 4000.0, 6300.0, 9700.0},
    // 500..630
    {0.0, 0.0, 9.0, 11.0, 16.0, 22.0, 32.0, 44.0, 70.0, 110.0, 175.0, 280.0, 440.0, 700.0, 1100.0, 1750.0, 2800.0, 4400.0, 7000.0, 11000.0},
    // 630..800
    {0.0, 0.0, 10.0, 13.0, 18.0, 25.0, 36.0, 50.0, 80.0, 125.0, 200.0, 320.0, 500.0, 800.0, 1250.0, 2000.0, 3200.0, 5000.0, 8000.0, 12500.0},
    // 800..1000
    {0.0, 0.0, 11.0, 15.0, 21.0, 28.0, 40.0, 56.0, 90.0, 140.0, 230.0, 360.0, 560.0, 900.0, 1400.0, 2300.0, 3600.0, 5600.0, 9000.0, 14000.0},
    // 1000..1250
    {0.0, 0.0, 13.0, 18.0, 24.0, 33.0, 47.0, 66.0, 105.0, 165.0, 260.0, 420.0, 660.0, 1050.0, 1650.0, 2600.0, 4200.0, 6600.0, 10500.0, 16500.0},
    // 1250..1600
    {0.0, 0.0, 15.0, 21.0, 29.0, 39.0, 55.0, 78.0, 125.0, 195.0, 310.0, 500.0, 780.0, 1250.0, 1950.0, 3100.0, 5000.0, 7800.0, 12500.0, 19500.0},
    // 1600..2000
    {0.0, 0.0, 18.0, 25.0, 35.0, 46.0, 65.0, 92.0, 150.0, 230.0, 370.0, 600.0, 920.0, 1500.0, 2300.0, 3700.0, 6000.0, 9200.0, 15000.0, 23000.0},
    // 2000..2500
    {0.0, 0.0, 22.0, 30.0, 41.0, 55.0, 78.0, 110.0, 175.0, 280.0, 440.0, 700.0, 1100.0, 1750.0, 2800.0, 4400.0, 7000.0, 11000.0, 17500.0, 28000.0},
    // 2500..3150
    {0.0, 0.0, 26.0, 36.0, 50.0, 68.0, 96.0, 135.0, 210.0, 330.0, 540.0, 860.0, 1350.0, 2100.0, 3300.0, 5400.0, 8600.0, 13500.0, 21000.0, 33000.0},
};

constexpr int findMainStepIndex(double nominalMm) noexcept {
    if (!(nominalMm > 0.0 && nominalMm <= 3150.0)) {
        return -1;
    }
    for (std::size_t i = 0; i < kIso286MainSteps.size(); ++i) {
        if (nominalMm <= kIso286MainSteps[i].dMax) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

// ISO 286-1 Tables 2–5. Values in µm. The extra diameter subdivisions
// for a–c and r–zc are significant even when the IT width stays constant.
constexpr double kShaftEsD[] = {-20, -30, -40, -50, -65, -80, -100, -120, -145, -170, -190, -210, -230,
                               -260, -290, -320, -350, -390, -430, -480, -520};
constexpr double kShaftEsE[] = {-14, -20, -25, -32, -40, -50, -60, -72, -85, -100, -110, -125, -135,
                               -145, -160, -170, -195, -220, -240, -260, -290};
constexpr double kShaftEsF[] = {-6, -10, -13, -16, -20, -25, -30, -36, -43, -50, -56, -62, -68,
                               -76, -80, -86, -98, -110, -120, -130, -145};
constexpr double kShaftEsG[] = {-2, -4, -5, -6, -7, -9, -10, -12, -14, -15, -17, -18, -20,
                               -22, -24, -26, -28, -30, -32, -34, -38};
constexpr double kShaftEsCD[] = {-34, -46, -56, -70, -85, -100};
constexpr double kShaftEsEF[] = {-10, -14, -18, -23, -28, -35};
constexpr double kShaftEsFG[] = {-4, -6, -8, -10, -12, -15};

constexpr double kShaftEiJ56[13] = {-2, -2, -2, -3, -4, -5, -7, -9, -11, -13, -16, -18, -20};
constexpr double kShaftEiJ7[13]  = {-4, -4, -5, -6, -8, -10, -12, -15, -18, -21, -26, -28, -32};
constexpr double kHoleEsJ6[13]   = {2, 5, 5, 6, 8, 10, 13, 16, 18, 22, 25, 29, 33};
constexpr double kHoleEsJ7[13]   = {4, 6, 8, 10, 12, 14, 18, 22, 26, 30, 36, 39, 43};
constexpr double kHoleEsJ8[13]   = {6, 10, 12, 15, 20, 24, 28, 34, 41, 47, 55, 60, 66};

constexpr double kShaftEiK47[13] = {0, 1, 1, 1, 2, 2, 2, 3, 3, 4, 4, 4, 5};
constexpr double kShaftEiM[] = {2, 4, 6, 7, 8, 9, 11, 13, 15, 17, 20, 21, 23, 26, 30, 34, 40, 48, 58, 68, 76};
constexpr double kShaftEiN[] = {4, 8, 10, 12, 15, 17, 20, 23, 27, 31, 34, 37, 40, 44, 50, 56, 66, 78, 92, 110, 135};
constexpr double kShaftEiP[] = {6, 12, 15, 18, 22, 26, 32, 37, 43, 50, 56, 62, 68, 78, 88, 100, 120, 140, 170, 195, 240};

// Absolute deviations. Empty positions in the standard are represented by
// zero here: these particular classes never have a zero fundamental offset.
struct DeviationSubStep {
    int dMax;
    int a, b, c, r, s, t, u;
    int v = 0, x = 0, y = 0, z = 0, za = 0, zb = 0, zc = 0;
};

constexpr DeviationSubStep kDeviationSubSteps[] = {
    // D     a    b    c    r     s     t     u    v    x     y     z    za    zb    zc
    {   3, 270, 140,  60,  10,   14,    0,   18,   0,  20,    0,   26,   32,   40,   60},
    {   6, 270, 140,  70,  15,   19,    0,   23,   0,  28,    0,   35,   42,   50,   80},
    {  10, 280, 150,  80,  19,   23,    0,   28,   0,  34,    0,   42,   52,   67,   97},
    {  14, 290, 150,  95,  23,   28,    0,   33,   0,  40,    0,   50,   64,   90,  130},
    {  18, 290, 150,  95,  23,   28,    0,   33,  39,  45,    0,   60,   77,  108,  150},
    {  24, 300, 160, 110,  28,   35,    0,   41,  47,  54,   63,   73,   98,  136,  188},
    {  30, 300, 160, 110,  28,   35,   41,   48,  55,  64,   75,   88,  118,  160,  218},
    {  40, 310, 170, 120,  34,   43,   48,   60,  68,  80,   94,  112,  148,  200,  274},
    {  50, 320, 180, 130,  34,   43,   54,   70,  81,  97,  114,  136,  180,  242,  325},
    {  65, 340, 190, 140,  41,   53,   66,   87, 102, 122,  144,  172,  226,  300,  405},
    {  80, 360, 200, 150,  43,   59,   75,  102, 120, 146,  174,  210,  274,  360,  480},
    { 100, 380, 220, 170,  51,   71,   91,  124, 146, 178,  214,  258,  335,  445,  585},
    { 120, 410, 240, 180,  54,   79,  104,  144, 172, 210,  254,  310,  400,  525,  690},
    { 140, 460, 260, 200,  63,   92,  122,  170, 202, 248,  300,  365,  470,  620,  800},
    { 160, 520, 280, 210,  65,  100,  134,  190, 228, 280,  340,  415,  535,  700,  900},
    { 180, 580, 310, 230,  68,  108,  146,  210, 252, 310,  380,  465,  600,  780, 1000},
    { 200, 660, 340, 240,  77,  122,  166,  236, 284, 350,  425,  520,  670,  880, 1150},
    { 225, 740, 380, 260,  80,  130,  180,  258, 310, 385,  470,  575,  740,  960, 1250},
    { 250, 820, 420, 280,  84,  140,  196,  284, 340, 425,  520,  640,  820, 1050, 1350},
    { 280, 920, 480, 300,  94,  158,  218,  315, 385, 475,  580,  710,  920, 1200, 1550},
    { 315,1050, 540, 330,  98,  170,  240,  350, 425, 525,  650,  790, 1000, 1300, 1700},
    { 355,1200, 600, 360, 108,  190,  268,  390, 475, 590,  730,  900, 1150, 1500, 1900},
    { 400,1350, 680, 400, 114,  208,  294,  435, 530, 660,  820, 1000, 1300, 1650, 2100},
    { 450,1500, 760, 440, 126,  232,  330,  490, 595, 740,  920, 1100, 1450, 1850, 2400},
    { 500,1650, 840, 480, 132,  252,  360,  540, 660, 820, 1000, 1250, 1600, 2100, 2600},
    { 560,   0,   0,   0, 150,  280,  400,  600},
    { 630,   0,   0,   0, 155,  310,  450,  660},
    { 710,   0,   0,   0, 175,  340,  500,  740},
    { 800,   0,   0,   0, 185,  380,  560,  840},
    { 900,   0,   0,   0, 210,  430,  620,  940},
    {1000,   0,   0,   0, 220,  470,  680, 1050},
    {1120,   0,   0,   0, 250,  520,  780, 1150},
    {1250,   0,   0,   0, 260,  580,  840, 1300},
    {1400,   0,   0,   0, 300,  640,  960, 1450},
    {1600,   0,   0,   0, 330,  720, 1050, 1600},
    {1800,   0,   0,   0, 370,  820, 1200, 1850},
    {2000,   0,   0,   0, 400,  920, 1350, 2000},
    {2240,   0,   0,   0, 440, 1000, 1500, 2300},
    {2500,   0,   0,   0, 460, 1100, 1650, 2500},
    {2800,   0,   0,   0, 550, 1250, 1900, 2900},
    {3150,   0,   0,   0, 580, 1400, 2100, 3200},
};

constexpr bool computeDeviationsUm(double d, int step, int grade, std::string_view code, bool hole,
                                   double& upper, double& lower) {
    const double it = kIso286ItTableUm[step][grade + 1];
    if (it == 0.0) return false; // IT01 and IT0 end at 500 mm.
    const auto fromUpper = [&](double value) {
        upper = value;
        lower = upper - it;
        return true;
    };
    const auto fromLower = [&](double value) {
        lower = value;
        upper = lower + it;
        return true;
    };
    const auto clearance = [&](double shaftEs) {
        return hole ? fromLower(-shaftEs) : fromUpper(shaftEs);
    };
    if (code == "H") return clearance(0.0);
    if (code == "JS") return fromUpper(it * 0.5);
    if (code == "G") return clearance(kShaftEsG[step]);
    if (code == "F") return clearance(kShaftEsF[step]);
    if (code == "E") return clearance(kShaftEsE[step]);
    if (code == "D") return clearance(kShaftEsD[step]);
    if (code == "CD") return d <= 50.0 && clearance(kShaftEsCD[step]);
    if (code == "EF") return d <= 50.0 && clearance(kShaftEsEF[step]);
    if (code == "FG") return d <= 50.0 && clearance(kShaftEsFG[step]);
    if (code == "J") {
        if (d > 500.0) return false;
        if (hole) {
            if (grade == 6) return fromUpper(kHoleEsJ6[step]);
            if (grade == 7) return fromUpper(kHoleEsJ7[step]);
            if (grade == 8) return fromUpper(kHoleEsJ8[step]);
        } else {
            if (grade == 5 || grade == 6) return fromLower(kShaftEiJ56[step]);
            if (grade == 7) return fromLower(kShaftEiJ7[step]);
            if (grade == 8 && d <= 3.0) return fromLower(-6.0);
        }
        return false;
    }

    // ISO 286-1 §4.3.2.5, Table 3: Δ = ITn − IT(n−1), only for
    // K/M/N through IT8 and P…ZC through IT7, in the tabulated ranges.
    const double delta = hole && d > 3.0 && d <= 500.0 && grade >= 3 && grade <= 8
                           ? it - kIso286ItTableUm[step][grade] : 0.0;
    if (code == "K") {
        const double k = d <= 500.0 && grade >= 4 && grade <= (hole ? 8 : 7)
                           ? kShaftEiK47[step] : 0.0;
        return hole ? fromUpper(grade >= 4 ? -k + delta : 0.0) : fromLower(k);
    }
    if (code == "M") {
        if (!hole) return fromLower(kShaftEiM[step]);
        if (grade == 6 && d > 250.0 && d <= 315.0) return fromUpper(-9.0);
        return fromUpper(-kShaftEiM[step] + delta);
    }
    if (code == "N") {
        if (!hole) return fromLower(kShaftEiN[step]);
        if (grade > 8 && d <= 1.0) return false;
        if (grade > 8 && d > 3.0 && d <= 500.0) return fromUpper(0.0);
        return fromUpper(-kShaftEiN[step] + delta);
    }
    const auto interference = [&](double shaftEi) {
        if (shaftEi == 0.0) return false;
        return hole ? fromUpper(-shaftEi + (grade <= 7 ? delta : 0.0)) : fromLower(shaftEi);
    };
    if (code == "P") return interference(kShaftEiP[step]);
    for (const auto& row : kDeviationSubSteps) {
        if (d > row.dMax) continue;
        if (code == "A") return d > 1.0 && row.a && clearance(-row.a);
        if (code == "B") return d > 1.0 && row.b && clearance(-row.b);
        if (code == "C") return row.c && clearance(-row.c);
        if (code == "R") return interference(row.r);
        if (code == "S") return interference(row.s);
        if (code == "T") return interference(row.t);
        if (code == "U") return interference(row.u);
        if (code == "V") return interference(row.v);
        if (code == "X") return interference(row.x);
        if (code == "Y") return interference(row.y);
        if (code == "Z") return interference(row.z);
        if (code == "ZA") return interference(row.za);
        if (code == "ZB") return interference(row.zb);
        if (code == "ZC") return interference(row.zc);
        break;
    }
    return false;
}

// ============================================================================
// 1. GB/T 196 / ISO 261 Metric Coarse & Fine + Pipe Threads + Fastener Tables
// ============================================================================

std::vector<MetricThreadSpec> buildThreadTable() {
    // Columns:
    // designation, nominalDiaMm, pitchMm, isCoarse, isPipeThread,
    // tapDrillDiaMm, minorDiaMm, pitchDiaMm, clearanceCloseMm, clearanceMediumMm,
    // cboreDiaSocketMm, cboreDepthSocketMm, csinkDia90Mm,
    // hexAcrossFlatsMm, hexHeadHeightMm, nutThicknessMm,
    // socketHeadDiaMm, socketKeyAcrossFlatsMm, washerOuterDiaMm, washerThicknessMm,
    // socket k, countersunk dk/k, pan dk/k. Micro D1 and D2 are computed below.
    std::vector<MetricThreadSpec> threads = {
        // GB/T 70.1 cap and GB/T 818 pan from M1.6. GB/T 70.3-2023 starts
        // at M2 (actual dk max, reference k max). M1.6 uses DIN 963A instead.
        {"M1.6",     1.6,   0.35,  true,  false, 1.25,  0,  0,  1.7,  1.8,  3.4,  1.8,  3.3,  3.2,  1.1,  1.3,  3.0,  1.5,  4.0,  0.3,  1.6, 3.00, 0.96, 3.2, 1.3},
        {"M2",       2.0,   0.40,  true,  false, 1.60,  0,  0,  2.2,  2.4,  4.3,  2.2,  4.3,  4.0,  1.4,  1.6,  3.8,  1.5,  5.0,  0.3,  2.0, 4.09, 1.35, 4.0, 1.6},
        {"M2.5",     2.5,   0.45,  true,  false, 2.05,  0,  0,  2.7,  2.9,  5.0,  2.7,  5.4,  5.0,  1.7,  2.0,  4.5,  2.0,  6.0,  0.5,  2.5, 5.08, 1.69, 5.0, 2.1},
        {"M3",       3.0,   0.50,  true,  false, 2.50,  2.459,  2.675,  3.2,  3.4,  6.5,  3.2,  6.5,  5.5,  2.0,  2.4,  5.5,  2.5,  7.0,  0.5},
        {"M4",       4.0,   0.70,  true,  false, 3.30,  3.242,  3.545,  4.3,  4.5,  8.0,  4.4,  8.6,  7.0,  2.8,  3.2,  7.0,  3.0,  9.0,  0.8},
        {"M5",       5.0,   0.80,  true,  false, 4.20,  4.134,  4.480,  5.3,  5.5,  9.5,  5.4,  10.6, 8.0,  3.5,  4.7,  8.5,  4.0,  10.0, 1.0},
        {"M6",       6.0,   1.00,  true,  false, 5.00,  4.917,  5.350,  6.4,  6.6,  11.0, 6.4,  12.6, 10.0, 4.0,  5.2,  10.0, 5.0,  12.0, 1.6},
        {"M8",       8.0,   1.25,  true,  false, 6.80,  6.647,  7.188,  8.4,  9.0,  14.5, 8.4,  16.5, 13.0, 5.3,  6.8,  13.0, 6.0,  16.0, 1.6},
        {"M8x1",     8.0,   1.00,  false, false, 7.00,  6.917,  7.350,  8.4,  9.0,  14.5, 8.4,  16.5, 13.0, 5.3,  6.8,  13.0, 6.0,  16.0, 1.6},
        {"M10",      10.0,  1.50,  true,  false, 8.50,  8.376,  9.026,  10.5, 11.0, 17.5, 10.4, 20.5, 16.0, 6.4,  8.4,  16.0, 8.0,  20.0, 2.0},
        {"M10x1.25", 10.0,  1.25,  false, false, 8.80,  8.647,  9.188,  10.5, 11.0, 17.5, 10.4, 20.5, 16.0, 6.4,  8.4,  16.0, 8.0,  20.0, 2.0},
        {"M12",      12.0,  1.75,  true,  false, 10.20, 10.106, 10.863, 13.0, 13.5, 20.0, 12.4, 24.5, 18.0, 7.5,  10.8, 18.0, 10.0, 24.0, 2.5},
        {"M12x1.25", 12.0,  1.25,  false, false, 10.80, 10.647, 11.188, 13.0, 13.5, 20.0, 12.4, 24.5, 18.0, 7.5,  10.8, 18.0, 10.0, 24.0, 2.5},
        {"M14",      14.0,  2.00,  true,  false, 12.00, 11.835, 12.701, 15.0, 15.5, 23.0, 14.4, 28.0, 21.0, 8.8,  12.8, 21.0, 12.0, 28.0, 2.5},
        {"M16",      16.0,  2.00,  true,  false, 14.00, 13.835, 14.701, 17.0, 17.5, 26.0, 16.4, 31.0, 24.0, 10.0, 14.8, 24.0, 14.0, 30.0, 3.0},
        {"M16x1.5",  16.0,  1.50,  false, false, 14.50, 14.376, 15.026, 17.0, 17.5, 26.0, 16.4, 31.0, 24.0, 10.0, 14.8, 24.0, 14.0, 30.0, 3.0},
        {"M20",      20.0,  2.50,  true,  false, 17.50, 17.294, 18.376, 21.0, 22.0, 33.0, 20.5, 37.0, 30.0, 12.5, 18.0, 30.0, 17.0, 37.0, 3.0},
        {"M20x1.5",  20.0,  1.50,  false, false, 18.50, 18.376, 19.026, 21.0, 22.0, 33.0, 20.5, 37.0, 30.0, 12.5, 18.0, 30.0, 17.0, 37.0, 3.0},
        {"M24",      24.0,  3.00,  true,  false, 21.00, 20.752, 22.051, 25.0, 26.0, 40.0, 24.5, 40.0, 36.0, 15.0, 21.5, 36.0, 19.0, 44.0, 4.0},
        {"M30",      30.0,  3.50,  true,  false, 26.50, 26.211, 27.727, 31.0, 33.0, 48.0, 30.5, 50.0, 46.0, 18.7, 25.6, 45.0, 22.0, 56.0, 4.0},
        {"M36",      36.0,  4.00,  true,  false, 32.00, 31.670, 33.402, 37.0, 39.0, 57.0, 36.5, 60.0, 55.0, 22.5, 31.0, 54.0, 27.0, 66.0, 5.0},
        {"M42",      42.0,  4.50,  true,  false, 37.50, 37.129, 39.077, 43.0, 45.0, 66.0, 42.5, 70.0, 65.0, 26.0, 34.0, 63.0, 32.0, 78.0, 8.0},
        {"M48",      48.0,  5.00,  true,  false, 43.00, 42.587, 44.752, 50.0, 52.0, 75.0, 48.5, 80.0, 75.0, 30.0, 38.0, 72.0, 36.0, 92.0, 8.0},
        // ISO 228-1 / GB/T 7307 55-deg Cylindrical Pipe Threads
        {"G1/8",     9.728, 0.907, false, true,  8.80,  8.566,  9.147,  10.2, 10.5, 15.0, 8.0,  11.0, 14.0, 6.0,  5.0,  14.0, 5.0,  16.0, 1.5},
        {"G1/4",     13.157,1.337, false, true,  11.80, 11.445, 12.301, 13.5, 14.0, 19.0, 10.0, 15.0, 19.0, 8.0,  6.0,  18.0, 6.0,  20.0, 1.5},
        {"G3/8",     16.662,1.337, false, true,  15.25, 14.950, 15.806, 17.2, 17.5, 23.0, 10.0, 18.5, 22.0, 9.0,  7.0,  22.0, 8.0,  24.0, 2.0},
        {"G1/2",     20.955,1.814, false, true,  19.00, 18.631, 19.793, 21.5, 22.0, 28.0, 12.0, 23.0, 27.0, 10.0, 8.0,  27.0, 10.0, 30.0, 2.0},
        {"G3/4",     26.441,1.814, false, true,  24.50, 24.117, 25.279, 27.0, 27.5, 34.0, 14.0, 28.5, 32.0, 11.0, 9.0,  33.0, 12.0, 36.0, 2.5},
        {"G1",       33.249,2.309, false, true,  30.75, 30.291, 31.770, 34.0, 34.5, 42.0, 16.0, 35.5, 41.0, 12.0, 10.0, 40.0, 14.0, 44.0, 3.0},
        // Append to preserve existing selector indices. Below the GB/T head
        // ranges these are catalog choices: miniature socket caps, DIN 963A
        // slotted flat heads, Saima #0 type 1 pans, DIN 934 nuts / 125 washers.
        // Pilot / through diameters are distinct from the suggested recesses.
        {"M1",       1.0,   0.25,  true,  false, 0.75,  0,  0,  1.1,  1.2,  2.2,  1.2,  2.2,  2.5,  0.8,  0.8,  1.9,  0.7,  3.2,  0.3,  1.0, 1.90, 0.60, 1.8, 0.5},
        {"M1.2",     1.2,   0.25,  true,  false, 0.95,  0,  0,  1.3,  1.4,  2.5,  1.4,  2.7,  3.0,  1.0,  1.0,  2.3,  0.9,  3.8,  0.3,  1.2, 2.30, 0.72, 1.8, 0.5},
        {"M1.4",     1.4,   0.30,  true,  false, 1.10,  0,  0,  1.5,  1.6,  2.8,  1.6,  3.1,  3.0,  1.2,  1.2,  2.6,  1.0,  3.8,  0.3,  1.4, 2.60, 0.84, 2.0, 0.5},
    };

    // ISO 261 Table 2. Fine variants share the head/clearance envelope.
    // Compute the basic profile before rounding for display: a pilot drill
    // specified by a machinist is not the theoretical minor diameter.
    const auto setBasicDiameters = [](MetricThreadSpec& t) {
        t.minorDiaMm = StandardsDb::metricMinorDiameterMm(t.nominalDiaMm, t.pitchMm);
        t.pitchDiaMm = t.nominalDiaMm - 0.649519052838329 * t.pitchMm;
    };
    const auto originalSize = threads.size();
    threads.reserve(originalSize + 6);
    for (std::size_t i = 0; i < originalSize; ++i) {
        auto& coarse = threads[i];
        if (coarse.isPipeThread) continue;
        coarse.socketHeadHeightMm = coarse.nominalDiaMm;
        if (!coarse.isCoarse || coarse.nominalDiaMm > 2.5) continue;
        setBasicDiameters(coarse);
        auto fine = coarse;
        fine.isCoarse = false;
        fine.pitchMm = fine.nominalDiaMm < 2.0 ? 0.20 : (fine.nominalDiaMm == 2.0 ? 0.25 : 0.35);
        fine.designation += "x" + formatNumberClean(fine.pitchMm);
        fine.tapDrillDiaMm = std::round((fine.nominalDiaMm - fine.pitchMm) * 100.0) / 100.0;
        setBasicDiameters(fine);
        threads.push_back(std::move(fine));
    }
    return threads;
}

} // namespace

const std::vector<MetricThreadSpec>& StandardsDb::allThreads() {
    static const auto kThreads = buildThreadTable();
    return kThreads;
}

MetricThreadSpec StandardsDb::findClosestMetricCoarse(double nominalDiaMm) {
    const auto& list = allThreads();
    if (!std::isfinite(nominalDiaMm) || nominalDiaMm <= 0.0) nominalDiaMm = 8.0;
    const MetricThreadSpec* best = nullptr;
    for (const auto& t : list) {
        if (t.isPipeThread || !t.isCoarse) {
            continue;
        }
        if (!best) {
            best = &t;
            continue;
        }
        // Prefer the smaller diameter on a tie, independently of catalog order.
        const double midpoint = 0.5 * (best->nominalDiaMm + t.nominalDiaMm);
        const bool smaller = t.nominalDiaMm < best->nominalDiaMm;
        if (smaller ? nominalDiaMm <= midpoint : nominalDiaMm > midpoint) best = &t;
    }
    return best ? *best : MetricThreadSpec{};
}

bool StandardsDb::parseMetricThread(const std::string& designation, double& diameterMm, double& pitchMm) {
    std::string_view token(designation);
    const auto skipSpaces = [&] {
        while (!token.empty() && std::isspace(static_cast<unsigned char>(token.front()))) {
            token.remove_prefix(1);
        }
    };
    const auto readDecimal = [&](double& value) {
        skipSpaces();
        const auto number = token.substr(0, token.find_first_not_of("0123456789."));
        if (number.empty() || number.back() == '.') return false;
        // Floating-point from_chars is unavailable on older macOS targets.
        std::istringstream input{std::string(number)};
        input.imbue(std::locale::classic());
        if (!(input >> value) || !input.eof() || !std::isfinite(value) || value <= 0.0) return false;
        token.remove_prefix(number.size());
        skipSpaces();
        return true;
    };

    skipSpaces();
    if (token.starts_with('M') || token.starts_with('m')) token.remove_prefix(1);
    double d = 0.0, p = 0.0;
    if (!readDecimal(d)) return false;
    if (!token.empty()) {
        if (token.starts_with("×")) token.remove_prefix(sizeof("×") - 1);
        else if (token.front() == 'x' || token.front() == 'X' || token.front() == '*') token.remove_prefix(1);
        else return false;
        if (!readDecimal(p) || !token.empty()) return false;
    }
    diameterMm = d;
    pitchMm = p;
    return true;
}

MetricThreadSpec StandardsDb::lookupThreadSpec(const std::string& designation) {
    for (const auto& t : allThreads()) {
        if (t.designation == designation) return t;
    }
    double d = 0.0, p = 0.0;
    if (parseMetricThread(designation, d, p)) {
        // Both operands are decimal inputs converted to double. No fuzzy
        // matching here: even a small pitch change matters on a micro thread.
        for (const auto& t : allThreads()) {
            if (!t.isPipeThread && t.nominalDiaMm == d && (p == 0.0 ? t.isCoarse : t.pitchMm == p)) {
                return t;
            }
        }
    } else {
        const auto key = normalizeCodeKey(designation);
        for (const auto& t : allThreads()) {
            if (t.isPipeThread && t.designation == key) return t;
        }
    }
    return {};
}

MetricThreadSpec StandardsDb::findThread(const std::string& designation) {
    auto match = lookupThreadSpec(designation);
    if (!match.designation.empty()) return match;
    double d = 0.0, p = 0.0;
    return findClosestMetricCoarse(parseMetricThread(designation, d, p) ? d : 8.0);
}

// ============================================================================
// 2. ISO 286-1 / GB/T 1800.1-2020 Limits & Fits Calculator
// ============================================================================

IsoFitResult StandardsDb::computeIsoFit(double nominalMm, const std::string& fitCode) {
    IsoFitResult res;
    res.nominalMm = nominalMm;

    const int stepIdx = findMainStepIndex(nominalMm);
    if (stepIdx < 0) {
        return res;
    }

    const std::string trimmed = trimAscii(fitCode);
    if (trimmed.size() < 2) {
        return res;
    }

    std::size_t pos = 0;
    while (pos < trimmed.size() && std::isalpha(static_cast<unsigned char>(trimmed[pos]))) {
        ++pos;
    }
    if (pos == 0 || pos > 2 || pos >= trimmed.size()) {
        return res;
    }

    const std::string rawLetters = trimmed.substr(0, pos);
    const std::string rawDigits = trimmed.substr(pos);

    for (char c : rawDigits) {
        if (!std::isdigit(static_cast<unsigned char>(c))) {
            return res;
        }
    }

    // Determine Hole vs Shaft from letter case (uppercase first letter => Hole, lowercase => Shaft)
    const bool isHole = std::isupper(static_cast<unsigned char>(rawLetters[0])) != 0;
    // Reject inconsistent mixed case except historic "Js"
    if (rawLetters.size() == 2) {
        const bool secondUpper = std::isupper(static_cast<unsigned char>(rawLetters[1])) != 0;
        if (isHole != secondUpper && !(rawLetters == "Js")) {
            return res;
        }
    }

    std::string upperCode = rawLetters;
    for (char& c : upperCode) {
        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    }

    int itGrade = -1; // IT01
    if (rawDigits != "01") {
        if (rawDigits.size() > 2 || (rawDigits.size() == 2 && rawDigits.front() == '0')) return res;
        itGrade = rawDigits[0] - '0';
        if (rawDigits.size() == 2) itGrade = itGrade * 10 + (rawDigits[1] - '0');
        if (itGrade < 0 || itGrade > 18) return res;
    }

    double esUm = 0.0;
    double eiUm = 0.0;
    if (!computeDeviationsUm(nominalMm, stepIdx, itGrade, upperCode, isHole, esUm, eiUm)) {
        return res;
    }

    std::string canonicalLetters = upperCode;
    if (!isHole) {
        for (char& c : canonicalLetters) {
            c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        }
    }

    res.valid = true;
    res.symbol = canonicalLetters + rawDigits;
    res.isHole = isHole;
    res.itGrade = itGrade;
    res.toleranceZoneUm = kIso286ItTableUm[stepIdx][itGrade + 1];
    res.upperDeviationMm = esUm * 0.001;
    res.lowerDeviationMm = eiUm * 0.001;
    res.upperStr = formatDeviationMm(res.upperDeviationMm);
    res.lowerStr = formatDeviationMm(res.lowerDeviationMm);
    return res;
}

PairedFitResult StandardsDb::computePairedFit(
    double nominalMm,
    const std::string& holeCode,
    const std::string& shaftCode) {
    PairedFitResult out;

    std::string hCode = trimAscii(holeCode);
    std::string sCode = trimAscii(shaftCode);
    if (sCode.empty()) {
        const std::size_t slash = hCode.find('/');
        if (slash != std::string::npos) {
            sCode = trimAscii(hCode.substr(slash + 1));
            hCode = trimAscii(hCode.substr(0, slash));
        }
    }

    out.hole = computeIsoFit(nominalMm, hCode);
    out.shaft = computeIsoFit(nominalMm, sCode);
    if (!out.hole.valid || !out.shaft.valid || !out.hole.isHole || out.shaft.isHole) {
        return out;
    }

    out.valid = true;
    out.maxClearanceMm = out.hole.upperDeviationMm - out.shaft.lowerDeviationMm;
    out.minClearanceMm = out.hole.lowerDeviationMm - out.shaft.upperDeviationMm;

    if (out.minClearanceMm >= -1e-9) {
        out.fitCategoryZh = "间隙配合";
    } else if (out.maxClearanceMm <= 1e-9) {
        out.fitCategoryZh = "过盈配合";
    } else {
        out.fitCategoryZh = "过渡配合";
    }

    std::ostringstream oss;
    oss << "Φ" << formatNumberClean(nominalMm, 5) << " " << out.hole.symbol << "/" << out.shaft.symbol
        << " [" << out.fitCategoryZh << "]：孔(" << out.hole.upperStr << " / " << out.hole.lowerStr
        << ")，轴(" << out.shaft.upperStr << " / " << out.shaft.lowerStr << ")，";
    if (out.fitCategoryZh == "间隙配合") {
        oss << "最大间隙 " << formatDeviationMm(out.maxClearanceMm) << " mm，最小间隙 "
            << formatDeviationMm(out.minClearanceMm) << " mm";
    } else if (out.fitCategoryZh == "过盈配合") {
        oss << "最大过盈 " << formatDeviationMm(out.minClearanceMm) << " mm，最小过盈 "
            << formatDeviationMm(out.maxClearanceMm) << " mm";
    } else {
        oss << "最大间隙 " << formatDeviationMm(out.maxClearanceMm) << " mm，最大过盈 "
            << formatDeviationMm(out.minClearanceMm) << " mm";
    }
    out.summaryTextZh = oss.str();
    return out;
}

std::vector<std::string> StandardsDb::commonHoleFitCodes() {
    return {"H6", "H7", "H8", "H9", "H11", "F8", "G7", "JS7", "K7", "M7", "N7", "P7", "H12", "H13"};
}

std::vector<std::string> StandardsDb::commonShaftFitCodes() {
    return {"d9", "e8", "f6", "f7", "g6", "h5", "h6", "h7", "h9", "js5", "js6", "k6", "m6", "n6", "p6", "r6", "s6", "u6"};
}

std::vector<std::string> StandardsDb::commonPairedFitCodes() {
    return {
        "H7/g6",
        "H7/f7",
        "H7/h6",
        "H7/js6",
        "H7/k6",
        "H7/m6",
        "H7/n6",
        "H7/p6",
        "H7/r6",
        "H7/s6",
        "H8/f7",
        "H8/e8",
        "H9/d9",
        "H11/c11",
    };
}

// ============================================================================
// 3. GB/T 276 Deep-Groove Ball Bearings (6000..6012, 6200..6212, 6300..6310)
// ============================================================================

const std::vector<BearingSpec>& StandardsDb::allBearings() {
    static const std::vector<BearingSpec> kBearings = {
        // 6000 Extra-Light Series (6000..6012)
        {"6000", 10.0, 26.0, 8.0,  0.3},
        {"6001", 12.0, 28.0, 8.0,  0.3},
        {"6002", 15.0, 32.0, 9.0,  0.3},
        {"6003", 17.0, 35.0, 10.0, 0.3},
        {"6004", 20.0, 42.0, 12.0, 0.6},
        {"6005", 25.0, 47.0, 12.0, 0.6},
        {"6006", 30.0, 55.0, 13.0, 1.0},
        {"6007", 35.0, 62.0, 14.0, 1.0},
        {"6008", 40.0, 68.0, 15.0, 1.0},
        {"6009", 45.0, 75.0, 16.0, 1.0},
        {"6010", 50.0, 80.0, 16.0, 1.0},
        {"6011", 55.0, 90.0, 18.0, 1.1},
        {"6012", 60.0, 95.0, 18.0, 1.1},
        // 6200 Light/Medium Series (6200..6212)
        {"6200", 10.0, 30.0, 9.0,  0.6},
        {"6201", 12.0, 32.0, 10.0, 0.6},
        {"6202", 15.0, 35.0, 11.0, 0.6},
        {"6203", 17.0, 40.0, 12.0, 0.6},
        {"6204", 20.0, 47.0, 14.0, 1.0},
        {"6205", 25.0, 52.0, 15.0, 1.0},
        {"6206", 30.0, 62.0, 16.0, 1.0},
        {"6207", 35.0, 72.0, 17.0, 1.1},
        {"6208", 40.0, 80.0, 18.0, 1.1},
        {"6209", 45.0, 85.0, 19.0, 1.1},
        {"6210", 50.0, 90.0, 20.0, 1.1},
        {"6211", 55.0, 100.0, 21.0, 1.5},
        {"6212", 60.0, 110.0, 22.0, 1.5},
        // 6300 Medium/Heavy Series (6300..6310)
        {"6300", 10.0, 35.0, 11.0, 0.6},
        {"6301", 12.0, 37.0, 12.0, 1.0},
        {"6302", 15.0, 42.0, 13.0, 1.0},
        {"6303", 17.0, 47.0, 14.0, 1.0},
        {"6304", 20.0, 52.0, 15.0, 1.1},
        {"6305", 25.0, 62.0, 17.0, 1.1},
        {"6306", 30.0, 72.0, 19.0, 1.1},
        {"6307", 35.0, 80.0, 21.0, 1.5},
        {"6308", 40.0, 90.0, 23.0, 1.5},
        {"6309", 45.0, 100.0, 25.0, 1.5},
        {"6310", 50.0, 110.0, 27.0, 2.0},
    };
    return kBearings;
}

BearingSpec StandardsDb::findBearing(const std::string& code) {
    const auto& list = allBearings();
    std::string key = normalizeCodeKey(code);
    // Strip optional seal/precision suffix such as "-2RS", "-ZZ", "/P5"
    const std::size_t sep = key.find_first_of("-/");
    if (sep != std::string::npos) {
        key = key.substr(0, sep);
    }
    // Also accept common unseparated seal/shield suffixes (e.g. 62052RS,
    // 6001ZZ/C3). Do not truncate arbitrary longer bearing numbers.
    if (key.size() > 4) {
        const auto suffix = std::string_view(key).substr(4);
        if (suffix == "Z" || suffix == "ZZ" || suffix == "2Z" || suffix == "RS" ||
            suffix == "2RS" || suffix == "2RS1" || suffix == "2RSH" || suffix == "2RZ") {
            key.resize(4);
        }
    }

    for (const auto& b : list) {
        if (b.code == key) {
            return b;
        }
    }
    // Default to 6204 (20 x 47 x 14)
    for (const auto& b : list) {
        if (b.code == "6204") {
            return b;
        }
    }
    return list.front();
}

BearingSpec StandardsDb::findClosestBearingByBore(double boreMm) {
    const auto& list = allBearings();
    if (!std::isfinite(boreMm)) return findBearing("6204");
    const BearingSpec* best = nullptr;
    double bestScore = std::numeric_limits<double>::infinity();
    for (const auto& b : list) {
        // Prefer 62xx medium series when bore difference is equal
        const double score = std::abs(b.innerBoreMm - boreMm);
        if (score < bestScore || (score == bestScore && b.code.starts_with("62") &&
                                 best && !best->code.starts_with("62"))) {
            bestScore = score;
            best = &b;
        }
    }
    return best ? *best : BearingSpec{};
}

// ============================================================================
// 4. GB/T 1096 Flat Key & Keyway Standard Table
// ============================================================================

KeywaySpec StandardsDb::findFlatKeyGB1096(double shaftDiaMm) {
    static const std::array<KeywaySpec, 20> kTable = {{
        {6.0,   8.0,   2.0,  2.0,  1.2,  1.0},
        {8.0,   10.0,  3.0,  3.0,  1.8,  1.4},
        {10.0,  12.0,  4.0,  4.0,  2.5,  1.8},
        {12.0,  17.0,  5.0,  5.0,  3.0,  2.3},
        {17.0,  22.0,  6.0,  6.0,  3.5,  2.8},
        {22.0,  30.0,  8.0,  7.0,  4.0,  3.3},
        {30.0,  38.0,  10.0, 8.0,  5.0,  3.3},
        {38.0,  44.0,  12.0, 8.0,  5.0,  3.3},
        {44.0,  50.0,  14.0, 9.0,  5.5,  3.8},
        {50.0,  58.0,  16.0, 10.0, 6.0,  4.3},
        {58.0,  65.0,  18.0, 11.0, 7.0,  4.4},
        {65.0,  75.0,  20.0, 12.0, 7.5,  4.9},
        {75.0,  85.0,  22.0, 14.0, 9.0,  5.4},
        {85.0,  95.0,  25.0, 14.0, 9.0,  5.4},
        {95.0,  110.0, 28.0, 16.0, 10.0, 6.4},
        {110.0, 130.0, 32.0, 18.0, 11.0, 7.4},
        {130.0, 150.0, 36.0, 20.0, 12.0, 8.4},
        {150.0, 170.0, 40.0, 22.0, 13.0, 9.4},
        {170.0, 200.0, 45.0, 25.0, 15.0, 10.4},
        {200.0, 230.0, 50.0, 28.0, 17.0, 11.4},
    }};

    if (!std::isfinite(shaftDiaMm)) return {};
    if (shaftDiaMm <= kTable.front().shaftMaxMm) {
        return kTable.front();
    }
    for (const auto& row : kTable) {
        if (shaftDiaMm > row.shaftMinMm && shaftDiaMm <= row.shaftMaxMm) {
            return row;
        }
    }
    return kTable.back();
}

// ============================================================================
// 5. GB/T 706 & Industrial Aluminum Extrusion Structural Section Profiles
// ============================================================================

const std::vector<StructuralProfileSpec>& StandardsDb::allStructuralProfiles() {
    static const std::vector<StructuralProfileSpec> kProfiles = {
        // GB/T 706 Hot-Rolled Equal Angles
        {StructuralProfileKind::EqualAngle_GB706, "L30x3", 30.0, 30.0, 3.0, 3.0},
        {StructuralProfileKind::EqualAngle_GB706, "L40x4", 40.0, 40.0, 4.0, 4.0},
        {StructuralProfileKind::EqualAngle_GB706, "L50x5", 50.0, 50.0, 5.0, 5.0},
        {StructuralProfileKind::EqualAngle_GB706, "L63x6", 63.0, 63.0, 6.0, 6.0},
        // GB/T 706 Hot-Rolled Channels
        {StructuralProfileKind::Channel_GB706, "[8",    80.0,  43.0, 5.0, 8.0},
        {StructuralProfileKind::Channel_GB706, "[10",   100.0, 48.0, 5.3, 8.5},
        {StructuralProfileKind::Channel_GB706, "[12.6", 126.0, 53.0, 5.5, 9.0},
        // GB/T 706 Hot-Rolled I-Beams
        {StructuralProfileKind::IBeam_GB706, "I10", 100.0, 68.0, 4.5, 7.6},
        {StructuralProfileKind::IBeam_GB706, "I14", 140.0, 80.0, 5.5, 9.1},
        {StructuralProfileKind::IBeam_GB706, "I16", 160.0, 88.0, 6.0, 9.9},
        // GB/T 6728 Cold-Formed Square Hollow Tubes
        {StructuralProfileKind::SquareHollowTube, "□40x40x3", 40.0, 40.0, 3.0, 3.0},
        {StructuralProfileKind::SquareHollowTube, "□60x60x4", 60.0, 60.0, 4.0, 4.0},
        {StructuralProfileKind::SquareHollowTube, "□80x80x5", 80.0, 80.0, 5.0, 5.0},
        // Industrial T-Slot Aluminum Extrusions
        {StructuralProfileKind::TSlotAluminum, "2020铝型材", 20.0, 20.0, 1.8, 6.0},
        {StructuralProfileKind::TSlotAluminum, "3030铝型材", 30.0, 30.0, 2.2, 8.0},
        {StructuralProfileKind::TSlotAluminum, "4040铝型材", 40.0, 40.0, 2.5, 8.2},
    };
    return kProfiles;
}

StructuralProfileSpec StandardsDb::findStructuralProfile(const std::string& code) {
    const auto& list = allStructuralProfiles();
    const std::string key = normalizeCodeKey(code);
    for (const auto& p : list) {
        if (normalizeCodeKey(p.code) == key) {
            return p;
        }
    }
    // Convenient shorthand matches (e.g. "2020", "3030", "4040", "40X40X3", "C10")
    for (const auto& p : list) {
        const std::string pKey = normalizeCodeKey(p.code);
        if (!key.empty() && pKey.find(key) != std::string::npos) {
            return p;
        }
    }
    if (key.size() >= 2 && key[0] == 'C') {
        const std::string bracketKey = "[" + key.substr(1);
        for (const auto& p : list) {
            if (normalizeCodeKey(p.code) == bracketKey) {
                return p;
            }
        }
    }
    return list.back(); // Default 4040铝型材
}

std::vector<std::vector<Vec2>> StandardsDb::buildStructuralProfileLoopsUV(const StructuralProfileSpec& spec) {
    if (!std::isfinite(spec.heightMm) || !std::isfinite(spec.widthMm) ||
        !std::isfinite(spec.webThicknessMm) || !std::isfinite(spec.flangeThicknessMm) ||
        spec.heightMm <= 0.0 || spec.widthMm <= 0.0) return {};
    const double H = std::max(10.0, spec.heightMm);
    const double W = std::max(10.0, spec.widthMm);
    const double x0 = -0.5 * W;
    const double x1 = 0.5 * W;
    const double y0 = -0.5 * H;
    const double y1 = 0.5 * H;

    switch (spec.kind) {
    case StructuralProfileKind::EqualAngle_GB706: {
        const double t = std::clamp(spec.webThicknessMm, 1.0, 0.45 * std::min(W, H));
        const double rRoot = 0.45 * t;
        const double cToe = 0.20 * t;
        // CCW L-section with root fillet facet & rounded leg toes
        std::vector<Vec2> outer = {
            {x0, y0},
            {x1, y0},
            {x1, y0 + t - cToe},
            {x1 - cToe, y0 + t},
            {x0 + t + rRoot, y0 + t},
            {x0 + t + 0.293 * rRoot, y0 + t + 0.293 * rRoot},
            {x0 + t, y0 + t + rRoot},
            {x0 + t, y1 - cToe},
            {x0 + t - cToe, y1},
            {x0, y1},
        };
        return {std::move(outer)};
    }

    case StructuralProfileKind::Channel_GB706: {
        const double tw = std::clamp(spec.webThicknessMm, 1.0, 0.45 * W);
        const double tf = std::clamp(spec.flangeThicknessMm, 1.0, 0.35 * H);
        const double tfRoot = std::min(0.42 * H, tf * 1.12);
        const double tfToe = std::max(0.5 * tf, tf * 0.88);
        // CCW hot-rolled channel '[' with authentic tapered inner flanges
        std::vector<Vec2> outer = {
            {x0, y0},
            {x1, y0},
            {x1, y0 + tfToe},
            {x0 + tw, y0 + tfRoot},
            {x0 + tw, y1 - tfRoot},
            {x1, y1 - tfToe},
            {x1, y1},
            {x0, y1},
        };
        return {std::move(outer)};
    }

    case StructuralProfileKind::IBeam_GB706: {
        const double tw = std::clamp(spec.webThicknessMm, 1.0, 0.40 * W);
        const double tf = std::clamp(spec.flangeThicknessMm, 1.0, 0.35 * H);
        const double tfRoot = std::min(0.42 * H, tf * 1.12);
        const double tfToe = std::max(0.5 * tf, tf * 0.88);
        const double hw = 0.5 * tw;
        // CCW symmetric hot-rolled I-beam
        std::vector<Vec2> outer = {
            {x0, y0},
            {x1, y0},
            {x1, y0 + tfToe},
            {hw, y0 + tfRoot},
            {hw, y1 - tfRoot},
            {x1, y1 - tfToe},
            {x1, y1},
            {x0, y1},
            {x0, y1 - tfToe},
            {-hw, y1 - tfRoot},
            {-hw, y0 + tfRoot},
            {x0, y0 + tfToe},
        };
        return {std::move(outer)};
    }

    case StructuralProfileKind::SquareHollowTube: {
        const double t = std::clamp(spec.webThicknessMm, 0.8, 0.35 * std::min(W, H));
        const double rOut = std::min(1.8 * t, 0.20 * std::min(W, H));
        const double rIn = std::max(0.4 * t, rOut - t);

        auto buildRoundedRect = [](double halfW, double halfH, double r, bool ccw) {
            std::vector<Vec2> pts;
            pts.reserve(20);
            const std::array<Vec2, 4> centers = {{
                {halfW - r, -halfH + r},
                {halfW - r, halfH - r},
                {-halfW + r, halfH - r},
                {-halfW + r, -halfH + r},
            }};
            const std::array<double, 4> baseAng = {{-0.5 * kPi, 0.0, 0.5 * kPi, kPi}};
            for (int c = 0; c < 4; ++c) {
                for (int s = 0; s <= 3; ++s) {
                    const double ang = baseAng[static_cast<std::size_t>(c)] +
                                       (static_cast<double>(s) / 3.0) * (0.5 * kPi);
                    pts.push_back({
                        centers[static_cast<std::size_t>(c)].x + r * std::cos(ang),
                        centers[static_cast<std::size_t>(c)].y + r * std::sin(ang),
                    });
                }
            }
            if (!ccw) {
                std::reverse(pts.begin(), pts.end());
            }
            return pts;
        };

        std::vector<Vec2> outer = buildRoundedRect(0.5 * W, 0.5 * H, rOut, true);
        std::vector<Vec2> inner = buildRoundedRect(0.5 * W - t, 0.5 * H - t, rIn, false);
        return {std::move(outer), std::move(inner)};
    }

    case StructuralProfileKind::TSlotAluminum: {
        // Symmetric 4-side T-Slot extrusion outer contour + central circular tapping bore inner loop
        const double S = std::min(W, H);
        const double halfS = 0.5 * S;
        const double cCorner = 0.06 * halfS;
        const double slotOpenHalf = std::clamp(0.5 * spec.flangeThicknessMm, 0.16 * halfS, 0.32 * halfS);
        const double lipDepth = 0.84 * halfS;     // Outer lip overhang inner face
        const double shoulderDepth = 0.68 * halfS;// T-nut wide undercut depth (> cavHalf so 4 slots stay disjoint!)
        const double floorDepth = 0.54 * halfS;   // Tapered T-slot floor depth
        const double cavHalf = std::max(slotOpenHalf + 0.08 * halfS, 0.49 * halfS);
        const double floorHalf = std::max(0.20 * halfS, cavHalf - (shoulderDepth - floorDepth));

        // Build one quadrant edge along +X face from y = -(halfS - cCorner) up to y = +(halfS - cCorner),
        // then rotate by 0, 90, 180, 270 deg to form exact 4-fold symmetric CCW outer loop!
        const std::array<Vec2, 12> rightSideTemplate = {{
            {halfS - cCorner, -halfS},
            {halfS, -(halfS - cCorner)},
            {halfS, -slotOpenHalf},
            {lipDepth, -slotOpenHalf},
            {lipDepth, -cavHalf},
            {shoulderDepth, -cavHalf},
            {floorDepth, -floorHalf},
            {floorDepth, floorHalf},
            {shoulderDepth, cavHalf},
            {lipDepth, cavHalf},
            {lipDepth, slotOpenHalf},
            {halfS, slotOpenHalf},
        }};

        std::vector<Vec2> outer;
        outer.reserve(rightSideTemplate.size() * 4);
        const double scaleX = W / S;
        const double scaleY = H / S;

        for (int q = 0; q < 4; ++q) {
            const double ang = static_cast<double>(q) * (0.5 * kPi);
            const double ca = std::cos(ang);
            const double sa = std::sin(ang);
            for (const Vec2& p : rightSideTemplate) {
                const double rx = p.x * ca - p.y * sa;
                const double ry = p.x * sa + p.y * ca;
                outer.push_back({rx * scaleX, ry * scaleY});
            }
        }

        // Central tapping bore (e.g. d=5.0 for 2020, d=6.8 for 3030, d=10.2 for 4040) CW inner loop
        double boreDia = 0.25 * S;
        if (std::abs(S - 20.0) < 1.0) boreDia = 5.0;
        else if (std::abs(S - 30.0) < 1.0) boreDia = 6.8;
        else if (std::abs(S - 40.0) < 1.0) boreDia = 10.2;
        const double rBore = 0.5 * boreDia;

        std::vector<Vec2> innerBore;
        constexpr int kBoreSegs = 24;
        innerBore.reserve(kBoreSegs);
        for (int i = 0; i < kBoreSegs; ++i) {
            // CW orientation for inner hole loop
            const double ang = -2.0 * kPi * (static_cast<double>(i) / static_cast<double>(kBoreSegs));
            innerBore.push_back({rBore * std::cos(ang), rBore * std::sin(ang)});
        }

        return {std::move(outer), std::move(innerBore)};
    }
    }

    return {};
}

} // namespace ugnx
