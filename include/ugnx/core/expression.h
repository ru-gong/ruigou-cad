#pragma once

#include "ugnx/core/types.h"
#include <map>
#include <string>
#include <vector>

namespace ugnx {

enum class ExpressionUnit {
    Unitless,
    LengthMm,
    LengthInch,
    AngleDeg,
    AngleRad,
    AreaMm2,
    VolumeMm3,
    MassKg,
};

struct ExpressionEntry {
    std::string name;
    std::string formula;       // e.g. "120", "width / 2 + 10 mm", "if(length > 80, 12, 8)"
    ExpressionUnit unit = ExpressionUnit::LengthMm;
    double cachedValue = 0.0;  // Canonical internal value (mm for length, deg for angle, kg for mass)
    std::string comment;
    bool systemGenerated = false;
    bool valid = true;
    std::string errorText;
};

// Mirrors NX LIBUGMATH EQ_* expression & tolerance subsystem (Ctrl+E)
class ExpressionTable {
public:
    ExpressionTable();

    Result<double> setExpression(
        const std::string& name,
        const std::string& formula,
        ExpressionUnit unit = ExpressionUnit::LengthMm,
        const std::string& comment = "",
        bool systemGenerated = false);

    bool removeExpression(const std::string& name);
    bool renameExpression(const std::string& oldName, const std::string& newName);

    [[nodiscard]] bool has(const std::string& name) const;
    [[nodiscard]] std::optional<ExpressionEntry> get(const std::string& name) const;
    [[nodiscard]] double valueOr(const std::string& name, double fallback = 0.0) const;

    // Evaluates an ad-hoc formula string (number or expression with existing variables & units)
    [[nodiscard]] Result<double> evaluateFormula(
        const std::string& formula,
        ExpressionUnit defaultUnit = ExpressionUnit::Unitless) const;

    // Recomputes all expressions in topological dependency order; detects cycles
    ErrorCode recomputeAll(std::string* errorOut = nullptr);

    [[nodiscard]] std::vector<ExpressionEntry> allEntries() const;
    void clear();

    // EQ_ask_*_tolerance family from nx-research/09-pipelines/curve-pipeline.md
    void setUnitSystem(UnitSystem sys) noexcept { unitSystem_ = sys; }
    [[nodiscard]] UnitSystem unitSystem() const noexcept { return unitSystem_; }
    [[nodiscard]] double askLengthTolerance() const noexcept { return lengthTolMm_; }
    [[nodiscard]] double askLengthSquaredTolerance() const noexcept { return lengthTolMm_ * lengthTolMm_; }
    [[nodiscard]] double askAngleToleranceDeg() const noexcept { return angleTolDeg_; }
    void setLengthTolerance(double tolMm) noexcept { lengthTolMm_ = std::max(1e-6, tolMm); }

private:
    std::map<std::string, ExpressionEntry> entries_;
    UnitSystem unitSystem_ = UnitSystem::MillimeterGramSecond;
    double lengthTolMm_ = 0.001; // NX default modeling distance tolerance = 0.001 mm (1 micron)
    double angleTolDeg_ = 0.01;
};

} // namespace ugnx
