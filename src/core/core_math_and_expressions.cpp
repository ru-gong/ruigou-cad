#include "ugnx/core/expression.h"
#include "ugnx/core/layer_manager.h"
#include "ugnx/core/material.h"
#include "ugnx/core/types.h"
#include "ugnx/core/undo_journal.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <fstream>
#include <nlohmann/json.hpp>
#include <set>
#include <sstream>

namespace ugnx {

namespace {
constexpr double kPi = 3.14159265358979323846;

std::uint64_t nowEpochMs() {
    using namespace std::chrono;
    return static_cast<std::uint64_t>(
        duration_cast<milliseconds>(system_clock::now().time_since_epoch()).count());
}
} // namespace

// ============================================================================
// RigidTransform
// ============================================================================
RigidTransform RigidTransform::axisAngle(const Vec3& origin, const Vec3& axisDir, double angleRad) noexcept {
    RigidTransform xf;
    const Vec3 u = axisDir.normalized();
    const double c = std::cos(angleRad);
    const double s = std::sin(angleRad);
    const double omc = 1.0 - c;

    xf.rot[0] = c + u.x * u.x * omc;
    xf.rot[1] = u.x * u.y * omc - u.z * s;
    xf.rot[2] = u.x * u.z * omc + u.y * s;

    xf.rot[3] = u.y * u.x * omc + u.z * s;
    xf.rot[4] = c + u.y * u.y * omc;
    xf.rot[5] = u.y * u.z * omc - u.x * s;

    xf.rot[6] = u.z * u.x * omc - u.y * s;
    xf.rot[7] = u.z * u.y * omc + u.x * s;
    xf.rot[8] = c + u.z * u.z * omc;

    const Vec3 rotatedOrigin = xf.applyVector(origin);
    xf.trans = origin - rotatedOrigin;
    return xf;
}

RigidTransform RigidTransform::compose(const RigidTransform& rhs) const noexcept {
    RigidTransform out;
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            out.rot[r * 3 + c] =
                rot[r * 3 + 0] * rhs.rot[0 * 3 + c] +
                rot[r * 3 + 1] * rhs.rot[1 * 3 + c] +
                rot[r * 3 + 2] * rhs.rot[2 * 3 + c];
        }
    }
    out.trans = applyPoint(rhs.trans);
    return out;
}

RigidTransform RigidTransform::inverse() const noexcept {
    RigidTransform inv;
    inv.rot[0] = rot[0]; inv.rot[1] = rot[3]; inv.rot[2] = rot[6];
    inv.rot[3] = rot[1]; inv.rot[4] = rot[4]; inv.rot[5] = rot[7];
    inv.rot[6] = rot[2]; inv.rot[7] = rot[5]; inv.rot[8] = rot[8];
    inv.trans = inv.applyVector(-trans);
    return inv;
}

// ============================================================================
// ExpressionTable (EQ_* Unit-Aware Recursive-Descent Formula Parser)
// ============================================================================
namespace {

class FormulaParser {
public:
    FormulaParser(
        const std::string& src,
        const std::map<std::string, ExpressionEntry>& vars,
        std::set<std::string>* referencedVars = nullptr)
        : src_(src), vars_(vars), referencedVars_(referencedVars) {}

    Result<double> parseFull() {
        skipWs();
        if (pos_ >= src_.size()) {
            return Result<double>::failure(ErrorCode::ExpressionSyntax, "Empty expression formula");
        }
        auto res = parseComparison();
        if (!res.ok()) return res;
        skipWs();
        if (pos_ < src_.size()) {
            return Result<double>::failure(
                ErrorCode::ExpressionSyntax,
                "Unexpected token near '" + src_.substr(pos_) + "'");
        }
        return res;
    }

private:
    void skipWs() {
        while (pos_ < src_.size() && std::isspace(static_cast<unsigned char>(src_[pos_]))) {
            ++pos_;
        }
    }

    bool matchStr(const char* lit) {
        skipWs();
        const std::size_t n = std::strlen(lit);
        if (pos_ + n <= src_.size() && src_.compare(pos_, n, lit) == 0) {
            pos_ += n;
            return true;
        }
        return false;
    }

    Result<double> parseComparison() {
        auto lhs = parseAdditive();
        if (!lhs.ok()) return lhs;
        while (true) {
            if (matchStr(">=")) {
                auto rhs = parseAdditive();
                if (!rhs.ok()) return rhs;
                lhs.value = (*lhs.value >= *rhs.value) ? 1.0 : 0.0;
            } else if (matchStr("<=")) {
                auto rhs = parseAdditive();
                if (!rhs.ok()) return rhs;
                lhs.value = (*lhs.value <= *rhs.value) ? 1.0 : 0.0;
            } else if (matchStr("==")) {
                auto rhs = parseAdditive();
                if (!rhs.ok()) return rhs;
                lhs.value = (std::abs(*lhs.value - *rhs.value) <= 1e-9) ? 1.0 : 0.0;
            } else if (matchStr("!=")) {
                auto rhs = parseAdditive();
                if (!rhs.ok()) return rhs;
                lhs.value = (std::abs(*lhs.value - *rhs.value) > 1e-9) ? 1.0 : 0.0;
            } else if (matchStr(">")) {
                auto rhs = parseAdditive();
                if (!rhs.ok()) return rhs;
                lhs.value = (*lhs.value > *rhs.value) ? 1.0 : 0.0;
            } else if (matchStr("<")) {
                auto rhs = parseAdditive();
                if (!rhs.ok()) return rhs;
                lhs.value = (*lhs.value < *rhs.value) ? 1.0 : 0.0;
            } else {
                break;
            }
        }
        return lhs;
    }

    Result<double> parseAdditive() {
        auto lhs = parseMultiplicative();
        if (!lhs.ok()) return lhs;
        while (true) {
            skipWs();
            if (pos_ < src_.size() && (src_[pos_] == '+' || src_[pos_] == '-')) {
                const char op = src_[pos_++];
                auto rhs = parseMultiplicative();
                if (!rhs.ok()) return rhs;
                lhs.value = (op == '+') ? (*lhs.value + *rhs.value) : (*lhs.value - *rhs.value);
            } else {
                break;
            }
        }
        return lhs;
    }

    Result<double> parseMultiplicative() {
        auto lhs = parsePower();
        if (!lhs.ok()) return lhs;
        while (true) {
            skipWs();
            if (pos_ < src_.size() && (src_[pos_] == '*' || src_[pos_] == '/')) {
                const char op = src_[pos_++];
                auto rhs = parsePower();
                if (!rhs.ok()) return rhs;
                if (op == '/') {
                    if (std::abs(*rhs.value) < 1e-15) {
                        return Result<double>::failure(ErrorCode::ExpressionSyntax, "Division by zero");
                    }
                    lhs.value = *lhs.value / *rhs.value;
                } else {
                    lhs.value = *lhs.value * *rhs.value;
                }
            } else {
                break;
            }
        }
        return lhs;
    }

    Result<double> parsePower() {
        auto base = parseUnary();
        if (!base.ok()) return base;
        skipWs();
        if (pos_ < src_.size() && src_[pos_] == '^') {
            ++pos_;
            auto exp = parsePower();
            if (!exp.ok()) return exp;
            base.value = std::pow(*base.value, *exp.value);
        }
        return base;
    }

    Result<double> parseUnary() {
        skipWs();
        if (pos_ < src_.size() && src_[pos_] == '+') {
            ++pos_;
            return parseUnary();
        }
        if (pos_ < src_.size() && src_[pos_] == '-') {
            ++pos_;
            auto v = parseUnary();
            if (!v.ok()) return v;
            v.value = -(*v.value);
            return v;
        }
        return parsePrimary();
    }

    double applyUnitSuffixIfPresent(double rawVal) {
        const std::size_t saved = pos_;
        skipWs();
        std::size_t start = pos_;
        while (pos_ < src_.size() && (std::isalpha(static_cast<unsigned char>(src_[pos_])) || src_[pos_] == '2' || src_[pos_] == '3')) {
            ++pos_;
        }
        if (pos_ == start) {
            pos_ = saved;
            return rawVal;
        }
        // Do not consume function/variable if followed by '(' or operator ambiguity unless known unit
        const std::string unit = src_.substr(start, pos_ - start);
        if (unit == "mm" || unit == "mm2" || unit == "mm3" || unit == "deg" || unit == "kg") {
            return rawVal;
        }
        if (unit == "cm") return rawVal * 10.0;
        if (unit == "m") return rawVal * 1000.0;
        if (unit == "in" || unit == "inch") return rawVal * 25.4;
        if (unit == "rad") return rawVal * (180.0 / kPi);
        if (unit == "g") return rawVal * 0.001;
        pos_ = saved;
        return rawVal;
    }

    Result<double> parsePrimary() {
        skipWs();
        if (pos_ >= src_.size()) {
            return Result<double>::failure(ErrorCode::ExpressionSyntax, "Unexpected end of formula");
        }
        if (src_[pos_] == '(') {
            ++pos_;
            auto inner = parseComparison();
            if (!inner.ok()) return inner;
            skipWs();
            if (pos_ >= src_.size() || src_[pos_] != ')') {
                return Result<double>::failure(ErrorCode::ExpressionSyntax, "Missing closing ')'");
            }
            ++pos_;
            inner.value = applyUnitSuffixIfPresent(*inner.value);
            return inner;
        }

        // Number literal
        if (std::isdigit(static_cast<unsigned char>(src_[pos_])) || src_[pos_] == '.') {
            const char* startPtr = src_.c_str() + pos_;
            char* endPtr = nullptr;
            const double val = std::strtod(startPtr, &endPtr);
            if (endPtr == startPtr) {
                return Result<double>::failure(ErrorCode::ExpressionSyntax, "Invalid number literal");
            }
            pos_ = static_cast<std::size_t>(endPtr - src_.c_str());
            return Result<double>::success(applyUnitSuffixIfPresent(val));
        }

        // Identifier (constant, function, or expression variable)
        if (std::isalpha(static_cast<unsigned char>(src_[pos_])) || src_[pos_] == '_') {
            const std::size_t idStart = pos_;
            while (pos_ < src_.size() &&
                   (std::isalnum(static_cast<unsigned char>(src_[pos_])) || src_[pos_] == '_')) {
                ++pos_;
            }
            const std::string ident = src_.substr(idStart, pos_ - idStart);
            skipWs();

            // Function call
            if (pos_ < src_.size() && src_[pos_] == '(') {
                ++pos_;
                std::vector<double> args;
                skipWs();
                if (pos_ < src_.size() && src_[pos_] != ')') {
                    while (true) {
                        auto arg = parseComparison();
                        if (!arg.ok()) return arg;
                        args.push_back(*arg.value);
                        skipWs();
                        if (pos_ < src_.size() && src_[pos_] == ',') {
                            ++pos_;
                        } else {
                            break;
                        }
                    }
                }
                skipWs();
                if (pos_ >= src_.size() || src_[pos_] != ')') {
                    return Result<double>::failure(ErrorCode::ExpressionSyntax, "Missing ')' in function " + ident);
                }
                ++pos_;
                return evalFunction(ident, args);
            }

            // Built-in constants
            if (ident == "pi" || ident == "PI") return Result<double>::success(kPi);
            if (ident == "e" || ident == "E") return Result<double>::success(2.71828182845904523536);

            if (referencedVars_) referencedVars_->insert(ident);
            auto it = vars_.find(ident);
            if (it == vars_.end()) {
                return Result<double>::failure(ErrorCode::ExpressionSyntax, "Unknown variable: " + ident);
            }
            return Result<double>::success(it->second.cachedValue);
        }

        return Result<double>::failure(
            ErrorCode::ExpressionSyntax,
            std::string("Unexpected character: ") + src_[pos_]);
    }

    Result<double> evalFunction(const std::string& fn, const std::vector<double>& a) {
        auto needArgs = [&](std::size_t n) -> bool { return a.size() == n; };
        // NX trigonometric functions operate in degrees by default (sin(30) == 0.5)
        if (fn == "sin" && needArgs(1)) return Result<double>::success(std::sin(a[0] * kPi / 180.0));
        if (fn == "cos" && needArgs(1)) return Result<double>::success(std::cos(a[0] * kPi / 180.0));
        if (fn == "tan" && needArgs(1)) return Result<double>::success(std::tan(a[0] * kPi / 180.0));
        if (fn == "asin" && needArgs(1)) return Result<double>::success(std::asin(std::clamp(a[0], -1.0, 1.0)) * 180.0 / kPi);
        if (fn == "acos" && needArgs(1)) return Result<double>::success(std::acos(std::clamp(a[0], -1.0, 1.0)) * 180.0 / kPi);
        if (fn == "atan" && needArgs(1)) return Result<double>::success(std::atan(a[0]) * 180.0 / kPi);
        if (fn == "atan2" && needArgs(2)) return Result<double>::success(std::atan2(a[0], a[1]) * 180.0 / kPi);
        if (fn == "sqrt" && needArgs(1)) {
            if (a[0] < 0.0) return Result<double>::failure(ErrorCode::ExpressionSyntax, "sqrt of negative value");
            return Result<double>::success(std::sqrt(a[0]));
        }
        if (fn == "abs" && needArgs(1)) return Result<double>::success(std::abs(a[0]));
        if (fn == "floor" && needArgs(1)) return Result<double>::success(std::floor(a[0]));
        if (fn == "ceil" && needArgs(1)) return Result<double>::success(std::ceil(a[0]));
        if (fn == "round" && needArgs(1)) return Result<double>::success(std::round(a[0]));
        if (fn == "pow" && needArgs(2)) return Result<double>::success(std::pow(a[0], a[1]));
        if (fn == "min" && !a.empty()) return Result<double>::success(*std::min_element(a.begin(), a.end()));
        if (fn == "max" && !a.empty()) return Result<double>::success(*std::max_element(a.begin(), a.end()));
        if (fn == "if" && needArgs(3)) return Result<double>::success(std::abs(a[0]) > 1e-12 ? a[1] : a[2]);
        return Result<double>::failure(ErrorCode::ExpressionSyntax, "Unsupported function or argument count: " + fn);
    }

    const std::string& src_;
    const std::map<std::string, ExpressionEntry>& vars_;
    std::set<std::string>* referencedVars_ = nullptr;
    std::size_t pos_ = 0;
};

} // namespace

ExpressionTable::ExpressionTable() = default;

Result<double> ExpressionTable::setExpression(
    const std::string& name,
    const std::string& formula,
    ExpressionUnit unit,
    const std::string& comment,
    bool systemGenerated) {
    if (name.empty()) {
        return Result<double>::failure(ErrorCode::InvalidInput, "Expression name cannot be empty");
    }
    const auto backup = entries_;
    ExpressionEntry entry;
    if (auto existing = entries_.find(name); existing != entries_.end()) {
        entry = existing->second;
    }
    entry.name = name;
    entry.formula = formula;
    entry.unit = unit;
    if (!comment.empty()) entry.comment = comment;
    entry.systemGenerated = systemGenerated;
    entries_[name] = entry;

    std::string err;
    const ErrorCode rc = recomputeAll(&err);
    if (rc != ErrorCode::Ok) {
        entries_ = backup;
        return Result<double>::failure(rc, err);
    }
    return Result<double>::success(entries_[name].cachedValue);
}

bool ExpressionTable::removeExpression(const std::string& name) {
    if (entries_.erase(name) == 0) return false;
    recomputeAll(nullptr);
    return true;
}

bool ExpressionTable::renameExpression(const std::string& oldName, const std::string& newName) {
    if (oldName == newName || newName.empty() || entries_.count(newName) > 0) return false;
    auto it = entries_.find(oldName);
    if (it == entries_.end()) return false;
    ExpressionEntry moved = it->second;
    moved.name = newName;
    entries_.erase(it);
    entries_[newName] = moved;
    recomputeAll(nullptr);
    return true;
}

bool ExpressionTable::has(const std::string& name) const {
    return entries_.find(name) != entries_.end();
}

std::optional<ExpressionEntry> ExpressionTable::get(const std::string& name) const {
    auto it = entries_.find(name);
    if (it == entries_.end()) return std::nullopt;
    return it->second;
}

double ExpressionTable::valueOr(const std::string& name, double fallback) const {
    auto it = entries_.find(name);
    return (it != entries_.end() && it->second.valid) ? it->second.cachedValue : fallback;
}

Result<double> ExpressionTable::evaluateFormula(
    const std::string& formula,
    ExpressionUnit /*defaultUnit*/) const {
    FormulaParser parser(formula, entries_, nullptr);
    return parser.parseFull();
}

ErrorCode ExpressionTable::recomputeAll(std::string* errorOut) {
    // 1. Discover dependency graph by dry-scanning identifier references
    std::map<std::string, std::set<std::string>> deps;
    for (const auto& [name, entry] : entries_) {
        std::set<std::string> refs;
        // Scan tokens for variable names in entries_
        const std::string& s = entry.formula;
        std::size_t i = 0;
        while (i < s.size()) {
            if (std::isalpha(static_cast<unsigned char>(s[i])) || s[i] == '_') {
                const std::size_t start = i;
                while (i < s.size() && (std::isalnum(static_cast<unsigned char>(s[i])) || s[i] == '_')) ++i;
                const std::string id = s.substr(start, i - start);
                if (entries_.count(id) > 0) refs.insert(id);
            } else {
                ++i;
            }
        }
        deps[name] = std::move(refs);
    }

    // 2. Kahn / DFS topological sort + cycle check
    enum class VisitState { Unvisited, Visiting, Visited };
    std::map<std::string, VisitState> state;
    std::vector<std::string> order;
    bool hasCycle = false;

    std::function<void(const std::string&)> dfs = [&](const std::string& u) {
        if (hasCycle) return;
        state[u] = VisitState::Visiting;
        for (const auto& v : deps[u]) {
            if (state[v] == VisitState::Visiting) {
                hasCycle = true;
                if (errorOut) *errorOut = "表达式存在循环引用: " + u + " -> " + v;
                return;
            }
            if (state[v] == VisitState::Unvisited) {
                dfs(v);
            }
        }
        state[u] = VisitState::Visited;
        order.push_back(u);
    };

    for (const auto& [name, _] : entries_) {
        if (state[name] == VisitState::Unvisited) dfs(name);
        if (hasCycle) return ErrorCode::ExpressionCycle;
    }

    // 3. Evaluate in dependency order
    for (const auto& name : order) {
        auto& e = entries_[name];
        FormulaParser parser(e.formula, entries_, nullptr);
        auto res = parser.parseFull();
        if (!res.ok()) {
            e.valid = false;
            e.errorText = res.message;
            if (errorOut) *errorOut = "表达式 '" + name + "' 语法错误: " + res.message;
            return res.code;
        }
        e.cachedValue = *res.value;
        e.valid = true;
        e.errorText.clear();
    }
    return ErrorCode::Ok;
}

std::vector<ExpressionEntry> ExpressionTable::allEntries() const {
    std::vector<ExpressionEntry> out;
    out.reserve(entries_.size());
    for (const auto& [_, e] : entries_) out.push_back(e);
    return out;
}

void ExpressionTable::clear() {
    entries_.clear();
}

// ============================================================================
// MaterialLibrary (14 Standard Industrial Materials)
// ============================================================================
const std::vector<EngineeringMaterial>& MaterialLibrary::builtinMaterials() {
    static const std::vector<EngineeringMaterial> kMats = {
        {"steel_45", "45# 优质碳素结构钢", "AISI 1045 Carbon Steel", "碳素结构钢", 7850.0, 209.0, 0.269, 355.0, ColorRgba::fromRgb8(170, 180, 192), 0.82f, 0.32f},
        {"q235b", "Q235B 碳素结构钢", "Q235B Structural Steel", "碳素结构钢", 7850.0, 206.0, 0.30, 235.0, ColorRgba::fromRgb8(158, 168, 180), 0.78f, 0.38f},
        {"steel_40cr", "40Cr 合金调质钢", "AISI 5140 Alloy Steel", "合金钢", 7820.0, 211.0, 0.277, 785.0, ColorRgba::fromRgb8(150, 162, 178), 0.86f, 0.28f},
        {"stainless_304", "304 奥氏体不锈钢", "SUS304 Stainless Steel", "不锈钢", 7930.0, 193.0, 0.29, 205.0, ColorRgba::fromRgb8(204, 212, 220), 0.90f, 0.20f},
        {"stainless_316l", "316L 耐蚀不锈钢", "SUS316L Stainless Steel", "不锈钢", 7980.0, 193.0, 0.30, 170.0, ColorRgba::fromRgb8(208, 215, 224), 0.92f, 0.18f},
        {"al_6061", "6061-T6 铝合金", "Aluminum 6061-T6", "铝合金", 2700.0, 68.9, 0.33, 276.0, ColorRgba::fromRgb8(216, 222, 230), 0.85f, 0.25f},
        {"al_7075", "7075-T6 航空铝合金", "Aluminum 7075-T6", "铝合金", 2810.0, 71.7, 0.33, 503.0, ColorRgba::fromRgb8(205, 214, 226), 0.88f, 0.22f},
        {"ti_tc4", "TC4 (Ti-6Al-4V) 钛合金", "Ti-6Al-4V Grade 5", "钛合金", 4430.0, 113.8, 0.342, 880.0, ColorRgba::fromRgb8(168, 172, 180), 0.84f, 0.30f},
        {"brass_h62", "H62 黄铜", "C28000 Brass", "铜合金", 8430.0, 105.0, 0.34, 250.0, ColorRgba::fromRgb8(218, 186, 108), 0.90f, 0.24f},
        {"copper_t2", "T2 紫铜", "C11000 Pure Copper", "铜合金", 8960.0, 117.0, 0.34, 70.0, ColorRgba::fromRgb8(214, 134, 98), 0.92f, 0.22f},
        {"cast_ht250", "HT250 灰口铸铁", "GG25 Grey Cast Iron", "铸铁", 7280.0, 120.0, 0.26, 250.0, ColorRgba::fromRgb8(116, 124, 132), 0.65f, 0.52f},
        {"plastic_abs", "ABS 工程塑料", "ABS Polymer", "工程塑料", 1050.0, 2.3, 0.35, 42.0, ColorRgba::fromRgb8(232, 234, 236), 0.10f, 0.45f},
        {"plastic_pc", "PC 聚碳酸酯", "Polycarbonate", "工程塑料", 1200.0, 2.4, 0.37, 62.0, ColorRgba::fromRgb8(190, 216, 238, 220), 0.08f, 0.16f},
        {"plastic_pom", "POM 聚甲醛 (赛钢)", "Acetal Delrin POM", "工程塑料", 1410.0, 3.1, 0.35, 68.0, ColorRgba::fromRgb8(240, 238, 228), 0.12f, 0.35f},
        {"plastic_peek", "PEEK 聚醚醚酮特种塑料", "PEEK High-Temp Polymer", "工程塑料", 1320.0, 3.6, 0.38, 100.0, ColorRgba::fromRgb8(218, 206, 184), 0.14f, 0.30f},
    };
    return kMats;
}

const EngineeringMaterial& MaterialLibrary::findById(const std::string& id) {
    const auto& all = builtinMaterials();
    for (const auto& m : all) {
        if (m.id == id) return m;
    }
    return all.front();
}

const EngineeringMaterial& MaterialLibrary::defaultMaterial() {
    return builtinMaterials().front();
}

// ============================================================================
// LayerManager (NX 256 Layers + Show/Hide)
// ============================================================================
LayerManager::LayerManager() {
    statuses_.fill(LayerStatus::Selectable);
    statuses_[workLayer_] = LayerStatus::Work;

    categories_ = {
        {"SOLIDS", "实体模型层 (1-10)", 1, 10},
        {"SHEET_METAL", "钣金特征层 (11-20)", 11, 20},
        {"SKETCHES", "二维草图层 (21-40)", 21, 40},
        {"CURVES", "空间曲线层 (41-60)", 41, 60},
        {"DATUMS", "基准坐标系与基准面 (61-80)", 61, 80},
        {"SURFACES", "自由曲面片体层 (81-90)", 81, 90},
        {"HARDWARE", "标准件重用库层 (91-100)", 91, 100},
        {"PMI", "三维尺寸与形位公差层 (101-120)", 101, 120},
    };
}

bool LayerManager::setWorkLayer(int layer) {
    if (layer < kMinLayer || layer > kMaxLayer) return false;
    if (statuses_[workLayer_] == LayerStatus::Work) {
        statuses_[workLayer_] = LayerStatus::Selectable;
    }
    workLayer_ = layer;
    statuses_[workLayer_] = LayerStatus::Work;
    return true;
}

LayerStatus LayerManager::layerStatus(int layer) const {
    if (layer < kMinLayer || layer > kMaxLayer) return LayerStatus::Invisible;
    return statuses_[layer];
}

bool LayerManager::setLayerStatus(int layer, LayerStatus status) {
    if (layer < kMinLayer || layer > kMaxLayer) return false;
    if (layer == workLayer_ && status != LayerStatus::Work) {
        return false; // Work layer cannot be made invisible directly in NX
    }
    if (status == LayerStatus::Work) {
        return setWorkLayer(layer);
    }
    statuses_[layer] = status;
    return true;
}

bool LayerManager::isLayerVisible(int layer) const {
    const auto st = layerStatus(layer);
    return st != LayerStatus::Invisible;
}

bool LayerManager::isLayerSelectable(int layer) const {
    const auto st = layerStatus(layer);
    return st == LayerStatus::Work || st == LayerStatus::Selectable;
}

void LayerManager::setCategoryVisibility(const std::string& categoryName, bool visible) {
    for (const auto& cat : categories_) {
        if (cat.name == categoryName) {
            for (int l = cat.startLayer; l <= cat.endLayer; ++l) {
                if (l == workLayer_) continue;
                statuses_[l] = visible ? LayerStatus::Selectable : LayerStatus::Invisible;
            }
        }
    }
}

void LayerManager::setObjectProps(SafeTag tag, const ObjectDisplayProps& props) {
    objectProps_[tag] = props;
}

ObjectDisplayProps LayerManager::objectProps(SafeTag tag) const {
    auto it = objectProps_.find(tag);
    if (it != objectProps_.end()) return it->second;
    ObjectDisplayProps def;
    def.layer = workLayer_;
    return def;
}

void LayerManager::removeObject(SafeTag tag) {
    objectProps_.erase(tag);
}

void LayerManager::setFaceColor(SafeTag tag, int index, const ColorRgba& color) {
    if (tag == kNullTag || index < 1) return;
    auto [it, inserted] = objectProps_.try_emplace(tag);
    if (inserted) it->second.layer = workLayer_;
    it->second.faceColors[index] = color;
}

void LayerManager::clearFaceColors(SafeTag tag) {
    auto it = objectProps_.find(tag);
    if (it != objectProps_.end()) it->second.faceColors.clear();
}

std::string LayerManager::serializeToJsonString() const {
    using nlohmann::json;
    auto rgba = [](const ColorRgba& c) { return json::array({c.r, c.g, c.b, c.a}); };
    json statuses = json::array(), objects = json::array();
    for (int i = kMinLayer; i <= kMaxLayer; ++i) {
        if (i != workLayer_ && statuses_[i] != LayerStatus::Selectable)
            statuses.push_back({i, static_cast<int>(statuses_[i])});
    }
    for (const auto& [tag, p] : objectProps_) {
        json faces = json::array();
        for (const auto& [index, c] : p.faceColors) faces.push_back({index, rgba(c)});
        objects.push_back({{"tag", tag}, {"layer", p.layer}, {"color", rgba(p.color)},
                           {"hasCustomColor", p.hasCustomColor}, {"translucencyPercent", p.translucencyPercent},
                           {"lineWidth", p.lineWidth}, {"hidden", p.hidden}, {"faceColors", std::move(faces)}});
    }
    return json{{"workLayer", workLayer_}, {"statuses", std::move(statuses)},
                {"objectProps", std::move(objects)}}.dump();
}

bool LayerManager::deserializeFromJsonString(const std::string& jsonText) {
    using nlohmann::json;
    auto rgba = [](const json& j) -> ColorRgba {
        const auto c = j.get<std::array<float, 4>>();
        return {c[0], c[1], c[2], c[3]};
    };
    try {
        const auto root = json::parse(jsonText);
        LayerManager next;
        if (!root.at("statuses").is_array() || !root.at("objectProps").is_array()) return false;
        if (!next.setWorkLayer(root.at("workLayer").get<int>())) return false;
        for (const auto& pair : root.at("statuses")) {
            const int status = pair.at(1).get<int>();
            if (status < static_cast<int>(LayerStatus::Selectable) || status > static_cast<int>(LayerStatus::Invisible) ||
                !next.setLayerStatus(pair.at(0).get<int>(), static_cast<LayerStatus>(status))) return false;
        }
        for (const auto& obj : root.at("objectProps")) {
            ObjectDisplayProps p;
            p.layer = obj.at("layer").get<int>();
            p.color = rgba(obj.at("color"));
            p.hasCustomColor = obj.at("hasCustomColor").get<bool>();
            p.translucencyPercent = obj.at("translucencyPercent").get<int>();
            p.lineWidth = obj.at("lineWidth").get<int>();
            p.hidden = obj.at("hidden").get<bool>();
            if (!obj.at("faceColors").is_array()) return false;
            for (const auto& pair : obj.at("faceColors")) {
                const int index = pair.at(0).get<int>();
                if (index < 1) return false;
                p.faceColors.emplace(index, rgba(pair.at(1)));
            }
            next.objectProps_.emplace(obj.at("tag").get<SafeTag>(), std::move(p));
        }
        *this = std::move(next);
        return true;
    } catch (const json::exception&) {
        return false;
    }
}

void LayerManager::hideObjects(const std::vector<SafeTag>& tags) {
    for (SafeTag t : tags) {
        objectProps_[t].hidden = true;
    }
}

void LayerManager::showObjects(const std::vector<SafeTag>& tags) {
    for (SafeTag t : tags) {
        objectProps_[t].hidden = false;
    }
}

void LayerManager::showAll() {
    for (auto& [_, p] : objectProps_) {
        p.hidden = false;
    }
}

void LayerManager::invertShownAndHidden() {
    for (auto& [_, p] : objectProps_) {
        p.hidden = !p.hidden;
    }
}

bool LayerManager::isObjectVisible(SafeTag tag) const {
    const auto p = objectProps(tag);
    return !p.hidden && isLayerVisible(p.layer);
}

bool LayerManager::isObjectSelectable(SafeTag tag) const {
    const auto p = objectProps(tag);
    return !p.hidden && isLayerSelectable(p.layer);
}

// ============================================================================
// UndoJournalManager (3-Layer Marks + Macro Journal + Crash Recovery)
// ============================================================================
UndoJournalManager::UndoJournalManager(std::size_t maxMarks) : maxMarks_(maxMarks) {}

int UndoJournalManager::setMark(
    UndoVisibility vis,
    const std::string& name,
    const std::string& currentSerializedState) {
    const int id = nextMarkId_++;
    undoStack_.push_back(UndoMark{id, vis, name, currentSerializedState, nowEpochMs()});
    if (vis == UndoVisibility::VisibleToUser) {
        redoStack_.clear();
    }
    while (undoStack_.size() > maxMarks_) {
        undoStack_.erase(undoStack_.begin());
    }
    if (!recoveryPath_.empty() && vis == UndoVisibility::VisibleToUser &&
        currentSerializedState.find("\"importedShapePoolId\"") == std::string::npos) {
        writeRecoverySnapshot(currentSerializedState);
    }
    return id;
}

bool UndoJournalManager::canUndo() const noexcept {
    for (auto it = undoStack_.rbegin(); it != undoStack_.rend(); ++it) {
        if (it->visibility == UndoVisibility::VisibleToUser) return true;
    }
    return false;
}

bool UndoJournalManager::canRedo() const noexcept {
    return !redoStack_.empty();
}

std::string UndoJournalManager::nextUndoName() const {
    for (auto it = undoStack_.rbegin(); it != undoStack_.rend(); ++it) {
        if (it->visibility == UndoVisibility::VisibleToUser) return it->name;
    }
    return {};
}

std::string UndoJournalManager::nextRedoName() const {
    return redoStack_.empty() ? std::string{} : redoStack_.back().name;
}

std::vector<std::string> UndoJournalManager::undoHistoryNames(std::size_t limit) const {
    std::vector<std::string> names;
    for (auto it = undoStack_.rbegin(); it != undoStack_.rend() && names.size() < limit; ++it) {
        if (it->visibility == UndoVisibility::VisibleToUser) {
            names.push_back(it->name);
        }
    }
    return names;
}

std::optional<std::string> UndoJournalManager::undo(const std::string& currentSerializedState) {
    while (!undoStack_.empty()) {
        UndoMark top = std::move(undoStack_.back());
        undoStack_.pop_back();
        if (top.visibility == UndoVisibility::VisibleToUser) {
            redoStack_.push_back(UndoMark{
                nextMarkId_++, UndoVisibility::VisibleToUser, top.name, currentSerializedState, nowEpochMs()});
            return top.statePayload;
        }
    }
    return std::nullopt;
}

std::optional<std::string> UndoJournalManager::redo(const std::string& currentSerializedState) {
    if (redoStack_.empty()) return std::nullopt;
    UndoMark top = std::move(redoStack_.back());
    redoStack_.pop_back();
    undoStack_.push_back(UndoMark{
        nextMarkId_++, UndoVisibility::VisibleToUser, top.name, currentSerializedState, nowEpochMs()});
    return top.statePayload;
}

std::optional<std::string> UndoJournalManager::rollbackToMark(int markId) {
    for (std::size_t i = undoStack_.size(); i > 0; --i) {
        if (undoStack_[i - 1].markId == markId) {
            std::string payload = undoStack_[i - 1].statePayload;
            undoStack_.resize(i - 1);
            return payload;
        }
    }
    return std::nullopt;
}

void UndoJournalManager::clear() {
    undoStack_.clear();
    redoStack_.clear();
}

void UndoJournalManager::startRecording() {
    journal_.clear();
    recording_ = true;
}

void UndoJournalManager::stopRecording() {
    recording_ = false;
}

void UndoJournalManager::recordAction(const std::string& commandId, const std::string& parametersJson) {
    if (!recording_) return;
    journal_.push_back(JournalAction{commandId, parametersJson, nowEpochMs()});
}

bool UndoJournalManager::saveJournalToFile(const std::string& filePath) const {
    nlohmann::json arr = nlohmann::json::array();
    for (const auto& act : journal_) {
        arr.push_back({
            {"commandId", act.commandId},
            {"parametersJson", act.parametersJson},
            {"timestampMs", act.timestampMs},
        });
    }
    std::ofstream ofs(filePath, std::ios::binary);
    if (!ofs) return false;
    ofs << arr.dump(2);
    return ofs.good();
}

bool UndoJournalManager::loadJournalFromFile(const std::string& filePath) {
    std::ifstream ifs(filePath, std::ios::binary);
    if (!ifs) return false;
    try {
        nlohmann::json arr = nlohmann::json::parse(ifs);
        if (!arr.is_array()) return false;
        journal_.clear();
        for (const auto& item : arr) {
            journal_.push_back(JournalAction{
                item.value("commandId", ""),
                item.value("parametersJson", "{}"),
                item.value("timestampMs", std::uint64_t{0}),
            });
        }
        return true;
    } catch (...) {
        return false;
    }
}

void UndoJournalManager::setAutoRecoveryPath(const std::string& recoveryFilePath) {
    recoveryPath_ = recoveryFilePath;
}

bool UndoJournalManager::writeRecoverySnapshot(const std::string& serializedState) const {
    if (recoveryPath_.empty()) return false;
    std::ofstream ofs(recoveryPath_, std::ios::binary);
    if (!ofs) return false;
    ofs << serializedState;
    return ofs.good();
}

void UndoJournalManager::clearRecoverySnapshot() const {
    if (!recoveryPath_.empty()) {
        std::remove(recoveryPath_.c_str());
    }
}

bool UndoJournalManager::hasPendingRecovery(const std::string& recoveryFilePath) {
    std::ifstream ifs(recoveryFilePath, std::ios::binary);
    return ifs.good() && ifs.peek() != std::ifstream::traits_type::eof();
}

} // namespace ugnx
