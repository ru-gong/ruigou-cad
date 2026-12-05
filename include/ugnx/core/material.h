#pragma once

#include "ugnx/core/types.h"
#include <array>
#include <string>
#include <vector>

namespace ugnx {

struct EngineeringMaterial {
    std::string id;
    std::string nameZh;
    std::string nameEn;
    std::string category;          // "碳素结构钢", "不锈钢", "铝合金", "钛合金", "铜合金", "铸铁", "工程塑料"
    double densityKgPerM3 = 7850.0; // kg/m^3 (7850 kg/m^3 = 7.85e-6 kg/mm^3)
    double youngsModulusGPa = 206.0;
    double poissonRatio = 0.30;
    double yieldStrengthMPa = 355.0;
    ColorRgba baseColor{0.70f, 0.73f, 0.77f, 1.0f};
    float metallic = 0.82f;
    float roughness = 0.32f;
};

struct MassProperties {
    double volumeMm3 = 0.0;
    double surfaceAreaMm2 = 0.0;
    double massKg = 0.0;
    double massGrams = 0.0;
    Vec3 centerOfGravity{0.0, 0.0, 0.0};
    Vec3 principalMomentsKgMm2{0.0, 0.0, 0.0};
    std::array<double, 9> inertiaTensorKgMm2{};
};

class MaterialLibrary {
public:
    static const std::vector<EngineeringMaterial>& builtinMaterials();
    static const EngineeringMaterial& findById(const std::string& id);
    static const EngineeringMaterial& defaultMaterial(); // 45# Steel
};

} // namespace ugnx
