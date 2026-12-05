#pragma once

#include "ugnx/core/types.h"
#include <string>
#include <vector>

namespace ugnx {

// Mirrors NX UFX_GDT 14 ISO/ASME/GB Geometric Characteristic Symbols from nx-research/09-pipelines/gdt-pipeline.md
enum class GdtCharacteristic {
    Straightness,     // 直线度 ⏤
    Flatness,         // 平面度 ⏥
    Circularity,      // 圆度 ○
    Cylindricity,     // 圆柱度 ⌭
    ProfileOfLine,    // 线轮廓度 ⌒
    ProfileOfSurface, // 面轮廓度 ⌓
    Parallelism,      // 平行度 ∥
    Perpendicularity, // 垂直度 ⊥
    Angularity,       // 倾斜度 ∠
    Position,         // 位置度 ⌖
    Concentricity,    // 同轴度 ◎
    Symmetry,         // 对称度 ⌯
    CircularRunout,   // 圆跳动 ↗
    TotalRunout,      // 全跳动 ⇗
};

enum class MaterialConditionModifier {
    None,
    MaximumMaterialCondition, // Ⓜ
    LeastMaterialCondition,   // Ⓛ
};

// Feature Control Frame (FCF) + Datum Reference Frame (DRF)
struct FeatureControlFrame {
    GdtCharacteristic characteristic = GdtCharacteristic::Position;
    bool diameterZone = true; // Adds Φ before tolerance value
    double toleranceValueMm = 0.02;
    MaterialConditionModifier modifier = MaterialConditionModifier::None;
    std::string primaryDatum;   // e.g. "A"
    std::string secondaryDatum; // e.g. "B"
    std::string tertiaryDatum;  // e.g. "C"

    [[nodiscard]] std::string symbolGlyph() const;
    [[nodiscard]] std::string formattedSummary() const;
};

enum class PmiAnnotationKind {
    LinearDimension3D,
    DiameterDimension3D,
    RadiusDimension3D,
    DatumSymbol3D,         // [A], [B]
    FeatureControlFrame3D, // GD&T FCF
    SurfaceRoughness3D,    // Ra 1.6
    NoteLeader3D,
};

struct PmiAnnotation3D {
    SafeTag id = kNullTag;
    PmiAnnotationKind kind = PmiAnnotationKind::LinearDimension3D;
    Vec3 attachPointA{0.0, 0.0, 0.0};
    Vec3 attachPointB{0.0, 0.0, 0.0};
    Vec3 textLeaderPos{0.0, 0.0, 20.0};
    CoordinateSystem annotationPlane = CoordinateSystem::worldXY();
    std::string primaryText;      // e.g. "120.00 ±0.05", "Φ20 H7", "A", "Ra 1.6"
    FeatureControlFrame fcf;
    bool visible = true;
};

} // namespace ugnx
