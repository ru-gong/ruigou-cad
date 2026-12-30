#pragma once

#include "ugnx/assembly/assembly_doc.h"
#include "ugnx/core/brand_identity.h"
#include "ugnx/core/types.h"
#include "ugnx/drafting/pmi_gdt.h"
#include "ugnx/feature/part_document.h"
#include "ugnx/kernel/sheet_metal_ops.h"
#include <memory>
#include <string>
#include <optional>
#include <vector>

class QPainter;
class QTransform;

namespace ugnx {

namespace drafting_detail { struct ProjectionKey; }

enum class DrawingSheetSize {
    A4_Landscape, // 297 x 210 mm
    A4_Portrait,  // 210 x 297 mm
    A3_Landscape, // 420 x 297 mm
    A2_Landscape, // 594 x 420 mm
    A1_Landscape, // 841 x 594 mm
    A0_Landscape, // 1189 x 841 mm
};

enum class DrawingStandard {
    GB_T, // 中国机械制图国家标准 GB/T 14689 / GB/T 4458 (第一角投影)
    ISO,  // ISO First-Angle
    ASME, // Third-Angle
};

enum class StandardViewOrientation {
    Front,
    Top,
    Right,
    Left,
    Bottom,
    Back,
    Isometric,
    Trimetric,
    SectionAA,
    DetailMagnified,
    SheetMetalFlatPattern,
    HalfSectionAA,
    BreakOutSection,
    BrokenShaftView,
};

struct ProjectedLine2D {
    enum class LayerRole {
        VisibleOuter,   // Thick continuous line (0.50 mm)
        VisibleSmooth,  // Thin continuous tangent edge (0.25 mm)
        HiddenDashed,   // Dashed hidden edge (0.25 mm)
        Centerline,     // Dash-dot centerline (0.18 mm)
        SectionHatch,   // 45-deg thin continuous section hatch (0.18 mm)
        BendLine,       // Sheet metal bend line
    } role = LayerRole::VisibleOuter;

    std::vector<Vec2> polylinePaperMm; // Coordinates in view-local mm (scaled by view scale when placed on sheet)
    bool isCircleOrArc = false;
    Vec2 arcCenterLocalMm{0.0, 0.0};
    double arcRadiusModelMm = 0.0; // Unscaled true model radius for 1-click Diameter/Radius dimensioning!
    double startAngleRad = 0.0;
    double endAngleRad = 0.0;
    // Original straight edge crossing both break planes, in projected model coordinates.
    std::optional<std::pair<Vec2, Vec2>> unbrokenModelEndpoints;
    SafeTag sourceBodyTag = kNullTag;
    SafeTag sourceCompTag = kNullTag;
    int sourceEdgeIndex = 0;
    double trueEdgeLengthMm = 0.0;
};
using ProjectedCurve2D = ProjectedLine2D;

// GB/T 4457.4 Material-Specific Section Hatch Patterns
enum class HatchPatternKind {
    Metal45,        // 金属材料通用 45° 等距细实线
    CastIron,       // 铸铁/通用金属加密剖面线
    CopperAlloy,    // 铜合金 (实线 + 虚线交替 45°)
    PolymerCross45, // 非金属/工程塑料/橡胶 (45° + 135° 交叉网纹)
    AluminumLight,  // 轻合金双联线剖面
    None,
};

struct DraftingView {
    SafeTag viewId = kNullTag;
    std::string name = "主视图";
    StandardViewOrientation orientation = StandardViewOrientation::Front;
    SafeTag parentViewId = kNullTag;
    Vec2 sheetPositionMm{140.0, 160.0}; // Center on paper in mm
    double scale = 1.0;                 // e.g. 1.0 (1:1), 0.5 (1:2), 2.0 (2:1)
    bool showHiddenLines = true;
    bool showSmoothEdges = false;
    bool showAutoCenterlines = true;

    // Section A-A parameters (when orientation == SectionAA)
    std::string sectionLabel = "A";
    CoordinateSystem sectionPlane = CoordinateSystem::worldZX();
    HatchPatternKind hatchPattern = HatchPatternKind::Metal45;
    double hatchPitchMm = 3.0;
    std::vector<Vec2> sectionCutLineSheetMm; // Cutting line vertices in sheet mm drawn on parent view!

    // Detail View parameters (when orientation == DetailMagnified)
    std::string detailLabel = "B";
    Vec2 detailCenterInParentMm{0.0, 0.0};
    double detailCaptureRadiusMm = 20.0;

    // Evaluated 2D HLR geometry
    BoundingBox3D localBounds2D;
    std::vector<ProjectedLine2D> lines;
    std::vector<std::pair<Vec2, std::string>> viewNotes; // Bend callouts or labels
    bool lockOrthographicAlignment = true;
    Vec2 breakOutCenterLocalMm{0.0, 0.0};
    double breakOutRadiusMm = 22.0;
    double breakOutDepthMm = 0.0; // Offset into the body from sectionPlane along -normal
    bool hasAxisBreak = false;
    double breakGapStartModelMm = -20.0;
    double breakGapEndModelMm = 20.0;
    double breakVisualGapPaperMm = 6.0;
    bool breakAlongY = false; // Evaluated before shortening the projection
    bool useMaterialHatch = true;
    // Runtime only. The projection itself lives in lines/localBounds2D.
    std::shared_ptr<const drafting_detail::ProjectionKey> projectionKey;
    [[nodiscard]] Vec2 sheetToModelPoint(Vec2 sheetPoint) const;
    [[nodiscard]] Vec2 modelToSheetPoint(Vec2 modelPoint) const;
};

enum class Dimension2DKind {
    Horizontal,
    Vertical,
    ParallelAligned,
    Diameter,
    Radius,
    Angular,
    ChamferC,
    HoleThreadCallout,
    OrdinateX,
    OrdinateY,
};

struct DraftingDimension2D {
    SafeTag id = kNullTag;
    SafeTag ownerViewId = kNullTag;
    Dimension2DKind kind = Dimension2DKind::ParallelAligned;
    Vec2 p1SheetMm{0.0, 0.0};
    Vec2 p2SheetMm{0.0, 0.0};
    Vec2 textSheetMm{0.0, 0.0};
    double modelValue = 0.0;        // Exact unscaled model mm or deg
    std::string prefix;             // e.g. "Φ", "R", "4×Φ", "M"
    std::string fitCode;            // e.g. "H7", "g6", "H7/g6"
    std::string upperTol;           // e.g. "+0.021"
    std::string lowerTol;           // e.g. "0" or "-0.021"
    std::string overrideText;
    Vec2 angularVertexSheetMm{0.0, 0.0};
    SafeTag anchorBodyTag = kNullTag;
    SafeTag anchorComponentTag = kNullTag;
    int anchorEdgeIndex = 0;
    int anchorFaceIndexA = 0;
    int anchorFaceIndexB = 0;
    double trueModelValueMm = 0.0;
    bool hasTrueModelAnchor = false;
    bool isOrphaned = false;
};
using DrawingDimension = DraftingDimension2D;

enum class DraftingSymbolKind {
    FeatureControlFrame, // 形位公差框格
    DatumTriangle,       // 基准符号 [A]
    SurfaceRoughness,    // 表面粗糙度 Ra 1.6 / Ra 3.2
    WeldSymbol,          // 焊接符号
    LeaderNote,          // 引线文字标注
    BalloonCallout,      // 装配零件序号球标 ① ② ③
};

struct DraftingSymbol2D {
    SafeTag id = kNullTag;
    SafeTag ownerViewId = kNullTag;
    DraftingSymbolKind kind = DraftingSymbolKind::SurfaceRoughness;
    Vec2 attachSheetMm{0.0, 0.0};
    Vec2 elbowSheetMm{0.0, 0.0};
    std::string text = "Ra 1.6";
    int balloonNumber = 1;
    FeatureControlFrame fcf;
    bool weldVGroove = false;
    std::string balloonPrototypeKey;
    bool autoBalloon = false;
};

struct TitleBlockInfo {
    std::string companyName = brand::kStudioZh;
    std::string drawingTitle = "机械零件工程图";
    std::string drawingNumber = "RG-DWG-001";
    std::string materialText = "45# 钢";
    std::string massText = "0.00 kg";
    std::string scaleText = "1:1";
    std::string designer = "汝工";
    std::string checker = "—";
    std::string dateText; // Legacy explicit date. Empty uses the sheet issue date.
    std::vector<std::string> technicalRequirements{
        "1. 未注线性尺寸公差按 GB/T 1804-m 级执行；",
        "2. 未注形位公差按 GB/T 1184-K 级执行；",
        "3. 锐边倒钝 C0.5，去毛刺飞边。"
    };
};

struct BomRow {
    int itemNumber = 1;
    std::string partNumber;
    std::string partName;
    std::string materialName;
    int quantity = 1;
    double unitMassKg = 0.0;
    double totalMassKg = 0.0;
    std::string prototypeKey;
    std::string blankSizeMm;
    double unitVolumeMm3 = 0.0;
    double unitAreaMm2 = 0.0;
    std::vector<SafeTag> componentTags;
};

struct DrawingSheet {
    SafeTag sheetId = 1;
    std::string sheetName = "图纸页 1";
    DrawingSheetSize size = DrawingSheetSize::A3_Landscape;
    DrawingStandard standard = DrawingStandard::GB_T;
    TitleBlockInfo titleBlock;

    std::vector<DraftingView> views;
    std::vector<DraftingDimension2D> dimensions;
    std::vector<DraftingSymbol2D> symbols;
    std::vector<BomRow> bomRows;
    std::string sourceDocumentUuid;
    std::string sourceDocumentName;
    bool isAssemblySheet = false;
    std::string stageCode = "S";
    std::string issueDateIso;
    bool thirdAngleProjection = false;

    [[nodiscard]] Vec2 paperDimensionsMm() const noexcept;
    [[nodiscard]] std::string serializeToJsonString(bool legacy = false) const;
    bool deserializeFromJsonString(const std::string& jsonText, std::string* errorOut = nullptr);
};

class DraftingEngine {
public:
    static std::string buildHoleAndThreadCalloutText(const PartDocument* part, double pickedRadiusModelMm);
    // A confirmed unthreaded external rim has no hole callout. An unresolved
    // rim gets only its measured diameter, never an inferred hole quantity.
    static std::string buildHoleAndThreadCalloutText(const PartDocument* part, const DraftingView& view,
                                                     const ProjectedLine2D& picked);
    static ErrorCode exportBomToCsv(const DrawingSheet& sheet, const std::string& filePath,
                                    std::string* errorOut = nullptr);
    static ErrorCode exportMultiSheetToPdf(const std::vector<DrawingSheet>& sheets, const std::string& filePath,
                                           std::string* errorOut = nullptr);
    static ErrorCode computeAssemblyViewProjection(DraftingView& view, const AssemblyDocument& assy,
                                                   const DraftingView* parentView = nullptr);
    static ErrorCode computePartViewProjection(DraftingView& view, const PartDocument& part,
                                               const DraftingView* parentView = nullptr);
    // Exact OCCT HLRBRep_Algo + BRepAlgoAPI_Section + Auto Circle/Cylinder Centerline Projection!
    static ErrorCode computeViewProjection(
        DraftingView& viewInOut,
        const std::vector<BrepBody>& modelBodies,
        const DraftingView* parentView = nullptr);

    static ErrorCode populateFlatPatternView(
        DraftingView& viewInOut,
        const FlatPatternResult& flatPattern);

    // Recomputes all views, title block mass/material, and BOM rows from PartDocument or AssemblyDocument
    static void updateSheetFromPart(DrawingSheet& sheet, const PartDocument& part);
    static void updateSheetFromAssembly(DrawingSheet& sheet, const AssemblyDocument& assy, bool generateAutoBalloons = true);

    // Standard 3-View + Isometric Auto-Layout Wizard
    static void createStandardThreeViewsAndIso(
        DrawingSheet& sheet,
        const PartDocument& part,
        double scale = 1.0,
        bool includeSectionAA = false);

    // GB/T 4457.4 Material Hatch Lookup & Interactive Centerline Builders
    static HatchPatternKind hatchPatternForMaterial(const EngineeringMaterial& mat);
    static void addSymmetryCenterlineBetweenParallelLines(
        DrawingSheet& sheet, SafeTag viewId, const Vec2& a1LocalMm, const Vec2& a2LocalMm, const Vec2& b1LocalMm, const Vec2& b2LocalMm);
    static void addBoltCircleCenterline(
        DrawingSheet& sheet, SafeTag viewId, const std::vector<Vec2>& holeCentersLocalMm);

    // Production Vector Exports
    static ErrorCode exportSheetToDxf(const DrawingSheet& sheet, const std::string& filePath, std::string* errorOut = nullptr);
    static ErrorCode exportFlatPatternLaserDxf(const FlatPatternResult& flat, const std::string& filePath, std::string* errorOut = nullptr);
    static ErrorCode exportFlatPatternToLaserDxf(const FlatPatternResult& flat, const std::string& filePath,
                                                 std::string* errorOut = nullptr, bool pureCuttingOnly = false);
    static ErrorCode exportSheetToSvg(const DrawingSheet& sheet, const std::string& filePath, std::string* errorOut = nullptr);
    static ErrorCode exportSheetToPdf(const DrawingSheet& sheet, const std::string& filePath, std::string* errorOut = nullptr);
};

// The canvas and vector exporters use the same paper-space construction geometry.
namespace drafting_detail {
void bindSource(DrawingSheet& sheet, const PartDocument& part);
void bindSource(DrawingSheet& sheet, const AssemblyDocument& assembly);
std::string formatScaleRatio(double scale);
std::string formatDimensionLabel(const DraftingDimension2D& dimension);
std::string stageText(const DrawingSheet& sheet);
std::string issueDate(const DrawingSheet& sheet);
std::vector<BrepBody> assemblyBodies(const AssemblyDocument& assembly);
bool anchorDimension(DraftingDimension2D& dimension, const DraftingView& view, const ProjectedLine2D& line);
struct AnnotationGeometry {
    std::vector<std::vector<Vec2>> strokes;
    std::vector<std::pair<Vec2, std::string>> labels;
    struct Arc { Vec2 center; double radius, startRad, sweepRad; };
    std::optional<Arc> arc;
    void paint(QPainter& painter, const QTransform& paperToDevice) const;
};
std::optional<AnnotationGeometry> annotationGeometry(const DraftingDimension2D& dimension);
std::optional<AnnotationGeometry> annotationGeometry(const DraftingSymbol2D& symbol);
}

} // namespace ugnx
