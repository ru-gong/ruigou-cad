#pragma once

#include "ugnx/core/types.h"
#include "ugnx/feature/part_document.h"
#include "ugnx/kernel/analysis_ops.h"
#include <nlohmann/json_fwd.hpp>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace ugnx {

// Mirrors NX LIBASSY 8-category Assembly Constraints
enum class AssemblyMateKind {
    Fix,           // Locks all 6 DOFs of component
    Touch,         // Planar faces opposing normals & coplanar, or cylinder tangent
    Align,         // Planar faces codirectional normals & coplanar, or axes collinear
    Concentric,    // Circular edges or cylindrical faces coaxial + coplanar centers
    Distance,      // Signed offset distance between two planar faces or points
    Parallel,      // Normals/axes parallel
    Perpendicular, // Normals/axes perpendicular (90 deg)
    Angle,         // Prescribed angle (deg) between normals/axes
    Center,        // Centers midplane between two faces
};

struct AssemblyComponent {
    SafeTag instanceTag = kNullTag;
    std::string instanceName; // e.g. "housing_base_1", "GB5783_M8x30_1"
    std::shared_ptr<PartDocument> part;
    RigidTransform transform = RigidTransform::identity();
    ColorRgba overrideColor;
    bool useOverrideColor = false;
    bool visible = true;
    bool fixed = false;
    Vec3 explosionOffset{0.0, 0.0, 0.0}; // Offset applied when Exploded View is active
    SafeTag parentComponentTag = kNullTag; // Top-level when null
    bool isSubAssemblyNode = false;
    bool suppressed = false;
    bool isStandardFastenerOrShaft = false; // GB/T 4458.1 longitudinal section convention
};

struct ComponentDofInfo {
    SafeTag instanceTag = kNullTag;
    int translationalDofCount = 3;
    int rotationalDofCount = 3;
    std::vector<Vec3> freeTranslationAxesWorld;
    std::vector<Vec3> freeRotationAxesWorld;
    Vec3 originWorld{0.0, 0.0, 0.0};
    std::string summaryZh;
};

struct AssemblyArrangement {
    std::string name = "默认工作布置 (Default)";
    std::vector<std::pair<SafeTag, RigidTransform>> componentTransforms;
    std::vector<SafeTag> suppressedComponentTags;
    bool exploded = false;
};

struct WaveGeometryLink {
    SafeTag linkId = kNullTag;
    SafeTag sourceCompTag = kNullTag;
    SafeTag targetCompTag = kNullTag;
    TopoRef sourceRef;
    SafeTag createdFeatureTagInTarget = kNullTag;
    bool copyWholeBody = false;
};

struct AssemblyMate {
    SafeTag mateTag = kNullTag;
    AssemblyMateKind kind = AssemblyMateKind::Touch;
    std::string name;
    SafeTag compATag = kNullTag;
    TopoRef refA; // Face/Edge on component A
    SafeTag compBTag = kNullTag;
    TopoRef refB; // Face/Edge on component B
    double valueMmOrDeg = 0.0;
    bool flipAlignment = false;
    bool suppressed = false;
    bool satisfied = true;
    double residualError = 0.0;
};

struct AssemblySolveReport {
    bool converged = true;
    int iterations = 0;
    double maxResidual = 0.0;
    int unsatisfiedCount = 0;
    std::string statusTextZh;
};

struct ExplosionTraceSegment {
    Vec3 startWorld{0.0, 0.0, 0.0};
    Vec3 endWorld{0.0, 0.0, 0.0};
    SafeTag compTag = kNullTag;
};

class AssemblyDocument {
public:
    AssemblyDocument();
    explicit AssemblyDocument(std::string name);

    [[nodiscard]] const std::string& name() const noexcept { return name_; }
    void setName(std::string n) { name_ = std::move(n); }

    SafeTag addComponent(
        std::shared_ptr<PartDocument> part,
        const std::string& instanceName = "",
        const RigidTransform& initialXf = RigidTransform::identity());

    // Insert an occurrence with its placement expressed in the parent's coordinates.
    SafeTag addComponentUnder(SafeTag parentTag, std::shared_ptr<PartDocument> part,
                              const std::string& instanceName, const RigidTransform& localXf);
    bool removeComponent(SafeTag instanceTag);
    [[nodiscard]] AssemblyComponent* findComponent(SafeTag instanceTag);
    [[nodiscard]] const AssemblyComponent* findComponent(SafeTag instanceTag) const;
    [[nodiscard]] const std::vector<AssemblyComponent>& components() const noexcept { return components_; }
    [[nodiscard]] std::vector<AssemblyComponent>& componentsMut() noexcept { return components_; }

    SafeTag createSubAssemblyNode(const std::string& subAssyName, SafeTag parentTag = kNullTag);
    bool reparentComponent(SafeTag childInstanceTag, SafeTag newParentSubAssyTag);
    bool setActiveWorkComponent(SafeTag instanceTag);
    [[nodiscard]] SafeTag activeWorkComponentTag() const noexcept { return activeWorkCompTag_; }
    [[nodiscard]] AssemblyComponent* activeWorkComponent();
    [[nodiscard]] const AssemblyComponent* activeWorkComponent() const;

    std::vector<SafeTag> patternComponentLinear(
        SafeTag seedInstanceTag, const Vec3& dir1World, int count1, double pitch1Mm,
        const Vec3& dir2World = {0.0, 1.0, 0.0}, int count2 = 1, double pitch2Mm = 30.0);
    std::vector<SafeTag> patternComponentCircular(
        SafeTag seedInstanceTag, const Vec3& axisOriginWorld, const Vec3& axisDirWorld,
        int totalCount, double spanAngleDeg = 360.0);
    std::vector<SafeTag> patternComponentOnHostHoles(SafeTag fastenerInstanceTag, SafeTag targetHostCompTag);
    SafeTag mirrorComponent(SafeTag sourceInstanceTag, const CoordinateSystem& mirrorPlaneWorld);
    bool replaceComponentPart(SafeTag instanceTag, std::shared_ptr<PartDocument> newPart, bool reSolveMates = true);
    std::vector<SafeTag> createComponentsFromMultiBodyPart(const PartDocument& masterPart);

    Result<SafeTag> createWaveLink(
        SafeTag sourceCompTag, const TopoRef& sourceRef, SafeTag targetCompTag, bool copyWholeBody = false);
    ErrorCode updateAllWaveLinks();
    [[nodiscard]] const std::vector<WaveGeometryLink>& waveLinks() const noexcept { return waveLinks_; }
    ErrorCode applyAssemblyCut(const BrepBody& toolBodyWorld, const std::vector<SafeTag>& targetCompTags);

    bool setComponentExplosionOffset(SafeTag instanceTag, const Vec3& explosionDeltaWorld);
    [[nodiscard]] ComponentDofInfo analyzeComponentDof(SafeTag instanceTag) const;
    void saveArrangement(const std::string& arrangementName);
    bool activateArrangement(const std::string& arrangementName);
    [[nodiscard]] const std::vector<AssemblyArrangement>& arrangements() const noexcept { return arrangements_; }
    void stepKinematicMotion(
        SafeTag driverCompTag, const Vec3& driverAxisOriginWorld, const Vec3& driverAxisDirWorld,
        double deltaAngleDeg, SafeTag drivenGearCompTag = kNullTag,
        const Vec3& drivenAxisOriginWorld = {0.0, 0.0, 0.0}, const Vec3& drivenAxisDirWorld = {0.0, 0.0, 1.0},
        double teethRatioDriverOverDriven = 0.0);

    SafeTag addMate(AssemblyMate mate, bool solveNow = true);
    [[nodiscard]] Result<SafeTag> tryAddMate(AssemblyMate mate);
    [[nodiscard]] AssemblySolveReport evaluateMateCandidate(const AssemblyMate& candidate) const;
    bool removeMate(SafeTag mateTag, bool solveNow = true);
    [[nodiscard]] const std::vector<AssemblyMate>& mates() const noexcept { return mates_; }
    [[nodiscard]] std::vector<AssemblyMate>& matesMut() noexcept { return mates_; }

    // 6-DOF Nonlinear Rigid-Body Assembly Constraint Solver (Euler-Rodrigues + Levenberg-Marquardt)
    AssemblySolveReport solveMates();

    void pushUndoMark(const std::string& label);
    bool performUndo();
    bool performRedo();
    [[nodiscard]] bool canUndo() const noexcept { return !undo_.empty(); }
    [[nodiscard]] bool canRedo() const noexcept { return !redo_.empty(); }

    // Exploded View Management
    void autoComputeRadialAxialExplosion(double explosionFactor = 1.6);
    void clearExplosion();
    void setExplodedViewActive(bool active) noexcept { explodedActive_ = active; }
    [[nodiscard]] bool isExplodedViewActive() const noexcept { return explodedActive_; }
    [[nodiscard]] RigidTransform designWorldTransform(const AssemblyComponent& comp) const noexcept;
    [[nodiscard]] RigidTransform displayWorldTransform(const AssemblyComponent& comp) const noexcept;
    [[nodiscard]] RigidTransform parentDesignWorldTransform(const AssemblyComponent& comp) const noexcept;
    [[nodiscard]] bool isEffectivelySuppressed(const AssemblyComponent& comp) const noexcept;
    [[nodiscard]] bool isEffectivelyVisible(const AssemblyComponent& comp) const noexcept;
    // Compatibility alias for the display pose.
    [[nodiscard]] RigidTransform effectiveTransform(const AssemblyComponent& comp) const noexcept;
    [[nodiscard]] std::vector<ExplosionTraceSegment> computeExplosionTraceLines() const;
    [[nodiscard]] BoundingBox3D computeWorldBoundingBox() const;
    [[nodiscard]] const CoordinateSystem& referenceCsys() const noexcept { return referenceCsys_; }
    void setReferenceCsys(const CoordinateSystem& csys) noexcept { referenceCsys_ = csys; }
    bool recenterReferenceCsysToGeometry();

    // Includes hidden occurrences. Throws on failed exact checks so callers cannot report a false clearance.
    [[nodiscard]] std::vector<InterferencePair> runInterferenceCheck() const;
    [[nodiscard]] std::vector<InterferencePair> runInterferenceCheckWithClearance(double requiredClearanceMm) const;

    // Serialization
    [[nodiscard]] std::string serializeToJsonString() const;
    bool deserializeFromJsonString(const std::string& jsonText, std::string* errorOut = nullptr);
    using PrototypeMap = std::unordered_map<std::string, std::shared_ptr<PartDocument>>;
    [[nodiscard]] nlohmann::json serializeWithPrototypes(PrototypeMap& prototypes) const;
    bool deserializeWithPrototypes(const std::string& jsonText, const PrototypeMap& prototypes,
                                   std::string* errorOut = nullptr);

private:
    struct HistoryEntry {
        std::string label;
        std::string state;
        PrototypeMap prototypes;
    };
    [[nodiscard]] HistoryEntry snapshot(const std::string& label) const;
    bool restoreHistory(bool undo);
    AssemblySolveReport solveCandidate(const AssemblyMate& mate, AssemblyDocument& trial) const;
    std::vector<HistoryEntry> undo_, redo_;

    std::string name_ = "assembly1";
    SafeTag nextTag_ = 1000;
    std::vector<AssemblyComponent> components_;
    std::vector<AssemblyMate> mates_;
    bool explodedActive_ = false;
    SafeTag activeWorkCompTag_ = kNullTag;
    CoordinateSystem referenceCsys_ = CoordinateSystem::worldXY();
    std::vector<AssemblyArrangement> arrangements_;
    std::vector<WaveGeometryLink> waveLinks_;
};

// Built-in GB/ISO Standard Fasteners, Bearings, Pins, Keys, Circlips, Gears & Structural Profiles Reuse Library
enum class StandardPartKind {
    HexBolt_GB5783,         // 外六角螺栓 M3..M36
    SocketCapScrew_GB70,    // 内六角圆柱头螺钉 M3..M30
    HexNut_GB6170,          // I型六角螺母 M3..M36
    FlatWasher_GB97,        // 平垫圈 M3..M36
    CylindricalPin_GB119,   // 圆柱销 GB/T 119.1
    DeepGrooveBearing_GB276,// 深沟球轴承 (6000..6310 真实查表)
    InvoluteSpurGear,       // 标准渐开线直齿/斜齿圆柱齿轮 (含轴孔与 GB1096 键槽)
    CountersunkScrew_GB70_3,// 内六角沉头螺钉 GB/T 70.3
    SpringWasher_GB93,      // 标准型弹簧垫圈 GB/T 93
    FlatKey_GB1096,         // 普通平键 GB/T 1096
    RetainingRing_GB894,    // 轴用弹性挡圈(卡簧) GB/T 894
    StructuralProfileBeam,  // GB/T 706 角钢/槽钢/工字钢/方管/工业铝型材
};

struct StandardPartParams {
    StandardPartKind kind = StandardPartKind::HexBolt_GB5783;
    double nominalDiaMm = 8.0;  // M8
    double lengthMm = 30.0;     // Bolt/Pin/Key/Beam length
    // Bearing code or dims
    double innerBoreMm = 20.0;
    double outerDiaMm = 47.0;
    double widthMm = 14.0;
    // Gear params
    double gearModuleMm = 2.0;
    int gearTeeth = 24;
    double pressureAngleDeg = 20.0;
    double gearFaceWidthMm = 15.0;
    double gearShaftBoreMm = 12.0;
    // Extended v3.0 Standard Table Lookup Fields
    std::string standardCode;   // e.g. "M8", "6204", "4040铝型材", "L50x5"
    double helixAngleDeg = 0.0; // Non-zero => Helical Gear
    bool includeKeyway = true;  // Cuts GB/T 1096 hub keyway on gear bore
};

class ReuseLibrary {
public:
    static std::shared_ptr<PartDocument> generateStandardPart(const StandardPartParams& params);
};

} // namespace ugnx
