#pragma once

#include "ugnx/core/expression.h"
#include "ugnx/core/layer_manager.h"
#include "ugnx/core/material.h"
#include "ugnx/core/types.h"
#include "ugnx/core/undo_journal.h"
#include "ugnx/drafting/pmi_gdt.h"
#include "ugnx/kernel/brep_body.h"
#include "ugnx/kernel/modeling_ops.h"
#include "ugnx/kernel/sheet_metal_ops.h"
#include "ugnx/kernel/tessellator.h"
#include "ugnx/sketch/sketch_entities.h"
#include <memory>
#include <nlohmann/json_fwd.hpp>
#include <string>
#include <unordered_map>
#include <vector>

namespace ugnx {

enum class MaterialSource { DefaultAssumed, SupplierDeclared, UserConfirmed };

// Mirrors NX LIBCMOD FEATURE_RECORD (FREC) taxonomy from nx-research/09-pipelines/feature-record-layer.md
enum class FeatureKind {
    DatumCsys,
    DatumPlane,
    DatumAxis,
    Sketch,
    Block,
    Cylinder,
    Cone,
    Sphere,
    Torus,
    Extrude,
    Revolve,
    Sweep,
    Tube,
    Loft,
    Hole,
    HelicalThread,
    EdgeBlend,
    Chamfer,
    Shell,
    Draft,
    Rib,
    Boolean,
    SplitBody,
    Pattern,
    Mirror,
    ScaleBody,
    // Synchronous Modeling (ADM)
    SyncDeleteFace,
    SyncPullFace,
    SyncMoveFace,
    SyncResizeCylinder,
    SyncResizeBlend,
    // 3D Curves & Shape Studio Surfaces
    Curve3D,
    SurfaceBuilder,
    TrimSheet,
    SewSheets,
    ThickenSheet,
    // Sheet Metal (SMD)
    SheetMetalPart,
    ContourFlange,
    // Imported B-Rep (STEP / IGES / BREP)
    ImportedBody,
    TransformBody,
    TextEmboss,
    ShaftGroove,
    MachinedSlot,
    TrimBody,
    DivideFace,
    FaceBlend,
    ExtractGeometry,
    FeatureGroup,
    // Stage 3 Extended ADM, Surface & Sheet Metal Features
    SyncReplaceFace,
    SyncRelation,
    SyncDriveDimension,
    SyncCopyPasteFace,
    SyncMirrorFace,
    SyncPatternFace,
    SyncResizeChamfer,
    SyncRadiateFace,
    SyncOptimizeBody,
    UntrimSheet,
    UnsewSheets,
    NurbsPoleEdit,
    ConvertSolidToSheetMetal,
};

struct FeatureRecord {
    SafeTag tag = kNullTag;
    int timestampOrder = 0; // Monotonic FR timestamp
    FeatureKind kind = FeatureKind::DatumCsys;
    std::string name;       // e.g. "基准坐标系 (0)", "草图 (1)", "拉伸 (2)"
    std::vector<SafeTag> parentTags;

    bool suppressed = false;
    std::string suppressExpression; // Expression-driven suppression (FREC_ask_suppress_exp!)

    // Generic structured JSON parameters + strongly-typed payloads where needed
    std::string paramsJson;
    std::vector<TopoRef> topoRefs; // Persistent face/edge references resolved on every regeneration!
    std::shared_ptr<Sketch> ownedSketch;
    std::shared_ptr<SheetMetalPartModel> ownedSheetMetal;
    BrepBody importedSourceBody;   // Retained for ImportedBody features

    // Cached evaluation output at this step
    bool upToDate = false;
    bool failed = false;
    std::string errorMessage;
    std::vector<SafeTag> producedBodyTags; // Body handles live after this feature
    std::string groupName;
};

struct SceneBodyObject {
    SafeTag bodyTag = kNullTag;
    SafeTag ownerFeatureTag = kNullTag;
    std::string name;
    bool isSheet = false;
    bool isCurve = false;
    BrepBody brep;
    RenderMesh mesh;
};

struct DatumObject {
    SafeTag featureTag = kNullTag;
    FeatureKind kind = FeatureKind::DatumCsys;
    std::string name;
    CoordinateSystem csys = CoordinateSystem::worldXY();
    double displayHalfSizeMm = 40.0;
};

// Complete Parametric Part Document (FREC DAG + Expressions + Layers + Materials + PMI + Undo)
class PartDocument {
public:
    PartDocument();
    explicit PartDocument(std::string partName, UnitSystem units = UnitSystem::MillimeterGramSecond);
    // Value copies are independent prototypes. Share a PartDocument pointer for an occurrence.
    PartDocument(const PartDocument& other);
    PartDocument& operator=(const PartDocument& other);
    PartDocument(PartDocument&&) = default;
    PartDocument& operator=(PartDocument&&) = default;

    [[nodiscard]] const std::string& partName() const noexcept { return partName_; }
    void setPartName(std::string name) { partName_ = std::move(name); }
    [[nodiscard]] const std::string& prototypeUuid() const noexcept { return prototypeUuid_; }
    void setPrototypeUuid(const std::string& uuid);
    void regeneratePrototypeUuid();
    [[nodiscard]] std::shared_ptr<PartDocument> cloneIndependentVariant() const;
    [[nodiscard]] const std::string& filePath() const noexcept { return filePath_; }
    void setFilePath(std::string path) { filePath_ = std::move(path); }

    ExpressionTable& expressions() noexcept { return expressions_; }
    [[nodiscard]] const ExpressionTable& expressions() const noexcept { return expressions_; }

    LayerManager& layers() noexcept { return layers_; }
    [[nodiscard]] const LayerManager& layers() const noexcept { return layers_; }
    [[nodiscard]] const CoordinateSystem& wcs() const noexcept { return wcs_; }
    void setWcs(const CoordinateSystem& csys) noexcept { wcs_ = csys; }
    [[nodiscard]] bool isWcsVisible() const noexcept { return wcsVisible_; }
    void setWcsVisible(bool visible) noexcept { wcsVisible_ = visible; }

    UndoJournalManager& undoManager() noexcept { return undo_; }
    [[nodiscard]] const UndoJournalManager& undoManager() const noexcept { return undo_; }

    [[nodiscard]] const std::string& materialId() const noexcept { return materialId_; }
    void setMaterialId(const std::string& matId) { materialId_ = matId; }
    [[nodiscard]] MaterialSource materialSource() const noexcept { return materialSource_; }
    void setMaterialSource(MaterialSource source) noexcept { materialSource_ = source; }
    [[nodiscard]] const EngineeringMaterial& material() const { return MaterialLibrary::findById(materialId_); }

    // Feature Tree (FREC) Management
    SafeTag allocateTag() noexcept { return nextTag_++; }
    SafeTag addFeature(FeatureRecord rec, bool regenerateNow = true);
    Result<SafeTag> addFeatureAtomic(FeatureRecord rec);
    ErrorCode updateFeatureAtomic(SafeTag featureTag, const std::string& newParamsJson,
                                  std::string* errorOut = nullptr);
    bool updateFeature(
        SafeTag featureTag,
        const std::string& newParamsJson,
        const std::vector<TopoRef>& newTopoRefs,
        bool regenerateNow = true);
    bool deleteFeature(SafeTag featureTag, bool regenerateNow = true);
    bool setFeatureSuppressed(SafeTag featureTag, bool suppressed, bool regenerateNow = true);
    bool reorderFeature(SafeTag featureTag, int newIndex, bool regenerateNow = true);
    bool removeParameters(const std::vector<SafeTag>& targetBodyTags = {});
    void setFeaturesGroup(const std::vector<SafeTag>& featureTags, const std::string& groupName);
    bool setFeatureSuppressExpression(SafeTag featureTag, const std::string& exprFormula, bool regenerateNow = true);

    // Rollback Bar (FREC History Time Travel!)
    // rollbackIndex == -1 or >= features.size()-1 means at end of history; otherwise rolls model to feature[rollbackIndex]
    void setRollbackIndex(int index, bool regenerateNow = true);
    [[nodiscard]] int rollbackIndex() const noexcept { return rollbackIndex_; }

    // Full Parametric Regeneration from Datum(0) through rollbackIndex
    ErrorCode regenerateAll(std::string* errorSummaryOut = nullptr);

    [[nodiscard]] FeatureRecord* findFeature(SafeTag tag);
    [[nodiscard]] const FeatureRecord* findFeature(SafeTag tag) const;
    [[nodiscard]] const std::vector<FeatureRecord>& features() const noexcept { return features_; }

    // Live Evaluated Scene Bodies, Datums, Sketches & 3D PMI
    [[nodiscard]] const std::vector<SceneBodyObject>& activeBodies() const noexcept { return activeBodies_; }
    [[nodiscard]] std::vector<SceneBodyObject>& activeBodiesMut() noexcept { return activeBodies_; }
    [[nodiscard]] const SceneBodyObject* findBody(SafeTag bodyTag) const;
    [[nodiscard]] SceneBodyObject* findBodyMut(SafeTag bodyTag);
    [[nodiscard]] const SceneBodyObject* primarySolidBody() const;
    [[nodiscard]] const std::vector<DatumObject>& activeDatums() const noexcept { return activeDatums_; }
    [[nodiscard]] BoundingBox3D computeGeometryBounds() const;
    [[nodiscard]] std::optional<Vec3> computeGeometryCenter() const;
    bool recenterDefaultDatumCsysToGeometry(bool onlyIfUntouchedOrigin = false);
    bool setPrimaryDatumCsysFrame(const CoordinateSystem& csys);

    // 3D PMI Annotations
    std::vector<PmiAnnotation3D>& pmiAnnotations() noexcept { return pmiAnnotations_; }
    [[nodiscard]] const std::vector<PmiAnnotation3D>& pmiAnnotations() const noexcept { return pmiAnnotations_; }

    // Native .ugnx Serialization (Full Parametric History + Expressions + Sketches + Imported BREPs + PMI)
    [[nodiscard]] std::string serializeToJsonString(bool embedHeavyBrepStrings = true, bool legacy = false) const;
    [[nodiscard]] std::string serializeForUndoMark() const { return serializeToJsonString(false); }
    bool deserializeFromJsonString(const std::string& jsonText, std::string* errorOut = nullptr);
    bool saveToUgnxFile(const std::string& path, std::string* errorOut = nullptr);
    bool loadFromUgnxFile(const std::string& path, std::string* errorOut = nullptr);

    // Undo Snapshot convenience
    void pushUndoMark(const std::string& operationName, UndoVisibility vis = UndoVisibility::VisibleToUser);
    bool performUndo();
    bool performRedo();

    void resetNewPart(const std::string& name, bool createDefaultDatumCsys = true);

private:
    struct BodyUse;
    PartDocument detachedHistory() const;
    void commitRegeneratedState(PartDocument&& candidate);
    bool restoreHistory(bool redo);
    ErrorCode regenerateWithBodyUses(std::string* errorSummaryOut, std::vector<BodyUse>* uses);
    std::string prototypeUuid_;
    std::string partName_ = "model1";
    std::string filePath_;
    SafeTag nextTag_ = 100;
    std::string materialId_ = "steel_45";
    MaterialSource materialSource_ = MaterialSource::DefaultAssumed;

    ExpressionTable expressions_;
    LayerManager layers_;
    CoordinateSystem wcs_ = CoordinateSystem::worldXY();
    bool wcsVisible_ = false;
    UndoJournalManager undo_;

    std::vector<FeatureRecord> features_;
    int rollbackIndex_ = -1;

    struct CachedMesh {
        std::uint64_t pristineRevision = 0;
        std::vector<RenderMesh> idleMeshes; // One movable buffer set per editable scene occurrence.
    };
    std::unordered_map<std::uint64_t, CachedMesh> meshCache_;
    std::vector<SceneBodyObject> activeBodies_;
    std::vector<DatumObject> activeDatums_;
    std::vector<PmiAnnotation3D> pmiAnnotations_;
};

} // namespace ugnx
