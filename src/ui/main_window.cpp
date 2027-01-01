#include "ugnx/ui/about_dialog.h"
#include "ugnx/ui/brand_art.h"
#include "ugnx/core/brand_identity.h"
#include "ugnx/ui/measure_controller.h"
#include <QFutureWatcher>
#include <QtConcurrent/QtConcurrentRun>
#include <QEventLoop>
#include <QProgressBar>
#include <atomic>
#include <span>
#include <thread>
#include <mutex>
#include "ugnx/ui/main_window.h"

#include "ugnx/core/standards_db.h"
#include "ugnx/feature/sketch_placement.h"
#include "ugnx/kernel/analysis_ops.h"
#include "ugnx/kernel/cad_exchange.h"
#include "ugnx/kernel/creo_bridge.h"
#include "ugnx/kernel/curve_surface_ops.h"
#include "ugnx/kernel/modeling_ops.h"
#include "ugnx/kernel/sheet_metal_ops.h"
#include "ugnx/kernel/sync_ops.h"
#include "ugnx/sketch/sketch_solver.h"
#include "ugnx/ui/command_finder.h"
#include "ugnx/ui/ribbon_bar.h"
#include "ugnx/ui/ui_design_tokens.h"
#include "ugnx/ui/vector_icons.h"

#include <IGESCAFControl_Writer.hxx>
#include <TDataStd_Name.hxx>
#include <TDocStd_Document.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>

#include <BRep_Builder.hxx>
#include <TopoDS_Compound.hxx>
#include <QApplication>
#include <QCheckBox>
#include <QCloseEvent>
#include <QColorDialog>
#include <QClipboard>
#include <QShortcut>
#include <QTextEdit>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDragEnterEvent>
#include <QDropEvent>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QInputDialog>
#include <QLocale>
#include <QMenu>
#include <QMessageBox>
#include <QMimeData>
#include <QPainter>
#include <QPainterPath>
#include <QPlainTextEdit>
#include <QScrollArea>
#include <QScrollBar>
#include <QScopeGuard>
#include <QAction>
#include <QSaveFile>
#include <QSettings>
#include <QTextStream>
#include <QUuid>
#include <QSignalBlocker>
#include <QTemporaryDir>
#include <QSpinBox>
#include <QSplitter>
#include <QStatusBar>
#include <QStyle>
#include <QTimer>
#include <QVariantAnimation>
#include <QToolBar>
#include <QToolButton>
#include <QUrl>
#include <QVBoxLayout>

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <map>
#include <numbers>
#include <optional>
#include <set>
#include <utility>

#ifdef _WIN32
#include <windows.h>
#endif

namespace ugnx {
std::pair<std::vector<StepExportPrototype>, std::vector<StepExportOccurrence>> buildStepHierarchy(
    const std::vector<std::shared_ptr<AssemblyDocument>>& assemblies,
    const std::vector<std::shared_ptr<PartDocument>>& parts, std::string& rootName);
}

namespace ugnx::ui {


struct CadImportJob {
    QString path;
    std::optional<CreoFolderScanResult> folderScan;
    std::vector<std::string> creoWarnings;
    bool creo = false;
    std::mutex stageMutex;
    std::string customStage;

    void setCustomStage(const std::string& text) {
        std::lock_guard lock(stageMutex);
        customStage = text;
    }

    QString format() const {
        return creo ? QStringLiteral("CREO")
                    : QString::fromStdString(effectiveCadExtensionLower(path.toStdString())).toUpper();
    }
    bool importIntoPart = false;
    bool hadPriorBodies = false;
    UnitSystem units{};
    std::weak_ptr<PartDocument> target;
    std::string tabId, baseline;
    std::atomic<bool> cancelFlag{false}, done{false};
    std::atomic<int> stage{0}, faces{0}, meshedFaces{0};
    QElapsedTimer elapsed;
    std::thread worker;
    std::shared_ptr<PartDocument> part;
    std::shared_ptr<AssemblyDocument> assembly;
    int bodyCount = 0;
    std::string error;

    ~CadImportJob() {
        if (worker.joinable()) worker.join();
    }

    bool scanProject();
    void prepare();
};

namespace {
using json = nlohmann::json;

constexpr int kFeaturePriority = 100;
constexpr int kComponentPriority = 101;
constexpr int kRoleFeatureTag = Qt::UserRole;
constexpr int kRoleBodyTag    = Qt::UserRole + 1;
constexpr int kRoleNodeKind   = Qt::UserRole + 2;
constexpr auto kKernelStatusText = "几何内核：OpenCASCADE Technology 8.0.2（LGPL-2.1）· 建模精度 0.001 mm";

// Remember the glyph so shell buttons and menu actions can follow both themes.
template<class Control>
void setShellIcon(Control* control, CadIconId icon, bool dark) {
    control->setProperty("shellIcon", static_cast<int>(icon));
    control->setIcon(VectorIcons::icon(icon, dark));
}

QHBoxLayout* compactRow(QWidget* parent) {
    auto* layout = new QHBoxLayout(parent);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(ds::space::xxs);
    return layout;
}

bool mutatesPartDuringImport(const QString& id) {
    for (const auto* prefix:{"UG_MODELING_","UG_SKETCH_","UG_SURF_","UG_SMD_","UG_ADM_","UG_DATUM_","UG_CURVE_","UG_PMI_","UG_EDIT_","UG_REUSE_"})
        if (id.startsWith(prefix)) return true;
    return id=="UG_TOOLS_REPEAT_LAST_COMMAND" || id=="UG_WCS_SAVE_CSYS";
}

bool editsDocument(const QString& id) {
    // These commands mark successful changes themselves. A missing sheet-metal
    // source or a cancelled file dialog must leave the source tab clean.
    if (id.startsWith("UG_SMD_") || id.startsWith("UG_DRAFT_EXPORT_") || id == "UG_ASSY_INTERFERENCE" ||
        id == "UG_ASSY_NEW_SUBASSEMBLY" || id == "UG_ASSY_SHOW_DOF") return false;
    for (auto prefix : {"UG_FILE_EXPORT_", "UG_VIEW_", "UG_INFO_", "UG_HELP_", "UG_ANALYZE_", "UG_UI_",
                        "UG_FILE_SAVE", "UG_FILE_OPEN", "UG_FILE_CREO_", "UG_DEMO_", "UG_PREFERENCES_"})
        if (id.startsWith(prefix)) return false;
    return id != "UG_WCS_DISPLAY" && id != "UG_TOOLS_MATERIAL" && id != "UG_EDIT_OBJECT_DISPLAY" && id != "UG_EDIT_UNDO" &&
           id != "UG_EDIT_REDO" && !id.startsWith("UG_REUSE_");
}

class AssemblyMaterialDelegate final : public QStyledItemDelegate {
public:
    AssemblyMaterialDelegate(QWidget* parent, const ThemeMode& mode)
        : QStyledItemDelegate(parent), mode_(mode) {}
protected:
    void initStyleOption(QStyleOptionViewItem* option, const QModelIndex& index) const override {
        QStyledItemDelegate::initStyleOption(option, index);
        option->textElideMode = Qt::ElideRight;
        using Status = NavigatorItemDelegate::Status;
        CadIconId glyph;
        switch (static_cast<Status>(index.data(NavigatorItemDelegate::StatusRole).toInt())) {
        case Status::Fixed: glyph = CadIconId::UiOrthoLock; break;
        case Status::WorkPart: glyph = CadIconId::UiDocPart; break;
        case Status::Hidden: glyph = CadIconId::UiEyeOff; break;
        case Status::Suppressed: glyph = CadIconId::UiStatusSuppressed; break;
        default: return;
        }
        option->features |= QStyleOptionViewItem::HasDecoration;
        option->decorationPosition = QStyleOptionViewItem::Right;
        option->decorationSize = {11, 11};
        option->icon = VectorIcons::icon(glyph, mode_ == ThemeMode::HorizonDark);
    }
private:
    const ThemeMode& mode_;
};

class GatewayHeroCard final : public QFrame {
public:
    GatewayHeroCard(const ThemeMode& mode, QWidget* parent) : QFrame(parent), mode_(mode) {
        setObjectName("GatewayHeroCard");
        setFixedHeight(84);
    }

protected:
    void paintEvent(QPaintEvent* event) override {
        QFrame::paintEvent(event);
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing);
        QPainterPath clip;
        clip.addRoundedRect(QRectF(rect()).adjusted(1, 1, -1, -1), 11, 11);
        painter.setClipPath(clip);
        const qreal left = width() * 0.6;
        painter.setClipRect(QRectF(left, 0, width() - left, height()), Qt::IntersectClip);
        QColor ink = ds::palette(mode_).focusRing;
        ink.setAlpha(18);
        painter.setPen(QPen(ink, 1));
        for (int i = 0; i < 3; ++i) {
            const qreal x = left + i * (width() - left) / 3.0;
            painter.drawLine(QPointF(x, 0), QPointF(x + 2 * height(), height()));
            painter.drawLine(QPointF(x, height()), QPointF(x + 2 * height(), 0));
        }
    }

private:
    const ThemeMode& mode_;
};

class GatewayCard final : public QFrame {
public:
    GatewayCard(CadIconId glyph, const QString& title, const QString& description, const QStringList& tags,
                ThemeMode mode, std::function<void()> onClick, QWidget* parent)
        : QFrame(parent), glyph_(glyph), onClick_(std::move(onClick)) {
        setObjectName("GatewayCard");
        setAccessibleName(title);
        setFocusPolicy(Qt::StrongFocus);
        setCursor(Qt::PointingHandCursor);
        setAttribute(Qt::WA_Hover);
        setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
        const bool showcase = !tags.isEmpty();
        setFixedHeight(120);
        auto* layout = new QVBoxLayout(this);
        layout->setContentsMargins(16, showcase ? 8 : 16, 16, showcase ? 8 : 16);
        layout->setSpacing(4);
        image_ = new QLabel(this);
        image_->setObjectName(showcase ? "ShowcaseArt" : "TemplateArt");
        image_->setFixedHeight(48);
        image_->setAlignment(showcase ? Qt::AlignCenter : Qt::AlignLeft | Qt::AlignVCenter);
        setThemeMode(mode);
        layout->addWidget(image_);
        auto* name = new ElidedLabel(title, this);
        name->setObjectName("GatewayCardTitle");
        name->setFont(ds::uiFont(11, QFont::DemiBold));
        layout->addWidget(name);
        if (showcase) {
            auto* chips = new QHBoxLayout();
            chips->setSpacing(4);
            for (const auto& tag : tags) {
                auto* chip = new QLabel(tag, this);
                chip->setObjectName("ShowcaseTag");
                chip->setFont(ds::uiFont(ds::type::caption));
                chips->addWidget(chip);
            }
            chips->addStretch();
            layout->addLayout(chips);
        } else {
            auto* sub = new ElidedLabel(description, this);
            sub->setFont(ds::uiFont(8.5));
            sub->setObjectName("GatewayCaption");
            layout->addWidget(sub);
        }
        for (auto* child : findChildren<QWidget*>()) child->setAttribute(Qt::WA_TransparentForMouseEvents);
    }
    void setThemeMode(ThemeMode mode) {
        image_->setPixmap(VectorIcons::pixmap(glyph_, 48, devicePixelRatioF(), mode == ThemeMode::HorizonDark));
    }
protected:
    void mousePressEvent(QMouseEvent* event) override {
        if (event->button() == Qt::LeftButton) {
            pressed_ = true;
            event->accept();
        } else QFrame::mousePressEvent(event);
    }
    void mouseReleaseEvent(QMouseEvent* event) override {
        if (event->button() == Qt::LeftButton && std::exchange(pressed_, false) && rect().contains(event->position().toPoint())) {
            event->accept();
            onClick_();
        } else QFrame::mouseReleaseEvent(event);
    }
    void keyPressEvent(QKeyEvent* event) override {
        if (event->key() == Qt::Key_Space || event->key() == Qt::Key_Return || event->key() == Qt::Key_Enter) {
            event->accept();
            if (!event->isAutoRepeat()) onClick_();
        } else QFrame::keyPressEvent(event);
    }
private:
    CadIconId glyph_;
    QLabel* image_ = nullptr;
    bool pressed_ = false;
    std::function<void()> onClick_;
};

json vec3Arr(const Vec3& v) { return json::array({v.x, v.y, v.z}); }
json vec2Arr(const Vec2& v) { return json::array({v.x, v.y}); }

Vec3 jsonVec3(const json& j, const Vec3& def = {0.0, 0.0, 0.0}) {
    if (!j.is_array() || j.size() < 3) return def;
    return {j[0].get<double>(), j[1].get<double>(), j[2].get<double>()};
}

json csysJson(const CoordinateSystem& c) {
    return {
        {"origin", vec3Arr(c.origin)},
        {"xAxis", vec3Arr(c.xAxis)},
        {"yAxis", vec3Arr(c.yAxis)},
        {"zAxis", vec3Arr(c.zAxis)},
    };
}

CoordinateSystem makeOrthonormalCsysFromOriginAndZ(const Vec3& origin, const Vec3& zRaw, const Vec3& xHintRaw = {1.0, 0.0, 0.0}) {
    const Vec3 z = zRaw.normalized();
    Vec3 xProj = xHintRaw - z * xHintRaw.dot(z);
    if (xProj.lengthSq() < 1e-10) {
        const Vec3 alt = (std::abs(z.z) < 0.85) ? Vec3{0.0, 0.0, 1.0} : Vec3{1.0, 0.0, 0.0};
        xProj = alt - z * alt.dot(z);
    }
    const Vec3 x = xProj.normalized();
    const Vec3 y = z.cross(x).normalized();
    return CoordinateSystem{origin, x, y, z};
}

Vec3 projectPointOntoPlane(const Vec3& pt, const Vec3& planeOrigin, const Vec3& planeNormal) {
    const Vec3 n = planeNormal.normalized();
    return pt - n * (pt - planeOrigin).dot(n);
}

QString parameterText(const json& params, const char* key, const QString& fallback) {
    const auto it = params.find(key);
    if (it == params.end()) return fallback;
    if (it->is_string()) return QString::fromStdString(it->get<std::string>());
    if (it->is_number()) return QString::fromStdString(it->dump());
    return fallback;
}

PartDocument isolatedModelingHistory(const PartDocument& doc) {
    PartDocument history = doc;
    history.undoManager().clear();
    for (const auto& f : doc.features()) {
        if (!f.ownedSketch && !f.ownedSheetMetal) continue;
        auto* copy = history.findFeature(f.tag);
        if (f.ownedSketch) copy->ownedSketch = std::make_shared<Sketch>(*f.ownedSketch);
        if (f.ownedSheetMetal) copy->ownedSheetMetal = std::make_shared<SheetMetalPartModel>(*f.ownedSheetMetal);
    }
    return history;
}

std::optional<FeatureKind> modelingPanelKind(const QString& command) {
    static const std::map<QString, FeatureKind> kinds{
        {"UG_MODELING_EXTRUDED_FEATURE", FeatureKind::Extrude},
        {"UG_MODELING_REVOLVED_FEATURE", FeatureKind::Revolve},
        {"UG_MODELING_HOLLOW_FEATURE", FeatureKind::Shell},
        {"UG_MODELING_MIRROR_FEATURE", FeatureKind::Mirror},
        {"UG_MODELING_PATTERN_LINEAR", FeatureKind::Pattern},
        {"UG_MODELING_PATTERN_CIRCULAR", FeatureKind::Pattern},
        {"UG_MODELING_PATTERN_ALONG_CURVE", FeatureKind::Pattern},
        {"UG_MODELING_TEXT_EMBOSS", FeatureKind::TextEmboss},
        {"UG_MODELING_GROOVE", FeatureKind::ShaftGroove},
        {"UG_MODELING_SLOT", FeatureKind::MachinedSlot},
        {"UG_MODELING_TRIM_BODY", FeatureKind::TrimBody},
        {"UG_MODELING_DIVIDE_FACE", FeatureKind::DivideFace},
        {"UG_MODELING_FACE_BLEND", FeatureKind::FaceBlend},
        {"UG_MODELING_SCALE_BODY", FeatureKind::ScaleBody},
        {"UG_MODELING_EXTRACT_GEOMETRY", FeatureKind::ExtractGeometry},
        {"UG_ADM_REPLACE_FACE", FeatureKind::SyncReplaceFace},
        {"UG_ADM_MAKE_COPLANAR", FeatureKind::SyncRelation},
        {"UG_ADM_MAKE_COAXIAL", FeatureKind::SyncRelation},
        {"UG_ADM_RELATION_OTHER", FeatureKind::SyncRelation},
        {"UG_ADM_LINEAR_DIM", FeatureKind::SyncDriveDimension},
        {"UG_ADM_ANGULAR_DIM", FeatureKind::SyncDriveDimension},
        {"UG_ADM_RADIAL_DIM", FeatureKind::SyncDriveDimension},
        {"UG_ADM_COPY_PASTE_FACE", FeatureKind::SyncCopyPasteFace},
        {"UG_ADM_MIRROR_FACE", FeatureKind::SyncMirrorFace},
        {"UG_ADM_PATTERN_FACE", FeatureKind::SyncPatternFace},
        {"UG_ADM_RESIZE_CHAMFER", FeatureKind::SyncResizeChamfer},
        {"UG_ADM_RADIATE_FACE", FeatureKind::SyncRadiateFace},
        {"UG_ADM_OPTIMIZE_FACE", FeatureKind::SyncOptimizeBody},
        {"UG_CURVE_LINE_ARC", FeatureKind::Curve3D},
        {"UG_CURVE_PROJECT", FeatureKind::Curve3D},
        {"UG_CURVE_COMBINED_PROJ", FeatureKind::Curve3D},
        {"UG_CURVE_WRAP_UNWRAP", FeatureKind::Curve3D},
        {"UG_CURVE_LAW", FeatureKind::Curve3D},
        {"UG_CURVE_COMPOSITE", FeatureKind::Curve3D},
        {"UG_SURF_BOUNDED_PLANE", FeatureKind::SurfaceBuilder},
        {"UG_SURF_THROUGH_CURVE_MESH", FeatureKind::SurfaceBuilder},
        {"UG_SURF_EXTEND", FeatureKind::SurfaceBuilder},
        {"UG_SURF_UNTRIM", FeatureKind::UntrimSheet},
        {"UG_SURF_UNSEW", FeatureKind::UnsewSheets},
        {"UG_SURF_BRIDGE", FeatureKind::SurfaceBuilder},
        {"UG_SURF_SWEPT_GUIDES", FeatureKind::SurfaceBuilder},
        {"UG_SURF_POLE_EDIT", FeatureKind::NurbsPoleEdit},
        {"UG_SMD_CONVERT_SOLID", FeatureKind::ConvertSolidToSheetMetal},
        {"UG_ADM_MOVE_FACE", FeatureKind::SyncMoveFace},
        {"UG_SURF_TRIM", FeatureKind::TrimSheet},
    };
    auto it = kinds.find(command);
    if (it == kinds.end()) return {};
    return it->second;
}

bool patternable(FeatureKind kind) {
    switch (kind) {
    case FeatureKind::Hole: case FeatureKind::Extrude: case FeatureKind::Revolve:
    case FeatureKind::Rib: case FeatureKind::ShaftGroove: case FeatureKind::MachinedSlot:
    case FeatureKind::TextEmboss: case FeatureKind::Block: case FeatureKind::Cylinder: return true;
    default: return false;
    }
}

QComboBox* featureSelector(BlockUiDialogPanel* panel, QVBoxLayout* group, const QString& key,
                          const QString& label, const PartDocument& doc, SafeTag selected,
                          bool patterns, SafeTag before = kNullTag, const QString& placeholder = {}) {
    QStringList names;
    std::vector<SafeTag> tags;
    for (const auto& f : doc.features()) {
        if (f.tag == before || (doc.rollbackIndex() >= 0 && f.timestampOrder > doc.rollbackIndex())) break;
        if (patterns ? !patternable(f.kind) : !f.ownedSketch) continue;
        if (patterns && (f.failed || f.suppressed || (!f.suppressExpression.empty() &&
            doc.expressions().evaluateFormula(f.suppressExpression).value.value_or(0) > 0.5))) continue;
        tags.push_back(f.tag);
        names << QString("%1 [#%2]").arg(QString::fromStdString(f.name)).arg(f.tag);
    }
    if (names.empty() && !placeholder.isEmpty()) names << placeholder;
    const auto it = std::find(tags.begin(), tags.end(), selected);
    int index = static_cast<int>(it == tags.end() ? tags.size() : it - tags.begin());
    auto* combo = panel->addEnumCombo(group, key, label, names, index);
    combo->setObjectName(key);
    for (int i = 0; i < static_cast<int>(tags.size()); ++i)
        combo->setItemData(i, QVariant::fromValue<qulonglong>(tags[i]));
    return combo;
}

SafeTag selectedFeature(const BlockUiDialogPanel* panel, const QString& key) {
    auto* combo = panel->findChild<QComboBox*>(key);
    return combo ? combo->currentData().toULongLong() : kNullTag;
}

void addParent(FeatureRecord& feature, SafeTag tag) {
    if (tag && std::find(feature.parentTags.begin(), feature.parentTags.end(), tag) == feature.parentTags.end())
        feature.parentTags.push_back(tag);
}

bool isSketchPlacement(const QString& command) {
    return command == "UG_SKETCH_CREATE" || command == "UG_SKETCH_REATTACH";
}

bool sameRefIdentity(const TopoRef& a, const TopoRef& b) {
    return a.bodyFeatureTag == b.bodyFeatureTag &&
           a.sceneBodyTag == b.sceneBodyTag &&
           a.componentInstanceTag == b.componentInstanceTag &&
           a.kind == b.kind &&
           a.transientIndex == b.transientIndex;
}

bool selectNavigatorRow(QTreeWidget* tree, SafeTag tag, QTabWidget* revealIn = nullptr) {
    if (!tree || tag == kNullTag) return false;
    for (QTreeWidgetItemIterator it(tree); *it; ++it) {
        auto* item = *it;
        if (item->data(0, Qt::UserRole).toULongLong() != tag) continue;
        for (auto* parent = item->parent(); parent; parent = parent->parent())
            parent->setExpanded(true);
        if (revealIn && revealIn->currentWidget() != tree->parentWidget())
            revealIn->setCurrentWidget(tree->parentWidget());

        // Keep the precise viewport pick while highlighting its owner in the tree.
        const QSignalBlocker blocker(tree);
        tree->clearSelection();
        tree->setCurrentItem(item);
        item->setSelected(true);
        tree->scrollToItem(item, QAbstractItemView::PositionAtCenter);
        return true;
    }
    return false;
}

// Per-window transient state for non-modal Assembly/PMI/Section/DatumCsys interactions
struct WindowTransientState {
    std::map<SafeTag, RigidTransform> savedAssyTransforms;
    SafeTag moveTarget = kNullTag;
    RigidTransform dragStartLocal;
    SafeTag previewPmiTag = kNullTag;
    bool priorSectionEnabled = false;
    Vec3 priorSectionOrigin{};
    CoordinateSystem priorSectionPlane = CoordinateSystem::worldZX();
    CoordinateSystem csysBaseFrame = CoordinateSystem::worldXY();
    RigidTransform csysAxisAdjust = RigidTransform::identity();
    std::optional<bool> priorSketchDatumVisibility;
    bool csysSyncingGuard = false;
    bool csysPriorWcsVisible = false;
    CoordinateSystem csysPriorWcsFrame = CoordinateSystem::worldXY();
    QPushButton* returnToAssyNavBtn = nullptr;
    QPushButton* enterWorkPartNavBtn = nullptr;
};

std::map<const MainWindow*, WindowTransientState>& transientStateMap() {
    static std::map<const MainWindow*, WindowTransientState> sMap;
    return sMap;
}

WindowTransientState& winState(const MainWindow* w) {
    return transientStateMap()[w];
}

const SceneBodyObject* referencedBody(const PartDocument& part, const TopoRef& ref) {
    if (ref.sceneBodyTag) return part.findBody(ref.sceneBodyTag);
    if (!ref.bodyFeatureTag) return nullptr;
    for (const auto& b : part.activeBodies()) if (b.ownerFeatureTag == ref.bodyFeatureTag) return &b;
    return part.findBody(ref.bodyFeatureTag);
}

// Resolve against the live document without editing it. Preview and commit use
// the same inputs, and replay stores expressions alongside persistent picks.
struct SketchPlacementInput {
    json params = json::object();
    std::vector<TopoRef> refs;
    Result<SketchPlaneAttachment> result;
    QString summary;
};

SketchPlacementInput sketchPlacementFromPanel(const BlockUiDialogPanel* panel, const PartDocument& doc) {
    SketchPlacementInput input;
    auto& p = input.params;
    auto& refs = input.refs;
    const bool create = panel->activeCommandId() == "UG_SKETCH_CREATE";
    const bool path = create && panel->enumIndex("sketchType") == 1;
    const int mode = panel->enumIndex(create ? "planeMethod" : "planePreset");
    if (path) {
        refs = panel->collectorRefs("pathEdge");
        p["pathPercent"] = panel->textValue("pathPercent").toStdString();
        input.summary = "路径法向平面";
    } else {
        const auto selected = panel->collectorRefs(create ? "hostPlane" : "hostFace");
        if ((create && mode == 0 && !selected.empty()) || (!create && mode == 3)) {
            refs = selected;
            input.summary = "已选择基准平面";
        } else {
            SafeTag baseTag = kNullTag;
            CoordinateSystem base;
            if (create) {
                for (const auto& d : doc.activeDatums()) if (d.kind == FeatureKind::DatumCsys) {
                    baseTag = d.featureTag;
                    base = d.csys;
                    break;
                }
            }
            const int index = create ? std::max(0, mode - 1) : mode;
            refs.push_back(datumPlaneRef(doc, baseTag, principalPlane(base, index)));
            input.summary = create && !mode ? "默认 XC-YC 基准平面，可点选实体平面或基准面" :
                index == 0 ? "XC-YC 基准平面" : index == 1 ? "YC-ZC 基准平面" : "XC-ZC 基准平面";
        }
    }
    if (!refs.empty()) {
        p["flipNormal"] = panel->boolValue(path ? "pathFlipNormal" : "flipNormal");
        p["flipRefAxis"] = panel->boolValue("flipRefAxis");
        p["vertical"] = panel->enumIndex("refAxisMode") == 1;
        const auto direction = panel->collectorRefs("refDirection");
        for (size_t i = 0; i < direction.size(); ++i) {
            p[i ? "directionEndRef" : "directionRef"] = refs.size();
            if (direction[i].isDirectionPoint())
                p[i ? "directionEndSnap" : "directionStartSnap"] = direction[i].pointSnap;
            refs.push_back(direction[i]);
        }
        if (create) {
            for (auto key : {"inPlaneAngleDeg", "originOffsetU", "originOffsetV"})
                p[key] = panel->textValue(key).toStdString();
            const auto origin = panel->collectorRefs("originRef");
            if (panel->enumIndex("originMode") == 1 && !origin.empty()) {
                p["originRef"] = refs.size();
                refs.push_back(origin.front());
            }
        }
    }
    for (auto& ref : refs) {
        if (const auto* body = referencedBody(doc, ref)) {
            ref.bodyFeatureTag = body->ownerFeatureTag;
            ref.sceneBodyTag = body->bodyTag;
        }
    }
    // Store snap intent so a moved/resized edge carries its origin with it.
    if (p.contains("originRef") && refs.back().kind == SubshapeKind::Edge && refs.back().hasExactPickPoint) {
        const auto& ref = refs.back();
        if (const auto* body = referencedBody(doc, ref)) {
            const int i = body->brep.resolveEdgeRef(ref);
            if (i > 0 && i <= body->brep.edgeCount()) {
                const auto edge = body->brep.inspectEdge(i);
                auto at = [&](const Vec3& point) { return (point - ref.exactPickPoint).lengthSq() < 1e-12; };
                if (at(edge.startPt)) p["originSnap"] = "start";
                else if (at(edge.endPt)) p["originSnap"] = "end";
                else if (at(edge.midPt)) p["originSnap"] = "mid";
                else if ((edge.kind == AnalyticCurveKind::Circle || edge.kind == AnalyticCurveKind::Ellipse) &&
                         at(edge.centerPt)) p["originSnap"] = "center";
            }
        }
    }
    std::string directionSummary;
    input.result = evaluateSketchPlacement(doc, p, refs, &directionSummary);
    if (input.result.ok() && input.result.value->attachedToFace) input.summary = "已选择实体平面";
    if (!directionSummary.empty()) input.summary += " · " + QString::fromStdString(directionSummary);
    if (!create) {
        const auto* sketch = doc.findFeature(selectedFeature(panel, "sketchIdx"));
        if (!sketch || !sketch->ownedSketch)
            input.result = Result<SketchPlaneAttachment>::failure(ErrorCode::InvalidInput, "请选择已有草图");
        else for (const auto& ref : refs) {
            if (!ref.bodyFeatureTag) continue;
            const auto* parent = doc.findFeature(ref.bodyFeatureTag);
            if (!parent || parent->timestampOrder >= sketch->timestampOrder) {
                input.result = Result<SketchPlaneAttachment>::failure(ErrorCode::InvalidInput, "支承面和方向参考必须来自草图之前的特征");
                break;
            }
        }
    }
    return input;
}

struct AnalysisTarget {
    SceneBodyObject* body = nullptr;
    RigidTransform worldXf;
    SafeTag occurrence = kNullTag;
};

// Keep the mutable mesh and the B-rep on the same scene object, even when
// different prototypes have identical local body tags.
AnalysisTarget analysisTarget(PartDocument& part, AssemblyDocument& assembly, const TopoRef& ref,
                              bool assemblyMode, bool allowPrimary = false) {
    PartDocument* source = &part;
    AnalysisTarget result;
    if (ref.componentInstanceTag) {
        auto* c = assembly.findComponent(ref.componentInstanceTag);
        if (!c || !c->part || c->isSubAssemblyNode || assembly.isEffectivelySuppressed(*c)) return {};
        source = c->part.get();
        result.occurrence = c->instanceTag;
        result.worldXf = assembly.designWorldTransform(*c);
    } else if (assemblyMode) return {};
    const auto* selected = referencedBody(*source, ref);
    if (!selected && !ref.sceneBodyTag && !ref.bodyFeatureTag && (allowPrimary || result.occurrence))
        selected = source->primarySolidBody();
    if (!selected || selected->isCurve || selected->brep.isNull()) return {};
    result.body = source->findBodyMut(selected->bodyTag);
    return result;
}

struct ResolvedEntityContext {
    const BrepBody* body = nullptr;
    RigidTransform worldXf = RigidTransform::identity();
    EngineeringMaterial material = MaterialLibrary::defaultMaterial();
    std::string ownerName;
    SafeTag sceneBodyTag = kNullTag;
};

ResolvedEntityContext resolveEntityContext(
    const TopoRef& ref,
    const PartDocument& partDoc,
    const AssemblyDocument* assyDoc,
    AppWorkbench currentWb) {
    ResolvedEntityContext ctx;
    if ((currentWb == AppWorkbench::Assemblies || ref.componentInstanceTag != kNullTag) && assyDoc != nullptr) {
        if (const auto* comp = assyDoc->findComponent(ref.componentInstanceTag)) {
            ctx.worldXf = assyDoc->designWorldTransform(*comp);
            ctx.ownerName = comp->instanceName;
            if (comp->part) {
                ctx.material = comp->part->material();
                const SceneBodyObject* bObj = referencedBody(*comp->part, ref);
                if (!bObj) bObj = comp->part->primarySolidBody();
                if (bObj) {
                    ctx.body = &bObj->brep;
                    ctx.sceneBodyTag = bObj->bodyTag;
                    return ctx;
                }
            }
        }
    }

    ctx.material = partDoc.material();
    const SceneBodyObject* bObj = referencedBody(partDoc, ref);
    if (!bObj) {
        bObj = partDoc.primarySolidBody();
    }
    if (bObj) {
        ctx.body = &bObj->brep;
        ctx.ownerName = bObj->name.empty() ? partDoc.partName() : bObj->name;
        ctx.sceneBodyTag = bObj->bodyTag;
    }
    return ctx;
}

const SceneBodyObject* resolvePartBodyForRef(const PartDocument& partDoc, const TopoRef& ref) {
    if (const auto* b = referencedBody(partDoc, ref)) return b;
    return partDoc.primarySolidBody();
}

RigidTransform csysContextTransform(
    const TopoRef& ref,
    const AssemblyDocument* assyDoc,
    AppWorkbench currentWb) {
    if (!assyDoc || ref.componentInstanceTag == kNullTag) {
        return RigidTransform::identity();
    }
    const auto* comp = assyDoc->findComponent(ref.componentInstanceTag);
    if (!comp) return RigidTransform::identity();
    const RigidTransform peerWorld = assyDoc->designWorldTransform(*comp);
    if (currentWb != AppWorkbench::Assemblies && assyDoc->activeWorkComponentTag() != kNullTag) {
        if (const auto* work = assyDoc->findComponent(assyDoc->activeWorkComponentTag())) {
            return assyDoc->designWorldTransform(*work).inverse().compose(peerWorld);
        }
    }
    return peerWorld;
}

const BrepBody* resolveCsysBrep(
    const TopoRef& ref,
    const PartDocument& partDoc,
    const AssemblyDocument* assyDoc,
    AppWorkbench currentWb,
    RigidTransform* outXf = nullptr) {
    if (outXf) *outXf = csysContextTransform(ref, assyDoc, currentWb);
    if (assyDoc && ref.componentInstanceTag != kNullTag) {
        if (const auto* comp = assyDoc->findComponent(ref.componentInstanceTag); comp && comp->part) {
            const SceneBodyObject* bObj = referencedBody(*comp->part, ref);
            if (!bObj) bObj = comp->part->primarySolidBody();
            if (bObj) return &bObj->brep;
        }
    }
    if (const SceneBodyObject* bObj = resolvePartBodyForRef(partDoc, ref)) {
        return &bObj->brep;
    }
    return nullptr;
}

// Exact picks originate in the displayed scene. Convert through occurrence-local
// coordinates before using them in the design or active work-part frame.
Vec3 contextualPickPoint(const TopoRef& ref, const AssemblyDocument* assembly, const RigidTransform& xf) {
    if (assembly && ref.componentInstanceTag) {
        if (const auto* c = assembly->findComponent(ref.componentInstanceTag))
            return xf.applyPoint(assembly->displayWorldTransform(*c).inverse().applyPoint(ref.exactPickPoint));
    }
    return ref.exactPickPoint;
}

// Each point may belong to a different occurrence. Keep both anchors in
// design space (or in the active work part) before subtracting them.
ResolvedVector3D contextualDirection(std::span<const TopoRef> refs, const PartDocument& part,
                                     const AssemblyDocument* assembly, AppWorkbench workbench) {
    if (refs.empty() || refs.size() > 2) return {};
    UgVectorSpec spec;
    for (size_t i = 0; i < refs.size(); ++i) {
        auto ref = refs[i];
        const auto* owner = &part;
        if (ref.componentInstanceTag) {
            const auto* c = assembly ? assembly->findComponent(ref.componentInstanceTag) : nullptr;
            if (!c || !c->part || assembly->isEffectivelySuppressed(*c)) return {};
            owner = c->part.get();
        }
        const auto xf = csysContextTransform(ref, assembly, workbench);
        if (ref.hasExactPickPoint) ref.exactPickPoint = contextualPickPoint(ref, assembly, xf);
        auto entity = resolveDirectionEntity(*owner, ref, xf);
        if (!entity) return {};
        (i ? spec.secondaryRef : spec.primaryRef) = std::move(entity);
    }
    return AnalysisOps::resolveVector(spec);
}

bool extractCsysPoint(
    const TopoRef& ref,
    const PartDocument& partDoc,
    const AssemblyDocument* assyDoc,
    AppWorkbench currentWb,
    Vec3& outPt) {
    RigidTransform xf = RigidTransform::identity();
    const BrepBody* brep = resolveCsysBrep(ref, partDoc, assyDoc, currentWb, &xf);
    if (currentWb != AppWorkbench::Assemblies && !ref.sceneBodyTag && ref.componentInstanceTag == kNullTag) {
        for (const auto& d : partDoc.activeDatums()) {
            if (d.featureTag == ref.bodyFeatureTag) {
                outPt = d.csys.origin;
                return true;
            }
        }
    }
    if (brep) {
        if (ref.kind == SubshapeKind::Vertex) {
            if (ref.hasExactPickPoint) {
                outPt = contextualPickPoint(ref, assyDoc, xf);
                return true;
            }
            const int vIdx = brep->resolveVertexRef(ref);
            if (vIdx >= 1 && vIdx <= brep->vertexCount()) {
                outPt = xf.applyPoint(brep->vertexPoint(vIdx));
                return true;
            }
        } else if (ref.kind == SubshapeKind::Edge) {
            const int eIdx = brep->resolveEdgeRef(ref);
            if (eIdx >= 1 && eIdx <= brep->edgeCount()) {
                const auto ei = brep->inspectEdge(eIdx);
                if (ei.kind == AnalyticCurveKind::Circle || ei.kind == AnalyticCurveKind::Ellipse) {
                    outPt = xf.applyPoint(ei.centerPt);
                    return true;
                }
                if (ref.hasExactPickPoint) {
                    outPt = contextualPickPoint(ref, assyDoc, xf);
                    return true;
                }
                outPt = xf.applyPoint(ei.midPt);
                return true;
            }
        } else if (ref.kind == SubshapeKind::Face) {
            const int fIdx = brep->resolveFaceRef(ref);
            if (fIdx >= 1 && fIdx <= brep->faceCount()) {
                const auto fi = brep->inspectFace(fIdx);
                if (fi.kind == AnalyticSurfaceKind::Cylinder || fi.kind == AnalyticSurfaceKind::Cone ||
                    fi.kind == AnalyticSurfaceKind::Sphere || fi.kind == AnalyticSurfaceKind::Torus) {
                    outPt = xf.applyPoint(fi.localFrame.origin);
                    return true;
                }
                if (ref.hasExactPickPoint) {
                    outPt = contextualPickPoint(ref, assyDoc, xf);
                    return true;
                }
                outPt = xf.applyPoint(fi.centroid);
                return true;
            }
        }
    }
    if (ref.hasExactPickPoint) {
        outPt = contextualPickPoint(ref, assyDoc, xf);
        return true;
    }
    return false;
}

bool extractCsysLine(
    const TopoRef& ref,
    const PartDocument& partDoc,
    const AssemblyDocument* assyDoc,
    AppWorkbench currentWb,
    Vec3& outOrigin,
    Vec3& outDir,
    Vec3& outStart,
    Vec3& outEnd) {
    if (currentWb != AppWorkbench::Assemblies && !ref.sceneBodyTag && ref.componentInstanceTag == kNullTag) {
        for (const auto& d : partDoc.activeDatums()) {
            if (d.featureTag == ref.bodyFeatureTag) {
                outOrigin = d.csys.origin;
                outDir = d.csys.zAxis.normalized();
                outStart = outOrigin - outDir * 25.0;
                outEnd = outOrigin + outDir * 25.0;
                return true;
            }
        }
    }
    RigidTransform xf = RigidTransform::identity();
    const BrepBody* brep = resolveCsysBrep(ref, partDoc, assyDoc, currentWb, &xf);
    if (!brep) return false;
    if (ref.kind == SubshapeKind::Edge) {
        const int eIdx = brep->resolveEdgeRef(ref);
        if (eIdx >= 1 && eIdx <= brep->edgeCount()) {
            const auto ei = brep->inspectEdge(eIdx);
            if (ei.kind == AnalyticCurveKind::Circle || ei.kind == AnalyticCurveKind::Ellipse) {
                if (ei.axisDir.lengthSq() > 1e-10) {
                    outOrigin = xf.applyPoint(ei.centerPt);
                    outDir = xf.applyVector(ei.axisDir).normalized();
                    outStart = outOrigin;
                    outEnd = outOrigin + outDir * std::max(10.0, ei.radius);
                    return true;
                }
            }
            outStart = xf.applyPoint(ei.startPt);
            outEnd = xf.applyPoint(ei.endPt);
            outOrigin = xf.applyPoint(ei.midPt);
            Vec3 chord = outEnd - outStart;
            if (chord.lengthSq() > 1e-10) {
                outDir = chord.normalized();
                return true;
            }
            if (ei.midTangent.lengthSq() > 1e-10) {
                outDir = xf.applyVector(ei.midTangent).normalized();
                return true;
            }
        }
    } else if (ref.kind == SubshapeKind::Face) {
        const int fIdx = brep->resolveFaceRef(ref);
        if (fIdx >= 1 && fIdx <= brep->faceCount()) {
            const auto fi = brep->inspectFace(fIdx);
            const Vec3 n = (fi.kind == AnalyticSurfaceKind::Cylinder || fi.kind == AnalyticSurfaceKind::Cone)
                ? fi.localFrame.zAxis
                : fi.outwardNormal;
            if (n.lengthSq() > 1e-10) {
                outOrigin = xf.applyPoint(fi.kind == AnalyticSurfaceKind::Plane ? fi.centroid : fi.localFrame.origin);
                outDir = xf.applyVector(n).normalized();
                outStart = outOrigin;
                outEnd = outOrigin + outDir * 25.0;
                return true;
            }
        }
    }
    return false;
}

bool extractCsysPlaneOrAxis(
    const TopoRef& ref,
    const PartDocument& partDoc,
    const AssemblyDocument* assyDoc,
    AppWorkbench currentWb,
    CoordinateSystem& outFrame,
    bool* isPlaneOut = nullptr) {
    if (isPlaneOut) *isPlaneOut = false;
    if (currentWb != AppWorkbench::Assemblies && !ref.sceneBodyTag && ref.componentInstanceTag == kNullTag) {
        for (const auto& d : partDoc.activeDatums()) {
            if (d.featureTag == ref.bodyFeatureTag) {
                outFrame = d.csys;
                if (isPlaneOut) *isPlaneOut = (d.kind == FeatureKind::DatumPlane);
                return true;
            }
        }
    }
    RigidTransform xf = RigidTransform::identity();
    const BrepBody* brep = resolveCsysBrep(ref, partDoc, assyDoc, currentWb, &xf);
    if (!brep) return false;
    if (ref.kind == SubshapeKind::Face) {
        const int fIdx = brep->resolveFaceRef(ref);
        if (fIdx >= 1 && fIdx <= brep->faceCount()) {
            const auto fi = brep->inspectFace(fIdx);
            if (fi.kind == AnalyticSurfaceKind::Cylinder || fi.kind == AnalyticSurfaceKind::Cone) {
                const Vec3 o = xf.applyPoint(fi.localFrame.origin);
                const Vec3 z = xf.applyVector(fi.localFrame.zAxis).normalized();
                const Vec3 xh = xf.applyVector(fi.localFrame.xAxis);
                outFrame = makeOrthonormalCsysFromOriginAndZ(o, z, xh);
                return true;
            }
            Vec3 o = xf.applyPoint(fi.centroid);
            if (ref.hasExactPickPoint) {
                o = contextualPickPoint(ref, assyDoc, xf);
            }
            const Vec3 z = xf.applyVector(fi.outwardNormal).normalized();
            const Vec3 xh = xf.applyVector(fi.localFrame.xAxis);
            outFrame = makeOrthonormalCsysFromOriginAndZ(o, z, xh);
            if (isPlaneOut) *isPlaneOut = (fi.kind == AnalyticSurfaceKind::Plane);
            return true;
        }
    } else if (ref.kind == SubshapeKind::Edge) {
        const int eIdx = brep->resolveEdgeRef(ref);
        if (eIdx >= 1 && eIdx <= brep->edgeCount()) {
            const auto ei = brep->inspectEdge(eIdx);
            if ((ei.kind == AnalyticCurveKind::Circle || ei.kind == AnalyticCurveKind::Ellipse) &&
                ei.axisDir.lengthSq() > 1e-10) {
                const Vec3 o = xf.applyPoint(ei.centerPt);
                const Vec3 z = xf.applyVector(ei.axisDir).normalized();
                const Vec3 xh = (xf.applyPoint(ei.startPt) - o);
                outFrame = makeOrthonormalCsysFromOriginAndZ(o, z, xh.lengthSq() > 1e-8 ? xh : Vec3{1, 0, 0});
                if (isPlaneOut) *isPlaneOut = true;
                return true;
            }
            Vec3 o, d, s, e;
            if (extractCsysLine(ref, partDoc, assyDoc, currentWb, o, d, s, e)) {
                outFrame = makeOrthonormalCsysFromOriginAndZ(o, d);
                return true;
            }
        }
    } else if (ref.kind == SubshapeKind::Vertex) {
        Vec3 pt;
        if (extractCsysPoint(ref, partDoc, assyDoc, currentWb, pt)) {
            outFrame = CoordinateSystem::worldXY();
            outFrame.origin = pt;
            return true;
        }
    }
    return false;
}

bool solve3x3LinearSystem(const double A[3][3], const double b[3], Vec3& outX) {
    const double det =
        A[0][0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1]) -
        A[0][1] * (A[1][0] * A[2][2] - A[1][2] * A[2][0]) +
        A[0][2] * (A[1][0] * A[2][1] - A[1][1] * A[2][0]);
    if (std::abs(det) < 1e-9) return false;
    const double invDet = 1.0 / det;
    const double dx =
        b[0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1]) -
        A[0][1] * (b[1] * A[2][2] - A[1][2] * b[2]) +
        A[0][2] * (b[1] * A[2][1] - A[1][1] * b[2]);
    const double dy =
        A[0][0] * (b[1] * A[2][2] - A[1][2] * b[2]) -
        b[0] * (A[1][0] * A[2][2] - A[1][2] * A[2][0]) +
        A[0][2] * (A[1][0] * b[2] - b[1] * A[2][0]);
    const double dz =
        A[0][0] * (A[1][1] * b[2] - b[1] * A[2][1]) -
        A[0][1] * (A[1][0] * b[2] - b[1] * A[2][0]) +
        b[0] * (A[1][0] * A[2][1] - A[1][1] * A[2][0]);
    outX = {dx * invDet, dy * invDet, dz * invDet};
    return std::isfinite(outX.x) && std::isfinite(outX.y) && std::isfinite(outX.z);
}

CoordinateSystem finalizeOrthonormalCsys(
    CoordinateSystem frame,
    const RigidTransform& localAxisAdjust,
    double offsetZMm,
    double rotZDeg) {
    // Apply local axis flip/permutation adjustment in frame's basis
    auto mapLocalVec = [&](const Vec3& localV) {
        return (frame.xAxis * localV.x + frame.yAxis * localV.y + frame.zAxis * localV.z).normalized();
    };
    const Vec3 adjX = mapLocalVec(localAxisAdjust.applyVector({1.0, 0.0, 0.0}));
    const Vec3 adjZ = mapLocalVec(localAxisAdjust.applyVector({0.0, 0.0, 1.0}));
    frame = makeOrthonormalCsysFromOriginAndZ(frame.origin, adjZ, adjX);

    if (std::abs(offsetZMm) > 1e-9) {
        frame.origin = frame.origin + frame.zAxis * offsetZMm;
    }
    if (std::abs(rotZDeg) > 1e-7) {
        const double rz = rotZDeg * std::numbers::pi / 180.0;
        const RigidTransform xf = RigidTransform::axisAngle(frame.origin, frame.zAxis, rz);
        frame.xAxis = xf.applyVector(frame.xAxis).normalized();
        frame.yAxis = xf.applyVector(frame.yAxis).normalized();
    }
    return frame;
}

CoordinateSystem solveDatumCsysFromPanel(
    const BlockUiDialogPanel* panel,
    const WindowTransientState& st,
    const PartDocument& partDoc,
    const AssemblyDocument* assyDoc,
    AppWorkbench currentWb,
    QString* statusOut = nullptr, QString* directionError = nullptr) {
    const int method = panel->enumIndex("csysMethod");
    const double offZ = panel->evalDouble("offsetZMm", partDoc.expressions(), 0.0);
    const double rotZ = panel->evalDouble("rotZDeg", partDoc.expressions(), 0.0);
    CoordinateSystem base = st.csysBaseFrame;

    if (method == 0) {
        base.origin = {
            panel->evalDouble("ox", partDoc.expressions(), base.origin.x),
            panel->evalDouble("oy", partDoc.expressions(), base.origin.y),
            panel->evalDouble("oz", partDoc.expressions(), base.origin.z),
        };
        if (statusOut) *statusOut = QStringLiteral("可直接拖动视口三轴箭头/旋转环，或输入坐标与快捷定位");
        return finalizeOrthonormalCsys(base, st.csysAxisAdjust, offZ, rotZ);
    }

    if (method == 1) {
        // Point + Normal (+ optional X reference)
        const auto zRefs = panel->collectorRefs("csysZRef");
        const auto oRefs = panel->collectorRefs("csysOriginRef");
        const auto xRefs = panel->collectorRefs("csysXHintRef");
        Vec3 origin = base.origin;
        Vec3 zDir = base.zAxis;
        Vec3 xHint = base.xAxis;
        const auto z = contextualDirection(zRefs, partDoc, assyDoc, currentWb);
        if (z.valid) {
            origin = z.anchorWorld;
            zDir = z.unitDir;
            // Retain the natural horizontal axis for a plane when no hint was supplied.
            CoordinateSystem natural;
            if (zRefs.size() == 1 && extractCsysPlaneOrAxis(zRefs.front(), partDoc, assyDoc, currentWb, natural))
                xHint = natural.xAxis;
        }
        if (!oRefs.empty()) {
            Vec3 pickedPt;
            if (extractCsysPoint(oRefs.front(), partDoc, assyDoc, currentWb, pickedPt)) {
                origin = pickedPt;
            }
        }
        const auto x = contextualDirection(xRefs, partDoc, assyDoc, currentWb);
        if (directionError) {
            if (panel->pendingDirection()) *directionError = "已选参考起点，请继续选择第 2 个点以建立方向向量";
            else if (!z.valid) *directionError = "请选择面、圆、边、基准轴或两点确定 ZC 法向";
            else if (!xRefs.empty() && !x.valid) *directionError = "请选择有效的 XC 参考方向";
            else if (x.valid && x.unitDir.cross(zDir).lengthSq() <= 1e-8)
                *directionError = "XC 参考方向与 ZC 法向平行，请重新选择";
        }
        if (x.valid) xHint = x.unitDir;
        base = makeOrthonormalCsysFromOriginAndZ(origin, zDir, xHint);
        if (statusOut) {
            *statusOut = z.valid
                ? QStringLiteral("已按点与法向构建右手正交坐标系")
                : QStringLiteral("请选择面、圆、边、基准轴或两点确定 ZC 法向");
        }
        return finalizeOrthonormalCsys(base, st.csysAxisAdjust, offZ, rotZ);
    }

    if (method == 2) {
        // Two Lines (X axis edge + Y plane reference edge, auto corner intersection)
        const auto l1Refs = panel->collectorRefs("csysLine1Ref");
        const auto l2Refs = panel->collectorRefs("csysLine2Ref");
        const auto oRefs = panel->collectorRefs("csysOriginOverrideRef");
        Vec3 p1, d1, s1, e1;
        Vec3 p2, d2, s2, e2;
        const bool ok1 = !l1Refs.empty() && extractCsysLine(l1Refs.front(), partDoc, assyDoc, currentWb, p1, d1, s1, e1);
        const bool ok2 = !l2Refs.empty() && extractCsysLine(l2Refs.front(), partDoc, assyDoc, currentWb, p2, d2, s2, e2);
        if (ok1 && ok2) {
            Vec3 u = d1.normalized();
            Vec3 v = d2.normalized();
            const Vec3 w0 = p1 - p2;
            const double b = u.dot(v);
            const double denom = 1.0 - b * b;
            Vec3 corner = (p1 + p2) * 0.5;
            if (denom > 1e-8) {
                const double s = (b * v.dot(w0) - u.dot(w0)) / denom;
                const double t = (v.dot(w0) - b * u.dot(w0)) / denom;
                corner = ((p1 + u * s) + (p2 + v * t)) * 0.5;
            } else {
                v = (p2 - p1);
            }
            if ((s1 - corner).lengthSq() > (e1 - corner).lengthSq() + 1e-5) u = -u;
            if ((s2 - corner).lengthSq() > (e2 - corner).lengthSq() + 1e-5) v = -v;
            Vec3 vProj = v - u * v.dot(u);
            if (vProj.lengthSq() < 1e-10) {
                const Vec3 fallback = (std::abs(u.z) < 0.85) ? Vec3{0, 0, 1} : Vec3{0, 1, 0};
                vProj = fallback - u * fallback.dot(u);
            }
            const Vec3 xAx = u.normalized();
            const Vec3 yAx = vProj.normalized();
            const Vec3 zAx = xAx.cross(yAx).normalized();
            base = CoordinateSystem{corner, xAx, zAx.cross(xAx).normalized(), zAx};
            if (!oRefs.empty()) {
                Vec3 ovPt;
                if (extractCsysPoint(oRefs.front(), partDoc, assyDoc, currentWb, ovPt)) base.origin = ovPt;
            }
            if (statusOut) *statusOut = QStringLiteral("已求解两线交点与右手正交三轴");
        } else if (ok1) {
            base = makeOrthonormalCsysFromOriginAndZ(s1, (std::abs(d1.z) < 0.9 ? Vec3{0, 0, 1} : Vec3{0, 1, 0}), d1);
            // Keep X strictly along d1
            const Vec3 xAx = d1.normalized();
            const Vec3 up = (std::abs(xAx.z) < 0.85) ? Vec3{0, 0, 1} : Vec3{0, 1, 0};
            const Vec3 yAx = up.cross(xAx).normalized();
            base = CoordinateSystem{s1, xAx, yAx, xAx.cross(yAx).normalized()};
            if (statusOut) *statusOut = QStringLiteral("已选第 1 条边 (XC)，请点选第 2 条边确定交点与 XY 面");
        } else if (statusOut) {
            *statusOut = QStringLiteral("请依次点选两条边定义 XC 轴、XY 平面与交点原点");
        }
        return finalizeOrthonormalCsys(base, st.csysAxisAdjust, offZ, rotZ);
    }

    if (method == 3) {
        // Three Lines or Three Planes Corner Intersection
        const auto refs = panel->collectorRefs("csysTriRefs");
        if (refs.size() >= 3) {
            CoordinateSystem f0, f1, f2;
            bool pl0 = false, pl1 = false, pl2 = false;
            const bool e0 = extractCsysPlaneOrAxis(refs[0], partDoc, assyDoc, currentWb, f0, &pl0);
            const bool e1 = extractCsysPlaneOrAxis(refs[1], partDoc, assyDoc, currentWb, f1, &pl1);
            const bool e2 = extractCsysPlaneOrAxis(refs[2], partDoc, assyDoc, currentWb, f2, &pl2);
            if (e0 && e1 && e2 && pl0 && pl1 && pl2 &&
                refs[0].kind == SubshapeKind::Face && refs[1].kind == SubshapeKind::Face && refs[2].kind == SubshapeKind::Face) {
                const Vec3 n1 = f0.zAxis.normalized();
                const Vec3 n2 = f1.zAxis.normalized();
                const Vec3 n3 = f2.zAxis.normalized();
                const double A[3][3] = {
                    {n1.x, n1.y, n1.z},
                    {n2.x, n2.y, n2.z},
                    {n3.x, n3.y, n3.z},
                };
                const double rhs[3] = {n1.dot(f0.origin), n2.dot(f1.origin), n3.dot(f2.origin)};
                Vec3 corner = (f0.origin + f1.origin + f2.origin) / 3.0;
                const bool intersected = solve3x3LinearSystem(A, rhs, corner);
                base = makeOrthonormalCsysFromOriginAndZ(corner, n1, n2);
                if (statusOut) {
                    *statusOut = intersected
                        ? QStringLiteral("已精确求解三平面交点与正交法向坐标系")
                        : QStringLiteral("所选平面存在平行，已取中心构建正交系");
                }
            } else {
                Vec3 p[3], d[3], s[3], e[3];
                const bool l0 = extractCsysLine(refs[0], partDoc, assyDoc, currentWb, p[0], d[0], s[0], e[0]);
                const bool l1 = extractCsysLine(refs[1], partDoc, assyDoc, currentWb, p[1], d[1], s[1], e[1]);
                const bool l2 = extractCsysLine(refs[2], partDoc, assyDoc, currentWb, p[2], d[2], s[2], e[2]);
                if (l0 && l1 && l2) {
                    double M[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
                    double rhs[3] = {0, 0, 0};
                    for (int i = 0; i < 3; ++i) {
                        const Vec3 u = d[i].normalized();
                        const double uu[3] = {u.x, u.y, u.z};
                        const double pp[3] = {p[i].x, p[i].y, p[i].z};
                        for (int r = 0; r < 3; ++r) {
                            for (int c = 0; c < 3; ++c) {
                                const double proj = (r == c ? 1.0 : 0.0) - uu[r] * uu[c];
                                M[r][c] += proj;
                                rhs[r] += proj * pp[c];
                            }
                        }
                    }
                    Vec3 corner = (p[0] + p[1] + p[2]) / 3.0;
                    solve3x3LinearSystem(M, rhs, corner);
                    for (int i = 0; i < 3; ++i) {
                        if ((s[i] - corner).lengthSq() > (e[i] - corner).lengthSq() + 1e-5) d[i] = -d[i];
                    }
                    const Vec3 xAx = d[0].normalized();
                    Vec3 vProj = d[1] - xAx * d[1].dot(xAx);
                    if (vProj.lengthSq() < 1e-10) vProj = d[2] - xAx * d[2].dot(xAx);
                    if (vProj.lengthSq() < 1e-10) {
                        const Vec3 alt = (std::abs(xAx.z) < 0.85) ? Vec3{0, 0, 1} : Vec3{0, 1, 0};
                        vProj = alt - xAx * alt.dot(xAx);
                    }
                    const Vec3 yAx = vProj.normalized();
                    const Vec3 zAx = xAx.cross(yAx).normalized();
                    base = CoordinateSystem{corner, xAx, zAx.cross(xAx).normalized(), zAx};
                    if (statusOut) *statusOut = QStringLiteral("已求解三边交汇角点与右手正交三轴");
                }
            }
        } else if (statusOut) {
            *statusOut = QStringLiteral("已选 %1/3 个图元 — 请继续点选满 3 条边或 3 个平面").arg(refs.size());
        }
        return finalizeOrthonormalCsys(base, st.csysAxisAdjust, offZ, rotZ);
    }

    if (method == 4) {
        // Three Points (Origin P0 + X Point P1 + XY Plane Point P2)
        const auto r0 = panel->collectorRefs("csysPt0Ref");
        const auto r1 = panel->collectorRefs("csysPt1Ref");
        const auto r2 = panel->collectorRefs("csysPt2Ref");
        Vec3 p0 = base.origin, p1 = base.origin + base.xAxis * 10.0, p2 = base.origin + base.yAxis * 10.0;
        const bool ok0 = !r0.empty() && extractCsysPoint(r0.front(), partDoc, assyDoc, currentWb, p0);
        const bool ok1 = !r1.empty() && extractCsysPoint(r1.front(), partDoc, assyDoc, currentWb, p1);
        const bool ok2 = !r2.empty() && extractCsysPoint(r2.front(), partDoc, assyDoc, currentWb, p2);
        if (ok0) base.origin = p0;
        if (ok0 && ok1 && (p1 - p0).lengthSq() > 1e-10) {
            const Vec3 xAx = (p1 - p0).normalized();
            Vec3 zRaw = ok2 ? xAx.cross(p2 - p0) : Vec3{0, 0, 0};
            if (zRaw.lengthSq() < 1e-10) {
                const Vec3 up = (std::abs(xAx.z) < 0.85) ? Vec3{0, 0, 1} : Vec3{0, 1, 0};
                zRaw = xAx.cross(up);
            }
            const Vec3 zAx = zRaw.normalized();
            base = CoordinateSystem{p0, xAx, zAx.cross(xAx).normalized(), zAx};
            if (statusOut) {
                *statusOut = ok2
                    ? QStringLiteral("已按三点构建右手正交坐标系")
                    : QStringLiteral("已定原点与 +XC 方向，可继续点选第 3 点确定 XY 平面");
            }
        } else if (statusOut) {
            *statusOut = QStringLiteral("请依次点选原点 P0、+XC 方向点 P1、XY 平面点 P2");
        }
        return finalizeOrthonormalCsys(base, st.csysAxisAdjust, offZ, rotZ);
    }

    // Method 5: Single Planar Face / Cylindrical Hole / Circular Edge Auto-Align
    const auto aRefs = panel->collectorRefs("csysAutoRef");
    if (!aRefs.empty()) {
        CoordinateSystem af;
        if (extractCsysPlaneOrAxis(aRefs.front(), partDoc, assyDoc, currentWb, af)) {
            base = af;
            if (statusOut) *statusOut = QStringLiteral("已自动对齐所选表面法向或孔轴圆心");
        }
    } else if (statusOut) {
        *statusOut = QStringLiteral("点选任意平面、圆柱孔壁或圆弧边即可一键对齐");
    }
    return finalizeOrthonormalCsys(base, st.csysAxisAdjust, offZ, rotZ);
}

// CadExchange's plain IGESControl writer transfers geometry only. XCAF also transfers display attributes.
ErrorCode exportDisplayedIges(const std::string& path, const std::vector<ImportedStepItem>& items, std::string& error) {
    if (items.empty()) { error = "没有可导出的可见模型"; return ErrorCode::InvalidInput; }
    try {
        occ::handle<TDocStd_Document> doc = new TDocStd_Document("MDTV-XCAF");
        const auto shapes = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
        const auto colors = XCAFDoc_DocumentTool::ColorTool(doc->Main());
        for (const auto& item : items) {
            if (item.body.isNull()) continue;
            const auto label = shapes->AddShape(item.body.shape(), false, false);
            TDataStd_Name::Set(label, TCollection_ExtendedString(item.name.c_str(), true));
            if (item.hasColor) {
                const Quantity_Color rgb(item.color.r, item.color.g, item.color.b, Quantity_TOC_sRGB);
                colors->SetColor(label, rgb, XCAFDoc_ColorGen);
                colors->SetColor(label, rgb, XCAFDoc_ColorSurf);
            }
        }
        IGESCAFControl_Writer writer;
        writer.SetColorMode(true);
        writer.SetNameMode(true);
        if (writer.Perform(doc, path.c_str())) return ErrorCode::Ok;
        error = "无法写入带颜色的 IGES 模型";
    } catch (const Standard_Failure& e) {
        error = e.GetMessageString() ? e.GetMessageString() : "IGES 导出失败";
    }
    return ErrorCode::IoError;
}

Result<std::vector<ImportedStepItem>> importCadItems(const QString& path) {
    const auto name = path.toStdString();
    const auto ext = effectiveCadExtensionLower(name);
    if (ext == "step") return CadExchange::importStep(name);
    if (ext == "iges") return CadExchange::importIges(name);
    if (ext == "stl") return CadExchange::importStl(name);
    if (ext == "obj") return CadExchange::importObj(name);
    if (ext == "brep") {
        auto body = CadExchange::importBrep(name);
        if (body.ok()) return Result<std::vector<ImportedStepItem>>::success({{parseCreoFilename(name).displayStem, *body.value}});
        return Result<std::vector<ImportedStepItem>>::failure(body.code, body.message);
    }
    return Result<std::vector<ImportedStepItem>>::failure(ErrorCode::InvalidInput, "不支持的文件格式");
}

bool appendImportedItems(PartDocument& part, std::span<const ImportedStepItem> items, std::string& error) {
    if (items.empty()) { error = "文件没有可导入的几何体"; return false; }
    std::map<SafeTag, const ImportedStepItem*> appearances;
    std::vector<SafeTag> added;
    for (const auto& item : items) {
        FeatureRecord f;
        f.kind = FeatureKind::ImportedBody;
        f.name = item.name.empty() ? "导入实体_" + std::to_string(added.size() + 1) : item.name;
        f.importedSourceBody = item.placement.rot==RigidTransform::identity().rot && item.placement.trans.lengthSq()==0
            ? item.body : item.body.transformed(item.placement);
        const auto tag = part.addFeature(std::move(f), false);
        added.push_back(tag);
        appearances[tag] = &item;
    }
    if (part.regenerateAll(&error) != ErrorCode::Ok) {
        for (auto tag : added) part.deleteFeature(tag, false);
        part.regenerateAll(nullptr);
        return false;
    }
    for (const auto& b : part.activeBodies()) {
        const auto found = appearances.find(b.ownerFeatureTag);
        if (found == appearances.end()) continue;
        const auto& item = *found->second;
        for (const auto& [index, color] : item.faceColors) part.layers().setFaceColor(b.bodyTag, index, color);
        if (item.hasColor) {
            auto props = part.layers().objectProps(b.bodyTag);
            props.color = item.color;
            props.hasCustomColor = true;
            part.layers().setObjectProps(b.bodyTag, props);
        }
    }
    return true;
}

QStringList buildStandardThreadComboItems() {
    QStringList items{
        QStringLiteral("自定义"),
        QStringLiteral("M3"),
        QStringLiteral("M4"),
        QStringLiteral("M5"),
        QStringLiteral("M6"),
        QStringLiteral("M8"),
        QStringLiteral("M10"),
        QStringLiteral("M12"),
        QStringLiteral("M16"),
        QStringLiteral("M20"),
        QStringLiteral("M24"),
        QStringLiteral("G1/4"),
        QStringLiteral("G1/2"),
    };
    for (const auto& t : StandardsDb::allThreads()) {
        const QString des = QString::fromStdString(t.designation);
        if (!items.contains(des, Qt::CaseInsensitive)) {
            items << des;
        }
    }
    return items;
}

// Use decimal notation accepted by parseMetricThread, including for custom sizes.
QString threadNumber(double mm) {
    return QString::number(mm, 'f', QLocale::FloatingPointShortest);
}

int threadSpecIndex(const QStringList& items, double diameter, double pitch) {
    for (const auto& spec : StandardsDb::allThreads()) {
        if (spec.nominalDiaMm == diameter && spec.pitchMm == pitch)
            return items.indexOf(QString::fromStdString(spec.designation));
    }
    return 0; // Custom: never snap an edited pitch to the nearest catalog size.
}

std::string threadDesignation(const BlockUiDialogPanel& panel, double diameter, double pitch,
                              bool clearanceHole = false) {
    const auto items = buildStandardThreadComboItems();
    const int index = panel.enumIndex("stdSpecIdx");
    if (index > 0 && index < items.size()) {
        const auto spec = StandardsDb::lookupThreadSpec(items[index].toStdString());
        if (clearanceHole || (spec.nominalDiaMm == diameter && spec.pitchMm == pitch))
            return spec.designation;
    }
    return "M" + threadNumber(diameter).toStdString();
}

bool isAssemblyDesignPanel(const QString& id) {
    return id == "UG_ASSY_PATTERN_COMPONENT" || id == "UG_ASSY_MIRROR_COMPONENT" ||
           id == "UG_ASSY_REPLACE_COMPONENT" || id == "UG_ASSY_WAVE_LINKER" || id == "UG_ASSY_CUT" ||
           id == "UG_ASSY_EDIT_EXPLOSION" || id == "UG_ASSY_MOTION_PREVIEW" || id == "UG_ASSY_ARRANGEMENTS";
}

bool isMoldDiagnostic(const QString& id) {
    return id == "UG_ANALYZE_DRAFT" || id == "UG_ANALYZE_THICKNESS";
}

bool isEngineeringDiagnostic(const QString& id) {
    return id == "UG_ANALYZE_SECTION_INERTIA" || id == "UG_ANALYZE_EXAMINE_GEOMETRY" ||
           id == "UG_ANALYZE_MIN_RADIUS" || isMoldDiagnostic(id);
}

bool isNonFeatureInteractivePanelCmd(const QString& cid) {
    return isAssemblyDesignPanel(cid) || isEngineeringDiagnostic(cid) || cid == QStringLiteral("UG_ANALYZE_MEASURE") ||
           cid == QStringLiteral("UG_ANALYZE_MASS_PROPS") ||
           cid == QStringLiteral("UG_ANALYZE_DEVIATION") ||
           cid == QStringLiteral("UG_SKETCH_CONSTRAINT") ||
           cid == QStringLiteral("UG_SKETCH_OFFSET") ||
           cid == "UG_SKETCH_PATTERN" || cid == "UG_SKETCH_MOVE_CURVE" || isSketchPlacement(cid) ||
           cid == QStringLiteral("UG_ASSY_ADD_COMPONENT") ||
           cid == QStringLiteral("UG_ASSY_MOVE_COMPONENT") ||
           cid == QStringLiteral("UG_ASSY_MATE_TOUCH") ||
           cid == QStringLiteral("UG_ASSY_MATE_CONCENTRIC") ||
           cid == QStringLiteral("UG_ASSY_MATE_DISTANCE") ||
           cid == QStringLiteral("UG_PMI_LINEAR_DIM") ||
           cid == QStringLiteral("UG_PMI_GDT_FCF") ||
           cid == QStringLiteral("UG_VIEW_SECTION_TOGGLE");
}

bool isSheetMetalMutatingSubCmd(const QString& cid) {
    if (cid == "UG_SMD_PREFERENCES" || cid == "UG_SMD_BEND_TABLE" || cid == "UG_SMD_JOG" ||
        cid == "UG_SMD_SKETCH_BEND" || cid == "UG_SMD_CLOSED_CORNER") return true;
    return cid == QStringLiteral("UG_SMD_FLANGE") ||
           cid == QStringLiteral("UG_SMD_HEM") ||
           cid == QStringLiteral("UG_SMD_CUTOUT") ||
           cid == QStringLiteral("UG_SMD_DIMPLE");
}

bool editsSheetMetalLive(const QString& id) {
    return id == "UG_SMD_PREFERENCES" || id == "UG_SMD_BEND_TABLE";
}

FeatureRecord* activeSheetMetalFeature(PartDocument& partDoc, SafeTag bodyTag = kNullTag) {
    const auto& features = partDoc.features();
    for (auto it = features.rbegin(); it != features.rend(); ++it) {
        if (it->kind != FeatureKind::SheetMetalPart && it->kind != FeatureKind::ConvertSolidToSheetMetal) continue;
        if (it->suppressed || it->failed || !it->ownedSheetMetal || it->producedBodyTags.empty()) continue;
        for (auto tag : it->producedBodyTags)
            if ((!bodyTag || tag == bodyTag) && partDoc.findBody(tag)) return partDoc.findFeature(it->tag);
    }
    return nullptr;
}

Result<FlatPatternResult> currentSheetFlatPattern(const PartDocument& part, const FeatureRecord* sheet) {
    // A conversion may reuse a pre-existing body tag. Follow that same body
    // through all subsequent features, including holes made after bending.
    if (sheet && !sheet->failed && !sheet->suppressed && sheet->ownedSheetMetal) {
        for (SafeTag tag : sheet->producedBodyTags) {
            if (const auto* targetBody = part.findBody(tag))
                return SheetMetalOps::generateFlatPatternFromCurrentBody(*sheet->ownedSheetMetal, &targetBody->brep);
        }
    }
    return Result<FlatPatternResult>::failure(ErrorCode::NoWorkPart, "请选择已创建或转换的有效钣金实体");
}

QList<QStringList> sketchConstraintRows(const Sketch* sketch) {
    QList<QStringList> rows;
    if (!sketch) return rows;
    for (const auto& c : sketch->constraints()) {
        QStringList objects;
        auto entity = [](int id, bool point) { return QStringLiteral("%1%2").arg(point ? "P" : "C").arg(id); };
        objects << entity(c.entityA, c.entityAIsPoint);
        if (c.entityB > 0) objects << entity(c.entityB, c.entityBIsPoint);
        if (c.entityC > 0) objects << QStringLiteral("轴 C%1").arg(c.entityC);
        rows << QStringList{QString::number(c.id),
                            QString::fromStdString(SketchSolverAndTools::constraintDisplayNameZh(c.kind)),
                            objects.join(QStringLiteral(" · "))};
    }
    return rows;
}

// Updates 3D Manipulator origin & direction dynamically from live selected sketch/face/edge!
void syncDynamicManipulator(
    const QString& cid,
    BlockUiDialogPanel* panel,
    Viewport3D* vp,
    const PartDocument& partDoc) {
    if (!panel || !vp || !panel->isCommandActive()) return;

    const SceneBodyObject* primaryObj = partDoc.primarySolidBody();
    const BrepBody* primaryBrep = primaryObj ? &primaryObj->brep : nullptr;

    ManipulatorHandle3D h;
    h.visible = false;

    if (cid == QStringLiteral("UG_MODELING_EXTRUDED_FEATURE")) {
        if (panel->enumIndex("limitType") >= 2) { vp->hideManipulator(); return; }
        h.visible = true;
        h.parameterKey = QStringLiteral("endDistanceMm");
        h.currentValue = panel->evalDouble(h.parameterKey, partDoc.expressions(), 30.0);
        h.origin = {0.0, 0.0, 0.0};
        h.direction = {0.0, 0.0, 1.0};

        const auto profile = panel->collectorRefs("profile3DRefs");
        const auto* sketch = partDoc.findFeature(selectedFeature(panel, "sketchIdx"));
        if (!profile.empty()) {
            const auto& ref = profile.front();
            h.origin = ref.hasExactPickPoint ? ref.exactPickPoint : ref.centroid;
            if (auto plane = pickedPlane(partDoc, ref)) h.direction = plane->zAxis;
            if (panel->boolValue("reverseDirection")) h.direction = -h.direction;
        } else if (sketch && sketch->ownedSketch) {
            const Sketch& sk = *sketch->ownedSketch;
            Vec2 avgUV{0.0, 0.0};
            if (!sk.points().empty()) {
                for (const auto& p : sk.points()) avgUV = avgUV + p.pos;
                avgUV = avgUV / static_cast<double>(sk.points().size());
            }
            h.origin = sk.plane().toWorld(avgUV);
            h.direction = panel->boolValue(QStringLiteral("reverseDirection"))
                ? -sk.plane().zAxis.normalized()
                : sk.plane().zAxis.normalized();
        } else if (primaryBrep) {
            const auto bb = primaryBrep->boundingBox();
            h.origin = {bb.center().x, bb.center().y, bb.maxPt.z};
        }
        vp->setManipulator(h);
        return;
    }

    if (cid == QStringLiteral("UG_MODELING_HOLE_FEATURE")) {
        h.visible = true;
        h.parameterKey = QStringLiteral("depthMm");
        h.currentValue = panel->evalDouble(h.parameterKey, partDoc.expressions(), 24.0);
        h.origin = {0.0, 0.0, 20.0};
        h.direction = {0.0, 0.0, -1.0};

        const auto refs = panel->collectorRefs(QStringLiteral("face"));
        if (!refs.empty()) {
            const auto* bObj = resolvePartBodyForRef(partDoc, refs.front());
            if (bObj) {
                const int fIdx = bObj->brep.resolveFaceRef(refs.front());
                if (fIdx >= 1) {
                    const auto fi = bObj->brep.inspectFace(fIdx);
                    h.origin = (refs.front().hasExactPickPoint && fi.kind == AnalyticSurfaceKind::Plane)
                        ? projectPointOntoPlane(refs.front().exactPickPoint, fi.centroid, fi.outwardNormal)
                        : fi.centroid;
                    h.direction = -fi.outwardNormal.normalized();
                }
            }
        } else if (primaryBrep) {
            const auto bb = primaryBrep->boundingBox();
            h.origin = {bb.center().x, bb.center().y, bb.maxPt.z};
            h.direction = {0.0, 0.0, -1.0};
        }
        vp->setManipulator(h);
        return;
    }

    if (cid == QStringLiteral("UG_MODELING_BLENDS_EDGE") ||
        cid == QStringLiteral("UG_MODELING_CHAMFER_FEATURE")) {
        h.visible = true;
        h.parameterKey = (cid == QStringLiteral("UG_MODELING_BLENDS_EDGE"))
            ? QStringLiteral("radiusStartMm")
            : QStringLiteral("distance1Mm");
        h.currentValue = panel->evalDouble(h.parameterKey, partDoc.expressions(), 3.0);
        h.origin = {20.0, 0.0, 12.0};
        h.direction = {1.0, 0.0, 0.0};

        const auto refs = panel->collectorRefs(QStringLiteral("edges"));
        const SceneBodyObject* bObj = !refs.empty() ? resolvePartBodyForRef(partDoc, refs.front()) : primaryObj;
        if (bObj && bObj->brep.edgeCount() >= 1) {
            int eIdx = !refs.empty() ? bObj->brep.resolveEdgeRef(refs.front()) : 1;
            if (eIdx < 1) eIdx = 1;
            const auto ei = bObj->brep.inspectEdge(eIdx);
            h.origin = ei.midPt;
            const Vec3 bbCenter = bObj->brep.boundingBox().center();
            Vec3 radial = ei.midPt - bbCenter;
            radial = radial - ei.midTangent * radial.dot(ei.midTangent);
            h.direction = (radial.lengthSq() > 1e-6) ? radial.normalized() : Vec3{0.707, 0.0, 0.707};
        }
        vp->setManipulator(h);
        return;
    }

    if (cid == QStringLiteral("UG_MODELING_HOLLOW_FEATURE") ||
        cid == QStringLiteral("UG_ADM_PULL_FACE") ||
        cid == QStringLiteral("UG_ADM_RESIZE_FACE") ||
        cid == QStringLiteral("UG_ADM_RESIZE_BLEND") ||
        cid == QStringLiteral("UG_SURF_OFFSET") ||
        cid == QStringLiteral("UG_MODELING_DRAFT_FEATURE")) {
        h.visible = true;
        if (cid == QStringLiteral("UG_MODELING_HOLLOW_FEATURE")) h.parameterKey = QStringLiteral("thicknessMm");
        else if (cid == QStringLiteral("UG_ADM_PULL_FACE")) h.parameterKey = QStringLiteral("offsetDistanceMm");
        else if (cid == QStringLiteral("UG_ADM_RESIZE_FACE")) h.parameterKey = QStringLiteral("newDiameterMm");
        else if (cid == QStringLiteral("UG_ADM_RESIZE_BLEND")) h.parameterKey = QStringLiteral("newRadiusMm");
        else if (cid == QStringLiteral("UG_SURF_OFFSET")) h.parameterKey = QStringLiteral("offsetMm");
        else { h.parameterKey = QStringLiteral("angleDeg"); h.unitSuffix = QStringLiteral("deg"); }

        h.currentValue = panel->evalDouble(h.parameterKey, partDoc.expressions(), 4.0);
        const QString colKey = (cid == QStringLiteral("UG_SURF_OFFSET"))
            ? QStringLiteral("faceOrSheet")
            : ((cid == QStringLiteral("UG_MODELING_DRAFT_FEATURE")) ? QStringLiteral("draftFaces") : QStringLiteral("faces"));
        const auto refs = panel->collectorRefs(colKey);
        const SceneBodyObject* bObj = !refs.empty() ? resolvePartBodyForRef(partDoc, refs.front()) : primaryObj;
        if (bObj && bObj->brep.faceCount() >= 1) {
            int fIdx = !refs.empty() ? bObj->brep.resolveFaceRef(refs.front()) : 1;
            if (fIdx < 1) fIdx = 1;
            const auto fi = bObj->brep.inspectFace(fIdx);
            h.origin = fi.centroid;
            h.direction = (cid == QStringLiteral("UG_MODELING_HOLLOW_FEATURE"))
                ? -fi.outwardNormal.normalized()
                : fi.outwardNormal.normalized();
        }
        vp->setManipulator(h);
        return;
    }

    if (cid == QStringLiteral("UG_SURF_THICKEN")) {
        h.visible = true;
        h.parameterKey = QStringLiteral("thickness1Mm");
        h.currentValue = panel->evalDouble(h.parameterKey, partDoc.expressions(), 2.5);
        const SceneBodyObject* shObj = nullptr;
        for (const auto& b : partDoc.activeBodies()) {
            if (b.isSheet && b.brep.faceCount() >= 1) { shObj = &b; break; }
        }
        if (!shObj) shObj = primaryObj;
        if (shObj && shObj->brep.faceCount() >= 1) {
            const auto fi = shObj->brep.inspectFace(1);
            h.origin = fi.centroid;
            h.direction = fi.outwardNormal.normalized();
        }
        vp->setManipulator(h);
        return;
    }

    if (cid == QStringLiteral("UG_SMD_FLANGE") || cid == QStringLiteral("UG_SMD_HEM")) {
        h.visible = true;
        h.parameterKey = QStringLiteral("lengthMm");
        h.currentValue = panel->evalDouble(h.parameterKey, partDoc.expressions(), 25.0);
        const auto refs = panel->collectorRefs(QStringLiteral("edge"));
        if (primaryBrep && primaryBrep->edgeCount() >= 1) {
            int eIdx = !refs.empty() ? primaryBrep->resolveEdgeRef(refs.front()) : 1;
            if (eIdx < 1) eIdx = 1;
            const auto ei = primaryBrep->inspectEdge(eIdx);
            h.origin = ei.midPt;
            const double ang = panel->evalDouble(QStringLiteral("bendAngleDeg"), partDoc.expressions(), 90.0);
            h.direction = (ang >= 0.0) ? Vec3{0.0, 0.0, 1.0} : Vec3{0.0, 0.0, -1.0};
        }
        vp->setManipulator(h);
        return;
    }

    if (cid == QStringLiteral("UG_DATUM_PLANE")) {
        h.visible = true;
        h.parameterKey = QStringLiteral("offsetMm");
        h.currentValue = panel->evalDouble(h.parameterKey, partDoc.expressions(), 40.0);
        const auto refs = panel->collectorRefs(QStringLiteral("faceA"));
        if (!refs.empty() && primaryBrep) {
            const int fIdx = primaryBrep->resolveFaceRef(refs.front());
            if (fIdx >= 1) {
                const auto fi = primaryBrep->inspectFace(fIdx);
                h.origin = fi.centroid;
                h.direction = fi.outwardNormal.normalized();
                vp->setManipulator(h);
                return;
            }
        }
        const int preset = panel->enumIndex(QStringLiteral("basePlanePreset"));
        h.origin = {0.0, 0.0, 0.0};
        h.direction = (preset == 1) ? Vec3{1.0, 0.0, 0.0} : ((preset == 2) ? Vec3{0.0, 1.0, 0.0} : Vec3{0.0, 0.0, 1.0});
        vp->setManipulator(h);
        return;
    }
}

} // namespace

// ============================================================================
// MainWindow Lifecycle & Setup
// ============================================================================
MainWindow::MainWindow(QWidget* parent, std::string recentRegistryPath)
    : QMainWindow(parent),
      partDoc_(std::make_shared<PartDocument>("gearbox_housing", UnitSystem::MillimeterGramSecond)),
      assyDoc_(std::make_shared<AssemblyDocument>("transmission_assy")),
      recentRegistryPath_(std::move(recentRegistryPath)) {
    setAcceptDrops(true);
    menuBar()->setNativeMenuBar(false);
    resize(1600, 960);

    openParts_.push_back(partDoc_);
    docTabs_.push_back({"part_0", partDoc_->partName(), WorkspaceTabKind::Part, 0});
    openAssemblies_.push_back(assyDoc_);
    docTabs_.push_back({"assembly_0", assyDoc_->name(), WorkspaceTabKind::Assembly, -1, 0});
    DrawingSheet sheet;
    sheet.sheetName = "图纸页 1 (GB A3)";
    drafting_detail::bindSource(sheet, *partDoc_);
    drawingSheets_.push_back(sheet);
    docTabs_.push_back({"drawing_0", sheet.sheetName, WorkspaceTabKind::Drawing, 0, -1, 0});

    recentFileWrites_.setMaxThreadCount(1);
    recoveryTimer_ = new QTimer(this);
    recoveryTimer_->setSingleShot(true);
    recoveryTimer_->setInterval(5000);
    connect(recoveryTimer_, &QTimer::timeout, this, [this] {
        if (suppressPromptsForTests_ || !hasDirtyTabs()) return;
        // The archive has one default recovery slot. Do not overwrite an
        // earlier session the user has yet to recover or explicitly discard.
        if (!ownsRecoverySnapshot_ && WorkspaceArchive::hasPendingWorkspaceRecovery()) {
            setStatusPrompt("⚠ 请先在起始页恢复或放弃上次快照，当前工作区尚未自动备份。");
            return;
        }
        WorkspaceBundle bundle;
        std::string error;
        if (!collectCommittedWorkspace(bundle, &error) || !WorkspaceArchive::writeWorkspaceRecoverySnapshot(bundle)) {
            setStatusPrompt("⚠ 工作区恢复快照写入失败，请手动保存。" + QString::fromStdString(error));
            return;
        }
        ownsRecoverySnapshot_ = true;
    });
    QSettings prefs(QSettings::defaultFormat(), QSettings::UserScope, "UGNXStudio", "Studio4");
    themeMode_ = prefs.value("ui/darkTheme", false).toBool() ? ThemeMode::HorizonDark : ThemeMode::HorizonLight;
    defaultUnits_ = prefs.value("model/inchUnits", false).toBool() ? UnitSystem::InchPoundSecond : UnitSystem::MillimeterGramSecond;
    gridSpacingMm_ = prefs.value("model/moveGridMm", 0.0).toDouble();
    defaultSection_ = prefs.value("view/defaultSection", false).toBool();

    if (auto* app = qobject_cast<QApplication*>(QApplication::instance())) {
        HorizonTheme::applyToApplication(*app, themeMode_);
    }

    auto* rootContainer = new QWidget(this);
    auto* rootVBox = new QVBoxLayout(rootContainer);
    rootVBox->setContentsMargins(0, 0, 0, 0);
    rootVBox->setSpacing(0);

    setupClassicMenuBar();
    setupTopChromeAndRibbon();
    setupDocumentTabBar();
    setupSelectionBar();
    setupCentralWorkspace();
    setupStatusBar();
    viewport3D_->setCursorBadgeEnabled(prefs.value("ui/cursorBadge", true).toBool());
    viewport3D_->setRotateAboutCursor(prefs.value("mouse/rotateAboutCursor", true).toBool());
    viewport3D_->setWheelZoomInverted(prefs.value("mouse/invertWheelZoom", false).toBool());
    viewport3D_->setTrackpadNavigationMode(prefs.value("mouse/trackpadMode", viewport3D_->isTrackpadNavigationMode()).toBool());
    trackpadModeAction_->setChecked(viewport3D_->isTrackpadNavigationMode());
    connect(viewport3D_, &Viewport3D::trackpadNavigationModeChanged, trackpadModeAction_, &QAction::setChecked);
    connect(trackpadModeAction_, &QAction::toggled, this, [this](bool enabled) {
        if (viewport3D_->isTrackpadNavigationMode() == enabled) return;
        viewport3D_->setTrackpadNavigationMode(enabled);
        if (!suppressPromptsForTests_) {
            QSettings settings(QSettings::defaultFormat(), QSettings::UserScope, "UGNXStudio", "Studio4");
            settings.setValue("mouse/trackpadMode", enabled);
        }
    });
    viewport3D_->setOrthographicProjection(prefs.value("view/orthographic", false).toBool());
    sectionCheck_->setChecked(defaultSection_);

    rootVBox->addWidget(ribbonTabs_);
    rootVBox->addWidget(mdiBarWidget_);
    rootVBox->addWidget(selectionBar_);
    rootVBox->addWidget(centralStack_, 1);
    setCentralWidget(rootContainer);

    populateGearboxHousing();
    docTabs_[0].title = partDoc_->partName();
    applyShellTheme();
    switchWorkbench(AppWorkbench::Modeling);
    measureController_->prepare();
    viewport3D_->setFocus(Qt::OtherFocusReason);
}

MainWindow::~MainWindow() {
    cancelPendingImport();
    if (importTimer_) importTimer_->stop();
    for (const auto& job : retiredImports_) if (job->worker.joinable()) job->worker.join();
    transientStateMap().erase(this);
}

void MainWindow::setupClassicMenuBar() {
    menuBar()->setNativeMenuBar(false);
    std::map<QString, QAction*> actions;
    for (const auto& cmd : CommandRegistry::allCommands()) {
        auto* action = new QAction(cmd.titleZh, this);
        setShellIcon(action, cmd.icon, themeMode_ == ThemeMode::HorizonDark);
        action->setObjectName(cmd.id);
        if (!cmd.shortcut.isEmpty()) action->setShortcut(QKeySequence(cmd.shortcut));
        connect(action, &QAction::triggered, this, [this, id = cmd.id] { executeCommand(id); });
        addAction(action);
        actions.emplace(cmd.id, action);
    }
    auto commands = [&](QMenu* menu, std::initializer_list<const char*> ids) {
        for (auto id : ids) menu->addAction(actions.at(id));
    };
    actions.at("UG_FILE_IMPORT_STEP")->setText("STEP/IGES/BREP 模型");
    actions.at("UG_FILE_IMPORT_STL")->setText("STL/OBJ 三角网格");
    actions.at("UG_FILE_EXPORT_STEP")->setText("STEP AP242");
    actions.at("UG_FILE_EXPORT_STL")->setText("STL 网格");
    actions.at("UG_FILE_EXPORT_DXF")->setText("工程图 DXF");
    actions.at("UG_FILE_EXPORT_PDF")->setText("工程图 PDF/SVG");
    actions.at("UG_EDIT_DELETE")->setText("删除所选 (Delete)");
    actions.at("UG_EDIT_MD_SHOWHIDE_ALL")->setText("按类别显示和隐藏");
    actions.at("UG_INFO_OBJECT")->setText("对象与拓扑工程信息");
    actions.at("UG_ANALYZE_MEASURE")->setText("精确三维测量");
    actions.at("UG_ANALYZE_MASS_PROPS")->setText("质量与惯性特性");
    actions.at("UG_PREFERENCES_USER_INTERFACE")->setText("用户界面与鼠标导航首选项");
    actions.at("UG_DRAFT_AUTO_3VIEW")->setText("标准三视图向导");
    actions.at("UG_MODELING_UNITE")->setText("合并 (求和)");
    actions.at("UG_MODELING_SUBTRACT")->setText("减去 (求差)");
    actions.at("UG_MODELING_INTERSECT")->setText("相交 (求交)");
    actions.at("UG_MODELING_RIB_FEATURE")->setText("加强筋");
    actions.at("UG_SKETCH_CREATE")->setText("创建草图");
    actions.at("UG_EDIT_MOVE_OBJECT")->setText("移动/复制对象");
    actions.at("UG_EDIT_OBJECT_DISPLAY")->setText("编辑对象与单面显示");

    auto* file = menuBar()->addMenu("文件(&F)");
    commands(file, {
        "UG_FILE_NEW",
    });
    file->addAction("新建装配总成", this, [this] { createNewAssemblyTab(); });
    file->addAction("新建国标工程图", this, [this] { createNewDrawingTab(); });
    commands(file, {
        "UG_FILE_OPEN", "UG_FILE_OPEN_CREO_FOLDER", "UG_FILE_SAVE", "UG_FILE_SAVE_AS",
    });
    commands(file->addMenu("导入"), {
        "UG_FILE_IMPORT_STEP", "UG_FILE_IMPORT_STL",
        "UG_FILE_OPEN_CREO_FOLDER", "UG_FILE_CREO_BRIDGE_SETTINGS",
    });
    commands(file->addMenu("导出"), {
        "UG_FILE_EXPORT_STEP", "UG_FILE_EXPORT_STL", "UG_FILE_EXPORT_DXF", "UG_FILE_EXPORT_PDF",
        "UG_VIEW_HIGH_QUALITY_IMAGE",
    });
    commands(file->addMenu("工业样板工程"), {
        "UG_DEMO_GEARBOX", "UG_DEMO_SHEETMETAL", "UG_DEMO_ASSEMBLY", "UG_DEMO_DRAWING",
    });
    file->addAction("关闭当前标签页", this, [this] { closeDocumentTab(activeDocTabIndex_); });

    auto* edit = menuBar()->addMenu("编辑(&E)");
    commands(edit, {
        "UG_EDIT_UNDO", "UG_EDIT_REDO", "UG_TOOLS_REPEAT_LAST_COMMAND", "UG_EDIT_DELETE",
        "UG_EDIT_MOVE_OBJECT", "UG_EDIT_OBJECT_DISPLAY",
    });
    commands(edit->addMenu("显示和隐藏"), {
        "UG_EDIT_MD_SHOWHIDE_ALL", "UG_EDIT_BLANK_SELECTED", "UG_EDIT_UNBLANK_SELECTED",
        "UG_EDIT_REVERSE_BLANK_ALL", "UG_EDIT_UNBLANK_ALL_OF_PART",
    });
    commands(edit->addMenu("选择优先级"), {
        "UG_SEL_FACE_PRIORITY", "UG_SEL_EDGE_PRIORITY", "UG_SEL_BODY_PRIORITY", "UG_SEL_FEATURE_PRIORITY",
        "UG_SEL_COMPONENT_PRIORITY",
    });
    commands(edit, {
        "UG_SEL_SELECT_ALL",
    });

    auto* view = menuBar()->addMenu("视图(&V)");
    commands(view, {
        "UG_VIEW_FIT", "UG_VIEW_SNAP_ORTHO",
    });
    commands(view->addMenu("标准方位"), {
        "UG_VIEW_TRIMETRIC", "UG_VIEW_ISOMETRIC", "UG_VIEW_TOP", "UG_VIEW_FRONT", "UG_VIEW_RIGHT",
        "UG_VIEW_LEFT", "UG_VIEW_BOTTOM", "UG_VIEW_BACK", "UG_VIEW_SET_TO_WCS",
    });
    commands(view->addMenu("视觉样式"), {
        "UG_VIEW_SHADED_EDGES", "UG_VIEW_SHADED_ONLY", "UG_VIEW_WIREFRAME", "UG_VIEW_WIREFRAME_DIMMED",
        "UG_VIEW_XRAY", "UG_ANALYZE_ZEBRA",
    });
    commands(view, {
        "UG_VIEW_SECTION_TOGGLE", "UG_VIEW_PROJECTION", "UG_VIEW_HIGH_QUALITY_IMAGE", "UG_UI_THEME_TOGGLE",
    });
    trackpadModeAction_ = view->addAction(QStringLiteral("触摸板导航模式（右键拖动平移）"));
    trackpadModeAction_->setObjectName(QStringLiteral("TrackpadNavigationMode"));
    trackpadModeAction_->setCheckable(true);

    auto* insert = menuBar()->addMenu("插入(&S)");
    commands(insert->addMenu("草图任务(&K)"), {
        "UG_SKETCH_CREATE", "UG_SKETCH_FINISH", "UG_SKETCH_PROFILE", "UG_SKETCH_LINE", "UG_SKETCH_CIRCLE",
        "UG_SKETCH_ARC", "UG_SKETCH_RECTANGLE", "UG_SKETCH_QUICK_TRIM", "UG_SKETCH_CONSTRAINT",
        "UG_SKETCH_DIMENSION", "UG_SKETCH_CENTER_RECT", "UG_SKETCH_SLOT", "UG_SKETCH_POLYGON",
        "UG_SKETCH_SPLINE", "UG_SKETCH_FILLET", "UG_SKETCH_PROJECT", "UG_SKETCH_OFFSET", "UG_SKETCH_MIRROR",
        "UG_SKETCH_ELLIPSE", "UG_SKETCH_ARC_CENTER", "UG_SKETCH_CIRCLE_3PT",
        "UG_SKETCH_RECT_3PT", "UG_SKETCH_POINT", "UG_SKETCH_TOGGLE_REFERENCE",
        "UG_SKETCH_QUICK_EXTEND", "UG_SKETCH_MAKE_CORNER", "UG_SKETCH_CHAMFER",
        "UG_SKETCH_PATTERN", "UG_SKETCH_MOVE_CURVE", "UG_SKETCH_SLICE",
        "UG_SKETCH_INTERSECTION_CURVE", "UG_SKETCH_IMPORT_DXF", "UG_SKETCH_DIAGNOSE_OPEN_ENDS",
        "UG_SKETCH_REATTACH",
    });
    commands(insert->addMenu("基准/点(&D)"), {
        "UG_DATUM_PLANE", "UG_DATUM_AXIS", "UG_DATUM_CSYS",
    });
    commands(insert->addMenu("设计特征(&F)"), {
        "UG_MODELING_EXTRUDED_FEATURE", "UG_MODELING_REVOLVED_FEATURE", "UG_MODELING_HOLE_FEATURE",
        "UG_MODELING_THREAD_FEATURE", "UG_MODELING_BLOCK_FEATURE", "UG_MODELING_CYLINDER_FEATURE",
        "UG_MODELING_CONE_FEATURE", "UG_MODELING_SPHERE_FEATURE",
    });
    commands(insert->addMenu("扫掠与放样(&W)"), {
        "UG_MODELING_SWEEP_FEATURE", "UG_MODELING_TUBE_FEATURE", "UG_MODELING_LOFT_FEATURE",
    });
    commands(insert->addMenu("细节特征(&E)"), {
        "UG_MODELING_BLENDS_EDGE", "UG_MODELING_CHAMFER_FEATURE", "UG_MODELING_HOLLOW_FEATURE",
        "UG_MODELING_DRAFT_FEATURE", "UG_MODELING_RIB_FEATURE",
    });
    commands(insert->addMenu("关联复制(&A)"), {
        "UG_MODELING_PATTERN_LINEAR", "UG_MODELING_PATTERN_CIRCULAR", "UG_MODELING_MIRROR_FEATURE",
    });
    commands(insert->addMenu("高级特征"), {
        "UG_MODELING_PATTERN_ALONG_CURVE", "UG_MODELING_TEXT_EMBOSS", "UG_MODELING_GROOVE",
        "UG_MODELING_SLOT", "UG_MODELING_TRIM_BODY", "UG_MODELING_DIVIDE_FACE",
        "UG_MODELING_FACE_BLEND", "UG_MODELING_SCALE_BODY", "UG_MODELING_EXTRACT_GEOMETRY",
        "UG_MODELING_REMOVE_PARAMETERS", "UG_MODELING_FEATURE_REPLAY",
    });
    commands(insert->addMenu("组合(&C)"), {
        "UG_MODELING_UNITE", "UG_MODELING_SUBTRACT", "UG_MODELING_INTERSECT", "UG_MODELING_SPLIT_FEATURE",
    });
    auto addFamily = [&](QMenu* menu, const QString& prefix) {
        for (const auto* cmd : CommandRegistry::commandsWithPrefix(prefix))
            menu->addAction(actions.at(cmd->id));
    };
    auto insertFamily = [&](const QString& title, const QString& prefix) {
        addFamily(insert->addMenu(title), prefix);
    };
    insertFamily("同步建模(&Y)", "UG_ADM_");
    insertFamily("曲线(&U)", "UG_CURVE_");
    insertFamily("网格与曲面(&M)", "UG_SURF_");
    insertFamily("钣金特征(&B)", "UG_SMD_");

    auto* format = menuBar()->addMenu("格式(&R)");
    commands(format, {
        "UG_TOOLS_LAYERS",
    });
    commands(format->addMenu("WCS工作坐标系"), {
        "UG_WCS_DISPLAY", "UG_WCS_DYNAMICS", "UG_WCS_ORIENT", "UG_WCS_SAVE_CSYS",
    });

    auto* tools = menuBar()->addMenu("工具(&T)");
    commands(tools, {
        "UG_TOOLS_EXPRESSIONS", "UG_TOOLS_MATERIAL",
    });
    commands(tools->addMenu("国标标准件重用库"), {
        "UG_REUSE_HEX_BOLT", "UG_REUSE_SOCKET_SCREW", "UG_REUSE_CSINK_SCREW", "UG_REUSE_HEX_NUT",
        "UG_REUSE_FLAT_WASHER", "UG_REUSE_SPRING_WASHER", "UG_REUSE_CYL_PIN", "UG_REUSE_FLAT_KEY",
        "UG_REUSE_RETAINING_RING", "UG_REUSE_BEARING", "UG_REUSE_SPUR_GEAR", "UG_REUSE_STRUCTURAL_BEAM",
    });
    commands(tools, {
        "UG_TOOLS_JOURNAL_RECORD",
    });

    auto* assembly = menuBar()->addMenu("装配(&A)");
    addFamily(assembly, "UG_ASSY_");

    auto* info = menuBar()->addMenu("信息(&I)");
    commands(info, {
        "UG_INFO_OBJECT", "UG_INFO_HISTORY",
    });

    auto* analysis = menuBar()->addMenu("分析(&L)");
    addFamily(analysis, "UG_ANALYZE_");

    auto* preferences = menuBar()->addMenu("首选项(&P)");
    commands(preferences, {
        "UG_PREFERENCES_USER_INTERFACE", "UG_PREFERENCES_VISUALIZATION", "UG_FILE_CREO_BRIDGE_SETTINGS",
    });

    auto* modules = menuBar()->addMenu("应用模块(&M)");
    for (const auto& cmd : CommandRegistry::allCommands()) {
        if (!cmd.applicationTarget) continue;
        auto* action = actions.at(cmd.id);
        action->setCheckable(true);
        action->setToolTip(cmd.tooltipZh);
        applicationActions_.emplace(*cmd.applicationTarget, action);
        modules->addAction(action);
    }
    modules->addSeparator();
    auto* sketch = modules->addAction("草图任务");
    connect(sketch, &QAction::triggered, this, [this, sketch] {
        sketch->setChecked(false); // The task is checked only after confirming placement.
        executeCommand("UG_SKETCH_CREATE");
    });
    sketch->setCheckable(true);
    applicationActions_.emplace(AppWorkbench::SketchTask, sketch);

    auto* draft = menuBar()->addMenu("制图(&D)");
    addFamily(draft, "UG_DRAFT_");

    auto* window = menuBar()->addMenu("窗口(&W)");
    window->addAction("新建零件标签页", this, [this] { createNewPartTab(); });
    window->addAction("新建装配标签页", this, [this] { createNewAssemblyTab(); });
    window->addAction("新建工程图标签页", this, [this] { createNewDrawingTab(); });
    commands(window, {
        "UG_WINDOW_NEXT_TAB",
    });
    window->addAction("关闭当前标签页", this, [this] { closeDocumentTab(activeDocTabIndex_); });

    auto* help = menuBar()->addMenu("帮助(&H)");
    commands(help, {
        "UG_HELP_SHORTCUTS",
    });
    help->addSeparator();
    help->addAction(QStringLiteral("关于 睿构三维 CAD…"), this, [this] { AboutDialog(themeMode_, this).exec(); });
}

void MainWindow::setupDocumentTabBar() {
    mdiBarWidget_ = new QWidget(this);
    mdiBarWidget_->setFixedHeight(ds::size::tabH);
    auto* row = new QHBoxLayout(mdiBarWidget_);
    row->setContentsMargins(6, 0, 6, 0);
    row->setSpacing(3);
    docTabBar_ = new QTabBar(mdiBarWidget_);
    docTabBar_->setObjectName("UgDocTabs");
    docTabBar_->setElideMode(Qt::ElideNone);
    docTabBar_->setUsesScrollButtons(true);
    docTabBar_->setDocumentMode(true);
    docTabBar_->setDrawBase(false);
    docTabBar_->setIconSize({16, 16});
    docTabBar_->setTabsClosable(true);
    docTabBar_->installEventFilter(this);
    tabDirty_.assign(docTabs_.size(), false);
    docTabBar_->setMovable(false);
    docTabBar_->setExpanding(false);
    for (const auto& tab : docTabs_) docTabBar_->addTab(QString::fromStdString(tab.title));
    row->addWidget(docTabBar_);
    connect(docTabBar_, &QTabBar::currentChanged, this, &MainWindow::activateDocumentTab);
    connect(docTabBar_, &QTabBar::tabCloseRequested, this, &MainWindow::closeDocumentTab);
    auto* create = new QToolButton(mdiBarWidget_);
    create->setText(QStringLiteral("+ 新建"));
    setShellIcon(create, CadIconId::UiDocPart, themeMode_ == ThemeMode::HorizonDark);
    create->setIconSize({16, 16});
    create->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    create->setAutoRaise(true);
    create->setPopupMode(QToolButton::InstantPopup);
    auto* menu = new QMenu(create);
    menu->addAction(QStringLiteral("新建零件\tCtrl+N"), this, [this] { createNewPartTab(); });
    menu->addAction(QStringLiteral("新建装配"), this, [this] { createNewAssemblyTab(); });
    menu->addAction(QStringLiteral("新建工程图"), this, [this] { createNewDrawingTab(); });
    create->setMenu(menu);
    row->addWidget(create);
    row->addStretch();

    docTabBar_->setContextMenuPolicy(Qt::CustomContextMenu);
    connect(docTabBar_, &QTabBar::customContextMenuRequested, this, [this](const QPoint& pos) {
        const int index = docTabBar_->tabAt(pos);
        if (index < 0 || index >= documentTabCount()) return;
        QMenu actions(this);
        actions.addAction(QStringLiteral("关闭"), this, [this, index] { closeDocumentTab(index); });
        actions.addAction(QStringLiteral("关闭其他"), this, [this, index] {
            for (int i = documentTabCount() - 1; i >= 0; --i)
                if (i != index) closeDocumentTab(i);
        })->setEnabled(documentTabCount() > 1);
        actions.addAction(QStringLiteral("关闭右侧"), this, [this, index] {
            for (int i = documentTabCount() - 1; i > index; --i) closeDocumentTab(i);
        })->setEnabled(index + 1 < documentTabCount());
        actions.addSeparator();
        actions.addAction(QStringLiteral("重命名…"), this, [this, index] { renameDocumentTab(index); });
        const auto path = documentPath(index);
        actions.addAction(QStringLiteral("复制文件路径"), this, [path] {
            QApplication::clipboard()->setText(path);
        })->setEnabled(!path.isEmpty());
        actions.exec(docTabBar_->mapToGlobal(pos));
    });
}

QString MainWindow::documentPath(int index) const {
    const auto& tab = docTabs_[index];
    if (unsavedCreoTabs_.contains(tab.tabId)) return {};
    if (tab.kind == WorkspaceTabKind::Part && !openParts_[tab.partIndex]->filePath().empty())
        return QString::fromStdString(openParts_[tab.partIndex]->filePath());
    return QString::fromStdString(currentWorkspacePath_);
}

void MainWindow::updateWindowTitleForContext() {
    const auto prefix = QStringLiteral("睿构三维 CAD %1").arg(brand::version());
    if (currentWorkbench_ == AppWorkbench::Gateway ||
        activeDocTabIndex_ < 0 || activeDocTabIndex_ >= documentTabCount()) {
        setWindowTitle(prefix + QStringLiteral(" — 本地三维设计制造一体化平台"));
        return;
    }

    QString module = currentWorkbench_ == AppWorkbench::SketchTask
        ? QStringLiteral("草图") : applicationActions_.at(currentWorkbench_)->text();
    if (parentPartDoc_) module += QStringLiteral(" (原位工作部件)");
    const auto& name = parentPartDoc_ ? partDoc_->partName() : docTabs_[activeDocTabIndex_].title;
    setWindowTitle(QStringLiteral("%1 — %2 - [%3]").arg(prefix, module, QString::fromStdString(name)));
}

void MainWindow::refreshDocTabDecorations() {
    updateWindowTitleForContext();
    const auto pal = ds::palette(themeMode_);
    std::map<QString, int> occurrences;
    for (int i = 0; i < documentTabCount(); ++i) {
        const auto& tab = docTabs_[i];
        const QString title = QString::fromStdString(tab.title);
        const int ordinal = ++occurrences[title];
        QString display = ordinal == 1 ? title : QStringLiteral("%1 · %2").arg(title).arg(ordinal);
        if (tabDirty_[i]) display.prepend(QStringLiteral("● "));
        const auto glyph = tab.kind == WorkspaceTabKind::Part ? CadIconId::UiDocPart :
                           tab.kind == WorkspaceTabKind::Assembly ? CadIconId::UiDocAssembly : CadIconId::UiDocDrawing;
        const int titleWidth = i == activeDocTabIndex_ ? 220 : 168;
        docTabBar_->setTabText(i, docTabBar_->fontMetrics().elidedText(display, Qt::ElideMiddle, titleWidth));
        docTabBar_->setTabTextColor(i, tabDirty_[i] ? pal.accentText : pal.textPrimary);
        docTabBar_->setTabIcon(i, VectorIcons::icon(glyph, pal.dark));
        const auto path = documentPath(i);
        docTabBar_->setTabToolTip(i, path.isEmpty() ? display : display + '\n' + path);
    }
}

void MainWindow::markTabDirty(int index) {
    if (index < 0 || index >= documentTabCount()) return;
    if (!suppressPromptsForTests_) recoveryTimer_->start();
    if (tabDirty_[index]) return;
    tabDirty_[index] = true;
    refreshDocTabDecorations();
}

bool MainWindow::hasDirtyTabs() const {
    return std::any_of(tabDirty_.begin(), tabDirty_.end(), [](bool dirty) { return dirty; });
}

bool MainWindow::confirmWorkspaceReplacement() {
    if (suppressPromptsForTests_ || !hasDirtyTabs()) return true;
    const auto answer = QMessageBox::warning(this, "未保存的更改", "关闭当前工作区前保存所有更改吗？",
        QMessageBox::Save | QMessageBox::Discard | QMessageBox::Cancel, QMessageBox::Save);
    if (answer == QMessageBox::Discard) return true;
    if (answer != QMessageBox::Save) return false;
    executeCommand("UG_FILE_SAVE");
    return !hasDirtyTabs();
}

void MainWindow::clearOwnedRecovery() {
    recoveryTimer_->stop();
    if (!ownsRecoverySnapshot_ || suppressPromptsForTests_) return;
    WorkspaceArchive::clearWorkspaceRecoverySnapshot();
    ownsRecoverySnapshot_ = false;
    if (WorkspaceArchive::hasPendingWorkspaceRecovery())
        setStatusPrompt("⚠ 未能删除工作区恢复快照。");
}

bool MainWindow::canOpenDocumentPath(const QString& path) {
    if (path.isEmpty()) return false;
    const auto name = path.toStdString();
    if (QFileInfo(path).isDir() || brand::isNativeProjectPath(name)) return true;
    const auto kind = parseCreoFilename(name).kind;
    return kind != CreoFileKind::Other && kind != CreoFileKind::Drawing;
}

namespace {
QString droppedCadPath(const QMimeData* mime) {
    for (const auto& url : mime->urls()) {
        if (url.isLocalFile() && MainWindow::canOpenDocumentPath(url.toLocalFile()))
            return url.toLocalFile();
    }
    return {};
}
}

void MainWindow::dragEnterEvent(QDragEnterEvent* event) {
    if (event->possibleActions().testFlag(Qt::CopyAction) && !droppedCadPath(event->mimeData()).isEmpty()) {
        event->setDropAction(Qt::CopyAction);
        event->accept();
    }
}

void MainWindow::dropEvent(QDropEvent* event) {
    const auto path = droppedCadPath(event->mimeData());
    if (path.isEmpty() || !event->possibleActions().testFlag(Qt::CopyAction)) return;
    event->setDropAction(Qt::CopyAction);
    event->accept();
    openDocumentPath(path);
}

void MainWindow::closeEvent(QCloseEvent* event) {
    if (!confirmWorkspaceReplacement()) {
        event->ignore();
        return;
    }
    QMainWindow::closeEvent(event);
    if (event->isAccepted()) clearOwnedRecovery();
}

void MainWindow::renameDocumentTab(int index) {
    if (suppressPromptsForTests_ || index < 0 || index >= documentTabCount()) return;
    const auto original = docTabs_[index];
    const auto name = QInputDialog::getText(this, QStringLiteral("重命名"), QStringLiteral("名称"),
                                            QLineEdit::Normal, QString::fromStdString(original.title)).trimmed();
    const auto it = std::find_if(docTabs_.begin(), docTabs_.end(), [&](const auto& t) {
        return t.tabId == original.tabId && t.kind == original.kind;
    });
    if (it == docTabs_.end()) return;
    index = static_cast<int>(it - docTabs_.begin());
    auto& tab = *it;
    if (name.isEmpty() || name.toStdString() == tab.title) return;
    tab.title = name.toStdString();
    switch (tab.kind) {
    case WorkspaceTabKind::Part: openParts_[tab.partIndex]->setPartName(tab.title); break;
    case WorkspaceTabKind::Assembly: openAssemblies_[tab.assemblyIndex]->setName(tab.title); break;
    case WorkspaceTabKind::Drawing: drawingSheets_[tab.sheetIndex].sheetName = tab.title; break;
    }
    for (const auto& drawing : docTabs_) {
        if (drawing.kind != WorkspaceTabKind::Drawing) continue;
        if (tab.kind == WorkspaceTabKind::Assembly && tab.assemblyIndex == drawing.assemblyIndex)
            drafting_detail::bindSource(drawingSheets_[drawing.sheetIndex], *openAssemblies_[tab.assemblyIndex]);
        if (tab.kind == WorkspaceTabKind::Part && drawing.assemblyIndex < 0 && tab.partIndex == drawing.partIndex)
            drafting_detail::bindSource(drawingSheets_[drawing.sheetIndex], *openParts_[tab.partIndex]);
    }
    markTabDirty(index);
    refreshDocTabDecorations();
    refreshAllNavigatorsAndViewport(false);
}

int MainWindow::documentTabCount() const noexcept {
    return static_cast<int>(docTabs_.size());
}

QMenuBar* MainWindow::classicMenuBar() const noexcept { return menuBar(); }

SafeTag MainWindow::selectedComponentTag() const {
    for (const auto& ref : viewport3D_->currentSelection())
        if (assyDoc_->findComponent(ref.componentInstanceTag)) return ref.componentInstanceTag;
    if (auto* item = assyNavTree_->currentItem()) {
        const auto tag = item->data(0, Qt::UserRole).toULongLong();
        if (assyDoc_->findComponent(tag)) return tag;
    }
    for (const auto& comp : assyDoc_->components())
        if (comp.part && !comp.isSubAssemblyNode && !assyDoc_->isEffectivelySuppressed(comp)) return comp.instanceTag;
    return kNullTag;
}

bool MainWindow::syncAssemblyNavigatorToComponent(SafeTag tag, bool revealNavigatorTab) {
    if (!assyNavTree_ || !assyDoc_ || tag == kNullTag || !assyDoc_->findComponent(tag)) return false;
    const bool reveal = revealNavigatorTab && currentWorkbench_ == AppWorkbench::Assemblies;
    return selectNavigatorRow(assyNavTree_, tag, reveal ? resourceTabs_ : nullptr);
}

SafeTag MainWindow::resolveEditableLeafComponent(SafeTag tagOrSubAssy) const {
    if (!assyDoc_) return kNullTag;
    auto ancestorsUnsuppressed = [this](const AssemblyComponent& c) {
        const auto* p = assyDoc_->findComponent(c.parentComponentTag);
        int guard = 0;
        while (p && guard++ < 128) {
            if (p->suppressed) return false;
            p = assyDoc_->findComponent(p->parentComponentTag);
        }
        return true;
    };

    auto resolveNode = [&](SafeTag nodeTag) -> SafeTag {
        const auto* comp = assyDoc_->findComponent(nodeTag);
        if (!comp || comp->suppressed || !ancestorsUnsuppressed(*comp)) return kNullTag;
        if (!comp->isSubAssemblyNode && comp->part) return comp->instanceTag;
        if (comp->isSubAssemblyNode) {
            std::vector<SafeTag> queue{comp->instanceTag};
            std::set<SafeTag> visited{comp->instanceTag};
            for (std::size_t qi = 0; qi < queue.size(); ++qi) {
                const SafeTag curParent = queue[qi];
                for (const auto& child : assyDoc_->components()) {
                    if (child.parentComponentTag != curParent || child.suppressed) continue;
                    if (!child.isSubAssemblyNode && child.part) return child.instanceTag;
                    if (child.isSubAssemblyNode && visited.insert(child.instanceTag).second) {
                        queue.push_back(child.instanceTag);
                    }
                }
            }
        }
        return kNullTag;
    };

    if (tagOrSubAssy != kNullTag) {
        return resolveNode(tagOrSubAssy);
    }
    const SafeTag sel = selectedComponentTag();
    if (sel != kNullTag) {
        if (const SafeTag resolved = resolveNode(sel)) return resolved;
    }
    for (const auto& comp : assyDoc_->components()) {
        if (comp.part && !comp.suppressed && !comp.isSubAssemblyNode && ancestorsUnsuppressed(comp)) {
            return comp.instanceTag;
        }
    }
    return kNullTag;
}

void MainWindow::openComponentOrSubAssemblyInNewPartTab(SafeTag instTag) {
    if (!assyDoc_ || instTag == kNullTag) return;
    const auto* comp = assyDoc_->findComponent(instTag);
    if (!comp) return;
    if (!comp->isSubAssemblyNode && comp->part) {
        for (int i = 0; i < documentTabCount(); ++i) {
            if (docTabs_[i].kind == WorkspaceTabKind::Part &&
                docTabs_[i].partIndex >= 0 &&
                openParts_[docTabs_[i].partIndex] == comp->part) {
                activateDocumentTab(i);
                setStatusPrompt("已切换至独立零件建模标签页 · " + QString::fromStdString(comp->part->partName()));
                return;
            }
        }
        auto it = std::find(openParts_.begin(), openParts_.end(), comp->part);
        const int pi = static_cast<int>(it - openParts_.begin());
        if (it == openParts_.end()) openParts_.push_back(comp->part);
        appendTab({{}, comp->part->partName(), WorkspaceTabKind::Part, pi});
        viewport3D_->setWcsFrame(comp->part->wcs());
        setStatusPrompt("已在独立标签页打开零件建模 · " + QString::fromStdString(comp->part->partName()));
        return;
    }

    // Sub-assembly: merge all unsuppressed descendant leaf bodies into a multi-body PartDocument tab
    std::vector<SafeTag> queue{comp->instanceTag};
    std::set<SafeTag> subtree{comp->instanceTag};
    for (std::size_t qi = 0; qi < queue.size(); ++qi) {
        const SafeTag cur = queue[qi];
        for (const auto& child : assyDoc_->components()) {
            if (child.parentComponentTag == cur && !child.suppressed && subtree.insert(child.instanceTag).second) {
                queue.push_back(child.instanceTag);
            }
        }
    }

    const RigidTransform subInv = assyDoc_->designWorldTransform(*comp).inverse();
    std::vector<ImportedStepItem> mergedItems;
    for (const auto& child : assyDoc_->components()) {
        if (child.isSubAssemblyNode || !child.part || assyDoc_->isEffectivelySuppressed(child) || !subtree.contains(child.instanceTag)) continue;
        const RigidTransform relXf = subInv.compose(assyDoc_->designWorldTransform(child));
        for (const auto& b : child.part->activeBodies()) {
            if (b.brep.isNull()) continue;
            ImportedStepItem item;
            item.name = b.name.empty() ? child.instanceName : (child.instanceName + "_" + b.name);
            item.body = b.brep.transformed(relXf);
            const auto props = child.part->layers().objectProps(b.bodyTag);
            if (child.useOverrideColor || props.hasCustomColor) {
                item.hasColor = true;
                item.color = child.useOverrideColor ? child.overrideColor : props.color;
            }
            item.faceColors = props.faceColors;
            mergedItems.push_back(std::move(item));
        }
    }
    if (mergedItems.empty()) {
        setStatusPrompt("所选子装配没有可合并的几何实体");
        return;
    }
    auto mergedPart = std::make_shared<PartDocument>(comp->instanceName, defaultUnits_);
    std::string err;
    if (!appendImportedItems(*mergedPart, mergedItems, err)) {
        setStatusPrompt(QString::fromStdString(err.empty() ? "提取子装配几何失败" : err));
        return;
    }
    mergedPart->recenterDefaultDatumCsysToGeometry(false);
    const int pi = static_cast<int>(openParts_.size());
    openParts_.push_back(mergedPart);
    appendTab({{}, mergedPart->partName(), WorkspaceTabKind::Part, pi});
    viewport3D_->setWcsFrame(mergedPart->wcs());
    setStatusPrompt(QStringLiteral("已将子装配【%1】提取为多实体零件建模（共 %2 个体）")
        .arg(QString::fromStdString(comp->instanceName))
        .arg(mergedPart->activeBodies().size()));
}

void MainWindow::finishWorkPart() {
    if (!parentPartDoc_) return;
    assyDoc_->setActiveWorkComponent(kNullTag);
    viewport3D_->clearContextAssemblyForWorkPart();
    if (assyDoc_->updateAllWaveLinks() != ErrorCode::Ok)
        setStatusPrompt("返回总成时 关联 更新失败，请检查源几何");
    partDoc_ = std::move(parentPartDoc_);
    viewport3D_->setPartDocument(partDoc_.get());
    draftingCanvas_->setSourceDocuments(partDoc_.get(), assyDoc_.get());
    if (auto* btn = winState(this).returnToAssyNavBtn) btn->setVisible(false);
}

void MainWindow::activateWorkPart(SafeTag tag) {
    if (!tag) {
        switchWorkbench(AppWorkbench::Assemblies);
        refreshAllNavigatorsAndViewport();
        return;
    }
    const auto* clickedNode = assyDoc_ ? assyDoc_->findComponent(tag) : nullptr;
    const SafeTag resolvedTag = resolveEditableLeafComponent(tag);
    if (!resolvedTag) {
        setStatusPrompt("请选择包含有效几何的零件或最小子装配");
        return;
    }
    if (!parentPartDoc_ && currentWorkbench_ != AppWorkbench::Assemblies)
        switchWorkbench(AppWorkbench::Assemblies);
    if (blockUiPanel_->isCommandActive()) onBlockUiCancel();
    auto* comp = assyDoc_->findComponent(resolvedTag);
    if (!comp || !comp->part || comp->isSubAssemblyNode || assyDoc_->isEffectivelySuppressed(*comp)) {
        setStatusPrompt("请选择未抑制的零件实例");
        return;
    }
    if (parentPartDoc_ && resolvedTag != assyDoc_->activeWorkComponentTag()) activateWorkPart(kNullTag);
    if (!assyDoc_->setActiveWorkComponent(resolvedTag)) {
        setStatusPrompt("请选择未抑制的零件实例");
        return;
    }
    if (!parentPartDoc_) parentPartDoc_ = partDoc_;
    partDoc_ = comp->part;
    viewport3D_->clearSelection();
    viewport3D_->clearDisplayedComponentDof();
    viewport3D_->clearGeometryDefectMarkers();
    viewport3D_->setPartDocument(partDoc_.get());
    viewport3D_->setContextAssemblyForWorkPart(assyDoc_.get(), resolvedTag);
    if (auto* btn = winState(this).returnToAssyNavBtn) btn->setVisible(true);
    switchWorkbench(AppWorkbench::Modeling);
    refreshAllNavigatorsAndViewport();
    if (clickedNode && clickedNode->isSubAssemblyNode) {
        setStatusPrompt(QStringLiteral("原位建模 · 子装配【%1】→ 工作部件【%2】 · 双击空白处或点击【返回总成】退出")
            .arg(QString::fromStdString(clickedNode->instanceName),
                 QString::fromStdString(comp->instanceName)));
    } else {
        setStatusPrompt(QStringLiteral("原位建模 · %1 · 双击空白处或点击【返回总成】退出")
            .arg(QString::fromStdString(comp->instanceName)));
    }
}

void MainWindow::leaveDocument() {
    if (viewport3D_->isInSketchTask()) {
        viewport3D_->exitSketchTask();
        regeneratePart(nullptr);
    }
    if (blockUiPanel_->isCommandActive()) onBlockUiCancel();
    finishWorkPart();
    viewport3D_->clearDisplayedComponentDof();
    viewport3D_->clearGeometryDefectMarkers();
    viewport3D_->clearPreviewBody();
    viewport3D_->clearSelection();
    viewport3D_->setDualSlotHighlights({}, {});
    viewport3D_->setInterferenceBodies({});
    viewport3D_->setCurvatureComb({});
    viewport3D_->clearMeasurementOverlay();
    viewport3D_->setWcsDynamicsActive(false);
    latestFlatPattern_.reset();
}

void MainWindow::activateDocumentTab(int i) {
    if (pendingImport_ && i==documentTabCount() && docTabBar_->tabData(i).toString()=="CAD_LOADING") {
        centralStack_->setCurrentWidget(importPage_);
        syncImportCommandAvailability();
        return;
    }
    if (i < 0 || i >= documentTabCount()) return;
    if (i!=activeDocTabIndex_) viewport3D_->clearPinnedMeasurements();
    leaveDocument();
    activeDocTabIndex_ = i;
    auto& tab = docTabs_[i];
    if (tab.kind == WorkspaceTabKind::Assembly && tab.partIndex < 0) {
        const auto it = std::find(openParts_.begin(), openParts_.end(), partDoc_);
        if (it != openParts_.end()) tab.partIndex = static_cast<int>(it - openParts_.begin());
    }
    if (tab.partIndex >= 0) partDoc_ = openParts_[tab.partIndex];
    if (tab.assemblyIndex >= 0) assyDoc_ = openAssemblies_[tab.assemblyIndex];
    if (tab.sheetIndex >= 0) activeSheetIndex_ = tab.sheetIndex;
    viewport3D_->setPartDocument(partDoc_.get());
    draftingCanvas_->setSourceDocuments(partDoc_.get(), assyDoc_.get());
    draftingCanvas_->setSheet(&activeSheet());
    const QSignalBlocker guard(docTabBar_);
    refreshDocTabDecorations();
    docTabBar_->setCurrentIndex(i);
    const auto workbench=tab.kind==WorkspaceTabKind::Assembly ? AppWorkbench::Assemblies :
        tab.kind==WorkspaceTabKind::Drawing ? AppWorkbench::Drafting : AppWorkbench::Modeling;
    if (workbench!=AppWorkbench::Modeling || currentWorkbench_!=workbench || centralStack_->currentIndex()!=1) {
        switchWorkbench(workbench);
    } else if (resourceTabs_->currentIndex()==4 || resourceTabs_->currentIndex()==1) {
        resourceTabs_->setCurrentIndex(0);
    }
    refreshAllNavigatorsAndViewport(true);
    setStatusPrompt(QString::fromStdString(tab.title));
    if (tab.kind == WorkspaceTabKind::Drawing) draftingCanvas_->zoomToFitSheet();
    if (pendingImport_) syncImportCommandAvailability();
}

int MainWindow::appendTab(WorkspaceDocumentTab tab) {
    tab.tabId = QUuid::createUuid().toString(QUuid::WithoutBraces).toStdString();
    const int index = documentTabCount();
    docTabs_.push_back(std::move(tab));
    tabDirty_.push_back(false);
    const QSignalBlocker guard(docTabBar_);
    docTabBar_->insertTab(index,QString::fromStdString(docTabs_.back().title));
    activateDocumentTab(index);
    return index;
}

int MainWindow::createNewPartTab(const std::string& name) {
    const int index = static_cast<int>(openParts_.size());
    auto part = std::make_shared<PartDocument>(name.empty() ? "part_" + std::to_string(index + 1) : name, defaultUnits_);
    openParts_.push_back(part);
    const int tab = appendTab({{}, part->partName(), WorkspaceTabKind::Part, index});
    sectionCheck_->setChecked(defaultSection_);
    viewport3D_->setDynamicSectionEnabled(defaultSection_, viewport3D_->sectionPlane());
    return tab;
}

int MainWindow::createNewAssemblyTab(const std::string& name) {
    const int index = static_cast<int>(openAssemblies_.size());
    auto assembly = std::make_shared<AssemblyDocument>(name.empty() ? "assembly_" + std::to_string(index + 1) : name);
    openAssemblies_.push_back(assembly);
    return appendTab({{}, assembly->name(), WorkspaceTabKind::Assembly, -1, index});
}

bool MainWindow::drawingUsesAssembly() const {
    return currentWorkbench_ == AppWorkbench::Assemblies ||
           (activeDocTabIndex_ >= 0 && activeDocTabIndex_ < documentTabCount() &&
            docTabs_[activeDocTabIndex_].kind == WorkspaceTabKind::Drawing &&
            docTabs_[activeDocTabIndex_].assemblyIndex >= 0);
}

int MainWindow::appendDrawingSheet(DrawingSheet sheet) {
    SafeTag id = 1;
    for (const auto& other : drawingSheets_) id = std::max(id, other.sheetId + 1);
    sheet.sheetId = id;
    if (sheet.sheetName.empty()) sheet.sheetName = "图纸页 " + std::to_string(id) + " (GB A3)";
    const int index = static_cast<int>(drawingSheets_.size());
    const auto part = std::find(openParts_.begin(), openParts_.end(), partDoc_);
    const auto assembly = std::find(openAssemblies_.begin(), openAssemblies_.end(), assyDoc_);
    int pi = part == openParts_.end() ? -1 : static_cast<int>(part - openParts_.begin());
    int ai = -1;
    if (drawingUsesAssembly()) {
        ai = static_cast<int>(assembly - openAssemblies_.begin());
        if (assembly == openAssemblies_.end()) openAssemblies_.push_back(assyDoc_);
        drafting_detail::bindSource(sheet, *assyDoc_);
    } else {
        if (pi < 0) {
            // A component edited in context can be the sole owner of this part.
            pi = static_cast<int>(openParts_.size());
            openParts_.push_back(partDoc_);
        }
        drafting_detail::bindSource(sheet, *partDoc_);
    }
    drawingSheets_.push_back(std::move(sheet));
    draftingCanvas_->setSheet(&activeSheet());
    return appendTab({{}, drawingSheets_.back().sheetName, WorkspaceTabKind::Drawing, pi, ai, index});
}

int MainWindow::createNewDrawingTab(const std::string& name) {
    DrawingSheet sheet;
    sheet.sheetName = name;
    sheet.size = DrawingSheetSize::A3_Landscape;
    sheet.standard = DrawingStandard::GB_T;
    sheet.titleBlock.drawingTitle = drawingUsesAssembly() ? assyDoc_->name() + " 装配图" : partDoc_->partName();
    sheet.titleBlock.materialText = drawingUsesAssembly() ? "组合件" : partDoc_->material().nameZh;
    return appendDrawingSheet(std::move(sheet));
}

void MainWindow::closeDocumentTab(int i) {
    if (i>=0 && i==documentTabCount() && docTabBar_->tabData(i).toString()=="CAD_LOADING") {
        cancelPendingImport();
        return;
    }
    if (!suppressPromptsForTests_ && i >= 0 && i < documentTabCount() && tabDirty_[i]) {
        const auto id = docTabs_[i].tabId;
        const auto answer = QMessageBox::warning(this, "未保存的更改", "关闭此标签页前保存工作区吗？",
            QMessageBox::Save | QMessageBox::Discard | QMessageBox::Cancel, QMessageBox::Save);
        if (answer == QMessageBox::Cancel) return;
        if (answer == QMessageBox::Save) executeCommand("UG_FILE_SAVE");
        const auto found = std::find_if(docTabs_.begin(), docTabs_.end(), [&](const auto& t) { return t.tabId == id; });
        if (found == docTabs_.end()) return;
        i = static_cast<int>(found - docTabs_.begin());
        if (answer != QMessageBox::Discard && tabDirty_[i]) return;
    }
    if (i>=0 && i<documentTabCount() && pendingImport_ && pendingImport_->tabId==docTabs_[i].tabId)
        cancelPendingImport();
    if (i < 0 || i >= documentTabCount()) return;
    const bool wasActive = i == activeDocTabIndex_;
    if (wasActive) leaveDocument();
    else if (blockUiPanel_->isCommandActive() &&
             (blockUiPanel_->activeCommandId() == "UG_ASSY_ADD_COMPONENT" ||
              (blockUiPanel_->activeCommandId() == "UG_ASSY_REPLACE_COMPONENT" && docTabs_[i].kind == WorkspaceTabKind::Part) ||
              (docTabs_[i].kind == WorkspaceTabKind::Part && openParts_[docTabs_[i].partIndex] == partDoc_) ||
              (docTabs_[i].kind == WorkspaceTabKind::Assembly && openAssemblies_[docTabs_[i].assemblyIndex] == assyDoc_)))
        onBlockUiCancel();
    const QSignalBlocker guard(docTabBar_);
    unsavedCreoTabs_.erase(docTabs_[i].tabId);
    docTabs_.erase(docTabs_.begin() + i);
    tabDirty_.erase(tabDirty_.begin() + i);
    if (!hasDirtyTabs()) clearOwnedRecovery();
    else if (!suppressPromptsForTests_) recoveryTimer_->start();
    docTabBar_->removeTab(i);
    // Drawings can continue to own their source documents after their modeling tabs close.
    auto prune = [&](auto& documents, int WorkspaceDocumentTab::*field) {
        for (int j = static_cast<int>(documents.size()) - 1; j >= 0; --j) {
            if (std::any_of(docTabs_.begin(), docTabs_.end(), [&](const auto& t) { return t.*field == j; })) continue;
            documents.erase(documents.begin() + j);
            for (auto& t : docTabs_) if (t.*field > j) --(t.*field);
            if (field == &WorkspaceDocumentTab::sheetIndex && activeSheetIndex_ >= j)
                activeSheetIndex_ = std::max(0, activeSheetIndex_ - 1);
        }
    };
    prune(openParts_, &WorkspaceDocumentTab::partIndex);
    prune(openAssemblies_, &WorkspaceDocumentTab::assemblyIndex);
    prune(drawingSheets_, &WorkspaceDocumentTab::sheetIndex);
    if (!parentPartDoc_ && std::find(openParts_.begin(), openParts_.end(), partDoc_) == openParts_.end())
        partDoc_ = openParts_.empty() ? std::make_shared<PartDocument>() : openParts_.front();
    if (std::find(openAssemblies_.begin(), openAssemblies_.end(), assyDoc_) == openAssemblies_.end())
        assyDoc_ = openAssemblies_.empty() ? std::make_shared<AssemblyDocument>() : openAssemblies_.front();
    viewport3D_->setPartDocument(partDoc_.get());
    viewport3D_->setAssemblyDocument(currentWorkbench_ == AppWorkbench::Assemblies ? assyDoc_.get() : nullptr);
    draftingCanvas_->setSheet(&activeSheet());
    draftingCanvas_->setSourceDocuments(partDoc_.get(), assyDoc_.get());
    if (docTabs_.empty()) {
        activeDocTabIndex_ = -1;
        fallbackSheet_ = DrawingSheet{};
        currentWorkspacePath_.clear();
        switchWorkbench(AppWorkbench::Gateway);
        refreshAllNavigatorsAndViewport();
    } else {
        const int next = activeDocTabIndex_ - (i < activeDocTabIndex_ ? 1 : 0);
        if (wasActive) activateDocumentTab(std::min(next, documentTabCount() - 1));
        else {
            activeDocTabIndex_ = next;
            refreshDocTabDecorations();
            docTabBar_->setCurrentIndex(next);
            refreshAllNavigatorsAndViewport();
        }
    }
}

bool MainWindow::collectCommittedWorkspace(WorkspaceBundle& bundle, std::string* error) {
    bundle = {openParts_, openAssemblies_, drawingSheets_, docTabs_, activeDocTabIndex_,
              static_cast<int>(currentWorkbench_)};
    // Serialize committed state without closing a live dialog or changing its undo stack.
    const auto& poses = winState(this).savedAssyTransforms;
    std::shared_ptr<PartDocument> baseline;
    if (previewUndoMark_ > 0) {
        auto history = partDoc_->undoManager();
        const auto snapshot = history.rollbackToMark(previewUndoMark_);
        if (!snapshot) {
            if (error) *error = "无法确认预览前的零件状态，请先确认或取消当前操作。";
            return false;
        }
        if (*snapshot != partDoc_->serializeForUndoMark()) {
            baseline = std::make_shared<PartDocument>();
            if (!baseline->deserializeFromJsonString(*snapshot, error)) return false;
            for (auto& part : bundle.parts) if (part == partDoc_) part = baseline;
        }
    }
    if (baseline || !poses.empty()) {
        for (auto& assembly : bundle.assemblies) {
            if (!assembly) continue;
            const bool restorePose = assembly == assyDoc_ && !poses.empty();
            const bool restorePart = baseline && std::any_of(assembly->components().begin(), assembly->components().end(),
                [&](const auto& c) { return c.part == partDoc_; });
            if (!restorePose && !restorePart) continue;
            assembly = std::make_shared<AssemblyDocument>(*assembly);
            for (auto& c : assembly->componentsMut()) {
                if (restorePart && c.part == partDoc_) c.part = baseline;
                if (restorePose && poses.contains(c.instanceTag)) c.transform = poses.at(c.instanceTag);
            }
        }
        if (baseline && sheetPanelBaseline_) {
            const auto flat = currentSheetFlatPattern(*baseline, baseline->findFeature(sheetPanelFeatureTag_));
            if (!flat.ok()) {
                if (error) *error = flat.message;
                return false;
            }
            for (const auto& tab : bundle.tabs) {
                if (tab.sheetIndex < 0 || tab.assemblyIndex >= 0 || tab.partIndex < 0 ||
                    bundle.parts[tab.partIndex] != baseline) continue;
                for (auto& view : bundle.sheets[tab.sheetIndex].views)
                    if (view.orientation == StandardViewOrientation::SheetMetalFlatPattern)
                        DraftingEngine::populateFlatPatternView(view, *flat.value);
            }
        }
    }
    return true;
}

bool MainWindow::saveWorkspaceToFile(const std::string& path, std::string* error) {
    WorkspaceBundle bundle;
    if (!collectCommittedWorkspace(bundle, error) || !WorkspaceArchive::saveBundleToFile(path, bundle, error)) return false;
    unsavedCreoTabs_.clear();
    currentWorkspacePath_ = path;
    WorkspaceArchive::recordRecentFile(path, QFileInfo(QString::fromStdString(path)).suffix().toUpper().toStdString(), recentRegistryPath_);
    std::fill(tabDirty_.begin(), tabDirty_.end(), false);
    recoveryTimer_->stop();
    if (brand::isNativeProjectPath(path) && !brand::isLegacyProjectPath(path)) clearOwnedRecovery();
    refreshDocTabDecorations();
    return true;
}

bool MainWindow::restoreWorkspace(WorkspaceBundle bundle, std::string* error) {
    auto valid = [](int index, const auto& list) {
        return index >= 0 && static_cast<size_t>(index) < list.size();
    };
    for (const auto& t : bundle.tabs) {
        const bool part = valid(t.partIndex, bundle.parts) && bundle.parts[t.partIndex];
        const bool assy = valid(t.assemblyIndex, bundle.assemblies) && bundle.assemblies[t.assemblyIndex];
        const bool sheet = valid(t.sheetIndex, bundle.sheets);
        if ((t.partIndex != -1 && !part) || (t.assemblyIndex != -1 && !assy) || (t.sheetIndex != -1 && !sheet) ||
            !((t.kind == WorkspaceTabKind::Part && part) || (t.kind == WorkspaceTabKind::Assembly && assy) ||
              (t.kind == WorkspaceTabKind::Drawing && sheet))) {
            if (error) *error = "工程标签页引用了无效文档";
            return false;
        }
    }
    leaveDocument();
    clearOwnedRecovery();
    openParts_ = std::move(bundle.parts);
    openAssemblies_ = std::move(bundle.assemblies);
    drawingSheets_ = std::move(bundle.sheets);
    docTabs_ = std::move(bundle.tabs);
    // Pre-binding workspaces may only carry the source in the drawing tab.
    for (const auto& tab : docTabs_) {
        if (tab.kind != WorkspaceTabKind::Drawing) continue;
        auto& sheet = drawingSheets_[tab.sheetIndex];
        if (!sheet.sourceDocumentUuid.empty() || !sheet.sourceDocumentName.empty()) continue;
        if (tab.assemblyIndex >= 0) drafting_detail::bindSource(sheet, *openAssemblies_[tab.assemblyIndex]);
        else if (tab.partIndex >= 0) drafting_detail::bindSource(sheet, *openParts_[tab.partIndex]);
    }
    unsavedCreoTabs_.clear();
    tabDirty_.assign(docTabs_.size(), false);
    partDoc_ = !openParts_.empty() && openParts_[0] ? openParts_[0] : std::make_shared<PartDocument>();
    assyDoc_ = !openAssemblies_.empty() && openAssemblies_[0] ? openAssemblies_[0] : std::make_shared<AssemblyDocument>();
    activeSheetIndex_ = 0;
    viewport3D_->setPartDocument(partDoc_.get());
    viewport3D_->setAssemblyDocument(nullptr);
    draftingCanvas_->setSheet(&activeSheet());
    draftingCanvas_->setSourceDocuments(partDoc_.get(), assyDoc_.get());
    const QSignalBlocker guard(docTabBar_);
    while (docTabBar_->count()) docTabBar_->removeTab(0);
    for (const auto& tab : docTabs_) docTabBar_->addTab(QString::fromStdString(tab.title));
    if (docTabs_.empty()) {
        activeDocTabIndex_ = -1;
        switchWorkbench(AppWorkbench::Gateway);
        refreshAllNavigatorsAndViewport();
    } else {
        activateDocumentTab(std::clamp(bundle.activeTabIndex, 0, documentTabCount() - 1));
        const auto wb = static_cast<AppWorkbench>(bundle.activeWorkbenchInt);
        const auto kind = docTabs_[activeDocTabIndex_].kind;
        const bool resumeWorkPart = kind == WorkspaceTabKind::Assembly && assyDoc_->activeWorkComponentTag() &&
            wb >= AppWorkbench::Modeling && wb <= AppWorkbench::PmiAnalysis && wb != AppWorkbench::Assemblies;
        if (resumeWorkPart) activateWorkPart(assyDoc_->activeWorkComponentTag());
        const bool compatible = resumeWorkPart || wb == AppWorkbench::Gateway ||
            (kind == WorkspaceTabKind::Drawing && wb == AppWorkbench::Drafting) ||
            (kind == WorkspaceTabKind::Assembly && wb == AppWorkbench::Assemblies) ||
            (kind == WorkspaceTabKind::Part && wb >= AppWorkbench::Modeling && wb <= AppWorkbench::PmiAnalysis && wb != AppWorkbench::Assemblies);
        if (compatible) {
            switchWorkbench(wb);
            if (wb == AppWorkbench::SketchTask) {
                const auto& features = partDoc_->features();
                const auto it = std::find_if(features.rbegin(), features.rend(), [](const auto& f) { return f.ownedSketch != nullptr; });
                if (it != features.rend()) viewport3D_->enterSketchTask(it->ownedSketch.get(), it->tag);
            }
        }
    }
    return true;
}

bool MainWindow::loadWorkspaceFromFile(const std::string& path, std::string* error) {
    if (!confirmWorkspaceReplacement()) {
        if (error) *error = "已取消打开工程";
        return false;
    }
    WorkspaceBundle bundle;
    if (!WorkspaceArchive::loadBundleFromFile(path, bundle, error) || !restoreWorkspace(std::move(bundle), error)) return false;
    currentWorkspacePath_ = path;
    WorkspaceArchive::recordRecentFile(path, QFileInfo(QString::fromStdString(path)).suffix().toUpper().toStdString(), recentRegistryPath_);
    std::fill(tabDirty_.begin(), tabDirty_.end(), false);
    refreshDocTabDecorations();
    return true;
}

void MainWindow::refreshGatewayFiles() {
    recentFiles_->clear();
    auto* allFiles = allRecentFilesButton_->menu();
    allFiles->clear();
    const auto pal = ds::palette(themeMode_);
    auto entries = WorkspaceArchive::loadRecentFiles(recentRegistryPath_);
    std::stable_sort(entries.begin(), entries.end(), [](const auto& a, const auto& b) {
        return a.lastOpenedUtc > b.lastOpenedUtc;
    });
    std::set<QString> seenPaths;
    for (const auto& entry : entries) {
        if (seenPaths.size() == 8) break;
        const auto path = QString::fromStdString(entry.filePath);
        if (path.isEmpty()) continue;
        const QFileInfo file(path);
        const QString canonical = file.canonicalFilePath();
        if (!seenPaths.insert((canonical.isEmpty() ? file.absoluteFilePath() : canonical).toLower()).second) continue;
        const auto suffix = file.suffix().toLower();
        const auto kind = QString::fromStdString(entry.kindLabel).toLower();
        const auto glyph = kind == "creo" ? CadIconId::UiDocAssembly :
                           suffix == "dxf" || suffix == "pdf" || kind.contains("drawing") ||
                           kind.contains(QStringLiteral("图纸")) ? CadIconId::UiDocDrawing :
                           kind.contains("assy") || kind.contains("assembly") || kind.contains(QStringLiteral("装配"))
                               ? CadIconId::UiDocAssembly : CadIconId::UiDocPart;
        const auto name = QString::fromStdString(entry.displayName);
        auto* action = allFiles->addAction(VectorIcons::icon(glyph, pal.dark), name, this,
                                           [this, path] { openDocumentPath(path); });
        const QString displayKind = kind == "creo" ? QStringLiteral("Creo 工程") :
                                    kind == "rgcad" ? QStringLiteral("睿构工程") :
                                    kind == "ugnx" ? QStringLiteral("旧版工程") : kind.toUpper();
        action->setToolTip(displayKind + "\n" + path);
        if (recentFiles_->count() == 4) continue;
        auto* item = new QListWidgetItem(recentFiles_);
        item->setData(Qt::UserRole, path);
        item->setToolTip(displayKind + "\n" + path);
        item->setSizeHint({272, 60});
        item->setData(Qt::AccessibleTextRole, name + " " + path);
        auto* card = new QFrame(recentFiles_);
        card->setObjectName("RecentCard");
        // Let clicks on the card reach the list item.
        card->setAttribute(Qt::WA_TransparentForMouseEvents);
        auto* row = new QHBoxLayout(card);
        row->setContentsMargins(8, 4, 8, 4);
        auto* icon = new QLabel(card);
        icon->setPixmap(VectorIcons::pixmap(glyph, 32, devicePixelRatioF(), pal.dark));
        row->addWidget(icon);
        auto* labels = new QVBoxLayout();
        labels->setSpacing(0);
        auto* title = new ElidedLabel(name, card);
        title->setObjectName("RecentTitle");
        title->setFont(ds::uiFont(ds::type::body, QFont::DemiBold));
        auto* location = new ElidedLabel(path, card, Qt::ElideMiddle);
        location->setObjectName("GatewayCaption");
        location->setFont(ds::uiFont(ds::type::caption));
        auto* nameRow = new QHBoxLayout;
        nameRow->addWidget(title, 1);
        auto* type = new QLabel(displayKind, card);
        type->setFont(ds::uiFont(ds::type::caption));
        nameRow->addWidget(type);
        labels->addLayout(nameRow);
        labels->addWidget(location);
        row->addLayout(labels, 1);
        recentFiles_->setItemWidget(item, card);
    }
    recentEmpty_->setVisible(recentFiles_->count() == 0);
    recentFiles_->setVisible(recentFiles_->count() > 0);
    allRecentFilesButton_->setVisible(!allFiles->isEmpty());
    recoveryBanner_->setVisible(!ownsRecoverySnapshot_ && WorkspaceArchive::hasPendingWorkspaceRecovery());
    gatewayScroll_->verticalScrollBar()->setValue(0);
}

DrawingSheet& MainWindow::activeSheet() noexcept {
    if (drawingSheets_.empty()) return fallbackSheet_;
    activeSheetIndex_ = std::clamp(activeSheetIndex_, 0, static_cast<int>(drawingSheets_.size()) - 1);
    return drawingSheets_[activeSheetIndex_];
}

// ============================================================================
// Top Chrome, Application Switcher, Command Finder & Data-Driven Ribbon
// ============================================================================
void MainWindow::setupTopChromeAndRibbon() {
    const bool dark = themeMode_ == ThemeMode::HorizonDark;
    menuBar()->setFixedHeight(24);
    // The middle tier keeps Horizon's normal item padding but has less room between menus.
    menuBar()->setStyleSheet(R"(QMenuBar[tightSpacing="true"] { spacing: 0px; })");
    auto* left = new QWidget(menuBar());
    left->setStyleSheet("QToolButton {padding:0;min-height:0;}");
    auto* quick = compactRow(left);
    auto* brand = new QPushButton(QString::fromUtf8(brand::kCapsuleZh), left);
    brand->setObjectName("NxBrand");
    brand->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    brand->setFixedHeight(ds::size::compactH);
    brand->setFont(ds::uiFont(ds::type::body, QFont::Bold));
    brand->setAccessibleName(QStringLiteral("睿构三维 CAD 开始门户"));
    connect(brand, &QPushButton::clicked, this, [this] { switchWorkbench(AppWorkbench::Gateway); });
    quick->addWidget(brand);
    for (auto id : {"UG_FILE_NEW", "UG_FILE_OPEN", "UG_FILE_SAVE", "UG_FILE_IMPORT_STEP", "UG_EDIT_UNDO", "UG_EDIT_REDO"}) {
        auto* button = new QToolButton(left);
        auto* action = findChild<QAction*>(id);
        button->setDefaultAction(action);
        button->setToolTip(action->text() + "  " + action->shortcut().toString(QKeySequence::NativeText));
        button->setFixedSize(22, 22);
        button->setIconSize({16, 16});
        button->setAutoRaise(true);
        quick->addWidget(button);
        if (action->objectName() == "UG_FILE_IMPORT_STEP" || action->objectName() == "UG_EDIT_REDO")
            secondaryQuickButtons_.append(button);
    }
    menuBar()->setCornerWidget(left, Qt::TopLeftCorner);

    ribbonTabs_ = new RibbonBar(this);
    ribbonTabs_->setFixedHeight(ds::size::ribbonH);
    connect(ribbonTabs_, &RibbonBar::commandTriggered, this, &MainWindow::executeCommand);

    auto* right = new QWidget(menuBar());
    right->setStyleSheet("QToolButton {padding:0;} QLineEdit {min-height:0;padding:0 4px;}");
    auto* tools = compactRow(right);
    tools->setContentsMargins(6, 0, 8, 0);
    tools->setSpacing(8);
    commandFinderEdit_ = new QLineEdit(right);
    commandFinderEdit_->setFixedHeight(24);
    auto* searchIcon = commandFinderEdit_->addAction(QIcon(), QLineEdit::LeadingPosition);
    setShellIcon(searchIcon, CadIconId::UiSearch, dark);
    tools->addWidget(commandFinderEdit_);
    auto* theme = new QToolButton(right);
    theme->setDefaultAction(findChild<QAction*>("UG_UI_THEME_TOGGLE"));
    theme->setToolButtonStyle(Qt::ToolButtonIconOnly);
    theme->setFixedSize(24, 24);
    theme->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    theme->setIconSize({16, 16});
    theme->setAutoRaise(true);
    tools->addWidget(theme);
    menuBar()->setCornerWidget(right, Qt::TopRightCorner);
    updateMenuBarForWidth();

    finder_ = new CommandFinderPopup(commandFinderEdit_, this);
    cheatSheet_ = new ShortcutCheatSheet(this);
    auto chooseWorkbench = [this](const QString& id, bool revealOnly = false) {
        const auto* cmd = CommandRegistry::findById(id);
        if (cmd && !cmd->applicationTarget && (revealOnly || id != "UG_SKETCH_CREATE")) {
            const auto wb = CommandSearchEngine::preferredWorkbench(*cmd, currentWorkbench_);
            if (wb != currentWorkbench_ && wb != AppWorkbench::Gateway) switchWorkbench(wb);
        }
        return cmd;
    };
    connect(finder_, &CommandFinderPopup::commandChosen, this, [this, chooseWorkbench](const QString& id) {
        const auto* cmd = chooseWorkbench(id);
        executeCommand(id);
        // An application switch should leave the user on the primary working tab.
        if (cmd && !cmd->applicationTarget) ribbonTabs_->revealCommand(id, !suppressPromptsForTests_);
        finder_->noteCommandUsed(id);
        commandFinderEdit_->clear();
    });
    connect(finder_, &CommandFinderPopup::revealRequested, this, [this, chooseWorkbench](const QString& id) {
        chooseWorkbench(id, true);
        ribbonTabs_->revealCommand(id, !suppressPromptsForTests_);
    });
    connect(cheatSheet_, &ShortcutCheatSheet::commandChosen, this, [this, chooseWorkbench](const QString& id) {
        chooseWorkbench(id);
        executeCommand(id);
    });
    connect(commandFinderEdit_, &QLineEdit::returnPressed, this, &MainWindow::onCommandFinderReturnPressed);
    auto* find = new QShortcut(QKeySequence("Ctrl+K"), this);
    connect(find, &QShortcut::activated, this, [this] {
        commandFinderEdit_->setFocus(Qt::ShortcutFocusReason);
        commandFinderEdit_->selectAll();
        finder_->refreshResults();
    });
    auto* help = new QShortcut(QKeySequence(Qt::Key_Question), this);
    // Let the editor process the original key (including validators and selection replacement).
    auto updateHelpShortcut = [help](QWidget* focus) {
        help->setEnabled(!qobject_cast<QLineEdit*>(focus) && !qobject_cast<QTextEdit*>(focus) &&
                         !qobject_cast<QPlainTextEdit*>(focus) && !qobject_cast<QAbstractSpinBox*>(focus));
    };
    connect(qApp, &QApplication::focusChanged, help, [updateHelpShortcut](QWidget*, QWidget* focus) {
        updateHelpShortcut(focus);
    });
    updateHelpShortcut(QApplication::focusWidget());
    connect(help, &QShortcut::activated, this, [this] { cheatSheet_->showOverlay(currentWorkbench_); });
}

void MainWindow::rebuildRibbonForWorkbench(AppWorkbench wb) {
    ribbonTabs_->rebuild(wb, language_, themeMode_);
}

void MainWindow::updateMenuBarForWidth() {
    if (!commandFinderEdit_) return;
    const int w = width();
    const bool compactMenu = (w < 1360);
    const bool tightSpacing = !compactMenu && w < 1500;
    auto* menu = classicMenuBar();
    if (menu->property("compact").toBool() != compactMenu || menu->property("tightSpacing").toBool() != tightSpacing) {
        menu->setProperty("compact", compactMenu);
        menu->setProperty("tightSpacing", tightSpacing);
        menu->style()->unpolish(menu);
        menu->style()->polish(menu);
    }
    auto* leftCorner = menu->cornerWidget(Qt::TopLeftCorner);
    auto* rightCorner = menu->cornerWidget(Qt::TopRightCorner);
    const auto previousLeftSize = leftCorner->size();
    const auto previousRightSize = rightCorner->size();
    for (auto* button : secondaryQuickButtons_) button->setVisible(!compactMenu);
    leftCorner->layout()->activate();
    leftCorner->setFixedSize(leftCorner->sizeHint());

    commandFinderEdit_->setPlaceholderText(compactMenu ? QStringLiteral("查找命令 Ctrl+K")
                                                       : QStringLiteral("查找命令（拼音/中文/英文）  Ctrl+K"));
    commandFinderEdit_->setFixedWidth(w >= 1500 ? 280 : (w >= 1360 ? 220 : 148));
    rightCorner->layout()->activate();
    rightCorner->setFixedSize(rightCorner->layout()->sizeHint());
    menu->updateGeometry();

    // Reinstall the corner to refresh QMenuBar's cached action and corner positions.
    if (leftCorner->size() != previousLeftSize || rightCorner->size() != previousRightSize)
        menu->setCornerWidget(rightCorner, Qt::TopRightCorner);
}

void MainWindow::resizeEvent(QResizeEvent* event) {
    QMainWindow::resizeEvent(event);
    updateMenuBarForWidth();
}

void MainWindow::showEvent(QShowEvent* event) {
    QMainWindow::showEvent(event);
    updateMenuBarForWidth();
    if (!measurePanelWarmed_) {
        measurePanelWarmed_ = true;
        if (measurePanel_->isHidden()) {
            // Realize the persistent page at its splitter width before the first frame.
            // No event loop runs between showing and restoring the closed panel.
            const QSignalBlocker quiet(measurePanel_);
            measurePanel_->show();
            measurePanel_->hide();
        }
    }
}

bool MainWindow::eventFilter(QObject* watched, QEvent* event) {
    if (watched == viewport3D_ && event->type() == QEvent::KeyPress &&
        isSketchPlacement(blockUiPanel_->activeCommandId())) {
        auto* key = static_cast<QKeyEvent*>(event);
        if ((key->key() == Qt::Key_Return || key->key() == Qt::Key_Enter) && !key->isAutoRepeat()) {
            onBlockUiCommit(false);
            return true;
        }
    }
    if (watched == viewport3D_ && event->type() == QEvent::MouseButtonPress &&
        viewport3D_->assemblyMoveComponentTag() && static_cast<QMouseEvent*>(event)->button() == Qt::LeftButton) {
        if (const auto* c = assyDoc_->findComponent(viewport3D_->assemblyMoveComponentTag()))
            winState(this).dragStartLocal = c->transform;
    }
    if (event->type() == QEvent::MouseButtonRelease &&
        watched->objectName() == "RgStatusMark" &&
        static_cast<QMouseEvent*>(event)->button() == Qt::LeftButton) {
        AboutDialog(themeMode_, this).exec();
        return true;
    }
    if (watched == docTabBar_ && event->type() == QEvent::MouseButtonRelease) {
        auto* mouse = static_cast<QMouseEvent*>(event);
        if (mouse->button() == Qt::MiddleButton) {
            closeDocumentTab(docTabBar_->tabAt(mouse->position().toPoint()));
            return true;
        }
    }
    return QMainWindow::eventFilter(watched, event);
}

void MainWindow::setupSelectionBar() {
    selectionBar_ = new QWidget(this);
    selectionBar_->setObjectName("SelectionBorderBar");
    selectionBar_->setFixedHeight(ds::size::selectionBarH);
    auto* h = new QHBoxLayout(selectionBar_);
    h->setContentsMargins(8, 2, 8, 2);
    h->setSpacing(6);

    auto* filterLabel = new QLabel(QStringLiteral("选择过滤"), selectionBar_);
    h->addWidget(filterLabel);
    filterCombo_ = new QComboBox(selectionBar_);
    filterCombo_->addItem("智能全选", static_cast<int>(SelectionFilterKind::NoFilter));
    filterCombo_->addItem("仅面 (Face)", static_cast<int>(SelectionFilterKind::FaceOnly));
    filterCombo_->addItem("仅边 (Edge)", static_cast<int>(SelectionFilterKind::EdgeOnly));
    filterCombo_->addItem("实体/片体", static_cast<int>(SelectionFilterKind::SolidBody));
    filterCombo_->addItem("点/顶点", static_cast<int>(SelectionFilterKind::VertexPoint));
    filterCombo_->addItem("基准", static_cast<int>(SelectionFilterKind::DatumOnly));
    filterCombo_->addItem("特征优先", kFeaturePriority);
    filterCombo_->addItem("组件优先", kComponentPriority);
    connect(filterCombo_, &QComboBox::currentIndexChanged, this, [this](int idx) {
        const int value = filterCombo_->itemData(idx).toInt();
        const auto filter = value == kFeaturePriority || value == kComponentPriority ?
            SelectionFilterKind::SolidBody : static_cast<SelectionFilterKind>(value);
        if (viewport3D_) viewport3D_->setSelectionFilter(filter);
    });
    h->addWidget(filterCombo_);

    auto* faceLabel = new QLabel(QStringLiteral("面规则"), selectionBar_);
    h->addWidget(faceLabel);
    faceRuleCombo_ = new QComboBox(selectionBar_);
    faceRuleCombo_->setObjectName("UgFaceRule");
    faceRuleCombo_->addItem("单个面", static_cast<int>(FaceSelectionRule::SingleFace));
    faceRuleCombo_->addItem("相切面", static_cast<int>(FaceSelectionRule::TangentFaces));
    faceRuleCombo_->addItem("相邻面", static_cast<int>(FaceSelectionRule::AdjacentFaces));
    faceRuleCombo_->addItem("凸台/腔体面", static_cast<int>(FaceSelectionRule::BossPocketFaces));
    faceRuleCombo_->addItem("圆角面链", static_cast<int>(FaceSelectionRule::FilletBlendFaces));
    faceRuleCombo_->addItem("体所有面", static_cast<int>(FaceSelectionRule::AllBodyFaces));
    connect(faceRuleCombo_, &QComboBox::currentIndexChanged, this, [this](int idx) {
        if (viewport3D_) viewport3D_->setFaceSelectionRule(static_cast<FaceSelectionRule>(faceRuleCombo_->itemData(idx).toInt()));
    });
    h->addWidget(faceRuleCombo_);

    auto* chainLabel = new QLabel(QStringLiteral("边链"), selectionBar_);
    h->addWidget(chainLabel);
    chainCombo_ = new QComboBox(selectionBar_);
    chainCombo_->addItem("单条边", static_cast<int>(EdgeChainIntent::SingleEdge));
    chainCombo_->addItem("相切边链", static_cast<int>(EdgeChainIntent::TangentChain));
    chainCombo_->addItem("连接边链", static_cast<int>(EdgeChainIntent::ConnectedChain));
    chainCombo_->addItem("交点终止", static_cast<int>(EdgeChainIntent::ConnectedStopIntersection));
    chainCombo_->addItem("面边界环", static_cast<int>(EdgeChainIntent::FaceBoundary));
    connect(chainCombo_, &QComboBox::currentIndexChanged, this, [this](int idx) {
        if (viewport3D_) viewport3D_->setEdgeChainIntent(static_cast<EdgeChainIntent>(chainCombo_->itemData(idx).toInt()));
    });
    h->addWidget(chainCombo_);

    // Point Snap Constructor (点捕捉构造器)
    auto* snapLabel = new QLabel(QStringLiteral("点捕捉"), selectionBar_);
    h->addWidget(snapLabel);
    auto* snapCombo = new QComboBox(selectionBar_);
    snapCombo->setToolTip("三维点捕捉构造器：自动推理 / 端点 / 中点 / 圆心孔心 / 象限点 / 面上精确点");
    snapCombo->addItems({"自动推理", "端点", "中点", "圆心/孔心", "象限点", "面上精确点"});
    connect(snapCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int idx) {
        if (!viewport3D_) return;
        PointSnapMode mode = PointSnapMode::AutoInfer;
        switch (idx) {
        case 0: mode = PointSnapMode::AutoInfer; break;
        case 1: mode = PointSnapMode::Endpoint; break;
        case 2: mode = PointSnapMode::Midpoint; break;
        case 3: mode = PointSnapMode::ArcCenter; break;
        case 4: mode = PointSnapMode::Quadrant; break;
        case 5: mode = PointSnapMode::FacePoint; break;
        default: mode = PointSnapMode::AutoInfer; break;
        }
        viewport3D_->setPointSnapMode(mode);
    });
    h->addWidget(snapCombo);

    // Vector Constructor (矢量方向构造器)
    auto* vectorLabel = new QLabel(QStringLiteral("矢量"), selectionBar_);
    h->addWidget(vectorLabel);
    auto* vecCombo = new QComboBox(selectionBar_);
    vecCombo->setToolTip("矢量方向构造器：用于拉伸、拔模、阵列与剖切法向控制");
    vecCombo->addItems({"+ZC", "-ZC", "+XC", "-XC", "+YC", "-YC", "所选面法向/边方向"});
    auto selectVector = [this](int idx) {
        const auto previous = activeVectorDir_;
        switch (idx) {
        case 0: activeVectorDir_ = {0.0, 0.0, 1.0}; break;
        case 1: activeVectorDir_ = {0.0, 0.0, -1.0}; break;
        case 2: activeVectorDir_ = {1.0, 0.0, 0.0}; break;
        case 3: activeVectorDir_ = {-1.0, 0.0, 0.0}; break;
        case 4: activeVectorDir_ = {0.0, 1.0, 0.0}; break;
        case 5: activeVectorDir_ = {0.0, -1.0, 0.0}; break;
        case 6: {
            std::vector<TopoRef> refs = viewport3D_ ? viewport3D_->currentSelection() : std::vector<TopoRef>{};
            if (refs.empty() && blockUiPanel_) refs = blockUiPanel_->slotRefsByIndex(0);
            const auto v = contextualDirection(refs, *partDoc_, assyDoc_.get(), currentWorkbench_);
            if (v.valid) {
                activeVectorDir_ = v.unitDir;
                setStatusPrompt(QString::fromStdString(v.summaryZh));
            } else {
                setStatusPrompt("请选择面、圆、边、基准轴或两个不同的点确定矢量");
            }
            break;
        }
        default: break;
        }
        if ((activeVectorDir_ - previous).lengthSq() > 1e-16 && blockUiPanel_ && blockUiPanel_->isCommandActive())
            onBlockUiPreviewChanged();
    };
    connect(vecCombo, &QComboBox::currentIndexChanged, this, selectVector);
    // Re-selecting the same entry should consume a newer viewport selection too.
    connect(vecCombo, &QComboBox::activated, this, [selectVector](int index) {
        if (index == 6) selectVector(index);
    });
    h->addWidget(vecCombo);

    auto* styleLabel = new QLabel(QStringLiteral("样式"), selectionBar_);
    h->addWidget(styleLabel);
    styleCombo_ = new QComboBox(selectionBar_);
    styleCombo_->addItem("带边着色", static_cast<int>(RenderStyleMode::ShadedWithEdges));
    styleCombo_->addItem("艺术外观", static_cast<int>(RenderStyleMode::ShadedOnly));
    styleCombo_->addItem("静态线框", static_cast<int>(RenderStyleMode::Wireframe));
    styleCombo_->addItem("淡化隐藏线框", static_cast<int>(RenderStyleMode::WireframeDimmedHidden));
    styleCombo_->addItem("半透明 (X-Ray)", static_cast<int>(RenderStyleMode::TranslucentXRay));
    styleCombo_->addItem("斑马纹分析", static_cast<int>(RenderStyleMode::ZebraAnalysis));
    styleCombo_->addItem("分析云图", static_cast<int>(RenderStyleMode::ScalarHeatmap));
    connect(styleCombo_, &QComboBox::currentIndexChanged, this, [this](int idx) {
        if (viewport3D_) viewport3D_->setRenderStyle(static_cast<RenderStyleMode>(styleCombo_->itemData(idx).toInt()));
    });
    h->addWidget(styleCombo_);

    auto* secCheck = sectionCheck_ = new QCheckBox("剖切", selectionBar_);
    auto* secSlider = new QSlider(Qt::Horizontal, selectionBar_);
    secSlider->setRange(-150, 150);
    secSlider->setValue(0);
    secSlider->setFixedWidth(82);
    secSlider->setToolTip(QStringLiteral("剖切平面偏置"));
    auto* offset = new QLabel(QStringLiteral("+0 mm"), selectionBar_);
    offset->setFont(ds::numericFont(ds::type::caption));
    offset->setFixedWidth(offset->fontMetrics().horizontalAdvance(QStringLiteral("+150 mm")) + 4);
    secSlider->setEnabled(false);
    connect(secCheck, &QCheckBox::toggled, this, [this, secSlider](bool on) {
        secSlider->setEnabled(on);
        if (viewport3D_) viewport3D_->setDynamicSectionEnabled(on, viewport3D_->sectionPlane());
    });
    connect(secSlider, &QSlider::valueChanged, this, [this, offset](int val) {
        offset->setText(QStringLiteral("%1%2 mm").arg(val >= 0 ? "+" : "").arg(val));
        if (!viewport3D_) return;
        if (blockUiPanel_->activeCommandId() == "UG_VIEW_SECTION_TOGGLE") {
            blockUiPanel_->setTextValue("offsetMm", QString::number(val));
            return;
        }
        auto plane = viewport3D_->sectionPlane();
        plane.origin = baseSectionOrigin_ + plane.zAxis.normalized() * static_cast<double>(val);
        viewport3D_->setDynamicSectionEnabled(viewport3D_->isDynamicSectionEnabled(), plane);
        if (blockUiPanel_->activeCommandId() == "UG_ANALYZE_SECTION_INERTIA" &&
            blockUiPanel_->enumIndex("sectionSource") == 1) onBlockUiPreviewChanged();
    });
    h->addWidget(secCheck);
    h->addWidget(secSlider);
    h->addWidget(offset);
    modelSelectionControls_ = {faceLabel, faceRuleCombo_, chainLabel, chainCombo_, vectorLabel, vecCombo,
                               secCheck, secSlider, offset};
    sketchSelectionControls_ = {snapLabel, snapCombo, styleLabel, styleCombo_};
    for (auto* combo : selectionBar_->findChildren<QComboBox*>()) {
        combo->setFixedHeight(ds::size::compactH);
        combo->setSizeAdjustPolicy(QComboBox::AdjustToContents);
    }
    for (auto* caption : {filterLabel, faceLabel, chainLabel, snapLabel, vectorLabel, styleLabel})
        caption->setFont(ds::uiFont(ds::type::caption));

    h->addStretch(1);

    auto* examples = new QToolButton(selectionBar_);
    examples->setText(QStringLiteral("工业样板工程"));
    examples->setAutoRaise(true);
    examples->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    examples->setIconSize({16, 16});
    setShellIcon(examples, CadIconId::AppGateway, themeMode_ == ThemeMode::HorizonDark);
    examples->setPopupMode(QToolButton::InstantPopup);
    auto* menu = new QMenu(examples);
    for (auto id : {"UG_DEMO_GEARBOX", "UG_DEMO_SHEETMETAL", "UG_DEMO_ASSEMBLY", "UG_DEMO_DRAWING"})
        menu->addAction(findChild<QAction*>(id));
    examples->setMenu(menu);
    h->addWidget(examples);
}

// ============================================================================
// Central Workspace (Gateway Welcome + 3D Modeling/Assy Workspace + 2D Drafting)
// ============================================================================
void MainWindow::setDisplayStyle(RenderStyleMode mode) {
    const QSignalBlocker guard(styleCombo_);
    styleCombo_->setCurrentIndex(styleCombo_->findData(static_cast<int>(mode)));
    viewport3D_->setRenderStyle(mode);
}

void MainWindow::acceptCollectorPick(const TopoRef& ref, bool multi) {
    auto* panel = blockUiPanel_;
    auto* col = panel->activeCollector();
    if (!col || !panel->isCommandActive()) return;
    const auto& command = panel->activeCommandId();
    const auto& key = col->slotKey();
    if (col->isAdaptiveDirection()) {
        if (col->pendingSecondPoint() && ref.isDirectionPoint()) {
            const TopoRef pair[]{col->selectedRefs().front(), ref};
            if (!contextualDirection(pair, *partDoc_, assyDoc_.get(), currentWorkbench_).valid) {
                panel->setStatusBanner("两点重合，请选择另一个不同的点作为终点", true);
                return;
            }
        }
        col->addOrToggleRef(ref);
    } else if (isSketchPlacement(command)) {
        if (key == "originRef") {
            if (ref.kind == SubshapeKind::Vertex || ref.kind == SubshapeKind::Edge)
                col->setSelectedRefs({ref});
            return;
        }
        col->setSelectedRefs({ref});
        const bool valid = key == "pathEdge"
            ? evaluateSketchPlacement(*partDoc_, json{{"pathPercent", "0"}}, {ref}).ok()
            : pickedPlane(*partDoc_, ref).has_value();
        if (valid) panel->activateCollector("refDirection");
    } else if (command == "UG_DATUM_AXIS") {
        const auto first = panel->collectorRefs("ref1");
        const bool secondPoint = key == "ref2" && !first.empty() && first.front().isDirectionPoint() && ref.isDirectionPoint();
        const bool secondPlane = key == "ref2" && !first.empty() && !first.front().isDirectionPoint() &&
                                 !ref.isDirectionPoint() && pickedPlane(*partDoc_, first.front()) && pickedPlane(*partDoc_, ref);
        if (secondPoint || secondPlane) {
            const TopoRef pair[]{first.front(), ref};
            if (!datumAxisFromRefs(*partDoc_, pair).valid) {
                panel->setStatusBanner(secondPoint ? "两点重合，请选择另一个不同的点作为终点" : "两平面平行，请选择相交平面", true);
                return;
            }
            col->setSelectedRefs({ref});
            panel->activateCollector("ref1");
        } else {
            if (!panel->collectorRefs("ref2").empty()) {
                panel->activateCollector("ref2");
                panel->activeCollector()->clearRefs();
            }
            panel->activateCollector("ref1");
            panel->activeCollector()->setSelectedRefs({ref});
            if (ref.isDirectionPoint() || pickedPlane(*partDoc_, ref)) panel->activateCollector("ref2");
        }
    } else if (panel == measurePanel_ && col->allowMultiple() && !multi) {
        auto selected = col->selectedRefs();
        std::erase_if(selected, [&](const auto& prior) { return sameRefIdentity(prior, ref); });
        selected.push_back(ref);
        col->setSelectedRefs(selected);
    } else col->addOrToggleRef(ref);
}

void MainWindow::setupCentralWorkspace() {
    centralStack_ = new QStackedWidget(this);

    setupGatewayWelcomePage();

    auto* mainWorkspace = new QSplitter(Qt::Horizontal, centralStack_);
    mainWorkspace->setChildrenCollapsible(false);

    setupLeftResourceBar();
    mainWorkspace->addWidget(resourceTabs_);

    blockUiPanel_ = new BlockUiDialogPanel(mainWorkspace);
    blockUiPanel_->setMinimumWidth(330);
    blockUiPanel_->setMaximumWidth(390);
    blockUiPanel_->setVisible(false);
    auto* previewTimer = new QTimer(blockUiPanel_);
    previewTimer->setSingleShot(true);
    connect(previewTimer, &QTimer::timeout, this, [this] {
        const auto& command = blockUiPanel_->activeCommandId();
        if (modelingPanelKind(command) || command == "UG_SMD_PREFERENCES") onBlockUiPreviewChanged();
    });
    connect(blockUiPanel_, &BlockUiDialogPanel::parametersChanged, this, [this, previewTimer] {
        const auto& command = blockUiPanel_->activeCommandId();
        if (!suppressPromptsForTests_ && (modelingPanelKind(command) || command == "UG_SMD_PREFERENCES")) previewTimer->start(100);
        else onBlockUiPreviewChanged();
    });
    connect(blockUiPanel_, &BlockUiDialogPanel::okRequested, this, [this]() { onBlockUiCommit(false); });
    connect(blockUiPanel_, &BlockUiDialogPanel::applyRequested, this, [this]() { onBlockUiCommit(true); });
    connect(blockUiPanel_, &BlockUiDialogPanel::cancelRequested, this, &MainWindow::onBlockUiCancel);
    mainWorkspace->addWidget(blockUiPanel_);

    auto* viewportStack = new QStackedWidget(mainWorkspace);
    viewportStack->setObjectName("ViewportCanvasStack");

    viewport3D_ = new Viewport3D(viewportStack);
    viewport3D_->installEventFilter(this);
    connect(viewport3D_, &Viewport3D::assemblyComponentDoubleClicked, this, &MainWindow::activateWorkPart);
    connect(viewport3D_, &Viewport3D::datumCsysDoubleClicked, this, [this](SafeTag datumFeatureTag) {
        if (viewport3D_->isInSketchTask()) return;
        openBlockUiForCommand("UG_DATUM_CSYS", currentWorkbench_ == AppWorkbench::Assemblies ? kNullTag : datumFeatureTag);
    });
    viewport3D_->setPartDocument(partDoc_.get());
    connect(viewport3D_, &Viewport3D::nurbsPoleMoved, this,
            [this](int, int, const Vec3&, const NurbsControlGrid& grid) {
        if (blockUiPanel_->activeCommandId() != "UG_SURF_POLE_EDIT") return;
        const auto& doc = modelingEditInputs_ ? *modelingEditInputs_ : *partDoc_;
        const auto* body = doc.findBody(poleBodyTag_);
        if (!body) return;
        auto surface = CurveSurfaceOps::updateFaceFromNurbsPoles(body->brep, poleFaceIndex_, grid);
        if (surface.ok()) viewport3D_->setPreviewBody(*surface.value);
        else {
            viewport3D_->clearPreviewBody();
            blockUiPanel_->setStatusBanner(QString::fromStdString(surface.message), true);
        }
    });

    draftingCanvas_ = new DraftingCanvas(viewportStack);
    draftingCanvas_->setSheet(&activeSheet());
    draftingCanvas_->setSourceDocuments(partDoc_.get(), assyDoc_.get());

    viewportStack->addWidget(viewport3D_);    // index 0
    viewportStack->addWidget(draftingCanvas_); // index 1
    mainWorkspace->addWidget(viewportStack);

    mainWorkspace->setStretchFactor(0, 0);
    mainWorkspace->setStretchFactor(1, 0);
    mainWorkspace->setStretchFactor(2, 1);
    mainWorkspace->setSizes({316, 330, 954});
    featurePanel_ = blockUiPanel_;
    measurePanel_ = new BlockUiDialogPanel(mainWorkspace);
    measurePanel_->setMinimumWidth(330);
    measurePanel_->setMaximumWidth(390);
    measurePanel_->hide();
    mainWorkspace->insertWidget(2, measurePanel_);
    measureController_ = std::make_unique<MeasureController>(this, measurePanel_, viewport3D_);
    connect(measurePanel_, &BlockUiDialogPanel::parametersChanged, this, &MainWindow::updateMeasurePanelAndOverlay);
    connect(measurePanel_, &BlockUiDialogPanel::okRequested, this, [this] { onBlockUiCommit(false); });
    connect(measurePanel_, &BlockUiDialogPanel::applyRequested, this, [this] { onBlockUiCommit(true); });
    connect(measurePanel_, &BlockUiDialogPanel::cancelRequested, this, &MainWindow::onBlockUiCancel);
    for (auto* panel : {measurePanel_, featurePanel_}) {
        connect(panel, &BlockUiDialogPanel::constructSlotsUpdated, viewport3D_, &Viewport3D::setConstructionHighlights);
        connect(panel, &BlockUiDialogPanel::directionSelectionChanged, viewport3D_, &Viewport3D::setCurrentSelection);
    }
    connect(measurePanel_, &BlockUiDialogPanel::collectorSlotsUpdated, viewport3D_, &Viewport3D::setDualSlotHighlights);
    connect(viewport3D_, &Viewport3D::importCancelRequested, this, &MainWindow::cancelPendingImport);
    connect(viewport3D_, &Viewport3D::importErrorDetailsRequested, this, [this](const QString& error) {
        showTextReport("导入详情", error);
    });

    centralStack_->addWidget(mainWorkspace); // index 1

    connect(viewport3D_, &Viewport3D::deleteShortcutPressed, this, [this] {
        // The viewport handles picked sketch entities before it emits this signal.
        if (!viewport3D_->isInSketchTask()) executeCommand("UG_EDIT_DELETE");
    });
    connect(viewport3D_, &Viewport3D::datumDisplayVisibilityChanged, this, [this] {
        // A manual change during placement supersedes our temporary visibility.
        winState(this).priorSketchDatumVisibility.reset();
    });
    connect(blockUiPanel_, &BlockUiDialogPanel::collectorActivatedEx, this, [this](const QString& key) {
        if (isSketchPlacement(blockUiPanel_->activeCommandId())) viewport3D_->setSketchPlacementCollector(key);
    });
    connect(viewport3D_, &Viewport3D::datumPlanePicked, this, [this](SafeTag tag, const CoordinateSystem& frame) {
        const auto ref = datumPlaneRef(*partDoc_, tag, frame);
        viewport3D_->setCurrentSelection({ref});
        acceptCollectorPick(ref);
    });
    connect(viewport3D_, &Viewport3D::sketchRegionPicked, this, [this](SafeTag tag, int id, bool additive) {
        auto* panel = blockUiPanel_;
        if (panel->activeCommandId() != "UG_MODELING_EXTRUDED_FEATURE" &&
            panel->activeCommandId() != "UG_MODELING_REVOLVED_FEATURE") return;
        auto* combo = panel->findChild<QComboBox*>("sketchIdx");
        if (!combo) return;
        int index = combo->findData(QVariant::fromValue<qulonglong>(tag));
        if (index < 0) return;
        QStringList ids;
        if (additive && combo->currentIndex() == index)
            ids = panel->textValue("sketchRegionIds").split(',', Qt::SkipEmptyParts);
        for (auto& token : ids) token = token.trimmed();
        QString picked = QString::number(id);
        if (additive && ids.contains(picked)) ids.removeAll(picked);
        else ids << picked;
        {
            QSignalBlocker updating(panel);
            QSignalBlocker changingSketch(combo);
            combo->setCurrentIndex(index);
            if (auto* col = panel->findChild<SelectionCollectorWidget*>("profile3DRefs")) col->clearRefs();
            panel->setTextValue("sketchRegionIds", ids.join(','));
        }
        viewport3D_->setDualSlotHighlights(panel->slotRefsByIndex(0), panel->slotRefsByIndex(1));
        onBlockUiPreviewChanged();
    });
    connect(viewport3D_, &Viewport3D::wcsFrameChanged, this, [this](const CoordinateSystem& frame) {
        if (blockUiPanel_ && blockUiPanel_->isCommandActive() &&
            blockUiPanel_->activeCommandId() == QStringLiteral("UG_DATUM_CSYS")) {
            if (winState(this).csysSyncingGuard) return;
            winState(this).csysSyncingGuard = true;
            winState(this).csysBaseFrame = frame;
            winState(this).csysAxisAdjust = RigidTransform::identity();
            {
                QSignalBlocker blk(blockUiPanel_);
                blockUiPanel_->setTextValue("ox", QString::number(frame.origin.x, 'f', 3));
                blockUiPanel_->setTextValue("oy", QString::number(frame.origin.y, 'f', 3));
                blockUiPanel_->setTextValue("oz", QString::number(frame.origin.z, 'f', 3));
                blockUiPanel_->setTextValue("offsetZMm", QStringLiteral("0.0"));
                blockUiPanel_->setTextValue("rotZDeg", QStringLiteral("0.0"));
            }
            onBlockUiPreviewChanged();
            winState(this).csysSyncingGuard = false;
            return;
        }
        if (currentWorkbench_ == AppWorkbench::Assemblies) {
            if (assyDoc_) assyDoc_->setReferenceCsys(frame);
        } else {
            partDoc_->setWcs(frame);
        }
    });
    connect(viewport3D_, &Viewport3D::middleButtonClicked, this, [this] {
        if (!blockUiPanel_->isCommandActive()) return;
        blockUiPanel_->advanceOrConfirm();
    });
    connect(viewport3D_, &Viewport3D::escapeIdle, this, [this] {
        if (blockUiPanel_->isCommandActive()) onBlockUiCancel();
    });
    connect(viewport3D_, &Viewport3D::selectionClearRequested, this, [this] {
        if (auto* collector = blockUiPanel_->activeCollector()) collector->clearRefs();
    });
    auto showCue = [this](const StepCueState& cue) {
        const auto& command = blockUiPanel_->activeCommandId();
        const auto* col = blockUiPanel_->activeCollector();
        const bool profile = command == "UG_MODELING_EXTRUDED_FEATURE" || command == "UG_MODELING_REVOLVED_FEATURE";
        viewport3D_->setModelSketchRegionPickingAllowed(command.isEmpty() ||
            (profile && (!col || col->slotKey() == "profile3DRefs")));
        viewport3D_->setAdaptiveDirectionPicking(col && (col->isAdaptiveDirection() || command == "UG_DATUM_AXIS"));
        viewport3D_->setCursorPrompt(cue.stepIndex > 0 && !cue.ready
            ? QStringLiteral("%1 (%2/%3)").arg(cue.instruction).arg(cue.stepIndex).arg(cue.stepCount) : QString());
        QStringList parts;
        if (!cue.instruction.isEmpty()) parts << cue.instruction;
        if (!cue.nextHint.isEmpty()) parts << cue.nextHint;
        setStatusPrompt(parts.isEmpty() ? QStringLiteral("就绪") : parts.join(QStringLiteral(" · ")).remove('[').remove(']'));
    };
    connect(blockUiPanel_, &BlockUiDialogPanel::stepCueChanged, this, showCue);
    connect(measurePanel_, &BlockUiDialogPanel::stepCueChanged, this, showCue);
    connect(viewport3D_, &Viewport3D::radialCommandTriggered, this, [this](const QString& id) {
        if (id == "UG_ANALYSIS_MEASURE") executeCommand("UG_ANALYZE_MEASURE");
        else if (id == "UG_VIEW_SECTIONING") executeCommand("UG_VIEW_SECTION_TOGGLE");
        else if (id == "UG_SKETCH_CONSTRAINTS") executeCommand("UG_SKETCH_CONSTRAINT");
        else executeCommand(id);
    });
    connect(viewport3D_, &Viewport3D::contextMenuRequestedAt, this,
            [this](const QPoint& position, const std::optional<PickHit>& hit) {
        if (suppressPromptsForTests_) return;
        QMenu menu(this);
        auto add = [&](const char* id, const QString& label = {}) {
            const auto* cmd = CommandRegistry::findById(id);
            if (!cmd) return;
            QString text = label.isEmpty() ? cmd->titleZh : label;
            if (!cmd->shortcut.isEmpty()) text += "\t" + cmd->shortcut;
            menu.addAction(VectorIcons::icon(cmd->icon), text, this, [this, id] { executeCommand(id); });
        };
        if (currentWorkbench_ == AppWorkbench::SketchTask) {
            add("UG_SKETCH_TOGGLE_REFERENCE", "切换实线/参考构造线");
            add("UG_SKETCH_MAKE_CORNER");
            add("UG_SKETCH_QUICK_EXTEND");
            for (auto id : {"UG_SKETCH_PROFILE", "UG_SKETCH_LINE", "UG_SKETCH_CIRCLE", "UG_SKETCH_ARC",
                            "UG_SKETCH_QUICK_TRIM", "UG_SKETCH_CONSTRAINT", "UG_SKETCH_DIMENSION", "UG_SKETCH_FINISH"}) add(id);
        } else if (hit) {
            if (currentWorkbench_ == AppWorkbench::Assemblies && hit->componentInstanceTag != kNullTag) {
                const SafeTag instTag = hit->componentInstanceTag;
                menu.addAction(VectorIcons::icon(CadIconId::AppModeling, themeMode_ == ThemeMode::HorizonDark),
                               QStringLiteral("设为工作部件进入原位建模"), this, [this, instTag] {
                    activateWorkPart(instTag);
                });
                menu.addAction(VectorIcons::icon(CadIconId::UiDocPart, themeMode_ == ThemeMode::HorizonDark),
                               QStringLiteral("在独立标签页打开零件建模"), this, [this, instTag] {
                    openComponentOrSubAssemblyInNewPartTab(instTag);
                });
                menu.addSeparator();
            } else if (parentPartDoc_ != nullptr) {
                menu.addAction(VectorIcons::icon(CadIconId::AppAssembly, themeMode_ == ThemeMode::HorizonDark),
                               QStringLiteral("返回总成装配"), this, [this] {
                    activateWorkPart(kNullTag);
                });
                menu.addSeparator();
            }
            add("UG_ANALYZE_MEASURE");
            add("UG_DATUM_CSYS", "设置 / 移动基准坐标系…");
            add("UG_EDIT_OBJECT_DISPLAY", "单面与对象着色");
            add("UG_EDIT_MOVE_OBJECT");
            add("UG_SKETCH_CREATE", "在此平面新建草图");
            add("UG_MODELING_BLENDS_EDGE");
            add("UG_MODELING_CHAMFER_FEATURE");
            add("UG_ADM_DELETE_FACE", "删除面愈合");
            add("UG_WCS_ORIENT");
            add("UG_EDIT_BLANK_SELECTED");
            add("UG_INFO_OBJECT");
            add("UG_EDIT_DELETE", "删除 (Delete)");
        } else {
            if (parentPartDoc_ != nullptr) {
                menu.addAction(VectorIcons::icon(CadIconId::AppAssembly, themeMode_ == ThemeMode::HorizonDark),
                               QStringLiteral("返回总成装配"), this, [this] {
                    activateWorkPart(kNullTag);
                });
                menu.addSeparator();
            }
            add("UG_DATUM_CSYS", "设置 / 移动基准坐标系…");
            for (auto id : {"UG_VIEW_FIT", "UG_VIEW_SNAP_ORTHO", "UG_VIEW_TRIMETRIC", "UG_VIEW_ISOMETRIC",
                            "UG_VIEW_SHADED_EDGES", "UG_VIEW_WIREFRAME_DIMMED", "UG_VIEW_SECTION_TOGGLE",
                            "UG_EDIT_UNBLANK_ALL_OF_PART", "UG_EDIT_UNDO", "UG_TOOLS_REPEAT_LAST_COMMAND"}) add(id);
        }
        menu.exec(position);
    });
    // Slot 1 Amber (#D97706) and Slot 2 Bamboo (#2F855A) highlights in the viewport.
    connect(blockUiPanel_, &BlockUiDialogPanel::collectorSlotsUpdated,
            viewport3D_, &Viewport3D::setDualSlotHighlights);

    const auto syncPickOwner = [this](const TopoRef& ref) {
        if (ref.componentInstanceTag == kNullTag) {
            if (currentWorkbench_ == AppWorkbench::Modeling)
                selectNavigatorRow(partNavTree_, ref.bodyFeatureTag);
            return;
        }
        syncAssemblyNavigatorToComponent(ref.componentInstanceTag);
        if (blockUiPanel_->activeCommandId() == QStringLiteral("UG_ASSY_MOVE_COMPONENT")) {
            auto* combo = blockUiPanel_->findChild<QComboBox*>("compIdx");
            if (!combo) return;
            const int index = combo->findData(QVariant::fromValue<qulonglong>(ref.componentInstanceTag));
            if (index >= 0) combo->setCurrentIndex(index);
        }
    };

    // A box sends both the complete selection and per-entity notifications.
    connect(viewport3D_, &Viewport3D::entityPicked, this, [this, syncPickOwner](const TopoRef& ref, bool multi) {
        if (viewport3D_->isDispatchingBoxPicks()) return;
        syncPickOwner(ref);
        acceptCollectorPick(ref, multi);
    });

    // Rubber-Band Box Selection -> Multi-Collectors!
    connect(viewport3D_, &Viewport3D::boxSelectionCompleted,
            this, [this, syncPickOwner](const std::vector<TopoRef>& refs, bool additive) {
        if (refs.empty()) return;
        const auto picked = std::find_if(refs.rbegin(), refs.rend(), [](const TopoRef& ref) {
            return ref.componentInstanceTag != kNullTag;
        });
        syncPickOwner(picked != refs.rend() ? *picked : refs.back());
        if (!blockUiPanel_->isCommandActive()) return;
        auto* col = blockUiPanel_->activeCollector();
        if (!col) return;

        if (col->isAdaptiveDirection() || isSketchPlacement(blockUiPanel_->activeCommandId()) ||
            blockUiPanel_->activeCommandId() == "UG_DATUM_AXIS") {
            acceptCollectorPick(refs.front());
            if (refs.size() == 2 && refs[0].isDirectionPoint() && refs[1].isDirectionPoint() &&
                (col->pendingSecondPoint() || blockUiPanel_->activeCommandId() == "UG_DATUM_AXIS"))
                acceptCollectorPick(refs[1]);
            return;
        }
        std::vector<TopoRef> matching;
        for (const auto& r : refs) {
            if (col->expectedKind() == SubshapeKind::Solid || r.kind == col->expectedKind()) {
                matching.push_back(r);
            }
        }
        const std::vector<TopoRef>& chosen = matching.empty() ? refs : matching;

        if (col->allowMultiple()) {
            std::vector<TopoRef> merged = additive ? col->selectedRefs() : std::vector<TopoRef>{};
            for (const auto& r : chosen) {
                const bool exists = std::any_of(merged.begin(), merged.end(), [&](const TopoRef& e) {
                    return sameRefIdentity(e, r);
                });
                if (!exists) merged.push_back(r);
            }
            col->setSelectedRefs(merged);
        } else {
            col->addOrToggleRef(chosen.front());
        }
    });

    // Sketch Constraint Entity Picking -> Live Update in UG_SKETCH_CONSTRAINT Panel
    connect(viewport3D_, &Viewport3D::sketchConstraintEntitiesPicked,
            this, [this](const std::vector<std::pair<int, bool>>& picked) {
        if (blockUiPanel_->isCommandActive() &&
            blockUiPanel_->activeCommandId() == QStringLiteral("UG_SKETCH_CONSTRAINT")) {
            updateSketchConstraintPanel(picked);
        }
    });

    moveClashTimer_ = new QTimer(this);
    moveClashTimer_->setSingleShot(true);
    connect(moveClashTimer_, &QTimer::timeout, this, [this] {
        if (blockUiPanel_->activeCommandId() != "UG_ASSY_MOVE_COMPONENT" ||
            !blockUiPanel_->boolValue("liveClashCheck")) return;
        std::vector<BrepBody> clashes;
        try {
            for (const auto& p : assyDoc_->runInterferenceCheck())
                if (p.interferes) clashes.push_back(p.interferenceVolumeBody);
        } catch (const std::exception& ex) {
            blockUiPanel_->setInfoBoxHtml("moveClashHtml", "干涉检查失败 · " + QString::fromUtf8(ex.what()).toHtmlEscaped());
            return;
        }
        viewport3D_->setInterferenceBodies(clashes);
        blockUiPanel_->setInfoBoxHtml("moveClashHtml", clashes.empty()
            ? QStringLiteral("未检测到碰撞干涉")
            : QStringLiteral("检测到 %1 处碰撞干涉（视口中已标红）").arg(clashes.size()));
    });
    connect(viewport3D_, &Viewport3D::assemblyComponentMoved, this,
            [this](SafeTag instanceTag, const RigidTransform& rawPose) {
        auto& state = winState(this);
        if (blockUiPanel_->activeCommandId() != "UG_ASSY_MOVE_COMPONENT" || instanceTag != state.moveTarget) return;
        auto* comp = assyDoc_->findComponent(instanceTag);
        if (!comp) return;
        if (comp->fixed || assyDoc_->isEffectivelySuppressed(*comp)) {
            comp->transform = state.dragStartLocal;
            return;
        }
        // The viewport emits deltaWorld * dragStartLocal for each mouse move.
        const auto parent = assyDoc_->parentDesignWorldTransform(*comp);
        auto delta = rawPose.compose(state.dragStartLocal.inverse());
        if (assyDoc_->isExplodedViewActive() && comp->parentComponentTag) {
            // The triad removes the leaf offset only. Rebase the pivot for exploded ancestors.
            const auto shift = assyDoc_->displayWorldTransform(*comp).trans -
                               assyDoc_->designWorldTransform(*comp).trans - comp->explosionOffset;
            delta = RigidTransform::translation(-shift).compose(delta).compose(RigidTransform::translation(shift));
        }
        comp->transform = parent.inverse().compose(delta).compose(parent).compose(state.dragStartLocal);
        syncMoveComponentFields(instanceTag);
        scheduleMoveInterferenceCheck();
        viewport3D_->update();
    });

    connect(viewport3D_, &Viewport3D::partBodyMoveDragged, this, [this](SafeTag, const RigidTransform& delta) {
        if (blockUiPanel_->activeCommandId() != "UG_EDIT_MOVE_OBJECT") return;
        onBlockUiPreviewChanged();
        setStatusPrompt(QString("动态移动 ΔX %1  ΔY %2  ΔZ %3 mm")
            .arg(delta.trans.x).arg(delta.trans.y).arg(delta.trans.z));
    });

    connect(viewport3D_, &Viewport3D::manipulatorDragged, this, [this](const QString& key, double newVal) {
        if (blockUiPanel_->isCommandActive() && !key.isEmpty()) {
            blockUiPanel_->setTextValue(key, QString::number(newVal, 'f', 2));
            onBlockUiPreviewChanged();
        }
    });
    connect(viewport3D_, &Viewport3D::sketchModified, this, [this](const SketchSolveReport& rep) {
        const auto text = QString::fromStdString(rep.statusTextZh);
        dofOrInfoStatusLabel_->setText(text);
        dofOrInfoStatusLabel_->setToolTip(text);
    });
    connect(viewport3D_, &Viewport3D::cursorWorldCoordinatesChanged, this, [this](const Vec3& p) {
        coordsStatusLabel_->setText(
            QStringLiteral("XC %1   YC %2   ZC %3 mm")
                .arg(p.x, 0, 'f', 2)
                .arg(p.y, 0, 'f', 2)
                .arg(p.z, 0, 'f', 2));
    });
    connect(viewport3D_, &Viewport3D::statusPromptRequested, this, [this](const QString& msg) {
        setStatusPrompt(msg);
    });
    connect(draftingCanvas_, &DraftingCanvas::statusMessage, this, [this](const QString& msg) {
        setStatusPrompt(msg);
    });
}

void MainWindow::setupGatewayWelcomePage() {
    gatewayScroll_ = new QScrollArea(centralStack_);
    gatewayScroll_->setObjectName("GatewayScroll");
    gatewayScroll_->setWidgetResizable(true);
    gatewayScroll_->setFrameShape(QFrame::NoFrame);
    auto* wrapper = new QWidget(gatewayScroll_);
    wrapper->setObjectName("GatewayWindow");
    auto* center = new QHBoxLayout(wrapper);
    center->setContentsMargins(24, 16, 24, 12);
    auto* page = new QWidget(wrapper);
    page->setMaximumWidth(1180);
    center->addStretch(1);
    center->addWidget(page, 1000);
    center->addStretch(1);
    gatewayScroll_->setWidget(wrapper);
    auto* layout = new QVBoxLayout(page);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(12);

    auto image = [this](CadIconId glyph, int size, QWidget* parent) {
        auto* label = new QLabel(parent);
        label->setProperty("shellPixmap", static_cast<int>(glyph));
        label->setProperty("glyphSize", size);
        label->setPixmap(VectorIcons::pixmap(glyph, size, devicePixelRatioF(), themeMode_ == ThemeMode::HorizonDark));
        return label;
    };
    auto* heroCard = new GatewayHeroCard(themeMode_, page);
    auto* hero = new QHBoxLayout(heroCard);
    hero->setContentsMargins(20, 14, 20, 14);
    hero->setSpacing(14);
    auto* emblem = image(CadIconId::AppLogo, 44, heroCard);
    emblem->setObjectName("GatewayEmblem");
    emblem->setFixedSize(44, 44);
    hero->addWidget(emblem, 0, Qt::AlignVCenter);
    auto* headline = new QVBoxLayout();
    headline->setSpacing(ds::space::xs);
    auto* title = new QLabel(QStringLiteral("欢迎使用 睿构三维 CAD %1").arg(brand::version()), heroCard);
    title->setObjectName("GatewayHero");
    title->setFont(ds::uiFont(18, QFont::DemiBold));
    headline->addWidget(title);
    auto* sub = new ElidedLabel(QStringLiteral("参数化三维建模、钣金、装配与国标工程图一体化的机械设计平台。从一张草图开始，或打开已有项目继续工作。"), heroCard);
    sub->setObjectName("GatewayCaption");
    sub->setFont(ds::uiFont(8.5));
    headline->addWidget(sub);
    hero->addLayout(headline, 1);
    auto* open = new QPushButton(QStringLiteral("打开…  Ctrl+O"), heroCard);
    open->setProperty("primary", true);
    connect(open, &QPushButton::clicked, this, [this] { executeCommand("UG_FILE_OPEN"); });
    hero->addWidget(open);
    auto* import = new QPushButton(QStringLiteral("导入 STEP"), heroCard);
    connect(import, &QPushButton::clicked, this, [this] { executeCommand("UG_FILE_IMPORT_STEP"); });
    hero->addWidget(import);
    auto* creo = new QPushButton(QStringLiteral("Creo 文件夹"), heroCard);
    connect(creo, &QPushButton::clicked, this, [this] { executeCommand("UG_FILE_OPEN_CREO_FOLDER"); });
    hero->addWidget(creo);
    layout->addWidget(heroCard);

    recoveryBanner_ = new QFrame(page);
    recoveryBanner_->setObjectName("GatewayRecovery");
    auto* banner = new QHBoxLayout(recoveryBanner_);
    banner->setContentsMargins(12, 4, 12, 4);
    banner->addWidget(image(CadIconId::UiStatusWarning, 20, recoveryBanner_));
    banner->addWidget(new QLabel(QStringLiteral("检测到上次工作区的恢复快照"), recoveryBanner_), 1);
    auto* recover = new QPushButton(QStringLiteral("恢复上次工作区"), recoveryBanner_);
    banner->addWidget(recover);
    auto* discard = new QPushButton(QStringLiteral("放弃快照"), recoveryBanner_);
    banner->addWidget(discard);
    connect(discard, &QPushButton::clicked, this, [this] {
        if (suppressPromptsForTests_ || ownsRecoverySnapshot_) return;
        if (QMessageBox::warning(this, "放弃恢复快照", "永久删除上次工作区的恢复快照吗？",
            QMessageBox::Discard | QMessageBox::Cancel, QMessageBox::Cancel) != QMessageBox::Discard) return;
        WorkspaceArchive::clearWorkspaceRecoverySnapshot();
        refreshGatewayFiles();
        if (hasDirtyTabs()) recoveryTimer_->start();
    });
    layout->addWidget(recoveryBanner_);
    connect(recover, &QPushButton::clicked, this, [this] {
        if (ownsRecoverySnapshot_ || !confirmWorkspaceReplacement()) return;
        WorkspaceBundle bundle;
        std::string error;
        if (WorkspaceArchive::recoverWorkspaceSnapshot(bundle, "", &error) &&
            restoreWorkspace(std::move(bundle), &error)) {
            currentWorkspacePath_.clear();
            ownsRecoverySnapshot_ = true;
            std::fill(tabDirty_.begin(), tabDirty_.end(), true);
            refreshDocTabDecorations();
            refreshGatewayFiles();
            setStatusPrompt("已恢复未保存的工作区，请另存为 .rgcad 工程。");
        } else {
            setStatusPrompt(QString::fromStdString(error));
        }
    });
    auto heading = [&](const QString& text) {
        auto* label = new QLabel(text, page);
        label->setObjectName("GatewaySection");
        label->setFont(ds::uiFont(11, QFont::DemiBold));
        return label;
    };
    layout->addWidget(heading(QStringLiteral("新建")));
    auto* templates = new QHBoxLayout();
    layout->addLayout(templates);
    auto addTemplate = [&](CadIconId glyph, const QString& name, const QString& description, std::function<void()> create) {
        templates->addWidget(new GatewayCard(glyph, name, description, {}, themeMode_, std::move(create), page), 1);
    };
    addTemplate(CadIconId::AppModeling, QStringLiteral("三维零件"), QStringLiteral("参数化实体与特征历史"),
                [this] { createNewPartTab(); });
    addTemplate(CadIconId::AppSheetMetal, QStringLiteral("钣金零件"), QStringLiteral("1.5 mm 冷轧钢板 · K = 0.44"), [this] {
        createNewPartTab("sheet_metal_1");
        switchWorkbench(AppWorkbench::SheetMetal);
        executeCommand("UG_SMD_TAB");
    });
    addTemplate(CadIconId::AppAssembly, QStringLiteral("装配总成"), QStringLiteral("多部件配合与标准件重用"),
                [this] { createNewAssemblyTab(); });
    addTemplate(CadIconId::AppDrafting, QStringLiteral("国标工程图"), QStringLiteral("GB A3 图框与标题栏"), [this] {
        createNewDrawingTab();
        executeCommand("UG_DRAFT_AUTO_3VIEW");
    });

    layout->addWidget(heading(QStringLiteral("工业样板")));
    auto* demos = new QHBoxLayout();
    layout->addLayout(demos);
    auto showcase = [&](CadIconId glyph, const QString& name, const QStringList& tags, const QString& command) {
        demos->addWidget(new GatewayCard(glyph, name, {}, tags, themeMode_, [this, command] { executeCommand(command); }, page), 1);
    };
    showcase(CadIconId::Extrude, QStringLiteral("精密减速器壳体"),
             {QStringLiteral("参数化"), QStringLiteral("孔系"), QStringLiteral("抽壳")}, "UG_DEMO_GEARBOX");
    showcase(CadIconId::SmdFlatPattern, QStringLiteral("电控机箱钣金外壳"),
             {QStringLiteral("弯边"), QStringLiteral("通风槽"), QStringLiteral("展开")}, "UG_DEMO_SHEETMETAL");
    showcase(CadIconId::ReuseGear, QStringLiteral("齿轮法兰轴系装配"),
             {QStringLiteral("齿轮"), QStringLiteral("轴承"), QStringLiteral("爆炸图")}, "UG_DEMO_ASSEMBLY");
    showcase(CadIconId::DraftSectionView, QStringLiteral("国标 A3 工程图"),
             {QStringLiteral("三视图"), QStringLiteral("全剖"), QStringLiteral("公差")}, "UG_DEMO_DRAWING");

    auto* recentHeading = new QHBoxLayout();
    recentHeading->addWidget(heading(QStringLiteral("最近文件")), 1);
    allRecentFilesButton_ = new QToolButton(page);
    allRecentFilesButton_->setObjectName("GatewayAllRecentFiles");
    allRecentFilesButton_->setText(QStringLiteral("全部…"));
    allRecentFilesButton_->setAccessibleName(QStringLiteral("全部最近文件"));
    allRecentFilesButton_->setAutoRaise(true);
    allRecentFilesButton_->setPopupMode(QToolButton::InstantPopup);
    auto* allFiles = new QMenu(allRecentFilesButton_);
    allFiles->setToolTipsVisible(true);
    allRecentFilesButton_->setMenu(allFiles);
    recentHeading->addWidget(allRecentFilesButton_);
    layout->addLayout(recentHeading);
    recentFiles_ = new QListWidget(page);
    recentFiles_->setFocusPolicy(Qt::NoFocus);
    recentFiles_->setViewMode(QListView::IconMode);
    recentFiles_->setResizeMode(QListView::Adjust);
    recentFiles_->setMovement(QListView::Static);
    recentFiles_->setWrapping(false);
    recentFiles_->setGridSize({280, 64});
    recentFiles_->setFixedHeight(76);
    layout->addWidget(recentFiles_);
    auto openRecent = [this](QListWidgetItem* item) { openDocumentPath(item->data(Qt::UserRole).toString()); };
    connect(recentFiles_, &QListWidget::itemClicked, this, openRecent);
    recentEmpty_ = new QFrame(page);
    recentEmpty_->setObjectName("GatewayEmpty");
    auto* empty = new QHBoxLayout(recentEmpty_);
    empty->addWidget(image(CadIconId::UiDocPart, 32, recentEmpty_));
    empty->addWidget(new QLabel(QStringLiteral("尚无最近文件 · 从上方模板开始"), recentEmpty_), 1);
    layout->addWidget(recentEmpty_);

    auto* guideTitle = new QHBoxLayout;
    guideTitle->addWidget(heading(QStringLiteral("30 秒上手")));
    guideTitle->addStretch();
    auto* copyright = new QLabel(page);
    copyright->setObjectName("GatewayCopyright");
    copyright->setTextFormat(Qt::RichText);
    copyright->setOpenExternalLinks(false);
    connect(copyright, &QLabel::linkActivated, this, [this] { AboutDialog(themeMode_, this).exec(); });
    guideTitle->addWidget(copyright);
    layout->addLayout(guideTitle);
    auto* guide = new QFrame(page);
    guide->setObjectName("GatewayGuide");
    auto* keys = new QGridLayout(guide);
    keys->setContentsMargins(12, 6, 12, 6);
    keys->setVerticalSpacing(4);
    const QList<QPair<QString, QString>> gestures = {
        {"MB1", QStringLiteral("选择对象")}, {"MB2", QStringLiteral("拖动旋转 · 单击推进或确定")},
        {"Shift+MB2", QStringLiteral("平移视图")}, {QStringLiteral("滚轮"), QStringLiteral("缩放视图")},
        {"Ctrl+K", QStringLiteral("查找命令")}, {"?", QStringLiteral("快捷键速查")}
    };
    for (int i = 0; i < gestures.size(); ++i) {
        auto* cap = new KeycapLabel(gestures[i].first, guide);
        cap->setThemeMode(themeMode_);
        const int row = i / 3;
        const int column = 2 * (i % 3);
        keys->addWidget(cap, row, column, Qt::AlignLeft);
        keys->addWidget(new QLabel(gestures[i].second, guide), row, column + 1);
        keys->setColumnStretch(column + 1, 1);
    }
    layout->addWidget(guide);
    layout->addStretch();
    centralStack_->addWidget(gatewayScroll_);
    refreshGatewayFiles();
}

// ============================================================================
// ============================================================================
// Left Resource Bar (Multi-Body Part Navigator + Assembly + 12x Reuse + Expressions + Sheets)
// ============================================================================
void MainWindow::setupLeftResourceBar() {
    resourceTabs_ = new ResourceTabWidget(this);
    const bool dark = themeMode_ == ThemeMode::HorizonDark;
    navDelegate_ = new NavigatorItemDelegate(this);
    auto configureTree = [this](QTreeWidget* tree, int stateWidth, QHeaderView::ResizeMode mode) {
        tree->setItemDelegate(navDelegate_);
        tree->setTextElideMode(Qt::ElideMiddle);
        tree->setIndentation(16);
        auto* header = tree->header();
        header->setStretchLastSection(false);
        header->setMinimumSectionSize(48);
        header->setSectionResizeMode(0, QHeaderView::Stretch);
        header->setSectionResizeMode(1, mode);
        header->resizeSection(1, stateWidth);
    };
    auto heading = [](const QString& text, QWidget* parent) {
        auto* label = new ElidedLabel(text, parent);
        label->setObjectName("NavigatorTitle");
        label->setFont(ds::uiFont(ds::type::subtitle, QFont::DemiBold));
        return label;
    };
    resourceTabs_->setMinimumWidth(265);
    resourceTabs_->setMaximumWidth(360);

    // 1. Part Navigator (Solid Bodies + Sheet/Curve Bodies + FREC History + Rollback + Details)
    auto* partNavPage = new QWidget(resourceTabs_);
    auto* pnVBox = new QVBoxLayout(partNavPage);
    pnVBox->setContentsMargins(4, 4, 4, 4);
    pnVBox->setSpacing(4);

    auto* titleRow = new QHBoxLayout();
    titleRow->addWidget(heading(QStringLiteral("部件导航器"), partNavPage), 1);
    auto* retAssyBtn = new QPushButton(QStringLiteral("↩ 返回总成"), partNavPage);
    retAssyBtn->setObjectName("ReturnToAssemblyNavBtn");
    retAssyBtn->setCursor(Qt::PointingHandCursor);
    retAssyBtn->setFixedHeight(ds::size::compactH);
    retAssyBtn->setToolTip(QStringLiteral("退出工作部件原位建模，返回上层总成装配视图"));
    retAssyBtn->setVisible(false);
    connect(retAssyBtn, &QPushButton::clicked, this, [this] { activateWorkPart(kNullTag); });
    winState(this).returnToAssyNavBtn = retAssyBtn;
    titleRow->addWidget(retAssyBtn);
    auto treeAction = [&](CadIconId icon, const QString& tip, bool expand) {
        auto* button = new QToolButton(partNavPage);
        button->setAutoRaise(true);
        button->setIconSize({16, 16});
        setShellIcon(button, icon, dark);
        button->setToolTip(tip);
        connect(button, &QToolButton::clicked, this, [this, expand] {
            if (expand) partNavTree_->expandAll();
            else partNavTree_->collapseAll();
        });
        titleRow->addWidget(button);
    };
    treeAction(CadIconId::UiChevronLeft, QStringLiteral("折叠全部"), false);
    treeAction(CadIconId::UiChevronDown, QStringLiteral("展开全部"), true);
    pnVBox->addLayout(titleRow);

    auto* rbFrame = new QFrame(partNavPage);
    auto* rbLayout = new QHBoxLayout(rbFrame);
    rbLayout->setContentsMargins(4, 2, 4, 2);
    rollbackLabel_ = new QLabel("回滚棒: 末尾", rbFrame);
    rollbackLabel_->setFont(ds::numericFont(ds::type::caption));
    rollbackSlider_ = new QSlider(Qt::Horizontal, rbFrame);
    rollbackSlider_->setMinimum(0);
    rollbackSlider_->setMaximum(1);
    rollbackSlider_->setToolTip("拖动回滚棒穿梭模型特征构建历史 (FREC Rollback)");
    connect(rollbackSlider_, &QSlider::valueChanged, this, &MainWindow::onRollbackSliderChanged);
    rbLayout->addWidget(rollbackLabel_);
    rbLayout->addWidget(rollbackSlider_, 1);
    pnVBox->addWidget(rbFrame);

    partNavTree_ = new QTreeWidget(partNavPage);
    partNavTree_->setHeaderLabels({"实体 / 特征名称", "状态"});
    partNavTree_->setObjectName("UgPartNavigator");
    configureTree(partNavTree_, 64, QHeaderView::Fixed);
    connect(navDelegate_, &NavigatorItemDelegate::visibilityToggleClicked, this, [this](const QModelIndex& index) {
        if (index.model() != partNavTree_->model()) return;
        const auto tag = static_cast<SafeTag>(index.siblingAtColumn(0).data(kRoleBodyTag).toULongLong());
        if (!tag) return;
        toggleBodyVisibility(tag);
        // Rebuild after the tree finishes dispatching the click on this model index.
        QTimer::singleShot(0, this, [this] { refreshAllNavigatorsAndViewport(false); });
    });
    partNavTree_->setContextMenuPolicy(Qt::CustomContextMenu);
    partNavTree_->setMouseTracking(true);
    connect(partNavTree_, &QTreeWidget::itemEntered, this, [this](QTreeWidgetItem* item,int) { updateBodyMassTooltip(item); });
    connect(partNavTree_, &QTreeWidget::itemDoubleClicked, this, &MainWindow::onPartTreeItemDoubleClicked);
    connect(partNavTree_, &QTreeWidget::customContextMenuRequested, this, &MainWindow::onPartTreeContextMenu);
    connect(partNavTree_, &QTreeWidget::itemClicked, this, [this](QTreeWidgetItem* item, int) {
        if (!item || !viewport3D_) return;
        const SafeTag bodyTag = static_cast<SafeTag>(item->data(0, kRoleBodyTag).toULongLong());
        if (bodyTag == kNullTag) {
            auto* f = partDoc_->findFeature(item->data(0, kRoleFeatureTag).toULongLong());
            auto* col = blockUiPanel_->activeCollector();
            const QString command = blockUiPanel_->activeCommandId();
            if (f && f->ownedSketch && col && (command.startsWith("UG_CURVE_") || command.startsWith("UG_SURF_") ||
                command == "UG_ANALYZE_SECTION_INERTIA") &&
                (col->expectedKind() == SubshapeKind::Edge || col->expectedKind() == SubshapeKind::Solid)) {
                TopoRef ref;
                ref.bodyFeatureTag = f->tag;
                ref.kind = SubshapeKind::Solid;
                viewport3D_->setCurrentSelection({ref});
                col->addOrToggleRef(ref);
                return;
            }
            if (f && f->kind == FeatureKind::DatumAxis && col && (col->isAdaptiveDirection() || command == "UG_DATUM_AXIS")) {
                for (const auto& d : partDoc_->activeDatums()) if (d.featureTag == f->tag) {
                    TopoRef ref;
                    ref.bodyFeatureTag = d.featureTag;
                    ref.kind = SubshapeKind::Edge;
                    ref.transientIndex = 0;
                    ref.direction = d.csys.zAxis;
                    viewport3D_->setCurrentSelection({ref});
                    acceptCollectorPick(ref);
                    return;
                }
            }
            if (f && f->kind == FeatureKind::DatumPlane) {
                for (const auto& d : partDoc_->activeDatums()) if (d.featureTag == f->tag) {
                    emit viewport3D_->datumPlanePicked(d.featureTag, d.csys);
                    return;
                }
            }
            viewport3D_->clearSelection();
            return;
        }
        if (const auto* b = partDoc_->findBody(bodyTag)) {
            TopoRef ref;
            ref.kind = b->isSheet ? SubshapeKind::Shell : SubshapeKind::Solid;
            ref.sceneBodyTag = bodyTag;
            ref.bodyFeatureTag = b->ownerFeatureTag;
            ref.transientIndex = 1;
            ref.centroid = b->brep.boundingBox().center();
            viewport3D_->setCurrentSelection({ref});
            if (blockUiPanel_->isCommandActive() && blockUiPanel_->activeCollector()) {
                const auto ek = blockUiPanel_->activeCollector()->expectedKind();
                const auto key = blockUiPanel_->activeCollector()->slotKey();
                if (b->isCurve && ((isSketchPlacement(blockUiPanel_->activeCommandId()) && ek == SubshapeKind::Edge) ||
                                   blockUiPanel_->activeCollector()->isAdaptiveDirection() || blockUiPanel_->activeCommandId() == "UG_DATUM_AXIS")) {
                    if (b->brep.edgeCount() != 1) {
                        blockUiPanel_->setStatusBanner("请在视口选择曲线上的一条边", true);
                        return;
                    }
                    ref = b->brep.makeEdgeRef(1, b->ownerFeatureTag);
                    ref.sceneBodyTag = b->bodyTag;
                    viewport3D_->setCurrentSelection({ref});
                    acceptCollectorPick(ref);
                } else if ((b->isCurve && (key == "path" || ek == SubshapeKind::Edge)) ||
                    (b->isSheet && key == "second" && blockUiPanel_->activeCommandId() == "UG_ADM_REPLACE_FACE") ||
                    key == "source" || key == "tool" ||
                    ek == SubshapeKind::Solid || ek == SubshapeKind::Shell ||
                    blockUiPanel_->activeCommandId() == QStringLiteral("UG_ANALYZE_MEASURE")) {
                    blockUiPanel_->activeCollector()->addOrToggleRef(ref);
                }
            }
        }
    });
    auto bindTreeDelete = [this](QTreeWidget* tree) {
        auto* action = new QAction(tree);
        action->setShortcut(QKeySequence(Qt::Key_Delete));
        action->setShortcutContext(Qt::WidgetWithChildrenShortcut);
        tree->addAction(action);
        connect(action, &QAction::triggered, this, [this, tree] {
            auto* item = tree->currentItem();
            if (!item || !item->isSelected()) return;
            TopoRef ref;
            ref.kind = SubshapeKind::Solid;
            if (tree == assyNavTree_) {
                ref.componentInstanceTag = item->data(0, Qt::UserRole).toULongLong();
                if (!ref.componentInstanceTag) return;
                switchWorkbench(AppWorkbench::Assemblies);
            } else {
                ref.bodyFeatureTag = item->data(0, kRoleFeatureTag).toULongLong();
                ref.sceneBodyTag = item->data(0, kRoleBodyTag).toULongLong();
                if (!ref.bodyFeatureTag && !ref.sceneBodyTag) return;
                switchWorkbench(AppWorkbench::Modeling);
            }
            viewport3D_->setCurrentSelection({ref});
            executeCommand("UG_EDIT_DELETE");
        });
    };
    bindTreeDelete(partNavTree_);
    pnVBox->addWidget(partNavTree_, 2);

    detailsPropTable_ = new QTableWidget(0, 2, partNavPage);
    detailsPropTable_->setObjectName("UgMassDetails");
    detailsPropTable_->setHorizontalHeaderLabels({"属性 / 质量特性", "数值"});
    detailsPropTable_->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Fixed);
    detailsPropTable_->setColumnWidth(0, 108);
    detailsPropTable_->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
    // Keep the value column stable as the body rows and scrollbar become visible.
    detailsPropTable_->setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOn);
    detailsPropTable_->verticalHeader()->setVisible(false);
    detailsPropTable_->verticalHeader()->setMinimumSectionSize(24);
    detailsPropTable_->verticalHeader()->setDefaultSectionSize(24);
    detailsPropTable_->setTextElideMode(Qt::ElideMiddle);
    detailsPropTable_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    pnVBox->addWidget(detailsPropTable_, 1);

    resourceTabs_->addTab(partNavPage, VectorIcons::icon(CadIconId::AppModeling, dark), QStringLiteral("部件导航器"));

    // 2. Assembly & Mates Navigator (with Context Menus!)
    auto* assyPage = new QWidget(resourceTabs_);
    auto* asVBox = new QVBoxLayout(assyPage);
    asVBox->setContentsMargins(4, 4, 4, 4);
    auto* assyTitleRow = new QHBoxLayout();
    assyTitleRow->addWidget(heading(QStringLiteral("装配组件树"), assyPage), 1);
    auto* enterModelBtn = new QPushButton(QStringLiteral("进入原位建模"), assyPage);
    enterModelBtn->setObjectName("EnterWorkPartModelingBtn");
    enterModelBtn->setCursor(Qt::PointingHandCursor);
    enterModelBtn->setFixedHeight(ds::size::compactH);
    enterModelBtn->setToolTip(QStringLiteral("将所选零件或最小子装配激活为工作部件，进入三维建模状态（也可直接双击节点或视口实体）"));
    connect(enterModelBtn, &QPushButton::clicked, this, [this] {
        const SafeTag leaf = resolveEditableLeafComponent(selectedComponentTag());
        if (leaf != kNullTag) activateWorkPart(leaf);
        else setStatusPrompt(QStringLiteral("请先打开或装入包含几何实体的装配组件"));
    });
    winState(this).enterWorkPartNavBtn = enterModelBtn;
    assyTitleRow->addWidget(enterModelBtn);
    asVBox->addLayout(assyTitleRow);
    assyNavTree_ = new QTreeWidget(assyPage);
    assyNavTree_->setHeaderLabels({"组件实例", "材质 / 状态"});
    assyNavTree_->setObjectName("UgAssemblyNavigator");
    assyNavTree_->setExpandsOnDoubleClick(false);
    configureTree(assyNavTree_, 106, QHeaderView::Interactive);
    assyNavTree_->setIndentation(12);
    assyNavTree_->setStyleSheet("QTreeWidget::item { padding: 3px 0; }");
    auto* assyHeader = assyNavTree_->header();
    connect(assyHeader, &QHeaderView::sectionResized, this, [assyHeader](int column, int, int width) {
        if (column == 1 && (width < 72 || width > 112))
            assyHeader->resizeSection(column, std::clamp(width, 72, 112));
    });
    assyNavTree_->setItemDelegateForColumn(1, new AssemblyMaterialDelegate(assyNavTree_, themeMode_));
    bindTreeDelete(assyNavTree_);
    connect(assyNavTree_, &QTreeWidget::itemClicked, this, [this](QTreeWidgetItem* item, int) {
        if (!item) return;
        if (currentWorkbench_ != AppWorkbench::Assemblies && !parentPartDoc_) return;
        const SafeTag clickedTag = item->data(0, Qt::UserRole).toULongLong();
        const auto* c = assyDoc_->findComponent(clickedTag);
        if (currentWorkbench_ != AppWorkbench::Assemblies) return;
        std::vector<TopoRef> refs;
        auto pushCompRef = [&](const AssemblyComponent& comp) {
            if (!comp.part || comp.isSubAssemblyNode || assyDoc_->isEffectivelySuppressed(comp)) return;
            TopoRef ref;
            ref.kind = SubshapeKind::Solid;
            ref.componentInstanceTag = comp.instanceTag;
            if (const auto* b = comp.part->primarySolidBody()) {
                ref.sceneBodyTag = b->bodyTag;
                ref.bodyFeatureTag = b->ownerFeatureTag;
            }
            refs.push_back(ref);
        };
        if (c) {
            if (!c->isSubAssemblyNode) {
                pushCompRef(*c);
            } else {
                std::vector<SafeTag> q{c->instanceTag};
                std::set<SafeTag> seen{c->instanceTag};
                for (std::size_t qi = 0; qi < q.size(); ++qi) {
                    for (const auto& child : assyDoc_->components()) {
                        if (child.parentComponentTag != q[qi] || child.suppressed) continue;
                        if (child.isSubAssemblyNode && seen.insert(child.instanceTag).second) q.push_back(child.instanceTag);
                        else pushCompRef(child);
                    }
                }
            }
        }
        viewport3D_->setCurrentSelection(refs);
        if (!refs.empty() && blockUiPanel_->isCommandActive() && (blockUiPanel_->activeCommandId() == "UG_ASSY_CUT" ||
            blockUiPanel_->activeCommandId() == "UG_ASSY_WAVE_LINKER" ||
            blockUiPanel_->activeCommandId() == "UG_ANALYZE_DEVIATION" || isEngineeringDiagnostic(blockUiPanel_->activeCommandId())))
            if (auto* collector = blockUiPanel_->activeCollector()) collector->addOrToggleRef(refs.front());
    });
    connect(assyNavTree_, &QTreeWidget::itemDoubleClicked, this, [this](QTreeWidgetItem* item, int) {
        if (!item) return;
        const SafeTag tag = item->data(0, Qt::UserRole).toULongLong();
        if (tag == kNullTag) {
            if (parentPartDoc_) activateWorkPart(kNullTag);
            return;
        }
        if (item->childCount() > 0 && !item->isExpanded()) item->setExpanded(true);
        activateWorkPart(tag);
    });
    assyNavTree_->setContextMenuPolicy(Qt::CustomContextMenu);
    connect(assyNavTree_, &QTreeWidget::customContextMenuRequested, this, [this](const QPoint& pos) {
        auto* item = assyNavTree_->itemAt(pos);
        if (!item || suppressPromptsForTests_) return;
        assyNavTree_->setCurrentItem(item);
        viewport3D_->clearSelection();
        const SafeTag instTag = static_cast<SafeTag>(item->data(0, Qt::UserRole).toULongLong());
        auto* comp = assyDoc_->findComponent(instTag);
        QMenu menu(this);
        if (parentPartDoc_) {
            menu.addAction("↩ 返回总成装配", this, [this] { executeCommand("UG_ASSY_RETURN_PARENT"); });
            menu.addSeparator();
        }
        menu.addAction("设置 / 移动装配基准坐标系…", this, [this] {
            if (parentPartDoc_) activateWorkPart(kNullTag);
            openBlockUiForCommand("UG_DATUM_CSYS", kNullTag);
        });
        menu.addAction("新建子装配分组", this, [this] { executeCommand("UG_ASSY_NEW_SUBASSEMBLY"); });
        if (!comp) {
            menu.exec(assyNavTree_->viewport()->mapToGlobal(pos));
            return;
        }
        menu.addSeparator();
        menu.addAction(comp->isSubAssemblyNode ? "激活此子装配内零件进入原位建模" : "设为工作部件原位建模",
                       this, [this, instTag] { activateWorkPart(instTag); });
        menu.addAction(comp->isSubAssemblyNode ? "将子装配提取为多实体零件建模 (新标签页)" : "在独立零件标签页打开建模",
                       this, [this, instTag] { openComponentOrSubAssemblyInNewPartTab(instTag); });
        menu.addAction("显示剩余自由度 (Show DOF)", this, [this] { executeCommand("UG_ASSY_SHOW_DOF"); });
        menu.addAction("替换组件...", this, [this] { executeCommand("UG_ASSY_REPLACE_COMPONENT"); });
        menu.addAction(comp->suppressed ? "取消抑制" : "抑制组件", this, [this, instTag] {
            if (parentPartDoc_) activateWorkPart(kNullTag);
            if (auto* c = assyDoc_->findComponent(instTag)) {
                assyDoc_->pushUndoMark("切换组件抑制");
                markTabDirty(activeDocTabIndex_);
                c->suppressed = !c->suppressed;
                assyDoc_->solveMates();
                viewport3D_->clearDisplayedComponentDof();
                refreshAllNavigatorsAndViewport();
            }
        });
        auto* destinations = menu.addMenu("移入子装配");
        auto destination = [&](SafeTag parent, const QString& name) {
            destinations->addAction(name, this, [this, instTag, parent] {
                if (parentPartDoc_) activateWorkPart(kNullTag);
                AssemblyDocument changed = *assyDoc_;
                changed.pushUndoMark("移入子装配");
                if (!changed.reparentComponent(instTag, parent)) setStatusPrompt("无效的装配层级");
                else {
                    *assyDoc_ = std::move(changed);
                    markTabDirty(activeDocTabIndex_);
                }
                refreshAllNavigatorsAndViewport();
            });
        };
        destination(kNullTag, "总成根节点");
        for (const auto& node : assyDoc_->components())
            if (node.isSubAssemblyNode && node.instanceTag != instTag)
                destination(node.instanceTag, QString("%1 [#%2]").arg(QString::fromStdString(node.instanceName)).arg(node.instanceTag));
        menu.addAction(comp->fixed ? "解除固定为浮动组件 (Float)" : "固定空间位姿 (Fix)", [this, instTag]() {
            if (auto* c = assyDoc_->findComponent(instTag)) {
                assyDoc_->pushUndoMark("切换组件固定");
                markTabDirty(activeDocTabIndex_);
                c->fixed = !c->fixed;
                assyDoc_->solveMates();
                viewport3D_->clearDisplayedComponentDof();
                refreshAllNavigatorsAndViewport(false);
            }
        });
        menu.addAction(comp->visible ? "隐藏组件 (Hide)" : "显示组件 (Show)", [this, instTag]() {
            if (auto* c = assyDoc_->findComponent(instTag)) {
                assyDoc_->pushUndoMark("切换组件可见性");
                markTabDirty(activeDocTabIndex_);
                c->visible = !c->visible;
                refreshAllNavigatorsAndViewport(false);
            }
        });
        menu.addAction("移动组件 (6-DOF Move Triad)...", [this, instTag]() {
            switchWorkbench(AppWorkbench::Assemblies);
            viewport3D_->setAssemblyMoveComponentTag(instTag);
            openBlockUiForCommand("UG_ASSY_MOVE_COMPONENT", kNullTag);
        });
        menu.addSeparator();
        menu.addAction("删除组件 (Delete)", [this, instTag]() {
            if (parentPartDoc_) activateWorkPart(kNullTag);
            if (!assyDoc_->findComponent(instTag)) return;
            assyDoc_->pushUndoMark("删除组件");
            if (assyDoc_->removeComponent(instTag)) markTabDirty(activeDocTabIndex_);
            viewport3D_->clearDisplayedComponentDof();
            refreshAllNavigatorsAndViewport(false);
        });
        menu.exec(assyNavTree_->viewport()->mapToGlobal(pos));
    });
    asVBox->addWidget(assyNavTree_, 2);

    asVBox->addWidget(heading(QStringLiteral("装配约束导航器"), assyPage));
    mateNavTree_ = new QTreeWidget(assyPage);
    mateNavTree_->setHeaderLabels({"配合类型", "残差 / 状态"});
    mateNavTree_->setObjectName("UgMateNavigator");
    configureTree(mateNavTree_, 96, QHeaderView::Interactive);
    mateNavTree_->setContextMenuPolicy(Qt::CustomContextMenu);
    connect(mateNavTree_, &QTreeWidget::customContextMenuRequested, this, [this](const QPoint& pos) {
        auto* item = mateNavTree_->itemAt(pos);
        if (!item) return;
        const SafeTag mateTag = static_cast<SafeTag>(item->data(0, Qt::UserRole).toULongLong());
        const int rowIdx = mateNavTree_->indexOfTopLevelItem(item);
        if (rowIdx < 0 || rowIdx >= static_cast<int>(assyDoc_->mates().size())) return;

        QMenu menu(this);
        menu.addAction("⇄ 反转配合对齐方向 (Flip Alignment)", [this, rowIdx]() {
            if (rowIdx >= 0 && rowIdx < static_cast<int>(assyDoc_->matesMut().size())) {
                auto& m = assyDoc_->matesMut()[static_cast<std::size_t>(rowIdx)];
                assyDoc_->pushUndoMark("反转配合方向");
                markTabDirty(activeDocTabIndex_);
                m.flipAlignment = !m.flipAlignment;
                assyDoc_->solveMates();
                refreshAllNavigatorsAndViewport(false);
            }
        });
        menu.addAction("切换抑制状态 (Suppress / Unsuppress)", [this, rowIdx]() {
            if (rowIdx >= 0 && rowIdx < static_cast<int>(assyDoc_->matesMut().size())) {
                auto& m = assyDoc_->matesMut()[static_cast<std::size_t>(rowIdx)];
                assyDoc_->pushUndoMark("切换配合抑制");
                markTabDirty(activeDocTabIndex_);
                m.suppressed = !m.suppressed;
                assyDoc_->solveMates();
                refreshAllNavigatorsAndViewport(false);
            }
        });
        menu.addSeparator();
        menu.addAction("删除装配约束 (Delete Mate)", [this, mateTag, rowIdx]() {
            assyDoc_->pushUndoMark("删除装配约束");
            markTabDirty(activeDocTabIndex_);
            if (mateTag != kNullTag) {
                assyDoc_->removeMate(mateTag, true);
            } else if (rowIdx >= 0 && rowIdx < static_cast<int>(assyDoc_->matesMut().size())) {
                assyDoc_->matesMut().erase(assyDoc_->matesMut().begin() + rowIdx);
                assyDoc_->solveMates();
            }
            refreshAllNavigatorsAndViewport(false);
        });
        menu.exec(mateNavTree_->viewport()->mapToGlobal(pos));
    });
    asVBox->addWidget(mateNavTree_, 1);
    resourceTabs_->addTab(assyPage, VectorIcons::icon(CadIconId::AppAssembly, dark), QStringLiteral("装配导航"));

    // 3. Complete 12-Category GB/ISO Standard Parts Reuse Library
    auto* reusePage = new QWidget(resourceTabs_);
    auto* ruVBox = new QVBoxLayout(reusePage);
    ruVBox->setContentsMargins(4, 4, 4, 4);
    ruVBox->addWidget(heading(QStringLiteral("GB/ISO 标准件重用库"), reusePage));
    reuseLibraryList_ = new QListWidget(reusePage);
    struct ReuseEntry { const char* label; const char* cmd; CadIconId icon; };
    const std::vector<ReuseEntry> reuseItems = {
        {"GB/T 5783 外六角头螺栓 (M3~M36)", "UG_REUSE_HEX_BOLT", CadIconId::ReuseBolt},
        {"GB/T 70.1 内六角圆柱头螺钉 (M3~M30)", "UG_REUSE_SOCKET_SCREW", CadIconId::ReuseBolt},
        {"GB/T 70.3 内六角90°沉头螺钉 (M3~M20)", "UG_REUSE_CSINK_SCREW", CadIconId::ReuseBolt},
        {"GB/T 6170 I型六角螺母 (M3~M36)", "UG_REUSE_HEX_NUT", CadIconId::ReuseNut},
        {"GB/T 97.1 标准平垫圈 (M3~M36)", "UG_REUSE_FLAT_WASHER", CadIconId::ReuseNut},
        {"GB/T 93 标准型弹簧垫圈 (M3~M30)", "UG_REUSE_SPRING_WASHER", CadIconId::ReuseNut},
        {"GB/T 119.1 圆柱定位销", "UG_REUSE_CYL_PIN", CadIconId::Cylinder},
        {"GB/T 1096 普通A型圆头平键", "UG_REUSE_FLAT_KEY", CadIconId::Block},
        {"GB/T 894 轴用弹性挡圈 (卡簧)", "UG_REUSE_RETAINING_RING", CadIconId::ReuseBearing},
        {"GB/T 276 深沟球轴承 (6000~6310 查表)", "UG_REUSE_BEARING", CadIconId::ReuseBearing},
        {"标准渐开线直齿/斜齿圆柱齿轮 (含GB1096键槽)", "UG_REUSE_SPUR_GEAR", CadIconId::ReuseGear},
        {"GB/T 706 型钢与工业铝型材 (角钢/槽钢/工字钢/2020/4040)", "UG_REUSE_STRUCTURAL_BEAM", CadIconId::Extrude},
    };
    for (const auto& r : reuseItems) {
        auto* it = new QListWidgetItem(VectorIcons::icon(r.icon, dark), QString::fromUtf8(r.label), reuseLibraryList_);
        it->setData(Qt::UserRole, QString::fromUtf8(r.cmd));
        it->setData(Qt::UserRole + 1, static_cast<int>(r.icon));
    }
    connect(reuseLibraryList_, &QListWidget::itemDoubleClicked, this, [this](QListWidgetItem* item) {
        if (item) executeCommand(item->data(Qt::UserRole).toString());
    });
    ruVBox->addWidget(reuseLibraryList_, 1);
    resourceTabs_->addTab(reusePage, VectorIcons::icon(CadIconId::ReuseBolt, dark), QStringLiteral("重用库"));

    // 4. Parametric Expressions Panel (Ctrl+E)
    auto* exprPage = new QWidget(resourceTabs_);
    auto* exVBox = new QVBoxLayout(exprPage);
    exVBox->setContentsMargins(4, 4, 4, 4);
    auto* exTop = new QHBoxLayout();
    exTop->addWidget(heading(QStringLiteral("参数化表达式 (Ctrl+E)"), exprPage));
    auto* addExprBtn = new QPushButton("+ 新增变量", exprPage);
    connect(addExprBtn, &QPushButton::clicked, this, [this]() { executeCommand("UG_TOOLS_EXPRESSIONS"); });
    exTop->addWidget(addExprBtn);
    exVBox->addLayout(exTop);

    expressionsTable_ = new QTableWidget(0, 3, exprPage);
    expressionsTable_->setHorizontalHeaderLabels({"名称", "公式 (双击修改)", "计算值"});
    expressionsTable_->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
    expressionsTable_->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
    expressionsTable_->horizontalHeader()->setSectionResizeMode(2, QHeaderView::ResizeToContents);
    expressionsTable_->verticalHeader()->setVisible(false);
    connect(expressionsTable_, &QTableWidget::cellChanged, this, [this](int row, int col) {
        if (col != 1 || expressionsTable_->signalsBlocked()) return;
        auto* nameItem = expressionsTable_->item(row, 0);
        auto* formItem = expressionsTable_->item(row, 1);
        if (!nameItem || !formItem) return;
        partDoc_->pushUndoMark("修改表达式 " + nameItem->text().toStdString());
        auto res = partDoc_->expressions().setExpression(nameItem->text().toStdString(), formItem->text().toStdString());
        if (res.ok()) {
            regeneratePart(nullptr);
            updateDrawingSheetsForPart();
            refreshAllNavigatorsAndViewport(false);
        } else {
            if (!suppressPromptsForTests_) {
                QMessageBox::warning(this, "表达式错误", QString::fromStdString(res.message));
            }
            refreshAllNavigatorsAndViewport(false);
        }
    });
    exVBox->addWidget(expressionsTable_, 1);
    resourceTabs_->addTab(exprPage, VectorIcons::icon(CadIconId::Expressions, dark), QStringLiteral("表达式"));

    // 5. Drawing Sheets Navigator + Centerline & Annotation Quick Tools
    auto* sheetPage = new QWidget(resourceTabs_);
    auto* shVBox = new QVBoxLayout(sheetPage);
    shVBox->setContentsMargins(4, 4, 4, 4);
    shVBox->setSpacing(5);
    auto* shTop = new QHBoxLayout();
    shTop->addWidget(heading(QStringLiteral("工程图纸页导航器"), sheetPage));
    auto* newSheetBtn = new QPushButton("+ 新建图纸", sheetPage);
    connect(newSheetBtn, &QPushButton::clicked, this, [this]() { executeCommand("UG_DRAFT_NEW_SHEET"); });
    shTop->addWidget(newSheetBtn);
    shVBox->addLayout(shTop);

    sheetNavList_ = new QListWidget(sheetPage);
    connect(sheetNavList_, &QListWidget::currentRowChanged, this, [this](int row) {
        if (row >= 0 && row < static_cast<int>(drawingSheets_.size())) {
            for (int i = 0; i < documentTabCount(); ++i) {
                if (docTabs_[i].kind == WorkspaceTabKind::Drawing && docTabs_[i].sheetIndex == row) {
                    activateDocumentTab(i);
                    break;
                }
            }
        }
    });
    sheetNavList_->setContextMenuPolicy(Qt::CustomContextMenu);
    connect(sheetNavList_, &QListWidget::customContextMenuRequested, this, [this](const QPoint& pos) {
        auto* item = sheetNavList_->itemAt(pos);
        if (!item || suppressPromptsForTests_) return;
        const int row = sheetNavList_->row(item);
        const auto tab = std::find_if(docTabs_.begin(), docTabs_.end(), [row](const auto& t) {
            return t.kind == WorkspaceTabKind::Drawing && t.sheetIndex == row;
        });
        if (tab == docTabs_.end()) return;
        const int index = static_cast<int>(tab - docTabs_.begin());
        activateDocumentTab(index);
        QMenu menu(this);
        menu.addAction(QStringLiteral("重命名图纸页…"), this, [this, index] { renameDocumentTab(index); });
        menu.addAction("复制当前图纸页", this, [this] {
            auto copy = activeSheet();
            copy.sheetName += " (副本)";
            appendDrawingSheet(std::move(copy));
        });
        menu.addAction("删除图纸页", this, [this, index] { closeDocumentTab(index); });
        menu.addAction("批量导出全部图纸页为多页 PDF...", this, [this] { executeCommand("UG_DRAFT_EXPORT_MULTIPDF"); });
        menu.exec(sheetNavList_->viewport()->mapToGlobal(pos));
    });
    shVBox->addWidget(sheetNavList_, 1);

    auto* clGroup = new QGroupBox("国标中心线与符号辅助工具", sheetPage);
    auto* clLayout = new QVBoxLayout(clGroup);
    clLayout->setContentsMargins(6, 6, 6, 6);
    clLayout->setSpacing(4);
    auto addDraftHelperBtn = [&](CadIconId glyph, const QString& text, const QString& cmdId) {
        auto* b = new QToolButton(clGroup);
        b->setText(text);
        b->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
        setShellIcon(b, glyph, dark);
        b->setIconSize({16, 16});
        b->setFixedHeight(ds::size::controlH);
        b->setAutoRaise(true);
        connect(b, &QToolButton::clicked, this, [this, cmdId] { executeCommand(cmdId); });
        clLayout->addWidget(b, 0, Qt::AlignLeft);
    };
    addDraftHelperBtn(CadIconId::DatumAxis, QStringLiteral("两平行线对称中心线"), "UG_DRAFT_CENTERLINE_SYM");
    addDraftHelperBtn(CadIconId::SketchCircle, QStringLiteral("法兰螺栓孔圆周中心线"), "UG_DRAFT_CENTERLINE_BOLT");
    addDraftHelperBtn(CadIconId::DraftSmartDim, QStringLiteral("半径尺寸标注"), "UG_DRAFT_RADIUS_DIM");
    addDraftHelperBtn(CadIconId::DraftBalloon, QStringLiteral("技术引线文字注释"), "UG_DRAFT_LEADER_NOTE");
    shVBox->addWidget(clGroup);

    resourceTabs_->addTab(sheetPage, VectorIcons::icon(CadIconId::AppDrafting, dark), QStringLiteral("图纸页"));
}

void MainWindow::setupStatusBar() {
    auto* sb = statusBar();
    sb->setFixedHeight(ds::size::statusH);
    importStatus_=new QProgressBar(sb);
    importStatus_->setFixedSize(120,6);
    importStatus_->setTextVisible(false);
    sb->addPermanentWidget(importStatus_);
    importStatus_->hide();
    sb->setStyleSheet("QStatusBar QLabel { padding: 0; }");
    promptStatusIcon_ = new QLabel(sb);
    promptStatusIcon_->setFixedSize(16, 16);
    promptStatusLabel_ = new ElidedLabel({}, sb);
    promptStatusLabel_->setTextFormat(Qt::PlainText);
    dofOrInfoStatusLabel_ = new QLabel(QStringLiteral("OCCT 8.0.2 · 0.001 mm"), sb);
    dofOrInfoStatusLabel_->setToolTip(QString::fromUtf8(kKernelStatusText));
    coordsStatusLabel_ = new QLabel(QStringLiteral("XC 0.00   YC 0.00   ZC 0.00 mm"), sb);
    coordsStatusLabel_->setFont(ds::numericFont());
    coordsStatusLabel_->setFixedWidth(coordsStatusLabel_->fontMetrics().horizontalAdvance(
        QStringLiteral("XC -00000.00   YC -00000.00   ZC -00000.00 mm")));
    auto divider = [sb] {
        auto* line = new QFrame(sb);
        line->setObjectName("StatusDivider");
        line->setFixedSize(1, 16);
        sb->addPermanentWidget(line);
    };
    sb->addWidget(promptStatusIcon_);
    sb->addWidget(promptStatusLabel_, 1);
    divider();
    sb->addPermanentWidget(dofOrInfoStatusLabel_);
    divider();
    sb->addPermanentWidget(coordsStatusLabel_);
    divider();
    auto* mark = new QWidget(sb);
    mark->setObjectName("RgStatusMark");
    mark->setCursor(Qt::PointingHandCursor);
    mark->installEventFilter(this);
    mark->setToolTip(QStringLiteral("睿构三维 CAD %1 · © 2026 RuGong Studio\n构建指纹：%2\n单击查看关于与许可声明")
        .arg(brand::version(), brand::buildId()));
    auto* row = new QHBoxLayout(mark);
    row->setContentsMargins(6, 0, 8, 0);
    row->setSpacing(4);
    auto* glyph = new QLabel(mark);
    glyph->setObjectName("RgStatusGlyph");
    row->addWidget(glyph);
    row->addWidget(new QLabel(brand::signatureIntact() ? "© RuGong Studio" : "⚠ 署名异常", mark));
    sb->addPermanentWidget(mark);
    setStatusPrompt(QStringLiteral("就绪 · 选择特征命令，或双击历史特征修改参数"));
}

void MainWindow::setStatusPrompt(const QString& text) {
    QString message = text.trimmed();
    const bool warning = message.startsWith(QStringLiteral("⚠")) || message.startsWith(QStringLiteral("警告"));
    const bool error = message.startsWith(QStringLiteral("错误")) || message.contains(QStringLiteral("失败"));
    const auto glyph = error ? CadIconId::UiStatusError : warning ? CadIconId::UiStatusWarning : CadIconId::UiInfo;
    if (message.startsWith(QStringLiteral("⚠")) || message.startsWith(QStringLiteral("✓"))) message = message.mid(1).trimmed();
    promptStatusLabel_->setFullText(message);
    promptStatusIcon_->setProperty("shellPixmap", static_cast<int>(glyph));
    promptStatusIcon_->setProperty("glyphSize", 16);
    promptStatusIcon_->setPixmap(VectorIcons::pixmap(glyph, 16, devicePixelRatioF(), themeMode_ == ThemeMode::HorizonDark));
}

void MainWindow::setThemeMode(ThemeMode mode) {
    themeMode_ = mode;
    applyShellTheme();
}

void MainWindow::applyShellTheme() {
    const auto p = ds::palette(themeMode_);
    setWindowIcon(BrandArt::tileIcon(p.dark));
    ribbonTabs_->setThemeMode(themeMode_);
    finder_->setThemeMode(themeMode_);
    cheatSheet_->setThemeMode(themeMode_);
    featurePanel_->setThemeMode(themeMode_);
    measureController_->setThemeMode(themeMode_);
    resourceTabs_->setThemeMode(themeMode_);
    navDelegate_->setThemeMode(themeMode_);
    viewport3D_->setThemeMode(themeMode_);
    draftingCanvas_->setThemeMode(themeMode_);

    auto* brand = menuBar()->findChild<QPushButton*>("NxBrand");
    const QColor capBorder = ds::mix(p.accentSubtle, p.focusRing, 0.45);
    const QColor capPress = ds::mix(p.checked, p.focusRing, 0.25);
    brand->setStyleSheet(QStringLiteral(
        "QPushButton#NxBrand {background:%1;color:%2;font:700 9pt;padding:0 8px 0 6px;"
        "min-height:22px;max-height:22px;border-radius:11px;border:1px solid %3;}"
        "QPushButton#NxBrand:hover {background:%4;border-color:%5;}"
        "QPushButton#NxBrand:pressed {background:%6;}")
        .arg(p.accentSubtle.name(), p.textPrimary.name(), capBorder.name(), p.checked.name(),
             p.focusRing.name(), capPress.name()));
    brand->setIcon(BrandArt::fullIcon(p.dark, 12));
    brand->setIconSize({12, 12});
    brand->ensurePolished();
    if (brand->sizeHint().width() > 78) brand->setIcon(QIcon());
    brand->setToolTip(BrandArt::capsuleToolTipHtml(p.dark));
    brand->setFixedWidth(std::max(78, brand->sizeHint().width()));
    selectionBar_->setStyleSheet(QStringLiteral("QLabel {color:%1;font-size:8pt;} QComboBox {min-height:0;padding:0 16px 0 4px;}")
        .arg(p.textSecondary.name()));
    for (auto* title : resourceTabs_->findChildren<QLabel*>("NavigatorTitle"))
        title->setStyleSheet(QStringLiteral("color:%1; font-size:10pt; font-weight:600;").arg(p.textPrimary.name()));
    const QString navPillCss = QStringLiteral(
        "QPushButton {background:%1; color:%2; border:1px solid %3; border-radius:4px; padding:0 8px; font-size:8pt; font-weight:600;}"
        "QPushButton:hover {background:%4; border-color:%5;}"
        "QPushButton:disabled {background:%6; color:%7; border-color:%8;}")
        .arg(p.accentSubtle.name(), p.accentText.name(), capBorder.name(), p.checked.name(),
             p.focusRing.name(), p.chrome.name(), p.textDisabled.name(), p.borderSubtle.name());
    if (auto* btn = winState(this).returnToAssyNavBtn) btn->setStyleSheet(navPillCss);
    if (auto* btn = winState(this).enterWorkPartNavBtn) btn->setStyleSheet(navPillCss);
    centralStack_->widget(0)->setStyleSheet(QStringLiteral(R"(
        QWidget#GatewayWindow, QScrollArea#GatewayScroll {background:%1;}
        QFrame#GatewayHeroCard {background:%2; border:1px solid %3; border-radius:12px;}
        QFrame#GatewayCard, QFrame#RecentCard, QFrame#GatewayGuide, QFrame#GatewayEmpty {
            background:%2; border:1px solid %3; border-radius:10px;
        }
        QFrame#GatewayCard:hover, QFrame#GatewayCard:focus {background:%2; border-color:%4;}
        QLabel#ShowcaseArt {background:%5; border-radius:6px;}
        QLabel#ShowcaseTag {background:%2; color:%6; border:1px solid %3; padding:1px 6px; border-radius:8px; font-size:8pt;}
        QLabel#GatewayEmblem {background:transparent;}
        QLabel#GatewayCopyright {color:%7; font-size:8pt;}
        QLabel#GatewayHero {font-size:18pt; font-weight:600;}
        QLabel#GatewaySection {font-size:11pt; font-weight:600;}
        QLabel#GatewayCardTitle {font-size:11pt; font-weight:600;}
        QLabel#RecentTitle {font-weight:600;}
        QLabel#GatewayCaption {color:%6; font-size:8.5pt;}
        QFrame#GatewayRecovery {background:%8; border:1px solid %9; border-radius:8px;}
    )").arg(p.window.name(), p.card.name(), p.borderSubtle.name(), p.focusRing.name(),
            p.chrome.name(), p.textSecondary.name(), p.textTertiary.name(), p.warningBg.name(),
            ds::mix(p.warningBg, p.warning, 0.18).name()));
    findChild<QLabel*>("GatewayCopyright")->setText(QStringLiteral(
        "© 2026 汝工数字工程工作室 (RuGong Studio) · 保留所有权利 · "
        "<a href='rg:about' style='color:%1;text-decoration:none'>关于与许可声明 ›</a>").arg(p.textSecondary.name()));
    const QColor markColor = brand::signatureIntact() ? p.textTertiary : p.error;
    findChild<QWidget*>("RgStatusMark")->setStyleSheet(QStringLiteral("QLabel {font-size:8pt;color:%1;}").arg(markColor.name()));
    findChild<QLabel*>("RgStatusGlyph")->setPixmap(BrandArt::monoIcon(markColor).pixmap({12,12}, devicePixelRatioF()));

    for (auto* button : findChildren<QAbstractButton*>()) {
        const auto glyph = button->property("shellIcon");
        if (glyph.isValid()) button->setIcon(VectorIcons::icon(static_cast<CadIconId>(glyph.toInt()), p.dark));
    }
    for (auto* action : findChildren<QAction*>()) {
        const auto glyph = action->property("shellIcon");
        if (glyph.isValid()) action->setIcon(VectorIcons::icon(static_cast<CadIconId>(glyph.toInt()), p.dark));
    }
    for (auto* image : findChildren<QLabel*>()) {
        const auto glyph = image->property("shellPixmap");
        if (glyph.isValid())
            image->setPixmap(VectorIcons::pixmap(static_cast<CadIconId>(glyph.toInt()),
                image->property("glyphSize").toInt(), image->devicePixelRatioF(), p.dark));
    }
    for (auto* frame : centralStack_->widget(0)->findChildren<QFrame*>("GatewayCard"))
        if (auto* card = dynamic_cast<GatewayCard*>(frame)) card->setThemeMode(themeMode_);
    for (auto* cap : centralStack_->widget(0)->findChildren<KeycapLabel*>()) cap->setThemeMode(themeMode_);
    const CadIconId resourceIcons[] = {CadIconId::AppModeling, CadIconId::AppAssembly, CadIconId::ReuseBolt,
                                       CadIconId::Expressions, CadIconId::AppDrafting};
    for (int i = 0; i < resourceTabs_->count(); ++i)
        resourceTabs_->setTabIcon(i, VectorIcons::icon(resourceIcons[i], p.dark));
    for (int i = 0; i < reuseLibraryList_->count(); ++i) {
        auto* item = reuseLibraryList_->item(i);
        item->setIcon(VectorIcons::icon(static_cast<CadIconId>(item->data(Qt::UserRole + 1).toInt()), p.dark));
    }
    refreshDocTabDecorations();
    refreshGatewayFiles();
}

// ============================================================================
// Workbench Switching & Multi-Body Navigator Refresh
// ============================================================================
void MainWindow::switchWorkbench(AppWorkbench wb) {
    if (blockUiPanel_ && isSketchPlacement(blockUiPanel_->activeCommandId())) onBlockUiCancel();
    if (viewport3D_) viewport3D_->clearSketchPlacementPreview();
    bool editInAssembly = parentPartDoc_ && wb != AppWorkbench::Assemblies &&
                          wb != AppWorkbench::Gateway && wb != AppWorkbench::Drafting;
    if (parentPartDoc_ && !editInAssembly) {
        leaveDocument();
        refreshAllNavigatorsAndViewport();
    }
    bool autoEnteredWorkPart = false;
    std::string autoEnteredCompName;
    if (!editInAssembly && !parentPartDoc_ &&
        activeDocTabIndex_ >= 0 && activeDocTabIndex_ < documentTabCount() &&
        docTabs_[activeDocTabIndex_].kind == WorkspaceTabKind::Assembly &&
        assyDoc_ && !assyDoc_->components().empty() &&
        (wb == AppWorkbench::Modeling || wb == AppWorkbench::SketchTask ||
         wb == AppWorkbench::ShapeStudio || wb == AppWorkbench::SheetMetal ||
         wb == AppWorkbench::PmiAnalysis)) {
        const SafeTag leaf = resolveEditableLeafComponent(selectedComponentTag());
        if (leaf != kNullTag) {
            if (blockUiPanel_ && blockUiPanel_->isCommandActive()) onBlockUiCancel();
            if (auto* comp = assyDoc_->findComponent(leaf); comp && comp->part && assyDoc_->setActiveWorkComponent(leaf)) {
                parentPartDoc_ = partDoc_;
                partDoc_ = comp->part;
                viewport3D_->clearSelection();
                viewport3D_->clearDisplayedComponentDof();
                viewport3D_->clearGeometryDefectMarkers();
                viewport3D_->setPartDocument(partDoc_.get());
                viewport3D_->setContextAssemblyForWorkPart(assyDoc_.get(), leaf);
                editInAssembly = true;
                autoEnteredWorkPart = true;
                autoEnteredCompName = comp->instanceName;
            }
        }
    }
    if (wb != AppWorkbench::Gateway && !editInAssembly) {
        const auto kind = wb == AppWorkbench::Assemblies ? WorkspaceTabKind::Assembly :
                          wb == AppWorkbench::Drafting ? WorkspaceTabKind::Drawing : WorkspaceTabKind::Part;
        if (docTabs_.empty() || docTabs_[activeDocTabIndex_].kind != kind) {
            int found = -1;
            const bool fromAssembly = currentWorkbench_ == AppWorkbench::Assemblies;
            for (int i = 0; i < documentTabCount(); ++i) {
                const auto& tab = docTabs_[i];
                if (tab.kind != kind) continue;
                if (kind == WorkspaceTabKind::Drawing) {
                    if (fromAssembly && (tab.assemblyIndex < 0 || openAssemblies_[tab.assemblyIndex] != assyDoc_)) continue;
                    if (!fromAssembly && (tab.assemblyIndex >= 0 || (tab.partIndex >= 0 && openParts_[tab.partIndex] != partDoc_))) continue;
                }
                if (found < 0) found = i;
                if ((kind == WorkspaceTabKind::Part && openParts_[tab.partIndex] == partDoc_) ||
                    (kind == WorkspaceTabKind::Assembly && openAssemblies_[tab.assemblyIndex] == assyDoc_) ||
                    (kind == WorkspaceTabKind::Drawing && tab.sheetIndex == activeSheetIndex_ &&
                     (tab.partIndex < 0 || openParts_[tab.partIndex] == partDoc_))) {
                    found = i;
                    break;
                }
            }
            if (found >= 0) activateDocumentTab(found);
            else if (kind == WorkspaceTabKind::Assembly) createNewAssemblyTab();
            else if (kind == WorkspaceTabKind::Drawing) createNewDrawingTab();
            else createNewPartTab();
        }
    }
    if (currentWorkbench_ == AppWorkbench::SketchTask && wb != AppWorkbench::SketchTask) {
        if (viewport3D_ && viewport3D_->isInSketchTask()) {
            viewport3D_->exitSketchTask();
            regeneratePart(nullptr);
        }
        if (blockUiPanel_ &&
            blockUiPanel_->activeCommandId().startsWith("UG_SKETCH_")) {
            discardPreviewMark();
            blockUiPanel_->clearPanel();
            blockUiPanel_->setVisible(false);
            viewport3D_->setCursorPrompt({});
            setStatusPrompt(QStringLiteral("就绪"));
        }
        if (dofOrInfoStatusLabel_) {
            dofOrInfoStatusLabel_->setText(QStringLiteral("OCCT 8.0.2 · 0.001 mm"));
            dofOrInfoStatusLabel_->setToolTip(QString::fromUtf8(kKernelStatusText));
        }
    }
    if (wb != AppWorkbench::Gateway && wb != AppWorkbench::SketchTask && wb != AppWorkbench::Drafting) {
        previous3DWorkbench_ = wb;
    }
    currentWorkbench_ = wb;
    finder_->setWorkbench(wb);
    for (auto* widget : modelSelectionControls_)
        widget->setVisible(wb != AppWorkbench::Drafting && wb != AppWorkbench::SketchTask);
    for (auto* widget : sketchSelectionControls_)
        widget->setVisible(wb != AppWorkbench::Drafting);

    for (const auto& [target, action] : applicationActions_) {
        action->setChecked(target == wb);
        action->setEnabled(wb != AppWorkbench::SketchTask);
    }
    updateWindowTitleForContext();
    rebuildRibbonForWorkbench(wb);
    updateMenuBarForWidth();

    if (wb == AppWorkbench::Gateway) {
        refreshGatewayFiles();
        selectionBar_->setVisible(false);
        centralStack_->setCurrentIndex(0);
        auto* bar = gatewayScroll_->verticalScrollBar();
        bar->setValue(0);
        QTimer::singleShot(0, bar, [bar] { bar->setValue(0); });
        return;
    }

    selectionBar_->setVisible(true);
    centralStack_->setCurrentIndex(1);

    auto* vpStack = centralStack_->widget(1)->findChild<QStackedWidget*>("ViewportCanvasStack");
    if (wb == AppWorkbench::Drafting) {
        const auto& t = docTabs_[activeDocTabIndex_];
        draftingCanvas_->setSourceDocuments(partDoc_.get(), t.assemblyIndex >= 0 ? assyDoc_.get() : nullptr);
        if (vpStack) vpStack->setCurrentIndex(1);
        resourceTabs_->setCurrentIndex(4);
        draftingCanvas_->setSheet(&activeSheet());
        draftingCanvas_->update();
    } else {
        if (vpStack) vpStack->setCurrentIndex(0);
        if (wb == AppWorkbench::Assemblies) {
            viewport3D_->setAssemblyDocument(assyDoc_.get());
            resourceTabs_->setCurrentIndex(1);
        } else {
            viewport3D_->setAssemblyDocument(nullptr);
            viewport3D_->setPartDocument(partDoc_.get());
            if (resourceTabs_->currentIndex() == 4 || resourceTabs_->currentIndex() == 1) {
                resourceTabs_->setCurrentIndex(0);
            }
        }
        viewport3D_->update();
    }
    if (auto* btn = winState(this).returnToAssyNavBtn) btn->setVisible(parentPartDoc_ != nullptr);
    if (auto* btn = winState(this).enterWorkPartNavBtn) btn->setEnabled(assyDoc_ && !assyDoc_->components().empty());
    if (autoEnteredWorkPart) {
        refreshAllNavigatorsAndViewport(false);
        setStatusPrompt(QStringLiteral("原位建模 · %1 · 可在装配导航双击切换其他零件，或点击【返回总成】退出")
            .arg(QString::fromStdString(autoEnteredCompName)));
    }
}

void MainWindow::refreshAllNavigatorsAndViewport(bool fitCamera) {
    const bool dark = (themeMode_ == ThemeMode::HorizonDark);
    // 1. Refresh Part Navigator Tree: Solid Bodies [N] + Sheet & Curve Bodies [M] + History
    partNavTree_->blockSignals(true);
    partNavTree_->clear();

    std::vector<const SceneBodyObject*> solidBodies;
    std::vector<const SceneBodyObject*> sheetAndCurveBodies;
    for (const auto& b : partDoc_->activeBodies()) {
        if (b.isSheet || b.isCurve) sheetAndCurveBodies.push_back(&b);
        else solidBodies.push_back(&b);
    }

    using Status = NavigatorItemDelegate::Status;
    const auto pal = ds::palette(themeMode_);
    auto folderItem = [&](QTreeWidgetItem* parent, const QString& title, CadIconId icon, int count) {
        auto* item = new QTreeWidgetItem(parent);
        item->setText(0, title);
        item->setToolTip(0, title);
        item->setIcon(0, VectorIcons::icon(icon, dark));
        item->setData(0, kRoleNodeKind, QStringLiteral("folder"));
        item->setData(0, NavigatorItemDelegate::CountBadgeRole, count);
        item->setExpanded(count > 0);
        if (!count) item->setForeground(0, pal.textTertiary);
        return item;
    };
    auto addBodies = [&](const QString& title, CadIconId icon, const auto& bodies) {
        auto* folder = folderItem(partNavTree_->invisibleRootItem(), title, icon, static_cast<int>(bodies.size()));
        for (auto* body : bodies) {
            auto* item = new QTreeWidgetItem(folder);
            const auto kind = body->isCurve ? QStringLiteral("空间曲线") : body->isSheet ? QStringLiteral("片体") : QStringLiteral("实体");
            const auto name = body->name.empty() ? QStringLiteral("%1 #%2").arg(kind).arg(body->bodyTag)
                                                  : QString::fromStdString(body->name);
            item->setText(0, name);
            item->setToolTip(0, name);
            item->setData(0, kRoleBodyTag, static_cast<qulonglong>(body->bodyTag));
            item->setData(0, kRoleNodeKind, QStringLiteral("body"));
            item->setIcon(0, VectorIcons::icon(body->isCurve ? CadIconId::Curve3DSpline : icon, dark));
            const bool visible = partDoc_->layers().isObjectVisible(body->bodyTag);
            item->setData(1, NavigatorItemDelegate::StatusRole, static_cast<int>(visible ? Status::Visible : Status::Hidden));
            item->setData(1, NavigatorItemDelegate::VisibilityToggleRole, true);
            item->setToolTip(1, visible ? QStringLiteral("单击隐藏") : QStringLiteral("单击显示"));
            if (!visible) item->setForeground(0, pal.textDisabled);
        }
    };
    addBodies(QStringLiteral("实体"), CadIconId::Block, solidBodies);
    addBodies(QStringLiteral("片体与曲线"), CadIconId::SurfThroughCurves, sheetAndCurveBodies);

    const auto& feats = partDoc_->features();
    const int rbIdx = (partDoc_->rollbackIndex() < 0)
        ? static_cast<int>(feats.size()) - 1
        : partDoc_->rollbackIndex();

    auto* historyFolder = folderItem(partNavTree_->invisibleRootItem(), QStringLiteral("模型历史"),
                                     CadIconId::AppModeling, static_cast<int>(feats.size()));
    std::map<std::string, QTreeWidgetItem*> groups;
    auto groupFolder = [&](const std::string& name) {
        auto*& folder = groups[name];
        if (!folder) {
            folder = new QTreeWidgetItem(historyFolder);
            folder->setText(0, QString::fromStdString(name));
            folder->setToolTip(0, folder->text(0));
            folder->setIcon(0, style()->standardIcon(QStyle::SP_DirIcon));
            folder->setData(0, kRoleNodeKind, "folder");
            folder->setExpanded(true);
        }
        return folder;
    };
    for (int i = 0; i < static_cast<int>(feats.size()); ++i) {
        const auto& f = feats[static_cast<std::size_t>(i)];
        const bool isGroup = f.kind == FeatureKind::FeatureGroup;
        auto* item = isGroup ? groupFolder(f.groupName.empty() ? f.name : f.groupName) :
            new QTreeWidgetItem(f.groupName.empty() ? historyFolder : groupFolder(f.groupName));
        item->setText(0, QString::fromStdString(f.name));
        item->setData(0, kRoleFeatureTag, static_cast<qulonglong>(f.tag));
        item->setToolTip(0, item->text(0));
        item->setData(0, kRoleNodeKind, isGroup ? QStringLiteral("folder") : QStringLiteral("feature"));
        item->setData(0, NavigatorItemDelegate::RollbackMarkerRole,
                      i == rbIdx && rbIdx + 1 < static_cast<int>(feats.size()));

        CadIconId ic = CadIconId::Extrude;
        switch (f.kind) {
        case FeatureKind::TransformBody: ic = CadIconId::MoveObject; break;
        case FeatureKind::DatumCsys: ic = CadIconId::DatumCsys; break;
        case FeatureKind::DatumPlane: ic = CadIconId::DatumPlane; break;
        case FeatureKind::DatumAxis: ic = CadIconId::DatumAxis; break;
        case FeatureKind::Sketch: ic = CadIconId::SketchCreate; break;
        case FeatureKind::Extrude: ic = CadIconId::Extrude; break;
        case FeatureKind::Revolve: ic = CadIconId::Revolve; break;
        case FeatureKind::Sweep: ic = CadIconId::Sweep; break;
        case FeatureKind::Tube: ic = CadIconId::Tube; break;
        case FeatureKind::Loft: ic = CadIconId::Loft; break;
        case FeatureKind::Hole: ic = CadIconId::Hole; break;
        case FeatureKind::HelicalThread: ic = CadIconId::Thread; break;
        case FeatureKind::EdgeBlend: ic = CadIconId::EdgeBlend; break;
        case FeatureKind::Chamfer: ic = CadIconId::Chamfer; break;
        case FeatureKind::Shell: ic = CadIconId::Shell; break;
        case FeatureKind::Draft: ic = CadIconId::Draft; break;
        case FeatureKind::Rib: ic = CadIconId::Rib; break;
        case FeatureKind::TextEmboss: ic = CadIconId::TextEmboss; break;
        case FeatureKind::ShaftGroove: ic = CadIconId::ReuseBearing; break;
        case FeatureKind::MachinedSlot: ic = CadIconId::SketchSlot; break;
        case FeatureKind::TrimBody: ic = CadIconId::SurfTrim; break;
        case FeatureKind::DivideFace: ic = CadIconId::SplitBody; break;
        case FeatureKind::FaceBlend: ic = CadIconId::EdgeBlend; break;
        case FeatureKind::ScaleBody: ic = CadIconId::MoveObject; break;
        case FeatureKind::ExtractGeometry: ic = CadIconId::SurfOffset; break;
        case FeatureKind::Boolean: ic = CadIconId::BoolSubtract; break;
        case FeatureKind::SplitBody: ic = CadIconId::SplitBody; break;
        case FeatureKind::Pattern: ic = CadIconId::PatternCircular; break;
        case FeatureKind::Mirror: ic = CadIconId::MirrorBody; break;
        case FeatureKind::Cone: ic = CadIconId::Cone; break;
        case FeatureKind::Sphere: ic = CadIconId::Sphere; break;
        case FeatureKind::Cylinder: ic = CadIconId::Cylinder; break;
        case FeatureKind::Curve3D: ic = CadIconId::CurveHelix; break;
        case FeatureKind::SurfaceBuilder: ic = CadIconId::SurfThroughCurves; break;
        case FeatureKind::TrimSheet: ic = CadIconId::SurfTrim; break;
        case FeatureKind::SewSheets: ic = CadIconId::SurfSew; break;
        case FeatureKind::ThickenSheet: ic = CadIconId::SurfThicken; break;
        case FeatureKind::SheetMetalPart:
        case FeatureKind::ContourFlange: ic = CadIconId::SmdFlange; break;
        case FeatureKind::SyncDeleteFace: ic = CadIconId::SyncDeleteFace; break;
        case FeatureKind::SyncPullFace: ic = CadIconId::SyncPullFace; break;
        case FeatureKind::SyncMoveFace: ic = CadIconId::SyncMoveFace; break;
        case FeatureKind::SyncResizeCylinder: ic = CadIconId::SyncResizeFace; break;
        case FeatureKind::SyncResizeBlend: ic = CadIconId::SyncResizeBlend; break;
        default: ic = CadIconId::Block; break;
        }
        if (!isGroup) item->setIcon(0, VectorIcons::icon(ic, dark));

        Status status = Status::Ok;
        if (i > rbIdx) {
            status = Status::RolledBack;
            item->setForeground(0, pal.textDisabled);
        } else if (f.suppressed || (!f.suppressExpression.empty() &&
                   partDoc_->expressions().evaluateFormula(f.suppressExpression).value.value_or(0.0) > 0.5)) {
            status = Status::Suppressed;
            item->setForeground(0, pal.textDisabled);
        } else if (f.failed) {
            status = Status::Error;
            item->setToolTip(0, item->text(0) + '\n' + QString::fromStdString(f.errorMessage));
            item->setToolTip(1, QString::fromStdString(f.errorMessage));
        }
        item->setData(1, NavigatorItemDelegate::StatusRole, static_cast<int>(status));
    }
    for (const auto& [name, folder] : groups) {
        folder->setData(0, NavigatorItemDelegate::CountBadgeRole, folder->childCount());
        folder->setExpanded(folder->childCount() > 0);
        if (!folder->childCount()) folder->setForeground(0, pal.textTertiary);
    }
    partNavTree_->blockSignals(false);

    rollbackSlider_->blockSignals(true);
    rollbackSlider_->setMaximum(std::max(0, static_cast<int>(feats.size()) - 1));
    rollbackSlider_->setValue(std::max(0, rbIdx));
    rollbackLabel_->setText(rbIdx >= static_cast<int>(feats.size()) - 1
        ? QString("回滚: 末尾(%1)").arg(feats.size())
        : QString("回滚: #%1/%2").arg(rbIdx + 1).arg(feats.size()));
    rollbackSlider_->blockSignals(false);

    syncPinnedRevision();

    // 2. Refresh Mass & Topology Properties Table
    detailsPropTable_->setRowCount(0);
    auto addPropRow = [&](const QString& k, const QString& v) {
        const int r = detailsPropTable_->rowCount();
        detailsPropTable_->insertRow(r);
        detailsPropTable_->setItem(r, 0, new QTableWidgetItem(k));
        detailsPropTable_->setItem(r, 1, new QTableWidgetItem(v));
        detailsPropTable_->item(r, 0)->setToolTip(k);
        detailsPropTable_->item(r, 1)->setToolTip(v);
    };
    addPropRow("当前零件", QString::fromStdString(partDoc_->partName()));
    addPropRow("工程材料", QString::fromStdString(partDoc_->material().nameZh));
    addPropRow("活动实体/片体", QString("%1 实体 / %2 片体曲线").arg(solidBodies.size()).arg(sheetAndCurveBodies.size()));
    if (const auto* bodyObj = partDoc_->primarySolidBody()) {
        bool approximate = false;
        auto mp = AnalysisOps::computeFastMassProperties(bodyObj->brep, bodyObj->mesh, partDoc_->material(), &approximate);
        if (approximate && bodyObj->brep.faceCount()<=200) {
            mp=AnalysisOps::computeMassProperties(bodyObj->brep,partDoc_->material());
            approximate=false;
        }
        addPropRow("拓扑面 / 边数", QString("%1 面 / %2 边").arg(bodyObj->brep.faceCount()).arg(bodyObj->brep.edgeCount()));
        for (const auto* name : {"体积", "表面积", "零件质量", "质心 (COG)"}) addPropRow(name, {});
        updateMassRows(mp, approximate);
        if (approximate) requestExactMass(bodyObj->brep, bodyObj->bodyTag, partDoc_->material());
    }

    detailsPropTable_->doItemsLayout();
    QCoreApplication::sendPostedEvents(detailsPropTable_, QEvent::LayoutRequest);

    // 3. Refresh Expressions Table
    expressionsTable_->blockSignals(true);
    expressionsTable_->setRowCount(0);
    for (const auto& e : partDoc_->expressions().allEntries()) {
        const int r = expressionsTable_->rowCount();
        expressionsTable_->insertRow(r);
        auto* nItem = new QTableWidgetItem(QString::fromStdString(e.name));
        nItem->setFlags(nItem->flags() & ~Qt::ItemIsEditable);
        auto* fItem = new QTableWidgetItem(QString::fromStdString(e.formula));
        auto* vItem = new QTableWidgetItem(QString::number(e.cachedValue, 'f', 3));
        vItem->setFlags(vItem->flags() & ~Qt::ItemIsEditable);
        expressionsTable_->setItem(r, 0, nItem);
        expressionsTable_->setItem(r, 1, fItem);
        expressionsTable_->setItem(r, 2, vItem);
    }
    expressionsTable_->blockSignals(false);

    // 4. Refresh Assembly & Mate Trees
    const auto currentTag = assyNavTree_->currentItem() ?
        assyNavTree_->currentItem()->data(0, Qt::UserRole).toULongLong() : kNullTag;
    assyNavTree_->clear();
    auto* root = new QTreeWidgetItem(assyNavTree_);
    root->setText(0, QString::fromStdString(assyDoc_->name()));
    root->setToolTip(0, root->text(0) + QStringLiteral(" (Root Assembly)"));
    root->setIcon(0, VectorIcons::icon(CadIconId::AppAssembly, dark));
    std::map<SafeTag, QTreeWidgetItem*> nodes{{kNullTag, root}};
    for (const auto& c : assyDoc_->components()) {
        auto* it = new QTreeWidgetItem();
        nodes.emplace(c.instanceTag, it);
        it->setData(0, Qt::UserRole, static_cast<qulonglong>(c.instanceTag));
        it->setIcon(0, VectorIcons::icon(c.isSubAssemblyNode ? CadIconId::AssySubAssembly : CadIconId::AppModeling, dark));
        it->setText(0, QString::fromStdString(c.instanceName));
        const QString material = c.part ? QString::fromStdString(c.part->material().nameZh) : QStringLiteral("组件");
        QStringList details{material};
        if (c.fixed) details << QStringLiteral("固定");
        if (!c.visible) details << QStringLiteral("隐藏");
        if (c.suppressed) details << QStringLiteral("抑制");
        const bool work = c.instanceTag == assyDoc_->activeWorkComponentTag();
        if (work) {
            details << QStringLiteral("工作部件");
            it->setForeground(0, pal.accentText);
            it->setFont(0, ds::uiFont(ds::type::body, QFont::DemiBold));
        } else if (c.suppressed || !c.visible) it->setForeground(0, pal.textDisabled);
        const auto status = work ? Status::WorkPart : c.suppressed ? Status::Suppressed :
                            !c.visible ? Status::Hidden : c.fixed ? Status::Fixed : Status::None;
        it->setText(1, material);
        it->setData(1, NavigatorItemDelegate::StatusRole, static_cast<int>(status));
        it->setToolTip(0, it->text(0));
        it->setToolTip(1, details.join(QStringLiteral(" · ")));
    }
    for (const auto& c : assyDoc_->components()) {
        const auto parent = nodes.find(c.parentComponentTag);
        (parent == nodes.end() ? root : parent->second)->addChild(nodes.at(c.instanceTag));
    }
    assyNavTree_->expandAll();
    if (auto it = nodes.find(currentTag); it != nodes.end()) assyNavTree_->setCurrentItem(it->second);
    mateNavTree_->clear();
    for (const auto& m : assyDoc_->mates()) {
        auto* it = new QTreeWidgetItem(mateNavTree_);
        it->setData(0, Qt::UserRole, static_cast<qulonglong>(m.mateTag));
        QString label = QString::fromStdString(m.name);
        if (m.flipAlignment) label += QStringLiteral(" [反向]");
        it->setText(0, label);
        const auto status = m.suppressed ? Status::Suppressed : m.satisfied ? Status::Ok : Status::Warning;
        it->setData(1, NavigatorItemDelegate::StatusRole, static_cast<int>(status));
        it->setToolTip(0, label);
        it->setToolTip(1, QStringLiteral("%1 · 残差 %2").arg(m.suppressed ? QStringLiteral("抑制") :
                       m.satisfied ? QStringLiteral("满足") : QStringLiteral("冲突")).arg(m.residualError, 0, 'g', 6));
        if (m.suppressed) it->setForeground(0, pal.textDisabled);
    }

    // 5. Refresh Drawing Sheets List
    sheetNavList_->blockSignals(true);
    sheetNavList_->clear();
    for (const auto& sh : drawingSheets_) {
        sheetNavList_->addItem(QString::fromStdString(sh.sheetName));
    }
    sheetNavList_->setCurrentRow(activeSheetIndex_);
    sheetNavList_->blockSignals(false);

    if (viewport3D_) {
        if (fitCamera) viewport3D_->fitViewToScene();
        else viewport3D_->update();
    }
    if (draftingCanvas_) {
        draftingCanvas_->update();
    }
}

// ============================================================================
// Part Navigator Interactions (Body Context Menu + Parametric Feature Edit)
// ============================================================================
void MainWindow::updateDrawingSheetsForPart() {
    for (const auto& t : docTabs_) {
        if (t.kind != WorkspaceTabKind::Drawing) continue;
        if (t.assemblyIndex >= 0) {
            const auto& assembly = openAssemblies_[t.assemblyIndex];
            const bool affected = currentWorkbench_ == AppWorkbench::Assemblies
                ? assembly == assyDoc_
                : std::any_of(assembly->components().begin(), assembly->components().end(),
                    [&](const auto& component) { return component.part == partDoc_; });
            if (affected) DraftingEngine::updateSheetFromAssembly(drawingSheets_[t.sheetIndex], *assembly, true);
        } else if (currentWorkbench_ != AppWorkbench::Assemblies && t.partIndex >= 0 && openParts_[t.partIndex] == partDoc_) {
            DraftingEngine::updateSheetFromPart(drawingSheets_[t.sheetIndex], *partDoc_);
        }
    }
}

void MainWindow::createStandardDrawingViews(DrawingSheet& sheet, double scale) {
    if (!drawingUsesAssembly()) {
        DraftingEngine::createStandardThreeViewsAndIso(sheet, *partDoc_, scale, true);
        return;
    }

    // Seed the orientations before the assembly projection pass so every
    // projected edge, balloon and BOM row carries its occurrence identity.
    const auto bounds = assyDoc_->computeWorldBoundingBox();
    const auto paper = sheet.paperDimensionsMm();
    const bool third = sheet.thirdAngleProjection || sheet.standard == DrawingStandard::ASME;
    std::set<const PartDocument*> prototypes;
    for (const auto& comp : assyDoc_->components())
        if (comp.part && !comp.isSubAssemblyNode && !assyDoc_->isEffectivelySuppressed(comp))
            prototypes.insert(comp.part.get());
    const double bottom = 80 + 7.0 * prototypes.size() + 5.5 * sheet.titleBlock.technicalRequirements.size();
    const bool sideTable = bottom + 64 > paper.y && paper.x > 280;
    const double y0 = sideTable ? 48 : std::min(bottom, paper.y - 72);
    const double col = (paper.x - 40 - (sideTable ? 180 : 0)) / 3;
    const double row = (paper.y - 12 - y0) / 2;
    const double x = 30 + col * 0.5;
    const double frontY = y0 + row * (third ? 0.5 : 1.5);
    const double topY = y0 + row * (third ? 1.5 : 0.5);
    if (bounds.valid()) {
        const double limit = std::max(1.0, std::min(col, row) - 22) / std::max(0.01, bounds.size().length());
        if (scale > limit) scale = 1.0 / std::ceil(1.0 / limit);
    }
    sheet.views.clear();
    using View = StandardViewOrientation;
    auto add = [&](const char* name, View orientation, SafeTag parent, Vec2 center) -> DraftingView& {
        auto& v = sheet.views.emplace_back();
        v.viewId = sheet.views.size();
        v.name = name;
        v.orientation = orientation;
        v.parentViewId = parent;
        v.sheetPositionMm = center;
        v.scale = scale;
        return v;
    };
    add("装配主视图", View::Front, 0, {x, frontY});
    add("俯视图", View::Top, 1, {x, topY});
    add(third ? "右视图" : "左视图", third ? View::Right : View::Left, 1, {x + col, frontY});
    auto& iso = add("正等轴测图", View::Isometric, 0, {x + 2 * col, y0 + row});
    iso.showHiddenLines = iso.showAutoCenterlines = false;
    auto& section = add("装配剖视图 A-A", View::SectionAA, 2, {x + col, topY});
    if (bounds.valid()) section.sectionPlane.origin = bounds.center();
    section.sectionPlane.xAxis = {1, 0, 0};
    section.sectionPlane.yAxis = {0, 0, 1};
    section.sectionPlane.zAxis = {0, -1, 0};
    section.sectionCutLineSheetMm = {{x - col * 0.4, topY}, {x + col * 0.4, topY}};
    DraftingEngine::updateSheetFromAssembly(sheet, *assyDoc_, true);
}

bool MainWindow::verifyDrawingExport(const std::string& tabId, bool allSheets) {
    auto reject = [&] {
        setStatusPrompt("图纸与当前源文档不匹配，请切换至对应图纸或重新生成视图后导出");
        return false;
    };
    if (activeDocTabIndex_ < 0 || activeDocTabIndex_ >= documentTabCount() ||
        docTabs_[activeDocTabIndex_].tabId != tabId || drawingSheets_.empty()) return reject();
    for (int i = 0; i < static_cast<int>(drawingSheets_.size()); ++i) {
        const bool active = i == activeSheetIndex_;
        if (!allSheets && !active) continue;
        const auto owner = std::find_if(docTabs_.begin(), docTabs_.end(), [i](const auto& t) {
            return t.kind == WorkspaceTabKind::Drawing && t.sheetIndex == i;
        });
        if (owner == docTabs_.end()) return reject();
        // Names can collide across tabs. Check the actual workspace reference
        // as well as the persisted identity on the sheet.
        DrawingSheet expected;
        if (owner->assemblyIndex >= 0) {
            const auto& source = openAssemblies_[owner->assemblyIndex];
            if (active && (!drawingUsesAssembly() || source != assyDoc_)) return reject();
            drafting_detail::bindSource(expected, *source);
        } else if (owner->partIndex >= 0) {
            const auto& source = openParts_[owner->partIndex];
            if (active && (drawingUsesAssembly() || source != partDoc_)) return reject();
            drafting_detail::bindSource(expected, *source);
        } else return reject();
        const auto& sheet = drawingSheets_[i];
        if (sheet.isAssemblySheet != expected.isAssemblySheet || sheet.sourceDocumentName != expected.sourceDocumentName ||
            sheet.sourceDocumentUuid != expected.sourceDocumentUuid) return reject();
    }
    return true;
}

void MainWindow::onRollbackSliderChanged(int value) {
    const int lastIdx = static_cast<int>(partDoc_->features().size()) - 1;
    partDoc_->setRollbackIndex(value >= lastIdx ? -1 : value, true);
    refreshAllNavigatorsAndViewport(false);
}

void MainWindow::toggleBodyVisibility(SafeTag tag) {
    auto& layers = partDoc_->layers();
    if (layers.isObjectVisible(tag)) layers.hideObjects({tag});
    else layers.showObjects({tag});
    markTabDirty(activeDocTabIndex_);
}

void MainWindow::onPartTreeItemDoubleClicked(QTreeWidgetItem* item, int /*column*/) {
    if (!item) return;

    const SafeTag bodyTag = static_cast<SafeTag>(item->data(0, kRoleBodyTag).toULongLong());
    if (bodyTag != kNullTag) {
        toggleBodyVisibility(bodyTag);
        refreshAllNavigatorsAndViewport(false);
        return;
    }

    const SafeTag tag = static_cast<SafeTag>(item->data(0, kRoleFeatureTag).toULongLong());
    if (tag == kNullTag) return;
    auto* f = partDoc_->findFeature(tag);
    if (!f) return;

    if (f->kind == FeatureKind::Sketch && f->ownedSketch) {
        switchWorkbench(AppWorkbench::SketchTask);
        viewport3D_->enterSketchTask(f->ownedSketch.get(), f->tag);
        setStatusPrompt(
            QString("已进入【%1】交互草图环境 — 绘制或修改尺寸后点击【完成草图】自动更新下游特征")
                .arg(QString::fromStdString(f->name)));
        return;
    }

    const auto params = json::parse(f->paramsJson, nullptr, false);
    if (params.is_object()) {
        const auto command = QString::fromStdString(params.value("uiCommandId", std::string{}));
        if (modelingPanelKind(command) == f->kind) {
            openBlockUiForCommand(command, tag);
            return;
        }
    }
    switch (f->kind) {
    case FeatureKind::Extrude:            openBlockUiForCommand("UG_MODELING_EXTRUDED_FEATURE", tag); break;
    case FeatureKind::Revolve:            openBlockUiForCommand("UG_MODELING_REVOLVED_FEATURE", tag); break;
    case FeatureKind::Sweep:              openBlockUiForCommand("UG_MODELING_SWEEP_FEATURE", tag); break;
    case FeatureKind::Tube:               openBlockUiForCommand("UG_MODELING_TUBE_FEATURE", tag); break;
    case FeatureKind::Loft:               openBlockUiForCommand("UG_MODELING_LOFT_FEATURE", tag); break;
    case FeatureKind::Hole:               openBlockUiForCommand("UG_MODELING_HOLE_FEATURE", tag); break;
    case FeatureKind::HelicalThread:      openBlockUiForCommand("UG_MODELING_THREAD_FEATURE", tag); break;
    case FeatureKind::EdgeBlend:          openBlockUiForCommand("UG_MODELING_BLENDS_EDGE", tag); break;
    case FeatureKind::Chamfer:            openBlockUiForCommand("UG_MODELING_CHAMFER_FEATURE", tag); break;
    case FeatureKind::Shell:              openBlockUiForCommand("UG_MODELING_HOLLOW_FEATURE", tag); break;
    case FeatureKind::Draft:              openBlockUiForCommand("UG_MODELING_DRAFT_FEATURE", tag); break;
    case FeatureKind::Rib:                openBlockUiForCommand("UG_MODELING_RIB_FEATURE", tag); break;
    case FeatureKind::Block:              openBlockUiForCommand("UG_MODELING_BLOCK_FEATURE", tag); break;
    case FeatureKind::Cylinder:           openBlockUiForCommand("UG_MODELING_CYLINDER_FEATURE", tag); break;
    case FeatureKind::Cone:               openBlockUiForCommand("UG_MODELING_CONE_FEATURE", tag); break;
    case FeatureKind::Sphere:             openBlockUiForCommand("UG_MODELING_SPHERE_FEATURE", tag); break;
    case FeatureKind::Boolean:            openBlockUiForCommand("UG_MODELING_SUBTRACT", tag); break;
    case FeatureKind::SplitBody:          openBlockUiForCommand("UG_MODELING_SPLIT_FEATURE", tag); break;
    case FeatureKind::Pattern: {
        const auto params = json::parse(f->paramsJson, nullptr, false);
        const int type = params.is_object() ? params.value("patternType", 0) : 0;
        openBlockUiForCommand(type == 2 ? "UG_MODELING_PATTERN_ALONG_CURVE" :
                              type == 1 ? "UG_MODELING_PATTERN_CIRCULAR" : "UG_MODELING_PATTERN_LINEAR", tag);
        break;
    }
    case FeatureKind::TextEmboss: openBlockUiForCommand("UG_MODELING_TEXT_EMBOSS", tag); break;
    case FeatureKind::ShaftGroove: openBlockUiForCommand("UG_MODELING_GROOVE", tag); break;
    case FeatureKind::MachinedSlot: openBlockUiForCommand("UG_MODELING_SLOT", tag); break;
    case FeatureKind::TrimBody: openBlockUiForCommand("UG_MODELING_TRIM_BODY", tag); break;
    case FeatureKind::DivideFace: openBlockUiForCommand("UG_MODELING_DIVIDE_FACE", tag); break;
    case FeatureKind::FaceBlend: openBlockUiForCommand("UG_MODELING_FACE_BLEND", tag); break;
    case FeatureKind::ScaleBody: openBlockUiForCommand("UG_MODELING_SCALE_BODY", tag); break;
    case FeatureKind::ExtractGeometry: openBlockUiForCommand("UG_MODELING_EXTRACT_GEOMETRY", tag); break;
    case FeatureKind::Mirror:             openBlockUiForCommand("UG_MODELING_MIRROR_FEATURE", tag); break;
    case FeatureKind::DatumPlane:         openBlockUiForCommand("UG_DATUM_PLANE", tag); break;
    case FeatureKind::DatumAxis:          openBlockUiForCommand("UG_DATUM_AXIS", tag); break;
    case FeatureKind::DatumCsys:          openBlockUiForCommand("UG_DATUM_CSYS", tag); break;
    case FeatureKind::SyncDeleteFace:     openBlockUiForCommand("UG_ADM_DELETE_FACE", tag); break;
    case FeatureKind::SyncPullFace:       openBlockUiForCommand("UG_ADM_PULL_FACE", tag); break;
    case FeatureKind::SyncMoveFace:       openBlockUiForCommand("UG_ADM_MOVE_FACE", tag); break;
    case FeatureKind::SyncResizeCylinder: openBlockUiForCommand("UG_ADM_RESIZE_FACE", tag); break;
    case FeatureKind::SyncResizeBlend:    openBlockUiForCommand("UG_ADM_RESIZE_BLEND", tag); break;
    case FeatureKind::Curve3D:            openBlockUiForCommand("UG_CURVE_HELIX", tag); break;
    case FeatureKind::ThickenSheet:       openBlockUiForCommand("UG_SURF_THICKEN", tag); break;
    case FeatureKind::TrimSheet:          openBlockUiForCommand("UG_SURF_TRIM", tag); break;
    case FeatureKind::ContourFlange:      openBlockUiForCommand("UG_SMD_CONTOUR_FLANGE", tag); break;
    case FeatureKind::SheetMetalPart:     openBlockUiForCommand("UG_SMD_TAB", tag); break;
    default: {
        if (suppressPromptsForTests_) return;
        bool ok = false;
        const auto owner = partDoc_;
        const QString edited = QInputDialog::getMultiLineText(
            this,
            QString("编辑特征参数 — %1").arg(QString::fromStdString(f->name)),
            "特征 JSON 参数 (支持直接输入表达式变量名):",
            QString::fromStdString(f->paramsJson),
            &ok);
        if (ok && partDoc_ == owner) {
            const auto* current = owner->findFeature(tag);
            if (!current) return;
            const auto label = "编辑特征 " + current->name;
            const auto before = owner->serializeForUndoMark();
            std::string error;
            if (owner->updateFeatureAtomic(tag, edited.toStdString(), &error) != ErrorCode::Ok) {
                setStatusPrompt(QString::fromStdString(error));
                return;
            }
            owner->undoManager().setMark(UndoVisibility::VisibleToUser, label, before);
            markTabDirty(activeDocTabIndex_);
            refreshAllNavigatorsAndViewport(false);
        }
        break;
    }
    }
}

void MainWindow::onPartTreeContextMenu(const QPoint& pos) {
    if (suppressPromptsForTests_) return;
    auto* item = partNavTree_->itemAt(pos);
    if (!item) return;

    // 1. Multi-Body Node Context Menu (Show/Hide Ctrl+B, Color/Translucency Ctrl+J, Material, Mass, Export STEP/STL)
    const SafeTag bodyTag = static_cast<SafeTag>(item->data(0, kRoleBodyTag).toULongLong());
    if (bodyTag != kNullTag) {
        const auto* bodyObj = partDoc_->findBody(bodyTag);
        if (!bodyObj) return;

        QMenu bMenu(this);
        const bool isVis = partDoc_->layers().isObjectVisible(bodyTag);
        bMenu.addAction(isVis ? "隐藏此实体/片体 (Ctrl+B)" : "显示此实体/片体 (Ctrl+Shift+K)", [this, bodyTag, isVis]() {
            if (isVis) partDoc_->layers().hideObjects({bodyTag});
            else partDoc_->layers().showObjects({bodyTag});
            refreshAllNavigatorsAndViewport(false);
        });
        bMenu.addAction("编辑对象显示 (Ctrl+J)...", [this, bodyTag]() {
            TopoRef ref;
            ref.kind = SubshapeKind::Solid;
            ref.sceneBodyTag = bodyTag;
            viewport3D_->setCurrentSelection({ref});
            executeCommand("UG_EDIT_OBJECT_DISPLAY");
        });
        bMenu.addAction("指派工程材料...", [this]() { executeCommand("UG_TOOLS_MATERIAL"); });
        bMenu.addAction("测量该实体质量属性与惯性张量...", [this, bodyTag]() {
            if (partDoc_->findBody(bodyTag)) {
                TopoRef r;
                r.kind = SubshapeKind::Solid;
                r.sceneBodyTag = bodyTag;
                viewport3D_->setCurrentSelection({r});
                executeCommand("UG_ANALYZE_MASS_PROPS");
            }
        });
        bMenu.addSeparator();
        bMenu.addAction("单独导出此实体为 STEP / STL...", [this, bodyTag, owner = partDoc_]() {
            if (owner != partDoc_) return;
            const auto* b = owner->findBody(bodyTag);
            if (!b) return;
            const QString defName = QString::fromStdString((b->name.empty() ? "body" : b->name) + ".step");
            const QString path = suppressPromptsForTests_
                ? QDir::temp().filePath("ugnx_single_body_export.step")
                : QFileDialog::getSaveFileName(this, "单独导出选定实体", defName, "STEP AP242 (*.step);;STL 网格 (*.stl)");
            if (path.isEmpty() || owner != partDoc_) return;
            b = owner->findBody(bodyTag);
            if (!b) return;
            std::string err;
            ErrorCode rc = ErrorCode::Ok;
            if (path.endsWith(".stl", Qt::CaseInsensitive)) {
                rc = CadExchange::exportStl(path.toStdString(), {b->brep}, true, 0.05, &err);
            } else {
                const auto props = partDoc_->layers().objectProps(b->bodyTag);
                std::vector<ImportedStepItem> items{{b->name, b->brep,
                    props.hasCustomColor ? props.color : partDoc_->material().baseColor, true}};
                items.front().faceColors = props.faceColors;
                rc = CadExchange::exportStep(path.toStdString(), items, StepSchemaVersion::AP242, &err);
            }
            setStatusPrompt(rc == ErrorCode::Ok
                ? ("已单独导出实体至: " + path)
                : ("导出失败: " + QString::fromStdString(err)));
        });
        bMenu.exec(partNavTree_->viewport()->mapToGlobal(pos));
        return;
    }

    // 2. Feature History Item Context Menu
    const SafeTag tag = static_cast<SafeTag>(item->data(0, kRoleFeatureTag).toULongLong());
    if (tag == kNullTag) return;
    auto* f = partDoc_->findFeature(tag);
    if (!f) return;

    QMenu menu(this);
    menu.addAction("编辑特征参数...", [this, tag, owner = partDoc_]() {
        if (partDoc_ != owner) return;
        for (QTreeWidgetItemIterator it(partNavTree_); *it; ++it) {
            if ((*it)->data(0, kRoleFeatureTag).toULongLong() == tag) {
                onPartTreeItemDoubleClicked(*it, 0);
                break;
            }
        }
    });
    menu.addAction(f->suppressed ? "取消抑制特征 (Unsuppress)" : "抑制特征 (Suppress)", [this, tag, sup = f->suppressed]() {
        partDoc_->pushUndoMark("切换特征抑制");
        partDoc_->setFeatureSuppressed(tag, !sup, true);
        refreshAllNavigatorsAndViewport(false);
    });
    auto moveFeature = [this, tag, order = f->timestampOrder](int delta) {
        partDoc_->pushUndoMark("重排特征");
        const bool moved = partDoc_->reorderFeature(tag, order + delta);
        refreshAllNavigatorsAndViewport(false);
        setStatusPrompt(moved ? "已更新特征顺序" : "无法移动特征，请检查父子依赖和历史边界");
    };
    menu.addAction("上移特征 (Move Up)", [moveFeature] { moveFeature(-1); })->setEnabled(f->timestampOrder > 1);
    menu.addAction("下移特征 (Move Down)", [moveFeature] { moveFeature(1); })->setEnabled(
        f->timestampOrder > 0 && f->timestampOrder + 1 < static_cast<int>(partDoc_->features().size()));
    menu.addAction("按表达式条件抑制 (Suppress by Expression)...", [this, tag, owner = partDoc_, formula = f->suppressExpression] {
        bool ok = false;
        auto expr = QInputDialog::getText(this, "按表达式条件抑制", "抑制条件 (例如 L < 90，留空清除)",
            QLineEdit::Normal, QString::fromStdString(formula), &ok);
        if (!ok || partDoc_ != owner || !owner->findFeature(tag)) return;
        partDoc_->pushUndoMark("设置条件抑制");
        bool updated = partDoc_->setFeatureSuppressExpression(tag, expr.trimmed().toStdString());
        refreshAllNavigatorsAndViewport(false);
        if (!updated) setStatusPrompt("表达式无效或下游特征无法重新生成");
    });
    menu.addAction("归入特征组文件夹 (Feature Group)...", [this, tag, owner = partDoc_, name = f->groupName] {
        bool ok = false;
        auto group = QInputDialog::getText(this, "归入特征组文件夹", "文件夹名称 (留空移出)",
            QLineEdit::Normal, QString::fromStdString(name), &ok);
        if (!ok || partDoc_ != owner || !owner->findFeature(tag)) return;
        partDoc_->pushUndoMark("设置特征组");
        partDoc_->setFeaturesGroup({tag}, group.trimmed().toStdString());
        refreshAllNavigatorsAndViewport(false);
    });
    menu.addAction("回滚至此特征 (Rollback Here)", [this, order = f->timestampOrder]() {
        partDoc_->setRollbackIndex(order, true);
        refreshAllNavigatorsAndViewport(false);
    });
    if (f->timestampOrder > 0) {
        menu.addSeparator();
        menu.addAction("删除特征 (Delete)", [this, tag, name = f->name]() {
            partDoc_->pushUndoMark("删除 " + name);
            partDoc_->deleteFeature(tag, true);
            refreshAllNavigatorsAndViewport(false);
        });
    }
    menu.exec(partNavTree_->viewport()->mapToGlobal(pos));
}

void MainWindow::onCommandFinderReturnPressed() {
    if (finder_->isVisible()) return;
    const QString q = commandFinderEdit_->text().trimmed();
    if (q.isEmpty()) return;
    const auto matches = CommandRegistry::search(q);
    if (!matches.empty()) {
        executeCommand(matches.front()->id);
        commandFinderEdit_->clear();
    } else {
        setStatusPrompt(QString("未找到匹配 '%1' 的命令").arg(q));
    }
}

// ============================================================================
// True Non-Modal Dual-Slot 【测量 (UG_ANALYZE_MEASURE)】 Panel & 3D Overlay
// ============================================================================
void MainWindow::updateMeasurePanelAndOverlay() {
    measureController_->updateMeasure();
}

// ============================================================================
// Non-Modal Block UI Styler Dialog Construction (All Modeling, Curve, Surface,
// SMD, Assembly, Analysis, PMI & Section Commands)
// ============================================================================
std::shared_ptr<PartDocument> MainWindow::chooseComponentFile() {
    if (suppressPromptsForTests_) return {};
    const auto path = QFileDialog::getOpenFileName(this, "选择组件零件", {},
        "CAD 零件 (*.rgcad *.ugnx *.step *.stp *.iges *.igs *.brep *.stl *.obj *.step.* *.stp.* *.iges.* *.igs.* *.brep.* *.stl.* *.obj.*)");
    if (path.isEmpty()) return {};
    std::string error;
    if (brand::isNativeProjectPath(path.toStdString())) {
        WorkspaceBundle bundle;
        if (WorkspaceArchive::loadBundleFromFile(path.toStdString(), bundle, &error)) {
            QStringList names;
            std::vector<std::shared_ptr<PartDocument>> parts;
            for (const auto& p : bundle.parts) if (p) {
                names << QString("%1 · %2").arg(names.size() + 1).arg(QString::fromStdString(p->partName()));
                parts.push_back(p);
            }
            if (parts.size() == 1) return parts.front();
            if (!parts.empty()) {
                const auto pick = QInputDialog::getItem(this, "组件来源", "工程中的零件", names, 0, false);
                return pick.isEmpty() ? nullptr : parts[names.indexOf(pick)];
            }
        }
    } else {
        auto items = importCadItems(path);
        if (items.ok()) {
            auto part = std::make_shared<PartDocument>(parseCreoFilename(path.toStdString()).displayStem);
            if (appendImportedItems(*part, *items.value, error)) return part;
        } else error = items.message;
    }
    blockUiPanel_->setStatusBanner(error.empty() ? QString("文件中没有零件") : QString::fromStdString(error), true);
    return {};
}

void MainWindow::scheduleMoveInterferenceCheck() {
    moveClashTimer_->stop();
    viewport3D_->setInterferenceBodies({});
    const bool enabled = blockUiPanel_->boolValue("liveClashCheck");
    blockUiPanel_->setInfoBoxHtml("moveClashHtml", enabled ? "等待移动结束后检查干涉…" : "已关闭动态干涉检测");
    if (enabled) moveClashTimer_->start(160);
}

void MainWindow::syncMoveComponentFields(SafeTag tag) {
    const auto* comp = assyDoc_->findComponent(tag);
    if (!comp) return;
    auto& state = winState(this);
    const QSignalBlocker guard(blockUiPanel_);
    const auto world = assyDoc_->designWorldTransform(*comp);
    const auto& r = world.rot;
    // World Euler angles in X, Y, Z order (Rz * Ry * Rx).
    const double cy = std::hypot(r[0], r[3]);
    const double deg = 180.0 / std::numbers::pi;
    auto set = [&](const char* key, double value) {
        blockUiPanel_->setTextValue(key, QString::number(value, 'g', 17));
    };
    set("transX", world.trans.x);
    set("transY", world.trans.y);
    set("transZ", world.trans.z);
    set("rotXDeg", deg * (cy > 1e-12 ? std::atan2(r[7], r[8]) : std::atan2(-r[5], r[4])));
    set("rotYDeg", deg * std::atan2(-r[6], cy));
    set("rotZDeg", cy > 1e-12 ? deg * std::atan2(r[3], r[0]) : 0);
    const bool locked = comp->fixed || assyDoc_->isEffectivelySuppressed(*comp);
    if (state.moveTarget != tag) {
        state.moveTarget = tag;
        state.dragStartLocal = comp->transform;
        viewport3D_->setAssemblyMoveComponentTag(locked ? kNullTag : tag);
    }
    blockUiPanel_->setStatusBanner(locked ? "固定或抑制的组件不能移动，请先解除固定或抑制。" : "按世界坐标移动组件", locked);
}

void MainWindow::commitAssemblyTransforms(const std::string& label) {
    auto& saved = winState(this).savedAssyTransforms;
    // Snapshot all pre-dialog local poses as one undo step.
    auto swapPoses = [&] {
        for (auto& c : assyDoc_->componentsMut())
            if (auto it = saved.find(c.instanceTag); it != saved.end()) std::swap(c.transform, it->second);
    };
    swapPoses();
    assyDoc_->pushUndoMark(label);
    swapPoses();
    saved.clear();
}

void MainWindow::configureAssemblyPanel(const QString& id, const std::vector<TopoRef>& selection) {
    auto* panel = blockUiPanel_;
    auto* group = panel->addBlockGroup(CommandRegistry::findById(id)->titleZh);
    const SafeTag seed = selectedComponentTag();
    const auto* component = assyDoc_->findComponent(seed);
    auto componentCombo = [&](const QString& key, const QString& label, SafeTag initial, bool optional = false) {
        auto* combo = panel->addEnumCombo(group, key, label, {});
        combo->setObjectName(key);
        if (optional) combo->addItem("无", QVariant::fromValue<qulonglong>(kNullTag));
        for (const auto& c : assyDoc_->components()) {
            if (c.isSubAssemblyNode || assyDoc_->isEffectivelySuppressed(c) || !c.part) continue;
            combo->addItem(QString("%1 [#%2]").arg(QString::fromStdString(c.instanceName)).arg(c.instanceTag),
                           QVariant::fromValue<qulonglong>(c.instanceTag));
            if (c.instanceTag == initial) combo->setCurrentIndex(combo->count() - 1);
        }
        return combo;
    };
    auto field = [&](const QString& key, const QString& label, double value, const QString& unit = "mm") {
        return panel->addExpressionField(group, key, label, QString::number(value), unit);
    };
    auto vectorFields = [&](const QString& label, Vec3 v) {
        field("posX", label + " X", v.x);
        field("posY", label + " Y", v.y);
        field("posZ", label + " Z", v.z);
    };
    SafeTag other = kNullTag;
    for (const auto& c : assyDoc_->components())
        if (c.instanceTag != seed && c.part && !c.isSubAssemblyNode && !c.suppressed) { other = c.instanceTag; break; }

    if (id == "UG_ASSY_ARRANGEMENTS") {
        panel->addEnumCombo(group, "operation", "操作", {"保存当前布置", "切换布置"});
        QStringList names;
        for (const auto& a : assyDoc_->arrangements()) names << QString::fromStdString(a.name);
        for (const auto& preset : {"工作闭合态", "检修开盖态", "爆炸展示态"})
            if (!names.contains(preset)) names << preset;
        auto* name = panel->addEnumCombo(group, "arrangement", "布置名称", names);
        name->setObjectName("arrangement");
        name->setEditable(true);
        return;
    }
    if (id == "UG_ASSY_WAVE_LINKER") {
        auto* col = panel->addCollector(group, "source", "源组件面 / 体（橙色）", SubshapeKind::Solid, false);
        if (!selection.empty() && selection.front().componentInstanceTag) col->setSelectedRefs({selection.front()});
        componentCombo("targetInstance", "目标组件", other);
        panel->addToggle(group, "wholeBody", "链接整组实体几何", false);
        return;
    }
    if (id == "UG_ASSY_CUT") {
        auto* col = panel->addCollector(group, "targets", "选择要切除的组件（可多选）", SubshapeKind::Solid, true);
        std::vector<TopoRef> targets;
        for (const auto& r : selection) if (r.componentInstanceTag) targets.push_back(r);
        col->setSelectedRefs(targets);
        panel->addEnumCombo(group, "toolShape", "刀具体", {"圆柱孔", "矩形型腔"});
        Vec3 origin = component ? assyDoc_->designWorldTransform(*component).trans : Vec3{};
        if (!targets.empty() && targets.front().hasExactPickPoint)
            origin = contextualPickPoint(targets.front(), assyDoc_.get(),
                csysContextTransform(targets.front(), assyDoc_.get(), currentWorkbench_));
        vectorFields("世界起点", origin);
        panel->addEnumCombo(group, "direction", "深度方向", {"+Z", "−Z"});
        field("diameter", "孔径", 9);
        field("width", "型腔 X", 12);
        field("length", "型腔 Y", 18);
        field("depth", "切除深度", 50);
        return;
    }
    auto* driver = componentCombo("instance", id == "UG_ASSY_MOTION_PREVIEW" ? "主动组件" : "组件", seed);
    if (id == "UG_ASSY_PATTERN_COMPONENT") {
        panel->addEnumCombo(group, "patternType", "阵列类型", {"线性阵列", "圆周阵列", "关联孔特征自动布满紧固件"});
        panel->addEnumCombo(group, "axis", "方向 / 旋转轴", {"X", "Y", "Z"});
        field("count", "实例总数", 4, "");
        field("pitch", "线性节距", 30);
        field("span", "圆周角度", 360, "°");
        vectorFields("圆周轴心", {});
        componentCombo("host", "宿主孔组件", other);
    } else if (id == "UG_ASSY_MIRROR_COMPONENT") {
        panel->addEnumCombo(group, "plane", "镜像基准面", {"YZ", "ZX", "XY"});
        field("offset", "法向偏距", 0);
    } else if (id == "UG_ASSY_EDIT_EXPLOSION") {
        vectorFields("爆炸位移 Δ", component ? component->explosionOffset : Vec3{});
        connect(driver, &QComboBox::currentIndexChanged, driver, [this, driver] {
            if (const auto* c = assyDoc_->findComponent(driver->currentData().toULongLong())) {
                blockUiPanel_->setTextValue("posX", QString::number(c->explosionOffset.x));
                blockUiPanel_->setTextValue("posY", QString::number(c->explosionOffset.y));
                blockUiPanel_->setTextValue("posZ", QString::number(c->explosionOffset.z));
            }
        });
    } else if (id == "UG_ASSY_REPLACE_COMPONENT") {
        auto* source = panel->addEnumCombo(group, "replacement", "替换来源", {});
        source->setObjectName("replacement");
        int alternative = -1;
        for (const auto& tab : docTabs_) if (tab.kind == WorkspaceTabKind::Part) {
            source->addItem(QString::fromStdString(tab.title), tab.partIndex);
            if (alternative < 0 && component && openParts_[tab.partIndex] != component->part)
                alternative = source->count() - 1;
        }
        if (alternative >= 0) source->setCurrentIndex(alternative);
        const QStringList standards{"国标外六角螺栓", "国标内六角螺钉", "国标螺母", "平垫圈", "圆柱销", "深沟球轴承", "渐开线齿轮"};
        for (int i = 0; i < standards.size(); ++i) source->addItem(standards[i], -1 - i);
        source->addItem("从文件选择 (.rgcad / .ugnx / STEP)...");
    } else if (id == "UG_ASSY_MOTION_PREVIEW") {
        auto teeth = [](const AssemblyComponent* c) {
            if (c && c->part) for (const auto& f : c->part->features()) {
                const auto params = json::parse(f.paramsJson, nullptr, false);
                if (params.is_object() && params.contains("gearTeeth") && params["gearTeeth"].is_number())
                    return params["gearTeeth"].get<double>();
            }
            return 0.0;
        };
        SafeTag drivenTag = kNullTag;
        if (teeth(component) > 0) for (const auto& c : assyDoc_->components())
            if (c.instanceTag != seed && !c.suppressed && teeth(&c) > 0) { drivenTag = c.instanceTag; break; }
        auto* driven = componentCombo("drivenGear", "从动齿轮", drivenTag, true);
        for (const auto& c : assyDoc_->components()) winState(this).savedAssyTransforms[c.instanceTag] = c.transform;
        field("step", "角度步长", 5, "°");
        auto* slider = new QSlider(Qt::Horizontal, panel);
        slider->setObjectName("motionAngle");
        slider->setRange(-3600, 3600);
        group->addWidget(slider);
        panel->addReadOnlyInfoBox(group, "motionReport", "");
        auto* timer = new QTimer(slider);
        auto preview = [this, driver, driven, slider, teeth] {
            auto* a = assyDoc_->findComponent(driver->currentData().toULongLong());
            auto* b = assyDoc_->findComponent(driven->currentData().toULongLong());
            for (auto& c : assyDoc_->componentsMut())
                if (auto it = winState(this).savedAssyTransforms.find(c.instanceTag); it != winState(this).savedAssyTransforms.end())
                    c.transform = it->second;
            viewport3D_->setInterferenceBodies({});
            if ((a && a->fixed) || (b && b->fixed)) {
                blockUiPanel_->setInfoBoxHtml("motionReport", "固定的组件不能移动，请先解除固定。");
                viewport3D_->update();
                return;
            }
            if (!a || (b && (a == b || teeth(a) <= 0 || teeth(b) <= 0))) {
                blockUiPanel_->setInfoBoxHtml("motionReport", "选择主动组件，齿轮耦合需要两个带齿数的不同齿轮");
                viewport3D_->update();
                return;
            }
            const auto ax = assyDoc_->designWorldTransform(*a);
            const auto bx = b ? assyDoc_->designWorldTransform(*b) : RigidTransform::identity();
            const double angle = slider->value() / 10.0;
            const double ratio = b ? teeth(a) / teeth(b) : 0;
            assyDoc_->stepKinematicMotion(a->instanceTag, ax.trans, ax.applyVector({0,0,1}), angle,
                b ? b->instanceTag : kNullTag, bx.trans, bx.applyVector({0,0,1}), ratio);
            std::vector<BrepBody> collisions;
            try {
                for (const auto& p : assyDoc_->runInterferenceCheck()) if (p.interferes) collisions.push_back(p.interferenceVolumeBody);
            } catch (const std::exception& ex) {
                blockUiPanel_->setInfoBoxHtml("motionReport", "干涉检查失败 · " + QString::fromUtf8(ex.what()).toHtmlEscaped());
                viewport3D_->update();
                return;
            }
            viewport3D_->setInterferenceBodies(collisions);
            blockUiPanel_->setInfoBoxHtml("motionReport", QString("主动角 %1° · 从动角 %2° · 干涉 %3 处")
                .arg(angle).arg(-angle * ratio).arg(collisions.size()));
            viewport3D_->update();
        };
        connect(slider, &QSlider::valueChanged, slider, preview);
        connect(driver, &QComboBox::currentIndexChanged, slider, preview);
        connect(driven, &QComboBox::currentIndexChanged, slider, preview);
        auto step = [this, slider] {
            const double delta = blockUiPanel_->evalDouble("step", partDoc_->expressions(), 0);
            if (!std::isfinite(delta) || std::abs(delta) < 0.1 || std::abs(delta) > 360) {
                blockUiPanel_->setStatusBanner("角度步长绝对值应在 0.1° 至 360° 范围内", true);
                return;
            }
            int next = slider->value() + qRound(delta * 10);
            if (next > 3600) next -= 3600;
            if (next < -3600) next += 3600;
            slider->setValue(next);
        };
        connect(timer, &QTimer::timeout, slider, step);
        panel->addActionButton(group, "步进", step);
        panel->addActionButton(group, "播放 / 暂停", [timer] { if (timer->isActive()) timer->stop(); else timer->start(150); });
        preview();
    }
}

void MainWindow::updateSketchConstraintPanel(const std::vector<std::pair<int, bool>>& picked) {
    if (auto* label = blockUiPanel_->findChild<ElidedLabel*>("constraintPicked")) {
        QStringList entities;
        for (auto [id, point] : picked)
            entities << (point ? QStringLiteral("点 #%1") : QStringLiteral("曲线 #%1")).arg(id);
        label->setFullText(entities.isEmpty() ? QStringLiteral("未选图元 · 在视口中点选 1–3 个点或曲线")
                                              : QStringLiteral("已选 · %1").arg(entities.join(QStringLiteral("、"))));
    }
    blockUiPanel_->setDataTableRows("constraintTable", sketchConstraintRows(viewport3D_->activeSketch()));
}

void MainWindow::openBlockUiForCommand(const QString& commandId, SafeTag editFeatureTag) {
    previewFailed_ = false;
    modelingEditInputs_.reset();
    // Capture pre-selection BEFORE clearing previous panel state
    const std::vector<TopoRef> preSelection = viewport3D_ ? viewport3D_->currentSelection() : std::vector<TopoRef>{};

    if (blockUiPanel_->isCommandActive())
        onBlockUiCancel();
    sheetPanelBaseline_.reset();
    if (isSheetMetalMutatingSubCmd(commandId)) {
        auto* sheet = partDoc_->findFeature(editFeatureTag);
        if (!sheet) sheet = activeSheetMetalFeature(*partDoc_, preSelection.empty() ? kNullTag : preSelection.front().sceneBodyTag);
        if (!sheet || !sheet->ownedSheetMetal) {
            setStatusPrompt("请选择钣金实体，或先创建钣金突出块、将实体转换为钣金");
            return;
        }
        sheetPanelFeatureTag_ = sheet->tag;
        if (editsSheetMetalLive(commandId))
            sheetPanelBaseline_ = *sheet->ownedSheetMetal;
    }
    if (viewport3D_) {
        viewport3D_->clearPreviewBody();
        viewport3D_->clearNurbsPoleCage();
        poleBodyTag_ = kNullTag;
        viewport3D_->hideManipulator();
        viewport3D_->clearMeasurementOverlay();
        viewport3D_->setPartMoveBodyTag(kNullTag);
        if (commandId != QStringLiteral("UG_ASSY_MOVE_COMPONENT")) {
            viewport3D_->setAssemblyMoveComponentTag(kNullTag);
        }
    }
    winState(this).previewPmiTag = kNullTag;
    winState(this).savedAssyTransforms.clear();

    // PMI and sketch panels currently write live annotations or geometry during preview.
    const bool readOnlyPreview = isSketchPlacement(commandId) || (isNonFeatureInteractivePanelCmd(commandId) &&
        !commandId.startsWith("UG_SKETCH_") && !commandId.startsWith("UG_PMI_")) ||
        commandId == QStringLiteral("UG_DATUM_CSYS");
    previewUndoMark_ = readOnlyPreview ? 0 :
        partDoc_->undoManager().setMark(
        UndoVisibility::InternalMark, "DialogPreview", partDoc_->serializeForUndoMark());
    if (commandId == "UG_ANALYZE_MEASURE") {
        blockUiPanel_ = measurePanel_;
        measureController_->begin(preSelection);
        return;
    }

    const auto* cmd = CommandRegistry::findById(commandId);
    const QString title = commandId == "UG_SKETCH_CREATE" ? QStringLiteral("创建草图") : cmd ? cmd->titleZh : commandId;
    blockUiPanel_->beginCommand(commandId, title, editFeatureTag);
    blockUiPanel_->setExpressionContext(&partDoc_->expressions());
    blockUiPanel_->setVisible(true);

    json existingPj = json::object();
    std::vector<TopoRef> existingRefs;
    if (editFeatureTag != kNullTag) {
        if (const auto* f = partDoc_->findFeature(editFeatureTag)) {
            try { existingPj = json::parse(f->paramsJson); } catch (...) {}
            existingRefs = f->topoRefs;
        }
    }

    if (commandId == "UG_EDIT_MOVE_OBJECT") {
        auto* g = blockUiPanel_->addBlockGroup("移动/复制对象");
        auto* col = blockUiPanel_->addCollector(g, "targetBody", "选择目标实体或片体", SubshapeKind::Solid, false);
        auto* mode = blockUiPanel_->addEnumCombo(g, "motionMode", "运动方式", {
            "动态三轴手柄 / ΔXYZ 平移+绕轴旋转", "点到点移动 (Point to Point)",
            "绕轴旋转 (Rotate by Axis)", "坐标系到坐标系 (CSYS to CSYS)"});
        blockUiPanel_->addEnumCombo(g, "resultMode", "结果", {"移动原对象", "复制对象"});
        blockUiPanel_->addExpressionField(g, "copyCount", "复制数量 (1–20)", "1", "");
        auto vectorFields = [&](QVBoxLayout* group, const QString& key, const QString& label,
                                Vec3 defaults, const QString& unit) {
            const double values[] = {defaults.x, defaults.y, defaults.z};
            for (int i = 0; i < 3; ++i) {
                const QString axis = QString("XYZ").mid(i, 1);
                blockUiPanel_->addExpressionField(group, key + axis, label + " " + axis, QString::number(values[i]), unit);
            }
        };
        auto* delta = blockUiPanel_->addBlockGroup("平移");
        vectorFields(delta, "delta", "Δ", {}, "mm");
        auto* points = blockUiPanel_->addBlockGroup("点到点");
        vectorFields(points, "from", "起点", {}, "mm");
        vectorFields(points, "to", "终点", {}, "mm");
        auto* axis = blockUiPanel_->addBlockGroup("绕轴旋转");
        vectorFields(axis, "axisOrigin", "轴上一点", {}, "mm");
        vectorFields(axis, "axisDir", "轴方向", {0, 0, 1}, "");
        blockUiPanel_->addExpressionField(axis, "angleDeg", "旋转角", "0", "°");
        auto* frames = blockUiPanel_->addBlockGroup("坐标系映射");
        QStringList names{"绝对坐标系", "工作坐标系 WCS"};
        for (const auto& datum : partDoc_->activeDatums()) names << QString::fromStdString(datum.name);
        blockUiPanel_->addEnumCombo(frames, "fromCsys", "源坐标系", names, 0);
        blockUiPanel_->addEnumCombo(frames, "toCsys", "目标坐标系", names, 1);
        auto showGroups = [=](int index) {
            delta->parentWidget()->parentWidget()->setVisible(index == 0);
            points->parentWidget()->parentWidget()->setVisible(index == 1);
            axis->parentWidget()->parentWidget()->setVisible(index == 0 || index == 2);
            frames->parentWidget()->parentWidget()->setVisible(index == 3);
        };
        connect(mode, &QComboBox::currentIndexChanged, this, showGroups);
        showGroups(0);
        if (!preSelection.empty() && !preSelection.front().componentInstanceTag)
            col->setSelectedRefs({preSelection.front()});
        else if (const auto* body = partDoc_->primarySolidBody()) {
            TopoRef r;
            r.kind = SubshapeKind::Solid;
            r.sceneBodyTag = body->bodyTag;
            r.bodyFeatureTag = body->ownerFeatureTag;
            col->setSelectedRefs({r});
        }
        onBlockUiPreviewChanged();
        return;
    }

    if (isAssemblyDesignPanel(commandId)) {
        QSignalBlocker editing(blockUiPanel_);
        configureAssemblyPanel(commandId, preSelection);
        viewport3D_->setDualSlotHighlights(blockUiPanel_->slotRefsByIndex(0), {});
        return;
    }
    if (isEngineeringDiagnostic(commandId)) {
        const bool section = commandId == "UG_ANALYZE_SECTION_INERTIA";
        const bool assemblySection = section && currentWorkbench_ == AppWorkbench::Assemblies;
        const bool mold = isMoldDiagnostic(commandId);
        auto* group = blockUiPanel_->addBlockGroup(title);
        const QString prompt = assemblySection ? "选择实体（留空计算整个装配）" :
            section ? "选平面、基准面或闭合草图" :
            mold ? "选择实体（留空分析当前主实体）" : "选取实体或片体（留空检查当前模型）";
        auto* collector = blockUiPanel_->addCollector(group, "inspection", prompt, SubshapeKind::Solid,
                                                      !mold && (!section || assemblySection));
        if (section || mold) blockUiPanel_->setCollectorOptional("inspection", true);
        if (section) blockUiPanel_->addEnumCombo(group, "sectionSource", "截面来源",
            {"所选几何 / 中心截面", "视口剖切平面"},
            assemblySection && preSelection.empty() && viewport3D_->isDynamicSectionEnabled() ? 1 : 0);
        if (commandId == "UG_ANALYZE_THICKNESS")
            blockUiPanel_->addEnumCombo(group, "thicknessMethod", "测量方法",
                {"法向射线", "定向射线（工具栏矢量）", "内切滚动球"});
        blockUiPanel_->addReadOnlyInfoBox(group, "diagnostic", "");
        {
            QSignalBlocker initializing(blockUiPanel_);
            if (!preSelection.empty()) collector->setSelectedRefs(collector->allowMultiple() ?
                preSelection : std::vector<TopoRef>{preSelection.front()});
            else if (section && currentWorkbench_ != AppWorkbench::Assemblies && partNavTree_->currentItem()) {
                const auto tag = partNavTree_->currentItem()->data(0, kRoleFeatureTag).toULongLong();
                if (const auto* f = partDoc_->findFeature(tag); f && f->ownedSketch) {
                    TopoRef ref;
                    ref.bodyFeatureTag = f->tag;
                    ref.kind = SubshapeKind::Solid;
                    collector->setSelectedRefs({ref});
                }
            }
        }
        viewport3D_->setDualSlotHighlights(collector->selectedRefs(), {});
        updateEngineeringDiagnostic(commandId);
        return;
    }

    // --- 2. Mass Properties + Full 3x3 Inertia Tensor Report ---
    if (commandId == "UG_ANALYZE_MASS_PROPS") {
        auto* g = blockUiPanel_->addBlockGroup("精确体积 / 质心 / 3×3 惯性张量分析 (BRepGProp)");
        auto* col = blockUiPanel_->addCollector(g, "targetBody", "指定单个实体 (留空则汇总当前主实体)", SubshapeKind::Solid, false);
        if (!preSelection.empty()) col->setSelectedRefs({preSelection.front()});
        blockUiPanel_->addReadOnlyInfoBox(g, "massHtml", "");
        onBlockUiPreviewChanged();
        return;
    }

    // --- 3. 2-Body 3D Deviation Gauge Heatmap ---
    if (commandId == "UG_ANALYZE_DEVIATION") {
        auto* g = blockUiPanel_->addBlockGroup("双向表面偏差比对");
        auto* cRef = blockUiPanel_->addCollector(g, "refBody", "参考体 A (Reference)", SubshapeKind::Solid, false);
        auto* cCmp = blockUiPanel_->addCollector(g, "cmpBody", "目标体 B (Target)", SubshapeKind::Solid, false);
        blockUiPanel_->addExpressionField(g, "maxSearchMm", "最大搜索距离", "50", "mm");
        blockUiPanel_->addExpressionField(g, "tolMm", "偏差公差", "0.10", "mm");
        blockUiPanel_->addReadOnlyInfoBox(g, "devStatsHtml", "");
        {
            QSignalBlocker initializing(blockUiPanel_);
            if (!preSelection.empty()) cRef->setSelectedRefs({preSelection[0]});
            if (preSelection.size() >= 2) cCmp->setSelectedRefs({preSelection[1]});
            blockUiPanel_->activateCollector(preSelection.empty() ? "refBody" : "cmpBody");
        }
        onBlockUiPreviewChanged();
        return;
    }

    if (commandId == "UG_SKETCH_PATTERN" || commandId == "UG_SKETCH_MOVE_CURVE") {
        const bool pattern = commandId == "UG_SKETCH_PATTERN";
        auto* g = blockUiPanel_->addBlockGroup(pattern ? "草图阵列" : "移动与旋转");
        auto field = [&](const char* key, const QString& label, const char* value, const QString& unit = "mm") {
            return blockUiPanel_->addExpressionField(g, key, label, value, unit);
        };
        if (pattern) {
            auto* type = blockUiPanel_->addEnumCombo(g, "patternType", "布局", {"线性草图阵列", "圆周草图阵列"});
            field("count1", "实例数量", "3", "");
            auto* pitch = field("pitch1Mm", "第一方向节距", "20");
            auto* direction = field("directionDeg", "第一方向角", "0", "°");
            auto* count2 = field("count2", "垂直方向数量", "1", "");
            auto* pitch2 = field("pitch2Mm", "垂直方向节距", "20");
            auto* u = field("pivotU", "圆心 U", "0");
            auto* v = field("pivotV", "圆心 V", "0");
            auto* span = field("spanAngleDeg", "圆周跨角", "360", "°");
            auto showLayout = [=](int i) {
                for (auto* e : {pitch, direction, count2, pitch2}) e->parentWidget()->setVisible(i == 0);
                for (auto* e : {u, v, span}) e->parentWidget()->setVisible(i == 1);
            };
            connect(type, &QComboBox::currentIndexChanged, type, showLayout);
            showLayout(type->currentIndex());
        } else {
            field("deltaU", "U 平移", "0");
            field("deltaV", "V 平移", "0");
            field("pivotU", "旋转中心 U", "0");
            field("pivotV", "旋转中心 V", "0");
            field("rotateAngleDeg", "旋转角", "0", "°");
        }
        blockUiPanel_->setStatusBanner(pattern ? "选择草图曲线，留空时阵列全部非构造曲线" : "点击要移动或旋转的草图曲线");
        return;
    }
    if (isSketchPlacement(commandId)) {
        if (!viewport3D_->isDatumDisplayVisible()) {
            viewport3D_->setDatumDisplayVisible(true);
            winState(this).priorSketchDatumVisibility = false;
        }
        auto* panel = blockUiPanel_;
        const bool create = commandId == "UG_SKETCH_CREATE";
        const QString hostKey = create ? "hostPlane" : "hostFace";
        auto* g = panel->addBlockGroup(create ? "草图类型" : "草图支承平面");
        QComboBox* type = nullptr;
        QComboBox* mode = nullptr;
        if (create) {
            type = panel->addEnumCombo(g, "sketchType", "类型", {"在平面上", "基于路径"});
            type->setObjectName("sketchType");
            g = panel->addBlockGroup("草图平面", "planeGroup");
            mode = panel->addEnumCombo(g, "planeMethod", "平面方法",
                {"自动判断", "XC-YC 平面 (顶)", "YC-ZC 平面 (右)", "XC-ZC 平面 (前)"});
            mode->setObjectName("planeMethod");
            panel->setFooterButton(BlockUiDialogPanel::FooterButton::Apply, "应用", "确认放置并进入草图绘制");
        } else {
            featureSelector(panel, g, "sketchIdx", "已有草图", *partDoc_, editFeatureTag, false);
            mode = panel->addEnumCombo(g, "planePreset", "新平面", {"XY", "YZ", "ZX", "所选平面或基准面"});
        }
        auto* host = panel->addCollector(g, hostKey, "选择平面或基准面", SubshapeKind::Face, false);
        panel->setCollectorOptional(hostKey, true);
        const int pickedMode = create ? 0 : 3;
        connect(host, &SelectionCollectorWidget::selectionModified, mode, [mode, host, pickedMode] {
            if (!host->selectedRefs().empty()) mode->setCurrentIndex(pickedMode);
        });
        connect(mode, &QComboBox::currentIndexChanged, host, [this, host, pickedMode, hostKey](int index) {
            if (index == pickedMode) return;
            const QSignalBlocker guard(host);
            host->clearRefs();
            viewport3D_->clearSelection();
            blockUiPanel_->activateCollector(hostKey);
            onBlockUiPreviewChanged();
        });
        panel->addToggle(g, "flipNormal", "反向平面法向")->setObjectName("flipNormal");
        if (create) {
            auto* path = panel->addBlockGroup("路径位置", "pathGroup");
            panel->addCollector(path, "pathEdge", "选择路径曲线或三维边", SubshapeKind::Edge, false,
                                SlotRole::Primary, 0);
            auto* percent = panel->addExpressionField(path, "pathPercent", "弧长位置", "0", "%");
            percent->setObjectName("pathPercent");
            static_cast<ExpressionSpinEdit*>(percent)->setRange(0, 100);
            panel->addToggle(path, "pathFlipNormal", "反向路径法向")->setObjectName("pathFlipNormal");
        }
        auto* axes = panel->addBlockGroup(create ? "草图方向与原点" : "草图方向");
        panel->addEnumCombo(axes, "refAxisMode", "参考方向轴",
            {"水平参考 (X 轴)", "竖直参考 (Y 轴)"})->setObjectName("refAxisMode");
        auto* direction = panel->addCollector(axes, "refDirection", "参考方向 (面 / 圆 / 边 / 轴 / 两点，可选)",
                                               SubshapeKind::Edge, false, SlotRole::Secondary, 1);
        direction->setAdaptiveDirection(true);
        panel->setCollectorSelectionFilter("refDirection", SelectionFilterKind::NoFilter);
        panel->setCollectorOptional("refDirection", true);
        panel->addToggle(axes, "flipRefAxis", "反向参考轴")->setObjectName("flipRefAxis");
        if (create) {
            panel->addExpressionField(axes, "inPlaneAngleDeg", "平面内旋转角", "0", "°")->setObjectName("inPlaneAngleDeg");
            auto* origin = panel->addEnumCombo(axes, "originMode", "原点位置", {"平面默认原点", "指定点 / 顶点圆心"});
            origin->setObjectName("originMode");
            panel->addCollector(axes, "originRef", "选择原点参考 (顶点或圆弧边)", SubshapeKind::Vertex, false);
            panel->setCollectorOptional("originRef", true);
            panel->addExpressionField(axes, "originOffsetU", "原点偏置 U", "0", "mm")->setObjectName("originOffsetU");
            panel->addExpressionField(axes, "originOffsetV", "原点偏置 V", "0", "mm")->setObjectName("originOffsetV");

            auto showType = [panel](int index) {
                panel->beginBatchUpdate();
                panel->setGroupVisible("planeGroup", index == 0);
                panel->setGroupVisible("pathGroup", index == 1);
                panel->endBatchUpdate();
                panel->activateCollector(index == 0 ? "hostPlane" : "pathEdge");
            };
            connect(type, &QComboBox::currentIndexChanged, type, showType);
            connect(origin, &QComboBox::currentIndexChanged, origin, [panel](int index) {
                panel->setFieldRowVisible("originRef", index == 1);
                if (index == 1) panel->activateCollector("originRef");
            });
            auto reset = [panel, showType] {
                panel->setFieldRowVisible("originRef", false);
                showType(0);
            };
            connect(panel, &BlockUiDialogPanel::resetRequested, type, reset);
            reset();
        }
        if (!preSelection.empty() && pickedPlane(*partDoc_, preSelection.front()))
            host->setSelectedRefs({preSelection.front()});
        panel->activateCollector(host->selectedRefs().empty() ? hostKey : QStringLiteral("refDirection"));
        viewport3D_->setFocus();
        onBlockUiPreviewChanged();
        return;
    }

    // --- 4. Sketch Constraint Interactive Panel & Sketch Offset Panel ---
    if (commandId == "UG_SKETCH_CONSTRAINT") {
        auto* gPick = blockUiPanel_->addBlockGroup("草图几何约束构建器 (视口点选 1~3 个图元)");
        auto* pickedLabel = new ElidedLabel({}, blockUiPanel_);
        pickedLabel->setObjectName("constraintPicked");
        gPick->addWidget(pickedLabel);
        blockUiPanel_->addDataTable(gPick, "constraintTable", {"#", QStringLiteral("类型"), QStringLiteral("对象")}, {});
        updateSketchConstraintPanel(viewport3D_->pickedSketchEntities());

        const std::vector<std::pair<QString, SketchConstraintKind>> kConstraintOptions = {
            {"水平 (Horizontal — 单直线/两点)", SketchConstraintKind::Horizontal},
            {"竖直 (Vertical — 单直线/两点)", SketchConstraintKind::Vertical},
            {"固定 (Fixed — 点或曲线)", SketchConstraintKind::Fixed},
            {"重合 (Coincident — 两点)", SketchConstraintKind::Coincident},
            {"点在曲线上 (Point on Curve)", SketchConstraintKind::PointOnCurve},
            {"相切 (Tangent — 两曲线)", SketchConstraintKind::Tangent},
            {"同心 (Concentric — 两圆/圆弧)", SketchConstraintKind::Concentric},
            {"平行 (Parallel — 两直线)", SketchConstraintKind::Parallel},
            {"垂直 (Perpendicular — 两直线)", SketchConstraintKind::Perpendicular},
            {"共线 (Collinear — 两直线)", SketchConstraintKind::Collinear},
            {"中点 (Midpoint — 点与直线)", SketchConstraintKind::Midpoint},
            {"等长 (Equal Length — 两直线)", SketchConstraintKind::EqualLength},
            {"等半径 (Equal Radius — 两圆弧)", SketchConstraintKind::EqualRadius},
            {"对称 (Symmetric — 2图元+对称轴)", SketchConstraintKind::Symmetric},
        };
        QStringList cLabels;
        for (const auto& kv : kConstraintOptions) cLabels << kv.first;
        blockUiPanel_->addEnumCombo(gPick, "constraintKindIdx", "几何约束类型", cLabels, 3);

        auto applyChosenKind = [this](SketchConstraintKind kind) {
            Sketch* sk = viewport3D_->activeSketch();
            if (!sk) return;
            const auto picked = viewport3D_->pickedSketchEntities();
            auto res = SketchSolverAndTools::applyInteractiveConstraint(*sk, kind, picked);
            if (res.ok()) {
                viewport3D_->clearPickedSketchEntities();
                viewport3D_->reSolveActiveSketch();
                blockUiPanel_->setStatusBanner(
                    QStringLiteral("已施加【%1】并重算自由度")
                        .arg(QString::fromStdString(SketchSolverAndTools::constraintDisplayNameZh(kind))),
                    false);
            } else {
                blockUiPanel_->setStatusBanner(QString::fromStdString(res.message), true);
            }
            updateSketchConstraintPanel(viewport3D_->pickedSketchEntities());
        };

        blockUiPanel_->addActionButton(gPick, QStringLiteral("施加所选约束"), [this, kConstraintOptions, applyChosenKind]() {
            const int idx = std::clamp(blockUiPanel_->enumIndex("constraintKindIdx"), 0, static_cast<int>(kConstraintOptions.size()) - 1);
            applyChosenKind(kConstraintOptions[static_cast<std::size_t>(idx)].second);
        });
        blockUiPanel_->addActionChips(gPick, {
            {QStringLiteral("水平"), [applyChosenKind] { applyChosenKind(SketchConstraintKind::Horizontal); }},
            {QStringLiteral("竖直"), [applyChosenKind] { applyChosenKind(SketchConstraintKind::Vertical); }},
            {QStringLiteral("相切"), [applyChosenKind] { applyChosenKind(SketchConstraintKind::Tangent); }},
            {QStringLiteral("垂直"), [applyChosenKind] { applyChosenKind(SketchConstraintKind::Perpendicular); }},
            {QStringLiteral("同心"), [applyChosenKind] { applyChosenKind(SketchConstraintKind::Concentric); }}
        }, 2);
        blockUiPanel_->addActionButton(gPick, "清空已选图元", [this]() {
            viewport3D_->clearPickedSketchEntities();
            updateSketchConstraintPanel({});
        });

        auto* gDel = blockUiPanel_->addBlockGroup("管理与删除已有约束");
        blockUiPanel_->addExpressionField(gDel, "deleteConstraintId", "要删除的约束 #ID (0=末尾)", "0", "");
        blockUiPanel_->addActionButton(gDel, "删除指定草图约束", [this]() {
            Sketch* sk = viewport3D_->activeSketch();
            if (!sk || sk->constraints().empty()) return;
            int targetId = static_cast<int>(blockUiPanel_->evalDouble("deleteConstraintId", partDoc_->expressions(), 0.0));
            if (targetId <= 0) targetId = sk->constraints().back().id;
            if (sk->removeConstraint(targetId)) {
                viewport3D_->reSolveActiveSketch();
                updateSketchConstraintPanel(viewport3D_->pickedSketchEntities());
                blockUiPanel_->setStatusBanner(QStringLiteral("已删除约束 #%1").arg(targetId), false);
            }
        });
        blockUiPanel_->setStatusBanner("草图几何约束模式已开启：在视口点选点/曲线后点击施加约束", false);
        return;
    }

    if (commandId == "UG_SKETCH_OFFSET") {
        auto* g = blockUiPanel_->addBlockGroup("草图等距偏置曲线 (Offset Curve)");
        blockUiPanel_->addExpressionField(g, "offsetDistMm", "偏置距离", "5.0", "mm");
        blockUiPanel_->addToggle(g, "reverseOffset", "反向内侧偏置", false);
        blockUiPanel_->addActionButton(g, "一键等距偏置当前草图轮廓链", [this]() {
            Sketch* sk = viewport3D_->activeSketch();
            if (!sk) return;
            std::vector<int> ids;
            for (const auto& c : sk->curves()) {
                if (!c.construction) ids.push_back(c.id);
            }
            const double d = blockUiPanel_->evalDouble("offsetDistMm", partDoc_->expressions(), 5.0)
                * (blockUiPanel_->boolValue("reverseOffset") ? -1.0 : 1.0);
            const auto created = SketchSolverAndTools::offsetChain(*sk, ids, d);
            viewport3D_->reSolveActiveSketch();
            blockUiPanel_->setStatusBanner(QStringLiteral("已生成 %1 条等距偏置草图曲线").arg(created.size()), false);
        });
        blockUiPanel_->setStatusBanner("可在视口直接点击草图曲线偏置，或点击上方按钮整链等距偏置", false);
        return;
    }

    // --- 5. Parametric Solid Modeling & Datums ---
    if (auto kind = modelingPanelKind(commandId)) {
        if (const auto* edit = partDoc_->findFeature(editFeatureTag)) {
            modelingEditInputs_ = std::make_unique<PartDocument>(isolatedModelingHistory(*partDoc_));
            if (edit->timestampOrder > 0) modelingEditInputs_->setRollbackIndex(edit->timestampOrder - 1);
            else modelingEditInputs_->resetNewPart(partDoc_->partName(), false);
        }
        {
            QSignalBlocker constructing(blockUiPanel_);
            if (commandId.startsWith("UG_MODELING_"))
                configureModelingPanel(*kind, existingPj, existingRefs, preSelection);
            else
                configureShapePanel(*kind, existingPj, editFeatureTag ? existingRefs : preSelection);
        }
        // Panel construction suppressed the activation signals. Apply the final pickup mode now.
        if (auto* active = blockUiPanel_->activeCollector()) blockUiPanel_->activateCollector(active->slotKey());
        viewport3D_->setDualSlotHighlights(blockUiPanel_->slotRefsByIndex(0), blockUiPanel_->slotRefsByIndex(1));
        const auto* primary = partDoc_->primarySolidBody();
        if (primary && primary->brep.faceCount() > 200)
            QTimer::singleShot(100, this, [this, commandId, mark = previewUndoMark_] {
                if (blockUiPanel_->activeCommandId() == commandId && previewUndoMark_ == mark) onBlockUiPreviewChanged();
            });
        else onBlockUiPreviewChanged();
        return;
    }
    auto threadParameter = [&](const char* key, double fallback) {
        const auto it = existingPj.find(key);
        if (it == existingPj.end()) return fallback;
        if (it->is_number()) return it->get<double>();
        if (it->is_string())
            return partDoc_->expressions().evaluateFormula(it->get<std::string>()).value.value_or(fallback);
        return fallback;
    };
    if (commandId == "UG_MODELING_HOLE_FEATURE") {
        auto* gPos = blockUiPanel_->addBlockGroup("打孔位置与国标规格 (GB/ISO StandardsDb)");
        auto* col = blockUiPanel_->addCollector(gPos, "face", "点选打孔平面 (精确落点即为孔中心!)", SubshapeKind::Face, false);
        {
            QSignalBlocker initializing(blockUiPanel_);
            if (!existingRefs.empty()) col->setSelectedRefs(existingRefs);
            else if (!editFeatureTag && !preSelection.empty()) col->setSelectedRefs({preSelection.front()});
        }
        blockUiPanel_->activateCollector("face");

        auto* holeTypeCb = blockUiPanel_->addEnumCombo(
            gPos, "holeType", "孔类型",
            {"常规简单通孔", "沉头孔 (GB/T 70.1)", "埋头孔 (GB/T 70.3 90°)", "国标公制螺纹孔 (Tapped M)"},
            existingPj.value("holeType", 1));

        const QStringList stdItems = buildStandardThreadComboItems();
        const auto designation = existingPj.value("threadDesignation", std::string{});
        const auto spec = StandardsDb::lookupThreadSpec(designation);
        const bool tapped = holeTypeCb->currentIndex() == static_cast<int>(HoleType::TappedMetric);
        double diameter = threadParameter("diameterMm", 9.0);
        double pitch = threadParameter("threadPitchMm", 1.25);
        // Old custom records can contain M3 for 2.5 mm. Prefer the numeric
        // diameter, but honor an explicit pitch such as M2.5x0.35.
        double savedDia = 0, savedPitch = 0;
        if (tapped && StandardsDb::parseMetricThread(designation, savedDia, savedPitch)) {
            const bool legacyRounded = diameter != std::trunc(diameter) && savedDia == std::trunc(savedDia)
                && std::abs(diameter - savedDia) <= 0.5;
            if (savedPitch > 0 || (!legacyRounded && !(diameter < 3 && designation == "M8"))) diameter = savedDia;
            if (savedPitch > 0) pitch = savedPitch;
            else if (!existingPj.contains("threadPitchMm") || (diameter < 3 && pitch == 1.25)) {
                const auto coarse = StandardsDb::lookupThreadSpec("M" + threadNumber(diameter).toStdString());
                if (!coarse.designation.empty()) pitch = coarse.pitchMm;
            }
        }
        const int specIndex = tapped ? threadSpecIndex(stdItems, diameter, pitch)
            : stdItems.indexOf(QString::fromStdString(spec.designation));
        auto* stdCb = blockUiPanel_->addEnumCombo(gPos, "stdSpecIdx", "国标规格 (GB/ISO)", stdItems, specIndex);

        blockUiPanel_->addExpressionField(gPos, "diameterMm", "主孔径 / 螺纹公称直径", threadNumber(diameter), "mm");
        blockUiPanel_->addExpressionField(gPos, "depthMm", "孔深", QString::number(existingPj.value("depthMm", 24.0)), "mm");
        blockUiPanel_->addToggle(gPos, "throughAll", "贯通全部 (Through Body)", existingPj.value("throughAll", false));

        auto* gCb = blockUiPanel_->addBlockGroup("沉头 / 埋头 / 螺纹底孔参数");
        blockUiPanel_->addExpressionField(gCb, "cboreDiameterMm", "沉头直径 Φ", QString::number(existingPj.value("cboreDiameterMm", 14.5)), "mm");
        blockUiPanel_->addExpressionField(gCb, "cboreDepthMm", "沉头深度 H", QString::number(existingPj.value("cboreDepthMm", 8.4)), "mm");
        blockUiPanel_->addExpressionField(gCb, "csinkDiameterMm", "埋头直径 Φ", QString::number(existingPj.value("csinkDiameterMm", 16.5)), "mm");
        blockUiPanel_->addExpressionField(gCb, "csinkAngleDeg", "埋头锥角", QString::number(existingPj.value("csinkAngleDeg", 90.0)), "deg");
        blockUiPanel_->addExpressionField(gCb, "threadPitchMm", "螺距 P", threadNumber(pitch), "mm");
        blockUiPanel_->addToggle(gCb, "modelHelicalThread", "切削真实三维螺旋螺纹牙", existingPj.value("modelHelicalThread", false));
        blockUiPanel_->addReadOnlyInfoBox(gCb, "stdHoleInfoHtml",
            QStringLiteral("<span style='color:%1;'>选择上方规格（M1~M48 / G）自动查表填入底孔、通孔与沉头尺寸</span>").arg(ds::palette(themeMode_).textSecondary.name()));

        auto applyStdHoleSpec = [this, stdItems](bool fillFields) {
            const int sIdx = blockUiPanel_->enumIndex("stdSpecIdx");
            if (sIdx <= 0 || sIdx >= stdItems.size()) {
                blockUiPanel_->setInfoBoxHtml("stdHoleInfoHtml", "选择规格（M1~M48 / G）自动查表填入底孔、通孔与沉头尺寸");
                return;
            }
            const QString des = stdItems[sIdx];
            const MetricThreadSpec sp = StandardsDb::findThread(des.toStdString());
            const int hType = blockUiPanel_->enumIndex("holeType");

            QSignalBlocker blk(blockUiPanel_);
            if (fillFields) {
                const bool tapped = hType == static_cast<int>(HoleType::TappedMetric);
                blockUiPanel_->setTextValue("diameterMm", threadNumber(tapped ? sp.nominalDiaMm : sp.clearanceMediumMm));
                blockUiPanel_->setTextValue("cboreDiameterMm", threadNumber(sp.cboreDiaSocketMm));
                blockUiPanel_->setTextValue("cboreDepthMm", threadNumber(sp.cboreDepthSocketMm));
                blockUiPanel_->setTextValue("csinkDiameterMm", threadNumber(sp.csinkDia90Mm));
                blockUiPanel_->setTextValue("threadPitchMm", threadNumber(sp.pitchMm));
            }
            blockUiPanel_->setInfoBoxHtml(
                "stdHoleInfoHtml",
                QStringLiteral(
                    "<b>GB/T 196 · %1 查表参数:</b><br/>"
                    "• 建议攻丝钻头 <b style='color:%9;'>Φ%2 mm</b> (螺距 P=%3)<br/>"
                    "• GB/T 5277 中级装配通孔 = <b>Φ%4 mm</b> (精级 Φ%5)<br/>"
                    "• GB/T 70.1 内六角沉头 = <b>Φ%6 × 深 %7 mm</b><br/>"
                    "• GB/T 70.3 90°埋头直径 = <b>Φ%8 mm</b>")
                    .arg(QString::fromStdString(sp.designation))
                    .arg(sp.tapDrillDiaMm, 0, 'f', 2)
                    .arg(sp.pitchMm, 0, 'f', 2)
                    .arg(sp.clearanceMediumMm, 0, 'f', 2)
                    .arg(sp.clearanceCloseMm, 0, 'f', 2)
                    .arg(sp.cboreDiaSocketMm, 0, 'f', 2)
                    .arg(sp.cboreDepthSocketMm, 0, 'f', 2)
                    .arg(sp.csinkDia90Mm, 0, 'f', 2).arg(ds::palette(themeMode_).accentText.name()));
        };
        if (specIndex > 0) applyStdHoleSpec(false); // Restore the readout without rewriting saved dimensions.
        for (auto* combo : {stdCb, holeTypeCb})
            connect(combo, &QComboBox::currentIndexChanged, this, [this, applyStdHoleSpec](int) {
                applyStdHoleSpec(true);
                onBlockUiPreviewChanged();
            });
    }
    else if (commandId == "UG_MODELING_THREAD_FEATURE") {
        auto* g = blockUiPanel_->addBlockGroup("三维螺旋牙型螺纹 (StandardsDb + cutHelicalThread)");
        auto* col = blockUiPanel_->addCollector(g, "cylFace", "点选圆柱轴外表面或圆孔内壁", SubshapeKind::Face, false);
        {
            QSignalBlocker initializing(blockUiPanel_);
            if (!existingRefs.empty()) col->setSelectedRefs(existingRefs);
            else if (!editFeatureTag && !preSelection.empty()) col->setSelectedRefs({preSelection.front()});
        }

        const QStringList stdItems = buildStandardThreadComboItems();
        const auto spec = StandardsDb::lookupThreadSpec(existingPj.value("threadDesignation", std::string{}));
        const double diameter = threadParameter("nominalDiaMm", spec.designation.empty() ? 12.0 : spec.nominalDiaMm);
        const double pitch = threadParameter("pitchMm", spec.designation.empty() ? 1.75 : spec.pitchMm);
        auto* stdCb = blockUiPanel_->addEnumCombo(g, "stdSpecIdx", "国标规格 (GB/ISO)", stdItems,
                                                  threadSpecIndex(stdItems, diameter, pitch));
        blockUiPanel_->addExpressionField(g, "nominalDiaMm", "公称直径 d", threadNumber(diameter), "mm");
        blockUiPanel_->addExpressionField(g, "pitchMm", "螺距 P", threadNumber(pitch), "mm");
        blockUiPanel_->addExpressionField(g, "lengthMm", "有效螺纹长度", parameterText(existingPj, "lengthMm", "18"), "mm");
        blockUiPanel_->addToggle(g, "internalThread", "内螺纹 (螺孔内壁牙型)", existingPj.value("internalThread", true));

        connect(stdCb, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this, stdItems](int sIdx) {
            if (sIdx <= 0 || sIdx >= stdItems.size()) return;
            const auto sp = StandardsDb::findThread(stdItems[sIdx].toStdString());
            {
                QSignalBlocker blk(blockUiPanel_);
                blockUiPanel_->setTextValue("nominalDiaMm", QString::number(sp.nominalDiaMm, 'f', 3));
                blockUiPanel_->setTextValue("pitchMm", QString::number(sp.pitchMm, 'f', 3));
            }
            onBlockUiPreviewChanged();
        });
        auto inferThread = [this, col, stdCb]() {
            if (col->selectedRefs().empty()) return;
            const auto* bObj = resolvePartBodyForRef(*partDoc_, col->selectedRefs().front());
            if (!bObj) return;
            const int fIdx = bObj->brep.resolveFaceRef(col->selectedRefs().front());
            if (fIdx >= 1) {
                const auto fi = bObj->brep.inspectFace(fIdx);
                if (fi.kind == AnalyticSurfaceKind::Cylinder && fi.radius > 0.0) {
                    const auto sp = StandardsDb::findNearestThread(fi.radius * 2.0);
                    stdCb->setCurrentText(QString::fromStdString(sp.designation));
                }
            }
        };
        connect(col, &SelectionCollectorWidget::selectionModified, this, inferThread);
        if (!editFeatureTag) inferThread();
    }
    else if (commandId == "UG_MODELING_SWEEP_FEATURE") {
        auto* g = blockUiPanel_->addBlockGroup("沿引导线扫掠 (Sweep Along Guide)");
        auto* cSec = blockUiPanel_->addCollector(g, "secRef", "截面曲线/边 (留空则用下方圆截面)", SubshapeKind::Edge, false);
        auto* cGuide = blockUiPanel_->addCollector(g, "guideRef", "三维引导路径边 (留空则用空间引导弧)", SubshapeKind::Edge, false);
        if (preSelection.size() == 1) cGuide->setSelectedRefs({preSelection[0]});
        else if (preSelection.size() >= 2) { cSec->setSelectedRefs({preSelection[0]}); cGuide->setSelectedRefs({preSelection[1]}); }
        blockUiPanel_->addExpressionField(g, "sectionRadiusMm", "默认圆形截面半径", "5.0", "mm");
        blockUiPanel_->addEnumCombo(g, "booleanMode", "布尔运算", {"无 (新建独立体)", "求和 (Unite)", "求差 (Subtract)", "求交 (Intersect)"}, 0);
    }
    else if (commandId == "UG_MODELING_TUBE_FEATURE") {
        auto* g = blockUiPanel_->addBlockGroup("三维圆管 / 线缆特征 (Tube)");
        auto* col = blockUiPanel_->addCollector(g, "pathEdge", "点选三维路径曲线或模型边", SubshapeKind::Edge, false);
        if (!preSelection.empty()) col->setSelectedRefs({preSelection.front()});
        QStringList crvList{"(优先使用点选边，或自动空间弯管路径)"};
        for (const auto& f : partDoc_->features()) {
            if (f.kind == FeatureKind::Curve3D || f.kind == FeatureKind::Sketch) {
                crvList << QString("%1 [#%2]").arg(QString::fromStdString(f.name)).arg(f.tag);
            }
        }
        blockUiPanel_->addEnumCombo(g, "spineFeatIdx", "已有曲线特征", crvList, static_cast<int>(crvList.size()) - 1);
        blockUiPanel_->addExpressionField(g, "outerDiameterMm", "外径 OD", QString::number(existingPj.value("outerDiameterMm", 10.0)), "mm");
        blockUiPanel_->addExpressionField(g, "innerDiameterMm", "内径 ID (0=实心杆)", QString::number(existingPj.value("innerDiameterMm", 6.0)), "mm");
    }
    else if (commandId == "UG_MODELING_LOFT_FEATURE") {
        auto* g = blockUiPanel_->addBlockGroup("多截面放样通过曲线组 (Loft)");
        auto* col = blockUiPanel_->addCollector(g, "loftRefs", "点选多个截面平面或环边 (或自动组合草图)", SubshapeKind::Face, true);
        if (!preSelection.empty()) col->setSelectedRefs(preSelection);
        blockUiPanel_->addExpressionField(g, "loftHeightMm", "自动双截面放样高度", "55.0", "mm");
        blockUiPanel_->addExpressionField(g, "topScaleRatio", "顶部截面缩放比", "0.55", "");
        blockUiPanel_->addToggle(g, "makeSolid", "生成封闭实体 (否则为片体)", existingPj.value("makeSolid", true));
        blockUiPanel_->addToggle(g, "ruled", "直纹线性过渡 (Ruled)", existingPj.value("ruled", false));
    }
    else if (commandId == "UG_MODELING_BLENDS_EDGE") {
        auto* g = blockUiPanel_->addBlockGroup("要倒圆的边与半径 (Edge Blend)");
        auto* col = blockUiPanel_->addCollector(g, "edges", "在视口点选或框选一条或多条边", SubshapeKind::Edge, true);
        if (!existingRefs.empty()) col->setSelectedRefs(existingRefs);
        else if (!preSelection.empty()) col->setSelectedRefs(preSelection);
        blockUiPanel_->activateCollector("edges");
        blockUiPanel_->addExpressionField(g, "radiusStartMm", "起始半径 R1", QString::number(existingPj.value("radiusStartMm", 4.0)), "mm");
        blockUiPanel_->addExpressionField(g, "radiusEndMm", "结束半径 R2 (不同则为变半径)", QString::number(existingPj.value("radiusEndMm", 4.0)), "mm");
    }
    else if (commandId == "UG_MODELING_CHAMFER_FEATURE") {
        auto* g = blockUiPanel_->addBlockGroup("边倒斜角 (Chamfer)");
        auto* col = blockUiPanel_->addCollector(g, "edges", "点选或框选要倒斜角的边", SubshapeKind::Edge, true);
        if (!existingRefs.empty()) col->setSelectedRefs(existingRefs);
        else if (!preSelection.empty()) col->setSelectedRefs(preSelection);
        blockUiPanel_->activateCollector("edges");
        blockUiPanel_->addEnumCombo(g, "mode", "横截面方式", {"对称 (Symmetric)", "非对称双距离", "偏置与角度"}, existingPj.value("mode", 0));
        blockUiPanel_->addExpressionField(g, "distance1Mm", "距离 1", QString::number(existingPj.value("distance1Mm", 2.0)), "mm");
        blockUiPanel_->addExpressionField(g, "distance2Mm", "距离 2", QString::number(existingPj.value("distance2Mm", 2.0)), "mm");
        blockUiPanel_->addExpressionField(g, "angleDeg", "角度", QString::number(existingPj.value("angleDeg", 45.0)), "deg");
    }
    else if (commandId == "UG_MODELING_DRAFT_FEATURE") {
        auto* g = blockUiPanel_->addBlockGroup("模具侧壁拔模斜度 (Draft)");
        auto* cFaces = blockUiPanel_->addCollector(g, "draftFaces", "点选要赋予拔模斜度的侧壁面 (橙色)", SubshapeKind::Face, true);
        auto* cNeut = blockUiPanel_->addCollector(g, "neutralFace", "点选中性基准面 (竹青色，可选)", SubshapeKind::Face, false);
        if (!existingRefs.empty()) cFaces->setSelectedRefs(existingRefs);
        else if (!preSelection.empty()) cFaces->setSelectedRefs(preSelection);
        (void)cNeut;
        blockUiPanel_->activateCollector("draftFaces");
        blockUiPanel_->addEnumCombo(g, "pullPreset", "脱模方向", {"+ZC", "-ZC", "+XC", "-XC", "+YC", "-YC", "当前工具栏矢量方向"}, 0);
        blockUiPanel_->addExpressionField(g, "angleDeg", "拔模角度", QString::number(existingPj.value("angleDeg", 3.0)), "deg");
    }
    else if (commandId == "UG_MODELING_RIB_FEATURE") {
        auto* g = blockUiPanel_->addBlockGroup("加强筋板特征 (Rib)");
        QStringList skNames{"(自动生成正中竖向加强筋截面)"};
        for (const auto& f : partDoc_->features()) {
            if (f.kind == FeatureKind::Sketch) skNames << QString("%1 [#%2]").arg(QString::fromStdString(f.name)).arg(f.tag);
        }
        blockUiPanel_->addEnumCombo(g, "sketchIdx", "筋板草图轮廓", skNames, static_cast<int>(skNames.size()) - 1);
        blockUiPanel_->addExpressionField(g, "thicknessMm", "筋板壁厚", QString::number(existingPj.value("thicknessMm", 4.0)), "mm");
        blockUiPanel_->addExpressionField(g, "depthMm", "延伸高度", QString::number(existingPj.value("depthMm", 24.0)), "mm");
    }
    else if (commandId == "UG_MODELING_BLOCK_FEATURE") {
        auto* g = blockUiPanel_->addBlockGroup("长方体尺寸与布尔 (Block)");
        const Vec3 defC = jsonVec3(existingPj.value("corner", json::array()), {-50.0, -35.0, 0.0});
        blockUiPanel_->addExpressionField(g, "cx", "原点 X (左下角)", QString::number(defC.x), "mm");
        blockUiPanel_->addExpressionField(g, "cy", "原点 Y (左下角)", QString::number(defC.y), "mm");
        blockUiPanel_->addExpressionField(g, "cz", "原点 Z", QString::number(defC.z), "mm");
        blockUiPanel_->addExpressionField(g, "dx", "长度 (XC)", QString::number(existingPj.value("dx", 100.0)), "mm");
        blockUiPanel_->addExpressionField(g, "dy", "宽度 (YC)", QString::number(existingPj.value("dy", 70.0)), "mm");
        blockUiPanel_->addExpressionField(g, "dz", "高度 (ZC)", QString::number(existingPj.value("dz", 45.0)), "mm");
        blockUiPanel_->addEnumCombo(g, "booleanMode", "布尔运算", {"无 (新建独立体)", "求和", "求差", "求交"}, existingPj.value("booleanMode", 0));
    }
    else if (commandId == "UG_MODELING_CYLINDER_FEATURE") {
        auto* g = blockUiPanel_->addBlockGroup("圆柱体尺寸与布尔 (Cylinder)");
        blockUiPanel_->addExpressionField(g, "diameter", "直径 Φ", QString::number(existingPj.value("diameter", 50.0)), "mm");
        blockUiPanel_->addExpressionField(g, "height", "高度 H", QString::number(existingPj.value("height", 60.0)), "mm");
        blockUiPanel_->addEnumCombo(g, "booleanMode", "布尔运算", {"无 (新建独立体)", "求和", "求差", "求交"}, existingPj.value("booleanMode", 0));
    }
    else if (commandId == "UG_MODELING_CONE_FEATURE") {
        auto* g = blockUiPanel_->addBlockGroup("圆锥 / 圆台基本体 (Cone)");
        blockUiPanel_->addExpressionField(g, "baseDiameter", "底部直径 D1", QString::number(existingPj.value("baseDiameter", 54.0)), "mm");
        blockUiPanel_->addExpressionField(g, "topDiameter", "顶部直径 D2 (0=尖锥)", QString::number(existingPj.value("topDiameter", 18.0)), "mm");
        blockUiPanel_->addExpressionField(g, "height", "高度 H", QString::number(existingPj.value("height", 55.0)), "mm");
    }
    else if (commandId == "UG_MODELING_SPHERE_FEATURE") {
        auto* g = blockUiPanel_->addBlockGroup("球体基本体 (Sphere)");
        const Vec3 defCenter = jsonVec3(existingPj.value("center", json::array()), {0.0, 0.0, 25.0});
        blockUiPanel_->addExpressionField(g, "cx", "球心 XC", QString::number(defCenter.x), "mm");
        blockUiPanel_->addExpressionField(g, "cy", "球心 YC", QString::number(defCenter.y), "mm");
        blockUiPanel_->addExpressionField(g, "cz", "球心 ZC", QString::number(defCenter.z), "mm");
        blockUiPanel_->addExpressionField(g, "diameter", "球体直径 Φ", QString::number(existingPj.value("diameter", 50.0)), "mm");
    }
    else if (commandId == "UG_MODELING_UNITE" ||
             commandId == "UG_MODELING_SUBTRACT" ||
             commandId == "UG_MODELING_INTERSECT") {
        const int defMode = (commandId == "UG_MODELING_UNITE") ? 1 : ((commandId == "UG_MODELING_SUBTRACT") ? 2 : 3);
        auto* g = blockUiPanel_->addBlockGroup("多实体布尔组合运算 (橙色目标体 ⊕ 竹青色工具体)");
        auto* cTarget = blockUiPanel_->addCollector(g, "targetBody", "目标体 (Target Body — 橙色)", SubshapeKind::Solid, false);
        auto* cTool   = blockUiPanel_->addCollector(g, "toolBody", "工具体 (Tool Body — 竹青色)", SubshapeKind::Solid, false);
        blockUiPanel_->addEnumCombo(g, "boolOpMode", "布尔方式", {"合并求并 (Unite)", "减去求差 (Subtract)", "公共求交 (Intersect)"}, defMode - 1);
        blockUiPanel_->addToggle(g, "keepToolBody", "保留原工具体副本 (Keep Tool)", existingPj.value("keepToolBody", false));

        if (preSelection.size() >= 2) {
            cTarget->setSelectedRefs({preSelection[0]});
            cTool->setSelectedRefs({preSelection[1]});
        } else if (partDoc_->activeBodies().size() >= 2) {
            TopoRef r0; r0.kind = SubshapeKind::Solid; r0.sceneBodyTag = partDoc_->activeBodies()[0].bodyTag;
            TopoRef r1; r1.kind = SubshapeKind::Solid; r1.sceneBodyTag = partDoc_->activeBodies()[1].bodyTag;
            cTarget->setSelectedRefs({r0});
            cTool->setSelectedRefs({r1});
        } else if (preSelection.size() == 1) {
            cTarget->setSelectedRefs({preSelection[0]});
            blockUiPanel_->activateCollector("toolBody");
        }
    }
    else if (commandId == "UG_MODELING_SPLIT_FEATURE") {
        auto* g = blockUiPanel_->addBlockGroup("拆分实体为多独立体 (Split Body)");
        auto* cBody = blockUiPanel_->addCollector(g, "targetBody", "要拆分的实体 (橙色)", SubshapeKind::Solid, false);
        auto* cFace = blockUiPanel_->addCollector(g, "splitFace", "分割参考平面 (竹青色，可选)", SubshapeKind::Face, false);
        if (!preSelection.empty()) cBody->setSelectedRefs({preSelection.front()});
        (void)cFace;
        blockUiPanel_->addEnumCombo(g, "planePreset", "分割平面方位", {"ZX 平面 (Y=偏置)", "YZ 平面 (X=偏置)", "XY 平面 (Z=偏置)", "使用所选平面"}, 0);
        blockUiPanel_->addExpressionField(g, "offsetMm", "分割面偏置距离", "0.0", "mm");
    }
    else if (commandId == "UG_DATUM_PLANE") {
        auto* g = blockUiPanel_->addBlockGroup("参数化基准平面构造器 (Datum Plane)");
        blockUiPanel_->addEnumCombo(
            g, "datumMode", "构造方式",
            {"按距离偏置 (Offset)", "按角度旋转 (Angle)", "两平面中分面 (Bisector)", "空间三点定面 (3 Points)"}, 0);
        auto* cA = blockUiPanel_->addCollector(g, "faceA", "参考平面 1 (橙色，可选)", SubshapeKind::Face, false);
        auto* cB = blockUiPanel_->addCollector(g, "faceB", "参考平面 2 (竹青色 — 中分面模式)", SubshapeKind::Face, false);
        auto* cPts = blockUiPanel_->addCollector(g, "pts3", "空间三点顶点拾取 (三点模式)", SubshapeKind::Vertex, true);
        if (preSelection.size() == 1 && preSelection[0].kind == SubshapeKind::Face) cA->setSelectedRefs({preSelection[0]});
        else if (preSelection.size() >= 2) { cA->setSelectedRefs({preSelection[0]}); cB->setSelectedRefs({preSelection[1]}); }
        (void)cPts;
        blockUiPanel_->addEnumCombo(g, "basePlanePreset", "默认主平面", {"XY 平面 (+ZC)", "YZ 平面 (+XC)", "ZX 平面 (+YC)"}, 0);
        blockUiPanel_->addExpressionField(g, "offsetMm", "偏置距离", QString::number(existingPj.value("offsetMm", 40.0)), "mm");
        blockUiPanel_->addExpressionField(g, "angleDeg", "旋转角度", QString::number(existingPj.value("angleDeg", 45.0)), "deg");
    }
    else if (commandId == "UG_DATUM_AXIS") {
        auto* g = blockUiPanel_->addBlockGroup("参数化基准轴 (Datum Axis)");
        auto* c1 = blockUiPanel_->addCollector(g, "ref1", "面 / 圆 / 边 / 基准轴 / 起点", SubshapeKind::Face, false);
        auto* c2 = blockUiPanel_->addCollector(g, "ref2", "相交平面或终点 (可选)", SubshapeKind::Face, false);
        connect(c1, &SelectionCollectorWidget::selectionModified, c2, [c1,c2] {
            if (c1->selectedRefs().empty()) c2->clearRefs();
        });
        blockUiPanel_->setCollectorOptional("ref1", true); // A preset alone also defines an axis.
        for (auto key : {"ref1", "ref2"}) blockUiPanel_->setCollectorSelectionFilter(key, SelectionFilterKind::NoFilter);
        blockUiPanel_->setExtraReadyGate([this, c1, c2]() -> std::optional<QString> {
            if (c1->selectedRefs().empty()) return {};
            auto refs = c1->selectedRefs();
            if (!c2->selectedRefs().empty()) refs.push_back(c2->selectedRefs().front());
            if (refs.size() == 1 && refs.front().isDirectionPoint()) return "已选参考起点，请继续选择第 2 个点以建立方向向量";
            if (!datumAxisFromRefs(*partDoc_, refs).valid) return "请选择两个不同点或两个相交平面";
            return {};
        });
        const auto& initial = editFeatureTag ? existingRefs : preSelection;
        if (!initial.empty()) acceptCollectorPick(initial.front());
        if (initial.size() == 2 && blockUiPanel_->activeCollector() == c2) acceptCollectorPick(initial.back());
        auto* preset = blockUiPanel_->addEnumCombo(g, "axisPreset", "默认轴向",
            {"ZC 轴", "XC 轴", "YC 轴", "当前工具栏矢量方向"}, 0);
        connect(preset, &QComboBox::currentIndexChanged, c1, [this, c1, c2] {
            c2->clearRefs();
            c1->clearRefs();
            blockUiPanel_->activateCollector("ref1");
        });
    }
    else if (commandId == "UG_DATUM_CSYS") {
        auto& st = winState(this);
        st.csysPriorWcsVisible = viewport3D_->isWcsVisible();
        st.csysPriorWcsFrame = viewport3D_->wcsFrame();
        st.csysAxisAdjust = RigidTransform::identity();

        CoordinateSystem initFrame = CoordinateSystem::worldXY();
        if (currentWorkbench_ == AppWorkbench::Assemblies) {
            initFrame = assyDoc_ ? assyDoc_->referenceCsys() : viewport3D_->wcsFrame();
        } else if (editFeatureTag != kNullTag) {
            bool foundDatum = false;
            for (const auto& d : partDoc_->activeDatums()) {
                if (d.featureTag == editFeatureTag) {
                    initFrame = d.csys;
                    foundDatum = true;
                    break;
                }
            }
            if (!foundDatum) {
                const auto& cj = existingPj.contains("csys") ? existingPj["csys"] : existingPj;
                initFrame.origin = jsonVec3(cj.value("origin", json::array()), {0.0, 0.0, 0.0});
                initFrame.xAxis = jsonVec3(cj.value("xAxis", json::array()), {1.0, 0.0, 0.0}).normalized();
                initFrame.yAxis = jsonVec3(cj.value("yAxis", json::array()), {0.0, 1.0, 0.0}).normalized();
                initFrame.zAxis = jsonVec3(cj.value("zAxis", json::array()), {0.0, 0.0, 1.0}).normalized();
            }
        } else {
            bool foundPrimary = false;
            for (const auto& d : partDoc_->activeDatums()) {
                if (d.kind == FeatureKind::DatumCsys) {
                    initFrame = d.csys;
                    foundPrimary = true;
                    break;
                }
            }
            if (!foundPrimary) initFrame = partDoc_->wcs();
        }
        st.csysBaseFrame = initFrame;

        int defaultMethod = 0;
        if (editFeatureTag == kNullTag) {
            if ((preSelection.size() == 1 || preSelection.size() == 2) &&
                std::ranges::all_of(preSelection, [](const auto& r){ return r.isDirectionPoint(); })) {
                defaultMethod = 1;
            } else if (preSelection.size() == 2 &&
                preSelection[0].kind == SubshapeKind::Edge &&
                preSelection[1].kind == SubshapeKind::Edge) {
                defaultMethod = 2;
            } else if (preSelection.size() >= 3) {
                defaultMethod = 3;
            } else if (preSelection.size() == 1 &&
                       (preSelection[0].kind == SubshapeKind::Face || preSelection[0].kind == SubshapeKind::Edge)) {
                defaultMethod = 1;
            }
        }

        auto* gMode = blockUiPanel_->addBlockGroup("目标与构造方式");
        QStringList targetItems;
        if (currentWorkbench_ == AppWorkbench::Assemblies) {
            targetItems = {"重设装配基准系", "仅移动工作坐标系"};
        } else if (editFeatureTag != kNullTag) {
            targetItems = {"修改此基准坐标系"};
        } else {
            targetItems = {"重设主基准坐标系", "新建独立基准系", "仅移动工作坐标系"};
        }
        blockUiPanel_->addEnumCombo(gMode, "csysTarget", "作用目标", targetItems, 0);
        auto* methodCb = blockUiPanel_->addEnumCombo(
            gMode, "csysMethod", "构造方式",
            {
                "动态手柄 / 坐标输入",
                "点与法向 (点+面/边)",
                "两条线定坐标系",
                "三线 / 三平面交点",
                "三点定坐标系",
                "单面 / 孔心自动对齐",
            },
            defaultMethod);

        auto* gRefs = blockUiPanel_->addBlockGroup("几何参考拾取", "csysRefsGroup");
        auto* cZ = blockUiPanel_->addCollector(gRefs, "csysZRef", "ZC 法向 (自适应：面法向 / 回转轴 / 圆法向 / 边 / 两点)", SubshapeKind::Face, false, SlotRole::Primary, 0);
        cZ->setAdaptiveDirection(true);
        blockUiPanel_->setCollectorSelectionFilter("csysZRef", SelectionFilterKind::NoFilter);
        auto* cOrig = blockUiPanel_->addCollector(gRefs, "csysOriginRef", "原点位置 (点/圆心，可选)", SubshapeKind::Vertex, false, SlotRole::Construct, 2);
        blockUiPanel_->setCollectorOptional("csysOriginRef", true);
        blockUiPanel_->setCollectorSelectionFilter("csysOriginRef", SelectionFilterKind::NoFilter);
        auto* cXHint = blockUiPanel_->addCollector(gRefs, "csysXHintRef", "XC 参考方向 (自适应：面法向 / 圆法向 / 边 / 两点，可选)", SubshapeKind::Edge, false, SlotRole::Secondary, 1);
        cXHint->setAdaptiveDirection(true);
        blockUiPanel_->setCollectorOptional("csysXHintRef", true);
        blockUiPanel_->setCollectorSelectionFilter("csysXHintRef", SelectionFilterKind::NoFilter);

        auto* cL1 = blockUiPanel_->addCollector(gRefs, "csysLine1Ref", "第 1 条边 — 定义 +XC 轴", SubshapeKind::Edge, false, SlotRole::Primary, 0);
        auto* cL2 = blockUiPanel_->addCollector(gRefs, "csysLine2Ref", "第 2 条边 — 定义 XY 面与交点", SubshapeKind::Edge, false, SlotRole::Secondary, 1);
        auto* cLOv = blockUiPanel_->addCollector(gRefs, "csysOriginOverrideRef", "覆盖原点位置 (点，可选)", SubshapeKind::Vertex, false, SlotRole::Construct, 2);
        blockUiPanel_->setCollectorOptional("csysOriginOverrideRef", true);
        blockUiPanel_->setCollectorSelectionFilter("csysOriginOverrideRef", SelectionFilterKind::NoFilter);

        auto* cTri = blockUiPanel_->addCollector(gRefs, "csysTriRefs", "依次点选 3 条边或 3 个平面", SubshapeKind::Face, true, SlotRole::Primary, 0);
        blockUiPanel_->setCollectorSelectionFilter("csysTriRefs", SelectionFilterKind::NoFilter);

        auto* cP0 = blockUiPanel_->addCollector(gRefs, "csysPt0Ref", "原点 P0 (顶点/圆心/中点)", SubshapeKind::Vertex, false, SlotRole::Primary, 0);
        blockUiPanel_->setCollectorSelectionFilter("csysPt0Ref", SelectionFilterKind::NoFilter);
        auto* cP1 = blockUiPanel_->addCollector(gRefs, "csysPt1Ref", "+XC 方向点 P1", SubshapeKind::Vertex, false, SlotRole::Secondary, 1);
        blockUiPanel_->setCollectorSelectionFilter("csysPt1Ref", SelectionFilterKind::NoFilter);
        auto* cP2 = blockUiPanel_->addCollector(gRefs, "csysPt2Ref", "XY 平面点 P2", SubshapeKind::Vertex, false, SlotRole::Construct, 2);
        blockUiPanel_->setCollectorSelectionFilter("csysPt2Ref", SelectionFilterKind::NoFilter);

        auto* cAuto = blockUiPanel_->addCollector(gRefs, "csysAutoRef", "点选平面、圆柱孔或圆弧边", SubshapeKind::Face, false, SlotRole::Primary, 0);
        blockUiPanel_->setCollectorSelectionFilter("csysAutoRef", SelectionFilterKind::NoFilter);

        {
            QSignalBlocker initBlk(blockUiPanel_);
            if (defaultMethod == 1 && !preSelection.empty()) cZ->setSelectedRefs(preSelection);
            else if (defaultMethod == 2 && preSelection.size() >= 2) {
                cL1->setSelectedRefs({preSelection[0]});
                cL2->setSelectedRefs({preSelection[1]});
            } else if (defaultMethod == 3 && preSelection.size() >= 3) {
                cTri->setSelectedRefs({preSelection[0], preSelection[1], preSelection[2]});
            }
        }

        auto* gQuick = blockUiPanel_->addBlockGroup("快捷定位与轴向调整");
        auto currentSceneBounds = [this]() -> BoundingBox3D {
            if (currentWorkbench_ == AppWorkbench::Assemblies && assyDoc_) {
                return assyDoc_->computeWorldBoundingBox();
            }
            return partDoc_->computeGeometryBounds();
        };
        auto moveBaseOriginTo = [this](const Vec3& newOrigin) {
            auto& wst = winState(this);
            wst.csysBaseFrame.origin = newOrigin;
            {
                QSignalBlocker blk(blockUiPanel_);
                if (blockUiPanel_->enumIndex("csysMethod") != 0) {
                    blockUiPanel_->setEnumIndex("csysMethod", 0);
                }
                blockUiPanel_->setTextValue("ox", QString::number(newOrigin.x, 'f', 3));
                blockUiPanel_->setTextValue("oy", QString::number(newOrigin.y, 'f', 3));
                blockUiPanel_->setTextValue("oz", QString::number(newOrigin.z, 'f', 3));
                blockUiPanel_->setTextValue("offsetZMm", QStringLiteral("0.0"));
            }
            onBlockUiPreviewChanged();
        };
        blockUiPanel_->addActionChips(gQuick, {
            {QStringLiteral("移至产品中心"), [currentSceneBounds, moveBaseOriginTo]() {
                const auto bb = currentSceneBounds();
                if (bb.valid()) moveBaseOriginTo(bb.center());
            }},
            {QStringLiteral("移至底面中心"), [currentSceneBounds, moveBaseOriginTo]() {
                const auto bb = currentSceneBounds();
                if (bb.valid()) moveBaseOriginTo({bb.center().x, bb.center().y, bb.minPt.z});
            }},
            {QStringLiteral("移至几何质心"), [this, currentSceneBounds, moveBaseOriginTo]() {
                Vec3 weightedSum{0.0, 0.0, 0.0};
                double totalVol = 0.0;
                if (currentWorkbench_ == AppWorkbench::Assemblies && assyDoc_) {
                    for (const auto& c : assyDoc_->components()) {
                        if (!assyDoc_->isEffectivelyVisible(c) || c.isSubAssemblyNode || !c.part) continue;
                        const RigidTransform xf = assyDoc_->designWorldTransform(c);
                        for (const auto& b : c.part->activeBodies()) {
                            if (b.isSheet || b.isCurve || !c.part->layers().isObjectVisible(b.bodyTag)) continue;
                            const auto mp = AnalysisOps::computeFastMassProperties(b.brep, b.mesh, c.part->material());
                            if (mp.volumeMm3 > 1e-6) {
                                weightedSum = weightedSum + xf.applyPoint(mp.centerOfGravity) * mp.volumeMm3;
                                totalVol += mp.volumeMm3;
                            }
                        }
                    }
                } else {
                    for (const auto& b : partDoc_->activeBodies()) {
                        if (b.isSheet || b.isCurve || !partDoc_->layers().isObjectVisible(b.bodyTag)) continue;
                        const auto mp = AnalysisOps::computeFastMassProperties(b.brep, b.mesh, partDoc_->material());
                        if (mp.volumeMm3 > 1e-6) {
                            weightedSum = weightedSum + mp.centerOfGravity * mp.volumeMm3;
                            totalVol += mp.volumeMm3;
                        }
                    }
                }
                if (totalVol > 1e-6) moveBaseOriginTo(weightedSum / totalVol);
                else {
                    const auto bb = currentSceneBounds();
                    if (bb.valid()) moveBaseOriginTo(bb.center());
                }
            }},
            {QStringLiteral("归零绝对原点"), [this, moveBaseOriginTo]() {
                winState(this).csysBaseFrame = CoordinateSystem::worldXY();
                winState(this).csysAxisAdjust = RigidTransform::identity();
                {
                    QSignalBlocker blk(blockUiPanel_);
                    blockUiPanel_->setTextValue("rotZDeg", QStringLiteral("0.0"));
                }
                moveBaseOriginTo({0.0, 0.0, 0.0});
            }},
        }, 2);

        blockUiPanel_->addActionChips(gQuick, {
            {QStringLiteral("反向 ZC 轴"), [this]() {
                auto& wst = winState(this);
                wst.csysAxisAdjust = wst.csysAxisAdjust.compose(
                    RigidTransform::axisAngle({0, 0, 0}, {1, 0, 0}, std::numbers::pi));
                onBlockUiPreviewChanged();
            }},
            {QStringLiteral("反向 XC 轴"), [this]() {
                auto& wst = winState(this);
                wst.csysAxisAdjust = wst.csysAxisAdjust.compose(
                    RigidTransform::axisAngle({0, 0, 0}, {0, 0, 1}, std::numbers::pi));
                onBlockUiPreviewChanged();
            }},
            {QStringLiteral("绕 ZC 转 90°"), [this]() {
                auto& wst = winState(this);
                wst.csysAxisAdjust = wst.csysAxisAdjust.compose(
                    RigidTransform::axisAngle({0, 0, 0}, {0, 0, 1}, 0.5 * std::numbers::pi));
                onBlockUiPreviewChanged();
            }},
            {QStringLiteral("循环换轴 X→Y→Z"), [this]() {
                auto& wst = winState(this);
                wst.csysAxisAdjust = wst.csysAxisAdjust.compose(
                    RigidTransform::axisAngle({0, 0, 0}, Vec3{1.0, 1.0, 1.0}.normalized(), 2.0 * std::numbers::pi / 3.0));
                onBlockUiPreviewChanged();
            }},
        }, 2);

        auto* gCoords = blockUiPanel_->addBlockGroup("坐标偏置与姿态读数");
        blockUiPanel_->addExpressionField(gCoords, "ox", "原点 X", QString::number(initFrame.origin.x, 'f', 3), "mm");
        blockUiPanel_->addExpressionField(gCoords, "oy", "原点 Y", QString::number(initFrame.origin.y, 'f', 3), "mm");
        blockUiPanel_->addExpressionField(gCoords, "oz", "原点 Z", QString::number(initFrame.origin.z, 'f', 3), "mm");
        blockUiPanel_->addExpressionField(gCoords, "offsetZMm", "沿 ZC 偏置", "0.0", "mm");
        blockUiPanel_->addExpressionField(gCoords, "rotZDeg", "绕 ZC 旋转", "0.0", "°");
        blockUiPanel_->addReadOnlyInfoBox(gCoords, "csysReadoutHtml", "");

        auto syncCsysMethodUi = [this, cZ, cOrig, cXHint, cL1, cL2, cLOv, cTri, cP0, cP1, cP2, cAuto](int m) {
            blockUiPanel_->beginBatchUpdate();
            blockUiPanel_->setGroupVisible("csysRefsGroup", m != 0);
            cZ->setVisible(m == 1);
            cOrig->setVisible(m == 1);
            cXHint->setVisible(m == 1);
            cL1->setVisible(m == 2);
            cL2->setVisible(m == 2);
            cLOv->setVisible(m == 2);
            cTri->setVisible(m == 3);
            cP0->setVisible(m == 4);
            cP1->setVisible(m == 4);
            cP2->setVisible(m == 4);
            cAuto->setVisible(m == 5);
            blockUiPanel_->setFieldRowVisible("ox", m == 0);
            blockUiPanel_->setFieldRowVisible("oy", m == 0);
            blockUiPanel_->setFieldRowVisible("oz", m == 0);
            blockUiPanel_->endBatchUpdate();

            if (m == 1) blockUiPanel_->activateCollector(cZ->selectedRefs().empty() || cZ->pendingSecondPoint() ? "csysZRef" : "csysOriginRef");
            else if (m == 2) blockUiPanel_->activateCollector(cL1->selectedRefs().empty() ? "csysLine1Ref" : "csysLine2Ref");
            else if (m == 3) blockUiPanel_->activateCollector("csysTriRefs");
            else if (m == 4) blockUiPanel_->activateCollector(cP0->selectedRefs().empty() ? "csysPt0Ref" : (cP1->selectedRefs().empty() ? "csysPt1Ref" : "csysPt2Ref"));
            else if (m == 5) blockUiPanel_->activateCollector("csysAutoRef");
            onBlockUiPreviewChanged();
        };
        connect(methodCb, QOverload<int>::of(&QComboBox::currentIndexChanged), methodCb, syncCsysMethodUi);
        connect(blockUiPanel_, &BlockUiDialogPanel::resetRequested, methodCb, [this, initFrame, syncCsysMethodUi]() {
            winState(this).csysBaseFrame = initFrame;
            winState(this).csysAxisAdjust = RigidTransform::identity();
            {
                QSignalBlocker blk(blockUiPanel_);
                blockUiPanel_->setEnumIndex("csysMethod", 0);
                blockUiPanel_->setTextValue("ox", QString::number(initFrame.origin.x, 'f', 3));
                blockUiPanel_->setTextValue("oy", QString::number(initFrame.origin.y, 'f', 3));
                blockUiPanel_->setTextValue("oz", QString::number(initFrame.origin.z, 'f', 3));
                blockUiPanel_->setTextValue("offsetZMm", QStringLiteral("0.0"));
                blockUiPanel_->setTextValue("rotZDeg", QStringLiteral("0.0"));
            }
            syncCsysMethodUi(0);
        });
        syncCsysMethodUi(defaultMethod);
        return;
    }

    // --- 6. Synchronous Modeling (ADM) ---
    else if (commandId == "UG_ADM_DELETE_FACE" ||
             commandId == "UG_ADM_PULL_FACE" ||
             commandId == "UG_ADM_RESIZE_FACE" ||
             commandId == "UG_ADM_RESIZE_BLEND") {
        auto* g = blockUiPanel_->addBlockGroup("同步建模直接编辑 (支持外部导入无历史 STEP 模型!)");
        const bool multi = (commandId != "UG_ADM_RESIZE_FACE" && commandId != "UG_ADM_RESIZE_BLEND");
        auto* col = blockUiPanel_->addCollector(g, "faces", "在模型上点选目标面 (孔壁/圆角/平面)", SubshapeKind::Face, multi);
        if (!existingRefs.empty()) col->setSelectedRefs(existingRefs);
        else if (!preSelection.empty()) col->setSelectedRefs(preSelection);
        blockUiPanel_->activateCollector("faces");

        if (commandId == "UG_ADM_PULL_FACE") {
            blockUiPanel_->addExpressionField(g, "offsetDistanceMm", "拉出/偏置距离", QString::number(existingPj.value("offsetDistanceMm", 8.0)), "mm");
        } else if (commandId == "UG_ADM_RESIZE_FACE") {
            blockUiPanel_->addExpressionField(g, "newDiameterMm", "新圆柱/孔直径 Φ", QString::number(existingPj.value("newDiameterMm", 16.0)), "mm");
        } else if (commandId == "UG_ADM_RESIZE_BLEND") {
            blockUiPanel_->addExpressionField(g, "newRadiusMm", "新圆角半径 R", QString::number(existingPj.value("newRadiusMm", 6.0)), "mm");
        }
    }

    // --- 7. 3D Curves & Shape Studio Surfaces ---
    else if (commandId == "UG_CURVE_HELIX") {
        auto* g = blockUiPanel_->addBlockGroup("三维螺旋线与弹簧向导 (Helix)");
        blockUiPanel_->addExpressionField(g, "radiusStartMm", "起始半径 R1", QString::number(existingPj.value("radiusStartMm", 24.0)), "mm");
        blockUiPanel_->addExpressionField(g, "radiusEndMm", "结束半径 R2 (锥螺旋)", QString::number(existingPj.value("radiusEndMm", 24.0)), "mm");
        blockUiPanel_->addExpressionField(g, "pitchMm", "螺距 P", QString::number(existingPj.value("pitchMm", 10.0)), "mm");
        blockUiPanel_->addExpressionField(g, "turns", "螺旋圈数 N", QString::number(existingPj.value("turns", 5.0)), "");
        blockUiPanel_->addToggle(g, "rightHanded", "右旋螺旋线", existingPj.value("rightHanded", true));
        blockUiPanel_->addToggle(g, "autoCreateTube", "同时沿螺旋线生成螺旋弹簧实体", editFeatureTag == kNullTag);
        blockUiPanel_->addExpressionField(g, "springWireDiaMm", "弹簧钢丝直径 d", "4.5", "mm");
    }
    else if (commandId == "UG_CURVE_STUDIO_SPLINE") {
        auto* g = blockUiPanel_->addBlockGroup("三维艺术样条 NURBS 曲线 (3D Studio Spline)");
        auto* col = blockUiPanel_->addCollector(g, "pts", "在视口点选空间顶点/捕捉点 (≥2点，或用下方坐标)", SubshapeKind::Vertex, true);
        if (!preSelection.empty()) col->setSelectedRefs(preSelection);
        blockUiPanel_->addExpressionField(g, "spanX", "控制跨度 X", "90.0", "mm");
        blockUiPanel_->addExpressionField(g, "archY", "侧向摆幅 Y", "25.0", "mm");
        blockUiPanel_->addExpressionField(g, "archZ", "空间拱高 Z", "32.0", "mm");
        blockUiPanel_->addToggle(g, "closed", "闭合周期样条环", existingPj.value("closed", false));
    }
    else if (commandId == "UG_CURVE_BRIDGE") {
        auto* g = blockUiPanel_->addBlockGroup("空间双边 G1/G2 桥接过渡曲线 (Bridge Curve)");
        auto* c1 = blockUiPanel_->addCollector(g, "edge1", "起始边 / 曲线 1 (橙色)", SubshapeKind::Edge, false);
        auto* c2 = blockUiPanel_->addCollector(g, "edge2", "终止边 / 曲线 2 (竹青色)", SubshapeKind::Edge, false);
        if (preSelection.size() == 1) c1->setSelectedRefs({preSelection[0]});
        else if (preSelection.size() >= 2) { c1->setSelectedRefs({preSelection[0]}); c2->setSelectedRefs({preSelection[1]}); }
        blockUiPanel_->addToggle(g, "atEndA", "从曲线 1 末端引出", true);
        blockUiPanel_->addToggle(g, "atStartB", "接入曲线 2 起点", true);
        blockUiPanel_->addExpressionField(g, "tangentScale", "切向张力系数", "1.0", "");
    }
    else if (commandId == "UG_CURVE_INTERSECT") {
        auto* g = blockUiPanel_->addBlockGroup("两曲面 / 实体三维求交曲线 (Intersection Curve)");
        auto* c1 = blockUiPanel_->addCollector(g, "obj1", "第一组面或实体 (橙色)", SubshapeKind::Face, false);
        auto* c2 = blockUiPanel_->addCollector(g, "obj2", "第二组面或实体 (竹青色，留空则与斜切基准面求交)", SubshapeKind::Face, false);
        if (preSelection.size() == 1) c1->setSelectedRefs({preSelection[0]});
        else if (preSelection.size() >= 2) { c1->setSelectedRefs({preSelection[0]}); c2->setSelectedRefs({preSelection[1]}); }
        blockUiPanel_->addExpressionField(g, "planeZMm", "默认辅助求交高度 Z", "18.0", "mm");
    }
    else if (commandId == "UG_SURF_RULED") {
        auto* g = blockUiPanel_->addBlockGroup("直纹曲面片体 (Ruled Surface)");
        auto* c1 = blockUiPanel_->addCollector(g, "edge1", "第一条截面边/曲线 (橙色)", SubshapeKind::Edge, false);
        auto* c2 = blockUiPanel_->addCollector(g, "edge2", "第二条截面边/曲线 (竹青色)", SubshapeKind::Edge, false);
        if (preSelection.size() >= 2) { c1->setSelectedRefs({preSelection[0]}); c2->setSelectedRefs({preSelection[1]}); }
        blockUiPanel_->addExpressionField(g, "spanLengthMm", "默认直纹跨度", "80.0", "mm");
        blockUiPanel_->addExpressionField(g, "twistHeightMm", "默认扭转拱高", "26.0", "mm");
    }
    else if (commandId == "UG_SURF_THROUGH_CURVES") {
        auto* g = blockUiPanel_->addBlockGroup("通过曲线组自由曲面 (Through Curves Surface)");
        auto* col = blockUiPanel_->addCollector(g, "edges", "点选多条空间截面边 (留空生成三截面自由曲面)", SubshapeKind::Edge, true);
        if (!preSelection.empty()) col->setSelectedRefs(preSelection);
        blockUiPanel_->addExpressionField(g, "crownHeightMm", "中部隆起拱高", "36.0", "mm");
        blockUiPanel_->addToggle(g, "smooth", "C2 光顺样条蒙皮", true);
    }
    else if (commandId == "UG_SURF_FILL_NSIDED") {
        auto* g = blockUiPanel_->addBlockGroup("N边能量极小填充曲面 (N-Sided Fill Surface)");
        auto* col = blockUiPanel_->addCollector(g, "boundaryEdges", "点选闭合孔洞边界的多条边 (≥2条，留空用马鞍边界)", SubshapeKind::Edge, true);
        if (!preSelection.empty()) col->setSelectedRefs(preSelection);
        blockUiPanel_->addExpressionField(g, "patchRadiusMm", "默认补片尺寸半径", "42.0", "mm");
        blockUiPanel_->addExpressionField(g, "warpHeightMm", "空间马鞍起伏量", "14.0", "mm");
    }
    else if (commandId == "UG_SURF_OFFSET") {
        auto* g = blockUiPanel_->addBlockGroup("等距偏置曲面 (Offset Surface)");
        auto* col = blockUiPanel_->addCollector(g, "faceOrSheet", "点选要偏置提取的曲面或实体表面", SubshapeKind::Face, false);
        if (!preSelection.empty()) col->setSelectedRefs({preSelection.front()});
        blockUiPanel_->addExpressionField(g, "offsetMm", "法向偏置距离", "6.0", "mm");
    }
    else if (commandId == "UG_SURF_SEW") {
        auto* g = blockUiPanel_->addBlockGroup("缝合多片体为水密壳/实体 (Sew Sheets)");
        blockUiPanel_->addExpressionField(g, "toleranceMm", "缝合边界公差", "0.05", "mm");
    }
    else if (commandId == "UG_SURF_THICKEN") {
        auto* g = blockUiPanel_->addBlockGroup("曲面片体加厚为实体 (Thicken Sheet)");
        blockUiPanel_->addExpressionField(g, "thickness1Mm", "正面加厚厚度 T1", QString::number(existingPj.value("thickness1Mm", 2.5)), "mm");
        blockUiPanel_->addExpressionField(g, "thickness2Mm", "背面加厚厚度 T2", QString::number(existingPj.value("thickness2Mm", 0.0)), "mm");
    }

    // --- 8. Sheet Metal (SMD) ---
    else if (editsSheetMetalLive(commandId) || commandId == "UG_SMD_JOG" ||
             commandId == "UG_SMD_SKETCH_BEND" || commandId == "UG_SMD_CLOSED_CORNER") {
        const auto* sheet = partDoc_->findFeature(sheetPanelFeatureTag_);
        if (!sheet || !sheet->ownedSheetMetal) {
            blockUiPanel_->setStatusBanner("请先创建钣金突出块或将实体转换为钣金", true);
            return;
        }
        QSignalBlocker constructing(blockUiPanel_);
        configureSheetMetalPanel(commandId, *sheet->ownedSheetMetal, preSelection);
    }
    else if (commandId == "UG_SMD_TAB") {
        auto* g = blockUiPanel_->addBlockGroup("钣金基础突出块与折弯参数 (Tab & Preferences)");
        double defW = 120.0, defD = 80.0, defT = 1.5, defR = 1.5, defK = 0.44;
        if (const auto* f = partDoc_->findFeature(editFeatureTag); f && f->ownedSheetMetal) {
            defT = f->ownedSheetMetal->prefs.thicknessMm;
            defR = f->ownedSheetMetal->prefs.innerBendRadiusMm;
            defK = f->ownedSheetMetal->prefs.neutralKFactor;
        }
        blockUiPanel_->addExpressionField(g, "tabWidthMm", "基板长度 X", QString::number(defW), "mm");
        blockUiPanel_->addExpressionField(g, "tabDepthMm", "基板宽度 Y", QString::number(defD), "mm");
        blockUiPanel_->addExpressionField(g, "thicknessMm", "板材厚度 t", QString::number(defT), "mm");
        blockUiPanel_->addExpressionField(g, "innerBendRadiusMm", "内折弯半径 R", QString::number(defR), "mm");
        blockUiPanel_->addExpressionField(g, "neutralKFactor", "中性层 K 因子", QString::number(defK), "");
    }
    else if (commandId == "UG_SMD_FLANGE" || commandId == "UG_SMD_HEM") {
        const bool isHem = (commandId == "UG_SMD_HEM");
        auto* g = blockUiPanel_->addBlockGroup(isHem ? "钣金边缘压死卷边 (Hem Flange)" : "三维直边拾取折弯边 (Flange)");
        auto* col = blockUiPanel_->addCollector(g, "edge", "选择基板或一级、二级立壁 / 斜壁的直边，创建多级 C 形槽或 U 形回边", SubshapeKind::Edge, false);
        if (!preSelection.empty() && preSelection.front().kind == SubshapeKind::Edge) {
            col->setSelectedRefs({preSelection.front()});
        }
        blockUiPanel_->activateCollector("edge");
        blockUiPanel_->addExpressionField(g, "lengthMm", "弯边高度 L", isHem ? "14.0" : "28.0", "mm");
        blockUiPanel_->addExpressionField(g, "bendAngleDeg", "折弯角 (正向上/负向下)", "90.0", "deg");
        blockUiPanel_->addExpressionField(g, "widthRatio", "边宽占比 (0.2~1.0, <1自动止裂槽)", "1.0", "");
        blockUiPanel_->addEnumCombo(g, "insetMode", "折弯内缩基准", {"材料在内 (Material Inside)", "材料在外 (Material Outside)", "折弯在外 (Bend Outside)"}, 0);
        blockUiPanel_->addToggle(g, "hasHem", "附加 180° 安全卷边 (Hem)", isHem);
        blockUiPanel_->addExpressionField(g, "hemLengthMm", "卷边翻折长度", "6.0", "mm");
    }
    else if (commandId == "UG_SMD_CONTOUR_FLANGE") {
        auto* g = blockUiPanel_->addBlockGroup("轮廓弯边挤压钣金件 (Contour Flange)");
        blockUiPanel_->addExpressionField(g, "baseSpanMm", "底槽总宽", "90.0", "mm");
        blockUiPanel_->addExpressionField(g, "legHeightMm", "立边高度", "36.0", "mm");
        blockUiPanel_->addExpressionField(g, "lipLengthMm", "顶部翻边宽", "16.0", "mm");
        blockUiPanel_->addExpressionField(g, "extrudeWidthMm", "挤压延伸长度", "75.0", "mm");
        blockUiPanel_->addExpressionField(g, "thicknessMm", "板材厚度 t", "1.5", "mm");
        blockUiPanel_->addExpressionField(g, "innerBendRadiusMm", "内折弯圆角 R", "2.0", "mm");
    }
    else if (commandId == "UG_SMD_CUTOUT") {
        auto* g = blockUiPanel_->addBlockGroup("钣金法向冲裁除料 (Normal Cutout)");
        auto* col = blockUiPanel_->addCollector(g, "pickFace", "在钣金表面点选冲裁落点 (自动换算板面 UV!)", SubshapeKind::Face, false);
        if (!preSelection.empty()) col->setSelectedRefs({preSelection.front()});
        blockUiPanel_->addEnumCombo(g, "cutoutShape", "冲孔形状", {"圆形冲孔 (Circular)", "矩形冲槽 (Rectangular)"}, 0);
        blockUiPanel_->addExpressionField(g, "centerU", "板面中心 U", "0.0", "mm");
        blockUiPanel_->addExpressionField(g, "centerV", "板面中心 V", "0.0", "mm");
        blockUiPanel_->addExpressionField(g, "diameterOrWidthMm", "直径 / 槽宽", "14.0", "mm");
        blockUiPanel_->addExpressionField(g, "heightMm", "矩形槽高", "10.0", "mm");

        connect(col, &SelectionCollectorWidget::selectionModified, this, [this, col]() {
            if (col->selectedRefs().empty()) return;
            const auto& r = col->selectedRefs().front();
            if (auto* smf = activeSheetMetalFeature(*partDoc_, r.sceneBodyTag); smf && smf->ownedSheetMetal) {
                sheetPanelFeatureTag_ = smf->tag;
                const Vec3 pt = r.hasExactPickPoint ? r.exactPickPoint : r.centroid;
                const Vec2 uv = SheetMetalOps::projectWorldPickToSheetUV(*smf->ownedSheetMetal, pt);
                QSignalBlocker blk(blockUiPanel_);
                blockUiPanel_->setTextValue("centerU", QString::number(uv.x, 'f', 2));
                blockUiPanel_->setTextValue("centerV", QString::number(uv.y, 'f', 2));
            }
        });
    }
    else if (commandId == "UG_SMD_DIMPLE") {
        auto* g = blockUiPanel_->addBlockGroup("钣金冲压成形特征 (凹坑 / 加强筋压槽 / 百叶窗)");
        auto* col = blockUiPanel_->addCollector(g, "pickFace", "在钣金表面点选冲压位置 (自动换算 UV)", SubshapeKind::Face, false);
        if (!preSelection.empty()) col->setSelectedRefs({preSelection.front()});
        blockUiPanel_->addEnumCombo(g, "formKind", "冲压类型", {"沉凹坑 (Dimple)", "加强压槽 (Bead)", "百叶窗通风槽 (Louver)"}, 0);
        blockUiPanel_->addExpressionField(g, "startU", "起始中心 U", "0.0", "mm");
        blockUiPanel_->addExpressionField(g, "startV", "起始中心 V", "0.0", "mm");
        blockUiPanel_->addExpressionField(g, "spanLengthMm", "压槽/百叶长度", "26.0", "mm");
        blockUiPanel_->addExpressionField(g, "widthOrDiaMm", "凹坑直径 / 压槽宽", "14.0", "mm");
        blockUiPanel_->addExpressionField(g, "depthMm", "冲压成形深度", "3.2", "mm");

        connect(col, &SelectionCollectorWidget::selectionModified, this, [this, col]() {
            if (col->selectedRefs().empty()) return;
            const auto& r = col->selectedRefs().front();
            if (auto* smf = activeSheetMetalFeature(*partDoc_, r.sceneBodyTag); smf && smf->ownedSheetMetal) {
                sheetPanelFeatureTag_ = smf->tag;
                const Vec3 pt = r.hasExactPickPoint ? r.exactPickPoint : r.centroid;
                const Vec2 uv = SheetMetalOps::projectWorldPickToSheetUV(*smf->ownedSheetMetal, pt);
                QSignalBlocker blk(blockUiPanel_);
                blockUiPanel_->setTextValue("startU", QString::number(uv.x, 'f', 2));
                blockUiPanel_->setTextValue("startV", QString::number(uv.y, 'f', 2));
            }
        });
    }

    // --- 9. Assembly Component Add / 6-DOF Move / 9-Kind Constraint Solver ---
    else if (commandId == "UG_ASSY_ADD_COMPONENT") {
        auto* g = blockUiPanel_->addBlockGroup("装入组件实例到装配体 (Add Component)");
        QStringList sources;
        int activeSource = 0;
        for (const auto& tab : docTabs_) {
            if (tab.kind != WorkspaceTabKind::Part) continue;
            if (openParts_[tab.partIndex] == partDoc_) activeSource = sources.size();
            sources << QString::fromStdString(openParts_[tab.partIndex]->partName());
        }
        sources << "从外部文件导入 (.rgcad / .ugnx / STEP / IGES / BREP / STL / OBJ)";
        auto* source = blockUiPanel_->addEnumCombo(g, "sourceKind", "组件来源", sources, activeSource);
        int row = 0;
        for (const auto& tab : docTabs_)
            if (tab.kind == WorkspaceTabKind::Part) source->setItemData(row++, tab.partIndex);
        source->setObjectName("assemblySource");
        blockUiPanel_->addExpressionField(g, "posX", "放置坐标 XC", QString::number(assyDoc_->components().size() * 65.0), "mm");
        blockUiPanel_->addExpressionField(g, "posY", "放置坐标 YC", "0.0", "mm");
        blockUiPanel_->addExpressionField(g, "posZ", "放置坐标 ZC", "0.0", "mm");
        blockUiPanel_->addToggle(g, "fixComponent", "固定为基准组件 (Fix)", assyDoc_->components().empty());
        blockUiPanel_->addActionButton(g, "打开 GB/ISO 国标标准件重用库配置器...", [this]() {
            openStandardPartConfiguratorDialog("UG_REUSE_HEX_BOLT");
        });
        blockUiPanel_->setStatusBanner("点击【确定】将零件实例化装入当前装配总成，或打开标准件库装入紧固件", false);
        return;
    }
    else if (commandId == "UG_ASSY_MOVE_COMPONENT") {
        auto& state = winState(this);
        state.moveTarget = kNullTag;
        if (assyDoc_->components().empty()) {
            blockUiPanel_->setStatusBanner("装配中没有组件，请先添加组件。", true);
            return;
        }
        auto* g = blockUiPanel_->addBlockGroup("六自由度移动组件与动态防撞 (Move Component)");
        QStringList compNames;
        int defIdx = 0;
        const SafeTag curMoveTag = viewport3D_->assemblyMoveComponentTag() ?
            viewport3D_->assemblyMoveComponentTag() : selectedComponentTag();
        for (const auto& c : assyDoc_->components()) {
            state.savedAssyTransforms[c.instanceTag] = c.transform;
            if (c.instanceTag == curMoveTag) defIdx = static_cast<int>(compNames.size());
            compNames << QString("%1 [#%2]").arg(QString::fromStdString(c.instanceName)).arg(c.instanceTag);
        }
        auto* cb = blockUiPanel_->addEnumCombo(g, "compIdx", "目标组件", compNames, defIdx);
        cb->setObjectName("compIdx");
        for (int i = 0; i < cb->count(); ++i)
            cb->setItemData(i, QVariant::fromValue<qulonglong>(assyDoc_->components()[i].instanceTag));
        for (const auto& axis : {"X", "Y", "Z"})
            blockUiPanel_->addExpressionField(g, QString("trans%1").arg(axis), QString("世界位置 %1").arg(axis), "0", "mm");
        for (const auto& axis : {"X", "Y", "Z"})
            blockUiPanel_->addExpressionField(g, QString("rot%1Deg").arg(axis), QString("世界旋转角 %1").arg(axis), "0", "deg");
        blockUiPanel_->addToggle(g, "liveClashCheck", "移动时实时检测碰撞干涉", true);
        blockUiPanel_->addReadOnlyInfoBox(g, "moveClashHtml", "可直接在视口拖拽三轴箭头或旋转环移动组件");
        syncMoveComponentFields(cb->currentData().toULongLong());
        return;
    }
    else if (commandId == "UG_ASSY_MATE_TOUCH" ||
             commandId == "UG_ASSY_MATE_CONCENTRIC" ||
             commandId == "UG_ASSY_MATE_DISTANCE") {
        int defKindIdx = 0;
        if (commandId == "UG_ASSY_MATE_CONCENTRIC") defKindIdx = 2;
        else if (commandId == "UG_ASSY_MATE_DISTANCE") defKindIdx = 3;

        auto* g = blockUiPanel_->addBlockGroup("双组件三维装配约束求解器 (LIBASSY 6-DOF)");
        auto* cA = blockUiPanel_->addCollector(g, "compARef", "组件 1 几何面 / 圆孔轴边 (橙色)", SubshapeKind::Face, false);
        auto* cB = blockUiPanel_->addCollector(g, "compBRef", "组件 2 几何面 / 圆孔轴边 (竹青色)", SubshapeKind::Face, false);
        blockUiPanel_->addEnumCombo(
            g, "mateKind", "配合约束类型",
            {"接触贴合 (Touch)", "共面对齐 (Align)", "同心/同轴 (Concentric)", "偏置距离 (Distance)",
             "平行 (Parallel)", "垂直 (Perpendicular)", "指定角度 (Angle)", "居中对称 (Center)", "完全固定 (Fix)"},
            defKindIdx);
        blockUiPanel_->addExpressionField(
            g, "mateValue", "距离 / 角度值",
            (commandId == "UG_ASSY_MATE_DISTANCE") ? "10.0" : "0.0", "mm/deg");
        auto* flipChk = blockUiPanel_->addToggle(g, "flipAlignment", "反转法向/轴线对齐方向", false);
        blockUiPanel_->addActionButton(g, "⇄ 一键翻转配合对齐方向 (Flip Alignment)", [flipChk]() {
            if (flipChk) flipChk->setChecked(!flipChk->isChecked());
        });
        blockUiPanel_->addReadOnlyInfoBox(g, "mateSolveHtml",
            QStringLiteral("<span style='color:%1;'>依次点选两个组件上的配合平面或圆柱孔壁，系统将实时求解 6-DOF 刚体位姿</span>").arg(ds::palette(themeMode_).textSecondary.name()));

        if (preSelection.size() == 1) {
            cA->setSelectedRefs({preSelection[0]});
            blockUiPanel_->activateCollector("compBRef");
        } else if (preSelection.size() >= 2) {
            cA->setSelectedRefs({preSelection[0]});
            cB->setSelectedRefs({preSelection[1]});
            blockUiPanel_->activateCollector("compBRef");
        }
        onBlockUiPreviewChanged();
        return;
    }

    // --- 10. 3D MBD PMI Linear/Diameter Dimension + ISO 286 Fit & GD&T FCF ---
    else if (commandId == "UG_PMI_LINEAR_DIM") {
        auto* g = blockUiPanel_->addBlockGroup("MBD 三维尺寸标注与 ISO 286 极限配合");
        auto* cA = blockUiPanel_->addCollector(g, "refA", "标注图元 1 (面/边/孔/顶点 — 橙色)", SubshapeKind::Face, false);
        auto* cB = blockUiPanel_->addCollector(g, "refB", "标注图元 2 (测两特征间距 — 竹青色，单选圆孔则标 Φ)", SubshapeKind::Face, false);
        if (preSelection.size() == 1) {
            cA->setSelectedRefs({preSelection[0]});
            blockUiPanel_->activateCollector("refB");
        } else if (preSelection.size() >= 2) {
            cA->setSelectedRefs({preSelection[0]});
            cB->setSelectedRefs({preSelection[1]});
        }

        blockUiPanel_->addEnumCombo(g, "prefixIdx", "尺寸前缀", {"自动识别 (Φ / 线性)", "无前缀", "Φ 直径", "R 半径", "M 螺纹"}, 0);
        QStringList fitList{"无公差代号", "±0.02", "±0.05", "±0.10"};
        for (const auto& fc : StandardsDb::commonHoleFitCodes()) fitList << QString::fromStdString(fc);
        for (const auto& fc : StandardsDb::commonShaftFitCodes()) fitList << QString::fromStdString(fc);
        for (const auto& fc : StandardsDb::commonPairedFitCodes()) fitList << QString::fromStdString(fc);
        blockUiPanel_->addEnumCombo(g, "fitCodeIdx", "ISO 286 配合公差", fitList, 0);
        blockUiPanel_->addExpressionField(g, "leaderHeightMm", "引线抬升高度", "22.0", "mm");
        blockUiPanel_->addReadOnlyInfoBox(g, "pmiFitHtml", "");
        onBlockUiPreviewChanged();
        return;
    }
    else if (commandId == "UG_PMI_GDT_FCF") {
        auto* g = blockUiPanel_->addBlockGroup("MBD 三维形位公差特征控制框 (GB/T 1182 · 14类)");
        auto* col = blockUiPanel_->addCollector(g, "attachRef", "点选被测几何特征面 (留空则标注主轴承孔/顶面)", SubshapeKind::Face, false);
        if (!preSelection.empty()) col->setSelectedRefs({preSelection.front()});
        blockUiPanel_->addEnumCombo(
            g, "gdtCharIdx", "几何特征符号",
            {"⏤ 直线度 (Straightness)", "⏥ 平面度 (Flatness)", "○ 圆度 (Circularity)", "⌭ 圆柱度 (Cylindricity)",
             "⌒ 线轮廓度 (Profile of Line)", "⌓ 面轮廓度 (Profile of Surface)", "∥ 平行度 (Parallelism)",
             "⊥ 垂直度 (Perpendicularity)", "∠ 倾斜度 (Angularity)", "⌖ 位置度 (Position)",
             "◎ 同轴度 (Concentricity)", "⌯ 对称度 (Symmetry)", "↗ 圆跳动 (Circular Runout)", "⇗ 全跳动 (Total Runout)"},
            9);
        blockUiPanel_->addToggle(g, "diameterZone", "Φ 圆柱/圆形公差带", true);
        blockUiPanel_->addExpressionField(g, "tolValueMm", "公差带数值", "0.02", "mm");
        blockUiPanel_->addEnumCombo(g, "matModIdx", "实体状态修饰符", {"无", "Ⓜ 最大实体要求 (MMC)", "Ⓛ 最小实体要求 (LMC)"}, 0);
        blockUiPanel_->addTextField(g, "datumA", QStringLiteral("第一基准 (Primary)"), "A");
        blockUiPanel_->addTextField(g, "datumB", QStringLiteral("第二基准 (Secondary)"), "B");
        blockUiPanel_->addTextField(g, "datumC", QStringLiteral("第三基准 (Tertiary)"), "");
        blockUiPanel_->addReadOnlyInfoBox(g, "gdtPreviewHtml", "");
        onBlockUiPreviewChanged();
        return;
    }

    // --- 11. Dynamic Section Clipping + Solid Hatch Cap Controller ---
    else if (commandId == "UG_VIEW_SECTION_TOGGLE") {
        winState(this).priorSectionEnabled = viewport3D_->isDynamicSectionEnabled();
        winState(this).priorSectionPlane = viewport3D_->sectionPlane();
        winState(this).priorSectionOrigin = baseSectionOrigin_;
        const bool nextEnable = true;

        auto* g = blockUiPanel_->addBlockGroup("三维实时剖切与实体封盖剖面线 (Dynamic Section)");
        blockUiPanel_->addToggle(g, "sectionEnabled", "启用实时剖切 (含暖钢色封盖与45°金属剖面线)", nextEnable);
        blockUiPanel_->addEnumCombo(
            g, "planePreset", "剖切基准面",
            {"ZX 剖切面 (沿 YC 推拉)", "YZ 剖切面 (沿 XC 推拉)", "XY 剖切面 (沿 ZC 推拉)", "对齐所选平面法向"}, 0);
        auto* col = blockUiPanel_->addCollector(g, "secFace", "点选任意模型平面作为剖切方向 (可选)", SubshapeKind::Face, false);
        if (!preSelection.empty() && preSelection.front().kind == SubshapeKind::Face) {
            col->setSelectedRefs({preSelection.front()});
            blockUiPanel_->setEnumIndex("planePreset", 3);
        }
        blockUiPanel_->addExpressionField(g, "offsetMm", "剖切平面偏置位置", "0.0", "mm");
        blockUiPanel_->addToggle(g, "flipNormal", "翻转剖切保留侧", false);
        onBlockUiPreviewChanged();
        return;
    }

    onBlockUiPreviewChanged();
}

void MainWindow::configureSheetMetalPanel(const QString& id, const SheetMetalPartModel& model,
                                         const std::vector<TopoRef>& preSelection) {
    auto* panel = blockUiPanel_;
    auto* g = panel->addBlockGroup(CommandRegistry::findById(id)->titleZh);
    auto field = [&](const QString& key, const QString& label, double value, const QString& unit = "mm") {
        panel->addExpressionField(g, key, label, QString::number(value, 'g', 12), unit);
    };
    if (id == "UG_SMD_PREFERENCES") {
        field("thicknessMm", "板厚 T", model.prefs.thicknessMm);
        field("innerBendRadiusMm", "内折弯半径 R", model.prefs.innerBendRadiusMm);
        field("neutralKFactor", "中性层 K", model.prefs.neutralKFactor, "");
        field("reliefWidthMm", "止裂槽宽", model.prefs.reliefWidthMm);
        field("reliefDepthMm", "止裂槽深", model.prefs.reliefDepthMm);
        panel->addReadOnlyInfoBox(g, "blank", "");
    } else if (id == "UG_SMD_JOG") {
        auto* edge = panel->addCollector(g, "edge", "选择钣金基板或弯边上的直边", SubshapeKind::Edge, false);
        if (!preSelection.empty() && preSelection.front().kind == SubshapeKind::Edge)
            edge->setSelectedRefs({preSelection.front()});
        field("jogHeightOffsetMm", "台阶高度", 8);
        field("runoutLengthMm", "延伸段长度", 18);
    } else if (id == "UG_SMD_SKETCH_BEND") {
        field("startU", "折弯线起点 U", -60);
        field("startV", "折弯线起点 V", 0);
        field("endU", "折弯线终点 U", 60);
        field("endV", "折弯线终点 V", 0);
        field("bendAngleDeg", "折弯角", 45, "°");
        panel->addToggle(g, "positiveSide", "折起有向直线左侧", true);
    } else if (id == "UG_SMD_CLOSED_CORNER") {
        QStringList names;
        for (const auto& f : model.flanges)
            names << QString("%1 · %2").arg(names.size() + 1).arg(QString::fromStdString(f.id));
        panel->addToggle(g, "closeMeetingFlanges", "闭合相邻弯边", names.size() > 1);
        panel->addEnumCombo(g, "flangeA", "第一弯边", names);
        panel->addEnumCombo(g, "flangeB", "第二弯边", names, 1);
        field("gapMm", "接缝间隙", 0.5);
        panel->addToggle(g, "overlap", "搭接第一弯边", false);
        field("breakCornerRadiusMm", "断裂拐角半径", model.breakCornerRadiusMm);
    } else {
        const auto steps = SheetMetalOps::computeBendSequenceTable(model);
        QList<QStringList> rows;
        QStringList replay{"全部成形", "0 · 展开毛坯"};
        for (const auto& step : steps) {
            rows << QStringList{QString::number(step.stepNumber), QString::number(step.generationDepth),
                                QString::number(step.bendAngleDeg, 'f', 1), QString::number(step.innerRadiusMm, 'f', 2),
                                QString::number(step.kFactor, 'f', 2), QString::number(step.bendAllowanceMm, 'f', 2),
                                QString::number(step.bendDeductionMm, 'f', 2)};
            replay << QString("%1 · %2").arg(step.stepNumber).arg(QString::fromStdString(step.bendId));
        }
        panel->addDataTable(g, "bendTable", {QStringLiteral("步"), QStringLiteral("层"), QStringLiteral("角度 °"),
                            "R", "K", "BA", "BD"}, rows, QList<Qt::Alignment>(7, Qt::AlignRight | Qt::AlignVCenter),
                            QStringLiteral("R、BA（折弯余量）、BD（折弯扣除量）单位 mm"));
        panel->addEnumCombo(g, "replayStep", "已完成工序", replay, model.activeBendReplayStep + 1);
    }
}

void MainWindow::refreshSheetMetalFlatPattern(const FlatPatternResult& flat) {
    latestFlatPattern_ = flat;
    for (const auto& tab : docTabs_) {
        if (tab.kind != WorkspaceTabKind::Drawing || tab.partIndex < 0 || tab.assemblyIndex >= 0 ||
            openParts_[tab.partIndex] != partDoc_) continue;
        for (auto& view : drawingSheets_[tab.sheetIndex].views)
            if (view.orientation == StandardViewOrientation::SheetMetalFlatPattern)
                DraftingEngine::populateFlatPatternView(view, flat);
    }
    draftingCanvas_->update();
}

Result<BrepBody> MainWindow::evaluateSheetMetalPanel(const QString& id, FeatureRecord* outRecord) {
    using R = Result<BrepBody>;
    auto* panel = blockUiPanel_;
    auto* sheet = partDoc_->findFeature(sheetPanelFeatureTag_);
    const auto edges = panel->collectorRefs("edge");
    const auto* picked = edges.empty() ? nullptr : referencedBody(*partDoc_, edges.front());
    if (id == "UG_SMD_JOG") {
        if (!picked || edges.front().kind != SubshapeKind::Edge)
            return R::failure(ErrorCode::InvalidInput, "请选择钣金直边");
        sheet = activeSheetMetalFeature(*partDoc_, picked->bodyTag);
    }
    if (!sheet || !sheet->ownedSheetMetal) return R::failure(ErrorCode::NoWorkPart, "请选择有效的钣金件");
    auto model = std::make_shared<SheetMetalPartModel>(sheetPanelBaseline_ ? *sheetPanelBaseline_ : *sheet->ownedSheetMetal);
    auto value = [&](const char* key) {
        return panel->evalDouble(key, partDoc_->expressions(), std::numeric_limits<double>::quiet_NaN());
    };
    if (id == "UG_SMD_PREFERENCES") {
        auto& p = model->prefs;
        p = {value("thicknessMm"), value("innerBendRadiusMm"), value("neutralKFactor"),
             value("reliefWidthMm"), value("reliefDepthMm")};
        if (!(p.thicknessMm > 0 && p.innerBendRadiusMm >= 0 && p.neutralKFactor >= 0 && p.neutralKFactor <= 1 &&
              p.reliefWidthMm >= 0 && p.reliefDepthMm >= 0))
            return R::failure(ErrorCode::InvalidInput, "板厚必须大于零，K 需在 0–1 之间，圆角与止裂槽尺寸不能为负");
    } else if (id == "UG_SMD_BEND_TABLE") {
        model->activeBendReplayStep = panel->enumIndex("replayStep") - 1;
        model->currentlyUnbent = false;
    } else if (id == "UG_SMD_JOG") {
        auto added = SheetMetalOps::addJogOnPickedEdge(*model, picked->brep, picked->brep.resolveEdgeRef(edges.front()),
                                                       value("jogHeightOffsetMm"), value("runoutLengthMm"));
        if (!added.ok()) return R::failure(added.code, added.message);
    } else if (id == "UG_SMD_SKETCH_BEND") {
        auto added = SheetMetalOps::addSketchedBend(*model, {value("startU"), value("startV")},
                    {value("endU"), value("endV")}, value("bendAngleDeg"), panel->boolValue("positiveSide"));
        if (!added.ok()) return R::failure(added.code, added.message);
    } else {
        model->breakCornerRadiusMm = value("breakCornerRadiusMm");
        if (!(model->breakCornerRadiusMm >= 0)) return R::failure(ErrorCode::InvalidInput, "拐角半径不能为负");
        if (panel->boolValue("closeMeetingFlanges")) {
            auto added = SheetMetalOps::applyClosedCorner(*model, panel->enumIndex("flangeA"), panel->enumIndex("flangeB"),
                                                          value("gapMm"), panel->boolValue("overlap"));
            if (!added.ok()) return R::failure(added.code, added.message);
        }
    }
    auto body = SheetMetalOps::buildSheetMetalBody(*model);
    if (!body.ok()) return body;
    if (editsSheetMetalLive(id) && !outRecord) {
        const auto previous = sheet->ownedSheetMetal;
        sheet->ownedSheetMetal = model;
        std::string error;
        const auto status = regeneratePart(&error);
        const auto flat = status == ErrorCode::Ok
            ? currentSheetFlatPattern(*partDoc_, partDoc_->findFeature(sheetPanelFeatureTag_))
            : Result<FlatPatternResult>::failure(status, error);
        if (!flat.ok()) {
            if (auto* current = partDoc_->findFeature(sheetPanelFeatureTag_)) current->ownedSheetMetal = previous;
            regeneratePart();
            return R::failure(flat.code, flat.message);
        }
        refreshSheetMetalFlatPattern(*flat.value);
        refreshAllNavigatorsAndViewport(false);
        panel->setInfoBoxHtml("blank", QString("展开毛坯 %1 × %2 mm").arg(flat.value->blankWidthMm, 0, 'f', 2)
                              .arg(flat.value->blankHeightMm, 0, 'f', 2));
    }
    if (outRecord) {
        outRecord->tag = sheet->tag;
        outRecord->kind = sheet->kind;
        outRecord->name = CommandRegistry::findById(id)->titleZh.toStdString();
        outRecord->ownedSheetMetal = std::move(model);
    }
    return body;
}

void MainWindow::configureShapePanel(FeatureKind kind, const json& pj, const std::vector<TopoRef>& refs) {
    auto* panel = blockUiPanel_;
    const QString id = panel->activeCommandId();
    auto* g = panel->addBlockGroup(CommandRegistry::findById(id)->titleZh);
    const bool editing = panel->editingFeatureTag() != kNullTag;
    auto field = [&](const char* key, const QString& label, double def, const QString& unit = "mm") {
        auto* edit = panel->addExpressionField(g, key, label, parameterText(pj, key, QString::number(def)), unit);
        edit->setProperty("numberKey", key);
        return edit;
    };
    auto vector = [&](const char* key, const QString& label, Vec3 def, const QString& unit = "") {
        const auto xyz = jsonVec3(pj.value(key, json::array()), def);
        const std::array<double, 3> values{xyz.x, xyz.y, xyz.z};
        for (int i = 0; i < 3; ++i) {
            const auto suffix = QString(QChar('X' + i));
            const QString fieldKey = id == "UG_ADM_MOVE_FACE" && QString(key) == "deltaXYZ" ?
                                     "moveD" + suffix.toLower() : QString(key) + suffix;
            auto* edit = panel->addExpressionField(g, fieldKey, label + " " + suffix,
                                                    QString::number(values[i], 'g', 15), unit);
            edit->setProperty("vectorKey", key);
            edit->setProperty("coordinate", i);
        }
    };
    auto combo = [&](const char* key, const QString& label, QStringList items, int def = 0) {
        return panel->addEnumCombo(g, key, label, items, pj.value(key, def));
    };
    auto pick = [&](const char* key, const QString& label, SubshapeKind type, bool multi = false) {
        return panel->addCollector(g, key, label, type, multi);
    };
    using S = SubshapeKind;
    if (id.startsWith("UG_ADM_")) {
        if (kind == FeatureKind::SyncOptimizeBody) {
            pick("first", "选择待优化的实体", S::Solid);
            field("toleranceMm", "愈合公差", 0.001);
        } else if (kind == FeatureKind::SyncDriveDimension) {
            const bool radial = id == "UG_ADM_RADIAL_DIM";
            const bool angular = id == "UG_ADM_ANGULAR_DIM";
            pick("first", radial ? "圆柱、圆锥、球面或圆角面" : "固定面（橙）", S::Face);
            if (!radial) pick("second", "移动面（青）", S::Face, true);
            if (radial) combo("radialMode", "尺寸类型", {"直径", "半径"}, pj.value("dimKind", 2) == 3);
            panel->addReadOnlyInfoBox(g, "measured", "选择面以测量当前尺寸");
            auto* targetEdit = field("targetValue", angular ? "目标角度" : "目标尺寸", angular ? 90 : 20, angular ? "°" : "mm");
            targetEdit->setObjectName("targetValue");
            if (radial && pj.contains("radiusInput")) {
                const QString radius = parameterText(pj, "radiusInput", targetEdit->text());
                targetEdit->setText(radius);
                targetEdit->setProperty("ugnx_default", radius);
            }
        } else {
            const bool relation = kind == FeatureKind::SyncRelation;
            const bool coaxial = id == "UG_ADM_MAKE_COAXIAL";
            pick("first", coaxial ? "移动孔或轴面（橙）" : relation ? "移动面（橙）" :
                 kind == FeatureKind::SyncReplaceFace ? "要替换的面（橙）" : "选取特征面", S::Face,
                 kind != FeatureKind::SyncResizeChamfer);
            if (relation) {
                pick("second", coaxial ? "固定孔或轴面（青）" : "固定目标面（青）", S::Face);
                if (id == "UG_ADM_RELATION_OTHER") {
                    combo("relationChoice", "几何关系", {"平行", "垂直", "相切", "对称"}, pj.value("relationKind", 2) - 2);
                    combo("symmetryPreset", "对称中面", {"YZ", "ZX", "XY", "工作坐标 XY"});
                }
            } else if (kind == FeatureKind::SyncReplaceFace || kind == FeatureKind::SyncMirrorFace) {
                pick("second", kind == FeatureKind::SyncMirrorFace ? "镜像平面（青）" : "参考平面或自由曲面片体（青）", S::Face);
            } else if (kind == FeatureKind::SyncMoveFace || kind == FeatureKind::SyncCopyPasteFace) {
                vector("deltaXYZ", "平移 Δ", {10, 0, 0}, "mm");
                field("angleDeg", "旋转角", 0, "°");
                vector("axisDir", "旋转轴方向", {0, 0, 1});
                vector("axisOrigin", "旋转轴原点", {}, "mm");
            } else if (kind == FeatureKind::SyncPatternFace) {
                combo("patternType", "阵列方式", {"线性", "圆周"});
                vector("dir1", "线性方向", {1, 0, 0});
                field("count1", "线性数量（含原件）", 3, "");
                field("pitch1Mm", "线性间距", 30);
                vector("axisOrigin", "圆周轴原点", {}, "mm");
                vector("axisDir", "圆周轴方向", {0, 0, 1});
                field("totalCount", "圆周数量（含原件）", 6, "");
                field("spanAngleDeg", "圆周总角度", 360, "°");
            } else if (kind == FeatureKind::SyncRadiateFace) {
                vector("axisOrigin", "轴原点", {}, "mm");
                vector("axisDir", "轴方向", {0, 0, 1});
                field("radialDeltaMm", "径向偏移", 5);
            } else if (kind == FeatureKind::SyncResizeChamfer) field("newDistanceMm", "新倒角距离", 2);
        }
    } else if (id == "UG_CURVE_LINE_ARC") {
        combo("curveMode", "类型", {"空间两点直线", "三点空间圆弧", "空间圆", "曲线等弧长点集"});
        pick("first", "空间点（按顺序）或采样曲线", S::Solid, true);
        vector("p1", "起点 / 圆心", {}, "mm");
        vector("pMid", "弧上点", {25, 15, 10}, "mm");
        vector("p2", "终点", {50, 0, 0}, "mm");
        vector("normal", "圆平面法向", {0, 0, 1});
        field("radiusMm", "圆半径", 20);
        field("pointCount", "等距采样点数", 12, "");
    } else if (id == "UG_CURVE_PROJECT" || id == "UG_CURVE_COMBINED_PROJ") {
        const bool combined = id == "UG_CURVE_COMBINED_PROJ";
        pick("first", "源草图 / 曲线 / 边（橙）", S::Edge);
        pick("second", combined ? "第二条投影曲线（青）" : "目标实体或片体面（青）", combined ? S::Edge : S::Face);
        vector(combined ? "dirA" : "direction", "投影方向", {0, 0, -1});
        if (combined) vector("dirB", "第二投影方向", {0, 1, 0});
    } else if (id == "UG_CURVE_WRAP_UNWRAP") {
        combo("wrapMode", "方式", {"缠绕至圆柱面", "展开至切平面"});
        pick("first", "待映射曲线（橙）", S::Edge);
        pick("second", "圆柱参考面（青）", S::Face);
    } else if (id == "UG_CURVE_LAW") {
        auto* preset = combo("lawPreset", "规律预设", {"渐开线", "正弦波浪线", "圆锥变径螺旋", "自定义"});
        const std::array<std::array<QString, 3>, 3> formulas{{
            {"20*(cos(180*t)+3.14159265*t*sin(180*t))", "20*(sin(180*t)-3.14159265*t*cos(180*t))", "0"},
            {"100*t", "15*sin(360*t)", "0"},
            {"(10+20*t)*cos(1080*t)", "(10+20*t)*sin(1080*t)", "60*t"}
        }};
        const std::array<QString, 3> keys{"xtFormula", "ytFormula", "ztFormula"};
        std::array<QLineEdit*, 3> edits{};
        for (int i = 0; i < 3; ++i) {
            const auto k = keys[i].toStdString();
            edits[i] = panel->addExpressionField(g, keys[i], QString(QChar('x' + i)) + "(t)",
                parameterText(pj, k.c_str(), formulas[std::min(preset->currentIndex(), 2)][i]), "");
            connect(edits[i], &QLineEdit::textEdited, preset, [preset] { preset->setCurrentIndex(3); });
        }
        connect(preset, &QComboBox::currentIndexChanged, panel, [panel, edits, formulas](int index) {
            if (index < 0 || index > 2) return;
            { QSignalBlocker changing(panel);
              for (int i = 0; i < 3; ++i) edits[i]->setText(formulas[index][i]); }
            emit panel->parametersChanged();
        });
        field("tStart", "起始 t", 0, "");
        field("tEnd", "终止 t", 1, "");
        field("sampleCount", "采样点数", 96, "");
    } else if (id == "UG_CURVE_COMPOSITE") {
        combo("compositeMode", "类型", {"连接曲线", "等参数曲线"});
        pick("first", "顺序选取曲线 / 等参数目标面", S::Solid, true);
        combo("isoDirection", "等参数方向", {"U", "V"});
        field("isoCount", "等参数线数量", 5, "");
    } else if (id == "UG_SURF_BOUNDED_PLANE") {
        pick("first", "闭合草图、曲线或依次选取边界边", S::Edge, true);
    } else if (id == "UG_SURF_THROUGH_CURVE_MESH") {
        pick("first", "主曲线串 U（橙）", S::Edge, true);
        pick("second", "交叉曲线串 V（青）", S::Edge, true);
    } else if (id == "UG_SURF_BRIDGE") {
        pick("first", "第一片体边界边（橙）", S::Edge);
        pick("second", "第二片体边界边（青）", S::Edge);
        field("tangentMagnitude", "切向张力", 1, "");
    } else if (id == "UG_SURF_SWEPT_GUIDES") {
        pick("first", "截面曲线（橙）", S::Edge);
        pick("second", "一至两条导轨（青）", S::Edge, true);
    } else if (kind == FeatureKind::TrimSheet) {
        combo("trimMode", "修剪方式", {"平面修剪", "三维曲线或相交片体"});
        pick("first", "待修剪片体（橙）", S::Face);
        pick("second", "参考平面（可选）或修剪曲线 / 片体（青）", S::Solid);
        int legacyPreset = 0;
        double legacyOffset = 0;
        if (pj.contains("trimPlane") && pj["trimPlane"].is_object()) {
            const auto normal = jsonVec3(pj["trimPlane"].value("zAxis", json::array()), {0, 1, 0});
            legacyPreset = std::abs(normal.x) > 0.99 ? 1 : std::abs(normal.z) > 0.99 ? 2 : 0;
            legacyOffset = jsonVec3(pj["trimPlane"].value("origin", json::array())).dot(normal);
        }
        combo("planePreset", "默认裁剪平面", {"ZX", "YZ", "XY"}, legacyPreset);
        field("offsetMm", "平面偏置", legacyOffset);
        vector("projectionDir", "曲线投影方向", {0, 0, 1});
        panel->addToggle(g, "keepPositive", "保留正侧 / 第一区域", pj.value("keepPositive", true));
    } else if (kind == FeatureKind::ConvertSolidToSheetMetal) {
        pick("first", "实体基准内面 / 底平面（橙）", S::Face);
        pick("second", "要撕开的棱边（青，可多选）", S::Edge, true);
        field("overrideThicknessMm", "指定板厚（0 自动）", 0);
        field("kFactor", "中性层 K", 0.44, "");
    } else {
        pick("first", kind == FeatureKind::NurbsPoleEdit ? "选择曲面，再拖动控制笼极点" : "选择片体面", S::Face,
             kind == FeatureKind::UnsewSheets);
        if (id == "UG_SURF_EXTEND") field("extensionLengthMm", "延伸长度", 10);
    }

    auto collectors = panel->findChildren<SelectionCollectorWidget*>();
    if (collectors.empty() || refs.empty()) return;
    std::vector<TopoRef> ordered = refs;
    const bool fixedFirst = kind == FeatureKind::SyncDriveDimension && id != "UG_ADM_RADIAL_DIM";
    if (editing && fixedFirst && ordered.size() > 1)
        std::rotate(ordered.begin(), ordered.end() - 1, ordered.end());
    size_t split = collectors.size() == 1 ? ordered.size() : editing ? pj.value("firstSlotCount", size_t{1}) : 1;
    if (!editing && collectors.size() > 1 && collectors[0]->allowMultiple() &&
        !(kind == FeatureKind::SyncRelation && ordered.size() == 2))
        split = ordered.size(); // A group preselected in the viewport belongs to the orange collector.
    split = std::min(split, ordered.size());
    collectors.front()->setSelectedRefs({ordered.begin(), ordered.begin() + split});
    if (collectors.size() > 1) {
        collectors[1]->setSelectedRefs({ordered.begin() + split, ordered.end()});
        if (!ordered.empty() && collectors[1]->selectedRefs().empty()) panel->activateCollector("second");
    }
}

QString MainWindow::readShapePanel(const PartDocument& inputs, FeatureRecord& rec, json& pj) {
    auto* panel = blockUiPanel_;
    const auto id = panel->activeCommandId();
    const auto kind = rec.kind;
    auto first = panel->collectorRefs("first");
    auto second = panel->collectorRefs("second");
    auto choice = [&](const char* key) {
        const int selected = panel->enumIndex(key);
        pj[key] = selected;
        return selected;
    };
    auto bodyOf = [&](const TopoRef& ref) { return referencedBody(inputs, ref); };
    auto faceOf = [&](const TopoRef& ref) -> std::optional<FaceInspectionInfo> {
        const auto* body = bodyOf(ref);
        if (!body || ref.kind != SubshapeKind::Face) return {};
        const auto i = body->brep.resolveFaceRef(ref);
        if (i < 1 || i > body->brep.faceCount()) return {};
        return body->brep.inspectFace(i);
    };
    auto sketchOf = [&](const TopoRef& ref) {
        auto* feature = inputs.findFeature(ref.bodyFeatureTag);
        return feature && feature->ownedSketch ? feature->tag : kNullTag;
    };
    auto isCurve = [&](const TopoRef& ref) {
        const auto* body = bodyOf(ref);
        return sketchOf(ref) || (body && (ref.kind == SubshapeKind::Edge || body->isCurve));
    };
    auto validCurves = [&](const std::vector<TopoRef>& refs) {
        return !refs.empty() && std::all_of(refs.begin(), refs.end(), isCurve);
    };

    // Scalar parameters keep their expressions for history replay. Vectors store evaluated world coordinates.
    for (const auto* ed : panel->findChildren<QLineEdit*>()) {
        const auto k = ed->property("numberKey").toString();
        const auto v = ed->property("vectorKey").toString();
        if (k.isEmpty() && v.isEmpty()) continue;
        const auto formula = ed->text().trimmed().toStdString();
        const auto value = inputs.expressions().evaluateFormula(formula);
        if (!value.ok() || !std::isfinite(*value.value)) return "无效参数 " + (k.isEmpty() ? v : k);
        if (v.isEmpty()) pj[k.toStdString()] = formula;
        else pj[v.toStdString()][ed->property("coordinate").toInt()] = *value.value;
    }

    pj["uiCommandId"] = id.toStdString();
    pj["firstSlotCount"] = first.size();
    const auto* host = first.empty() ? nullptr : bodyOf(first.front());
    auto target = [&] { if (host) pj["targetBodyTag"] = host->bodyTag; };
    if (kind == FeatureKind::NurbsPoleEdit &&
        (!host || poleBodyTag_ != host->bodyTag || !faceOf(first.front()) ||
         poleFaceIndex_ != faceOf(first.front())->faceIndex)) {
        viewport3D_->clearNurbsPoleCage();
        poleBodyTag_ = kNullTag;
    }
    if (id.startsWith("UG_ADM_")) {
        if (kind == FeatureKind::SyncDriveDimension)
            panel->setInfoBoxHtml("measured", "选择面以测量当前尺寸");
        if (!host || host->isCurve || host->isSheet) return "请选择工作零件中的目标实体";
        target();
        if (kind != FeatureKind::SyncOptimizeBody) {
            for (const auto& r : first)
                if (bodyOf(r) != host || !faceOf(r)) return "选取的源面必须属于同一个目标实体";
        }
        if (kind == FeatureKind::SyncRelation || kind == FeatureKind::SyncDriveDimension) {
            const bool radial = id == "UG_ADM_RADIAL_DIM";
            if (!radial && second.empty()) return "请选择第二组参考面";
            for (const auto& r : second)
                if (bodyOf(r) != host || !faceOf(r)) return "固定面与移动面必须属于同一实体";
            if (kind == FeatureKind::SyncRelation) {
                pj["relationKind"] = id == "UG_ADM_MAKE_COPLANAR" ? 0 : id == "UG_ADM_MAKE_COAXIAL" ? 1 :
                                     2 + choice("relationChoice");
                if (pj["relationKind"] == 5) {
                    const int p = choice("symmetryPreset");
                    pj["symmetryPlane"] = csysJson(p == 0 ? CoordinateSystem::worldYZ() : p == 1 ?
                        CoordinateSystem::worldZX() : p == 2 ? CoordinateSystem::worldXY() : inputs.wcs());
                }
            } else {
                const auto fixed = *faceOf(first.front());
                const bool angular = id == "UG_ADM_ANGULAR_DIM";
                const bool radius = radial && choice("radialMode") == 1;
                pj["dimKind"] = radial ? 2 : angular ? 1 : 0;
                if (radial && fixed.kind != AnalyticSurfaceKind::Cylinder && fixed.kind != AnalyticSurfaceKind::Cone &&
                    fixed.kind != AnalyticSurfaceKind::Sphere && fixed.kind != AnalyticSurfaceKind::Torus)
                    return "径向尺寸需要圆柱、圆锥、球面或圆角面";
                double current = fixed.radius * (radius ? 1 : 2);
                if (!radial) {
                    const auto motion = *faceOf(second.front());
                    if (angular && (fixed.kind != AnalyticSurfaceKind::Plane || motion.kind != AnalyticSurfaceKind::Plane))
                        return "角度尺寸需要两个平面";
                    if (angular)
                        current = std::acos(std::clamp(fixed.outwardNormal.dot(motion.outwardNormal), -1.0, 1.0))
                                  * 180 / std::numbers::pi;
                    else if (fixed.kind == AnalyticSurfaceKind::Cylinder && motion.kind == AnalyticSurfaceKind::Cylinder)
                        current = (motion.localFrame.origin - fixed.localFrame.origin).cross(fixed.localFrame.zAxis).length();
                    else if (fixed.kind == AnalyticSurfaceKind::Plane)
                        current = std::abs((motion.centroid - fixed.centroid).dot(fixed.outwardNormal));
                    else return "线性尺寸需要固定平面或两条平行圆柱轴线";
                    // Document replay expects motion faces followed by the stationary face.
                    std::swap(first, second);
                }
                panel->setInfoBoxHtml("measured", QString("当前尺寸 <b>%1 %2</b>").arg(current, 0, 'f', 3)
                                      .arg(angular ? "°" : "mm"));
                auto* targetEdit = panel->findChild<QLineEdit*>("targetValue");
                if (!rec.tag && targetEdit && !targetEdit->isModified() &&
                    targetEdit->text() == targetEdit->property("ugnx_default").toString()) {
                    const QString measured = QString::number(current, 'g', 12);
                    QSignalBlocker updating(targetEdit);
                    targetEdit->setText(measured);
                    targetEdit->setProperty("ugnx_default", measured);
                    pj["targetValue"] = measured.toStdString();
                }
                if (radius) {
                    pj["radiusInput"] = pj["targetValue"];
                    pj["targetValue"] = "2*(" + panel->textValue("targetValue").toStdString() + ")";
                } else pj.erase("radiusInput");
            }
            pj.erase("stationaryFaceIndex"); // The persistent fixed-face reference follows the moving faces.
        } else if (kind == FeatureKind::SyncMirrorFace || kind == FeatureKind::SyncReplaceFace) {
            if (second.empty()) return "请选择参考平面或片体";
            if (kind == FeatureKind::SyncMirrorFace && !pickedPlane(inputs, second.front())) return "镜像需要平面参考";
            if (!pickedPlane(inputs, second.front()) && !bodyOf(second.front())) return "参考面不可用";
        } else if (kind == FeatureKind::SyncPatternFace) choice("patternType");
    } else if (id == "UG_CURVE_LINE_ARC") {
        const int mode = choice("curveMode");
        pj["subType"] = std::array{"line", "arc", "circle", "point_set"}[mode];
        if (mode == 3) {
            if (first.size() != 1 || !validCurves(first)) return "选择一条曲线以生成等弧长点集";
            if (sketchOf(first.front())) pj["curveTag"] = sketchOf(first.front());
            else pj.erase("curveTag");
        } else {
            if (!first.empty()) {
                const size_t count = mode == 0 ? 2 : mode == 1 ? 3 : 1;
                if (first.size() != count) return QString("请依次选择 %1 个空间点，或清空后输入坐标").arg(count);
                for (size_t i = 0; i < count; ++i) {
                    const auto& r = first[i];
                    if (!r.hasExactPickPoint && r.kind != SubshapeKind::Vertex) return "请选择空间顶点或捕捉点";
                    pj[i == 0 ? "p1" : mode == 1 && i == 1 ? "pMid" : "p2"] = vec3Arr(r.hasExactPickPoint ? r.exactPickPoint : r.centroid);
                }
            }
            if (mode == 2) {
                const auto n = jsonVec3(pj["normal"]);
                if (n.lengthSq() < 1e-12) return "圆平面法向不能为零";
                pj["csys"] = csysJson(makeOrthonormalCsysFromOriginAndZ(jsonVec3(pj["p1"]), n));
            }
        }
    } else if (id == "UG_CURVE_LAW") {
        pj["subType"] = "law_curve";
        choice("lawPreset");
        for (auto key : {"xtFormula", "ytFormula", "ztFormula"}) pj[key] = panel->textValue(key).toStdString();
    } else if (id == "UG_CURVE_COMPOSITE") {
        const bool iso = choice("compositeMode") != 0;
        pj["subType"] = iso ? "isoparametric" : "composite";
        if (iso) {
            if (first.size() != 1 || !faceOf(first.front())) return "选择一个目标面以提取等参数线";
            target();
            pj["count"] = pj["isoCount"];
            pj["uDirection"] = choice("isoDirection") == 0;
        } else if (!validCurves(first)) return "依次选取要连接的曲线";
    } else if (id.startsWith("UG_CURVE_")) {
        if (!validCurves(first) || second.empty()) return "请选择源曲线和第二组几何对象";
        const bool combined = id == "UG_CURVE_COMBINED_PROJ";
        const char* sourceKey = combined ? "curveATag" : "curveTag";
        pj.erase(sourceKey);
        if (sketchOf(first.front())) pj[sourceKey] = sketchOf(first.front());
        if (combined) {
            if (!validCurves(second)) return "请选择第二条投影曲线";
            pj["subType"] = "combined_projection";
            pj.erase("curveBTag");
            if (sketchOf(second.front())) pj["curveBTag"] = sketchOf(second.front());
        } else if (id == "UG_CURVE_PROJECT") {
            const auto* support = bodyOf(second.front());
            if (!support || support->isCurve || (second.front().kind != SubshapeKind::Face &&
                second.front().kind != SubshapeKind::Shell && second.front().kind != SubshapeKind::Solid))
                return "请选择目标曲面或实体";
            pj["subType"] = "project";
        } else {
            const auto face = faceOf(second.front());
            if (!face || face->kind != AnalyticSurfaceKind::Cylinder) return "请选择解析圆柱面";
            pj["subType"] = choice("wrapMode") == 0 ? "wrap_cylinder" : "unwrap_cylinder";
            pj["axisCsys"] = csysJson(face->localFrame);
            pj["cylinderRadiusMm"] = face->radius;
        }
    } else if (id == "UG_SURF_THROUGH_CURVE_MESH" && first.empty() && second.empty()) {
        // Replay constructs both families of the 3 × 3 saddle from the same frame.
        pj["subType"] = "through_curve_mesh";
        for (const char* key : {"sectionTags", "wireTags", "inputTags", "uBodyTags", "vBodyTags", "uCurveCount"})
            pj.erase(key);
    } else if (id == "UG_SURF_THROUGH_CURVE_MESH" || id == "UG_SURF_SWEPT_GUIDES" || id == "UG_SURF_BOUNDED_PLANE") {
        if (!validCurves(first)) return "请选择曲线、草图或截面边";
        if (id == "UG_SURF_BOUNDED_PLANE") pj["subType"] = "bounded_plane";
        else {
            if (!validCurves(second)) return "请选择第二组曲线";
            if (id == "UG_SURF_THROUGH_CURVE_MESH") {
                if (first.size() < 2 || second.size() < 2) return "U、V 曲线串各需要至少两条曲线";
                pj["subType"] = "through_curve_mesh";
                pj["uCurveCount"] = first.size();
            } else {
                if (second.size() > 2) return "请选择一至两条导轨";
                pj["subType"] = "multi_guide_sweep";
            }
        }
    } else if (id == "UG_SURF_BRIDGE") {
        if (first.empty() || second.empty() || first.front().kind != SubshapeKind::Edge || second.front().kind != SubshapeKind::Edge)
            return "请选择两个支撑片体的边界边";
        pj["subType"] = "bridge_surface";
    } else {
        if (!host && kind == FeatureKind::TrimSheet && first.empty()) {
            for (const auto& body : inputs.activeBodies()) if (body.isSheet) { host = &body; break; }
        }
        if (!host) return "请选择目标面或片体";
        target();
        if (kind == FeatureKind::ConvertSolidToSheetMetal) {
            if (!pickedPlane(inputs, first.front())) return "请选择实体基准内面或底平面";
            for (const auto& r : second)
                if (r.kind != SubshapeKind::Edge || bodyOf(r) != host) return "撕边必须属于选定实体";
        } else if (kind == FeatureKind::TrimSheet) {
            const int mode = choice("trimMode");
            pj["keepFirstRegion"] = pj["keepPositive"] = panel->boolValue("keepPositive");
            pj.erase("toolBodyTag");
            if (mode && second.empty()) return "请选择修剪曲线或相交片体";
            if (!mode) {
                const int index = choice("planePreset");
                auto plane = index == 0 ? CoordinateSystem::worldZX() : index == 1 ?
                             CoordinateSystem::worldYZ() : CoordinateSystem::worldXY();
                if (!second.empty()) {
                    auto reference = pickedPlane(inputs, second.front());
                    if (!reference) return "平面修剪需要平面参考";
                    plane = *reference;
                }
                plane.origin = plane.origin + plane.zAxis * panel->evalDouble("offsetMm", inputs.expressions());
                pj["trimPlane"] = csysJson(plane);
            }
        } else if (kind == FeatureKind::NurbsPoleEdit) {
            const auto face = faceOf(first.front());
            if (!face) return "请选择要编辑极点的面";
            if (!viewport3D_->hasNurbsPoleCage()) {
                auto grid = CurveSurfaceOps::extractFaceNurbsPoles(host->brep, face->faceIndex);
                if (!grid.ok()) return QString::fromStdString(grid.message);
                if (rec.tag && pj.value("poleBodyTag", kNullTag) == host->bodyTag &&
                    pj.value("poleFaceIndex", 0) == face->faceIndex && pj.contains("poles") &&
                    pj["poles"].size() == grid.value->poles.size()) {
                    for (size_t i = 0; i < grid.value->poles.size(); ++i) grid.value->poles[i] = jsonVec3(pj["poles"][i]);
                }
                poleBodyTag_ = host->bodyTag;
                poleFaceIndex_ = face->faceIndex;
                viewport3D_->setNurbsPoleCage(grid.value, poleBodyTag_, poleFaceIndex_);
            }
            if (!viewport3D_->hasNurbsPoleCage()) return "无法显示所选面的控制笼";
            const auto& grid = *viewport3D_->nurbsPoleCage();
            pj["poleBodyTag"] = poleBodyTag_;
            pj["poleFaceIndex"] = poleFaceIndex_;
            pj["uCount"] = grid.uCount;
            pj["vCount"] = grid.vCount;
            pj["poles"] = json::array();
            for (const auto& p : grid.poles) pj["poles"].push_back(vec3Arr(p));
        } else if (id == "UG_SURF_EXTEND") {
            if (first.front().kind != SubshapeKind::Face && !host->isSheet) return "请选择待延伸的片体或面";
            pj["subType"] = "extend_sheet";
        } else {
            for (const auto& r : first)
                if (!faceOf(r) || bodyOf(r) != host) return "请选择同一片体上的面";
        }
    }
    rec.topoRefs = std::move(first);
    rec.topoRefs.insert(rec.topoRefs.end(), second.begin(), second.end());
    for (const auto& ref : rec.topoRefs) {
        if (ref.componentInstanceTag) return "请选择工作零件内的几何对象";
        addParent(rec, ref.bodyFeatureTag);
        if (const auto* body = bodyOf(ref)) {
            for (auto it = inputs.features().rbegin(); it != inputs.features().rend(); ++it)
                if (std::find(it->producedBodyTags.begin(), it->producedBodyTags.end(), body->bodyTag) != it->producedBodyTags.end()) {
                    addParent(rec, it->tag);
                    break;
                }
        }
    }
    return {};
}

void MainWindow::configureModelingPanel(FeatureKind kind, const json& pj, const std::vector<TopoRef>& existing,
                                        const std::vector<TopoRef>& preSelection) {
    auto* panel = blockUiPanel_;
    const auto editing = panel->editingFeatureTag();
    const auto& inputs = modelingEditInputs_ ? *modelingEditInputs_ : *partDoc_;
    const auto& refs = editing ? existing : preSelection;
    const auto* cmd = CommandRegistry::findById(panel->activeCommandId());
    auto* g = panel->addBlockGroup(cmd->titleZh);
    auto field = [&](const char* key, const QString& label, const QString& def, const QString& unit = "mm") {
        return panel->addExpressionField(g, key, label, parameterText(pj, key, def), unit);
    };
    auto combo = [&](const char* key, const QString& label, const QStringList& items, int def = 0) {
        return panel->addEnumCombo(g, key, label, items, pj.value(key, def));
    };
    auto collector = [&](const char* key, const QString& label, SubshapeKind type, bool multi,
                         const std::vector<TopoRef>& selected) {
        auto* col = panel->addCollector(g, key, label, type, multi);
        if (!selected.empty()) col->setSelectedRefs(multi ? selected : std::vector<TopoRef>{selected.front()});
        return col;
    };
    auto divideSlots = [&](size_t count) {
        auto split = refs.begin() + std::min(count, refs.size());
        return std::pair{std::vector<TopoRef>(refs.begin(), split), std::vector<TopoRef>(split, refs.end())};
    };

    if (kind == FeatureKind::Extrude || kind == FeatureKind::Revolve) {
        const bool extrude = kind == FeatureKind::Extrude;
        const auto& picked = viewport3D_->selectedSketchRegions();
        const auto skTag = editing || picked.empty() ? pj.value("sketchTag", kNullTag) : picked.back().first;
        auto* sketches = featureSelector(panel, g, "sketchIdx", "草图截面", *partDoc_, skTag, false, editing,
            extrude ? "默认矩形截面 80 × 50" : "默认阶梯法兰截面");
        QStringList ids;
        for (auto id : pj.value("sketchRegionIds", std::vector<int>{})) ids << QString::number(id);
        if (!editing) for (auto [tag, id] : picked) if (tag == skTag) ids << QString::number(id);
        auto* regions = panel->addTextField(g, "sketchRegionIds", QStringLiteral("草图区域编号"), ids.join(','));
        regions->setPlaceholderText("留空使用整个草图，Ctrl 点选多个区域");
        std::vector<TopoRef> profile, stop, axisRefs;
        if (!extrude && editing && pj.contains("axisRefIndex")) {
            const auto first = std::min(pj.at("axisRefIndex").get<size_t>(), refs.size());
            axisRefs.assign(refs.begin() + first, refs.end());
        }
        bool stopInRefs = false;
        if (editing && extrude && pj.value("limitType", 0) == 4) {
            int faceIndex = pj.value("untilFaceIndex", 0);
            if (pj.contains("untilFaceRef") && pj["untilFaceRef"].is_number_integer())
                faceIndex = pj["untilFaceRef"].get<int>();
            if (faceIndex > 0) {
                const auto* host = inputs.findBody(pj.value("targetBodyTag", kNullTag));
                if (!host) host = inputs.primarySolidBody();
                if (host && faceIndex <= host->brep.faceCount()) {
                    auto r = host->brep.makeFaceRef(faceIndex, host->ownerFeatureTag);
                    r.sceneBodyTag = host->bodyTag;
                    stop.push_back(r);
                }
            } else if (!refs.empty()) {
                stop.push_back(refs.back());
                stopInRefs = true;
            }
        }
        if ((!editing && ids.empty()) || pj.value("usePicked3DProfile", false)) {
            for (auto it = refs.begin(); it != refs.end() - (stopInRefs ? 1 : 0) - axisRefs.size(); ++it)
                if (it->kind == SubshapeKind::Face || it->kind == SubshapeKind::Edge) profile.push_back(*it);
        }
        auto* col = collector("profile3DRefs", "三维平面或边环 (可选)", SubshapeKind::Face, true, profile);
        col->setObjectName("profile3DRefs");
        connect(sketches, &QComboBox::currentIndexChanged, col, [this, col, regions] {
            viewport3D_->clearSelectedSketchRegions();
            regions->clear();
            col->clearRefs();
        });
        connect(col, &SelectionCollectorWidget::selectionModified, regions, [this, regions, col] {
            if (!col->selectedRefs().empty()) {
                viewport3D_->clearSelectedSketchRegions();
                regions->clear();
            }
        });
        if (extrude) {
            panel->addToggle(g, "reverseDirection", "反向拉伸方向", pj.value("reverseDirection", false));
            g = panel->addBlockGroup("限制与偏置");
            auto* limit = combo("limitType", "终止方式", {"指定距离 (Value)", "对称值 (Symmetric)", "贯通全部 (Through All)",
                "直至下一个面 (Until Next)", "直至选定面/曲面 (Until Selected)"});
            auto* until = collector("untilFace", "终止面 / 基准面", SubshapeKind::Face, false, stop);
            auto showStop = [panel, until](int index) {
                until->setVisible(index == 4);
                panel->activateCollector(index == 4 ? "untilFace" : "profile3DRefs");
            };
            connect(limit, &QComboBox::currentIndexChanged, until, showStop);
            showStop(limit->currentIndex());
            field("startDistanceMm", "起始距离", "0");
            field("endDistanceMm", "结束距离", "30");
            field("draftAngleDeg", "侧面拔模角", "0", "°");
            panel->addToggle(g, "thinWall", "薄壁偏置拉伸", pj.value("thinWall", false));
            field("thinWallOuterOffsetMm", "外侧偏置", "2");
            field("thinWallInnerOffsetMm", "内侧偏置", "0");
        } else {
            const Vec3 defaultAxis = sketches->currentData().isValid() || !profile.empty() ? Vec3{0,1,0} : Vec3{0,0,1};
            const auto axis = jsonVec3(pj.value("axisDirection", json::array()), defaultAxis);
            auto* preset = combo("axisPreset", "旋转轴", {"YC 轴", "XC 轴", "ZC 轴", "自定义参考轴 (视口自适应拾取)"},
                                 axis.x == 1 ? 1 : axis.z == 1 ? 2 : 0);
            auto* axisCol = collector("axisRef", "参考轴 (面 / 圆柱孔 / 圆 / 边 / 两点)", SubshapeKind::Edge, false, {});
            axisCol->setAdaptiveDirection(true);
            panel->setCollectorSelectionFilter("axisRef", SelectionFilterKind::NoFilter);
            axisCol->setSelectedRefs(axisRefs);
            auto chooseAxis = [panel, axisCol](int index) {
                panel->setCollectorOptional("axisRef", index != 3);
                if (index != 3) axisCol->clearRefs();
                panel->activateCollector(index == 3 ? "axisRef" : "profile3DRefs");
            };
            connect(preset, &QComboBox::currentIndexChanged, axisCol, chooseAxis);
            connect(axisCol, &SelectionCollectorWidget::selectionModified, preset, [preset, axisCol] {
                if (!axisCol->selectedRefs().empty()) preset->setCurrentIndex(3);
            });
            connect(panel, &BlockUiDialogPanel::resetRequested, preset, [preset, chooseAxis] {
                chooseAxis(preset->currentIndex());
            });
            chooseAxis(preset->currentIndex());
            field("endAngleDeg", "旋转角度", "360", "°");
        }
        combo("booleanMode", "布尔运算", {"无 (新建独立体)", "求和", "求差", "求交"},
              extrude && !editing && partDoc_->primarySolidBody() ? 1 : 0);
        return;
    }
    if (kind == FeatureKind::Pattern || kind == FeatureKind::Mirror) {
        const bool mirror = kind == FeatureKind::Mirror;
        auto* scope = panel->addEnumCombo(g, "patternScope", mirror ? "镜像对象范围" : "阵列对象范围 (Pattern Scope)",
            mirror ? QStringList{"镜像单个特征 (Mirror Feature)", "镜像整个实体 (Mirror Body)"} :
                     QStringList{"阵列单个特征 (Pattern Feature — 推荐)", "阵列整个实体 (Pattern Body)"});
        auto* features = featureSelector(panel, g, "sourceFeatureTag", "源特征", *partDoc_, pj.value("sourceFeatureTag", kNullTag), true, editing);
        bool child = features->count() > 1;
        if (const auto* f = partDoc_->findFeature(features->currentData().toULongLong()))
            child = child || (!f->producedBodyTags.empty() && f->producedBodyTags.front() != f->tag);
        scope->setCurrentIndex(editing ? (pj.value("patternScope", pj.contains("sourceFeatureTag") ? "feature" : "body") != "feature") : !child);
        auto* body = collector("targetBody", "源实体 (留空使用主实体)", SubshapeKind::Solid, false, {});
        if (const auto* saved = inputs.findBody(pj.value("targetBodyTag", kNullTag))) {
            TopoRef r; r.kind = SubshapeKind::Solid; r.sceneBodyTag = saved->bodyTag; r.bodyFeatureTag = saved->ownerFeatureTag;
            body->setSelectedRefs({r});
        } else if (!editing && !refs.empty() && refs.front().kind == SubshapeKind::Solid)
            body->setSelectedRefs({refs.front()});
        SelectionCollectorWidget* tool = nullptr;
        if (mirror) {
            tool = collector("mirrorFace", "镜像平面或基准面", SubshapeKind::Face, false, {});
            if (!refs.empty() && refs.back().kind == SubshapeKind::Face) tool->setSelectedRefs({refs.back()});
            QStringList planes{"YZ 平面", "ZX 平面", "XY 平面", "所选平面"};
            if (pj.contains("mirrorPlane") && (!pj.contains("planePreset") || pj.value("planePreset", 0) == 4)) planes << "已有镜像平面";
            auto* preset = combo("planePreset", "对称面", planes,
                                 !tool->selectedRefs().empty() ? 3 : planes.size() == 5 ? 4 : 0);
            connect(tool, &SelectionCollectorWidget::selectionModified, preset, [tool, preset] {
                if (!tool->selectedRefs().empty()) preset->setCurrentIndex(3);
            });
            field("offsetMm", "平面偏置", "0");
            panel->addToggle(g, "uniteWithOriginal", "与原实体合并", pj.value("uniteWithOriginal", true));
        } else {
            auto id = panel->activeCommandId();
            auto* type = combo("patternType", "布局", {"线性阵列", "圆周阵列", "沿曲线阵列"},
                               id.endsWith("ALONG_CURVE") ? 2 : id.endsWith("CIRCULAR") ? 1 : 0);
            tool = collector("path", "路径曲线或边", SubshapeKind::Edge, false, {});
            if (auto* path = inputs.findBody(pj.value("pathTag", kNullTag))) {
                TopoRef r;
                r.kind = SubshapeKind::Solid;
                r.sceneBodyTag = path->bodyTag;
                r.bodyFeatureTag = path->ownerFeatureTag;
                tool->setSelectedRefs({r});
            } else if (!refs.empty() && refs.back().kind == SubshapeKind::Edge)
                tool->setSelectedRefs({refs.back()});
            auto* n = field("count1", "第一方向 / 圆周数量", parameterText(pj, "circularCount", "4"), "");
            auto* pitch = field("pitch1Mm", "第一方向节距", "35");
            auto* n2 = field("count2", "第二方向数量", "1", "");
            auto* pitch2 = field("pitch2Mm", "第二方向节距", "35");
            auto* angle = field("spanAngleDeg", "圆周跨角", "360", "°");
            auto* pathCount = field("pathCount", "沿曲线数量", "5", "");
            auto* tangent = panel->addToggle(g, "alignToCurveTangent", "对齐路径切向", pj.value("alignToCurveTangent", true));
            auto layout = [=](int i) {
                n->parentWidget()->setVisible(i != 2);
                for (auto* e : {pitch, n2, pitch2}) e->parentWidget()->setVisible(i == 0);
                angle->parentWidget()->setVisible(i == 1);
                pathCount->parentWidget()->setVisible(i == 2);
                tangent->setVisible(i == 2);
                tool->setVisible(i == 2);
                if (i == 2) panel->activateCollector("path");
                else panel->activateCollector("targetBody");
            };
            connect(type, &QComboBox::currentIndexChanged, tool, layout);
            layout(type->currentIndex());
            panel->addToggle(g, "uniteInstances", "合并实体实例", pj.value("uniteInstances", false));
        }
        auto showScope = [=](int i) {
            features->parentWidget()->setVisible(i == 0);
            body->setVisible(i == 1);
            panel->activateCollector(i == 0 && !tool->isHidden() ? tool->slotKey() : "targetBody");
        };
        connect(scope, &QComboBox::currentIndexChanged, body, showScope);
        showScope(scope->currentIndex());
        if (!mirror && panel->enumIndex("patternType") == 2) panel->activateCollector("path");
        return;
    }
    if (kind == FeatureKind::Shell) {
        std::vector<TopoRef> open, alt;
        const auto wallSlots = pj.value("slotColorIndices", pj.value("slotColorIndex", json::array()));
        const auto* shellBody = inputs.findBody(pj.value("targetBodyTag", kNullTag));
        if (!shellBody) shellBody = refs.empty() ? inputs.primarySolidBody() : resolvePartBodyForRef(inputs, refs.front());
        auto appendFace = [&](std::vector<TopoRef>& group, int index) {
            if (!shellBody || index < 1 || index > shellBody->brep.faceCount()) return;
            auto r = shellBody->brep.makeFaceRef(index, shellBody->ownerFeatureTag);
            r.sceneBodyTag = shellBody->bodyTag;
            group.push_back(r);
        };
        for (int i : pj.value("altFaceIndices", std::vector<int>{})) appendFace(alt, i);
        for (int i : pj.value("openFaceIndices", std::vector<int>{})) appendFace(open, i);
        for (size_t i = 0; i < refs.size(); ++i) {
            const bool alternate = wallSlots.is_array() ? i < wallSlots.size() && wallSlots[i].get<int>() > 0 :
                                   wallSlots.is_number_integer() && wallSlots.get<int>() > 0;
            auto& group = alternate ? alt : open;
            if (std::ranges::none_of(group, [&](const auto& r) { return sameRefIdentity(r, refs[i]); }) &&
                std::ranges::none_of(alt, [&](const auto& r) { return sameRefIdentity(r, refs[i]); }))
                group.push_back(refs[i]);
        }
        collector("faces", "穿透移除的表面", SubshapeKind::Face, true, open);
        collector("altThickFaces", "特殊壁厚表面 — 竹青色，可选", SubshapeKind::Face, true, alt);
        field("thicknessMm", "默认壁厚", "2.5");
        field("altThicknessMm", "特殊壁厚", "5");
        return;
    }
    if (kind == FeatureKind::FaceBlend) {
        auto [a,b] = divideSlots(pj.value("faceSetACount", size_t{1}));
        collector("faceSetA", "第一组面 (橙色)", SubshapeKind::Face, true, a);
        collector("faceSetB", "第二组面 (竹青色)", SubshapeKind::Face, true, b);
        field("radiusMm", "滚珠半径", "3");
        return;
    }
    if (kind == FeatureKind::TrimBody || kind == FeatureKind::DivideFace) {
        const bool trim = kind == FeatureKind::TrimBody;
        auto [target,tool] = divideSlots(1);
        collector("targetBody", trim ? "目标实体 (橙色)" : "目标实体或面 (橙色)", SubshapeKind::Solid, false, target);
        collector("tool", trim ? "修剪片体 / 平面 / 基准面 (竹青色)" : "分割曲线 / 边 / 基准面 (竹青色)",
                  trim ? SubshapeKind::Face : SubshapeKind::Edge, !trim, tool);
        if (trim) panel->addToggle(g, "flipKeepSide", "反转保留侧", pj.value("flipKeepSide", false));
        else {
            auto* sketches = featureSelector(panel, g, "splitSketchTag", "分割草图", *partDoc_, kNullTag, false, editing);
            sketches->insertItem(0, "使用所选工具");
            sketches->setCurrentIndex(0);
        }
        return;
    }
    if (kind == FeatureKind::ScaleBody) {
        collector("targetBody", "缩放实体", SubshapeKind::Solid, false, refs);
        auto* mode = combo("scaleMode", "方式", {"均匀比例缩放", "三轴独立模具缩水率缩放"}, pj.contains("scaleX") || pj.contains("scaleXYZ"));
        auto* factor = field("scaleFactor", "均匀比例", "1.01", "");
        const auto xyz = pj.value("scaleXYZ", json::array());
        std::vector<QLineEdit*> axes;
        for (const char* key : {"scaleX", "scaleY", "scaleZ"}) {
            QString def = parameterText(pj, "scaleFactor", "1.01");
            if (xyz.is_array() && axes.size() < xyz.size()) {
                const auto& v = xyz[axes.size()];
                def = QString::fromStdString(v.is_string() ? v.get<std::string>() : v.dump());
            }
            axes.push_back(field(key, QString("Scale %1").arg(key[5]), def, ""));
        }
        auto showScale = [factor, axes](int i) {
            factor->parentWidget()->setVisible(i == 0);
            for (auto* axis : axes) axis->parentWidget()->setVisible(i == 1);
        };
        connect(mode, &QComboBox::currentIndexChanged, mode, showScale);
        showScale(mode->currentIndex());
        return;
    }
    if (kind == FeatureKind::ExtractGeometry) {
        combo("extractMode", "抽取范围", {"所选面", "相切面链", "整个实体副本"},
              pj.value("copyWholeBody", false) ? 2 : pj.contains("selectionRule") ? 1 : 0);
        collector("source", "源面或实体", SubshapeKind::Face, true, refs);
        return;
    }

    auto* placement = collector("face", "目标平面或圆柱面", SubshapeKind::Face, false, refs);
    if (kind == FeatureKind::TextEmboss) {
        combo("textMode", "文字模式", {"独立三维立体字", "平面阳刻凸字", "平面阴刻凹字", "圆柱外圆缠绕刻字"},
              pj.value("wrapOnCylinder", false) ? 3 : pj.value("booleanMode", 0));
        panel->addTextField(g, "text", QStringLiteral("文字"), parameterText(pj, "text", "RUIGOU"));
        field("fontHeightMm", "字体高度", "12");
        field("thicknessOrDepthMm", "厚度 / 深度", "2");
    } else if (kind == FeatureKind::MachinedSlot) {
        combo("kind", "槽类型", {"直通矩形槽", "双圆头平键槽 (GB/T 1096)", "标准T型槽", "燕尾槽"}, 1);
        field("lengthMm", "长度", "36");
        field("widthMm", "槽宽", "8");
        field("totalDepthMm", "总深度", "5");
        field("bottomWidthMm", "槽底宽", "14");
        field("headHeightMm", "T 型头部高度", "2.5");
    } else {
        auto* section = combo("section", "截面", {"矩形卡簧/退刀槽 (GB/T 894)", "U型圆底O圈槽", "球面滚道槽"});
        auto* external = panel->addToggle(g, "externalGroove", "外轴槽 (取消为内孔槽)", pj.value("externalGroove", true));
        field("grooveBottomDiaMm", "槽底直径", "28.6");
        field("grooveWidthMm", "槽宽", "1.6");
        auto lookup = [this, panel, placement, section, external] {
            if (section->currentIndex() || !external->isChecked() || placement->selectedRefs().empty()) return;
            const auto& ref = placement->selectedRefs().front();
            const auto* body = referencedBody(*partDoc_, ref);
            if (!body || ref.kind != SubshapeKind::Face) return;
            const int index = body->brep.resolveFaceRef(ref);
            if (index < 1) return;
            const auto face = body->brep.inspectFace(index);
            if (face.kind != AnalyticSurfaceKind::Cylinder) return;
            // GB/T 894-2017, type A. Only apply a tabulated nominal shaft size.
            static constexpr double sizes[][3] = {
                {10,9.6,1.1}, {12,11.5,1.1}, {15,14.3,1.1}, {17,16.2,1.1}, {20,19,1.3},
                {22,21,1.3}, {25,23.9,1.3}, {28,26.6,1.6}, {30,28.6,1.6}, {35,33,1.6},
                {40,37.5,1.85}, {45,42.5,1.85}, {50,47,2.15}, {55,52,2.15}, {60,57,2.15},
                {65,62,2.65}, {70,67,2.65}, {80,76.5,2.65}
            };
            for (const auto& row : sizes) if (std::abs(2 * face.radius - row[0]) < 1e-4) {
                panel->setTextValue("grooveBottomDiaMm", QString::number(row[1]));
                panel->setTextValue("grooveWidthMm", QString::number(row[2]));
                return;
            }
            panel->setTextValue("grooveBottomDiaMm", "");
            panel->setTextValue("grooveWidthMm", "");
            panel->setStatusBanner("此轴径未收录在卡簧槽表中，请输入槽底直径和槽宽");
        };
        connect(placement, &SelectionCollectorWidget::selectionModified, placement, lookup);
        connect(section, &QComboBox::currentIndexChanged, placement, lookup);
        connect(external, &QCheckBox::toggled, placement, lookup);
        if (!editing) lookup();
    }
}

// ============================================================================
// Live B-Rep Preview Evaluator for All Parametric Feature Commands
// ============================================================================
Result<BrepBody> MainWindow::evaluateModelingPanel(FeatureKind kind, FeatureRecord* outRecord,
                                                  std::optional<FeatureRecord>* inputFeature) {
    using R = Result<BrepBody>;
    auto invalid = [](const QString& msg) { return R::failure(ErrorCode::InvalidInput, msg.toStdString()); };
    auto* panel = blockUiPanel_;
    FeatureRecord rec;
    rec.kind = kind;
    rec.tag = panel->editingFeatureTag();
    rec.name = QString("%1 (%2)").arg(CommandRegistry::findById(panel->activeCommandId())->titleZh)
                                  .arg(partDoc_->features().size()).toStdString();
    const auto* editing = partDoc_->findFeature(rec.tag);
    const auto& inputs = editing && modelingEditInputs_ ? *modelingEditInputs_ : *partDoc_;
    json pj = json::object();
    if (editing) {
        auto previous = json::parse(editing->paramsJson, nullptr, false);
        if (previous.is_object()) pj = std::move(previous);
    }
    QString invalidField;
    auto number = [&](const char* key) {
        const auto text = panel->textValue(key);
        auto value = partDoc_->expressions().evaluateFormula(text.toStdString());
        if (!value.ok() || !std::isfinite(*value.value)) invalidField = key;
        pj[key] = text.toStdString();
    };
    auto index = [&](const char* key) {
        int i = panel->enumIndex(key);
        pj[key] = i;
        return i;
    };
    auto toggle = [&](const char* key) { pj[key] = panel->boolValue(key); };
    auto refs = [&](const char* key) { return panel->collectorRefs(key); };
    auto hostFor = [&](const TopoRef& ref) {
        if (!ref.sceneBodyTag && !ref.bodyFeatureTag) return inputs.primarySolidBody();
        return referencedBody(inputs, ref);
    };
    auto append = [&](const std::vector<TopoRef>& selected) {
        for (const auto& ref : selected) {
            rec.topoRefs.push_back(ref);
            addParent(rec, ref.bodyFeatureTag ? ref.bodyFeatureTag : ref.sceneBodyTag);
        }
    };
    auto setTarget = [&](const SceneBodyObject* host) {
        if (!host) return;
        pj["targetBodyTag"] = host->bodyTag;
        // Preserve the preceding operation on this body when its persistent tag belongs to the base.
        SafeTag previous = host->ownerFeatureTag;
        for (const auto& f : partDoc_->features()) {
            if (f.tag == rec.tag || (partDoc_->rollbackIndex() >= 0 && f.timestampOrder > partDoc_->rollbackIndex())) break;
            if (std::find(f.producedBodyTags.begin(), f.producedBodyTags.end(), host->bodyTag) != f.producedBodyTags.end())
                previous = f.tag;
        }
        addParent(rec, previous);
    };
    auto selectedFace = [&](const TopoRef& ref) -> std::optional<FaceInspectionInfo> {
        const auto* host = hostFor(ref);
        if (ref.kind != SubshapeKind::Face || !host) return {};
        auto i = host->brep.resolveFaceRef(ref);
        if (i < 1 || i > host->brep.faceCount()) return {};
        return host->brep.inspectFace(i);
    };
    std::optional<FeatureRecord> input;

    if (!panel->activeCommandId().startsWith("UG_MODELING_")) {
        const auto error = readShapePanel(inputs, rec, pj);
        if (!error.isEmpty()) return invalid(error);
    } else if (kind == FeatureKind::Extrude || kind == FeatureKind::Revolve) {
        const bool extrude = kind == FeatureKind::Extrude;
        auto profile = refs("profile3DRefs");
        auto sketch = profile.empty() ? selectedFeature(panel, "sketchIdx") : kNullTag;
        const bool picked3D = !profile.empty();
        if (picked3D) {
            for (const auto& ref : profile) {
                if (ref.kind == SubshapeKind::Face) {
                    const auto face = selectedFace(ref);
                    if (!face || face->kind != AnalyticSurfaceKind::Plane || profile.size() != 1)
                        return invalid("请选择一个平面或一组构成轮廓的边");
                } else if (ref.kind != SubshapeKind::Edge) return invalid("请选择三维平面或边环");
            }
            append(profile);
        } else if (!sketch) {
            // The default section is a real editable parent sketch in the saved history.
            input.emplace();
            input->kind = FeatureKind::Sketch;
            input->name = extrude ? "默认矩形截面" : "默认阶梯法兰截面";
            input->ownedSketch = std::make_shared<Sketch>(extrude ? CoordinateSystem::worldXY() : CoordinateSystem::worldZX());
            if (extrude) input->ownedSketch->addRectangle2Point({-40,-25}, {40,25});
            else {
                const std::vector<Vec2> pts{{8,0},{28,0},{28,12},{18,12},{18,45},{8,45}};
                for (size_t i = 0; i < pts.size(); ++i)
                    input->ownedSketch->addLineSegment(pts[i], pts[(i+1) % pts.size()]);
            }
        }
        pj["sketchTag"] = sketch;
        pj["usePicked3DProfile"] = picked3D;
        addParent(rec, sketch);
        pj.erase("sketchRegionIds");
        const auto idsText = panel->textValue("sketchRegionIds");
        if (!idsText.isEmpty()) {
            if (!sketch) return invalid("指定草图区域前，请选择对应的草图并清空三维轮廓");
            std::vector<int> ids;
            for (auto token : idsText.split(',')) {
                bool ok;
                const int id = token.trimmed().toInt(&ok);
                if (!ok || id < 1) return invalid("区域编号必须为逗号分隔的正整数");
                if (std::find(ids.begin(), ids.end(), id) == ids.end()) ids.push_back(id);
            }
            pj["sketchRegionIds"] = ids;
        }
        pj.erase("mode");
        auto boolean = index("booleanMode");
        int limit = 0;
        if (extrude) {
            limit = index("limitType");
            for (auto key : {"startDistanceMm","endDistanceMm","draftAngleDeg","thinWallOuterOffsetMm","thinWallInnerOffsetMm"})
                number(key);
            toggle("thinWall");
            toggle("reverseDirection");
            pj.erase("untilFaceIndex");
            pj.erase("untilFaceRef");
            if (limit == 4) {
                auto stop = refs("untilFace");
                if (stop.size() != 1 || stop.front().kind != SubshapeKind::Face)
                    return invalid("请选择终止面或基准面");
                append(stop); // PartDocument resolves the last reference as the stop surface.
            }
        } else {
            number("endAngleDeg");
            const auto axis = index("axisPreset");
            if (axis == 3) {
                const auto selected = refs("axisRef");
                if (selected.size() == 1 && selected.front().isDirectionPoint())
                    return invalid("已选参考起点，请继续选择第 2 个点以建立方向向量");
                const auto resolved = referenceDirection(inputs, selected);
                if (!resolved.valid) return invalid("请选择面、圆、边、基准轴或两个不同的点作为旋转轴");
                pj["axisRefIndex"] = rec.topoRefs.size();
                append(selected);
                pj["axisOrigin"] = vec3Arr(resolved.anchorWorld);
                pj["axisDirection"] = vec3Arr(resolved.unitDir);
            } else {
                if (pj.contains("axisRefIndex")) pj.erase("axisOrigin");
                pj.erase("axisRefIndex");
                const Vec3 dir = axis == 1 ? Vec3{1,0,0} : axis == 2 ? Vec3{0,0,1} : Vec3{0,1,0};
                pj["axisDirection"] = vec3Arr(dir);
            }
        }
        if (boolean || limit == 2 || limit == 3) {
            auto* host = picked3D ? hostFor(profile.front()) : inputs.primarySolidBody();
            if (editing && pj.contains("targetBodyTag")) host = inputs.findBody(pj.value("targetBodyTag", kNullTag));
            if (!host) return invalid("此拉伸限制或布尔方式需要目标实体");
            setTarget(host);
        } else pj.erase("targetBodyTag");
    } else if (kind == FeatureKind::Pattern || kind == FeatureKind::Mirror) {
        const bool feature = panel->enumIndex("patternScope") == 0;
        pj["patternScope"] = feature ? "feature" : "body";
        for (auto key : {"sourceFeatureTag","featureTags","faceIndices","targetBodyTag","pathTag","datumTag"}) pj.erase(key);
        if (feature) {
            auto source = selectedFeature(panel, "sourceFeatureTag");
            if (!source) return invalid("请选择源特征");
            pj["sourceFeatureTag"] = source;
            addParent(rec, source);
        } else {
            auto targets = refs("targetBody");
            const auto* host = targets.empty() ? inputs.primarySolidBody() : hostFor(targets.front());
            if (!host || host->isCurve || host->isSheet) return invalid("请选择源实体");
            setTarget(host);
        }
        if (kind == FeatureKind::Pattern) {
            const int type = index("patternType");
            if (type == 0) for (auto key : {"count1","pitch1Mm","count2","pitch2Mm"}) number(key);
            if (type == 1) {
                number("count1");
                number("spanAngleDeg");
                pj["circularCount"] = pj["count1"];
            }
            if (type == 2) {
                number("pathCount");
                toggle("alignToCurveTangent");
                auto path = refs("path");
                if (path.empty()) return invalid("请选择路径曲线或边");
                const auto* pathBody = hostFor(path.front());
                if (path.front().kind != SubshapeKind::Edge) {
                    if (!pathBody || !pathBody->isCurve) return invalid("沿曲线阵列需要路径曲线或边");
                    pj["pathTag"] = pathBody->bodyTag;
                }
                append(path);
            }
            const auto counts = type == 0 ? QStringList{"count1", "count2"} :
                                type == 1 ? QStringList{"count1"} : QStringList{"pathCount"};
            for (const auto& key : counts) {
                double n = panel->evalDouble(key, partDoc_->expressions(), 0);
                if (n < 1 || n > std::numeric_limits<int>::max() || std::floor(n) != n)
                    return invalid("阵列实例数量必须为正整数");
            }
            toggle("uniteInstances");
        } else {
            const int preset = index("planePreset");
            auto face = refs("mirrorFace");
            CoordinateSystem plane = preset == 1 ? CoordinateSystem::worldZX() :
                                     preset == 2 ? CoordinateSystem::worldXY() : CoordinateSystem::worldYZ();
            if (preset == 4 && pj.contains("mirrorPlane")) {
                const auto saved = pj.value("originalMirrorPlane", pj.at("mirrorPlane"));
                pj["originalMirrorPlane"] = saved;
                plane = makeOrthonormalCsysFromOriginAndZ(jsonVec3(saved.value("origin", json::array())),
                    jsonVec3(saved.value("zAxis", json::array()), {1,0,0}), jsonVec3(saved.value("xAxis", json::array()), {0,1,0}));
            }
            if (preset == 3) {
                if (face.empty()) return invalid("请选择镜像基准面或平面");
                auto picked = pickedPlane(inputs, face.front());
                if (!picked) return invalid("镜像参考必须为平面");
                plane = *picked;
                append(face);
            }
            number("offsetMm");
            const double off = panel->evalDouble("offsetMm", partDoc_->expressions());
            plane.origin = plane.origin + plane.zAxis * off;
            pj["mirrorPlane"] = csysJson(plane);
            if (preset == 3 && off == 0) {
                const auto* datum = inputs.findFeature(face.front().bodyFeatureTag);
                if (datum && datum->kind == FeatureKind::DatumPlane) pj["datumTag"] = datum->tag;
            }
            toggle("uniteWithOriginal");
        }
    } else if (kind == FeatureKind::Shell) {
        auto open = refs("faces"), alt = refs("altThickFaces");
        const auto* host = !open.empty() ? hostFor(open.front()) :
                           !alt.empty() ? hostFor(alt.front()) : inputs.primarySolidBody();
        if (!host || !host->brep.faceCount()) return invalid("请选择需要抽壳的实体表面");
        if (open.empty() && alt.empty()) {
            int top = 1;
            for (int i = 2; i <= host->brep.faceCount(); ++i)
                if (host->brep.inspectFace(i).centroid.z > host->brep.inspectFace(top).centroid.z) top = i;
            auto ref = host->brep.makeFaceRef(top, host->ownerFeatureTag);
            ref.sceneBodyTag = host->bodyTag;
            open.push_back(ref);
        }
        setTarget(host);
        append(open);
        append(alt);
        for (const auto& ref : rec.topoRefs)
            if (ref.kind != SubshapeKind::Face || hostFor(ref) != host) return invalid("抽壳表面必须属于同一实体");
        for (auto key : {"altFaceRefs","altFaceIndices","customFaceThicknesses","openFaceIndices","slotColorIndex"})
            pj.erase(key);
        std::vector<int> wallSlots(open.size(), 0);
        wallSlots.resize(open.size() + alt.size(), 1);
        pj["slotColorIndices"] = wallSlots;
        number("thicknessMm");
        if (!alt.empty()) number("altThicknessMm");
        else pj.erase("altThicknessMm");
    } else if (kind == FeatureKind::FaceBlend) {
        auto a = refs("faceSetA"), b = refs("faceSetB");
        if (a.empty() || b.empty()) return invalid("请分别选择两组滚珠倒圆表面");
        auto* host = hostFor(a.front());
        append(a);
        append(b);
        for (auto& ref : rec.topoRefs)
            if (!host || ref.kind != SubshapeKind::Face || hostFor(ref) != host) return invalid("两组面必须属于同一实体");
        setTarget(host);
        pj.erase("faceSetA");
        pj.erase("faceSetB");
        pj["faceSetACount"] = a.size();
        number("radiusMm");
    } else if (kind == FeatureKind::TrimBody || kind == FeatureKind::DivideFace) {
        const bool trim = kind == FeatureKind::TrimBody;
        auto target = refs("targetBody"), tool = refs("tool");
        if (target.empty()) return invalid("请选择目标实体或面");
        const auto* host = hostFor(target.front());
        if (!host || host->isCurve || (trim && host->isSheet)) return invalid("目标几何无效");
        setTarget(host);
        append(target);
        for (auto key : {"toolBodyTag","sheetTag","toolTag","pathTag","datumTag","plane","splitPlane"}) pj.erase(key);
        auto sketchTag = selectedFeature(panel, "splitSketchTag");
        if (!trim && sketchTag) {
            // DivideFace consumes a scene curve. Project the sketch as an associative upstream Curve3D.
            auto* sketch = partDoc_->findFeature(sketchTag);
            if (!sketch || !sketch->ownedSketch) return invalid("分割草图不可用");
            input.emplace();
            input->kind = FeatureKind::Curve3D;
            input->name = "分割草图投影";
            input->parentTags = {sketchTag, host->ownerFeatureTag};
            json projection{{"subType","project"}, {"curveTag",sketchTag},
                            {"direction",vec3Arr(-sketch->ownedSketch->plane().zAxis)}};
            if (target.front().kind == SubshapeKind::Face) {
                // Curve3D resolves the projection surface from reference slot 1.
                input->topoRefs = {target.front(),target.front()};
            } else projection["targetBodyTag"] = host->bodyTag;
            input->paramsJson = projection.dump();
        } else {
            if (tool.empty()) return invalid("请选择修剪或分割工具");
            const auto& r = tool.front();
            auto* source = hostFor(r);
            const auto* f = partDoc_->findFeature(r.bodyFeatureTag);
            if (f && f->kind == FeatureKind::DatumPlane) pj["datumTag"] = f->tag;
            else if (r.kind == SubshapeKind::Face) {
                if (trim && !pickedPlane(inputs, r)) return invalid("请选择平面或完整修剪片体");
            } else if (r.kind == SubshapeKind::Solid || r.kind == SubshapeKind::Shell) {
                if (!source || (trim ? !source->isSheet : !source->isCurve)) return invalid("请选择修剪片体或分割曲线");
                pj["toolBodyTag"] = source->bodyTag;
            } else if (trim || r.kind != SubshapeKind::Edge) return invalid("请选择有效的分割工具");
            if (tool.size() > 1 && std::ranges::any_of(tool, [](const TopoRef& ref) { return ref.kind != SubshapeKind::Edge; }))
                return invalid("多选分割工具时请选择同一边环上的边");
            append(tool);
        }
        if (trim) toggle("flipKeepSide");
    } else if (kind == FeatureKind::ScaleBody || kind == FeatureKind::ExtractGeometry) {
        const bool scale = kind == FeatureKind::ScaleBody;
        auto source = refs(scale ? "targetBody" : "source");
        const auto* host = source.empty() && scale ? inputs.primarySolidBody() :
                           !source.empty() ? hostFor(source.front()) : nullptr;
        if (!host) return invalid("请选择源面或实体");
        setTarget(host);
        append(source);
        if (scale) {
            for (auto key : {"scaleXYZ","scaleX","scaleY","scaleZ","scaleFactor"}) pj.erase(key);
            if (index("scaleMode") == 0) number("scaleFactor");
            else for (auto key : {"scaleX","scaleY","scaleZ"}) number(key);
        } else {
            const int mode = index("extractMode");
            for (const auto& r : source)
                if (hostFor(r) != host || (mode != 2 && r.kind != SubshapeKind::Face)) return invalid("请选择同一对象上的源面");
            pj.erase("faceIndices");
            pj.erase("selectionRule");
            pj["sourceBodyTag"] = host->bodyTag;
            pj["copyWholeBody"] = mode == 2;
            if (mode == 1) pj["selectionRule"] = static_cast<int>(FaceSelectionRule::TangentFaces);
        }
    } else {
        auto faces = refs("face");
        const int textMode = kind == FeatureKind::TextEmboss ? index("textMode") : -1;
        if (faces.empty() && textMode != 0) return invalid("请选择放置特征的面");
        std::optional<FaceInspectionInfo> face;
        if (!faces.empty()) {
            face = selectedFace(faces.front());
            if (!face) return invalid("请选择有效的工作零件表面");
            setTarget(hostFor(faces.front()));
            append(faces);
        }
        auto hit = !faces.empty() && faces.front().hasExactPickPoint ? faces.front().exactPickPoint :
                   face ? face->centroid : Vec3{};
        if (kind == FeatureKind::TextEmboss) {
            if (face && face->kind != (textMode == 3 ? AnalyticSurfaceKind::Cylinder : AnalyticSurfaceKind::Plane))
                return invalid("所选表面与文字模式不符");
            pj.erase("mode");
            pj["text"] = panel->textValue("text").toStdString();
            number("fontHeightMm");
            number("thicknessOrDepthMm");
            pj["booleanMode"] = textMode == 3 ? static_cast<int>(BooleanMode::Subtract) : textMode;
            pj["wrapOnCylinder"] = textMode == 3;
            if (face && textMode == 3) {
                auto frame = face->localFrame;
                const auto axisPoint = frame.origin + frame.zAxis * (hit - frame.origin).dot(frame.zAxis);
                const auto radial = hit - axisPoint;
                pj["cylinderAxisFrame"] = csysJson(makeOrthonormalCsysFromOriginAndZ(axisPoint, frame.zAxis,
                                                       radial.lengthSq() > 1e-12 ? radial : frame.xAxis));
                pj["cylinderRadiusMm"] = face->radius;
            } else if (face) {
                auto plane = face->localFrame;
                plane.origin = projectPointOntoPlane(hit, plane.origin, plane.zAxis);
                pj["placementFrame"] = csysJson(plane);
            } else if (textMode == 0) pj.erase("targetBodyTag");
        } else if (kind == FeatureKind::ShaftGroove) {
            if (face->kind != AnalyticSurfaceKind::Cylinder) return invalid("请选择圆柱轴或孔的圆柱面");
            index("section");
            toggle("externalGroove");
            number("grooveBottomDiaMm");
            number("grooveWidthMm");
            auto frame = face->localFrame;
            frame.origin = frame.origin + frame.zAxis * (hit - frame.origin).dot(frame.zAxis);
            pj["cylinderAxisFrame"] = csysJson(frame);
            pj["outerShaftDiaMm"] = 2 * face->radius;
        } else {
            if (face->kind != AnalyticSurfaceKind::Plane && face->kind != AnalyticSurfaceKind::Cylinder)
                return invalid("请选择平面或圆柱轴表面");
            index("kind");
            for (auto key : {"lengthMm","widthMm","totalDepthMm","bottomWidthMm","headHeightMm"}) number(key);
            auto frame = face->localFrame;
            if (face->kind == AnalyticSurfaceKind::Cylinder) {
                auto axisPt = frame.origin + frame.zAxis * (hit-frame.origin).dot(frame.zAxis);
                auto radial = hit - axisPt;
                if (radial.lengthSq() < 1e-12) radial = frame.xAxis;
                radial = radial.normalized();
                frame = makeOrthonormalCsysFromOriginAndZ(axisPt + radial * face->radius, radial, frame.zAxis);
            } else frame.origin = projectPointOntoPlane(hit, frame.origin, frame.zAxis);
            pj["placementFrame"] = csysJson(frame);
        }
    }
    if (!invalidField.isEmpty()) return invalid("无效参数表达式 " + invalidField);

    // Use the same regeneration code for preview and commit, including feature material deltas and topology naming.
    // A new, standalone swept tool with its own default section has no host geometry.
    const int limit=pj.value("limitType",0);
    const bool standalone=!outRecord && !editing && input && input->kind==FeatureKind::Sketch && !pj.contains("axisRefIndex") &&
        (kind==FeatureKind::Revolve || (kind==FeatureKind::Extrude && limit<=1));
    PartDocument preview=standalone ? PartDocument("preview") : isolatedModelingHistory(*partDoc_);
    if (standalone) preview.expressions()=partDoc_->expressions();
    if (input) {
        if (editing && editing->timestampOrder == 0) return invalid("无法在第一个特征前插入截面");
        input->tag = preview.allocateTag();
        if (editing) preview.setRollbackIndex(editing->timestampOrder - 1, false);
        preview.addFeature(*input, false);
        const bool section = input->kind == FeatureKind::Sketch;
        pj[section ? "sketchTag" : "toolBodyTag"] = input->tag;
        addParent(rec, input->tag);
        if (!section) {
            TopoRef projected;
            projected.kind = SubshapeKind::Solid;
            projected.sceneBodyTag = projected.bodyFeatureTag = input->tag;
            rec.topoRefs.push_back(projected);
        }
    }
    // In the viewport show the swept tool so region boundaries remain visible against the host.
    if (!outRecord && (kind == FeatureKind::Extrude || kind == FeatureKind::Revolve)) {
        pj.erase("mode");
        pj["booleanMode"] = static_cast<int>(BooleanMode::None);
    }
    rec.paramsJson = pj.dump();
    SafeTag tag = rec.tag;
    if (auto* old = preview.findFeature(tag)) {
        old->paramsJson = rec.paramsJson;
        old->parentTags = rec.parentTags;
        old->topoRefs = rec.topoRefs;
        preview.setRollbackIndex(old->timestampOrder, false);
    } else tag = preview.addFeature(rec, false);
    std::string error;
    preview.regenerateAll(&error);
    auto* built = preview.findFeature(tag);
    if (!built || built->failed || built->producedBodyTags.empty())
        return invalid(QString::fromStdString(built && !built->errorMessage.empty() ? built->errorMessage :
                       error.empty() ? "特征未生成实体，请检查输入或抑制条件" : error));
    const auto* body = preview.findBody(built->producedBodyTags.front());
    if (!body) return invalid("预览实体不可用");
    if (outRecord) {
        if (input && inputFeature) {
            input->tag = partDoc_->allocateTag(); // Preview was copied from this document in the same UI event.
            *inputFeature = std::move(input);
        }
        *outRecord = std::move(rec);
    }
    return R::success(body->brep);
}

Result<BrepBody> MainWindow::evaluateCurrentBlockUiPreview(FeatureRecord* outRecord) {
    const QString cid = blockUiPanel_->activeCommandId();
    if (auto kind = modelingPanelKind(cid)) return evaluateModelingPanel(*kind, outRecord);
    if (editsSheetMetalLive(cid) || cid == "UG_SMD_JOG" || cid == "UG_SMD_SKETCH_BEND" ||
        cid == "UG_SMD_CLOSED_CORNER") return evaluateSheetMetalPanel(cid, outRecord);
    FeatureRecord rec;
    rec.tag = blockUiPanel_->editingFeatureTag();
    if (!rec.tag && (outRecord || (cid != "UG_EDIT_MOVE_OBJECT" && cid != "UG_DATUM_AXIS"))) rec.tag = partDoc_->allocateTag();

    const SceneBodyObject* targetObj = partDoc_->primarySolidBody();
    const BrepBody* targetBrep = targetObj ? &targetObj->brep : nullptr;

    if (cid == "UG_EDIT_MOVE_OBJECT") {
        const auto refs = blockUiPanel_->collectorRefs("targetBody");
        const auto* body = refs.empty() ? nullptr : referencedBody(*partDoc_, refs.front());
        const int mode = blockUiPanel_->enumIndex("motionMode");
        viewport3D_->setPartMoveBodyTag(body && mode == 0 ? body->bodyTag : kNullTag);
        if (!body || refs.front().componentInstanceTag)
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "请选择工作零件中的实体或片体");
        auto value = [&](const QString& key) {
            return blockUiPanel_->evalDouble(key, partDoc_->expressions(), std::numeric_limits<double>::quiet_NaN());
        };
        auto vector = [&](const QString& key) { return Vec3{value(key + "X"), value(key + "Y"), value(key + "Z")}; };
        RigidTransform xf;
        if (mode == 0 || mode == 2) {
            auto axis = vector("axisDir");
            if (axis.lengthSq() < 1e-16) return Result<BrepBody>::failure(ErrorCode::InvalidInput, "旋转轴方向无效");
            xf = RigidTransform::axisAngle(vector("axisOrigin"), axis, value("angleDeg") * std::numbers::pi / 180);
            if (mode == 0) {
                auto drag = viewport3D_->partMovePreviewTransform();
                // Snap translations only. Rotating about an offset pivot includes an exact compensating translation.
                if (gridSpacingMm_ > 0 && drag.rot == RigidTransform::identity().rot) {
                    auto snap = [&](double d) { return std::round(d / gridSpacingMm_) * gridSpacingMm_; };
                    drag.trans = {snap(drag.trans.x), snap(drag.trans.y), snap(drag.trans.z)};
                }
                xf = RigidTransform::translation(vector("delta")).compose(xf).compose(drag);
            }
        } else if (mode == 1) {
            xf = RigidTransform::translation(vector("to") - vector("from"));
        } else {
            auto frame = [&](const QString& key) {
                const int idx = blockUiPanel_->enumIndex(key);
                const auto& datums = partDoc_->activeDatums();
                const auto c = idx == 1 ? partDoc_->wcs() : idx >= 2 && static_cast<size_t>(idx - 2) < datums.size() ?
                    datums[idx - 2].csys : CoordinateSystem::worldXY();
                return RigidTransform{{c.xAxis.x,c.yAxis.x,c.zAxis.x, c.xAxis.y,c.yAxis.y,c.zAxis.y,
                                       c.xAxis.z,c.yAxis.z,c.zAxis.z}, c.origin};
            };
            xf = frame("toCsys").compose(frame("fromCsys").inverse());
        }
        if (!std::isfinite(xf.trans.lengthSq()) || !std::all_of(xf.rot.begin(), xf.rot.end(), [](double n) { return std::isfinite(n); }))
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "请输入有效的运动参数");
        const bool copy = blockUiPanel_->enumIndex("resultMode") == 1;
        const double count = copy ? value("copyCount") : 0;
        if (copy && !(count >= 1 && count <= 20 && std::floor(count) == count))
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "复制数量必须是 1–20 的整数");
        rec.kind = FeatureKind::TransformBody;
        rec.name = copy ? "复制对象" : "移动对象";
        rec.parentTags = {body->ownerFeatureTag};
        rec.topoRefs = refs;
        rec.paramsJson = json{{"targetBodyTag", body->bodyTag}, {"copy", copy}, {"copyCount", static_cast<int>(count)},
                              {"transform", {{"rot", xf.rot}, {"trans", vec3Arr(xf.trans)}}}}.dump();
        if (outRecord) *outRecord = std::move(rec);
        return Result<BrepBody>::success(body->brep.transformed(xf));
    }

    // 3. Hole (StandardsDb + Exact Pick Point Projection onto Planar Face!)
    if (cid == "UG_MODELING_HOLE_FEATURE") {
        if (!targetBrep) return Result<BrepBody>::failure(ErrorCode::NoWorkPart, "请先创建基础实体再打孔");
        rec.kind = FeatureKind::Hole;
        rec.name = QString("孔 (%1)").arg(partDoc_->features().size()).toStdString();
        rec.topoRefs = blockUiPanel_->collectorRefs("face");

        const SceneBodyObject* hostObj = !rec.topoRefs.empty()
            ? resolvePartBodyForRef(*partDoc_, rec.topoRefs.front())
            : targetObj;
        const BrepBody& hostBrep = hostObj ? hostObj->brep : *targetBrep;

        HoleParams hp;
        hp.type = static_cast<HoleType>(blockUiPanel_->enumIndex("holeType"));
        hp.diameterMm = blockUiPanel_->evalDouble("diameterMm", partDoc_->expressions(), 9.0);
        hp.depthMm = blockUiPanel_->evalDouble("depthMm", partDoc_->expressions(), 24.0);
        hp.throughAll = blockUiPanel_->boolValue("throughAll");
        hp.cboreDiameterMm = blockUiPanel_->evalDouble("cboreDiameterMm", partDoc_->expressions(), 14.5);
        hp.cboreDepthMm = blockUiPanel_->evalDouble("cboreDepthMm", partDoc_->expressions(), 8.4);
        hp.csinkDiameterMm = blockUiPanel_->evalDouble("csinkDiameterMm", partDoc_->expressions(), 16.5);
        hp.csinkAngleDeg = blockUiPanel_->evalDouble("csinkAngleDeg", partDoc_->expressions(), 90.0);
        hp.threadPitchMm = blockUiPanel_->evalDouble("threadPitchMm", partDoc_->expressions(), 1.25);
        hp.modelHelicalThread = blockUiPanel_->boolValue("modelHelicalThread");

        hp.threadDesignation = threadDesignation(*blockUiPanel_, hp.diameterMm, hp.threadPitchMm,
                                                 hp.type != HoleType::TappedMetric);
        if (hp.type == HoleType::TappedMetric && hp.diameterMm < 3 && hp.threadPitchMm == HoleParams{}.threadPitchMm) {
            const auto spec = StandardsDb::lookupThreadSpec(hp.threadDesignation);
            if (!spec.designation.empty()) hp.threadPitchMm = spec.pitchMm;
        }

        if (!rec.topoRefs.empty()) {
            const TopoRef& ref = rec.topoRefs.front();
            const int fIdx = hostBrep.resolveFaceRef(ref);
            if (fIdx >= 1) {
                const auto fi = hostBrep.inspectFace(fIdx);
                hp.axisDirection = -fi.outwardNormal.normalized();
                Vec3 holeCenter = fi.centroid;
                if (ref.hasExactPickPoint && fi.kind == AnalyticSurfaceKind::Plane) {
                    holeCenter = projectPointOntoPlane(ref.exactPickPoint, fi.centroid, fi.outwardNormal);
                }
                hp.centers = {holeCenter};
            }
        }
        if (hp.centers.empty()) {
            const auto bb = hostBrep.boundingBox();
            hp.centers = {{bb.center().x, bb.center().y, bb.maxPt.z}};
            hp.axisDirection = {0.0, 0.0, -1.0};
        }

        rec.paramsJson = json{
            {"holeType", static_cast<int>(hp.type)},
            {"diameterMm", hp.diameterMm},
            {"depthMm", hp.depthMm},
            {"throughAll", hp.throughAll},
            {"cboreDiameterMm", hp.cboreDiameterMm},
            {"cboreDepthMm", hp.cboreDepthMm},
            {"csinkDiameterMm", hp.csinkDiameterMm},
            {"csinkAngleDeg", hp.csinkAngleDeg},
            {"threadDesignation", hp.threadDesignation},
            {"threadPitchMm", hp.threadPitchMm},
            {"modelHelicalThread", hp.modelHelicalThread},
            {"centers", json::array({vec3Arr(hp.centers.front())})},
            {"axisDirection", vec3Arr(hp.axisDirection)},
        }.dump();
        if (outRecord) *outRecord = rec;
        return ModelingOps::makeHoles(hostBrep, hp);
    }

    // 4. Thread Feature
    if (cid == "UG_MODELING_THREAD_FEATURE") {
        if (!targetBrep) return Result<BrepBody>::failure(ErrorCode::NoWorkPart, "请先创建含圆柱轴或圆孔的实体");
        rec.kind = FeatureKind::HelicalThread;
        rec.name = QString("螺旋螺纹 (%1)").arg(partDoc_->features().size()).toStdString();
        rec.topoRefs = blockUiPanel_->collectorRefs("cylFace");

        const SceneBodyObject* hostObj = !rec.topoRefs.empty()
            ? resolvePartBodyForRef(*partDoc_, rec.topoRefs.front())
            : targetObj;
        const BrepBody& hostBrep = hostObj ? hostObj->brep : *targetBrep;

        const double nomDia = blockUiPanel_->evalDouble("nominalDiaMm", partDoc_->expressions(), 12.0);
        const double pitch = blockUiPanel_->evalDouble("pitchMm", partDoc_->expressions(), 1.75);
        const double len = blockUiPanel_->evalDouble("lengthMm", partDoc_->expressions(), 18.0);
        bool internal = blockUiPanel_->boolValue("internalThread");
        CoordinateSystem axisCsys = CoordinateSystem::worldXY();

        if (!rec.topoRefs.empty()) {
            const int fIdx = hostBrep.resolveFaceRef(rec.topoRefs.front());
            if (fIdx >= 1) {
                const auto fi = hostBrep.inspectFace(fIdx);
                axisCsys = fi.localFrame;
                if (fi.kind == AnalyticSurfaceKind::Cylinder && fi.radius > 0.0) {
                    axisCsys.origin = projectPointOntoPlane(fi.centroid, fi.localFrame.origin, fi.localFrame.zAxis);
                }
            }
        } else {
            // Find first cylindrical face on hostBrep if user hasn't picked yet
            for (int i = 1; i <= hostBrep.faceCount(); ++i) {
                const auto fi = hostBrep.inspectFace(i);
                if (fi.kind == AnalyticSurfaceKind::Cylinder && fi.radius > 0.0) {
                    axisCsys = fi.localFrame;
                    break;
                }
            }
        }

        rec.paramsJson = json{
            {"csys", csysJson(axisCsys)},
            {"threadDesignation", threadDesignation(*blockUiPanel_, nomDia, pitch)},
            {"nominalDiaMm", nomDia},
            {"pitchMm", pitch},
            {"lengthMm", len},
            {"internalThread", internal},
        }.dump();
        if (outRecord) *outRecord = rec;
        return ModelingOps::cutHelicalThread(hostBrep, axisCsys, nomDia, pitch, len, internal);
    }

    // 5. Sweep Along Guide
    if (cid == "UG_MODELING_SWEEP_FEATURE") {
        rec.kind = FeatureKind::Sweep;
        rec.name = QString("扫掠 (%1)").arg(partDoc_->features().size()).toStdString();
        const auto secRefs = blockUiPanel_->collectorRefs("secRef");
        const auto guideRefs = blockUiPanel_->collectorRefs("guideRef");
        const double r = std::max(0.5, blockUiPanel_->evalDouble("sectionRadiusMm", partDoc_->expressions(), 5.0));
        const auto bm = static_cast<BooleanMode>(blockUiPanel_->enumIndex("booleanMode"));

        BrepBody spineWire;
        if (!guideRefs.empty()) {
            if (const auto* b = resolvePartBodyForRef(*partDoc_, guideRefs.front())) {
                const int eIdx = b->brep.resolveEdgeRef(guideRefs.front());
                if (eIdx >= 1) spineWire = BrepBody(b->brep.edgeAt(eIdx));
            }
        }
        if (spineWire.isNull()) {
            auto sp = CurveSurfaceOps::makeStudioSplineThroughPoints({{-45.0, 0.0, 0.0}, {-15.0, 18.0, 24.0}, {25.0, -10.0, 38.0}, {55.0, 0.0, 42.0}});
            if (sp.ok()) spineWire = *sp.value;
        }

        BrepBody secBody;
        if (!secRefs.empty()) {
            if (const auto* b = resolvePartBodyForRef(*partDoc_, secRefs.front())) {
                const int eIdx = b->brep.resolveEdgeRef(secRefs.front());
                if (eIdx >= 1) secBody = BrepBody(b->brep.edgeAt(eIdx));
            }
        }
        if (secBody.isNull() && spineWire.edgeCount() >= 1) {
            const auto ei = spineWire.inspectEdge(1);
            const CoordinateSystem secFrame = makeOrthonormalCsysFromOriginAndZ(ei.startPt, ei.midTangent);
            auto cRes = CurveSurfaceOps::makeCircle3D(secFrame, r);
            if (cRes.ok()) secBody = *cRes.value;
        }

        auto res = ModelingOps::sweepAlongPath(secBody, spineWire, true, nullptr, BooleanMode::None);
        if (res.ok() && outRecord) {
            rec.kind = FeatureKind::ImportedBody;
            rec.importedSourceBody = (bm != BooleanMode::None && targetBrep)
                ? ([&]() {
                    auto bRes = ModelingOps::booleanOp(*targetBrep, *res.value, bm);
                    return bRes.ok() ? *bRes.value : *res.value;
                }())
                : *res.value;
            *outRecord = rec;
        }
        return res;
    }

    // 6. Tube
    if (cid == "UG_MODELING_TUBE_FEATURE") {
        rec.kind = FeatureKind::Tube;
        rec.name = QString("圆管 (%1)").arg(partDoc_->features().size()).toStdString();
        const double od = std::max(0.5, blockUiPanel_->evalDouble("outerDiameterMm", partDoc_->expressions(), 10.0));
        const double id = std::max(0.0, std::min(od - 0.4, blockUiPanel_->evalDouble("innerDiameterMm", partDoc_->expressions(), 6.0)));

        BrepBody spine;
        SafeTag spineFeatTag = kNullTag;
        const auto edgeRefs = blockUiPanel_->collectorRefs("pathEdge");
        if (!edgeRefs.empty()) {
            if (const auto* b = resolvePartBodyForRef(*partDoc_, edgeRefs.front())) {
                const int eIdx = b->brep.resolveEdgeRef(edgeRefs.front());
                if (eIdx >= 1) spine = BrepBody(b->brep.edgeAt(eIdx));
            }
        }
        if (spine.isNull()) {
            std::vector<SafeTag> curveFeatTags;
            for (const auto& f : partDoc_->features()) {
                if (f.kind == FeatureKind::Curve3D || f.kind == FeatureKind::Sketch) {
                    curveFeatTags.push_back(f.tag);
                }
            }
            const int cbIdx = blockUiPanel_->enumIndex("spineFeatIdx") - 1;
            if (cbIdx >= 0 && cbIdx < static_cast<int>(curveFeatTags.size())) {
                spineFeatTag = curveFeatTags[static_cast<std::size_t>(cbIdx)];
                if (const auto* b = partDoc_->findBody(spineFeatTag)) spine = b->brep;
                else if (const auto* sf = partDoc_->findFeature(spineFeatTag); sf && sf->ownedSketch) {
                    auto w = SketchSolverAndTools::buildProfileFaceOrWire(*sf->ownedSketch, false);
                    if (w.ok()) spine = *w.value;
                }
            }
        }
        if (spine.isNull()) {
            auto sp = CurveSurfaceOps::makeStudioSplineThroughPoints({{-45.0, -20.0, 15.0}, {0.0, 18.0, 35.0}, {45.0, -10.0, 20.0}});
            if (sp.ok()) spine = *sp.value;
        }

        auto res = ModelingOps::makeTube(spine, od, id);
        if (res.ok() && outRecord) {
            if (spineFeatTag != kNullTag) {
                rec.parentTags = {spineFeatTag};
                rec.paramsJson = json{{"spineTag", spineFeatTag}, {"outerDiameterMm", od}, {"innerDiameterMm", id}}.dump();
            } else {
                rec.kind = FeatureKind::ImportedBody;
                rec.importedSourceBody = *res.value;
            }
            *outRecord = rec;
        }
        return res;
    }

    // 7. Loft (Through Curves Solid/Sheet)
    if (cid == "UG_MODELING_LOFT_FEATURE") {
        rec.kind = FeatureKind::Loft;
        rec.name = QString("通过曲线组放样 (%1)").arg(partDoc_->features().size()).toStdString();
        const bool mkSolid = blockUiPanel_->boolValue("makeSolid");
        const bool ruled = blockUiPanel_->boolValue("ruled");
        const double h = std::max(5.0, blockUiPanel_->evalDouble("loftHeightMm", partDoc_->expressions(), 55.0));
        const double sc = std::clamp(blockUiPanel_->evalDouble("topScaleRatio", partDoc_->expressions(), 0.55), 0.1, 3.0);

        std::vector<BrepBody> sections;
        std::vector<SafeTag> parentSkTags;
        const auto pickedRefs = blockUiPanel_->collectorRefs("loftRefs");
        for (const auto& r : pickedRefs) {
            if (const auto* b = resolvePartBodyForRef(*partDoc_, r)) {
                if (r.kind == SubshapeKind::Face) {
                    const int fIdx = b->brep.resolveFaceRef(r);
                    if (fIdx >= 1) sections.push_back(BrepBody(b->brep.faceAt(fIdx)));
                } else if (r.kind == SubshapeKind::Edge) {
                    const int eIdx = b->brep.resolveEdgeRef(r);
                    if (eIdx >= 1) sections.push_back(BrepBody(b->brep.edgeAt(eIdx)));
                }
            }
        }
        if (sections.size() < 2) {
            for (const auto& f : partDoc_->features()) {
                if (f.kind == FeatureKind::Sketch && f.ownedSketch) {
                    auto w = SketchSolverAndTools::buildProfileFaceOrWire(*f.ownedSketch, false);
                    if (w.ok()) {
                        sections.push_back(*w.value);
                        parentSkTags.push_back(f.tag);
                    }
                }
            }
        }
        if (sections.size() < 2) {
            sections.clear();
            parentSkTags.clear();
            auto s1 = ModelingOps::makePlanarProfileFace(
                CoordinateSystem::worldXY(), {{{-35, -24}, {35, -24}, {35, 24}, {-35, 24}}});
            CoordinateSystem topPl = CoordinateSystem::worldXY();
            topPl.origin.z = h;
            auto s2 = ModelingOps::makePlanarProfileFace(
                topPl, {{{-35 * sc, -24 * sc}, {35 * sc, -24 * sc}, {35 * sc, 24 * sc}, {-35 * sc, 24 * sc}}});
            if (s1.ok()) sections.push_back(*s1.value);
            if (s2.ok()) sections.push_back(*s2.value);
        }

        auto res = ModelingOps::loftSections(sections, mkSolid, ruled);
        if (res.ok() && outRecord) {
            if (parentSkTags.size() >= 2) {
                rec.parentTags = parentSkTags;
                rec.paramsJson = json{{"makeSolid", mkSolid}, {"ruled", ruled}}.dump();
            } else {
                rec.kind = FeatureKind::ImportedBody;
                rec.importedSourceBody = *res.value;
            }
            *outRecord = rec;
        }
        return res;
    }

    // 8. Edge Blend
    if (cid == "UG_MODELING_BLENDS_EDGE") {
        if (!targetBrep) return Result<BrepBody>::failure(ErrorCode::NoWorkPart, "请先创建实体再倒圆角");
        rec.kind = FeatureKind::EdgeBlend;
        rec.name = QString("边倒圆 (%1)").arg(partDoc_->features().size()).toStdString();
        rec.topoRefs = blockUiPanel_->collectorRefs("edges");
        const double r1 = blockUiPanel_->evalDouble("radiusStartMm", partDoc_->expressions(), 4.0);
        const double r2 = blockUiPanel_->evalDouble("radiusEndMm", partDoc_->expressions(), r1);
        std::vector<EdgeBlendItem> items;
        for (const auto& r : rec.topoRefs) {
            const int eIdx = targetBrep->resolveEdgeRef(r);
            if (eIdx >= 1) items.push_back({eIdx, r1, r2});
        }
        if (items.empty() && targetBrep->edgeCount() >= 1) {
            items.push_back({1, r1, r2});
            rec.topoRefs = {targetBrep->makeEdgeRef(1)};
        }
        rec.paramsJson = json{{"radiusStartMm", r1}, {"radiusEndMm", r2}}.dump();
        if (outRecord) *outRecord = rec;
        return ModelingOps::edgeBlend(*targetBrep, items);
    }

    // 9. Chamfer
    if (cid == "UG_MODELING_CHAMFER_FEATURE") {
        if (!targetBrep) return Result<BrepBody>::failure(ErrorCode::NoWorkPart, "没有目标实体");
        rec.kind = FeatureKind::Chamfer;
        rec.name = QString("倒斜角 (%1)").arg(partDoc_->features().size()).toStdString();
        rec.topoRefs = blockUiPanel_->collectorRefs("edges");
        ChamferParams cp;
        cp.mode = static_cast<ChamferMode>(blockUiPanel_->enumIndex("mode"));
        cp.distance1Mm = blockUiPanel_->evalDouble("distance1Mm", partDoc_->expressions(), 2.0);
        cp.distance2Mm = blockUiPanel_->evalDouble("distance2Mm", partDoc_->expressions(), 2.0);
        cp.angleDeg = blockUiPanel_->evalDouble("angleDeg", partDoc_->expressions(), 45.0);
        for (const auto& r : rec.topoRefs) {
            const int eIdx = targetBrep->resolveEdgeRef(r);
            if (eIdx >= 1) cp.edgeIndices.push_back(eIdx);
        }
        if (cp.edgeIndices.empty() && targetBrep->edgeCount() >= 1) {
            cp.edgeIndices.push_back(1);
            rec.topoRefs = {targetBrep->makeEdgeRef(1)};
        }
        rec.paramsJson = json{
            {"mode", static_cast<int>(cp.mode)},
            {"distance1Mm", cp.distance1Mm},
            {"distance2Mm", cp.distance2Mm},
            {"angleDeg", cp.angleDeg},
        }.dump();
        if (outRecord) *outRecord = rec;
        return ModelingOps::chamferEdges(*targetBrep, cp);
    }

    // 11. Draft
    if (cid == "UG_MODELING_DRAFT_FEATURE") {
        if (!targetBrep) return Result<BrepBody>::failure(ErrorCode::NoWorkPart, "没有目标实体");
        rec.kind = FeatureKind::Draft;
        rec.name = QString("拔模 (%1)").arg(partDoc_->features().size()).toStdString();
        rec.topoRefs = blockUiPanel_->collectorRefs("draftFaces");

        DraftFaceParams dp;
        const int pp = blockUiPanel_->enumIndex("pullPreset");
        switch (pp) {
        case 0: dp.pullDirection = {0, 0, 1}; break;
        case 1: dp.pullDirection = {0, 0, -1}; break;
        case 2: dp.pullDirection = {1, 0, 0}; break;
        case 3: dp.pullDirection = {-1, 0, 0}; break;
        case 4: dp.pullDirection = {0, 1, 0}; break;
        case 5: dp.pullDirection = {0, -1, 0}; break;
        default: dp.pullDirection = activeVectorDir_.normalized(); break;
        }
        dp.angleDeg = blockUiPanel_->evalDouble("angleDeg", partDoc_->expressions(), 3.0);
        dp.neutralPlane = CoordinateSystem::worldXY();
        dp.neutralPlane.origin.z = targetBrep->boundingBox().minPt.z;

        const auto nRefs = blockUiPanel_->collectorRefs("neutralFace");
        if (!nRefs.empty()) {
            const int nf = targetBrep->resolveFaceRef(nRefs.front());
            if (nf >= 1) dp.neutralPlane = targetBrep->inspectFace(nf).localFrame;
        }

        for (const auto& r : rec.topoRefs) {
            const int fIdx = targetBrep->resolveFaceRef(r);
            if (fIdx >= 1) dp.faceIndices.push_back(fIdx);
        }
        if (dp.faceIndices.empty()) {
            for (int i = 1; i <= targetBrep->faceCount(); ++i) {
                const auto fi = targetBrep->inspectFace(i);
                if (fi.kind == AnalyticSurfaceKind::Plane &&
                    std::abs(fi.outwardNormal.dot(dp.pullDirection)) < 0.15) {
                    dp.faceIndices.push_back(i);
                    rec.topoRefs.push_back(targetBrep->makeFaceRef(i));
                    if (dp.faceIndices.size() >= 4) break;
                }
            }
        }
        rec.paramsJson = json{
            {"pullDirection", vec3Arr(dp.pullDirection)},
            {"neutralPlane", csysJson(dp.neutralPlane)},
            {"angleDeg", dp.angleDeg},
        }.dump();
        if (outRecord) *outRecord = rec;
        return ModelingOps::draftFaces(*targetBrep, dp);
    }

    // 12. Rib
    if (cid == "UG_MODELING_RIB_FEATURE") {
        if (!targetBrep) return Result<BrepBody>::failure(ErrorCode::NoWorkPart, "没有目标实体");
        rec.kind = FeatureKind::Rib;
        rec.name = QString("加强筋 (%1)").arg(partDoc_->features().size()).toStdString();
        const double thk = blockUiPanel_->evalDouble("thicknessMm", partDoc_->expressions(), 4.0);
        const double dep = blockUiPanel_->evalDouble("depthMm", partDoc_->expressions(), 24.0);

        CoordinateSystem plane = CoordinateSystem::worldZX();
        std::vector<Vec2> spineUV;
        const int skChoice = blockUiPanel_->enumIndex("sketchIdx") - 1;
        std::vector<const FeatureRecord*> skFeats;
        for (const auto& f : partDoc_->features()) {
            if (f.kind == FeatureKind::Sketch && f.ownedSketch) skFeats.push_back(&f);
        }
        if (skChoice >= 0 && skChoice < static_cast<int>(skFeats.size())) {
            const Sketch& sk = *skFeats[static_cast<std::size_t>(skChoice)]->ownedSketch;
            if (!sk.curves().empty() && sk.points().size() >= 2) {
                plane = sk.plane();
                for (const auto& pt : sk.points()) {
                    if (!pt.construction) spineUV.push_back(pt.pos);
                }
            }
        }
        if (spineUV.size() < 2) {
            const auto bb = targetBrep->boundingBox();
            plane = CoordinateSystem::worldZX();
            plane.origin = {0.0, bb.center().y, bb.minPt.z + 12.0};
            spineUV = {{0.0, 28.0}, {bb.maxPt.x - 10.0, 0.0}};
        }

        json uvArr = json::array();
        for (const auto& uv : spineUV) uvArr.push_back(vec2Arr(uv));
        rec.paramsJson = json{
            {"plane", csysJson(plane)},
            {"spineUV", uvArr},
            {"thicknessMm", thk},
            {"depthMm", dep},
        }.dump();
        if (outRecord) *outRecord = rec;
        return ModelingOps::makeRib(*targetBrep, plane, spineUV, thk, dep);
    }

    // 13. Primitives: Block, Cylinder, Cone, Sphere
    if (cid == "UG_MODELING_BLOCK_FEATURE") {
        rec.kind = FeatureKind::Block;
        rec.name = QString("长方体 (%1)").arg(partDoc_->features().size()).toStdString();
        const double cx = blockUiPanel_->evalDouble("cx", partDoc_->expressions(), -50.0);
        const double cy = blockUiPanel_->evalDouble("cy", partDoc_->expressions(), -35.0);
        const double cz = blockUiPanel_->evalDouble("cz", partDoc_->expressions(), 0.0);
        const double dx = blockUiPanel_->evalDouble("dx", partDoc_->expressions(), 100.0);
        const double dy = blockUiPanel_->evalDouble("dy", partDoc_->expressions(), 70.0);
        const double dz = blockUiPanel_->evalDouble("dz", partDoc_->expressions(), 45.0);
        const int bm = blockUiPanel_->enumIndex("booleanMode");
        rec.paramsJson = json{{"corner", {cx, cy, cz}}, {"dx", dx}, {"dy", dy}, {"dz", dz}, {"booleanMode", bm}}.dump();
        if (outRecord) *outRecord = rec;
        return ModelingOps::makeBlock({cx, cy, cz}, dx, dy, dz);
    }

    if (cid == "UG_MODELING_CYLINDER_FEATURE") {
        rec.kind = FeatureKind::Cylinder;
        rec.name = QString("圆柱 (%1)").arg(partDoc_->features().size()).toStdString();
        const double d = blockUiPanel_->evalDouble("diameter", partDoc_->expressions(), 50.0);
        const double h = blockUiPanel_->evalDouble("height", partDoc_->expressions(), 60.0);
        const int bm = blockUiPanel_->enumIndex("booleanMode");
        rec.paramsJson = json{{"diameter", d}, {"height", h}, {"booleanMode", bm}}.dump();
        if (outRecord) *outRecord = rec;
        return ModelingOps::makeCylinder(CoordinateSystem::worldXY(), d, h);
    }

    if (cid == "UG_MODELING_CONE_FEATURE") {
        rec.kind = FeatureKind::Cone;
        rec.name = QString("圆锥 (%1)").arg(partDoc_->features().size()).toStdString();
        const double d1 = blockUiPanel_->evalDouble("baseDiameter", partDoc_->expressions(), 54.0);
        const double d2 = blockUiPanel_->evalDouble("topDiameter", partDoc_->expressions(), 18.0);
        const double h = blockUiPanel_->evalDouble("height", partDoc_->expressions(), 55.0);
        rec.paramsJson = json{{"baseDiameter", d1}, {"topDiameter", d2}, {"height", h}}.dump();
        if (outRecord) *outRecord = rec;
        return ModelingOps::makeCone(CoordinateSystem::worldXY(), d1, d2, h);
    }

    if (cid == "UG_MODELING_SPHERE_FEATURE") {
        rec.kind = FeatureKind::Sphere;
        rec.name = QString("球体 (%1)").arg(partDoc_->features().size()).toStdString();
        const Vec3 c{
            blockUiPanel_->evalDouble("cx", partDoc_->expressions(), 0.0),
            blockUiPanel_->evalDouble("cy", partDoc_->expressions(), 0.0),
            blockUiPanel_->evalDouble("cz", partDoc_->expressions(), 25.0),
        };
        const double dia = blockUiPanel_->evalDouble("diameter", partDoc_->expressions(), 50.0);
        rec.paramsJson = json{{"center", vec3Arr(c)}, {"diameter", dia}}.dump();
        if (outRecord) *outRecord = rec;
        return ModelingOps::makeSphere(c, dia);
    }

    // 14. Multi-Body Boolean (Unite / Subtract / Intersect) & Split Body
    if (cid == "UG_MODELING_UNITE" ||
        cid == "UG_MODELING_SUBTRACT" ||
        cid == "UG_MODELING_INTERSECT") {
        rec.kind = FeatureKind::Boolean;
        const int modeIdx = blockUiPanel_->enumIndex("boolOpMode") + 1;
        const auto mode = static_cast<BooleanMode>(std::clamp(modeIdx, 1, 3));
        const bool keepTool = blockUiPanel_->boolValue("keepToolBody");
        rec.name = QString("布尔运算 (%1)").arg(partDoc_->features().size()).toStdString();

        const auto tRefs = blockUiPanel_->collectorRefs("targetBody");
        const auto uRefs = blockUiPanel_->collectorRefs("toolBody");
        const SceneBodyObject* bodyA = !tRefs.empty() ? resolvePartBodyForRef(*partDoc_, tRefs.front()) : nullptr;
        const SceneBodyObject* bodyB = !uRefs.empty() ? resolvePartBodyForRef(*partDoc_, uRefs.front()) : nullptr;

        if (!bodyA && !partDoc_->activeBodies().empty()) bodyA = &partDoc_->activeBodies()[0];
        if (!bodyB && partDoc_->activeBodies().size() >= 2) {
            for (const auto& b : partDoc_->activeBodies()) {
                if (bodyA && b.bodyTag != bodyA->bodyTag) { bodyB = &b; break; }
            }
        }
        if (!bodyA || !bodyB || bodyA->bodyTag == bodyB->bodyTag) {
            return Result<BrepBody>::failure(
                ErrorCode::InvalidInput,
                "请在视口或左侧【实体】目录分别选择【目标体(橙色)】与另一个独立的【工具体(竹青色)】");
        }

        rec.paramsJson = json{
            {"mode", static_cast<int>(mode)},
            {"booleanMode", static_cast<int>(mode)},
            {"targetBodyTag", bodyA->bodyTag},
            {"toolBodyTag", bodyB->bodyTag},
            {"keepToolBody", keepTool},
        }.dump();
        if (outRecord) *outRecord = rec;
        return ModelingOps::booleanOp(bodyA->brep, bodyB->brep, mode);
    }

    if (cid == "UG_MODELING_SPLIT_FEATURE") {
        if (!targetBrep) return Result<BrepBody>::failure(ErrorCode::NoWorkPart, "没有可拆分的实体");
        rec.kind = FeatureKind::SplitBody;
        rec.name = QString("拆分体 (%1)").arg(partDoc_->features().size()).toStdString();

        const auto bRefs = blockUiPanel_->collectorRefs("targetBody");
        const SceneBodyObject* hostObj = !bRefs.empty() ? resolvePartBodyForRef(*partDoc_, bRefs.front()) : targetObj;
        const BrepBody& hostBrep = hostObj ? hostObj->brep : *targetBrep;

        CoordinateSystem splitPlane = CoordinateSystem::worldZX();
        const int preset = blockUiPanel_->enumIndex("planePreset");
        const double off = blockUiPanel_->evalDouble("offsetMm", partDoc_->expressions(), 0.0);
        if (preset == 1) splitPlane = CoordinateSystem::worldYZ();
        else if (preset == 2) splitPlane = CoordinateSystem::worldXY();
        splitPlane.origin = splitPlane.origin + splitPlane.zAxis * off;

        const auto fRefs = blockUiPanel_->collectorRefs("splitFace");
        if (!fRefs.empty()) {
            const int fIdx = hostBrep.resolveFaceRef(fRefs.front());
            if (fIdx >= 1) {
                splitPlane = hostBrep.inspectFace(fIdx).localFrame;
                splitPlane.origin = splitPlane.origin + splitPlane.zAxis * off;
            }
        }

        rec.paramsJson = json{
            {"targetBodyTag", hostObj ? hostObj->bodyTag : kNullTag},
            {"splitPlane", csysJson(splitPlane)},
        }.dump();
        if (outRecord) *outRecord = rec;
        auto pieces = ModelingOps::splitBodyByPlane(hostBrep, splitPlane);
        if (!pieces.ok() || pieces.value->empty()) {
            return Result<BrepBody>::failure(ErrorCode::BooleanFailed, "当前分割平面未穿过实体内部");
        }
        return Result<BrepBody>::success(pieces.value->front());
    }

    // 16. Datums (Datum Plane: Offset / Angle / Bisector / 3-Points, Datum Axis, Datum CSYS)
    if (cid == "UG_DATUM_PLANE") {
        rec.kind = FeatureKind::DatumPlane;
        rec.name = QString("基准平面 (%1)").arg(partDoc_->features().size()).toStdString();
        const int dMode = blockUiPanel_->enumIndex("datumMode");
        const int preset = blockUiPanel_->enumIndex("basePlanePreset");
        const double off = blockUiPanel_->evalDouble("offsetMm", partDoc_->expressions(), 40.0);
        const double angDeg = blockUiPanel_->evalDouble("angleDeg", partDoc_->expressions(), 45.0);

        CoordinateSystem csys = (preset == 1) ? CoordinateSystem::worldYZ()
            : ((preset == 2) ? CoordinateSystem::worldZX() : CoordinateSystem::worldXY());

        const auto refsA = blockUiPanel_->collectorRefs("faceA");
        const auto refsB = blockUiPanel_->collectorRefs("faceB");
        const auto ptsRefs = blockUiPanel_->collectorRefs("pts3");

        if (dMode == 2 && !refsA.empty() && !refsB.empty() && targetBrep) {
            // Bisector of 2 planar faces!
            const int fA = targetBrep->resolveFaceRef(refsA.front());
            const int fB = targetBrep->resolveFaceRef(refsB.front());
            if (fA >= 1 && fB >= 1) {
                const auto fiA = targetBrep->inspectFace(fA);
                const auto fiB = targetBrep->inspectFace(fB);
                Vec3 nSum = fiA.outwardNormal.normalized() + fiB.outwardNormal.normalized();
                if (nSum.lengthSq() < 1e-6) nSum = fiA.outwardNormal.normalized();
                csys = makeOrthonormalCsysFromOriginAndZ((fiA.centroid + fiB.centroid) * 0.5, nSum);
                rec.topoRefs = {refsA.front(), refsB.front()};
            }
        } else if (dMode == 3 && ptsRefs.size() >= 3) {
            // 3 Points Plane!
            const Vec3 p1 = ptsRefs[0].hasExactPickPoint ? ptsRefs[0].exactPickPoint : ptsRefs[0].centroid;
            const Vec3 p2 = ptsRefs[1].hasExactPickPoint ? ptsRefs[1].exactPickPoint : ptsRefs[1].centroid;
            const Vec3 p3 = ptsRefs[2].hasExactPickPoint ? ptsRefs[2].exactPickPoint : ptsRefs[2].centroid;
            const Vec3 n = (p2 - p1).cross(p3 - p1);
            if (n.lengthSq() > 1e-8) {
                csys = makeOrthonormalCsysFromOriginAndZ((p1 + p2 + p3) / 3.0, n, p2 - p1);
                rec.topoRefs = ptsRefs;
            }
        } else {
            if (!refsA.empty() && targetBrep) {
                const int fA = targetBrep->resolveFaceRef(refsA.front());
                if (fA >= 1) {
                    csys = targetBrep->inspectFace(fA).localFrame;
                    rec.topoRefs = {refsA.front()};
                }
            }
            if (dMode == 1) {
                const double rad = angDeg * std::numbers::pi / 180.0;
                const RigidTransform rotXf = RigidTransform::axisAngle(csys.origin, csys.xAxis, rad);
                csys.yAxis = rotXf.applyVector(csys.yAxis).normalized();
                csys.zAxis = rotXf.applyVector(csys.zAxis).normalized();
            } else {
                csys.origin = csys.origin + csys.zAxis * off;
            }
        }

        json pj = csysJson(csys);
        pj["subType"] = (dMode == 2) ? "bisector" : ((dMode == 3) ? "threePoints" : ((dMode == 1) ? "angle" : "offset"));
        pj["angleDeg"] = angDeg;
        rec.paramsJson = pj.dump();
        if (outRecord) *outRecord = rec;
        return ModelingOps::makePlanarProfileFace(csys, {{{-45, -45}, {45, -45}, {45, 45}, {-45, 45}}});
    }

    if (cid == "UG_DATUM_AXIS") {
        rec.kind = FeatureKind::DatumAxis;
        rec.name = QString("基准轴 (%1)").arg(partDoc_->features().size()).toStdString();
        Vec3 origin{0.0, 0.0, 0.0};
        const int axPreset = blockUiPanel_->enumIndex("axisPreset");
        Vec3 dir = (axPreset == 1) ? Vec3{1, 0, 0}
            : ((axPreset == 2) ? Vec3{0, 1, 0}
            : ((axPreset == 3) ? activeVectorDir_.normalized() : Vec3{0, 0, 1}));

        const auto r1 = blockUiPanel_->collectorRefs("ref1");
        const auto r2 = blockUiPanel_->collectorRefs("ref2");
        if (!r1.empty()) {
            rec.topoRefs = r1;
            if (!r2.empty()) rec.topoRefs.push_back(r2.front());
            for (const auto& r : rec.topoRefs) addParent(rec, r.bodyFeatureTag);
            const auto axis = datumAxisFromRefs(*partDoc_, rec.topoRefs);
            if (!axis.valid) return Result<BrepBody>::failure(ErrorCode::InvalidInput,
                r1.front().isDirectionPoint() ? "已选参考起点，请继续选择第 2 个点以建立方向向量" :
                                               "请选择有效方向或两个相交平面");
            origin = axis.anchorWorld;
            dir = axis.unitDir;
        }
        const CoordinateSystem csys = makeOrthonormalCsysFromOriginAndZ(origin, dir);
        rec.paramsJson = csysJson(csys).dump();
        if (outRecord) *outRecord = rec;
        return CurveSurfaceOps::makeLine3D(origin - dir * 50.0, origin + dir * 50.0);
    }

    if (cid == "UG_DATUM_CSYS") {
        rec.kind = FeatureKind::DatumCsys;
        rec.name = QString("基准坐标系 (%1)").arg(partDoc_->features().size()).toStdString();
        const CoordinateSystem csys = solveDatumCsysFromPanel(
            blockUiPanel_, winState(this), *partDoc_, assyDoc_.get(), currentWorkbench_);
        rec.paramsJson = json{{"csys", csysJson(csys)}}.dump();
        if (outRecord) *outRecord = rec;
        return ModelingOps::makePlanarProfileFace(csys, {{{0, 0}, {30, 0}, {30, 30}, {0, 30}}});
    }

    // 17. Synchronous Modeling (ADM)
    if (cid == "UG_ADM_DELETE_FACE") {
        if (!targetBrep) return Result<BrepBody>::failure(ErrorCode::NoWorkPart, "没有目标实体");
        rec.kind = FeatureKind::SyncDeleteFace;
        rec.name = QString("删除面愈合 (%1)").arg(partDoc_->features().size()).toStdString();
        rec.topoRefs = blockUiPanel_->collectorRefs("faces");
        std::vector<int> faces;
        for (const auto& r : rec.topoRefs) {
            const int fIdx = targetBrep->resolveFaceRef(r);
            if (fIdx >= 1) faces.push_back(fIdx);
        }
        if (faces.empty()) {
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "请在视口点选要删除愈合的圆角面或孔内壁");
        }
        if (outRecord) *outRecord = rec;
        return SyncModelingOps::deleteFacesAndHeal(*targetBrep, faces);
    }

    if (cid == "UG_ADM_PULL_FACE") {
        if (!targetBrep) return Result<BrepBody>::failure(ErrorCode::NoWorkPart, "没有目标实体");
        rec.kind = FeatureKind::SyncPullFace;
        rec.name = QString("拉出面 (%1)").arg(partDoc_->features().size()).toStdString();
        rec.topoRefs = blockUiPanel_->collectorRefs("faces");
        const double dist = blockUiPanel_->evalDouble("offsetDistanceMm", partDoc_->expressions(), 8.0);
        std::vector<int> faces;
        for (const auto& r : rec.topoRefs) {
            const int fIdx = targetBrep->resolveFaceRef(r);
            if (fIdx >= 1) faces.push_back(fIdx);
        }
        if (faces.empty() && targetBrep->faceCount() >= 1) {
            faces.push_back(1);
            rec.topoRefs = {targetBrep->makeFaceRef(1)};
        }
        rec.paramsJson = json{{"offsetDistanceMm", dist}}.dump();
        if (outRecord) *outRecord = rec;
        return SyncModelingOps::pullOrOffsetFaces(*targetBrep, faces, dist);
    }


    if (cid == "UG_ADM_RESIZE_FACE") {
        if (!targetBrep) return Result<BrepBody>::failure(ErrorCode::NoWorkPart, "没有目标实体");
        rec.kind = FeatureKind::SyncResizeCylinder;
        rec.name = QString("调整孔/柱面直径 (%1)").arg(partDoc_->features().size()).toStdString();
        rec.topoRefs = blockUiPanel_->collectorRefs("faces");
        const double newDia = blockUiPanel_->evalDouble("newDiameterMm", partDoc_->expressions(), 16.0);
        if (rec.topoRefs.empty()) {
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "请点选一个圆柱外圆面或圆孔内壁");
        }
        const int fIdx = targetBrep->resolveFaceRef(rec.topoRefs.front());
        rec.paramsJson = json{{"newDiameterMm", newDia}, {"faceIndex", fIdx}}.dump();
        if (outRecord) *outRecord = rec;
        return SyncModelingOps::resizeCylindricalFace(*targetBrep, fIdx, newDia);
    }

    if (cid == "UG_ADM_RESIZE_BLEND") {
        if (!targetBrep) return Result<BrepBody>::failure(ErrorCode::NoWorkPart, "没有目标实体");
        rec.kind = FeatureKind::SyncResizeBlend;
        rec.name = QString("调整圆角大小 (%1)").arg(partDoc_->features().size()).toStdString();
        rec.topoRefs = blockUiPanel_->collectorRefs("faces");
        const double newR = blockUiPanel_->evalDouble("newRadiusMm", partDoc_->expressions(), 6.0);
        if (rec.topoRefs.empty()) {
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "请点选模型上的圆角过渡面以重设半径");
        }
        const int fIdx = targetBrep->resolveFaceRef(rec.topoRefs.front());
        rec.paramsJson = json{{"newRadiusMm", newR}, {"faceIndex", fIdx}}.dump();
        if (outRecord) *outRecord = rec;
        return SyncModelingOps::resizeBlendFace(*targetBrep, fIdx, newR);
    }

    // 18. 3D Curves & Surfaces
    if (cid == "UG_CURVE_HELIX") {
        rec.kind = FeatureKind::Curve3D;
        rec.name = QString("3D 螺旋线 (%1)").arg(partDoc_->features().size()).toStdString();
        const double r1 = blockUiPanel_->evalDouble("radiusStartMm", partDoc_->expressions(), 24.0);
        const double r2 = blockUiPanel_->evalDouble("radiusEndMm", partDoc_->expressions(), 24.0);
        const double pitch = blockUiPanel_->evalDouble("pitchMm", partDoc_->expressions(), 10.0);
        const double turns = blockUiPanel_->evalDouble("turns", partDoc_->expressions(), 5.0);
        const bool rh = blockUiPanel_->boolValue("rightHanded");
        rec.paramsJson = json{
            {"subType", "helix"},
            {"radiusStartMm", r1},
            {"radiusEndMm", r2},
            {"pitchMm", pitch},
            {"turns", turns},
            {"rightHanded", rh},
        }.dump();
        if (outRecord) *outRecord = rec;
        auto hRes = CurveSurfaceOps::makeHelix(CoordinateSystem::worldXY(), r1, r2, pitch, turns, rh);
        if (hRes.ok() && blockUiPanel_->boolValue("autoCreateTube")) {
            const double wd = std::max(0.5, blockUiPanel_->evalDouble("springWireDiaMm", partDoc_->expressions(), 4.5));
            auto tRes = ModelingOps::makeTube(*hRes.value, wd, 0.0);
            if (tRes.ok()) return tRes;
        }
        return hRes;
    }

    if (cid == "UG_CURVE_STUDIO_SPLINE") {
        rec.kind = FeatureKind::Curve3D;
        rec.name = QString("3D 艺术样条 (%1)").arg(partDoc_->features().size()).toStdString();
        std::vector<Vec3> pts;
        for (const auto& r : blockUiPanel_->collectorRefs("pts")) {
            pts.push_back(r.hasExactPickPoint ? r.exactPickPoint : r.centroid);
        }
        if (pts.size() < 2) {
            const double sx = blockUiPanel_->evalDouble("spanX", partDoc_->expressions(), 90.0) * 0.5;
            const double ay = blockUiPanel_->evalDouble("archY", partDoc_->expressions(), 25.0);
            const double az = blockUiPanel_->evalDouble("archZ", partDoc_->expressions(), 32.0);
            pts = {{-sx, -ay * 0.5, 0.0}, {-sx * 0.3, ay, az * 0.85}, {sx * 0.3, -ay * 0.4, az}, {sx, ay * 0.5, 5.0}};
        }
        const bool closed = blockUiPanel_->boolValue("closed");
        json ptsArr = json::array();
        for (const auto& p : pts) ptsArr.push_back(vec3Arr(p));
        rec.paramsJson = json{{"subType", "spline"}, {"points", ptsArr}, {"closed", closed}}.dump();
        if (outRecord) *outRecord = rec;
        return CurveSurfaceOps::makeStudioSplineThroughPoints(pts, closed);
    }

    if (cid == "UG_CURVE_BRIDGE") {
        const auto r1 = blockUiPanel_->collectorRefs("edge1");
        const auto r2 = blockUiPanel_->collectorRefs("edge2");
        BrepBody cA, cB;
        if (!r1.empty()) {
            if (const auto* b = resolvePartBodyForRef(*partDoc_, r1.front())) {
                const int e = b->brep.resolveEdgeRef(r1.front());
                if (e >= 1) cA = BrepBody(b->brep.edgeAt(e));
            }
        }
        if (!r2.empty()) {
            if (const auto* b = resolvePartBodyForRef(*partDoc_, r2.front())) {
                const int e = b->brep.resolveEdgeRef(r2.front());
                if (e >= 1) cB = BrepBody(b->brep.edgeAt(e));
            }
        }
        if (cA.isNull() || cB.isNull()) {
            auto l1 = CurveSurfaceOps::makeLine3D({-60, -20, 0}, {-20, -20, 15});
            auto l2 = CurveSurfaceOps::makeLine3D({20, 20, 25}, {60, 20, 10});
            if (l1.ok()) cA = *l1.value;
            if (l2.ok()) cB = *l2.value;
        }
        const bool endA = blockUiPanel_->boolValue("atEndA");
        const bool startB = blockUiPanel_->boolValue("atStartB");
        const double scale = std::max(0.1, blockUiPanel_->evalDouble("tangentScale", partDoc_->expressions(), 1.0));
        auto res = CurveSurfaceOps::makeBridgeCurve(cA, endA, cB, startB, scale);
        if (res.ok() && outRecord) {
            rec.kind = FeatureKind::ImportedBody;
            rec.name = QString("桥接曲线 (%1)").arg(partDoc_->features().size()).toStdString();
            rec.importedSourceBody = *res.value;
            *outRecord = rec;
        }
        return res;
    }

    if (cid == "UG_CURVE_INTERSECT") {
        const auto r1 = blockUiPanel_->collectorRefs("obj1");
        const auto r2 = blockUiPanel_->collectorRefs("obj2");
        BrepBody sA, sB;
        if (!r1.empty()) {
            if (const auto* b = resolvePartBodyForRef(*partDoc_, r1.front())) {
                const int f = b->brep.resolveFaceRef(r1.front());
                sA = (f >= 1) ? BrepBody(b->brep.faceAt(f)) : b->brep;
            }
        } else if (targetBrep) {
            sA = *targetBrep;
        }
        if (!r2.empty()) {
            if (const auto* b = resolvePartBodyForRef(*partDoc_, r2.front())) {
                const int f = b->brep.resolveFaceRef(r2.front());
                sB = (f >= 1) ? BrepBody(b->brep.faceAt(f)) : b->brep;
            }
        }
        if (sB.isNull()) {
            CoordinateSystem pl = CoordinateSystem::worldXY();
            pl.origin.z = blockUiPanel_->evalDouble("planeZMm", partDoc_->expressions(), 18.0);
            auto aux = ModelingOps::makePlanarProfileFace(pl, {{{-120, -120}, {120, -120}, {120, 120}, {-120, 120}}});
            if (aux.ok()) sB = *aux.value;
        }
        if (sA.isNull()) return Result<BrepBody>::failure(ErrorCode::NoWorkPart, "请先创建或点选目标曲面/实体");
        auto res = CurveSurfaceOps::intersectionCurve(sA, sB);
        if (res.ok() && outRecord) {
            rec.kind = FeatureKind::ImportedBody;
            rec.name = QString("相交曲线 (%1)").arg(partDoc_->features().size()).toStdString();
            rec.importedSourceBody = *res.value;
            *outRecord = rec;
        }
        return res;
    }

    if (cid == "UG_SURF_RULED") {
        const auto r1 = blockUiPanel_->collectorRefs("edge1");
        const auto r2 = blockUiPanel_->collectorRefs("edge2");
        BrepBody w1, w2;
        if (!r1.empty()) {
            if (const auto* b = resolvePartBodyForRef(*partDoc_, r1.front())) {
                const int e = b->brep.resolveEdgeRef(r1.front());
                if (e >= 1) w1 = BrepBody(b->brep.edgeAt(e));
            }
        }
        if (!r2.empty()) {
            if (const auto* b = resolvePartBodyForRef(*partDoc_, r2.front())) {
                const int e = b->brep.resolveEdgeRef(r2.front());
                if (e >= 1) w2 = BrepBody(b->brep.edgeAt(e));
            }
        }
        if (w1.isNull() || w2.isNull()) {
            const double span = blockUiPanel_->evalDouble("spanLengthMm", partDoc_->expressions(), 80.0) * 0.5;
            const double tw = blockUiPanel_->evalDouble("twistHeightMm", partDoc_->expressions(), 26.0);
            auto c1 = CurveSurfaceOps::makeStudioSplineThroughPoints({{-span, -28, 0}, {0, -28, tw * 0.5}, {span, -28, 0}});
            auto c2 = CurveSurfaceOps::makeStudioSplineThroughPoints({{-span, 28, tw * 0.4}, {0, 28, tw}, {span, 28, 0}});
            if (c1.ok()) w1 = *c1.value;
            if (c2.ok()) w2 = *c2.value;
        }
        auto res = CurveSurfaceOps::makeRuledSurface(w1, w2);
        if (res.ok() && outRecord) {
            rec.kind = FeatureKind::ImportedBody;
            rec.name = QString("直纹曲面 (%1)").arg(partDoc_->features().size()).toStdString();
            rec.importedSourceBody = *res.value;
            *outRecord = rec;
        }
        return res;
    }

    if (cid == "UG_SURF_THROUGH_CURVES") {
        std::vector<BrepBody> wires;
        for (const auto& r : blockUiPanel_->collectorRefs("edges")) {
            if (const auto* b = resolvePartBodyForRef(*partDoc_, r)) {
                const int e = b->brep.resolveEdgeRef(r);
                if (e >= 1) wires.push_back(BrepBody(b->brep.edgeAt(e)));
            }
        }
        if (wires.size() < 2) {
            wires.clear();
            const double h = blockUiPanel_->evalDouble("crownHeightMm", partDoc_->expressions(), 36.0);
            auto c1 = CurveSurfaceOps::makeStudioSplineThroughPoints({{-50, -30, 0}, {0, -35, h * 0.5}, {50, -30, 0}});
            auto c2 = CurveSurfaceOps::makeStudioSplineThroughPoints({{-50, 0, h * 0.33}, {0, 0, h}, {50, 0, h * 0.33}});
            auto c3 = CurveSurfaceOps::makeStudioSplineThroughPoints({{-50, 30, 0}, {0, 35, h * 0.45}, {50, 30, 0}});
            if (c1.ok() && c2.ok() && c3.ok()) wires = {*c1.value, *c2.value, *c3.value};
        }
        const bool sm = blockUiPanel_->boolValue("smooth");
        auto res = CurveSurfaceOps::makeThroughCurvesSurface(wires, sm);
        if (res.ok() && outRecord) {
            rec.kind = FeatureKind::ImportedBody;
            rec.name = QString("通过曲线组曲面 (%1)").arg(partDoc_->features().size()).toStdString();
            rec.importedSourceBody = *res.value;
            *outRecord = rec;
        }
        return res;
    }

    if (cid == "UG_SURF_FILL_NSIDED") {
        std::vector<BrepBody> bounds;
        for (const auto& r : blockUiPanel_->collectorRefs("boundaryEdges")) {
            if (const auto* b = resolvePartBodyForRef(*partDoc_, r)) {
                const int e = b->brep.resolveEdgeRef(r);
                if (e >= 1) bounds.push_back(BrepBody(b->brep.edgeAt(e)));
            }
        }
        if (bounds.size() < 2) {
            bounds.clear();
            const double R = blockUiPanel_->evalDouble("patchRadiusMm", partDoc_->expressions(), 42.0);
            const double W = blockUiPanel_->evalDouble("warpHeightMm", partDoc_->expressions(), 14.0);
            auto e1 = CurveSurfaceOps::makeArc3Points({-R, -R, 0}, {0, -R, W}, {R, -R, 0});
            auto e2 = CurveSurfaceOps::makeArc3Points({R, -R, 0}, {R, 0, -W * 0.5}, {R, R, 0});
            auto e3 = CurveSurfaceOps::makeArc3Points({R, R, 0}, {0, R, W}, {-R, R, 0});
            auto e4 = CurveSurfaceOps::makeArc3Points({-R, R, 0}, {-R, 0, -W * 0.5}, {-R, -R, 0});
            if (e1.ok() && e2.ok() && e3.ok() && e4.ok()) bounds = {*e1.value, *e2.value, *e3.value, *e4.value};
        }
        auto res = CurveSurfaceOps::makeNSidedFillSurface(bounds);
        if (res.ok() && outRecord) {
            rec.kind = FeatureKind::ImportedBody;
            rec.name = QString("N边填充曲面 (%1)").arg(partDoc_->features().size()).toStdString();
            rec.importedSourceBody = *res.value;
            *outRecord = rec;
        }
        return res;
    }

    if (cid == "UG_SURF_OFFSET") {
        const double off = blockUiPanel_->evalDouble("offsetMm", partDoc_->expressions(), 6.0);
        BrepBody srcSheet;
        const auto refs = blockUiPanel_->collectorRefs("faceOrSheet");
        if (!refs.empty()) {
            if (const auto* b = resolvePartBodyForRef(*partDoc_, refs.front())) {
                const int fIdx = b->brep.resolveFaceRef(refs.front());
                if (fIdx >= 1) srcSheet = BrepBody(b->brep.faceAt(fIdx));
            }
        }
        if (srcSheet.isNull()) {
            for (const auto& b : partDoc_->activeBodies()) {
                if (b.isSheet) { srcSheet = b.brep; break; }
            }
        }
        if (srcSheet.isNull() && targetBrep && targetBrep->faceCount() >= 1) {
            srcSheet = BrepBody(targetBrep->faceAt(1));
        }
        if (srcSheet.isNull()) return Result<BrepBody>::failure(ErrorCode::NoWorkPart, "请点选要偏置的曲面或实体面");
        auto res = CurveSurfaceOps::offsetSurface(srcSheet, off);
        if (res.ok() && outRecord) {
            rec.kind = FeatureKind::ImportedBody;
            rec.name = QString("偏置曲面 (%1)").arg(partDoc_->features().size()).toStdString();
            rec.importedSourceBody = *res.value;
            *outRecord = rec;
        }
        return res;
    }


    if (cid == "UG_SURF_SEW") {
        rec.kind = FeatureKind::SewSheets;
        rec.name = QString("缝合片体 (%1)").arg(partDoc_->features().size()).toStdString();
        const double tol = blockUiPanel_->evalDouble("toleranceMm", partDoc_->expressions(), 0.05);
        rec.paramsJson = json{{"toleranceMm", tol}}.dump();
        std::vector<BrepBody> sheets;
        for (const auto& b : partDoc_->activeBodies()) {
            if (b.isSheet) sheets.push_back(b.brep);
        }
        if (sheets.empty() && targetBrep) sheets.push_back(*targetBrep);
        if (outRecord) *outRecord = rec;
        return CurveSurfaceOps::sewSheets(sheets, tol, true);
    }

    if (cid == "UG_SURF_THICKEN") {
        rec.kind = FeatureKind::ThickenSheet;
        rec.name = QString("加厚曲面 (%1)").arg(partDoc_->features().size()).toStdString();
        const double t1 = blockUiPanel_->evalDouble("thickness1Mm", partDoc_->expressions(), 2.5);
        const double t2 = blockUiPanel_->evalDouble("thickness2Mm", partDoc_->expressions(), 0.0);
        rec.paramsJson = json{{"thickness1Mm", t1}, {"thickness2Mm", t2}}.dump();
        const SceneBodyObject* shObj = nullptr;
        for (int i = static_cast<int>(partDoc_->activeBodies().size()) - 1; i >= 0; --i) {
            if (partDoc_->activeBodies()[static_cast<std::size_t>(i)].isSheet) {
                shObj = &partDoc_->activeBodies()[static_cast<std::size_t>(i)];
                break;
            }
        }
        if (!shObj && targetBrep && targetBrep->faceCount() >= 1) {
            if (outRecord) *outRecord = rec;
            return CurveSurfaceOps::thickenSheet(BrepBody(targetBrep->faceAt(1)), t1, t2);
        }
        if (!shObj) return Result<BrepBody>::failure(ErrorCode::NoWorkPart, "请先创建曲面片体再执行加厚");
        if (outRecord) *outRecord = rec;
        return CurveSurfaceOps::thickenSheet(shObj->brep, t1, t2);
    }

    // 19. Sheet Metal (SMD) Features
    if (cid == "UG_SMD_TAB") {
        rec.kind = FeatureKind::SheetMetalPart;
        rec.name = "钣金突出块基体";
        const double w = std::max(10.0, blockUiPanel_->evalDouble("tabWidthMm", partDoc_->expressions(), 120.0)) * 0.5;
        const double d = std::max(10.0, blockUiPanel_->evalDouble("tabDepthMm", partDoc_->expressions(), 80.0)) * 0.5;
        auto sm = std::make_shared<SheetMetalPartModel>();
        if (const auto* ef = partDoc_->findFeature(blockUiPanel_->editingFeatureTag()); ef && ef->ownedSheetMetal) {
            *sm = *ef->ownedSheetMetal;
        }
        sm->prefs.thicknessMm = std::max(0.2, blockUiPanel_->evalDouble("thicknessMm", partDoc_->expressions(), 1.5));
        sm->prefs.innerBendRadiusMm = std::max(0.2, blockUiPanel_->evalDouble("innerBendRadiusMm", partDoc_->expressions(), 1.5));
        sm->prefs.neutralKFactor = std::clamp(blockUiPanel_->evalDouble("neutralKFactor", partDoc_->expressions(), 0.44), 0.1, 0.9);
        if (sm->flanges.empty()) {
            sm->baseTabPolygonUV = {{-w, -d}, {w, -d}, {w, d}, {-w, d}};
        }
        rec.ownedSheetMetal = sm;
        if (outRecord) *outRecord = rec;
        return SheetMetalOps::buildSheetMetalBody(*sm);
    }

    if (cid == "UG_SMD_FLANGE" || cid == "UG_SMD_HEM") {
        const auto eRefs = blockUiPanel_->collectorRefs("edge");
        auto* smf = eRefs.empty() ? partDoc_->findFeature(sheetPanelFeatureTag_) :
                    activeSheetMetalFeature(*partDoc_, eRefs.front().sceneBodyTag);
        if (!smf || !smf->ownedSheetMetal) {
            return Result<BrepBody>::failure(ErrorCode::NoWorkPart, "未找到钣金基体特征");
        }
        SheetMetalPartModel tmp = *smf->ownedSheetMetal;
        const double len = std::max(3.0, blockUiPanel_->evalDouble("lengthMm", partDoc_->expressions(), 25.0));
        const double ang = blockUiPanel_->evalDouble("bendAngleDeg", partDoc_->expressions(), 90.0);
        const double wr = std::clamp(blockUiPanel_->evalDouble("widthRatio", partDoc_->expressions(), 1.0), 0.15, 1.0);
        const auto inset = static_cast<FlangeInsetMode>(blockUiPanel_->enumIndex("insetMode"));
        const bool hem = blockUiPanel_->boolValue("hasHem");
        const double hemLen = std::max(2.0, blockUiPanel_->evalDouble("hemLengthMm", partDoc_->expressions(), 6.0));

        if (!eRefs.empty()) {
            const auto* body = referencedBody(*partDoc_, eRefs.front());
            if (!body || eRefs.front().kind != SubshapeKind::Edge)
                return Result<BrepBody>::failure(ErrorCode::InvalidInput, "请选择钣金直边");
            auto added = SheetMetalOps::addFlangeOnPickedEdge(tmp, body->brep, body->brep.resolveEdgeRef(eRefs.front()),
                                                               len, ang, wr, inset, hem, hemLen);
            if (!added.ok()) return Result<BrepBody>::failure(added.code, added.message);
        } else if (tmp.baseTabPolygonUV.size() >= 3) {
            const int side = static_cast<int>(tmp.flanges.size()) % static_cast<int>(tmp.baseTabPolygonUV.size());
            FlangeSpec fl;
            fl.id = "flange_" + std::to_string(tmp.flanges.size() + 1);
            fl.edgeSideIndex = side;
            fl.edgeStartUV = tmp.baseTabPolygonUV[static_cast<std::size_t>(side)];
            fl.edgeEndUV = tmp.baseTabPolygonUV[static_cast<std::size_t>((side + 1) % tmp.baseTabPolygonUV.size())];
            fl.lengthMm = len;
            fl.bendAngleDeg = ang;
            fl.widthRatio = wr;
            fl.inset = inset;
            fl.hasHem = hem;
            fl.hemLengthMm = hemLen;
            tmp.flanges.push_back(fl);
        }
        if (outRecord) {
            rec.tag = smf->tag;
            rec.kind = smf->kind;
            rec.ownedSheetMetal = std::make_shared<SheetMetalPartModel>(tmp);
            *outRecord = rec;
        }
        return SheetMetalOps::buildSheetMetalBody(tmp);
    }

    if (cid == "UG_SMD_CONTOUR_FLANGE") {
        rec.kind = FeatureKind::ContourFlange;
        rec.name = QString("轮廓弯边 (%1)").arg(partDoc_->features().size()).toStdString();
        const double span = blockUiPanel_->evalDouble("baseSpanMm", partDoc_->expressions(), 90.0) * 0.5;
        const double leg = blockUiPanel_->evalDouble("legHeightMm", partDoc_->expressions(), 36.0);
        const double lip = blockUiPanel_->evalDouble("lipLengthMm", partDoc_->expressions(), 16.0);
        const double w = blockUiPanel_->evalDouble("extrudeWidthMm", partDoc_->expressions(), 75.0);
        SheetMetalPreferences prefs;
        prefs.thicknessMm = std::max(0.2, blockUiPanel_->evalDouble("thicknessMm", partDoc_->expressions(), 1.5));
        prefs.innerBendRadiusMm = std::max(0.2, blockUiPanel_->evalDouble("innerBendRadiusMm", partDoc_->expressions(), 2.0));

        const std::vector<Vec2> chain = {
            {-span + lip, leg}, {-span, leg}, {-span, 0.0}, {span, 0.0}, {span, leg}, {span - lip, leg}
        };
        json chainArr = json::array();
        for (const auto& uv : chain) chainArr.push_back(vec2Arr(uv));
        rec.paramsJson = json{
            {"plane", csysJson(CoordinateSystem::worldZX())},
            {"openChainUV", chainArr},
            {"widthMm", w},
            {"thicknessMm", prefs.thicknessMm},
            {"innerBendRadiusMm", prefs.innerBendRadiusMm},
        }.dump();
        if (outRecord) *outRecord = rec;
        return SheetMetalOps::makeContourFlange(CoordinateSystem::worldZX(), chain, w, prefs);
    }

    if (cid == "UG_SMD_CUTOUT") {
        auto* smf = partDoc_->findFeature(sheetPanelFeatureTag_);
        if (!smf || !smf->ownedSheetMetal) {
            return Result<BrepBody>::failure(ErrorCode::NoWorkPart, "未找到钣金基体");
        }
        SheetMetalPartModel tmp = *smf->ownedSheetMetal;
        SheetCutoutSpec cut;
        cut.circular = (blockUiPanel_->enumIndex("cutoutShape") == 0);
        cut.centerUV = {
            blockUiPanel_->evalDouble("centerU", partDoc_->expressions(), 0.0),
            blockUiPanel_->evalDouble("centerV", partDoc_->expressions(), 0.0),
        };
        cut.diameterOrWidthMm = std::max(1.0, blockUiPanel_->evalDouble("diameterOrWidthMm", partDoc_->expressions(), 14.0));
        cut.heightMm = std::max(1.0, blockUiPanel_->evalDouble("heightMm", partDoc_->expressions(), 10.0));
        tmp.cutouts.push_back(cut);
        if (outRecord) {
            rec.tag = smf->tag;
            rec.kind = smf->kind;
            rec.ownedSheetMetal = std::make_shared<SheetMetalPartModel>(tmp);
            *outRecord = rec;
        }
        return SheetMetalOps::buildSheetMetalBody(tmp);
    }

    if (cid == "UG_SMD_DIMPLE") {
        auto* smf = partDoc_->findFeature(sheetPanelFeatureTag_);
        if (!smf || !smf->ownedSheetMetal) {
            return Result<BrepBody>::failure(ErrorCode::NoWorkPart, "未找到钣金基体");
        }
        SheetMetalPartModel tmp = *smf->ownedSheetMetal;
        SheetBeadOrDimpleSpec ff;
        ff.kind = static_cast<SheetBeadOrDimpleSpec::Kind>(blockUiPanel_->enumIndex("formKind"));
        const double u0 = blockUiPanel_->evalDouble("startU", partDoc_->expressions(), 0.0);
        const double v0 = blockUiPanel_->evalDouble("startV", partDoc_->expressions(), 0.0);
        const double span = blockUiPanel_->evalDouble("spanLengthMm", partDoc_->expressions(), 26.0);
        ff.startUV = {u0, v0};
        ff.endUV = (ff.kind == SheetBeadOrDimpleSpec::Kind::Dimple) ? Vec2{u0, v0} : Vec2{u0 + span, v0};
        ff.widthOrDiaMm = std::max(2.0, blockUiPanel_->evalDouble("widthOrDiaMm", partDoc_->expressions(), 14.0));
        ff.depthMm = blockUiPanel_->evalDouble("depthMm", partDoc_->expressions(), 3.2);
        tmp.formedFeatures.push_back(ff);
        if (outRecord) {
            rec.tag = smf->tag;
            rec.kind = smf->kind;
            rec.ownedSheetMetal = std::make_shared<SheetMetalPartModel>(tmp);
            *outRecord = rec;
        }
        return SheetMetalOps::buildSheetMetalBody(tmp);
    }

    return Result<BrepBody>::failure(ErrorCode::UnsupportedOperation, "Preview not applicable");
}

// ============================================================================
// Block UI Live Preview, Commit & Cancel Handlers
// ============================================================================
void MainWindow::updateEngineeringDiagnostic(const QString& id) {
    auto* panel = blockUiPanel_;
    const auto picks = panel->collectorRefs("inspection");
    viewport3D_->clearGeometryDefectMarkers();
    viewport3D_->clearMeasurementOverlay();
    viewport3D_->clearPreviewBody();
    auto fail = [&](const QString& message) {
        panel->setInfoBoxHtml("diagnostic", message.toHtmlEscaped());
        panel->setStatusBanner(message, true);
        if (isMoldDiagnostic(id)) {
            setDisplayStyle(RenderStyleMode::ShadedWithEdges);
            setStatusPrompt("⚠ " + message);
        }
    };

    if (isMoldDiagnostic(id)) {
        viewport3D_->setCurvatureComb({});
        const bool assembly = currentWorkbench_ == AppWorkbench::Assemblies;
        TopoRef ref = picks.empty() ? TopoRef{} : picks.front();
        if (assembly && picks.empty()) ref.componentInstanceTag = selectedComponentTag();
        auto target = analysisTarget(*partDoc_, *assyDoc_, ref, assembly, true);
        if (isInContextWorkPart() && !ref.componentInstanceTag) {
            if (const auto* work = assyDoc_->activeWorkComponent())
                target.worldXf = assyDoc_->designWorldTransform(*work);
        }
        if (!target.body) { fail("请选择可分析的实体或组件。"); return; }
        auto& body = *target.body;
        ScalarFieldStats stats;
        QString title, summary;
        if (id == "UG_ANALYZE_DRAFT") {
            const auto report = AnalysisOps::analyzeMoldUndercuts(body.brep, body.mesh, activeVectorDir_, target.worldXf);
            stats = report.draftStats; // The heatmap retains the local signed draft angles.
            if (!stats.validSampleCount) { fail("没有可用的拔模角采样，请检查实体与脱模方向。"); return; }
            title = "拔模角 (°)";
            summary = QString("局部拔模角 [%1°, %2°]\n").arg(stats.minValue, 0, 'g', 6).arg(stats.maxValue, 0, 'g', 6);
            summary += report.totalEvaluatedAreaMm2 > 0 ?
                QString("沿脱模方向遮挡的倒扣面 %1 个，遮挡采样点 %2 个，估算遮挡面积 %3 mm²")
                    .arg(report.undercutFaceIndices.size()).arg(report.occludedSampleCount).arg(report.occludedAreaMm2, 0, 'g', 6)
                : QStringLiteral("未取得有效遮挡采样，无法判定倒扣。");
        } else {
            const int index = panel->enumIndex("thicknessMethod");
            const auto method = index == 2 ? WallThicknessMethod::InscribedRollingBall :
                                index == 1 ? WallThicknessMethod::DirectionalRay : WallThicknessMethod::NormalRay;
            const auto localDir = target.worldXf.inverse().applyVector(activeVectorDir_);
            stats = AnalysisOps::computeWallThicknessMap(body.brep, body.mesh, 60.0, method, localDir);
            if (!stats.validSampleCount) { fail("当前方法在 60 mm 内无可测实体壁厚。有效覆盖率 0%"); return; }
            title = "壁厚 (mm)";
            const QString methodName = index == 2 ? "内切滚动球" : index == 1 ? "定向射线" : "法向射线";
            summary = QString("%1 · 壁厚 [%2, %3] mm").arg(methodName)
                .arg(stats.minValue, 0, 'g', 6).arg(stats.maxValue, 0, 'g', 6);
        }
        summary += QString("\n面积加权平均 %1 %2，有效覆盖率 %3%，未知面积 %4 mm²")
            .arg(stats.areaWeightedMean, 0, 'g', 6).arg(id == "UG_ANALYZE_DRAFT" ? "°" : "mm")
            .arg(stats.coverageRatio * 100.0, 0, 'f', 2).arg(stats.unknownAreaMm2, 0, 'g', 6);
        viewport3D_->setHeatmapLegend(title, stats);
        setDisplayStyle(RenderStyleMode::ScalarHeatmap);
        panel->setInfoBoxHtml("diagnostic", summary.toHtmlEscaped().replace('\n', "<br>"));
        panel->setStatusBanner(id == "UG_ANALYZE_DRAFT" ? "云图显示局部拔模角，倒扣按脱模方向遮挡判定" : "壁厚搜索上限 60 mm");
        setStatusPrompt(summary.replace('\n', "  "));
        return;
    }

    if (id == "UG_ANALYZE_SECTION_INERTIA") {
        const TopoRef ref = picks.empty() ? TopoRef{} : picks.front();
        const bool viewportPlane = panel->enumIndex("sectionSource") == 1;
        const bool combined = currentWorkbench_ == AppWorkbench::Assemblies && picks.size() != 1;
        SectionInertiaReport s;
        if (combined) {
            // Preserve every occurrence, even if several share the same prototype.
            std::vector<std::pair<BrepBody, RigidTransform>> solids;
            BoundingBox3D bounds;
            for (const auto& comp : assyDoc_->components()) {
                if (comp.isSubAssemblyNode || !comp.part || assyDoc_->isEffectivelySuppressed(comp)) continue;
                const auto xf = assyDoc_->designWorldTransform(comp);
                for (const auto& body : comp.part->activeBodies()) {
                    if (body.isCurve || body.isSheet || body.brep.isNull() || !body.brep.solidCount()) continue;
                    if (!picks.empty() && std::none_of(picks.begin(), picks.end(), [&](const TopoRef& r) {
                        return r.componentInstanceTag == comp.instanceTag &&
                            ((!r.sceneBodyTag && !r.bodyFeatureTag) || referencedBody(*comp.part, r) == &body);
                    })) continue;
                    solids.emplace_back(body.brep, xf);
                    if (viewportPlane) continue;
                    const auto box = body.brep.boundingBox();
                    if (!box.valid()) continue;
                    for (double x : {box.minPt.x, box.maxPt.x})
                        for (double y : {box.minPt.y, box.maxPt.y})
                            for (double z : {box.minPt.z, box.maxPt.z}) bounds.expand(xf.applyPoint({x, y, z}));
                }
            }
            if (solids.empty()) { fail("装配中没有可剖切的未抑制实体"); return; }
            auto plane = viewportPlane ? viewport3D_->sectionPlane() : CoordinateSystem::worldXY();
            if (!viewportPlane) plane.origin = bounds.center();
            s = AnalysisOps::computeMultiBodySectionInertia(solids, plane);
        } else {
            const auto* occurrence = assyDoc_->findComponent(ref.componentInstanceTag);
            if ((currentWorkbench_ == AppWorkbench::Assemblies && !occurrence) ||
                (occurrence && assyDoc_->isEffectivelySuppressed(*occurrence))) {
                fail("请选择未抑制的组件");
                return;
            }
            const auto* part = occurrence ? occurrence->part.get() : partDoc_.get();
            if (!part) { fail("请选择包含几何的组件"); return; }
            const auto* feature = part->findFeature(ref.bodyFeatureTag);
            const auto* body = referencedBody(*part, ref);
            if (!body) body = part->primarySolidBody();
            BrepBody geometry;
            std::optional<CoordinateSystem> plane;
            int faceIndex = 0;
            if (!viewportPlane && feature && feature->ownedSketch && !ref.sceneBodyTag) {
                auto profile = SketchSolverAndTools::buildProfileFaceOrWire(*feature->ownedSketch, true);
                if (!profile.ok()) { fail(QString::fromStdString(profile.message)); return; }
                geometry = *profile.value;
            } else {
                if (!body) { fail("请选择实体、平面或闭合草图"); return; }
                geometry = body->brep;
                if (viewportPlane) plane = viewport3D_->sectionPlane();
                else if (feature && feature->kind == FeatureKind::DatumPlane) plane = pickedPlane(*part, ref);
                else if (!picks.empty() && ref.kind == SubshapeKind::Face) {
                    faceIndex = geometry.resolveFaceRef(ref);
                    if (faceIndex < 1 || faceIndex > geometry.faceCount() ||
                        geometry.inspectFace(faceIndex).kind != AnalyticSurfaceKind::Plane) {
                        fail("请选择平面，或使用视口剖切平面"); return;
                    }
                }
            }
            if (occurrence) {
                const auto xf = assyDoc_->designWorldTransform(*occurrence);
                geometry = geometry.transformed(xf);
                if (plane && !viewportPlane) plane = CoordinateSystem{xf.applyPoint(plane->origin), xf.applyVector(plane->xAxis),
                                                                     xf.applyVector(plane->yAxis), xf.applyVector(plane->zAxis)};
            }
            auto result = AnalysisOps::computeSectionInertia(geometry, faceIndex, plane);
            if (!result.ok()) { fail(QString::fromStdString(result.message)); return; }
            s = std::move(*result.value);
        }
        if (!s.valid) {
            if (!s.sectionFaceBody.isNull()) viewport3D_->setPreviewBody(s.sectionFaceBody);
            fail("未得到有效截面，请检查剖切平面是否穿过实体内部");
            return;
        }
        QString html = "<table width='100%' cellspacing='2'><tr><th>特性</th><th>数值</th><th>单位</th></tr>";
        auto row = [&](const QString& symbol, double value, const QString& unit) {
            html += QString("<tr><td>%1</td><td>%2</td><td>%3</td></tr>").arg(symbol, QString::number(value, 'g', 8), unit);
        };
        row("A", s.areaMm2, "mm²");
        row("x<sub>c</sub>", s.centroidUV.x, "mm");
        row("y<sub>c</sub>", s.centroidUV.y, "mm");
        row("I<sub>xx</sub>", s.IxxMm4, "mm⁴");
        row("I<sub>yy</sub>", s.IyyMm4, "mm⁴");
        row("I<sub>xy</sub>", s.IxyMm4, "mm⁴");
        row("J<sub>z</sub>", s.polarJzMm4, "mm⁴");
        row("I<sub>max</sub>", s.ImaxPrincipalMm4, "mm⁴");
        row("I<sub>min</sub>", s.IminPrincipalMm4, "mm⁴");
        row("θ<sub>p</sub>", s.principalAngleDeg, "°");
        row("W<sub>x</sub>", s.sectionModulusWxMm3, "mm³");
        row("W<sub>y</sub>", s.sectionModulusWyMm3, "mm³");
        row("r<sub>x</sub>", s.radiusOfGyrationRxMm, "mm");
        row("r<sub>y</sub>", s.radiusOfGyrationRyMm, "mm");
        panel->setInfoBoxHtml("diagnostic", html + "</table>");
        panel->setStatusBanner(combined ? "装配截面惯性矩按共同形心轴计算" : "截面惯性矩按形心轴计算");
        viewport3D_->setPreviewBody(s.sectionFaceBody);
        return;
    }

    const bool examine = id == "UG_ANALYZE_EXAMINE_GEOMETRY";
    std::vector<GeometryDefectItem> defects;
    std::optional<MinimumRadiusReport> minimum;
    TopoRef minimumFace;
    QStringList reports;
    bool passed = true;
    auto inspect = [&](const PartDocument& part, const AssemblyComponent* occurrence) {
        const auto tag = occurrence ? occurrence->instanceTag : kNullTag;
        const auto xf = occurrence ? assyDoc_->designWorldTransform(*occurrence) : RigidTransform::identity();
        for (const auto& body : part.activeBodies()) {
            if (!picks.empty() && std::none_of(picks.begin(), picks.end(), [&](const auto& r) {
                return r.componentInstanceTag == tag && (referencedBody(part, r) == &body ||
                       (tag && !r.sceneBodyTag && !r.bodyFeatureTag));
            })) continue;
            const auto name = QString::fromStdString((occurrence ? occurrence->instanceName + " / " : "") + body.name).toHtmlEscaped();
            if (examine) {
                auto result = AnalysisOps::examineGeometry(body.brep);
                for (auto defect : result.defects) {
                    defect.locationWorld = xf.applyPoint(defect.locationWorld);
                    defects.push_back(std::move(defect));
                }
                passed &= result.passedClean;
                reports << QString("<b>%1 · %2</b><br>%3").arg(name, result.passedClean ? "通过" : "未通过",
                    QString::fromStdString(result.summaryReportZh).toHtmlEscaped().replace('\n', "<br>"));
            } else {
                auto result = AnalysisOps::computeMinimumRadiusCheck(body.brep);
                reports << QString("<b>%1</b><br>%2").arg(name, QString::fromStdString(result.summaryZh).toHtmlEscaped());
                if (!result.foundConcave || (minimum && result.minConcaveRadiusMm >= minimum->minConcaveRadiusMm)) continue;
                result.minConcavePointWorld = xf.applyPoint(result.minConcavePointWorld);
                minimum = result;
                minimumFace = body.brep.makeFaceRef(result.minConcaveFaceIndex, body.ownerFeatureTag);
                minimumFace.sceneBodyTag = body.bodyTag;
                minimumFace.componentInstanceTag = tag;
            }
        }
    };
    if (currentWorkbench_ == AppWorkbench::Assemblies) {
        for (const auto& c : assyDoc_->components()) {
            if (c.part && !c.isSubAssemblyNode && assyDoc_->isEffectivelyVisible(c)) inspect(*c.part, &c);
        }
    } else inspect(*partDoc_, nullptr);
    if (reports.isEmpty()) { fail("没有可检查的几何体"); return; }
    if (examine) {
        viewport3D_->setGeometryDefectMarkers(defects);
        panel->setStatusBanner(passed ? "几何检查通过" : QString("几何检查未通过 · %1 处缺陷").arg(defects.size()), !passed);
    } else if (minimum) {
        viewport3D_->setDualSlotHighlights({minimumFace}, {});
        MeasurementOverlay3D point;
        point.active = true;
        point.pointA = minimum->minConcavePointWorld;
        point.primaryValueMm = minimum->minConcaveRadiusMm;
        point.badgeText = QString("Rmin = %1 mm").arg(minimum->minConcaveRadiusMm);
        viewport3D_->setMeasurementOverlay(point);
        panel->setStatusBanner(QString("%1 · Dmax = 2 Rmin = %2 mm").arg(point.badgeText).arg(minimum->maxRecommendedEndmillDiaMm));
    } else {
        viewport3D_->setDualSlotHighlights(picks, {});
        panel->setStatusBanner("未检测到凹面半径");
    }
    panel->setInfoBoxHtml("diagnostic", reports.join("<hr>"));
}

void MainWindow::endSketchPlacement() {
    viewport3D_->clearSketchPlacementPreview();
    viewport3D_->setSketchPlacementCollector({});
    viewport3D_->setDualSlotHighlights({}, {});
    if (const auto prior = std::exchange(winState(this).priorSketchDatumVisibility, std::nullopt))
        viewport3D_->setDatumDisplayVisible(*prior);
}

void MainWindow::onBlockUiPreviewChanged() {
    if (!blockUiPanel_ || !blockUiPanel_->isCommandActive()) return;
    const QString cid = blockUiPanel_->activeCommandId();
    const SceneBodyObject* targetObj = partDoc_->primarySolidBody();
    const BrepBody* targetBrep = targetObj ? &targetObj->brep : nullptr;

    if (isSketchPlacement(cid)) {
        const auto input = sketchPlacementFromPanel(blockUiPanel_, *partDoc_);
        const QString error = input.result.ok() ? QString{} : QString::fromStdString(input.result.message);
        blockUiPanel_->setExtraReadyGate([error]() -> std::optional<QString> {
            if (!error.isEmpty()) return error;
            return {};
        });
        if (!input.result.ok()) {
            viewport3D_->clearSketchPlacementPreview();
            blockUiPanel_->setReadyCue("请检查草图放置条件", "[Esc] 取消");
            blockUiPanel_->setStatusBanner(QString::fromStdString(input.result.message), true);
            return;
        }
        viewport3D_->setSketchPlacementPreview(input.result.value->frame);
        viewport3D_->setDualSlotHighlights(blockUiPanel_->collectorRefs(cid == "UG_SKETCH_REATTACH" ?
            "hostFace" : blockUiPanel_->enumIndex("sketchType") ? "pathEdge" : "hostPlane"),
            blockUiPanel_->collectorRefs("refDirection"));
        const QString hint = cid == "UG_SKETCH_CREATE" ? "点击【确定】进入草图绘制" : "点击【确定】更新草图及下游特征";
        blockUiPanel_->setReadyCue(input.summary, hint);
        blockUiPanel_->setStatusBanner(input.summary + " · " + hint);
        return;
    }

    if (isEngineeringDiagnostic(cid)) {
        updateEngineeringDiagnostic(cid);
        return;
    }
    if (isAssemblyDesignPanel(cid)) return;

    // 1. Non-Modal Interactive Measure
    if (cid == "UG_ANALYZE_MEASURE") {
        updateMeasurePanelAndOverlay();
        return;
    }

    // 2. Full Mass Properties + 3x3 Inertia Tensor Report
    if (cid == "UG_ANALYZE_MASS_PROPS") {
        const auto refs = blockUiPanel_->collectorRefs("targetBody");
        const bool assembly = currentWorkbench_ == AppWorkbench::Assemblies;
        TopoRef ref = refs.empty() ? TopoRef{} : refs.front();
        if (assembly && refs.empty()) ref.componentInstanceTag = selectedComponentTag();
        const auto target = analysisTarget(*partDoc_, *assyDoc_, ref, assembly, true);
        const auto* bObj = target.body;
        if (!bObj) {
            blockUiPanel_->setInfoBoxHtml("massHtml", "<b>当前零件没有实体可计算质量属性</b>");
            return;
        }
        const auto* component = assyDoc_->findComponent(target.occurrence);
        const auto& source = component ? *component->part : *partDoc_;
        const auto mat = source.material();
        bool approximate = false;
        const auto mp = component ? AnalysisOps::computeHeterogeneousMassProperties({{bObj->brep, mat, target.worldXf}})
                                  : AnalysisOps::computeFastMassProperties(bObj->brep, bObj->mesh, mat, &approximate);
        if (approximate) requestExactMass(bObj->brep,bObj->bodyTag,mat);
        const auto& I = mp.inertiaTensorKgMm2;
        const auto p = ds::palette(themeMode_);
        const QString html = QStringLiteral(
            "<div style='line-height:1.45;font-size:8.6pt;'>"
            "<b>实体:</b> %1 &nbsp;|&nbsp; <b>材质:</b> %2 (ρ=%3 kg/m³)<br/>"
            "<b>体积 V:</b> %4 mm³ (%5 cm³)<br/>"
            "<b>表面积 A:</b> %6 mm² (%7 cm²)<br/>"
            "<b>总质量 M:</b> <b style='color:%25;font-size:9.8pt;'>%8 kg</b> (%9 g)<br/>"
            "<b>质心 COG:</b> (%10, %11, %12) mm<br/>"
            "<b>主转动惯量 (I1, I2, I3):</b><br/>(%13, %14, %15) kg·mm²"
            "<hr style='border:none;border-top:1px solid %26;margin:5px 0;'/>"
            "<b>3×3 惯性张量矩阵 I<sub>ij</sub> (kg·mm²):</b>"
            "<table width='100%' border='1' cellspacing='0' cellpadding='2' style='border-collapse:collapse;font-family:Consolas,monospace;font-size:8pt;'>"
            "<tr><td>%16</td><td>%17</td><td>%18</td></tr>"
            "<tr><td>%19</td><td>%20</td><td>%21</td></tr>"
            "<tr><td>%22</td><td>%23</td><td>%24</td></tr>"
            "</table></div>")
            .arg(QString::fromStdString(bObj->name.empty() ? source.partName() : bObj->name))
            .arg(QString::fromStdString(mat.nameZh))
            .arg(mat.densityKgPerM3, 0, 'f', 0)
            .arg(mp.volumeMm3, 0, 'f', 2).arg(mp.volumeMm3 / 1000.0, 0, 'f', 3)
            .arg(mp.surfaceAreaMm2, 0, 'f', 2).arg(mp.surfaceAreaMm2 / 100.0, 0, 'f', 3)
            .arg(mp.massKg, 0, 'f', 4).arg(mp.massGrams, 0, 'f', 2)
            .arg(mp.centerOfGravity.x, 0, 'f', 3).arg(mp.centerOfGravity.y, 0, 'f', 3).arg(mp.centerOfGravity.z, 0, 'f', 3)
            .arg(mp.principalMomentsKgMm2.x, 0, 'f', 2)
            .arg(mp.principalMomentsKgMm2.y, 0, 'f', 2)
            .arg(mp.principalMomentsKgMm2.z, 0, 'f', 2)
            .arg(I[0], 0, 'f', 1).arg(I[1], 0, 'f', 1).arg(I[2], 0, 'f', 1)
            .arg(I[3], 0, 'f', 1).arg(I[4], 0, 'f', 1).arg(I[5], 0, 'f', 1)
            .arg(I[6], 0, 'f', 1).arg(I[7], 0, 'f', 1).arg(I[8], 0, 'f', 1)
            .arg(p.accentText.name(), p.borderSubtle.name());
        blockUiPanel_->setInfoBoxHtml("massHtml", html);
        blockUiPanel_->setStatusBanner(approximate ? QStringLiteral("≈ 快速网格估算，精确值后台计算中…") : QStringLiteral("✓ 质量 = %1 kg，重心与惯性张量已精确解算").arg(mp.massKg, 0, 'f', 4), false);
        return;
    }

    // 3. 2-Body 3D Deviation Heatmap
    if (cid == "UG_ANALYZE_DEVIATION") {
        const auto rRefs = blockUiPanel_->collectorRefs("refBody");
        const auto cRefs = blockUiPanel_->collectorRefs("cmpBody");
        const bool assembly = currentWorkbench_ == AppWorkbench::Assemblies;
        const auto ref = rRefs.empty() ? AnalysisTarget{} : analysisTarget(*partDoc_, *assyDoc_, rRefs.front(), assembly);
        const auto cmp = cRefs.empty() ? AnalysisTarget{} : analysisTarget(*partDoc_, *assyDoc_, cRefs.front(), assembly);
        auto fail = [&](const QString& message) {
            previewFailed_ = true;
            if (viewport3D_->renderStyle() == RenderStyleMode::ScalarHeatmap) setDisplayStyle(RenderStyleMode::ShadedWithEdges);
            blockUiPanel_->setInfoBoxHtml("devStatsHtml", {});
            blockUiPanel_->setStatusBanner(message, true);
            setStatusPrompt(message);
        };
        if (!ref.body || !cmp.body || (ref.occurrence == cmp.occurrence && ref.body == cmp.body)) {
            fail("请分别选择或导入参考体 A 和目标体 B，须为两个不同实体或装配实例。");
            return;
        }
        const double maxSearchMm = blockUiPanel_->evalDouble("maxSearchMm", partDoc_->expressions(), -1);
        const double tolMm = blockUiPanel_->evalDouble("tolMm", partDoc_->expressions(), -1);
        if (!(maxSearchMm > 0 && tolMm >= 0 && std::isfinite(maxSearchMm) && std::isfinite(tolMm))) {
            fail("搜索距离必须为正数，公差不能为负数。");
            return;
        }
        // Compare in B's local frame so the generated mesh stays local to B.
        const auto refBrep = ref.occurrence == cmp.occurrence ? ref.body->brep :
            ref.body->brep.transformed(cmp.worldXf.inverse().compose(ref.worldXf));
        auto* cmpMut = cmp.body;
        const auto report = AnalysisOps::computeBidirectionalDeviation(refBrep, cmpMut->brep, &cmpMut->mesh, maxSearchMm, tolMm);
        previewFailed_ = !report.valid;
        auto direction = [](const QString& title, const ScalarFieldStats& st) {
            if (st.validAreaMm2 <= 0) return title + "  无有效采样，覆盖率 0%";
            return QString("%1  面积加权 RMS %2 mm，P95 %3 mm，最大 %4 mm，覆盖率 %5%")
                .arg(title).arg(st.rmsValue, 0, 'g', 6).arg(st.p95Value, 0, 'g', 6)
                .arg(st.maxValue, 0, 'g', 6).arg(st.coverageRatio * 100, 0, 'f', 2);
        };
        const auto a = direction("A→B", report.aToB);
        const auto b = direction("B→A", report.bToA);
        blockUiPanel_->setInfoBoxHtml("devStatsHtml", a + "<br/>" + b);
        blockUiPanel_->setStatusBanner(QString::fromStdString(report.message), !report.valid);
        if (report.bToA.validAreaMm2 > 0) {
            viewport3D_->setHeatmapLegend("目标体 B 到参考体 A 的表面偏差 (mm)", report.bToA);
            setDisplayStyle(RenderStyleMode::ScalarHeatmap);
        } else setDisplayStyle(RenderStyleMode::ShadedWithEdges);
        setStatusPrompt(a + "  |  " + b);
        return;
    }

    // 4. Sketch Offset / Constraint
    if (cid.startsWith("UG_SKETCH_")) {
        return;
    }

    // 5. Assembly Add / Move / Mate
    if (cid == "UG_ASSY_ADD_COMPONENT") {
        return;
    }

    if (cid == "UG_ASSY_MOVE_COMPONENT") {
        const auto tag = selectedFeature(blockUiPanel_, "compIdx");
        auto* comp = assyDoc_->findComponent(tag);
        if (!comp) return;
        // The combo emits parametersChanged before any later currentIndexChanged
        // connection. Bind the new pose here without applying the old editor values.
        if (tag != winState(this).moveTarget) {
            syncMoveComponentFields(tag);
            scheduleMoveInterferenceCheck();
            return;
        }
        if (comp->fixed || assyDoc_->isEffectivelySuppressed(*comp) || blockUiPanel_->hasInvalidExpressions()) return;
        blockUiPanel_->setStatusBanner("按世界坐标移动组件", false);
        auto value = [&](const char* key) { return blockUiPanel_->evalDouble(key, partDoc_->expressions(), 0); };
        const double rad = std::numbers::pi / 180.0;
        auto worldTarget = RigidTransform::axisAngle({}, {0,0,1}, value("rotZDeg") * rad)
            .compose(RigidTransform::axisAngle({}, {0,1,0}, value("rotYDeg") * rad))
            .compose(RigidTransform::axisAngle({}, {1,0,0}, value("rotXDeg") * rad));
        worldTarget.trans = {value("transX"), value("transY"), value("transZ")};
        comp->transform = assyDoc_->parentDesignWorldTransform(*comp).inverse().compose(worldTarget);
        scheduleMoveInterferenceCheck();
        viewport3D_->update();
        return;
    }

    if (cid == "UG_ASSY_MATE_TOUCH" || cid == "UG_ASSY_MATE_CONCENTRIC" || cid == "UG_ASSY_MATE_DISTANCE") {
        const auto rA = blockUiPanel_->collectorRefs("compARef");
        const auto rB = blockUiPanel_->collectorRefs("compBRef");
        const int mkIdx = blockUiPanel_->enumIndex("mateKind");
        const AssemblyMateKind kMap[] = {
            AssemblyMateKind::Touch, AssemblyMateKind::Align, AssemblyMateKind::Concentric,
            AssemblyMateKind::Distance, AssemblyMateKind::Parallel, AssemblyMateKind::Perpendicular,
            AssemblyMateKind::Angle, AssemblyMateKind::Center, AssemblyMateKind::Fix
        };
        const AssemblyMateKind mKind = kMap[std::clamp(mkIdx, 0, 8)];

        if (mKind == AssemblyMateKind::Fix && !rA.empty() && rA.front().componentInstanceTag != kNullTag) {
            blockUiPanel_->setInfoBoxHtml("mateSolveHtml", "<b style='color:#15803D;'>✓ 已选择组件进行空间 6-DOF 完全固定 (Fix)</b>");
            viewport3D_->update();
            return;
        }

        if (!rA.empty() && !rB.empty()) {
            AssemblyMate previewMate;
            previewMate.kind = mKind;
            previewMate.compATag = rA.front().componentInstanceTag;
            previewMate.refA = rA.front();
            previewMate.compBTag = rB.front().componentInstanceTag;
            previewMate.refB = rB.front();
            previewMate.valueMmOrDeg = blockUiPanel_->evalDouble("mateValue", partDoc_->expressions(), 0.0);
            previewMate.flipAlignment = blockUiPanel_->boolValue("flipAlignment");

            const auto rep = assyDoc_->evaluateMateCandidate(previewMate);

            blockUiPanel_->setInfoBoxHtml(
                "mateSolveHtml",
                QStringLiteral(
                    "<b>实时 6-DOF 求解状态:</b> %1<br/>"
                    "• 迭代步数: %2  |  最大残差: <b>%3</b>")
                    .arg(rep.converged ? "<span style='color:#15803D;'>✓ 精确收敛</span>" : "<span style='color:#DC2626;'>⚠ 存在冲突</span>")
                    .arg(rep.iterations)
                    .arg(rep.maxResidual, 0, 'g', 4));
            blockUiPanel_->setStatusBanner(QString::fromStdString(rep.statusTextZh.empty() ? "配合预览已求解更新" : rep.statusTextZh), !rep.converged);
            viewport3D_->update();
        }
        return;
    }

    // 6. 3D MBD PMI Linear/Diameter Dimension + ISO 286 Fit Lookup
    if (cid == "UG_PMI_LINEAR_DIM") {
        const auto rA = blockUiPanel_->collectorRefs("refA");
        const auto rB = blockUiPanel_->collectorRefs("refB");
        const double liftZ = blockUiPanel_->evalDouble("leaderHeightMm", partDoc_->expressions(), 22.0);

        PmiAnnotation3D pmi;
        pmi.id = (winState(this).previewPmiTag != kNullTag) ? winState(this).previewPmiTag : partDoc_->allocateTag();
        winState(this).previewPmiTag = pmi.id;

        double nomVal = 0.0;
        bool autoIsDia = false;
        if (!rA.empty() && !rB.empty() && targetBrep) {
            const auto ctxA = resolveEntityContext(rA.front(), *partDoc_, assyDoc_.get(), currentWorkbench_);
            const auto ctxB = resolveEntityContext(rB.front(), *partDoc_, assyDoc_.get(), currentWorkbench_);
            if (ctxA.body && ctxB.body) {
                auto dm = AnalysisOps::measureBetweenRefs(*ctxA.body, rA.front(), *ctxB.body, rB.front(), ctxA.worldXf, ctxB.worldXf);
                if (dm.ok()) {
                    pmi.attachPointA = dm.value->hasAxisOrCenterDistance ? dm.value->centerPointA : dm.value->pointOnA;
                    pmi.attachPointB = dm.value->hasAxisOrCenterDistance ? dm.value->centerPointB : dm.value->pointOnB;
                    nomVal = dm.value->hasAxisOrCenterDistance ? dm.value->centerOrAxisDistanceMm : dm.value->minDistanceMm;
                }
            }
        } else if (!rA.empty() && targetBrep) {
            const auto ctxA = resolveEntityContext(rA.front(), *partDoc_, assyDoc_.get(), currentWorkbench_);
            if (ctxA.body) {
                const auto m = AnalysisOps::inspectSingleEntity(*ctxA.body, rA.front(), ctxA.material, ctxA.worldXf);
                pmi.attachPointA = m.keyPoint;
                pmi.attachPointB = m.keyPoint + Vec3{m.radiusMm, 0.0, 0.0};
                if (m.hasDiameter) {
                    nomVal = m.diameterMm;
                    autoIsDia = true;
                } else {
                    nomVal = m.lengthOrPerimeterMm;
                }
            }
        } else if (targetBrep) {
            const auto bb = targetBrep->boundingBox();
            pmi.attachPointA = {bb.minPt.x, bb.minPt.y, bb.maxPt.z};
            pmi.attachPointB = {bb.maxPt.x, bb.minPt.y, bb.maxPt.z};
            nomVal = bb.size().x;
        }
        pmi.textLeaderPos = (pmi.attachPointA + pmi.attachPointB) * 0.5 + Vec3{0.0, 0.0, liftZ};

        const int pfxIdx = blockUiPanel_->enumIndex("prefixIdx");
        QString prefix;
        if (pfxIdx == 0) prefix = autoIsDia ? QStringLiteral("Φ") : QString();
        else if (pfxIdx == 2) prefix = QStringLiteral("Φ");
        else if (pfxIdx == 3) prefix = QStringLiteral("R");
        else if (pfxIdx == 4) prefix = QStringLiteral("M");

        pmi.kind = (prefix == QStringLiteral("Φ")) ? PmiAnnotationKind::DiameterDimension3D : PmiAnnotationKind::LinearDimension3D;

        QStringList fitList{"无公差代号", "±0.02", "±0.05", "±0.10"};
        for (const auto& fc : StandardsDb::commonHoleFitCodes()) fitList << QString::fromStdString(fc);
        for (const auto& fc : StandardsDb::commonShaftFitCodes()) fitList << QString::fromStdString(fc);
        for (const auto& fc : StandardsDb::commonPairedFitCodes()) fitList << QString::fromStdString(fc);

        const int fitIdx = std::clamp(blockUiPanel_->enumIndex("fitCodeIdx"), 0, static_cast<int>(fitList.size()) - 1);
        const QString fitCode = (fitIdx == 0) ? QString() : fitList[fitIdx];
        const auto p = ds::palette(themeMode_);
        QString tolDetailHtml = QStringLiteral("<span style='color:%1;'>可选择 H7 / g6 / H7/g6 自动计算 ISO 286 上下偏差</span>").arg(p.textSecondary.name());
        QString formattedText = QStringLiteral("%1%2").arg(prefix).arg(nomVal, 0, 'f', 2);

        if (!fitCode.isEmpty()) {
            if (fitCode.startsWith("±")) {
                formattedText += " " + fitCode;
                tolDetailHtml = QStringLiteral("<b>对称极限偏差:</b> %1 mm").arg(fitCode);
            } else if (fitCode.contains('/')) {
                const auto parts = fitCode.split('/');
                const auto pf = StandardsDb::computePairedFit(std::max(1.0, nomVal), parts[0].toStdString(), parts[1].toStdString());
                formattedText += QStringLiteral(" %1 (%2/%3)").arg(fitCode)
                    .arg(QString::fromStdString(pf.hole.upperStr))
                    .arg(QString::fromStdString(pf.hole.lowerStr));
                if (pf.valid) {
                    tolDetailHtml = QStringLiteral(
                        "<b>ISO 286 配对公差 (%1): %2</b><br/>"
                        "• 孔 %3: [%4, %5] mm<br/>"
                        "• 轴 %6: [%7, %8] mm<br/>"
                        "• 极限间隙/过盈: [%9, %10] mm")
                        .arg(fitCode, QString::fromStdString(pf.fitCategoryZh))
                        .arg(parts[0], QString::fromStdString(pf.hole.lowerStr), QString::fromStdString(pf.hole.upperStr))
                        .arg(parts[1], QString::fromStdString(pf.shaft.lowerStr), QString::fromStdString(pf.shaft.upperStr))
                        .arg(pf.minClearanceMm, 0, 'f', 3).arg(pf.maxClearanceMm, 0, 'f', 3);
                }
            } else {
                const auto iso = StandardsDb::computeIsoFit(std::max(1.0, nomVal), fitCode.toStdString());
                if (iso.valid) {
                    formattedText += QStringLiteral(" %1 (%2 / %3)")
                        .arg(fitCode)
                        .arg(QString::fromStdString(iso.upperStr))
                        .arg(QString::fromStdString(iso.lowerStr));
                    tolDetailHtml = QStringLiteral(
                        "<b>GB/T 1800 / ISO 286 查表结果:</b><br/>"
                        "• 基本尺寸: <b>%1 mm</b> &nbsp; 代号: <b>%2</b> (IT%3 = %4 μm)<br/>"
                        "• 上极限偏差 ES/es = <b style='color:%7;'>%5 mm</b><br/>"
                        "• 下极限偏差 EI/ei = <b style='color:%7;'>%6 mm</b>")
                        .arg(nomVal, 0, 'f', 2).arg(fitCode).arg(iso.itGrade).arg(iso.toleranceZoneUm, 0, 'f', 1)
                        .arg(QString::fromStdString(iso.upperStr))
                        .arg(QString::fromStdString(iso.lowerStr)).arg(p.accentText.name());
                } else {
                    formattedText += " " + fitCode;
                }
            }
        }
        pmi.primaryText = formattedText.toStdString();
        blockUiPanel_->setInfoBoxHtml("pmiFitHtml", tolDetailHtml);

        auto& vec = partDoc_->pmiAnnotations();
        auto it = std::find_if(vec.begin(), vec.end(), [&](const PmiAnnotation3D& x) { return x.id == pmi.id; });
        if (it != vec.end()) *it = pmi;
        else vec.push_back(pmi);
        viewport3D_->update();
        blockUiPanel_->setStatusBanner("✓ 三维 MBD 标注预览已生成: " + formattedText, false);
        return;
    }

    // 7. 3D MBD PMI GD&T Feature Control Frame
    if (cid == "UG_PMI_GDT_FCF") {
        PmiAnnotation3D pmi;
        pmi.id = (winState(this).previewPmiTag != kNullTag) ? winState(this).previewPmiTag : partDoc_->allocateTag();
        winState(this).previewPmiTag = pmi.id;
        pmi.kind = PmiAnnotationKind::FeatureControlFrame3D;

        pmi.fcf.characteristic = static_cast<GdtCharacteristic>(std::clamp(blockUiPanel_->enumIndex("gdtCharIdx"), 0, 13));
        pmi.fcf.diameterZone = blockUiPanel_->boolValue("diameterZone");
        pmi.fcf.toleranceValueMm = std::max(0.001, blockUiPanel_->evalDouble("tolValueMm", partDoc_->expressions(), 0.02));
        pmi.fcf.modifier = static_cast<MaterialConditionModifier>(std::clamp(blockUiPanel_->enumIndex("matModIdx"), 0, 2));
        pmi.fcf.primaryDatum = blockUiPanel_->textValue("datumA").toStdString();
        pmi.fcf.secondaryDatum = blockUiPanel_->textValue("datumB").toStdString();
        pmi.fcf.tertiaryDatum = blockUiPanel_->textValue("datumC").toStdString();
        pmi.primaryText = pmi.fcf.formattedSummary();

        const auto refs = blockUiPanel_->collectorRefs("attachRef");
        if (!refs.empty() && targetBrep) {
            const int fIdx = targetBrep->resolveFaceRef(refs.front());
            if (fIdx >= 1) {
                const auto fi = targetBrep->inspectFace(fIdx);
                pmi.attachPointA = refs.front().hasExactPickPoint ? refs.front().exactPickPoint : fi.centroid;
                pmi.textLeaderPos = pmi.attachPointA + fi.outwardNormal.normalized() * 24.0 + Vec3{12.0, 0.0, 14.0};
            }
        } else if (targetBrep) {
            const auto bb = targetBrep->boundingBox();
            pmi.attachPointA = {bb.center().x, bb.center().y, bb.maxPt.z};
            pmi.textLeaderPos = {bb.maxPt.x + 22.0, bb.center().y, bb.maxPt.z + 25.0};
        }

        blockUiPanel_->setInfoBoxHtml(
            "gdtPreviewHtml",
            QStringLiteral("<b>GB/T 1182 公差框格预览:</b><br/><span style='font-family:Consolas,monospace;font-size:10pt;color:%2;'>%1</span>")
                .arg(QString::fromStdString(pmi.primaryText), ds::palette(themeMode_).accentText.name()));

        auto& vec = partDoc_->pmiAnnotations();
        auto it = std::find_if(vec.begin(), vec.end(), [&](const PmiAnnotation3D& x) { return x.id == pmi.id; });
        if (it != vec.end()) *it = pmi;
        else vec.push_back(pmi);
        viewport3D_->update();
        return;
    }

    // 8. Dynamic Section Live Plane & Offset Controller
    if (cid == "UG_VIEW_SECTION_TOGGLE") {
        const bool enabled = blockUiPanel_->boolValue("sectionEnabled");
        const int preset = blockUiPanel_->enumIndex("planePreset");
        const double off = blockUiPanel_->evalDouble("offsetMm", partDoc_->expressions(), 0.0);
        const bool flip = blockUiPanel_->boolValue("flipNormal");

        // Orient ZX preset normal toward -YC so standard isometric camera (+X,-Y,+Z) looks directly into the solid section cap!
        CoordinateSystem pl{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, {0.0, -1.0, 0.0}};
        if (preset == 1) pl = CoordinateSystem::worldYZ();
        else if (preset == 2) pl = CoordinateSystem::worldXY();
        else if (preset == 3) {
            const auto fRefs = blockUiPanel_->collectorRefs("secFace");
            const auto* comp = fRefs.empty() ? nullptr : assyDoc_->findComponent(fRefs.front().componentInstanceTag);
            const auto* source = comp ? comp->part.get() : partDoc_.get();
            const auto face = !fRefs.empty() && source && (!fRefs.front().componentInstanceTag ||
                (comp && !assyDoc_->isEffectivelySuppressed(*comp))) ? pickedPlane(*source, fRefs.front()) : std::nullopt;
            if (!face) {
                blockUiPanel_->setStatusBanner("请选择平面作为剖切基准", true);
                return;
            }
            const auto xf = csysContextTransform(fRefs.front(), assyDoc_.get(), currentWorkbench_);
            pl = {xf.applyPoint(face->origin), xf.applyVector(face->xAxis), xf.applyVector(face->yAxis),
                  xf.applyVector(face->zAxis)};
            blockUiPanel_->setStatusBanner({}, false);
        }
        baseSectionOrigin_ = pl.origin;
        if (flip) {
            pl.zAxis = -pl.zAxis;
            pl.xAxis = -pl.xAxis;
        }
        pl.origin = baseSectionOrigin_ + pl.zAxis.normalized() * off;
        viewport3D_->setDynamicSectionEnabled(enabled, pl);

        if (enabled) {
            ManipulatorHandle3D h;
            h.visible = true;
            h.origin = pl.origin;
            h.direction = pl.zAxis.normalized();
            h.currentValue = off;
            h.parameterKey = "offsetMm";
            viewport3D_->setManipulator(h);
        } else {
            viewport3D_->hideManipulator();
        }
        return;
    }

    // 8b. Multi-Method Datum CSYS Live Triad Preview + Dynamic 3D Handle Sync
    if (cid == "UG_DATUM_CSYS") {
        viewport3D_->clearPreviewBody();
        QString statusNote, directionError;
        const CoordinateSystem solved = solveDatumCsysFromPanel(
            blockUiPanel_, winState(this), *partDoc_, assyDoc_.get(), currentWorkbench_, &statusNote, &directionError);
        blockUiPanel_->setExtraReadyGate([directionError]() -> std::optional<QString> {
            if (!directionError.isEmpty()) return directionError;
            return {};
        });
        if (!directionError.isEmpty()) {
            viewport3D_->clearPreviewCsys();
            viewport3D_->setWcsDynamicsActive(false);
            blockUiPanel_->setStatusBanner(directionError, !blockUiPanel_->collectorRefs("csysZRef").empty());
            return;
        }
        SafeTag previewEditTag = blockUiPanel_->editingFeatureTag();
        if (previewEditTag == kNullTag && currentWorkbench_ != AppWorkbench::Assemblies &&
            blockUiPanel_->enumIndex("csysTarget") == 0) {
            for (const auto& d : partDoc_->activeDatums()) {
                if (d.kind == FeatureKind::DatumCsys) {
                    previewEditTag = d.featureTag;
                    break;
                }
            }
        }
        viewport3D_->setPreviewCsys(solved, previewEditTag);
        const int method = blockUiPanel_->enumIndex("csysMethod");
        if (method == 0) {
            winState(this).csysSyncingGuard = true;
            viewport3D_->setWcsFrame(solved);
            viewport3D_->setWcsDynamicsActive(true);
            winState(this).csysSyncingGuard = false;
        } else {
            viewport3D_->setWcsDynamicsActive(false);
            QSignalBlocker blk(blockUiPanel_);
            blockUiPanel_->setTextValue("ox", QString::number(solved.origin.x, 'f', 3));
            blockUiPanel_->setTextValue("oy", QString::number(solved.origin.y, 'f', 3));
            blockUiPanel_->setTextValue("oz", QString::number(solved.origin.z, 'f', 3));
        }
        const auto pal = ds::palette(themeMode_);
        auto fmtV = [](const Vec3& v) {
            return QStringLiteral("(%1, %2, %3)")
                .arg(v.x, 0, 'f', 3).arg(v.y, 0, 'f', 3).arg(v.z, 0, 'f', 3);
        };
        blockUiPanel_->setInfoBoxHtml(
            "csysReadoutHtml",
            QStringLiteral(
                "<div style='font-family:Consolas,monospace;font-size:8.2pt;line-height:1.42;'>"
                "<b>原点:</b> <span style='color:%5;'>%1 mm</span><br/>"
                "<b>+XC:</b> %2<br/>"
                "<b>+YC:</b> %3<br/>"
                "<b>+ZC:</b> %4</div>")
                .arg(fmtV(solved.origin), fmtV(solved.xAxis), fmtV(solved.yAxis), fmtV(solved.zAxis),
                     pal.accentText.name()));
        if (!statusNote.isEmpty()) blockUiPanel_->setStatusBanner(statusNote, false);
        return;
    }

    // 9. Standard Parametric B-Rep Feature SIMPL Live Preview + Dynamic 3D Manipulator
    QString invalid;
    if (blockUiPanel_->hasInvalidExpressions(&invalid)) {
        previewFailed_ = true;
        viewport3D_->clearPreviewBody();
        viewport3D_->hideManipulator();
        blockUiPanel_->setStatusBanner(QString("表达式无效，请检查 %1 的公式和变量名。").arg(invalid), true);
        return;
    }
    syncDynamicManipulator(cid, blockUiPanel_, viewport3D_, *partDoc_);

    auto res = evaluateCurrentBlockUiPreview(nullptr);
    if (res.ok()) {
        const bool isSub =
            (blockUiPanel_->enumIndex("booleanMode") == static_cast<int>(BooleanMode::Subtract)) ||
            (cid == "UG_MODELING_HOLE_FEATURE") ||
            (cid == "UG_MODELING_SUBTRACT");
        if (editsSheetMetalLive(cid)) viewport3D_->clearPreviewBody();
        else viewport3D_->setPreviewBody(*res.value, isSub);
        if (previewFailed_ || cid == "UG_DATUM_AXIS" || cid == "UG_MODELING_REVOLVED_FEATURE")
            blockUiPanel_->setStatusBanner({});
    } else {
        viewport3D_->clearPreviewBody();
        blockUiPanel_->setStatusBanner(QString::fromStdString(res.message), true);
    }
    previewFailed_ = !res.ok();
}

bool MainWindow::applySketchPanel(const QString& command) {
    auto fail = [this](const QString& message) { blockUiPanel_->setStatusBanner(message, true); return false; };
    if (command == "UG_SKETCH_REATTACH") {
        const auto input = sketchPlacementFromPanel(blockUiPanel_, *partDoc_);
        if (!input.result.ok()) return fail(QString::fromStdString(input.result.message));
        auto* feature = partDoc_->findFeature(selectedFeature(blockUiPanel_, "sketchIdx"));
        const auto before = partDoc_->serializeForUndoMark();
        auto params = json::parse(feature->paramsJson, nullptr, false);
        if (!params.is_object()) params = json::object();
        const auto oldRefs = feature->topoRefs;
        const auto parents = feature->parentTags;
        const auto& oldHost = feature->ownedSketch->attachment().hostFaceRef;
        if (params.contains("sketchPlacement")) {
            for (const auto& ref : oldRefs) std::erase(feature->parentTags, ref.bodyFeatureTag);
            feature->topoRefs.clear();
        } else if (oldHost.bodyFeatureTag) {
            std::erase(feature->parentTags, oldHost.bodyFeatureTag);
            std::erase_if(feature->topoRefs, [&](const TopoRef& ref) { return sameRefIdentity(ref, oldHost); });
        }
        params["sketchPlacement"] = input.params;
        feature->topoRefs.insert(feature->topoRefs.begin(), input.refs.begin(), input.refs.end());
        for (const auto& ref : input.refs) addParent(*feature, ref.bodyFeatureTag);
        std::string error;
        if (partDoc_->updateFeatureAtomic(feature->tag, params.dump(), &error) != ErrorCode::Ok) {
            feature->parentTags = parents;
            feature->topoRefs = oldRefs;
            return fail(QString::fromStdString(error));
        }
        partDoc_->undoManager().setMark(UndoVisibility::VisibleToUser, "重附着草图", before);
        updateDrawingSheetsForPart();
        return true;
    }

    auto* sk = viewport3D_->activeSketch();
    if (!sk) return fail("需要活动草图");
    const bool pattern = command == "UG_SKETCH_PATTERN";
    std::vector<int> ids;
    for (const auto& [id, point] : viewport3D_->pickedSketchEntities())
        if (!point && sk->findCurve(id)) ids.push_back(id);
    if (pattern && viewport3D_->pickedSketchEntities().empty())
        for (const auto& curve : sk->curves()) if (!curve.construction) ids.push_back(curve.id);
    if (ids.empty()) return fail("请选择至少一条草图曲线");
    auto value = [&](const char* key) {
        return blockUiPanel_->evalDouble(key, partDoc_->expressions(), std::numeric_limits<double>::quiet_NaN());
    };
    auto validCount = [](double n) { return n >= 1 && n <= std::numeric_limits<int>::max() && std::floor(n) == n; };
    Sketch edited = *sk;
    const Vec2 pivot{value("pivotU"), value("pivotV")};
    if (!pattern) {
        const Vec2 delta{value("deltaU"), value("deltaV")};
        const double angle = value("rotateAngleDeg") * std::numbers::pi / 180;
        if (!std::isfinite(delta.lengthSq()) || !std::isfinite(pivot.lengthSq()) || !std::isfinite(angle))
            return fail("请输入有效的平移与旋转参数");
        SketchSolverAndTools::transformCurves(edited, ids, delta, pivot, angle);
    } else {
        const double count = value("count1");
        if (!validCount(count)) return fail("实例数量必须为正整数");
        std::vector<int> copies;
        if (blockUiPanel_->enumIndex("patternType") == 1) {
            double span = value("spanAngleDeg");
            if (!std::isfinite(span) || !std::isfinite(pivot.lengthSq())) return fail("请输入有效的圆心和角度");
            copies = SketchSolverAndTools::patternCircular(edited, ids, pivot, static_cast<int>(count), span);
        } else {
            const double count2 = value("count2"), angle = value("directionDeg") * std::numbers::pi / 180;
            const double pitch = value("pitch1Mm"), pitch2 = value("pitch2Mm");
            if (!validCount(count2) || !std::isfinite(angle) || !std::isfinite(pitch) || !std::isfinite(pitch2))
                return fail("请输入有效的方向、节距和数量");
            Vec2 dir{std::cos(angle), std::sin(angle)};
            copies = SketchSolverAndTools::patternLinear(edited, ids, dir, static_cast<int>(count), pitch,
                                                        {-dir.y, dir.x}, static_cast<int>(count2), pitch2);
        }
        if (copies.empty()) return fail("阵列未生成新曲线，请检查实例数量和节距");
    }
    partDoc_->pushUndoMark(pattern ? "草图阵列" : "移动/旋转草图曲线");
    *sk = std::move(edited);
    viewport3D_->reSolveActiveSketch();
    return true;
}

bool MainWindow::applyAssemblyPanel(const QString& id) {
    auto* panel = blockUiPanel_;
    auto fail = [&](const QString& message) { panel->setStatusBanner(message, true); return false; };
    auto value = [&](const QString& key) {
        return panel->evalDouble(key, partDoc_->expressions(), std::numeric_limits<double>::quiet_NaN());
    };
    auto position = [&] { return Vec3{value("posX"), value("posY"), value("posZ")}; };
    if (id == "UG_ASSY_MOTION_PREVIEW") {
        if (!assyDoc_->findComponent(selectedFeature(panel, "instance"))) return fail("请选择零件实例");
        commitAssemblyTransforms("运动仿真");
        viewport3D_->setInterferenceBodies({});
        return true;
    }
    // Keep failed operations and cancelled file choosers out of the assembly history.
    AssemblyDocument candidate = *assyDoc_;
    candidate.pushUndoMark(CommandRegistry::findById(id)->titleZh.toStdString());
    auto publish = [&] {
        *assyDoc_ = std::move(candidate);
        return true;
    };
    if (id == "UG_ASSY_ARRANGEMENTS") {
        auto* combo = panel->findChild<QComboBox*>("arrangement");
        const auto name = combo->currentText().trimmed().toStdString();
        if (name.empty()) return fail("请输入布置名称");
        if (panel->enumIndex("operation") == 0) candidate.saveArrangement(name);
        else if (!candidate.activateArrangement(name)) return fail("布置不存在，请先保存");
        return publish();
    }
    if (id == "UG_ASSY_WAVE_LINKER") {
        const auto refs = panel->collectorRefs("source");
        if (refs.empty()) return fail("请先选择一个源组件面或体");
        const auto& ref = refs.front();
        const bool whole = panel->boolValue("wholeBody") || ref.kind == SubshapeKind::Solid || ref.kind == SubshapeKind::Shell;
        if (!whole && ref.kind != SubshapeKind::Face) return fail("源几何必须是面或体");
        const auto result = candidate.createWaveLink(ref.componentInstanceTag, ref, selectedFeature(panel, "targetInstance"), whole);
        if (!result.ok()) return fail(QString::fromStdString(result.message));
        return publish();
    }
    if (id == "UG_ASSY_CUT") {
        std::vector<SafeTag> targets;
        for (const auto& r : panel->collectorRefs("targets"))
            if (r.componentInstanceTag) targets.push_back(r.componentInstanceTag);
        if (targets.empty()) return fail("请在装配树或视口选择切除的组件");
        Vec3 start = position();
        const double depth = value("depth");
        if (!(depth > 0 && std::isfinite(depth) && std::isfinite(start.lengthSq()))) return fail("无效的起点或深度");
        if (panel->enumIndex("direction") == 1) start.z -= depth;
        auto frame = CoordinateSystem::worldXY();
        frame.origin = start;
        const bool pocket = panel->enumIndex("toolShape") == 1;
        const double dx = value("width"), dy = value("length"), diameter = value("diameter");
        if (pocket ? !(dx > 0 && dy > 0 && std::isfinite(dx + dy)) : !(diameter > 0 && std::isfinite(diameter)))
            return fail("刀具尺寸必须为有效正数");
        auto tool = pocket ? ModelingOps::makeBlock(start - Vec3{dx/2, dy/2, 0}, dx, dy, depth) :
                             ModelingOps::makeCylinder(frame, diameter, depth);
        if (!tool.ok()) return fail(QString::fromStdString(tool.message));
        const auto result = candidate.applyAssemblyCut(*tool.value, targets);
        if (result != ErrorCode::Ok) return fail(QString("装配切除失败 (%1)").arg(static_cast<int>(result)));
        return publish();
    }

    const auto seed = selectedFeature(panel, "instance");
    if (!candidate.findComponent(seed)) return fail("请选择零件实例");
    if (id == "UG_ASSY_PATTERN_COMPONENT") {
        const int mode = panel->enumIndex("patternType");
        std::vector<SafeTag> copies;
        if (mode == 2) copies = candidate.patternComponentOnHostHoles(seed, selectedFeature(panel, "host"));
        else {
            const double count = value("count");
            if (!(count >= 2 && count <= std::numeric_limits<int>::max() && std::floor(count) == count))
                return fail("实例数量必须是至少为 2 的整数");
            const Vec3 axes[] = {{1,0,0}, {0,1,0}, {0,0,1}};
            const auto axis = axes[panel->enumIndex("axis")];
            if (mode == 0) copies = candidate.patternComponentLinear(seed, axis, static_cast<int>(count), value("pitch"));
            else copies = candidate.patternComponentCircular(seed, position(), axis, static_cast<int>(count), value("span"));
        }
        if (copies.empty()) return fail("未生成实例，请检查阵列参数与宿主孔位");
    } else if (id == "UG_ASSY_MIRROR_COMPONENT") {
        const int preset = panel->enumIndex("plane");
        auto plane = preset == 0 ? CoordinateSystem::worldYZ() : preset == 1 ? CoordinateSystem::worldZX() : CoordinateSystem::worldXY();
        plane.origin = plane.zAxis * value("offset");
        if (!candidate.mirrorComponent(seed, plane)) return fail("镜像组件失败，请检查几何与镜像面");
    } else if (id == "UG_ASSY_EDIT_EXPLOSION") {
        if (!candidate.setComponentExplosionOffset(seed, position())) return fail("爆炸步位移无效");
        candidate.setExplodedViewActive(true);
    } else if (id == "UG_ASSY_REPLACE_COMPONENT") {
        const auto owner = assyDoc_;
        const auto data = panel->findChild<QComboBox*>("replacement")->currentData();
        std::shared_ptr<PartDocument> replacement;
        if (!data.isValid()) replacement = chooseComponentFile();
        else if (data.toInt() < 0) {
            StandardPartParams params;
            params.kind = static_cast<StandardPartKind>(-1 - data.toInt());
            replacement = ReuseLibrary::generateStandardPart(params);
        } else if (static_cast<size_t>(data.toInt()) < openParts_.size()) replacement = openParts_[data.toInt()];
        if (!replacement || assyDoc_ != owner || blockUiPanel_->activeCommandId() != id ||
            !owner->findComponent(seed)) return false;
        if (!candidate.replaceComponentPart(seed, replacement, true)) return fail("替换失败，请检查配合参考几何");
    }
    return publish();
}

void MainWindow::discardPreviewMark() {
    if (previewUndoMark_ > 0) partDoc_->undoManager().discardMark(previewUndoMark_);
    previewUndoMark_ = 0;
}

void MainWindow::onBlockUiCommit(bool keepDialogOpen) {
    const QString committedCmd = blockUiPanel_->activeCommandId();
    if (auto* pending = blockUiPanel_->pendingDirection()) {
        blockUiPanel_->activateCollector(pending->slotKey());
        blockUiPanel_->setStatusBanner("已选第 1 个参考点，请继续选择第 2 个点建立方向向量（或清除参考方向）", true);
        return;
    }
    if (committedCmd == "UG_ANALYZE_MEASURE") {
        if (keepDialogOpen) measureController_->apply();
        else measureController_->end();
        return;
    }
    QString invalid;
    if (blockUiPanel_->hasInvalidExpressions(&invalid)) {
        previewFailed_ = true;
        const auto message = QString("表达式无效，请检查 %1 的公式和变量名。").arg(invalid);
        blockUiPanel_->setStatusBanner(message, true);
        setStatusPrompt(message);
        return;
    }
    if (committedCmd == "UG_ANALYZE_DEVIATION") {
        if (blockUiPanel_->hasUnfilledRequiredCollectors()) {
            blockUiPanel_->setStatusBanner("请分别选择或导入参考体 A 和目标体 B，须为两个不同实体或装配实例。", true);
            return;
        }
        if (previewFailed_) return;
    }
    const SafeTag editingTag = blockUiPanel_->editingFeatureTag();

    if (committedCmd == "UG_DATUM_CSYS") {
        QString directionError;
        const CoordinateSystem solved = solveDatumCsysFromPanel(
            blockUiPanel_, winState(this), *partDoc_, assyDoc_.get(), currentWorkbench_, nullptr, &directionError);
        if (!directionError.isEmpty()) {
            blockUiPanel_->setStatusBanner(directionError, true);
            return;
        }
        const int targetMode = blockUiPanel_->enumIndex("csysTarget");
        viewport3D_->clearPreviewCsys();
        viewport3D_->setWcsDynamicsActive(false);
        viewport3D_->setDualSlotHighlights({}, {});
        viewport3D_->setConstructionHighlights({});

        winState(this).csysSyncingGuard = true;
        if (currentWorkbench_ == AppWorkbench::Assemblies) {
            if (targetMode == 0 && assyDoc_) {
                assyDoc_->pushUndoMark("设置装配坐标系");
                assyDoc_->setReferenceCsys(solved);
            }
            viewport3D_->setWcsFrame(solved);
            if (targetMode == 1) viewport3D_->setWcsVisible(true);
            markTabDirty(activeDocTabIndex_);
        } else if (editingTag != kNullTag) {
            partDoc_->pushUndoMark("修改基准坐标系");
            const std::string pj = json{{"csys", csysJson(solved)}}.dump();
            partDoc_->undoManager().recordAction("UG_DATUM_CSYS", pj);
            partDoc_->updateFeature(editingTag, pj, {}, true);
            partDoc_->setWcs(solved);
            viewport3D_->setWcsFrame(solved);
            markTabDirty(activeDocTabIndex_);
        } else if (targetMode == 0) {
            partDoc_->pushUndoMark("重设基准坐标系");
            const std::string pj = json{{"csys", csysJson(solved)}}.dump();
            partDoc_->undoManager().recordAction("UG_DATUM_CSYS", pj);
            partDoc_->setPrimaryDatumCsysFrame(solved);
            if (std::ranges::any_of(partDoc_->features(), [](const auto& f) { return f.ownedSketch != nullptr; })) {
                regeneratePart();
                updateDrawingSheetsForPart();
            }
            viewport3D_->setWcsFrame(solved);
            markTabDirty(activeDocTabIndex_);
        } else if (targetMode == 1) {
            FeatureRecord rec;
            rec.kind = FeatureKind::DatumCsys;
            rec.name = QString("基准坐标系 (%1)").arg(partDoc_->features().size()).toStdString();
            rec.paramsJson = json{{"csys", csysJson(solved)}}.dump();
            partDoc_->pushUndoMark(rec.name);
            partDoc_->undoManager().recordAction("UG_DATUM_CSYS", rec.paramsJson);
            partDoc_->addFeature(std::move(rec), true);
            partDoc_->setWcs(solved);
            viewport3D_->setWcsFrame(solved);
            markTabDirty(activeDocTabIndex_);
        } else {
            partDoc_->pushUndoMark("移动工作坐标系");
            partDoc_->setWcs(solved);
            viewport3D_->setWcsFrame(solved);
            viewport3D_->setWcsVisible(true);
            markTabDirty(activeDocTabIndex_);
        }
        winState(this).csysSyncingGuard = false;
        discardPreviewMark();

        if (!keepDialogOpen) {
            viewport3D_->hideManipulator();
            blockUiPanel_->clearPanel();
            blockUiPanel_->setVisible(false);
            viewport3D_->setCursorPrompt({});
            setStatusPrompt(QStringLiteral("基准坐标系已更新 · 原点 (%1, %2, %3) mm")
                .arg(solved.origin.x, 0, 'f', 2)
                .arg(solved.origin.y, 0, 'f', 2)
                .arg(solved.origin.z, 0, 'f', 2));
        } else {
            openBlockUiForCommand("UG_DATUM_CSYS", kNullTag);
        }
        refreshAllNavigatorsAndViewport(false);
        return;
    }

    if (committedCmd == "UG_SKETCH_CREATE") {
        const auto input = sketchPlacementFromPanel(blockUiPanel_, *partDoc_);
        if (!input.result.ok()) {
            viewport3D_->clearSketchPlacementPreview();
            blockUiPanel_->setStatusBanner(QString::fromStdString(input.result.message), true);
            return;
        }
        endSketchPlacement();
        viewport3D_->clearSelection();
        partDoc_->pushUndoMark("创建草图");
        FeatureRecord sketch;
        sketch.tag = partDoc_->allocateTag();
        sketch.kind = FeatureKind::Sketch;
        sketch.name = QString("草图 (%1)").arg(partDoc_->features().size()).toStdString();
        sketch.ownedSketch = std::make_shared<Sketch>(input.result.value->frame);
        sketch.ownedSketch->attachment() = *input.result.value;
        sketch.paramsJson = json{{"sketchPlacement", input.params}}.dump();
        sketch.topoRefs = input.refs;
        for (const auto& ref : sketch.topoRefs) addParent(sketch, ref.bodyFeatureTag);
        const SafeTag newTag = partDoc_->addFeature(std::move(sketch), false);
        markTabDirty(activeDocTabIndex_);

        // Apply has the same one-shot transition as OK for a new sketch.
        blockUiPanel_->clearPanel();
        blockUiPanel_->setVisible(false);
        viewport3D_->setCursorPrompt({});
        switchWorkbench(AppWorkbench::SketchTask);
        viewport3D_->enterSketchTask(partDoc_->findFeature(newTag)->ownedSketch.get(), newTag);
        viewport3D_->setSketchTool(SketchInteractiveTool::ProfileContinuous);
        refreshAllNavigatorsAndViewport(false);
        setStatusPrompt("已进入草图任务环境 — 可直接绘制轮廓，完成后点击左上角【完成草图】");
        return;
    }

    // Handle Non-Feature Interactive Panels on Commit (OK / Apply)
    if (isNonFeatureInteractivePanelCmd(committedCmd)) {
        if (isAssemblyDesignPanel(committedCmd)) {
            if (!applyAssemblyPanel(committedCmd)) return;
            viewport3D_->clearDisplayedComponentDof();
        } else if (isEngineeringDiagnostic(committedCmd)) {
            if (keepDialogOpen) return; // Live report and selected analysis method are already current.
            viewport3D_->clearGeometryDefectMarkers();
            viewport3D_->clearPreviewBody();
            viewport3D_->clearMeasurementOverlay();
            viewport3D_->setDualSlotHighlights({}, {});
        } else if (committedCmd == "UG_SKETCH_PATTERN" || committedCmd == "UG_SKETCH_MOVE_CURVE" ||
            committedCmd == "UG_SKETCH_REATTACH") {
            if (!applySketchPanel(committedCmd)) return;
            if (committedCmd == "UG_SKETCH_REATTACH") endSketchPlacement();
            if (viewport3D_->isInSketchTask() && !keepDialogOpen)
                viewport3D_->setSketchTool(SketchInteractiveTool::SelectAndDrag);
        }
        else if (committedCmd == "UG_ASSY_ADD_COMPONENT") {
            const int srcKind = blockUiPanel_->enumIndex("sourceKind");
            const Vec3 pos{
                blockUiPanel_->evalDouble("posX", partDoc_->expressions(), 0.0),
                blockUiPanel_->evalDouble("posY", partDoc_->expressions(), 0.0),
                blockUiPanel_->evalDouble("posZ", partDoc_->expressions(), 0.0),
            };
            const bool fixComp = blockUiPanel_->boolValue("fixComponent");
            std::shared_ptr<PartDocument> compPart;
            auto* source = blockUiPanel_->findChild<QComboBox*>("assemblySource");
            if (source && source->itemData(srcKind).isValid()) {
                compPart = openParts_[source->itemData(srcKind).toInt()];
            } else {
                const auto owner = assyDoc_;
                compPart = chooseComponentFile();
                if (!compPart || owner != assyDoc_ || blockUiPanel_->activeCommandId() != committedCmd) return;
            }
            assyDoc_->pushUndoMark("添加组件");
            const std::string instName = compPart->partName() + "_" + std::to_string(assyDoc_->components().size() + 1);
            const SafeTag cTag = assyDoc_->addComponent(compPart, instName, RigidTransform::translation(pos));
            if (fixComp) {
                if (auto* c = assyDoc_->findComponent(cTag)) c->fixed = true;
            }
        }
        else if (committedCmd == "UG_ASSY_MATE_TOUCH" ||
                 committedCmd == "UG_ASSY_MATE_CONCENTRIC" ||
                 committedCmd == "UG_ASSY_MATE_DISTANCE") {
            const auto rA = blockUiPanel_->collectorRefs("compARef");
            const auto rB = blockUiPanel_->collectorRefs("compBRef");
            const int mkIdx = blockUiPanel_->enumIndex("mateKind");
            const AssemblyMateKind kMap[] = {
                AssemblyMateKind::Touch, AssemblyMateKind::Align, AssemblyMateKind::Concentric,
                AssemblyMateKind::Distance, AssemblyMateKind::Parallel, AssemblyMateKind::Perpendicular,
                AssemblyMateKind::Angle, AssemblyMateKind::Center, AssemblyMateKind::Fix
            };
            const QString kNames[] = {
                "接触贴合", "共面对齐", "同心配合", "距离约束", "平行约束", "垂直约束", "角度约束", "居中对称", "完全固定"
            };
            const AssemblyMateKind mKind = kMap[std::clamp(mkIdx, 0, 8)];
            const bool fix = mKind == AssemblyMateKind::Fix;
            if (rA.empty() || !assyDoc_->findComponent(rA.front().componentInstanceTag) ||
                (!fix && (rB.empty() || !assyDoc_->findComponent(rB.front().componentInstanceTag) ||
                    rA.front().componentInstanceTag == rB.front().componentInstanceTag))) {
                blockUiPanel_->setStatusBanner(fix ? "请选择要固定的组件" : "请分别选择两个不同组件上的配合几何", true);
                return;
            }
            AssemblyMate m;
            m.kind = mKind;
            m.name = QString("%1 (#%2)").arg(kNames[std::clamp(mkIdx, 0, 8)]).arg(assyDoc_->mates().size() + 1).toStdString();
            m.compATag = rA.front().componentInstanceTag;
            m.refA = rA.front();
            if (!fix) {
                m.compBTag = rB.front().componentInstanceTag;
                m.refB = rB.front();
                m.valueMmOrDeg = blockUiPanel_->evalDouble("mateValue", partDoc_->expressions(), 0.0);
                m.flipAlignment = blockUiPanel_->boolValue("flipAlignment");
            }
            const auto result = assyDoc_->evaluateMateCandidate(m);
            if (!result.converged) {
                blockUiPanel_->setStatusBanner(QString::fromStdString(result.statusTextZh), true);
                return;
            }
            assyDoc_->pushUndoMark(m.name);
            const auto added = assyDoc_->tryAddMate(m);
            if (!added.ok()) {
                blockUiPanel_->setStatusBanner(QString::fromStdString(added.message), true);
                return;
            }
            if (fix) assyDoc_->findComponent(m.compATag)->fixed = true;
        }
        else if (committedCmd == "UG_ASSY_MOVE_COMPONENT") {
            const auto* target = assyDoc_->findComponent(winState(this).moveTarget);
            if (!target || target->fixed || assyDoc_->isEffectivelySuppressed(*target)) {
                blockUiPanel_->setStatusBanner("请选择可移动的未固定组件。", true);
                return;
            }
            moveClashTimer_->stop();
            viewport3D_->setAssemblyMoveComponentTag(kNullTag);
            viewport3D_->setInterferenceBodies({});
            commitAssemblyTransforms("移动组件");
        }
        else if (committedCmd == "UG_SKETCH_CONSTRAINT") {
            viewport3D_->clearPickedSketchEntities();
            viewport3D_->setSketchTool(SketchInteractiveTool::SelectAndDrag);
        }
        else if (committedCmd == "UG_PMI_LINEAR_DIM" || committedCmd == "UG_PMI_GDT_FCF") {
            winState(this).previewPmiTag = kNullTag;
            partDoc_->undoManager().recordAction(committedCmd.toStdString(), "{}");
        }

        if (editsDocument(committedCmd)) markTabDirty(activeDocTabIndex_);
        if (committedCmd.startsWith("UG_ASSY_")) updateDrawingSheetsForPart();
        discardPreviewMark();
        if (!keepDialogOpen) {
            viewport3D_->hideManipulator();
            blockUiPanel_->clearPanel();
            blockUiPanel_->setVisible(false);
            viewport3D_->setCursorPrompt({});
            setStatusPrompt(QStringLiteral("就绪"));
        } else {
            openBlockUiForCommand(committedCmd, kNullTag);
        }
        refreshAllNavigatorsAndViewport(false);
        return;
    }

    // Standard Parametric Feature Commit
    FeatureRecord builtRec;
    const auto panelKind = modelingPanelKind(committedCmd);
    std::optional<FeatureRecord> input;
    auto res = panelKind ? evaluateModelingPanel(*panelKind, &builtRec, &input) : evaluateCurrentBlockUiPreview(&builtRec);
    if (!res.ok()) {
        blockUiPanel_->setStatusBanner(QString::fromStdString(res.message), true);
        if (!suppressPromptsForTests_) {
            QMessageBox::warning(this, "特征构建校验提示", QString::fromStdString(res.message));
        }
        return;
    }

    viewport3D_->setPartMoveBodyTag(kNullTag);
    const bool createHelixTube =
        (committedCmd == "UG_CURVE_HELIX") && blockUiPanel_->boolValue("autoCreateTube");
    const double springWireDia =
        (committedCmd == "UG_CURVE_HELIX") ? blockUiPanel_->evalDouble("springWireDiaMm", partDoc_->expressions(), 4.5) : 4.5;

    viewport3D_->clearPreviewBody();
    viewport3D_->clearNurbsPoleCage();
    poleBodyTag_ = kNullTag;

    if (sheetPanelBaseline_) {
        if (auto* sheet = partDoc_->findFeature(sheetPanelFeatureTag_)) {
            sheet->ownedSheetMetal = std::make_shared<SheetMetalPartModel>(*sheetPanelBaseline_);
            regeneratePart(nullptr);
        }
    }
    // Publish one user mark only after the entire command, including any generated
    // profile or companion tube, has regenerated successfully.
    const auto before = partDoc_->serializeForUndoMark();
    const auto label = builtRec.name.empty() ? committedCmd.toStdString() : builtRec.name;
    const auto parameters = builtRec.paramsJson;
    auto reject = [&](const std::string& reason) {
        std::string restoreError;
        if (partDoc_->serializeForUndoMark() != before && !partDoc_->deserializeFromJsonString(before, &restoreError))
            setStatusPrompt("恢复零件失败 · " + QString::fromStdString(restoreError));
        previewFailed_ = true;
        blockUiPanel_->setStatusBanner(reason.empty() ? "特征重新生成失败" : QString::fromStdString(reason), true);
        refreshAllNavigatorsAndViewport(false);
    };
    if (input) {
        const int rollback = partDoc_->rollbackIndex();
        if (const auto* edit = partDoc_->findFeature(editingTag))
            partDoc_->setRollbackIndex(edit->timestampOrder - 1, false);
        if (!partDoc_->addFeature(std::move(*input), false)) return reject("无法插入输入特征");
        if (editingTag) partDoc_->setRollbackIndex(rollback < 0 ? -1 : rollback + 1, false);
    }
    std::string error;
    if (isSheetMetalMutatingSubCmd(committedCmd)) {
        auto* smf = partDoc_->findFeature(builtRec.tag);
        if (!smf) return reject("钣金源特征已失效");
        smf->ownedSheetMetal = builtRec.ownedSheetMetal;
        if (regeneratePart(&error) != ErrorCode::Ok) return reject(error);
    } else if (editingTag != kNullTag) {
        auto* existing = partDoc_->findFeature(editingTag);
        if (!existing) return reject("编辑的特征已失效");
        if (panelKind || committedCmd == "UG_DATUM_AXIS") existing->parentTags = builtRec.parentTags;
        if (panelKind || committedCmd == "UG_DATUM_AXIS" || !builtRec.topoRefs.empty()) existing->topoRefs = builtRec.topoRefs;
        if (builtRec.ownedSheetMetal) existing->ownedSheetMetal = builtRec.ownedSheetMetal;
        if (partDoc_->updateFeatureAtomic(editingTag, parameters, &error) != ErrorCode::Ok) return reject(error);
    } else {
        const auto added = partDoc_->addFeatureAtomic(std::move(builtRec));
        if (!added.ok()) return reject(added.message);
        if (createHelixTube) {
            FeatureRecord tf;
            tf.kind = FeatureKind::Tube;
            tf.name = "螺旋弹簧管 (Tube)";
            tf.parentTags = {*added.value};
            tf.paramsJson = json{{"spineTag", *added.value}, {"outerDiameterMm", springWireDia}, {"innerDiameterMm", 0.0}}.dump();
            const auto tube = partDoc_->addFeatureAtomic(std::move(tf));
            if (!tube.ok()) return reject(tube.message);
        }
    }
    discardPreviewMark();
    partDoc_->undoManager().setMark(UndoVisibility::VisibleToUser, label, before);
    partDoc_->undoManager().recordAction(committedCmd.toStdString(), parameters);
    sheetPanelBaseline_.reset();
    if (panelKind) {
        viewport3D_->clearSelectedSketchRegions();
        modelingEditInputs_.reset();
    }

    markTabDirty(activeDocTabIndex_);
    updateDrawingSheetsForPart();

    if (editsSheetMetalLive(committedCmd)) {
        if (auto* sheet = partDoc_->findFeature(sheetPanelFeatureTag_); sheet && sheet->ownedSheetMetal) {
            auto flat = currentSheetFlatPattern(*partDoc_, sheet);
            if (flat.ok()) refreshSheetMetalFlatPattern(*flat.value);
        }
    }
    if (!keepDialogOpen) {
        viewport3D_->hideManipulator();
        blockUiPanel_->clearPanel();
        blockUiPanel_->setVisible(false);
        viewport3D_->setCursorPrompt({});
        setStatusPrompt(QStringLiteral("就绪"));
    } else {
        if (committedCmd == "UG_SURF_POLE_EDIT") viewport3D_->clearSelection();
        openBlockUiForCommand(committedCmd, kNullTag);
    }
    refreshAllNavigatorsAndViewport(false);
}

void MainWindow::onBlockUiCancel() {
    if (blockUiPanel_ == measurePanel_) {
        measureController_->end();
        return;
    }
    viewport3D_->clearNurbsPoleCage();
    poleBodyTag_ = kNullTag;
    modelingEditInputs_.reset();
    const QString cancelledCmd = blockUiPanel_->activeCommandId();
    if (isSketchPlacement(cancelledCmd)) endSketchPlacement();
    if (modelingPanelKind(cancelledCmd)) viewport3D_->clearSelectedSketchRegions();
    viewport3D_->setPartMoveBodyTag(kNullTag);

    viewport3D_->clearPreviewBody();
    viewport3D_->hideManipulator();
    viewport3D_->clearMeasurementOverlay();
    moveClashTimer_->stop();
    viewport3D_->setAssemblyMoveComponentTag(kNullTag);
    viewport3D_->setInterferenceBodies({});

    if (isEngineeringDiagnostic(cancelledCmd) || isAssemblyDesignPanel(cancelledCmd)) {
        viewport3D_->clearGeometryDefectMarkers();
        viewport3D_->setDualSlotHighlights({}, {});
    }
    if (cancelledCmd == "UG_ANALYZE_DEVIATION" || isMoldDiagnostic(cancelledCmd)) {
        setDisplayStyle(RenderStyleMode::ShadedWithEdges);
    } else if (cancelledCmd == "UG_VIEW_SECTION_TOGGLE") {
        baseSectionOrigin_ = winState(this).priorSectionOrigin;
        viewport3D_->setDynamicSectionEnabled(
            winState(this).priorSectionEnabled, winState(this).priorSectionPlane);
    } else if (cancelledCmd == "UG_DATUM_CSYS") {
        viewport3D_->clearPreviewCsys();
        viewport3D_->setWcsDynamicsActive(false);
        viewport3D_->setDualSlotHighlights({}, {});
        viewport3D_->setConstructionHighlights({});
        winState(this).csysSyncingGuard = true;
        viewport3D_->setWcsFrame(winState(this).csysPriorWcsFrame);
        viewport3D_->setWcsVisible(winState(this).csysPriorWcsVisible);
        winState(this).csysSyncingGuard = false;
    } else if (cancelledCmd == "UG_SKETCH_CONSTRAINT" || cancelledCmd == "UG_SKETCH_PATTERN" ||
               cancelledCmd == "UG_SKETCH_MOVE_CURVE") {
        viewport3D_->clearPickedSketchEntities();
        viewport3D_->setSketchTool(SketchInteractiveTool::SelectAndDrag);
    }

    for (auto& c : assyDoc_->componentsMut()) {
        if (auto it = winState(this).savedAssyTransforms.find(c.instanceTag);
            it != winState(this).savedAssyTransforms.end()) {
            c.transform = it->second;
        }
    }
    winState(this).savedAssyTransforms.clear();
    winState(this).previewPmiTag = kNullTag;

    blockUiPanel_->clearPanel();
    blockUiPanel_->setVisible(false);
    viewport3D_->setCursorPrompt({});
    setStatusPrompt(QStringLiteral("就绪"));

    bool restoredDocument = false;
    if (previewUndoMark_ > 0) {
        SafeTag sketchTag = kNullTag;
        const auto tool = viewport3D_->sketchTool();
        if (viewport3D_->isInSketchTask()) {
            for (const auto& f : partDoc_->features())
                if (f.ownedSketch.get() == viewport3D_->activeSketch()) sketchTag = f.tag;
            viewport3D_->exitSketchTask();
        }
        if (auto snap = partDoc_->undoManager().rollbackToMark(previewUndoMark_)) {
            if (partDoc_->serializeForUndoMark() != *snap) restoredDocument = partDoc_->deserializeFromJsonString(*snap, nullptr);
        }
        if (auto* f = partDoc_->findFeature(sketchTag); f && f->ownedSketch) {
            viewport3D_->enterSketchTask(f->ownedSketch.get(), sketchTag);
            viewport3D_->setSketchTool(tool);
        }
        previewUndoMark_ = 0;
    }
    if (sheetPanelBaseline_) {
        auto flat = currentSheetFlatPattern(*partDoc_, partDoc_->findFeature(sheetPanelFeatureTag_));
        if (flat.ok()) refreshSheetMetalFlatPattern(*flat.value);
        sheetPanelBaseline_.reset();
    }
    if (restoredDocument || !modelingPanelKind(cancelledCmd)) refreshAllNavigatorsAndViewport(false);
}

// ============================================================================
// NX 256-Layer Manager, Journal Macro Recorder & 12-Kind Standard Part Dialogs
// ============================================================================
void MainWindow::openLayerManagerDialog() {
    if (suppressPromptsForTests_) {
        setStatusPrompt(
            QStringLiteral("图层设置已就绪 — 当前工作图层: 第 %1 层 (共 256 层)")
                .arg(partDoc_->layers().workLayer()));
        return;
    }

    QDialog dlg(this);
    dlg.setWindowTitle("图层设置与分类管理器 (Layer Settings — 1~256 层 · Ctrl+L)");
    dlg.resize(760, 560);
    auto* root = new QVBoxLayout(&dlg);

    // Top Work Layer & Show/Hide Controls
    auto* topRow = new QHBoxLayout();
    topRow->addWidget(new QLabel("当前工作层 (Work Layer):", &dlg));
    auto* workSpin = new QSpinBox(&dlg);
    workSpin->setRange(LayerManager::kMinLayer, LayerManager::kMaxLayer);
    workSpin->setValue(partDoc_->layers().workLayer());
    topRow->addWidget(workSpin);

    auto* targetLayerSpin = new QSpinBox(&dlg);
    targetLayerSpin->setRange(LayerManager::kMinLayer, LayerManager::kMaxLayer);
    targetLayerSpin->setValue(LayerManager::kLayerSolids);
    auto* moveSelBtn = new QPushButton("将视口已选体移至图层:", &dlg);
    topRow->addWidget(moveSelBtn);
    topRow->addWidget(targetLayerSpin);

    auto* showAllBtn = new QPushButton("全部显示 (Show All)", &dlg);
    auto* invertBtn = new QPushButton("反转显示/隐藏", &dlg);
    topRow->addStretch(1);
    topRow->addWidget(showAllBtn);
    topRow->addWidget(invertBtn);
    root->addLayout(topRow);

    // Category Quick Visibility Strip
    auto* catGroup = new QGroupBox("标准图层分类快捷显隐 (Layer Categories)", &dlg);
    auto* catRow = new QHBoxLayout(catGroup);
    for (const auto& cat : partDoc_->layers().categories()) {
        auto* cb = new QCheckBox(
            QString("%1 (%2-%3)")
                .arg(QString::fromStdString(cat.name))
                .arg(cat.startLayer)
                .arg(cat.endLayer),
            catGroup);
        cb->setChecked(partDoc_->layers().isLayerVisible(cat.startLayer));
        const std::string cname = cat.name;
        connect(cb, &QCheckBox::toggled, &dlg, [this, cname](bool vis) {
            partDoc_->layers().setCategoryVisibility(cname, vis);
            refreshAllNavigatorsAndViewport(false);
        });
        catRow->addWidget(cb);
    }
    root->addWidget(catGroup);

    // 1..256 Layer Table
    auto* table = new QTableWidget(LayerManager::kMaxLayer, 4, &dlg);
    table->setHorizontalHeaderLabels({"图层号", "标准分类说明", "包含对象数", "图层状态 (Work/Selectable/Visible/Invisible)"});
    table->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
    table->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
    table->horizontalHeader()->setSectionResizeMode(2, QHeaderView::ResizeToContents);
    table->horizontalHeader()->setSectionResizeMode(3, QHeaderView::ResizeToContents);
    table->verticalHeader()->setVisible(false);

    std::function<void()> populateLayerTable;
    populateLayerTable = [&]() {
        std::map<int, int> counts;
        for (const auto& [tag, props] : partDoc_->layers().allObjectProps()) {
            (void)tag;
            counts[props.layer]++;
        }
        for (int L = 1; L <= LayerManager::kMaxLayer; ++L) {
            const int r = L - 1;
            QString catDesc = QStringLiteral("通用用户层");
            for (const auto& cat : partDoc_->layers().categories()) {
                if (L >= cat.startLayer && L <= cat.endLayer) {
                    catDesc = QString("%1 — %2")
                        .arg(QString::fromStdString(cat.name))
                        .arg(QString::fromStdString(cat.description));
                    break;
                }
            }
            auto* lItem = new QTableWidgetItem(QString::number(L));
            lItem->setFlags(lItem->flags() & ~Qt::ItemIsEditable);
            auto* dItem = new QTableWidgetItem(catDesc);
            dItem->setFlags(dItem->flags() & ~Qt::ItemIsEditable);
            auto* cItem = new QTableWidgetItem(QString::number(counts[L]));
            cItem->setFlags(cItem->flags() & ~Qt::ItemIsEditable);

            table->setItem(r, 0, lItem);
            table->setItem(r, 1, dItem);
            table->setItem(r, 2, cItem);

            auto* statusCb = new QComboBox(table);
            statusCb->addItems({"工作层 (Work)", "可选 (Selectable)", "仅可见 (Visible Only)", "隐藏 (Invisible)"});
            statusCb->setCurrentIndex(static_cast<int>(partDoc_->layers().layerStatus(L)));
            connect(statusCb, QOverload<int>::of(&QComboBox::currentIndexChanged), &dlg, [this, L, workSpin, &populateLayerTable](int sIdx) {
                const auto st = static_cast<LayerStatus>(sIdx);
                if (st == LayerStatus::Work) {
                    partDoc_->layers().setWorkLayer(L);
                    QSignalBlocker b(workSpin);
                    workSpin->setValue(L);
                    populateLayerTable();
                } else {
                    partDoc_->layers().setLayerStatus(L, st);
                }
                refreshAllNavigatorsAndViewport(false);
            });
            table->setCellWidget(r, 3, statusCb);
        }
    };
    populateLayerTable();
    root->addWidget(table, 1);

    connect(workSpin, QOverload<int>::of(&QSpinBox::valueChanged), &dlg, [this, &populateLayerTable](int L) {
        partDoc_->layers().setWorkLayer(L);
        populateLayerTable();
        refreshAllNavigatorsAndViewport(false);
    });
    connect(moveSelBtn, &QPushButton::clicked, &dlg, [this, targetLayerSpin, &populateLayerTable]() {
        const int dstLayer = targetLayerSpin->value();
        for (const auto& r : viewport3D_->currentSelection()) {
            const SafeTag bTag = (r.sceneBodyTag != kNullTag) ? r.sceneBodyTag : r.bodyFeatureTag;
            if (bTag != kNullTag) {
                auto p = partDoc_->layers().objectProps(bTag);
                p.layer = dstLayer;
                partDoc_->layers().setObjectProps(bTag, p);
            }
        }
        populateLayerTable();
        refreshAllNavigatorsAndViewport(false);
    });
    connect(showAllBtn, &QPushButton::clicked, &dlg, [this, &populateLayerTable]() {
        partDoc_->layers().showAll();
        populateLayerTable();
        refreshAllNavigatorsAndViewport(false);
    });
    connect(invertBtn, &QPushButton::clicked, &dlg, [this, &populateLayerTable]() {
        partDoc_->layers().invertShownAndHidden();
        populateLayerTable();
        refreshAllNavigatorsAndViewport(false);
    });

    auto* closeBox = new QDialogButtonBox(QDialogButtonBox::Close, &dlg);
    connect(closeBox, &QDialogButtonBox::rejected, &dlg, &QDialog::accept);
    root->addWidget(closeBox);
    dlg.exec();
}

void MainWindow::openJournalMacroDialog() {
    if (suppressPromptsForTests_) {
        auto& um = partDoc_->undoManager();
        if (!um.isRecording()) um.startRecording();
        else um.stopRecording();
        setStatusPrompt(
            um.isRecording()
                ? QStringLiteral("● 已开启自动化建模事务日志录制 (Journal Recording)")
                : QStringLiteral("⏹ 已停止日志录制 (共记录 %1 条事务)").arg(um.recordedActions().size()));
        return;
    }

    QDialog dlg(this);
    dlg.setWindowTitle("自动化日志宏录制与回放器 (Journal Macro Recorder & Replay)");
    dlg.resize(740, 500);
    auto* root = new QVBoxLayout(&dlg);

    auto* statusLbl = new QLabel(&dlg);
    root->addWidget(statusLbl);

    auto* btnRow = new QHBoxLayout();
    auto* startBtn  = new QPushButton("● 开始录制 (Start)", &dlg);
    auto* stopBtn   = new QPushButton("⏹ 停止录制 (Stop)", &dlg);
    auto* saveBtn   = new QPushButton("💾 导出 .json 脚本...", &dlg);
    auto* loadBtn   = new QPushButton("📂 加载 .json 脚本...", &dlg);
    auto* stepBtn   = new QPushButton("⏭ 单步回放选中行", &dlg);
    auto* replayBtn = new QPushButton("▶ 全部自动回放 (Replay All)", &dlg);
    btnRow->addWidget(startBtn);
    btnRow->addWidget(stopBtn);
    btnRow->addWidget(saveBtn);
    btnRow->addWidget(loadBtn);
    btnRow->addWidget(stepBtn);
    btnRow->addWidget(replayBtn);
    root->addLayout(btnRow);

    auto* table = new QTableWidget(0, 3, &dlg);
    table->setHorizontalHeaderLabels({"步序", "命令 ID", "参数载荷 JSON"});
    table->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
    table->horizontalHeader()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
    table->horizontalHeader()->setSectionResizeMode(2, QHeaderView::Stretch);
    table->verticalHeader()->setVisible(false);
    table->setSelectionBehavior(QAbstractItemView::SelectRows);
    root->addWidget(table, 1);

    auto refreshJournalUi = [&]() {
        const auto& um = partDoc_->undoManager();
        statusLbl->setText(um.isRecording()
            ? QString("<b style='color:#DC2626;'>● 正在实时录制建模操作... (已捕获 %1 步)</b>").arg(um.recordedActions().size())
            : QString("<b style='color:%2;'>⏹ 当前待机 — 缓冲区共有 %1 条可回放自动化事务</b>").arg(um.recordedActions().size())
                .arg(ds::palette(themeMode_).accentText.name()));
        table->setRowCount(0);
        const auto& acts = um.recordedActions();
        for (int i = 0; i < static_cast<int>(acts.size()); ++i) {
            table->insertRow(i);
            table->setItem(i, 0, new QTableWidgetItem(QString::number(i + 1)));
            table->setItem(i, 1, new QTableWidgetItem(QString::fromStdString(acts[static_cast<std::size_t>(i)].commandId)));
            table->setItem(i, 2, new QTableWidgetItem(QString::fromStdString(acts[static_cast<std::size_t>(i)].parametersJson)));
        }
    };
    refreshJournalUi();

    connect(startBtn, &QPushButton::clicked, &dlg, [&]() {
        partDoc_->undoManager().startRecording();
        refreshJournalUi();
    });
    connect(stopBtn, &QPushButton::clicked, &dlg, [&]() {
        partDoc_->undoManager().stopRecording();
        refreshJournalUi();
    });
    connect(saveBtn, &QPushButton::clicked, &dlg, [&]() {
        const QString p = QFileDialog::getSaveFileName(&dlg, "保存自动化宏日志", "ugnx_macro.json", "JSON 宏脚本 (*.json)");
        if (!p.isEmpty()) partDoc_->undoManager().saveJournalToFile(p.toStdString());
    });
    connect(loadBtn, &QPushButton::clicked, &dlg, [&]() {
        const QString p = QFileDialog::getOpenFileName(&dlg, "加载自动化宏日志", "", "JSON 宏脚本 (*.json)");
        if (!p.isEmpty() && partDoc_->undoManager().loadJournalFromFile(p.toStdString())) {
            refreshJournalUi();
        }
    });
    connect(stepBtn, &QPushButton::clicked, &dlg, [&]() {
        const int row = std::max(0, table->currentRow());
        const auto acts = partDoc_->undoManager().recordedActions();
        if (row >= 0 && row < static_cast<int>(acts.size())) {
            const bool prevSup = suppressPromptsForTests_;
            suppressPromptsForTests_ = true;
            executeCommand(QString::fromStdString(acts[static_cast<std::size_t>(row)].commandId));
            if (blockUiPanel_->isCommandActive() && !isNonFeatureInteractivePanelCmd(blockUiPanel_->activeCommandId())) {
                onBlockUiCommit(false);
            }
            suppressPromptsForTests_ = prevSup;
            if (row + 1 < table->rowCount()) table->selectRow(row + 1);
        }
    });
    connect(replayBtn, &QPushButton::clicked, &dlg, [&]() {
        const auto acts = partDoc_->undoManager().recordedActions();
        const bool wasRec = partDoc_->undoManager().isRecording();
        partDoc_->undoManager().stopRecording();
        const bool prevSup = suppressPromptsForTests_;
        suppressPromptsForTests_ = true;
        for (const auto& act : acts) {
            executeCommand(QString::fromStdString(act.commandId));
            if (blockUiPanel_->isCommandActive() && !isNonFeatureInteractivePanelCmd(blockUiPanel_->activeCommandId())) {
                onBlockUiCommit(false);
            }
        }
        suppressPromptsForTests_ = prevSup;
        if (wasRec) partDoc_->undoManager().startRecording();
        refreshAllNavigatorsAndViewport(true);
    });

    auto* bb = new QDialogButtonBox(QDialogButtonBox::Close, &dlg);
    connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::accept);
    root->addWidget(bb);
    dlg.exec();
}

void MainWindow::openStandardPartConfiguratorDialog(const QString& initialCmdId) {
    struct KindEntry { StandardPartKind kind; const char* cmd; const char* nameZh; };
    const std::vector<KindEntry> kKinds = {
        {StandardPartKind::HexBolt_GB5783,          "UG_REUSE_HEX_BOLT",        "GB/T 5783 外六角头螺栓"},
        {StandardPartKind::SocketCapScrew_GB70,     "UG_REUSE_SOCKET_SCREW",    "GB/T 70.1 内六角圆柱头螺钉"},
        {StandardPartKind::CountersunkScrew_GB70_3, "UG_REUSE_CSINK_SCREW",     "GB/T 70.3 内六角90°沉头螺钉"},
        {StandardPartKind::HexNut_GB6170,           "UG_REUSE_HEX_NUT",         "GB/T 6170 I型六角螺母"},
        {StandardPartKind::FlatWasher_GB97,         "UG_REUSE_FLAT_WASHER",     "GB/T 97.1 标准平垫圈"},
        {StandardPartKind::SpringWasher_GB93,       "UG_REUSE_SPRING_WASHER",   "GB/T 93 标准型弹簧垫圈"},
        {StandardPartKind::CylindricalPin_GB119,    "UG_REUSE_CYL_PIN",         "GB/T 119.1 圆柱定位销"},
        {StandardPartKind::FlatKey_GB1096,          "UG_REUSE_FLAT_KEY",        "GB/T 1096 普通A型圆头平键"},
        {StandardPartKind::RetainingRing_GB894,     "UG_REUSE_RETAINING_RING",  "GB/T 894 轴用弹性挡圈 (卡簧)"},
        {StandardPartKind::DeepGrooveBearing_GB276, "UG_REUSE_BEARING",         "GB/T 276 深沟球轴承 (6000~6310)"},
        {StandardPartKind::InvoluteSpurGear,        "UG_REUSE_SPUR_GEAR",       "标准渐开线直齿/斜齿圆柱齿轮"},
        {StandardPartKind::StructuralProfileBeam,   "UG_REUSE_STRUCTURAL_BEAM", "GB/T 706 型钢与工业铝型材"},
    };

    int initIdx = 0;
    for (int i = 0; i < static_cast<int>(kKinds.size()); ++i) {
        if (initialCmdId.compare(QLatin1String(kKinds[static_cast<std::size_t>(i)].cmd), Qt::CaseInsensitive) == 0) {
            initIdx = i;
            break;
        }
    }

    StandardPartParams sp;
    sp.kind = kKinds[static_cast<std::size_t>(initIdx)].kind;
    if (sp.kind == StandardPartKind::DeepGrooveBearing_GB276) {
        sp.standardCode = "6204";
        const auto b = StandardsDb::findBearing("6204");
        sp.innerBoreMm = b.innerBoreMm; sp.outerDiaMm = b.outerDiaMm; sp.widthMm = b.widthMm;
    } else if (sp.kind == StandardPartKind::StructuralProfileBeam) {
        sp.standardCode = "4040铝型材";
        sp.lengthMm = 180.0;
    } else if (sp.kind == StandardPartKind::FlatKey_GB1096 || sp.kind == StandardPartKind::RetainingRing_GB894) {
        sp.nominalDiaMm = 20.0;
        sp.lengthMm = 32.0;
    } else {
        sp.standardCode = "M8";
        sp.nominalDiaMm = 8.0;
        sp.lengthMm = 30.0;
    }

    auto commitGeneratedPart = [&](const StandardPartParams& params, bool addIntoAssy) {
        auto stdPart = ReuseLibrary::generateStandardPart(params);
        if (!stdPart || !stdPart->primarySolidBody()) {
            setStatusPrompt("标准件生成失败，请检查规格和尺寸。");
            return;
        }
        if (addIntoAssy) {
            if (currentWorkbench_ != AppWorkbench::Assemblies) switchWorkbench(AppWorkbench::Assemblies);
            assyDoc_->pushUndoMark("装入标准件");
            const double offset = static_cast<double>(assyDoc_->components().size()) * 48.0;
            if (!assyDoc_->addComponent(stdPart, stdPart->partName(), RigidTransform::translation({offset, 0.0, 0.0}))) {
                setStatusPrompt("装入标准件失败。");
                return;
            }
            refreshAllNavigatorsAndViewport(true);
        } else {
            const int index = static_cast<int>(openParts_.size());
            openParts_.push_back(stdPart);
            appendTab({{}, stdPart->partName(), WorkspaceTabKind::Part, index});
            viewport3D_->setWcsFrame(stdPart->wcs());
        }
        markTabDirty(activeDocTabIndex_);
        setStatusPrompt(
            QStringLiteral("✓ 已生成三维标准件 %1").arg(QString::fromStdString(stdPart->partName())));
    };

    if (suppressPromptsForTests_) {
        commitGeneratedPart(sp, currentWorkbench_ == AppWorkbench::Assemblies);
        return;
    }

    QDialog dlg(this);
    dlg.setWindowTitle("GB/ISO 国家标准件参数化配置器 (全12类 · StandardsDb 精确查表)");
    dlg.resize(520, 480);
    auto* form = new QFormLayout(&dlg);

    auto* kindCb = new QComboBox(&dlg);
    for (const auto& k : kKinds) kindCb->addItem(QString::fromUtf8(k.nameZh));
    kindCb->setCurrentIndex(initIdx);
    form->addRow("标准件大类:", kindCb);

    auto* threadCb = new QComboBox(&dlg);
    for (const auto& t : StandardsDb::allThreads()) threadCb->addItem(QString::fromStdString(t.designation));
    const int m8Idx = threadCb->findText("M8");
    if (m8Idx >= 0) threadCb->setCurrentIndex(m8Idx);
    form->addRow("螺纹规格 (M1~M48/G):", threadCb);

    auto* brgCb = new QComboBox(&dlg);
    for (const auto& b : StandardsDb::allBearings()) {
        brgCb->addItem(
            QString("%1 (d=%2 × D=%3 × B=%4 mm)")
                .arg(QString::fromStdString(b.code))
                .arg(b.innerBoreMm).arg(b.outerDiaMm).arg(b.widthMm),
            QString::fromStdString(b.code));
    }
    const int b6204 = brgCb->findData("6204");
    if (b6204 >= 0) brgCb->setCurrentIndex(b6204);
    form->addRow("轴承代号 (GB/T 276):", brgCb);

    auto* profCb = new QComboBox(&dlg);
    for (const auto& pr : StandardsDb::allStructuralProfiles()) {
        profCb->addItem(
            QString("%1 (%2×%3 mm)")
                .arg(QString::fromStdString(pr.code))
                .arg(pr.heightMm).arg(pr.widthMm),
            QString::fromStdString(pr.code));
    }
    form->addRow("型钢 / 铝型材截面:", profCb);

    auto* diaSpin = new QDoubleSpinBox(&dlg);
    diaSpin->setDecimals(3);
    diaSpin->setRange(1.0, 160.0);
    diaSpin->setValue(8.0);
    diaSpin->setSuffix(" mm");
    form->addRow("公称直径 / 轴径 d:", diaSpin);

    auto* lenSpin = new QDoubleSpinBox(&dlg);
    lenSpin->setRange(4.0, 2000.0);
    lenSpin->setValue(30.0);
    lenSpin->setSuffix(" mm");
    form->addRow("公称长度 L (杆长/键长/型材长):", lenSpin);

    auto* modSpin = new QDoubleSpinBox(&dlg);
    modSpin->setRange(0.5, 25.0);
    modSpin->setValue(2.5);
    modSpin->setSuffix(" mm");
    form->addRow("齿轮模数 m:", modSpin);

    auto* teethSpin = new QSpinBox(&dlg);
    teethSpin->setRange(8, 160);
    teethSpin->setValue(24);
    form->addRow("齿轮齿数 z:", teethSpin);

    auto* faceWSpin = new QDoubleSpinBox(&dlg);
    faceWSpin->setRange(3.0, 200.0);
    faceWSpin->setValue(18.0);
    faceWSpin->setSuffix(" mm");
    form->addRow("齿轮齿宽 B:", faceWSpin);

    auto* boreSpin = new QDoubleSpinBox(&dlg);
    boreSpin->setRange(4.0, 120.0);
    boreSpin->setValue(16.0);
    boreSpin->setSuffix(" mm");
    form->addRow("齿轮轴孔直径:", boreSpin);

    auto* helixSpin = new QDoubleSpinBox(&dlg);
    helixSpin->setRange(-45.0, 45.0);
    helixSpin->setValue(0.0);
    helixSpin->setSuffix(" deg");
    form->addRow("齿轮螺旋角 β (0=直齿):", helixSpin);

    auto* keywayChk = new QCheckBox("自动按 GB/T 1096 切削轮毂键槽", &dlg);
    keywayChk->setChecked(true);
    form->addRow("", keywayChk);

    auto* targetCb = new QComboBox(&dlg);
    targetCb->addItems({"打开为当前建模零件", "装入当前装配总成 (Assembly)"});
    targetCb->setCurrentIndex(currentWorkbench_ == AppWorkbench::Assemblies ? 1 : 0);
    form->addRow("生成目标位置:", targetCb);

    auto* stdReadout = new QLabel(&dlg);
    stdReadout->setWordWrap(true);
    const auto p = ds::palette(themeMode_);
    stdReadout->setStyleSheet(QStringLiteral("background:%1; color:%2; padding:6px; border:1px solid %3; border-radius:4px;")
        .arg(p.accentSubtle.name(), p.accentText.name(), ds::mix(p.accentSubtle, p.focusRing, 0.35).name()));
    form->addRow(stdReadout);

    auto updateReadout = [&]() {
        const StandardPartKind curKind = kKinds[static_cast<std::size_t>(kindCb->currentIndex())].kind;
        if (curKind == StandardPartKind::DeepGrooveBearing_GB276) {
            const auto b = StandardsDb::findBearing(brgCb->currentData().toString().toStdString());
            stdReadout->setText(QString("GB/T 276 轴承 %1: 内径 d=%2 mm, 外径 D=%3 mm, 宽度 B=%4 mm, 倒角 r_min=%5 mm")
                .arg(QString::fromStdString(b.code)).arg(b.innerBoreMm).arg(b.outerDiaMm).arg(b.widthMm).arg(b.chamferRminMm));
        } else if (curKind == StandardPartKind::FlatKey_GB1096) {
            const auto kw = StandardsDb::findFlatKeyGB1096(diaSpin->value());
            stdReadout->setText(QString("GB/T 1096 平键查表 (轴径 %1 mm): 键宽 b=%2 × 键高 h=%3 mm, 轴槽深 t1=%4, 毂槽深 t2=%5")
                .arg(diaSpin->value()).arg(kw.keyWidthBMm).arg(kw.keyHeightHMm).arg(kw.shaftGrooveDepthT1Mm).arg(kw.hubGrooveDepthT2Mm));
        } else if (curKind == StandardPartKind::StructuralProfileBeam) {
            const auto pr = StandardsDb::findStructuralProfile(profCb->currentData().toString().toStdString());
            stdReadout->setText(QString("截面规格 %1: H=%2 × W=%3 mm, 腹板厚=%4 mm, 翼缘厚=%5 mm")
                .arg(QString::fromStdString(pr.code)).arg(pr.heightMm).arg(pr.widthMm).arg(pr.webThicknessMm).arg(pr.flangeThicknessMm));
        } else {
            const auto th = StandardsDb::lookupThreadSpec(threadCb->currentText().toStdString());
            if (th.designation.empty()) {
                stdReadout->setText("非表列直径，将按相近规格估算尺寸。");
                return;
            }
            if (curKind == StandardPartKind::CountersunkScrew_GB70_3) {
                const auto head = th.countersunkHeadDiaMm > 0
                    ? QString("螺钉头部 Φ%1 × %2 mm").arg(th.countersunkHeadDiaMm).arg(th.countersunkHeadHeightMm)
                    : QString("头部直径估算为 Φ%1 mm").arg(2.0 * th.nominalDiaMm);
                stdReadout->setText(QString("%1 · 螺距 %2 mm，%3，建议埋头孔 Φ%4 mm")
                    .arg(QString::fromStdString(th.designation)).arg(th.pitchMm).arg(head).arg(th.csinkDia90Mm));
                return;
            }
            stdReadout->setText(QString("螺纹规格 %1 · d=%2 mm, P=%3 mm, 对边宽 s=%4 mm, 圆柱头沉孔 Φ%5×%6 mm")
                .arg(QString::fromStdString(th.designation)).arg(th.nominalDiaMm).arg(th.pitchMm)
                .arg(th.hexAcrossFlatsMm).arg(th.cboreDiaSocketMm).arg(th.cboreDepthSocketMm));
        }
    };

    connect(threadCb, &QComboBox::currentTextChanged, &dlg, [&](const QString& txt) {
        const auto th = StandardsDb::findThread(txt.toStdString());
        diaSpin->setValue(th.nominalDiaMm);
        updateReadout();
    });
    connect(kindCb, QOverload<int>::of(&QComboBox::currentIndexChanged), &dlg, [&](int) { updateReadout(); });
    connect(brgCb, QOverload<int>::of(&QComboBox::currentIndexChanged), &dlg, [&](int) { updateReadout(); });
    connect(profCb, QOverload<int>::of(&QComboBox::currentIndexChanged), &dlg, [&](int) { updateReadout(); });
    connect(diaSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), &dlg, [&](double diameter) {
        // A typed diameter must not be overridden by a stale M8 preset on OK.
        const auto selected = StandardsDb::lookupThreadSpec(threadCb->currentText().toStdString());
        if (selected.designation.empty() || selected.nominalDiaMm != diameter) {
            const auto spec = StandardsDb::lookupThreadSpec("M" + threadNumber(diameter).toStdString());
            QSignalBlocker guard(threadCb);
            threadCb->setCurrentIndex(threadCb->findText(QString::fromStdString(spec.designation)));
        }
        updateReadout();
    });
    updateReadout();

    auto* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);
    connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    form->addRow(bb);

    const auto sourceTab = activeDocTabIndex_ >= 0 ? docTabs_[activeDocTabIndex_].tabId : std::string{};
    if (dlg.exec() != QDialog::Accepted) return;
    if (!sourceTab.empty() && (activeDocTabIndex_ < 0 || docTabs_[activeDocTabIndex_].tabId != sourceTab)) return;

    sp.kind = kKinds[static_cast<std::size_t>(kindCb->currentIndex())].kind;
    sp.nominalDiaMm = diaSpin->value();
    sp.lengthMm = lenSpin->value();
    sp.gearModuleMm = modSpin->value();
    sp.gearTeeth = teethSpin->value();
    sp.gearFaceWidthMm = faceWSpin->value();
    sp.gearShaftBoreMm = boreSpin->value();
    sp.helixAngleDeg = helixSpin->value();
    sp.includeKeyway = keywayChk->isChecked();

    if (sp.kind == StandardPartKind::DeepGrooveBearing_GB276) {
        sp.standardCode = brgCb->currentData().toString().toStdString();
        const auto b = StandardsDb::findBearing(sp.standardCode);
        sp.innerBoreMm = b.innerBoreMm;
        sp.outerDiaMm = b.outerDiaMm;
        sp.widthMm = b.widthMm;
    } else if (sp.kind == StandardPartKind::StructuralProfileBeam) {
        sp.standardCode = profCb->currentData().toString().toStdString();
    } else {
        sp.standardCode = threadCb->currentText().toStdString();
    }

    commitGeneratedPart(sp, targetCb->currentIndex() == 1);
}

// ============================================================================
// Unified Command Dispatcher — 100% Interactive Coverage of ALL 98+ Commands!
// ============================================================================
void MainWindow::executeCommand(const QString& commandId) {
    (void)executeCommandHandled(commandId);
}

void MainWindow::deleteSelection() {
    const auto refs = viewport3D_->currentSelection();
    if (currentWorkbench_ == AppWorkbench::Assemblies) {
        std::set<SafeTag> components;
        for (const auto& ref : refs) if (ref.componentInstanceTag) components.insert(ref.componentInstanceTag);
        if (components.empty() && assyNavTree_->currentItem() && assyNavTree_->currentItem()->isSelected())
            components.insert(assyNavTree_->currentItem()->data(0, Qt::UserRole).toULongLong());
        std::erase_if(components, [this](SafeTag tag) { return !assyDoc_->findComponent(tag); });
        if (!components.empty()) {
            assyDoc_->pushUndoMark("删除组件");
            for (auto tag : components)
                if (assyDoc_->removeComponent(tag)) markTabDirty(activeDocTabIndex_);
            updateDrawingSheetsForPart();
            viewport3D_->clearSelection();
            refreshAllNavigatorsAndViewport();
        }
        return;
    }
    std::set<SafeTag> remove;
    std::map<SafeTag, std::map<int, TopoRef>> faces;
    for (const auto& ref : refs) {
        if (ref.componentInstanceTag) continue;
        const auto* body = referencedBody(*partDoc_, ref);
        if (!body) { if (ref.bodyFeatureTag) remove.insert(ref.bodyFeatureTag); continue; }
        if (ref.kind == SubshapeKind::Face && !body->isSheet && !body->isCurve) {
            const int index = body->brep.resolveFaceRef(ref);
            if (index > 0) faces[body->bodyTag].emplace(index, ref);
        } else if (body->isCurve || ref.kind == SubshapeKind::Solid || ref.kind == SubshapeKind::Shell) {
            remove.insert(body->ownerFeatureTag);
        }
    }
    if (refs.empty() && partNavTree_->currentItem() && partNavTree_->currentItem()->isSelected()) {
        const auto* item = partNavTree_->currentItem();
        const auto* body = partDoc_->findBody(item->data(0, kRoleBodyTag).toULongLong());
        remove.insert(body ? body->ownerFeatureTag : item->data(0, kRoleFeatureTag).toULongLong());
    }
    std::vector<FeatureRecord> heals;
    for (const auto& [tag, selected] : faces) {
        const auto* b = partDoc_->findBody(tag);
        if (remove.count(b->ownerFeatureTag)) continue;
        if (selected.size() == static_cast<size_t>(b->brep.faceCount())) {
            remove.insert(b->ownerFeatureTag);
            continue;
        }
        FeatureRecord f;
        f.kind = FeatureKind::SyncDeleteFace;
        f.name = "删除面并愈合";
        f.parentTags = {b->ownerFeatureTag};
        f.paramsJson = json{{"targetBodyTag", tag}}.dump();
        for (const auto& [index, ref] : selected) f.topoRefs.push_back(ref);
        heals.push_back(std::move(f));
    }
    std::erase_if(remove, [&](SafeTag tag) {
        const auto* f = partDoc_->findFeature(tag);
        return !f || f->timestampOrder <= 0;
    });
    if (remove.empty() && heals.empty()) { setStatusPrompt("请选择要删除的对象"); return; }
    if (viewport3D_->isInSketchTask()) switchWorkbench(AppWorkbench::Modeling);
    partDoc_->pushUndoMark("删除所选对象");
    for (auto tag : remove) partDoc_->deleteFeature(tag, false);
    for (auto& f : heals) partDoc_->addFeature(std::move(f), false);
    std::string error;
    if (regeneratePart(&error) != ErrorCode::Ok) {
        partDoc_->performUndo();
        setStatusPrompt(QString::fromStdString(error));
    } else {
        markTabDirty(activeDocTabIndex_);
    }
    viewport3D_->clearSelection();
    refreshAllNavigatorsAndViewport();
}

void MainWindow::editObjectDisplay() {
    std::map<std::pair<PartDocument*, SafeTag>, std::set<int>> targets;
    bool hasFaces = false;
    for (const auto& ref : viewport3D_->currentSelection()) {
        auto* part = partDoc_.get();
        if (ref.componentInstanceTag) {
            const auto* c = assyDoc_->findComponent(ref.componentInstanceTag);
            if (!c || !c->part) continue;
            part = c->part.get();
        }
        const auto* b = referencedBody(*part, ref);
        auto tag = b ? b->bodyTag : ref.bodyFeatureTag;
        const auto& props = part->layers().allObjectProps();
        if (b && !props.contains(tag) && props.contains(b->ownerFeatureTag)) tag = b->ownerFeatureTag;
        if (!tag) continue;
        if (ref.kind == SubshapeKind::Face) {
            if (!b) continue;
            const int i = b->brep.resolveFaceRef(ref);
            if (i < 1 || i > b->brep.faceCount()) continue;
            targets[{part, tag}].insert(i);
            hasFaces = true;
        } else targets[{part, tag}];
    }
    if (viewport3D_->currentSelection().empty() && partNavTree_->currentItem()) {
        auto* item = partNavTree_->currentItem();
        auto tag = item->data(0, kRoleBodyTag).toULongLong();
        if (!tag) tag = item->data(0, kRoleFeatureTag).toULongLong();
        if (tag) targets[{partDoc_.get(), tag}];
    }
    if (targets.empty()) { setStatusPrompt("请选择要编辑显示的面或对象"); return; }
    const auto [part, tag] = targets.begin()->first;
    const auto first = part->layers().objectProps(tag);
    QColor color = suppressPromptsForTests_ ? QColor(150, 128, 98) : QColor::fromRgbF(first.color.r, first.color.g, first.color.b);
    QDialog dlg(this);
    dlg.setWindowTitle("编辑对象与单面显示");
    QFormLayout form(&dlg);
    QComboBox scope;
    if (hasFaces) scope.addItem("仅所选表面", true);
    scope.addItem("整个所属实体", false);
    form.addRow("着色范围", &scope);
    QPushButton choose(color.name());
    connect(&choose, &QPushButton::clicked, &dlg, [&] {
        auto picked = QColorDialog::getColor(color, &dlg, "对象颜色");
        if (picked.isValid()) { color = picked; choose.setText(color.name()); }
    });
    form.addRow("颜色", &choose);
    QSpinBox opacity, width, layer;
    opacity.setRange(0, 90); opacity.setValue(first.translucencyPercent); opacity.setSuffix("%");
    width.setRange(1, 3); width.setValue(first.lineWidth);
    layer.setRange(1, 256); layer.setValue(first.layer);
    form.addRow("半透明度", &opacity);
    form.addRow("线宽", &width);
    form.addRow("图层", &layer);
    bool clear = false;
    auto* clearBtn = new QPushButton("清除单面独立涂色", &dlg);
    form.addRow(clearBtn);
    connect(clearBtn, &QPushButton::clicked, &dlg, [&] { clear = true; dlg.accept(); });
    QDialogButtonBox buttons(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    form.addRow(&buttons);
    connect(&buttons, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    connect(&buttons, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    if (!suppressPromptsForTests_ && dlg.exec() != QDialog::Accepted) return;
    const ColorRgba chosen = ColorRgba::fromRgb8(color.red(), color.green(), color.blue());
    PartDocument* last = nullptr;
    for (const auto& [key, faces] : targets) {
        auto& layers = key.first->layers();
        if (clear) {
            // Never expand a face selection to all faces, including in a mixed selection.
            if (hasFaces && faces.empty()) continue;
            const auto colors = layers.objectProps(key.second).faceColors;
            if (colors.empty() || (!faces.empty() && std::none_of(faces.begin(), faces.end(),
                [&](int i) { return colors.contains(i); }))) continue;
        }
        if (last != key.first) { last = key.first; last->pushUndoMark("编辑对象显示"); }
        if (clear) {
            if (faces.empty()) layers.clearFaceColors(key.second);
            else for (int faceIndex : faces) layers.clearSingleFaceColor(key.second, faceIndex);
            continue;
        }
        auto props = layers.objectProps(key.second);
        if (!scope.currentData().toBool()) { props.color = chosen; props.hasCustomColor = true; }
        if (opacity.value() != first.translucencyPercent) props.translucencyPercent = opacity.value();
        if (width.value() != first.lineWidth) props.lineWidth = width.value();
        if (layer.value() != first.layer) props.layer = layer.value();
        layers.setObjectProps(key.second, props);
        if (scope.currentData().toBool()) for (int i : faces) layers.setFaceColor(key.second, i, chosen);
    }
    if (last) markTabDirty(activeDocTabIndex_);
    refreshAllNavigatorsAndViewport();
}

void MainWindow::showHideByType() {
    QDialog dialog(this);
    dialog.setWindowTitle("按类别显示和隐藏");
    QGridLayout layout(&dialog);
    const QStringList labels{"实体 Solid Bodies", "片体 Sheet Bodies", "三维曲线 Curves", "草图 Sketches",
                             "基准 Datums", "三维标注 PMI", "全部 All"};
    auto setVisible = [&](int kind, bool visible) {
        auto& layers = partDoc_->layers();
        const char* categories[] = {"SOLIDS", "SURFACES", "CURVES", "SKETCHES", "DATUMS", "PMI"};
        if (kind < 6) layers.setCategoryVisibility(categories[kind], visible);
        else for (const auto& c : layers.categories()) layers.setCategoryVisibility(c.name, visible);
        std::vector<SafeTag> tags;
        for (const auto& b : partDoc_->activeBodies()) {
            const int type = b.isCurve ? 2 : b.isSheet ? 1 : 0;
            if (kind == type || kind == 6) tags.push_back(b.bodyTag);
        }
        if (kind == 3 || kind == 6)
            for (const auto& f : partDoc_->features()) if (f.ownedSketch) tags.push_back(f.tag);
        if (kind == 4 || kind == 6) for (const auto& d : partDoc_->activeDatums()) tags.push_back(d.featureTag);
        if (kind == 5 || kind == 6)
            for (auto& p : partDoc_->pmiAnnotations()) { p.visible = visible; tags.push_back(p.id); }
        if (visible) layers.showObjects(tags);
        else layers.hideObjects(tags);
        refreshAllNavigatorsAndViewport();
    };
    for (int i = 0; i < labels.size(); ++i) {
        layout.addWidget(new QLabel(labels[i], &dialog), i, 0);
        for (int j = 0; j < 2; ++j) {
            auto* b = new QPushButton(j ? "− 隐藏" : "+ 显示", &dialog);
            layout.addWidget(b, i, j + 1);
            connect(b, &QPushButton::clicked, &dialog, [&, i, j] { setVisible(i, j == 0); });
        }
    }
    if (!suppressPromptsForTests_) dialog.exec();
    else setStatusPrompt(labels.join(" / "));
}

void MainWindow::showTextReport(const QString& title, const QString& text) {
    if (suppressPromptsForTests_) { setStatusPrompt(text); return; }
    showTextReportDialog(this, title, text);
}

void MainWindow::showObjectReport(bool historyOnly) {
    QString report;
    QTextStream out(&report);
    out.setRealNumberPrecision(10);
    auto xyz = [](const Vec3& v) { return QString("(%1, %2, %3)").arg(v.x, 0, 'g', 10).arg(v.y, 0, 'g', 10).arg(v.z, 0, 'g', 10); };
    auto refs = viewport3D_->currentSelection();
    if (refs.empty() && currentWorkbench_ == AppWorkbench::Assemblies && assyNavTree_->currentItem()) {
        TopoRef ref;
        ref.kind = SubshapeKind::Solid;
        ref.componentInstanceTag = assyNavTree_->currentItem()->data(0, Qt::UserRole).toULongLong();
        if (ref.componentInstanceTag) refs.push_back(ref);
    }
    if (historyOnly || refs.empty()) {
        out << "零件 " << QString::fromStdString(partDoc_->partName()) << "\n特征历史\n";
        for (const auto& f : partDoc_->features()) {
            out << f.timestampOrder << "  #" << f.tag << "  " << QString::fromStdString(f.name);
            if (f.suppressed) out << "  已抑制";
            if (f.failed) out << "  " << QString::fromStdString(f.errorMessage);
            out << "\n";
            if (historyOnly && !f.paramsJson.empty()) out << "    " << QString::fromStdString(f.paramsJson) << "\n";
        }
        out << "\n表达式\n";
        for (const auto& e : partDoc_->expressions().allEntries())
            out << QString::fromStdString(e.name + " = " + e.formula) << "  [" << e.cachedValue << "]\n";
    } else {
        for (const auto& ref : refs) {
            if (!ref.sceneBodyTag && !ref.componentInstanceTag) {
                const auto& datums = partDoc_->activeDatums();
                const auto it = std::find_if(datums.begin(), datums.end(), [&](const auto& d) { return d.featureTag == ref.bodyFeatureTag; });
                if (it != datums.end()) {
                    out << QString::fromStdString(it->name) << "  #" << it->featureTag << "\n"
                        << "原点 " << xyz(it->csys.origin) << " mm\nX " << xyz(it->csys.xAxis)
                        << "  Y " << xyz(it->csys.yAxis) << "  Z " << xyz(it->csys.zAxis) << "\n\n";
                    continue;
                }
            }
            const auto ctx = resolveEntityContext(ref, *partDoc_, assyDoc_.get(), currentWorkbench_);
            const auto& xf = ctx.worldXf;
            out << QString::fromStdString(ctx.ownerName) << "  #" << ctx.sceneBodyTag << "\n";
            if (ref.componentInstanceTag) {
                out << "组件 #" << ref.componentInstanceTag << "  世界变换 (4×4)\n";
                const double t[] = {xf.trans.x, xf.trans.y, xf.trans.z};
                for (int r = 0; r < 3; ++r)
                    out << xf.rot[r*3] << "  " << xf.rot[r*3+1] << "  " << xf.rot[r*3+2] << "  " << t[r] << "\n";
                out << "0  0  0  1\n";
            }
            if (ref.hasExactPickPoint) out << "拾取坐标 " << xyz(ref.exactPickPoint) << " mm\n";
            if (!ctx.body) continue;
            const auto& b = *ctx.body;
            if (ref.kind == SubshapeKind::Face) {
                const int i = b.resolveFaceRef(ref);
                if (i > 0 && i <= b.faceCount()) {
                    const auto f = b.inspectFace(i);
                    out << "面 #" << i << "  面积 " << f.areaMm2 << " mm²  半径 " << f.radius << " mm\n"
                        << "形心 " << xyz(xf.applyPoint(f.centroid)) << "  法向 " << xyz(xf.applyVector(f.outwardNormal)) << "\n";
                }
            } else if (ref.kind == SubshapeKind::Edge) {
                const auto i = b.resolveEdgeRef(ref);
                if (i > 0 && i <= b.edgeCount()) {
                    const auto e = b.inspectEdge(i);
                    out << "边 #" << i << "  长度 " << e.lengthMm << " mm  半径 " << e.radius << " mm\n"
                        << "端点 " << xyz(xf.applyPoint(e.startPt)) << " → " << xyz(xf.applyPoint(e.endPt)) << "\n";
                }
            } else if (ref.kind == SubshapeKind::Vertex) {
                const int i = b.resolveVertexRef(ref);
                if (i > 0 && i <= b.vertexCount()) out << "顶点 #" << i << "  " << xyz(xf.applyPoint(b.vertexPoint(i))) << " mm\n";
            }
            const auto bb = ref.componentInstanceTag ? b.transformed(xf).boundingBox() : b.boundingBox();
            const auto mp = AnalysisOps::computeMassProperties(b, ctx.material);
            out << "包围盒 " << xyz(bb.minPt) << " → " << xyz(bb.maxPt) << " mm\n"
                << "体积 " << mp.volumeMm3 << " mm³  质量 " << mp.massKg << " kg  质心 "
                << xyz(xf.applyPoint(mp.centerOfGravity)) << " mm\n\n";
        }
    }
    showTextReport(historyOnly ? "特征树与表达式完整报表" : "对象与拓扑工程信息", report);
}

void MainWindow::editPreferences(bool visualization) {
    QDialog dialog(this);
    dialog.setWindowTitle(visualization ? "背景与可视化首选项" : "用户界面与鼠标导航首选项");
    QFormLayout form(&dialog);
    QComboBox theme, units, style;
    theme.addItems({"浅色背景", "暗色背景"});
    theme.setCurrentIndex(themeMode_ == ThemeMode::HorizonDark);
    form.addRow("主题与背景", &theme);
    for (int i = 0; i < styleCombo_->count(); ++i) style.addItem(styleCombo_->itemText(i), styleCombo_->itemData(i));
    style.setCurrentIndex(style.findData(static_cast<int>(viewport3D_->renderStyle())));
    form.addRow("视觉样式", &style);
    QCheckBox rotate("绕光标旋转"), invert("反转滚轮缩放方向"), ortho("平行正交投影"), section("默认启用动态截面");
    QCheckBox trackpad(QStringLiteral("触摸板模式（双指按压/右键拖动平移视图）"));
    trackpad.setChecked(viewport3D_->isTrackpadNavigationMode());
    QCheckBox cursorBadge(QStringLiteral("显示光标旁的选择提示"));
    cursorBadge.setChecked(QSettings(QSettings::defaultFormat(), QSettings::UserScope, "UGNXStudio", "Studio4").value("ui/cursorBadge", true).toBool());
    rotate.setChecked(viewport3D_->rotateAboutCursor());
    invert.setChecked(viewport3D_->isWheelZoomInverted());
    ortho.setChecked(viewport3D_->isOrthographicProjection());
    section.setChecked(defaultSection_);
    units.addItems({"毫米 / 克 / 秒", "英寸 / 磅 / 秒"});
    units.setCurrentIndex(static_cast<int>(defaultUnits_));
    QDoubleSpinBox grid;
    grid.setRange(0, 1000);
    grid.setDecimals(3);
    grid.setValue(gridSpacingMm_);
    grid.setSpecialValueText("关闭");
    grid.setSuffix(" mm");
    if (!visualization) {
        form.addRow(&cursorBadge);
        form.addRow(&rotate);
        form.addRow(&invert);
        form.addRow(&trackpad);
        form.addRow("新建零件单位", &units);
    }
    form.addRow(&ortho);
    form.addRow("动态移动捕捉网格", &grid);
    form.addRow(&section);
    QDialogButtonBox buttons(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    connect(&buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(&buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    form.addRow(&buttons);
    if (!suppressPromptsForTests_ && dialog.exec() != QDialog::Accepted) return;
    if (theme.currentIndex() != static_cast<int>(themeMode_ == ThemeMode::HorizonDark)) executeCommand("UG_UI_THEME_TOGGLE");
    viewport3D_->setCursorBadgeEnabled(cursorBadge.isChecked());
    viewport3D_->setWheelZoomInverted(invert.isChecked());
    viewport3D_->setTrackpadNavigationMode(trackpad.isChecked());
    viewport3D_->setRotateAboutCursor(rotate.isChecked());
    viewport3D_->setOrthographicProjection(ortho.isChecked());
    setDisplayStyle(static_cast<RenderStyleMode>(style.currentData().toInt()));
    defaultUnits_ = static_cast<UnitSystem>(units.currentIndex());
    gridSpacingMm_ = grid.value();
    defaultSection_ = section.isChecked();
    sectionCheck_->setChecked(defaultSection_);
    viewport3D_->setDynamicSectionEnabled(defaultSection_, viewport3D_->sectionPlane());
    if (!suppressPromptsForTests_) {
        QSettings prefs(QSettings::defaultFormat(), QSettings::UserScope, "UGNXStudio", "Studio4");
        prefs.setValue("ui/darkTheme", themeMode_ == ThemeMode::HorizonDark);
        prefs.setValue("ui/cursorBadge", cursorBadge.isChecked());
        prefs.setValue("mouse/rotateAboutCursor", rotate.isChecked());
        prefs.setValue("mouse/invertWheelZoom", invert.isChecked());
        prefs.setValue("mouse/trackpadMode", trackpad.isChecked());
        prefs.setValue("view/orthographic", ortho.isChecked());
        prefs.setValue("view/defaultSection", defaultSection_);
        prefs.setValue("model/inchUnits", defaultUnits_ == UnitSystem::InchPoundSecond);
        prefs.setValue("model/moveGridMm", gridSpacingMm_);
    }
}


ErrorCode MainWindow::regeneratePart(std::string* error) {
    const auto result=partDoc_->regenerateAll(error);
    syncPinnedRevision();
    return result;
}

void MainWindow::syncPinnedRevision() {
    const auto* primary=partDoc_->primarySolidBody();
    const auto revision=primary ? primary->brep.shapeRevisionId() : 0;
    if (revision!=primaryRevision_) viewport3D_->markPinnedStale(revision);
    primaryRevision_=revision;
}

void MainWindow::updateBodyMassTooltip(QTreeWidgetItem* item) {
    if (!item || item->data(0,kRoleNodeKind)!="body") return;
    const auto* body=partDoc_->findBody(item->data(0,kRoleBodyTag).toULongLong());
    if (!body || body->isSheet || body->isCurve) return;
    bool approximate=false;
    auto mp=AnalysisOps::computeFastMassProperties(body->brep,body->mesh,partDoc_->material(),&approximate);
    if (approximate && body->brep.faceCount()<=200) {
        mp=AnalysisOps::computeMassProperties(body->brep,partDoc_->material());
        approximate=false;
    }
    const QString prefix=approximate ? QStringLiteral("≈ ") : QString{};
    item->setToolTip(0,QString("%1\n体积 %2%3 cm³\n表面积 %2%4 cm²\n质量 %2%5 kg%6")
        .arg(item->text(0),prefix).arg(mp.volumeMm3/1000,0,'f',2).arg(mp.surfaceAreaMm2/100,0,'f',2)
        .arg(mp.massKg,0,'f',3).arg(approximate ? "\n快速网格估算，精确值后台计算中…" : ""));
    if (approximate) requestExactMass(body->brep,body->bodyTag,partDoc_->material());
}

void MainWindow::updateMassRows(const MassProperties& mp, bool approximate) {
    const QStringList values{QString("%1 cm³").arg(mp.volumeMm3/1000,0,'f',2),
        QString("%1 cm²").arg(mp.surfaceAreaMm2/100,0,'f',2),
        QString("%1 kg (%2 g)").arg(mp.massKg,0,'f',3).arg(mp.massGrams,0,'f',1),
        QString("(%1, %2, %3) mm").arg(mp.centerOfGravity.x,0,'f',1).arg(mp.centerOfGravity.y,0,'f',1).arg(mp.centerOfGravity.z,0,'f',1)};
    const double measures[]{mp.volumeMm3,mp.surfaceAreaMm2,mp.massKg};
    const auto palette=ds::palette(themeMode_);
    QList<QPersistentModelIndex> upgraded;
    for (int i=0; i<values.size(); ++i) {
        auto* item = detailsPropTable_->item(4+i,1);
        if (!item) continue;
        item->setText((approximate ? "≈ " : "") + values[i]);
        item->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
        const auto estimate=item->data(Qt::UserRole);
        QString tip=approximate ? QStringLiteral("快速网格估算，精确值后台计算中…") : values[i];
        if (!approximate && estimate.isValid()) {
            if (i<3 && measures[i]!=0) {
                const double deviation=std::abs(estimate.toDouble()-measures[i])*100./std::abs(measures[i]);
                if (deviation>1.) tip+=QString("\n网格估算偏差 %1%").arg(deviation,0,'f',1);
            }
            upgraded.append(detailsPropTable_->model()->index(4+i,1));
        }
        item->setForeground(approximate ? palette.textSecondary : palette.textPrimary);
        item->setData(Qt::UserRole,approximate ? QVariant(i<3 ? measures[i] : 0.) : QVariant{});
        item->setToolTip(tip);
    }
    if (!upgraded.isEmpty()) {
        auto* flash=new QVariantAnimation(detailsPropTable_);
        flash->setStartValue(palette.accentSubtle);
        QColor transparent=palette.accentSubtle;
        transparent.setAlpha(0);
        flash->setEndValue(transparent);
        flash->setDuration(ds::motion::flashMs);
        connect(flash,&QVariantAnimation::valueChanged,this,[this,upgraded](const QVariant& background) {
            for (const auto& index:upgraded) if (index.isValid())
                detailsPropTable_->model()->setData(index,background,Qt::BackgroundRole);
        });
        flash->start(QAbstractAnimation::DeleteWhenStopped);
    }
}

void MainWindow::requestExactMass(const BrepBody& body, SafeTag tag, const EngineeringMaterial& material) {
    const auto key = std::make_pair(tag, body.shapeRevisionId());
    if (!massJobs_.insert(key).second) return;
    auto* watcher = new QFutureWatcher<MassProperties>(this);
    connect(watcher, &QFutureWatcherBase::finished, this, [this,watcher,key,doc=std::weak_ptr(partDoc_),body] {
        massJobs_.erase(key);
        watcher->deleteLater();
        const auto* primary = partDoc_->primarySolidBody();
        if (!AnalysisOps::hasCachedMassProperties(body)) {
            if (doc.lock()==partDoc_ && primary && primary->brep.shapeRevisionId()==key.second) {
                for (int row=4;row<8;++row) if (auto* item=detailsPropTable_->item(row,1)) {
                    item->setToolTip("精确积分失败，显示为网格估算");
                    item->setIcon(VectorIcons::icon(CadIconId::UiStatusWarning,themeMode_==ThemeMode::HorizonDark));
                }
            }
            return;
        }
        if (doc.lock()==partDoc_ && primary && primary->bodyTag==key.first &&
            primary->brep.shapeRevisionId()==key.second) {
            updateMassRows(AnalysisOps::computeMassProperties(primary->brep,partDoc_->material()),false);
        }
        if (doc.lock()==partDoc_) {
            const auto* nodeBody=partDoc_->findBody(key.first);
            if (nodeBody && nodeBody->brep.shapeRevisionId()==key.second) {
                for (QTreeWidgetItemIterator it(partNavTree_);*it;++it) {
                    if ((*it)->data(0,kRoleBodyTag).toULongLong()==key.first) { updateBodyMassTooltip(*it); break; }
                }
            }
        }
        if (blockUiPanel_==measurePanel_ && measureController_->mode()==MeasureMode::Body)
            measureController_->updateMeasure();
        else if (blockUiPanel_->activeCommandId()=="UG_ANALYZE_MASS_PROPS") onBlockUiPreviewChanged();
    });
    watcher->setFuture(QtConcurrent::run([body, material] { return AnalysisOps::computeMassProperties(body,material); }));
}

bool CadImportJob::scanProject() {
    setCustomStage("扫描 Creo 工程与装配引用…");
    auto result = scanCreoPath(path.toStdString(), &cancelFlag);
    if (!result.ok()) {
        error = result.message;
        return false;
    }
    if (!result.value->rankedRootLogicalNames.empty()) {
        folderScan = std::move(result.value);
        return true;
    }
    if (!result.value->neutralStepCandidates.empty()) {
        path = QString::fromStdString(result.value->neutralStepCandidates.front());
        setCustomStage({});
        return true;
    }
    error = "文件夹中没有可打开的 Creo 模型、Creo View 包或 STEP 文件。";
    return false;
}

void CadImportJob::prepare() {
    auto finished = qScopeGuard([this] { done.store(true,std::memory_order_release); });
    auto warmBodies = [this](const PartDocument& document) {
        for (const auto& b : document.activeBodies()) {
            if (cancelFlag) return;
            const int faces = b.brep.faceCount();
            (void)b.brep.edgeCount();
            (void)b.brep.vertexCount();
            (void)b.brep.boundingBox();
            if (faces <= 200)
                AnalysisOps::computeMassProperties(b.brep, document.material());
            else
                AnalysisOps::computeFastMassProperties(b.brep, b.mesh, document.material());
        }
    };
    try {
        if (!folderScan && (QFileInfo(path).isDir() || isCreoNativeModelPath(path.toStdString()))) {
            if (!scanProject() || cancelFlag) return;
        }
        QString source = path;
        QString temporaryStep;
        auto cleanup = qScopeGuard([&] {
            if (!temporaryStep.isEmpty()) QFile::remove(temporaryStep);
        });
        auto displayName = parseCreoFilename(path.toStdString()).displayStem;
        std::optional<StepHierarchyImportResult> hierarchy;
        if (folderScan) {
            creo = true;
            const auto cfg = loadCreoBridgeConfigFromSettings();
            const auto& root = folderScan->pinnedLogicalName.empty()
                ? folderScan->rankedRootLogicalNames.front() : folderScan->pinnedLogicalName;
            setCustomStage("检查 Creo 本地缓存…");
            const auto progress = [this](const std::string& text) { setCustomStage(text); };
            if (cfg.mode == CreoTranslateMode::RemoteBridgeOnly) {
                auto translated = translateCreoToCachedStep(*folderScan, root, cfg, &cancelFlag, progress);
                if (!translated.ok()) { error = translated.message; return; }
                source = QString::fromStdString(translated.value->stepFilePath);
                if (!cfg.useLocalCache) temporaryStep = source;
                displayName = translated.value->modelDisplayName;
                creoWarnings = std::move(translated.value->warnings);
            } else {
                auto direct = importCreoDirectly(*folderScan, root, cfg, &cancelFlag, progress);
                if (!direct.ok()) { error = direct.message; return; }
                hierarchy = std::move(direct.value->hierarchy);
                displayName = std::move(direct.value->modelDisplayName);
                creoWarnings = std::move(direct.value->warnings);
            }
            setCustomStage({});
        }
        if (cancelFlag) return;
        stage = 1;
        if (!hierarchy && !importIntoPart && effectiveCadExtensionLower(source.toStdString()) == "step") {
            auto result = CadExchange::importStepHierarchy(source.toStdString());
            if (!result.ok()) { error = result.message; return; }
            hierarchy = std::move(result.value);
        }
        std::vector<ImportedStepItem> items;
        if (!hierarchy) {
            auto result = importCadItems(source);
            if (!result.ok()) { error = result.message; return; }
            items = std::move(*result.value);
        } else if (!hierarchy->isAssemblyStructure || !hierarchy->assembly) {
            items = std::move(hierarchy->flatItems);
        } else if (importIntoPart) {
            // Import into an existing part uses world-space bodies. Opening
            // the same source as a document keeps the shared prototypes.
            for (const auto& component : hierarchy->assembly->components()) {
                if (cancelFlag) return;
                if (!component.part || component.isSubAssemblyNode) continue;
                const auto pose = hierarchy->assembly->designWorldTransform(component);
                for (const auto& body : component.part->activeBodies()) {
                    const auto props = component.part->layers().objectProps(body.bodyTag);
                    items.push_back({body.name, body.brep, props.color, props.hasCustomColor, pose, props.faceColors});
                }
            }
        } else {
            stage = 2;
            for (const auto& p : hierarchy->uniqueParts) {
                if (cancelFlag) return;
                const auto& bodies = p->activeBodies();
                if ((bodies.empty() || std::any_of(bodies.begin(), bodies.end(), [](const auto& b) { return b.mesh.empty(); }))
                    && p->regenerateAll(&error) != ErrorCode::Ok) return;
                warmBodies(*p);
                p->recenterDefaultDatumCsysToGeometry(false);
            }
            if (cancelFlag) return;
            assembly = std::move(hierarchy->assembly);
            if (creo) assembly->setName(displayName);
            assembly->recenterReferenceCsysToGeometry();
            for (const auto& c : assembly->components()) if (c.part && !c.isSubAssemblyNode)
                for (const auto& b : c.part->activeBodies()) { ++bodyCount; faces += b.brep.faceCount(); }
            stage = 4;
            return;
        }
        if (cancelFlag) return;
        stage=2;
        bodyCount=int(items.size());
        for (const auto& item:items) faces+=item.body.faceCount();
        part=std::make_shared<PartDocument>(displayName,units);
        if (!baseline.empty() && !part->deserializeFromJsonString(baseline,&error)) return;
        hadPriorBodies=!baseline.empty() && !part->activeBodies().empty();
        if (cancelFlag) return;
        stage=3;
        if (items.empty()) { error="文件没有可导入的几何体"; return; }
        // Bound the number of history replays. Existing imported meshes move through
        // the document's revision cache when later batches are regenerated.
        const int batchFaces=std::max(1,faces.load()/8);
        size_t begin=0;
        int inBatch=0;
        for (size_t i=0;i<items.size();++i) {
            if (cancelFlag) return;
            inBatch+=items[i].body.faceCount();
            if (i+1!=items.size() && (inBatch<batchFaces || !baseline.empty())) continue;
            if (!appendImportedItems(*part,std::span(items).subspan(begin,i+1-begin),error)) {
                if (error.empty()) error="无法生成导入几何";
                return;
            }
            meshedFaces+=inBatch;
            inBatch=0;
            begin=i+1;
        }
        warmBodies(*part);
        if (!hadPriorBodies) part->recenterDefaultDatumCsysToGeometry(false);
        stage=4;
    } catch (const Standard_Failure& failure) {
        error=failure.GetMessageString()?failure.GetMessageString():"几何解析失败";
    } catch (const std::exception& failure) {
        error=failure.what();
    }
}

std::shared_ptr<CadImportJob> MainWindow::createImportJob(const QString& path, bool importIntoPart) {
    auto job=std::make_shared<CadImportJob>();
    job->path=path;
    job->units=defaultUnits_;
    job->importIntoPart=importIntoPart;
    if (importIntoPart && currentWorkbench_!=AppWorkbench::Gateway && activeDocTabIndex_>=0 &&
        docTabs_[activeDocTabIndex_].kind==WorkspaceTabKind::Part) {
        if (blockUiPanel_->isCommandActive() && blockUiPanel_!=measurePanel_) onBlockUiCancel();
        job->target=partDoc_;
        job->tabId=docTabs_[activeDocTabIndex_].tabId;
        job->baseline=partDoc_->serializeForUndoMark();
    }
    job->elapsed.start();
    return job;
}

void MainWindow::finishImport(const std::shared_ptr<CadImportJob>& job, bool showProgress) {
    if (job->cancelFlag) return;
    const bool merge=!job->tabId.empty();
    if (job->error.empty() && merge) {
        auto doc=job->target.lock();
        const auto tab=std::find_if(docTabs_.begin(),docTabs_.end(),[&](const auto& t){return t.tabId==job->tabId;});
        if (!doc || tab==docTabs_.end()) {
            viewport3D_->clearImportProgressState();
            setStatusPrompt("目标零件已关闭，已取消导入");
            return;
        }
        if (doc->serializeForUndoMark()!=job->baseline) {
            job->error="目标零件已修改，请重新导入";
        } else {
            if (doc==partDoc_ && blockUiPanel_->isCommandActive()) onBlockUiCancel();
            if (doc==partDoc_ && viewport3D_->isInSketchTask()) switchWorkbench(AppWorkbench::Modeling);
            const auto label=QString("导入 %1（%2 个实体）").arg(job->format()).arg(job->bodyCount);
            job->part->setFilePath(doc->filePath());
            job->part->undoManager()=std::move(doc->undoManager());
            job->part->undoManager().setMark(UndoVisibility::VisibleToUser,label.toStdString(),job->baseline);
            *doc=std::move(*job->part);
            markTabDirty(int(tab-docTabs_.begin()));
            if (doc==partDoc_) {
                viewport3D_->setWcsFrame(partDoc_->wcs());
                refreshAllNavigatorsAndViewport(!job->hadPriorBodies);
            }
        }
    } else if (job->error.empty() && job->assembly) {
        const int i=int(openAssemblies_.size());
        openAssemblies_.push_back(job->assembly);
        appendTab({{},job->assembly->name(),WorkspaceTabKind::Assembly,-1,i});
        viewport3D_->setWcsFrame(job->assembly->referenceCsys());
        viewport3D_->update();
    } else if (job->error.empty() && job->part) {
        const int i=int(openParts_.size());
        job->part->setFilePath(job->creo ? std::string{} : job->path.toStdString());
        openParts_.push_back(job->part);
        appendTab({{},job->part->partName(),WorkspaceTabKind::Part,i});
        viewport3D_->setWcsFrame(job->part->wcs());
        viewport3D_->update();
    }
    ImportProgressViewState state;
    state.visible=true;
    state.failed=!job->error.empty();
    state.finished=!state.failed;
    state.percent=state.failed?0:100;
    const QString name=QFileInfo(job->path).fileName();
    if (state.failed) {
        state.titleText="打开失败 · "+name;
        state.stageText=state.detailError=QString::fromStdString(job->error);
        setStatusPrompt(state.stageText);
    } else {
        if (job->creo && !merge) {
            unsavedCreoTabs_.insert(docTabs_.back().tabId);
            refreshDocTabDecorations();
        }
        auto recordRecent = [path=job->path.toStdString(), kind=job->format().toStdString(),
                             registry=recentRegistryPath_] {
            WorkspaceArchive::recordRecentFile(path, kind, registry);
        };
        // A contended recent-files registry may wait on a file lock. Keep async opens responsive.
        if (showProgress) recentFileWrites_.start(std::move(recordRecent));
        else recordRecent();
        state.titleText=QString("%1 %2 · %3 个体 · %4 面 · %5 s")
            .arg(merge?"已导入":"已打开",name).arg(job->bodyCount)
            .arg(QLocale(QLocale::English).toString(job->faces.load()))
            .arg(job->elapsed.elapsed()/1000.,0,'f',1);
        state.stageText=job->assembly?"已按装配打开":"完成";
        if (!job->creoWarnings.empty()) {
            QStringList warnings;
            for (const auto& warning : job->creoWarnings) warnings << QString::fromStdString(warning);
            state.stageText = QStringLiteral("Creo 直读提示 %1 项 · %2").arg(warnings.size()).arg(warnings.first());
            setStatusPrompt(QStringLiteral("⚠ ") + state.stageText);
            promptStatusLabel_->setToolTip(warnings.join('\n'));
        } else {
            setStatusPrompt(job->importIntoPart && !merge ? QStringLiteral("当前没有活动零件，已作为新零件打开") : state.titleText);
        }
    }
    if (showProgress) viewport3D_->setImportProgressState(state);
}

void MainWindow::syncImportCommandAvailability() {
    const bool locked=pendingImport_ && (pendingImport_->target.lock()==partDoc_ ||
                                        centralStack_->currentWidget()==importPage_);
    auto update=[locked](auto* control) {
        if (!mutatesPartDuringImport(control->objectName())) return;
        if (locked && control->isEnabled()) {
            control->setProperty("importPriorTooltip",control->toolTip());
            control->setEnabled(false);
            control->setToolTip("导入进行中，完成后可用");
        } else if (!locked && control->property("importPriorTooltip").isValid()) {
            control->setEnabled(true);
            control->setToolTip(control->property("importPriorTooltip").toString());
            control->setProperty("importPriorTooltip",{});
        }
    };
    for (auto* action:findChildren<QAction*>()) update(action);
    for (auto* button:ribbonTabs_->findChildren<QToolButton*>()) update(button);
}

void MainWindow::removeImportPlaceholder() {
    const int i=documentTabCount();
    if (i<docTabBar_->count() && docTabBar_->tabData(i).toString()=="CAD_LOADING") {
        const QSignalBlocker quiet(docTabBar_);
        docTabBar_->removeTab(i);
        docTabBar_->setCurrentIndex(activeDocTabIndex_);
    }
    if (importPage_ && centralStack_->currentWidget()==importPage_)
        centralStack_->setCurrentIndex(currentWorkbench_==AppWorkbench::Gateway?0:1);
    syncImportCommandAvailability();
}

namespace {
void updateImportProgressBar(QProgressBar* bar, int value) {
    if (bar->value()==value) return;
    // QProgressBar::setValue can repaint the top-level GL backing store synchronously.
    // Let both progress indicators share the next posted paint instead.
    const bool enabled=bar->updatesEnabled();
    if (enabled) bar->setUpdatesEnabled(false);
    bar->setValue(value);
    if (enabled) bar->setUpdatesEnabled(true);
}
}

void MainWindow::openDocumentPathAsync(const QString& path, bool importIntoPart) {
    if (path.isEmpty()) return;
    if (!QFileInfo(path).isDir() && brand::isNativeProjectPath(path.toStdString())) {
        openDocumentPath(path,importIntoPart);
        return;
    }
    cancelPendingImport();
    auto job=createImportJob(path,importIntoPart);
    pendingImport_=job;
    if (job->tabId.empty()) {
        if (!importPage_) {
            importPage_=new QWidget(centralStack_);
            auto* layout=new QHBoxLayout(importPage_);
            layout->setContentsMargins(0,0,0,0);
            auto* tree=new QTreeWidget(importPage_);
            tree->setHeaderHidden(true);
            tree->setFixedWidth(resourceTabs_->width());
            auto* loading=new QTreeWidgetItem(tree,{"正在加载组件树…"});
            auto font=loading->font(0);
            font.setItalic(true);
            loading->setFont(0,font);
            layout->addWidget(tree);
            auto* pane=new QFrame(importPage_);
            auto* progressLayout=new QVBoxLayout(pane);
            progressLayout->setAlignment(Qt::AlignCenter);
            importTitle_=new QLabel(pane);
            importTitle_->setAlignment(Qt::AlignCenter);
            importTitle_->setFont(ds::uiFont(ds::type::subtitle,QFont::DemiBold));
            importStage_=new QLabel(pane);
            importStage_->setAlignment(Qt::AlignCenter);
            importProgress_=new QProgressBar(pane);
            importProgress_->setFixedWidth(320);
            importProgress_->setTextVisible(false);
            auto* cancel=new QPushButton(QStringLiteral("取消"),pane);
            connect(cancel,&QPushButton::clicked,this,&MainWindow::cancelPendingImport);
            progressLayout->addWidget(importTitle_);
            progressLayout->addWidget(importStage_);
            progressLayout->addWidget(importProgress_,0,Qt::AlignHCenter);
            progressLayout->addWidget(cancel,0,Qt::AlignHCenter);
            layout->addWidget(pane,1);
            centralStack_->addWidget(importPage_);
        }
        const QSignalBlocker quiet(docTabBar_);
        const int i=docTabBar_->addTab(QFileInfo(path).fileName());
        docTabBar_->setTabData(i,QStringLiteral("CAD_LOADING"));
        docTabBar_->setTabIcon(i,style()->standardIcon(QStyle::SP_BrowserReload));
        docTabBar_->setCurrentIndex(i);
        centralStack_->setCurrentWidget(importPage_);
    }
    syncImportCommandAvailability();
    ImportProgressViewState state;
    state.visible=true;
    state.titleText=QString("%1 %2").arg(importIntoPart?"正在导入":"正在打开",QFileInfo(path).fileName());
    state.stageText="读取文件";
    if (job->tabId.empty()) {
        importTitle_->setText(state.titleText);
        importStage_->setText(state.stageText);
        updateImportProgressBar(importProgress_,0);
    }
    viewport3D_->setImportProgressState(state); // Viewport delays painting for the first 400 ms.
    setStatusPrompt(state.titleText);
    if (!importTimer_) {
        importTimer_=new QTimer(this);
        importTimer_->setInterval(16);
        connect(importTimer_,&QTimer::timeout,this,[this] {
            std::erase_if(retiredImports_,[](const auto& j){return j->done.load(std::memory_order_acquire);});
            auto current=pendingImport_;
            if (!current) {
                if (retiredImports_.empty()) importTimer_->stop();
                return;
            }
            if (current->done.load(std::memory_order_acquire)) {
                pendingImport_.reset();
                const bool paint=viewport3D_->updatesEnabled();
                if (paint) viewport3D_->setUpdatesEnabled(false);
                removeImportPlaceholder();
                finishImport(current,true);
                importStatus_->hide();
                if (paint) QTimer::singleShot(0, viewport3D_, [view = viewport3D_] {
                    view->setUpdatesEnabled(true);
                    view->update();
                });
                return;
            }
            static const QStringList stages{"读取文件","解析文件实体","构建拓扑与装配树","网格细化","准备显示"};
            static constexpr int progress[]{0,10,40,55,90};
            const int i=current->stage.load();
            auto hud=viewport3D_->importProgressState();
            const int total=current->faces.load(),completed=current->meshedFaces.load();
            const QLocale digits(QLocale::English);
            const int pct=progress[i]+(i==3 && total ? 35*completed/total : 0);
            QString stage;
            {
                std::lock_guard lock(current->stageMutex);
                stage = QString::fromStdString(current->customStage);
            }
            if (stage.isEmpty())
                stage=stages[i]+(i==3?QString(" · %1 / %2 面").arg(digits.toString(completed),digits.toString(total)):"");
            if (hud.stageText!=stage) {
                hud.stageText=stage;
                hud.percent=pct;
                if (pct>0 && current->elapsed.elapsed()>=2000) {
                    const int seconds=qRound(current->elapsed.elapsed()*.001*(100-pct)/pct);
                    hud.etaText=seconds>0 ? QString("约剩 %1 s").arg(seconds) : QStringLiteral("即将完成");
                }
                viewport3D_->setImportProgressState(hud);
                if (current->tabId.empty()) {
                    importStage_->setText(hud.stageText);
                    updateImportProgressBar(importProgress_,pct);
                }
            }
            if (current->elapsed.elapsed()>=400) {
                updateImportProgressBar(importStatus_,pct);
                importStatus_->show();
            }
        });
    }
    auto startWorker = [job] {
        job->worker = std::thread([ptr=job.get()] {
#ifdef _WIN32
            SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_BELOW_NORMAL);
#endif
            ptr->prepare();
        });
    };
    importTimer_->start();
    if (!suppressPromptsForTests_ && QFileInfo(path).isDir()) {
        // Scan once off the UI thread. Keep the full directory as the search
        // root even when the selected assembly lives in a subdirectory.
        auto* watcher = new QFutureWatcher<bool>(this);
        connect(watcher, &QFutureWatcherBase::finished, this, [this, watcher, job, startWorker] {
            watcher->deleteLater();
            if (job->cancelFlag || !watcher->result()) {
                job->done = true;
                return;
            }
            if (job->folderScan && !chooseCreoRoot(*job->folderScan)) {
                if (pendingImport_ == job) cancelPendingImport();
            }
            if (job->cancelFlag) job->done = true;
            else startWorker();
        });
        watcher->setFuture(QtConcurrent::run([job] {
            try {
                return job->scanProject();
            } catch (const std::exception& exception) {
                job->error = exception.what();
                return false;
            }
        }));
    } else {
        startWorker();
    }
}

void MainWindow::cancelPendingImport() {
    if (!pendingImport_) return;
    pendingImport_->cancelFlag=true;
    retiredImports_.push_back(std::move(pendingImport_));
    removeImportPlaceholder();
    viewport3D_->clearImportProgressState();
    importStatus_->hide();
    setStatusPrompt("已取消导入");
}
bool MainWindow::isImportInProgress() const noexcept { return bool(pendingImport_); }

bool MainWindow::waitForPendingImport(int timeoutMs) {
    QElapsedTimer elapsed;
    elapsed.start();
    while (pendingImport_ && elapsed.elapsed()<timeoutMs) {
        QEventLoop loop;
        connect(importTimer_, &QTimer::timeout, &loop, [this,&loop] {
            if (!pendingImport_) loop.quit();
        });
        QTimer timer;
        timer.setTimerType(Qt::PreciseTimer);
        timer.setSingleShot(true);
        connect(&timer,&QTimer::timeout,&loop,&QEventLoop::quit);
        timer.start(static_cast<int>(std::clamp<qint64>(timeoutMs-elapsed.elapsed(),0,10)));
        loop.exec();
    }
    return !pendingImport_;
}

void MainWindow::openDocumentPath(const QString& path, bool importIntoPart) {
    if (path.isEmpty()) return;
    cancelPendingImport();
    if (!QFileInfo(path).isDir() && brand::isNativeProjectPath(path.toStdString())) {
        std::string error;
        if (!loadWorkspaceFromFile(path.toStdString(),&error)) setStatusPrompt(QString::fromStdString(error));
    } else if (!suppressPromptsForTests_) {
        openDocumentPathAsync(path,importIntoPart);
    } else {
        auto job=createImportJob(path,importIntoPart);
        job->prepare();
        finishImport(job,false);
    }
}

bool MainWindow::executeCommandHandled(const QString& rawCommandId) {
    const QString commandId = rawCommandId.trimmed().toUpper();
    // Switching applications is navigation and must not mark the destination document dirty.
    if (commandId.startsWith("UG_APP_")) {
        const auto* cmd = CommandRegistry::findById(commandId);
        if (!cmd || !cmd->applicationTarget || currentWorkbench_ == AppWorkbench::SketchTask) return false;
        switchWorkbench(*cmd->applicationTarget);
        return true;
    }
    if (pendingImport_ && (pendingImport_->target.lock()==partDoc_ || centralStack_->currentWidget()==importPage_) &&
        mutatesPartDuringImport(commandId)) {
        setStatusPrompt("导入进行中，完成后可用");
        return false;
    }
    if (commandId.isEmpty()) return false;
    const bool handled = dispatchCommand(commandId);
    // Dialogs own their edits until OK or Apply. Delete records only a successful mutation.
    if (handled && editsDocument(commandId) && commandId != "UG_EDIT_DELETE" &&
        commandId != "UG_TOOLS_REPEAT_LAST_COMMAND" && !commandId.startsWith("UG_FILE_IMPORT_") && blockUiPanel_->activeCommandId() != commandId)
        markTabDirty(activeDocTabIndex_);
    return handled;
}

bool MainWindow::dispatchCommand(const QString& commandId) {

    if (commandId == "UG_TOOLS_REPEAT_LAST_COMMAND") {
        if (!lastRepeatableCommandId_.isEmpty()) {
            const auto repeat = lastRepeatableCommandId_;
            if (blockUiPanel_->isCommandActive()) onBlockUiCancel();
            executeCommand(repeat);
        } else setStatusPrompt("暂无可重复的命令");
        return true;
    }
    const bool partCommand = commandId.startsWith("UG_MODELING_") || commandId.startsWith("UG_SKETCH_") ||
        commandId.startsWith("UG_SURF_") || commandId.startsWith("UG_SMD_") || commandId.startsWith("UG_ADM_") ||
        commandId.startsWith("UG_DATUM_") || commandId.startsWith("UG_CURVE_") || commandId == "UG_EDIT_MOVE_OBJECT";
    const bool repeatable = partCommand || commandId.startsWith("UG_DRAFT_");
    auto rememberCommand = qScopeGuard([&] { if (repeatable) lastRepeatableCommandId_ = commandId; });
    if (commandId == "UG_SKETCH_CREATE") {
        // Capture before switching applications: activating a work part clears
        // the assembly selection, even though its face indices are part-local.
        auto selected = viewport3D_->currentSelection();
        const auto sourcePart = partDoc_;
        if (blockUiPanel_->isCommandActive()) onBlockUiCancel();
        if (currentWorkbench_ == AppWorkbench::SketchTask) switchWorkbench(previous3DWorkbench_);
        if (currentWorkbench_ == AppWorkbench::Gateway || currentWorkbench_ == AppWorkbench::Drafting ||
            currentWorkbench_ == AppWorkbench::Assemblies) switchWorkbench(AppWorkbench::Modeling);
        if (!selected.empty() && selected.front().componentInstanceTag) {
            if (parentPartDoc_ && selected.front().componentInstanceTag == assyDoc_->activeWorkComponentTag()) {
                selected.resize(1);
                selected.front().componentInstanceTag = kNullTag;
            } else selected.clear();
        } else if (sourcePart != partDoc_) selected.clear();
        viewport3D_->setCurrentSelection(selected);
        openBlockUiForCommand(commandId, kNullTag);
        return true;
    }
    if (blockUiPanel_->isCommandActive() && (repeatable || commandId.startsWith("UG_ASSY_") || commandId.startsWith("UG_REUSE_")))
        onBlockUiCancel();
    const bool allowAssemblyDatumCsys = (commandId == "UG_DATUM_CSYS" && currentWorkbench_ == AppWorkbench::Assemblies);
    if (!allowAssemblyDatumCsys && partCommand && currentWorkbench_ == AppWorkbench::Assemblies && !viewport3D_->currentSelection().empty()) {
        auto refs = viewport3D_->currentSelection();
        const auto instance = refs.front().componentInstanceTag;
        if (const auto* c = assyDoc_->findComponent(instance); c && c->part) {
            const auto part = c->part;
            const auto design = assyDoc_->designWorldTransform(*c);
            const auto inverse = design.inverse();
            for (auto& ref : refs)
                if (ref.componentInstanceTag == instance && ref.hasExactPickPoint)
                    ref.exactPickPoint = contextualPickPoint(ref, assyDoc_.get(), design);
            int index = -1;
            for (int i = 0; i < documentTabCount(); ++i)
                if (docTabs_[i].kind == WorkspaceTabKind::Part && openParts_[docTabs_[i].partIndex] == part) index = i;
            if (index >= 0) activateDocumentTab(index);
            else {
                auto it = std::find(openParts_.begin(), openParts_.end(), part);
                const int pi = static_cast<int>(it - openParts_.begin());
                if (it == openParts_.end()) openParts_.push_back(part);
                appendTab({{}, part->partName(), WorkspaceTabKind::Part, pi});
            }
            std::erase_if(refs, [instance](const TopoRef& ref) { return ref.componentInstanceTag != instance; });
            for (auto& ref : refs) {
                ref.componentInstanceTag = kNullTag;
                if (ref.hasExactPickPoint) ref.exactPickPoint = inverse.applyPoint(ref.exactPickPoint);
            }
            viewport3D_->setCurrentSelection(refs);
        }
    }
    if (!allowAssemblyDatumCsys && partCommand && (activeDocTabIndex_ < 0 || (!parentPartDoc_ && docTabs_[activeDocTabIndex_].kind != WorkspaceTabKind::Part) ||
        currentWorkbench_ == AppWorkbench::Gateway ||
        (commandId == "UG_EDIT_MOVE_OBJECT" && currentWorkbench_ == AppWorkbench::SketchTask)))
        switchWorkbench(AppWorkbench::Modeling);
    if (commandId == "UG_WINDOW_NEXT_TAB") {
        if (documentTabCount()) activateDocumentTab((activeDocTabIndex_ + 1) % documentTabCount());
        return true;
    }
    if (commandId == "UG_HELP_SHORTCUTS") {
        if (!suppressPromptsForTests_) cheatSheet_->showOverlay(currentWorkbench_);
        return true;
    }
    if (commandId == "UG_INFO_OBJECT" || commandId == "UG_INFO_HISTORY") {
        showObjectReport(commandId == "UG_INFO_HISTORY");
        return true;
    }
    if (commandId == "UG_PREFERENCES_USER_INTERFACE" || commandId == "UG_PREFERENCES_VISUALIZATION") {
        editPreferences(commandId == "UG_PREFERENCES_VISUALIZATION");
        return true;
    }
    if (commandId == "UG_EDIT_DELETE") {
        if (blockUiPanel_->isCommandActive()) onBlockUiCancel();
        deleteSelection();
        return true;
    }
    if (commandId == "UG_EDIT_OBJECT_DISPLAY") { editObjectDisplay(); return true; }
    if (commandId == "UG_EDIT_MD_SHOWHIDE_ALL") { showHideByType(); return true; }
    if (commandId == "UG_EDIT_BLANK_SELECTED" || commandId == "UG_EDIT_UNBLANK_SELECTED") {
        const bool show = commandId == "UG_EDIT_UNBLANK_SELECTED";
        std::vector<SafeTag> tags;
        for (const auto& r : viewport3D_->currentSelection()) {
            if (r.componentInstanceTag) {
                if (auto* c = assyDoc_->findComponent(r.componentInstanceTag)) c->visible = show;
            } else if (auto tag = r.sceneBodyTag ? r.sceneBodyTag : r.bodyFeatureTag) tags.push_back(tag);
        }
        if (tags.empty() && currentWorkbench_ != AppWorkbench::Assemblies && partNavTree_->currentItem()) {
            auto* item = partNavTree_->currentItem();
            auto tag = item->data(0, kRoleBodyTag).toULongLong();
            if (!tag) tag = item->data(0, kRoleFeatureTag).toULongLong();
            if (tag) tags.push_back(tag);
        }
        if (currentWorkbench_ == AppWorkbench::Assemblies && viewport3D_->currentSelection().empty() && assyNavTree_->currentItem()) {
            if (auto* c = assyDoc_->findComponent(assyNavTree_->currentItem()->data(0, Qt::UserRole).toULongLong())) c->visible = show;
        }
        if (show) {
            for (const auto tag : tags) {
                const int layer = partDoc_->layers().objectProps(tag).layer;
                if (!partDoc_->layers().isLayerVisible(layer)) partDoc_->layers().setLayerStatus(layer, LayerStatus::Selectable);
            }
            partDoc_->layers().showObjects(tags);
        }
        else partDoc_->layers().hideObjects(tags);
        refreshAllNavigatorsAndViewport();
        return true;
    }
    if (commandId == "UG_EDIT_REVERSE_BLANK_ALL" || commandId == "UG_EDIT_UNBLANK_ALL_OF_PART") {
        const bool all = commandId == "UG_EDIT_UNBLANK_ALL_OF_PART";
        if (currentWorkbench_ == AppWorkbench::Assemblies) {
            for (auto& c : assyDoc_->componentsMut()) c.visible = all || !c.visible;
        } else {
            auto& layers = partDoc_->layers();
            std::vector<SafeTag> tags, hide, show;
            for (const auto& b : partDoc_->activeBodies()) tags.push_back(b.bodyTag);
            for (const auto& d : partDoc_->activeDatums()) tags.push_back(d.featureTag);
            for (const auto& f : partDoc_->features()) if (f.ownedSketch) tags.push_back(f.tag);
            for (auto& p : partDoc_->pmiAnnotations()) {
                p.visible = all || !p.visible;
                (p.visible ? show : hide).push_back(p.id);
            }
            for (auto tag : tags) (all || !layers.isObjectVisible(tag) ? show : hide).push_back(tag);
            for (int i = 1; i <= LayerManager::kMaxLayer; ++i)
                if (!layers.isLayerVisible(i)) layers.setLayerStatus(i, LayerStatus::Selectable);
            if (all) layers.showAll();
            layers.showObjects(show);
            layers.hideObjects(hide);
        }
        refreshAllNavigatorsAndViewport();
        return true;
    }
    if (commandId == "UG_SEL_SELECT_ALL") {
        std::vector<TopoRef> refs;
        auto collect = [&](const PartDocument& part, SafeTag component) {
            for (const auto& b : part.activeBodies()) {
                if (b.isCurve || !part.layers().isObjectSelectable(b.bodyTag)) continue;
                TopoRef r;
                r.kind = b.isSheet ? SubshapeKind::Shell : SubshapeKind::Solid;
                r.sceneBodyTag = b.bodyTag;
                r.bodyFeatureTag = b.ownerFeatureTag;
                r.componentInstanceTag = component;
                refs.push_back(r);
            }
        };
        if (currentWorkbench_ == AppWorkbench::Assemblies) {
            for (const auto& c : assyDoc_->components()) if (c.visible && c.part) collect(*c.part, c.instanceTag);
        } else collect(*partDoc_, kNullTag);
        viewport3D_->setCurrentSelection(refs);
        if (blockUiPanel_->isCommandActive() && blockUiPanel_->activeCollector() && blockUiPanel_->activeCollector()->allowMultiple())
            blockUiPanel_->activeCollector()->setSelectedRefs(refs);
        return true;
    }
    static const std::map<QString, int> priorities{
        {"UG_SEL_FACE_PRIORITY", static_cast<int>(SelectionFilterKind::FaceOnly)},
        {"UG_SEL_EDGE_PRIORITY", static_cast<int>(SelectionFilterKind::EdgeOnly)},
        {"UG_SEL_BODY_PRIORITY", static_cast<int>(SelectionFilterKind::SolidBody)},
        {"UG_SEL_FEATURE_PRIORITY", kFeaturePriority}, {"UG_SEL_COMPONENT_PRIORITY", kComponentPriority}};
    if (auto it = priorities.find(commandId); it != priorities.end()) {
        filterCombo_->setCurrentIndex(filterCombo_->findData(it->second));
        return true;
    }
    if (commandId == "UG_WCS_DISPLAY") {
        viewport3D_->setWcsVisible(!viewport3D_->isWcsVisible());
        return true;
    }
    if (commandId == "UG_WCS_DYNAMICS") {
        viewport3D_->setWcsDynamicsActive(!viewport3D_->isWcsDynamicsActive());
        return true;
    }
    if (commandId == "UG_WCS_ORIENT") {
        const auto& refs = viewport3D_->currentSelection();
        const auto& datums = partDoc_->activeDatums();
        auto it = std::find_if(datums.begin(), datums.end(), [&](const auto& d) {
            return !refs.empty() && !refs.back().sceneBodyTag && d.featureTag == refs.back().bodyFeatureTag;
        });
        if (it != datums.end()) {
            partDoc_->pushUndoMark("对齐工作坐标系");
            viewport3D_->setWcsFrame(it->csys);
            viewport3D_->setWcsVisible(true);
        } else viewport3D_->alignWcsToSelection();
        return true;
    }
    if (commandId == "UG_WCS_SAVE_CSYS") {
        partDoc_->pushUndoMark("保存 WCS 为基准");
        FeatureRecord datum;
        datum.kind = FeatureKind::DatumCsys;
        datum.name = "工作坐标系基准";
        datum.paramsJson = json{{"csys", csysJson(viewport3D_->wcsFrame())}}.dump();
        partDoc_->addFeature(std::move(datum), true);
        refreshAllNavigatorsAndViewport();
        return true;
    }
    if (commandId == "UG_VIEW_TRIMETRIC") { viewport3D_->setTrimetricView(); return true; }
    if (commandId == "UG_VIEW_ISOMETRIC") { viewport3D_->setIsometricView(); return true; }
    static const std::map<QString, std::pair<Vec3, Vec3>> orientations{
        {"UG_VIEW_TOP", {{0,0,-1},{0,1,0}}}, {"UG_VIEW_BOTTOM", {{0,0,1},{0,1,0}}},
        {"UG_VIEW_FRONT", {{0,1,0},{0,0,1}}}, {"UG_VIEW_BACK", {{0,-1,0},{0,0,1}}},
        {"UG_VIEW_RIGHT", {{-1,0,0},{0,0,1}}}, {"UG_VIEW_LEFT", {{1,0,0},{0,0,1}}}};
    if (auto it = orientations.find(commandId); it != orientations.end()) {
        viewport3D_->setStandardView(it->second.first, it->second.second);
        return true;
    }
    if (commandId == "UG_VIEW_SET_TO_WCS") {
        const auto frame = viewport3D_->wcsFrame();
        viewport3D_->setStandardView(-frame.zAxis, frame.yAxis);
        return true;
    }
    if (commandId == "UG_VIEW_PROJECTION") {
        viewport3D_->setOrthographicProjection(!viewport3D_->isOrthographicProjection());
        return true;
    }
    if (commandId == "UG_VIEW_WIREFRAME_DIMMED") { setDisplayStyle(RenderStyleMode::WireframeDimmedHidden); return true; }
    if (commandId == "UG_VIEW_SHADED_ONLY") { setDisplayStyle(RenderStyleMode::ShadedOnly); return true; }
    if (commandId == "UG_VIEW_HIGH_QUALITY_IMAGE") {
        const auto path = suppressPromptsForTests_ ? QDir::temp().filePath("ugnx_autotest_render.png") :
            QFileDialog::getSaveFileName(this, "导出高清渲染图", "render.png", "PNG (*.png)");
        if (!path.isEmpty()) {
            auto image = viewport3D_->captureHighResImage();
            BrandArt::stampRenderSignature(image, themeMode_);
            setStatusPrompt(image.save(path, "PNG") ? "已保存高清渲染图 " + path : "无法保存高清渲染图 " + path);
        }
        return true;
    }

    auto ensureActiveSketchTask = [this]() -> Sketch* {
        if (!viewport3D_->isInSketchTask()) {
            SafeTag skTag = kNullTag;
            for (const auto& f : partDoc_->features()) {
                if (f.kind == FeatureKind::Sketch && f.ownedSketch) skTag = f.tag;
            }
            if (skTag == kNullTag) {
                FeatureRecord skRec;
                skRec.tag = partDoc_->allocateTag();
                skRec.kind = FeatureKind::Sketch;
                skRec.name = QString("草图 (%1)").arg(partDoc_->features().size()).toStdString();
                skRec.ownedSketch = std::make_shared<Sketch>(CoordinateSystem::worldXY());
                skTag = partDoc_->addFeature(std::move(skRec), false);
            }
            if (auto* f = partDoc_->findFeature(skTag); f && f->ownedSketch) {
                switchWorkbench(AppWorkbench::SketchTask);
                viewport3D_->enterSketchTask(f->ownedSketch.get(), skTag);
                refreshAllNavigatorsAndViewport(false);
            }
        }
        return viewport3D_->activeSketch();
    };

    // --- 1. File, Exchange, Undo/Redo & Theme Commands ---
    if (commandId == "UG_FILE_NEW") {
        createNewPartTab();
        return true;
    }
    if (commandId == "UG_FILE_OPEN_CREO_FOLDER") {
        if (!suppressPromptsForTests_)
            openDocumentPath(QFileDialog::getExistingDirectory(this, QStringLiteral("选择 Creo 原始工程文件夹"), {}), false);
        return true;
    }
    if (commandId == "UG_FILE_CREO_BRIDGE_SETTINGS") {
        if (!suppressPromptsForTests_) openCreoBridgeSettingsDialog();
        return true;
    }
    if (commandId == "UG_FILE_OPEN" || commandId == "UG_FILE_IMPORT_STEP" || commandId == "UG_FILE_IMPORT_STL") {
        if (!suppressPromptsForTests_) {
            const QString filter = commandId == "UG_FILE_OPEN" ?
                "工程与模型 (*.rgcad *.ugnx *.prt *.prt.* *.asm *.asm.* *.pvz *.pvz.* *.stp *.step *.stp.* *.step.* "
                "*.iges *.igs *.brep *.stl *.obj *.iges.* *.igs.* *.brep.* *.stl.* *.obj.*);;"
                "Creo 模型 (*.asm *.asm.* *.prt *.prt.*);;Creo View (*.pvz *.pvz.*);;"
                "睿构三维工程 (*.rgcad);;旧版工程 (*.ugnx);;所有文件 (*)" :
                commandId == "UG_FILE_IMPORT_STEP" ?
                "CAD 模型 (*.step *.stp *.iges *.igs *.brep *.step.* *.stp.* *.iges.* *.igs.* *.brep.* "
                "*.asm *.asm.* *.prt *.prt.* *.pvz *.pvz.*);;Creo View (*.pvz *.pvz.*)" :
                "三角网格 (*.stl *.obj *.stl.* *.obj.*)";
            openDocumentPath(QFileDialog::getOpenFileName(this, "打开工程或模型", {}, filter), commandId != "UG_FILE_OPEN");
        }
        return true;
    }
    if (commandId == "UG_FILE_SAVE" || commandId == "UG_FILE_SAVE_AS") {
        QString path = QString::fromStdString(currentWorkspacePath_);
        const auto* active = activeDocTabIndex_ >= 0 ? &docTabs_[activeDocTabIndex_] : nullptr;
        if (active && unsavedCreoTabs_.contains(active->tabId)) path.clear();
        if (path.isEmpty() || commandId == "UG_FILE_SAVE_AS") {
            const auto& name = active ? active->title : partDoc_->partName();
            path = suppressPromptsForTests_ ? QDir::temp().filePath("ugnx_autotest_save.ugnx") :
                QFileDialog::getSaveFileName(this, "保存工作区", path.isEmpty() ?
                    QString::fromStdString(name + ".rgcad") : path, "睿构三维工程 (*.rgcad);;旧版工程 (*.ugnx)");
        }
        if (!path.isEmpty()) {
            std::string err;
            if (saveWorkspaceToFile(path.toStdString(), &err)) setStatusPrompt("已保存工程 " + path);
            else showTextReport("保存失败", QString::fromStdString(err));
        }
        return true;
    }
    if (commandId == "UG_FILE_EXPORT_STEP" || commandId == "UG_FILE_EXPORT_STL") {
        const auto sourceId = activeDocTabIndex_ >= 0 ? docTabs_[activeDocTabIndex_].tabId : std::string{};
        const bool defaultStl = (commandId == "UG_FILE_EXPORT_STL");
        const auto& sourceName = currentWorkbench_ == AppWorkbench::Assemblies ? assyDoc_->name() : partDoc_->partName();
        const QString path = suppressPromptsForTests_
            ? QDir::temp().filePath(defaultStl ? "ugnx_autotest_export.stl" : "ugnx_autotest_export.step")
            : QFileDialog::getSaveFileName(
                this,
                defaultStl ? "导出高精度 STL 三角网格 (.stl)" : "导出工业标准 STEP AP242 / IGES / STL",
                QString::fromStdString(sourceName + (defaultStl ? ".stl" : ".step")),
                defaultStl ? "STL 网格 (*.stl);;Wavefront OBJ (*.obj)"
                           : "STEP AP242 (*.step *.stp);;IGES (*.iges);;STL 网格 (*.stl);;Wavefront OBJ (*.obj);;BREP (*.brep)");
        if (path.isEmpty()) return true;
        if (activeDocTabIndex_ < 0 || docTabs_[activeDocTabIndex_].tabId != sourceId) {
            setStatusPrompt("当前文档已切换，请重新选择导出文件。");
            return true;
        }

        std::vector<ImportedStepItem> items;
        auto collectBodies = [&](const PartDocument& part, const QString& instanceName, const RigidTransform& xf,
                                 const ColorRgba* overrideColor = nullptr) {
            for (const auto& b : part.activeBodies()) {
                if (!part.layers().isObjectVisible(b.bodyTag)) continue;
                const auto props = part.layers().objectProps(part.layers().allObjectProps().contains(b.bodyTag)
                    ? b.bodyTag : b.ownerFeatureTag);
                const auto name = instanceName.isEmpty() ? b.name : (instanceName + "/" + QString::fromStdString(b.name)).toStdString();
                if (b.brep.isNull()) continue;
                const auto color = overrideColor ? *overrideColor : (props.hasCustomColor ? props.color : part.material().baseColor);
                items.push_back({name, b.brep.transformed(xf), color, true, RigidTransform::identity(), props.faceColors});
            }
        };
        const bool hierarchy = currentWorkbench_ == AppWorkbench::Assemblies &&
            (path.endsWith(".step", Qt::CaseInsensitive) || path.endsWith(".stp", Qt::CaseInsensitive));
        if (currentWorkbench_ != AppWorkbench::Assemblies) {
            collectBodies(*partDoc_, {}, RigidTransform::identity());
        } else if (!hierarchy) {
            for (const auto& comp : assyDoc_->components()) {
                if (!comp.part || comp.isSubAssemblyNode || assyDoc_->isEffectivelySuppressed(comp) ||
                    !assyDoc_->isEffectivelyVisible(comp)) continue;
                collectBodies(*comp.part, QString::fromStdString(comp.instanceName), assyDoc_->designWorldTransform(comp),
                              comp.useOverrideColor ? &comp.overrideColor : nullptr);
            }
        }

        std::string err;
        ErrorCode rc = ErrorCode::Ok;
        if (hierarchy) {
            auto rootName = assyDoc_->name();
            const auto [prototypes, occurrences] = buildStepHierarchy({assyDoc_}, {}, rootName);
            if (occurrences.empty()) {
                setStatusPrompt("装配中没有可导出的未抑制几何体");
                return true;
            }
            rc = CadExchange::exportStepHierarchy(path.toStdString(), rootName, prototypes, occurrences,
                                                   StepSchemaVersion::AP242, &err);
        } else if (items.empty()) {
            setStatusPrompt("没有可导出的可见几何体");
            return true;
        } else if (path.endsWith(".brep", Qt::CaseInsensitive)) {
            TopoDS_Compound compound;
            BRep_Builder builder;
            builder.MakeCompound(compound);
            for (const auto& item : items) builder.Add(compound, item.body.shape());
            rc = CadExchange::exportBrep(path.toStdString(), BrepBody(compound), &err);
        } else if (path.endsWith(".iges", Qt::CaseInsensitive) || path.endsWith(".igs", Qt::CaseInsensitive)) {
            rc = exportDisplayedIges(path.toStdString(), items, err);
        } else if (path.endsWith(".stl", Qt::CaseInsensitive)) {
            std::vector<BrepBody> bs;
            for (const auto& it : items) bs.push_back(it.body);
            rc = CadExchange::exportStl(path.toStdString(), bs, true, 0.05, &err);
        } else if (path.endsWith(".obj", Qt::CaseInsensitive)) {
            rc = CadExchange::exportObj(path.toStdString(), items, 0.05, &err);
        } else {
            rc = CadExchange::exportStep(path.toStdString(), items, StepSchemaVersion::AP242, &err);
        }

        if (rc == ErrorCode::Ok) setStatusPrompt("成功导出三维交换文件: " + path);
        else if (!suppressPromptsForTests_) QMessageBox::warning(this, "导出失败", QString::fromStdString(err));
        return true;
    }
    if (commandId == "UG_FILE_EXPORT_DXF") {
        const auto tabId = activeDocTabIndex_ >= 0 ? docTabs_[activeDocTabIndex_].tabId : std::string{};
        if (!verifyDrawingExport(tabId)) return true;
        const QString path = suppressPromptsForTests_
            ? QDir::temp().filePath("ugnx_autotest_export.dxf")
            : QFileDialog::getSaveFileName(
                this, "导出 AutoCAD 分层矢量 DXF 图纸",
                QString::fromStdString(activeSheet().sourceDocumentName + ".dxf"), "AutoCAD DXF (*.dxf)");
        if (!path.isEmpty() && verifyDrawingExport(tabId)) {
            std::string err;
            if (DraftingEngine::exportSheetToDxf(activeSheet(), path.toStdString(), &err) == ErrorCode::Ok) {
                setStatusPrompt("成功导出分层工程图 DXF: " + path);
            } else if (!suppressPromptsForTests_) {
                QMessageBox::warning(this, "DXF 导出失败", QString::fromStdString(err));
            }
        }
        return true;
    }
    if (commandId == "UG_FILE_EXPORT_PDF") {
        const auto tabId = activeDocTabIndex_ >= 0 ? docTabs_[activeDocTabIndex_].tabId : std::string{};
        if (!verifyDrawingExport(tabId)) return true;
        const QString path = suppressPromptsForTests_
            ? QDir::temp().filePath("ugnx_autotest_export.pdf")
            : QFileDialog::getSaveFileName(
                this, "导出 1:1 高清矢量工程图 PDF / SVG",
                QString::fromStdString(activeSheet().sourceDocumentName + ".pdf"), "矢量 PDF (*.pdf);;矢量 SVG (*.svg)");
        if (!path.isEmpty() && verifyDrawingExport(tabId)) {
            std::string err;
            const ErrorCode rc = path.endsWith(".svg", Qt::CaseInsensitive)
                ? DraftingEngine::exportSheetToSvg(activeSheet(), path.toStdString(), &err)
                : DraftingEngine::exportSheetToPdf(activeSheet(), path.toStdString(), &err);
            if (rc == ErrorCode::Ok) setStatusPrompt("成功导出工程图纸: " + path);
            else if (!suppressPromptsForTests_) QMessageBox::warning(this, "导出失败", QString::fromStdString(err));
        }
        return true;
    }
    if (commandId == "UG_EDIT_UNDO" || commandId == "UG_EDIT_REDO") {
        if (blockUiPanel_->isCommandActive()) onBlockUiCancel();
        if (viewport3D_->isInSketchTask()) switchWorkbench(AppWorkbench::Modeling);
        const bool assembly = currentWorkbench_ == AppWorkbench::Assemblies && !isInContextWorkPart();
        const bool undo = commandId == "UG_EDIT_UNDO";
        const bool changed = assembly ? (undo ? assyDoc_->performUndo() : assyDoc_->performRedo())
                                      : (undo ? partDoc_->performUndo() : partDoc_->performRedo());
        if (changed) {
            markTabDirty(activeDocTabIndex_);
            viewport3D_->clearDisplayedComponentDof();
            viewport3D_->setInterferenceBodies({});
            viewport3D_->clearSelection();
            updateDrawingSheetsForPart();
            refreshAllNavigatorsAndViewport(false);
        }
        return true;
    }
    if (commandId == "UG_UI_THEME_TOGGLE") {
        themeMode_ = (themeMode_ == ThemeMode::HorizonLight) ? ThemeMode::HorizonDark : ThemeMode::HorizonLight;
        if (auto* app = qobject_cast<QApplication*>(QApplication::instance())) {
            HorizonTheme::applyToApplication(*app, themeMode_);
        }
        applyShellTheme();
        rebuildRibbonForWorkbench(currentWorkbench_);
        refreshAllNavigatorsAndViewport(false);
        return true;
    }

    // --- 2. Industrial Showcases ---
    if (commandId == "UG_DEMO_GEARBOX")    { buildParametricGearboxHousingShowcase(); return true; }
    if (commandId == "UG_DEMO_SHEETMETAL") { buildSheetMetalEnclosureShowcase(); return true; }
    if (commandId == "UG_DEMO_ASSEMBLY")   { buildAssemblyWithStandardFastenersShowcase(); return true; }
    if (commandId == "UG_DEMO_DRAWING")    { buildNationalStandardDrawingShowcase(); return true; }

    // --- 3. Sketch Task Environment (All 18 Commands) ---
    if (commandId == "UG_SKETCH_FINISH") {
        switchWorkbench(previous3DWorkbench_);
        refreshAllNavigatorsAndViewport(false);
        setStatusPrompt("已完成草图并自动重算关联三维特征");
        return true;
    }
    if (commandId == "UG_SKETCH_PROFILE")     { ensureActiveSketchTask(); viewport3D_->setSketchTool(SketchInteractiveTool::ProfileContinuous); return true; }
    if (commandId == "UG_SKETCH_LINE")        { ensureActiveSketchTask(); viewport3D_->setSketchTool(SketchInteractiveTool::Line); return true; }
    if (commandId == "UG_SKETCH_CIRCLE")      { ensureActiveSketchTask(); viewport3D_->setSketchTool(SketchInteractiveTool::CircleCenter); return true; }
    if (commandId == "UG_SKETCH_ARC")         { ensureActiveSketchTask(); viewport3D_->setSketchTool(SketchInteractiveTool::Arc3Point); return true; }
    if (commandId == "UG_SKETCH_RECTANGLE")   { ensureActiveSketchTask(); viewport3D_->setSketchTool(SketchInteractiveTool::Rectangle2Point); return true; }
    if (commandId == "UG_SKETCH_CENTER_RECT") { ensureActiveSketchTask(); viewport3D_->setSketchTool(SketchInteractiveTool::CenterRectangle); return true; }
    if (commandId == "UG_SKETCH_SLOT")        { ensureActiveSketchTask(); viewport3D_->setSketchTool(SketchInteractiveTool::ObroundSlot); return true; }
    if (commandId == "UG_SKETCH_POLYGON")     { ensureActiveSketchTask(); viewport3D_->setSketchTool(SketchInteractiveTool::RegularPolygon); return true; }
    if (commandId == "UG_SKETCH_SPLINE")      { ensureActiveSketchTask(); viewport3D_->setSketchTool(SketchInteractiveTool::StudioSpline); return true; }
    if (commandId == "UG_SKETCH_QUICK_TRIM")  { ensureActiveSketchTask(); viewport3D_->setSketchTool(SketchInteractiveTool::QuickTrim); return true; }
    if (commandId == "UG_SKETCH_FILLET")      { ensureActiveSketchTask(); viewport3D_->setSketchTool(SketchInteractiveTool::SketchFillet); return true; }
    if (commandId == "UG_SKETCH_CHAMFER")     { ensureActiveSketchTask(); viewport3D_->setSketchTool(SketchInteractiveTool::SketchChamfer); return true; }
    if (commandId == "UG_SKETCH_DIMENSION")   { ensureActiveSketchTask(); viewport3D_->setSketchTool(SketchInteractiveTool::RapidDimensionSmart); return true; }
    if (commandId == "UG_SKETCH_ELLIPSE") { ensureActiveSketchTask(); viewport3D_->setSketchTool(SketchInteractiveTool::EllipseCenter); return true; }
    if (commandId == "UG_SKETCH_ARC_CENTER") { ensureActiveSketchTask(); viewport3D_->setSketchTool(SketchInteractiveTool::ArcCenterEndpoints); return true; }
    if (commandId == "UG_SKETCH_CIRCLE_3PT") { ensureActiveSketchTask(); viewport3D_->setSketchTool(SketchInteractiveTool::Circle3Point); return true; }
    if (commandId == "UG_SKETCH_RECT_3PT") { ensureActiveSketchTask(); viewport3D_->setSketchTool(SketchInteractiveTool::RotatedRectangle3Pt); return true; }
    if (commandId == "UG_SKETCH_POINT") { ensureActiveSketchTask(); viewport3D_->setSketchTool(SketchInteractiveTool::SketchPoint); return true; }
    if (commandId == "UG_SKETCH_QUICK_EXTEND") { ensureActiveSketchTask(); viewport3D_->setSketchTool(SketchInteractiveTool::QuickExtend); return true; }
    if (commandId == "UG_SKETCH_MAKE_CORNER") { ensureActiveSketchTask(); viewport3D_->setSketchTool(SketchInteractiveTool::MakeCorner); return true; }
    if (commandId == "UG_SKETCH_TOGGLE_REFERENCE") {
        ensureActiveSketchTask();
        viewport3D_->togglePickedSketchConstruction();
        if (std::ranges::none_of(viewport3D_->pickedSketchEntities(), [](auto pick) { return !pick.second; })) {
            viewport3D_->setSketchTool(SketchInteractiveTool::SelectAndDrag);
            setStatusPrompt("请选择草图曲线，再按 J 切换参考构造线");
        }
        return true;
    }
    if (commandId == "UG_SKETCH_SLICE") {
        ensureActiveSketchTask();
        viewport3D_->setSketchSliceActive(!viewport3D_->isSketchSliceActive());
        return true;
    }
    if (commandId == "UG_SKETCH_DIAGNOSE_OPEN_ENDS") {
        if (auto* sk = ensureActiveSketchTask()) {
            viewport3D_->setShowOpenEndsDiagnostic(!viewport3D_->showOpenEndsDiagnostic());
            setStatusPrompt(QString("%1诊断 · 开放端点 %2 个，可移动曲线 %3 条")
                .arg(viewport3D_->showOpenEndsDiagnostic() ? "显示" : "隐藏")
                .arg(SketchSolverAndTools::findOpenProfileEnds(*sk).size())
                .arg(SketchSolverAndTools::findMovableCurveIds(*sk).size()));
        }
        return true;
    }
    if (commandId == "UG_SKETCH_INTERSECTION_CURVE") {
        const auto refs = viewport3D_->currentSelection();
        std::set<SafeTag> selected;
        for (const auto& ref : refs)
            if (auto* body = referencedBody(*partDoc_, ref)) selected.insert(body->bodyTag);
        if (auto* sk = ensureActiveSketchTask()) {
            size_t count = 0;
            partDoc_->pushUndoMark("生成相交曲线");
            for (const auto& body : partDoc_->activeBodies()) {
                if (body.isCurve || (selected.empty() ? !partDoc_->layers().isObjectVisible(body.bodyTag)
                                                     : !selected.contains(body.bodyTag))) continue;
                count += SketchSolverAndTools::intersect3DBodyWithSketchPlane(*sk, body.brep).size();
            }
            viewport3D_->reSolveActiveSketch();
            setStatusPrompt(QString("已生成 %1 条相交曲线").arg(count));
        }
        return true;
    }
    if (commandId == "UG_SKETCH_IMPORT_DXF") {
        auto* sk = ensureActiveSketchTask();
        if (!sk) return true;
        if (suppressPromptsForTests_) {
            setStatusPrompt("活动草图已就绪，可导入二维 DXF");
            return true;
        }
        const auto owner = partDoc_;
        SafeTag sketchTag = kNullTag;
        for (const auto& feature : owner->features())
            if (feature.ownedSketch.get() == sk) sketchTag = feature.tag;
        const auto path = QFileDialog::getOpenFileName(this, "导入 DXF 到草图", {}, "二维 DXF (*.dxf)");
        if (!path.isEmpty() && owner == partDoc_) {
            const auto* feature = owner->findFeature(sketchTag);
            if (!feature || !feature->ownedSketch || feature->ownedSketch.get() != viewport3D_->activeSketch()) return true;
            sk = feature->ownedSketch.get();
            Sketch imported = *sk;
            const auto result = SketchSolverAndTools::importDxfIntoSketch(imported, path.toStdString());
            if (result.ok()) {
                partDoc_->pushUndoMark("导入草图 DXF");
                *sk = std::move(imported);
                viewport3D_->reSolveActiveSketch();
                setStatusPrompt(QString("已导入 %1 个 DXF 图元").arg(*result.value));
            } else setStatusPrompt(QString::fromStdString(result.message));
        }
        return true;
    }
    if (commandId == "UG_SKETCH_PATTERN" || commandId == "UG_SKETCH_MOVE_CURVE") {
        ensureActiveSketchTask();
        viewport3D_->setSketchTool(SketchInteractiveTool::PickConstraintEntities);
        openBlockUiForCommand(commandId);
        return true;
    }
    if (commandId == "UG_SKETCH_REATTACH") {
        SafeTag sketch = kNullTag;
        if (auto* item = partNavTree_->currentItem()) sketch = item->data(0, kRoleFeatureTag).toULongLong();
        for (const auto& f : partDoc_->features())
            if (f.ownedSketch && f.ownedSketch.get() == viewport3D_->activeSketch()) sketch = f.tag;
        if (currentWorkbench_ == AppWorkbench::SketchTask) switchWorkbench(AppWorkbench::Modeling);
        openBlockUiForCommand(commandId, sketch);
        return true;
    }
    if (commandId == "UG_SKETCH_OFFSET") {
        ensureActiveSketchTask();
        viewport3D_->setSketchTool(SketchInteractiveTool::SketchOffset);
        openBlockUiForCommand("UG_SKETCH_OFFSET", kNullTag);
        return true;
    }
    if (commandId == "UG_SKETCH_MIRROR") {
        ensureActiveSketchTask();
        viewport3D_->setSketchTool(SketchInteractiveTool::SketchMirror);
        setStatusPrompt("镜像草图曲线：先点击要镜像的曲线，再点击作为对称轴的直线");
        return true;
    }
    if (commandId == "UG_SKETCH_PROJECT") {
        const auto preSel = viewport3D_->currentSelection();
        Sketch* sk = ensureActiveSketchTask();
        viewport3D_->setSketchTool(SketchInteractiveTool::SketchProject3D);
        if (sk && !preSel.empty()) {
            for (const auto& r : preSel) {
                if (const auto* bObj = resolvePartBodyForRef(*partDoc_, r)) {
                    if (r.kind == SubshapeKind::Edge) {
                        const int eIdx = bObj->brep.resolveEdgeRef(r);
                        if (eIdx >= 1) SketchSolverAndTools::project3DEdgeIntoSketch(*sk, bObj->brep, eIdx);
                    } else if (r.kind == SubshapeKind::Face) {
                        const int fIdx = bObj->brep.resolveFaceRef(r);
                        if (fIdx >= 1) SketchSolverAndTools::project3DFaceLoopsIntoSketch(*sk, bObj->brep, fIdx);
                    }
                }
            }
            viewport3D_->reSolveActiveSketch();
        }
        setStatusPrompt("投影曲线：点击底层三维实体边或平面即可正交投影至当前草图");
        return true;
    }
    if (commandId == "UG_SKETCH_CONSTRAINT") {
        ensureActiveSketchTask();
        viewport3D_->setSketchTool(SketchInteractiveTool::PickConstraintEntities);
        openBlockUiForCommand("UG_SKETCH_CONSTRAINT", kNullTag);
        return true;
    }

    if (commandId == "UG_MODELING_REMOVE_PARAMETERS" || commandId == "UG_MODELING_FEATURE_REPLAY") {
        if (currentWorkbench_ != AppWorkbench::Modeling) switchWorkbench(AppWorkbench::Modeling);
        if (commandId == "UG_MODELING_REMOVE_PARAMETERS") {
            partDoc_->pushUndoMark("移除参数");
            const bool ok = partDoc_->removeParameters();
            viewport3D_->clearSelection();
            refreshAllNavigatorsAndViewport(false);
            setStatusPrompt(ok ? "已将实体转换为无参数导入体" : "无法移除当前模型参数");
        } else {
            if (suppressPromptsForTests_) {
                for (int i = 0; i < static_cast<int>(partDoc_->features().size()); ++i)
                    partDoc_->setRollbackIndex(i);
                partDoc_->setRollbackIndex(-1);
            } else {
                partDoc_->setRollbackIndex(partDoc_->features().size() > 1 ? 0 : -1);
                resourceTabs_->setCurrentIndex(0);
                rollbackSlider_->setFocus();
            }
            refreshAllNavigatorsAndViewport(false);
            setStatusPrompt("使用模型历史回滚条或左右方向键逐步回放特征");
        }
        return true;
    }
    // --- 4. Block-UI Driven Datums, Solid, Sync, Curve, Surface & Sheet Metal Commands ---
    static const std::set<QString> kBlockUi3DCommands = {
        "UG_EDIT_MOVE_OBJECT",
        "UG_DATUM_PLANE", "UG_DATUM_AXIS", "UG_DATUM_CSYS",
        "UG_MODELING_EXTRUDED_FEATURE", "UG_MODELING_REVOLVED_FEATURE",
        "UG_MODELING_HOLE_FEATURE", "UG_MODELING_THREAD_FEATURE",
        "UG_MODELING_SWEEP_FEATURE", "UG_MODELING_TUBE_FEATURE", "UG_MODELING_LOFT_FEATURE",
        "UG_MODELING_BLOCK_FEATURE", "UG_MODELING_CYLINDER_FEATURE",
        "UG_MODELING_CONE_FEATURE", "UG_MODELING_SPHERE_FEATURE",
        "UG_MODELING_BLENDS_EDGE", "UG_MODELING_CHAMFER_FEATURE",
        "UG_MODELING_HOLLOW_FEATURE", "UG_MODELING_DRAFT_FEATURE", "UG_MODELING_RIB_FEATURE",
        "UG_MODELING_UNITE", "UG_MODELING_SUBTRACT", "UG_MODELING_INTERSECT", "UG_MODELING_SPLIT_FEATURE",
        "UG_MODELING_PATTERN_LINEAR", "UG_MODELING_PATTERN_CIRCULAR", "UG_MODELING_MIRROR_FEATURE",
        "UG_MODELING_PATTERN_ALONG_CURVE", "UG_MODELING_TEXT_EMBOSS", "UG_MODELING_GROOVE",
        "UG_MODELING_SLOT", "UG_MODELING_TRIM_BODY", "UG_MODELING_DIVIDE_FACE",
        "UG_MODELING_FACE_BLEND", "UG_MODELING_SCALE_BODY", "UG_MODELING_EXTRACT_GEOMETRY",
        "UG_ADM_MOVE_FACE", "UG_ADM_PULL_FACE", "UG_ADM_DELETE_FACE", "UG_ADM_RESIZE_BLEND", "UG_ADM_RESIZE_FACE",
        "UG_CURVE_HELIX", "UG_CURVE_STUDIO_SPLINE", "UG_CURVE_BRIDGE", "UG_CURVE_INTERSECT",
        "UG_SURF_RULED", "UG_SURF_THROUGH_CURVES", "UG_SURF_FILL_NSIDED",
        "UG_SURF_OFFSET", "UG_SURF_TRIM", "UG_SURF_SEW", "UG_SURF_THICKEN",
        "UG_SMD_FLANGE", "UG_SMD_CONTOUR_FLANGE", "UG_SMD_HEM", "UG_SMD_CUTOUT", "UG_SMD_DIMPLE",
    };
    if (kBlockUi3DCommands.count(commandId) > 0 || modelingPanelKind(commandId) || isSheetMetalMutatingSubCmd(commandId)) {
        if (commandId.startsWith("UG_SMD_")) {
            if (currentWorkbench_ == AppWorkbench::Gateway || currentWorkbench_ == AppWorkbench::Drafting) {
                switchWorkbench(AppWorkbench::SheetMetal);
            }
        } else if (currentWorkbench_ == AppWorkbench::Gateway || currentWorkbench_ == AppWorkbench::Drafting ||
                   currentWorkbench_ == AppWorkbench::SketchTask) {
            switchWorkbench(AppWorkbench::Modeling);
        }
        openBlockUiForCommand(commandId, kNullTag);
        return true;
    }

    // Sheet Metal Tab, Unbend & Flat Pattern
    if (commandId == "UG_SMD_TAB") {
        partDoc_->pushUndoMark("钣金突出块");
        if (partDoc_->materialSource() == MaterialSource::DefaultAssumed) partDoc_->setMaterialId("stainless_304");
        FeatureRecord smRec;
        smRec.tag = partDoc_->allocateTag();
        smRec.kind = FeatureKind::SheetMetalPart;
        smRec.name = "钣金突出块基体 (T=1.5mm)";
        smRec.ownedSheetMetal = std::make_shared<SheetMetalPartModel>();
        smRec.ownedSheetMetal->baseTabPolygonUV = {{-60, -40}, {60, -40}, {60, 40}, {-60, 40}};
        const SafeTag smTag = partDoc_->addFeature(std::move(smRec), true);
        if (currentWorkbench_ == AppWorkbench::Gateway || currentWorkbench_ == AppWorkbench::Drafting) {
            switchWorkbench(AppWorkbench::SheetMetal);
        }
        refreshAllNavigatorsAndViewport(true);
        markTabDirty(activeDocTabIndex_);
        openBlockUiForCommand("UG_SMD_TAB", smTag);
        return true;
    }
    if (commandId == "UG_SMD_UNBEND_TOGGLE" || commandId == "UG_SMD_FLAT_PATTERN" ||
        commandId == "UG_SMD_EXPORT_LASER_DXF") {
        const auto& picked = viewport3D_->currentSelection();
        auto* sheet = activeSheetMetalFeature(*partDoc_, picked.empty() ? kNullTag : picked.front().sceneBodyTag);
        if (!sheet) {
            setStatusPrompt("请选择钣金实体，或先创建钣金突出块、将实体转换为钣金");
            return true;
        }
        const SafeTag sheetTag = sheet->tag;
        if (commandId == "UG_SMD_UNBEND_TOGGLE") {
            const bool unbend = !sheet->ownedSheetMetal->currentlyUnbent;
            std::optional<FlatPatternResult> unfolded;
            if (unbend) {
                auto flat = currentSheetFlatPattern(*partDoc_, sheet);
                if (!flat.ok()) {
                    setStatusPrompt(QString::fromStdString(flat.message));
                    return true;
                }
                unfolded = std::move(*flat.value);
            }
            const int mark = partDoc_->undoManager().setMark(UndoVisibility::VisibleToUser,
                unbend ? "展开钣金" : "重新折弯", partDoc_->serializeForUndoMark());
            sheet->ownedSheetMetal->currentlyUnbent = unbend;
            std::string error;
            if (regeneratePart(&error) != ErrorCode::Ok) {
                if (auto* saved = partDoc_->findFeature(sheetTag); saved && saved->ownedSheetMetal)
                    saved->ownedSheetMetal->currentlyUnbent = !unbend;
                regeneratePart();
                partDoc_->undoManager().discardMark(mark);
                setStatusPrompt("钣金切换失败，已恢复原状态 · " + QString::fromStdString(error));
                return true;
            }
            markTabDirty(activeDocTabIndex_);
            updateDrawingSheetsForPart();
            if (unfolded) refreshSheetMetalFlatPattern(*unfolded);
            refreshAllNavigatorsAndViewport(true);
            setStatusPrompt(unbend ? "钣金已展开，按中性层 K 因子计算折弯补偿" : "钣金已恢复三维折弯成形态");
            return true;
        }
        if (commandId == "UG_SMD_EXPORT_LASER_DXF") {
            const auto source = partDoc_;
            const auto tabId = docTabs_[activeDocTabIndex_].tabId;
            const QString cutting = "仅切割轮廓 (*.dxf)";
            QString selectedFilter = cutting;
            const QString path = suppressPromptsForTests_ ? QDir::temp().filePath("ugnx_laser_flat.dxf") :
                QFileDialog::getSaveFileName(this, "导出 1:1 激光展开 DXF",
                    QString::fromStdString(source->partName() + "_flat.dxf"),
                    cutting + ";;切割轮廓及折弯标注 (*.dxf)", &selectedFilter);
            if (path.isEmpty()) return true;
            if (partDoc_ != source || activeDocTabIndex_ < 0 || docTabs_[activeDocTabIndex_].tabId != tabId) {
                setStatusPrompt("当前零件已切换，请重新导出激光展开 DXF");
                return true;
            }
            const auto flat = currentSheetFlatPattern(*partDoc_, partDoc_->findFeature(sheetTag));
            if (!flat.ok()) {
                setStatusPrompt(QString::fromStdString(flat.message));
                return true;
            }
            std::string error;
            const auto result = DraftingEngine::exportFlatPatternToLaserDxf(
                *flat.value, path.toStdString(), &error, selectedFilter == cutting);
            setStatusPrompt(result == ErrorCode::Ok ? "已导出 1:1 激光展开 DXF · " + path :
                            "激光展开 DXF 导出失败 · " + QString::fromStdString(error));
            return true;
        }

        auto flat = currentSheetFlatPattern(*partDoc_, sheet);
        if (!flat.ok()) {
            setStatusPrompt(QString::fromStdString(flat.message));
            return true;
        }
        DrawingSheet drawing;
        drawing.sheetName = "钣金展开下料图 (" + partDoc_->partName() + ")";
        drawing.titleBlock.drawingTitle = drawing.sheetName;
        drawing.titleBlock.materialText = partDoc_->material().nameZh;
        auto& view = drawing.views.emplace_back();
        view.viewId = 1;
        view.name = "钣金 1:1 激光下料展开图";
        view.sheetPositionMm = {185.0, 155.0};
        DraftingEngine::populateFlatPatternView(view, *flat.value);
        appendDrawingSheet(std::move(drawing));
        markTabDirty(activeDocTabIndex_);
        latestFlatPattern_ = std::move(*flat.value);
        draftingCanvas_->zoomToFitSheet();
        setStatusPrompt(QString("下料净毛坯尺寸 %1 × %2 mm，含折弯线与角度标注")
            .arg(latestFlatPattern_->blankWidthMm, 0, 'f', 2)
            .arg(latestFlatPattern_->blankHeightMm, 0, 'f', 2));
        return true;
    }

    if (commandId == "UG_ASSY_MAKE_WORK_PART" || commandId == "UG_ASSY_RETURN_PARENT") {
        if (parentPartDoc_ || commandId == "UG_ASSY_RETURN_PARENT") activateWorkPart(kNullTag);
        else {
            switchWorkbench(AppWorkbench::Assemblies);
            const auto tag = resolveEditableLeafComponent(selectedComponentTag());
            if (tag) activateWorkPart(tag);
            else setStatusPrompt("请先装入组件");
        }
        return true;
    }
    if (commandId == "UG_ASSY_NEW_SUBASSEMBLY") {
        switchWorkbench(AppWorkbench::Assemblies);
        SafeTag parent = kNullTag;
        if (auto* item = assyNavTree_->currentItem()) {
            if (const auto* node = assyDoc_->findComponent(item->data(0, Qt::UserRole).toULongLong()))
                parent = node->isSubAssemblyNode ? node->instanceTag : node->parentComponentTag;
        }
        const auto owner = assyDoc_;
        QString name = QString("子装配 %1").arg(assyDoc_->components().size() + 1);
        if (!suppressPromptsForTests_)
            name = QInputDialog::getText(this, "新建子装配", "分组名称", QLineEdit::Normal, name).trimmed();
        if (!name.isEmpty() && assyDoc_ == owner && currentWorkbench_ == AppWorkbench::Assemblies &&
            (!parent || owner->findComponent(parent))) {
            assyDoc_->pushUndoMark("新建子装配");
            if (!assyDoc_->createSubAssemblyNode(name.toStdString(), parent)) setStatusPrompt("无法创建子装配");
            else markTabDirty(activeDocTabIndex_);
            refreshAllNavigatorsAndViewport();
        }
        return true;
    }
    if (commandId == "UG_ASSY_SHOW_DOF") {
        switchWorkbench(AppWorkbench::Assemblies);
        const auto tag = selectedComponentTag();
        if (tag) {
            const auto dof = assyDoc_->analyzeComponentDof(tag);
            viewport3D_->setDisplayedComponentDof(dof);
            showTextReport("剩余自由度", QString::fromStdString(dof.summaryZh));
        } else {
            viewport3D_->clearDisplayedComponentDof();
            setStatusPrompt("请选择装配组件");
        }
        return true;
    }
    if (isAssemblyDesignPanel(commandId)) {
        switchWorkbench(AppWorkbench::Assemblies);
        openBlockUiForCommand(commandId);
        return true;
    }

    // --- 5. Assemblies & All 12 GB/ISO Reuse Library Commands ---
    if (commandId == "UG_ASSY_ADD_COMPONENT" ||
        commandId == "UG_ASSY_MOVE_COMPONENT" ||
        commandId == "UG_ASSY_MATE_TOUCH" ||
        commandId == "UG_ASSY_MATE_CONCENTRIC" ||
        commandId == "UG_ASSY_MATE_DISTANCE") {
        switchWorkbench(AppWorkbench::Assemblies);
        openBlockUiForCommand(commandId, kNullTag);
        return true;
    }
    if (commandId == "UG_ASSY_EXPLODE_TOGGLE") {
        switchWorkbench(AppWorkbench::Assemblies);
        assyDoc_->pushUndoMark("切换爆炸视图");
        const bool nextState = !assyDoc_->isExplodedViewActive();
        if (nextState) assyDoc_->autoComputeRadialAxialExplosion(1.65);
        assyDoc_->setExplodedViewActive(nextState);
        refreshAllNavigatorsAndViewport(true);
        setStatusPrompt(nextState ? "已激活三维装配爆炸视图 (含双点划拆装轨迹线)" : "已恢复装配收拢状态");
        return true;
    }
    if (commandId == "UG_ASSY_INTERFERENCE") {
        switchWorkbench(AppWorkbench::Assemblies);
        const auto assembly = assyDoc_;
        double requiredClearanceMm = 0;
        if (!suppressPromptsForTests_) {
            bool ok = false;
            requiredClearanceMm = QInputDialog::getDouble(this, "装配干涉检查", "最小安全间隙 (mm，0 仅检查干涉)",
                                                           0, 0, 1e6, 4, &ok);
            if (!ok || assyDoc_ != assembly || currentWorkbench_ != AppWorkbench::Assemblies) return true;
        }
        std::vector<InterferencePair> pairs;
        try {
            pairs = assembly->runInterferenceCheckWithClearance(requiredClearanceMm);
        } catch (const std::exception& ex) {
            viewport3D_->setInterferenceBodies({});
            setStatusPrompt("装配干涉检查失败 · " + QString::fromUtf8(ex.what()));
            return true;
        }
        std::vector<BrepBody> redBodies;
        QString report = "装配间隙与干涉分析结果:\n";
        int hitCount = 0;
        for (const auto& p : pairs) {
            if (p.interferes) {
                ++hitCount;
                redBodies.push_back(p.interferenceVolumeBody);
                report += QString("⚠ 干涉: [%1] ↔ [%2], 干涉体积 = %3 mm³\n")
                    .arg(QString::fromStdString(p.bodyAName), QString::fromStdString(p.bodyBName))
                    .arg(p.interferenceVolumeMm3, 0, 'f', 2);
            } else {
                report += QString("间隙不足 [%1] ↔ [%2]  %3 mm < %4 mm\n")
                    .arg(QString::fromStdString(p.bodyAName), QString::fromStdString(p.bodyBName))
                    .arg(p.minClearanceMm, 0, 'g', 6).arg(requiredClearanceMm);
            }
        }
        if (pairs.empty()) report += "未检测到实体干涉或间隙不足。";
        viewport3D_->setInterferenceBodies(redBodies);
        setStatusPrompt(QString("装配检查完成，%1 处干涉，%2 处间隙不足").arg(hitCount).arg(pairs.size() - hitCount));
        if (!suppressPromptsForTests_) {
            QMessageBox::information(this, "三维干涉检查报告", report);
        }
        return true;
    }
    if (commandId == "UG_REUSE_HEX_BOLT" ||
        commandId == "UG_REUSE_SOCKET_SCREW" ||
        commandId == "UG_REUSE_CSINK_SCREW" ||
        commandId == "UG_REUSE_HEX_NUT" ||
        commandId == "UG_REUSE_FLAT_WASHER" ||
        commandId == "UG_REUSE_SPRING_WASHER" ||
        commandId == "UG_REUSE_CYL_PIN" ||
        commandId == "UG_REUSE_FLAT_KEY" ||
        commandId == "UG_REUSE_RETAINING_RING" ||
        commandId == "UG_REUSE_BEARING" ||
        commandId == "UG_REUSE_SPUR_GEAR" ||
        commandId == "UG_REUSE_STRUCTURAL_BEAM") {
        openStandardPartConfiguratorDialog(commandId);
        return true;
    }

    // --- 6. Tools, Engineering Analysis & 3D MBD PMI Commands ---
    if (commandId == "UG_TOOLS_EXPRESSIONS") {
        if (currentWorkbench_ == AppWorkbench::Gateway) switchWorkbench(AppWorkbench::Modeling);
        resourceTabs_->setCurrentIndex(3);
        if (suppressPromptsForTests_) {
            partDoc_->expressions().setExpression("auto_expr", "100");
            refreshAllNavigatorsAndViewport(false);
            return true;
        }
        bool ok = false;
        const auto owner = partDoc_;
        const QString name = QInputDialog::getText(this, "新建参数化表达式", "变量名 (如 length / wall_thk):", QLineEdit::Normal, "custom_len", &ok);
        if (!ok || name.isEmpty() || partDoc_ != owner) return true;
        const QString form = QInputDialog::getText(this, "新建参数化表达式", "公式 (如 120 或 width / 2 + 10):", QLineEdit::Normal, "100", &ok);
        if (!ok || form.isEmpty() || partDoc_ != owner) return true;
        partDoc_->expressions().setExpression(name.toStdString(), form.toStdString());
        refreshAllNavigatorsAndViewport(false);
        return true;
    }
    if (commandId == "UG_TOOLS_MATERIAL") {
        const auto& mats = MaterialLibrary::builtinMaterials();
        const auto owner = partDoc_;
        auto assignMaterial = [&](const std::string& id) {
            if (partDoc_ != owner) return;
            owner->pushUndoMark("指派工程材料");
            owner->setMaterialId(id);
            owner->setMaterialSource(MaterialSource::UserConfirmed);
            markTabDirty(activeDocTabIndex_);
        };
        if (suppressPromptsForTests_) {
            if (!mats.empty()) assignMaterial(mats.front().id);
            refreshAllNavigatorsAndViewport(false);
            return true;
        }
        QStringList items;
        int cur = 0;
        for (int i = 0; i < static_cast<int>(mats.size()); ++i) {
            if (mats[static_cast<std::size_t>(i)].id == partDoc_->materialId()) cur = i;
            items << QString("%1 (ρ=%2 kg/m³)")
                .arg(QString::fromStdString(mats[static_cast<std::size_t>(i)].nameZh))
                .arg(mats[static_cast<std::size_t>(i)].densityKgPerM3, 0, 'f', 0);
        }
        bool ok = false;
        const QString picked = QInputDialog::getItem(this, "指派工程材料", "选择标准金属/工程塑料材质:", items, cur, false, &ok);
        if (ok) {
            const int idx = items.indexOf(picked);
            if (idx >= 0) {
                assignMaterial(mats[static_cast<std::size_t>(idx)].id);
                refreshAllNavigatorsAndViewport(false);
            }
        }
        return true;
    }
    if (commandId == "UG_TOOLS_LAYERS") {
        openLayerManagerDialog();
        return true;
    }
    if (commandId == "UG_TOOLS_JOURNAL_RECORD") {
        openJournalMacroDialog();
        return true;
    }
    if (isEngineeringDiagnostic(commandId) || commandId == "UG_ANALYZE_MEASURE" ||
        commandId == "UG_ANALYZE_MASS_PROPS" ||
        commandId == "UG_ANALYZE_DEVIATION" ||
        commandId == "UG_PMI_LINEAR_DIM" ||
        commandId == "UG_PMI_GDT_FCF") {
        if (currentWorkbench_ == AppWorkbench::Gateway || currentWorkbench_ == AppWorkbench::Drafting) {
            switchWorkbench(AppWorkbench::Modeling);
        }
        openBlockUiForCommand(commandId, kNullTag);
        return true;
    }
    if (commandId == "UG_ANALYZE_ZEBRA") {
        if (currentWorkbench_ == AppWorkbench::Gateway || currentWorkbench_ == AppWorkbench::Drafting) {
            switchWorkbench(AppWorkbench::Modeling);
        }
        setDisplayStyle(
            viewport3D_->renderStyle() == RenderStyleMode::ZebraAnalysis
                ? RenderStyleMode::ShadedWithEdges
                : RenderStyleMode::ZebraAnalysis);
        return true;
    }
    if (commandId == "UG_ANALYZE_CURVATURE") {
        if (currentWorkbench_ == AppWorkbench::Gateway || currentWorkbench_ == AppWorkbench::Drafting)
            switchWorkbench(AppWorkbench::Modeling);
        const bool assembly = currentWorkbench_ == AppWorkbench::Assemblies;
        const auto& selection = viewport3D_->currentSelection();
        TopoRef ref = selection.empty() ? TopoRef{} : selection.front();
        if (assembly && selection.empty()) ref.componentInstanceTag = selectedComponentTag();
        auto target = analysisTarget(*partDoc_, *assyDoc_, ref, assembly, true);
        if (isInContextWorkPart() && !ref.componentInstanceTag) {
            if (const auto* work = assyDoc_->activeWorkComponent())
                target.worldXf = assyDoc_->designWorldTransform(*work);
        }
        auto* body = target.body;
        viewport3D_->setCurvatureComb({});
        if (!body) {
            setStatusPrompt("请选择可分析的实体或组件。");
            return true;
        }
        const auto stats = AnalysisOps::computeSurfaceCurvatureMap(body->brep, body->mesh, false);
        const QString title = "平均曲率 H (1/mm)";
        const bool pickedEdge = ref.kind == SubshapeKind::Edge;
        const int edge = pickedEdge ? body->brep.resolveEdgeRef(ref) : 1;
        if (edge >= 1 && edge <= body->brep.edgeCount()) {
            auto comb = AnalysisOps::computeEdgeCurvatureComb(body->brep, edge, pickedEdge ? 64 : 48, pickedEdge ? 200 : 160);
            if (assembly) for (auto& tooth : comb) {
                tooth.curvePoint = target.worldXf.applyPoint(tooth.curvePoint);
                tooth.combTipPoint = target.worldXf.applyPoint(tooth.combTipPoint);
            }
            viewport3D_->setCurvatureComb(comb);
        }
        viewport3D_->setHeatmapLegend(title, stats);
        setDisplayStyle(RenderStyleMode::ScalarHeatmap);
        setStatusPrompt(QString("%1  面积加权平均 %2，范围 [%3, %4]，有效覆盖率 %5%，未知面积 %6 mm²")
            .arg(title).arg(stats.areaWeightedMean, 0, 'g', 6).arg(stats.minValue, 0, 'g', 6)
            .arg(stats.maxValue, 0, 'g', 6).arg(stats.coverageRatio * 100.0, 0, 'f', 2)
            .arg(stats.unknownAreaMm2, 0, 'g', 6));
        return true;
    }

    // --- 7. View & Section Display Style Commands ---
    if (commandId == "UG_VIEW_FIT") {
        if (currentWorkbench_ == AppWorkbench::Drafting) draftingCanvas_->zoomToFitSheet();
        else viewport3D_->fitViewToScene();
        return true;
    }
    if (commandId == "UG_VIEW_SNAP_ORTHO") {
        if (viewport3D_) viewport3D_->snapToClosestOrthographicView();
        setStatusPrompt("相机已对齐至最近标准正交平面视图 (F8)");
        return true;
    }
    if (commandId == "UG_VIEW_SECTION_TOGGLE") {
        if (currentWorkbench_ == AppWorkbench::Gateway || currentWorkbench_ == AppWorkbench::Drafting) {
            switchWorkbench(AppWorkbench::Modeling);
        }
        openBlockUiForCommand("UG_VIEW_SECTION_TOGGLE", kNullTag);
        return true;
    }
    if (commandId == "UG_VIEW_SHADED_EDGES") {
        if (viewport3D_) setDisplayStyle(RenderStyleMode::ShadedWithEdges);
        return true;
    }
    if (commandId == "UG_VIEW_WIREFRAME") {
        if (viewport3D_) setDisplayStyle(RenderStyleMode::Wireframe);
        return true;
    }
    if (commandId == "UG_VIEW_XRAY") {
        if (viewport3D_) setDisplayStyle(RenderStyleMode::TranslucentXRay);
        return true;
    }

    // --- 8. 2D Engineering Drafting Commands ---
    if (commandId == "UG_DRAFT_NEW_SHEET") {
        const auto tabId = activeDocTabIndex_ >= 0 ? docTabs_[activeDocTabIndex_].tabId : std::string{};
        DrawingSheet newSh;
        newSh.sheetId = static_cast<SafeTag>(drawingSheets_.size() + 1);
        newSh.size = DrawingSheetSize::A3_Landscape;
        newSh.standard = DrawingStandard::GB_T;
        newSh.sheetName = QString("图纸页 %1 (GB A3)").arg(newSh.sheetId).toStdString();
        newSh.titleBlock.drawingTitle = drawingUsesAssembly() ? assyDoc_->name() + " 装配图" : partDoc_->partName();
        newSh.titleBlock.materialText = drawingUsesAssembly() ? "组合件" : partDoc_->material().nameZh;
        bool autoViews = true;

        if (!suppressPromptsForTests_) {
            QDialog dlg(this);
            dlg.setWindowTitle("新建国标 / ISO 工程图纸页 (GB/T 14689)");
            auto* form = new QFormLayout(&dlg);
            auto* sizeCb = new QComboBox(&dlg);
            sizeCb->addItems({
                "A4 横装 (297 × 210 mm)",
                "A4 竖装 (210 × 297 mm)",
                "A3 横装 (420 × 297 mm)",
                "A2 横装 (594 × 420 mm)",
                "A1 横装 (841 × 594 mm)",
                "A0 横装 (1189 × 841 mm)"});
            sizeCb->setCurrentIndex(2);
            auto* stdCb = new QComboBox(&dlg);
            stdCb->addItems({"GB/T 中国机械制图标准 (第一角)", "ISO 国际标准 (第一角)", "ASME 第三角投影"});
            auto* titleEd = new QLineEdit(QString::fromStdString(newSh.titleBlock.drawingTitle), &dlg);
            auto* numEd = new QLineEdit(QString("RG-GB-0%1").arg(newSh.sheetId), &dlg);
            auto* autoChk = new QCheckBox("创建后一键投影标准三视图与剖视图", &dlg);
            autoChk->setChecked(true);
            form->addRow("标准图幅规格:", sizeCb);
            form->addRow("制图投影标准:", stdCb);
            form->addRow("标题栏图样名称:", titleEd);
            form->addRow("图样代号:", numEd);
            form->addRow("", autoChk);
            auto* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);
            connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
            connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
            form->addRow(bb);
            if (dlg.exec() != QDialog::Accepted) return true;
            if (tabId != (activeDocTabIndex_ >= 0 ? docTabs_[activeDocTabIndex_].tabId : std::string{})) {
                setStatusPrompt("源文档已切换，请重新创建图纸");
                return true;
            }

            newSh.size = static_cast<DrawingSheetSize>(sizeCb->currentIndex());
            newSh.standard = static_cast<DrawingStandard>(stdCb->currentIndex());
            newSh.titleBlock.drawingTitle = titleEd->text().toStdString();
            newSh.titleBlock.drawingNumber = numEd->text().toStdString();
            newSh.sheetName = QString("图纸页 %1 (%2)").arg(newSh.sheetId).arg(sizeCb->currentText().left(2)).toStdString();
            autoViews = autoChk->isChecked();
        }

        if (autoViews) createStandardDrawingViews(newSh, 0.75);
        appendDrawingSheet(std::move(newSh));
        draftingCanvas_->zoomToFitSheet();
        return true;
    }
    static const std::map<QString, DraftingInteractiveMode> draftingModes{
        {"UG_DRAFT_HALF_SECTION", DraftingInteractiveMode::PlaceHalfSectionView},
        {"UG_DRAFT_BREAKOUT_SECTION", DraftingInteractiveMode::PlaceBreakOutSectionView},
        {"UG_DRAFT_BROKEN_VIEW", DraftingInteractiveMode::PlaceBrokenView},
        {"UG_DRAFT_ANGULAR_DIM", DraftingInteractiveMode::AddAngularDimension},
        {"UG_DRAFT_CHAMFER_DIM", DraftingInteractiveMode::AddChamferDimension},
        {"UG_DRAFT_ORDINATE_DIM", DraftingInteractiveMode::AddOrdinateDimension},
        {"UG_DRAFT_HOLE_CALLOUT", DraftingInteractiveMode::AddHoleThreadCallout},
        {"UG_DRAFT_DATUM_SYMBOL", DraftingInteractiveMode::AddDatumTriangle},
        {"UG_DRAFT_WELD_SYMBOL", DraftingInteractiveMode::AddWeldSymbol},
    };
    if (auto it = draftingModes.find(commandId); it != draftingModes.end()) {
        switchWorkbench(AppWorkbench::Drafting);
        draftingCanvas_->setInteractiveMode(it->second);
        return true;
    }
    if (commandId == "UG_DRAFT_EDIT_TITLEBLOCK") {
        switchWorkbench(AppWorkbench::Drafting);
        if (suppressPromptsForTests_) {
            auto& block = activeSheet().titleBlock;
            block.drawingNumber = "GB-A3-" + std::to_string(activeSheet().sheetId);
            block.drawingTitle = activeSheet().sheetName;
            draftingCanvas_->update();
        } else draftingCanvas_->openTitleBlockEditorDialog();
        return true;
    }
    if (commandId == "UG_DRAFT_EXPORT_BOM_CSV" || commandId == "UG_DRAFT_EXPORT_MULTIPDF") {
        switchWorkbench(AppWorkbench::Drafting);
        const bool csv = commandId == "UG_DRAFT_EXPORT_BOM_CSV";
        const auto tabId = docTabs_[activeDocTabIndex_].tabId;
        if (!verifyDrawingExport(tabId, !csv)) return true;
        const QString name = csv ? "BOM.csv" : "图纸.pdf";
        std::optional<QTemporaryDir> scratch;
        QString path;
        if (suppressPromptsForTests_) {
            scratch.emplace();
            if (scratch->isValid()) path = scratch->filePath(name);
        } else path = QFileDialog::getSaveFileName(this, "导出工程图", name, csv ? "CSV (*.csv)" : "PDF (*.pdf)");
        if (path.isEmpty() || !verifyDrawingExport(tabId, !csv)) return true;
        if (csv) {
            if (drawingUsesAssembly()) DraftingEngine::updateSheetFromAssembly(activeSheet(), *assyDoc_, true);
            else DraftingEngine::updateSheetFromPart(activeSheet(), *partDoc_);
            draftingCanvas_->update();
        }
        std::string error;
        const auto status = csv ? DraftingEngine::exportBomToCsv(activeSheet(), path.toStdString(), &error) :
                                  DraftingEngine::exportMultiSheetToPdf(drawingSheets_, path.toStdString(), &error);
        setStatusPrompt(status == ErrorCode::Ok ? "已导出 " + name : QString::fromStdString(error));
        return true;
    }
    if (commandId == "UG_DRAFT_AUTO_3VIEW") {
        switchWorkbench(AppWorkbench::Drafting);
        createStandardDrawingViews(activeSheet(), 1.0);
        draftingCanvas_->zoomToFitSheet();
        draftingCanvas_->update();
        return true;
    }
    if (commandId == "UG_DRAFT_BASE_VIEW") {
        switchWorkbench(AppWorkbench::Drafting);
        draftingCanvas_->setPendingBaseOrientation(StandardViewOrientation::Front, 1.0);
        draftingCanvas_->setInteractiveMode(DraftingInteractiveMode::PlaceBaseView);
        return true;
    }
    if (commandId == "UG_DRAFT_PROJ_VIEW") {
        switchWorkbench(AppWorkbench::Drafting);
        draftingCanvas_->setInteractiveMode(DraftingInteractiveMode::PlaceProjectedView);
        return true;
    }
    if (commandId == "UG_DRAFT_SECTION_VIEW") {
        switchWorkbench(AppWorkbench::Drafting);
        draftingCanvas_->setInteractiveMode(DraftingInteractiveMode::PlaceSectionViewAA);
        return true;
    }
    if (commandId == "UG_DRAFT_DETAIL_VIEW") {
        switchWorkbench(AppWorkbench::Drafting);
        draftingCanvas_->setInteractiveMode(DraftingInteractiveMode::PlaceDetailView);
        return true;
    }
    if (commandId == "UG_DRAFT_SMART_DIM") {
        switchWorkbench(AppWorkbench::Drafting);
        draftingCanvas_->setInteractiveMode(DraftingInteractiveMode::AddSmartDimension);
        return true;
    }
    if (commandId == "UG_DRAFT_DIAMETER_DIM") {
        switchWorkbench(AppWorkbench::Drafting);
        draftingCanvas_->setInteractiveMode(DraftingInteractiveMode::AddDiameterDimension);
        return true;
    }
    if (commandId == "UG_DRAFT_RADIUS_DIM") {
        switchWorkbench(AppWorkbench::Drafting);
        draftingCanvas_->setInteractiveMode(DraftingInteractiveMode::AddRadiusDimension);
        return true;
    }
    if (commandId == "UG_DRAFT_GDT") {
        switchWorkbench(AppWorkbench::Drafting);
        draftingCanvas_->setInteractiveMode(DraftingInteractiveMode::AddGdtFrame);
        return true;
    }
    if (commandId == "UG_DRAFT_ROUGHNESS") {
        switchWorkbench(AppWorkbench::Drafting);
        draftingCanvas_->setInteractiveMode(DraftingInteractiveMode::AddSurfaceRoughness);
        return true;
    }
    if (commandId == "UG_DRAFT_LEADER_NOTE") {
        switchWorkbench(AppWorkbench::Drafting);
        draftingCanvas_->setInteractiveMode(DraftingInteractiveMode::AddLeaderNote);
        return true;
    }
    if (commandId == "UG_DRAFT_BALLOON") {
        switchWorkbench(AppWorkbench::Drafting);
        draftingCanvas_->setInteractiveMode(DraftingInteractiveMode::AddBalloon);
        return true;
    }
    if (commandId == "UG_DRAFT_CENTERLINE_SYM") {
        switchWorkbench(AppWorkbench::Drafting);
        draftingCanvas_->setInteractiveMode(DraftingInteractiveMode::AddSymmetryCenterline);
        return true;
    }
    if (commandId == "UG_DRAFT_CENTERLINE_BOLT") {
        switchWorkbench(AppWorkbench::Drafting);
        draftingCanvas_->setInteractiveMode(DraftingInteractiveMode::AddBoltCircleCenterline);
        return true;
    }
    if (commandId == "UG_DRAFT_BOM_UPDATE") {
        switchWorkbench(AppWorkbench::Drafting);
        if (drawingUsesAssembly()) {
            DraftingEngine::updateSheetFromAssembly(activeSheet(), *assyDoc_, true);
        } else {
            DraftingEngine::updateSheetFromPart(activeSheet(), *partDoc_);
        }
        draftingCanvas_->update();
        return true;
    }

    rememberCommand.dismiss();
    return false;
}

// ============================================================================
// Four Rich Industrial Showcases (100% Parametric & Editable!)
// ============================================================================
void MainWindow::buildParametricGearboxHousingShowcase() {
    createNewPartTab("gearbox_housing_v2");
    populateGearboxHousing();
}

void MainWindow::populateGearboxHousing() {
    partDoc_->resetNewPart("gearbox_housing_v2", true);
    partDoc_->setMaterialId("al_6061");

    partDoc_->expressions().setExpression("base_len", "130", ExpressionUnit::LengthMm, "底座总长");
    partDoc_->expressions().setExpression("base_wid", "90", ExpressionUnit::LengthMm, "底座总宽");
    partDoc_->expressions().setExpression("flange_thk", "12", ExpressionUnit::LengthMm, "安装底板厚度");
    partDoc_->expressions().setExpression("boss_dia", "64", ExpressionUnit::LengthMm, "主轴承座外径");
    partDoc_->expressions().setExpression("boss_height", "48", ExpressionUnit::LengthMm, "主轴承座总高");
    partDoc_->expressions().setExpression("bore_dia", "36", ExpressionUnit::LengthMm, "主轴承通孔内径");
    partDoc_->expressions().setExpression("bolt_offset_x", "base_len / 2 - 14", ExpressionUnit::LengthMm, "螺栓孔X向边距");
    partDoc_->expressions().setExpression("bolt_offset_y", "base_wid / 2 - 14", ExpressionUnit::LengthMm, "螺栓孔Y向边距");

    FeatureRecord skBase;
    skBase.tag = partDoc_->allocateTag();
    skBase.kind = FeatureKind::Sketch;
    skBase.name = "草图 (1) - 安装底板轮廓";
    skBase.ownedSketch = std::make_shared<Sketch>(CoordinateSystem::worldXY());
    auto rectIds = skBase.ownedSketch->addCenterRectangle({0.0, 0.0}, 130.0, 90.0, true);
    if (rectIds.size() >= 2) {
        SketchDimension dW; dW.kind = SketchDimensionKind::HorizontalDistance;
        dW.entityA = rectIds[0]; dW.entityAIsPoint = false;
        dW.value = 130.0; dW.formulaText = "base_len"; dW.labelOffsetUV = {0, -56};
        skBase.ownedSketch->addDimension(dW);
    }
    const SafeTag skBaseTag = partDoc_->addFeature(std::move(skBase), false);

    FeatureRecord extBase;
    extBase.kind = FeatureKind::Extrude;
    extBase.name = "拉伸 (2) - 底板基体";
    extBase.parentTags = {skBaseTag};
    extBase.paramsJson = json{{"sketchTag", skBaseTag}, {"endDistanceMm", "flange_thk"}, {"booleanMode", 0}}.dump();
    partDoc_->addFeature(std::move(extBase), false);

    FeatureRecord cylBoss;
    cylBoss.kind = FeatureKind::Cylinder;
    cylBoss.name = "圆柱 (3) - 主轴承座凸台";
    cylBoss.paramsJson = json{{"diameter", "boss_dia"}, {"height", "boss_height"}, {"booleanMode", 1}}.dump();
    partDoc_->addFeature(std::move(cylBoss), false);

    FeatureRecord sideBlock;
    sideBlock.kind = FeatureKind::Block;
    sideBlock.name = "长方体 (4) - 侧向油道凸台";
    sideBlock.paramsJson = json{{"corner", {-48.0, -18.0, 12.0}}, {"dx", 96.0}, {"dy", 36.0}, {"dz", 22.0}, {"booleanMode", 1}}.dump();
    partDoc_->addFeature(std::move(sideBlock), false);

    FeatureRecord centerHole;
    centerHole.kind = FeatureKind::Hole;
    centerHole.name = "沉头孔 (5) - Φ36H7 轴承室";
    centerHole.paramsJson = json{
        {"holeType", static_cast<int>(HoleType::Counterbore)},
        {"diameterMm", "bore_dia"},
        {"depthMm", 60.0},
        {"throughAll", true},
        {"cboreDiameterMm", 47.0},
        {"cboreDepthMm", 14.0},
        {"centers", json::array({{0.0, 0.0, 48.0}})},
        {"axisDirection", {0.0, 0.0, -1.0}},
    }.dump();
    partDoc_->addFeature(std::move(centerHole), false);

    FeatureRecord mountHoles;
    mountHoles.kind = FeatureKind::Hole;
    mountHoles.name = "孔系 (6) - 4×Φ9 底座安装孔";
    mountHoles.paramsJson = json{
        {"holeType", static_cast<int>(HoleType::Counterbore)},
        {"diameterMm", 9.0},
        {"depthMm", 20.0},
        {"throughAll", true},
        {"cboreDiameterMm", 15.0},
        {"cboreDepthMm", 4.0},
        {"centers", json::array({
            {51.0, 31.0, 12.0}, {-51.0, 31.0, 12.0}, {-51.0, -31.0, 12.0}, {51.0, -31.0, 12.0}
        })},
        {"axisDirection", {0.0, 0.0, -1.0}},
    }.dump();
    partDoc_->addFeature(std::move(mountHoles), true);

    PmiAnnotation3D pmi;
    pmi.id = partDoc_->allocateTag();
    pmi.kind = PmiAnnotationKind::FeatureControlFrame3D;
    pmi.attachPointA = {23.5, 0.0, 48.0};
    pmi.textLeaderPos = {52.0, 20.0, 62.0};
    pmi.fcf = {GdtCharacteristic::Cylindricity, false, 0.012, MaterialConditionModifier::None, "A", "B", ""};
    pmi.primaryText = "Φ47 H7  " + pmi.fcf.formattedSummary();
    partDoc_->pmiAnnotations() = {pmi};

    setDisplayStyle(RenderStyleMode::ShadedWithEdges);
    switchWorkbench(AppWorkbench::Modeling);
    refreshAllNavigatorsAndViewport(true);
}

void MainWindow::buildSheetMetalEnclosureShowcase() {
    createNewPartTab("ecu_sheet_enclosure");
    partDoc_->setMaterialId("stainless_304");

    FeatureRecord smRec;
    smRec.kind = FeatureKind::SheetMetalPart;
    smRec.name = "钣金机箱主体 (SUS304 T=1.5mm R=1.5)";
    auto sm = std::make_shared<SheetMetalPartModel>();
    sm->prefs.thicknessMm = 1.5;
    sm->prefs.innerBendRadiusMm = 1.5;
    sm->prefs.neutralKFactor = 0.44;
    sm->baseTabPolygonUV = {{-75, -50}, {75, -50}, {75, 50}, {-75, 50}};

    sm->flanges.push_back({"front_wall", 0, {-75, -50}, {75, -50}, 32.0, 90.0, 1.0, FlangeInsetMode::MaterialInside, true, 6.0, false, 0.0});
    sm->flanges.push_back({"right_wall", 1, {75, -50}, {75, 50}, 32.0, 90.0, 0.82, FlangeInsetMode::MaterialInside, false, 0.0, false, 0.0});
    sm->flanges.push_back({"back_wall", 2, {75, 50}, {-75, 50}, 32.0, 90.0, 1.0, FlangeInsetMode::MaterialInside, true, 6.0, false, 0.0});
    sm->flanges.push_back({"left_ear", 3, {-75, 50}, {-75, -50}, 24.0, -90.0, 0.70, FlangeInsetMode::MaterialInside, false, 0.0, false, 0.0});
    FlangeSpec returnFlange;
    returnFlange.id = "right_wall_return";
    returnFlange.parentFlangeIndex = 1;
    returnFlange.parentEdgeSlot = 0;
    returnFlange.lengthMm = 12.0;
    returnFlange.bendAngleDeg = 90.0;
    sm->flanges.push_back(returnFlange);

    sm->cutouts.push_back({{0.0, 0.0}, true, 24.0, 24.0});
    sm->cutouts.push_back({{-45.0, -25.0}, false, 26.0, 8.0});
    sm->cutouts.push_back({{-45.0, 0.0}, false, 26.0, 8.0});
    sm->cutouts.push_back({{-45.0, 25.0}, false, 26.0, 8.0});
    sm->cutouts.push_back({{50.0, -28.0}, true, 6.5, 6.5});
    sm->cutouts.push_back({{50.0, 28.0}, true, 6.5, 6.5});
    sm->formedFeatures.push_back({SheetBeadOrDimpleSpec::Kind::Bead, {18.0, -22.0}, {42.0, 22.0}, 6.0, 2.5});

    smRec.ownedSheetMetal = sm;
    partDoc_->addFeature(std::move(smRec), true);

    setDisplayStyle(RenderStyleMode::ShadedWithEdges);
    switchWorkbench(AppWorkbench::SheetMetal);
    refreshAllNavigatorsAndViewport(true);
}

void MainWindow::buildAssemblyWithStandardFastenersShowcase() {
    buildParametricGearboxHousingShowcase();
    createNewAssemblyTab("gearbox_drive_assembly");

    const SafeTag housingTag = assyDoc_->addComponent(partDoc_, "101_减速器箱体底座", RigidTransform::identity());
    if (auto* c = assyDoc_->findComponent(housingTag)) c->fixed = true;

    StandardPartParams brgP;
    brgP.kind = StandardPartKind::DeepGrooveBearing_GB276;
    brgP.standardCode = "6204";
    brgP.innerBoreMm = 20.0; brgP.outerDiaMm = 47.0; brgP.widthMm = 14.0;
    auto bearingPart = ReuseLibrary::generateStandardPart(brgP);
    assyDoc_->addComponent(bearingPart, "201_GB276_深沟球轴承_6204", RigidTransform::translation({0.0, 0.0, 34.0}));

    StandardPartParams gearP;
    gearP.kind = StandardPartKind::InvoluteSpurGear;
    gearP.gearModuleMm = 2.5; gearP.gearTeeth = 26; gearP.gearFaceWidthMm = 16.0; gearP.gearShaftBoreMm = 20.0;
    auto gearPart = ReuseLibrary::generateStandardPart(gearP);
    gearPart->setMaterialId("steel_40cr");
    assyDoc_->addComponent(gearPart, "301_渐开线圆柱齿轮_m2.5_z26", RigidTransform::translation({0.0, 0.0, 50.0}));

    StandardPartParams boltP;
    boltP.kind = StandardPartKind::HexBolt_GB5783;
    boltP.standardCode = "M8";
    boltP.nominalDiaMm = 8.0; boltP.lengthMm = 22.0;
    auto boltPart = ReuseLibrary::generateStandardPart(boltP);
    boltPart->setMaterialId("brass_h62");
    const std::vector<Vec3> boltLocs = {
        {51.0, 31.0, 12.0}, {-51.0, 31.0, 12.0}, {-51.0, -31.0, 12.0}, {51.0, -31.0, 12.0}
    };
    for (int i = 0; i < 4; ++i) {
        assyDoc_->addComponent(
            boltPart,
            QString("40%1_GB5783_外六角螺栓_M8x22").arg(i + 1).toStdString(),
            RigidTransform::translation(boltLocs[static_cast<std::size_t>(i)]));
    }

    AssemblyMate m1; m1.mateTag = 1; m1.kind = AssemblyMateKind::Concentric; m1.name = "同心配合 (轴承 ↔ 轴承室 Φ47)";
    m1.compATag = housingTag; m1.satisfied = true;
    assyDoc_->matesMut().push_back(m1);
    AssemblyMate m2; m2.mateTag = 2; m2.kind = AssemblyMateKind::Touch; m2.name = "接触贴合 (齿轮端面 ↔ 轴承内圈)";
    m2.compATag = housingTag; m2.satisfied = true;
    assyDoc_->matesMut().push_back(m2);

    assyDoc_->autoComputeRadialAxialExplosion(1.55);
    assyDoc_->setExplodedViewActive(true);

    switchWorkbench(AppWorkbench::Assemblies);
    refreshAllNavigatorsAndViewport(true);
}

void MainWindow::buildNationalStandardDrawingShowcase() {
    buildParametricGearboxHousingShowcase();
    // Machine the lower-left flange corner shown by the C2 leader in the top view.
    std::optional<Vec2> chamferPoint;
    if (const auto* housing = partDoc_->primarySolidBody()) {
        const auto lower = housing->brep.boundingBox().minPt;
        for (int i = 1; i <= housing->brep.edgeCount(); ++i) {
            const auto edge = housing->brep.inspectEdge(i);
            if (std::abs(edge.midTangent.z) < 0.999 || std::abs(edge.midPt.x - lower.x) > 0.01 ||
                std::abs(edge.midPt.y - lower.y) > 0.01) continue;
            FeatureRecord cut;
            cut.kind = FeatureKind::Chamfer;
            cut.name = "安装底板倒角 C2";
            cut.parentTags = {housing->ownerFeatureTag};
            cut.paramsJson = json{{"targetBodyTag", housing->bodyTag}, {"distance1Mm", 2.0}}.dump();
            auto ref = housing->brep.makeEdgeRef(i, housing->ownerFeatureTag);
            ref.sceneBodyTag = housing->bodyTag;
            cut.topoRefs.push_back(ref);
            const auto tag = partDoc_->addFeature(std::move(cut), true);
            if (const auto* f = partDoc_->findFeature(tag); f && !f->failed)
                chamferPoint = Vec2{edge.midPt.x + 1, edge.midPt.y + 1};
            else partDoc_->deleteFeature(tag, true);
            break;
        }
    }
    createNewDrawingTab();
    auto& sh = activeSheet();
    sh.size = DrawingSheetSize::A3_Landscape;
    sh.standard = DrawingStandard::GB_T;
    sh.titleBlock.drawingTitle = "精密减速器轴承座壳体";
    sh.titleBlock.drawingNumber = "RG-GB-2026-01";
    DraftingEngine::createStandardThreeViewsAndIso(sh, *partDoc_, 0.68, true);

    SafeTag topViewId = kNullTag;
    for (auto& v : sh.views) {
        if (v.orientation == StandardViewOrientation::Front) v.sheetPositionMm = {105.0, 205.0};
        else if (v.orientation == StandardViewOrientation::Top) { v.sheetPositionMm = {105.0, 95.0}; topViewId = v.viewId; }
        else if (v.orientation == StandardViewOrientation::SectionAA) v.sheetPositionMm = {185.0, 149.0};
        else if (v.orientation == StandardViewOrientation::Left) v.sheetPositionMm = {225.0, 205.0};
        else if (v.orientation == StandardViewOrientation::Isometric) v.sheetPositionMm = {338.0, 218.0};
    }
    for (auto& v : sh.views) {
        if (v.orientation == StandardViewOrientation::SectionAA) {
            if (topViewId != kNullTag) v.parentViewId = topViewId;
            v.sectionCutLineSheetMm = {{53.0, 95.0}, {157.0, 95.0}};
        }
    }

    sh.bomRows = {
        {1, "RG-101", "减速器轴承座壳体", "6061-T6 铝合金", 1, 0.60, 0.60},
        {2, "GB276-6204", "深沟球轴承 6204", "GCr15 轴承钢", 1, 0.11, 0.11},
        {3, "RG-301", "渐开线直齿圆柱齿轮", "40Cr 调质钢", 1, 0.37, 0.37},
        {4, "GB5783-M8", "外六角螺栓 M8×22", "H62 黄铜", 4, 0.02, 0.08},
    };

    if (!sh.views.empty()) {
        const auto& fv = sh.views.front();
        const SafeTag vFront = fv.viewId;
        const double halfLenPaper = 65.0 * fv.scale;
        const double boreRadPaper = 23.5 * fv.scale;

        DraftingDimension2D dLen;
        dLen.id = 1; dLen.ownerViewId = vFront; dLen.kind = Dimension2DKind::Horizontal;
        dLen.p1SheetMm = {fv.sheetPositionMm.x - halfLenPaper, fv.sheetPositionMm.y - 24.0};
        dLen.p2SheetMm = {fv.sheetPositionMm.x + halfLenPaper, fv.sheetPositionMm.y - 24.0};
        dLen.textSheetMm = {fv.sheetPositionMm.x, fv.sheetPositionMm.y - 38.0};
        dLen.modelValue = 130.0; dLen.upperTol = "+0.05"; dLen.lowerTol = "-0.05";

        DraftingDimension2D dBore;
        dBore.id = 2; dBore.ownerViewId = topViewId; dBore.kind = Dimension2DKind::Diameter;
        dBore.modelValue = 47.0; dBore.prefix = "Φ"; dBore.fitCode = "H7/g6";
        sh.dimensions = {dLen};

        for (const auto& view : sh.views) {
            if (view.viewId != topViewId) continue;
            dBore.p1SheetMm = view.modelToSheetPoint({-23.5, 0});
            dBore.p2SheetMm = view.modelToSheetPoint({23.5, 0});
            dBore.textSheetMm = view.sheetPositionMm + Vec2{-24, 39};
            sh.dimensions.push_back(dBore);
            DraftingDimension2D hole;
            hole.id = 3;
            hole.ownerViewId = view.viewId;
            hole.kind = Dimension2DKind::HoleThreadCallout;
            hole.modelValue = 9;
            hole.overrideText = DraftingEngine::buildHoleAndThreadCalloutText(partDoc_.get(), 4.5);
            hole.p1SheetMm = view.modelToSheetPoint({51, 31});
            hole.textSheetMm = hole.p1SheetMm + Vec2{10, 9};
            sh.dimensions.push_back(hole);

            if (!chamferPoint) continue;
            DraftingDimension2D chamfer;
            chamfer.id = 4;
            chamfer.ownerViewId = view.viewId;
            chamfer.kind = Dimension2DKind::ChamferC;
            chamfer.modelValue = 2;
            chamfer.overrideText = "C2";
            chamfer.p1SheetMm = view.modelToSheetPoint(*chamferPoint);
            chamfer.textSheetMm = chamfer.p1SheetMm + Vec2{-8, -8};
            sh.dimensions.push_back(chamfer);
        }

        DraftingSymbol2D gdtSym;
        gdtSym.id = 10; gdtSym.ownerViewId = vFront; gdtSym.kind = DraftingSymbolKind::FeatureControlFrame;
        gdtSym.attachSheetMm = {fv.sheetPositionMm.x + boreRadPaper, fv.sheetPositionMm.y + 10.0};
        gdtSym.elbowSheetMm = {fv.sheetPositionMm.x + 42.0, fv.sheetPositionMm.y + 18.0};
        gdtSym.fcf = {GdtCharacteristic::Concentricity, true, 0.015, MaterialConditionModifier::None, "A", "B", ""};

        DraftingSymbol2D roughSym;
        roughSym.id = 11; roughSym.ownerViewId = vFront; roughSym.kind = DraftingSymbolKind::SurfaceRoughness;
        roughSym.attachSheetMm = {fv.sheetPositionMm.x - 24.0, fv.sheetPositionMm.y + 16.0};
        roughSym.elbowSheetMm = {fv.sheetPositionMm.x - 32.0, fv.sheetPositionMm.y + 26.0};
        roughSym.text = "Ra 1.6";
        DraftingSymbol2D datum;
        datum.id = 12;
        datum.ownerViewId = vFront;
        datum.kind = DraftingSymbolKind::DatumTriangle;
        datum.text = "A";
        datum.attachSheetMm = {fv.sheetPositionMm.x - halfLenPaper, fv.sheetPositionMm.y};
        datum.elbowSheetMm = datum.attachSheetMm - Vec2{12, 0};
        sh.symbols = {gdtSym, roughSym, datum};
    }

    switchWorkbench(AppWorkbench::Drafting);
    draftingCanvas_->zoomToFitSheet();
    draftingCanvas_->update();
}

} // namespace ugnx::ui
