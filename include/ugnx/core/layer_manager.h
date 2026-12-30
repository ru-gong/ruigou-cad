#pragma once

#include "ugnx/core/types.h"
#include <array>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace ugnx {

enum class LayerStatus {
    Work,        // Active creation layer (selectable & visible)
    Selectable,  // Visible and pickable
    VisibleOnly, // Visible reference only, not pickable
    Invisible,   // Hidden
};

struct LayerCategory {
    std::string name;
    std::string description;
    int startLayer = 1;
    int endLayer = 1;
};

struct ObjectDisplayProps {
    int layer = 1; // 1..256 (NX convention: Solids=1, Sketches=21, Curves=41, Datums=61, Surfaces=81, PMI=101)
    ColorRgba color = ColorRgba::fromRgb8(176, 186, 198);
    bool hasCustomColor = false;
    int translucencyPercent = 0; // 0 = opaque, 100 = fully transparent
    int lineWidth = 1;           // 1 = thin, 2 = normal, 3 = thick
    bool hidden = false;         // Ctrl+B explicit hide state
    std::map<int, ColorRgba> faceColors; // 1-based B-Rep face index
};

// Mirrors NX 256-Layer & Show/Hide (Ctrl+L / Ctrl+W / Ctrl+B / Ctrl+Shift+B / Ctrl+J)
class LayerManager {
public:
    static constexpr int kMinLayer = 1;
    static constexpr int kMaxLayer = 256;

    // Standard NX Layer Allocation Convention
    static constexpr int kLayerSolids = 1;
    static constexpr int kLayerSheetMetal = 11;
    static constexpr int kLayerSketches = 21;
    static constexpr int kLayerCurves = 41;
    static constexpr int kLayerDatums = 61;
    static constexpr int kLayerSurfaces = 81;
    static constexpr int kLayerHardware = 91;
    static constexpr int kLayerPmi = 101;

    LayerManager();

    [[nodiscard]] int workLayer() const noexcept { return workLayer_; }
    bool setWorkLayer(int layer);

    [[nodiscard]] LayerStatus layerStatus(int layer) const;
    bool setLayerStatus(int layer, LayerStatus status);

    [[nodiscard]] bool isLayerVisible(int layer) const;
    [[nodiscard]] bool isLayerSelectable(int layer) const;

    [[nodiscard]] const std::vector<LayerCategory>& categories() const noexcept { return categories_; }
    void setCategoryVisibility(const std::string& categoryName, bool visible);

    void setObjectProps(SafeTag tag, const ObjectDisplayProps& props);
    [[nodiscard]] ObjectDisplayProps objectProps(SafeTag tag) const;
    void removeObject(SafeTag tag);
    void setFaceColor(SafeTag bodyOrOwnerTag, int oneBasedFaceIndex, const ColorRgba& color);
    void clearFaceColors(SafeTag bodyOrOwnerTag);
    // Returns true only when an existing, one-based face override was removed.
    bool clearSingleFaceColor(SafeTag objectTag, int faceIndex);
    [[nodiscard]] std::string serializeToJsonString() const;
    bool deserializeFromJsonString(const std::string& jsonText);

    // NX Show/Hide operations
    void hideObjects(const std::vector<SafeTag>& tags);
    void showObjects(const std::vector<SafeTag>& tags);
    void showAll();
    void invertShownAndHidden();

    [[nodiscard]] bool isObjectVisible(SafeTag tag) const;
    [[nodiscard]] bool isObjectSelectable(SafeTag tag) const;

    [[nodiscard]] const std::map<SafeTag, ObjectDisplayProps>& allObjectProps() const noexcept { return objectProps_; }

private:
    ObjectDisplayProps& ensureObjectProps(SafeTag tag);

    int workLayer_ = kLayerSolids;
    std::array<LayerStatus, kMaxLayer + 1> statuses_{};
    std::vector<LayerCategory> categories_;
    std::map<SafeTag, ObjectDisplayProps> objectProps_;
};

} // namespace ugnx
