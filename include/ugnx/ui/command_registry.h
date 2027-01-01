#pragma once

#include "ugnx/ui/horizon_theme.h"
#include "ugnx/ui/vector_icons.h"
#include <QKeySequence>
#include <QString>
#include <QStringList>
#include <optional>
#include <vector>

namespace ugnx::ui {

enum class AppWorkbench {
    Gateway,     // 开始门户
    Modeling,    // 建模 (UG_APP_MODELING)
    SketchTask,  // 草图任务环境 (UG_SKETCH_STE)
    ShapeStudio, // 外观造型曲面 (UG_APP_STUDIO)
    SheetMetal,  // 钣金 (UG_APP_SBSM)
    Assemblies,  // 装配 (UG_APP_ASSEMBLIES)
    PmiAnalysis, // 三维标注与工程分析 (UG_APP_PMI)
    Drafting,    // 制图 (UG_APP_DRAFTING)
};

struct CommandDef {
    QString id;              // Authentic NX button_id from nx-research/04-ui-ux/command-registry.tsv
    QString titleZh;         // Official Siemens NX Simplified Chinese name
    QString titleEn;         // Official Siemens NX English name
    QString tooltipZh;
    QString shortcut;        // e.g. "X", "Ctrl+E", "Ctrl+Shift+D"
    CadIconId icon = CadIconId::Extrude;
    bool showInRibbon = true;
    bool largeRibbonButton = true;
    QString ribbonTabZh;     // e.g. "主页", "曲线", "曲面", "同步建模", "钣金", "装配", "分析", "制图"
    QString ribbonTabEn;
    QString ribbonGroupZh;   // e.g. "基本体与草图", "设计特征", "细节特征", "关联复制", "组合"
    QString ribbonGroupEn;
    QStringList searchKeywords;
    std::vector<AppWorkbench> workbenches; // Empty = available in all 3D workbenches
    std::optional<AppWorkbench> applicationTarget; // Only application-switching commands have a target.

    [[nodiscard]] QString title(UiLanguage lang) const { return lang == UiLanguage::ZhCN ? titleZh : titleEn; }
    [[nodiscard]] QString tab(UiLanguage lang) const { return lang == UiLanguage::ZhCN ? ribbonTabZh : ribbonTabEn; }
    [[nodiscard]] QString group(UiLanguage lang) const { return lang == UiLanguage::ZhCN ? ribbonGroupZh : ribbonGroupEn; }
};

class CommandRegistry {
public:
    static const std::vector<CommandDef>& allCommands();
    static const CommandDef* findById(const QString& id);
    static std::vector<const CommandDef*> commandsWithPrefix(const QString& prefix);
    static std::vector<const CommandDef*> commandsForWorkbench(AppWorkbench wb);
    static std::vector<const CommandDef*> search(const QString& query);
};

} // namespace ugnx::ui
