#include "ugnx/ui/main_window.h"

#include <QApplication>
#include <QDir>
#include <QSurfaceFormat>
#include <QTimer>

int main(int argc, char* argv[]) {
    // Request industrial CAD OpenGL 3.3 Core Profile with 4x MSAA + 24-bit Depth
    QSurfaceFormat glFmt;
    glFmt.setVersion(3, 3);
    glFmt.setProfile(QSurfaceFormat::CoreProfile);
    glFmt.setDepthBufferSize(24);
    glFmt.setStencilBufferSize(8);
    glFmt.setSamples(4);
    QSurfaceFormat::setDefaultFormat(glFmt);

    QApplication app(argc, argv);
    app.setApplicationName("UG NX Studio");
    app.setApplicationVersion("3.0.0");
    app.setOrganizationName("IndustrialCAD");

    QString captureDir;
    const QStringList args = app.arguments();
    for (int i = 1; i < args.size(); ++i) {
        if (args[i] == "--capture-suite" && i + 1 < args.size()) {
            captureDir = args[i + 1];
        }
    }

    ugnx::ui::MainWindow win;
    win.resize(1600, 960);
    win.show();

    if (!captureDir.isEmpty()) {
        QDir().mkpath(captureDir);
        QTimer::singleShot(450, &win, [&win, &app, captureDir]() {
            auto pumpAndGrab = [&](const QString& filename) {
                for (int k = 0; k < 8; ++k) {
                    app.processEvents();
                }
                if (win.viewport3D() && win.viewport3D()->isVisible()) {
                    win.viewport3D()->repaint();
                }
                if (win.draftingCanvas() && win.draftingCanvas()->isVisible()) {
                    win.draftingCanvas()->repaint();
                }
                app.processEvents();
                const QPixmap shot = win.grab();
                shot.save(QDir(captureDir).filePath(filename), "PNG");
            };

            // 1. Batch 1: Dual-Slot 3D Measurement (Slot 1 Orange + Slot 2 Cyan Hole-to-Hole Center Distance + 3D Callout + Multi-Body Tree)
            win.executeCommand("UG_DEMO_GEARBOX");
            win.executeCommand("UG_ANALYZE_MEASURE");
            if (const auto* bodyObj = win.partDoc().primarySolidBody()) {
                std::vector<int> mountHoleCylFaces;
                for (int i = 1; i <= bodyObj->brep.faceCount(); ++i) {
                    const auto fi = bodyObj->brep.inspectFace(i);
                    if (fi.kind == ugnx::AnalyticSurfaceKind::Cylinder && fi.radius < 6.0) {
                        mountHoleCylFaces.push_back(i);
                    }
                }
                if (mountHoleCylFaces.size() >= 2) {
                    ugnx::TopoRef r1 = bodyObj->brep.makeFaceRef(mountHoleCylFaces[0]);
                    r1.sceneBodyTag = bodyObj->bodyTag;
                    ugnx::TopoRef r2 = bodyObj->brep.makeFaceRef(mountHoleCylFaces.back());
                    r2.sceneBodyTag = bodyObj->bodyTag;
                    if (auto* c1 = win.blockUiPanel()->activeCollector()) {
                        c1->addOrToggleRef(r1); // Auto-advances active collector to Slot 2!
                    }
                    if (auto* c2 = win.blockUiPanel()->activeCollector()) {
                        c2->addOrToggleRef(r2);
                    }
                }
            }
            pumpAndGrab("v3_01_dual_measure_3d.png");
            win.blockUiPanel()->cancelRequested();

            // 2. Batch 1: True Solid Dynamic Section Cap + 45° Hatch + Non-Modal Section Panel
            win.executeCommand("UG_VIEW_SECTION_TOGGLE");
            pumpAndGrab("v3_02_solid_section_cap.png");
            win.blockUiPanel()->cancelRequested();
            win.viewport3D()->setDynamicSectionEnabled(false);

            // 3. Batch 2 & 3: GB/ISO Thread & Counterbore Hole Standards Lookup + Dynamic 3D Face Manipulator
            win.executeCommand("UG_MODELING_HOLE_FEATURE");
            win.blockUiPanel()->setEnumIndex("stdSpecIdx", 8); // M8 GB/T 70 Counterbore auto-lookup
            pumpAndGrab("v3_03_gb_hole_standards_panel.png");
            win.blockUiPanel()->cancelRequested();

            // 4. Batch 2: Interactive 2D Sketch Task + Non-Modal Geometric Constraints Panel
            win.executeCommand("UG_SKETCH_CREATE");
            if (auto* sk = win.viewport3D()->activeSketch()) {
                const auto rectLines = sk->addCenterRectangle({0.0, 0.0}, 110.0, 74.0, true);
                if (!sk->pointsMut().empty()) sk->pointsMut().front().fixed = true;
                sk->addObroundSlot({-20.0, 0.0}, {20.0, 0.0}, 14.0);
                const int c1 = sk->addCircle({-38.0, 24.0}, 5.5);
                sk->addCircle({38.0, 24.0}, 5.5);
                sk->addCircle({-38.0, -24.0}, 5.5);
                sk->addCircle({38.0, -24.0}, 5.5);
                if (rectLines.size() >= 2) {
                    ugnx::SketchDimension dimW;
                    dimW.kind = ugnx::SketchDimensionKind::HorizontalDistance;
                    dimW.entityA = rectLines[0]; dimW.entityAIsPoint = false;
                    dimW.value = 110.0; dimW.labelOffsetUV = {0.0, -48.0};
                    sk->addDimension(dimW);

                    ugnx::SketchDimension dimH;
                    dimH.kind = ugnx::SketchDimensionKind::VerticalDistance;
                    dimH.entityA = rectLines[1]; dimH.entityAIsPoint = false;
                    dimH.value = 74.0; dimH.labelOffsetUV = {68.0, 0.0};
                    sk->addDimension(dimH);
                }
                ugnx::SketchDimension dimD;
                dimD.kind = ugnx::SketchDimensionKind::Diameter;
                dimD.entityA = c1; dimD.entityAIsPoint = false;
                dimD.value = 11.0; dimD.labelOffsetUV = {-38.0, 38.0};
                sk->addDimension(dimD);
                win.viewport3D()->reSolveActiveSketch();
            }
            win.executeCommand("UG_SKETCH_CONSTRAINT");
            pumpAndGrab("v3_04_sketch_constraints_panel.png");
            win.blockUiPanel()->cancelRequested();
            win.executeCommand("UG_SKETCH_FINISH");

            // 5. Batch 3: Interactive 3D Assembly + Explosion Trace Lines + 2-Slot Concentric Mate Panel
            win.executeCommand("UG_DEMO_ASSEMBLY");
            win.executeCommand("UG_ASSY_MATE_CONCENTRIC");
            pumpAndGrab("v3_05_assembly_explosion_traces_mate.png");
            win.blockUiPanel()->cancelRequested();

            // 6. Batch 4: Construction-Grade GB/T A3 Drawing (Cutting Line A-A + Aluminum Hatch + ISO 286 H7 + GB131 Roughness + BOM)
            win.executeCommand("UG_DEMO_DRAWING");
            pumpAndGrab("v3_06_gbt_drafting_iso286_section.png");

            app.quit();
        });
    }

    return app.exec();
}
