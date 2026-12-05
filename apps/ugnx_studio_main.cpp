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
    app.setApplicationVersion("2.0.0");
    app.setOrganizationName("IndustrialCAD");

    QString captureDir;
    const QStringList args = app.arguments();
    for (int i = 1; i < args.size(); ++i) {
        if (args[i] == "--capture-suite" && i + 1 < args.size()) {
            captureDir = args[i + 1];
        }
    }

    ugnx::ui::MainWindow win;
    win.show();

    if (!captureDir.isEmpty()) {
        QDir().mkpath(captureDir);
        QTimer::singleShot(350, &win, [&win, &app, captureDir]() {
            auto pumpAndGrab = [&](const QString& filename) {
                for (int k = 0; k < 6; ++k) {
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

            // 1. Gateway Welcome Portal
            win.switchWorkbench(ugnx::ui::AppWorkbench::Gateway);
            pumpAndGrab("01_gateway_portal.png");

            // 2. Parametric Solid Modeling + Left-Docked Block UI + 3D Manipulator + Live Preview
            win.executeCommand("UG_DEMO_GEARBOX");
            win.executeCommand("UG_MODELING_EXTRUDED_FEATURE");
            pumpAndGrab("02_modeling_blockui_preview.png");
            win.blockUiPanel()->cancelRequested();

            // 3. Interactive In-Viewport 2D Sketch Task Environment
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
                dimD.value = 11.0; dimD.labelOffsetUV = {-52.0, 36.0};
                sk->addDimension(dimD);
                win.viewport3D()->reSolveActiveSketch();
            }
            pumpAndGrab("03_sketch_task_canvas.png");
            win.executeCommand("UG_SKETCH_FINISH");

            // 4. Shape Studio Freeform Surface + Zebra Stripes Reflection Analysis
            win.switchWorkbench(ugnx::ui::AppWorkbench::ShapeStudio);
            win.executeCommand("UG_SURF_THROUGH_CURVES");
            win.executeCommand("UG_ANALYZE_ZEBRA");
            pumpAndGrab("04_surface_zebra_studio.png");
            win.executeCommand("UG_ANALYZE_ZEBRA");

            // 5. Sheet Metal 3D Formed Enclosure (Tab + 4 Flanges + Safety Hems + Cutouts + Bead)
            win.executeCommand("UG_DEMO_SHEETMETAL");
            pumpAndGrab("05_sheet_metal_formed.png");

            // 6. Sheet Metal 1:1 Unfolded Laser-Cut Flat Pattern
            win.executeCommand("UG_SMD_FLAT_PATTERN");
            pumpAndGrab("06_sheet_metal_flat_pattern.png");

            // 7. Multi-Component Assembly + Standard Gear/Bearing/GB5783 Hex Bolts + Exploded View
            win.executeCommand("UG_DEMO_ASSEMBLY");
            pumpAndGrab("07_assembly_exploded_fasteners.png");

            // 8. GB/T 14689 A3 National Standard Engineering Drawing (3-View + Section A-A + Iso + GD&T + BOM)
            win.executeCommand("UG_DEMO_DRAWING");
            pumpAndGrab("08_drafting_gb_a3_section_bom.png");

            app.quit();
        });
    }

    return app.exec();
}
