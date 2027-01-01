<div align="center">

# RuiGou CAD · 睿构三维 CAD

**A Native, Cross-Platform 3D Mechanical CAD Suite for Modern Engineering & Manufacturing (macOS & Windows)**

[![Version](https://img.shields.io/badge/version-4.2.1-C97A18?style=flat-square)](#)
[![C++20](https://img.shields.io/badge/C%2B%2B-20-555555?style=flat-square)](#)
[![Qt 6](https://img.shields.io/badge/Qt-6-41CD52?style=flat-square)](#)
[![OpenCASCADE](https://img.shields.io/badge/OpenCASCADE-8.0.2-2B6CB0?style=flat-square)](#)
[![Platform](https://img.shields.io/badge/platform-macOS%20(Apple%20Silicon%20%2F%20Intel)%20%7C%20Windows%20x64-333333?style=flat-square)](#)

[简体中文](README.md) · **English**

</div>

![RuiGou CAD Modeling Workbench](docs/images/01-modeling-workbench.png)

---

## Overview

**RuiGou CAD (睿构三维 CAD)** is a lightweight, native 3D mechanical CAD platform engineered with **C++20 + Qt 6 + OpenCASCADE 8 + OpenGL 3.3 Core**. It unifies **parametric solid/surface modeling, synchronous direct editing, sheet metal flat-patterning, large-scale assembly, offline native Creo folder reading, GB/T 2D drafting, live 3D measurement/PMI, and a headless CLI (`rgcad-cli`)** inside one fast, self-contained local desktop application running natively on both **macOS (Apple Silicon & Intel)** and **Windows (x64)**.

---

## Capabilities & Core Features

| Module | What It Delivers |
| :--- | :--- |
| **Parametric Solids & Sketcher** | Two-stage 3D sketch placement (live translucent amber grid & `XH/YV/ZN` triad preview), adaptive single-collector reference direction picking (face normal / circle plane normal / edge tangent / two-point vector), 2D geometric constraints & driving dimensions; Extrude, Revolve, Sweep, Through-Curves Loft, Holes, Threads, Edge Blend, Chamfer, Shell, Draft, Rib, Booleans, Patterns & Mirror; full feature history tree, rollback slider & expression engine. |
| **Synchronous Direct Modeling** | History-free editing for imported STEP / IGES / Creo models: Move Face, Pull Face, Delete Face, Replace Face, Coplanar/Coaxial relations, and direct Fillet/Hole resizing. |
| **Curves & Surfaces** | 3D Splines, Bridge & Projected Curves, Ruled/Swept/Curve-Mesh NURBS Surfaces, Trim, Sew, Offset/Thicken, and curvature continuity inspection. |
| **Sheet Metal & Laser DXF** | Tab, Flange, Contour Flange, Jog, Closed Corner, Hem, Dimple & Normal Cutout; configurable K-factor/bend deduction, automatic Flat Pattern, Bend Sequence playback, and **1:1 laser-ready DXF export**. |
| **Assembly & In-Context Editing** | Multi-level assembly navigator, Concentric/Touch-Align/Distance mate solver, live clearance & interference checking, one-click Exploded View, built-in GB fastener & gear reuse library; **double-click any leaf component to edit in-context**, plus **automatic 3D viewport-to-assembly-tree highlight & reveal**. |
| **Native Offline Creo Direct Reader & CAD I/O** | Native `.rgcad` archive (backward-compatible with `.ugnx`), STEP (AP203/214/242), IGES, BREP, STL, OBJ; **drag-and-drop or open Creo project folders, `.asm.#`, `.prt.#`, and `.pvz` directly offline** (multi-stage PSB/CGF parser + multi-core local `.brep` disk cache), with an optional Windows Creo headless bridge for factory-exact STEP export. |
| **GB/T 2D Associative Drafting** | **GB/T 14689** drawing borders & title blocks; associative Orthographic, Projected, Section, Detail & Isometric views; Linear/Diameter/Angular dimensions, GD&T frames, surface finish, welding symbols, auto balloons & BOM tables; one-click **BOM CSV, DXF & multi-page vector PDF export**. |
| **Live 3D Measurement & DFM Analysis** | Non-modal live 3D Measurement (Distance, Angle, Volume, Surface, Curve, Point) with expression save & 3D PMI callouts; real-time dynamic section slider; mass/CoG/inertia calculator; draft-angle, wall-thickness & curvature comb diagnostics. |
| **Headless CLI (`rgcad-cli`)** | Scriptable automation without launching a GUI: strict JSON geometry inspection (`--inspect --strict`), BOM aggregation (`--bom` CSV), two-revision 3D deviation comparison (`--compare`), and batch format conversion (`--convert` to STEP/DXF/PDF). |

---

## Optimizations Over Traditional Engineering CAD Suites

| Dimension | Traditional Heavyweight CAD | RuiGou CAD |
| :--- | :--- | :--- |
| **Footprint & Cross-Platform** | Often 15–30 GB installers tied exclusively to Windows & license daemons; Mac users rely on sluggish VMs. | Compiled natively in C++20/Qt 6 for **Apple Silicon & Intel macOS** and **zero-install portable Windows x64 ZIP**, launching in seconds with minimal RAM. |
| **Trackpad & 3D Navigation** | Heavily dependent on 3-button mice; rolling around the screen normal is awkward and right-drag conflicts with menus on laptops. | **3-DOF virtual trackball + 4 ways to roll around screen normal**; dedicated **Trackpad Mode** maps two-finger scroll to 3D orbit, **two-finger press-and-drag to smooth 3D pan**, stationary tap to context menu, and pinch to cursor-anchored zoom. |
| **Opening Raw Creo Folders** | Requires a licensed Creo install or pre-exported STEP files; versioned `.asm.12 / .prt.27` files cannot be opened directly. | **Local offline direct reader** opens Creo folders, numeric revisions, and `.pvz` packages natively, backed by multi-core `.brep` caching for near-instant reloads (plus an optional Windows factory Creo bridge). |
| **UI Clarity & Modeling Speed** | Split toolbars, deeply nested dialogs, and rigid modal vector pickers slow down routine sketching & modeling. | Clean **single-row unified Ribbon + Application Module tab + dynamic title bar**, **two-stage 3D sketch placement preview**, and an **adaptive single-collector direction picker** (automatically resolves face normal, circle normal, edge tangent, or 2-point vector). |
| **Visual Comfort & Command Access** | High-glare blue chrome causes eye fatigue; deep menus bury frequent commands. | Zero-blue **Horizon Light (warm industrial stone)** & **Horizon Dark (deep charcoal)** instant theme switch; global `Ctrl+K` fuzzy command finder (Pinyin / Chinese / English) and non-modal live measurement. |
| **CI & Batch Automation** | Typically requires expensive API add-ons and full interactive GUI sessions. | Ships with native headless `rgcad-cli` for automated solid validation gates, BOM exports, revision diffs, and batch STEP/DXF/PDF conversion. |

---

## Interface Showcase

### 1. Parametric Modeling & Two-Stage 3D Sketch Placement
<table>
  <tr>
    <td width="50%">
      <img src="docs/images/02-sketch-placement.png" alt="Two-Stage 3D Sketch Placement" />
      <p align="center"><b>Two-Stage 3D Sketch Placement</b>: Pick a sketch plane and adaptive reference direction first, with a live amber 3D grid &amp; <code>XH / YV / ZN</code> preview</p>
    </td>
    <td width="50%">
      <img src="docs/images/03-sketch-task.png" alt="2D Sketch Task Environment" />
      <p align="center"><b>2D Sketch Task Environment</b>: Auto-aligns normal to the sketch plane with geometric constraints, driving dimensions &amp; constraint status</p>
    </td>
  </tr>
</table>

### 2. Large-Scale Assembly & Sheet Metal Design
<table>
  <tr>
    <td width="50%">
      <img src="docs/images/04-assembly-workbench.png" alt="Assembly Workbench and Exploded View" />
      <p align="center"><b>Assembly &amp; Exploded View</b>: Hierarchical component tree, mate navigator, standard GB fastener library &amp; 3D-to-tree auto-locate</p>
    </td>
    <td width="50%">
      <img src="docs/images/05-sheet-metal-workbench.png" alt="Sheet Metal Workbench" />
      <p align="center"><b>Sheet Metal &amp; Laser DXF</b>: Flanges, bend sequence playback, flat patterns &amp; 1:1 laser-cutting DXF export</p>
    </td>
  </tr>
</table>

### 3. GB/T 2D Drafting, Horizon Dark Measurement & Gateway Portal
<table>
  <tr>
    <td width="50%">
      <img src="docs/images/06-drafting-workbench.png" alt="GB/T 2D Engineering Drafting" />
      <p align="center"><b>GB/T 14689 2D Drafting</b>: Associative 3-view, full section, GD&amp;T callouts, balloons, BOM table &amp; multi-page vector PDF export</p>
    </td>
    <td width="50%">
      <img src="docs/images/07-dark-theme-measure.png" alt="Horizon Dark Theme and Live 3D Measurement" />
      <p align="center"><b>Horizon Dark &amp; Live 3D Measurement</b>: Low-fatigue dark palette with non-modal measurement panel &amp; live 3D PMI overlay</p>
    </td>
  </tr>
</table>

<p align="center">
  <img src="docs/images/08-gateway-portal.png" alt="Gateway Portal" width="88%" />
  <br />
  <sub><b>Gateway Portal</b>: Fast templates for Parts, Sheet Metal, Assemblies &amp; GB Drawings, 4 built-in industrial showcases, and one-click STEP / Creo folder open</sub>
</p>

---

## Installation & Deployment

### macOS (Apple Silicon & Intel)

**Prerequisites**: macOS 13+, Xcode Command Line Tools, and Homebrew.

```bash
# 1. Install dependencies (Qt 6, OpenCASCADE 8.x, Eigen, nlohmann-json, GoogleTest)
brew install cmake ninja qt opencascade eigen nlohmann-json googletest

# (Optional) Install local offline Creo helper for enhanced Creo direct reading
brew install cadmpeg/tap/cadmpeg

# 2. Clone the repository to your local SSD
git clone https://github.com/ru-gong/ruigou-cad.git
cd ruigou-cad

# 3. Build, test, or bundle with one script
./scripts/build-mac.sh --run       # Release build + launch immediately
./scripts/build-mac.sh --test      # Run brand gate + all 5 CTest suites
./scripts/build-mac.sh --package   # Create self-contained out/build-mac-release/RuiGouCAD.app
```

> Copy `out/build-mac-release/RuiGouCAD.app` into `/Applications` for normal desktop launch. The headless CLI binary is built at `out/build-mac-release/rgcad-cli`.

---

### Windows (x64)

#### Option A: Portable Release Archive (Recommended for End Users)

Extract `RuiGouCAD-4.2.1-win64.zip` to any local folder (bundles Qt 6, OpenCASCADE 8.0.2, and MSVC runtime DLLs — zero installer or registry changes):
- Double-click `RuiGouCAD.exe` or `Launch-RuiGou-CAD.bat` to start the desktop application;
- Run `rgcad-cli.exe` directly from PowerShell or Command Prompt.

#### Option B: Build from Source (Developers)

**Prerequisites**: Visual Studio 2022 (MSVC `v143` x64), Windows SDK, CMake 3.24+, Ninja, Qt `6.10.3` (`msvc2022_64`), OpenCASCADE `8.0.2` (`vc14-64`), and vcpkg static headers (`eigen3`, `nlohmann-json`, `gtest`).

From an **x64 Native Tools Command Prompt for VS 2022** or configured PowerShell:

```powershell
git clone https://github.com/ru-gong/ruigou-cad.git
cd ruigou-cad

cmake -S . -B out/build-release -G Ninja `
  -DCMAKE_BUILD_TYPE=Release `
  -DUGNX_QT_ROOT="C:/Qt/6.10.3/msvc2022_64" `
  -DUGNX_OCCT_ROOT="deps/occt/opencascade-8.0.2-vc14-64" `
  -DUGNX_VCPKG_INSTALLED="deps/vcpkg_installed/x64-windows-static-md"

cmake --build out/build-release --parallel
ctest --test-dir out/build-release --output-on-failure
```

For teams using a pre-staged toolchain root, the all-in-one build/test/package script produces a self-contained portable archive `out\RuiGouCAD-4.2.1-win64.zip`:

```powershell
powershell -ExecutionPolicy Bypass -File .\scripts\build-ug.ps1 `
  -ToolchainRoot "C:\path\to\toolchain" -RunTests -PackageRelease
```

See [DEV-DUAL-MACHINE.md](DEV-DUAL-MACHINE.md) for the dual-machine macOS + Windows development workflow.

---

### Optional: Windows Headless Creo Bridge

By default, RuiGou CAD reads Creo folders, `.asm.#`, `.prt.#`, and `.pvz` **offline locally** on both macOS and Windows. When exact vendor-kernel STEP conversion is needed via an existing licensed Windows Creo Parametric seat, start the zero-dependency Python 3.9+ bridge service on Windows:

```bat
cd tools\creo-bridge
set "RUIGOU_CREO_BRIDGE_TOKEN=YOUR_RANDOM_SECRET_TOKEN"
start_creo_bridge.bat --host 0.0.0.0 --port 18765
```

Then configure **File → Import → Creo Import Settings** in RuiGou CAD to use the remote bridge URL and token. Full LAN / Parallels Desktop setup and security notes are documented in [tools/creo-bridge/README.md](tools/creo-bridge/README.md).

---

## Platform Usage Guide (macOS vs. Windows)

### 1. Using RuiGou CAD on macOS (Trackpad Mode Enabled by Default)

On macOS, **Trackpad Mode** is enabled out of the box (toggle anytime via `View (V) → Trackpad Mode` or `Preferences` when using a 3-button mouse):

| Action | macOS Trackpad Gesture | Notes |
| :--- | :--- | :--- |
| **3D Orbit** | **Two-finger scroll** (up/down/left/right) | Automatically switches to 2D pan inside Sketch Task |
| **3D Pan** | **Two-finger press & drag** (≥ 5 px) | Smooth viewport panning without popping context menus |
| **Context Menu** | **Stationary two-finger tap/click** (< 5 px) | Opens face/part/canvas context menu |
| **Cursor-Anchored Zoom** | **Pinch** or `Ctrl` + two-finger scroll | Zooms directly toward the cursor position |
| **Screen-Normal Roll** | **Two-finger twist** / `Alt` + scroll / `Alt + ←/→` | Also available via the ViewCube roll buttons |
| **8-Way Radial Menu** | `Cmd` / `Ctrl` + right-drag | Instant access to views & common tools |
| **Open Creo / STEP** | Drag folders, `.asm.#`, `.prt.#`, `.pvz`, `.stp` onto the window | Or click **Creo Folder / Import STEP** in Gateway |

---

### 2. Using RuiGou CAD on Windows (Classic 3-Button Mouse)

On Windows, RuiGou CAD defaults to classic industrial 3-button mouse navigation (laptop users can enable `View (V) → Trackpad Mode` at any time):

| Action | Windows 3-Button Mouse | Notes |
| :--- | :--- | :--- |
| **3-DOF Trackball Orbit** | **Hold Middle Button (MMB) + Drag** | Dragging along the outer viewport ring performs screen-normal roll |
| **Screen-Normal Roll** | `Alt` + MMB drag or `Alt + ←/→` | Exact 15° steps per keypress |
| **3D Pan** | `Shift` + MMB drag or **MMB + RMB drag** | Familiar mechanical CAD ergonomics |
| **Cursor-Anchored Zoom** | **Scroll Wheel** or `Ctrl` + MMB drag | Smooth zoom for large assemblies |
| **Advance / Confirm Panel** | **Middle-Click (MB2)** or `Enter` | Commit active feature dialogs without moving to OK |
| **8-Way Radial Menu** | **Hold Right Button (RMB) + Drag** (≥ 14 px) | Quick 8-direction gesture menu |
| **Context Menu** | **Right-Click** | Entity-aware menu on faces, edges, or components |

---

### 3. Essential Cross-Platform Shortcuts

| Shortcut | Action | Shortcut | Action |
| :--- | :--- | :--- | :--- |
| `Ctrl + K` | Command Finder (fuzzy Pinyin / Chinese / English) | `?` | Shortcut Cheat Sheet |
| `S` | Create Sketch (Two-Stage 3D Placement) | `X` | Extrude Feature |
| `F` | Fit View to Scene | `F8` | Orient Normal to Nearest Plane |
| `Ctrl + Alt + M` | Switch to **Modeling** | `Ctrl + Alt + N` | Switch to **Sheet Metal** |
| `Ctrl + Shift + D` | Switch to **Drafting** | `Alt + ← / →` | Roll ±15° around screen normal |

---

### 4. Headless CLI (`rgcad-cli`) Quick Examples

Use `./out/build-mac-release/rgcad-cli` on macOS or `rgcad-cli.exe` on Windows:

```bash
# 1. Run strict solid/import validation on a STEP, .rgcad, or Creo folder (JSON stdout, exit 2 on failure)
rgcad-cli --inspect ./gearbox_assy --strict --require-solid

# 2. Export a grouped BOM CSV with local blank dimensions
rgcad-cli --bom ./gearbox_assy ./bom.csv --overwrite

# 3. Compare 3D geometry deviation between two revisions (millimeters)
rgcad-cli --compare ./housing_v1.step ./housing_v2.step --max-dist 50 --tol 0.10

# 4. Batch convert (Creo folders, .pvz, STEP, IGES, BREP, STL, OBJ -> STEP / DXF / PDF)
rgcad-cli --convert ./assembly_folder ./export.step --overwrite
rgcad-cli --convert ./bracket.rgcad ./drawing.pdf --overwrite

# 5. Generate sample demo files
rgcad-cli --demo ./demo_output
```

---

## Repository Structure

```text
ruigou-cad/
├── apps/                  # Desktop app entry (RuiGouCAD), CLI entry (rgcad-cli), icons & legal notices
├── include/ugnx/          # Public C++20 headers (core / kernel / sketch / feature / assembly / drafting / ui)
├── src/                   # Implementations (OCCT kernel, offline Creo reader, OpenGL 3.3 viewport, Qt 6 UI)
├── tests/                 # Automated unit, UX acceptance, business scenario & performance test suites
├── scripts/               # macOS (build-mac.sh) / Windows (build-ug.ps1) build scripts & static brand gates
├── tools/creo-bridge/     # Optional Windows headless Creo conversion service & setup guide
├── docs/images/           # Workbench showcase screenshots for documentation
├── CMakeLists.txt         # Cross-platform CMake build configuration & version source of truth
└── DEV-DUAL-MACHINE.md    # Dual-machine macOS + Windows development guide
```

---

## Copyright & Third-Party Notices

- **Copyright**: © 2026 **RuGong Studio (汝工数字工程工作室)**. See [apps/resources/版权与许可声明.txt](apps/resources/版权与许可声明.txt) for full terms.
- **Open-Source Components**: Dynamically links **OpenCASCADE Technology 8.0.2 (LGPL-2.1)** and **Qt 6**, and uses Eigen3, nlohmann/json, and GoogleTest. Full third-party license texts are included in [apps/resources/THIRD-PARTY-NOTICES.txt](apps/resources/THIRD-PARTY-NOTICES.txt).
