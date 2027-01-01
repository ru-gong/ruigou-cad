<div align="center">

# 睿构三维 CAD · RuiGou CAD

**面向现代工程设计与制造的一体化原生三维 CAD 平台（macOS & Windows）**

[![Version](https://img.shields.io/badge/version-4.2.1-C97A18?style=flat-square)](#)
[![C++20](https://img.shields.io/badge/C%2B%2B-20-555555?style=flat-square)](#)
[![Qt 6](https://img.shields.io/badge/Qt-6-41CD52?style=flat-square)](#)
[![OpenCASCADE](https://img.shields.io/badge/OpenCASCADE-8.0.2-2B6CB0?style=flat-square)](#)
[![Platform](https://img.shields.io/badge/platform-macOS%20(Apple%20Silicon%20%2F%20Intel)%20%7C%20Windows%20x64-333333?style=flat-square)](#)

**简体中文** · [English](README_EN.md)

</div>

![睿构三维 CAD 建模工作台](docs/images/01-modeling-workbench.png)

---

## 简介

**睿构三维 CAD（RuiGou CAD）** 是一款基于 **C++20 + Qt 6 + OpenCASCADE 8 + OpenGL 3.3 Core** 打造的跨平台本地三维机械设计软件。它将**参数化实体/曲面建模、同步直接编辑、钣金展开、大型装配、Creo 原始工程离线直读、国标 (GB/T) 二维工程图、实时三维测量/PMI 与无头命令行工具 `rgcad-cli`** 集成在一个轻量、高速、零外部云依赖的原生应用中，在 **macOS（Apple Silicon / Intel）** 与 **Windows（x64）** 双端均可开箱运行。

---

## 能做什么 · 核心功能

| 模块 | 核心能力 |
| :--- | :--- |
| **参数化实体与草图** | 两段式三维草图放置（实时琥珀色网格与 `XH/YV/ZN` 预览）、自适应参考方向选择（面法向 / 圆面法向 / 边切向 / 两点向量）、二维几何约束与尺寸驱动；拉伸、旋转、扫掠、通过曲线组放样、孔系、螺纹、边倒圆、倒斜角、抽壳、拔模、筋、布尔运算、阵列与镜像；完整特征历史树、回滚滑块与表达式驱动。 |
| **同步直接建模** | 面向导入 STEP / IGES / Creo 无历史模型，支持移动面、拉出面、删除面、替换面、设为共面/同轴、直接重设圆角与孔径尺寸。 |
| **曲线与自由曲面** | 3D 样条、桥接曲线、投影曲线、直纹面、扫掠面、通过曲线网格、曲面修剪与缝合、偏置加厚与连续性分析。 |
| **钣金设计与下料** | 突出块、弯边、轮廓弯边、二次折弯、闭合拐角、卷边、凹坑与法向除料；支持 K 因子/折弯扣除参数配置、自动展平图样、折弯工序表回放与 **1:1 激光切割 DXF 导出**。 |
| **装配与原位编辑** | 多级子装配树、同心/接触对齐/距离约束求解、间隙与实时干涉检查、一键爆炸视图、内置国标标准件库（GB5783/GB70/GB6170/GB276/渐开线齿轮）；支持**在总成中双击单件进入原位编辑**，以及**在三维视口点选零件自动同步定位装配树**。 |
| **Creo 工程直读与格式互通** | 原生支持 `.rgcad`（兼容 `.ugnx`）、STEP (AP203/214/242)、IGES、BREP、STL、OBJ；**支持直接拖入或打开 Creo 原始文件夹、`.asm.#`、`.prt.#` 与 `.pvz` 轻量化包**（内置多阶段解析引擎与多核 `.brep` 本地磁盘缓存），亦可选配 Windows 原厂 Creo 无头桥接服务。 |
| **国标二维工程图** | 符合 **GB/T 14689** 标准图框与标题栏；自动生成三视图、投影视图、全剖/半剖/局部放大与等轴测视图；支持线性/直径/角度尺寸、GD&T 形位公差、粗糙度、国标焊接符号、自动球标与 BOM 明细表；一键导出 **BOM CSV、DXF 与多页矢量 PDF**。 |
| **实时测量与工程分析** | 非模态实时 3D 测量（距离、角度、体积、曲面、曲线、点位），支持将测量值存为参数表达式或 3D PMI 标注；实时动态剖切滑块、材料质量/质心/惯性矩计算、拔模与壁厚/曲率诊断。 |
| **无头命令行 `rgcad-cli`** | 面向自动化脚本与 CI 流水线的无界面 CLI：支持模型质检（`--inspect --strict` JSON 输出）、BOM 汇总（`--bom` CSV）、双版本三维偏差对比（`--compare`）及批量跨格式转换（`--convert` 转 STEP/DXF/PDF）。 |

---

## 对比传统工程软件的优化

| 维度 | 传统重型桌面三维 CAD | 睿构三维 CAD（RuiGou CAD） |
| :--- | :--- | :--- |
| **体量与跨平台** | 安装包常达 15–30 GB，绑定 Windows 与复杂许可服务，Mac 用户只能走虚拟机且图形卡顿。 | 原生 C++20 / Qt 6 编译，**原生支持 Apple Silicon / Intel Mac 与 Windows 免安装便携包**，冷启动秒开、内存占用极低。 |
| **触摸板与三维旋转** | 高度依赖传统三键鼠标，笔记本触摸板下常无法完成绕屏幕法向滚转，平移与右键菜单易冲突。 | 内置 **3-DOF 虚拟轨迹球 + 4 种屏幕法向滚转方式**；专属**触摸板模式**支持双指滑动旋转、**双指按下拖动平移 3D**、原地双指轻点弹菜单、捏合光标定点缩放。 |
| **打开 Creo 原始目录** | 需安装完整 Creo 或提前手工导出 STEP；版本后缀 `.asm.12 / .prt.27` 无法被普通软件识别。 | **本机离线直读** Creo 文件夹、数字版本后缀与 `.pvz`，自动解析最新修订与装配树，内置多核 `.brep` 本地缓存实现二次秒开（按需还支持 Windows 原厂桥接）。 |
| **界面与建模交互** | 工具栏冗余割裂，弹窗层级深；定义方向常需反复切换点/边/面子模式。 | 经典**单行统一 Ribbon + 应用模块标签 + 动态标题栏**；草图采用**两段式 3D 放置预览**；参考方向采用**自适应单收集器**（点面取法向、点圆取圆面法向、点边取切向、点两点自动构建向量）。 |
| **视觉疲劳与检索效率** | 传统冷蓝高亮界面长时间看图易疲劳；命令深藏多层菜单难查找。 | 零冷蓝 **Horizon Light（暖工业浅灰）与 Horizon Dark（深炭灰）** 双主题一键切换；全局 `Ctrl+K` 拼音/中文/英文模糊命令搜索，非模态实时测量不打断操作。 |
| **批处理与自动化** | 批处理通常需要购买昂贵二次开发授权并依赖启动完整 GUI 会话。 | 内置原生无头工具 `rgcad-cli`，单条命令即可完成批量质检、BOM 导出、两版模型偏差比对与 PDF/DXF/STEP 转换。 |

---

## 典型界面展示

### 1. 参数化建模与两段式草图放置
<table>
  <tr>
    <td width="50%">
      <img src="docs/images/02-sketch-placement.png" alt="两段式草图 3D 放置" />
      <p align="center"><b>两段式草图 3D 放置</b>：点击草图先选平面与自适应参考方向，视口实时预览琥珀色网格与 <code>XH / YV / ZN</code> 坐标轴</p>
    </td>
    <td width="50%">
      <img src="docs/images/03-sketch-task.png" alt="二维草图任务环境" />
      <p align="center"><b>二维草图任务环境</b>：确认放置后自动正视草图平面，提供轮廓/约束/尺寸与完全约束状态反馈</p>
    </td>
  </tr>
</table>

### 2. 大型装配与钣金设计
<table>
  <tr>
    <td width="50%">
      <img src="docs/images/04-assembly-workbench.png" alt="装配工作台与爆炸视图" />
      <p align="center"><b>装配与爆炸视图</b>：多级组件树、装配约束导航器、国标标准件库与视口-装配树双向定位</p>
    </td>
    <td width="50%">
      <img src="docs/images/05-sheet-metal-workbench.png" alt="钣金工作台" />
      <p align="center"><b>钣金设计与激光展开</b>：支持弯边、折弯表、自动展平图样与 1:1 激光下料 DXF 导出</p>
    </td>
  </tr>
</table>

### 3. 国标工程图、深色主题测量与开始门户
<table>
  <tr>
    <td width="50%">
      <img src="docs/images/06-drafting-workbench.png" alt="国标 GB/T 工程图" />
      <p align="center"><b>国标 (GB/T 14689) 工程图</b>：自动关联三视图、剖视图、GD&T 形位公差、球标、BOM 表与多页矢量 PDF 导出</p>
    </td>
    <td width="50%">
      <img src="docs/images/07-dark-theme-measure.png" alt="Horizon Dark 深色主题与实时 3D 测量" />
      <p align="center"><b>Horizon Dark 与实时测量</b>：深色低疲劳主题配合非模态 3D 测量面板与实时 PMI 标注</p>
    </td>
  </tr>
</table>

<p align="center">
  <img src="docs/images/08-gateway-portal.png" alt="开始门户" width="88%" />
  <br />
  <sub><b>开始门户（Gateway）</b>：快速新建零件/钣金/装配/国标图，内置四大工业样板与一键打开 STEP / Creo 文件夹入口</sub>
</p>

---

## 安装与部署

### macOS（Apple Silicon / Intel）

**环境要求**：macOS 13+、Xcode Command Line Tools、Homebrew。

```bash
# 1. 安装构建依赖（Qt 6、OpenCASCADE 8.x、Eigen、nlohmann-json、GoogleTest）
brew install cmake ninja qt opencascade eigen nlohmann-json googletest

# （可选）安装本机离线 Creo 解析加速引擎
brew install cadmpeg/tap/cadmpeg

# 2. 克隆仓库到本机 SSD
git clone https://github.com/ru-gong/ruigou-cad.git
cd ruigou-cad

# 3. 一键构建、测试或打包
./scripts/build-mac.sh --run       # Release 编译并直接启动界面
./scripts/build-mac.sh --test      # 运行品牌合规门禁 + 全套 5 组 CTest 单元测试
./scripts/build-mac.sh --package   # 打包独立可分发的 out/build-mac-release/RuiGouCAD.app
```

> 若打包了 `.app`，可将 `out/build-mac-release/RuiGouCAD.app` 直接拖入 `/Applications` 使用；无头 CLI 位于 `out/build-mac-release/rgcad-cli`。

---

### Windows（x64）

#### 方式一：使用离线便携包（推荐终端用户）

解压发布产物 `RuiGouCAD-4.2.1-win64.zip` 至任意本地目录（内置全套 Qt 6、OpenCASCADE 8.0.2 与 VC++ 运行库，无需安装注册表）：
- 双击 `RuiGouCAD.exe` 或 `启动 睿构三维 CAD.bat` 即可运行；
- 同目录下的 `rgcad-cli.exe` 可直接在 PowerShell / CMD 中调用。

#### 方式二：从源码编译（开发者）

**环境要求**：Visual Studio 2022（MSVC `v143` x64）、Windows SDK、CMake 3.24+、Ninja、Qt `6.10.3`（msvc2022_64）、OpenCASCADE `8.0.2`（vc14-64）、vcpkg 静态头文件（`eigen3`、`nlohmann-json`、`gtest`）。

在 **x64 Native Tools Command Prompt for VS 2022** 或配置好编译环境的 PowerShell 中执行：

```powershell
git clone https://github.com/ru-gong/ruigou-cad.git
cd ruigou-cad

# 标准 CMake + Ninja 构建（按本机依赖路径替换变量）
cmake -S . -B out/build-release -G Ninja `
  -DCMAKE_BUILD_TYPE=Release `
  -DUGNX_QT_ROOT="C:/Qt/6.10.3/msvc2022_64" `
  -DUGNX_OCCT_ROOT="deps/occt/opencascade-8.0.2-vc14-64" `
  -DUGNX_VCPKG_INSTALLED="deps/vcpkg_installed/x64-windows-static-md"

cmake --build out/build-release --parallel
ctest --test-dir out/build-release --output-on-failure
```

若使用团队预配置工具链目录，可直接运行一键构建、测试与离线打包脚本：

```powershell
powershell -ExecutionPolicy Bypass -File .\scripts\build-ug.ps1 `
  -ToolchainRoot "C:\path\to\toolchain" -RunTests -PackageRelease
```
构建完成后会自动生成免安装压缩包 `out\RuiGouCAD-4.2.1-win64.zip`。双机协同开发流程详见 [DEV-DUAL-MACHINE.md](DEV-DUAL-MACHINE.md)。

---

### 可选：部署 Windows Creo 原厂无头桥接

睿构默认在 macOS 与 Windows 上均使用**本机离线直读**打开 Creo 文件夹、`.asm.#`、`.prt.#` 和 `.pvz`。若遇到极端复杂特征需要调用已授权的 Windows 本机 Creo Parametric 导出原厂精确 STEP，可在 Windows 机器上启动内置零依赖 Python 3.9+ 桥接服务：

```bat
cd tools\creo-bridge
set "RUIGOU_CREO_BRIDGE_TOKEN=YOUR_RANDOM_SECRET_TOKEN"
start_creo_bridge.bat --host 0.0.0.0 --port 18765
```

随后在睿构客户端进入 **文件 → 导入 → Creo 导入设置**，切换为「远程 Windows Creo 原厂无头桥接」，填入局域网/虚拟机地址与令牌即可。完整部署、Parallels Desktop 联调及安全边界说明见 [tools/creo-bridge/README.md](tools/creo-bridge/README.md)。

---

## macOS 与 Windows 分别怎么用

### 1. macOS 日常操作指南（默认启用触摸板模式）

macOS 版启动后默认开启 **触摸板模式**（可在顶部菜单 `视图(V) → 触摸板模式` 或 `首选项` 中随时切换为三键鼠标模式）：

| 操作目的 | Mac 触摸板手势 | 说明 |
| :--- | :--- | :--- |
| **三维轨道旋转** | **双指上下/左右滑动** | 草图环境下自动切换为二维平滑平移 |
| **三维视图平移** | **双指按下触摸板并拖动**（位移 ≥ 5 px） | 松开即停，不误触发快捷菜单 |
| **上下文快捷菜单** | **双指原地轻点**（位移 < 5 px） | 空白处或零件上弹出上下文菜单 |
| **以光标为中心缩放** | **双指捏合/张开** 或 `Ctrl` + 双指滑动 | 自动向鼠标光标位置缩放 |
| **垂直屏幕法向滚转** | **双指旋拧** / `Alt` + 双指滑动 / `Alt + ←/→` | 也可点击右上角视图魔方旁的顺/逆时针滚转钮 |
| **8 向径向快捷菜单** | `Cmd` / `Ctrl` + 右键拖动 | 快速切换视图或常用建模命令 |
| **打开 Creo / STEP** | 直接拖拽文件夹、`.asm.#`、`.prt.#`、`.pvz`、`.stp` 到窗口 | 或在开始门户点击「Creo 文件夹 / 导入 STEP」 |

> 若在 Mac 上外接了三键鼠标，可关闭 `视图(V) → 触摸板模式`，即可立即切换到下方经典三键鼠标操作习惯。

---

### 2. Windows 日常操作指南（经典工业三键鼠标）

Windows 版默认遵循机械 CAD 工程师最熟悉的三键鼠标逻辑（笔记本用户同样可在 `视图(V) → 触摸板模式` 中一键开启触摸板模式）：

| 操作目的 | Windows 三键鼠标操作 | 说明 |
| :--- | :--- | :--- |
| **3-DOF 虚拟轨迹球旋转** | **按住中键拖动（MMB）** | 在视口外缘拖动自动切换为屏幕法向滚转 |
| **屏幕法向精细滚转** | `Alt` + 中键拖动 或 `Alt + ←/→` | 每次按键精准滚转 15° |
| **三维视图平移** | `Shift` + 中键拖动 或 **中键 + 右键同时拖动** | 兼容传统工程软件手感 |
| **以光标为中心缩放** | **滚轮上下滚动** 或 `Ctrl` + 中键拖动 | 支持大装配平滑缩放 |
| **推进/确认当前命令** | **中键单击（MB2）** 或 `Enter` | 在参数面板中无需移动鼠标去点「确定」 |
| **8 向径向快捷菜单** | **按住右键拖动**（位移 ≥ 14 px） | 8 方向快速触发视图/隐藏/测量等高频命令 |
| **上下文快捷菜单** | **右键单击** | 对选中面、边或装配组件弹出快捷操作 |

---

### 3. 双端通用高频快捷键

| 快捷键 | 功能 | 快捷键 | 功能 |
| :--- | :--- | :--- | :--- |
| `Ctrl + K` | 全局命令查找器（支持拼音/中文/英文模糊搜索） | `?` | 打开快捷键速查弹窗 |
| `S` | 创建草图（进入两段式 3D 放置） | `X` | 拉伸特征 |
| `F` | 视图适配全显（Fit All） | `F8` | 正视最近基准面 |
| `Ctrl + Alt + M` | 切换至 **建模** 模块 | `Ctrl + Alt + N` | 切换至 **钣金** 模块 |
| `Ctrl + Shift + D` | 切换至 **工程制图** 模块 | `Alt + ← / →` | 绕屏幕法向滚转 ±15° |

---

### 4. 无头命令行 `rgcad-cli` 常用示例

macOS 使用 `./out/build-mac-release/rgcad-cli`，Windows 使用 `rgcad-cli.exe`：

```bash
# 1. 对 STEP / .rgcad / Creo 目录执行严格几何质检（输出 JSON，实体异常返回退出码 2）
rgcad-cli --inspect ./gearbox_assy --strict --require-solid

# 2. 从装配或 Creo 工程直接汇总并导出 BOM CSV（含毛坯包络尺寸）
rgcad-cli --bom ./gearbox_assy ./bom.csv --overwrite

# 3. 对比两个版本模型（revA vs revB）的三维几何偏差（单位 mm）
rgcad-cli --compare ./housing_v1.step ./housing_v2.step --max-dist 50 --tol 0.10

# 4. 跨格式转换（支持 Creo 文件夹 / .pvz / STEP / IGES / BREP / STL / OBJ / DXF / PDF）
rgcad-cli --convert ./assembly_folder ./export.step --overwrite
rgcad-cli --convert ./bracket.rgcad ./drawing.pdf --overwrite

# 5. 生成演示工程与样板文件
rgcad-cli --demo ./demo_output
```

---

## 仓库目录结构

```text
ruigou-cad/
├── apps/                  # 桌面端入口 (RuiGouCAD)、命令行入口 (rgcad-cli) 与品牌/许可资源
├── include/ugnx/          # 核心模块头文件（core / kernel / sketch / feature / assembly / drafting / ui）
├── src/                   # 模块实现（含 OCCT 建模内核、Creo 本机直读解析器、OpenGL 3.3 视口与 Qt 6 UI）
├── tests/                 # 自动化单元测试与 UX / 业务 / 性能测试套件
├── scripts/               # macOS (build-mac.sh) / Windows (build-ug.ps1) 构建脚本与品牌静态门禁
├── tools/creo-bridge/     # 可选 Windows 原厂 Creo 无头桥接服务与文档
├── docs/images/           # README 典型工作台截图
├── CMakeLists.txt         # 跨平台 CMake 构建定义与版本号配置
└── DEV-DUAL-MACHINE.md    # macOS + Windows 双机协同开发手册
```

---

## 版权与第三方声明

- **版权归属**：© 2026 **汝工数字工程工作室（RuGong Studio）**（著作权人：汝工）。详细版权与使用条款见 [apps/resources/版权与许可声明.txt](apps/resources/版权与许可声明.txt)。
- **第三方开源组件**：本软件动态链接 **OpenCASCADE Technology 8.0.2（LGPL-2.1）** 与 **Qt 6**，并使用了 Eigen3、nlohmann/json、GoogleTest 等开源库，完整许可文本见 [apps/resources/THIRD-PARTY-NOTICES.txt](apps/resources/THIRD-PARTY-NOTICES.txt)。
