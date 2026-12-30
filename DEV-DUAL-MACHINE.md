# 睿构三维 CAD (RuiGou CAD) — Windows + Mac 双机协同开发指南

本工程采用 **C++20 + Qt 6 + OpenCASCADE 8 + OpenGL 3.3 Core** 跨平台架构，支持在 **Windows (x64 MSVC)** 与 **macOS (Apple Silicon / Intel)** 双端原生编译、测试与运行，并通过 **GitHub 私有仓库** 同步源码。

---

## 一、首次在 Mac 上拉取并运行（仅需 3 步）

### 1. 安装 Homebrew 基础依赖（终端执行一次）
```bash
brew install cmake ninja qt opencascade eigen nlohmann-json googletest
```

### 2. 克隆您的 GitHub 私有仓库到 Mac 本机 SSD
> 请克隆到 Mac 本机目录（如 `~/Projects`），不要在局域网 SMB 挂载盘内直接编译。
```bash
mkdir -p ~/Projects && cd ~/Projects
git clone https://github.com/ru-gong/ruigou-cad.git
cd ruigou-cad
```

### 3. 一键编译并启动
```bash
# 编译 Release 并直接启动界面
./scripts/build-mac.sh --run

# 运行品牌门禁 + 全套单元测试
./scripts/build-mac.sh --test

# 打包独立的 macOS 原生应用 RuiGouCAD.app
./scripts/build-mac.sh --package
```

---

## 二、在 Windows 主机本机编译与打包离线分发包

本机工程根目录位于 `C:\Users\rea\Documents\rea\new-ug\ug-nx-studio`。在 Windows PowerShell 中执行：
```powershell
cd C:\Users\rea\Documents\rea\new-ug\ug-nx-studio

# 编译 Release + 跑全套测试 + 生成免安装离线包 out\RuiGouCAD-<版本>-win64.zip
powershell -ExecutionPolicy Bypass -File .\scripts\build-ug.ps1 -RunTests -PackageRelease

# 仅快速增量编译并打包
powershell -ExecutionPolicy Bypass -File .\scripts\build-ug.ps1 -PackageRelease
```

---

## 三、双机同时开发不冲突的日常工作流

1. **开始改代码前先拉取最新进度**：
   ```bash
   git pull --rebase
   ```
2. **双机并行开发不同功能时，建议用短分支隔离**：
   * 在 Mac 上开发新功能：
     ```bash
     git switch -c feat/mac-work
     # 修改并验证通过后推送
     git add -A && git commit -m "feat: ..."
     git push -u origin feat/mac-work
     ```
   * 在这台 Windows 上开发或合并发版：
     ```bash
     git fetch origin
     git merge origin/feat/mac-work
     git push origin master
     ```
3. **版本号规范**：
   * 有功能更新发版时，只需修改根目录 `CMakeLists.txt` 第 6 行的 `project(ug_nx_studio VERSION x.y.z LANGUAGES CXX)`（以及 `apps/resources/` 下两份声明文本的版本号），窗口标题、欢迎页、关于弹窗、构建指纹与离线包文件名会自动全局同步。
