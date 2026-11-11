# T001 工程骨架：CMake、第三方库、窗口、ImGui

| 项 | 值 |
|---|---|
| 状态 | 完成 |
| 周 | W1 |
| 依赖 | — |
| 需先审计划 | 否 |
| 预估 | 中 |
| 对应需求 | tech-spec §1、§7；D001、D002 |

## 目标
搭出一个能在命令行和 VS 里编译的 CMake 工程：打开窗口，清屏，显示一个 ImGui 窗口（含中文），开启 GL debug output。

## 范围
- 范围内：`CMakeLists.txt`、`third_party/`、`src/main.cpp`、`src/core/window.*`、`assets/fonts/`、`.gitignore`、CLAUDE.md 的「常用命令」一节
- 范围外：固定步长、回放、截图（属于 T002）；任何渲染内容
- 第三方库的获取：需要联网下载源码。**执行前在 BOARD §3 列出下载清单（库、版本、来源），等人确认**；也可以由人手动放好

## 验收标准
- [ ] A1 命令行 `cmake` 配置和 Debug/Release 编译都通过（编译日志）
- [ ] A2 运行后窗口显示 ImGui 窗口，中文正常显示（截图：这时还没有截图功能，可以用 `glReadPixels` 写一个临时版本，或请人截图）
- [ ] A3 GL debug output 回调接到日志，启动过程无 error
- [ ] A4 VS 2026 用「打开文件夹」能直接打开并编译（🎮 人确认）
- [ ] A5 旧的 `CG2026/` 目录已经删除（删除前确认里面没有人写的代码），`.gitignore` 覆盖 `build/ out/ .vs/`

## 人工备注

---
## 模型理解
**复述目标**：建立后续所有任务都要用的编译和运行底座（tech-spec §1、§7）。完成后能打开窗口，显示中文 ImGui，GL 报错能进日志。

**环境调查（2026-11-11）**
- VS 2026（18.10.3）自带 CMake、MSBuild，生成器用 `Visual Studio 18 2026`。
- 本机没有 Python，所以 glad2 生成器不能在本地跑。GLFW 自带的 glad 只有 GL 3.3 兼容模式，没有 DSA，不够用 → 改从 gen.glad.sh 在线生成 GL 4.5 core + KHR_debug 的 header-only 加载器。
- GitHub 通过本机代理 127.0.0.1:7897 可以访问。
- 中文字体：系统里有 `msyh.ttc`、`NotoSansSC-VF.ttf`、`simhei.ttf`。微软雅黑不能再分发，所以**运行时从 `C:/Windows/Fonts` 加载**（优先 msyh，依次回退）；`assets/fonts/` 暂时不放文件。

**实现计划**
1. 下载第三方源码到 `third_party/`（清单见 BOARD §3，需人确认），每个库附 `VERSION.txt` 记录版本和来源。
2. 顶层 `CMakeLists.txt`：C++20，开启 `/W4 /utf-8 /permissive-`（只对本项目代码，不对第三方库）；GLFW 用 `add_subdirectory` 编译（关掉 examples、tests、docs）；glad、imgui、stb 编成静态库。
3. 编译期把 `PROJECT_ROOT` 定义成宏，运行时以它为根目录找 shaders 和 config（T002 再做命令行覆盖）。
4. `src/core/window.*`：GLFW 窗口，请求 4.5 core + debug context，开 vsync，装上 `glDebugMessageCallback`（输出到 stderr，按严重级别过滤）。
5. `src/main.cpp`：主循环 = 清屏 + ImGui 演示窗口（中文标签 + GL 版本信息 + FPS）。
6. 临时截图：`--screenshot <png>` 在第 60 帧用 `glReadPixels` + stb_image_write 存图后退出。T002 会把它重构成正式功能。
7. 删除 `CG2026/`：已确认里面只有 VS 自动生成的空工程（vcxproj 的 ItemGroup 为空，没有任何源文件）。
8. 更新 CLAUDE.md 的「常用命令」。

**偏离 tech-spec 的地方**
- ImGui 用 master 分支的 v1.92.9b，不用 docking 分支：调参面板用不到停靠和多视口，master 更稳定。完成后同步修改 tech-spec。

**风险与假设**
- gen.glad.sh 的在线生成接口可能变化 → 回退方案：从 GitHub 下载 glad 仓库源码，用便携版 Python 生成（需要另外批准）。
- ImGui 加载中文字形：1.92 起字体改为按需加载，不用再预先指定 `GetGlyphRangesChineseFull`，内存问题不大。

**自测方案**
- A1：命令行跑 Debug 和 Release 编译，看日志。
- A2：`--screenshot out/t001.png` 截图，用 Read 打开亲眼检查中文。
- A3：stderr 日志中没有 `[GL ERROR]`；另外故意触发一次错误（只在自检开关打开时），确认回调确实生效。
- A4：🎮 人确认。
- A5：`git status` + 查看 `.gitignore`。

## 实施记录
- **第三方库**（人已确认下载清单，BOARD Q3）：`third_party/` 下 7 个库，每个都附 `VERSION.txt`（版本 + 来源 + 裁剪说明）。GLFW 删掉了 docs、examples、tests；ImGui 只保留核心源码和 glfw、opengl3 后端。
- **glad**：通过 POST gen.glad.sh 生成（`gl=4.5`, `profile=gl=core`, `GL_KHR_debug`, `HEADER_ONLY`），不带内置 loader，改用 `glfwGetProcAddress`。
- `CMakeLists.txt`：GLFW 用 add_subdirectory 编译，imgui 编成静态库，其余是 INTERFACE 头文件库。本项目代码开 `/W4 /utf-8 /permissive-`，第三方头文件走 `/external:W0` 屏蔽警告。定义 `PROJECT_ROOT` 宏；VS 调试器的工作目录设为项目根目录。
- `src/core/gl_impl.cpp`：集中放 glad 和 stb 的实现宏。
- `src/core/window.{h,cpp}`：创建 4.5 core + debug context，启用同步 debug output；日志统一用 `[GL ERROR]` / `[GL WARN]` 前缀，方便 grep；`glErrorCount()` 供退出码使用。
- `src/main.cpp`：临时命令行参数 `--frames`、`--screenshot`、`--gl-selftest`；有意外 GL 错误时退出码为 2。
- 删除了 `CG2026/`（里面只有空的 VS 工程）。

## 检查记录
- **A1 ✅** CMake 配置成功（生成器 VS 18 2026, x64）；Debug、Release 都编译通过，本项目代码 0 警告。
- **A2 ✅** `build/Debug/delivery.exe --screenshot out/t001.png` 运行 60 帧后截图退出，退出码 0。我打开截图检查过：中文标题和正文渲染正常，没有方块字。显示 GL 4.5.0 NVIDIA 617.42 / RTX 5070 Ti，约 158 FPS。
- **A3 ✅** 正常启动时日志里没有 `[GL ERROR]`。`--gl-selftest` 下故意绑定一个不存在的纹理，回调输出了 `[GL ERROR] (HIGH, id=1282) GL_INVALID_OPERATION`，说明回调确实生效。
- **A4 ✅** 人确认通过（2026-11-11，「T001 验收通过」）。
- **A5 ✅** `CG2026/` 已删除；`.gitignore` 覆盖 `build/ out/ .vs/ *.user`。

**自评**
- 与 tech-spec 的偏离：ImGui 用 master 分支而不是 docking 分支（理由见「模型理解」），已同步到 tech-spec §1。中文字体在运行时从系统目录加载，`assets/fonts/` 暂不使用。
- 日志里有一条 `[GL WARN] id=131154 Pixel-path performance warning`，来自截图时的 glReadPixels，是 NVIDIA 的性能提示，不是错误，不影响结果。
- 技术债：命令行解析和截图是临时写在 main.cpp 里的，T002 要把它们重构到 `core/cli`、`core/screenshot`。
- 性能：空场景约 158 FPS（开着 vsync，跟显示器刷新率一致）。

## 学习报告
- [L001 从课本到一个窗口：OpenGL 程序的骨架](../learn/L001-T001-from-theory-to-window.md)（验收后补写）
