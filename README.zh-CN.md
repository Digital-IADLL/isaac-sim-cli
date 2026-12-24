<h1 align="center">SimCtl</h1>

<p align="center"><a href="README.md">English</a> · <strong>简体中文</strong></p>

<p align="center"><strong>让 AI 智能体操控 NVIDIA Isaac Sim，看它如何根据仿真结果改进下一次动作。</strong></p>

<p align="center">
  <a href="#start">快速开始</a> ·
  <a href="#demo">复现演示</a> ·
  <a href="#agent">接入智能体</a> ·
  <a href="技术方案.md">技术方案</a> ·
  <a href="LICENSE">MIT</a>
</p>

> “让机械臂把水倒进杯子，至少倒进 55%。先试 60°，没达标就根据壶里剩下的水再试一次。”

[![SimCtl 在 Isaac Sim 中完成两轮倒茶。左侧首轮 60°，归位入杯率 32.27%。右侧修订为 74°，归位入杯率 64.42%。](media/pour-preview.gif)](https://raw.githubusercontent.com/Digital-IADLL/isaac-sim-cli/main/media/pour-comparison.mp4)

<p align="center"><a href="https://raw.githubusercontent.com/Digital-IADLL/isaac-sim-cli/main/media/pour-comparison.mp4"><strong>↓ 下载 34 秒完整对照视频（MP4 · 7.5 MB）</strong></a>　·　<a href="模型接口.md">查看模型与实测数据</a></p>

**同一只壶，同一条路线。第二次，杯里的水接近翻倍。** 首轮结束时，3,443 个仿真粒子中有 2,332 个还在壶里。SimCtl 据此调整倾角目标，用 OSQP 重新求解，再让机械臂抓壶、绕柱、倾倒、归位。

| 这次实验 | 目标倾角 | 归位时杯内粒子 | 洒出粒子 | 归位窗口最低入杯率 |
| --- | ---: | ---: | ---: | ---: |
| 首轮试倒 | 60° | 1,111 | 0 | 32.27% |
| 调整后重试 | 74° | 2,218 | 4 | **64.42%** |

动图取自两轮 Isaac Sim 视口实录，按动作阶段对齐并加速播放。入杯率取茶壶归位后稳定窗口中最低的杯内粒子占比。这组结果来自固定场景，粒子数不能直接换算成毫升。

## 从一句话到一次可复核的实验

SimCtl 把本机智能体和远端 Isaac Sim 连起来。你可以在控制机上发出任务，在仿真机上看到计划轨迹和实际动作，随时暂停或接管。控制机无需安装 Isaac Sim。

| 交给智能体的任务 | 你能看到什么 | 从哪里开始 |
| --- | --- | --- |
| “先给我看搬运路线，等我确认再动。” | 目标位置、绕柱路线和待确认的动作。你可以逐段批准或驳回。 | [协作模式](实验操作手册.md) |
| “方块滑了，找出原因再抓一次。” | 双指接触力、滑移量和重新计算的夹紧量。 | [自动修订](实验操作手册.md#modes) |
| “搬到一半有障碍物移入，先停稳再绕开。” | 机械臂保持夹持，从实测停点重算剩余路线。 | [动态搬运](运行指南.md#loaded) |
| “比较几条倒茶路线，再重跑表现最好的一条。” | 每轮的模型、预测、录像、评分和一次独立复验。 | [实验对照](实验操作手册.md#modes) |

<a id="start"></a>

## 快速开始

**先在本机试用 CLI。** 在已安装 Git 的 Windows x64 电脑上，打开 PowerShell 运行以下命令。用 Python 3.11 或更高版本引导，下面以 `py -3.13` 为例。这一步下载锁定的本机依赖，列出可用实验，无需连接仿真机。

```powershell
git clone https://github.com/Digital-IADLL/isaac-sim-cli.git
Set-Location -LiteralPath .\isaac-sim-cli
py -3.13 -I -B -X utf8 .\scripts\prepare.py runtime solver video
if ($LASTEXITCODE -ne 0) { throw '本机依赖未准备完成' }
.\simctl.cmd --version
.\simctl.cmd experiment list
```

正常情况下会显示 `0.8.4` 和 `transfer`、`relay`、`pour` 三种任务。没有 Python 启动器时，使用[便携安装步骤](运行指南.md#portable-bootstrap)。

**再连接仿真机。** 在 Windows OpenSSH 中配置非交互密钥登录，核对主机密钥。将 `isaac-lan` 替换为你已配置的 SSH 别名。后续步骤在同一个 PowerShell 窗口中运行。

```powershell
$env:SIMCTL_TARGET = 'isaac-lan'
```

<details>
<summary><strong>首次在 Windows 仿真机上部署</strong></summary>

使用已安装 Isaac Sim Full 的 Windows 11 x64 专用仿真机，GPU 要支持粒子仿真。默认安装目录为 `C:\isaacsim`。SSH 账号需能管理 `C:\SimCtl`。先通过可信渠道核实远端计算机名，再执行只读兼容性检查。

```powershell
$python = '.\.runtime\python\python.exe'
$expected = Read-Host '输入已核实的仿真机计算机名'
if ([string]::IsNullOrWhiteSpace($expected)) { throw '请先确认远端计算机名' }
& $python -I -B -X utf8 .\scripts\deploy.py --target $env:SIMCTL_TARGET --expected-host $expected --check
if ($LASTEXITCODE -ne 0) { throw '请核对目标、安装路径和 Isaac Sim 构建号' }
```

预检通过后，下面的命令会部署配套服务和扩展，并准备 Panda 资产。使用桌面模式时，请先用 SSH 的同一账号登录远端 Windows 图形桌面。

```powershell
& $python -I -B -X utf8 .\scripts\deploy.py --target $env:SIMCTL_TARGET --expected-host $expected --franka
if ($LASTEXITCODE -ne 0) { throw '部署失败' }
.\simctl.cmd service start
```

其他安装路径或没有桌面的服务器，参见[部署与迁移说明](迁移说明.md)和[无窗口运行](实验操作手册.md#headless)。

</details>

如果服务已运行，可以跳过部署，直接执行以下只读检查。

```powershell
.\simctl.cmd doctor --json
.\simctl.cmd status --json
```

<a id="agent"></a>

## 接入你自己的智能体

让能运行命令行的智能体阅读[调用指南](智能体使用指南.md)，先让它只观察。SimCtl 提供命令、状态、图像和动作回执，聊天模型由你选择。

> “先告诉我当前场景、机械臂状态和控制权归属。如果有可用视口，给我看画面。先别移动，也别复位。”

<a id="demo"></a>

## 复现倒茶演示

<details>
<summary><strong>录制最多两轮倒茶并复核结果</strong></summary>

请使用视口可用、空闲且可独占的仿真机。下列命令会驱动仿真机械臂，并允许**在两轮之间复位一次**。有人正在操作时请保留现场。重复启动同一场景时，原来的终态可能仍然保留。

```powershell
.\simctl.cmd session start --scene pour --wait 300
if ($LASTEXITCODE -ne 0) { throw '无法启动倒茶场景' }
$s = (.\simctl.cmd --json status | ConvertFrom-Json).result
if ($s.state -ne 'ready' -or $s.scene -ne 'pour' -or !$s.instance_id -or
    $s.view.timeline -ne 'paused' -or $s.view.physics_step -ne 120 -or !$s.view.scene_valid -or
    $s.pending -or $s.study -or $s.streams -or $s.view.manual -or $s.view.preview_id) {
    throw '请核对倒茶场景，须从暂停初态开始'
}
$d = ".out\pour-$(Get-Date -Format yyyyMMdd-HHmmss)"
.\simctl.cmd experiment run pour --if-instance $s.instance_id --mode auto --probe --goal 0.55 --trials 2 --allow-reset --video --dir $d
if (Test-Path -LiteralPath (Join-Path $d 'SHA256SUMS')) {
    .\simctl.cmd experiment verify --dir $d
}
```

`--probe` 从 60° 开始。首轮未达到 55% 时，SimCtl 根据壶内余量和洒出量调整下一次尝试。在 `$d` 查看本次实验记录。复核通过表示记录完整且一致，是否达到目标需要另看实测分数。详见[实验操作手册](实验操作手册.md#modes)。

</details>

<a id="modules"></a>

## 一个仓库，两端协作

| 组件 | 职责 |
| --- | --- |
| [本机 CLI](simctl/) · [入口](simctl.cmd) | 通过 SSH 发送命令，返回 JSON、截图和实时视口画面。 |
| [远端服务](simhost/) · [Isaac Sim 扩展](robotsimulation.simctl/) | 维持仿真会话，在物理步内执行和监测动作，提供暂停与人工接管。 |
| [几何](geometry/) · [规划](planning/) · [求解](solvers/) | 把结构化模型交给 HiGHS 或 OSQP，规划关节、末端和夹爪动作。 |
| [实验](experiments/) · [独立验收](validation/) | 记录提案和实测数据，分别复核模型、求解结果和物理动作。 |

[九个操作示例](运行指南.md) · [夹持模型](experiments/夹持样例.json) · [倒茶模型](experiments/倒茶样例.json) · [无窗口运行](实验操作手册.md#headless) · [架构与版本适配](技术方案.md#versions)

## 版本与许可

**SimCtl 0.8.4** 已在两台有线直连的 Windows 电脑上验证，仿真端使用 Isaac Sim Full `6.3.0-rc.22+release.62219.24a273b0.gl`。目前支持预设的方块、Franka Panda 和茶壶工作台。异地链路、其他构建和真实机械臂尚未验证。

SimCtl 自有代码采用 [MIT 许可证](LICENSE)。本项目独立开发，仓库不包含 NVIDIA Isaac Sim、Omniverse Kit SDK、机器人资产或第三方运行时。Isaac Sim 官方仓库源码采用 Apache-2.0，Kit 和资产另有许可，详见 [NVIDIA 许可说明](https://docs.isaacsim.omniverse.nvidia.com/6.3.0/common/licenses-isaac-sim.html)。
