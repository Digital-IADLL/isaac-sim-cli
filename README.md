<h1 align="center">SimCtl</h1>

<p align="center"><strong>让 AI 智能体操控 NVIDIA Isaac Sim，看它如何根据仿真结果改进下一次动作。</strong></p>

<p align="center">
  <a href="#start">快速开始</a> ·
  <a href="实验操作手册.md">复现演示</a> ·
  <a href="智能体使用指南.md">接入智能体</a> ·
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

**先在本机试用 CLI。** 在 Windows x64 的 PowerShell 中运行以下命令。用 Python 3.11 或更高版本引导，下面以 `py -3.13` 为例。这一步下载锁定的本机依赖，列出可用实验，无需连接仿真机。

```powershell
git clone https://github.com/Digital-IADLL/isaac-sim-cli.git
Set-Location -LiteralPath .\isaac-sim-cli
py -3.13 -I -B -X utf8 .\scripts\prepare.py runtime solver video
if ($LASTEXITCODE -ne 0) { throw '本机依赖未准备完成' }
.\simctl.cmd --version
.\simctl.cmd experiment list
```

没有 Python 启动器时，使用[便携安装步骤](运行指南.md#portable-bootstrap)。

**再连接仿真机。** 在已安装 Isaac Sim 的 Windows 主机上，按[部署与迁移说明](迁移说明.md)核对 SSH 身份和构建号，部署同一版本的服务及扩展。已有服务时，先只读检查现场。把 `isaac-lan` 换成你配置的 SSH 别名。

```powershell
$env:SIMCTL_TARGET = 'isaac-lan'
.\simctl.cmd doctor --json
.\simctl.cmd status --json
```

**接入你自己的智能体。** 让能运行命令行的智能体阅读[调用指南](智能体使用指南.md)，先让它只观察。SimCtl 提供命令、状态、图像和动作回执，聊天模型由你选择。

> “先告诉我当前场景、机械臂状态和控制权归属。如果有可用视口，给我看画面。先别移动，也别复位。”

准备好后，按[实验操作手册](实验操作手册.md)运行第一个任务。要复现开头的倒茶过程，选择 `pour` 工作台和两轮自动模式，使用 `--probe --goal 0.55 --trials 2`。复位与执行条件见[完整命令](实验操作手册.md#modes)。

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
