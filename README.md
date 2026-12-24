<h1 align="center">SimCtl</h1>

<p align="center"><strong>English</strong> · <a href="README.zh-CN.md">简体中文</a></p>

<p align="center"><strong>Watch an AI agent plan, test, and refine robot motion in NVIDIA Isaac Sim.</strong></p>

<p align="center">
  <a href="#start">Quick start</a> ·
  <a href="#demo">Run the demo</a> ·
  <a href="#agent">Connect an agent</a> ·
  <a href="#modules">Architecture</a> ·
  <a href="LICENSE">MIT</a>
</p>

> “Get at least 55% of the water into the cup. Start at 60°. If you fall short, check how much is left in the pot and try once more.”

[![A Franka Panda pours water twice in Isaac Sim. The first pour at 60° leaves 32.27% in the cup. The second at 74° leaves 64.42%.](media/pour-preview-en.gif)](https://raw.githubusercontent.com/Digital-IADLL/isaac-sim-cli/main/media/pour-comparison-en.mp4)

<p align="center"><a href="https://raw.githubusercontent.com/Digital-IADLL/isaac-sim-cli/main/media/pour-comparison-en.mp4"><strong>↓ Download the 34-second comparison (MP4 · 5.3 MB)</strong></a> · <a href="模型接口.md">Model and measurements (中文)</a></p>

**The second pour put almost twice as much water in the cup.** The first attempt left 2,332 of the 3,443 simulated water particles in the teapot. SimCtl used that measurement to update its model, then solved for a new tilt angle with OSQP. The arm followed the same route around the post, this time tipping the pot to a target of 74°.

| Trial | Target tilt | Particles in cup | Spilled | Water retained in cup |
| --- | ---: | ---: | ---: | ---: |
| First pour | 60° | 1,111 | 0 | 32.27% |
| After feedback | 74° | 2,218 | 4 | **64.42%** |

The preview shows two recorded Isaac Sim runs, sped up and aligned by motion phase. The score is the lowest fraction of particles in the cup across three samples after the robot puts the pot back. These counts describe this scene only and do not convert directly to milliliters.

## What can your agent do?

SimCtl connects a local command-line agent to a remote Isaac Sim session over SSH. Watch the planned path and actual motion in the simulator, then pause or take control whenever you need to. Only the remote machine needs Isaac Sim.

| Ask your agent | What you can observe | Guide in Chinese |
| --- | --- | --- |
| “Show me the route and wait for approval.” | Inspect the destination and path around the post. Approve or reject each step. | [Step-by-step control](实验操作手册.md) |
| “The block slipped. Find out why and try again.” | Compare finger contact forces, measured slip, and the revised grip setting. | [Automatic retry](实验操作手册.md#modes) |
| “If the post moves into the path, stop and go around it.” | Watch the arm hold the block and replan from its measured stopping position. | [Dynamic obstacles](运行指南.md#loaded) |
| “Compare pouring routes and repeat the best one.” | Review each model, prediction, recording, and score alongside a separate confirmation run. | [Experiments](实验操作手册.md#modes) |

<a id="start"></a>

## Quick start

**Try the CLI locally.** Open PowerShell on Windows x64 with Git and Python 3.11 or later. This example uses the Python 3.13 launcher. It downloads the pinned dependencies and lists the available experiments without connecting to a simulator.

```powershell
git clone https://github.com/Digital-IADLL/isaac-sim-cli.git
Set-Location -LiteralPath .\isaac-sim-cli
py -3.13 -I -B -X utf8 .\scripts\prepare.py runtime solver video
if ($LASTEXITCODE -ne 0) { throw 'Could not prepare the local dependencies.' }
.\simctl.cmd --version
.\simctl.cmd experiment list
```

You should see `0.8.4` and three tasks — `transfer`, `relay`, and `pour`. If you don't have the Python launcher, see the [portable setup instructions (中文)](运行指南.md#portable-bootstrap).

**Connect the simulator.** Configure Windows OpenSSH for non-interactive key authentication, verify the host key, and replace `isaac-lan` with your SSH alias. Keep the same PowerShell session open for the next steps.

```powershell
$env:SIMCTL_TARGET = 'isaac-lan'
```

<details>
<summary><strong>First-time deployment on a Windows simulation host</strong></summary>

Use a dedicated Windows 11 x64 host with Isaac Sim Full installed and a GPU that supports particle simulation. The default installation path is `C:\isaacsim`. Your SSH account needs permission to manage `C:\SimCtl`. Confirm the remote computer name independently, then run the read-only compatibility check.

```powershell
$python = '.\.runtime\python\python.exe'
$expected = Read-Host 'Enter the verified computer name of the simulation host'
if ([string]::IsNullOrWhiteSpace($expected)) { throw 'A verified host name is required.' }
& $python -I -B -X utf8 .\scripts\deploy.py --target $env:SIMCTL_TARGET --expected-host $expected --check
if ($LASTEXITCODE -ne 0) { throw 'Check the host, installation path, and Isaac Sim build.' }
```

Only proceed after the check succeeds. The next step installs the matching service and extension and prepares the Panda assets. For desktop mode, sign in to the remote Windows desktop with the same account you use for SSH.

```powershell
& $python -I -B -X utf8 .\scripts\deploy.py --target $env:SIMCTL_TARGET --expected-host $expected --franka
if ($LASTEXITCODE -ne 0) { throw 'Deployment failed.' }
.\simctl.cmd service start
```

For other installation paths or a host without a desktop, see the [deployment guide (中文)](迁移说明.md) and [headless setup (中文)](实验操作手册.md#headless).

</details>

If the service is already running, go straight to these read-only checks.

```powershell
.\simctl.cmd doctor --json
.\simctl.cmd status --json
```

<a id="agent"></a>

## Connect an agent

Use any AI agent that can run shell commands. SimCtl provides JSON responses, screenshots, a live viewport stream, and a record of each action. You choose the language model. Give it the [agent guide (中文)](智能体使用指南.md) and start with an observation request.

> “Tell me which scene is open, what the arm is doing, and who has control. Show me the viewport if available. Don't move anything or reset the scene.”

<a id="demo"></a>

## Run the pouring demo

<details>
<summary><strong>Record up to two attempts and verify the result</strong></summary>

Use a dedicated, idle simulation host with a working viewport. This example moves the simulated arm and allows **one reset between trials**. If someone else is working in the simulator, keep the session intact. Starting an existing scene can resume its previous state.

```powershell
.\simctl.cmd session start --scene pour --wait 300
if ($LASTEXITCODE -ne 0) { throw 'Could not start the pouring scene.' }
$s = (.\simctl.cmd --json status | ConvertFrom-Json).result
if ($s.state -ne 'ready' -or $s.scene -ne 'pour' -or !$s.instance_id -or
    $s.view.timeline -ne 'paused' -or $s.view.physics_step -ne 120 -or !$s.view.scene_valid -or
    $s.pending -or $s.study -or $s.streams -or $s.view.manual -or $s.view.preview_id) {
    throw 'Inspect the session. The pouring scene must be at its paused starting state.'
}
$d = ".out\pour-$(Get-Date -Format yyyyMMdd-HHmmss)"
.\simctl.cmd experiment run pour --if-instance $s.instance_id --mode auto --probe --goal 0.55 --trials 2 --allow-reset --video --dir $d
if (Test-Path -LiteralPath (Join-Path $d 'SHA256SUMS')) {
    .\simctl.cmd experiment verify --dir $d
}
```

`--probe` starts at 60°. If the first pour misses the goal, SimCtl uses the measured residual water and spillage to revise the next attempt. Inspect the saved run in `$d`. Verification checks the evidence independently of whether the experiment reached 55%. See the [experiment guide (中文)](实验操作手册.md#modes) for the full workflow.

</details>

<a id="modules"></a>

## One repository, two machines

| Component | Role |
| --- | --- |
| [Local CLI](simctl/) · [Launcher](simctl.cmd) | Sends commands over SSH and returns JSON, screenshots, and live video. |
| [Remote service](simhost/) · [Isaac Sim extension](robotsimulation.simctl/) | Maintains the session, monitors motion at each physics step, and handles pause and manual takeover. |
| [Geometry](geometry/) · [Planning](planning/) · [Solvers](solvers/) | Plans joint, end-effector, and gripper motion using structured models and HiGHS or OSQP. |
| [Experiments](experiments/) · [Validation](validation/) | Records proposals and measurements, then checks the model, numerical solution, and simulated motion separately. |

Explore the [grip model](experiments/夹持样例.json) and [pouring model](experiments/倒茶样例.json). The [nine worked examples](运行指南.md), [model reference](模型接口.md), and [architecture and version support](技术方案.md#versions) are in Chinese.

## Compatibility and license

We tested **SimCtl 0.8.4** on two Windows machines connected by Ethernet, with Isaac Sim Full `6.3.0-rc.22+release.62219.24a273b0.gl` on the simulation host. This release supports predefined scenes with blocks, a Franka Panda arm, and a teapot. Off-site connections, other Isaac Sim builds, and physical robots remain untested.

SimCtl is an independent project released under the [MIT License](LICENSE). This repository excludes NVIDIA Isaac Sim, the Omniverse Kit SDK, robot assets, and third-party runtimes. NVIDIA publishes the Isaac Sim source under Apache-2.0. Kit and assets have [separate license terms](https://docs.isaacsim.omniverse.nvidia.com/6.3.0/common/licenses-isaac-sim.html).
