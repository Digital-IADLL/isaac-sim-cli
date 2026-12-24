"""受管窗口内的实时状态与人工接管入口。标签用 ASCII，兼容 Kit 默认字体。"""

import math
import time

import omni.ui as ui


class Panel:
    def __init__(self, callback):
        self.window = ui.Window("SimCtl", width=367, height=384)
        self.window.deferred_dock_in("Property", ui.DockPolicy.CURRENT_WINDOW_IS_ACTIVE)
        with self.window.frame:
            with ui.VStack(spacing=7, height=0):
                self.activity = ui.Label(' Remote test workspace', height=16, style={'color': 0xFFB7AC9D})
                self.title = ui.Label(" SIMCTL    /    DROP LAB", height=26, style={"color": 0xFFFFCB62, "font_size": 19})
                self.state = ui.Label("", height=22)
                self.clock = ui.Label("", height=22)
                self.motion = ui.Label("", height=22)
                self.task = ui.Label("", height=22)
                self.banner = ui.Label("", height=22, style={"color": 0xFF9DE5B0})
                self.run = ui.Label("", height=18, style={"color": 0xFFFFCB62})
                self.ranking = ui.Label("", height=18)
                self.stream = ui.Label("", height=22)
                self.compute = ui.Label("", height=22)
                with ui.HStack(height=30, spacing=5):
                    ui.Button("Pause", clicked_fn=lambda: callback("pause"))
                    ui.Button("Take over", clicked_fn=lambda: callback("manual"))
                    ui.Button("Hand back", clicked_fn=lambda: callback("return"))
                ui.Label(" Hand back requires a new control claim.", height=20)

    def show(self, view, online, action, fps, policy):
        mode = "MANUAL" if view["manual"] else "REMOTE" if online else "OFFLINE"
        if mode == "REMOTE" and time.monotonic() >= policy.get("until", 0):
            mode = "NO OWNER"
        self.state.text = f" {mode}    {view['timeline'].upper()}     Epoch {view['epoch']}"
        self.clock.text = f" Step {view['physics_step']}    |    t = {view['sim_time_s']:.4f} s"
        if "robot" in view:
            arm = view["robot"]
            self.title.text = " SIMCTL    /    FRANKA PANDA"
            degrees = " ".join(f"{math.degrees(q):+.0f}" for q in arm["q_rad"])
            self.motion.text = " J1-7 (deg)    " + degrees
        elif "z_m" in view:
            self.motion.text = f" z = {view['z_m']:.4f} m      vz = {view['vz_m_s']:.3f} m/s"
        else:
            self.motion.text = " Robot state unavailable"
        self.task.text = f" Action    {action}"
        progress = view.get("progress")
        if not view.get("scene_valid"):
            message = "Scene changed  /  check before moving"
        elif progress:
            count = progress.get("stable")
            stage = "Holding" if (view.get("tracking") or {}).get("braking") else "Steps"
            message = f"{stage}  {progress['steps']} / {progress['limit']}"
            if count is not None:
                message += f"      Stable  {count} / 10"
        elif view.get("preview_id"):
            goal = view.get("preview_goal_rad")
            suffix = "  /  7 joints" if isinstance(goal, list) else f"  /  {goal:+.3f} rad" if goal is not None else ""
            if view.get("preview_task") in {"pose", "grip", "pick", "tea"}:
                suffix = "  /  " + view["preview_task"].upper()
                if (view.get("tracking") or {}).get("fault") == "LOAD_INTERRUPTED":
                    suffix = "  /  LOADED REROUTE"
            message = "Confirm  " + view["preview_id"][:10] + suffix
        elif (view.get("tracking") or {}).get("fault") and not view["manual"]:
            message = "Paused  /  " + view["tracking"]["fault"]
        elif (view.get("tracking") or {}).get("stopped") and not view["manual"]:
            message = "Path blocked  /  check stop report"
        else:
            message = "Waiting for next command"
        metrics = view.get("tracking")
        if metrics and metrics.get("phase") and view["scene_valid"] and not view["manual"]:
            phase = metrics["phase"].upper()
            self.task.text = f" {phase}     Hand error {metrics['hand_error_m']*1000:.1f} mm"
            self.activity.text = f" Width {sum(view['robot']['finger_positions_m'])*1000:.1f} mm"
            if "payload" in view:
                z = view["payload"]["position_m"][2]
                self.activity.text += f"    |    Block z {z*1000:.1f} mm"
                if "post_steps" in metrics:
                    self.activity.text = (f" Post gap {1000*metrics['arm_post_gap_m']:.1f} mm"
                                          f"    |    Moved {metrics['post_steps']} steps")
                if metrics.get("slip_m") is not None:
                    self.task.text = f" {phase}     Slip {metrics['slip_m']*1000:.2f} mm    /    Limit 8 mm"
                if metrics.get("kind") == "tea":
                    category = "PBD" if view["scene"] == "pour" else "DRY"
                    self.task.text = f" {category}  {metrics['route'].upper()}   /   {phase}   /   Tilt {metrics['tilt_deg']:.1f} deg"
                    self.activity.text = (f" Spout {metrics['spout_error_m']*1000:.1f} mm to aim"
                                          f"    |    Pot gap {1000*metrics['pot_gap_m']:.1f} mm")
        elif metrics and view["scene_valid"] and not view["manual"]:
            mode = "Feedforward" if metrics["compensated"] else "Baseline"
            axis = metrics.get("joint", 1)
            gap = f"   Gap {1000*metrics['gap_m']:.0f} mm" if "gap_m" in metrics else ""
            self.activity.text = f" {mode}   Peak J{axis} {math.degrees(metrics['peak_rad']):.3f} deg{gap}"
        elif view["scene"] in {"franka", "pick", "tea", "pour"}:
            self.activity.text = " Orange   plan    |    Blue   actual    |    XY on bench"
        if view.get("liquid") and not view["manual"]:
            water = view["liquid"]
            self.activity.text = (f" Cup {water['cup']} / {water['count']}   |   Live {water['cup']/water['count']:.1%}"
                                  if water.get("ready") else " Liquid measurements not ready")
        self.banner.text = " " + message
        # Kit 默认字体使用短英文。阶段、预算、模型修订与实测得分都来自服务的同一运行号。
        trial = policy.get("study")
        self.run.text = self.ranking.text = ""
        if trial:
            self.run.text = (f" {trial['task'].upper()}  {trial['mode'].upper()}  "
                             f"{trial['attempt']}/{trial['trials']}  {trial['phase'].upper()}  {trial['seconds_left']:.0f}s")
            order = trial["ranking"]
            best = f"Best #{order[0]}  {trial['scores'][order[0]-1]:.4f}" if order else "No feasible trial yet"
            details = trial["parameters"] or {}
            param = (str(details["tilt_deg"])+" deg" if "tilt_deg" in details else
                     f"{details['compression']*1000:.0f} mm" if "compression" in details else "")
            self.ranking.text = f" {trial['change'] or 'initial'}  {param}  |  {best}"
            if trial["reason"]:
                self.ranking.text = " " + trial["reason"]
        elif policy.get("last_study") and not view["manual"]:
            previous = policy["last_study"]
            score = previous.get("score")
            value = "-" if score is None else (f"{score:.2%}" if previous["task"] == "pour" else f"{1000*score:.2f} mm")
            self.run.text = f" LAST  {previous['task'].upper()}    {previous['verdict'].upper()}    {previous['reason']}"
            self.ranking.text = f" Trials {previous['completed']}   |   Best #{previous['best_attempt'] or '-'}   {value}"
        job = policy.get("solver") or {}
        self.compute.text = " " + job.get("engine", "Solver") + "   " + job.get("state", "idle") + "    " + str(job.get("verified") or "")
        if view.get("contacts"):
            report = view["contacts"]
            monitor = str(report["forbidden_count"]) if report["calibrated"] else "offline"
            self.compute.text += "    |    Forbidden  " + monitor
            if (metrics or {}).get("support") and not view["manual"]:
                links = metrics["support"]
                active = " + ".join(name for name, key in (("L", "left"), ("R", "right"), ("Table", "bench"))
                                    if links[key])
                self.compute.text = " Contact  " + (active or "none") + "    |    Forbidden  " + monitor
        self.stream.text = f" Viewport    {fps} fps requested" if fps else " Viewport    no subscribers"

    def close(self):
        self.window.destroy()
