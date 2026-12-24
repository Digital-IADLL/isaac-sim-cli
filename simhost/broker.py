"""单实例调度。物理与渲染调用都留在 Kit 主循环，服务只传递经过校验的操作。"""

from collections import deque
import logging
import secrets
import threading
import time

from experiments import WORKFLOW_ID
from simctl import __version__
from simctl.protocol import ARM_WRITES, BRIDGE, MODELS, PLANNERS, STARTS, STUDIES, TASKS, Fault, TRACKED, WRITES, success
from . import compute
from .instance import Instance, diagnostics, host_mode, require_build
from .ipc import STATE
from .journal import Journal
from .live import read_frame
from .studies import Study


LEASE_SECONDS = 600
QUEUE_LIMIT = 16


class Ownership:
    """代次随每次授权或撤销变化，已经出队的旧动作也必须核对代次。"""

    def __init__(self):
        self.owner = None
        self.generation = secrets.randbits(48)
        self.until = 0.0

    def revoke(self):
        self.owner = None
        self.generation += 1
        self.until = 0.0

    def expire(self, now):
        if self.owner and now >= self.until:
            self.revoke()

    def acquire(self, client, now):
        self.expire(now)
        if self.owner and self.owner != client:
            raise Fault("CONTROL_TAKEN", "已有其他控制者，可以继续观察")
        if not self.owner:
            self.generation += 1
        self.owner = client
        self.until = now + LEASE_SECONDS

    def require(self, client, now):
        self.expire(now)
        if not self.owner or self.owner != client:
            raise Fault("LEASE_REQUIRED", "没有当前控制权，请使用 control claim 或等待原控制者交还")

    def details(self, client, now):
        self.expire(now)
        return {"mine": self.owner == client, "held": bool(self.owner), "lease": self.generation,
                "seconds_left": round(max(0, self.until - now), 1)}


def compare_guard(expected, actual):
    for key, value in expected.items():
        if value != actual.get(key):
            raise Fault("STALE_STATE", "实例、场景或授权已改变，需重新观测",
                        field=key, expected=value, actual=actual.get(key))


class Broker:
    def __init__(self, journal=None, instance=None):
        self.cv = threading.Condition()
        self.db = journal or Journal(STATE / "requests.sqlite3")
        self.instance = instance if journal is not None else Instance.recover()
        self.lease = Ownership()
        self.queued = deque()
        self.pending = {}
        self.subscribers = {}
        self.stopping = threading.Event()
        self.computing = set()
        self.solver_state = self.study = self.last_study = None

    def _summary(self, client):
        inst, now = self.instance, time.monotonic()
        state = inst.status(now) if inst else "idle"
        data = {"version": __version__, "workflow_sha256": WORKFLOW_ID,
                "state": state, "service": "online", "host_mode": host_mode(), "control": self.lease.details(client, now),
                "streams": len(self.subscribers), "pending": len(self.pending) + len(self.computing),
                "solver": self.solver_state, "study": self.study.summary() if self.study else None,
                "last_study": self.last_study}
        if inst:
            data.update(display=inst.info.get("display", "desktop"), scene=inst.info.get("scene", "drop"), instance_id=inst.id, session_id=inst.info["session_id"], pid=inst.pid,
                        release=inst.info["release"], bridge_age_s=round(now - inst.beat, 3) if inst.beat else None)
            if state in {"ready", "loading", "error"} and inst.view:
                data["view"] = inst.view
            elif inst.view:
                # 离线实例的旧读数单列，避免智能体把上次暂停误认为在线观测。
                data["last_view"] = inst.view
        return data

    def _guard(self):
        inst = self.instance
        return {"instance_id": inst.id, "lease": self.lease.generation,
                "study_id": self.study.run_id if self.study else None,
                "epoch": inst.view.get("epoch"), "revision": inst.view.get("revision"),
                "physics_step": inst.view.get("physics_step")}

    def ready(self, req):
        inst = self.instance
        now = time.monotonic()
        self.lease.expire(now)
        if not inst or inst.status(now) != "ready":
            raise Fault("NOT_READY", "扩展或场景尚未就绪，请查询 status",
                        state=inst.status(now) if inst else "idle")
        compare_guard(req["guard"], self._guard())
        return inst

    def _record_study(self):
        study = self.study
        if not study:
            return
        study.recent = time.time_ns()
        h = study.summary()
        self.db.record("experiment", h["phase"], instance_id=self.instance.id,
                       **{k: h[k] for k in ("id", "task", "attempt", "mode", "plan_id", "change", "model_id", "reason")})

    def _end_study(self, reason=None):
        study = self.study
        report = study.close(reason)
        self.last_study = {k: report[k] for k in ("run_id", "task", "mode", "reason", "verdict", "best_attempt")}
        best = report["best_attempt"]
        self.last_study.update(score=report["trials"][best-1]["score"] if best else None,
                               completed=len(report["trials"]), instance=self.instance.id)
        self.db.record("experiment", "ended", instance_id=self.instance.id, **self.last_study)
        self.study = None
        self.lease.revoke()
        return report

    def _experiment(self, req, inst, now):
        op, args, rid = req["op"], req["args"], req["request_id"]
        if op != "experiment.cancel" and (self.pending or self.computing or inst.view.get("timeline") != "paused"):
            raise Fault("BUSY", "请先等待远端停止运动并完成独立验收")
        payload = {}
        if op == "experiment.open":
            if self.study:
                raise Fault("STUDY_BUSY", "这个实例正在进行其他实验")
            self.study = Study(req, inst.view, now)
            payload.update(policy=self.study.policy, anchor=inst.view)
        else:
            job = self.study
            if not job or job.client != req["client_id"]:
                raise Fault("STUDY_UNKNOWN", "原实验不存在或没有所有权")
            job.check_time(now)
            if args.get("reason") == "rejected" and (job.phase != "review" or
                    job.plan_id != args.get("plan_id") or job.plan_id != inst.view.get("preview_id")):
                raise Fault("PLAN_INVALID", "计划变化，未驳回其他动作")
            if op in ("experiment.end", "experiment.cancel"):
                # 撤销代次后，仍在 Kit 主线程排队或运行的动作不能继续。停机必须另读时间线确认。
                return success(rid, report=self._end_study(args.get("reason")))
            if job.stop:
                raise Fault(job.stop, "本实验已停止")
            if op == "experiment.next":
                payload = job.next(inst.view, now)
            elif op == "experiment.bind":
                payload = job.bind(args["model_id"], self.db, inst.view, req["guard"])
        self._record_study()
        return success(rid, study=self.study.summary(), **payload)

    def _study_access(self, req, inst):
        if not self.study or req["op"] not in WRITES or req["op"] in STUDIES:
            return
        if req["op"] == "sim.pause":
            return
        if req["guard"].get("study_id") != self.study.run_id or req["client_id"] != self.study.client:
            raise Fault("STUDY_BUSY", "本实例正在实验中。可随时暂停，其他操作必须使用本次实验授权")
        required = {"lease", "instance_id", "epoch", "revision"}
        if req["op"] != "obstacle.slide":
            required.add("physics_step")
        if not required.issubset(req["guard"]):
            raise Fault("BAD_GUARD", "实验动作缺少控制代次或实测起点")
        self.study.check_time(time.monotonic())
        self.study.authorize(req, inst.view)

    def _issue(self, req, trajectory=None):
        """固定批准时的起点和租约，只在目标实例消费一次。调用方已持有控制锁。"""
        op, rid, client = req["op"], req["request_id"], req["client_id"]
        now = time.monotonic()
        if op in STARTS:
            scene = STARTS[op]
            display = req["args"].get("display", "desktop")
            if self.instance and self.instance.is_alive():
                if self.instance.info.get("scene", "drop") != scene:
                    raise Fault("SCENE_BUSY", "另一个受管场景正在使用，请先显式关闭它", current=self.instance.id)
                if self.instance.info.get("display", "desktop") != display:
                    raise Fault("DISPLAY_BUSY", "已有实例的显示方式不同，不会复用或替换", current=self.instance.id)
                return success(rid, reused=True, **self._summary(client))
            self.invalidate("RESULT_UNKNOWN", "原实例已退出，未确认的动作不会重放")
            self.instance = Instance.start(scene, display)
            self.last_study = None
            self.lease.acquire(client, now)
            return success(rid, reused=False, **self._summary(client))

        inst = self.ready(req)
        scene = inst.info.get("scene", "drop")
        if op == "screenshot.window" and inst.info.get("display", "desktop") != "desktop":
            raise Fault("NO_WINDOW", "无窗口实例不提供 Kit 窗口截图")
        if op in {"screenshot", "screenshot.window"} and inst.view.get("viewport") is False:
            raise Fault("NO_VIEWPORT", "当前实例仅提供结构化状态")
        if op in ARM_WRITES and scene == "drop":
            raise Fault("WRONG_SCENE", "请先启动独立的 Franka 场景")
        if scene in {"tea", "pour"} and ((op in ARM_WRITES and op not in {"robot."+scene, "robot.confirm"})
                               or op in {"sim.play", "sim.step"}):
            raise Fault("WRONG_SCENE", "茶具工作台仅接受确认后的茶具任务，禁止随意放柱、步进和夹爪动作")
        if scene == "pick" and ((op in ARM_WRITES and op not in {"robot.pick", "robot.grip", "robot.regrasp",
                                                              "robot.reroute", "robot.confirm", "obstacle.slide",
                                                              "obstacle.place", "obstacle.park"})
                                or op in {"sim.play", "sim.step"}):
            raise Fault("WRONG_SCENE", "抓取工作台只按已确认的抓放或夹爪任务推进，未完成时先观察和复位")
        if op in {"demo.move", "demo.preview", "demo.confirm", "sim.run"} and scene != "drop":
            raise Fault("WRONG_SCENE", "请在方块场景使用落稳演示")
        if op == "control.claim":
            require_build(inst.view.get("build"))
            if inst.view.get("manual"):
                raise Fault("MANUAL", "远端已接管，需在面板交还")
            self.lease.acquire(client, now)
            return success(rid, **self._summary(client))

        if op in WRITES:
            require_build(inst.view.get("build"))
            self.lease.require(client, now)
            self._study_access(req, inst)
            if op == "control.release":
                if self.pending or inst.view.get("timeline") == "playing":
                    raise Fault("BUSY", "请先暂停并等待在途动作完成")
                self.lease.revoke()
                return success(rid, **self._summary(client))
            if inst.view.get("manual"):
                raise Fault("MANUAL", "用户已接管")
            self.lease.acquire(client, now)
            if op in STUDIES:
                return self._experiment(req, inst, now)
        if op not in BRIDGE:
            raise Fault("UNKNOWN_OP", "不支持的仿真操作")
        if (len(self.pending) >= QUEUE_LIMIT and op != "sim.pause") or len(self.pending) >= QUEUE_LIMIT + 1:
            raise Fault("BUSY", "当前请求过多，请稍候")
        if op == "session.close" and (self.pending or self.subscribers):
            raise Fault("BUSY", "请先结束视频订阅并等待在途请求完成")
        if op == "session.close" and self.computing:
            raise Fault("BUSY", "关闭前请先完成或暂停在途操作")
        if op == "sim.pause":
            if self.study:
                self.study.fail("PAUSED")
                self._record_study()
            # 暂停优先，排队中的运动请求也不能在暂停之后重新启动。
            for item in tuple(self.queued):
                if item["op"] in {"sim.play", "sim.run", "sim.step", "demo.confirm", "robot.confirm"}:
                    self.queued.remove(item)
                    self.finish(Fault("CANCELLED", "已被暂停指令撤销").result(item["id"]))
        guard = self._guard()
        # 只有明确要求起始步的调用才绑定物理步。播放中暂停必须能赶上已经移动的场景。
        if "physics_step" not in req["guard"]:
            guard.pop("physics_step")
        item = {"op": op, "args": req["args"], "id": rid, "guard": guard,
                "expires": now + 10}
        if op in PLANNERS:
            if trajectory is None:
                raise Fault("UNVERIFIED_PLAN", "没有经校验的候选轨迹")
            item["trajectory"] = trajectory
        if self.study and op in WRITES and op != "sim.pause":
            self.study.submitted(req, trajectory)
            item["study_deadline"] = self.study.limit
            item["study_id"] = self.study.run_id
            self._record_study()
        # 接续验收结束时仍按本次执行的控制方找回原记录，不跟随此后可能变化的租约。
        # 茶具往返的预算还包括独立验收。含水实例每个控制周期要推进四个物理步。
        timeout = {"tea": 245, "pour": 545}.get(scene, 100) if op == "robot.confirm" else 100
        self.pending[rid] = (op, now + timeout, client)
        if op == "sim.pause":
            self.queued.appendleft(item)
        else:
            self.queued.append(item)
        return None

    def finish(self, ans):
        rid = ans["request_id"]
        if rid in self.pending:
            op, _, owner = self.pending.pop(rid)
            if self.study and op in WRITES and owner == self.study.client:
                try:
                    self.study.check_time(time.monotonic())
                    self.study.receive(op, ans)
                except Exception as exc:
                    logging.exception("experiment assessment")
                    self.study.fail(getattr(exc, "code", "STUDY_UNVERIFIED"))
                self._record_study()
            self.db.finish(ans)
            self.cv.notify_all()

    def invalidate(self, code, reason):
        if self.study:
            self._end_study(code)
        self.lease.revoke()
        self.queued.clear()
        for rid in list(self.pending):
            self.finish(Fault(code, reason).result(rid))

    def _read(self, req):
        rid, op, owner = req["request_id"], req["op"], req["client_id"]
        if op == "model.list":
            from planning.model import catalog
            return success(rid, **catalog(diagnostics()["solver_installed"]))
        if op == "doctor":
            info = self._summary(owner)
            active = info["state"] == "ready"
            view = info.get("view", {})
            host = diagnostics()
            contacts = view.get("contacts", {})
            contact_ready = active and bool(contacts.get("calibrated") and contacts.get("forbidden_count") == 0)
            empty = info.get("scene") == "franka"
            tea_scene = info.get("scene") in {"tea", "pour"}
            pick_scene = info.get("scene") == "pick"
            pick = bool(pick_scene and view.get("payload") and view.get("pick_setup")
                        and view.get("scene_valid") and host["supported"])
            rmp = bool(active and host["supported"] and view.get("rmpflow", {}).get("ready") and contact_ready and view.get("scene_valid"))
            seven = empty and contact_ready and "robot" in view and "obstacle" in view and host["solver_installed"]
            return success(rid, host=host, capabilities={
                "adapter": host.get("adapter"),
                "observations": active, "viewport": bool(active and view.get("viewport")),
                "step": bool(active and host["supported"] and view.get("scene_valid") and not pick_scene and not tea_scene),
                "can_control": bool(active and info["control"]["mine"] and host["supported"]
                                    and not view.get("manual") and view.get("scene_valid")),
                "drop": active and info.get("scene") == "drop",
                "tea": bool(rmp and tea_scene and host["solver_installed"] and view.get("tea_setup")
                            and view.get("payload") and view["tea_setup"].get("water") is False),
                "pour": bool(rmp and info.get("scene") == "pour" and host["solver_installed"]
                             and view.get("liquid", {}).get("ready") and view["tea_setup"].get("water") is True),
                "pose": rmp and empty, "grip": bool(pick and contact_ready),
                "pick": bool(rmp and pick and host["solver_installed"]),
                "regrasp": bool(rmp and pick and host["solver_installed"]),
                "loaded_static_detour": bool(rmp and pick and host["solver_installed"]),
                "loaded_dynamic": bool(rmp and pick and host["solver_installed"]
                                       and view["rmpflow"].get("obstacles") == "external_step_monitor"),
                "panda_j1": active and empty and "robot" in view and host["solver_installed"],
                "video": "viewport_jpeg" if active and view.get("viewport") else None,
                "image_binding": "stable_pause_window" if active and view.get("viewport") else None,
                "solvers": ["osqp", "highs"] if host["solver_installed"] else [],
                "headless": bool(active and info.get("display") in ("headless", "state")),
                "window": bool(active and info.get("display") == "desktop" and view.get("viewport")),
                "headless_launch": bool(host["supported"] and host["kit_executable"] and host["experience"]),
                "state_only_launch": bool(host["supported"] and host["kit_executable"] and host.get("state_experience")),
                "contact_validation": contact_ready, "panda7": seven,
                "post_replanning": seven, "self_collision_validation": False,
                "self_contact_reporting": contact_ready and bool(contacts.get("self_collisions"))}, **info)
        if op == "status":
            return success(rid, **self._summary(owner))
        if op == "events":
            return success(rid, **self.db.events(**req["args"]))
        if op == "service.stop":
            if (self.instance and self.instance.is_alive()) or self.pending or self.computing or self.subscribers:
                raise Fault("BUSY", "请先显式关闭受管测试实例")
            self.stopping.set()
            return success(rid, state="stopping")
        inst = self.ready(req)
        view = inst.view
        summary = {k: view.get(k) for k in ("epoch", "revision", "physics_step", "sim_time_s", "timeline")}
        summary.update(instance_id=inst.id, session_id=inst.info["session_id"], sample_ns=view.get("sample_ns"),
                       frame="world", units={"length": "m", "time": "s", "angle": "rad"})
        if op == "robot.state":
            if "robot" not in view:
                raise Fault("WRONG_SCENE", "请先启动独立的 Franka 场景")
            return success(rid, **summary, robot=view["robot"], **{
                key: view[key] for key in ("payload", "pick_setup", "tea_setup", "tea_landmarks", "cup", "liquid", "rmpflow", "tracking") if key in view})
        if op == "scene.list":
            return success(rid, **summary, objects=view["objects"])
        if op == "object.get":
            path = req["args"]["path"]
            found = next((obj for obj in view["objects"] if obj["path"] == path), None)
            if not found:
                raise Fault("OBJECT_NOT_FOUND", "对象不在当前场景的可观测集合中", path=path)
            return success(rid, **summary, object=found)
        raise Fault("UNKNOWN_OP", "没有对应的只读操作")

    def _plan(self, req):
        """求解在锁外运行，期间状态、暂停和人工接管仍可用。发布前再检查同一起点。"""
        rid = req["request_id"]
        with self.cv:
            inst = self.ready(req)
            expected = "pick" if req["op"] in {"robot.pick", "robot.grip", "robot.regrasp", "robot.reroute"} else "franka"
            if req["op"] in {"robot.tea", "robot.pour"}:
                expected = req["op"].split(".")[1]
            if inst.info.get("scene") != expected:
                raise Fault("WRONG_SCENE", "该操作需要对应的受管场景", expected=expected)
            require_build(inst.view.get("build"))
            self.lease.require(req["client_id"], time.monotonic())
            self._study_access(req, inst)
            if self.pending or self.computing or inst.view.get("manual"):
                raise Fault("BUSY", "请等待当前操作结束后再规划")
            guard, snapshot = self._guard(), inst.view
            engine = {"robot.pour": "OSQP + PBD" if req["args"].get("route") == "optimized" else "RMPflow + PBD",
                      "robot.tea": "OSQP + RMPflow" if req["args"].get("route") == "optimized" else "RMPflow",
                      "robot.pose": "RMPflow", "robot.pick": "OSQP + RMPflow", "robot.grip": "PhysX",
                      "robot.regrasp": "OSQP + RMPflow", "robot.reroute": "OSQP + RMPflow"}.get(req["op"], "OSQP")
            self.computing.add(rid)
            self.solver_state = {"state": "solving", "engine": engine, "request_id": rid}
            self.db.record("planner", "modeling", request_id=rid, instance_id=inst.id)
        try:
            prior = None
            if req["op"] == "robot.regrasp":
                # 只信任本服务从同一客户端保存的失败回执，禁止外部传入自报的滑移量。
                output = self.db.lookup(req["args"]["id"], req["client_id"])
                prior = (output or {}).get("error", {})
                review = prior.get("stop_verification", {})
                if (prior.get("code") != "SLIP_STOP" or prior.get("instance_id") != inst.id
                        or review.get("scope") != "slip_diagnosis_only" or review.get("verdict") != "passed"):
                    raise Fault("BAD_RECOVERY", "需要同一实例经过复核的 SLIP_STOP 请求编号")
            elif req["op"] == "robot.reroute":
                output = self.db.lookup(req["args"]["id"], req["client_id"])
                prior = (output or {}).get("error", {})
                review = prior.get("stop_verification", {})
                if (prior.get("code") != "LOAD_INTERRUPTED" or prior.get("instance_id") != inst.id
                        or prior.get("execution_id") != req["args"]["id"]
                        or review.get("scope") != "loaded_hold_only" or review.get("verdict") != "passed"):
                    raise Fault("BAD_RECOVERY", "需要同一实例通过独立保持验收的 LOAD_INTERRUPTED 执行编号")
            elif req["op"] == "robot.replan":
                output = self.db.lookup(req["args"]["id"], req["client_id"])
                failed = (output or {}).get("error", {})
                recovery = failed.get("recovery", {})
                stop = failed.get("stop_verification", {})
                if (failed.get("code") != "PATH_INTERRUPTED" or recovery.get("instance_id") != inst.id
                        or stop.get("verdict") != "passed" or stop.get("scope") != "controlled_stop_only"):
                    raise Fault("BAD_RECOVERY", "需要同一实例内通过独立制动验收的原执行请求")
                prior = {"recovery": recovery}
            elif req["op"] == "robot.refine":
                output = self.db.lookup(req["args"]["id"], req["client_id"])
                prior = (output or {}).get("result", {})
                motion = prior.get("trajectory", {})
                if (prior.get("instance_id") != inst.id or prior.get("verification", {}).get("verdict") != "passed"
                        or not (motion.get("kind") == "panda7" or "delta_rad" in motion)):
                    raise Fault("BAD_BASELINE", "缺少本实例的有效历史执行结果")
            if req["op"] in TASKS:
                plan = compute.plan_task(snapshot, req["op"], req["args"], prior)
            else:
                plan = compute.plan_arm(snapshot, req["args"], prior)
        except Exception as exc:
            with self.cv:
                self.computing.discard(rid)
                self.solver_state = {"state": getattr(exc, "code", "failed"), "engine": engine,
                                     "request_id": rid}
            raise
        with self.cv:
            self.computing.discard(rid)
            iterations = sum(leg["optimization"]["solution"]["iterations"] for leg in plan.get("segments", [plan])
                             if "optimization" in leg)
            self.solver_state = {"state": "planned", "engine": engine, "verified": "passed",
                                 "iterations": iterations, "request_id": rid}
            self.ready(req)
            compare_guard(guard, self._guard())
            self.db.record("verifier", "profile_checked", instance_id=inst.id,
                           request_id=rid, plan_id=plan["plan_id"])
            return self._issue(req, trajectory=plan)

    def dispatch(self, req, wait=15):
        op, rid, owner = req["op"], req["request_id"], req["client_id"]
        if op == "request.get":
            ans = self.db.lookup(req["args"]["id"], owner)
            if not ans:
                raise Fault("NO_REQUEST", "没有匹配的已登记动作")
            return ans
        if op not in TRACKED:
            with self.cv:
                return self._read(req)
        with self.cv:
            if self.stopping.is_set():
                raise Fault("STOPPING", "服务正在退出，未启动新操作")
            previous = self.db.begin(req)
            if previous:
                return previous
            if op in MODELS:
                engine = req["args"].get("solver", "osqp").upper()
                self.computing.add(rid)
                self.solver_state = {"state": "solving", "engine": engine, "request_id": rid}
        try:
            if op in {"model.solve", "model.check"}:
                if req["guard"]:
                    # 通用模型可独立试算，进入实验的候选只能在对应现场和本轮建模阶段求解。
                    with self.cv:
                        self.ready(req)
                        self.lease.require(owner, time.monotonic())
                        if not self.study or self.study.client != owner:
                            raise Fault("STUDY_UNKNOWN", "模型未绑定当前控制者的实验")
                        self.study.check_time(time.monotonic())
                        self.study.check_model_request(req)
                ans = success(rid, **compute.solve_spec(**req["args"], preview=op == "model.check"))
            elif op == "solve.qp":
                ans = success(rid, **compute.solve(req["args"]["model"]))
            else:
                if op in PLANNERS:
                    ans = self._plan(req)
                else:
                    with self.cv:
                        ans = self._issue(req)
                with self.cv:
                    if ans is None:
                        self.cv.wait_for(lambda: rid not in self.pending, timeout=wait)
                        return self.db.lookup(rid, owner)
        except Fault as exc:
            ans = exc.result(rid)
        except Exception:
            logging.exception("dispatch %s %s", op, rid)
            ans = Fault("RESULT_UNKNOWN", "远端处理异常，请先核对场景与请求记录").result(rid)
        with self.cv:
            self.db.finish(ans)
            if op in MODELS:
                self.computing.discard(rid)
                if self.computing:
                    self.solver_state = {"state": "solving", "engine": "pending",
                                         "request_id": next(iter(self.computing))}
                else:
                    out = ans.get("result", {})
                    self.solver_state = {"engine": out.get("selection", {}).get("engine", engine).upper(), "request_id": rid,
                                         "state": out.get("solution", {}).get("status")
                                         or ans.get("error", {}).get("code", "checked" if op == "model.check" else "unknown"),
                                         "iterations": out.get("solution", {}).get("iterations"),
                                         "verified": out.get("verification", out.get("model_check", {})).get("verdict")}
        return ans

    def register(self, hello, token):
        """只接受本服务启动的进程。重连会废弃以前的授权，禁止恢复旧动作。"""
        with self.cv:
            inst = self.instance
            if not inst or not inst.accepts(hello):
                raise Fault("WRONG_INSTANCE", "扩展身份不匹配")
            if inst.link is not None and inst.link != token:
                raise Fault("DUPLICATE_LINK", "实例已有活动连接")
            inst.link = token
            inst.beat = time.monotonic()
            inst.view = {"state": "loading"}
            self.db.record("bridge", "connected", instance_id=inst.id)
            return inst.id

    def detach(self, token):
        with self.cv:
            if self.instance and self.instance.link == token:
                self.instance.link = None
                self.db.record("bridge", "disconnected", instance_id=self.instance.id)
                self.invalidate("RESULT_UNKNOWN", "扩展连接中断，动作是否完成待核实")

    def pulse(self, token, packet, data=None):
        """处理一次工作线程的心跳。只传递不可变快照和消息，禁止在此处读写 Kit 对象。"""
        with self.cv:
            inst, now = self.instance, time.monotonic()
            if not inst or inst.link != token:
                raise Fault("WRONG_INSTANCE", "已更换受管实例")
            self.lease.expire(now)
            inst.beat = now
            if packet.get("view") is not None:
                view = packet["view"]
                if view.get("manual") and not inst.view.get("manual"):
                    self.invalidate("MANUAL", "操作员已接管，原控制权撤销，需重新核对现场")
                # 面板只追踪阶段、接管和预览变化，不能在每次更新时写数据库。
                phase = (view.get("tracking") or {}).get("phase")
                if phase and phase != (inst.view.get("tracking") or {}).get("phase"):
                    self.db.record("bridge", "phase", value=phase, instance_id=inst.id, epoch=view.get("epoch"),
                                   physics_step=view.get("physics_step"), plan_id=view.get("running_plan_id"))
                for key in ("state", "manual", "revision", "timeline", "preview_id"):
                    if view.get(key) != inst.view.get(key):
                        self.db.record("bridge", key, value=view.get(key), instance_id=inst.id,
                                       epoch=view.get("epoch"), physics_step=view.get("physics_step"))
                inst.view = view
            for ans in packet.get("replies", []):
                rid = ans["request_id"]
                if rid not in self.pending:
                    continue
                if not ans["ok"] and self.pending[rid][0] == "robot.confirm":
                    ans["error"].update(instance_id=inst.id, session_id=inst.info["session_id"])
                if ans["ok"]:
                    ans["result"]["instance_id"] = inst.id
                    ans["result"]["session_id"] = inst.info["session_id"]
                    if self.pending[rid][0] == "session.close":
                        inst.closing = True
                        self.lease.revoke()
                    if "samples" in ans["result"]:
                        # 调度锁内不等待额外进程，物理反馈可以继续到达。
                        threading.Thread(target=self._verify, args=(ans, self.pending[rid][2]), daemon=True).start()
                        continue
                elif (ans.get("error", {}).get("code") in {"PATH_INTERRUPTED", "SLIP_STOP", "LOAD_INTERRUPTED"}
                      and self.pending[rid][0] == "robot.confirm"):
                    threading.Thread(target=self._verify_stop, args=(ans,), daemon=True).start()
                    continue
                self.finish(ans)
            if packet.get("frame"):
                try:
                    inst.last_frame = read_frame(inst.id, packet["frame"], data)
                    self.cv.notify_all()
                except (OSError, Fault):
                    logging.exception("invalid viewport frame")
            commands = []
            while self.queued:
                item = self.queued.popleft()
                if item["expires"] < now:
                    self.finish(Fault("EXPIRED", "指令排队超时，未下发").result(item["id"]))
                else:
                    commands.append(item)
            fps = max((fps for source, fps in self.subscribers.values() if source == inst.id), default=0)
            return {"commands": commands, "lease": self.lease.generation, "until": self.lease.until,
                    "fps": fps, "solver": self.solver_state, "last_study": self.last_study,
                    "study": self.study.summary() if self.study else None}

    def _verify_stop(self, ans):
        """保留中断的失败语义。即使验收进程不可用也不能吞掉原始反馈或放行接续。"""
        error = ans["error"]
        try:
            if error["code"] == "LOAD_INTERRUPTED":
                if error["execution_id"] != ans["request_id"]:
                    raise ValueError("中断动作身份不符")
                error["stop_verification"] = compute.verify_loaded(error)
            elif error["code"] == "SLIP_STOP":
                error["stop_verification"] = compute.verify_slip(error)
            else:
                error["stop_verification"] = compute.verify_stop(error)
        except Exception:
            logging.exception("stop validation")
            error["stop_verification"] = {"verdict": "insufficient", "reason": "停车验收暂不可用"}
        with self.cv:
            self.finish(ans)

    def _verify(self, ans, owner):
        result = ans["result"]
        try:
            if result.get("trajectory", {}).get("kind") in {"pose", "pick", "grip", "tea"}:
                prior = None
                if "continuation" in result["trajectory"]:
                    source = result["trajectory"]["continuation"]["based_on"]
                    prior = self.db.lookup(source, owner)["error"]
                    if prior.get("execution_id") != source or prior.get("instance_id") != result["instance_id"]:
                        raise Fault("BAD_RECOVERY", "原执行身份与接续不符")
                result["verification"] = compute.verify_task(result, prior)
            elif "trajectory" in result:
                result["verification"] = compute.verify_arm(result["trajectory"], result["samples"], result.get("slides", ()))
            else:
                result["verification"] = compute.verify_drop(result["samples"], result["physics_step"])
            if result["verification"]["verdict"] != "passed":
                ans = Fault("VERIFICATION_FAILED", "独立验收未通过", evidence=result).result(ans["request_id"])
        except Exception:
            logging.exception("simulation validation")
            ans = Fault("VERIFICATION_MISSING", "执行已结束，独立验收不可用",
                        evidence=result).result(ans["request_id"])
        with self.cv:
            self.finish(ans)

    def monitor(self):
        with self.cv:
            now = time.monotonic()
            self.lease.expire(now)
            inst = self.instance
            if self.study:
                held = self.lease.owner == self.study.client
                was = self.study.stop
                self.study.check_time(now)
                if not held:
                    self._end_study("LEASE_EXPIRED")
                elif not was and self.study.stop:
                    self._record_study()
            if inst and (inst.link is not None or self.pending or self.lease.owner) and inst.status(now) in {"exited", "disconnected"}:
                inst.link = None
                self.invalidate("RESULT_UNKNOWN", "实例失联，不能确认正在执行的动作")
            for rid, (_, deadline, _) in list(self.pending.items()):
                if now > deadline:
                    self.finish(Fault("RESULT_UNKNOWN", "缺少终态回执，禁止自动重放").result(rid))
