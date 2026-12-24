"""单个受管实例的实验状态机。由 Broker 在同一把控制锁下调用，客户端离线也保留预算与确认边界。"""

import time

from experiments.catalog import contract, decision, rank, summarize
from experiments.proposals import actions, binding, challenge, forecast, propose
from simctl.protocol import Fault, PLANNERS, request
from validation.study import assess, compare_start, require


class Study:
    def __init__(self, req, view, now):
        self.policy = contract(req["args"]["settings"])
        self.cfg = self.policy["settings"]
        if self.policy["rule"]["scene"] != view["scene"]:
            raise Fault("WRONG_SCENE", "请先显式启动任务对应的专用场景", scene=self.policy["rule"]["scene"])
        self.run_id, self.client = req["request_id"], req["client_id"]
        self.anchor = view
        compare_start(view, view)
        if self.cfg["video"] and not view.get("viewport"):
            raise Fault("NO_VIEWPORT", "本次要求录像，但该实例没有可用图像")
        self.started = now
        self.end = self.limit = now+self.cfg["seconds"]
        self.rows, self.row = [], None
        self.plan_id = self.stop = None
        self.phase = "ready"
        self.last = now
        self.recent = None

    def summary(self):
        """心跳只带短摘要，避免把模型和物理证据逐帧传回 Kit。"""
        current = self.row or (self.rows[-1] if self.rows else {})
        order = rank(self.policy, self.rows)
        proposal = current.get("proposal", {})
        return dict(id=self.run_id, phase=self.phase, task=self.cfg["task"], mode=self.cfg["mode"],
                    attempt=current.get("attempt", 0), trials=self.cfg["trials"], role=current.get("role"),
                    next=decision(self.policy, self.rows)[0] if self.phase == "assessed" else None,
                    reason=self.stop, policy_sha256=self.policy["sha256"], change=proposal.get("change"),
                    model_revision=proposal.get("spec", {}).get("revision"), model_id=current.get("model_id"),
                    engine=current.get("engine"), plan_id=self.plan_id, segment=len(current.get("receipts", [])),
                    command=list(self.expected()) if self.phase == "planning" else None,
                    last_receipt=(current.get("receipts") or [None])[-1],
                    parameters=current.get("parameters"), challenge=current.get("slide"),
                    ranking=order, scores=[r["score"] for r in self.rows], outcomes=[r["outcome"] for r in self.rows],
                    seconds_left=max(0., round(self.limit-time.monotonic(), 2)), updated_ns=self.recent)

    def fail(self, code):
        self.stop = self.stop or code
        self.phase = "stopped"

    def check_time(self, now):
        if not self.stop and now >= self.limit:
            self.fail("WALL_BUDGET" if self.end <= self.limit else "ATTEMPT_BUDGET")

    def next(self, view, now):
        if self.phase != "ready":
            raise Fault("STUDY_PHASE", "本轮尚未结束或需要显式复位")
        role, source = decision(self.policy, self.rows)
        if role not in ("candidate", "repeat"):
            raise Fault("STUDY_ENDED", "已达到目标或预算", reason=role)
        delta = compare_start(self.anchor, view)
        require(view["epoch"] == self.anchor["epoch"]+len(self.rows), "各轮之间必须恰好复位一次")
        choice = propose(self.policy, view, self.rows, role, source)
        self.row = {"attempt": len(self.rows)+1, "role": role, "source": choice["source"], "epoch": view["epoch"],
                    "proposal": choice, "comparison": delta, "receipts": [], "plans": [], "metrics": {},
                    "simulation_seconds": 0., "score": None, "feasible": False, "outcome": "unverified"}
        self.start_view = view
        self.last = now
        self.limit = min(self.end, now+self.cfg["attempt_seconds"])
        self.phase = "modeling"
        return {"proposal": choice, "comparison": delta, "start": view}

    def check_model_request(self, req):
        if self.stop:
            raise Fault(self.stop, "提交求解时本轮预算已耗尽或授权已撤销")
        require(self.phase == "modeling" and req["guard"].get("study_id") == self.run_id
                and req["args"] == {"spec": self.row["proposal"]["spec"], "solver": self.cfg["solver"]},
                "求解请求与本轮修订或实验不一致")

    def _complete(self):
        self.row["wall_seconds"] = round(time.monotonic()-self.last, 4)
        self.rows.append(self.row)
        self.row = None
        self.limit = self.end
        self.phase = "assessed"

    def bind(self, key, db, view, guard):
        if self.phase != "modeling":
            raise Fault("STUDY_PHASE", "本轮尚未开始或已绑定模型")
        require(all(self.start_view.get(k) == view.get(k) for k in ("revision", "epoch", "physics_step", "robot",
                                                                  "payload", "obstacle", "liquid")), "求解过程中现场变化")
        choice = self.row["proposal"]
        # 使用日志里的原始请求摘要复核服务、控制代次、实验、轮次、模型和求解器。
        # 复验时即便模型字面相同也必须重算，不能复用上一轮的成功回执。
        original = request("model.solve", {"spec": choice["spec"], "solver": self.cfg["solver"]},
                           self.client, key, guard)
        solved = (db.lookup(key, self.client, original) or {}).get("result", {})
        require(solved.get("selection", {}).get("requested") == self.cfg["solver"], "缺少本次求解器选择记录")
        self.row.update(model_id=key, engine=solved["solution"]["solver"])
        verdict = binding(self.policy, choice, solved)
        if "failure" in verdict:
            self.row.update(outcome=verdict["failure"], metrics=verdict["diagnosis"])
            self._complete()
            return verdict
        params = verdict["parameters"]
        if self.row["role"] == "repeat":
            require(params == self.rows[self.row["source"]-1]["parameters"], "复验参数与选中候选不符")
        prediction = forecast(choice, params, self.rows)
        self.row.update(parameters=params, prediction=prediction)
        self.phase = "planning"
        return {"parameters": params, "prediction": prediction}

    def expected(self):
        return actions(self.cfg["task"], self.row, self.rows)

    def authorize(self, req, view):
        """仅安排与已核验数值解相符的预览和确认。停止后不允许用旧编号重新排队。"""
        op, args = req["op"], req["args"]
        if self.stop:
            raise Fault(self.stop, "实验已停止，旧授权不得恢复")
        if op == "sim.reset":
            if (self.phase != "assessed" or not self.cfg["allow_reset"]
                    or decision(self.policy, self.rows)[0] not in ("candidate", "repeat")):
                raise Fault("RESET_FORBIDDEN", "没有本轮复位授权或已经结束")
        elif op in PLANNERS and self.phase == "planning":
            require((op, args) == self.expected(), "预览与已核验模型或任务不符")
        elif op == "robot.confirm" and self.phase == "review":
            require(args["plan_id"] == self.plan_id == view.get("preview_id"), "确认编号过期或不匹配")
        elif op == "obstacle.slide" and self.phase == "executing" and self.cfg["task"] == "relay":
            require(len(self.row["receipts"]) == 1 and not self.row.get("slide")
                    and args == {"plan_id": self.plan_id, **challenge(self.row["role"])}, "移柱超出已同意的布局或次数")
        else:
            raise Fault("STUDY_PHASE", "此操作不在已授权的实验阶段", phase=self.phase)

    def submitted(self, req, trajectory):
        op = req["op"]
        if op in PLANNERS:
            if op == "robot.regrasp":
                require(trajectory["request"] == self.row["parameters"], "冲量修订与 LP 方案不一致")
            self.phase = "previewing"
        elif op == "robot.confirm":
            self.phase = "executing"
        elif op == "sim.reset":
            self.phase = "resetting"

    def receive(self, op, answer):
        """执行结束只有在独立核验器返回以后才会进这里。保留原故障回执，诊断通过不代表搬运完成。"""
        if self.stop:
            return
        if op == "robot.confirm":
            self.row["receipts"].append(answer["request_id"])
            done = assess(self.cfg["task"], self.row, answer)
            self.plan_id = None
            if done:
                self._complete()
            else:
                self.phase = "planning"
        elif not answer["ok"]:
            self.fail(answer["error"]["code"])
        elif op in PLANNERS:
            self.plan_id = answer["result"]["plan_id"]
            self.row["plans"].append(self.plan_id)
            self.phase = "review"
        elif op == "obstacle.slide":
            self.row["slide"] = answer["request_id"]
        elif op == "sim.reset":
            self.phase = "ready"

    def close(self, cancel=None):
        reason = cancel or self.stop or decision(self.policy, self.rows)[0]
        if not cancel and not self.stop and (self.phase != "assessed" or reason in ("candidate", "repeat")):
            raise Fault("STUDY_PHASE", "尚有未完成的阶段，请先确认、执行或明确取消")
        return {**summarize(self.policy, self.rows, reason), "run_id": self.run_id,
                "elapsed_seconds": round(time.monotonic()-self.started, 4)}
