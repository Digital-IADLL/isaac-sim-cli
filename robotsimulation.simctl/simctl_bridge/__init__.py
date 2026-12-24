"""Kit 只从本服务显式启动的实例加载该入口。没有会话凭据时不接管任何场景。"""

import asyncio
import os
from pathlib import Path
import sys
import traceback

import carb
import omni.ext


class Extension(omni.ext.IExt):
    def on_startup(self, ext_id):
        self._task = self._link = self._controller = None
        root = Path(__file__).resolve().parents[2]
        if (Path(os.environ.get("SIMCTL_PACKAGE", ".")) != root
                or not os.environ.get("SIMCTL_INSTANCE") or not os.environ.get("SIMCTL_WORKER_KEY")):
            carb.log_warn("[SimCtl] Extension has no managed session. No action taken.")
            return
        if str(root) not in sys.path:
            sys.path.insert(0, str(root))
        from .link import Link

        self._link = Link()
        self._task = asyncio.ensure_future(self._run(ext_id))

    async def _run(self, ext_id):
        try:
            from .controller import Controller
            self._controller = Controller(self._link, ext_id)
            await self._controller.run()
        except asyncio.CancelledError:
            pass
        except Exception as exc:
            carb.log_error("[SimCtl] " + traceback.format_exc())
            if self._link:
                self._link.update({"state": "error", "reason": str(exc)[:400], "extension": ext_id})

    def on_shutdown(self):
        if self._controller:
            self._controller.shutdown()
        if self._task:
            self._task.cancel()
        if self._link:
            self._link.stop()
