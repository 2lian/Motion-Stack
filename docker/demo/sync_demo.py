"""Headless multi-limb synchronisation demo (replication helper, not upstream).

Uses the motion stack high-level API (JointSyncerRos / IkSyncerRos) on the simulated
4-limb moonbot_zero, while ``rate_limited_sim.py`` makes one limb 3x slower than the others.

Phases:
  1. joint space, ``unsafe`` (target sent directly, no synchronisation) 0 -> goal -> 0
  2. joint space, ``asap``   (per-joint clamp around sensor, no cross-limb sync)
  3. joint space, ``lerp``   (paper's method: trajectory clamped to a hypersphere of radius
                              interpolation_delta around the *sensor* state of ALL limbs)
  4. IK space (lvl2), ``IkSyncerRos.lerp``: default stance + 12-point circle with all 4 legs

Metrics recorded at 50 Hz for each joint-space phase:
  * per-limb normalised progress p_l(t) = 1 - |q_l - q_goal| / |q_l(0) - q_goal|
  * sync spread = max_t (max_l p_l - min_l p_l)   (0 = perfectly synchronised limbs)
  * tracking error = max_t |q_cmd - q_sensor|_inf over all joints (command vs. sensor)
  * duration until the future is done
"""

import json
import os
import time
from typing import Dict, List

import numpy as np
from rclpy.node import Node

import motion_stack.ros2.ros2_asyncio.ros2_asyncio as rao
from motion_stack.api.ik_syncer import XyzQuat
from motion_stack.api.ros2.ik_api import IkHandler, IkSyncerRos
from motion_stack.api.ros2.joint_api import JointHandler, JointSyncerRos
from motion_stack.core.utils.math import qt
from motion_stack.core.utils.pose import Pose
from motion_stack.ros2.utils.conversion import ros_now
from motion_stack.ros2.utils.executor import error_catcher, my_main

LIMBS = [1, 2, 3, 4]
GOAL_OFFSET = {1: 0.6, 2: 0.5, 3: 0.8}  # rad, joint index -> angle (inside URDF limits)
INTERP_DELTA = float(os.environ.get("INTERP_DELTA", np.deg2rad(5)))
SLOW_LEG = int(os.environ.get("SLOW_LEG", "3"))
OUT_JSON = os.environ.get("DEMO_JSON", "/tmp/sync_demo_results.json")

x, z = 400.0, -100.0
STANCE = np.array([[x, 0, z], [0, x, z], [-x, 0, z], [0, -x, z]], dtype=float)


class RecordingSyncer(JointSyncerRos):
    """JointSyncerRos that remembers the last command it sent (for tracking error)."""

    last_cmd: Dict[str, float] = {}

    def send_to_lvl1(self, states):
        for s in states:
            if s.position is not None:
                self.last_cmd[s.name] = float(s.position)
        return super().send_to_lvl1(states)


class SyncDemo(Node):
    def __init__(self):
        super().__init__("sync_demo")
        self.jh = [JointHandler(self, l) for l in LIMBS]
        self.syncer = RecordingSyncer(self.jh, interpolation_delta=INTERP_DELTA)
        self.ih = [IkHandler(self, l) for l in LIMBS]
        self.ik_syncer = IkSyncerRos(
            self.ih,
            interpolation_delta=XyzQuat(20, np.inf),
            on_target_delta=XyzQuat(2, np.inf),
        )
        self.rec: List = []
        self.recording = False
        self.results: Dict = {"interpolation_delta_rad": INTERP_DELTA, "slow_leg": SLOW_LEG}
        self.create_timer(1 / 30, self.exec_loop)
        self.create_timer(1 / 50, self.record)
        self.start_tmr = self.create_timer(0.1, self.startup)

    # ---------------------------------------------------------------- helpers
    def joints_of(self, leg: int) -> List[str]:
        return sorted(n for n in self.jh[leg - 1].tracked)

    def sensor_pos(self) -> Dict[str, float]:
        return {k: v.position for k, v in self.syncer.sensor.items() if v.position is not None}

    def record(self):
        if not self.recording:
            return
        self.rec.append((time.monotonic(), self.sensor_pos(), dict(self.syncer.last_cmd)))

    def exec_loop(self):
        self.syncer.execute()
        self.ik_syncer.execute()

    def goal(self, scale: float) -> Dict[str, float]:
        tgt = {}
        for leg in LIMBS:
            for n in self.joints_of(leg):
                idx = int(n.split("_")[-1])
                tgt[n] = scale * GOAL_OFFSET[idx]
        return tgt

    def analyse(self, start: Dict[str, float], goal: Dict[str, float]):
        progress_spread = 0.0
        track_err = 0.0
        for _, sens, cmd in self.rec:
            prog = []
            for leg in LIMBS:
                names = self.joints_of(leg)
                q0 = np.array([start[n] for n in names])
                qg = np.array([goal[n] for n in names])
                q = np.array([sens[n] for n in names])
                d0 = np.linalg.norm(q0 - qg)
                prog.append(1.0 - np.linalg.norm(q - qg) / d0 if d0 > 1e-6 else 1.0)
            progress_spread = max(progress_spread, max(prog) - min(prog))
            common = [n for n in goal if n in cmd and n in sens]
            if common:
                track_err = max(track_err, max(abs(cmd[n] - sens[n]) for n in common))
        return progress_spread, track_err

    async def joint_move(self, mode: str, goal: Dict[str, float]):
        self.syncer.clear()
        start = self.sensor_pos()
        self.rec = []
        self.recording = True
        t0 = time.monotonic()
        fut = getattr(self.syncer, mode)(goal)
        await rao.wait_for(self, fut, timeout_sec=60)
        dur = time.monotonic() - t0
        self.recording = False
        spread, err = self.analyse(start, goal)
        # per limb time to reach 90% progress
        t90 = {}
        for leg in LIMBS:
            names = self.joints_of(leg)
            q0 = np.array([start[n] for n in names])
            qg = np.array([goal[n] for n in names])
            for t, sens, _ in self.rec:
                q = np.array([sens[n] for n in names])
                if 1 - np.linalg.norm(q - qg) / np.linalg.norm(q0 - qg) >= 0.90:
                    t90[leg] = round(t - t0, 2)
                    break
        return {"duration_s": round(dur, 2), "sync_spread": round(spread, 3),
                "max_tracking_err_rad": round(err, 3), "t90_per_limb_s": t90,
                "samples": len(self.rec)}

    # ------------------------------------------------------------------ main
    @error_catcher
    def startup(self):
        self.destroy_timer(self.start_tmr)
        rao.ensure_future(self, self.main_safe())

    async def main_safe(self):
        try:
            await self.main()
        except BaseException:
            import traceback
            traceback.print_exc()
            print("[sync_demo] FAILED", flush=True)
            os._exit(1)
        os._exit(0)

    async def main(self):
        print("[sync_demo] waiting for lvl1 joints of limbs", LIMBS, flush=True)
        await rao.wait_for(self, rao.gather(self, *[h.ready for h in self.jh]), timeout_sec=120)
        for h in self.jh:
            print(f"[sync_demo] limb {h.limb_number}: joints {sorted(h.tracked)}", flush=True)
        await rao.wait_for(self, self.syncer.lerp(self.goal(0.0)), timeout_sec=60)
        print("[sync_demo] all joints at 0", flush=True)

        for mode in ["unsafe", "asap", "lerp"]:
            fwd = await self.joint_move(mode, self.goal(1.0))
            back = await self.joint_move(mode, self.goal(0.0))
            self.results[mode] = {"forward": fwd, "back": back}
            print(f"[sync_demo] {mode:6s} forward: {fwd}", flush=True)
            print(f"[sync_demo] {mode:6s} back   : {back}", flush=True)

        # ---- IK (lvl2) synchronisation: stance + circle
        print("[sync_demo] waiting for lvl2 IK of limbs", LIMBS, flush=True)
        await rao.wait_for(self, rao.gather(self, *[h.ready for h in self.ih]), timeout_sec=120)
        t0 = time.monotonic()
        await rao.wait_for(self, self.ik_syncer.lerp(self.ik_target(np.zeros(3))), timeout_sec=60)
        t_stance = time.monotonic() - t0
        s = 12
        ang = np.linspace(0, 2 * np.pi, s + 1)
        t0 = time.monotonic()
        ik_err = 0.0
        for a in ang:
            off = np.array([70 * np.cos(a), 70 * np.sin(a), 0.0])
            await rao.wait_for(self, self.ik_syncer.lerp(self.ik_target(off)), timeout_sec=60)
            for h in self.ih:
                ik_err = max(ik_err, float(np.linalg.norm(
                    h.ee_pose.xyz - (STANCE[h.limb_number - 1] + off))))
        t_circle = time.monotonic() - t0
        self.results["ik"] = {"stance_s": round(t_stance, 2), "circle_points": s + 1,
                              "circle_s": round(t_circle, 2),
                              "max_ee_err_at_waypoints_mm": round(ik_err, 2)}
        print(f"[sync_demo] ik     : {self.results['ik']}", flush=True)
        with open(OUT_JSON, "w") as f:
            json.dump(self.results, f, indent=1)
        print("[sync_demo] DONE", flush=True)

    def ik_target(self, off):
        return {
            l: Pose(time=ros_now(self), xyz=STANCE[l - 1] + off, quat=qt.one)
            for l in LIMBS
        }


def main(*args):
    my_main(SyncDemo)


if __name__ == "__main__":
    main()
