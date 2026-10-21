#!/usr/bin/env python3
"""Interactive multi-rollout loop.

For each round:
  1. wait for operator to reset the object and leave the workspace;
  2. call /openarm_policy_client/start_episode
     (reset arms to hands_up, verify the measured reference, enable);
  3. run for --duration seconds with a safety watchdog;
  4. disable, print a summary, ask whether the round succeeded;
  5. append one row to the CSV.

Run it from an interactive terminal (it uses input()):
    bash openarm_ws/scripts/policy/multi_rollout.sh --rounds 10 --duration 20
"""
from __future__ import annotations

import argparse
import csv
import pathlib
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import SetBool, Trigger

LEFT = [f"openarm_left_joint{i}" for i in range(1, 8)]
RIGHT = [f"openarm_right_joint{i}" for i in range(1, 8)]
CAMERAS = {
    "head": "/camera/camera_h/color/image_rect_raw/compressed",
    "left_wrist": "/camera/camera_l/color/image_rect_raw/compressed",
    "right_wrist": "/camera/camera_r/color/image_rect_raw/compressed",
}
MAX_TRACK_ERR = 0.8
MAX_CMD_ABS = 2.4


def _seconds(value: str) -> float:
    """Accept '35', '35s' or '35sec'."""
    text = str(value).strip().lower()
    for suffix in ("seconds", "second", "secs", "sec", "s"):
        if text.endswith(suffix):
            text = text[: -len(suffix)].strip()
            break
    return float(text)


def parse_args():
    p = argparse.ArgumentParser()
    p.add_argument("--rounds", type=int, default=10)
    p.add_argument("--duration", type=_seconds, default=20.0)
    p.add_argument(
        "--csv",
        default="datasets/policy_rollout_log.csv",
        help="CSV path (default: datasets/policy_rollout_log.csv)",
    )
    return p.parse_args()


class RolloutLoop(Node):
    def __init__(self) -> None:
        super().__init__("policy_multi_rollout")
        self.data = {}
        self.camera_seen = set()
        self.create_subscription(
            JointState, "/joint_states",
            lambda m: self.data.__setitem__("js", (list(m.name), list(m.position))), 20,
        )
        self.create_subscription(
            Float64MultiArray, "/left_forward_position_controller/commands",
            lambda m: self.data.__setitem__("lc", list(m.data)), 10,
        )
        self.create_subscription(
            Float64MultiArray, "/right_forward_position_controller/commands",
            lambda m: self.data.__setitem__("rc", list(m.data)), 10,
        )
        self.camera_subs = [
            self.create_subscription(
                CompressedImage, topic,
                lambda _m, key=key: self.camera_seen.add(key), 1,
            )
            for key, topic in CAMERAS.items()
        ]
        self.start_cli = self.create_client(
            Trigger, "/openarm_policy_client/start_episode"
        )
        self.reset_cli = self.create_client(
            Trigger, "/openarm_policy_client/reset_episode"
        )
        self.enable_cli = self.create_client(
            SetBool, "/openarm_policy_client/enable"
        )
        for cli, name in (
            (self.start_cli, "start_episode"),
            (self.reset_cli, "reset_episode"),
            (self.enable_cli, "enable"),
        ):
            if not cli.wait_for_service(timeout_sec=10.0):
                raise RuntimeError("service not available: %s" % name)

    def call(self, client, request, timeout: float = 25.0):
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        return future.result() if future.done() else None

    def set_enabled(self, value: bool) -> bool:
        req = SetBool.Request()
        req.data = value
        result = self.call(self.enable_cli, req, timeout=5.0)
        return bool(result is not None and result.success)

    def wait_for_cameras(self, timeout: float = 4.0) -> tuple[bool, set]:
        self.camera_seen = set()
        deadline = time.monotonic() + timeout
        while len(self.camera_seen) < len(CAMERAS) and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        return len(self.camera_seen) == len(CAMERAS), set(self.camera_seen)

    def snapshot(self):
        if not all(k in self.data for k in ("js", "lc", "rc")):
            return None
        names, pos = self.data["js"]
        m = dict(zip(names, pos))
        lm = [m.get(n, float("nan")) for n in LEFT]
        rm = [m.get(n, float("nan")) for n in RIGHT]
        lc, rc = self.data["lc"], self.data["rc"]
        if len(lc) < 7 or len(rc) < 7:
            return None
        errs = [abs(lc[i] - lm[i]) for i in range(7)] + [
            abs(rc[i] - rm[i]) for i in range(7)
        ]
        return {
            "lm": lm, "rm": rm, "lc": lc, "rc": rc,
            "max_err": max(errs),
            "max_cmd": max(max(abs(x) for x in lc), max(abs(x) for x in rc)),
            "grips": (
                m.get("openarm_left_finger_joint1", float("nan")),
                m.get("openarm_right_finger_joint1", float("nan")),
            ),
        }


def ask(prompt: str) -> str:
    try:
        return input(prompt)
    except EOFError:
        print("\n需要交互终端;请用 multi_rollout.sh 在终端中运行。")
        raise SystemExit(2)


def main() -> int:
    args = parse_args()
    csv_path = pathlib.Path(args.csv).expanduser()
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    new_file = not csv_path.exists()

    rclpy.init()
    node = RolloutLoop()
    successes = 0
    rows = []
    try:
        for round_idx in range(1, args.rounds + 1):
            print("\n" + "=" * 56)
            print("第 %d/%d 轮" % (round_idx, args.rounds))
            print("请把物体复位到训练初始位置,手离开工作空间。")
            cmd = ask("按 Enter 开始;输入 q 退出: ").strip().lower()
            if cmd == "q":
                break

            ok, seen = node.wait_for_cameras()
            if not ok:
                missing = sorted(set(CAMERAS) - seen)
                print("相机缺帧: %s;请重启对应相机后再试。" % missing)
                break

            print("start_episode: 回 hands_up + 校验 + 使能...")
            res = node.call(node.start_cli, Trigger.Request())
            if res is None or not res.success:
                print("start_episode 失败: %s" % (None if res is None else res.message))
                break
            print("起点校验: %s" % res.message)

            t0 = time.monotonic()
            last = 0.0
            peak_err = peak_cmd = 0.0
            safety = ""
            while time.monotonic() - t0 < args.duration:
                rclpy.spin_once(node, timeout_sec=0.02)
                s = node.snapshot()
                if s is None:
                    continue
                peak_err = max(peak_err, s["max_err"])
                peak_cmd = max(peak_cmd, s["max_cmd"])
                if s["max_err"] > MAX_TRACK_ERR or s["max_cmd"] > MAX_CMD_ABS:
                    safety = "err=%.2f cmd=%.2f" % (s["max_err"], s["max_cmd"])
                    break
                now = time.monotonic() - t0
                if now - last >= 5.0:
                    last = now
                    print(
                        "t=%4.1fs L4=%6.3f R4=%6.3f max_err=%.3f grips=(%.3f,%.3f)"
                        % (now, s["lm"][3], s["rm"][3], s["max_err"],
                           s["grips"][0], s["grips"][1])
                    )

            node.set_enabled(False)
            s = node.snapshot()
            print("本轮结束: peak_err=%.3f peak_cmd=%.3f%s"
                  % (peak_err, peak_cmd, ("; SAFETY " + safety) if safety else ""))
            answer = ask("本轮成功? [y/N]: ").strip().lower()
            success = answer in ("y", "yes")
            successes += 1 if success else 0

            row = {
                "round": round_idx,
                "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
                "start_msg": res.message.replace("\n", " "),
                "peak_err_rad": round(peak_err, 3),
                "peak_cmd_rad": round(peak_cmd, 3),
                "final_l4": round(s["lm"][3], 3) if s else "",
                "final_r4": round(s["rm"][3], 3) if s else "",
                "final_grip_l": round(s["grips"][0], 3) if s else "",
                "final_grip_r": round(s["grips"][1], 3) if s else "",
                "success": success,
                "safety": safety,
            }
            rows.append(row)
            with csv_path.open("a", newline="") as fh:
                writer = csv.DictWriter(fh, fieldnames=list(row))
                if new_file:
                    writer.writeheader()
                    new_file = False
                writer.writerow(row)
            print("已记录到 %s" % csv_path)
            if safety:
                print("触发安全保护,停止后续轮次。")
                break
        print("\n完成: %d/%d 轮成功" % (successes, len(rows)))
        return 0
    except KeyboardInterrupt:
        print("\n中断;正在回 hands_up...")
        return 130
    finally:
        try:
            node.set_enabled(False)
        except Exception:
            pass
        try:
            node.call(node.reset_cli, Trigger.Request(), timeout=20.0)
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
