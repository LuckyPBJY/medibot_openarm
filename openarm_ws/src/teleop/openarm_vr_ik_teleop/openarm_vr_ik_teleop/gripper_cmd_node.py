#!/usr/bin/env python3
"""独立夹爪命令节点。

为什么单独一个进程：
    rclpy 的 ActionClient 会订阅 action 的 status 话题，executor 因此会忙轮询
    （实测 ~100% 一个核）。如果和 50Hz 的 IK 控制循环放在同一进程，会抢 GIL，
    导致关节命令偶发迟到 30~180ms。把 action 客户端隔离到本进程后，控制循环
    恢复稳定 50Hz（实测最大间隔 23.9ms）。

数据接口（统一给遥操作 / 回放 / 推理使用）：
    输入  /gripper/{left,right}/command  std_msgs/Float32  目标开口 (m)
    输出  /gripper/{left,right}/issued   std_msgs/Float32  实际发出的 GripperCommand.position (m)

    issued 每 tick 发布（50Hz），所以采集端拿到的永远是"最后一次真正发出去的值"，
    且 age 很小；尚未发过 goal 时按全开位置发布。

    安全：两次 goal 之间有最小间隔（默认 0.1s / 10Hz）。即使命令源来回跳变，
    夹爪也不会高频开合。
"""

from __future__ import annotations

import threading
import time

import rclpy
from control_msgs.action import GripperCommand
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Float32


class GripperCmdNode(Node):
    def __init__(self) -> None:
        super().__init__("openarm_gripper_cmd")
        self.declare_parameter("left_command_topic", "/gripper/left/command")
        self.declare_parameter("right_command_topic", "/gripper/right/command")
        self.declare_parameter("left_issued_topic", "/gripper/left/issued")
        self.declare_parameter("right_issued_topic", "/gripper/right/issued")
        self.declare_parameter("left_action", "left_gripper_controller/gripper_cmd")
        self.declare_parameter("right_action", "right_gripper_controller/gripper_cmd")
        self.declare_parameter("gripper_open_m", 0.044)
        self.declare_parameter("gripper_closed_m", 0.0)
        self.declare_parameter("update_throttle_s", 0.1)
        self.declare_parameter("min_step_m", 0.002)
        # 两次 goal 的最小间隔：即使命令源在来回跳变，也不允许高频开合（10Hz 上限）
        self.declare_parameter("min_goal_interval_s", 0.1)
        self.declare_parameter("publish_rate", 50.0)

        p = self.get_parameter
        self.open_m = float(p("gripper_open_m").value)
        self.closed_m = float(p("gripper_closed_m").value)
        self.lo = min(self.closed_m, self.open_m)
        self.hi = max(self.closed_m, self.open_m)
        self.throttle_s = float(p("update_throttle_s").value)
        self.min_step = float(p("min_step_m").value)
        self.min_goal_interval = max(0.0, float(p("min_goal_interval_s").value))

        self.desired = {"left": self.open_m, "right": self.open_m}
        self.last_sent = {"left": None, "right": None}
        self.last_time = {"left": 0.0, "right": 0.0}
        self._lock = threading.Lock()
        self._last_warn = 0.0

        self.pub = {
            "left": self.create_publisher(Float32, p("left_issued_topic").value, 10),
            "right": self.create_publisher(Float32, p("right_issued_topic").value, 10),
        }
        self.create_subscription(
            Float32, p("left_command_topic").value,
            lambda m: self._on_command("left", m), 10,
        )
        self.create_subscription(
            Float32, p("right_command_topic").value,
            lambda m: self._on_command("right", m), 10,
        )

        # action 客户端放在独立执行器线程里（忙轮询被隔离在本进程，不拖慢控制循环）
        self._action_node = rclpy.create_node("openarm_gripper_action_client")
        # 注意：不要命名成 self._clients / self._executor，会覆盖 rclpy Node 的内部字段
        self._gripper_clients = {
            "left": ActionClient(
                self._action_node, GripperCommand, p("left_action").value
            ),
            "right": ActionClient(
                self._action_node, GripperCommand, p("right_action").value
            ),
        }
        self._action_executor = SingleThreadedExecutor()
        self._action_executor.add_node(self._action_node)
        self._period = 1.0 / max(1.0, float(p("publish_rate").value))
        self._last_tick = 0.0
        self._spin_thread = threading.Thread(target=self._spin, daemon=True)
        self._spin_thread.start()
        # issued 发布放独立线程：不依赖 executor，避免被 action 回调阻塞。
        self._pub_thread = threading.Thread(target=self._publish_loop, daemon=True)
        self._pub_thread.start()
        self.get_logger().info(
            "gripper cmd node ready: %s -> %s, %s -> %s"
            % (
                p("left_command_topic").value, p("left_action").value,
                p("right_command_topic").value, p("right_action").value,
            )
        )

    def _on_command(self, side: str, msg: Float32) -> None:
        value = float(msg.data)
        if value != value:  # NaN
            return
        with self._lock:
            self.desired[side] = min(self.hi, max(self.lo, value))

    def _spin(self) -> None:
        # 只负责 goal 发送与 action 回调；issued 发布在独立线程。
        while rclpy.ok():
            try:
                self._action_executor.spin_once(timeout_sec=0.0)
            except Exception:
                break
            now = time.monotonic()
            if now - self._last_tick >= self._period:
                self._last_tick = now
                try:
                    self._tick()
                except Exception as exc:
                    self.get_logger().error("gripper tick failed: %s" % exc)
            time.sleep(0.001)

    def _publish_loop(self) -> None:
        """固定 50 Hz 发布 issued（最后实际发出的值）；不受 executor 影响。"""
        while rclpy.ok():
            for side in ("left", "right"):
                with self._lock:
                    issued = self.last_sent[side]
                msg = Float32()
                msg.data = float(issued if issued is not None else self.open_m)
                self.pub[side].publish(msg)
            time.sleep(self._period)

    def _on_goal_response(self, future) -> None:
        """消费 goal 响应与结果，避免 ActionClient 内部状态随发送次数累积。"""
        try:
            goal_handle = future.result()
            if goal_handle is not None:
                result_future = goal_handle.get_result_async()
                result_future.add_done_callback(lambda f: f.result())
        except Exception:
            pass

    def _tick(self) -> None:
        now = self.get_clock().now().nanoseconds / 1e9
        for side in ("left", "right"):
            with self._lock:
                target = self.desired[side]
                last = self.last_sent[side]
                last_t = self.last_time[side]
            changed = last is None or abs(target - last) > self.min_step
            due = changed or (now - last_t) >= self.throttle_s
            rate_ok = last is None or (now - last_t) >= self.min_goal_interval
            if due and rate_ok:
                client = self._gripper_clients[side]
                if client.server_is_ready():
                    goal = GripperCommand.Goal()
                    goal.command.position = float(target)
                    goal.command.max_effort = 0.0
                    future = client.send_goal_async(goal)
                    future.add_done_callback(self._on_goal_response)
                    with self._lock:
                        self.last_sent[side] = target
                        self.last_time[side] = now
                elif now - self._last_warn > 5.0:
                    self._last_warn = now
                    self.get_logger().warning(
                        "%s gripper action server not ready; holding last command" % side
                    )

    def shutdown(self) -> None:
        try:
            self._action_executor.shutdown(timeout_sec=0.3)
        except Exception:
            pass
        try:
            self._action_node.destroy_node()
        except Exception:
            pass


def main(argv=None) -> None:
    rclpy.init(args=argv)
    node = None
    try:
        node = GripperCmdNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
