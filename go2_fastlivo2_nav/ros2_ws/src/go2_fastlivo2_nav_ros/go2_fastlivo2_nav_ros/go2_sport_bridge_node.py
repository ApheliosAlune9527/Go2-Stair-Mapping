"""Guarded Go2 SportClient bridge with a ROS-independent safety controller."""

import json
import math
import os
from pathlib import Path
from queue import Empty, Queue
import subprocess
import sys
import threading
import time
from typing import Protocol

from .sport_sdk_worker import COMMAND_TIMEOUT_S, VELOCITY_LIMITS, activate_sport, clamp_velocity


class SportAdapter(Protocol):
    @property
    def healthy(self) -> bool: ...
    def activate(self): ...
    def StopMove(self): ...
    def Move(self, vx, vy, vyaw): ...
    def StandDown(self): ...
    def close(self): ...


class MockSportAdapter:
    """Record requests without importing the SDK or connecting to the robot."""

    def __init__(self):
        self.calls = []
        self.healthy = True

    def activate(self):
        activate_sport(self)

    def StopMove(self):
        self.calls.append(("StopMove",))

    def BalanceStand(self):
        self.calls.append(("BalanceStand",))

    def Move(self, vx, vy, vyaw):
        self.calls.append(("Move", vx, vy, vyaw))

    def StandDown(self):
        self.calls.append(("StandDown",))

    def close(self):
        self.healthy = False


class SubprocessSportAdapter:
    """One request at a time, with bounded reads and no restart after failure."""

    def __init__(self, network_interface="eth10", domain_id=0, *, cmd_timeout_s=COMMAND_TIMEOUT_S,
                 rpc_timeout_s=0.1, request_timeout_s=0.25, startup_timeout_s=5.0):
        self._process = None
        self._reader = None
        self._replies = Queue()
        self._closed = False
        self._failure = ""
        self._request_timeout_s = request_timeout_s

        env = os.environ.copy()
        env.pop("CYCLONEDDS_URI", None)
        executable = env.get("GO2_SPORT_PYTHON", sys.executable)
        private_dds = Path("/opt/go2-sport-cyclonedds/lib")
        if private_dds.is_dir():
            env["LD_LIBRARY_PATH"] = os.pathsep.join(filter(None, (str(private_dds), env.get("LD_LIBRARY_PATH"))))
        worker = Path(__file__).with_name("sport_sdk_worker.py")
        try:
            self._process = subprocess.Popen(
                [executable, "-u", str(worker), "--network-interface", network_interface,
                 "--domain-id", str(domain_id), "--rpc-timeout-s", str(rpc_timeout_s),
                 "--cmd-timeout-s", str(cmd_timeout_s)],
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                encoding="utf-8",
                env=env,
                start_new_session=os.name == "posix",
            )
            self._reader = threading.Thread(target=self._read_replies, daemon=True)
            self._reader.start()
            ready = self._receive(startup_timeout_s)
            if ready.get("status") != "ready" or ready["ok"] is not True:
                raise RuntimeError(ready.get("error", "Unexpected SDK worker startup reply"))
        except (OSError, ValueError, RuntimeError) as error:
            self._fail(error)

    @property
    def healthy(self):
        return not self._closed and self._process is not None and self._process.poll() is None

    @property
    def error(self):
        return self._failure or "SDK worker exited"

    def _read_replies(self):
        try:
            for line in self._process.stdout:
                self._replies.put(line)
        finally:
            self._replies.put(None)

    def _receive(self, timeout_s):
        try:
            line = self._replies.get(timeout=timeout_s)
        except Empty:
            raise TimeoutError("SDK worker response timed out") from None
        if line is None:
            raise RuntimeError("SDK worker closed its output")
        reply = json.loads(line)
        if not isinstance(reply, dict) or type(reply.get("ok")) is not bool:
            raise ValueError("Invalid SDK worker response")
        return reply

    def _fail(self, error):
        self._failure = str(error)
        self._close_process()

    def _request(self, command, **payload):
        if not self.healthy:
            raise RuntimeError(self.error)
        try:
            line = json.dumps({"command": command, **payload}, separators=(",", ":"), allow_nan=False)
            self._process.stdin.write(line + "\n")
            self._process.stdin.flush()
            reply = self._receive(self._request_timeout_s)
            if reply.get("command") != command:
                raise ValueError("Unexpected SDK worker command response")
        except (OSError, ValueError, RuntimeError) as error:
            self._fail(error)
            raise RuntimeError(self.error) from error
        if not reply["ok"]:
            raise RuntimeError(reply.get("error", f"SDK worker failed to {command}"))

    def activate(self):
        self._request("activate")

    def StopMove(self):
        self._request("stop")

    def Move(self, vx, vy, vyaw):
        self._request("move", vx=vx, vy=vy, vyaw=vyaw)

    def StandDown(self):
        self._request("stand_down")

    def close(self):
        try:
            if self.healthy:
                self._request("shutdown")
        finally:
            self._close_process()

    def _close_process(self):
        if self._closed:
            return
        self._closed = True
        process = self._process
        if process is None:
            return
        try:
            process.stdin.close()
        except OSError:
            pass
        try:
            process.wait(timeout=0.2)
        except subprocess.TimeoutExpired:
            # EOF lets a responsive worker stop. SIGTERM also interrupts blocked I/O.
            process.terminate()
            try:
                process.wait(timeout=0.3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        if self._reader is not None:
            self._reader.join()
        process.stdout.close()


class Go2SafetyController:
    """Serialize commands and require explicit rearm after an E-stop or fault."""

    def __init__(self, adapter: SportAdapter, *, max_vx_mps=VELOCITY_LIMITS[0],
                 max_vy_mps=VELOCITY_LIMITS[1], max_vyaw_rps=VELOCITY_LIMITS[2],
                 cmd_timeout_s=COMMAND_TIMEOUT_S, stand_down_on_shutdown=False, clock=time.monotonic):
        self.limits = tuple(float(value) for value in (max_vx_mps, max_vy_mps, max_vyaw_rps))
        self.cmd_timeout_s = float(cmd_timeout_s)
        if not all(0 < limit <= cap for limit, cap in zip(self.limits, VELOCITY_LIMITS)):
            raise ValueError(f"Velocity limits must be positive and at most {VELOCITY_LIMITS}")
        if not 0 < self.cmd_timeout_s <= COMMAND_TIMEOUT_S:
            raise ValueError(f"Command timeout must be in (0, {COMMAND_TIMEOUT_S}]")
        self.adapter = adapter
        self.stand_down_on_shutdown = stand_down_on_shutdown
        self.clock = clock
        self.armed = False
        self.estop_engaged = False
        self.closed = False
        self.last_cmd_time = None
        self.last_error = ""
        self._watchdog_stopped = False
        self._lock = threading.RLock()

    def _call(self, method, *args):
        result = getattr(self.adapter, method)(*args)
        if result is not None and result != 0:
            raise RuntimeError(f"{method} returned error {result}")

    def _stop(self):
        try:
            self._call("StopMove")
            return True
        except Exception as error:
            self.armed = False
            detail = f"StopMove failed ({error})"
            self.last_error = f"{self.last_error}. {detail}" if self.last_error else detail
            return False

    def _fault(self, reason):
        self.armed = False
        self.last_cmd_time = None
        self.last_error = reason
        self._stop()
        return False

    def activate(self):
        with self._lock:
            if self.closed or self.estop_engaged:
                return False
            self.armed = False
            try:
                now = self._time()
                self._call("activate")
            except Exception as error:
                return self._fault(f"Activation failed ({error})")
            self.armed = True
            self.last_error = ""
            self.last_cmd_time = now
            self._watchdog_stopped = False
            return True

    def _time(self):
        now = float(self.clock())
        if not math.isfinite(now) or (self.last_cmd_time is not None and now < self.last_cmd_time):
            raise ValueError("Invalid or regressed monotonic clock")
        return now

    def command_velocity(self, vx, vy, vyaw):
        with self._lock:
            if self.closed or self.estop_engaged or not self.armed:
                return False
            try:
                now = self._time()
                velocity = clamp_velocity((vx, vy, vyaw), self.limits)
                if any(velocity):
                    self._call("Move", *velocity)
                else:
                    self._call("StopMove")
            except Exception as error:
                return self._fault(f"Command failed ({error})")
            self.last_cmd_time = now
            self._watchdog_stopped = False
            return True

    def watchdog(self):
        with self._lock:
            if self.closed or not self.armed:
                return False
            if not self.adapter.healthy:
                self._fault("Sport adapter became unavailable")
                return True
            try:
                now = self._time()
            except (ValueError, TypeError, OverflowError) as error:
                self._fault(str(error))
                return True
            if not self._watchdog_stopped and now - self.last_cmd_time >= self.cmd_timeout_s:
                self._watchdog_stopped = self._stop()
                return True
            return False

    def set_estop(self, engaged):
        with self._lock:
            if self.closed:
                return False
            self.estop_engaged = bool(engaged)
            self.armed = False
            self.last_cmd_time = None
            return self._stop()

    def shutdown(self):
        with self._lock:
            if self.closed:
                return True
            self.closed = True
            self.armed = False
            self.last_cmd_time = None
            okay = self._stop()
            try:
                if self.stand_down_on_shutdown:
                    self._call("StandDown")
            except Exception as error:
                self.last_error = f"StandDown failed ({error})"
                okay = False
            finally:
                try:
                    self.adapter.close()
                except Exception as error:
                    self.last_error = f"Adapter shutdown failed ({error})"
                    okay = False
            return okay


try:
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.clock import Clock, ClockType
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from std_msgs.msg import Bool, String
    from std_srvs.srv import Trigger
except ImportError:
    rclpy = None
    Node = object


class Go2SportBridgeNode(Node):
    def __init__(self):
        super().__init__("go2_sport_bridge")

        def parameter(name, default):
            return self.declare_parameter(name, default).value

        self._kind = parameter("adapter", "mock")
        limits = {
            "max_vx_mps": parameter("max_vx_mps", VELOCITY_LIMITS[0]),
            "max_vy_mps": parameter("max_vy_mps", VELOCITY_LIMITS[1]),
            "max_vyaw_rps": parameter("max_vyaw_rps", VELOCITY_LIMITS[2]),
            "cmd_timeout_s": parameter("cmd_timeout_s", COMMAND_TIMEOUT_S),
            "stand_down_on_shutdown": parameter("stand_down_on_shutdown", False),
        }
        interface = parameter("network_interface", "eth10")
        domain_id = parameter("sdk_domain_id", 0)
        rate = parameter("control_rate_hz", 20.0)
        if not math.isfinite(rate) or rate <= 0:
            raise ValueError("control_rate_hz must be finite and positive")
        if self._kind == "mock":
            adapter = MockSportAdapter()
        elif self._kind == "unitree":
            adapter = SubprocessSportAdapter(interface, domain_id, cmd_timeout_s=limits["cmd_timeout_s"])
        else:
            raise ValueError(f"Unknown SportClient adapter {self._kind!r}")
        try:
            self.controller = Go2SafetyController(adapter, **limits)
        except Exception:
            adapter.close()
            raise
        if not adapter.healthy:
            self.controller.last_error = adapter.error
            self.get_logger().error(self.controller.last_error)

        self.create_subscription(Twist, parameter("cmd_vel_topic", "/cmd_vel"), self._on_twist, 1)
        self.create_subscription(Bool, parameter("estop_topic", "/go2_nav/estop"), self._on_estop, 10)
        self.create_service(Trigger, parameter("rearm_service", "/go2_nav/rearm"), self._on_rearm)
        self._status = self.create_publisher(String, "/go2_nav/bridge_status", 1)
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0 / rate, self.controller.watchdog, clock=self._steady_clock)
        self.create_timer(0.5, self._publish_status, clock=self._steady_clock)
        self.context.on_shutdown(self.controller.shutdown)

    def _on_twist(self, message):
        self.controller.command_velocity(message.linear.x, message.linear.y, message.angular.z)

    def _on_estop(self, message):
        self.controller.set_estop(message.data)
        self.get_logger().info("E-stop engaged" if message.data else "E-stop cleared. Explicit rearm required.")

    def _on_rearm(self, _request, response):
        response.success = self.controller.activate()
        if response.success:
            response.message = "Armed with StopMove and BalanceStand"
        elif self.controller.estop_engaged:
            response.message = "E-stop is engaged"
        else:
            response.message = self.controller.last_error or "Bridge is closed"
        return response

    def _publish_status(self):
        controller = self.controller
        worker_healthy = controller.adapter.healthy
        last_error = controller.last_error
        if self._kind == "unitree" and not worker_healthy and not last_error:
            last_error = controller.adapter.error
        self._status.publish(String(data=json.dumps({
            "adapter": self._kind,
            "armed": controller.armed,
            "estop_engaged": controller.estop_engaged,
            "worker_healthy": worker_healthy,
            "last_error": last_error,
        }, separators=(",", ":"))))

    def destroy_node(self):
        self.controller.shutdown()
        return super().destroy_node()


def main(args=None):
    if rclpy is None:
        raise RuntimeError("Source ROS 2 Humble before starting the sport bridge")
    rclpy.init(args=args)
    node = None
    try:
        node = Go2SportBridgeNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
