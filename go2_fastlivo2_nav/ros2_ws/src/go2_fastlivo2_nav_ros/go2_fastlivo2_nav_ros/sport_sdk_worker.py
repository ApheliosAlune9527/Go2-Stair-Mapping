"""Run Unitree SportClient in an isolated process with a JSON-lines protocol."""

import argparse
import json
import math
import os
import signal
import sys
import threading
import time

VELOCITY_LIMITS = (0.25, 0.15, 0.45)
COMMAND_TIMEOUT_S = 0.35


def clamp_velocity(velocity, limits=VELOCITY_LIMITS):
    velocity = tuple(float(value) for value in velocity)
    if len(velocity) != 3 or not all(math.isfinite(value) for value in velocity):
        raise ValueError("Expected three finite velocity components")
    return tuple(max(-limit, min(limit, value)) for value, limit in zip(velocity, limits))


def call_sport(client, method, *args):
    result = getattr(client, method)(*args)
    if result is not None and result != 0:
        raise RuntimeError(f"{method} returned SDK error {result}")


def activate_sport(client):
    call_sport(client, "StopMove")
    call_sport(client, "BalanceStand")


class SportSession:
    def __init__(self, client, cmd_timeout_s):
        self.client = client
        self.cmd_timeout_s = cmd_timeout_s
        self.armed = False
        self._move_deadline = None
        self._lock = threading.Lock()
        self._finished = threading.Event()
        self._watchdog = threading.Thread(target=self._watch_moves, daemon=True)
        self._watchdog.start()

    def execute(self, command, payload):
        with self._lock:
            if command == "activate":
                self.armed = False
                self._move_deadline = None
                activate_sport(self.client)
                self.armed = True
            elif command == "move":
                if not self.armed:
                    raise RuntimeError("Activate the SDK worker before moving")
                velocity = clamp_velocity((payload["vx"], payload["vy"], payload["vyaw"]))
                self._move_deadline = time.monotonic() + self.cmd_timeout_s
                call_sport(self.client, "Move", *velocity)
            elif command in ("stop", "shutdown"):
                call_sport(self.client, "StopMove")
                self._move_deadline = None
            elif command == "stand_down":
                self.armed = False
                call_sport(self.client, "StopMove")
                self._move_deadline = None
                call_sport(self.client, "StandDown")
            else:
                raise ValueError(f"Unknown SDK worker command {command!r}")

    def _watch_moves(self):
        # The SDK still stops stale moves if its parent stalls with stdin open.
        while not self._finished.wait(0.02):
            with self._lock:
                if self._move_deadline is None or time.monotonic() < self._move_deadline:
                    continue
                self._move_deadline = None
                try:
                    call_sport(self.client, "StopMove")
                except Exception as error:
                    self.armed = False
                    print(f"SDK watchdog stop failed ({error})", file=sys.stderr)

    def disarm(self):
        with self._lock:
            self.armed = False
            self._move_deadline = None
            try:
                call_sport(self.client, "StopMove")
            except Exception as error:
                print(f"SDK stop failed ({error})", file=sys.stderr)

    def close(self, stopped=False):
        self._finished.set()
        self._watchdog.join()
        if not stopped:
            self.disarm()


def send_status(output, **status):
    print(json.dumps(status, separators=(",", ":"), allow_nan=False), file=output, flush=True)


def serve(client, cmd_timeout_s, input_stream, output):
    session = SportSession(client, cmd_timeout_s)
    stopped = False
    try:
        send_status(output, status="ready", ok=True)
        for line in input_stream:
            command = None
            try:
                payload = json.loads(line)
                command = payload["command"]
                session.execute(command, payload)
            except Exception as error:
                session.disarm()
                send_status(output, command=command, ok=False, error=str(error))
            else:
                stopped = command == "shutdown"
                send_status(output, command=command, ok=True)
                if stopped:
                    return
    finally:
        session.close(stopped)


def create_client(domain_id, network_interface, rpc_timeout_s):
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    from unitree_sdk2py.go2.sport.sport_client import SportClient

    # The SDK names the positional arguments id and networkInterface.
    ChannelFactoryInitialize(domain_id, network_interface)
    client = SportClient()
    client.SetTimeout(rpc_timeout_s)
    client.Init()
    return client


def _exit_on_signal(signum, _frame):
    # Unwind serve() on the main thread so its shutdown path calls StopMove.
    raise SystemExit(128 + signum)


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--domain-id", type=int, default=0)
    parser.add_argument("--network-interface", default="eth10")
    parser.add_argument("--rpc-timeout-s", type=float, default=0.1)
    parser.add_argument("--cmd-timeout-s", type=float, default=COMMAND_TIMEOUT_S)
    options = parser.parse_args(args)
    if not math.isfinite(options.rpc_timeout_s) or options.rpc_timeout_s <= 0:
        parser.error("--rpc-timeout-s must be finite and positive")
    if not 0 < options.cmd_timeout_s <= COMMAND_TIMEOUT_S:
        parser.error(f"--cmd-timeout-s must be in (0, {COMMAND_TIMEOUT_S}]")

    os.environ.pop("CYCLONEDDS_URI", None)
    signal.signal(signal.SIGINT, _exit_on_signal)
    signal.signal(signal.SIGTERM, _exit_on_signal)
    # Reserve the original stdout descriptor for JSON, even if the SDK logs to fd 1.
    with os.fdopen(os.dup(sys.stdout.fileno()), "w", encoding="utf-8", buffering=1) as output:
        os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
        try:
            client = create_client(options.domain_id, options.network_interface, options.rpc_timeout_s)
        except Exception as error:
            send_status(output, status="ready", ok=False, error=str(error))
            return 1
        try:
            serve(client, options.cmd_timeout_s, sys.stdin, output)
        except BrokenPipeError:
            return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
