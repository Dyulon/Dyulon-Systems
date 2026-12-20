import csv
import math
from pathlib import Path
import time

from MAVProxy.modules.lib import mp_module


class HoverHeading(mp_module.MPModule):
    def __init__(self, mpstate):
        super().__init__(mpstate, "hover_heading", "SITL hover heading test")
        self.target = None
        self.sample = None
        self.yaw_pwm = None
        self.target_log = Path.cwd() / "hover_heading_targets.csv"
        self.add_command("hoverheading", self.command, "hoverheading DEGREES | stop")

    def mavlink_packet(self, msg):
        if (msg.get_type() == "ATTITUDE"
                and self.settings.target_system in (0, msg.get_srcSystem())):
            self.sample = (
                time.monotonic(),
                math.degrees(msg.yaw),
                math.degrees(msg.yawspeed),
                msg.time_boot_ms,
            )

    def set_yaw(self, pwm):
        if pwm != self.yaw_pwm:
            self.module("rc").set_override_chan(3, pwm)
            self.yaw_pwm = pwm

    def stop(self):
        if self.target is not None:
            self.target = None
            self.set_yaw(1500)

    def unload(self):
        self.stop()

    def command(self, args):
        if args == ["stop"]:
            self.stop()
            return
        try:
            target, = map(float, args)
        except ValueError:
            print("Usage: hoverheading DEGREES | stop")
            return
        if not 0 <= target < 360:
            print("Use a heading from 0 up to 360 degrees.")
            return
        if self.master.flightmode != "QLOITER" or not self.master.motors_armed():
            print("Use only after settling in armed SITL QLOITER.")
            return
        sample = self.sample
        if sample is None or time.monotonic() - sample[0] > 0.5:
            print("Waiting for fresh ATTITUDE telemetry.")
            return
        self.target = target
        self.yaw_pwm = None
        boot_ms = sample[3]
        self.record_target(boot_ms, target)
        print(f"Hover heading target: {target:.1f} deg (boot {boot_ms} ms)")

    def record_target(self, boot_ms, target):
        try:
            with self.target_log.open("a", encoding="utf-8", newline="") as stream:
                writer = csv.writer(stream)
                if stream.tell() == 0:
                    writer.writerow(("time_boot_ms", "heading_target_deg"))
                writer.writerow((boot_ms, target))
        except OSError as exc:
            print(f"Could not log hover heading target to {self.target_log}: {exc}")

    def idle_task(self):
        if self.target is None:
            return
        if (self.master.flightmode != "QLOITER" or not self.master.motors_armed()
                or time.monotonic() - self.sample[0] > 0.5):
            self.stop()
            return
        _, yaw, rate, _ = self.sample
        error = (self.target - yaw + 180) % 360 - 180
        demand = 3 * error - rate
        deadzone = int(self.get_mav_param("RC4_DZ", 30))
        offset = min(140, deadzone + round(abs(demand)))
        pwm = 1500
        if abs(demand) >= 6:
            pwm += round(math.copysign(offset, demand))
        self.set_yaw(pwm)


def init(mpstate):
    return HoverHeading(mpstate)
