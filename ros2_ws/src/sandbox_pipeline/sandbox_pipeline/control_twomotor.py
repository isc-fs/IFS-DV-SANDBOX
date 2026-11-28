"""CONTROL example for the two rear motors: brake with regen only.

    sb-launch sim:=mock powertrain:=true control:=control_twomotor
    sb-score --powertrain all control:=control_twomotor

Same steering as the baseline (pure pursuit). The speed control is what a
two-motor car needs:
  * throttle only, in [-0.2, 1]: positive drives, negative is regen.
    brake stays 0: it is the emergency brake (only when the path / pose is lost).
  * regen brakes gently (max 20 % of the forward torque), so the car must start
    slowing down EARLY. The speed profile looks along the path and, for every
    point, asks "how fast can I go here and still slow down in time?":

      v_corner(s) = sqrt(a_lat / |kappa(s)|)               max speed in the bend at s
      v_now      <= sqrt(v_corner(s)^2 + 2 * a_dec * s)    for every s ahead

Real pipeline equivalent: the curvature-based speed profile of IFS09 control.
"""
from __future__ import annotations

import numpy as np

from sandbox_tools.node_utils import run
from sandbox_tools.powertrain import REGEN_LIMIT

from sandbox_pipeline.control_baseline import ControlBaseline


def curvature(path_body: np.ndarray, step: float = 1.5) -> tuple[np.ndarray, np.ndarray]:
    """Path resampled every `step` m -> (s: distance from the car, |kappa| at s)."""
    seg = np.hypot(*np.diff(path_body, axis=0).T)
    d = np.r_[0.0, np.cumsum(seg)]
    if d[-1] < 3 * step:
        return np.array([0.0]), np.array([0.0])
    s = np.arange(0.0, d[-1], step)
    p = np.column_stack((np.interp(s, d, path_body[:, 0]), np.interp(s, d, path_body[:, 1])))
    a, b, c = p[:-2], p[1:-1], p[2:]
    ab, bc, ac = (np.hypot(*(q - r).T) for q, r in ((b, a), (c, b), (c, a)))
    cross = np.abs((b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (c[:, 0] - a[:, 0]) * (b[:, 1] - a[:, 1]))
    kappa = 2.0 * cross / np.maximum(ab * bc * ac, 1e-9)      # 1 / circumradius
    return s[1:-1], kappa


def target_speed(path_body: np.ndarray, v_max: float, a_lat: float, a_dec: float) -> float:
    """Fastest speed now that still lets regen (a_dec) slow the car for every bend ahead."""
    s, kappa = curvature(path_body)
    v_corner = np.minimum(v_max, np.sqrt(a_lat / np.maximum(kappa, 1e-6)))
    return float(min(v_max, np.min(np.sqrt(v_corner ** 2 + 2.0 * a_dec * s))))


class ControlTwoMotor(ControlBaseline):
    def __init__(self):
        super().__init__()
        self.declare_parameter("v_max", 5.0)      # m/s on the straights
        self.declare_parameter("a_lat", 2.5)      # m/s^2, how hard to take the bends
        self.declare_parameter("a_dec", 1.2)      # m/s^2, regen braking to plan with (< ~1.6 on the mock)
        self.create_timer(3.0, self.check_powertrain)
        self.checked = False

    def check_powertrain(self):
        # Negative throttle is only regen with the powertrain node: tell people who forgot it.
        if self.checked:
            return
        self.checked = True
        if "powertrain" not in self.get_node_names():
            self.get_logger().warning(
                "no powertrain node: negative throttle is ignored, so this car can't slow down. "
                "Run with powertrain:=true.")

    def longitudinal(self, path_body: np.ndarray, speed: float) -> tuple[float, float]:
        p = lambda name: self.get_parameter(name).value  # noqa: E731
        v_target = target_speed(path_body, p("v_max"), p("a_lat"), p("a_dec"))
        throttle = float(np.clip(p("kp_speed") * (v_target - speed), -REGEN_LIMIT, 1.0))
        return throttle, 0.0                      # brake stays 0: it's the emergency brake


def main():
    run(ControlTwoMotor)


if __name__ == "__main__":
    main()
