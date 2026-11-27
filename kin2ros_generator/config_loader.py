"""
kin2ros_generator.config_loader
================================
Parses a Kin2ROS wheel-configuration YAML file into a KinematicConfig
(Definition 3) and checks membership in D_K (Definition 4). This is the
f1 map (geometry extraction) referenced in Algorithm 9.
"""
from __future__ import annotations
import math
from pathlib import Path
from typing import Union

import yaml

from .kinematics import Wheel, KinematicConfig


def load_config(path: Union[str, Path]) -> KinematicConfig:
    path = Path(path)
    with open(path, "r") as f:
        data = yaml.safe_load(f)

    wheels = []
    for w in data["wheels"]:
        # Legacy configs may still carry a separate 'theta_deg' (the old
        # model's fixed-mounting angle, folded away in the current paper's
        # Definition 1). Since it was always evaluated additively with
        # beta_deg anyway, fold it in here rather than silently dropping it
        # if an older config file still sets it.
        theta_deg_legacy = float(w.get("theta_deg", 0.0))
        beta_deg = float(w.get("beta_deg", 0.0))
        # alpha_deg is the new name for the roller offset angle; accept the
        # old 'roller_angle_deg' key as an alias so existing configs still
        # work without a rename.
        alpha_deg = w.get("alpha_deg", w.get("roller_angle_deg", 45.0))
        wheels.append(
            Wheel(
                name=w["name"],
                x=float(w["x"]),
                y=float(w["y"]),
                radius=float(w["radius"]),
                wheel_type=w["type"],
                beta=math.radians(theta_deg_legacy + beta_deg),
                steer_actuated=bool(w.get("steer_actuated", False)),
                steering_group=w.get("steering_group", None),
                alpha=math.radians(float(alpha_deg)),
                num_rollers=int(w.get("num_rollers", 9)),
            )
        )

    cfg = KinematicConfig(
        name=data["robot_name"],
        wheels=wheels,
        chassis=data.get("chassis", {}),
        navigation_frame=data.get("navigation_frame", None),
        reversing=data.get("reversing", None),
        body_color=(tuple(data["body_color"])
                    if data.get("body_color") is not None else None),
    )
    cfg.validate()  # Definition 4: raises if K is not in D_K

    # Any 2-wheel steering_group (Ackermann) needs its outer-wheel angle
    # derived from the inner one to floating-point precision -- a hand-typed
    # YAML value can't match Eq. (10) closely enough for rank(J_perp) to see
    # the intended deficiency (see apply_ackermann_linkage's docstring).
    # Doing this once, here, means every caller (cli.py, the benchmarks,
    # generate_package) sees an already-consistent config and none of them
    # has to remember to call it themselves.
    if any(w.wheel_type == "steerable" and w.steering_group for w in cfg.wheels):
        cfg.apply_ackermann_linkage()
        cfg.validate()  # the round-trip condition depends on the linkage

    return cfg


def set_beta_deg(cfg: KinematicConfig, betas_deg) -> KinematicConfig:
    """Utility for what-if analysis: override every wheel's beta (used to
    probe the neutral vs. generic swerve configuration in test_kinematics.py)."""
    for w, b in zip(cfg.wheels, betas_deg):
        w.beta = math.radians(b)
    return cfg
