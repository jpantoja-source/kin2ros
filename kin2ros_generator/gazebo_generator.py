from __future__ import annotations

from .kinematics import KinematicConfig

# ---------------------------------------------------------------------
# LiDAR constants shared with nav2_generator.py (single source of truth)
# ---------------------------------------------------------------------
LIDAR_FRAME = "laser_link"
SCAN_TOPIC = "/scan"
LIDAR_RANGE_MIN = 0.12      # [m]
LIDAR_RANGE_MAX = 8.0       # [m]
LIDAR_SAMPLES = 720
LIDAR_RATE_HZ = 10


# ============================================================
# WHEEL FRICTION PARAMETERS
# ============================================================

_FRICTION_ISOTROPIC = """  <gazebo reference="{n}_wheel">
    <mu1>1.0</mu1>
    <mu2>1.0</mu2>
  </gazebo>
"""

_FRICTION_HUB_RECESSED = """  <gazebo reference="{n}_wheel">
    <mu1>0.05</mu1>
    <mu2>0.05</mu2>
  </gazebo>
"""

_FRICTION_ROLLER = """  <gazebo reference="{n}_roller{i}_link">
    <mu1>0.9</mu1>
    <mu2>0.9</mu2>
  </gazebo>
"""

_FRICTION_CASTOR = """  <gazebo reference="{n}_wheel">
    <mu1>0.05</mu1>
    <mu2>0.05</mu2>
  </gazebo>
"""


# ============================================================
# CHASSIS
# ============================================================

_CHASSIS_MATERIAL = """  <gazebo reference="base_link">
  </gazebo>
"""


# ============================================================
# GPU LIDAR SENSOR
# ============================================================

_LIDAR_SENSOR = """
  <gazebo reference="{frame}">

    <sensor name="lidar" type="gpu_lidar">

      <topic>{topic}</topic>

      <!-- Without this tag Gazebo stamps the scan with the frame
           "<model>/<link>/<sensor>", which does not exist in TF and makes
           AMCL and the costmap obstacle layer drop every scan. -->
      <gz_frame_id>{frame}</gz_frame_id>

      <update_rate>{rate}</update_rate>
      <always_on>true</always_on>
      <visualize>true</visualize>

      <lidar>

        <scan>
          <horizontal>
            <samples>{samples}</samples>
            <resolution>1</resolution>
            <min_angle>-3.14159265</min_angle>
            <max_angle>3.14159265</max_angle>
          </horizontal>
        </scan>

        <range>
          <min>{rmin}</min>
          <max>{rmax}</max>
          <resolution>0.01</resolution>
        </range>

      </lidar>

    </sensor>

  </gazebo>
"""


# ============================================================
# SPAWN INFORMATION
# ============================================================

_SPAWN_SNIPPET = """<!-- spawn: ros2 run ros_gz_sim create -topic robot_description -name {name} -z 0.2 -->
"""


# ============================================================
# MAIN GAZEBO GENERATOR
# ============================================================

def generate_gazebo_snippet(cfg: KinematicConfig) -> str:
    """
    Generates Gazebo-specific URDF extensions.

    Includes:
      - Wheel friction parameters.
      - Chassis Gazebo reference.
      - GPU LiDAR sensor for Gazebo Harmonic.
      - Spawn information.
    """

    parts = [_CHASSIS_MATERIAL]

    # --------------------------------------------------------
    # Wheel friction
    # --------------------------------------------------------

    for w in cfg.wheels:

        if w.wheel_type == "castor":

            parts.append(
                _FRICTION_CASTOR.format(n=w.name)
            )

        elif w.is_roller:

            parts.append(
                _FRICTION_HUB_RECESSED.format(n=w.name)
            )

            for i in range(1, max(3, w.num_rollers) + 1):

                parts.append(
                    _FRICTION_ROLLER.format(
                        n=w.name,
                        i=i
                    )
                )

        else:

            parts.append(
                _FRICTION_ISOTROPIC.format(n=w.name)
            )

    # --------------------------------------------------------
    # GPU LiDAR
    # --------------------------------------------------------

    parts.append(
        _LIDAR_SENSOR.format(
            frame=LIDAR_FRAME,
            topic=SCAN_TOPIC,
            rate=LIDAR_RATE_HZ,
            samples=LIDAR_SAMPLES,
            rmin=LIDAR_RANGE_MIN,
            rmax=LIDAR_RANGE_MAX,
        )
    )

    # --------------------------------------------------------
    # Spawn information
    # --------------------------------------------------------

    parts.append(
        _SPAWN_SNIPPET.format(name=cfg.name)
    )

    return "".join(parts)
