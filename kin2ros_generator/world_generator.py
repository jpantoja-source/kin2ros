"""
kin2ros_generator.world_generator
=================================

Generates, from ONE geometric specification, the two artifacts that must agree
for Nav2 to work in simulation:

    - worlds/kin2ros_world.sdf     (what Gazebo simulates and the LiDAR sees)
    - maps/kin2ros_map.yaml + .pgm (what map_server / AMCL / the static layer use)

Why this module exists
----------------------
An empty ground plane gives the LiDAR nothing to hit, so AMCL cannot localise
and the global costmap has no static layer to plan against. Generating the SDF
and the occupancy grid from the same list of rectangles guarantees by
construction that the map is a faithful rasterisation of the simulated world
(the same argument as Proposition 2 for the TF tree).

The room is deliberately asymmetric (10 x 8 m with off-centre obstacles) so the
likelihood field has no symmetric ambiguity, and the robot spawn area (origin)
is kept free.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Tuple

# (cx, cy, size_x, size_y)  [m]
Rect = Tuple[float, float, float, float]

MAP_BASENAME = "kin2ros_map"
WORLD_FILENAME = "kin2ros_world.sdf"

FREE, OCCUPIED, UNKNOWN = 254, 0, 205


@dataclass
class WorldSpec:
    room_x: float = 10.0            # interior length [m]
    room_y: float = 8.0             # interior width  [m]
    wall_thickness: float = 0.2
    wall_height: float = 1.0        # must exceed the LiDAR mounting height
    obstacle_height: float = 1.0
    margin: float = 1.0             # unknown border around the room in the map
    resolution: float = 0.05        # [m/cell]
    obstacles: List[Rect] = field(default_factory=lambda: [
        (2.0, 1.5, 0.6, 0.6),
        (-2.0, -1.5, 0.8, 0.5),
        (1.5, -2.5, 0.5, 0.5),
        (-2.5, 2.5, 0.6, 1.0),
    ])

    # ----- derived geometry ------------------------------------------------
    def walls(self) -> List[Rect]:
        hx, hy, t = self.room_x / 2.0, self.room_y / 2.0, self.wall_thickness
        return [
            (0.0, -(hy + t / 2.0), self.room_x + 2 * t, t),   # south
            (0.0, +(hy + t / 2.0), self.room_x + 2 * t, t),   # north
            (-(hx + t / 2.0), 0.0, t, self.room_y),            # west
            (+(hx + t / 2.0), 0.0, t, self.room_y),            # east
        ]

    def validate(self) -> None:
        hx, hy = self.room_x / 2.0, self.room_y / 2.0
        for cx, cy, sx, sy in self.obstacles:
            if abs(cx) + sx / 2 > hx or abs(cy) + sy / 2 > hy:
                raise ValueError("obstacle lies outside the room")
            # keep the spawn pose free: no obstacle within SPAWN_CLEARANCE
            # of the origin along either axis
            if abs(cx) - sx / 2 < SPAWN_CLEARANCE and abs(cy) - sy / 2 < SPAWN_CLEARANCE:
                raise ValueError("obstacle overlaps the robot spawn area")


# Half side [m] of the square around the spawn pose that obstacles must leave
# free. The generator also requires the circumscribed radius of the footprint
# to be smaller, so that the robot is spawned without contact.
SPAWN_CLEARANCE = 0.8

# =========================================================================
# SDF
# =========================================================================

_WORLD_HEAD = """<?xml version="1.0" ?>
<sdf version="1.6">
  <world name="kin2ros_world">

    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin
      filename="gz-sim-physics-system"
      name="gz::sim::systems::Physics">
    </plugin>

    <plugin
      filename="gz-sim-sensors-system"
      name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <plugin
      filename="gz-sim-user-commands-system"
      name="gz::sim::systems::UserCommands">
    </plugin>

    <plugin
      filename="gz-sim-scene-broadcaster-system"
      name="gz::sim::systems::SceneBroadcaster">
    </plugin>

    <light type="directional" name="sun">
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>100 100</size>
            </plane>
          </geometry>
        </collision>
        <visual name="visual">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>100 100</size>
            </plane>
          </geometry>
          <material>
            <ambient>0.8 0.8 0.8 1</ambient>
            <diffuse>0.8 0.8 0.8 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
"""

_BOX = """
    <model name="{name}">
      <static>true</static>
      <pose>{cx} {cy} {cz} 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>{sx} {sy} {h}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{sx} {sy} {h}</size></box></geometry>
          <material>
            <ambient>{c} {c} {c} 1</ambient>
            <diffuse>{c} {c} {c} 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
"""

_WORLD_TAIL = """
  </world>
</sdf>
"""


def generate_world_sdf(spec: WorldSpec) -> str:
    spec.validate()
    parts = [_WORLD_HEAD]
    for i, (cx, cy, sx, sy) in enumerate(spec.walls()):
        parts.append(_BOX.format(name=f"wall_{i}", cx=cx, cy=cy,
                                 cz=spec.wall_height / 2.0, sx=sx, sy=sy,
                                 h=spec.wall_height, c=0.55))
    for i, (cx, cy, sx, sy) in enumerate(spec.obstacles):
        parts.append(_BOX.format(name=f"obstacle_{i}", cx=cx, cy=cy,
                                 cz=spec.obstacle_height / 2.0, sx=sx, sy=sy,
                                 h=spec.obstacle_height, c=0.35))
    parts.append(_WORLD_TAIL)
    return "".join(parts)


# =========================================================================
# Occupancy grid (PGM + map_server YAML)
# =========================================================================

def _grid_geometry(spec: WorldSpec):
    half_x = spec.room_x / 2.0 + spec.wall_thickness + spec.margin
    half_y = spec.room_y / 2.0 + spec.wall_thickness + spec.margin
    width = int(math.ceil(2 * half_x / spec.resolution))
    height = int(math.ceil(2 * half_y / spec.resolution))
    origin = (-half_x, -half_y)
    return width, height, origin


def _fill(grid: bytearray, width: int, height: int, origin, res: float,
          rect: Rect, value: int) -> None:
    """Fill a world-frame rectangle into the image (row 0 = max y)."""
    cx, cy, sx, sy = rect
    ox, oy = origin
    i0 = max(0, int(math.floor((cx - sx / 2 - ox) / res + 1e-9)))
    i1 = min(width, int(math.ceil((cx + sx / 2 - ox) / res - 1e-9)))
    j_lo = max(0, int(math.floor((cy - sy / 2 - oy) / res + 1e-9)))
    j_hi = min(height, int(math.ceil((cy + sy / 2 - oy) / res - 1e-9)))
    if i1 <= i0:
        return
    patch = bytes([value]) * (i1 - i0)
    for j in range(j_lo, j_hi):
        row = height - 1 - j
        grid[row * width + i0: row * width + i1] = patch


def generate_map(spec: WorldSpec, name: str = MAP_BASENAME):
    """Returns (yaml_text, pgm_bytes) rasterised from the same spec as the SDF."""
    spec.validate()
    width, height, origin = _grid_geometry(spec)
    res = spec.resolution

    grid = bytearray([UNKNOWN]) * (width * height)
    _fill(grid, width, height, origin, res,
          (0.0, 0.0, spec.room_x, spec.room_y), FREE)
    for r in spec.walls() + list(spec.obstacles):
        _fill(grid, width, height, origin, res, r, OCCUPIED)

    pgm = f"P5\n{width} {height}\n255\n".encode("ascii") + bytes(grid)
    yaml_text = (
        f"image: {name}.pgm\n"
        "mode: trinary\n"
        f"resolution: {res}\n"
        f"origin: [{origin[0]:.4f}, {origin[1]:.4f}, 0.0]\n"
        "negate: 0\n"
        "occupied_thresh: 0.65\n"
        "free_thresh: 0.25\n"
    )
    return yaml_text, pgm
