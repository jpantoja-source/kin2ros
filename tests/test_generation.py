"""Static + numerical tests (no ROS 2 needed). Run: python -m unittest discover -s tests -v"""
import glob, math, os, sys, tempfile, unittest, importlib.util
import yaml
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from kin2ros_generator.config_loader import load_config
from kin2ros_generator.pipeline import generate_package
from kin2ros_generator.validate import validate_package

CONFIGS = sorted(glob.glob(os.path.join(ROOT, "configs", "*.yaml")))
EXPECTED = {  # config -> (kappa, controller)
    "differential": ((2, 0), "diff_drive_controller"),
    "mecanum": ((3, 0), "mecanum_drive_controller"),
    "ackermann": ((1, 1), "ackermann_steering_controller"),
    "heterogeneous": ((2, 0), "kin2ros_pseudoinverse_controller"),
}


class TestGeneration(unittest.TestCase):
    def test_all_configs_generate_and_validate(self):
        self.assertEqual(len(CONFIGS), 4)
        for path in CONFIGS:
            key = os.path.splitext(os.path.basename(path))[0]
            with self.subTest(config=key), tempfile.TemporaryDirectory() as out:
                cfg = load_config(path)
                rep = generate_package(cfg, out)
                self.assertEqual(rep.kappa, EXPECTED[key][0])
                self.assertEqual(rep.controller_family, EXPECTED[key][1])
                res = validate_package(os.path.join(out, f"{cfg.name}_description"))
                failed = {k: m for k, (ok, m) in res["results"].items() if not ok}
                self.assertEqual(res["passed"], res["total"], failed)

    def test_deterministic(self):
        for path in CONFIGS:
            with tempfile.TemporaryDirectory() as a, tempfile.TemporaryDirectory() as b:
                cfg = load_config(path)
                generate_package(cfg, a); generate_package(cfg, b)
                d = f"{cfg.name}_description"
                for f in ("config/controllers.yaml", "config/nav2_params.yaml",
                          f"urdf/{cfg.name}.urdf.xacro"):
                    self.assertEqual(open(os.path.join(a, d, f)).read(),
                                     open(os.path.join(b, d, f)).read())

    def test_no_yaml_anchors(self):
        for path in CONFIGS:
            with tempfile.TemporaryDirectory() as out:
                cfg = load_config(path)
                generate_package(cfg, out)
                txt = open(os.path.join(out, f"{cfg.name}_description/config/controllers.yaml")).read()
                self.assertNotIn("&id", txt)
                self.assertNotIn("*id", txt)


class TestCheckerRobustness(unittest.TestCase):
    """Check V6 reports, never raises, on parameter files written by hand,
    and detects motion models that contradict the platform."""

    def _pkg(self, tmp, config):
        cfg = load_config(os.path.join(ROOT, "configs", config))
        generate_package(cfg, tmp)
        return os.path.join(tmp, f"{cfg.name}_description")

    def _edit(self, pkg, fn):
        path = os.path.join(pkg, "config", "nav2_params.yaml")
        with open(path) as f:
            data = yaml.safe_load(f)
        fn(data)
        with open(path, "w") as f:
            yaml.safe_dump(data, f)

    def test_missing_sections_are_reported(self):
        from kin2ros_generator.validate import check_nav2_consistency
        with tempfile.TemporaryDirectory() as tmp:
            pkg = self._pkg(tmp, "differential.yaml")

            def strip(d):
                d["local_costmap"]["local_costmap"]["ros__parameters"].pop("obstacle_layer")
                d.pop("amcl")
            self._edit(pkg, strip)
            ok, msg = check_nav2_consistency(pkg)
        self.assertFalse(ok)
        self.assertIn("observation source", msg)
        self.assertIn("initial pose", msg)

    def test_motion_model_contradiction_detected(self):
        from kin2ros_generator.validate import check_nav2_consistency
        with tempfile.TemporaryDirectory() as tmp:
            pkg = self._pkg(tmp, "mecanum.yaml")
            self._edit(pkg, lambda d: d["amcl"]["ros__parameters"].__setitem__(
                "robot_model_type", "nav2_amcl::DifferentialMotionModel"))
            ok, msg = check_nav2_consistency(pkg)
        self.assertFalse(ok)
        self.assertIn("lateral mobility", msg)

    def test_misspelled_joint_detected(self):
        from kin2ros_generator.validate import check_joint_crossrefs
        with tempfile.TemporaryDirectory() as tmp:
            pkg = self._pkg(tmp, "differential.yaml")
            path = os.path.join(pkg, "config", "controllers.yaml")
            with open(path) as f:
                data = yaml.safe_load(f)
            data["diff_drive_controller"]["ros__parameters"]["left_wheel_names"] = ["lw"]
            with open(path, "w") as f:
                yaml.safe_dump(data, f)
            urdf = glob.glob(os.path.join(pkg, "urdf", "*.xacro"))[0]
            ok, _ = check_joint_crossrefs(urdf, path)
        self.assertFalse(ok)

    def test_fault_injection_all_detected(self):
        import subprocess
        with tempfile.TemporaryDirectory() as tmp:
            r = subprocess.run([sys.executable, os.path.join(ROOT, "experiments",
                                "fault_injection.py"), "--outdir", tmp],
                               capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn("18/18 faults detected", r.stdout)


class TestRollerAxis(unittest.TestCase):
    """The roller axis makes the angle alpha with the wheel plane."""

    def test_axis_angle_to_wheel_plane(self):
        from kin2ros_generator.kinematics import Wheel
        from kin2ros_generator.urdf_generator import _mecanum_roller_params
        import numpy as np

        def rpy_to_R(r, p, y):
            cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p),
                                      math.sin(p), math.cos(y), math.sin(y))
            return np.array([[cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
                             [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
                             [-sp, cp*sr, cp*cr]])

        for alpha_deg in (0.0, 45.0, -45.0, 30.0):
            w = Wheel("w", 0.0, 0.0, 0.06, "roller", alpha=math.radians(alpha_deg))
            rollers, _ = _mecanum_roller_params(w, 0.04)
            for r in rollers:
                # the roller cylinder spins about its local z axis
                axis = rpy_to_R(r["roll"], r["pitch"], r["yaw"])[:, 2]
                # the wheel spins about y: the wheel plane is x-z
                angle = math.degrees(math.asin(min(1.0, abs(axis[1]))))
                self.assertAlmostEqual(angle, abs(alpha_deg), places=6)
                # and the axis is perpendicular to the radius of the roller
                radial = np.array([r["x"], r["y"], r["z"]])
                self.assertAlmostEqual(float(axis @ radial), 0.0, places=9)


class TestFurtherLayouts(unittest.TestCase):
    """Layouts outside the four case studies."""

    def _gen(self, path):
        cfg = load_config(path)
        with tempfile.TemporaryDirectory() as tmp:
            generate_package(cfg, tmp)
            pkg = os.path.join(tmp, f"{cfg.name}_description")
            res = validate_package(pkg)
            with open(os.path.join(pkg, "config", "controllers.yaml")) as f:
                ctrl = yaml.safe_load(f)
        return cfg, res, ctrl

    def test_three_omni_wheels_use_the_bridge(self):
        cfg, res, ctrl = self._gen(os.path.join(ROOT, "configs", "extra", "omni3.yaml"))
        self.assertEqual(cfg.mobility(), (3, 0))
        self.assertEqual(res["passed"], res["total"])
        self.assertIn("kin2ros_kinematic_bridge", ctrl)

    def test_tricycle_uses_the_steering_library(self):
        cfg, res, ctrl = self._gen(os.path.join(ROOT, "configs", "extra", "tricycle.yaml"))
        self.assertEqual(cfg.mobility(), (1, 1))
        self.assertEqual(res["passed"], res["total"])
        p = ctrl["tricycle_steering_controller"]["ros__parameters"]
        self.assertEqual(p["steering_joints_names"], ["front_steer_joint"])
        self.assertEqual(len(p["traction_joints_names"]), 2)

    def test_steering_plus_mobility_classes_are_rejected(self):
        from kin2ros_generator.kinematics import Wheel, KinematicConfig
        wheels = [Wheel(f"w{i}", x, y, 0.08, "steerable", steer_actuated=True,
                        steering_group=f"g{i}")
                  for i, (x, y) in enumerate([(0.2, 0.2), (0.2, -0.2),
                                              (-0.2, 0.2), (-0.2, -0.2)])]
        cfg = KinematicConfig("swerve", wheels, {"length": 0.5, "width": 0.5})
        self.assertEqual(cfg.mobility(), (1, 2))
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(ValueError):
                generate_package(cfg, tmp)


class TestRoundTripCondition(unittest.TestCase):
    """A configuration with a feasible motion that no wheel measures is rejected."""

    def test_unobservable_motion_rejected(self):
        from kin2ros_generator.kinematics import Wheel, KinematicConfig
        # one roller wheel and two castors: sideways motion is free and no
        # driven wheel rolls in that direction
        wheels = [Wheel("w", 0.0, 0.0, 0.05, "roller", alpha=0.0),
                  Wheel("c1", 0.2, 0.0, 0.03, "castor"),
                  Wheel("c2", -0.2, 0.0, 0.03, "castor")]
        cfg = KinematicConfig("bad", wheels, {"length": 0.5, "width": 0.4})
        with self.assertRaises(ValueError):
            cfg.validate()

    def test_case_studies_satisfy_it(self):
        for path in sorted(glob.glob(os.path.join(ROOT, "configs", "**", "*.yaml"),
                                     recursive=True)):
            load_config(path).validate()


class TestSpinMarker(unittest.TestCase):
    """Conventional wheels carry a visual that shows their rotation."""

    def _wheel_links(self, config):
        import xml.etree.ElementTree as ET
        cfg = load_config(os.path.join(ROOT, "configs", config))
        with tempfile.TemporaryDirectory() as tmp:
            generate_package(cfg, tmp)
            pkg = os.path.join(tmp, f"{cfg.name}_description")
            urdf = glob.glob(os.path.join(pkg, "urdf", "*.xacro"))[0]
            root = ET.parse(urdf).getroot()
        links = {l.get("name"): l for l in root.findall("link")}
        return cfg, links

    @staticmethod
    def _markers(link):
        return [v for v in link.findall("visual")
                if v.find("material").get("name") == "wheel_marker"]

    def test_fixed_and_steerable_wheels_have_one_marker(self):
        for config in ("differential.yaml", "ackermann.yaml", "heterogeneous.yaml"):
            cfg, links = self._wheel_links(config)
            for w in cfg.wheels:
                markers = self._markers(links[f"{w.name}_wheel"])
                expected = 1 if w.wheel_type in ("fixed", "steerable") else 0
                self.assertEqual(len(markers), expected, (config, w.name))

    def test_marker_stays_inside_the_wheel_radius(self):
        cfg, links = self._wheel_links("ackermann.yaml")
        for w in cfg.wheels:
            marker = self._markers(links[f"{w.name}_wheel"])[0]
            length = float(marker.find("geometry/box").get("size").split()[0])
            x = float(marker.find("origin").get("xyz").split()[0])
            self.assertLessEqual(x + length / 2.0, w.radius + 1e-9)

    def test_marker_is_visual_only(self):
        cfg, links = self._wheel_links("differential.yaml")
        for w in cfg.wheels:
            self.assertEqual(len(links[f"{w.name}_wheel"].findall("collision")), 1)
        _, mec = self._wheel_links("mecanum.yaml")
        self.assertFalse(any(self._markers(l) for l in mec.values()
                             if l.find("visual") is not None
                             and l.find("visual/material") is not None))


class TestAppearance(unittest.TestCase):
    """The appearance is visual only and stays inside the chassis box."""

    def _root(self, cfg):
        import xml.etree.ElementTree as ET
        with tempfile.TemporaryDirectory() as tmp:
            generate_package(cfg, tmp)
            urdf = glob.glob(os.path.join(tmp, f"{cfg.name}_description",
                                          "urdf", "*.xacro"))[0]
            return ET.parse(urdf).getroot()

    def test_chassis_visuals_inside_collision_box(self):
        for path in sorted(glob.glob(os.path.join(ROOT, "configs", "*.yaml"))):
            root = self._root(load_config(path))
            base = next(l for l in root.findall("link")
                        if l.get("name") == "base_link")
            L, W, H = (float(v) for v in base.find(
                "collision/geometry/box").get("size").split())
            self.assertEqual(len(base.findall("collision")), 1)
            for vis in base.findall("visual"):
                box = vis.find("geometry/box")
                if box is None:
                    continue
                x, y, z = (float(v) for v in vis.find("origin").get("xyz").split())
                sx, sy, sz = (float(v) for v in box.get("size").split())
                if z - sz / 2 < -H / 2 - 1e-9:
                    continue        # wheel mount, below the chassis
                self.assertLessEqual(abs(x) + sx / 2, L / 2 + 1e-9, path)
                self.assertLessEqual(abs(y) + sy / 2, W / 2 + 1e-9, path)
                self.assertLessEqual(z + sz / 2, H / 2 + 1e-9, path)

    def test_nothing_reaches_the_scan_plane(self):
        root = self._root(load_config(os.path.join(ROOT, "configs", "ackermann.yaml")))
        base = next(l for l in root.findall("link") if l.get("name") == "base_link")
        laser = next(j for j in root.findall("joint") if j.get("name") == "laser_joint")
        scan_z = float(laser.find("origin").get("xyz").split()[2])
        for vis in base.findall("visual"):
            z = float(vis.find("origin").get("xyz").split()[2])
            geo = vis.find("geometry")[0]
            half = (float(geo.get("size").split()[2]) if geo.tag == "box"
                    else float(geo.get("length"))) / 2
            self.assertLess(z + half, scan_z)

    def test_body_color_default_and_override(self):
        from kin2ros_generator.urdf_generator import body_color, BODY_COLORS
        cfg = load_config(os.path.join(ROOT, "configs", "mecanum.yaml"))
        self.assertEqual(body_color(cfg), BODY_COLORS["mecanum_drive_controller"])
        cfg.body_color = (0.1, 0.2, 0.3)
        root = self._root(cfg)
        mat = next(m for m in root.findall("material") if m.get("name") == "body_color")
        self.assertEqual(mat.find("color").get("rgba"), "0.10 0.20 0.30 1.0")
        cfg.body_color = (2, 0, 0)
        with self.assertRaises(ValueError):
            body_color(cfg)


class TestHeterogeneousBridge(unittest.TestCase):
    """Numerical consistency of the generated kinematic bridge (level L2)."""

    def setUp(self):
        self.cfg = load_config(os.path.join(ROOT, "configs", "heterogeneous.yaml"))
        self.out = tempfile.TemporaryDirectory()
        generate_package(self.cfg, self.out.name)
        script = os.path.join(self.out.name, "hetero_bot_description/scripts/kin2ros_kinematic_bridge.py")
        spec = importlib.util.spec_from_file_location("bridge", script)
        self.mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(self.mod)
        import yaml
        y = yaml.safe_load(open(os.path.join(
            self.out.name, "hetero_bot_description/config/controllers.yaml")))
        p = y["kin2ros_kinematic_bridge"]["ros__parameters"]
        n = len(p["wheel_joints"])
        self.k = self.mod.Kinematics(np.array(p["wheel_speed_map"]).reshape(n, 3),
                                     np.array(p["twist_estimator"]).reshape(3, n))

    def tearDown(self):
        self.out.cleanup()

    def test_roundtrip_is_feasible_projection(self):
        # the bridge works in the navigation frame (rear-axle midpoint)
        P = self.cfg.in_navigation_frame().feasible_projection()
        np.testing.assert_allclose(P, np.diag([1.0, 0.0, 1.0]), atol=1e-12)
        rng = np.random.default_rng(0)
        for _ in range(200):
            xi = rng.normal(size=3)
            back = self.k.twist(self.k.wheel_speeds(*xi))
            np.testing.assert_allclose(back, P @ xi, atol=1e-9)

    def test_feasible_twist_is_reproduced_exactly(self):
        v = 0.3; w = 0.6
        xi = np.array([v, 0.0, w])           # differential-drive twist of the navigation frame
        np.testing.assert_allclose(self.k.twist(self.k.wheel_speeds(*xi)), xi, atol=1e-9)

    def test_same_wheel_speeds_as_chassis_frame_model(self):
        """A twist of the navigation frame and the equivalent twist of the
        chassis center ask for the same wheel speeds."""
        ax, ay = self.cfg.navigation_reference()
        self.assertEqual((ax, ay), (-0.25, 0.0))
        W_center = self.cfg.wheel_speed_map()
        for v, w in ((0.3, 0.0), (0.0, 0.8), (0.25, -0.6)):
            xi_nav = np.array([v, 0.0, w])
            # velocity of the chassis center, which sits at (-ax, -ay) in the navigation frame
            xi_center = np.array([v + w * ay, -w * ax, w])
            np.testing.assert_allclose(self.k.wheel_speeds(*xi_nav),
                                       W_center @ xi_center, atol=1e-9)

    def test_dead_reckoning_closed_loop(self):
        xi = np.array([0.3, 0.0, 0.5])
        T, dt = 2 * math.pi / 0.5, 0.01
        for _ in range(int(T / dt)):
            self.k.integrate(self.k.twist(self.k.wheel_speeds(*xi)), dt)
        # a full circle of the navigation frame returns to the start
        self.assertAlmostEqual(self.k.x, 0.0, delta=5e-3)
        self.assertAlmostEqual(self.k.y, 0.0, delta=5e-3)


class TestNavigationFrame(unittest.TestCase):
    def test_default_frames(self):
        expected = {"differential": (0.0, 0.0), "mecanum": (0.0, 0.0),
                    "ackermann": (-0.25, 0.0), "heterogeneous": (-0.25, 0.0)}
        for path in CONFIGS:
            key = os.path.splitext(os.path.basename(path))[0]
            self.assertEqual(load_config(path).navigation_reference(), expected[key], key)

    def test_heterogeneous_package_uses_axle_frame(self):
        import ast, yaml
        cfg = load_config(os.path.join(ROOT, "configs", "heterogeneous.yaml"))
        with tempfile.TemporaryDirectory() as out:
            generate_package(cfg, out)
            pkg = os.path.join(out, f"{cfg.name}_description")
            urdf = open(glob.glob(os.path.join(pkg, "urdf", "*.xacro"))[0]).read()
            self.assertIn('<origin xyz="0.25 0.0 ', urdf)
            nav = yaml.safe_load(open(os.path.join(pkg, "config", "nav2_params.yaml")))
            fp = ast.literal_eval(nav["local_costmap"]["local_costmap"]["ros__parameters"]["footprint"])
            self.assertAlmostEqual(min(x for x, _ in fp), -0.08)
            self.assertAlmostEqual(max(x for x, _ in fp), 0.58)

    def test_chassis_center_is_rejected_for_a_steering_platform(self):
        """The steering controllers integrate the odometry at the traction
        axle, so a package with base_footprint elsewhere must not validate."""
        cfg = load_config(os.path.join(ROOT, "configs", "ackermann.yaml"))
        cfg.navigation_frame = "chassis_center"
        self.assertEqual(cfg.navigation_reference(), (0.0, 0.0))
        with tempfile.TemporaryDirectory() as out:
            generate_package(cfg, out)
            ok, msg = validate_package(os.path.join(
                out, f"{cfg.name}_description"))["results"]["nav2_consistency"]
            self.assertFalse(ok)
            self.assertIn("traction axle", msg)

    def test_invalid_option(self):
        cfg = load_config(os.path.join(ROOT, "configs", "mecanum.yaml"))
        cfg.navigation_frame = "fixed_axle"      # no fixed wheels
        with self.assertRaises(ValueError):
            cfg.navigation_reference()


class TestCarLike(unittest.TestCase):
    """What the planner assumes about the Ackermann vehicle, the URDF and
    the tracking controller provide."""

    @classmethod
    def setUpClass(cls):
        import yaml
        cls.cfg = load_config(os.path.join(ROOT, "configs", "ackermann.yaml"))
        cls.tmp = tempfile.TemporaryDirectory()
        generate_package(cls.cfg, cls.tmp.name)
        cls.pkg = os.path.join(cls.tmp.name, f"{cls.cfg.name}_description")
        cls.nav = yaml.safe_load(open(os.path.join(cls.pkg, "config", "nav2_params.yaml")))
        cls.urdf = open(glob.glob(os.path.join(cls.pkg, "urdf", "*.xacro"))[0]).read()

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_inner_wheel_reaches_the_planner_radius(self):
        import math, re
        from kin2ros_generator.urdf_generator import MAX_STEER_ANGLE
        r_plan = self.nav["planner_server"]["ros__parameters"]["GridBased"]["minimum_turning_radius"]
        l, e = 0.5, 0.2
        self.assertAlmostEqual(r_plan, l / math.tan(MAX_STEER_ANGLE), places=3)
        limits = [float(v) for v in re.findall(
            r'_steer_joint" type="revolute">.*?<limit lower="-([0-9.]+)"', self.urdf, re.S)]
        self.assertEqual(len(limits), 2)
        for lim in limits:
            # inner wheel angle commanded by ackermann_steering_controller at R_min
            phi = math.atan(l / r_plan)
            inner = math.atan2(2 * l * math.sin(phi),
                               2 * l * math.cos(phi) - 2 * e * math.sin(phi))
            self.assertAlmostEqual(lim, inner, places=3)
            self.assertGreater(lim, MAX_STEER_ANGLE)

    def test_frame_and_footprint(self):
        import ast
        self.assertIn('<origin xyz="0.25 0.0 ', self.urdf)   # base_footprint -> base_link
        fp = ast.literal_eval(
            self.nav["local_costmap"]["local_costmap"]["ros__parameters"]["footprint"])
        # rear wheels behind the axle, steered front wheels bounded by the
        # circle their corners sweep
        self.assertAlmostEqual(min(x for x, _ in fp), -0.08)
        self.assertAlmostEqual(max(x for x, _ in fp), 0.5825)
        self.assertAlmostEqual(max(y for _, y in fp), 0.2825)

    def test_tracking_controller(self):
        server = self.nav["controller_server"]["ros__parameters"]
        # position and heading are checked together (no in-place rotation)
        self.assertFalse(server["general_goal_checker"]["stateful"])
        self.assertEqual(server["controller_plugins"], ["FollowPath", "FollowPathReversing"])
        for name, reverses in (("FollowPath", False), ("FollowPathReversing", True)):
            rpp = server[name]
            self.assertFalse(rpp["use_rotate_to_heading"])
            self.assertEqual(rpp["allow_reversing"], reverses)
            self.assertTrue(rpp["use_fixed_curvature_lookahead"])
            self.assertTrue(rpp["interpolate_curvature_after_goal"])
            self.assertAlmostEqual(rpp["curvature_lookahead_dist"],
                                   0.5 * rpp["regulated_linear_scaling_min_radius"], places=2)
        grid = self.nav["planner_server"]["ros__parameters"]["GridBased"]
        self.assertEqual(grid["motion_model_for_search"], "DUBIN")
        self.assertGreaterEqual(grid["analytic_expansion_max_length"],
                                4 * grid["minimum_turning_radius"])

    def test_reversing_planner_is_a_second_server(self):
        """Forward (Dubins) and reversing (Reeds-Shepp) plans come from two
        planner servers: SmacPlannerHybrid cannot hold both models in one
        process. The second one differs only in the motion model."""
        first = self.nav["planner_server"]["ros__parameters"]
        second = self.nav["reversing"]["planner_server"]["ros__parameters"]
        for server in (first, second):
            self.assertEqual(server["planner_plugins"], ["GridBased"])
        self.assertEqual(second["GridBased"]["motion_model_for_search"], "REEDS_SHEPP")
        self.assertEqual({k: v for k, v in first["GridBased"].items() if k != "motion_model_for_search"},
                         {k: v for k, v in second["GridBased"].items() if k != "motion_model_for_search"})
        costmap = self.nav["reversing"]["global_costmap"]["global_costmap"]["ros__parameters"]
        main = self.nav["global_costmap"]["global_costmap"]["ros__parameters"]
        self.assertEqual(costmap["footprint"], main["footprint"])
        self.assertEqual(costmap["static_layer"]["map_topic"], "/map")
        launch = open(os.path.join(self.pkg, "launch", "navigation.launch.py")).read()
        self.assertEqual(launch.count('namespace="reversing"'), 2)   # server and its lifecycle manager
        compile(launch, "navigation.launch.py", "exec")
        # the tree waits for the second server before it is loaded
        self.assertGreaterEqual(self.nav["bt_navigator"]["ros__parameters"]["wait_for_service_timeout"], 60000)

    def test_package_validates(self):
        res = validate_package(self.pkg)
        self.assertEqual(res["passed"], res["total"], res["results"])

    def test_forward_only_option(self):
        """`reversing: false` gives Dubins plans, a tracker that does not
        reverse, and the dead-end back-up as first recovery; it validates."""
        import yaml, xml.etree.ElementTree as ET
        cfg = load_config(os.path.join(ROOT, "configs", "ackermann.yaml"))
        cfg.reversing = False
        with tempfile.TemporaryDirectory() as out:
            generate_package(cfg, out)
            pkg = os.path.join(out, f"{cfg.name}_description")
            nav = yaml.safe_load(open(os.path.join(pkg, "config", "nav2_params.yaml")))
            self.assertEqual(nav["planner_server"]["ros__parameters"]["GridBased"]
                             ["motion_model_for_search"], "DUBIN")
            self.assertFalse(nav["controller_server"]["ros__parameters"]["FollowPath"]["allow_reversing"])
            self.assertEqual(nav["controller_server"]["ros__parameters"]["controller_plugins"], ["FollowPath"])
            self.assertNotIn("reversing", nav)
            self.assertNotIn("reversing", open(os.path.join(pkg, "launch", "navigation.launch.py")).read())
            for f in os.listdir(os.path.join(pkg, "behavior_trees")):
                actions = list(ET.parse(os.path.join(pkg, "behavior_trees", f)).getroot().find(".//RoundRobin"))
                self.assertEqual(actions[0].get("name"), "BackUpAndReplan")
                self.assertEqual(actions[0].find("BackUp").get("backup_dist"), "0.57")
            res = validate_package(pkg)
            self.assertEqual(res["passed"], res["total"], res["results"])


class TestBehaviorTrees(unittest.TestCase):
    def _trees(self, key):
        import xml.etree.ElementTree as ET
        cfg = load_config(os.path.join(ROOT, "configs", key + ".yaml"))
        with tempfile.TemporaryDirectory() as out:
            generate_package(cfg, out)
            bt = os.path.join(out, f"{cfg.name}_description/behavior_trees")
            return {f: ET.parse(os.path.join(bt, f)).getroot() for f in sorted(os.listdir(bt))}

    def test_spin_free(self):
        for path in CONFIGS:
            key = os.path.splitext(os.path.basename(path))[0]
            for root in self._trees(key).values():
                self.assertIsNone(root.find(".//Spin"))

    def test_car_like_replans_on_events_only(self):
        for name, root in self._trees("ackermann").items():
            rate = root.findall(".//RateController")
            self.assertEqual(len(rate), 1)
            fallback = rate[0].find("./RecoveryNode/Fallback")
            self.assertEqual([c.get("name") for c in fallback],
                             ["LeaveReversing", "PathStillUsable", "ForwardPlan", "ReversingPlan"])
            usable = fallback[1]
            self.assertIsNotNone(usable.find("./Inverter/GlobalUpdatedGoal"))
            self.assertIsNotNone(usable.find("./IsPathValid"))

    def test_car_like_plans_forward_first(self):
        """The forward planner is asked first; the reversing planner (second
        server) only when it fails; each sets the controller that tracks its
        paths; a reversing path is left as soon as a forward path exists."""
        for name, root in self._trees("ackermann").items():
            plan = "ComputePathToPose" if "to_pose" in name else "ComputePathThroughPoses"
            server = "reversing/" + ("compute_path_to_pose" if "to_pose" in name else "compute_path_through_poses")
            main = root.find("./BehaviorTree/Sequence")
            self.assertIn("controller:='FollowPath'", main[0].get("code"))
            follow = root.find(".//FollowPath")
            self.assertEqual(follow.get("controller_id"), "{controller}")

            def check(forward, reversing):
                f, r = forward.find(plan), reversing.find(plan)
                self.assertIsNone(f.get("server_name"))
                self.assertEqual(r.get("server_name"), server)
                self.assertEqual(f.get("path"), "{path}")
                self.assertEqual(r.get("path"), "{path}")
                self.assertIn("controller:='FollowPath'", list(forward)[-1].get("code"))
                self.assertIn("controller:='FollowPathReversing'", list(reversing)[-1].get("code"))

            fallback = root.find(".//RateController/RecoveryNode/Fallback")
            leave, _, forward, reversing = list(fallback)
            check(forward, reversing)
            # the probe must not overwrite the path being followed if it fails
            self.assertEqual(leave.get("_failureIf"), "reversing==false")
            probe, replan, switch = list(leave)
            self.assertEqual(probe.get("path"), "{forward_probe}")
            self.assertEqual(replan.get("path"), "{path}")
            self.assertIsNone(probe.get("server_name"))
            self.assertIn("reversing:=false", switch.get("code"))
            blocks = root.findall(".//Fallback[@name='ForwardFirst']")
            self.assertEqual(len(blocks), 4)      # controller retry and three recoveries
            for block in blocks:
                check(*list(block))

    def test_car_like_recoveries_end_with_a_new_plan(self):
        for name, root in self._trees("ackermann").items():
            actions = list(root.find(".//RoundRobin"))
            self.assertEqual([a.get("name") for a in actions],
                             ["BackUpAndReplan", "ClearingActions", "WaitAndReplan"])
            for a in actions:
                self.assertEqual(list(a)[-1].get("name"), "ForwardFirst")
            self.assertEqual(actions[0].find("BackUp").get("backup_dist"), "0.30")
            retry = root.find(".//RecoveryNode[@name='FollowPath']/Sequence")
            self.assertEqual(list(retry)[-1].get("name"), "ForwardFirst")

    def test_forward_only_tree_replans_on_events_only(self):
        import xml.etree.ElementTree as ET
        from kin2ros_generator.behavior_tree_generator import generate_behavior_trees
        for name, xml in generate_behavior_trees(True, 0.57).items():
            root = ET.fromstring(xml.split("?>", 1)[1])
            plan = "ComputePathToPose" if "to_pose" in name else "ComputePathThroughPoses"
            usable, replan = list(root.find(".//RateController/RecoveryNode/Fallback"))
            self.assertIsNotNone(usable.find("./IsPathValid"))
            self.assertTrue(replan.tag == plan or replan.find(plan) is not None)
            self.assertIsNone(root.find(".//Script"))

    def test_other_platforms_keep_the_standard_tree(self):
        for key in ("differential", "mecanum", "heterogeneous"):
            for root in self._trees(key).values():
                self.assertIsNone(root.find(".//IsPathValid"))
                self.assertIsNone(root.find(".//*[@name='BackUpAndReplan']"))


class TestExperimentTools(unittest.TestCase):
    def test_goals_and_aggregation(self):
        import csv, subprocess, yaml
        goals = yaml.safe_load(open(os.path.join(ROOT, "experiments", "goals.yaml")))["goals"]
        self.assertEqual(len(goals), 10)
        from kin2ros_generator.world_generator import WorldSpec
        ws = WorldSpec(); rects = ws.obstacles + ws.walls()
        for g in goals:  # every goal keeps >= 1 m clearance to obstacles and walls
            d = min(math.hypot(max(abs(g["x"] - cx) - sx / 2, 0), max(abs(g["y"] - cy) - sy / 2, 0))
                    for cx, cy, sx, sy in rects)
            self.assertGreaterEqual(d, 1.0 - 1e-9, g["id"])
        with tempfile.TemporaryDirectory() as d:
            fields = ["arch","repeat","goal","success","status","time_s","path_m","plan_m","path_ratio",
                      "collisions","recoveries","xy_err_m","yaw_err_rad","min_range_m"]
            p = os.path.join(d, "differential.csv")
            with open(p, "w", newline="") as fh:
                w = csv.DictWriter(fh, fields); w.writeheader()
                for i in range(4):
                    w.writerow(dict(arch="differential", repeat=1, goal=f"G{i+1}", success=int(i < 3),
                                    status="SUCCEEDED", time_s=10 + i, path_m=5, plan_m=4.5, path_ratio=1.11,
                                    collisions=0, recoveries=0, xy_err_m=0.1, yaw_err_rad=0.1, min_range_m=0.5))
            subprocess.run([sys.executable, os.path.join(ROOT, "experiments", "aggregate_results.py"), p,
                            "--outdir", d], check=True, capture_output=True)
            rows = open(os.path.join(d, "nav_rows.tex")).read()
            self.assertIn("Differential & 4 & 75", rows)


if __name__ == "__main__":
    unittest.main()


class TestMobilityWellPosed(unittest.TestCase):
    """kappa follows Campion et al.: one row per steering DOF, nondimensional rank."""

    def _ack(self):
        return load_config(os.path.join(ROOT, "configs", "ackermann.yaml"))

    def test_linkage_residual_does_not_change_kappa(self):
        # Remark (rank flip): with all rows, a residual of 1e-9 rad changed the rank.
        for d in (1e-9, 1e-6, 1e-3, 0.05):
            cfg = self._ack()
            outer = cfg.wheels[3]                       # front_right, not the representative
            self.assertEqual(outer.name, "front_right")
            outer.beta += d
            self.assertEqual(cfg.mobility(), (1, 1), d)

    def test_tolerance_of_the_fixed_axle(self):
        # A toe angle of the rear wheels below the tolerance is rounding; above
        # it the two axles no longer coincide and the platform cannot move.
        for d, k in ((1e-9, (1, 1)), (1e-3, (0, 1))):
            cfg = self._ack()
            cfg.wheels[1].beta += d
            self.assertEqual(cfg.mobility(), k, d)

    def test_kappa_does_not_depend_on_the_unit_of_length(self):
        for path in sorted(glob.glob(os.path.join(ROOT, "configs", "**", "*.yaml"),
                                     recursive=True)):
            cfg = load_config(path)
            k = cfg.mobility()
            for scale in (1e-3, 1e3):
                c2 = load_config(path)
                for w in c2.wheels:
                    w.x *= scale
                    w.y *= scale
                self.assertEqual(c2.mobility(), k, (path, scale))

    def test_rejection_set(self):
        from kin2ros_generator.kinematics import Wheel, KinematicConfig
        ch = {"length": 0.5, "width": 0.4}
        # (2,1): one centered steerable wheel and two roller wheels
        cfg = KinematicConfig("k21", [
            Wheel("s", 0.2, 0.0, 0.05, "steerable", steer_actuated=True),
            Wheel("a", -0.2, 0.2, 0.05, "roller", alpha=0.0),
            Wheel("b", -0.2, -0.2, 0.05, "roller", alpha=0.0)], ch)
        self.assertEqual(cfg.mobility(), (2, 1))
        self.assertIn("not generated", cfg.rejection_reason())
        # (1,0): two fixed wheels on different axles
        cfg = KinematicConfig("k10", [
            Wheel("f1", 0.2, 0.2, 0.05, "fixed"),
            Wheel("f2", -0.2, -0.2, 0.05, "fixed", beta=math.pi / 2)], ch)
        self.assertEqual(cfg.mobility(), (1, 0))
        self.assertIsNotNone(cfg.rejection_reason())
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(ValueError):
                generate_package(cfg, tmp)
        # roller axis along the rolling direction is outside the domain
        with self.assertRaises(ValueError):
            Wheel("r", 0.0, 0.2, 0.05, "roller", alpha=math.pi / 2)

    def test_case_studies_are_not_rejected(self):
        for path in sorted(glob.glob(os.path.join(ROOT, "configs", "**", "*.yaml"),
                                     recursive=True)):
            self.assertIsNone(load_config(path).rejection_reason(), path)

    def test_omnidirectional_plugins_need_delta_m_3(self):
        self.assertEqual(self._ack().planner_class(), "car_like")
        cfg = load_config(os.path.join(ROOT, "configs", "mecanum.yaml"))
        self.assertEqual(cfg.planner_class(), "omnidirectional")


class TestConstrainedEstimator(unittest.TestCase):
    """E = (J_phi P)^+ rho: feasible estimates, E W = P (Lemma, round trip)."""

    def test_round_trip_and_feasibility(self):
        rng = np.random.default_rng(0)
        for path in sorted(glob.glob(os.path.join(ROOT, "configs", "**", "*.yaml"),
                                     recursive=True)):
            cfg = load_config(path).in_navigation_frame()
            if any(w.wheel_type == "steerable" for w in cfg.wheels):
                continue
            E, W, P = cfg.twist_estimator(), cfg.wheel_speed_map(), cfg.feasible_projection()
            self.assertLess(np.abs(E @ W - P).max(), 1e-12, path)
            _, J_perp, _ = cfg.assemble_jacobians()
            # wheel speeds with slip: the estimate still satisfies the constraints
            phid = W @ rng.normal(size=3) + 0.05 * rng.normal(size=W.shape[0])
            if J_perp.shape[0]:
                self.assertLess(np.abs(J_perp @ (E @ phid)).max(), 1e-12, path)
