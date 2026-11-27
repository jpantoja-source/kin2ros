"""
kin2ros_generator.kinematics
=============================
Implements Definitions 1-4 and Algorithms 1-2 of:

    Pantoja-Garcia et al., "Kin2ROS: A Unified Formalism and Reference
    Generator for the Automatic Synthesis of ROS 2 Robot Descriptions,
    Simulation and Control Architectures from Generalized Kinematic Models
    of Wheeled Mobile Robots."

This module has NO ROS 2 dependency on purpose: it is the mathematical core
(K = (W, Psi, J, rho, Lambda)) and can be unit-tested with plain Python/NumPy,
independent of whether ROS 2 is installed on the machine running it.
"""
from __future__ import annotations
import copy
import math
from dataclasses import dataclass, field
from typing import List, Tuple, Dict, Optional

import numpy as np

WHEEL_TYPES = ("fixed", "steerable", "castor", "roller")

# Relative tolerance of the nondimensional rank (KinematicConfig.numerical_rank).
RANK_RTOL = 1e-6
# The five classes of Campion, Bastin and D'Andrea-Novel (1996).
CAMPION_CLASSES = ((3, 0), (2, 0), (2, 1), (1, 1), (1, 2))


@dataclass
class Wheel:
    """Definition 1: a wheel w_i = (r_i, beta_i, alpha_i, r_i) [position vector,
    current orientation, roller offset angle, radius] together with a type
    label tau(w_i). beta_i is constant for fixed/roller wheels, externally
    commanded for steerable wheels, and free (unused) for castor wheels;
    alpha_i is the roller offset angle, identically 0 for every type except
    'roller' (see __post_init__)."""
    name: str
    x: float                     # r_i . x  [m], chassis frame
    y: float                     # r_i . y  [m], chassis frame
    radius: float                # r_i [m]  (scalar radius; unrelated to the
                                  # position vector r_i above -- same symbol
                                  # overload the paper itself uses)
    wheel_type: str              # one of WHEEL_TYPES  -> tau(w_i)
    beta: float = 0.0            # current orientation [rad], Definition 1
    steer_actuated: bool = False # whether beta_i is an independently commanded DOF
    steering_group: Optional[str] = None  # wheels sharing a group share ONE steering DOF
                                           # (e.g. the two Ackermann front wheels)
    alpha: float = 0.0            # roller offset angle [rad], Definition 1. Only
                                   # meaningful (and only ever nonzero) for
                                   # wheel_type == 'roller'; __post_init__ zeroes
                                   # it for every other type regardless of what a
                                   # config happened to pass, since Eq. (2)-(3)
                                   # now feed alpha_i directly into u_i(beta_i)
                                   # and a stray nonzero value would silently
                                   # corrupt the assembled Jacobian.
    num_rollers: int = 9          # k_i: number of discrete free rollers instantiated
                                   # around the hub by urdf_generator (only for
                                   # 'roller' wheels; see Remark on roller geometry)

    def __post_init__(self):
        if self.wheel_type not in WHEEL_TYPES:
            raise ValueError(f"wheel '{self.name}': unknown type '{self.wheel_type}', "
                              f"must be one of {WHEEL_TYPES}")
        if self.radius <= 0:
            raise ValueError(f"wheel '{self.name}': radius must be positive")
        if self.wheel_type != "roller":
            self.alpha = 0.0
        elif not abs(self.alpha) < math.pi / 2 - 1e-6:
            # alpha = +-90 deg puts the roller axis along the rolling direction:
            # the wheel then transmits no motion along it (sec(alpha) diverges).
            raise ValueError(f"wheel '{self.name}': roller angle must satisfy "
                             f"|alpha| < 90 deg, got {math.degrees(self.alpha):.3f} deg")

    @property
    def is_roller(self) -> bool:
        """tau(w_i) == 'roller'. Replaces the old separate eta_i binary flag,
        which the current paper folds into the type label tau(w_i) itself
        (see the Remark on notation correspondence with the companion
        kinematic-modeling paper)."""
        return self.wheel_type == "roller"

    def rolling_direction(self) -> np.ndarray:
        """u_i(beta_i) = R(beta_i) [cos(alpha_i), sin(alpha_i)]^T, Eq. (2's
        left-hand basis). Rotating a unit vector (cos a, sin a) by beta is
        algebraically just angle addition, so this is (cos(beta+alpha),
        sin(beta+alpha)) -- alpha_i=0 for every non-roller wheel, so u_i
        reduces to the plain heading (cos beta, sin beta) for those."""
        ang = self.beta + self.alpha
        return np.array([math.cos(ang), math.sin(ang)])

    def rolling_direction_perp(self) -> np.ndarray:
        """u_{n,i}(beta_i) = R(pi/2) u_i(beta_i): 90-degree rotation of u_i."""
        ux, uy = self.rolling_direction()
        return np.array([-uy, ux])

    def position_perp(self) -> np.ndarray:
        """r_i^perp = (-y_i, x_i), Eq. (1)."""
        return np.array([-self.y, self.x])


@dataclass
class KinematicConfig:
    """Definition 3 / Eq. (4): K = (W, Psi, J, rho, Lambda)."""
    name: str
    wheels: List[Wheel]
    chassis: Dict[str, float] = field(default_factory=dict)  # Lambda
    # Where the navigation frame (base_footprint) is placed:
    #   None             automatic (see navigation_reference)
    #   "chassis_center" geometric center of the chassis
    #   "fixed_axle"     midpoint of the common axle of the fixed wheels
    navigation_frame: Optional[str] = None
    reversing: Optional[bool] = None
    # RGB color of the chassis body, each component in [0, 1]. None: chosen
    # from the controller family. Appearance only.
    body_color: Optional[tuple] = None     # car-like only; None = default (True)

    # ---------------- Definition 4: domain membership check ----------------
    def validate(self) -> None:
        if not self.wheels:
            raise ValueError(f"'{self.name}': a kinematic configuration needs at least one wheel")
        names = [w.name for w in self.wheels]
        if len(names) != len(set(names)):
            raise ValueError(f"'{self.name}': duplicate wheel names {names}")
        for w in self.wheels:
            if w.wheel_type not in WHEEL_TYPES:
                raise ValueError(f"'{self.name}': wheel '{w.name}' has invalid type")
        required_chassis_keys = {"length", "width"}
        missing = required_chassis_keys - self.chassis.keys()
        if missing:
            raise ValueError(f"'{self.name}': chassis geometry Lambda missing keys {missing}")
        if not any(w.wheel_type != "castor" for w in self.wheels):
            raise ValueError(f"'{self.name}': at least one wheel must be driven")
        # Lemma (round trip): the constrained estimator returns every feasible
        # twist from the wheel speeds it causes iff no feasible motion leaves
        # all wheel speeds unchanged, ker(J_phi) ∩ null(J_perp) = {0}, that is,
        # rank(J_phi P) = rank(P). Otherwise that motion can be neither
        # commanded nor observed by odometry.
        J_phi, _, _ = self.assemble_jacobians()
        P = self.feasible_projection()
        if self.numerical_rank(J_phi @ P) != self.numerical_rank(P):
            raise ValueError(
                f"'{self.name}': a motion that the wheel constraints allow "
                "changes no wheel speed, so it can be neither commanded nor "
                "measured; add a driven wheel that rolls in that direction")

    # ---------------- Algorithm 1: classification + constraint assembly -----
    def assemble_jacobians(self) -> Tuple[np.ndarray, np.ndarray, List[str]]:
        """Returns (J_phi, J_perp, names_of_wheels_contributing_to_J_perp).

        Castor wheels are excluded entirely: a castor's steering is passive
        (it swivels freely to trail whatever motion the chassis undergoes),
        so it neither drives the chassis (no row in J_phi, unlike an
        actuated wheel) nor constrains achievable chassis motion (no row in
        J_perp, unlike a fixed or steerable-actuated wheel). It exists for
        mechanical support only, exactly as in Definition 1's taxonomy."""
        rows_phi = []
        rows_perp = []
        perp_owner = []
        for w in self.wheels:
            if w.wheel_type == "castor":
                continue
            u = w.rolling_direction()
            p_perp = w.position_perp()
            sec = 1.0 / math.cos(w.alpha)   # Eq. (rolling-gen): sec(alpha_i) = 1 for non-roller wheels
            rows_phi.append([sec * u[0], sec * u[1], sec * float(np.dot(u, p_perp))])
            if not w.is_roller:  # Eq. (3): lateral constraint only for fixed/steerable wheels
                u_perp = w.rolling_direction_perp()
                rows_perp.append([u_perp[0], u_perp[1], float(np.dot(u_perp, p_perp))])
                perp_owner.append(w.name)
        J_phi = np.array(rows_phi, dtype=float)
        J_perp = np.array(rows_perp, dtype=float) if rows_perp else np.zeros((0, 3))
        return J_phi, J_perp, perp_owner

    # ---------------- Algorithm 2: mobility / steerability -------------------
    def characteristic_length(self) -> float:
        """ell: largest distance of a driven wheel from the chassis origin [m].
        The third column of a constraint row has units of length, so the rank
        is computed on the nondimensional matrix M diag(1, 1, 1/ell), whose
        entries are at most 1 in magnitude (rank tests do not depend on the
        unit of length)."""
        d = [math.hypot(w.x, w.y) for w in self.wheels if w.wheel_type != "castor"]
        ell = max(d) if d else 0.0
        if ell <= 0.0:
            ell = 0.5 * max(float(self.chassis.get("length", 1.0)),
                            float(self.chassis.get("width", 1.0)))
        return ell

    def numerical_rank(self, M: np.ndarray, rtol: float = RANK_RTOL) -> int:
        """Rank of M after scaling its third column by 1/ell: the number of
        singular values larger than rtol times the largest one. Every row of
        a constraint matrix has a unit vector in its first two entries, so the
        largest singular value is at least 1 and the threshold is at least
        rtol in absolute terms."""
        if M.shape[0] == 0:
            return 0
        S = M @ np.diag([1.0, 1.0, 1.0 / self.characteristic_length()])
        s = np.linalg.svd(S, compute_uv=False)
        return int(np.sum(s > rtol * s[0]))

    def steering_representatives(self) -> List[Wheel]:
        """One steerable wheel per steering DOF: the first declared member of
        each steering group, and every steerable wheel without a group.

        The wheels of one group are tied by a linkage (Ackermann), which keeps
        their axles through one instantaneous center of rotation. With the
        linkage satisfied, the rows of the other members are linear
        combinations of the fixed rows and of the representative row, so they
        do not change any rank; with a residual of the linkage (a hand-typed
        angle, a rounding error) they would add a spurious rank. Using one row
        per group makes kappa independent of that residual."""
        reps, seen = [], set()
        for w in self.wheels:
            if w.wheel_type != "steerable":
                continue
            key = w.steering_group if w.steering_group is not None else f"__solo__{w.name}"
            if key not in seen:
                seen.add(key)
                reps.append(w)
        return reps

    @staticmethod
    def _lateral_row(w: Wheel) -> List[float]:
        u_perp = w.rolling_direction_perp()
        return [u_perp[0], u_perp[1], float(np.dot(u_perp, w.position_perp()))]

    def campion_matrices(self) -> Tuple[np.ndarray, np.ndarray]:
        """(C1f, C1s): lateral-constraint rows of the fixed wheels and of the
        steering representatives, in the notation of Campion et al. (1996)."""
        f = [self._lateral_row(w) for w in self.wheels if w.wheel_type == "fixed"]
        st = [self._lateral_row(w) for w in self.steering_representatives()]
        C1f = np.array(f, dtype=float) if f else np.zeros((0, 3))
        C1s = np.array(st, dtype=float) if st else np.zeros((0, 3))
        return C1f, C1s

    def mobility(self, rtol: float = RANK_RTOL) -> Tuple[int, int]:
        """kappa = (delta_m, delta_s) of Campion, Bastin and D'Andrea-Novel:
        delta_m = 3 - rank [C1f; C1s(beta_s)],  delta_s = rank C1s(beta_s),
        evaluated at the steering angles stored in the configuration, with the
        nondimensional rank of numerical_rank()."""
        C1f, C1s = self.campion_matrices()
        C1 = np.vstack([C1f, C1s])
        return 3 - self.numerical_rank(C1, rtol), self.numerical_rank(C1s, rtol)

    def kappa(self) -> Tuple[int, int]:
        return self.mobility()

    # ---------------- rejection set: F(K) = bottom ------------------------
    def rejection_reason(self) -> Optional[str]:
        """Reason why the generator returns no package for this configuration,
        or None when it generates one. The generation map is partial,
        F : D_K -> R U {bottom}; this method is the membership test of the
        rejection set (Section 5 of the article)."""
        dm, ds = self.mobility()
        if dm == 0:
            return (f"kappa = ({dm}, {ds}): the lateral constraints admit no motion "
                    "at the stored steering angles")
        if (dm, ds) not in CAMPION_CLASSES:
            return (f"kappa = ({dm}, {ds}) is not one of the five classes of "
                    "Campion et al. (delta_m + delta_s >= 2 is required)")
        if (dm, ds) in ((2, 1), (1, 2)):
            return (f"kappa = ({dm}, {ds}): steering DOF together with free "
                    "directions need position-controlled steering and a "
                    "coordinating controller, which ros2_controllers does not "
                    "provide; not generated")
        if (dm, ds) == (1, 1):
            # The inner wheel is steered to atan(l / (R - e)); a kingpin at
            # e >= R_min from the centerline cannot reach the planner radius.
            from .urdf_generator import MAX_STEER_ANGLE, wheelbase
            axle = self.fixed_axle_midpoint()
            if axle is not None:
                r_min = wheelbase(self) / math.tan(MAX_STEER_ANGLE)
                for w in self.wheels:
                    if w.wheel_type == "steerable" and abs(float(w.y) - axle[1]) >= r_min:
                        return (f"steering wheel '{w.name}' is {abs(float(w.y) - axle[1]):.3f} m "
                                f"off the centerline, not less than the minimum turning "
                                f"radius {r_min:.3f} m")
        return None

    # ---------------- Table 1: controller / planner dispatch -----------------
    # ---------------- Table 1: controller / planner dispatch -----------------
    def _matches_canonical_topology(self, dm: int, ds: int) -> bool:
        """kappa alone is necessary but not sufficient to reuse a canonical
        ros2_controllers plugin: the plugin's interface has a FIXED arity
        (e.g. diff_drive_controller expects exactly one left + one right
        wheel). A heterogeneous layout can coincide numerically with a
        canonical kappa while carrying extra wheels the canonical template
        has no slot for, which would silently leave them uncommanded. This
        check was added after exactly that situation showed up when running
        Algorithm 9 on the heterogeneous case study (Sec. 12). Castor wheels
        are excluded from this count for the same reason they are excluded
        from assemble_jacobians(): they are structural support, not part of
        the driven kinematic chain a canonical controller template addresses
        (a differential-drive robot with front/rear support casters is still
        exactly a two-wheel diff_drive_controller robot)."""
        driven = [w for w in self.wheels if w.wheel_type != "castor"]
        types = [w.wheel_type for w in driven]
        n = len(driven)
        if (dm, ds) == (2, 0):
            return n == 2 and all(t == "fixed" for t in types)
        if (dm, ds) == (1, 1):
            return n in (3, 4) and types.count("steerable") in (1, 2)
        if (dm, ds) == (3, 0):
            return n == 4 and all(t == "roller" for t in types)
        return False

    def controller_family(self) -> str:
        table = {
            (2, 0): "diff_drive_controller",
            (1, 1): "ackermann_steering_controller",  # or tricycle_controller, see config
            (3, 0): "mecanum_drive_controller",
        }
        dm, ds = self.mobility()
        if (dm, ds) in table and self._matches_canonical_topology(dm, ds):
            return table[(dm, ds)]
        return "kin2ros_pseudoinverse_controller"

    # ---------------- navigation frame ------------------------------------
    def fixed_axle_midpoint(self) -> Optional[Tuple[float, float]]:
        """Midpoint of the common axle of the fixed wheels, in the chassis
        frame, or None when the fixed wheels do not share one axle that is
        perpendicular to the chassis x-axis."""
        fixed = [w for w in self.wheels if w.wheel_type == "fixed"]
        if len(fixed) < 2:
            return None
        if any(abs(math.sin(w.beta)) > 1e-9 for w in fixed):
            return None
        xs = [float(w.x) for w in fixed]
        if max(xs) - min(xs) > 1e-9:
            return None
        return (sum(xs) / len(xs), sum(float(w.y) for w in fixed) / len(fixed))

    def navigation_reference(self) -> Tuple[float, float]:
        """Point of the chassis frame where the navigation frame
        (base_footprint) is placed.

        Every point on the axle of the fixed wheels has zero lateral velocity
        for every feasible twist, so a platform whose navigation frame sits
        there moves exactly like a differential drive (v, 0, omega) as far as
        Navigation2 is concerned: in-place rotation is a rotation about that
        frame and the odometry has no lateral component.

        The stock controllers integrate their odometry at that same point:
        diff_drive_controller at the midpoint of the wheel axle, and the
        steering controllers (Ackermann, tricycle) at the midpoint of the
        traction axle, where they take the linear velocity from the traction
        wheels and set omega = v tan(phi) / wheelbase with no lateral term
        (steering_kinematics.cpp of ros2_controllers). The Dubins and
        Reeds-Shepp curves of the Smac Hybrid-A* planner and the pure-pursuit
        arcs of the tracking controller describe the path of that point too.
        A base frame placed elsewhere, at a distance d from the axle, makes
        the published odometry wrong by d per radian turned and leaves the
        body heading atan(d / R) away from the path tangent on an arc of
        radius R.

        Automatic rule: the axle midpoint when the fixed wheels share one
        axle, otherwise the chassis center (omnidirectional layouts). The key
        ``navigation_frame`` of the configuration file overrides the rule.
        """
        mode = self.navigation_frame
        if mode not in (None, "chassis_center", "fixed_axle"):
            raise ValueError(
                f"'{self.name}': navigation_frame must be 'chassis_center' or "
                f"'fixed_axle', not {mode!r}")
        if mode == "chassis_center":
            return (0.0, 0.0)
        axle = self.fixed_axle_midpoint()
        if mode == "fixed_axle":
            if axle is None:
                raise ValueError(
                    f"'{self.name}': navigation_frame 'fixed_axle' needs at "
                    "least two fixed wheels on one axle")
            return axle
        return axle if axle is not None else (0.0, 0.0)

    def in_navigation_frame(self) -> "KinematicConfig":
        """Copy of the configuration with wheel positions expressed in the
        navigation frame. Its Jacobians relate wheel speeds to the twist of
        base_footprint, which is what the kinematic bridge commands and
        reports."""
        rx, ry = self.navigation_reference()
        cfg = copy.deepcopy(self)
        for w in cfg.wheels:
            w.x = float(w.x) - rx
            w.y = float(w.y) - ry
        cfg.navigation_frame = "chassis_center"
        return cfg

    def planner_class(self) -> str:
        """'omnidirectional' when delta_m = 3 (every twist is feasible without
        steering), 'car_like' when kappa = (1, 1), 'nonholonomic' otherwise.
        delta_m + delta_s = 3 is NOT used: a (2,1) or (1,2) platform reaches
        every twist direction only after reorienting its wheels."""
        dm, ds = self.mobility()
        if dm == 3:
            return "omnidirectional"
        if (dm, ds) == (1, 1):
            return "car_like"
        return "nonholonomic"

    def feasible_projection(self) -> np.ndarray:
        """P = I - C1^+ C1: orthogonal projector onto the twists that the
        lateral (no-slip) constraints allow, with C1 = [C1f; C1s] built from
        the steering representatives. With the linkage satisfied, null(C1)
        equals null(J_perp)."""
        C1f, C1s = self.campion_matrices()
        C1 = np.vstack([C1f, C1s])
        if C1.shape[0] == 0:
            return np.eye(3)
        return np.eye(3) - np.linalg.pinv(C1) @ C1

    def wheel_speed_map(self) -> np.ndarray:
        """Forward map (n x 3): phidot = rho^-1 J_phi P xi. Rolling constraints
        determine every wheel speed uniquely from a feasible twist; infeasible
        components of the command are projected out by P."""
        J_phi, _, _ = self.assemble_jacobians()
        radii = np.array([w.radius for w in self.wheels if w.wheel_type != "castor"])
        return np.diag(1.0 / radii) @ J_phi @ self.feasible_projection()

    def twist_estimator(self) -> np.ndarray:
        """Constrained least-squares twist from wheel speeds (3 x n):
        xi = (J_phi P)^+ rho phidot. The estimate is always feasible (it lies
        in the range of P), and E W = P holds iff ker(J_phi) ∩ null(J_perp)
        = {0}. Without lateral constraints (P = I) it is J_phi^+ rho."""
        J_phi, _, _ = self.assemble_jacobians()
        radii = np.array([w.radius for w in self.wheels if w.wheel_type != "castor"])
        return np.linalg.pinv(J_phi @ self.feasible_projection()) @ np.diag(radii)

    def unconstrained_twist_estimator(self) -> np.ndarray:
        """Plain least squares, xi = J_phi^+ rho phidot (version 0.1). E W = P
        holds iff null(J_perp) is contained in the row space of J_phi, and the
        estimate can have an infeasible component when the wheel speeds are
        not exactly consistent (slip, noise)."""
        J_phi, _, _ = self.assemble_jacobians()
        radii = np.array([w.radius for w in self.wheels if w.wheel_type != "castor"])
        return np.linalg.pinv(J_phi) @ np.diag(radii)

    def pseudo_inverse_map(self) -> np.ndarray:
        """Deprecated alias of twist_estimator()."""
        return self.twist_estimator()

    def apply_ackermann_linkage(self) -> "KinematicConfig":
        """For any steering_group with exactly two steerable wheels, recompute
        the outer wheel's beta from the inner (larger-|beta|) wheel's beta and
        the chassis geometry, enforcing Eq. (10) -- cot(delta_o)-cot(delta_i)=t/l
        -- to full floating-point precision. A physical Ackermann linkage
        enforces this mechanically; a hand-typed YAML value cannot match it
        closely enough for the rank(J_perp) test in Algorithm 2 to see the
        intended rank deficiency, since even a 0.01 degree residual leaves a
        small but nonzero singular value. This is what Algorithm 4 means by
        'folding the coupling constraint into the URDF joint limits'."""
        groups: Dict[str, List[Wheel]] = {}
        for w in self.wheels:
            if w.wheel_type == "steerable" and w.steering_group:
                groups.setdefault(w.steering_group, []).append(w)
        l = self.chassis.get("wheelbase")
        t = self.chassis.get("track_width")
        for members in groups.values():
            if len(members) != 2 or not l or not t:
                continue
            inner, outer = sorted(members, key=lambda w: -abs(w.beta))
            if inner.beta == 0.0:
                continue
            s = 1.0 if inner.beta > 0 else -1.0
            cot_i = 1.0 / math.tan(abs(inner.beta))
            cot_o = cot_i + t / l
            outer.beta = s * math.atan(1.0 / cot_o)
        return self
