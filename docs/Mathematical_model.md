# Mathematical model

This document states the model that the generator implements, in the notation of the code.
Every formula names the function that evaluates it. The module `kin2ros_generator/kinematics.py`
has no ROS 2 dependency, so everything in sections 1 to 6 can be checked with Python and NumPy alone.

## 1. Frames and the chassis twist

The chassis frame has its origin at the geometric center of the chassis, `x` forward, `y` to the left.
The chassis twist is

$$\xi = \begin{bmatrix} v_x & v_y & \omega \end{bmatrix}^{\top}.$$

For a point at position $r = (x, y)$ in the chassis frame, $r^{\perp} = (-y,\; x)$, and the velocity of
that point is $v + \omega\, r^{\perp}$ with $v = (v_x, v_y)$.

## 2. Wheels

A wheel $w_i$ is described by (class `Wheel`):

| Symbol | Field | Meaning |
|---|---|---|
| $r_i = (x_i, y_i)$ | `x`, `y` | position of the contact point in the chassis frame [m] |
| $\rho_i$ | `radius` | wheel radius [m] |
| $\beta_i$ | `beta` | orientation of the wheel plane about the vertical axis [rad] |
| $\alpha_i$ | `alpha` | roller offset angle [rad]; zero for every wheel that is not a roller wheel |
| $\tau(w_i)$ | `wheel_type` | `fixed`, `steerable`, `castor` or `roller` |
| $k_i$ | `num_rollers` | number of rollers instantiated in the URDF (roller wheels only) |

Two unit vectors are attached to each wheel:

$$u_i = \begin{bmatrix}\cos(\beta_i+\alpha_i)\\ \sin(\beta_i+\alpha_i)\end{bmatrix},
\qquad
u_{n,i} = \begin{bmatrix}-\sin(\beta_i+\alpha_i)\\ \cos(\beta_i+\alpha_i)\end{bmatrix}.$$

They are returned by `Wheel.rolling_direction()` and `Wheel.rolling_direction_perp()`.

How each type enters the model:

| Type | Rolling row (in $J_\varphi$) | Lateral row (in $J_\perp$) | Steering degree of freedom |
|---|---|---|---|
| `fixed` | yes | yes | no |
| `steerable` | yes | yes | yes, if `steer_actuated` |
| `roller` (Mecanum, omni) | yes | no (the rollers remove the lateral constraint) | no |
| `castor` | no | no | no (passive support) |

## 3. Constraint Jacobians

**Rolling.** Each wheel that is not a castor contributes one row to $J_\varphi \in \mathbb{R}^{n\times 3}$:

$$J_{\varphi,i} = \sec\alpha_i \begin{bmatrix} u_i^{\top} & u_i^{\top} r_i^{\perp} \end{bmatrix},
\qquad
\rho_i\,\dot\varphi_i = J_{\varphi,i}\,\xi .$$

The factor $\sec\alpha_i$ is 1 for conventional wheels. For a roller wheel it accounts for the
velocity component that the free roller absorbs.

**No lateral slip.** Each fixed or steerable wheel contributes one row to $J_\perp$:

$$J_{\perp,i} = \begin{bmatrix} u_{n,i}^{\top} & u_{n,i}^{\top} r_i^{\perp} \end{bmatrix},
\qquad
J_\perp\,\xi = 0 .$$

Both matrices are assembled by `KinematicConfig.assemble_jacobians()`.

*Check with the Mecanum configuration* (`configs/mecanum.yaml`, wheels at $(\pm0.2, \pm0.2)$,
$\alpha = \mp 45^\circ$):

$$J_\varphi = \begin{bmatrix} 1 & -1 & -0.4\\ 1 & 1 & 0.4\\ 1 & 1 & -0.4\\ 1 & -1 & 0.4 \end{bmatrix},$$

which is the usual Mecanum inverse kinematics with $l_x + l_y = 0.4$ m, and $J_\perp$ is empty.

## 4. Mobility and steerability

`KinematicConfig.mobility()` returns $\kappa = (\delta_m, \delta_s)$ as defined by Campion, Bastin and
D'Andréa-Novel (1996):

$$\delta_m = 3 - \operatorname{rank}\begin{bmatrix} C_{1f} \\ C_{1s}(\beta_s) \end{bmatrix}, \qquad
\delta_s = \operatorname{rank} C_{1s}(\beta_s),$$

where $C_{1f}$ holds the lateral rows of the fixed wheels and $C_{1s}$ one lateral row per steering
DOF: the first declared wheel of each `steering_group` and every steerable wheel without a group
(`steering_representatives()`). Under an exact linkage the rows of the other members of a group are
combinations of these, so the ranks are those of $J_\perp$; under a residual of the linkage they
are not affected by it.

The rank is taken on the nondimensional matrix $M\,\mathrm{diag}(1, 1, 1/\ell)$, with $\ell$ the
largest distance of a driven wheel from the chassis origin, and counts the singular values above
$10^{-6}$ times the largest one (`numerical_rank()`, `RANK_RTOL`). The result does not depend on the
unit of length. For the Ackermann case study a toe angle of the rear wheels below
$2.4\times10^{-6}$ rad is treated as rounding; above it the two rear axles no longer coincide and
$\kappa$ becomes (0, 1), which is rejected.

| Configuration | $\operatorname{rank}[C_{1f}; C_{1s}]$ | $\kappa$ |
|---|---|---|
| `differential.yaml` | 1 | (2, 0) |
| `mecanum.yaml` | 0 | (3, 0) |
| `ackermann.yaml` | 2 | (1, 1) |
| `heterogeneous.yaml` | 1 | (2, 0) |

### Ackermann linkage

For the rank of $J_\perp$ to be 2 in an Ackermann vehicle, the axes of the two front wheels must
meet on the line of the rear axle. With wheelbase $l$, track width $t$, inner angle $\delta_i$ and
outer angle $\delta_o$:

$$\cot\delta_o - \cot\delta_i = \frac{t}{l}.$$

A value typed by hand never satisfies this to machine precision: with all rows of $J_\perp$, a
residual of $1.5\times10^{-9}$ rad already leaves a nonzero singular value. The classification above
does not see the residual, because it uses one row per group. The outer angle is still recomputed
from the inner one by `KinematicConfig.apply_ackermann_linkage()`, which `load_config()` calls for
every steering group of two wheels, because the wheel speeds and the steering limits use both angles. In
`ackermann.yaml` the inner wheel is given as 15° and the outer one becomes 12.443°.

## 5. Feasible projection and the wheel maps

The twists that satisfy the lateral constraints are the null space of $J_\perp$. The orthogonal
projector onto it is (`feasible_projection()`):

$$P = I_3 - J_\perp^{+} J_\perp .$$

With $\rho = \operatorname{diag}(\rho_1,\dots,\rho_n)$:

| Map | Formula | Function | Use |
|---|---|---|---|
| Command map | $W = \rho^{-1} J_\varphi P$ | `wheel_speed_map()` | $\dot\varphi = W\,\xi_{cmd}$: wheel speeds for a commanded twist; the infeasible part of the command is removed by $P$ |
| Twist estimator | $E = (J_\varphi P)^{+}\rho$ | `twist_estimator()` | $\hat\xi = E\,\dot\varphi$: least-squares twist over the feasible twists (odometry); always feasible |

**Lemma (round trip).** $E\,W = P$ if and only if no nonzero feasible twist leaves every wheel speed
unchanged, $\ker J_\varphi \cap \operatorname{range}(P) = \{0\}$. Hence a feasible twist is commanded and
estimated without error, the infeasible part of a command is discarded, and $\operatorname{rank}(E\,W) = \delta_m$.
For the unconstrained estimator $E_0 = J_\varphi^{+}\rho$ of version 0.1 (`unconstrained_twist_estimator()`),
$E_0 W = P$ if and only if $\operatorname{range}(P) \subseteq \operatorname{row}(J_\varphi)$, a stronger condition.

*Proof.* $E\,W = (J_\varphi P)^{+}J_\varphi P$ is the orthogonal projector onto $\operatorname{row}(J_\varphi P)
\subseteq \operatorname{range}(P)$; it equals $P$ iff $\operatorname{rank}(J_\varphi P) = \operatorname{rank} P$, that is, iff
$J_\varphi$ is injective on $\operatorname{range}(P)$. $E_0 W = J_\varphi^{+}J_\varphi P$, and $J_\varphi^{+}J_\varphi$ is
the orthogonal projector onto $\operatorname{row}(J_\varphi)$. $\square$

The estimate $E\dot\varphi$ lies in $\operatorname{range}(P)$ for any wheel speeds, so slip or noise never produce
an infeasible twist (a lateral velocity on the heterogeneous layout, for instance).

The condition is weaker than full column rank: a differential drive has $\operatorname{rank}(J_\varphi)=2$,
but no sideways motion is feasible either. When it fails, a feasible motion changes no wheel speed and
can be neither commanded nor measured (one driven roller wheel with two castors, for example).
`KinematicConfig.validate()` rejects such a configuration.

The static check V6 uses $\operatorname{rank}(E\,W) = \delta_m$ to read the mobility of a platform driven by
the kinematic bridge from its controller file alone.

## 6. Navigation frame

Navigation2 commands and observes the twist of `base_footprint`. Where that frame is placed matters
for every platform with fixed wheels.

Every point on the common axle of the fixed wheels has zero lateral velocity for every feasible
twist. A frame placed at the midpoint of that axle therefore moves as $(v, 0, \omega)$, a rotation in
place is a rotation about that frame, and the stock controllers integrate their odometry at the same
point (`diff_drive_controller` at the midpoint of the wheel axle, the steering controllers at the
midpoint of the traction axle with $\omega = v\tan\gamma / l$).

A frame at distance $d$ from the axle makes the odometry wrong by $d$ per radian turned and leaves the
body heading $\arctan(d/R)$ away from the path tangent on an arc of radius $R$.

Rule implemented in `navigation_reference()`:

* the fixed wheels share one axle perpendicular to the chassis `x` axis: the midpoint of that axle;
* otherwise (omnidirectional layouts): the chassis center;
* the key `navigation_frame` (`chassis_center` or `fixed_axle`) overrides the rule.

**Proposition (navigation frame).** Let the fixed wheels have $\beta_i = 0$ and a common abscissa
$x_i = a$, and let some feasible twist have $\omega \neq 0$. Then the chassis points whose velocity has
no lateral component for every feasible twist are exactly the points of the line $x = a$, and a frame at
longitudinal distance $d$ from that line, moving on a circle of radius $R$, keeps its heading
$\arctan(d/R)$ away from the tangent.

*Proof.* The lateral constraint of a fixed wheel reads $v_y + \omega a = 0$. The lateral velocity of a
point $q$ is $v_y + \omega q_x = \omega (q_x - a)$, zero for every feasible twist iff $q_x = a$. The
center of rotation lies on the axle line; a point at distance $d$ from that line and $R$ from the center
sees it at the angle $\arctan(d/R)$ from its lateral axis. $\square$

`in_navigation_frame()` returns a copy of the configuration with wheel positions expressed in the
navigation frame. The maps $W$ and $E$ written for the kinematic bridge are computed from that copy.

*Heterogeneous example* (`configs/heterogeneous.yaml`, navigation frame at $(-0.25, 0)$):

$$P = \begin{bmatrix}1&0&0\\0&0&0\\0&0&1\end{bmatrix},\qquad
W = \begin{bmatrix} 12.5 & 0 & -2.5\\ 12.5 & 0 & 2.5\\ 12.5 & 0 & -8.75\\ 12.5 & 0 & 8.75 \end{bmatrix}.$$

The platform behaves as a differential drive in that frame ($v_y$ is projected out), and the two
roller wheels in front receive the speeds that keep them rolling without fighting the fixed axle.

## 7. Dispatch by κ and topology

$\kappa$ selects a controller family, and the wheel topology decides whether a stock controller of
that family can be used (`controller_family()`, `_matches_canonical_topology()`):

| $\kappa$ | Topology required for the stock controller | Controller |
|---|---|---|
| (2, 0) | exactly two driven wheels, both fixed | `diff_drive_controller` |
| (1, 1) | three or four driven wheels, one or two of them steerable | `ackermann_steering_controller` (two steerable) or `tricycle_steering_controller` (one) |
| (3, 0) | exactly four driven wheels, all roller wheels | `mecanum_drive_controller` |
| anything else, or topology not matched | | `forward_command_controller` driven by the generated kinematic bridge |

Castors are not counted as driven wheels. The heterogeneous configuration has $\kappa = (2,0)$ but
four driven wheels, so it takes the last row. See [controller_Generator.md](controller_Generator.md).

The navigation class is `omnidirectional` when $\delta_m = 3$, `car_like` when $\kappa = (1,1)$ and
`nonholonomic` otherwise (`planner_class()`). The condition $\delta_m + \delta_s = 3$ is not used: a
(2,1) or (1,2) platform reaches every direction only after reorienting its wheels.

**Rejection set.** The generation map is partial. `rejection_reason()` returns a reason, and
`generate_package` writes nothing, when $\delta_m = 0$ at the stored steering angles, when $\kappa$ is not
one of the five classes of Campion et al. ((3,0), (2,0), (2,1), (1,1), (1,2)), or when
$\kappa \in \{(2,1), (1,2)\}$. Configurations whose topology does not fit a stock controller and that
contain steerable wheels are rejected by the controller generator; configurations that violate the
round-trip condition are rejected when loaded; roller wheels need $|\alpha_i| < 90^\circ$.

## 8. Quantities derived for car-like platforms, κ = (1, 1)

All of them are computed in `urdf_generator.py` and `nav2_generator.py` from the configuration; none
is typed twice.

**Minimum turning radius** of the navigation frame, with $\delta_{max}$ the steering limit of the
equivalent bicycle (`MAX_STEER_ANGLE` = 0.6109 rad = 35°):

$$R_{min} = \frac{l}{\tan\delta_{max}} \qquad (\texttt{min\_turning\_radius}).$$

For `ackermann.yaml`, $l = 0.5$ m gives $R_{min} = 0.714$ m.

**Steering joint limit.** At radius $R_{min}$ the inner wheel, at lateral distance $e_i$ from the
centerline, must steer more than the bicycle angle:

$$\gamma_i^{lim} = \arctan\frac{l}{R_{min} - e_i} \qquad (\texttt{steer\_joint\_limit}).$$

With $e_i = 0.2$ m this is 0.7716 rad.

**Proposition (steering limit).** The midpoint of the traction axle can follow every arc of radius
$R \geq R_{min}$, in both directions, if and only if every steering joint can reach
$\arctan\bigl(l/(R_{min} - e_i)\bigr)$. *Proof.* The center of rotation lies on the traction axle
(previous proposition); wheel $i$ must point perpendicular to the segment from that center to its
kingpin, which needs $\arctan(l/(R \mp e_i))$; the largest value over all admissible arcs is the inner
one at $R = R_{min}$, and an arc of that radius towards the wheel's side needs exactly it. $\square$ If every joint were limited to $\delta_{max}$, the vehicle
could only follow a radius of 0.914 m and the planner would ask for arcs it cannot drive.

**Footprint.** Convex hull of the chassis rectangle and of every wheel body. A steerable wheel of
radius $\rho$ and width $w$ is bounded by a circle of radius $\sqrt{\rho^2 + w^2/4}$, because its
outline changes with the steering angle (`_footprint`, `_wheel_extent`).

**Curvature lookahead** of the pursuit controller:

$$L = \min\bigl(0.6,\; 0.5\,R_{min}\bigr).$$

A lookahead close to $R_{min}$ makes the vehicle leave the last arc early and arrive with a heading
error at the edge of the tolerance.

**Dead-end back-up** (only when reversing is disabled). A vehicle whose nose is at a wall needs room
for a forward arc. With $w_{fp}$ the footprint width and $a_f$ the distance from the navigation frame
to the front of the footprint:

$$d_{back} = \sqrt{\left(R_{min} + \tfrac{w_{fp}}{2}\right)^2 + a_f^2} \; - \; a_f
\qquad (\texttt{dead\_end\_backup\_distance}).$$

## 9. World and map

The Gazebo world and the occupancy map are rasterized from one `WorldSpec` (a room and a list of
rectangles), so the map is consistent with what the LiDAR sees by construction. A room of area $A$ at
resolution $\varepsilon$ costs $A/\varepsilon^2$ cells.

## 10. Cost

For $n$ wheels with at most $k$ rollers each, a room of area $A$ and map resolution $\varepsilon$:

$$T(n) = O\!\left(nk + n\log n + \frac{A}{\varepsilon^2}\right).$$

The first term is the instantiation of links and joints, the second the convex hull of the footprint,
and the third the map, which does not depend on the number of wheels. `experiments/scaling.py`
measures the first two.

## References

* G. Campion, G. Bastin, B. D'Andréa-Novel, "Structural properties and classification of kinematic
  and dynamic models of wheeled mobile robots", *IEEE Transactions on Robotics and Automation*, 1996.
* P. F. Muir, C. P. Neuman, "Kinematic modeling of wheeled mobile robots", *Journal of Robotic
  Systems*, 1987.
* D. Dolgov, S. Thrun, M. Montemerlo, J. Diebel, "Path planning for autonomous vehicles in unknown
  semi-structured environments", *International Journal of Robotics Research*, 2010.
