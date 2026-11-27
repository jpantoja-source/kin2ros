# UML diagrams

The diagrams are written in Mermaid, which GitHub renders directly. They describe the code as it is;
the class and function names are the ones in `kin2ros_generator/`.

## 1. Class diagram of the model

```mermaid
classDiagram
    class Wheel {
        +str name
        +float x
        +float y
        +float radius
        +str wheel_type
        +float beta
        +bool steer_actuated
        +str steering_group
        +float alpha
        +int num_rollers
        +is_roller bool
        +rolling_direction() ndarray
        +rolling_direction_perp() ndarray
        +position_perp() ndarray
    }
    class KinematicConfig {
        +str name
        +list wheels
        +dict chassis
        +str navigation_frame
        +bool reversing
        +validate()
        +assemble_jacobians() tuple
        +mobility() tuple
        +controller_family() str
        +planner_class() str
        +fixed_axle_midpoint() tuple
        +navigation_reference() tuple
        +in_navigation_frame() KinematicConfig
        +feasible_projection() ndarray
        +wheel_speed_map() ndarray
        +twist_estimator() ndarray
        +apply_ackermann_linkage() KinematicConfig
    }
    class WorldSpec {
        +float room_x
        +float room_y
        +float wall_thickness
        +float wall_height
        +float obstacle_height
        +float margin
        +float resolution
        +list obstacles
        +walls() list
        +validate()
    }
    class GenerationReport {
        +str name
        +tuple kappa
        +str controller_family
        +str planner_class
        +float elapsed_seconds
        +list files_written
    }
    class Kinematics {
        +ndarray W
        +ndarray E
        +wheel_speeds(vx, vy, wz) ndarray
        +twist(wheel_speeds) ndarray
        +integrate(xi, dt)
    }
    KinematicConfig "1" *-- "1..*" Wheel : wheels
    KinematicConfig ..> GenerationReport : generate_package
    WorldSpec ..> GenerationReport : generate_package
    KinematicConfig ..> Kinematics : W and E written to controllers.yaml
```

`Kinematics` is the numerical core of the generated bridge node. It lives in the generated script,
not in the generator package.

## 2. Module dependencies

An arrow means "imports from". Each shared quantity has one producer, and the arrows show who reads
it.

```mermaid
flowchart TD
    cli[cli.py] --> loader[config_loader.py]
    cli --> pipeline[pipeline.py]
    cli --> validate[validate.py]
    loader --> kin[kinematics.py]
    pipeline --> urdf[urdf_generator.py]
    pipeline --> gz[gazebo_generator.py]
    pipeline --> world[world_generator.py]
    pipeline --> ctrl[controller_generator.py]
    pipeline --> bridge[bridge_generator.py]
    pipeline --> nav[nav2_generator.py]
    pipeline --> bt[behavior_tree_generator.py]
    pipeline --> tf[tf_generator.py]
    pipeline --> launch[launch_generator.py]
    urdf --> kin
    gz --> kin
    ctrl --> kin
    nav --> urdf
    nav --> gz
    nav --> ctrl
    nav --> bt
    launch --> ctrl
    launch --> nav
    launch --> bt
    launch --> gz
    launch --> world
    validate --> bt
```

## 3. Sequence of one generation

```mermaid
sequenceDiagram
    actor User
    participant CLI as cli.main
    participant L as config_loader
    participant K as KinematicConfig
    participant P as pipeline.generate_package
    participant G as generators
    participant V as validate

    User->>CLI: kin2ros config.yaml -o src --validate
    CLI->>L: load_config(path)
    L->>K: KinematicConfig(wheels, chassis)
    L->>K: validate()
    L->>K: apply_ackermann_linkage()
    L-->>CLI: cfg
    CLI->>P: generate_package(cfg, out)
    P->>G: generate_world_sdf, generate_map
    P->>G: generate_urdf, generate_gazebo_snippet
    P->>K: mobility(), controller_family()
    P->>G: generate_controller_config
    P->>G: generate_nav2_params
    P->>G: generate_behavior_trees
    P->>G: derive_tf_tree
    P->>G: generate_launch_and_rviz
    P-->>CLI: GenerationReport
    CLI->>V: validate_package(pkg_dir)
    V-->>CLI: six results
    CLI-->>User: summary, exit status
```

## 4. Activity: selection by κ

```mermaid
flowchart TD
    A["C1f, C1s: one row per fixed wheel and per steering group"] --> B["delta_m = 3 - rank [C1f; C1s]"]
    B --> C["delta_s = rank C1s (nondimensional rank, rtol 1e-6)"]
    C --> D{"kappa and topology"}
    D -->|"(2,0), two fixed wheels"| E[diff_drive_controller]
    D -->|"(3,0), four roller wheels"| F[mecanum_drive_controller]
    D -->|"(1,1), one or two steerable wheels"| G[ackermann_steering_controller or tricycle_steering_controller]
    D -->|"no stock controller fits"| H[forward_command_controller and kinematic bridge]
    E --> N1[NavFn, RPP with rotation to heading, standard tree without Spin]
    H --> N1
    F --> N2[NavFn, MPPI Omni, AMCL omni model, standard tree without Spin]
    G --> N3[Smac Hybrid-A*, RPP without rotation in place, event replanning]
    N3 --> R{"reversing"}
    R -->|"true (default)"| R1[Dubins planner first, second planner server with Reeds-Shepp as fallback]
    R -->|"false"| R2[Dubins planner only, dead-end back-up as first recovery]
```

## 5. Components at run time

```mermaid
flowchart LR
    subgraph Simulation
        GZ[Gazebo Harmonic]
        GRC[gz_ros2_control]
    end
    subgraph Control
        CM[controller_manager]
        JSB[joint_state_broadcaster]
        CTRL[controller]
        BR[kin2ros_kinematic_bridge]
        RSP[robot_state_publisher]
    end
    subgraph Navigation
        MAP[map_server]
        AMCL[amcl]
        PL[planner_server]
        PLR[reversing/planner_server]
        CS[controller_server]
        BS[behavior_server]
        BTN[bt_navigator]
    end
    GZ -- /scan --> AMCL
    GZ -- /scan --> CS
    GZ -- /scan --> PL
    GRC <--> CM
    CM --> JSB
    CM --> CTRL
    JSB -- /joint_states --> RSP
    JSB -- /joint_states --> BR
    CTRL -- odometry and TF odom to base_footprint --> AMCL
    BR -. wheel speeds .-> CTRL
    MAP -- /map --> AMCL
    MAP -- /map --> PL
    AMCL -- TF map to odom --> BTN
    BTN --> PL
    BTN -.-> PLR
    BTN --> CS
    BTN --> BS
    CS -- TwistStamped --> CTRL
    CS -. TwistStamped .-> BR
    BS -- TwistStamped --> CTRL
```

Dashed edges exist only for some platforms: the bridge for layouts without a stock controller, and
`reversing/planner_server` for car-like platforms with reversing enabled.

## 6. State diagram of the car-like behavior tree (forward first)

```mermaid
stateDiagram-v2
    [*] --> PlanForward
    PlanForward --> FollowForward : path found
    PlanForward --> PlanReversing : no forward path
    PlanReversing --> FollowReversing : path found
    PlanReversing --> Recovery : no path
    FollowForward --> PlanForward : goal updated or path invalid
    FollowReversing --> PlanForward : every cycle
    FollowForward --> Recovery : controller failure
    FollowReversing --> Recovery : controller failure
    Recovery --> PlanForward : back up 0.30 m, clear costmaps or wait
    FollowForward --> [*] : goal reached
    FollowReversing --> [*] : goal reached
```

While the vehicle follows a reversing path, the forward planner is asked again on every cycle, and the
tree returns to a forward path as soon as one exists. Every recovery ends with a new plan from the
current pose.

## 7. TF tree

```mermaid
flowchart TD
    map -->|amcl| odom
    odom -->|controller or bridge| base_footprint
    base_footprint -->|fixed| base_link
    base_link -->|fixed| laser_link
    base_link -->|continuous| fixed_wheel["&lt;wheel&gt;_wheel (fixed wheel, roller hub)"]
    base_link -->|fixed| castor["&lt;wheel&gt;_wheel (castor)"]
    base_link -->|revolute| steer["&lt;wheel&gt;_steer_link"]
    steer -->|continuous| steered_wheel["&lt;wheel&gt;_wheel"]
    fixed_wheel -->|continuous| roller["&lt;wheel&gt;_roller&lt;i&gt;_link (roller wheels)"]
```

Frame counts of the four case studies: differential 7, Ackermann 9, heterogeneous 25, Mecanum 43.

## 8. Validation

```mermaid
flowchart LR
    PKG[generated package] --> V1[V1 urdf_well_formed]
    PKG --> V2[V2 joint_crossrefs]
    PKG --> V3[V3 tf_tree_connected]
    PKG --> V4[V4 wheels_touch_ground]
    PKG --> V5[V5 artifact_completeness]
    PKG --> V6[V6 nav2_consistency]
    V1 --> R[passed / total]
    V2 --> R
    V3 --> R
    V4 --> R
    V5 --> R
    V6 --> R
```
