# cone_follower_control

The `cone_follower_control` package implements the lateral and longitudinal control logic for the autonomous cone-following vehicle. It specifically uses an **Adaptive Pure Pursuit** algorithm to track the generated centerline trajectory.

## Nodes

### pure_pursuit_node

This node subscribes to the planned centerline and vehicle odometry to compute the optimal steering angle and speed commands.

#### Subscribed Topics

| Topic | Type | Description |
|---|---|---|
| `/centerline` | `nav_msgs/msg/Path` | The target trajectory to follow. |
| `/testing_only/odom` | `nav_msgs/msg/Odometry` | Current pose and velocity of the vehicle. |

#### Published Topics

| Topic | Type | Description |
|---|---|---|
| `/control_command` | `fs_msgs/msg/ControlCommand` | Actuation commands including steering, throttle, and brake. |
| `/lookahead_marker` | `visualization_msgs/msg/Marker` | RViz markers for the interpolated target point and the closest point on path. |
| `/control_debug_markers` | `visualization_msgs/msg/MarkerArray` | Diagnostic RViz overlays: floating 3D status HUD, lookahead circle, target ray, predicted steering arc, curvature window, and path waypoints/endpoints. |

#### Parameters

| Parameter | Type | Default | Description |
|---|---|---|---|
| `wheelbase` | `double` | `2.7` | The distance between the front and rear axles of the vehicle (meters). |
| `rear_axle_offset` | `double` | `0.70` | Distance behind the odometry frame origin to the Pure Pursuit reference point (meters); prevents inside rear-wheel corner cutting. |
| `lookahead_k` | `double` | `1.20` | Velocity-proportional lookahead gain ($L_d = k \cdot v$). |
| `lookahead_min` | `double` | `3.5` | Minimum allowable lookahead distance (meters). |
| `lookahead_max` | `double` | `10.0` | Maximum allowable lookahead distance (meters). |
| `lookahead_curvature_k`| `double` | `1.5` | Gain for decreasing lookahead distance in sharp turns. |
| `lookahead_error_k` | `double` | `0.2` | Gain for increasing lookahead distance based on lateral error to smooth recovery. |
| `curvature_window_dist` | `double` | `6.0` | Arc-length step (meters) between the three sample points used for curvature estimation. |
| `target_velocity` | `double` | `3.0` | Base target cruise velocity (m/s). |
| `steering_gain` | `double` | `-1.0` | Final multiplier for the steering command (used for direction correction). |
| `kp_v` | `double` | `0.25` | Proportional gain for velocity PID control. |
| `ki_v` | `double` | `0.05` | Integral gain for velocity PID control. |
| `kd_v` | `double` | `0.01` | Derivative-on-measurement gain (damps filtered acceleration without setpoint kick). |
| `max_throttle` | `double` | `0.5` | Upper clamp on throttle output for smooth acceleration. |
| `brake_deadband` | `double` | `0.15` | Overspeed coasting band (m/s) above `v_limit` before active braking engages. |

## Algorithm: Adaptive Pure Pursuit

The node implements an enhanced Pure Pursuit algorithm where the lookahead distance ($L_d$) is dynamically adjusted to balance stability and tracking performance.

### 1. Dynamic Lookahead Scaling
The base lookahead distance is calculated as $L_d = K \cdot V$. This is further modified by path curvature ($\kappa$) and lateral error ($e_{lat}$):

$$L_d = \max\left(L_{min}, \min\left(L_{max}, \frac{K \cdot V}{1 + k_c \cdot \kappa} + k_e \cdot e_{lat}\right)\right)$$

- **Curvature Compensation ($k_c$):** Reduces $L_d$ on sharp turns to prevent corner cutting.
- **Error Compensation ($k_e$):** Increases $L_d$ when the vehicle is far from the path to ensure a smooth, non-oscillatory approach back to the centerline.

### 2. Curvature Estimation
Path curvature ($\kappa$) is estimated using a robust window-based method that calculates the angular change over a smoothed segment of the path, divided by the arc length ($ds = \Delta \theta / \Delta s$). On shorter visible camera horizons, the chord scales down gracefully (down to 4 m) and is asymmetrically filtered (fast attack on corner entry, smooth decay on exit/dropouts) to ensure stable speed transitions.

### 3. Longitudinal Control
The target speed is automatically reduced in high-curvature sections:
$$V_{limit} = \frac{V_{target}}{1 + 5.0 \cdot \kappa}$$
A derivative-on-measurement PID controller maps velocity error to continuous throttle and brake commands (never commanding throttle above $V_{limit}$ and applying fail-safe braking if the lookahead target is lost).

## TODOs
- [x] **PID Speed Control:** Replace the current P-controller with a full PID (Proportional-Integral-Derivative) loop to eliminate steady-state velocity error and improve acceleration smoothness.
- [ ] **Dynamic Gains:** Implement gain scheduling for the PID controller based on the current velocity and track surface conditions.
