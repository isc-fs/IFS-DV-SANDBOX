# Topic contract

The only thing every node must respect. Constants for all of these are
in `sandbox_tools/contract.py` (`from sandbox_tools import contract`).

## Pipeline topics

| Topic | Type | Frame | Rate | Published by | Notes |
|---|---|---|---|---|---|
| `/sandbox/odom` | `nav_msgs/Odometry` | `odom` → `base_link` | ~100 Hz | odometry | `twist.twist.linear.x` = forward speed. Also broadcast as TF `odom → base_link`. The `odom` frame starts on the start pose |
| `/sandbox/cones` | `sandbox_msgs/ConeArray` | `base_link` | per scan (10 Hz) | perception | `header.stamp` = stamp of the LiDAR scan |
| `/sandbox/pose` | `nav_msgs/Odometry` | `map` → `base_link` | ≥ 10 Hz | slam | `twist.twist.linear.x` = forward speed (control uses it). SLAM also broadcasts TF `map → odom` (its correction) |
| `/sandbox/map` | `sandbox_msgs/ConeArray` | `map` | ~10 Hz | slam | the whole map every time, not just new cones |
| `/sandbox/path` | `nav_msgs/Path` | `map` | ~10 Hz | planning | first point = the car, ordered in driving direction |
| `/control_command` | `fs_msgs/ControlCommand` | n/a | 40 Hz | control | `throttle` [0,1], `brake` [0,1], `steering` [-1,1], **+ = right** (car convention, as in IFSSIM and IFS09). 1 = 22.4° at the wheels |
| `/motor_command` | `sandbox_msgs/MotorCommand` | n/a | 40 Hz | powertrain (or your control) | `left`, `right` torque of the two rear motors, normalised to max forward torque: `1` = full drive, `0` = coast, `-0.2` = full regen (regen is limited to 20 % of forward torque). Made from `/control_command` by the `powertrain` node |

### Rear motors, regen and electronic differential

Step-by-step guide with examples: [POWERTRAIN.md](POWERTRAIN.md). Reference:

The car has two rear motors, one per wheel. You can stay with `/control_command` (easy) or take over the motors (full):

- **Default: off.** Publish `/control_command` and the car behaves as it always did (throttle `[0, 1]`, brake, no regen). Nothing changes unless you opt in.
- **`sb-launch powertrain:=true`.** The `powertrain` node turns `/control_command` into `/motor_command`: equal torque on both motors, throttle `[-0.2, 1]` where negative is regen (max 20 % of forward torque, faded out below 2 m/s). In the two-motor modes `brake` is the **emergency brake only**: it cuts the motors and the mock warns. Leave it at 0 and slow down with negative throttle.
- **`sb-launch powertrain:=true ediff:=true`.** Also the electronic differential: less torque to the inner wheel in a turn, more to the outer one (the sum stays the same). Switch it at runtime with `ros2 param set /powertrain ediff true`. `ediff:=true` alone is an error.
- **Full control.** Leave the node off and publish `/motor_command` yourself, for your own torque vectoring and regen strategy. You still publish `/control_command` for steering (and the emergency brake).
- **Pitfalls of full control** (each one prints a warning, or an error at launch, so none is silent):
  - Don't run `powertrain:=true` and your own `/motor_command` publisher together: they fight over the topic. The powertrain node warns when it sees a second publisher.
  - Torque outside `[-0.2, 1]` is clipped (regen is capped at 20 %).
  - If `/motor_command` stops for more than 0.5 s, the mock falls back to the `/control_command` throttle on both motors, with no regen.
  - While your `/motor_command` arrives, the `throttle` in `/control_command` is ignored. Steering and the emergency `brake` still come from it.
  - IFSSIM ignores `/motor_command`: `powertrain:=true` there is an error (also in `sb-score`), and publishing your own makes the monitor warn.
  - Minimal example: add `self.pub_motor = self.create_publisher(MotorCommand, contract.MOTOR_COMMAND, 10)` (`from sandbox_msgs.msg import MotorCommand`) and call `self.pub_motor.publish(MotorCommand(left=0.6, right=0.4))` next to the `ControlCommand` in `tick()`.
- `sandbox_tools.powertrain.split_torque` is the same maths as a plain function, if you want to reuse it.
- In the mock sim each motor pushes its own wheel: a torque difference is a yaw moment that turns the car, and `/motor_rpm_left` / `/motor_rpm_right` show the wheel speeds. With the e-diff on, the outer motor helps the car rotate; with equal torques it does not. IFSSIM has one drivetrain: the bridge ignores `/motor_command` and keeps using `/control_command`, so there the two motors are not modelled yet.

## From the simulator

| Topic | Type | Frame | Rate | Notes |
|---|---|---|---|---|
| `/lidar_points` | `sensor_msgs/PointCloud2` | `hesai_lidar` | 10 Hz | fields `x y z intensity` (float32). Sensor 1.10 m above ground, 120° FOV, ~30 m range. Ground at z ≈ 0 on IFSSIM, z ≈ −1.10 on the mock. IFSSIM: ~16 k points/scan, mock: ~75 k |
| `/lidar_points/viz` | `sensor_msgs/PointCloud2` | `hesai_lidar` | 10 Hz | lighter copy, for the visualiser (Foxglove) only |
| `/imu` | `sensor_msgs/Imu` | `imu_link` | 400 Hz (mock 100) | angular velocity + linear acceleration, with noise and bias |
| `/clock` | `rosgraph_msgs/Clock` | n/a | | simulation time, all nodes use it |
| `/testing_only/odom` | `nav_msgs/Odometry` | `odom` (= `map`) | ~100 Hz | **ground truth** pose + twist. Not available on the real car |
| `/testing_only/track` | `fs_msgs/Track` | `odom` (= `map`) | latched | **ground truth** cones |

Also published: `/motor_rpm` (Float32, motor RPM; speed ≈ rpm × 0.00727 m/s),
`/steering_angle` (Float32, road-wheel angle in rad), `/brake_pressure`.
IFSSIM also has `/gss` and `/gps`. See the IFSSIM docs (REFERENCE.md).

**Real car bag** (`real-bag` scenario): the same topic names, but the LiDAR
is the real Hesai: 174 k points per scan at ~8.7 Hz, extra fields `ring`
(uint16) and `timestamp` (float64, per point). `/tf_static` says the LiDAR is
0.913 m above `base_link`, but the sensor is pitched: in the data the ground
is ~0.5 m below it near the car and rises with distance. No `/testing_only/*`
ground truth.

## Tools

| Topic | Type | From |
|---|---|---|
| `/lidar_points_skewed` | `PointCloud2` + field `t` (s, relative to stamp) | `lidar_skewer` (`skew:=true`) |
| `/sandbox/viz/{cones,map,track}` | `visualization_msgs/MarkerArray` | `visualizer` |
| `/sandbox/control/lookahead` | `geometry_msgs/PointStamped` | control baseline (optional for yours) |
| `/sandbox/monitor` | `std_msgs/String` | `monitor`: laps, cone hits |
| `/sandbox/monitor/pose_error` | `std_msgs/Float32` | `monitor`: distance between `/sandbox/pose` and ground truth (at the pose's timestamp) |

## Messages

```
# sandbox_msgs/Cone
uint8 YELLOW=0        # right side of the track
uint8 BLUE=1          # left side
uint8 ORANGE_BIG=2    # start/finish
uint8 ORANGE_SMALL=3
uint8 UNKNOWN=4
float64 x
float64 y
uint8 color
float32 confidence    # 0..1

# sandbox_msgs/ConeArray
std_msgs/Header header
Cone[] cones
```

Same colour numbers as `fs_msgs/Cone` used by the sim and the real
pipeline.

## Node names

Whatever you run as a stage gets the stage's name: `/odometry`,
`/perception`, `/slam`, `/planning`, `/control`. Ground-truth perception is
`/gt_cones`, ground-truth odometry `/gt_odom`.

TF tree: `map → odom` (SLAM), `odom → base_link` (odometry),
`base_link → hesai_lidar / imu_link` (static, from the simulator). Parameter files use these names.

## Want to add something?

You can publish any extra topic you like (debug info, intermediate
results), preferably under `/<yourname>/...`. Just don't change the
topics above: other people's nodes rely on them.
