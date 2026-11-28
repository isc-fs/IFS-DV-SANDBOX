# Two rear motors (optional)

Next year's car has **two motors, one per rear wheel**, with regenerative
braking limited to **20 % of the forward torque**. The sandbox lets you try
that control interface. **It is optional and off by default:** if you do
nothing, the car drives exactly as before (`throttle`, `brake`, `steering`
on `/control_command`).

It only works on the mock sim (`sim:=mock`). IFSSIM has one drivetrain.

## Three ways to drive

| | What you run | What you publish | What you get |
|---|---|---|---|
| **1. As before** (default) | `sb-launch sim:=mock` | `/control_command` | Throttle `[0, 1]` on both motors, `brake` slows the car, no regen. Exactly the old behaviour |
| **2. Two motors, equal torque** | `sb-launch sim:=mock powertrain:=true` | `/control_command` | The `powertrain` node drives both motors with the same torque. Throttle `[-0.2, 1]`: negative is regen. Behaves like one motor with an open differential |
| **2b. + electronic differential** | `sb-launch sim:=mock powertrain:=true ediff:=true` | `/control_command` | Same, plus less torque on the inner wheel in a turn and more on the outer one (same total) |
| **3. Granular** | `sb-launch sim:=mock` | `/control_command` **and** `/motor_command` | You command each motor yourself |

`ediff:=true` without `powertrain:=true` is an error. Change the e-diff while running:
`ros2 param set /powertrain ediff true`.

**Your control code is the same in 2 and 2b**: only the torque split
changes. That is how you compare one motor with two: run 2 (equal torque)
and 2b (e-diff) with the same node.

### Test every variant at once

```bash
sb-score --powertrain all control:=alice_pipeline/control     # default, regen, ediff one after the other
sb-score --powertrain ediff control:=alice_pipeline/control   # just one: default | regen | ediff
sb-score --powertrain all --scenario mock-all                 # every variant on every mock track
```

`powertrain:=true` / `ediff:=true` work too. Runs get `+regen` / `+ediff`
in the Control cell of the leaderboard, so the variants are separate rows.
Mock scenarios only.

## Accelerate and brake with throttle only

In the two-motor modes (2, 2b and 3) **speed control is the throttle only,
in `[-0.2, 1]`**: positive drives, negative is regen. Below -0.2 it is
clipped (the regen limit). Regen fades out below 2 m/s, so the car rolls the
last bit to a stop. The fade is the car's (the mock sim applies it), so it is
the same whether the `powertrain` node or your own `/motor_command` asks for regen. With `ediff:=true` the regen is split between the wheels
like the drive torque.

**`brake` is the emergency brake**, not for driving. Any `brake > 0` cuts
both motors and stops the car hard, and the mock warns
`EMERGENCY brake ... use negative throttle`. Keep it for real emergencies
(lost path, lost pose); a controller that uses it to slow down for corners
is doing it wrong. Leave it at 0.

```python
u = kp * (v_target - speed)            # + accelerate, - decelerate
throttle = max(-0.2, min(1.0, u))
self.pub.publish(ControlCommand(throttle=throttle, steering=-float(steering), brake=0.0))
```

Regen brakes gently (about 1.6 m/s² plus drag on the mock), so start
slowing down early: limit how fast your target speed can drop before a corner.

### Example: `control_twomotor`

A complete controller that does exactly this, to read and copy:
[`sandbox_pipeline/control_twomotor.py`](../ros2_ws/src/sandbox_pipeline/sandbox_pipeline/control_twomotor.py).
Same steering as the baseline, plus a speed profile that looks along the
path and only goes as fast as regen can still slow it down for every bend
ahead. Throttle only, `brake` stays 0.

```bash
sb-launch sim:=mock powertrain:=true control:=control_twomotor
sb-score --powertrain regen control:=control_twomotor --scenario mock-all
```

Tune it live: `ros2 param set /control v_max 6.0` (straights),
`a_lat` (how hard into the bends), `a_dec` (the regen braking it plans with).
Without `powertrain:=true` it warns: negative throttle is ignored there.

## Granular control: `/motor_command`

`sandbox_msgs/MotorCommand`: `left` and `right`, normalised to the motor's
maximum forward torque.

```
 1.0  full forward torque
 0.0  coast
-0.2  full regen   (regen is limited to 20 % of the forward torque)
```

You still publish `/control_command`: **steering** and the emergency
**brake** come from it. While your `/motor_command` arrives, the `throttle`
in `/control_command` is ignored.

In your control node (copy of `templates/my_pipeline/.../control.py`):

```python
from sandbox_msgs.msg import MotorCommand           # new import

# in __init__:
self.pub_motor = self.create_publisher(MotorCommand, contract.MOTOR_COMMAND, 10)

# in tick(), next to the ControlCommand (compute() gives + = left steering):
base = float(throttle)
bias = 0.15 * float(steering)          # a bit more torque on the outer wheel
self.pub_motor.publish(MotorCommand(left=base - bias, right=base + bias))
```

The mock prints a one-time warning that the `throttle` in `/control_command`
is ignored. That is expected here, and it goes away if you publish
`throttle=0` there.

For a left turn (`steering > 0`) the right wheel is the outer one, so it gets
more torque; that bias is a very simple torque vectoring. Replace it with
your own: a yaw-rate controller, regen on corner entry, per-wheel traction
limits...

The maths of the built-in e-diff is also available as a function:
`sandbox_tools.powertrain.split_torque(throttle, brake, steering, ediff=True)`.

## Things that go wrong (and what tells you)

| Mistake | What happens |
|---|---|
| `powertrain:=true` **and** your own `/motor_command` publisher | They fight over the topic. The `powertrain` node warns |
| Torque outside `[-0.2, 1]` | Clipped. The mock sim warns once |
| `/motor_command` stops for more than 0.5 s | The mock goes back to the `/control_command` throttle on both motors. It warns once |
| Your `/motor_command` is active and `/control_command` has a throttle | The throttle is ignored. The mock sim warns once |
| `powertrain:=true` with `sim:=ifssim` (or `sb-score` on an IFSSIM scenario) | Error at launch |
| Your own `/motor_command` on IFSSIM | Ignored. The monitor warns |
| `ediff:=true` without `powertrain:=true` | Error at launch |
| `brake > 0` in a two-motor mode | Emergency brake: motors cut, hard stop. The mock warns (every 5 s while it lasts) |

## The mock sim's model, and numbers to confirm

**The mock has unlimited grip**: tyres never slide or spin. So it can teach
the interface, regen-only braking and the speed planning it forces on you,
but **the e-diff and torque vectoring can't make you faster on it yet**: in
a real car they matter because the inner rear wheel loses load and grip in a
bend, and the mock doesn't model that. A grip model is planned once the
car's real parameters are known.

Each motor pushes its own wheel, so a torque difference turns the car (a yaw
moment, damped by the tyres). `/motor_rpm_left` and `/motor_rpm_right` show
the wheel speeds: the inner wheel runs slower in a turn.

It is not real physics. These values are **placeholders**, not measured on
the car. They are parameters, so check them against the real car:

| Value | Where | Placeholder |
|---|---|---|
| Rear track width | `track_width` on `/powertrain` and `/mock_sim` (set both) | 1.2 m |
| Car mass | `mass` on `/mock_sim` | 230 kg |
| Yaw inertia | `yaw_inertia` on `/mock_sim` | 110 kg m² |
| Yaw damping | `yaw_damping_tau` on `/mock_sim` | 0.15 s |
| Regen fade-out speed | `regen_fade_speed` on `/mock_sim` | 2 m/s |
| Regen limit | `REGEN_LIMIT` in `sandbox_tools/powertrain.py` | 20 % (team spec) |

On the baseline control, regen and the e-diff change the lap time by only
about 0.02 s on the mock. They matter when you use them on purpose.
