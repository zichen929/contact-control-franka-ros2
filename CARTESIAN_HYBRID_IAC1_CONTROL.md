# Cartesian hybrid IAC1 controller

`cartesian_hybrid_iac1_controller` ports the IAC1E2 contact loop from
`contact-control-franka/src/cartesian_iac1_tracking_control.cpp`. It holds the
activation pose while taring the base-frame X/Z force, then ramps compression
along the nominal surface normal. After 30 ms of confirmed contact, it starts
a quintic path from the measured contact point and adapts the surface normal
throughout the run. Pinocchio supplies the reduced task inertia, model bias,
and their kinematic inputs. The planar wrench maps through the tool Jacobian
to joints 2 and 4, while the other five joints hold their activation angles.

## Configure and run

In [the YAML](cartesian_hybrid_iac1_controller.yaml), set `force_target` in
newtons and `x_offset_m` and `z_offset_m` as signed base-frame offsets along
the surface. The supplied YAML sets 3 N with a 0.1 s force ramp and a
40-second trajectory of +100 mm in X and 0 mm in Z.
`nominal_angle_rad` is the starting tangent direction measured from +X
toward +Z. `run_duration_s` starts at confirmed contact and must cover
`trajectory_duration_s`. A longer run holds the final reference. The
controller slews effort to zero when the run completes or a guard trips.

The controller uses the same tool transforms and force interfaces as the
[Cartesian force controller](CARTESIAN_FORCE_CONTROL.md). It uses the
inertias in `robot_description` for the tool and robot dynamics and relies
on the backend for gravity compensation.

In a sourced Docker shell, build the package, then restart Franka bringup
so the controller manager loads the rebuilt library. In a second shell,
load the controller inactive.

```bash
cd /ros2_ws
colcon build --symlink-install --packages-select fr3_contact_controller
source install/setup.bash
```

```bash
source /ros2_ws/install/setup.bash
cd /ros2_ws/src/fr3_contact_controller
ros2 run controller_manager spawner cartesian_hybrid_iac1_controller \
  --param-file "$PWD/cartesian_hybrid_iac1_controller.yaml" --inactive
```

Deactivate any other arm command controller. Position the tool manually,
stationary and unloaded, within 10 mm of the surface with the planned
path clear. Activate the controller once it is in position. The search
ends after four seconds or 10 mm of planar travel if contact is unconfirmed.
Deactivate at the end of the run to release the effort interfaces.

```bash
ros2 control set_controller_state cartesian_hybrid_iac1_controller active
# After the run:
ros2 control set_controller_state cartesian_hybrid_iac1_controller inactive
```

## Record and plot

Start the recorder in a separate sourced Docker shell before activation.

```bash
cd /ros2_ws/src/fr3_contact_controller
mkdir -p data/cartesian_hybrid_iac1_controller
ros2 bag record -o data/cartesian_hybrid_iac1_controller/iac1_tracking_run \
  /cartesian_hybrid_iac1_controller/force_tracking /joint_states
```

After the run, stop the recorder with Ctrl+C. From the package directory
on the host, open the plot in your plotting environment.

```bash
python scripts/plot_cartesian_hybrid_iac1_controller.py \
  data/cartesian_hybrid_iac1_controller/iac1_tracking_run
```

Measured force is the tared X/Z force magnitude. The commanded compression
is signed with a 10 N upper bound, and the total planar wrench has its own
norm limit. Stop codes 17–19 indicate an effective angle, motion
acceleration, or task wrench limit, respectively.
