# `fr3_contact_controller`

ROS 2 controllers for the Franka FR3. Set up `franka_ros2` first, then add
this package to its workspace.

## 1. Set up Franka ROS 2

| Component | Version |
| --- | --- |
| Host OS | Ubuntu 24.04 LTS |
| Docker | Engine 28.2.2 and Compose v2.36.2 used during development |
| ROS 2 | Jazzy, provided by Franka's Docker image |
| Franka ROS 2 | `v3.6.1` |
| libfranka | `0.20.5` |
| franka_description | `2.9.0` |
| ros2_control | `jazzy` branch from the upstream manifest |
| FR3 system image | `5.9.2` on the development robot |

Install Git, Docker Engine, and the Compose plugin on the host.
[Docker installation on Ubuntu](https://docs.docker.com/engine/install/ubuntu/)

Clone the development release and follow its Docker Compose installation
through building and sourcing the Franka workspace. The upstream dependency
setup installs libfranka and Pinocchio in the container.
[Franka ROS 2 Docker instructions](https://github.com/frankarobotics/franka_ros2/blob/v3.6.1/README.md#option-a-using-docker-compose)

```bash
git clone --branch v3.6.1 --single-branch \
  https://github.com/frankarobotics/franka_ros2.git franka_ros2_jazzy
cd franka_ros2_jazzy
```

If the upstream image build reports that UID or GID `1000` already exists,
insert this step in the upstream `Dockerfile` immediately before its
`RUN groupadd` step, then rebuild. The Ubuntu base image already has an
`ubuntu` account using those IDs.

```dockerfile
RUN if id ubuntu >/dev/null 2>&1; then userdel -r ubuntu; fi \
    && if getent group ubuntu >/dev/null; then groupdel ubuntu; fi
```

## 2. Add and build the controller package

From the Franka checkout on the host, clone the package into the directory
that Franka's Compose file mounts as `/ros2_ws/src`. Drop `sudo` from Docker
commands if your user has daemon access.

```bash
git clone https://github.com/amir-noohian/fr3_contact_controller.git
sudo docker compose exec franka_ros2_jazzy bash
```

Run inside the container:

```bash
cd /ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
colcon build --symlink-install --packages-select fr3_contact_controller \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source install/setup.bash
ros2 pkg prefix franka_bringup
ros2 pkg prefix fr3_contact_controller
```

Both package paths should be under `/ros2_ws/install`. Source
`/ros2_ws/install/setup.bash` in each new container shell.

## 3. Start Franka bringup

For a check without a robot, run inside the container:

```bash
ros2 launch franka_bringup franka.launch.py robot_type:=fr3 \
  robot_ip:=unused use_fake_hardware:=true
```

For the physical FR3, confirm the system image in **Franka Desk → Settings →
Dashboard**, configure the workstation's wired FCI network, and enable FCI.
Stop mock bringup before starting the hardware launch. See the
[FR3 compatibility matrix](https://franka.de/fr3-compatibility-matrix) and
[real-time kernel setup](https://frankarobotics.github.io/docs/doc/libfranka/docs/real_time_kernel.html).

```bash
read -r -p 'FR3 FCI IP address: ' ROBOT_IP
ros2 launch franka_bringup franka.launch.py robot_type:=fr3 robot_ip:="$ROBOT_IP"
```

In a second sourced container shell, verify feedback and plugin discovery:

```bash
ros2 topic echo /joint_states --once
ros2 control list_hardware_interfaces
ros2 control list_controller_types | grep fr3_contact_controller
```

## 4. Run a controller and record data

The controller guides give the load, activation, recording, and plotting
commands. They also cover tool and stiffness frame configuration.

- [Cartesian force](CARTESIAN_FORCE_CONTROL.md)
- [Cartesian hybrid](CARTESIAN_HYBRID_CONTROL.md)
- [Cartesian hybrid IAC1](CARTESIAN_HYBRID_IAC1_CONTROL.md)

If `ros2 bag` is missing, install `ros-jazzy-rosbag2` and
`ros-jazzy-rosbag2-storage-mcap` inside the container. Set up plotting on
the host with:

```bash
python3 -m venv ~/.venvs/fr3-plot
source ~/.venvs/fr3-plot/bin/activate
python -m pip install matplotlib numpy rosbags
```
