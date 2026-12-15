# BlueROV2 in Gazebo Harmonic

> Status: proof-of-concept, updated for Gazebo Harmonic binaries

This is a model of the BlueROV2, including support for both the base and heavy
configurations, that runs in Gazebo Harmonic. It uses the BuoyancyPlugin,
HydrodynamicsPlugin and ThrusterPlugin.

![bluerov2_gz](images/bluerov2.png)

## Documentation

| Document | Contents |
|---|---|
| [RUNBOOK_SIMULASI.md](RUNBOOK_SIMULASI.md) | Step-by-step simulation runbook (Bahasa Indonesia): prerequisites, Gazebo + ArduSub SITL + QGroundControl, testing an external ROS 2 program, troubleshooting |
| [models/sim_course/README.md](models/sim_course/README.md) | Static obstacle course: layout, coordinate table, how to move or remove pieces |
| [models/sauvc_pool/README.md](models/sauvc_pool/README.md) | SAUVC qualification arena: pool depth profile, gate dimensions, reference colours |
| [models/pipa/README.md](models/pipa/README.md) | Underwater pipeline inspection system: geometry, seabed, ROV camera, and how to regenerate assets |

The repo is tested with `~/ardupilot_gazebo` and `~/ardupilot_sitl`; see the
runbook for the exact commands and the `--out` MAVLink endpoints used to feed a
ROS 2 control program.

## Helper scripts

| Script | Purpose |
|---|---|
| `scripts/start_sim.sh [world]` | Start Gazebo with the right environment. Refuses to start if another Gazebo server is already running. |
| `scripts/start_sim.sh [world] --fpv` | Same, plus an FPV camera panel next to the 3D view (image from the nose of `bluerov2_heavy`). The 3D view stays a free camera, so Follow (TPP) still works. |
| `scripts/start_pipe_sim.sh [--server\|--no-gui]` | Start the underwater pipeline inspection world (`pipa_underwater.world`) with the underwater GUI layout. `--server` runs headless. |
| `scripts/check_sim.sh` | Detect and clean up leftover Gazebo / SITL / MAVProxy sessions. |
| `scripts/make_pool_assets.py` | Regenerate the SAUVC pool tile textures and floor/wall meshes (`models/sauvc_pool/`). |
| `scripts/make_pipe_assets.py` | Regenerate the pipeline models, seabed, water surface, ROV variant, world, and GUI config for the pipe inspection scene. |
| `scripts/cw.sh`, `ccw.sh`, `forward.sh`, `up.sh`, `down.sh`, `stop.sh` | Send raw thrust commands to a model (no ArduPilot needed). |

> Two Gazebo servers publishing to the same world topics make the ROV flicker
> between two positions and make the scene appear to slide. Always clean up
> first. Note that the `gz sim` process is named `ruby`, so `pkill -x gz` does
> nothing — use `pkill -9 -f '^gz sim'`.

## Requirements

Please ensure that the following requirements have been met prior to installing the
project:

* [Gazebo Harmonic](https://gazebosim.org/docs/harmonic/install)
* [ardupilot_gazebo for Harmonic](https://github.com/ArduPilot/ardupilot_gazebo)
* [ArduSub and MAVProxy](https://ardupilot.org/dev/docs/building-setup-linux.html)

See the [Dockerfile](docker/Dockerfile) for full installation details.

## Running Gazebo

Gazebo can be launched using the following commands:

~~~bash
export GZ_SIM_RESOURCE_PATH=~/colcon_ws/src/bluerov2_gz/models:~/colcon_ws/src/bluerov2_gz/worlds
export GZ_SIM_SYSTEM_PLUGIN_PATH=~/ardupilot_gazebo/build
gz sim -v 3 -r <gazebo-world-file>
~~~

where `<gazebo-world-file>` should be replaced with:
* `bluerov2_underwater.world` for the BlueROV2 base configuration
* `bluerov2_heavy_underwater.world` for the BlueROV2 Heavy configuration
* `bluerov2_ping.world` for a BlueROV2 base with a Ping sonar
* `sauvc_qualification.world` for the SAUVC qualification arena (see below)
* `pipa_underwater.world` for the underwater pipeline inspection scene (see below)

The three BlueROV2 training worlds include the static `sim_course` obstacle
course around the spawn point (gates, slalom poles, a pipe hurdle, a pipeline,
concrete blocks, rocks, a target board and a marker buoy). Remove that
`<include>` block from the world file to get an empty seabed again.

### SAUVC qualification arena

`sauvc_qualification.world` is a separate arena for the SAUVC qualification
course and does not include `sim_course`:

* 10 m wide pool, water surface at `z = 0`
* bottom 1.28 m deep for the first 1.8 m, then a slope down to 2.00 m over
  17.5 m, then 1 m flat
* floating gate 10 m from the pool edge: two orange posts (`#FF910F`) and a
  white top bar (`#FFFFFF`), 4 cm diameter, 1.50 m wide by 1.00 m high

The gate's top sits on the water surface, so its clear opening is entirely
below `z = 0`. See [models/sauvc_pool/README.md](models/sauvc_pool/README.md)
for the full geometry and the colour calibration.

```bash
./scripts/start_sim.sh sauvc_qualification.world
./scripts/start_sim.sh sauvc_qualification.world --fpv
```

#### ROS 2 detection + mission stack

Two nodes in `rovros2_ws` run the qualification attempt end to end:

| Node | Role |
|---|---|
| `sauvc_cam` | subscribes to the FPV image, detects the gate with HSV colour thresholding (no ML), publishes `rov_msgs/ROVCamera` + a debug image |
| `sauvc_qual` | state machine (dive → forward/track → pass → U-turn → pass → surface), publishes `rov_msgs/ROVControl` |

```bash
ros2 launch rov_startup sauvc_qual_sim.launch.py                 # mission + drivers
ros2 launch rov_startup sauvc_qual_sim.launch.py show_debug:=true
ros2 launch rov_startup sauvc_qual_sim.launch.py start_drivers:=false  # detection only
ros2 topic pub --once /rov/mission/trigger std_msgs/msg/Empty    # start / abort
```

Parameters live in `rovros2_ws/src/rovros/config/sauvc.yaml`. The detection
backend is chosen by `model_path`: empty means the classical HSV detector, a
`.pt` path will select YOLO once that backend is added — `sauvc_qual` never
changes because it only reads `ROVCamera`.

### Underwater pipeline inspection world

`pipa_underwater.world` is a separate underwater pipeline inspection scene.
It does not include `sim_course` and does not modify any of the original
worlds or models:

* Main straight orange pipeline: radius 0.15 m, length 10 m, running along
  `+x` at world `x = 1.5..11.5`, `y = 0`, centre `z = -2.0` (top 1.85 m
  below the surface). Includes flanges, concrete sleepers, and zinc anodes.
* Downstream elbow, branch, and vertical riser with a yellow buoyancy module,
  handwheel valve, and a side flowline to a subsea valve tree.
* Procedural seabed with dunes, reef ridge, trench, underwater-graded sand
  texture with caustics, scattered rocks, kelp, and coral. A flat shelf
  corridor keeps the pipeline area clear.
* Translucent water surface at `z = 0` and blue underwater lighting/fog.
* `bluerov2_heavy_pipe`: copy of the Heavy ROV with an added downward-facing
  `bottom_camera` sensor tilted 40° forward from nadir. The ROV spawns at
  `(0, 0, -1.0)` facing `+x`.

```bash
./scripts/start_pipe_sim.sh              # GUI + underwater camera layout
./scripts/start_pipe_sim.sh --server     # headless server
```

Image topic for the downward camera:

~~~text
/world/pipa_underwater/model/bluerov2_heavy_pipe/link/base_link/sensor/bottom_camera/image
~~~

The pipe detection package lives in `~/ros2_projects/pipetrackingros2_ws`:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_projects/pipetrackingros2_ws/install/setup.bash
ros2 launch pipe_tracker pipe_detect.launch.py
```

It bridges the camera image and publishes `/pipe/offset`, `/pipe/visible`,
`/pipe/info`, and `/pipe/debug`. See
[models/pipa/README.md](models/pipa/README.md) for the full geometry table
and the asset generator.

### Pipeline tracking: lateral follow controller and 15–18 Dec results

The follow controller is `pipe_follow.py` in the `pipe_tracker` package
(`~/ros2_projects/pipetrackingros2_ws/src/pipe_tracker/pipe_tracker/pipe_follow.py`).
It subscribes to `/pipe/offset` and `/pipe/visible`, reads the ROV pose from
Gazebo `/world/pipa_underwater/pose/info`, and publishes thrust commands
directly to `/model/bluerov2_heavy/joint/thruster{1..8}_joint/cmd_thrust`
(Gazebo transport; ArduSub SITL is not used in this stage).

Control summary:

* Lateral P/PD on normalized camera offset: `u_lat = -(kp*e + kd*de)`
  with `kp_lateral=12.0`, `kd_lateral=40.0`, deadband `0.03`, clamp `±20`.
  Positive `e` (pipe right of frame, ROV on `+y` side) commands sway to `-y`.
* Sign was verified with a short pulse `T1+T3=+5` for 0.8 s (measured
  `dy=-0.023 m`, `dx≈0`, `dyaw≈0`) before the three runs.
* Constant slow forward command `4.0` (~0.10 m/s), depth hold on
  `z_target=-1.05 m`, yaw hold, and failsafe: `pipe_visible=false` for more
  than `0.5 s` latches all thrusters to zero and stops the run.
* 20 Hz CSV logger with columns `run_id,t,x,y,z,yaw,offset,visible,cmd_maju,
  cmd_lateral,cmd_vertikal,cmd_yaw,thruster1..8,failsafe`.

Run from the workspace with the headless simulator and detector already
running:

```bash
cd ~/ros2_projects/pipetrackingros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
# reset pose before each run only (never during a run):
gz service -s /world/pipa_underwater/set_pose \
  --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 \
  --req 'name: "bluerov2_heavy_pipe",
          position: {x: 5.2, y: 0.0, z: -1.05}, orientation: {w: 1}'
ros2 run pipe_tracker pipe_follow --ros-args \
  -p run_id:=run1_awal_0m -p csv_path:=/tmp/run1.csv \
  -p max_duration:=30.0 -p target_x:=7.8 -p max_x:=8.0
# analyze combined follow_runs.csv -> deviasi_lateral.csv, rekap_run.csv, plots
python3 scripts/analyze_follow.py --input follow_runs.csv --out-dir .
```

Helper scripts in `~/ros2_projects/pipetrackingros2_ws/scripts/`:
`run_follow_runs.sh` (three runs, reset before each, captures a real
`/pipe/debug` frame and a non-camera rosbag for run 1),
`verify_thruster_sign.py` (pre-run sign pulse),
`analyze_follow.py` (metrics and plots), and
`magnetometer_feasibility.py` (analytical dipole study).

Validation results (early validation in Gazebo simulation only, not a real
pipeline inspection). Evaluation window is control start `t=0` until stop;
lateral deviation is `e_y(t) = y_rov(t)` in metres relative to straight pipe
axis `y = 0`; convergence means `|e_y| <= 0.10 m` held for at least 2 s:

| run_id | y awal (m) | durasi (s) | RMSE e_y (m) | maks |e_y| (m) | konvergen (s) | akhir |e_y| (m) | visible (%) | status |
|---|---|---|---|---|---|---|---|---|
| run1_awal_0m | 0.012 | 25.05 | 0.0383 | 0.0857 | 0.05 | 0.0746 | 100.0 | valid |
| run2_awal_pos | 0.357 | 23.90 | 0.1429 | 0.3571 | 4.15 | 0.0279 | 100.0 | valid |
| run3_awal_neg | -0.288 | 23.44 | 0.0944 | 0.2877 | 2.94 | 0.0673 | 100.0 | valid |

All three runs reached `x >= 7.8 m` with `pipe_visible=true` throughout.
Residual lateral oscillation of about ±0.18 m appears late in the run, so
the controller is an early-stage tracking validation, not a tuned field
controller. Magnetometer study (17 Dec) is analytical only: no magnetometer
topic was present in the available rosbag (`hari2_run1_awal_0m` records
`/pipe/offset`, `/pipe/visible`, `/pipe/info`, and pose); assumed compass
noise `0.1/0.5/1.0 µT` is labelled as an assumption and still needs
measurement in water. Evidence is in
`Jurnal Harian/Work/Dokumentasi/Desember/20261215_*` through
`20261218_*` and `Jurnal Harian/Work/Simulasi_Sprint/`.

### Cameras: TPP and FPV

The 3D view in Gazebo is a free camera, not a robot camera. The third-person
view (TPP) you get with **Entity Tree → right click on `bluerov2_heavy` →
Follow** is that free camera chasing the model.

A first-person view (FPV) therefore needs a real camera sensor on the model.
`bluerov2_heavy` has one: `fpv_camera` on `base_link`, at the nose, looking
forward (1280×720, hfov 1.2 rad, vfov ±42°, 15 Hz). Start Gazebo with a GUI
config that shows its image:

~~~bash
./scripts/start_sim.sh --fpv
~~~

A panel called **FPV camera** then appears next to the 3D view, plus a second
panel **Detection (SAUVC)** that shows the same image with the detected gate
bounding box (gz topic `/sauvc/debug`, fed by `sauvc_qual_sim.launch.py`).
The detection panel stays empty until that launch is running. The 3D view is
unchanged, so Follow (TPP) keeps working at the same time — switching cameras
just means looking at the other panel. Without `--fpv`, Gazebo behaves exactly
as before.

The camera is rendered by the `gz-sim-sensors-system` plugin in
`worlds/bluerov2_heavy_underwater.world`; the panel is defined in
`worlds/fpv_gui.config`. Image topic:

~~~text
/world/bluerov2_heavy_underwater/model/bluerov2_heavy/link/base_link/sensor/fpv_camera/image
~~~

`bluerov2_heavy` has the nose `fpv_camera`; the pipeline variant
`bluerov2_heavy_pipe` also has a downward-facing `bottom_camera` (see the
pipeline section above). The sensors have no collision, so mass, buoyancy
and hydrodynamics are unaffected; they only cost render time (measured ~7%
RTF at 15 Hz on this machine).

Once Gazebo has been launched, you can directly send thrust commands to the BlueROV2
model in Gazebo:

~~~bash
cd ~/colcon_ws/src/bluerov2_gz
scripts/cw.sh <model_name>
scripts/stop.sh <model_name>
~~~

where `<model_name>` is replaced with the corresponding model defined in the world:
* `bluerov2` for the `bluerov2_underwater.world`
* `bluerov2_heavy` for the `bluerov2_heavy_underwater.world`
* `bluerov2_ping` for the `bluerov2_ping.world`

Now launch ArduSub and ardupilot_gazebo:

~~~bash
cd ~/ardupilot
Tools/autotest/sim_vehicle.py -L RATBeach -v ArduSub -f <frame> --model=JSON --out=udp:0.0.0.0:14550 --console
~~~

where `<frame>` is replaced with either `vectored` for the BlueROV2 base configuration or
`vectored_6dof` for the BlueROV2 Heavy configuration.

Note: if you run into problems switching between the vectored and vectored_6dof frame add the `-w` option to delete all ArduSub parameters.

Use MAVProxy to send commands to ArduSub:

~~~bash
arm throttle
rc 3 1450     
rc 3 1500
mode alt_hold
rc 5 1550
disarm
~~~

Additional information regarding the usage of each model may be found in a model's
respective directory.

## ROS2 and Colcon

ROS2 users should add `ardupilot_gazebo -b ros2` and `bluerov2_gz` to the colcon workspace and use
colcon to build and manage the environment.

## References

* https://github.com/ardupilot/ardupilot_gazebo/wiki
* https://gazebosim.org/docs/harmonic/install
* https://ardupilot.org/dev/docs/building-setup-linux.html
* https://ardupilot.org/dev/docs/setting-up-sitl-on-linux.html
* https://ardupilot.org/mavproxy/docs/getting_started/download_and_installation.html
* https://www.ardusub.com/developers/rc-input-and-output.html
* https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/install-guide.html
