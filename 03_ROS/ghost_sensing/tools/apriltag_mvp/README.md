# ROS 2 AprilTag MVP on Windows with WSL 2

This MVP runs the **upstream `apriltag_ros` detector on ROS 2 Humble**, using a RealSense D435 and the same ROS nodes intended for the Jetson:

```text
D435 -> realsense2_camera -> image_proc/rectify_node -> apriltag_ros/apriltag_node
                                                        |-- /apriltag/detections
                                                        `-- camera-to-tag TF
```

The launch and configuration live in [`launch/apriltag.launch.py`](../../launch/apriltag.launch.py), [`config/apriltag.yaml`](../../config/apriltag.yaml), and [`config/apriltag_camera.yaml`](../../config/apriltag_camera.yaml). This replaces the previous Python/OpenCV detector. Upstream packages use OpenCV internally for image processing and pose estimation; we do not maintain a separate detector.

This estimates tags relative to the camera, not the robot's field position. It does not start robot control or feed the EKF. The D435 uses RGB only here; it has no IMU. Camera mounting TF and surveyed field landmarks are needed later for robot localization.

**Progress as of December 23, 2026:** the D435 streamed through the local WSL/ROS stack, and a Foxglove session showed a live camera image, two `Circle21h7` detections in the same message, and separate CAD meshes at their respective tag poses. The operator confirmed that the corrected overlay tracks both tags while they move. This establishes simultaneous detection and visualization for the local MVP. Camera-to-tag distance accuracy, timing, robot localization, and Jetson deployment remain to be validated. See the [session record](#validation-status-and-session-record).

## Scope and deployment handoff

This is an independently launched **local MVP**. It runs Linux ROS processes on the Windows computer through WSL 2; it is not a native Windows ROS installation. It approximates the Jetson's Ubuntu/Humble software interfaces, not its ARM CPU, JetPack drivers, USB behavior, or timing. No hardware launch or robot service is changed to start this detector.

The deployment team can reuse these reviewable artifacts:

| Artifact | Purpose |
| --- | --- |
| [`packages-core.txt`](packages-core.txt) | ROS base, AprilTag node, image rectification, TF tools, bag replay, and optional Foxglove Bridge. |
| [`packages-camera.txt`](packages-camera.txt) | Optional RealSense ROS packages and USB inspection tool. |
| [`setup_dependencies.sh`](setup_dependencies.sh) | Installs/checks those manifests on Ubuntu 22.04 and enforces detector version >= 3.4.0. Defaults to a read-only check. |
| [`apriltag.yaml`](../../config/apriltag.yaml), [`apriltag_camera.yaml`](../../config/apriltag_camera.yaml), and [`apriltag.launch.py`](../../launch/apriltag.launch.py) | Shared detector settings, persistent camera/QoS settings, and ROS wiring. |
| `--versions` output and recorded bags | Evidence of exactly which selected packages and observations were tested. |

The installer only installs Linux packages when explicitly run with `--install`. It does not configure ROS apt trust/sources, modify shell startup, provision a Jetson, build the robot workspace, create services, or start nodes. The ROS apt repository is a one-time prerequisite; follow the official setup below. Its normal apt confirmation shows the proposed package transaction.

These manifests define a repeatable installation procedure, **not an exact dependency lock**: apt selects available candidates. Save the version report after a successful test. For deployment, qualify the same upstream detector/wrapper versions on the target architecture and preserve a reviewed apt snapshot or image if exact reproducibility is required. The report lists selected packages, not every transitive dependency. ARM64 and AMD64 Debian build versions can differ; do not copy Windows/WSL binaries to the Jetson. Camera driver/backend qualification is a separate deployment step.

## Accessing this checkout from WSL

A WSL distribution belongs to the computer, not to a particular terminal. Open PowerShell in your own repository checkout, then enter Ubuntu 22.04:

```powershell
wsl -d Ubuntu-22.04
```

In that Ubuntu terminal:

```bash
pwd
ls 03_ROS/ghost_sensing/launch/apriltag.launch.py
```

WSL normally opens the matching `/mnt/<drive>/...` directory when started from PowerShell in the checkout. Check `pwd`; if it opened elsewhere, `cd` to your checkout's WSL path. No second clone inside WSL is required. Files are shared, but Linux packages, processes, and environment variables belong to WSL. Source ROS separately in every Linux terminal. PowerShell's Python environment does not provide ROS to WSL.

Using `/mnt/c` is sufficient for these launch/configuration files. For large recordings or full Linux builds, prefer the WSL filesystem for performance; avoid sharing generated build/install directories across operating systems. See [Microsoft's filesystem guidance](https://learn.microsoft.com/en-us/windows/wsl/filesystems).

## 1. Use Ubuntu 22.04 in WSL 2

The repository targets Humble on Ubuntu 22.04. In PowerShell:

```powershell
wsl --list --verbose
wsl -d Ubuntu-22.04
```

If that distribution is absent, install it with `wsl --install -d Ubuntu-22.04`, finish its first-run setup, and check that its WSL version is 2. Avoid using a newer default Ubuntu distribution for Humble. On the reviewed workstation, Ubuntu 22.04 is already present, while the distribution named simply `Ubuntu` is 26.04.

In Ubuntu 22.04, complete the locale, apt-source, and system-prerequisite sections of the [official Humble Debian-package instructions](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html). The script below installs `ros-humble-ros-base` along with the detector, so a full desktop installation is optional. The ROS apt repository must be configured before installation; otherwise the script reports missing apt candidates and stops.

From the repository root in Ubuntu:

```bash
bash 03_ROS/ghost_sensing/tools/apriltag_mvp/setup_dependencies.sh --check --camera
bash 03_ROS/ghost_sensing/tools/apriltag_mvp/setup_dependencies.sh --install --camera
source /opt/ros/humble/setup.bash
ros2 pkg executables apriltag_ros
ros2 pkg executables image_proc
```

The first check is expected to report missing packages on a fresh machine. `--install` updates apt metadata, checks availability/version requirements, installs the selected packages, and checks installed versions. Re-running it is supported. Omit `--camera` on machines used only for recorded-bag detection. Neither mode installs a kernel module or resolves WSL USB forwarding.

Expect `apriltag_node` and `rectify_node` in the executable lists. The supplied detector YAML targets **apriltag_ros 3.4.0 or newer**, released for Humble. No pip environment or cloned detector source is required. Save the selected package inventory with test results:

```bash
mkdir -p 03_ROS/ghost_sensing/tools/apriltag_mvp/output
bash 03_ROS/ghost_sensing/tools/apriltag_mvp/setup_dependencies.sh --versions --camera \
  > 03_ROS/ghost_sensing/tools/apriltag_mvp/output/installed-packages.tsv
```

Only use a report from a successful (exit code 0) command; a missing package produces a partial report and a nonzero exit. Also record the Git commit (`git rev-parse HEAD`), camera firmware, tag family/size, and launch arguments. Optional image visualization can be installed separately with `sudo apt install ros-humble-rqt-image-view`.

Source `/opt/ros/humble/setup.bash` in every ROS terminal. Running directly in this WSL distribution avoids adding Docker USB/device mapping to the first test. The existing Docker setup remains usable for development and replay, but is not automatically configured for live D435 access.

## 2. Forward the D435 USB device into WSL

Microsoft documents USB forwarding through [usbipd-win](https://learn.microsoft.com/en-us/windows/wsl/connect-usb). Install it from PowerShell:

```powershell
winget install --interactive --exact dorssel.usbipd-win
usbipd list
```

Identify the D435's bus ID. In **administrator PowerShell**, share that specific device (replace `BUSID`):

```powershell
usbipd bind --busid BUSID
```

Keep an Ubuntu 22.04 terminal open. In PowerShell, attach it:

```powershell
usbipd attach --wsl --busid BUSID
```

In Ubuntu, verify that `lsusb` lists the camera. Windows applications cannot use it while attached to WSL; close RealSense Viewer before attaching. Attachment may need repeating after reconnecting or restarting WSL. Return it to Windows with `usbipd detach --busid BUSID`.

**USB enumeration is only the first check.** WSL camera streaming depends on its kernel, USB forwarding, permissions, and the installed librealsense backend. Seeing the D435 in `lsusb` does not guarantee the driver can stream. If the node reports no device, inspect `/dev/video*`, permissions, and driver logs. The SDK's user-space RSUSB backend is a possible fallback when V4L2 support is missing; it requires a compatible SDK/wrapper build, not just a launch argument. Do not install the repository's historical Jetson kernel modules in WSL. See [SDK Linux installation/backend guidance](https://github.com/realsenseai/librealsense/blob/master/doc/installation.md).

If forwarding blocks a teammate, bag replay below still runs the real detector without USB access.

### Permission denied opening `/dev/video*`

If the camera log says `Cannot open '/dev/video0' ... Permission denied`, stop the camera node with Ctrl+C and inspect permissions in Ubuntu:

```bash
ls -l /dev/video*
id
```

When the device nodes are owned by `root:video` with mode `crw-rw----`, add your Linux user to that group and refresh the current shell's membership:

```bash
sudo usermod -aG video "$(id -un)"
newgrp video
id
source /opt/ros/humble/setup.bash
```

Confirm `video` appears in `id`, then restart the camera launch. Existing terminals/processes retain their old groups; refresh each terminal that starts the camera. Group membership persists, while a broad `chmod` on device files would not be a durable fix. On the reviewed workstation this missing membership caused access errors on `/dev/video0` through `/dev/video5`; fixing it does not by itself validate streaming or other USB permissions.

## 3. Launch from the checkout without building the robot stack

In Ubuntu, change to your repository root if `pwd` is not already there:

```bash
cd /mnt/<drive>/<path-to-your-checkout>/VEXU-GHOST
source /opt/ros/humble/setup.bash
```

The VEX printable specifies the **`Circle21h7`** family. The launch defaults to this family. The AprilTag ROS node accepts the family name `Circle21h7`; its TF child frame uses that family in the name, for example `tagCircle21h7:0`. The VEX field setup image in `april-tags-info/` shows IDs 0–4 for Override. Check the current VEX U manual and official Q&A for field layout/rules, since these may be updated during a season.

Replace the placeholder drive and path with your own if needed. For this proof of concept, the team is using printed tags with a stated side length of **9.5 cm**, so pass `tag_size:=0.095`. Confirm that this measures the detector's tag edge rather than the surrounding plate before using the reported distance for localization.

The downloaded CAD is believed to measure **51 mm × 56 mm across the whole plate**. Treat those as provisional overall model dimensions for the Foxglove visualization. They are not the `tag_size` value: pose estimation needs the dimension of the AprilTag's coded pattern itself, not the surrounding plate. Leave the example launch size as a placeholder until that pattern dimension is measured or confirmed by an authoritative drawing.

```bash
ros2 launch "$PWD/03_ROS/ghost_sensing/launch/apriltag.launch.py" \
  tag_size:=0.095 family:=Circle21h7
```

This starts the upstream camera executable at `640x480 @ 30 FPS`, rectifies RGB using its calibration, and starts the detector. Image timestamps are preserved. The camera YAML explicitly sets both `color_qos` and `color_info_qos` to `SENSOR_DATA` (best-effort, volatile). The detector also uses sensor-data QoS and the calibration's projection matrix `P` for the rectified image. The camera is launched directly because wrapper 4.58.4's `rs_launch.py` does not expose these QoS settings as ordinary launch arguments.

If another launch already owns the camera, use `start_camera:=false` and ensure that its image and CameraInfo QoS match (see troubleshooting below). The camera package is only looked up when camera startup is requested. `tag_size` is required and must be finite and positive; there is no assumed physical size. `camera_params_file` can override the camera YAML when this launch owns the camera.

To try another camera-supported profile:

```bash
ros2 launch "$PWD/03_ROS/ghost_sensing/launch/apriltag.launch.py" \
  tag_size:=0.095 color_profile:=1280x720x30
```

For custom camera topics, set `start_camera:=false`, `image_topic`, and `camera_info_topic` to absolute topic names. `rectified_topic` can also be overridden. These select processing inputs/outputs; they do not rename the built-in camera node's streams. Use `params_file:=/path/to/settings.yaml` to override detector tuning. The launch arguments override the file's family and default tag size. Per-tag sizes, if added to the YAML, override that default.

## 4. Inspect results

In a second sourced Ubuntu terminal:

Open another PowerShell tab/window and run `wsl -d Ubuntu-22.04`, then `source /opt/ros/humble/setup.bash` inside Ubuntu. Leave the launch running in the first terminal. `wsl` is a Windows command; do not install the unrelated Linux package when Ubuntu reports that command is missing.

```bash
ros2 node list
ros2 topic hz /camera/camera/color/image_raw
ros2 topic hz /camera/camera/color/image_rect
ros2 topic echo /apriltag/detections
```

Run the monitoring commands individually; stop each with Ctrl+C. Look for the printed tag's ID, corners, and decision margin. Empty detections arrays mean frames are processed but no tags were found. No messages suggests camera, calibration, timestamp, or QoS issues.

To check simultaneous detection, hold two different `Circle21h7` tags fully inside the **same camera image**, side by side, with both patterns sharp and large enough to read. Inspect one `/apriltag/detections` message in Foxglove Raw Messages, or run `ros2 topic echo /apriltag/detections --once` while both are visible. Its `detections` array should contain two entries with different IDs in that one message. The upstream detector and this MVP do not have a one-tag limit; the overlay also loops over the full array. Seeing each ID at different times does not establish simultaneous detection. If an image clearly contains both tags but every array contains only one, save that image and the corresponding detection message before changing detector settings. Check focus, glare, occlusion, code family, and pattern size in pixels; then compare the optional `1280x720x30` profile with the default `640x480x30` profile. Higher resolution can reduce frame rate, so measure both detection reliability and image rate.

For a visible `Circle21h7` tag with ID 0:

```bash
ros2 run tf2_ros tf2_echo camera_color_optical_frame 'tagCircle21h7:0'
```

Verify the camera frame from the image header if your driver uses different names. The optical convention is x right, y down, z forward. Compare distance with a tape measure. TF can retain the last observation after a tag disappears: check timestamps and current detections, not just whether a lookup succeeds.

For a live image, run `ros2 run rqt_image_view rqt_image_view` under WSLg and select `/camera/camera/color/image_rect`. This shows the image; upstream `apriltag_ros` does not supply the old custom bounding-box preview. RViz's TF display can show tag frames. Topic/TF checks work without a GUI.

## 5. Visualize the live ROS graph in Foxglove

Foxglove is a development viewer. It connects to ROS through Foxglove Bridge and does not run a simulation or alter detector/localization data. Install the bridge with the other core packages above, then source ROS in a separate Ubuntu terminal while the AprilTag launch is running:

```bash
source /opt/ros/humble/setup.bash
ros2 launch "$PWD/03_ROS/ghost_sensing/tools/apriltag_mvp/foxglove_mesh_bridge.launch.py"
```

The bridge listens on port `8765` by default. Open Foxglove on Windows, create a Foxglove WebSocket connection to `ws://localhost:8765`, and connect. Stop any existing Foxglove Bridge process before starting this launch, since both use port 8765. This local launch permits the bridge to serve only ID-named GLBs from this checkout's `april-tags-cad/` folder; the stock bridge rejects `file://` URIs. The ROS nodes and bridge must use the same ROS domain; leave `ROS_DOMAIN_ID` unset in both terminals unless your setup explicitly uses one. Foxglove's [ROS 2 guide](https://docs.foxglove.dev/docs/getting-started/frameworks/ros2) describes the live bridge and connection workflow.

Create a layout with these panels:

| Panel | Topic/frame | What it shows |
| --- | --- | --- |
| Image | `/camera/camera/color/image_rect` | Rectified camera view. |
| 3D | Fixed frame `camera_camera_link_frame` if published; otherwise use `camera_color_optical_frame` | Camera and detected tag TF (for example `tagCircle21h7:0`). |
| Raw Messages | `/apriltag/detections` | IDs, corners, decision margins, and detection message timestamps. |
| Diagnostics (optional) | `/tf` and `/tf_static` | Transform messages and frame relationships. |

Use the actual `frame_id` from the image header if it differs. The optical frame uses x right, y down, z forward, so a grid fixed to it can look tilted relative to a physical tabletop. The RealSense link frame uses the ordinary ROS camera-body orientation; choose it from Foxglove's frame dropdown if available, then adjust the 3D view's orbit/up direction for a useful viewpoint. The camera is hand-held, so no `map` or `base_link` frame is physically calibrated yet. Changing the Foxglove fixed/display frame changes only the view, not the detector pose. In the 3D panel, enable the TF display if you want frame axes and select the detected tag frame. The detector publishes camera-relative TF only while detections are made; if no tag is visible, the image and detection topic can still work while no tag frame appears. The 3D panel shows TF frames/axes; an imported CAD/mesh model is a separate visual layer.

### Optional visible-tag CAD overlay

GLBs named `*_ID_<number>.glb` in `april-tags-cad/` are displayed at their matching detected poses. The current folder contains files named for IDs **0–4**. Other detected `Circle21h7` IDs get a plain square marker, so visualization does not depend on having CAD for every tag. The overlay scans the directory at startup; restart it after adding or replacing GLBs. In another sourced Ubuntu terminal, from the repository root, run:

```bash
python3 03_ROS/ghost_sensing/tools/apriltag_mvp/show_tag_mesh.py
```

The overlay derives the mesh URI from its own location. On WSL with Foxglove Desktop on the same Windows machine, its default `desktop` mode converts the `/mnt/<drive>/...` path to the matching Windows `file:///...` URI. Teammates can run the same command from any Windows checkout location. For Foxglove Web or a remote viewer, start the dedicated bridge above and run the overlay with `--ros-args -p asset_mode:=bridge`; that sends the WSL file URI permitted by the bridge's narrow asset allowlist. `mesh_dir` can point to another model folder.

In Foxglove's 3D panel, select the RealSense link frame for a physically intuitive camera-body view, or the optical frame for direct image-coordinate inspection, then enable `/apriltag/mesh_markers` under **Topics**. Point the camera at printed tags. The overlay reads the detector's `/tf` message, which contains the poses of all tags found in one camera image, and publishes one camera-frame mesh or square plus an `ID <number>` label per tag. This keeps each model and its corresponding pose together instead of requiring Foxglove to resolve a tag-frame marker before the matching TF has arrived. The overlay deletes markers missing from the next tag-transform batch and gives them a short lifetime if messages stop. Foxglove retains TF history for debugging, so hide transform axes/lines/labels in the 3D panel if you want a view of only current markers. This is a visualization process, not an input to localization. Each teammate needs the GLBs in the same repo-relative location to see the CAD models. To hide labels, start the overlay with `--ros-args -p show_id_labels:=false`.

After changing this script or its CAD folder, stop the old `show_tag_mesh.py` process with Ctrl+C and start it again; running Python processes do not reload edited files. Confirm that only one overlay node is running with `ros2 node list | grep tag_mesh_overlay`. To verify two tags, inspect one `/apriltag/detections` message containing IDs 0 and 3, then inspect one `/apriltag/mesh_markers` message: it should contain separate mesh `ADD` markers for IDs 0 and 3 with the same camera `frame_id` but different poses and mesh URIs, plus their text labels. If the markers are correct but Foxglove still renders one model, inspect the 3D panel's `/apriltag/mesh_markers` topic for asset-loading errors and reconnect the viewer to clear its cached state.

The supplied ID 0–4 CAD files share local mesh bounds of about x=0.0465..0.0514 m, y=-0.028..0.028 m, and z=0.0059..0.0568 m. Their local origin is therefore outside the visible plate, and the plate lies in its local YZ plane. The overlay rotates the CAD 90 degrees about local Y and translates its geometric center onto the detected tag-frame origin. The offset is **visual only**; the detector's TF and reported pose are unchanged. The fallback square for IDs without a GLB stays centered directly on the tag frame. If a new CAD uses a different origin or orientation, set `cad_offset_xyz` and `cad_rotation_xyzw` for that model set. Check face direction against the live image; a centered mesh alone does not prove its coded pattern and the detected tag frame are exactly aligned. `mesh_scale`, `tag_size`, `family`, and `mesh_dir` are also parameters. The CAD plate dimensions must not be substituted for the detector's `tag_size`.

**Check the CAD artwork before using it as a visual ID reference:** the current GLBs named for IDs 0, 2, 3, and 4 have the same SHA-256 hash, so they are byte-for-byte identical despite their different filenames. ID 1's file differs. The overlay uses the *detector's* ID to select a filename and show an ID label, so it still places the models at the correct detected poses. The repeated GLBs cannot show four distinct printed tag patterns until those files are replaced with distinct artwork. This does not affect AprilTag detection or TF.

The detector's camera-relative pose contains translation in meters. Its translation magnitude gives camera-to-tag distance; use the pose in the camera optical frame (x right, y down, z forward) and compare with a tape measure. The configured physical tag size and camera intrinsics affect that estimate. For a general relative pose between any two known frames, TF composes their transforms; this stage does not require a surveyed world frame. To express the observation in `base_link`, the robot-to-camera transform must first be measured and published. To obtain field localization, also provide each tag's surveyed pose in `map` and solve for the robot pose. Foxglove visualizes those values; the robot's localization node will perform the runtime calculation.

If Foxglove cannot connect, confirm the bridge process is running and listening on port 8765, Foxglove uses `ws://localhost:8765`, and both ROS terminals share the same domain. WSL localhost forwarding normally makes the local bridge reachable from Windows; if this machine's WSL networking does not forward it, connect to the WSL IP or configure an explicit port forward. Do not expose the bridge to an untrusted network; keep it local for this MVP.

## Troubleshooting observed during bring-up

### ROS shared-library import failure

An `ImportError: librcl_action.so: cannot open shared object file` occurred after changing shells. Source `/opt/ros/humble/setup.bash` again in that Ubuntu terminal, including after `newgrp video`, before running ROS commands. This was an environment issue in this session; a recurring failure after sourcing needs further investigation. In multiline Bash commands, the continuation backslash must be the last character on the line, with no trailing spaces.

### Calibration QoS mismatch

If camera logs report `DURABILITY_QOS_POLICY`, inspect both raw-image and CameraInfo endpoints with `ros2 topic info TOPIC --verbose`. On the tested system, the RealSense default image QoS (`SYSTEM_DEFAULT`) resolved to transient-local, while CameraInfo (`DEFAULT`) was volatile. Humble image_proc 3.0.9 copies the image publisher QoS to both subscriptions, causing its calibration subscription to become incompatible.

The supplied camera YAML fixes this by setting both streams to `SENSOR_DATA`. For an externally launched camera, stop the detector, then apply these settings in a sourced Ubuntu terminal:

```bash
ros2 param set /camera/camera enable_color false
ros2 param set /camera/camera color_qos SENSOR_DATA
ros2 param set /camera/camera color_info_qos SENSOR_DATA
ros2 param set /camera/camera enable_color true
```

Restart the detector afterward so the rectifier re-evaluates publisher QoS. Runtime parameter changes last only until the camera node exits; use the configured MVP launch for subsequent sessions. These commands briefly interrupt RGB capture. An empty `/apriltag/detections` array then confirms processing but not a successful tag identification.

The separate RealSense `clock fit re-based` warning concerns timestamp mapping. It is not fixed by changing QoS. Verify monotonic timestamps and timing stability before treating this MVP as a localization-quality sensor.

## 6. Share a ROS bag with teammates

Record the raw image and its synchronized calibration in a separate terminal:

```bash
ros2 bag record -o /tmp/d435_apriltag_sample \
  /camera/camera/color/image_raw /camera/camera/color/camera_info /tf_static
```

Stop with Ctrl+C. Use a new output directory for each recording and share the complete bag directory. Include tag family, measured size, camera profile, lighting/distance, and package versions.

On another device, stop live camera/detector processes, then run from the repository root:

```bash
ros2 launch "$PWD/03_ROS/ghost_sensing/launch/apriltag.launch.py" \
  tag_size:=0.095 start_camera:=false use_sim_time:=true
```

In another sourced terminal:

```bash
ros2 bag play /path/to/d435_apriltag_sample --clock
```

Use the recorded tag size. Both processing nodes use simulated time, and the launch does not need the RealSense package in this mode. Replay needs image and calibration messages with matching timestamps, not just a JPEG. Do not run live capture alongside replay on the same topics.

## Robot integration later

`ghost_sensing/package.xml` declares the runtime dependencies. The existing CMake install rule installs `launch/` and `config/`. After building the workspace:

```bash
ros2 launch ghost_sensing apriltag.launch.py tag_size:=0.095 start_camera:=false
```

Let hardware startup own the camera when integrating with the robot. Add surveyed-landmark pose conversion and EKF fusion after validating detection and camera-relative pose. See the [ROS overview and roadmap](../../../README.md).

Deployment handoff checklist:

1. Record the Jetson model, JetPack/Ubuntu/kernel versions, camera firmware, and installed package versions. Verify target compatibility before running the Ubuntu 22.04 installer; the WSL result does not qualify the Jetson's camera backend or ARM64 packages.
2. Establish native USB access and camera permissions on the Jetson. `usbipd` is only needed for Windows-to-WSL forwarding. Review historical kernel installation scripts before using them on the target.
3. Build/install `ghost_sensing`, then test the installed launch above with one camera owner. Configure that camera's image and calibration QoS consistently; `start_camera:=false` does not apply this MVP's camera YAML to another node.
4. Repeat the live-image, nonempty detection, camera-to-tag TF, measured-distance, timing, and bag-replay checks on the target. Save the tested commit and configuration with the evidence.
5. Measure the robot camera mount and survey the tag layout. Implement timestamped landmark-to-robot pose conversion and validate it against known field positions before adding an EKF input.
6. Address the localization review findings and test fusion, dropout, reacquisition, and motion before enabling autonomous use. The MVP has not enabled any robot launch, service, or EKF input.

The earlier Python virtual environment and generated images remain ignored local artifacts and are not used by this ROS workflow.

## Validation status and session record

### October 11, 2026: local WSL bring-up

Environment: Windows host, Ubuntu **22.04.5 LTS** in WSL 2, x86_64, kernel `6.18.33.2-microsoft-standard-WSL2`, ROS 2 Humble, and a physical RealSense **D435**. The checkout was accessed through a mounted Windows drive under `/mnt/c`; no second clone was required. This is a development-machine result, not a robot deployment test.

| Stage | Observed result |
| --- | --- |
| Dependency installation | The operator installed the dependencies. `setup_dependencies.sh --check --camera` passed, and executable discovery listed `apriltag_node` and `rectify_node`. |
| USB forwarding | `usbipd bind` and `usbipd attach --wsl` succeeded. The workstation used bus ID `3-3`; other machines must discover their own ID. |
| Device permissions | `/dev/video*` access initially failed. Adding the Linux user to `video` and refreshing group membership resolved that obstacle. |
| ROS environment | Re-sourcing Humble after changing shells resolved the shared-library import issue. Each terminal needs its own sourced environment. |
| RGB capture | Driver logs showed RGB8, 640x480, requested 30 FPS, and `RealSense Node Is Up!`. Topic monitoring reported approximately 14.6–15.2 Hz during the observed interval; sustained 30 FPS was not demonstrated. |
| Calibration/QoS | CameraInfo initially failed with `DURABILITY_QOS_POLICY`. Setting both color and calibration publishers to `SENSOR_DATA` resolved the observed mismatch. These settings are now in the camera YAML. |
| Processing output | A directly inspected `/apriltag/detections` message had an acquisition timestamp, `camera_color_optical_frame`, and `detections: []`. Separately, the team reports that a live test a few weeks later returned the correct tag ID. The test ID and a saved nonempty message/image were not provided for this record. Correct ID detection is demonstrated by operator report; pose accuracy against a measured distance is not yet documented. |
| Timing | RealSense emitted `clock fit re-based` warnings; topic monitoring also showed a negative interval and jitter. Timestamp monotonicity, latency, and stability remain unqualified. |

The installed versions below come from the operator's successful package check. They are a historical inventory, not a dependency lock or a statement that newer versions have been tested.

| Package | Installed version |
| --- | --- |
| `ros-humble-ros-base` | `0.10.0-1jammy.20260908.101203` |
| `ros-humble-apriltag-ros` | `3.4.0-1jammy.20260908.012018` |
| `ros-humble-image-proc` | `3.0.9-1jammy.20260907.225649` |
| `ros-humble-tf2-ros` | `0.25.23-1jammy.20260907.224752` |
| `ros-humble-rosbag2` | `0.15.17-1jammy.20260908.100944` |
| `ros-humble-realsense2-camera` | `4.58.4-1jammy.20260908.100350` |
| `ros-humble-realsense2-description` | `4.58.4-1jammy.20260908.002050` |
| `usbutils` | `1:014-1build1` |

Earlier development checks covered launch Python syntax, package XML, relative documentation links, Bash syntax, and launch argument discovery under Humble. The installer correctly reported missing packages before installation and rejected Ubuntu 26.04. These checks complement the live result; earlier synthetic OpenCV tests are not evidence for this ROS detector.

### December 23, 2026: simultaneous detection and Foxglove display

The operator placed printed `Circle21h7` tags **ID 0 and ID 3** in the D435 image together. Foxglove Raw Messages showed a single `/apriltag/detections` message with two detections. The initial CAD overlay showed only one mesh or associated it with the wrong apparent position despite both detections and tag axes being visible. The overlay was changed to publish each marker directly in the camera frame using the corresponding tag pose from the detector's `/tf` batch. After restarting it, the operator confirmed that both CAD meshes appeared separately and tracked the physical tags. A screenshot of the live image, two-item detection message, and two meshes was provided in the development conversation; it is not stored in this repository.

This validates the local detection and display path for two tags. It does not measure pose error, prove that the CAD face and tag coordinate axes are precisely calibrated, or establish a robot or field pose. The camera remained off the robot.

### Next development milestone: measure and record a reproducible pose

On the next camera session, compare the camera-to-tag TF distance with a tape measurement at several known positions and save the image, detections, transforms, and setup details. Restart with the repository's configured launch to check that the saved camera/QoS settings reproduce the session without runtime parameter changes. Then record and replay a short bag using section 6. Replay and distance accuracy have not yet been saved as reproducible evidence here.

With that recording, save the Git commit, package inventory, camera firmware, launch arguments, tag family/ID/measured size, sample detection and TF timestamps, measured versus estimated distance, and test lighting/range. The current `0.095` m size comes from the team's stated print dimensions and still needs confirmation against the detector's edge definition before distance accuracy is claimed. `output/` is ignored: explicitly share evidence with the team or place a reviewed text report in version control; do not assume local recordings are included in the commit.

After that milestone, implement and test field-pose conversion in `ghost_localization`. Camera-relative tag output alone does not establish robot field position, pose covariance, acceptable motion performance, or safe EKF fusion.

References: [AprilTag ROS node](https://github.com/christianrauch/apriltag_ros), [Humble rectifier](https://github.com/ros-perception/image_pipeline/blob/humble/image_proc/src/rectify.cpp), [RealSense ROS wrapper](https://github.com/realsenseai/realsense-ros).
