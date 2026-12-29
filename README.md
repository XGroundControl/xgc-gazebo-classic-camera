# Gazebo Classic camera

Place a camera in a Gazebo 11 world with ROS Noetic. Frame delivery
requires a compatible NVIDIA driver and a GPU that supports NVENC.
The package includes the camera plugin and its ROS launch files.

## Check the installation

Source the ROS environment and configure the signed package archive first.

```sh
sudo apt install ros-noetic-xgc-gazebo-sim-camera
/opt/ros/noetic/lib/gazebo_sim_camera/place_world_camera --help
roslaunch --files gazebo_sim_camera camera_ar_rviz.launch
```

Start the simulation separately. Bind one camera endpoint per server.
See [camera control](docs/source_control.md) for how to place the camera
and [recording](docs/encoded_camera_recording.md) for frame handling.
The optional RViz overlay uses ros-noetic-rviz.

The default build uses the NVENC header from nv-codec-headers n13.0.19.0.
The driver is loaded at runtime. For an offline build, provide the exact
archive via XGC2_NV_CODEC_HEADERS_ARCHIVE. CMake verifies its SHA-256.

## Licenses

[MIT](LICENSE) applies to the camera plugin. The optical pose scripts and
their tests, as well as static_camera.launch, retain their
[BSD 3-Clause](LICENSES/BSD-3-Clause.txt) notices. The
[NVENC header notice](LICENSES/nvEncodeAPI-MIT.txt) applies to that header.
