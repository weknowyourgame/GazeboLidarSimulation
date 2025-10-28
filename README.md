# Adaptive Lidar Gazebo Simulation

<img src="images/alidar-simulation.gif" width="360" height="360">

## Requirements
- Ubuntu 22.04 (Jammy)
- Gazebo 11 (classic)
- Build tools: `build-essential cmake pkg-config protobuf-compiler`
- If GUI on Wayland: ability to run with `QT_QPA_PLATFORM=xcb`

## Build
```bash
./run build
```

## Launch
- GUI:
```bash
QT_QPA_PLATFORM=xcb ./run run
```
- Headless server only:
```bash
gazebo --server gazebo/worlds/adaptive_lidar_world.world
```

## Adapt the lidar at runtime
With Gazebo running, publish a request to the plugin topic. Use the included CLI tool:
```bash
./gazebo/plugins/build/adaptive_lidar_world/send_adaptive_lidar_request \
  hsamples=64 hres=1 hmin=-0.6 hmax=0.6 \
  vsamples=32 vres=1 vmin=-0.3 vmax=0.3 \
  rmin=0.2 rmax=4.0 rres=0.01 nmean=0.0 nstd=0.05
```
Parameters:
- hsamples/vsamples: number of horizontal/vertical samples
- hmin/hmax, vmin/vmax: angles in radians
- rmin/rmax/rres: range min/max/resolution
- nmean/nstd: gaussian noise

You should see the lidar model update (FOV and density change) after sending a request.

## Troubleshooting
- Gazebo GUI doesn’t start on Wayland:
  - Use `QT_QPA_PLATFORM=xcb` as shown above.
- Plugin not found:
  - Ensure `./run build` succeeded; the script sets `GAZEBO_PLUGIN_PATH` automatically when launching.
- Topic does not seem to take effect:
  - Keep the world running from this project and run the CLI while Gazebo is open.

## Project Layout
- `gazebo/worlds/adaptive_lidar_world.world` – sample world
- `gazebo/plugins/adaptive_lidar_world` – world plugin and CLI publisher
- `gazebo/models` – models used by the world
- `run` – helper script to build and launch
