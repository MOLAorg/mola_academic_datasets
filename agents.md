# MOLA Academic Datasets — AI Agent Context Guide

## Project Overview

This repository contains **MOLA** `RawDataSource` modules for well-known academic
robotics datasets (KITTI, KITTI-360, EuRoC, MulRan, Paris-Luco) plus KITTI
benchmark evaluation tools.

These packages were split from the main [MOLAorg/mola](https://github.com/MOLAorg/mola)
repository to keep dataset-specific I/O code separate from the MOLA core.

**Maintainer**: Jose Luis Blanco-Claraco  
**License**: GPL-3.0  
**Docs**: https://docs.mola-slam.org/latest/

---

## Architecture

Each package provides a `RawDataSourceBase` plugin that:
1. Reads a dataset from disk in its native format
2. Publishes `mrpt::obs::*` observations into the MOLA pipeline
3. Supports offline playback (implements `OfflineDatasetSource`)

All dataset readers are configured via YAML (variable substitution via `mola_yaml`).

---

## Directory Structure

```
mola_input_euroc_dataset/      # EuRoC MAV stereo+IMU dataset reader
mola_input_kitti_dataset/      # KITTI odometry/SLAM dataset reader
mola_input_kitti360_dataset/   # KITTI-360 panoramic dataset reader
mola_input_mulran_dataset/     # MulRan urban LiDAR dataset reader
mola_input_paris_luco_dataset/ # Paris-Luco outdoor LiDAR dataset reader
kitti_metrics_eval/            # KITTI benchmark evaluation CLI tools
```

---

## Key Packages

### `mola_input_kitti_dataset`
- Reads KITTI odometry sequences (velodyne, stereo camera, ground-truth poses)
- Key class: `KittiOdometryDataset` in `include/mola_input_kitti_dataset/`
- LiDAR elevation correction angle: param `vertical_angle_offset_deg`, else env
  `MOLA_KITTI_VERTICAL_ANGLE_OFFSET_DEG`, else 0.205 deg
- LiDAR azimuth correction `C*cos(az) + S*sin(az)`: params
  `azimuth_correction_cos_deg` / `azimuth_correction_sin_deg`, else env
  `MOLA_KITTI_AZIMUTH_CORRECTION_{COS,SIN}_DEG`, else 0.0334 and 0 deg
- Points as recorded: set the elevation and both azimuth terms to `0`

### `mola_input_kitti360_dataset`
- Reads KITTI-360 sequences (panoramic LiDAR, cameras, IMU, GPS)
- Key class: `Kitti360Dataset`
- Same LiDAR elevation correction as KITTI: param `vertical_angle_offset_deg`, else env
  `MOLA_KITTI360_VERTICAL_ANGLE_OFFSET_DEG`, else 0.205 deg
- Same LiDAR azimuth correction as KITTI: same params, else env
  `MOLA_KITTI360_AZIMUTH_CORRECTION_{COS,SIN}_DEG`, else 0.0334 and 0 deg

### `mola_input_euroc_dataset`
- Reads EuRoC MAV sequences (stereo camera, IMU)
- Key class: `EurocDataset`

### `mola_input_mulran_dataset`
- Reads MulRan sequences (Ouster LiDAR, GPS/IMU)
- Key class: `MulranDataset`

### `mola_input_paris_luco_dataset`
- Reads Paris-Luco dataset (single outdoor LiDAR sequence)
- Key class: `ParisLucoDataset`

### `kitti_metrics_eval`
- CLI tool for computing KITTI odometry metrics (translation/rotation errors)
- Input: estimated trajectory + ground-truth poses
- KITTI sequences with results in TUM format: two results, with the published calibration
  (`stats.txt`) and with its yaw error corrected (`stats_yaw_corrected.txt`, unless
  `--yaw-correction 0`). Any other input: only the first one

---

## Build System

- **Build tool**: CMake 3.22+ / Colcon (for ROS 2)
- **C++ standard**: C++17
- **Config**: `colcon_defaults.yaml` (symlink install, RelWithDebInfo)
- **Platforms**: Linux Ubuntu 22.04/24.04, AMD64 and ARM64
- **ABI and versions**: shared libraries get the SOVERSION `MAJOR.MINOR` of `package.xml`, so a
  patch release must keep the ABI. Changing the layout of a public type (data members added,
  removed or reordered, virtual functions) or an exported signature needs a minor bump
  (`catkin_prepare_release --bump minor`): otherwise packages built against the previous patch
  release load the new library and silently corrupt memory (e.g. a struct grown by the library
  overruns the caller's stack copy).
- **Compatibility gates:** when code is gated by a header check, feature macro or version test (`__has_include`, `*_HAS_*`, `MRPT_VERSION >= ...`) only so it builds against dependency versions already released in the active ROS 2 distros, add it to "Compatibility gates" below (gate, dependency, first version with it, date). About once a month, check whether every active (non-EOL) ROS 2 distro ships that version (`ros/rosdistro` `<distro>/distribution.yaml`, then the binary sync); once all do, delete the fallback code and the entry.

---

## Key External Dependencies

| Dependency | Purpose |
|------------|---------|
| **mola_kernel** | `RawDataSourceBase`, `OfflineDatasetSource` interfaces |
| **MRPT** (3.x, rosdistro `mrpt3`; 2.x is not supported) | Observation types, poses, serialization |
| **mola_yaml** | YAML config parsing with variable expansion |

---

## Testing & CI

- **CI**: `.github/workflows/build-ros.yml` — builds on ROS 2 Humble, Jazzy, Rolling
- **Style**: `.clang-format` / `.clang-tidy` enforced in CI

---

## Common Patterns

### Adding a New Dataset Reader
1. Inherit from `mola_kernel::RawDataSourceBase` (and `OfflineDatasetSource` if offline)
2. Override `initialize()`, `spinOnce()`, `datasetEntry()`, `datasetSize()`
3. Register the plugin via CMake macros from `mola_common`
4. Write a YAML config referencing the dataset path and parameters

### YAML Configuration
Dataset path and sequence are set via YAML variables, e.g.:
```yaml
- type: mola_input_kitti_dataset::KittiOdometryDataset
  params:
    base_dir: ${KITTI_BASE_DIR}
    sequence: '00'
```

## Compatibility gates

Last checked 2026-11-30, against the binary sync of humble, jazzy, kilted (active until its EOL is
announced) and lyrical, and rosdistro for rolling (no synced binaries for its platform yet).

None.
