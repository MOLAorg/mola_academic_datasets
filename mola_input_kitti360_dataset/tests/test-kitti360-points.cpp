/*               _
 _ __ ___   ___ | | __ _
| '_ ` _ \ / _ \| |/ _` | Modular Optimization framework for
| | | | | | (_) | | (_| | Localization and mApping (MOLA)
|_| |_| |_|\___/|_|\__,_| https://github.com/MOLAorg/mola

 Copyright (C) 2018-2026 Jose Luis Blanco, University of Almeria,
                         and individual contributors.
 SPDX-License-Identifier: GPL-3.0
 See LICENSE for full license information.
*/

/**
 * @file   test-kitti360-points.cpp
 * @brief  Checks the per-point timestamps generated from the azimuth, and the corrections of the
 *         elevation and azimuth of the points, with a small synthetic drive
 */

#include <mola_input_kitti360_dataset/Kitti360Dataset.h>
#include <mrpt/core/bits_math.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/obs/CObservationPointCloud.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace
{
namespace fs = std::filesystem;

constexpr double SWEEP_DURATION = 0.104;  // [s]
constexpr size_t NUM_POINTS     = 360;
constexpr double DISTANCE       = 10.0;  // [m], horizontal
constexpr double HEIGHT         = -1.0;  // [m]

const char* const ENV_ELEVATION = "MOLA_KITTI360_VERTICAL_ANGLE_OFFSET_DEG";
const char* const ENV_COS       = "MOLA_KITTI360_AZIMUTH_CORRECTION_COS_DEG";
const char* const ENV_SIN       = "MOLA_KITTI360_AZIMUTH_CORRECTION_SIN_DEG";

/// Stamps of the synthetic scans [s]. There are gaps, as if some scans were missing.
const std::vector<std::vector<double>> SCAN_STAMPS = {
    {1.0, 1.104, 1.208, 2.704, 2.808, 2.912},
    {1.0, 1.104, 1.312},
};

double point_azimuth(size_t i) { return (static_cast<double>(i) + 0.5) * 2.0 * M_PI / NUM_POINTS; }

void write_text(const fs::path& file, const std::string& text)
{
  std::ofstream f(file);
  f << text;
  ASSERT_(f.good());
}

void create_dataset(const fs::path& root, const std::vector<double>& scanStamps)
{
  const auto lidarDir = root / "data_3d_raw" / "2013_05_28_drive_0003_sync" / "velodyne_points";
  fs::create_directories(lidarDir / "data");
  fs::create_directories(root / "calibration");

  const std::string pose = "1 0 0 0 0 1 0 0 0 0 1 0";
  write_text(root / "calibration" / "calib_cam_to_velo.txt", pose + "\n");

  std::string camPoses;
  for (int i = 0; i < 4; i++)
  {
    camPoses += "image_0" + std::to_string(i) + ": " + pose + "\n";
  }
  write_text(root / "calibration" / "calib_cam_to_pose.txt", camPoses);

  std::string cameras;
  for (const std::string id : {"00", "01"})
  {
    cameras += "S_rect_" + id + ": 1408 376\n";
    cameras += "R_rect_" + id + ": 1 0 0 0 1 0 0 0 1\n";
    cameras += "P_rect_" + id + ": 500 0 700 0 0 500 200 0 0 0 1 0\n";
  }
  write_text(root / "calibration" / "perspective.txt", cameras);

  std::string stamps;
  for (size_t i = 0; i < scanStamps.size(); i++)
  {
    char line[100];
    std::snprintf(line, sizeof(line), "2013-05-28 08:46:%012.9f\n", scanStamps[i]);
    stamps += line;

    // One point per degree, in the order of the original files: from the front, counterclockwise
    std::vector<float> xyzi;
    for (size_t k = 0; k < NUM_POINTS; k++)
    {
      const double az = point_azimuth(k);
      xyzi.push_back(static_cast<float>(DISTANCE * std::cos(az)));
      xyzi.push_back(static_cast<float>(DISTANCE * std::sin(az)));
      xyzi.push_back(static_cast<float>(HEIGHT));
      xyzi.push_back(0.5f);
    }
    char name[50];
    std::snprintf(name, sizeof(name), "%010zu.bin", i);
    std::ofstream f(lidarDir / "data" / name, std::ios::binary);
    f.write(
        reinterpret_cast<const char*>(xyzi.data()),
        static_cast<std::streamsize>(xyzi.size() * sizeof(float)));
    ASSERT_(f.good());
  }
  write_text(lidarDir / "timestamps.txt", stamps);
}

void test_point_timestamps(const fs::path& root, const size_t numScans)
{
  mola::Kitti360Dataset dataset;
  dataset.initialize(mola::Yaml::FromText(
      "params:\n"
      "  base_dir: '" +
      root.string() +
      "'\n"
      "  sequence: '03'\n"));

  ASSERT_EQUAL_(dataset.datasetSize(), numScans);

  for (size_t step = 0; step < numScans; step++)
  {
    const auto obs =
        std::dynamic_pointer_cast<mrpt::obs::CObservationPointCloud>(dataset.getPointCloud(step));
    ASSERT_(obs);
    ASSERT_(obs->pointcloud);
    ASSERT_EQUAL_(obs->pointcloud->size(), NUM_POINTS);

    const auto* ts = obs->pointcloud->getPointsBufferRef_float_field("t");
    ASSERT_(ts);
    ASSERT_EQUAL_(ts->size(), NUM_POINTS);

    const auto& xs = obs->pointcloud->getPointsBufferRef_x();
    const auto& ys = obs->pointcloud->getPointsBufferRef_y();
    for (size_t i = 0; i < NUM_POINTS; i++)
    {
      // The turn starts and ends at the rear, clockwise, and the scan stamp is that of its end:
      const double az       = std::atan2(ys[i], xs[i]);
      const double expected = -SWEEP_DURATION * (az + M_PI) / (2.0 * M_PI);
      ASSERT_NEAR_((*ts)[i], expected, 1e-5);
    }
  }
}

/// Expected corrections [degrees]
struct Angles
{
  double elevation = 0;
  double cosTerm   = 0;
  double sinTerm   = 0;
};

void check_angles(const fs::path& root, const std::string& extraParams, const Angles& expected)
{
  mola::Kitti360Dataset dataset;
  dataset.initialize(mola::Yaml::FromText(
      "params:\n"
      "  base_dir: '" +
      root.string() +
      "'\n"
      "  sequence: '03'\n" +
      extraParams));

  const auto obs =
      std::dynamic_pointer_cast<mrpt::obs::CObservationPointCloud>(dataset.getPointCloud(0));
  ASSERT_(obs);
  ASSERT_(obs->pointcloud);
  ASSERT_EQUAL_(obs->pointcloud->size(), NUM_POINTS);

  const auto& xs = obs->pointcloud->getPointsBufferRef_x();
  const auto& ys = obs->pointcloud->getPointsBufferRef_y();
  const auto& zs = obs->pointcloud->getPointsBufferRef_z();

  const double range     = std::hypot(DISTANCE, HEIGHT);
  const double elevation = std::atan2(HEIGHT, DISTANCE) + mrpt::DEG2RAD(expected.elevation);
  for (size_t i = 0; i < NUM_POINTS; i++)
  {
    double az = point_azimuth(i);
    az += mrpt::DEG2RAD(expected.cosTerm * std::cos(az) + expected.sinTerm * std::sin(az));
    ASSERT_NEAR_(xs[i], range * std::cos(elevation) * std::cos(az), 1e-4);
    ASSERT_NEAR_(ys[i], range * std::cos(elevation) * std::sin(az), 1e-4);
    ASSERT_NEAR_(zs[i], range * std::sin(elevation), 1e-4);
  }
}

void set_env(const char* name, const char* value)
{
#if defined(_WIN32)
  _putenv_s(name, value);
#else
  ::setenv(name, value, 1);
#endif
}

void test_angle_corrections(const fs::path& root)
{
  constexpr double DEFAULT_ELEVATION = mola::Kitti360Dataset::DEFAULT_VERTICAL_ANGLE_OFFSET_DEG;
  constexpr double DEFAULT_COS       = mola::Kitti360Dataset::DEFAULT_AZIMUTH_CORRECTION_COS_DEG;

  // Defaults: both the elevation and the azimuth are corrected.
  ASSERT_(DEFAULT_COS != 0);
  check_angles(root, "", {DEFAULT_ELEVATION, DEFAULT_COS, 0});
  // Points as recorded:
  const std::string none =
      "  vertical_angle_offset_deg: 0\n"
      "  azimuth_correction_cos_deg: 0\n";
  check_angles(root, none, {0, 0, 0});
  // All the terms together (large values, to see any error in the formula):
  const std::string all =
      "  vertical_angle_offset_deg: 0.5\n"
      "  azimuth_correction_cos_deg: 1.5\n"
      "  azimuth_correction_sin_deg: -2\n";
  check_angles(root, all, {0.5, 1.5, -2});

  // Environment variables, and the precedence of the parameters over them:
  set_env(ENV_COS, "0");
  check_angles(root, "", {DEFAULT_ELEVATION, 0, 0});
  set_env(ENV_ELEVATION, "0.1");
  set_env(ENV_COS, "0.7");
  set_env(ENV_SIN, "0.3");
  check_angles(root, "", {0.1, 0.7, 0.3});
  check_angles(root, all, {0.5, 1.5, -2});

  // A value that is not a number is an error:
  set_env(ENV_COS, "0.7deg");
  bool thrown = false;
  try
  {
    check_angles(root, "", {0.1, 0.7, 0.3});
  }
  catch (const std::exception& e)
  {
    thrown = std::string(e.what()).find(ENV_COS) != std::string::npos;
  }
  ASSERT_(thrown);
}
}  // namespace

int main()
{
  const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
  const auto root  = fs::temp_directory_path() / ("mola_test_kitti360_" + std::to_string(stamp));

  int ret = 0;
  try
  {
    for (const char* name : {ENV_ELEVATION, ENV_COS, ENV_SIN})
    {
      set_env(name, "");
    }
    for (size_t i = 0; i < SCAN_STAMPS.size(); i++)
    {
      const auto dir = root / std::to_string(i);
      create_dataset(dir, SCAN_STAMPS[i]);
      test_point_timestamps(dir, SCAN_STAMPS[i].size());
    }
    test_angle_corrections(root / "0");
    std::cout << "Test passed.\n";
  }
  catch (const std::exception& e)
  {
    std::cerr << e.what() << "\n";
    ret = 1;
  }
  fs::remove_all(root);
  return ret;
}
