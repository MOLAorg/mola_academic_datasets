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
 * @file   test-kitti360-point-timestamps.cpp
 * @brief  Checks the per-point timestamps generated from the azimuth, with a small synthetic drive
 */

#include <mola_input_kitti360_dataset/Kitti360Dataset.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/obs/CObservationPointCloud.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <vector>

namespace
{
namespace fs = std::filesystem;

constexpr double SWEEP_DURATION = 0.104;  // [s]
constexpr size_t NUM_POINTS     = 360;

/// Stamps of the synthetic scans [s]. There are gaps, as if some scans were missing.
const std::vector<std::vector<double>> SCAN_STAMPS = {
    {1.0, 1.104, 1.208, 2.704, 2.808, 2.912},
    {1.0, 1.104, 1.312},
};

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
      const double az = (static_cast<double>(k) + 0.5) * 2.0 * M_PI / NUM_POINTS;
      xyzi.push_back(static_cast<float>(10.0 * std::cos(az)));
      xyzi.push_back(static_cast<float>(10.0 * std::sin(az)));
      xyzi.push_back(-1.0f);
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
}  // namespace

int main()
{
  const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
  const auto root  = fs::temp_directory_path() / ("mola_test_kitti360_" + std::to_string(stamp));

  int ret = 0;
  try
  {
    for (size_t i = 0; i < SCAN_STAMPS.size(); i++)
    {
      const auto dir = root / std::to_string(i);
      create_dataset(dir, SCAN_STAMPS[i]);
      test_point_timestamps(dir, SCAN_STAMPS[i].size());
    }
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
