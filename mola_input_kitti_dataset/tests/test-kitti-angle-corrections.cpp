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
 * @file   test-kitti-angle-corrections.cpp
 * @brief  Checks the elevation and azimuth corrections of the points, with a synthetic sequence
 */

#include <mola_input_kitti_dataset/KittiOdometryDataset.h>
#include <mrpt/core/bits_math.h>
#include <mrpt/obs/CObservationPointCloud.h>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <vector>

namespace
{
namespace fs = std::filesystem;

constexpr size_t NUM_POINTS = 360;
constexpr double DISTANCE   = 20.0;  // [m], horizontal
constexpr double HEIGHT     = -1.7;  // [m]

const char* const ENV_ELEVATION = "MOLA_KITTI_VERTICAL_ANGLE_OFFSET_DEG";
const char* const ENV_COS       = "MOLA_KITTI_AZIMUTH_CORRECTION_COS_DEG";
const char* const ENV_SIN       = "MOLA_KITTI_AZIMUTH_CORRECTION_SIN_DEG";

double point_azimuth(size_t i) { return (static_cast<double>(i) + 0.5) * 2.0 * M_PI / NUM_POINTS; }

void write_text(const fs::path& file, const std::string& text)
{
  std::ofstream f(file);
  f << text;
  ASSERT_(f.good());
}

void create_dataset(const fs::path& root)
{
  const auto seqDir = root / "sequences" / "00";
  fs::create_directories(seqDir / "velodyne");
  write_text(seqDir / "times.txt", "0.0\n");

  std::string calib;
  for (int i = 0; i < 4; i++)
  {
    calib += "P" + std::to_string(i) + ": 700 0 600 0 0 700 180 0 0 0 1 0\n";
  }
  calib += "Tr: 0 -1 0 0 0 0 -1 0 1 0 0 0\n";
  write_text(seqDir / "calib.txt", calib);

  std::vector<float> xyzi;
  for (size_t i = 0; i < NUM_POINTS; i++)
  {
    const double az = point_azimuth(i);
    xyzi.push_back(static_cast<float>(DISTANCE * std::cos(az)));
    xyzi.push_back(static_cast<float>(DISTANCE * std::sin(az)));
    xyzi.push_back(static_cast<float>(HEIGHT));
    xyzi.push_back(0.5f);
  }
  // A last point on the vertical axis, whose azimuth is not defined:
  xyzi.insert(xyzi.end(), {0.0f, 0.0f, 2.0f, 0.5f});

  std::ofstream f(seqDir / "velodyne" / "000000.bin", std::ios::binary);
  f.write(
      reinterpret_cast<const char*>(xyzi.data()),
      static_cast<std::streamsize>(xyzi.size() * sizeof(float)));
  ASSERT_(f.good());
}

/// Expected corrections [degrees]
struct Angles
{
  double elevation = 0;
  double cosTerm   = 0;
  double sinTerm   = 0;
};

void check(const fs::path& root, const std::string& extraParams, const Angles& expected)
{
  mola::KittiOdometryDataset dataset;
  dataset.initialize(mola::Yaml::FromText(
      "params:\n"
      "  base_dir: '" +
      root.string() +
      "'\n"
      "  sequence: '00'\n" +
      extraParams));

  const auto obs =
      std::dynamic_pointer_cast<mrpt::obs::CObservationPointCloud>(dataset.getPointCloud(0));
  ASSERT_(obs);
  ASSERT_(obs->pointcloud);
  ASSERT_EQUAL_(obs->pointcloud->size(), NUM_POINTS + 1);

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
  ASSERT_EQUAL_(xs[NUM_POINTS], 0.0f);
  ASSERT_EQUAL_(ys[NUM_POINTS], 0.0f);
  ASSERT_EQUAL_(zs[NUM_POINTS], 2.0f);
}

void set_env(const char* name, const char* value)
{
#if defined(_WIN32)
  _putenv_s(name, value);
#else
  ::setenv(name, value, 1);
#endif
}

void run_all(const fs::path& root)
{
  for (const char* name : {ENV_ELEVATION, ENV_COS, ENV_SIN})
  {
    set_env(name, "");
  }

  constexpr double DEFAULT_ELEVATION =
      mola::KittiOdometryDataset::DEFAULT_VERTICAL_ANGLE_OFFSET_DEG;
  constexpr double DEFAULT_COS = mola::KittiOdometryDataset::DEFAULT_AZIMUTH_CORRECTION_COS_DEG;

  // Defaults: both the elevation and the azimuth are corrected.
  ASSERT_(DEFAULT_COS != 0);
  check(root, "", {DEFAULT_ELEVATION, DEFAULT_COS, 0});
  // Points as recorded:
  check(root, "  vertical_angle_offset_deg: 0\n  azimuth_correction_cos_deg: 0\n", {0, 0, 0});
  // Each term alone, and all together (large values, to see any error in the formula):
  check(root, "  vertical_angle_offset_deg: 0\n  azimuth_correction_cos_deg: 1.5\n", {0, 1.5, 0});
  check(
      root,
      "  vertical_angle_offset_deg: 0\n"
      "  azimuth_correction_cos_deg: 0\n"
      "  azimuth_correction_sin_deg: -2\n",
      {0, 0, -2});
  const std::string all =
      "  vertical_angle_offset_deg: 0.5\n"
      "  azimuth_correction_cos_deg: 1.5\n"
      "  azimuth_correction_sin_deg: -2\n";
  check(root, all, {0.5, 1.5, -2});

  // Environment variables, and the precedence of the parameters over them:
  set_env(ENV_COS, "0");
  check(root, "", {DEFAULT_ELEVATION, 0, 0});
  set_env(ENV_ELEVATION, "0.1");
  set_env(ENV_COS, "0.7");
  set_env(ENV_SIN, "0.3");
  check(root, "", {0.1, 0.7, 0.3});
  check(root, all, {0.5, 1.5, -2});

  // A value that is not a number is an error:
  set_env(ENV_COS, "0.7deg");
  bool thrown = false;
  try
  {
    check(root, "", {0.1, 0.7, 0.3});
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
  const auto root  = fs::temp_directory_path() / ("mola_test_kitti_" + std::to_string(stamp));

  int ret = 0;
  try
  {
    create_dataset(root);
    run_all(root);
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
