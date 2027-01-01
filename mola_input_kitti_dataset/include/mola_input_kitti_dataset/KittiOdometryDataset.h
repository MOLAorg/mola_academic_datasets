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
 * @file   KittiOdometryDataset.h
 * @brief  RawDataSource from Kitti odometry/SLAM datasets
 * @author Jose Luis Blanco Claraco
 * @date   Nov 29, 2018
 */
#pragma once

#include <mola_kernel/interfaces/Dataset_UI.h>
#include <mola_kernel/interfaces/OfflineDatasetSource.h>
#include <mola_kernel/interfaces/RawDataSourceBase.h>
#include <mrpt/core/Clock.h>
#include <mrpt/img/TCamera.h>
#include <mrpt/math/TPose3D.h>
#include <mrpt/obs/obs_frwds.h>

#include <array>

// forward declarations:
namespace mrpt::obs
{
class CObservationPointCloud;
}

namespace mola
{
/** RawDataSource from Kitti odometry/SLAM datasets.
 * Each "sequence" directory contains these sensor streams:
 * - `image_0` & `image_1`: A grayscale stereo camera pair
 * - `image_2` & `image_3`: An RGB stereo camera pair
 * - `lidar`: Velodyne 3D LIDAR
 * - Ground truth poses
 *
 * If the option `clouds_as_organized_points` is true, point cloud
 * are published as mrpt::obs::CObservationRotatingScan.
 * Otherwise (default), they are published as mrpt::obs::CObservationPointCloud
 * with X,Y,Z,I channels.
 *
 * The sequence to load is determined by the `sequence` parameter (e.g. via
 * config yaml file), from these possible values:
 *
 * \code
 * sequence: 00|01|02|...|20|21
 * \endcode
 *
 * Expected contents under `base_dir` directory:
 *
 * \code
 * KITTI/
 * ├── poses        # ground truth poses
 * │  ├── 00.txt
 * │  ├── 01.txt
 * │   ...
 * │  ├── 09.txt
 * │  └── 10.txt
 * │
 * ├── sequences
 * │   ├ 00
 * │   │ ├── calib.txt
 * │   │ ├── times.txt
 * │   │ ├── image_0
 * │   │ |   ├── 000000.png
 * │   │ |   ├── 000001.png
 * │   │ |   ...
 * │   │ ├── image_1
 * │   │ |   ├── 000000.png
 * │   │ |   ├── 000001.png
 * │   │ |   ...
 * │   │ └── velodyne
 * │   │     ├── 000000.bin
 * │   │     ├── 000001.bin
 * ... ...    ...
 * │   ├ 01
 * │   │ ├── calib.txt
 * ... ...    ...
 * \endcode
 *
 * - Example `base_dir`: `/mnt/storage/KITTI/` (normally read from
 *   environment variable `KITTI_BASE_DIR` in mola-cli launch files).
 *
 * LiDAR points are lifted by a fixed elevation angle, an intrinsic calibration
 * correction of this sensor (see "IMLS-SLAM: scan-to-model matching based on
 * 3D data", JE Deschaud, 2018). The angle is taken from, in order of
 * precedence:
 * - The optional parameter `vertical_angle_offset_deg` [degrees].
 * - The environment variable `MOLA_KITTI_VERTICAL_ANGLE_OFFSET_DEG` [degrees],
 *   useful for applications that build this module configuration internally.
 * - The default, 0.205 degrees.
 *
 * Use `0` to disable this correction. An environment value that is not a
 * number is an error. The value in use and its source are logged at
 * initialization as `vertical_angle_offset_deg=<value> (source:
 * default|environment|yaml)`; the source is `member` if the public member was
 * changed before initialization and none of the above is given.
 *
 * The azimuth of the points is corrected too, for an encoder error of this
 * sensor that repeats once per turn:
 * `azimuth += C*cos(azimuth) + S*sin(azimuth)`. See arXiv:2612.47511.
 * The terms are set in the same way:
 * - `C`: parameter `azimuth_correction_cos_deg`, or environment variable
 *   `MOLA_KITTI_AZIMUTH_CORRECTION_COS_DEG` [degrees]. Default: 0.0334.
 * - `S`: parameter `azimuth_correction_sin_deg`, or environment variable
 *   `MOLA_KITTI_AZIMUTH_CORRECTION_SIN_DEG` [degrees]. Default: 0.
 *
 * Set the three angles to `0` to get the points as recorded.
 *
 * \note The published calibration between the GPS/INS and the LiDAR has an error
 * of about 0.3 degrees in yaw, which partly hides the effect of the azimuth
 * error in the translation metric of the KITTI benchmark. With the azimuth
 * corrected, trajectories are more accurate but that metric may become worse,
 * unless the yaw is corrected too: `kitti-metrics-eval` reports both results.
 *
 * \ingroup mola_input_kitti_dataset_grp */
class KittiOdometryDataset : public RawDataSourceBase,
                             public OfflineDatasetSource,
                             public Dataset_UI
{
  DEFINE_MRPT_OBJECT(KittiOdometryDataset, mola)

 public:
  KittiOdometryDataset();

  // See docs in base class
  void         spinOnce() override;
  bool         hasGroundTruthTrajectory() const override { return !groundTruthTrajectory_.empty(); }
  trajectory_t getGroundTruthTrajectory() const override { return groundTruthTrajectory_; }

  /** Direct programmatic access to dataset observations.
   * The type of the lidar observation can be either:
   * - mrpt::obs::CObservationPointCloud (`clouds_as_organized_points_`=false)
   * - mrpt::obs::CObservationRotatingScan
   *   (`clouds_as_organized_points_`=true)
   */
  std::shared_ptr<mrpt::obs::CObservation>      getPointCloud(timestep_t step) const;
  std::shared_ptr<mrpt::obs::CObservationImage> getImage(
      const unsigned int cam_idx, timestep_t step) const;

  // See docs in base class:
  size_t datasetSize() const override;

  mrpt::obs::CSensoryFrame::Ptr datasetGetObservations(size_t timestep) const override;

  // Virtual interface of Dataset_UI (see docs in derived class)
  size_t datasetUI_size() const override { return datasetSize(); }
  size_t datasetUI_lastQueriedTimestep() const override
  {
    auto lck = mrpt::lockHelper(dataset_ui_mtx_);
    return last_used_tim_index_;
  }
  double datasetUI_playback_speed() const override
  {
    auto lck = mrpt::lockHelper(dataset_ui_mtx_);
    return time_warp_scale_;
  }
  void datasetUI_playback_speed(double speed) override
  {
    auto lck         = mrpt::lockHelper(dataset_ui_mtx_);
    time_warp_scale_ = speed;
  }
  bool datasetUI_paused() const override
  {
    auto lck = mrpt::lockHelper(dataset_ui_mtx_);
    return paused_;
  }
  void datasetUI_paused(bool paused) override
  {
    auto lck = mrpt::lockHelper(dataset_ui_mtx_);
    paused_  = paused;
  }
  void datasetUI_teleport(size_t timestep) override
  {
    auto lck       = mrpt::lockHelper(dataset_ui_mtx_);
    teleport_here_ = timestep;
  }
  std::optional<double> datasetUI_time() const override
  {
    auto lck = mrpt::lockHelper(dataset_ui_mtx_);
    return ui_dataset_time_;
  }
  std::optional<double> datasetUI_total_time() const override
  {
    if (lst_timestamps_.size() < 2)
    {
      return {};
    }
    return lst_timestamps_.back() - lst_timestamps_.front();
  }

  /** Default of the `vertical_angle_offset_deg` parameter [degrees]. See:
   *  "IMLS-SLAM: scan-to-model matching based on 3D data", JE Deschaud, 2018.
   */
  static constexpr double DEFAULT_VERTICAL_ANGLE_OFFSET_DEG = 0.205;

  /** Elevation angle [radians] by which each LiDAR point is lifted.
   * initialize() sets it from the `vertical_angle_offset_deg` parameter or the
   * `MOLA_KITTI_VERTICAL_ANGLE_OFFSET_DEG` environment variable, if present.
   * It may also be overwritten afterwards.
   */
  double VERTICAL_ANGLE_OFFSET = mrpt::DEG2RAD(DEFAULT_VERTICAL_ANGLE_OFFSET_DEG);

  /** Default of the `azimuth_correction_cos_deg` parameter [degrees]. See:
   *  arXiv:2612.47511.
   */
  static constexpr double DEFAULT_AZIMUTH_CORRECTION_COS_DEG = 0.0334;

  /** Terms [radians] of the azimuth correction, `C*cos(az) + S*sin(az)`.
   * initialize() sets them from the parameters or the environment variables
   * described above, if present. They may also be overwritten afterwards.
   */
  double AZIMUTH_CORRECTION_COS = mrpt::DEG2RAD(DEFAULT_AZIMUTH_CORRECTION_COS_DEG);
  double AZIMUTH_CORRECTION_SIN = 0;

 protected:
  // See docs in base class
  void initialize_rds(const Yaml& cfg) override;

 private:
  bool                               initialized_ = false;
  std::string                        base_dir_;  //!< base dir for "sequences/*".
  std::string                        sequence_;  //!< "00", "01", ...
  bool                               clouds_as_organized_points_ = false;
  unsigned int                       range_matrix_column_count_  = 2000;
  unsigned int                       range_matrix_row_count_     = 64;
  timestep_t                         replay_next_tim_index_{0};
  bool                               publish_lidar_{true};
  bool                               publish_ground_truth_{true};
  std::array<bool, 4>                publish_image_{{true, true, true, true}};
  std::array<mrpt::img::TCamera, 4>  cam_intrinsics_;
  std::array<mrpt::math::TPose3D, 4> cam_poses_;  //!< wrt vehicle origin

  std::optional<mrpt::Clock::time_point> last_play_wallclock_time_;
  double                                 last_dataset_time_ = 0;

  /// Copy of last_dataset_time_ for the GUI, guarded by dataset_ui_mtx_.
  double ui_dataset_time_ = 0;

  std::array<std::vector<std::string>, 4>                                   lst_image_;
  std::vector<std::string>                                                  lst_velodyne_;
  mrpt::math::CMatrixDouble                                                 groundTruthPoses_;
  trajectory_t                                                              groundTruthTrajectory_;
  mutable std::map<timestep_t, mrpt::obs::CObservation::Ptr>                read_ahead_lidar_obs_;
  mutable std::map<timestep_t, std::array<mrpt::obs::CObservation::Ptr, 4>> read_ahead_image_obs_;

  std::vector<double> lst_timestamps_;
  double              replay_time_{.0};
  std::string         seq_dir_;

  mutable timestep_t    last_used_tim_index_ = 0;
  bool                  paused_              = false;
  double                time_warp_scale_     = 1.0;
  std::optional<size_t> teleport_here_;
  mutable std::mutex    dataset_ui_mtx_;

  void load_img(const unsigned int cam_idx, const timestep_t step) const;
  void load_lidar(timestep_t step) const;

  void autoUnloadOldEntries() const;
};

}  // namespace mola
