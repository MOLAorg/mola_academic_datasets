# Unit tests:
mola_add_test(
  TARGET  test-kitti-angle-corrections
  SOURCES test-kitti-angle-corrections.cpp
  LINK_LIBRARIES
  mola_input_kitti_dataset
  mrpt::mrpt_maps
)
