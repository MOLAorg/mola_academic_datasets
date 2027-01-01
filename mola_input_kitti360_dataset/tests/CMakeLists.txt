# Unit tests:
mola_add_test(
  TARGET  test-kitti360-points
  SOURCES test-kitti360-points.cpp
  LINK_LIBRARIES
  mola_input_kitti360_dataset
  mrpt::mrpt_maps
)
