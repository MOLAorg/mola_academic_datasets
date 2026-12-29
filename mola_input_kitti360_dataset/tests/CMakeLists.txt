# Unit tests:
mola_add_test(
  TARGET  test-kitti360-point-timestamps
  SOURCES test-kitti360-point-timestamps.cpp
  LINK_LIBRARIES
  mola_input_kitti360_dataset
  mrpt::mrpt_maps
)
