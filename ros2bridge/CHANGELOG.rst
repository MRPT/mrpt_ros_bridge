^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mrpt_libros_bridge
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

4.4.0 (2026-12-29)
------------------
* Merge pull request `#32 <https://github.com/MRPT/mrpt_ros_bridge/issues/32>`_ from MRPT/fix/toros-uint32-fields
  toROS(PointCloud2): export the uint32 fields of generic point maps
* Merge pull request `#30 <https://github.com/MRPT/mrpt_ros_bridge/issues/30>`_ from MRPT/fix/pointcloud2-append
  fromROS(PointCloud2): append the points of several messages to a map
* Merge pull request `#28 <https://github.com/MRPT/mrpt_ros_bridge/issues/28>`_ from MRPT/perf/pointcloud2-fields
  fromROS(PointCloud2): look up each point field once per cloud
* Contributors: Jose Luis Blanco-Claraco

4.3.1 (2026-12-23)
------------------
* Merge pull request `#24 <https://github.com/MRPT/mrpt_ros_bridge/issues/24>`_ from MRPT/fix/absolute-point-stamps-from-header
  PointCloud2: absolute point timestamps relative to the message stamp
* package.xml: SPDX license string
* Contributors: Jan Vermaete, Jose Luis Blanco-Claraco

4.3.0 (2026-12-01)
------------------
* RGB-D cameras: new RgbdAssembler, which builds CObservation3DRangeScan from depth images (16UC1/32FC1, raw or compressedDepth PNG/RVL), intensity images and their camera_info, and new rosbag2ToRgbd() (`#22 <https://github.com/MRPT/mrpt_ros_bridge/issues/22>`_)
* fromROS(CameraInfo): apply ROI and binning, and new `rectified` argument to take the intrinsics from P for rectified images (`#22 <https://github.com/MRPT/mrpt_ros_bridge/issues/22>`_)
* toROS(CImage): drop the alpha channel of RGBA images, and write 16-bit images as mono16/rgb16 (`#23 <https://github.com/MRPT/mrpt_ros_bridge/issues/23>`_)
* Image message conversions are 17 to 150 times faster (`#23 <https://github.com/MRPT/mrpt_ros_bridge/issues/23>`_)
* Exact integer conversion between ROS and MRPT timestamps (could be off by one 100 ns tick) (`#23 <https://github.com/MRPT/mrpt_ros_bridge/issues/23>`_)
* Contributors: Jose Luis Blanco-Claraco

4.2.0 (2026-11-23)
------------------
* New MRPT <-> ROS conversions: CameraInfo <-> TCamera, CompressedImage <-> CImage, CObservationOdometry -> nav_msgs/Odometry
* toROS() fixes for IMU (orientation from yaw/pitch/roll, diagonal covariances), LaserScan (invalid rays as +inf, clockwise scans, intensities) and NavSatFix (RTK fix status)
* Fix PoseWithCovariance <-> CPose3DPDFGaussian rotation covariance conversion (`#15 <https://github.com/MRPT/mrpt_ros_bridge/issues/15>`_)
* Fix fromROS(LaserScan) ray index mapping, and derive its aperture from angle_increment (`#16 <https://github.com/MRPT/mrpt_ros_bridge/issues/16>`_)
* rosbag2To*() converters: deserialize in place without copying the message payload (~30% faster), reject empty payloads, and add unit tests
* Drop the unused cv_bridge dependency
* Contributors: Jose Luis Blanco-Claraco

4.1.0 (2026-11-01)
------------------
* fromROS(Image): demosaic 8-bit Bayer images (bayer_rggb8, ...) with CImage::loadFromBayerBuffer() (`#14 <https://github.com/MRPT/mrpt_ros_bridge/issues/14>`_)
* New bayerPatternFromROS(): ROS Bayer encoding to mrpt::img::BayerPattern
* Require mrpt_img and mrpt_obs >= 3.3
* Contributors: Jose Luis Blanco-Claraco

4.0.1 (2026-10-23)
------------------
* Merge pull request `#13 <https://github.com/MRPT/mrpt_ros_bridge/issues/13>`_ from MRPT/fix/imu-timestamp
  ros2bridge: fromROS(Imu) now copies the message timestamp
* ros2bridge: fromROS(Imu) now copies the message timestamp
  Without it, CObservationIMU kept its default timestamp (the wall-clock
  time of creation), which mismatches all other sensors when replaying
  bags or using simulated time. This makes it consistent with the
  NavSatFix, GPSFix and LaserScan converters.
  Adds unit tests for the IMU converter.
* Contributors: Jose Luis Blanco-Claraco

4.0.0 (2026-09-19)
------------------
* Port to MRPT 3.x API and fix exported CMake config and dependencies accordingly
* Add unit tests for the ROS <-> MRPT image conversions and pose conversions
* Fix image conversion bugs (encoding handling, RGB/BGR order, buffer overread)
* Contributors: Jose Luis Blanco-Claraco

3.5.3 (2026-04-24)
------------------
* Merge pull request `#8 <https://github.com/MRPT/mrpt_ros_bridge/issues/8>`_ from MRPT/fix/potential-ub-reinterpret-cast
  FIX: Potential UB for reinterpret_cast
* FIX: Potential UB for reinterpret_cast
* Contributors: Jose Luis Blanco-Claraco

3.5.2 (2026-04-23)
------------------
* Merge pull request `#7 <https://github.com/MRPT/mrpt_ros_bridge/issues/7>`_ from MRPT/fix/gps-nmea-regression
  Fix/gps nmea regression
* Add GPS unit tests
* FIX: Regression in populating GPS ROS2 messages for mrpt>=2.15.11
* Contributors: Jose Luis Blanco-Claraco

3.5.1 (2026-04-06)
------------------
* Merge pull request `#6 <https://github.com/MRPT/mrpt_ros_bridge/issues/6>`_ from MRPT/fix/new-mrpt-api
  Update to build against mrpt >=2.15.13
* Update to build against mrpt >=2.15.13 (pointcloud field names as std::string instead of string_view)
* Merge pull request `#5 <https://github.com/MRPT/mrpt_ros_bridge/issues/5>`_ from MRPT/feat/new-gps-obs-fields
  Support new MRPT 2.15.11 GPS data fields
* Support new MRPT 2.15.11 GPS data fields
* Contributors: Jose Luis Blanco-Claraco

3.5.0 (2026-02-17)
------------------
* Merge pull request `#4 <https://github.com/MRPT/mrpt_ros_bridge/issues/4>`_ from MRPT/feat/parse-gps-fix
  Support converting GpsFix messages too
* Support converting GpsFix messages too
* Contributors: Jose Luis Blanco-Claraco

3.4.0 (2026-02-14)
------------------
* Merge pull request `#3 <https://github.com/MRPT/mrpt_ros_bridge/issues/3>`_ from MRPT/feat/refactor-rosbag2
  Refactor to reuse common code in mola bridge and rosbag input
* fix reversed tf look up
* Gracefully handle optional rosbag2_cpp
* Fix bug: in stereo_msg conversion
* Refactor to reuse common code in mola bridge and rosbag input
* Contributors: Jose Luis Blanco-Claraco

3.3.0 (2026-02-11)
------------------
* Merge pull request `#2 <https://github.com/MRPT/mrpt_ros_bridge/issues/2>`_ from MRPT/feat/support-gps-msgs
  Add support for gps_msgs types too
* Add support for gps_msgs types too
* Contributors: Jose Luis Blanco-Claraco

3.2.0 (2026-02-06)
------------------
* Merge pull request `#1 <https://github.com/MRPT/mrpt_ros_bridge/issues/1>`_ from MRPT/feat/export-pointcloud-color
  Fix: export RGB color clouds in the expected format by RViz/PCL
* Fix: export RGB color clouds in the expected format by RViz/PCL
* Support LaserScan.scan_time for mrpt 2.15.6
* Contributors: Jose Luis Blanco-Claraco

3.1.1 (2025-12-26)
------------------
* Prepare for API change in mrpt 2.15.4
* Contributors: Jose Luis Blanco-Claraco

3.1.0 (2025-12-23)
------------------
* PointCloud2 to CGenericPointsMap: parse remaining fields of unsupported types as float
* Contributors: Jose Luis Blanco-Claraco

3.0.2 (2025-11-08)
------------------
* FIX: Wrong find_dependency() on mrpt-apps, while it should be now mrpt-maps for minimal dependencies
* Contributors: Jose Luis Blanco-Claraco

3.0.1 (2025-11-07)
------------------
* Fix package.xml so packages downstream install the required dependencies
* Finer grained dependencies on the part of mrpt that is really used
* Contributors: Jose Luis Blanco-Claraco

3.0.0 (2025-11-07)
------------------
* Release as independent repository. Moved out from the MRPT/mrpt repository.


2.14.15 (2024-10-12)
----------------------
