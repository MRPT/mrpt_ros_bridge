^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rawlog2rosbag
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

4.4.0 (2026-12-29)
------------------

4.3.1 (2026-12-23)
------------------
* package.xml: SPDX license string
* Contributors: Jan Vermaete

4.3.0 (2026-12-01)
------------------
* Write RGB-D observations (CObservation3DRangeScan with depth): depth and intensity images, their camera_info and optical frames in /tf_static, so the bag can be converted back with rosbag2rawlog (`#23 <https://github.com/MRPT/mrpt_ros_bridge/issues/23>`_)
* camera_info is written before its image, and camera sizes that do not match the image are fixed with a warning (`#23 <https://github.com/MRPT/mrpt_ros_bridge/issues/23>`_)
* Contributors: Jose Luis Blanco-Claraco

4.2.0 (2026-11-23)
------------------
* New CLI tool: rawlog2rosbag, to convert MRPT rawlog datasets into ROS 2 bags (mcap or sqlite3), with sensor poses as /tf_static and optional TUM ground truth trajectory
* Contributors: Jose Luis Blanco-Claraco

