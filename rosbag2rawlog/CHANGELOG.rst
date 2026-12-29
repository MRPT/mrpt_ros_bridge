^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rosbag2rawlog
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

4.4.0 (2026-12-29)
------------------

4.3.1 (2026-12-23)
------------------
* package.xml: SPDX license string
* Contributors: Jan Vermaete

4.3.0 (2026-12-01)
------------------
* Convert RGB-D cameras into CObservation3DRangeScan sensors, and report dropped RGB-D frames (`#22 <https://github.com/MRPT/mrpt_ros_bridge/issues/22>`_)
* New `tf_topic` and `tf_static_topic` config keys (`#22 <https://github.com/MRPT/mrpt_ros_bridge/issues/22>`_)
* Contributors: Jose Luis Blanco-Claraco

4.2.0 (2026-11-23)
------------------
* Drop the unused cv_bridge dependency (and with it, OpenCV)
* Contributors: Jose Luis Blanco-Claraco

4.1.0 (2026-11-01)
------------------

4.0.1 (2026-10-23)
------------------

4.0.0 (2026-09-19)
------------------
* Port to MRPT 3.x API (CMake target names, package.xml, yaml map access) and fix image/stereo conversion bugs found along the way
* Contributors: Jose Luis Blanco-Claraco

3.5.3 (2026-04-24)
------------------

3.5.2 (2026-04-23)
------------------

3.5.1 (2026-04-06)
------------------

3.5.0 (2026-02-17)
------------------

3.4.0 (2026-02-14)
------------------
* Merge pull request `#3 <https://github.com/MRPT/mrpt_ros_bridge/issues/3>`_ from MRPT/feat/refactor-rosbag2
  Refactor to reuse common code in mola bridge and rosbag input
* rosbag2rawlog: Use Zstd for output rawlog
* "image_topic" as backwards compatible yaml entry
* Refactor to reuse common code in mola bridge and rosbag input
* Contributors: Jose Luis Blanco-Claraco

3.3.0 (2026-02-11)
------------------

3.2.0 (2026-02-06)
------------------

3.1.1 (2025-12-26)
------------------

3.1.0 (2025-12-23)
------------------

3.0.2 (2025-11-08)
------------------

3.0.1 (2025-11-07)
------------------
* Fix package.xml so packages downstream install the required dependencies
* Contributors: Jose Luis Blanco-Claraco

3.0.0 (2025-11-07)
------------------
* Release as independent repository. Moved out from the mrpt_navigation repository.


2.14.15 (2024-10-12)
----------------------
