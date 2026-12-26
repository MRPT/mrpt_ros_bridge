/* +------------------------------------------------------------------------+
   |                     Mobile Robot Programming Toolkit (MRPT)            |
   |                          https://www.mrpt.org/                         |
   |                                                                        |
   | Copyright (c) 2005-2026, Individual contributors, see AUTHORS file     |
   | See: https://www.mrpt.org/Authors - All rights reserved.               |
   | Released under BSD License. See: https://www.mrpt.org/License          |
   +------------------------------------------------------------------------+ */

#pragma once

#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/obs/CObservationRotatingScan.h>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <set>
#include <string>

namespace mrpt::ros2bridge
{
/** \addtogroup mrpt_ros2bridge_grp
 * @{ */

/** @name sensor_msgs::msg::PointCloud2: ROS <-> MRPT
 *  @{ */

/** Convert sensor_msgs/PointCloud2 -> mrpt::maps::CSimplePointsMap
 *  Only (x,y,z) data is converted.
 * Requires point cloud fields: x,y,z.
 * \return true on successful conversion, false on any error.
 * \sa toROS
 */
bool fromROS(const sensor_msgs::msg::PointCloud2& msg, mrpt::maps::CSimplePointsMap& obj);

/** Convert sensor_msgs/PointCloud2 to mrpt::maps::CGenericPointsMap.
 *
 * Conventions for ROS2 input PointCloud2 message fields:
 *  - Mandatory: x,y,z (float32)
 *  - Optional: timestamp/time/t (float32 or float64 [seconds], or uint32/uint64 [nanoseconds])
 *    Absolute timestamps (epoch seconds) become relative to the message header stamp, so t=0
 *    is the observation timestamp whichever point the driver stamps the message with; with a
 *    header stamp more than 1 s away from the points (another clock), relative to the first
 *    point instead.
 *  - Other fields: float32, float64, uint8 and uint16 keep their type. uint32 is converted to
 *    float32.
 *  - If the map already has a uint32 field with the name of a uint32 field of the message, its
 *    values are copied as they are. This includes the names of the time stamps, so no "t" field in
 *    seconds is created from them.
 *
 * @param msg Input ROS2 PointCloud2 message
 * @param obj Output MRPT CGenericPointsMap object. Note that its contents will NOT be cleared
 *            intentionally, so this function could be used to append data from multiple messages.
 *            In that case, all messages must have the same fields. The points of each message have
 *            their time stamps relative to the stamp of that message.
 *
 * \return true on successful conversion, false on any error, for example if the map already has a
 *         field of the message with another type, or if the message has two fields with the same
 *         name and different types. The map does not change in that case.
 */
bool fromROS(const sensor_msgs::msg::PointCloud2& msg, mrpt::maps::CGenericPointsMap& obj);

/** Convert sensor_msgs/PointCloud2 -> mrpt::obs::CObservationRotatingScan.
 * Requires point cloud fields: x,y,z,ring[,intensity][,time]
 *
 * If num_azimuth_divisions=0, it will be taken from the point cloud "width"
 * field.
 *
 * Points are supposed to be given in the sensor frame of reference.
 *
 */
bool fromROS(
    const sensor_msgs::msg::PointCloud2& m,
    mrpt::obs::CObservationRotatingScan& o,
    const mrpt::poses::CPose3D& sensorPoseOnRobot,
    unsigned int num_azimuth_divisions = 0,
    float max_intensity = 1000.0f);

/** Extract a list of fields found in the point cloud.
 * Typically: {"x","y","z","intensity"}
 */
std::set<std::string> extractFields(const sensor_msgs::msg::PointCloud2& msg);

/** Convert mrpt::slam::CSimplePointsMap -> sensor_msgs/PointCloud2
 *  The user must supply the "msg_header" field to be copied into the output
 * message object, since that part does not appear in MRPT classes.
 *
 * Generated sensor_msgs::PointCloud2::channels: `x`, `y`, `z`.
 *
 * \return true on successful conversion, false on any error.
 * \sa fromROS
 */
bool toROS(
    const mrpt::maps::CSimplePointsMap& obj,
    const std_msgs::msg::Header& msg_header,
    sensor_msgs::msg::PointCloud2& msg);

/** Convert mrpt::maps::CGenericPointsMap with arbitrary per-point-fields to sensor_msgs/PointCloud2
 *
 * The color channels, if any, become one packed "rgb" field. In that case, another field of the map
 * named "rgb" is not exported.
 *
 * \return true on successful conversion, false on any error.
 */
bool toROS(
    const mrpt::maps::CGenericPointsMap& obj,
    const std_msgs::msg::Header& msg_header,
    sensor_msgs::msg::PointCloud2& msg);

/** @} */
/** @} */

}  // namespace mrpt::ros2bridge
