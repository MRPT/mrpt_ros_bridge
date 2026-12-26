/* +------------------------------------------------------------------------+
   |                     Mobile Robot Programming Toolkit (MRPT)            |
   |                          https://www.mrpt.org/                         |
   |                                                                        |
   | Copyright (c) 2005-2024, Individual contributors, see AUTHORS file     |
   | See: https://www.mrpt.org/Authors - All rights reserved.               |
   | Released under BSD License. See: https://www.mrpt.org/License          |
   +------------------------------------------------------------------------+ */

/*
 * test_pose_conversions.cpp
 *
 *  Created on: Mar 15, 2012
 *      Author: Pablo Iñigo Blasco
 */

#include <gtest/gtest.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/ros1bridge/point_cloud2.h>

#include <cstring>
#include <string>
#include <tuple>
#include <vector>

#if HAVE_PCL
#include <pcl/common/common_headers.h>
#include <pcl/conversions.h>
#include <pcl/point_cloud.h>

TEST(PointCloud2, basicTest)
{
  pcl::PointCloud<pcl::PointXYZ> point_cloud;

  point_cloud.height = 10;
  point_cloud.width = 10;
  point_cloud.is_dense = true;

  int num_points = point_cloud.height * point_cloud.width;
  point_cloud.points.resize(num_points);

  float i_f = 0;
  for (int i = 0; i < num_points; i++)
  {
    pcl::PointXYZ& point = point_cloud.points[i];
    point.x = i_f;
    point.y = -i_f;
    point.z = -2 * i_f;
    i_f += 1.0;
  }

  sensor_msgs::PointCloud2 point_cloud2_msg;
  pcl::toROSMsg(point_cloud, point_cloud2_msg);

  mrpt::maps::CSimplePointsMap mrpt_pc;

  mrpt::ros1bridge::fromROS(point_cloud2_msg, mrpt_pc);

  i_f = 0;
  for (int i = 0; i < num_points; i++)
  {
    float mrpt_x, mrpt_y, mrpt_z;
    mrpt_pc.getPoint(i, mrpt_x, mrpt_y, mrpt_z);
    EXPECT_FLOAT_EQ(mrpt_x, i_f);
    EXPECT_FLOAT_EQ(mrpt_y, -i_f);
    EXPECT_FLOAT_EQ(mrpt_z, -2 * i_f);

    i_f += 1.0;
  }
}
#endif  // HAVE_PCL

TEST(PointCloud2, toROS)
{
  mrpt::maps::CSimplePointsMap pc1;

  const size_t num_points = 1000;
  pc1.resize(num_points);

  float i_f = 0;
  for (size_t i = 0; i < num_points; i++)
  {
    pc1.setPoint(i, i_f, -i_f, -2 * i_f);
    i_f += 1.0;
  }

  sensor_msgs::PointCloud2 pc_msg;
  std_msgs::Header hdr;
  hdr.frame_id = "map";
  bool ok = mrpt::ros1bridge::toROS(pc1, hdr, pc_msg);
  ASSERT_(ok);

  EXPECT_EQ(pc_msg.header.frame_id, hdr.frame_id);

  //
  mrpt::maps::CSimplePointsMap pc2;
  bool ok2 = mrpt::ros1bridge::fromROS(pc_msg, pc2);
  ASSERT_(ok2);

  EXPECT_EQ(pc1.size(), pc2.size());
  for (size_t i = 0; i < pc1.size(); i++)
  {
    mrpt::math::TPoint3D pt1, pt2;
    pc1.getPoint(i, pt1);
    pc2.getPoint(i, pt2);
    EXPECT_TRUE(pt1 == pt2);
  }
}

TEST(PointCloud2, appendSeveralMessages)
{
  using mrpt::maps::CPointsMap;
  using sensor_msgs::PointField;

  constexpr size_t width = 20;
  sensor_msgs::PointCloud2 msg;
  msg.height = 1;
  msg.width = width;
  msg.point_step = 24;
  msg.row_step = msg.point_step * msg.width;
  msg.data.assign(msg.row_step, 0);

  const auto addField = [&msg](const std::string& name, uint32_t offset, uint8_t type)
  {
    PointField f;
    f.name = name;
    f.offset = offset;
    f.datatype = type;
    f.count = 1;
    msg.fields.push_back(f);
  };
  addField("x", 0, PointField::FLOAT32);
  addField("y", 4, PointField::FLOAT32);
  addField("z", 8, PointField::FLOAT32);
  addField("intensity", 12, PointField::FLOAT32);
  addField("time", 16, PointField::FLOAT32);
  addField("ring", 20, PointField::UINT16);

  mrpt::maps::CGenericPointsMap pc;
  constexpr size_t numMessages = 3;
  for (size_t k = 0; k < numMessages; k++)
  {
    for (size_t i = 0; i < width; i++)
    {
      const auto v = static_cast<float>(k * width + i);
      const float values[5] = {v, 0.5f, -v, 2.0f * v, 1e-4f * v};
      const auto ring = static_cast<uint16_t>(3 * (k * width + i));
      std::memcpy(&msg.data[i * msg.point_step], values, sizeof(values));
      std::memcpy(&msg.data[i * msg.point_step + 20], &ring, sizeof(ring));
    }
    ASSERT_TRUE(mrpt::ros1bridge::fromROS(msg, pc));
    ASSERT_EQ(pc.size(), (k + 1) * width);
  }

  for (size_t i = 0; i < pc.size(); i++)
  {
    const auto v = static_cast<float>(i);
    float x = 0;
    float y = 0;
    float z = 0;
    pc.getPointFast(i, x, y, z);
    EXPECT_EQ(x, v);
    EXPECT_EQ(y, 0.5f);
    EXPECT_EQ(z, -v);
    EXPECT_EQ(pc.getPointField_float(i, CPointsMap::POINT_FIELD_INTENSITY), 2.0f * v);
    EXPECT_EQ(pc.getPointField_float(i, CPointsMap::POINT_FIELD_TIMESTAMP), 1e-4f * v);
    EXPECT_EQ(pc.getPointField_uint16(i, CPointsMap::POINT_FIELD_RING_ID), 3 * i);
  }

  // A map that has a field with another type cannot be used:
  mrpt::maps::CGenericPointsMap other;
  other.registerField_float(CPointsMap::POINT_FIELD_RING_ID);
  EXPECT_FALSE(mrpt::ros1bridge::fromROS(msg, other));
  EXPECT_EQ(other.size(), 0U);
}

TEST(PointCloud2, intensityOfAnyType)
{
  using mrpt::maps::CPointsMap;
  using sensor_msgs::PointField;

  constexpr size_t width = 5;
  const auto valueOf = [](size_t i) { return static_cast<uint8_t>(200 + 10 * i); };

  for (const uint8_t type :
       {PointField::UINT8, PointField::UINT16, PointField::UINT32, PointField::FLOAT32,
        PointField::FLOAT64})
  {
    sensor_msgs::PointCloud2 msg;
    msg.height = 1;
    msg.width = width;
    msg.point_step = 20;
    msg.row_step = msg.point_step * msg.width;
    msg.data.assign(msg.row_step, 0xAA);
    for (const auto& [name, offset, fieldType] :
         std::vector<std::tuple<std::string, uint32_t, uint8_t>>{
             {        "x",  0, PointField::FLOAT32},
             {        "y",  4, PointField::FLOAT32},
             {        "z",  8, PointField::FLOAT32},
             {"intensity", 12,                type}
    })
    {
      PointField f;
      f.name = name;
      f.offset = offset;
      f.datatype = fieldType;
      f.count = 1;
      msg.fields.push_back(f);
    }
    for (size_t i = 0; i < width; i++)
    {
      unsigned char* p = &msg.data[i * msg.point_step];
      const float xyz[3] = {static_cast<float>(i), 1.0f, 2.0f};
      std::memcpy(p, xyz, sizeof(xyz));
      const auto put = [&](auto v) { std::memcpy(p + 12, &v, sizeof(v)); };
      switch (type)
      {
        case PointField::UINT8:
          put(valueOf(i));
          break;
        case PointField::UINT16:
          put(static_cast<uint16_t>(valueOf(i)));
          break;
        case PointField::UINT32:
          put(static_cast<uint32_t>(valueOf(i)));
          break;
        case PointField::FLOAT32:
          put(static_cast<float>(valueOf(i)));
          break;
        default:
          put(static_cast<double>(valueOf(i)));
          break;
      }
    }

    mrpt::maps::CGenericPointsMap pc;
    ASSERT_TRUE(mrpt::ros1bridge::fromROS(msg, pc));
    ASSERT_EQ(pc.size(), width);
    for (size_t i = 0; i < width; i++)
    {
      EXPECT_EQ(
          pc.getPointField_float(i, CPointsMap::POINT_FIELD_INTENSITY),
          static_cast<float>(valueOf(i)))
          << "type=" << static_cast<int>(type);
    }
  }
}
