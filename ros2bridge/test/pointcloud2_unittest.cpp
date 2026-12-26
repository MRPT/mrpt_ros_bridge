/* +------------------------------------------------------------------------+
   |                     Mobile Robot Programming Toolkit (MRPT)            |
   |                          https://www.mrpt.org/                         |
   |                                                                        |
   | Copyright (c) 2005-2026, Individual contributors, see AUTHORS file     |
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
#include <mrpt/ros2bridge/point_cloud2.h>

#include <cstring>
#include <string>
#include <utility>
#include <vector>

#if HAVE_PCL_CONVERSIONS
#include <pcl/common/common_headers.h>
#include <pcl/conversions.h>
#include <pcl/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>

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

  // pcl_conversions:
  sensor_msgs::msg::PointCloud2 point_cloud2_msg;
  toROSMsg(point_cloud, point_cloud2_msg);

  mrpt::maps::CSimplePointsMap mrpt_pc;
  mrpt::ros2bridge::fromROS(point_cloud2_msg, mrpt_pc);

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

  sensor_msgs::msg::PointCloud2 pc_msg;
  std_msgs::msg::Header hdr;
  hdr.frame_id = "map";
  bool ok = mrpt::ros2bridge::toROS(pc1, hdr, pc_msg);
  ASSERT_(ok);

  EXPECT_EQ(pc_msg.header.frame_id, hdr.frame_id);

  //
  mrpt::maps::CSimplePointsMap pc2;
  bool ok2 = mrpt::ros2bridge::fromROS(pc_msg, pc2);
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

namespace
{
/** A cloud of 3 points with absolute per-point timestamps (float64 epoch
 *  seconds), 0.05 s apart, as some LiDAR drivers publish them. */
sensor_msgs::msg::PointCloud2 cloud_with_absolute_stamps(double firstStamp, double headerStamp)
{
  sensor_msgs::msg::PointCloud2 msg;
  msg.header.stamp.sec = static_cast<int32_t>(headerStamp);
  msg.header.stamp.nanosec =
      static_cast<uint32_t>((headerStamp - static_cast<double>(msg.header.stamp.sec)) * 1e9);
  msg.height = 1;
  msg.width = 3;
  const std::vector<std::pair<std::string, uint8_t>> fields = {
      {        "x", sensor_msgs::msg::PointField::FLOAT32},
      {        "y", sensor_msgs::msg::PointField::FLOAT32},
      {        "z", sensor_msgs::msg::PointField::FLOAT32},
      {"timestamp", sensor_msgs::msg::PointField::FLOAT64}
  };
  uint32_t offset = 0;
  for (const auto& [name, type] : fields)
  {
    sensor_msgs::msg::PointField f;
    f.name = name;
    f.offset = offset;
    f.datatype = type;
    f.count = 1;
    msg.fields.push_back(f);
    offset += (type == sensor_msgs::msg::PointField::FLOAT64) ? 8 : 4;
  }
  msg.point_step = offset;
  msg.row_step = msg.point_step * msg.width;
  msg.is_bigendian = false;
  msg.is_dense = true;
  msg.data.resize(msg.row_step);
  for (uint32_t i = 0; i < msg.width; i++)
  {
    const float xyz[3] = {1.0F * static_cast<float>(i), 2.0F, 3.0F};
    const double t = firstStamp + 0.05 * i;
    std::memcpy(&msg.data[i * msg.point_step], xyz, sizeof(xyz));
    std::memcpy(&msg.data[i * msg.point_step + 12], &t, sizeof(t));
  }
  return msg;
}

std::vector<float> relative_stamps(const sensor_msgs::msg::PointCloud2& msg)
{
  mrpt::maps::CGenericPointsMap pc;
  EXPECT_TRUE(mrpt::ros2bridge::fromROS(msg, pc));
  const auto* ts = pc.getPointsBufferRef_float_field(mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP);
  EXPECT_TRUE(ts != nullptr);
  return ts ? std::vector<float>(ts->begin(), ts->end()) : std::vector<float>();
}
}  // namespace

TEST(PointCloud2, absoluteTimestampsRelativeToTheMessageStamp)
{
  const double t0 = 1793273859.25;

  // Stamped with the last point (end of the sweep): t=0 is the last point.
  const auto last = relative_stamps(cloud_with_absolute_stamps(t0, t0 + 0.1));
  ASSERT_EQ(last.size(), 3U);
  EXPECT_NEAR(last[0], -0.10, 1e-4);
  EXPECT_NEAR(last[1], -0.05, 1e-4);
  EXPECT_NEAR(last[2], 0.0, 1e-4);

  // Stamped with the first point: t=0 is the first point.
  const auto first = relative_stamps(cloud_with_absolute_stamps(t0, t0));
  ASSERT_EQ(first.size(), 3U);
  EXPECT_NEAR(first[0], 0.0, 1e-4);
  EXPECT_NEAR(first[2], 0.10, 1e-4);

  // A message stamp from another clock, far from the points: the first point.
  const auto other = relative_stamps(cloud_with_absolute_stamps(t0, t0 - 3600.0));
  ASSERT_EQ(other.size(), 3U);
  EXPECT_NEAR(other[0], 0.0, 1e-4);
  EXPECT_NEAR(other[2], 0.10, 1e-4);

  // A negative message stamp, valid in builtin_interfaces/Time: the first point.
  const auto negative = relative_stamps(cloud_with_absolute_stamps(t0, -1.0));
  ASSERT_EQ(negative.size(), 3U);
  EXPECT_NEAR(negative[0], 0.0, 1e-4);
  EXPECT_NEAR(negative[2], 0.10, 1e-4);
}

namespace
{
template <typename T>
void put(std::vector<uint8_t>& data, std::size_t offset, T value)
{
  std::memcpy(&data[offset], &value, sizeof(T));
}

/** An organized cloud with a field of each type, and unused bytes between points and rows.
 *  The data is left for the caller to fill in. */
sensor_msgs::msg::PointCloud2 cloud_with_all_field_types(uint32_t height, uint32_t width)
{
  using sensor_msgs::msg::PointField;

  sensor_msgs::msg::PointCloud2 msg;
  msg.height = height;
  msg.width = width;
  msg.point_step = 48;
  msg.row_step = msg.point_step * msg.width + 16;
  msg.data.assign(msg.row_step * msg.height, 0xff);

  const auto addField = [&](const std::string& name, uint32_t offset, uint8_t type)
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
  addField("ring", 16, PointField::UINT16);
  addField("tag", 18, PointField::UINT8);
  addField("azimuth", 20, PointField::FLOAT64);  // not aligned
  addField("time", 28, PointField::FLOAT32);
  addField("line", 32, PointField::UINT8);
  addField("column", 34, PointField::UINT16);
  addField("elevation", 36, PointField::FLOAT32);
  return msg;
}
}  // namespace

TEST(PointCloud2, allFieldTypes)
{
  for (const auto& [height, width] : std::vector<std::pair<uint32_t, uint32_t>>{
           { 2,   3},
           {16, 100},
           { 1,   1},
           { 1,   0},
           { 4,   5}
  })
  {
    auto msg = cloud_with_all_field_types(height, width);

    const auto value = [](std::size_t i, int field)
    { return static_cast<float>(i) + 0.125f * static_cast<float>(field); };

    for (std::size_t row = 0; row < height; row++)
    {
      for (std::size_t col = 0; col < width; col++)
      {
        const std::size_t i = row * width + col;
        const std::size_t o = row * msg.row_step + col * msg.point_step;
        put(msg.data, o + 0, value(i, 0));
        put(msg.data, o + 4, value(i, 1));
        put(msg.data, o + 8, value(i, 2));
        put(msg.data, o + 12, value(i, 3));
        put(msg.data, o + 16, static_cast<uint16_t>(i * 7));
        put(msg.data, o + 18, static_cast<uint8_t>(i * 3));
        put(msg.data, o + 20, 1e6 + 1e-6 * static_cast<double>(i));
        put(msg.data, o + 28, 1e-4f * static_cast<float>(i));
        put(msg.data, o + 32, static_cast<uint8_t>(i * 5));
        put(msg.data, o + 34, static_cast<uint16_t>(i * 11));
        put(msg.data, o + 36, value(i, 4));
      }
    }

    mrpt::maps::CGenericPointsMap pc;
    ASSERT_TRUE(mrpt::ros2bridge::fromROS(msg, pc));
    ASSERT_EQ(pc.size(), static_cast<std::size_t>(height) * width);

    for (std::size_t i = 0; i < pc.size(); i++)
    {
      float x = 0;
      float y = 0;
      float z = 0;
      pc.getPointFast(i, x, y, z);
      EXPECT_EQ(x, value(i, 0));
      EXPECT_EQ(y, value(i, 1));
      EXPECT_EQ(z, value(i, 2));
      EXPECT_EQ(pc.getPointField_float(i, "intensity"), value(i, 3));
      EXPECT_EQ(pc.getPointField_float(i, "elevation"), value(i, 4));
      EXPECT_EQ(pc.getPointField_float(i, "t"), 1e-4f * static_cast<float>(i));
      EXPECT_EQ(pc.getPointField_uint16(i, "ring"), static_cast<uint16_t>(i * 7));
      EXPECT_EQ(pc.getPointField_uint16(i, "column"), static_cast<uint16_t>(i * 11));
      EXPECT_EQ(pc.getPointField_uint8(i, "tag"), static_cast<uint8_t>(i * 3));
      EXPECT_EQ(pc.getPointField_uint8(i, "line"), static_cast<uint8_t>(i * 5));
      EXPECT_EQ(pc.getPointField_double(i, "azimuth"), 1e6 + 1e-6 * static_cast<double>(i));
    }
  }
}

TEST(PointCloud2, appendSeveralMessages)
{
  using sensor_msgs::msg::PointField;

  constexpr uint32_t width = 20;
  auto msg = cloud_with_all_field_types(1, width);

  // Each message has other values, so points of different messages cannot be taken for each other:
  const auto fillIn = [&msg](std::size_t firstValue)
  {
    for (std::size_t i = 0; i < width; i++)
    {
      const std::size_t o = i * msg.point_step;
      const std::size_t v = firstValue + i;
      put(msg.data, o + 0, static_cast<float>(v));
      put(msg.data, o + 4, 0.5f);
      put(msg.data, o + 8, -static_cast<float>(v));
      put(msg.data, o + 12, 2.0f * static_cast<float>(v));
      put(msg.data, o + 16, static_cast<uint16_t>(3 * v));
      put(msg.data, o + 18, static_cast<uint8_t>(v));
      put(msg.data, o + 20, 0.1 * static_cast<double>(v));
      put(msg.data, o + 28, 1e-4f * static_cast<float>(v));
      put(msg.data, o + 32, static_cast<uint8_t>(v + 1));
      put(msg.data, o + 34, static_cast<uint16_t>(v + 2));
      put(msg.data, o + 36, 0.25f * static_cast<float>(v));
    }
  };

  // The map may have points before the first message, without these fields:
  mrpt::maps::CGenericPointsMap pc;
  pc.registerField_float("curvature");
  pc.insertPoint(-1.0f, -2.0f, -3.0f);
  pc.insertPointField_float("curvature", 5.0f);

  constexpr std::size_t numMessages = 3;
  for (std::size_t k = 0; k < numMessages; k++)
  {
    fillIn(1 + k * width);
    ASSERT_TRUE(mrpt::ros2bridge::fromROS(msg, pc));
    ASSERT_EQ(pc.size(), 1 + (k + 1) * width);
  }

  for (std::size_t i = 0; i < pc.size(); i++)
  {
    // Zeros in the fields that the point did not have:
    const std::size_t v = i;
    float x = 0;
    float y = 0;
    float z = 0;
    pc.getPointFast(i, x, y, z);
    EXPECT_EQ(x, i == 0 ? -1.0f : static_cast<float>(v));
    EXPECT_EQ(y, i == 0 ? -2.0f : 0.5f);
    EXPECT_EQ(z, i == 0 ? -3.0f : -static_cast<float>(v));
    EXPECT_EQ(pc.getPointField_float(i, "curvature"), i == 0 ? 5.0f : 0.0f);
    EXPECT_EQ(pc.getPointField_float(i, "intensity"), 2.0f * static_cast<float>(v));
    EXPECT_EQ(pc.getPointField_float(i, "elevation"), 0.25f * static_cast<float>(v));
    EXPECT_EQ(pc.getPointField_float(i, "t"), 1e-4f * static_cast<float>(v));
    EXPECT_EQ(pc.getPointField_double(i, "azimuth"), 0.1 * static_cast<double>(v));
    EXPECT_EQ(pc.getPointField_uint16(i, "ring"), static_cast<uint16_t>(3 * v));
    EXPECT_EQ(pc.getPointField_uint16(i, "column"), static_cast<uint16_t>(i == 0 ? 0 : v + 2));
    EXPECT_EQ(pc.getPointField_uint8(i, "tag"), static_cast<uint8_t>(v));
    EXPECT_EQ(pc.getPointField_uint8(i, "line"), static_cast<uint8_t>(i == 0 ? 0 : v + 1));
  }

  // A message in which a field has another type cannot be appended, and the map does not change:
  auto otherType = msg;
  for (auto& f : otherType.fields)
  {
    if (f.name == "ring")
    {
      f.datatype = PointField::UINT8;
    }
    if (f.name == "tag")
    {
      f.name = "new_field";
    }
  }
  const auto ringsBefore = *pc.getPointsBufferRef_uint16_field("ring");
  const auto xsBefore = pc.getPointsBufferRef_x();
  EXPECT_FALSE(mrpt::ros2bridge::fromROS(otherType, pc));
  EXPECT_EQ(*pc.getPointsBufferRef_uint16_field("ring"), ringsBefore);
  EXPECT_EQ(pc.getPointsBufferRef_x(), xsBefore);
  EXPECT_FALSE(pc.hasPointField("new_field"));

  // Nor one with two fields with the same name and different types:
  auto repeatedName = msg;
  for (auto& f : repeatedName.fields)
  {
    if (f.name == "ring" || f.name == "elevation")
    {
      f.name = "extra";
    }
  }
  EXPECT_FALSE(mrpt::ros2bridge::fromROS(repeatedName, pc));
  EXPECT_EQ(pc.getPointsBufferRef_x(), xsBefore);
  EXPECT_FALSE(pc.hasPointField("extra"));
}

TEST(PointCloud2, toROSWithAllFieldTypes)
{
  using sensor_msgs::msg::PointField;

  // Values that neither a float nor a signed 32-bit integer can represent:
  const auto idOf = [](std::size_t i) { return 4294967295U - static_cast<uint32_t>(i); };

  constexpr std::size_t numPoints = 7;
  mrpt::maps::CGenericPointsMap pc;
  pc.registerField_float("intensity");
  pc.registerField_uint16("ring");
  pc.registerField_uint8("tag");
  pc.registerField_double("azimuth");
  pc.registerField_uint32("id");
  pc.registerField_uint32("label");
  for (std::size_t i = 0; i < numPoints; i++)
  {
    pc.insertPointFast(static_cast<float>(i), 1.0f, 2.0f);
    pc.insertPointField_float("intensity", 0.5f * static_cast<float>(i));
    pc.insertPointField_uint16("ring", static_cast<uint16_t>(65535 - i));
    pc.insertPointField_uint8("tag", static_cast<uint8_t>(255 - i));
    pc.insertPointField_double("azimuth", 1e6 + 1e-6 * static_cast<double>(i));
    pc.insertPointField_uint32("id", idOf(i));
    pc.insertPointField_uint32("label", static_cast<uint32_t>(i));
  }

  sensor_msgs::msg::PointCloud2 msg;
  ASSERT_TRUE(mrpt::ros2bridge::toROS(pc, std_msgs::msg::Header(), msg));
  ASSERT_EQ(msg.width, numPoints);
  ASSERT_EQ(msg.data.size(), numPoints * msg.point_step);

  const std::vector<std::pair<std::string, uint8_t>> expectedFields = {
      {        "x", PointField::FLOAT32},
      {        "y", PointField::FLOAT32},
      {        "z", PointField::FLOAT32},
      {"intensity", PointField::FLOAT32},
      {     "ring",  PointField::UINT16},
      {      "tag",   PointField::UINT8},
      {  "azimuth", PointField::FLOAT64},
      {       "id",  PointField::UINT32},
      {    "label",  PointField::UINT32}
  };
  ASSERT_EQ(msg.fields.size(), expectedFields.size());
  for (std::size_t k = 0; k < expectedFields.size(); k++)
  {
    EXPECT_EQ(msg.fields[k].name, expectedFields[k].first);
    EXPECT_EQ(msg.fields[k].datatype, expectedFields[k].second);
  }

  for (std::size_t i = 0; i < numPoints; i++)
  {
    uint32_t id = 0;
    uint32_t label = 0;
    std::memcpy(&id, &msg.data[i * msg.point_step + msg.fields[7].offset], sizeof(id));
    std::memcpy(&label, &msg.data[i * msg.point_step + msg.fields[8].offset], sizeof(label));
    EXPECT_EQ(id, idOf(i));
    EXPECT_EQ(label, i);
  }

  // Back into a map that has one of the uint32 fields. The other one is converted into float:
  mrpt::maps::CGenericPointsMap pc2;
  pc2.registerField_uint32("id");
  pc2.insertPointFast(-1.0f, -1.0f, -1.0f);
  pc2.insertPointField_uint32("id", 123);
  ASSERT_TRUE(mrpt::ros2bridge::fromROS(msg, pc2));
  ASSERT_EQ(pc2.size(), 1 + numPoints);
  EXPECT_EQ(pc2.getPointField_uint32(0, "id"), 123U);
  for (std::size_t i = 0; i < numPoints; i++)
  {
    EXPECT_EQ(pc2.getPointField_uint32(1 + i, "id"), idOf(i));
    EXPECT_EQ(pc2.getPointField_float(1 + i, "label"), static_cast<float>(i));
    EXPECT_EQ(pc2.getPointField_float(1 + i, "intensity"), 0.5f * static_cast<float>(i));
    EXPECT_EQ(pc2.getPointField_uint16(1 + i, "ring"), static_cast<uint16_t>(65535 - i));
    EXPECT_EQ(pc2.getPointField_uint8(1 + i, "tag"), static_cast<uint8_t>(255 - i));
    EXPECT_EQ(pc2.getPointField_double(1 + i, "azimuth"), 1e6 + 1e-6 * static_cast<double>(i));
  }
}

TEST(PointCloud2, uint32TimeStampsIntoUint32Field)
{
  mrpt::maps::CGenericPointsMap pc;
  pc.registerField_uint32("t");
  pc.registerField_uint32("time");
  pc.insertPointFast(1.0f, 2.0f, 3.0f);
  pc.insertPointField_uint32("t", 4000000001U);
  pc.insertPointField_uint32("time", 4000000003U);

  sensor_msgs::msg::PointCloud2 msg;
  ASSERT_TRUE(mrpt::ros2bridge::toROS(pc, std_msgs::msg::Header(), msg));

  // The map already has both fields as uint32, so they are copied without any conversion:
  ASSERT_TRUE(mrpt::ros2bridge::fromROS(msg, pc));
  ASSERT_EQ(pc.size(), 2U);
  EXPECT_EQ(pc.getPointField_uint32(1, "t"), 4000000001U);
  EXPECT_EQ(pc.getPointField_uint32(1, "time"), 4000000003U);
  EXPECT_EQ(pc.getPointsBufferRef_float_field("t"), nullptr);
}

TEST(PointCloud2, packedColorIsTheOnlyRgbField)
{
  mrpt::maps::CGenericPointsMap pc;
  pc.registerField_uint8("color_r");
  pc.registerField_uint8("color_g");
  pc.registerField_uint8("color_b");
  pc.registerField_uint32("rgb");
  pc.insertPointFast(1.0f, 2.0f, 3.0f);
  pc.insertPointField_uint8("color_r", 1);
  pc.insertPointField_uint8("color_g", 2);
  pc.insertPointField_uint8("color_b", 3);
  pc.insertPointField_uint32("rgb", 99);

  sensor_msgs::msg::PointCloud2 msg;
  ASSERT_TRUE(mrpt::ros2bridge::toROS(pc, std_msgs::msg::Header(), msg));
  ASSERT_EQ(msg.fields.size(), 4U);
  EXPECT_EQ(msg.fields[3].name, "rgb");
  uint32_t rgb = 0;
  std::memcpy(&rgb, &msg.data[msg.fields[3].offset], sizeof(rgb));
  EXPECT_EQ(rgb, 0x010203U);
}
