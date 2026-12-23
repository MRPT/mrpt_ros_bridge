/* +------------------------------------------------------------------------+
   |                     Mobile Robot Programming Toolkit (MRPT)            |
   |                          https://www.mrpt.org/                         |
   |                                                                        |
   | Copyright (c) 2005-2024, Individual contributors, see AUTHORS file     |
   | See: https://www.mrpt.org/Authors - All rights reserved.               |
   | Released under BSD License. See: https://www.mrpt.org/License          |
   +------------------------------------------------------------------------+ */

/*
 * test_time.cpp
 *
 *  Created on: July 15, 2014
 *      Author: Markus Bader
 */

#include <gtest/gtest.h>
#include <mrpt/ros1bridge/time.h>

TEST(Time, basicTest)
{
  const auto org_time = mrpt::Clock::now();

  ros::Time ros_tim = mrpt::ros1bridge::toROS(org_time);
  mrpt::system::TTimeStamp mrpt_tim = mrpt::ros1bridge::fromROS(ros_tim);

  EXPECT_NEAR(mrpt::system::timeDifference(org_time, mrpt_tim), .0, 1e-6);
}

TEST(Time, exactConversion)
{
  // Stamps one clock tick (100 ns) apart keep their value and their order:
  mrpt::system::TTimeStamp last;
  for (uint32_t nsec = 999990000; nsec < 1000000000; nsec += 100)
  {
    const ros::Time ros_tim(1700000000, nsec);
    const auto tim = mrpt::ros1bridge::fromROS(ros_tim);

    if (nsec != 999990000)
    {
      EXPECT_EQ((tim - last).count(), 1);
    }
    last = tim;

    EXPECT_EQ(mrpt::ros1bridge::toROS(tim), ros_tim);
  }
}
