// Copyright 2026, Abhishek Tyagi
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the {copyright_holder} nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <gtest/gtest.h>

#include <cmath>
#include <optional>

#include "ur_robot_driver/hardware_interface.hpp"

namespace
{
using ur_robot_driver::FtSensorSource;

class FtTransformHw : public ur_robot_driver::URPositionHardwareInterface
{
public:
  using URPositionHardwareInterface::parseFtSensorSource;
  using URPositionHardwareInterface::transformForceTorque;
};

constexpr double TOLERANCE = 1e-9;
constexpr bool CB3 = false;
constexpr bool E_SERIES = true;

// Axis angle rotations used as the rotation part of the poses
const double QUARTER_TURN = M_PI / 2.0;

void expectWrenchNear(const urcl::vector6d_t& expected, const urcl::vector6d_t& actual)
{
  for (size_t i = 0; i < 6; ++i) {
    EXPECT_NEAR(expected[i], actual[i], TOLERANCE) << "at index " << i;
  }
}
}  // namespace

TEST(FtSensorSource, parse_valid_values)
{
  EXPECT_EQ(FtTransformHw::parseFtSensorSource(""), FtSensorSource::INTERNAL);
  EXPECT_EQ(FtTransformHw::parseFtSensorSource("internal"), FtSensorSource::INTERNAL);
  EXPECT_EQ(FtTransformHw::parseFtSensorSource("external"), FtSensorSource::EXTERNAL);
}

TEST(FtSensorSource, parse_invalid_values)
{
  EXPECT_EQ(FtTransformHw::parseFtSensorSource("External"), std::nullopt);
  EXPECT_EQ(FtTransformHw::parseFtSensorSource("ati"), std::nullopt);
}

// CB3 only rotates the wrench into the tcp orientation, whatever the sensor source.
TEST(FtTransform, cb3_rotates_only)
{
  const urcl::vector6d_t ft = { 1.0, 0.0, 0.0, 0.0, 0.0, 0.5 };
  const urcl::vector6d_t tcp_offset = { 0.0, 0.0, 0.1, 0.0, 0.0, 0.0 };
  const urcl::vector6d_t tcp_pose = { 0.4, 0.2, 0.3, 0.0, 0.0, QUARTER_TURN };
  const urcl::vector6d_t expected = { 0.0, -1.0, 0.0, 0.0, 0.0, 0.5 };

  expectWrenchNear(expected,
                   FtTransformHw::transformForceTorque(ft, tcp_offset, tcp_pose, CB3, FtSensorSource::INTERNAL));
  expectWrenchNear(expected,
                   FtTransformHw::transformForceTorque(ft, tcp_offset, tcp_pose, CB3, FtSensorSource::EXTERNAL));
}

// Internal sensor: a force at the flange creates a torque at a tcp 0.1 m further along z.
TEST(FtTransform, e_series_internal_moves_wrench_from_flange_to_tcp)
{
  const urcl::vector6d_t ft = { 1.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
  const urcl::vector6d_t tcp_offset = { 0.0, 0.0, 0.1, 0.0, 0.0, 0.0 };
  const urcl::vector6d_t tcp_pose = { 0.4, 0.2, 0.3, 0.0, 0.0, 0.0 };
  const urcl::vector6d_t expected = { 1.0, 0.0, 0.0, 0.0, -0.1, 0.0 };

  expectWrenchNear(expected,
                   FtTransformHw::transformForceTorque(ft, tcp_offset, tcp_pose, E_SERIES, FtSensorSource::INTERNAL));
}

// Internal sensor with a rotated tcp offset: the flange is not rotated, the tcp is.
TEST(FtTransform, e_series_internal_with_rotated_tcp_offset)
{
  const urcl::vector6d_t ft = { 1.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
  const urcl::vector6d_t tcp_offset = { 0.0, 0.0, 0.1, 0.0, 0.0, QUARTER_TURN };
  const urcl::vector6d_t tcp_pose = { 0.4, 0.2, 0.3, 0.0, 0.0, QUARTER_TURN };
  const urcl::vector6d_t expected = { 0.0, -1.0, 0.0, -0.1, 0.0, 0.0 };

  expectWrenchNear(expected,
                   FtTransformHw::transformForceTorque(ft, tcp_offset, tcp_pose, E_SERIES, FtSensorSource::INTERNAL));
}

// External sensor: the wrench is already at the tcp, so the tcp offset must not add a torque.
TEST(FtTransform, e_series_external_ignores_tcp_offset)
{
  const urcl::vector6d_t ft = { 1.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
  const urcl::vector6d_t tcp_offset = { 0.0, 0.0, 0.1, 0.0, 0.0, 0.0 };
  const urcl::vector6d_t tcp_pose = { 0.4, 0.2, 0.3, 0.0, 0.0, 0.0 };
  const urcl::vector6d_t expected = { 1.0, 0.0, 0.0, 0.0, 0.0, 0.0 };

  expectWrenchNear(expected,
                   FtTransformHw::transformForceTorque(ft, tcp_offset, tcp_pose, E_SERIES, FtSensorSource::EXTERNAL));
}

// External sensor: the wrench is rotated from base orientation into tcp orientation.
TEST(FtTransform, e_series_external_rotates_into_tcp_orientation)
{
  const urcl::vector6d_t ft = { 1.0, 0.0, 0.0, 0.0, 0.0, 0.5 };
  const urcl::vector6d_t tcp_offset = { 0.0, 0.0, 0.1, 0.0, 0.0, QUARTER_TURN };
  const urcl::vector6d_t tcp_pose = { 0.4, 0.2, 0.3, 0.0, 0.0, QUARTER_TURN };
  const urcl::vector6d_t expected = { 0.0, -1.0, 0.0, 0.0, 0.0, 0.5 };

  expectWrenchNear(expected,
                   FtTransformHw::transformForceTorque(ft, tcp_offset, tcp_pose, E_SERIES, FtSensorSource::EXTERNAL));
}

// With a zero tcp offset the flange and the tcp coincide, so both sources must agree.
TEST(FtTransform, e_series_sources_agree_without_tcp_offset)
{
  const urcl::vector6d_t ft = { 1.0, 2.0, 3.0, 0.1, 0.2, 0.3 };
  const urcl::vector6d_t tcp_offset = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
  const urcl::vector6d_t tcp_pose = { 0.4, 0.2, 0.3, 0.3, -0.2, 0.5 };

  expectWrenchNear(FtTransformHw::transformForceTorque(ft, tcp_offset, tcp_pose, E_SERIES, FtSensorSource::INTERNAL),
                   FtTransformHw::transformForceTorque(ft, tcp_offset, tcp_pose, E_SERIES, FtSensorSource::EXTERNAL));
}

int main(int argc, char** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
