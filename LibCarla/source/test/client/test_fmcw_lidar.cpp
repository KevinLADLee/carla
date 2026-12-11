// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "test.h"

#include <carla/sensor/Deserializer.h>
#include <carla/sensor/SensorRegistry.h>
#include <carla/sensor/data/FMCWLidarMeasurement.h>

TEST(FMCWLidar, stream_round_trip_preserves_invalid_slots_and_signed_velocity) {
  namespace cs = carla::sensor;
  cs::data::FMCWLidarData scan;
  scan.Reset(2u, 1u, 2u);
  auto &points = scan.GetDetections();
  points[0].point_idx = 17u;
  points[1] = {1.5f, -2.f, 31.f, .75f, -10.f, .8f, 70001u, 14u, 18u, 0u, 1u, 0u};

  auto body = cs::s11n::FMCWLidarSerializer::Serialize(0, scan, {});
  ASSERT_EQ(body.size(), 20u + 2u * 39u);
  auto header = cs::s11n::SensorHeaderSerializer::Serialize(
      cs::SensorRegistry::get<AFMCWLidar *>::index, 7u, 12.5, {});
  std::array<boost::asio::const_buffer, 2> parts = {header.buffer(), body.buffer()};
  auto measurement = std::dynamic_pointer_cast<cs::data::FMCWLidarMeasurement>(
      cs::Deserializer::Deserialize(carla::Buffer(parts)));

  ASSERT_NE(measurement, nullptr);
  EXPECT_EQ(measurement->GetFrame(), 7u);
  EXPECT_EQ(measurement->GetChannelCount(), 2u);
  EXPECT_EQ(measurement->GetBeamCount(), 1u);
  EXPECT_EQ(measurement->GetPointsPerChannel(), 1u);
  EXPECT_EQ(measurement->GetPointsPerBeam(), 2u);
  ASSERT_EQ(measurement->size(), 2u);
  EXPECT_EQ(measurement->at(0).valid, 0u);
  EXPECT_EQ(static_cast<uint32_t>(measurement->at(0).point_idx), 17u);
  const auto hit = measurement->at(1);
  EXPECT_EQ(hit.valid, 1u);
  EXPECT_FLOAT_EQ(hit.velocity, -10.f);
  EXPECT_EQ(static_cast<uint32_t>(hit.object_idx), 70001u);
  EXPECT_EQ(static_cast<uint32_t>(hit.point_idx), 18u);
}
