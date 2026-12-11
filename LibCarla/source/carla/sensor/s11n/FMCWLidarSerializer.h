// Copyright Aeva 2024
// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include "carla/Buffer.h"
#include "carla/Memory.h"
#include "carla/sensor/data/FMCWLidarData.h"

#include <array>

namespace carla {
namespace sensor {

  class RawData;
  class SensorData;

namespace s11n {

  class FMCWLidarSerializer {
  public:
    template <typename Sensor>
    static Buffer Serialize(const Sensor &, const data::FMCWLidarData &measurement, Buffer &&output) {
      std::array<boost::asio::const_buffer, 2u> parts = {
          boost::asio::buffer(&measurement._header, sizeof(measurement._header)),
          boost::asio::buffer(measurement._detections)};
      output.copy_from(parts);
      return std::move(output);
    }

    static SharedPtr<SensorData> Deserialize(RawData &&data);
  };

} // namespace s11n
} // namespace sensor
} // namespace carla
