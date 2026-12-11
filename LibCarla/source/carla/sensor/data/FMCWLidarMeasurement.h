// Copyright Aeva 2024
// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include "carla/sensor/data/Array.h"
#include "carla/sensor/data/FMCWLidarData.h"

#include <cstring>

namespace carla {
namespace sensor {
namespace data {

  class FMCWLidarMeasurement : public Array<FMCWLidarDetection> {
  public:
    float GetHorizontalAngle() const { return _header.horizontal_angle; }
    uint32_t GetChannelCount() const { return _header.channels; }
    uint32_t GetBeamCount() const { return _header.beams; }
    uint32_t GetPointsPerChannel() const { return _header.points_per_channel; }
    uint32_t GetPointsPerBeam() const { return _header.points_per_beam; }

  private:
    explicit FMCWLidarMeasurement(RawData &&data)
      : Array<FMCWLidarDetection>(sizeof(FMCWLidarHeader), std::move(data)) {
      std::memcpy(&_header, GetRawData().begin(), sizeof(_header));
    }

    FMCWLidarHeader _header;
    friend class s11n::FMCWLidarSerializer;
  };

} // namespace data
} // namespace sensor
} // namespace carla
