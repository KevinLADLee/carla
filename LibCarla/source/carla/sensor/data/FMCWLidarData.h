// Copyright Aeva 2024
// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include "carla/Debug.h"

#include <cstdint>
#include <limits>
#include <ostream>
#include <vector>

namespace carla {
namespace sensor {
namespace s11n {
  class FMCWLidarSerializer;
}
namespace data {

  // The packed Aeva point layout is also the NumPy raw_data ABI.
#pragma pack(push, 1)
  struct FMCWLidarDetection {
    float azimuth{};       // degrees
    float elevation{};     // degrees
    float range{};         // meters
    float intensity{};
    float velocity{};      // m/s, positive away from the sensor
    float cos_inc_angle{};
    uint32_t object_idx{};
    uint32_t object_tag{};
    uint32_t point_idx{};  // index within this beam
    uint8_t beam_idx{};
    uint8_t valid{};
    uint8_t dynamic{};

    static void WritePlyHeaderInfo(std::ostream &out) {
      out << "property float32 Az\nproperty float32 El\nproperty float32 R\n"
          << "property float32 I\nproperty float32 V\nproperty float32 CosAngle\n"
          << "property uint32 ObjIdx\nproperty uint32 ObjTag\nproperty uint32 PointIdx\n"
          << "property uchar BeamIdx\nproperty uchar Valid\nproperty uchar Dynamic";
    }

    void WriteDetection(std::ostream &out) const {
      out << azimuth << ' ' << elevation << ' ' << range << ' ' << intensity << ' '
          << velocity << ' ' << cos_inc_angle << ' ' << object_idx << ' ' << object_tag
          << ' ' << point_idx << ' ' << +beam_idx << ' ' << +valid << ' ' << +dynamic;
    }
  };
#pragma pack(pop)
  static_assert(sizeof(FMCWLidarDetection) == 39u, "Invalid FMCW LiDAR point size");

  struct FMCWLidarHeader {
    float horizontal_angle{};  // The fixed field of view does not rotate.
    uint32_t channels{};
    uint32_t beams{};
    uint32_t points_per_channel{};
    uint32_t points_per_beam{};
  };
  static_assert(sizeof(FMCWLidarHeader) == 20u, "Invalid FMCW LiDAR header size");

  class FMCWLidarData {
  public:
    void Reset(uint32_t channels, uint32_t beams, uint32_t points_per_beam) {
      const uint64_t count = static_cast<uint64_t>(beams) * points_per_beam;
      RELEASE_ASSERT(channels > 0u && count % channels == 0u &&
                     count <= std::numeric_limits<uint32_t>::max());
      _detections.resize(static_cast<size_t>(count));
      _header = {0.0f, channels, beams, static_cast<uint32_t>(count / channels), points_per_beam};
    }

    std::vector<FMCWLidarDetection> &GetDetections() { return _detections; }

  private:
    FMCWLidarHeader _header;
    std::vector<FMCWLidarDetection> _detections;
    friend class s11n::FMCWLidarSerializer;
  };

} // namespace data
} // namespace sensor
} // namespace carla
