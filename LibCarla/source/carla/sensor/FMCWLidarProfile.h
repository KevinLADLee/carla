// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.

#pragma once

namespace carla {
namespace sensor {

  // Blueprint attributes travel as strings. Share their resolved values between
  // client-side inspection and the server that spawns and records the actor.
  struct FMCWLidarProfile {
    const char *channels;
    const char *range;
    const char *sensor_tick;
  };

  constexpr FMCWLidarProfile AevaLidarProfile{"64", "200.0", "0.0"};
  constexpr FMCWLidarProfile FR60LidarProfile{"40", "60.0", "0.1"};

} // namespace sensor
} // namespace carla
