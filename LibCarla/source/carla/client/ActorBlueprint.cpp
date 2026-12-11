// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "carla/client/ActorBlueprint.h"

#include "carla/Exception.h"
#include "carla/StringUtil.h"
#include "carla/sensor/FMCWLidarProfile.h"

#include <algorithm>

namespace carla {
namespace client {

  template <typename Map, typename Container>
  static void FillMap(Map &destination, Container &source) {
    destination.reserve(source.size());
    for (auto &item : source) {
      auto id = item.id;
      destination.emplace(id, std::move(item));
    }
  }

  ActorBlueprint::ActorBlueprint(rpc::ActorDefinition definition)
    : _uid(definition.uid),
      _id(std::move(definition.id)) {
    StringUtil::Split(_tags, definition.tags, ",");
    // The wire default -1 also lets clients without profile support defer to
    // the server. Present concrete defaults and choices in the blueprint API.
    if (_id == "sensor.lidar.fmcw") {
      const auto &aeva = sensor::AevaLidarProfile;
      const auto &fr60 = sensor::FR60LidarProfile;
      for (auto &attr : definition.attributes) {
        if (attr.value != "-1") {
          continue;
        }
        if (attr.id == "range") {
          attr.recommended_values = {aeva.range, fr60.range};
        } else if (attr.id == "sensor_tick") {
          attr.recommended_values = {aeva.sensor_tick, fr60.sensor_tick};
        } else if (attr.id == "channels") {
          attr.recommended_values = {aeva.channels, fr60.channels};
        } else {
          continue;
        }
        attr.value = attr.recommended_values.front();
      }
    }
    FillMap(_attributes, definition.attributes);
  }

  bool ActorBlueprint::MatchTags(const std::string &wildcard_pattern) const {
    return
        StringUtil::Match(_id, wildcard_pattern) ||
        std::any_of(_tags.begin(), _tags.end(), [&](const auto &tag) {
          return StringUtil::Match(tag, wildcard_pattern);
        });
  }

  const ActorAttribute &ActorBlueprint::GetAttribute(const std::string &id) const {
    auto it = _attributes.find(id);
    if (it == _attributes.end()) {
      using namespace std::string_literals;
      throw_exception(std::out_of_range("attribute '"s + id + "' not found"));
    }
    return it->second;
  }

  void ActorBlueprint::SetAttribute(const std::string &id, std::string value) {
    if (_id == "sensor.lidar.fmcw" && ContainsAttribute("scan_profile") && id == "channels" &&
        GetAttribute("scan_profile").As<std::string>() == "fr60" && value != sensor::FR60LidarProfile.channels) {
      throw_exception(std::invalid_argument("The FR60 scan profile has 40 fixed lines"));
    }
    if (_id == "sensor.lidar.fmcw" && id == "sampling_basis" &&
        value != "point_rate" && value != "angular_spacing") {
      throw_exception(std::invalid_argument("FMCW sampling_basis must be point_rate or angular_spacing"));
    }
    if (_id == "sensor.lidar.fmcw" && id == "scan_profile" && ContainsAttribute(id)) {
      if (value != "aeva" && value != "fr60") {
        throw_exception(std::invalid_argument("FMCW scan_profile must be aeva or fr60"));
      }
      const auto &profile = value == "fr60" ? sensor::FR60LidarProfile : sensor::AevaLidarProfile;
      _attributes.at("channels").Set(profile.channels);
      _attributes.at("range").Set(profile.range);
      _attributes.at("sensor_tick").Set(profile.sensor_tick);
    }
    const_cast<ActorAttribute &>(GetAttribute(id)).Set(std::move(value));
  }

  rpc::ActorDescription ActorBlueprint::MakeActorDescription() const {
    rpc::ActorDescription description;
    description.uid = _uid;
    description.id = _id;
    description.attributes.reserve(_attributes.size());
    for (const auto &attribute : *this) {
      description.attributes.push_back(attribute);
    }
    return description;
  }

} // namespace client
} // namespace carla
