// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
// This work is licensed under the terms of the MIT license.

#pragma once

#include "Carla/Sensor/RayCastSemanticLidar.h"

#include <util/disable-ue4-macros.h>
#include <carla/sensor/data/FMCWLidarData.h>
#include <util/enable-ue4-macros.h>

#include "FMCWLidar.generated.h"

/// Fixed-pattern Doppler lidar with one polar detection slot per emitted ray.
UCLASS()
class CARLA_API AFMCWLidar : public ARayCastSemanticLidar
{
  GENERATED_BODY()

public:
  static FActorDefinition GetSensorDefinition();
  static bool ResolveScanProfile(FActorDescription &Description);
  AFMCWLidar(const FObjectInitializer &ObjectInitializer);

  void Set(const FActorDescription &ActorDescription) override;
  void Set(const FLidarDescription &LidarDescription) override;
  void SimulateLidar(float DeltaTime, bool bLockPhysics = true) override;
  void SkipSimulation(float DeltaTime) override;
  void SendData(float DeltaTime) override;
  void GetMirrorState(carla::multigpu::SensorState &State) const override;
  void SetMirrorState(const carla::multigpu::SensorState &State) override;

private:
  using FDetection = carla::sensor::data::FMCWLidarDetection;
  void RecordHit(const FHitResult &Hit, const FTransform &InverseTransform,
      const FVector &Location, const FVector &SensorVelocity, FDetection &Detection) const;
  void ApplyNoiseAndDropoff();

  carla::sensor::data::FMCWLidarData LidarData;
  bool bFR60 = false;
  bool bUseAngularSpacing = false;
  std::vector<float> Azimuths;
  // Per-beam elevation angles, indexed by vertical step within the beam.
  std::vector<std::vector<float>> BeamElevations;
  std::vector<uint8_t> TraceMask;
  TOptional<FVector> PreviousLocation;
};
