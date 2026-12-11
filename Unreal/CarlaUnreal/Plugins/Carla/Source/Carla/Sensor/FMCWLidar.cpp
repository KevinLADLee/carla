// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB). Scan pattern and detection model adapted from Aeva,
// Copyright Aeva 2024 (aevainc/carla-aeva, aeva-lidar-plugin).
// This work is licensed under the terms of the MIT license.

#include "Carla/Sensor/FMCWLidar.h"
#include "Carla.h"
#include <carla/sensor/FMCWLidarProfile.h>

#include <util/ue-header-guard-begin.h>
#include "Async/ParallelFor.h"
#include "PhysicsEngine/PhysicsObjectExternalInterface.h"
#include <util/ue-header-guard-end.h>

#include <cmath>

namespace
{
  // 64-19.2-Uniform, in degrees. Each beam scans all 16 elevation steps.
  constexpr float BeamOffsets[] = {0.5729578f, -1.718873f, 1.718873f, -0.5729578f};
  constexpr float Elevations[] = {-7.8f, -7.5f, -7.2f, -6.9f, -3.0f, -2.7f, -2.4f, -2.1f,
                                   1.8f,  2.1f,  2.4f,  2.7f,  6.6f,  6.9f,  7.2f,  7.5f};
  constexpr uint32 LineCount = UE_ARRAY_COUNT(Elevations);
  constexpr uint32 NominalPointsPerLine = 3051u;

  // LightIC FR60 user manual v1.2, section 1.4. The per-unit firing table is unknown.
  constexpr uint32 FR60Lines = 40u;
  constexpr double FR60HorizontalFov = 110.0;
  constexpr double FR60HorizontalSpacing = 0.15;
  constexpr double FR60VerticalSpacing = 1.5;
  constexpr uint32 FR60PointsPerSecond = 320000u;
  constexpr uint32 FR60FramesPerSecond = 10u;
  constexpr float FR60MinRangeCm = 10.0f;
}

FActorDefinition AFMCWLidar::GetSensorDefinition()
{
  return UActorBlueprintFunctionLibrary::MakeLidarDefinition(TEXT("fmcw"));
}

AFMCWLidar::AFMCWLidar(const FObjectInitializer &ObjectInitializer)
  : Super(ObjectInitializer)
{
  RandomEngine = CreateDefaultSubobject<URandomEngine>(TEXT("RandomEngine"));
}

// Resolve before registration so actor attributes, recordings and tick setup agree.
bool AFMCWLidar::ResolveScanProfile(FActorDescription &Description)
{
  const FString Name = UActorBlueprintFunctionLibrary::RetrieveActorAttributeToString(
      TEXT("scan_profile"), Description.Variations, TEXT("aeva"));
  const bool bUseFR60 = Name.Equals(TEXT("fr60"), ESearchCase::CaseSensitive);
  if (!bUseFR60 && !Name.Equals(TEXT("aeva"), ESearchCase::CaseSensitive))
  {
    UE_LOG(LogCarla, Warning, TEXT("Unknown FMCW scan_profile '%s'"), *Name);
    return false;
  }
  const FString Basis = UActorBlueprintFunctionLibrary::RetrieveActorAttributeToString(
      TEXT("sampling_basis"), Description.Variations, TEXT("point_rate"));
  if (!Basis.Equals(TEXT("point_rate"), ESearchCase::CaseSensitive) &&
      !Basis.Equals(TEXT("angular_spacing"), ESearchCase::CaseSensitive))
  {
    UE_LOG(LogCarla, Warning, TEXT("Unknown FMCW sampling_basis '%s'"), *Basis);
    return false;
  }
  const auto &Profile = bUseFR60 ? carla::sensor::FR60LidarProfile : carla::sensor::AevaLidarProfile;
  auto Resolve = [&](const TCHAR *Id, EActorAttributeType Type, const char *Default, bool bFixed = false)
  {
    auto &Attribute = Description.Variations.FindOrAdd(Id);
    if (bFixed || Attribute.Value.IsEmpty() || Attribute.Value == TEXT("-1"))
    {
      Attribute.Id = Id;
      Attribute.Type = Type;
      Attribute.Value = UTF8_TO_TCHAR(Default);
    }
  };
  Resolve(TEXT("channels"), EActorAttributeType::Int, Profile.channels, bUseFR60);
  Resolve(TEXT("range"), EActorAttributeType::Float, Profile.range);
  Resolve(TEXT("sensor_tick"), EActorAttributeType::Float, Profile.sensor_tick);
  return true;
}

void AFMCWLidar::Set(const FActorDescription &ActorDescription)
{
  bFR60 = UActorBlueprintFunctionLibrary::RetrieveActorAttributeToString(
      TEXT("scan_profile"), ActorDescription.Variations, TEXT("aeva")) == TEXT("fr60");
  bUseAngularSpacing = bFR60 && UActorBlueprintFunctionLibrary::RetrieveActorAttributeToString(
      TEXT("sampling_basis"), ActorDescription.Variations, TEXT("point_rate")) == TEXT("angular_spacing");
  Super::Set(ActorDescription);
}

void AFMCWLidar::Set(const FLidarDescription &LidarDescription)
{
  Description = LidarDescription;
  if (bFR60)
  {
    Description.Channels = FR60Lines;
  }
  else if (Description.Channels == 0u || Description.Channels > NominalPointsPerLine)
  {
    UE_LOG(LogCarla, Warning, TEXT("FMCW channels must be in [1, 3051]; using 64"));
    Description.Channels = 64u;
  }
  SetSeed(Description.RandomSeed);
  PreviousLocation.Reset();

  uint32 PointsPerBeam;
  BeamElevations.clear();
  if (bFR60)
  {
    // Rate and nominal angular spacing imply different sample counts on a uniform grid.
    const uint32 Columns = bUseAngularSpacing
        ? static_cast<uint32>(std::floor(FR60HorizontalFov / FR60HorizontalSpacing)) + 1u
        : FR60PointsPerSecond / (FR60FramesPerSecond * FR60Lines);
    const double Step = bUseAngularSpacing ? FR60HorizontalSpacing : FR60HorizontalFov / Columns;
    Azimuths.resize(Columns);
    for (uint32 i = 0; i < Columns; ++i)
    {
      Azimuths[i] = static_cast<float>((i - (Columns - 1) * 0.5) * Step);
    }
    for (uint32 Line = 0; Line < FR60Lines; ++Line)
    {
      BeamElevations.push_back({static_cast<float>((Line - (FR60Lines - 1) * 0.5) * FR60VerticalSpacing)});
    }
    PointsPerBeam = Columns;
  }
  else
  {
    // Aeva rounds to a whole number of parallel lanes, with ties to even.
    const uint32 Lanes = Description.Channels;
    const uint32 Columns = Lanes * static_cast<uint32>(std::nearbyint(
        static_cast<double>(NominalPointsPerLine) / Lanes));
    Azimuths.resize(Columns);
    for (uint32 i = 0; i < Columns; ++i)
    {
      Azimuths[i] = static_cast<float>(-72.0 + 144.0 * i / (Columns - 1));
    }
    for (const float Offset : BeamOffsets)
    {
      auto &Steps = BeamElevations.emplace_back();
      for (const float Elevation : Elevations)
      {
        Steps.push_back(Elevation + Offset);
      }
    }
    PointsPerBeam = Columns * LineCount;
  }
  LidarData.Reset(Description.Channels, static_cast<uint32>(BeamElevations.size()), PointsPerBeam);
  TraceMask.resize(Description.DropOffGenRate > 0.0f ? LidarData.GetDetections().size() : 0u);
}

void AFMCWLidar::SkipSimulation(float)
{
  // A late subscriber must see the velocity over the last sensor interval.
  PreviousLocation = GetActorLocation();
}

void AFMCWLidar::SimulateLidar(float DeltaTime, bool bLockPhysics)
{
  TRACE_CPUPROFILER_EVENT_SCOPE(AFMCWLidar::SimulateLidar);
  const FTransform Transform = GetActorTransform();
  const FTransform InverseTransform = Transform.Inverse();
  const FVector Location = Transform.GetLocation();
  const FRotator Rotation = Transform.Rotator();
  const FVector SensorVelocity = PreviousLocation.IsSet() && DeltaTime > 0.0f
      ? (Location - PreviousLocation.GetValue()) / DeltaTime : FVector::ZeroVector;
  PreviousLocation = Location;

  // Keep random draws out of the parallel loop so worker scheduling has no
  // effect on a seeded scan. Every slot (including a miss) is overwritten.
  for (auto &Trace : TraceMask)
  {
    Trace = RandomEngine->GetUniformFloat() > Description.DropOffGenRate;
  }
  auto &Detections = LidarData.GetDetections();
  const uint32 PointsPerLine = static_cast<uint32>(Azimuths.size());
  // FR60 assigns a full line to each lane. Aeva splits every beam over all lanes.
  const uint32 BeamsPerLane = bFR60 ? 1u : static_cast<uint32>(BeamElevations.size());
  const uint32 PointsPerLanePerBeam = static_cast<uint32>(Detections.size()) / (Description.Channels * BeamsPerLane);
  auto TraceScan = [&]()
  {
    ParallelFor(static_cast<int32>(Description.Channels), [&](int32 Lane)
    {
      FCollisionQueryParams Params(FName(TEXT("Laser_Trace")), true, this);
      Params.bTraceComplex = true;
      Params.bReturnPhysicalMaterial = false;
      uint32 Slot = Lane * BeamsPerLane * PointsPerLanePerBeam;
      const uint32 FirstBeam = bFR60 ? static_cast<uint32>(Lane) : 0u;
      const uint32 Start = bFR60 ? 0u : Lane * PointsPerLanePerBeam;
      for (uint32 Beam = FirstBeam; Beam < FirstBeam + BeamsPerLane; ++Beam)
      {
        for (uint32 Index = Start; Index < Start + PointsPerLanePerBeam; ++Index, ++Slot)
        {
          FDetection &Point = Detections[Slot];
          Point = FDetection{};
          Point.point_idx = Index;
          Point.beam_idx = static_cast<uint8>(Beam);
          Point.azimuth = Azimuths[Index % PointsPerLine];
          Point.elevation = BeamElevations[Beam][Index / PointsPerLine];
          if (!TraceMask.empty() && !TraceMask[Slot])
          {
            continue;
          }
          FHitResult Hit;
          if (ShootLaser(Point.elevation, Point.azimuth, Hit, Params, Location, Rotation) &&
              (!bFR60 || Hit.Distance >= FR60MinRangeCm))
          {
            RecordHit(Hit, InverseTransform, Location, SensorVelocity, Point);
          }
        }
      }
    });
  };
  if (bLockPhysics)
  {
    auto Lock = FPhysicsObjectExternalInterface::LockRead(GetWorld()->GetPhysicsScene());
    TraceScan();
    Lock.Release();
  }
  else
  {
    TraceScan();
  }
  ApplyNoiseAndDropoff();
}

void AFMCWLidar::RecordHit(const FHitResult &Hit, const FTransform &InverseTransform,
    const FVector &Location, const FVector &SensorVelocity, FDetection &Detection) const
{
  FSemanticDetection Semantic;
  ComputeRawDetection(Hit, InverseTransform, Location, Semantic);
  Detection.object_idx = Semantic.object_idx;
  Detection.object_tag = Semantic.object_tag;
  Detection.cos_inc_angle = Semantic.cos_inc_angle;
  Detection.range = Semantic.point.Length();  // LibCarla locations are in metres.
  Detection.intensity = std::exp(-Description.AtmospAttenRate * Detection.range);

  const AActor *Target = Hit.GetActor();
  const FVector TargetVelocity = Target ? Target->GetVelocity() : FVector::ZeroVector;
  const FVector Direction = (Hit.ImpactPoint - Location).GetSafeNormal();
  const FVector Velocity = Description.bMotionCompensate ? TargetVelocity : TargetVelocity - SensorVelocity;
  Detection.velocity = static_cast<float>(0.01 * FVector::DotProduct(Velocity, Direction));
  Detection.dynamic = TargetVelocity.SizeSquared() > 0.25;  // Aeva threshold: 0.5 cm/s.
  Detection.valid = true;
}

void AFMCWLidar::ApplyNoiseAndDropoff()
{
  const float Limit = Description.DropOffIntensityLimit;
  const float DropAtZero = Description.DropOffAtZeroIntensity;
  const bool bIntensityDropoff = Limit > 0.0f && DropAtZero > 0.0f;
  if (Description.NoiseStdDev <= 0.0f && !bIntensityDropoff)
  {
    return;
  }
  for (auto &Point : LidarData.GetDetections())
  {
    if (!Point.valid)
    {
      continue;
    }
    if (Description.NoiseStdDev > 0.0f)
    {
      Point.range += RandomEngine->GetNormalDistribution(0.0f, Description.NoiseStdDev);
    }
    if (bIntensityDropoff && Point.intensity < Limit)
    {
      const float KeepProbability = 1.0f - DropAtZero * (1.0f - Point.intensity / Limit);
      Point.valid = RandomEngine->GetUniformFloat() < KeepProbability;
    }
  }
}

void AFMCWLidar::SendData(float)
{
  auto Stream = GetDataStream(*this);
  Stream.SerializeAndSend(*this, LidarData, Stream.PopBufferFromPool());
}

void AFMCWLidar::GetMirrorState(carla::multigpu::SensorState &State) const
{
  if (PreviousLocation.IsSet())
  {
    const FVector &P = PreviousLocation.GetValue();
    State.radar_previous_location = std::array<double, 3>{P.X, P.Y, P.Z};
  }
}

void AFMCWLidar::SetMirrorState(const carla::multigpu::SensorState &State)
{
  if (State.radar_previous_location)
  {
    const auto &P = *State.radar_previous_location;
    PreviousLocation = FVector(P[0], P[1], P[2]);
  }
}
