#pragma once

#include <optional>
#include <vector>

#include "CoreMinimal.h"
#include "uvd/waves.hpp"

class AWaterBodyOcean;
class UWaterBodyComponent;

// Game thread only. Copy the realized waves; no UObject/spans escape to
// physics.
bool ReadUvdGerstnerWaves(UWaterBodyComponent* Body,
                          std::vector<uvd::WaveComponent>& Components);

// One game-thread sample batch; the caller owns opt-in and scheduling.
void LogUvdWaveDiagnostics(AWaterBodyOcean* Ocean);

// Plain data copied under the component's diagnostic mutex after a committed
// async step. No water UObjects are touched by the physics thread.
struct FUvdOtterWaveSnapshot {
  FVector WorldPositionCm = FVector::ZeroVector;
  FQuat BodyToWorld = FQuat::Identity;
  FVector PlantPositionNedM = FVector::ZeroVector;
  double AsyncCallbackTimeS = 0.0;
  double PlantTimeS = 0.0;
  uint64 Step = 0;
  bool GerstnerPhysics = false;
  double PhysicsWaveTimeS = 0.0;
  double OriginalPhysicsTimeS = 0.0;
};

void LogUvdOtterWaterPlaneDiagnostics(AWaterBodyOcean* Ocean,
                                      const FUvdOtterWaveSnapshot& Snapshot,
                                      const uvd::WaterSamplePoints& PointsBodyM,
                                      const FVector& RunOriginWorldCm,
                                      const FIntVector& WorldOriginCm);

// Exact solver INPUT pose/plane/time, copied after the step finishes. Separate
// from the existing diagnostic's post-step committed pose. Game thread owns
// I/O.
struct FUvdWaterSurfaceSnapshot {
  FVector WorldPositionCm = FVector::ZeroVector;
  FQuat BodyToWorld = FQuat::Identity;
  FVector PositionNedM = FVector::ZeroVector;
  FVector AttitudeDeg = FVector::ZeroVector;
  std::optional<uvd::LocalWaterPlane> UsedPlane;
  double MeanUpM = 0.0;
  double PhysicsTimeS = 0.0;
  double OriginalPhysicsTimeS = 0.0;
  double MeasuredOffsetS = 0.0;
  bool TimeAlignment = false;
  double PlantTimeS = 0.0;
  uint64 Step = 0;
};

FString UvdWaterSurfaceCsvHeader();
FString UvdWaterSurfaceCsvRow(AWaterBodyOcean* Ocean,
                              const FUvdWaterSurfaceSnapshot& Snapshot,
                              const uvd::WaterSamplePoints& PointsBodyM,
                              const FVector& RunOriginWorldCm,
                              double GameTimeS);
