#include "UvdWaveDiagnostics.h"

#include <vector>

#include "Engine/World.h"
#include "GerstnerWaterWaves.h"
#include "Misc/LargeWorldRenderPosition.h"
#include "WaterBodyComponent.h"
#include "WaterBodyOceanActor.h"
#include "uvd/waves.hpp"

FString UvdWaterSurfaceCsvHeader() {
  return TEXT(
      "game_time_s,physics_time_s,plant_time_s,step,water_time_s,water_minus_"
      "physics_s,")
      TEXT(
          "boat_up_m,boat_world_up_m,roll_deg,pitch_deg,cpu_surface_up_m,"
          "solver_plane_up_m,")
          TEXT(
              "signed_error_m,abs_error_m,clock_term_m,footprint_term_m,"
              "attenuation_term_m,")
              TEXT(
                  "datum_term_m,replay_term_m,cpu_residual_m,raw_cpu_residual_"
                  "m,reconstruction_residual_m,")
                  TEXT(
                      "mean_up_m,physics_mean_up_m,attenuation,depth_m,point_"
                      "water_up_m,fit_water_up_m,")
                      TEXT(
                          "fit_physics_up_m,world_x_cm,world_y_cm,core_north_m,"
                          "core_east_m,tangent_north_m,")
                          TEXT("tangent_east_m,valid,tile_blend,excluded,")
                              TEXT(
                                  "original_physics_wave_time_s,corrected_"
                                  "physics_wave_time_s,")
                                  TEXT(
                                      "residual_clock_s,water_minus_original_s,"
                                      "measured_offset_s,")
                                      TEXT(
                                          "applied_offset_s,alignment_enabled,"
                                          "raw_original_up_m,")
                                          TEXT(
                                              "raw_corrected_up_m,raw_original_"
                                              "error_m,raw_corrected_error_m,")
                                              TEXT(
                                                  "uncorrected_solver_plane_up_"
                                                  "m,uncorrected_full_error_"
                                                  "m\n");
}

FString UvdWaterSurfaceCsvRow(AWaterBodyOcean* Ocean,
                              const FUvdWaterSurfaceSnapshot& Snapshot,
                              const uvd::WaterSamplePoints& PointsBodyM,
                              const FVector& RunOriginWorldCm,
                              double GameTimeS) {
  check(IsInGameThread());
  UWaterBodyComponent* Body = Ocean ? Ocean->GetWaterBodyComponent() : nullptr;
  std::vector<uvd::WaveComponent> Components;
  if (!Snapshot.UsedPlane || !ReadUvdGerstnerWaves(Body, Components)) {
    return {};
  }
  const FVector& Position = Snapshot.WorldPositionCm;
  const auto Query = Body->TryQueryWaterInfoClosestToWorldLocation(
      Position, EWaterBodyQueryFlags::ComputeLocation |
                    EWaterBodyQueryFlags::ComputeDepth |
                    EWaterBodyQueryFlags::IncludeWaves);
  if (!Query.HasValue()) {
    UE_LOG(LogTemp, Warning,
           TEXT("UVD surface CSV query unavailable: error=%d"),
           static_cast<int32>(Query.GetError()));
    return {};
  }
  const auto& Result = Query.GetValue();
  const auto& Info = Result.GetWaveInfo();
  const double WaterTimeS = Info.ReferenceTime;
  const FVector Offset =
      FLargeWorldRenderPosition(Position).GetOffset<double>();
  const Eigen::Vector2d WaveNeM{-0.01 * Offset.Y, 0.01 * Offset.X};
  const FVector Forward = Snapshot.BodyToWorld.GetForwardVector();
  const double YawRad = FMath::Atan2(Forward.X, -Forward.Y);
  const auto PhysicsFit = uvd::sample_local_water_plane(
      Components, PointsBodyM, WaveNeM, YawRad, Snapshot.PhysicsTimeS);
  const auto WaterFit = uvd::sample_local_water_plane(
      Components, PointsBodyM, WaveNeM, YawRad, WaterTimeS);
  const auto OriginalFit = uvd::sample_local_water_plane(
      Components, PointsBodyM, WaveNeM, YawRad, Snapshot.OriginalPhysicsTimeS);
  if (!PhysicsFit.plane || !WaterFit.plane || !OriginalFit.plane) {
    return {};
  }
  const double PointWaterUpM =
      uvd::wave_height_up_m(Components, WaveNeM, WaterTimeS);
  FVector Normal;
  const double UnrealRawUpM =
      0.01 * Body->GetWaterWaves()->GetWaveHeightAtPosition(
                 Position, 0.0F, static_cast<float>(WaterTimeS), Normal);
  const double RawOriginalUpM =
      uvd::wave_height_up_m(Components, WaveNeM, Snapshot.OriginalPhysicsTimeS);
  const double RawCorrectedUpM =
      uvd::wave_height_up_m(Components, WaveNeM, Snapshot.PhysicsTimeS);
  const double UncorrectedPlaneUpM =
      Snapshot.MeanUpM + OriginalFit.plane->center_height_up_m;
  const double MeanUpM =
      0.01 * (Result.GetWaterPlaneLocation().Z - RunOriginWorldCm.Z);
  const double CpuSurfaceUpM =
      0.01 * (Result.GetWaterSurfaceLocation().Z - RunOriginWorldCm.Z);
  const double UsedPlaneUpM = Snapshot.UsedPlane->center_height_up_m;
  const double FitPhysicsUpM = PhysicsFit.plane->center_height_up_m;
  const double FitWaterUpM = WaterFit.plane->center_height_up_m;
  const double ErrorM = CpuSurfaceUpM - UsedPlaneUpM;
  // Exact telescoping decomposition. "Footprint" distinguishes a point query
  // from the four-point fitted center; it is not a coordinate-conversion error.
  const double ReplayM = Snapshot.MeanUpM + FitPhysicsUpM - UsedPlaneUpM;
  const double ClockM = FitWaterUpM - FitPhysicsUpM;
  const double FootprintM = PointWaterUpM - FitWaterUpM;
  const double AttenuationM = (Info.AttenuationFactor - 1.0) * PointWaterUpM;
  const double DatumM = MeanUpM - Snapshot.MeanUpM;
  const double CpuResidualM =
      CpuSurfaceUpM - (MeanUpM + Info.AttenuationFactor * PointWaterUpM);
  const double ReconstructionM =
      ErrorM -
      (ReplayM + ClockM + FootprintM + AttenuationM + DatumM + CpuResidualM);
  bool TileBlend = false;
  const auto CenterTile = FLargeWorldRenderPosition(Position).GetTile<double>();
  for (const auto& Sample : WaterFit.samples) {
    const auto Delta = Sample.position_ne_m - WaveNeM;
    const FVector WorldPoint =
        Position + FVector{100.0 * Delta.y(), -100.0 * Delta.x(), 0};
    const FLargeWorldRenderPosition Lwc(WorldPoint);
    const auto Tile = Lwc.GetTile<double>();
    const auto Local = Lwc.GetOffset<double>();
    TileBlend = TileBlend || Tile.X != CenterTile.X || Tile.Y != CenterTile.Y ||
                FLargeWorldRenderScalar::GetTileSize() * 0.5 -
                        FMath::Max(FMath::Abs(Local.X), FMath::Abs(Local.Y)) <
                    400.0;
  }
  const bool Excluded = Result.IsInExclusionVolume();
  const bool Valid = !Excluded && !TileBlend && FMath::IsFinite(ErrorM) &&
                     Body->GetWorld()->OriginLocation == FIntVector::ZeroValue;
  const double Values[] = {
      GameTimeS,
      Snapshot.PhysicsTimeS,
      Snapshot.PlantTimeS,
      static_cast<double>(Snapshot.Step),
      WaterTimeS,
      WaterTimeS - Snapshot.PhysicsTimeS,
      -Snapshot.PositionNedM.Z,
      0.01 * (Position.Z - RunOriginWorldCm.Z),
      Snapshot.AttitudeDeg.X,
      Snapshot.AttitudeDeg.Y,
      CpuSurfaceUpM,
      UsedPlaneUpM,
      ErrorM,
      FMath::Abs(ErrorM),
      ClockM,
      FootprintM,
      AttenuationM,
      DatumM,
      ReplayM,
      CpuResidualM,
      UnrealRawUpM - PointWaterUpM,
      ReconstructionM,
      MeanUpM,
      Snapshot.MeanUpM,
      Info.AttenuationFactor,
      0.01 * Result.GetWaterPlaneDepth(),
      PointWaterUpM,
      FitWaterUpM,
      FitPhysicsUpM,
      Position.X,
      Position.Y,
      Snapshot.PositionNedM.X,
      Snapshot.PositionNedM.Y,
      -0.01 * (Position.Y - RunOriginWorldCm.Y),
      0.01 * (Position.X - RunOriginWorldCm.X),
      static_cast<double>(Valid),
      static_cast<double>(TileBlend),
      static_cast<double>(Excluded),
      Snapshot.OriginalPhysicsTimeS,
      Snapshot.PhysicsTimeS,
      WaterTimeS - Snapshot.PhysicsTimeS,
      WaterTimeS - Snapshot.OriginalPhysicsTimeS,
      Snapshot.MeasuredOffsetS,
      Snapshot.PhysicsTimeS - Snapshot.OriginalPhysicsTimeS,
      static_cast<double>(Snapshot.TimeAlignment),
      RawOriginalUpM,
      RawCorrectedUpM,
      UnrealRawUpM - RawOriginalUpM,
      UnrealRawUpM - RawCorrectedUpM,
      UncorrectedPlaneUpM,
      CpuSurfaceUpM - UncorrectedPlaneUpM};
  FString Row;
  for (int32 Index = 0; Index < UE_ARRAY_COUNT(Values); ++Index) {
    if (Index > 0) {
      Row += TEXT(",");
    }
    Row += FString::Printf(TEXT("%.17g"), Values[Index]);
  }
  return Row + TEXT("\n");
}

bool ReadUvdGerstnerWaves(UWaterBodyComponent* Body,
                          std::vector<uvd::WaveComponent>& Components) {
  check(IsInGameThread());
  Components.clear();
  const UGerstnerWaterWaves* Waves =
      Body ? Cast<UGerstnerWaterWaves>(Body->GetWaterWaves()) : nullptr;
  if (!Waves || !Body->HasWaves()) {
    UE_LOG(LogTemp, Warning,
           TEXT("UVD wave diagnostic skipped: no Gerstner waves"));
    return false;
  }

  for (const FGerstnerWave& Wave : Waves->GetGerstnerWaves()) {
    if (Wave.Steepness != 0.0F || Wave.WaveLength <= 0.0F) {
      UE_LOG(LogTemp, Warning,
             TEXT("UVD wave diagnostic skipped: requires zero steepness and "
                  "positive wavelength"));
      return false;
    }
    // Match FGerstnerWave::Recompute's float dispersion, not a new double-PI
    // calculation. Preserve the actual frequency and direction without fitting.
    const float WavenumberRadPerCm = 2.0F * PI / Wave.WaveLength;
    Components.push_back({
        .omega_radps = Wave.WaveSpeed,
        .wavenumber_radpm = 100.0 * WavenumberRadPerCm,
        .direction_ne = {-Wave.Direction.Y, Wave.Direction.X},
        .amplitude_m = 0.01 * Wave.Amplitude,
        // UE 5.8 does not consume FGerstnerWave::PhaseOffset in CPU/GPU height.
        .phase_rad = 0.0,
    });
    if (Wave.PhaseOffset != 0.0F) {
      UE_LOG(LogTemp, Warning,
             TEXT("UVD wave diagnostic: ignoring unused UE PhaseOffset=%g rad"),
             Wave.PhaseOffset);
    }
  }
  return true;
}

void LogUvdWaveDiagnostics(AWaterBodyOcean* Ocean) {
  UWaterBodyComponent* Body = Ocean ? Ocean->GetWaterBodyComponent() : nullptr;
  std::vector<uvd::WaveComponent> Components;
  if (!ReadUvdGerstnerWaves(Body, Components)) {
    return;
  }
  const UWaterWavesBase* Waves = Body->GetWaterWaves();
  const float WaveTimeS = Body->GetWaveReferenceTime();
  UE_LOG(LogTemp, Display,
         TEXT("UVD wave diagnostic begin: ocean=%s count=%d time=%.9g s; "
              "clock=WaterSubsystem/GetWaveReferenceTime; raw upward "
              "displacement, no datum or attenuation; NE=(-Y,X)*0.01; "
              "phase=k.dot(position)-omega*time; tolerance=1e-5 m; "
              "CPU comparison only, no GPU readback"),
         *Ocean->GetName(), static_cast<int32>(Components.size()), WaveTimeS);
  // Fixed world positions in cm, well away from this level's island opening.
  const FVector Positions[] = {{0, 0, 0}, {125, -250, 0}, {-375, 412.5, 0}};
  for (const FVector& Position : Positions) {
    const FVector Offset(FLargeWorldRenderPosition(Position).GetOffset());
    const Eigen::Vector2d PositionNeM{-0.01 * Offset.Y, 0.01 * Offset.X};
    const bool TileBlend =
        FLargeWorldRenderScalar::GetTileSize() * 0.5 -
            FMath::Max(FMath::Abs(Offset.X), FMath::Abs(Offset.Y)) <
        400.0;
    FVector Normal;
    const double UnrealM = 0.01 * Waves->GetWaveHeightAtPosition(
                                      Position, 0.0F, WaveTimeS, Normal);
    const double CoreM =
        uvd::wave_height_up_m(Components, PositionNeM, WaveTimeS);
    const double ErrorM = FMath::Abs(UnrealM - CoreM);
    UE_LOG(LogTemp, Display,
           TEXT("UVD wave diagnostic raw: world_xyz_cm=(%.9g,%.9g,%.9g) "
                "tile_xy_cm=(%.9g,%.9g) wave_ne_m=(%.9g,%.9g) "
                "time=%.9g s unreal=%.12g m cpp=%.12g m abs_error=%.12g m "
                "tile_blend=%d"),
           Position.X, Position.Y, Position.Z, Offset.X, Offset.Y,
           PositionNeM.x(), PositionNeM.y(), WaveTimeS, UnrealM, CoreM, ErrorM,
           TileBlend);
    if (TileBlend || ErrorM > 1e-5) {
      UE_LOG(LogTemp, Warning,
             TEXT("UVD wave diagnostic raw mismatch: tile_blend=%d; origin "
                  "uses normalized tile offset, direction=(-dy,dx), phase=0, "
                  "identical captured clock, no attenuation; residual may "
                  "include float evaluation error"),
             TileBlend);
    }

    const auto Query = Body->TryQueryWaterInfoClosestToWorldLocation(
        Position, EWaterBodyQueryFlags::ComputeLocation |
                      EWaterBodyQueryFlags::ComputeDepth |
                      EWaterBodyQueryFlags::IncludeWaves);
    if (!Query.HasValue()) {
      UE_LOG(LogTemp, Warning,
             TEXT("UVD wave diagnostic surface query unavailable: error=%d"),
             static_cast<int32>(Query.GetError()));
      continue;
    }
    const FWaterBodyQueryResult& Result = Query.GetValue();
    const FWaveInfo& Info = Result.GetWaveInfo();
    // Use the query's own recorded timestamp, even if it differs from our raw
    // batch. Exclusion volumes invalidate surface results rather than blending.
    const double PlaneM = 0.01 * Result.GetWaterPlaneLocation().Z;
    const double SurfaceM = 0.01 * Result.GetWaterSurfaceLocation().Z;
    const double ExpectedM =
        PlaneM +
        Info.AttenuationFactor *
            uvd::wave_height_up_m(Components, PositionNeM, Info.ReferenceTime);
    const double SurfaceErrorM = FMath::Abs(SurfaceM - ExpectedM);
    UE_LOG(LogTemp, Display,
           TEXT("UVD wave diagnostic surface: world_xy_cm=(%.9g,%.9g) "
                "time=%.9g s clock_delta=%.9g s plane_z=%.12g m "
                "unreal_z=%.12g m cpp_z=%.12g m abs_error=%.12g m "
                "wave_displacement=%.12g m attenuation=%.9g "
                "plane_depth=%.9g m excluded=%d"),
           Position.X, Position.Y, Info.ReferenceTime,
           static_cast<double>(Info.ReferenceTime) - WaveTimeS, PlaneM,
           SurfaceM, ExpectedM, SurfaceErrorM, 0.01 * Info.Height,
           Info.AttenuationFactor, 0.01 * Result.GetWaterPlaneDepth(),
           Result.IsInExclusionVolume());
    if (Result.IsInExclusionVolume() || SurfaceErrorM > 1e-5) {
      UE_LOG(LogTemp, Warning,
             TEXT("UVD wave diagnostic surface mismatch: check exclusion, "
                  "tile blending, depth attenuation or baked shallow-water "
                  "simulation; this query is for one body, not inter-body "
                  "render blending"));
    }
  }
  UE_LOG(LogTemp, Display, TEXT("UVD wave diagnostic complete"));
}

void LogUvdOtterWaterPlaneDiagnostics(AWaterBodyOcean* Ocean,
                                      const FUvdOtterWaveSnapshot& Snapshot,
                                      const uvd::WaterSamplePoints& PointsBodyM,
                                      const FVector& RunOriginWorldCm,
                                      const FIntVector& WorldOriginCm) {
  check(IsInGameThread());
  UWaterBodyComponent* Body = Ocean ? Ocean->GetWaterBodyComponent() : nullptr;
  std::vector<uvd::WaveComponent> Components;
  if (!ReadUvdGerstnerWaves(Body, Components)) {
    return;
  }
  if (Components.size() != 8 || WorldOriginCm != FIntVector::ZeroValue) {
    UE_LOG(
        LogTemp, Warning,
        TEXT("UVD Otter water plane skipped: expected 8 waves and unre-based "
             "world; count=%d world_origin_cm=(%d,%d,%d)"),
        static_cast<int32>(Components.size()), WorldOriginCm.X, WorldOriginCm.Y,
        WorldOriginCm.Z);
    return;
  }
  const FVector ForwardWorld = Snapshot.BodyToWorld.GetForwardVector();
  if (ForwardWorld.SizeSquared2D() < 1e-12) {
    UE_LOG(
        LogTemp, Warning,
        TEXT("UVD Otter water plane skipped: heading projection degenerate"));
    return;
  }
  const double YawRad = FMath::Atan2(ForwardWorld.X, -ForwardWorld.Y);
  const FVector& Position = Snapshot.WorldPositionCm;
  const FLargeWorldRenderPosition CenterLwc(Position);
  // Keep double offsets for the rigid footprint. UE rounds each queried
  // offset to float; the logged per-point CPU residual includes that rounding.
  const FVector CenterOffset = CenterLwc.GetOffset<double>();
  const Eigen::Vector2d CenterWaveNeM{-0.01 * CenterOffset.Y,
                                      0.01 * CenterOffset.X};
  const double WaveTimeS = Body->GetWaveReferenceTime();
  const auto Batch = uvd::sample_local_water_plane(
      Components, PointsBodyM, CenterWaveNeM, YawRad, WaveTimeS);
  if (!Batch.plane) {
    UE_LOG(LogTemp, Warning,
           TEXT("UVD Otter water plane skipped: invalid four-point fit"));
    return;
  }
  if (Snapshot.GerstnerPhysics) {
    const auto PhysicsBatch =
        uvd::sample_local_water_plane(Components, PointsBodyM, CenterWaveNeM,
                                      YawRad, Snapshot.PhysicsWaveTimeS);
    if (PhysicsBatch.plane) {
      UE_LOG(LogTemp, Display,
             TEXT("UVD Gerstner coupling: physics_wave_time_s=%.12g "
                  "original_physics_wave_time_s=%.12g "
                  "corrected_physics_wave_time_s=%.12g "
                  "water_time_s=%.12g water_minus_physics_s=%.12g "
                  "raw_center_physics_m=%.12g raw_center_water_m=%.12g "
                  "center_clock_error_m=%.12g attenuation_applied=0 "
                  "comparison=same_committed_pose_at_two_clocks"),
             Snapshot.PhysicsWaveTimeS, Snapshot.OriginalPhysicsTimeS,
             Snapshot.PhysicsWaveTimeS, WaveTimeS,
             WaveTimeS - Snapshot.PhysicsWaveTimeS,
             PhysicsBatch.plane->center_height_up_m,
             Batch.plane->center_height_up_m,
             Batch.plane->center_height_up_m -
                 PhysicsBatch.plane->center_height_up_m);
    }
  }
  std::array<FVector, 4> WorldPoints;
  for (int32 Index = 0; Index < 4; ++Index) {
    const auto DeltaNeM = Batch.samples[Index].position_ne_m - CenterWaveNeM;
    WorldPoints[Index] =
        Position + FVector{100.0 * DeltaNeM.y(), -100.0 * DeltaNeM.x(), 0.0};
    const FLargeWorldRenderPosition PointLwc(WorldPoints[Index]);
    const FVector Offset = PointLwc.GetOffset<double>();
    const auto CenterTile = CenterLwc.GetTile<double>();
    const auto PointTile = PointLwc.GetTile<double>();
    const bool TileBlend =
        FLargeWorldRenderScalar::GetTileSize() * 0.5 -
            FMath::Max(FMath::Abs(Offset.X), FMath::Abs(Offset.Y)) <
        400.0;
    if (TileBlend || CenterTile.X != PointTile.X ||
        CenterTile.Y != PointTile.Y) {
      UE_LOG(
          LogTemp, Warning,
          TEXT("UVD Otter water plane skipped: tile seam/blending at point=%d"),
          Index);
      return;
    }
  }
  const FVector TangentNedM{-0.01 * (Position.Y - RunOriginWorldCm.Y),
                            0.01 * (Position.X - RunOriginWorldCm.X),
                            -0.01 * (Position.Z - RunOriginWorldCm.Z)};
  const auto& Plane = *Batch.plane;
  UE_LOG(
      LogTemp, Display,
      TEXT(
          "UVD Otter water plane batch: ocean=%s count=%d step=%llu "
          "world_xyz_cm=(%.9g,%.9g,%.9g) plant_ned_m=(%.9g,%.9g,%.9g) "
          "tangent_ned_m=(%.9g,%.9g,%.9g) yaw_ne_rad=%.12g "
          "water_time_s=%.12g async_callback_s=%.12g water_minus_async_s=%.12g "
          "plant_time_s=%.12g clock=WaterSubsystem/GetWaveReferenceTime "
          "wave_origin_ne_m=(0,0) epoch_s=0 tile_xy=(%.0f,%.0f) "
          "run_origin_world_cm=(%.9g,%.9g,%.9g) "
          "NE=(-Y,X)*0.01 down=-Z*0.01 raw_center_up_m=%.12g "
          "longitudinal_slope=%.12g lateral_slope=%.12g "
          "cadence_s=1 tile_blend=0 physics_feedback=0"),
      *Ocean->GetName(), static_cast<int32>(Components.size()), Snapshot.Step,
      Position.X, Position.Y, Position.Z, Snapshot.PlantPositionNedM.X,
      Snapshot.PlantPositionNedM.Y, Snapshot.PlantPositionNedM.Z, TangentNedM.X,
      TangentNedM.Y, TangentNedM.Z, YawRad, WaveTimeS,
      Snapshot.AsyncCallbackTimeS, WaveTimeS - Snapshot.AsyncCallbackTimeS,
      Snapshot.PlantTimeS, CenterLwc.GetTile<double>().X,
      CenterLwc.GetTile<double>().Y, RunOriginWorldCm.X, RunOriginWorldCm.Y,
      RunOriginWorldCm.Z, Plane.center_height_up_m, Plane.longitudinal_slope,
      Plane.lateral_slope);

  std::array<double, 4> SurfaceUpRelativeToRunOriginM{};
  bool SurfaceValid = true;
  for (int32 Index = 0; Index < 4; ++Index) {
    const FVector& WorldPoint = WorldPoints[Index];
    const auto& Sample = Batch.samples[Index];
    FVector Normal;
    const double UnrealRawUpM =
        0.01 * Body->GetWaterWaves()->GetWaveHeightAtPosition(
                   WorldPoint, 0.0F, static_cast<float>(WaveTimeS), Normal);
    UE_LOG(LogTemp, Display,
           TEXT("UVD Otter water plane point: index=%d body_xy_m=(%.9g,%.9g) "
                "world_xy_cm=(%.12g,%.12g) wave_ne_m=(%.12g,%.12g) "
                "raw_up_m=%.12g ue_raw_up_m=%.12g raw_error_m=%.12g"),
           Index, PointsBodyM[Index].x(), PointsBodyM[Index].y(), WorldPoint.X,
           WorldPoint.Y, Sample.position_ne_m.x(), Sample.position_ne_m.y(),
           Sample.height_up_m, UnrealRawUpM,
           FMath::Abs(Sample.height_up_m - UnrealRawUpM));
    const auto Query = Body->TryQueryWaterInfoClosestToWorldLocation(
        WorldPoint, EWaterBodyQueryFlags::ComputeLocation |
                        EWaterBodyQueryFlags::ComputeDepth |
                        EWaterBodyQueryFlags::IncludeWaves);
    if (!Query.HasValue()) {
      SurfaceValid = false;
      UE_LOG(
          LogTemp, Warning,
          TEXT("UVD Otter water plane surface unavailable: index=%d error=%d"),
          Index, static_cast<int32>(Query.GetError()));
      continue;
    }
    const auto& Result = Query.GetValue();
    const auto& Info = Result.GetWaveInfo();
    const double MeanUpWorldM = 0.01 * Result.GetWaterPlaneLocation().Z;
    const double MeanUpRunM = MeanUpWorldM - 0.01 * RunOriginWorldCm.Z;
    const double AttenuatedUpM = Info.AttenuationFactor * Sample.height_up_m;
    const double QuerySurfaceUpWorldM =
        0.01 * Result.GetWaterSurfaceLocation().Z;
    const double ClockDeltaS =
        static_cast<double>(Info.ReferenceTime) - WaveTimeS;
    const bool Valid = !Result.IsInExclusionVolume() && ClockDeltaS == 0.0;
    SurfaceValid = SurfaceValid && Valid;
    SurfaceUpRelativeToRunOriginM[Index] = MeanUpRunM + AttenuatedUpM;
    UE_LOG(LogTemp, Display,
           TEXT("UVD Otter water plane surface: index=%d mean_up_world_m=%.12g "
                "mean_down_run_tangent_m=%.12g attenuation=%.9g depth_m=%.9g "
                "attenuated_up_m=%.12g ue_wave_up_m=%.12g "
                "cpp_surface_up_world_m=%.12g ue_surface_up_world_m=%.12g "
                "surface_error_m=%.12g query_time_s=%.12g "
                "query_clock_delta_s=%.12g "
                "excluded=%d valid=%d"),
           Index, MeanUpWorldM, -MeanUpRunM, Info.AttenuationFactor,
           0.01 * Result.GetWaterPlaneDepth(), AttenuatedUpM,
           0.01 * Info.Height, MeanUpWorldM + AttenuatedUpM,
           QuerySurfaceUpWorldM,
           FMath::Abs(MeanUpWorldM + AttenuatedUpM - QuerySurfaceUpWorldM),
           static_cast<double>(Info.ReferenceTime), ClockDeltaS,
           Result.IsInExclusionVolume(), Valid);
  }
  const auto SurfacePlane =
      SurfaceValid ? uvd::fit_local_water_plane(PointsBodyM,
                                                SurfaceUpRelativeToRunOriginM)
                   : std::nullopt;
  if (SurfacePlane) {
    UE_LOG(LogTemp, Display,
           TEXT("UVD Otter water plane absolute: center_up_run_tangent_m=%.12g "
                "center_down_run_tangent_m=%.12g longitudinal_slope=%.12g "
                "lateral_slope=%.12g mean_and_attenuation_included=1"),
           SurfacePlane->center_height_up_m, -SurfacePlane->center_height_up_m,
           SurfacePlane->longitudinal_slope, SurfacePlane->lateral_slope);
  } else {
    UE_LOG(
        LogTemp, Warning,
        TEXT("UVD Otter water plane absolute unavailable: check queries, "
             "exclusion or inconsistent clocks; raw plane remains separate"));
  }
}
