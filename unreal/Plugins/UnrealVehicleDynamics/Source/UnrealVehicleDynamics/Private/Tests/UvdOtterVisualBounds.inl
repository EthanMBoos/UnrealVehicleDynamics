// Development-only measurements/captures; never changes plant state or time.
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "GameFramework/PlayerController.h"
#include "Misc/AutomationTest.h"
#include "UObject/UObjectIterator.h"
#include "UnrealClient.h"

DEFINE_LATENT_AUTOMATION_COMMAND_ONE_PARAMETER(FCheckOtterVisualCapture,
                                               TFunction<bool()>, Check);
bool FCheckOtterVisualCapture::Update() { return Check(); }

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FUvdOtterVisualBoundsTest,
                                 "Uvd.Visuals.OtterPontoonBounds",
                                 EAutomationTestFlags::ClientContext |
                                     EAutomationTestFlags::EngineFilter)

bool FUvdOtterVisualBoundsTest::RunTest(const FString&) {
  UUvdVehicleComponent* Component = nullptr;
  for (TObjectIterator<UUvdVehicleComponent> It; It; ++It) {
    if (It->GetWorld() && It->GetWorld()->IsGameWorld() && It->Runtime &&
        It->Runtime->PlantType == EUvdPlantType::FossenOtter) {
      Component = *It;
      break;
    }
  }
  if (!Component) {
    AddError(TEXT("Start a nominal 80 kg Otter game for the mesh measurement"));
    return false;
  }
  const auto& Runtime = *Component->Runtime;
  TestTrue(TEXT("Nominal mass"),
           FMath::IsNearlyEqual(Runtime.OtterModel.total_mass_kg, 80.0, 1e-9));
  uvd::OtterState EquilibriumState;
  EquilibriumState.body = Runtime.InitialState;
  const auto Equilibrium = uvd::evaluate_fossen_otter(
      EquilibriumState, {}, Runtime.OtterEnvironment, Runtime.OtterModel);
  TestTrue(TEXT("Existing pose is a hydrostatic equilibrium"),
           Equilibrium.hydrostatic_wrench.force_body_N.norm() < 1e-8 &&
               Equilibrium.hydrostatic_wrench.moment_body_Nm.norm() < 1e-8);
  const auto& State = Runtime.InitialState;
  const auto Lla = uvd::geodetic_from_ned(Runtime.Origin, State.position_ned_m);
  const FVector Position =
      Runtime.Georeference->TransformLongitudeLatitudeHeightPositionToUnreal(
          FVector{Lla.longitude_deg, Lla.latitude_deg, Lla.ellipsoid_height_m});
  const FQuat Rotation = ToUnrealQuaternion(
      BodyToNedRotationToUnreal(State.q_body_to_ned.toRotationMatrix()));
  const FTransform EquilibriumTransform{Rotation, Position};
  const bool Legacy =
      FParse::Param(FCommandLine::Get(), TEXT("UvdLegacyPontoonVisual"));
  TInlineComponentArray<UStaticMeshComponent*> Parts(Component->GetOwner());
  int Pontoons = 0;
  for (UStaticMeshComponent* Part : Parts) {
    if (Part->GetFName() != TEXT("LeftPontoon") &&
        Part->GetFName() != TEXT("RightPontoon")) {
      if (Part->GetFName() == TEXT("OtterDeck")) {
        const FBox Deck =
            Part->CalcBounds(Part->GetRelativeTransform()).GetBox();
        TestTrue(TEXT("Deck geometry unchanged"),
                 Deck.Min.Equals(FVector{-85, -39.5, 18}, 1e-5) &&
                     Deck.Max.Equals(FVector{85, 39.5, 26}, 1e-5));
      }
      continue;
    }
    ++Pontoons;
    const auto Asset = Part->GetStaticMesh()->GetBoundingBox();
    TestTrue(TEXT("Actual engine cube bounds"),
             Asset.Min.Equals(FVector{-50, -50, -50}, 1e-5) &&
                 Asset.Max.Equals(FVector{50, 50, 50}, 1e-5));
    const FBox BodyBox =
        Part->CalcBounds(Part->GetRelativeTransform()).GetBox();
    const FBox WorldBox =
        Part->CalcBounds(Part->GetRelativeTransform() * EquilibriumTransform)
            .GetBox();
    const double Y = Part->GetRelativeLocation().Y;
    const double Keel =
        .01 *
        EquilibriumTransform.TransformPosition(FVector{0, Y, BodyBox.Min.Z}).Z;
    const double Top =
        .01 *
        EquilibriumTransform.TransformPosition(FVector{0, Y, BodyBox.Max.Z}).Z;
    TestTrue(TEXT("Preserved top/freeboard"),
             FMath::IsNearlyEqual(Top, .05981535157327329, 1e-6));
    TestTrue(TEXT("Expected keel depth"),
             FMath::IsNearlyEqual(
                 Keel, Legacy ? -.1352405687087893 : -.1951219512195122, 1e-6));
    TestTrue(TEXT("Preserved length/width/lateral station"),
             FMath::IsNearlyEqual(BodyBox.GetSize().X, 200.0, 1e-5) &&
                 FMath::IsNearlyEqual(BodyBox.GetSize().Y, 25.0, 1e-5) &&
                 FMath::IsNearlyEqual(FMath::Abs(Y), 39.5, 1e-5));
    TestEqual(TEXT("Visual cannot add collision forces"),
              Part->GetCollisionEnabled(), ECollisionEnabled::NoCollision);
    UE_LOG(LogTemp, Display,
           TEXT("UVD visual bounds: mode=%s part=%s "
                "asset_extent_cm=(%.12g,%.12g,%.12g) "
                "height_m=%.12g relative_z_m=%.12g body_top_m=%.12g "
                "mid_keel_up_m=%.12g mid_top_up_m=%.12g "
                "world_min_cm=(%.12g,%.12g,%.12g) "
                "world_max_cm=(%.12g,%.12g,%.12g)"),
           Legacy ? TEXT("legacy") : TEXT("calibrated"), *Part->GetName(),
           Asset.GetExtent().X, Asset.GetExtent().Y, Asset.GetExtent().Z,
           .01 * BodyBox.GetSize().Z, .01 * Part->GetRelativeLocation().Z,
           .01 * BodyBox.Max.Z, Keel, Top, WorldBox.Min.X, WorldBox.Min.Y,
           WorldBox.Min.Z, WorldBox.Max.X, WorldBox.Max.Y, WorldBox.Max.Z);
  }
  TestEqual(TEXT("Both pontoons measured"), Pontoons, 2);

  FString CaptureFolder;
  if (!FParse::Value(FCommandLine::Get(), TEXT("UvdVisualCaptureFolder="),
                     CaptureFolder) ||
      HasAnyErrors()) {
    return !HasAnyErrors();
  }
  // A fixed world-level camera is confined to this validation process. The
  // game camera and its boat attachment are untouched in normal runs.
  auto* Player = Component->GetWorld()->GetFirstPlayerController();
  auto* Camera = Component->GetWorld()->SpawnActor<ACameraActor>();
  if (!Player || !Camera) {
    AddError(TEXT("Capture needs a rendered game viewport"));
    return false;
  }
  IFileManager::Get().MakeDirectory(*CaptureFolder, true);
  Camera->GetCameraComponent()->SetFieldOfView(50.0F);
  const FVector Target = Position + FVector{0, 0, 8};
  const FVector Forward =
      FVector{Rotation.GetForwardVector().X, Rotation.GetForwardVector().Y, 0}
          .GetSafeNormal();
  const FVector Right =
      FVector{Rotation.GetRightVector().X, Rotation.GetRightVector().Y, 0}
          .GetSafeNormal();
  Player->SetViewTarget(Camera);
  const double Deadline = FPlatformTime::Seconds() + 30;
  AddCommand(new FCheckOtterVisualCapture([this, Camera, Target, Forward, Right,
                                           CaptureFolder, Deadline, Stage = 0,
                                           ReadyAt = 0.0]() mutable {
    if (FPlatformTime::Seconds() > Deadline) {
      AddError(TEXT("Viewport screenshot timed out"));
      return true;
    }
    const bool Front = Stage < 3;
    const FString Path = FPaths::Combine(
        CaptureFolder, Front ? TEXT("front.png") : TEXT("side.png"));
    if (Stage == 0 || Stage == 3) {
      const FVector Eye =
          Target + 300.0 * (Front ? Forward : Right) + FVector{0, 0, 30};
      Camera->SetActorLocationAndRotation(Eye, (Target - Eye).Rotation());
      ReadyAt = FPlatformTime::Seconds() + 1;
      ++Stage;
    } else if ((Stage == 1 || Stage == 4) &&
               FPlatformTime::Seconds() >= ReadyAt) {
      FScreenshotRequest::RequestScreenshot(Path, false, false);
      ++Stage;
    } else if ((Stage == 2 || Stage == 5) &&
               IFileManager::Get().FileSize(*Path) > 0) {
      AddInfo(FString::Printf(TEXT("Viewport captured: %s"), *Path));
      ++Stage;
    }
    return Stage == 6;
  }));
  return true;
}
