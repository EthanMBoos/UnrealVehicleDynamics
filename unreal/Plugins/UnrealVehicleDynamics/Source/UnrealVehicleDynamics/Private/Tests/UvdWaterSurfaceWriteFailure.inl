// Included beside the private runtime definition; no test hooks in game code.
#include "Misc/AutomationTest.h"
#include "UObject/UObjectIterator.h"

namespace {

struct FSurfaceFileFailure {
  int Writes = 0;
  int Flushes = 0;
  bool Closed = false;
};

class FFailingSurfaceFile final : public IFileHandle {
 public:
  explicit FFailingSurfaceFile(TSharedRef<FSurfaceFileFailure> InFailure)
      : Failure(InFailure) {}
  ~FFailingSurfaceFile() override { Failure->Closed = true; }
  int64 Tell() override { return 0; }
  bool Seek(int64) override { return false; }
  bool SeekFromEnd(int64) override { return false; }
  bool Read(uint8*, int64) override { return false; }
  bool ReadAt(uint8*, int64, int64) override { return false; }
  bool Write(const uint8*, int64) override {
    ++Failure->Writes;
    return false;
  }
  bool Flush(bool) override {
    ++Failure->Flushes;
    return true;
  }
  bool Truncate(int64) override { return false; }

 private:
  TSharedRef<FSurfaceFileFailure> Failure;
};

DEFINE_LATENT_AUTOMATION_COMMAND_ONE_PARAMETER(FCheckSurfaceClockUpdate,
                                               TFunction<bool()>, Check);
bool FCheckSurfaceClockUpdate::Update() { return Check(); }

}  // namespace

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FUvdWaterSurfaceWriteFailureTest,
                                 "Uvd.Waves.SurfaceCsvWriteFailure",
                                 EAutomationTestFlags::ClientContext |
                                     EAutomationTestFlags::EngineFilter)

bool FUvdWaterSurfaceWriteFailureTest::RunTest(const FString&) {
  UUvdVehicleComponent* Component = nullptr;
  for (TObjectIterator<UUvdVehicleComponent> It; It; ++It) {
    if (It->GetWorld() && It->GetWorld()->IsGameWorld() && It->Runtime &&
        It->Runtime->GerstnerWavePhysics) {
      Component = *It;
      break;
    }
  }
  if (!Component || !Component->Runtime->HasWaterSurfaceSnapshot ||
      !Component->Runtime->WaterSurfaceFile) {
    AddError(
        TEXT("Start an Otter Gerstner game with -UvdWaterSurfaceCsv; "
             "repeat with and without -UvdAlignWaveTime"));
    return false;
  }
  auto& Runtime = *Component->Runtime;
  const auto Failure = MakeShared<FSurfaceFileFailure>();
  Runtime.WaterSurfaceFile = MakeUnique<FFailingSurfaceFile>(Failure);
  AddExpectedError(TEXT("Could not write water surface CSV"),
                   EAutomationExpectedErrorFlags::Contains, 1);
  Component
      ->LogWaterSurfaceDiagnostics();  // Actual callback, actual WriteUtf8.
  TestEqual(TEXT("Exactly one failing write"), Failure->Writes, 1);
  TestTrue(TEXT("Failed writer closed"), Failure->Closed);
  TestEqual(TEXT("No flush after failure"), Failure->Flushes, 0);
  TestFalse(TEXT("CSV writer disabled"), Runtime.WaterSurfaceFile.IsValid());
  TestEqual(TEXT("Timer retained only for alignment"),
            Component->GetWorld()->GetTimerManager().IsTimerActive(
                Runtime.WaterSurfaceTimer),
            Runtime.AlignWaveTime);
  if (!Runtime.AlignWaveTime || HasAnyErrors()) {
    return !HasAnyErrors();
  }
  const uint64 BeforeStep = Runtime.LastOffsetMeasurementStep;
  const double Deadline = FPlatformTime::Seconds() + 5.0;
  const TWeakObjectPtr<UUvdVehicleComponent> WeakComponent(Component);
  AddCommand(new FCheckSurfaceClockUpdate([this, WeakComponent, BeforeStep,
                                           Deadline, Failure]() {
    UUvdVehicleComponent* Current = WeakComponent.Get();
    if (!Current || !Current->Runtime) {
      AddError(TEXT("Vehicle ended before clock-update check"));
      return true;
    }
    // Only the real game-thread timer can publish a new measurement here.
    auto& Active = *Current->Runtime;
    if (Active.LastOffsetMeasurementStep > BeforeStep &&
        Active.LastOffsetMeasurementStep != MAX_uint64) {
      FScopeLock Lock(&Active.WaterPlaneSnapshotMutex);
      TestTrue(TEXT("New measured offset is finite"),
               FMath::IsFinite(Active.MeasuredWaveTimeOffsetS));
      TestEqual(TEXT("Failed writer never retried"), Failure->Writes, 1);
      AddInfo(TEXT("Clock offset updated after CSV failure with no writer"));
      return true;
    }
    if (FPlatformTime::Seconds() >= Deadline) {
      AddError(TEXT("Clock offset stopped updating after CSV failure"));
      return true;
    }
    return false;
  }));
  return true;
}
