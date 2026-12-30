#include "CoreMinimal.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "CircuitElevation.h"
#include "CircuitLayout.h"
#include "TourCircuitSurvey.h"
#include "TourTrackRegistry.h"
#include "../Camera/TourChaseCamera.h"
#include "../Menu/TourCircuitDiagram.h"
#include "../TourDisplay.h"
#include "../TourRaceSession.h"
#include "../TourRoute.h"
#include "../Vehicle/Physics/TourBrakePlanner.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTrackRegistryTest, "UnrealTour.Track.Registry",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourTrackRegistryTest::RunTest(const FString&)
{
    // 1. Registry lookup, normalization & aliases.
    const TArray<FTourTrackDescriptor>& AllTracks = FTourTrackRegistry::All();
    TestTrue(TEXT("At least SilverstoneGP is registered"), AllTracks.Num() >= 1);
    const TArray<const FTourTrackDescriptor*> MenuList = FTourTrackRegistry::MenuTracks();
    TestTrue(TEXT("Menu tracks non-empty"), MenuList.Num() >= 1);

    const FTourTrackDescriptor* ByExact = FTourTrackRegistry::Find(TEXT("silverstone-2024-gp"));
    const FTourTrackDescriptor* ByAlias = FTourTrackRegistry::Find(TEXT("SILVERSTONE"));
    const FTourTrackDescriptor* ByShort = FTourTrackRegistry::Find(TEXT("ss"));
    const FTourTrackDescriptor* Unknown = FTourTrackRegistry::Find(TEXT("nonexistent-circuit"));
    TestNotNull(TEXT("Find by exact TrackId"), ByExact);
    TestEqual(TEXT("Find by alias matches exact"), ByAlias, ByExact);
    TestEqual(TEXT("Find by short alias matches exact"), ByShort, ByExact);
    TestNull(TEXT("Unknown circuit returns null"), Unknown);
    TestEqual(TEXT("ById(SilverstoneGP)"), &FTourTrackRegistry::ById(ETourCircuitId::SilverstoneGP), ByExact);

    // 2. 100% Silverstone parity against legacy TourCircuit::FLayout.
    const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey =
        FTourTrackRegistry::GetSurvey(ETourCircuitId::SilverstoneGP);
    const TourCircuit::FLayout Legacy;
    TestEqual(TEXT("Sample count parity"), Survey->NumSamples(), TourCircuit::Samples);
    TestEqual(TEXT("Bend count parity"), Survey->Bends.Num(), Legacy.Bends.Num());
    TestTrue(TEXT("Silverstone P2 has 3D elevation variation"), Survey->HasElevationVariation());
    const double ReliefM = (Survey->MaxZCm - Survey->MinZCm) * 0.01;
    TestTrue(TEXT("Silverstone P2 FIA vertical relief in 11-15 m range"), ReliefM >= 11.0 && ReliefM <= 15.0);
    TestTrue(TEXT("Silverstone P2 MinZ parity with Legacy bounds"), FMath::IsNearlyEqual(Survey->MinZCm, Legacy.Bounds.Min.Z, 1.e-6));
    TestTrue(TEXT("Silverstone P2 MaxZ parity with Legacy bounds"), FMath::IsNearlyEqual(Survey->MaxZCm, Legacy.Bounds.Max.Z, 1.e-6));
    TestTrue(TEXT("Silverstone fall-out floor matches MinZ - 600 cm"),
        FMath::IsNearlyEqual(Survey->FallOutFloorZCm(), Survey->MinZCm - 600.0, 1.e-6));

    for (int32 I = 0; I < TourCircuit::Samples; I += 37)
    {
        TestTrue(TEXT("Centerline point parity"), Survey->At(I).Equals(Legacy.At(I), 1.e-6));
        TestTrue(TEXT("Half-width parity"), FMath::IsNearlyEqual(Survey->Width(I), Legacy.Width(I), 1.e-6));
        TestTrue(TEXT("Left wall parity"), FMath::IsNearlyEqual(Survey->Wall(I, 0), Legacy.Wall(I, 0), 1.e-6));
        TestTrue(TEXT("Right wall parity"), FMath::IsNearlyEqual(Survey->Wall(I, 1), Legacy.Wall(I, 1), 1.e-6));
    }

    const FTransform GridTx = Survey->TransformAtStationCm(0.0, 0.0, 51.0);
    TestTrue(TEXT("Silverstone grid origin parity"), GridTx.GetLocation().Equals(FVector(0.0, -ATourTrack::Radius, 51.0), 0.1));
    TestTrue(TEXT("Silverstone grid heading parity"), GridTx.GetRotation().Rotator().Equals(FRotator::ZeroRotator, 0.05));

    // Kerb rumble parity with FTourChaseCamera::KerbAt.
    const auto& Bend0 = Legacy.Bends[0];
    const double MidStation = 0.5 * (Bend0.Entry + Bend0.Exit);
    const double HalfW = Legacy.Width(Legacy.Sample(MidStation));
    const double InsideProbe = HalfW + 51.5;
    TestTrue(TEXT("Kerb rumble parity on bend"),
        FMath::IsNearlyEqual(Survey->KerbRumbleAt(MidStation, InsideProbe, HalfW),
            FTourChaseCamera::KerbAt(MidStation, InsideProbe, HalfW), 1.e-9));
    TestEqual(TEXT("Zero kerb on grid straight"), Survey->KerbRumbleAt(0.0, InsideProbe, HalfW), 0.0);

    // 3D elevation fallback grid parity for Silverstone P2.
    bool bCovered = false;
    const double InsideH = Survey->FallbackHeightM(48000.0, 0.0, bCovered);
    const double ExpectedInsideH = TourCircuit::FallbackGroundHeightCm(48000.0, 0.0) * 0.01;
    TestTrue(TEXT("Inside Silverstone 3D fallback bounds"), bCovered && FMath::IsNearlyEqual(InsideH, ExpectedInsideH, 0.25));
    const double OutsideH = Survey->FallbackHeightM(400000.0, 0.0, bCovered);
    TestTrue(TEXT("Outside Silverstone 3D fallback bounds"), !bCovered && OutsideH < Survey->FallOutFloorZCm() * 0.01);

    // Dynamic sector configuration & minimap diagram parity.
    FTourTelemetry Tel;
    TestEqual(TEXT("Default SplitOne"), Tel.GetSplitOne(), FTourTelemetry::SplitOne);
    TestEqual(TEXT("Default SplitTwo"), Tel.GetSplitTwo(), FTourTelemetry::SplitTwo);
    Tel.ConfigureSectorFractions(2210.0 / 7004.0, 5180.0 / 7004.0);
    TestEqual(TEXT("Spa Sector 1 bin"), Tel.GetSplitOne(), 189);
    TestEqual(TEXT("Spa Sector 2 bin"), Tel.GetSplitTwo(), 444);

    const TArray<FVector2D>& DefaultDiag = TourMenu::DiagramPoints();
    const TArray<FVector2D>& ExplicitDiag = TourMenu::DiagramPoints(ETourCircuitId::SilverstoneGP);
    TestEqual(TEXT("Diagram point count parity"), ExplicitDiag.Num(), DefaultDiag.Num());
    TestTrue(TEXT("Diagram points non-empty"), ExplicitDiag.Num() > 100);

    // 3. SuzukaGP registration, aliases, Figure-8 metadata, sectors & minimap bridge-break.
    TestTrue(TEXT("All 3 circuits registered (Silverstone, Spa, Suzuka)"), AllTracks.Num() >= 3);
    TestTrue(TEXT("All 3 circuits exposed in Menu"), MenuList.Num() >= 3);
    const FTourTrackDescriptor* SuzukaExact = FTourTrackRegistry::Find(TEXT("suzuka-gp"));
    const FTourTrackDescriptor* SuzukaShort = FTourTrackRegistry::Find(TEXT("Suzuka"));
    const FTourTrackDescriptor* SuzukaIntl = FTourTrackRegistry::Find(TEXT("suzuka-international"));
    const FTourTrackDescriptor* SuzukaJp = FTourTrackRegistry::Find(TEXT("jp"));
    TestNotNull(TEXT("Suzuka found by exact TrackId"), SuzukaExact);
    TestEqual(TEXT("Suzuka alias matches exact"), SuzukaShort, SuzukaExact);
    TestEqual(TEXT("Suzuka international alias matches exact"), SuzukaIntl, SuzukaExact);
    TestEqual(TEXT("Suzuka jp alias matches exact"), SuzukaJp, SuzukaExact);
    TestEqual(TEXT("ById(SuzukaGP)"), &FTourTrackRegistry::ById(ETourCircuitId::SuzukaGP), SuzukaExact);
    if (SuzukaExact)
    {
        TestEqual(TEXT("Suzuka country JAPAN"), FString(SuzukaExact->CountryTag), FString(TEXT("JAPAN")));
        TestEqual(TEXT("Suzuka direction Figure-8"), FString(SuzukaExact->Direction), FString(TEXT("Figure-8")));
        TestEqual(TEXT("Suzuka corner count 18"), SuzukaExact->CornerCount, 18);
        TestTrue(TEXT("Suzuka length 5807 m"), FMath::IsNearlyEqual(SuzukaExact->LengthM, 5807.0, 0.5));
        TestEqual(TEXT("Suzuka 6 corner highlights"), SuzukaExact->Highlights.Num(), 6);
    }
    const TSharedRef<const TourCircuit::FTourCircuitSurvey> SuzukaSurvey =
        FTourTrackRegistry::GetSurvey(ETourCircuitId::SuzukaGP);
    TestEqual(TEXT("Suzuka 2904 uniform samples"), SuzukaSurvey->NumSamples(), 2904);
    TestEqual(TEXT("Suzuka 18 FIA corners"), SuzukaSurvey->Bends.Num(), 18);
    TestTrue(TEXT("Suzuka 5807 m surveyed length"), FMath::Abs(SuzukaSurvey->LengthCm - 580700.0) < 100.0);
    TestTrue(TEXT("Suzuka Crossover active with >= 620 cm soffit clearance"),
        SuzukaSurvey->Crossover.bActive && SuzukaSurvey->Crossover.BridgeSoffitClearanceCm >= 620.0);
    const TArray<FVector2D>& SuzukaDiag = TourMenu::DiagramPoints(ETourCircuitId::SuzukaGP);
    TestTrue(TEXT("Suzuka Figure-8 diagram high-res (>1000 pts)"), SuzukaDiag.Num() > 1000);
    int32 BrgFirst = 0, BrgLast = 0;
    // 4. MonzaGP registration, aliases, Italian Tricolore kerbs, Sopraelevata isolation & -90 deg diagram.
    TestTrue(TEXT("All 4 circuits registered (Silverstone, Spa, Suzuka, Monza)"), AllTracks.Num() >= 4);
    TestTrue(TEXT("All 4 circuits exposed in Menu"), MenuList.Num() >= 4);
    const FTourTrackDescriptor* MonzaExact = FTourTrackRegistry::Find(TEXT("monza-gp"));
    const FTourTrackDescriptor* MonzaShort = FTourTrackRegistry::Find(TEXT("Monza"));
    const FTourTrackDescriptor* MonzaIt = FTourTrackRegistry::Find(TEXT("it"));
    TestNotNull(TEXT("Monza found by exact TrackId"), MonzaExact);
    TestEqual(TEXT("Monza alias matches exact"), MonzaShort, MonzaExact);
    TestEqual(TEXT("Monza it alias matches exact"), MonzaIt, MonzaExact);
    TestEqual(TEXT("ById(MonzaGP)"), &FTourTrackRegistry::ById(ETourCircuitId::MonzaGP), MonzaExact);
    if (MonzaExact)
    {
        TestEqual(TEXT("Monza DisplayName"), FString(MonzaExact->DisplayName), FString(TEXT("Autodromo Nazionale Monza")));
        TestEqual(TEXT("Monza ShortName"), FString(MonzaExact->ShortName), FString(TEXT("Monza GP")));
        TestEqual(TEXT("Monza country ITALY"), FString(MonzaExact->CountryTag), FString(TEXT("ITALY")));
        TestEqual(TEXT("Monza corner count 11"), MonzaExact->CornerCount, 11);
        TestTrue(TEXT("Monza length 5793 m"), FMath::IsNearlyEqual(MonzaExact->LengthM, 5793.0, 1.0));
        TestEqual(TEXT("Monza DiagramRotationDeg == -90.0"), MonzaExact->DiagramRotationDeg, -90.0);
        TestEqual(TEXT("Monza 6 corner highlights"), MonzaExact->Highlights.Num(), 6);
        TestEqual(TEXT("Monza Tricolore StripeColorCount == 3"), MonzaExact->KerbStyle.StripeColorCount, 3);
        TestTrue(TEXT("Monza DriveShadowDistanceCm == 27000"),
            FMath::IsNearlyEqual(MonzaExact->Atmosphere.DriveShadowDistanceCm, 27000.0f, 1.0f));
    }
    const TSharedRef<const TourCircuit::FTourCircuitSurvey> MonzaSurvey =
        FTourTrackRegistry::GetSurvey(ETourCircuitId::MonzaGP);
    TestEqual(TEXT("Monza 2897 uniform samples"), MonzaSurvey->NumSamples(), 2897);
    TestEqual(TEXT("Monza 11 FIA corners"), MonzaSurvey->Bends.Num(), 11);
    TestTrue(TEXT("Monza 5793 m surveyed length"), FMath::Abs(MonzaSurvey->LengthCm - 579300.0) < 100.0);
    TestFalse(TEXT("Monza Crossover.bActive == false"), MonzaSurvey->Crossover.bActive);
    TestEqual(TEXT("Monza OverheadStructures populated (Sopraelevata)"), MonzaSurvey->OverheadStructures.Num(), 1);
    TestTrue(TEXT("Monza AcousticZones populated (Sopraelevata + PitWall)"), MonzaSurvey->AcousticZones.Num() >= 2);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTrackElevation3DTest, "UnrealTour.Track.Elevation3D",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourTrackElevation3DTest::RunTest(const FString&)
{
    // Build a synthetic 3D closed loop with -100 m to +100 m elevation profile and banking.
    constexpr int32 N = 400;
    constexpr double RxCm = 80000.0; // 800 m semi-major axis
    constexpr double RyCm = 50000.0; // 500 m semi-minor axis
    constexpr double AmpZCm = 10000.0; // +/- 100 m (200 m total span)
    constexpr double BankRad = FMath::DegreesToRadians(5.0);

    TArray<TourCircuit::FSurveyRow3D> Rows;
    Rows.Reserve(N);
    for (int32 I = 0; I < N; ++I)
    {
        const double Theta = (2.0 * UE_DOUBLE_PI * double(I)) / double(N);
        TourCircuit::FSurveyRow3D R;
        R.X = RxCm * FMath::Cos(Theta);
        R.Y = RyCm * FMath::Sin(Theta);
        // Smooth periodic -100 m .. +100 m vertical wave (zero at I=0, +100 m at I=N/4, -100 m at I=3N/4).
        R.Z = AmpZCm * FMath::Sin(Theta);
        R.HalfWidth = 650.0;
        R.LeftWall = 1400.0;
        R.RightWall = 1400.0;
        R.CamberRad = BankRad;
        Rows.Add(R);
    }

    TSharedRef<TourCircuit::FTourCircuitSurvey> Survey = MakeShared<TourCircuit::FTourCircuitSurvey>();
    Survey->BuildFromRows(Rows, {});
    Survey->bHasFlatFallbackGround = false;
    Survey->OutOfWorldDropMarginCm = 600.0;

    // Populate a coarse 3D elevation fallback grid covering the synthetic track.
    Survey->ElevationFallback.BoundsCm = FBox2D(FVector2D(-100000.0, -70000.0), FVector2D(100000.0, 70000.0));
    Survey->ElevationFallback.CellCm = 20000.0;
    Survey->ElevationFallback.NX = 11;
    Survey->ElevationFallback.NY = 8;
    Survey->ElevationFallback.HeightsCm.SetNum(11 * 8);
    for (int32 Y = 0; Y < 8; ++Y)
    {
        for (int32 X = 0; X < 11; ++X)
        {
            const double WorldY = -70000.0 + Y * 20000.0;
            Survey->ElevationFallback.HeightsCm[Y * 11 + X] = float(FMath::Clamp(WorldY / RyCm, -1.0, 1.0) * AmpZCm);
        }
    }

    // 1. Elevation bounds & track-relative fall-out floor (-100 m valley must NOT trigger kill switch).
    TestTrue(TEXT("Survey detects 3D elevation"), Survey->HasElevationVariation());
    TestTrue(TEXT("MinZ near -100 m"), FMath::IsNearlyEqual(Survey->MinZCm, -10000.0, 50.0));
    TestTrue(TEXT("MaxZ near +100 m"), FMath::IsNearlyEqual(Survey->MaxZCm, +10000.0, 50.0));
    TestTrue(TEXT("Track-relative floor is MinZ - 600 cm"),
        FMath::IsNearlyEqual(Survey->FallOutFloorZCm(), Survey->MinZCm - 600.0, 1.e-3));

    TourDrive::FRoute Route;
    Route.InitFromSurvey(Survey);
    TestTrue(TEXT("Route preserves 3D elevation"), Route.HasNonZeroElevation());
    TestTrue(TEXT("Car at -100 m is safely above track-relative kill floor"), -10000.0 > Route.FallOutFloorZCm());
    TestTrue(TEXT("Car at -108 m triggers track-relative kill floor"), -10800.0 < Route.FallOutFloorZCm());
    TestTrue(TEXT("3D fallback height grid returns non-flat elevation"), [&]()
    {
        bool bCov = false;
        const double HPos = Survey->FallbackHeightM(0.0, 50000.0, bCov);
        const bool bOkPos = bCov && FMath::IsNearlyEqual(HPos, 100.0, 2.0);
        const double HNeg = Survey->FallbackHeightM(0.0, -50000.0, bCov);
        const bool bOkNeg = bCov && FMath::IsNearlyEqual(HNeg, -100.0, 2.0);
        return bOkPos && bOkNeg;
    }());

    // 2. 3D ComputeGridTransform on a pitched uphill + banked surface (Station = 0 has max positive grade).
    TourRace::FGridSlotSpec Slot;
    Slot.StationOffsetM = 0.0;
    Slot.LateralOffsetM = 2.0; // +2 m right on +5 deg banked road
    const FTransform GridTx = TourRace::ComputeGridTransform(Route, Slot, 51.0);
    const double ExpectedGrade = Route.GradeAt(0.0);
    const double ExpectedPitchDeg = FMath::RadiansToDegrees(FMath::Atan(ExpectedGrade));
    const FVector Fwd = GridTx.GetRotation().GetForwardVector();
    const FVector Up = GridTx.GetRotation().GetUpVector();
    TestTrue(TEXT("Uphill grade is significant (> 10%)"), ExpectedGrade > 0.10);
    TestTrue(TEXT("Grid forward vector pitches upward with slope"),
        FMath::IsNearlyEqual(FMath::RadiansToDegrees(FMath::Asin(Fwd.Z)), ExpectedPitchDeg, 0.5));
    TestTrue(TEXT("Grid surface normal is unit and perpendicular to forward"),
        Up.IsNormalized() && FMath::Abs(Fwd | Up) < 1.e-4);
    TestTrue(TEXT("Grid roll reflects 5 deg camber"),
        FMath::Abs(GridTx.GetRotation().Rotator().Roll - 5.0) < 0.75);
    // Lateral +200 cm on a +5 deg right-banked surface lowers Z by ~200*sin(5 deg) ≈ 17.4 cm relative to 51*cos(5 deg).
    const double ExpectedZCm = Route.ElevationAt(0.0) - 200.0 * FMath::Sin(BankRad) + 51.0 * FMath::Cos(BankRad);
    TestTrue(TEXT("Grid Z matches 3D surface + camber + normal clearance"),
        FMath::IsNearlyEqual(GridTx.GetLocation().Z, ExpectedZCm, 3.0));

    // 3. TourBrakePlanner grade-aware hook: zero change on flat, physical shift on uphill vs downhill.
    TArray<FVector2D> LoopPts;
    TArray<double> AbsCurv;
    TArray<double> ZeroGrades, UphillGrades, DownhillGrades;
    constexpr int32 M = 120;
    LoopPts.Reserve(M);
    AbsCurv.SetNumZeroed(M);
    ZeroGrades.Init(0.0, M);
    UphillGrades.Init(0.12, M);
    DownhillGrades.Init(-0.12, M);
    for (int32 I = 0; I < M; ++I)
    {
        const double Ang = (2.0 * UE_DOUBLE_PI * I) / M;
        LoopPts.Add(FVector2D(300.0 * FMath::Cos(Ang), 120.0 * FMath::Sin(Ang)));
        // Sharp hairpin at I = M/2
        AbsCurv[I] = (I >= M / 2 - 4 && I <= M / 2 + 4) ? (1.0 / 25.0) : 0.001;
    }
    const TourBrakePlanner::FBrakeEnvelope Env = TourBrakePlanner::FBrakeEnvelope::GT3Race();
    const TourBrakePlanner::FSpeedProfileConfig Cfg;
    auto DriveFn = [](double V) { return FMath::Min(14000.0, 420000.0 / FMath::Max(1.0, V)); };
    auto ResFn = [](double V) { return 200.0 + 0.6 * V * V; };

    TArray<double> SpdNull, AccNull, SpdZero, AccZero, SpdUp, AccUp, SpdDown, AccDown;
    TourBrakePlanner::SolveSpeedProfile(LoopPts, AbsCurv, Env, Cfg, DriveFn, ResFn, 80.0, SpdNull, AccNull);
    TourBrakePlanner::SolveSpeedProfile(LoopPts, AbsCurv, Env, Cfg, DriveFn, ResFn, 80.0, SpdZero, AccZero, &ZeroGrades);
    TourBrakePlanner::SolveSpeedProfile(LoopPts, AbsCurv, Env, Cfg, DriveFn, ResFn, 80.0, SpdUp, AccUp, &UphillGrades);
    TourBrakePlanner::SolveSpeedProfile(LoopPts, AbsCurv, Env, Cfg, DriveFn, ResFn, 80.0, SpdDown, AccDown, &DownhillGrades);

    double MaxFlatDiff = 0.0;
    for (int32 I = 0; I < M; ++I)
        MaxFlatDiff = FMath::Max(MaxFlatDiff, FMath::Abs(SpdNull[I] - SpdZero[I]));
    TestTrue(TEXT("Zero-grade profile matches flat nullptr profile"), MaxFlatDiff < 1.e-6);

    // Braking approach before the hairpin (I = M/2 - 8): downhill must slow earlier (lower speed) than uphill.
    const int32 BrakeProbeIdx = M / 2 - 8;
    TestTrue(TEXT("Downhill approach brakes earlier than uphill"),
        SpdDown[BrakeProbeIdx] < SpdUp[BrakeProbeIdx] - 0.5);

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourWave0SharedContractTest, "UnrealTour.Track.Wave0SharedContract",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourWave0SharedContractTest::RunTest(const FString&)
{
    using namespace TourCircuit;

    // 1. Append-only ETourCircuitId preserves 0/1/2 indices and reserves MonzaGP = 3.
    TestEqual(TEXT("SilverstoneGP == 0"), static_cast<uint8>(ETourCircuitId::SilverstoneGP), static_cast<uint8>(0));
    TestEqual(TEXT("SpaFrancorchamps == 1"), static_cast<uint8>(ETourCircuitId::SpaFrancorchamps), static_cast<uint8>(1));
    TestEqual(TEXT("SuzukaGP == 2"), static_cast<uint8>(ETourCircuitId::SuzukaGP), static_cast<uint8>(2));
    TestEqual(TEXT("MonzaGP == 3"), static_cast<uint8>(ETourCircuitId::MonzaGP), static_cast<uint8>(3));
    TestEqual(TEXT("ETourCircuitId::Count == 4"), static_cast<uint8>(ETourCircuitId::Count), static_cast<uint8>(4));

    // Existing 3 tracks stay registered with neutral Wave 0 defaults (bit-identical behavior);
    // MonzaGP (index 3) uses Wave 0 extensions (DiagramRotationDeg=-90, Tricolore StripeColorCount=3, Lombardy Noon tint).
    const TArray<FTourTrackDescriptor>& AllTracks = FTourTrackRegistry::All();
    TestEqual(TEXT("All 4 circuits registered"), AllTracks.Num(), 4);
    for (int32 Idx = 0; Idx < 3; ++Idx)
    {
        const FTourTrackDescriptor& Desc = AllTracks[Idx];
        TestEqual(TEXT("Existing track DiagramRotationDeg defaults to 0.0"), Desc.DiagramRotationDeg, 0.0);
        TestFalse(TEXT("Existing track bOverrideNoonTints defaults false"), Desc.Atmosphere.bOverrideNoonTints);
        TestFalse(TEXT("Existing track bOverrideLowerHemisphereTint defaults false"), Desc.Atmosphere.bOverrideLowerHemisphereTint);
        TestEqual(TEXT("Existing track OnTrackExposureBiasOffset defaults 0.0"), Desc.Atmosphere.OnTrackExposureBiasOffset, 0.0f);
        if (Idx == 0)
        {
            TestTrue(TEXT("Silverstone OnTrackAutoExposureSpeedUp defaults 2.5"),
                FMath::IsNearlyEqual(Desc.Atmosphere.OnTrackAutoExposureSpeedUp, 2.5f, 1.e-6f));
            TestTrue(TEXT("Silverstone OnTrackAutoExposureSpeedDown defaults 1.2"),
                FMath::IsNearlyEqual(Desc.Atmosphere.OnTrackAutoExposureSpeedDown, 1.2f, 1.e-6f));
        }
        else
        {
            TestTrue(TEXT("Calibrated circuit OnTrackAutoExposureSpeedUp within [1.5, 2.5]"),
                Desc.Atmosphere.OnTrackAutoExposureSpeedUp >= 1.5f && Desc.Atmosphere.OnTrackAutoExposureSpeedUp <= 2.5f);
            TestTrue(TEXT("Calibrated circuit OnTrackAutoExposureSpeedDown within [0.8, 1.2]"),
                Desc.Atmosphere.OnTrackAutoExposureSpeedDown >= 0.8f && Desc.Atmosphere.OnTrackAutoExposureSpeedDown <= 1.2f);
        }
        TestEqual(TEXT("Existing track KerbStyle StripeColorCount defaults 2"), Desc.KerbStyle.StripeColorCount, 2);
    }

    // 2. KerbEnvelopeAt multi-bend Max-wrap & periodic S/F wrap (P0 fix for back-to-back chicanes).
    FTourCircuitSurvey Survey;
    Survey.LengthCm = 100000.0; // 1000 m closed loop
    Survey.KerbStyle.WidthCm = 103.0;
    Survey.KerbStyle.StripeColorCount = 3;
    Survey.KerbStyle.PrimaryColor = FLinearColor(0.02f, 0.36f, 0.11f);   // Verde
    Survey.KerbStyle.SecondaryColor = FLinearColor(0.86f, 0.86f, 0.84f); // Bianco
    Survey.KerbStyle.TertiaryColor = FLinearColor(0.64f, 0.03f, 0.02f);  // Rosso
    TestEqual(TEXT("FKerbStyle supports 3-stripe Tricolore"), Survey.KerbStyle.StripeColorCount, 3);

    // Back-to-back chicane: Bend 1 (right turn, outer exit kerb on LEFT extending to 15000 + 1650 + 800 = 17450 cm)
    // immediately followed by Bend 2 (left turn, inner apex kerb on LEFT active at [15500 + 600 .. 20500 - 600]).
    FBendSpec Chicane1;
    Chicane1.Name = FName(TEXT("ChicaneT1"));
    Chicane1.EntryCm = 10000.0;
    Chicane1.ExitCm = 15000.0;
    Chicane1.SignedAngleRad = +1.2; // Right turn -> outer exit kerb on LEFT (-Lat)
    Chicane1.bHasInnerKerb = true;
    Chicane1.bHasOuterKerb = true;

    FBendSpec Chicane2;
    Chicane2.Name = FName(TEXT("ChicaneT2"));
    Chicane2.EntryCm = 15500.0;
    Chicane2.ExitCm = 20500.0;
    Chicane2.SignedAngleRad = -1.2; // Left turn -> inner apex kerb on LEFT (-Lat)
    Chicane2.bHasInnerKerb = true;
    Chicane2.bHasOuterKerb = true;

    // Final corner whose outer exit kerb wraps across S/F (LengthCm = 100000 -> +1650 cm).
    FBendSpec FinalCorner;
    FinalCorner.Name = FName(TEXT("ParabolicaWrap"));
    FinalCorner.EntryCm = 95500.0;
    FinalCorner.ExitCm = 99400.0;
    FinalCorner.SignedAngleRad = +1.4; // Right turn -> outer exit kerb on LEFT (-Lat) wraps past 100000 cm
    FinalCorner.bHasInnerKerb = true;
    FinalCorner.bHasOuterKerb = true;

    Survey.Bends = {Chicane1, Chicane2, FinalCorner};

    const double HalfW = 600.0;
    const double LeftKerbLat = -(HalfW + 50.0);

    // At 17050 cm on the LEFT side, Chicane1 outer exit tail is decaying (< 0.5) while Chicane2 inner apex is 1.0.
    const double OverlapEnv = Survey.KerbEnvelopeAt(17050.0, LeftKerbLat, HalfW);
    TestTrue(FString::Printf(TEXT("KerbEnvelopeAt takes Max across overlapping chicane bends (got %.4f, expected 1.0)"), OverlapEnv),
        FMath::IsNearlyEqual(OverlapEnv, 1.0, 1.e-6));

    // Periodic wrap past LengthCm: station +500 cm and station -500 cm both resolve FinalCorner's wrapped outer exit kerb.
    const double WrappedPosEnv = Survey.KerbEnvelopeAt(500.0, LeftKerbLat, HalfW);
    const double WrappedNegEnv = Survey.KerbEnvelopeAt(-500.0, LeftKerbLat, HalfW);
    TestTrue(FString::Printf(TEXT("KerbEnvelopeAt wraps across S/F at +500 cm (got %.4f > 0.99)"), WrappedPosEnv),
        WrappedPosEnv > 0.99);
    TestTrue(FString::Printf(TEXT("KerbEnvelopeAt wraps negative station -500 cm (got %.4f > 0.99)"), WrappedNegEnv),
        WrappedNegEnv > 0.99);
    TestEqual(TEXT("KerbEnvelopeAt returns 0.0 inside asphalt"), Survey.KerbEnvelopeAt(17050.0, -HalfW + 10.0, HalfW), 0.0);

    // 3. Decoupled OverheadStructures & AcousticZones never activate drivable Figure-8 FCrossoverZone.
    FOverheadStructureZone Viaduct;
    Viaduct.StartM = 3420.0;
    Viaduct.EndM = 3465.0;
    Viaduct.SoffitZCm = 610.0;
    Viaduct.DeckThicknessCm = 140.0;
    Viaduct.PierClearanceCm = 350.0;
    Viaduct.AabbCm = FBox(FVector(-2000.0, -2000.0, 0.0), FVector(2000.0, 2000.0, 750.0));
    Survey.OverheadStructures.Add(Viaduct);

    FAcousticZone UnderpassAudio;
    UnderpassAudio.StartM = 3420.0;
    UnderpassAudio.EndM = 3465.0;
    UnderpassAudio.Kind = EAcousticZoneKind::UnderpassBridge;
    UnderpassAudio.WallSide = 0;
    UnderpassAudio.ReverbBoost = 0.65f;
    UnderpassAudio.MaxSlapDistM = 18.0f;
    UnderpassAudio.ForcedWallDistM = 7.5f;
    Survey.AcousticZones.Add(UnderpassAudio);

    TestFalse(TEXT("Populating OverheadStructures/AcousticZones keeps FCrossoverZone inactive"), Survey.Crossover.bActive);
    TestEqual(TEXT("OverheadStructures populated"), Survey.OverheadStructures.Num(), 1);
    TestEqual(TEXT("AcousticZones populated"), Survey.AcousticZones.Num(), 1);
    TestEqual(TEXT("AcousticZone default AttackSec"), UnderpassAudio.AttackSec, 0.05f);
    TestEqual(TEXT("AcousticZone default ReleaseSec"), UnderpassAudio.ReleaseSec, 0.10f);

    return true;
}
#endif
