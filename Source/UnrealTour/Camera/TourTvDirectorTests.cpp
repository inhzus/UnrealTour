#include "TourTvDirector.h"
#include "TourTvCameraRigs.h"
#include "TourChaseCamera.h"
#include "../Audio/TourAudioSpatial.h"
#include "../Track/TourTrackRegistry.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

namespace TourTvDirectorTestsInternal
{
    inline FTourTvCarSnapshot MakeCarOnSurvey(
        const TourCircuit::FTourCircuitSurvey& Survey,
        int32 CarIndex,
        double StationM,
        double LateralM,
        double SpeedMps,
        TourRace::ERacecraftState RcState = TourRace::ERacecraftState::FreeAir)
    {
        const double LenM = Survey.LengthCm * 0.01;
        double WrappedM = FMath::Fmod(StationM, LenM);
        if (WrappedM < 0.0) WrappedM += LenM;

        const FTransform Tx = Survey.TransformAtStationCm(WrappedM * 100.0, LateralM * 100.0, 51.0);
        const FVector Fwd = Tx.GetRotation().GetForwardVector();

        FTourTvCarSnapshot Snap;
        Snap.CarIndex = CarIndex;
        Snap.WorldPosCm = Tx.GetLocation();
        Snap.WorldForward = Fwd;
        Snap.WorldVelMps = Fwd * SpeedMps;
        Snap.StationM = WrappedM;
        Snap.LateralM = LateralM;
        Snap.SpeedMps = SpeedMps;
        Snap.RoofHeightM = 1.25;
        Snap.RacecraftState = RcState;
        return Snap;
    }

    inline bool IsStrictlyAsciiEnglish(const FString& Text)
    {
        for (const TCHAR Ch : Text)
        {
            if (uint32(Ch) > 127U)
            {
                return false;
            }
        }
        return true;
    }

    inline TSharedRef<TourCircuit::FTourCircuitSurvey> BuildSyntheticTestCircuit()
    {
        TSharedRef<TourCircuit::FTourCircuitSurvey> Survey = MakeShared<TourCircuit::FTourCircuitSurvey>();
        constexpr int32 N = 1900; // ~3800 m closed circuit
        TArray<TourCircuit::FSurveyRow3D> Rows;
        Rows.Reserve(N);

        const double RxCm = 70000.0;
        const double RyCm = 48000.0;
        for (int32 I = 0; I < N; ++I)
        {
            const double T = (2.0 * UE_DOUBLE_PI * double(I)) / double(N);
            // Add S-bend harmonic modulation so procedural generator exercises S-bends, hairpins, and straights.
            const double X = RxCm * FMath::Cos(T) + 7500.0 * FMath::Sin(3.0 * T);
            const double Y = RyCm * FMath::Sin(T) + 5200.0 * FMath::Cos(2.0 * T);
            const double Z = 600.0 * FMath::Sin(T) + 250.0 * FMath::Cos(2.0 * T);

            TourCircuit::FSurveyRow3D R;
            R.X = X;
            R.Y = Y;
            R.Z = Z;
            R.HalfWidth = 720.0;
            R.LeftWall = 1450.0;
            R.RightWall = 1450.0;
            R.CamberRad = 0.0;
            Rows.Add(R);
        }

        TArray<TourCircuit::FBendSpec> Bends;
        Bends.Add({ FName(TEXT("SynT1")),  40000.0,  62000.0,  1.2, 55.0, true, true });
        Bends.Add({ FName(TEXT("SynS1")), 110000.0, 124000.0, -0.7, 65.0, true, true });
        Bends.Add({ FName(TEXT("SynS2")), 125000.0, 138000.0,  0.8, 60.0, true, true });
        Bends.Add({ FName(TEXT("SynT4")), 210000.0, 232000.0,  1.6, 42.0, true, true });
        Bends.Add({ FName(TEXT("SynT5")), 310000.0, 330000.0, -1.1, 58.0, true, true });
        Survey->BuildFromRows(Rows, Bends);
        return Survey;
    }
}

// -----------------------------------------------------------------------------
// Test 1: ShotAlternationAndHysteresis (3 laps across Silverstone, Spa, Suzuka)
// -----------------------------------------------------------------------------
IMPLEMENT_SIMPLE_AUTOMATION_TEST(
    FTourTvDirectorShotAlternationTest,
    "UnrealTour.Camera.TvDirector.ShotAlternationAndHysteresis",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)

bool FTourTvDirectorShotAlternationTest::RunTest(const FString& Parameters)
{
    using namespace TourTvDirectorTestsInternal;

    // Verify exact 50-rig curated FIA database counts & 100% English-only HUD labels.
    const TArray<FTourTvCameraRig> SilverstoneRigs = TourTvCameraRigs::GetCuratedRigs(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
    const TArray<FTourTvCameraRig> SpaRigs = TourTvCameraRigs::GetCuratedRigs(TourTrackRegistry::ETourCircuitId::SpaFrancorchamps);
    const TArray<FTourTvCameraRig> SuzukaRigs = TourTvCameraRigs::GetCuratedRigs(TourTrackRegistry::ETourCircuitId::SuzukaGP);
    TestEqual(TEXT("Silverstone curated rig count"), SilverstoneRigs.Num(), 16);
    TestEqual(TEXT("Spa curated rig count"), SpaRigs.Num(), 18);
    TestEqual(TEXT("Suzuka curated rig count"), SuzukaRigs.Num(), 16);

    auto CheckEnglishLabels = [&](const TArray<FTourTvCameraRig>& List, const TCHAR* CircuitName)
    {
        for (const FTourTvCameraRig& R : List)
        {
            const FString Label(R.HudZoneLabel);
            TestTrue(FString::Printf(TEXT("%s rig %s has non-empty English label"), CircuitName, *R.RigId.ToString()),
                !Label.IsEmpty() && IsStrictlyAsciiEnglish(Label));
        }
    };
    CheckEnglishLabels(SilverstoneRigs, TEXT("Silverstone"));
    CheckEnglishLabels(SpaRigs, TEXT("Spa"));
    CheckEnglishLabels(SuzukaRigs, TEXT("Suzuka"));

    const TourTrackRegistry::ETourCircuitId Circuits[3] = {
        TourTrackRegistry::ETourCircuitId::SilverstoneGP,
        TourTrackRegistry::ETourCircuitId::SpaFrancorchamps,
        TourTrackRegistry::ETourCircuitId::SuzukaGP
    };

    for (const TourTrackRegistry::ETourCircuitId CircuitId : Circuits)
    {
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = TourTrackRegistry::GetSurvey(CircuitId);
        const double LenM = Survey->LengthCm * 0.01;
        FTourTvDirector Director;
        Director.ConfigureForCircuit(CircuitId, Survey);

        constexpr double Dt = 0.05; // 20 Hz deterministic simulation over 3 full laps
        constexpr double SpeedMps = 52.0; // ~187 km/h average GT3 race speed
        const double TotalDistM = 3.0 * LenM;

        int32 TotalCuts = 0;
        int32 RapidFlickerCuts = 0;
        int32 SameTypeConsecutiveCuts = 0;
        int32 AlternatingCuts = 0;
        double MaxObservedDwellS = 0.0;
        double CurDwellS = 0.0;
        ETourTvShotType PrevShotType = ETourTvShotType::ApexPan;
        bool bHavePrev = false;
        TSet<ETourTvShotType> SeenTypes;

        for (double DistM = 0.0; DistM < TotalDistM; DistM += SpeedMps * Dt)
        {
            FTourTvDirectorInput In;
            In.Dt = Dt;
            In.Focus = MakeCarOnSurvey(*Survey, 0, DistM, 0.0, SpeedMps);
            const FTourTvDirectorOutput Out = Director.Update(In);

            TestTrue(TEXT("TV Director output valid"), Out.bValid);
            TestTrue(TEXT("TV Director HUD label strictly ASCII English"), IsStrictlyAsciiEnglish(Out.HudZoneLabel));
            SeenTypes.Add(Out.ActiveShotType);

            if (Out.bCameraCutThisFrame)
            {
                if (bHavePrev)
                {
                    ++TotalCuts;
                    if (CurDwellS < 0.60)
                    {
                        ++RapidFlickerCuts;
                    }
                    if (Out.ActiveShotType == PrevShotType)
                    {
                        ++SameTypeConsecutiveCuts;
                    }
                    else
                    {
                        ++AlternatingCuts;
                    }
                }
                PrevShotType = Out.ActiveShotType;
                CurDwellS = 0.0;
                bHavePrev = true;
            }
            else
            {
                CurDwellS += Dt;
                MaxObservedDwellS = FMath::Max(MaxObservedDwellS, CurDwellS);
            }
        }

        const FString CName = TourTrackRegistry::ById(CircuitId).TrackId.ToString();
        TestTrue(FString::Printf(TEXT("%s produced lively broadcast cuts (%d)"), *CName, TotalCuts), TotalCuts >= 24);
        TestEqual(FString::Printf(TEXT("%s zero rapid flicker cuts (<0.60s)"), *CName), RapidFlickerCuts, 0);
        TestTrue(FString::Printf(TEXT("%s max dwell bounded (%.2fs <= 12.0s)"), *CName, MaxObservedDwellS), MaxObservedDwellS <= 12.0);
        TestTrue(FString::Printf(TEXT("%s uses >= 4 shot archetypes (%d)"), *CName, SeenTypes.Num()), SeenTypes.Num() >= 4);
        TestTrue(FString::Printf(TEXT("%s alternating cuts (%d) dominate same-type (%d)"), *CName, AlternatingCuts, SameTypeConsecutiveCuts),
            AlternatingCuts > SameTypeConsecutiveCuts * 2);
    }

    return true;
}

// -----------------------------------------------------------------------------
// Test 2: SuzukaCrossoverAndSpaCrestSafety
// -----------------------------------------------------------------------------
IMPLEMENT_SIMPLE_AUTOMATION_TEST(
    FTourTvDirectorSuzukaSpaSafetyTest,
    "UnrealTour.Camera.TvDirector.SuzukaCrossoverAndSpaCrestSafety",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)

bool FTourTvDirectorSuzukaSpaSafetyTest::RunTest(const FString& Parameters)
{
    using namespace TourTvDirectorTestsInternal;

    // --- Part A: Suzuka 3D Figure-8 Underpass Bridge Clearance & Exclusion ---
    const TSharedRef<const TourCircuit::FTourCircuitSurvey> Suzuka =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SuzukaGP);
    TestTrue(TEXT("Suzuka crossover metadata active"), Suzuka->Crossover.bActive);

    FTourTvDirector SuzukaDir;
    SuzukaDir.ConfigureForCircuit(TourTrackRegistry::ETourCircuitId::SuzukaGP, Suzuka);

    const double MaxAllowedUnderpassCamZ = Suzuka->Crossover.OverpassSoffitZCm - 45.0;
    bool bSawUnderpassPortalRig = false;

    for (double S = 2160.0; S <= 2460.0; S += 4.0)
    {
        FTourTvDirectorInput In;
        In.Dt = 0.08;
        In.Focus = MakeCarOnSurvey(*Suzuka, 0, S, 0.0, 50.0);
        const FTourTvDirectorOutput Out = SuzukaDir.Update(In);
        TestTrue(TEXT("Suzuka underpass step valid"), Out.bValid);

        if (S >= Suzuka->Crossover.UnderpassStartM && S <= Suzuka->Crossover.UnderpassEndM)
        {
            TestTrue(FString::Printf(TEXT("Suzuka s=%.1fm camera Z=%.1f < soffit-45 (%.1f)"),
                S, Out.CamWorldPosCm.Z, MaxAllowedUnderpassCamZ),
                Out.CamWorldPosCm.Z < MaxAllowedUnderpassCamZ);
            TestFalse(TEXT("High Crossover/130R rig never hijacks underpass"),
                Out.ActiveRigId == FName(TEXT("SZ_14_Crossover130R")));
            TestFalse(TEXT("Sightline clear of overpass bridge slab"),
                FTourTvDirector::DoesSegmentIntersectCrossoverBridge(
                    Suzuka->Crossover, Out.CamWorldPosCm, In.Focus.WorldPosCm + FVector(0.0, 0.0, 115.0)));
            if (Out.ActiveRigId == FName(TEXT("SZ_08_UnderpassPortal")))
            {
                bSawUnderpassPortalRig = true;
            }
        }
    }
    TestTrue(TEXT("Dedicated SZ_08_UnderpassPortal rig activated through Suzuka underpass"), bSawUnderpassPortalRig);

    // Direct bridge-ceiling clamp verification.
    FVector HighTestCam(
        0.5 * (Suzuka->Crossover.AabbCm.Min.X + Suzuka->Crossover.AabbCm.Max.X),
        0.5 * (Suzuka->Crossover.AabbCm.Min.Y + Suzuka->Crossover.AabbCm.Max.Y),
        Suzuka->Crossover.OverpassSoffitZCm + 250.0);
    const bool bClamped = FTourTvDirector::ClampCameraUnderBridgeSoffit(
        Suzuka->Crossover, 2313.0, HighTestCam, 45.0);
    TestTrue(TEXT("Bridge soffit clamp engaged inside crossover AABB"), bClamped);
    TestNearlyEqual(TEXT("Clamped Z sits exactly 45 cm below soffit"),
        HighTestCam.Z, Suzuka->Crossover.OverpassSoffitZCm - 45.0, 1.e-3);

    // Analytical bridge intersection positive case: camera above bridge looking down at car under bridge.
    const FVector UnderCarCm = Suzuka->TransformAtStationCm(231300.0, 0.0, 115.0).GetLocation();
    const FVector AboveBridgeCamCm(UnderCarCm.X, UnderCarCm.Y, Suzuka->Crossover.OverpassSoffitZCm + 500.0);
    TestTrue(TEXT("Analytical bridge slab guard detects sightline through overpass deck"),
        FTourTvDirector::DoesSegmentIntersectCrossoverBridge(Suzuka->Crossover, AboveBridgeCamCm, UnderCarCm));

    // --- Part B: Spa Eau Rouge -> Raidillon +16.8% Blind Crest Safety ---
    const TSharedRef<const TourCircuit::FTourCircuitSurvey> Spa =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SpaFrancorchamps);
    FTourTvDirector SpaDir;
    SpaDir.ConfigureForCircuit(TourTrackRegistry::ETourCircuitId::SpaFrancorchamps, Spa);

    bool bSawEauRouge = false;
    bool bSwitchedBeforeCrestPeak = false;
    for (double S = 740.0; S <= 1120.0; S += 4.5)
    {
        FTourTvDirectorInput In;
        In.Dt = 0.075;
        In.Focus = MakeCarOnSurvey(*Spa, 0, S, 0.0, 60.0);
        const FTourTvDirectorOutput Out = SpaDir.Update(In);
        TestTrue(TEXT("Spa Eau Rouge/Raidillon step valid"), Out.bValid);

        if (Out.ActiveRigId == FName(TEXT("SPA_04_EauRouge")))
        {
            bSawEauRouge = true;
            // Eau Rouge low valley rig must exit cleanly BEFORE the blind Raidillon crest peak (~960 m).
            TestTrue(FString::Printf(TEXT("Eau Rouge rig exited before blind crest peak (s=%.1fm <= 930m)"), S), S <= 930.0);
        }
        if (S >= 930.0 && S <= 1080.0 && Out.ActiveRigId == FName(TEXT("SPA_05_RaidillonCrest")))
        {
            bSwitchedBeforeCrestPeak = true;
        }
    }
    TestTrue(TEXT("Spa Eau Rouge approach rig engaged"), bSawEauRouge);
    TestTrue(TEXT("Spa Raidillon elevated crest rig took over before crest peak"), bSwitchedBeforeCrestPeak);

    return true;
}

// -----------------------------------------------------------------------------
// Test 3: OcclusionEmergencyCut
// -----------------------------------------------------------------------------
IMPLEMENT_SIMPLE_AUTOMATION_TEST(
    FTourTvDirectorOcclusionCutTest,
    "UnrealTour.Camera.TvDirector.OcclusionEmergencyCut",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)

bool FTourTvDirectorOcclusionCutTest::RunTest(const FString& Parameters)
{
    using namespace TourTvDirectorTestsInternal;

    const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
    FTourTvDirector Director;
    Director.ConfigureForCircuit(TourTrackRegistry::ETourCircuitId::SilverstoneGP, Survey);

    // Establish initial stable rig at Stowe (s = 4900 m) and let EmergencyCutCooldownS elapse.
    FTourTvDirectorOutput Out;
    double StationM = 4860.0;
    for (int32 Step = 0; Step < 20; ++Step)
    {
        FTourTvDirectorInput In;
        In.Dt = 0.05;
        In.Focus = MakeCarOnSurvey(*Survey, 0, StationM, 0.0, 40.0);
        Out = Director.Update(In);
        StationM += 40.0 * 0.05;
    }
    const int32 InitialRigIdx = Out.ActiveRigIndex;
    TestTrue(TEXT("Initial rig index valid"), InitialRigIdx != INDEX_NONE);

    // 1. Brief transient occlusion (< 0.15 s) MUST NOT trigger a false cut.
    bool bCutDuringTransient = false;
    for (int32 Step = 0; Step < 2; ++Step) // 0.10 s occluded
    {
        FTourTvDirectorInput In;
        In.Dt = 0.05;
        In.Focus = MakeCarOnSurvey(*Survey, 0, StationM, 0.0, 40.0);
        In.bCurrentRigOccluded = true;
        Out = Director.Update(In);
        if (Out.bCameraCutThisFrame) bCutDuringTransient = true;
        StationM += 40.0 * 0.05;
    }
    TestFalse(TEXT("Transient 0.10s occlusion does NOT trigger false cut"), bCutDuringTransient);
    TestEqual(TEXT("Remains on same rig during transient glitch"), Out.ActiveRigIndex, InitialRigIdx);

    // Clear for 0.10 s so accumulator drains.
    for (int32 Step = 0; Step < 2; ++Step)
    {
        FTourTvDirectorInput In;
        In.Dt = 0.05;
        In.Focus = MakeCarOnSurvey(*Survey, 0, StationM, 0.0, 40.0);
        In.bCurrentRigOccluded = false;
        Out = Director.Update(In);
        StationM += 40.0 * 0.05;
    }

    // 2. Sustained 0.25 s occlusion MUST trigger emergency cut to a bIsBackupSafe rig & blacklist old rig.
    bool bEmergencyCutFired = false;
    for (int32 Step = 0; Step < 5; ++Step) // 0.25 s continuous occlusion
    {
        FTourTvDirectorInput In;
        In.Dt = 0.05;
        In.Focus = MakeCarOnSurvey(*Survey, 0, StationM, 0.0, 40.0);
        In.bCurrentRigOccluded = true;
        Out = Director.Update(In);
        StationM += 40.0 * 0.05;
        if (Out.bCameraCutThisFrame)
        {
            bEmergencyCutFired = true;
            break;
        }
    }
    TestTrue(TEXT("Sustained 0.25s occlusion triggered emergency cut"), bEmergencyCutFired);
    TestNotEqual(TEXT("Emergency cut switched away from occluded rig"), Out.ActiveRigIndex, InitialRigIdx);
    TestTrue(TEXT("Occluded rig placed on cooldown blacklist"), Director.IsRigBlacklisted(InitialRigIdx));
    TestTrue(TEXT("Blacklist remaining duration > 2.0 s"), Director.GetRigBlacklistRemainingS(InitialRigIdx) > 2.0);
    TestTrue(TEXT("Emergency cut selected a bIsBackupSafe high-visibility rig"),
        Director.GetRigs().IsValidIndex(Out.ActiveRigIndex) && Director.GetRigs()[Out.ActiveRigIndex].bIsBackupSafe);

    return true;
}

// -----------------------------------------------------------------------------
// Test 4: TwoCarBattleFraming
// -----------------------------------------------------------------------------
IMPLEMENT_SIMPLE_AUTOMATION_TEST(
    FTourTvDirectorTwoCarBattleTest,
    "UnrealTour.Camera.TvDirector.TwoCarBattleFraming",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)

bool FTourTvDirectorTwoCarBattleTest::RunTest(const FString& Parameters)
{
    using namespace TourTvDirectorTestsInternal;

    const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
    FTourTvDirector Director;
    Director.ConfigureForCircuit(TourTrackRegistry::ETourCircuitId::SilverstoneGP, Survey);

    // Baseline solo framing at Stowe apex (s = 4935 m).
    FTourTvDirectorInput SoloIn;
    SoloIn.Dt = 1.0 / 60.0;
    SoloIn.Focus = MakeCarOnSurvey(*Survey, 0, 4935.0, -1.5, 42.0);
    FTourTvDirectorOutput SoloOut = Director.Update(SoloIn);
    for (int32 I = 0; I < 30; ++I) SoloOut = Director.Update(SoloIn);
    const FVector SoloAim = SoloOut.AimWorldPosCm;

    // Now engage a close 8 m side-by-side / staggered battle rival for 1.5 s so BattleBlend & zoom spring settle.
    FTourTvDirectorOutput BattleOut;
    FTourTvCarSnapshot FocusCar = MakeCarOnSurvey(*Survey, 0, 4935.0, -2.5, 42.0, TourRace::ERacecraftState::SideBySide);
    FTourTvCarSnapshot RivalCar = MakeCarOnSurvey(*Survey, 1, 4928.0, +2.5, 42.0, TourRace::ERacecraftState::Overtaking);
    const double PairDistM = FVector::Dist(FocusCar.WorldPosCm, RivalCar.WorldPosCm) * 0.01;
    TestTrue(FString::Printf(TEXT("Battle pair distance ~8.6 m (%.2f m < 15 m)"), PairDistM), PairDistM < 15.0 && PairDistM > 6.0);

    for (int32 Step = 0; Step < 90; ++Step)
    {
        FTourTvDirectorInput In;
        In.Dt = 1.0 / 60.0;
        In.Focus = FocusCar;
        In.Rivals.Add(RivalCar);
        BattleOut = Director.Update(In);
    }

    TestTrue(TEXT("Two-car battle mode engaged"), BattleOut.bTwoCarBattleActive);
    TestTrue(FString::Printf(TEXT("BattleBlend ramped near 1.0 (%.3f)"), BattleOut.BattleBlend), BattleOut.BattleBlend > 0.90);
    TestEqual(TEXT("Battle rival car index recorded"), BattleOut.BattleRivalCarIndex, 1);

    // Verify aim shifted toward the 60/40 weighted midpoint (closer to rival than solo aim).
    const double SoloDistToRival = FVector::Dist(SoloAim, RivalCar.WorldPosCm);
    const double BattleDistToRival = FVector::Dist(BattleOut.AimWorldPosCm, RivalCar.WorldPosCm);
    TestTrue(TEXT("Battle aim shifted smoothly toward rival (60/40 midpoint)"), BattleDistToRival < SoloDistToRival - 100.0);

    // Verify BOTH cars project cleanly inside [0.14, 0.86] horizontal viewport UV safe band!
    FVector2D FocusUV, RivalUV;
    const bool bFocusInFront = FTourTvDirector::ProjectWorldPointToViewportUV(
        BattleOut.CamWorldPosCm, BattleOut.CamWorldRot, BattleOut.HorizontalFovDeg,
        FocusCar.WorldPosCm + FVector(0.0, 0.0, 65.0), FocusUV);
    const bool bRivalInFront = FTourTvDirector::ProjectWorldPointToViewportUV(
        BattleOut.CamWorldPosCm, BattleOut.CamWorldRot, BattleOut.HorizontalFovDeg,
        RivalCar.WorldPosCm + FVector(0.0, 0.0, 65.0), RivalUV);
    TestTrue(TEXT("Focus car projects in front of battle camera"), bFocusInFront);
    TestTrue(TEXT("Rival car projects in front of battle camera"), bRivalInFront);
    TestTrue(FString::Printf(TEXT("Focus car UV.X=%.3f inside [0.14, 0.86]"), FocusUV.X), FocusUV.X >= 0.14 && FocusUV.X <= 0.86);
    TestTrue(FString::Printf(TEXT("Rival car UV.X=%.3f inside [0.14, 0.86]"), RivalUV.X), RivalUV.X >= 0.14 && RivalUV.X <= 0.86);

    // Pull rival out past 19 m hysteresis exit (24 m away) and verify BattleBlend smoothly decays to ~0.
    FTourTvCarSnapshot FarRival = MakeCarOnSurvey(*Survey, 1, 4911.0, +2.0, 42.0);
    FTourTvDirectorOutput DecayOut = BattleOut;
    for (int32 Step = 0; Step < 180; ++Step) // 3.0 s
    {
        FTourTvDirectorInput In;
        In.Dt = 1.0 / 60.0;
        In.Focus = FocusCar;
        In.Rivals.Add(FarRival);
        DecayOut = Director.Update(In);
    }
    TestFalse(TEXT("Two-car battle disengages beyond 19 m hysteresis"), DecayOut.bTwoCarBattleActive);
    TestTrue(FString::Printf(TEXT("BattleBlend decayed cleanly to ~0 (%.4f)"), DecayOut.BattleBlend), DecayOut.BattleBlend < 0.05);

    return true;
}

// -----------------------------------------------------------------------------
// Test 5: DynamicZoomFovBounds
// -----------------------------------------------------------------------------
IMPLEMENT_SIMPLE_AUTOMATION_TEST(
    FTourTvDirectorDynamicZoomTest,
    "UnrealTour.Camera.TvDirector.DynamicZoomFovBounds",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)

bool FTourTvDirectorDynamicZoomTest::RunTest(const FString& Parameters)
{
    using namespace TourTvDirectorTestsInternal;

    const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
    FTourTvDirector Director;
    Director.ConfigureForCircuit(TourTrackRegistry::ETourCircuitId::SilverstoneGP, Survey);

    // Hangar Straight FrontApproach rig sits at anchor s = 4660 m; drive from s = 4480 m (180 m out) to s = 4645 m (15 m out).
    double PrevFov = -1.0;
    double FarFov = 0.0;
    double NearFov = 0.0;
    double MaxFrameStepDeg = 0.0;
    constexpr double Dt = 1.0 / 60.0;
    constexpr double SpeedMps = 65.0; // 234 km/h down Hangar Straight

    // Prime the Hangar Straight rig first.
    FTourTvDirectorInput FirstIn;
    FirstIn.Dt = Dt;
    FirstIn.Focus = MakeCarOnSurvey(*Survey, 0, 4480.0, 0.0, SpeedMps);
    FTourTvDirectorOutput PrimeOut;
    TestTrue(TEXT("Select Hangar Straight FrontApproach rig"),
        Director.ForceSelectRigById(FName(TEXT("SS_13_HangarStraight")), FirstIn, PrimeOut));
    FarFov = PrimeOut.HorizontalFovDeg;
    PrevFov = PrimeOut.HorizontalFovDeg;

    for (double S = 4481.0; S <= 4645.0; S += SpeedMps * Dt)
    {
        FTourTvDirectorInput In;
        In.Dt = Dt;
        In.Focus = MakeCarOnSurvey(*Survey, 0, S, 0.0, SpeedMps);
        const FTourTvDirectorOutput Out = Director.Update(In);
        TestTrue(TEXT("Zoom step valid & finite"), Out.bValid && FMath::IsFinite(Out.HorizontalFovDeg));
        TestTrue(FString::Printf(TEXT("FOV %.2f strictly in [24, 58]"), Out.HorizontalFovDeg),
            Out.HorizontalFovDeg >= 24.0f && Out.HorizontalFovDeg <= 58.0f);

        if (!Out.bCameraCutThisFrame && PrevFov > 0.0)
        {
            const double StepDeg = FMath::Abs(double(Out.HorizontalFovDeg) - PrevFov);
            MaxFrameStepDeg = FMath::Max(MaxFrameStepDeg, StepDeg);
        }
        PrevFov = Out.HorizontalFovDeg;
        NearFov = Out.HorizontalFovDeg;
    }

    TestTrue(FString::Printf(TEXT("FOV smoothly widened from far (%.2f) to near (%.2f)"), FarFov, NearFov),
        NearFov > FarFov + 4.0);
    TestTrue(FString::Printf(TEXT("Zero zoom step discontinuities (max %.3f deg/frame < 1.5 deg)"), MaxFrameStepDeg),
        MaxFrameStepDeg < 1.5);

    return true;
}

// -----------------------------------------------------------------------------
// Test 6: ProceduralFallbackCoverage
// -----------------------------------------------------------------------------
IMPLEMENT_SIMPLE_AUTOMATION_TEST(
    FTourTvDirectorProceduralFallbackTest,
    "UnrealTour.Camera.TvDirector.ProceduralFallbackCoverage",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)

bool FTourTvDirectorProceduralFallbackTest::RunTest(const FString& Parameters)
{
    using namespace TourTvDirectorTestsInternal;

    const TSharedRef<TourCircuit::FTourCircuitSurvey> Synthetic = BuildSyntheticTestCircuit();
    const TArray<FTourTvCameraRig> ProcRigs = FTourTvDirector::GenerateProceduralRigs(*Synthetic);

    TestTrue(FString::Printf(TEXT("Procedural generator produced rigs (%d >= 10)"), ProcRigs.Num()), ProcRigs.Num() >= 10);

    int32 BackupSafeCount = 0;
    for (const FTourTvCameraRig& R : ProcRigs)
    {
        if (R.bIsBackupSafe) ++BackupSafeCount;
        const int32 Idx = Synthetic->SampleIndex(R.AnchorStationM * 100.0);
        const double HalfW = Synthetic->Width(Idx) * 0.01;
        TestTrue(FString::Printf(TEXT("Rig %s safely outside road edge (|%.1f| >= %.1f)"),
            *R.RigId.ToString(), R.LateralOffsetM, HalfW + 4.0),
            FMath::Abs(R.LateralOffsetM) >= HalfW + 4.0);
        TestTrue(TEXT("Rig height safely above ground"), R.HeightAboveRoadM >= 2.0);
        TestTrue(TEXT("Procedural HUD label strictly ASCII English"), IsStrictlyAsciiEnglish(FString(R.HudZoneLabel)));
    }
    TestTrue(FString::Printf(TEXT("At least 4 bIsBackupSafe rigs generated (%d)"), BackupSafeCount), BackupSafeCount >= 4);

    // Verify 100% circular station coverage around the entire synthetic circuit (probing every 20 m).
    FTourTvDirector ProcDir;
    ProcDir.ConfigureWithRigs(ProcRigs, Synthetic);
    const double LenM = Synthetic->LengthCm * 0.01;
    int32 UncoveredSamples = 0;
    for (double S = 0.0; S < LenM; S += 20.0)
    {
        ProcDir.OnFocusCarChanged();
        FTourTvDirectorInput In;
        In.Dt = 0.05;
        In.Focus = MakeCarOnSurvey(*Synthetic, 0, S, 0.0, 48.0);
        const FTourTvDirectorOutput Out = ProcDir.Update(In);
        const double DistM = FVector::Dist(Out.CamWorldPosCm, In.Focus.WorldPosCm) * 0.01;
        if (!Out.bValid || !FMath::IsFinite(DistM) || DistM > 380.0)
        {
            ++UncoveredSamples;
        }
    }
    TestEqual(TEXT("100% synthetic circuit station coverage"), UncoveredSamples, 0);

    return true;
}

// -----------------------------------------------------------------------------
// Test 7: TvAudioPassByRouting (+ OnFocusCarChanged zero-delay cut)
// -----------------------------------------------------------------------------
IMPLEMENT_SIMPLE_AUTOMATION_TEST(
    FTourTvDirectorAudioPassByTest,
    "UnrealTour.Camera.TvDirector.TvAudioPassByRouting",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)

bool FTourTvDirectorAudioPassByTest::RunTest(const FString& Parameters)
{
    using namespace TourTvDirectorTestsInternal;

    // Stationary trackside TV camera at (0, 1200 cm, 350 cm) looking back toward the track (-Y direction).
    // Car drives along +X at 60 m/s from X = -12000 cm (-120 m) through X = 0 to X = +12000 cm (+120 m).
    const FVector CamPosCm(0.0, 1200.0, 350.0);
    const FRotator CamRot(0.0, -90.0, 0.0); // Facing -Y -> CamRight is +X!
    const FVector CamVelMps = FVector::ZeroVector;
    const FVector CarVelMps(60.0, 0.0, 0.0);
    const FVector CarFwd(1.0, 0.0, 0.0);

    // 1. Approaching (-120 m): nose pointing at mic (ExhaustDot < 0), closing Doppler (RadialVelMps > 0), compressed distance.
    const FVector ApproachCarCm(-12000.0, 0.0, 51.0);
    const TourAudio::FDualAnchorGeometry ApproachGeom = TourAudio::FSpatializer::ComputeDualAnchorGeometry(
        ApproachCarCm, CarVelMps, CarFwd,
        /*FocusPosCm=*/CamPosCm, CamPosCm, CamRot, CamVelMps);
    const double ApproachAudioDistM = FTourTvDirector::CompressBroadcastAudioDistanceM(ApproachGeom.DistanceM);
    TestTrue(FString::Printf(TEXT("Approach ExhaustDot < -0.5 (%.3f)"), ApproachGeom.ExhaustDot), ApproachGeom.ExhaustDot < -0.5f);
    TestTrue(FString::Printf(TEXT("Approach closing RadialVelMps > 45 m/s (%.2f)"), ApproachGeom.RadialVelMps), ApproachGeom.RadialVelMps > 45.0f);
    TestTrue(FString::Printf(TEXT("Approach Pan left < -0.5 (%.3f)"), ApproachGeom.Pan), ApproachGeom.Pan < -0.5f);
    TestTrue(FString::Printf(TEXT("Telephoto mic compression active at 120m (raw=%.1fm -> audio=%.1fm < 52m)"),
        ApproachGeom.DistanceM, ApproachAudioDistM),
        ApproachAudioDistM < 52.0 && ApproachAudioDistM > 35.0);

    // 2. Abeam pass-by (0 m, ~12.4 m from camera <= 16 m): 1:1 uncompressed distance, Pan ~ 0.
    const FVector AbeamCarCm(0.0, 0.0, 51.0);
    const TourAudio::FDualAnchorGeometry AbeamGeom = TourAudio::FSpatializer::ComputeDualAnchorGeometry(
        AbeamCarCm, CarVelMps, CarFwd,
        /*FocusPosCm=*/CamPosCm, CamPosCm, CamRot, CamVelMps);
    const double AbeamAudioDistM = FTourTvDirector::CompressBroadcastAudioDistanceM(AbeamGeom.DistanceM);
    TestNearlyEqual(TEXT("Near pass-by (<= 16 m) distance is 1:1 uncompressed"), AbeamAudioDistM, double(AbeamGeom.DistanceM), 1.e-3);
    TestTrue(FString::Printf(TEXT("Abeam Pan centered near 0 (%.3f)"), AbeamGeom.Pan), FMath::Abs(AbeamGeom.Pan) < 0.10f);

    // 3. Receding (+120 m): exhaust pointing at mic (ExhaustDot > 0), receding Doppler (RadialVelMps < 0), Pan right.
    const FVector RecedeCarCm(+12000.0, 0.0, 51.0);
    const TourAudio::FDualAnchorGeometry RecedeGeom = TourAudio::FSpatializer::ComputeDualAnchorGeometry(
        RecedeCarCm, CarVelMps, CarFwd,
        /*FocusPosCm=*/CamPosCm, CamPosCm, CamRot, CamVelMps);
    TestTrue(FString::Printf(TEXT("Receding ExhaustDot > +0.5 (%.3f)"), RecedeGeom.ExhaustDot), RecedeGeom.ExhaustDot > 0.5f);
    TestTrue(FString::Printf(TEXT("Receding RadialVelMps < -45 m/s (%.2f)"), RecedeGeom.RadialVelMps), RecedeGeom.RadialVelMps < -45.0f);
    TestTrue(FString::Printf(TEXT("Receding Pan right > +0.5 (%.3f)"), RecedeGeom.Pan), RecedeGeom.Pan > 0.5f);

    // Verify Spatializer computes DopplerRatio > 1.10 approaching and < 0.90 receding.
    TourAudio::FSpatialSourceParams AppParams;
    AppParams.DistanceM = float(ApproachAudioDistM);
    AppParams.Pan = ApproachGeom.Pan;
    AppParams.FrontDot = ApproachGeom.FrontDot;
    AppParams.ExhaustDot = ApproachGeom.ExhaustDot;
    AppParams.RadialVelMps = ApproachGeom.RadialVelMps;
    AppParams.Category = TourAudio::ESpatialCategory::RivalGT3;
    const TourAudio::FSpatialResult AppRes = TourAudio::FSpatializer::Evaluate(AppParams, 48000.f);

    TourAudio::FSpatialSourceParams RecParams = AppParams;
    RecParams.DistanceM = float(FTourTvDirector::CompressBroadcastAudioDistanceM(RecedeGeom.DistanceM));
    RecParams.Pan = RecedeGeom.Pan;
    RecParams.FrontDot = RecedeGeom.FrontDot;
    RecParams.ExhaustDot = RecedeGeom.ExhaustDot;
    RecParams.RadialVelMps = RecedeGeom.RadialVelMps;
    const TourAudio::FSpatialResult RecRes = TourAudio::FSpatializer::Evaluate(RecParams, 48000.f);

    TestTrue(FString::Printf(TEXT("Approach DopplerRatio > 1.10 (%.3f)"), AppRes.DopplerRatio), AppRes.DopplerRatio > 1.10f);
    TestTrue(FString::Printf(TEXT("Receding DopplerRatio < 0.90 (%.3f)"), RecRes.DopplerRatio), RecRes.DopplerRatio < 0.90f);

    // 4. Verify OnFocusCarChanged() forces immediate zero-delay cut ignoring MinDwellS!
    const TSharedRef<const TourCircuit::FTourCircuitSurvey> Silverstone =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
    FTourTvDirector Director;
    Director.ConfigureForCircuit(TourTrackRegistry::ETourCircuitId::SilverstoneGP, Silverstone);

    FTourTvDirectorInput InA;
    InA.Dt = 0.05;
    InA.Focus = MakeCarOnSurvey(*Silverstone, 0, 300.0, 0.0, 50.0);
    const FTourTvDirectorOutput OutA = Director.Update(InA);
    // Advance only 0.15 s (far below MinDwellS = 3.0 s) then switch focus car to Hangar Straight (s = 4400 m).
    Director.OnFocusCarChanged();
    FTourTvDirectorInput InB;
    InB.Dt = 0.05;
    InB.Focus = MakeCarOnSurvey(*Silverstone, 3, 4400.0, 0.0, 65.0);
    const FTourTvDirectorOutput OutB = Director.Update(InB);
    TestTrue(TEXT("OnFocusCarChanged triggered immediate zero-delay cut"), OutB.bCameraCutThisFrame);
    TestNotEqual(TEXT("Focus car switch immediately jumped to optimal rig"), OutB.ActiveRigIndex, OutA.ActiveRigIndex);

    return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
