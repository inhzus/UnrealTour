#include "TourTvDirector.h"
#include "TourTvCameraRigs.h"
#include "TourChaseCamera.h"
#include "../Audio/TourAudioSpatial.h"
#include "../Menu/TourLocalization.h"
#include "../TourReplayHook.h"
#include "../Track/MonzaSurveyMeta.h"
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

    // Verify exact 67-rig curated FIA database counts & 100% English-only HUD labels across all 4 circuits.
    const TArray<FTourTvCameraRig> SilverstoneRigs = TourTvCameraRigs::GetCuratedRigs(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
    const TArray<FTourTvCameraRig> SpaRigs = TourTvCameraRigs::GetCuratedRigs(TourTrackRegistry::ETourCircuitId::SpaFrancorchamps);
    const TArray<FTourTvCameraRig> SuzukaRigs = TourTvCameraRigs::GetCuratedRigs(TourTrackRegistry::ETourCircuitId::SuzukaGP);
    const TArray<FTourTvCameraRig> MonzaRigs = TourTvCameraRigs::GetCuratedRigs(TourTrackRegistry::ETourCircuitId::MonzaGP);
    TestEqual(TEXT("Silverstone curated rig count"), SilverstoneRigs.Num(), 16);
    TestEqual(TEXT("Spa curated rig count"), SpaRigs.Num(), 18);
    TestEqual(TEXT("Suzuka curated rig count"), SuzukaRigs.Num(), 16);
    TestEqual(TEXT("Monza curated rig count"), MonzaRigs.Num(), 17);

    auto CheckEnglishLabels = [&](const TArray<FTourTvCameraRig>& List, const TCHAR* CircuitName, bool bCheckMax16)
    {
        for (const FTourTvCameraRig& R : List)
        {
            const FString Label(R.HudZoneLabel);
            TestTrue(FString::Printf(TEXT("%s rig %s has non-empty English label"), CircuitName, *R.RigId.ToString()),
                !Label.IsEmpty() && IsStrictlyAsciiEnglish(Label));
            if (bCheckMax16)
            {
                TestTrue(FString::Printf(TEXT("%s rig %s label '%s' is uppercase and <= 16 chars"),
                    CircuitName, *R.RigId.ToString(), *Label),
                    Label.Len() <= 16 && Label == Label.ToUpper());
            }
        }
    };
    CheckEnglishLabels(SilverstoneRigs, TEXT("Silverstone"), false);
    CheckEnglishLabels(SpaRigs, TEXT("Spa"), false);
    CheckEnglishLabels(SuzukaRigs, TEXT("Suzuka"), false);
    CheckEnglishLabels(MonzaRigs, TEXT("Monza"), true);

    const TourTrackRegistry::ETourCircuitId Circuits[4] = {
        TourTrackRegistry::ETourCircuitId::SilverstoneGP,
        TourTrackRegistry::ETourCircuitId::SpaFrancorchamps,
        TourTrackRegistry::ETourCircuitId::SuzukaGP,
        TourTrackRegistry::ETourCircuitId::MonzaGP
    };

    for (const TourTrackRegistry::ETourCircuitId CircuitId : Circuits)
    {
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = TourTrackRegistry::GetSurvey(CircuitId);
        const double LenM = Survey->LengthCm * 0.01;
        FTourTvDirector Director;
        Director.ConfigureForCircuit(CircuitId, Survey);
        if (CircuitId == TourTrackRegistry::ETourCircuitId::MonzaGP)
        {
            TestEqual(TEXT("Monza disables blind PROC_BACKUP injection (exact 17 curated rigs)"), Director.GetRigCount(), 17);
            for (const FTourTvCameraRig& R : Director.GetRigs())
            {
                TestFalse(FString::Printf(TEXT("Monza rig %s is not PROC_BACKUP"), *R.RigId.ToString()),
                    R.RigId.ToString().StartsWith(TEXT("PROC_BACKUP_")));
            }
        }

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

// =============================================================================
// WAVE 2 TESTS (Bot Item 366): Auto-Battle Director, Manual Override Cooldown,
// Zero-Alloc Replay Snapshot POD, and zh-CN English-Only HUD Badge Enforcement
// =============================================================================

// -----------------------------------------------------------------------------
// Test 8: BattleHeatScorePhysicsAndRacecraft
// -----------------------------------------------------------------------------
IMPLEMENT_SIMPLE_AUTOMATION_TEST(
    FTourTvDirectorBattleHeatScoreTest,
    "UnrealTour.Camera.TvDirector.BattleHeatScorePhysicsAndRacecraft",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)

bool FTourTvDirectorBattleHeatScoreTest::RunTest(const FString& Parameters)
{
    using namespace TourTvDirectorTestsInternal;

    const TSharedRef<const TourCircuit::FTourCircuitSurvey> Silverstone =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
    const double LenM = Silverstone->LengthCm * 0.01;
    const FTourTvDirector::FTuning Tuning;

    // 1. Tight wheel-to-wheel closing battle (< 15 m) vs stagnant gap (> 35 m & 2.0 s gap).
    FTourTvCarSnapshot Lead1 = MakeCarOnSurvey(*Silverstone, 0, 4880.0, -2.0, 52.0, TourRace::ERacecraftState::Defending);
    Lead1.Rank = 1;
    FTourTvCarSnapshot Lead2Close = MakeCarOnSurvey(*Silverstone, 1, 4875.0, +2.0, 57.0, TourRace::ERacecraftState::Overtaking);
    Lead2Close.Rank = 2;
    FTourTvCarSnapshot Lead2Stagnant2s = MakeCarOnSurvey(*Silverstone, 1, 4768.0, -1.0, 52.0, TourRace::ERacecraftState::FreeAir);
    Lead2Stagnant2s.Rank = 2;
    FTourTvCarSnapshot Lead2Medium40m = MakeCarOnSurvey(*Silverstone, 1, 4840.0, -1.0, 52.0, TourRace::ERacecraftState::FreeAir);
    Lead2Medium40m.Rank = 2;

    const double CloseHeat = FTourTvDirector::ComputePairBattleHeatScore(Lead1, Lead2Close, LenM, Tuning, &Silverstone.Get());
    const double Med40Heat = FTourTvDirector::ComputePairBattleHeatScore(Lead1, Lead2Medium40m, LenM, Tuning, &Silverstone.Get());
    const double Stagnant2sHeat = FTourTvDirector::ComputePairBattleHeatScore(Lead1, Lead2Stagnant2s, LenM, Tuning, &Silverstone.Get());

    TestTrue(FString::Printf(TEXT("Wheel-to-wheel closing battle heat (%.1f) >> 40m decay heat (%.1f)"), CloseHeat, Med40Heat),
        CloseHeat > Med40Heat * 3.0 && CloseHeat > 75.0);
    TestTrue(FString::Printf(TEXT("Stagnant 2s lead gap (~112m) scores ~0 (%.2f)"), Stagnant2sHeat),
        Stagnant2sHeat < 1.0);

    // 2. Position stakes multiplier: P1/P2 > P2/P3 podium > P6/P7 midfield for identical fight geometry.
    FTourTvCarSnapshot PodA = Lead1; PodA.Rank = 2;
    FTourTvCarSnapshot PodB = Lead2Close; PodB.Rank = 3;
    FTourTvCarSnapshot MidA = Lead1; MidA.Rank = 6;
    FTourTvCarSnapshot MidB = Lead2Close; MidB.Rank = 7;

    const double LeadBattleHeat = CloseHeat;
    const double PodiumBattleHeat = FTourTvDirector::ComputePairBattleHeatScore(PodA, PodB, LenM, Tuning, &Silverstone.Get());
    const double MidfieldBattleHeat = FTourTvDirector::ComputePairBattleHeatScore(MidA, MidB, LenM, Tuning, &Silverstone.Get());

    TestTrue(FString::Printf(TEXT("Lead P1/P2 (%.1f) > Podium P2/P3 (%.1f) > Midfield P6/P7 (%.1f)"),
        LeadBattleHeat, PodiumBattleHeat, MidfieldBattleHeat),
        LeadBattleHeat > PodiumBattleHeat && PodiumBattleHeat > MidfieldBattleHeat);

    // 3. Intense midfield overtake STILL dominates a stagnant 2-second lead gap.
    TestTrue(FString::Printf(TEXT("Intense midfield overtake (%.1f) beats stagnant 2s lead gap (%.1f)"),
        MidfieldBattleHeat, Stagnant2sHeat),
        MidfieldBattleHeat > Stagnant2sHeat + 60.0);

    // 4. Stalled / retired / off-track penalty prevents fake closing-speed spikes on broken cars.
    FTourTvCarSnapshot StalledCar = MakeCarOnSurvey(*Silverstone, 2, 4885.0, +3.0, 0.5, TourRace::ERacecraftState::FreeAir);
    StalledCar.Rank = 2;
    FTourTvCarSnapshot PassingCar = MakeCarOnSurvey(*Silverstone, 3, 4878.0, -1.5, 62.0, TourRace::ERacecraftState::Overtaking);
    PassingCar.Rank = 1;
    const double StalledPassHeat = FTourTvDirector::ComputePairBattleHeatScore(StalledCar, PassingCar, LenM, Tuning, &Silverstone.Get());
    TestTrue(FString::Printf(TEXT("Passing stalled car heavily penalized (%.2f << healthy battle %.1f)"),
        StalledPassHeat, MidfieldBattleHeat),
        StalledPassHeat < 12.0 && StalledPassHeat < MidfieldBattleHeat * 0.20);

    FTourTvCarSnapshot RetiredCar = Lead2Close;
    RetiredCar.bRetiredOrFinished = true;
    const double RetiredHeat = FTourTvDirector::ComputePairBattleHeatScore(Lead1, RetiredCar, LenM, Tuning, &Silverstone.Get());
    TestTrue(FString::Printf(TEXT("Retired/finished car pair heavily penalized (%.2f < 10.0)"), RetiredHeat), RetiredHeat < 10.0);

    FTourTvCarSnapshot OffTrackCar = Lead2Close;
    OffTrackCar.bOffTrack = true;
    const double OffTrackHeat = FTourTvDirector::ComputePairBattleHeatScore(Lead1, OffTrackCar, LenM, Tuning, &Silverstone.Get());
    TestTrue(FString::Printf(TEXT("Off-track car battle significantly penalized (%.1f < 0.5 * healthy %.1f)"),
        OffTrackHeat, LeadBattleHeat),
        OffTrackHeat < LeadBattleHeat * 0.50);

    return true;
}

// -----------------------------------------------------------------------------
// Test 9: AutoBattleHysteresisAndDwellLock
// -----------------------------------------------------------------------------
IMPLEMENT_SIMPLE_AUTOMATION_TEST(
    FTourTvDirectorAutoBattleHysteresisTest,
    "UnrealTour.Camera.TvDirector.AutoBattleHysteresisAndDwellLock",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)

bool FTourTvDirectorAutoBattleHysteresisTest::RunTest(const FString& Parameters)
{
    using namespace TourTvDirectorTestsInternal;

    const TSharedRef<const TourCircuit::FTourCircuitSurvey> Silverstone =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
    FTourTvDirector Director;
    Director.ConfigureForCircuit(TourTrackRegistry::ETourCircuitId::SilverstoneGP, Silverstone);
    Director.SetAutoBattleEnabled(true);

    // Pair 1 (Cars 0 & 1, P5/P6): solid active midfield battle (~11 m gap).
    // Pair 2 (Cars 2 & 3, P1/P2): hotter lead wheel-to-wheel battle (> +25% heat!).
    auto BuildGrid = [&](double MidGapM, bool bMakeLeadHotter) -> TArray<FTourTvCarSnapshot>
    {
        TArray<FTourTvCarSnapshot> Cars;
        FTourTvCarSnapshot C0 = MakeCarOnSurvey(*Silverstone, 0, 1500.0, -1.0, 54.0, TourRace::ERacecraftState::Defending);
        C0.Rank = 5;
        FTourTvCarSnapshot C1 = MakeCarOnSurvey(*Silverstone, 1, 1500.0 - MidGapM, +1.0, 55.0,
            MidGapM < 20.0 ? TourRace::ERacecraftState::Drafting : TourRace::ERacecraftState::FreeAir);
        C1.Rank = 6;

        FTourTvCarSnapshot C2 = MakeCarOnSurvey(*Silverstone, 2, 4880.0, -2.0, 52.0,
            bMakeLeadHotter ? TourRace::ERacecraftState::SideBySide : TourRace::ERacecraftState::Defending);
        C2.Rank = 1;
        FTourTvCarSnapshot C3 = MakeCarOnSurvey(*Silverstone, 3, bMakeLeadHotter ? 4875.5 : 4862.0, +2.0,
            bMakeLeadHotter ? 58.0 : 53.0,
            bMakeLeadHotter ? TourRace::ERacecraftState::Overtaking : TourRace::ERacecraftState::Drafting);
        C3.Rank = 2;

        Cars.Add(C0);
        Cars.Add(C1);
        Cars.Add(C2);
        Cars.Add(C3);
        return Cars;
    };

    // 1. Minimum 6.0 s dwell lock: while current focus (Car 0) is still in an active battle (< 45 m),
    //    Auto-Battle MUST NOT switch before 6.0 s even though Pair 2 is much hotter!
    int32 FocusIdx = 0;
    TArray<FTourTvCarSnapshot> Cars = BuildGrid(/*MidGapM=*/11.0, /*bMakeLeadHotter=*/true);
    bool bSwitchedBeforeMinDwell = false;
    for (int32 Step = 0; Step < 55; ++Step) // 5.5 s (< 6.0 s MinDwellS)
    {
        const FTourTvAutoBattleDecision Dec = Director.EvaluateAutoBattle(0.10, FocusIdx, Cars);
        if (Dec.bShouldSwitchFocusCar)
        {
            bSwitchedBeforeMinDwell = true;
            FocusIdx = Dec.RecommendedFocusCarIndex;
        }
    }
    TestFalse(TEXT("Focus-car 6.0s dwell lock blocked early switch while current battle active"), bSwitchedBeforeMinDwell);
    TestEqual(TEXT("Still on Car 0 at t=5.5s"), FocusIdx, 0);

    // Once dwell passes 6.0 s, the >+25% hotter P1/P2 battle triggers a single clean switch!
    bool bSwitchedAfterMinDwell = false;
    for (int32 Step = 0; Step < 10; ++Step) // +1.0 s -> total 6.5 s
    {
        const FTourTvAutoBattleDecision Dec = Director.EvaluateAutoBattle(0.10, FocusIdx, Cars);
        if (Dec.bShouldSwitchFocusCar)
        {
            bSwitchedAfterMinDwell = true;
            FocusIdx = Dec.RecommendedFocusCarIndex;
            break;
        }
    }
    TestTrue(TEXT("Cleanly switched to >+25% hotter lead battle after 6.0s dwell lock"), bSwitchedAfterMinDwell);
    TestTrue(TEXT("Focus moved into lead battle pair (Car 2 or 3)"), FocusIdx == 2 || FocusIdx == 3);

    // 2. Anti-ping-pong +25% challenger margin: two nearly-equal battles (only ~10% apart) NEVER oscillate.
    FTourTvDirector MarginDir;
    MarginDir.ConfigureForCircuit(TourTrackRegistry::ETourCircuitId::SilverstoneGP, Silverstone);
    MarginDir.SetAutoBattleEnabled(true);
    TArray<FTourTvCarSnapshot> CloseMarginCars;
    FTourTvCarSnapshot A0 = MakeCarOnSurvey(*Silverstone, 0, 1500.0, -1.8, 54.0, TourRace::ERacecraftState::SideBySide);
    A0.Rank = 2; // Podium (1.18x)
    FTourTvCarSnapshot A1 = MakeCarOnSurvey(*Silverstone, 1, 1495.5, +1.8, 55.5, TourRace::ERacecraftState::Overtaking);
    A1.Rank = 3;
    FTourTvCarSnapshot B0 = MakeCarOnSurvey(*Silverstone, 2, 3600.0, -1.8, 54.0, TourRace::ERacecraftState::SideBySide);
    B0.Rank = 1; // Lead (1.35x -> only ~14% higher than 1.18x, strictly < +25% margin!)
    FTourTvCarSnapshot B1 = MakeCarOnSurvey(*Silverstone, 3, 3595.5, +1.8, 55.5, TourRace::ERacecraftState::Overtaking);
    B1.Rank = 2;
    CloseMarginCars = { A0, A1, B0, B1 };

    int32 MarginFocus = 0;
    int32 MarginSwitches = 0;
    for (int32 Step = 0; Step < 120; ++Step) // 12.0 s well past MinDwellS
    {
        const FTourTvAutoBattleDecision Dec = MarginDir.EvaluateAutoBattle(0.10, MarginFocus, CloseMarginCars);
        if (Dec.bShouldSwitchFocusCar)
        {
            ++MarginSwitches;
            MarginFocus = Dec.RecommendedFocusCarIndex;
        }
    }
    TestEqual(TEXT("Zero ping-pong switches when challenger margin is < +25% (~14%)"), MarginSwitches, 0);

    // 3. Break-apart exception: current battle breaks apart > 45 m while challenger is wheel-to-wheel -> switches early (< 6.0 s).
    FTourTvDirector BreakDir;
    BreakDir.ConfigureForCircuit(TourTrackRegistry::ETourCircuitId::SilverstoneGP, Silverstone);
    BreakDir.SetAutoBattleEnabled(true);
    TArray<FTourTvCarSnapshot> BreakCars = BuildGrid(/*MidGapM=*/62.0, /*bMakeLeadHotter=*/true);
    int32 BreakFocus = 0;
    double SwitchTimeS = -1.0;
    for (int32 Step = 1; Step <= 45; ++Step) // up to 4.5 s (< 6.0 s)
    {
        const FTourTvAutoBattleDecision Dec = BreakDir.EvaluateAutoBattle(0.10, BreakFocus, BreakCars);
        if (Dec.bShouldSwitchFocusCar)
        {
            SwitchTimeS = double(Step) * 0.10;
            BreakFocus = Dec.RecommendedFocusCarIndex;
            break;
        }
    }
    TestTrue(FString::Printf(TEXT("Break-apart (>45m) + wheel-to-wheel challenger switched early at t=%.2fs (< 6.0s)"), SwitchTimeS),
        SwitchTimeS >= 1.95 && SwitchTimeS < 4.5);
    TestTrue(TEXT("Break-apart switch landed on wheel-to-wheel pair (Car 2 or 3)"), BreakFocus == 2 || BreakFocus == 3);

    return true;
}

// -----------------------------------------------------------------------------
// Test 10: ManualOverrideCooldownAndToggleCompatibility
// -----------------------------------------------------------------------------
IMPLEMENT_SIMPLE_AUTOMATION_TEST(
    FTourTvDirectorManualOverrideTest,
    "UnrealTour.Camera.TvDirector.ManualOverrideCooldownAndToggle",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)

bool FTourTvDirectorManualOverrideTest::RunTest(const FString& Parameters)
{
    using namespace TourTvDirectorTestsInternal;

    const TSharedRef<const TourCircuit::FTourCircuitSurvey> Silverstone =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
    FTourTvDirector Director;
    Director.ConfigureForCircuit(TourTrackRegistry::ETourCircuitId::SilverstoneGP, Silverstone);

    // 1. Wave 1 backward compatibility: Auto-Battle defaults OFF and NEVER steals focus.
    TestFalse(TEXT("Auto-Battle defaults OFF for Wave 1 deterministic compatibility"), Director.IsAutoBattleEnabled());

    TArray<FTourTvCarSnapshot> Cars;
    FTourTvCarSnapshot Isolated = MakeCarOnSurvey(*Silverstone, 0, 1200.0, 0.0, 55.0, TourRace::ERacecraftState::FreeAir);
    Isolated.Rank = 6;
    FTourTvCarSnapshot BattleA = MakeCarOnSurvey(*Silverstone, 1, 4880.0, -2.0, 52.0, TourRace::ERacecraftState::SideBySide);
    BattleA.Rank = 1;
    FTourTvCarSnapshot BattleB = MakeCarOnSurvey(*Silverstone, 2, 4876.0, +2.0, 58.0, TourRace::ERacecraftState::Overtaking);
    BattleB.Rank = 2;
    Cars = { Isolated, BattleA, BattleB };

    for (int32 Step = 0; Step < 100; ++Step) // 10.0 s with Auto-Battle OFF
    {
        const FTourTvAutoBattleDecision Dec = Director.EvaluateAutoBattle(0.10, 0, Cars);
        TestFalse(TEXT("Auto-Battle OFF never switches focus car"), Dec.bShouldSwitchFocusCar);
    }

    // 2. Input toggle helper checks (B / Gamepad X only active in Spectate TV mode, never in menu/inspect).
    TestTrue(TEXT("Key B toggles Auto-Battle in Spectate TV mode"),
        FTourTvDirector::ShouldToggleAutoBattleOnInput(false, false, true, true, false));
    TestTrue(TEXT("Gamepad FaceButton_Left toggles Auto-Battle in Spectate TV mode"),
        FTourTvDirector::ShouldToggleAutoBattleOnInput(false, false, true, false, true));
    TestFalse(TEXT("Toggle blocked when menu open"),
        FTourTvDirector::ShouldToggleAutoBattleOnInput(true, false, true, true, true));
    TestFalse(TEXT("Toggle blocked when inspect active"),
        FTourTvDirector::ShouldToggleAutoBattleOnInput(false, true, true, true, true));
    TestFalse(TEXT("Toggle blocked outside TV Broadcast camera"),
        FTourTvDirector::ShouldToggleAutoBattleOnInput(false, false, false, true, true));

    // 3. Toggle ON -> user manually overrides to isolated Car 0 -> MUST hold full 12.0 s cooldown!
    Director.ToggleAutoBattle();
    TestTrue(TEXT("ToggleAutoBattle enabled Auto-Battle"), Director.IsAutoBattleEnabled());
    Director.NotifyManualFocusOverride();
    TestTrue(TEXT("Manual override immediately activates HOLD state"), Director.IsManualOverrideHoldActive());
    TestNearlyEqual(TEXT("Manual override cooldown initialized to 12.0 s"), Director.GetManualOverrideRemainingS(), 12.0, 1.e-3);

    // Confirm immediate rig cut fires on next Update() for the user's chosen car.
    FTourTvDirectorInput OverrideIn;
    OverrideIn.Dt = 0.05;
    OverrideIn.Focus = Isolated;
    OverrideIn.Rivals.Add(BattleA);
    OverrideIn.Rivals.Add(BattleB);
    const FTourTvDirectorOutput CutOut = Director.Update(OverrideIn);
    TestTrue(TEXT("Manual override triggers immediate zero-delay camera cut"), CutOut.bCameraCutThisFrame);

    // Simulate 11.8 s (< 12.0 s cooldown): Auto-Battle MUST NEVER steal focus from Car 0!
    int32 FocusIdx = 0;
    bool bStoleDuringCooldown = false;
    for (int32 Step = 0; Step < 118; ++Step) // 11.8 s
    {
        const FTourTvAutoBattleDecision Dec = Director.EvaluateAutoBattle(0.10, FocusIdx, Cars);
        if (Dec.bShouldSwitchFocusCar)
        {
            bStoleDuringCooldown = true;
            FocusIdx = Dec.RecommendedFocusCarIndex;
        }
        TestTrue(TEXT("HOLD flag remains active throughout cooldown"), Dec.bManualOverrideHold);
    }
    TestFalse(TEXT("Auto-Battle NEVER steals focus during 12.0s manual override cooldown"), bStoleDuringCooldown);
    TestEqual(TEXT("Focus stayed locked on user-chosen Car 0"), FocusIdx, 0);

    // Advance past 12.0 s cooldown (+0.5 s -> 12.3 s): HOLD expires and Auto-Battle resumes switching!
    bool bResumedAfterCooldown = false;
    for (int32 Step = 0; Step < 6; ++Step)
    {
        const FTourTvAutoBattleDecision Dec = Director.EvaluateAutoBattle(0.10, FocusIdx, Cars);
        if (Dec.bShouldSwitchFocusCar)
        {
            bResumedAfterCooldown = true;
            FocusIdx = Dec.RecommendedFocusCarIndex;
            TestFalse(TEXT("HOLD flag cleared once cooldown expired"), Dec.bManualOverrideHold);
            break;
        }
    }
    TestTrue(TEXT("Auto-Battle cleanly resumed and switched to live battle after 12.0s cooldown"), bResumedAfterCooldown);
    TestTrue(TEXT("Switched to live battle car (Car 1 or 2)"), FocusIdx == 1 || FocusIdx == 2);

    // Toggle OFF cleanly disables Auto-Battle and clears any hold state.
    Director.ToggleAutoBattle();
    TestFalse(TEXT("ToggleAutoBattle cleanly disabled Auto-Battle"), Director.IsAutoBattleEnabled());
    TestFalse(TEXT("Disabling Auto-Battle clears manual override hold"), Director.IsManualOverrideHoldActive());

    return true;
}

// -----------------------------------------------------------------------------
// Test 11: ReplaySnapshotPodAndZhCnEnglishHud
// -----------------------------------------------------------------------------
IMPLEMENT_SIMPLE_AUTOMATION_TEST(
    FTourTvDirectorReplaySnapshotAndHudTest,
    "UnrealTour.Camera.TvDirector.ReplaySnapshotPodAndZhCnEnglishHud",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)

bool FTourTvDirectorReplaySnapshotAndHudTest::RunTest(const FString& Parameters)
{
    using namespace TourTvDirectorTestsInternal;

    // Compile-time proof that FTourTvDirectorSnapshot is trivially-copyable zero-alloc POD.
    static_assert(std::is_trivially_copyable_v<FTourTvDirectorSnapshot>,
        "FTourTvDirectorSnapshot must be trivially copyable POD");

    const TSharedRef<const TourCircuit::FTourCircuitSurvey> Silverstone =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
    FTourTvDirector Director;
    Director.ConfigureForCircuit(TourTrackRegistry::ETourCircuitId::SilverstoneGP, Silverstone);
    Director.SetAutoBattleEnabled(true);

    // 1. Verify FTourTvDirectorSnapshot stays 100% synced with live output, hard-cut flag, and battle heat.
    FTourTvCarSnapshot Focus = MakeCarOnSurvey(*Silverstone, 1, 4885.0, -2.0, 54.0, TourRace::ERacecraftState::SideBySide);
    Focus.Rank = 1;
    FTourTvCarSnapshot Rival = MakeCarOnSurvey(*Silverstone, 2, 4880.0, +2.0, 57.0, TourRace::ERacecraftState::Overtaking);
    Rival.Rank = 2;

    FTourTvDirectorInput In;
    In.Dt = 0.05;
    In.Focus = Focus;
    In.Rivals.Add(Rival);
    const FTourTvDirectorOutput CutOut = Director.Update(In);
    const FTourTvDirectorSnapshot CutSnap = Director.GetTvDirectorSnapshot();

    TestEqual(TEXT("Snapshot ActiveRigId matches output"), CutSnap.ActiveRigId, CutOut.ActiveRigId);
    TestEqual(TEXT("Snapshot ZoneCode matches output"), FString(CutSnap.ZoneCode), CutOut.HudZoneLabel);
    TestNearlyEqual(TEXT("Snapshot CameraLocationCm.X matches"), CutSnap.CameraLocationCm.X, CutOut.CamWorldPosCm.X, 1.e-3);
    TestNearlyEqual(TEXT("Snapshot CameraRotationDeg.Yaw matches"), CutSnap.CameraRotationDeg.Yaw, CutOut.CamWorldRot.Yaw, 1.e-3);
    TestNearlyEqual(TEXT("Snapshot FovDeg matches"), CutSnap.FovDeg, CutOut.HorizontalFovDeg, 1.e-3f);
    TestEqual(TEXT("Snapshot FocusCarIndex matches"), CutSnap.FocusCarIndex, 1);
    TestEqual(TEXT("Snapshot SecondaryCarIndex matches battle rival"), CutSnap.SecondaryCarIndex, 2);
    TestTrue(FString::Printf(TEXT("Snapshot BattleHeatScore populated (%.1f > 70)"), CutSnap.BattleHeatScore), CutSnap.BattleHeatScore > 70.0f);
    TestTrue(TEXT("Snapshot bHardCutThisFrame true on initial cut"), CutSnap.bHardCutThisFrame);
    TestTrue(TEXT("Snapshot bAutoBattleEnabled true"), CutSnap.bAutoBattleEnabled);
    TestFalse(TEXT("Snapshot bManualOverrideHold false"), CutSnap.bManualOverrideHold);
    TestTrue(TEXT("Snapshot TimestampSec advanced (> 0)"), CutSnap.TimestampSec > 0.0);

    // Next steady frame: bHardCutThisFrame must clear to false and TimestampSec must advance!
    const FTourTvDirectorOutput SteadyOut = Director.Update(In);
    const FTourTvDirectorSnapshot SteadySnap = Director.GetTvDirectorSnapshot();
    TestFalse(TEXT("Snapshot bHardCutThisFrame false on steady frame"), SteadySnap.bHardCutThisFrame);
    TestFalse(TEXT("Output bCameraCutThisFrame matches snapshot"), SteadyOut.bCameraCutThisFrame);
    TestTrue(TEXT("Snapshot TimestampSec monotonically increased"), SteadySnap.TimestampSec > CutSnap.TimestampSec);

    // Manual override updates bManualOverrideHold immediately in snapshot.
    Director.NotifyManualFocusOverride();
    Director.Update(In);
    const FTourTvDirectorSnapshot HoldSnap = Director.GetTvDirectorSnapshot();
    TestTrue(TEXT("Snapshot bManualOverrideHold true during manual override cooldown"), HoldSnap.bManualOverrideHold);
    TestTrue(TEXT("Snapshot bHardCutThisFrame true on manual focus cut"), HoldSnap.bHardCutThisFrame);

    // Verify TourReplay::ITourReplayTvDirectorHook consumer contract receives exact POD copy.
    struct FTestReplaySubscriber final : public TourReplay::ITourReplayTvDirectorHook
    {
        int32 Count = 0;
        FTourTvDirectorSnapshot Last{};
        virtual void OnTvDirectorSnapshot(const FTourTvDirectorSnapshot& Snapshot) override
        {
            ++Count;
            Last = Snapshot;
        }
    };
    FTestReplaySubscriber Subscriber;
    Subscriber.OnTvDirectorSnapshot(HoldSnap);
    TestEqual(TEXT("Replay subscriber received snapshot"), Subscriber.Count, 1);
    TestEqual(TEXT("Replay subscriber copy matches RigId"), Subscriber.Last.ActiveRigId, HoldSnap.ActiveRigId);
    TestEqual(TEXT("Replay subscriber copy matches FocusCarIndex"), Subscriber.Last.FocusCarIndex, HoldSnap.FocusCarIndex);

    // 2. STRICT OWNER RULE: Zero Chinese / CJK characters on TV HUD badge even when UI language is zh-CN!
    const ETourLanguage SavedLang = TourLoc::GetLanguage();
    TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);

    auto HasAnyCjkCharacter = [](const FString& Text) -> bool
    {
        for (const TCHAR Ch : Text)
        {
            const uint32 Code = uint32(Ch);
            if ((Code >= 0x2E80U && Code <= 0x9FFFU)
                || (Code >= 0x3400U && Code <= 0x4DBFU)
                || (Code >= 0xF900U && Code <= 0xFAFFU)
                || (Code >= 0xFF00U && Code <= 0xFFEFU))
            {
                return true;
            }
        }
        return false;
    };

    const FString OffBadge = FTourTvDirector::FormatHudBadgeLabel(TEXT("STOWE"), false, false);
    const FString AutoBadge = FTourTvDirector::FormatHudBadgeLabel(TEXT("STOWE"), true, false);
    const FString HoldBadge = FTourTvDirector::FormatHudBadgeLabel(TEXT("STOWE"), true, true);

    TestEqual(TEXT("Wave 1 OFF badge format under zh-CN"), OffBadge, FString(TEXT("TV CAM \u00B7 STOWE")));
    TestEqual(TEXT("Wave 2 AUTO badge format under zh-CN"), AutoBadge, FString(TEXT("TV CAM \u00B7 STOWE \u00B7 AUTO")));
    TestEqual(TEXT("Wave 2 HOLD badge format under zh-CN"), HoldBadge, FString(TEXT("TV CAM \u00B7 STOWE \u00B7 HOLD")));
    TestFalse(TEXT("OFF badge contains 0 CJK chars under zh-CN"), HasAnyCjkCharacter(OffBadge));
    TestFalse(TEXT("AUTO badge contains 0 CJK chars under zh-CN"), HasAnyCjkCharacter(AutoBadge));
    TestFalse(TEXT("HOLD badge contains 0 CJK chars under zh-CN"), HasAnyCjkCharacter(HoldBadge));

    // Verify every single curated rig across all 4 circuits formats to 0 CJK chars under zh-CN.
    const TourTrackRegistry::ETourCircuitId Circuits[4] = {
        TourTrackRegistry::ETourCircuitId::SilverstoneGP,
        TourTrackRegistry::ETourCircuitId::SpaFrancorchamps,
        TourTrackRegistry::ETourCircuitId::SuzukaGP,
        TourTrackRegistry::ETourCircuitId::MonzaGP
    };
    for (const TourTrackRegistry::ETourCircuitId CId : Circuits)
    {
        for (const FTourTvCameraRig& Rig : TourTvCameraRigs::GetCuratedRigs(CId))
        {
            const FString LabelAuto = FTourTvDirector::FormatHudBadgeLabel(FString(Rig.HudZoneLabel), true, false);
            const FString LabelHold = FTourTvDirector::FormatHudBadgeLabel(FString(Rig.HudZoneLabel), true, true);
            TestFalse(FString::Printf(TEXT("Rig %s AUTO badge has 0 CJK chars under zh-CN"), *Rig.RigId.ToString()),
                HasAnyCjkCharacter(LabelAuto));
            TestFalse(FString::Printf(TEXT("Rig %s HOLD badge has 0 CJK chars under zh-CN"), *Rig.RigId.ToString()),
                HasAnyCjkCharacter(LabelHold));
        }
    }

    TourLoc::SetLanguage(SavedLang);
    return true;
}

// =============================================================================
// MONZA GP WAVE 2B TESTS (Bot Item 382): Sopraelevata Overhead Safety, Canopy
// Clearance, 315+ kph Pan/FOV Tracking, and 45 m Slipstream Auto-Battle
// =============================================================================

// -----------------------------------------------------------------------------
// Test 12: MonzaSopraelevataAndCanopySafety
// -----------------------------------------------------------------------------
IMPLEMENT_SIMPLE_AUTOMATION_TEST(
    FTourTvDirectorMonzaSopraelevataCanopyTest,
    "UnrealTour.Camera.TvDirector.MonzaSopraelevataAndCanopySafety",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)

bool FTourTvDirectorMonzaSopraelevataCanopyTest::RunTest(const FString& Parameters)
{
    using namespace TourTvDirectorTestsInternal;
    using namespace TourCircuit::MonzaMeta;

    const TSharedRef<const TourCircuit::FTourCircuitSurvey> Monza =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::MonzaGP);
    TestFalse(TEXT("Monza Crossover.bActive strictly false (non-drivable viaduct)"), Monza->Crossover.bActive);
    TestTrue(TEXT("Monza OverheadStructures populated with Sopraelevata"), Monza->OverheadStructures.Num() >= 1);

    FTourTvDirector Director;
    Director.ConfigureForCircuit(TourTrackRegistry::ETourCircuitId::MonzaGP, Monza);
    TestEqual(TEXT("Monza uses exact 17 curated rigs (0 blind PROC_BACKUP)"), Director.GetRigCount(), 17);

    // 1. Verify all 4 bIsBackupSafe cranes sit strictly inside Wave 1's 4 forest-free crane pockets (R = 45 m).
    int32 BackupCraneCount = 0;
    for (int32 I = 0; I < Director.GetRigCount(); ++I)
    {
        const FTourTvCameraRig& Spec = Director.GetRigs()[I];
        if (!Spec.bIsBackupSafe) continue;
        ++BackupCraneCount;
        const FVector BasePos = Director.GetRigBaseWorldPosCm(I);
        bool bInsidePocket = false;
        for (const FMonzaCranePocket& Pocket : CranePockets)
        {
            const double Dist2DCm = FVector2D::Distance(FVector2D(BasePos.X, BasePos.Y), FVector2D(Pocket.XCm, Pocket.YCm));
            if (Dist2DCm < Pocket.RadiusCm)
            {
                bInsidePocket = true;
                break;
            }
        }
        TestTrue(FString::Printf(TEXT("Backup crane %s sits strictly inside a verified forest-free CranePocket"), *Spec.RigId.ToString()),
            bInsidePocket);
    }
    TestEqual(TEXT("Monza provides 4 verified infield bIsBackupSafe cranes"), BackupCraneCount, 4);

    // 2. Sopraelevata viaduct analytical LOS & ceiling clamp at 317 kph (88 m/s) WITHOUT Crossover.bActive!
    const TourCircuit::FOverheadStructureZone& Viaduct = Monza->OverheadStructures[0];
    const double MaxAllowedUnderpassCamZ = Viaduct.SoffitZCm - 45.0;
    bool bSawPortalRig = false;
    bool bPortalActiveBeforeBridge = false;

    for (double S = 3080.0; S <= 3460.0; S += 4.4)
    {
        FTourTvDirectorInput In;
        In.Dt = 0.05; // 88 m/s * 0.05 s = 4.4 m/step
        In.Focus = MakeCarOnSurvey(*Monza, 0, S, 0.0, 88.0);
        const FTourTvDirectorOutput Out = Director.Update(In);
        TestTrue(TEXT("Monza Serraglio step valid"), Out.bValid);

        if (S >= Viaduct.StartM - 30.0 && S < Viaduct.StartM && Out.ActiveRigId == FName(TEXT("MNZ_12_SerraglioPortal")))
        {
            bPortalActiveBeforeBridge = true;
        }
        if (S >= Viaduct.StartM && S <= Viaduct.EndM)
        {
            TestTrue(FString::Printf(TEXT("Monza bridge s=%.1fm CamZ=%.1f < Soffit-45 (%.1f)"),
                S, Out.CamWorldPosCm.Z, MaxAllowedUnderpassCamZ),
                Out.CamWorldPosCm.Z < MaxAllowedUnderpassCamZ);
            TestFalse(TEXT("Upstream Serraglio rig excluded under Sopraelevata"),
                Out.ActiveRigId == FName(TEXT("MNZ_11_SerraglioApproach")));
            TestFalse(TEXT("Downstream Ascari Entry rig excluded under Sopraelevata"),
                Out.ActiveRigId == FName(TEXT("MNZ_13_AscariEntry")));
            TestFalse(TEXT("Downstream Ascari Crane excluded under Sopraelevata"),
                Out.ActiveRigId == FName(TEXT("MNZ_14_VarianteAscari")));
            TestFalse(TEXT("Sightline clear of Sopraelevata solid deck slab"),
                FTourTvDirector::DoesSegmentIntersectOverheadStructure(
                    Viaduct, Out.CamWorldPosCm, In.Focus.WorldPosCm + FVector(0.0, 0.0, 115.0)));
            if (Out.ActiveRigId == FName(TEXT("MNZ_12_SerraglioPortal")))
            {
                bSawPortalRig = true;
            }
        }
    }
    TestTrue(TEXT("MNZ_12_SerraglioPortal activated early before Sopraelevata at 317 kph"), bPortalActiveBeforeBridge);
    TestTrue(TEXT("MNZ_12_SerraglioPortal active through Sopraelevata viaduct"), bSawPortalRig);

    // Direct overhead soffit clamp & deck intersection verification (TV Director + Chase Camera).
    const FVector UnderCarCm = Monza->TransformAtStationCm(SopraelevataCenterM * 100.0, 0.0, 115.0).GetLocation();
    const FVector AboveViaductCamCm(UnderCarCm.X, UnderCarCm.Y, Viaduct.SoffitZCm + 400.0);
    TestTrue(TEXT("Overhead deck guard detects sightline through Sopraelevata deck"),
        FTourTvDirector::DoesSegmentIntersectOverheadStructure(Viaduct, AboveViaductCamCm, UnderCarCm));

    FVector ClampedTvCam = AboveViaductCamCm;
    TestTrue(TEXT("TV Director overhead soffit clamp engages inside Sopraelevata AABB"),
        FTourTvDirector::ClampCameraUnderOverheadSoffit(Viaduct, SopraelevataCenterM, ClampedTvCam, 45.0, Monza->LengthCm * 0.01));
    TestNearlyEqual(TEXT("TV clamped Z = SoffitZ - 45 cm"), ClampedTvCam.Z, Viaduct.SoffitZCm - 45.0, 1.e-3);

    FVector ClampedChaseCam = AboveViaductCamCm;
    TestTrue(TEXT("Chase camera overhead soffit clamp engages inside Sopraelevata AABB"),
        FTourChaseCamera::ClampOverheadStructureCeiling(Viaduct, SopraelevataCenterM, ClampedChaseCam, Monza->LengthCm * 0.01));
    TestNearlyEqual(TEXT("Chase clamped Z = SoffitZ - 45 cm"), ClampedChaseCam.Z, Viaduct.SoffitZCm - 45.0, 1.e-3);

    // 3. Curva Grande & Lesmo parkland canopy safety: ALL rigs active in forest corridors stay <= 5.5 m!
    FTourTvDirector CanopyDir;
    CanopyDir.ConfigureForCircuit(TourTrackRegistry::ETourCircuitId::MonzaGP, Monza);
    for (double S = 0.0; S < Monza->LengthCm * 0.01; S += 4.4)
    {
        FTourTvDirectorInput In;
        In.Dt = 0.05;
        In.Focus = MakeCarOnSurvey(*Monza, 0, S, 0.0, 88.0);
        const FTourTvDirectorOutput Out = CanopyDir.Update(In);
        TestTrue(TEXT("Monza full-lap step valid"), Out.bValid);

        const bool bInCurvaGrandeForest = (S >= 690.0 && S <= 1450.0);
        const bool bInLesmoForest = (S >= 2050.0 && S <= 2630.0);
        if (bInCurvaGrandeForest || bInLesmoForest)
        {
            const FTourTvCameraRig& ActiveSpec = CanopyDir.GetRigs()[Out.ActiveRigIndex];
            TestTrue(FString::Printf(TEXT("Parkland s=%.1fm rig %s H=%.1fm <= 5.5m (below canopy)"),
                S, *ActiveSpec.RigId.ToString(), ActiveSpec.HeightAboveRoadM),
                ActiveSpec.HeightAboveRoadM <= 5.5);
        }
    }

    return true;
}

// -----------------------------------------------------------------------------
// Test 13: MonzaHighSpeedPanAndZoom
// -----------------------------------------------------------------------------
IMPLEMENT_SIMPLE_AUTOMATION_TEST(
    FTourTvDirectorMonzaHighSpeedPanZoomTest,
    "UnrealTour.Camera.TvDirector.MonzaHighSpeedPanAndZoom",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)

bool FTourTvDirectorMonzaHighSpeedPanZoomTest::RunTest(const FString& Parameters)
{
    using namespace TourTvDirectorTestsInternal;

    const TSharedRef<const TourCircuit::FTourCircuitSurvey> Monza =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::MonzaGP);
    constexpr double Dt = 1.0 / 60.0;

    // 1. 90 m/s (324 kph) telephoto pass-by on MNZ_03_RettifiloBraking (Anchor = 495 m):
    //    verify angular-velocity feedforward + adaptive damping keeps car inside UV.X in [0.15, 0.85]
    //    and relaxed 1.6 s FrontApproach pass-by cuts within <= 0.35 s after passing abeam!
    {
        FTourTvDirector Director;
        Director.ConfigureForCircuit(TourTrackRegistry::ETourCircuitId::MonzaGP, Monza);
        constexpr double SpeedMps = 90.0;

        FTourTvDirectorInput PrimeIn;
        PrimeIn.Dt = Dt;
        PrimeIn.Focus = MakeCarOnSurvey(*Monza, 0, 290.0, 0.0, SpeedMps);
        FTourTvDirectorOutput Out;
        TestTrue(TEXT("Prime MNZ_03_RettifiloBraking"),
            Director.ForceSelectRigById(FName(TEXT("MNZ_03_RettifiloBraking")), PrimeIn, Out));

        double MinUvX = 1.0, MaxUvX = 0.0;
        double PassedAbeamAtS = -1.0;
        double CutAfterPassDelayS = -1.0;
        double SimTimeS = 0.0;

        for (double S = 291.5; S <= 550.0; S += SpeedMps * Dt)
        {
            SimTimeS += Dt;
            FTourTvDirectorInput In;
            In.Dt = Dt;
            In.Focus = MakeCarOnSurvey(*Monza, 0, S, 0.0, SpeedMps);
            Out = Director.Update(In);
            TestTrue(TEXT("90 m/s pass-by output valid"), Out.bValid);

            if (Out.ActiveRigId == FName(TEXT("MNZ_03_RettifiloBraking")))
            {
                const double DistM = FVector::Dist(Out.CamWorldPosCm, In.Focus.WorldPosCm) * 0.01;
                if (DistM >= 16.0)
                {
                    FVector2D UV;
                    const bool bInFront = FTourTvDirector::ProjectWorldPointToViewportUV(
                        Out.CamWorldPosCm, Out.CamWorldRot, Out.HorizontalFovDeg,
                        In.Focus.WorldPosCm + FVector(0.0, 0.0, 62.0), UV);
                    TestTrue(TEXT("90 m/s car stays in front of telephoto lens"), bInFront);
                    MinUvX = FMath::Min(MinUvX, UV.X);
                    MaxUvX = FMath::Max(MaxUvX, UV.X);
                }
                if (S >= 495.0 && PassedAbeamAtS < 0.0)
                {
                    PassedAbeamAtS = SimTimeS;
                }
            }
            else if (PassedAbeamAtS >= 0.0 && CutAfterPassDelayS < 0.0)
            {
                CutAfterPassDelayS = SimTimeS - PassedAbeamAtS;
                break;
            }
        }

        TestTrue(FString::Printf(TEXT("90 m/s telephoto tracking UV.X [%.3f, %.3f] inside [0.15, 0.85]"), MinUvX, MaxUvX),
            MinUvX >= 0.15 && MaxUvX <= 0.85);
        TestTrue(FString::Printf(TEXT("High-speed bFrontPassedBy cut within <= 0.35s after abeam (%.3fs)"), CutAfterPassDelayS),
            CutAfterPassDelayS >= 0.0 && CutAfterPassDelayS <= 0.35);
    }

    // 2. Rettifilo 324 -> 65 kph heavy braking FOV smoothness (smooth d < 90 m pre-widening + <= 38 deg/s slew clamp).
    {
        FTourTvDirector Director;
        Director.ConfigureForCircuit(TourTrackRegistry::ETourCircuitId::MonzaGP, Monza);
        double S = 320.0;
        double V = 90.0; // 324 kph

        FTourTvDirectorInput PrimeIn;
        PrimeIn.Dt = Dt;
        PrimeIn.Focus = MakeCarOnSurvey(*Monza, 0, S, -1.5, V);
        FTourTvDirectorOutput Out;
        TestTrue(TEXT("Prime MNZ_03_RettifiloBraking for braking zoom test"),
            Director.ForceSelectRigById(FName(TEXT("MNZ_03_RettifiloBraking")), PrimeIn, Out));

        double PrevFov = Out.HorizontalFovDeg;
        double MaxFovStepDeg = 0.0;
        double FovAt80m = 0.0;
        double FovAt45m = 0.0;

        for (int32 Step = 0; Step < 210 && S <= 492.0; ++Step)
        {
            // Brake hard at -22 m/s^2 past s = 355 m down to 18 m/s (65 kph).
            if (S >= 355.0)
            {
                V = FMath::Max(18.0, V - 22.0 * Dt);
            }
            S += V * Dt;

            FTourTvDirectorInput In;
            In.Dt = Dt;
            In.Focus = MakeCarOnSurvey(*Monza, 0, S, -1.5, V);
            // Trailing rival compresses from 22 m -> 9 m under braking to stress battle FOV transition!
            const double RivalGapM = FMath::Clamp(9.0 + (V - 18.0) * 0.18, 8.5, 22.0);
            In.Rivals.Add(MakeCarOnSurvey(*Monza, 1, S - RivalGapM, +1.8, V + 1.5, TourRace::ERacecraftState::Overtaking));

            Out = Director.Update(In);
            TestTrue(TEXT("Braking zoom step valid"), Out.bValid);
            TestTrue(TEXT("Braking FOV bounded in [24, 60]"),
                Out.HorizontalFovDeg >= 24.0f && Out.HorizontalFovDeg <= 60.0f);

            if (!Out.bCameraCutThisFrame)
            {
                MaxFovStepDeg = FMath::Max(MaxFovStepDeg, FMath::Abs(double(Out.HorizontalFovDeg) - PrevFov));
            }
            const double DistM = FVector::Dist(Out.CamWorldPosCm, In.Focus.WorldPosCm) * 0.01;
            if (FovAt80m <= 0.0 && DistM <= 80.0) FovAt80m = Out.HorizontalFovDeg;
            if (FovAt45m <= 0.0 && DistM <= 45.0) FovAt45m = Out.HorizontalFovDeg;
            PrevFov = Out.HorizontalFovDeg;
        }

        TestTrue(FString::Printf(TEXT("Smooth FOV pre-widening engaged before 45m (80m=%.2f -> 45m=%.2f)"), FovAt80m, FovAt45m),
            FovAt45m > FovAt80m + 1.5);
        TestTrue(FString::Printf(TEXT("Max braking FOV step %.3f deg/frame <= 0.70 deg (<= 38 deg/s slew)"), MaxFovStepDeg),
            MaxFovStepDeg <= 0.70);
    }

    return true;
}

// -----------------------------------------------------------------------------
// Test 14: MonzaSlipstreamAutoBattle
// -----------------------------------------------------------------------------
IMPLEMENT_SIMPLE_AUTOMATION_TEST(
    FTourTvDirectorMonzaSlipstreamAutoBattleTest,
    "UnrealTour.Camera.TvDirector.MonzaSlipstreamAutoBattle",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)

bool FTourTvDirectorMonzaSlipstreamAutoBattleTest::RunTest(const FString& Parameters)
{
    using namespace TourTvDirectorTestsInternal;

    const TSharedRef<const TourCircuit::FTourCircuitSurvey> Monza =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::MonzaGP);
    const double LenM = Monza->LengthCm * 0.01;
    const FTourTvDirector::FTuning Tuning;

    // 1. 90 m/s (324 kph) Monza slipstream battle at 45 m (0.50 s) gap must score >= 40 and unlock Drafting/Closing!
    FTourTvCarSnapshot P1 = MakeCarOnSurvey(*Monza, 1, 4245.0, -1.0, 89.0, TourRace::ERacecraftState::Defending);
    P1.Rank = 1;
    FTourTvCarSnapshot P2 = MakeCarOnSurvey(*Monza, 2, 4200.0, -0.8, 92.5, TourRace::ERacecraftState::Drafting);
    P2.Rank = 2;

    const double LeadSlipHeat = FTourTvDirector::ComputePairBattleHeatScore(P1, P2, LenM, Tuning, &Monza.Get());
    TestTrue(FString::Printf(TEXT("Monza 45m (0.5s) 90m/s P1/P2 slipstream heat %.1f >= 40.0"), LeadSlipHeat),
        LeadSlipHeat >= 40.0);

    FTourTvCarSnapshot MidA = P1; MidA.Rank = 6; MidA.RacecraftState = TourRace::ERacecraftState::FreeAir;
    FTourTvCarSnapshot MidB = P2; MidB.Rank = 7; MidB.SpeedMps = 89.0; MidB.WorldVelMps = MidB.WorldForward * 89.0;
    MidB.RacecraftState = TourRace::ERacecraftState::FreeAir;
    const double BaseSlipHeat = FTourTvDirector::ComputePairBattleHeatScore(MidA, MidB, LenM, Tuning, &Monza.Get());
    TestTrue(FString::Printf(TEXT("Monza 45m (0.5s) baseline slipstream heat %.1f >= 40.0"), BaseSlipHeat),
        BaseSlipHeat >= 40.0);

    // Verify Auto-Battle autonomously switches from isolated Car 0 onto the 45 m slipstream battle pair!
    FTourTvDirector AbDir;
    AbDir.ConfigureForCircuit(TourTrackRegistry::ETourCircuitId::MonzaGP, Monza);
    AbDir.SetAutoBattleEnabled(true);
    FTourTvCarSnapshot Isolated = MakeCarOnSurvey(*Monza, 0, 1200.0, 0.0, 85.0, TourRace::ERacecraftState::FreeAir);
    Isolated.Rank = 5;
    TArray<FTourTvCarSnapshot> SlipGrid = { Isolated, P1, P2 };
    int32 FocusIdx = 0;
    bool bSwitchedToSlipstream = false;
    for (int32 Step = 0; Step < 70; ++Step) // 7.0 s (> 6.0 s MinDwellS)
    {
        const FTourTvAutoBattleDecision Dec = AbDir.EvaluateAutoBattle(0.10, FocusIdx, SlipGrid);
        if (Dec.bShouldSwitchFocusCar)
        {
            FocusIdx = Dec.RecommendedFocusCarIndex;
            bSwitchedToSlipstream = (FocusIdx == 1 || FocusIdx == 2);
            break;
        }
    }
    TestTrue(TEXT("Auto-Battle autonomously switched onto 45 m (0.5 s) Monza slipstream duel"), bSwitchedToSlipstream);

    // 2. Speed-scaled braking lookahead (Clamp(90 * 2.2, 130, 210) = 198 m) rewards Rettifilo 180 m braking lunge!
    FTourTvCarSnapshot BrakeA = MakeCarOnSurvey(*Monza, 0, 310.0, -1.2, 89.0, TourRace::ERacecraftState::Defending);
    BrakeA.Rank = 6;
    FTourTvCarSnapshot BrakeB = MakeCarOnSurvey(*Monza, 1, 294.0, +1.2, 92.0, TourRace::ERacecraftState::Overtaking);
    BrakeB.Rank = 7;
    // Compare against identical pair mid-straight (s = 4100 m, ~595 m before Parabolica -> no brake-zone bonus).
    FTourTvCarSnapshot MidStrA = MakeCarOnSurvey(*Monza, 0, 4100.0, -1.2, 89.0, TourRace::ERacecraftState::Defending);
    MidStrA.Rank = 6;
    FTourTvCarSnapshot MidStrB = MakeCarOnSurvey(*Monza, 1, 4084.0, +1.2, 92.0, TourRace::ERacecraftState::Overtaking);
    MidStrB.Rank = 7;
    const double BrakingZoneHeat = FTourTvDirector::ComputePairBattleHeatScore(BrakeA, BrakeB, LenM, Tuning, &Monza.Get());
    const double MidStraightHeat = FTourTvDirector::ComputePairBattleHeatScore(MidStrA, MidStrB, LenM, Tuning, &Monza.Get());
    TestTrue(FString::Printf(TEXT("180m Rettifilo braking lunge heat (%.1f) > mid-straight heat (%.1f) via speed-scaled lookahead"),
        BrakingZoneHeat, MidStraightHeat),
        BrakingZoneHeat > MidStraightHeat + 5.0);

    // 3. Chicane 4-car accordion anti-jitter: 0.6 s secondary-rival lock + -3.0 m hysteresis prevents rapid flips!
    FTourTvDirector PackDir;
    PackDir.ConfigureForCircuit(TourTrackRegistry::ETourCircuitId::MonzaGP, Monza);
    constexpr double Dt = 1.0 / 60.0;
    int32 RivalSwitches = 0;
    int32 PrevRival = INDEX_NONE;
    FTourTvDirectorOutput LastPackOut;

    for (int32 Step = 0; Step < 30; ++Step) // 0.50 s (< 0.60 s lock!) with oscillating 8-10 m gaps among 3 rivals
    {
        const double Osc = (Step % 4 < 2) ? +1.2 : -1.2;
        FTourTvDirectorInput In;
        In.Dt = Dt;
        In.Focus = MakeCarOnSurvey(*Monza, 0, 515.0 + double(Step) * 0.30, -1.5, 19.0, TourRace::ERacecraftState::SideBySide);
        In.Rivals.Add(MakeCarOnSurvey(*Monza, 1, 507.0 + double(Step) * 0.30 + Osc, +1.8, 19.0, TourRace::ERacecraftState::Overtaking));
        In.Rivals.Add(MakeCarOnSurvey(*Monza, 2, 506.6 + double(Step) * 0.30 - Osc, -2.0, 19.0, TourRace::ERacecraftState::Overtaking));
        In.Rivals.Add(MakeCarOnSurvey(*Monza, 3, 503.0 + double(Step) * 0.30, +0.5, 19.5, TourRace::ERacecraftState::Drafting));

        LastPackOut = PackDir.Update(In);
        TestTrue(TEXT("Rettifilo pack output valid"), LastPackOut.bValid);
        if (PrevRival != INDEX_NONE && LastPackOut.BattleRivalCarIndex != PrevRival)
        {
            ++RivalSwitches;
        }
        PrevRival = LastPackOut.BattleRivalCarIndex;
    }
    TestEqual(TEXT("Zero secondary-rival accordion jitter flips during 0.50s chicane oscillation"), RivalSwitches, 0);
    TestTrue(TEXT("Rettifilo pack battle framing active"), LastPackOut.bTwoCarBattleActive);

    return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
