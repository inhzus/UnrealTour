#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "TourTrackWetnessTypes.h"
#include "TourCircuitSurvey.h"
#include "TourTrackRegistry.h"
#include "CircuitMesh.h"
#include "SuzukaSurveyMeta.h"
#include "MonzaSurveyMeta.h"
#include "../TourAtmosphereTypes.h"
#include "../TourDisplay.h"
#include "../TourMode.h"
#include "../Audio/TourAudioTypes.h"
#include "../Input/TourFfbChannel.h"
#include "../Vehicle/Physics/TourTire.h"
#include "../Vehicle/Physics/TourWheelSlipTelemetry.h"
#include "../Vehicle/Physics/TourWetPhysics.h"
#include "../Vehicle/Physics/UltraDrive.h"
#include "../Vehicle/Physics/TourContact.h"
#include "Materials/MaterialParameterCollection.h"
#include "Materials/MaterialInterface.h"
#include "Engine/Texture2D.h"
#include <type_traits>

#if WITH_DEV_AUTOMATION_TESTS

// Wave 0 Frozen SSOT Contract Verification Suite (Bot Item 406):
// Covers TourTrackWetnessTypes, TourWetPhysics (NASA TN D-2056), TourAtmosphereTypes 8-state
// weather & unified CLI parsers, FTourCircuitSurvey::QueryOverheadRainOcclusion 3D isolation,
// ABI-safe telemetry invariants (136 B WheelSlip, 64 B FFB, trivially copyable Audio/Env),
// TourContact bWetMode decoupling, and generated /Game/Rendering weather assets.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourRainWave0ContractTest, "UnrealTour.Track.RainWave0Contracts",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourRainWave0ContractTest::RunTest(const FString&)
{
    // 1. Critical ABI & POD Static Assertions
    static_assert(sizeof(TourSlip::FWheelSlipVfxAudioState) == 136, "FWheelSlipVfxAudioState must stay 136 bytes");
    static_assert(sizeof(FTourFfbSnapshot) == 64, "FTourFfbSnapshot must stay 64 bytes");
    static_assert(std::is_trivially_copyable_v<TourWetness::FDrainageZoneSpec>, "FDrainageZoneSpec must be POD");
    static_assert(std::is_trivially_copyable_v<TourWetness::FWeatherEnvState>, "FWeatherEnvState must be POD");
    static_assert(std::is_trivially_copyable_v<TourWetness::FWheelTrackPass>, "FWheelTrackPass must be POD");
    static_assert(std::is_trivially_copyable_v<TourSound::FWheelTelemetry>, "FWheelTelemetry must be POD");
    static_assert(std::is_trivially_copyable_v<TourSound::FRivalFrame>, "FRivalFrame must be POD");
    static_assert(std::is_trivially_copyable_v<TourSound::FFrame>, "FFrame must be POD");

    TestEqual(TEXT("FWheelSlipVfxAudioState == 136 B"), int32(sizeof(TourSlip::FWheelSlipVfxAudioState)), 136);
    TestEqual(TEXT("FTourFfbSnapshot == 64 B"), int32(sizeof(FTourFfbSnapshot)), 64);
    TestEqual(TEXT("TourTire::ESurface::PaintedLine == 6"), uint8(TourTire::ESurface::PaintedLine), uint8(6));
    TestEqual(TEXT("TourSlip::ESurfaceKind::PaintedLine == 6"), uint8(TourSlip::ESurfaceKind::PaintedLine), uint8(6));
    TestEqual(TEXT("SurfaceCount == SurfaceKindCount == 7"), TourTire::SurfaceCount, 7);
    TestEqual(TEXT("SurfaceKindCount == 7"), TourSlip::SurfaceKindCount, 7);

    // 2. TourTrackWetnessTypes grid constants, Frenet UV, pack/unpack & SampleFast O(1) bilinear lookup
    {
        using namespace TourWetness;
        TestEqual(TEXT("NumStations == 2048"), NumStations, 2048);
        TestEqual(TEXT("NumLateral == 64"), NumLateral, 64);
        TestTrue(TEXT("LateralMarginM == 3.0"), FMath::IsNearlyEqual(LateralMarginM, 3.0, 1e-9));
        TestTrue(TEXT("MaxWaterDepthMm == 12.0f"), FMath::IsNearlyEqual(MaxWaterDepthMm, 12.0f, 1e-6f));

        // Pack/unpack canopy & rubber nibbles
        const uint8 PackedA = PackCanopyAndRubber(0.6f, 0.8f);
        TestTrue(TEXT("UnpackCanopyEvap round-trip within 4-bit quantization"),
            FMath::Abs(UnpackCanopyEvap(PackedA) - 0.6f) <= (1.f / 15.f));
        TestTrue(TEXT("UnpackStaticRubber round-trip within 4-bit quantization"),
            FMath::Abs(UnpackStaticRubber(PackedA) - 0.8f) <= (1.f / 15.f));

        // Frenet UV monotonic wrap & clamp
        double U0 = 0., V0 = 0., U1 = 0., V1 = 0.;
        ComputeFrenetUV(0.0, 5800.0, 0.0, 7.5, U0, V0);
        ComputeFrenetUV(5800.0, 5800.0, -10.5, 7.5, U1, V1);
        TestTrue(TEXT("Frenet UV origin -> (0.0, 0.5)"), FMath::IsNearlyEqual(U0, 0.0, 1e-9) && FMath::IsNearlyEqual(V0, 0.5, 1e-9));
        TestTrue(TEXT("Frenet UV wrap & left clamp -> (0.0, 0.0)"), FMath::IsNearlyEqual(U1, 0.0, 1e-9) && FMath::IsNearlyEqual(V1, 0.0, 1e-9));

        // Dry snapshot short-circuit
        FTourWetnessSnapshot Snap;
        Snap.TrackLengthM = 5800.0;
        Snap.Env.bWetActive = 0;
        const FTourWetnessSnapshot::FSample DrySample = Snap.SampleFast(100000.0, 0.0, 750.0);
        TestEqual(TEXT("Dry snapshot SurfaceWetness == 0"), DrySample.SurfaceWetness, 0.f);
        TestEqual(TEXT("Dry snapshot WaterDepthMm == 0"), DrySample.WaterDepthMm, 0.f);
        TestEqual(TEXT("Dry snapshot RainExposure == 1"), DrySample.RainExposure, 1.f);

        // Wet snapshot bilinear + wrap-around + static field + FTrackWetnessFieldView
        Snap.Generation = 1;
        Snap.Env.bWetActive = 1;
        Snap.PackedRGBA8.SetNumZeroed(GridTexelCount);
        TSharedRef<FTrackDrainageStaticField> StaticRef = MakeShared<FTrackDrainageStaticField>();
        StaticRef->TrackLengthM = 5800.0;
        StaticRef->PackedRGBA8.SetNumZeroed(GridTexelCount);

        for (int32 S = 0; S < NumStations; ++S)
        {
            for (int32 L = 0; L < NumLateral; ++L)
            {
                const int32 Idx = S * NumLateral + L;
                const float LatFrac = float(L) / float(NumLateral - 1);
                // Right half has 4.8 mm puddle, left half has 0.0 mm dry line
                const float DepthMm = (LatFrac > 0.6f) ? 4.8f : 0.0f;
                const float Wetness = (LatFrac > 0.6f) ? 0.90f : 0.05f;
                const float DryClear = (LatFrac < 0.4f) ? 0.95f : 0.0f;
                Snap.PackedRGBA8[Idx] = FColor(
                    QuantizeUnitToU8(Wetness),
                    QuantizeDepthMmToU8(DepthMm),
                    QuantizeUnitToU8(DryClear),
                    QuantizeUnitToU8(0.5f));
                StaticRef->PackedRGBA8[Idx] = FColor(
                    QuantizeUnitToU8(0.5f),
                    QuantizeDepthMmToU8(6.0f),
                    QuantizeUnitToU8(1.0f),
                    PackCanopyAndRubber(1.0f, 1.0f));
            }
        }
        Snap.StaticField = StaticRef;

        const FTourWetnessSnapshot::FSample RightPuddle = Snap.SampleFastM(2900.0, +6.0, 7.5);
        const FTourWetnessSnapshot::FSample LeftDryLine = Snap.SampleFastM(-2900.0, -6.0, 7.5); // negative wrap
        TestTrue(TEXT("Right puddle depth ~4.8 mm"), FMath::Abs(RightPuddle.WaterDepthMm - 4.8f) < 0.1f);
        TestTrue(TEXT("Right puddle wetness ~0.90"), FMath::Abs(RightPuddle.SurfaceWetness - 0.90f) < 0.02f);
        TestTrue(TEXT("Left dry line depth ~0.0 mm"), LeftDryLine.WaterDepthMm < 0.05f);
        TestTrue(TEXT("Left dry line clearance ~0.95"), LeftDryLine.DryLineClearance > 0.90f);
        TestTrue(TEXT("StaticField BasinCapacityMm ~6.0 mm"), FMath::Abs(RightPuddle.BasinCapacityMm - 6.0f) < 0.1f);
        TestTrue(TEXT("StaticField RubberDensity ~1.0"), RightPuddle.RubberDensity > 0.95f);

        // AI read-only FTrackWetnessFieldView
        FTrackWetnessFieldView AiView;
        AiView.Snapshot = &Snap;
        AiView.bWetActive = true;
        AiView.DefaultHalfWidthM = 7.5;
        const FSurfaceWetnessSample AiWet = AiView.QuerySurfaceWetnessAndGrip(2900.0, +6.0);
        const FSurfaceWetnessSample AiDry = AiView.QuerySurfaceWetnessAndGrip(2900.0, -6.0);
        TestTrue(TEXT("AI view detects right puddle"), AiWet.bIsPuddle && AiWet.WaterFilmMm > 4.5);
        TestTrue(TEXT("AI view rubber inversion: wet rubber < 0.90 < 1.0 < dry rubber"),
            AiWet.LocalMuScale < 0.90 && AiDry.LocalMuScale > 1.04);
    }

    // 3. TourWetPhysics NASA TN D-2056 Single-Source Hydroplaning, Water Drag & Rubber Inversion
    {
        using namespace TourWetPhysics;
        TestTrue(TEXT("NASA C_{L,H} == 0.643"), FMath::IsNearlyEqual(Constants::NasaLiftCoeff, 0.643, 1e-9));
        TestTrue(TEXT("NASA V_p0 coeff == 1.7636"), FMath::IsNearlyEqual(Constants::NasaBaseSpeedCoeff, 1.7636, 1e-9));
        TestTrue(TEXT("SplashDragCoeff == 0.75"), FMath::IsNearlyEqual(Constants::SplashDragCoeff, 0.75, 1e-9));

        const FTireWetDrainSpec Dhf  = FTireWetDrainSpec::Gt3DrySlick();
        const FTireWetDrainSpec Whb  = FTireWetDrainSpec::Gt3FullWet();
        const FTireWetDrainSpec Ps4s = FTireWetDrainSpec::RoadSport();

        // Critical speed scaling: V_p proportional to sqrt(p) and F_z^0.12
        const double Vp100 = ComputeCriticalHydroplaneSpeedMps(100.0, 4000.0, 4000.0, 0.0, 0.0);
        const double Vp400 = ComputeCriticalHydroplaneSpeedMps(400.0, 4000.0, 4000.0, 0.0, 0.0);
        TestTrue(TEXT("V_p scales strictly as sqrt(p)"), FMath::IsNearlyEqual(Vp400 / Vp100, 2.0, 1e-6));

        const double VpHeavy = ComputeCriticalHydroplaneSpeedMps(186.0, 8000.0, 4000.0, 0.0, 0.0);
        const double VpNom   = ComputeCriticalHydroplaneSpeedMps(186.0, 4000.0, 4000.0, 0.0, 0.0);
        TestTrue(TEXT("V_p scales as (Fz/Fz0)^0.12"),
            FMath::IsNearlyEqual(VpHeavy / VpNom, FMath::Pow(2.0, 0.12), 1e-6));

        // 3.5 mm @ 50 m/s: WHB > PS4S > DHF, and DHF strongly hydroplanes (>0.75)
        const FHydroplaningResult ResWhb  = EvaluateHydroplaning(50.0, 3.5, Whb.NominalPressureKPa,  4000.0, 4000.0, Whb);
        const FHydroplaningResult ResPs4s = EvaluateHydroplaning(50.0, 3.5, Ps4s.NominalPressureKPa, 4000.0, 4000.0, Ps4s);
        const FHydroplaningResult ResDhf  = EvaluateHydroplaning(50.0, 3.5, Dhf.NominalPressureKPa,  4000.0, 4000.0, Dhf);
        TestTrue(TEXT("3.5 mm @ 50 m/s grip hierarchy WHB > PS4S > DHF"),
            ResWhb.GripScale > ResPs4s.GripScale && ResPs4s.GripScale > ResDhf.GripScale);
        TestTrue(TEXT("DHF slick hydroplanes heavily (>0.75) and loses >75% aligning trail"),
            ResDhf.HydroplaneFactor > 0.75 && ResDhf.AlignTrailScale < 0.25);

        // Zero water -> exact 1.0 grip & 0.0 water drag
        TestEqual(TEXT("Dry HydroplaneGripScale == 1.0"),
            ComputeHydroplaneGripScale(80.0, 0.0, 186.0, 4000.0, 4000.0, 0.0, 0.0, 0.4), 1.0);
        TestEqual(TEXT("Dry EvaluateWaterDragN == 0.0"), EvaluateWaterDragN(60.0, 0.0, 0.305), 0.0);

        // Water drag magnitude check: w=0.305 m, h=4.0 mm, v=60 m/s -> ~1647 N
        const double DragN = EvaluateWaterDragN(60.0, 4.0, 0.305);
        TestTrue(TEXT("4 mm @ 60 m/s GT3 front tire water drag ~1647 N"),
            DragN > 1600.0 && DragN < 1700.0);

        // Rubber-line wet inversion: +6% dry -> -13% wet
        TestTrue(TEXT("RubberLineWetFactor dry == 1.06"), FMath::IsNearlyEqual(RubberLineWetFactor(1.0, 0.0), 1.06, 1e-9));
        TestTrue(TEXT("RubberLineWetFactor wet (>=0.25mm) == 0.87"), FMath::IsNearlyEqual(RubberLineWetFactor(1.0, 0.25), 0.87, 1e-9));
        TestTrue(TEXT("RubberLineWetFactor zero rubber == 1.0 always"),
            FMath::IsNearlyEqual(RubberLineWetFactor(0.0, 0.0), 1.0, 1e-9) &&
            FMath::IsNearlyEqual(RubberLineWetFactor(0.0, 2.0), 1.0, 1e-9));
    }

    // 4. TourAtmosphereTypes 8-state ETourWeather, TireCompound, WeatherRate & unified CLI parsers
    {
        using namespace TourAtmosphere;
        TestEqual(TEXT("Clear == 0"), uint8(ETourWeather::Clear), uint8(0));
        TestEqual(TEXT("Cloudy == 1"), uint8(ETourWeather::Cloudy), uint8(1));
        TestEqual(TEXT("Overcast == 2"), uint8(ETourWeather::Overcast), uint8(2));
        TestEqual(TEXT("LightRain == 3"), uint8(ETourWeather::LightRain), uint8(3));
        TestEqual(TEXT("HeavyRain == 4"), uint8(ETourWeather::HeavyRain), uint8(4));
        TestEqual(TEXT("DryToRain == 5"), uint8(ETourWeather::DryToRain), uint8(5));
        TestEqual(TEXT("RainToDry == 6"), uint8(ETourWeather::RainToDry), uint8(6));
        TestEqual(TEXT("Dynamic == 7"), uint8(ETourWeather::Dynamic), uint8(7));
        TestEqual(TEXT("ETourWeather::Count == 8"), uint8(ETourWeather::Count), uint8(8));
        TestEqual(TEXT("ETourResolvedWeatherState::Count == 5"), uint8(ETourResolvedWeatherState::Count), uint8(5));
        TestEqual(TEXT("DefaultWeatherSeed == 1"), DefaultWeatherSeed, 1u);

        for (int32 W = 0; W < int32(ETourWeather::Count); ++W)
        {
            const ETourWeather Expected = ETourWeather(W);
            ETourWeather Parsed = ETourWeather::Clear;
            TestTrue(*FString::Printf(TEXT("WeatherId/ParseWeather round-trip %s"), WeatherId(Expected)),
                ParseWeather(WeatherId(Expected), Parsed) && Parsed == Expected);
        }

        // Unified CLI override parser
        const FTourAtmosphereCliOverrides Cli = ParseAtmosphereCliOverrides(
            TEXT("-TourTimeOfDay=dusk -TourWeather=dry-to-rain -TourTireCompound=wet -TourWeatherRate=2x -TourWeatherSeed=42 -TourMockLocalHour=9"));
        TestTrue(TEXT("CLI parsed TimeOfDay=dusk"), Cli.bHasTimeOfDay && Cli.TimeOfDay == ETourTimeOfDaySetting::Dusk);
        TestTrue(TEXT("CLI parsed Weather=dry-to-rain"), Cli.bHasWeather && Cli.Weather == ETourWeather::DryToRain);
        TestTrue(TEXT("CLI parsed TireCompound=wet"), Cli.bHasTireCompound && Cli.TireCompound == ETourTireCompoundSetting::Wet);
        TestTrue(TEXT("CLI parsed WeatherRate=2x"), Cli.bHasWeatherRate && Cli.WeatherRate == ETourWeatherRate::Rate2x);
        TestTrue(TEXT("CLI parsed WeatherSeed=42"), Cli.bHasWeatherSeed && Cli.WeatherSeed == 42u);
        TestTrue(TEXT("CLI parsed MockLocalHour=9"), Cli.bHasMockLocalHour && Cli.MockLocalHour == 9);

        // Deterministic Auto + Clear -> Noon + Clear + Slick
        const FTourResolvedAtmosphere DetAtmos = ResolveAtmosphere(
            { ETourTimeOfDaySetting::Auto, ETourWeather::Clear }, 22, true);
        const ETourResolvedWeatherState InitClear = ResolveInitialWeatherState(DetAtmos.Weather, DefaultWeatherSeed);
        const ETourTireCompound InitCompound = ResolveStartingTireCompound(
            ETourTireCompoundSetting::Auto, DetAtmos.Weather, InitClear);
        TestTrue(TEXT("Deterministic Auto+Clear pins to Noon + Clear + Slick"),
            DetAtmos.TimeOfDay == ETourResolvedTimeOfDay::Noon &&
            DetAtmos.Weather == ETourWeather::Clear &&
            InitClear == ETourResolvedWeatherState::Clear &&
            InitCompound == ETourTireCompound::Slick);
        TestEqual(TEXT("Auto + LightRain -> Wet"),
            ResolveStartingTireCompound(ETourTireCompoundSetting::Auto, ETourWeather::LightRain, ETourResolvedWeatherState::LightRain),
            ETourTireCompound::Wet);
        TestEqual(TEXT("Auto + DryToRain -> Slick"),
            ResolveStartingTireCompound(ETourTireCompoundSetting::Auto, ETourWeather::DryToRain, ETourResolvedWeatherState::Cloudy),
            ETourTireCompound::Slick);
        TestEqual(TEXT("Auto + RainToDry -> Wet"),
            ResolveStartingTireCompound(ETourTireCompoundSetting::Auto, ETourWeather::RainToDry, ETourResolvedWeatherState::LightRain),
            ETourTireCompound::Wet);
    }

    // 5. 3D Overhead Rain Occlusion Query (Suzuka Figure-8 bridge deck only vs approach/overpass; Monza Sopraelevata vs ConcretePitWall)
    {
        using namespace TourCircuit;
        const TSharedRef<const FTourCircuitSurvey> Suzuka = TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SuzukaGP);
        const FVector UnderpassBridgePos = Suzuka->TransformAtStationCm(SuzukaMeta::UnderpassCenterM * 100.0, 0.0, 50.0).GetLocation();
        const FVector UnderpassApproachPos = Suzuka->TransformAtStationCm((SuzukaMeta::UnderpassStartM + 5.0) * 100.0, 0.0, 50.0).GetLocation();
        const FVector OverpassDeckPos = Suzuka->TransformAtStationCm(SuzukaMeta::OverpassCenterM * 100.0, 0.0, 50.0).GetLocation();

        const float SuzukaUnderOccl = Suzuka->QueryOverheadRainOcclusion(UnderpassBridgePos, SuzukaMeta::UnderpassCenterM);
        const float SuzukaApproachOccl = Suzuka->QueryOverheadRainOcclusion(UnderpassApproachPos, SuzukaMeta::UnderpassStartM + 5.0);
        const float SuzukaOverOccl = Suzuka->QueryOverheadRainOcclusion(OverpassDeckPos, SuzukaMeta::OverpassCenterM);
        TestTrue(FString::Printf(TEXT("Suzuka under bridge deck occluded (%.2f >= 0.95)"), SuzukaUnderOccl), SuzukaUnderOccl >= 0.95f);
        TestTrue(FString::Printf(TEXT("Suzuka 95m open approach exposed (%.2f <= 0.05)"), SuzukaApproachOccl), SuzukaApproachOccl <= 0.05f);
        TestTrue(FString::Printf(TEXT("Suzuka upper overpass deck exposed (%.2f <= 0.05)"), SuzukaOverOccl), SuzukaOverOccl <= 0.05f);

        const TSharedRef<const FTourCircuitSurvey> Monza = TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::MonzaGP);
        const FVector SopraUnderPos = Monza->TransformAtStationCm(MonzaMeta::SopraelevataCenterM * 100.0, 0.0, 50.0).GetLocation();
        const FVector SopraAbovePos(SopraUnderPos.X, SopraUnderPos.Y, MonzaMeta::SopraelevataSoffitZCm + 150.0);
        const FVector PitWallPos = Monza->TransformAtStationCm(100.0 * 100.0, 0.0, 50.0).GetLocation();

        const float MonzaSopraUnder = Monza->QueryOverheadRainOcclusion(SopraUnderPos, MonzaMeta::SopraelevataCenterM);
        const float MonzaSopraAbove = Monza->QueryOverheadRainOcclusion(SopraAbovePos, MonzaMeta::SopraelevataCenterM);
        const float MonzaPitWallOccl = Monza->QueryOverheadRainOcclusion(PitWallPos, 100.0);
        TestTrue(FString::Printf(TEXT("Monza Sopraelevata underpass occluded (%.2f >= 0.95)"), MonzaSopraUnder), MonzaSopraUnder >= 0.95f);
        TestTrue(FString::Printf(TEXT("Monza above Sopraelevata soffit exposed (%.2f <= 0.05)"), MonzaSopraAbove), MonzaSopraAbove <= 0.05f);
        TestTrue(FString::Printf(TEXT("Monza open ConcretePitWall exposed (%.2f <= 0.05)"), MonzaPitWallOccl), MonzaPitWallOccl <= 0.05f);
    }

    // 6. TourContact bWetMode decoupling verification (dry track with wet tire compound no longer forced to Wetness=1)
    {
        TourContact::FBody Body;
        Body.X = FVector(0.0, 0.0, 0.50);
        Body.V = FVector(20.0, 0.0, 0.0);
        Body.W = FVector::ZeroVector;
        Body.R = FQuat::Identity;
        Body.Moment = FVector(700.0, 2200.0, 2400.0);
        Body.Gravity = -9.81;

        TourUltra::FBattery Battery;
        TourUltra::FVehicleState VS;
        VS.BrakeControllerConfig.bWetMode = true;

        TourContact::FControls Ctrl;
        Ctrl.Wetness = 0.0;
        Ctrl.bLegacyWetnessOverride = false;

        TourContact::FResult Res;
        TourContact::Solve(Body, Ctrl, Battery, 1.0 / 60.0, 4,
            [](FVector, double& Beyond) { Beyond = -5.0; return 0.0; },
            [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
            Res, &VS);
        TestTrue(TEXT("Decoupled bWetMode without legacy override keeps dry Wetness == 0.0"),
            FMath::IsNearlyEqual(Res.Tires[0].Wetness, 0.0, 1e-9));

        Ctrl.bLegacyWetnessOverride = true;
        TourContact::Solve(Body, Ctrl, Battery, 1.0 / 60.0, 4,
            [](FVector, double& Beyond) { Beyond = -5.0; return 0.0; },
            [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
            Res, &VS);
        TestTrue(TEXT("Explicit legacy override with WetnessSnapshot == nullptr preserves Wetness == 1.0"),
            FMath::IsNearlyEqual(Res.Tires[0].Wetness, 1.0, 1e-9));
    }

    // 7. Verify generated Wave 0 GPU weather assets & exact 11 MPC_TourWeather parameters
    {
        UMaterialParameterCollection* Mpc = LoadObject<UMaterialParameterCollection>(
            nullptr, TEXT("/Game/Rendering/MPC_TourWeather.MPC_TourWeather"));
        if (TestNotNull(TEXT("MPC_TourWeather exists"), Mpc))
        {
            const TCHAR* ExpectedScalars[] = {
                TEXT("RainIntensity"), TEXT("GlobalWetness"), TEXT("GlobalPuddleLevel"),
                TEXT("WeatherTime"), TEXT("RainLightActive"), TEXT("HeadlightBoost"),
                TEXT("CameraFovScale"), TEXT("ShowroomMask")
            };
            const TCHAR* ExpectedVectors[] = {
                TEXT("WindAndCamVel"), TEXT("CamWorldVel"), TEXT("SunAndSkyTint")
            };
            TestEqual(TEXT("MPC_TourWeather has 8 scalar parameters"), Mpc->ScalarParameters.Num(), 8);
            TestTrue(TEXT("MPC_TourWeather retains >= 3 core vector parameters (plus Wave 4 headlight scatter vectors)"),
                Mpc->VectorParameters.Num() >= 3);
            for (const TCHAR* Name : ExpectedScalars)
            {
                TestNotNull(*FString::Printf(TEXT("MPC scalar %s present"), Name),
                    Mpc->GetScalarParameterByName(FName(Name)));
            }
            for (const TCHAR* Name : ExpectedVectors)
            {
                TestNotNull(*FString::Printf(TEXT("MPC vector %s present"), Name),
                    Mpc->GetVectorParameterByName(FName(Name)));
            }
        }

        UTexture2D* DefaultWetTex = LoadObject<UTexture2D>(
            nullptr, TEXT("/Game/Rendering/T_TrackWetness_Default.T_TrackWetness_Default"));
        if (TestNotNull(TEXT("T_TrackWetness_Default exists"), DefaultWetTex))
        {
            const FIntPoint ImportedSize = DefaultWetTex->GetImportedSize();
            TestEqual(TEXT("T_TrackWetness_Default width == 4"), ImportedSize.X, 4);
            TestEqual(TEXT("T_TrackWetness_Default height == 4"), ImportedSize.Y, 4);
            TestFalse(TEXT("T_TrackWetness_Default is linear (SRGB=false)"), DefaultWetTex->SRGB);
        }

        TestNotNull(TEXT("M_TourRainVolume exists"),
            LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Rendering/M_TourRainVolume.M_TourRainVolume")));
        TestNotNull(TEXT("M_TireWetSpray exists"),
            LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Rendering/M_TireWetSpray.M_TireWetSpray")));
        TestNotNull(TEXT("M_PP_RainLens exists"),
            LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Rendering/M_PP_RainLens.M_PP_RainLens")));
    }

    return true;
}

#endif
