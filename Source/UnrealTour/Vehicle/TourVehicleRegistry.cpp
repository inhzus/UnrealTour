#include "TourVehicleRegistry.h"
#include "TourCarBody.h"
#include "Physics/TourAero.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"

namespace TourVehicleRegistry
{
    FString FTourVehicleGeometrySpec::AssetPath(const TCHAR* Prefix, const TCHAR* Part, int32 Corner) const
    {
        static const TCHAR* Corners[] = {TEXT("FL"), TEXT("FR"), TEXT("RL"), TEXT("RR")};
        check(Corner == INDEX_NONE || (Corner >= 0 && Corner < 4));
        const FString Name = FString::Printf(TEXT("%s_%s_%s%s"), Prefix, AssetPrefix, Part,
            Corner == INDEX_NONE ? TEXT("") : Corners[Corner]);
        return FString::Printf(TEXT("%s/%s.%s"), AssetRoot, *Name, *Name);
    }

    static void SetLayout(FVehicleEntry& Car, const FTourWheelLayout& Layout)
    {
        Car.WheelLayout = Layout;
        Car.FrontTireWidthM = Layout.FrontTireWidthM;
        Car.RearTireWidthM = Layout.RearTireWidthM;
        Car.WheelRadiusM = Layout.Radius * .01;
        Car.RearWheelRadiusM = Layout.RadiusFor(2) * .01;
        Car.FrontAxleM = Car.CgFromFrontAxleM = Layout.Front * .01;
        Car.RearAxleM = Layout.Rear * .01;
        Car.WheelbaseM = Car.FrontAxleM + Car.RearAxleM;
        Car.HalfTrackM = Layout.HalfTrack * .01;
        Car.TrackM = 2. * Car.HalfTrackM;
        Car.StaticFrontShare = Car.RearAxleM / Car.WheelbaseM;
    }

    static FVehicleEntry MakeSu7Entry()
    {
        FVehicleEntry Su7;
        Su7.Id = TEXT("SU7");
        Su7.MenuId = TEXT("su7-ultra");
        Su7.Model = ETourVehicleId::Su7Ultra;
        Su7.VehicleId = ETourVehicleId::Su7Ultra;
        Su7.VehicleClass = ETourVehicleClass::EvTrack;
        Su7.DrivetrainLayout = ETourDrivetrainLayout::AwdEv;
        Su7.AudioProfile = ETourAudioProfileId::EvSu7Ultra;
        Su7.Kind = TourUltra::EVehicleKind::UltraEV;

        Su7.Brand = TEXT("XIAOMI");
        Su7.BannerTag = TEXT("ELECTRIC");
        Su7.HeroTitle = TEXT("SU7 Ultra");
        Su7.DisplayName = TEXT("Xiaomi SU7 Ultra");
        Su7.ShortName = TEXT("SU7 ULTRA");
        Su7.HudShortTag = TEXT("SU7");
        Su7.HudModelLabel = TEXT("SU7 ULTRA");
        Su7.HudAccentColor = FLinearColor::FromSRGBColor(FColor(0xEA, 0xB3, 0x08)); // #EAB308 warm solar amber
        Su7.Category = TEXT("Electric hyper-saloon");
        Su7.Drivetrain = TEXT("AWD");
        Su7.DrivetrainLabel = TEXT("Tri-motor AWD");
        Su7.PhysicsLabel = TEXT("TourUltra envelope  /  active physics");
        Su7.DriveLog = TEXT("Ultra2025");
        Su7.Finish = TEXT("Yellow");
        Su7.CreditLine = TEXT("Xiaomi SU7  /  Mona x Supercars  /  Inferred source");
        Su7.SourceUrl = TEXT("sketchfab.com/models/ca2cda599f5341068c992c9f44551bf9");
        Su7.Adaptation = TEXT("SU7 Max with added wing, calipers, yellow paint and stripes");
        Su7.DisplayZeroTo100S = 2.39;
        Su7.DisplayTopSpeedKph = 362.0;

        Su7.bUsesSplitStaticPackage = false;
        Su7.AssetPrefix = TEXT("SU7");
        Su7.BrakeLightIdleEmissive = Su7TailLightIdleGlow;
        Su7.BrakeLightPeakEmissive = Su7TailBrakePeakGlow;
        Su7.StaticShellLiftM = 0.0;
        Su7.CameraScale = 1.0;
        Su7.BodyCentreCm = 0.0;
        Su7.RearSightlineLiftCm = 95.0;
        Su7.SteerMaxLockDeg = 31.0;
        Su7.SteeringRatio = 13.5;
        Su7.EstMaxLatG = 1.55;

        Su7.Aliases = {TEXT("ULTRA"), TEXT("SU7_ULTRA"), TEXT("XIAOMI")};
        Su7.Paints = {
            {TEXT("lightning-yellow"), TEXT("Lightning Yellow"), FLinearColor(1.f, 0.44f, 0.003f), 0.36f, 0.16f},
            {TEXT("space-silver"), TEXT("Space Silver"), FLinearColor(0.44f, 0.47f, 0.52f), 0.86f, 0.20f},
            {TEXT("pearl-white"), TEXT("Pearl White"), FLinearColor(0.86f, 0.86f, 0.83f), 0.22f, 0.17f},
            {TEXT("obsidian-black"), TEXT("Obsidian Black"), FLinearColor(0.016f, 0.018f, 0.024f), 0.62f, 0.12f},
            {TEXT("ferrari-red"), TEXT("Ferrari Red"), FLinearColor(0.58f, 0.010f, 0.007f), 0.16f, 0.14f, 1.0f, 0.014f},
        };

        SetLayout(Su7, SU7Layout);
        // 36 cm visual hub height, 35 cm calibrated effective radius under load.
        Su7.WheelRadiusM = TourUltra::FSpec::Radius;
        Su7.RearWheelRadiusM = TourUltra::FSpec::Radius;
        Su7.RedlineRpm = 8200.; // Display tach, independent of physical motor speed.
        Su7.PeakPowerW = TourUltra::FSpec::PeakW;
        Su7.PeakTorqueNm = TourUltra::FrontMotor.StallNm + 2. * TourUltra::RearMotor.StallNm;
        Su7.BaseCdA = TourUltra::FSpec::CdA;
        Su7.BaseClA = TourUltra::FSpec::DownArea;
        Su7.FrontNoseAheadCm = 260.0; // Matches SM_Sable_Shell front splitter Max.X (+257..260 cm)
        Su7.LengthM = 5.112; Su7.WidthM = 1.970; Su7.HeightM = 1.467;
        Su7.ChamferedHullSpec.FrontNoseXCm = TourCollisionModel::Su7HullFrontNoseXCm;
        Su7.ChamferedHullSpec.FrontShoulderXCm = SU7Layout.Front + TourCollisionModel::HullWheelbaseShoulderMarginCm;
        Su7.ChamferedHullSpec.RearShoulderXCm = -(SU7Layout.Rear + TourCollisionModel::HullWheelbaseShoulderMarginCm);
        Su7.ChamferedHullSpec.RearTailXCm = TourCollisionModel::Su7HullRearTailXCm;
        Su7.ChamferedHullSpec.MidHalfWidthCm = TourCollisionModel::Su7HullMidHalfWidthCm;
        Su7.ChamferedHullSpec.FrontNoseTaperCm = TourCollisionModel::Su7HullFrontNoseTaperCm;
        Su7.ChamferedHullSpec.RearTailTaperCm = TourCollisionModel::Su7HullRearTailTaperCm;
        return Su7;
    }

    static FVehicleEntry MakeHuracanGt3Entry()
    {
        FVehicleEntry Gt3;
        Gt3.Id = TEXT("GT3");
        Gt3.MenuId = TEXT("huracan-gt3");
        Gt3.Model = ETourVehicleId::HuracanGt3;
        Gt3.VehicleId = ETourVehicleId::HuracanGt3;
        Gt3.VehicleClass = ETourVehicleClass::Gt3;
        Gt3.DrivetrainLayout = ETourDrivetrainLayout::MidV10;
        Gt3.AudioProfile = ETourAudioProfileId::Gt3V10Huracan;
        Gt3.Kind = TourUltra::EVehicleKind::GT3RWD;

        Gt3.Brand = TEXT("LAMBORGHINI");
        Gt3.BannerTag = TEXT("GT3");
        Gt3.HeroTitle = TEXT("Hurac\u00E1n GT3");
        Gt3.DisplayName = TEXT("Lamborghini Huracan GT3");
        Gt3.ShortName = TEXT("HURACAN GT3");
        Gt3.HudShortTag = TEXT("HUR");
        Gt3.HudModelLabel = TEXT("HURACAN GT3");
        Gt3.HudAccentColor = FLinearColor::FromSRGBColor(FColor(0xF4, 0x72, 0xB6)); // #F472B6 motorsport rose (Iron Dames #83)
        Gt3.Category = TEXT("GT3");
        Gt3.Drivetrain = TEXT("RWD");
        Gt3.DrivetrainLabel = TEXT("5.2L V10 RWD (6-spd)");
        Gt3.PhysicsLabel = TEXT("GT3RWD active profile  /  no regen");
        Gt3.DriveLog = TEXT("GT3V10RWD");
        Gt3.Finish = TEXT("Iron Dames #83");
        Gt3.CreditLine = TEXT("Lamborghini Huracan GT3  /  toddeppe  /  CC BY 4.0");
        Gt3.SourceUrl = TEXT("sketchfab.com/models/96b91c8d81ba4152bb4c7e3c0e59a110");
        Gt3.Adaptation = TEXT("Iron Dames livery, PBR textures remapped for UnrealTour");
        Gt3.DisplayZeroTo100S = 3.20;
        Gt3.DisplayTopSpeedKph = 290.0;

        Gt3.bUsesSplitStaticPackage = true;
        Gt3.AssetRoot = TEXT("/Game/Vehicle/GT3");
        Gt3.AssetPrefix = TEXT("GT3");
        Gt3.BrakeLightIdleEmissive = HuracanBrakeLightIdleEmissive;
        Gt3.BrakeLightPeakEmissive = HuracanBrakeLightPeakEmissive;
        Gt3.StaticShellLiftM = TourVehicle::Gt3Susp::StaticShellLiftM;
        Gt3.CameraScale = .90;
        Gt3.BodyCentreCm = 34.5;
        Gt3.RearSightlineLiftCm = 15.0;
        Gt3.FrontNoseAheadCm = 267.5; // Matches SM_GT3_Shell front splitter Max.X (BodyCentre + Length/2 = 267.5 cm)
        Gt3.CollisionExtentCm = Gt3CollisionExtentCm;
        Gt3.CollisionCenterOffsetCm = Gt3CollisionCenterOffsetCm;
        Gt3.ChamferedHullSpec.FrontNoseXCm = TourCollisionModel::HuracanHullFrontNoseXCm;
        Gt3.ChamferedHullSpec.FrontShoulderXCm = GT3Layout.Front + TourCollisionModel::HullWheelbaseShoulderMarginCm;
        Gt3.ChamferedHullSpec.RearShoulderXCm = -(GT3Layout.Rear + TourCollisionModel::HullWheelbaseShoulderMarginCm);
        Gt3.ChamferedHullSpec.RearTailXCm = TourCollisionModel::HuracanHullRearTailXCm;
        Gt3.ChamferedHullSpec.MidHalfWidthCm = TourCollisionModel::HuracanHullMidHalfWidthCm;
        Gt3.ChamferedHullSpec.FrontNoseTaperCm = TourCollisionModel::HuracanHullFrontNoseTaperCm;
        Gt3.ChamferedHullSpec.RearTailTaperCm = TourCollisionModel::HuracanHullRearTailTaperCm;
        Gt3.StaticFrontCamberDeg = TourVehicle::Gt3Susp::StaticFrontCamberDeg;
        Gt3.StaticRearCamberDeg = TourVehicle::Gt3Susp::StaticRearCamberDeg;
        Gt3.VisualArchBumpMaxFrontM = TourVehicle::Gt3Susp::VisualArchBumpMaxFrontM;
        Gt3.VisualArchBumpMaxRearM = TourVehicle::Gt3Susp::VisualArchBumpMaxRearM;
        Gt3.bRenderDynamicCamber = true;
        Gt3.SteerMaxLockDeg = 26.0;
        Gt3.SteeringRatio = 13.5;
        Gt3.EstMaxLatG = 2.05;

        Gt3.Aliases = {TEXT("HURACAN"), TEXT("HURACAN_GT3"), TEXT("LAMBORGHINI"),
            TEXT("LAMBO"), TEXT("LAMBORGHINI_HURACAN_GT3")};
        Gt3.Paints = {
            {TEXT("iron-dames-83"), TEXT("Iron Dames #83"), FLinearColor(0.86f, 0.14f, 0.42f), 0.30f, 0.18f},
            {TEXT("alba"), TEXT("Alba Pearl"), FLinearColor(.78f, .76f, .69f), .28f, .26f, .72f, .14f},
            {TEXT("abissale"), TEXT("Blu Abissale"), FLinearColor(.016f, .108f, .47f), .53f, .24f, .85f, .12f},
            {TEXT("corsa"), TEXT("Arancio Corsa"), FLinearColor(.96f, .125f, .006f), .24f, .25f, .76f, .14f},
            {TEXT("smeraldo"), TEXT("Verde Smeraldo"), FLinearColor(.008f, .32f, .132f), .48f, .22f, .86f, .13f},
            {TEXT("titanio"), TEXT("Titanio Satin"), FLinearColor(.385f, .365f, .34f), .73f, .42f, .32f, .33f},
            {TEXT("volt"), TEXT("Giallo Volt"), FLinearColor(.58f, .82f, .012f), .14f, .27f, .68f, .16f},
        };
        Gt3.PreferredAiPaintOrder = {
            TEXT("abissale"), TEXT("iron-dames-83"), TEXT("corsa"),
            TEXT("volt"), TEXT("smeraldo"), TEXT("alba"), TEXT("titanio")
        };

        SetLayout(Gt3, GT3Layout);
        Gt3.MassKg = 1300.;
        Gt3.CgHeightM = 0.42;
        Gt3.LengthM = 4.66; Gt3.WidthM = 2.05; Gt3.HeightM = 1.17;
        Gt3.EngineTorqueCurve = TourUltra::FEngineTorqueCurve::ForVehicle(ETourVehicleId::HuracanGt3);
        Gt3.ShiftTuning = TourUltra::FShiftTuning::ForVehicle(ETourVehicleId::HuracanGt3);
        return Gt3;
    }

    static FVehicleEntry MakePorsche992Gt3REntry()
    {
        FVehicleEntry P992;
        P992.Id = TEXT("Porsche992GT3R");
        P992.MenuId = TEXT("porsche-992-gt3-r");
        P992.Model = ETourVehicleId::Porsche992Gt3R;
        P992.VehicleId = ETourVehicleId::Porsche992Gt3R;
        P992.VehicleClass = ETourVehicleClass::Gt3;
        P992.DrivetrainLayout = ETourDrivetrainLayout::RearFlat6;
        P992.AudioProfile = ETourAudioProfileId::Gt3Flat6Porsche992;
        P992.Kind = TourUltra::EVehicleKind::GT3RWD;

        P992.Brand = TEXT("PORSCHE");
        P992.BannerTag = TEXT("GT3");
        P992.HeroTitle = TEXT("911 GT3 R");
        P992.DisplayName = TEXT("Porsche 911 GT3 R (992)");
        P992.ShortName = TEXT("911 GT3 R");
        P992.HudShortTag = TEXT("992");
        P992.HudModelLabel = TEXT("911 GT3 R (992)");
        P992.HudAccentColor = FLinearColor::FromSRGBColor(FColor(0x22, 0xC5, 0x5E)); // #22C55E motorsport emerald (AO Racing #80 Rexy)
        P992.Category = TEXT("GT3");
        P992.Drivetrain = TEXT("RWD");
        P992.DrivetrainLabel = TEXT("4.2L Flat-6 RWD (6-spd)");
        P992.PhysicsLabel = TEXT("FIA GT3 RWD  /  no regen");
        P992.DriveLog = TEXT("GT3Flat6RWD");
        P992.Finish = TEXT("AO Racing #80 Rexy");
        P992.CreditLine = TEXT("Porsche 992 GT3R (Rexy)  /  toddeppe (base: MattDoesBlender)  /  CC BY 4.0");
        P992.SourceUrl = TEXT("sketchfab.com/3d-models/porsche-992-gt3r-rexy-858bfc7639cd44d2bc0f9c1963d00161");
        P992.Adaptation = TEXT("AO Racing #80 Rexy livery, 2.519 m 39/61 normalization, 58 mm FIA stance & multi-LODs");
        // [Real/Tuned] Porsche 911 GT3 R (992) FIA GT3 BoP mass, 4.2L flat-6 powertrain,
        // closer-ratio 6-speed sequential gearbox, mechanical LSD & swan-neck aero constants.
        static constexpr double P992BoPMassKg = 1305.0;                 // kg, FIA GT3 BoP mass (1,250 kg dry + 55 kg BoP ballast, +5 kg vs Huracan) [Real/Tuned]
        static constexpr double P992CgHeightM = 0.41;                   // m, lower flat-6 boxer CG height [Real/Estimated]
        static constexpr double P992IdleRpm = 1650.0;                   // RPM, 4.2L flat-6 idle speed [Real]
        static constexpr double P992UpshiftRpm = 9050.0;                // RPM, optimal flat-6 shift point [Real/Tuned]
        static constexpr double P992DownshiftRpm = 5000.0;              // RPM, nominal downshift point [Tuned]
        static constexpr double P992PeakPowerW = 426630.0;              // W, FIA GT3 BoP peak power (426.63 kW / 580.0 PS @ 8,400 RPM) [Real/Tuned]
        static constexpr double P992GearRatios[6] = {2.98, 2.08, 1.56, 1.24, 1.02, 0.85}; // dimensionless, closer-ratio 6-spd sequential (4th clears Eau Rouge) [Real/Tuned]
        static constexpr double P992FinalDrive = 4.64;                  // dimensionless, rear axle final drive [Real/Tuned]
        static constexpr double P992ReverseRatio = 3.05;                // dimensionless, reverse gear ratio [Estimated]
        static constexpr double P992DrivetrainEff = 0.92;               // dimensionless, sequential transaxle efficiency [Estimated]
        static constexpr double P992ShiftTimeS = 0.044;                 // s, pneumatic sequential shift time [Real/Estimated]
        static constexpr double P992EngineInertiaKgM2 = 0.18;           // kg*m^2, lighter 4.2L flat-6 reciprocating inertia [Real/Estimated]
        static constexpr double P992EngineBrakeNm = 56.0;               // N*m, flat-6 pumping/friction braking torque [Estimated]
        static constexpr double P992ClutchMaxTorqueNm = 860.0;          // N*m, multi-plate carbon race clutch capacity [Real/Estimated]
        static constexpr double P992LsdPreloadNm = 100.0;               // N*m, rear-engine mechanical LSD static preload [Real/Tuned]
        static constexpr double P992LsdPowerLock = 0.50;                // dimensionless, power ramp lock for hairpin exit drive [Real/Tuned]
        static constexpr double P992LsdCoastLock = 0.55;                // dimensionless, coast ramp lock for crisp trail-braking turn-in [Real/Tuned]
        static constexpr double P992DisplayZeroTo100S = 3.12;           // s, UI spec 0-100 km/h [Estimated]
        static constexpr double P992DisplayTopSpeedKph = 288.0;         // km/h, UI spec FIA GT3 top speed [Estimated]
        static constexpr double P992EstMaxLatG = 2.05;                  // g, estimated peak aero-assisted lateral acceleration [Estimated]

        P992.DisplayZeroTo100S = P992DisplayZeroTo100S;
        P992.DisplayTopSpeedKph = P992DisplayTopSpeedKph;

        // Exact studio-verified geometry from Docs/Vehicles/Porsche992GT3R/Model-Spec.md (Item 187).
        P992.bUsesSplitStaticPackage = true;
        P992.AssetRoot = TEXT("/Game/Vehicle/Porsche992GT3R");
        P992.AssetPrefix = TEXT("Porsche992GT3R");
        P992.BrakeLightIdleEmissive = Porsche992BrakeLightIdleEmissive;
        P992.BrakeLightPeakEmissive = Porsche992BrakeLightPeakEmissive;
        P992.StaticShellLiftM = 0.0; // Exact 58.00 mm FIA front splitter height baked into SM_Porsche992GT3R_Shell!
        P992.CameraScale = .90;
        P992.BodyCentreCm = 28.33;
        P992.RearSightlineLiftCm = 15.0;
        P992.FrontNoseAheadCm = 261.79; // Exact SM_Porsche992GT3R_Shell Max.X (+261.79 cm)
        P992.CollisionExtentCm = Porsche992GT3RCollisionExtentCm;
        P992.CollisionCenterOffsetCm = Porsche992GT3RCollisionCenterOffsetCm;
        P992.ChamferedHullSpec.FrontNoseXCm = TourCollisionModel::Porsche992HullFrontNoseXCm;
        P992.ChamferedHullSpec.FrontShoulderXCm = Porsche992GT3RLayout.Front + TourCollisionModel::HullWheelbaseShoulderMarginCm;
        P992.ChamferedHullSpec.RearShoulderXCm = -(Porsche992GT3RLayout.Rear + TourCollisionModel::HullWheelbaseShoulderMarginCm);
        P992.ChamferedHullSpec.RearTailXCm = TourCollisionModel::Porsche992HullRearTailXCm;
        P992.ChamferedHullSpec.MidHalfWidthCm = TourCollisionModel::Porsche992HullMidHalfWidthCm;
        P992.ChamferedHullSpec.FrontNoseTaperCm = TourCollisionModel::Porsche992HullFrontNoseTaperCm;
        P992.ChamferedHullSpec.RearTailTaperCm = TourCollisionModel::Porsche992HullRearTailTaperCm;
        P992.StaticFrontCamberDeg = -3.4;
        P992.StaticRearCamberDeg = -2.5;
        P992.VisualArchBumpMaxFrontM = 0.038;
        P992.VisualArchBumpMaxRearM = 0.045;
        P992.bRenderDynamicCamber = true;
        P992.SteerMaxLockDeg = 25.0;
        P992.SteeringRatio = 13.5;
        P992.EstMaxLatG = P992EstMaxLatG;

        P992.Aliases = {
            TEXT("PORSCHE"), TEXT("PORSCHE992"), TEXT("PORSCHE_992"), TEXT("PORSCHE_992_GT3R"),
            TEXT("PORSCHE_992_GT3_R"), TEXT("PORSCHE_911"), TEXT("PORSCHE_911_GT3_R"),
            TEXT("911"), TEXT("911_GT3_R"), TEXT("992"), TEXT("992GT3R"), TEXT("992_GT3R"),
            TEXT("992_GT3_R"), TEXT("GT3R"), TEXT("GT3_R"), TEXT("REXY")
        };
        P992.Paints = {
            // Coat == 0.f selects unmodified AO Racing #80 Rexy livery (Repaint == 0).
            {TEXT("rexy-80"), TEXT("AO Racing #80 Rexy"), FLinearColor(0.02f, 0.48f, 0.14f), 0.24f, 0.18f, 0.0f, 0.04f},
            {TEXT("guards-red"), TEXT("Guards Red"), FLinearColor(0.64f, 0.024f, 0.014f), 0.14f, 0.18f, 0.88f, 0.05f},
            {TEXT("shark-blue"), TEXT("Shark Blue"), FLinearColor(0.015f, 0.19f, 0.62f), 0.22f, 0.19f, 0.88f, 0.05f},
            {TEXT("racing-yellow"), TEXT("Racing Yellow"), FLinearColor(0.88f, 0.64f, 0.012f), 0.12f, 0.18f, 0.86f, 0.05f},
            {TEXT("gt-silver"), TEXT("GT Silver"), FLinearColor(0.45f, 0.47f, 0.50f), 0.84f, 0.22f, 0.85f, 0.06f},
            {TEXT("carrara-white"), TEXT("Carrara White"), FLinearColor(0.84f, 0.85f, 0.82f), 0.16f, 0.19f, 0.84f, 0.06f},
            {TEXT("roxy-pink"), TEXT("Roxy #77 Pink"), FLinearColor(0.86f, 0.11f, 0.36f), 0.20f, 0.18f, 0.86f, 0.05f},
        };
        P992.PreferredAiPaintOrder = {
            TEXT("rexy-80"), TEXT("shark-blue"), TEXT("guards-red"),
            TEXT("racing-yellow"), TEXT("roxy-pink"), TEXT("gt-silver"), TEXT("carrara-white")
        };

        SetLayout(P992, Porsche992GT3RLayout);
        P992.MassKg = P992BoPMassKg;
        P992.CgHeightM = P992CgHeightM;
        P992.IdleRpm = P992IdleRpm;
        P992.RedlineRpm = TourUltra::Porsche992RedlineRpm;
        P992.UpshiftRpm = P992UpshiftRpm;
        P992.DownshiftRpm = P992DownshiftRpm;
        P992.PeakTorqueNm = TourUltra::Porsche992BoPPeakTorqueNm;
        P992.TorquePeakRpm = TourUltra::Porsche992BoPPeakTorqueRpm;
        P992.PeakPowerW = P992PeakPowerW;
        P992.PowerPeakRpm = TourUltra::Porsche992BoPPeakPowerRpm;
        for (int32 G = 0; G < 6; ++G) P992.GearRatios[G] = P992GearRatios[G];
        P992.FinalDrive = P992FinalDrive;
        P992.ReverseRatio = P992ReverseRatio;
        P992.DrivetrainEfficiency = P992DrivetrainEff;
        P992.ShiftTimeS = P992ShiftTimeS;
        P992.EngineInertiaKgM2 = P992EngineInertiaKgM2;
        P992.EngineBrakeNm = P992EngineBrakeNm;
        P992.ClutchMaxTorqueNm = P992ClutchMaxTorqueNm;
        P992.LsdPreloadNm = P992LsdPreloadNm;
        P992.LsdPowerLock = P992LsdPowerLock;
        P992.LsdCoastLock = P992LsdCoastLock;
        P992.BaseCdA = TourAero::Porsche992Aero::CdA;
        P992.BaseClA = TourAero::Porsche992Aero::DownArea;
        P992.FrontAeroBalance = TourAero::Porsche992Aero::FrontBalance;
        P992.LengthM = 4.768; P992.WidthM = 2.049; P992.HeightM = 1.246;
        P992.EngineTorqueCurve = TourUltra::FEngineTorqueCurve::ForVehicle(ETourVehicleId::Porsche992Gt3R);
        P992.ShiftTuning = TourUltra::FShiftTuning::ForVehicle(ETourVehicleId::Porsche992Gt3R);
        return P992;
    }

    const TArray<FVehicleEntry>& All()
    {
        static const TArray<FVehicleEntry> Entries = []()
        {
            TArray<FVehicleEntry> List;
            List.Add(MakeSu7Entry());
            List.Add(MakeHuracanGt3Entry());
            List.Add(MakePorsche992Gt3REntry());
            return List;
        }();
        return Entries;
    }

    FString NormalizeId(const FString& Raw)
    {
        FString Id = Raw.TrimStartAndEnd().ToUpper();
        Id.ReplaceInline(TEXT("-"), TEXT("_"));
        Id.ReplaceInline(TEXT(" "), TEXT("_"));
        for (const FVehicleEntry& Entry : All())
        {
            FString MenuNorm = FString(Entry.MenuId).ToUpper();
            MenuNorm.ReplaceInline(TEXT("-"), TEXT("_"));
            if (Id.Equals(Entry.Id, ESearchCase::IgnoreCase) ||
                (!MenuNorm.IsEmpty() && Id == MenuNorm) ||
                Entry.Aliases.Contains(Id))
            {
                return Entry.Id;
            }
        }
        return Id;
    }

    const FVehicleEntry* Find(const FString& IdOrAlias)
    {
        const FString Id = NormalizeId(IdOrAlias);
        for (const FVehicleEntry& Entry : All())
        {
            if (Id.Equals(Entry.Id, ESearchCase::IgnoreCase))
                return &Entry;
        }
        return nullptr;
    }

    const FVehicleEntry& ByKind(ETourVehicleId Kind)
    {
        for (const FVehicleEntry& Entry : All())
        {
            if (Entry.Model == Kind)
                return Entry;
        }
        return All()[0];
    }

    const FVehicleEntry& GetVehicleSpec(ETourVehicleId Id)
    {
        return ByKind(Id);
    }

    TArray<const FVehicleEntry*> ByClass(ETourVehicleClass Class)
    {
        TArray<const FVehicleEntry*> Out;
        for (const FVehicleEntry& Entry : All())
        {
            if (Entry.VehicleClass == Class)
                Out.Add(&Entry);
        }
        return Out;
    }

    const FVehicleEntry& Selected()
    {
        // Parsed on demand (never cached in static state that a CDO
        // constructor could observe before the command line is ready).
        const FVehicleEntry* Result = &All()[0];
        FString Requested;
        if (FParse::Value(FCommandLine::Get(), TEXT("TourCar="), Requested) && !Requested.IsEmpty())
        {
            if (const FVehicleEntry* Found = Find(Requested))
            {
                Result = Found;
            }
            else
            {
                UE_LOG(LogTemp, Warning, TEXT("TOUR car='%s' is not a known vehicle; using %s."),
                    *Requested, All()[0].Id);
            }
        }
        static FString LastLogged;
        if (LastLogged != Result->Id)
        {
            LastLogged = Result->Id;
            UE_LOG(LogTemp, Display, TEXT("TOUR car=%s (%s) mass=%.1f kg"), Result->Id, Result->DisplayName, Result->MassKg);
        }
        return *Result;
    }

    TourUltra::FVehicleProfile MakeProfile(const FVehicleEntry& Entry)
    {
        return Entry;
    }
}
