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

    static FVehiclePaintDescriptor MakePaint(
        const TCHAR* Id,
        const TCHAR* Name,
        const TCHAR* NameZh,
        ELiveryKind Kind,
        const FLinearColor& Color,
        const FLinearColor& AccentColor,
        float Metallic,
        float Roughness,
        ETourPaintFinishClass FinishClass,
        float FlakeStrength,
        bool bShowStripe,
        bool bUniqueOnGrid,
        uint8 HueBucket,
        const TCHAR* BodyBaseColorPath = nullptr,
        const TCHAR* GlassBaseColorPath = nullptr,
        const FLinearColor& CaliperColor = FLinearColor(-1.f, -1.f, -1.f, 0.f))
    {
        const TourVehiclePbr::FTourPaintFinishSpec Finish = TourVehiclePbr::ResolveFinishSpec(FinishClass);
        FVehiclePaintDescriptor Desc;
        Desc.Id = Id;
        Desc.Name = Name;
        Desc.NameZh = NameZh;
        Desc.Kind = Kind;
        Desc.Color = Color;
        Desc.AccentColor = AccentColor;
        Desc.Metallic = Metallic;
        Desc.Roughness = Roughness;
        Desc.Coat = Finish.Coat;
        Desc.CoatRoughness = Finish.CoatRoughness;
        Desc.FlakeStrength = FlakeStrength;
        Desc.bShowStripe = bShowStripe;
        Desc.bUniqueOnGrid = bUniqueOnGrid;
        Desc.HueBucket = HueBucket;
        Desc.BodyBaseColorPath = BodyBaseColorPath;
        Desc.GlassBaseColorPath = GlassBaseColorPath;
        Desc.CaliperColor = CaliperColor;
        Desc.FinishClass = FinishClass;
        return Desc;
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
        Su7.EngineLayout = TEXT("AWD Tri-Motor");
        Su7.Aspiration = TEXT("Electric");
        Su7.PhysicsLabel = TEXT("TourUltra envelope  /  active physics");
        Su7.DriveLog = TEXT("Ultra2025");
        Su7.Finish = TEXT("Yellow");
        Su7.CreditLine = TEXT("Xiaomi SU7  /  Mona x Supercars  /  Inferred source");
        Su7.SourceUrl = TEXT("sketchfab.com/models/ca2cda599f5341068c992c9f44551bf9");
        Su7.Adaptation = TEXT("SU7 Max with added wing, calipers, yellow paint and stripes");
        Su7.DisplayZeroTo100S = 2.39;
        Su7.DisplayTopSpeedKph = 362.0;

        Su7.bUsesSplitStaticPackage = false;
        Su7.bHasCombustionExhaust = false; // Strictly disabled on Xiaomi SU7 Ultra EV!
        Su7.AssetPrefix = TEXT("SU7");
        Su7.BrakeLightIdleEmissive = Su7TailLightIdleGlow;
        Su7.BrakeLightPeakEmissive = Su7TailBrakePeakGlow;
        Su7.StaticShellLiftM = 0.0;
        Su7.CameraScale = 1.0;
        Su7.BodyCentreCm = 0.0;
        Su7.RearSightlineLiftCm = 95.0;
        static constexpr double Su7SteeringRatio = 13.5; // rad/rad [Real], SU7 Ultra production road-car steering rack ratio
        Su7.SteerMaxLockDeg = 31.0;
        Su7.SteeringRatio = Su7SteeringRatio;
        Su7.EstMaxLatG = 1.55;

        Su7.Aliases = {TEXT("ULTRA"), TEXT("SU7_ULTRA"), TEXT("XIAOMI")};
        Su7.Paints = {
            // Wave B Option 2 + Item 630 PBR Contract: 7 curated Xiaomi SU7 Ultra looks via ETourPaintFinishClass.
            MakePaint(TEXT("lightning-yellow"),   TEXT("Lightning Yellow"),    TEXT("\u95EA\u7535\u9EC4 \u00B7 \u7ECF\u5178\u62C9\u82B1"), ELiveryKind::MinimalistStripe, FLinearColor(1.00f, 0.44f, 0.003f),  FLinearColor(0.11f, 0.115f, 0.125f), 0.36f, 0.16f, ETourPaintFinishClass::GlossClearCoat, 0.62f, true,  false, 3, nullptr, nullptr, FLinearColor(1.00f, 0.47f, 0.016f, 1.f)),
            MakePaint(TEXT("verdant-emerald"),    TEXT("Parrot Green"),        TEXT("\u9E66\u9E49\u7EFF \u00B7 \u51C0\u7248"),             ELiveryKind::FactoryPaint,     FLinearColor(0.006f, 0.125f, 0.072f), FLinearColor(0.76f, 0.62f, 0.24f),   0.72f, 0.18f, ETourPaintFinishClass::GlossClearCoat, 0.64f, false, false, 4, nullptr, nullptr, FLinearColor(0.76f, 0.62f, 0.24f, 1.f)),
            MakePaint(TEXT("obsidian-gold"),      TEXT("Obsidian Black Gold"), TEXT("\u66DC\u77F3\u9ED1 \u00B7 \u938F\u91D1\u7248"),       ELiveryKind::MinimalistStripe, FLinearColor(0.014f, 0.016f, 0.022f), FLinearColor(0.68f, 0.50f, 0.16f),   0.62f, 0.13f, ETourPaintFinishClass::GlossClearCoat, 0.45f, true,  false, 0, nullptr, nullptr, FLinearColor(0.72f, 0.54f, 0.18f, 1.f)),
            MakePaint(TEXT("pearl-white-track"),  TEXT("Pearl White Track"),   TEXT("\u73CD\u73E0\u767D \u00B7 \u8D5B\u9053\u7248"),       ELiveryKind::MinimalistStripe, FLinearColor(0.86f, 0.86f, 0.83f),   FLinearColor(0.022f, 0.024f, 0.028f), 0.22f, 0.17f, ETourPaintFinishClass::GlossClearCoat, 0.42f, true,  false, 0, nullptr, nullptr, FLinearColor(0.68f, 0.016f, 0.012f, 1.f)),
            MakePaint(TEXT("space-silver-clean"), TEXT("Space Silver"),        TEXT("\u592A\u7A7A\u94F6 \u00B7 \u51C0\u7248"),             ELiveryKind::FactoryPaint,     FLinearColor(0.44f, 0.47f, 0.52f),   FLinearColor(0.68f, 0.016f, 0.012f), 0.86f, 0.19f, ETourPaintFinishClass::GlossClearCoat, 0.65f, false, false, 0, nullptr, nullptr, FLinearColor(0.68f, 0.016f, 0.012f, 1.f)),
            MakePaint(TEXT("rosso-corsa-clean"),  TEXT("Rosso Corsa"),         TEXT("\u7ADE\u901F\u7EA2 \u00B7 \u51C0\u7248"),             ELiveryKind::FactoryPaint,     FLinearColor(0.58f, 0.010f, 0.007f), FLinearColor(1.00f, 0.47f, 0.016f),  0.16f, 0.14f, ETourPaintFinishClass::GlossClearCoat, 0.32f, false, false, 1, nullptr, nullptr, FLinearColor(1.00f, 0.47f, 0.016f, 1.f)),
            MakePaint(TEXT("titanium-satin"),     TEXT("Titanium Satin"),      TEXT("\u949B\u91D1\u54D1\u5149"),                           ELiveryKind::FactoryPaint,     FLinearColor(0.17f, 0.18f, 0.21f),   FLinearColor(0.95f, 0.26f, 0.012f),  0.72f, 0.38f, ETourPaintFinishClass::SatinMagno,     0.20f, false, false, 0, nullptr, nullptr, FLinearColor(0.95f, 0.26f, 0.012f, 1.f)),
        };
        Su7.PreferredAiPaintOrder = {
            TEXT("verdant-emerald"), TEXT("rosso-corsa-clean"), TEXT("pearl-white-track"),
            TEXT("lightning-yellow"), TEXT("obsidian-gold"), TEXT("space-silver-clean"), TEXT("titanium-satin")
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
        Su7.FrontAeroBalance = TourUltra::Su7FrontAeroBalance;
        Su7.FrontNoseAheadCm = 260.0; // Matches SM_Sable_Shell front splitter Max.X (+257..260 cm)
        Su7.HeadlightLocalOffsetCm = FVector(228.0, 72.0, 20.0); // ~70 cm off ground at SU7 Ultra matrix LED lenses
        Su7.LengthM = 5.112; Su7.WidthM = 1.970; Su7.HeightM = 1.467;
        Su7.ChamferedHullSpec.FrontNoseXCm = TourCollisionModel::Su7HullFrontNoseXCm;
        Su7.ChamferedHullSpec.FrontShoulderXCm = SU7Layout.Front + TourCollisionModel::HullWheelbaseShoulderMarginCm;
        Su7.ChamferedHullSpec.RearShoulderXCm = -(SU7Layout.Rear + TourCollisionModel::HullWheelbaseShoulderMarginCm);
        Su7.ChamferedHullSpec.RearTailXCm = TourCollisionModel::Su7HullRearTailXCm;
        Su7.ChamferedHullSpec.MidHalfWidthCm = TourCollisionModel::Su7HullMidHalfWidthCm;
        Su7.ChamferedHullSpec.FrontNoseTaperCm = TourCollisionModel::Su7HullFrontNoseTaperCm;
        Su7.ChamferedHullSpec.RearTailTaperCm = TourCollisionModel::Su7HullRearTailTaperCm;
        // Visuals 3.2A: SU7 Ultra physical contact footprint (1:1 CG-local cm; body [-255, +257], WB 3.00 m).
        Su7.ContactFootprint = { 17.0f, 203.0f, 84.0f, 28.0f, 155.0f, -145.0f, 85.0f, 32.0f, 15.0f, 10.0f, 1.0f, 0.22f };
        Su7.WiperSpec.bHasWiper = false;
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
        Gt3.EngineLayout = TEXT("Mid 42/58");
        Gt3.Aspiration = TEXT("Naturally Aspirated");
        Gt3.PhysicsLabel = TEXT("GT3RWD active profile  /  no regen");
        Gt3.DriveLog = TEXT("GT3V10RWD");
        Gt3.Finish = TEXT("Iron Dames #83");
        Gt3.CreditLine = TEXT("Lamborghini Huracan GT3  /  toddeppe  /  CC BY 4.0");
        Gt3.SourceUrl = TEXT("sketchfab.com/models/96b91c8d81ba4152bb4c7e3c0e59a110");
        Gt3.Adaptation = TEXT("Iron Dames livery, PBR textures remapped for UnrealTour");
        Gt3.DisplayZeroTo100S = 3.20;
        Gt3.DisplayTopSpeedKph = 290.0;

        Gt3.bUsesSplitStaticPackage = true;
        Gt3.bHasCombustionExhaust = true;
        Gt3.AssetRoot = TEXT("/Game/Vehicle/GT3");
        Gt3.AssetPrefix = TEXT("GT3");
        Gt3.BrakeLightIdleEmissive = HuracanBrakeLightIdleEmissive;
        Gt3.BrakeLightPeakEmissive = HuracanBrakeLightPeakEmissive;
        Gt3.StaticShellLiftM = TourVehicle::Gt3Susp::StaticShellLiftM;
        Gt3.CameraScale = .90;
        Gt3.BodyCentreCm = 34.5;
        Gt3.RearSightlineLiftCm = 15.0;
        Gt3.FrontNoseAheadCm = 267.5; // Matches SM_GT3_Shell front splitter Max.X (BodyCentre + Length/2 = 267.5 cm)
        Gt3.HeadlightLocalOffsetCm = FVector(230.0, 68.0, 12.0); // ~60 cm off ground at Huracan GT3 low wedge lenses
        Gt3.CollisionExtentCm = Gt3CollisionExtentCm;
        Gt3.CollisionCenterOffsetCm = Gt3CollisionCenterOffsetCm;
        Gt3.ChamferedHullSpec.FrontNoseXCm = TourCollisionModel::HuracanHullFrontNoseXCm;
        Gt3.ChamferedHullSpec.FrontShoulderXCm = GT3Layout.Front + TourCollisionModel::HullWheelbaseShoulderMarginCm;
        Gt3.ChamferedHullSpec.RearShoulderXCm = -(GT3Layout.Rear + TourCollisionModel::HullWheelbaseShoulderMarginCm);
        Gt3.ChamferedHullSpec.RearTailXCm = TourCollisionModel::HuracanHullRearTailXCm;
        Gt3.ChamferedHullSpec.MidHalfWidthCm = TourCollisionModel::HuracanHullMidHalfWidthCm;
        Gt3.ChamferedHullSpec.FrontNoseTaperCm = TourCollisionModel::HuracanHullFrontNoseTaperCm;
        Gt3.ChamferedHullSpec.RearTailTaperCm = TourCollisionModel::HuracanHullRearTailTaperCm;
        // Visuals 3.2A: Huracan GT3 EVO2 physical contact footprint (body [-199, +269], 42/58 mid-engine, 58 mm splitter).
        Gt3.ContactFootprint = { 45.0f, 193.0f, 88.0f, 24.0f, 153.7f, -111.3f, 79.92f, 31.0f, 16.5f, 10.0f, 1.0f, 0.22f };
        // Visuals 3.2B + Contender A P0-5: Verified SM_GT3_Shell windscreen plane (bot=163.3,23.5 top=80.9,56.7).
        // SM_GT3_Shell already contains a baked static cowl wiper, so set bHasBakedStaticWiper=true to eliminate
        // the double-wiper bug while preserving bHasWiper=true and dynamic glass cleared-arc wetness!
        Gt3.WiperSpec = { true, FVector(163.8, 0.0, 24.8), FVector(0.370, 0.0, 0.929), FVector(-0.929, 0.0, 0.370), 10.0f, 68.0f, 14.0f, 70.0f, -56.0f, -56.0f, 56.0f, true };
        Gt3.StaticFrontCamberDeg = TourVehicle::Gt3Susp::StaticFrontCamberDeg;
        Gt3.StaticRearCamberDeg = TourVehicle::Gt3Susp::StaticRearCamberDeg;
        Gt3.VisualArchBumpMaxFrontM = TourVehicle::Gt3Susp::VisualArchBumpMaxFrontM;
        Gt3.VisualArchBumpMaxRearM = TourVehicle::Gt3Susp::VisualArchBumpMaxRearM;
        Gt3.bRenderDynamicCamber = true;
        static constexpr double HuracanSteeringRatio = 11.5; // rad/rad [Real], Huracan GT3 EVO2 quick FIA GT3 steering rack ratio
        Gt3.SteerMaxLockDeg = 26.0;
        Gt3.SteeringRatio = HuracanSteeringRatio;
        Gt3.EstMaxLatG = 2.05;

        Gt3.Aliases = {TEXT("HURACAN"), TEXT("HURACAN_GT3"), TEXT("LAMBORGHINI"),
            TEXT("LAMBO"), TEXT("LAMBORGHINI_HURACAN_GT3")};
        Gt3.Paints = {
            // Wave B Option 2 + Item 630 PBR Contract: Hero Iron Dames #83 + 5 clean UV0 PaintMask Lamborghini finishes.
            MakePaint(TEXT("iron-dames-83"),    TEXT("Iron Dames #83"),       TEXT("Iron Dames #83"),                                     ELiveryKind::RaceLivery,       FLinearColor(0.86f, 0.14f, 0.42f),   FLinearColor(0.04f, 0.04f, 0.05f),   0.30f, 0.18f, ETourPaintFinishClass::RaceVinylGloss, 0.25f, false, true,  6),
            MakePaint(TEXT("grigio-titans"),    TEXT("Grigio Titans Matte"),  TEXT("\u6CF0\u5766\u54D1\u5149\u7070"),                     ELiveryKind::FactoryPaint,     FLinearColor(0.16f, 0.165f, 0.18f),  FLinearColor(0.03f, 0.03f, 0.035f),  0.68f, 0.40f, ETourPaintFinishClass::SatinMagno,     0.20f, false, false, 0),
            MakePaint(TEXT("arancio-borealis"), TEXT("Arancio Borealis"),     TEXT("\u6781\u5149\u6A59"),                                 ELiveryKind::FactoryPaint,     FLinearColor(0.94f, 0.18f, 0.008f),  FLinearColor(0.02f, 0.02f, 0.024f),  0.38f, 0.17f, ETourPaintFinishClass::GlossClearCoat, 0.58f, false, false, 2),
            MakePaint(TEXT("bianco-tricolore"), TEXT("Bianco Tricolore"),     TEXT("\u7EAF\u767D \u00B7 \u610F\u5F0F\u4E09\u8272"),       ELiveryKind::MinimalistStripe, FLinearColor(0.84f, 0.85f, 0.82f),   FLinearColor(0.014f, 0.36f, 0.11f),  0.22f, 0.17f, ETourPaintFinishClass::GlossClearCoat, 0.38f, true,  false, 0),
            MakePaint(TEXT("blu-cepheus"),      TEXT("Blu Cepheus"),          TEXT("\u4ED9\u738B\u84DD"),                                 ELiveryKind::FactoryPaint,     FLinearColor(0.014f, 0.16f, 0.62f),  FLinearColor(0.02f, 0.02f, 0.025f),  0.58f, 0.18f, ETourPaintFinishClass::GlossClearCoat, 0.60f, false, false, 5),
            MakePaint(TEXT("nero-nemesis"),     TEXT("Nero Nemesis Satin"),   TEXT("\u590D\u4EC7\u5973\u795E\u54D1\u5149\u9ED1"),         ELiveryKind::MinimalistStripe, FLinearColor(0.022f, 0.024f, 0.028f), FLinearColor(0.68f, 0.48f, 0.12f),  0.45f, 0.38f, ETourPaintFinishClass::SatinMagno,     0.18f, true,  false, 0),
        };
        Gt3.PreferredAiPaintOrder = {
            TEXT("arancio-borealis"), TEXT("blu-cepheus"), TEXT("iron-dames-83"),
            TEXT("bianco-tricolore"), TEXT("grigio-titans"), TEXT("nero-nemesis")
        };

        SetLayout(Gt3, GT3Layout);
        Gt3.MassKg = 1300.;
        Gt3.CgHeightM = 0.42;
        Gt3.LengthM = 4.66; Gt3.WidthM = 2.05; Gt3.HeightM = 1.17;
        Gt3.EngineTorqueCurve = TourUltra::FEngineTorqueCurve::ForVehicle(ETourVehicleId::HuracanGt3);
        Gt3.ShiftTuning = TourUltra::FShiftTuning::ForVehicle(ETourVehicleId::HuracanGt3);
        Gt3.Powertrain = TourUltra::FPowertrainCalibration::ForVehicle(ETourVehicleId::HuracanGt3);
        Gt3.ShiftTimeS = Gt3.ShiftTuning.ShiftCutDurationS;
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
        P992.EngineLayout = TEXT("Rear 39/61");
        P992.Aspiration = TEXT("Naturally Aspirated");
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
        static constexpr double P992EngineInertiaKgM2 = 0.18;           // kg*m^2, lighter 4.2L flat-6 reciprocating inertia [Real/Estimated]
        static constexpr double P992ClutchMaxTorqueNm = 860.0;          // N*m, multi-plate carbon race clutch capacity [Real/Estimated]
        static constexpr const TourUltra::FGt3DiffProfile& P992Diff = TourUltra::FGt3DiffTable::Find(ETourVehicleId::Porsche992Gt3R);
        static constexpr double P992DisplayZeroTo100S = 3.12;           // s, UI spec 0-100 km/h [Estimated]
        static constexpr double P992DisplayTopSpeedKph = 288.0;         // km/h, UI spec FIA GT3 top speed [Estimated]
        static constexpr double P992EstMaxLatG = 2.05;                  // g, estimated peak aero-assisted lateral acceleration [Estimated]

        P992.DisplayZeroTo100S = P992DisplayZeroTo100S;
        P992.DisplayTopSpeedKph = P992DisplayTopSpeedKph;

        // Exact studio-verified geometry from Docs/Vehicles/Porsche992GT3R/Model-Spec.md (Item 187).
        P992.bUsesSplitStaticPackage = true;
        P992.bHasCombustionExhaust = true;
        P992.AssetRoot = TEXT("/Game/Vehicle/Porsche992GT3R");
        P992.AssetPrefix = TEXT("Porsche992GT3R");
        P992.BrakeLightIdleEmissive = Porsche992BrakeLightIdleEmissive;
        P992.BrakeLightPeakEmissive = Porsche992BrakeLightPeakEmissive;
        P992.StaticShellLiftM = 0.0; // Exact 58.00 mm FIA front splitter height baked into SM_Porsche992GT3R_Shell!
        P992.CameraScale = .90;
        P992.BodyCentreCm = 28.33;
        P992.RearSightlineLiftCm = 15.0;
        P992.FrontNoseAheadCm = 261.79; // Exact SM_Porsche992GT3R_Shell Max.X (+261.79 cm)
        P992.HeadlightLocalOffsetCm = FVector(228.0, 68.0, 14.0); // ~64 cm off ground at 992 GT3 R LED headlamp center
        P992.CollisionExtentCm = Porsche992GT3RCollisionExtentCm;
        P992.CollisionCenterOffsetCm = Porsche992GT3RCollisionCenterOffsetCm;
        P992.ChamferedHullSpec.FrontNoseXCm = TourCollisionModel::Porsche992HullFrontNoseXCm;
        P992.ChamferedHullSpec.FrontShoulderXCm = Porsche992GT3RLayout.Front + TourCollisionModel::HullWheelbaseShoulderMarginCm;
        P992.ChamferedHullSpec.RearShoulderXCm = -(Porsche992GT3RLayout.Rear + TourCollisionModel::HullWheelbaseShoulderMarginCm);
        P992.ChamferedHullSpec.RearTailXCm = TourCollisionModel::Porsche992HullRearTailXCm;
        P992.ChamferedHullSpec.MidHalfWidthCm = TourCollisionModel::Porsche992HullMidHalfWidthCm;
        P992.ChamferedHullSpec.FrontNoseTaperCm = TourCollisionModel::Porsche992HullFrontNoseTaperCm;
        P992.ChamferedHullSpec.RearTailTaperCm = TourCollisionModel::Porsche992HullRearTailTaperCm;
        // Visuals 3.2A: Porsche 911 GT3 R (992) physical contact footprint (body [-205, +262], 39/61 rear-engine, 318/358 slicks).
        P992.ContactFootprint = { 43.5f, 188.5f, 88.0f, 24.0f, 153.66f, -98.24f, 81.50f, 31.5f, 17.5f, 10.0f, 1.0f, 0.22f };
        // Visuals 3.2B: Verified SM_Porsche992GT3R_Shell windscreen plane (bot=123.8,28.9 top=50.1,65.5 slope=82.3 cm)
        P992.WiperSpec = { true, FVector(124.4, 0.0, 30.2), FVector(0.449, 0.0, 0.893), FVector(-0.893, 0.0, 0.449), 9.0f, 64.0f, 13.0f, 66.0f, -56.0f, -56.0f, 56.0f };
        P992.StaticFrontCamberDeg = TourVehicle::Porsche992Susp::StaticFrontCamberDeg;
        P992.StaticRearCamberDeg = TourVehicle::Porsche992Susp::StaticRearCamberDeg;
        P992.VisualArchBumpMaxFrontM = 0.038;
        P992.VisualArchBumpMaxRearM = 0.045;
        P992.bRenderDynamicCamber = true;
        static constexpr double P992SteeringRatio = 11.5; // rad/rad [Real], Porsche 911 GT3 R (992) quick FIA GT3 steering rack ratio
        P992.SteerMaxLockDeg = 25.0;
        P992.SteeringRatio = P992SteeringRatio;
        P992.EstMaxLatG = P992EstMaxLatG;

        P992.Aliases = {
            TEXT("PORSCHE"), TEXT("PORSCHE992"), TEXT("PORSCHE_992"), TEXT("PORSCHE_992_GT3R"),
            TEXT("PORSCHE_992_GT3_R"), TEXT("PORSCHE_911"), TEXT("PORSCHE_911_GT3_R"),
            TEXT("911"), TEXT("911_GT3_R"), TEXT("992"), TEXT("992GT3R"), TEXT("992_GT3R"),
            TEXT("992_GT3_R"), TEXT("GT3R"), TEXT("GT3_R"), TEXT("REXY")
        };
        P992.Paints = {
            // Wave B Option 2 + Item 630 PBR Contract: Hero AO Racing #80 Rexy + 4 clean UV0 PaintMask Porsche finishes.
            MakePaint(TEXT("rexy-80"),        TEXT("AO Racing #80 Rexy"),  TEXT("AO Racing #80 Rexy"),                               ELiveryKind::RaceLivery,       FLinearColor(0.02f, 0.48f, 0.14f),   FLinearColor(0.92f, 0.92f, 0.90f),   0.24f, 0.18f, ETourPaintFinishClass::RaceVinylGloss, 0.20f, false, true,  4),
            MakePaint(TEXT("gt-silver"),      TEXT("GT Silver Metallic"),  TEXT("GT \u94F6"),                                        ELiveryKind::FactoryPaint,     FLinearColor(0.46f, 0.48f, 0.52f),   FLinearColor(0.04f, 0.04f, 0.05f),   0.84f, 0.18f, ETourPaintFinishClass::GlossClearCoat, 0.64f, false, false, 0),
            MakePaint(TEXT("guards-red"),     TEXT("Guards Red"),          TEXT("\u536B\u58EB\u7EA2"),                               ELiveryKind::FactoryPaint,     FLinearColor(0.62f, 0.016f, 0.010f), FLinearColor(0.03f, 0.03f, 0.035f),  0.12f, 0.15f, ETourPaintFinishClass::GlossClearCoat, 0.08f, false, false, 1),
            MakePaint(TEXT("shark-blue"),     TEXT("Shark Blue"),          TEXT("\u9CA8\u9C7C\u84DD"),                               ELiveryKind::FactoryPaint,     FLinearColor(0.012f, 0.22f, 0.72f),  FLinearColor(0.03f, 0.03f, 0.035f),  0.24f, 0.16f, ETourPaintFinishClass::GlossClearCoat, 0.30f, false, false, 5),
            MakePaint(TEXT("chalk-heritage"), TEXT("Chalk Motorsport"),    TEXT("\u54D1\u7070 \u00B7 \u8D5B\u9053\u6761\u7EB9"),     ELiveryKind::MinimalistStripe, FLinearColor(0.56f, 0.55f, 0.51f),   FLinearColor(0.024f, 0.026f, 0.030f), 0.14f, 0.18f, ETourPaintFinishClass::GlossClearCoat, 0.12f, true,  false, 0),
        };
        P992.PreferredAiPaintOrder = {
            TEXT("guards-red"), TEXT("shark-blue"), TEXT("gt-silver"),
            TEXT("rexy-80"), TEXT("chalk-heritage")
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
        P992.EngineInertiaKgM2 = P992EngineInertiaKgM2;
        P992.ClutchMaxTorqueNm = P992ClutchMaxTorqueNm;
        P992.LsdPreloadNm = P992Diff.PreloadNm;
        P992.LsdPowerLock = P992Diff.PowerLock;
        P992.LsdCoastLock = P992Diff.CoastLock;
        P992.BaseCdA = TourAero::Porsche992Aero::CdA;
        P992.BaseClA = TourAero::Porsche992Aero::DownArea;
        P992.FrontAeroBalance = TourAero::Porsche992Aero::FrontBalance;
        P992.LengthM = 4.768; P992.WidthM = 2.049; P992.HeightM = 1.246;
        P992.EngineTorqueCurve = TourUltra::FEngineTorqueCurve::ForVehicle(ETourVehicleId::Porsche992Gt3R);
        P992.ShiftTuning = TourUltra::FShiftTuning::ForVehicle(ETourVehicleId::Porsche992Gt3R);
        P992.Powertrain = TourUltra::FPowertrainCalibration::ForVehicle(ETourVehicleId::Porsche992Gt3R);
        P992.ShiftTimeS = P992.ShiftTuning.ShiftCutDurationS;
        return P992;
    }

    static FVehicleEntry MakeMercedesAmgGt3EvoEntry()
    {
        FVehicleEntry Amg;
        Amg.Id = TEXT("MercedesAmgGT3Evo");
        Amg.MenuId = TEXT("mercedes-amg-gt3-evo");
        Amg.Model = ETourVehicleId::MercedesAmgGt3Evo;
        Amg.VehicleId = ETourVehicleId::MercedesAmgGt3Evo;
        Amg.VehicleClass = ETourVehicleClass::Gt3;
        Amg.DrivetrainLayout = ETourDrivetrainLayout::FrontMidV8;
        Amg.AudioProfile = ETourAudioProfileId::Gt3V8Amg;
        Amg.Kind = TourUltra::EVehicleKind::GT3RWD;

        Amg.Brand = TEXT("MERCEDES-AMG");
        Amg.BannerTag = TEXT("GT3");
        Amg.HeroTitle = TEXT("AMG GT3 Evo");
        Amg.DisplayName = TEXT("Mercedes-AMG GT3 Evo");
        Amg.ShortName = TEXT("AMG GT3 EVO");
        Amg.HudShortTag = TEXT("AMG");
        Amg.HudModelLabel = TEXT("AMG GT3 EVO");
        Amg.HudAccentColor = FLinearColor::FromSRGBColor(FColor(0x25, 0x63, 0xEB)); // #2563EB Red Bull cobalt blue
        Amg.Category = TEXT("GT3");
        Amg.Drivetrain = TEXT("RWD");
        Amg.DrivetrainLabel = TEXT("6.2L NA V8 RWD (6-spd)");
        Amg.EngineLayout = TEXT("Front-Mid 51/49");
        Amg.Aspiration = TEXT("Naturally Aspirated");
        Amg.PhysicsLabel = TEXT("FIA GT3 Front-Mid V8  /  no regen");
        Amg.DriveLog = TEXT("GT3V8AmgRWD");
        Amg.Finish = TEXT("Red Bull #3");
        Amg.CreditLine = TEXT("Mercedes-AMG GT3 (Red Bull #3)  /  toddeppe  /  CC BY 4.0");
        Amg.SourceUrl = TEXT("sketchfab.com/3d-models/mercedes-benz-amg-gt3-red-bull-83c34fe5c0d64d838bc3c5e0f2d7f56a");
        Amg.Adaptation = TEXT("Red Bull #3 DTM livery, 2.625 m 51/49 normalization, subdivided 2,304-tri slicks, 3-ch ACES taillights & multi-LODs");

        // Authentic real-world FIA GT3 BoP SI specs (Mercedes-AMG GT3 Evo, 6.2L NA M159 V8, 51/49 front-mid).
        static constexpr double AmgBoPMassKg = 1330.0;                  // kg, FIA GT3 BoP mass [Real/Tuned]
        static constexpr double AmgCgHeightM = TourVehicle::MercedesAmgSusp::CgHeightM; // m, 0.44 m front-mid V8 CG [Real/Estimated]
        static constexpr double AmgIdleRpm = 1250.0;                    // RPM, 6.2L cross-plane V8 idle speed [Real]
        static constexpr double AmgUpshiftRpm = 7100.0;                 // RPM, optimal 6.2L V8 upshift point [Real/Tuned]
        static constexpr double AmgDownshiftRpm = 3900.0;               // RPM, nominal downshift point [Tuned]
        static constexpr double AmgPeakPowerW = 431180.0;               // W, FIA GT3 BoP peak power (431.18 kW @ 6,750 RPM) [Real/Tuned]
        static constexpr double AmgGearRatios[6] = {2.80, 1.94, 1.48, 1.20, 1.00, 0.86}; // dimensionless, close-ratio 6-spd sequential (1.44x 1->2 drop matching Huracan/992) [Real/Tuned]
        static constexpr double AmgFinalDrive = 3.68;                   // dimensionless, Hewland/AMG transaxle final drive [Real/Tuned]
        static constexpr double AmgReverseRatio = 2.85;                 // dimensionless, reverse gear ratio [Estimated]
        static constexpr double AmgDrivetrainEff = 0.92;                // dimensionless, sequential transaxle efficiency [Estimated]
        static constexpr double AmgEngineInertiaKgM2 = 0.28;            // kg*m^2, heavy 6.2L cross-plane V8 reciprocating inertia [Real/Estimated]
        static constexpr double AmgClutchMaxTorqueNm = 1050.0;          // N*m, heavy-duty carbon race clutch for 635 Nm V8 [Real/Estimated]
        static constexpr const TourUltra::FGt3DiffProfile& AmgDiff = TourUltra::FGt3DiffTable::Find(ETourVehicleId::MercedesAmgGt3Evo);
        static constexpr double AmgLengthM = 4.631;                     // m, Wave 1A UE-verified SM_MercedesAmgGT3Evo_Shell length [Real/Source]
        static constexpr double AmgWidthM = 2.048;                      // m, Wave 1A UE-verified SM_MercedesAmgGT3Evo_Shell width [Real/Source]
        static constexpr double AmgHeightM = 1.264;                     // m, Wave 1A UE-verified SM_MercedesAmgGT3Evo_Shell height [Real/Source]
        static constexpr double AmgBodyCentreCm = -5.83;                // cm, Wave 1A UE-verified shell CG-to-midpoint offset [Real/Source]
        static constexpr double AmgCameraScale = 0.90;                  // dimensionless, GT3 chase camera framing scale [Real/Source]
        static constexpr double AmgRearSightlineLiftCm = 15.0;          // cm, GT3 chase camera rear sightline lift [Real/Source]
        static constexpr double AmgVisualArchBumpMaxFrontM = 0.038;     // m, Wave 1A verified front wheel-arch compression clearance [Real/Source]
        static constexpr double AmgVisualArchBumpMaxRearM = 0.045;      // m, Wave 1A verified rear wheel-arch compression clearance [Real/Source]
        static constexpr double AmgSteerMaxLockDeg = 26.0;              // deg, FIA GT3 front rack lock [Real]
        static constexpr double AmgSteeringRatio = 11.8;                // rad/rad [Real], Mercedes-AMG GT3 Evo front-mid FIA GT3 rack ratio
        static constexpr double AmgEstMaxLatG = 2.05;                   // g, estimated peak aero-assisted lateral acceleration [Estimated]

        // Factory FIA GT3 homologation showcase specs (locked by TourMenuTests;
        // physical Silverstone BoP restrictor peak power is AmgPeakPowerW = 431.18 kW).
        static constexpr double AmgHomologationPowerKw = 423.0;         // kW, AMG GT3 Evo factory homologation spec [Real]
        static constexpr double AmgHomologationTorqueNm = 635.0;        // N*m, AMG GT3 Evo factory homologation torque [Real]
        static constexpr double AmgDisplayWheelbaseM = 2.625;           // m, AMG GT3 Evo normalized wheelbase [Real]
        static constexpr double AmgDisplayZeroTo100S = 3.18;            // s, UI spec 0-100 km/h [Estimated]
        static constexpr double AmgDisplayTopSpeedKph = 290.0;          // km/h, UI spec FIA GT3 top speed [Estimated]
        Amg.DisplayPeakPowerKw = AmgHomologationPowerKw;
        Amg.DisplayTorqueNm = AmgHomologationTorqueNm;
        Amg.DisplayMassKg = AmgBoPMassKg;
        Amg.DisplayWheelbaseM = AmgDisplayWheelbaseM;
        Amg.DisplayZeroTo100S = AmgDisplayZeroTo100S;
        Amg.DisplayTopSpeedKph = AmgDisplayTopSpeedKph;

        Amg.Aliases = {
            TEXT("AMG"), TEXT("AMG_GT3"), TEXT("AMG_GT3_EVO"), TEXT("MERCEDES"),
            TEXT("MERCEDES_AMG"), TEXT("MERCEDES_AMG_GT3"), TEXT("MERCEDES_AMG_GT3_EVO"),
            TEXT("MERC"), TEXT("REDBULL_AMG")
        };
        Amg.Paints = {
            // Wave B Option 2 + Item 630 PBR Contract: Hero satin-matte Red Bull #3 + 5 clean UV0 PaintMask AMG finishes.
            MakePaint(TEXT("red-bull-3"),       TEXT("Red Bull #3"),            TEXT("Red Bull #3"),                                     ELiveryKind::RaceLivery,       FLinearColor(0.03f, 0.14f, 0.56f),   FLinearColor(0.86f, 0.08f, 0.14f),   0.28f, 0.24f, ETourPaintFinishClass::SatinMagno,     0.10f, false, true,  5),
            MakePaint(TEXT("green-hell-magno"), TEXT("Green Hell Magno"),       TEXT("\u7EFF\u5730\u72F1\u54D1\u5149\u7EFF"),            ELiveryKind::FactoryPaint,     FLinearColor(0.018f, 0.38f, 0.095f), FLinearColor(0.02f, 0.02f, 0.025f),  0.54f, 0.36f, ETourPaintFinishClass::SatinMagno,     0.35f, false, false, 4),
            MakePaint(TEXT("selenite-magno"),   TEXT("Selenite Grey Magno"),    TEXT("\u7852\u94F6\u54D1\u5149\u7070"),                  ELiveryKind::MinimalistStripe, FLinearColor(0.24f, 0.26f, 0.29f),   FLinearColor(0.94f, 0.58f, 0.012f),  0.74f, 0.36f, ETourPaintFinishClass::SatinMagno,     0.32f, true,  false, 0),
            MakePaint(TEXT("solarbeam-yellow"), TEXT("Solarbeam Yellow"),       TEXT("\u6674\u5149\u9EC4"),                              ELiveryKind::FactoryPaint,     FLinearColor(0.96f, 0.52f, 0.008f),  FLinearColor(0.02f, 0.02f, 0.025f),  0.38f, 0.16f, ETourPaintFinishClass::GlossClearCoat, 0.62f, false, false, 3),
            MakePaint(TEXT("polar-white-amg"),  TEXT("Polar White Motorsport"), TEXT("\u6781\u5730\u767D \u00B7 AMG \u6761\u7EB9"),      ELiveryKind::MinimalistStripe, FLinearColor(0.85f, 0.86f, 0.84f),   FLinearColor(0.028f, 0.030f, 0.035f), 0.16f, 0.17f, ETourPaintFinishClass::GlossClearCoat, 0.24f, true,  false, 0),
            MakePaint(TEXT("obsidian-carbon"),  TEXT("Obsidian Black"),         TEXT("\u66DC\u77F3\u9ED1"),                              ELiveryKind::FactoryPaint,     FLinearColor(0.015f, 0.017f, 0.022f), FLinearColor(0.02f, 0.02f, 0.025f), 0.62f, 0.14f, ETourPaintFinishClass::GlossClearCoat, 0.45f, false, false, 0),
        };
        Amg.PreferredAiPaintOrder = {
            TEXT("solarbeam-yellow"), TEXT("green-hell-magno"), TEXT("red-bull-3"),
            TEXT("polar-white-amg"), TEXT("selenite-magno"), TEXT("obsidian-carbon")
        };

        // Wave 1A dedicated /Game/Vehicle/MercedesAmgGT3Evo/ visual & UE-verified geometry contract
        // unified with Wave 1B differentiated 51/49 front-mid V8 physics & 16-vert chamfered hull.
        Amg.bUsesSplitStaticPackage = true;
        Amg.bHasCombustionExhaust = true;
        Amg.bUsesTemporaryFallbackAssets = false;
        Amg.AssetRoot = TEXT("/Game/Vehicle/MercedesAmgGT3Evo");
        Amg.AssetPrefix = TEXT("MercedesAmgGT3Evo");
        Amg.BrakeLightIdleEmissive = MercedesAmgBrakeLightIdleEmissive;
        Amg.BrakeLightPeakEmissive = MercedesAmgBrakeLightPeakEmissive;
        Amg.StaticShellLiftM = 0.0;
        Amg.CameraScale = AmgCameraScale;
        Amg.BodyCentreCm = AmgBodyCentreCm;
        Amg.RearSightlineLiftCm = AmgRearSightlineLiftCm;
        Amg.FrontNoseAheadCm = TourCollisionModel::MercedesAmgHullFrontNoseXCm;
        Amg.HeadlightLocalOffsetCm = FVector(196.0, 70.0, 15.0); // ~65 cm off ground at AMG GT3 Evo headlamp center
        Amg.CollisionExtentCm = MercedesAmgGT3EvoCollisionExtentCm;
        Amg.CollisionCenterOffsetCm = MercedesAmgGT3EvoCollisionCenterOffsetCm;
        SetLayout(Amg, MercedesAmgGt3EvoLayout);
        Amg.ChamferedHullSpec.FrontNoseXCm = TourCollisionModel::MercedesAmgHullFrontNoseXCm;
        Amg.ChamferedHullSpec.FrontShoulderXCm = MercedesAmgGt3EvoLayout.Front + TourCollisionModel::HullWheelbaseShoulderMarginCm;
        Amg.ChamferedHullSpec.RearShoulderXCm = -(MercedesAmgGt3EvoLayout.Rear + TourCollisionModel::HullWheelbaseShoulderMarginCm);
        Amg.ChamferedHullSpec.RearTailXCm = TourCollisionModel::MercedesAmgHullRearTailXCm;
        Amg.ChamferedHullSpec.MidHalfWidthCm = TourCollisionModel::MercedesAmgHullMidHalfWidthCm;
        Amg.ChamferedHullSpec.FrontNoseTaperCm = TourCollisionModel::MercedesAmgHullFrontNoseTaperCm;
        Amg.ChamferedHullSpec.RearTailTaperCm = TourCollisionModel::MercedesAmgHullRearTailTaperCm;
        // Visuals 3.2A: Mercedes-AMG GT3 Evo physical contact footprint (body [-237, +226], 51/49 front-mid V8).
        Amg.ContactFootprint = { 14.0f, 188.0f, 88.5f, 24.0f, 128.625f, -133.875f, 82.00f, 31.0f, 16.5f, 10.0f, 1.0f, 0.22f };
        // Visuals 3.2B: Verified SM_MercedesAmgGT3Evo_Shell windscreen plane (bot=47.0,31.2 top=-9.6,66.3 slope=66.6 cm)
        Amg.WiperSpec = { true, FVector(47.7, 0.0, 32.5), FVector(0.478, 0.0, 0.878), FVector(-0.878, 0.0, 0.478), 8.0f, 54.0f, 12.0f, 56.0f, -56.0f, -56.0f, 56.0f };
        Amg.StaticFrontCamberDeg = TourVehicle::MercedesAmgSusp::StaticFrontCamberDeg;
        Amg.StaticRearCamberDeg = TourVehicle::MercedesAmgSusp::StaticRearCamberDeg;
        Amg.VisualArchBumpMaxFrontM = AmgVisualArchBumpMaxFrontM;
        Amg.VisualArchBumpMaxRearM = AmgVisualArchBumpMaxRearM;
        Amg.bRenderDynamicCamber = true;
        Amg.SteerMaxLockDeg = AmgSteerMaxLockDeg;
        Amg.SteeringRatio = AmgSteeringRatio;
        Amg.EstMaxLatG = AmgEstMaxLatG;

        Amg.MassKg = AmgBoPMassKg;
        Amg.CgHeightM = AmgCgHeightM;
        Amg.IdleRpm = AmgIdleRpm;
        Amg.RedlineRpm = TourUltra::MercedesAmgRedlineRpm;
        Amg.UpshiftRpm = AmgUpshiftRpm;
        Amg.DownshiftRpm = AmgDownshiftRpm;
        Amg.PeakTorqueNm = TourUltra::MercedesAmgBoPPeakTorqueNm;
        Amg.TorquePeakRpm = TourUltra::MercedesAmgBoPPeakTorqueRpm;
        Amg.PeakPowerW = AmgPeakPowerW;
        Amg.PowerPeakRpm = TourUltra::MercedesAmgBoPPeakPowerRpm;
        for (int32 G = 0; G < 6; ++G) Amg.GearRatios[G] = AmgGearRatios[G];
        Amg.FinalDrive = AmgFinalDrive;
        Amg.ReverseRatio = AmgReverseRatio;
        Amg.DrivetrainEfficiency = AmgDrivetrainEff;
        Amg.EngineInertiaKgM2 = AmgEngineInertiaKgM2;
        Amg.ClutchMaxTorqueNm = AmgClutchMaxTorqueNm;
        Amg.LsdPreloadNm = AmgDiff.PreloadNm;
        Amg.LsdPowerLock = AmgDiff.PowerLock;
        Amg.LsdCoastLock = AmgDiff.CoastLock;
        Amg.bTurbocharged = false;
        Amg.BaseCdA = TourAero::MercedesAmgAero::CdA;
        Amg.BaseClA = TourAero::MercedesAmgAero::DownArea;
        Amg.FrontAeroBalance = TourAero::MercedesAmgAero::FrontBalance;
        Amg.LengthM = AmgLengthM; Amg.WidthM = AmgWidthM; Amg.HeightM = AmgHeightM;
        Amg.EngineTorqueCurve = TourUltra::FEngineTorqueCurve::ForVehicle(ETourVehicleId::MercedesAmgGt3Evo);
        Amg.ShiftTuning = TourUltra::FShiftTuning::ForVehicle(ETourVehicleId::MercedesAmgGt3Evo);
        Amg.Powertrain = TourUltra::FPowertrainCalibration::ForVehicle(ETourVehicleId::MercedesAmgGt3Evo);
        Amg.ShiftTimeS = Amg.ShiftTuning.ShiftCutDurationS;
        return Amg;
    }

    static FVehicleEntry MakeBmwM4Gt3Entry()
    {
        FVehicleEntry Bmw;
        Bmw.Id = TEXT("BmwM4GT3");
        Bmw.MenuId = TEXT("bmw-m4-gt3");
        Bmw.Model = ETourVehicleId::BmwM4Gt3;
        Bmw.VehicleId = ETourVehicleId::BmwM4Gt3;
        Bmw.VehicleClass = ETourVehicleClass::Gt3;
        Bmw.DrivetrainLayout = ETourDrivetrainLayout::FrontTurboI6;
        Bmw.AudioProfile = ETourAudioProfileId::Gt3TurboI6BmwM4;
        Bmw.Kind = TourUltra::EVehicleKind::GT3RWD;

        Bmw.Brand = TEXT("BMW");
        Bmw.BannerTag = TEXT("GT3");
        Bmw.HeroTitle = TEXT("M4 GT3");
        Bmw.DisplayName = TEXT("BMW M4 GT3");
        Bmw.ShortName = TEXT("M4 GT3");
        Bmw.HudShortTag = TEXT("M4");
        Bmw.HudModelLabel = TEXT("BMW M4 GT3");
        Bmw.HudAccentColor = FLinearColor::FromSRGBColor(FColor(0x38, 0xBD, 0xF8)); // #38BDF8 BMW M-Motorsport ice cyan
        Bmw.Category = TEXT("GT3");
        Bmw.Drivetrain = TEXT("RWD");
        Bmw.DrivetrainLabel = TEXT("3.0L TT Inline-6 RWD (6-spd)");
        Bmw.EngineLayout = TEXT("Front 50/50");
        Bmw.Aspiration = TEXT("Twin-Turbocharged");
        Bmw.PhysicsLabel = TEXT("FIA GT3 Long-WB TT I6  /  no regen");
        Bmw.DriveLog = TEXT("GT3TurboI6BmwRWD");
        Bmw.Finish = TEXT("Team WRT #46 Rossi");
        Bmw.CreditLine = TEXT("BMW M4 GT3 (Team WRT #46)  /  toddeppe  /  CC BY 4.0");
        Bmw.SourceUrl = TEXT("sketchfab.com/3d-models/bmw-m4-gt3-cbf6fd3ea47f41b3aad3f385ee0ee853");
        Bmw.Adaptation = TEXT("Team WRT #46 Rossi livery, un-subdivided 494k hero mesh, 2.917 m 50/50 normalization, 3-ch ACES taillights & multi-LODs");

        // Authentic real-world FIA GT3 BoP SI specs (BMW M4 GT3, 3.0L TT P58 I6, 50/50, 2,917 mm long WB).
        static constexpr double BmwBoPMassKg = 1325.0;                  // kg, FIA GT3 BoP mass [Real/Tuned]
        static constexpr double BmwCgHeightM = TourVehicle::BmwM4Susp::CgHeightM; // m, 0.45 m front I6 CG [Real/Estimated]
        static constexpr double BmwIdleRpm = 1350.0;                    // RPM, P58 3.0L TT I6 idle speed [Real]
        static constexpr double BmwUpshiftRpm = 7050.0;                 // RPM, optimal P58 TT I6 upshift point [Real/Tuned]
        static constexpr double BmwDownshiftRpm = 4000.0;               // RPM, nominal downshift point [Tuned]
        static constexpr double BmwPeakPowerW = 425060.0;               // W, FIA GT3 BoP peak power (425.06 kW @ 6,600 RPM) [Real/Tuned]
        static constexpr double BmwGearRatios[6] = {2.86, 1.97, 1.49, 1.21, 1.01, 0.85}; // dimensionless, close-ratio 6-spd Xtrac sequential (1.45x 1->2 drop matching Huracan/992) [Real/Tuned]
        static constexpr double BmwFinalDrive = 3.72;                   // dimensionless, rear axle final drive [Real/Tuned]
        static constexpr double BmwReverseRatio = 2.90;                 // dimensionless, reverse gear ratio [Estimated]
        static constexpr double BmwDrivetrainEff = 0.92;                // dimensionless, sequential transaxle efficiency [Estimated]
        static constexpr double BmwEngineInertiaKgM2 = 0.21;            // kg*m^2, 3.0L inline-6 reciprocating inertia [Real/Estimated]
        static constexpr double BmwClutchMaxTorqueNm = 1000.0;          // N*m, multi-plate race clutch for 650 Nm TT I6 [Real/Estimated]
        static constexpr const TourUltra::FGt3DiffProfile& BmwDiff = TourUltra::FGt3DiffTable::Find(ETourVehicleId::BmwM4Gt3);
        static constexpr double BmwLengthM = 5.040;                     // m, Wave 1A UE-verified SM_BmwM4GT3_Shell length [Real/Source]
        static constexpr double BmwWidthM = 2.080;                      // m, Wave 1A UE-verified SM_BmwM4GT3_Shell width [Real/Source]
        static constexpr double BmwHeightM = 1.455;                     // m, Wave 1A UE-verified SM_BmwM4GT3_Shell height [Real/Source]
        static constexpr double BmwBodyCentreCm = -14.95;               // cm, Wave 1A UE-verified shell CG-to-midpoint offset [Real/Source]
        static constexpr double BmwCameraScale = 0.90;                  // dimensionless, GT3 chase camera framing scale [Real/Source]
        static constexpr double BmwRearSightlineLiftCm = 15.0;          // cm, GT3 chase camera rear sightline lift [Real/Source]
        static constexpr double BmwVisualArchBumpMaxFrontM = 0.036;     // m, Wave 1A verified front wheel-arch compression clearance [Real/Source]
        static constexpr double BmwVisualArchBumpMaxRearM = 0.045;      // m, Wave 1A verified rear wheel-arch compression clearance [Real/Source]
        static constexpr double BmwSteerMaxLockDeg = 27.0;              // deg, slightly greater steering lock for 2,917 mm long WB hairpins [Real/Tuned]
        static constexpr double BmwSteeringRatio = 12.0;                // rad/rad [Real], BMW M4 GT3 long-wheelbase FIA GT3 rack ratio
        static constexpr double BmwEstMaxLatG = 2.05;                   // g, estimated peak aero-assisted lateral acceleration [Estimated]

        static constexpr double BmwDisplayPowerKw = BmwPeakPowerW * 0.001; // kW, synced directly to BmwPeakPowerW (425.06 kW) [Real/Tuned]
        static constexpr double BmwDisplayWheelbaseM = 2.917;           // m, BMW M4 GT3 long wheelbase [Real]
        static constexpr double BmwDisplayZeroTo100S = 3.15;            // s, UI spec 0-100 km/h [Estimated]
        static constexpr double BmwDisplayTopSpeedKph = 291.0;          // km/h, UI spec FIA GT3 top speed [Estimated]
        Bmw.DisplayPeakPowerKw = BmwDisplayPowerKw;
        Bmw.DisplayTorqueNm = TourUltra::BmwM4BoPPeakTorqueNm;
        Bmw.DisplayMassKg = BmwBoPMassKg;
        Bmw.DisplayWheelbaseM = BmwDisplayWheelbaseM;
        Bmw.DisplayZeroTo100S = BmwDisplayZeroTo100S;
        Bmw.DisplayTopSpeedKph = BmwDisplayTopSpeedKph;

        Bmw.Aliases = {
            TEXT("BMW"), TEXT("M4"), TEXT("M4_GT3"), TEXT("BMW_M4"),
            TEXT("BMW_M4_GT3"), TEXT("WRT"), TEXT("ROSSI"), TEXT("G82_GT3")
        };
        Bmw.Paints = {
            // Wave B Option 2 + Item 630 PBR Contract: Hero satin-matte Team WRT #46 Rossi + 4 clean UV0 PaintMask BMW M finishes.
            MakePaint(TEXT("wrt-46-rossi"),      TEXT("Team WRT #46 Rossi"),  TEXT("Team WRT #46 Rossi"),                            ELiveryKind::RaceLivery,       FLinearColor(0.05f, 0.055f, 0.065f), FLinearColor(0.92f, 0.94f, 0.06f),   0.24f, 0.26f, ETourPaintFinishClass::SatinMagno,     0.10f, false, true,  0),
            MakePaint(TEXT("isle-of-man-green"), TEXT("Isle of Man Green"),   TEXT("\u66FC\u5C9B\u7EFF"),                            ELiveryKind::FactoryPaint,     FLinearColor(0.006f, 0.24f, 0.115f), FLinearColor(0.02f, 0.02f, 0.025f),  0.64f, 0.17f, ETourPaintFinishClass::GlossClearCoat, 0.62f, false, false, 4),
            MakePaint(TEXT("san-marino-blue"),   TEXT("San Marino Blue"),     TEXT("\u5723\u9A6C\u529B\u8BFA\u84DD"),                ELiveryKind::FactoryPaint,     FLinearColor(0.012f, 0.12f, 0.58f),  FLinearColor(0.02f, 0.02f, 0.025f),  0.62f, 0.17f, ETourPaintFinishClass::GlossClearCoat, 0.60f, false, false, 5),
            MakePaint(TEXT("toronto-red"),       TEXT("Toronto Red"),         TEXT("\u591A\u4F26\u591A\u7EA2"),                      ELiveryKind::FactoryPaint,     FLinearColor(0.66f, 0.022f, 0.012f), FLinearColor(0.02f, 0.02f, 0.025f),  0.34f, 0.16f, ETourPaintFinishClass::GlossClearCoat, 0.48f, false, false, 1),
            MakePaint(TEXT("frozen-brooklyn"),   TEXT("Brooklyn Grey Satin"), TEXT("\u5E03\u9C81\u514B\u6797\u54D1\u5149\u7070"),    ELiveryKind::MinimalistStripe, FLinearColor(0.36f, 0.39f, 0.43f),   FLinearColor(0.020f, 0.022f, 0.026f), 0.40f, 0.35f, ETourPaintFinishClass::SatinMagno,     0.25f, true,  false, 0),
        };
        Bmw.PreferredAiPaintOrder = {
            TEXT("isle-of-man-green"), TEXT("san-marino-blue"), TEXT("toronto-red"),
            TEXT("wrt-46-rossi"), TEXT("frozen-brooklyn")
        };

        // Wave 1A dedicated /Game/Vehicle/BmwM4GT3/ visual & UE-verified geometry contract
        // unified with Wave 1B differentiated 50/50 long-WB twin-turbo I6 physics & 16-vert chamfered hull.
        Bmw.bUsesSplitStaticPackage = true;
        Bmw.bHasCombustionExhaust = true;
        Bmw.bUsesTemporaryFallbackAssets = false;
        Bmw.AssetRoot = TEXT("/Game/Vehicle/BmwM4GT3");
        Bmw.AssetPrefix = TEXT("BmwM4GT3");
        Bmw.BrakeLightIdleEmissive = BmwM4BrakeLightIdleEmissive;
        Bmw.BrakeLightPeakEmissive = BmwM4BrakeLightPeakEmissive;
        Bmw.StaticShellLiftM = 0.0;
        Bmw.CameraScale = BmwCameraScale;
        Bmw.BodyCentreCm = BmwBodyCentreCm;
        Bmw.RearSightlineLiftCm = BmwRearSightlineLiftCm;
        Bmw.FrontNoseAheadCm = TourCollisionModel::BmwM4HullFrontNoseXCm;
        Bmw.HeadlightLocalOffsetCm = FVector(210.0, 70.0, 20.0); // ~70 cm off ground at BMW M4 GT3 laser headlamp center
        Bmw.CollisionExtentCm = BmwM4GT3CollisionExtentCm;
        Bmw.CollisionCenterOffsetCm = BmwM4GT3CollisionCenterOffsetCm;
        SetLayout(Bmw, BmwM4Gt3Layout);
        Bmw.ChamferedHullSpec.FrontNoseXCm = TourCollisionModel::BmwM4HullFrontNoseXCm;
        Bmw.ChamferedHullSpec.FrontShoulderXCm = BmwM4Gt3Layout.Front + TourCollisionModel::HullWheelbaseShoulderMarginCm;
        Bmw.ChamferedHullSpec.RearShoulderXCm = -(BmwM4Gt3Layout.Rear + TourCollisionModel::HullWheelbaseShoulderMarginCm);
        Bmw.ChamferedHullSpec.RearTailXCm = TourCollisionModel::BmwM4HullRearTailXCm;
        Bmw.ChamferedHullSpec.MidHalfWidthCm = TourCollisionModel::BmwM4HullMidHalfWidthCm;
        Bmw.ChamferedHullSpec.FrontNoseTaperCm = TourCollisionModel::BmwM4HullFrontNoseTaperCm;
        Bmw.ChamferedHullSpec.RearTailTaperCm = TourCollisionModel::BmwM4HullRearTailTaperCm;
        // Visuals 3.2A: BMW M4 GT3 physical contact footprint (body [-254, +237], 50/50 long 2.917 m wheelbase).
        Bmw.ContactFootprint = { 11.0f, 201.0f, 88.5f, 24.0f, 145.85f, -145.85f, 81.50f, 31.5f, 16.5f, 10.0f, 1.0f, 0.22f };
        // Visuals 3.2B: Verified SM_BmwM4GT3_Shell windscreen plane (bot=95.9,39.3 top=16.5,79.7 slope=89.0 cm)
        Bmw.WiperSpec = { true, FVector(96.5, 0.0, 40.6), FVector(0.443, 0.0, 0.897), FVector(-0.897, 0.0, 0.443), 10.0f, 68.0f, 14.0f, 70.0f, -56.0f, -56.0f, 56.0f };
        Bmw.StaticFrontCamberDeg = TourVehicle::BmwM4Susp::StaticFrontCamberDeg;
        Bmw.StaticRearCamberDeg = TourVehicle::BmwM4Susp::StaticRearCamberDeg;
        Bmw.VisualArchBumpMaxFrontM = BmwVisualArchBumpMaxFrontM;
        Bmw.VisualArchBumpMaxRearM = BmwVisualArchBumpMaxRearM;
        Bmw.bRenderDynamicCamber = true;
        Bmw.SteerMaxLockDeg = BmwSteerMaxLockDeg;
        Bmw.SteeringRatio = BmwSteeringRatio;
        Bmw.EstMaxLatG = BmwEstMaxLatG;

        Bmw.MassKg = BmwBoPMassKg;
        Bmw.CgHeightM = BmwCgHeightM;
        Bmw.IdleRpm = BmwIdleRpm;
        Bmw.RedlineRpm = TourUltra::BmwM4RedlineRpm;
        Bmw.UpshiftRpm = BmwUpshiftRpm;
        Bmw.DownshiftRpm = BmwDownshiftRpm;
        Bmw.PeakTorqueNm = TourUltra::BmwM4BoPPeakTorqueNm;
        Bmw.TorquePeakRpm = TourUltra::BmwM4BoPPeakTorqueRpm;
        Bmw.PeakPowerW = BmwPeakPowerW;
        Bmw.PowerPeakRpm = TourUltra::BmwM4BoPPeakPowerRpm;
        for (int32 G = 0; G < 6; ++G) Bmw.GearRatios[G] = BmwGearRatios[G];
        Bmw.FinalDrive = BmwFinalDrive;
        Bmw.ReverseRatio = BmwReverseRatio;
        Bmw.DrivetrainEfficiency = BmwDrivetrainEff;
        Bmw.EngineInertiaKgM2 = BmwEngineInertiaKgM2;
        Bmw.ClutchMaxTorqueNm = BmwClutchMaxTorqueNm;
        Bmw.LsdPreloadNm = BmwDiff.PreloadNm;
        Bmw.LsdPowerLock = BmwDiff.PowerLock;
        Bmw.LsdCoastLock = BmwDiff.CoastLock;
        Bmw.bTurbocharged = true;
        Bmw.TurboMaxBoostBar = TourUltra::BmwM4TurboMaxBoostBar;
        Bmw.TurboSpoolStartRpm = TourUltra::BmwM4TurboSpoolStartRpm;
        Bmw.TurboSpoolFullRpm = TourUltra::BmwM4TurboSpoolFullRpm;
        Bmw.TurboSpoolTauS = TourUltra::BmwM4TurboSpoolTauS;
        Bmw.TurboDumpTauS = TourUltra::BmwM4TurboDumpTauS;
        Bmw.TurboOffBoostTorqueFrac = TourUltra::BmwM4TurboOffBoostTorqueFrac;
        Bmw.BaseCdA = TourAero::BmwM4Aero::CdA;
        Bmw.BaseClA = TourAero::BmwM4Aero::DownArea;
        Bmw.FrontAeroBalance = TourAero::BmwM4Aero::FrontBalance;
        Bmw.LengthM = BmwLengthM; Bmw.WidthM = BmwWidthM; Bmw.HeightM = BmwHeightM;
        Bmw.EngineTorqueCurve = TourUltra::FEngineTorqueCurve::ForVehicle(ETourVehicleId::BmwM4Gt3);
        Bmw.ShiftTuning = TourUltra::FShiftTuning::ForVehicle(ETourVehicleId::BmwM4Gt3);
        Bmw.Powertrain = TourUltra::FPowertrainCalibration::ForVehicle(ETourVehicleId::BmwM4Gt3);
        Bmw.ShiftTimeS = Bmw.ShiftTuning.ShiftCutDurationS;
        return Bmw;
    }

    static FVehicleEntry MakeMcLaren720SGt3Entry()
    {
        FVehicleEntry Mac;
        Mac.Id = TEXT("McLaren720SGT3");
        Mac.MenuId = TEXT("mclaren-720s-gt3");
        Mac.Model = ETourVehicleId::McLaren720SGt3;
        Mac.VehicleId = ETourVehicleId::McLaren720SGt3;
        Mac.VehicleClass = ETourVehicleClass::Gt3;
        Mac.DrivetrainLayout = ETourDrivetrainLayout::MidTurboV8;
        Mac.AudioProfile = ETourAudioProfileId::Gt3TurboV8McLaren720S;
        Mac.Kind = TourUltra::EVehicleKind::GT3RWD;

        Mac.Brand = TEXT("McLAREN");
        Mac.BannerTag = TEXT("GT3");
        Mac.HeroTitle = TEXT("720S GT3");
        Mac.DisplayName = TEXT("McLaren 720S GT3");
        Mac.ShortName = TEXT("720S GT3");
        Mac.HudShortTag = TEXT("720");
        Mac.HudModelLabel = TEXT("720S GT3");
        Mac.HudAccentColor = FLinearColor::FromSRGBColor(FColor(0xF9, 0x73, 0x16)); // #F97316 McLaren papaya orange
        Mac.Category = TEXT("GT3");
        Mac.Drivetrain = TEXT("RWD");
        Mac.DrivetrainLabel = TEXT("4.0L Flat-Plane TT V8 RWD (6-spd)");
        Mac.EngineLayout = TEXT("Mid 42/58");
        Mac.Aspiration = TEXT("Twin-Turbocharged");
        Mac.PhysicsLabel = TEXT("FIA GT3 Mid TT V8  /  no regen");
        Mac.DriveLog = TEXT("GT3TurboV8McLarenRWD");
        Mac.Finish = TEXT("Inception #70 Papaya");
        Mac.CreditLine = TEXT("McLaren 720S GT3 (Inception #70)  /  toddeppe (base: MattDoesBlender)  /  CC BY 4.0");
        Mac.SourceUrl = TEXT("sketchfab.com/3d-models/mclaren-720s-gt3-inception-3291b17466264d06bbb7f21881254116");
        Mac.Adaptation = TEXT("Inception Racing #70 Papaya livery, 2.670 m 42/58 normalization, 3-ch ACES taillights & multi-LODs");

        // Authentic real-world FIA GT3 BoP SI specs (McLaren 720S GT3, 4.0L flat-plane TT M840T V8, 42/58 mid-engine).
        static constexpr double MacBoPMassKg = 1290.0;                  // kg, FIA GT3 BoP lightest carbon MonoCage II mass [Real/Tuned]
        static constexpr double MacCgHeightM = TourVehicle::McLaren720SSusp::CgHeightM; // m, 0.40 m lowest carbon-tub CG [Real/Estimated]
        static constexpr double MacIdleRpm = 1400.0;                    // RPM, M840T flat-plane TT V8 idle speed [Real]
        static constexpr double MacUpshiftRpm = 7750.0;                 // RPM, optimal flat-plane TT V8 upshift point [Real/Tuned]
        static constexpr double MacDownshiftRpm = 4300.0;               // RPM, nominal downshift point [Tuned]
        static constexpr double MacPeakPowerW = 394710.0;               // W, FIA GT3 BoP boost-capped peak power (394.71 kW @ 7,200 RPM) [Real/Tuned]
        static constexpr double MacGearRatios[6] = {3.08, 2.00, 1.52, 1.23, 1.02, 0.86}; // dimensionless, 6-spd Xtrac sequential with crisp 1st launch [Real/Tuned]
        static constexpr double MacFinalDrive = 4.08;                   // dimensionless, rear axle final drive [Real/Tuned]
        static constexpr double MacReverseRatio = 2.95;                 // dimensionless, reverse gear ratio [Estimated]
        static constexpr double MacDrivetrainEff = 0.92;                // dimensionless, sequential transaxle efficiency [Estimated]
        static constexpr double MacEngineInertiaKgM2 = 0.19;            // kg*m^2, light flat-plane crank reciprocating inertia [Real/Estimated]
        static constexpr double MacClutchMaxTorqueNm = 980.0;           // N*m, multi-plate carbon race clutch [Real/Estimated]
        static constexpr const TourUltra::FGt3DiffProfile& MacDiff = TourUltra::FGt3DiffTable::Find(ETourVehicleId::McLaren720SGt3);
        static constexpr double MacLengthM = 4.713;                     // m, Wave 1A UE-verified SM_McLaren720SGT3_Shell length [Real/Source]
        static constexpr double MacWidthM = 2.095;                      // m, Wave 1A UE-verified SM_McLaren720SGT3_Shell width [Real/Source]
        static constexpr double MacHeightM = 1.176;                     // m, Wave 1A UE-verified SM_McLaren720SGT3_Shell height [Real/Source]
        static constexpr double MacBodyCentreCm = 33.52;                // cm, Wave 1A UE-verified shell CG-to-midpoint offset [Real/Source]
        static constexpr double MacCameraScale = 0.90;                  // dimensionless, GT3 chase camera framing scale [Real/Source]
        static constexpr double MacRearSightlineLiftCm = 15.0;          // cm, GT3 chase camera rear sightline lift [Real/Source]
        static constexpr double MacVisualArchBumpMaxFrontM = 0.020;     // m, Wave 1A verified front wheel-arch compression clearance [Real/Source]
        static constexpr double MacVisualArchBumpMaxRearM = 0.042;      // m, Wave 1A verified rear wheel-arch compression clearance [Real/Source]
        static constexpr double MacSteerMaxLockDeg = 26.0;              // deg, FIA GT3 front rack lock [Real]
        static constexpr double MacSteeringRatio = 11.2;                // rad/rad [Real], McLaren 720S GT3 mid-engine quickest FIA GT3 rack ratio
        static constexpr double MacEstMaxLatG = 2.08;                   // g, highest-L/D aero lateral acceleration estimate [Estimated]

        // Factory FIA GT3 homologation showcase specs (locked by TourMenuTests;
        // physical Silverstone BoP boost-capped output is MacPeakPowerW = 394.71 kW / 584 Nm).
        static constexpr double MacHomologationPowerKw = 419.0;         // kW, 720S GT3 factory homologation spec [Real]
        static constexpr double MacHomologationTorqueNm = 640.0;        // N*m, 720S GT3 factory homologation torque [Real]
        static constexpr double MacDisplayWheelbaseM = 2.670;           // m, 720S GT3 normalized wheelbase [Real]
        static constexpr double MacDisplayZeroTo100S = 3.10;            // s, UI spec 0-100 km/h [Estimated]
        static constexpr double MacDisplayTopSpeedKph = 293.0;          // km/h, UI spec FIA GT3 top speed [Estimated]
        Mac.DisplayPeakPowerKw = MacHomologationPowerKw;
        Mac.DisplayTorqueNm = MacHomologationTorqueNm;
        Mac.DisplayMassKg = MacBoPMassKg;
        Mac.DisplayWheelbaseM = MacDisplayWheelbaseM;
        Mac.DisplayZeroTo100S = MacDisplayZeroTo100S;
        Mac.DisplayTopSpeedKph = MacDisplayTopSpeedKph;

        Mac.Aliases = {
            TEXT("MCLAREN"), TEXT("720S"), TEXT("720S_GT3"), TEXT("MCLAREN_720S"),
            TEXT("MCLAREN_720S_GT3"), TEXT("INCEPTION"), TEXT("PAPAYA")
        };
        static const TCHAR* McLarenCleanGlassPath =
            TEXT("/Game/Vehicle/McLaren720SGT3/T_McLaren720SGT3_GLASS_CleanBaseColor.T_McLaren720SGT3_GLASS_CleanBaseColor");
        Mac.Paints = {
            // Wave B Option 2 + Item 630 PBR Contract: Hero Inception Racing #70 + 4 clean UV0 PaintMask McLaren finishes.
            MakePaint(TEXT("inception-70"),     TEXT("Inception Racing #70"),        TEXT("Inception Racing #70"),                                      ELiveryKind::RaceLivery,       FLinearColor(0.82f, 0.06f, 0.03f),   FLinearColor(0.03f, 0.03f, 0.04f),   0.26f, 0.18f, ETourPaintFinishClass::RaceVinylGloss, 0.25f, false, true,  1, nullptr, nullptr),
            MakePaint(TEXT("papaya-spark"),     TEXT("Papaya Spark"),                TEXT("\u6728\u74DC\u6A59"),                                        ELiveryKind::FactoryPaint,     FLinearColor(0.98f, 0.25f, 0.008f),  FLinearColor(0.02f, 0.02f, 0.025f),  0.44f, 0.16f, ETourPaintFinishClass::GlossClearCoat, 0.62f, false, false, 2, nullptr, McLarenCleanGlassPath),
            MakePaint(TEXT("supernova-silver"), TEXT("Supernova Silver"),            TEXT("\u8D85\u65B0\u661F\u94F6"),                                  ELiveryKind::FactoryPaint,     FLinearColor(0.50f, 0.52f, 0.56f),   FLinearColor(0.02f, 0.02f, 0.025f),  0.86f, 0.17f, ETourPaintFinishClass::GlossClearCoat, 0.65f, false, false, 0, nullptr, McLarenCleanGlassPath),
            MakePaint(TEXT("burton-blue"),      TEXT("Burton Blue"),                 TEXT("\u4F2F\u987F\u84DD"),                                        ELiveryKind::FactoryPaint,     FLinearColor(0.010f, 0.20f, 0.68f),  FLinearColor(0.02f, 0.02f, 0.025f),  0.58f, 0.17f, ETourPaintFinishClass::GlossClearCoat, 0.58f, false, false, 5, nullptr, McLarenCleanGlassPath),
            MakePaint(TEXT("onyx-papaya"),      TEXT("Onyx Stealth (Papaya Trim)"),  TEXT("\u739B\u7459\u9ED1 \u00B7 \u6728\u74DC\u6A59\u9970\u6761"),  ELiveryKind::MinimalistStripe, FLinearColor(0.016f, 0.018f, 0.024f), FLinearColor(0.98f, 0.25f, 0.008f), 0.58f, 0.15f, ETourPaintFinishClass::GlossClearCoat, 0.42f, true,  false, 0, nullptr, McLarenCleanGlassPath),
        };
        Mac.PreferredAiPaintOrder = {
            TEXT("papaya-spark"), TEXT("burton-blue"), TEXT("supernova-silver"),
            TEXT("inception-70"), TEXT("onyx-papaya")
        };

        // Wave 1A dedicated /Game/Vehicle/McLaren720SGT3/ visual & UE-verified geometry contract
        // unified with Wave 1B differentiated 42/58 mid-engine flat-plane TT V8 physics & 16-vert chamfered hull.
        Mac.bUsesSplitStaticPackage = true;
        Mac.bHasCombustionExhaust = true;
        Mac.bUsesTemporaryFallbackAssets = false;
        Mac.AssetRoot = TEXT("/Game/Vehicle/McLaren720SGT3");
        Mac.AssetPrefix = TEXT("McLaren720SGT3");
        Mac.BrakeLightIdleEmissive = McLaren720SBrakeLightIdleEmissive;
        Mac.BrakeLightPeakEmissive = McLaren720SBrakeLightPeakEmissive;
        Mac.StaticShellLiftM = 0.0;
        Mac.CameraScale = MacCameraScale;
        Mac.BodyCentreCm = MacBodyCentreCm;
        Mac.RearSightlineLiftCm = MacRearSightlineLiftCm;
        Mac.FrontNoseAheadCm = TourCollisionModel::McLaren720SHullFrontNoseXCm;
        Mac.HeadlightLocalOffsetCm = FVector(232.0, 71.0, 11.0); // ~58 cm off ground at 720S GT3 low eye-socket lenses
        Mac.CollisionExtentCm = McLaren720SGT3CollisionExtentCm;
        Mac.CollisionCenterOffsetCm = McLaren720SGT3CollisionCenterOffsetCm;
        SetLayout(Mac, McLaren720SGt3Layout);
        Mac.ChamferedHullSpec.FrontNoseXCm = TourCollisionModel::McLaren720SHullFrontNoseXCm;
        Mac.ChamferedHullSpec.FrontShoulderXCm = McLaren720SGt3Layout.Front + TourCollisionModel::HullWheelbaseShoulderMarginCm;
        Mac.ChamferedHullSpec.RearShoulderXCm = -(McLaren720SGt3Layout.Rear + TourCollisionModel::HullWheelbaseShoulderMarginCm);
        Mac.ChamferedHullSpec.RearTailXCm = TourCollisionModel::McLaren720SHullRearTailXCm;
        Mac.ChamferedHullSpec.MidHalfWidthCm = TourCollisionModel::McLaren720SHullMidHalfWidthCm;
        Mac.ChamferedHullSpec.FrontNoseTaperCm = TourCollisionModel::McLaren720SHullFrontNoseTaperCm;
        Mac.ChamferedHullSpec.RearTailTaperCm = TourCollisionModel::McLaren720SHullRearTailTaperCm;
        // Visuals 3.2A: McLaren 720S GT3 physical contact footprint (body [-190, +269], 42/58 wide 2.095 m track).
        Mac.ContactFootprint = { 49.0f, 191.0f, 90.0f, 24.0f, 154.86f, -112.14f, 82.50f, 31.0f, 16.5f, 10.0f, 1.0f, 0.22f };
        // Visuals 3.2B: Verified SM_McLaren720SGT3_Shell windscreen plane (bot=157.9,21.8 top=71.8,59.5 slope=94.1 cm)
        Mac.WiperSpec = { true, FVector(158.5, 0.0, 23.1), FVector(0.404, 0.0, 0.915), FVector(-0.915, 0.0, 0.404), 10.0f, 70.0f, 14.0f, 72.0f, -56.0f, -56.0f, 56.0f };
        Mac.StaticFrontCamberDeg = TourVehicle::McLaren720SSusp::StaticFrontCamberDeg;
        Mac.StaticRearCamberDeg = TourVehicle::McLaren720SSusp::StaticRearCamberDeg;
        Mac.VisualArchBumpMaxFrontM = MacVisualArchBumpMaxFrontM;
        Mac.VisualArchBumpMaxRearM = MacVisualArchBumpMaxRearM;
        Mac.bRenderDynamicCamber = true;
        Mac.SteerMaxLockDeg = MacSteerMaxLockDeg;
        Mac.SteeringRatio = MacSteeringRatio;
        Mac.EstMaxLatG = MacEstMaxLatG;

        Mac.MassKg = MacBoPMassKg;
        Mac.CgHeightM = MacCgHeightM;
        Mac.IdleRpm = MacIdleRpm;
        Mac.RedlineRpm = TourUltra::McLaren720SRedlineRpm;
        Mac.UpshiftRpm = MacUpshiftRpm;
        Mac.DownshiftRpm = MacDownshiftRpm;
        Mac.PeakTorqueNm = TourUltra::McLaren720SBoPPeakTorqueNm;
        Mac.TorquePeakRpm = TourUltra::McLaren720SBoPPeakTorqueRpm;
        Mac.PeakPowerW = MacPeakPowerW;
        Mac.PowerPeakRpm = TourUltra::McLaren720SBoPPeakPowerRpm;
        for (int32 G = 0; G < 6; ++G) Mac.GearRatios[G] = MacGearRatios[G];
        Mac.FinalDrive = MacFinalDrive;
        Mac.ReverseRatio = MacReverseRatio;
        Mac.DrivetrainEfficiency = MacDrivetrainEff;
        Mac.EngineInertiaKgM2 = MacEngineInertiaKgM2;
        Mac.ClutchMaxTorqueNm = MacClutchMaxTorqueNm;
        Mac.LsdPreloadNm = MacDiff.PreloadNm;
        Mac.LsdPowerLock = MacDiff.PowerLock;
        Mac.LsdCoastLock = MacDiff.CoastLock;
        Mac.bTurbocharged = true;
        Mac.TurboMaxBoostBar = TourUltra::McLaren720STurboMaxBoostBar;
        Mac.TurboSpoolStartRpm = TourUltra::McLaren720STurboSpoolStartRpm;
        Mac.TurboSpoolFullRpm = TourUltra::McLaren720STurboSpoolFullRpm;
        Mac.TurboSpoolTauS = TourUltra::McLaren720STurboSpoolTauS;
        Mac.TurboDumpTauS = TourUltra::McLaren720STurboDumpTauS;
        Mac.TurboOffBoostTorqueFrac = TourUltra::McLaren720STurboOffBoostTorqueFrac;
        Mac.BaseCdA = TourAero::McLaren720SAero::CdA;
        Mac.BaseClA = TourAero::McLaren720SAero::DownArea;
        Mac.FrontAeroBalance = TourAero::McLaren720SAero::FrontBalance;
        Mac.LengthM = MacLengthM; Mac.WidthM = MacWidthM; Mac.HeightM = MacHeightM;
        Mac.EngineTorqueCurve = TourUltra::FEngineTorqueCurve::ForVehicle(ETourVehicleId::McLaren720SGt3);
        Mac.ShiftTuning = TourUltra::FShiftTuning::ForVehicle(ETourVehicleId::McLaren720SGt3);
        Mac.Powertrain = TourUltra::FPowertrainCalibration::ForVehicle(ETourVehicleId::McLaren720SGt3);
        Mac.ShiftTimeS = Mac.ShiftTuning.ShiftCutDurationS;
        return Mac;
    }

    const TArray<FVehicleEntry>& All()
    {
        static const TArray<FVehicleEntry> Entries = []()
        {
            TArray<FVehicleEntry> List;
            List.Add(MakeSu7Entry());
            List.Add(MakeHuracanGt3Entry());
            List.Add(MakePorsche992Gt3REntry());
            List.Add(MakeMercedesAmgGt3EvoEntry());
            List.Add(MakeBmwM4Gt3Entry());
            List.Add(MakeMcLaren720SGt3Entry());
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
