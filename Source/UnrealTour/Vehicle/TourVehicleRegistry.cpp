#include "TourVehicleRegistry.h"
#include "TourCarBody.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"

namespace TourVehicleRegistry
{
    FString FVehicleEntry::AssetPath(const TCHAR* Prefix, const TCHAR* Part, int32 Corner) const
    {
        static const TCHAR* Corners[] = {TEXT("FL"), TEXT("FR"), TEXT("RL"), TEXT("RR")};
        check(Corner == INDEX_NONE || (Corner >= 0 && Corner < 4));
        const FString Name = FString::Printf(TEXT("%s_%s_%s%s"), Prefix, Id, Part,
            Corner == INDEX_NONE ? TEXT("") : Corners[Corner]);
        return FString::Printf(TEXT("%s/%s.%s"), AssetRoot, *Name, *Name);
    }

    static void SetLayout(FVehicleEntry& Car, const FTourWheelLayout& Layout)
    {
        Car.WheelRadiusM = Layout.Radius * .01;
        Car.FrontAxleM = Car.CgFromFrontAxleM = Layout.Front * .01;
        Car.RearAxleM = Layout.Rear * .01;
        Car.WheelbaseM = Car.FrontAxleM + Car.RearAxleM;
        Car.HalfTrackM = Layout.HalfTrack * .01;
        Car.TrackM = 2. * Car.HalfTrackM;
        Car.StaticFrontShare = Car.RearAxleM / Car.WheelbaseM;
    }

    const TArray<FVehicleEntry>& All()
    {
        static const TArray<FVehicleEntry> Entries = []()
        {
            TArray<FVehicleEntry> List;

            FVehicleEntry Su7;
            Su7.Id = TEXT("SU7");
            Su7.DisplayName = TEXT("Xiaomi SU7 Ultra");
            Su7.ShortName = TEXT("SU7 ULTRA");
            Su7.CreditLine = TEXT("Xiaomi SU7  /  Mona x Supercars  /  Inferred source");
            Su7.SourceUrl = TEXT("sketchfab.com/models/ca2cda599f5341068c992c9f44551bf9");
            Su7.Adaptation = TEXT("SU7 Max with added wing, calipers, yellow paint and stripes");
            Su7.Aliases = {TEXT("ULTRA"), TEXT("SU7_ULTRA"), TEXT("XIAOMI")};
            SetLayout(Su7, SU7Layout);
            // 36 cm visual hub height, 35 cm calibrated effective radius under load.
            Su7.WheelRadiusM = TourUltra::FSpec::Radius;
            Su7.RedlineRpm = 8200.; // Display tach, independent of physical motor speed.
            Su7.PeakPowerW = TourUltra::FSpec::PeakW;
            Su7.PeakTorqueNm = TourUltra::FrontMotor.StallNm + 2. * TourUltra::RearMotor.StallNm;
            Su7.BaseCdA = TourUltra::FSpec::CdA;
            Su7.BaseClA = TourUltra::FSpec::DownArea;
            Su7.FrontNoseAheadCm = 260.0; // Matches SM_Sable_Shell front splitter Max.X (+257..260 cm)
            Su7.LengthM = 5.112; Su7.WidthM = 1.970; Su7.HeightM = 1.467;
            List.Add(Su7);

            FVehicleEntry Gt3;
            Gt3.Id = TEXT("GT3");
            Gt3.DisplayName = TEXT("Lamborghini Huracan GT3");
            Gt3.ShortName = TEXT("HURACAN GT3");
            Gt3.CreditLine = TEXT("Lamborghini Huracan GT3  /  toddeppe  /  CC BY 4.0");
            Gt3.SourceUrl = TEXT("sketchfab.com/models/96b91c8d81ba4152bb4c7e3c0e59a110");
            Gt3.Adaptation = TEXT("Iron Dames livery, PBR textures remapped for UnrealTour");
            Gt3.Model = EKind::HuracanGT3;
            Gt3.Kind = TourUltra::EVehicleKind::GT3RWD;
            Gt3.Category = TEXT("GT3");
            Gt3.Drivetrain = TEXT("RWD");
            Gt3.DriveLog = TEXT("GT3V10RWD");
            Gt3.Finish = TEXT("Iron Dames #83");
            Gt3.AssetRoot = TEXT("/Game/Vehicle/GT3");
            Gt3.CameraScale = .90;
            Gt3.BodyCentreCm = 34.5;
            Gt3.FrontNoseAheadCm = 267.5; // Matches SM_GT3_Shell front splitter Max.X (BodyCentre + Length/2 = 267.5 cm)
            Gt3.CollisionExtentCm = Gt3CollisionExtentCm;
            Gt3.CollisionCenterOffsetCm = Gt3CollisionCenterOffsetCm;
            Gt3.StaticFrontCamberDeg = TourVehicle::Gt3Susp::StaticFrontCamberDeg;
            Gt3.StaticRearCamberDeg = TourVehicle::Gt3Susp::StaticRearCamberDeg;
            Gt3.VisualArchBumpMaxFrontM = TourVehicle::Gt3Susp::VisualArchBumpMaxFrontM;
            Gt3.VisualArchBumpMaxRearM = TourVehicle::Gt3Susp::VisualArchBumpMaxRearM;
            Gt3.bRenderDynamicCamber = true;
            Gt3.Aliases = {TEXT("HURACAN"), TEXT("HURACAN_GT3"), TEXT("LAMBORGHINI"),
                TEXT("LAMBO"), TEXT("LAMBORGHINI_HURACAN_GT3")};
            SetLayout(Gt3, GT3Layout);
            Gt3.MassKg = 1300.;
            Gt3.LengthM = 4.66; Gt3.WidthM = 2.05; Gt3.HeightM = 1.17;
            List.Add(Gt3);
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
            if (Id == Entry.Id || Entry.Aliases.Contains(Id))
                return Entry.Id;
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

    const FVehicleEntry& ByKind(EKind Kind)
    {
        for (const FVehicleEntry& Entry : All())
        {
            if (Entry.Model == Kind)
                return Entry;
        }
        return All()[0];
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
