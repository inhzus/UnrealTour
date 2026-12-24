#include "TourVehicleRegistry.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"

namespace TourVehicleRegistry
{
    const TArray<FVehicleEntry>& All()
    {
        static const TArray<FVehicleEntry> Entries = []()
        {
            TArray<FVehicleEntry> List;

            FVehicleEntry Su7;
            Su7.Id = TEXT("SU7");
            Su7.DisplayName = TEXT("Xiaomi SU7 Ultra");
            Su7.ShortName = TEXT("SU7 ULTRA");
            Su7.CreditLine = TEXT("Xiaomi SU7 by Mona x Supercars (adapted Ultra)");
            Su7.Kind = EKind::SU7Ultra;
            Su7.MassKg = 2435.;
            Su7.FrontCm = 155.; Su7.RearCm = 145.; Su7.HalfTrackCm = 85.; Su7.RadiusCm = 36.;
            Su7.LengthM = 5.112; Su7.WidthM = 1.970; Su7.HeightM = 1.467; Su7.WheelbaseM = 3.0;
            List.Add(Su7);

            FVehicleEntry Gt3;
            Gt3.Id = TEXT("GT3");
            Gt3.DisplayName = TEXT("Lamborghini Huracan GT3");
            Gt3.ShortName = TEXT("HURACAN GT3");
            Gt3.CreditLine = TEXT("Lamborghini Huracan GT3 by toddeppe / CC BY 4.0");
            Gt3.Kind = EKind::HuracanGT3;
            // 1,300 kg with driver/fuel (base 1,250 kg; BoP min 1,330-1,370 kg).
            Gt3.MassKg = 1300.;
            // Normalized from the Sketchfab model: 2,650 mm wheelbase, 42/58 weight split.
            Gt3.FrontCm = 153.7; Gt3.RearCm = 111.3; Gt3.HalfTrackCm = 79.92; Gt3.RadiusCm = 34.0;
            // 5.2 L naturally aspirated V10: 470 kW / 640 PS at 8,250 rpm, 570 Nm at 6,500 rpm.
            Gt3.IdleRpm = 1300.; Gt3.RedlineRpm = 8600.; Gt3.UpshiftRpm = 8400.; Gt3.DownshiftRpm = 4300.;
            Gt3.PeakTorqueNm = 570.; Gt3.TorquePeakRpm = 6500.;
            Gt3.PeakPowerW = 470700.; Gt3.PowerPeakRpm = 8250.;
            const double Gears[6] = {2.85, 1.95, 1.48, 1.20, 1.00, 0.86};
            for (int32 I = 0; I < 6; ++I) Gt3.GearRatios[I] = Gears[I];
            Gt3.FinalDrive = 4.37;
            Gt3.DrivetrainEfficiency = 0.92;
            Gt3.ShiftTimeS = 0.04;
            Gt3.EngineBrakeNm = 55.;
            // Fixed-wing GT3 aero (estimated ClA 2.4 / CdA 0.95, 44% front).
            Gt3.BaseCdA = 0.95; Gt3.BaseClA = 2.40; Gt3.FrontAeroBalance = 0.44;
            Gt3.LengthM = 4.66; Gt3.WidthM = 2.05; Gt3.HeightM = 1.17; Gt3.WheelbaseM = 2.65;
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
        if (Id == TEXT("GT3") || Id == TEXT("HURACAN") || Id == TEXT("HURACAN_GT3") ||
            Id == TEXT("LAMBORGHINI") || Id == TEXT("LAMBO") || Id == TEXT("LAMBORGHINI_HURACAN_GT3"))
            return TEXT("GT3");
        if (Id == TEXT("SU7") || Id == TEXT("ULTRA") || Id == TEXT("SU7_ULTRA") || Id == TEXT("XIAOMI"))
            return TEXT("SU7");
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
            if (Entry.Kind == Kind)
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
        TourUltra::FVehicleProfile P;
        P.Kind = Entry.bGT3() ? TourUltra::EVehicleKind::GT3RWD : TourUltra::EVehicleKind::UltraEV;
        P.MassKg = Entry.MassKg;
        P.WheelRadiusM = Entry.RadiusCm * 0.01;
        P.FrontAxleM = Entry.FrontCm * 0.01;
        P.RearAxleM = Entry.RearCm * 0.01;
        P.HalfTrackM = Entry.HalfTrackCm * 0.01;
        P.WheelbaseM = P.FrontAxleM + P.RearAxleM;
        P.CgFromFrontAxleM = P.FrontAxleM;
        P.TrackM = 2.0 * P.HalfTrackM;
        P.StaticFrontShare = P.WheelbaseM > 0. ? P.RearAxleM / P.WheelbaseM : 0.5;
        P.IdleRpm = Entry.IdleRpm;
        P.RedlineRpm = Entry.RedlineRpm;
        P.UpshiftRpm = Entry.UpshiftRpm;
        P.DownshiftRpm = Entry.DownshiftRpm;
        P.PeakTorqueNm = Entry.PeakTorqueNm;
        P.TorquePeakRpm = Entry.TorquePeakRpm;
        P.PeakPowerW = Entry.PeakPowerW;
        P.PowerPeakRpm = Entry.PowerPeakRpm;
        for (int32 I = 0; I < 6; ++I) P.GearRatios[I] = Entry.GearRatios[I];
        P.FinalDrive = Entry.FinalDrive;
        P.DrivetrainEfficiency = Entry.DrivetrainEfficiency;
        P.ShiftTimeS = Entry.ShiftTimeS;
        P.EngineBrakeNm = Entry.EngineBrakeNm;
        P.BaseCdA = Entry.BaseCdA;
        P.BaseClA = Entry.BaseClA;
        P.FrontAeroBalance = Entry.FrontAeroBalance;
        return P;
    }
}
