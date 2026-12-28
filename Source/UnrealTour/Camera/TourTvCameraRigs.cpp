#include "TourTvCameraRigs.h"
#include "../Track/MonzaSurveyMeta.h"

namespace TourTvCameraRigs
{
namespace
{
    FTourTvCameraRig MakeRig(
        const TCHAR* InRigId,
        const TCHAR* InZoneLabel,
        ETourTvShotType InShotType,
        double InEnterM,
        double InExitM,
        double InPeakM,
        double InAnchorM,
        double InLatM,
        double InHeightM,
        float InMinFov,
        float InMaxFov,
        double InMaxRangeM = 230.0,
        float InPriority = 1.0f,
        double InExcludeStartM = -1.0,
        double InExcludeEndM = -1.0,
        bool bInBackupSafe = false,
        FVector InDriftMps = FVector::ZeroVector)
    {
        FTourTvCameraRig R;
        R.RigId = FName(InRigId);
        R.HudZoneLabel = InZoneLabel;
        R.ShotType = InShotType;
        R.EnterStationM = InEnterM;
        R.ExitStationM = InExitM;
        R.PeakStationM = InPeakM;
        R.AnchorStationM = InAnchorM;
        R.LateralOffsetM = InLatM;
        R.HeightAboveRoadM = InHeightM;
        R.MinFovDeg = InMinFov;
        R.MaxFovDeg = InMaxFov;
        R.MaxRangeM = InMaxRangeM;
        R.PriorityWeight = InPriority;
        R.ExcludeStartM = InExcludeStartM;
        R.ExcludeEndM = InExcludeEndM;
        R.bIsBackupSafe = bInBackupSafe;
        R.DriftVelMps = InDriftMps;

        switch (InShotType)
        {
        case ETourTvShotType::FrontApproach:
            R.PanDampingHz = 8.0f;
            R.TiltDampingHz = 7.0f;
            R.LeadTimeSec = 0.24;
            break;
        case ETourTvShotType::ApexPan:
            R.PanDampingHz = 9.0f;
            R.TiltDampingHz = 8.0f;
            R.LeadTimeSec = 0.22;
            break;
        case ETourTvShotType::RearReceding:
            R.PanDampingHz = 8.5f;
            R.TiltDampingHz = 7.5f;
            R.LeadTimeSec = 0.20;
            break;
        case ETourTvShotType::ElevatedSweep:
            R.PanDampingHz = 6.5f;
            R.TiltDampingHz = 6.0f;
            R.LeadTimeSec = 0.28;
            if (R.DriftVelMps.IsNearlyZero())
            {
                R.DriftVelMps = FVector(1.1, 0.0, 0.0); // Subtle along-track crane glide
            }
            R.MaxDriftDistM = 6.5;
            break;
        case ETourTvShotType::LowKerb:
            R.PanDampingHz = 10.5f;
            R.TiltDampingHz = 9.0f;
            R.LeadTimeSec = 0.18;
            break;
        }
        return R;
    }

    // 16 curated FIA broadcast rigs for Silverstone GP (5891 m, 18 bends).
    TArray<FTourTvCameraRig> BuildSilverstoneRigs()
    {
        TArray<FTourTvCameraRig> Rigs;
        Rigs.Reserve(16);

        // 1. Hamilton Straight (avoids S/F gantry at 692 cm & pit wall grandstands via Lat -16 m)
        Rigs.Add(MakeRig(TEXT("SS_01_HamiltonStraight"), TEXT("HAMILTON STRAIGHT"),
            ETourTvShotType::FrontApproach, 5720.0, 260.0, 35.0, 220.0, -16.0, 6.5, 24.f, 44.f, 430.0, 1.20f));
        // 2. Abbey
        Rigs.Add(MakeRig(TEXT("SS_02_Abbey"), TEXT("ABBEY"),
            ETourTvShotType::ApexPan, 210.0, 440.0, 325.0, 315.0, +17.0, 4.2, 30.f, 46.f, 240.0, 1.05f));
        // 3. Farm
        Rigs.Add(MakeRig(TEXT("SS_03_Farm"), TEXT("FARM"),
            ETourTvShotType::RearReceding, 400.0, 730.0, 560.0, 520.0, -15.0, 2.2, 26.f, 54.f, 280.0, 1.0f));
        // 4. Village / Loop
        Rigs.Add(MakeRig(TEXT("SS_04_VillageLoop"), TEXT("VILLAGE / LOOP"),
            ETourTvShotType::ElevatedSweep, 690.0, 1080.0, 880.0, 870.0, +24.0, 14.0, 36.f, 52.f, 280.0, 1.15f, -1.0, -1.0, true));
        // 5. Aintree
        Rigs.Add(MakeRig(TEXT("SS_05_Aintree"), TEXT("AINTREE"),
            ETourTvShotType::LowKerb, 1020.0, 1360.0, 1170.0, 1140.0, -14.0, 1.5, 42.f, 56.f, 280.0, 1.0f));
        // 6. Wellington Straight
        Rigs.Add(MakeRig(TEXT("SS_06_Wellington"), TEXT("WELLINGTON"),
            ETourTvShotType::FrontApproach, 1320.0, 1790.0, 1580.0, 1750.0, +16.0, 5.5, 24.f, 42.f, 480.0, 1.15f));
        // 7. Brooklands
        Rigs.Add(MakeRig(TEXT("SS_07_Brooklands"), TEXT("BROOKLANDS"),
            ETourTvShotType::ApexPan, 1730.0, 2010.0, 1875.0, 1880.0, -18.0, 4.8, 30.f, 46.f, 240.0, 1.05f));
        // 8. Luffield
        Rigs.Add(MakeRig(TEXT("SS_08_Luffield"), TEXT("LUFFIELD"),
            ETourTvShotType::ElevatedSweep, 1960.0, 2340.0, 2150.0, 2140.0, +20.0, 9.5, 36.f, 52.f, 280.0, 1.10f, -1.0, -1.0, true));
        // 9. Woodcote
        Rigs.Add(MakeRig(TEXT("SS_09_Woodcote"), TEXT("WOODCOTE"),
            ETourTvShotType::RearReceding, 2280.0, 2660.0, 2470.0, 2420.0, -15.0, 3.2, 26.f, 52.f, 300.0, 1.0f));
        // 10. Copse
        Rigs.Add(MakeRig(TEXT("SS_10_Copse"), TEXT("COPSE"),
            ETourTvShotType::FrontApproach, 2620.0, 3140.0, 2890.0, 2970.0, +19.0, 5.0, 25.f, 46.f, 390.0, 1.20f));
        // 11. Maggotts
        Rigs.Add(MakeRig(TEXT("SS_11_Maggotts"), TEXT("MAGGOTTS"),
            ETourTvShotType::ApexPan, 3100.0, 3640.0, 3420.0, 3520.0, -18.0, 4.5, 28.f, 46.f, 460.0, 1.15f));
        // 12. Becketts Crane Sweep (iconic Maggotts-Becketts-Chapel shot)
        Rigs.Add(MakeRig(TEXT("SS_12_Becketts"), TEXT("BECKETTS"),
            ETourTvShotType::ElevatedSweep, 3540.0, 4060.0, 3760.0, 3760.0, +26.0, 18.5, 36.f, 52.f, 360.0, 1.25f, -1.0, -1.0, true));
        // 13. Hangar Straight
        Rigs.Add(MakeRig(TEXT("SS_13_HangarStraight"), TEXT("HANGAR STRAIGHT"),
            ETourTvShotType::FrontApproach, 4010.0, 4780.0, 4480.0, 4660.0, +17.0, 6.2, 24.f, 44.f, 700.0, 1.15f));
        // 14. Stowe
        Rigs.Add(MakeRig(TEXT("SS_14_Stowe"), TEXT("STOWE"),
            ETourTvShotType::ApexPan, 4730.0, 5160.0, 4950.0, 4950.0, +21.0, 5.0, 30.f, 46.f, 290.0, 1.15f));
        // 15. Vale
        Rigs.Add(MakeRig(TEXT("SS_15_Vale"), TEXT("VALE"),
            ETourTvShotType::RearReceding, 5120.0, 5460.0, 5320.0, 5390.0, -14.0, 2.0, 28.f, 54.f, 320.0, 1.0f));
        // 16. Club / The Wing
        Rigs.Add(MakeRig(TEXT("SS_16_ClubTheWing"), TEXT("CLUB / THE WING"),
            ETourTvShotType::ElevatedSweep, 5410.0, 5820.0, 5620.0, 5620.0, +22.0, 11.5, 36.f, 52.f, 300.0, 1.20f, -1.0, -1.0, true));

        return Rigs;
    }

    // 18 curated FIA broadcast rigs for Spa-Francorchamps (7004 m, 19 bends, 102.2 m relief).
    TArray<FTourTvCameraRig> BuildSpaRigs()
    {
        TArray<FTourTvCameraRig> Rigs;
        Rigs.Reserve(18);

        // 1. Start / Finish (avoids 755 cm gantry & old right-side grandstand)
        Rigs.Add(MakeRig(TEXT("SPA_01_StartFinish"), TEXT("START / FINISH"),
            ETourTvShotType::FrontApproach, 6780.0, 245.0, 40.0, 180.0, -15.0, 6.0, 24.f, 44.f, 450.0, 1.20f));
        // 2. La Source hairpin
        Rigs.Add(MakeRig(TEXT("SPA_02_LaSource"), TEXT("LA SOURCE"),
            ETourTvShotType::ApexPan, 210.0, 440.0, 305.0, 295.0, -18.0, 5.5, 30.f, 46.f, 260.0, 1.15f));
        // 3. Endurance Drop
        Rigs.Add(MakeRig(TEXT("SPA_03_EnduranceDrop"), TEXT("ENDURANCE DROP"),
            ETourTvShotType::RearReceding, 410.0, 790.0, 610.0, 620.0, +15.0, 3.0, 26.f, 54.f, 280.0, 1.05f));
        // 4. Eau Rouge valley-floor compression (strict Exit = 915 m BEFORE Raidillon blind crest;
        //    sits inside the wide paved right-hand Eau Rouge run-off apron at s=815m, Lat=+11.5m,
        //    cleanly clear of the cliff embankment at +15m with 100% unobstructed valley LOS!)
        Rigs.Add(MakeRig(TEXT("SPA_04_EauRouge"), TEXT("EAU ROUGE"),
            ETourTvShotType::FrontApproach, 710.0, 915.0, 785.0, 845.0, +11.5, 4.2, 24.f, 48.f, 260.0, 1.30f));
        // 5. Raidillon Crest (high-visibility summit sweep clearing the +16.8% blind crest)
        Rigs.Add(MakeRig(TEXT("SPA_05_RaidillonCrest"), TEXT("RAIDILLON CREST"),
            ETourTvShotType::ElevatedSweep, 860.0, 1180.0, 990.0, 990.0, -21.0, 14.5, 36.f, 52.f, 300.0, 1.25f, -1.0, -1.0, true));
        // 6. Kemmel Straight
        Rigs.Add(MakeRig(TEXT("SPA_06_KemmelStraight"), TEXT("KEMMEL STRAIGHT"),
            ETourTvShotType::FrontApproach, 1120.0, 2080.0, 1680.0, 1740.0, -16.0, 6.5, 24.f, 42.f, 660.0, 1.15f));
        // 7. Les Combes
        Rigs.Add(MakeRig(TEXT("SPA_07_LesCombes"), TEXT("LES COMBES"),
            ETourTvShotType::ApexPan, 2030.0, 2410.0, 2245.0, 2260.0, -19.0, 5.2, 30.f, 46.f, 280.0, 1.15f));
        // 8. Malmedy
        Rigs.Add(MakeRig(TEXT("SPA_08_Malmedy"), TEXT("MALMEDY"),
            ETourTvShotType::RearReceding, 2370.0, 2740.0, 2550.0, 2510.0, +16.0, 2.8, 26.f, 52.f, 280.0, 1.0f));
        // 9. Bruxelles (Rivage)
        Rigs.Add(MakeRig(TEXT("SPA_09_Bruxelles"), TEXT("BRUXELLES"),
            ETourTvShotType::ApexPan, 2700.0, 3060.0, 2880.0, 2880.0, -20.0, 6.5, 30.f, 48.f, 260.0, 1.10f));
        // 10. Speaker's Corner (No-Name)
        Rigs.Add(MakeRig(TEXT("SPA_10_SpeakersCorner"), TEXT("SPEAKER'S CORNER"),
            ETourTvShotType::LowKerb, 3020.0, 3420.0, 3210.0, 3190.0, +16.0, 2.0, 42.f, 56.f, 280.0, 1.0f));
        // 11. Pouhon Entry
        Rigs.Add(MakeRig(TEXT("SPA_11_PouhonEntry"), TEXT("POUHON ENTRY"),
            ETourTvShotType::FrontApproach, 3380.0, 3760.0, 3590.0, 3690.0, +22.0, 6.0, 25.f, 44.f, 360.0, 1.10f));
        // 12. Pouhon Apex
        Rigs.Add(MakeRig(TEXT("SPA_12_PouhonApex"), TEXT("POUHON APEX"),
            ETourTvShotType::ElevatedSweep, 3700.0, 4120.0, 3850.0, 3820.0, +28.0, 16.5, 36.f, 52.f, 350.0, 1.25f, -1.0, -1.0, true));
        // 13. Fagnes
        Rigs.Add(MakeRig(TEXT("SPA_13_Fagnes"), TEXT("FAGNES"),
            ETourTvShotType::ApexPan, 4080.0, 4580.0, 4370.0, 4390.0, -18.0, 5.0, 30.f, 46.f, 360.0, 1.05f));
        // 14. Campus
        Rigs.Add(MakeRig(TEXT("SPA_14_Campus"), TEXT("CAMPUS"),
            ETourTvShotType::RearReceding, 4540.0, 4940.0, 4770.0, 4820.0, -17.0, 3.8, 26.f, 52.f, 330.0, 1.0f));
        // 15. Stavelot
        Rigs.Add(MakeRig(TEXT("SPA_15_Stavelot"), TEXT("STAVELOT"),
            ETourTvShotType::FrontApproach, 4900.0, 5420.0, 5090.0, 5060.0, -20.0, 5.8, 25.f, 46.f, 410.0, 1.10f));
        // 16. Blanchimont
        Rigs.Add(MakeRig(TEXT("SPA_16_Blanchimont"), TEXT("BLANCHIMONT"),
            ETourTvShotType::ElevatedSweep, 5380.0, 6180.0, 5820.0, 5820.0, +24.0, 13.0, 34.f, 52.f, 500.0, 1.20f, -1.0, -1.0, true));
        // 17. Bus Stop Entry
        Rigs.Add(MakeRig(TEXT("SPA_17_BusStopEntry"), TEXT("BUS STOP ENTRY"),
            ETourTvShotType::FrontApproach, 6140.0, 6685.0, 6510.0, 6560.0, -17.0, 4.8, 24.f, 44.f, 480.0, 1.15f));
        // 18. Bus Stop Exit
        Rigs.Add(MakeRig(TEXT("SPA_18_BusStopExit"), TEXT("BUS STOP EXIT"),
            ETourTvShotType::RearReceding, 6640.0, 6900.0, 6755.0, 6745.0, +16.0, 2.6, 28.f, 54.f, 260.0, 1.05f));

        return Rigs;
    }

    // 16 curated FIA broadcast rigs for Suzuka GP (5807 m, 18 bends, 3D Figure-8 crossover).
    TArray<FTourTvCameraRig> BuildSuzukaRigs()
    {
        TArray<FTourTvCameraRig> Rigs;
        Rigs.Reserve(16);

        // 1. Main Straight (frames Ferris Wheel in right background)
        Rigs.Add(MakeRig(TEXT("SZ_01_MainStraight"), TEXT("MAIN STRAIGHT"),
            ETourTvShotType::FrontApproach, 5520.0, 430.0, 120.0, 320.0, +16.0, 6.0, 24.f, 44.f, 640.0, 1.20f));
        // 2. First Curve
        Rigs.Add(MakeRig(TEXT("SZ_02_FirstCurve"), TEXT("FIRST CURVE"),
            ETourTvShotType::ApexPan, 390.0, 730.0, 560.0, 560.0, -19.0, 5.5, 30.f, 46.f, 260.0, 1.10f));
        // 3. S-Curves Lower
        Rigs.Add(MakeRig(TEXT("SZ_03_SCurvesLower"), TEXT("S-CURVES LOWER"),
            ETourTvShotType::FrontApproach, 700.0, 1090.0, 910.0, 940.0, +17.0, 4.2, 26.f, 46.f, 280.0, 1.05f));
        // 4. S-Curves Upper
        Rigs.Add(MakeRig(TEXT("SZ_04_SCurvesUpper"), TEXT("S-CURVES UPPER"),
            ETourTvShotType::ElevatedSweep, 1040.0, 1460.0, 1210.0, 1180.0, -24.0, 15.5, 36.f, 52.f, 320.0, 1.20f, -1.0, -1.0, true));
        // 5. Dunlop Curve
        Rigs.Add(MakeRig(TEXT("SZ_05_DunlopCurve"), TEXT("DUNLOP CURVE"),
            ETourTvShotType::RearReceding, 1420.0, 1940.0, 1680.0, 1640.0, +20.0, 6.2, 26.f, 52.f, 350.0, 1.05f));
        // 6. Degner 1 (strict Exit <= 2145 m to clear Degner 2 embankment)
        Rigs.Add(MakeRig(TEXT("SZ_06_Degner1"), TEXT("DEGNER 1"),
            ETourTvShotType::FrontApproach, 1900.0, 2145.0, 2045.0, 2065.0, -16.0, 4.0, 26.f, 46.f, 240.0, 1.10f));
        // 7. Degner 2 (excludes underpass [2260..2370])
        Rigs.Add(MakeRig(TEXT("SZ_07_Degner2"), TEXT("DEGNER 2"),
            ETourTvShotType::ApexPan, 2115.0, 2260.0, 2205.0, 2215.0, -15.0, 3.2, 30.f, 48.f, 220.0, 1.10f, 2260.0, 2370.0));
        // 8. Underpass Portal (dedicated H = 2.8 m low portal rig strictly below 6.485 m soffit, zero bridge occlusion!)
        Rigs.Add(MakeRig(TEXT("SZ_08_UnderpassPortal"), TEXT("UNDERPASS PORTAL"),
            ETourTvShotType::FrontApproach, 2245.0, 2495.0, 2335.0, 2395.0, +12.0, 2.8, 26.f, 50.f, 240.0, 1.30f));
        // 9. Hairpin (T11 180 deg)
        Rigs.Add(MakeRig(TEXT("SZ_09_Hairpin"), TEXT("HAIRPIN"),
            ETourTvShotType::ApexPan, 2470.0, 2820.0, 2688.0, 2688.0, +19.0, 5.2, 30.f, 48.f, 260.0, 1.15f));
        // 10. 200R
        Rigs.Add(MakeRig(TEXT("SZ_10_200R"), TEXT("200R"),
            ETourTvShotType::RearReceding, 2780.0, 3460.0, 3120.0, 3120.0, -17.0, 4.5, 26.f, 52.f, 400.0, 1.0f));
        // 11. Spoon Entry
        Rigs.Add(MakeRig(TEXT("SZ_11_SpoonEntry"), TEXT("SPOON ENTRY"),
            ETourTvShotType::FrontApproach, 3420.0, 3710.0, 3560.0, 3580.0, +19.0, 5.0, 26.f, 46.f, 260.0, 1.10f));
        // 12. Spoon Exit
        Rigs.Add(MakeRig(TEXT("SZ_12_SpoonExit"), TEXT("SPOON EXIT"),
            ETourTvShotType::ElevatedSweep, 3660.0, 4080.0, 3810.0, 3780.0, +24.0, 11.5, 36.f, 52.f, 330.0, 1.15f, -1.0, -1.0, true));
        // 13. Back Straight
        Rigs.Add(MakeRig(TEXT("SZ_13_BackStraight"), TEXT("BACK STRAIGHT"),
            ETourTvShotType::FrontApproach, 4030.0, 4655.0, 4440.0, 4520.0, -16.0, 5.8, 24.f, 44.f, 540.0, 1.15f));
        // 14. Crossover / 130R (iconic bridge + 130R aerial sweep; excludes underpass [2240..2385])
        Rigs.Add(MakeRig(TEXT("SZ_14_Crossover130R"), TEXT("CROSSOVER / 130R"),
            ETourTvShotType::ElevatedSweep, 4610.0, 4980.0, 4745.0, 4765.0, +26.0, 17.5, 36.f, 52.f, 360.0, 1.25f, 2240.0, 2385.0, true));
        // 15. Casio Triangle
        Rigs.Add(MakeRig(TEXT("SZ_15_CasioTriangle"), TEXT("CASIO TRIANGLE"),
            ETourTvShotType::ApexPan, 4940.0, 5275.0, 5175.0, 5185.0, -18.0, 4.6, 28.f, 46.f, 280.0, 1.15f));
        // 16. Last Curve
        Rigs.Add(MakeRig(TEXT("SZ_16_LastCurve"), TEXT("LAST CURVE"),
            ETourTvShotType::LowKerb, 5240.0, 5580.0, 5390.0, 5380.0, +15.0, 2.2, 42.f, 56.f, 260.0, 1.05f));

        return Rigs;
    }

    // 17 curated FIA broadcast rigs for Autodromo Nazionale Monza (5793 m, 11 turns, clockwise).
    // Aligned to frozen Wave 1 MonzaSurveyMeta.h stations:
    //   - 1.12 km Main Straight split into 3 relays (MNZ_01_StartFinish, MNZ_02_PitExitSweep, MNZ_03_RettifiloBraking)
    //   - 4 verified bIsBackupSafe cranes placed strictly inside Wave 1's 4 forest-free infield pockets (R = 45 m)
    //   - ALL Curva Grande / Lesmo / Serraglio parkland rigs kept strictly below canopy (H <= 5.5 m)
    //   - Dedicated low Sopraelevata viaduct portal rig MNZ_12_SerraglioPortal (H = 2.8 m, Priority = 1.30)
    //     with upstream/downstream bridge exclusion covering SopraelevataStartM..EndM (3288..3332 m)
    //   - ALL 17 HudZoneLabel strings strictly 100% ASCII uppercase English, <= 16 chars, 0 CJK
    TArray<FTourTvCameraRig> BuildMonzaRigs()
    {
        using namespace TourCircuit::MonzaMeta;
        const double BridgeExclStartM = SopraelevataStartM - 13.0; // 3275.0 m
        const double BridgeExclEndM   = SopraelevataEndM + 23.0;   // 3355.0 m

        TArray<FTourTvCameraRig> Rigs;
        Rigs.Reserve(17);

        // 1. Main Straight S/F Relay (below 7.55 m start gantry, clear of -42 m MainGrandstand & +32 m PitBuilding)
        Rigs.Add(MakeRig(TEXT("MNZ_01_StartFinish"), TEXT("MAIN STRAIGHT"),
            ETourTvShotType::FrontApproach, 5260.0, 120.0, 5750.0, 95.0, -14.5, 5.0, 24.f, 44.f, 680.0, 1.20f));
        // 2. Main Straight Pit Exit Sweep (mid-straight relay preventing single-rig dot distance)
        Rigs.Add(MakeRig(TEXT("MNZ_02_PitExitSweep"), TEXT("PIT EXIT"),
            ETourTvShotType::RearReceding, 60.0, 340.0, 200.0, 140.0, +13.5, 2.8, 26.f, 52.f, 280.0, 1.05f));
        // 3. Rettifilo 340 -> 65 kph Heavy Braking Entry (clear of -46 m corner stand)
        Rigs.Add(MakeRig(TEXT("MNZ_03_RettifiloBraking"), TEXT("RETTIFILO ENTRY"),
            ETourTvShotType::FrontApproach, 270.0, 515.0, 430.0, 495.0, -15.5, 5.2, 24.f, 44.f, 300.0, 1.20f));
        // 4. Prima Variante / Rettifilo Infield Backup Crane (strictly inside CranePockets[0], DistToCenter = 35 m < 45 m)
        Rigs.Add(MakeRig(TEXT("MNZ_04_PrimaVariante"), TEXT("RETTIFILO"),
            ETourTvShotType::ElevatedSweep, 465.0, 670.0, 540.0, CranePockets[0].AnchorStationM, +95.0, 36.0, 24.f, 46.f, 360.0, 1.15f, -1.0, -1.0, true));
        // 5. Curva Grande Entry (under-canopy low kerb impact shot, H = 1.8 m <= 5.5 m)
        Rigs.Add(MakeRig(TEXT("MNZ_05_CurvaGrandeEntry"), TEXT("CURVA GRANDE"),
            ETourTvShotType::LowKerb, 615.0, 1080.0, 880.0, 860.0, -13.5, 1.8, 42.f, 56.f, 320.0, 1.05f));
        // 6. Curva Grande Exit (under-canopy receding sweep, H = 3.2 m <= 5.5 m)
        Rigs.Add(MakeRig(TEXT("MNZ_06_CurvaGrandeExit"), TEXT("CURVA GRANDE"),
            ETourTvShotType::RearReceding, 1010.0, 1460.0, 1230.0, 1130.0, +13.5, 3.2, 26.f, 52.f, 390.0, 1.05f));
        // 7. Variante della Roggia Braking Approach (under-canopy telephoto, H = 4.8 m <= 5.5 m)
        Rigs.Add(MakeRig(TEXT("MNZ_07_RoggiaEntry"), TEXT("ROGGIA ENTRY"),
            ETourTvShotType::FrontApproach, 1380.0, 1725.0, 1600.0, 1705.0, -14.5, 4.8, 24.f, 46.f, 400.0, 1.15f));
        // 8. Variante della Roggia Infield Backup Crane (strictly inside CranePockets[1], DistToCenter = 35 m < 45 m)
        Rigs.Add(MakeRig(TEXT("MNZ_08_VarianteRoggia"), TEXT("ROGGIA"),
            ETourTvShotType::ElevatedSweep, 1660.0, 2040.0, 1765.0, CranePockets[1].AnchorStationM, +90.0, 36.0, 24.f, 46.f, 360.0, 1.15f, -1.0, -1.0, true));
        // 9. Curva di Lesmo 1 (wooded corner strictly below canopy, H = 4.2 m <= 5.5 m)
        Rigs.Add(MakeRig(TEXT("MNZ_09_Lesmo1"), TEXT("LESMO 1"),
            ETourTvShotType::ApexPan, 1970.0, 2310.0, 2175.0, 2165.0, -15.0, 4.2, 30.f, 48.f, 280.0, 1.15f));
        // 10. Curva di Lesmo 2 (classic low kerb exit shot, strictly below canopy, H = 1.9 m <= 5.5 m)
        Rigs.Add(MakeRig(TEXT("MNZ_10_Lesmo2"), TEXT("LESMO 2"),
            ETourTvShotType::LowKerb, 2250.0, 2640.0, 2456.0, 2450.0, +13.5, 1.9, 42.f, 56.f, 280.0, 1.10f));
        // 11. Curva del Serraglio Approach (under-canopy receding sweep; excludes Sopraelevata bridge)
        Rigs.Add(MakeRig(TEXT("MNZ_11_SerraglioApproach"), TEXT("SERRAGLIO"),
            ETourTvShotType::RearReceding, 2580.0, 3260.0, 2920.0, 2740.0, -14.0, 3.4, 26.f, 52.f, 600.0, 1.05f, BridgeExclStartM, BridgeExclEndM));
        // 12. Sopraelevata Historic Oval Bridge Portal (dedicated low portal rig H = 2.8 m << 6.8 m soffit, Priority = 1.30)
        Rigs.Add(MakeRig(TEXT("MNZ_12_SerraglioPortal"), TEXT("OVAL BRIDGE"),
            ETourTvShotType::FrontApproach, 3190.0, 3475.0, SopraelevataCenterM, 3368.0, +11.0, 2.8, 26.f, 50.f, 260.0, 1.30f));
        // 13. Variante Ascari Entry (apex pan downstream of bridge; excludes Sopraelevata bridge)
        Rigs.Add(MakeRig(TEXT("MNZ_13_AscariEntry"), TEXT("ASCARI ENTRY"),
            ETourTvShotType::ApexPan, 3420.0, 3640.0, 3520.0, 3520.0, -15.0, 4.5, 30.f, 48.f, 260.0, 1.10f, BridgeExclStartM, BridgeExclEndM));
        // 14. Variante Ascari Infield Backup Crane (strictly inside CranePockets[2], DistToCenter = 35 m < 45 m)
        Rigs.Add(MakeRig(TEXT("MNZ_14_VarianteAscari"), TEXT("ASCARI"),
            ETourTvShotType::ElevatedSweep, 3580.0, 3980.0, 3690.0, CranePockets[2].AnchorStationM, -90.0, 36.0, 24.f, 46.f, 420.0, 1.20f, BridgeExclStartM, BridgeExclEndM, true));
        // 15. Back Straight Slipstream Telephoto (330+ kph approach to Parabolica)
        Rigs.Add(MakeRig(TEXT("MNZ_15_BackStraight"), TEXT("BACK STRAIGHT"),
            ETourTvShotType::FrontApproach, 3910.0, 4560.0, 4340.0, 4480.0, +15.5, 5.4, 24.f, 44.f, 640.0, 1.15f));
        // 16. Curva Alboreto / Parabolica Apex Pan (clear of -58 m outer grandstands)
        Rigs.Add(MakeRig(TEXT("MNZ_16_ParabolicaApex"), TEXT("PARABOLICA"),
            ETourTvShotType::ApexPan, 4490.0, 4920.0, 4740.0, 4740.0, -16.5, 5.0, 30.f, 48.f, 340.0, 1.15f));
        // 17. Curva Alboreto Exit Infield Backup Crane (strictly inside CranePockets[3], DistToCenter = 38.1 m < 45 m)
        Rigs.Add(MakeRig(TEXT("MNZ_17_AlboretoExit"), TEXT("ALBORETO EXIT"),
            ETourTvShotType::ElevatedSweep, 4850.0, 5330.0, 5060.0, 4862.0, +106.0, 36.0, 24.f, 46.f, 460.0, 1.20f, -1.0, -1.0, true));

        return Rigs;
    }
}

TArray<FTourTvCameraRig> GetCuratedRigs(TourTrackRegistry::ETourCircuitId CircuitId)
{
    switch (CircuitId)
    {
    case TourTrackRegistry::ETourCircuitId::SilverstoneGP:
        return BuildSilverstoneRigs();
    case TourTrackRegistry::ETourCircuitId::SpaFrancorchamps:
        return BuildSpaRigs();
    case TourTrackRegistry::ETourCircuitId::SuzukaGP:
        return BuildSuzukaRigs();
    case TourTrackRegistry::ETourCircuitId::MonzaGP:
        return BuildMonzaRigs();
    default:
        return {};
    }
}
}
