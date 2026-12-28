#include "TourAero.h"
#include "TourContact.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"
#include <limits>

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

namespace TourAeroTest
{
void Print(const TCHAR* Group, const FString& Text)
{
    UE_LOG(LogTemp, Display, TEXT("TOUR AERO %s %s"), Group, *Text);
}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAeroTest, "UnrealTour.Drive.Aero",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAeroTest::RunTest(const FString&)
{
    using namespace TourAero;
    using namespace TourAeroTest;
    const FAeroMap Prod = FAeroMap::Production();
    const FAeroMap GT = FAeroMap::GTRoadCar();

    // ---- 1. Calibration point and production parity -----------------------
    const double V300 = 300. / 3.6;
    const FAeroOutput Level300 = Evaluate(LevelState(V300, Prod), Prod);
    TestTrue(TEXT("Drag at 300 km/h equals 3062.5 N"), FMath::Abs(Level300.DragN - 3062.5) < .01);
    TestTrue(TEXT("Downforce at 300 km/h equals production"),
        FMath::Abs(Level300.DownforceN - TourUltra::Downforce(V300)) < 1.e-9);
    TestTrue(TEXT("Front downforce share is 40 percent"),
        FMath::Abs(Level300.FrontDownN - .40 * Level300.DownforceN) < 1.e-9);
    TestTrue(TEXT("Rear downforce share is 60 percent"),
        FMath::Abs(Level300.RearDownN - .60 * Level300.DownforceN) < 1.e-9);
    TestTrue(TEXT("Center of pressure 1.8 m behind the front axle"),
        FMath::Abs(Level300.CopFromFrontM - 1.8) < 1.e-9);
    TestTrue(TEXT("Center of pressure 0.25 m behind CG"), FMath::Abs(Level300.CpBehindCgM - .25) < 1.e-9);
    TestTrue(TEXT("Level pitch moment equals downforce times CP offset"),
        FMath::Abs(Level300.PitchMomentNm - .25 * Level300.DownforceN) < 1.e-6);
    TestTrue(TEXT("Level left/right split is equal"),
        FMath::Abs(Level300.LeftDownN - Level300.RightDownN) < 1.e-9);
    TestTrue(TEXT("Level yaw moment is zero"), FMath::Abs(Level300.YawMomentNm) < 1.e-9);

    const double KeySpeedsKph[] = {0., 30., 60., 100., 150., 200., 250., 300., 350., 361.773, 400., 432.};
    for (double Kph : KeySpeedsKph)
    {
        const double V = Kph / 3.6;
        const FAeroOutput P = Evaluate(LevelState(V, Prod), Prod);
        const FAeroOutput G = Evaluate(LevelState(V, GT), GT);
        TestTrue(TEXT("Production map matches drag curve"),
            FMath::Abs(P.DragN - TourUltra::Drag(V)) < 1.e-9);
        TestTrue(TEXT("Production map matches downforce curve"),
            FMath::Abs(P.DownforceN - TourUltra::Downforce(V)) < 1.e-9);
        TestTrue(TEXT("GT level reference matches production drag"),
            FMath::Abs(G.DragN - TourUltra::Drag(V)) < 1.e-9);
        TestTrue(TEXT("GT level reference matches production downforce"),
            FMath::Abs(G.DownforceN - TourUltra::Downforce(V)) < 1.e-9);
        TestTrue(TEXT("GT level reference matches production front split"),
            FMath::Abs(G.FrontDownN - .40 * TourUltra::Downforce(V)) < 1.e-9);
        TestTrue(TEXT("Aero outputs stay finite"), FMath::IsFinite(P.DragN) && FMath::IsFinite(G.DownforceN)
            && FMath::IsFinite(G.CopFromFrontM) && FMath::IsFinite(G.PitchMomentNm));
    }
    for (double Kph : {60., 100., 200., 300., 350.})
    {
        const double V = Kph / 3.6;
        const FAeroOutput O = Evaluate(LevelState(V, Prod), Prod);
        Print(TEXT("force"), FString::Printf(TEXT("speed_kph=%.0f drag_N=%.3f downforce_N=%.3f front_N=%.3f rear_N=%.3f cop_m=%.4f cda_eff=%.4f"),
            Kph, O.DragN, O.DownforceN, O.FrontDownN, O.RearDownN, O.CopFromFrontM, O.CdAEffective));
    }
    TestTrue(TEXT("Drag at 100 km/h"), FMath::Abs(Evaluate(LevelState(100. / 3.6, Prod), Prod).DragN - 340.27778) < .01);
    TestTrue(TEXT("Drag at 200 km/h"), FMath::Abs(Evaluate(LevelState(200. / 3.6, Prod), Prod).DragN - 1361.11111) < .01);
    TestTrue(TEXT("Zero speed produces zero forces and reference CP"),
        Evaluate(LevelState(0., Prod), Prod).DragN == 0.
        && Evaluate(LevelState(0., Prod), Prod).DownforceN == 0.
        && FMath::Abs(Evaluate(LevelState(0., Prod), Prod).CopFromFrontM - 1.8) < 1.e-9);

    // Non-finite guards.
    {
        FAeroState Bad = LevelState(V300, GT);
        Bad.SpeedMps = std::numeric_limits<double>::quiet_NaN();
        const FAeroOutput O = Evaluate(Bad, GT);
        TestTrue(TEXT("Non-finite state returns finite zeros"), FMath::IsFinite(O.DragN) && O.DragN == 0.);
        FAeroState High = LevelState(120., GT);
        High.PitchRad = 10.;
        High.RollRad = -10.;
        High.YawRad = 10.;
        High.DraftFactor = 2.;
        const FAeroOutput OH = Evaluate(High, GT);
        TestTrue(TEXT("Extreme attitude is clamped and finite"), FMath::IsFinite(OH.DragN)
            && FMath::IsFinite(OH.DownforceN) && FMath::IsFinite(OH.YawMomentNm) && OH.DragN >= 0.);
    }

    // ---- 2. Ride height / ground effect ------------------------------------
    {
        const FAeroState Ref = LevelState(V300, GT);
        const double RefDown = Evaluate(Ref, GT).DownforceN;
        FAeroState Low = Ref;
        Low.RideHeightFrontM = GT.RideHeightRefFrontM - .01;
        Low.RideHeightRearM = GT.RideHeightRefRearM - .01;
        const FAeroOutput OL = Evaluate(Low, GT);
        FAeroState High = Ref;
        High.RideHeightFrontM = GT.RideHeightRefFrontM + .01;
        High.RideHeightRearM = GT.RideHeightRefRearM + .01;
        const FAeroOutput OH = Evaluate(High, GT);
        Print(TEXT("ride"), FString::Printf(TEXT("speed_kph=300 ref_N=%.3f low10mm_N=%.3f high10mm_N=%.3f low_factor=%.4f high_factor=%.4f"),
            RefDown, OL.DownforceN, OH.DownforceN, OL.RideHeightFactorFront, OH.RideHeightFactorFront));
        TestTrue(TEXT("Lower ride height increases downforce"), OL.DownforceN > RefDown);
        TestTrue(TEXT("Higher ride height reduces downforce"), OH.DownforceN < RefDown);
        TestTrue(TEXT("10 mm lower gives the configured sensitivity"),
            FMath::Abs(OL.DownforceN / RefDown - (1. + GT.RideHeightSensitivity * .1)) < 1.e-9);
        // Monotonic above the stall threshold.
        double Previous = 1.e9;
        for (int32 K = 0; K <= 40; ++K)
        {
            const double H = .031 + K * .004;
            const double Factor = RideHeightFactor(H, GT.RideHeightRefFrontM, GT, true);
            TestTrue(TEXT("Ground effect decreases monotonically with ride height"), Factor <= Previous + 1.e-12);
            Previous = Factor;
        }
        bool bStalled = false;
        const double StallFactor = RideHeightFactor(.02, GT.RideHeightRefFrontM, GT, true, &bStalled);
        const double MinFactor = RideHeightFactor(.015, GT.RideHeightRefFrontM, GT, true, &bStalled);
        TestTrue(TEXT("Below the stall height downforce collapses"), bStalled
            && StallFactor < 1. && MinFactor <= GT.StallDownforceFactor + 1.e-9);
        FAeroState Stall = Ref;
        Stall.RideHeightFrontM = .02;
        const FAeroOutput OS = Evaluate(Stall, GT);
        TestTrue(TEXT("Stalled front axle is flagged and loses downforce"), OS.bStalledFront
            && FMath::Abs(OS.FrontDownN / FMath::Max(1., OS.DownforceN)) < .40);
        TestTrue(TEXT("Production map is insensitive to ride height"),
            RideHeightFactor(.02, Prod.RideHeightRefFrontM, Prod, true) == 1.);
    }

    // Lookup-table ride height map.
    {
        FAeroMap Table = GT;
        Table.bUseRideHeightTable = true;
        Table.FrontRideHeightCurve = {{.05, .70}, {.10, 1.0}, {.15, .85}};
        Table.RearRideHeightCurve = {{.15, .80}, {.12, .90}, {.09, 1.0}, {.06, .75}}; // unsorted on purpose
        TestTrue(TEXT("Table interpolation at a knot"), FMath::Abs(RideHeightFactor(.10, .10, Table, true) - 1.0) < 1.e-12);
        TestTrue(TEXT("Table interpolation at midpoint"),
            FMath::Abs(RideHeightFactor(.075, .10, Table, true) - .85) < 1.e-12);
        TestTrue(TEXT("Table clamps below the first knot"), RideHeightFactor(.01, .10, Table, true) == .70);
        TestTrue(TEXT("Table clamps above the last knot"), RideHeightFactor(.30, .10, Table, true) == .85);
        TestTrue(TEXT("Unsorted rear table still interpolates"),
            FMath::Abs(RideHeightFactor(.105, .10, Table, false) - .95) < 1.e-12);
        const double First = RideHeightFactor(.075, .10, Table, false);
        const double Second = RideHeightFactor(.075, .10, Table, false);
        TestTrue(TEXT("Table lookup is repeatable"), First == Second);
        const FAeroState Ref = LevelState(V300, GT);
        TestTrue(TEXT("Table changes downforce relative to the analytic map"),
            FMath::Abs(Evaluate(Ref, Table).DownforceN / Evaluate(Ref, GT).DownforceN - 1.) > 1.e-6);
    }

    // ---- 3. Pitch and roll balance -----------------------------------------
    {
        const FAeroState Ref = LevelState(250. / 3.6, GT);
        const FAeroOutput BaseOut = Evaluate(Ref, GT);
        const double OneDeg = FMath::DegreesToRadians(1.);
        FAeroState NoseUp = Ref;
        NoseUp.PitchRad = OneDeg;
        const FAeroOutput Up = Evaluate(NoseUp, GT);
        FAeroState NoseDown = Ref;
        NoseDown.PitchRad = -OneDeg;
        const FAeroOutput Down = Evaluate(NoseDown, GT);
        Print(TEXT("attitude"), FString::Printf(TEXT("pitch_deg=-1 front_N=%.3f cop_m=%.5f down_N=%.3f | 0 cop_m=%.5f | +1 front_N=%.3f cop_m=%.5f down_N=%.3f"),
            Down.FrontDownN, Down.CopFromFrontM, Down.DownforceN, BaseOut.CopFromFrontM, Up.FrontDownN, Up.CopFromFrontM, Up.DownforceN));
        TestTrue(TEXT("Nose-up reduces front downforce"), Up.FrontDownN < BaseOut.FrontDownN
            && Down.FrontDownN > BaseOut.FrontDownN);
        TestTrue(TEXT("Pitch shifts front downforce by the configured factor"),
            FMath::Abs(Up.FrontDownN / BaseOut.FrontDownN - (1. - GT.PitchSensitivity * OneDeg)
                * (1. + GT.PitchTotalSensitivity * OneDeg)) < 1.e-9
            && FMath::Abs(Down.FrontDownN / BaseOut.FrontDownN - (1. + GT.PitchSensitivity * OneDeg)
                * (1. - GT.PitchTotalSensitivity * OneDeg)) < 1.e-9);
        TestTrue(TEXT("Nose-up shifts balance rearward (CP moves back from front axle)"),
            Up.CopFromFrontM > BaseOut.CopFromFrontM && Down.CopFromFrontM < BaseOut.CopFromFrontM);
        TestTrue(TEXT("Nose-up lowers front balance share"),
            Up.FrontBalanceEff < BaseOut.FrontBalanceEff && Down.FrontBalanceEff > BaseOut.FrontBalanceEff);
        TestTrue(TEXT("Pitch effects are antisymmetric in balance"),
            FMath::Abs((Up.FrontBalanceEff - BaseOut.FrontBalanceEff) + (Down.FrontBalanceEff - BaseOut.FrontBalanceEff)) < 1.e-4);
        TestTrue(TEXT("Pitch moment increases with nose-up downforce transfer"),
            Up.PitchMomentNm > BaseOut.PitchMomentNm && Down.PitchMomentNm < BaseOut.PitchMomentNm);

        FAeroState RollRight = Ref;
        RollRight.RollRad = .03;
        FAeroState RollLeft = Ref;
        RollLeft.RollRad = -.03;
        const FAeroOutput RR = Evaluate(RollRight, GT);
        const FAeroOutput RL = Evaluate(RollLeft, GT);
        Print(TEXT("roll"), FString::Printf(TEXT("roll_right left_N=%.3f right_N=%.3f | roll_left left_N=%.3f right_N=%.3f"),
            RR.LeftDownN, RR.RightDownN, RL.LeftDownN, RL.RightDownN));
        TestTrue(TEXT("Right-side-down roll loads the right side"), RR.RightDownN > RR.LeftDownN);
        TestTrue(TEXT("Left-side-down roll loads the left side"), RL.LeftDownN > RL.RightDownN);
        TestTrue(TEXT("Roll shift mirrors exactly"), FMath::Abs(RR.RightDownN - RL.LeftDownN) < 1.e-9
            && FMath::Abs(RR.LeftDownN - RL.RightDownN) < 1.e-9);
        TestTrue(TEXT("Roll moment sign follows the roll direction"),
            RR.RollMomentNm > 0. && RL.RollMomentNm < 0. && FMath::Abs(RR.RollMomentNm + RL.RollMomentNm) < 1.e-9);
        TestTrue(TEXT("Corner downforce sums to total"),
            FMath::Abs(RR.FrontLeftDownN + RR.FrontRightDownN + RR.RearLeftDownN + RR.RearRightDownN - RR.DownforceN) < 1.e-8);
        TestTrue(TEXT("Roll transfer is bounded"), FMath::Abs(RR.RightDownN - RR.LeftDownN) < .9 * RR.DownforceN);
        TestTrue(TEXT("Production map has no roll sensitivity"), Evaluate(RollRight, Prod).RollMomentNm == 0.);
    }

    // ---- 4. Yaw / sideslip, cooling, drafting ------------------------------
    {
        const FAeroState Ref = LevelState(V300, GT);
        const FAeroOutput BaseOut = Evaluate(Ref, GT);
        FAeroState YawRight = Ref;
        YawRight.YawRad = .15;
        FAeroState YawLeft = Ref;
        YawLeft.YawRad = -.15;
        const FAeroOutput YR = Evaluate(YawRight, GT);
        const FAeroOutput YL = Evaluate(YawLeft, GT);
        Print(TEXT("yaw"), FString::Printf(TEXT("yaw=0.15 drag_N=%.3f yaw_drag_N=%.3f side_N=%.3f yaw_moment_Nm=%.3f down_N=%.3f"),
            YR.DragN, YR.YawDragN, YR.SideForceN, YR.YawMomentNm, YR.DownforceN));
        TestTrue(TEXT("Yaw increases drag"), YR.DragN > BaseOut.DragN && YR.YawDragN > 0.);
        TestTrue(TEXT("Yaw drag is non-negative"), YL.YawDragN > 0. && YR.DragN >= 0.);
        TestTrue(TEXT("Yaw reduces downforce"), YR.DownforceN < BaseOut.DownforceN && YL.DownforceN < BaseOut.DownforceN);
        TestTrue(TEXT("Sideslip to the right produces a leftward side force"), YR.SideForceN < 0.);
        TestTrue(TEXT("Side force mirrors with yaw"), FMath::Abs(YR.SideForceN + YL.SideForceN) < 1.e-9);
        TestTrue(TEXT("CP behind CG gives a restoring yaw moment"), YR.YawMomentNm > 0. && YL.YawMomentNm < 0.);
        TestTrue(TEXT("Yaw moment mirrors"), FMath::Abs(YR.YawMomentNm + YL.YawMomentNm) < 1.e-9);
        TestTrue(TEXT("Yaw does not change drag sign between sides"), FMath::Abs(YR.DragN - YL.DragN) < 1.e-9);
        TestTrue(TEXT("Production map ignores yaw"), Evaluate(YawRight, Prod).YawDragN == 0.);

        FAeroState Cool = Ref;
        Cool.CoolantTempC = 25.;
        const FAeroOutput C25 = Evaluate(Cool, GT);
        Cool.CoolantTempC = 90.;
        const FAeroOutput C90 = Evaluate(Cool, GT);
        Cool.CoolantTempC = 120.;
        const FAeroOutput C120 = Evaluate(Cool, GT);
        FAeroState CoolSlow = Cool;
        CoolSlow.SpeedMps = 150. / 3.6;
        const FAeroOutput CSlow = Evaluate(CoolSlow, GT);
        Print(TEXT("cooling"), FString::Printf(TEXT("cool_drag_N temp25=%.3f temp90=%.3f temp120=%.3f slow150=%.3f"),
            C25.CoolingDragN, C90.CoolingDragN, C120.CoolingDragN, CSlow.CoolingDragN));
        TestTrue(TEXT("Cooling drag is zero when cold/closed"), C25.CoolingDragN == 0. && C25.CoolingOpen == 0.);
        TestTrue(TEXT("Cooling drag increases with temperature"), C90.CoolingDragN > 0.
            && C120.CoolingDragN > C90.CoolingDragN);
        TestTrue(TEXT("Cooling drag increases with speed"), C120.CoolingDragN > CSlow.CoolingDragN);
        TestTrue(TEXT("Cooling drag increases total drag"), C120.DragN > C25.DragN + 1.);
        TestTrue(TEXT("Production map has no cooling drag"), Evaluate(Cool, Prod).CoolingDragN == 0.);

        // Drafting.
        const double D0 = DraftStrengthAtGap(0., 60., GT);
        const double D5 = DraftStrengthAtGap(5., 60., GT);
        const double D15 = DraftStrengthAtGap(15., 60., GT);
        const double D60 = DraftStrengthAtGap(60., 60., GT);
        const double Slow = DraftStrengthAtGap(10., 10., GT);
        const double Fast = DraftStrengthAtGap(10., 80., GT);
        Print(TEXT("draft"), FString::Printf(TEXT("strength gap0=%.4f gap5=%.4f gap15=%.4f gap60=%.4f gap10_slow=%.4f gap10_fast=%.4f"),
            D0, D5, D15, D60, Slow, Fast));
        TestTrue(TEXT("Wake strength is full at zero gap and decays monotonically"),
            D0 == 1. && D0 > D5 && D5 > D15 && D15 > D60 && D60 >= 0.);
        TestTrue(TEXT("Faster cars carry a longer wake"), Fast > Slow);
        TestTrue(TEXT("Production map has no drafting"), DraftStrengthAtGap(0., 60., Prod) == 0.);
        double PreviousDrag = 1.e9, PreviousDown = 1.e9;
        for (double Draft : {0., .25, .5, .75, 1.})
        {
            FAeroState S = Ref;
            S.DraftFactor = Draft;
            const FAeroOutput O = Evaluate(S, GT);
            TestTrue(TEXT("Drafting reduces drag monotonically"), O.DragN < PreviousDrag);
            TestTrue(TEXT("Drafting reduces downforce monotonically"), O.DownforceN <= PreviousDown + 1.e-9);
            PreviousDrag = O.DragN;
            PreviousDown = O.DownforceN;
        }
        FAeroState Drafted = Ref;
        Drafted.DraftFactor = .8;
        TestTrue(TEXT("Drafting leaves production drag unchanged"),
            FMath::Abs(Evaluate(Drafted, Prod).DragN - Evaluate(Ref, Prod).DragN) < 1.e-9);
    }

    // ---- 5. Repeatability and top-speed reference --------------------------
    {
        const double VPeak = 361.773 / 3.6;
        const FAeroOutput A = Evaluate(LevelState(VPeak, Prod), Prod);
        const FAeroOutput B = Evaluate(LevelState(VPeak, Prod), Prod);
        Print(TEXT("peak"), FString::Printf(TEXT("speed_kph=361.773 drag_N=%.3f downforce_N=%.3f front_N=%.3f rear_N=%.3f"),
            A.DragN, A.DownforceN, A.FrontDownN, A.RearDownN));
        TestTrue(TEXT("Top-speed drag is unchanged from production"), FMath::Abs(A.DragN - TourUltra::Drag(VPeak)) < 1.e-9);
        TestTrue(TEXT("Repeated evaluation is identical"), A.DragN == B.DragN && A.DownforceN == B.DownforceN
            && A.CopFromFrontM == B.CopFromFrontM && A.YawMomentNm == B.YawMomentNm);
        TestTrue(TEXT("Top-speed downforce is ~2969 N"), A.DownforceN > 2900. && A.DownforceN < 3050.);
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAeroGt3WakeTest, "UnrealTour.Drive.AeroGt3Wake",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAeroGt3WakeTest::RunTest(const FString&)
{
    using namespace TourAero;
    using namespace TourAeroTest;
    const FAeroMap GT3 = FAeroMap::GT3Race();
    const FAeroMap SU7 = FAeroMap::GTRoadCar();
    const FAeroMap Prod = FAeroMap::Production();

    // ---- 1. Named FIA GT3 wake & dirty-air constants (Item 327 Wave 2) -----
    TestTrue(TEXT("GT3 named wake constants match AI 4.1 Wave 2 engineering contract"),
        FMath::IsNearlyEqual(Gt3DraftingStrength, 0.40, 1e-12)
        && FMath::IsNearlyEqual(Gt3DraftingDecayM, 38.0, 1e-12)
        && FMath::IsNearlyEqual(Gt3DraftingTaperStartM, 78.0, 1e-12)
        && FMath::IsNearlyEqual(Gt3DraftingMaxRangeM, 95.0, 1e-12)
        && FMath::IsNearlyEqual(Gt3DraftingFrontDownforceLoss, 0.14, 1e-12)
        && FMath::IsNearlyEqual(Gt3DraftingRearDownforceLoss, 0.06, 1e-12)
        && FMath::IsNearlyEqual(Gt3WakeBaseMarginM, 0.25, 1e-12)
        && FMath::IsNearlyEqual(Gt3WakeSpreadRate, 0.028, 1e-12)
        && FMath::IsNearlyEqual(Gt3WakeMaxHalfWidthM, 3.20, 1e-12)
        && FMath::IsNearlyEqual(DraftDecayMinM, 0.1, 1e-12)
        && FMath::IsNearlyEqual(DraftDecaySpeedOffset, 0.4, 1e-12)
        && FMath::IsNearlyEqual(DraftDecaySpeedRefMps, 50.0, 1e-12)
        && FMath::IsNearlyEqual(DraftDecaySpeedScaleMin, 0.5, 1e-12)
        && FMath::IsNearlyEqual(DraftDecaySpeedScaleMax, 2.5, 1e-12)
        && FMath::IsNearlyEqual(DraftDownforceMinFactor, 0.2, 1e-12));

    TestTrue(TEXT("FAeroMap::GT3Race carries calibrated 95 m wake and asymmetric dirty-air fields"),
        GT3.DraftingStrength == Gt3DraftingStrength
        && GT3.DraftingDecayM == Gt3DraftingDecayM
        && GT3.DraftingTaperStartM == Gt3DraftingTaperStartM
        && GT3.DraftingMaxRangeM == Gt3DraftingMaxRangeM
        && GT3.DraftingFrontDownforceLoss == Gt3DraftingFrontDownforceLoss
        && GT3.DraftingRearDownforceLoss == Gt3DraftingRearDownforceLoss);

    TestTrue(TEXT("SU7 GTRoadCar carries aligned 95 m wake parameters with isotropic per-axle sentinels; Production keeps all <= 0 sentinels"),
        FMath::IsNearlyEqual(SU7.DraftingStrength, Su7DraftingStrength, 1e-12)
        && FMath::IsNearlyEqual(SU7.DraftingDecayM, Su7DraftingDecayM, 1e-12)
        && FMath::IsNearlyEqual(SU7.DraftingTaperStartM, Su7DraftingTaperStartM, 1e-12)
        && FMath::IsNearlyEqual(SU7.DraftingMaxRangeM, Su7DraftingMaxRangeM, 1e-12)
        && SU7.DraftingFrontDownforceLoss <= 0. && SU7.DraftingRearDownforceLoss <= 0.
        && Prod.DraftingMaxRangeM <= 0. && Prod.DraftingFrontDownforceLoss <= 0. && Prod.DraftingRearDownforceLoss <= 0.);

    // ---- 2. GT3 95 m wake envelope: monotonicity, C^1 taper & bands --------
    const double V225 = 225. / 3.6; // 62.5 m/s typical GT3 mid-straight speed
    const double V250 = 250. / 3.6; // 69.44 m/s typical GT3 end-of-straight speed
    {
        double Prev225 = 1.1;
        double Prev250 = 1.1;
        bool bMonotonic = true;
        for (int32 Step = 0; Step <= 190; ++Step)
        {
            const double GapM = Step * 0.5;
            const double W225 = DraftStrengthAtGap(GapM, V225, GT3);
            const double W250 = DraftStrengthAtGap(GapM, V250, GT3);
            if (!FMath::IsFinite(W225) || !FMath::IsFinite(W250)
                || W225 < 0. || W225 > 1. || W250 < 0. || W250 > 1.
                || W225 > Prev225 + 1e-12 || W250 > Prev250 + 1e-12)
            {
                bMonotonic = false;
                break;
            }
            if (GapM < Gt3DraftingMaxRangeM && (W225 >= Prev225 || W250 >= Prev250))
            {
                bMonotonic = false;
                break;
            }
            Prev225 = W225;
            Prev250 = W250;
        }
        TestTrue(TEXT("GT3 DraftStrengthAtGap is strictly monotonically decreasing on [0, 95 m]"), bMonotonic);

        // Hard physical zero cutoff at >= 95.0 m (measurable tow persists at 70-85 m).
        TestTrue(TEXT("GT3 wake persists cleanly at 70-85 m and is strictly 0.0 at >= 95.0 m"),
            DraftStrengthAtGap(70.0, V250, GT3) > 0.25
            && DraftStrengthAtGap(85.0, V250, GT3) > 0.10
            && DraftStrengthAtGap(95.0, V250, GT3) == 0.0
            && DraftStrengthAtGap(95.001, V250, GT3) == 0.0
            && DraftStrengthAtGap(110.0, V250, GT3) == 0.0
            && DraftStrengthAtGap(150.0, V250, GT3) == 0.0);

        // C^1 continuity at TaperStart (78.0 m) and MaxRange (95.0 m).
        const double Eps = 1.e-4;
        const double At78 = DraftStrengthAtGap(78.0, V225, GT3);
        const double SlopeLeft78 = (At78 - DraftStrengthAtGap(78.0 - Eps, V225, GT3)) / Eps;
        const double SlopeRight78 = (DraftStrengthAtGap(78.0 + Eps, V225, GT3) - At78) / Eps;
        const double SlopeLeft95 = (DraftStrengthAtGap(95.0, V225, GT3) - DraftStrengthAtGap(95.0 - Eps, V225, GT3)) / Eps;
        TestTrue(TEXT("GT3 wake is C^1 smooth across 78 m cosine taper junction and 95 m cutoff"),
            FMath::Abs(SlopeRight78 - SlopeLeft78) < 1.e-3 && FMath::Abs(SlopeLeft95) < 1.e-4);

        // Physical GT3 CdA reduction bands: ~34-40% at <=10 m, ~24-30% at 25 m,
        // ~17-22% at 45 m, ~12-16% at 65 m, ~4-9% at 85 m, and 0.000% at >=95 m.
        const double CdaRed0 = GT3.DraftingStrength * DraftStrengthAtGap(0.0, V225, GT3);
        const double CdaRed5 = GT3.DraftingStrength * DraftStrengthAtGap(5.0, V225, GT3);
        const double CdaRed10 = GT3.DraftingStrength * DraftStrengthAtGap(10.0, V225, GT3);
        const double CdaRed25 = GT3.DraftingStrength * DraftStrengthAtGap(25.0, V225, GT3);
        const double CdaRed45 = GT3.DraftingStrength * DraftStrengthAtGap(45.0, V225, GT3);
        const double CdaRed65 = GT3.DraftingStrength * DraftStrengthAtGap(65.0, V225, GT3);
        const double CdaRed85 = GT3.DraftingStrength * DraftStrengthAtGap(85.0, V225, GT3);
        const double CdaRed95 = GT3.DraftingStrength * DraftStrengthAtGap(95.0, V225, GT3);
        Print(TEXT("gt3_wake"), FString::Printf(
            TEXT("v225kph cda_red: 0m=%.2f%% 5m=%.2f%% 10m=%.2f%% 25m=%.2f%% 45m=%.2f%% 65m=%.2f%% 85m=%.2f%% 95m=%.4f%%"),
            100. * CdaRed0, 100. * CdaRed5, 100. * CdaRed10, 100. * CdaRed25,
            100. * CdaRed45, 100. * CdaRed65, 100. * CdaRed85, 100. * CdaRed95));
        TestTrue(TEXT("GT3 CdA reduction at <=10 m is ~33-40% (40.0% at 0 m, ~36.9% at 5 m, ~34.1% at 10 m)"),
            FMath::IsNearlyEqual(CdaRed0, 0.40, 1e-12)
            && CdaRed5 >= 0.35 && CdaRed5 <= 0.40
            && CdaRed10 >= 0.33 && CdaRed10 <= 0.40);
        TestTrue(TEXT("GT3 CdA reduction at 25 m is in 24-30% band"), CdaRed25 >= 0.24 && CdaRed25 <= 0.30);
        TestTrue(TEXT("GT3 CdA reduction at 45 m is in 17-22% band"), CdaRed45 >= 0.17 && CdaRed45 <= 0.22);
        TestTrue(TEXT("GT3 CdA reduction at 65 m is in 12-16% band"), CdaRed65 >= 0.12 && CdaRed65 <= 0.16);
        TestTrue(TEXT("GT3 CdA reduction at 85 m is in 4-9% band"), CdaRed85 >= 0.04 && CdaRed85 <= 0.09);
        TestTrue(TEXT("GT3 CdA reduction at 95 m is strictly 0.0"), CdaRed95 == 0.0);

        // Speed-scale bounds and non-finite guards.
        const double LowSpd1 = DraftStrengthAtGap(20.0, 0.0, GT3);
        const double LowSpd2 = DraftStrengthAtGap(20.0, 5.0, GT3); // both clamp to DraftDecaySpeedScaleMin (0.5)
        const double HighSpd1 = DraftStrengthAtGap(20.0, 105.0, GT3);
        const double HighSpd2 = DraftStrengthAtGap(20.0, 200.0, GT3); // both clamp to DraftDecaySpeedScaleMax (2.5)
        FAeroMap MinDecayMap = GT3;
        MinDecayMap.DraftingDecayM = 0.01; // clamps to DraftDecayMinM (0.1)
        TestTrue(TEXT("DraftStrengthAtGap clamps speed scale and decay length safely"),
            LowSpd1 == LowSpd2 && HighSpd1 == HighSpd2 && HighSpd1 > LowSpd1
            && FMath::IsFinite(DraftStrengthAtGap(1.0, V225, MinDecayMap))
            && DraftStrengthAtGap(std::numeric_limits<double>::quiet_NaN(), V225, GT3) == 0.0
            && DraftStrengthAtGap(10.0, std::numeric_limits<double>::infinity(), GT3) == 0.0
            && DraftStrengthAtGap(-5.0, V225, GT3) == 1.0);
    }

    // ---- 3. Lateral wake half-width geometry helper ------------------------
    {
        const double Gt3WidthM = 2.05; // Huracan GT3 EVO2 width
        const double W0 = WakeHalfWidthM(0.0, Gt3WidthM);
        const double W25 = WakeHalfWidthM(25.0, Gt3WidthM);
        const double W50 = WakeHalfWidthM(50.0, Gt3WidthM);
        const double W70 = WakeHalfWidthM(70.0, Gt3WidthM);
        const double W120 = WakeHalfWidthM(120.0, Gt3WidthM);
        Print(TEXT("gt3_wake_width"), FString::Printf(
            TEXT("W_lead=2.05m w0=%.3fm w25=%.3fm w50=%.3fm w70=%.3fm w120=%.3fm"),
            W0, W25, W50, W70, W120));
        TestTrue(TEXT("WakeHalfWidthM matches 0.5*W_lead + 0.25 + 0.028*d capped at 3.20 m"),
            FMath::IsNearlyEqual(W0, 1.275, 1e-12)
            && FMath::IsNearlyEqual(W25, 1.975, 1e-12)
            && FMath::IsNearlyEqual(W50, 2.675, 1e-12)
            && FMath::IsNearlyEqual(W70, Gt3WakeMaxHalfWidthM, 1e-12)
            && W120 == Gt3WakeMaxHalfWidthM
            && WakeHalfWidthM(-10.0, Gt3WidthM) == W0
            && WakeHalfWidthM(std::numeric_limits<double>::quiet_NaN(), Gt3WidthM) == 0.0);
    }

    // ---- 4. Asymmetric GT3 dirty-air downforce washout (-14% F / -6% R) ----
    {
        const FAeroState CleanState = LevelState(V250, GT3);
        const FAeroOutput Clean = Evaluate(CleanState, GT3);
        FAeroState FullDraftState = CleanState;
        FullDraftState.DraftFactor = 1.0;
        const FAeroOutput Dirty = Evaluate(FullDraftState, GT3);

        const double FrontRatio = Dirty.FrontDownN / Clean.FrontDownN;
        const double RearRatio = Dirty.RearDownN / Clean.RearDownN;
        const double TotalRatio = Dirty.DownforceN / Clean.DownforceN;
        const double ExpectedTotalRatio = GT3.FrontBalance * (1. - Gt3DraftingFrontDownforceLoss)
            + (1. - GT3.FrontBalance) * (1. - Gt3DraftingRearDownforceLoss);
        const double ExpectedFrontBal = (GT3.FrontBalance * (1. - Gt3DraftingFrontDownforceLoss)) / ExpectedTotalRatio;
        const double BalanceShift = Dirty.FrontBalanceEff - Clean.FrontBalanceEff;
        Print(TEXT("gt3_dirty_air"), FString::Printf(
            TEXT("front=%.4f rear=%.4f total=%.4f bal=%.4f->%.4f (shift=%+.4f) cop=%.4f->%.4fm"),
            FrontRatio, RearRatio, TotalRatio, Clean.FrontBalanceEff, Dirty.FrontBalanceEff,
            BalanceShift, Clean.CopFromFrontM, Dirty.CopFromFrontM));

        TestTrue(TEXT("GT3 full dirty air reduces front downforce by exact 14% and rear by exact 6% (~9.12% net)"),
            FMath::IsNearlyEqual(Dirty.DraftFrontDownforceFactor, 0.86, 1e-12)
            && FMath::IsNearlyEqual(Dirty.DraftRearDownforceFactor, 0.94, 1e-12)
            && FMath::IsNearlyEqual(FrontRatio, 0.86, 1e-12)
            && FMath::IsNearlyEqual(RearRatio, 0.94, 1e-12)
            && FMath::IsNearlyEqual(TotalRatio, ExpectedTotalRatio, 1e-12));
        TestTrue(TEXT("GT3 dirty air shifts aero balance rearward (~2.1%) and moves CP behind CG"),
            FMath::IsNearlyEqual(Dirty.FrontBalanceEff, ExpectedFrontBal, 1e-12)
            && BalanceShift < -0.015 && BalanceShift > -0.028
            && Dirty.CopFromFrontM > Clean.CopFromFrontM + 0.045
            && Dirty.CpBehindCgM > Clean.CpBehindCgM + 0.045);

        // Monotonic rearward aero balance shift as DraftFactor sweeps 0 -> 1.
        double PrevBal = 1.0;
        for (double D : {0.0, 0.25, 0.5, 0.75, 1.0})
        {
            FAeroState S = CleanState;
            S.DraftFactor = D;
            const FAeroOutput O = Evaluate(S, GT3);
            TestTrue(TEXT("GT3 front aero balance shifts strictly rearward with increasing draft"),
                O.FrontBalanceEff < PrevBal);
            PrevBal = O.FrontBalanceEff;
        }

        // Partial-sentinel override and DraftDownforceMinFactor floor clamp.
        FAeroMap PartialFrontOnly = GT3;
        PartialFrontOnly.DraftingRearDownforceLoss = -1.0; // falls back to scalar 0.14
        const FAeroOutput Pfo = Evaluate(FullDraftState, PartialFrontOnly);
        TestTrue(TEXT("Partial per-axle sentinel falls back to scalar DraftingDownforceLoss on unset axle"),
            FMath::IsNearlyEqual(Pfo.DraftFrontDownforceFactor, 0.86, 1e-12)
            && FMath::IsNearlyEqual(Pfo.DraftRearDownforceFactor, 1.0 - PartialFrontOnly.DraftingDownforceLoss, 1e-12));

        FAeroMap ExtremeLoss = GT3;
        ExtremeLoss.DraftingFrontDownforceLoss = 0.95;
        const FAeroOutput Ext = Evaluate(FullDraftState, ExtremeLoss);
        TestTrue(TEXT("Dirty-air downforce factor respects DraftDownforceMinFactor floor"),
            FMath::IsNearlyEqual(Ext.DraftFrontDownforceFactor, DraftDownforceMinFactor, 1e-12));
    }

    // ---- 5. 100% bit-identity: free air (Draft==0) & non-GT3 sentinel ------
    {
        auto OutputsBitEqual = [](const FAeroOutput& A, const FAeroOutput& B) -> bool
        {
            return A.DragN == B.DragN && A.BaseDragN == B.BaseDragN
                && A.YawDragN == B.YawDragN && A.CoolingDragN == B.CoolingDragN
                && A.DownforceN == B.DownforceN && A.FrontDownN == B.FrontDownN && A.RearDownN == B.RearDownN
                && A.LeftDownN == B.LeftDownN && A.RightDownN == B.RightDownN
                && A.FrontLeftDownN == B.FrontLeftDownN && A.FrontRightDownN == B.FrontRightDownN
                && A.RearLeftDownN == B.RearLeftDownN && A.RearRightDownN == B.RearRightDownN
                && A.CopFromFrontM == B.CopFromFrontM && A.CpBehindCgM == B.CpBehindCgM
                && A.FrontBalanceEff == B.FrontBalanceEff && A.SideForceN == B.SideForceN
                && A.YawMomentNm == B.YawMomentNm && A.PitchMomentNm == B.PitchMomentNm
                && A.RollMomentNm == B.RollMomentNm && A.DraftDragFactor == B.DraftDragFactor
                && A.CdAEffective == B.CdAEffective;
        };

        // Free-air (DraftFactor == 0.0) on GT3 matches legacy isotropic map bit-for-bit.
        FAeroMap Gt3Legacy = GT3;
        Gt3Legacy.DraftingFrontDownforceLoss = -1.0;
        Gt3Legacy.DraftingRearDownforceLoss = -1.0;
        Gt3Legacy.DraftingMaxRangeM = 0.0;
        Gt3Legacy.DraftingTaperStartM = 0.0;
        FAeroState FreeAir = LevelState(V250, GT3);
        FreeAir.PitchRad = -0.02;
        FreeAir.RollRad = 0.025;
        FreeAir.YawRad = 0.08;
        FreeAir.YawRateRadS = 0.45;
        FreeAir.RideHeightFrontM = 0.085;
        FreeAir.RideHeightRearM = 0.105;
        FreeAir.DraftFactor = 0.0;
        const FAeroOutput Gt3FreeNew = Evaluate(FreeAir, GT3);
        const FAeroOutput Gt3FreeOld = Evaluate(FreeAir, Gt3Legacy);
        TestTrue(TEXT("GT3 free-air (DraftFactor=0) evaluation is 100% bit-identical"),
            OutputsBitEqual(Gt3FreeNew, Gt3FreeOld));

        // SU7 (GTRoadCar) sentinel fallback keeps Evaluate() and DraftStrengthAtGap() 100% bit-identical.
        for (double D : {0.0, 0.35, 0.70, 1.0})
        {
            FAeroState Su7State = LevelState(V250, SU7);
            Su7State.PitchRad = 0.015;
            Su7State.RollRad = -0.02;
            Su7State.YawRad = 0.06;
            Su7State.DraftFactor = D;
            const FAeroOutput Su7Out = Evaluate(Su7State, SU7);
            const double ExpectedDraftDown = FMath::Clamp(1. - SU7.DraftingDownforceLoss * D, DraftDownforceMinFactor, 1.);
            TestTrue(TEXT("SU7 sentinel fallback keeps isotropic front/rear dirty-air factors identical"),
                Su7Out.DraftFrontDownforceFactor == ExpectedDraftDown
                && Su7Out.DraftRearDownforceFactor == ExpectedDraftDown);
            FAeroState Su7Level = LevelState(V250, SU7);
            Su7Level.DraftFactor = D;
            TestTrue(TEXT("SU7 aero balance is unchanged by isotropic drafting"),
                Evaluate(Su7Level, SU7).FrontBalanceEff == SU7.FrontBalance);
        }
        // SU7 (GTRoadCar) aligned 95 m wake envelope (Item 351 Wave 2): C^1 taper over [74, 95 m] -> 0.0 at >= 95 m,
        // while an explicit legacy unbounded sentinel map (DraftingMaxRangeM <= 0) keeps exact exponential fallback.
        const double Su7Decay = SU7.DraftingDecayM * FMath::Clamp(0.4 + 60.0 / 50.0, 0.5, 2.5);
        const double Su7At60 = FMath::Exp(-60.0 / Su7Decay);
        TestTrue(TEXT("SU7 DraftStrengthAtGap follows aligned 36 m decay, 74-95 m C^1 taper, and hard 0.0 at >= 95 m"),
            FMath::IsNearlyEqual(DraftStrengthAtGap(60.0, 60.0, SU7), Su7At60, 1e-12)
            && DraftStrengthAtGap(75.0, 60.0, SU7) > 0.1
            && DraftStrengthAtGap(75.0, 60.0, SU7) < FMath::Exp(-75.0 / Su7Decay)
            && DraftStrengthAtGap(95.0, 60.0, SU7) == 0.0);
        FAeroMap LegacyUnbounded = SU7;
        LegacyUnbounded.DraftingMaxRangeM = 0.0;
        LegacyUnbounded.DraftingTaperStartM = 0.0;
        const double Legacy75 = FMath::Exp(-75.0 / Su7Decay);
        TestTrue(TEXT("Legacy DraftingMaxRangeM <= 0 sentinel fallback remains bit-identical with no cutoff"),
            DraftStrengthAtGap(75.0, 60.0, LegacyUnbounded) == Legacy75 && Legacy75 > 0.1);
    }

    // ---- 6. Aero equilibrium & FForceLedger integrity under dirty air ------
    {
        for (double D : {0.0, 0.65, 1.0})
        {
            FAeroState S = LevelState(V250, GT3);
            S.PitchRad = -0.018;
            S.RollRad = 0.022;
            S.YawRad = 0.07;
            S.YawRateRadS = 0.35;
            S.DraftFactor = D;
            const FAeroOutput O = Evaluate(S, GT3);
            const double CornerSum = O.FrontLeftDownN + O.FrontRightDownN + O.RearLeftDownN + O.RearRightDownN;
            const double FrontArm = GT3.CgFromFrontAxleM;
            const double RearArm = GT3.WheelbaseM - GT3.CgFromFrontAxleM;
            const double ExpectedPitchNm = O.RearDownN * RearArm - O.FrontDownN * FrontArm;
            const double ExpectedRollNm = 0.5 * GT3.TrackM * (O.RightDownN - O.LeftDownN);
            TestTrue(TEXT("Aero equilibrium identities hold exactly under asymmetric dirty air"),
                FMath::Abs((O.FrontDownN + O.RearDownN) - O.DownforceN) < 1e-9
                && FMath::Abs(CornerSum - O.DownforceN) < 1e-9
                && FMath::Abs(O.PitchMomentNm - ExpectedPitchNm) < 1e-6
                && FMath::Abs(O.RollMomentNm - ExpectedRollNm) < 1e-6);
        }

        // Full TourContact::Solve FForceLedger validation with GT3 AeroDraft = 0.0, 0.5, 1.0.
        const TourUltra::FVehicleProfile Gt3Prof = TourVehicleRegistry::MakeProfile(
            TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3));
        auto Flat = [](FVector, double& Beyond) { Beyond = -1.; return 0.; };
        auto RunGt3LedgerStep = [&](double Draft, TourContact::FResult& OutRes)
        {
            TourUltra::FVehicleState VS;
            VS.ApplyProfile(Gt3Prof);
            VS.bManualShiftMode = true;
            VS.Gear = 5;
            VS.PendingGear = 5;
            VS.ClutchEngagement = 1.;
            VS.EngineRpm = 7600.;
            TourContact::FBody B;
            B.X = FVector(0., 0., .50);
            B.V = FVector(240. / 3.6, 0., 0.);
            B.W = FVector::ZeroVector;
            B.R = FQuat::Identity;
            B.Moment = FVector(472.3, 2331.3, 2725.7);
            B.Gravity = -TourUltra::FSpec::Gravity;
            B.MassKg = Gt3Prof.MassKg;
            TourUltra::FBattery Pack;
            TourContact::FControls C;
            C.Pedal = 1.0;
            C.AeroDraft = Draft;
            TourContact::Solve(B, C, Pack, 1. / 60., 16, Flat,
                [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
                OutRes, &VS);
        };

        TourContact::FResult ResClean, ResMid, ResFull;
        RunGt3LedgerStep(0.0, ResClean);
        RunGt3LedgerStep(0.5, ResMid);
        RunGt3LedgerStep(1.0, ResFull);
        const double FrontShareClean = (ResClean.Power.AeroWheelDownN[0] + ResClean.Power.AeroWheelDownN[1])
            / FMath::Max(1.0, ResClean.Power.DownN);
        const double FrontShareFull = (ResFull.Power.AeroWheelDownN[0] + ResFull.Power.AeroWheelDownN[1])
            / FMath::Max(1.0, ResFull.Power.DownN);
        Print(TEXT("gt3_ledger"), FString::Printf(
            TEXT("clean: drag=%.1fN down=%.1fN fshare=%.4f valid=%d | full: drag=%.1fN down=%.1fN fshare=%.4f valid=%d"),
            ResClean.Power.DragN, ResClean.Power.DownN, FrontShareClean, int32(ResClean.Ledger.Validate()),
            ResFull.Power.DragN, ResFull.Power.DownN, FrontShareFull, int32(ResFull.Ledger.Validate())));
        TestTrue(TEXT("FForceLedger validates with exact aero closure across GT3 clean/mid/full dirty air"),
            ResClean.Ledger.Validate() && ResMid.Ledger.Validate() && ResFull.Ledger.Validate()
            && FMath::Abs(ResClean.Ledger.AeroDownforce.Size() - ResClean.Ledger.DownforceN) < 1e-4
            && FMath::Abs(ResFull.Ledger.AeroDownforce.Size() - ResFull.Ledger.DownforceN) < 1e-4
            && ResFull.Power.DragN < ResMid.Power.DragN && ResMid.Power.DragN < ResClean.Power.DragN
            && FrontShareFull < FrontShareClean - 0.012);
    }

    return true;
}
#endif
