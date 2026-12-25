#include "TourMode.h"
#include "Mode/TourModeInternal.h"
#include "Track/CircuitLayout.h"
#include "Track/TourTrack.h"
#include "Misc/AutomationTest.h"

#if WITH_DEV_AUTOMATION_TESTS
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourChecks, "UnrealTour.Drive.GripAndTiming", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourChecks::RunTest(const FString&)
{
    using namespace TourDrive;
    TestTrue(TEXT("Airborne tires have no grip"), ContactForce(0, 500, 1, true).IsZero());
    const auto Mixed = ContactForce(3200, 4500, .1, true);
    TestTrue(TEXT("Combined forces stay within grip"), Mixed.Size() <= 4288.001 && Mixed.Y < 0);
    TestTrue(TEXT("Grass reduces grip"), ContactForce(3200, 5000, 0, false).Size() < Mixed.Size());
    TArray<FVector> Samples;
    ATourTrack::BuildCenterline(Samples);
    FRoute R;
    R.Init(Samples, ATourTrack::HalfWidth);
    TestTrue(TEXT("Grid on route"), R.At(0).Equals(FVector2D(TourModeInternal::GridOrigin), .1));
    TestTrue(TEXT("Start is tangent to +X"), R.Project(FVector2D(TourModeInternal::GridOrigin)).Tangent.X > .999);
    TestTrue(TEXT("A tire can touch runoff independently"),
        R.Project(FVector2D(TourModeInternal::GridOrigin) + FVector2D(0, R.HalfWidth + 2), 0).Distance > R.HalfWidth);
    TestTrue(TEXT("Remainder wraps to last segment"), R.At(-50).Equals(R.At(R.Length - 50), .01));
    FLap L;
    L.Advance(.04, R.Length - 75, R.Length, true);
    L.Advance(.04, 15, R.Length, true);
    TestEqual(TEXT("Reversing over grid gives no lap"), L.Count, 0);
    L.ResetRun();
    const int32 N = Samples.Num();
    for (int32 Lap = 0; Lap < 2; ++Lap)
    {
        for (int32 I = 1; I <= N; ++I)
        {
            const FVector2D P(Samples[I % N]);
            const auto OnRoute = R.Project(P);
            if (OnRoute.Distance > .1 || !OnRoute.Point.Equals(P, .1))
            {
                AddError(TEXT("Route projection left the centerline"));
                return false;
            }
            L.Advance(.1, OnRoute.Along, R.Length, Lap != 0 || I != N / 2);
        }
        TestEqual(TEXT("Invalid lap then clean lap"), L.Count, Lap);
    }
    TestTrue(TEXT("Accurate lap time"), FMath::IsNearlyEqual(L.Best, .1 * N, .001));
    L.ResetRun();
    L.Advance(.01, R.Length * .25, R.Length, true);
    TestFalse(TEXT("Jumping ahead invalidates the lap"), L.bValid);
    TestTrue(TEXT("Restart retains the best lap"), L.Best > 0.);
    L.ResetRun();
    L.Advance(.10, 0., R.Length, true);
    L.Advance(.01, 500., R.Length, true);
    TestTrue(TEXT("50 m/s after a long frame stays valid"), L.bValid);
    L.Advance(.10, 1000., R.Length, true);
    TestFalse(TEXT("A long next frame cannot excuse a teleport"), L.bValid);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTrackLimitsTest, "UnrealTour.Drive.TrackLimits",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourTrackLimitsTest::RunTest(const FString&)
{
    using namespace TourDrive;
    TArray<FVector> Samples;
    ATourTrack::BuildCenterline(Samples);
    FRoute R;
    R.Init(Samples, ATourTrack::HalfWidth);
    const TourCircuit::FLayout Course;

    auto EvalCar = [&](FTrackLimits& Limits, double Dt, double Station, double LatOffsetCm)
    {
        const int32 EdgeIdx = Course.Sample(Station);
        const FVector Center = Course.At(EdgeIdx);
        const FVector Fwd = Course.Along(EdgeIdx);
        const FVector Right = Course.Right(EdgeIdx);
        const FVector2D Pos2D(Center.X + Right.X * LatOffsetCm, Center.Y + Right.Y * LatOffsetCm);
        const FVector2D Fwd2D = FVector2D(Fwd.X, Fwd.Y).GetSafeNormal();
        const FVector2D Right2D(-Fwd2D.Y, Fwd2D.X);
        constexpr double Front = 138., Rear = 132., HalfTrack = 92.;
        const double LongOff[4] = {Front, Front, -Rear, -Rear};
        const double LatOff[4] = {-HalfTrack, HalfTrack, -HalfTrack, HalfTrack};
        double Excess[4] = {};
        for (int32 I = 0; I < 4; ++I)
        {
            const FVector2D WPos = Pos2D + Fwd2D * LongOff[I] + Right2D * LatOff[I];
            const auto WP = R.Project(WPos, EdgeIdx);
            const double HalfW = TourCircuit::FLayout::Width(WP.Edge);
            const double Across = FVector2D::CrossProduct(WP.Tangent, WPos - WP.Point);
            const double Probe = Across >= 0. ? (HalfW + 51.5) : -(HalfW + 51.5);
            const bool bKerb = FTourChaseCamera::KerbAt(WP.Along, Probe, HalfW) > .05;
            const double Edge = HalfW + (bKerb ? FTrackLimits::KerbWidthCm : 0.) + FTrackLimits::TireTreadHalfCm;
            Excess[I] = WP.Distance - Edge;
        }
        return Limits.Update(Dt, Excess);
    };

    // 1. Normal driving on Hamilton Straight stays valid.
    FTrackLimits Limits;
    FLap Lap;
    Lap.ResetRun();
    const double StraightHalfW = TourCircuit::FLayout::Width(Course.Sample(10000.));
    TestTrue(TEXT("Centerline driving stays valid"), EvalCar(Limits, .05, 10000., 0.));
    // 2. Two wheels over the white line on a straight (inner 2 wheels still on asphalt) stays valid.
    TestTrue(TEXT("Two wheels over white line stays valid (FIA rule)"), EvalCar(Limits, .05, 10000., StraightHalfW));

    // 3. Drive smoothly from grid to Abbey (Bend 0) and ride the legal apex kerb:
    // car center is past asphalt HalfWidth, yet inner wheels remain on asphalt/kerb -> strictly legal!
    const auto& Bend = Course.Bends[0];
    const double ApexStation = (Bend.Entry + Bend.Exit) * .5;
    const double ApexHalfW = TourCircuit::FLayout::Width(Course.Sample(ApexStation));
    const double InsideSign = Bend.SignedAngle >= 0. ? 1. : -1.;
    for (double S = 200.; S < ApexStation; S += 200.)
        Lap.Advance(.05, S, R.Length, true);
    for (int32 K = 0; K < 10; ++K)
    {
        const bool Ok = EvalCar(Limits, .05, ApexStation, InsideSign * (ApexHalfW + 85.));
        TestTrue(TEXT("Riding legal painted kerb stays valid"), Ok);
        Lap.Advance(.05, ApexStation + K * 50., R.Length, Ok);
    }
    TestTrue(TEXT("Lap remains valid after kerb riding"), Lap.bValid);

    // 4. Brief <0.25s tiny 4-wheel graze does not falsely invalidate.
    Limits.Reset();
    const double SlightOut = StraightHalfW + 92. + FTrackLimits::TireTreadHalfCm + 25.; // all 4 wheels 25cm past white line
    TestTrue(TEXT("Single-frame 25cm graze absorbed by debounce"), EvalCar(Limits, .05, 12000., SlightOut));
    TestTrue(TEXT("Returning to asphalt resets debounce"), EvalCar(Limits, .05, 12100., 0.));

    // 5. Sustained >=0.25s 4-wheel off-track excursion invalidates the lap.
    Limits.Reset();
    bool SustainedOk = true;
    for (int32 K = 0; K < 6; ++K) SustainedOk = EvalCar(Limits, .05, 13000. + K * 40., SlightOut);
    TestFalse(TEXT("Sustained 4-wheel off-track triggers invalid"), SustainedOk);
    Lap.Advance(.05, 13300., R.Length, SustainedOk);
    TestFalse(TEXT("Lap marked invalid after sustained 4-wheel off-track"), Lap.bValid);

    // 6. Deep 4-wheel corner cut (>=1.0 m beyond limit) invalidates immediately.
    Limits.Reset();
    const double DeepCut = StraightHalfW + 92. + FTrackLimits::TireTreadHalfCm + 120.;
    TestFalse(TEXT("Deep 4-wheel corner cut invalidates immediately"), EvalCar(Limits, .01, 15000., DeepCut));

    // 7. Crossing Start/Finish resets cleanly so the next lap starts valid and counts cleanly.
    Limits.Reset();
    Lap.Advance(.05, R.Length - 150., R.Length, true);
    Lap.Advance(.05, 50., R.Length, true);
    TestTrue(TEXT("Crossing Start/Finish resets Lap.bValid for the next lap"), Lap.bValid);
    TestEqual(TEXT("Invalidated lap did not increment completed count"), Lap.Count, 0);
    // Complete a full clean lap after reset and confirm it is credited.
    for (int32 I = 1; I <= Samples.Num(); ++I)
    {
        const auto OnRoute = R.Project(FVector2D(Samples[I % Samples.Num()]));
        Lap.Advance(.1, OnRoute.Along, R.Length, true);
    }
    TestTrue(TEXT("Subsequent clean lap stays valid"), Lap.bValid);
    TestEqual(TEXT("Subsequent clean lap is credited"), Lap.Count, 1);
    return true;
}
#endif
