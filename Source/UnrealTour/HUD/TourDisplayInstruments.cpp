#include "TourDisplayInternal.h"

namespace TourUI
{
namespace
{
C ScaleAlpha(C Color, float Alpha)
{
    Color.A *= FMath::Clamp(Alpha, 0.f, 1.f);
    return Color;
}

C TireTempColor(double TempC, double OptLowC, double OptHighC)
{
    if (TempC < OptLowC) return ScaleAlpha(Ice, 0.88f);
    if (TempC <= OptHighC) return ScaleAlpha(Green, 0.88f);
    if (TempC < 120.0) return ScaleAlpha(Amber, 0.88f);
    return ScaleAlpha(Crimson, 0.88f);
}

C SampleRpmGradient(float Ratio)
{
    const float R = FMath::Clamp(Ratio, 0.f, 1.f);
    if (R <= 0.68f) return FMath::Lerp(Mist, Paper, R / 0.68f);
    if (R <= 0.84f) return FMath::Lerp(Paper, Amber, (R - 0.68f) / 0.16f);
    if (R <= 0.94f) return FMath::Lerp(Amber, Crimson, (R - 0.84f) / 0.10f);
    return Crimson;
}

FString FormatSignedDouble(double Value, int32 Decimals, const TCHAR* Suffix)
{
    if (!FMath::IsFinite(Value)) return FString::Printf(TEXT("--%s"), Suffix);
    const double Threshold = (Decimals == 1) ? 0.05 : 0.005;
    const double Clean = (FMath::Abs(Value) < Threshold) ? 0.0 : Value;
    if (Decimals == 1)
    {
        if (Clean > 0.0) return FString::Printf(TEXT("+%.1f%s"), Clean, Suffix);
        if (Clean < 0.0) return FString::Printf(TEXT("-%.1f%s"), -Clean, Suffix);
        return FString::Printf(TEXT("0.0%s"), Suffix);
    }
    if (Clean > 0.0) return FString::Printf(TEXT("+%.2f%s"), Clean, Suffix);
    if (Clean < 0.0) return FString::Printf(TEXT("-%.2f%s"), -Clean, Suffix);
    return FString::Printf(TEXT("+0.00%s"), Suffix);
}

void DrawAbsIcon(const FPanel& P, float Cx, float Cy, float K, ETourAidState State, float PulseAlpha)
{
    const bool bActive = (State == ETourAidState::Active);
    const bool bOff = (State == ETourAidState::Off);
    const C BaseInk = bActive ? Amber : (bOff ? Muted : Mist);
    const C IconInk = bActive ? ScaleAlpha(BaseInk, PulseAlpha) : BaseInk;

    if (bActive)
    {
        P.BoxF(Cx - 21.f * K, Cy - 16.f * K, 42.f * K, 32.f * K, ScaleAlpha(Amber, 0.08f * PulseAlpha), 16.f * K, 0);
        P.BoxF(Cx - 19.f * K, Cy - 14.f * K, 38.f * K, 28.f * K, ScaleAlpha(Amber, 0.20f * PulseAlpha), 14.f * K, 1);
    }

    // Center circle r=11 (36 segments), stroke 1.3.
    P.CircleStroke(Cx, Cy, 11.f * K, IconInk, 1.3f * K, 36, 2);

    // Side brake-shoe arcs: M-11 -10 A15 15 0 0 0 -11 10 and mirrored right arc (step <= 7.5 deg).
    constexpr int32 ArcSteps = 12;
    const float R = 15.f * K;
    const float ArcCenterShift = (FMath::Sqrt(15.f * 15.f - 10.f * 10.f) - 11.f) * K; // +0.18034 * K
    const float HalfSpan = FMath::Atan2(10.f, FMath::Sqrt(125.f));                     // ~41.81 deg
    {
        TArray<V> LeftArc;
        LeftArc.Reserve(ArcSteps + 1);
        const float Acx = Cx + ArcCenterShift;
        for (int32 I = 0; I <= ArcSteps; ++I)
        {
            const float A = UE_PI + HalfSpan - (2.f * HalfSpan * float(I) / float(ArcSteps));
            LeftArc.Add(V(Acx + R * FMath::Cos(A), Cy + R * FMath::Sin(A)));
        }
        P.Path(MoveTemp(LeftArc), IconInk, 1.5f * K, 2);
    }
    {
        TArray<V> RightArc;
        RightArc.Reserve(ArcSteps + 1);
        const float Acx = Cx - ArcCenterShift;
        for (int32 I = 0; I <= ArcSteps; ++I)
        {
            const float A = -HalfSpan + (2.f * HalfSpan * float(I) / float(ArcSteps));
            RightArc.Add(V(Acx + R * FMath::Cos(A), Cy + R * FMath::Sin(A)));
        }
        P.Path(MoveTemp(RightArc), IconInk, 1.5f * K, 2);
    }

    P.TextBaseline(Cx, Cy + 3.f * K, TEXT("ABS"), 9.f, IconInk, 0, "Bold", -0.35f, false, 3);

    if (bOff)
    {
        P.Path({V(Cx - 14.f * K, Cy + 12.f * K), V(Cx + 14.f * K, Cy - 12.f * K)}, Mist, 1.6f * K, 3);
    }
}

void DrawTcsIcon(const FPanel& P, float Cx, float Cy, float K, ETourAidState State, float PulseAlpha)
{
    const bool bActive = (State == ETourAidState::Active);
    const bool bOff = (State == ETourAidState::Off);
    const C BaseInk = bActive ? Ice : (bOff ? Muted : Mist);
    const C IconInk = bActive ? ScaleAlpha(BaseInk, PulseAlpha) : BaseInk;

    if (bActive)
    {
        P.BoxF(Cx - 21.f * K, Cy - 16.f * K, 42.f * K, 32.f * K, ScaleAlpha(Ice, 0.08f * PulseAlpha), 16.f * K, 0);
        P.BoxF(Cx - 19.f * K, Cy - 14.f * K, 38.f * K, 28.f * K, ScaleAlpha(Ice, 0.20f * PulseAlpha), 14.f * K, 1);
    }

    auto Pt = [&](float X, float Y) { return V(Cx + X * K, Cy + Y * K); };
    // Car silhouette: M-10 1 V-4 L-7 -6 L-5 -10 H5 L7 -6 L10 -4 V1 Z
    P.Path({Pt(-10, 1), Pt(-10, -4), Pt(-7, -6), Pt(-5, -10), Pt(5, -10), Pt(7, -6), Pt(10, -4), Pt(10, 1), Pt(-10, 1)}, IconInk, 1.5f * K, 2);
    // Windshield & headlights: M-7 -5 H7, M-8 -2 H-5, M5 -2 H8
    P.Path({Pt(-7, -5), Pt(7, -5)}, IconInk, 1.5f * K, 2);
    P.Path({Pt(-8, -2), Pt(-5, -2)}, IconInk, 1.5f * K, 2);
    P.Path({Pt(5, -2), Pt(8, -2)}, IconInk, 1.5f * K, 2);
    // Twin skid marks: M-6 3 L-10 6 L-5 8 L-9 11 and M7 3 L3 6 L8 8 L4 11
    P.Path({Pt(-6, 3), Pt(-10, 6), Pt(-5, 8), Pt(-9, 11)}, IconInk, 1.5f * K, 2);
    P.Path({Pt(7, 3), Pt(3, 6), Pt(8, 8), Pt(4, 11)}, IconInk, 1.5f * K, 2);

    if (bOff)
    {
        P.Path({Pt(-14, 12), Pt(14, -12)}, Mist, 1.6f * K, 3);
    }
}
}

FString Clock(double Seconds)
{
    const int Ms=FMath::RoundToInt(Seconds*1000.);
    return FString::Printf(TEXT("%d:%02d.%03d"),Ms/60000,Ms/1000%60,Ms%1000);
}

void FPanel::DrawLapTimerAndAlerts(const ATourDriver* View) const
{
    const auto& Lap=View->Lap;
    const auto& Data=View->Instruments;
    const bool Bad=!Lap.bValid && Lap.Elapsed>0.;
    GlassBox(1190,39,362,109,Glass,17);
    Text(1213,77,TEXT("LAP TIME"),12,Lime,99);
    Text(1418,76,Clock(Lap.Elapsed),28,Bad?Amber:Paper,210,true,"BoldItalic");
    Text(1213,122,TEXT("BEST"),11,Mist,56);
    Text(1270,122,Lap.Best>0?Clock(Lap.Best):FString(TEXT("--:--.---")),13,Paper,106);
    Text(1390,122,Data.Delta?FString::Printf(TEXT("%+.3f"),Data.Delta.GetValue()):TEXT("SPLIT  —"),13,Data.Delta.Get(0.)>0?Amber:Lime,140);
    if (Bad || View->bWrongWay || View->bRecovering)
    {
        Box(TourHudLayout::AlertBannerX,TourHudLayout::AlertBannerY,TourHudLayout::AlertBannerW,TourHudLayout::AlertBannerH,Amber,22);
        Text(TourHudLayout::AlertBannerX+TourHudLayout::AlertBannerW*.5f,TourHudLayout::AlertBannerY+TourHudLayout::AlertBannerH*.5f,
            View->bWrongWay?TEXT("WRONG WAY"):Bad?TEXT("LAP INVALID"):TEXT("RECOVERY"),16,Ink,TourHudLayout::AlertBannerW-22.f,true);
    }
}

void FPanel::DrawInstrumentCluster(const ATourDriver& Car,const ATourDriver* View) const
{
    const FTourHudStripRect R = TourHudLayout::ComputeInstrumentStripRect(
        TourHudLayout::SafeFrameW, TourHudLayout::SafeFrameH,
        Car.Settings.bHud, Car.IsInMenu(), Car.IsSettingsOpen(), Car.bInspect);
    if (!R.bVisible) return;

    constexpr float K = TourHudLayout::DesignToSlate; // 5/6: 1920x1080 design coords -> 1600x900 Slate safe frame
    auto SX = [&](float X) { return R.X + X * K; };
    auto SY = [&](float Y) { return R.Y + Y * K; };
    auto SW = [&](float W) { return W * K; };
    auto SH = [&](float H) { return H * K; };

    const auto& Data = View->Instruments;
    const bool bIsGT3 = View->IsGT3();
    const bool bStale = Data.IsStale();

    // =========================================================================
    // 1. Unified Dark-Glass Backdrop (768x124 @ 1080p, radius 16, zero wing borders)
    // =========================================================================
    {
        TArray<FSlateGradientStop> BgStops;
        BgStops.Add(FSlateGradientStop(FVector2D(0.f, 0.f), GlassTop));
        BgStops.Add(FSlateGradientStop(FVector2D(0.f, R.H * 0.45f), GlassMid));
        BgStops.Add(FSlateGradientStop(FVector2D(0.f, R.H), GlassBot));
        GradientBox(R.X, R.Y, R.W, R.H, MoveTemp(BgStops), Orient_Horizontal, 16.f * K, 0);
    }
    // Top & bottom subtle specular edge lines (16,0,736,1) and (16,123,736,1).
    {
        const float EdgeW = SW(736.f);
        auto DrawEdge = [&](float Y1080, float PeakAlpha)
        {
            TArray<FSlateGradientStop> Stops;
            Stops.Add(FSlateGradientStop(FVector2D(0.f, 0.f), RGB(0xffffff, 0.f)));
            Stops.Add(FSlateGradientStop(FVector2D(EdgeW * 0.30f, 0.f), RGB(0xffffff, PeakAlpha)));
            Stops.Add(FSlateGradientStop(FVector2D(EdgeW * 0.70f, 0.f), RGB(0xffffff, PeakAlpha)));
            Stops.Add(FSlateGradientStop(FVector2D(EdgeW, 0.f), RGB(0xffffff, 0.f)));
            GradientBox(SX(16.f), SY(Y1080), EdgeW, SH(1.f), MoveTemp(Stops), Orient_Vertical, 0.f, 1);
        };
        DrawEdge(0.f, 0.20f);
        DrawEdge(123.f, 0.20f * 0.45f);
    }
    // Two interior wing dividers at x=200 and x=568, y=20..104.
    BoxF(SX(200.f), SY(20.f), SW(1.f), SH(84.f), RuleV3, 0.f, 1);
    BoxF(SX(568.f), SY(20.f), SW(1.f), SH(84.f), RuleV3, 0.f, 1);

    // =========================================================================
    // 2. Left Wing — 4-Wheel Telemetry (x = 0..200)
    // =========================================================================
    Path({V(SX(90.f), SY(38.f)), V(SX(110.f), SY(38.f))}, RuleV3, 1.5f * K, 1);
    Path({V(SX(100.f), SY(38.f)), V(SX(100.f), SY(86.f))}, RuleV3, 1.5f * K, 1);
    Path({V(SX(90.f), SY(86.f)), V(SX(110.f), SY(86.f))}, RuleV3, 1.5f * K, 1);

    static const TCHAR* WheelLabels[4] = {TEXT("FL"), TEXT("FR"), TEXT("RL"), TEXT("RR")};
    for (int32 I = 0; I < 4; ++I)
    {
        const bool bRight = (I % 2) != 0;
        const float Cy = (I < 2) ? 38.f : 86.f;
        const float Tx = bRight ? 111.f : 73.f;
        const float TextX = bRight ? 140.f : 60.f;
        const int Align = bRight ? -1 : 1;
        const auto& Snap = Data.TireDisplay[I];
        const bool bWheelValid = !bStale && Snap.bValid;

        TextBaseline(SX(TextX), SY(Cy - 5.f), WheelLabels[I], 9.5f, Mist, Align, "Bold", 0.8f, false, 2);
        const FString PressureStr = bWheelValid ? TourHudLayout::FormatPressureBar(Snap.PressureKPa) : TEXT("--");
        TextBaseline(SX(TextX), SY(Cy + 12.f), PressureStr, 14.f, Paper, Align, "Bold", 0.f, false, 2);

        // Tire casing shell (16x32, radius 4).
        BoxF(SX(Tx), SY(Cy - 16.f), SW(16.f), SH(32.f), RGB(0xffffff, 0.11f), 4.f * K, 1);

        if (bWheelValid)
        {
            if (Snap.bThreeZone)
            {
                // Mirrored so Inside shoulder always faces the car centerline (x=100):
                // Left wheels: screen L->R is Outer / Mid / Inner; Right wheels: Inner / Mid / Outer.
                const double Zones[3] = {Snap.TempInnerC, Snap.TempMidC, Snap.TempOuterC};
                for (int32 ZIdx = 0; ZIdx < 3; ++ZIdx)
                {
                    const int32 Col = bRight ? ZIdx : (2 - ZIdx);
                    const C Fill = TireTempColor(Zones[ZIdx], Snap.OptimalLowC, Snap.OptimalHighC);
                    BoxF(SX(Tx + 1.f + float(Col) * 5.f), SY(Cy - 15.f), SW(4.f), SH(30.f), Fill, 1.4f * K, 2);
                }
            }
            else
            {
                const C Fill = TireTempColor(Snap.TempMidC, Snap.OptimalLowC, Snap.OptimalHighC);
                BoxF(SX(Tx + 1.f), SY(Cy - 15.f), SW(14.f), SH(30.f), Fill, 1.4f * K, 2);
            }
            if (Snap.bDamaged)
            {
                Path({V(SX(Tx + 2.f), SY(Cy - 14.f)), V(SX(Tx + 14.f), SY(Cy + 14.f))}, Crimson, 1.5f * K, 3);
                Path({V(SX(Tx + 14.f), SY(Cy - 14.f)), V(SX(Tx + 2.f), SY(Cy + 14.f))}, Crimson, 1.5f * K, 3);
            }
        }

        // Tire-wear vertical slot (2x28): placeholder full Mist A=.90 until tire wear is activated.
        const float WearX = bRight ? 130.f : 68.f;
        if (bStale)
        {
            BoxF(SX(WearX), SY(Cy - 14.f), SW(2.f), SH(28.f), TrackBg, 1.f * K, 1);
        }
        else if (!Snap.bWearActive)
        {
            BoxF(SX(WearX), SY(Cy - 14.f), SW(2.f), SH(28.f), ScaleAlpha(Mist, 0.90f), 1.f * K, 2);
        }
        else
        {
            BoxF(SX(WearX), SY(Cy - 14.f), SW(2.f), SH(28.f), TrackBg, 1.f * K, 1);
            const double Remain = FMath::Clamp(1.0 - Snap.Wear, 0.0, 1.0);
            const float FillH = FMath::RoundToFloat(28.f * float(Remain));
            if (FillH > 0.f)
            {
                const C WearCol = (Remain > 0.50) ? Green : (Remain > 0.20) ? Amber : Crimson;
                BoxF(SX(WearX), SY(Cy + 14.f - FillH), SW(2.f), SH(FillH), WearCol, 1.f * K, 2);
            }
        }
    }
    BoxF(SX(85.f), SY(53.f), SW(30.f), SH(18.f), RGB(0x09101a, 0.96f), 4.f * K, 2);
    TextBaseline(SX(100.f), SY(65.f), TEXT("BAR"), 9.f, Mist, 0, "Bold", 0.8f, false, 3);

    // =========================================================================
    // 3. Center Main Cluster — Shift LEDs, RPM/Power Bar, Braking Cue, Gear/Speed, ABS/TCS
    // =========================================================================
    const float PulseAlpha = 0.825f + 0.175f * FMath::Cos(float(2.0 * UE_DOUBLE_PI * Data.HudClockS / 0.8));
    const bool bAbsActive = !bStale && (Data.AbsState == ETourAidState::Active);
    const bool bCueAllowed = Car.bShowCue && !Car.bWrongWay && Car.IsManualDrive() && (View == &Car) && !bStale;
    const ETourBrakeCuePhase CuePhase = TourHudLayout::EvaluateBrakeCuePhase(
        bCueAllowed, Car.Cue, View->Speed, View->BrakeInput, bAbsActive);
    const bool bCueBraking = (CuePhase == ETourBrakeCuePhase::BrakeUrgent || CuePhase == ETourBrakeCuePhase::BrakeResponding);

    const double Redline = (Data.RedlineRpm > 100.) ? Data.RedlineRpm : FMath::Max(100., Data.DisplayRedline);
    const double UpshiftRpm = Data.UpshiftRpm;
    const bool bShiftAlert = !bStale && bIsGT3 && !bCueBraking
        && (Data.Gear >= 1 && Data.Gear <= 5)
        && (UpshiftRpm > 0. && Data.Rpm >= UpshiftRpm);

    const bool bEvRegen = !bIsGT3 && !bStale && (Data.DCKW < -0.5);
    const float Gt3Ratio = bStale ? 0.f : FMath::Clamp(float(Data.Rpm / Redline), 0.f, 1.f);
    constexpr double EvPeakKW = TourUltra::FSpec::PeakW * 0.001; // 1330 kW
    constexpr double EvRegenPeakKW = (TourUltra::FSpec::PeakRegenW * TourUltra::FSpec::RegenEfficiency) * 0.001; // 320 kW
    const float EvRatio = bStale ? 0.f
        : bEvRegen ? FMath::Clamp(float(-Data.DCKW / EvRegenPeakKW), 0.f, 1.f)
        : FMath::Clamp(float(FMath::Max(0., Data.DCKW) / EvPeakKW), 0.f, 1.f);

    // 15 Shift / Power LEDs (295+12i, 7, 10, 3).
    for (int32 I = 0; I < 15; ++I)
    {
        C LedCol = RuleV3;
        if (!bStale)
        {
            if (bIsGT3)
            {
                if (Gt3Ratio >= 0.70f + float(I) * 0.02f)
                {
                    LedCol = (I < 6) ? Lime : (I < 11) ? Amber : Crimson;
                    if (bShiftAlert) LedCol = ScaleAlpha(LedCol, PulseAlpha);
                }
            }
            else if (bEvRegen)
            {
                if (float(14 - I) < 15.f * EvRatio) LedCol = Green;
            }
            else
            {
                if (float(I) < 15.f * EvRatio) LedCol = Ice;
            }
        }
        BoxF(SX(295.f + 12.f * float(I)), SY(7.f), SW(10.f), SH(3.f), LedCol, 1.5f * K, 1);
    }

    // Continuous RPM / Power bar (218, 15, 332, 6).
    BoxF(SX(218.f), SY(15.f), SW(332.f), SH(6.f), TrackBg, 3.f * K, 1);
    if (bIsGT3)
    {
        // Redzone backing on last 30 px (520..550).
        BoxF(SX(520.f), SY(15.f), SW(30.f), SH(6.f), ScaleAlpha(Crimson, 0.40f), 3.f * K, 1);
        const float FillW = SW(332.f * Gt3Ratio);
        if (FillW > 0.5f)
        {
            TArray<FSlateGradientStop> TachStops;
            TachStops.Add(FSlateGradientStop(FVector2D(0.f, 0.f), Mist));
            if (Gt3Ratio > 0.68f) TachStops.Add(FSlateGradientStop(FVector2D(SW(332.f * 0.68f), 0.f), Paper));
            if (Gt3Ratio > 0.84f) TachStops.Add(FSlateGradientStop(FVector2D(SW(332.f * 0.84f), 0.f), Amber));
            if (Gt3Ratio > 0.94f) TachStops.Add(FSlateGradientStop(FVector2D(SW(332.f * 0.94f), 0.f), Crimson));
            TachStops.Add(FSlateGradientStop(FVector2D(FillW, 0.f), SampleRpmGradient(Gt3Ratio)));
            GradientBox(SX(218.f), SY(15.f), FillW, SH(6.f), MoveTemp(TachStops), Orient_Vertical, 3.f * K, 2);
        }
    }
    else if (!bStale && EvRatio > 0.002f)
    {
        const float FillW = SW(332.f * EvRatio);
        if (bEvRegen)
        {
            BoxF(SX(218.f + 332.f * (1.f - EvRatio)), SY(15.f), FillW, SH(6.f), Green, 3.f * K, 2);
        }
        else
        {
            BoxF(SX(218.f), SY(15.f), FillW, SH(6.f), Ice, 3.f * K, 2);
        }
    }
    // 11 RPM / power scale ticks below bar (y=22).
    for (int32 J = 0; J <= 10; ++J)
    {
        BoxF(SX(218.f + 33.2f * float(J)), SY(22.f), SW(1.f), SH((J % 5 == 0) ? 4.f : 2.f), ScaleAlpha(Mist, 0.55f), 0.f, 1);
    }

    // Integrated Braking Prompt (permanently reserved y=28..50 inside center cluster; zero clutter on straights).
    if (CuePhase != ETourBrakeCuePhase::Idle)
    {
        const bool bPrep = (CuePhase == ETourBrakeCuePhase::Prepare);
        const bool bUrgent = (CuePhase == ETourBrakeCuePhase::BrakeUrgent);
        const bool bResponding = (CuePhase == ETourBrakeCuePhase::BrakeResponding);
        const C CueInk = bCueBraking ? Crimson : (bPrep ? Amber : Mist);

        if (bCueBraking)
        {
            float PillAlpha = 0.38f;
            if (bUrgent)
            {
                const double PeriodS = (Car.Cue.MarginM <= -8.0) ? 0.40 : 0.60;
                const float Wave = 0.5f + 0.5f * FMath::Cos(float(2.0 * UE_DOUBLE_PI * Data.HudClockS / PeriodS));
                PillAlpha = 0.48f + 0.52f * Wave;
            }
            BoxF(SX(334.f), SY(28.f), SW(100.f), SH(22.f), ScaleAlpha(BrakeFill, PillAlpha), 4.f * K, 1);
            BoxF(SX(337.f), SY(28.f), SW(94.f), SH(1.f), ScaleAlpha(BrakeTopEdge, PillAlpha), 0.f, 2);
            if (bResponding)
            {
                BoxF(SX(335.f), SY(48.f), SW(98.f), SH(2.f), Crimson, 0.f, 2);
            }
        }
        else if (bPrep)
        {
            BoxF(SX(334.f), SY(28.f), SW(100.f), SH(22.f), ScaleAlpha(Amber, 0.13f), 4.f * K, 1);
        }

        // Center word (BRAKE stays pure white full opacity throughout pulse).
        TextBaseline(SX(384.f), SY(44.f), bCueBraking ? TEXT("BRAKE") : TEXT("NEXT"),
            14.f, bCueBraking ? Paper : CueInk, 0, "Bold", 1.7f, false, 3);

        // Left: Turn number, directional elbow arrow, signed margin.
        TextBaseline(SX(224.f), SY(43.f), FString::Printf(TEXT("T%d"), Car.Cue.Turn), 12.f, Paper, -1, "Bold", 0.4f, false, 2);
        {
            const float Ax = SX(263.f);
            const float Ay = SY(39.f);
            const float Dir = Car.Cue.bRight ? 1.f : -1.f;
            Path({V(Ax - 8.f * Dir * K, Ay + 5.f * K), V(Ax - 8.f * Dir * K, Ay - 3.f * K), V(Ax + 6.f * Dir * K, Ay - 3.f * K)},
                CueInk, 2.f * K, 2);
            Path({V(Ax + 2.f * Dir * K, Ay - 7.f * K), V(Ax + 6.f * Dir * K, Ay - 3.f * K), V(Ax + 2.f * Dir * K, Ay + 1.f * K)},
                CueInk, 2.f * K, 2);
        }
        TextBaseline(SX(315.f), SY(43.f), TourHudLayout::FormatSignedMarginM(Car.Cue.MarginM), 12.f, CueInk, 1, "Bold", 0.f, false, 2);

        // Right: TARGET label and integer target km/h.
        TextBaseline(SX(453.f), SY(43.f), TEXT("TARGET"), 9.f, Mist, -1, "Bold", 0.4f, false, 2);
        TextBaseline(SX(546.f), SY(43.f), FString::Printf(TEXT("%d km/h"), FMath::RoundToInt32(Car.Cue.TargetKph)),
            12.f, Paper, 1, "Bold", 0.f, false, 2);

        // GT3 suggested target gear badge (omitted on EV, Advisory, same/lower gear, R/N, or invalid ratios).
        if (bPrep || bCueBraking)
        {
            const int32 TargetGear = TourHudLayout::ComputeSuggestedTargetGear(
                bIsGT3, Car.Cue.TargetKph, Data.Gear,
                View->TireState.Profile.WheelRadiusM, View->TireState.Profile.FinalDrive,
                View->TireState.Profile.GearRatios, Redline);
            if (TargetGear > 0)
            {
                StrokeBoxF(SX(412.f), SY(57.f), SW(22.f), SH(25.f),
                    ScaleAlpha(CueInk, 0.16f), 4.f * K, CueInk, 1.5f * K, 1);
                TextBaseline(SX(423.f), SY(76.f), FString::FromInt(TargetGear),
                    18.f, bCueBraking ? Paper : Amber, 0, "Bold", 0.f, false, 2);
            }
        }
    }

    // Primary numeric readouts (fixed baselines regardless of braking cue or assist state).
    // Wheel Drive Power (GT3) or EV/AWD badge (SU7).
    if (bIsGT3)
    {
        const FString DriveStr = bStale ? TEXT("--") : FString::FromInt(FMath::RoundToInt32(Data.DriveKW));
        TextBaseline(SX(238.f), SY(84.f), DriveStr, 14.f, Paper, 0, "Bold", 0.f, false, 2);
        TextBaseline(SX(238.f), SY(102.f), TEXT("kW"), 9.5f, Mist, 0, "Bold", 0.8f, false, 2);
    }
    else
    {
        TextBaseline(SX(238.f), SY(84.f), TEXT("EV"), 14.f, Paper, 0, "Bold", 0.f, false, 2);
        TextBaseline(SX(238.f), SY(102.f), TEXT("AWD"), 9.5f, Mist, 0, "Bold", 0.8f, false, 2);
    }

    // Speed (36px BoldItalic, left of screen center).
    const FString SpeedStr = (bStale || !FMath::IsFinite(View->Speed))
        ? TEXT("---")
        : FString::FromInt(FMath::Max(0, FMath::RoundToInt32(View->Speed)));
    TextBaseline(SX(304.f), SY(92.f), SpeedStr, 36.f, Paper, 0, "BoldItalic", -0.8f, false, 2);
    TextBaseline(SX(304.f), SY(110.f), TEXT("KM/H"), 10.f, Mist, 0, "Bold", 1.2f, false, 2);

    // Short divider between Speed and Gear (x=354, y=57..95).
    BoxF(SX(354.f), SY(57.f), SW(1.f), SH(38.f), RuleV3, 0.f, 1);

    // Dominant Gear indicator centered on screen midline (x=384 -> 960 @ 1080p).
    FString GearStr = TEXT("-");
    if (!bStale)
    {
        if (bIsGT3)
        {
            GearStr = (Data.Gear < 0) ? TEXT("R") : (Data.Gear == 0) ? TEXT("N") : FString::FromInt(Data.Gear);
        }
        else
        {
            GearStr = (Data.SignedSpeedKph < -0.8) ? TEXT("R") : TEXT("D");
        }
    }
    const C GearCol = (bIsGT3 && Data.ShiftFlashTimerS > 0.) ? Paper
        : bShiftAlert ? Crimson
        : Lime;
    TextBaseline(SX(384.f), SY(94.f), GearStr, 52.f, GearCol, 0, "BoldItalic", 0.f, false, 2);
    const FString ModeStr = bIsGT3 ? (Data.bManualShiftMode ? TEXT("MAN") : TEXT("AUTO")) : TEXT("DRIVE");
    TextBaseline(SX(384.f), SY(110.f), ModeStr, 10.f, Mist, 0, "Bold", 0.8f, false, 2);

    // RPM (GT3) or DC kW / REGEN (SU7) at x=458.
    if (bIsGT3)
    {
        const FString RpmStr = (bStale || !FMath::IsFinite(Data.Rpm))
            ? TEXT("----")
            : FString::FromInt(FMath::Max(0, FMath::RoundToInt32(Data.Rpm)));
        TextBaseline(SX(458.f), SY(84.f), RpmStr, 14.f, bShiftAlert ? Crimson : Paper, 0, "Bold", 0.f, false, 2);
        TextBaseline(SX(458.f), SY(102.f), TEXT("RPM"), 9.5f, Mist, 0, "Bold", 0.8f, false, 2);
    }
    else
    {
        const int32 DcRounded = FMath::RoundToInt32(Data.DCKW);
        const FString DcStr = (bStale || !FMath::IsFinite(Data.DCKW))
            ? TEXT("---")
            : FString::Printf(TEXT("%d"), DcRounded);
        TextBaseline(SX(458.f), SY(84.f), DcStr, 14.f, bEvRegen ? Green : Paper, 0, "Bold", 0.f, false, 2);
        TextBaseline(SX(458.f), SY(102.f), bEvRegen ? TEXT("REGEN") : TEXT("DC kW"), 9.5f, Mist, 0, "Bold", 0.8f, false, 2);
    }

    // Independent 3-state ABS & TCS vector icons at (504, 79) and (544, 79) (hidden when stale).
    if (!bStale)
    {
        DrawAbsIcon(*this, SX(504.f), SY(79.f), K, Data.AbsState, PulseAlpha);
        DrawTcsIcon(*this, SX(544.f), SY(79.f), K, Data.TcState, PulseAlpha);
    }

    // Drivetrain status / EV SOC baseline at (524, 110).
    FString StatusStr;
    C StatusCol = Mist;
    if (bStale)
    {
        StatusStr = TEXT("--");
    }
    else if (bIsGT3)
    {
        if (Data.bLimiterActive) { StatusStr = TEXT("LIMIT"); StatusCol = Crimson; }
        else if (Data.bOverRevProtected) { StatusStr = TEXT("PROTECT"); StatusCol = Amber; }
        else if (Data.ShiftBlip > 0.1) { StatusStr = TEXT("BLIP"); StatusCol = Mist; }
        else if (Data.ShiftCut < 0.5) { StatusStr = TEXT("CUT"); StatusCol = Mist; }
        else if (bShiftAlert) { StatusStr = TEXT("SHIFT"); StatusCol = Amber; }
        else if (!Data.bManualShiftMode && Data.bManualShiftHold) { StatusStr = TEXT("HOLD"); StatusCol = Mist; }
        else { StatusStr = TEXT("RWD"); StatusCol = Mist; }
    }
    else
    {
        StatusStr = FString::Printf(TEXT("%d%% SOC"), FMath::RoundToInt32(Data.BatterySocPct));
        StatusCol = Mist;
    }
    TextBaseline(SX(524.f), SY(110.f), StatusStr, 9.5f, StatusCol, 0, "Bold", 0.8f, false, 2);

    // =========================================================================
    // 4. Right Wing — 2D G-Force Circle, Pedals, Steering (x = 568..768)
    // =========================================================================
    const float GCx = SX(626.f);
    const float GCy = SY(50.f);
    CircleStroke(GCx, GCy, SW(38.f), RGB(0xffffff, 0.50f), 1.f * K, 48, 1);
    CircleStroke(GCx, GCy, SW(19.f), RuleV3, 1.f * K, 36, 1);
    Path({V(SX(584.f), GCy), V(SX(668.f), GCy)}, RuleV3, 1.f * K, 1);
    Path({V(GCx, SY(8.f)), V(GCx, SY(92.f))}, RuleV3, 1.f * K, 1);
    for (float Sign : {-1.f, 1.f})
    {
        for (float Rad : {19.f, 38.f})
        {
            Path({V(GCx + Sign * SW(Rad), GCy - SH(3.f)), V(GCx + Sign * SW(Rad), GCy + SH(3.f))}, Mist, 1.f * K, 1);
            Path({V(GCx - SW(3.f), GCy + Sign * SH(Rad)), V(GCx + SW(3.f), GCy + Sign * SH(Rad))}, Mist, 1.f * K, 1);
        }
    }

    auto GPoint = [&](double LatG, double LongG)
    {
        double Lx = LatG, Ly = LongG;
        const double Mag = FMath::Sqrt(Lx * Lx + Ly * Ly);
        if (Mag > 2.0)
        {
            const double S = 2.0 / Mag;
            Lx *= S;
            Ly *= S;
        }
        return V(GCx + SW(19.f * float(Lx)), GCy - SH(19.f * float(Ly)));
    };

    const double DispLatG = Data.bHudAccelInit ? Data.HudLatG : Data.LateralG;
    const double DispLongG = Data.bHudAccelInit ? Data.HudLongG : Data.LongitudinalG;
    if (!bStale)
    {
        // Draw order per V3 spec: trail -> 1s peak ring -> live dot.
        if (Data.GTrailCount > 0)
        {
            const int32 Oldest = (Data.GTrailHead - Data.GTrailCount + FTourTelemetry::GTrailCapacity) % FTourTelemetry::GTrailCapacity;
            for (int32 I = 0; I < Data.GTrailCount; ++I)
            {
                const FVector2D& Sample = Data.GTrail[(Oldest + I) % FTourTelemetry::GTrailCapacity];
                const float AlphaFrac = float(I + 1) / float(FTourTelemetry::GTrailCapacity);
                const V Pt = GPoint(Sample.X, Sample.Y);
                CircleFill(Pt.X, Pt.Y, 1.3f * K, ScaleAlpha(Ice, 0.90f * AlphaFrac), 1);
            }
        }

        const FVector2D Peak = Data.bHudAccelInit ? Data.PeakGVec : FVector2D(DispLatG, DispLongG);
        if (Peak.SizeSquared() > 1.e-6)
        {
            const V PeakPt = GPoint(Peak.X, Peak.Y);
            CircleStroke(PeakPt.X, PeakPt.Y, 5.5f * K, Amber, 1.2f * K, 24, 2);
        }

        const V LivePt = GPoint(DispLatG, DispLongG);
        CircleFill(LivePt.X, LivePt.Y, 7.f * K, ScaleAlpha(Ice, 0.19f), 2);
        CircleFill(LivePt.X, LivePt.Y, 4.5f * K, Paper, 2);
        CircleFill(LivePt.X, LivePt.Y, 3.5f * K, Ice, 3);
    }

    if (Data.bDualAxisG)
    {
        TextBaseline(SX(603.f), SY(102.f), TEXT("LAT"), 9.f, Mist, 0, "Bold", 0.8f, false, 2);
        TextBaseline(SX(649.f), SY(102.f), TEXT("LONG"), 9.f, Mist, 0, "Bold", 0.8f, false, 2);
        TextBaseline(SX(603.f), SY(117.f), bStale ? TEXT("--") : FormatSignedDouble(DispLatG, 2, TEXT("")), 12.f, Paper, 0, "Bold", 0.f, false, 2);
        TextBaseline(SX(649.f), SY(117.f), bStale ? TEXT("--") : FormatSignedDouble(DispLongG, 2, TEXT("")), 12.f, Paper, 0, "Bold", 0.f, false, 2);
    }
    else
    {
        const double CombinedG = FMath::Sqrt(DispLatG * DispLatG + DispLongG * DispLongG);
        const FString GStr = (bStale || !FMath::IsFinite(CombinedG))
            ? TEXT("-- G")
            : FString::Printf(TEXT("%.2f G"), CombinedG);
        TextBaseline(SX(626.f), SY(110.f), GStr, 13.f, Paper, 0, "Bold", 0.f, false, 2);
    }

    // Pedal bars: BRK at x=700, THR at x=732.
    for (int32 I = 0; I < 2; ++I)
    {
        const float Px = (I == 0) ? 700.f : 732.f;
        const float Input = bStale ? 0.f : FMath::Clamp(I == 0 ? View->BrakeInput : View->ThrottleInput, 0.f, 1.f);
        const C FillCol = (I == 0) ? Crimson : Green;

        TextBaseline(SX(Px), SY(24.f), I == 0 ? TEXT("BRK") : TEXT("THR"), 9.f, Mist, 0, "Bold", 0.8f, false, 2);
        BoxF(SX(Px - 4.f), SY(29.f), SW(8.f), SH(56.f), TrackBg, 2.f * K, 1);

        if (I == 0 && bAbsActive)
        {
            StrokeBoxF(SX(694.f), SY(27.f), SW(12.f), SH(60.f), C(0.f, 0.f, 0.f, 0.f), 2.f * K,
                ScaleAlpha(Amber, PulseAlpha), 1.5f * K, 2);
        }

        const float FillH = 56.f * Input;
        if (FillH > 0.25f)
        {
            BoxF(SX(Px - 4.f), SY(85.f - FillH), SW(8.f), SH(FillH), FillCol, 1.f * K, 2);
        }

        // 5 outer tick marks spaced every 14 px.
        const float TickX = Px + ((I == 0) ? -11.f : 7.f);
        for (int32 J = 0; J <= 4; ++J)
        {
            BoxF(SX(TickX), SY(29.f + 14.f * float(J)), SW(4.f), SH(1.f), RuleV3, 0.f, 1);
        }
    }

    // Steering track (683, 96, 66, 3), center x=716, live cursor & signed front-wheel angle.
    BoxF(SX(683.f), SY(96.f), SW(66.f), SH(3.f), RuleV3, 1.f * K, 1);
    const float SteerNorm = bStale ? 0.f : FMath::Clamp(View->SteeringInput, -1.f, 1.f);
    if (!bStale && FMath::Abs(SteerNorm) > 0.005f)
    {
        const float FillX = 716.f + FMath::Min(0.f, 33.f * SteerNorm);
        BoxF(SX(FillX), SY(96.f), SW(FMath::Abs(33.f * SteerNorm)), SH(3.f), Ice, 0.f, 2);
    }
    BoxF(SX(715.5f), SY(92.f), SW(1.f), SH(11.f), Paper, 0.f, 2);
    if (!bStale)
    {
        BoxF(SX(714.5f + 33.f * SteerNorm), SY(94.f), SW(3.f), SH(7.f), Ice, 0.5f * K, 3);
    }
    const FString SteerStr = bStale ? TEXT("--°") : FormatSignedDouble(Data.SteerDeg, 1, TEXT("°"));
    TextBaseline(SX(716.f), SY(115.f), SteerStr, 12.f, Mist, 0, "Bold", 0.f, false, 2);

    // =========================================================================
    // 5. Right Secondary Warnings Slot (1140, 774, 412, 84) — zero backdrop when quiet
    //    Priority: Row 1 = BRAKE TEMP / FADE / LOCK; Row 2 = ESC / LAUNCH.
    //    ABS, TCS, and shift/limiter states live strictly inside the tri-panel strip.
    // =========================================================================
    if (!bStale)
    {
        FString Row1;
        auto AppendTag = [](FString& Dest, const TCHAR* Tag)
        {
            if (!Dest.IsEmpty()) Dest += TEXT("   ");
            Dest += Tag;
        };
        if (Data.bBrakeWarning) AppendTag(Row1, TEXT("BRAKE TEMP"));
        if (bIsGT3 && Data.BrakeFadeMin < 0.95) AppendTag(Row1, TEXT("FADE"));
        if (Data.bWheelLocked) AppendTag(Row1, TEXT("LOCK"));

        FString Row2;
        if (Data.bAssistEsc) AppendTag(Row2, TEXT("ESC"));
        if (Data.bAssistLaunch) AppendTag(Row2, TEXT("LAUNCH"));

        if (!Row1.IsEmpty() || !Row2.IsEmpty())
        {
            GlassBox(TourHudLayout::WarningsBoxX, TourHudLayout::WarningsBoxY,
                TourHudLayout::WarningsBoxW, TourHudLayout::WarningsBoxH, Glass, 16);
            const float MidX = TourHudLayout::WarningsBoxX + TourHudLayout::WarningsBoxW * 0.5f;
            const float MaxW = TourHudLayout::WarningsBoxW - 28.f;
            if (!Row1.IsEmpty() && !Row2.IsEmpty())
            {
                Text(MidX, TourHudLayout::WarningsBoxY + 26.f, Row1, 14, Amber, MaxW, true);
                Text(MidX, TourHudLayout::WarningsBoxY + 58.f, Row2, 13, Amber, MaxW, true);
            }
            else
            {
                Text(MidX, TourHudLayout::WarningsBoxY + TourHudLayout::WarningsBoxH * 0.5f,
                    !Row1.IsEmpty() ? Row1 : Row2, 14, Amber, MaxW, true);
            }
        }
    }
}
}
