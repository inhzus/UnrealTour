#include "CircuitScenery.h"
#include "TourTrackRegistry.h"
#include "TourTrackWetness.h"

namespace TourCircuit
{
namespace
{
struct FSection
{
    double Kerb[2] = {};
    double Rubber = 0;
    double Load = 0;
};

double Envelope(double D, double Start, double End, double Blend)
{
    return FMath::SmoothStep(Start-Blend,Start,D) * (1-FMath::SmoothStep(End,End+Blend,D));
}

FSection Section(const FLayout& Course, int32 I)
{
    const double D = I*Course.Spacing;
    FSection S;
    for (const FBend& B : Course.Bends)
    {
        const int32 Inner = B.SignedAngle > 0 ? 1 : 0;
        const int32 Outer = 1-Inner;
        const double Apex = (B.Entry+B.Exit)*.5;
        S.Kerb[Inner] = FMath::Max(S.Kerb[Inner],Envelope(D,B.Entry+600,B.Exit-600,650));
        S.Kerb[Outer] = FMath::Max(S.Kerb[Outer],Envelope(D,Apex+500,B.Exit+1650,800));
        // UV1.y above one encodes extra deposited rubber from braking.
        const double Radius=(B.Exit-B.Entry)/FMath::Abs(B.SignedAngle);
        const double Severity=1.-FMath::SmoothStep(4300.,11000.,Radius);
        const double Lockup=Envelope(D,B.Entry-4500,B.Entry+350,3550);
        S.Load = FMath::Max(S.Load,Envelope(D,B.Entry-4800,B.Exit,3500)+Severity*Lockup);
        S.Rubber += (Inner*2-1)*(516*Envelope(D,Apex-950,Apex+950,3800)
            -220*Envelope(D,B.Entry-3400,B.Entry-800,3100)
            -180*Envelope(D,B.Exit+200,B.Exit+1500,2700));
    }
    S.Rubber=FMath::Clamp(S.Rubber,-Course.Width(I)+185.,Course.Width(I)-185.);
    return S;
}
// Real-world FIA Silverstone positive-sloped trapezoidal & corrugated kerb profile (cm).
// AcrossCm in [0, 103] beyond the painted track edge; SubFrac in [0, 1] along a 2 m row
// carries 3 authentic FIA concrete corrugations (0.667 m pitch: 22 cm leading bevel, 44.7 cm trailing deck).
// Peak height = 4.95 cm (49.5 mm, authentic FIA 50 mm Silverstone spec), chamfered inner lip = 3.60..4.15 cm
// over 14 cm (~15-16 deg), outer step-down = 4.30..4.95 cm over 19 cm (~13-15 deg), all normals N.Z >= 0.94.
double KerbBaseHeightCm(double AcrossCm)
{
    if (AcrossCm <= 0. || AcrossCm >= 103.) return 0.;
    if (AcrossCm < 14.) return 3.60 * (AcrossCm / 14.);
    if (AcrossCm < 48.) return FMath::Lerp(3.60, 4.00, (AcrossCm - 14.) / 34.);
    if (AcrossCm < 84.) return FMath::Lerp(4.00, 4.30, (AcrossCm - 48.) / 36.);
    return 4.30 * ((103. - AcrossCm) / 19.);
}

double KerbRibAmplitudeCm(double AcrossCm)
{
    if (AcrossCm <= 0. || AcrossCm >= 103.) return 0.;
    if (AcrossCm < 14.) return 0.55 * (AcrossCm / 14.);
    if (AcrossCm < 48.) return FMath::Lerp(0.55, 0.65, (AcrossCm - 14.) / 34.);
    if (AcrossCm < 84.) return 0.65;
    return 0.65 * ((103. - AcrossCm) / 19.);
}

double KerbSawtoothWave(double SubFrac)
{
    // 3 ribs per 2.0 m block. Boundary SubFrac=0 and SubFrac=1 are both 0 (watertight row seams).
    const double Phase = FMath::Fmod(FMath::Clamp(SubFrac, 0., 1.) * 3., 1.);
    constexpr double Rise = 0.33; // 0.33 * 66.7 cm = 22 cm crisp leading bevel
    if (Phase < Rise) return Phase / Rise;
    return (1. - Phase) / (1. - Rise);
}

double KerbHeightCm(double AcrossCm, double KerbEnv, double SubFrac)
{
    if (KerbEnv <= 0. || AcrossCm <= 0. || AcrossCm >= 103.) return 0.;
    const double Base = KerbBaseHeightCm(AcrossCm);
    const double Rib = KerbRibAmplitudeCm(AcrossCm) * KerbSawtoothWave(SubFrac);
    return KerbEnv * (Base + Rib);
}
}

void Pave(const FLayout& Course, FBatch& Road, FBatch& Trim)
{
    const TSharedRef<const FTourCircuitSurvey> SilverstoneSurvey =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
    const bool bHasSurveyStations =
        SilverstoneSurvey->StationsCm.Num() == Samples + 1 && SilverstoneSurvey->LengthCm > 1.0;
    const double TotalLenCm = bHasSurveyStations ? SilverstoneSurvey->LengthCm : (double(Samples) * Course.Spacing);

    TArray<FSection> Profile;
    for (int32 I=0; I<Samples; ++I) Profile.Add(Section(Course,I));
    // 3 asymmetric sawtooth ribs per 2 m row: exact trough/crest sub-fractions.
    static constexpr double RibSub[] = {
        0.0,
        0.11,
        1.0 / 3.0,
        1.0 / 3.0 + 0.11,
        2.0 / 3.0,
        2.0 / 3.0 + 0.11,
        1.0
    };
    static constexpr double KerbCuts[] = {0., 14., 48., 84., 103.};

    for (int32 I=0; I<Samples; ++I)
    {
        const int32 J = (I+1)%Samples;
        const FSection& A = Profile[I];
        const FSection& B = Profile[J];
        const double PeriodShift = 3000. * ((I + Samples / 4) / (Samples / 2));
        // Adapt geometry to the survey, keeping paint and kerb UVs in
        // M_Circuit's nominal 15 m cross-section. Two 3 km shader periods.
        auto Across=[&](int32 Row,double Y)
        {
            return Y+FMath::Sign(Y)*(Course.Width(Row)-Edge);
        };
        auto SubQuad = [&](double Left, double Right, double F0, double F1, FLinearColor Color,
                           bool bBevelShade = false)
        {
            const int32 First=Road.Points.Num();
            const FVector P0R = Course.OffsetSurface(I, Across(I, Right));
            const FVector P1R = Course.OffsetSurface(J, Across(J, Right));
            const FVector P0L = Course.OffsetSurface(I, Across(I, Left));
            const FVector P1L = Course.OffsetSurface(J, Across(J, Left));
            FVector V0 = FMath::Lerp(P0R, P1R, F0);
            FVector V1 = FMath::Lerp(P0R, P1R, F1);
            FVector V2 = FMath::Lerp(P0L, P1L, F1);
            FVector V3 = FMath::Lerp(P0L, P1L, F0);

            const double Fracs[4] = {F0, F1, F1, F0};
            const double Ys[4] = {Right, Right, Left, Left};
            FVector* Verts[4] = {&V0, &V1, &V2, &V3};
            float Shade[4] = {1.f, 1.f, 1.f, 1.f};

            for (int32 K=0; K<4; ++K)
            {
                const double F = Fracs[K];
                const double Y = Ys[K];
                const int32 Side = Y > 0 ? 1 : 0;
                const double DistOut = FMath::Abs(Y) - Edge;
                const double Env = FMath::Lerp(A.Kerb[Side], B.Kerb[Side], F);
                if (DistOut > 0. && DistOut < 103. && Env > 0.)
                {
                    Verts[K]->Z += KerbHeightCm(DistOut, Env, F);
                }
                if (bBevelShade && Env > 0.05)
                {
                    const double Wave = KerbSawtoothWave(F);
                    float S = 1.f;
                    if (DistOut <= 0.5) S = 0.84f;          // crisp inner lip base seam AO
                    else if (DistOut >= 102.5) S = 0.76f;   // outer drop base gutter AO
                    else S = float(FMath::Lerp(0.90, 1.05, Wave));
                    Shade[K] = FMath::Lerp(1.f, S, float(Env));
                }
            }

            Road.Quad(V0, V1, V2, V3, Color);
            // Symmetric Newell normal of the quad (mirror-identical on left & right kerbs,
            // always N.Z >= 0.94) and orthogonalized TangentX so every vertex satisfies N | T == 0.
            FVector FaceN = ((V3 - V1) ^ (V2 - V0)).GetSafeNormal();
            if (FaceN.IsNearlyZero()) FaceN = FVector::UpVector;
            if (FaceN.Z < 0.) FaceN = -FaceN;
            for (int32 K=0; K<4; ++K)
            {
                const double F = Fracs[K];
                const double Y = Ys[K];
                const double RowF = double(I) + F;
                const double Rubber = FMath::Lerp(A.Rubber, B.Rubber, F);
                const double Load = FMath::Lerp(A.Load, B.Load, F);
                const double WInterp = FMath::Lerp(Across(I, Y), Across(J, Y), F);
                Road.UVs.Emplace(RowF * (6000. / Samples) - PeriodShift, Y * .01);
                Road.UV1.Emplace((WInterp - Rubber) * .01, Load);
                const double StI = bHasSurveyStations ? SilverstoneSurvey->StationsCm[I] : (double(I) * Course.Spacing);
                const double StNext = bHasSurveyStations ? SilverstoneSurvey->StationsCm[I + 1] : (double(I + 1) * Course.Spacing);
                const double FrenetU2 = FMath::Clamp(FMath::Lerp(StI, StNext, F) / TotalLenCm, 0.0, 1.0);
                const double HalfWInterp = FMath::Lerp(Course.Width(I), Course.Width(J), F);
                const double CorridorHalfCm = FMath::Max(100.0, HalfWInterp) + TourWetness::LateralMarginCm;
                const double FrenetV2 = FMath::Clamp(0.5 + 0.5 * (WInterp / CorridorHalfCm), 0.0, 1.0);
                Road.UV2.Emplace(FrenetU2, FrenetV2);
                const FVector X = FMath::Lerp(Course.Along(I), Course.Along(J), F).GetSafeNormal();
                const FVector Tang = (X - FaceN * (X | FaceN)).GetSafeNormal();
                Road.Normals[First + K] = FaceN;
                Road.Tangents[First + K] = FProcMeshTangent(Tang, false);
                if (bBevelShade)
                {
                    FLinearColor Mod = Color * Shade[K];
                    // Intermittent exposed concrete at the two battered kerb lips.
                    const double AcrossCm = FMath::Abs(Y) - Edge;
                    if (AcrossCm < 1.0 || AcrossCm > 102.0)
                    {
                        const float Wear = 0.12f + 0.48f * float(FMath::Square(FMath::Sin(RowF * 2.73 + Y * .13)));
                        Mod = FMath::Lerp(Mod, FLinearColor(.34f, .32f, .29f), Wear);
                    }
                    Mod.A = 1.f;
                    Road.Colors[First + K] = Mod.ToFColor(false);
                }
            }
        };
        auto Strip = [&](double Left, double Right, FLinearColor Color)
        {
            SubQuad(Left, Right, 0., 1., Color, false);
        };
        const FLinearColor Asphalt(.050f,.050f,.051f);
        // Subdivide asphalt carriageway into 6 lateral bands so the +2.6 cm parabolic
        // FIA drainage crown and subtle corner camber form smooth 3D geometry.
        static constexpr double CrownCuts[] = {-Edge+16., -500., -250., 0., 250., 500., Edge-16.};
        for (int32 C = 1; C < UE_ARRAY_COUNT(CrownCuts); ++C)
            Strip(CrownCuts[C - 1], CrownCuts[C], Asphalt);

        for (int32 Side = 0; Side < 2; ++Side)
        {
            const int32 S = Side*2-1;
            auto Band = [&](double Start, double End, FLinearColor C)
            {
                if (S>0) Strip(Start,End,C);
                else Strip(-End,-Start,C);
            };
            auto SubBand = [&](double Start, double End, double F0, double F1, FLinearColor C, bool bShade)
            {
                if (S>0) SubQuad(Start,End,F0,F1,C,bShade);
                else SubQuad(-End,-Start,F0,F1,C,bShade);
            };
            const bool Corner = A.Kerb[Side] > .2;
            const bool bRaisedKerb = FMath::Max(A.Kerb[Side], B.Kerb[Side]) > 0.005;
            const FLinearColor KerbRed(.58f,.028f,.020f);
            const FLinearColor KerbWhite(.76f,.75f,.70f);
            const FLinearColor Paint=Corner ? ((I%2) ? KerbRed : KerbWhite) : Asphalt*.86f;
            if (bRaisedKerb)
            {
                // Watertight 3D sawtooth kerb + matching subdivided boundary strips (zero T-junctions).
                for (int32 Sub = 0; Sub < UE_ARRAY_COUNT(RibSub) - 1; ++Sub)
                {
                    const double F0 = RibSub[Sub];
                    const double F1 = RibSub[Sub + 1];
                    SubBand(Edge-16, Edge, F0, F1, Chalk*.95f, false);
                    for (int32 K=1; K<UE_ARRAY_COUNT(KerbCuts); ++K)
                        SubBand(Edge+KerbCuts[K-1], Edge+KerbCuts[K], F0, F1, Paint, true);
                    SubBand(Edge+103, Edge+117, F0, F1, Corner ? Ink : Asphalt*.82f, false);
                }
            }
            else
            {
                Band(Edge-16,Edge,Chalk*.95f);
                for (int32 K=1; K<UE_ARRAY_COUNT(KerbCuts); ++K)
                    Band(Edge+KerbCuts[K-1],Edge+KerbCuts[K],Paint);
                Band(Edge+103,Edge+117,Corner ? Ink : Asphalt*.82f);
            }
            // Muted Silverstone-style green astroturf anti-cut strip or drainage apron.
            if (Corner)
            {
                Band(Edge+117,Edge+191,FLinearColor(.026f,.138f,.076f));
                Band(Edge+191,Edge+196,FLinearColor(.026f,.138f,.076f));
                Band(Edge+196,Edge+207,Chalk*.84f);
            }
            else
            {
                Band(Edge+117,Edge+191,Asphalt*.82f);
                // Concrete kerb-side drainage apron between asphalt and turf.
                Band(Edge+191,Edge+196,FLinearColor(.155f,.162f,.158f));
                Band(Edge+196,Edge+207,FLinearColor(.155f,.162f,.158f));
            }
        }
    }
    // Hamilton Straight grid boxes and chequered timing line (weathered painted albedo,
    // conforming to the crowned 3D asphalt surface on Hamilton Straight and driven by the
    // single-source-of-truth FTourCircuitSurvey::StartingGrid specification).
    const FLinearColor GridPaint(.60f,.60f,.57f);
    const FLinearColor GridDark(.032f,.035f,.039f);
    for (int32 X=0; X<2; ++X)
        for (int32 Y=-20; Y<20; ++Y)
        {
            const double Lat = Y * 35. + 17.5;
            const double Z = Course.SurfaceZ(0, Lat) + 0.45;
            Trim.Box({X*35.-17.5,GridY+Lat,Z},{35,35,.6},(X+Y)%2 ? GridPaint : GridDark);
        }
    const int32 NumBoxes = SilverstoneSurvey->StartingGrid.MaxBoxes;
    for (int32 I=0; I<NumBoxes; ++I)
    {
        const FStartingGridBox Box = SilverstoneSurvey->GetStartingGridBox(I);
        const FTransform BoxFrame = SilverstoneSurvey->ComputeGridBoxFrontFrame(I, 0.45);
        Trim.TransformedBox(BoxFrame, FVector::ZeroVector, {Box.LineThicknessCm, Box.WidthCm, .5}, GridPaint);
        const double ArmLatOffset = 0.5 * (Box.WidthCm - Box.LineThicknessCm);
        for (int32 Sign : {-1, 1})
        {
            Trim.TransformedBox(BoxFrame, FVector(-0.5 * Box.SideArmLengthCm, Sign * ArmLatOffset, 0.0),
                {Box.SideArmLengthCm, Box.LineThicknessCm, .5}, GridPaint);
        }
    }
    TourWetness::PopulateBatchFrenetUV2(*SilverstoneSurvey, Trim);
}
}
