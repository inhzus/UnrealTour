#include "TourMenuMap.h"
#include "../Track/CircuitLayout.h"

namespace TourMenu
{
    namespace
    {
        const FLinearColor TurfDark(0.022f, 0.024f, 0.030f, 1.f);
        const FLinearColor TurfMid(0.043f, 0.048f, 0.057f, 1.f);
        const FLinearColor TurfLight(0.063f, 0.068f, 0.079f, 1.f);
        const FLinearColor Arable(0.058f, 0.055f, 0.052f, 1.f);
        const FLinearColor VergeEarth(0.032f, 0.034f, 0.042f, 1.f);
        const FLinearColor Soil(0.028f, 0.020f, 0.013f, 1.f);
        const FLinearColor SkirtMid(0.022f, 0.024f, 0.028f, 1.f);
        const FLinearColor SkirtLow(0.007f, 0.008f, 0.011f, 1.f);
        const FLinearColor AsphaltDark(0.012f, 0.014f, 0.019f, 1.f);
        const FLinearColor AsphaltEdge(0.022f, 0.025f, 0.031f, 1.f);
        const FLinearColor KerbRed(0.56f, 0.016f, 0.010f, 1.f);
        const FLinearColor KerbWhite(0.72f, 0.71f, 0.66f, 1.f);
        const FLinearColor SectorColor[3] = {
            FLinearColor(0.84f, 0.86f, 0.93f, 1.f),   // S1 silver
            FLinearColor(1.00f, 0.42f, 0.05f, 1.f),   // S2 amber
            FLinearColor(0.45f, 0.47f, 0.56f, 1.f),   // S3 steel
        };
        const FLinearColor CenterDash(0.42f, 0.48f, 0.54f, 1.f);
        const FLinearColor MarkerGold(1.00f, 0.76f, 0.30f, 1.f);
        const FLinearColor CheckerLight(0.88f, 0.92f, 1.00f, 1.f);
        const FLinearColor CheckerDark(0.010f, 0.011f, 0.014f, 1.f);
        const FLinearColor GateAmber(1.0f, 0.39f, 0.025f, 1.f);
        const FLinearColor TableColor(0.004f, 0.004f, 0.005f, 1.f);
        const FLinearColor RimColor(0.045f, 0.042f, 0.040f, 1.f);
        const FLinearColor GantryMetal(0.20f, 0.22f, 0.26f, 1.f);

        constexpr double TerrainMargin = 170.;
        constexpr int32 TerrainCells = 120;
        constexpr double CoarseStep = 8;
        constexpr double RoadLift = 2.4;
        constexpr double KerbWidth = 5.4;
        constexpr double KerbLift = 1.0;

        double Smooth01(double T)
        {
            T = FMath::Clamp(T, 0., 1.);
            return T * T * (3. - 2. * T);
        }

        FVector2D Lateral(const FTrackVisualData& Track, int32 I)
        {
            const int32 N = Track.Points.Num();
            const FVector2D T = (Track.Points[(I + 1) % N] - Track.Points[(I + N - 1) % N]).GetSafeNormal();
            return FVector2D(-T.Y, T.X);
        }

        FVector RoadNormal(const FTrackVisualData& Track, int32 I)
        {
            const int32 N = Track.Points.Num();
            const int32 Prev = (I + N - 1) % N, Next = (I + 1) % N;
            const FVector2D T = (Track.Points[Next] - Track.Points[Prev]).GetSafeNormal();
            const double Span = FVector2D::Distance(Track.Points[Next], Track.Points[Prev]);
            const double Z0 = MapHeightAt(Track.Points[Prev].X, Track.Points[Prev].Y);
            const double Z1 = MapHeightAt(Track.Points[Next].X, Track.Points[Next].Y);
            // The lighting normal tilts across the relief only very slightly.
            const double Slope = Span > 1.e-6 ? (Z1 - Z0) / Span : 0.;
            return FVector(-T.X * Slope, -T.Y * Slope, 1.).GetSafeNormal();
        }

        struct FTerrainField
        {
            const FTrackVisualData* Track = nullptr;
            TArray<FVector2D> CoarsePoints;
            TArray<double> CoarseHalfWidths;
            TArray<double> CoarseTrackZ;
            double TileHalfX = 0., TileHalfY = 0.;

            void Init(const FTrackVisualData& InTrack, double HalfX, double HalfY)
            {
                Track = &InTrack;
                TileHalfX = HalfX;
                TileHalfY = HalfY;
                const int32 N = InTrack.Points.Num();
                const int32 Step = FMath::Max(1, int32(CoarseStep));
                for (int32 I = 0; I < N; I += Step)
                {
                    CoarsePoints.Add(InTrack.Points[I]);
                    CoarseHalfWidths.Add(InTrack.HalfWidths[I]);
                    CoarseTrackZ.Add(MapHeightAt(InTrack.Points[I].X, InTrack.Points[I].Y) + RoadLift);
                }
            }

            // Returns nearest coarse track distance, half width and road top height.
            double Nearest(double X, double Y, double& OutHalfWidth, double& OutRoadZ) const
            {
                double Best = TNumericLimits<double>::Max();
                int32 BestIndex = 0;
                for (int32 I = 0; I < CoarsePoints.Num(); ++I)
                {
                    const double D = FVector2D::DistSquared(FVector2D(X, Y), CoarsePoints[I]);
                    if (D < Best)
                    {
                        Best = D;
                        BestIndex = I;
                    }
                }
                OutHalfWidth = CoarseHalfWidths[BestIndex];
                OutRoadZ = CoarseTrackZ[BestIndex];
                return FMath::Sqrt(Best);
            }

            double Height(double X, double Y) const
            {
                const double Base = MapHeightAt(X, Y);
                double HalfWidth = 0., RoadZ = 0.;
                const double Distance = Nearest(X, Y, HalfWidth, RoadZ);
                const double Influence = 1. - Smooth01((Distance - (HalfWidth + 5.)) / 27.);
                if (Influence <= 0.) return Base;
                return FMath::Lerp(Base, RoadZ - 1.9, Influence);
            }
        };

        void AddQuad(FMeshSection& Mesh, int32 A, int32 B, int32 C, int32 D, const FVector& Outward = FVector::UpVector)
        {
            Mesh.QuadFacing(A, B, C, D, Outward);
        }

        FLinearColor TurfColor(double X, double Y, double Distance, double HalfWidth)
        {
            const double Field = 0.5 + 0.5 * FMath::Sin(X * 0.0042 + FMath::Sin(Y * 0.0031) * 1.6)
                * FMath::Cos(Y * 0.0036 + 0.7);
            const double Cloud = 0.5 + 0.5 * FMath::Sin((X + Y) * 0.0061 + 1.9);
            FLinearColor C = FMath::Lerp(TurfDark, TurfMid, Field * 0.75 + Cloud * 0.25);
            const double Light = Smooth01((Field * 0.55 + Cloud * 0.45 - 0.55) / 0.35);
            C = FMath::Lerp(C, TurfLight, Light * 0.55);
            // Subtle arable patches far from the circuit, echoing the venue fields.
            const double Far = Smooth01((Distance - (HalfWidth + 190.)) / 80.);
            const double Patch = 0.5 + 0.5 * FMath::Sin(X * 0.011 + 1.2) * FMath::Sin(Y * 0.008 + 0.4);
            if (Far > 0.) C = FMath::Lerp(C, Arable, Far * Smooth01((Patch - 0.35) / 0.4) * 0.55);
            // Darker mown verge hugging the circuit.
            const double Verge = 1. - Smooth01((Distance - (HalfWidth + 3.)) / 24.);
            C = FMath::Lerp(C, VergeEarth, Verge * 0.75);
            C.A = 1.f;
            return C;
        }

        void AddTree(FMeshSection& Section, const FVector& Base, double Height, double Radius,
                     const FLinearColor& Leaf)
        {
            // Trunk: four-sided pillar.
            const double Tw = Radius * 0.16;
            const double TrunkTop = Height * 0.42;
            const FVector B = Base;
            const FLinearColor Bark(0.055f, 0.038f, 0.022f, 1.f);
            for (int32 Side = 0; Side < 4; ++Side)
            {
                const double A0 = Side * UE_DOUBLE_PI * 0.5;
                const double A1 = A0 + UE_DOUBLE_PI * 0.5;
                const FVector D0(FMath::Cos(A0), FMath::Sin(A0), 0.);
                const FVector D1(FMath::Cos(A1), FMath::Sin(A1), 0.);
                const FVector N((D0 + D1).GetSafeNormal());
                const int32 V0 = Section.AddVertex(B + D0 * Tw, N, Bark);
                const int32 V1 = Section.AddVertex(B + D1 * Tw, N, Bark);
                const int32 V2 = Section.AddVertex(B + D1 * Tw + FVector(0, 0, TrunkTop), N, Bark);
                const int32 V3 = Section.AddVertex(B + D0 * Tw + FVector(0, 0, TrunkTop), N, Bark);
                Section.QuadFacing(V0, V1, V2, V3, N);
            }
            // Broadleaf crown: two stacked six-sided bipyramids.
            const FLinearColor LeafDark = Leaf * 0.72f;
            for (int32 Tier = 0; Tier < 2; ++Tier)
            {
                const double CenterZ = Height * (Tier == 0 ? 0.58 : 0.78);
                const double R = Radius * (Tier == 0 ? 1.0 : 0.68);
                const double H = Height * (Tier == 0 ? 0.34 : 0.26);
                const FLinearColor C0 = Tier == 0 ? Leaf : LeafDark;
                const FVector Top(Base.X, Base.Y, Base.Z + CenterZ + H);
                const FVector Bottom(Base.X, Base.Y, Base.Z + CenterZ - H);
                constexpr int32 Sides = 6;
                for (int32 S = 0; S < Sides; ++S)
                {
                    const double A0 = (S + 0.5) * UE_DOUBLE_PI * 2. / Sides;
                    const double A1 = (S + 1.5) * UE_DOUBLE_PI * 2. / Sides;
                    const FVector P0(Base.X + FMath::Cos(A0) * R, Base.Y + FMath::Sin(A0) * R, Base.Z + CenterZ);
                    const FVector P1(Base.X + FMath::Cos(A1) * R, Base.Y + FMath::Sin(A1) * R, Base.Z + CenterZ);
                    const FVector NA = (P0 - Top).GetSafeNormal() + FVector(FMath::Cos(A0), FMath::Sin(A0), 0.4);
                    const FVector NB = (P1 - Top).GetSafeNormal() + FVector(FMath::Cos(A1), FMath::Sin(A1), 0.4);
                    const int32 VT = Section.AddVertex(Top, NA.GetSafeNormal(), C0);
                    const int32 V0 = Section.AddVertex(P0, NA.GetSafeNormal(), C0);
                    const int32 V1 = Section.AddVertex(P1, NB.GetSafeNormal(), C0);
                    Section.TriFacing(VT, V0, V1, NA + NB);
                    const FVector ND = (Bottom - P0).GetSafeNormal() + FVector(FMath::Cos(A0), FMath::Sin(A0), -0.3);
                    const int32 VB = Section.AddVertex(Bottom, ND.GetSafeNormal(), LeafDark);
                    Section.TriFacing(V0, VB, V1, NA + NB - FVector(0, 0, 1.2));
                }
            }
        }
    }

    int32 FMeshSection::AddVertex(const FVector& Position, const FVector& Normal, const FLinearColor& Color,
                                  const FVector& Tangent)
    {
        const int32 Index = Positions.Add(Position);
        Normals.Add(Normal);
        Colors.Add(Color);
        UVs.Add(FVector2D(Position.X * 0.01, Position.Y * 0.01));
        Tangents.Emplace(Tangent, false);
        return Index;
    }

    void FMeshSection::Tri(int32 A, int32 B, int32 C)
    {
        Indices.Append({A, B, C});
    }

    void FMeshSection::Quad(int32 A, int32 B, int32 C, int32 D)
    {
        Indices.Append({A, B, C, A, C, D});
    }

    void FMeshSection::TriFacing(int32 A, int32 B, int32 C, const FVector& Outward)
    {
        // Current Tri winding has front normal (C-A) ^ (B-A).
        if ((((Positions[C] - Positions[A]) ^ (Positions[B] - Positions[A])) | Outward) >= 0.)
            Tri(A, B, C);
        else
            Tri(A, C, B);
    }

    void FMeshSection::QuadFacing(int32 A, int32 B, int32 C, int32 D, const FVector& Outward)
    {
        // Current Quad winding has front normal (D-A) ^ (B-A).
        if ((((Positions[D] - Positions[A]) ^ (Positions[B] - Positions[A])) | Outward) >= 0.)
            Quad(A, B, C, D);
        else
            Quad(A, D, C, B);
    }

    float MapHeightAt(double X, double Y)
    {
        auto Raw = [](double PX, double PY)
        {
            return 18.0 * FMath::Sin(PX * 0.0022 + 0.6) * FMath::Cos(PY * 0.0026 - 0.35)
                + 9.5 * FMath::Sin((PX + PY) * 0.0017 + 1.2)
                + 5.0 * FMath::Cos((PX - PY) * 0.0031 + 0.4);
        };
        static const double Zero = Raw(0., 0.);
        return float(Raw(X, Y) - Zero);
    }

    bool BuildTrackVisualData(const FTrackEntry& Entry, FTrackVisualData& Out)
    {
        Out = FTrackVisualData();
        Out.TrackId = Entry.Id;
        if (!Entry.Id.Equals(TEXT("silverstone-2024-gp"), ESearchCase::IgnoreCase)) return false;

        const TourCircuit::FLayout Course;
        const int32 N = Course.Line.Num();
        if (N < 3) return false;
        FVector2D Min(TNumericLimits<double>::Max(), TNumericLimits<double>::Max());
        FVector2D Max(-TNumericLimits<double>::Max(), -TNumericLimits<double>::Max());
        for (int32 I = 0; I < N; ++I)
        {
            const FVector2D P(Course.Line[I].X, Course.Line[I].Y);
            Min = FVector2D(FMath::Min(Min.X, P.X), FMath::Min(Min.Y, P.Y));
            Max = FVector2D(FMath::Max(Max.X, P.X), FMath::Max(Max.Y, P.Y));
        }
        const FVector2D Mid = (Min + Max) * 0.5;

        Out.Points.SetNumUninitialized(N);
        Out.HalfWidths.SetNumUninitialized(N);
        Out.RealHalfWidthM.SetNumUninitialized(N);
        double RealLengthCm = 0.;
        FVector2D DisplayMin(TNumericLimits<double>::Max(), TNumericLimits<double>::Max());
        FVector2D DisplayMax(-TNumericLimits<double>::Max(), -TNumericLimits<double>::Max());
        for (int32 I = 0; I < N; ++I)
        {
            const FVector2D Real(Course.Line[I].X, Course.Line[I].Y);
            const FVector2D P = (Real - Mid) * MapDisplayScale;
            Out.Points[I] = P;
            Out.RealHalfWidthM[I] = Course.Width(I) * 0.01;
            Out.HalfWidths[I] = Course.Width(I) * MapDisplayScale * MapWidthExaggeration;
            DisplayMin = FVector2D(FMath::Min(DisplayMin.X, P.X), FMath::Min(DisplayMin.Y, P.Y));
            DisplayMax = FVector2D(FMath::Max(DisplayMax.X, P.X), FMath::Max(DisplayMax.Y, P.Y));
            RealLengthCm += FVector2D::Distance(Real, FVector2D(Course.Line[(I + 1) % N].X, Course.Line[(I + 1) % N].Y));
        }
        Out.BoundsMin = DisplayMin;
        Out.BoundsMax = DisplayMax;
        Out.RealLengthM = RealLengthCm * 0.01;
        double DisplayLength = 0.;
        for (int32 I = 0; I < N; ++I)
            DisplayLength += FVector2D::Distance(Out.Points[I], Out.Points[(I + 1) % N]);
        Out.Length = DisplayLength;

        Out.Bends.Reset();
        for (int32 B = 0; B < Course.Bends.Num(); ++B)
        {
            const TourCircuit::FBend& Bend = Course.Bends[B];
            FTrackBendVisual Visual;
            Visual.Label = Entry.BendLabels.IsValidIndex(B) ? Entry.BendLabels[B] : FString::Printf(TEXT("T%02d"), B + 1);
            Visual.Entry = Bend.Entry * MapDisplayScale;
            Visual.Exit = Bend.Exit * MapDisplayScale;
            Visual.SignedAngle = Bend.SignedAngle;
            Visual.bRight = Bend.SignedAngle > 0.;
            Visual.StartIndex = FMath::Clamp(Course.Sample(Bend.Entry), 0, N - 1);
            Visual.EndIndex = FMath::Clamp(Course.Sample(Bend.Exit), 0, N - 1);
            double Peak = -1.;
            Visual.ApexIndex = (Visual.StartIndex + Visual.EndIndex) / 2;
            for (int32 I = Visual.StartIndex; I <= Visual.EndIndex; ++I)
            {
                const double K = (Course.Along(I + 4) - Course.Along(I - 4)).Size() / (8. * Course.Spacing);
                if (K > Peak)
                {
                    Peak = K;
                    Visual.ApexIndex = I;
                }
            }
            Out.Bends.Add(Visual);
        }
        return true;
    }

    FMapMesh BuildTrackMapMesh(const FTrackVisualData& Track)
    {
        FMapMesh Mesh;
        const int32 N = Track.Points.Num();
        if (N < 3 || Track.HalfWidths.Num() != N) return Mesh;

        const double TileHalfX = (Track.BoundsMax.X - Track.BoundsMin.X) * 0.5 + TerrainMargin;
        const double TileHalfY = (Track.BoundsMax.Y - Track.BoundsMin.Y) * 0.5 + TerrainMargin;
        Mesh.Center = FVector2D(Track.BoundsMin.X + TileHalfX, Track.BoundsMin.Y + TileHalfY);
        Mesh.FitWidth = float(TileHalfX * 2.);
        Mesh.FitHeight = float(TileHalfY * 2.);

        FTerrainField Field;
        Field.Init(Track, TileHalfX, TileHalfY);

        // ---- Terrain grid ----
        const int32 CellsX = TerrainCells;
        const int32 CellsY = FMath::Clamp(FMath::RoundToInt(TerrainCells * TileHalfY / TileHalfX), 80, 160);
        const int32 Row = CellsX + 1;
        TArray<double> GridZ;
        GridZ.SetNumUninitialized(Row * (CellsY + 1));
        double MinZ = TNumericLimits<double>::Max(), MaxZ = -TNumericLimits<double>::Max();
        for (int32 J = 0; J <= CellsY; ++J)
        {
            const double Y = FMath::Lerp(-TileHalfY, TileHalfY, double(J) / CellsY);
            for (int32 I = 0; I <= CellsX; ++I)
            {
                const double X = FMath::Lerp(-TileHalfX, TileHalfX, double(I) / CellsX);
                const double Z = Field.Height(X, Y);
                GridZ[J * Row + I] = Z;
                MinZ = FMath::Min(MinZ, Z);
                MaxZ = FMath::Max(MaxZ, Z);
            }
        }
        Mesh.MinZ = float(MinZ);
        Mesh.MaxZ = float(MaxZ);
        Mesh.TableZ = float(MinZ - 56.);

        TArray<int32> GridIndex;
        GridIndex.SetNumUninitialized(Row * (CellsY + 1));
        for (int32 J = 0; J <= CellsY; ++J)
        {
            const double Y = FMath::Lerp(-TileHalfY, TileHalfY, double(J) / CellsY);
            for (int32 I = 0; I <= CellsX; ++I)
            {
                const double X = FMath::Lerp(-TileHalfX, TileHalfX, double(I) / CellsX);
                const int32 K = J * Row + I;
                const double Z = GridZ[K];
                const double ZL = GridZ[J * Row + FMath::Max(0, I - 1)];
                const double ZR = GridZ[J * Row + FMath::Min(CellsX, I + 1)];
                const double ZD = GridZ[FMath::Max(0, J - 1) * Row + I];
                const double ZU = GridZ[FMath::Min(CellsY, J + 1) * Row + I];
                const double DX = 2. * TileHalfX / CellsX;
                const double DY = 2. * TileHalfY / CellsY;
                const FVector Normal = FVector(-(ZR - ZL) / (2. * DX), -(ZU - ZD) / (2. * DY), 1.).GetSafeNormal();
                double HalfWidth = 0., RoadZ = 0.;
                const double Distance = Field.Nearest(X, Y, HalfWidth, RoadZ);
                const FLinearColor Color = TurfColor(X, Y, Distance, HalfWidth);
                GridIndex[K] = Mesh.Ground.AddVertex(FVector(X, Y, Z), Normal, Color, FVector(1, 0, 0));
            }
        }
        for (int32 J = 0; J < CellsY; ++J)
        {
            for (int32 I = 0; I < CellsX; ++I)
            {
                const int32 A = GridIndex[J * Row + I];
                const int32 B = GridIndex[J * Row + I + 1];
                const int32 C = GridIndex[(J + 1) * Row + I + 1];
                const int32 D = GridIndex[(J + 1) * Row + I];
                Mesh.Ground.QuadFacing(A, B, C, D, FVector::UpVector);
            }
        }

        // ---- Skirt around the diorama tile ----
        const double BottomZ = MinZ - 56.;
        auto AddSkirtWall = [&](const TArray<FVector2D>& Line, const FVector& Outward)
        {
            for (int32 I = 0; I + 1 < Line.Num(); ++I)
            {
                const FVector2D A2 = Line[I], B2 = Line[I + 1];
                const double ZA = Field.Height(A2.X, A2.Y);
                const double ZB = Field.Height(B2.X, B2.Y);
                const double ZA1 = FMath::Lerp(ZA, BottomZ, 0.12), ZB1 = FMath::Lerp(ZB, BottomZ, 0.12);
                const double ZA2 = FMath::Lerp(ZA, BottomZ, 0.42), ZB2 = FMath::Lerp(ZB, BottomZ, 0.42);
                const FLinearColor Top = FMath::Lerp(Soil, SkirtMid, 0.25f);
                const int32 A0 = Mesh.Ground.AddVertex(FVector(A2.X, A2.Y, ZA), Outward, FMath::Lerp(Soil, Top, 0.4f));
                const int32 B0 = Mesh.Ground.AddVertex(FVector(B2.X, B2.Y, ZB), Outward, FMath::Lerp(Soil, Top, 0.4f));
                const int32 A1 = Mesh.Ground.AddVertex(FVector(A2.X, A2.Y, ZA1), Outward, Top);
                const int32 B1 = Mesh.Ground.AddVertex(FVector(B2.X, B2.Y, ZB1), Outward, Top);
                const int32 A2v = Mesh.Ground.AddVertex(FVector(A2.X, A2.Y, ZA2), Outward, SkirtMid);
                const int32 B2v = Mesh.Ground.AddVertex(FVector(B2.X, B2.Y, ZB2), Outward, SkirtMid);
                const int32 A3 = Mesh.Ground.AddVertex(FVector(A2.X, A2.Y, BottomZ), Outward, SkirtLow);
                const int32 B3 = Mesh.Ground.AddVertex(FVector(B2.X, B2.Y, BottomZ), Outward, SkirtLow);
                Mesh.Ground.QuadFacing(A0, B0, B1, A1, Outward);
                Mesh.Ground.QuadFacing(A1, B1, B2v, A2v, Outward);
                Mesh.Ground.QuadFacing(A2v, B2v, B3, A3, Outward);
            }
        };
        TArray<FVector2D> Edge;
        const int32 Seg = 48;
        Edge.Reset();
        for (int32 I = 0; I <= Seg; ++I) Edge.Add(FVector2D(FMath::Lerp(-TileHalfX, TileHalfX, double(I) / Seg), -TileHalfY));
        AddSkirtWall(Edge, FVector(0, -1, 0));
        Edge.Reset();
        for (int32 I = 0; I <= Seg; ++I) Edge.Add(FVector2D(FMath::Lerp(TileHalfX, -TileHalfX, double(I) / Seg), TileHalfY));
        AddSkirtWall(Edge, FVector(0, 1, 0));
        Edge.Reset();
        for (int32 I = 0; I <= Seg; ++I) Edge.Add(FVector2D(-TileHalfX, FMath::Lerp(TileHalfY, -TileHalfY, double(I) / Seg)));
        AddSkirtWall(Edge, FVector(-1, 0, 0));
        Edge.Reset();
        for (int32 I = 0; I <= Seg; ++I) Edge.Add(FVector2D(TileHalfX, FMath::Lerp(-TileHalfY, TileHalfY, double(I) / Seg)));
        AddSkirtWall(Edge, FVector(1, 0, 0));

        // ---- Studio table under the diorama, with a thin emissive rim ring ----
        const double TableRadius = FMath::Sqrt(Mesh.FitWidth * Mesh.FitWidth + Mesh.FitHeight * Mesh.FitHeight) * 0.86 + 60.;
        {
            const double Z = Mesh.TableZ;
            const int32 Sides = 72;
            const int32 CenterIndex = Mesh.Road.AddVertex(FVector(0, 0, Z), FVector::UpVector, TableColor);
            TArray<int32> Ring;
            for (int32 I = 0; I < Sides; ++I)
            {
                const double A = 2. * UE_DOUBLE_PI * I / Sides;
                Ring.Add(Mesh.Road.AddVertex(FVector(FMath::Cos(A) * TableRadius, FMath::Sin(A) * TableRadius, Z),
                    FVector::UpVector, TableColor));
            }
            for (int32 I = 0; I < Sides; ++I)
                Mesh.Road.TriFacing(CenterIndex, Ring[I], Ring[(I + 1) % Sides], FVector::UpVector);
            const double RimR = TableRadius * 0.93;
            for (int32 I = 0; I < Sides; ++I)
            {
                const double A0 = 2. * UE_DOUBLE_PI * I / Sides, A1 = 2. * UE_DOUBLE_PI * (I + 1) / Sides;
                const double W = 1.6;
                const FVector P0(FMath::Cos(A0) * (RimR - W), FMath::Sin(A0) * (RimR - W), Z + 0.12);
                const FVector P1(FMath::Cos(A0) * (RimR + W), FMath::Sin(A0) * (RimR + W), Z + 0.12);
                const FVector P2(FMath::Cos(A1) * (RimR + W), FMath::Sin(A1) * (RimR + W), Z + 0.12);
                const FVector P3(FMath::Cos(A1) * (RimR - W), FMath::Sin(A1) * (RimR - W), Z + 0.12);
                const int32 A = Mesh.Lines.AddVertex(P0, FVector::UpVector, RimColor);
                const int32 B = Mesh.Lines.AddVertex(P1, FVector::UpVector, RimColor);
                const int32 C = Mesh.Lines.AddVertex(P2, FVector::UpVector, RimColor);
                const int32 D = Mesh.Lines.AddVertex(P3, FVector::UpVector, RimColor);
                AddQuad(Mesh.Lines, A, B, C, D, FVector::UpVector);
            }
        }

        // ---- Road ribbon, five lateral stations with road sides ----
        TArray<uint8> BendKerb;
        BendKerb.SetNumZeroed(N);
        TArray<float> BendParity;
        BendParity.SetNumZeroed(N);
        for (const FTrackBendVisual& Bend : Track.Bends)
        {
            const int32 From = WrapIndex(Bend.StartIndex - 3, N);
            const int32 To = WrapIndex(Bend.EndIndex + 3, N);
            int32 I = From;
            for (int32 Guard = 0; Guard <= N; ++Guard)
            {
                BendKerb[I] = 1;
                const int32 Span = ((I - From + N) % N) / 3;
                BendParity[I] = float(Span % 2);
                if (I == To) break;
                I = (I + 1) % N;
            }
        }
        TArray<int32> RoadLeftOuter, RoadLeftMid, RoadMidCenter, RoadRightMid, RoadRightOuter;
        RoadLeftOuter.SetNumUninitialized(N); RoadLeftMid.SetNumUninitialized(N);
        RoadMidCenter.SetNumUninitialized(N);
        RoadRightMid.SetNumUninitialized(N); RoadRightOuter.SetNumUninitialized(N);
        TArray<int32> SideLowL, SideLowR;
        SideLowL.SetNumUninitialized(N); SideLowR.SetNumUninitialized(N);
        for (int32 I = 0; I < N; ++I)
        {
            const FVector2D L = Lateral(Track, I);
            const FVector2D P = Track.Points[I];
            const double W = Track.HalfWidths[I];
            const double ZBase = MapHeightAt(P.X, P.Y) + RoadLift;
            const FVector Normal = RoadNormal(Track, I);
            const FVector2D Tangent = FVector2D(Normal.Y, -Normal.X).GetSafeNormal();
            const FVector Tangent3(Tangent.X, Tangent.Y, 0.);
            const double Shade = 0.5 + 0.5 * FMath::Sin(I * 0.37);
            const FLinearColor EdgeC = FMath::Lerp(AsphaltDark, AsphaltEdge, 0.45f + 0.25f * float(Shade));
            const FLinearColor MidC = AsphaltDark * (0.84f + 0.10f * float(Shade));
            auto Add = [&](double LateralPos, double ExtraZ, const FLinearColor& C, const FVector& N)
            {
                return Mesh.Road.AddVertex(FVector(P.X + L.X * LateralPos, P.Y + L.Y * LateralPos, ZBase + ExtraZ),
                    N, C, Tangent3);
            };
            RoadLeftOuter[I] = Add(-W, 0., EdgeC, Normal);
            RoadLeftMid[I] = Add(-W * 0.55, 0., FMath::Lerp(EdgeC, MidC, 0.6f), Normal);
            RoadMidCenter[I] = Add(0., 0., MidC, Normal);
            RoadRightMid[I] = Add(W * 0.55, 0., FMath::Lerp(EdgeC, MidC, 0.6f), Normal);
            RoadRightOuter[I] = Add(W, 0., EdgeC, Normal);
            const FVector SideNormalL(-L.X, -L.Y, 0.), SideNormalR(L.X, L.Y, 0.);
            const FLinearColor SideColor(0.007f, 0.008f, 0.011f, 1.f);
            SideLowL[I] = Mesh.Road.AddVertex(FVector(P.X - L.X * W, P.Y - L.Y * W, ZBase - 2.4), SideNormalL, SideColor, Tangent3);
            SideLowR[I] = Mesh.Road.AddVertex(FVector(P.X + L.X * W, P.Y + L.Y * W, ZBase - 2.4), SideNormalR, SideColor, Tangent3);
        }
        for (int32 I = 0; I < N; ++I)
        {
            const int32 J = (I + 1) % N;
            auto Strip = [&](const TArray<int32>& A, const TArray<int32>& B)
            {
                AddQuad(Mesh.Road, A[I], A[J], B[J], B[I], FVector::UpVector);
            };
            Strip(RoadLeftOuter, RoadLeftMid);
            Strip(RoadLeftMid, RoadMidCenter);
            Strip(RoadMidCenter, RoadRightMid);
            Strip(RoadRightMid, RoadRightOuter);
            AddQuad(Mesh.Road, RoadLeftOuter[I], RoadLeftOuter[J], SideLowL[J], SideLowL[I], Mesh.Road.Normals[RoadLeftOuter[I]]);
            AddQuad(Mesh.Road, RoadRightOuter[I], RoadRightOuter[J], SideLowR[J], SideLowR[I], Mesh.Road.Normals[RoadRightOuter[I]]);
        }

        // ---- Kerbs inside bends, raised red/white alternating blocks ----
        for (int32 I = 0; I < N; ++I)
        {
            if (!BendKerb[I]) continue;
            const int32 J = (I + 1) % N;
            if (!BendKerb[J]) continue;
            const double Parity = BendParity[I];
            const FLinearColor Color = Parity > 0.5f ? KerbWhite : KerbRed;
            const FVector Normal = RoadNormal(Track, I);
            const FVector2D L = Lateral(Track, I);
            const double W = Track.HalfWidths[I];
            const FVector2D P = Track.Points[I];
            const double ZTop = MapHeightAt(P.X, P.Y) + RoadLift + KerbLift;
            for (int32 Side = -1; Side <= 1; Side += 2)
            {
                // Side -1 uses left lateral (-L), side +1 uses right (+L).
                const double In = Side * W, Out = Side * (W + KerbWidth);
                const double ZIn = MapHeightAt(P.X + L.X * In, P.Y + L.Y * In) + RoadLift + KerbLift;
                const double ZOut = ZTop + 0.5;
                auto AddK = [&](int32 Sample, double LateralPos, double Z)
                {
                    const FVector2D Q = Track.Points[Sample] + Lateral(Track, Sample) * LateralPos;
                    return Mesh.Kerbs.AddVertex(FVector(Q.X, Q.Y, Z), Normal, Color);
                };
                const double Wj = Track.HalfWidths[J];
                const FVector2D Lj = Lateral(Track, J);
                const double WInJ = MapHeightAt(Track.Points[J].X + Lj.X * Side * Wj, Track.Points[J].Y + Lj.Y * Side * Wj) + RoadLift + KerbLift;
                const double ZJOut = MapHeightAt(Track.Points[J].X, Track.Points[J].Y) + RoadLift + KerbLift + 0.5;
                const int32 A = AddK(I, In, ZIn);
                const int32 B = AddK(I, Out, ZOut);
                const int32 C = AddK(J, Side * (Wj + KerbWidth), ZJOut);
                const int32 D = AddK(J, Side * Wj, WInJ);
                AddQuad(Mesh.Kerbs, A, B, C, D, FVector::UpVector);
                // Outer kerb face, dropping toward the verge.
                const FVector OutNormal(Side * L.X, Side * L.Y, 0.);
                const FVector2D PosOut = Track.Points[I] + L * Out;
                const int32 E = Mesh.Kerbs.AddVertex(FVector(PosOut.X, PosOut.Y, ZOut), OutNormal, Color);
                const FVector2D QJ = Track.Points[J] + Lj * (Side * (Wj + KerbWidth));
                const int32 F = Mesh.Kerbs.AddVertex(FVector(QJ.X, QJ.Y, ZJOut), OutNormal, Color);
                const int32 G = Mesh.Kerbs.AddVertex(FVector(QJ.X, QJ.Y, ZJOut - 2.4), OutNormal, Color * 0.55f);
                const int32 H = Mesh.Kerbs.AddVertex(FVector(PosOut.X, PosOut.Y, ZOut - 2.4), OutNormal, Color * 0.55f);
                AddQuad(Mesh.Kerbs, E, F, G, H, OutNormal);
            }
        }

        // ---- Emissive lines: sector edges, centre dash, gates, checker, markers ----
        for (int32 I = 0; I < N; ++I)
        {
            const int32 J = (I + 1) % N;
            const int32 Sector = FMath::Clamp(int32(double(I) / N >= Track.SectorFractions[1] ? 2 :
                (double(I) / N >= Track.SectorFractions[0] ? 1 : 0)), 0, 2);
            const FLinearColor EdgeColor = SectorColor[Sector];
            const FVector Normal = RoadNormal(Track, I);
            for (int32 Side = -1; Side <= 1; Side += 2)
            {
                auto AddL = [&](int32 Sample, double LateralPos, double ExtraZ, const FLinearColor& C)
                {
                    const FVector2D L = Lateral(Track, Sample);
                    const FVector2D P = Track.Points[Sample];
                    const double W = Track.HalfWidths[Sample];
                    const FVector2D Q = P + L * (Side * LateralPos);
                    return Mesh.Lines.AddVertex(FVector(Q.X, Q.Y, MapHeightAt(Q.X, Q.Y) + RoadLift + ExtraZ), Normal, C);
                };
                auto AddEdge = [&](int32 Sample, double OffsetIn, double ExtraZ, const FLinearColor& C)
                {
                    const double W = Track.HalfWidths[Sample];
                    return AddL(Sample, W - OffsetIn, ExtraZ, C);
                };
                // Edge racing line, 1.1 display-cm wide just inside the asphalt edge.
                const int32 A = AddEdge(I, 2.2, 0.30, EdgeColor);
                const int32 B = AddEdge(I, 0.25, 0.30, EdgeColor);
                const int32 C = AddEdge(J, 0.25, 0.30, EdgeColor);
                const int32 D = AddEdge(J, 2.2, 0.30, EdgeColor);
                AddQuad(Mesh.Lines, A, B, C, D, Normal);
                // Centre dashed line: 3 samples on, 5 off.
                if ((I % 8) < 3)
                {
                    auto AddCenter = [&](int32 Sample, double Across, double ExtraZ)
                    {
                        const FVector2D L = Lateral(Track, Sample);
                        const FVector2D Q = Track.Points[Sample] + L * Across;
                        return Mesh.Lines.AddVertex(FVector(Q.X, Q.Y, MapHeightAt(Q.X, Q.Y) + RoadLift + ExtraZ),
                            Normal, CenterDash);
                    };
                    const int32 M0 = AddCenter(I, -0.55, 0.28), M1 = AddCenter(I, 0.55, 0.28);
                    const int32 M2 = AddCenter(J, 0.55, 0.28), M3 = AddCenter(J, -0.55, 0.28);
                    AddQuad(Mesh.Lines, M0, M1, M2, M3, Normal);
                }
            }
        }

        // Start/finish checker and sector gate bars.
        auto AddCrossBar = [&](int32 Sample, double HalfAlong, int32 Columns, bool bChecker, const FLinearColor& Uniform)
        {
            const int32 J = (Sample + 1) % N;
            const int32 Prev = (Sample + N - 1) % N;
            const FVector2D T = (Track.Points[J] - Track.Points[Prev]).GetSafeNormal();
            const FVector2D L = Lateral(Track, Sample);
            const double W = Track.HalfWidths[Sample];
            const FVector Normal = RoadNormal(Track, Sample);
            for (int32 C = 0; C < Columns; ++C)
            {
                const double U0 = -W + 2. * W * C / Columns;
                const double U1 = -W + 2. * W * (C + 1) / Columns;
                for (int32 R = 0; R < (bChecker ? 2 : 1); ++R)
                {
                    const double A0 = bChecker ? (R == 0 ? -HalfAlong : 0.) : -HalfAlong;
                    const double A1 = bChecker ? (R == 0 ? 0. : HalfAlong) : HalfAlong;
                    const FLinearColor Color = bChecker ? (((C + R) % 2) ? CheckerLight : CheckerDark) : Uniform;
                    auto AddG = [&](double Across, double Along)
                    {
                        const FVector2D Q = Track.Points[Sample] + L * Across + T * Along;
                        return Mesh.Lines.AddVertex(FVector(Q.X, Q.Y, MapHeightAt(Q.X, Q.Y) + RoadLift + 0.62), Normal, Color);
                    };
                    const int32 V0 = AddG(U0, A0), V1 = AddG(U1, A0), V2 = AddG(U1, A1), V3 = AddG(U0, A1);
                    AddQuad(Mesh.Lines, V0, V1, V2, V3, Normal);
                }
            }
        };
        AddCrossBar(0, 4.0, 10, true, CheckerLight);
        for (int32 S = 0; S < 2; ++S)
        {
            const int32 Sample = FMath::Clamp(FMath::RoundToInt(Track.SectorFractions[S] * N), 2, N - 3);
            AddCrossBar(Sample, 0.55, 1, false, S == 0 ? SectorColor[0] : SectorColor[1]);
        }

        // Corner apex marker diamonds, floating over the outside of each bend.
        for (const FTrackBendVisual& Bend : Track.Bends)
        {
            const int32 Apex = Bend.ApexIndex;
            const FVector2D P = Track.Points[Apex];
            const FVector2D L = Lateral(Track, Apex);
            const double Side = Bend.bRight ? -1. : 1.; // outside of the corner
            const double Across = Side * (Track.HalfWidths[Apex] + 8.5);
            const FVector Base(P.X + L.X * Across, P.Y + L.Y * Across, MapHeightAt(P.X, P.Y) + RoadLift + 8.5);
            const double R = 5.2, H = 7.6;
            const FVector Top = Base + FVector(0, 0, H), Bottom = Base - FVector(0, 0, H);
            const FLinearColor Color = MarkerGold;
            constexpr int32 Sides = 4;
            for (int32 S = 0; S < Sides; ++S)
            {
                const double A0 = S * UE_DOUBLE_PI * 0.5 + UE_DOUBLE_PI * 0.25;
                const double A1 = A0 + UE_DOUBLE_PI * 0.5;
                const FVector P0(Base.X + FMath::Cos(A0) * R, Base.Y + FMath::Sin(A0) * R, Base.Z);
                const FVector P1(Base.X + FMath::Cos(A1) * R, Base.Y + FMath::Sin(A1) * R, Base.Z);
                const FVector N0(FMath::Cos(A0), FMath::Sin(A0), 0.8), N1(FMath::Cos(A1), FMath::Sin(A1), 0.8);
                const int32 VT = Mesh.Lines.AddVertex(Top, (N0 + N1).GetSafeNormal(), Color);
                const int32 V0 = Mesh.Lines.AddVertex(P0, N0.GetSafeNormal(), Color);
                const int32 V1 = Mesh.Lines.AddVertex(P1, N1.GetSafeNormal(), Color);
                Mesh.Lines.TriFacing(VT, V0, V1, N0 + N1);
                const int32 VB = Mesh.Lines.AddVertex(Bottom, (N0 + N1 - FVector(0, 0, 1.6)).GetSafeNormal(), Color * 0.5f);
                Mesh.Lines.TriFacing(V0, VB, V1, N0 + N1 - FVector(0, 0, 1.6));
            }
        }

        // ---- Start/finish gantry: metal pylons and beam plus an emissive strip ----
        {
            const FVector2D C = Track.Points[0];
            const FVector2D L = Lateral(Track, 0);
            const double W = Track.HalfWidths[0];
            const double ZRoad = MapHeightAt(C.X, C.Y) + RoadLift;
            const double TopZ = ZRoad + 34.;
            const FVector Fwd3(L.Y, -L.X, 0.);
            auto Box = [&](FMeshSection& Section, const FVector& Center, const FVector& AxisX, const FVector& AxisY,
                           const FVector& AxisZ, const FLinearColor& Color)
            {
                // AxisX/Y/Z are half extents.
                for (int32 S = -1; S <= 1; S += 2)
                {
                    auto Face = [&](const FVector& A, const FVector& B, const FVector& Cc, const FVector& D, const FVector& N)
                    {
                        const int32 V0 = Section.AddVertex(A, N, Color);
                        const int32 V1 = Section.AddVertex(B, N, Color);
                        const int32 V2 = Section.AddVertex(Cc, N, Color);
                        const int32 V3 = Section.AddVertex(D, N, Color);
                        AddQuad(Section, V0, V1, V2, V3, N);
                    };
                    FVector O = Center + AxisX * S;
                    Face(O - AxisY - AxisZ, O + AxisY - AxisZ, O + AxisY + AxisZ, O - AxisY + AxisZ, (AxisX * S).GetSafeNormal());
                    O = Center + AxisY * S;
                    Face(O - AxisX - AxisZ, O + AxisX - AxisZ, O + AxisX + AxisZ, O - AxisX + AxisZ, (AxisY * S).GetSafeNormal());
                    O = Center + AxisZ * S;
                    Face(O - AxisX - AxisY, O + AxisX - AxisY, O + AxisX + AxisY, O - AxisX + AxisY, (AxisZ * S).GetSafeNormal());
                }
            };
            const double PylonHalf = 1.5;
            for (int32 Side = -1; Side <= 1; Side += 2)
            {
                const double Across = Side * (W + 8.5);
                const FVector2D Base2 = C + L * Across;
                const double ZBase = Field.Height(Base2.X, Base2.Y);
                const double Height = TopZ - ZBase + 2.0;
                const FVector Center(Base2.X, Base2.Y, ZBase + Height * 0.5);
                Box(Mesh.Accents, Center, FVector(PylonHalf, 0, 0), FVector(0, PylonHalf, 0), FVector(0, 0, Height * 0.5), GantryMetal);
                Box(Mesh.Accents, FVector(Base2.X, Base2.Y, ZBase + 1.2), FVector(PylonHalf * 2.6, 0, 0),
                    FVector(0, PylonHalf * 2.6, 0), FVector(0, 0, 1.2), GantryMetal * 0.85f);
            }
            const double Span = 2. * (W + 8.5);
            const FVector BeamCenter(C.X, C.Y, TopZ);
            Box(Mesh.Accents, BeamCenter, FVector(L.X * Span * 0.5, L.Y * Span * 0.5, 0), FVector(Fwd3.X * 1.6, Fwd3.Y * 1.6, 0),
                FVector(0, 0, 2.4), GantryMetal);
            // Amber start notch on top of the beam, visible from overhead.
            const FVector StripCenter(C.X, C.Y, TopZ + 3.0);
            Box(Mesh.Lines, StripCenter, FVector(L.X * Span * 0.46, L.Y * Span * 0.46, 0), FVector(Fwd3.X * 4.0, Fwd3.Y * 4.0, 0),
                FVector(0, 0, 0.55), GateAmber);
        }

        // ---- Parkland trees on the relief ----
        {
            uint32 Seed = 0x51A7E51u;
            auto Rand = [&Seed]()
            {
                Seed = Seed * 1664525u + 1013904223u;
                return double((Seed >> 8) & 0xFFFFFF) / double(0xFFFFFF);
            };
            int32 Planted = 0;
            for (int32 Try = 0; Try < 260 && Planted < 74; ++Try)
            {
                const double X = FMath::Lerp(-TileHalfX + 46., TileHalfX - 46., Rand());
                const double Y = FMath::Lerp(-TileHalfY + 46., TileHalfY - 46., Rand());
                double Best = TNumericLimits<double>::Max();
                double NearHalfWidth = 0.;
                for (int32 I = 0; I < N; I += 16)
                {
                    const double D = FVector2D::DistSquared(FVector2D(X, Y), Track.Points[I]);
                    if (D < Best)
                    {
                        Best = D;
                        NearHalfWidth = Track.HalfWidths[I];
                    }
                }
                const double Distance = FMath::Sqrt(Best);
                if (Distance < NearHalfWidth + 42.) continue;
                // Keep the start/finish gantry and its camera sightline clear.
                if (FVector2D::Distance(FVector2D(X, Y), Track.Points[0]) < 110.) continue;
                const double Z = Field.Height(X, Y);
                const double Height = 19. + 12. * Rand();
                const double Radius = 6.2 + 4.0 * Rand();
                const double Tone = Rand();
                const FLinearColor Leaf = FMath::Lerp(FLinearColor(0.012f, 0.015f, 0.019f, 1.f),
                    FLinearColor(0.055f, 0.057f, 0.066f, 1.f), Tone);
                AddTree(Mesh.Ground, FVector(X, Y, Z), Height, Radius, Leaf);
                ++Planted;
            }
        }

        // ---- Animated pulse path along the centreline ----
        {
            const int32 Step = 4;
            Mesh.PulsePath.Reset();
            Mesh.PulseWidths.Reset();
            Mesh.PulseArc.Reset();
            double Arc = 0.;
            for (int32 I = 0; I < N; I += Step)
            {
                const FVector2D P = Track.Points[I];
                const FVector Pos(P.X, P.Y, MapHeightAt(P.X, P.Y) + RoadLift + 1.1);
                if (!Mesh.PulsePath.IsEmpty())
                    Arc += FVector::Dist(Mesh.PulsePath.Last(), Pos);
                Mesh.PulsePath.Add(Pos);
                Mesh.PulseWidths.Add(float(Track.HalfWidths[I] * 0.58));
                Mesh.PulseArc.Add(float(Arc));
            }
            Mesh.PulseLength = float(Track.Length * 0.075);
            if (Mesh.PulsePath.Num() > 0)
            {
                const FVector First = Mesh.PulsePath[0];
                const float FirstWidth = Mesh.PulseWidths[0];
                Arc += FVector::Dist(Mesh.PulsePath.Last(), First);
                // Close the loop.
                Mesh.PulsePath.Add(First);
                Mesh.PulseWidths.Add(FirstWidth);
                Mesh.PulseArc.Add(float(Arc));
            }
        }
        return Mesh;
    }
}
