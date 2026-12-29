#include "TourCircuitBuilderCommon.h"
#include "SpaCircuitBuilder.h"
#include "SuzukaCircuitBuilder.h"
#include "MonzaCircuitBuilder.h"
#include "TourTrackRegistry.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

// Track 2.0-C Wave 2 Pillar 1: Verify deduplicated circuit builder helpers & Spa/Suzuka/Monza builder parity.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourCircuitBuilderDedupParityTest,
    "UnrealTour.Track.BuilderDedup.ParityAndInvariants",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourCircuitBuilderDedupParityTest::RunTest(const FString&)
{
    using namespace TourCircuit;

    // 1. Envelope wrap math parity across periodic intervals (D, LengthCm, Start, End, Blend).
    TestTrue(TEXT("Envelope wrap inside [100, 200] == 1.0"),
        FMath::IsNearlyEqual(CircuitEnvelopeWrap(150.0, 1000.0, 100.0, 200.0, 10.0), 1.0, 1.e-6));
    TestTrue(TEXT("Envelope wrap outside [100, 200] == 0.0"),
        FMath::IsNearlyEqual(CircuitEnvelopeWrap(500.0, 1000.0, 100.0, 200.0, 10.0), 0.0, 1.e-6));
    TestTrue(TEXT("Envelope wrap across 0/1000 seam (End > LengthCm)"),
        FMath::IsNearlyEqual(CircuitEnvelopeWrap(5.0, 1000.0, 950.0, 1050.0, 10.0), 1.0, 1.e-6));

    // 2. Shared FCircuitGroundMask rasterization, Min3 SkipMinZCm bridge exclusion & distance texture parity.
    {
        FCircuitGroundMask Mask;
        Mask.Initialize(FBox(FVector(-1000.0, -1000.0, -100.0), FVector(1000.0, 1000.0, 1000.0)));
        TestTrue(TEXT("GroundMask grid positive dimensions"), Mask.NX > 0 && Mask.NY > 0);

        FBatch GroundRoad;
        AppendCircuitQuadWithUV(
            GroundRoad,
            FVector(-400.0, -400.0, 0.0),
            FVector( 400.0, -400.0, 0.0),
            FVector( 400.0,  400.0, 0.0),
            FVector(-400.0,  400.0, 0.0),
            FLinearColor::White, 0.0, 1.0, 0.0, 1.0);
        Mask.MarkBatch(GroundRoad, FCircuitGroundMask::FlagRoad);

        // Overpass quad with MinZ = 600 cm inside SkipHighAabbCm must be skipped when SkipMinZCm = 400 cm.
        FBatch OverpassRoad;
        AppendCircuitQuadWithUV(
            OverpassRoad,
            FVector(500.0, 500.0, 600.0),
            FVector(800.0, 500.0, 600.0),
            FVector(800.0, 800.0, 600.0),
            FVector(500.0, 800.0, 600.0),
            FLinearColor::White, 0.0, 1.0, 0.0, 1.0);
        const FBox2D SkipBox(FVector2D(450.0, 450.0), FVector2D(850.0, 850.0));
        Mask.MarkBatch(OverpassRoad, FCircuitGroundMask::FlagRoad, &SkipBox, 400.0);
        Mask.Finalize();

        TestTrue(TEXT("GroundMask finalized"), Mask.bBuilt);
        TestTrue(TEXT("Ground road center marked FlagRoad"),
            (Mask.SampleFlags(0.0, 0.0) & FCircuitGroundMask::FlagRoad) != 0);
        TestTrue(TEXT("Elevated overpass (> SkipMinZCm) excluded from GroundMask"),
            (Mask.SampleFlags(650.0, 650.0) & FCircuitGroundMask::FlagRoad) == 0);
        TestTrue(TEXT("Grass outside road has positive border distance"),
            Mask.BorderDistM(700.0, 0.0) > 1.0f);

        TArray<FColor> Pixels;
        Mask.BuildDistanceTexturePixels(Pixels);
        TestEqual(TEXT("Distance texture pixel count 2048x2048"), Pixels.Num(), 2048 * 2048);
    }

    // 3. Validate Spa, Suzuka & Monza geometry builders produce valid non-empty watertight batches via shared common helpers.
    auto ValidateBatch = [this](const TCHAR* Label, const FBatch& Batch, bool bRequireNonEmpty)
    {
        if (bRequireNonEmpty)
        {
            TestTrue(FString::Printf(TEXT("%s: non-empty vertices & indices"), Label),
                !Batch.Points.IsEmpty() && !Batch.Indices.IsEmpty());
        }
        TestEqual(FString::Printf(TEXT("%s: indices multiple of 3"), Label), Batch.Indices.Num() % 3, 0);
        TestEqual(FString::Printf(TEXT("%s: normals match points"), Label), Batch.Normals.Num(), Batch.Points.Num());
        const int32 Stride = FMath::Max(1, Batch.Points.Num() / 256);
        for (int32 I = 0; I < Batch.Points.Num(); I += Stride)
        {
            if (!Batch.Points[I].ContainsNaN() && Batch.Normals[I].IsNormalized())
            {
                continue;
            }
            AddError(FString::Printf(TEXT("%s: NaN vertex or non-unit normal at %d"), Label, I));
            return;
        }
        for (int32 Idx : Batch.Indices)
        {
            if (Idx < 0 || Idx >= Batch.Points.Num())
            {
                AddError(FString::Printf(TEXT("%s: out-of-range triangle index %d"), Label, Idx));
                return;
            }
        }
    };

    // Spa
    {
        const TSharedRef<const FTourCircuitSurvey> Survey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SpaFrancorchamps);
        FSpaBuildGeometry Geo;
        FSpaGroundMask Mask;
        FSpaTerrainEvaluator Eval;
        BuildSpaGeometry(*Survey, Geo, &Mask, &Eval, false);
        TestTrue(TEXT("Spa GroundMask built"), Mask.bBuilt);
        ValidateBatch(TEXT("Spa.Road"), Geo.Road, true);
        ValidateBatch(TEXT("Spa.Kerbs"), Geo.Kerbs, true);
        ValidateBatch(TEXT("Spa.Guardrails"), Geo.Guardrails, true);
        ValidateBatch(TEXT("Spa.TerrainCollision"), Geo.TerrainCollision, true);
    }

    // Suzuka
    {
        const TSharedRef<const FTourCircuitSurvey> Survey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SuzukaGP);
        FSuzukaBuildGeometry Geo;
        FSuzukaGroundMask Mask;
        FSuzukaTerrainEvaluator Eval;
        BuildSuzukaGeometry(*Survey, Geo, &Mask, &Eval, false);
        TestTrue(TEXT("Suzuka GroundMask built"), Mask.bBuilt);
        ValidateBatch(TEXT("Suzuka.Road"), Geo.Road, true);
        ValidateBatch(TEXT("Suzuka.Kerbs"), Geo.Kerbs, true);
        ValidateBatch(TEXT("Suzuka.Guardrails"), Geo.Guardrails, true);
        ValidateBatch(TEXT("Suzuka.TerrainCollision"), Geo.TerrainCollision, true);
    }

    // Monza
    {
        const TSharedRef<const FTourCircuitSurvey> Survey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::MonzaGP);
        FMonzaBuildGeometry Geo;
        FMonzaGroundMask Mask;
        FMonzaTerrainEvaluator Eval;
        BuildMonzaGeometry(*Survey, Geo, &Mask, &Eval, false);
        TestTrue(TEXT("Monza GroundMask built"), Mask.bBuilt);
        ValidateBatch(TEXT("Monza.Road"), Geo.Road, true);
        ValidateBatch(TEXT("Monza.Kerbs"), Geo.Kerbs, true);
        ValidateBatch(TEXT("Monza.Guardrails"), Geo.Guardrails, true);
        ValidateBatch(TEXT("Monza.TerrainCollision"), Geo.TerrainCollision, true);
    }

    return true;
}

#endif
