#include "TourExhaustBackfire.h"
#include "TourLookDev.h"
#include "TourTireEffects.h"
#include "TourVfxQuadMeshComponent.h"
#include "../HUD/TourDisplayInternal.h"
#include "../Menu/TourLocalization.h"
#include "../Menu/TourMenuModel.h"
#include "../Menu/TourMenuStage.h"
#include "../Mode/TourMenuPrewarmer.h"
#include "../TourSettings.h"
#include "../Track/TourTrack.h"
#include "../Vehicle/TourCarBody.h"
#include "../Vehicle/TourVehicleRegistry.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "Framework/Application/SlateApplication.h"
#include "HAL/IConsoleManager.h"
#include "Materials/MaterialInterface.h"
#include "Misc/AutomationTest.h"
#include "Misc/ConfigCacheIni.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "PrimitiveSceneProxy.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace TourPerf11Guardrails
{
	// P1.1-B1: Expected Menu prewarmer async streaming constants.
	constexpr int32 ExpectedPrewarmAsyncBatchSize      = 8;
	constexpr int32 ExpectedPrewarmMaxInFlightBatches  = 2;
	constexpr float ExpectedPrewarmFrameDtGuardSec     = 0.019f;
	constexpr double ExpectedPrewarmStartDelaySec      = 0.05;
	constexpr float PrewarmOverBudgetDtSec             = 0.025f;
	constexpr float PrewarmNominalDtSec                = 0.012f;

	// P1.1-B2: Expected Showroom Local-SMRT & SPG32 alignment constants.
	constexpr int32 ExpectedEpicLocalSmrtRays          = 2;
	constexpr int32 ExpectedEpicLocalSmrtSamples       = 2;
	constexpr int32 ExpectedCineLocalSmrtRays          = 4;
	constexpr int32 ExpectedCineLocalSmrtSamples       = 4;
	constexpr int32 ExpectedEpicSpgDownsample          = 32;
	constexpr int32 ExpectedUltraSpgDownsample         = 16;
	constexpr int32 TestConsoleOverrideSpgDownsample   = 8;

	// P1.1-D1: Bit-exact HUD font metrics parity tolerance (0.000 px).
	constexpr float HudExactParityTolerancePx          = 0.0f;

	// P1.1-D2: Suzuka Ferris Wheel incremental ISM update constants.
	constexpr int32 ExpectedFerrisGondolaCount         = 28;
	constexpr int32 ExpectedFerrisBucketCount          = 5;
	constexpr int32 ExpectedFerrisPatternLen           = 10;
	constexpr int32 ExpectedFerrisPattern[ExpectedFerrisPatternLen] = { 0, 1, 0, 2, 0, 1, 3, 0, 4, 1 };
	constexpr double ExpectedFerrisRimRadiusCm         = 2500.0;
	constexpr float FerrisTestTickDeltaSec             = 0.05f;
	constexpr double FerrisPositionToleranceCm         = 0.5;
	constexpr int32 ExpectedNaniteWpoDisableDistCm     = 1;

	// P1.1-A: UTourVfxQuadMeshComponent named constants.
	constexpr uint32 ExpectedVfxNumTexCoords           = 2;

	// P1.1-C1: Rival wheel LOD1 distance hysteresis constants (cm).
	constexpr double ExpectedRivalWheelLod1EnterCm     = 1500.0;
	constexpr double ExpectedRivalWheelLod1ExitCm      = 1200.0;
	constexpr double RivalWheelTestMidBandCm           = 1350.0;
	constexpr double RivalWheelTestCloseCm             = 1000.0;
	constexpr double RivalWheelTestFarCm               = 2000.0;
	constexpr int32 ExpectedWheelLodCount              = 3;

	struct FLegacyHudLayoutRef
	{
		float SpaceW = 0.f;
		float MaxDigitW = 0.f;
		float BaselineOff = 0.f;
		float TotalW = 0.f;
		FVector2D DigitExtents[TourUI::TourHudFontConstants::DigitCount] = {};
		float DigitPadX[TourUI::TourHudFontConstants::DigitCount] = {};
	};

	// Exact reproduction of legacy HudText() layout math before FHudFontMetricsCache.
	FLegacyHudLayoutRef ComputeLegacyHudLayoutRef(
		const FSlateFontMeasure& Measure,
		const FString& Value,
		float EmPx1080,
		FName Face,
		bool bTabular,
		float MaxWidthDesign,
		float MinEmPx1080)
	{
		FLegacyHudLayoutRef Out;
		bool bHasDigit = false;
		if (bTabular)
		{
			for (TCHAR Ch : Value)
			{
				if (Ch >= TEXT('0') && Ch <= TEXT('9'))
				{
					bHasDigit = true;
					break;
				}
			}
		}

		auto MeasureRunWithSpaces = [&](const FString& Run, const FSlateFontInfo& F, float SpaceW) -> float
		{
			int32 Lead = 0;
			while (Lead < Run.Len() && Run[Lead] == TEXT(' ')) ++Lead;
			int32 Trail = 0;
			while (Lead + Trail < Run.Len() && Run[Run.Len() - 1 - Trail] == TEXT(' ')) ++Trail;
			const int32 CoreLen = Run.Len() - Lead - Trail;
			const float CoreW = (CoreLen > 0) ? float(Measure.Measure(Run.Mid(Lead, CoreLen), F).X) : 0.f;
			return float(Lead + Trail) * SpaceW + CoreW;
		};

		FSlateFontInfo Font;
		auto MeasureLayout = [&](float TestEm)
		{
			const float PtSize = FMath::Max(5.5f, TestEm * 0.625f);
			Font = TourLoc::MakeSlateFont(PtSize, Face);
			Out.MaxDigitW = 0.f;
			Out.SpaceW = FMath::Max(1.f, float(Measure.Measure(TEXT("A A"), Font).X - Measure.Measure(TEXT("AA"), Font).X));
			for (int32 D = 0; D < TourUI::TourHudFontConstants::DigitCount; ++D)
			{
				const TCHAR DigitCh = TCHAR(TEXT('0') + D);
				const FString S(1, &DigitCh);
				Out.DigitExtents[D] = Measure.Measure(S, Font);
				Out.MaxDigitW = FMath::Max(Out.MaxDigitW, float(Out.DigitExtents[D].X));
			}
			for (int32 D = 0; D < TourUI::TourHudFontConstants::DigitCount; ++D)
			{
				Out.DigitPadX[D] = FMath::Max(0.f, (Out.MaxDigitW - float(Out.DigitExtents[D].X)) * 0.5f);
			}
			if (!bHasDigit)
			{
				Out.TotalW = float(Measure.Measure(Value, Font).X);
				return;
			}
			Out.TotalW = 0.f;
			int32 RunStart = -1;
			for (int32 I = 0; I <= Value.Len(); ++I)
			{
				const bool bIsDigit = (I < Value.Len()) && (Value[I] >= TEXT('0') && Value[I] <= TEXT('9'));
				if (I == Value.Len() || bIsDigit)
				{
					if (RunStart >= 0)
					{
						Out.TotalW += MeasureRunWithSpaces(Value.Mid(RunStart, I - RunStart), Font, Out.SpaceW);
						RunStart = -1;
					}
					if (bIsDigit)
					{
						Out.TotalW += Out.MaxDigitW;
					}
				}
				else if (RunStart < 0)
				{
					RunStart = I;
				}
			}
		};

		float ChosenEm = EmPx1080;
		MeasureLayout(ChosenEm);

		if (MaxWidthDesign > 0.f)
		{
			const float MaxSlateW = MaxWidthDesign * TourHudLayout::DesignToSlate;
			if (Out.TotalW > MaxSlateW && Out.TotalW > 1.f)
			{
				ChosenEm = FMath::Clamp(ChosenEm * (MaxSlateW / Out.TotalW), MinEmPx1080, EmPx1080);
				MeasureLayout(ChosenEm);
				while (Out.TotalW > MaxSlateW && ChosenEm > MinEmPx1080 + 0.5f)
				{
					ChosenEm = FMath::Max(MinEmPx1080, ChosenEm - 1.f);
					MeasureLayout(ChosenEm);
				}
			}
		}

		const float MaxCharH = float(Measure.GetMaxCharacterHeight(Font, 1.f));
		Out.BaselineOff = MaxCharH + float(Measure.GetBaseline(Font, 1.f));
		return Out;
	}
} // namespace TourPerf11Guardrails

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPerf11GuardrailTest, "UnrealTour.Perf11.Guardrails",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPerf11GuardrailTest::RunTest(const FString&)
{
	using namespace TourPerf11Guardrails;

	// 1. P1.1-B1: Menu prewarmer uses genuinely asynchronous FStreamableManager handles (zero FlushAsyncLoading / StaticLoadObject).
	{
		TestEqual(TEXT("P1.1-B1: PrewarmAsyncBatchSize == 8"),
			FTourMenuPrewarmer::PrewarmAsyncBatchSize, ExpectedPrewarmAsyncBatchSize);
		TestEqual(TEXT("P1.1-B1: PrewarmMaxInFlightBatches == 2"),
			FTourMenuPrewarmer::PrewarmMaxInFlightBatches, ExpectedPrewarmMaxInFlightBatches);
		TestTrue(TEXT("P1.1-B1: PrewarmFrameDtGuardSec == 0.019 s"),
			FMath::IsNearlyEqual(FTourMenuPrewarmer::PrewarmFrameDtGuardSec, ExpectedPrewarmFrameDtGuardSec, 1.e-6f));
		TestTrue(TEXT("P1.1-B1: PrewarmStartDelaySec == 0.05 s"),
			FMath::IsNearlyEqual(FTourMenuPrewarmer::PrewarmStartDelaySec, ExpectedPrewarmStartDelaySec, 1.e-6));

		FString PrewarmerSrc;
		const FString PrewarmerPath = FPaths::ProjectDir() / TEXT("Source/UnrealTour/Mode/TourMenuPrewarmer.cpp");
		TestTrue(TEXT("P1.1-B1: Read TourMenuPrewarmer.cpp"), FFileHelper::LoadFileToString(PrewarmerSrc, *PrewarmerPath));

		// Strip // line comments before checking for forbidden synchronous loading API calls.
		TArray<FString> SrcLines;
		PrewarmerSrc.ParseIntoArrayLines(SrcLines, false);
		FString CodeOnly;
		for (const FString& Line : SrcLines)
		{
			const int32 CommentPos = Line.Find(TEXT("//"));
			CodeOnly += (CommentPos != INDEX_NONE) ? Line.Left(CommentPos) : Line;
			CodeOnly += TEXT("\n");
		}
		TestTrue(TEXT("P1.1-B1: TourMenuPrewarmer uses StreamableManager.RequestAsyncLoad"),
			CodeOnly.Contains(TEXT("RequestAsyncLoad(")));
		TestFalse(TEXT("P1.1-B1: Zero StaticLoadObject calls in TourMenuPrewarmer.cpp"),
			CodeOnly.Contains(TEXT("StaticLoadObject(")));
		TestFalse(TEXT("P1.1-B1: Zero FlushAsyncLoading calls in TourMenuPrewarmer.cpp"),
			CodeOnly.Contains(TEXT("FlushAsyncLoading(")));
		TestFalse(TEXT("P1.1-B1: Zero RequestSyncLoad calls in TourMenuPrewarmer.cpp"),
			CodeOnly.Contains(TEXT("RequestSyncLoad(")));
		TestFalse(TEXT("P1.1-B1: Zero WaitUntilComplete calls in TourMenuPrewarmer.cpp"),
			CodeOnly.Contains(TEXT("WaitUntilComplete(")));

		// Runtime lifecycle & frame-dt deferral check.
		FTourMenuPrewarmer Prewarmer;
		TourMenu::FMenuState Menu;
		TourSettings::FTourSettings Settings;
		TourSettings::ResetToDefaults(Settings);

		// First tick initializes selection & background CPU prep without submitting a sync/async batch yet.
		Prewarmer.Tick(Menu, Settings, PrewarmNominalDtSec);
		TestEqual(TEXT("P1.1-B1: First selection tick defers streaming to next frame"),
			Prewarmer.GetAsyncBatchSubmitCount(), 0);
		TestTrue(TEXT("P1.1-B1: Asset queue populated for active circuit"),
			Prewarmer.GetRemainingAssetCount() > 0);

		// Over-budget frame dt (> 19 ms) must NOT submit a new async batch.
		Prewarmer.Tick(Menu, Settings, PrewarmOverBudgetDtSec);
		TestEqual(TEXT("P1.1-B1: Over-budget frame dt defers async submission"),
			Prewarmer.GetAsyncBatchSubmitCount(), 0);

		// Nominal frame dt submits at most PrewarmMaxInFlightBatches async handles (never blocks).
		Prewarmer.Tick(Menu, Settings, PrewarmNominalDtSec);
		TestTrue(TEXT("P1.1-B1: In-flight async batch count stays <= PrewarmMaxInFlightBatches"),
			Prewarmer.GetInFlightBatchCount() <= FTourMenuPrewarmer::PrewarmMaxInFlightBatches);

		Prewarmer.Reset();
		TestEqual(TEXT("P1.1-B1: Reset clears all in-flight handles"), Prewarmer.GetInFlightBatchCount(), 0);
		TestEqual(TEXT("P1.1-B1: Reset clears remaining asset queue"), Prewarmer.GetRemainingAssetCount(), 0);
	}

	// 2. P1.1-B2: Showroom Local-SMRT (DefaultScalability.ini) & SPG32 scalability alignment.
	{
		FConfigFile ScalabilityIni;
		ScalabilityIni.Read(FPaths::ProjectConfigDir() / TEXT("DefaultScalability.ini"));

		int32 EpicLocalRays = 0, EpicLocalSamples = 0, CineLocalRays = 0, CineLocalSamples = 0;
		TestTrue(TEXT("P1.1-B2: ShadowQuality@3 RayCountLocal == 2"),
			ScalabilityIni.GetInt(TEXT("ShadowQuality@3"), TEXT("r.Shadow.Virtual.SMRT.RayCountLocal"), EpicLocalRays)
			&& EpicLocalRays == ExpectedEpicLocalSmrtRays);
		TestTrue(TEXT("P1.1-B2: ShadowQuality@3 SamplesPerRayLocal == 2"),
			ScalabilityIni.GetInt(TEXT("ShadowQuality@3"), TEXT("r.Shadow.Virtual.SMRT.SamplesPerRayLocal"), EpicLocalSamples)
			&& EpicLocalSamples == ExpectedEpicLocalSmrtSamples);
		TestTrue(TEXT("P1.1-B2: ShadowQuality@Cine RayCountLocal == 4"),
			ScalabilityIni.GetInt(TEXT("ShadowQuality@Cine"), TEXT("r.Shadow.Virtual.SMRT.RayCountLocal"), CineLocalRays)
			&& CineLocalRays == ExpectedCineLocalSmrtRays);
		TestTrue(TEXT("P1.1-B2: ShadowQuality@Cine SamplesPerRayLocal == 4"),
			ScalabilityIni.GetInt(TEXT("ShadowQuality@Cine"), TEXT("r.Shadow.Virtual.SMRT.SamplesPerRayLocal"), CineLocalSamples)
			&& CineLocalSamples == ExpectedCineLocalSmrtSamples);

		TestEqual(TEXT("P1.1-B2: Named constant ShowroomSpgDownsampleEpic == 32"),
			ATourMenuStage::ShowroomSpgDownsampleEpic, ExpectedEpicSpgDownsample);
		TestEqual(TEXT("P1.1-B2: Named constant ShowroomSpgDownsampleUltra == 16"),
			ATourMenuStage::ShowroomSpgDownsampleUltra, ExpectedUltraSpgDownsample);

		IConsoleManager& Console = IConsoleManager::Get();
		IConsoleVariable* SpgVar = Console.FindConsoleVariable(TEXT("r.Lumen.ScreenProbeGather.DownsampleFactor"));
		IConsoleVariable* SgGiVar = Console.FindConsoleVariable(TEXT("sg.GlobalIlluminationQuality"));
		if (SpgVar && SgGiVar)
		{
			const int32 PrevSpg = SpgVar->GetInt();
			const EConsoleVariableFlags PrevSpgPri = static_cast<EConsoleVariableFlags>(SpgVar->GetFlags() & ECVF_SetByMask);
			const int32 PrevGi = SgGiVar->GetInt();
			const EConsoleVariableFlags PrevGiPri = static_cast<EConsoleVariableFlags>(SgGiVar->GetFlags() & ECVF_SetByMask);

			// Epic (@3): even if legacy TourLookDev clamped SPG to 16 at ECVF_SetByScalability, alignment restores 32.
			SgGiVar->Set(ATourMenuStage::ScalabilityEpicTierIndex, ECVF_SetByScalability);
			SpgVar->Set(ExpectedUltraSpgDownsample, ECVF_SetByScalability);
			ATourMenuStage::AlignShowroomSpgDownsampleToScalabilityTier();
			TestEqual(TEXT("P1.1-B2: Showroom Epic (@3) aligns SPG DownsampleFactor to 32"),
				SpgVar->GetInt(), ExpectedEpicSpgDownsample);

			// Ultra (@Cine = 4): preserves 16.
			SgGiVar->Set(ATourMenuStage::ScalabilityUltraTierIndex, ECVF_SetByScalability);
			SpgVar->Set(ExpectedEpicSpgDownsample, ECVF_SetByScalability);
			ATourMenuStage::AlignShowroomSpgDownsampleToScalabilityTier();
			TestEqual(TEXT("P1.1-B2: Showroom Ultra (@Cine) preserves SPG DownsampleFactor == 16"),
				SpgVar->GetInt(), ExpectedUltraSpgDownsample);

			// Higher-priority Console override must NEVER be clobbered.
			SgGiVar->Set(ATourMenuStage::ScalabilityEpicTierIndex, ECVF_SetByScalability);
			SpgVar->Set(TestConsoleOverrideSpgDownsample, ECVF_SetByConsole);
			ATourMenuStage::AlignShowroomSpgDownsampleToScalabilityTier();
			TestEqual(TEXT("P1.1-B2: Showroom alignment respects higher-priority Console override"),
				SpgVar->GetInt(), TestConsoleOverrideSpgDownsample);

			// Restore previous CVar states cleanly without priority-downgrade warnings.
			SpgVar->ClearFlags(ECVF_SetByMask);
			SpgVar->Set(PrevSpg, PrevSpgPri);
			SgGiVar->ClearFlags(ECVF_SetByMask);
			SgGiVar->Set(PrevGi, PrevGiPri);
		}
	}

	// 3. P1.1-D1: FHudFontMetricsCache 0.000 px bit-exact parity & O(1) cache hits across EN & zh-CN.
	{
		TestTrue(TEXT("P1.1-D1: Named constant MinPtSize == 5.5"),
			FMath::IsNearlyEqual(TourUI::TourHudFontConstants::MinPtSize, 5.5f, 1.e-6f));
		TestTrue(TEXT("P1.1-D1: Named constant Em1080ToSlatePtScale == 0.625"),
			FMath::IsNearlyEqual(TourUI::TourHudFontConstants::Em1080ToSlatePtScale, 0.625f, 1.e-6f));
		TestEqual(TEXT("P1.1-D1: Named constant DigitCount == 10"),
			TourUI::TourHudFontConstants::DigitCount, 10);

		const bool bHasSlateMeasure = FSlateApplication::IsInitialized() && FSlateApplication::Get().GetRenderer() != nullptr;
		if (TestTrue(TEXT("P1.1-D1: Slate renderer & FontMeasure available for parity check"), bHasSlateMeasure))
		{
			const TSharedRef<FSlateFontMeasure> MeasureRef = FSlateApplication::Get().GetRenderer()->GetFontMeasureService();
			const FSlateFontMeasure& Measure = *MeasureRef;
			TourUI::FHudFontMetricsCache& Cache = TourUI::FHudFontMetricsCache::Get();
			Cache.Reset();

			const ETourLanguage OrigLang = TourLoc::GetLanguage();
			struct FParityCase
			{
				const TCHAR* Text;
				float EmPx;
				const TCHAR* Face;
				bool bTabular;
				float MaxW;
			};
			const FParityCase Cases[] = {
				{ TEXT("1:28.456"),          20.f, TEXT("Bold"),    true,  0.f   },
				{ TEXT("+0.123"),            14.f, TEXT("Bold"),    true,  0.f   },
				{ TEXT("-1.408"),            14.f, TEXT("Bold"),    true,  0.f   },
				{ TEXT("P1  284 KM/H"),      16.f, TEXT("Bold"),    true,  0.f   },
				{ TEXT("100%"),              12.f, TEXT("Regular"), true,  0.f   },
				{ TEXT("3 / 5"),             14.f, TEXT("Bold"),    true,  0.f   },
				{ TEXT("00:00.000"),         32.f, TEXT("Bold"),    true,  0.f   },
				{ TEXT("SILVERSTONE GP"),    14.f, TEXT("Bold"),    false, 0.f   },
				{ TEXT("P8  MERCEDES-AMG GT3 EVO  +12.849"), 16.f, TEXT("Bold"), true, 140.f },
				{ TEXT("LONG CIRCUIT TITLE CLAMPED"), 22.f, TEXT("Regular"), false, 110.f },
			};

			for (const ETourLanguage Lang : { ETourLanguage::English, ETourLanguage::SimplifiedChinese })
			{
				TourLoc::SetLanguage(Lang);
				for (const FParityCase& C : Cases)
				{
					const FString Str(C.Text);
					const FName FaceName(C.Face);
					const FLegacyHudLayoutRef Ref = ComputeLegacyHudLayoutRef(
						Measure, Str, C.EmPx, FaceName, C.bTabular, C.MaxW, 9.f);

					TourUI::FHudFontMetricsEntry* Entry = nullptr;
					bool bHasDigit = false;
					float TotalW = 0.f;
					FVector2D WholeExt = FVector2D::ZeroVector;
					TArray<TourUI::FHudNonDigitRun, TInlineAllocator<TourUI::TourHudFontConstants::InlineRunCapacity>> Runs;
					TourUI::FHudFontMetricsCache::EvaluateHudTextLayout(
						Measure, Str, C.EmPx, FaceName, C.bTabular, C.MaxW, 9.f,
						Entry, bHasDigit, TotalW, WholeExt, Runs);

					if (!TestNotNull(TEXT("P1.1-D1: Cache returned valid metrics entry"), Entry))
					{
						continue;
					}

					const FString Label = FString::Printf(TEXT("lang=%d text='%s' em=%.1f"), int32(Lang), C.Text, C.EmPx);
					TestTrue(FString::Printf(TEXT("P1.1-D1: 0.000 px TotalW parity (%s)"), *Label),
						FMath::Abs(TotalW - Ref.TotalW) <= HudExactParityTolerancePx);
					TestTrue(FString::Printf(TEXT("P1.1-D1: 0.000 px BaselineOff parity (%s)"), *Label),
						FMath::Abs(Entry->BaselineOff - Ref.BaselineOff) <= HudExactParityTolerancePx);
					TestTrue(FString::Printf(TEXT("P1.1-D1: 0.000 px SpaceW parity (%s)"), *Label),
						FMath::Abs(Entry->SpaceW - Ref.SpaceW) <= HudExactParityTolerancePx);
					TestTrue(FString::Printf(TEXT("P1.1-D1: 0.000 px MaxDigitW parity (%s)"), *Label),
						FMath::Abs(Entry->MaxDigitW - Ref.MaxDigitW) <= HudExactParityTolerancePx);

					for (int32 D = 0; D < TourUI::TourHudFontConstants::DigitCount; ++D)
					{
						TestTrue(FString::Printf(TEXT("P1.1-D1: 0.000 px Digit[%d] extent & pad parity (%s)"), D, *Label),
							FMath::Abs(float(Entry->DigitExtents[D].X) - float(Ref.DigitExtents[D].X)) <= HudExactParityTolerancePx &&
							FMath::Abs(float(Entry->DigitExtents[D].Y) - float(Ref.DigitExtents[D].Y)) <= HudExactParityTolerancePx &&
							FMath::Abs(Entry->DigitPadX[D] - Ref.DigitPadX[D]) <= HudExactParityTolerancePx);
					}
				}
			}

			// Verify O(1) cache hits on repeated lookups (0 additional misses).
			const uint64 MissesBefore = Cache.GetCacheMisses();
			const uint64 HitsBefore = Cache.GetCacheHits();
			for (int32 Iter = 0; Iter < 20; ++Iter)
			{
				TourUI::FHudFontMetricsEntry* Entry = nullptr;
				bool bHasDigit = false;
				float TotalW = 0.f;
				FVector2D WholeExt = FVector2D::ZeroVector;
				TArray<TourUI::FHudNonDigitRun, TInlineAllocator<TourUI::TourHudFontConstants::InlineRunCapacity>> Runs;
				TourUI::FHudFontMetricsCache::EvaluateHudTextLayout(
					Measure, TEXT("1:28.456"), 20.f, FName(TEXT("Bold")), true, 0.f, 9.f,
					Entry, bHasDigit, TotalW, WholeExt, Runs);
			}
			TestEqual(TEXT("P1.1-D1: Repeated HudText layout causes 0 cache misses"), Cache.GetCacheMisses(), MissesBefore);
			TestEqual(TEXT("P1.1-D1: Repeated HudText layout records 20 O(1) cache hits"), Cache.GetCacheHits(), HitsBefore + 20);

			TourLoc::SetLanguage(OrigLang);
		}
	}

	// 4. P1.1-D2: Suzuka Ferris Wheel ISM incremental update (zero scene proxy rebuilds / IsRenderStateDirty == false).
	if (UWorld* TestWorld = UWorld::CreateWorld(EWorldType::None, false))
	{
		ATourTrack* Track = TestWorld->SpawnActorDeferred<ATourTrack>(
			ATourTrack::StaticClass(), FTransform::Identity, nullptr, nullptr,
			ESpawnActorCollisionHandlingMethod::AlwaysSpawn);
		if (TestNotNull(TEXT("P1.1-D2: Transient ATourTrack spawns"), Track))
		{
			Track->SetDeferGeometryBuild(true);
			Track->FinishSpawning(FTransform::Identity);

			const FTransform HubXf(FRotator::ZeroRotator, FVector(10000.0, 20000.0, 4100.0), FVector::OneVector);
			auto* Rotor = NewObject<UStaticMeshComponent>(Track, TEXT("Perf11FerrisRotor"));
			Rotor->SetMobility(EComponentMobility::Movable);
			Rotor->SetWorldTransform(HubXf);
			Rotor->RegisterComponent();

			TArray<UStaticMeshComponent*> Buckets;
			Buckets.Reserve(ExpectedFerrisBucketCount);
			for (int32 B = 0; B < ExpectedFerrisBucketCount; ++B)
			{
				auto* BucketISM = NewObject<UInstancedStaticMeshComponent>(
					Track, *FString::Printf(TEXT("Perf11FerrisBucket_%d"), B));
				BucketISM->SetMobility(EComponentMobility::Movable);
				BucketISM->bEvaluateWorldPositionOffset = false;
				BucketISM->bWorldPositionOffsetWritesVelocity = false;
				BucketISM->bEvaluateWorldPositionOffsetInRayTracing = false;
				BucketISM->WorldPositionOffsetDisableDistance = ExpectedNaniteWpoDisableDistCm;
				BucketISM->UpdateInitialEvaluateWorldPositionOffset();

				TArray<FTransform> InitXforms;
				for (int32 S = 0; S < ExpectedFerrisGondolaCount; ++S)
				{
					if (ExpectedFerrisPattern[S % ExpectedFerrisPatternLen] == B)
					{
						const double A = UE_DOUBLE_TWO_PI * double(S) / double(ExpectedFerrisGondolaCount);
						const FVector Pin = HubXf.GetLocation() + FVector(
							FMath::Cos(A) * ExpectedFerrisRimRadiusCm, 0.0, FMath::Sin(A) * ExpectedFerrisRimRadiusCm);
						InitXforms.Emplace(HubXf.GetRotation(), Pin, FVector::OneVector);
					}
				}
				BucketISM->AddInstances(InitXforms, false, true, false);
				BucketISM->RegisterComponent();
				Buckets.Add(BucketISM);
			}

			Track->RegisterSuzukaFerrisWheel(Rotor, HubXf, MoveTemp(Buckets));
			// Flush initial registration render state before measuring incremental tick.
			TestWorld->SendAllEndOfFrameUpdates();

			Track->Tick(FerrisTestTickDeltaSec);

			TInlineComponentArray<UInstancedStaticMeshComponent*> TrackISMs;
			Track->GetComponents<UInstancedStaticMeshComponent>(TrackISMs);
			TestEqual(TEXT("P1.1-D2: All 5 Ferris bucket ISMs registered"), TrackISMs.Num(), ExpectedFerrisBucketCount);

			bool bZeroProxyRebuilds = true;
			bool bAllPositionsValid = true;
			for (UInstancedStaticMeshComponent* ISM : TrackISMs)
			{
				if (!ISM) continue;
				if (ISM->IsRenderStateDirty())
				{
					bZeroProxyRebuilds = false;
				}
				for (int32 InstIdx = 0; InstIdx < ISM->GetInstanceCount(); ++InstIdx)
				{
					FTransform InstXf;
					if (!ISM->GetInstanceTransform(InstIdx, InstXf, true) ||
						!FMath::IsNearlyEqual(FVector::Dist(InstXf.GetLocation(), HubXf.GetLocation()),
							ExpectedFerrisRimRadiusCm, FerrisPositionToleranceCm) ||
						!InstXf.GetRotation().Equals(HubXf.GetRotation(), 1.e-4))
					{
						bAllPositionsValid = false;
					}
				}
			}
			TestTrue(TEXT("P1.1-D2: Ferris ISM incremental tick leaves IsRenderStateDirty == false (0 proxy rebuilds)"),
				bZeroProxyRebuilds);
			TestTrue(TEXT("P1.1-D2: All 28 Ferris gondolas stay upright at exact 25 m rim radius"),
				bAllPositionsValid);
		}
		TestWorld->DestroyWorld(false);
	}

	// 5. P1.1-D3: Clean-tree Unity Build guardrail (distinct named WPO constants in SpaScenery & SuzukaScenery).
	{
		FString SpaSrc, SuzukaSrc;
		TestTrue(TEXT("P1.1-D3: Read SpaScenery.cpp"),
			FFileHelper::LoadFileToString(SpaSrc, *(FPaths::ProjectDir() / TEXT("Source/UnrealTour/Track/SpaScenery.cpp"))));
		TestTrue(TEXT("P1.1-D3: Read SuzukaScenery.cpp"),
			FFileHelper::LoadFileToString(SuzukaSrc, *(FPaths::ProjectDir() / TEXT("Source/UnrealTour/Track/SuzukaScenery.cpp"))));
		TestTrue(TEXT("P1.1-D3: SpaScenery defines SpaFixedFunctionNaniteWpoDisableDistanceCm"),
			SpaSrc.Contains(TEXT("SpaFixedFunctionNaniteWpoDisableDistanceCm")));
		TestTrue(TEXT("P1.1-D3: SuzukaScenery defines SuzukaFixedFunctionNaniteWpoDisableDistanceCm"),
			SuzukaSrc.Contains(TEXT("SuzukaFixedFunctionNaniteWpoDisableDistanceCm")));
	}

	// 6. P1.1-C2: Silverstone static non-knockable props Nanite-enabled & routed through BatchNanite.
	{
		const TCHAR* NanitePropAssets[] = {
			TEXT("/Game/Track/SM_TyreStack.SM_TyreStack"),
			TEXT("/Game/Track/SM_HayBaleRound.SM_HayBaleRound"),
			TEXT("/Game/Track/SM_HayBaleSquare.SM_HayBaleSquare"),
		};
		for (const TCHAR* AssetPath : NanitePropAssets)
		{
			UStaticMesh* Mesh = LoadObject<UStaticMesh>(nullptr, AssetPath);
			if (TestNotNull(FString::Printf(TEXT("P1.1-C2: Load %s"), AssetPath), Mesh))
			{
				TestTrue(FString::Printf(TEXT("P1.1-C2: %s has Nanite enabled"), AssetPath),
					Mesh->IsNaniteEnabled());
			}
		}

		FString CircuitScenerySrc;
		TestTrue(TEXT("P1.1-C2: Read CircuitScenery.cpp"),
			FFileHelper::LoadFileToString(CircuitScenerySrc, *(FPaths::ProjectDir() / TEXT("Source/UnrealTour/Track/CircuitScenery.cpp"))));
		TestTrue(TEXT("P1.1-C2: SM_TyreStack routed through BatchNanite"),
			CircuitScenerySrc.Contains(TEXT("BatchNanite(TEXT(\"/Game/Track/SM_TyreStack.SM_TyreStack\")")));
		TestTrue(TEXT("P1.1-C2: SM_HayBaleRound routed through BatchNanite"),
			CircuitScenerySrc.Contains(TEXT("BatchNanite(TEXT(\"/Game/Track/SM_HayBaleRound.SM_HayBaleRound\")")));
		TestTrue(TEXT("P1.1-C2: SM_HayBaleSquare routed through BatchNanite"),
			CircuitScenerySrc.Contains(TEXT("BatchNanite(TEXT(\"/Game/Track/SM_HayBaleSquare.SM_HayBaleSquare\")")));
		TestTrue(TEXT("P1.1-C2: TyreStackCollision preserved untouched"),
			CircuitScenerySrc.Contains(TEXT("AppendTyreStackCollision")));
		TestTrue(TEXT("P1.1-C2: Knockable props preserved untouched"),
			CircuitScenerySrc.Contains(TEXT("SpawnKnockableStaticProps")));
	}

	// 7. P1.1-A: UTourVfxQuadMeshComponent zero-RT BLAS invariant (IsRayTracingRelevant() == false).
	{
		TestEqual(TEXT("P1.1-A: UTourVfxQuadMeshComponent uses compact 2-UV vertex layout"),
			TourVfxQuadMeshConstants::NumTexCoords, ExpectedVfxNumTexCoords);

		if (UWorld* TestWorld = UWorld::CreateWorld(EWorldType::None, false))
		{
			ATourTireEffectsManager* Mgr = TestWorld->SpawnActor<ATourTireEffectsManager>(
				ATourTireEffectsManager::StaticClass(), FTransform::Identity);
			if (TestNotNull(TEXT("P1.1-A: ATourTireEffectsManager spawns"), Mgr))
			{
				Mgr->InitializeEffects();
				UTourVfxQuadMeshComponent* Comps[3] = {
					Mgr->GetSkidmarkComponent(),
					Mgr->GetSmokeComponent(),
					Mgr->GetWetSprayComponent()
				};
				const TArray<FVector> QuadVerts = {
					FVector(0.0, 0.0, 0.0), FVector(100.0, 0.0, 0.0),
					FVector(100.0, 100.0, 0.0), FVector(0.0, 100.0, 0.0)
				};
				const TArray<int32> QuadIndices = { 0, 1, 2, 0, 2, 3 };
				const TArray<FVector> QuadNormals = {
					FVector::UpVector, FVector::UpVector, FVector::UpVector, FVector::UpVector
				};
				const TArray<FVector2D> QuadUV = {
					FVector2D(0.0, 0.0), FVector2D(1.0, 0.0), FVector2D(1.0, 1.0), FVector2D(0.0, 1.0)
				};
				const TArray<FLinearColor> QuadCols = {
					FLinearColor::White, FLinearColor::White, FLinearColor::White, FLinearColor::White
				};

				for (int32 I = 0; I < 3; ++I)
				{
					UTourVfxQuadMeshComponent* VfxComp = Comps[I];
					if (!TestNotNull(TEXT("P1.1-A: TireEffects VFX component is UTourVfxQuadMeshComponent"), VfxComp))
					{
						continue;
					}
					VfxComp->CreateMeshSection_LinearColor(0, QuadVerts, QuadIndices, QuadNormals, QuadUV, QuadUV, QuadCols, true);
				}

				TestWorld->SendAllEndOfFrameUpdates();

				for (int32 I = 0; I < 3; ++I)
				{
					UTourVfxQuadMeshComponent* VfxComp = Comps[I];
					if (!VfxComp) continue;
					TestFalse(TEXT("P1.1-A: TireEffects UTourVfxQuadMeshComponent IsRayTracingRelevant() == false"),
						VfxComp->IsRayTracingRelevant());
					TestFalse(TEXT("P1.1-A: TireEffects UTourVfxQuadMeshComponent bVisibleInRayTracing == false"),
						VfxComp->bVisibleInRayTracing != 0);
					if (FPrimitiveSceneProxy* Proxy = VfxComp->GetSceneProxy())
					{
#if RHI_RAYTRACING
						TestFalse(TEXT("P1.1-A: TireEffects VFX SceneProxy IsRayTracingRelevant() == false"),
							Proxy->IsRayTracingRelevant());
						TestFalse(TEXT("P1.1-A: TireEffects VFX SceneProxy HasRayTracingRepresentation() == false"),
							Proxy->HasRayTracingRepresentation());
#endif
					}
				}
			}

			// Verify combustion GT3 ExhaustBackfire FlameMesh also uses UTourVfxQuadMeshComponent with IsRayTracingRelevant() == false.
			const TourVehicleRegistry::FVehicleEntry* Gt3Entry = nullptr;
			for (const TourVehicleRegistry::FVehicleEntry* Entry : TourVehicleRegistry::ByClass(ETourVehicleClass::Gt3))
			{
				if (Entry && Entry->bUsesSplitStaticPackage && Entry->bHasCombustionExhaust)
				{
					Gt3Entry = Entry;
					break;
				}
			}
			if (TestNotNull(TEXT("P1.1-A: Combustion split-package GT3 registered"), Gt3Entry))
			{
				ATourCarBody* TrackGt3 = TestWorld->SpawnActorDeferred<ATourCarBody>(
					ATourCarBody::StaticClass(), FTransform::Identity, nullptr, nullptr,
					ESpawnActorCollisionHandlingMethod::AlwaysSpawn);
				if (TestNotNull(TEXT("P1.1-A: Track GT3 spawns for backfire & wheel LOD1 checks"), TrackGt3))
				{
					TrackGt3->SetRequestedVehicle(Gt3Entry);
					TrackGt3->SetShowroomHeroLOD(false);
					TrackGt3->FinishSpawning(FTransform::Identity);
					TrackGt3->DispatchBeginPlay();
					TestWorld->SendAllEndOfFrameUpdates();

					UTourExhaustBackfireComponent* Backfire = TrackGt3->GetExhaustBackfireComponent();
					if (TestNotNull(TEXT("P1.1-A: Combustion GT3 owns ExhaustBackfire"), Backfire))
					{
						UTourVfxQuadMeshComponent* FlameMesh = Backfire->GetFlameMeshComponent();
						if (TestNotNull(TEXT("P1.1-A: FlameMesh is UTourVfxQuadMeshComponent"), FlameMesh))
						{
							TestFalse(TEXT("P1.1-A: FlameMesh UTourVfxQuadMeshComponent IsRayTracingRelevant() == false"),
								FlameMesh->IsRayTracingRelevant());
							TestFalse(TEXT("P1.1-A: FlameMesh bVisibleInRayTracing == false"),
								FlameMesh->bVisibleInRayTracing != 0);
							if (FPrimitiveSceneProxy* FlameProxy = FlameMesh->GetSceneProxy())
							{
#if RHI_RAYTRACING
								TestFalse(TEXT("P1.1-A: FlameMesh SceneProxy IsRayTracingRelevant() == false"),
									FlameProxy->IsRayTracingRelevant());
								TestFalse(TEXT("P1.1-A: FlameMesh SceneProxy HasRayTracingRepresentation() == false"),
									FlameProxy->HasRayTracingRepresentation());
#endif
							}
						}
					}

					// P1.1-C1 runtime check: RivalWheelLod1 steps all 4 track wheels cleanly to LOD1 (ForcedLodModel=2) and back to 0.
					TrackGt3->SetRivalWheelLod1ForTest(true);
					TestTrue(TEXT("P1.1-C1: SetRivalWheelLod1ForTest(true) activates rival wheel LOD1"),
						TrackGt3->IsRivalWheelLod1Active());
					for (int32 W = 0; W < 4; ++W)
					{
						if (UStaticMeshComponent* WheelComp = TrackGt3->GetStaticWheelComponent(W))
						{
							TestEqual(FString::Printf(TEXT("P1.1-C1: Wheel[%d] ForcedLodModel == LOD1 (2) beyond 15 m"), W),
								WheelComp->ForcedLodModel, ATourCarBody::TrackWheelDistantMidForcedLodModel);
						}
					}
					TrackGt3->SetRivalWheelLod1ForTest(false);
					TestFalse(TEXT("P1.1-C1: SetRivalWheelLod1ForTest(false) restores close auto wheel LOD"),
						TrackGt3->IsRivalWheelLod1Active());
					for (int32 W = 0; W < 4; ++W)
					{
						if (UStaticMeshComponent* WheelComp = TrackGt3->GetStaticWheelComponent(W))
						{
							TestEqual(FString::Printf(TEXT("P1.1-C1: Wheel[%d] ForcedLodModel == auto (0) below 12 m"), W),
								WheelComp->ForcedLodModel, ATourCarBody::TrackWheelAutoLodModel);
						}
					}
				}
			}

			TestWorld->DestroyWorld(false);
		}

		// Source-level contract: verify FTourVfxQuadMeshSceneProxy explicitly overrides IsRayTracingRelevant() == false
		// & HasRayTracingRepresentation() == false with zero FRayTracingGeometry usage, and VFX owners dropped ProcMesh.
		FString VfxProxySrc, TireSrc, BackfireSrc;
		TestTrue(TEXT("P1.1-A: Read TourVfxQuadMeshComponent.cpp"),
			FFileHelper::LoadFileToString(VfxProxySrc, *(FPaths::ProjectDir() / TEXT("Source/UnrealTour/Rendering/TourVfxQuadMeshComponent.cpp"))));
		TestTrue(TEXT("P1.1-A: FTourVfxQuadMeshSceneProxy overrides IsRayTracingRelevant() == false"),
			VfxProxySrc.Contains(TEXT("virtual bool IsRayTracingRelevant() const override { return false; }")));
		TestTrue(TEXT("P1.1-A: FTourVfxQuadMeshSceneProxy overrides HasRayTracingRepresentation() == false"),
			VfxProxySrc.Contains(TEXT("virtual bool HasRayTracingRepresentation() const override { return false; }")));
		TestFalse(TEXT("P1.1-A: TourVfxQuadMeshComponent.cpp never allocates FRayTracingGeometry"),
			VfxProxySrc.Contains(TEXT("FRayTracingGeometry")));
		TestTrue(TEXT("P1.1-A: Read TourTireEffects.cpp"),
			FFileHelper::LoadFileToString(TireSrc, *(FPaths::ProjectDir() / TEXT("Source/UnrealTour/Rendering/TourTireEffects.cpp"))));
		TestFalse(TEXT("P1.1-A: TourTireEffects.cpp uses zero UProceduralMeshComponent"),
			TireSrc.Contains(TEXT("UProceduralMeshComponent")));
		TestTrue(TEXT("P1.1-A: Read TourExhaustBackfire.cpp"),
			FFileHelper::LoadFileToString(BackfireSrc, *(FPaths::ProjectDir() / TEXT("Source/UnrealTour/Rendering/TourExhaustBackfire.cpp"))));
		TestFalse(TEXT("P1.1-A: TourExhaustBackfire.cpp uses zero UProceduralMeshComponent"),
			BackfireSrc.Contains(TEXT("UProceduralMeshComponent")));
	}

	// 8. P1.1-C1: Dedicated single-sided M_*_WheelTire materials (keeping thin bodywork/chassis two-sided) + LOD1 hysteresis.
	{
		TestTrue(TEXT("P1.1-C1: RivalWheelLod1DistCm == 1500.0"),
			FMath::IsNearlyEqual(ATourCarBody::RivalWheelLod1DistCm, ExpectedRivalWheelLod1EnterCm, 1.e-6));
		TestTrue(TEXT("P1.1-C1: RivalWheelLod1ExitDistCm == 1200.0"),
			FMath::IsNearlyEqual(ATourCarBody::RivalWheelLod1ExitDistCm, ExpectedRivalWheelLod1ExitCm, 1.e-6));
		TestFalse(TEXT("P1.1-C1: Rival wheel LOD1 inactive at 10 m"),
			ATourCarBody::ComputeRivalWheelLod1Active(RivalWheelTestCloseCm, false, false));
		TestFalse(TEXT("P1.1-C1: Rival wheel LOD1 hysteresis stays inactive at 13.5 m when approaching from close"),
			ATourCarBody::ComputeRivalWheelLod1Active(RivalWheelTestMidBandCm, false, false));
		TestTrue(TEXT("P1.1-C1: Rival wheel LOD1 activates beyond 15 m (20 m)"),
			ATourCarBody::ComputeRivalWheelLod1Active(RivalWheelTestFarCm, false, false));
		TestTrue(TEXT("P1.1-C1: Rival wheel LOD1 hysteresis stays active at 13.5 m when approaching from far"),
			ATourCarBody::ComputeRivalWheelLod1Active(RivalWheelTestMidBandCm, true, false));
		TestFalse(TEXT("P1.1-C1: Rival wheel LOD1 restores LOD0 below 12 m (10 m)"),
			ATourCarBody::ComputeRivalWheelLod1Active(RivalWheelTestCloseCm, true, false));
		TestFalse(TEXT("P1.1-C1: Showroom hero / focus car NEVER steps to rival wheel LOD1"),
			ATourCarBody::ComputeRivalWheelLod1Active(RivalWheelTestFarCm, false, true));
		TestEqual(TEXT("P1.1-C1: ResolveTrackWheelForcedLod maps HeroClose+RivalLod1 -> LOD1 (2)"),
			ATourCarBody::ResolveTrackWheelForcedLod(ATourCarBody::ERivalDetailTier::HeroClose, true, ExpectedWheelLodCount),
			ATourCarBody::TrackWheelDistantMidForcedLodModel);
		TestEqual(TEXT("P1.1-C1: ResolveTrackWheelForcedLod maps DistantFar -> LOD2 (3)"),
			ATourCarBody::ResolveTrackWheelForcedLod(ATourCarBody::ERivalDetailTier::DistantFar, true, ExpectedWheelLodCount),
			ATourCarBody::TrackWheelDistantFarForcedLodModel);

		const TCHAR* SingleSidedWheelMaterials[] = {
			TEXT("/Game/Vehicle/GT3/M_GT3WheelTire.M_GT3WheelTire"),
			TEXT("/Game/Vehicle/GT3/MI_GT3_Tire.MI_GT3_Tire"),
			TEXT("/Game/Vehicle/GT3/MI_GT3_Wheel.MI_GT3_Wheel"),
			TEXT("/Game/Vehicle/Porsche992GT3R/M_Porsche992GT3R_WheelTire.M_Porsche992GT3R_WheelTire"),
			TEXT("/Game/Vehicle/Porsche992GT3R/MI_Porsche992GT3R_Tire.MI_Porsche992GT3R_Tire"),
			TEXT("/Game/Vehicle/Porsche992GT3R/MI_Porsche992GT3R_Wheel.MI_Porsche992GT3R_Wheel"),
			TEXT("/Game/Vehicle/MercedesAmgGT3Evo/M_MercedesAmgGT3Evo_WheelTire.M_MercedesAmgGT3Evo_WheelTire"),
			TEXT("/Game/Vehicle/MercedesAmgGT3Evo/MI_MercedesAmgGT3Evo_Tire.MI_MercedesAmgGT3Evo_Tire"),
			TEXT("/Game/Vehicle/MercedesAmgGT3Evo/MI_MercedesAmgGT3Evo_Wheel.MI_MercedesAmgGT3Evo_Wheel"),
			TEXT("/Game/Vehicle/BmwM4GT3/M_BmwM4GT3_WheelTire.M_BmwM4GT3_WheelTire"),
			TEXT("/Game/Vehicle/BmwM4GT3/MI_BmwM4GT3_Tire.MI_BmwM4GT3_Tire"),
			TEXT("/Game/Vehicle/McLaren720SGT3/M_McLaren720SGT3_WheelTire.M_McLaren720SGT3_WheelTire"),
			TEXT("/Game/Vehicle/McLaren720SGT3/MI_McLaren720SGT3_Tire.MI_McLaren720SGT3_Tire"),
			TEXT("/Game/Vehicle/McLaren720SGT3/MI_McLaren720SGT3_Wheel.MI_McLaren720SGT3_Wheel"),
		};
		for (const TCHAR* MatPath : SingleSidedWheelMaterials)
		{
			UMaterialInterface* Mat = LoadObject<UMaterialInterface>(nullptr, MatPath);
			if (TestNotNull(FString::Printf(TEXT("P1.1-C1: Load %s"), MatPath), Mat))
			{
				TestEqual(FString::Printf(TEXT("P1.1-C1: %s is BLEND_Opaque"), MatPath),
					static_cast<int32>(Mat->GetBlendMode()), static_cast<int32>(BLEND_Opaque));
				TestFalse(FString::Printf(TEXT("P1.1-C1: %s is single-sided (two_sided == false)"), MatPath),
					Mat->IsTwoSided());
			}
		}

		// Visuals 3.0 Wave 2: Painted GT3 body shells are now BLEND_Opaque + single-sided (Early-Z);
		// alpha-masked grilles are split into dedicated M_*_GrilleMasked (two-sided) slots.
		const TCHAR* OpaqueSingleSidedBodyMaterials[] = {
			TEXT("/Game/Vehicle/GT3/M_GT3Body.M_GT3Body"),
			TEXT("/Game/Vehicle/Porsche992GT3R/M_Porsche992GT3R_Body.M_Porsche992GT3R_Body"),
			TEXT("/Game/Vehicle/MercedesAmgGT3Evo/M_MercedesAmgGT3Evo_Body.M_MercedesAmgGT3Evo_Body"),
			TEXT("/Game/Vehicle/BmwM4GT3/M_BmwM4GT3_Body.M_BmwM4GT3_Body"),
			TEXT("/Game/Vehicle/McLaren720SGT3/M_McLaren720SGT3_Body.M_McLaren720SGT3_Body"),
		};
		for (const TCHAR* MatPath : OpaqueSingleSidedBodyMaterials)
		{
			UMaterialInterface* Mat = LoadObject<UMaterialInterface>(nullptr, MatPath);
			if (TestNotNull(FString::Printf(TEXT("Visuals30-W2: Load opaque body %s"), MatPath), Mat))
			{
				TestEqual(FString::Printf(TEXT("Visuals30-W2: %s is BLEND_Opaque"), MatPath),
					static_cast<int32>(Mat->GetBlendMode()), static_cast<int32>(BLEND_Opaque));
				TestFalse(FString::Printf(TEXT("Visuals30-W2: %s is single-sided (Early-Z)"), MatPath),
					Mat->IsTwoSided());
			}
		}

		// Thin split grilles, chassis undersides, & BMW M4 open-spoke wheel MUST remain two-sided (0 holes!).
		const TCHAR* PreservedTwoSidedMaterials[] = {
			TEXT("/Game/Vehicle/GT3/M_GT3_GrilleMasked.M_GT3_GrilleMasked"),
			TEXT("/Game/Vehicle/GT3/M_GT3Coachwork.M_GT3Coachwork"),
			TEXT("/Game/Vehicle/Porsche992GT3R/M_Porsche992GT3R_GrilleMasked.M_Porsche992GT3R_GrilleMasked"),
			TEXT("/Game/Vehicle/Porsche992GT3R/M_Porsche992GT3R_Chassis.M_Porsche992GT3R_Chassis"),
			TEXT("/Game/Vehicle/McLaren720SGT3/M_McLaren720SGT3_GrilleMasked.M_McLaren720SGT3_GrilleMasked"),
			TEXT("/Game/Vehicle/BmwM4GT3/MI_BmwM4GT3_Wheel.MI_BmwM4GT3_Wheel"),
		};
		for (const TCHAR* MatPath : PreservedTwoSidedMaterials)
		{
			UMaterialInterface* Mat = LoadObject<UMaterialInterface>(nullptr, MatPath);
			if (TestNotNull(FString::Printf(TEXT("P1.1-C1: Load preserved two-sided %s"), MatPath), Mat))
			{
				TestTrue(FString::Printf(TEXT("P1.1-C1: %s stays two-sided (zero thin-sheet holes)"), MatPath),
					Mat->IsTwoSided());
			}
		}
	}

	// 9. TourLookDev Showroom SPG cleanup: FTourLookDev::SetShowroomHeroRendering(true) directly respects Epic SPG=32.
	{
		IConsoleManager& Console = IConsoleManager::Get();
		IConsoleVariable* SpgVar = Console.FindConsoleVariable(TEXT("r.Lumen.ScreenProbeGather.DownsampleFactor"));
		IConsoleVariable* SgGiVar = Console.FindConsoleVariable(TEXT("sg.GlobalIlluminationQuality"));
		if (SpgVar && SgGiVar)
		{
			const int32 PrevSpg = SpgVar->GetInt();
			const EConsoleVariableFlags PrevSpgPri = static_cast<EConsoleVariableFlags>(SpgVar->GetFlags() & ECVF_SetByMask);
			const int32 PrevGi = SgGiVar->GetInt();
			const EConsoleVariableFlags PrevGiPri = static_cast<EConsoleVariableFlags>(SgGiVar->GetFlags() & ECVF_SetByMask);

			SgGiVar->Set(ATourMenuStage::ScalabilityEpicTierIndex, ECVF_SetByScalability);
			SpgVar->Set(ExpectedUltraSpgDownsample, ECVF_SetByScalability);
			FTourLookDev::SetShowroomHeroRendering(true);
			TestEqual(TEXT("P1.1-B2: FTourLookDev::SetShowroomHeroRendering(true) keeps Epic SPG == 32"),
				SpgVar->GetInt(), ExpectedEpicSpgDownsample);

			SgGiVar->Set(ATourMenuStage::ScalabilityUltraTierIndex, ECVF_SetByScalability);
			FTourLookDev::SetShowroomHeroRendering(true);
			TestEqual(TEXT("P1.1-B2: FTourLookDev::SetShowroomHeroRendering(true) preserves Ultra SPG == 16"),
				SpgVar->GetInt(), ExpectedUltraSpgDownsample);

			SpgVar->ClearFlags(ECVF_SetByMask);
			SpgVar->Set(PrevSpg, PrevSpgPri);
			SgGiVar->ClearFlags(ECVF_SetByMask);
			SgGiVar->Set(PrevGi, PrevGiPri);
		}
	}

	return !HasAnyErrors();
}

#endif
