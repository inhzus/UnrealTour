#include "TourExhaustBackfire.h"
#include "TourRadiometry.h"
#include "TourLookDev.h"
#include "TourVfxQuadMeshComponent.h"

#include "Components/PointLightComponent.h"
#include "HAL/IConsoleManager.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"

namespace TourExhaustBackfire
{
	static TAutoConsoleVariable<int32> CVarTourExhaustBackfire(
		TEXT("tour.Vfx.ExhaustBackfire"),
		1,
		TEXT("Enable/disable FIA GT3 exhaust backfire flashes & diffuser bounce light (0=off, 1=on)."),
		ECVF_Default);

	namespace
	{
		// ------------------------------------------------------------------------
		// Authoritative UE5 StaticMesh-verified per-vehicle pipe tip coordinates
		// (ATourCarBody local space, UE cm: +X fwd, +Y right, +Z up; road Z = -50).
		// Measured directly from SM_*_Shell LOD0 pipe lip vertex centroids.
		// ------------------------------------------------------------------------

		// 1. Lamborghini Huracan GT3 EVO2 (5.2L NA V10, 8,600 RPM):
		//    Twin recessed rear-bay exhaust pipes (SM_GT3_Shell rim X=-185.4, Y=+/-28.1,
		//    shell Z=+2.84 + StaticShellLiftM (+1.11 cm) = body-local Z=+3.95 cm).
		inline constexpr double HuracanTipXCm            = -185.40; // cm, pipe lip inside open rear engine grille
		inline constexpr double HuracanTipYCm            =   28.10; // cm, symmetric twin rear pipe half-spacing
		inline constexpr double HuracanTipZCm            =    3.95; // cm, shell +2.84 cm + 1.11 cm StaticShellLiftM
		inline constexpr float  HuracanBoreRadiusCm      =    3.70f;// cm, ~74 mm titanium tailpipe bore
		inline constexpr float  HuracanMaxJetLengthCm    =   38.0f; // cm, sharp high-velocity NA V10 flame lance
		inline constexpr float  HuracanMaxJetRadiusCm    =    7.2f; // cm, tight fin envelope
		inline constexpr float  HuracanUpshiftDurS       =    0.072f; // s, crisp 5.2L NA V10 ignition-cut crack
		inline constexpr float  HuracanDownshiftDurS     =    0.118f; // s, rich downshift auto-blip overrun flash
		inline constexpr float  HuracanOverrunDurS       =    0.092f; // s, lift-off deceleration pop
		inline constexpr float  HuracanLimiterDurS       =    0.068f; // s, 19.5 Hz hard F1-style limiter pop
		inline constexpr float  HuracanCorePeakRad       =   10.2f; // linear HDR core radiance (ACES Filmic calibrated)
		inline constexpr float  HuracanTailPeakRad       =    3.9f; // linear HDR amber tail radiance
		inline constexpr float  HuracanBounceCandelas    =    0.92f;// cd, crisp subtle rear grille & tarmac amber kiss

		// 2. Porsche 911 GT3 R (992) (4.2L NA Flat-6, 9,250 RPM):
		//    Tightly-spaced center twin rear exhaust pipes right above carbon diffuser
		//    (SM_Porsche992GT3R_Shell rim X=-203.46, Y=+/-5.32, Z=-18.41, StaticShellLiftM=0).
		inline constexpr double PorscheTipXCm            = -203.46; // cm, rearmost center twin pipe lip
		inline constexpr double PorscheTipYCm            =    5.32; // cm, tight 106 mm center-to-center twin spacing
		inline constexpr double PorscheTipZCm            =  -18.41; // cm, directly above carbon diffuser deck
		inline constexpr float  PorscheBoreRadiusCm      =    3.85f;// cm, ~77 mm twin center bores
		inline constexpr float  PorscheMaxJetLengthCm    =   35.0f; // cm, razor-sharp 9,250 RPM NA flat-6 snap
		inline constexpr float  PorscheMaxJetRadiusCm    =    5.4f; // cm, narrow envelope keeps twin cores distinct!
		inline constexpr float  PorscheUpshiftDurS       =    0.064f; // s, fastest NA pneumatic flat-6 ignition cut
		inline constexpr float  PorscheDownshiftDurS     =    0.104f; // s, crisp light-flywheel (0.18 kg*m^2) auto-blip
		inline constexpr float  PorscheOverrunDurS       =    0.084f; // s, sharp high-RPM overrun pop
		inline constexpr float  PorscheLimiterDurS       =    0.060f; // s, 9,250 RPM high-frequency limiter bark
		inline constexpr float  PorscheCorePeakRad       =    9.8f; // linear HDR core radiance
		inline constexpr float  PorscheTailPeakRad       =    3.7f; // linear HDR amber tail radiance
		inline constexpr float  PorscheBounceCandelas    =    0.82f;// cd, low pipe height gently kisses rear tarmac

		// 3. Mercedes-AMG GT3 Evo (6.2L NA Cross-Plane V8 M159, 7,300 RPM):
		//    Bilateral twin side-exit exhausts in lower rocker sill ahead of rear wheels
		//    (SM_MercedesAmgGT3Evo_Shell outer lip X=-27.58, Y=+/-99.41, Z=-27.96, StaticShellLiftM=0).
		//    Inner-to-outer bore vector points outward & rearward (~50 deg swept back).
		inline constexpr double AmgTipXCm                =  -27.58; // cm, rocker sill exhaust port center
		inline constexpr double AmgTipYCm                =   99.41; // cm, flush with outer carbon sill skirt (both L & R)
		inline constexpr double AmgTipZCm                =  -27.96; // cm, low side-exit (~22 cm above asphalt)
		inline constexpr float  AmgBoreRadiusCm          =    4.30f;// cm, wide 6.2L V8 oval side-exit bore
		inline constexpr float  AmgMaxJetLengthCm        =   38.0f; // cm, deep large-displacement V8 flame blast
		inline constexpr float  AmgMaxJetRadiusCm        =    7.6f; // cm, broader low-pressure V8 plume
		inline constexpr float  AmgUpshiftDurS           =    0.092f; // s, heavier 0.28 kg*m^2 V8 transaxle ignition cut
		inline constexpr float  AmgDownshiftDurS         =    0.142f; // s, signature thunderous 6.2L V8 overrun detonation
		inline constexpr float  AmgOverrunDurS           =    0.118f; // s, iconic AMG deceleration burble & bang
		inline constexpr float  AmgLimiterDurS           =    0.082f; // s, deep cross-plane limiter crack
		inline constexpr float  AmgCorePeakRad           =    TourRadiometry::PhysicalNitsToEngine(TourRadiometry::ExhaustCoreBasePhysicalNits); // linear HDR core radiance
		inline constexpr float  AmgTailPeakRad           =    TourRadiometry::PhysicalNitsToEngine(TourRadiometry::ExhaustTailBasePhysicalNits); // linear HDR rich amber-orange unburned fuel tail
		inline constexpr float  AmgBounceCandelas        =    TourRadiometry::PhysicalCandelasToEngine(TourRadiometry::ExhaustBounceBasePhysicalCd * 0.975f);// cd, 22 cm above tarmac gives subtle warm sill bounce

		// 4. BMW M4 GT3 (3.0L Twin-Turbo Inline-6 P58, 7,300 RPM):
		//    SINGLE RIGHT-SIDE front-fender exhaust exit immediately behind the front-right wheel
		//    (SM_BmwM4GT3_Shell outer lip X=+85.96, Y=+99.35, Z=-31.43, StaticShellLiftM=0).
		//    Left side has NO exhaust pipe (authentic P58 hot-side right-fender routing!).
		inline constexpr double BmwTipXCm                =   85.96; // cm, right front fender behind FR wheel arch
		inline constexpr double BmwTipYCm                =   99.35; // cm, right side ONLY (+Y); zero left pipe
		inline constexpr double BmwTipZCm                =  -31.43; // cm, low fender exit (~18.6 cm above asphalt)
		inline constexpr float  BmwBoreRadiusCm          =    5.00f;// cm, single large oval titanium race exit
		inline constexpr float  BmwMaxJetLengthCm        =   27.0f; // cm, compact turbine-damped P58 side-fender flame (~26-28 cm)
		inline constexpr float  BmwMaxJetRadiusCm        =    6.8f; // cm, compact single-bore plume width
		inline constexpr float  BmwUpshiftDurS           =    0.082f; // s, flat-shift turbo anti-lag cut crack
		inline constexpr float  BmwDownshiftDurS         =    0.128f; // s, turbo overrun anti-lag pop
		inline constexpr float  BmwOverrunDurS           =    0.104f; // s, pressurized wastegate/overrun pop
		inline constexpr float  BmwLimiterDurS           =    0.074f; // s, crisp P58 limiter cut
		inline constexpr float  BmwCorePeakRad           =    8.8f; // linear HDR turbine-damped core (strictly <= NA cars)
		inline constexpr float  BmwTailPeakRad           =    3.4f; // linear HDR compact amber tail radiance
		inline constexpr float  BmwBounceCandelas        =    0.72f;// cd, 18.6 cm above asphalt softly warms side tarmac

		// 5. McLaren 720S GT3 (4.0L Flat-Plane Twin-Turbo V8 M840T, 8,000 RPM):
		//    High rear twin top-angled exhausts flanking the rear McLaren grille badge
		//    (SM_McLaren720SGT3_Shell opening X=-180.80, Y=+/-28.79, Z=+14.80, angled ~21.7 deg upward).
		inline constexpr double McLarenTipXCm            = -180.80; // cm, upper rear decklid exhaust mouth
		inline constexpr double McLarenTipYCm            =   28.79; // cm, symmetric twin high rear pipe spacing
		inline constexpr double McLarenTipZCm            =   14.80; // cm, high decklid mounting above diffuser
		inline constexpr float  McLarenBoreRadiusCm      =    4.00f;// cm, ~80 mm slash-cut race pipes
		inline constexpr float  McLarenMaxJetLengthCm    =   34.0f; // cm, short high-exit twin-turbo lance
		inline constexpr float  McLarenMaxJetRadiusCm    =    6.8f; // cm, crisp twin supersonic cone
		inline constexpr float  McLarenUpshiftDurS       =    0.076f; // s, rapid 33 ms Xtrac flat-shift anti-lag crack
		inline constexpr float  McLarenDownshiftDurS     =    0.122f; // s, crisp flat-plane TT V8 auto-blip detonation
		inline constexpr float  McLarenOverrunDurS       =    0.098f; // s, high-boost lift-off overrun bang
		inline constexpr float  McLarenLimiterDurS       =    0.070f; // s, 8,000 RPM flat-plane limiter crack
		inline constexpr float  McLarenCorePeakRad       =    9.2f; // linear HDR turbine-damped TT V8 core (strictly <= NA cars)
		inline constexpr float  McLarenTailPeakRad       =    3.6f; // linear HDR amber tail radiance
		inline constexpr float  McLarenBounceCandelas    =    0.86f;// cd, warms rear decklid, wing underside & tarmac

		FTourExhaustBackfireSpec MakeSu7Spec()
		{
			FTourExhaustBackfireSpec S;
			S.VehicleId = ETourVehicleId::Su7Ultra;
			S.bHasCombustionExhaust = false; // Strictly disabled on EV!
			S.Aspiration = EAspirationKind::Electric;
			S.TipCount = 0;
			S.CorePeakRadiance = 0.0f;
			S.TailPeakRadiance = 0.0f;
			S.BounceLightPeakCandelas = 0.0f;
			return S;
		}

		FTourExhaustBackfireSpec MakeHuracanSpec()
		{
			FTourExhaustBackfireSpec S;
			S.VehicleId = ETourVehicleId::HuracanGt3;
			S.bHasCombustionExhaust = true;
			S.Aspiration = EAspirationKind::NaturallyAspirated;
			S.TipCount = 2;
			const FVector Dir = FVector(-1.0, 0.0, 0.02).GetSafeNormal();
			S.Tips[0] = { FVector(HuracanTipXCm, -HuracanTipYCm, HuracanTipZCm), Dir, HuracanBoreRadiusCm, HuracanMaxJetLengthCm, HuracanMaxJetRadiusCm, 0.17f };
			S.Tips[1] = { FVector(HuracanTipXCm,  HuracanTipYCm, HuracanTipZCm), Dir, HuracanBoreRadiusCm, HuracanMaxJetLengthCm, HuracanMaxJetRadiusCm, 0.63f };
			S.BounceLightOffsetCm = FVector(HuracanTipXCm - 26.0, 0.0, HuracanTipZCm - 12.0);
			S.bLightMirrorCameraSide = false;
			S.UpshiftDurationS = HuracanUpshiftDurS;
			S.DownshiftDurationS = HuracanDownshiftDurS;
			S.OverrunDurationS = HuracanOverrunDurS;
			S.LimiterDurationS = HuracanLimiterDurS;
			S.CoreDurationFrac = 0.34f;
			S.CorePeakRadiance = HuracanCorePeakRad;
			S.TailPeakRadiance = HuracanTailPeakRad;
			S.BounceLightPeakCandelas = HuracanBounceCandelas;
			// Option A FIA GT3 NA V10 calibration: upshift 25-30%, downshift 50-55%, lift-off 25%, secondary 12%, overrun 0.30x.
			S.UpshiftFireProb = 0.28f;
			S.DownshiftFireProb = 0.52f;
			S.LiftOffFireProb = 0.25f;
			S.OverrunPopProbScale = 0.30f;
			S.LimiterPopRate = 0.78f; // Matches TourAudioDsp.h HuracanV10
			S.LimiterPopCooldownS = 0.050f;
			S.MinRetriggerCooldownS = 0.045f;
			S.SecondaryOverrunChance = 0.12f;
			return S;
		}

		FTourExhaustBackfireSpec MakePorsche992Spec()
		{
			FTourExhaustBackfireSpec S;
			S.VehicleId = ETourVehicleId::Porsche992Gt3R;
			S.bHasCombustionExhaust = true;
			S.Aspiration = EAspirationKind::NaturallyAspirated;
			S.TipCount = 2;
			const FVector Dir = FVector(-1.0, 0.0, 0.015).GetSafeNormal();
			S.Tips[0] = { FVector(PorscheTipXCm, -PorscheTipYCm, PorscheTipZCm), Dir, PorscheBoreRadiusCm, PorscheMaxJetLengthCm, PorscheMaxJetRadiusCm, 0.23f };
			S.Tips[1] = { FVector(PorscheTipXCm,  PorscheTipYCm, PorscheTipZCm), Dir, PorscheBoreRadiusCm, PorscheMaxJetLengthCm, PorscheMaxJetRadiusCm, 0.79f };
			S.BounceLightOffsetCm = FVector(PorscheTipXCm - 24.0, 0.0, PorscheTipZCm - 6.0);
			S.bLightMirrorCameraSide = false;
			S.UpshiftDurationS = PorscheUpshiftDurS;
			S.DownshiftDurationS = PorscheDownshiftDurS;
			S.OverrunDurationS = PorscheOverrunDurS;
			S.LimiterDurationS = PorscheLimiterDurS;
			S.CoreDurationFrac = 0.35f;
			S.CorePeakRadiance = PorscheCorePeakRad;
			S.TailPeakRadiance = PorscheTailPeakRad;
			S.BounceLightPeakCandelas = PorscheBounceCandelas;
			// Option A FIA GT3 NA Flat-6 calibration: upshift 15-20%, downshift 40-45%, lift-off 20%, secondary 10%, overrun 0.25x.
			S.UpshiftFireProb = 0.18f;
			S.DownshiftFireProb = 0.42f;
			S.LiftOffFireProb = 0.20f;
			S.OverrunPopProbScale = 0.25f;
			S.LimiterPopRate = 0.74f; // Matches TourAudioDsp.h Porsche992Flat6
			S.LimiterPopCooldownS = 0.048f;
			S.MinRetriggerCooldownS = 0.042f;
			S.SecondaryOverrunChance = 0.10f;
			return S;
		}

		FTourExhaustBackfireSpec MakeAmgSpec()
		{
			FTourExhaustBackfireSpec S;
			S.VehicleId = ETourVehicleId::MercedesAmgGt3Evo;
			S.bHasCombustionExhaust = true;
			S.Aspiration = EAspirationKind::NaturallyAspirated;
			S.TipCount = 2;
			const FVector DirL = FVector(-0.64, -0.76, 0.06).GetSafeNormal();
			const FVector DirR = FVector(-0.64,  0.76, 0.06).GetSafeNormal();
			S.Tips[0] = { FVector(AmgTipXCm, -AmgTipYCm, AmgTipZCm), DirL, AmgBoreRadiusCm, AmgMaxJetLengthCm, AmgMaxJetRadiusCm, 0.31f };
			S.Tips[1] = { FVector(AmgTipXCm,  AmgTipYCm, AmgTipZCm), DirR, AmgBoreRadiusCm, AmgMaxJetLengthCm, AmgMaxJetRadiusCm, 0.74f };
			// Single pooled bounce light mirrors dynamically to the camera-facing side (+Y or -Y).
			S.BounceLightOffsetCm = FVector(AmgTipXCm - 16.0, AmgTipYCm + 22.0, AmgTipZCm - 4.0);
			S.bLightMirrorCameraSide = true;
			S.UpshiftDurationS = AmgUpshiftDurS;
			S.DownshiftDurationS = AmgDownshiftDurS;
			S.OverrunDurationS = AmgOverrunDurS;
			S.LimiterDurationS = AmgLimiterDurS;
			S.CoreDurationFrac = 0.30f; // Slightly longer warm amber tail on large-displacement 6.2L V8
			S.CorePeakRadiance = AmgCorePeakRad;
			S.TailPeakRadiance = AmgTailPeakRad;
			S.BounceLightPeakCandelas = AmgBounceCandelas;
			// Option A FIA GT3 NA 6.2L V8 calibration: upshift 30-35%, downshift 55-65%, lift-off 35%, secondary 18%, overrun 0.35x.
			S.UpshiftFireProb = 0.32f;
			S.DownshiftFireProb = 0.60f;
			S.LiftOffFireProb = 0.35f;
			S.OverrunPopProbScale = 0.35f;
			S.LimiterPopRate = 0.94f; // Matches TourAudioDsp.h MercedesAmgV8
			S.LimiterPopCooldownS = 0.056f;
			S.MinRetriggerCooldownS = 0.048f;
			S.SecondaryOverrunChance = 0.18f;
			return S;
		}

		FTourExhaustBackfireSpec MakeBmwM4Spec()
		{
			FTourExhaustBackfireSpec S;
			S.VehicleId = ETourVehicleId::BmwM4Gt3;
			S.bHasCombustionExhaust = true;
			S.Aspiration = EAspirationKind::TwinTurbocharged;
			S.TipCount = 1; // Authentic single right front-fender exit ONLY!
			const FVector DirR = FVector(-0.58, 0.81, 0.04).GetSafeNormal();
			S.Tips[0] = { FVector(BmwTipXCm, BmwTipYCm, BmwTipZCm), DirR, BmwBoreRadiusCm, BmwMaxJetLengthCm, BmwMaxJetRadiusCm, 0.41f };
			S.BounceLightOffsetCm = FVector(BmwTipXCm - 12.0, BmwTipYCm + 24.0, BmwTipZCm - 3.0);
			S.bLightMirrorCameraSide = false;
			S.UpshiftDurationS = BmwUpshiftDurS;
			S.DownshiftDurationS = BmwDownshiftDurS;
			S.OverrunDurationS = BmwOverrunDurS;
			S.LimiterDurationS = BmwLimiterDurS;
			S.CoreDurationFrac = 0.35f;
			S.CorePeakRadiance = BmwCorePeakRad;
			S.TailPeakRadiance = BmwTailPeakRad;
			S.BounceLightPeakCandelas = BmwBounceCandelas;
			// Option A FIA GT3 TT I6 calibration (turbine + FIA cat flame quenching): upshift 5-10%, downshift 15-22%, lift-off 10%, secondary 6%, overrun 0.15x.
			S.UpshiftFireProb = 0.07f;
			S.DownshiftFireProb = 0.18f;
			S.LiftOffFireProb = 0.10f;
			S.OverrunPopProbScale = 0.15f;
			S.LimiterPopRate = 0.82f; // Matches TourAudioDsp.h BmwM4TurboI6
			S.LimiterPopCooldownS = 0.055f;
			S.MinRetriggerCooldownS = 0.046f;
			S.SecondaryOverrunChance = 0.06f;
			return S;
		}

		FTourExhaustBackfireSpec MakeMcLaren720SSpec()
		{
			FTourExhaustBackfireSpec S;
			S.VehicleId = ETourVehicleId::McLaren720SGt3;
			S.bHasCombustionExhaust = true;
			S.Aspiration = EAspirationKind::TwinTurbocharged;
			S.TipCount = 2;
			// Exact slash-cut top-exit pipe axis measured from SM_McLaren720SGT3_Shell (~21.7 deg upward).
			const FVector Dir = FVector(-0.929, 0.0, 0.370).GetSafeNormal();
			S.Tips[0] = { FVector(McLarenTipXCm, -McLarenTipYCm, McLarenTipZCm), Dir, McLarenBoreRadiusCm, McLarenMaxJetLengthCm, McLarenMaxJetRadiusCm, 0.19f };
			S.Tips[1] = { FVector(McLarenTipXCm,  McLarenTipYCm, McLarenTipZCm), Dir, McLarenBoreRadiusCm, McLarenMaxJetLengthCm, McLarenMaxJetRadiusCm, 0.68f };
			S.BounceLightOffsetCm = FVector(McLarenTipXCm - 28.0, 0.0, McLarenTipZCm + 10.0);
			S.bLightMirrorCameraSide = false;
			S.UpshiftDurationS = McLarenUpshiftDurS;
			S.DownshiftDurationS = McLarenDownshiftDurS;
			S.OverrunDurationS = McLarenOverrunDurS;
			S.LimiterDurationS = McLarenLimiterDurS;
			S.CoreDurationFrac = 0.36f;
			S.CorePeakRadiance = McLarenCorePeakRad;
			S.TailPeakRadiance = McLarenTailPeakRad;
			S.BounceLightPeakCandelas = McLarenBounceCandelas;
			// Option A FIA GT3 TT V8 calibration (short high-exit pipes, turbine damped): upshift 10-15%, downshift 28-35%, lift-off 18%, secondary 10%, overrun 0.20x.
			S.UpshiftFireProb = 0.12f;
			S.DownshiftFireProb = 0.32f;
			S.LiftOffFireProb = 0.18f;
			S.OverrunPopProbScale = 0.20f;
			S.LimiterPopRate = 0.76f; // Matches TourAudioDsp.h McLaren720STurboV8
			S.LimiterPopCooldownS = 0.052f;
			S.MinRetriggerCooldownS = 0.044f;
			S.SecondaryOverrunChance = 0.10f;
			return S;
		}

		const TStaticArray<FTourExhaustBackfireSpec, static_cast<uint32>(ETourVehicleId::Count)>& SpecTable()
		{
			static const TStaticArray<FTourExhaustBackfireSpec, static_cast<uint32>(ETourVehicleId::Count)> Table = []()
			{
				TStaticArray<FTourExhaustBackfireSpec, static_cast<uint32>(ETourVehicleId::Count)> Out;
				Out[VehicleIdIndex(ETourVehicleId::Su7Ultra)]          = MakeSu7Spec();
				Out[VehicleIdIndex(ETourVehicleId::HuracanGt3)]        = MakeHuracanSpec();
				Out[VehicleIdIndex(ETourVehicleId::Porsche992Gt3R)]    = MakePorsche992Spec();
				Out[VehicleIdIndex(ETourVehicleId::MercedesAmgGt3Evo)] = MakeAmgSpec();
				Out[VehicleIdIndex(ETourVehicleId::BmwM4Gt3)]          = MakeBmwM4Spec();
				Out[VehicleIdIndex(ETourVehicleId::McLaren720SGt3)]    = MakeMcLaren720SSpec();
				return Out;
			}();
			return Table;
		}
	}

	const FTourExhaustBackfireSpec& GetVehicleSpec(ETourVehicleId VehicleId)
	{
		return SpecTable()[VehicleIdIndex(VehicleId)];
	}

	float ComputeHeatHazeStrength(
		float RpmRatio,
		float VehicleSpeedMps,
		float ExhaustHeat01,
		bool bHasCombustionExhaust,
		bool bShowroomOrStability)
	{
		if (!bHasCombustionExhaust || bShowroomOrStability)
		{
			return 0.0f;
		}
		const float SafeRpm = FMath::IsFinite(RpmRatio) ? FMath::Clamp(RpmRatio, 0.0f, 1.15f) : 0.0f;
		const float SafeSpeed = FMath::IsFinite(VehicleSpeedMps) ? FMath::Max(0.0f, VehicleSpeedMps) : 0.0f;
		const float SafeHeat = FMath::IsFinite(ExhaustHeat01) ? FMath::Clamp(ExhaustHeat01, 0.0f, 1.0f) : 0.0f;
		// Engine must be running (idle >= ~15% redline) or exhaust still hot after braking/coasting.
		const float ThermalDrive = FMath::Clamp(0.45f + 0.55f * FMath::Max(SafeHeat, SafeRpm * 0.85f), 0.0f, 1.0f);
		const float RpmGate = FMath::SmoothStep(0.08f, 0.25f, FMath::Max(SafeRpm, SafeHeat * 0.5f));
		// Strongest convective shimmer at grid idle & corner exits (0..22 m/s); slipstream thins at >55 m/s.
		const float SlipstreamAtten = FMath::Lerp(1.0f, 0.32f, FMath::SmoothStep(14.0f, 65.0f, SafeSpeed));
		return FMath::Clamp(ThermalDrive * RpmGate * SlipstreamAtten * (0.72f + 0.28f * SafeRpm), 0.0f, 1.0f);
	}

	bool HasCombustionExhaust(ETourVehicleId VehicleId)
	{
		return GetVehicleSpec(VehicleId).bHasCombustionExhaust;
	}

	float ResolveBounceLightAtmosphereScale(const TourAtmosphere::FTourResolvedAtmosphere& ResolvedAtmos)
	{
		using TourAtmosphere::ETourResolvedTimeOfDay;
		using TourAtmosphere::ETourResolvedWeatherState;
		using TourAtmosphere::ETourWeather;

		// Preserve exact legacy dry baseline (1.0f, except Dusk+Overcast = 0.85f).
		if (ResolvedAtmos.Weather == ETourWeather::Clear || ResolvedAtmos.Weather == ETourWeather::Cloudy)
		{
			return 1.0f;
		}
		if (ResolvedAtmos.Weather == ETourWeather::Overcast)
		{
			return (ResolvedAtmos.TimeOfDay == ETourResolvedTimeOfDay::Dusk)
				? Constants::DuskOvercastBounceScale
				: 1.0f;
		}

		const ETourResolvedWeatherState State =
			TourAtmosphere::ResolveInitialWeatherState(ResolvedAtmos.Weather);
		if (State == ETourResolvedWeatherState::HeavyRain)
		{
			return (ResolvedAtmos.TimeOfDay == ETourResolvedTimeOfDay::Dusk) ? 0.70f : 0.74f;
		}
		if (State == ETourResolvedWeatherState::LightRain)
		{
			return (ResolvedAtmos.TimeOfDay == ETourResolvedTimeOfDay::Dusk) ? 0.78f : 0.82f;
		}
		return 1.0f;
	}

	void ResolveBounceLightWetResponse(
		const TourAtmosphere::FTourResolvedAtmosphere& ResolvedAtmos,
		float& OutDiffuseScale,
		float& OutSpecularScale,
		float& OutSourceRadiusCm)
	{
		using TourAtmosphere::ETourResolvedWeatherState;
		OutDiffuseScale = 1.0f;
		OutSpecularScale = 1.0f;
		OutSourceRadiusCm = Constants::BounceLightSourceRadiusCm;

		const ETourResolvedWeatherState State =
			TourAtmosphere::ResolveInitialWeatherState(ResolvedAtmos.Weather);
		if (State == ETourResolvedWeatherState::HeavyRain)
		{
			// Damp diffuse tarmac wash while preserving full crisp wet specular backfire glint.
			OutDiffuseScale = 0.58f;
			OutSpecularScale = 1.00f;
			OutSourceRadiusCm = 13.5f;
		}
		else if (State == ETourResolvedWeatherState::LightRain)
		{
			OutDiffuseScale = 0.72f;
			OutSpecularScale = 1.00f;
			OutSourceRadiusCm = 13.0f;
		}
	}

	// ============================================================================
	// FTourExhaustBackfireController (Pure Zero-Alloc State Machine & Thermal Curve)
	// ============================================================================

	void FTourExhaustBackfireController::Configure(ETourVehicleId VehicleId, uint32 DeterministicSeed)
	{
		Spec = GetVehicleSpec(VehicleId);
		RngState = (DeterministicSeed == 0u) ? 0x9E3779B9u : DeterministicSeed;
		bConfigured = true;
		Reset();
	}

	void FTourExhaustBackfireController::Reset()
	{
		bFlashActive = false;
		ActiveKind = ETriggerKind::None;
		LastTriggerKind = ETriggerKind::None;
		FlashAgeS = 0.0f;
		FlashDurationS = 0.0f;
		FlashIntensity = 0.0f;
		LastTriggerIntensity = 0.0f;
		ActiveSeedPhase = 0.0f;
		bCutEngaged = false;
		bBlipEngaged = false;
		PrevThrottle = 0.0f;
		LiftDecay = 0.0f;
		OverrunSmooth = 0.0f;
		ExhaustHeat = 0.0f;
		LimiterHoldS = 0.0f;
		PopCooldownS = 0.0f;
		LimiterCooldownS = 0.0f;
		RetriggerCooldownS = 0.0f;
		TimeSinceLastTriggerS = 10.0f;
		TimeSinceLastExtinguishS = 10.0f;
		PendingSecondaryDelayS = -1.0f;
		PendingSecondaryScale = 0.0f;
	}

	void FTourExhaustBackfireController::PreheatExhaust(float Heat01)
	{
		if (!bConfigured || !Spec.bHasCombustionExhaust || Spec.TipCount <= 0)
		{
			ExhaustHeat = 0.0f;
			return;
		}
		ExhaustHeat = FMath::IsFinite(Heat01) ? FMath::Clamp(Heat01, 0.0f, 1.0f) : 0.0f;
	}

	float FTourExhaustBackfireController::ComputeHeatProbScale(float MinHeat) const
	{
		if (ExhaustHeat < MinHeat)
		{
			return 0.0f;
		}
		const float HotSpan = FMath::Max(Constants::ExhaustHeatFullHot - MinHeat, 0.05f);
		const float T = FMath::Clamp((ExhaustHeat - MinHeat) / HotSpan, 0.0f, 1.0f);
		return FMath::Lerp(Constants::ExhaustHeatMinProbScale, 1.0f, T);
	}

	float FTourExhaustBackfireController::NextRand01()
	{
		// Deterministic xorshift32 (zero heap, zero global RNG state).
		uint32 X = RngState;
		X ^= X << 13;
		X ^= X >> 17;
		X ^= X << 5;
		RngState = (X == 0u) ? 0x9E3779B9u : X;
		return float(RngState & 0x00FFFFFFu) / float(0x01000000u);
	}

	float FTourExhaustBackfireController::ResolveDurationForKind(ETriggerKind Kind, float IntensityScale) const
	{
		float BaseS = Spec.DownshiftDurationS;
		switch (Kind)
		{
		case ETriggerKind::UpshiftIgnitionCut: BaseS = Spec.UpshiftDurationS; break;
		case ETriggerKind::DownshiftAutoBlip:  BaseS = Spec.DownshiftDurationS; break;
		case ETriggerKind::LiftOffOverrunPop:  BaseS = Spec.OverrunDurationS; break;
		case ETriggerKind::LimiterCutPop:      BaseS = Spec.LimiterDurationS; break;
		default:                               return 0.0f;
		}
		const float Mod = 0.86f + 0.18f * FMath::Clamp(IntensityScale, 0.3f, 1.25f);
		return FMath::Clamp(BaseS * Mod, Constants::MinFlashDurationS, Constants::MaxFlashDurationS);
	}

	bool FTourExhaustBackfireController::TriggerInternal(ETriggerKind Kind, float IntensityScale, bool bApplyRapidCascadeDamping)
	{
		if (!bConfigured || !Spec.bHasCombustionExhaust || Spec.TipCount <= 0 || Kind == ETriggerKind::None)
		{
			return false;
		}
		if (Kind == ETriggerKind::DownshiftAutoBlip || Kind == ETriggerKind::UpshiftIgnitionCut)
		{
			// Cancel any queued secondary crackle from an earlier gear so 6->1 cascades never chain.
			PendingSecondaryDelayS = -1.0f;
			PendingSecondaryScale = 0.0f;
		}

		const bool bWasLuminous = bFlashActive && (FlashAgeS >= 0.0f);
		const bool bRapidCascade = bApplyRapidCascadeDamping && (TimeSinceLastTriggerS < Constants::RapidCascadeWindowS);

		float SafeScale = FMath::IsFinite(IntensityScale) ? FMath::Clamp(IntensityScale, 0.25f, 1.35f) : 1.0f;
		float ResolvedDurS = ResolveDurationForKind(Kind, SafeScale);
		float InitialAgeS = 0.0f;

		if (bRapidCascade)
		{
			// Enforce brief dark-gap separation & damp duration/intensity when consecutive triggers
			// arrive < 0.16 s apart (e.g. Monza Rettifilo / Roggia 6->1 heavy-braking downshifts).
			SafeScale = FMath::Clamp(SafeScale * Constants::RapidCascadeIntensityScale, 0.25f, 1.35f);
			ResolvedDurS = FMath::Clamp(
				ResolvedDurS * Constants::RapidCascadeDurationScale,
				Constants::MinFlashDurationS,
				Constants::MaxFlashDurationS);
			if (bWasLuminous)
			{
				InitialAgeS = -Constants::RapidCascadeDarkGapS;
			}
			else if (!bFlashActive && TimeSinceLastExtinguishS < Constants::RapidCascadeDarkGapS)
			{
				InitialAgeS = -(Constants::RapidCascadeDarkGapS - TimeSinceLastExtinguishS);
			}
		}

		bFlashActive = true;
		ActiveKind = Kind;
		LastTriggerKind = Kind;
		FlashAgeS = InitialAgeS;
		FlashDurationS = ResolvedDurS;
		FlashIntensity = SafeScale;
		LastTriggerIntensity = SafeScale;
		ActiveSeedPhase = NextRand01();
		++TriggerCounter;
		RetriggerCooldownS = Spec.MinRetriggerCooldownS;
		TimeSinceLastTriggerS = 0.0f;
		return true;
	}

	bool FTourExhaustBackfireController::Trigger(ETriggerKind Kind, float IntensityScale, bool bApplyCascadeDamping)
	{
		return TriggerInternal(Kind, IntensityScale, bApplyCascadeDamping);
	}

	FTourExhaustBackfireEval FTourExhaustBackfireController::EvaluateAtAge(
		const FTourExhaustBackfireSpec& InSpec,
		ETriggerKind Kind,
		float AgeS,
		float DurationS,
		float IntensityScale,
		float SeedPhase,
		uint32 TriggerCount)
	{
		FTourExhaustBackfireEval Out;
		Out.TriggerCount = TriggerCount;
		Out.BackfireEventId = TriggerCount;
		Out.SeedPhase = SeedPhase;

		if (!InSpec.bHasCombustionExhaust || InSpec.TipCount <= 0 || Kind == ETriggerKind::None)
		{
			return Out;
		}

		const float ClampedDurS = FMath::Clamp(DurationS, Constants::MinFlashDurationS, Constants::MaxFlashDurationS);
		if (!FMath::IsFinite(AgeS) || AgeS < 0.0f || AgeS >= ClampedDurS || AgeS >= Constants::MaxFlashDurationS)
		{
			return Out;
		}

		const float SafeScale = FMath::IsFinite(IntensityScale) ? FMath::Clamp(IntensityScale, 0.25f, 1.35f) : 1.0f;
		const float NormAge = FMath::Clamp(AgeS / ClampedDurS, 0.0f, 1.0f);

		// Violent detonation rise (first ~6 ms) -> incandescent blue-white core (20..45 ms)
		// -> rapid decay into tight amber-orange tail -> exact 0.0 at DurationS (<= 150 ms).
		const float RiseEnv = FMath::SmoothStep(0.0f, Constants::CoreRiseTimeS, AgeS);
		const float CoreDurS = FMath::Clamp(ClampedDurS * InSpec.CoreDurationFrac, Constants::MinCoreDurationS, Constants::MaxCoreDurationS);

		float CoreEnv = 0.0f;
		if (AgeS < CoreDurS)
		{
			const float CoreT = FMath::Clamp(AgeS / CoreDurS, 0.0f, 1.0f);
			// Sharp shock peak then crisp exponential-quadratic collapse of ionized plasma core.
			CoreEnv = RiseEnv * FMath::Pow(1.0f - CoreT, 1.85f);
		}

		// Amber-orange unburned hydrocarbon tail peaks slightly after core shock and decays smoothly to 0.
		const float TailRise = FMath::SmoothStep(0.0f, Constants::CoreRiseTimeS * 1.8f, AgeS);
		const float TailDecay = FMath::Pow(1.0f - NormAge, 1.55f);
		const float TailEnv = TailRise * TailDecay;

		// Kind-specific physical signature (downshift auto-blip = fullest lance; upshift cut = sharpest snap).
		float KindCoreScale = 1.0f;
		float KindTailScale = 1.0f;
		float KindLenScale  = 1.0f;
		switch (Kind)
		{
		case ETriggerKind::DownshiftAutoBlip:
			KindCoreScale = 1.06f;
			KindTailScale = 1.08f;
			KindLenScale  = 1.00f;
			break;
		case ETriggerKind::UpshiftIgnitionCut:
			KindCoreScale = 1.12f;
			KindTailScale = 0.86f;
			KindLenScale  = 0.90f;
			break;
		case ETriggerKind::LiftOffOverrunPop:
			KindCoreScale = 0.84f;
			KindTailScale = 0.92f;
			KindLenScale  = 0.78f;
			break;
		case ETriggerKind::LimiterCutPop:
			KindCoreScale = 0.96f;
			KindTailScale = 0.78f;
			KindLenScale  = 0.74f;
			break;
		default:
			break;
		}

		const float CoreRad = InSpec.CorePeakRadiance * CoreEnv * KindCoreScale * SafeScale;
		const float TailRad = InSpec.TailPeakRadiance * TailEnv * KindTailScale * SafeScale;

		// HeatPhase: 1.0 during blue-white core peak (0..25 ms), drops smoothly to 0.0 during amber tail.
		const float HeatPhase = FMath::Clamp(1.0f - FMath::SmoothStep(0.08f, 0.52f, NormAge), 0.0f, 1.0f);

		// Flame lance expands rapidly to peak reach at ~20% age, then retracts tightly back into pipe mouth.
		const float Expand = FMath::SmoothStep(0.0f, 0.16f, NormAge);
		const float Retract = 1.0f - 0.62f * FMath::SmoothStep(0.24f, 1.0f, NormAge);
		const float ActiveLen = FMath::Clamp((0.36f + 0.64f * Expand) * Retract * KindLenScale * FMath::Lerp(0.82f, 1.08f, FMath::Clamp(SafeScale, 0.f, 1.f)), 0.22f, 1.0f);

		// Effective blended flash chromaticity (blue-white peak -> hot gold -> deep amber-orange tail).
		const float TotalRad = CoreRad + TailRad;
		FLinearColor BlendedColor = Constants::TailBlackbodyColor;
		if (TotalRad > 1.e-4f)
		{
			const float CoreW = CoreRad / TotalRad;
			const float TailW = TailRad / TotalRad;
			BlendedColor = Constants::CoreBlackbodyColor * CoreW + Constants::TailBlackbodyColor * TailW;
		}

		// Pooled tarmac/diffuser bounce light tracks peak detonation energy and cools from blue-white/gold to amber.
		const float BounceEnv = FMath::Clamp(0.62f * CoreEnv + 0.58f * TailEnv, 0.0f, 1.0f);
		const float BounceCd = InSpec.BounceLightPeakCandelas * BounceEnv * SafeScale;
		const FLinearColor BounceCol = FMath::Lerp(Constants::BounceTailColor, Constants::BouncePeakColor, HeatPhase);

		Out.bActive = (TotalRad > 1.e-3f);
		Out.ActiveKind = Out.bActive ? Kind : ETriggerKind::None;
		Out.AgeS = AgeS;
		Out.DurationS = ClampedDurS;
		Out.NormalizedAge = NormAge;
		Out.HeatPhase = HeatPhase;
		Out.CoreRadiance = Out.bActive ? CoreRad : 0.0f;
		Out.TailRadiance = Out.bActive ? TailRad : 0.0f;
		Out.ActiveLengthNorm = Out.bActive ? ActiveLen : 0.0f;
		Out.BounceLightCandelas = Out.bActive ? BounceCd : 0.0f;
		Out.ApparentColor = Out.bActive ? BlendedColor : FLinearColor::Black;
		Out.BounceColor = Out.bActive ? BounceCol : FLinearColor::Black;
		Out.EventTriggerKind = Out.bActive ? Kind : ETriggerKind::None;
		Out.EventIntensity = Out.bActive ? SafeScale : 0.0f;
		return Out;
	}

	FTourExhaustBackfireEval FTourExhaustBackfireController::EvaluateCurrent() const
	{
		if (!bFlashActive || !Spec.bHasCombustionExhaust)
		{
			FTourExhaustBackfireEval Idle;
			Idle.TriggerCount = TriggerCounter;
			Idle.BackfireEventId = TriggerCounter;
			Idle.EventTriggerKind = LastTriggerKind;
			Idle.EventIntensity = LastTriggerIntensity;
			return Idle;
		}
		FTourExhaustBackfireEval Cur = EvaluateAtAge(Spec, ActiveKind, FlashAgeS, FlashDurationS, FlashIntensity, ActiveSeedPhase, TriggerCounter);
		// Preserve last-fired event metadata even during rapid-cascade dark-gap blanking (FlashAgeS < 0).
		Cur.BackfireEventId = TriggerCounter;
		Cur.EventTriggerKind = LastTriggerKind;
		Cur.EventIntensity = LastTriggerIntensity;
		return Cur;
	}

	FTourExhaustBackfireEval FTourExhaustBackfireController::Step(const FTourExhaustBackfireTelemetry& Telemetry, float DeltaSeconds)
	{
		if (!bConfigured || !Spec.bHasCombustionExhaust || Spec.TipCount <= 0)
		{
			bFlashActive = false;
			return EvaluateCurrent();
		}

		const float Dt = (FMath::IsFinite(DeltaSeconds) && DeltaSeconds > 0.0f)
			? FMath::Clamp(DeltaSeconds, 0.0f, 0.25f)
			: 0.0f;

		// Advance active flash age and extinguish cleanly at DurationS (strictly <= 150 ms).
		if (Dt > 0.0f)
		{
			TimeSinceLastTriggerS = FMath::Min(TimeSinceLastTriggerS + Dt, 10.0f);
			if (bFlashActive)
			{
				FlashAgeS += Dt;
				if (FlashAgeS >= FlashDurationS || FlashAgeS >= Constants::MaxFlashDurationS)
				{
					bFlashActive = false;
					ActiveKind = ETriggerKind::None;
					FlashAgeS = 0.0f;
					FlashDurationS = 0.0f;
					TimeSinceLastExtinguishS = 0.0f;
				}
			}
			else
			{
				TimeSinceLastExtinguishS = FMath::Min(TimeSinceLastExtinguishS + Dt, 10.0f);
			}
		}

		PopCooldownS = FMath::Max(0.0f, PopCooldownS - Dt);
		LimiterCooldownS = FMath::Max(0.0f, LimiterCooldownS - Dt);
		RetriggerCooldownS = FMath::Max(0.0f, RetriggerCooldownS - Dt);

		const float SafeRedline = FMath::Max(FMath::IsFinite(Telemetry.RedlineRpm) ? Telemetry.RedlineRpm : 8500.0f, 2000.0f);
		const float SafeRpm = FMath::Clamp(FMath::IsFinite(Telemetry.Rpm) ? Telemetry.Rpm : 0.0f, 0.0f, SafeRedline * 1.25f);
		const float RpmRatio = FMath::Clamp(SafeRpm / SafeRedline, 0.0f, 1.15f);
		const float Thr = FMath::Clamp(FMath::IsFinite(Telemetry.Throttle) ? Telemetry.Throttle : 0.0f, 0.0f, 1.0f);
		const float Cut = Telemetry.bPhysicsGearbox
			? FMath::Clamp(FMath::IsFinite(Telemetry.PhysicsShiftCut) ? Telemetry.PhysicsShiftCut : 0.0f, 0.0f, 1.0f)
			: 0.0f;
		const float Blip = Telemetry.bPhysicsGearbox
			? FMath::Clamp(FMath::IsFinite(Telemetry.PhysicsBlip) ? Telemetry.PhysicsBlip : 0.0f, 0.0f, 1.0f)
			: 0.0f;

		// Zero-alloc exhaust manifold/tailpipe thermal accumulation [0..1]:
		// Builds over ~2.5-3.5 s under high load/high RPM; cools smoothly on overrun/low speed.
		if (Dt > 0.0f)
		{
			const float RpmHeatTerm = FMath::Clamp((RpmRatio - 0.30f) / 0.55f, 0.0f, 1.0f);
			const float TargetHeat = FMath::Clamp(Thr * RpmHeatTerm, 0.0f, 1.0f);
			const float HeatTauS = (TargetHeat > ExhaustHeat)
				? Constants::ExhaustHeatBuildTauS
				: Constants::ExhaustHeatCoolTauS;
			const float HeatAlpha = 1.0f - FMath::Exp(-Dt / HeatTauS);
			ExhaustHeat = FMath::Clamp(ExhaustHeat + HeatAlpha * (TargetHeat - ExhaustHeat), 0.0f, 1.0f);
		}

		// Smooth overrun energy matching TourAudioPowertrain.cpp.
		const float OverrunWant = FMath::Clamp((RpmRatio - 0.20f) * 1.8f, 0.0f, 1.0f) * FMath::Clamp(1.0f - 3.8f * Thr, 0.0f, 1.0f);
		const float SlowAlpha = 1.0f - FMath::Exp(-Dt * 22.0f);
		OverrunSmooth += SlowAlpha * (OverrunWant - OverrunSmooth);
		LiftDecay = FMath::Max(0.0f, LiftDecay * (1.0f - 2.8f * Dt));

		// 1. 0-Frame Subset Upshift Ignition-Cut Re-Light Bang (aligned to TourAudioPowertrain & TourAudioRivals):
		//    Latches when Cut > 0.48, evaluates strict physical AND gate + per-car probability on re-light edge Cut < 0.22.
		bool bFiredShiftTriggerThisFrame = false;
		if (Telemetry.bPhysicsGearbox)
		{
			if (Cut > Constants::AudioSyncCutEngageThresh)
			{
				bCutEngaged = true;
			}
			else if (bCutEngaged && Cut < Constants::AudioSyncCutReleaseThresh)
			{
				bCutEngaged = false;
				if (RpmRatio >= Constants::UpshiftMinRpmRatio
					&& Thr >= Constants::UpshiftMinThrottle
					&& ExhaustHeat >= Constants::UpshiftMinHeat)
				{
					const float UpshiftProb = Spec.UpshiftFireProb * ComputeHeatProbScale(Constants::UpshiftMinHeat);
					if (NextRand01() < UpshiftProb)
					{
						const float Scale = 0.84f + 0.24f * FMath::Clamp((RpmRatio - 0.60f) / 0.40f, 0.0f, 1.0f);
						bFiredShiftTriggerThisFrame = TriggerInternal(ETriggerKind::UpshiftIgnitionCut, Scale, true);
					}
				}
			}

			// 2. 0-Frame Subset Downshift Auto-Blip Detonation (aligned to TourAudioPowertrain & TourAudioRivals):
			//    Evaluates strict RPM + thermal gate + per-car probability on rising edge Blip > 0.35 (resets below 0.12).
			if (Blip > Constants::AudioSyncBlipEngageThresh && !bBlipEngaged)
			{
				bBlipEngaged = true;
				// Immediately cancel any pending secondary overrun pop from a prior gear so 6->1 cascades never chain.
				PendingSecondaryDelayS = -1.0f;
				PendingSecondaryScale = 0.0f;
				if (RpmRatio >= Constants::DownshiftMinRpmRatio && ExhaustHeat >= Constants::DownshiftMinHeat)
				{
					const float DownshiftProb = Spec.DownshiftFireProb * ComputeHeatProbScale(Constants::DownshiftMinHeat);
					if (NextRand01() < DownshiftProb)
					{
						const bool bRapidCascade = (TimeSinceLastTriggerS < Constants::RapidCascadeWindowS);
						const float Scale = 0.88f + 0.24f * FMath::Clamp(RpmRatio, 0.0f, 1.0f);
						bFiredShiftTriggerThisFrame = TriggerInternal(ETriggerKind::DownshiftAutoBlip, Scale, true);
						// Only schedule a secondary overrun crackle outside rapid < 0.16 s downshift cascades
						// so Monza 6->1 heavy-braking sequences stay crisp with distinct dark gaps.
						if (bFiredShiftTriggerThisFrame && !bRapidCascade && Telemetry.bAllowOverrunPops
							&& NextRand01() < Spec.SecondaryOverrunChance)
						{
							PendingSecondaryDelayS = 0.105f + 0.055f * NextRand01();
							PendingSecondaryScale = 0.62f + 0.22f * NextRand01();
						}
					}
				}
			}
			else if (Blip < Constants::AudioSyncBlipReleaseThresh)
			{
				bBlipEngaged = false;
			}
		}

		// Optional crisp secondary overrun crackle scheduled shortly after a standalone high-RPM downshift blip.
		if (!bFiredShiftTriggerThisFrame && PendingSecondaryDelayS >= 0.0f)
		{
			PendingSecondaryDelayS -= Dt;
			if (PendingSecondaryDelayS <= 0.0f)
			{
				PendingSecondaryDelayS = -1.0f;
				if (!bFlashActive && TimeSinceLastExtinguishS >= Constants::RapidCascadeDarkGapS
					&& Telemetry.bAllowOverrunPops && Thr < Constants::AudioSyncOverrunThrMax
					&& RpmRatio >= Constants::OverrunMinRpmRatio && ExhaustHeat >= Constants::DownshiftMinHeat)
				{
					TriggerInternal(ETriggerKind::LiftOffOverrunPop, PendingSecondaryScale, true);
				}
			}
		}

		// 3. Hard ECU Rev-Limiter Ignition-Cut Pop (aligned with audio LimiterPopRate & sustained >0.4 s cooldown relaxation):
		if (Telemetry.bPhysicsGearbox && Telemetry.bPhysicsLimiter)
		{
			LimiterHoldS = FMath::Min(LimiterHoldS + Dt, 10.0f);
			if (LimiterCooldownS <= 0.0f && RetriggerCooldownS <= 0.0f)
			{
				const float SustainedT = FMath::Clamp(
					(LimiterHoldS - Constants::LimiterSustainedDelayS) / Constants::LimiterSustainedRampS, 0.0f, 1.0f);
				const float RelaxedCooldown = FMath::Max(Spec.LimiterPopCooldownS, 0.045f)
					* FMath::Lerp(1.0f, Constants::LimiterSustainedCooldownScale, SustainedT);
				if (ExhaustHeat >= Constants::DownshiftMinHeat && NextRand01() < Spec.LimiterPopRate)
				{
					TriggerInternal(ETriggerKind::LimiterCutPop, 0.82f, true);
				}
				LimiterCooldownS = RelaxedCooldown;
			}
		}
		else
		{
			LimiterHoldS = FMath::Max(0.0f, LimiterHoldS - Dt * 3.0f);
		}

		// 4. High-RPM Lift-Off & Coasting Overrun Pops (strict thermal/RPM AND gates + per-car visual probability):
		if (Telemetry.bAllowOverrunPops && Telemetry.bPhysicsGearbox && Telemetry.Gear > 0)
		{
			if (PrevThrottle > Constants::AudioSyncLiftPrevThrThresh && Thr < Constants::AudioSyncLiftCurThrThresh)
			{
				LiftDecay = 1.0f;
				if (RpmRatio >= Constants::LiftOffMinRpmRatio
					&& ExhaustHeat >= Constants::LiftOffMinHeat
					&& PopCooldownS <= 0.0f && RetriggerCooldownS <= 0.0f)
				{
					const float LiftOffProb = Spec.LiftOffFireProb * ComputeHeatProbScale(Constants::LiftOffMinHeat);
					if (NextRand01() < LiftOffProb)
					{
						const float Scale = 0.72f + 0.28f * FMath::Clamp((RpmRatio - 0.50f) / 0.50f, 0.0f, 1.0f);
						TriggerInternal(ETriggerKind::LiftOffOverrunPop, Scale, true);
					}
					PopCooldownS = 0.14f;
				}
			}
			else if (!bFlashActive && TimeSinceLastTriggerS >= Constants::RapidCascadeWindowS
				&& OverrunSmooth > 0.26f && Thr < Constants::AudioSyncOverrunThrMax
				&& Cut < Constants::AudioSyncOverrunCutMax
				&& RpmRatio >= Constants::OverrunMinRpmRatio
				&& ExhaustHeat >= Constants::OverrunMinHeat
				&& PopCooldownS <= 0.0f && RetriggerCooldownS <= 0.0f && Dt > 0.0f)
			{
				const float OverrunHeatScale = ComputeHeatProbScale(Constants::OverrunMinHeat);
				const float Prob = (0.55f + 1.85f * OverrunSmooth + 1.40f * LiftDecay)
					* Spec.OverrunPopProbScale * OverrunHeatScale * Dt;
				if (NextRand01() < Prob)
				{
					const float Scale = 0.60f + 0.30f * OverrunSmooth;
					TriggerInternal(ETriggerKind::LiftOffOverrunPop, Scale, true);
					PopCooldownS = 0.13f + 0.15f * NextRand01();
				}
			}
		}

		PrevThrottle = Thr;
		return EvaluateCurrent();
	}
}

// ============================================================================
// UTourExhaustBackfireComponent (Zero-Alloc Pooled VFX + Bounce Point Light)
// ============================================================================

UTourExhaustBackfireComponent::UTourExhaustBackfireComponent()
{
	PrimaryComponentTick.bCanEverTick = false;
	SetMobility(EComponentMobility::Movable);
}

void UTourExhaustBackfireComponent::InitializeForVehicle(ETourVehicleId VehicleId, uint32 DeterministicSeed)
{
	Controller.Configure(VehicleId, DeterministicSeed);
	LastEval = Controller.EvaluateCurrent();
	bCurrentlyVisible = false;
	bLightCurrentlyVisible = false;

	const TourExhaustBackfire::FTourExhaustBackfireSpec& Spec = Controller.GetSpec();

	// STRICT EV INVARIANT: Xiaomi SU7 Ultra spawns ZERO VFX meshes, ZERO MIDs, and ZERO point lights.
	if (!Spec.bHasCombustionExhaust || Spec.TipCount <= 0)
	{
		bInitialized = true;
		return;
	}

	AActor* Owner = GetOwner();
	if (!Owner)
	{
		bInitialized = true;
		return;
	}

	if (!FlameMesh)
	{
		FlameMesh = NewObject<UTourVfxQuadMeshComponent>(Owner, TEXT("ExhaustBackfireMesh"));
		FlameMesh->SetupAttachment(this);
		FlameMesh->SetMobility(EComponentMobility::Movable);
		FlameMesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		FlameMesh->SetGenerateOverlapEvents(false);
		FlameMesh->SetCastShadow(false);
		FlameMesh->bCastDynamicShadow = false;
		FlameMesh->bCastStaticShadow = false;
		FlameMesh->bAffectDistanceFieldLighting = false;
		FlameMesh->bAffectDynamicIndirectLighting = false;
		FlameMesh->bVisibleInRayTracing = false;
		FlameMesh->bVisibleInRealTimeSkyCaptures = false;
		FlameMesh->SetReceivesDecals(false);
		FlameMesh->SetRenderCustomDepth(false);
		FlameMesh->SetCanEverAffectNavigation(false);
		// Render additive backfire plasma cleanly on top of translucent tire wet spray (sort priority 1).
		FlameMesh->TranslucencySortPriority = 2;
		FlameMesh->SetVisibility(false, false);
		FlameMesh->RegisterComponent();
	}

	BuildPooledFlameMesh(Spec);

	if (UMaterialInterface* BaseMat = LoadObject<UMaterialInterface>(nullptr, TourExhaustBackfire::Constants::BackfireMaterialPath))
	{
		FlameMID = UMaterialInstanceDynamic::Create(BaseMat, this);
		if (FlameMID)
		{
			FlameMID->SetVectorParameterValue(TEXT("CoreColor"), TourExhaustBackfire::Constants::CoreBlackbodyColor);
			FlameMID->SetVectorParameterValue(TEXT("MidColor"),  TourExhaustBackfire::Constants::MidBlackbodyColor);
			FlameMID->SetVectorParameterValue(TEXT("TailColor"), TourExhaustBackfire::Constants::TailBlackbodyColor);
			FlameMID->SetScalarParameterValue(TEXT("CoreRadiance"), 0.0f);
			FlameMID->SetScalarParameterValue(TEXT("TailRadiance"), 0.0f);
			FlameMID->SetScalarParameterValue(TEXT("ActiveLengthNorm"), 1.0f);
			FlameMID->SetScalarParameterValue(TEXT("HeatPhase"), 0.0f);
			FlameMID->SetScalarParameterValue(TEXT("SeedPhase"), 0.0f);
			FlameMesh->SetMaterial(0, FlameMID);
		}
	}

	if (!BounceLight)
	{
		BounceLight = NewObject<UPointLightComponent>(Owner, TEXT("ExhaustBounceLight"));
		BounceLight->SetupAttachment(this);
		BounceLight->SetMobility(EComponentMobility::Movable);
		BounceLight->SetRelativeLocation(Spec.BounceLightOffsetCm);
		BounceLight->SetIntensityUnits(ELightUnits::Candelas);
		BounceLight->bUseInverseSquaredFalloff = true;
		BounceLight->SetAttenuationRadius(TourExhaustBackfire::Constants::BounceLightAttenuationCm);
		BounceLight->SetSourceRadius(TourExhaustBackfire::Constants::BounceLightSourceRadiusCm);
		BounceLight->SetCastShadows(false);
		BounceLight->SetCastVolumetricShadow(false);
		BounceLight->SetAffectGlobalIllumination(false);
		BounceLight->SetAffectReflection(true);
		BounceLight->SetIntensity(0.0f);
		BounceLight->SetLightColor(TourExhaustBackfire::Constants::BounceTailColor, true);
		BounceLight->SetVisibility(false, false);
		BounceLight->RegisterComponent();
	}

	LastAppliedLightSideSign = 1.0f;
	const TCHAR* CmdLine = FCommandLine::Get();
	bHeatHazeDisabledByStability = (CmdLine != nullptr)
		&& (FParse::Param(CmdLine, TEXT("TourStability")) || FParse::Param(CmdLine, TEXT("TourSequence"))
			|| FParse::Param(CmdLine, TEXT("TourRenderStability")));
	if (!bHeatHazeDisabledByStability)
	{
		if (!HeatHazeMesh)
		{
			HeatHazeMesh = NewObject<UTourVfxQuadMeshComponent>(Owner, TEXT("ExhaustHeatHazeMesh"));
			HeatHazeMesh->SetupAttachment(this);
			HeatHazeMesh->SetMobility(EComponentMobility::Movable);
			HeatHazeMesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
			HeatHazeMesh->SetGenerateOverlapEvents(false);
			HeatHazeMesh->SetCastShadow(false);
			HeatHazeMesh->bCastDynamicShadow = false;
			HeatHazeMesh->bCastStaticShadow = false;
			HeatHazeMesh->bAffectDistanceFieldLighting = false;
			HeatHazeMesh->bAffectDynamicIndirectLighting = false;
			HeatHazeMesh->bVisibleInRayTracing = false;
			HeatHazeMesh->bVisibleInRealTimeSkyCaptures = false;
			HeatHazeMesh->bRenderInDepthPass = false;
			HeatHazeMesh->SetReceivesDecals(false);
			HeatHazeMesh->SetCullDistance(TourExhaustBackfire::Constants::HeatHazeCullDistCm);
			HeatHazeMesh->TranslucencySortPriority = 1;
			HeatHazeMesh->SetVisibility(false, false);
			HeatHazeMesh->RegisterComponent();
		}
		BuildPooledHeatHazeMesh(Spec);
		if (UMaterialInterface* HazeMat = LoadObject<UMaterialInterface>(nullptr, TourExhaustBackfire::Constants::HeatHazeMaterialPath))
		{
			HeatHazeMID = UMaterialInstanceDynamic::Create(HazeMat, this);
			if (HeatHazeMID)
			{
				HeatHazeMID->SetScalarParameterValue(TEXT("HazeStrength"), 0.0f);
				HeatHazeMID->SetScalarParameterValue(TEXT("HazePhase"), 0.0f);
				HeatHazeMesh->SetMaterial(0, HeatHazeMID);
			}
		}
	}
	bHeatHazeVisible = false;
	HeatHazePhase = 0.0f;
	AppliedHeatHazeStrength = -1.0f;
	bInitialized = true;
	SetIdleHidden();
}

void UTourExhaustBackfireComponent::BuildPooledHeatHazeMesh(const TourExhaustBackfire::FTourExhaustBackfireSpec& Spec)
{
	if (!HeatHazeMesh || !Spec.bHasCombustionExhaust || Spec.TipCount <= 0)
	{
		return;
	}
	// Tiny world-space crossed refraction cards (2 quads per tip = 2..4 quads total, 1 DC).
	const int32 TipCount = FMath::Clamp(Spec.TipCount, 0, TourExhaustBackfire::Constants::MaxPipeTips);
	TArray<FVector> Verts;
	TArray<int32> Indices;
	TArray<FVector> Normals;
	TArray<FVector2D> UV0;
	TArray<FVector2D> EmptyUV1;
	TArray<FLinearColor> Colors;
	Verts.Reserve(TipCount * 2 * 4);
	Indices.Reserve(TipCount * 2 * 6);
	Normals.Reserve(TipCount * 2 * 4);
	UV0.Reserve(TipCount * 2 * 4);
	Colors.Reserve(TipCount * 2 * 4);

	for (int32 T = 0; T < TipCount; ++T)
	{
		const TourExhaustBackfire::FTourExhaustPipeTip& Tip = Spec.Tips[T];
		FVector Axis = Tip.ExitDirection.GetSafeNormal(1e-4, FVector(-1., 0., 0.));
		// P0-3: Sweep side-exit exhaust heat-haze plumes (BMW M4 GT3 behind FR wheel arch, AMG sill)
		// tightly rearward along the rocker sill airflow so refraction quads never project across the
		// front-right tire silhouette from rear chase cameras.
		const bool bSideExit = (FMath::Abs(Axis.Y) > 0.55);
		if (bSideExit)
		{
			Axis = FVector(-0.90, FMath::Sign(Axis.Y) * 0.42, 0.06).GetSafeNormal();
		}
		const FVector RefUp = (FMath::Abs(Axis.Z) < 0.90) ? FVector::UpVector : FVector::RightVector;
		const FVector BasisU = FVector::CrossProduct(RefUp, Axis).GetSafeNormal();
		const FVector BasisV = FVector::CrossProduct(Axis, BasisU).GetSafeNormal();

		const FVector Root = Tip.LocalOffsetCm + Axis * 2.5 + FVector(0.0, 0.0, 2.0);
		const double HazeLen = bSideExit ? 26.0 : 46.0;
		const double HazeHalfW = bSideExit ? 7.0 : FMath::Max(12.0, double(Tip.BoreRadiusCm) * 3.1);
		const FLinearColor HazeColor(0.0f, Tip.PhaseSeed, 0.0f, 1.0f);

		for (int32 Q = 0; Q < 2; ++Q)
		{
			const double Ang = (Q == 0) ? 0.0 : (UE_DOUBLE_PI * 0.5);
			const FVector WDir = BasisU * FMath::Cos(Ang) + BasisV * FMath::Sin(Ang);
			const FVector QNorm = FVector::CrossProduct(Axis, WDir).GetSafeNormal();
			const int32 Base = Verts.Num();
			Verts.Add(Root - WDir * HazeHalfW);
			Verts.Add(Root + WDir * HazeHalfW);
			Verts.Add(Root + Axis * HazeLen + WDir * (HazeHalfW * 1.45) + FVector(0.0, 0.0, 9.0));
			Verts.Add(Root + Axis * HazeLen - WDir * (HazeHalfW * 1.45) + FVector(0.0, 0.0, 9.0));
			Normals.Append({ QNorm, QNorm, QNorm, QNorm });
			UV0.Append({ FVector2D(0.0, 0.0), FVector2D(0.0, 1.0), FVector2D(1.0, 1.0), FVector2D(1.0, 0.0) });
			Colors.Append({ HazeColor, HazeColor, HazeColor, HazeColor });
			Indices.Append({ Base + 0, Base + 1, Base + 2, Base + 0, Base + 2, Base + 3 });
		}
	}

	HeatHazeMesh->ClearAllMeshSections();
	HeatHazeMesh->CreateMeshSection_LinearColor(0, Verts, Indices, Normals, UV0, EmptyUV1, Colors, false);
	HeatHazeMesh->SetMeshSectionVisible(0, true);
}

void UTourExhaustBackfireComponent::UpdateHeatHaze(
	const TourExhaustBackfire::FTourExhaustBackfireTelemetry& Telemetry,
	float DeltaSeconds,
	float DistanceToCameraCm)
{
	const TourExhaustBackfire::FTourExhaustBackfireSpec& Spec = Controller.GetSpec();
	if (!HeatHazeMesh || !Spec.bHasCombustionExhaust || bHeatHazeDisabledByStability)
	{
		return;
	}
	const bool bCvarOn = (TourExhaustBackfire::CVarTourExhaustBackfire.GetValueOnAnyThread() != 0);
	const bool bWithinRange = (DistanceToCameraCm <= TourExhaustBackfire::Constants::HeatHazeCullDistCm);
	const float Redline = FMath::Max(Telemetry.RedlineRpm, 1000.0f);
	const float RpmRatio = FMath::Clamp(Telemetry.Rpm / Redline, 0.0f, 1.15f);
	const float TargetStrength = (bCvarOn && bWithinRange)
		? TourExhaustBackfire::ComputeHeatHazeStrength(
			RpmRatio, Telemetry.VehicleSpeedMps, Controller.GetExhaustHeat(),
			Spec.bHasCombustionExhaust, bHeatHazeDisabledByStability)
		: 0.0f;

	const bool bWantVis = (TargetStrength > 0.02f);
	if (bHeatHazeVisible != bWantVis)
	{
		HeatHazeMesh->SetVisibility(bWantVis, false);
		bHeatHazeVisible = bWantVis;
	}
	if (!bWantVis)
	{
		if (HeatHazeMID && AppliedHeatHazeStrength > 0.0f)
		{
			HeatHazeMID->SetScalarParameterValue(TEXT("HazeStrength"), 0.0f);
			AppliedHeatHazeStrength = 0.0f;
		}
		return;
	}

	const float SafeDt = FMath::IsFinite(DeltaSeconds) ? FMath::Clamp(DeltaSeconds, 0.0f, 0.1f) : 0.0f;
	HeatHazePhase = FMath::Fmod(HeatHazePhase + SafeDt * (0.95f + 0.85f * RpmRatio), 1000.0f);
	if (HeatHazeMID)
	{
		if (!FMath::IsNearlyEqual(AppliedHeatHazeStrength, TargetStrength, TourExhaustBackfire::Constants::HeatHazeDirtyEps))
		{
			HeatHazeMID->SetScalarParameterValue(TEXT("HazeStrength"), TargetStrength);
			AppliedHeatHazeStrength = TargetStrength;
		}
		HeatHazeMID->SetScalarParameterValue(TEXT("HazePhase"), HeatHazePhase);
	}
}

void UTourExhaustBackfireComponent::BuildPooledFlameMesh(const TourExhaustBackfire::FTourExhaustBackfireSpec& Spec)
{
	if (!FlameMesh || !Spec.bHasCombustionExhaust || Spec.TipCount <= 0)
	{
		return;
	}

	// Pre-allocate once at spawn: 4 crossed axial fins (4 axial segments each) + 1 recessed throat shock disc per tip.
	constexpr int32 NumFins = 4;
	constexpr int32 AxialSegs = 4;
	const int32 TipCount = FMath::Clamp(Spec.TipCount, 0, TourExhaustBackfire::Constants::MaxPipeTips);

	TArray<FVector> Verts;
	TArray<int32> Indices;
	TArray<FVector> Normals;
	TArray<FVector2D> UV0;
	TArray<FLinearColor> Colors;
	const TArray<FVector2D> EmptyUV1;

	const int32 VertsPerTip = NumFins * (AxialSegs + 1) * 2 + 4;
	const int32 TrisPerTip  = NumFins * AxialSegs * 2 + 2;
	Verts.Reserve(TipCount * VertsPerTip);
	Normals.Reserve(TipCount * VertsPerTip);
	UV0.Reserve(TipCount * VertsPerTip);
	Colors.Reserve(TipCount * VertsPerTip);
	Indices.Reserve(TipCount * TrisPerTip * 3);

	for (int32 TIdx = 0; TIdx < TipCount; ++TIdx)
	{
		const TourExhaustBackfire::FTourExhaustPipeTip& Tip = Spec.Tips[TIdx];
		const FVector Axis = Tip.ExitDirection.GetSafeNormal(1.e-4, FVector(-1.0, 0.0, 0.0));
		const FVector RefUp = (FMath::Abs(Axis.Z) < 0.92) ? FVector::UpVector : FVector::ForwardVector;
		const FVector BasisU = (RefUp ^ Axis).GetSafeNormal();
		const FVector BasisV = (Axis ^ BasisU).GetSafeNormal();

		// Anchor root 1.6 cm inside the pipe bore so there is zero floating gap at any view angle.
		const FVector Root = Tip.LocalOffsetCm - Axis * 1.6;
		const double TotalLen = double(Tip.MaxJetLengthCm) + 1.6;
		const double HalfW = double(Tip.MaxJetRadiusCm);

		// Layer 1: 3 crossed axial plasma fins at 0, 60, 120 deg around the pipe exit axis.
		const FLinearColor FinColor(0.0f, Tip.PhaseSeed, 0.0f, 1.0f);
		for (int32 FIdx = 0; FIdx < NumFins; ++FIdx)
		{
			const double Angle = (double(FIdx) * UE_DOUBLE_PI) / double(NumFins);
			const FVector WidthDir = BasisU * FMath::Cos(Angle) + BasisV * FMath::Sin(Angle);
			const FVector FinNormal = (Axis ^ WidthDir).GetSafeNormal();

			const int32 BaseV = Verts.Num();
			for (int32 S = 0; S <= AxialSegs; ++S)
			{
				const double U = double(S) / double(AxialSegs);
				const FVector Center = Root + Axis * (U * TotalLen);
				Verts.Add(Center - WidthDir * HalfW);
				Verts.Add(Center + WidthDir * HalfW);
				Normals.Add(FinNormal);
				Normals.Add(FinNormal);
				UV0.Add(FVector2D(U, 0.0));
				UV0.Add(FVector2D(U, 1.0));
				Colors.Add(FinColor);
				Colors.Add(FinColor);

				if (S < AxialSegs)
				{
					const int32 R0 = BaseV + S * 2;
					const int32 R1 = R0 + 2;
					Indices.Append({ R0, R1, R0 + 1, R0 + 1, R1, R1 + 1 });
				}
			}
		}

		// Layer 2: Recessed pipe-throat shock core disc (VC.r = 1.0) perpendicular to pipe axis.
		const FLinearColor ThroatColor(1.0f, Tip.PhaseSeed, 0.0f, 1.0f);
		const FVector DiscCenter = Tip.LocalOffsetCm + Axis * 0.9;
		const double DiscHalf = double(Tip.BoreRadiusCm) * 1.32;
		const int32 BaseD = Verts.Num();
		Verts.Add(DiscCenter - BasisU * DiscHalf - BasisV * DiscHalf);
		Verts.Add(DiscCenter + BasisU * DiscHalf - BasisV * DiscHalf);
		Verts.Add(DiscCenter + BasisU * DiscHalf + BasisV * DiscHalf);
		Verts.Add(DiscCenter - BasisU * DiscHalf + BasisV * DiscHalf);
		Normals.Append({ Axis, Axis, Axis, Axis });
		UV0.Append({ FVector2D(0.0, 0.0), FVector2D(1.0, 0.0), FVector2D(1.0, 1.0), FVector2D(0.0, 1.0) });
		Colors.Append({ ThroatColor, ThroatColor, ThroatColor, ThroatColor });
		Indices.Append({ BaseD + 0, BaseD + 1, BaseD + 2, BaseD + 0, BaseD + 2, BaseD + 3 });
	}

	FlameMesh->ClearAllMeshSections();
	FlameMesh->CreateMeshSection_LinearColor(0, Verts, Indices, Normals, UV0, EmptyUV1, Colors, false);
	FlameMesh->SetMeshSectionVisible(0, true);
}

void UTourExhaustBackfireComponent::SetIdleHidden()
{
	if (FlameMesh && bCurrentlyVisible)
	{
		FlameMesh->SetVisibility(false, false);
	}
	bCurrentlyVisible = false;

	if (BounceLight && bLightCurrentlyVisible)
	{
		BounceLight->SetIntensity(0.0f);
		BounceLight->SetVisibility(false, false);
	}
	bLightCurrentlyVisible = false;
}

void UTourExhaustBackfireComponent::ApplyEvalToComponents(
	const TourExhaustBackfire::FTourExhaustBackfireEval& Eval,
	float DistanceToCameraCm,
	const FVector* CameraLocalPosCm)
{
	LastEval = Eval;
	const TourExhaustBackfire::FTourExhaustBackfireSpec& Spec = Controller.GetSpec();
	if (!Spec.bHasCombustionExhaust || !FlameMesh)
	{
		return;
	}

	const bool bCvarOn = (TourExhaustBackfire::CVarTourExhaustBackfire.GetValueOnAnyThread() != 0);
	const bool bWithinMeshRange = (DistanceToCameraCm <= TourExhaustBackfire::Constants::FlameMeshCullDistCm);
	if (!bCvarOn || !Eval.bActive || !bWithinMeshRange)
	{
		SetIdleHidden();
		return;
	}

	if (!bCurrentlyVisible)
	{
		FlameMesh->SetVisibility(true, false);
		bCurrentlyVisible = true;
	}

	if (FlameMID)
	{
		FlameMID->SetScalarParameterValue(TEXT("CoreRadiance"),     Eval.CoreRadiance);
		FlameMID->SetScalarParameterValue(TEXT("TailRadiance"),     Eval.TailRadiance);
		FlameMID->SetScalarParameterValue(TEXT("ActiveLengthNorm"), Eval.ActiveLengthNorm);
		FlameMID->SetScalarParameterValue(TEXT("HeatPhase"),        Eval.HeatPhase);
		FlameMID->SetScalarParameterValue(TEXT("SeedPhase"),        Eval.SeedPhase);
	}

	if (BounceLight)
	{
		const TourAtmosphere::FTourResolvedAtmosphere ActiveAtmos = FTourLookDev::GetActiveAtmosphere();
		const float AtmosBounceScale = TourExhaustBackfire::ResolveBounceLightAtmosphereScale(ActiveAtmos);
		float TargetDiffuseScale = 1.0f;
		float TargetSpecularScale = 1.0f;
		float TargetSourceRadiusCm = TourExhaustBackfire::Constants::BounceLightSourceRadiusCm;
		TourExhaustBackfire::ResolveBounceLightWetResponse(
			ActiveAtmos, TargetDiffuseScale, TargetSpecularScale, TargetSourceRadiusCm);
		if (!FMath::IsNearlyEqual(BounceLight->SourceRadius, TargetSourceRadiusCm, 0.25f))
		{
			BounceLight->SetSourceRadius(TargetSourceRadiusCm);
		}
		if (!FMath::IsNearlyEqual(BounceLight->DiffuseScale, TargetDiffuseScale, 0.01f))
		{
			BounceLight->DiffuseScale = TargetDiffuseScale;
		}
		if (!FMath::IsNearlyEqual(BounceLight->SpecularScale, TargetSpecularScale, 0.01f))
		{
			BounceLight->SpecularScale = TargetSpecularScale;
		}

		const float AppliedBounceCd = Eval.BounceLightCandelas * AtmosBounceScale;
		const bool bWantLight = (AppliedBounceCd > 0.01f)
			&& (DistanceToCameraCm <= TourExhaustBackfire::Constants::BounceLightCullDistCm);
		if (bWantLight)
		{
			if (Spec.bLightMirrorCameraSide && CameraLocalPosCm)
			{
				const float DesiredSign = (CameraLocalPosCm->Y < 0.0) ? -1.0f : 1.0f;
				if (DesiredSign != LastAppliedLightSideSign)
				{
					LastAppliedLightSideSign = DesiredSign;
					BounceLight->SetRelativeLocation(FVector(
						Spec.BounceLightOffsetCm.X,
						FMath::Abs(Spec.BounceLightOffsetCm.Y) * double(DesiredSign),
						Spec.BounceLightOffsetCm.Z));
				}
			}
			if (!bLightCurrentlyVisible)
			{
				BounceLight->SetVisibility(true, false);
				bLightCurrentlyVisible = true;
			}
			BounceLight->SetIntensity(AppliedBounceCd);
			BounceLight->SetLightColor(Eval.BounceColor, true);
		}
		else if (bLightCurrentlyVisible)
		{
			BounceLight->SetIntensity(0.0f);
			BounceLight->SetVisibility(false, false);
			bLightCurrentlyVisible = false;
		}
	}
}

void UTourExhaustBackfireComponent::UpdateTelemetry(
	const TourExhaustBackfire::FTourExhaustBackfireTelemetry& Telemetry,
	float DeltaSeconds,
	float DistanceToCameraCm,
	const FVector* CameraLocalPosCm)
{
	if (!bInitialized || !Controller.GetSpec().bHasCombustionExhaust)
	{
		return;
	}
	const TourExhaustBackfire::FTourExhaustBackfireEval Eval = Controller.Step(Telemetry, DeltaSeconds);
	ApplyEvalToComponents(Eval, DistanceToCameraCm, CameraLocalPosCm);
	UpdateHeatHaze(Telemetry, DeltaSeconds, DistanceToCameraCm);
}

bool UTourExhaustBackfireComponent::TriggerBackfire(TourExhaustBackfire::ETriggerKind Kind, float IntensityScale)
{
	if (!bInitialized || !Controller.GetSpec().bHasCombustionExhaust)
	{
		return false;
	}
	const bool bTriggered = Controller.Trigger(Kind, IntensityScale);
	if (bTriggered)
	{
		ApplyEvalToComponents(Controller.EvaluateCurrent(), 0.0f, nullptr);
	}
	return bTriggered;
}

void UTourExhaustBackfireComponent::AdvanceFrozenEvaluation(
	float AgeSeconds,
	TourExhaustBackfire::ETriggerKind Kind,
	float IntensityScale,
	const FVector* CameraLocalPosCm)
{
	if (!bInitialized || !Controller.GetSpec().bHasCombustionExhaust)
	{
		return;
	}
	const TourExhaustBackfire::FTourExhaustBackfireSpec& Spec = Controller.GetSpec();
	float DurS = Spec.DownshiftDurationS;
	if (Kind == TourExhaustBackfire::ETriggerKind::UpshiftIgnitionCut) DurS = Spec.UpshiftDurationS;
	else if (Kind == TourExhaustBackfire::ETriggerKind::LiftOffOverrunPop) DurS = Spec.OverrunDurationS;
	else if (Kind == TourExhaustBackfire::ETriggerKind::LimiterCutPop) DurS = Spec.LimiterDurationS;

	const TourExhaustBackfire::FTourExhaustBackfireEval Eval = TourExhaustBackfire::FTourExhaustBackfireController::EvaluateAtAge(
		Spec, Kind, AgeSeconds, DurS, IntensityScale, 0.37f, Controller.GetTriggerCount() + 1u);
	ApplyEvalToComponents(Eval, 0.0f, CameraLocalPosCm);
}

void UTourExhaustBackfireComponent::ResetBackfire()
{
	Controller.Reset();
	LastEval = Controller.EvaluateCurrent();
	SetIdleHidden();
	if (HeatHazeMesh && bHeatHazeVisible)
	{
		HeatHazeMesh->SetVisibility(false, false);
		bHeatHazeVisible = false;
	}
	if (HeatHazeMID)
	{
		HeatHazeMID->SetScalarParameterValue(TEXT("HazeStrength"), 0.0f);
		AppliedHeatHazeStrength = 0.0f;
	}
}
