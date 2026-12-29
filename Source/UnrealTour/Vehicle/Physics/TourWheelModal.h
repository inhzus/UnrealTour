#pragma once

#include "CoreMinimal.h"
#include <type_traits>

// Physics 1.5 Option A — Wheel Unsprung Modal High-Pass FFB & Lockup Flatspot 1x
// Phase Harmonic Synthesizer.
//
// Pure SI gameplay physics: zero UObject, zero World, zero heap allocation,
// deterministic at 960 Hz.
//   1. Front-axle unsprung wheel-hop / micro-roughness high-pass FFB (~5 Hz
//      first-order HPF removing steady-state cornering/braking load transfer),
//      soft-clamped <= +/-1.4 N*m, strictly 0.0 N*m on steady flat road.
//   2. Lockup flatspot 1x wheel-rotation phase harmonic feedback (fundamental
//      omega_i / 2*pi), strictly skipped (0 ULP) whenever Flatspot[I] <= 0.05:
//        - FFB rim torque clamped <= +/-2.2 N*m;
//        - Bounded zero-mean vertical load perturbation <= +/-5% Fz;
//        - Per-wheel normalized modal RMS [0..1] for gamepad haptics.
namespace TourWheelModal
{
    namespace Constants
    {
        // [Real/Tuned] First-order high-pass cutoff frequency removing steady-state
        // cornering/braking load transfer while passing 11-14.5 Hz GT3 wheel-hop modes.
        inline constexpr double ModalHighPassCutoffHz = 5.0;             // Hz
        inline constexpr double ModalHighPassTauS = 1.0 / (UE_DOUBLE_TWO_PI * ModalHighPassCutoffHz); // s (~0.03183 s)

        // [Tuned] Front-axle unsprung modal FFB conversion gains & soft clamp ceiling.
        inline constexpr double ModalVzGainNmPerMps = 0.85;              // N*m/(m/s), front L/R UnsprungVz diff gain
        inline constexpr double ModalLoadGainNmPerN = 2.5e-4;            // N*m/N (0.25 N*m/kN), front L/R HP load diff gain
        inline constexpr double ModalFfbMaxNm = 1.40;                    // N*m, soft-clamped modal FFB ceiling
        inline constexpr double ModalSpeedOnsetMps = 1.0;                // m/s, standstill mute gate onset
        inline constexpr double ModalSpeedFullMps = 6.0;                 // m/s, full modal FFB speed gate
        inline constexpr double ModalZeroDeadbandNm = 1.0e-5;            // N*m, exact-zero steady flat-road floor

        // [Tuned] Per-wheel modal RMS envelope for gamepad haptics [0..1].
        inline constexpr double ModalRmsTauS = 0.040;                    // s (40 ms), short RMS energy envelope
        inline constexpr double ModalRmsVzRefMps = 0.80;                 // m/s, full-scale single-wheel HP hop velocity
        inline constexpr double ModalRmsLoadRefN = 2500.0;               // N, full-scale single-wheel HP load ripple
        inline constexpr double ModalRmsZeroFloor = 1.0e-5;              // dimensionless, denormal zero cutoff

        // [Real/Tuned] Lockup flatspot 1x wheel-rotation narrow-pulse harmonic parameters.
        // Strictly inactive (0 ULP) for Flatspot <= 0.05.
        inline constexpr double FlatspotActiveThreshold = 0.05;          // dimensionless
        inline constexpr double FlatspotSpeedOnsetMps = 4.0;             // m/s (14.4 km/h)
        inline constexpr double FlatspotSpeedFullMps = 35.0;             // m/s (126 km/h)
        inline constexpr double FlatspotLoadOnsetN = 500.0;              // N
        inline constexpr double FlatspotLoadFullN = 3500.0;              // N
        inline constexpr double FlatspotFfbMaxNm = 2.20;                 // N*m, hard-clamped flatspot FFB ceiling
        inline constexpr double FlatspotSymCoupleGain = 0.55;            // dimensionless, common-mode tie-rod coupling when both fronts flatspotted
        // [Tuned] Bounded zero-mean vertical load perturbation at full flatspot (<= +/-5% Fz).
        inline constexpr double FlatspotMaxLoadPerturbFrac = 0.05;       // dimensionless (5% Fz ceiling)
        // Analytical zero-mean normalization for raised-cosine^3 narrow pulse:
        //   E[((1 + cos(theta)) / 2)^3] = 5/16, peak - mean = 11/16.
        inline constexpr double FlatspotPulseMean = 5.0 / 16.0;          // dimensionless (0.3125)
        inline constexpr double FlatspotPulseInvPeak = 16.0 / 11.0;      // dimensionless (1.454545...)
        inline constexpr double MinStepDtS = 1.0e-6;                     // s, non-positive dt guard
    }

    // Persistent 960 Hz modal filter & output state stored inside TourUltra::FVehicleState.
    struct FState
    {
        double LpFrontVzDiffMps = 0.0;
        double LpFrontLoadDiffN = 0.0;
        double LpWheelVzMps[4] = { 0.0, 0.0, 0.0, 0.0 };
        double LpWheelLoadN[4] = { 0.0, 0.0, 0.0, 0.0 };
        double WheelModalRms[4] = { 0.0, 0.0, 0.0, 0.0 };
        double LastModalFfbNm = 0.0;
        double LastFlatspotFfbNm = 0.0;
        double CachedDtS = 0.0;
        double CachedHpAlpha = 0.0;
        double CachedRmsAlpha = 0.0;
        bool bInitialized = false;

        void Reset() { *this = FState{}; }
    };
    static_assert(std::is_trivially_copyable_v<FState>,
        "TourWheelModal::FState must remain trivially copyable POD.");

    struct FStepInput
    {
        double UnsprungVzMps[4] = { 0.0, 0.0, 0.0, 0.0 };
        double WheelLoadN[4] = { 0.0, 0.0, 0.0, 0.0 };
        double Flatspot[4] = { 0.0, 0.0, 0.0, 0.0 };
        double WheelPhaseRad[4] = { 0.0, 0.0, 0.0, 0.0 };
        double WheelSpeedMps[4] = { 0.0, 0.0, 0.0, 0.0 };
        double VehicleSpeedMps = 0.0;
        bool bWheelSupported[4] = { true, true, true, true };
    };

    struct FStepOutput
    {
        double ModalFfbNm = 0.0;     // N*m, soft-clamped <= +/-1.40 N*m
        double FlatspotFfbNm = 0.0;  // N*m, hard-clamped <= +/-2.20 N*m
        double WheelModalRms[4] = { 0.0, 0.0, 0.0, 0.0 };
    };

    // Wraps a wheel rotation phase angle into [0, 2*pi) with fast single-substep path.
    FORCEINLINE double AdvanceWheelPhaseRad(double PhaseRad, double OmegaRadS, double DtS)
    {
        if (!FMath::IsFinite(PhaseRad)) PhaseRad = 0.0;
        if (!FMath::IsFinite(OmegaRadS) || !FMath::IsFinite(DtS) || DtS <= 0.0)
        {
            return PhaseRad;
        }
        double Next = PhaseRad + OmegaRadS * DtS;
        if (Next >= UE_DOUBLE_TWO_PI) Next -= UE_DOUBLE_TWO_PI;
        else if (Next < 0.0) Next += UE_DOUBLE_TWO_PI;
        if (Next >= UE_DOUBLE_TWO_PI || Next < 0.0)
        {
            Next = FMath::Fmod(Next, UE_DOUBLE_TWO_PI);
            if (Next < 0.0) Next += UE_DOUBLE_TWO_PI;
        }
        return Next;
    }

    // Zero-mean narrow 1x wheel-rotation flatspot pulse in [-5/11, +1.0], peaking at theta = 0.
    UNREALTOUR_API double EvaluateFlatspotPulse(double PhaseRad);

    // Bounded zero-mean vertical load perturbation fraction in [-0.05, +0.05] (<= +/-5% Fz).
    // Returns exact 0.0 whenever Flatspot <= 0.05 (0 ULP skip on normal ABS dry/wet & SU7 EV).
    UNREALTOUR_API double EvaluateFlatspotLoadPerturbationFrac(
        double Flatspot,
        double PhaseRad,
        double WheelSpeedMps);

    // Evaluates front-axle flatspot 1x phase harmonic FFB torque clamped to <= +/-2.20 N*m.
    // Returns exact 0.0 whenever both front Flatspot values <= 0.05.
    UNREALTOUR_API double EvaluateFlatspotFfbNm(
        double FlatspotFL, double FlatspotFR,
        double PhaseFLRad, double PhaseFRRad,
        double SpeedFLMps, double SpeedFRMps,
        double LoadFLN, double LoadFRN);

    // Advances the 960 Hz unsprung modal high-pass FFB filter, per-wheel modal RMS,
    // and front-axle flatspot 1x phase harmonic FFB synthesis.
    UNREALTOUR_API FStepOutput Step(FState& State, const FStepInput& In, double DtS);
}
