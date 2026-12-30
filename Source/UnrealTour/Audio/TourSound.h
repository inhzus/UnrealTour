#pragma once

#include "CoreMinimal.h"
#include "TourAudioTypes.h"
#include "TourAudioBank.h"
#include "TourAudioDsp.h"
#include "TourAudioPartitionedIr.h"
#include "TourAudioBinauralHrtf.h"
#include "TourAudioCombustionWaveguide.h"
#include "TourAudioSpatial.h"
#include "TourAudioBus.h"
#include "TourAudioVoices.h"

namespace TourSound
{
// Sample-driven multi-profile stereo racing voice with lock-free 8-bus submix graph,
// Unified Dual-Anchor 3D spatial rival pool, 12-voice hybrid priority-stealing one-shot pool,
// and 4-channel continuous contact scrape pool. Fixed-size state only: zero runtime heap
// allocation or locking inside Render().
class FVoice
{
public:
    explicit FVoice(float SampleRate);
    void Render(const FFrame& Target, float* Stereo, int32 Frames);

    float GetRpm() const { return State.Rpm; }
    int32 GetGear() const { return State.Gear; }
    float GetShiftCut() const { return Cut; }
    float GetLimiterCut() const { return LimiterCut; }
    float GetTurboBoost() const { return TurboBoost; }
    float GetWallSlapbackGain() const { return PowertrainDsp.WallSlapGain; }
    float GetWallSlapbackDelayMs() const { return (PowertrainDsp.WallSlapDelaySamples / Rate) * 1000.f; }
    float GetTvCutGain() const { return TvCutGain; }
    float GetRainListenerOcclusion() const { return RainDsp.ListenerOcclSmooth; }
    float GetRainEgoOcclusion() const { return RainDsp.EgoOcclSmooth; }
    bool IsDistantThunderActive() const { return RainDsp.Thunder.bActive; }
    uint32 GetLastConsumedThunderEventId() const { return RainDsp.Thunder.LastEventId; }
    float GetRivalDoppler(int32 CarIndex) const;
    uint64 GetEgoDownshiftBlipTriggerCount() const { return EgoDownshiftBlipTriggers; }
    uint64 GetRivalDownshiftBlipTriggerCount() const { return RivalDownshiftBlipTriggers; }
    uint64 GetEgoUpshiftRelightTriggerCount() const { return EgoUpshiftRelightTriggers; }
    uint64 GetEgoBackfireDetonationTriggerCount() const { return EgoBackfireDetonationTriggers; }
    uint64 GetDrivelineLashTriggerCount() const { return DrivelineLashTriggers; }
    uint64 GetMechTransientTriggerCount() const { return MechTransientTriggers; }
    float GetGearboxFinalDrivePitch() const { return PowertrainDsp.LastGbFinalPitch; }
    float GetGearboxInputShaftPitch() const { return PowertrainDsp.LastGbInputPitch; }
    float GetTcCutActiveEnv() const { return PowertrainDsp.TcCutEnv; }
    float GetReboundEnv() const { return PowertrainDsp.ReboundEnv; }
    float GetTorqueBiteEnv() const { return PowertrainDsp.TorqueBiteEnv; }
    float GetSignedDrivelineTorqueSmooth() const { return SignedDrvSmooth; }
    float GetThrottleSnapEnv() const { return PowertrainDsp.ThrottleSnapEnv; }
    float GetExhaustHeatSmooth() const { return PowertrainDsp.ExhaustHeatSmooth; }
    float GetMonocoqueHz() const { return PowertrainDsp.LastMonocoqueHz; }
    float GetArchWaterDrumEnv() const { return FMath::Max(RainDsp.ArchDrumEnvL, RainDsp.ArchDrumEnvR); }
    float GetBridgeExitBurstSec() const { return RainDsp.BridgeExitBurstS; }
    float GetReflectWet() const;
    EVehicleProfile GetProfile() const { return State.Profile; }
    bool HasCompleteSampleBank() const { return Bank->IsComplete(); }
    int32 GetActiveRivalCount() const;
    int32 GetActiveHeroRivalCount() const;
    int32 GetActiveImpactCount() const;
    int32 GetActiveOneShotCount() const { return OneShotPool.GetActiveCount(); }
    int32 GetActiveScrapeCount() const { return ScrapePool.GetActiveCount(); }
    bool IsStartToneActive() const { return StartToneVoice.IsActive(); }
    float GetMudCarveDb() const { return Mixer.GetLastMudCarveDb(); }
    float GetActiveMudCarveCenterHz() const { return Mixer.GetActiveMudCarveCenterHz(); }
    float GetHdrSubDuckDb() const { return Mixer.GetHdrSubDuckDb(); }
    float GetHdrMidDuckDb() const { return Mixer.GetHdrMidDuckDb(); }
    float GetHdrPresDuckDb() const { return Mixer.GetHdrPresDuckDb(); }
    float GetFdnEarlyCutoffHz() const { return Mixer.GetFdnEarlyCutoffHz(); }
    float GetGroundEffectSealEnv() const { return AeroDsp.GroundSealEnv; }
    float GetAeroDamageEnv() const { return AeroDsp.AeroDmgSmooth; }
    float GetSuspDamageEnv() const { return FMath::Max(TiresBrakes.SuspDmgHumGain[0], TiresBrakes.SuspDmgHumGain[1]); }
    uint8 GetLastBackfireTriggerKind() const { return LastConsumedBackfireKind; }
    float GetPackPowerNormGain() const { return PackNormGainSmooth; }
    float GetMasterLimiterGain() const { return Mixer.GetMasterLimiterGain(); }
    uint64 GetPerCylinderCutCount() const { return PowertrainDsp.Waveguide.GetPerCylinderCutCount(); }
    float GetMaxFlatSpotSeverity() const
    {
        return FMath::Max(
            FMath::Max(TiresBrakes.FlatSpotSeverity[0], TiresBrakes.FlatSpotSeverity[1]),
            FMath::Max(TiresBrakes.FlatSpotSeverity[2], TiresBrakes.FlatSpotSeverity[3]));
    }
    float GetBridgePortalSlapEnv() const { return Mixer.GetFdnPortalSlapEnv(); }
    float GetWetDiscFilmMax() const { return FMath::Max(TiresBrakes.WetDiscFilm[0], TiresBrakes.WetDiscFilm[1]); }
    float GetFdnOverheadRumbleEnv() const { return Mixer.GetFdnOverheadRumbleEnv(); }
    float GetFdnGrandstandCrowdEnv() const { return Mixer.GetFdnGrandstandCrowdEnv(); }
    ECircuitAcousticId GetFdnActiveCircuitId() const { return Mixer.GetFdnActiveCircuitId(); }
    int32 GetFdnActiveDelayLen(int32 Ch) const { return Mixer.GetFdnActiveDelayLen(Ch); }
    float GetMonocoqueRoadEnv() const { return TiresBrakes.LastMonocoqueRoadEnv; }
    float GetGearboxBacklashEnv() const { return PowertrainDsp.Waveguide.GbBacklashEnv; }
    float GetDistantPackBedEnv() const { return DistantPackBed.Env; }
    float GetRivalOcclusion(int32 CarIndex) const;
    float GetTurboSurgeEnv() const { return PowertrainDsp.Waveguide.GetTurboSurgeEnv(); }
    float GetWaveCrackleEnv() const { return PowertrainDsp.Waveguide.GetWaveCrackleEnv(); }
    int32 GetActiveHeroWaveguideCount() const { return GetActiveHeroRivalCount(); }
    const FAudioPerspectiveWeights& GetActivePerspectiveWeights() const { return Persp; }
    int32 GetActiveIrTaps() const
    {
        return IsGt3IceProfile(State.Profile)
            ? TourAudio::FPartitionedIrConvolver::TotalTaps
            : PowertrainDsp.FirConvolver.ActiveTaps;
    }
    float GetActiveIrInteriorBlend() const { return PowertrainDsp.PartitionedIrConvolver.ActiveBlend; }
    float GetCircuitAmbienceStemGain() const { return CircuitAmbDsp.LastEffectiveGain; }
    float GetCircuitAmbienceEnclosureLpHz() const { return CircuitAmbDsp.LastEnclosureLpHz; }
    ECircuitAcousticId GetCircuitAmbienceActiveCircuit() const { return CircuitAmbDsp.ActiveCircuit; }
    TourAudio::EHeaderTopology GetActiveHeaderTopology() const { return PowertrainDsp.Waveguide.GetActiveHeaderTopology(); }
    float GetWaveguideRadiationLiftGain() const { return PowertrainDsp.Waveguide.GetLastRadiationLiftGain(); }
    float GetWaveguideRadiationCornerHz() const { return PowertrainDsp.Waveguide.GetLastRadiationCornerHz(); }
    float GetWaveguidePrimaryDelaySamplesA() const { return PowertrainDsp.Waveguide.GetLastPrimaryDelaySamplesA(); }
    float GetWaveguidePrimaryDelaySamplesB() const { return PowertrainDsp.Waveguide.GetLastPrimaryDelaySamplesB(); }
    const FAudioMetersSnapshot& GetBusMetersSnapshot() const { return Meters; }
    static float DetuneForCar(int32 CarIndex);

    // Direct pool accessors for Stage 1+ unit tests & hybrid WAV+procedural verification.
    TourAudio::FHybridOneShotPool& GetOneShotPool() { return OneShotPool; }
    const TourAudio::FHybridOneShotPool& GetOneShotPool() const { return OneShotPool; }
    TourAudio::FAudioMixerGraph& GetMixerGraph() { return Mixer; }
    const TourAudio::FAudioMixerGraph& GetMixerGraph() const { return Mixer; }

private:
    static constexpr int32 MaxRivalOneShots = 3;

    struct FRivalOneShot
    {
        const FSample* Sample = nullptr;
        double Cursor = 0.0;
        float Pitch = 1.0f;
        float Gain = 0.0f;
        float Time = 0.0f;
        float LastOut = 0.0f;
        bool bActive = false;
    };

    struct FRivalVoice
    {
        int32 CarIndex = -1;
        EVehicleProfile Profile = EVehicleProfile::GT3_V10;
        bool bActive = false;
        bool bReleasing = false;
        bool bHeroTier = true;
        float SlotEnv = 0.f;
        float Detune = 1.f;
        float TimbreTilt = 0.f;

        // Smoothed kinematic & powertrain state.
        float Rpm = 950.f, SpeedKph = 0.f, Throttle = 0.f;
        float PrevThrottle = 0.f, Lift = 0.f, PopCooldown = 0.f;
        float LoadSmooth = 0.f, Overrun = 0.f;
        float TurboBoost = 0.f, PrevTurboBoost = 0.f, TurboFlutterCooldown = 0.f;
        float MotorRpm = 0.f, MotorLoad = 0.f, RegenLoad = 0.f;
        float TireScrub = 0.f, Kerb = 0.f;
        float WetSpray = 0.f, PuddleDepthMm = 0.f;
        float PuddleBurstEnv = 0.f, PuddleDebounceS = 0.f, PrevPuddleDepthMm = 0.f;
        bool bInPuddle = false;
        float DistanceM = 100.f, Pan = 0.f, FrontDot = 0.f, ElevationDot = 0.f, ExhaustDot = 0.f;
        float Occlusion = 0.f;
        float BrakeSqueal = 0.f, Lockup = 0.f, OffTrackSpray = 0.f;
        float WallDistM = 100.f, WallPan = 0.f;
        float Doppler = 1.f;
        float UnderpassBoost = 0.f;
        float Cut = 0.f, Blip = 0.f;
        int32 Gear = 0;
        bool bCutEngaged = false;
        bool bBlipEngaged = false;
        bool bJustSnapped = false;
        float StealFadeOut = 0.f;
        float StealFadeTime = 0.f;

        // Audio 2.1 Pillar C: Procedural Hero rival straight-cut tooth-mesh resonator (replaces shrill WAV loop).
        float GbPhase0 = 0.f;
        float GbPhase1 = 0.f;
        FBand GbMeshBp;
        double EvLowPos = 0.0, EvHighPos = 0.0, EvRegenPos = 0.0;
        double SquealPos = 0.0, KerbPos = 0.0;
        FRivalOneShot OneShots[MaxRivalOneShots] = {};

        // Wave 3: Hero rival directional front-intake vs rear-exhaust formant filters (2 mono biquads + nose LP).
        TourAudio::FMonoBiquad ExhaustFormant0;
        TourAudio::FMonoBiquad ExhaustFormant1;
        TourAudio::FMonoBiquad NoseLp;
        EVehicleProfile LastFilterProfile = EVehicleProfile::Count;
        float LastRearFactor = -1.f;
        float LastNoseFactor = -1.f;

        // Audio 1.2 Pillar 4 + Audio 1.3 Pillar 2 + Item 555 Clean Fusion: Per-cylinder waveguide + ADAA1/Lite rival voice.
        TourAudio::FCombustionWaveguideVoice Waveguide;
        double Gt3CrankPhase720 = 0.0;
        uint32 LastShiftEventCounter = 0u;
        uint32 LastBackfireEventId = 0u;
        uint8 PrevShiftPhase = 0u;
        float MechClickTimerS = 0.f;
        float MechClickSignedGain = 0.f;
        float MechClickLp = 0.f;
        float CloseOverrunCrackleEnv = 0.f;
        FBand CloseCrackleBp;
        EVehicleProfile LastCloseCrackleProfile = EVehicleProfile::Count;

        // Tier-2 Mid-Field directional 1-pole nose-on LPF + Audio 1.3 single fingerprint formant.
        float MidFieldNoseLp = 0.f;
        TourAudio::FMonoBiquad MidFieldFormant;
        EVehicleProfile LastMidFieldProfile = EVehicleProfile::Count;

        // Spatial filters: 1-pole (2-pole when high-speed AA active) air-absorption LPF + unified micro-ITD delay line.
        float AirLp = 0.f;
        float AirLp2 = 0.f;
        float EvSpreadPhase = 0.f;
        float PrevGainL = 0.f, PrevGainR = 0.f, PrevRefGain = 0.f;
        TourAudio::FMicroItdDelay Itd;

        // Audio 2.0 Wave 2.0-A Pillar III: < 6.0 m Door-to-Door near-field low-end pressure (60-180 Hz).
        TourAudio::FMonoBiquad NearLowShelf;
        float LastNearLowBoostDb = 0.f;

        // Audio 4.0 Wave 4.0B: Ear-independent 4-stage minimum-phase compact binaural HRTF
        // + frequency-dependent Woodworth-Kuhn ITD (Hero slots 0-3, Headphones mode only; 100% bypassed in Speakers mode).
        TourAudio::FCompactBinauralHrtf BinauralHrtf;

        // Audio 3.0 Wave 3.0B Pillar 5: Close Hero rival brake squeal, lockup howl & off-track gravel/grass spray (< 45 m).
        FBand RivBrakeSqBp;
        FBand RivLockBp;
        FBand RivOffTrackBp;
        bool bRivSurfFiltersInit = false;

        // Wave 2E: Hero-only lightweight 2-pole rival wake spray & puddle burst filter (isolated RNG).
        FBand SprayBp;
        float SprayHpLp = 0.f;
        float LastSprayHz = 0.f;
        TourAudio::FRng SprayRng;

        // Audio 1.1: Hero-only multi-car Aero Bypass Whoosh (close high-speed rival pass-by air displacement).
        FBand WhooshBp;
        float WhooshEnv = 0.f;
        float WhooshBowLp = 0.f;
        float LastWhooshHz = 0.f;
        float PrevFrontDot = 0.f;

        // Cached frame snapshot used while releasing after leaving the top-N pool.
        FRivalFrame LastTarget;

        void Reset();
        void BindNewCar(const FRivalFrame& Target, bool bInHeroTier);
        void SnapForTvCut(const FRivalFrame& Target);
        void TriggerOneShot(const FSample& Sample, float Pitch, float Gain);
    };

    void ResetVoiceState(const FFrame& Target);
    void SelectGear(const FFrame& Target);
    void TriggerEgoOneShot(ESampleGroup Group, float Pitch, float Gain, float Priority, bool bPreFilterEgoExhaust = false);
    void TriggerMechTransient(uint8 Kind, float Gain);
    void IngestBackfireEvent(const FFrame& Target);
    void IngestImpactEvents(const FFrame& Target);
    void IngestPropImpactEvents(const FFrame& Target);
    void IngestStartToneEvent(const FFrame& Target);

    struct FBrakeSubBlockTargets
    {
        float SpeedKph = 0.f;
        float SpeedMps = 0.f;
        float SpeedNorm = 0.f;
        float SubDt = 0.f;
        float RateScale = 1.f;
        float HoodPersp = 0.f;
        bool bGT3 = true;
        uint8 BrakeDiscMaterial = 0u;
        float BrakeTempNum[2] = {0.f, 0.f};
        float BrakeTempDen[2] = {0.f, 0.f};
        float WhirWheelRevHzNum[2] = {0.f, 0.f};
        float WhirWheelRevHzDen[2] = {0.f, 0.f};
        bool bAbsSideActive[2] = {false, false};
        float AbsSideDuty[2] = {0.f, 0.f};
        bool bAbsValveEdge[2] = {false, false};
        float SideWetness[2] = {0.f, 0.f};
    };

    // Modular 32-sample sub-block DSP processors (implemented in TourAudio*.cpp).
    void RenderEgoPowertrainSubBlock(int32 Count);
    void RenderGt3PowertrainSubBlock(int32 Count);
    void RenderEvPowertrainSubBlock(int32 Count);
    void RenderTiresAndBrakesSubBlock(int32 Count);
    void RenderBrakesSubBlock(int32 Count, const FBrakeSubBlockTargets& Targets);
    void RenderTiresAndBrakesLegacySubBlock(int32 Count);
    void RenderAeroWindSubBlock(int32 Count);
    void RenderRainAmbienceSubBlock(int32 Count, float TvCutStartGain, float TvCutEndGain, bool bApplyTvCut);
    void RenderCircuitAmbienceStemSubBlock(int32 Count, float TvCutStartGain, float TvCutEndGain, bool bApplyTvCut);
    void UpdateRivalSlots(const FFrame& Target);
    void RenderRivalSubBlock(int32 Count);
    void RenderDistantPackBedSubBlock(int32 Count);
    void RenderSingleSubBlock(const FFrame& Target, int32 SubCount, float* OutStereo, bool bResetFadeOnly);

    // Stage 2 per-side stereo tire, surface & multi-layer GT3/SU7 brake DSP state (zero heap allocation).
    struct FTiresBrakesDsp
    {
        // Staggered independent L/R sample cursors so symmetric corners maintain stereo width.
        double TireRollPosL = 0.0, TireRollPosR = 15319.0;
        double TireScrubPosL = 0.0, TireScrubPosR = 19733.0;
        double TireSquealPosL = 0.0, TireSquealPosR = 23171.0;
        double BurnoutScrubPosL = 7129.0, BurnoutScrubPosR = 27407.0;
        double KerbPosL = 0.0, KerbPosR = 11321.0;
        double GrassPosL = 0.0, GrassPosR = 17449.0;
        double GravelPosL = 0.0, GravelPosR = 21883.0;
        double BrakeBitePosL = 0.0, BrakeBitePosR = 14923.0;

        // Smoothed per-side gains (eliminates zipper noise & clicks on sudden lockup/kerb/ABS).
        float RollGainL = 0.f, RollGainR = 0.f;
        float ScrubGainL = 0.f, ScrubGainR = 0.f;
        float SquealGainL = 0.f, SquealGainR = 0.f;
        float BurnoutGainL = 0.f, BurnoutGainR = 0.f;
        float LockupGainL = 0.f, LockupGainR = 0.f;
        float LockShudderGainL = 0.f, LockShudderGainR = 0.f;
        float KerbGainL = 0.f, KerbGainR = 0.f;
        float GrassGainL = 0.f, GrassGainR = 0.f;
        float GravelGainL = 0.f, GravelGainR = 0.f;
        float WetSprayGainL = 0.f, WetSprayGainR = 0.f;
        float BrakeBiteGainL = 0.f, BrakeBiteGainR = 0.f;
        float BrakeGroanGainL = 0.f, BrakeGroanGainR = 0.f;
        float BrakeSquealGainL = 0.f, BrakeSquealGainR = 0.f;
        float BrakeWhirGainL = 0.f, BrakeWhirGainR = 0.f;

        // Tone-shaping & organic filtered-noise / modal resonators (zero raw pure-sine LFOs).
        float ScrubLpL = 0.f, ScrubLpR = 0.f;

        // Audio 1.0 Dual-Axle (0=Front FL/FR, 1=Rear RL/RR) Physical Tire-at-the-Limit DSP state (0 heap alloc):
        // Separate per-axle playback cursors, envelopes, Layer 1 carcass resonators, Layer 2 dual-modal chatter +
        // stochastic grain envelope + ABS/kerb micro-chirp, Layer 3 thermal shear shaping, and decoupled fixed-Hz
        // kerb chassis thud resonators (86 Hz front / 68 Hz rear).
        double AxleScrubPos[2][2] = {{0.0, 19733.0}, {9421.0, 29153.0}};
        double AxleSquealPos[2][2] = {{0.0, 23171.0}, {11657.0, 34819.0}};
        float AxleCarcassGain[2][2] = {};
        float AxleChatterGain[2][2] = {};
        float AxleShearGain[2][2] = {};
        float AxleKerbGain[2][2] = {};
        float AxleMicroChirpEnv[2][2] = {};
        float PrevWheelKerb[NumWheels] = {0.f, 0.f, 0.f, 0.f};

        // Audio 3.0 Wave 3.0A Pillar 1: 4-wide SIMD tire carcass, dual-modal chatter & kerb resonators (FL/FR/RL/RR).
        TourAudio::FBand4Simd AxleCarcassBp4;
        float LastCarcassHz[2][2] = {};
        TourAudio::FBand4Simd AxleChatterBp0_4;
        TourAudio::FBand4Simd AxleChatterBp1_4;
        float LastChatterHz[2][2] = {};
        float LastChatterQ[2][2] = {};
        float AxleGrainLp[2][2] = {};
        float AxleScrubLp[2][2] = {};
        float AxleShearLp[2][2] = {};
        float AxleShearHpLp[2][2] = {};

        // Decoupled speed-independent kerb chassis thud & sidewall resonators (4-wide SIMD FL/FR/RL/RR).
        TourAudio::FBand4Simd AxleKerbChassisBp4;
        float AxleKerbRibEnv[2][2] = {};
        // Audio 2.1 Pillar D: Distance-locked per-wheel kerb rib-strike phase & sidewall impact resonators.
        float WheelKerbPhase[NumWheels] = {};
        float WheelKerbImpactEnv[NumWheels] = {};
        TourAudio::FBand4Simd KerbSidewallBp4;

        // Audio 3.0 Wave 3.0A Pillar 3: Unified 4-corner SIMD carbon-tub monocoque road tactility (45-220 Hz)
        // + painted white-line strip buzz + crest unload rebound.
        TourAudio::FBand4Simd MonocoqueRoadBp0_4;
        TourAudio::FBand4Simd MonocoqueRoadBp1_4;
        TourAudio::FBand4Simd PaintedLineBp4;
        float MonocoqueRoadEnv[NumWheels] = {};
        float PrevWheelLoadRatio[NumWheels] = {1.f, 1.f, 1.f, 1.f};
        float CrestReboundEnv[NumWheels] = {};
        float PaintedLineEnv[NumWheels] = {};
        float LastMonocoqueRoadEnv = 0.f;

        // Audio 2.1 Pillar D: Post-lockup persistent wheel-synchronous flat-spot carcass thump (0 CPU when undamaged).
        float FlatSpotSeverity[NumWheels] = {};
        float FlatSpotPhase[NumWheels] = {};
        float FlatSpotPulseEnv[2] = {};
        FBand FlatSpotBp[2];

        // Wet WHB drainage groove resonance (260-620 Hz) & aquaplane hollow water-film wash.
        float WetGrooveGainL = 0.f, WetGrooveGainR = 0.f;
        float AquaplaneWashGainL = 0.f, AquaplaneWashGainR = 0.f;
        FBand WetGrooveBpL, WetGrooveBpR;
        float LastWetGrooveHzL = 0.f, LastWetGrooveHzR = 0.f;
        FBand AquaplaneWashBpL, AquaplaneWashBpR;

        // Off-line rubber marbles pickup (TireDebris) wheel-arch ticks (1.2-3.4 kHz soft rubber + 380 Hz arch thump).
        float MarblesGainL = 0.f, MarblesGainR = 0.f;
        float MarbleEnvL = 0.f, MarbleEnvR = 0.f;
        float MarblePhaseL = 0.f, MarblePhaseR = 0.f;
        float MarbleFreqL = 1900.f, MarbleFreqR = 2250.f;
        float MarbleDecayL = 0.994f, MarbleDecayR = 0.994f;
        float MarbleThumpPhaseL = 0.f, MarbleThumpPhaseR = 0.f;

        // Perspective conduction filters (Hood/Cockpit <=380 Hz structural boost + 3.8 kHz airborne HF softening).
        float TireHoodLowLpL = 0.f, TireHoodLowLpR = 0.f;
        float TireHoodAirLpL = 0.f, TireHoodAirLpR = 0.f;

        // Wave 1B Texture 1: Longitudinal burnout shear bed + body roar + chirp formant (zero sine LFOs).
        float BurnoutBedLpL = 0.f, BurnoutBedLpR = 0.f;
        float BurnoutFlutterLpL = 0.f, BurnoutFlutterLpR = 0.f;
        FBand BurnoutBodyBpL, BurnoutBodyBpR;
        FBand BurnoutChirpBpL, BurnoutChirpBpR;
        float LastBurnoutBodyHzL = 0.f, LastBurnoutBodyHzR = 0.f;
        float LastBurnoutChirpHzL = 0.f, LastBurnoutChirpHzR = 0.f;
        // Wave 1B Texture 3: Braking lockup dual-formant howl + 160-320 Hz flat-spot scrub shudder.
        FBand LockBp1L, LockBp1R;
        FBand LockBp2L, LockBp2R;
        FBand LockShudderBpL, LockShudderBpR;
        float LastLockHzL = 0.f, LastLockHzR = 0.f;
        float LastLockShudderHzL = 0.f, LastLockShudderHzR = 0.f;
        float LockFlutterLpL = 0.f, LockFlutterLpR = 0.f;
        float WetHpLpL = 0.f, WetHpLpR = 0.f;
        float WetBandLpL = 0.f, WetBandLpR = 0.f;
        // Wave 2E: Dual-band pink dry-line wet hiss (550-1800 Hz body + 2.0-6.5 kHz spray + 4.2 kHz Hood LPF)
        // and pool-free persistent L/R puddle splash/whoosh states (zero FHybridOneShotPool contention).
        float WetPink0L = 0.f, WetPink1L = 0.f, WetPink2L = 0.f;
        float WetPink0R = 0.f, WetPink1R = 0.f, WetPink2R = 0.f;
        float WetBodyHpLpL = 0.f, WetBodyHpLpR = 0.f;
        float WetBodyLpL = 0.f, WetBodyLpR = 0.f;
        float WetHoodLpL = 0.f, WetHoodLpR = 0.f;
        float PuddleSplashEnvL = 0.f, PuddleSplashEnvR = 0.f;
        float PuddleSplashAttackL = 0.f, PuddleSplashAttackR = 0.f;
        float PuddleWhooshL = 0.f, PuddleWhooshR = 0.f;
        float PuddleDebounceL = 0.f, PuddleDebounceR = 0.f;
        float PrevPuddleDepthL = 0.f, PrevPuddleDepthR = 0.f;
        bool bInPuddleL = false, bInPuddleR = false;
        FBand PuddleWhooshBpL, PuddleWhooshBpR;
        FBand PuddleSplashBpL, PuddleSplashBpR;
        // Audio 2.1 Pillar D: Front-to-rear axle puddle stagger (0=Front crisp splash, 1=Rear underfloor slap).
        float AxlePuddleSplashEnv[2][2] = {};
        float AxlePuddleSplashAtk[2][2] = {};
        float AxlePuddleDebounce[2][2] = {};
        float AxlePrevPuddleDepth[2][2] = {};
        bool bAxleInPuddle[2][2] = {};
        FBand RearPuddleFloorBp[2];

        // Audio 2.1 Pillar D: Wet brake disc water-film clearing wipe (0 CPU on dry tracks).
        float WetDiscFilm[2] = {};
        float WetFilmHpLp[2] = {};
        float WetFilmLp[2] = {};

        // Audio 4.0 Wave 4.0A: Circuit-keyed tarmac aggregate spectral tilt state (bypassed on Generic).
        float RollTiltLpL = 0.f, RollTiltLpR = 0.f;

        // Audio 4.0 Wave 4.0A: 3-slot/side stochastic gravel wheelwell pebble-ping polyphony (1.8-5.6 kHz).
        struct FGravelPingSlot
        {
            float Env = 0.f;
            float ClickEnv = 0.f;
            float Phase = 0.f;
            float Freq = 2800.f;
            float Decay = 0.992f;
        };
        static constexpr int32 MaxGravelPingsPerSide = 3;
        FGravelPingSlot GravelPingsL[MaxGravelPingsPerSide] = {};
        FGravelPingSlot GravelPingsR[MaxGravelPingsPerSide] = {};
        int32 NextGravelPingL = 0;
        int32 NextGravelPingR = 0;

        // GT3 racing brake squeal (2.8-7.5 kHz organic resonant friction noise + micro-wander).
        FBand BrkSqBp0L, BrkSqBp1L;
        FBand BrkSqBp0R, BrkSqBp1R;
        float LastBrkSqHzL = 0.f, LastBrkSqHzR = 0.f;
        float BrkSqWanderL = 0.f, BrkSqWanderR = 0.f;
        float BrkSqAsperityLpL = 0.f, BrkSqAsperityLpR = 0.f;

        // Speed-locked slotted-disc resonant friction whir (300-900 Hz) & caliper groan low-pass.
        FBand DiscWhirBpL, DiscWhirBpR;
        float LastWhirHzL = 0.f, LastWhirHzR = 0.f;
        float DiscWhirPhaseL = 0.f, DiscWhirPhaseR = 0.19f;
        float DiscWhirJitterLpL = 0.f, DiscWhirJitterLpR = 0.f;
        float DiscGroanLpL = 0.f, DiscGroanLpR = 0.f;

        // Audio 1.2 Pillar 2: Cast-iron vs carbon-ceramic 75-220 Hz low-speed stick-slip brake groan.
        float BrakeLowGroanEnvL = 0.f, BrakeLowGroanEnvR = 0.f;
        FBand BrakeLowGroanBp0L, BrakeLowGroanBp1L;
        FBand BrakeLowGroanBp0R, BrakeLowGroanBp1R;
        float LastLowGroanHzL = 0.f, LastLowGroanHzR = 0.f;
        float BrakeGroanStickLpL = 0.f, BrakeGroanStickLpR = 0.f;

        // Audio 1.2 Pillar 2: Cellasto bump-stop/packer 42-95 Hz carbon-monocoque thud & high-speed damper valve hiss.
        float PrevBumpStopN[NumWheels] = {0.f, 0.f, 0.f, 0.f};
        float PackerThudEnv[2] = {0.f, 0.f};       // [0]=Front 58-95 Hz, [1]=Rear 42-74 Hz
        float PackerThudSustain[2] = {0.f, 0.f};
        float PackerPan[2] = {0.f, 0.f};
        FBand PackerBodyBp[2];
        FBand PackerHarmBp[2];
        float DamperHissEnvL = 0.f, DamperHissEnvR = 0.f;
        FBand DamperValveBpL, DamperValveBpR;

        // Subtle, high-passed, organically jittered ABS hydraulic valve micro-tick (NO bass drum!).
        float AbsCyclePhaseL = 0.f, AbsCyclePhaseR = 0.37f;
        float AbsPeriodScaleL = 1.f, AbsPeriodScaleR = 1.f;
        float AbsTickEnvL = 0.f, AbsTickEnvR = 0.f;
        float AbsModEnvL = 0.f, AbsModEnvR = 0.f;
        float AbsDwellTimerL = 0.f, AbsDwellTimerR = 0.f;
        FBand AbsTickBpL, AbsTickBpR;
        FBand AbsLinkBpL, AbsLinkBpR;
        float AbsHpLpL = 0.f, AbsHpLpR = 0.f;
        bool bFiltersInit = false;
        uint8 PrevValveState[NumWheels] = {0, 0, 0, 0};

        // Audio 2.0 Wave 2.0-A: Physics 1.6 damaged-corner suspension bearing hum & kerb/packer loose rattle.
        float SuspDmgHumGain[2] = {0.f, 0.f};
        float LastSuspDmgHumHz[2] = {0.f, 0.f};
        FBand SuspDmgHumBp[2];
        float SuspRattleEnv[2] = {0.f, 0.f};
        FBand SuspRattleLowBp[2];
        FBand SuspRattleHighBp[2];

        void Reset()
        {
            *this = FTiresBrakesDsp{};
        }
    };

    TSharedRef<const FSampleBank, ESPMode::ThreadSafe> Bank;
    FFrame State;
    FAudioPerspectiveWeights Persp;
    float Rate = 48000.f;
    float Dt = 1.f / 48000.f;
    TourAudio::FRng Rng;

    // 8-Bus Lock-Free Submix Graph (consolidates AmbienceReverbBus + limiters + mud-carve EQ + meters).
    TourAudio::FAudioMixerGraph Mixer;
    TourAudio::FHybridOneShotPool OneShotPool;
    TourAudio::FContinuousScrapePool ScrapePool;
    TourAudio::FStartToneVoice StartToneVoice;

    // Round-robin variation cursors for sample groups.
    uint32 GroupCursors[NumSampleGroups] = {};

    // Loop playback cursors (double precision for drift-free long sessions).
    double EvLowPos = 0.0;
    double EvHighPos = 0.0;
    double EvRegenPos = 0.0;
    double EvTorquePos = 0.0;

    double TireRollPos = 0.0;
    double TireScrubPos = 0.0;
    double TireSquealPos = 0.0;
    double KerbPos = 0.0;
    double GrassPos = 0.0;
    double GravelPos = 0.0;
    double WindPos = 0.0;
    double BrakePos = 0.0;
    FTiresBrakesDsp TiresBrakes;

    // Drive envelopes and event detectors.
    float ShiftTime = 0.f, Cut = 0.f, Blip = 0.f, Lift = 0.f;
    float Overrun = 0.f, LoadSmooth = 0.f, FastThrottle = 0.f;
    float SignedDrvSmooth = 0.f, ClutchSmooth = 1.f, RpmRateSmooth = 0.f;
    float SubFrameElapsedS = 0.f;
    float TurboBoost = 0.f, PrevTurboBoost = 0.f, BoostDumpIntegral = 0.f, TurboFlutterCooldown = 0.f;
    float RawTach = 950.f, RawThrottle = 0.f;
    float RawCut = 0.f, RawBlip = 0.f;
    float LimiterPhase = 0.f, LimiterCut = 0.f, LimiterHoldSec = 0.f;
    float PopCooldown = 0.f;
    float LashDebounceS = 0.f;
    int8 DrivelineTorqueSign = 0;
    uint8 PrevShiftPhase = 0u;
    uint32 LastShiftEventCounter = 0u;
    uint32 LastConsumedBackfireEventId = 0u;
    uint8 LastConsumedBackfireKind = 0u;
    bool bHasWave0Telemetry = false;
    float GustLp1 = 0.f, GustLp2 = 0.f;
    float WindAirLpL = 0.f, WindAirLpR = 0.f;
    float PackNormGainSmooth = 1.f;

    // Audio 1.2 Pillar 3: 4-Layer Dynamic Aero Acoustics DSP state (0 heap alloc, zero-cost idle bypass).
    struct FAeroDsp
    {
        float DraftSmooth = 0.f;
        float PrevDraftSmooth = 0.f;
        float PullOutEnv = 0.f;
        float YawSmooth = 0.f;
        float BuffetLp1L = 0.f, BuffetLp2L = 0.f;
        float BuffetLp1R = 0.f, BuffetLp2R = 0.f;
        FBand DirtyVortexBpL, DirtyVortexBpR;
        float VortexLp1L = 0.f, VortexLp2L = 0.f;
        float VortexLp1R = 0.f, VortexLp2R = 0.f;
        FBand YawShearBpL, YawShearBpR;
        float LastYawShearHz = 0.f;
        float CabinWindLpL = 0.f, CabinWindLpR = 0.f;
        FBand CabinBoomBpL, CabinBoomBpR;
        float ChaseOpenHpLpL = 0.f, ChaseOpenHpLpR = 0.f;
        float GridAirLpL = 0.f, GridAirLpR = 0.f;
        // Audio 2.0 Wave 2.0-A: Physics 1.6 aero damage whistle/flutter, standstill strong wind & AeroRideHeightFrontM floor seal.
        float AeroDmgSmooth = 0.f;
        float LastAeroDmgWhistleHz = 0.f;
        FBand AeroDmgWhistleBpL, AeroDmgWhistleBpR;
        FBand CarbonFlutterBpL, CarbonFlutterBpR;
        float CarbonFlutterModLpL = 0.f, CarbonFlutterModLpR = 0.f;
        float GroundSealEnv = 0.f;
        FBand GroundSealLowBpL, GroundSealLowBpR;
        FBand GroundSealMidBpL, GroundSealMidBpR;
        float StandstillWindEnv = 0.f;
        FBand StandstillWingBpL, StandstillWingBpR;
        FBand StandstillSeamBpL, StandstillSeamBpR;
        bool bFiltersInit = false;

        void Reset()
        {
            *this = FAeroDsp{};
        }
    };
    FAeroDsp AeroDsp;
    bool bLimiterCutting = false;
    bool bCutEngaged = false;
    bool bBlipEngaged = false;
    float ActiveUnderpassReleaseSec = UnderpassReverbEnvelopeSec;

    // Frame-rate-independent TV hard-cut state machine (12 ms fade-out -> zero-crossing snap -> 12 ms fade-in).
    enum class ETvCutPhase : uint8
    {
        Idle = 0,
        FadingOut = 1,
        FadingIn = 2
    };
    uint32 LastTvCameraCutId = 0;
    ETvCutPhase TvCutPhase = ETvCutPhase::Idle;
    float TvCutTimerS = 0.f;
    float TvCutGain = 1.f;
    uint64 EgoDownshiftBlipTriggers = 0;
    uint64 RivalDownshiftBlipTriggers = 0;
    uint64 EgoUpshiftRelightTriggers = 0;
    uint64 EgoBackfireDetonationTriggers = 0;
    uint64 DrivelineLashTriggers = 0;
    uint64 MechTransientTriggers = 0;

    // Wave 1 powertrain DSP state: 4-band stationary physical formant bank, engine-placement
    // perspective matrix, combustion micro-roughness, part-throttle throat filter, turbo air rush, and EV housing formants.
    struct FPowertrainDsp
    {
        TourAudio::FStereoBiquad Formants[TourAudio::FEngineAudioProfile::NumFormants];
        TourAudio::FStereoBiquad ExhaustLp;
        TourAudio::FStereoBiquad ThroatLp;
        TourAudio::FStereoBiquad CabinLp;
        TourAudio::FStereoBiquad CabinRes;
        TourAudio::FStereoBiquad IntakeBp;
        TourAudio::FStereoBiquad TurboAirBp;
        // Audio 2.1 Pillars A & B: 3-point radiation Look-Back / fender HF split + turbo air 5.4 kHz post-LPF.
        float LookBackLpL = 0.f, LookBackLpR = 0.f;
        float FenderHpLpL = 0.f, FenderHpLpR = 0.f;
        float TurboAirPostLpL = 0.f, TurboAirPostLpR = 0.f;

        TourAudio::FStereoBiquad EvFormants[TourAudio::FEngineAudioProfile::NumFormants];
        TourAudio::FStereoBiquad EvHousingLp;
        TourAudio::FStereoBiquad EvCabinRes;

        EVehicleProfile LastProfile = EVehicleProfile::Count;
        float LastExhaustLpHz = -1.f;
        float LastThroatHz = -1.f;
        float LastCabinResDb = -100.f;
        float LastEvCabinResDb = -100.f;

        // Combustion cycle micro-roughness & turbo air rush dedicated RNG (decoupled from event Rng).
        TourAudio::FRng RoughRng;
        float RoughLp1 = 0.f;
        float RoughLp2 = 0.f;
        float ImepLp = 0.f;

        // Item 555 Clean Fusion: Per-cylinder crank-angle combustion + dual-bank waveguide + 2x-OS 3-band saturation.
        TourAudio::FCombustionWaveguideVoice Waveguide;
        // Audio 4.0 Wave 4.0C: Ego-only 4-wide SIMD primary-runner waveguide bank (keeps all 7 Rival voices compact in L1D!).
        TourAudio::FWaveguidePrimary4Simd EgoPrimarySimd;

        // Wave 1 GT3 Redesign: Single-source 64-bit crank-angle integrator (1.0 == 720-deg 4-stroke cycle),
        // 3-zone overrun hollow cavity & burble, dual-shaft gearbox coast-flank state, post-shift bite/rebound,
        // Bosch MS6.4 discrete TC stutter, and pitchless Channel M mechanical transient slots (0 heap alloc).
        double CrankPhase720 = 0.0;
        TourAudio::FStereoBiquad OverrunHollowBp;
        float OverrunBurbleLp = 0.f;
        float OverrunBurbleEnv = 0.f;
        float GbCoastPrevL = 0.f;
        float GbCoastPrevR = 0.f;
        float LastGbFinalPitch = 0.f;
        float LastGbInputPitch = 0.f;
        float TorqueBiteEnv = 0.f;
        float ReboundEnv = 0.f;
        float ReboundPhase = 0.f;
        float TcStutterPhase = 0.f;
        float TcCutEnv = 0.f;
        float TcPulseHoldS = 0.f;
        float TcPopEnv = 0.f;
        bool bTcCutting = false;

        struct FMechSlot
        {
            bool bActive = false;
            uint8 Kind = 0u; // 0=PneumaticActuator (4-8ms), 1=DogRingLock (8-14ms), 2=DrivelineLash (10-16ms)
            float Time = 0.f;
            float Duration = 0.010f;
            float Gain = 0.f;
            float LowDecay = 180.f;
            float HighDecay = 320.f;
            float LowWeight = 0.5f;
            float HighWeight = 0.5f;
            FBand LowBp;
            FBand HighBp;
        };
        static constexpr int32 MaxMechSlots = 3;
        FMechSlot MechSlots[MaxMechSlots] = {};
        int32 NextMechSlot = 0;

        // SU7 Ultra EV load-coupled stator growl & torque-stepped 800V SiC carrier phase + spread-spectrum diffusion.
        float EvStatorPhase = 0.f;
        float EvCarrierPhase = 0.f;
        float EvSicSweepPhase = 0.f;
        float EvSicWanderLp = 0.f;
        float EvMotorDriftLp = 0.f;
        bool bEvFiltersInit = false;

        // Legacy 128/256-tap short FIR (preserved exclusively for untouched Xiaomi SU7 Ultra EV path).
        TourAudio::FShortFirConvolver64 FirConvolver;
        EVehicleProfile LastFirProfile = EVehicleProfile::Count;
        float LastFirHood = -1.f;
        // Audio 4.0 Wave 4.0B: Lock-free zero-alloc 2048-tap (42.67 ms) hybrid uniformly partitioned
        // real-IR convolver for all 5 GT3 ICE profiles (Exterior canister/diffuser <-> Interior carbon cabin).
        TourAudio::FPartitionedIrConvolver PartitionedIrConvolver;
        TourAudio::FWallSlapbackDelay WallSlapback;
        float WallSlapGain = 0.f;
        float WallSlapGainL = 0.f;
        float WallSlapGainR = 0.f;
        float WallSlapDelaySamples = 288.f;

        // Audio 1.2 Pillar 2: Torque-proportional driveline lash peak tracker, multi-plate sintered
        // carbon clutch chatter (280-680 Hz), and Hood 45-115 Hz carbon monocoque structural resonance.
        float PrevSignedDrvPeak = 0.f;
        float ClutchChatterEnv = 0.f;
        float ClutchGrainLp = 0.f;
        FBand ClutchChatterBp0;
        FBand ClutchChatterBp1;
        FBand MonocoqueSubBpL;
        FBand MonocoqueSubBpR;
        float MonocoqueExciteEnv = 0.f;
        bool bDrivelineFiltersInit = false;

        // Audio 1.3 Pillar 1: Physics 1.4 elastic driveline twist velocity, throttle-snap induction burst,
        // ExhaustHeat thermal overrun crackle, and chassis-stiffness-coupled monocoque modal frequency.
        float TwistVelSmooth = 0.f;
        float PrevFastThrottle = 0.f;
        float ThrottleSnapEnv = 0.f;
        float ThrottleSnapCooldown = 0.f;
        TourAudio::FStereoBiquad ThrottleSnapBp;
        float ExhaustHeatSmooth = -1.f;
        float ThermalCrackleEnv = 0.f;
        float ThermalCrackleSubEnv = 0.f;
        float ThermalCrackleSubPhase = 0.f;
        FBand ThermalCrackleBpL;
        FBand ThermalCrackleBpR;
        float LastMonocoqueHz = 72.f;

        void Reset()
        {
            *this = FPowertrainDsp{};
        }
    };

    FPowertrainDsp PowertrainDsp;

    // Wave 2E: 100% procedural, zero-heap-allocation rain bed & Hood/Cockpit cabin raindrop modal DSP
    // with dedicated isolated RNG so dry audio stays bit-identical (< 1e-6 diff, 0.000 ms overhead).
    struct FRainAmbienceDsp
    {
        struct FRainDropSlot
        {
            float OscX = 0.f;
            float OscY = 0.f;
            float CosW = 1.f;
            float SinW = 0.f;
            float ClickEnv = 0.f;
            float BodyX = 0.f;
            float BodyY = 0.f;
            float BodyCosW = 1.f;
            float BodySinW = 0.f;
            bool bActive = false;
        };
        static constexpr int32 DropsPerSide = 4;
        static constexpr uint32 DefaultSeed = 0x5a71c3e9u;

        TourAudio::FRng Rng = { DefaultSeed };
        float RainSmooth = 0.f;
        float ListenerOcclSmooth = 0.f;
        float EgoOcclSmooth = 0.f;
        float WindSmooth = 0.f;
        float DraftSpraySmooth = 0.f;
        float WindGustAlphaSmooth = 0.f;
        float PrevEgoOcclForBurst = 0.f;
        float BridgeExitBurstS = 0.f;

        // Decorrelated L/R 3-state Kellet pink noise state.
        float Pink0L = 0.f, Pink1L = 0.f, Pink2L = 0.f;
        float Pink0R = 0.f, Pink1R = 0.f, Pink2R = 0.f;

        // Rain bed tone shaping, occlusion/cabin 2-pole LPF, >6.5 kHz fatigue shelf & wind sway.
        float BedHpLpL = 0.f, BedHpLpR = 0.f;
        float MistHpLpL = 0.f, MistHpLpR = 0.f;
        float BedLp1L = 0.f, BedLp1R = 0.f;
        float BedLp2L = 0.f, BedLp2R = 0.f;
        float FatigueLpL = 0.f, FatigueLpR = 0.f;
        float WindGustLp1 = 0.f, WindGustLp2 = 0.f;
        float APillarHpLpL = 0.f, APillarHpLpR = 0.f;
        float APillarLpL = 0.f, APillarLpR = 0.f;
        float PortalBleedLpL = 0.f, PortalBleedLpR = 0.f;

        // Audio 1.3 Pillar 3: Hood/Cockpit wheel-arch (280-950 Hz) & carbon-floor (160-320 Hz) water drum.
        float ArchDrumEnvL = 0.f, ArchDrumEnvR = 0.f;
        float ArchDrumGrainLpL = 0.f, ArchDrumGrainLpR = 0.f;
        FBand ArchDrumBpL, ArchDrumBpR;
        FBand FloorDrumBpL, FloorDrumBpR;
        bool bArchFiltersInit = false;

        // Hood/Cockpit roof & glass raindrop modal oscillators (zero active in Chase/TV).
        FRainDropSlot DropsL[DropsPerSide] = {};
        FRainDropSlot DropsR[DropsPerSide] = {};
        int32 NextDropSlotL = 0;
        int32 NextDropSlotR = 0;

        // Item 458 M8 + Audio 1.3 Pillar 3: Procedural distant rolling thunder + initial cloud crackle routed to AmbienceReverbBus.
        struct FThunderRollState
        {
            uint32 LastEventId = 0u;
            bool bActive = false;
            float ElapsedS = 0.f;
            float DurationS = 4.2f;
            float Intensity = 0.f;
            float GainL = 0.707f;
            float GainR = 0.707f;
            float SubLp1L = 0.f, SubLp2L = 0.f;
            float SubLp1R = 0.f, SubLp2R = 0.f;
            float MidLpL = 0.f, MidLpR = 0.f;
            float RumbleMod1 = 0.f, RumbleMod2 = 0.f;
            FBand CrackBpL, CrackBpR;
            bool bCrackInit = false;
        };
        FThunderRollState Thunder;

        bool HasActiveDrops() const
        {
            for (int32 K = 0; K < DropsPerSide; ++K)
            {
                if (DropsL[K].bActive || DropsR[K].bActive) return true;
            }
            return false;
        }

        bool HasActiveThunder() const { return Thunder.bActive; }

        void Reset(float InitListenerOccl = 0.f, float InitEgoOccl = 0.f)
        {
            *this = FRainAmbienceDsp{};
            Rng.Reset(DefaultSeed);
            ListenerOcclSmooth = FMath::Clamp(InitListenerOccl, 0.f, 1.f);
            EgoOcclSmooth = FMath::Clamp(InitEgoOccl, 0.f, 1.f);
        }

        void SnapForTvCut(const FFrame& Target)
        {
            ListenerOcclSmooth = FMath::Clamp(
                FMath::IsFinite(Target.ListenerRainOcclusion) ? Target.ListenerRainOcclusion : 0.f, 0.f, 1.f);
            EgoOcclSmooth = FMath::Clamp(
                FMath::IsFinite(Target.EgoRainOcclusion) ? Target.EgoRainOcclusion : 0.f, 0.f, 1.f);
            BedLp1L = BedLp1R = BedLp2L = BedLp2R = 0.f;
            FatigueLpL = FatigueLpR = 0.f;
            for (int32 K = 0; K < DropsPerSide; ++K)
            {
                DropsL[K] = {};
                DropsR[K] = {};
            }
        }
    };

    FRainAmbienceDsp RainDsp;

    // Audio 4.0 Wave 4.0C: Compact 4-circuit seamless stereo venue ambience stem DSP state (0 heap alloc, POD).
    struct FCircuitAmbienceDsp
    {
        double StemPos = 0.0;
        ECircuitAcousticId ActiveCircuit = ECircuitAcousticId::Generic;
        float GainSmooth = 0.f;
        float EncLpL = 0.f;
        float EncLpR = 0.f;
        float LastEffectiveGain = 0.f;
        float LastEnclosureLpHz = 9200.f;

        void Reset()
        {
            *this = FCircuitAmbienceDsp{};
        }
    };
    FCircuitAmbienceDsp CircuitAmbDsp;

    // Multi-car 3D spatial rival pool (4 Hero + 3 Mid-Field).
    FRivalVoice RivalVoices[MaxRivals];

    // Audio 4.0 Wave 4.0A: Per-Hero-rival local wall early reflection slapback (slots 0-3, static POD, 0 heap allocs).
    struct FHeroWallSlapDsp
    {
        static constexpr int32 RingSize = 2048; // ~42.6 ms @ 48 kHz (up to ~7.3 m wall round-trip)
        static constexpr int32 RingMask = RingSize - 1;
        float Ring[RingSize] = {};
        int32 Cursor = 0;
        float DelaySmp = 240.f;
        float GainSmooth = 0.f;
        float DampLp = 0.f;
        bool bDirty = false;

        void Reset()
        {
            FMemory::Memzero(Ring, sizeof(Ring));
            Cursor = 0;
            DelaySmp = 240.f;
            GainSmooth = 0.f;
            DampLp = 0.f;
            bDirty = false;
        }
    };
    FHeroWallSlapDsp HeroWallSlap[MaxHeroRivals];

    // Audio 3.0 Wave 3.0B Pillar 5 + Audio 4.0 Wave 4.0A: 1-voice stereo-preserving Distant Pack Field Bed (#8..#N < 250 m).
    struct FDistantPackBedDsp
    {
        float Env = 0.f;
        float EnergyLSmooth = 0.f;
        float EnergyRSmooth = 0.f;
        float PanSmooth = 0.f;
        float RpmSmooth = 5200.f;
        float LoadSmooth = 0.5f;
        float DistSmooth = 85.f;
        float WetSmooth = 0.f;
        float Phase0 = 0.11f;
        float Phase1 = 0.37f;
        float Phase2 = 0.73f;
        float PhaseR0 = 0.29f;
        float PhaseR1 = 0.61f;
        float PhaseR2 = 0.89f;
        float AirLp1 = 0.f;
        float AirLp2 = 0.f;
        float AirLp1R = 0.f;
        float AirLp2R = 0.f;
        FBand BodyBp;
        FBand SnarlBp;
        FBand SprayBp;
        FBand BodyBpR;
        FBand SnarlBpR;
        FBand SprayBpR;
        TourAudio::FRng Rng = { 0x4b91d7a3u };
        bool bFiltersInit = false;

        void Reset()
        {
            *this = FDistantPackBedDsp{};
            Rng.Reset(0x4b91d7a3u);
        }
    };
    FDistantPackBedDsp DistantPackBed;

    // Monotonic event dedupers.
    uint32 LastConsumedImpactId = 0;
    uint32 LastConsumedPropImpactId = 0;
    uint32 LastConsumedStartToneId = 0;

    // Lock-free telemetry & CPU cost tracking.
    FAudioMetersSnapshot Meters;
    double TotalRenderSec = 0.0;
};

// Deterministic frame-synchronized 48 kHz 16-bit stereo PCM WAV capturer backed directly
// by FVoice. Strictly gated behind -TourCaptureAudioWav=<path> during offscreen showcase
// capture (-RenderOffScreen -nosound) so audio renders 1:1 with fixed-timestep video frames
// with zero speaker playback, zero WASAPI drift, and zero overhead during interactive play.
class UNREALTOUR_API FOfflineWavCapturer
{
public:
    static constexpr int32 DefaultSampleRate = 48000;
    static constexpr int32 NumChannels = 2;

    FOfflineWavCapturer() = default;
    ~FOfflineWavCapturer();

    FOfflineWavCapturer(const FOfflineWavCapturer&) = delete;
    FOfflineWavCapturer& operator=(const FOfflineWavCapturer&) = delete;

    bool Open(const FString& InWavPath, int32 InSampleRate = DefaultSampleRate);
    bool IsOpen() const { return File.IsValid() && Voice.IsValid(); }

    void ResetDrive();
    void TriggerImpact(FImpactEvent Event);
    void TriggerPropImpact(FPropImpactEvent Event);
    void ReportScrapeContact(EScrapeChannel Channel, EImpactMaterial Material,
        float Intensity, float SpeedMps, float Pan, float DistanceM, double NowSec);
    bool IsScrapeChannelFresh(EScrapeChannel Channel, double NowSec, double WindowSec = 0.22) const;
    void ClearScrapeContacts();
    void TriggerStartTone(EStartToneKind Kind, uint8 LightIndex = 0, float Gain = 0.85f);

    // Stage the latest game-thread FFrame (called from ATourDriver::PublishFocusedAudio).
    void StageFrame(const FFrame& InFrame, double NowSec, bool bApplyConsoleGains = true);

    // Synthesize and write exact stereo PCM samples for one simulation/video frame (DtSeconds).
    // Uses a double-precision fractional sample accumulator to prevent cumulative drift.
    int32 CaptureVideoFrame(double DtSeconds);

    // Patch the RIFF/data byte counts and close the WAV archive (idempotent).
    bool Close();

    const FString& GetWavPath() const { return WavPath; }
    int32 GetSampleRate() const { return SampleRate; }
    uint64 GetWrittenFrames() const { return TotalAudioFrames; }
    int32 GetCapturedVideoFrames() const { return CapturedVideoFrames; }
    double GetDurationSeconds() const { return SampleRate > 0 ? double(TotalAudioFrames) / double(SampleRate) : 0.0; }
    double GetRmsLinear() const;
    float GetPeakAbs() const { return PeakAbs; }

private:
    struct FScrapeLatch
    {
        FScrapeContactState State;
        double LastUpdateSec = -100.0;
    };

    TUniquePtr<FVoice> Voice;
    TUniquePtr<FArchive> File;
    FString WavPath;
    int32 SampleRate = DefaultSampleRate;
    double SampleAccumulator = 0.0;
    uint64 TotalAudioFrames = 0;
    int32 CapturedVideoFrames = 0;
    double SumSquares = 0.0;
    float PeakAbs = 0.f;

    FFrame StagedFrame;
    bool bHasStagedFrame = false;
    uint32 ResetId = 0;
    FImpactEvent RecentImpacts[MaxImpactEvents] = {};
    int32 NextImpactSlot = 0;
    int32 RecentImpactCount = 0;
    uint32 NextImpactEventId = 0;
    FPropImpactEvent RecentPropImpacts[MaxPropImpactEvents] = {};
    int32 NextPropImpactSlot = 0;
    int32 RecentPropImpactCount = 0;
    uint32 NextPropImpactEventId = 0;
    FScrapeLatch ScrapeLatches[MaxScrapeChannels] = {};
    FStartToneEvent LastStartToneEvent = {};
    uint32 NextStartToneEventId = 0;

    TArray<float> FloatScratch;
    TArray<int16> PcmScratch;
};
}
