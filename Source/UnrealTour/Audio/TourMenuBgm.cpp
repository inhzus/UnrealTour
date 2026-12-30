#include "TourMenuBgm.h"
#include "Async/Async.h"
#include "HAL/CriticalSection.h"
#include "HAL/IConsoleManager.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Misc/ScopeLock.h"
#include "Templates/Atomic.h"

namespace TourMenuBgmDetail
{
static TAutoConsoleVariable<float> MenuMusicGainCvar(
    TEXT("tour.Audio.MenuMusic"),
    1.0f,
    TEXT("Main menu showroom background music volume gain [0,1] (0=mute)"));

static bool LoadStereoWav16(const FString& Path, TourSound::FMenuBgmTrack& Out)
{
    TArray<uint8> Bytes;
    if (!FFileHelper::LoadFileToArray(Bytes, *Path) || Bytes.Num() < 44) return false;
    auto U16 = [&](int32 At) -> uint16 { return uint16(Bytes[At]) | (uint16(Bytes[At + 1]) << 8); };
    auto U32 = [&](int32 At) -> uint32
    {
        return uint32(Bytes[At]) | (uint32(Bytes[At + 1]) << 8)
            | (uint32(Bytes[At + 2]) << 16) | (uint32(Bytes[At + 3]) << 24);
    };
    if (U32(0) != 0x46464952u || U32(8) != 0x45564157u) return false; // RIFF / WAVE

    int32 Channels = 0, Rate = 48000, Bits = 0;
    int32 DataOffset = -1, DataSize = 0;
    int32 Pos = 12;
    while (Pos + 8 <= Bytes.Num())
    {
        const uint32 Id = U32(Pos);
        const uint32 Size = U32(Pos + 4);
        Pos += 8;
        if (Pos + int32(Size) > Bytes.Num()) break;
        if (Id == 0x20746d66u && Size >= 16) // fmt
        {
            const uint16 Format = U16(Pos);
            if (Format != 1) return false; // Uncompressed PCM only
            Channels = U16(Pos + 2);
            Rate = int32(U32(Pos + 4));
            Bits = U16(Pos + 14);
        }
        else if (Id == 0x61746164u) // data
        {
            DataOffset = Pos;
            DataSize = int32(Size);
        }
        Pos += int32(Size) + (Size & 1);
    }

    if (DataOffset < 0 || Bits != 16 || (Channels != 1 && Channels != 2) || Rate < 8000) return false;
    const int32 FrameBytes = Channels * 2;
    const int32 NumFrames = DataSize / FrameBytes;
    if (NumFrames < 16) return false;

    Out.SampleRate = Rate;
    Out.NumFrames = NumFrames;
    Out.Left.SetNumUninitialized(NumFrames);
    Out.Right.SetNumUninitialized(NumFrames);
    const int16* Pcm = reinterpret_cast<const int16*>(Bytes.GetData() + DataOffset);
    constexpr float Inv = 1.0f / 32768.0f;
    if (Channels == 2)
    {
        for (int32 I = 0; I < NumFrames; ++I)
        {
            Out.Left[I] = float(Pcm[I * 2]) * Inv;
            Out.Right[I] = float(Pcm[I * 2 + 1]) * Inv;
        }
    }
    else
    {
        for (int32 I = 0; I < NumFrames; ++I)
        {
            const float V = float(Pcm[I]) * Inv;
            Out.Left[I] = V;
            Out.Right[I] = V;
        }
    }
    Out.bLoaded = true;
    return true;
}

static TSharedRef<const TourSound::FMenuBgmTrack, ESPMode::ThreadSafe> BuildMenuBgmTrack()
{
    TSharedRef<TourSound::FMenuBgmTrack, ESPMode::ThreadSafe> Track =
        MakeShared<TourSound::FMenuBgmTrack, ESPMode::ThreadSafe>();
    LoadStereoWav16(TourSound::FMenuBgmTrack::DefaultTrackPath(), *Track);
    return Track;
}

static FCriticalSection GMenuBgmLock;
static TSharedPtr<const TourSound::FMenuBgmTrack, ESPMode::ThreadSafe> GMenuBgmInstance;
static TFuture<TSharedRef<const TourSound::FMenuBgmTrack, ESPMode::ThreadSafe>> GMenuBgmFuture;
static TAtomic<bool> GMenuBgmReady(false);
static bool GMenuBgmStarted = false;

class FMenuBgmGenerator final : public ISoundGenerator
{
public:
    FMenuBgmGenerator(float InRate,
        TSharedRef<TTripleBuffer<TourSound::FMenuBgmFrame>, ESPMode::ThreadSafe> InFrames,
        TSharedRef<TTripleBuffer<TourSound::FMenuBgmStatus>, ESPMode::ThreadSafe> InStatus)
        : Voice(InRate), Frames(MoveTemp(InFrames)), StatusBuffer(MoveTemp(InStatus))
    {
    }

    virtual int32 OnGenerateAudio(float* Output, int32 Samples) override
    {
        const int32 NumFrames = Samples / 2;
        Voice.Render(Frames->SwapAndRead(), Output, NumFrames);
        if (Samples % 2)
        {
            Output[Samples - 1] = 0.0f;
        }
        StatusBuffer->WriteAndSwap(Voice.GetStatus());
        return Samples;
    }

    virtual int32 GetNumChannels() const override { return 2; }

private:
    TourSound::FMenuBgmVoice Voice;
    TSharedRef<TTripleBuffer<TourSound::FMenuBgmFrame>, ESPMode::ThreadSafe> Frames;
    TSharedRef<TTripleBuffer<TourSound::FMenuBgmStatus>, ESPMode::ThreadSafe> StatusBuffer;
};
} // namespace TourMenuBgmDetail

namespace TourSound
{
FString FMenuBgmTrack::DefaultTrackPath()
{
    return FPaths::Combine(FPaths::ProjectContentDir(), TEXT("Audio"), TEXT("Music"), TEXT("menu_bgm_showroom.wav"));
}

void FMenuBgmTrack::StartAsyncPrewarm()
{
    if (TourMenuBgmDetail::GMenuBgmReady.Load()) return;
    FScopeLock Lock(&TourMenuBgmDetail::GMenuBgmLock);
    if (TourMenuBgmDetail::GMenuBgmInstance.IsValid() || TourMenuBgmDetail::GMenuBgmStarted) return;
    TourMenuBgmDetail::GMenuBgmStarted = true;
    TourMenuBgmDetail::GMenuBgmFuture = Async(EAsyncExecution::ThreadPool, []() -> TSharedRef<const FMenuBgmTrack, ESPMode::ThreadSafe>
    {
        TSharedRef<const FMenuBgmTrack, ESPMode::ThreadSafe> Built = TourMenuBgmDetail::BuildMenuBgmTrack();
        {
            FScopeLock InnerLock(&TourMenuBgmDetail::GMenuBgmLock);
            TourMenuBgmDetail::GMenuBgmInstance = Built;
        }
        TourMenuBgmDetail::GMenuBgmReady.Store(true);
        return Built;
    });
}

bool FMenuBgmTrack::IsPrewarmReady()
{
    return TourMenuBgmDetail::GMenuBgmReady.Load();
}

TSharedPtr<const FMenuBgmTrack, ESPMode::ThreadSafe> FMenuBgmTrack::TryGetLoaded()
{
    if (!TourMenuBgmDetail::GMenuBgmReady.Load()) return nullptr;
    FScopeLock Lock(&TourMenuBgmDetail::GMenuBgmLock);
    return TourMenuBgmDetail::GMenuBgmInstance;
}

TSharedRef<const FMenuBgmTrack, ESPMode::ThreadSafe> FMenuBgmTrack::Get()
{
    if (TourMenuBgmDetail::GMenuBgmReady.Load())
    {
        FScopeLock Lock(&TourMenuBgmDetail::GMenuBgmLock);
        if (TourMenuBgmDetail::GMenuBgmInstance.IsValid())
        {
            return TourMenuBgmDetail::GMenuBgmInstance.ToSharedRef();
        }
    }

    TFuture<TSharedRef<const FMenuBgmTrack, ESPMode::ThreadSafe>> LocalFuture;
    {
        FScopeLock Lock(&TourMenuBgmDetail::GMenuBgmLock);
        if (TourMenuBgmDetail::GMenuBgmInstance.IsValid())
        {
            return TourMenuBgmDetail::GMenuBgmInstance.ToSharedRef();
        }
        if (TourMenuBgmDetail::GMenuBgmStarted && TourMenuBgmDetail::GMenuBgmFuture.IsValid())
        {
            LocalFuture = MoveTemp(TourMenuBgmDetail::GMenuBgmFuture);
        }
    }

    if (LocalFuture.IsValid())
    {
        TSharedRef<const FMenuBgmTrack, ESPMode::ThreadSafe> Built = LocalFuture.Get();
        {
            FScopeLock Lock(&TourMenuBgmDetail::GMenuBgmLock);
            if (!TourMenuBgmDetail::GMenuBgmInstance.IsValid())
            {
                TourMenuBgmDetail::GMenuBgmInstance = Built;
            }
            TourMenuBgmDetail::GMenuBgmReady.Store(true);
            return TourMenuBgmDetail::GMenuBgmInstance.ToSharedRef();
        }
    }

    TSharedRef<const FMenuBgmTrack, ESPMode::ThreadSafe> Built = TourMenuBgmDetail::BuildMenuBgmTrack();
    {
        FScopeLock Lock(&TourMenuBgmDetail::GMenuBgmLock);
        if (!TourMenuBgmDetail::GMenuBgmInstance.IsValid())
        {
            TourMenuBgmDetail::GMenuBgmInstance = Built;
        }
        TourMenuBgmDetail::GMenuBgmStarted = true;
        TourMenuBgmDetail::GMenuBgmReady.Store(true);
        return TourMenuBgmDetail::GMenuBgmInstance.ToSharedRef();
    }
}

FMenuBgmVoice::FMenuBgmVoice(float InSampleRate)
    : SampleRate(FMath::Clamp(InSampleRate, 8000.0f, 192000.0f))
    , Dt(1.0f / FMath::Clamp(InSampleRate, 8000.0f, 192000.0f))
{
    Track = FMenuBgmTrack::TryGetLoaded();
}

FMenuBgmVoice::FMenuBgmVoice(float InSampleRate, TSharedPtr<const FMenuBgmTrack, ESPMode::ThreadSafe> InTrack)
    : Track(MoveTemp(InTrack))
    , SampleRate(FMath::Clamp(InSampleRate, 8000.0f, 192000.0f))
    , Dt(1.0f / FMath::Clamp(InSampleRate, 8000.0f, 192000.0f))
{
}

void FMenuBgmVoice::SetCursorFrameForTest(double FrameIndex)
{
    if (!HasTrack()) return;
    const double N = double(Track->NumFrames);
    double Wrapped = FMath::Fmod(FrameIndex, N);
    if (Wrapped < 0.0) Wrapped += N;
    Cursor = Wrapped;
}

void FMenuBgmVoice::Render(const FMenuBgmFrame& Target, float* OutStereo, int32 NumFrames)
{
    if (!OutStereo || NumFrames <= 0) return;

    // Bind lazily once async prewarm completes (zero blocking on audio thread).
    if (!Track.IsValid())
    {
        Track = FMenuBgmTrack::TryGetLoaded();
    }

    const float Master = FMath::IsFinite(Target.MasterGain) ? FMath::Clamp(Target.MasterGain, 0.0f, 1.0f) : 0.0f;
    const float Music = FMath::IsFinite(Target.MusicGain) ? FMath::Clamp(Target.MusicGain, 0.0f, 1.0f) : 0.0f;
    const float DesiredGain = Master * Music;

    if (Target.ResetId != LastResetId)
    {
        LastResetId = Target.ResetId;
        Cursor = 0.0;
        FadeProgress = 0.0f;
        SmoothedGain = DesiredGain;
        bGainInitialized = true;
    }
    else if (!bGainInitialized)
    {
        SmoothedGain = DesiredGain;
        bGainInitialized = true;
    }

    const bool bReady = HasTrack();
    if (!bReady)
    {
        FMemory::Memzero(OutStereo, sizeof(float) * NumFrames * 2);
        Status.FadeEnvelope = 0.0f;
        Status.EffectiveGain = 0.0f;
        Status.PlaybackCursorSec = 0.0;
        Status.bTrackLoaded = false;
        Status.bSilent = true;
        return;
    }

    const float FadeInStep = Dt / FadeInSeconds;
    const float FadeOutStep = Dt / FadeOutSeconds;
    const float GainCoef = 1.0f - FMath::Exp(-Dt / GainSmoothSeconds);

    // Fast path: already completely faded out and menu is inactive -> strict 0.0 output.
    if (!Target.bMenuActive && FadeProgress <= 0.0f)
    {
        FMemory::Memzero(OutStereo, sizeof(float) * NumFrames * 2);
        SmoothedGain = DesiredGain;
        Status.FadeEnvelope = 0.0f;
        Status.EffectiveGain = 0.0f;
        Status.PlaybackCursorSec = Cursor / double(Track->SampleRate);
        Status.bTrackLoaded = true;
        Status.bSilent = true;
        return;
    }

    const int32 TrackLen = Track->NumFrames;
    const double TrackLenD = double(TrackLen);
    const double CursorStep = double(Track->SampleRate) / double(SampleRate);
    const float* SrcL = Track->Left.GetData();
    const float* SrcR = Track->Right.GetData();

    float LastEnv = SmoothStep01(FadeProgress);
    float LastEffGain = 0.0f;

    for (int32 I = 0; I < NumFrames; ++I)
    {
        if (Target.bMenuActive)
        {
            FadeProgress = FMath::Min(1.0f, FadeProgress + FadeInStep);
        }
        else
        {
            FadeProgress = FMath::Max(0.0f, FadeProgress - FadeOutStep);
        }

        SmoothedGain += (DesiredGain - SmoothedGain) * GainCoef;
        if (DesiredGain <= 0.0f && SmoothedGain < SilenceThreshold)
        {
            SmoothedGain = 0.0f;
        }

        const float Env = SmoothStep01(FadeProgress);
        const float Gain = Env * SmoothedGain;
        LastEnv = Env;
        LastEffGain = Gain;

        if (Gain <= SilenceThreshold)
        {
            OutStereo[I * 2] = 0.0f;
            OutStereo[I * 2 + 1] = 0.0f;
            if (Target.bMenuActive)
            {
                Cursor += CursorStep;
                if (Cursor >= TrackLenD) Cursor -= TrackLenD;
            }
            continue;
        }

        const int32 I0 = FMath::Clamp(int32(Cursor), 0, TrackLen - 1);
        const int32 I1 = (I0 + 1 < TrackLen) ? (I0 + 1) : 0;
        const float Frac = float(Cursor - double(I0));
        const float L = (SrcL[I0] + (SrcL[I1] - SrcL[I0]) * Frac) * Gain;
        const float R = (SrcR[I0] + (SrcR[I1] - SrcR[I0]) * Frac) * Gain;

        OutStereo[I * 2] = FMath::IsFinite(L) ? FMath::Clamp(L, -0.98f, 0.98f) : 0.0f;
        OutStereo[I * 2 + 1] = FMath::IsFinite(R) ? FMath::Clamp(R, -0.98f, 0.98f) : 0.0f;

        Cursor += CursorStep;
        if (Cursor >= TrackLenD) Cursor -= TrackLenD;
    }

    Status.FadeEnvelope = LastEnv;
    Status.EffectiveGain = LastEffGain;
    Status.PlaybackCursorSec = Cursor / double(Track->SampleRate);
    Status.bTrackLoaded = true;
    Status.bSilent = (!Target.bMenuActive && FadeProgress <= 0.0f) || (LastEffGain <= SilenceThreshold);
}
} // namespace TourSound

UTourMenuBgmComponent::UTourMenuBgmComponent(const FObjectInitializer& Init)
    : Super(Init)
    , Frames(MakeShared<TTripleBuffer<TourSound::FMenuBgmFrame>, ESPMode::ThreadSafe>())
    , StatusBuffer(MakeShared<TTripleBuffer<TourSound::FMenuBgmStatus>, ESPMode::ThreadSafe>())
{
    NumChannels = 2;
    bAllowSpatialization = false;
    bIsUISound = true;
    bAutoActivate = false;
}

ISoundGeneratorPtr UTourMenuBgmComponent::CreateSoundGenerator(const FSoundGeneratorInitParams& Params)
{
    return MakeShared<TourMenuBgmDetail::FMenuBgmGenerator, ESPMode::ThreadSafe>(
        Params.SampleRate, Frames, StatusBuffer);
}

void UTourMenuBgmComponent::Publish(bool bMenuActive, float MasterGain, float MusicGain)
{
    TourSound::FMenuBgmFrame Frame;
    Frame.bMenuActive = bMenuActive;
    Frame.MasterGain = FMath::Clamp(MasterGain, 0.0f, 1.0f);
    Frame.MusicGain = FMath::Clamp(MusicGain, 0.0f, 1.0f);
    Frame.ResetId = ResetId;
    Frames->WriteAndSwap(Frame);
}

void UTourMenuBgmComponent::PublishFromCvars(bool bMenuActive, bool bUseOverrideGains,
    float OverrideMasterGain, float OverrideMusicGain)
{
    float Master = OverrideMasterGain;
    float Music = OverrideMusicGain;
    if (!bUseOverrideGains)
    {
        Master = 1.0f;
        static const IConsoleVariable* const MasterVar = IConsoleManager::Get().FindConsoleVariable(TEXT("tour.Audio.Master"));
        if (MasterVar)
        {
            Master = MasterVar->GetFloat();
        }
        Music = TourMenuBgmDetail::MenuMusicGainCvar.GetValueOnGameThread();
    }
    Publish(bMenuActive, Master, Music);
}

void UTourMenuBgmComponent::ResetPlayback()
{
    ++ResetId;
}

TourSound::FMenuBgmStatus UTourMenuBgmComponent::GetStatus() const
{
    return StatusBuffer->SwapAndRead();
}

bool UTourMenuBgmComponent::IsFullySilent() const
{
    const TourSound::FMenuBgmStatus Snap = GetStatus();
    return Snap.bSilent && Snap.FadeEnvelope <= TourSound::FMenuBgmVoice::SilenceThreshold;
}
