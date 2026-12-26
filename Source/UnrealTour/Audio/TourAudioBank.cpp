#include "TourAudioBank.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"

namespace TourAudio
{
static bool LoadWav16(const FString& Path, TourSound::FSample& Out)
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
            if (Format != 1) return false; // PCM only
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
    const int32 Frames = DataSize / FrameBytes;
    if (Frames < 16) return false;

    Out.SampleRate = Rate;
    Out.NumFrames = Frames;
    Out.Left.SetNumUninitialized(Frames);
    Out.Right.SetNumUninitialized(Frames);
    const int16* Pcm = reinterpret_cast<const int16*>(Bytes.GetData() + DataOffset);
    constexpr float Inv = 1.f / 32768.f;
    if (Channels == 2)
    {
        for (int32 I = 0; I < Frames; ++I)
        {
            Out.Left[I] = float(Pcm[I * 2]) * Inv;
            Out.Right[I] = float(Pcm[I * 2 + 1]) * Inv;
        }
    }
    else
    {
        for (int32 I = 0; I < Frames; ++I)
        {
            const float V = float(Pcm[I]) * Inv;
            Out.Left[I] = V;
            Out.Right[I] = V;
        }
    }
    Out.bLoaded = true;
    return true;
}

static TSharedRef<const TourSound::FSampleBank, ESPMode::ThreadSafe> BuildSampleBank()
{
    using namespace TourSound;
    TSharedRef<FSampleBank, ESPMode::ThreadSafe> B = MakeShared<FSampleBank, ESPMode::ThreadSafe>();
    const FString Dir = FPaths::Combine(FPaths::ProjectContentDir(), TEXT("Audio"), TEXT("Samples"));

    struct FDescriptor
    {
        ESampleId Id;
        const TCHAR* Filename;
        FSample* Dest;
    };

    const FDescriptor Table[NumSampleIds] = {
        {ESampleId::Gt3On1450,       TEXT("gt3_v10_on_1450.wav"),     &B->Gt3On[0]},
        {ESampleId::Gt3On2800,       TEXT("gt3_v10_on_2800.wav"),     &B->Gt3On[1]},
        {ESampleId::Gt3On4400,       TEXT("gt3_v10_on_4400.wav"),     &B->Gt3On[2]},
        {ESampleId::Gt3On6200,       TEXT("gt3_v10_on_6200.wav"),     &B->Gt3On[3]},
        {ESampleId::Gt3On7800,       TEXT("gt3_v10_on_7800.wav"),     &B->Gt3On[4]},

        {ESampleId::Gt3Off2600,      TEXT("gt3_v10_off_2600.wav"),    &B->Gt3Off[0]},
        {ESampleId::Gt3Off4800,      TEXT("gt3_v10_off_4800.wav"),    &B->Gt3Off[1]},
        {ESampleId::Gt3Off7200,      TEXT("gt3_v10_off_7200.wav"),    &B->Gt3Off[2]},

        {ESampleId::Gt3Gearbox,      TEXT("gt3_gearbox_whine.wav"),   &B->Gt3Gearbox},
        {ESampleId::Gt3UpshiftBark,  TEXT("gt3_upshift_bark.wav"),    &B->Gt3UpshiftBark},
        {ESampleId::Gt3DownshiftBlip,TEXT("gt3_downshift_blip.wav"),  &B->Gt3DownshiftBlip},
        {ESampleId::Gt3ExhaustPop,   TEXT("gt3_exhaust_pop.wav"),     &B->Gt3ExhaustPop},

        {ESampleId::EvInverterLow,   TEXT("ev_su7_inverter_low.wav"), &B->EvInverterLow},
        {ESampleId::EvMotorHigh,     TEXT("ev_su7_motor_high.wav"),   &B->EvMotorHigh},
        {ESampleId::EvRegenWhine,    TEXT("ev_su7_regen_whine.wav"),  &B->EvRegenWhine},
        {ESampleId::EvTorqueSurge,   TEXT("ev_su7_torque_surge.wav"), &B->EvTorqueSurge},

        {ESampleId::TrackTireRoll,   TEXT("track_tire_roll.wav"),     &B->TrackTireRoll},
        {ESampleId::TrackTireScrub,  TEXT("track_tire_scrub.wav"),    &B->TrackTireScrub},
        {ESampleId::TrackTireSqueal, TEXT("track_tire_squeal.wav"),   &B->TrackTireSqueal},
        {ESampleId::TrackKerbRumble, TEXT("track_kerb_rumble.wav"),   &B->TrackKerbRumble},
        {ESampleId::TrackGrassTurf,  TEXT("track_grass_turf.wav"),    &B->TrackGrassTurf},
        {ESampleId::TrackGravelLoose,TEXT("track_gravel_loose.wav"),  &B->TrackGravelLoose},
        {ESampleId::TrackAeroWind,   TEXT("track_aero_wind.wav"),     &B->TrackAeroWind},
        {ESampleId::TrackBrakeBite,  TEXT("track_brake_bite.wav"),    &B->TrackBrakeBite},
    };

    for (const FDescriptor& Entry : Table)
    {
        const int32 Idx = static_cast<int32>(Entry.Id);
        B->ById[Idx] = Entry.Dest;
        if (LoadWav16(FPaths::Combine(Dir, Entry.Filename), *Entry.Dest))
            ++B->LoadedCount;
    }

    // Register multi-variation round-robin groups (Stage 1 populates existing ego one-shot groups;
    // Stage 3 adds multi-variation collision & prop WAV pools without changing the bank API).
    auto AddToGroup = [&](ESampleGroup Group, ESampleId Id)
    {
        FSampleVariationGroup& G = B->Groups[static_cast<int32>(Group)];
        if (G.Count < FSampleVariationGroup::MaxVariations)
            G.Variations[G.Count++] = Id;
    };
    AddToGroup(ESampleGroup::Gt3UpshiftBark,   ESampleId::Gt3UpshiftBark);
    AddToGroup(ESampleGroup::Gt3DownshiftBlip, ESampleId::Gt3DownshiftBlip);
    AddToGroup(ESampleGroup::Gt3ExhaustPop,    ESampleId::Gt3ExhaustPop);

    return B;
}
}

namespace TourSound
{
TSharedRef<const FSampleBank, ESPMode::ThreadSafe> FSampleBank::Get()
{
    static TSharedRef<const FSampleBank, ESPMode::ThreadSafe> Instance = TourAudio::BuildSampleBank();
    return Instance;
}
}
