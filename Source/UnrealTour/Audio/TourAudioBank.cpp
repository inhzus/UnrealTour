#include "TourAudioBank.h"
#include "Async/Async.h"
#include "HAL/CriticalSection.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Misc/ScopeLock.h"
#include "Templates/Atomic.h"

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

        {ESampleId::Gt3Intake2400,   TEXT("gt3_v10_intake_2400.wav"), &B->Gt3Intake[0]},
        {ESampleId::Gt3Intake5000,   TEXT("gt3_v10_intake_5000.wav"), &B->Gt3Intake[1]},
        {ESampleId::Gt3Intake7600,   TEXT("gt3_v10_intake_7600.wav"), &B->Gt3Intake[2]},

        {ESampleId::Gt3Gearbox,        TEXT("gt3_gearbox_whine.wav"),     &B->Gt3Gearbox},
        {ESampleId::Gt3UpshiftBark,    TEXT("gt3_upshift_bark.wav"),      &B->Gt3UpshiftBark},
        {ESampleId::Gt3UpshiftBark02,  TEXT("gt3_upshift_bark_02.wav"),   &B->Gt3UpshiftBarkVar[0]},
        {ESampleId::Gt3UpshiftBark03,  TEXT("gt3_upshift_bark_03.wav"),   &B->Gt3UpshiftBarkVar[1]},
        {ESampleId::Gt3DownshiftBlip,  TEXT("gt3_downshift_blip.wav"),    &B->Gt3DownshiftBlip},
        {ESampleId::Gt3DownshiftBlip02,TEXT("gt3_downshift_blip_02.wav"), &B->Gt3DownshiftBlipVar[0]},
        {ESampleId::Gt3DownshiftBlip03,TEXT("gt3_downshift_blip_03.wav"), &B->Gt3DownshiftBlipVar[1]},
        {ESampleId::Gt3ExhaustPop,     TEXT("gt3_exhaust_pop.wav"),       &B->Gt3ExhaustPop},
        {ESampleId::Gt3ExhaustPop02,   TEXT("gt3_exhaust_pop_02.wav"),    &B->Gt3ExhaustPopVar[0]},
        {ESampleId::Gt3ExhaustPop03,   TEXT("gt3_exhaust_pop_03.wav"),    &B->Gt3ExhaustPopVar[1]},

        {ESampleId::Gt3Flat6On1500,       TEXT("gt3_flat6_on_1500.wav"),       &B->Gt3Flat6On[0]},
        {ESampleId::Gt3Flat6On3000,       TEXT("gt3_flat6_on_3000.wav"),       &B->Gt3Flat6On[1]},
        {ESampleId::Gt3Flat6On4600,       TEXT("gt3_flat6_on_4600.wav"),       &B->Gt3Flat6On[2]},
        {ESampleId::Gt3Flat6On6300,       TEXT("gt3_flat6_on_6300.wav"),       &B->Gt3Flat6On[3]},
        {ESampleId::Gt3Flat6On7800,       TEXT("gt3_flat6_on_7800.wav"),       &B->Gt3Flat6On[4]},
        {ESampleId::Gt3Flat6On9000,       TEXT("gt3_flat6_on_9000.wav"),       &B->Gt3Flat6On[5]},

        {ESampleId::Gt3Flat6Off2400,      TEXT("gt3_flat6_off_2400.wav"),      &B->Gt3Flat6Off[0]},
        {ESampleId::Gt3Flat6Off4500,      TEXT("gt3_flat6_off_4500.wav"),      &B->Gt3Flat6Off[1]},
        {ESampleId::Gt3Flat6Off6800,      TEXT("gt3_flat6_off_6800.wav"),      &B->Gt3Flat6Off[2]},
        {ESampleId::Gt3Flat6Off8600,      TEXT("gt3_flat6_off_8600.wav"),      &B->Gt3Flat6Off[3]},

        {ESampleId::Gt3Flat6Intake2600,   TEXT("gt3_flat6_intake_2600.wav"),   &B->Gt3Flat6Intake[0]},
        {ESampleId::Gt3Flat6Intake5600,   TEXT("gt3_flat6_intake_5600.wav"),   &B->Gt3Flat6Intake[1]},
        {ESampleId::Gt3Flat6Intake8600,   TEXT("gt3_flat6_intake_8600.wav"),   &B->Gt3Flat6Intake[2]},

        {ESampleId::Gt3Flat6Gearbox,        TEXT("gt3_flat6_gearbox_whine.wav"),    &B->Gt3Flat6Gearbox},
        {ESampleId::Gt3Flat6UpshiftBark,    TEXT("gt3_flat6_upshift_bark.wav"),     &B->Gt3Flat6UpshiftBark},
        {ESampleId::Gt3Flat6UpshiftBark02,  TEXT("gt3_flat6_upshift_bark_02.wav"),  &B->Gt3Flat6UpshiftBarkVar[0]},
        {ESampleId::Gt3Flat6UpshiftBark03,  TEXT("gt3_flat6_upshift_bark_03.wav"),  &B->Gt3Flat6UpshiftBarkVar[1]},
        {ESampleId::Gt3Flat6DownshiftBlip,  TEXT("gt3_flat6_downshift_blip.wav"),   &B->Gt3Flat6DownshiftBlip},
        {ESampleId::Gt3Flat6DownshiftBlip02,TEXT("gt3_flat6_downshift_blip_02.wav"),&B->Gt3Flat6DownshiftBlipVar[0]},
        {ESampleId::Gt3Flat6DownshiftBlip03,TEXT("gt3_flat6_downshift_blip_03.wav"),&B->Gt3Flat6DownshiftBlipVar[1]},
        {ESampleId::Gt3Flat6ExhaustPop,     TEXT("gt3_flat6_exhaust_pop.wav"),      &B->Gt3Flat6ExhaustPop},
        {ESampleId::Gt3Flat6ExhaustPop02,   TEXT("gt3_flat6_exhaust_pop_02.wav"),   &B->Gt3Flat6ExhaustPopVar[0]},
        {ESampleId::Gt3Flat6ExhaustPop03,   TEXT("gt3_flat6_exhaust_pop_03.wav"),   &B->Gt3Flat6ExhaustPopVar[1]},

        {ESampleId::Gt3V8AmgOn1250,       TEXT("gt3_v8amg_on_1250.wav"),       &B->Gt3V8AmgOn[0]},
        {ESampleId::Gt3V8AmgOn2400,       TEXT("gt3_v8amg_on_2400.wav"),       &B->Gt3V8AmgOn[1]},
        {ESampleId::Gt3V8AmgOn3600,       TEXT("gt3_v8amg_on_3600.wav"),       &B->Gt3V8AmgOn[2]},
        {ESampleId::Gt3V8AmgOn4900,       TEXT("gt3_v8amg_on_4900.wav"),       &B->Gt3V8AmgOn[3]},
        {ESampleId::Gt3V8AmgOn6100,       TEXT("gt3_v8amg_on_6100.wav"),       &B->Gt3V8AmgOn[4]},
        {ESampleId::Gt3V8AmgOn7300,       TEXT("gt3_v8amg_on_7300.wav"),       &B->Gt3V8AmgOn[5]},
        {ESampleId::Gt3V8AmgOff2100,      TEXT("gt3_v8amg_off_2100.wav"),      &B->Gt3V8AmgOff[0]},
        {ESampleId::Gt3V8AmgOff3800,      TEXT("gt3_v8amg_off_3800.wav"),      &B->Gt3V8AmgOff[1]},
        {ESampleId::Gt3V8AmgOff5400,      TEXT("gt3_v8amg_off_5400.wav"),      &B->Gt3V8AmgOff[2]},
        {ESampleId::Gt3V8AmgOff7000,      TEXT("gt3_v8amg_off_7000.wav"),      &B->Gt3V8AmgOff[3]},
        {ESampleId::Gt3V8AmgIntake2000,   TEXT("gt3_v8amg_intake_2000.wav"),   &B->Gt3V8AmgIntake[0]},
        {ESampleId::Gt3V8AmgIntake4400,   TEXT("gt3_v8amg_intake_4400.wav"),   &B->Gt3V8AmgIntake[1]},
        {ESampleId::Gt3V8AmgIntake6800,   TEXT("gt3_v8amg_intake_6800.wav"),   &B->Gt3V8AmgIntake[2]},
        {ESampleId::Gt3V8AmgGearbox,        TEXT("gt3_v8amg_gearbox_whine.wav"),    &B->Gt3V8AmgGearbox},
        {ESampleId::Gt3V8AmgUpshiftBark,    TEXT("gt3_v8amg_upshift_bark.wav"),     &B->Gt3V8AmgUpshiftBark},
        {ESampleId::Gt3V8AmgUpshiftBark02,  TEXT("gt3_v8amg_upshift_bark_02.wav"),  &B->Gt3V8AmgUpshiftBarkVar[0]},
        {ESampleId::Gt3V8AmgUpshiftBark03,  TEXT("gt3_v8amg_upshift_bark_03.wav"),  &B->Gt3V8AmgUpshiftBarkVar[1]},
        {ESampleId::Gt3V8AmgDownshiftBlip,  TEXT("gt3_v8amg_downshift_blip.wav"),   &B->Gt3V8AmgDownshiftBlip},
        {ESampleId::Gt3V8AmgDownshiftBlip02,TEXT("gt3_v8amg_downshift_blip_02.wav"),&B->Gt3V8AmgDownshiftBlipVar[0]},
        {ESampleId::Gt3V8AmgDownshiftBlip03,TEXT("gt3_v8amg_downshift_blip_03.wav"),&B->Gt3V8AmgDownshiftBlipVar[1]},
        {ESampleId::Gt3V8AmgExhaustPop,     TEXT("gt3_v8amg_exhaust_pop.wav"),      &B->Gt3V8AmgExhaustPop},
        {ESampleId::Gt3V8AmgExhaustPop02,   TEXT("gt3_v8amg_exhaust_pop_02.wav"),   &B->Gt3V8AmgExhaustPopVar[0]},
        {ESampleId::Gt3V8AmgExhaustPop03,   TEXT("gt3_v8amg_exhaust_pop_03.wav"),   &B->Gt3V8AmgExhaustPopVar[1]},

        {ESampleId::Gt3TurboI6On1300,           TEXT("gt3_turboi6_on_1300.wav"),              &B->Gt3TurboI6On[0]},
        {ESampleId::Gt3TurboI6On2400,           TEXT("gt3_turboi6_on_2400.wav"),              &B->Gt3TurboI6On[1]},
        {ESampleId::Gt3TurboI6On3600,           TEXT("gt3_turboi6_on_3600.wav"),              &B->Gt3TurboI6On[2]},
        {ESampleId::Gt3TurboI6On4800,           TEXT("gt3_turboi6_on_4800.wav"),              &B->Gt3TurboI6On[3]},
        {ESampleId::Gt3TurboI6On6000,           TEXT("gt3_turboi6_on_6000.wav"),              &B->Gt3TurboI6On[4]},
        {ESampleId::Gt3TurboI6On7100,           TEXT("gt3_turboi6_on_7100.wav"),              &B->Gt3TurboI6On[5]},
        {ESampleId::Gt3TurboI6Off2200,          TEXT("gt3_turboi6_off_2200.wav"),             &B->Gt3TurboI6Off[0]},
        {ESampleId::Gt3TurboI6Off3700,          TEXT("gt3_turboi6_off_3700.wav"),             &B->Gt3TurboI6Off[1]},
        {ESampleId::Gt3TurboI6Off5300,          TEXT("gt3_turboi6_off_5300.wav"),             &B->Gt3TurboI6Off[2]},
        {ESampleId::Gt3TurboI6Off6900,          TEXT("gt3_turboi6_off_6900.wav"),             &B->Gt3TurboI6Off[3]},
        {ESampleId::Gt3TurboI6Intake2000,       TEXT("gt3_turboi6_intake_2000.wav"),          &B->Gt3TurboI6Intake[0]},
        {ESampleId::Gt3TurboI6Intake4300,       TEXT("gt3_turboi6_intake_4300.wav"),          &B->Gt3TurboI6Intake[1]},
        {ESampleId::Gt3TurboI6Intake6600,       TEXT("gt3_turboi6_intake_6600.wav"),          &B->Gt3TurboI6Intake[2]},
        {ESampleId::Gt3TurboI6Gearbox,          TEXT("gt3_turboi6_gearbox_whine.wav"),        &B->Gt3TurboI6Gearbox},
        {ESampleId::Gt3TurboI6TurboSpool,       TEXT("gt3_turboi6_turbo_spool.wav"),          &B->Gt3TurboI6TurboSpool},
        {ESampleId::Gt3TurboI6WastegateFlutter, TEXT("gt3_turboi6_wastegate_flutter.wav"),    &B->Gt3TurboI6WastegateFlutter},
        {ESampleId::Gt3TurboI6WastegateFlutter02,TEXT("gt3_turboi6_wastegate_flutter_02.wav"),&B->Gt3TurboI6WastegateFlutterVar[0]},
        {ESampleId::Gt3TurboI6WastegateFlutter03,TEXT("gt3_turboi6_wastegate_flutter_03.wav"),&B->Gt3TurboI6WastegateFlutterVar[1]},
        {ESampleId::Gt3TurboI6UpshiftBark,      TEXT("gt3_turboi6_upshift_bark.wav"),         &B->Gt3TurboI6UpshiftBark},
        {ESampleId::Gt3TurboI6UpshiftBark02,    TEXT("gt3_turboi6_upshift_bark_02.wav"),      &B->Gt3TurboI6UpshiftBarkVar[0]},
        {ESampleId::Gt3TurboI6UpshiftBark03,    TEXT("gt3_turboi6_upshift_bark_03.wav"),      &B->Gt3TurboI6UpshiftBarkVar[1]},
        {ESampleId::Gt3TurboI6DownshiftBlip,    TEXT("gt3_turboi6_downshift_blip.wav"),       &B->Gt3TurboI6DownshiftBlip},
        {ESampleId::Gt3TurboI6DownshiftBlip02,  TEXT("gt3_turboi6_downshift_blip_02.wav"),    &B->Gt3TurboI6DownshiftBlipVar[0]},
        {ESampleId::Gt3TurboI6DownshiftBlip03,  TEXT("gt3_turboi6_downshift_blip_03.wav"),    &B->Gt3TurboI6DownshiftBlipVar[1]},
        {ESampleId::Gt3TurboI6ExhaustPop,       TEXT("gt3_turboi6_exhaust_pop.wav"),          &B->Gt3TurboI6ExhaustPop},
        {ESampleId::Gt3TurboI6ExhaustPop02,     TEXT("gt3_turboi6_exhaust_pop_02.wav"),       &B->Gt3TurboI6ExhaustPopVar[0]},
        {ESampleId::Gt3TurboI6ExhaustPop03,     TEXT("gt3_turboi6_exhaust_pop_03.wav"),       &B->Gt3TurboI6ExhaustPopVar[1]},

        {ESampleId::Gt3TurboV8On1400,           TEXT("gt3_turbov8_on_1400.wav"),              &B->Gt3TurboV8On[0]},
        {ESampleId::Gt3TurboV8On2700,           TEXT("gt3_turbov8_on_2700.wav"),              &B->Gt3TurboV8On[1]},
        {ESampleId::Gt3TurboV8On4100,           TEXT("gt3_turbov8_on_4100.wav"),              &B->Gt3TurboV8On[2]},
        {ESampleId::Gt3TurboV8On5500,           TEXT("gt3_turbov8_on_5500.wav"),              &B->Gt3TurboV8On[3]},
        {ESampleId::Gt3TurboV8On6900,           TEXT("gt3_turbov8_on_6900.wav"),              &B->Gt3TurboV8On[4]},
        {ESampleId::Gt3TurboV8On8100,           TEXT("gt3_turbov8_on_8100.wav"),              &B->Gt3TurboV8On[5]},
        {ESampleId::Gt3TurboV8Off2400,          TEXT("gt3_turbov8_off_2400.wav"),             &B->Gt3TurboV8Off[0]},
        {ESampleId::Gt3TurboV8Off4300,          TEXT("gt3_turbov8_off_4300.wav"),             &B->Gt3TurboV8Off[1]},
        {ESampleId::Gt3TurboV8Off6200,          TEXT("gt3_turbov8_off_6200.wav"),             &B->Gt3TurboV8Off[2]},
        {ESampleId::Gt3TurboV8Off7900,          TEXT("gt3_turbov8_off_7900.wav"),             &B->Gt3TurboV8Off[3]},
        {ESampleId::Gt3TurboV8Intake2200,       TEXT("gt3_turbov8_intake_2200.wav"),          &B->Gt3TurboV8Intake[0]},
        {ESampleId::Gt3TurboV8Intake4800,       TEXT("gt3_turbov8_intake_4800.wav"),          &B->Gt3TurboV8Intake[1]},
        {ESampleId::Gt3TurboV8Intake7600,       TEXT("gt3_turbov8_intake_7600.wav"),          &B->Gt3TurboV8Intake[2]},
        {ESampleId::Gt3TurboV8Gearbox,          TEXT("gt3_turbov8_gearbox_whine.wav"),        &B->Gt3TurboV8Gearbox},
        {ESampleId::Gt3TurboV8TurboSpool,       TEXT("gt3_turbov8_turbo_spool.wav"),          &B->Gt3TurboV8TurboSpool},
        {ESampleId::Gt3TurboV8WastegateFlutter, TEXT("gt3_turbov8_wastegate_flutter.wav"),    &B->Gt3TurboV8WastegateFlutter},
        {ESampleId::Gt3TurboV8WastegateFlutter02,TEXT("gt3_turbov8_wastegate_flutter_02.wav"),&B->Gt3TurboV8WastegateFlutterVar[0]},
        {ESampleId::Gt3TurboV8WastegateFlutter03,TEXT("gt3_turbov8_wastegate_flutter_03.wav"),&B->Gt3TurboV8WastegateFlutterVar[1]},
        {ESampleId::Gt3TurboV8UpshiftBark,      TEXT("gt3_turbov8_upshift_bark.wav"),         &B->Gt3TurboV8UpshiftBark},
        {ESampleId::Gt3TurboV8UpshiftBark02,    TEXT("gt3_turbov8_upshift_bark_02.wav"),      &B->Gt3TurboV8UpshiftBarkVar[0]},
        {ESampleId::Gt3TurboV8UpshiftBark03,    TEXT("gt3_turbov8_upshift_bark_03.wav"),      &B->Gt3TurboV8UpshiftBarkVar[1]},
        {ESampleId::Gt3TurboV8DownshiftBlip,    TEXT("gt3_turbov8_downshift_blip.wav"),       &B->Gt3TurboV8DownshiftBlip},
        {ESampleId::Gt3TurboV8DownshiftBlip02,  TEXT("gt3_turbov8_downshift_blip_02.wav"),    &B->Gt3TurboV8DownshiftBlipVar[0]},
        {ESampleId::Gt3TurboV8DownshiftBlip03,  TEXT("gt3_turbov8_downshift_blip_03.wav"),    &B->Gt3TurboV8DownshiftBlipVar[1]},
        {ESampleId::Gt3TurboV8ExhaustPop,       TEXT("gt3_turbov8_exhaust_pop.wav"),          &B->Gt3TurboV8ExhaustPop},
        {ESampleId::Gt3TurboV8ExhaustPop02,     TEXT("gt3_turbov8_exhaust_pop_02.wav"),       &B->Gt3TurboV8ExhaustPopVar[0]},
        {ESampleId::Gt3TurboV8ExhaustPop03,     TEXT("gt3_turbov8_exhaust_pop_03.wav"),       &B->Gt3TurboV8ExhaustPopVar[1]},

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

        {ESampleId::ImpactArmco01,     TEXT("impact_armco_01.wav"),      &B->ImpactArmco[0]},
        {ESampleId::ImpactArmco02,     TEXT("impact_armco_02.wav"),      &B->ImpactArmco[1]},
        {ESampleId::ImpactArmco03,     TEXT("impact_armco_03.wav"),      &B->ImpactArmco[2]},
        {ESampleId::ImpactConcrete01,  TEXT("impact_concrete_01.wav"),   &B->ImpactConcrete[0]},
        {ESampleId::ImpactConcrete02,  TEXT("impact_concrete_02.wav"),   &B->ImpactConcrete[1]},
        {ESampleId::ImpactConcrete03,  TEXT("impact_concrete_03.wav"),   &B->ImpactConcrete[2]},
        {ESampleId::ImpactTyre01,      TEXT("impact_tyre_01.wav"),       &B->ImpactTyre[0]},
        {ESampleId::ImpactTyre02,      TEXT("impact_tyre_02.wav"),       &B->ImpactTyre[1]},
        {ESampleId::ImpactTyre03,      TEXT("impact_tyre_03.wav"),       &B->ImpactTyre[2]},
        {ESampleId::ImpactCar01,       TEXT("impact_car_01.wav"),        &B->ImpactCar[0]},
        {ESampleId::ImpactCar02,       TEXT("impact_car_02.wav"),        &B->ImpactCar[1]},
        {ESampleId::ImpactCar03,       TEXT("impact_car_03.wav"),        &B->ImpactCar[2]},
        {ESampleId::PropBoard01,       TEXT("prop_board_01.wav"),        &B->PropBoard[0]},
        {ESampleId::PropBoard02,       TEXT("prop_board_02.wav"),        &B->PropBoard[1]},
        {ESampleId::PropBoard03,       TEXT("prop_board_03.wav"),        &B->PropBoard[2]},
        {ESampleId::PropCone01,        TEXT("prop_cone_01.wav"),         &B->PropCone[0]},
        {ESampleId::PropCone02,        TEXT("prop_cone_02.wav"),         &B->PropCone[1]},
        {ESampleId::PropCone03,        TEXT("prop_cone_03.wav"),         &B->PropCone[2]},

        {ESampleId::ScrapeArmcoLoop,     TEXT("scrape_armco_loop.wav"),     &B->ScrapeArmcoLoop},
        {ESampleId::ScrapeConcreteLoop,  TEXT("scrape_concrete_loop.wav"),  &B->ScrapeConcreteLoop},
        {ESampleId::ScrapeTyreLoop,      TEXT("scrape_tyre_loop.wav"),      &B->ScrapeTyreLoop},
        {ESampleId::ScrapeDoorLoop,      TEXT("scrape_door_loop.wav"),      &B->ScrapeDoorLoop},
        {ESampleId::ScrapeSkidblockLoop, TEXT("scrape_skidblock_loop.wav"), &B->ScrapeSkidblockLoop},
    };

    for (const FDescriptor& Entry : Table)
    {
        const int32 Idx = static_cast<int32>(Entry.Id);
        B->ById[Idx] = Entry.Dest;
        if (LoadWav16(FPaths::Combine(Dir, Entry.Filename), *Entry.Dest))
            ++B->LoadedCount;
    }

    // Register multi-variation round-robin groups (ego powertrain one-shots + Stage 3 collision & prop pools).
    auto AddToGroup = [&](ESampleGroup Group, ESampleId Id)
    {
        FSampleVariationGroup& G = B->Groups[static_cast<int32>(Group)];
        if (G.Count < FSampleVariationGroup::MaxVariations)
            G.Variations[G.Count++] = Id;
    };
    AddToGroup(ESampleGroup::Gt3UpshiftBark,   ESampleId::Gt3UpshiftBark);
    AddToGroup(ESampleGroup::Gt3UpshiftBark,   ESampleId::Gt3UpshiftBark02);
    AddToGroup(ESampleGroup::Gt3UpshiftBark,   ESampleId::Gt3UpshiftBark03);
    AddToGroup(ESampleGroup::Gt3DownshiftBlip, ESampleId::Gt3DownshiftBlip);
    AddToGroup(ESampleGroup::Gt3DownshiftBlip, ESampleId::Gt3DownshiftBlip02);
    AddToGroup(ESampleGroup::Gt3DownshiftBlip, ESampleId::Gt3DownshiftBlip03);
    AddToGroup(ESampleGroup::Gt3ExhaustPop,    ESampleId::Gt3ExhaustPop);
    AddToGroup(ESampleGroup::Gt3ExhaustPop,    ESampleId::Gt3ExhaustPop02);
    AddToGroup(ESampleGroup::Gt3ExhaustPop,    ESampleId::Gt3ExhaustPop03);

    AddToGroup(ESampleGroup::Gt3Flat6UpshiftBark,   ESampleId::Gt3Flat6UpshiftBark);
    AddToGroup(ESampleGroup::Gt3Flat6UpshiftBark,   ESampleId::Gt3Flat6UpshiftBark02);
    AddToGroup(ESampleGroup::Gt3Flat6UpshiftBark,   ESampleId::Gt3Flat6UpshiftBark03);
    AddToGroup(ESampleGroup::Gt3Flat6DownshiftBlip, ESampleId::Gt3Flat6DownshiftBlip);
    AddToGroup(ESampleGroup::Gt3Flat6DownshiftBlip, ESampleId::Gt3Flat6DownshiftBlip02);
    AddToGroup(ESampleGroup::Gt3Flat6DownshiftBlip, ESampleId::Gt3Flat6DownshiftBlip03);
    AddToGroup(ESampleGroup::Gt3Flat6ExhaustPop,    ESampleId::Gt3Flat6ExhaustPop);
    AddToGroup(ESampleGroup::Gt3Flat6ExhaustPop,    ESampleId::Gt3Flat6ExhaustPop02);
    AddToGroup(ESampleGroup::Gt3Flat6ExhaustPop,    ESampleId::Gt3Flat6ExhaustPop03);

    AddToGroup(ESampleGroup::Gt3V8AmgUpshiftBark,   ESampleId::Gt3V8AmgUpshiftBark);
    AddToGroup(ESampleGroup::Gt3V8AmgUpshiftBark,   ESampleId::Gt3V8AmgUpshiftBark02);
    AddToGroup(ESampleGroup::Gt3V8AmgUpshiftBark,   ESampleId::Gt3V8AmgUpshiftBark03);
    AddToGroup(ESampleGroup::Gt3V8AmgDownshiftBlip, ESampleId::Gt3V8AmgDownshiftBlip);
    AddToGroup(ESampleGroup::Gt3V8AmgDownshiftBlip, ESampleId::Gt3V8AmgDownshiftBlip02);
    AddToGroup(ESampleGroup::Gt3V8AmgDownshiftBlip, ESampleId::Gt3V8AmgDownshiftBlip03);
    AddToGroup(ESampleGroup::Gt3V8AmgExhaustPop,    ESampleId::Gt3V8AmgExhaustPop);
    AddToGroup(ESampleGroup::Gt3V8AmgExhaustPop,    ESampleId::Gt3V8AmgExhaustPop02);
    AddToGroup(ESampleGroup::Gt3V8AmgExhaustPop,    ESampleId::Gt3V8AmgExhaustPop03);

    AddToGroup(ESampleGroup::Gt3TurboI6UpshiftBark,      ESampleId::Gt3TurboI6UpshiftBark);
    AddToGroup(ESampleGroup::Gt3TurboI6UpshiftBark,      ESampleId::Gt3TurboI6UpshiftBark02);
    AddToGroup(ESampleGroup::Gt3TurboI6UpshiftBark,      ESampleId::Gt3TurboI6UpshiftBark03);
    AddToGroup(ESampleGroup::Gt3TurboI6DownshiftBlip,    ESampleId::Gt3TurboI6DownshiftBlip);
    AddToGroup(ESampleGroup::Gt3TurboI6DownshiftBlip,    ESampleId::Gt3TurboI6DownshiftBlip02);
    AddToGroup(ESampleGroup::Gt3TurboI6DownshiftBlip,    ESampleId::Gt3TurboI6DownshiftBlip03);
    AddToGroup(ESampleGroup::Gt3TurboI6ExhaustPop,       ESampleId::Gt3TurboI6ExhaustPop);
    AddToGroup(ESampleGroup::Gt3TurboI6ExhaustPop,       ESampleId::Gt3TurboI6ExhaustPop02);
    AddToGroup(ESampleGroup::Gt3TurboI6ExhaustPop,       ESampleId::Gt3TurboI6ExhaustPop03);
    AddToGroup(ESampleGroup::Gt3TurboI6WastegateFlutter, ESampleId::Gt3TurboI6WastegateFlutter);
    AddToGroup(ESampleGroup::Gt3TurboI6WastegateFlutter, ESampleId::Gt3TurboI6WastegateFlutter02);
    AddToGroup(ESampleGroup::Gt3TurboI6WastegateFlutter, ESampleId::Gt3TurboI6WastegateFlutter03);

    AddToGroup(ESampleGroup::Gt3TurboV8UpshiftBark,      ESampleId::Gt3TurboV8UpshiftBark);
    AddToGroup(ESampleGroup::Gt3TurboV8UpshiftBark,      ESampleId::Gt3TurboV8UpshiftBark02);
    AddToGroup(ESampleGroup::Gt3TurboV8UpshiftBark,      ESampleId::Gt3TurboV8UpshiftBark03);
    AddToGroup(ESampleGroup::Gt3TurboV8DownshiftBlip,    ESampleId::Gt3TurboV8DownshiftBlip);
    AddToGroup(ESampleGroup::Gt3TurboV8DownshiftBlip,    ESampleId::Gt3TurboV8DownshiftBlip02);
    AddToGroup(ESampleGroup::Gt3TurboV8DownshiftBlip,    ESampleId::Gt3TurboV8DownshiftBlip03);
    AddToGroup(ESampleGroup::Gt3TurboV8ExhaustPop,       ESampleId::Gt3TurboV8ExhaustPop);
    AddToGroup(ESampleGroup::Gt3TurboV8ExhaustPop,       ESampleId::Gt3TurboV8ExhaustPop02);
    AddToGroup(ESampleGroup::Gt3TurboV8ExhaustPop,       ESampleId::Gt3TurboV8ExhaustPop03);
    AddToGroup(ESampleGroup::Gt3TurboV8WastegateFlutter, ESampleId::Gt3TurboV8WastegateFlutter);
    AddToGroup(ESampleGroup::Gt3TurboV8WastegateFlutter, ESampleId::Gt3TurboV8WastegateFlutter02);
    AddToGroup(ESampleGroup::Gt3TurboV8WastegateFlutter, ESampleId::Gt3TurboV8WastegateFlutter03);

    AddToGroup(ESampleGroup::ImpactHardBarrier,  ESampleId::ImpactArmco01);
    AddToGroup(ESampleGroup::ImpactHardBarrier,  ESampleId::ImpactArmco02);
    AddToGroup(ESampleGroup::ImpactHardBarrier,  ESampleId::ImpactArmco03);

    AddToGroup(ESampleGroup::ImpactConcreteWall, ESampleId::ImpactConcrete01);
    AddToGroup(ESampleGroup::ImpactConcreteWall, ESampleId::ImpactConcrete02);
    AddToGroup(ESampleGroup::ImpactConcreteWall, ESampleId::ImpactConcrete03);

    AddToGroup(ESampleGroup::ImpactTyreBarrier,  ESampleId::ImpactTyre01);
    AddToGroup(ESampleGroup::ImpactTyreBarrier,  ESampleId::ImpactTyre02);
    AddToGroup(ESampleGroup::ImpactTyreBarrier,  ESampleId::ImpactTyre03);

    AddToGroup(ESampleGroup::ImpactCarToCar,     ESampleId::ImpactCar01);
    AddToGroup(ESampleGroup::ImpactCarToCar,     ESampleId::ImpactCar02);
    AddToGroup(ESampleGroup::ImpactCarToCar,     ESampleId::ImpactCar03);

    AddToGroup(ESampleGroup::PropMarkerBoard,    ESampleId::PropBoard01);
    AddToGroup(ESampleGroup::PropMarkerBoard,    ESampleId::PropBoard02);
    AddToGroup(ESampleGroup::PropMarkerBoard,    ESampleId::PropBoard03);

    AddToGroup(ESampleGroup::PropCone,           ESampleId::PropCone01);
    AddToGroup(ESampleGroup::PropCone,           ESampleId::PropCone02);
    AddToGroup(ESampleGroup::PropCone,           ESampleId::PropCone03);

    return B;
}
}

namespace TourSound
{
namespace
{
    FCriticalSection GSampleBankLock;
    TSharedPtr<const FSampleBank, ESPMode::ThreadSafe> GSampleBankInstance;
    TFuture<TSharedRef<const FSampleBank, ESPMode::ThreadSafe>> GSampleBankFuture;
    TAtomic<bool> GSampleBankReady(false);
    bool GSampleBankStarted = false;
}

void FSampleBank::StartAsyncPrewarm()
{
    if (GSampleBankReady.Load()) return;
    FScopeLock Lock(&GSampleBankLock);
    if (GSampleBankInstance.IsValid() || GSampleBankStarted) return;
    GSampleBankStarted = true;
    GSampleBankFuture = Async(EAsyncExecution::ThreadPool, []() -> TSharedRef<const FSampleBank, ESPMode::ThreadSafe>
    {
        TSharedRef<const FSampleBank, ESPMode::ThreadSafe> Built = TourAudio::BuildSampleBank();
        {
            FScopeLock InnerLock(&GSampleBankLock);
            GSampleBankInstance = Built;
        }
        GSampleBankReady.Store(true);
        return Built;
    });
}

bool FSampleBank::IsPrewarmReady()
{
    return GSampleBankReady.Load();
}

TSharedRef<const FSampleBank, ESPMode::ThreadSafe> FSampleBank::Get()
{
    if (GSampleBankReady.Load())
    {
        FScopeLock Lock(&GSampleBankLock);
        if (GSampleBankInstance.IsValid())
        {
            return GSampleBankInstance.ToSharedRef();
        }
    }

    TFuture<TSharedRef<const FSampleBank, ESPMode::ThreadSafe>> LocalFuture;
    {
        FScopeLock Lock(&GSampleBankLock);
        if (GSampleBankInstance.IsValid())
        {
            return GSampleBankInstance.ToSharedRef();
        }
        if (GSampleBankStarted && GSampleBankFuture.IsValid())
        {
            LocalFuture = MoveTemp(GSampleBankFuture);
        }
    }

    if (LocalFuture.IsValid())
    {
        TSharedRef<const FSampleBank, ESPMode::ThreadSafe> Built = LocalFuture.Get();
        {
            FScopeLock Lock(&GSampleBankLock);
            if (!GSampleBankInstance.IsValid())
            {
                GSampleBankInstance = Built;
            }
            GSampleBankReady.Store(true);
            return GSampleBankInstance.ToSharedRef();
        }
    }

    TSharedRef<const FSampleBank, ESPMode::ThreadSafe> Built = TourAudio::BuildSampleBank();
    {
        FScopeLock Lock(&GSampleBankLock);
        if (!GSampleBankInstance.IsValid())
        {
            GSampleBankInstance = Built;
        }
        GSampleBankStarted = true;
        GSampleBankReady.Store(true);
        return GSampleBankInstance.ToSharedRef();
    }
}
}
