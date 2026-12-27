#pragma once

#include "CoreMinimal.h"
#include <atomic>
#include <type_traits>

// Step 11B Track 2: Lock-free SPSC seqlock bridging the 960 Hz Chaos physics
// callback (producer) to the dedicated 400 Hz DirectInput8 FFB thread (consumer).
// Zero mutexes, zero heap allocations, deterministic under mock sinks.
namespace TourFfbConstants
{
    // [Real] Hardware L1 cache-line alignment (bytes) on x86-64 / ARM64 to
    // keep the 64-byte POD snapshot within a single cache line without false sharing.
    inline constexpr size_t CacheLineBytes = 64; // bytes

    // [Real] Real FIA GT3 peak steady-state steering-wheel rim torque (N*m,
    // Huracan GT3 EVO2 10-18 N*m cornering effort; matches TourSteering::DefaultFfbPeakTorqueNm).
    inline constexpr double DefaultFfbPeakTorqueNm = 18.0; // N*m

    // [Tuned] Default master FFB gain multiplier (dimensionless, UI range [0.0, 1.5]).
    inline constexpr float DefaultFfbGain = 1.0f; // dimensionless

    // [Tuned] Default local velocity damping blend on the 400 Hz FFB worker
    // (dimensionless, UI range [0.0, 1.0]) to tame direct-drive oscillation.
    inline constexpr float DefaultFfbDamping = 0.15f; // dimensionless

    // [Tuned] Wait-free bounded retry limit on consumer ReadLatest before
    // falling back to the previously read snapshot (dimensionless count).
    inline constexpr int32 SeqlockMaxRetries = 8; // retries

    // [Tuned] Wave 2A hard safety ceiling on signed collision rim shock torque (N*m).
    // Capped at 10.0 N*m (~55.6% of 18 N*m GT3 peak before soft tanh saturation) so
    // heavy wall/car impacts feel authoritative without unsafe direct-drive wrist snaps.
    inline constexpr double CollisionTorqueMaxNm = 10.0; // N*m

    // [Tuned] Wave 2A exponential decay time constant for collision rim shock (s, 55 ms)
    // per Item 251 Wave 2A RFC.
    inline constexpr double CollisionDecayTauS = 0.055; // s
}

struct alignas(TourFfbConstants::CacheLineBytes) FTourFfbSnapshot
{
    double TimestampS = 0.0;                                           // s, FPlatformTime::Seconds() when published
    double SteeringWheelTorqueNm = 0.0;                                // N*m, signed rim torque (+ = right)
    double FfbPeakTorqueNm = TourFfbConstants::DefaultFfbPeakTorqueNm; // N*m, full-scale reference torque
    double KerbImpulseNm = 0.0;                                        // N*m, signed transient kerb kickback
    double AbsPulseNm = 0.0;                                           // N*m, signed ABS hydraulic pulse overlay
    double SpeedMps = 0.0;                                             // m/s, vehicle ground speed
    float Gain = TourFfbConstants::DefaultFfbGain;                     // dimensionless [0.0, 1.5]
    float Damping = TourFfbConstants::DefaultFfbDamping;               // dimensionless [0.0, 1.0]
    float CollisionTorqueNm = 0.0f;                                    // N*m, signed safety-clamped collision rim shock (+ = right, tau=55 ms)
    uint8 bActive = 0;                                                 // 0 = paused/menu/unfocused -> force 0
    uint8 bInvert = 0;                                                 // 1 = invert constant-force polarity
    uint16 Reserved = 0;                                               // explicit alignment padding (zero hidden padding bytes)
};

static_assert(std::is_trivially_copyable_v<FTourFfbSnapshot>,
    "FTourFfbSnapshot must be trivially copyable POD for lock-free seqlock transport.");
static_assert(alignof(FTourFfbSnapshot) == TourFfbConstants::CacheLineBytes,
    "FTourFfbSnapshot must be 64-byte cache-line aligned.");
static_assert(sizeof(FTourFfbSnapshot) == TourFfbConstants::CacheLineBytes,
    "FTourFfbSnapshot must fit cleanly within one 64-byte cache line.");

class alignas(TourFfbConstants::CacheLineBytes) FTourFfbChannel
{
public:
    static constexpr size_t WordCount = sizeof(FTourFfbSnapshot) / sizeof(uint64);
    static_assert(sizeof(FTourFfbSnapshot) % sizeof(uint64) == 0,
        "FTourFfbSnapshot size must be a multiple of 8 bytes.");

    FTourFfbChannel() noexcept
    {
        for (size_t Index = 0; Index < WordCount; ++Index)
        {
            PayloadWords[Index].store(0ull, std::memory_order_relaxed);
        }
    }

    // Wait-free single-producer publish (<15 ns on Chaos 960 Hz physics thread).
    // Uses atomic word stores so concurrent readers never incur C++ data-race UB.
    void Publish(const FTourFfbSnapshot& In) noexcept
    {
        const uint64 S = Seq.load(std::memory_order_relaxed);
        Seq.store(S + 1ull, std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_release); // orders odd seq before payload writes

        uint64 Raw[WordCount];
        FMemory::Memcpy(Raw, &In, sizeof(FTourFfbSnapshot));
        for (size_t Index = 0; Index < WordCount; ++Index)
        {
            PayloadWords[Index].store(Raw[Index], std::memory_order_relaxed);
        }

        Seq.store(S + 2ull, std::memory_order_release); // orders payload writes before even seq
    }

    // Wait-free bounded-retry single-consumer read for the 400 Hz FFB worker.
    // Returns false if nothing has been published yet or all retries saw a concurrent write.
    bool ReadLatest(FTourFfbSnapshot& Out) const noexcept
    {
        for (int32 Retry = 0; Retry < TourFfbConstants::SeqlockMaxRetries; ++Retry)
        {
            const uint64 S1 = Seq.load(std::memory_order_acquire);
            if ((S1 & 1ull) != 0ull)
            {
                continue;
            }
            if (S1 == 0ull)
            {
                return false;
            }

            uint64 Raw[WordCount];
            for (size_t Index = 0; Index < WordCount; ++Index)
            {
                Raw[Index] = PayloadWords[Index].load(std::memory_order_relaxed);
            }

            std::atomic_thread_fence(std::memory_order_acquire); // orders payload reads before S2 check
            const uint64 S2 = Seq.load(std::memory_order_relaxed);
            if (S1 == S2)
            {
                FMemory::Memcpy(&Out, Raw, sizeof(FTourFfbSnapshot));
                return true;
            }
        }
        return false;
    }

    void Reset() noexcept
    {
        FTourFfbSnapshot Zero{};
        Publish(Zero);
    }

    uint64 GetSequence() const noexcept
    {
        return Seq.load(std::memory_order_acquire);
    }

private:
    alignas(TourFfbConstants::CacheLineBytes) std::atomic<uint64> Seq{0ull};
    alignas(TourFfbConstants::CacheLineBytes) std::atomic<uint64> PayloadWords[WordCount];
};

// Abstract constant-force hardware/mock sink driven by the 400 Hz FTourFfbWorker.
class ITourFfbSink
{
public:
    virtual ~ITourFfbSink() = default;
    virtual bool IsConnected() const = 0;
    // NormalizedForce in [-1.0, +1.0]; returns false if the device was lost/unplugged.
    virtual bool SetConstantForce(double NormalizedForce) = 0;
    // Optional: steering-wheel angular velocity (rad/s) for high-rate local damping.
    virtual double GetWheelAngularVelocityRadS() const { return 0.0; }
};
