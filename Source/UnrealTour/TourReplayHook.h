#pragma once

#include "CoreMinimal.h"
#include "TourFinishSequence.h"

struct FTourTvDirectorSnapshot;

// Future Replay Recording Hook (Owner-Approved Option C):
// Zero-allocation, zero-overhead read-only event & pose ring buffer contract wired into
// post-finish crossing transitions so a future Replay system can subscribe with zero refactoring.
namespace TourReplay
{
    enum class EFinishReplayEventKind : uint8
    {
        None = 0,
        Crossing = 1,
        PhaseChanged = 2,
        FastForwardSkipped = 3,
        ManualCooldownTriggered = 4,
        ResultsOpened = 5,
        SessionReset = 6
    };

    struct FFinishReplayPoseSample
    {
        double TimestampS = 0.0;
        FVector PositionCm = FVector::ZeroVector;
        FRotator Rotation = FRotator::ZeroRotator;
        FVector VelocityMps = FVector::ZeroVector;
        double SpeedKph = 0.0;
        double EngineRpm = 0.0;
        int32 Gear = 0;
        float Throttle = 0.0f;
        float Brake = 0.0f;
        float SteerDeg = 0.0f;
        TourRace::EFinishPresentationPhase Phase = TourRace::EFinishPresentationPhase::Racing;
    };

    struct FFinishReplayEvent
    {
        double TimestampS = 0.0;
        EFinishReplayEventKind Kind = EFinishReplayEventKind::None;
        TourRace::EFinishPresentationPhase Phase = TourRace::EFinishPresentationPhase::Racing;
        int32 CarIndex = 0;
        int32 Rank = 1;
        double RawFinishTimeS = 0.0;
        double SpeedKph = 0.0;
    };

    // Fixed-capacity zero-heap POD ring buffer capturing finish crossing metadata,
    // phase transition markers, and vehicle pose/telemetry samples around finish crossing.
    struct FTourFinishReplaySnapshot
    {
        // 512 pose samples (~8.5 s @ 60 Hz) + 32 phase/crossing events with zero heap allocations.
        static constexpr int32 PoseCapacity = 512;
        static constexpr int32 PoseCapacityMask = PoseCapacity - 1;
        static constexpr int32 EventCapacity = 32;
        static constexpr int32 EventCapacityMask = EventCapacity - 1;

        TStaticArray<FFinishReplayPoseSample, PoseCapacity> Poses;
        int32 PoseHead = 0;
        int32 PoseCountValue = 0;

        TStaticArray<FFinishReplayEvent, EventCapacity> Events;
        int32 EventHead = 0;
        int32 EventCountValue = 0;

        bool bHasCrossing = false;
        double CrossingTimestampS = 0.0;
        double CrossingRawFinishTimeS = 0.0;
        int32 CrossingCarIndex = 0;
        int32 CrossingRank = 1;
        double CrossingSpeedKph = 0.0;

        void Reset()
        {
            PoseHead = 0;
            PoseCountValue = 0;
            EventHead = 0;
            EventCountValue = 0;
            bHasCrossing = false;
            CrossingTimestampS = 0.0;
            CrossingRawFinishTimeS = 0.0;
            CrossingCarIndex = 0;
            CrossingRank = 1;
            CrossingSpeedKph = 0.0;
        }

        int32 PoseCount() const { return PoseCountValue; }
        int32 EventCount() const { return EventCountValue; }

        const FFinishReplayPoseSample& GetPose(int32 LogicalIndex) const
        {
            const int32 Base = (PoseCountValue < PoseCapacity) ? 0 : PoseHead;
            return Poses[(Base + LogicalIndex) & PoseCapacityMask];
        }

        const FFinishReplayEvent& GetEvent(int32 LogicalIndex) const
        {
            const int32 Base = (EventCountValue < EventCapacity) ? 0 : EventHead;
            return Events[(Base + LogicalIndex) & EventCapacityMask];
        }

        void RecordPose(const FFinishReplayPoseSample& Sample)
        {
            Poses[PoseHead] = Sample;
            PoseHead = (PoseHead + 1) & PoseCapacityMask;
            if (PoseCountValue < PoseCapacity)
            {
                ++PoseCountValue;
            }
        }

        void RecordEvent(const FFinishReplayEvent& Event)
        {
            Events[EventHead] = Event;
            EventHead = (EventHead + 1) & EventCapacityMask;
            if (EventCountValue < EventCapacity)
            {
                ++EventCountValue;
            }
            if (Event.Kind == EFinishReplayEventKind::Crossing)
            {
                bHasCrossing = true;
                CrossingTimestampS = Event.TimestampS;
                CrossingRawFinishTimeS = Event.RawFinishTimeS;
                CrossingCarIndex = Event.CarIndex;
                CrossingRank = Event.Rank;
                CrossingSpeedKph = Event.SpeedKph;
            }
        }
    };

    // Optional read-only subscriber interface for a future Replay system.
    // Zero runtime cost when no subscriber is registered (simple null pointer check).
    class ITourReplayFinishHook
    {
    public:
        virtual ~ITourReplayFinishHook() = default;
        virtual void OnFinishReplayEvent(const FFinishReplayEvent& Event, const FTourFinishReplaySnapshot& Snapshot) = 0;
        virtual void OnFinishReplayPose(const FFinishReplayPoseSample& Sample) = 0;
    };

    // Optional read-only subscriber interface for TV Broadcast Director snapshots (Item 366 Wave 2).
    // Zero heap allocation per tick; zero runtime cost when no subscriber is registered.
    class ITourReplayTvDirectorHook
    {
    public:
        virtual ~ITourReplayTvDirectorHook() = default;
        virtual void OnTvDirectorSnapshot(const FTourTvDirectorSnapshot& Snapshot) = 0;
    };
}
