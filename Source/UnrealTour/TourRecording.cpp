#include "TourMode.h"
#include "Audio/TourAudioCollision.h"
#include "Audio/TourAudioComponent.h"
#include "Audio/TourAudioSpatial.h"
#include "Track/CircuitCollisions.h"
#include "Vehicle/Physics/TourPhysicsCore.h"
#include "Vehicle/Physics/TourSuspensionGeometry.h"
#include "Vehicle/Physics/TourAero.h"
#include "Vehicle/Physics/TourCollisionModel.h"
#include "Vehicle/Physics/TourSurface.h"
#include "Vehicle/Physics/TourContactSim.h"
#include "Components/BoxComponent.h"
#include "HAL/FileManager.h"
#include "Misc/CommandLine.h"
#include "UnrealClient.h"

void ATourDriver::NotifyHit(UPrimitiveComponent* MyComp, AActor* Other, UPrimitiveComponent* OtherComp,
    bool bSelfMoved, FVector Location, FVector Normal, FVector Impulse, const FHitResult& Hit)
{
    Super::NotifyHit(MyComp,Other,OtherComp,bSelfMoved,Location,Normal,Impulse,Hit);
    if (!FMath::IsFinite(Normal.X) || !FMath::IsFinite(Normal.Y) || !FMath::IsFinite(Normal.Z) ||
        !FMath::IsFinite(Impulse.X) || !FMath::IsFinite(Impulse.Y) || !FMath::IsFinite(Impulse.Z))
        return;
    const bool bSolidBarrier = TourTrackCollision::IsSolidBarrier(OtherComp);
    const bool bKnockableProp = TourTrackCollision::IsKnockableProp(OtherComp);
    const bool bIsChassisComp = (MyComp == Chassis || (ChassisCollider && MyComp == ChassisCollider));
    const double WorldNowSec = GetWorld() ? GetWorld()->GetTimeSeconds() : Time;
    if (ManualLog.File && bIsChassisComp && bSolidBarrier)
    {
        // Collapse a continuous scrape into one incident.
        if (Time-ManualLog.LastContact>.25)
        {
            ++ManualLog.Hits;
            ManualLog.Impact=Hit.ImpactPoint;
            RecordManual(TEXT("wall"));
        }
        ManualLog.LastContact=Time;
    }
    if (bIsChassisComp)
    {
        // Step 11B-1: capture chassis collision impulse DeltaV (m/s) for one-shot haptics.
        if (bSolidBarrier || Cast<ATourDriver>(Other))
        {
            const double BodyMassKg = FMath::Max(100., bUltra ? TireState.Profile.MassKg : 2435.);
            const double ImpactDeltaVMps = (Impulse.Size() * 0.01) / BodyMassKg;
            if (FMath::IsFinite(ImpactDeltaVMps) && ImpactDeltaVMps > 0.)
                PendingImpactDeltaVMps = FMath::Max(PendingImpactDeltaVMps, ImpactDeltaVMps);
        }
        if (ATourDriver* OtherCar = Cast<ATourDriver>(Other))
        {
            // Light door-to-door car contact safety: damp spurious vertical/roll/pitch
            // impulse so Chaos rigid-body box corners never launch or flip a car.
            if (Chassis && Chassis->IsSimulatingPhysics())
            {
                FVector Vel = Chassis->GetPhysicsLinearVelocity();
                if (FMath::IsFinite(Vel.X) && FMath::IsFinite(Vel.Y) && FMath::IsFinite(Vel.Z) &&
                    FMath::Abs(Vel.Z) > 80.f)
                {
                    Vel.Z = FMath::Clamp(Vel.Z, -80.f, 80.f);
                    Chassis->SetPhysicsLinearVelocity(Vel);
                }
                FVector AngVel = Chassis->GetPhysicsAngularVelocityInRadians();
                if (FMath::IsFinite(AngVel.X) && FMath::IsFinite(AngVel.Y) && FMath::IsFinite(AngVel.Z) &&
                    (FMath::Abs(AngVel.X) > 0.8f || FMath::Abs(AngVel.Y) > 0.8f))
                {
                    AngVel.X = FMath::Clamp(AngVel.X, -0.8f, 0.8f);
                    AngVel.Y = FMath::Clamp(AngVel.Y, -0.8f, 0.8f);
                    Chassis->SetPhysicsAngularVelocityInRadians(AngVel);
                }
            }
            if (Time - LastCarContactTime > 0.35)
            {
                ++CarContacts;
                LastCarContactTime = Time;
                const FVector DeltaVel = (Chassis && OtherCar->Chassis)
                    ? (Chassis->GetPhysicsLinearVelocity() - OtherCar->Chassis->GetPhysicsLinearVelocity())
                    : FVector::ZeroVector;
                const double RelSpeedMps = (FMath::IsFinite(DeltaVel.X) && FMath::IsFinite(DeltaVel.Y) && FMath::IsFinite(DeltaVel.Z))
                    ? (DeltaVel.Size() * .01) : 0.;
                if (RelSpeedMps > 12.0) ++SevereCarCollisions;
                UE_LOG(LogTemp, Display, TEXT("TOUR RACE car contact %s <-> %s rel=%.2f m/s at %.2f s"),
                    *DriverIdentity.ShortCode, *OtherCar->DriverIdentity.ShortCode, RelSpeedMps, Time);
            }
            // Spatialized car-to-car impact & continuous door-rub audio:
            // ContactSim cars consume authoritative PT FTourCollisionEvent in TourModeAudio::PublishFocusedAudio()
            // (zero single-substep Impulse/m noise). Non-ContactSim fallback shares the exact Wave 2C thresholds.
            const bool bUsePtCollisionAudio = ContactSim.IsValid() && OtherCar->ContactSim.IsValid();
            if (!bUsePtCollisionAudio && this < OtherCar && Chassis && OtherCar->Chassis)
            {
                const FVector RelVelMps = (Chassis->GetPhysicsLinearVelocity() - OtherCar->Chassis->GetPhysicsLinearVelocity()) * .01;
                const FVector N = Normal.GetSafeNormal();
                if (N.SizeSquared() > 1.e-8 && FMath::IsFinite(RelVelMps.X) && FMath::IsFinite(RelVelMps.Y) && FMath::IsFinite(RelVelMps.Z))
                {
                    ATourDriver* AudioHost = SessionOwner ? SessionOwner.Get() : this;
                    const FVector ImpactLoc = FMath::IsFinite(Hit.ImpactPoint.X) && FMath::IsFinite(Hit.ImpactPoint.Y) && FMath::IsFinite(Hit.ImpactPoint.Z)
                        ? FVector(Hit.ImpactPoint) : Location;
                    FTourCollisionEvent FallbackEv;
                    FallbackEv.bValid = true;
                    FallbackEv.Material = static_cast<uint8>(TourCollisionModel::ECollisionSurface::CarChassis);
                    FallbackEv.ClosingVnMps = FMath::Abs(RelVelMps | N);
                    FallbackEv.TangentialVtMps = (RelVelMps - N * (RelVelMps | N)).Size();
                    FallbackEv.LocalPointM = GetActorQuat().UnrotateVector((ImpactLoc - GetActorLocation()) * 0.01);

                    const bool bDoorRubWasFresh = (AudioHost && AudioHost->DriveSound)
                        ? AudioHost->DriveSound->IsScrapeChannelFresh(
                            TourSound::EScrapeChannel::DoorRub, WorldNowSec, TourAudio::ScrapeFreshWindowSec)
                        : false;
                    const TourAudio::FCollisionAudioDecision Decision =
                        TourAudio::EvaluateCollisionAudio(FallbackEv, float(Vehicle().MassKg), bDoorRubWasFresh);

                    if (AudioHost && AudioHost->DriveSound && Decision.bTriggerScrape)
                    {
                        const ATourDriver* Focus = AudioHost->GetFocusedCar();
                        const FVector FocusPos = Focus ? Focus->GetActorLocation() : AudioHost->GetActorLocation();
                        FVector ListenerPos, ListenerVelMps;
                        FRotator ListenerRot;
                        AudioHost->ComputeAudioListener(ListenerPos, ListenerRot, ListenerVelMps);
                        const TourAudio::FDualAnchorGeometry Geom = TourAudio::FSpatializer::ComputeDualAnchorGeometry(
                            ImpactLoc, FVector::ZeroVector, FVector::ForwardVector,
                            FocusPos, ListenerPos, ListenerRot, ListenerVelMps);
                        if (FMath::IsFinite(Geom.DistanceM) && Geom.DistanceM <= TourAudio::FSpatializer::EventCullEndM)
                        {
                            AudioHost->DriveSound->ReportScrapeContact(
                                Decision.ScrapeChannel, Decision.Material,
                                Decision.ScrapeIntensity, Decision.ScrapeSpeedMps,
                                Geom.Pan, Geom.DistanceM, WorldNowSec);
                        }
                    }

                    if (AudioHost && Decision.bTriggerOneShot &&
                        (Time - LastImpactAudioTime) > TourAudio::CarCarImpactCooldownSec)
                    {
                        AudioHost->TriggerImpactAudio(
                            ImpactLoc, Decision.Material, Decision.OneShotIntensity, Decision.OneShotScrape);
                        LastImpactAudioTime = Time;
                    }
                }
            }
        }
        else if (bAutoDrive && !bKnockableProp)
        {
            ++Collisions;
            UE_LOG(LogTemp,Warning,TEXT("TOUR AI chassis hit %s at %.3f s"),*GetNameSafe(OtherComp),Time);
        }
        // Knockable FIA braking boards, traffic cones & lightweight trackside props:
        // Gate on relative velocity (not DeltaV, since 3.5 kg props impart near-zero DeltaV to a 1400 kg car).
        if (bKnockableProp && Chassis)
        {
            const FVector CarVelMps = Chassis->GetPhysicsLinearVelocity() * .01;
            const FVector PropVelMps = OtherComp ? (OtherComp->GetPhysicsLinearVelocity() * .01) : FVector::ZeroVector;
            const FVector RelVelMps = CarVelMps - PropVelMps;
            if (FMath::IsFinite(RelVelMps.X) && FMath::IsFinite(RelVelMps.Y) && FMath::IsFinite(RelVelMps.Z))
            {
                const double RelSpeedMps = RelVelMps.Size();
                ATourDriver* AudioHost = SessionOwner ? SessionOwner.Get() : this;
                if (RelSpeedMps > 2.0 && AudioHost && AudioHost->DriveSound)
                {
                    const FVector ImpactLoc = FMath::IsFinite(Hit.ImpactPoint.X) && FMath::IsFinite(Hit.ImpactPoint.Y) && FMath::IsFinite(Hit.ImpactPoint.Z)
                        ? FVector(Hit.ImpactPoint) : Location;
                    const ATourDriver* Focus = AudioHost->GetFocusedCar();
                    const FVector FocusPos = Focus ? Focus->GetActorLocation() : AudioHost->GetActorLocation();
                    FVector ListenerPos, ListenerVelMps;
                    FRotator ListenerRot;
                    AudioHost->ComputeAudioListener(ListenerPos, ListenerRot, ListenerVelMps);
                    const TourAudio::FDualAnchorGeometry Geom = TourAudio::FSpatializer::ComputeDualAnchorGeometry(
                        ImpactLoc, FVector::ZeroVector, FVector::ForwardVector,
                        FocusPos, ListenerPos, ListenerRot, ListenerVelMps);
                    if (FMath::IsFinite(Geom.DistanceM) && Geom.DistanceM <= TourAudio::FSpatializer::EventCullEndM)
                    {
                        TourSound::FPropImpactEvent PropEv;
                        PropEv.Material = TourAudio::ClassifyPropMaterial(OtherComp);
                        PropEv.Intensity = float(FMath::Clamp((RelSpeedMps - 2.0) / 38.0, 0.22, 1.0));
                        PropEv.Pan = Geom.Pan;
                        PropEv.DistanceM = Geom.DistanceM;
                        AudioHost->DriveSound->TryTriggerPropImpact(PropEv, WorldNowSec);
                    }
                }
            }
        }
        // Spatialized barrier collision impact & continuous LeftWall / RightWall scrape audio:
        // ContactSim cars on a registered Circuit consume authoritative PT FTourCollisionEvent
        // in TourModeAudio::PublishFocusedAudio(); keep non-ContactSim fallback on shared Wave 2C rules.
        const bool bUsePtBarrierAudio = ContactSim.IsValid() && IsValid(Circuit);
        if (!bUsePtBarrierAudio && bSolidBarrier && Chassis)
        {
            const double CarMass = FMath::Max(1., double(Chassis->GetMass()) > 100. ? double(Chassis->GetMass()) : TourUltra::FSpec::Mass);
            const FVector N = Normal.GetSafeNormal();
            const FVector DeltaVMps = Impulse / CarMass * .01;
            const FVector VelMps = Chassis->GetPhysicsLinearVelocity() * .01;
            if (N.SizeSquared() > 1.e-8 &&
                FMath::IsFinite(DeltaVMps.X) && FMath::IsFinite(DeltaVMps.Y) && FMath::IsFinite(DeltaVMps.Z) &&
                FMath::IsFinite(VelMps.X) && FMath::IsFinite(VelMps.Y) && FMath::IsFinite(VelMps.Z))
            {
                const TourSound::EImpactMaterial Mat = TourAudio::ClassifyBarrierMaterial(OtherComp);
                ATourDriver* AudioHost = SessionOwner ? SessionOwner.Get() : this;
                const FVector ImpactLoc = FMath::IsFinite(Hit.ImpactPoint.X) && FMath::IsFinite(Hit.ImpactPoint.Y) && FMath::IsFinite(Hit.ImpactPoint.Z)
                    ? FVector(Hit.ImpactPoint) : Location;

                FTourCollisionEvent FallbackEv;
                FallbackEv.bValid = true;
                FallbackEv.ClosingVnMps = FMath::Abs(DeltaVMps | N);
                FallbackEv.TangentialVtMps = (VelMps - N * (VelMps | N)).Size();
                FallbackEv.LocalPointM = GetActorQuat().UnrotateVector((ImpactLoc - GetActorLocation()) * 0.01);
                if (Mat == TourSound::EImpactMaterial::TyreBarrier)
                    FallbackEv.Material = static_cast<uint8>(TourCollisionModel::ECollisionSurface::TyreBarrier);
                else if (Mat == TourSound::EImpactMaterial::ConcreteWall)
                    FallbackEv.Material = static_cast<uint8>(TourCollisionModel::ECollisionSurface::ConcreteWall);
                else
                    FallbackEv.Material = static_cast<uint8>(TourCollisionModel::ECollisionSurface::ArmcoBarrier);

                const TourSound::EScrapeChannel SideChan = (FallbackEv.LocalPointM.Y >= 0.0)
                    ? TourSound::EScrapeChannel::RightWall
                    : TourSound::EScrapeChannel::LeftWall;
                const bool bWallScrapeWasFresh = (AudioHost && AudioHost->DriveSound)
                    ? AudioHost->DriveSound->IsScrapeChannelFresh(
                        SideChan, WorldNowSec, TourAudio::ScrapeFreshWindowSec)
                    : false;
                const TourAudio::FCollisionAudioDecision Decision =
                    TourAudio::EvaluateCollisionAudio(FallbackEv, float(CarMass), bWallScrapeWasFresh);

                if (AudioHost && AudioHost->DriveSound && Decision.bTriggerScrape)
                {
                    const ATourDriver* Focus = AudioHost->GetFocusedCar();
                    const FVector FocusPos = Focus ? Focus->GetActorLocation() : AudioHost->GetActorLocation();
                    FVector ListenerPos, ListenerVelMps;
                    FRotator ListenerRot;
                    AudioHost->ComputeAudioListener(ListenerPos, ListenerRot, ListenerVelMps);
                    const TourAudio::FDualAnchorGeometry Geom = TourAudio::FSpatializer::ComputeDualAnchorGeometry(
                        ImpactLoc, FVector::ZeroVector, FVector::ForwardVector,
                        FocusPos, ListenerPos, ListenerRot, ListenerVelMps);
                    if (FMath::IsFinite(Geom.DistanceM) && Geom.DistanceM <= TourAudio::FSpatializer::EventCullEndM)
                    {
                        AudioHost->DriveSound->ReportScrapeContact(
                            Decision.ScrapeChannel, Decision.Material,
                            Decision.ScrapeIntensity, Decision.ScrapeSpeedMps,
                            Geom.Pan, Geom.DistanceM, WorldNowSec);
                    }
                }

                if (AudioHost && Decision.bTriggerOneShot &&
                    (Time - LastImpactAudioTime) > TourAudio::BarrierImpactCooldownSec)
                {
                    AudioHost->TriggerImpactAudio(
                        ImpactLoc, Decision.Material, Decision.OneShotIntensity, Decision.OneShotScrape);
                    LastImpactAudioTime = Time;
                }
            }
        }
    }
    // Wave 1A: Physics-Thread OnContactModification_Internal + OnPostSolve_Internal in
    // FTourContactBatchCallback now owns all ContactSim barrier restitution, friction,
    // horizontal normal flattening, CG-height contact pull, rotational compliance, and
    // vertical/roll stability bounds (retiring the legacy post-hoc Game-Thread ReflectBarrier
    // velocity overwrite). Keep a bounded stability fallback strictly for non-ContactSim cars,
    // properly gated on bIsChassisComp (fixing the welded GT3 ChassisCollider bypass).
    if (bIsChassisComp && bSolidBarrier && !ContactSim.IsValid() && Chassis && Chassis->IsSimulatingPhysics())
    {
        FVector VelCmS = Chassis->GetPhysicsLinearVelocity();
        FVector AngVelRadS = Chassis->GetPhysicsAngularVelocityInRadians();
        if (TourCollisionModel::ApplyPostSolveStabilityEnvelope(VelCmS, AngVelRadS, GetActorQuat(), /*bHasBarrierContact=*/true))
        {
            Chassis->SetPhysicsLinearVelocity(VelCmS);
            Chassis->SetPhysicsAngularVelocityInRadians(AngVelRadS);
        }
    }
}

void ATourDriver::StartRecording()
{
    Chassis->SetNotifyRigidBodyCollision(true);
    const TCHAR* Args=FCommandLine::Get();
    if (!FParse::Value(Args,TEXT("TourOutput="),AutoOutput,false)) return;
    FPaths::NormalizeDirectoryName(AutoOutput);
    FString Stations;
    if (FParse::Value(Args,TEXT("TourShots="),Stations,false))
    {
        TArray<FString> Parts;
        Stations.ParseIntoArray(Parts,TEXT(","));
        for (const auto& Part : Parts) CaptureStations.Add(FCString::Atoi(*Part));
        CaptureStations.Sort();
    }

    Telemetry.Reset(IFileManager::Get().CreateFileWriter(*(AutoOutput/TEXT("telemetry.csv")),FILEWRITE_AllowRead));
    if (!Telemetry)
    {
        UE_LOG(LogTemp,Error,TEXT("TOUR AI FAIL cannot create telemetry in %s"),*AutoOutput);
        FPlatformMisc::RequestExitWithStatus(false,1);
        return;
    }
    FString Header=TEXT("time_s,dt_ms,wall_ms,lap,station_m,offset_m,x_m,y_m,yaw_deg,yaw_rate_deg_s,")
        TEXT("target_kph,speed_kph,throttle,brake,steer,front_deg,contacts,peak_abs_slip_deg,")
        TEXT("lap_valid,completed,last_lap_s,max_error_m,max_kph,contact_loss_frames,chassis_hits,recovery_required,capture_m")
        TEXT(",pitch_deg,roll_deg,body_slip_deg");
    for (const TCHAR* Name : {TEXT("fl"),TEXT("fr"),TEXT("rl"),TEXT("rr")})
        for (const TCHAR* Field : {TEXT("load_N"),TEXT("travel_m"),TEXT("spring_N"),TEXT("damper_N"),
            TEXT("arb_N"),TEXT("bump_N"),TEXT("fx_N"),TEXT("fy_N"),TEXT("grip_N")})
            Header+=FString::Printf(TEXT(",%s_%s"),Name,Field);
    Header+=TEXT(",solver_substeps,state_hash");
    for (const TCHAR* Name : {TEXT("fl"),TEXT("fr"),TEXT("rl"),TEXT("rr")})
        for (const TCHAR* Field : {TEXT("tire_temp_C"),TEXT("tire_carcass_C"),TEXT("tire_wear_pct"),
            TEXT("tire_grain_pct"),TEXT("mu_scale"),TEXT("relax_alpha_deg"),TEXT("relax_kappa"),
            TEXT("align_torque_Nm")})
            Header+=FString::Printf(TEXT(",%s_%s"),Name,Field);
    Header+=TEXT(",gear,shift_cut,launch_scale,diff_mode\n");
    {
        const int32 NewlinePos=Header.Find(TEXT("\n"));
        FString Extra;
        for (const TCHAR* Name : {TEXT("fl"),TEXT("fr"),TEXT("rl"),TEXT("rr")})
            Extra+=FString::Printf(TEXT(",%s_camber_deg,%s_toe_deg"),Name,Name);
        for (const TCHAR* Name : {TEXT("fl"),TEXT("fr"),TEXT("rl"),TEXT("rr")})
            Extra+=FString::Printf(TEXT(",%s_brake_disc_C,%s_brake_fade,%s_abs_active"),Name,Name,Name);
        Extra+=TEXT(",aero_drag_N,aero_front_N,aero_rear_N,aero_cop_m");
        Extra+=TEXT(",assist_tc_cut,assist_drive_cut,assist_esc_yaw_Nm,assist_launch_scale,assist_esc_active,assist_tc_active,aero_side_N,aero_yaw_Nm,steer_ffb,steer_torque_Nm,physics_mode");
        Extra+=TEXT(",loop_inner_ms,loop_clamped,loop_force_fwd_N,loop_force_right_N,loop_force_up_N,loop_torque_fwd_Nm,loop_torque_right_Nm,loop_torque_yaw_Nm,loop_tire_fx_N,loop_tire_fy_N,loop_normal_N,loop_aero_down_N,loop_aero_drag_N,loop_kerb_N,loop_floor_N,loop_gravity_N");
        Extra+=TEXT(",loop_force_lag_frames,loop_callback_dt_ms,loop_callbacks,loop_substeps_frame,loop_align_torque_Nm,loop_reset_epoch");
        for (const TCHAR* Name : {TEXT("fl"),TEXT("fr"),TEXT("rl"),TEXT("rr")})
            for (const TCHAR* Field : {TEXT("patch_samples"),TEXT("patch_supported"),TEXT("patch_coverage"),
                TEXT("patch_len_m"),TEXT("patch_sweep_m"),TEXT("patch_h_min_m"),TEXT("patch_h_max_m"),
                TEXT("surface"),TEXT("surface_kerb_frac"),TEXT("surface_grass_frac"),
                TEXT("contact_nx"),TEXT("contact_ny"),TEXT("contact_nz")})
                Extra+=FString::Printf(TEXT(",%s_%s"),Name,Field);
        Extra+=TEXT(",brake_eff_pedal,brake_assist,brake_ebd_front_share,regen_blend,brake_pad_fade_min,brake_disc_fade_min,brake_fluid_fade_min,brake_fluid_max_C,aero_brake_deploy,aero_brake_down_N,aero_brake_drag_N,brake_abs_active,brake_locked,brake_warning");
    for (const TCHAR* Name : {TEXT("fl"),TEXT("fr"),TEXT("rl"),TEXT("rr")})
        Extra+=FString::Printf(TEXT(",%s_brake_bar,%s_brake_torque_Nm,%s_brake_regen_Nm,%s_brake_surface_C,%s_brake_pad_C,%s_brake_caliper_C,%s_brake_fluid_C,%s_brake_pad_fade,%s_abs_duty,%s_abs_cycles"),Name,Name,Name,Name,Name,Name,Name,Name,Name,Name);
    for (const TCHAR* Name : {TEXT("fl"),TEXT("fr"),TEXT("rl"),TEXT("rr")})
        for (const TCHAR* Field : {TEXT("wheel_omega_rads"),TEXT("omega_slip_ratio"),TEXT("lockup"),
            TEXT("wheelspin"),TEXT("assist_tc_cut"),TEXT("assist_drive_cut"),TEXT("assist_esc_brake_Nm"),
            TEXT("assist_tv_brake_Nm"),TEXT("abs_target_slip"),TEXT("abs_slip"),TEXT("abs_scale"),
            TEXT("ebd_brake_delta_Nm"),TEXT("surface_wet_frac"),TEXT("surface_mu_scale"),TEXT("drive_torque_Nm")})
            Extra+=FString::Printf(TEXT(",%s_%s"),Name,Field);
    Extra+=TEXT(",abs_mode,abs_enabled,ebd_enabled,ebd_base_share,ebd_rear_share,ebd_front_delta_Nm,ebd_rear_delta_Nm,"
        "assist_mode,assist_tc_level,assist_tc_target_slip,assist_esc_level,assist_vector_level,assist_launch_level,"
        "assist_vector_Nm,assist_launch_active,assist_launch_stage,assist_launch_aborted,assist_yaw_target_rads,"
        "assist_yaw_error_rads,assist_sideslip_rad,assist_tc_events,assist_esc_events,assist_launch_runs,"
        "assist_launch_aborts,hud_abs_active,hud_ebd_active,hud_tc_active,hud_esc_active,hud_vector_active,"
        "hud_launch_active,hud_assist_warning");
        if (NewlinePos!=INDEX_NONE) Header=Header.Left(NewlinePos)+Extra+Header.Mid(NewlinePos);
    }
    FTCHARToUTF8 HeaderBytes(*Header);
    Telemetry->Serialize((void*)HeaderBytes.Get(),HeaderBytes.Length());
}

void ATourDriver::RecordFrame(float Dt, const TourDrive::FProjection& Road, int32 Contacts, double MaxSlip, bool NeedsReset,
    const TourUltra::FContact (&Patches)[4])
{
    const double Now=FPlatformTime::Seconds();
    const double WallMs=PreviousWallTime ? (Now-PreviousWallTime)*1000. : 0.;
    PreviousWallTime=Now;
    int32 Capture=-1;
    if (Lap.Count==0 && !CaptureStations.IsEmpty() && Road.Along>=100.*CaptureStations[0])
    {
        Capture=CaptureStations[0];
        CaptureStations.RemoveAt(0);
        FScreenshotRequest::RequestScreenshot(AutoOutput/FString::Printf(TEXT("station-%04dm.png"),Capture),false,false);
    }
    const FVector P=GetActorLocation();
    const double Offset=FVector2D::CrossProduct(Road.Tangent,FVector2D(P)-Road.Point);
    // State at the beginning of the step, followed by the controls driving that step.
    FString Row=FString::Printf(TEXT("%.6f,%.4f,%.4f,%d,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,")
        TEXT("%.3f,%.3f,%.5f,%.5f,%.5f,%.4f,%d,%.4f,%d,%d,%.5f,%.4f,%.3f,%d,%d,%d,%d"),
        Time-Dt,Dt*1000.,WallMs,Lap.Count+1,Road.Along*.01,Offset*.01,P.X*.01,P.Y*.01,
        GetActorRotation().Yaw,Chassis->GetPhysicsAngularVelocityInDegrees().Z,TargetSpeed,Speed,
        ThrottleInput,BrakeInput,SteeringInput,Steer,Contacts,FMath::RadiansToDegrees(MaxSlip),
        int32(Lap.bValid),Lap.Count,Lap.Last,MaxDeviation*.01,PeakSpeed,LostContactFrames,Collisions,int32(NeedsReset),Capture);
    const FVector Velocity=Chassis->GetPhysicsLinearVelocity()*.01;
    const FVector Forward=GetActorForwardVector(), Right=GetActorRightVector();
    const double U=Velocity|Forward, Side=Velocity|Right;
    const double BodySlip=U>.5 ? FMath::RadiansToDegrees(FMath::Atan2(Side,U)) : 0.;
    const FRotator Rot=GetActorRotation();
    Row+=FString::Printf(TEXT(",%.3f,%.3f,%.3f"),Rot.Pitch,Rot.Roll,BodySlip);
    for (int32 I=0; I<4; ++I)
    {
        const auto& C=Patches[I];
        const auto& T=Powertrain.Wheel[I];
        Row+=FString::Printf(TEXT(",%.1f,%.5f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f"),
            C.LoadN,C.TravelM,C.SpringN,C.DamperN,C.ArbN,C.BumpStopN,T.LongitudinalN(),T.LateralN,T.GripN);
    }
    const uint64 StateHash=TourPhysics::HashBody(Time-Dt,P*.01,Velocity,GetActorQuat(),Steer);
    Row+=FString::Printf(TEXT(",%d,%llu"),SolverSubsteps,(unsigned long long)StateHash);
    for (int32 I=0; I<4; ++I)
    {
        const auto& T=Powertrain.Wheel[I];
        Row+=FString::Printf(TEXT(",%.3f,%.3f,%.4f,%.4f,%.5f,%.4f,%.5f,%.4f"),
            T.TempC,T.CarcassC,T.Wear*100.,T.Grain*100.,T.MuScale,
            FMath::RadiansToDegrees(T.RelaxAlphaRad),T.RelaxKappa,T.AlignTorqueNm);
    }
    Row+=FString::Printf(TEXT(",%d,%.4f,%.4f,%d"),Powertrain.Gear,Powertrain.ShiftCut,Powertrain.LaunchScale,Powertrain.DiffMode);
    static const TourSuspension::FVehicleGeometry Geometry=TourSuspension::FVehicleGeometry::MakeSU7();
    for (int32 I=0; I<4; ++I)
    {
        const auto K=Geometry.Kinematics(I,Patches[I].TravelM);
        Row+=FString::Printf(TEXT(",%.4f,%.4f"),FMath::RadiansToDegrees(K.CamberRad),
            FMath::RadiansToDegrees(K.ToeRad));
    }
    for (int32 I=0; I<4; ++I)
    {
        const auto& TireW=Powertrain.Wheel[I];
        Row+=FString::Printf(TEXT(",%.2f,%.4f,%d"),TireW.DiscTempC,TireW.BrakeFade,int32(TireW.bAbsActive));
    }
    Row+=FString::Printf(TEXT(",%.3f,%.3f,%.3f,%.4f"),Powertrain.DragN,
        Powertrain.AeroWheelDownN[0]+Powertrain.AeroWheelDownN[1],
        Powertrain.AeroWheelDownN[2]+Powertrain.AeroWheelDownN[3],Powertrain.AeroCopFromFrontM);
    Row+=FString::Printf(TEXT(",%.5f,%.5f,%.2f,%.3f,%d,%d,%.3f,%.3f,%.5f,%.4f,%d"),
        Powertrain.AssistTcCut,Powertrain.AssistDriveCut,Powertrain.AssistEscYawMomentNm,
        Powertrain.AssistLaunchScale,int32(Powertrain.bAssistEscActive),int32(Powertrain.bAssistTcActive),
        Powertrain.AeroSideN,Powertrain.AeroYawMomentNm,FfbNormalized,SteeringWheelTorqueNm,
        bPhysicsCompat?0:1);
    {
        const FQuat Q=GetActorQuat();
        const bool bScheduled=ContactSim.IsValid();
        const TourContact::FForceLedger L=bScheduled ? ContactSim->Ledger :
            TourLoopTelemetry::EstimateStraightLedger(Q,Powertrain,Patches);
        const double InnerMs=bScheduled ? ContactSim->InnerStepMs : Dt*1000.;
        const bool bClamped=bScheduled ? ContactSim->bSolverClamped : false;
        const int32 Lag=bScheduled ? 1 : 0;
        const double CallbackMs=bScheduled ? ContactSim->CallbackDtMs : Dt*1000.;
        const int32 Callbacks=bScheduled ? ContactSim->CallbacksLast : 1;
        const int32 SubstepsFrame=bScheduled ? ContactSim->SubstepsFrame : 1;
        const uint64 Epoch=bScheduled ? ContactSim->Epoch : 0;
        const auto LV=TourLoopTelemetry::FromLedger(L,InnerMs,bClamped,Q,Lag,CallbackMs,Callbacks,SubstepsFrame,Epoch);
        Row+=FString::Printf(TEXT(",%.4f,%d,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f"),
            LV.InnerMs,LV.Clamped,LV.ForceFwd,LV.ForceRight,LV.ForceUp,LV.TorqueFwd,LV.TorqueRight,
            LV.TorqueYaw,LV.TireFx,LV.TireFy,LV.Normal,LV.AeroDown,LV.AeroDrag,LV.Kerb,LV.Floor,LV.Gravity);
        Row+=FString::Printf(TEXT(",%d,%.4f,%d,%d,%.3f,%llu"),LV.ForceLagFrames,LV.CallbackDtMs,
            LV.Callbacks,LV.SubstepsFrame,LV.AlignTorque,(unsigned long long)LV.Epoch);
        for (int32 I=0; I<4; ++I)
        {
            TourContact::FContactPatchInfo PatchRow;
            if (bScheduled) PatchRow=ContactSim->PatchInfo[I];
            else
            {
                PatchRow.Samples=1;
                PatchRow.SamplesSupported=Patches[I].LoadN>0. ? 1. : 0.;
                PatchRow.Coverage=PatchRow.SamplesSupported>0. ? 1. : 0.;
                PatchRow.NormalZ=1.;
                PatchRow.SurfaceKind=Patches[I].SurfaceKind;
                PatchRow.KerbFraction=Patches[I].SurfaceKind==2 ? 1. : 0.;
                PatchRow.GrassFraction=Patches[I].SurfaceKind==3 ? 1. : 0.;
            }
            Row+=FString::Printf(TEXT(",%.2f,%.2f,%.4f,%.4f,%.4f,%.4f,%.4f,%d,%.4f,%.4f,%.5f,%.5f,%.5f"),
                PatchRow.Samples,PatchRow.SamplesSupported,PatchRow.Coverage,PatchRow.LenM,PatchRow.SweepM,
                PatchRow.HeightMinM,PatchRow.HeightMaxM,PatchRow.SurfaceKind,PatchRow.KerbFraction,
                PatchRow.GrassFraction,PatchRow.NormalX,PatchRow.NormalY,PatchRow.NormalZ);
        }
    }
    Row+=FString::Printf(TEXT(",%.5f,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.2f,%.4f,%.3f,%.3f,%d,%d,%d"),
        Powertrain.BrakeEffectivePedal,int32(Powertrain.bBrakeAssistActive),Powertrain.BrakeEbdFrontShare,
        Powertrain.RegenBlendScale,Powertrain.BrakePadFadeMin,Powertrain.BrakeDiscFadeMin,
        Powertrain.BrakeFluidFadeMin,Powertrain.BrakeFluidMaxC,Powertrain.AeroBrakeDeploy,
        Powertrain.AeroBrakeExtraDownN,Powertrain.AeroBrakeExtraDragN,int32(Powertrain.bBrakeAbsActive),
        int32(Powertrain.bBrakeLocked),int32(Powertrain.bBrakeWarning));
    for (int32 I=0; I<4; ++I)
    {
        const auto& T=Powertrain.Wheel[I];
        Row+=FString::Printf(TEXT(",%.2f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.4f,%.4f,%d"),
            T.BrakePressureBar,T.BrakeTotalTorqueNm,T.BrakeRegenTorqueNm,T.BrakeDiscSurfaceC,
            T.BrakePadC,T.BrakeCaliperC,T.BrakeFluidC,T.BrakePadFade,T.BrakeAbsDuty,T.BrakeAbsCycles);
    }
    for (int32 I=0; I<4; ++I)
    {
        const auto& AW=Powertrain.Wheel[I];
        Row+=FString::Printf(TEXT(",%.4f,%.4f,%d,%d,%.4f,%.4f,%.2f,%.2f,%.4f,%.4f,%.4f,%.2f,%.4f,%.4f,%.2f"),
            AW.WheelOmegaRad,AW.WheelSlipMeasured,int32(AW.bWheelLocked),int32(AW.bWheelSpinning),
            AW.TcCutPerWheel,AW.DriveCutPerWheel,AW.EscBrakeDeltaNm,AW.TvBrakeDeltaNm,AW.AbsTargetSlip,
            AW.AbsSlip,AW.AbsScale,AW.EbdDeltaNm,Patches[I].Wetness,AW.SurfaceMuScale,AW.WheelDriveTorqueRequestNm);
    }
    const double EbdFrontDelta=Powertrain.Wheel[0].EbdDeltaNm+Powertrain.Wheel[1].EbdDeltaNm;
    const double EbdRearDelta=Powertrain.Wheel[2].EbdDeltaNm+Powertrain.Wheel[3].EbdDeltaNm;
    const int32 HudEbd=(Powertrain.bEbdEnabled&&Powertrain.BrakeInput>.05&&
        FMath::Abs(Powertrain.BrakeEbdFrontShare-Powertrain.EbdBaseShare)>.002)?1:0;
    Row+=FString::Printf(TEXT(",%d,%d,%d,%.4f,%.4f,%.2f,%.2f,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.2f,%d,%d,%d,"
        "%.4f,%.4f,%.4f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d"),
        Powertrain.AbsMode,int32(Powertrain.AbsMode!=0),int32(Powertrain.bEbdEnabled),Powertrain.EbdBaseShare,
        1.-Powertrain.BrakeEbdFrontShare,EbdFrontDelta,EbdRearDelta,Powertrain.AssistMode,
        Powertrain.AssistTcLevel,Powertrain.AssistTargetSlip[0],Powertrain.AssistEscLevel,
        Powertrain.AssistVectorLevel,Powertrain.AssistLaunchLevel,Powertrain.AssistVectorYawMomentNm,
        int32(Powertrain.bAssistLaunchActive),Powertrain.AssistLaunchStage,int32(Powertrain.bAssistLaunchAborted),
        Powertrain.AssistYawTargetRad,Powertrain.AssistYawErrorRad,Powertrain.AssistSideslipRad,
        Powertrain.AssistTcEvents,Powertrain.AssistEscEvents,Powertrain.AssistLaunchRuns,Powertrain.AssistLaunchAborts,
        int32(Powertrain.bBrakeAbsActive),HudEbd,int32(Powertrain.bAssistTcActive),
        int32(Powertrain.bAssistEscActive),
        (FMath::Abs(Powertrain.AssistVectorYawMomentNm)>1.)?1:0,
        int32(Powertrain.bAssistLaunchActive),int32(Powertrain.bBrakeWarning));
    Row+=TEXT("\n");
    FTCHARToUTF8 Bytes(*Row);
    Telemetry->Serialize((void*)Bytes.Get(),Bytes.Length());
    if (++Ticks%60==0) Telemetry->Flush();
}
