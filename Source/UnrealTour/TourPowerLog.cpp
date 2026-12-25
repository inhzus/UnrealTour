#include "TourMode.h"
#include "Vehicle/Physics/TourPhysicsCore.h"
#include "Vehicle/Physics/TourSuspensionGeometry.h"
#include "Vehicle/Physics/TourAero.h"
#include "Vehicle/Physics/TourContactSim.h"
#include "Components/BoxComponent.h"
#include "HAL/FileManager.h"
#include "Misc/CommandLine.h"

namespace
{
void WritePowerRow(FArchive& File,const FString& Text)
{
    FTCHARToUTF8 Row(*Text);
    File.Serialize((void*)Row.Get(),Row.Length());
}
}

void ATourDriver::BeginPowerLog()
{
    FString Output;
    if (!FParse::Value(FCommandLine::Get(),TEXT("TourPowerLog="),Output,false))
    {
        if (!bStraightTest) return;
        Output=FPaths::ProjectSavedDir()/TEXT("UltraStraight.csv");
    }
    PowerLog.Reset(IFileManager::Get().CreateFileWriter(*Output,FILEWRITE_AllowRead));
    if (!PowerLog)
    {
        UE_LOG(LogTemp,Error,TEXT("TOUR POWER cannot write %s"),*Output);
        FPlatformMisc::RequestExitWithStatus(false,1);
        return;
    }
    FString Columns=TEXT("time_s,dt_s,x_m,y_m,z_m,vx_mps,vy_mps,vz_mps,yaw_deg,yaw_rate_dps,station_m,throttle,brake,front_deg,contacts,")
        TEXT("drive_N,brake_N,regen_N,rolling_N,drag_N,down_N,drive_kW,regen_kW,dc_kW,limit_kW,soc,burst_MJ,front_rpm,rl_rpm,rr_rpm,front_Nm,rl_Nm,rr_Nm");
    for (const TCHAR* Name : {TEXT("fl"),TEXT("fr"),TEXT("rl"),TEXT("rr")})
        for (const TCHAR* Field : {TEXT("load_N"),TEXT("vx_mps"),TEXT("slip_rad"),TEXT("kappa"),TEXT("fx_N"),TEXT("fy_N"),TEXT("grip_N")})
            Columns+=FString::Printf(TEXT(",%s_%s"),Name,Field);
    Columns+=TEXT(",pitch_deg,roll_deg,wx_rad,wy_rad,fl_deg,fr_deg,rl_deg,rr_deg,pitch_rate_dps,roll_rate_dps,body_slip_deg");
    for (const TCHAR* Name : {TEXT("fl"),TEXT("fr"),TEXT("rl"),TEXT("rr")})
        for (const TCHAR* Field : {TEXT("travel_m"),TEXT("vcomp_mps"),TEXT("spring_N"),TEXT("damper_N"),
            TEXT("arb_N"),TEXT("bump_N"),TEXT("qx"),TEXT("qy"),TEXT("combined_g")})
            Columns+=FString::Printf(TEXT(",%s_%s"),Name,Field);
    Columns+=TEXT(",solver_substeps,state_hash");
    for (const TCHAR* Name : {TEXT("fl"),TEXT("fr"),TEXT("rl"),TEXT("rr")})
        for (const TCHAR* Field : {TEXT("tire_temp_C"),TEXT("tire_carcass_C"),TEXT("tire_wear_pct"),
            TEXT("tire_grain_pct"),TEXT("mu_scale"),TEXT("relax_alpha_deg"),TEXT("relax_kappa"),
            TEXT("align_torque_Nm")})
            Columns+=FString::Printf(TEXT(",%s_%s"),Name,Field);
    Columns+=TEXT(",gear,shift_cut,launch_scale,diff_mode");
    for (const TCHAR* Name : {TEXT("fl"),TEXT("fr"),TEXT("rl"),TEXT("rr")})
        Columns+=FString::Printf(TEXT(",%s_camber_deg,%s_toe_deg"),Name,Name);
    for (const TCHAR* Name : {TEXT("fl"),TEXT("fr"),TEXT("rl"),TEXT("rr")})
        Columns+=FString::Printf(TEXT(",%s_brake_disc_C,%s_brake_fade,%s_abs_active"),Name,Name,Name);
    Columns+=TEXT(",aero_drag_N,aero_front_N,aero_rear_N,aero_cop_m");
    Columns+=TEXT(",assist_tc_cut,assist_drive_cut,assist_esc_yaw_Nm,assist_launch_scale,assist_esc_active,assist_tc_active,aero_side_N,aero_yaw_Nm,steer_ffb,steer_torque_Nm,physics_mode");
    Columns+=TEXT(",loop_inner_ms,loop_clamped,loop_force_fwd_N,loop_force_right_N,loop_force_up_N,loop_torque_fwd_Nm,loop_torque_right_Nm,loop_torque_yaw_Nm,loop_tire_fx_N,loop_tire_fy_N,loop_normal_N,loop_aero_down_N,loop_aero_drag_N,loop_kerb_N,loop_floor_N,loop_gravity_N");
    Columns+=TEXT(",loop_force_lag_frames,loop_callback_dt_ms,loop_callbacks,loop_substeps_frame,loop_align_torque_Nm,loop_reset_epoch");
    for (const TCHAR* Name : {TEXT("fl"),TEXT("fr"),TEXT("rl"),TEXT("rr")})
        for (const TCHAR* Field : {TEXT("patch_samples"),TEXT("patch_supported"),TEXT("patch_coverage"),
            TEXT("patch_len_m"),TEXT("patch_sweep_m"),TEXT("patch_h_min_m"),TEXT("patch_h_max_m"),
            TEXT("surface"),TEXT("surface_kerb_frac"),TEXT("surface_grass_frac"),
            TEXT("contact_nx"),TEXT("contact_ny"),TEXT("contact_nz")})
            Columns+=FString::Printf(TEXT(",%s_%s"),Name,Field);
    Columns+=TEXT(",brake_eff_pedal,brake_assist,brake_ebd_front_share,regen_blend,brake_pad_fade_min,brake_disc_fade_min,brake_fluid_fade_min,brake_fluid_max_C,aero_brake_deploy,aero_brake_down_N,aero_brake_drag_N,brake_abs_active,brake_locked,brake_warning");
    for (const TCHAR* Name : {TEXT("fl"),TEXT("fr"),TEXT("rl"),TEXT("rr")})
        Columns+=FString::Printf(TEXT(",%s_brake_bar,%s_brake_torque_Nm,%s_brake_regen_Nm,%s_brake_surface_C,%s_brake_pad_C,%s_brake_caliper_C,%s_brake_fluid_C,%s_brake_pad_fade,%s_abs_duty,%s_abs_cycles"),Name,Name,Name,Name,Name,Name,Name,Name,Name,Name);
    // Step 3 driver-assist / wheel-dynamics observability: W4 contract
    // 91-column append-only block (15 per wheel + 31 aggregate).
    for (const TCHAR* Name : {TEXT("fl"),TEXT("fr"),TEXT("rl"),TEXT("rr")})
        for (const TCHAR* Field : {TEXT("wheel_omega_rads"),TEXT("omega_slip_ratio"),TEXT("lockup"),
            TEXT("wheelspin"),TEXT("assist_tc_cut"),TEXT("assist_drive_cut"),TEXT("assist_esc_brake_Nm"),
            TEXT("assist_tv_brake_Nm"),TEXT("abs_target_slip"),TEXT("abs_slip"),TEXT("abs_scale"),
            TEXT("ebd_brake_delta_Nm"),TEXT("surface_wet_frac"),TEXT("surface_mu_scale"),TEXT("drive_torque_Nm")})
            Columns+=FString::Printf(TEXT(",%s_%s"),Name,Field);
    Columns+=TEXT(",abs_mode,abs_enabled,ebd_enabled,ebd_base_share,ebd_rear_share,ebd_front_delta_Nm,ebd_rear_delta_Nm,"
        "assist_mode,assist_tc_level,assist_tc_target_slip,assist_esc_level,assist_vector_level,assist_launch_level,"
        "assist_vector_Nm,assist_launch_active,assist_launch_stage,assist_launch_aborted,assist_yaw_target_rads,"
        "assist_yaw_error_rads,assist_sideslip_rad,assist_tc_events,assist_esc_events,assist_launch_runs,"
        "assist_launch_aborts,hud_abs_active,hud_ebd_active,hud_tc_active,hud_esc_active,hud_vector_active,"
        "hud_launch_active,hud_assist_warning");
    // Step 13 Pacejka MF6.2 3-zone tire thermal & pneumatic trail observability (append-only).
    for (const TCHAR* Name : {TEXT("fl"),TEXT("fr"),TEXT("rl"),TEXT("rr")})
        for (const TCHAR* Field : {TEXT("tire_inner_C"),TEXT("tire_mid_C"),TEXT("tire_outer_C"),
            TEXT("tire_flash_C"),TEXT("tire_gas_rim_C"),TEXT("tire_pressure_kPa"),
            TEXT("pneumatic_trail_mm"),TEXT("alpha_peak_deg")})
            Columns+=FString::Printf(TEXT(",%s_%s"),Name,Field);
    WritePowerRow(*PowerLog,Columns+TEXT("\n"));
}

void ATourDriver::SamplePower(double Dt,const FVector& P,const FVector& V,int32 Contacts,
    const TourUltra::FContact (&Patches)[4],double Station)
{
    // Pose and velocity at the beginning of interval. When ContactSim owns the
    // substepped force solve, log its exact substep-averaged force ledger so
    // power.csv matches the impulse actually integrated by Chaos (including
    // fast hydraulic brake ramps and sequential shift cuts).
    const auto& A=Powertrain;
    const bool bUseLedger=ContactSim.IsValid() && ContactSim->Ledger.NormalSumN>1.;
    const auto& CL=ContactSim.IsValid() ? ContactSim->Ledger : TourContact::FForceLedger{};
    const double LogDriveN=bUseLedger ? CL.AppliedDriveN : A.AppliedDriveN;
    const double LogBrakeN=bUseLedger ? CL.BrakeN : A.BrakeN;
    const double LogRegenN=bUseLedger ? CL.RegenN : A.RegenN;
    const double LogRollingN=bUseLedger ? CL.RollingN : A.RollingN;
    const double LogDragN=bUseLedger ? CL.DragN : A.DragN;
    const double LogDownN=bUseLedger ? CL.DownforceN : A.DownN;
    FString Row=FString::Printf(
        TEXT("%.8f,%.8f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%d,")
        TEXT("%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.5f,%.5f,%.5f,%.5f,%.9f,%.6f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f"),
        Time-Dt,Dt,P.X*.01,P.Y*.01,P.Z*.01,V.X,V.Y,V.Z,GetActorRotation().Yaw,
        Chassis->GetPhysicsAngularVelocityInDegrees().Z,Station*.01,ThrottleInput,BrakeInput,Steer,Contacts,
        LogDriveN,LogBrakeN,LogRegenN,LogRollingN,LogDragN,LogDownN,A.DriveW*.001,A.RegenW*.001,A.DCWatts*.001,
        A.LimitW*.001,Battery.Soc,Battery.BoostJ*1.e-6,A.Rpm[0],A.Rpm[1],A.Rpm[2],
        A.TorqueNm[0],A.TorqueNm[1],A.TorqueNm[2]);
    for (int32 I=0; I<4; ++I)
    {
        const auto& W=A.Wheel[I];
        const double WLoad=bUseLedger ? CL.WheelFz[I] : Patches[I].LoadN;
        const double WFx=bUseLedger ? CL.WheelFx[I] : W.LongitudinalN();
        const double WFy=bUseLedger ? CL.WheelFy[I] : W.LateralN;
        const double WGrip=bUseLedger ? CL.WheelGripN[I] : W.GripN;
        Row+=FString::Printf(TEXT(",%.3f,%.6f,%.6f,%.6f,%.3f,%.3f,%.3f"),
            WLoad,Patches[I].SpeedMps,Patches[I].SlipAngleRad,W.SlipRatio,
            WFx,WFy,WGrip);
    }
    const FVector W=Chassis->GetPhysicsAngularVelocityInRadians();
    const FVector LocalW=GetActorRotation().UnrotateVector(W);
    const FVector Forward=GetActorForwardVector(), Right=GetActorRightVector();
    const double U=V|Forward, Side=V|Right;
    const double BodySlip=U>.5 ? FMath::RadiansToDegrees(FMath::Atan2(Side,U)) : 0.;
    const auto R=GetActorRotation();
    Row+=FString::Printf(TEXT(",%.9f,%.9f,%.9f,%.9f,%.5f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f"),
        R.Pitch,R.Roll,W.X,W.Y,Spin[0],Spin[1],Spin[2],Spin[3],
        FMath::RadiansToDegrees(LocalW.Y),FMath::RadiansToDegrees(LocalW.X),BodySlip);
    for (int32 I=0; I<4; ++I)
    {
        const auto& Patch=Patches[I];
        const auto& Tire=A.Wheel[I];
        Row+=FString::Printf(TEXT(",%.6f,%.5f,%.3f,%.3f,%.3f,%.3f,%.5f,%.5f,%.5f"),
            Patch.TravelM,Patch.VcompMps,Patch.SpringN,Patch.DamperN,Patch.ArbN,Patch.BumpStopN,
            Tire.Qx,Tire.Qy,Tire.CombinedG);
    }
    const uint64 StateHash=TourPhysics::HashBody(Time-Dt,P*.01,V,GetActorQuat(),Steer);
    Row+=FString::Printf(TEXT(",%d,%llu"),SolverSubsteps,(unsigned long long)StateHash);
    for (int32 I=0; I<4; ++I)
    {
        const auto& TireW=A.Wheel[I];
        Row+=FString::Printf(TEXT(",%.3f,%.3f,%.4f,%.4f,%.5f,%.4f,%.5f,%.4f"),
            TireW.TempC,TireW.CarcassC,TireW.Wear*100.,TireW.Grain*100.,TireW.MuScale,
            FMath::RadiansToDegrees(TireW.RelaxAlphaRad),TireW.RelaxKappa,TireW.AlignTorqueNm);
    }
    Row+=FString::Printf(TEXT(",%d,%.4f,%.4f,%d"),A.Gear,A.ShiftCut,A.LaunchScale,A.DiffMode);
    static const TourSuspension::FVehicleGeometry Geometry=TourSuspension::FVehicleGeometry::MakeSU7();
    for (int32 I=0; I<4; ++I)
    {
        const auto K=Geometry.Kinematics(I,Patches[I].TravelM);
        Row+=FString::Printf(TEXT(",%.4f,%.4f"),FMath::RadiansToDegrees(K.CamberRad),
            FMath::RadiansToDegrees(K.ToeRad));
    }
    for (int32 I=0; I<4; ++I)
    {
        const auto& TireW=A.Wheel[I];
        Row+=FString::Printf(TEXT(",%.2f,%.4f,%d"),TireW.DiscTempC,TireW.BrakeFade,int32(TireW.bAbsActive));
    }
    const double DownScale=(bUseLedger && A.DownN>1.) ? (LogDownN/A.DownN) : 1.;
    Row+=FString::Printf(TEXT(",%.3f,%.3f,%.3f,%.4f"),LogDragN,
        (A.AeroWheelDownN[0]+A.AeroWheelDownN[1])*DownScale,(A.AeroWheelDownN[2]+A.AeroWheelDownN[3])*DownScale,
        A.AeroCopFromFrontM);
    Row+=FString::Printf(TEXT(",%.5f,%.5f,%.2f,%.3f,%d,%d,%.3f,%.3f,%.5f,%.4f,%d"),
        A.AssistTcCut,A.AssistDriveCut,A.AssistEscYawMomentNm,A.AssistLaunchScale,
        int32(A.bAssistEscActive),int32(A.bAssistTcActive),A.AeroSideN,A.AeroYawMomentNm,
        FfbNormalized,SteeringWheelTorqueNm,bPhysicsCompat?0:1);
    {
        const FQuat Q=GetActorQuat();
        const bool bScheduled=ContactSim.IsValid();
        const TourContact::FForceLedger L=bScheduled ? ContactSim->Ledger :
            TourLoopTelemetry::EstimateStraightLedger(Q,A,Patches);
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
        A.BrakeEffectivePedal,int32(A.bBrakeAssistActive),A.BrakeEbdFrontShare,A.RegenBlendScale,
        A.BrakePadFadeMin,A.BrakeDiscFadeMin,A.BrakeFluidFadeMin,A.BrakeFluidMaxC,
        A.AeroBrakeDeploy,A.AeroBrakeExtraDownN,A.AeroBrakeExtraDragN,
        int32(A.bBrakeAbsActive),int32(A.bBrakeLocked),int32(A.bBrakeWarning));
    for (int32 I=0; I<4; ++I)
    {
        const auto& TireW=A.Wheel[I];
        Row+=FString::Printf(TEXT(",%.2f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.4f,%.4f,%d"),
            TireW.BrakePressureBar,TireW.BrakeTotalTorqueNm,TireW.BrakeRegenTorqueNm,
            TireW.BrakeDiscSurfaceC,TireW.BrakePadC,TireW.BrakeCaliperC,TireW.BrakeFluidC,
            TireW.BrakePadFade,TireW.BrakeAbsDuty,TireW.BrakeAbsCycles);
    }
    for (int32 I=0; I<4; ++I)
    {
        const auto& AW=A.Wheel[I];
        Row+=FString::Printf(TEXT(",%.4f,%.4f,%d,%d,%.4f,%.4f,%.2f,%.2f,%.4f,%.4f,%.4f,%.2f,%.4f,%.4f,%.2f"),
            AW.WheelOmegaRad,AW.WheelSlipMeasured,int32(AW.bWheelLocked),int32(AW.bWheelSpinning),
            AW.TcCutPerWheel,AW.DriveCutPerWheel,AW.EscBrakeDeltaNm,AW.TvBrakeDeltaNm,AW.AbsTargetSlip,
            AW.AbsSlip,AW.AbsScale,AW.EbdDeltaNm,Patches[I].Wetness,AW.SurfaceMuScale,AW.WheelDriveTorqueRequestNm);
    }
    const double EbdFrontDelta=A.Wheel[0].EbdDeltaNm+A.Wheel[1].EbdDeltaNm;
    const double EbdRearDelta=A.Wheel[2].EbdDeltaNm+A.Wheel[3].EbdDeltaNm;
    const int32 HudEbd=(A.bEbdEnabled&&A.BrakeInput>.05&&
        FMath::Abs(A.BrakeEbdFrontShare-A.EbdBaseShare)>.002)?1:0;
    const int32 HudAbs=A.bBrakeAbsActive?1:0;
    const int32 HudTc=A.bAssistTcActive?1:0;
    const int32 HudEsc=A.bAssistEscActive?1:0;
    const int32 HudVector=FMath::Abs(A.AssistVectorYawMomentNm)>1.?1:0;
    const int32 HudLaunch=A.bAssistLaunchActive?1:0;
    Row+=FString::Printf(TEXT(",%d,%d,%d,%.4f,%.4f,%.2f,%.2f,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.2f,%d,%d,%d,"
        "%.4f,%.4f,%.4f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d"),
        A.AbsMode,int32(A.AbsMode!=0),int32(A.bEbdEnabled),A.EbdBaseShare,1.-A.BrakeEbdFrontShare,
        EbdFrontDelta,EbdRearDelta,A.AssistMode,A.AssistTcLevel,A.AssistTargetSlip[0],A.AssistEscLevel,
        A.AssistVectorLevel,A.AssistLaunchLevel,A.AssistVectorYawMomentNm,int32(A.bAssistLaunchActive),
        A.AssistLaunchStage,int32(A.bAssistLaunchAborted),A.AssistYawTargetRad,A.AssistYawErrorRad,
        A.AssistSideslipRad,A.AssistTcEvents,A.AssistEscEvents,A.AssistLaunchRuns,A.AssistLaunchAborts,
        HudAbs,HudEbd,HudTc,HudEsc,HudVector,HudLaunch,int32(A.bBrakeWarning));
    for (int32 I=0; I<4; ++I)
    {
        const auto& TW=A.Wheel[I];
        Row+=FString::Printf(TEXT(",%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f"),
            TW.TireTempInnerC,TW.TireTempMidC,TW.TireTempOuterC,TW.TireFlashTempC,
            TW.TireGasRimC,TW.TirePressureKPa,TW.PneumaticTrailM*1000.,TW.EffectiveAlphaPeakDeg);
    }
    WritePowerRow(*PowerLog,Row+TEXT("\n"));
    if (PowerLog->IsError())
    {
        UE_LOG(LogTemp,Error,TEXT("TOUR POWER recording failure"));
        FPlatformMisc::RequestExitWithStatus(false,1);
    }
}

void ATourDriver::FinishStraight(double T,const FVector& P,const FVector& V,int32 Contacts)
{
    if (Contacts!=4) ++LostContactFrames;
    PeakSpeed=FMath::Max(PeakSpeed,V.X*3.6);
    PeakYaw=FMath::Max(PeakYaw,FMath::Abs(Chassis->GetPhysicsAngularVelocityInDegrees().Z));
    MaxDrift=FMath::Max(MaxDrift,FMath::Abs(P.Y+10000.)*.01);
    if (V.X*3.6>300. && T<62.)
    {
        if (HoldStart<0.) { HoldStart=T; HoldX=P.X; }
        if (T-HoldStart>HoldDuration)
        {
            HoldDuration=T-HoldStart;
            HoldDistance=(P.X-HoldX)*.01;
        }
    }
    else HoldStart=-1.;
    if (T<100. && P.X<980000. && (T<72. || V.Size2D()>.05)) return;
    const bool Recorded=PowerLog && !PowerLog->IsError() && PowerLog->Close();
    const bool OK=Recorded && HoldDuration>=5. && HoldDistance>HoldDuration*300./3.6
        && !LostContactFrames && PeakYaw<1. && MaxDrift<5. && V.Size2D()<=.05 && T<100.;
    UE_LOG(LogTemp,Display,TEXT("TOUR STRAIGHT %s peakKph=%.3f above300_s=%.4f distance_m=%.2f drift_m=%.3f yaw_dps=%.4f contactLoss=%d"),
        OK?TEXT("PASS"):TEXT("FAIL"),PeakSpeed,HoldDuration,HoldDistance,MaxDrift,PeakYaw,LostContactFrames);
    FPlatformMisc::RequestExitWithStatus(false,OK?0:1);
}
