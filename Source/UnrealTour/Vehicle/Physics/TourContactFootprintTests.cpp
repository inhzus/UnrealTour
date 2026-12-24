#include "TourContactGeometry.h"
#include "TourContact.h"
#include "TourPhysicsCore.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "HAL/FileManager.h"
#include <limits>

// Step 2 contact-geometry acceptance: triangle-mesh footprint rectangle
// queries, 5 cm kerb miss/tunneling sweep at 300-361.8 km/h, per-sample
// load/lever-arm and force-ledger closure, slopes/camber, steep walls, drops,
// rumble strips, generic callback fallback and deterministic replay.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourContactFootprintTest,"UnrealTour.Drive.ContactFootprint",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

namespace
{
void AddQuadM(TourContactGeometry::FTriangleField& F,double X0,double X1,double Y0,double Y1,double Z)
{
    const FVector A(X0*100.,Y0*100.,Z*100.),B(X1*100.,Y0*100.,Z*100.),
        C(X1*100.,Y1*100.,Z*100.),D(X0*100.,Y1*100.,Z*100.);
    F.AddTriangleCm(A,B,C);
    F.AddTriangleCm(A,C,D);
}
void AddRotatedQuadM(TourContactGeometry::FTriangleField& F,double CX,double CY,double HalfLength,double HalfWidth,
    double AngleRad,double Z)
{
    const double Co=FMath::Cos(AngleRad),Si=FMath::Sin(AngleRad);
    auto P=[&](double U,double V){ return FVector((CX+Co*U-Si*V)*100.,(CY+Si*U+Co*V)*100.,Z*100.); };
    const FVector A=P(-HalfLength,-HalfWidth),B=P(HalfLength,-HalfWidth),
        C=P(HalfLength,HalfWidth),D=P(-HalfLength,HalfWidth);
    F.AddTriangleCm(A,B,C);
    F.AddTriangleCm(A,C,D);
}
struct FKerbField
{
    TourContactGeometry::FTriangleField Field;
    // Raised strip x in [0,Width], spanning the wheel width (Y around 0).
    explicit FKerbField(double Width=.05,double Height=.03)
    {
        AddQuadM(Field,-3.,0.,-2.,2.,0.);
        AddQuadM(Field,Width,3.,-2.,2.,0.);
        AddQuadM(Field,0.,Width,-2.,2.,Height);
        Field.BuildCells();
    }
    int32 Classify(const FVector& P) const
    {
        return (P.X>=0.&&P.X<=.05) ? int32(TourTire::ESurface::Kerb) : int32(TourTire::ESurface::DryAsphalt);
    }
};
bool PatchDetected(const TourContact::FResult& R)
{
    bool bAny=false;
    for (int32 I=0; I<4; ++I)
        bAny|=R.Patch[I].HeightRangeM>.005||R.Patch[I].KerbFraction>.01;
    return bAny;
}
}

bool FTourContactFootprintTest::RunTest(const FString&)
{
    using namespace TourContact;
    const auto Print=[](const TCHAR* Group,const FString& Text)
    {
        UE_LOG(LogTemp,Display,TEXT("TOUR %s %s"),Group,*Text);
    };
    const double CarMass=TourUltra::FSpec::Mass;
    auto MakeBody=[&](double X,double Z,double Speed)
    {
        FBody B;
        B.X=FVector(X,0.,Z); B.V=FVector(Speed,0.,0.); B.W=FVector::ZeroVector;
        B.R=FQuat::Identity;
        B.Moment=FVector(CarMass*(1.96*1.96+.66*.66)/12.,CarMass*(4.88*4.88+.66*.66)/12.,
            CarMass*(4.88*4.88+1.96*1.96)/12.);
        B.Gravity=-9.81;
        return B;
    };

    // 1. Flat triangle-mesh query: exact full coverage, zero height, up normal.
    {
        TourContactGeometry::FTriangleField Flat;
        AddQuadM(Flat,-5.,5.,-5.,5.,0.);
        Flat.BuildCells();
        TourContactGeometry::FTriangleField::FRectResult RR;
        Flat.QueryRectangle(FVector(0.,0.,0.),FVector(1.,0.,0.),FVector(0.,1.,0.),.135,.14,-.05,true,RR);
        double WeightSum=0.,CMx=0.,CMy=0.;
        for (int32 K=0; K<RR.Count; ++K)
        {
            WeightSum+=RR.Samples[K].Weight;
            CMx+=RR.Samples[K].AlongM*RR.Samples[K].Weight;
            CMy+=RR.Samples[K].LateralM*RR.Samples[K].Weight;
        }
        TestTrue(TEXT("Flat footprint hits triangles"),RR.bSweptHit&&RR.Count>=1);
        TestTrue(TEXT("Flat footprint covers full rectangle"),FMath::Abs(RR.CoveredArea-1.)<1e-4);
        TestTrue(TEXT("Flat footprint height is zero"),FMath::Abs(RR.MinHeightM)<1e-9&&FMath::Abs(RR.MaxHeightM)<1e-9);
        TestTrue(TEXT("Flat footprint centroid is centered"),FMath::Abs(CMx)<1e-4&&FMath::Abs(CMy)<1e-4);
        TestTrue(TEXT("Flat footprint weight sums to one"),FMath::Abs(WeightSum-1.)<1e-4);
        TestTrue(TEXT("Flat triangle normals point up"),RR.Count>0&&RR.Samples[0].Normal.Z>.999999);
        Print(TEXT("PATCH"),FString::Printf(TEXT("flat samples=%d covered=%.6f weight=%.6f cm=(%.5f,%.5f)"),
            RR.Count,RR.CoveredArea,WeightSum,CMx,CMy));
    }

    // 2. High-speed 5 cm kerb sweep: single midpoint ray vs footprint rectangle
    // at 300/350/361.8 km/h, 64 phases covering a full substep lattice.
    {
        FKerbField Kerb;
        const double H=1./960.;
        FString SweepJson=TEXT("{\"rows\":[");
        bool bFirstRow=true;
        for (double Kph : {300.,350.,361.8})
        {
            const double Speed=Kph/3.6;
            const double Travel=Speed*H;
            int32 LegacyMiss=0,FootprintMiss=0;
            double FootprintPeakRange=0.;
            bool LegacyHits[64]={},FootprintHits[64]={};
            double FlatNormal=0.;
            {
                FBody BF=MakeBody(-1.55-.8,.5,Speed);
                TourUltra::FBattery P0;
                FControls C0;
                FResult R0;
                // Flat road result at the same pose/speed: use the field away from the strip.
                auto FlatHeight=[&](FVector P,double& Beyond)
                {
                    Beyond=-1.;
                    bool bHit=false;
                    return P.X<-.5 ? 0. : Kerb.Field.SamplePointM(P,-10000.,bHit);
                };
                Solve(BF,C0,P0,H,1,FlatHeight,
                    [](int32,double,const FBody&,const FPoint*,const FResult&){},R0,nullptr);
                FlatNormal=R0.Ledger.NormalSumN;
            }
            for (int32 Phase=0; Phase<64; ++Phase)
            {
                const double Offset=-Travel*double(Phase)/64.;
                bool bLegacyHit=false,bFootprintHit=false;
                for (int32 Tick=0; Tick<8; ++Tick)
                {
                    const double X=-1.55-.30+Offset+Travel*Tick;
                    // Legacy single midpoint height probe through Solve(active? no: compat legacy path).
                    {
                        FBody B=MakeBody(X,.5,Speed);
                        TourUltra::FBattery Pack;
                        FControls C;
                        FResult R;
                        Solve(B,C,Pack,H,1,
                            [&](FVector P,double& Beyond){ Beyond=-1.; bool bHit=false;
                                return Kerb.Field.SamplePointM(P,-10000.,bHit); },
                            [](int32,double,const FBody&,const FPoint*,const FResult&){},R,nullptr);
                        bLegacyHit|=R.Ledger.NormalSumN>FlatNormal+5.;
                    }
                    // Production triangle footprint query.
                    {
                        FBody B=MakeBody(X,.5,Speed);
                        TourUltra::FBattery Pack;
                        TourUltra::FVehicleState VS;
                        FControls C;
                        FResult R;
                        SolveClassifiedFootprint(B,C,Pack,H,1,
                            [&](FVector P,double& Beyond){ Beyond=-1.; bool bHit=false;
                                return Kerb.Field.SamplePointM(P,-10000.,bHit); },
                            [](int32,double,const FBody&,const FPoint*,const FResult&){},R,&VS,
                            [&](const FPoint& P){ return Kerb.Classify(P.Ground); },
                            [&](const FVector& Center,const FVector& LongAxis,const FVector& LatAxis,
                                double HL,double HW,TourContactGeometry::FFootprint& Out)
                            {
                                Out=TourContactGeometry::FFootprint();
                                Out.Center=Center; Out.LongAxis=LongAxis; Out.LatAxis=LatAxis;
                                Out.HalfLengthM=HL; Out.HalfWidthM=HW;
                                bool bHit=false;
                                Out.CenterHeightM=Kerb.Field.SamplePointM(Center,-10000.,bHit);
                                Out.CenterSurfaceKind=Kerb.Classify(Center);
                                TourContactGeometry::FTriangleField::FRectResult RR;
                                Kerb.Field.QueryRectangle(Center,LongAxis,LatAxis,HL,HW,-10000.,false,RR);
                                for (int32 K=0; K<RR.Count&&Out.Count<TourContactGeometry::MaxFootprintSamples; ++K)
                                {
                                    auto S=RR.Samples[K];
                                    S.SurfaceKind=Kerb.Classify(S.Ground);
                                    S.Beyond=-1.;
                                    Out.Samples[Out.Count++]=S;
                                }
                                Out.MinHeightM=RR.MinHeightM; Out.MaxHeightM=RR.MaxHeightM;
                                Out.bOverlapHit=RR.bSweptHit;
                            });
                        bFootprintHit|=PatchDetected(R)||R.Ledger.NormalSumN>FlatNormal+5.;
                        for (int32 I=0; I<4; ++I)
                            FootprintPeakRange=FMath::Max(FootprintPeakRange,R.Patch[I].HeightRangeM);
                    }
                }
                if (!bLegacyHit) ++LegacyMiss;
                if (!bFootprintHit) ++FootprintMiss;
                LegacyHits[Phase]=bLegacyHit;
                FootprintHits[Phase]=bFootprintHit;
            }
            TestEqual(TEXT("Footprint catches every 5 cm kerb phase"),FootprintMiss,0);
            TestTrue(TEXT("Legacy single ray misses a material fraction of 5 cm kerbs"),LegacyMiss>5);
            TestTrue(TEXT("Footprint detects kerb height range"),FootprintPeakRange>.025);
            Print(TEXT("PATCH"),FString::Printf(TEXT("kerb5cm kph=%.1f phases=64 travel_cm=%.3f legacy_miss=%d footprint_miss=%d peak_range_m=%.4f"),
                Kph,Travel*100.,LegacyMiss,FootprintMiss,FootprintPeakRange));
            for (int32 Phase=0; Phase<64; ++Phase)
            {
                for (int32 Method=0; Method<2; ++Method)
                {
                    if (!bFirstRow) SweepJson+=TEXT(",");
                    bFirstRow=false;
                    SweepJson+=FString::Printf(
                        TEXT("{\"method\":\"%s\",\"speed_kph\":%.1f,\"kerb_width_cm\":5.0,\"rate_hz\":960,\"phase\":%d,\"repeat\":1,\"detected\":%s}"),
                        Method==0?TEXT("legacy_single_ray"):TEXT("footprint_rectangle"),Kph,Phase,
                        (Method==0?LegacyHits[Phase]:FootprintHits[Phase])?TEXT("true"):TEXT("false"));
                }
            }
        }
        SweepJson+=TEXT("]}");
        IFileManager::Get().MakeDirectory(*(FPaths::ProjectSavedDir()/TEXT("PhysicsProgram/step2")),true);
        FFileHelper::SaveStringToFile(SweepJson,
            *(FPaths::ProjectSavedDir()/TEXT("PhysicsProgram/step2/kerb_sweep.json")));
    }

    // 3. Diagonal and lateral edge clipping: continuous footprint catches 5 cm
    // strips anywhere across the patch, stationary or moving.
    {
        TourContactGeometry::FTriangleField Diag;
        AddQuadM(Diag,-5.,5.,-5.,5.,0.);
        AddRotatedQuadM(Diag,0.,0.,5.,.025,30.*UE_DOUBLE_PI/180.,.03);
        Diag.BuildCells();
        auto ClassifyDiag=[](const FVector& P)
        {
            const double Co=FMath::Cos(30.*UE_DOUBLE_PI/180.),Si=FMath::Sin(30.*UE_DOUBLE_PI/180.);
            const double V=-Si*P.X+Co*P.Y;
            return FMath::Abs(V)<=.025 ? int32(TourTire::ESurface::Kerb) : int32(TourTire::ESurface::DryAsphalt);
        };
        int32 DiagMiss=0;
        for (int32 Phase=0; Phase<32; ++Phase)
        {
            const double X=-.4+double(Phase)*.025;
            TourContactGeometry::FTriangleField::FRectResult RR;
            Diag.QueryRectangle(FVector(X,0.,0.),FVector(1.,0.,0.),FVector(0.,1.,0.),.135,.14,-.05,true,RR);
            bool bHit=false;
            for (int32 K=0; K<RR.Count; ++K)
                if (RR.Samples[K].HeightM>.005) { bHit=true; break; }
            if (!bHit) ++DiagMiss;
        }
        TestEqual(TEXT("Diagonal 5 cm strip is caught at every phase"),DiagMiss,0);

        // Longitudinal strip at lateral +0.115..+0.165, inside the 14 cm half-width.
        TourContactGeometry::FTriangleField Lateral;
        AddQuadM(Lateral,-5.,5.,-5.,0.,0.);
        AddQuadM(Lateral,-5.,5.,.115,.165,.03);
        AddQuadM(Lateral,-5.,5.,.165,5.,0.);
        Lateral.BuildCells();
        TourContactGeometry::FTriangleField::FRectResult LR;
        Lateral.QueryRectangle(FVector(0.,0.,0.),FVector(1.,0.,0.),FVector(0.,1.,0.),.135,.14,-.05,true,LR);
        bool bLateralHit=false;
        for (int32 K=0; K<LR.Count; ++K) if (LR.Samples[K].HeightM>.005) bLateralHit=true;
        TestTrue(TEXT("Lateral edge kerb strip is caught by footprint width"),bLateralHit);
        Print(TEXT("PATCH"),FString::Printf(TEXT("edge_strip diagonal_miss=%d lateral_hit=%d"),DiagMiss,int32(bLateralHit)));
    }

    // 4. Generic height-callback 9x9 footprint fallback: stationary 5 cm strip
    // at arbitrary orientation/offset inside the patch is detected.
    {
        int32 GenericMiss=0;
        for (int32 Step=0; Step<36; ++Step)
        {
            const double Ang=double(Step)*5.*UE_DOUBLE_PI/180.;
            const double Off=double(Step%4-2)*.02;
            auto Height=[&](FVector P,double& Beyond)
            {
                Beyond=-1.;
                // Measure relative to the front-left wheel center so the strip
                // passes through that wheel's footprint.
                const double V=-FMath::Sin(Ang)*(P.X-1.55)+FMath::Cos(Ang)*(P.Y+.85);
                return FMath::Abs(V-Off)<=.025 ? .03 : 0.;
            };
            FBody B=MakeBody(0.,.5,0.);
            TourUltra::FBattery Pack;
            TourUltra::FVehicleState VS;
            FControls C;
            FResult R;
            Solve(B,C,Pack,1./960.,1,Height,
                [](int32,double,const FBody&,const FPoint*,const FResult&){},R,&VS);
            bool bHit=false;
            for (int32 I=0; I<4; ++I) bHit|=R.Patch[I].HeightRangeM>.01;
            if (!bHit) ++GenericMiss;
        }
        TestEqual(TEXT("Generic 9x9 footprint catches diagonal 5 cm strip at any orientation/offset"),GenericMiss,0);
        Print(TEXT("PATCH"),FString::Printf(TEXT("generic_stationary cases=36 misses=%d"),GenericMiss));
    }

    // 5. Per-sample load distribution and lever arms on a lateral kerb edge.
    {
        TourContactGeometry::FTriangleField Edge;
        // Kerb edge at y=-0.85 splits the front-left/rear-left footprint 50/50.
        AddQuadM(Edge,-2.,2.,-2.,-.85,0.);
        AddQuadM(Edge,-2.,2.,-.85,2.,.03);
        Edge.BuildCells();
        auto ClassifyEdge=[](const FVector& P)
        {
            return P.Y>=-.85 ? int32(TourTire::ESurface::Kerb) : int32(TourTire::ESurface::DryAsphalt);
        };
        auto QueryEdge=[&](const FVector& Center,const FVector& LongAxis,const FVector& LatAxis,
            double HL,double HW,TourContactGeometry::FFootprint& Out)
        {
            Out=TourContactGeometry::FFootprint();
            Out.Center=Center; Out.LongAxis=LongAxis; Out.LatAxis=LatAxis;
            Out.HalfLengthM=HL; Out.HalfWidthM=HW;
            bool bHit=false;
            Out.CenterHeightM=Edge.SamplePointM(Center,-10000.,bHit);
            Out.CenterSurfaceKind=ClassifyEdge(Center);
            TourContactGeometry::FTriangleField::FRectResult RR;
            Edge.QueryRectangle(Center,LongAxis,LatAxis,HL,HW,-10000.,false,RR);
            for (int32 K=0; K<RR.Count&&Out.Count<TourContactGeometry::MaxFootprintSamples; ++K)
            {
                auto S=RR.Samples[K];
                S.SurfaceKind=ClassifyEdge(S.Ground);
                S.Beyond=-1.;
                Out.Samples[Out.Count++]=S;
            }
            Out.MinHeightM=RR.MinHeightM; Out.MaxHeightM=RR.MaxHeightM;
            Out.bOverlapHit=RR.bSweptHit;
        };
        FBody B=MakeBody(0.,.5,0.);
        TourUltra::FBattery Pack;
        TourUltra::FVehicleState VS;
        FControls C;
        FResult R;
        SolveClassifiedFootprint(B,C,Pack,1./960.,1,
            [&](FVector P,double& Beyond){ Beyond=-1.; bool bHit=false;
                return Edge.SamplePointM(P,-10000.,bHit); },
            [](int32,double,const FBody&,const FPoint*,const FResult&){},R,&VS,
            [&](const FPoint& P){ return ClassifyEdge(P.Ground); },QueryEdge);
        TestTrue(TEXT("Kerb-edge ledger validates"),R.Ledger.Validate(1.e-5));
        TestTrue(TEXT("Kerb-edge footprint is non-uniform"),R.Patch[0].HeightRangeM>.02&&
            R.Patch[0].SamplesSupported>1&&R.Patch[0].Coverage>.99);
        TestTrue(TEXT("Kerb-edge surface fractions split ~50/50"),R.Patch[0].KerbFraction>.3&&
            R.Patch[0].KerbFraction<.7&&FMath::Abs(R.Patch[0].KerbFraction+R.Patch[0].GrassFraction-.0)<1.);
        TestTrue(TEXT("Kerb-edge contact point shifts toward raised side"),R.Tires[0].LoadN>TourVehicle::CornerLoad(
            CarMass*9.81*SU7Layout.Rear/(2.*SU7Layout.Base()),0.,0.,Ratio).Load);
        TestTrue(TEXT("Distributed normal load creates a roll/pitch lever-arm torque"),
            FMath::Abs(R.Ledger.TorqueNormal.X)>1.);
        double SumFz=0.;
        for (int32 I=0; I<4; ++I) SumFz+=R.Ledger.WheelFz[I];
        TestTrue(TEXT("Kerb-edge normal load sum matches ledger"),FMath::Abs(SumFz-R.Ledger.NormalSumN)<1e-3);
        Print(TEXT("PATCH"),FString::Printf(TEXT("kerb_edge load0=%.1f normal=(%.1f,%.1f,%.1f) torque_normal=(%.1f,%.1f,%.1f) range=%.4f kerb=%.3f coverage=%.3f"),
            R.Tires[0].LoadN,R.Ledger.Normal.X,R.Ledger.Normal.Y,R.Ledger.Normal.Z,
            R.Ledger.TorqueNormal.X,R.Ledger.TorqueNormal.Y,R.Ledger.TorqueNormal.Z,
            R.Patch[0].HeightRangeM,R.Patch[0].KerbFraction,R.Patch[0].Coverage));
    }

    // 6. Slope / camber contact normal and downhill normal-force direction.
    {
        const double Theta=5.*UE_DOUBLE_PI/180.;
        const double Slope=FMath::Tan(Theta);
        TourContactGeometry::FTriangleField Ramp;
        // z = x * tan(theta) over a large quad, built as two triangles.
        const double X0=-3.,X1=3.,Y0=-3.,Y1=3.;
        const FVector A(X0*100.,Y0*100.,X0*Slope*100.),B(X1*100.,Y0*100.,X1*Slope*100.),
            C(X1*100.,Y1*100.,X1*Slope*100.),D(X0*100.,Y1*100.,X0*Slope*100.);
        Ramp.AddTriangleCm(A,B,C);
        Ramp.AddTriangleCm(A,C,D);
        Ramp.BuildCells();
        auto QueryRamp=[&](const FVector& Center,const FVector& LongAxis,const FVector& LatAxis,
            double HL,double HW,TourContactGeometry::FFootprint& Out)
        {
            Out=TourContactGeometry::FFootprint();
            Out.Center=Center; Out.LongAxis=LongAxis; Out.LatAxis=LatAxis;
            Out.HalfLengthM=HL; Out.HalfWidthM=HW;
            bool bHit=false;
            Out.CenterHeightM=Ramp.SamplePointM(Center,-10000.,bHit);
            Out.CenterSurfaceKind=0;
            TourContactGeometry::FTriangleField::FRectResult RR;
            Ramp.QueryRectangle(Center,LongAxis,LatAxis,HL,HW,-10000.,false,RR);
            for (int32 K=0; K<RR.Count&&Out.Count<TourContactGeometry::MaxFootprintSamples; ++K)
            {
                auto S=RR.Samples[K];
                S.SurfaceKind=0; S.Beyond=-1.;
                Out.Samples[Out.Count++]=S;
            }
            Out.MinHeightM=RR.MinHeightM; Out.MaxHeightM=RR.MaxHeightM;
            Out.bOverlapHit=RR.bSweptHit;
        };
        FBody RampBody=MakeBody(0.,.5,0.);
        RampBody.R=FQuat(FVector(0.,1.,0.),Theta); // align chassis with the ramp
        TourUltra::FBattery Pack;
        TourUltra::FVehicleState VS;
        FControls RampCtl;
        FResult RampRes;
        SolveClassifiedFootprint(RampBody,RampCtl,Pack,1./960.,1,
            [&](FVector P,double& Beyond){ Beyond=-1.; bool bHit=false;
                return Ramp.SamplePointM(P,-10000.,bHit); },
            [](int32,double,const FBody&,const FPoint*,const FResult&){},RampRes,&VS,
            [](const FPoint&){ return 0; },QueryRamp);
        TestTrue(TEXT("Slope footprint normal tilts with ramp"),RampRes.Patch[0].NormalX<-.05&&
            RampRes.Patch[0].NormalZ>.99&&RampRes.Patch[0].NormalZ<1.);
        TestTrue(TEXT("Slope normal force has downhill horizontal component"),
            RampRes.Ledger.Normal.X<-100.&&FMath::Abs(RampRes.Ledger.Normal.Z-RampRes.Ledger.NormalSumN)<RampRes.Ledger.NormalSumN*.02);
        TestTrue(TEXT("Slope ledger validates"),RampRes.Ledger.Validate(1.e-5));
        Print(TEXT("PATCH"),FString::Printf(TEXT("slope5deg normal=(%.4f,%.4f,%.4f) normal_force=(%.1f,%.1f,%.1f)"),
            RampRes.Patch[0].NormalX,RampRes.Patch[0].NormalY,RampRes.Patch[0].NormalZ,
            RampRes.Ledger.Normal.X,RampRes.Ledger.Normal.Y,RampRes.Ledger.Normal.Z));
    }

    // 7. Steep wall/step: tall wall samples are excluded from suspension support
    // and never launch the body.
    {
        auto Height=[&](FVector P,double& Beyond)
        {
            Beyond=-1.;
            return P.X>.10 ? 1.0 : 0.0; // 1 m vertical wall just inside the patch
        };
        FBody B=MakeBody(0.,.5,0.);
        TourUltra::FBattery Pack;
        TourUltra::FVehicleState VS;
        FControls C;
        FResult R;
        Solve(B,C,Pack,1./960.,1,Height,
            [](int32,double,const FBody&,const FPoint*,const FResult&){},R,&VS);
        double MaxLoad=0.;
        for (int32 I=0; I<4; ++I) MaxLoad=FMath::Max(MaxLoad,R.Ledger.NormalSumN);
        TestTrue(TEXT("Steep wall sample does not produce a wall-climb load spike"),
            MaxLoad<CarMass*9.81*1.5);
        TestTrue(TEXT("Steep wall result finite and ledger valid"),R.Ledger.Validate(1.e-5)&&
            FMath::IsFinite(R.Ledger.Applied.Z)&&FMath::IsFinite(R.Ledger.Torque.X));
        TestTrue(TEXT("Steep wall support is rejected as a drivable step"),
            R.Patch[0].NormalZ>.9&&R.Tires[0].TravelM<=.1201);
        Print(TEXT("PATCH"),FString::Printf(TEXT("steep_wall load_sum=%.1f travel=%.4f normal_z=%.3f"),
            R.Ledger.NormalSumN,R.Tires[0].TravelM,R.Patch[0].NormalZ));
        {
            // Partial 0.3 m step: only the low road samples support the wheel;
            // the raised step/barrier samples are excluded (no wall climb).
            auto StepHeight=[&](FVector P,double& Beyond)
            {
                Beyond=-1.;
                return P.X>.10 ? .30 : 0.;
            };
            FBody StepBody=MakeBody(-1.45,.5,0.);
            TourUltra::FBattery StepPack;
            TourUltra::FVehicleState StepVS;
            FControls StepCtl;
            FResult StepR;
            Solve(StepBody,StepCtl,StepPack,1./960.,1,StepHeight,
                [](int32,double,const FBody&,const FPoint*,const FResult&){},StepR,&StepVS);
            TestTrue(TEXT("Partial 0.3 m step/barrier does not produce a wall-climb load spike"),
                StepR.Ledger.NormalSumN<CarMass*9.81*1.5);
            TestTrue(TEXT("Partial 0.3 m step support stays finite and bounded"),
                StepR.Ledger.Validate(1.e-5)&&StepR.Tires[0].TravelM<=.1201);
            Print(TEXT("PATCH"),FString::Printf(TEXT("step0p3_partial load_sum=%.1f travel=%.4f normal_z=%.3f"),
                StepR.Ledger.NormalSumN,StepR.Tires[0].TravelM,StepR.Patch[0].NormalZ));
        }
    }

    // 8. Drop/landing, low-speed stationary kerb edge and rumble strip.
    {
        // Drop from 0.5 m above flat ground; footprint active; must settle and stay bounded.
        TourContactGeometry::FTriangleField Flat;
        AddQuadM(Flat,-5.,5.,-5.,5.,0.);
        Flat.BuildCells();
        FBody B=MakeBody(0.,1.0,0.);
        TourUltra::FBattery Pack;
        TourUltra::FVehicleState VS;
        double MinZ=1.e9,MaxLoad=0.,MaxTravel=0.;
        bool bFinite=true;
        for (int32 K=0; K<960; ++K)
        {
            FControls C;
            FResult R;
            Solve(B,C,Pack,1./960.,1,
                [&](FVector P,double& Beyond){ Beyond=-1.; bool bHit=false;
                    return Flat.SamplePointM(P,-10000.,bHit); },
                [&](int32,double,const FBody&,const FPoint*,const FResult&){},R,&VS);
            B.Advance(R.Force,R.Torque,1./960.);
            MinZ=FMath::Min(MinZ,B.X.Z);
            MaxLoad=FMath::Max(MaxLoad,R.Ledger.NormalSumN);
            for (int32 I=0; I<4; ++I) MaxTravel=FMath::Max(MaxTravel,FMath::Abs(R.Tires[I].TravelM));
            if (!FMath::IsFinite(B.X.Z)||!FMath::IsFinite(R.Ledger.Applied.Z)) bFinite=false;
        }
        TestTrue(TEXT("Drop landing finite and settled"),bFinite&&B.X.Z>.3&&B.X.Z<.7&&
            FMath::Abs(B.V.Z)<.05&&MaxTravel<=.1201);
        TestTrue(TEXT("Drop landing peak load bounded"),MaxLoad>0.&&MaxLoad<CarMass*9.81*4.);
        Print(TEXT("PATCH"),FString::Printf(TEXT("drop_landing final_z=%.4f final_vz=%.4f max_load=%.1f max_travel=%.4f"),
            B.X.Z,B.V.Z,MaxLoad,MaxTravel));

        // Stationary/low-speed detection on a kerb edge under the footprint but
        // not under the center point.
        FKerbField Kerb;
        int32 StationaryMiss=0;
        for (double Speed : {0.,.5,5.,15.})
        {
            for (int32 Phase=0; Phase<16; ++Phase)
            {
                const double X=-1.55-.10-double(Phase)*.002; // front-left center is left of strip [0,.05]
                bool bHit=false;
                for (int32 Tick=0; Tick<4; ++Tick)
                {
                    FBody Bs=MakeBody(X+Speed*Tick/960.,.5,Speed);
                    TourUltra::FBattery P2;
                    TourUltra::FVehicleState V2;
                    FControls C2;
                    FResult R2;
                    SolveClassifiedFootprint(Bs,C2,P2,1./960.,1,
                        [&](FVector P,double& Beyond){ Beyond=-1.; bool bHit2=false;
                            return Kerb.Field.SamplePointM(P,-10000.,bHit2); },
                        [](int32,double,const FBody&,const FPoint*,const FResult&){},R2,&V2,
                        [&](const FPoint& P){ return Kerb.Classify(P.Ground); },
                        [&](const FVector& Center,const FVector& LongAxis,const FVector& LatAxis,
                            double HL,double HW,TourContactGeometry::FFootprint& Out)
                        {
                            Out=TourContactGeometry::FFootprint();
                            Out.Center=Center; Out.LongAxis=LongAxis; Out.LatAxis=LatAxis;
                            Out.HalfLengthM=HL; Out.HalfWidthM=HW;
                            bool bHit2=false;
                            Out.CenterHeightM=Kerb.Field.SamplePointM(Center,-10000.,bHit2);
                            Out.CenterSurfaceKind=Kerb.Classify(Center);
                            TourContactGeometry::FTriangleField::FRectResult RR;
                            Kerb.Field.QueryRectangle(Center,LongAxis,LatAxis,HL,HW,-10000.,false,RR);
                            for (int32 K=0; K<RR.Count&&Out.Count<TourContactGeometry::MaxFootprintSamples; ++K)
                            {
                                auto S=RR.Samples[K];
                                S.SurfaceKind=Kerb.Classify(S.Ground); S.Beyond=-1.;
                                Out.Samples[Out.Count++]=S;
                            }
                            Out.MinHeightM=RR.MinHeightM; Out.MaxHeightM=RR.MaxHeightM;
                            Out.bOverlapHit=RR.bSweptHit;
                        });
                    bHit|=PatchDetected(R2);
                }
                if (!bHit) ++StationaryMiss;
            }
        }
        TestEqual(TEXT("Stationary/low-speed footprint catches kerb under patch edge"),StationaryMiss,0);
        Print(TEXT("PATCH"),FString::Printf(TEXT("low_speed_kerb cases=64 misses=%d"),StationaryMiss));

        // Rumble strip: 5 cm ribs every 20 cm, 2 cm high; wheel crosses at 30 m/s.
        TourContactGeometry::FTriangleField Rumble;
        double Cursor=-2.;
        for (int32 Rib=0; Rib<20; ++Rib)
        {
            AddQuadM(Rumble,Cursor,Cursor+.05,-2.,2.,.02);
            Cursor+=.20;
        }
        AddQuadM(Rumble,-2.,10.,-2.,2.,0.);
        Rumble.BuildCells();
        double MinH=1.e9,MaxH=-1e9;
        for (int32 K=0; K<240; ++K)
        {
            const FVector Center(-1.+double(K)/960.*30.,0.,0.);
            TourContactGeometry::FTriangleField::FRectResult RR;
            Rumble.QueryRectangle(Center,FVector(1.,0.,0.),FVector(0.,1.,0.),.135,.14,-.05,true,RR);
            for (int32 S=0; S<RR.Count; ++S)
            {
                MinH=FMath::Min(MinH,RR.Samples[S].HeightM);
                MaxH=FMath::Max(MaxH,RR.Samples[S].HeightM);
            }
        }
        TestTrue(TEXT("Rumble strip ribs produce continuous height variation"),MaxH>.015&&MaxH<.021);
        Print(TEXT("PATCH"),FString::Printf(TEXT("rumble_strip height_max=%.4f height_min=%.4f"),MaxH,MinH));
    }

    // 9. Deterministic active-footprint loop: same tick-indexed replay across
    // 30 Hz (32 ticks/frame) and 240 Hz (4 ticks/frame) frame cadences.
    {
        FKerbField Kerb;
        struct FReplayOut { uint64 Digest=0; double Time=0.; FVector Pos=FVector::ZeroVector; };
        auto RunCadence=[&](int32 OuterHz)
        {
            FBody B=MakeBody(-1.55-.8,.5,40.);
            TourUltra::FBattery Pack;
            TourUltra::FVehicleState VS;
            TourContact::FResult Last;
            double Time=0.;
            uint64 Digest=1469598103934665603ull;
            const double H=1./960.;
            const double Dt=1./OuterHz;
            const int32 Substeps=FMath::RoundToInt32(Dt/H);
            const int32 Frames=FMath::RoundToInt32(.4*OuterHz);
            for (int32 Frame=0; Frame<Frames; ++Frame)
            {
                for (int32 J=0; J<Substeps; ++J)
                {
                    const double T=Time;
                    FControls C;
                    C.Pedal=(T>=.05&&T<.25) ? 1. : 0.;
                    C.Steer=(T>=.25) ? .02 : 0.;
                    TourContact::FResult R;
                    SolveClassifiedFootprint(B,C,Pack,H,1,
                        [&](FVector P,double& Beyond){ Beyond=-1.; bool bHit=false;
                            return Kerb.Field.SamplePointM(P,-10000.,bHit); },
                        [](int32,double,const FBody&,const FPoint*,const FResult&){},R,&VS,
                        [&](const FPoint& P){ return Kerb.Classify(P.Ground); },
                        [&](const FVector& Center,const FVector& LongAxis,const FVector& LatAxis,
                            double HL,double HW,TourContactGeometry::FFootprint& Out)
                        {
                            Out=TourContactGeometry::FFootprint();
                            Out.Center=Center; Out.LongAxis=LongAxis; Out.LatAxis=LatAxis;
                            Out.HalfLengthM=HL; Out.HalfWidthM=HW;
                            bool bHit=false;
                            Out.CenterHeightM=Kerb.Field.SamplePointM(Center,-10000.,bHit);
                            Out.CenterSurfaceKind=Kerb.Classify(Center);
                            TourContactGeometry::FTriangleField::FRectResult RR;
                            Kerb.Field.QueryRectangle(Center,LongAxis,LatAxis,HL,HW,-10000.,false,RR);
                            for (int32 K=0; K<RR.Count&&Out.Count<TourContactGeometry::MaxFootprintSamples; ++K)
                            {
                                auto S=RR.Samples[K];
                                S.SurfaceKind=Kerb.Classify(S.Ground); S.Beyond=-1.;
                                Out.Samples[Out.Count++]=S;
                            }
                            Out.MinHeightM=RR.MinHeightM; Out.MaxHeightM=RR.MaxHeightM;
                            Out.bOverlapHit=RR.bSweptHit;
                        });
                    B.Advance(R.Force,R.Torque,H);
                    Time+=H;
                    const double Values[14]={H,R.Force.X,R.Force.Y,R.Force.Z,R.Torque.X,R.Torque.Y,R.Torque.Z,
                        Pack.Soc,B.X.X,B.X.Y,B.X.Z,B.V.X,B.V.Y,B.V.Z};
                    Digest=TourPhysics::HashDoubles(Values,UE_ARRAY_COUNT(Values),Digest);
                    Digest^=TourPhysics::HashBody(Time,B.X,B.V,B.R,C.Steer)+0x9e3779b97f4a7c15ull+(Digest<<6)+(Digest>>2);
                    Last=R;
                }
            }
            (void)Last;
            FReplayOut O;
            O.Digest=Digest; O.Time=Time; O.Pos=B.X;
            return O;
        };
        const auto A=RunCadence(30);
        const auto C=RunCadence(240);
        TestEqual(TEXT("Active footprint replay digest is cadence-identical"),A.Digest,C.Digest);
        TestTrue(TEXT("Active footprint replay pose is cadence-identical"),
            A.Pos.Equals(C.Pos,0.)&&A.Time==C.Time);
        Print(TEXT("PATCH"),FString::Printf(TEXT("cadence_replay hz=30/240 time=%.4f x=%.6f digest=%llu identical=%d"),
            A.Time,A.Pos.X,(unsigned long long)A.Digest,int32(A.Digest==C.Digest)));
    }
    return true;
}
#endif
