#include "TourSurface.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

// Stage 9 acceptance: surface/material table, wetness, slope loads, kerb
// rumble, floor contact limit, barrier response and surface classification.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourSurfaceContactTest,"UnrealTour.Drive.SurfaceContact",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourSurfaceContactTest::RunTest(const FString&)
{
    using namespace TourSurface;
    const auto Print=[](const FString& Text){ UE_LOG(LogTemp,Display,TEXT("TOUR SURFACE %s"),*Text); };
    // 1. Material table / wetness / environment.
    {
        const FSurfaceMaterial Dry=Lookup(ESurface::Asphalt);
        const FSurfaceMaterial Kerb=Lookup(ESurface::Kerb);
        const FSurfaceMaterial Wet=Lookup(ESurface::WetAsphalt);
        const FSurfaceMaterial Gravel=Lookup(ESurface::Gravel);
        const FSurfaceMaterial Grass=Lookup(ESurface::Grass);
        const FSurfaceMaterial Wall=Lookup(ESurface::Wall);
        Print(FString::Printf(TEXT("mu dry=%.3f kerb=%.3f wet=%.3f gravel=%.3f grass=%.3f wall=%.3f"),
            Dry.Mu,Kerb.Mu,Wet.Mu,Gravel.Mu,Grass.Mu,Wall.Mu));
        TestTrue(TEXT("Surface friction ordering"),Dry.Mu>Kerb.Mu&&Kerb.Mu>Wet.Mu&&Wet.Mu>Gravel.Mu&&Gravel.Mu>Grass.Mu);
        TestTrue(TEXT("Rolling resistance ordering"),
            Dry.RollingResistance<Kerb.RollingResistance&&Kerb.RollingResistance<Wet.RollingResistance&&
            Wet.RollingResistance<Grass.RollingResistance&&Grass.RollingResistance<Gravel.RollingResistance);
        TestTrue(TEXT("Kerb has rumble, asphalt does not"),Kerb.KerbRumbleM>0.&&Kerb.KerbFreqHz>0.&&Dry.KerbRumbleM==0.);
        TestTrue(TEXT("Wall material has bounded restitution and friction"),
            Wall.Restitution>=0.&&Wall.Restitution<=.6&&Wall.WallFriction>=0.&&Wall.WallFriction<=1.);
        double Prev=Dry.Mu;
        bool bMono=true;
        for (double W : {.25,.5,.75,1.})
        {
            const double Mu=Lookup(ESurface::Asphalt,W).Mu;
            if (Mu>Prev+1e-12) bMono=false;
            Prev=Mu;
        }
        TestTrue(TEXT("Wetness reduces dry asphalt friction monotonically"),bMono);
        FEnvironment Env;
        Env.Wetness=0.;
        Env.RubberLevel=1.;
        const double Rubber=EffectiveMaterial(ESurface::Asphalt,Env).Mu;
        Env.RubberLevel=0.;
        Env.TrackTempC=95.;
        const double Hot=EffectiveMaterial(ESurface::Asphalt,Env).Mu;
        TestTrue(TEXT("Rubbered line raises grip and track temperature shifts it mildly"),
            Rubber>Dry.Mu&&Rubber<Dry.Mu*1.1&&Hot>Dry.Mu*.97&&Hot<Dry.Mu*1.05);
        Print(FString::Printf(TEXT("env rubber_mu=%.4f hot_mu=%.4f"),Rubber,Hot));
    }
    // 2. Surface classification.
    {
        TestTrue(TEXT("Paved road classifies as asphalt"),Classify(true,0.,0.)==ESurface::Asphalt);
        TestTrue(TEXT("Kerb classifies as kerb"),Classify(false,1.,.2)==ESurface::Kerb);
        TestTrue(TEXT("Off-road gravel classifies as gravel"),Classify(false,0.,.5,true)==ESurface::Gravel);
        TestTrue(TEXT("Off-road grass classifies as grass"),Classify(false,0.,.5,false)==ESurface::Grass);
    }
    // 3. Slope / camber load and force.
    {
        const double Mass=2000.,G=9.81,Slope=FMath::DegreesToRadians(10.),Mu=1.1;
        const auto S=EvaluateSlope(Mass,Slope,Mu,G);
        const double ExpectedAccel=G*FMath::Sin(Slope),ExpectedNormal=Mass*G*FMath::Cos(Slope);
        Print(FString::Printf(TEXT("slope10 accel=%.4f normal=%.1f friction=%.1f"),
            S.DownhillAccelMps2,S.NormalLoadN,S.FrictionCapacityN));
        TestTrue(TEXT("Downhill acceleration matches g sin(theta)"),
            FMath::Abs(S.DownhillAccelMps2-ExpectedAccel)<1e-6);
        TestTrue(TEXT("Normal load matches m g cos(theta)"),
            FMath::Abs(S.NormalLoadN-ExpectedNormal)<1e-4);
        TestTrue(TEXT("Friction capacity equals mu times normal load"),
            FMath::Abs(S.FrictionCapacityN-Mu*ExpectedNormal)<1e-4);
        const auto Lat=EvaluateSlope(Mass,0.,Mu,G,FMath::DegreesToRadians(5.));
        TestTrue(TEXT("Lateral slope produces lateral acceleration and retains normal load"),
            FMath::Abs(Lat.LateralAccelMps2-G*FMath::Sin(FMath::DegreesToRadians(5.)))<1e-6&&Lat.NormalLoadN>0.);
        const auto Edge=EvaluateSlope(Mass,4.,Mu,G,4.);
        TestTrue(TEXT("Extreme slope stays finite"),FMath::IsFinite(Edge.NormalLoadN)&&Edge.NormalLoadN>=0.);
    }
    // 4. Kerb rumble.
    {
        const auto Asphalt=EvaluateKerb(ESurface::Asphalt,30.,0.,5000.);
        TestTrue(TEXT("No kerb rumble on asphalt"),Asphalt.VerticalForceN==0.&&Asphalt.AmplitudeM==0.);
        const auto K30=EvaluateKerb(ESurface::Kerb,30.,0.,5000.);
        const auto K90=EvaluateKerb(ESurface::Kerb,90.,0.,5000.);
        const auto Zero=EvaluateKerb(ESurface::Kerb,0.,0.,5000.);
        Print(FString::Printf(TEXT("kerb30 f=%.2fHz amp=%.4fm v=%.3fmps F=%.1fN; kerb90 f=%.2fHz amp=%.4fm F=%.1fN"),
            K30.FrequencyHz,K30.AmplitudeM,K30.VerticalSpeedMps,K30.VerticalForceN,
            K90.FrequencyHz,K90.AmplitudeM,K90.VerticalForceN));
        TestTrue(TEXT("Kerb rumble is active and bounded at 30 m/s"),
            K30.FrequencyHz>5.&&K30.FrequencyHz<60.&&K30.AmplitudeM>.005&&K30.AmplitudeM<.06&&
            FMath::Abs(K30.VerticalForceN)<=2500.+1e-6&&FMath::IsFinite(K30.VerticalSpeedMps));
        TestTrue(TEXT("Higher speed increases rumble frequency and amplitude"),
            K90.FrequencyHz>K30.FrequencyHz&&K90.AmplitudeM>=K30.AmplitudeM);
        TestTrue(TEXT("Standstill kerb gives no rumble"),Zero.FrequencyHz==0.&&Zero.VerticalForceN==0.);
        const auto Phase=EvaluateKerb(ESurface::Kerb,30.,UE_DOUBLE_PI,5000.);
        TestTrue(TEXT("Rumble responds to phase"),FMath::Abs(Phase.VerticalForceN-K30.VerticalForceN)>.1);
    }
    // 5. Floor contact limit.
    {
        FFloorConfig C;
        const auto Nominal=EvaluateFloor(.10,0.,0.,0.,0.,C);
        TestTrue(TEXT("Floor does not touch at nominal ride height"),
            !Nominal.bTouching&&Nominal.NormalForceN==0.&&Nominal.DragForceN==0.);
        const auto Low=EvaluateFloor(.015,0.,0.,0.,0.,C);
        TestTrue(TEXT("Floor touches below clearance"),Low.bTouching&&Low.NormalForceN>0.&&
            FMath::Abs(Low.FrontForceN+Low.RearForceN-Low.NormalForceN)<1e-6&&
            Low.NormalForceN<=2.*C.MaxForceN);
        const auto Lower=EvaluateFloor(.005,0.,0.,0.,0.,C);
        TestTrue(TEXT("Deeper contact produces more force"),Lower.NormalForceN>Low.NormalForceN&&
            Lower.NormalForceN<=2.*C.MaxForceN+1e-6);
        // Pitch dive loads the front floor.
        const auto Dive=EvaluateFloor(.04,FMath::DegreesToRadians(2.),0.,0.,20.,C);
        Print(FString::Printf(TEXT("floor low_F=%.1f dive_front=%.4f dive_rear=%.4f dive_F=%.1f drag=%.1f"),
            Low.NormalForceN,Dive.FrontRideHeightM,Dive.RearRideHeightM,Dive.NormalForceN,Dive.DragForceN));
        TestTrue(TEXT("Pitch dive lowers front ride height"),Dive.FrontRideHeightM<Dive.RearRideHeightM);
        TestTrue(TEXT("Floor drag is non-negative and only when touching"),
            Dive.DragForceN>=0.&&
            EvaluateFloor(.025,0.,0.,0.,20.,C).DragForceN==0.);
        const auto Damped=EvaluateFloor(.02,0.,0.,-1.,10.,C);
        TestTrue(TEXT("Compression velocity adds damping force"),Damped.NormalForceN>EvaluateFloor(.02,0.,0.,0.,10.,C).NormalForceN);
        TestTrue(TEXT("Floor forces stay finite and non-negative"),
            FMath::IsFinite(Damped.NormalForceN)&&Damped.DragForceN>=0.&&Damped.FrontRideHeightM>=0.);
    }
    // 6. Barrier restitution and friction.
    {
        const FVector Normal(0.,1.,0.);
        const FVector In(10.,-5.,0.);
        const auto R=ReflectBarrier(In,Normal,1500.,.4,.3);
        Print(FString::Printf(TEXT("barrier out=(%.3f,%.3f,%.3f) loss=%.1fJ Jn=%.1f Jt=%.1f"),
            R.Velocity.X,R.Velocity.Y,R.Velocity.Z,R.EnergyLossJ,R.NormalImpulseJ,R.TangentialImpulseJ));
        TestTrue(TEXT("Restitution reflects normal velocity"),FMath::IsNearlyEqual(R.Velocity.Y,2.,1e-6));
        TestTrue(TEXT("Friction reduces tangential velocity"),R.Velocity.X>0.&&R.Velocity.X<10.);
        TestTrue(TEXT("Barrier impact does not add energy"),R.EnergyLossJ>0.&&R.Velocity.SizeSquared()<In.SizeSquared());
        const auto Dead=ReflectBarrier(In,Normal,1500.,0.,0.);
        TestTrue(TEXT("Zero restitution stops normal velocity"),FMath::Abs(Dead.Velocity.Y)<1e-9);
        const auto Clamped=ReflectBarrier(In,Normal,1500.,5.,0.);
        TestTrue(TEXT("Restitution clamps to 0.6"),FMath::IsNearlyEqual(Clamped.Velocity.Y,3.,1e-6));
        const auto Sticking=ReflectBarrier(In,Normal,1500.,.2,1.);
        TestTrue(TEXT("High friction can stop sliding without reversing it"),
            Sticking.Velocity.X>=0.&&Sticking.Velocity.X<=In.X);
        const auto Away=ReflectBarrier(FVector(5.,3.,0.),Normal,1500.,.4,.5);
        TestTrue(TEXT("Separating body is unchanged"),Away.Velocity.Equals(FVector(5.,3.,0.),0.)&&Away.EnergyLossJ==0.);
    }
    return true;
}
#endif
