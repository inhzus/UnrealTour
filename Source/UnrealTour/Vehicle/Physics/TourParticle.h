#pragma once
#include "TourContact.h"
#include "Chaos/SimCallbackObject.h"
#include "PBDRigidsSolver.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"

namespace TourContact
{
inline FBody Read(Chaos::FRigidBodyHandle_Internal& Body,double Gravity,double MassKg=TourUltra::FSpec::Mass)
{
    // Single symmetric box centered at COM, inertia axes aligned with chassis.
    FBody Out{Body.GetX()*.01,Body.GetV()*.01,Body.GetW(),Body.GetR(),FVector(Body.I())*.0001,Gravity};
    Out.MassKg=MassKg;
    return Out;
}
inline void Commit(Chaos::FRigidBodyHandle_Internal& Body,const FResult& R,double Dt)
{
    // Chaos consumes and clears both impulses on this specific solver step.
    // Preserve any external impulses and never write the actual pose or velocity.
    Body.SetLinearImpulse(Body.LinearImpulse()+R.Force*(100.*Dt),false,false);
    Body.SetAngularImpulse(Body.AngularImpulse()+R.Torque*(10000.*Dt),false,false);
}
}
