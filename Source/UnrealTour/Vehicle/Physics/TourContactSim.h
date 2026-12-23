#pragma once
#include "TourContact.h"

class ATourDriver;
struct FTourContactSim
{
    explicit FTourContactSim(ATourDriver& Driver);
    void Stop();
    bool Begin(bool Active,int32 Edge,const TourContact::FControls& Controls);
    void Finish(double Dt);
    int32 Contacts=4;
    double Slip=0.,Kerb=0.,Beyond[4]={},Amount[4]={};
    int32 SubstepsLast=0;
    TourUltra::FContact Patches[4];
private:
    ATourDriver& Car;
    class FTourContactCallback* Callback=nullptr;
    TSharedPtr<const struct FTourTiles> Tiles;
    uint64 Serial=0;
    bool bActive=false;
};
