#pragma once

#include "CoreMinimal.h"
#include "Commandlets/Commandlet.h"
#include "CookSuzukaNanite.generated.h"

/**
 * Offline editor commandlet that cooks Suzuka Circuit Wave 2 visual barriers
 * (Armco guardrails + continuous 1.35 m overpass concrete Jersey parapets, FIA tyre walls),
 * 3D Crossover Bridge box-girder/abutments/retaining walls, 8 m FarTerrain, and 2.67 m
 * overpass-excluded NearTerrain into spatially partitioned Nanite UStaticMesh assets under
 * /Game/Track/Suzuka/Nanite and writes Content/Suzuka/VenueNanite.manifest.
 *
 * Run via:
 *   UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -nosound -unattended \
 *       -nosplash -nop4 -run=CookSuzukaNanite
 * or:
 *   mise exec -- python Tools/Track/Suzuka/CookSuzukaNanite.py
 */
UCLASS()
class UCookSuzukaNaniteCommandlet : public UCommandlet
{
	GENERATED_BODY()

public:
	UCookSuzukaNaniteCommandlet();
	virtual int32 Main(const FString& Params) override;
};
