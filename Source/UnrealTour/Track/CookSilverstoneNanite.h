#pragma once

#include "CoreMinimal.h"
#include "Commandlets/Commandlet.h"
#include "CookSilverstoneNanite.generated.h"

/**
 * Offline editor commandlet that cooks Silverstone Venue.bin static venue
 * structures, masked wire catch-fencing/lattices, guardrails, tyre walls, and
 * architectural glazing into spatially partitioned Nanite UStaticMesh assets
 * under /Game/Track/Silverstone/Nanite with Lumen Surface Cache cards and Mesh
 * Distance Fields.
 *
 * Run via:
 *   UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -nosound -unattended \
 *       -nosplash -nop4 -run=CookSilverstoneNanite
 * or:
 *   mise exec -- python Tools/Track/CookSilverstoneNanite.py
 */
UCLASS()
class UCookSilverstoneNaniteCommandlet : public UCommandlet
{
	GENERATED_BODY()

public:
	UCookSilverstoneNaniteCommandlet();
	virtual int32 Main(const FString& Params) override;
};
