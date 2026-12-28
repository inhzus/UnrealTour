#pragma once

#include "CoreMinimal.h"
#include "Commandlets/Commandlet.h"
#include "CookMonzaNanite.generated.h"

/**
 * Offline editor commandlet that cooks Autodromo Nazionale Monza visual barriers
 * (Armco guardrails, FIA tyre walls), concrete structures, >= 6.8 km FarTerrain,
 * and 4.0 m watertight NearTerrain into spatially partitioned Nanite UStaticMesh assets
 * under /Game/Track/Monza/Nanite and writes Content/Monza/VenueNanite.manifest.
 *
 * Run via:
 *   UnrealEditor-Cmd.exe UnrealTour.uproject -RenderOffScreen -nullrhi -nosound -unattended \
 *       -nosplash -nop4 -run=CookMonzaNanite
 * or:
 *   mise exec -- python Tools/Track/Monza/CookMonzaNanite.py
 */
UCLASS()
class UCookMonzaNaniteCommandlet : public UCommandlet
{
	GENERATED_BODY()

public:
	UCookMonzaNaniteCommandlet();
	virtual int32 Main(const FString& Params) override;
};
