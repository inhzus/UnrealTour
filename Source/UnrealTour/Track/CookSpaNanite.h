#pragma once

#include "CoreMinimal.h"
#include "Commandlets/Commandlet.h"
#include "CookSpaNanite.generated.h"

/**
 * Offline editor commandlet that cooks Spa-Francorchamps Stage 1 visual barriers
 * (Armco guardrails, FIA tyre walls), landmark massing (F1/Endurance pits, Eau Rouge
 * grandstand, La Source stand, S/F gantry), and base Ardennes 3D terrain skirt into
 * spatially partitioned Nanite UStaticMesh assets under /Game/Track/Spa/Nanite and
 * writes Content/Spa/VenueNanite.manifest.
 *
 * Run via:
 *   UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -nosound -unattended \
 *       -nosplash -nop4 -run=CookSpaNanite
 * or:
 *   mise exec -- python Tools/Track/Spa/CookSpaNanite.py
 */
UCLASS()
class UCookSpaNaniteCommandlet : public UCommandlet
{
	GENERATED_BODY()

public:
	UCookSpaNaniteCommandlet();
	virtual int32 Main(const FString& Params) override;
};
