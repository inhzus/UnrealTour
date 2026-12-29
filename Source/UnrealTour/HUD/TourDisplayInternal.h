#pragma once

// Lightweight umbrella header preserving include compatibility for all HUD & Menu translation units.
// Modular internal headers (HUD & UI 2.0 Wave 1):
//   - TourHudPalette.h       : Scheme A2 & RaceHud color tokens + tyre thermal ramp
//   - TourHudViewContracts.h : Pure HUD layout, 9-anchor viewport, Delta Bar, standings & modal view contracts
//   - TourHudFontCache.h     : O(1) HUD font metrics & FShapedGlyphSequence batch cache
//   - TourHudPanel.h         : Frame-safe bounded rounded-brush cache & FPanel (emits FSlateDrawElement::MakeShapedText)
#include "TourHudPalette.h"
#include "TourHudViewContracts.h"
#include "TourHudFontCache.h"
#include "TourHudPanel.h"
