#include "../HUD/TourDisplayInternal.h"
#include "../HUD/TourSlatePauseMenu.h"
#include "../HUD/TourSlateRaceResults.h"
#include "../HUD/TourSlateAIGrid.h"
#include "TourLocalization.h"
#include "TourMenuStage.h"
#include "Engine/Canvas.h"
#include "Engine/GameViewportClient.h"
#include "HAL/PlatformTime.h"
#include "Widgets/Layout/SBackgroundBlur.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Layout/SScaleBox.h"
#include "Widgets/SOverlay.h"
#include "Animation/CurveSequence.h"

namespace TourSlateInternal
{
    inline bool AreasEqual(const TourUI::FArea& A, const TourUI::FArea& B)
    {
        return A.X == B.X && A.Y == B.Y && A.W == B.W && A.H == B.H;
    }

    struct FSlateMenuSnapshot
    {
        int32 Page = -1;
        FIntPoint CanvasSize = FIntPoint::ZeroValue;
        bool bInMenu = false;
        uint8 Language = 0;
        uint8 InputDevice = 0;
        // Menu pages (0..2)
        int32 Vehicle = -1;
        int32 Paint = -1;
        int32 Track = -1;
        int32 Variation = -1;
        int32 MapView = -1;
        int32 Focus = -1;
        int32 RaceMode = -1;
        int32 LapCount = -1;
        int32 AICount = -1;
        int32 AiDifficulty = -1;
        bool bUseCustomAILineup = false;
        uint32 AIVehiclePoolMask = 0;
        uint32 AILineupSeed = 0;
        TArray<ETourVehicleId> AIVehicleSlots;
        bool bAILineupOpen = false;
        uint8 AILineupZone = 0;
        int32 AILineupPoolIdx = -1;
        int32 AILineupActionIdx = -1;
        int32 AILineupSlotIdx = -1;
        int32 AILineupAxisIdx = -1;
        TStaticArray<TourSettings::FAiSlotPersonalityOverride, TourSettings::FTourSettings::AiPersonalitySlotCount> AiSlotPersonalities;
        bool bMenuDetails = false;
        bool bMenuQuitConfirm = false;
        bool bMenuQuitConfirmSelectQuit = false;
        bool bMenuStartTransitionPending = false;
        bool bMenuStatusActive = false;
        FString MenuStatusText;
        // Settings page (3)
        int32 SettingsCategory = -1;
        int32 SettingsSelection = -1;
        int32 SettingsFocusZone = -1;
        int32 SettingsActionButton = -1;
        bool bSettingsDirty = false;
        TourSettings::FSettingsContext SettingsContext;
        TourSettings::FTourSettings SettingsDraft;
        FString SettingsStatus;
        bool bDlssAvail = false;
        bool bRrAvail = false;
        bool bReflexAvail = false;
        bool bFgAvail = false;
        bool bRealTimePresent = false;
        int32 AppliedUpscalerMode = 0;
        bool bAppliedDlss = false;
        float AppliedScreenPct = 0.f;
        bool bAppliedRr = false;
        bool bAppliedReflex = false;
        int32 AppliedFg = 0;

        static FSlateMenuSnapshot Capture(const ATourDriver& Driver, int32 InPage, const FIntPoint& InCanvasSize)
        {
            FSlateMenuSnapshot S;
            S.Page = InPage;
            S.CanvasSize = InCanvasSize;
            S.bInMenu = Driver.IsInMenu();
            S.Language = static_cast<uint8>(TourLoc::GetLanguage());
            S.InputDevice = static_cast<uint8>(TourInput::GetActiveDevice());
            if (InPage == 3)
            {
                const auto& M = Driver.SettingsMenu;
                S.SettingsCategory = M.Category;
                S.SettingsSelection = M.Selection;
                S.SettingsFocusZone = int32(M.FocusZone);
                S.SettingsActionButton = int32(M.ActionButton);
                S.bSettingsDirty = M.bDirty;
                S.SettingsContext = M.Context;
                S.SettingsDraft = M.Draft;
                S.SettingsStatus = Driver.SettingsStatus;
                S.bDlssAvail = Driver.CachedUpscalingCaps.bDlssAvailable;
                S.bRrAvail = Driver.CachedUpscalingCaps.bRayReconstructionAvailable;
                S.bReflexAvail = Driver.CachedUpscalingCaps.bReflexAvailable;
                S.bFgAvail = Driver.CachedUpscalingCaps.bFrameGenerationAvailable;
                S.bRealTimePresent = Driver.CachedUpscalingCaps.bRealTimePresent;
                S.AppliedUpscalerMode = int32(Driver.LastUpscalingApply.AppliedMode);
                S.bAppliedDlss = Driver.LastUpscalingApply.bDlssActive;
                S.AppliedScreenPct = Driver.LastUpscalingApply.AppliedScreenPercentage;
                S.bAppliedRr = Driver.LastUpscalingApply.bRayReconstructionActive;
                S.bAppliedReflex = Driver.LastUpscalingApply.bReflexActive;
                S.AppliedFg = Driver.LastUpscalingApply.AppliedFrameGeneration;
            }
            else if (InPage >= 0 && InPage < 3)
            {
                const auto& M = Driver.Menu;
                S.Vehicle = M.Vehicle;
                S.Paint = M.Paint;
                S.Track = M.Track;
                S.Variation = M.Variation;
                S.MapView = int32(M.MapView);
                S.Focus = M.Focus;
                S.RaceMode = int32(M.RaceMode);
                S.LapCount = M.LapCount;
                S.AICount = M.AICount;
                S.AiDifficulty = int32(Driver.Settings.AiDifficulty);
                S.bUseCustomAILineup = M.bUseCustomAILineup;
                S.AIVehiclePoolMask = M.AIVehiclePoolMask;
                S.AILineupSeed = M.AILineupSeed;
                S.AIVehicleSlots = M.AIVehicleSlots;
                S.bAILineupOpen = Driver.AILineupOverlay.bOpen;
                S.AILineupZone = uint8(Driver.AILineupOverlay.Zone);
                S.AILineupPoolIdx = Driver.AILineupOverlay.PoolIndex;
                S.AILineupActionIdx = Driver.AILineupOverlay.ActionIndex;
                S.AILineupSlotIdx = Driver.AILineupOverlay.SlotIndex;
                S.AILineupAxisIdx = Driver.AILineupOverlay.AxisIndex;
                S.AiSlotPersonalities = Driver.Settings.AiSlotPersonalities;
                S.bMenuDetails = Driver.bMenuDetails;
                S.bMenuQuitConfirm = Driver.bMenuQuitConfirm;
                S.bMenuQuitConfirmSelectQuit = Driver.bMenuQuitConfirmSelectQuit;
                S.bMenuStartTransitionPending = Driver.IsMenuStartTransitionPending();
                S.bMenuStatusActive = TourMenu::HasStatus(M);
                if (S.bMenuStatusActive) S.MenuStatusText = M.Status;
            }
            return S;
        }

        bool Equals(const FSlateMenuSnapshot& O) const
        {
            if (Page != O.Page || CanvasSize != O.CanvasSize || bInMenu != O.bInMenu || Language != O.Language || InputDevice != O.InputDevice) return false;
            if (Page == 3)
            {
                return SettingsCategory == O.SettingsCategory &&
                    SettingsSelection == O.SettingsSelection &&
                    SettingsFocusZone == O.SettingsFocusZone &&
                    SettingsActionButton == O.SettingsActionButton &&
                    bSettingsDirty == O.bSettingsDirty &&
                    SettingsContext == O.SettingsContext &&
                    SettingsStatus == O.SettingsStatus &&
                    bDlssAvail == O.bDlssAvail &&
                    bRrAvail == O.bRrAvail &&
                    bReflexAvail == O.bReflexAvail &&
                    bFgAvail == O.bFgAvail &&
                    bRealTimePresent == O.bRealTimePresent &&
                    AppliedUpscalerMode == O.AppliedUpscalerMode &&
                    bAppliedDlss == O.bAppliedDlss &&
                    FMath::IsNearlyEqual(AppliedScreenPct, O.AppliedScreenPct, 1.e-3f) &&
                    bAppliedRr == O.bAppliedRr &&
                    bAppliedReflex == O.bAppliedReflex &&
                    AppliedFg == O.AppliedFg &&
                    SettingsDraft.Equals(O.SettingsDraft);
            }
            if (Page >= 0 && Page < 3)
            {
                return Vehicle == O.Vehicle &&
                    Paint == O.Paint &&
                    Track == O.Track &&
                    Variation == O.Variation &&
                    MapView == O.MapView &&
                    Focus == O.Focus &&
                    RaceMode == O.RaceMode &&
                    LapCount == O.LapCount &&
                    AICount == O.AICount &&
                    AiDifficulty == O.AiDifficulty &&
                    bUseCustomAILineup == O.bUseCustomAILineup &&
                    AIVehiclePoolMask == O.AIVehiclePoolMask &&
                    AILineupSeed == O.AILineupSeed &&
                    AIVehicleSlots == O.AIVehicleSlots &&
                    bAILineupOpen == O.bAILineupOpen &&
                    AILineupZone == O.AILineupZone &&
                    AILineupPoolIdx == O.AILineupPoolIdx &&
                    AILineupActionIdx == O.AILineupActionIdx &&
                    AILineupSlotIdx == O.AILineupSlotIdx &&
                    AILineupAxisIdx == O.AILineupAxisIdx &&
                    [&]()
                    {
                        for (int32 I = 0; I < TourSettings::FTourSettings::AiPersonalitySlotCount; ++I)
                        {
                            if (!AiSlotPersonalities[I].Equals(O.AiSlotPersonalities[I])) return false;
                        }
                        return true;
                    }() &&
                    bMenuDetails == O.bMenuDetails &&
                    bMenuQuitConfirm == O.bMenuQuitConfirm &&
                    bMenuQuitConfirmSelectQuit == O.bMenuQuitConfirmSelectQuit &&
                    bMenuStartTransitionPending == O.bMenuStartTransitionPending &&
                    bMenuStatusActive == O.bMenuStatusActive &&
                    MenuStatusText == O.MenuStatusText;
            }
            return false;
        }
    };

    struct FSlateHudSnapshot
    {
        FIntPoint CanvasSize = FIntPoint::ZeroValue;
        uint8 Language = 0;
        uint8 InputDevice = 0;
        bool bHud = false;
        bool bShowProximityRadar = true;
        uint8 PerfOverlay = 0;
        bool bPhysicsDebug = false;
        bool bPhysicsDebugCompact = false;
        bool bInspect = false;
        bool bPauseOpen = false;
        int32 PauseSelected = -1;
        int32 PauseHovered = -1;
        bool bResultsOpen = false;
        int32 ResultsFocus = -1;
        int32 FocusCarIndex = -1;
        int32 Gear = -99;
        int32 LapCount = -1;
        bool bLapValid = true;
        uint8 StartPhase = 0;
        int32 StartLitLights = 0;
        bool bBrakeCue = false;
        bool bFinalLap = false;
        bool bCheckered = false;
        uint8 FinishPhase = 0;
        bool bFinishAnimActive = false;
        bool bQualiPbActive = false;
        bool bLeaderFinishedBanner = false;
        bool bRecoverPrompt = false;
        int32 StandingsCount = 0;

        static FSlateHudSnapshot Capture(const ATourDriver& Driver, const FIntPoint& InCanvasSize)
        {
            FSlateHudSnapshot S;
            S.CanvasSize = InCanvasSize;
            S.Language = static_cast<uint8>(TourLoc::GetLanguage());
            S.InputDevice = static_cast<uint8>(TourInput::GetActiveDevice());
            S.bHud = Driver.Settings.bHud;
            S.bShowProximityRadar = Driver.Settings.bShowProximityRadar;
            S.PerfOverlay = static_cast<uint8>(Driver.Settings.PerfOverlay);
            S.bPhysicsDebug = Driver.IsPhysicsDebugOpen();
            S.bPhysicsDebugCompact = Driver.IsPhysicsDebugCompact();
            S.bInspect = Driver.bInspect;
            S.bPauseOpen = Driver.IsPauseMenuOpen();
            if (S.bPauseOpen)
            {
                const auto& PM = Driver.GetPauseMenuState();
                S.PauseSelected = PM.SelectedIndex;
                S.PauseHovered = PM.HoveredIndex;
            }
            S.bResultsOpen = Driver.IsRaceResultsOpen();
            if (S.bResultsOpen)
            {
                S.ResultsFocus = Driver.GetRaceResultsFocusIndex();
            }
            const ATourDriver* View = Driver.GetFocusedCar();
            if (!View) View = &Driver;
            S.FocusCarIndex = Driver.GetFocusCarIndex();
            S.Gear = View->Instruments.Gear;
            S.LapCount = View->Lap.Count;
            S.bLapValid = View->Lap.bValid;
            const auto& StartSeq = Driver.GetStartSequence();
            S.StartPhase = static_cast<uint8>(StartSeq.Phase);
            S.StartLitLights = StartSeq.LitRedLights;
            S.bBrakeCue = Driver.bShowCue && Driver.Cue.bBrake;
            S.bFinalLap = Driver.IsFinalLapActive() && (Driver.GetFinalLapBannerRemainingS() > 0.0);
            S.bCheckered = Driver.IsCheckeredBannerActive();
            const auto& Finish = Driver.GetFinishPresentation();
            S.FinishPhase = static_cast<uint8>(Finish.Phase);
            S.bFinishAnimActive = Finish.bAnimating;
            S.bQualiPbActive = Driver.GetQualifyingPbBanner().bActive;
            S.bLeaderFinishedBanner = Finish.bLeaderFinishedBannerActive;
            S.bRecoverPrompt = Driver.IsTrackRecoveryPromptVisible();
            S.StandingsCount = Driver.GetStandings().Num();
            return S;
        }

        bool Equals(const FSlateHudSnapshot& O) const
        {
            return CanvasSize == O.CanvasSize &&
                Language == O.Language &&
                InputDevice == O.InputDevice &&
                bHud == O.bHud &&
                bShowProximityRadar == O.bShowProximityRadar &&
                PerfOverlay == O.PerfOverlay &&
                bPhysicsDebug == O.bPhysicsDebug &&
                bPhysicsDebugCompact == O.bPhysicsDebugCompact &&
                bInspect == O.bInspect &&
                bPauseOpen == O.bPauseOpen &&
                PauseSelected == O.PauseSelected &&
                PauseHovered == O.PauseHovered &&
                bResultsOpen == O.bResultsOpen &&
                ResultsFocus == O.ResultsFocus &&
                FocusCarIndex == O.FocusCarIndex &&
                Gear == O.Gear &&
                LapCount == O.LapCount &&
                bLapValid == O.bLapValid &&
                StartPhase == O.StartPhase &&
                StartLitLights == O.StartLitLights &&
                bBrakeCue == O.bBrakeCue &&
                bFinalLap == O.bFinalLap &&
                bCheckered == O.bCheckered &&
                FinishPhase == O.FinishPhase &&
                bFinishAnimActive == O.bFinishAnimActive &&
                bQualiPbActive == O.bQualiPbActive &&
                bLeaderFinishedBanner == O.bLeaderFinishedBanner &&
                bRecoverPrompt == O.bRecoverPrompt &&
                StandingsCount == O.StandingsCount;
        }
    };
}

class STourRoot final : public SCompoundWidget
{
public:
    SLATE_BEGIN_ARGS(STourRoot) {}
    SLATE_END_ARGS()
    void Construct(const FArguments&)
    {
        SetCanTick(false);
        Reveal=Sequence.AddCurve(0.f,.19f,ECurveEaseFunction::QuadOut);
    }

    void MarkDirty()
    {
        bForceRepaint = true;
    }

    void Present(ATourDriver& Driver, const FIntPoint& CanvasSize)
    {
        const bool bOwnerChanged = (Owner.Get() != &Driver);
        Owner = &Driver;
        const int Next = Driver.IsSettingsOpen() ? 3 : Driver.IsInMenu() ? int(Driver.MenuPage) : 4;
        const bool bPageChanged = (Page != Next);
        bool bDirty = bForceRepaint || bOwnerChanged || bPageChanged;
        if (bPageChanged)
        {
            Page = Next;
            auto Panels = SNew(SOverlay);
            static FSlateRoundedBoxBrush Fallback(TourUI::RGB(0x09111c, .92f), 16.f);
            auto Blur = [&](TourUI::FArea R, float Radius, float Strength, int32 Kernel, FSlateBrush* FallbackBrush = &Fallback)
            {
                Panels->AddSlot().Padding(FMargin(R.X, R.Y, 1600.f - R.X - R.W, 900.f - R.Y - R.H))
                [SNew(SBackgroundBlur).BlurStrength(Strength).BlurRadius(TOptional<int32>(Kernel))
                    .CornerRadius(FVector4(Radius, Radius, Radius, Radius))
                    .LowQualityFallbackBrush(FallbackBrush)];
            };
            // Cap 4K SBackgroundBlur kernels (96->32, 64->24, 33->16) and keep <= 2 blur
            // passes per menu page; in-race HUD (Page == 4) uses zero blur per HUD-FullOverhaul-Spec.
            if (Page == 3)
            {
                Blur(TourUI::Header, 15, 8.f, 16);
                Blur(TourUI::Drawer, 22, 14.f, 32);
            }
            else if (Page == 1)
            {
                Blur(TourUI::FArea{60, 729, 551, 94}, 16, 8.f, 16);
                Blur(TourUI::FArea{625, 729, 571, 94}, 44, 8.f, 16);
            }
            else if (Page == 0)
            {
                Blur(TourUI::Header, 15, 8.f, 16);
                Blur(TourUI::Dock, 16, 8.f, 16);
            }
            else if (Page == 2)
            {
                Blur(TourUI::FArea{60, 119, 493, 176}, 17, 10.f, 24);
                // Merge adjacent Circuit Layout (1190,123,350,305) & Camera View (1190,442,350,98)
                // into a single right-column blur pass (max 2 blur passes on CIRCUIT).
                Blur(TourUI::FArea{1190, 123, 350, 417}, 18, 12.f, 32);
            }
            ChildSlot[Panels];
            if (Page != 4) Sequence.Play(AsShared());
        }

        const bool bSeqPlaying = (Page < 4) && Sequence.IsPlaying();
        if (bSeqPlaying || bLastSequencePlaying)
        {
            bDirty = true;
        }
        bLastSequencePlaying = bSeqPlaying;

        if (Page == 4)
        {
            // Item 295 (T1.7): Avoid redundant full-HUD Slate invalidations while paused/results
            // are static, and cap high-FPS (>60 Hz) active-driving HUD geometry rebuilds to silky
            // 60 Hz wall-clock cadence (while repainting immediately on any discrete HUD event
            // or during automation tests).
            const TourSlateInternal::FSlateHudSnapshot CurHud = TourSlateInternal::FSlateHudSnapshot::Capture(Driver, CanvasSize);
            const bool bDiscreteChanged = !bHasHudSnapshot || !CurHud.Equals(LastHudSnapshot);
            const bool bNeedAnimRepaint = CurHud.bFinishAnimActive || CurHud.bQualiPbActive || CurHud.bLeaderFinishedBanner;
            if (bDiscreteChanged)
            {
                bDirty = true;
            }
            else if (!bDirty && (bNeedAnimRepaint || (!CurHud.bPauseOpen && !CurHud.bResultsOpen)))
            {
                constexpr double HudRepaintIntervalS = 1.0 / 60.0;
                const double NowS = FPlatformTime::Seconds();
                if (GIsAutomationTesting || (NowS - LastHudPaintTimeS) >= HudRepaintIntervalS)
                {
                    bDirty = true;
                }
            }
            if (bDirty)
            {
                LastHudSnapshot = CurHud;
                bHasHudSnapshot = true;
                LastHudPaintTimeS = FPlatformTime::Seconds();
            }
        }
        else if (!bDirty)
        {
            const TourSlateInternal::FSlateMenuSnapshot Cur = TourSlateInternal::FSlateMenuSnapshot::Capture(Driver, Page, CanvasSize);
            if (!Cur.Equals(LastSnapshot))
            {
                LastSnapshot = Cur;
                bDirty = true;
            }
        }
        else
        {
            LastSnapshot = TourSlateInternal::FSlateMenuSnapshot::Capture(Driver, Page, CanvasSize);
        }

        bPendingInvalidate = bDirty;
    }

    void CommitHover(TourUI::FArea NewHover)
    {
        const bool bHoverChanged = !TourSlateInternal::AreasEqual(Hovered, NewHover);
        Hovered = NewHover;
        if (bPendingInvalidate || bHoverChanged)
        {
            bPendingInvalidate = false;
            bForceRepaint = false;
            Invalidate(EInvalidateWidgetReason::Paint);
        }
    }

    virtual int32 OnPaint(const FPaintArgs& Args,const FGeometry& Geo,const FSlateRect& Clip,
        FSlateWindowElementList& List,int32 Z,const FWidgetStyle& Style,bool Enabled) const override
    {
        Z=SCompoundWidget::OnPaint(Args,Geo,Clip,List,Z,Style,Enabled)+1;
        const auto* Car=Owner.Get();
        if (!Car) return Z;
        const TourUI::FPanel P{Geo,List,Z};
        if (Page==4)
        {
            if (!Car->bInspect && Car->Route.Length>0.)
            {
                const float DrivingAlpha = Car->GetFinishPresentation().DrivingHudAlpha;
                if (DrivingAlpha > 0.01f)
                {
                    P.WithOpacityOffset(DrivingAlpha).Broadcast(*Car);
                }
                P.DrawFinishOverlays(*Car);
            }
            if (Car->IsRaceResultsOpen()) TourRaceResults::Draw(P, *Car);
            else if (Car->IsPauseMenuOpen()) P.PauseMenu(*Car);
        }
        else if (Page==3) P.Settings(*Car);
        else
        {
            P.Menu(*Car);
#if WITH_DEV_AUTOMATION_TESTS
            if (TourRaceResults::IsPreviewOverlayRequested())
            {
                const auto& TrackEntry = TourMenu::GetTrack(Car->Menu);
                const auto& VehEntry = TourVehicleRegistry::GetVehicleSpec(ETourVehicleId::HuracanGt3);
                TourRaceResults::DrawPreviewFixture(P, TrackEntry.CircuitId, VehEntry, 0);
            }
#endif
        }
        if (Hovered.W>0 && !(Page==4 && (Car->IsPauseMenuOpen() || Car->IsRaceResultsOpen())) && !(Page<3 && Car->IsAILineupOpen()))
        {
            if (Page==4)
                P.BoxF(Hovered.X,Hovered.Y,Hovered.W,Hovered.H,TourUI::RGB(0xffffff,0.133f),0.f,4);
            else
                P.Box(Hovered.X,Hovered.Y+Hovered.H-3,Hovered.W,3,TourUI::Lime,1,3);
        }
        if (Page<4 && Sequence.IsPlaying())
            FSlateDrawElement::MakeBox(List,Z+4,Geo.ToPaintGeometry(),FCoreStyle::Get().GetBrush("WhiteBrush"),
                ESlateDrawEffect::None,TourUI::RGB(0x050c16,.35f*(1.f-Reveal.GetLerp())));
        return Z+6;
    }
private:
    TourUI::FArea Hovered{};
    TWeakObjectPtr<ATourDriver> Owner;
    int Page=-1;
    bool bForceRepaint = true;
    bool bPendingInvalidate = true;
    bool bLastSequencePlaying = false;
    bool bHasHudSnapshot = false;
    double LastHudPaintTimeS = 0.0;
    TourSlateInternal::FSlateMenuSnapshot LastSnapshot;
    TourSlateInternal::FSlateHudSnapshot LastHudSnapshot;
    FCurveSequence Sequence;
    FCurveHandle Reveal;
};

void ATourDisplay::EndPlay(const EEndPlayReason::Type Reason)
{
    if (Layer && GetWorld() && GetWorld()->GetGameViewport())
        GetWorld()->GetGameViewport()->RemoveViewportWidgetContent(Layer.ToSharedRef());
    Layer.Reset();
    Root.Reset();
    Super::EndPlay(Reason);
}

void ATourDisplay::DrawHUD()
{
    Super::DrawHUD();
    using namespace TourUI;
    using namespace TourMenu;
    auto* Car=Cast<ATourDriver>(GetOwningPawn());
    auto* Viewport=GetWorld()->GetGameViewport();
    if (!Canvas || !Viewport || !FSlateApplication::IsInitialized()) return;
    TourInput::EnsureInputPreprocessorRegistered();
    const bool bPerfOnly=!Car ? false : (!Car->IsInMenu() && !Car->IsSettingsOpen() &&
        !Car->Settings.bHud && (Car->Settings.PerfOverlay!=TourSettings::EPerfOverlayMode::Off || Car->IsPhysicsDebugOpen()) &&
        !Car->bInspect && Car->Route.Length>0.);
    if (!Car || (!Car->IsSettingsOpen() && !Car->IsPauseMenuOpen() && !Car->IsRaceResultsOpen() && (Car->IsInMenu()?Car->bMenuOverlay:
        ((!Car->Settings.bHud && !bPerfOnly) || Car->bInspect || Car->Route.Length<=0.))))
    {
        if (Layer) Layer->SetVisibility(EVisibility::Collapsed);
        return;
    }
    if (!Root)
    {
        Layer=SNew(SScaleBox).Stretch(EStretch::ScaleToFit)
            [SNew(SBox).WidthOverride(1600).HeightOverride(900)[SAssignNew(Root,STourRoot)]];
        Viewport->AddViewportWidgetContent(Layer.ToSharedRef(),10);
    }
    if (Layer->GetVisibility() != EVisibility::HitTestInvisible)
    {
        Layer->SetVisibility(EVisibility::HitTestInvisible);
        Root->MarkDirty();
    }
    Root->Present(*Car, FIntPoint(Canvas->SizeX, Canvas->SizeY));
    FArea NextHover{};
    struct FHoverCommitGuard
    {
        STourRoot* Target;
        FArea& Area;
        ~FHoverCommitGuard() { if (Target) Target->CommitHover(Area); }
    } CommitGuard{Root.Get(), NextHover};
    const float S=FMath::Min(Canvas->SizeX/1600.f,Canvas->SizeY/900.f);
    const V Offset((Canvas->SizeX-1600*S)/2,(Canvas->SizeY-900*S)/2);
    float MX=0, MY=0;
    const bool Pointer=S>0 && PlayerOwner && PlayerOwner->bShowMouseCursor && PlayerOwner->GetMousePosition(MX,MY);
    if (Car->IsSettingsOpen())
    {
        if (Pointer)
        {
            const V P=(V(MX,MY)-Offset)/S;
            const bool IsCredits=Car->SettingsMenu.Category==int(TourSettings::ECategory::Credits);
            if (!IsCredits && Car->SettingsMenu.bDirty && ApplyBtn.Contains(P)) NextHover=ApplyBtn;
            else if (!IsCredits && ResetBtn.Contains(P)) NextHover=ResetBtn;
            else if (SettingsBackBtn.Contains(P)) NextHover=SettingsBackBtn;
            else if (Car->IsInMenu() && P.Y>=25 && P.Y<=91)
            {
                for (int I=0;I<3;++I)
                {
                    const FArea TabBox{Tabs[I]-70,25,140,66};
                    if (TabBox.Contains(P)) { NextHover=TabBox; break; }
                }
            }
            else if (P.Y>=226 && P.Y<291)
            {
                for (int I=0;I<CategoryCount;++I)
                {
                    const FArea CatBox{Categories[I]-110,226,220,63};
                    if (CatBox.Contains(P)) { NextHover=CatBox; break; }
                }
            }
            else if (!IsCredits && P.X>=96 && P.X<=936 && P.Y>=315 && P.Y<779)
            {
                const int VisRow=int((P.Y-315)/58);
                if (FirstRow(Car->SettingsMenu)+VisRow<Car->SettingsMenu.RowCount())
                    NextHover=FArea{96,318.f+VisRow*58.f,840,52};
            }
        }
        return;
    }
    auto Hit=[&](FName Id,float X,float Y,float W,float H)
    {
        const FArea Bounds{X,Y,W,H};
        if (Pointer && Bounds.Contains((V(MX,MY)-Offset)/S)) NextHover=Bounds;
        AddHitBox(Offset+V(X,Y)*S,V(W,H)*S,Id,true);
    };
    if (!Car->IsInMenu())
    {
        if (Car->IsRaceResultsOpen())
        {
            if (Car->IsRaceResultsInteractive())
            {
                if (Pointer)
                {
                    const V P=(V(MX,MY)-Offset)/S;
                    TourRaceResults::UpdatePointerHover(*Car, float(P.X), float(P.Y));
                    if (PlayerOwner->WasInputKeyJustPressed(EKeys::LeftMouseButton))
                    {
                        TourRaceResults::HandlePointerClick(*Car, float(P.X), float(P.Y));
                    }
                }
                for (int32 I=0;I<TourRaceResults::ButtonCount;++I)
                {
                    const TourRaceResults::EButton Btn = TourRaceResults::EButton(I);
                    const FTourHudRect R = TourRaceResults::ComputeButtonRectSlate(Btn);
                    AddHitBox(Offset+V(R.X,R.Y)*S,V(R.W,R.H)*S,TourRaceResults::ButtonHitBoxName(Btn),true);
                }
            }
            return;
        }
        if (Car->IsPauseMenuOpen())
        {
            if (Pointer)
            {
                const V P=(V(MX,MY)-Offset)/S;
                Car->UpdatePauseMenuPointerHover(float(P.X),float(P.Y));
            }
            for (int32 I=0;I<TourPauseMenu::OptionCount;++I)
            {
                const FTourHudRect R=TourPauseMenu::ComputeRowRectSlate(I);
                AddHitBox(Offset+V(R.X,R.Y)*S,V(R.W,R.H)*S,TourPauseMenu::OptionHitBoxName(TourPauseMenu::EOption(I)),true);
            }
            return;
        }
        if (!Car->Settings.bHud) return;
        const auto& Rows = Car->GetStandings();
        const bool bMulti = Car->IsMultiCarSession();
        const bool bSpectate = Car->IsSpectatorSession();
        const bool bFooter = bSpectate || Car->bAutoDrive;

        if (bSpectate && bMulti && Rows.Num() > 0)
        {
            int32 FocusRowIdx = 0;
            for (int32 I = 0; I < Rows.Num(); ++I)
            {
                if (Rows[I].CarIndex == Car->GetFocusCarIndex()) { FocusRowIdx = I; break; }
            }
            int32 StartIdx = 0, DisplayCount = 0;
            TourHudLayout::ComputeOrderWindow(Rows.Num(), FocusRowIdx, StartIdx, DisplayCount);
            for (int32 I = 0; I < DisplayCount; ++I)
            {
                const auto& Row = Rows[StartIdx + I];
                const float RowY = TourHudLayout::LeftRailTopY + TourHudLayout::OrderHeaderH + float(I) * TourHudLayout::OrderRowH;
                Hit(FName(*FString::Printf(TEXT("SpectateCar%d"), Row.CarIndex)),
                    TourHudLayout::LeftRailX, RowY, TourHudLayout::LeftRailW, TourHudLayout::OrderRowH);
            }
        }

        const FTourHudRect Footer = TourHudLayout::ComputeLeftFooterRect(
            Car->Settings.bHud, bMulti, Rows.Num(), bFooter,
            Car->IsInMenu(), Car->IsSettingsOpen(), Car->bInspect);
        if (Footer.bVisible)
        {
            if (bSpectate)
            {
                Hit("PrevCar", Footer.X, Footer.Y, TourHudLayout::SpectatePrevW, Footer.H);
                if (Car->bAutoDrive)
                {
                    Hit("ExitAutoDrive", Footer.X + TourHudLayout::SpectatePrevW, Footer.Y,
                        TourHudLayout::SpectateExitW, Footer.H);
                }
                Hit("NextCar", Footer.X + TourHudLayout::SpectatePrevW + TourHudLayout::SpectateExitW, Footer.Y,
                    TourHudLayout::SpectateNextW, Footer.H);
            }
            else if (Car->bAutoDrive)
            {
                Hit("ExitAutoDrive", Footer.X, Footer.Y, Footer.W, Footer.H);
            }
        }
        return;
    }
    const bool Home=Car->MenuPage==EPage::Home, Garage=Car->MenuPage==EPage::Vehicle;
    if (Home && Car->bMenuQuitConfirm)
    {
        Hit("QuitConfirmCancel",576,476,210,54);
        Hit("QuitConfirmQuit",814,476,210,54);
        return;
    }
    if (Car->IsAILineupOpen())
    {
        if (Pointer)
        {
            const V P=(V(MX,MY)-Offset)/S;
            TourAIGrid::UpdatePointerHover(*Car, float(P.X), float(P.Y));
            if (PlayerOwner->WasInputKeyJustPressed(EKeys::LeftMouseButton))
            {
                TourAIGrid::HandlePointerClick(*Car, float(P.X), float(P.Y));
            }
        }
        const int32 VehCount = TourVehicleRegistry::All().Num();
        for (int32 I = 0; I < VehCount; ++I)
        {
            const FTourHudRect R = TourAIGrid::ComputePoolChipRectSlate(I, VehCount);
            if (R.bVisible) AddHitBox(Offset+V(R.X,R.Y)*S,V(R.W,R.H)*S,TourAIGrid::PoolChipHitBoxName(I),true);
        }
        for (int32 A = 0; A < TourAIGrid::ActionCount; ++A)
        {
            const FTourHudRect R = TourAIGrid::ComputeActionButtonRectSlate(TourAIGrid::EAction(A));
            if (R.bVisible) AddHitBox(Offset+V(R.X,R.Y)*S,V(R.W,R.H)*S,TourAIGrid::ActionHitBoxName(TourAIGrid::EAction(A)),true);
        }
        const int32 ActiveAi = EffectiveAICount(Car->Menu);
        for (int32 I = 0; I < ActiveAi; ++I)
        {
            const FTourHudRect PrevR = TourAIGrid::ComputeSlotPrevRectSlate(I);
            const FTourHudRect CentR = TourAIGrid::ComputeSlotCenterRectSlate(I);
            const FTourHudRect NextR = TourAIGrid::ComputeSlotNextRectSlate(I);
            if (PrevR.bVisible) AddHitBox(Offset+V(PrevR.X,PrevR.Y)*S,V(PrevR.W,PrevR.H)*S,TourAIGrid::SlotPrevHitBoxName(I),true);
            if (CentR.bVisible) AddHitBox(Offset+V(CentR.X,CentR.Y)*S,V(CentR.W,CentR.H)*S,TourAIGrid::SlotCenterHitBoxName(I),true);
            if (NextR.bVisible) AddHitBox(Offset+V(NextR.X,NextR.Y)*S,V(NextR.W,NextR.H)*S,TourAIGrid::SlotNextHitBoxName(I),true);

            const FTourHudRect PPrevR = TourAIGrid::ComputeSlotPersPrevRectSlate(I);
            const FTourHudRect PCentR = TourAIGrid::ComputeSlotPersCenterRectSlate(I);
            const FTourHudRect PNextR = TourAIGrid::ComputeSlotPersNextRectSlate(I);
            if (PPrevR.bVisible) AddHitBox(Offset+V(PPrevR.X,PPrevR.Y)*S,V(PPrevR.W,PPrevR.H)*S,TourAIGrid::SlotPersPrevHitBoxName(I),true);
            if (PCentR.bVisible) AddHitBox(Offset+V(PCentR.X,PCentR.Y)*S,V(PCentR.W,PCentR.H)*S,TourAIGrid::SlotPersCenterHitBoxName(I),true);
            if (PNextR.bVisible) AddHitBox(Offset+V(PNextR.X,PNextR.Y)*S,V(PNextR.W,PNextR.H)*S,TourAIGrid::SlotPersNextHitBoxName(I),true);
        }
        const FTourHudRect InspPrevR = TourAIGrid::ComputeInspectorPresetPrevRectSlate();
        const FTourHudRect InspNextR = TourAIGrid::ComputeInspectorPresetNextRectSlate();
        const FTourHudRect InspResetR = TourAIGrid::ComputeInspectorResetRectSlate();
        if (InspPrevR.bVisible) AddHitBox(Offset+V(InspPrevR.X,InspPrevR.Y)*S,V(InspPrevR.W,InspPrevR.H)*S,TourAIGrid::InspectorPresetPrevHitBoxName(),true);
        if (InspNextR.bVisible) AddHitBox(Offset+V(InspNextR.X,InspNextR.Y)*S,V(InspNextR.W,InspNextR.H)*S,TourAIGrid::InspectorPresetNextHitBoxName(),true);
        if (InspResetR.bVisible) AddHitBox(Offset+V(InspResetR.X,InspResetR.Y)*S,V(InspResetR.W,InspResetR.H)*S,TourAIGrid::InspectorResetHitBoxName(),true);
        for (int32 A = 0; A < TourAiRadar::AxisCount; ++A)
        {
            const FTourHudRect MinR = TourAIGrid::ComputeInspectorAxisMinusRectSlate(A);
            const FTourHudRect PlsR = TourAIGrid::ComputeInspectorAxisPlusRectSlate(A);
            if (MinR.bVisible) AddHitBox(Offset+V(MinR.X,MinR.Y)*S,V(MinR.W,MinR.H)*S,TourAIGrid::InspectorAxisMinusHitBoxName(A),true);
            if (PlsR.bVisible) AddHitBox(Offset+V(PlsR.X,PlsR.Y)*S,V(PlsR.W,PlsR.H)*S,TourAIGrid::InspectorAxisPlusHitBoxName(A),true);
        }
        return;
    }
    const bool bNoAi = EffectiveAICount(Car->Menu) == 0;
    const bool bFiniteLaps = UsesFiniteLaps(Car->Menu.RaceMode);
    Hit("Home",470,25,140,66); Hit("OpenVehicle",620,25,140,66);
    Hit("OpenTrack",770,25,140,66); Hit("MenuSettings",920,25,140,66);
    Hit(Home?"MenuStart":"Confirm",1216,729,324,94);
    Hit(Home?"MenuQuit":"PageBack",1370,840,170,42);
    if (!Garage && !bNoAi)
    {
        const FTourHudRect Trig = TourAIGrid::ComputeTriggerChipRectSlate(Car->MenuPage);
        if (Trig.bVisible) Hit(TourAIGrid::TriggerHitBoxName(), Trig.X, Trig.Y, Trig.W, Trig.H);
    }
    if (Home)
    {
        Hit("ModePrev",454,729,100,94); Hit("ModeNext",554,729,100,94);
        if (bFiniteLaps) { Hit("LessLaps",660,729,75,94); Hit("MoreLaps",735,729,75,94); }
        Hit("LessAI",816,729,90,94); Hit("MoreAI",906,729,90,94);
        if (!bNoAi) { Hit("DiffPrev",1002,729,94,94); Hit("DiffNext",1096,729,94,94); }
    }
    else if (!Garage)
    {
        if (bFiniteLaps) { Hit("LessLaps",568,729,96,94); Hit("MoreLaps",664,729,96,94); }
        Hit("LessAI",770,729,104,94); Hit("MoreAI",874,729,104,94);
        if (!bNoAi) { Hit("DiffPrev",988,729,101,94); Hit("DiffNext",1089,729,101,94); }
    }
    if (Home || Garage)
    {
        for (int I=0;I<GetVehicle(Car->Menu).Paints.Num();++I)
        {
            const FVector2D Ctr = TourUI::ComputePaintSwatchCenter(Garage, I);
            Hit(FName(*FString::Printf(TEXT("MenuPaint%d"),I)), float(Ctr.X)-19.f, float(Ctr.Y)-19.f, 38.f, 38.f);
        }
    }
    if (Home)
    {
        if (Vehicles().Num()>1) { Hit("MenuVehiclePrev",461,161,38,48); Hit("MenuVehicleNext",500,161,42,48); }
        Hit("GarageCard",60,119,400,124);
        const bool MultiTrack=Tracks().Num()>1;
        const bool MultiVar=GetTrack(Car->Menu).Variations.Num()>1;
        Hit("TrackCard",64,729,MultiTrack?314:382,MultiVar?47:94);
        if (MultiTrack) { Hit("MenuTrackPrev",378,734,32,48); Hit("MenuTrackNext",412,734,34,48); }
        if (MultiVar) { Hit("MenuVariationPrev",170,777,94,42); Hit("MenuVariationNext",265,777,94,42); }
    }
    else if (Garage)
    {
        const int32 NumVeh=Vehicles().Num();
        for (int32 I=0;I<NumVeh;++I)
        {
            const TourUI::FGarageCardRect Card=TourUI::ComputeGarageCardLayout(NumVeh,Car->Menu.Vehicle,I);
            if (!Card.bVisible) continue;
            Hit(FName(*FString::Printf(TEXT("VehicleCard%d"),I)),Card.X,Card.Y,Card.W,Card.H);
        }
        Hit("Details",526,840,198,42);
    }
    else
    {
        if (Tracks().Num()>1) { Hit("MenuTrackPrev",461,166,38,48); Hit("MenuTrackNext",500,166,42,48); }
        for (int I=0;I<int(EMapView::Count);++I)
            Hit(FName(*FString::Printf(TEXT("View%d"),I)),1202.f+111.f*I,478.f,104.f,30.f);
        for (int I=0;I<3;++I)
            Hit(FName(*FString::Printf(TEXT("RaceMode%d"),I)),72+163*I,741,156,70);
        Hit("Details",526,840,218,42);
        Hit("CycleView",752,840,136,42);
    }
}

bool ATourDisplay::HandleSettingsClick(ATourDriver& Car,APlayerController* PC)
{
    using namespace TourUI;
    using namespace TourSettings;
    float X,Y;
    int W,H;
    PC->GetViewportSize(W,H);
    if (!PC->GetMousePosition(X,Y) || !W || !H) return false;
    const float S=FMath::Min(W/1600.f,H/900.f);
    X=(X-W*.5f)/S+800;
    Y=(Y-H*.5f)/S+450;
    auto& M=Car.SettingsMenu;
    const bool IsCredits=M.Category==int(ECategory::Credits);
    if (SettingsBackBtn.Contains(V(X,Y))) { Car.CloseSettings(); return false; }
    if (!IsCredits && ResetBtn.Contains(V(X,Y))) { Car.StageResetSettingsDefaults(); return false; }
    if (!IsCredits && M.bDirty && ApplyBtn.Contains(V(X,Y))) { Car.SaveAndApplySettings(); return false; }
    if (Y>=25 && Y<=91 && Car.IsInMenu())
    {
        if (X>=470 && X<610) { Car.CloseSettings(); Car.FinishMenuPage(true); return false; }
        if (X>=620 && X<760) { Car.CloseSettings(); Car.FinishMenuPage(true); Car.OpenMenuPage(TourMenu::EPage::Vehicle); return false; }
        if (X>=770 && X<910) { Car.CloseSettings(); Car.FinishMenuPage(true); Car.OpenMenuPage(TourMenu::EPage::Track); return false; }
    }
    if (Y>=226 && Y<291)
    {
        for (int I=0;I<CategoryCount;++I)
            if (FMath::Abs(X-Categories[I])<112)
            {
                M.MoveCategory(I-M.Category);
                M.FocusZone = (M.RowCount()>0) ? ESettingsFocusZone::Options : ESettingsFocusZone::CategoryBar;
                break;
            }
        return false;
    }
    if (IsCredits || X<96 || X>936 || Y<315 || Y>=779) return false;
    const int Row=FirstRow(M)+int((Y-315)/58);
    if (Row>=M.RowCount()) return false;
    M.FocusZone=ESettingsFocusZone::Options;
    M.MoveSelection(Row-M.Selection);
    const auto* Def=FindOption(M.SelectedId());
    if (!Def) return false;
    if (Def->Kind==EOptionKind::Choice || Def->Kind==EOptionKind::Slider)
    {
        if (X>=575) Car.AdjustSettingsDraft(Def->Id,X<750?-1:1);
        return false;
    }
    return true;
}
