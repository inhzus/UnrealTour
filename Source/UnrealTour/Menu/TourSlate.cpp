#include "../HUD/TourDisplayInternal.h"
#include "TourMenuStage.h"
#include "Engine/Canvas.h"
#include "Engine/GameViewportClient.h"
#include "Widgets/Layout/SBackgroundBlur.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Layout/SScaleBox.h"
#include "Widgets/SOverlay.h"
#include "Animation/CurveSequence.h"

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

    void Hover(TourUI::FArea Area)
    {
        Hovered=Area;
    }

    void Present(ATourDriver& Driver)
    {
        Owner=&Driver;
        Hovered={};
        const int Next=Driver.IsSettingsOpen()?3:Driver.IsInMenu()?int(Driver.MenuPage):4;
        if (Page!=Next)
        {
            Page=Next;
            auto Panels=SNew(SOverlay);
            static FSlateRoundedBoxBrush Fallback(TourUI::RGB(0x09111c,.92f),16.f);
            auto Blur=[&](TourUI::FArea R,float Radius,float Strength,int32 Kernel,FSlateBrush* FallbackBrush=&Fallback)
            {
                Panels->AddSlot().Padding(FMargin(R.X,R.Y,1600.f-R.X-R.W,900.f-R.Y-R.H))
                [SNew(SBackgroundBlur).BlurStrength(Strength).BlurRadius(TOptional<int32>(Kernel))
                    .CornerRadius(FVector4(Radius,Radius,Radius,Radius))
                    .LowQualityFallbackBrush(FallbackBrush)];
            };
            // In-race HUD (Page == 4) uses flat square smoked dark glass with zero blur per HUD-FullOverhaul-Spec.
            if (Page==3)
            {
                Blur(TourUI::Header,15,10.f,33);
                Blur(TourUI::Drawer,22,28.f,96);
            }
            else if (Page==1)
            {
                Blur(TourUI::Header,15,10.f,33);
                Blur(TourUI::FArea{60,729,551,94},16,10.f,33);
                Blur(TourUI::FArea{625,729,571,94},44,10.f,33);
            }
            else if (Page<3)
            {
                Blur(TourUI::Header,15,10.f,33);
                Blur(TourUI::Dock,16,10.f,33);
                if (Page==2)
                {
                    Blur(TourUI::FArea{60,119,493,176},17,18.f,64);
                    Blur(TourUI::FArea{1190,123,350,305},18,28.f,96);
                    Blur(TourUI::FArea{1190,442,350,98},16,18.f,64);
                }
            }
            ChildSlot[Panels];
            if (Page!=4) Sequence.Play(AsShared());
        }
        Invalidate(EInvalidateWidgetReason::Paint);
    }
    virtual int32 OnPaint(const FPaintArgs& Args,const FGeometry& Geo,const FSlateRect& Clip,
        FSlateWindowElementList& List,int32 Z,const FWidgetStyle& Style,bool Enabled) const override
    {
        Z=SCompoundWidget::OnPaint(Args,Geo,Clip,List,Z,Style,Enabled)+1;
        const auto* Car=Owner.Get();
        if (!Car) return Z;
        const TourUI::FPanel P{Geo,List,Z};
        if (Page==4) P.Broadcast(*Car);
        else if (Page==3) P.Settings(*Car);
        else P.Menu(*Car);
        if (Hovered.W>0)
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
    const bool bPerfOnly=!Car ? false : (!Car->IsInMenu() && !Car->IsSettingsOpen() &&
        !Car->Settings.bHud && Car->Settings.PerfOverlay!=TourSettings::EPerfOverlayMode::Off &&
        !Car->bInspect && Car->Route.Length>0.);
    if (!Car || (!Car->IsSettingsOpen() && (Car->IsInMenu()?Car->bMenuOverlay:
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
    Layer->SetVisibility(EVisibility::HitTestInvisible);
    Root->Present(*Car);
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
            if (!IsCredits && Car->SettingsMenu.bDirty && ApplyBtn.Contains(P)) Root->Hover(ApplyBtn);
            else if (!IsCredits && ResetBtn.Contains(P)) Root->Hover(ResetBtn);
            else if (SettingsBackBtn.Contains(P)) Root->Hover(SettingsBackBtn);
            else if (Car->IsInMenu() && P.Y>=25 && P.Y<=91)
            {
                for (int I=0;I<3;++I)
                {
                    const FArea TabBox{Tabs[I]-70,25,140,66};
                    if (TabBox.Contains(P)) { Root->Hover(TabBox); break; }
                }
            }
            else if (P.Y>=226 && P.Y<291)
            {
                for (int I=0;I<CategoryCount;++I)
                {
                    const FArea CatBox{Categories[I]-110,226,220,63};
                    if (CatBox.Contains(P)) { Root->Hover(CatBox); break; }
                }
            }
            else if (!IsCredits && P.X>=96 && P.X<=936 && P.Y>=315 && P.Y<779)
            {
                const int VisRow=int((P.Y-315)/58);
                if (FirstRow(Car->SettingsMenu)+VisRow<Car->SettingsMenu.RowCount())
                    Root->Hover(FArea{96,318.f+VisRow*58.f,840,52});
            }
        }
        return;
    }
    auto Hit=[&](FName Id,float X,float Y,float W,float H)
    {
        const FArea Bounds{X,Y,W,H};
        if (Pointer && Bounds.Contains((V(MX,MY)-Offset)/S)) Root->Hover(Bounds);
        AddHitBox(Offset+V(X,Y)*S,V(W,H)*S,Id,true);
    };
    if (!Car->IsInMenu())
    {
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
    const bool Solo=Car->Menu.RaceMode==ERaceMode::Solo;
    Hit("Home",470,25,140,66); Hit("OpenVehicle",620,25,140,66);
    Hit("OpenTrack",770,25,140,66); Hit("MenuSettings",920,25,140,66);
    Hit(Home?"MenuStart":"Confirm",1216,729,324,94);
    Hit(Home?"MenuQuit":"PageBack",1370,840,170,42);
    if (Home)
    {
        Hit("ModePrev",600,729,108,94); Hit("ModeNext",708,729,108,94);
        if (!Solo)
        {
            Hit("LessAI",822,729,84,94); Hit("MoreAI",906,729,84,94);
            Hit("DiffPrev",996,729,96,94); Hit("DiffNext",1092,729,104,94);
        }
    }
    else if (!Garage && !Solo)
    {
        Hit("LessAI",620,729,186,94); Hit("MoreAI",806,729,182,94);
        Hit("DiffPrev",996,729,96,94); Hit("DiffNext",1092,729,104,94);
    }
    if (Home || Garage)
    {
        for (int I=0;I<GetVehicle(Car->Menu).Paints.Num();++I)
            Hit(FName(*FString::Printf(TEXT("MenuPaint%d"),I)),Garage?820+I*49:75+I*45,Garage?756:249,40,40);
    }
    if (Home)
    {
        if (Vehicles().Num()>1) { Hit("MenuVehiclePrev",461,161,38,48); Hit("MenuVehicleNext",500,161,42,48); }
        Hit("GarageCard",60,119,400,124);
        const bool MultiTrack=Tracks().Num()>1;
        const bool MultiVar=GetTrack(Car->Menu).Variations.Num()>1;
        Hit("TrackCard",60,729,MultiTrack?442:526,MultiVar?47:94);
        if (MultiTrack) { Hit("MenuTrackPrev",505,734,41,48); Hit("MenuTrackNext",547,734,42,48); }
        if (MultiVar) { Hit("MenuVariationPrev",184,777,110,42); Hit("MenuVariationNext",295,777,108,42); }
    }
    else if (Garage)
    {
        for (int I=0;I<Vehicles().Num();++I)
            Hit(FName(*FString::Printf(TEXT("VehicleCard%d"),I)),70+269*I,739,261,74);
        Hit("Details",526,840,198,42);
    }
    else
    {
        if (Tracks().Num()>1) { Hit("MenuTrackPrev",461,166,38,48); Hit("MenuTrackNext",500,166,42,48); }
        for (int I=0;I<int(EMapView::Count);++I)
            Hit(FName(*FString::Printf(TEXT("View%d"),I)),1202.f+111.f*I,478.f,104.f,30.f);
        for (int I=0;I<3;++I)
            Hit(FName(*FString::Printf(TEXT("RaceMode%d"),I)),72+174*I,741,170,70);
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
            if (FMath::Abs(X-Categories[I])<112) { M.MoveCategory(I-M.Category); break; }
        return false;
    }
    if (IsCredits || X<96 || X>936 || Y<315 || Y>=779) return false;
    const int Row=FirstRow(M)+int((Y-315)/58);
    if (Row>=M.RowCount()) return false;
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
