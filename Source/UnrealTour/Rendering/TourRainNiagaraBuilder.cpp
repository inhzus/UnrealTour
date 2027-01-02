// TourRainNiagaraBuilder.cpp — Item 484 (Rain Visuals v2.1 Option C Ultra Wave 1)
//
// Editor-only procedural builder for UE 5.9 native GPU Niagara particle rain:
//   /Game/UnrealTour/VFX/NS_TourRainGPU
// plus its modular GPU simulation scripts under /Game/UnrealTour/VFX/:
//   - NMS_TourRainNearBokeh   (1,600 GPU particles: 1..6 m shallow-DOF bokeh water discs)
//   - NMS_TourRainMidUltra    (13,200 GPU particles: multi-size drops, 6..16 cm shutter stretch,
//                              3D Curl turbulence, Option C Ultra aero wake deflection around
//                              focus + 2 rivals, GPU SceneDepth collision + bridge shelter,
//                              world-space headlight Mie forward scattering)
//   - NMS_TourRainFarCurtain  (3,600 GPU particles: soft atmospheric storm veil, FOV attenuated)
//   - NMS_TourRainMicroSplash (1,600 GPU particles: live SceneDepth surface projection + ballistic
//                              micro-splash droplets on wet road, car hood/roof, wing, bridge deck)
//
// Total Ultra active GPU particle budget = 1,600 + 13,200 + 3,600 + 1,600 = 20,000 particles.
// Strictly invoked ONLY when -TourBuildRainNiagara is passed to UnrealEditor-Cmd.exe; normal
// automation runs never overwrite saved .uasset files on disk.

#include "CoreMinimal.h"

#if WITH_EDITOR && WITH_DEV_AUTOMATION_TESTS

#include "Misc/AutomationTest.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "UObject/Package.h"
#include "UObject/SavePackage.h"
#include "UObject/UnrealType.h"
#include "AssetRegistry/AssetRegistryModule.h"
#include "Materials/MaterialInterface.h"

#include "NiagaraSystem.h"
#include "NiagaraEmitter.h"
#include "NiagaraScript.h"
#include "NiagaraScriptSource.h"
#include "NiagaraGraph.h"
#include "NiagaraNodeInput.h"
#include "NiagaraNodeOutput.h"
#include "NiagaraNodeCustomHlsl.h"
#include "NiagaraSpriteRendererProperties.h"
#include "NiagaraDataInterface.h"
#include "NiagaraExternalSystemEditorUtilities.h"
#include "EdGraphSchema_Niagara.h"

namespace TourRainNiagaraBuilder
{
	inline constexpr const TCHAR* VfxPackageRoot         = TEXT("/Game/UnrealTour/VFX");
	inline constexpr const TCHAR* SystemAssetName        = TEXT("NS_TourRainGPU");
	inline constexpr const TCHAR* DefaultModuleAssetPath = TEXT("/Niagara/DefaultAssets/DefaultModule.DefaultModule");
	inline constexpr const TCHAR* MinimalEmitterPath     = TEXT("/Niagara/DefaultAssets/Templates/Emitters/Minimal.Minimal");
	inline constexpr const TCHAR* SpawnRateModulePath    = TEXT("/Niagara/Modules/Emitter/SpawnRate.SpawnRate");

	inline constexpr const TCHAR* DropMaterialPath         = TEXT("/Game/UnrealTour/VFX/M_TourRainDropParticle.M_TourRainDropParticle");
	inline constexpr const TCHAR* BokehMaterialPath        = TEXT("/Game/UnrealTour/VFX/M_TourRainBokehParticle.M_TourRainBokehParticle");
	inline constexpr const TCHAR* SplashMaterialPath       = TEXT("/Game/UnrealTour/VFX/M_TourRainMicroSplash.M_TourRainMicroSplash");
	inline constexpr const TCHAR* SprayDropletMaterialPath = TEXT("/Game/UnrealTour/VFX/M_TourSprayDropletParticle.M_TourSprayDropletParticle");
	inline constexpr const TCHAR* SprayWakeMistMaterialPath = TEXT("/Game/UnrealTour/VFX/M_TourSprayWakeMistGPU.M_TourSprayWakeMistGPU");
	inline constexpr const TCHAR* SpraySystemAssetName     = TEXT("NS_TourSprayDropletsGPU");

	// Ultra default spawn rates (particles/s) matching 20,000 active GPU particles:
	//   NearBokeh:   2667/s * 0.60 s =  1,600
	//   MidRain:    16500/s * 0.80 s = 13,200
	//   FarCurtain:  3600/s * 1.00 s =  3,600
	//   MicroSplash: 6667/s * 0.24 s =  1,600
	//   Total                        = 20,000 GPU particles
	inline constexpr float DefaultSpawnRateNear   = 2667.0f;
	inline constexpr float DefaultSpawnRateMid    = 16500.0f;
	inline constexpr float DefaultSpawnRateFar    = 3600.0f;
	inline constexpr float DefaultSpawnRateSplash = 6667.0f;

	static bool SaveAssetPackage(UPackage* Package, UObject* Asset, const FString& AssetName)
	{
		if (!Package || !Asset)
		{
			return false;
		}
		Package->MarkPackageDirty();
		FAssetRegistryModule::AssetCreated(Asset);
		const FString Filename = FPaths::ProjectContentDir() / TEXT("UnrealTour/VFX") / (AssetName + TEXT(".uasset"));
		FSavePackageArgs SaveArgs;
		SaveArgs.TopLevelFlags = RF_Public | RF_Standalone;
		SaveArgs.SaveFlags = SAVE_NoError;
		return UPackage::SavePackage(Package, Asset, *Filename, SaveArgs);
	}

	// Creates a reusable UNiagaraScript module asset containing a single UNiagaraNodeCustomHlsl
	// wired cleanly between the ParameterMap input and output nodes (plus an optional
	// UNiagaraDataInterfaceGBuffer input for GPU SceneDepth/WorldNormal collision without
	// triggering GlobalDistanceFieldUpdate).
	static UNiagaraScript* CreateCustomHlslModuleScript(
		const FString& ScriptName,
		const FString& HlslCode,
		bool bIncludeGBufferDI,
		FAutomationTestBase* Test)
	{
		UNiagaraScript* TemplateModule = LoadObject<UNiagaraScript>(nullptr, DefaultModuleAssetPath);
		if (!TemplateModule)
		{
			if (Test) Test->AddError(FString::Printf(TEXT("Failed to load Niagara DefaultModule at %s"), DefaultModuleAssetPath));
			return nullptr;
		}

		UClass* GBufferDIClass = nullptr;
		if (bIncludeGBufferDI)
		{
			GBufferDIClass = LoadClass<UNiagaraDataInterface>(nullptr, TEXT("/Script/Niagara.NiagaraDataInterfaceGBuffer"));
			if (!GBufferDIClass)
			{
				if (Test) Test->AddError(TEXT("Failed to resolve /Script/Niagara.NiagaraDataInterfaceGBuffer class"));
				return nullptr;
			}
		}

		const FString PkgName = FString::Printf(TEXT("%s/%s"), VfxPackageRoot, *ScriptName);
		UPackage* Pkg = CreatePackage(*PkgName);
		if (!Pkg)
		{
			return nullptr;
		}
		Pkg->FullyLoad();

		// Remove any stale object with the same name in package before duplicating cleanly.
		if (UObject* Existing = FindObject<UObject>(Pkg, *ScriptName))
		{
			Existing->Rename(nullptr, GetTransientPackage(), REN_DontCreateRedirectors | REN_NonTransactional);
		}

		UNiagaraScript* Script = Cast<UNiagaraScript>(
			StaticDuplicateObject(TemplateModule, Pkg, *ScriptName, RF_Public | RF_Standalone));
		if (!Script)
		{
			if (Test) Test->AddError(FString::Printf(TEXT("StaticDuplicateObject failed for %s"), *ScriptName));
			return nullptr;
		}

		Script->SetUsage(ENiagaraScriptUsage::Module);

		UNiagaraScriptSource* Source = Cast<UNiagaraScriptSource>(Script->GetLatestSource());
		UNiagaraGraph* Graph = Source ? Source->NodeGraph : nullptr;
		if (!Graph)
		{
			if (Test) Test->AddError(FString::Printf(TEXT("Module %s missing UNiagaraGraph"), *ScriptName));
			return nullptr;
		}

		const UEdGraphSchema_Niagara* Schema = Cast<UEdGraphSchema_Niagara>(Graph->GetSchema());
		if (!Schema)
		{
			return nullptr;
		}

		// Locate the template's ParameterMap input and output nodes, removing any intermediate template nodes.
		UNiagaraNodeInput* MapInputNode = nullptr;
		UNiagaraNodeOutput* MapOutputNode = nullptr;
		TArray<UEdGraphNode*> NodesToRemove;
		for (UEdGraphNode* Node : Graph->Nodes)
		{
			if (UNiagaraNodeInput* InNode = Cast<UNiagaraNodeInput>(Node))
			{
				if (InNode->Input.GetType() == FNiagaraTypeDefinition::GetParameterMapDef())
				{
					MapInputNode = InNode;
					continue;
				}
			}
			else if (UNiagaraNodeOutput* OutNode = Cast<UNiagaraNodeOutput>(Node))
			{
				MapOutputNode = OutNode;
				continue;
			}
			NodesToRemove.Add(Node);
		}
		for (UEdGraphNode* Node : NodesToRemove)
		{
			Graph->RemoveNode(Node);
		}
		if (!MapInputNode || !MapOutputNode)
		{
			if (Test) Test->AddError(FString::Printf(TEXT("DefaultModule graph missing MapInput/MapOutput for %s"), *ScriptName));
			return nullptr;
		}

		// Break existing direct link from MapInput -> MapOutput.
		for (UEdGraphPin* Pin : MapInputNode->Pins)
		{
			Pin->BreakAllPinLinks();
		}
		for (UEdGraphPin* Pin : MapOutputNode->Pins)
		{
			Pin->BreakAllPinLinks();
		}

		// Create UNiagaraNodeCustomHlsl inside the module graph.
		FGraphNodeCreator<UNiagaraNodeCustomHlsl> HlslCreator(*Graph);
		UNiagaraNodeCustomHlsl* HlslNode = HlslCreator.CreateNode(false);
		HlslNode->NodePosX = 0;
		HlslNode->NodePosY = 0;
		HlslNode->ScriptUsage = ENiagaraScriptUsage::Function;

		// Configure Signature inputs/outputs before Finalize() calls AllocateDefaultPins().
		FNiagaraFunctionSignature Sig;
		Sig.Name = FName(*ScriptName);
		Sig.bSupportsCPU = !bIncludeGBufferDI;
		Sig.bSupportsGPU = true;
		Sig.Inputs.Add(FNiagaraVariable(FNiagaraTypeDefinition::GetParameterMapDef(), TEXT("Map")));
		if (bIncludeGBufferDI)
		{
			Sig.Inputs.Add(FNiagaraVariable(
				FNiagaraTypeDefinition(GBufferDIClass),
				TEXT("GBuffer")));
		}
		Sig.Outputs.Add(FNiagaraVariable(FNiagaraTypeDefinition::GetParameterMapDef(), TEXT("Map")));
		HlslNode->Signature = Sig;
		HlslNode->OnRenameNode(ScriptName);

		// Set private UPROPERTY CustomHlsl cleanly via reflection (avoids non-exported setter).
		if (FStrProperty* HlslProp = FindFProperty<FStrProperty>(UNiagaraNodeCustomHlsl::StaticClass(), TEXT("CustomHlsl")))
		{
			HlslProp->SetPropertyValue_InContainer(HlslNode, HlslCode);
		}
		HlslCreator.Finalize();

		// Find pins on MapInput, HlslNode, MapOutput.
		UEdGraphPin* SrcMapOut = nullptr;
		for (UEdGraphPin* P : MapInputNode->Pins)
		{
			if (P->Direction == EGPD_Output) { SrcMapOut = P; break; }
		}
		UEdGraphPin* DstMapIn = nullptr;
		for (UEdGraphPin* P : MapOutputNode->Pins)
		{
			if (P->Direction == EGPD_Input) { DstMapIn = P; break; }
		}
		UEdGraphPin* HlslMapIn = nullptr;
		UEdGraphPin* HlslMapOut = nullptr;
		UEdGraphPin* HlslGBufferIn = nullptr;
		for (UEdGraphPin* P : HlslNode->Pins)
		{
			if (P->Direction == EGPD_Input && P->PinName == TEXT("Map")) HlslMapIn = P;
			else if (P->Direction == EGPD_Output && P->PinName == TEXT("Map")) HlslMapOut = P;
			else if (P->Direction == EGPD_Input && P->PinName == TEXT("GBuffer")) HlslGBufferIn = P;
		}

		if (!SrcMapOut || !DstMapIn || !HlslMapIn || !HlslMapOut)
		{
			if (Test) Test->AddError(FString::Printf(TEXT("Failed to resolve ParameterMap pins on %s"), *ScriptName));
			return nullptr;
		}

		Schema->TryCreateConnection(SrcMapOut, HlslMapIn);
		Schema->TryCreateConnection(HlslMapOut, DstMapIn);

		if (bIncludeGBufferDI && HlslGBufferIn)
		{
			FGraphNodeCreator<UNiagaraNodeInput> DiCreator(*Graph);
			UNiagaraNodeInput* DiNode = DiCreator.CreateNode(false);
			DiNode->NodePosX = -320;
			DiNode->NodePosY = 180;
			DiNode->Usage = ENiagaraInputNodeUsage::Parameter;
			DiNode->Input = FNiagaraVariable(
				FNiagaraTypeDefinition(GBufferDIClass),
				TEXT("Module.GBuffer"));
			DiNode->ExposureOptions.bExposed = 1;
			DiNode->ExposureOptions.bRequired = 0;
			DiNode->ExposureOptions.bCanAutoBind = 0;
			DiNode->ExposureOptions.bHidden = 0;

			UNiagaraDataInterface* GBufferDI =
				NewObject<UNiagaraDataInterface>(DiNode, GBufferDIClass, TEXT("GBufferDI"), RF_Transactional);
			if (FObjectPropertyBase* DiProp = FindFProperty<FObjectPropertyBase>(UNiagaraNodeInput::StaticClass(), TEXT("DataInterface")))
			{
				DiProp->SetObjectPropertyValue_InContainer(DiNode, GBufferDI);
			}
			DiCreator.Finalize();

			for (UEdGraphPin* P : DiNode->Pins)
			{
				if (P->Direction == EGPD_Output)
				{
					Schema->TryCreateConnection(P, HlslGBufferIn);
					break;
				}
			}
		}

		FPropertyChangedEvent DummyEvt(nullptr);
		HlslNode->PostEditChangeProperty(DummyEvt);
		Graph->NotifyGraphChanged();
		Script->MarkPackageDirty();

		if (!SaveAssetPackage(Pkg, Script, ScriptName))
		{
			if (Test) Test->AddError(FString::Printf(TEXT("SaveAssetPackage failed for module %s"), *ScriptName));
			return nullptr;
		}
		return Script;
	}

	static FNiagaraExt_UserVariable MakeUserFloat(FName Name, float DefaultVal)
	{
		FNiagaraExt_UserVariable Var;
		Var.Name = Name;
		Var.Type = FNiagaraTypeDefinition::GetFloatDef();
		FNiagaraFloat Val;
		Val.Value = DefaultVal;
		Var.DefaultValue.InitializeAs<FNiagaraFloat>(Val);
		return Var;
	}

	static FNiagaraExt_UserVariable MakeUserVec3(FName Name, const FVector3f& DefaultVal)
	{
		FNiagaraExt_UserVariable Var;
		Var.Name = Name;
		Var.Type = FNiagaraTypeDefinition::GetVec3Def();
		Var.DefaultValue.InitializeAs<FVector>(FVector(DefaultVal));
		return Var;
	}

	static FNiagaraExt_UserVariable MakeUserColor(FName Name, const FLinearColor& DefaultVal)
	{
		FNiagaraExt_UserVariable Var;
		Var.Name = Name;
		Var.Type = FNiagaraTypeDefinition::GetColorDef();
		Var.DefaultValue.InitializeAs<FLinearColor>(DefaultVal);
		return Var;
	}

	static bool LinkFloatInputToUserVar(
		UNiagaraSystem* System,
		FName EmitterName,
		FName ScriptName,
		FName ModuleName,
		FName InputName,
		FName UserVarFullName,
		FNiagaraExternalEditContext& Context)
	{
		FNiagaraExt_StackItemReference InputRef(System, EmitterName, ScriptName, ModuleName);
		InputRef.InputNameStack.Reset();
		InputRef.InputNameStack.Add(InputName);

		FNiagaraExt_StackInputData_Linked LinkedData;
		LinkedData.LinkedVariable.Name = UserVarFullName;
		LinkedData.LinkedVariable.Type = FNiagaraTypeDefinition::GetFloatDef();

		FNiagaraExt_StackInputValue Val;
		Val.InitializeAs<FNiagaraExt_StackInputData_Linked>(LinkedData);
		UNiagaraExternalEditUtilities::SetStackInputData(InputRef, Val, Context);
		return !Context.HasErrors();
	}

	// =========================================================================
	// GPU HLSL Module Bodies (all constants explicitly named with physical units)
	// =========================================================================

	static FString BuildSharedRainHelperHlsl()
	{
		// Deterministic hash & smooth analytical 3D divergence-free Curl wind turbulence
		// plus overhead bridge shelter test (Suzuka Crossover / Monza Sopraelevata).
		return TEXT(R"HLSL(
float3 RainHash3(float n)
{
    float3 p = frac(float3(n, n + 17.31, n + 43.17) * float3(0.1031, 0.1030, 0.0973));
    p += dot(p, p.yzx + 33.33);
    return frac((p.xxy + p.yzz) * p.zyx);
}
)HLSL");
	}

	static FString BuildNearBokehSpawnHlsl()
	{
		return TEXT(R"HLSL(
// NearBokehDrops Spawn: populate 1.2..6.5 m shallow-DOF camera-following box
float h0 = frac(sin(float(ExecIndex()) * 12.9898 + Engine.Time * 37.13) * 43758.5453);
float h1 = frac(sin(float(ExecIndex()) * 78.2330 + Engine.Time * 19.71) * 24634.6345);
float h2 = frac(sin(float(ExecIndex()) * 39.4250 + Engine.Time * 53.29) * 19384.2917);
float h3 = frac(sin(float(ExecIndex()) * 93.7110 + Engine.Time * 11.47) * 61239.8123);

float NearBoxHalfXYCm = 520.0;
float NearBoxHalfZCm  = 340.0;
float3 LocalOff = float3((h0 - 0.5) * 2.0 * NearBoxHalfXYCm, (h1 - 0.5) * 2.0 * NearBoxHalfXYCm, (h2 - 0.5) * 2.0 * NearBoxHalfZCm);
// Bias slightly ahead of camera so foreground bokeh frames the driving view naturally
float3 BoxCenter = User.CameraPos + User.CameraFwd * 240.0;
Particles.Position = BoxCenter + LocalOff;

float FallSpeedCmS = lerp(740.0, 1080.0, h3);
Particles.Velocity = float3(User.WindVelocity.x * 0.85, User.WindVelocity.y * 0.85, -FallSpeedCmS);
Particles.Lifetime = lerp(0.45, 0.72, h0);
Particles.Age = 0.0;
Particles.UniqueID = ExecIndex();

// NearBokehDrops (Contender A): Radial velocity-blurred near-field streak wisps (zero white snowball dots!)
float BokehWidthCm = lerp(0.55, 1.05, h1);
float BokehLenCm = lerp(12.0, 26.0, h2);
Particles.SpriteSize = float2(BokehWidthCm, BokehLenCm);
Particles.Color = float4(User.SunAndSkyTint.rgb, 0.0);
)HLSL");
	}

	static FString BuildNearBokehUpdateHlsl()
	{
		return TEXT(R"HLSL(
float dt = max(Engine.DeltaTime, 0.0001);
float3 Pos = Particles.Position;
float3 Vel = Particles.Velocity;

// Soft large-scale wind gust modulation (cm/s) coherent with 3-shell parallax rain continuum
float t = Engine.Time * 0.65;
float3 pFreq = Pos * 0.0014;
float3 CurlVel = float3(
    sin(pFreq.y + t) * cos(pFreq.z * 1.1 - t * 0.5),
    cos(pFreq.z + t * 0.7) * sin(pFreq.x * 1.1 + t * 0.4),
    sin(pFreq.x - t * 0.5) * 0.15) * 26.0;

float3 TargetVel = float3(User.WindVelocity.x, User.WindVelocity.y, Vel.z) + CurlVel;
Vel = lerp(Vel, TargetVel, saturate(dt * 5.0));
Pos += Vel * dt;

// Camera-centered toroidal wrap guarantees 0 empty frames on instant TV camera cuts
float3 BoxCenter = User.CameraPos + User.CameraFwd * 240.0;
float3 BoxSize = float3(1040.0, 1040.0, 680.0);
float3 Rel = Pos - BoxCenter;
Rel = frac(Rel / BoxSize + 0.5) * BoxSize - 0.5 * BoxSize;
Pos = BoxCenter + Rel;

// GPU SceneDepth occlusion via GBuffer DI (RequiresDepthBuffer=true, RequiresGlobalDistanceField=false)
// + Suzuka/Monza overhead bridge shelter mask
float SceneDepth = -1.0;
bool bInsideView = false;
#if GPU_SIMULATION
{
    FLWCVector3 LwcSamplePos = MakeLWCVector3(GetEngineOwnerLWCTile(), Pos);
    float4 SamplePosition = float4(LWCToFloat(LWCAdd(LwcSamplePos, PrimaryView.TileOffset.PreViewTranslation)), 1.0);
    float4 ClipPosition = mul(SamplePosition, View.TranslatedWorldToClip);
    if (ClipPosition.w > 0.0001)
    {
        float2 ScreenPosition = ClipPosition.xy / ClipPosition.w;
        if (all(abs(ScreenPosition.xy) <= float2(1.0, 1.0)))
        {
            bInsideView = true;
            float2 ViewportUV = float2(ScreenPosition.x * 0.5 + 0.5, -ScreenPosition.y * 0.5 + 0.5);
            bool bDepthValid = false;
            float SampledDepth = -1.0;
            GBuffer.DecodeDepth(ViewportUV, true, bDepthValid, SampledDepth);
            if (bDepthValid)
            {
                SceneDepth = SampledDepth;
            }
        }
    }
}
#endif

float3 ToDrop = Pos - User.CameraPos;
float DistCm = max(length(ToDrop), 1.0);
float ViewDepthCm = dot(ToDrop, User.CameraFwd);
bool bOccludedByDepth = bInsideView && (SceneDepth > 15.0) && (ViewDepthCm > SceneDepth - 12.0);
bool bUnderBridge = (Pos.x >= User.ShelterMin.x && Pos.x <= User.ShelterMax.x &&
                     Pos.y >= User.ShelterMin.y && Pos.y <= User.ShelterMax.y &&
                     Pos.z <= User.ShelterMax.z && Pos.z >= User.ShelterMin.z);

float LifeNorm = saturate(Particles.Age / max(Particles.Lifetime, 0.05));
float LifeFade = smoothstep(0.0, 0.18, LifeNorm) * (1.0 - smoothstep(0.75, 1.0, LifeNorm));
float NearFade = smoothstep(160.0, 260.0, DistCm) * (1.0 - smoothstep(460.0, 640.0, DistCm));
float FovAtten = lerp(0.55, 1.0, saturate(User.CameraFovScale));
// Route B: Unified motion-field projection matching 3-shell velocity-aligned conical continuum
// Clamps effective forward camera tilt cleanly at 1150 cm/s (~44 deg max) so streaks never vanish down camera bore
float3 CamVelEff = User.CameraVel * 0.30;
float CamVelLen = length(CamVelEff);
if (CamVelLen > 1150.0)
{
    CamVelEff *= (1150.0 / CamVelLen);
}
float3 RelNearVel = Vel - CamVelEff;
float RelNearSpd = max(length(RelNearVel), 220.0);
float ViewAlign = saturate(dot(ToDrop / DistCm, User.CameraFwd));
float VanishDamp = 1.0 - smoothstep(0.91, 0.985, ViewAlign);
float StreakLenCm = clamp(RelNearSpd * 0.022, 16.0, 52.0) * lerp(0.32, 1.0, VanishDamp);
float StreakWidthCm = max(0.55, DistCm * 0.00075);
Particles.SpriteSize = float2(StreakWidthCm, StreakLenCm);
float Alpha = (bOccludedByDepth || bUnderBridge) ? 0.0 : (LifeFade * NearFade * FovAtten * lerp(0.024, 0.056, saturate(User.RainIntensity)));

Particles.Position = Pos;
Particles.Velocity = RelNearVel;
Particles.Color = float4(User.SunAndSkyTint.rgb, Alpha);
)HLSL");
	}

	static FString BuildMidRainSpawnHlsl()
	{
		return TEXT(R"HLSL(
// MidRainParticles Spawn: 13,200 multi-size raindrops in 24 m camera-following toroidal volume
float Seed = float(ExecIndex()) + frac(Engine.Time * 0.37) * 10000.0;
float h0 = frac(sin(Seed * 12.9898 + 1.13) * 43758.5453);
float h1 = frac(sin(Seed * 78.2330 + 2.71) * 24634.6345);
float h2 = frac(sin(Seed * 39.4250 + 5.19) * 19384.2917);
float h3 = frac(sin(Seed * 93.7110 + 8.43) * 61239.8123);

float MidBoxHalfXYCm = 1200.0; // 24 m width/depth
float MidBoxHalfZCm  = 700.0;  // 14 m height
float3 BoxCenter = User.CameraPos + User.CameraFwd * 550.0 + float3(0.0, 0.0, 180.0);
Particles.Position = BoxCenter + float3(
    (h0 - 0.5) * 2.0 * MidBoxHalfXYCm,
    (h1 - 0.5) * 2.0 * MidBoxHalfXYCm,
    (h2 - 0.5) * 2.0 * MidBoxHalfZCm);

// Multi-droplet size distribution: small wind-drifted drops (0.0) to heavy fast drops (1.0)
float DropClass = h3;
float FallSpeedCmS = lerp(680.0, 1320.0, DropClass);
float WindCoupling = lerp(1.35, 0.65, DropClass);
Particles.Velocity = float3(
    User.WindVelocity.x * WindCoupling,
    User.WindVelocity.y * WindCoupling,
    -FallSpeedCmS);
Particles.Lifetime = lerp(0.65, 0.95, h1);
Particles.Age = 0.0;
Particles.Mass = lerp(0.55, 1.65, DropClass); // encodes droplet class for update step

// Physical shutter dimensions: width 0.55..1.15 cm, length 7..16 cm (NEVER 2 m rigid ruler bars!)
float WidthCm  = lerp(0.55, 1.15, DropClass);
float LengthCm = lerp(7.5, 16.0, DropClass);
Particles.SpriteSize = float2(WidthCm, LengthCm);
Particles.Color = float4(User.SunAndSkyTint.rgb, 0.0);
)HLSL");
	}

	static FString BuildMidRainUpdateHlsl()
	{
		FString Code = TEXT(R"HLSL(
float dt = max(Engine.DeltaTime, 0.0001);
float3 Pos = Particles.Position;
float3 Vel = Particles.Velocity;
float DropClass = saturate((Particles.Mass - 0.55) / 1.10);

// 1. Unified coherent storm gravity + wind field with gentle large-scale gust coherence
//    (eliminates +/-25 deg conflicting splayed snow angles between neighboring drops!)
float t = Engine.Time * 0.75;
float3 pf = Pos * 0.0014; // ~45 m coherent gust wavelength
float3 CurlTurb = float3(
    sin(pf.y * 1.1 + t) * cos(pf.z * 0.9 - t * 0.6),
    cos(pf.z * 1.0 + t * 0.7) * sin(pf.x * 1.1 + t * 0.5),
    sin(pf.x * 0.8 - pf.y * 0.9 + t * 0.4) * 0.18);
float TurbAmpCmS = lerp(42.0, 18.0, DropClass) * lerp(0.65, 1.25, saturate(User.RainIntensity));
float WindCoupling = lerp(1.06, 0.92, DropClass);
float TerminalZ = -lerp(940.0, 1260.0, DropClass);
float3 DesiredAirVel = float3(User.WindVelocity.x * WindCoupling, User.WindVelocity.y * WindCoupling, TerminalZ) + CurlTurb * TurbAmpCmS;

// 2. Tight boundary-layer vehicle aerodynamic deflection (<0.75 m around bodywork only so
//    overhead drops stay parallel instead of exploding upward like blowing snow!)
float3 WakeAccel = float3(0.0, 0.0, 0.0);
float WakeGain = saturate(User.WakeStrength);
if (WakeGain > 0.01)
{
    float CarSpeedCmS = length(User.FocusCarVel);
    if (CarSpeedCmS > 500.0)
    {
        float3 Fwd = normalize(User.FocusCarFwd + float3(1e-4, 0.0, 0.0));
        float3 Right = normalize(User.FocusCarRight + float3(0.0, 1e-4, 0.0));
        float3 Up = normalize(cross(Right, Fwd));
        float3 dP = Pos - User.FocusCarPos;
        float lx = dot(dP, Fwd);
        float ly = dot(dP, Right);
        float lz = dot(dP, Up);
        float SpeedScale = clamp(CarSpeedCmS / 4800.0, 0.10, 1.20) * WakeGain;

        if (lx > -230.0 && lx < 260.0 && abs(ly) < 135.0 && lz > -45.0 && lz < 95.0)
        {
            float bodyRx = saturate(1.0 - abs(lx - 15.0) / 240.0);
            float bodyRy = saturate(1.0 - abs(ly) / 135.0);
            float bodyRz = saturate(1.0 - abs(lz - 25.0) / 70.0);
            float bowWeight = bodyRx * bodyRy * bodyRz;
            float sideSign = (ly >= 0.0) ? 1.0 : -1.0;
            WakeAccel += (Right * (sideSign * 165.0) + Up * 185.0 - Fwd * 95.0) * (bowWeight * SpeedScale);
        }
    }

    float R0Spd = length(User.Rival0Vel);
    if (R0Spd > 500.0)
    {
        float3 Fwd = normalize(User.Rival0Fwd + float3(1e-4, 0.0, 0.0));
        float3 Up = float3(0.0, 0.0, 1.0);
        float3 Right = normalize(cross(Up, Fwd));
        float3 dP = Pos - User.Rival0Pos;
        float lx = dot(dP, Fwd);
        float ly = dot(dP, Right);
        float lz = dP.z;
        if (lx < 230.0 && lx > -450.0 && abs(ly) < 140.0 && lz > -45.0 && lz < 105.0)
        {
            float w = saturate(1.0 - abs(lx + 110.0) / 340.0) * exp(-pow(ly / 95.0, 2.0)) * exp(-pow((lz - 25.0) / 65.0, 2.0));
            float sideSign = (ly >= 0.0) ? 1.0 : -1.0;
            float sp = clamp(R0Spd / 4800.0, 0.10, 1.1) * WakeGain;
            WakeAccel += (Right * (sideSign * 140.0) + Up * 150.0) * (w * sp);
        }
    }

    float R1Spd = length(User.Rival1Vel);
    if (R1Spd > 500.0)
    {
        float3 Fwd = normalize(User.Rival1Fwd + float3(1e-4, 0.0, 0.0));
        float3 Up = float3(0.0, 0.0, 1.0);
        float3 Right = normalize(cross(Up, Fwd));
        float3 dP = Pos - User.Rival1Pos;
        float lx = dot(dP, Fwd);
        float ly = dot(dP, Right);
        float lz = dP.z;
        if (lx < 230.0 && lx > -450.0 && abs(ly) < 140.0 && lz > -45.0 && lz < 105.0)
        {
            float w = saturate(1.0 - abs(lx + 110.0) / 340.0) * exp(-pow(ly / 95.0, 2.0)) * exp(-pow((lz - 25.0) / 65.0, 2.0));
            float sideSign = (ly >= 0.0) ? 1.0 : -1.0;
            float sp = clamp(R1Spd / 4800.0, 0.10, 1.1) * WakeGain;
            WakeAccel += (Right * (sideSign * 140.0) + Up * 150.0) * (w * sp);
        }
    }
}
)HLSL");
		Code += TEXT(R"HLSL(
Vel = lerp(Vel, DesiredAirVel + WakeAccel, saturate(dt * 6.5));
Pos += Vel * dt;

// 3. Camera-centered toroidal wrap (instant TV hard-cut zero-empty-frame)
float3 BoxCenter = User.CameraPos + User.CameraFwd * 550.0 + float3(0.0, 0.0, 180.0);
float3 BoxSize = float3(2400.0, 2400.0, 1400.0);
float3 Rel = Pos - BoxCenter;
Rel = frac(Rel / BoxSize + 0.5) * BoxSize - 0.5 * BoxSize;
Pos = BoxCenter + Rel;

// 4. Real GPU SceneDepth collision via GBuffer DI (0 GlobalDistanceFieldUpdate cost)
//    + overhead bridge shelter occlusion (Suzuka Crossover / Monza)
float SceneDepth = -1.0;
bool bInsideView = false;
#if GPU_SIMULATION
{
    FLWCVector3 LwcSamplePos = MakeLWCVector3(GetEngineOwnerLWCTile(), Pos);
    float4 SamplePosition = float4(LWCToFloat(LWCAdd(LwcSamplePos, PrimaryView.TileOffset.PreViewTranslation)), 1.0);
    float4 ClipPosition = mul(SamplePosition, View.TranslatedWorldToClip);
    if (ClipPosition.w > 0.0001)
    {
        float2 ScreenPosition = ClipPosition.xy / ClipPosition.w;
        if (all(abs(ScreenPosition.xy) <= float2(1.0, 1.0)))
        {
            bInsideView = true;
            float2 ViewportUV = float2(ScreenPosition.x * 0.5 + 0.5, -ScreenPosition.y * 0.5 + 0.5);
            bool bDepthValid = false;
            float SampledDepth = -1.0;
            GBuffer.DecodeDepth(ViewportUV, true, bDepthValid, SampledDepth);
            if (bDepthValid)
            {
                SceneDepth = SampledDepth;
            }
        }
    }
}
#endif

float3 ToDrop = Pos - User.CameraPos;
float DistCm = max(length(ToDrop), 1.0);
float ViewDepthCm = dot(ToDrop, User.CameraFwd);
bool bHitSurface = bInsideView && (SceneDepth > 20.0) && (ViewDepthCm > SceneDepth - 6.0);
bool bBelowGround = (Pos.z < User.GroundZ - 25.0);
bool bUnderBridge = (Pos.x >= User.ShelterMin.x && Pos.x <= User.ShelterMax.x &&
                     Pos.y >= User.ShelterMin.y && Pos.y <= User.ShelterMax.y &&
                     Pos.z <= User.ShelterMax.z && Pos.z >= User.ShelterMin.z);

if (bHitSurface || bBelowGround)
{
    // Recycle collided raindrop back to top of toroidal box so drops never pass through roofs/bridges/road
    Pos.z = BoxCenter.z + 0.48 * BoxSize.z;
}

// 5. Route B: Unified motion-field 1.1px razor-thin catchlight hairlines (45:1..90:1 aspect)
//    Matches 3-shell conical parallax continuum velocity vector (0.30x clamped to 11.5 m/s -> ~44 deg max tilt).
float3 CamVelEff = User.CameraVel * 0.30;
float CamVelLen = length(CamVelEff);
if (CamVelLen > 1150.0)
{
    CamVelEff *= (1150.0 / CamVelLen);
}
float3 RelCamVel = Vel - CamVelEff;
float RelSpeedCmS = max(length(RelCamVel), 320.0);
float ViewAlign = saturate(dot(ToDrop / DistCm, User.CameraFwd));
float VanishDamp = 1.0 - smoothstep(0.95, 0.992, ViewAlign);
float ShutterLengthCm = clamp(RelSpeedCmS * 0.036, 38.0, 96.0) * lerp(0.35, 1.0, VanishDamp);
float BaseWidthCm = lerp(0.24, 0.44, DropClass);
float MinPixelWidthCm = DistCm * 0.00046 * clamp(User.CameraFovScale, 0.32, 1.0);
Particles.SpriteSize = float2(max(BaseWidthCm, MinPixelWidthCm), ShutterLengthCm);

// 6. World-space Focus Car Headlight Cone Mie Forward-Scattering
float3 Tint = max(User.SunAndSkyTint.rgb, float3(0.24, 0.29, 0.36));
float HeadEnable = saturate((User.HeadlightBoost - 1.0) * 0.85);
float ConeBoost = 0.0;
if (HeadEnable > 0.01)
{
    float3 hFwd = normalize(User.HeadlightDir + float3(1e-4, 0.0, 0.0));
    float3 hDelta = Pos - User.HeadlightPos;
    float along = dot(hDelta, hFwd);
    if (along > 120.0 && along < 4800.0)
    {
        float3 perp = hDelta - hFwd * along;
        float hSpread = 115.0 + along * 0.42;
        float vSpread = 85.0 + along * 0.24;
        float latSq = (perp.x * perp.x + perp.y * perp.y) / max(hSpread * hSpread, 1.0);
        float vertSq = (perp.z * perp.z) / max(vSpread * vSpread, 1.0);
        float cone = exp(-(latSq + vertSq) * 2.1) * smoothstep(120.0, 420.0, along) * pow(1.0 - saturate(along / 4800.0), 1.5);
        ConeBoost = cone * HeadEnable;
        Tint += float3(0.95, 1.02, 1.12) * (ConeBoost * 0.65);
    }
}

float NearFade = smoothstep(230.0, 480.0, DistCm);
float FarFade = 1.0 - smoothstep(1700.0, 2400.0, DistCm);
float FovAtten = lerp(0.74, 1.0, saturate(User.CameraFovScale));
float ClassAlpha = lerp(0.45, 0.85, DropClass);
// Balanced catchlight density seamlessly complementing the continuous 3-shell conical rain continuum
float BaseAlpha = lerp(0.16, 0.32, saturate(User.RainIntensity)) * (1.0 + ConeBoost * 1.15);
float Alpha = (bHitSurface || bBelowGround || bUnderBridge)
    ? 0.0
    : saturate(NearFade * FarFade * FovAtten * ClassAlpha * BaseAlpha);

Particles.Position = Pos;
Particles.Velocity = RelCamVel; // drives VelocityAligned sprite orientation cleanly
Particles.Color = float4(Tint, Alpha);
)HLSL");
		return Code;
	}

	static FString BuildFarCurtainSpawnHlsl()
	{
		return TEXT(R"HLSL(
// FarStormCurtain Spawn: 3,600 soft distant atmospheric storm rain drops (18..48 m)
float Seed = float(ExecIndex()) + frac(Engine.Time * 0.19) * 10000.0;
float h0 = frac(sin(Seed * 12.9898 + 4.17) * 43758.5453);
float h1 = frac(sin(Seed * 78.2330 + 7.31) * 24634.6345);
float h2 = frac(sin(Seed * 39.4250 + 9.83) * 19384.2917);
float h3 = frac(sin(Seed * 93.7110 + 3.59) * 61239.8123);

float3 BoxCenter = User.CameraPos + User.CameraFwd * 1800.0 + float3(0.0, 0.0, 420.0);
Particles.Position = BoxCenter + float3(
    (h0 - 0.5) * 4800.0,
    (h1 - 0.5) * 4800.0,
    (h2 - 0.5) * 2200.0);

float FallSpeedCmS = lerp(850.0, 1220.0, h3);
Particles.Velocity = float3(User.WindVelocity.x * 1.15, User.WindVelocity.y * 1.15, -FallSpeedCmS);
Particles.Lifetime = lerp(0.85, 1.20, h0);
Particles.Age = 0.0;
Particles.SpriteSize = float2(lerp(1.05, 1.85, h1), lerp(32.0, 62.0, h2));
Particles.Color = float4(User.SunAndSkyTint.rgb, 0.0);
)HLSL");
	}

	static FString BuildFarCurtainUpdateHlsl()
	{
		return TEXT(R"HLSL(
float dt = max(Engine.DeltaTime, 0.0001);
float3 Pos = Particles.Position;
float3 Vel = Particles.Velocity;

float t = Engine.Time * 0.55;
float3 pf = Pos * 0.0009;
float3 Gust = float3(sin(pf.y + t) * 35.0, cos(pf.x - t * 0.5) * 35.0, 0.0);
Vel = lerp(Vel, float3(User.WindVelocity.x, User.WindVelocity.y, Vel.z) + Gust, saturate(dt * 3.0));
Pos += Vel * dt;

// Route B-v3: Inverse-FOV telephoto focal-zone shift (shifts FarCurtain to 50..150 m on TV cams!)
float TeleScale = 1.0 / clamp(User.CameraFovScale, 0.28, 1.0);
float ForwardOffsetCm = 1800.0 * lerp(1.0, TeleScale, smoothstep(0.78, 0.42, User.CameraFovScale));
float3 BoxCenter = User.CameraPos + User.CameraFwd * ForwardOffsetCm + float3(0.0, 0.0, 420.0);
float3 BoxSize = float3(4800.0, 4800.0, 2200.0);
float3 Rel = Pos - BoxCenter;
Rel = frac(Rel / BoxSize + 0.5) * BoxSize - 0.5 * BoxSize;
Pos = BoxCenter + Rel;

float DistCm = max(length(Pos - User.CameraPos), 1.0);
bool bUnderBridge = (Pos.x >= User.ShelterMin.x && Pos.x <= User.ShelterMax.x &&
                     Pos.y >= User.ShelterMin.y && Pos.y <= User.ShelterMax.y &&
                     Pos.z <= User.ShelterMax.z && Pos.z >= User.ShelterMin.z);

float NearStart = 1200.0 * lerp(1.0, TeleScale * 0.75, smoothstep(0.78, 0.42, User.CameraFovScale));
float FarEnd = ForwardOffsetCm + 2800.0;
float NearFade = smoothstep(NearStart * 0.75, NearStart, DistCm);
float FarFade = 1.0 - smoothstep(FarEnd - 900.0, FarEnd, DistCm);
// Telephoto optical depth compression boosts distant rain density cleanly on TV Broadcast (silv_03)!
float TeleBoost = lerp(1.55, 0.78, saturate(User.CameraFovScale));
float MinWidth = DistCm * 0.00055 * clamp(User.CameraFovScale, 0.30, 1.0);
float LenCm = clamp(lerp(56.0, 108.0, saturate(TeleBoost - 0.7)), 48.0, 118.0);
Particles.SpriteSize = float2(max(0.55, MinWidth), LenCm);
float Alpha = bUnderBridge ? 0.0 : saturate(NearFade * FarFade * TeleBoost * lerp(0.08, 0.17, saturate(User.RainIntensity)));

// Align far streaks to unified wind + mild camera motion field
float3 CamVelEff = User.CameraVel * 0.40;
float CamVelLen = length(CamVelEff);
if (CamVelLen > 1800.0)
{
    CamVelEff *= (1800.0 / CamVelLen);
}
Particles.Position = Pos;
Particles.Velocity = Vel - CamVelEff;
Particles.Color = float4(User.SunAndSkyTint.rgb, Alpha);
)HLSL");
	}

	static FString BuildMicroSplashSpawnHlsl()
	{
		return TEXT(R"HLSL(
// CollisionMicroSplashes Spawn: 1,600+ delicate GPU SceneDepth-projected micro-splashes
// Lands directly on visible wet asphalt, car hoods/roofs, rear wings & bridge tops;
// strictly rejects sky, vertical walls (N.z < 0.45), and sheltered Suzuka bridge underpass!
float Seed = float(ExecIndex()) + frac(Engine.Time * 1.37) * 20000.0;
float h0 = frac(sin(Seed * 12.9898 + 0.71) * 43758.5453);
float h1 = frac(sin(Seed * 78.2330 + 3.19) * 24634.6345);
float h2 = frac(sin(Seed * 39.4250 + 6.47) * 19384.2917);
float h3 = frac(sin(Seed * 93.7110 + 9.23) * 61239.8123);

// Probe candidate world point in forward camera frustum (2.2 m .. 24 m ahead)
float ForwardDistCm = lerp(240.0, 2350.0, h0 * h0);
float LateralFrac = (h1 - 0.5) * 2.0;
float VerticalFrac = lerp(-0.52, 0.24, h2);
float LateralSpanCm = ForwardDistCm * 0.78 * lerp(0.45, 1.0, saturate(User.CameraFovScale));
float VertSpanCm = ForwardDistCm * 0.48 * lerp(0.45, 1.0, saturate(User.CameraFovScale));
float3 ProbePos = User.CameraPos
    + User.CameraFwd * ForwardDistCm
    + User.CameraRight * (LateralFrac * LateralSpanCm)
    + User.CameraUp * (VerticalFrac * VertSpanCm);

float SceneDepth = -1.0;
bool bInsideView = false;
float3 HitPosW = float3(0.0, 0.0, 0.0);
float3 HitNormalW = float3(0.0, 0.0, 1.0);
#if GPU_SIMULATION
{
    float3 LwcTile = GetEngineOwnerLWCTile();
    FLWCVector3 LwcSamplePos = MakeLWCVector3(LwcTile, ProbePos);
    float4 SamplePosition = float4(LWCToFloat(LWCAdd(LwcSamplePos, PrimaryView.TileOffset.PreViewTranslation)), 1.0);
    float4 ClipPosition = mul(SamplePosition, View.TranslatedWorldToClip);
    if (ClipPosition.w > 0.0001)
    {
        float2 ScreenPosition = ClipPosition.xy / ClipPosition.w;
        if (all(abs(ScreenPosition.xy) <= float2(1.0, 1.0)))
        {
            bInsideView = true;
            float2 ViewportUV = float2(ScreenPosition.x * 0.5 + 0.5, -ScreenPosition.y * 0.5 + 0.5);
            bool bDepthValid = false;
            float SampledDepth = -1.0;
            GBuffer.DecodeDepth(ViewportUV, true, bDepthValid, SampledDepth);
            bool bNormalValid = false;
            float3 SampledNormal = float3(0.0, 0.0, 1.0);
            GBuffer.DecodeWorldNormal(ViewportUV, true, bNormalValid, SampledNormal);
            if (bDepthValid)
            {
                SceneDepth = SampledDepth;
                FLWCVector3 WorldPosition = WorldPositionFromSceneDepth(ScreenPosition.xy, SceneDepth);
                LWCSetTile(WorldPosition, LWCGetTile(WorldPosition) - LwcTile);
                HitPosW = LWCToFloat(WorldPosition);
                if (bNormalValid)
                {
                    HitNormalW = SampledNormal;
                }
            }
        }
    }
}
#endif

bool bUnderBridge = (HitPosW.x >= User.ShelterMin.x && HitPosW.x <= User.ShelterMax.x &&
                     HitPosW.y >= User.ShelterMin.y && HitPosW.y <= User.ShelterMax.y &&
                     HitPosW.z <= User.ShelterMax.z && HitPosW.z >= User.ShelterMin.z);
bool bValidSurface = bInsideView && (SceneDepth > 180.0) && (SceneDepth < 2600.0) && (HitNormalW.z > 0.45) && !bUnderBridge;

float CamSpeedCmS = length(User.CameraVel);
// Route B: Keep delicate low-altitude tarmac impact splash-haze subtly active at highway speed (0.36 floor)
// instead of shutting off completely above 28 m/s, eliminating dead-flat tarmac in Kemmel/Blanchimont!
float SpeedGate = lerp(1.0, 0.36, smoothstep(1400.0, 5200.0, CamSpeedCmS));
if (bValidSurface && SpeedGate > 0.02)
{
    Particles.Position = HitPosW + HitNormalW * 0.8;
    float Angle = h3 * 6.2831853;
    float HorizSpd = lerp(10.0, 22.0, h1);
    float UpSpd = lerp(14.0, 32.0, h2);
    float3 Radial = float3(cos(Angle) * HorizSpd, sin(Angle) * HorizSpd, 0.0);
    Particles.Velocity = HitNormalW * UpSpd + Radial + User.WindVelocity * 0.04;
    Particles.Lifetime = lerp(0.08, 0.16, h0);
    Particles.Age = 0.0;
    float WidthCm = lerp(2.2, 4.4, h3);
    float HeightCm = lerp(1.4, 2.8, h1);
    Particles.SpriteSize = float2(WidthCm, HeightCm);
    float DistFade = smoothstep(180.0, 380.0, SceneDepth) * (1.0 - smoothstep(1300.0, 2100.0, SceneDepth));
    float BaseAlpha = DistFade * SpeedGate * lerp(0.16, 0.30, saturate(User.RainIntensity));
    Particles.Color = float4(User.SunAndSkyTint.rgb, BaseAlpha);
    Particles.Mass = BaseAlpha;
}
else
{
    // Cull invalid sky/wall/under-bridge candidates immediately with 0 visibility
    Particles.Position = User.CameraPos - float3(0.0, 0.0, 50000.0);
    Particles.Velocity = float3(0.0, 0.0, 0.0);
    Particles.Lifetime = 0.02;
    Particles.Age = 0.02;
    Particles.SpriteSize = float2(0.0, 0.0);
    Particles.Color = float4(0.0, 0.0, 0.0, 0.0);
    Particles.Mass = 0.0;
}
)HLSL");
	}

	static FString BuildMicroSplashUpdateHlsl()
	{
		return TEXT(R"HLSL(
float dt = max(Engine.DeltaTime, 0.0001);
float GravityCmS2 = -980.0; // SI standard gravity (-9.80 m/s^2)
float3 Vel = Particles.Velocity;
Vel.z += GravityCmS2 * dt;
Vel *= max(0.0, 1.0 - dt * 1.6); // micro-droplet air drag
Particles.Position += Vel * dt;
Particles.Velocity = Vel;

float LifeNorm = saturate(Particles.Age / max(Particles.Lifetime, 0.05));
float Fade = smoothstep(0.0, 0.12, LifeNorm) * pow(1.0 - LifeNorm, 1.35);
Particles.Color = float4(User.SunAndSkyTint.rgb, Particles.Mass * Fade);
)HLSL");
	}

	static bool ConfigureGpuEmitter(
		UNiagaraSystem* System,
		FName EmitterName,
		UNiagaraEmitter* TemplateEmitter,
		UNiagaraScript* SpawnRateScript,
		UNiagaraScript* SpawnModule,
		UNiagaraScript* UpdateModule,
		FName UserSpawnRateVarName,
		UMaterialInterface* SpriteMaterial,
		ENiagaraSpriteAlignment Alignment,
		int32 PreAllocationCount,
		FNiagaraExternalEditContext& Context,
		FAutomationTestBase* Test)
	{
		FNiagaraExt_EmitterTopology Topology;
		UNiagaraExternalEditUtilities::AddEmitter(TemplateEmitter, EmitterName, Topology, Context);
		if (Context.HasErrors())
		{
			return false;
		}

		// Configure emitter directly for GPUComputeSim + FixedBounds (never frustum-culled!) + pre-allocation.
		FNiagaraEmitterHandle* Handle = nullptr;
		for (FNiagaraEmitterHandle& H : System->GetEmitterHandles())
		{
			if (H.GetName() == EmitterName)
			{
				Handle = &H;
				break;
			}
		}
		if (!Handle || !Handle->GetEmitterData())
		{
			if (Test) Test->AddError(FString::Printf(TEXT("Failed to locate emitter handle %s"), *EmitterName.ToString()));
			return false;
		}

		FVersionedNiagaraEmitterData* EmitterData = Handle->GetEmitterData();
		EmitterData->SimTarget = ENiagaraSimTarget::GPUComputeSim;
		EmitterData->bLocalSpace = false;
		EmitterData->CalculateBoundsMode = ENiagaraEmitterCalculateBoundMode::Fixed;
		EmitterData->FixedBounds = FBox(FVector(-16000.0), FVector(16000.0));
		EmitterData->AllocationMode = EParticleAllocationMode::ManualEstimate;
		EmitterData->PreAllocationCount = PreAllocationCount;

		// Remove default template modules we replace (e.g. InitializeParticle / SolveForcesAndVelocity)
		// while preserving EmitterState (looping lifecycle).
		for (const FNiagaraExt_ModuleTopology& Mod : Topology.ParticleSpawnScript.Modules)
		{
			FNiagaraExt_StackItemReference ModRef(System, EmitterName, TEXT("ParticleSpawnScript"), Mod.ModuleName);
			UNiagaraExternalEditUtilities::RemoveModule(ModRef, Context);
		}
		for (const FNiagaraExt_ModuleTopology& Mod : Topology.ParticleUpdateScript.Modules)
		{
			// Keep ParticleState (age/lifetime/death tracking), remove default solver/forces.
			if (!Mod.ModuleName.ToString().Contains(TEXT("ParticleState")))
			{
				FNiagaraExt_StackItemReference ModRef(System, EmitterName, TEXT("ParticleUpdateScript"), Mod.ModuleName);
				UNiagaraExternalEditUtilities::RemoveModule(ModRef, Context);
			}
		}

		// Add SpawnRate module to EmitterUpdate and bind its SpawnRate input to User.SpawnRate*.
		{
			FNiagaraExt_StackItemReference EmUpdateRef(System, EmitterName, TEXT("EmitterUpdateScript"));
			FNiagaraExt_ModuleTopology SpawnRateTopo;
			UNiagaraExternalEditUtilities::AddModule(EmUpdateRef, SpawnRateScript, SpawnRateTopo, Context);
			if (!Context.HasErrors())
			{
				LinkFloatInputToUserVar(
					System, EmitterName, TEXT("EmitterUpdateScript"),
					SpawnRateTopo.ModuleName, TEXT("SpawnRate"), UserSpawnRateVarName, Context);
			}
		}

		// Declare Particles.Mass in the particle parameter map before our CustomHLSL Spawn/Update modules.
		{
			FNiagaraExt_StackItemReference PSpawnRef(System, EmitterName, TEXT("ParticleSpawnScript"));
			FNiagaraExt_SetParameterEntry MassEntry;
			MassEntry.Variable.Name = TEXT("Particles.Mass");
			MassEntry.Variable.Type = FNiagaraTypeDefinition::GetFloatDef();
			FNiagaraFloat DefaultMass;
			DefaultMass.Value = 1.0f;
			MassEntry.DefaultValue.InitializeAs<FNiagaraFloat>(DefaultMass);
			FNiagaraExt_ModuleTopology SetParamTopo;
			UNiagaraExternalEditUtilities::AddSetParametersModule(PSpawnRef, { MassEntry }, SetParamTopo, Context);

			FNiagaraExt_ModuleTopology SpawnModTopo;
			UNiagaraExternalEditUtilities::AddModule(PSpawnRef, SpawnModule, SpawnModTopo, Context);
		}
		{
			FNiagaraExt_StackItemReference PUpdateRef(System, EmitterName, TEXT("ParticleUpdateScript"));
			FNiagaraExt_ModuleTopology UpdateModTopo;
			UNiagaraExternalEditUtilities::AddModule(PUpdateRef, UpdateModule, UpdateModTopo, Context);
		}

		// Configure Sprite Renderer (MSM_UNLIT Niagara sprite material, proper alignment & sort order).
		UNiagaraSpriteRendererProperties* SpriteRenderer = nullptr;
		for (UNiagaraRendererProperties* R : EmitterData->GetRenderers())
		{
			if (UNiagaraSpriteRendererProperties* SR = Cast<UNiagaraSpriteRendererProperties>(R))
			{
				SpriteRenderer = SR;
				break;
			}
		}
		if (!SpriteRenderer)
		{
			FNiagaraExt_StackItemReference RendRef(System, EmitterName);
			FNiagaraExt_RendererRef OutRend;
			UNiagaraExternalEditUtilities::AddRenderer(RendRef, UNiagaraSpriteRendererProperties::StaticClass(), OutRend, Context);
			for (UNiagaraRendererProperties* R : EmitterData->GetRenderers())
			{
				if (UNiagaraSpriteRendererProperties* SR = Cast<UNiagaraSpriteRendererProperties>(R))
				{
					SpriteRenderer = SR;
					break;
				}
			}
		}
		if (SpriteRenderer)
		{
			SpriteRenderer->Material = SpriteMaterial;
			SpriteRenderer->Alignment = Alignment;
			SpriteRenderer->FacingMode = ENiagaraSpriteFacingMode::FaceCamera;
			SpriteRenderer->SortOrderHint = 3;
			SpriteRenderer->bRemoveHMDRollInVR = false;
		}

		return !Context.HasErrors();
	}

	static bool BuildAndSaveTourRainNiagaraSystem(FAutomationTestBase* Test)
	{
		UNiagaraEmitter* MinimalEmitter = LoadObject<UNiagaraEmitter>(nullptr, MinimalEmitterPath);
		UNiagaraScript* SpawnRateScript = LoadObject<UNiagaraScript>(nullptr, SpawnRateModulePath);
		UMaterialInterface* DropMat     = LoadObject<UMaterialInterface>(nullptr, DropMaterialPath);
		UMaterialInterface* BokehMat    = LoadObject<UMaterialInterface>(nullptr, BokehMaterialPath);
		UMaterialInterface* SplashMat   = LoadObject<UMaterialInterface>(nullptr, SplashMaterialPath);

		if (!MinimalEmitter || !SpawnRateScript || !DropMat || !BokehMat || !SplashMat)
		{
			if (Test)
			{
				Test->AddError(FString::Printf(
					TEXT("Missing prerequisites for NS_TourRainGPU (Minimal=%d SpawnRate=%d DropMat=%d BokehMat=%d SplashMat=%d). Run CreateRainV21Assets.py first."),
					MinimalEmitter != nullptr, SpawnRateScript != nullptr, DropMat != nullptr, BokehMat != nullptr, SplashMat != nullptr));
			}
			return false;
		}

		// 1. Build and save all 8 modular GPU HLSL scripts under /Game/UnrealTour/VFX/.
		UNiagaraScript* NearSpawnMod   = CreateCustomHlslModuleScript(TEXT("NMS_TourRainNearSpawn"),   BuildNearBokehSpawnHlsl(),   false, Test);
		UNiagaraScript* NearUpdateMod  = CreateCustomHlslModuleScript(TEXT("NMS_TourRainNearUpdate"),  BuildNearBokehUpdateHlsl(),  true,  Test);
		UNiagaraScript* MidSpawnMod    = CreateCustomHlslModuleScript(TEXT("NMS_TourRainMidSpawn"),    BuildMidRainSpawnHlsl(),     false, Test);
		UNiagaraScript* MidUpdateMod   = CreateCustomHlslModuleScript(TEXT("NMS_TourRainMidUpdate"),   BuildMidRainUpdateHlsl(),    true,  Test);
		UNiagaraScript* FarSpawnMod    = CreateCustomHlslModuleScript(TEXT("NMS_TourRainFarSpawn"),    BuildFarCurtainSpawnHlsl(),  false, Test);
		UNiagaraScript* FarUpdateMod   = CreateCustomHlslModuleScript(TEXT("NMS_TourRainFarUpdate"),   BuildFarCurtainUpdateHlsl(), false, Test);
		UNiagaraScript* SplashSpawnMod = CreateCustomHlslModuleScript(TEXT("NMS_TourRainSplashSpawn"), BuildMicroSplashSpawnHlsl(), true,  Test);
		UNiagaraScript* SplashUpdateMod= CreateCustomHlslModuleScript(TEXT("NMS_TourRainSplashUpdate"),BuildMicroSplashUpdateHlsl(),false, Test);

		if (!NearSpawnMod || !NearUpdateMod || !MidSpawnMod || !MidUpdateMod
			|| !FarSpawnMod || !FarUpdateMod || !SplashSpawnMod || !SplashUpdateMod)
		{
			return false;
		}

		// 2. Create fresh UNiagaraSystem /Game/UnrealTour/VFX/NS_TourRainGPU.
		const FString SystemPkgPath = FString::Printf(TEXT("%s/%s"), VfxPackageRoot, SystemAssetName);
		UPackage* OldPkg = FindPackage(nullptr, *SystemPkgPath);
		if (!OldPkg)
		{
			OldPkg = LoadPackage(nullptr, *SystemPkgPath, LOAD_Quiet | LOAD_NoWarn);
		}
		if (OldPkg)
		{
			OldPkg->FullyLoad();
			if (UObject* OldObj = FindObject<UObject>(OldPkg, SystemAssetName))
			{
				OldObj->ClearFlags(RF_Public | RF_Standalone);
				OldObj->Rename(nullptr, GetTransientPackage(), REN_DontCreateRedirectors | REN_NonTransactional);
			}
		}

		FNiagaraExternalEditContext CreateCtx;
		UNiagaraSystem* System = UNiagaraExternalEditUtilities::CreateNiagaraSystem(
			SystemAssetName, VfxPackageRoot, nullptr, CreateCtx);
		if (!System || CreateCtx.HasErrors())
		{
			for (const FText& Err : CreateCtx.Errors)
			{
				if (Test) Test->AddError(FString::Printf(TEXT("CreateNiagaraSystem error: %s"), *Err.ToString()));
			}
			return false;
		}

		// Warmup guarantees zero empty rain frames on activation & camera cuts!
		System->SetWarmupTime(0.40f);
		System->SetWarmupTickDelta(0.05f);
		System->bFixedBounds = true;
		System->SetFixedBounds(FBox(FVector(-6000.0), FVector(6000.0)));

		FNiagaraExternalEditContext Ctx(System);

		// 3. Register all Niagara User Parameters consumed by the 4 GPU emitters.
		const TArray<FNiagaraExt_UserVariable> UserVars = {
			MakeUserVec3(TEXT("User.CameraPos"),       FVector3f::ZeroVector),
			MakeUserVec3(TEXT("User.CameraFwd"),       FVector3f(1.0f, 0.0f, 0.0f)),
			MakeUserVec3(TEXT("User.CameraRight"),     FVector3f(0.0f, 1.0f, 0.0f)),
			MakeUserVec3(TEXT("User.CameraUp"),        FVector3f(0.0f, 0.0f, 1.0f)),
			MakeUserVec3(TEXT("User.CameraVel"),       FVector3f::ZeroVector),
			MakeUserFloat(TEXT("User.CameraFovScale"), 1.0f),
			MakeUserFloat(TEXT("User.RainIntensity"),  1.0f),
			MakeUserVec3(TEXT("User.WindVelocity"),    FVector3f(250.0f, -120.0f, 0.0f)),
			MakeUserColor(TEXT("User.SunAndSkyTint"),  FLinearColor(0.45f, 0.52f, 0.62f, 1.0f)),
			MakeUserFloat(TEXT("User.GroundZ"),        0.0f),
			MakeUserVec3(TEXT("User.HeadlightPos"),    FVector3f(0.0f, 0.0f, -50000.0f)),
			MakeUserVec3(TEXT("User.HeadlightDir"),    FVector3f(1.0f, 0.0f, 0.0f)),
			MakeUserFloat(TEXT("User.HeadlightBoost"), 1.0f),
			MakeUserFloat(TEXT("User.WakeStrength"),   1.0f),
			MakeUserVec3(TEXT("User.FocusCarPos"),     FVector3f(0.0f, 0.0f, -50000.0f)),
			MakeUserVec3(TEXT("User.FocusCarVel"),     FVector3f::ZeroVector),
			MakeUserVec3(TEXT("User.FocusCarFwd"),     FVector3f(1.0f, 0.0f, 0.0f)),
			MakeUserVec3(TEXT("User.FocusCarRight"),   FVector3f(0.0f, 1.0f, 0.0f)),
			MakeUserVec3(TEXT("User.Rival0Pos"),       FVector3f(0.0f, 0.0f, -50000.0f)),
			MakeUserVec3(TEXT("User.Rival0Vel"),       FVector3f::ZeroVector),
			MakeUserVec3(TEXT("User.Rival0Fwd"),       FVector3f(1.0f, 0.0f, 0.0f)),
			MakeUserVec3(TEXT("User.Rival1Pos"),       FVector3f(0.0f, 0.0f, -50000.0f)),
			MakeUserVec3(TEXT("User.Rival1Vel"),       FVector3f::ZeroVector),
			MakeUserVec3(TEXT("User.Rival1Fwd"),       FVector3f(1.0f, 0.0f, 0.0f)),
			MakeUserVec3(TEXT("User.ShelterMin"),      FVector3f(1e9f, 1e9f, 1e9f)),
			MakeUserVec3(TEXT("User.ShelterMax"),      FVector3f(-1e9f, -1e9f, -1e9f)),
			MakeUserFloat(TEXT("User.SpawnRateNear"),  DefaultSpawnRateNear),
			MakeUserFloat(TEXT("User.SpawnRateMid"),   DefaultSpawnRateMid),
			MakeUserFloat(TEXT("User.SpawnRateFar"),   DefaultSpawnRateFar),
			MakeUserFloat(TEXT("User.SpawnRateSplash"),DefaultSpawnRateSplash),
		};
		for (const FNiagaraExt_UserVariable& Var : UserVars)
		{
			UNiagaraExternalEditUtilities::AddUserVariable(System, Var, Ctx);
		}

		// 4. Configure the 4 GPU emitters (20,000 Ultra GPU particles total).
		bool bOk = true;
		bOk &= ConfigureGpuEmitter(System, TEXT("NearBokehDrops"), MinimalEmitter, SpawnRateScript,
			NearSpawnMod, NearUpdateMod, TEXT("User.SpawnRateNear"), BokehMat,
			ENiagaraSpriteAlignment::VelocityAligned, 2000, Ctx, Test);
		bOk &= ConfigureGpuEmitter(System, TEXT("MidRainParticles"), MinimalEmitter, SpawnRateScript,
			MidSpawnMod, MidUpdateMod, TEXT("User.SpawnRateMid"), DropMat,
			ENiagaraSpriteAlignment::VelocityAligned, 14000, Ctx, Test);
		bOk &= ConfigureGpuEmitter(System, TEXT("FarStormCurtain"), MinimalEmitter, SpawnRateScript,
			FarSpawnMod, FarUpdateMod, TEXT("User.SpawnRateFar"), DropMat,
			ENiagaraSpriteAlignment::VelocityAligned, 4000, Ctx, Test);
		bOk &= ConfigureGpuEmitter(System, TEXT("CollisionMicroSplashes"), MinimalEmitter, SpawnRateScript,
			SplashSpawnMod, SplashUpdateMod, TEXT("User.SpawnRateSplash"), SplashMat,
			ENiagaraSpriteAlignment::Unaligned, 2000, Ctx, Test);

		if (!bOk || Ctx.HasErrors())
		{
			for (const FText& Err : Ctx.Errors)
			{
				if (Test) Test->AddError(FString::Printf(TEXT("Niagara builder error: %s"), *Err.ToString()));
			}
			return false;
		}

		// 5. Force synchronous compilation and verify 0 compile errors!
		System->RequestCompile(false);
		System->WaitForCompilationComplete(true, true);

		FNiagaraExt_SystemCompileState CompileState;
		UNiagaraExternalEditUtilities::GetSystemCompileState(System, CompileState, Ctx);
		if (CompileState.bHasErrors)
		{
			for (const FNiagaraExt_ScriptCompileInfo& Info : CompileState.Scripts)
			{
				for (const FNiagaraExt_CompileEvent& Ev : Info.CompileEvents)
				{
					if (Ev.Severity == ENiagaraExt_CompileEventSeverity::Error)
					{
						if (Test)
						{
							Test->AddError(FString::Printf(
								TEXT("Niagara compile ERROR [%s/%s]: %s"),
								*Info.EmitterName.ToString(), *Info.ScriptName.ToString(), *Ev.Message));
						}
					}
				}
			}
			return false;
		}

		// 6. Save NS_TourRainGPU.uasset cleanly.
		if (!SaveAssetPackage(System->GetOutermost(), System, SystemAssetName))
		{
			if (Test) Test->AddError(TEXT("Failed to save NS_TourRainGPU.uasset"));
			return false;
		}

		if (Test)
		{
			Test->AddInfo(FString::Printf(
				TEXT("Built & compiled NS_TourRainGPU cleanly: %d GPU emitters, 0 errors, warnings=%d"),
				System->GetNumEmitters(), CompileState.bHasWarnings ? 1 : 0));
		}
		return true;
	}

	// =========================================================================
	// Route B: Pure GPU Niagara 3-Emitter World-Space Volumetric Wake Tunnel & Micro-Spray System
	//   /Game/UnrealTour/VFX/NS_TourSprayDropletsGPU (~10,500 GPU particles, +0.00 MB RT Pool)
	//   Emitter 1: RoosterCoreMist      (~3,400 GPU particles, swept Prev->Cur birth + pre-aging, fast forward arrest, 1.5..2.65 s lingering track wake)
	//   Emitter 2: DiffuserVortexPlume  (~2,800 GPU particles, swept Prev->Cur birth + pre-aging, helical diffuser wake, 1.9..3.3 s lingering 30..60 m tunnel)
	//   Emitter 3: FineAtomizedSpray    (~4,300 GPU particles, delicate 0.32..0.88 cm asymmetric flecks, zero focus neon-red comb-streaks!)
	// =========================================================================

	static FString BuildRoosterCoreMistSpawnHlsl()
	{
		return TEXT(R"HLSL(
// RoosterCoreMist Spawn: Swept-segment sub-frame GPU spawning + pre-aging (0 pulsing, 0 L/R phase lock!)
float dt = clamp(Engine.DeltaTime, 0.004, 0.05);
float Seed = float(ExecIndex()) + frac(Engine.Time * 2.17) * 40000.0;
float h0 = frac(sin(Seed * 12.9898 + 1.31) * 43758.5453);
float h1 = frac(sin(Seed * 78.2330 + 3.73) * 24634.6345);
float h2 = frac(sin(Seed * 39.4250 + 5.91) * 19384.2917);
float h3 = frac(sin(Seed * 93.7110 + 7.47) * 61239.8123);
float h4 = frac(sin(Seed * 51.1370 + 9.19) * 37123.5193);
float h5 = frac(sin(Seed * 27.6190 + 4.83) * 51823.7131);

float4 p0 = User.Car0Params;
float4 p1 = User.Car1Params;
float4 p2 = User.Car2Params;
float4 p3 = User.Car3Params;
// Physical V^1.50 speed scaling ensures 200 km/h Kemmel is dramatically denser than 90 km/h braking!
float s0 = pow(saturate((p0.x - 750.0) / 4600.0), 1.50) * saturate(p0.y) * (1.0 + 0.75 * saturate(p0.z));
float s1 = pow(saturate((p1.x - 750.0) / 4600.0), 1.50) * saturate(p1.y) * (1.0 + 0.75 * saturate(p1.z));
float s2 = pow(saturate((p2.x - 750.0) / 4600.0), 1.50) * saturate(p2.y) * (1.0 + 0.75 * saturate(p2.z));
float s3 = pow(saturate((p3.x - 750.0) / 4600.0), 1.50) * saturate(p3.y) * (1.0 + 0.75 * saturate(p3.z));
float w0 = s0 * 1.35;
float w1 = s1 * 1.85;
float w2 = s2 * 1.30;
float w3 = s3 * 0.95;
float wSum = w0 + w1 + w2 + w3;

if (wSum <= 0.01)
{
    Particles.Position = User.CameraPos - float3(0.0, 0.0, 50000.0);
    Particles.Velocity = float3(0.0, 0.0, 0.0);
    Particles.Lifetime = 0.02;
    Particles.Age = 0.02;
    Particles.SpriteSize = float2(0.0, 0.0);
    Particles.Color = float4(0.0, 0.0, 0.0, 0.0);
    Particles.Mass = 0.0;
}
else
{
    float pick = h0 * wSum;
    float3 rL = User.Car0RearL; float3 rR = User.Car0RearR;
    float3 fL = User.Car0FrontL; float3 fR = User.Car0FrontR;
    float3 fwd = User.Car0Fwd; float3 right = User.Car0Right;
    float4 cp = p0;
    float carSpeedDrive = s0;
    bool bIsFocus = (User.Car0IsFocus > 0.5);
    if (pick > w0 && pick <= (w0 + w1))
    {
        rL = User.Car1RearL; rR = User.Car1RearR; fL = User.Car1FrontL; fR = User.Car1FrontR;
        fwd = User.Car1Fwd; right = User.Car1Right; cp = p1; carSpeedDrive = s1; bIsFocus = false;
    }
    else if (pick > (w0 + w1) && pick <= (w0 + w1 + w2))
    {
        rL = User.Car2RearL; rR = User.Car2RearR; fL = User.Car2FrontL; fR = User.Car2FrontR;
        fwd = User.Car2Fwd; right = User.Car2Right; cp = p2; carSpeedDrive = s2; bIsFocus = false;
    }
    else if (pick > (w0 + w1 + w2))
    {
        rL = User.Car3RearL; rR = User.Car3RearR; fL = User.Car3FrontL; fR = User.Car3FrontR;
        fwd = User.Car3Fwd; right = User.Car3Right; cp = p3; carSpeedDrive = s3; bIsFocus = false;
    }

    // 80% rear tires (primary rooster-tails), 20% front tires
    bool bRear = (h1 < 0.80);
    bool bRightSide = (h2 >= 0.5);
    float sideSign = bRightSide ? 1.0 : -1.0;
    float3 wheelPos = bRear ? (bRightSide ? rR : rL) : (bRightSide ? fR : fL);
    float3 up = float3(0.0, 0.0, 1.0);
    float speed = cp.x;
    float wet = saturate(cp.y);
    float puddle = saturate(cp.z);

    // Swept-segment sub-frame birth interpolation along PrevWheelPos -> CurWheelPos + pre-aging!
    float subT = h5;
    float sweptBackCm = speed * dt * subT;
    float backOff = (bRear ? lerp(14.0, 52.0, h3) : lerp(8.0, 28.0, h3)) + sweptBackCm;
    float latOff = sideSign * lerp(4.0, 24.0, h4) + (h3 - 0.5) * 26.0;
    float zOff = lerp(10.0, bRear ? 46.0 : 24.0, h2 * h2);

    // World-space passing kinematics: LOW initial forward carry (0.10..0.18x) so wake arrests rapidly
    // in world space along the exact driven track path instead of staying glued to the bumper!
    float carryFrac = bRear ? lerp(0.10, 0.18, h3) : lerp(0.08, 0.14, h3);
    float spdNorm = saturate((speed - 750.0) / 4700.0);
    float upLaunch = (bRear ? lerp(58.0, 165.0, spdNorm) : lerp(28.0, 78.0, spdNorm)) * (0.72 + 0.56 * h4);
    float outLaunch = sideSign * lerp(18.0, 82.0, h4) * (0.65 + 0.55 * spdNorm);
    float3 initVel = fwd * (speed * carryFrac) + up * upLaunch + right * outLaunch;

    float preAge = subT * dt;
    Particles.Position = wheelPos - fwd * backOff + right * latOff + up * zOff + initVel * preAge;
    Particles.Velocity = initVel;

    // Long lingering world-space wake persistence (1.65..2.85 s -> 35..60 m hanging tunnel at 200 km/h!)
    float baseLife = bRear ? lerp(1.65, 2.85, 0.45 * spdNorm + 0.55 * h4) : lerp(0.65, 1.15, h4);
    Particles.Lifetime = bIsFocus ? (baseLife * 0.85) : baseLife;
    Particles.Age = preAge;

    // Initial mist cloud size (grows organically in Update)
    float startDiam = bRear ? lerp(48.0, 82.0, h3) : lerp(32.0, 52.0, h3);
    Particles.SpriteSize = float2(startDiam, startDiam);

    // Encode baseAlpha and focus-owner sign cleanly in Mass (negative Mass = focus car particle!)
    float baseAlpha = saturate(lerp(0.26, bIsFocus ? 0.56 : 0.78, saturate(carSpeedDrive * 1.15)) * (bRear ? 1.0 : 0.62));
    Particles.Mass = bIsFocus ? -baseAlpha : baseAlpha;
    Particles.Color = float4(0.0, h3, 0.0, baseAlpha);
}
)HLSL");
	}

	static FString BuildRoosterCoreMistUpdateHlsl()
	{
		return TEXT(R"HLSL(
float dt = max(Engine.DeltaTime, 0.0001);
float3 Pos = Particles.Position;
float3 Vel = Particles.Velocity;
float seed = frac(Particles.Color.g);
bool bIsFocus = (Particles.Mass < 0.0);
float baseAlpha = abs(Particles.Mass);

// Fast aerodynamic forward arrest (tau ~ 0.24 s -> exp(-dt*4.2)) anchors wake in world space!
Vel *= exp(-dt * 4.2);
// Gentle buoyancy/settling equilibrium + soft large-scale turbulent eddies
float LifeNorm = saturate(Particles.Age / max(Particles.Lifetime, 0.05));
Vel.z += lerp(-32.0, -18.0, LifeNorm) * dt;
float t = Engine.Time * 1.65 + seed * 19.7;
float3 pf = Pos * 0.0034;
float3 Eddy = float3(
    sin(pf.y + t) * cos(pf.z * 1.2 - t * 0.7),
    cos(pf.z + t * 0.9) * sin(pf.x * 1.1 + t * 0.6),
    sin(pf.x - pf.y + t * 0.8) * 0.32) * (32.0 + 38.0 * LifeNorm);

// Restrained crosswind carry (0.12..0.22x) gently drifts aging mist without shearing it off-track like smoke!
float windCarry = lerp(0.10, 0.22, LifeNorm);
Pos += (Vel + Eddy + User.WindVelocity * windCarry) * dt;

// Live 3D analytical inverse-square ruby taillight / brake / 4 Hz FIA strobe volumetric scatter
float rubyScatter = 0.0;
{
    float3 carRearPos[4] = {
        0.5 * (User.Car0RearL + User.Car0RearR) - User.Car0Fwd * 78.0 + float3(0.0, 0.0, 60.0),
        0.5 * (User.Car1RearL + User.Car1RearR) - User.Car1Fwd * 78.0 + float3(0.0, 0.0, 60.0),
        0.5 * (User.Car2RearL + User.Car2RearR) - User.Car2Fwd * 78.0 + float3(0.0, 0.0, 60.0),
        0.5 * (User.Car3RearL + User.Car3RearR) - User.Car3Fwd * 78.0 + float3(0.0, 0.0, 60.0)
    };
    float3 carRearDir[4] = { -User.Car0Fwd, -User.Car1Fwd, -User.Car2Fwd, -User.Car3Fwd };
    float carRuby[4] = { User.Car0Params.w, User.Car1Params.w, User.Car2Params.w, User.Car3Params.w };
    [unroll]
    for (int k = 0; k < 4; ++k)
    {
        if (carRuby[k] > 0.01)
        {
            float3 d = Pos - carRearPos[k];
            float distSq = dot(d, d);
            if (distSq < 1050.0 * 1050.0)
            {
                float dist = sqrt(max(distSq, 64.0));
                float along = dot(d, carRearDir[k]);
                if (along > -40.0)
                {
                    float cosRear = along / dist;
                    float cone = smoothstep(-0.06, 0.58, cosRear);
                    float core = pow(saturate(cosRear), 2.2);
                    float invSq = 1.0 / (1.0 + distSq * 0.000014);
                    float coreInvSq = 1.0 / (1.0 + distSq * 0.000045);
                    rubyScatter += carRuby[k] * cone * (0.48 * invSq + 1.30 * core * coreInvSq);
                }
            }
        }
    }
}

// Organic wake expansion (diameter cm) strictly clamped to overdraw-safe screen radius ratio
float expandT = 1.0 - pow(1.0 - LifeNorm, 1.45);
float startDiam = bIsFocus ? lerp(44.0, 66.0, seed) : lerp(52.0, 78.0, seed);
float endDiam = bIsFocus ? lerp(155.0, 215.0, frac(seed * 3.7)) : lerp(225.0, 320.0, frac(seed * 3.7));
float diam = lerp(startDiam, endDiam, expandT);

float3 toP = Pos - User.CameraPos;
float distToCam = max(length(toP), 1.0);
float maxDiam = distToCam * 0.34; // <= 0.17 screen radius ratio -> strict 4K overdraw guard
diam = min(diam, maxDiam);

// Close-Chase Lateral Camera-Corridor Immersion Envelope (replaces FocusCamFade cliff!)
// Rear-tire rooster-tails flanking left/right of camera stay 100% continuous; only center lens axis softens smoothly.
float camEnv = 1.0;
if (bIsFocus)
{
    float fwdDist = dot(toP, User.CameraFwd);
    float latDist = length(toP - User.CameraFwd * fwdDist);
    float corridor = lerp(0.20, 1.0, smoothstep(26.0, 82.0, latDist));
    camEnv = smoothstep(50.0, 125.0, distToCam) * lerp(corridor, 1.0, smoothstep(125.0, 280.0, distToCam));
}
else
{
    camEnv = smoothstep(75.0, 175.0, distToCam);
}

float fadeIn = smoothstep(0.0, 0.06, LifeNorm);
float fadeOut = (LifeNorm <= 0.38) ? 1.0 : pow(saturate((1.0 - LifeNorm) / 0.62), 1.35);
float alpha = saturate(baseAlpha * fadeIn * fadeOut * camEnv);

Particles.Position = Pos;
Particles.Velocity = Vel;
Particles.SpriteSize = float2(diam * 1.14, diam * 0.80);
Particles.Color = float4(min(rubyScatter * 1.25, 2.6), seed, LifeNorm, alpha);
)HLSL");
	}

	static FString BuildDiffuserVortexSpawnHlsl()
	{
		return TEXT(R"HLSL(
// DiffuserVortexPlume Spawn: Swept-segment GPU lingering rear-diffuser aerodynamic wake tunnel (30..60 m!)
float dt = clamp(Engine.DeltaTime, 0.004, 0.05);
float Seed = float(ExecIndex()) + frac(Engine.Time * 1.63) * 45000.0;
float h0 = frac(sin(Seed * 12.9898 + 2.13) * 43758.5453);
float h1 = frac(sin(Seed * 78.2330 + 4.61) * 24634.6345);
float h2 = frac(sin(Seed * 39.4250 + 6.79) * 19384.2917);
float h3 = frac(sin(Seed * 93.7110 + 8.17) * 61239.8123);
float h4 = frac(sin(Seed * 51.1370 + 1.93) * 37123.5193);
float h5 = frac(sin(Seed * 27.6190 + 7.29) * 51823.7131);

float4 p0 = User.Car0Params;
float4 p1 = User.Car1Params;
float4 p2 = User.Car2Params;
float4 p3 = User.Car3Params;
// Diffuser aero wake kicks in strongly above 50 km/h and scales steeply toward 220 km/h
float s0 = pow(saturate((p0.x - 1100.0) / 4500.0), 1.65) * saturate(p0.y) * (1.0 + 0.65 * saturate(p0.z));
float s1 = pow(saturate((p1.x - 1100.0) / 4500.0), 1.65) * saturate(p1.y) * (1.0 + 0.65 * saturate(p1.z));
float s2 = pow(saturate((p2.x - 1100.0) / 4500.0), 1.65) * saturate(p2.y) * (1.0 + 0.65 * saturate(p2.z));
float s3 = pow(saturate((p3.x - 1100.0) / 4500.0), 1.65) * saturate(p3.y) * (1.0 + 0.65 * saturate(p3.z));
float w0 = s0 * 1.05; // focus rear diffuser blends cleanly behind twin rooster-tails
float w1 = s1 * 2.10; // lead rival leaves unmistakable GT7 35..60 m mist tunnel!
float w2 = s2 * 1.40;
float w3 = s3 * 0.95;
float wSum = w0 + w1 + w2 + w3;

if (wSum <= 0.01)
{
    Particles.Position = User.CameraPos - float3(0.0, 0.0, 50000.0);
    Particles.Velocity = float3(0.0, 0.0, 0.0);
    Particles.Lifetime = 0.02;
    Particles.Age = 0.02;
    Particles.SpriteSize = float2(0.0, 0.0);
    Particles.Color = float4(0.0, 0.0, 0.0, 0.0);
    Particles.Mass = 0.0;
}
else
{
    float pick = h0 * wSum;
    float3 rL = User.Car0RearL; float3 rR = User.Car0RearR;
    float3 fwd = User.Car0Fwd; float3 right = User.Car0Right;
    float4 cp = p0;
    float carSpeedDrive = s0;
    bool bIsFocus = (User.Car0IsFocus > 0.5);
    if (pick > w0 && pick <= (w0 + w1))
    {
        rL = User.Car1RearL; rR = User.Car1RearR; fwd = User.Car1Fwd; right = User.Car1Right;
        cp = p1; carSpeedDrive = s1; bIsFocus = false;
    }
    else if (pick > (w0 + w1) && pick <= (w0 + w1 + w2))
    {
        rL = User.Car2RearL; rR = User.Car2RearR; fwd = User.Car2Fwd; right = User.Car2Right;
        cp = p2; carSpeedDrive = s2; bIsFocus = false;
    }
    else if (pick > (w0 + w1 + w2))
    {
        rL = User.Car3RearL; rR = User.Car3RearR; fwd = User.Car3Fwd; right = User.Car3Right;
        cp = p3; carSpeedDrive = s3; bIsFocus = false;
    }

    float3 rearCenter = 0.5 * (rL + rR);
    float3 up = float3(0.0, 0.0, 1.0);
    float speed = cp.x;
    float spdNorm = saturate((speed - 1100.0) / 4500.0);
    float sideSign = (h1 >= 0.5) ? 1.0 : -1.0;

    // Swept-segment birth + sub-frame pre-aging along exact rear trajectory
    float subT = h5;
    float sweptBackCm = speed * dt * subT;
    float backOff = lerp(62.0, 118.0, h2) + sweptBackCm;
    float latOff = sideSign * lerp(18.0, 62.0, h3) + (h4 - 0.5) * 28.0;
    float zOff = lerp(22.0, 68.0, h2);

    // Rapidly arresting diffuser upwash -> hangs over driven track path for 2.0..3.3 s!
    float carryFrac = lerp(0.12, 0.22, h3);
    float upLaunch = lerp(55.0, 145.0, spdNorm) * (0.70 + 0.55 * h4);
    float outLaunch = sideSign * lerp(12.0, 48.0, h3);
    float3 initVel = fwd * (speed * carryFrac) + up * upLaunch + right * outLaunch;

    float preAge = subT * dt;
    Particles.Position = rearCenter - fwd * backOff + right * latOff + up * zOff + initVel * preAge;
    Particles.Velocity = initVel;

    float baseLife = lerp(2.10, 3.50, 0.45 * spdNorm + 0.55 * h4);
    Particles.Lifetime = bIsFocus ? (baseLife * 0.72) : baseLife;
    Particles.Age = preAge;

    float startDiam = lerp(68.0, 102.0, h3);
    Particles.SpriteSize = float2(startDiam, startDiam);

    float baseAlpha = saturate(lerp(0.24, bIsFocus ? 0.42 : 0.76, saturate(carSpeedDrive * 1.20)));
    Particles.Mass = bIsFocus ? -baseAlpha : baseAlpha;
    Particles.Color = float4(0.0, h3, 0.0, baseAlpha);
}
)HLSL");
	}

	static FString BuildDiffuserVortexUpdateHlsl()
	{
		return TEXT(R"HLSL(
float dt = max(Engine.DeltaTime, 0.0001);
float3 Pos = Particles.Position;
float3 Vel = Particles.Velocity;
float seed = frac(Particles.Color.g);
bool bIsFocus = (Particles.Mass < 0.0);
float baseAlpha = abs(Particles.Mass);

// Aerodynamic arrest into world space (tau ~ 0.27 s) + gentle trailing vortex roll-up
Vel *= exp(-dt * 3.7);
float LifeNorm = saturate(Particles.Age / max(Particles.Lifetime, 0.05));
// Gentle diffuser wake rise early (0..0.35), then soft gravitational settling back toward wet tarmac
float vertBuoy = lerp(16.0, -24.0, smoothstep(0.15, 0.70, LifeNorm));
Vel.z += vertBuoy * dt;

float t = Engine.Time * 1.35 + seed * 23.1;
float3 pf = Pos * 0.0028;
float3 VortexEddy = float3(
    sin(pf.y + t) * cos(pf.z * 1.1 - t * 0.6),
    cos(pf.z + t * 0.8) * sin(pf.x * 1.1 + t * 0.5),
    sin(pf.x - pf.y + t * 0.7) * 0.38) * (36.0 + 48.0 * LifeNorm);

// Restrained crosswind advection (0.14..0.24x) preserves track-hugging curved wake tunnel through corners!
float windCarry = lerp(0.12, 0.24, LifeNorm);
Pos += (Vel + VortexEddy + User.WindVelocity * windCarry) * dt;

// Live 3D analytical ruby taillight / brake / 4 Hz FIA strobe volumetric scatter
float rubyScatter = 0.0;
{
    float3 carRearPos[4] = {
        0.5 * (User.Car0RearL + User.Car0RearR) - User.Car0Fwd * 78.0 + float3(0.0, 0.0, 60.0),
        0.5 * (User.Car1RearL + User.Car1RearR) - User.Car1Fwd * 78.0 + float3(0.0, 0.0, 60.0),
        0.5 * (User.Car2RearL + User.Car2RearR) - User.Car2Fwd * 78.0 + float3(0.0, 0.0, 60.0),
        0.5 * (User.Car3RearL + User.Car3RearR) - User.Car3Fwd * 78.0 + float3(0.0, 0.0, 60.0)
    };
    float3 carRearDir[4] = { -User.Car0Fwd, -User.Car1Fwd, -User.Car2Fwd, -User.Car3Fwd };
    float carRuby[4] = { User.Car0Params.w, User.Car1Params.w, User.Car2Params.w, User.Car3Params.w };
    [unroll]
    for (int k = 0; k < 4; ++k)
    {
        if (carRuby[k] > 0.01)
        {
            float3 d = Pos - carRearPos[k];
            float distSq = dot(d, d);
            if (distSq < 1150.0 * 1150.0)
            {
                float dist = sqrt(max(distSq, 64.0));
                float along = dot(d, carRearDir[k]);
                if (along > -40.0)
                {
                    float cosRear = along / dist;
                    float cone = smoothstep(-0.08, 0.54, cosRear);
                    float core = pow(saturate(cosRear), 2.0);
                    float invSq = 1.0 / (1.0 + distSq * 0.000013);
                    float coreInvSq = 1.0 / (1.0 + distSq * 0.000042);
                    rubyScatter += carRuby[k] * cone * (0.52 * invSq + 1.38 * core * coreInvSq);
                }
            }
        }
    }
}

float expandT = 1.0 - pow(1.0 - LifeNorm, 1.35);
float startDiam = bIsFocus ? lerp(56.0, 86.0, seed) : lerp(74.0, 110.0, seed);
float endDiam = bIsFocus ? lerp(165.0, 225.0, frac(seed * 5.3)) : lerp(280.0, 410.0, frac(seed * 5.3));
float diam = lerp(startDiam, endDiam, expandT);

float3 toP = Pos - User.CameraPos;
float distToCam = max(length(toP), 1.0);
float maxDiam = distToCam * 0.34; // <= 0.17 screen radius ratio -> strict 4K overdraw guard
diam = min(diam, maxDiam);

float camEnv = 1.0;
if (bIsFocus)
{
    float fwdDist = dot(toP, User.CameraFwd);
    float latDist = length(toP - User.CameraFwd * fwdDist);
    float corridor = lerp(0.16, 1.0, smoothstep(32.0, 102.0, latDist));
    camEnv = smoothstep(65.0, 145.0, distToCam) * lerp(corridor, 1.0, smoothstep(145.0, 310.0, distToCam));
}
else
{
    camEnv = smoothstep(90.0, 195.0, distToCam);
}

float fadeIn = smoothstep(0.0, 0.08, LifeNorm);
float fadeOut = (LifeNorm <= 0.36) ? 1.0 : pow(saturate((1.0 - LifeNorm) / 0.64), 1.30);
float alpha = saturate(baseAlpha * fadeIn * fadeOut * camEnv);

Particles.Position = Pos;
Particles.Velocity = Vel;
Particles.SpriteSize = float2(diam * 1.24, diam * 0.74);
Particles.Color = float4(min(rubyScatter * 1.30, 2.6), seed, LifeNorm, alpha);
)HLSL");
	}

	static FString BuildSprayDropletsSpawnHlsl()
	{
		return TEXT(R"HLSL(
// FineAtomizedSpray Spawn: Delicate 0.32..0.88 cm asymmetric micro-droplets with swept-segment pre-aging
// Eliminates bloated 4..28 cm white lawn-sprinkler spikes & focus-car bottom-corner neon-red comb-streaks!
float dt = clamp(Engine.DeltaTime, 0.004, 0.05);
float Seed = float(ExecIndex()) + frac(Engine.Time * 1.73) * 30000.0;
float h0 = frac(sin(Seed * 12.9898 + 1.17) * 43758.5453);
float h1 = frac(sin(Seed * 78.2330 + 3.41) * 24634.6345);
float h2 = frac(sin(Seed * 39.4250 + 5.83) * 19384.2917);
float h3 = frac(sin(Seed * 93.7110 + 7.29) * 61239.8123);
float h4 = frac(sin(Seed * 51.1370 + 9.61) * 37123.5193);
float h5 = frac(sin(Seed * 27.6190 + 2.47) * 51823.7131);

float4 p0 = User.Car0Params;
float4 p1 = User.Car1Params;
float4 p2 = User.Car2Params;
float4 p3 = User.Car3Params;
float w0 = pow(saturate((p0.x - 800.0) / 4200.0), 1.4) * p0.y * 1.05;
float w1 = pow(saturate((p1.x - 800.0) / 4200.0), 1.4) * p1.y * 1.45;
float w2 = pow(saturate((p2.x - 800.0) / 4200.0), 1.4) * p2.y * 1.10;
float w3 = pow(saturate((p3.x - 800.0) / 4200.0), 1.4) * p3.y * 0.85;
float wSum = w0 + w1 + w2 + w3;

if (wSum <= 0.01)
{
    Particles.Position = User.CameraPos - float3(0.0, 0.0, 50000.0);
    Particles.Velocity = float3(0.0, 0.0, 0.0);
    Particles.Lifetime = 0.02;
    Particles.Age = 0.02;
    Particles.SpriteSize = float2(0.0, 0.0);
    Particles.Color = float4(0.0, 0.0, 0.0, 0.0);
    Particles.Mass = 0.0;
}
else
{
    float pick = h0 * wSum;
    float3 rL = User.Car0RearL; float3 rR = User.Car0RearR;
    float3 fL = User.Car0FrontL; float3 fR = User.Car0FrontR;
    float3 fwd = User.Car0Fwd; float3 right = User.Car0Right;
    float4 cp = p0;
    bool bIsFocus = (User.Car0IsFocus > 0.5);
    if (pick > w0 && pick <= (w0 + w1))
    {
        rL = User.Car1RearL; rR = User.Car1RearR; fL = User.Car1FrontL; fR = User.Car1FrontR;
        fwd = User.Car1Fwd; right = User.Car1Right; cp = p1; bIsFocus = false;
    }
    else if (pick > (w0 + w1) && pick <= (w0 + w1 + w2))
    {
        rL = User.Car2RearL; rR = User.Car2RearR; fL = User.Car2FrontL; fR = User.Car2FrontR;
        fwd = User.Car2Fwd; right = User.Car2Right; cp = p2; bIsFocus = false;
    }
    else if (pick > (w0 + w1 + w2))
    {
        rL = User.Car3RearL; rR = User.Car3RearR; fL = User.Car3FrontL; fR = User.Car3FrontR;
        fwd = User.Car3Fwd; right = User.Car3Right; cp = p3; bIsFocus = false;
    }

    bool bRear = (h1 < 0.72);
    bool bRightSide = (h2 >= 0.5);
    float sideSign = bRightSide ? 1.0 : -1.0;
    float3 wheelPos = bRear ? (bRightSide ? rR : rL) : (bRightSide ? fR : fL);
    float3 up = float3(0.0, 0.0, 1.0);
    float speed = cp.x;
    float wet = saturate(cp.y);
    float puddle = saturate(cp.z);

    // Swept-segment sub-frame spawn + pre-aging
    float subT = h5;
    float backOff = (bRear ? lerp(18.0, 68.0, h3) : lerp(10.0, 36.0, h3)) + speed * dt * subT;
    // Asymmetric randomized spread breaks rigid symmetrical V-sprinkler bristle fans!
    float latJitter = (h4 - 0.5) * 44.0 + sideSign * lerp(-4.0, 22.0, h3);
    float zJitter = lerp(3.0, bRear ? 36.0 : 18.0, h2 * h2);

    float carryFrac = bRear ? lerp(0.08, 0.22, h3) : lerp(0.06, 0.16, h3);
    float upLaunch = (bRear ? lerp(42.0, 175.0, h4 * h4) : lerp(22.0, 88.0, h4)) * (0.72 + 0.52 * puddle);
    float outLaunch = sideSign * lerp(-18.0, 125.0, h1) * (0.65 + 0.55 * puddle);
    float3 initVel = fwd * (speed * carryFrac) + up * upLaunch + right * outLaunch;

    float preAge = subT * dt;
    Particles.Position = wheelPos - fwd * backOff + right * latJitter + up * zJitter + initVel * preAge;
    Particles.Velocity = initVel;
    Particles.Lifetime = bRear ? lerp(0.18, 0.44, h4) : lerp(0.14, 0.30, h4);
    Particles.Age = preAge;

    // Delicate micro-droplet flecks (0.32..0.88 cm wide x 2.0..9.5 cm long, zero white sparkler spikes!)
    float dropSize = lerp(0.32, 0.88, h3 * h3);
    float dropLen = clamp(dropSize * lerp(3.0, 7.5, saturate(speed / 4800.0)), 2.0, 9.5);
    Particles.SpriteSize = float2(dropSize, dropLen);

    float baseAlpha = saturate(lerp(0.16, 0.42, wet * (0.75 + 0.45 * puddle)) * (bRear ? 1.0 : 0.72));
    Particles.Mass = bIsFocus ? -baseAlpha : baseAlpha;
    Particles.Color = float4(0.0, 0.65 + 0.35 * h4, puddle, baseAlpha);
}
)HLSL");
	}

	static FString BuildSprayDropletsUpdateHlsl()
	{
		return TEXT(R"HLSL(
float dt = max(Engine.DeltaTime, 0.0001);
float3 Pos = Particles.Position;
float3 Vel = Particles.Velocity;
bool bIsFocus = (Particles.Mass < 0.0);
float baseAlpha = abs(Particles.Mass);

// Fast air drag + physical gravity settling (-9.8 m/s^2) + subtle turbulence
float t = Engine.Time * 2.8;
float3 pf = Pos * 0.0065;
float3 Curl = float3(
    sin(pf.y + t) * cos(pf.z * 1.2 - t * 0.7),
    cos(pf.z + t * 0.9) * sin(pf.x * 1.1 + t * 0.6),
    sin(pf.x - pf.y + t * 0.8) * 0.35) * 95.0;

Vel *= exp(-dt * 3.4);
Vel.z -= 980.0 * dt;
Vel += (Curl + User.WindVelocity * 0.16) * dt;
Pos += Vel * dt;

// Strictly zero ruby comb-streak blast on focus-car near-camera droplets!
// Only rival rear droplets beyond 3.2 m from camera catch restrained ruby glint.
float3 toCam = Pos - User.CameraPos;
float DistToCam = max(length(toCam), 1.0);
float rubyScatter = 0.0;
if (!bIsFocus && DistToCam > 320.0)
{
    float3 carRearPos[4] = {
        0.5 * (User.Car0RearL + User.Car0RearR) - User.Car0Fwd * 78.0 + float3(0.0, 0.0, 62.0),
        0.5 * (User.Car1RearL + User.Car1RearR) - User.Car1Fwd * 78.0 + float3(0.0, 0.0, 62.0),
        0.5 * (User.Car2RearL + User.Car2RearR) - User.Car2Fwd * 78.0 + float3(0.0, 0.0, 62.0),
        0.5 * (User.Car3RearL + User.Car3RearR) - User.Car3Fwd * 78.0 + float3(0.0, 0.0, 62.0)
    };
    float3 carRearDir[4] = { -User.Car0Fwd, -User.Car1Fwd, -User.Car2Fwd, -User.Car3Fwd };
    float carRuby[4] = { User.Car0Params.w, User.Car1Params.w, User.Car2Params.w, User.Car3Params.w };
    [unroll]
    for (int k = 0; k < 4; ++k)
    {
        if (carRuby[k] > 0.01)
        {
            float3 d = Pos - carRearPos[k];
            float distSq = dot(d, d);
            if (distSq < 700.0 * 700.0)
            {
                float dist = sqrt(max(distSq, 100.0));
                float along = dot(d, carRearDir[k]);
                if (along > -35.0)
                {
                    float cone = smoothstep(0.18, 0.85, along / dist);
                    float falloff = 1.0 / (1.0 + distSq * 0.000024);
                    rubyScatter += carRuby[k] * cone * falloff;
                }
            }
        }
    }
}

float LifeNorm = saturate(Particles.Age / max(Particles.Lifetime, 0.05));
float Env = smoothstep(0.0, 0.08, LifeNorm) * pow(1.0 - LifeNorm, 1.35);
float CamSafeFade = smoothstep(125.0, 240.0, DistToCam);
float MinWidth = DistToCam * 0.00055 * clamp(User.CameraFovScale, 0.30, 1.0);
Particles.SpriteSize = float2(max(Particles.SpriteSize.x, MinWidth), Particles.SpriteSize.y);
Particles.Position = Pos;
Particles.Velocity = Vel;
Particles.Color = float4(min(rubyScatter * 1.15, 2.2), Particles.Color.g, Particles.Color.b, saturate(baseAlpha * Env * CamSafeFade));
)HLSL");
	}

	static bool BuildAndSaveTourSprayNiagaraSystem(FAutomationTestBase* Test)
	{
		UNiagaraEmitter* MinimalEmitter = LoadObject<UNiagaraEmitter>(nullptr, MinimalEmitterPath);
		UNiagaraScript* SpawnRateScript = LoadObject<UNiagaraScript>(nullptr, SpawnRateModulePath);
		UMaterialInterface* SprayDropMat = LoadObject<UMaterialInterface>(nullptr, SprayDropletMaterialPath);
		UMaterialInterface* SprayMistMat = LoadObject<UMaterialInterface>(nullptr, SprayWakeMistMaterialPath);

		if (!MinimalEmitter || !SpawnRateScript || !SprayDropMat || !SprayMistMat)
		{
			if (Test)
			{
				Test->AddError(FString::Printf(
					TEXT("Missing prerequisites for NS_TourSprayDropletsGPU (Minimal=%d SpawnRate=%d DropMat=%d MistMat=%d). Run CreateRainV21Assets.py first."),
					MinimalEmitter != nullptr, SpawnRateScript != nullptr, SprayDropMat != nullptr, SprayMistMat != nullptr));
			}
			return false;
		}

		UNiagaraScript* RoosterSpawnMod  = CreateCustomHlslModuleScript(TEXT("NMS_TourSprayRoosterSpawn"),  BuildRoosterCoreMistSpawnHlsl(),  false, Test);
		UNiagaraScript* RoosterUpdateMod = CreateCustomHlslModuleScript(TEXT("NMS_TourSprayRoosterUpdate"), BuildRoosterCoreMistUpdateHlsl(), false, Test);
		UNiagaraScript* VortexSpawnMod   = CreateCustomHlslModuleScript(TEXT("NMS_TourSprayVortexSpawn"),   BuildDiffuserVortexSpawnHlsl(),   false, Test);
		UNiagaraScript* VortexUpdateMod  = CreateCustomHlslModuleScript(TEXT("NMS_TourSprayVortexUpdate"),  BuildDiffuserVortexUpdateHlsl(),  false, Test);
		UNiagaraScript* DropSpawnMod     = CreateCustomHlslModuleScript(TEXT("NMS_TourSprayDropSpawn"),     BuildSprayDropletsSpawnHlsl(),    false, Test);
		UNiagaraScript* DropUpdateMod    = CreateCustomHlslModuleScript(TEXT("NMS_TourSprayDropUpdate"),    BuildSprayDropletsUpdateHlsl(),   false, Test);
		if (!RoosterSpawnMod || !RoosterUpdateMod || !VortexSpawnMod || !VortexUpdateMod || !DropSpawnMod || !DropUpdateMod)
		{
			return false;
		}

		const FString SystemPkgPath = FString::Printf(TEXT("%s/%s"), VfxPackageRoot, SpraySystemAssetName);
		UPackage* OldPkg = FindPackage(nullptr, *SystemPkgPath);
		if (!OldPkg)
		{
			OldPkg = LoadPackage(nullptr, *SystemPkgPath, LOAD_Quiet | LOAD_NoWarn);
		}
		if (OldPkg)
		{
			OldPkg->FullyLoad();
			if (UObject* OldObj = FindObject<UObject>(OldPkg, SpraySystemAssetName))
			{
				OldObj->ClearFlags(RF_Public | RF_Standalone);
				OldObj->Rename(nullptr, GetTransientPackage(), REN_DontCreateRedirectors | REN_NonTransactional);
			}
		}

		FNiagaraExternalEditContext CreateCtx;
		UNiagaraSystem* System = UNiagaraExternalEditUtilities::CreateNiagaraSystem(
			SpraySystemAssetName, VfxPackageRoot, nullptr, CreateCtx);
		if (!System || CreateCtx.HasErrors())
		{
			return false;
		}

		System->SetWarmupTime(0.0f);
		System->bFixedBounds = true;
		System->SetFixedBounds(FBox(FVector(-24000.0), FVector(24000.0)));

		FNiagaraExternalEditContext Ctx(System);
		TArray<FNiagaraExt_UserVariable> UserVars = {
			MakeUserVec3(TEXT("User.CameraPos"),         FVector3f::ZeroVector),
			MakeUserVec3(TEXT("User.CameraFwd"),         FVector3f(1.0f, 0.0f, 0.0f)),
			MakeUserFloat(TEXT("User.CameraFovScale"),   1.0f),
			MakeUserFloat(TEXT("User.Car0IsFocus"),      1.0f),
			MakeUserVec3(TEXT("User.WindVelocity"),      FVector3f::ZeroVector),
			MakeUserColor(TEXT("User.SunAndSkyTint"),    FLinearColor(0.45f, 0.52f, 0.62f, 1.0f)),
			MakeUserFloat(TEXT("User.SpawnRateRooster"), 2500.0f),
			MakeUserFloat(TEXT("User.SpawnRateVortex"),  1850.0f),
			MakeUserFloat(TEXT("User.SpawnRateDroplets"),9500.0f),
		};
		for (int32 K = 0; K < 4; ++K)
		{
			UserVars.Add(MakeUserVec3(FName(*FString::Printf(TEXT("User.Car%dRearL"),  K)), FVector3f(0.f, 0.f, -50000.f)));
			UserVars.Add(MakeUserVec3(FName(*FString::Printf(TEXT("User.Car%dRearR"),  K)), FVector3f(0.f, 0.f, -50000.f)));
			UserVars.Add(MakeUserVec3(FName(*FString::Printf(TEXT("User.Car%dFrontL"), K)), FVector3f(0.f, 0.f, -50000.f)));
			UserVars.Add(MakeUserVec3(FName(*FString::Printf(TEXT("User.Car%dFrontR"), K)), FVector3f(0.f, 0.f, -50000.f)));
			UserVars.Add(MakeUserVec3(FName(*FString::Printf(TEXT("User.Car%dFwd"),    K)), FVector3f(1.f, 0.f, 0.f)));
			UserVars.Add(MakeUserVec3(FName(*FString::Printf(TEXT("User.Car%dRight"),  K)), FVector3f(0.f, 1.f, 0.f)));
			UserVars.Add(MakeUserColor(FName(*FString::Printf(TEXT("User.Car%dParams"),K)), FLinearColor(0.f, 0.f, 0.f, 0.f)));
		}
		for (const FNiagaraExt_UserVariable& Var : UserVars)
		{
			UNiagaraExternalEditUtilities::AddUserVariable(System, Var, Ctx);
		}

		bool bOk = true;
		// 3-Emitter Pure GPU Volumetric Wake Tunnel + Fine Atomized Micro-Spray (~10,500 GPU particles, 0 RT Pool):
		bOk &= ConfigureGpuEmitter(System, TEXT("RoosterCoreMist"), MinimalEmitter, SpawnRateScript,
			RoosterSpawnMod, RoosterUpdateMod, TEXT("User.SpawnRateRooster"), SprayMistMat,
			ENiagaraSpriteAlignment::Unaligned, 5200, Ctx, Test);
		bOk &= ConfigureGpuEmitter(System, TEXT("DiffuserVortexPlume"), MinimalEmitter, SpawnRateScript,
			VortexSpawnMod, VortexUpdateMod, TEXT("User.SpawnRateVortex"), SprayMistMat,
			ENiagaraSpriteAlignment::Unaligned, 4600, Ctx, Test);
		bOk &= ConfigureGpuEmitter(System, TEXT("FineAtomizedSpray"), MinimalEmitter, SpawnRateScript,
			DropSpawnMod, DropUpdateMod, TEXT("User.SpawnRateDroplets"), SprayDropMat,
			ENiagaraSpriteAlignment::VelocityAligned, 4200, Ctx, Test);

		if (!bOk || Ctx.HasErrors())
		{
			for (const FText& Err : Ctx.Errors)
			{
				if (Test) Test->AddError(FString::Printf(TEXT("Spray Niagara builder error: %s"), *Err.ToString()));
			}
			return false;
		}

		System->RequestCompile(false);
		System->WaitForCompilationComplete(true, true);

		FNiagaraExt_SystemCompileState CompileState;
		UNiagaraExternalEditUtilities::GetSystemCompileState(System, CompileState, Ctx);
		if (CompileState.bHasErrors)
		{
			for (const FNiagaraExt_ScriptCompileInfo& Info : CompileState.Scripts)
			{
				for (const FNiagaraExt_CompileEvent& Ev : Info.CompileEvents)
				{
					if (Ev.Severity == ENiagaraExt_CompileEventSeverity::Error && Test)
					{
						Test->AddError(FString::Printf(
							TEXT("Spray Niagara compile ERROR [%s/%s]: %s"),
							*Info.EmitterName.ToString(), *Info.ScriptName.ToString(), *Ev.Message));
					}
				}
			}
			return false;
		}

		if (!SaveAssetPackage(System->GetOutermost(), System, SpraySystemAssetName))
		{
			if (Test) Test->AddError(TEXT("Failed to save NS_TourSprayDropletsGPU.uasset"));
			return false;
		}

		if (Test)
		{
			Test->AddInfo(FString::Printf(
				TEXT("Built & compiled NS_TourSprayDropletsGPU cleanly: %d GPU emitters, 0 errors, warnings=%d"),
				System->GetNumEmitters(), CompileState.bHasWarnings ? 1 : 0));
		}
		return true;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourRainV21BuildNiagaraTest, "UnrealTour.Visuals.RainV21.BuildNiagaraAssets",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourRainV21BuildNiagaraTest::RunTest(const FString&)
{
	// Strictly no-op unless explicitly requested via -TourBuildRainNiagara so CheckFast/Check never mutates assets.
	if (!FParse::Param(FCommandLine::Get(), TEXT("TourBuildRainNiagara")))
	{
		return true;
	}
	bool bOk = TourRainNiagaraBuilder::BuildAndSaveTourRainNiagaraSystem(this);
	bOk &= TourRainNiagaraBuilder::BuildAndSaveTourSprayNiagaraSystem(this);
	return bOk;
}

#endif
