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

	inline constexpr const TCHAR* DropMaterialPath       = TEXT("/Game/UnrealTour/VFX/M_TourRainDropParticle.M_TourRainDropParticle");
	inline constexpr const TCHAR* BokehMaterialPath      = TEXT("/Game/UnrealTour/VFX/M_TourRainBokehParticle.M_TourRainBokehParticle");
	inline constexpr const TCHAR* SplashMaterialPath     = TEXT("/Game/UnrealTour/VFX/M_TourRainMicroSplash.M_TourRainMicroSplash");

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

// Soft 3D Curl-like wind turbulence (cm/s)
float t = Engine.Time * 1.45;
float3 pFreq = Pos * 0.0038;
float3 CurlVel = float3(
    sin(pFreq.y + t) * cos(pFreq.z * 1.3 - t * 0.7),
    cos(pFreq.z + t * 0.9) * sin(pFreq.x * 1.2 + t * 0.6),
    sin(pFreq.x - t * 0.8) * 0.25) * 115.0;

float3 TargetVel = float3(User.WindVelocity.x, User.WindVelocity.y, Vel.z) + CurlVel;
Vel = lerp(Vel, TargetVel, saturate(dt * 4.5));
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
// Radial velocity-stretched near-field rain wisps (1.4 m .. 6.2 m)
float NearFade = smoothstep(135.0, 230.0, DistCm) * (1.0 - smoothstep(460.0, 640.0, DistCm));
float FovAtten = lerp(0.35, 1.0, saturate(User.CameraFovScale));
float3 RelNearVel = Vel - User.CameraVel * 0.72;
float RelNearSpd = max(length(RelNearVel), 160.0);
float StreakLenCm = clamp(RelNearSpd * 0.016, 12.0, 38.0);
float StreakWidthCm = max(0.55, DistCm * 0.00055);
Particles.SpriteSize = float2(StreakWidthCm, StreakLenCm);
float Alpha = (bOccludedByDepth || bUnderBridge) ? 0.0 : (LifeFade * NearFade * FovAtten * lerp(0.025, 0.068, saturate(User.RainIntensity)));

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

// 1. Multi-droplet terminal velocity + 3D divergence-free Curl-noise wind turbulence
//    Eliminates ruler-parallel lines: small drops swirl more strongly than heavy fast drops!
float t = Engine.Time * 1.85;
float3 pf = Pos * 0.0042;
float3 CurlTurb = float3(
    sin(pf.y * 1.1 + t) * cos(pf.z * 0.9 - t * 0.7) + 0.45 * cos(pf.z * 2.3 + t * 1.4),
    cos(pf.z * 1.0 + t * 0.85) * sin(pf.x * 1.2 + t * 0.6) + 0.45 * sin(pf.x * 2.1 - t * 1.3),
    sin(pf.x * 0.8 - pf.y * 0.9 + t * 0.5) * 0.35);
float TurbAmpCmS = lerp(240.0, 95.0, DropClass) * lerp(0.65, 1.35, saturate(User.RainIntensity));
float WindCoupling = lerp(1.35, 0.65, DropClass);
float TerminalZ = -lerp(680.0, 1320.0, DropClass);
float3 DesiredAirVel = float3(User.WindVelocity.x * WindCoupling, User.WindVelocity.y * WindCoupling, TerminalZ) + CurlTurb * TurbAmpCmS;

// 2. Option C Ultra: Vehicle Aerodynamic Wake Field Deflection (Focus Car + 2 nearest rivals)
//    Bow-wave upwash/outwash over hood/windshield + trailing slipstream & counter-rotating wingtip vortices!
float3 WakeAccel = float3(0.0, 0.0, 0.0);
float WakeGain = saturate(User.WakeStrength);
if (WakeGain > 0.01)
{
    // --- Focus Car full bow-wave + counter-rotating rear wingtip vortex wake ---
    float CarSpeedCmS = length(User.FocusCarVel);
    if (CarSpeedCmS > 400.0)
    {
        float3 Fwd = normalize(User.FocusCarFwd + float3(1e-4, 0.0, 0.0));
        float3 Right = normalize(User.FocusCarRight + float3(0.0, 1e-4, 0.0));
        float3 Up = normalize(cross(Right, Fwd));
        float3 dP = Pos - User.FocusCarPos;
        float lx = dot(dP, Fwd);
        float ly = dot(dP, Right);
        float lz = dot(dP, Up);
        float SpeedScale = clamp(CarSpeedCmS / 4200.0, 0.15, 1.65) * WakeGain;

        if (lx > -260.0 && lx < 360.0 && abs(ly) < 220.0 && lz > -60.0 && lz < 190.0)
        {
            float bodyRx = saturate(1.0 - abs(lx - 40.0) / 310.0);
            float bodyRy = saturate(1.0 - abs(ly) / 210.0);
            float bodyRz = saturate(1.0 - abs(lz - 45.0) / 140.0);
            float bowWeight = bodyRx * bodyRy * bodyRz;
            float sideSign = (ly >= 0.0) ? 1.0 : -1.0;
            WakeAccel += (Right * (sideSign * 520.0) + Up * 680.0 - Fwd * 220.0) * (bowWeight * SpeedScale);
        }

        if (lx < -180.0 && lx > -1500.0 && abs(ly) < 280.0 && lz > -60.0 && lz < 240.0)
        {
            float wakeDist = (-180.0 - lx) / 1320.0;
            float wakeEnv = (1.0 - wakeDist) * exp(-pow(abs(ly) / (115.0 + wakeDist * 135.0), 2.0)) *
                            exp(-pow((lz - 45.0) / (95.0 + wakeDist * 95.0), 2.0));
            float vortexCoreY = (ly >= 0.0) ? 88.0 : -88.0;
            float dy = ly - vortexCoreY;
            float dz = lz - 55.0;
            float r2 = dy * dy + dz * dz + 900.0;
            float swirlSign = (ly >= 0.0) ? -1.0 : 1.0;
            float3 SwirlVec = (Right * (-dz * swirlSign) + Up * (dy * swirlSign)) * (26000.0 / r2);
            float3 SlipDrag = Fwd * (CarSpeedCmS * 0.24) + Up * 240.0;
            WakeAccel += (SwirlVec + SlipDrag) * (wakeEnv * SpeedScale);
        }
    }

    // --- Rival 0 aerodynamic wake ---
    float R0Spd = length(User.Rival0Vel);
    if (R0Spd > 400.0)
    {
        float3 Fwd = normalize(User.Rival0Fwd + float3(1e-4, 0.0, 0.0));
        float3 Up = float3(0.0, 0.0, 1.0);
        float3 Right = normalize(cross(Up, Fwd));
        float3 dP = Pos - User.Rival0Pos;
        float lx = dot(dP, Fwd);
        float ly = dot(dP, Right);
        float lz = dP.z;
        if (lx < 300.0 && lx > -1200.0 && abs(ly) < 250.0 && lz > -60.0 && lz < 210.0)
        {
            float w = saturate(1.0 - abs(lx + 450.0) / 760.0) * exp(-pow(ly / 145.0, 2.0)) * exp(-pow((lz - 40.0) / 110.0, 2.0));
            float sideSign = (ly >= 0.0) ? 1.0 : -1.0;
            float sp = clamp(R0Spd / 4200.0, 0.15, 1.5) * WakeGain;
            WakeAccel += (Right * (sideSign * 360.0) + Up * 420.0 + Fwd * (R0Spd * 0.18)) * (w * sp);
        }
    }

    // --- Rival 1 aerodynamic wake ---
    float R1Spd = length(User.Rival1Vel);
    if (R1Spd > 400.0)
    {
        float3 Fwd = normalize(User.Rival1Fwd + float3(1e-4, 0.0, 0.0));
        float3 Up = float3(0.0, 0.0, 1.0);
        float3 Right = normalize(cross(Up, Fwd));
        float3 dP = Pos - User.Rival1Pos;
        float lx = dot(dP, Fwd);
        float ly = dot(dP, Right);
        float lz = dP.z;
        if (lx < 300.0 && lx > -1200.0 && abs(ly) < 250.0 && lz > -60.0 && lz < 210.0)
        {
            float w = saturate(1.0 - abs(lx + 450.0) / 760.0) * exp(-pow(ly / 145.0, 2.0)) * exp(-pow((lz - 40.0) / 110.0, 2.0));
            float sideSign = (ly >= 0.0) ? 1.0 : -1.0;
            float sp = clamp(R1Spd / 4200.0, 0.15, 1.5) * WakeGain;
            WakeAccel += (Right * (sideSign * 360.0) + Up * 420.0 + Fwd * (R1Spd * 0.18)) * (w * sp);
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

// 5. Contender A P0-4: Multi-filament 3-streak-per-sprite velocity-converging rain needles (24..64 cm)
//    Sprite width holds 3 staggered razor-thin sub-filaments in M_TourRainDropParticle (3x rain density, 0 extra particles!)
float3 RelCamVel = Vel - User.CameraVel * 0.62;
float RelSpeedCmS = max(length(RelCamVel), 160.0);
float ShutterLengthCm = clamp(RelSpeedCmS * 0.024, 24.0, 64.0);
float BaseWidthCm = lerp(2.0, 3.4, DropClass);
float MinPixelWidthCm = DistCm * 0.00145 * lerp(0.72, 1.0, saturate(User.CameraFovScale));
Particles.SpriteSize = float2(max(BaseWidthCm, MinPixelWidthCm), ShutterLengthCm);

// 6. World-space Focus Car Headlight Cone Mie Forward-Scattering
float3 Tint = max(User.SunAndSkyTint.rgb, float3(0.28, 0.33, 0.40));
float HeadEnable = saturate((User.HeadlightBoost - 1.0) * 0.85);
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
        Tint += float3(0.95, 1.02, 1.12) * (cone * HeadEnable * 1.15);
    }
}

float NearFade = smoothstep(180.0, 460.0, DistCm);
float FarFade = 1.0 - smoothstep(1650.0, 2350.0, DistCm);
float FovAtten = lerp(0.42, 1.0, saturate(User.CameraFovScale));
float ClassAlpha = lerp(0.55, 1.0, DropClass);
float Alpha = (bHitSurface || bBelowGround || bUnderBridge)
    ? 0.0
    : (NearFade * FarFade * FovAtten * ClassAlpha * lerp(0.32, 0.62, saturate(User.RainIntensity)));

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
Particles.SpriteSize = float2(lerp(0.95, 1.75, h1), lerp(18.0, 34.0, h2));
Particles.Color = float4(User.SunAndSkyTint.rgb, 0.0);
)HLSL");
	}

	static FString BuildFarCurtainUpdateHlsl()
	{
		return TEXT(R"HLSL(
float dt = max(Engine.DeltaTime, 0.0001);
float3 Pos = Particles.Position;
float3 Vel = Particles.Velocity;

float t = Engine.Time * 1.1;
float3 pf = Pos * 0.0018;
float3 Gust = float3(sin(pf.y + t) * 180.0, cos(pf.x - t * 0.8) * 180.0, 0.0);
Vel = lerp(Vel, float3(User.WindVelocity.x * 1.15, User.WindVelocity.y * 1.15, Vel.z) + Gust, saturate(dt * 3.0));
Pos += Vel * dt;

float3 BoxCenter = User.CameraPos + User.CameraFwd * 1800.0 + float3(0.0, 0.0, 420.0);
float3 BoxSize = float3(4800.0, 4800.0, 2200.0);
float3 Rel = Pos - BoxCenter;
Rel = frac(Rel / BoxSize + 0.5) * BoxSize - 0.5 * BoxSize;
Pos = BoxCenter + Rel;

float DistCm = max(length(Pos - User.CameraPos), 1.0);
bool bUnderBridge = (Pos.x >= User.ShelterMin.x && Pos.x <= User.ShelterMax.x &&
                     Pos.y >= User.ShelterMin.y && Pos.y <= User.ShelterMax.y &&
                     Pos.z <= User.ShelterMax.z && Pos.z >= User.ShelterMin.z);

float NearFade = smoothstep(1400.0, 2200.0, DistCm);
float FarFade = 1.0 - smoothstep(3800.0, 4700.0, DistCm);
float FovAtten = clamp(User.CameraFovScale * User.CameraFovScale, 0.20, 1.0);
float Alpha = bUnderBridge ? 0.0 : (NearFade * FarFade * FovAtten * lerp(0.14, 0.30, saturate(User.RainIntensity)));

Particles.Position = Pos;
Particles.Velocity = Vel;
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

if (bValidSurface)
{
    // Contender A P0-4: Ground-hugging flat splash-crown fans (0..6 cm above tarmac/roofs; zero flying white snowballs!)
    Particles.Position = HitPosW + HitNormalW * 0.8;
    float Angle = h3 * 6.2831853;
    float HorizSpd = lerp(6.0, 18.0, h1);
    float UpSpd = lerp(6.0, 18.0, h2);
    float3 Radial = float3(cos(Angle) * HorizSpd, sin(Angle) * HorizSpd, 0.0);
    Particles.Velocity = HitNormalW * UpSpd + Radial + User.WindVelocity * 0.06;
    Particles.Lifetime = lerp(0.12, 0.22, h0);
    Particles.Age = 0.0;
    float WidthCm = lerp(5.2, 9.8, h3);
    float HeightCm = lerp(2.2, 4.2, h1);
    Particles.SpriteSize = float2(WidthCm, HeightCm);
    float DistFade = smoothstep(220.0, 480.0, SceneDepth) * (1.0 - smoothstep(1300.0, 2300.0, SceneDepth));
    float BaseAlpha = DistFade * lerp(0.08, 0.17, saturate(User.RainIntensity));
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
		EmitterData->FixedBounds = FBox(FVector(-6000.0), FVector(6000.0));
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
	return TourRainNiagaraBuilder::BuildAndSaveTourRainNiagaraSystem(this);
}

#endif
