using UnrealBuildTool;
public class UnrealTour : ModuleRules
{
    public UnrealTour(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
        PrivateDependencyModuleNames.AddRange(new[] { "ApplicationCore", "Slate", "SlateCore", "Renderer", "RenderCore", "RHI", "AudioMixer", "Chaos", "PhysicsCore" });
        // The NVIDIA Preview 2 distribution is installed locally, never vendored.
        bool Nvidia = Target.Platform == UnrealTargetPlatform.Win64 && Target.ProjectFile != null;
        foreach (string Plugin in new[] { "DLSS", "StreamlineCore", "StreamlineNGXCommon", "StreamlineDLSSG", "StreamlineReflex" })
            Nvidia = Nvidia && System.IO.File.Exists(System.IO.Path.Combine(Target.ProjectFile.Directory.FullName,
                "Plugins", Plugin, Plugin + ".uplugin"));
        PrivateDefinitions.Add("TOUR_WITH_NVIDIA=" + (Nvidia ? "1" : "0"));
        if (Nvidia)
            PrivateDependencyModuleNames.AddRange(new[] { "DLSSBlueprint", "StreamlineDLSSGBlueprint", "StreamlineReflexBlueprint" });
        PublicDependencyModuleNames.AddRange(new[] { "Core", "CoreUObject", "Engine", "InputCore", "ProceduralMeshComponent", "Niagara" });
        if (Target.Platform == UnrealTargetPlatform.Win64)
        {
            PublicSystemLibraries.AddRange(new[] { "dxgi.lib", "dinput8.lib", "dxguid.lib" });
        }
        if (Target.bBuildEditor)
        {
            PrivateDependencyModuleNames.AddRange(new[] { "MeshDescription", "StaticMeshDescription", "AssetRegistry", "NiagaraEditor", "UnrealEd" });
        }
    }
}
