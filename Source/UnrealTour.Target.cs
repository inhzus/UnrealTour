using UnrealBuildTool;
public class UnrealTourTarget : TargetRules
{
    public UnrealTourTarget(TargetInfo Target) : base(Target)
    {
        Type = TargetType.Game;
        DefaultBuildSettings = BuildSettingsVersion.V8;
        IncludeOrderVersion = EngineIncludeOrderVersion.Unreal5_9;
        ExtraModuleNames.Add("UnrealTour");
    }
}
