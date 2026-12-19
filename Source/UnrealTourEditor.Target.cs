using UnrealBuildTool;
public class UnrealTourEditorTarget : TargetRules
{
    public UnrealTourEditorTarget(TargetInfo Target) : base(Target)
    {
        Type = TargetType.Editor;
        DefaultBuildSettings = BuildSettingsVersion.V8;
        IncludeOrderVersion = EngineIncludeOrderVersion.Unreal5_9;
        ExtraModuleNames.Add("UnrealTour");
    }
}
