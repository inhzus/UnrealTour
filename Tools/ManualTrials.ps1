param([int] $Batch=1)
$ErrorActionPreference='Stop'
$Editor=Join-Path $(if($env:UE_ROOT){$env:UE_ROOT}else{'C:/Program Files/Epic Games/UE_5.9'}) Engine/Binaries/Win64/UnrealEditor-Cmd.exe
Set-Location "$PSScriptRoot/.."
foreach ($Pair in @(@(60,30),@(120,75))) {
    $Jobs=foreach ($Case in $Pair) {
        $Hz=if($Case -eq 75){60}else{$Case}
        $Grip=if($Case -eq 75){'0.75'}else{'1'}
        $Id=1000*$Batch+$Case
        $Log="$PWD/Saved/Manual-$Id.log"
        Start-Process $Editor -ArgumentList @("`"$PWD/UnrealTour.uproject`"",'-game','-nullrhi','-nosound','-unattended','-nosplash','-nop4','-NoLiveCoding','-benchmark','-UseFixedTimeStep',"-FPS=$Hz","-TourGripScale=$Grip",'-TourManualReplay',"-TourManualId=$Id","-abslog=`"$Log`"") -PassThru -WindowStyle Hidden
    }
    foreach ($Job in $Jobs) {
        $Job.WaitForExit()
        if ($Job.ExitCode -ne 0) {throw "Unreal exited with $($Job.ExitCode)"}
    }
}
