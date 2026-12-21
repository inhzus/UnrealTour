# Silverstone manual handling • investigation protocol

## Evidence at e79d1d3

Owner reports frequent wall strikes. The retained 39568 log records -fullscreen -NoSplash -NoLiveCoding -game, primary display 3840×2160, 5890.92 m, 2946 stations, Ultra2025, 2435 kg, grip 1 and a normal exit. Play.cmd builds Development and starts UnrealEditor with those flags. A startup audio focus warning cannot establish a driving focus problem. No input, timing, contact or speed trace survived. All numerical driving results below the protocol in the companion HTML come from simulation.

1. Test overspeed first. A grid launch gives only 225 m to Abbey. For a 61 m bend even μ=1.22 gives about 97 km/h before transfer and combined slip. The existing HUD shows pace, map and slip but gives no advance entry speed. Measure full launch, late braking, full lock, paced and reduced-grip runs. Compare throttle lift with friction braking and W+S override. The open front diff shares the lower traction limit and each rear motor has its own. Lateral brush demand takes capacity first, so peak slip can leave little braking. Log brake force, drive force, yaw and slip.
2. Check manual response. GameOnly polls held W/S, A/D, triggers and left X via the player controller before physics. Engine axis configuration lists 25% dead zone, then Tick applies 11% and a quadratic. Check Enhanced Input behavior before attributing double filtering to the session. Test taps, held lock, release and reversal through the 7/s discrete filter and falling speed limit. Compare 30/60/120 Hz. AI overrides these commands with benchmark pursuit or racing line planning. Keep both unchanged.
3. Check geometry and perception. Trace imported Armco against driving edges. Compare collision sites with published venue triangles. Chase yaw lag is clamped to 7°, FOV levels off at 240 km/h and V changes view. Inspect map, HUD and brake cue placement in code. Reserve human focus, rendered visibility and camera judgments for a future drive.

|#|Turn and direction|Window m|Challenge|
|---|---|---|---|
1|Abbey R|225–345|Grid launch and brake timing
2|Farm L|410–580|Reverse and settle
3|Village R|720–822|Brake before tight entry
4|Loop L|865–975|Low speed lock
5|Aintree L|1030–1180|Power exit
6|Brooklands L|1760–1940|Long straight braking
7|Luffield R|1975–2205|Sustained lock
8|Woodcote R|2210–2530|Unwind
9|Copse R|2850–3080|Fast approach
10|Maggotts L|3410–3530|Set up chain
11|Maggotts R|3535–3650|First reversal
12|Becketts L|3680–3820|Brake and change direction
13|Becketts R|3830–3980|Second reversal
14|Chapel L|4000–4150|Traction on exit
15|Stowe R|4800–5060|Hangar approach
16|Vale L|5355–5425|Hard braking
17|Club R|5430–5510|Immediate opposite
18|Club R|5515–5725|Accelerate across wrap

See [combined contact and cornering results](ContactAndCornering.md) for the rerun with Chaos substeps.

## Release gates

Before and after, inject only simulated device demands into the manual mapping in isolated NullRHI. Require two consecutive timed laps per control at achievable pace, all 18 turns, positive oriented chassis edge margin, four supports, no cuts, impacts or resets. Test 30/60/120 and reduced grip. Track failure cases separately, including intentional wall contact, steering pulses and late braking. Require a real manual Armco event independent of AI. Compare peak steering, yaw, slip, entry speed, brake onset and path error. Require zero torque on release or brake overlap, shorter reversal delay without lost full lock, no regression in Check.cmd, uncapped racing AI or TestUltra. Never count a scripted lap as human acceptance. Retain local bounded diagnostics to replace guesses on the next drive.

## Reproduce

Build with Build.cmd, then run `pwsh -File Tools/ManualTrials.ps1 -Batch 6` and `python Tools/TestManual.py 6`. The launcher starts hidden, silent NullRHI Development processes in pairs. Case 75 means grip 0.75 at 60 Hz. Each replay writes a separate Saved/Manual/replay<ID>.csv. Test files are full rate and separate from rotating live logs. Use the same launcher and checker on 895637c with batch 1 and pass --baseline to the checker for the original control law. Run `python Tools/ManualWalls.py` with NumPy and SciPy for the barrier review. Check.cmd -ExistingBuild exercises steering and cue checks alongside the project suite.

Each scenario ends with a harness reset. Earlier resets fail. The turn field covers approach through exit and wraps after Club. Late Abbey impacts can project onto the Farm approach. Review preceding samples. Event rows use contacts=-1 and slip=0 placeholders. Speed is from before collision response. Impact points use Chaos world metres. Chassis offset is right-positive. Gap is the smallest oriented chassis corner margin to the surveyed edge, independent of centre-based lap validity. Contact callbacks within 0.25 s count as one scrape.
