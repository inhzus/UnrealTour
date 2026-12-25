# UnrealTour main menu design handoff

The [implemented Main Menu](../MainMenuVisualRedesign.md) and [Settings](../SettingsVisualRedesign.md)
share the same Canvas kit. The menu keeps its live stage, controller, selection model,
registry and configuration. The original HUD drawing has been replaced.

Home keeps quick adjustments and live previews visible together. The full Vehicle
and Circuit pages preview paint and camera changes before confirmation. The registry
has one drivable car and one circuit. The numbered lists therefore expose the four
paints and three views, with vehicle, circuit and layout selectors on Home. Both
pages toggle details with Tab or controller X. Circuit shows direction and width.
Back restores the committed preview. Start on Home launches the drive. On a selection
page it opens Settings and on the overlay it closes Settings.

## Common frame

Include `TourDisplayMenu.h` and construct `TourMenu::FSurface U(*this,*Canvas)` in the
menu HUD after checking for a valid nonzero viewport. Coordinates below are logical
pixels on the centered 1600 by 900 stage. Use the same transform for pointer hits,
subtracting U.Left and U.Top before dividing by U.S. Extend the scene, scrim and footer
to the physical viewport edges on wider or taller screens.

- Call U.Brand() at the upper left. Set the page name in DisplayFace at TitleSize
  with baseline area centered vertically at y=104, left edge x=60. Reserve the upper
  right for a single active mode pill. Keep long names in the cards.
- Use U.Card for graphite surfaces and U.Round for inset rows. Paper is primary type,
  Soft is supporting type, Rule is for dividers, and Ink is the footer or text on light
  focus. Use Accent for a single amber marker and the active control. Hover brightens
  a row without changing selection. Reserve Warning for invalid or unavailable content.
- Use SectionSize for section names, LabelSize for selectable rows, BodySize for
  explanations and CaptionSize for technical metadata. Keep numbers aligned in
  fixed-width slots. Wrap long names with U.Paragraph. Avoid shrinking type.
- Start the footer at y=818. Place U.Hint calls in the same order as Settings,
  with navigation at x=60, selection at x=378, adjustment at x=671 if applicable,
  Enter / A at x=987 and Esc / B at x=1284. Show only bound actions. Use the actual
  binding for opening Settings and keep Back in the rightmost slot on every subpage.

## Screen layouts

| Screen | Geometry (x, y, width, height) | Contents |
| --- | --- | --- |
| Home | 60, 162, 392, 628 | Stack vehicle and circuit summary buttons above the existing drive actions and Settings. Selectors show the current value between stepper arrows. Keep Start as the primary action. |
| Vehicle select | 60, 162, 430, 628 | Scrollable numbered list, 64 high rows, 12 inset. Show the selected car in the existing scene to the right, centered near 1010, 410. Keep the silhouette clear of type. |
| Vehicle details | 506, 644, 1034, 146 | Display the model and only available class or drivetrain data. Align real statistics along the right edge. Omit missing fields. |
| Track select | 60, 162, 430, 628 | Same row component. Display the layout name and a persistent selected marker. Leave the right side open for the track. |
| Track stage | 506, 162, 1034, 470 | Frame the actual 3D circuit in top-down view inside this safe area. No opaque fill. Use the route bounds with 10% padding on each side. |
| Track details | 506, 644, 1034, 146 | Circuit name, lap distance and direction if known. Keep the Start action in the established navigation flow. |

For the top-down camera, project the route bounds onto the camera right and up axes.
Fit the larger of width / available width and height / available height, then shift
the camera so the projected route center falls at the stage center. Recompute on
resize or layout change. Keep the track surface and kerbs lit, darken the periphery
under text, and mark the start line with a small amber notch. Avoid a second map
over the circuit. Keep the current scene visible while loading another selection.

## Interaction and acceptance

Move the focus rail over about 150 ms. Change the label, action and selected data
immediately. Fade a ready preview in over 200 ms and cancel stale transitions on
rapid input. Snap during automation and screenshot capture. Never delay input on an
animation. Distinguish the committed choice from keyboard focus with a small check.
Use the same row rectangles for hover and clicks. Confirm accepts the preview and
Back restores the previous choice and list position.

Open Settings through ATourDriver::OpenSettings(). While IsSettingsOpen() is true,
suspend menu input and drawing, including click targets. On close restore the previous
menu focus and camera. Keep the main menu cursor visible when opening Settings from
a pointer-driven menu. Check that the closing input cannot also launch or exit.

Verify the longest names, empty or unavailable content, first and last rows, held
navigation, mouse, controller, keyboard, Settings round trip and both launch paths.
Capture 720p, 900p and 4K plus 16:10 and 21:9 framing. Compare to the
[Settings reference](../SettingsVisualRedesign.md).

Design references include [Apple’s game interface guidance](https://developer.apple.com/design/human-interface-guidelines/designing-for-games/)
for input conventions and [Further’s F1 25 work](https://furthergroup.webflow.io/work/ea-sports-f1-25)
for the distinction between display typography and technical labels.
