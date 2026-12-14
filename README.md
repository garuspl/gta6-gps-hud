# GPS HUD for GTA VI

**Stop squinting at the minimap.** This mod paints your GPS route onto the streets of Vice City:
a chain of the game's own glowing race chevrons on the road ahead, following the minimap's route
through every turn, junction and highway ramp.

- 🧭 **Follows the real GPS route.** It's read straight from the minimap, so it matches it at every
  junction, and it works for mission routes too, not only for map waypoints.
- 🏁 **The game's race chevrons.** The arrows are the same glowing markers the game uses for races, drawn
  by the engine itself, so they stand out day and night. They take the minimap route's colour: your waypoint
  colour on the way to your waypoint, pink on mission routes. Size, opacity and colours can be changed.
- 🛣️ **Or real props on the asphalt.** If you prefer, the arrows can be LED chevron props lying flat on the
  road instead (see [Props instead of race chevrons](#props-instead-of-race-chevrons)).
- 🚗 **Road vehicles only.** The arrows hide while you're in a boat, jet ski, helicopter, plane or train.
- ➡️ **Tighter arrows through bends.** Arrows close up in curves, so the chain follows the corner
  instead of cutting across it, while straights keep the normal spacing.
- 🏎️ **Adapts to your speed.** The faster you drive, the further ahead the arrows reach and the wider apart
  they are, so you see the turn before you miss it without a wall of chevrons.
- 🪧 **Floating signs at every turn.** Wherever the game's own directions say turn, keep left / right or make a
  U-turn, a bigger chevron hovers high above the junction, facing you like a road sign and pointing the way.
- ⌨️ **F7** toggles the HUD. Everything else can be changed in `GpsArrows.ini`, and saving the file
  applies the change in game within a second.

Set a waypoint (or start a mission) and drive.

## Install

1. Install [VISE](https://github.com/letilav0/VISE) 0.5.0 or newer.
2. Download the latest zip from [Releases](https://github.com/garuspl/gta6-gps-hud/releases) and extract
   it so that `GpsArrows.asi` ends up in VISE's `plugins` folder (next to `vise_core.dll`).
3. Start the game. `GpsArrows.ini` is created in the same folder on the first run.

Requires **GTA VI build 1.0.2.1**. Other game versions are not supported, because the GPS route, the race chevrons and the
prop spawning rely on that build's memory layout. On another build the plugin places no arrows and says
why in `vise.log`.

## Settings

The most useful keys in `GpsArrows.ini` (each one is explained in the file):

| Key | Default | What it does |
| --- | --- | --- |
| `[General] ToggleKey` | `F7` | Turns the HUD on and off |
| `[General] RoadVehiclesOnly` | `1` | Hides the arrows outside cars, bikes and trucks |
| `[Arrows] Marker` | `1` | `1`: the arrows are the game's race chevrons. `0`: props (see below) |
| `[Arrows] MarkerScale` | `1.5` | The size of the chevrons on the road |
| `[Arrows] MarkerOpacity` | `1` | How opaque they are, `0` to `1` (`0.3` gives a subtle look) |
| `[Arrows] WaypointColor` | `COLOR_PERSONAL` | Their colour on the way to your map waypoint (your waypoint colour) |
| `[Arrows] MissionColor` | `COLOR_PINK` | Their colour on the game's own routes, such as missions (also `COLOR_RED`, `COLOR_BLUE`, ...) |
| `[Arrows] Spacing` | `18` | Metres between arrows ... |
| `[Arrows] SpacingSeconds` | `0.8` | ... or at speed, this many seconds of driving between them (`0`: always `Spacing`) |
| `[Arrows] MaxDistance` | `65` | How far ahead the arrows reach (plus `SpeedLookahead` seconds of driving) |
| `[Arrows] Glow` | `0` | `1` makes the nearest arrows light up the road around them |
| `[TurnSigns] Enabled` | `1` | The floating chevron above turns; `Keep=0` leaves out keep left / right, `Height` sets how high |
| `[TurnSigns] MarkerScale` | `3` | The size of the turn sign (`MarkerOpacity` works here too) |

Delete the file to get the defaults back.

### Props instead of race chevrons

The arrows can be real props in the world instead: LED chevrons lying flat on the asphalt and tilting with
the slope, hidden by cars and buildings, with the game's glowing-object highlight for an LED / neon look.
Unlike the race chevrons, which appear and disappear at once, they fade in and out. To switch, set in
`GpsArrows.ini`:
```
[Arrows]
Marker=0

[TurnSigns]
Marker=0
```
The `[TurnSigns]` line is optional: leave it at `1` to keep the race chevron as the turn sign above props on
the road. These keys then set the props' look:

| Key | Default | What it does |
| --- | --- | --- |
| `[Arrows] Model` | `le_led_chevron` | The prop used as the arrow (set `TipAxis` and `FaceAxis` too if you swap it) |
| `[Arrows] Highlight` | `1` | The glow; `HighlightColor` and `HighlightBrightness` set its look |
| `[Arrows] Fade` | `1` | Fade in and out, over `FadeTimeMs` |

## Building from source

You need Visual Studio 2022 or newer (or its Build Tools) with the C++ workload, and CMake 3.21 or newer:
```
cmake -S . -B build -A x64
cmake --build build --config Release
```
The plugin is written to `build\Release\GpsArrows.asi`. Everything else it needs is in `sdk/`.

### Releases

Every push to `main` is built by GitHub Actions, and the result is kept as a workflow artifact. To publish a
release, push an annotated tag whose message is the changelog:
```
git tag -a v1.1.0 -m "- Added ...
- Fixed ..."
git push origin v1.1.0
```
The workflow builds the plugin, stamps the version into it, and publishes a GitHub release with the zip and
the tag message as its notes. If the tag has no message, the notes list the commits since the previous tag.

## Troubleshooting

- Set `Debug=1` in `GpsArrows.ini` to show the route source, the arrow count and timing numbers on screen
  and in `vise.log`.
- With props (`Marker=0`), if the frame rate drops while driving, try `Highlight=0`.
- Each load writes a line with the plugin's version to `vise.log`. If the arrows never appear, look there
  for lines starting with `GpsArrows`.

## Credits

- [VISE](https://github.com/letilav0/VISE) by letilav0 (MIT), whose C ABI header is in `sdk/vise.h`.
- ViceHook by Ethan Aldrich (MIT), whose native wrappers are in `sdk/natives.h`, `nativecaller.h` and `types.h`.
- Native names and hashes from the community native database (CC BY 4.0).

The licences are in `sdk/LICENSE-*`. This is a fan-made mod, not affiliated with Rockstar Games.
