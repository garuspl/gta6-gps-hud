# GPS HUD for GTA VI

**Stop squinting at the minimap.** This mod paints your GPS route onto the streets of Vice City:
a chain of glowing LED chevrons on the road ahead that follows the minimap's own route through every
turn, junction and highway ramp.

- 🧭 **Follows the real GPS route.** It's read straight from the minimap, so it matches it at every
  junction, and it works for mission routes too, not only for map waypoints.
- 🛣️ **Arrows that belong in the world.** Real game props lie flat on the asphalt and tilt with the slope.
  Cars and buildings hide them, and they never lag behind the camera.
- 💡 **An LED / neon glow** from the game's own object highlight, so the arrows stand out day and night.
  The colour and brightness can be changed.
- 🚗 **Road vehicles only.** The arrows hide while you're in a boat, jet ski, helicopter, plane or train.
- ➡️ **Tighter arrows through bends.** Arrows close up in curves, so the chain follows the corner
  instead of cutting across it, while straights keep the normal spacing.
- 🏎️ **Looks further ahead the faster you drive**, so you see the turn before you miss it.
- 🪧 **Floating signs at every turn.** Wherever the game's own directions say turn, keep left / right or make a
  U-turn, one more chevron hovers high above the junction, facing you like a road sign and pointing the way.
- ✨ **Fades in and out smoothly** as you drive along the route.
- ⌨️ **F7** toggles the HUD. Everything else can be changed in `GpsArrows.ini`, and saving the file
  applies the change in game within a second.

Set a waypoint (or start a mission) and drive.

## Install

1. Install [VISE](https://github.com/letilav0/VISE) 0.5.0 or newer.
2. Download the latest zip from [Releases](https://github.com/garuspl/gta6-gps-hud/releases) and extract
   it so that `GpsArrows.asi` ends up in VISE's `plugins` folder (next to `vise_core.dll`).
3. Start the game. `GpsArrows.ini` is created in the same folder on the first run.

Requires **GTA VI build 1.0.2.1**. Other game versions are not supported, because the GPS route and the
prop spawning rely on that build's memory layout. On another build the plugin places no arrows and says
why in `vise.log`.

## Settings

The most useful keys in `GpsArrows.ini` (each one is explained in the file):

| Key | Default | What it does |
| --- | --- | --- |
| `[General] ToggleKey` | `F7` | Turns the HUD on and off |
| `[General] RoadVehiclesOnly` | `1` | Hides the arrows outside cars, bikes and trucks |
| `[TurnSigns] Enabled` | `1` | The floating chevron above turns; `Keep=0` leaves out keep left / right, `Height` sets how high |
| `[Arrows] Spacing` | `12` | Metres between arrows |
| `[Arrows] MaxDistance` | `65` | How far ahead the arrows reach (plus `SpeedLookahead` seconds of driving) |
| `[Arrows] Highlight` | `1` | The glow; `HighlightColor` and `HighlightBrightness` set its look |
| `[Arrows] Glow` | `0` | `1` makes the nearest arrows light up the road around them |

Delete the file to get the defaults back.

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
- If the frame rate drops while driving, try `Highlight=0`.
- Each load writes a line with the plugin's version to `vise.log`. If the arrows never appear, look there
  for lines starting with `GpsArrows`.

## Credits

- [VISE](https://github.com/letilav0/VISE) by letilav0 (MIT), whose C ABI header is in `sdk/vise.h`.
- ViceHook by Ethan Aldrich (MIT), whose native wrappers are in `sdk/natives.h`, `nativecaller.h` and `types.h`.
- Native names and hashes from the community native database (CC BY 4.0).

The licences are in `sdk/LICENSE-*`. This is a fan-made mod, not affiliated with Rockstar Games.
