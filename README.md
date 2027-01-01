# GPS HUD for GTA VI

**Stop squinting at the minimap.** GPS HUD paints your route right onto the streets of Vice City: a trail of
glowing chevrons on the road ahead that shows you where to go, through every turn, junction and highway ramp.

![A pink race chevron floating above a right turn, with smaller chevrons on the road leading into it](docs/screenshot.jpg)

- 🧭 **Always matches your minimap.** The arrows follow the same route your GPS shows, whether you've set
  a waypoint yourself or you're heading to a mission objective.
- 🏁 **Looks like part of the game.** The arrows are the same glowing chevrons you drive through in races,
  so they fit right in, day or night.
- 🎨 **Colour-coded like your map.** The chevrons take your waypoint colour on the way to your own waypoint,
  and turn pink on mission routes.
- 🪧 **Turn signs you can't miss.** Coming up to a turn, a keep left / right or a U-turn? A big chevron floats
  above the junction like a road sign, pointing the way, and down toward your lane for a keep left / right.
- 🌀 **Sweep round the corner.** Switch the turn sweep on and, at a sharp turn, a row of upright chevrons sweeps round the corner itself, starting at the edge of the road you come in on and across to the far edge of the road you leave on, like the arrows in the game's own races. Where a turn gets a sweep, the floating sign above it steps aside; U-turns keep their sign.

  ![A row of cyan chevrons sweeping round a right turn at a city junction](docs/turn-sweep.jpg)

- 🏎️ **Keeps up with you.** The faster you drive, the further ahead the arrows reach and the more spread out
  they get, so you see the turn early without a wall of arrows.
- ➡️ **Hugs the corners.** The arrows bunch up in bends, so the trail follows the curve instead of cutting
  across it.
- 🚗 **Only when you're driving.** The arrows stay out of the way in boats, jet skis, helicopters, planes and
  trains.
- ⚙️ **Make it yours.** Press **F7** to switch it on or off. Size, transparency, colours, spacing and fading
  can all be changed in game from the VISE menu, and you see the result straight away. Prefer a text file?
  Everything is in `GpsArrows.ini` too.

Set a waypoint (or start a mission) and drive.

## Install

1. Install [VISE](https://github.com/letilav0/VISE) 0.5.0 or newer.
2. Download the latest zip from [Releases](https://github.com/garuspl/gta6-gps-hud/releases) and extract
   it so that `GpsArrows.asi` ends up in VISE's `plugins` folder (next to `vise_core.dll`).
3. Start the game. `GpsArrows.ini` is created in the same folder on the first run.

Requires **GTA VI build 1.0.2.1**. Other game versions aren't supported: on another version the mod shows no
arrows, and `vise.log` says why.

### Updates

GPS HUD tells you when a new version is out. Once a day at most it asks GitHub for the number of the latest
release. When there's a newer one, a message pops up in the game (once for each new version), the top of the
GPS Heads-Up Display page in the VISE menu says so, and so does `vise.log`. It doesn't update itself: download the
new zip from [Releases](https://github.com/garuspl/gta6-gps-hud/releases) as before.

It sends nothing about you or your game. GitHub sees the request come from your IP address, as with any web
request, and sees it is from GpsArrows and which version. To switch it off, turn off
**Check for updates** in the menu, or set `CheckForUpdates=0` in `GpsArrows.ini`. The answer is kept in
`GpsArrows.update` next to the plugin until the next check.

## Settings

### In the game

Open the VISE menu and go to **Extensions & Custom Menus → GPS Heads-Up Display**. There you can:

- switch the arrows on or off, and choose whether they show only in road vehicles
- see which version you have, and whether a newer one is out (and switch that check off)
- change the chevrons' size, opacity, thickness, tilt and spacing, and how near and far they reach
- pick their colour for your own waypoint and for mission routes
- turn fading on or off and set how long it takes
- set up the turn signs: on or off, keep left / right signs and their angle, size, height and distance
- set up the turn sweep: on or off, size, opacity, spacing and how far ahead it shows
- put everything back with **Restore defaults**

Changes apply at once and are saved to `GpsArrows.ini`, so they're still there next time. Only the changed values
are written: the rest of the file, comments included, stays as it is.

### In `GpsArrows.ini`

The file has a few more settings than the menu. The most useful keys (each one is explained in the file):

| Key | Default | What it does |
| --- | --- | --- |
| `[General] ToggleKey` | `F7` | Turns the HUD on and off |
| `[General] RoadVehiclesOnly` | `1` | Hides the arrows outside cars, bikes and trucks |
| `[General] CheckForUpdates` | `1` | Once a day, asks GitHub whether a newer version is out (see [Updates](#updates)) |
| `[Arrows] MarkerScale` | `1.5` | The size of the chevrons on the road |
| `[Arrows] MarkerOpacity` | `1` | How opaque they are, `0` to `1` (`0.3` gives a subtle look) |
| `[Arrows] MarkerThickness` | `0.2` | How thick they are, as a share of the chevron's normal thickness (lower: flatter on the road) |
| `[Arrows] MarkerTilt` | `0` | Degrees the chevrons lean back toward you, tip up, so their shape is easier to see |
| `[Arrows] WaypointColor` | `COLOR_PERSONAL` | Their colour on the way to your map waypoint (your waypoint colour) |
| `[Arrows] MissionColor` | `COLOR_PINK` | Their colour on the game's own routes, such as missions (also `COLOR_RED`, `COLOR_BLUE`, ...) |
| `[Arrows] Spacing` | `18` | Metres between arrows ... |
| `[Arrows] SpacingSeconds` | `0.8` | ... or at speed, this many seconds of driving between them (`0`: always `Spacing`) |
| `[Arrows] MaxDistance` | `65` | How far ahead the arrows reach (plus `SpeedLookahead` seconds of driving) |
| `[Arrows] Fade` | `1` | The arrows, turn signs and sweeps fade in and out, over `FadeTimeMs` (`0`: they appear and disappear at once) |
| `[Arrows] Glow` | `0` | `1` makes the nearest arrows light up the road around them |
| `[TurnSigns] Enabled` | `1` | The floating chevron above turns; `Keep=0` leaves out keep left / right, `Height` sets how high |
| `[TurnSigns] KeepAngle` | `30` | Keep left / right signs point this many degrees down toward the lane, like road signs (`0`: like a turn) |
| `[TurnSigns] MarkerScale` | `3` | The size of the turn sign (`MarkerOpacity` works here too) |
| `[TurnSweep] Enabled` | `0` | The row of arrows sweeping round sharp turns (off by default, so existing installs see no change; it replaces the floating turn sign there) |
| `[TurnSweep] MarkerScale` | `2.2` | The size of the sweep arrows (`MarkerOpacity` works here too) |
| `[TurnSweep] Spacing` | `2.8` | Metres between the sweep's arrows |
| `[TurnSweep] MaxDistance` | `160` | A sweep shows for turns this far ahead (more at speed) |

Delete the file to get the defaults back. Saving the file while the game runs applies it within a second.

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

- No arrows? The mod only follows the route your minimap shows, so check that the minimap has one.
- Turn on **Debug line** in the menu (or set `Debug=1` in `GpsArrows.ini`) to show what the mod sees (route, arrow count) on screen and in `vise.log`.
- Each load writes a line with the plugin's version to `vise.log`. If the arrows never appear, look there
  for lines starting with `GpsArrows`.

## Credits

- [VISE](https://github.com/letilav0/VISE) by letilav0 (MIT), whose C ABI header is in `sdk/vise.h`.
- ViceHook by Ethan Aldrich (MIT), whose native wrappers are in `sdk/natives.h`, `nativecaller.h` and `types.h`.
- Native names and hashes from the community native database (CC BY 4.0).
- The turn sweep follows the idea in [DriveHUD](https://github.com/evaildev/DriveHUD) by evaildev: a row of arrows sweeping round the corner was theirs first. The implementation here is this mod's own.

## Licence

GPS HUD is under the [MIT licence](LICENSE), copyright garuspl. The third-party files in `sdk/` keep their own
licences (MIT and CC BY 4.0), which are in `sdk/LICENSE-*`.

This is a fan-made mod, not affiliated with Rockstar Games.
