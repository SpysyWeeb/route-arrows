# Route Arrows

A plugin for GTA VI that lays the game's own race arrows on the road along your GPS route, so you can follow the route
without watching the minimap. It runs on [ViceHook](https://github.com/0x000NULL/vicehook) and needs no other mod. There
is also a first version for PengVIn, the Linux runner.

Version 0.10.1. It works with **one game build only** (Xbox Series title build 1794606036). On any other build it
does not start, and says why in its log.

Up to 0.8.0 Route Arrows was an add-on for [Kerosene](https://github.com/ACDevkit/Kerosene). It no longer is one. If
you use Kerosene as well, read [If you also use Kerosene](#if-you-also-use-kerosene).

## What it does

- Follows the route to your waypoint, or a mission's route when you have set no waypoint, or in a race the race's
  route to its next checkpoint. A waypoint set during a mission or a race takes over at once; two seconds after it is
  reached or cleared, the arrows go back to the mission's or the race's route. Each of the three kinds of route has
  its own tab in the menu, with its own values, Show Arrows among them.
- Lays arrows along the route ahead of you, 3 to 30 m apart and up to 600 m ahead. The game has 67 arrows to give for
  this, so 5 m apart they reach 335 m, and 600 m takes 9 m apart or more. Two settings make them go further: wider gaps
  on straights, and arrows only at turns.
- The arrows are one linked line. When you change lanes, or the game moves its route to another lane, the whole line
  slides across and no arrow is left behind. They can go one after another, together or almost at once.
- The arrows lie on the road and follow its slope. They can also lean back towards you, tip up, by up to 80 degrees.
  Where the game has not loaded the road yet, an arrow takes its height and slope from the arrows next to it, until
  the road is there. On water they lie on the water.
- They pulse in a wave that runs away from you. The wave can keep the same pace against you however fast you drive,
  run at one speed along the road, or be off.
- Ten colours, all taken from the game's own colour table, so they follow its colour-blind settings. Each kind of
  route has its own: Route Blue on your waypoint's route and Race Pink on a mission's and a race's by default, the
  minimap's colours for them.
- When you drive beside the route, the line starts at your front bumper and runs straight to where it meets the route,
  like a chain. More than about 14 m off, it starts at that meeting point instead, and fills in up to your bumper again
  when you come back.
- Where a wall stands close beside the route, as on some ramps, the arrows keep clear of it.
- Dimmer arrows show where a later part of the route passes close by, such as the other side of a divided road.
- Where the route passes over or under itself, in a multi-storey car park or on a road over the road it came along,
  the arrows stay on their own level, and the dimmer ones show only a part of the route within 2 m of your height.
- The arrows show only while you are in a vehicle, and fade out when you have stood still for 10 seconds. The time
  can be set from 2 to 30 seconds, and both can be switched off.

## Install

Each release on the [Releases](https://github.com/SpysyWeeb/route-arrows/releases) page has three downloads. Take the one
that fits you: one of the first two for [ViceHook](https://github.com/0x000NULL/vicehook), or the last for PengVIn.

**New to mods, or no ViceHook yet:** take `RouteArrows-<version>-with-ViceHook.zip`. It holds the plugin and the
official ViceHook 0.38.1, unchanged.

1. Find the mods folder: `%LOCALAPPDATA%\larp\mods` for larp, `%LOCALAPPDATA%\victory\mods` for VIctory and its
   forks (make the `mods` folder if it is not there). For other layers, ViceHook's
   [install guide](https://github.com/0x000NULL/vicehook/blob/v0.38.1/docs/INSTALL.md) says where it is. If the
   folder already holds a `ViceHook.dll`, take the other download instead: this one would replace that file.
2. Close the game, because it loads ViceHook only when it starts. Then unzip the download into the mods folder.
3. Start the game.

**ViceHook is already there** (another mod brought it, or Kerosene, which ships its own build): take
`RouteArrows-<version>.zip`.

1. Take `RouteArrows.asi` out of it and copy it into the mods folder, beside `ViceHook.dll`. Keep the `ViceHook.dll`
   you have. Keep only one `RouteArrows.asi` there.
2. Start the game, or press **Insert** if it is running.

**PengVIn:** take `RouteArrows-<version>-PengVIn.zip`. It needs no ViceHook.

1. Close the game and unzip the download into PengVIn's mods folder, so that the folder `route-arrows` lies in it.
2. In PengVIn Launcher, open Mods, choose that mods folder if none is chosen yet, and switch Route Arrows on.
3. Start the game. The menu key is **F9** there, because PengVIn's own cheat menu uses F10 and F11.

What this page says about ViceHook, the Insert key and Kerosene does not apply to PengVIn. There, Start on a
controller closes the menu too. A new version, or a settings
file you edited yourself, takes a restart of the game there.

You can also build Route Arrows yourself (below).

Route Arrows needs ViceHook 0.2.0 or newer. The menu reads a controller best on a ViceHook it can ask: the official
0.9.1 or newer, or the build that ships with Kerosene. On an older one it uses the buttons ViceHook passes to plugins.

A corner message says when it is ready and which key opens its menu. The arrows are on from the start: set a
waypoint and drive.

## The menu

**F11** (F9 on PengVIn) opens and closes the menu, until you choose another key for it (Menu Key, below). Only the keyboard opens
it. Once it is open, use the keyboard or a controller.

The menu has four tabs. **Waypoint**, **Missions** and **Races** are one for each kind of route the arrows follow:
the route to your waypoint, a mission's route and a race's. They hold the same rows, and each kind of route has its
own values, so the arrows on a race's route can look and behave differently from those on your waypoint's.
**About** holds the menu key and a few facts about the plugin.

| | Keyboard | Controller |
|---|---|---|
| Change tab | Q, E | LB, RB (L1, R1) |
| Choose a row | Up, Down | D-pad up, down |
| Change it | Left, Right | D-pad left, right |
| Keep a row the same on all three tabs, or end that | Enter | A (Cross) |
| Set a new menu key (About tab) | Enter | A (Cross) |
| Close the menu | the menu key, Esc or Backspace | B (Circle) |

Hold a direction to keep stepping; Q, E and the bumpers change one tab a press. While the menu is open, the game gets
no keyboard input and none of the D-pad, A and B. **The game also gets the bumpers**, because ViceHook can keep only
the D-pad, A and B from it: a bumper pressed to change tabs also does what it does in the game. The sticks, the
triggers and the other buttons still reach the game, so you can keep driving. The two buttons at the ends of the tab
line and the line at the bottom of the menu name the keys of what you used last: the keyboard, an Xbox controller or
a PlayStation controller. To tell a PlayStation controller from the others the menu needs ViceHook 0.12.0 or newer;
an older one gets the Xbox names.

A controller works in the menu when ViceHook can read it: Xbox controllers, and whatever Steam Input or DS4Windows
shows as one; under larp, also the controllers larp reads itself, PlayStation ones among them. A controller that
ViceHook cannot read does nothing in the menu. The keyboard always works.

**Synced rows.** Enter (or A) on a row of Waypoint, Missions or Races syncs that row: its value in the tab you are
on goes to the other two kinds of route, and from then on a change of it in any of the three tabs changes all three.
A synced row shows a small link sign (two chain links joined by a bar) at its right end, in all three tabs. Enter (or
A) on it again ends that: the three keep the value they have and change apart again. With no settings file yet (a
first install), every row but Show Arrows and Colour starts synced, so one change sets all three kinds of route. A
settings file from an earlier version keeps its rows as they are. The rows that are new in this version start synced in it
if any of its rows is synced.

**The About tab** shows the menu key, the plugin's version, the ViceHook it runs on, the names of its settings file
and its log, and its home page. Its first line, **Menu Key**, changes the key that opens the menu. Press Enter (or A)
on it, then the new key on the keyboard, with no Shift, Ctrl, Alt or Windows key held. Esc, Backspace or B leaves the
key as it is. The menu's own keys (Q and E among them), Shift, Ctrl, Alt, the Windows keys and ViceHook's own two
keys cannot be the menu key.

The values and the menu key are kept in `RouteArrows.ini`, beside `RouteArrows.asi`. In that file `Menu Key`, at the
top, names the key, for example `Menu Key = Home`. `Synced Settings`, also at the top, names the synced rows with
commas between, for example `Synced Settings = Draw Distance, Spacing`, or says `None`. Below them the sections
`[Waypoint]`, `[Missions]` and `[Races]` each hold one kind of route's rows; a synced row has the same value in all
three. Edit the file with the game closed, or press **Insert** after you save it. A settings file from an earlier version
is still read, and is written again at once with the present names. From 0.9.2, Lane Changes' Lead Me Back becomes Lead Me
Back On with Wave, Quick Shift becomes Quick, and Slow Shift becomes Smooth, both with Lead Me Back Off.

| Row | Choices | Default |
|---|---|---|
| Show Arrows | on, off | on |
| Colour | Route Blue, White, Yellow, Orange, Red, Pink, Purple, Blue, Green, Race Pink | Route Blue on Waypoint, |
| | | Race Pink on Missions and Races |
| Size | 1 to 5 | 2 (about 1.4 m wide) |
| Thickness | 0.25x to 4x the game's own | 1x |
| Transparency | 0 to 80 % | 0 % (solid) |
| Tilt | 0 to 80 degrees | 0 (flat on the road) |
| Pulse | Off, Steady, Follows Speed, Follows Music | Follows Music |
| Draw Distance | 50 to 600 m | 200 m |
| Spacing | 3 to 30 m | 5 m |
| Wider On Straights | Off, or 2 to 6 times the Spacing | Off |
| Only At Turns | on, off | off |
| Lead Me Back | on, off | on |
| Lane Changes | Wave, Smooth, Quick | Wave |
| Route Preview | Off, or within 20 to 150 m | 60 m |
| Only In A Vehicle | on, off | on |
| Fade When Stopped | Off, or after 2 to 30 s | 10 s |

**Lane Changes.** How the line moves over when you change lanes or the game moves its route. Wave: one arrow after
another, the nearest first. Smooth: all together, slower. Quick: almost at once.

**Lead Me Back.** On: when you drive beside the route, the line starts at your front bumper and leads back to the route
ahead. It gets there before an announced turn. More than about 14 m off, the arrows between you and that meeting point go
away until you come back. Off: the arrows stay on the route.

**Wider On Straights** and **Only At Turns** thin the arrows out, so the 67 the game gives reach further. Wider On
Straights keeps the Spacing in curves and makes the gaps on straights 2 to 6 times as wide. Only At Turns shows arrows
only around turns of 45 degrees or more, and where a route starts; on a straight road there may be none for a while.

**Route Preview.** Dimmer arrows on a later part of the route that passes near you, such as the other side of a divided
road before a U-turn. The value is how near that part has to come. They show from the end of the arrows' line onwards, and
only on a road within 2 m of your height. There are at most 26.

**Pulse.** Follows Music, the default, sends the wave out from the front of your car on the beat of the music you
hear: on every beat, every second beat or once a bar, so that one wave lasts from 0.6 to 1.5 seconds. Its wave is
100 m from one front to the next whatever the Spacing (with Steady and Follows Speed it is ten arrows, 50 m at a
Spacing of 5 m), so more of the line pulses near the beat. The beat comes from the game's own record of the song that
can be heard, so it is there for the radio's songs, not for talk or adverts, and maybe not for a mission's music. With
no music playing the arrows pulse as with Follows Speed: for the first eight seconds without a beat still in the long
wave, then in Follows Speed's own, until there is a beat again.

The **State** line at the bottom of the menu says what the arrows are doing.

The menu and the corner messages are drawn in ViceHook's overlay, a separate window over the game. On Linux under
Wayland it may not show unless the game runs borderless (Alt+Enter); Kerosene's
[Known limits](https://github.com/ACDevkit/Kerosene/blob/main/docs/KNOWN-LIMITS.md) lists more ways. The arrows
themselves need no overlay, so they work either way, with the defaults or with the values in `RouteArrows.ini`.

## If you also use Kerosene

Route Arrows and Kerosene can share a mods folder. Neither needs the other, and Route Arrows no longer shows under
Kerosene's Addons.

- Kerosene ships its own build of `ViceHook.dll`. Take the download without ViceHook, `RouteArrows-<version>.zip`,
  and do not replace that file.
- **F11 is also Kerosene's Noclip key**, unless you changed it. With both installed, one press opens the Route Arrows
  menu and switches Noclip. Give one of them another key: Noclip's in Kerosene under Settings > Hotkeys, or the
  menu's with Menu Key in the Route Arrows menu. Route Arrows says this once in a corner message, and in its log at
  every start, while its menu key is F11.
- Coming from 0.8.0, your settings start at their defaults: the values Kerosene kept for the add-on are not carried
  over. The old log folder, `Kerosene/addons/io.github.spysyweeb.route-arrows/` under the mods folder, is no longer
  used and can be deleted.
- Kerosene's **Turn Everything Off** no longer switches the arrows off. Use Show Arrows on each route tab of the Route
  Arrows menu.
- Open one menu at a time. Both follow the same keys and controller buttons, so with both open one press moves both.

## Status

This is a test release. New in 0.10.1 is how the line leads back to the route, and that it keeps clear of walls. It was
driven for more than three hours on PengVIn, and for a short while with ViceHook 0.38.1. 0.10.0 was driven with ViceHook on
highways, in towns, over bridges, on water, in races, on a mission and through U-turns.

The arrows follow only a route the game has planned, the line the minimap draws. Some missions mark where to go with
a marker on the minimap and plan no route to it; there are no arrows then, until you set a waypoint or the mission
plans a route.

Beyond about 200 m the game often has no road loaded yet. Arrows placed there take their height and slope from the
arrows next to them that found the road, and are set down on the road once it has loaded. With no such arrow they
lie level, a little above the route's height.

## What it touches

- It reads the game's GPS routes (your waypoint's, a mission's and a race's) from the game's memory, and asks the game
  for your character, the vehicle you are in, where it is and which way it points, whether it is in the air, the size of its model (once per
  vehicle), the frame time (to notice a pause), the ground's height and slope under each arrow, and whether a wall
  stands within 4 m of the route, up to 80 m ahead. It also reads the game's icon slots, its table of icon types and its colour table. Only while Pulse is Follows Music (the default), it
  reads the beat of the music from the game's memory, and asks the game for its number of radio stations, to check
  that what it reads is the radio's.
- It creates, pulses, fades and removes arrows through the game's own icon functions, and moves an arrow by writing its
  position into the icon the game made for it. Those functions and the route sit at fixed addresses, which is why it
  works with one build only. Before it starts it checks the game's build number, and before it calls the game's icon
  functions it checks that the bytes it expects are at their addresses.
- It changes the colours of a spare arrow type that the game was not seen to use, and the small backward kick that
  type gives an arrow at each pulse (set to 0, as the race's own arrows have it), and puts both back when it is
  switched off or unloaded.
- When a plugin reload (Insert) unloads it without switching it off, it hides its arrows where they lie by setting
  their strength to 0, and its next start removes them.
- On PengVIn it uses PengVIn's mod interface in ViceHook's place, for the same things.
- It registers a script and a key handler with ViceHook. The script runs the arrows and the menu. While the menu is
  open it keeps the keyboard, and a controller's D-pad, A and B, from the game. It learns which of those buttons and
  the bumpers are down from ViceHook: it asks ViceHook each frame while the menu is open, or, on an older ViceHook that
  cannot be asked, takes them as ViceHook passes them to its key handler. When a button reaches the menu it also asks
  ViceHook, where it can, what kind of controller that was, to name its buttons.
- While its menu is open, it asks Windows once a second for the size of the game's window, to draw the synced rows'
  link sign on whole pixels.
- It reads and writes `RouteArrows.ini` and writes a log, `RouteArrows.log`, both beside `RouteArrows.asi`.
- It looks whether a file named `Kerosene.asi` lies in that folder, for the note about F11 above. It does not open
  that file and does nothing else with Kerosene.

## Build

The build is a cross-build on Linux: `./build.sh` first runs the tests natively (the menu and the settings, the arrow
engine, and the whole plugin over a made-up game), then builds `build/RouteArrows.asi` with clang-cl and lld-link.
`pengvin/build.sh` builds the PengVIn mod, `build/pengvin/route-arrows/`, with g++ and PengVIn's source, and tests it.

It needs LLVM, the ViceHook SDK (its headers and `ViceHook.def`; the copy in a checkout of
[Kerosene](https://github.com/ACDevkit/Kerosene), under `sdk/vicehook`, is the one it is built with), and an MSVC
sysroot in the layout clang-cl's `-winsysroot` takes. The top of `build.sh` says how to tell it where they are.

Neither runs while a wineserver or PengVIn is running, so that it does not compete with a running game. Set
`BUILD_WHILE_GAME_RUNS=1` in the environment to build anyway.

A build on Windows with Visual Studio has not been tried.

`python3 -I package.py` packs a release from the two builds: `RouteArrows-<version>.zip`,
`RouteArrows-<version>-with-ViceHook.zip`, `RouteArrows-<version>-PengVIn.zip` and `SHA256SUMS.txt`, in
`build/release-<version>/`. For the zip with ViceHook it downloads one fixed ViceHook release, named at the top of
`package.py`, into `build/vicehook/`, and uses it only when its SHA-256 is the one written there. It needs only Python 3.

| File | What it holds |
|---|---|
| `route_probe.cpp` | The plugin: the game calls, the tick, the settings' setters |
| `line.inc` | The arrow engine's side on the game: what it is asked each frame, and the arrows' start and end |
| `line_core.h` and the other `line_*.h` | The arrow engine, free of game calls: the route, the linked line, lane changes, leading back, walls, heights, the wave, the hints |
| `probe_core.h` | Small helpers, free of game calls: the colours, the ranges of the settings, memory checks |
| `icons.inc` | The game's icon system as the plugin uses it |
| `solo.inc` | Its side on ViceHook: the script, the menu, the keyboard and the controller, `RouteArrows.ini` |
| `solo_core.h` | The logic of the menu and the settings, free of Windows and game calls: the rows, the ini, the menu key, the controller's buttons |
| `test_core.cpp`, `test_line.cpp` | Tests of `probe_core.h` and `solo_core.h`, and of the arrow engine |
| `test_plugin.cpp`, `made_up_game.h`, `host/windows/` | The whole plugin over a made-up game and a made-up Windows |
| `pengvin/` | The PengVIn mod: the same plugin on PengVIn's mod interface, its test and its build |
| `package.py` | The release's three zips and their checksums |

## Credits

- [ViceHook](https://github.com/0x000NULL/vicehook) and its SDK. The with-ViceHook download carries its official
  `ViceHook.dll`, unchanged.
- [Kerosene](https://github.com/ACDevkit/Kerosene). Route Arrows began as a Kerosene add-on, and it is built with
  the copy of the ViceHook SDK that ships with Kerosene. The place and size of its menu, its guard against faults
  and its way of reading a controller follow Kerosene's source.
- PengVIn. The PengVIn mod is built with its mod headers.
- The ids of the game's functions are from the GTA VI NativeDB of ScriptHook VI (see the notices).
- [gta6-gps-hud](https://github.com/garuspl/gta6-gps-hud), a standalone plugin with the same aim. The tilt and taking
  the road's slope from the ground call were its ideas, and so was following, in a race, the route that starts nearest
  the car. No code was taken from it.

## Licence

MIT. See [LICENSE](LICENSE).

The third-party material that the built file contains or was made with is listed, with its licences, in
[THIRD-PARTY-NOTICES.txt](THIRD-PARTY-NOTICES.txt). The `ViceHook.dll` of the with-ViceHook download comes with
ViceHook's own `LICENSE` and `NOTICE.md` beside it, as `ViceHook-LICENSE.txt` and `ViceHook-NOTICE.md`.
