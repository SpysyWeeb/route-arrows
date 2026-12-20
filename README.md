# Route Arrows

A plugin for GTA VI that lays the game's own race arrows on the road along your GPS route, so you can follow the route
without watching the minimap. It runs on [ViceHook](https://github.com/0x000NULL/vicehook) and needs no other mod.

Version 0.9.2. It works with **one game build only** (Xbox Series title build 1794606036). On any other build it
does not start, and says why in its log.

Up to 0.8.0 Route Arrows was an add-on for [Kerosene](https://github.com/ACDevkit/Kerosene). It no longer is one. If
you use Kerosene as well, read [If you also use Kerosene](#if-you-also-use-kerosene).

## What it does

- Follows the route to your waypoint, or a mission's route when you have set no waypoint, or in a race the race's
  route to its next checkpoint. A waypoint set during a mission or a race takes over at once; two seconds after it is
  reached or cleared, the arrows go back to the mission's or the race's route. Each of the three kinds of route has
  its own tab in the menu, with its own values, Show Arrows among them.
- Lays arrows along the route ahead of you, 3 to 10 m apart and up to 600 m ahead. The game has about 70 arrows to
  give, so 5 m apart they reach 335 m, and 600 m takes 9 m apart or more.
- The arrows lie on the road and follow its slope. They can also lean back towards you, tip up, by up to 80 degrees.
  Where the game has not loaded the road yet, an arrow takes its height and slope from the arrows next to it, until
  the road is there.
- They pulse in a wave that runs away from you. The wave can keep the same pace against you however fast you drive,
  run at one speed along the road, or be off.
- Ten colours, all taken from the game's own colour table, so they follow its colour-blind settings. Each kind of
  route has its own: Route Blue on your waypoint's route and Race Pink on a mission's and a race's by default, the
  minimap's colours for them.
- When you change lanes, the first few arrows can start in front of you and lead you back onto the route.
- Where the game's own route line steps from one lane to the next, the arrows lead across over up to 40 m of road.
- Dimmer arrows show where a later part of the route passes close by, such as the other side of a divided road.
- Where the route passes over or under itself, in a multi-storey car park or on a road over the road it came along,
  the arrows stay on their own level, and the dimmer ones show only a part of the route within 2 m of your height.
- The arrows show only while you are in a vehicle, and fade out when you have stood still for 10 seconds. The time
  can be set from 2 to 30 seconds, and both can be switched off.

## Install

Route Arrows runs on [ViceHook](https://github.com/0x000NULL/vicehook). Each release on the
[Releases](https://github.com/SpysyWeeb/route-arrows/releases) page has two downloads. Take the one that fits you.

**New to mods, or no ViceHook yet:** take `RouteArrows-<version>-with-ViceHook.zip`. It holds the plugin and the
official ViceHook 0.14.0, unchanged.

1. Find the mods folder: `%LOCALAPPDATA%\larp\mods` for larp, `%LOCALAPPDATA%\victory\mods` for VIctory and its
   forks (make the `mods` folder if it is not there). For other layers, ViceHook's
   [install guide](https://github.com/0x000NULL/vicehook/blob/v0.14.0/docs/INSTALL.md) says where it is. If the
   folder already holds a `ViceHook.dll`, take the other download instead: this one would replace that file.
2. Close the game, because it loads ViceHook only when it starts. Then unzip the download into the mods folder.
3. Start the game.

**ViceHook is already there** (another mod brought it, or Kerosene, which ships its own build): take
`RouteArrows-<version>.zip`.

1. Take `RouteArrows.asi` out of it and copy it into the mods folder, beside `ViceHook.dll`. Keep the `ViceHook.dll`
   you have. Keep only one `RouteArrows.asi` there.
2. Start the game, or press **Insert** if it is running.

You can also build `RouteArrows.asi` yourself (below).

Route Arrows needs ViceHook 0.2.0 or newer. The menu reads a controller best on a ViceHook it can ask: the official
0.9.1 or newer, or the build that ships with Kerosene. On an older one it uses the buttons ViceHook passes to plugins.

A corner message says when it is ready and which key opens its menu. The arrows are on from the start: set a
waypoint and drive.

## The menu

**F11** opens and closes the menu, until you choose another key for it (Menu Key, below). Only the keyboard opens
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
first install), every row but Show Arrows and Colour starts synced, so one change sets all three kinds of route; a
settings file from an earlier version keeps its rows unsynced until you sync them.

**The About tab** shows the menu key, the plugin's version, the ViceHook it runs on, the names of its settings file
and its log, and its home page. Its first line, **Menu Key**, changes the key that opens the menu. Press Enter (or A)
on it, then the new key on the keyboard, with no Shift, Ctrl, Alt or Windows key held. Esc, Backspace or B leaves the
key as it is. The menu's own keys (Q and E among them), Shift, Ctrl, Alt, the Windows keys and ViceHook's own two
keys cannot be the menu key.

The values and the menu key are kept in `RouteArrows.ini`, beside `RouteArrows.asi`. In that file `Menu Key`, at the
top, names the key, for example `Menu Key = Home`. `Synced Settings`, also at the top, names the synced rows with
commas between, for example `Synced Settings = Draw Distance, Spacing`, or says `None`. Below them the sections
`[Waypoint]`, `[Missions]` and `[Races]` each hold one kind of route's rows; a synced row has the same value in all
three. Edit the file with the game closed, or press **Insert** after you save it. A file with the names the rows
and choices had before 0.9.2 is still read, and is written again at once with the present names; where it says
`Pulse = Matches Your Speed`, the old default, Pulse becomes Follows Music.

| Row | Choices | Default |
|---|---|---|
| Show Arrows | on, off | on |
| Colour | Route Blue, White, Yellow, Orange, Red, Pink, Purple, Blue, Green, Race Pink | Route Blue on Waypoint, |
| | | Race Pink on Missions and Races |
| Size | 1 to 5 | 2 (about 1.4 m wide) |
| Tilt | 0 to 80 degrees | 0 (flat on the road) |
| Pulse | Off, Steady, Follows Speed, Follows Music | Follows Music |
| Draw Distance | 50 to 600 m | 200 m |
| Spacing | 3 to 10 m | 5 m |
| Lane Changes | Lead Me Back, Quick Shift, Slow Shift | Lead Me Back |
| Route Preview | Off, or within 20 to 150 m | 60 m |
| Only In A Vehicle | on, off | on |
| Fade When Stopped | Off, or after 2 to 30 s | 10 s |
| Style | Arrows, Line | Arrows |
| Opacity | 10 to 100 % | 100 % |
| Line Width | 0.05 to 0.60 m | 0.15 m |
| Swell | 0 to 10000 % | 150 % |
| Sensitivity | 25 to 200 % | 100 % |
| Beat Colours | Off, Every Wave, Every Bar, Sweep, Wave | Off |

**Line.** Style Line draws the route as one thin line instead of chevrons: each arrow is stretched along the chord to
the next one and narrowed to Line Width, so the pieces meet even in bends. A Spacing of 3 m gives the smoothest
curves. Opacity sets how strongly the arrows or the Line show.

With Pulse on Follows Music, the Line follows the music you actually hear: the plugin listens to the sound the game
puts out and finds the onsets (the bass hits) in it. Each onset widens the Line by Swell percent of its width, scaled
by how loud that hit is against the ones just before it (half to twice as much), and Sensitivity sets how readily a
hit counts. This runs only while the car's radio is on; with the radio off, or while nothing is heard, the Line
stays plain, with no swell and no colour change.

**Beat Colours** (with music heard) picks the colour from the music's tone, treble against bass within its recent
range, instead of a fixed round. Every Wave changes it at each onset, Every Bar once a bar, Sweep runs the new colour
out from the car until the whole line has it, and Wave runs it out from the car at 400 m/s and lets every piece keep
the colour it was given, so the colours of the last two beats travel up the line as bands.

**Lane Changes.** Lead Me Back: the first few arrows start in front of you and lead you onto the route, and the rest
move when the game's route does. Quick Shift: they move when the game's route moves. Slow Shift: they wait until the
route has stayed in its new lane for two seconds, then glide over. When the arrows move, they go over one after
another, the nearest first. Arrows that appear at the far end meanwhile continue the line where it still lies, and
move over with the rest.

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

Driven in the game and working: the arrows along a waypoint's route, following the road's slope, the tilt, the lane
change nudge, and a reach of 335 m. New in 0.8.0 and working: a mission's route, and a race's route to its next
checkpoint, each in its own colour; a waypoint set during a mission taking over and handing back; the arrows clearing
at a race's finish; and a mission's arrows switched off and on (0.8.0's In Missions switch, now Show Arrows on the
Missions tab).

Driven briefly with no fault, but not yet judged: the Pulse row's Follows Speed (new in 0.7.6).

Not yet tried: switching a race's arrows off during a race (Show Arrows on the Races tab).

New in 0.9.0, driven in the game and working: the plugin on its own, with its tabbed menu (opened from the keyboard,
used with the keyboard and with a controller); the arrows along a waypoint's route with the Waypoint tab's values, and
their colour changed while they were out; the menu key changed in the menu; and `RouteArrows.ini`. New in 0.9.0 and
not yet tried in the game: a mission's and a race's route with their own tabs' values, and one kind's arrows switched
off. Until 0.8.0 everything was driven as a Kerosene add-on. The mouse does nothing in the menu, and VISE is not
supported.

New in 0.9.1: an arrow laid where the road has not loaded yet takes its height and slope from the arrows next to it,
rather than floating level above the road (driven once, on flat roads). Driven with no fault, but not yet judged:
while the arrows move over for a lane change, new arrows at the far end continue the line where it still lies, so
that none appears beside its end. Not yet tried in the game: the arrows leading across where the game's route line
steps from one lane to the next; and the arrows staying on their own level where the route passes over or under
itself.

Also new in 0.9.1: the plugin no longer asks Windows about the game's memory before its reads on every frame. It
checks each part of that memory once and keeps the answer. Those questions are the likely cause of the large loss of
frame rate a user on Windows reported. The change was driven with no fault, but not yet on Windows, so whether it
ends that loss is not known. The log now says how often the plugin asked and how long that took.

New in 0.9.2 and driven for an hour and a half with no fault: the arrows ease into a slide and out of it, instead of
starting at full speed and stopping dead; the arrows in front of the car follow Lead Me Back's line every frame,
instead of in small hops; and after a stretch in which the game did not run the plugin at all (a pause can be one),
the arrows are no longer given up and laid again. The log now names the build, says why arrows were given up, and says
how far a chevron set down on the road found later moved, and how far from the car it lay.

Also new in 0.9.2, driven in the game and working: every arrow and dimmer arrow fades in when it is laid, instead of
appearing at once; the Pulse row's new choice, Follows Music, sends the wave out on the beat of the radio's songs,
100 m from one front to the next; a row of the menu can be synced with Enter or A, so that it keeps one value for all
three kinds of route, and shows the link sign; and a first install starts with every row but Show Arrows and Colour
synced, and with Pulse on Follows Music.

Driven with no fault, but not yet judged one by one: the dimmer arrows lie as far apart as the arrows where their 26
can cover the distance they show over, and pulse in the same wave; Route Preview and Fade When Stopped take values, how
near and after how long, instead of only on and off (driven at the values they start with). When the car backs up,
arrows are laid again in front of it, and the far end of the line comes back with it; a Draw Distance set lower now
takes the arrows beyond it off at once, instead of leaving them until you pass them. Backing round a hairpin, the
arrows beyond the bend can still go once you have backed past them. At a Draw Distance and Spacing that use nearly all
70 arrows, few dimmer arrows can be laid, as before.

When the car jumps, the arrows no longer fade out and come again: its place on the route is no longer taken from a far
part of the route at the car's height, and a route the game changes while the car is in the air is waited out. Driven
in two races with many jumps. In the longer one, of nine minutes, the arrows still went away for a moment about once
a minute: the game puts another route in the race's place for about a second, on the ground too, and that is not
waited out yet. In the shorter one, driven later, they stayed throughout.

Not yet tried in the game: Follows Music's wave going back to Follows Speed's own after eight seconds without music;
and a settings file with the names of an earlier version read and written again with the present ones.

Also in 0.9.2, rows and choices have clearer names: Distance is now Draw Distance, Nearby Route Hints is Route
Preview, Pulse's Matches Your Speed and Constant are Follows Speed and Steady, Lane Changes' Nudge Me Over, Follow
The Route and Calm are Lead Me Back, Quick Shift and Slow Shift, and the colours Route and Race pink are Route Blue
and Race Pink. A settings file with the old names is still read and is written again with the new ones, and Pulse
now follows the music by default: a file that still says Matches Your Speed, the old default, is switched to Follows
Music once.

0.9.0 was driven on the official ViceHook 0.14.0, the one in the with-ViceHook download. Everything before it was
driven on the ViceHook build that ships with Kerosene 0.12.1.

The arrows follow only a route the game has planned, the line the minimap draws. Some missions mark where to go with
a marker on the minimap and plan no route to it; there are no arrows then, until you set a waypoint or the mission
plans a route.

Beyond about 200 m the game often has no road loaded yet. Arrows placed there take their height and slope from the
arrows next to them that found the road, and are set down on the road once it has loaded. With no such arrow they
lie level, a little above the route's height.

## What it touches

- It reads the game's GPS routes (your waypoint's, a mission's and a race's) from the game's memory, and asks the game
  for your character, the vehicle you are in, where it is, whether it is in the air, the size of its model (once per
  vehicle), the frame time (to notice a pause) and the ground's height and slope under each arrow. It also reads the
  game's icon slots, its table of icon types and its colour table. Only while Pulse is Follows Music (the default), it
  reads the beat of the music from the game's memory, and asks the game for its number of radio stations, to check
  that what it reads is the radio's.
- Only while Pulse is Follows Music and Style is Line or Beat Colours is not Off, and only while the car's radio is on
  (the game's `_GET_ENTITY_RADIO_IS_ON`), it listens to the default sound output (WASAPI loopback) to find the
  music's onsets. Nothing is recorded or kept: each packet is mixed to one channel, measured and dropped. Under Wine
  the loopback is the monitor of the PulseAudio/PipeWire output, so other sound playing there is heard too.
- It creates, pulses, fades and removes arrows through the game's own icon functions, and moves an arrow by writing its
  position into the icon the game made for it. Those functions and the route sit at fixed addresses, which is why it
  works with one build only. Before it starts it checks the game's build number, and before it calls the game's icon
  functions it checks that the bytes it expects are at their addresses.
- It changes the colours of a spare arrow type that the game was not seen to use, and the small backward kick that
  type gives an arrow at each pulse (set to 0, as the race's own arrows have it), and puts both back when it is
  switched off or unloaded.
- When a plugin reload (Insert) unloads it without switching it off, it hides its arrows where they lie by setting
  their strength to 0, and its next start removes them.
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

The build is a cross-build on Linux: `./build.sh` first runs the tests of the plugin's logic natively
(`test_core.cpp`, about 60 million checks), then builds `build/RouteArrows.asi` with clang-cl and lld-link.

It needs LLVM, the ViceHook SDK (its headers and `ViceHook.def`; the copy in a checkout of
[Kerosene](https://github.com/ACDevkit/Kerosene), under `sdk/vicehook`, is the one it is built with), and an MSVC
sysroot in the layout clang-cl's `-winsysroot` takes. The top of `build.sh` says how to tell it where they are.

`build.sh` does not run while a wineserver is running, so that it does not compete with a running game. Set
`BUILD_WHILE_GAME_RUNS=1` in the environment to build anyway.

A build on Windows with Visual Studio has not been tried.

`python3 -I package.py` packs a release from the build: `RouteArrows-<version>.zip`,
`RouteArrows-<version>-with-ViceHook.zip` and `SHA256SUMS.txt`, in `build/release-<version>/`. For the zip with
ViceHook it downloads one fixed ViceHook release, named at the top of `package.py`, into `build/vicehook/`, and uses
it only when its SHA-256 is the one written there. It needs only Python 3.

| File | What it holds |
|---|---|
| `route_probe.cpp` | The plugin: the game calls, the tick, the settings' setters |
| `probe_core.h` | The logic, free of game calls: the line ahead, placing, sliding and fading arrows, the nudge, the wave |
| `icons.inc` | The game's icon system as the plugin uses it |
| `solo.inc` | Its side on ViceHook: the script, the menu, the keyboard and the controller, `RouteArrows.ini` |
| `solo_core.h` | The logic of the menu and the settings, free of Windows and game calls: the rows, the ini, the menu key, the controller's buttons |
| `test_core.cpp` | Tests of `probe_core.h` and `solo_core.h` |
| `package.py` | The release's two zips, with and without ViceHook, and their checksums |

## Credits

- [ViceHook](https://github.com/0x000NULL/vicehook) and its SDK. The with-ViceHook download carries its official
  `ViceHook.dll`, unchanged.
- [Kerosene](https://github.com/ACDevkit/Kerosene). Route Arrows began as a Kerosene add-on, and it is built with
  the copy of the ViceHook SDK that ships with Kerosene. The place and size of its menu, its guard against faults
  and its way of reading a controller follow Kerosene's source.
- [gta6-gps-hud](https://github.com/garuspl/gta6-gps-hud), a standalone plugin with the same aim. The tilt and taking
  the road's slope from the ground call were its ideas, and so was following, in a race, the route that starts nearest
  the car. No code was taken from it.

## Licence

MIT. See [LICENSE](LICENSE).

The third-party material that the built file contains or was made with is listed, with its licences, in
[THIRD-PARTY-NOTICES.txt](THIRD-PARTY-NOTICES.txt). The `ViceHook.dll` of the with-ViceHook download comes with
ViceHook's own `LICENSE` and `NOTICE.md` beside it, as `ViceHook-LICENSE.txt` and `ViceHook-NOTICE.md`.
