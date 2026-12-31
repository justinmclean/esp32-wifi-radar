# ESP32 Wi-Fi Radar

An M5Stack CoreS3 that senses people moving in a room through Wi-Fi alone: no camera, no
microphone, no motion sensor (the CoreS3 SE has none of those). It doesn't connect to
anything and needs no passwords. It uses the Wi-Fi links between itself and your own
routers and phone hotspot, and notices when a body disturbs them.

![The radar screen saying All quiet with nobody moving, and I see you! when someone walks past](docs/screens.png)

It was written with an AI coding assistant, which found that the ESP32-S3 exposes Wi-Fi
channel state information, worked out how to get a steady stream of it without connecting
to a network, and tested it on the device.

## How it works

- **Channel state information (CSI).** Wi-Fi frames (802.11g and later) start with a known
  pattern, and the receiver measures how each of the 64 sub-frequencies (sub-carriers) in
  it arrived. The ESP32-S3 hands those measurements to the program. The signal reaches the
  CoreS3 by reflecting off the walls, the furniture and the people in the room, so a
  person moving anywhere that changes those reflections makes the sub-carriers' strengths
  fluctuate.
- **Making your routers talk.** Routers mostly send beacons, and beacons go out in the old
  802.11b format at 1 Mbps, which carries no CSI: listening to the networks around you
  gave 8 usable readings in 12 seconds. So every 15 ms the CoreS3 sends each of your
  routers a small frame addressed to it (a probe request, the "are you there?" a device
  sends before joining). The router acknowledges each one straight away, and unlike a
  beacon, the acknowledgement carries CSI. No connection or password is involved.
- **Several paths.** It visits each chosen network in turn, on average 200 ms on each one's
  channel, so each router gives a separate path across the room, about 20 to 60 readings a
  second each. Every 30 seconds it shares that time out again: more to paths that give more
  readings and have responded more strongly to movement lately, and at least 100 ms a visit
  to each, so none goes blind.
- **Movement.** For each path: how much each sub-carrier's strength has varied over the
  last 2 seconds, relative to its level, averaged over the 8 sub-carriers that vary most (a
  body changes some sub-carriers far more than others, and averaging all of them diluted
  it). Each path learns its own still level for 3 seconds after it starts (keep still), and
  the screen says **I see you!** when any path goes well above it (half as much again, and
  at least 1.5 more). It only clears once every path has stayed under a lower line, halfway
  back to its still level, for a second, so a score hovering at the threshold doesn't flick
  on and off. A bar per path shows its movement against its threshold.

### How well does it work?

With the 8 busiest sub-carriers and one path (one router), sitting at a
desk: still, the score stayed at 5.2 to 5.8 against a threshold of about 8 for 40 seconds,
with no false alarms. Typing scored 8 to 14, caught most of the time, and the screen went
quiet about a second after typing stopped. The first tests below used the older average of
all sub-carriers.

First tests on a CoreS3 SE at home, with two routers and a phone hotspot:

- Each path gets about 30 to 60 readings a second.
- With nothing moving, the movement score sits steady at about 3. A hand waved between
  the CoreS3 and a phone half a metre away pushes it to 10 to 20.
- **Walking around the room shows up strongly:** on the hotspot's path the score went from
  about 2 standing still to peaks over 40 while walking.
- **Busy rooms.** Every person and phone nearby disturbs the paths, so in a crowd it will
  see movement most of the time.

### What it costs the Wi-Fi

Estimates from the frame sizes and rates, not measurements: each router gets about 20 to 35
tiny frames a second on average (13 in each 200 ms visit), a few kilobytes a second, and
well under 1% of the channel's airtime. Ten to fifteen CoreS3s in one room would use a few
per cent of a channel even if they all picked the same one. Being poked keeps a phone's Wi-Fi awake, so a hotspot's battery will
drain faster than when idle.

**Only choose networks you own.** The CoreS3 sends frames to every router you pick, many
times a second.

## Run it

Needs an M5Stack CoreS3 or CoreS3 SE and [PlatformIO](https://platformio.org). From
`firmware/`:

```bash
pio run -t upload
```

1. On the first start it lists the 2.4 GHz networks in range, strongest first. Tap your own
   (up to 4: a router, a phone hotspot) and press **Start**. It saves the choice and
   restarts into the radar.
2. Keep still for the first 3 seconds while it learns the quiet level.
3. Move between the CoreS3 and your routers and watch the bars and the "I see you!" box.

**Cal 3 s** learns the quiet level again (keep still). **Cal 30 s** takes 30 seconds and also
learns how much the quiet level wanders, then sets each path's threshold 3 standard
deviations above it (at least 1). Both use the median, so a few seconds of movement during
them barely shift the result: typing through a Cal 30 s set a threshold of 7.5, where a mean
would have given 9.5. After calibrating, the quiet level falls within seconds to any quieter
reading and rises only slowly, so a calibration spoilt by movement corrects itself once the
room is quiet. **Networks** chooses again. If none of the saved networks
are in range, the list comes back up.

Over serial (115200), `log` turns on a line every 100 ms with each path's movement,
threshold and readings (off by default, so nothing piles up when no computer is reading). `shot` sends the screen to `tools/screenshot.py`, `tap X Y` touches the screen
there, and `test` runs a cued test (keep still and walk around in turn, 10 seconds each,
shown on the screen). `cal` and `cal30` run the two calibrations.

## Licence

MIT (`LICENSE`).
