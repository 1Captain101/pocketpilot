<p align="center">
  <img src="docs/banner.svg" alt="O-NAVIGATION — O-NAV PocketPilot — offline GPS for M5Stack Cardputer ADV" width="100%">
</p>

<p align="center">
  <a href="LICENSE"><img src="https://img.shields.io/badge/licence-MIT-ffd200?style=flat-square" alt="MIT licence"></a>
  <img src="https://img.shields.io/badge/platform-ESP32--S3-31e981?style=flat-square" alt="ESP32-S3">
  <img src="https://img.shields.io/badge/hardware-M5Stack%20Cardputer%20ADV-ffd200?style=flat-square" alt="M5Stack Cardputer ADV">
  <img src="https://img.shields.io/badge/network-100%25%20offline-31e981?style=flat-square" alt="100% offline">
</p>

<h1 align="center">O-NAVIGATION — PocketPilot</h1>

<h3 align="center">Your city in your pocket. No phone. No signal. No cloud.</h3>

**O-NAVIGATION** (short name **O-NAV**) is the firmware. **PocketPilot** is the idea: it turns an **M5Stack Cardputer ADV** into a complete, offline GPS navigator that talks you through the walk, keeps your hands free, and asks nothing of your phone or the cloud.

Maps, search, routing, and voice guidance all live on the device and its SD card. There is no account, no subscription, no data plan, and no server. It works in a park, on a plane, or anywhere the signal drops.

Walk, cycle, or drive with spoken turn-by-turn prompts in your pocket. The screen can stay off. A double-tap tells you the next turn again. When a turn is near, a dim screen wakes for a quick glance, then sleeps again.

---

## Why O-NAV?

- **100% offline.** No internet, no mobile data, no cloud.
- **Private by design.** Your location and trips stay on your device.
- **Hands-free audio.** Clear voice prompts for turns, path entries, forks, crossings, and reroutes.
- **Made for walkers.** Hidden footpath entrances, park forks, and short back-to-back turns get their own cues.
- **Pocket-friendly.** Auto-sleep, dim wake before a manoeuvre, and pocket double-tap to repeat.
- **One device, three modes.** Walk, Cycle, and Drive each get the right speed, timing, and prompts.
- **No lock-in.** Bring your own map area and build it with the included tools.
- **Open source.** Inspect it, change it, improve it, and share it.

---

## What it does

- **Offline street maps** with zoom levels Z2 to Z19. A missing zoom level is filled from the parent tile, so the map is never blank.
- **Offline place search** by English name, pinyin, or airport code.
- **Near me** list for quick nearby places, plus **Home**, **Work**, saved places, and recent trips.
- **Street routing** for short and long legs, with automatic reroute when you leave the route.
- **Voice guidance** from a compact voice pack: distance prompts, “Turn left. Now.”, “Turn left, then turn right.”, “Take the footpath.”, “Cross the road.”, “Off route.”, “Rerouting.”, “Back on route.”, and ETA.
- **Walk-friendly prompts:** path forks, park and estate path entries, road crossings, short-leg chaining, and no false turns on smooth curves.
- **Live heading and speed** from GPS plus the built-in motion sensor. Short dead reckoning bridges a brief GPS drop.
- **Sky plot and info pages** with satellites, signal strength, altitude, speed, heading, battery, and SD status.
- **Companion Sync firmware** (`O-NAV-Sync.bin`) that downloads map tiles, places, and roads over WiFi to the SD card.
- **Dark interface with a bright yellow accent.** Night mode switches automatically at sunset and sunrise.
- **English firmware.**

---

## Hardware

| Part | Notes |
|---|---|
| **M5Stack Cardputer ADV** | ESP32-S3, built-in keyboard, screen, speaker, IMU |
| **M5Stack Cap LoRa-1262** | GNSS module (ATGM336H / AT6668) |
| **microSD card** | FAT32. Map data lives here. |

Without the Cap, the map, search, and saved places still work. You just get no live position fix.

---

## Quick start

### 1. Install the firmware

Download the latest release from the **Releases** page on GitHub, or use the files in `firmware/`:

| File | Purpose |
|---|---|
| `O-NAV.bin` | Main firmware. Install with **M5Launcher**. |
| `O-NAV-Sync.bin` | Companion WiFi sync firmware. |
| `voice.pak` | Spoken prompts. Put it in `/map/` on the SD card. |

**With M5Launcher (recommended):**

1. Copy `O-NAV.bin` to the SD card.
2. On the Cardputer: **Launcher → SD → `O-NAV.bin` → Install**.
3. Start O-NAV.

### 2. Add your maps

Map tiles are **not included**, because the map providers do not allow redistributing them. Build your own personal offline map with the scripts in `tools/`:

```
cd tools
pip install requests pillow pypinyin babel zhconv
python download_tiles.py --dry-run
python download_tiles.py
python pack_tiles.py
python build_places.py
python build_geo.py
```

Then put the files on the SD card like this:

```
SD root/
├── O-NAV.bin
└── map/
    ├── voice.pak              ← spoken prompts
    ├── tiles/
    │   ├── t000.pak           ← packed map tiles
    │   └── ...
    ├── places.dat             ← offline search
    ├── places.idx
    ├── places.geo             ← Near me list
    ├── roads_hi.bin           ← detailed streets
    └── roads_lo.bin           ← major roads
```

Road files for your area can be built from an OpenStreetMap extract with `tools/build_pack_uk.py`. See that script for the file layout. The map providers' terms apply to tiles: download them yourself for personal offline use, and do not publish them.

### 3. Go outside and get a fix

Satellite signals do not pass through roofs or walls. For the first fix, go outside or stand at a window with the Cap facing the sky. Wait 1–5 minutes. Once the top bar shows a fix, pan the map and press **Space** to route to the crosshair, or press **2** for Near me / **3** for Go to.

---

## Hands-free walking

Put the Cardputer in a pocket or bag and let it talk to you.

- **Double-tap the device** to hear the current prompt and ETA again.
- **Auto-sleep** turns the screen off while GPS, tracking, and voice keep working.
- **Dim wake** turns the screen on at low brightness about 50 m before a manoeuvre, then sleeps again shortly after you pass it.
- **Close turns** are chained: “Turn left, then turn right.”
- **Short walking legs** never say a wrong distance. A turn 15 m away is just “Turn right. Now.”
- **Path entry** is announced even when the gap is straight ahead: “Take the footpath. Now.”
- **Road crossing** gets its own warning: “Cross the road.”
- **Missed turn** is reported sooner in Walk mode, then the route is recalculated.
- **Back on route** is spoken if you rejoin quickly.
- **A short beep** sounds when you pass a turn, so you know it was taken.

---

## Controls

| Key | Action |
|---|---|
| `;` `.` `,` `/` | Pan the map (hold to repeat) |
| `=` / `-` | Zoom in / out. Also returns to the map and turns direction mode off |
| `Enter` | On the map: open the place menu at the crosshair. On other pages: follow my position |
| `F` | Where I am (recentre; opens the street map from the globe) |
| `Space` | On the map, when not following: route to the map crosshair |
| `R` | Direction mode on / off (turn-by-turn screen) |
| `0` | World atlas / globe |
| `1` `2` `3` | Explore / Near me / Go to |
| `4` `5` `6` | Saved & Recent / Settings / Info |
| `S` | Search places |
| `G` | Route Home and start guidance |
| `J` `J` | Set Home. `J` then `Del` deletes it |
| `K` `K` | Set Work. `K` then `Del` deletes it |
| `E` | Travel mode: Walk / Cycle / Drive |
| `U` | Units: UK or Metric |
| `V` | Voice on / off |
| `M` | Volume |
| `T` | Trail on / off |
| `P` | Save a sync point for the Sync app |
| `B` | Brightness |
| `N` | Night mode: day / night / auto |
| `D` | Auto-sleep time |
| `C` | Clear track, search pin, and route |
| `H` | Help |
| `Del` | Back from a page or list. In a list, deletes the selected item |
| `Tab` | Cancel / go back in a list or input box (Search, Go to, Saved, coordinate input). It does not switch main pages |
| `Go` button | Press 1: Home, 2: Work, 3 and up: saved places in order. Works with the screen off |

---

## Build from source

You need PlatformIO.

```
pip install platformio
pio run -e cardputer-adv-en
pio run -e cardputer-adv-en -t upload
```

The English firmware env is `cardputer-adv-en`. The output is `.pio/build/cardputer-adv-en/firmware.bin`.

To rebuild the voice pack, see `tools/build_voice_pak.py`. It uses Piper with the `en_GB-alan-medium` voice and the existing pack as a base.

---

## Project layout

| Path | What it is |
|---|---|
| `src/` | Firmware source: map, search, routing, navigation, voice, motion, UI |
| `sync/` | Companion O-NAV-Sync firmware |
| `firmware/` | Ready-to-flash `O-NAV.bin`, `O-NAV-Sync.bin`, and `voice.pak` |
| `tools/` | Map tile, place, road, and voice pack builders |
| `lib/` | Local M5Cardputer keyboard fix |

---

## Data sources and licences

- **Map tiles:** Google Maps and Gaode (AutoNavi). **Personal offline use only.** Follow each provider's terms and do not publish the tiles.
- **Road data:** © OpenStreetMap contributors (ODbL).
- **Cities:** GeoNames (CC BY 4.0).
- **Airports:** OurAirports (public domain).
- **Detailed places:** © OpenStreetMap contributors (ODbL).
- **Firmware libraries:** M5Unified, M5GFX, IRremote, PNGdec, and the local M5Cardputer copy keep their own licences.

The O-NAV project is released under the **MIT License**. See `LICENSE`.

---

## Enjoying O-NAV?

- **Star this repository** so more Cardputer and M5Stack users can find it.
- **Share your walk, photos, and feedback** in Issues or Discussions.
- **Send a pull request** if you add a city, fix a prompt, or improve the maps.
- **Download a release** and keep your phone in your pocket.
