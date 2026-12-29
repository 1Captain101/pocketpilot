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

## A look at O-NAV

<p align="center">
  <img src="docs/screen-collage.png" alt="O-NAV screens: map, turn-by-turn direction, home, and saved places" width="88%">
</p>

<p align="center"><em>Screen mockups drawn from the real O-NAV layout, labels, and colours. They are illustrations, not photographs of the device.</em></p>

### The screens

| | |
|---|---|
| ![O-NAV street map with a route and the walk heading](docs/screen-map.png) | ![O-NAV turn-by-turn direction screen: take footpath in 50 yards](docs/screen-direction.png) |
| *Street map with the route and your heading* | *Turn-by-turn direction* |
| ![O-NAV home menu: Explore, Near me, Go to](docs/screen-home.png) | ![O-NAV Saved and Recent list with Home, Work, Sync point, and recent places](docs/screen-saved.png) |
| *Home menu: three keys to the city* | *Saved places and recent trips* |

### Meet O-NAV-Sync

<p align="center">
  <img src="docs/screen-sync.png" alt="O-NAV-Sync home screen: Map tiles, Places for an area, Roads for an area, WiFi setup" width="58%">
</p>

<p align="center"><em>O-NAV-Sync home screen illustration, drawn from the real layout, not a photograph.</em></p>

O-NAV-Sync is the companion app that downloads map tiles, places, and roads over WiFi to the SD card. Read the [O-NAV-Sync beginner guide](docs/sync-guide.md) for every key and what to expect.

### Posters

Posters 6–8 put the real O-NAV screen pixels into a rendered Cardputer ADV body. Poster 9 is a real photo of the device in a dark room, with only the screen brightened.

| | |
|---|---|
| ![O-NAV map on a rendered Cardputer ADV](docs/poster-6-device-map.jpg) | ![O-NAV place search on a rendered Cardputer ADV](docs/poster-7-device-search.jpg) |
| *MOCKUP · REAL O-NAV SCREEN* — Your city. In your pocket. | *MOCKUP · REAL O-NAV SCREEN* — Where to? Just type it. |
| ![O-NAV home menu on a rendered Cardputer ADV](docs/poster-8-device-home.jpg) | ![O-NAV map on a real Cardputer ADV in a dark room](docs/poster-9-real-dark.jpg) |
| *MOCKUP · REAL O-NAV SCREEN* — Three keys. One whole city. | *REAL DEVICE · REAL SCREEN · DARK ROOM* — Out of signal. Still on route. |

---

## Why O-NAV?

- **100% offline.** No internet, no mobile data, no cloud.
- **Private by design.** Your location and trips stay on your device.
- **Hands-free audio.** Clear voice prompts for turns, path entries, forks, crossings, and reroutes.
- **Made for walkers.** Hidden footpath entrances, park forks, and short back-to-back turns get their own cues.
- **Pocket-friendly.** Auto-sleep, dim wake before a manoeuvre, and pocket double-tap to repeat.
- **One device, three modes.** Walk, Cycle, and Drive each get the right speed, timing, and prompts.
- **Both apps side by side.** Newer M5Launcher keeps O-NAV and O-NAV-Sync as separate apps, so switching to Sync for new maps takes seconds. No computer needed.
- **Open source.** Inspect it, change it, improve it, and share it.

---

## What's new in v1.1.3

- **Delete saved points from O-NAV-Sync.** The Sync place picker now lets you remove old presets and the **Map app point**. Highlight the point, press **Del** twice, and Sync removes it from `/map/presets.txt` and `/map/saved.txt` (or `/map/sync_point.txt` for the Map app point). Restart O-NAV to reload the saved list.
- **O-NAV app unchanged.** The main O-NAV firmware and `voice.pak` are the same as v1.1.2. Update `O-NAV-Sync.bin` only.

## What's new in v1.1.2

**Faster. Sharper. More accurate.** The route engine now finds the way quicker, cuts out odd detours, and reads the real streets better. Walk, Cycle and Drive all get a cleaner line and guidance that agrees with the map.

- **Faster routes that make sense.** A smarter route search finds the best way sooner, and tighter street choices remove long detours in Walk, Cycle and Drive.
- **More accurate on the ground.** The router now reads road crossings and footpath forks properly. It spots a road that truly crosses your path, ignores side-road mouths, and keeps you on the right side of the street.
- **"Take the middle footpath."** At a path fork with a path on each side, O-NAV names the middle path instead of guessing left or right.
- **Guidance that stays glued to the map.** Crossings and the turns just after them are chained together. The voice, arrow and screen agree. No wrong-side turn at a crossing.
- **Smoother walking routes.** Footways and paths are still preferred, but not at the cost of a long way round. The route stays direct and follows the way you would walk.
- **Refreshed voice pack (223 clips).** A new clip names the middle footpath, and the spoken prompts stay in step with the screen.
- **Routing fixes under the hood.** Cleaner route joins, fresh road-class data on every search, and a better class check on cleanup. Fewer strange corners, more trust in every turn.

## What's new in v1.1.1

- **Walk routes stay on pavements and footways.** Footways and paths are preferred over road centres in Walk mode.
- **Hard places still route.** When a place is hard to route, a last-resort pass tries deeper splits and looser checks, so you get a real route instead of a straight line.
- **Cleaner help screen.** The **H** help page uses two colours (keys and actions), lists **S** for search, and drops the old **G** Home shortcut because the **Go** button already routes Home.
- **Clear Sync hints when map data is missing.** "No map tiles here", "No roads", and "No places" messages now tell you to download with **O-NAV-Sync**. The `/map/tiles` startup note also points to Sync.
- **Better presets.** Save more than one preset from the map menu. Press **P** then **1**–**9** to save into a preset slot and open the same rename box as the menu. Saving a place with the same name or at the same spot updates that preset. Saved presets stay on the list: **Del** goes back, and you save over a preset to change it. Rename with **R** on **Saved & Recent**, and pick any preset as a centre in **O-NAV-Sync**.
- **Voice says the preset number.** Routes from the **Go** button now say the preset number, such as "Routing to preset 3".
- **Sync downloads:** 5 km and 10 km places now save. Sync skips areas you already have (tiles, places, roads) and says so.

## What's new in v1.1.0

- **Clearer voice prompts:** the route start says the compass heading ("Head north"). Forks, junctions, and back-to-back turns get better prompts. The next turn now comes with its distance ("Turn left, then in half a mile, turn right."). The voice pack now has 222 clips.
- **Better routes:** the router skips dead ends and pass-through loops. Large routes keep the road nodes at the start and goal when memory is tight.
- **Steadier walk dot:** the step length adjusts to your stride. The dot matches your walk path at the route start and on the map, and it holds the path near junctions.
- **More reliable Sync downloads:** road downloads now finish on large areas (no fixed 30-second cut-off, and the road builder fits in the Cardputer memory while WiFi sleeps). A plain-HTTP mirror is tried first, and a busy server gets a longer pause.
- **Search safety:** an unreadable place record is skipped and does not return a wrong place.

**Upgrading from v1.0.0:** replace `O-NAV.bin`, `O-NAV-Sync.bin`, and `/map/voice.pak` with the files from this release. Your maps on the SD card stay as they are.

---

## What it does

- **Offline street maps** with zoom levels Z2 to Z19. A missing zoom level is filled from the parent tile, so the map is never blank.
- **Offline place search** by name or airport code (IATA/ICAO).
- **Near me** list for quick nearby places, plus **Home**, **Work**, saved places, and recent trips.
- **Street routing** for short and long legs, with automatic reroute when you leave the route.
- **Voice guidance** from a compact voice pack: distance prompts, “Continue straight for 200 yards, then turn right.”, distance updates on long legs, “In 100 yards, turn right onto the footpath.”, “Turn left. Now.”, “Turn left, then turn right.”, “Turn left, then in 10 yards, make a sharp right.”, “In 100 yards, turn left, then in half a mile, turn right.”, “Keep left at the fork.”, “Cross the road.”, Cycle path prompts (“Turn right onto the footpath.”, “Follow the path to the road.”, “Continue along the footpath.”), “Off route.”, “Rerouting.”, “Back on route.”, and ETA with the time (“Estimated arrival time” then the time). “Now” prompts follow your speed. A beep marks each turn passed, before the next prompt. At the route start the voice says the compass heading (“Head north”). Shallow turns: Walk “Keep right” (or “Keep right at the fork”), Cycle and Drive “Slight right”, with the distance in the advance prompt (“In 200 yards, slight right”). Real junctions add “at the next junction”. There is no lane data, so the voice never says “Stay in the lane”.
- **Walk-friendly prompts:** path forks, park and estate path entries, road crossings, short-leg chaining, and no false turns on smooth curves.
- **Live heading and speed** from GPS plus the built-in motion sensor. Short dead reckoning bridges a brief GPS drop.
- **Sky plot and info pages** with satellites, signal strength, altitude, speed, heading, battery, and SD status.
- **Companion Sync firmware** (`O-NAV-Sync.bin`) that downloads map tiles, places, and roads over WiFi to the SD card.
- **Dark interface with a bright yellow accent.** Night mode switches automatically at sunset and sunrise.
- **English firmware.**

---

## Hardware

| Part | Needed? | Notes |
|---|---|---|
| **M5Stack Cardputer ADV** | Required | ESP32-S3, built-in keyboard, screen, speaker, IMU. |
| **M5Stack Cap LoRa-1262** | **Required for live GPS, routing, and voice guidance** | GNSS module (ATGM336H / AT6668). This is the GPS cap. O-NAV does not navigate without it. |
| **microSD card** | Required | FAT32. Map data lives here. |

**Without the Cap LoRa-1262 GNSS cap, O-NAV has no live position fix, no routing, and no voice guidance.** You can still browse the map, search places, and open saved places if the map data is on the SD card. You need the cap for turn-by-turn navigation.

---

## Before you start: install M5Launcher

**M5Launcher** is the app menu for the Cardputer. It lets you install O-NAV and O-NAV-Sync, and switch between them without a computer.

1. If your Cardputer does not have M5Launcher yet, open the Launcher web flasher: https://bmorcelli.github.io/Launcher/webflasher.html
2. Pick **Cardputer ADV** and install M5Launcher. You can also install it from WebBurner: https://burner.m5stack.com
3. Download the O-NAV files from the release page: https://github.com/1Captain101/pocketpilot/releases/latest
4. Continue with the quick start below.

**WebBurner users:** the WebBurner download (`O-NAV-merged.bin`) is a full USB flash of the main O-NAV app only. It does not include O-NAV-Sync, `voice.pak`, or maps. For the easiest setup, install M5Launcher and use `O-NAV.bin` and `O-NAV-Sync.bin` instead.

---

## Quick start for new users

There are four files. You can download all of them from the **Releases** page, or take them from `firmware/`.

| File | What it is | Put it here |
|---|---|---|
| `O-NAV.bin` | Main app. Maps, search, routing, voice guidance. | SD card (install with M5Launcher) |
| `O-NAV-Sync.bin` | Map downloader. Gets tiles, places, and roads over WiFi. | SD card (install with M5Launcher) |
| `voice.pak` | Spoken prompts. | SD card at `/map/voice.pak` |
| `O-NAV-merged.bin` | Full 0x0 image for WebBurner, M5Burner, or a full-chip flash. Not needed for M5Launcher. | USB flash (WebBurner / M5Burner) |

**WebBurner and M5Launcher OTA:** the catalog upload cover, listing text, and check steps are in [`docs/m5burner-listing.md`](docs/m5burner-listing.md).

**Install from M5Launcher OTA:** O-NAV is in the M5Launcher OTA catalog as **O-NAV PocketPilot Offline Satnav**. Open **M5Launcher → OTA**, search **O-NAV** (with the hyphen) or **PocketPilot**, and install the newest version shown. O-NAV-Sync is a separate app, listed as **O-NAV Sync WiFi Map Downloader for Pocket Pilot**. Use the SD card steps below, or search **O-NAV** in OTA.

**Map data is not included.** You download your own area straight to the SD card with **O-NAV-Sync**. You do not need a computer or Python for this. O-NAV does not download maps itself; Sync is the separate companion firmware that does that job.

**New to Sync?** Read the step-by-step beginner guide: [docs/sync-guide.md](docs/sync-guide.md). It explains every key, what to expect, and how to fix common problems.

### What you need

- An M5Stack **Cardputer ADV** with the **Cap LoRa-1262** GNSS cap.
- A microSD card formatted as **FAT32**.
- A **2.4 GHz WiFi** network with internet access, for the Sync download step.
- The four files above.

### Step 1: Put `voice.pak` on the SD card

Make a folder called `map` on the SD card. Copy `voice.pak` into it so the path is:

```
/map/voice.pak
```

You can do this from any computer with a card reader, or by putting the card in the Cardputer.

### Step 2: Install O-NAV-Sync and download your maps

Sync is a small firmware that runs on the Cardputer. It saves the map files to the same SD card.

1. Copy `O-NAV-Sync.bin` to the SD card.
2. On the Cardputer: **Launcher → SD → `O-NAV-Sync.bin` → Install**.
3. Start **O-NAV Sync**.
4. Press **4** for **WiFi setup**. Scan, pick your 2.4 GHz network, type the password, and connect.
5. Press **1** for **Map tiles**. Pick the centre: **Map app point** (the Sync point saved from the O-NAV map card), **Use my location (GPS)**, a saved preset from O-NAV, or **Type lat, lon**. To remove an old saved point from that list, highlight it and press **Del** twice. Choose a radius (1–20 km) and a max zoom (14–19). Defaults are 5 km and Z17. Press **Enter** to download.
6. Press **2** for **Places for an area**. Choose 1–10 km around your centre. This fills search and Near me.
7. Press **3** for **Roads for an area**. For walking, use **1 km** or **3 km** to get detailed streets, footpaths and park paths. **10 km** saves main roads only. Press **Enter** to download. Roads are needed for routing and voice prompts.
8. Wait for the "saved" message. Press **Enter** or **Tab** to go back.
9. Install the main firmware: put `O-NAV.bin` on the SD card, then **Launcher → SD → `O-NAV.bin` → Install**.

**Both apps stay on the device.** Newer M5Launcher can keep O-NAV and O-NAV-Sync installed side by side as separate apps. Open O-NAV for navigation, and switch back to O-NAV-Sync whenever you want more maps. No computer and no reflashing needed. If your launcher keeps only one app at a time, just install O-NAV again after the Sync download.

That is it. The map data stays on the SD card. You can run Sync again later to add another area. You do not need Sync after the download unless you want more map data.

Sync writes the files for you:

```
/map/voice.pak                  ← you copy this once
/map/tiles/z/x/y.png            ← Map tiles (Sync)
/map/places/area_....dat/.idx   ← Search and Near me (Sync)
/map/roads/index.txt            ← Road map index (Sync)
/map/roads/<area>_hi.bin        ← Detailed streets (Sync, 1–3 km)
/map/roads/<area>_lo.bin        ← Main roads (Sync)
```

**Quick start tip:** for a city walk, start with **5 km of tiles (Z17)**, **5 km of places**, and **3 km of roads**. That is enough for local streets and footpaths. Add a larger area later if you need longer routes.

### Step 3: Build your own map on a computer (optional)

If you do not want to use WiFi on the Cardputer, you can build the same files on a computer with the scripts in `tools/`:

```
cd tools
pip install requests pillow babel
python download_tiles.py --dry-run
python download_tiles.py
python pack_tiles.py
python build_places.py
python build_geo.py
```

Then copy the results to the SD card:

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

You can also build road files from an OpenStreetMap extract with `tools/build_pack_uk.py`. The map providers' terms apply to tiles: download them for personal offline use, and do not publish the tiles.

### Step 4: Get your first fix and start a route

Satellite signals do not pass through roofs or walls. Go outside or stand at a window with the Cap facing the sky. Wait 1–5 minutes until the top bar shows a fix.

1. Press **E** to choose **Walk**, **Cycle**, or **Drive**.
2. Press **2** for **Near me**, or **3** for **Go to** and search.
3. Pick a place and press **Enter**. The route starts.
4. Press **R** for the turn-by-turn screen. Put the device in your pocket and let the voice guide you.

If the top bar says **No GPS**, check that the Cap is seated. If search is empty, run Sync again with **Places**. If routing says no road file, run Sync again with **Roads**.

---

## Hands-free walking

Put the Cardputer in a pocket or bag and let it talk to you.

- **Double-tap the device** to hear the current prompt and ETA again.
- **Auto-sleep** turns the screen off while GPS, tracking, and voice keep working.
- **Dim wake** turns the screen on at low brightness about 50 m before a manoeuvre, then sleeps again shortly after you pass it.
- **Turns ahead** are chained with the gap to the next turn: “Turn left, then in 10 yards, make a sharp right.” For a longer leg: “Turn left, then in half a mile, turn right.” Close turns (gap under 5 m) say just “then turn right”. The next turn is named up to 2 miles ahead (3 miles in Drive).
- **After a turn** the next one is announced like a car satnav: “Continue straight for 200 yards, then turn right.”
- **Each turn gets a few prompts at most**: the “Continue straight … then …” line after the last turn, one advance prompt (“In 100 yards, turn right.” in Walk; in Cycle and Drive it follows your speed, about 150–240 yd and 220–270 yd), and the action at the turn (“Turn right. Now.”, “Keep right.”). Cycle and Drive add one close prompt just before the turn. No repeated prompts every 50 yards, and **Keep left/right** only for a real shallow fork (under 45°, or 50° on a path split); tighter corners are “Turn left/right” or “Sharp left/right” from 120°, and a U-turn from 150°.
- **Short walking legs** never say a wrong distance. A turn 15 m away is just “Turn right. Now.”
- **Path entry** is announced even when the gap is straight ahead: “Take the footpath. Now.”
- **Road crossing** gets its own warning: “Cross the road.”
- **Missed turn** is reported sooner in Walk mode, then the route is recalculated.
- **Back on route** is spoken if you rejoin quickly.
- **A short beep** sounds when you pass a turn, before the next prompt, so you know it was taken.

---

## Save a place (and reuse it with Go)

The **Sync point** is both a saved place and the map download centre. It is separate from presets.

1. To save a place: pan the crosshair there (or press **F** to follow your position), press **Enter**, pick **Sync point**, and press **Enter** again.
2. The place is saved as **Sync point**. It is written to `/map/sync_point.txt` and `/map/saved.txt`.

What you can do with it:
- In **O-NAV-Sync**, choose **Map app point** as the centre for tiles, places, or roads.
- On the Cardputer from any screen (even with the screen off), press the **Go** button quickly: **1 press = route Home**, **2 presses = route Work**, **3 presses = route the first saved place**. More saved places follow in order. The Sync point counts as a saved place.
- It also appears in **Saved & Recent** (press **4**) and in **Go to** (press **3**).

To change it, save a new Sync point. The old Sync point is replaced.

### Save places as presets (more than one)

- On the map: pan the crosshair to a place, press **Enter**, pick **Save preset**, then press **Enter**. Type a name and press **Enter**, or leave it empty to keep the place name. Press **Tab** to keep the name and go back.
- Quick save: press **P**, then a digit **1**–**9**. The app saves the map point into preset slot 1–9 and opens the same rename box as the menu. Press **Enter** to keep the name, or type a new name and press **Enter**. To fill slot 2, save slot 1 first.
- A saved preset keeps its name when you save over it. If you save a place with the same name or at the same spot as another preset, the app updates that preset.
- Press **4** (Saved & Recent) to see every preset. On a preset, press **R** to rename it, and **Enter** to route there. Saved presets do not delete with **Del**; **Del** goes back. Save over a preset to change it.
- You can save up to 24 presets. They also show in **Go to** (press **3**), on the **Go** button (3 presses = first saved place, 4 presses = second saved place, and so on), and in **O-NAV-Sync** as preset places for the map centre.
- Rename a preset at any time: press **4**, pick the preset, press **R**, type the new name, press **Enter**. If you type the name of another preset, that preset is updated and the old entry is removed.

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
| `S` | Search places (Find). Enter shows the selected place on the map with a pin; it does not start a route. To route there, use Go to, Space, or Enter on a Go to / Near me result. |
| `J` `J` | Set Home. `J` then `Del` deletes it |
| `K` `K` | Set Work. `K` then `Del` deletes it |
| `E` | Travel mode: Walk / Cycle / Drive |
| `U` | Units: UK or Metric |
| `V` | Voice on / off |
| `M` | Volume up: Min, Low, Mid, High, Max |
| `L` | Volume down: one step back through the same list as `M` |
| `T` | Trail on / off |
| `I` | Route simulator on / off. Needs an active route. Moves a fake position along the route at the real speed of the mode (the same speed the ETA uses: Walk 3 mph / 5 km/h, Cycle 10 mph / 15 km/h, Drive 20 mph / 30 km/h), so prompt timing and the gaps between prompts are realistic. Top bar shows `SIM`. While on: `,` `/` skip 100 m back/forward along the route, `;` `.` skip 1 km. Press `I` again to stop and return to the real GPS position; this also clears `Start here`. On the map card, `Start here` moves the app's location to that map point: routes, Near me, search distances and guidance all start there. |
| `P` | Press `P`, then `1`–`9`: save the map point as preset slot 1–9 and open the rename box (same as **Save preset** in the map menu) |
| `B` | Brightness |
| `N` | Night mode: day / night / auto |
| `D` | Auto-sleep time |
| `C` | Clear track, search pin, and route |
| `H` | Help |
| `Del` | Back from a page or list. In a list, deletes the selected recent place. Saved presets stay; save over them to change them |
| `Tab` | Cancel / go back in a list or input box (Search, Go to, Saved, coordinate input). It does not switch main pages |
| `Go` button | Press 1: Home, 2: Work, 3 and up: saved places in order (a Sync point counts as a saved place). Works with the screen off |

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
| `firmware/` | Ready-to-flash `O-NAV.bin`, `O-NAV-Sync.bin`, merged images, and `voice.pak` |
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
