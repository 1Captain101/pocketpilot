# O-NAV — Offline GPS Map for M5Stack Cardputer ADV

**[English](#english)**

---

<a id="english"></a>

## English

O-NAV is a **fully offline** GPS map for the **M5Stack Cardputer ADV + Cap LoRa-1262**. Zoomed all the way out, it shows a 3D globe with the navigation satellites above you drawn in orbit. Zoom in and it turns into a street map. No internet needed — it works on a plane too.

### Features

- **3D globe**: satellite-imagery texture with a day/night terminator from GPS time. GPS, BeiDou, GLONASS and Galileo satellites are drawn at their real orbital altitude, with signal lines between you and each satellite.
- **Offline map**, Z2 to Z19. If a zoom level was not downloaded, the parent tile is upscaled instead: blurry, but **never blank**.
- **Live position** every second: red arrow pointing your heading, with a breadcrumb track.
- **Offline search** by English name, pinyin or airport code (e.g. `starbucks`, `JFK`, `PVG`). Results are ranked by importance and distance, and show distance and direction.
- **Home**: set a home point, always see how far away and in which direction it is, and jump back with one key.
- **Night mode**: white turns into dark grey. *Auto* switches at local sunset and sunrise.
- **Sky plot** and **info page**: signal strength, altitude, speed, heading, local time.
- **Auto screen-off**: GPS and the track keep recording while the screen is off.
- **English** firmware only.
- Tiles inside mainland China (Gaode/Google) use GCJ-02 coordinates; the firmware corrects for it automatically, so your dot lines up with the map.

### Hardware

| Part | Notes |
|---|---|
| M5Stack Cardputer ADV | ESP32-S3, TCA8418 keyboard |
| Cap LoRa-1262 | ATGM336H (AT6668) GNSS, UART on G15/G13, 115200 baud |
| microSD card | FAT32; about 300 MB for the default regions |

Without the Cap, the map, search and globe still work — just without a position fix.

### 1. Install the firmware

Download `O-NAV.bin` from the project folder:

| File | Use |
|---|---|
| `O-NAV.bin` | Main firmware, **install with M5Launcher** |
| `O-NAV-Sync.bin` | Companion WiFi sync firmware, install with M5Launcher |

**Option A: M5Launcher (recommended)**
1. Copy `O-NAV.bin` to the SD card.
2. On the Cardputer: Launcher → SD → `O-NAV.bin` → Install.

**Option B: build from source**
```
pip install platformio
pio run -e cardputer-adv-en -t upload
```

### 2. Prepare the map data (on your computer)

Map data is **not included** in this repository: the providers' terms do not allow redistributing tiles. Download it yourself, for personal offline use, with the scripts in `tools/`:

```
cd tools
pip install requests pillow pypinyin babel zhconv

python download_tiles.py --dry-run   # see how many tiles
python download_tiles.py             # English map labels
python pack_tiles.py                           # pack into a few large .pak files (recommended)
python build_places.py                         # build the offline search database
python build_geo.py                            # build places.geo for Near me
```

Your SD card should then look like this:

```
SD root/
├── O-NAV.bin                (if you install with Launcher)
└── map/
    ├── tiles/                ← put tools/map_pack/tiles/*.pak here
    │   ├── t000.pak
    │   └── ...
    ├── earth.bin             ← tools/map/earth.bin (globe texture)
    ├── gcj.txt               ← tools/map/gcj.txt (China offset areas)
    ├── places.dat            ← tools/map/places.dat (search)
    ├── places.idx            ← tools/map/places.idx (search)
    ├── places.geo            ← tools/map/places.geo (Near me list)
    └── presets.txt           ← optional: number-key presets (write it yourself)
```

`settings.txt`, `home.txt` and `last.txt` are created by the firmware.

**Presets `presets.txt`** (optional): one line per place, “key latitude longitude zoom name”. Keys 1, 2 and 4–9 can be used (3 is home, 0 is the globe). Example:

```
1 40.7829 -73.9654 15 Central Park
2 31.2304 121.4737 15 People's Square
```

**Default regions** (edit them for your own cities):

| Area | Zoom | Source |
|---|---|---|
| World | Z0–6 | Google Maps |
| Continental US / China | Z7–8 | Google / Gaode |
| Example cities: New York / Shanghai | Z9–16 | Google / Gaode |

About 10,000 tiles, roughly 100 MB. The example cities are only a demo — replace them with the places you go. All tiles come from Google Maps with English labels.

**Use your own cities**:
- Edit `LAYERS` in `tools/download_tiles.py`. Each line is `(name, source, min zoom, max zoom, (south, north, west, east))`. Each extra zoom level is about ×4 tiles. Use `amap` inside mainland China and `google` elsewhere
- Edit `REGIONS` in `tools/build_places.py`: the cities that get detailed places (shops, buildings, roads).
- Create `/map/presets.txt` on the SD card for the number-key presets (see below).

**Adding more areas later**: edit `LAYERS`, run `download_tiles.py` again (tiles you already have are skipped) and `pack_tiles.py`, then **replace** the old `.pak` files in `/map/tiles/` on the card with the new ones. The firmware reads every `.pak` in that folder.

You can also skip packing and copy `tools/map/tiles/` to `/map/tiles/` on the card as plain files (tens of thousands of small files, so copying is slow).

### 3. How to use

| Key | Action |
|---|---|
| `;` `.` `,` `/` | Pan up / down / left / right (hold to repeat) |
| `=` / `-` | Zoom in / out (fully out = 3D globe) |
| `Enter` | Back to my position (follow mode) |
| `Tab` | Pages: map → sky → info → help |
| `S` | Search (type a name/airport code, `;` `.` to select, Enter to go, Del to delete, Tab to exit) |
| `J` `J` | Set home here (GPS position when following, crosshair when panning) |
| `J` then `Del` | Delete home |
| `3` | Go home |
| `1` `2` `4`–`9` | Jump to a preset from `presets.txt` |
| `0` | Whole globe |
| `B` | Brightness |
| `N` | Night mode: day / night / auto |
| `D` | Auto sleep: 30 s / 1 min / 2 min / 5 min / never |
| `C` | Clear track and search marker |
| `H` | Help |
| `W` | Route planner / waypoints |
| `R` | Direction mode |

**Screen**
- Top bar: fix status, satellites used/in view, zoom, follow/manual, local time, battery.
- Bottom bar: coordinates, altitude, speed; once home is set: “Home X km NE”.
- Red dot/arrow = you, purple line = track, orange house = home, blue pin = search result.
- The two rings around the globe are the GPS orbit shell (≈4.2 Earth radii) and the geostationary shell (≈6.6), to scale.

**Getting a fix**: satellite signals don't go through roofs and walls. The first time, go outside or to a window with the Cap facing up, and wait 1–5 minutes. On a plane, hold it against the window.

### 4. Troubleshooting

| Symptom | Cause / fix |
|---|---|
| “NoGPS” in the top bar | No serial data. Power off and reseat the Cap. The firmware also tries other baud rates and swapped RX/TX; the info page shows the bytes received. |
| Stuck on “SEARCH” | Data is coming in but there is no fix yet. Go outside or to a window for a few minutes. Check the sky page: you need several yellow/green signal bars. |
| Grey checkerboard instead of a map | No map found. Check that `/map/tiles/*.pak` exists; the info page's SD line shows how many packs were found and any read errors. |
| Map is blurry | That zoom level was not downloaded, so the parent tile is upscaled (top-right shows “data to Zxx”). Download a larger range. |

### Data sources and licences

- Map tiles: Google Maps, Gaode (AutoNavi). Globe texture: Esri World Imagery. **Personal offline use only** — follow each provider's terms and don't publish the tiles.
- Cities: [GeoNames](https://www.geonames.org/) (CC BY 4.0). Airports: [OurAirports](https://ourairports.com/data/) (public domain). Detailed places: © [OpenStreetMap](https://www.openstreetmap.org/copyright) contributors (ODbL).
