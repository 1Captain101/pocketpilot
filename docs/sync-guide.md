# O-NAV-Sync — beginner guide

O-NAV-Sync is the map downloader for **O-NAVIGATION** (O-NAV). It runs on the same M5Stack Cardputer ADV and writes map files to the same SD card. O-NAV then uses those files for the map, search, and routing.

Sync does not guide you on a route. Use O-NAV for navigation. You only need Sync to download or update map data.

## What you need

- An M5Stack **Cardputer ADV**.
- A microSD card formatted as **FAT32**.
- A **2.4 GHz WiFi** network with internet access. Sync does not use 5 GHz WiFi.
- **M5Launcher** on the Cardputer. It lets O-NAV and O-NAV-Sync stay installed together. If you do not have M5Launcher, install it first: https://bmorcelli.github.io/Launcher/webflasher.html
- The files from the release page: https://github.com/1Captain101/pocketpilot/releases/latest

The Cap LoRa-1262 GNSS cap is only needed if you choose **Use my location (GPS)** as the map centre. You can type coordinates or use a Sync point without the cap.

## Before your first download

1. Put the SD card in a computer.
2. Make a folder named `map` in the root of the SD card.
3. Copy `voice.pak` into it. The path must be `/map/voice.pak`. This file is for O-NAV voice prompts.
4. Copy `O-NAV-Sync.bin` and `O-NAV.bin` to the SD card.
5. Put the SD card back in the Cardputer.
6. Install both apps with **M5Launcher → SD**. Newer M5Launcher keeps them side by side. If your Launcher keeps only one app at a time, install O-NAV again after you finish with Sync.

If Sync starts and shows **No SD card. Insert card and restart.**, check that the card is pushed in and uses FAT32. Then power off and on.

## Step 1: Open O-NAV-Sync and connect WiFi

The home screen has four items:

| Key | Item | What it does |
|---|---|---|
| `1` | Map tiles | Downloads street map pictures for the map screen. |
| `2` | Places for an area | Downloads place names for search and Near me. |
| `3` | Roads for an area | Downloads road lines for routing. |
| `4` | WiFi setup | Finds and saves your WiFi network. |

You can also move with `;` and `.`, then press `Enter`.

1. Press `4` for **WiFi setup**.
2. Press `S` or `Enter` to scan. The scan can take up to 10 seconds.
3. Pick your WiFi network with `;` `.`, then press `Enter`.
4. Type the WiFi password. The screen shows the password as normal text. Use `Shift` for capital letters and symbols. Hold `Del` to erase. For an open network, leave it empty.
5. Press `Enter` to connect. This can take up to 25 seconds.
6. When it works, the screen shows **Connected -xx dBm**.

Sync saves the network in `/map/wifi.txt`. You do not need to type the password again next time. On the WiFi setup screen, press `T` to test the saved network.

If the password fails, check the password and make sure the network is **2.4 GHz**. If the scan finds no networks, move closer to the router and press `S` to scan again.

## Step 2: Download map tiles

1. From the home screen, press `1` for **Map tiles**.
2. Pick the centre of your map:
   - **Map app point:** the Sync point you saved in O-NAV with **Enter → Sync point**. This only appears if you have saved one.
   - **Use my location (GPS):** uses the GNSS cap. Put the Cardputer near a window or outside and wait for **GPS fix found**. Press `Enter` to use it.
   - **A preset place:** each preset you saved in O-NAV (crosshair **Enter → Save preset**, then type a name). O-NAV writes them to `/map/presets.txt`. Names follow any rename you make on the O-NAV **Saved & Recent** page. Older O-NAV builds save presets only in `/map/saved.txt`; Sync reads that too.
   - **Type lat, lon:** type latitude, press `Enter`, type longitude, press `Enter`. Use digits, `-`, and `.` only.

To delete a saved point from this list, pick the preset (or **Map app point**) with `;` and `.`, then press `Del` twice. Sync removes it from `/map/presets.txt` and `/map/saved.txt`, or deletes `/map/sync_point.txt` for the **Map app point**. Restart O-NAV after you delete a point so it reloads the saved list.

3. On **Area & zoom**, choose the size and detail:
   - `;` and `.` choose the row: **Radius** or **Max Z**.
   - `,` and `/` change the value.
   - Radius choices: **1 km, 3 km, 5 km, 10 km, 20 km**.
   - Max Z choices: **14, 15, 16, 17, 18, 19**. A higher number means more detail and more tiles.
   - The screen shows the tile count and a rough size in MB.
4. Press `Enter` to start. If the count is over 8,000 tiles, the screen shows **Large!** Press `Enter` again to confirm.
5. Keep the Cardputer on and connected. Press `Tab` to stop safely.

**Defaults and a good first choice:**
- If you choose **Map app point**, Sync sets **1 km** and **Max Z19**. You can change these in **Area & zoom**.
- For other centres, the first values are **5 km** and **Max Z17**. Sync remembers your choice until you close the app.
- For a first city walk, start with **5 km** and **Max Z17**, then add more later.

When the download ends, the result screen shows new tiles, skipped tiles, and failed tiles. Press `Enter` or `Tab` to go back to the menu. If some tiles failed, run the same download again. Sync skips tiles you already have.

Tiles are saved as `/map/tiles/<z>/<x>/<y>.png`.

## Step 3: Download places

Places fill **Near me** and search in O-NAV.

1. From the home screen, press `2` for **Places for an area**.
2. Pick the centre in the same way as for tiles.
3. Pick a radius with `,` and `/`: **1 km, 2 km, 3 km, 5 km, 10 km**.
4. Press `Enter` to download. Press `Tab` to stop.

Sync asks OpenStreetMap for data and can retry up to 3 times. It can take a few minutes. When it finishes, the screen shows the number of places and keys, and **Saved in /map/places/**. A full list saves up to 1500 places. This is not an error.

If the area is already saved (both `area_....dat` and `.idx` exist), Sync skips the WiFi download and shows **Already saved**. To fetch a larger area for the same place, delete the old area files first.

If it shows **No places found**, try a larger radius or run it again. Restart O-NAV after the download so search and Near me use the new files.

Places are saved as `/map/places/area_....dat` and `/map/places/area_....idx`. Sync also skips tiles and road files you already have, and tells you what it skipped on the result screen.

## Step 4: Download roads

Roads are needed for routing and voice turn prompts.

Sync writes a temporary OpenStreetMap file to `/map` during the road download. Keep about 30 MB of free SD space for a 10 km road download.

1. From the home screen, press `3` for **Roads for an area**.
2. Pick the centre in the same way as for tiles.
3. Pick a radius with `,` and `/`:
   - **1 km** or **3 km**: detailed streets, footpaths and park paths, plus main roads. Best for walking.
   - **10 km**: main roads only (motorways and A roads). Good for longer trips, but not local footpaths. This download is large (about 16 MB) and can take a few minutes.
4. Press `Enter` to download. Press `Tab` to stop.

When it finishes, the screen shows the number of nodes and roads, and **Saved in /map/roads/**. Restart O-NAV before you start a route.

Roads are saved as `/map/roads/index.txt` and `/map/roads/<area>_hi.bin` and `<area>_lo.bin`.

## What to expect

- **Time:** a small area can take a minute or two. A large area or a high zoom level can take much longer. Watch the progress screen and keep the Cardputer on charge for big downloads.
- **WiFi:** use 2.4 GHz WiFi with internet access. Places and roads come from OpenStreetMap. Normal map tiles need the tile provider to be reachable.
- **Restart O-NAV:** restart O-NAV after Sync finishes so it loads the new places and roads. Open the map again to see new tiles.
- **No map data is included.** Sync downloads only the area you choose. O-NAV does not need WiFi after the download.
- **Keep both apps:** with newer M5Launcher you can switch between O-NAV and O-NAV-Sync at any time. Open Sync when you want more maps. Open O-NAV to navigate.
- **Voice:** `voice.pak` must be at `/map/voice.pak` for spoken prompts. Sync does not download `voice.pak`.

## Quick checks

| Problem | What to do |
|---|---|
| `No SD card. Insert card and restart.` | Push the FAT32 card in fully. Power off and on. |
| `No networks found` | Use 2.4 GHz WiFi. Move closer. Press `S` to scan again. |
| `Failed. Check password.` | Type the password again. Check that the network is 2.4 GHz. Hold `Del` to erase. |
| `WiFi failed` | Press `4`, then `T` to test the saved network. Pick the network again if needed. |
| `Large!` on tiles | This is more than 8,000 tiles. Press `Enter` again to start, or pick a smaller radius or lower Max Z. |
| Some tiles failed | Run the same tile download again. Sync skips tiles you already have. |
| Search is empty in O-NAV | Run Sync with **Places**, then restart O-NAV. |
| No route in O-NAV | Run Sync with **Roads** (1 km or 3 km for walking), then restart O-NAV. |
| No voice in O-NAV | Check that `/map/voice.pak` exists and press `V` in O-NAV. |

## SD card layout after Sync

```
/map/
├── voice.pak                    ← you copy this once
├── wifi.txt                     ← Sync saves your WiFi
├── tiles/z/x/y.png              ← Sync: map tiles
├── places/area_....dat          ← Sync: place names
├── places/area_....idx          ← Sync: place index
├── roads/index.txt              ← Sync: road index
├── roads/<area>_hi.bin          ← Sync: detailed streets
└── roads/<area>_lo.bin          ← Sync: main roads
```

## Data credits

Places and road data come from © OpenStreetMap contributors (ODbL). Map tiles come from the providers used by O-NAV and are for personal offline use only. Follow each provider's terms. The O-NAV project is open source under the MIT Licence.
