# WebBurner / M5Burner upload guide

Follow this list from the top. Do not upload `voice.pak`, `O-NAV-Sync.bin`, or `O-NAV.bin` to WebBurner. Those files stay on the GitHub release page so users can download them.

## 1. Files to upload

All files are in the Linux root folder `/` and on the release page.

| File | Root path | Use |
|---|---|---|
| Firmware package | `/O-NAV-merged.bin` | Upload in the **Firmware package** field. |
| Cover image | `/m5burner-cover.png` | Upload in the **Cover** field, if one is shown. 1600×900, 900 KB. Two real O-NAV screen photos (the live map, and the turn prompt) cut out and blended into a dark background. |
| Four-screen collage | `/screen-collage.png` | Upload as a gallery image, or use in the description. 1600×900, 274 KB. |
| Screen images | `/screen-map.png`, `/screen-direction.png`, `/screen-home.png`, `/screen-saved.png` | Extra gallery images if the form has room. |
| Poster | `/poster-6-device-map.jpg` | Optional gallery or promo image. A rendered Cardputer ADV body with a real O-NAV screen. Label it as a mockup. 1600×2400, 393 KB. |

Download links:
- https://github.com/1Captain101/pocketpilot/releases/download/v1.1.2/O-NAV-merged.bin
- https://github.com/1Captain101/pocketpilot/releases/download/v1.1.2/m5burner-cover.png
- https://github.com/1Captain101/pocketpilot/releases/download/v1.1.2/screen-collage.png
- https://github.com/1Captain101/pocketpilot/releases/download/v1.1.2/poster-6-device-map.jpg

## 2. Open the upload form

1. Go to https://burner.m5stack.com and log in.
2. Open your account menu, then **Developer → Upload firmware**.

## 3. Fill every field

**Firmware name**
```
ONAV PocketPilot Offline GPS for Cardputer ADV
```

Use only plain letters, numbers, and spaces. Do not use `-` or `—`. The Cardputer Launcher font shows those as broken characters.

**Category**
Pick **Navigation & Tracking** only.

**Supported devices**
Pick **Cardputer-Adv** only. Do not pick the original Cardputer.

**Firmware description** (use Markdown mode; replace any existing text with this one copy)
```markdown
O-NAVIGATION — PocketPilot turns an M5Stack Cardputer ADV into a complete offline GPS navigator that talks you through the walk. No phone, no mobile data, no cloud.

**v1.1.2 is the latest update. Faster. Sharper. More accurate.** The route engine now finds the way quicker, cuts out odd detours, and reads the real streets better. Walk, Cycle and Drive all get a cleaner line and guidance that agrees with the map.

**New and improved in v1.1.2**
- **Faster routes that make sense.** A smarter route search finds the best way sooner, and tighter street choices remove long detours in Walk, Cycle and Drive.
- **More accurate on the ground.** The router now reads road crossings and footpath forks properly. It spots a road that truly crosses your path, ignores side-road mouths, and keeps you on the right side of the street.
- **"Take the middle footpath."** At a path fork with a path on each side, O-NAV names the middle path instead of guessing left or right.
- **Guidance that stays glued to the map.** Crossings and the turns just after them are chained together. The voice, arrow and screen agree. No wrong-side turn at a crossing.
- **Smoother walking routes.** Footways and paths are still preferred, but not at the cost of a long way round. The route stays direct and follows the way you would walk.
- **Refreshed voice pack (223 clips).** A new clip names the middle footpath, and the spoken prompts stay in step with the screen.
- **Routing fixes under the hood.** Cleaner route joins, fresh road-class data on every search, and a better class check on cleanup. Fewer strange corners, more trust in every turn.

**Also included from v1.1.1**
- **Walk routes stay on pavements and footways.** Footways and paths are preferred over road centres in Walk mode, and dead-end islands at junctions no longer cause false fork prompts.
- **Hard places still route.** When a place is hard to route, a last-resort pass tries deeper splits and looser checks, so you get a real route instead of a straight line.
- **Cleaner Help screen (H):** keys and actions use two colours, **S** for search is listed, and the old **G** Home shortcut is gone because the **Go** button already routes Home.
- **Sync hints when map data is missing:** no tiles, no roads, and no places screens now say to download with **O-NAV-Sync**.
- **Better presets:** save many presets from the map menu. Press **P** then **1**–**9** to save a preset slot and open the same rename box as the menu. Saving a place with the same name or at the same spot updates that preset. Saved presets stay on the list: **Del** goes back, and you save over a preset to change it. Rename with **R** on Saved & Recent, and pick any preset as a centre in **O-NAV-Sync**.
- **Voice says the preset number.** Routes from the **Go** button now say the preset number, such as "Routing to preset 3".
- **Sync downloads:** 5 km and 10 km places now save. Sync skips tiles, places, and roads you already have and says so.

**Also included from v1.1.0**
- **All-new voice prompts (222 clips):** the route starts by saying your compass heading ("Head north"). Forks, junctions and back-to-back turns get proper wording, and the next turn comes with its distance ("Turn left, then in half a mile, turn right."). Shallow turns get "Keep right" or "Slight right". Every "Now" prompt follows your speed, and a beep marks each turn you pass. The ETA is spoken with the time ("Estimated arrival time", then the time).
- **Smarter routes:** the router skips dead ends and pass-through loops. Large city routes and long trips are handled better, even when memory is tight.
- **Steadier walk dot:** the step length learns your stride. The dot follows your walk path and holds the route at junctions instead of jumping.
- **More reliable Sync downloads:** every request has a time limit (no frozen screen), and a plain HTTP mirror is tried first.
- **Search safety:** a bad place record is skipped and can never send you to a wrong place.

**Everything O-NAV does**
- Offline street maps with zoom Z2–Z19 on the SD card. A missing zoom is filled from the parent tile, so the map is never blank.
- Offline place search, **Near me**, **Home**, **Work**, saved places, and recent trips.
- Walk, Cycle, and Drive modes, each with its own speed, timing, and prompts.
- Spoken turn-by-turn guidance: distance prompts, "Turn left. Now.", "Turn left, then turn right.", "Turn left, then in 10 yards, make a sharp right.", "In 100 yards, turn left, then in half a mile, turn right.", "Keep left at the fork.", "Cross the road.", Cycle path prompts, "Off route.", "Rerouting.", "Back on route.", and spoken ETA.
- Walk-friendly cues for footpath entries, park forks, and smooth curves (no false turns).
- Live heading and speed from GPS plus the built-in motion sensor. Short dead reckoning bridges a brief GPS drop.
- Pocket-friendly: auto-sleep, a dim screen that wakes before a manoeuvre, and double-tap to repeat the prompt.
- Sky plot and info pages: satellites, signal strength, altitude, speed, heading, battery, SD status.
- Dark interface with a bright yellow accent. Night mode changes at sunset and sunrise.
- Companion O-NAV-Sync app downloads map tiles, places, and roads over WiFi to the same SD card.

**New users:** O-NAV works best with [M5Launcher](https://bmorcelli.github.io/Launcher/webflasher.html), the Cardputer app menu. Install M5Launcher first, then install O-NAV and O-NAV-Sync from the [release page](https://github.com/1Captain101/pocketpilot/releases/latest). This WebBurner file is the main O-NAV app for direct USB flashing. It does not include O-NAV-Sync, `voice.pak`, or maps.

**Hardware:** M5Stack Cardputer ADV, the **M5Stack Cap LoRa-1262 GNSS cap (required for live GPS, routing, and voice guidance)**, a FAT32 microSD card, and a 2.4 GHz WiFi network for the Sync download step. Without the Cap LoRa-1262, the map, search, and saved places still work, but there is no live position, routing, or voice guidance. O-NAV does not navigate without the GPS cap.

**Extra files:** This download is the main O-NAV app only. Download `O-NAV-Sync.bin` and `voice.pak` from the [release page](https://github.com/1Captain101/pocketpilot/releases/latest).

**First start (with M5Launcher):**
1. Copy `voice.pak` to `/map/voice.pak` on the SD card.
2. Put `O-NAV-Sync.bin` and `O-NAV.bin` on the SD card. Install both with M5Launcher.
3. Run O-NAV-Sync. Download map tiles, places, and roads for your area.
4. Run O-NAV. Go outside, wait for a GPS fix, and pick a place.

Map data is not included. O-NAV-Sync downloads only the area you choose. O-NAV does not need WiFi after that. Open source under the MIT licence.

![O-NAV screens](https://raw.githubusercontent.com/1Captain101/pocketpilot/main/docs/screen-collage.png)
```

**Version**
```
v1.1.2
```

**Project Link**
```
https://github.com/1Captain101/pocketpilot
```

**Version description**
```
Version 1.1.2: faster, sharper, more accurate routing. Smarter crossings and footpath forks, the middle footpath called out by name, cleaner turns, smoother walking routes, and a refreshed 223-clip voice pack.
```

**Firmware package**
Click **Choose** and select `O-NAV-merged.bin`. Use `0x0` if the form asks for a flash address or offset.

**Cover**
If the form has a cover field, upload `m5burner-cover.png`. Use `screen-collage.png` for the gallery or description image.

**Visibility**
Pick **Public**. This needs review by M5Stack.

Then click **Upload**. The entry will show **Pending** until M5Stack approves it.

## 4. If an entry already exists

If an entry is already public from an earlier version, open your account menu, then **Developer → My firmware**, open the entry, and add a new version. For v1.1.3, update the **O-NAV-Sync** entry only with version `v1.1.3` and the new `O-NAV-Sync-merged.bin`. The main O-NAV entry stays at `v1.1.2`; the main O-NAV files are unchanged.

## 5. After upload

Send the entry link to the project owner. When it is live, check LauncherHub:

```
curl "https://api.launcherhub.net/firmwares?category=cardputer-adv&q=O-NAV"
```

WebBurner entries do not always appear in LauncherHub by themselves. If O-NAV is missing after 24 hours, open an issue at https://github.com/bmorcelli/Launcher/issues with this text:

```
Title: Add ONAV PocketPilot to LauncherHub OTA catalog (Cardputer ADV)

Project: O-NAVIGATION — PocketPilot
Repository: https://github.com/1Captain101/pocketpilot
Release: https://github.com/1Captain101/pocketpilot/releases/latest
M5Burner entry: <link from burner.m5stack.com after approval>
Asset for Launcher: O-NAV.bin (app-only) / O-NAV-merged.bin (0x0 merged)
Target: M5Stack Cardputer ADV (ESP32-S3, 8 MB flash)

Please add O-NAV to the LauncherHub OTA list. It is already published on WebBurner.
```

---

# O-NAV-Sync entry (upload as a second firmware)

WebBurner entries hold one app each. O-NAV-Sync is a separate app, so make a new entry for it.

## Files

| File | Root path | Download link |
|---|---|---|
| Firmware package | `/O-NAV-Sync-merged.bin` | https://github.com/1Captain101/pocketpilot/releases/download/v1.1.3/O-NAV-Sync-merged.bin |
| Cover image | `/m5burner-cover-sync.png` | https://github.com/1Captain101/pocketpilot/releases/download/v1.1.3/m5burner-cover-sync.png |

## Fields

**Firmware name**
```
ONAV Sync Map Downloader for ONAV
```

**Category:** pick **Navigation & Tracking** only.

**Supported devices:** pick **Cardputer-Adv** only.

**Firmware description** (Markdown mode)
```markdown
O-NAV-Sync is the companion app for O-NAVIGATION PocketPilot. It downloads map tiles, places, and roads over WiFi straight to the Cardputer SD card. No computer and no Python needed.

**New users:** read the [O-NAV-Sync beginner guide](https://github.com/1Captain101/pocketpilot/blob/main/docs/sync-guide.md). It shows every key and what to expect. Install [M5Launcher](https://bmorcelli.github.io/Launcher/webflasher.html) first if your Cardputer does not have it, then install O-NAV and O-NAV-Sync with M5Launcher so both apps stay side by side. This WebBurner file is a full USB flash of O-NAV-Sync only. The main O-NAV app is a separate entry. Files: [release page](https://github.com/1Captain101/pocketpilot/releases/latest).

- 2.4 GHz WiFi setup with network scan
- Choose the centre: O-NAV Sync point, GPS location, or type a latitude and longitude
- Delete saved presets and the Map app point from the area list: press **Del** twice
- Map tiles: 1–20 km radius, zoom Z14–Z19. Default: 5 km, Z17
- Places for search and Near me: 1–10 km
- Roads for routing: 1–3 km for detailed streets, 10 km for main roads
- Saves everything to `/map` on the SD card for O-NAV to use at once

**Hardware:** M5Stack Cardputer ADV, a FAT32 microSD card, and a 2.4 GHz WiFi network with internet access. The Cap LoRa-1262 GNSS cap is not needed unless you choose **Use my location (GPS)** as the map centre. You can also type coordinates or use a Sync point without the cap.

**First start:**
1. Copy `voice.pak` to `/map/voice.pak` on the SD card.
2. Install O-NAV-Sync and O-NAV with M5Launcher.
3. Run O-NAV-Sync. Press **4** for WiFi setup, then **1** Map tiles, **2** Places for an area, and **3** Roads for an area. Press **Enter** to download each one.
4. Run O-NAV. Go outside, wait for a GPS fix, and pick a place.

Map data is not included. O-NAV-Sync downloads only the area you choose. O-NAV does not need WiFi after that. Open source under the MIT licence.

*Screen illustration drawn from the real O-NAV-Sync layout, not a photograph.*

![O-NAV-Sync home screen](https://raw.githubusercontent.com/1Captain101/pocketpilot/main/docs/screen-sync.png)
```

**Version**
```
v1.1.3
```

**Project Link**
```
https://github.com/1Captain101/pocketpilot
```

**Version description**
```
Version 1.1.3: delete saved points from the Sync place list. Highlight a preset or the Map app point, then press Del twice to remove it from the SD card. The main O-NAV app is unchanged from v1.1.2.
```

**Firmware package:** choose `O-NAV-Sync-merged.bin`. Use `0x0` if it asks for an address.

**Cover:** upload `m5burner-cover-sync.png`.

**Visibility:** pick **Public**.

Then click **Upload**. It will show **Pending** until M5Stack reviews it.
