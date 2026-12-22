# WebBurner / M5Burner upload guide

Follow this list from the top. Do not upload `voice.pak`, `O-NAV-Sync.bin`, or `O-NAV.bin` to WebBurner. Those files stay on the GitHub release page so users can download them.

## 1. Download these files to your computer

| File | Link | Use |
|---|---|---|
| `O-NAV-merged.bin` | https://github.com/1Captain101/pocketpilot/releases/download/v1.0.0/O-NAV-merged.bin | Upload as the firmware package. |
| `m5burner-cover.png` | https://github.com/1Captain101/pocketpilot/releases/download/v1.0.0/m5burner-cover.png | Upload as the cover image, if the form has a cover field. 1600×900, 145 KB. |

Cover preview: https://github.com/1Captain101/pocketpilot/blob/main/docs/m5burner-cover.png

## 2. Open the upload form

1. Go to https://burner.m5stack.com and log in.
2. Open your account menu, then **Developer → Upload firmware**.

## 3. Fill every field

**Firmware name**
```
O-NAVIGATION PocketPilot — Offline GPS for Cardputer ADV
```

**Category**
Pick **Navigation & Tracking** only.

**Supported devices**
Pick **Cardputer-Adv** only. Do not pick the original Cardputer.

**Firmware description** (use Markdown mode; replace any existing text with this one copy)
```markdown
O-NAVIGATION — PocketPilot turns an M5Stack Cardputer ADV into a complete offline GPS navigator. No phone, no mobile data, no cloud.

- Offline street maps with zoom Z2–Z19 on the SD card
- Offline place search, Near me, Home, Work, saved places, and recents
- Walking, cycling, and driving modes
- Spoken turn-by-turn prompts and hands-free pocket use
- Auto-sleep, dim wake before a manoeuvre, and pocket double-tap to repeat the prompt
- Companion O-NAV-Sync app downloads map tiles, places, and roads over WiFi to the same SD card

**Hardware:** M5Stack Cardputer ADV with the Cap LoRa-1262 GNSS cap, a FAT32 microSD card, and a 2.4 GHz WiFi network for the Sync download step.

**Extra files:** This download is the main O-NAV app only. Download `O-NAV-Sync.bin` and `voice.pak` from the [release page](https://github.com/1Captain101/pocketpilot/releases/tag/v1.0.0).

**First start:**
1. Copy `voice.pak` to `/map/voice.pak` on the SD card.
2. Install and run O-NAV-Sync. Download map tiles, places, and roads for your area.
3. Install and run O-NAV. Go outside, wait for a GPS fix, and pick a place.

Map data is not included. O-NAV-Sync downloads only the area you choose. O-NAV does not need WiFi after that. Open source under the MIT licence.
```

**Version**
```
v1.0.0
```

**Project Link**
```
https://github.com/1Captain101/pocketpilot
```

**Version description**
```
First public release: offline street maps Z2–Z19, place search, routing, walk/cycle/drive modes, spoken prompts, and the O-NAV-Sync map downloader.
```

**Firmware package**
Click **Choose** and select `O-NAV-merged.bin`. If the form asks for a flash address or offset, use `0x0`.

**Cover**
If the form has a cover field, upload `m5burner-cover.png`. If it does not, skip it.

**Visibility**
Pick **Public**. This needs review by M5Stack.

Then click **Upload**. The entry will show **Pending** until M5Stack approves it.

## 4. After upload

Send the entry link to the project owner. When it is live, check LauncherHub:

```
curl "https://api.launcherhub.net/firmwares?category=cardputer&q=O-NAV"
```

WebBurner entries do not always appear in LauncherHub by themselves. If O-NAV is missing after 24 hours, open an issue at https://github.com/bmorcelli/Launcher/issues with this text:

```
Title: Add O-NAVIGATION PocketPilot to LauncherHub OTA catalog (Cardputer ADV)

Project: O-NAVIGATION — PocketPilot
Repository: https://github.com/1Captain101/pocketpilot
Release: https://github.com/1Captain101/pocketpilot/releases/tag/v1.0.0
M5Burner entry: <link from burner.m5stack.com after approval>
Asset for Launcher: O-NAV.bin (app-only) / O-NAV-merged.bin (0x0 merged)
Target: M5Stack Cardputer ADV (ESP32-S3, 8 MB flash)

Please add O-NAV to the LauncherHub OTA list. It is already published on WebBurner.
```
