# WebBurner / M5Burner listing kit

Use this page for the WebBurner upload and for the M5Launcher catalog request.

## WebBurner form

Open https://burner.m5stack.com and log in. Go to **Developer → Upload firmware**.

| Field | Value |
|---|---|
| Name | `O-NAVIGATION PocketPilot — Offline GPS for Cardputer ADV` |
| Version | `v1.0.0` |
| Device | **Cardputer-Adv** only (not the original Cardputer) |
| Category | **Navigation & Tracking** (you can also add **Utilities**) |
| GitHub | `https://github.com/1Captain101/pocketpilot` |
| Firmware | `O-NAV-merged.bin` (0x0 merged image, 8 MB, DIO, 80 MHz) |
| Cover | `m5burner-cover.png` (1600×900) |
| Visibility | Public |
| Version notes | First public release: offline street maps Z2–Z19, place search, routing, walk/cycle/drive modes, spoken prompts, and the O-NAV-Sync map downloader. |

Release page: https://github.com/1Captain101/pocketpilot/releases/tag/v1.0.0

The merged image is only for WebBurner, M5Burner, and full-chip flashing. M5Launcher users should install `O-NAV.bin` from the release page or from OTA.

## Description

**O-NAVIGATION — PocketPilot** turns an M5Stack **Cardputer ADV** into a complete offline GPS navigator. No phone, no mobile data, no cloud.

- Offline street maps with zoom Z2–Z19 on the SD card
- Offline place search, Near me, Home, Work, saved places, and recents
- Walking, cycling, and driving modes
- Spoken turn-by-turn prompts and hands-free pocket use
- Auto-sleep, dim wake before a manoeuvre, and pocket double-tap to repeat the prompt
- Companion **O-NAV-Sync** app downloads map tiles, places, and roads over WiFi to the same SD card

**Hardware:** M5Stack Cardputer ADV with the Cap LoRa-1262 GNSS cap, a FAT32 microSD card, and a 2.4 GHz WiFi network for the Sync download step.

**Extra files:** The firmware here is the main O-NAV app only. Download `O-NAV-Sync.bin` and `voice.pak` from the release page: https://github.com/1Captain101/pocketpilot/releases/tag/v1.0.0

**First start:**
1. Copy `voice.pak` to `/map/voice.pak` on the SD card.
2. Install and run O-NAV-Sync. Download map tiles, places, and roads for your area.
3. Install and run O-NAV. Go outside, wait for a GPS fix, and pick a place.

Map data is not included. O-NAV-Sync downloads only the area you choose. O-NAV does not need WiFi after that. Open source under the MIT licence.

GitHub: https://github.com/1Captain101/pocketpilot

## After WebBurner upload

Wait for M5Stack review. Then check LauncherHub:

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
