#!/usr/bin/env python3
"""O-NAV posters v2: device composites with real O-NAV screens.

Screen pixels come from real device photos in /home/obot101ai/IMG_*.JPG
(perspective-corrected). The device body is a rendered image in
tools/assets/cardputer-device.jpg, not a real device photo, so the posters
say MOCKUP for the body and REAL O-NAV SCREEN for the display.

Output: /home/obot101ai/posters/poster-6..9-*.png (1600 x 2400)
Requires: pillow
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from PIL import Image, ImageDraw, ImageFilter, ImageOps, ImageEnhance, ImageChops

import make_posters as base
from make_posters import (
    W, H, M, YELLOW, GREEN, CYAN, ORANGE, MINT, WHITE, SOFT, MUTED, DIM,
    F_BOLD, F_REG, F_MONO, text_w, draw_track, fit_font, blend, rrect, pill,
    rounded_mask, make_background, footer, top_pill, brand_row, title_mixed,
    caption_chip,
)

PHOTO_DIR = "/home/obot101ai"
ASSET_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "assets")
OUT_DIR = "/home/obot101ai/posters"
DEVICE = os.path.join(ASSET_DIR, "cardputer-device.jpg")

# Real screen corners in each photo (top-left, top-right, bottom-right, bottom-left)
SCREENS = {
    "map": (2765, [(2062, 1386), (4034, 1390), (4018, 2554), (2046, 2534)]),
    "search": (2769, [(2214, 1202), (4150, 1202), (4134, 2334), (2202, 2326)]),
    "home": (2768, [(2174, 1950), (3918, 1958), (3826, 2818), (2262, 2830)]),
    "route": (2763, [(2302, 1626), (4218, 1622), (4206, 2742), (2294, 2742)]),
}

# Device crop and screen glass in the rendered device image (pixels).
DEV_BOX = (252, 92, 928, 794)
RECESS = (354, 178, 827, 470)


# ---------------------------------------------------------------- real screens
def extract_screen(key, out_w=1200, inset=1.018, gamma=0.50):
    """Perspective-correct the real screen from the photo and grade it."""
    idx, q = SCREENS[key]
    im = Image.open(os.path.join(PHOTO_DIR, f"IMG_{idx}.JPG")).convert("RGB")
    cx = sum(p[0] for p in q) / 4.0
    cy = sum(p[1] for p in q) / 4.0
    q = [(cx + (x - cx) * inset, cy + (y - cy) * inset) for x, y in q]
    out_h = int(round(out_w * 135 / 240))
    tl, tr, br, bl = q
    data = (tl[0], tl[1], bl[0], bl[1], br[0], br[1], tr[0], tr[1])
    scr = im.transform((out_w, out_h), Image.QUAD, data=data, resample=Image.BICUBIC)
    lut = [int(((v / 255.0) ** gamma) * 255) for v in range(256)]
    scr = scr.point(lut * 3)
    scr = ImageOps.autocontrast(scr, cutoff=(0.5, 1.0))
    scr = ImageEnhance.Color(scr).enhance(1.10)
    scr = ImageEnhance.Contrast(scr).enhance(1.04)
    scr = scr.filter(ImageFilter.UnsharpMask(radius=2, percent=70, threshold=1))
    return scr


# ---------------------------------------------------------------- device tile
def device_tile(screen, dark_keys=0.68, bloom=0.55):
    """Rendered device body with the real screen placed in its glass, cut out."""
    dev = Image.open(DEVICE).convert("RGB")
    box = DEV_BOX
    tile = dev.crop(box)
    tw, th = tile.size

    # Cut the device out of its studio background. The background is blue
    # (b - r around 40) and the device body is near black; the lit rim is
    # bright. Keep device and rim pixels, then close small gaps.
    src = tile.load()
    am = Image.new("L", tile.size, 0)
    ap = am.load()
    for y in range(th):
        for x in range(tw):
            r, g, b = src[x, y]
            l = (r + g + b) / 3.0
            if (b - r < 27) or l > 62:
                ap[x, y] = 255
    am = am.filter(ImageFilter.MaxFilter(5)).filter(ImageFilter.MinFilter(3))
    am = am.filter(ImageFilter.GaussianBlur(2.2))

    # Quiet the tiny key labels: dim the keyboard a little.
    if dark_keys < 1.0:
        km = Image.new("L", tile.size, 0)
        ktop = RECESS[3] - box[1] + 30
        ImageDraw.Draw(km).rectangle((0, ktop, tw, th), fill=255)
        km = km.filter(ImageFilter.GaussianBlur(16))
        tile = Image.composite(ImageEnhance.Brightness(tile).enhance(dark_keys), tile, km)

    rec = (RECESS[0] - box[0], RECESS[1] - box[1], RECESS[2] - box[0], RECESS[3] - box[1])
    rw, rh = rec[2] - rec[0], rec[3] - rec[1]

    # Black glass in the bezel.
    ov = Image.new("RGBA", tile.size, (0, 0, 0, 0))
    ImageDraw.Draw(ov).rounded_rectangle(rec, radius=9, fill=(3, 5, 8, 255))
    tile = Image.alpha_composite(tile.convert("RGBA"), ov)

    # Fit the 16:9 screen inside the glass, centred.
    sw, sh = screen.size
    sc = min(rw / sw, rh / sh)
    nw, nh = int(round(sw * sc)), int(round(sh * sc))
    scr = screen.resize((nw, nh), Image.LANCZOS)
    px, py = rec[0] + (rw - nw) // 2, rec[1] + (rh - nh) // 2
    mask = rounded_mask((nw, nh), 5, ss=2).filter(ImageFilter.GaussianBlur(1.2))
    layer = Image.new("RGBA", tile.size, (0, 0, 0, 0))
    layer.paste(scr, (px, py), mask)
    tile = Image.alpha_composite(tile, layer)

    # Light spill: the lit screen softly brightens the bezel and keys.
    if bloom > 0:
        gl = Image.new("RGB", tile.size, (0, 0, 0))
        gl.paste(scr, (px, py))
        g1 = gl.filter(ImageFilter.GaussianBlur(22))
        g2 = gl.filter(ImageFilter.GaussianBlur(70))
        gl = ImageChops.add(ImageEnhance.Brightness(g1).enhance(bloom * 0.55),
                            ImageEnhance.Brightness(g2).enhance(bloom * 0.75))
        rgb = ImageChops.screen(tile.convert("RGB"), gl)
        tile = rgb.convert("RGBA")

    tile.putalpha(am)
    return tile


def real_dark_photo(idx, box, gamma=0.44):
    """A real photo of the device in a dark room. Only the lit screen is
    brightened; the dark room around it stays dark, so it melts into the poster."""
    raw = Image.open(os.path.join(PHOTO_DIR, f"IMG_{idx}.JPG")).convert("RGB").crop(box)
    # Crush the dark room to black (the sensor noise goes with it).
    raw = raw.point(lambda v: 0 if v < 9 else v)
    lut = [int(((v / 255.0) ** gamma) * 255) for v in range(256)]
    boosted = raw.point(lut * 3)
    boosted = ImageOps.autocontrast(boosted, cutoff=(1, 2))
    boosted = ImageEnhance.Color(boosted).enhance(1.10)
    boosted = ImageEnhance.Brightness(boosted).enhance(0.92)
    boosted = boosted.filter(ImageFilter.UnsharpMask(radius=2, percent=55, threshold=2))
    # Brighten only the screen area: a soft mask from the raw light.
    g = raw.convert("L").point(lambda v: 0 if v < 20 else (255 if v > 80 else int((v - 20) * 255 / 60)))
    g = g.filter(ImageFilter.GaussianBlur(30))
    im = Image.composite(boosted, raw, g)
    return im


def draw_sub(base_img, xy, text, fill, start=42, max_w=None):
    """Draw one sub-headline line, shrunk to fit if needed."""
    f, _ = fit_font(text, F_REG, max_w or (W - 2 * M), start, min_size=24)
    ImageDraw.Draw(base_img).text(xy, text, font=f, fill=fill)


def place_tile(base_img, tile, pos, height, glow, shadow=True):
    w = int(round(tile.size[0] * height / tile.size[1]))
    t = tile.resize((w, height), Image.LANCZOS)
    base.paste_card(base_img, t, pos, shadow=shadow, glow=glow)
    return (w, height)


def feature_pills(base_img, items, y, fnt_size=25, x0=M, bottom=W - M):
    fnt = F_MONO(fnt_size)
    x = x0
    for text in items:
        w = int(text_w(fnt, text, 2.2) + 52)
        if x + w > bottom:
            x = x0
            y += 18 + fnt_size + 34
        box = pill(base_img, (x, y), text, fnt, SOFT + (255,), (255, 255, 255, 14),
                   pad_x=26, pad_y=16, outline=(255, 255, 255, 46), tracking=2.2)
        x = box[2] + 18
    return y


def github_band(base_img, label="Get it free on GitHub"):
    band_y = H - 112 - 40 - 148
    rrect(base_img, (M, band_y, W - M, band_y + 148), 30, fill=YELLOW + (255,))
    d = ImageDraw.Draw(base_img)
    d.text((M + 40, band_y + 30), label, font=F_BOLD(46), fill=(10, 14, 19))
    url = "github.com/1Captain101/pocketpilot"
    f_url, _ = fit_font(url, F_MONO, W - 2 * M - 80, 36, min_size=20)
    d.text((M + 40, band_y + 96), url, font=f_url, fill=(10, 14, 19))


def mockup_caption(base_img, xy, text="MOCKUP · REAL O-NAV SCREEN"):
    draw_track(ImageDraw.Draw(base_img), xy, text, F_MONO(20), MUTED, tracking=2.2, anchor="r")


# ---------------------------------------------------------------- posters
def poster_device_map(screens):
    base_img = make_background([
        (1400, 150, 780, 560, YELLOW, 0.20),
        (170, 2300, 760, 580, GREEN, 0.16),
        (1480, 2200, 560, 460, CYAN, 0.10),
    ])
    top_pill(base_img)
    brand_row(base_img, 92)

    tile = device_tile(screens["map"])
    th = 1120
    tw = int(round(tile.size[0] * th / tile.size[1]))
    px, py = (W - tw) // 2, 170
    place_tile(base_img, tile, (px, py), th, glow=(YELLOW, 0.18, 70, 8))
    mockup_caption(base_img, (W - M, py + th - 10))

    d = ImageDraw.Draw(base_img)
    hy = py + th + 50
    tsize = title_mixed(d, (M - 4, hy), [("Your city. ", WHITE), ("In your pocket.", YELLOW)],
                        F_BOLD, W - 2 * M, 104, tracking=-2)
    sy = hy + tsize + 34
    draw_sub(base_img, (M, sy), "No phone. No signal. No cloud.", SOFT, 52)
    draw_sub(base_img, (M, sy + 72), "Offline maps and turn-by-turn voice on a pocket keypad.", MUTED, 40)
    feature_pills(base_img, ["VOICE-GUIDED", "HANDS-FREE", "WALK · BIKE", "DRIVE", "OFFLINE MAPS"],
                  sy + 72 + 84)
    github_band(base_img)
    footer(base_img, H - 112)
    return base_img


def poster_device_search(screens):
    base_img = make_background([
        (170, 160, 740, 560, CYAN, 0.17),
        (1430, 2280, 780, 600, YELLOW, 0.17),
    ])
    top_pill(base_img)
    brand_row(base_img, 92)

    tile = device_tile(screens["search"])
    th = 1000
    tw = int(round(tile.size[0] * th / tile.size[1]))
    px, py = (W - tw) // 2, 150
    place_tile(base_img, tile, (px, py), th, glow=(CYAN, 0.16, 70, 8))
    mockup_caption(base_img, (W - M, py + th - 4))

    d = ImageDraw.Draw(base_img)
    hy = py + th + 40
    d.text((M - 4, hy), "Where to?", font=F_BOLD(124), fill=WHITE)
    d.text((M - 4, hy + 140), "Just type it.", font=F_BOLD(124), fill=YELLOW)
    sy = hy + 140 + 160
    draw_sub(base_img, (M, sy), "Search places on the device. Pick a result. O-NAV builds the route.", SOFT, 42)
    draw_sub(base_img, (M, sy + 60), "A landmark, a saved place or a pin on the map. No account, no cloud.", MUTED, 42)
    feature_pills(base_img, ["OFFLINE SEARCH", "WALK · BIKE · DRIVE", "VOICE-GUIDED", "OPEN SOURCE · MIT"],
                  sy + 60 + 86)
    github_band(base_img)
    footer(base_img, H - 112)
    return base_img


def poster_device_home(screens):
    base_img = make_background([
        (1420, 170, 760, 560, GREEN, 0.17),
        (170, 2290, 780, 600, YELLOW, 0.16),
        (1100, 1500, 700, 500, CYAN, 0.08),
    ])
    top_pill(base_img)
    brand_row(base_img, 92)

    tile = device_tile(screens["home"])
    th = 1020
    tw = int(round(tile.size[0] * th / tile.size[1]))
    px, py = (W - tw) // 2, 150
    place_tile(base_img, tile, (px, py), th, glow=(GREEN, 0.16, 70, 8))
    mockup_caption(base_img, (W - M, py + th - 4))

    d = ImageDraw.Draw(base_img)
    hy = py + th + 40
    d.text((M - 4, hy), "Three keys.", font=F_BOLD(124), fill=WHITE)
    d.text((M - 4, hy + 140), "One whole city.", font=F_BOLD(124), fill=YELLOW)
    sy = hy + 140 + 160
    draw_sub(base_img, (M, sy), "Explore the map. Find places near you. Go to any address.", SOFT, 42)
    draw_sub(base_img, (M, sy + 60), "Big keys, a bright screen and a voice in your pocket.", MUTED, 42)
    feature_pills(base_img, ["NO TOUCHSCREEN", "HANDS-FREE", "WALK · BIKE · DRIVE", "OFFLINE MAPS"],
                  sy + 60 + 86)
    github_band(base_img)
    footer(base_img, H - 112)
    return base_img


def poster_real_dark(screens):
    base_img = make_background([
        (1400, 170, 760, 560, YELLOW, 0.18),
        (170, 2300, 760, 580, GREEN, 0.16),
        (1500, 2160, 560, 460, CYAN, 0.10),
    ])
    top_pill(base_img)
    brand_row(base_img, 92)

    # Real photo IMG_2765: map screen in a dark room, no card frame. The photo
    # is added in screen mode, so its dark room adds no rectangle: only the
    # lit screen shows, with a soft glow around it.
    photo = real_dark_photo(2765, (1560, 940, 4560, 3010))
    pw = W - 2 * M + 40
    ph = int(round(photo.size[1] * pw / photo.size[0]))
    photo = photo.resize((pw, ph), Image.LANCZOS)
    px, py = (W - pw) // 2, 150
    gl = Image.new("RGBA", base_img.size, (0, 0, 0, 0))
    ImageDraw.Draw(gl).rounded_rectangle((M + 40, py + 60, W - M - 40, py + ph - 60), radius=80,
                                         fill=YELLOW + (44,))
    gl = gl.filter(ImageFilter.GaussianBlur(70))
    base_img.alpha_composite(gl)
    layer = Image.new("RGB", base_img.size, (0, 0, 0))
    layer.paste(photo, (px, py))
    base_img = ImageChops.screen(base_img.convert("RGB"), layer).convert("RGBA")
    draw_track(ImageDraw.Draw(base_img), (W - M, py + ph - 120), "REAL DEVICE · REAL SCREEN · DARK ROOM",
               F_MONO(20), MUTED, tracking=2.2, anchor="r")

    d = ImageDraw.Draw(base_img)
    hy = py + ph - 70
    d.text((M - 4, hy), "Out of signal.", font=F_BOLD(118), fill=WHITE)
    d.text((M - 4, hy + 134), "Still on route.", font=F_BOLD(118), fill=YELLOW)
    sy = hy + 134 + 158
    draw_sub(base_img, (M, sy), "The map, the route and the voice work with no phone or network.", SOFT, 42)
    draw_sub(base_img, (M, sy + 60), "Maps download once. After that, the Cardputer does the rest.", MUTED, 42)
    feature_pills(base_img, ["VOICE-GUIDED", "HANDS-FREE", "OFFLINE MAPS", "OPEN SOURCE · MIT"],
                  sy + 60 + 86)
    github_band(base_img)
    footer(base_img, H - 112)
    return base_img


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    screens = {k: extract_screen(k) for k in ("map", "search", "home", "route")}
    jobs = [
        ("poster-6-device-map.png", poster_device_map),
        ("poster-7-device-search.png", poster_device_search),
        ("poster-8-device-home.png", poster_device_home),
        ("poster-9-real-dark.png", poster_real_dark),
    ]
    only = os.environ.get("ONLY")
    for name, fn in jobs:
        if only and only not in name:
            continue
        img = fn(screens).convert("RGB")
        out = os.path.join(OUT_DIR, name)
        img.save(out, "PNG", optimize=True)
        prev = os.path.join(OUT_DIR, "prev_" + name.replace(".png", ".jpg"))
        img.resize((800, 1200), Image.LANCZOS).save(prev, quality=86)
        print("wrote", out, img.size)


if __name__ == "__main__":
    main()
