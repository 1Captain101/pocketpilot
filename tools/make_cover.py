#!/usr/bin/env python3
"""Build the M5 Burner cover (1600 x 900, landscape).

Uses the rendered Cardputer ADV body in tools/assets/cardputer-device.jpg
with the O-NAV map screen in its glass, cut out and blended into a dark
background. Same drawing helpers as the posters.

Output: /home/obot101ai/m5burner-cover.png
Requires: pillow
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from PIL import Image, ImageDraw, ImageFilter, ImageEnhance, ImageChops
import make_posters as base
from make_posters import (
    YELLOW, GREEN, CYAN, ORANGE, MINT, WHITE, SOFT, MUTED, DIM,
    F_BOLD, F_REG, F_MONO, text_w, draw_track, fit_font, pill, rrect,
    vgrad, grid_lines,
)

HERE = os.path.dirname(os.path.abspath(__file__))
DOCS = os.path.join(HERE, "..", "docs")
OUT = "/home/obot101ai/m5burner-cover.png"

W, H = 1600, 900
M = 84

DEV_BOX = (252, 92, 928, 794)
RECESS = (354, 178, 827, 470)
DEVICE = os.path.join(HERE, "assets", "cardputer-device.jpg")


def add_glow(base_img, cx, cy, rx, ry, color, strength):
    from PIL import ImageOps
    w, h = base_img.size
    g = Image.radial_gradient("L").resize((rx * 2, ry * 2), Image.BILINEAR)
    inv = ImageOps.invert(g).point(lambda v: int(v * strength))
    mask = Image.new("L", (w, h), 0)
    mask.paste(inv, (cx - rx, cy - ry))
    layer = Image.new("RGB", (w, h), color)
    return Image.composite(layer, base_img, mask)


def make_bg():
    im = vgrad(W, H, (8, 12, 18), (13, 21, 30))
    im = add_glow(im, 1180, 400, 720, 560, YELLOW, 0.22)
    im = add_glow(im, 120, 820, 700, 520, GREEN, 0.13)
    im = add_glow(im, 1500, 820, 520, 420, CYAN, 0.10)
    im = im.convert("RGBA")
    grid_lines(im, step=80, alpha=9)
    return im


def load_screen():
    """Real O-NAV screen photo, cropped from poster-6 (screen of IMG_2765)."""
    return Image.open(os.path.join(HERE, "assets", "onav-map-real.png")).convert("RGB")


def device_tile(screen, dark_keys=0.68, bloom=0.55):
    dev = Image.open(DEVICE).convert("RGB")
    box = DEV_BOX
    tile = dev.crop(box)
    tw, th = tile.size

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

    if dark_keys < 1.0:
        km = Image.new("L", tile.size, 0)
        ktop = RECESS[3] - box[1] + 30
        ImageDraw.Draw(km).rectangle((0, ktop, tw, th), fill=255)
        km = km.filter(ImageFilter.GaussianBlur(16))
        tile = Image.composite(ImageEnhance.Brightness(tile).enhance(dark_keys), tile, km)

    rec = (RECESS[0] - box[0], RECESS[1] - box[1], RECESS[2] - box[0], RECESS[3] - box[1])
    rw, rh = rec[2] - rec[0], rec[3] - rec[1]

    ov = Image.new("RGBA", tile.size, (0, 0, 0, 0))
    ImageDraw.Draw(ov).rounded_rectangle(rec, radius=9, fill=(3, 5, 8, 255))
    tile = Image.alpha_composite(tile.convert("RGBA"), ov)

    sw, sh = screen.size
    sc = min(rw / sw, rh / sh)
    nw, nh = int(round(sw * sc)), int(round(sh * sc))
    scr = screen.resize((nw, nh), Image.LANCZOS)
    px, py = rec[0] + (rw - nw) // 2, rec[1] + (rh - nh) // 2
    from make_posters import rounded_mask
    mask = rounded_mask((nw, nh), 5, ss=2).filter(ImageFilter.GaussianBlur(1.2))
    layer = Image.new("RGBA", tile.size, (0, 0, 0, 0))
    layer.paste(scr, (px, py), mask)
    tile = Image.alpha_composite(tile, layer)

    # Soft light spill from the lit screen onto the bezel and keys.
    gl = Image.new("RGB", tile.size, (0, 0, 0))
    gl.paste(scr, (px, py))
    g1 = gl.filter(ImageFilter.GaussianBlur(22))
    g2 = gl.filter(ImageFilter.GaussianBlur(70))
    gl = ImageChops.add(ImageEnhance.Brightness(g1).enhance(bloom * 0.55),
                        ImageEnhance.Brightness(g2).enhance(bloom * 0.75))
    tile = ImageChops.screen(tile.convert("RGB"), gl).convert("RGBA")

    tile.putalpha(am)
    return tile


def speaker_icon(d, x, y, col, s=1.0):
    """Small speaker with two sound arcs."""
    d.polygon([(x, y + 7 * s), (x + 6 * s, y + 7 * s), (x + 13 * s, y),
               (x + 13 * s, y + 22 * s), (x + 6 * s, y + 15 * s), (x, y + 15 * s)],
              fill=col)
    for r in (8, 14):
        d.arc((x + 8 * s, y + 11 * s - r * s, x + 8 * s + 2 * r * s, y + 11 * s + r * s),
              -55, 55, fill=col, width=max(2, int(2 * s)))


def voice_chip(base_img, xy, big, small, accent=GREEN):
    """Floating voice prompt chip: dark glass, coloured dot, two text lines."""
    f1 = F_BOLD(30)
    f2 = F_MONO(20)
    w1 = text_w(f1, big)
    w2 = text_w(f2, small, 1.6)
    w = int(max(w1, w2) + 118)
    h = 104
    x, y = xy
    # shadow + soft halo so the chip floats above the device
    glow = Image.new("RGBA", base_img.size, (0, 0, 0, 0))
    ImageDraw.Draw(glow).rounded_rectangle((x - 8, y - 4, x + w + 8, y + h + 10), radius=36,
                                           fill=(0, 0, 0, 190))
    glow = glow.filter(ImageFilter.GaussianBlur(22))
    base_img.alpha_composite(glow)
    rrect(base_img, (x, y, x + w, y + h), 30, fill=(11, 16, 23, 244),
          outline=(255, 255, 255, 52), width=2)
    d = ImageDraw.Draw(base_img)
    d.ellipse((x + 30, y + 30, x + 46, y + 46), fill=accent + (255,))
    speaker_icon(d, x + 60, y + 41, accent + (255,), 1.0)
    d.text((x + 92, y + 20), big, font=f1, fill=WHITE + (255,))
    draw_track(d, (x + 93, y + 62), small, f2, SOFT + (255,), tracking=1.6)


def main():
    base_img = make_bg()

    # ---- left column ---------------------------------------------------
    pill(base_img, (M, 66), "OFFLINE GPS · M5STACK CARDPUTER ADV", F_MONO(22),
         (10, 14, 19, 255), YELLOW + (255,), pad_x=24, pad_y=14, tracking=2.2)

    d = ImageDraw.Draw(base_img)
    y = 136
    d.text((M - 4, y), "O-NAVIGATION", font=F_BOLD(88), fill=WHITE + (255,))
    y += 104
    d.text((M - 4, y), "PocketPilot", font=F_BOLD(106), fill=YELLOW + (255,))
    y += 142
    d.text((M, y), "Your city in your pocket.", font=F_REG(42), fill=SOFT + (255,))
    y += 56
    d.text((M, y), "No phone. No signal. No cloud.", font=F_REG(42), fill=MUTED + (255,))

    fnt = F_MONO(23)
    py = 560
    x = M
    for text, col in (("Voice guidance", GREEN), ("Walk · Cycle · Drive", CYAN)):
        tw = int(text_w(fnt, text, 1.6) + 86)
        rrect(base_img, (x, py, x + tw, py + 58), 29, fill=(255, 255, 255, 14),
              outline=(255, 255, 255, 46), width=2)
        dd = ImageDraw.Draw(base_img)
        dd.ellipse((x + 24, py + 23, x + 36, py + 35), fill=col + (255,))
        draw_track(dd, (x + 48, py + 15), text, fnt, SOFT + (255,), tracking=1.6)
        x += tw + 16
    py += 76
    text = "100% offline"
    tw = int(text_w(fnt, text, 1.6) + 86)
    rrect(base_img, (M, py, M + tw, py + 58), 29, fill=(255, 255, 255, 14),
          outline=(255, 255, 255, 46), width=2)
    dd = ImageDraw.Draw(base_img)
    dd.ellipse((M + 24, py + 23, M + 36, py + 35), fill=YELLOW + (255,))
    draw_track(dd, (M + 48, py + 15), text, fnt, SOFT + (255,), tracking=1.6)

    d = ImageDraw.Draw(base_img)
    d.text((M, 762), "Open source · MIT licence · Maps stay on your SD card",
           font=F_REG(24), fill=MUTED + (255,))
    draw_track(d, (M, 800), "github.com/1Captain101/pocketpilot", F_MONO(25),
               GREEN + (255,), tracking=0.4)

    # ---- device on the right ------------------------------------------
    tile = device_tile(load_screen())
    th = 690
    tw = int(round(tile.size[0] * th / tile.size[1]))
    t = tile.resize((tw, th), Image.LANCZOS)
    px = W - 72 - tw
    py = 98

    # warm halo behind the device + ground shadow so it sits in the scene
    halo = Image.new("RGBA", base_img.size, (0, 0, 0, 0))
    ImageDraw.Draw(halo).rounded_rectangle((px + 20, py + 40, px + tw - 20, py + th - 20),
                                           radius=80, fill=YELLOW + (40,))
    halo = halo.filter(ImageFilter.GaussianBlur(80))
    base_img.alpha_composite(halo)

    sh = Image.new("RGBA", base_img.size, (0, 0, 0, 0))
    ImageDraw.Draw(sh).ellipse((px + 20, py + th - 46, px + tw - 20, py + th + 44),
                               fill=(0, 0, 0, 200))
    sh = sh.filter(ImageFilter.GaussianBlur(30))
    base_img.alpha_composite(sh)

    base_img.alpha_composite(t, (px, py))

    # floating voice prompt chip, overlapping the device edge
    voice_chip(base_img, (px - 104, py + th - 148),
               "Take footpath in 50 yd", "VOICE PROMPT · NOW")

    # small mockup note
    draw_track(ImageDraw.Draw(base_img), (W - 72, py + th + 36),
               "MOCKUP · REAL O-NAV SCREEN", F_MONO(18), MUTED + (255,),
               tracking=2.0, anchor="r")

    out = base_img.convert("RGB")
    out.save(OUT, "PNG", optimize=True)
    prev = "/tmp/m5burner-cover-prev.jpg"
    out.resize((1200, 675), Image.LANCZOS).save(prev, quality=88)
    print("wrote", OUT, out.size, os.path.getsize(OUT), "bytes")
    print("preview", prev)


if __name__ == "__main__":
    main()
