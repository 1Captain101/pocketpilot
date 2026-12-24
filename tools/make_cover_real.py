#!/usr/bin/env python3
"""Build the M5Burner cover (1600 x 900, landscape) from the real device photo.

Uses /home/obot101ai/IMG_2766.JPG (real Cardputer ADV screen showing the
"Turn right in 130yd" prompt). The screen is cropped, graded, made large and
blended into the dark background with a feathered mask and a soft glow.

Output: /home/obot101ai/m5burner-cover.png
Requires: pillow
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from PIL import Image, ImageDraw, ImageFilter, ImageEnhance, ImageChops, ImageOps
import make_posters as base
from make_posters import (
    YELLOW, GREEN, CYAN, WHITE, SOFT, MUTED,
    F_BOLD, F_REG, F_MONO, text_w, draw_track,
)
from make_cover import add_glow

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = "/home/obot101ai/m5burner-cover.png"
PHOTO = "/home/obot101ai/IMG_2766.JPG"

# Display panel in the 6000 x 4000 photo.
PANEL = (2382, 1560, 4198, 2424)

W, H = 1600, 900
M = 84


def make_bg():
    im = base.vgrad(W, H, (8, 12, 18), (13, 21, 30))
    im = add_glow(im, 1150, 430, 760, 580, YELLOW, 0.16)
    im = add_glow(im, 140, 840, 700, 520, GREEN, 0.12)
    im = add_glow(im, 1520, 850, 520, 420, CYAN, 0.09)
    im = im.convert("RGBA")
    base.grid_lines(im, step=80, alpha=8)
    return im


def screen_img(target_w):
    im = Image.open(PHOTO).convert("RGB").crop(PANEL)
    # Lift the dark screen photo a little, keep colours clean.
    # Crush the dark display background to black so it blends into the scene.
    lo, hi = 26, 238
    lut = [int(max(0.0, min(1.0, (v - lo) / (hi - lo))) ** 0.88 * 255) for v in range(256)]
    im = im.point(lut * 3)
    im = ImageEnhance.Color(im).enhance(1.12)
    im = ImageEnhance.Contrast(im).enhance(1.04)
    im = ImageEnhance.Brightness(im).enhance(1.04)
    ratio = target_w / im.size[0]
    im = im.resize((target_w, int(round(im.size[1] * ratio))), Image.LANCZOS)
    im = im.filter(ImageFilter.UnsharpMask(radius=2, percent=60, threshold=1))
    return im


def feather_mask(size, inset=0, blur=14, radius=26):
    m = Image.new("L", size, 0)
    ImageDraw.Draw(m).rounded_rectangle(
        (inset, inset, size[0] - inset - 1, size[1] - inset - 1),
        radius=radius, fill=255)
    return m.filter(ImageFilter.GaussianBlur(blur))


def main():
    bg = make_bg()

    # ---- real screen on the right (blended, big) ------------------------
    scr = screen_img(900)
    sw, sh = scr.size
    px = W - 52 - sw           # clean cutout of the display, fully in frame
    py = (H - sh) // 2 + 4

    lit = Image.new("RGB", (W, H), (0, 0, 0))
    lit.paste(scr, (px, py))
    mask_full = Image.new("L", (W, H), 0)
    mask_full.paste(feather_mask((sw, sh)), (px, py))
    masked = Image.composite(lit, Image.new("RGB", (W, H), (0, 0, 0)), mask_full)

    glow = masked.filter(ImageFilter.GaussianBlur(70))
    mid = masked.filter(ImageFilter.GaussianBlur(22))
    out = bg.convert("RGB")
    out = ImageChops.screen(out, ImageEnhance.Brightness(glow).enhance(0.50))
    out = ImageChops.screen(out, ImageEnhance.Brightness(mid).enhance(0.35))
    out = ImageChops.screen(out, masked)
    base_img = out.convert("RGBA")

    # ---- left column ------------------------------------------------------
    base.pill(base_img, (M, 56), "OFFLINE GPS · M5STACK CARDPUTER ADV", F_MONO(22),
              (10, 14, 19, 255), YELLOW + (255,), pad_x=24, pad_y=14, tracking=2.2)

    d = ImageDraw.Draw(base_img)
    tx = M - 4
    ty = 122
    # title fits above the screen, one line
    size = 104
    while size > 40:
        f1 = F_BOLD(size)
        if text_w(f1, "O-NAV ", -2) + text_w(f1, "PocketPilot", -2) <= 1010:
            break
        size -= 2
    f1 = F_BOLD(size)
    x = tx
    x += draw_track(d, (x, ty), "O-NAV ", f1, WHITE + (255,), tracking=-2)
    draw_track(d, (x, ty), "PocketPilot", f1, YELLOW + (255,), tracking=-2)

    y = ty + size + 34
    d.text((M, y), "Your city in your pocket.", font=F_REG(38), fill=SOFT + (255,))
    y += 52
    d.text((M, y), "No phone. No signal. No cloud.", font=F_REG(32), fill=MUTED + (255,))
    y += 70
    d.text((M, y), "It talks you through the walk.", font=F_BOLD(30), fill=YELLOW + (255,))

    # feature pills
    fnt = F_MONO(22)
    py2 = 590
    for text, col in (("Voice guidance", GREEN), ("Walk · Cycle · Drive", CYAN),
                      ("100% offline", YELLOW)):
        tw = int(text_w(fnt, text, 1.6) + 86)
        base.rrect(base_img, (M, py2, M + tw, py2 + 54), 27, fill=(255, 255, 255, 14),
                   outline=(255, 255, 255, 46), width=2)
        dd = ImageDraw.Draw(base_img)
        dd.ellipse((M + 24, py2 + 21, M + 36, py2 + 33), fill=col + (255,))
        draw_track(dd, (M + 48, py2 + 14), text, fnt, SOFT + (255,), tracking=1.6)
        py2 += 66

    d = ImageDraw.Draw(base_img)
    d.text((M, 812), "Open source · MIT licence · Maps stay on your SD card",
           font=F_REG(22), fill=MUTED + (255,))
    draw_track(d, (M, 846), "github.com/1Captain101/pocketpilot", F_MONO(24),
               GREEN + (255,), tracking=0.4)

    # small mockup note, top right
    draw_track(ImageDraw.Draw(base_img), (W - 56, 58), "REAL DEVICE · REAL SCREEN",
               F_MONO(18), MUTED + (255,), tracking=2.0, anchor="r")

    out = base_img.convert("RGB")
    out.save(OUT, "PNG", optimize=True)
    prev = "/tmp/m5burner-cover-prev.jpg"
    out.resize((1200, 675), Image.LANCZOS).save(prev, quality=88)
    print("wrote", OUT, out.size, os.path.getsize(OUT), "bytes")
    print("preview", prev)


if __name__ == "__main__":
    main()
