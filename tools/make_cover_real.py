#!/usr/bin/env python3
"""Build the M5Burner cover (1600 x 900, landscape) from the real device photos.

Uses /home/obot101ai/IMG_2765.JPG (real Cardputer ADV screen showing the live
map, route line and places) as the big screen, plus tools/assets/screen_prompt.png
(the real "Turn right in 130yd" screen, kept from the first real-screen cover)
as a smaller inset. Both screens are graded, feathered and blended into a dark
background with a soft glow.

Output: /home/obot101ai/m5burner-cover.png
Requires: pillow
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from PIL import Image, ImageDraw, ImageFilter, ImageEnhance, ImageChops
import make_posters as base
from make_posters import (
    YELLOW, GREEN, CYAN, WHITE, SOFT, MUTED,
    F_BOLD, F_REG, F_MONO, text_w, draw_track,
)
from make_cover import add_glow

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = "/home/obot101ai/m5burner-cover.png"
PHOTO = "/home/obot101ai/IMG_2765.JPG"
PROMPT = os.path.join(HERE, "assets", "screen_prompt.png")

# Display panel in the 6000 x 4000 photo (map screen, bottom debug line cropped).
PANEL = (2034, 1378, 4054, 2486)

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


def screen_img(src, target_w, lo=26, hi=238, gamma=0.88):
    if isinstance(src, str):
        im = Image.open(src).convert("RGB")
    else:
        im = src.convert("RGB")
    # Lift the dark screen photo a little, keep colours clean.
    # Crush the dark display background to black so it blends into the scene.
    lut = [int(max(0.0, min(1.0, (v - lo) / (hi - lo))) ** gamma * 255) for v in range(256)]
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


def blend_screen(base_img, scr, px, py, blur=14, radius=26,
                 glow_amt=0.50, mid_amt=0.35, shadow=False, opaque=False):
    sw, sh = scr.size
    lit = Image.new("RGB", (W, H), (0, 0, 0))
    lit.paste(scr, (px, py))
    mask_full = Image.new("L", (W, H), 0)
    mask_full.paste(feather_mask((sw, sh), blur=blur, radius=radius), (px, py))
    masked = Image.composite(lit, Image.new("RGB", (W, H), (0, 0, 0)), mask_full)

    if shadow:
        sh_mask = Image.new("L", (W, H), 0)
        ImageDraw.Draw(sh_mask).rounded_rectangle(
            (px - 6, py + 10, px + sw + 6, py + sh + 18), radius=radius, fill=190)
        sh_mask = sh_mask.filter(ImageFilter.GaussianBlur(26))
        shadow_layer = Image.new("RGB", (W, H), (0, 0, 0))
        base_img = Image.composite(shadow_layer, base_img, sh_mask).convert("RGBA")

    out = base_img.convert("RGB")
    glow = masked.filter(ImageFilter.GaussianBlur(70))
    mid = masked.filter(ImageFilter.GaussianBlur(22))
    out = ImageChops.screen(out, ImageEnhance.Brightness(glow).enhance(glow_amt))
    out = ImageChops.screen(out, ImageEnhance.Brightness(mid).enhance(mid_amt))
    if opaque:
        # The inset must hide the map under it, so paste it with its mask.
        layer = masked.convert("RGBA")
        layer.putalpha(mask_full)
        out = Image.alpha_composite(out.convert("RGBA"), layer).convert("RGB")
    else:
        out = ImageChops.screen(out, masked)
    return out.convert("RGBA")


def main():
    bg = make_bg()

    # ---- real map screen on the right (blended, big) --------------------
    map_scr = screen_img(Image.open(PHOTO).crop(PANEL), 880)
    mw, mh = map_scr.size                    # 880 x 476
    mpx = W - 52 - mw                        # 668
    mpy = 232
    base_img = blend_screen(bg, map_scr, mpx, mpy, blur=14, radius=26,
                            glow_amt=0.50, mid_amt=0.35)

    # ---- real turn-prompt screen below the map, right aligned ----------
    prompt_scr = screen_img(PROMPT, 390, lo=40, hi=238, gamma=0.95)
    pw, ph = prompt_scr.size                 # 390 x 185
    ppx = W - 52 - pw                        # 1158
    ppy = 714
    base_img = blend_screen(base_img, prompt_scr, ppx, ppy, blur=10, radius=18,
                            glow_amt=0.32, mid_amt=0.22, shadow=True, opaque=True)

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
