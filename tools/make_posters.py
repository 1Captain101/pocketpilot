#!/usr/bin/env python3
"""Build O-NAV marketing posters 1-5 from real device photos.

Input photos:  /home/obot101ai/IMG_2763.JPG, IMG_2765..2769.JPG
Output:        /home/obot101ai/posters/poster-*.png  (1600 x 2400)
Requires: pillow
Posters 6-9 (device composites and the dark-room photo) are built by
make_posters2.py.
"""
import os
from PIL import Image, ImageDraw, ImageFont, ImageFilter, ImageOps, ImageEnhance

PHOTO_DIR = "/home/obot101ai"
OUT_DIR = "/home/obot101ai/posters"
FONT_DIR = "/usr/share/fonts/truetype/dejavu"

W, H = 1600, 2400
M = 96

YELLOW = (255, 210, 0)
GREEN = (49, 233, 129)
CYAN = (123, 190, 255)
ORANGE = (255, 149, 57)
MINT = (82, 222, 164)
WHITE = (255, 255, 255)
SOFT = (205, 216, 226)
MUTED = (142, 158, 174)
DIM = (96, 111, 126)


def font(name, size):
    return ImageFont.truetype(os.path.join(FONT_DIR, name), size)


def F_BOLD(s): return font("DejaVuSans-Bold.ttf", s)
def F_REG(s): return font("DejaVuSans.ttf", s)
def F_MONO(s): return font("DejaVuSansMono-Bold.ttf", s)
def F_MONOR(s): return font("DejaVuSansMono.ttf", s)


# ---------------------------------------------------------------- overlay helpers
def blend(base, fn):
    """Draw on a transparent layer with fn(draw) and composite it over base."""
    ov = Image.new("RGBA", base.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(ov)
    fn(d)
    base.alpha_composite(ov)


def rrect(base, box, radius, fill=None, outline=None, width=2):
    blend(base, lambda d: d.rounded_rectangle(box, radius=radius, fill=fill, outline=outline, width=width))


# ---------------------------------------------------------------- masters
def make_master(idx, gamma, auto=True):
    path = os.path.join(PHOTO_DIR, f"IMG_{idx}.JPG")
    im = Image.open(path).convert("RGB")
    lut = [int(((v / 255.0) ** gamma) * 255) for v in range(256)]
    im = im.point(lut * 3)
    if auto:
        im = ImageOps.autocontrast(im, cutoff=(1, 2))
    im = ImageEnhance.Color(im).enhance(1.15)
    return im


def grade(im, gamma=1.0, color=1.0, bright=1.0, contrast=1.0, sharp=1.0):
    if gamma != 1.0:
        lut = [int(((v / 255.0) ** gamma) * 255) for v in range(256)]
        im = im.point(lut * 3)
    if color != 1.0:
        im = ImageEnhance.Color(im).enhance(color)
    if bright != 1.0:
        im = ImageEnhance.Brightness(im).enhance(bright)
    if contrast != 1.0:
        im = ImageEnhance.Contrast(im).enhance(contrast)
    if sharp != 1.0:
        im = im.filter(ImageFilter.UnsharpMask(radius=2, percent=int((sharp - 1.0) * 150), threshold=1))
    return im


# ---------------------------------------------------------------- text
def text_w(fnt, s, tracking=0):
    if not s:
        return 0
    return sum(fnt.getlength(c) for c in s) + tracking * (len(s) - 1)


def draw_track(draw, xy, s, fnt, fill, tracking=0, anchor="l"):
    x, y = xy
    w = text_w(fnt, s, tracking)
    if anchor == "m":
        x -= w / 2
    elif anchor == "r":
        x -= w
    for ch in s:
        draw.text((x, y), ch, font=fnt, fill=fill)
        x += fnt.getlength(ch) + tracking
    return w


def fit_font(text, font_fn, max_w, start, tracking=0, min_size=20):
    size = start
    while size > min_size:
        f = font_fn(size)
        if text_w(f, text, tracking) <= max_w:
            return f, size
        size -= 2
    return font_fn(min_size), min_size


# ---------------------------------------------------------------- background
def vgrad(w, h, top, bottom):
    img = Image.new("RGB", (1, h))
    px = img.load()
    for y in range(h):
        t = y / (h - 1)
        px[0, y] = tuple(int(top[i] + (bottom[i] - top[i]) * t) for i in range(3))
    return img.resize((w, h), Image.BILINEAR)


def add_glow(base, cx, cy, rx, ry, color, strength):
    w, h = base.size
    g = Image.radial_gradient("L").resize((rx * 2, ry * 2), Image.BILINEAR)
    inv = ImageOps.invert(g).point(lambda v: int(v * strength))
    mask = Image.new("L", (w, h), 0)
    mask.paste(inv, (cx - rx, cy - ry))
    layer = Image.new("RGB", (w, h), color)
    return Image.composite(layer, base, mask)


def grid_lines(base, step=80, alpha=9):
    w, h = base.size
    ov = Image.new("RGBA", (w, h), (0, 0, 0, 0))
    d = ImageDraw.Draw(ov)
    c = (255, 255, 255, alpha)
    x = 0
    while x < w:
        d.line([(x, 0), (x, h)], fill=c, width=1)
        x += step
    y = 0
    while y < h:
        d.line([(0, y), (w, y)], fill=c, width=1)
        y += step
    base.alpha_composite(ov)


def make_background(glows, step=80):
    base = vgrad(W, H, (8, 12, 18), (13, 21, 30))
    for (cx, cy, rx, ry, col, strength) in glows:
        base = add_glow(base, cx, cy, rx, ry, col, strength)
    base = base.convert("RGBA")
    grid_lines(base, step=step, alpha=9)
    return base


# ---------------------------------------------------------------- widgets
def pill(base, xy, text, fnt, fg, bg, pad_x=26, pad_y=16, radius=None, outline=None,
         tracking=2, anchor="l", outline_w=2):
    tmp = ImageDraw.Draw(Image.new("RGBA", (10, 10)))
    bbox = tmp.textbbox((0, 0), text, font=fnt)
    th = bbox[3] - bbox[1]
    tw = text_w(fnt, text, tracking)
    w = int(tw + pad_x * 2)
    h = int(th + pad_y * 2)
    x, y = xy
    if anchor == "m":
        x -= w // 2
    elif anchor == "r":
        x -= w
    if radius is None:
        radius = h // 2
    rrect(base, (x, y, x + w, y + h), radius, fill=bg, outline=outline, width=outline_w)
    d = ImageDraw.Draw(base)
    draw_track(d, (x + pad_x, y + pad_y - bbox[1]), text, fnt, fg, tracking=tracking)
    return (x, y, x + w, y + h)


def rounded_mask(size, radius, ss=3):
    w, h = size
    m = Image.new("L", (w * ss, h * ss), 0)
    ImageDraw.Draw(m).rounded_rectangle((0, 0, w * ss - 1, h * ss - 1), radius=radius * ss, fill=255)
    return m.resize((w, h), Image.LANCZOS)


def make_card(master, box, size, radius=32, border=None, border_w=4,
              gamma=1.0, color=1.0, bright=1.0, contrast=1.0, tilt=0.0, sharp=1.0, auto=False):
    im = master.crop(box).resize(size, Image.LANCZOS)
    if auto:
        im = ImageOps.autocontrast(im, cutoff=(1, 2))
    im = grade(im, gamma, color, bright, contrast, sharp)
    mask = rounded_mask(size, radius)
    card = Image.new("RGBA", size, (0, 0, 0, 0))
    card.paste(im, (0, 0), mask)
    if border:
        ov = Image.new("RGBA", size, (0, 0, 0, 0))
        ImageDraw.Draw(ov).rounded_rectangle((0, 0, size[0] - 1, size[1] - 1), radius=radius,
                                             outline=border, width=border_w)
        a = ov.split()[3]
        card = Image.composite(Image.new("RGBA", size, border[:3] + (255,)), card, a)
    if tilt:
        card = card.rotate(tilt, expand=True, resample=Image.BICUBIC)
    return card


def paste_card(base, card, pos, shadow=True, glow=None):
    if glow:
        col, strength, blur, spread = glow
        pad = blur * 3
        rect = Image.new("RGBA", (card.size[0] + 2 * pad, card.size[1] + 2 * pad), (0, 0, 0, 0))
        d = ImageDraw.Draw(rect)
        d.rounded_rectangle((pad - spread, pad - spread, pad + card.size[0] + spread, pad + card.size[1] + spread),
                            radius=40, fill=col + (int(255 * strength),))
        rect = rect.filter(ImageFilter.GaussianBlur(blur))
        base.alpha_composite(rect, (pos[0] - pad, pos[1] - pad))
    if shadow:
        pad = 90
        a = card.split()[3]
        sh = Image.new("RGBA", card.size, (0, 0, 0, 170))
        sh.putalpha(a.point(lambda v: int(v * 0.65)))
        big = Image.new("RGBA", (card.size[0] + 2 * pad, card.size[1] + 2 * pad), (0, 0, 0, 0))
        big.paste(sh, (pad, pad))
        big = big.filter(ImageFilter.GaussianBlur(34))
        base.alpha_composite(big, (pos[0] - pad, pos[1] - pad + 24))
    base.alpha_composite(card, pos)


def caption_chip(base, xy, text, fnt, fg=WHITE, accent=None, pad_x=22, pad_y=12):
    tmp = ImageDraw.Draw(Image.new("RGBA", (10, 10)))
    bbox = tmp.textbbox((0, 0), text, font=fnt)
    th = bbox[3] - bbox[1]
    tw = fnt.getlength(text)
    w = int(tw + pad_x * 2 + (24 if accent else 0))
    h = int(th + pad_y * 2)
    x, y = xy
    rrect(base, (x, y, x + w, y + h), h // 2, fill=(8, 12, 18, 220), outline=(255, 255, 255, 70), width=2)
    ov = Image.new("RGBA", base.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(ov)
    tx = x + pad_x
    if accent:
        d.ellipse((x + pad_x, y + h // 2 - 6, x + pad_x + 12, y + h // 2 + 6), fill=accent + (255,))
        tx = x + pad_x + 24
    d.text((tx, y + pad_y - bbox[1]), text, font=fnt, fill=fg + (255,))
    base.alpha_composite(ov)
    return (x, y, x + w, y + h)


def footer(base, y, right_text="github.com/1Captain101/pocketpilot"):
    d = ImageDraw.Draw(base)
    blend(base, lambda dr: dr.line([(M, y - 30), (W - M, y - 30)], fill=(255, 255, 255, 30), width=2))
    f_right = F_MONO(25)
    rw = text_w(f_right, right_text, 0.5)
    draw_track(d, (W - M, y), right_text, f_right, GREEN, tracking=0.5, anchor="r")
    left = "M5Stack Cardputer ADV + Cap LoRa-1262  ·  Open source  ·  MIT"
    f_left, _ = fit_font(left, F_REG, W - 2 * M - rw - 40, 26, tracking=0.4, min_size=18)
    draw_track(d, (M, y + (25 - f_left.size) // 2), left, f_left, MUTED, tracking=0.4)


def top_pill(base, text="O-NAVIGATION · OFFLINE GPS", y=92):
    pill(base, (M, y), text, F_MONO(25), (10, 14, 19), YELLOW + (255,), pad_x=26, pad_y=16, tracking=2.4)


def brand_row(base, y):
    d = ImageDraw.Draw(base)
    draw_track(d, (W - M, y + 16), "O-NAV PocketPilot", F_MONO(25), SOFT, tracking=1.5, anchor="r")


def title_mixed(draw, xy, parts, font_fn, max_w, start, gap=0, tracking=-1):
    size = start
    while size > 24:
        f = font_fn(size)
        w = sum(text_w(f, p[0], tracking) for p in parts) + gap * (len(parts) - 1)
        if w <= max_w:
            break
        size -= 2
    f = font_fn(size)
    x, y = xy
    for text, col in parts:
        x += draw_track(draw, (x, y), text, f, col, tracking=tracking)
        x += gap
    return size


# ---------------------------------------------------------------- posters
def poster_hero(ms):
    base = make_background([
        (1390, 180, 760, 560, YELLOW, 0.20),
        (180, 2280, 760, 560, GREEN, 0.16),
        (1450, 2260, 600, 460, CYAN, 0.10),
    ])
    top_pill(base)
    brand_row(base, 92)

    # real photo: close-up, "Turn right in 30yd"
    cw = W - 2 * M
    ch = 1150
    card = make_card(ms[2759], (1300, 380, 5500, 380 + int(4200 * ch / cw)), (cw, ch),
                     radius=38, border=(255, 255, 255, 60), border_w=3,
                     gamma=0.92, color=1.04, bright=0.97, contrast=1.05, tilt=-1.2)
    pw, ph = card.size
    paste_card(base, card, ((W - pw) // 2, 226), glow=(YELLOW, 0.16, 70, 6))
    d = ImageDraw.Draw(base)

    draw_track(d, (W - M, 226 + ph + 14), "REAL DEVICE · REAL SCREEN", F_MONO(20), MUTED, tracking=2.2, anchor="r")

    card_bottom = 226 + ph + 56

    tsize = title_mixed(d, (M - 6, card_bottom - 20),
                        [("O-NAV", WHITE), (" ", WHITE), ("PocketPilot", YELLOW)],
                        F_BOLD, W - 2 * M, 150, tracking=-2)
    ty = card_bottom + tsize + 22
    d.text((M, ty), "Your city in your pocket.", font=F_REG(56), fill=WHITE)
    d.text((M, ty + 82), "No phone. No signal. No cloud.", font=F_REG(56), fill=MUTED)

    py = ty + 82 + 92 + 44
    feats = ["VOICE-GUIDED", "HANDS-FREE", "WALK · BIKE", "DRIVE", "OFFLINE MAPS"]
    fnt = F_MONO(25)
    x = M
    for text in feats:
        w = int(text_w(fnt, text, 2.2) + 52)
        if x + w > W - M:
            x = M
            py += 76
        box = pill(base, (x, py), text, fnt, SOFT + (255,), (255, 255, 255, 14), pad_x=26, pad_y=16,
                   outline=(255, 255, 255, 46), tracking=2.2)
        x = box[2] + 18

    # download band
    band_y = H - 112 - 40 - 148
    rrect(base, (M, band_y, W - M, band_y + 148), 30, fill=YELLOW + (255,))
    d = ImageDraw.Draw(base)
    d.text((M + 40, band_y + 30), "Get it free on GitHub", font=F_BOLD(46), fill=(10, 14, 19))
    url = "github.com/1Captain101/pocketpilot"
    f_url, _ = fit_font(url, F_MONO, W - 2 * M - 80, 36, min_size=20)
    d.text((M + 40, band_y + 96), url, font=f_url, fill=(10, 14, 19))

    footer(base, H - 112)
    return base


def poster_nosignal(ms):
    base = make_background([
        (170, 170, 720, 560, CYAN, 0.17),
        (1440, 2260, 760, 620, YELLOW, 0.16),
    ])
    top_pill(base)
    brand_row(base, 92)

    cw = W - 2 * M
    ch = 820
    card = make_card(ms[2761], (0, 140, 6000, 140 + int(6000 * ch / cw)), (cw, ch),
                     radius=36, border=(255, 255, 255, 60), border_w=3,
                     gamma=0.95, color=1.02, bright=0.98, contrast=1.06)
    paste_card(base, card, (M, 224), glow=(CYAN, 0.13, 70, 6))
    d = ImageDraw.Draw(base)
    draw_track(d, (W - M, 224 + ch + 14), "REAL DEVICE · O-NAV ON CARDPUTER ADV", F_MONO(20), MUTED, tracking=2.2, anchor="r")

    hy = 224 + ch + 74
    d.text((M - 4, hy), "No signal.", font=F_BOLD(132), fill=WHITE)
    d.text((M - 4, hy + 148), "No problem.", font=F_BOLD(132), fill=YELLOW)

    sy = hy + 148 + 168
    d.text((M, sy), "Turn-by-turn GPS that lives on your Cardputer.", font=F_REG(42), fill=SOFT)
    d.text((M, sy + 60), "Maps, routes and voice work without a phone or a network.", font=F_REG(42), fill=MUTED)

    items = [
        ("Offline maps & routing", "Download your area once with O-NAV Sync.", YELLOW),
        ("Spoken directions", "Clear voice turns, right in your pocket.", GREEN),
        ("Walk · Bike · Drive", "Three modes on one small device.", CYAN),
        ("Hands-free keys", "Big keys. No touchscreen needed.", ORANGE),
        ("No account. No cloud.", "No SIM. No sign-in. No tracking.", MINT),
        ("Open source · MIT", "Free to use, change and share.", YELLOW),
    ]
    gy = sy + 60 + 100
    tw = (W - 2 * M - 24) // 2
    th = 152
    for i, (t1, t2, col) in enumerate(items):
        col_i = i % 2
        row_i = i // 2
        x = M + col_i * (tw + 24)
        y = gy + row_i * (th + 20)
        rrect(base, (x, y, x + tw, y + th), 24, fill=(255, 255, 255, 13), outline=(255, 255, 255, 44), width=2)
        rrect(base, (x + 22, y + 28, x + 30, y + th - 28), 4, fill=col + (255,))
        d = ImageDraw.Draw(base)
        f_title = F_BOLD(36)
        while text_w(f_title, t1) > tw - 92:
            f_title = F_BOLD(f_title.size - 2)
        d.text((x + 54, y + 24), t1, font=f_title, fill=WHITE)
        f_desc = F_REG(26)
        while text_w(f_desc, t2) > tw - 92:
            f_desc = F_REG(f_desc.size - 2)
        d.text((x + 54, y + 82), t2, font=f_desc, fill=MUTED)

    footer(base, H - 112)
    return base


def poster_collage(ms):
    base = make_background([
        (1450, 160, 700, 520, GREEN, 0.17),
        (160, 2300, 760, 600, YELLOW, 0.16),
        (1500, 2100, 520, 460, CYAN, 0.10),
    ])
    top_pill(base)
    brand_row(base, 92)

    # big card: full device, "Turn right in 30yd"
    cw = W - 2 * M
    ch = 760
    big = make_card(ms[2760], (140, 500, 5980, 500 + int(5840 * ch / cw)), (cw, ch),
                    radius=36, border=(255, 255, 255, 60), border_w=3,
                    gamma=0.95, color=1.04, bright=0.98, contrast=1.05)
    paste_card(base, big, (M, 216), glow=(GREEN, 0.13, 70, 6))
    caption_chip(base, (M + 30, 216 + ch - 30 - 62), "Turn right in 30yd", F_MONO(29), accent=YELLOW)

    # two small cards side by side
    sw = (cw - 28) // 2
    sh = 520
    y2 = 216 + ch + 28
    small1 = make_card(ms[2758], (760, 40, 5760, 40 + int(5000 * sh / sw)), (sw, sh),
                       radius=32, border=(255, 255, 255, 60), border_w=3,
                       gamma=0.84, color=1.04, bright=0.98, contrast=1.08)
    small2 = make_card(ms[2762], (160, 160, 5060, 160 + int(4900 * sh / sw)), (sw, sh),
                       radius=32, border=(255, 255, 255, 60), border_w=3,
                       gamma=0.95, color=1.03, bright=0.98, contrast=1.05)
    paste_card(base, small1, (M, y2), glow=(YELLOW, 0.10, 50, 4))
    paste_card(base, small2, (M + sw + 28, y2), glow=(CYAN, 0.10, 50, 4))
    caption_chip(base, (M + 24, y2 + sh - 24 - 56), "Go straight in 90yd", F_MONO(25), accent=GREEN)
    caption_chip(base, (M + sw + 28 + 24, y2 + sh - 24 - 56), "Rerouting…", F_MONO(25), accent=ORANGE)

    d = ImageDraw.Draw(base)
    hy = y2 + sh + 82
    d.text((M - 4, hy), "Every turn.", font=F_BOLD(120), fill=WHITE)
    d.text((M - 4, hy + 132), "In your pocket.", font=F_BOLD(120), fill=YELLOW)
    ty = hy + 132 + 156 + 18
    d.text((M, ty), "See it on screen. Hear it in your ear. No phone needed.", font=F_REG(40), fill=SOFT)
    ty += 68
    d.text((M, ty), "Straight on. Turn. Reroute. Walk, bike or drive.", font=F_REG(40), fill=MUTED)

    fnt = F_MONO(24)
    x = M
    py = ty + 68 + 36
    for text in ("VOICE-GUIDED", "HANDS-FREE", "OFFLINE MAPS", "OPEN SOURCE · MIT"):
        w = int(text_w(fnt, text, 2.0) + 48)
        if x + w > W - M:
            break
        box = pill(base, (x, py), text, fnt, SOFT + (255,), (255, 255, 255, 14), pad_x=24, pad_y=15,
                   outline=(255, 255, 255, 46), tracking=2.0)
        x = box[2] + 16

    footer(base, H - 112)
    return base


def poster_terminal(ms):
    base = make_background([
        (1420, 200, 720, 560, YELLOW, 0.18),
        (190, 2250, 760, 580, GREEN, 0.17),
    ])
    top_pill(base)
    brand_row(base, 92)

    cw = W - 2 * M
    ch = 880
    card = make_card(ms[2760], (0, 80, 6000, 80 + int(6000 * ch / cw)), (cw, ch),
                     radius=36, border=(255, 255, 255, 60), border_w=3,
                     gamma=0.95, color=1.04, bright=0.98, contrast=1.05, tilt=1.0)
    pw, ph = card.size
    paste_card(base, card, ((W - pw) // 2, 206), glow=(YELLOW, 0.15, 70, 6))

    px, py = M, 206 + ph + 62
    pw2 = W - 2 * M
    lines = [
        ("status", "green"),
        ("PHONE ........... not needed", "text"),
        ("SIGNAL .......... not needed", "text"),
        ("CLOUD ........... not needed", "text"),
        ("MAPS ............ offline", "text"),
        ("VOICE ........... on board", "text"),
        ("MODES ........... walk · bike · drive", "text"),
        ("LICENCE ......... MIT", "text"),
    ]
    lh = 62
    head_h = 62
    pad_b = 26
    ph2 = head_h + 22 + lh * len(lines) + pad_b
    rrect(base, (px, py, px + pw2, py + ph2), 28, fill=(8, 13, 19, 235), outline=(255, 255, 255, 42), width=2)

    ov = Image.new("RGBA", base.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(ov)
    for i, col in enumerate((ORANGE, YELLOW, GREEN)):
        d.ellipse((px + 30 + i * 30, py + 24, px + 48 + i * 30, py + 42), fill=col + (255,))
    draw_track(d, (px + pw2 - 30, py + 20), "O-NAV · PocketPilot", F_MONO(24), MUTED + (255,), tracking=1.6, anchor="r")
    d.line([(px + 1, py + head_h), (px + pw2 - 1, py + head_h)], fill=(255, 255, 255, 34), width=2)

    ty = py + head_h + 22
    f = F_MONO(35)
    for text, kind in lines:
        if kind == "green":
            prompt = "O-NAV:/ $ "
            draw_track(d, (px + 36, ty), prompt, f, GREEN + (255,), tracking=0.5)
            draw_track(d, (px + 36 + text_w(f, prompt, 0.5), ty), text, f, WHITE + (255,), tracking=0.5)
        else:
            label, value = text.split(" ", 1)
            label = label.rstrip(".")
            dots = text[len(label):len(text) - len(value)]
            xx = px + 36
            d.text((xx, ty), label, font=f, fill=SOFT + (255,))
            xx += text_w(f, label, 0) + 14
            d.text((xx, ty), dots, font=f, fill=DIM + (255,))
            xx += text_w(f, dots, 0) + 14
            col = YELLOW if value in ("not needed", "offline", "on board", "MIT") else WHITE
            d.text((xx, ty), value, font=f, fill=col + (255,))
        ty += lh
    base.alpha_composite(ov)

    d = ImageDraw.Draw(base)
    hy = py + ph2 + 76
    f_big, _ = fit_font("Your city in your pocket.", F_BOLD, pw2, 104, tracking=-1.5)
    d.text((M - 3, hy), "Your city in your pocket.", font=f_big, fill=WHITE)
    d.text((M - 3, hy + 122), "Small device. Big navigation.", font=F_BOLD(74), fill=YELLOW)

    footer(base, H - 112)
    return base


def poster_route(ms):
    base = make_background([
        (1410, 170, 740, 560, YELLOW, 0.20),
        (170, 2290, 760, 580, GREEN, 0.16),
        (1470, 2180, 560, 460, CYAN, 0.10),
    ])
    top_pill(base)
    brand_row(base, 92)

    # real photo IMG_2763: straight-on close-up, "Routing - Bank Of England Museum"
    cw = W - 2 * M
    ch = 864
    card = make_card(ms[2763], (2080, 1420, 4460, 1420 + int(2380 * ch / cw)), (cw, ch),
                     radius=36, border=(255, 255, 255, 60), border_w=3,
                     gamma=1.0, color=1.02, bright=1.0, contrast=1.02, sharp=1.22, auto=True)
    paste_card(base, card, (M, 226), glow=(YELLOW, 0.16, 70, 6))
    d = ImageDraw.Draw(base)
    draw_track(d, (W - M, 226 + ch + 14), "REAL DEVICE · REAL SCREEN", F_MONO(20), MUTED, tracking=2.2, anchor="r")

    hy = 226 + ch + 90
    d.text((M - 4, hy), "Pick a place.", font=F_BOLD(136), fill=WHITE)
    d.text((M - 4, hy + 152), "It finds the way.", font=F_BOLD(136), fill=YELLOW)

    sy = hy + 152 + 176
    d.text((M, sy), "Type a name. Pick the place. O-NAV builds the route.", font=F_REG(42), fill=SOFT)
    d.text((M, sy + 62), "Walk, bike or drive. Maps stay offline on the device.", font=F_REG(42), fill=MUTED)

    # key steps: 1 Search, 2 Pick, 3 Go
    fnt = F_MONO(28)
    x = M
    py = sy + 62 + 92
    for num, label, col in (("1", "SEARCH", YELLOW), ("2", "PICK", CYAN), ("3", "GO", GREEN)):
        box = pill(base, (x, py), num, F_MONO(28), (10, 14, 19), col + (255,), pad_x=18, pad_y=16, tracking=0)
        # coloured key chip, then plain label pill
        white = pill(base, (box[2] + 12, py), label, fnt, WHITE + (255,), (255, 255, 255, 14), pad_x=24, pad_y=16,
                     outline=(255, 255, 255, 46), tracking=2.2)
        x = white[2] + 22
        if x > W - M:
            break

    # feature pills
    fnt = F_MONO(25)
    x = M
    py += 76 + 26
    for text in ("VOICE-GUIDED", "HANDS-FREE", "OFFLINE MAPS", "OPEN SOURCE · MIT"):
        w = int(text_w(fnt, text, 2.2) + 52)
        if x + w > W - M:
            break
        px_right = pill(base, (x, py), text, fnt, SOFT + (255,), (255, 255, 255, 14), pad_x=26, pad_y=16,
                        outline=(255, 255, 255, 46), tracking=2.2)
        x = px_right[2] + 18

    band_y = H - 112 - 40 - 148
    rrect(base, (M, band_y, W - M, band_y + 148), 30, fill=YELLOW + (255,))
    d = ImageDraw.Draw(base)
    d.text((M + 40, band_y + 30), "Get it free on GitHub", font=F_BOLD(46), fill=(10, 14, 19))
    url = "github.com/1Captain101/pocketpilot"
    f_url, _ = fit_font(url, F_MONO, W - 2 * M - 80, 36, min_size=20)
    d.text((M + 40, band_y + 96), url, font=f_url, fill=(10, 14, 19))

    footer(base, H - 112)
    return base


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    # one master per photo, tuned for the dark room light (skip photos that are not present)
    gammas = {2758: 0.50, 2759: 0.55, 2760: 0.55, 2761: 0.55, 2762: 0.55, 2763: 0.44}
    ms = {}
    for idx, g in gammas.items():
        if os.path.exists(os.path.join(PHOTO_DIR, f"IMG_{idx}.JPG")):
            ms[idx] = make_master(idx, g, auto=(idx != 2763))
    jobs = [
        ("poster-1-pocketpilot.png", poster_hero),
        ("poster-2-no-signal.png", poster_nosignal),
        ("poster-3-every-turn.png", poster_collage),
        ("poster-4-terminal.png", poster_terminal),
        ("poster-5-route.png", poster_route),
    ]
    only = os.environ.get("ONLY")
    for name, fn in jobs:
        if only and only not in name:
            continue
        try:
            img = fn(ms).convert("RGB")
        except FileNotFoundError as e:
            print("skip", name, "-", e)
            continue
        out = os.path.join(OUT_DIR, name)
        img.save(out, "PNG", optimize=True)
        print("wrote", out, img.size)


if __name__ == "__main__":
    main()
