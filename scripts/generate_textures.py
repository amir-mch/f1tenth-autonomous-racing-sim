#!/usr/bin/env python3
"""
Production Texture Generator for Arak University of Technology F1TENTH Circuit.
Uses the official uploaded logo (/home/amir/.gemini/antigravity/brain/86e7c4c9-9c1c-4a96-8284-b887f10f43f9/.user_uploaded/media_1792490702535.png).
Generates:
1. arakut_logo.png (Clean antialiased official university emblem with transparent alpha)
2. arakut_billboard.png (2048x512 Grand Prix circuit overhead gantry billboard)
3. arakut_welcome.png (1024x512 Campus entrance welcome monument)
4. arakut_tunnel.png (1024x256 Tunnel portal arch banner with safety chevrons)
5. arakut_bridge.png (1024x256 Bridge overpass banner)
"""

import os
import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

SRC_LOGO_PATH = "/home/amir/.gemini/antigravity/brain/86e7c4c9-9c1c-4a96-8284-b887f10f43f9/.user_uploaded/media_1792490702535.png"
TEXTURES_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "../textures"))
WORLDS_TEXTURES_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "../worlds/textures"))

def get_transparent_logo():
    src = cv2.imread(SRC_LOGO_PATH, cv2.IMREAD_UNCHANGED)
    b, g, r, _ = cv2.split(src)
    gray = cv2.cvtColor(src[:, :, :3], cv2.COLOR_BGR2GRAY)
    diff = 255.0 - gray
    alpha = np.clip(diff * 4.5, 0, 255).astype(np.uint8)
    rgba = cv2.merge([b, g, r, alpha])
    return Image.fromarray(cv2.cvtColor(rgba, cv2.COLOR_BGRA2RGBA))

def get_logo_badge(size=420):
    logo = get_transparent_logo()
    badge = Image.new("RGBA", (size, size), (0, 0, 0, 0))
    draw = ImageDraw.Draw(badge)
    
    # Outer gold circle
    draw.ellipse([(2, 2), (size - 3, size - 3)], fill=(255, 255, 255, 255), outline=(229, 181, 55, 255), width=max(3, int(size * 0.02)))
    # Inner navy ring
    draw.ellipse([(int(size * 0.035), int(size * 0.035)), (size - 1 - int(size * 0.035), size - 1 - int(size * 0.035))], outline=(10, 25, 60, 255), width=max(2, int(size * 0.01)))
    
    # Paste logo centered inside badge
    logo_w, logo_h = logo.size
    target_w = int(size * 0.82)
    target_h = int(target_w * (logo_h / float(logo_w)))
    logo_res = logo.resize((target_w, target_h), Image.Resampling.LANCZOS)
    
    paste_x = (size - target_w) // 2
    paste_y = (size - target_h) // 2
    badge.paste(logo_res, (paste_x, paste_y), logo_res)
    return badge

def create_billboard_texture():
    width, height = 2048, 512
    img = Image.new("RGB", (width, height), (8, 18, 36))
    draw = ImageDraw.Draw(img)

    for y in range(height):
        factor = y / float(height)
        r = int(8 * (1.0 - factor) + 16 * factor)
        g = int(18 * (1.0 - factor) + 34 * factor)
        b = int(36 * (1.0 - factor) + 68 * factor)
        draw.line([(0, y), (width, y)], fill=(r, g, b))

    for x in range(0, width, 64):
        draw.line([(x, 0), (x, height)], fill=(15, 32, 60), width=1)
    for y in range(0, height, 64):
        draw.line([(0, y), (width, y)], fill=(15, 32, 60), width=1)

    gold = (229, 181, 55)
    royal_blue = (30, 58, 138)
    cyan = (0, 210, 255)
    white = (255, 255, 255)

    draw.rectangle([(0, 0), (width, 14)], fill=gold)
    draw.rectangle([(0, 14), (width, 22)], fill=royal_blue)
    draw.rectangle([(0, height - 22), (width, height - 14)], fill=royal_blue)
    draw.rectangle([(0, height - 14), (width, height)], fill=gold)

    badge_size = 400
    badge = get_logo_badge(badge_size)
    img.paste(badge, (75, 56), badge)
    img.paste(badge, (width - 75 - badge_size, 56), badge)

    font_fa = ImageFont.truetype("/usr/share/fonts/truetype/noto/NotoSansArabic-Bold.ttf", 80)
    font_en = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 44)
    font_sub_en = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 26)

    cx = width // 2
    text_fa = "دانشگاه صنعتی اراک"
    bbox_fa = draw.textbbox((0, 0), text_fa, font=font_fa, direction="rtl")
    w_fa = bbox_fa[2] - bbox_fa[0]
    draw.text((cx - w_fa // 2, 70), text_fa, font=font_fa, fill=white, direction="rtl")

    draw.line([(cx - 400, 195), (cx + 400, 195)], fill=gold, width=4)
    draw.polygon([(cx - 8, 195 - 6), (cx + 8, 195 - 6), (cx, 195 + 6)], fill=cyan)

    text_en = "ARAK UNIVERSITY OF TECHNOLOGY"
    bbox_en = draw.textbbox((0, 0), text_en, font=font_en)
    w_en = bbox_en[2] - bbox_en[0]
    draw.text((cx - w_en // 2, 225), text_en, font=font_en, fill=gold)

    text_sub = "F1TENTH AUTONOMOUS RACING CIRCUIT • RESEARCH & INNOVATION LAB"
    bbox_sub = draw.textbbox((0, 0), text_sub, font=font_sub_en)
    w_sub = bbox_sub[2] - bbox_sub[0]
    draw.text((cx - w_sub // 2, 310), text_sub, font=font_sub_en, fill=cyan)

    draw.rectangle([(cx - 300, 375), (cx + 300, 415)], fill=(12, 28, 55), outline=gold, width=2)
    font_badge = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 20)
    badge_txt = "AUT AUTONOMOUS VEHICLE TESTBED"
    b_box = draw.textbbox((0, 0), badge_txt, font=font_badge)
    b_w = b_box[2] - b_box[0]
    draw.text((cx - b_w // 2, 385), badge_txt, font=font_badge, fill=white)

    for d in [TEXTURES_DIR, WORLDS_TEXTURES_DIR]:
        os.makedirs(d, exist_ok=True)
        img.save(os.path.join(d, "arakut_billboard.png"), quality=95)
    print("Generated new arakut_billboard.png successfully.")

def create_welcome_texture():
    width, height = 1024, 512
    img = Image.new("RGB", (width, height), (10, 22, 42))
    draw = ImageDraw.Draw(img)

    for y in range(height):
        factor = y / float(height)
        r = int(10 * (1.0 - factor) + 20 * factor)
        g = int(22 * (1.0 - factor) + 40 * factor)
        b = int(42 * (1.0 - factor) + 75 * factor)
        draw.line([(0, y), (width, y)], fill=(r, g, b))

    gold = (229, 181, 55)
    royal_blue = (30, 58, 138)
    cyan = (0, 210, 255)
    white = (255, 255, 255)

    draw.rectangle([(0, 0), (width - 1, height - 1)], outline=gold, width=8)
    draw.rectangle([(12, 12), (width - 13, height - 13)], outline=royal_blue, width=3)

    badge_size = 200
    badge = get_logo_badge(badge_size)
    cx = width // 2
    img.paste(badge, (cx - badge_size // 2, 35), badge)

    font_fa = ImageFont.truetype("/usr/share/fonts/truetype/noto/NotoSansArabic-Bold.ttf", 50)
    font_en = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 28)
    font_sub_fa = ImageFont.truetype("/usr/share/fonts/truetype/noto/NotoSansArabic-Bold.ttf", 26)
    font_sub_en = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 20)

    text_fa = "دانشگاه صنعتی اراک"
    bbox_fa = draw.textbbox((0, 0), text_fa, font=font_fa, direction="rtl")
    w_fa = bbox_fa[2] - bbox_fa[0]
    draw.text((cx - w_fa // 2, 260), text_fa, font=font_fa, fill=white, direction="rtl")

    draw.line([(cx - 240, 330), (cx + 240, 330)], fill=gold, width=3)

    text_en = "ARAK UNIVERSITY OF TECHNOLOGY"
    bbox_en = draw.textbbox((0, 0), text_en, font=font_en)
    w_en = bbox_en[2] - bbox_en[0]
    draw.text((cx - w_en // 2, 345), text_en, font=font_en, fill=gold)

    text_sub1 = "مجتمع مسابقات بین‌المللی خودروهای خودران"
    bbox_sub1 = draw.textbbox((0, 0), text_sub1, font=font_sub_fa, direction="rtl")
    w_sub1 = bbox_sub1[2] - bbox_sub1[0]
    draw.text((cx - w_sub1 // 2, 395), text_sub1, font=font_sub_fa, fill=(220, 235, 255), direction="rtl")

    text_sub2 = "F1TENTH AUTONOMOUS RACING CIRCUIT"
    bbox_sub2 = draw.textbbox((0, 0), text_sub2, font=font_sub_en)
    w_sub2 = bbox_sub2[2] - bbox_sub2[0]
    draw.text((cx - w_sub2 // 2, 440), text_sub2, font=font_sub_en, fill=cyan)

    for d in [TEXTURES_DIR, WORLDS_TEXTURES_DIR]:
        os.makedirs(d, exist_ok=True)
        img.save(os.path.join(d, "arakut_welcome.png"), quality=95)
    print("Generated new arakut_welcome.png successfully.")

def create_tunnel_texture():
    width, height = 1024, 256
    img = Image.new("RGB", (width, height), (15, 20, 30))
    draw = ImageDraw.Draw(img)

    stripe_w = 32
    for x in range(-height, width + height, stripe_w * 2):
        draw.polygon([(x, 0), (x + stripe_w, 0), (x - 24 + stripe_w, 24), (x - 24, 24)], fill=(255, 190, 0))
        draw.polygon([(x, height - 24), (x + stripe_w, height - 24), (x - 24 + stripe_w, height), (x - 24, height)], fill=(255, 190, 0))

    badge_size = 140
    badge = get_logo_badge(badge_size)
    img.paste(badge, (28, 58), badge)
    img.paste(badge, (width - 28 - badge_size, 58), badge)

    cx = width // 2
    font_fa = ImageFont.truetype("/usr/share/fonts/truetype/noto/NotoSansArabic-Bold.ttf", 38)
    font_en = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 24)

    text_fa = "تونل تحقیقاتی دانشگاه صنعتی اراک"
    bbox_fa = draw.textbbox((0, 0), text_fa, font=font_fa, direction="rtl")
    w_fa = bbox_fa[2] - bbox_fa[0]
    draw.text((cx - w_fa // 2, 50), text_fa, font=font_fa, fill=(255, 255, 255), direction="rtl")

    draw.line([(cx - 240, 120), (cx + 240, 120)], fill=(255, 190, 0), width=3)

    text_en = "AUT RESEARCH TUNNEL • HIGH SPEED SECTOR"
    bbox_en = draw.textbbox((0, 0), text_en, font=font_en)
    w_en = bbox_en[2] - bbox_en[0]
    draw.text((cx - w_en // 2, 140), text_en, font=font_en, fill=(255, 200, 50))

    for d in [TEXTURES_DIR, WORLDS_TEXTURES_DIR]:
        os.makedirs(d, exist_ok=True)
        img.save(os.path.join(d, "arakut_tunnel.png"), quality=95)
    print("Generated arakut_tunnel.png successfully.")

def create_bridge_texture():
    width, height = 1024, 256
    img = Image.new("RGB", (width, height), (8, 24, 52))
    draw = ImageDraw.Draw(img)

    gold = (229, 181, 55)
    cyan = (0, 210, 255)
    white = (255, 255, 255)

    draw.rectangle([(0, 0), (width, 10)], fill=cyan)
    draw.rectangle([(0, height - 10), (width, height)], fill=gold)

    badge_size = 140
    badge = get_logo_badge(badge_size)
    img.paste(badge, (28, 58), badge)
    img.paste(badge, (width - 28 - badge_size, 58), badge)

    cx = width // 2
    font_fa = ImageFont.truetype("/usr/share/fonts/truetype/noto/NotoSansArabic-Bold.ttf", 38)
    font_en = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 24)

    text_fa = "پل هوایی دانشگاه صنعتی اراک"
    bbox_fa = draw.textbbox((0, 0), text_fa, font=font_fa, direction="rtl")
    w_fa = bbox_fa[2] - bbox_fa[0]
    draw.text((cx - w_fa // 2, 50), text_fa, font=font_fa, fill=white, direction="rtl")

    draw.line([(cx - 240, 120), (cx + 240, 120)], fill=cyan, width=3)

    text_en = "AUT SKYWAY BRIDGE OVERPASS • ELEVATED SECTOR"
    bbox_en = draw.textbbox((0, 0), text_en, font=font_en)
    w_en = bbox_en[2] - bbox_en[0]
    draw.text((cx - w_en // 2, 140), text_en, font=font_en, fill=gold)

    for d in [TEXTURES_DIR, WORLDS_TEXTURES_DIR]:
        os.makedirs(d, exist_ok=True)
        img.save(os.path.join(d, "arakut_bridge.png"), quality=95)
    print("Generated arakut_bridge.png successfully.")

def create_asphalt_texture(size=1024):
    """Generates a photorealistic seamless dark racing asphalt texture."""
    np.random.seed(42)
    base = np.full((size, size, 3), [38, 40, 44], dtype=np.float32)
    
    # Fine aggregate noise
    fine_noise = np.random.normal(0, 10, (size, size, 1))
    
    # Medium aggregate noise with wrap for seamlessness
    med_raw = np.random.normal(0, 7, (size // 4, size // 4, 1))
    med_noise = np.repeat(np.repeat(med_raw, 4, axis=0), 4, axis=1)
    
    # Gravel aggregate chips and dark bitumen binder spots
    speck_mask = np.random.uniform(0, 1, (size, size, 1))
    specks = np.where(speck_mask > 0.965, np.random.uniform(18, 40, (size, size, 1)), 0.0)
    specks = np.where(speck_mask < 0.035, np.random.uniform(-25, -12, (size, size, 1)), specks)
    
    tex = base + fine_noise + med_noise + specks
    tex = np.clip(tex, 15, 80).astype(np.uint8)
    img = Image.fromarray(tex)
    
    for d in [TEXTURES_DIR, WORLDS_TEXTURES_DIR]:
        os.makedirs(d, exist_ok=True)
        img.save(os.path.join(d, "asphalt.png"), quality=95)
    print("Generated seamless asphalt.png successfully.")

def save_clean_logo():
    logo = get_transparent_logo()
    for d in [TEXTURES_DIR, WORLDS_TEXTURES_DIR]:
        os.makedirs(d, exist_ok=True)
        logo.save(os.path.join(d, "arakut_logo.png"))
    print("Saved clean arakut_logo.png.")

if __name__ == "__main__":
    save_clean_logo()
    create_billboard_texture()
    create_welcome_texture()
    create_tunnel_texture()
    create_bridge_texture()
    create_asphalt_texture()

