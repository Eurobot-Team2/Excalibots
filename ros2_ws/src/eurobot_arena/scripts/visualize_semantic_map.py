
from pathlib import Path
import math

import yaml
from PIL import Image, ImageDraw, ImageFont


# Resolve paths from the workspace root.
ROOT = Path(__file__).resolve().parents[3]

YAML_FILE = ROOT / "src/eurobot_arena/config/arena_geometry.yaml"
IMAGE_FILE = ROOT / "src/eurobot_arena/assets/table.png"
OUTPUT_FILE = ROOT / "src/eurobot_arena/assets/semantic_arena.png"

# Original image: 3000 x 2000 pixels.
IMAGE_WIDTH = 3000
IMAGE_HEIGHT = 2000

# Colours (RGBA).
COLORS = {
    "quarry": (255, 145, 0, 210),
    "wall_yellow": (255, 205, 0, 210),
    "wall_blue": (30, 110, 255, 210),
    "tower": (170, 70, 220, 210),
    "throne_yellow": (255, 220, 0, 220),
    "throne_blue": (30, 110, 255, 220),
    "sima_yellow": (255, 230, 100, 210),
    "sima_blue": (100, 170, 255, 210),
    "moat": (0, 190, 190, 210),
}

def world_to_pixel(x, y):
    """Convert arena world coordinates (m) to image pixels."""
    px = (x + 1.5) * 1000.0
    py = (1.0 - y) * 1000.0
    return px, py


def rotated_rectangle(cx, cy, width, height, yaw_deg):
    """Return rectangle corners in image pixel coordinates."""
    angle = math.radians(yaw_deg)

    corners = [
        (-width / 2, -height / 2),
        ( width / 2, -height / 2),
        ( width / 2,  height / 2),
        (-width / 2,  height / 2),
    ]

    points = []

    for dx, dy in corners:
        # Rotate in world coordinates.
        x = cx + dx * math.cos(angle) - dy * math.sin(angle)
        y = cy + dx * math.sin(angle) + dy * math.cos(angle)

        points.append(world_to_pixel(x, y))

    return points


def load_font(size):
    candidates = [
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
        "/usr/share/fonts/truetype/liberation2/LiberationSans-Bold.ttf",
    ]

    for path in candidates:
        if Path(path).exists():
            return ImageFont.truetype(path, size)

    return ImageFont.load_default()


def draw_label(draw, xy, text, font):
    """Draw a readable label with a dark background."""
    x, y = xy
    bbox = draw.textbbox((0, 0), text, font=font)

    width = bbox[2] - bbox[0]
    height = bbox[3] - bbox[1]

    padding = 5

    draw.rounded_rectangle(
        (
            x - width / 2 - padding,
            y - height / 2 - padding,
            x + width / 2 + padding,
            y + height / 2 + padding,
        ),
        radius=5,
        fill=(20, 20, 20, 220),
    )

    draw.text(
        (x - width / 2, y - height / 2 - bbox[1]),
        text,
        font=font,
        fill=(255, 255, 255, 255),
    )


def draw_rectangle_zone(draw, zone, color, font):
    cx, cy = zone["centre"]
    width, height = zone["size"]
    yaw = float(zone.get("yaw_deg", 0.0))

    polygon = rotated_rectangle(cx, cy, width, height, yaw)

    draw.polygon(polygon, fill=color)
    draw.line(polygon + [polygon[0]], fill=(20, 20, 20, 255), width=4)

    label_position = world_to_pixel(cx, cy)
    draw_label(draw, label_position, zone["label"], font)


def main():
    with YAML_FILE.open(encoding="utf-8") as stream:
        data = yaml.safe_load(stream)

    base = Image.open(IMAGE_FILE).convert("RGBA")

    if base.size != (IMAGE_WIDTH, IMAGE_HEIGHT):
        raise ValueError(f"Unexpected image dimensions: {base.size}")

    overlay = Image.new("RGBA", base.size, (0, 0, 0, 0))
    draw = ImageDraw.Draw(overlay)

    font = load_font(27)

    # -------------------------------------------------
    # 1. Quarry locations: S01-S10
    # -------------------------------------------------
    for zone in data["stones"]["quarries"]["stacks"]:
        x, y = zone["position"]
        px, py = world_to_pixel(x, y)

        radius = 22

        draw.ellipse(
            (px-radius, py-radius, px+radius, py+radius),
            fill=COLORS["quarry"],
            outline=(20, 20, 20, 255),
            width=4,
        )

        draw_label(draw, (px, py - 38), zone["label"], font)

    # -------------------------------------------------
    # 2. Throne rooms: TR-Y and TR-B
    # -------------------------------------------------
    throne_data = data["throne_rooms"]

    for team, zone in throne_data["zones"].items():
        width, height = throne_data["svg_measured_size"][team]

        visual_zone = {
            "centre": zone["centre"],
            "size": [width, height],
            "yaw_deg": zone.get("yaw_deg", 0.0),
            "label": zone["label"],
        }

        color = COLORS[f"throne_{team}"]
        draw_rectangle_zone(draw, visual_zone, color, font)

    # -------------------------------------------------
    # 3. SIMA starting areas
    # -------------------------------------------------
    for zone in data["sima_starting_areas"]["zones"]:
        color = COLORS[f"sima_{zone['team']}"]
        draw_rectangle_zone(draw, zone, color, font)

    # -------------------------------------------------
    # 4. Moat areas
    # -------------------------------------------------
    moat_data = data["moat_areas"]
    moat_width, moat_height = moat_data["svg_measured_size"]

    for zone in moat_data["zones"]:
        visual_zone = {
            "centre": zone["centre"],
            "size": [moat_width, moat_height],
            "yaw_deg": zone.get("yaw_deg", 0.0),
            "label": zone["label"],
        }

        draw_rectangle_zone(
            draw, visual_zone, COLORS["moat"], font
        )

    # -------------------------------------------------
    # 5. Wall construction zones
    # -------------------------------------------------
    for zone in data["construction_zones"]["wall_zones"]:
        color = COLORS[f"wall_{zone['team']}"]
        draw_rectangle_zone(draw, zone, color, font)

    # -------------------------------------------------
    # 6. Tower construction zones
    # -------------------------------------------------
    for zone in data["construction_zones"]["tower_zones"]:
        cx, cy = zone["centre"]
        radius = float(zone["svg_radius"]) * 1000.0

        px, py = world_to_pixel(cx, cy)

        draw.ellipse(
            (px-radius, py-radius, px+radius, py+radius),
            fill=COLORS["tower"],
            outline=(20, 20, 20, 255),
            width=4,
        )

        draw_label(draw, (px, py), zone["label"], font)

    # Composite overlay over the original image.
    result = Image.alpha_composite(base, overlay).convert("RGB")
    result.save(OUTPUT_FILE, quality=95)

    print("Semantic map generated successfully.")
    print(f"Input image: {IMAGE_FILE}")
    print(f"Output image: {OUTPUT_FILE}")
    print(f"Image dimensions: {result.size}")
    print("Expected semantic labels: 40")


if __name__ == "__main__":
    main()
