from __future__ import annotations

import argparse
import shutil
from pathlib import Path

from PIL import Image, ImageDraw


ANDROID_DENSITIES = {
    "mdpi": 1.0,
    "hdpi": 1.5,
    "xhdpi": 2.0,
    "xxhdpi": 3.0,
    "xxxhdpi": 4.0,
}


def resized(image: Image.Image, size: int) -> Image.Image:
    return image.resize((size, size), Image.Resampling.LANCZOS)


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate Android and Windows icons from the cat photo.")
    parser.add_argument("source", type=Path)
    parser.add_argument("project", type=Path)
    args = parser.parse_args()

    source = args.source.resolve()
    project = args.project.resolve()
    assets = project / "assets"
    android_res = project / "composeApp" / "src" / "androidMain" / "res"
    desktop_res = project / "composeApp" / "src" / "desktopMain" / "resources"
    assets.mkdir(parents=True, exist_ok=True)
    desktop_res.mkdir(parents=True, exist_ok=True)

    source_copy = assets / "cat-icon-source.jpg"
    if source != source_copy.resolve():
        shutil.copyfile(source, source_copy)

    with Image.open(source) as opened:
        photo = opened.convert("RGB")

    # Keep the supplied cat unchanged and crop around its face. The black padding
    # keeps both ears inside Android's adaptive-icon safe region.
    width, height = photo.size
    crop_size = int(min(width * 0.52, height * 0.78))
    center_x = int(width * 0.65)
    center_y = int(height * 0.42)
    left = max(0, min(width - crop_size, center_x - crop_size // 2))
    top = max(0, min(height - crop_size, center_y - crop_size // 2))
    cat_crop = photo.crop((left, top, left + crop_size, top + crop_size))

    master = Image.new("RGB", (1024, 1024), "black")
    fitted = resized(cat_crop, 820)
    master.paste(fitted, ((1024 - 820) // 2, (1024 - 820) // 2))
    master_path = assets / "cat-app-icon.png"
    master.save(master_path, "PNG", optimize=True)

    round_master = master.convert("RGBA")
    mask = Image.new("L", master.size, 0)
    ImageDraw.Draw(mask).ellipse((8, 8, 1015, 1015), fill=255)
    round_master.putalpha(mask)

    for density, scale in ANDROID_DENSITIES.items():
        output = android_res / f"mipmap-{density}"
        output.mkdir(parents=True, exist_ok=True)
        resized(master, round(48 * scale)).save(output / "ic_launcher.png", "PNG", optimize=True)
        resized(round_master, round(48 * scale)).save(
            output / "ic_launcher_round.png", "PNG", optimize=True
        )
        resized(master, round(108 * scale)).save(
            output / "ic_launcher_foreground.png", "PNG", optimize=True
        )

    resized(master, 256).save(desktop_res / "app-icon.png", "PNG", optimize=True)
    master.save(
        desktop_res / "app-icon.ico",
        format="ICO",
        sizes=[(16, 16), (24, 24), (32, 32), (48, 48), (64, 64), (128, 128), (256, 256)],
    )

    print(master_path)
    print(desktop_res / "app-icon.ico")


if __name__ == "__main__":
    main()
