"""Extract tightly cropped teaching figures from the locally rendered paper pages."""

from pathlib import Path
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
PAGES = ROOT / "tmp" / "pdfs"
OUT = ROOT / "docs" / "03_论文原理解读" / "assets"
OUT.mkdir(parents=True, exist_ok=True)

# Coordinates are in the 130-dpi page PNG coordinate system.
CROPS = {
    "fig03_control_architecture.png": ("page-06.png", (96, 215, 515, 800)),
    "table01_steer_difference.png": ("page-06.png", (552, 785, 982, 985)),
    "fig07_longitudinal_control.png": ("page-07.png", (130, 620, 480, 1060)),
    "fig08_ackermann_geometry.png": ("page-07.png", (602, 910, 970, 1335)),
    "table02_vehicle_parameters.png": ("page-09.png", (95, 380, 525, 955)),
    "table03_controller_parameters.png": ("page-09.png", (95, 950, 525, 1235)),
    "fig09_original_dlc_path.png": ("page-09.png", (600, 160, 955, 410)),
    "fig18_original_lateral_error.png": ("page-10.png", (610, 325, 965, 580)),
    "fig25_original_overtake_path.png": ("page-11.png", (610, 465, 955, 730)),
    "fig28_original_overtake_error.png": ("page-12.png", (125, 590, 505, 845)),
    "fig30_original_speed.png": ("page-12.png", (125, 1130, 510, 1430)),
}


def main() -> None:
    for name, (page, box) in CROPS.items():
        src = PAGES / page
        if not src.exists():
            raise FileNotFoundError(src)
        with Image.open(src) as image:
            crop = image.crop(box)
            crop.save(OUT / name, optimize=True)
        print(f"wrote {OUT / name}")


if __name__ == "__main__":
    main()
