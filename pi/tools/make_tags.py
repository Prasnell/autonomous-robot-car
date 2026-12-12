#!/usr/bin/env python3
"""Printable AprilTags (tag36h11) for home and the doorway, as PDFs at exact size.

Large tags: 10 x 10 cells of 1.6 in (40.64 mm), black square 8 cells = 325.1 mm, the whole tag 16 in square with
its white border, split into 4 tiles of 8 x 8 in on 4 Letter pages. The tile edges fall on cell edges. Read across
a room: the camera (fx 411 px) sees the black square as 27 px at 5 m and 45 px at 3 m; tag36h11 needs about 16 to 20.
Small tags: one Letter page each, black square 162.6 mm (half size): test_home tag 10 and, from 2026-11-08, the
anchor tags 11, 12 and 13 (pose correction only), all the same size. Each small page has a size check under the tag:
the black square's expected edge in mm and a 100 mm ruler bar, so a printer that scaled the page shows at once.

Print at 100% ("actual size", no fit to page). Trim each tile on its outer dashed line, tape the four edge to edge
on stiff card in the order printed on them, and mount the tag flat and upright, its center 22 cm above the floor
(the camera is 8.7 cm up and sees 20 degrees down to 31 up: at 22 cm the whole tag stays in view from about 0.8 m). Measure the black square: it must be 325 mm
(163 for the test tags). Roles and sizes: pi/config/tags.yaml.

Usage:
  python3 pi/tools/make_tags.py               # writes docs/tags/*.pdf
  python3 pi/tools/make_tags.py --out /tmp/tags
  python3 pi/tools/make_tags.py --anchors      # only the anchor tags 11, 12, 13 (and tag 10 again)
"""

import argparse
import sys
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

DPI = 300
LETTER = (int(8.5 * DPI), int(11 * DPI))
CELL_PX = int(1.6 * DPI)                 # large tags: 480 px a cell at 300 dpi
SMALL_CELL_PX = CELL_PX // 2             # small tags: 240 px = 0.8 in = 20.32 mm a cell
OUT = Path(__file__).resolve().parents[2] / "docs" / "tags"
MM_PX = DPI / 25.4                       # page pixels per mm
RULER_MM = 100                           # the size check's ruler bar
SMALL_TAGS = ((10, "test_home"), (11, "anchor"), (12, "anchor"), (13, "anchor"))


def black_mm(cell_px):
    """The black square's edge in mm: 8 cells (tags.yaml size_mm)."""
    return 8 * cell_px / MM_PX


def tag_image(tag_id, cell_px):
    """10 x 10 cells: the 8 x 8 black-bordered tag plus one white cell all round, as a PIL image."""
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    inner = cv2.aruco.generateImageMarker(d, tag_id, 8 * cell_px, borderBits=1)
    img = np.full((10 * cell_px, 10 * cell_px), 255, np.uint8)
    img[cell_px:9 * cell_px, cell_px:9 * cell_px] = inner
    return Image.fromarray(img)


def font(size):
    try:
        return ImageFont.truetype("DejaVuSans.ttf", size)
    except OSError:
        return ImageFont.load_default()


def page(tile, text):
    p = Image.new("L", LETTER, 255)
    x0 = (LETTER[0] - tile.width) // 2
    y0 = int(1.5 * DPI)
    p.paste(tile, (x0, y0))
    dr = ImageDraw.Draw(p)
    for k in range(0, tile.width, 40):            # dashed trim line round the tile
        for a, b in (((x0 + k, y0 - 2), (x0 + k + 20, y0 - 2)),
                     ((x0 + k, y0 + tile.height + 1), (x0 + k + 20, y0 + tile.height + 1))):
            dr.line([a, b], fill=0, width=2)
    for k in range(0, tile.height, 40):
        for a, b in (((x0 - 2, y0 + k), (x0 - 2, y0 + k + 20)),
                     ((x0 + tile.width + 1, y0 + k), (x0 + tile.width + 1, y0 + k + 20))):
            dr.line([a, b], fill=0, width=2)
    dr.multiline_text((int(0.4 * DPI), int(0.4 * DPI)), text, fill=0, font=font(42), spacing=10)
    return p


def size_check(p, y, cell_px):
    """Draw the size check at row y of page p: a RULER_MM bar with 10 mm ticks and the expected black square."""
    dr = ImageDraw.Draw(p)
    x0 = int(0.75 * DPI)
    x1 = x0 + round(RULER_MM * MM_PX)
    dr.rectangle([x0, y, x1, y + 6], fill=0)
    for k in range(RULER_MM // 10 + 1):
        x = x0 + round(k * 10 * MM_PX)
        dr.rectangle([x - 2, y - (40 if k % 5 == 0 else 22), x + 2, y], fill=0)
    edge = black_mm(cell_px)
    dr.multiline_text((x1 + int(0.25 * DPI), y - 60),
                      f"SIZE CHECK. Bar: exactly {RULER_MM} mm.\nBlack square edge: {edge:.1f} mm (tags.yaml size_mm).\n"
                      "Off by more than 1 mm: the printer scaled it.", fill=0, font=font(34), spacing=8)
    return x0, x1


def small_page(tag_id, role):
    """One Letter page: a small tag (black square black_mm(SMALL_CELL_PX)) with its size check below it."""
    img = tag_image(tag_id, SMALL_CELL_PX)
    what = "ANCHOR tag (pose correction only, never a target)" if role == "anchor" else f"{role.upper()} tag"
    p = page(img, f"{what}, tag36h11 id {tag_id}, one page.\nPrint at 100% (Actual size, no fit to page). "
                  f"Black square: {black_mm(SMALL_CELL_PX):.1f} mm.\nTape flat on the wall, centre 280 mm above the floor.")
    size_check(p, int(1.5 * DPI) + img.height + int(0.55 * DPI), SMALL_CELL_PX)
    return p


def small_name(tag_id, role):
    return f"{role}_tag36h11_id{tag_id}_163mm.pdf"


def write_pdf(pages, path):
    pages = [p.convert("RGB") for p in pages]
    pages[0].save(path, save_all=True, append_images=pages[1:], resolution=DPI)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path, default=OUT)
    ap.add_argument("--anchors", action="store_true", help="only the small tags (10 and the anchors 11 to 13)")
    args = ap.parse_args(argv)
    args.out.mkdir(parents=True, exist_ok=True)
    made = []
    for tag_id, role in () if args.anchors else ((0, "home"), (1, "doorway")):
        img = tag_image(tag_id, CELL_PX)
        half = img.width // 2
        pages = []
        for k, (name, box) in enumerate((("top left", (0, 0)), ("top right", (half, 0)),
                                         ("bottom left", (0, half)), ("bottom right", (half, half)))):
            tile = img.crop((box[0], box[1], box[0] + half, box[1] + half))
            pages.append(page(tile, f"{role.upper()} tag, tag36h11 id {tag_id}: tile {k + 1} of 4, {name.upper()}\n"
                              "Print at 100%. Trim on the dashed line, tape the 4 tiles edge to edge.\n"
                              "Black square when assembled: 325 mm (pi/config/tags.yaml size_mm 325.1)."))
        path = args.out / f"{role}_tag36h11_id{tag_id}_325mm_4pages.pdf"
        write_pdf(pages, path)
        made.append(path)
    for tag_id, role in SMALL_TAGS:
        path = args.out / small_name(tag_id, role)
        write_pdf([small_page(tag_id, role)], path)
        made.append(path)
    for p in made:
        print(p)
    return 0


if __name__ == "__main__":
    sys.exit(main())
