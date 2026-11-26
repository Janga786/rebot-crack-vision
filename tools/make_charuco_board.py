"""tools/make_charuco_board.py — the printable ChArUco board for the hand-eye calibration, and its definition file.

Writes two files that belong together:

  docs/calibration/charuco_board_letter.pdf   one US Letter page (215.9 x 279.4 mm), to print at 100 % / actual size:
                                              the board, a labelled 50 mm check square (outer edge to outer edge,
                                              ticks every 10 mm) and the board parameters as text
  config/calibration/charuco_board.yaml       the board definition everything else loads (dictionary, squares,
                                              sizes in metres, legacy-pattern flag, page layout, the PDF's sha256)

The page is drawn at 20 px/mm (508 dpi), where the page, a 30 mm square and the 50 mm check square are whole numbers
of pixels, so no edge is rounded; it is stored as a 1-bit image (lossless), never JPEG. After writing, the PDF file
itself is checked: its MediaBox against US Letter, the embedded image's pixel size against the layout, and, with
poppler's pdftocairo, the page is rasterised again and the board is detected in it, so the square and the check square
are measured from the file that will be printed, not from the drawing code.

  ./env.sh python tools/make_charuco_board.py            # write both files (the PDF is byte-identical on a re-run)
  ./env.sh python tools/make_charuco_board.py --check    # verify the existing files against each other, write nothing
"""

from __future__ import annotations

import argparse
import re
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np
import yaml

from crackvision import handeye as he

ROOT = he.ROOT
OUT_PDF = ROOT / "docs" / "calibration" / "charuco_board_letter.pdf"
OUT_YAML = ROOT / "config" / "calibration" / "charuco_board.yaml"
PT_PER_MM = 72.0 / 25.4
PDF_DATE = time.struct_time((2026, 11, 5, 0, 0, 0, 3, 309, 0))     # fixed: the same input gives the same file


def make_board(args: argparse.Namespace) -> he.Board:
    return he.board_from_doc({"schema": he.BOARD_SCHEMA, "dictionary": args.dictionary, "squares_x": args.squares_x,
                              "squares_y": args.squares_y, "square_length_m": args.square_mm / 1000.0,
                              "marker_length_m": args.marker_mm / 1000.0, "legacy_pattern": args.legacy_pattern})


def write_pdf(page: np.ndarray, layout: dict, out: Path) -> None:
    from PIL import Image
    img = Image.fromarray(page).convert("1", dither=Image.Dither.NONE)
    out.parent.mkdir(parents=True, exist_ok=True)
    img.save(out, "PDF", resolution=float(layout["dpi"]), title="ChArUco board (hand-eye calibration)",
             author="rebot_crack_vision tools/make_charuco_board.py", creationDate=PDF_DATE, modDate=PDF_DATE)


def pdf_facts(pdf: Path) -> dict:
    """Page size and embedded image size read from the PDF's own objects."""
    raw = pdf.read_bytes()
    box = re.search(rb"/MediaBox\s*\[\s*([\d.\-]+)\s+([\d.\-]+)\s+([\d.\-]+)\s+([\d.\-]+)\s*\]", raw)
    w, h = re.search(rb"/Width\s+(\d+)", raw), re.search(rb"/Height\s+(\d+)", raw)
    filt = re.search(rb"/Filter\s*(?:\[\s*)?/(\w+)", raw)
    if not (box and w and h):
        raise he.HandEyeError(f"{pdf}: no MediaBox / image size found")
    x0, y0, x1, y1 = (float(v) for v in box.groups())
    return {"page_pt": [x1 - x0, y1 - y0], "page_mm": [(x1 - x0) / PT_PER_MM, (y1 - y0) / PT_PER_MM],
            "image_px": [int(w.group(1)), int(h.group(1))], "image_filter": filt.group(1).decode() if filt else None,
            "pages": len(re.findall(rb"/Type\s*/Page\b", raw))}


def rasterise(pdf: Path, dpi: float) -> np.ndarray | None:
    """The PDF page as poppler renders it (uint8 grey), or None without pdftocairo. (pdftoppm's Splash renderer
    resamples a 1-bit image even at its own resolution and smears its edges; cairo reproduces it pixel for pixel.)"""
    from PIL import Image
    exe = shutil.which("pdftocairo")
    if exe is None:
        return None
    with tempfile.TemporaryDirectory() as tmp:
        stem = Path(tmp) / "page"
        subprocess.run([exe, "-r", f"{dpi:g}", "-gray", "-png", "-singlefile", str(pdf), str(stem)], check=True,
                       capture_output=True)
        with Image.open(f"{stem}.png") as im:
            return np.asarray(im.convert("L"))


def verify(pdf: Path, board: he.Board, layout: dict, page: np.ndarray | None = None) -> dict:
    """Numbers measured from the PDF file. Raises HandEyeError if any is off."""
    facts = pdf_facts(pdf)
    mm = layout["size_mm"]
    k = layout["px_per_mm"]
    out = {"pdf": facts, "px_per_mm_from_pdf": [facts["image_px"][0] / facts["page_mm"][0],
                                                 facts["image_px"][1] / facts["page_mm"][1]]}
    if max(abs(facts["page_mm"][0] - mm[0]), abs(facts["page_mm"][1] - mm[1])) > 0.02:
        raise he.HandEyeError(f"PDF page is {facts['page_mm']} mm, not {mm} mm")
    if facts["image_px"] != layout["size_px"] or facts["pages"] != 1:
        raise he.HandEyeError(f"PDF image is {facts['image_px']} px on {facts['pages']} page(s), expected {layout['size_px']} on 1")
    if facts["image_filter"] == "DCTDecode":
        raise he.HandEyeError("the PDF image is JPEG-compressed (lossy)")
    sq_px = board.square_length_m * 1000 * k
    out["square_mm_from_pdf_scale"] = [sq_px / v for v in out["px_per_mm_from_pdf"]]
    ras = rasterise(pdf, layout["dpi"])
    out["rasterised"] = ras is not None
    if ras is not None:
        if list(ras.shape[::-1]) != layout["size_px"]:
            raise he.HandEyeError(f"pdftocairo gives {ras.shape[::-1]} px at {layout['dpi']} dpi, expected {layout['size_px']}")
        if page is not None:
            out["raster_pixels_differing"] = int((np.where(ras < 128, 0, 255) != page).sum())
        small = ras[::4, ::4]                                    # 5 px/mm is plenty for the detector, and faster
        det = he.detect_board(small, board)
        if det.n != board.n_corners:
            raise he.HandEyeError(f"only {det.n} of {board.n_corners} ChArUco corners found in the rasterised PDF")
        grid = det.corners_px.reshape(board.squares_y - 1, board.squares_x - 1, 2) * 4.0 / k     # mm on the page
        dx = np.linalg.norm(np.diff(grid, axis=1), axis=2)
        dy = np.linalg.norm(np.diff(grid, axis=0), axis=2)
        out["square_mm_measured"] = {"x_mean": float(dx.mean()), "y_mean": float(dy.mean()),
                                     "min": float(min(dx.min(), dy.min())), "max": float(max(dx.max(), dy.max()))}
        first = grid[0, 0] + (4 - 1) / 2 / k                    # centre of a 4 px block -> full-resolution pixel edge
        out["first_corner_mm"] = [float(v) for v in first]
        cs = layout["check_square"]
        x0, y0 = (int(round(v * k)) for v in cs["origin_mm"])
        n = int(round(cs["size_mm"] * k))
        row, col = ras[y0 + n // 2, :] < 128, ras[:, x0 + n // 3] < 128
        xs = np.nonzero(row[x0 - 5 * k:x0 + n + 5 * k])[0]
        ys = np.nonzero(col[y0 - 5 * k:y0 + n + 5 * k])[0]
        out["check_square_mm_measured"] = [float((xs.max() - xs.min() + 1) / k), float((ys.max() - ys.min() + 1) / k)]
        sq = board.square_length_m * 1000
        m = out["square_mm_measured"]
        if abs(m["x_mean"] - sq) > 0.01 or abs(m["y_mean"] - sq) > 0.01 or m["max"] - m["min"] > 0.05:
            raise he.HandEyeError(f"squares measure {m} mm in the PDF, expected {sq} mm")
        if max(abs(v - cs["size_mm"]) for v in out["check_square_mm_measured"]) > 0.051:
            raise he.HandEyeError(f"check square measures {out['check_square_mm_measured']} mm, expected {cs['size_mm']}")
        want = [layout["board_origin_mm"][0] + sq, layout["board_origin_mm"][1] + sq]
        if max(abs(a - b) for a, b in zip(first, want)) > 0.1:
            raise he.HandEyeError(f"the board's first corner is at {first} mm on the page, expected {want}")
    return out


def board_doc(board: he.Board, layout: dict, pdf: Path, checks: dict) -> dict:
    import cv2
    return {
        "schema": he.BOARD_SCHEMA,
        "dictionary": board.dictionary, "squares_x": board.squares_x, "squares_y": board.squares_y,
        "square_length_m": board.square_length_m, "marker_length_m": board.marker_length_m,
        "legacy_pattern": board.legacy_pattern,
        "n_corners": board.n_corners, "n_markers": int(len(he.cv_board(board).getIds())),
        "board_size_m": [round(v, 6) for v in board.size_m],
        "frame": "OpenCV board frame: origin = the board's top-left corner as printed, +x right, +y down the page, "
                 "+z into the paper; ChArUco corner id k sits at ((k % (squares_x-1)) + 1, (k // (squares_x-1)) + 1) "
                 "* square_length_m",
        "page": layout,
        "pdf": {"path": pdf.relative_to(ROOT).as_posix() if pdf.is_relative_to(ROOT) else str(pdf),
                "sha256": he.sha256_file(pdf), "image": "1 bit, lossless (" + str(checks["pdf"]["image_filter"]) + ")",
                "verified": checks},
        "generated": {"tool": "tools/make_charuco_board.py", "opencv": cv2.__version__},
    }


HEADER = """# config/calibration/charuco_board.yaml - the ChArUco board of the hand-eye calibration (GEOM-05).
# Written by tools/make_charuco_board.py together with docs/calibration/charuco_board_letter.pdf; do not hand-edit
# (the detector, the solver, the pose planner and the simulation all load the board from here; pdf.sha256 ties
# this file to the PDF that is printed). Sizes are the NOMINAL print at 100 %; the measured check square is
# given to the solver (scripts/handeye.sh solve SESSION --check-square-mm X), never written here.
"""


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0], formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--squares-x", type=int, default=6)
    ap.add_argument("--squares-y", type=int, default=6)
    ap.add_argument("--square-mm", type=float, default=30.0)
    ap.add_argument("--marker-mm", type=float, default=22.0)
    ap.add_argument("--dictionary", default="DICT_4X4_50")
    ap.add_argument("--legacy-pattern", action="store_true", help="OpenCV < 4.6 ChArUco layout (default: current)")
    ap.add_argument("--top-mm", type=float, default=14.0, help="white margin above the board")
    ap.add_argument("--out-pdf", type=Path, default=OUT_PDF)
    ap.add_argument("--out-yaml", type=Path, default=OUT_YAML)
    ap.add_argument("--check", action="store_true", help="verify the existing yaml + PDF, write nothing")
    args = ap.parse_args(argv)
    try:
        if args.check:
            doc = yaml.safe_load(args.out_yaml.read_text())
            board, layout = he.board_from_doc(doc), doc["page"]
            pdf = ROOT / doc["pdf"]["path"] if not Path(doc["pdf"]["path"]).is_absolute() else Path(doc["pdf"]["path"])
            if he.sha256_file(pdf) != doc["pdf"]["sha256"]:
                raise he.HandEyeError(f"{pdf} sha256 {he.sha256_file(pdf)[:12]}... is not the one in {args.out_yaml}")
            checks = verify(pdf, board, layout, he.render_page(board, layout))
        else:
            board = make_board(args)
            layout = he.page_layout(board, top_mm=args.top_mm)
            cs = layout["check_square"]
            if (layout["board_origin_mm"][0] < 6.0 or cs["origin_mm"][1] + cs["size_mm"] > layout["size_mm"][1] - 8.0
                    or cs["origin_mm"][1] < layout["board_origin_mm"][1] + layout["board_size_mm"][1] + 4.0):
                raise he.HandEyeError("the board and the check square do not fit the page with printable margins "
                                      f"(layout {layout})")
            page = he.render_page(board, layout)
            write_pdf(page, layout, args.out_pdf)
            checks = verify(args.out_pdf, board, layout, page)
            args.out_yaml.parent.mkdir(parents=True, exist_ok=True)
            args.out_yaml.write_text(HEADER + yaml.safe_dump(board_doc(board, layout, args.out_pdf, checks),
                                                             sort_keys=False, default_flow_style=None, width=110))
            pdf = args.out_pdf
    except (he.HandEyeError, OSError, subprocess.CalledProcessError, KeyError) as exc:
        print(f"REFUSED: {exc}", file=sys.stderr)
        return 1
    f = checks["pdf"]
    print(f"board: {board.describe()}; {board.n_corners} corners, board {board.size_m[0] * 1000:.0f} x {board.size_m[1] * 1000:.0f} mm")
    print(f"PDF {pdf}: page {f['page_mm'][0]:.3f} x {f['page_mm'][1]:.3f} mm ({f['page_pt'][0]:g} x {f['page_pt'][1]:g} pt), "
          f"image {f['image_px'][0]} x {f['image_px'][1]} px ({f['image_filter']}), "
          f"{checks['px_per_mm_from_pdf'][0]:.4f} x {checks['px_per_mm_from_pdf'][1]:.4f} px/mm")
    if checks["rasterised"]:
        m = checks["square_mm_measured"]
        print(f"measured in the rasterised PDF: squares {m['x_mean']:.4f} x {m['y_mean']:.4f} mm (min {m['min']:.4f}, max "
              f"{m['max']:.4f}), check square {checks['check_square_mm_measured'][0]:.2f} x "
              f"{checks['check_square_mm_measured'][1]:.2f} mm, {checks.get('raster_pixels_differing', 'n/a')} pixels "
              "differ from the drawing")
    else:
        print("pdftocairo not found: the PDF's page and image sizes were checked, its pixels were not")
    print(f"sha256 {he.sha256_file(pdf)}" + ("" if args.check else f"\n-> {args.out_yaml}"))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
