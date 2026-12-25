#!/usr/bin/env python3
"""
Convert HNUCT acquisition proj_*.mha files to the RAW format required by
hdcbct_geo_correct.

Input names:
  proj_000001.mha, proj_000002.mha, ...

Output names:
  0000_average.raw, 0001_average.raw, ...

Important:
  The geometry-correction tool validates each raw projection as
  detector.rows * detector.cols * sizeof(float), so the output raw files are
  little-endian float32 even when the source .mha stores MET_USHORT pixels.

Examples:
  python scripts/convert_mha_to_raw.py -i D:/acquire/session_20250528 -o D:/data
  python scripts/convert_mha_to_raw.py -i ./session -o ../dist/raw --pattern "%04d_average.raw"
"""

from __future__ import annotations

import argparse
import re
import sys
from array import array
from dataclasses import dataclass
from pathlib import Path

PROJ_NAME_RE = re.compile(r"^proj_(\d+)\.mha$", re.IGNORECASE)

ELEMENT_BYTES = {
    "MET_UCHAR": 1,
    "MET_CHAR": 1,
    "MET_USHORT": 2,
    "MET_SHORT": 2,
    "MET_UINT": 4,
    "MET_INT": 4,
    "MET_FLOAT": 4,
    "MET_DOUBLE": 8,
}

ELEMENT_ARRAY_TYPES = {
    "MET_UCHAR": "B",
    "MET_CHAR": "b",
    "MET_USHORT": "H",
    "MET_SHORT": "h",
    "MET_UINT": "I",
    "MET_INT": "i",
    "MET_FLOAT": "f",
    "MET_DOUBLE": "d",
}


@dataclass(frozen=True)
class MhaImage:
    width: int
    height: int
    element_type: str
    byte_order_msb: bool
    pixels: bytes


def parse_header_line(line: str) -> tuple[str, str] | None:
    if "=" not in line:
        return None
    key, value = line.split("=", 1)
    return key.strip(), value.strip()


def read_mha(path: Path) -> MhaImage:
    with path.open("rb") as file:
        header_lines: list[str] = []
        while True:
            line = file.readline()
            if not line:
                break
            if line.strip() == b"":
                break
            header_lines.append(line.decode("ascii", errors="replace").strip())

        pixel_offset = file.tell()
        pixels = file.read()

    fields: dict[str, str] = {}
    for line in header_lines:
        parsed = parse_header_line(line)
        if parsed:
            fields[parsed[0]] = parsed[1]

    if fields.get("ElementDataFile", "").upper() != "LOCAL":
        raise ValueError(f"{path}: only ElementDataFile = LOCAL .mha files are supported")

    dim_size = fields.get("DimSize")
    if not dim_size:
        raise ValueError(f"{path}: missing DimSize")

    parts = dim_size.split()
    if len(parts) < 2:
        raise ValueError(f"{path}: invalid DimSize: {dim_size}")

    width = int(parts[0])
    height = int(parts[1])
    element_type = fields.get("ElementType", "")
    if element_type not in ELEMENT_BYTES:
        raise ValueError(
            f"{path}: unsupported ElementType={element_type!r}; "
            f"supported types: {', '.join(sorted(ELEMENT_BYTES))}"
        )

    bytes_per_pixel = ELEMENT_BYTES[element_type]
    expected_size = width * height * bytes_per_pixel
    if len(pixels) != expected_size:
        raise ValueError(
            f"{path}: pixel data size mismatch, expected {expected_size} bytes, "
            f"got {len(pixels)} bytes (header offset={pixel_offset})"
        )

    byte_order_msb = fields.get("BinaryDataByteOrderMSB", "False").strip().lower() in {
        "true",
        "1",
        "yes",
    }

    return MhaImage(
        width=width,
        height=height,
        element_type=element_type,
        byte_order_msb=byte_order_msb,
        pixels=pixels,
    )


def to_little_endian_float32(image: MhaImage) -> bytes:
    typecode = ELEMENT_ARRAY_TYPES[image.element_type]
    values = array(typecode)
    values.frombytes(image.pixels)

    if values.itemsize != ELEMENT_BYTES[image.element_type]:
        raise ValueError(
            f"{image.element_type}: Python array item size {values.itemsize} does not match "
            f"MetaImage element size {ELEMENT_BYTES[image.element_type]}"
        )

    host_is_msb = sys.byteorder == "big"
    if image.byte_order_msb != host_is_msb and values.itemsize > 1:
        values.byteswap()

    float_values = array("f", values)
    if sys.byteorder != "little":
        float_values.byteswap()
    return float_values.tobytes()


def collect_proj_files(input_dir: Path) -> list[tuple[int, Path]]:
    matches: list[tuple[int, Path]] = []
    for path in sorted(input_dir.iterdir()):
        if not path.is_file():
            continue
        match = PROJ_NAME_RE.match(path.name)
        if match:
            matches.append((int(match.group(1)), path))

    if not matches:
        raise FileNotFoundError(f"No proj_*.mha files found in {input_dir}")

    matches.sort(key=lambda item: item[0])
    return matches


def convert_all(
    input_dir: Path,
    output_dir: Path,
    pattern: str,
    start_index: int,
    dry_run: bool,
) -> int:
    proj_files = collect_proj_files(input_dir)
    output_dir.mkdir(parents=True, exist_ok=True)

    reference: MhaImage | None = None
    converted = 0

    print(f"Input directory: {input_dir}")
    print(f"Output directory: {output_dir}")
    print(f"Output pattern: {pattern}")
    print(f"Found {len(proj_files)} projection files")
    print()

    for enum_index, (seq_no, mha_path) in enumerate(proj_files):
        image = read_mha(mha_path)

        if reference is None:
            reference = image
        elif (
            image.width != reference.width
            or image.height != reference.height
            or image.element_type != reference.element_type
            or image.byte_order_msb != reference.byte_order_msb
        ):
            raise ValueError(
                f"{mha_path.name}: size, pixel type, or byte order differs from the first projection "
                f"({image.width}x{image.height} {image.element_type} msb={image.byte_order_msb} vs "
                f"{reference.width}x{reference.height} {reference.element_type} "
                f"msb={reference.byte_order_msb})"
            )

        raw_pixels = to_little_endian_float32(image)
        out_index = start_index + enum_index
        out_name = pattern % out_index
        out_path = output_dir / out_name

        action = "Would write" if dry_run else "Writing"
        print(
            f"{action}: {mha_path.name} (seq={seq_no}) -> {out_name} "
            f"({image.width}x{image.height}, {image.element_type} -> float32)"
        )

        if not dry_run:
            out_path.write_bytes(raw_pixels)

        converted += 1

    print()
    if reference:
        print(
            "Conversion finished. "
            f"Files: {converted}, size: {reference.width}x{reference.height}, "
            f"source pixel type: {reference.element_type}, RAW pixel type: float32"
        )
        print()
        print("Recommended System Correction settings:")
        print(f"  Input data directory: {output_dir}")
        print(f"  RAW file pattern: {pattern}")
        print(f"  detector rows/cols: {reference.height}/{reference.width}")
        print(f"  acquisition projection_count: {converted}")

    return converted


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Convert HNUCT proj_*.mha files to *_average.raw float32 projections."
    )
    parser.add_argument(
        "-i",
        "--input",
        required=True,
        type=Path,
        help="Acquisition session directory containing proj_000001.mha files.",
    )
    parser.add_argument(
        "-o",
        "--output",
        required=True,
        type=Path,
        help="RAW output directory; created automatically if it does not exist.",
    )
    parser.add_argument(
        "--pattern",
        default="%04d_average.raw",
        help='Output filename printf-style pattern, default "%(default)s".',
    )
    parser.add_argument(
        "--start-index",
        type=int,
        default=0,
        help="First output index, default 0 for 0000_average.raw.",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Validate inputs and print the mapping without writing files.",
    )
    return parser


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()

    input_dir = args.input.expanduser().resolve()
    output_dir = args.output.expanduser().resolve()

    if not input_dir.is_dir():
        print(f"Error: input directory does not exist: {input_dir}", file=sys.stderr)
        return 1

    if "%" not in args.pattern:
        print('Error: --pattern must contain a printf placeholder, for example "%04d_average.raw"', file=sys.stderr)
        return 1

    try:
        convert_all(
            input_dir=input_dir,
            output_dir=output_dir,
            pattern=args.pattern,
            start_index=args.start_index,
            dry_run=args.dry_run,
        )
    except (OSError, ValueError, FileNotFoundError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
