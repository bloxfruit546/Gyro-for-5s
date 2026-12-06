#!/usr/bin/env python3
"""Generate pure-stdlib PNG AppIcons for HorizonCam5s (iOS 12 Asset Catalog)."""

import math
import os
import struct
import zlib
from pathlib import Path


def write_png(path: Path, width: int, height: int, rgba_bytes: bytes) -> None:
    def chunk(tag: bytes, data: bytes) -> bytes:
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    raw = bytearray()
    stride = width * 4
    for y in range(height):
        raw.append(0)
        raw.extend(rgba_bytes[y * stride:(y + 1) * stride])

    ihdr = struct.pack(">IIBBBBB", width, height, 8, 6, 0, 0, 0)
    idat = zlib.compress(bytes(raw), level=6)
    png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", idat) + chunk(b"IEND", b"")
    path.write_bytes(png)


def render_icon(size: int) -> bytes:
    buf = bytearray(size * size * 4)
    cx = (size - 1) * 0.5
    cy = (size - 1) * 0.5
    r_outer = size * 0.36
    r_inner = size * 0.28
    r_lens = size * 0.14
    thick = max(1.5, size * 0.032)

    for y in range(size):
        dy = y - cy
        for x in range(size):
            dx = x - cx
            dist = math.hypot(dx, dy)

            # Deep optical carbon background
            r, g, b = 14, 16, 20
            # Subtle radial glow
            if dist < size * 0.55:
                g_boost = max(0.0, 1.0 - dist / (size * 0.55))
                r += int(14 * g_boost)
                g += int(16 * g_boost)
                b += int(24 * g_boost)

            # Camera yellow outer horizon ring (#FFD60A)
            if abs(dist - r_outer) <= thick * 0.65:
                r, g, b = 255, 214, 10
            # Horizontal level bar
            elif abs(dy) <= thick * 0.45 and abs(dx) <= r_inner * 1.05 and abs(dx) >= r_lens * 1.15:
                r, g, b = 255, 214, 10
            # Central optical glass lens
            elif dist <= r_lens:
                t = dist / max(1.0, r_lens)
                r = int(28 + 38 * (1.0 - t))
                g = int(105 + 85 * (1.0 - t))
                b = int(210 + 40 * (1.0 - t))

            idx = (y * size + x) * 4
            buf[idx] = r
            buf[idx + 1] = g
            buf[idx + 2] = b
            buf[idx + 3] = 255
    return bytes(buf)


def main() -> None:
    root = Path(__file__).resolve().parent.parent
    out_dir = root / "App" / "Assets.xcassets" / "AppIcon.appiconset"
    out_dir.mkdir(parents=True, exist_ok=True)

    specs = [
        ("Icon-20@2x.png", 40),
        ("Icon-20@3x.png", 60),
        ("Icon-29@2x.png", 58),
        ("Icon-29@3x.png", 87),
        ("Icon-40@2x.png", 80),
        ("Icon-40@3x.png", 120),
        ("Icon-60@2x.png", 120),
        ("Icon-60@3x.png", 180),
        ("Icon-1024.png", 1024),
    ]
    for name, px in specs:
        write_png(out_dir / name, px, px, render_icon(px))
    print(f"Generated {len(specs)} AppIcon PNGs in {out_dir}")


if __name__ == "__main__":
    main()
