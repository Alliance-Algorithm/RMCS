#!/usr/bin/env python3
"""Generate C++ vector font header from tools/ui_preview/shared/vector_font_spec.json."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SPEC_PATH = ROOT / "tools/ui_preview/shared/vector_font_spec.json"
OUT_PATH = ROOT / "rmcs_ws/src/rmcs_core/src/referee/app/ui/kit/vector_font_data.hpp"


def render_header(spec: dict) -> str:
    glyphs: dict[str, list[list[float]]] = spec["glyphs"]
    aspect = float(spec.get("aspect_ratio", 0.62))
    spacing = float(spec.get("default_letter_spacing", 0.22))

    strokes: list[tuple[float, float, float, float]] = []
    entries: list[tuple[int, int]] = [(0, 0)] * 128

    for ch, segs in sorted(glyphs.items(), key=lambda kv: ord(kv[0])):
        code = ord(ch)
        if code >= 128:
            raise ValueError(f"Non-ASCII glyph key unsupported: {ch!r}")
        offset = len(strokes)
        for seg in segs:
            x1, y1, x2, y2 = (float(v) for v in seg)
            strokes.append((x1, y1, x2, y2))
        entries[code] = (offset, len(segs))

    # Map lowercase ASCII a-z to uppercase A-Z for compact HUD legibility.
    for code in range(ord("a"), ord("z") + 1):
        upper = code - 32
        if entries[code][1] == 0 and entries[upper][1] > 0:
            entries[code] = entries[upper]

    lines = [
        "#pragma once",
        "",
        "// Auto-generated from tools/ui_preview/shared/vector_font_spec.json",
        "// by tools/ui_preview/sync_vector_font.py. Do not edit manually.",
        "",
        "#include <array>",
        "#include <cstddef>",
        "#include <cstdint>",
        "#include <span>",
        "",
        "namespace rmcs_core::referee::app::ui::kit::detail {",
        "",
        "struct FontStroke {",
        "    float x1;",
        "    float y1;",
        "    float x2;",
        "    float y2;",
        "};",
        "",
        "struct GlyphSlice {",
        "    uint16_t offset;",
        "    uint8_t count;",
        "};",
        "",
        f"inline constexpr double kVectorFontAspectRatio = {aspect:.4f};",
        f"inline constexpr double kVectorFontDefaultSpacing = {spacing:.4f};",
        "",
        f"inline constexpr std::array<FontStroke, {len(strokes)}> kVectorFontStrokes = {{{{",
    ]
    for x1, y1, x2, y2 in strokes:
        lines.append(f"    {{{x1:.3f}f, {y1:.3f}f, {x2:.3f}f, {y2:.3f}f}},")
    lines.extend([
        "}};",
        "",
        "inline constexpr std::array<GlyphSlice, 128> kVectorFontGlyphs = {{",
    ])
    for code in range(0, 128, 4):
        chunk = ", ".join(
            f"{{{entries[c][0]}, {entries[c][1]}}}" for c in range(code, code + 4)
        )
        lines.append(f"    {chunk},")
    lines.extend([
        "}};",
        "",
        "constexpr std::span<const FontStroke> lookup_vector_glyph(char ch) noexcept {",
        "    const auto code = static_cast<unsigned char>(ch);",
        "    if (code >= kVectorFontGlyphs.size())",
        "        return {};",
        "    const auto slice = kVectorFontGlyphs[code];",
        "    return std::span<const FontStroke>{kVectorFontStrokes.data() + slice.offset, slice.count};",
        "}",
        "",
        "} // namespace rmcs_core::referee::app::ui::kit::detail",
        "",
    ])
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--check", action="store_true", help="Verify header matches JSON spec")
    args = parser.parse_args()

    spec = json.loads(SPEC_PATH.read_text(encoding="utf-8"))
    content = render_header(spec)

    if args.check:
        existing = OUT_PATH.read_text(encoding="utf-8") if OUT_PATH.exists() else ""
        if existing != content:
            raise SystemExit(
                f"{OUT_PATH} is out of sync with {SPEC_PATH}. Run sync_vector_font.py."
            )
        print("vector_font_data.hpp is up to date.")
        return 0

    OUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    OUT_PATH.write_text(content, encoding="utf-8")
    print(f"Generated {OUT_PATH} ({len(content.splitlines())} lines)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
