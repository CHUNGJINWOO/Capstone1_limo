#!/usr/bin/env python3
"""Generate display PNG and 3D assets from a reviewed spatial specification."""
import argparse
import hashlib
import json
from collections import defaultdict
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

from fleet_server.floorplans import FLOOR_ID, OPTIONAL_MODEL_KEYS, plan_model

def _merge_intervals(intervals):
    """Merge sorted/unsorted [a, b] scalar intervals."""
    clean = sorted((min(a, b), max(a, b)) for a, b in intervals if abs(b - a) > 0.05)
    if not clean:
        return []
    merged = [list(clean[0])]
    for a, b in clean[1:]:
        if a <= merged[-1][1] + 0.02:
            merged[-1][1] = max(merged[-1][1], b)
        else:
            merged.append([a, b])
    return merged


def _subtract_gaps(intervals, gaps):
    """Subtract door/opening intervals [g0, g1] from merged wall intervals."""
    res = list(intervals)
    for g0, g1 in gaps:
        ga, gb = min(g0, g1), max(g0, g1)
        nxt = []
        for a, b in res:
            if gb <= a + 0.02 or ga >= b - 0.02:
                nxt.append([a, b])
            else:
                if a < ga - 0.05:
                    nxt.append([a, ga])
                if b > gb + 0.05:
                    nxt.append([gb, b])
        res = nxt
    return res


def extract_walls(spec):
    """Build clean orthogonal wall segments from outline, rooms, stairs, elevators minus door openings."""
    horiz = defaultdict(list)  # round(z, 2) -> list of [x0, x1]
    vert = defaultdict(list)   # round(x, 2) -> list of [z0, z1]
    non_axis = []

    def add_seg(x1, z1, x2, z2):
        if abs(z1 - z2) < 0.02 and abs(x1 - x2) > 0.05:
            horiz[round((z1 + z2) * 0.5, 2)].append((x1, x2))
        elif abs(x1 - x2) < 0.02 and abs(z1 - z2) > 0.05:
            vert[round((x1 + x2) * 0.5, 2)].append((z1, z2))
        elif abs(x1 - x2) > 0.05 or abs(z1 - z2) > 0.05:
            non_axis.append([round(x1, 3), round(z1, 3), round(x2, 3), round(z2, 3)])

    # Exterior outline
    pts = spec["outline"]
    for i in range(len(pts)):
        x1, z1 = pts[i]
        x2, z2 = pts[(i + 1) % len(pts)]
        add_seg(x1, z1, x2, z2)

    # Room / stair / elevator walls (skip open atrium void/open stairs corridor edges if marked)
    for r in spec["rooms"]:
        if r.get("kind") == "void":
            continue
        x0, z0, x1, z1 = r["rect"]
        add_seg(x0, z0, x1, z0)
        add_seg(x1, z0, x1, z1)
        add_seg(x1, z1, x0, z1)
        add_seg(x0, z1, x0, z0)

    for s in spec.get("stairs", []):
        x0, z0, x1, z1 = s["rect"]
        add_seg(x0, z0, x1, z0)
        add_seg(x1, z0, x1, z1)
        add_seg(x1, z1, x0, z1)
        add_seg(x0, z1, x0, z0)

    for e in spec.get("elevators", []):
        x0, z0, x1, z1 = e["rect"]
        add_seg(x0, z0, x1, z0)
        add_seg(x1, z0, x1, z1)
        add_seg(x1, z1, x0, z1)
        add_seg(x0, z1, x0, z0)

    # Subtract door / corridor openings matching same line (±0.25m tolerance)
    h_gaps = defaultdict(list)
    v_gaps = defaultdict(list)
    for d in spec.get("doors", []):
        x1, z1, x2, z2 = d[:4]
        if abs(z1 - z2) < 0.05:
            z_d = round((z1 + z2) * 0.5, 2)
            for kz in horiz:
                if abs(kz - z_d) <= 0.25:
                    h_gaps[kz].append((x1, x2))
        elif abs(x1 - x2) < 0.05:
            x_d = round((x1 + x2) * 0.5, 2)
            for kx in vert:
                if abs(kx - x_d) <= 0.25:
                    v_gaps[kx].append((z1, z2))

    walls = []
    for z, segs in sorted(horiz.items()):
        merged = _merge_intervals(segs)
        cut = _subtract_gaps(merged, h_gaps.get(z, []))
        for a, b in cut:
            walls.append([round(a, 3), z, round(b, 3), z])
    for x, segs in sorted(vert.items()):
        merged = _merge_intervals(segs)
        cut = _subtract_gaps(merged, v_gaps.get(x, []))
        for a, b in cut:
            walls.append([x, round(a, 3), x, round(b, 3)])
    walls.extend(non_axis)
    return walls


def compute_bounds(spec):
    xs = [p[0] for p in spec["outline"]]
    zs = [p[1] for p in spec["outline"]]
    for r in spec["rooms"]:
        xs.extend([r["rect"][0], r["rect"][2]])
        zs.extend([r["rect"][1], r["rect"][3]])
    return [round(min(xs), 3), round(min(zs), 3), round(max(xs), 3), round(max(zs), 3)]


def render_2d_png(spec, walls, bounds, out_path, font_path):
    """Render clean schematic architectural 2D floorplan PNG from the shared spatial geometry."""
    bx0, bz0, bx1, bz1 = bounds
    span_x = max(1.0, bx1 - bx0)
    span_z = max(1.0, bz1 - bz0)
    margin = 110
    header_h = 84
    footer_h = 56
    target_w = 1440
    scale = (target_w - 2 * margin) / span_x
    draw_h = int(round(span_z * scale))
    img_h = draw_h + margin * 2 + header_h + footer_h
    im = Image.new("RGB", (target_w, img_h), (247, 249, 252))
    draw = ImageDraw.Draw(im)

    def px(x, z):
        return (margin + (x - bx0) * scale, header_h + margin + (z - bz0) * scale)

    def font(size):
        return ImageFont.truetype(font_path, size)

    font_title = font(28)
    font_sub = font(17)
    font_room = font(16)
    font_small = font(13)

    # Header bar
    draw.rectangle([0, 0, target_w, header_h], fill=(32, 46, 62))
    draw.text((28, 16), f"{spec['label']}  (기준 높이 Z = {spec['elevation_z_m']:+.1f} m · 층고 {spec['floor_to_floor_m']:.1f} m)", fill=(255, 255, 255), font=font_title)
    draw.text((28, 52), "표시 전용 · 축척과 치수 추정치 포함", fill=(195, 212, 230), font=font_small)

    # Exterior outline slab
    poly = [px(x, z) for x, z in spec["outline"]]
    draw.polygon(poly, fill=(238, 242, 247))

    # Corridors
    for cx0, cz0, cx1, cz1 in spec.get("corridors", []):
        p0 = px(cx0, cz0); p1 = px(cx1, cz1)
        draw.rectangle([p0, p1], fill=(226, 234, 244))

    # Rooms
    kind_fills = {
        "room": (253, 253, 250),
        "lab_highlight": (222, 244, 232),
        "atrium": (244, 238, 224),
        "restroom": (223, 237, 248),
        "lobby": (239, 245, 236),
        "stair": (235, 226, 206),
        "void": (228, 230, 235),
    }
    for r in spec["rooms"]:
        x0, z0, x1, z1 = r["rect"]
        p0, p1 = px(x0, z0), px(x1, z1)
        fill = kind_fills.get(r.get("kind", "room"), (252, 252, 250))
        draw.rectangle([p0, p1], fill=fill)
        if r.get("kind") == "void":
            draw.line([p0, p1], fill=(130, 145, 162), width=2)
            draw.line([(p1[0], p0[1]), (p0[0], p1[1])], fill=(130, 145, 162), width=2)

    # Stairs
    for s in spec.get("stairs", []):
        x0, z0, x1, z1 = s["rect"]
        p0, p1 = px(x0, z0), px(x1, z1)
        draw.rectangle([p0, p1], fill=(238, 227, 204))
        steps = 7
        if (x1 - x0) < (z1 - z0):
            for i in range(1, steps):
                yy = p0[1] + (p1[1] - p0[1]) * i / steps
                draw.line([(p0[0] + 3, yy), (p1[0] - 3, yy)], fill=(125, 108, 78), width=2)
        else:
            for i in range(1, steps):
                xx = p0[0] + (p1[0] - p0[0]) * i / steps
                draw.line([(xx, p0[1] + 3), (xx, p1[1] - 3)], fill=(125, 108, 78), width=2)

    # Elevators
    for e in spec.get("elevators", []):
        x0, z0, x1, z1 = e["rect"]
        p0, p1 = px(x0, z0), px(x1, z1)
        draw.rectangle([p0, p1], fill=(208, 219, 230))
        draw.line([p0, p1], fill=(95, 115, 138), width=2)
        draw.line([(p1[0], p0[1]), (p0[0], p1[1])], fill=(95, 115, 138), width=2)

    # Optional furniture
    for f in spec.get("furniture", []):
        x0, z0, x1, z1 = f["rect"]
        draw.rectangle([px(x0, z0), px(x1, z1)], fill=f["color"], outline=(90, 105, 120), width=1)

    # Doors (subtle threshold swing lines)
    for d in spec.get("doors", []):
        x1, z1, x2, z2, dkind = d[0], d[1], d[2], d[3], d[4]
        color = (22, 163, 74) if dkind == "bridge_door" else ((37, 99, 235) if dkind == "entrance" else (180, 132, 72))
        w_line = 6 if dkind in ("bridge_door", "entrance") else 3
        draw.line([px(x1, z1), px(x2, z2)], fill=color, width=w_line)

    # Structural Walls (bold clean slate-black)
    for x1, z1, x2, z2 in walls:
        draw.line([px(x1, z1), px(x2, z2)], fill=(38, 49, 62), width=5)

    # Room / stair / elevator text labels centered in boxes
    def draw_centered(rect, text, font, fill=(30, 41, 59)):
        cx, cz = (rect[0] + rect[2]) * 0.5, (rect[1] + rect[3]) * 0.5
        tx, ty = px(cx, cz)
        # Compact narrow vertical rooms cleanly
        short = text
        if rect[2] - rect[0] < 4.3 and len(short) > 4:
            short = short.replace("(", "\n(")
        bbox = draw.multiline_textbbox((0, 0), short, font=font, align="center")
        tw, th = bbox[2] - bbox[0], bbox[3] - bbox[1]
        draw.multiline_text((tx - tw / 2, ty - th / 2), short, fill=fill, font=font, align="center")

    for r in spec["rooms"]:
        w = r["rect"][2] - r["rect"][0]
        fnt = font_small if w < 4.5 else font_room
        draw_centered(r["rect"], r["name"], fnt)
    for s in spec.get("stairs", []):
        draw_centered(s["rect"], "계단", font_small, fill=(92, 68, 32))
    for e in spec.get("elevators", []):
        draw_centered(e["rect"], "E/V", font_small, fill=(30, 58, 100))

    # Exit / bridge connection callouts
    for ex in spec.get("exits", []):
        ex_x, ex_z = px(ex["point"][0], ex["point"][1])
        is_bridge = ex.get("kind") == "bridge"
        bg = (15, 118, 110) if is_bridge else (37, 99, 235)
        lbl = f"⇄ {ex['label']}" if is_bridge else ex["label"]
        tb = draw.textbbox((0, 0), lbl, font=font_small)
        tw, th = tb[2] - tb[0], tb[3] - tb[1]
        bx = max(12, min(target_w - tw - 24, ex_x - tw / 2 - 8))
        by = max(header_h + 8, min(img_h - footer_h - th - 16, ex_z - th / 2 - 4))
        draw.rounded_rectangle([bx, by, bx + tw + 16, by + th + 10], radius=6, fill=bg)
        draw.text((bx + 8, by + 4), lbl, fill=(255, 255, 255), font=font_small)

    # Footer: Scale bar + North + Sources
    fy = img_h - footer_h + 12
    bar_px = 5.0 * scale
    draw.line([(28, fy + 16), (28 + bar_px, fy + 16)], fill=(38, 49, 62), width=4)
    draw.line([(28, fy + 10), (28, fy + 22)], fill=(38, 49, 62), width=3)
    draw.line([(28 + bar_px, fy + 10), (28 + bar_px, fy + 22)], fill=(38, 49, 62), width=3)
    draw.text((28 + bar_px + 12, fy + 6), "5 m (표시용 추정 축척)", fill=(51, 65, 85), font=font_small)
    src_txt = "출처: " + ", ".join(spec.get("sources", [])[:2])
    draw.text((420, fy + 6), src_txt[:95], fill=(80, 95, 112), font=font_small)
    draw.text((target_w - 110, fy + 4), "↑ 도면 상단", fill=(30, 41, 59), font=font_sub)

    im.save(out_path, compress_level=1)


def generate(specification, output, font_path):
    output.mkdir(mode=0o700, parents=True, exist_ok=False)
    catalog = {"schema_version": 1, "floors": {}}
    if "complex" in specification:
        catalog["complex"] = specification["complex"]
    if "new_buildings" in specification:
        catalog["new_buildings"] = specification["new_buildings"]
    for spec in specification["floors"]:
        fid = spec["floor_id"]
        if not FLOOR_ID.fullmatch(fid) or fid in catalog["floors"]:
            raise ValueError(f"invalid or duplicate floor ID: {fid}")
        walls = extract_walls(spec)
        bounds = compute_bounds(spec)
        scene = {key: value for key, value in spec.items() if key in OPTIONAL_MODEL_KEYS}
        scene.update(schema_version=2, label=spec["label"], basis=spec["basis"],
                     height_m=spec["height_m"], floor=bounds, walls=walls)
        blob = json.dumps(scene, ensure_ascii=False, allow_nan=False).encode("utf-8")
        sha = hashlib.sha256(blob).hexdigest()
        (output / f"{fid}.3d.json").write_bytes(blob)
        plan_model(output, fid, sha)
        png = output / f"{fid}.png"
        render_2d_png(spec, walls, bounds, png, font_path)
        visible = spec.get("visitor_visible") is True
        entry = {
            "alignment": None,
            "image_sha256": hashlib.sha256(png.read_bytes()).hexdigest(),
            "visitor_visible": visible,
            "visitor_slam_visible": False,
            "slam_versions": [],
            "model3d": {"sha256": sha, "visitor_visible": visible and spec.get("visitor_model_visible") is True},
        }
        if "new_floor" in spec:
            entry["new_floor"] = spec["new_floor"]
        if visible:
            entry["rooms"] = [room["name"] for room in spec["rooms"] if room.get("kind") != "void"][:64]
        catalog["floors"][fid] = entry
    (output / "catalog.json").write_text(json.dumps(catalog, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("specification", type=Path)
    parser.add_argument("output", type=Path, help="new directory for generated assets")
    parser.add_argument("--font", default="NotoSansCJK-Regular.ttc", help="Pillow font name or path")
    args = parser.parse_args()
    generate(json.loads(args.specification.read_text(encoding="utf-8")), args.output, args.font)


if __name__ == "__main__":
    main()
