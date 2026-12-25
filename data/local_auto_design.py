#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""PCB 设计小助手 · 本地 EDA 自动设计包

用法：
  1. 在页面「画板」生成设计后，点「下载本地自动设计包」，得到本脚本（已内嵌当前设计的元件、网络和硬约束）。
  2. 本机装好 Python 3 和 KiCad（建议 7/8，带 kicad-cli）后运行：
         python pcb_auto_design.py
  3. 输出目录 pcb_auto_out/ 下会生成：
        design.kicad_pcb   可在 KiCad / 嘉立创 EDA（导入 KiCad 工程）里打开继续编辑的板文件
        bom.csv            元件清单
        spec_used.json     本次使用的约束与网表
        report.md          约束检查、摆放与布线结果（含未能自动布通的网络）
        drc.rpt            若本机有 kicad-cli，会自动跑一遍 DRC 并输出报告
  说明：自动设计按硬约束（板框、层数、边距、最小线宽/间距、安装孔、连接器靠边）求解摆放与布线；
        自动布线不保证 100% 布通，未布通的网络会在 report.md 里列出，可在本地 EDA 里手工补线。
"""
import csv
import heapq
import json
import math
import os
import re
import shutil
import subprocess
import sys
import uuid
from pathlib import Path

SPEC = None  # AUTO_SPEC


def uid():
    return str(uuid.uuid4())


def q(s):
    return '"' + str(s).replace("\\", "\\\\").replace('"', '\\"') + '"'


def ref_prefix(ref):
    m = re.match(r"[A-Za-z]+", str(ref or ""))
    return m.group(0).upper() if m else ""


def _pkg_size(ref, pkg):
    pre = ref_prefix(ref)
    pk = str(pkg or "").upper()
    if pre in ("U", "MOD", "M", "IC", "MCU", "N", "RELAY", "RY"):
        for pat, wh in [
            (r"LQFP-?144", (20, 20)), (r"LQFP-?100", (14, 14)), (r"LQFP-?64", (10, 10)),
            (r"LQFP-?48", (7, 7)), (r"LQFP-?32|QFN", (6, 6)), (r"SOT-?223|TO-?252", (6.6, 3.6)),
            (r"TO-?220", (10, 4.6)), (r"SOT-?89", (4.5, 4.0)), (r"SOT-?23", (4.2, 3.0)),
            (r"SOP-?16|SOIC-?16", (10, 6)), (r"SOP-?8|SOIC-?8", (5, 4)), (r"DIP-?40", (50, 15)),
            (r"DIP-?28", (35, 14)), (r"DIP-?16|DIP-?14", (19, 8)), (r"DIP-?8", (10, 8)),
            (r"ESP32|WROOM", (18, 25)),
        ]:
            if re.search(pat, pk):
                return wh
        return (9, 7)
    if pre in ("J", "P", "CN", "H", "JP"):
        for pat, wh in [
            (r"TYPE-?C|USB-?C|USBC", (9, 7.5)), (r"USB", (12, 6)), (r"HEADER|HDR|PIN|2\.54", (10, 4)),
            (r"PH2|XH2|ZH2|HY2|MX", (8, 5)), (r"SCREW|KF301|5\.08", (10, 8)), (r"DC-?005|DCJACK", (9, 11)),
        ]:
            if re.search(pat, pk):
                return wh
        return (8, 5)
    if pre in ("R", "C", "LED", "D", "TVS", "FB", "L"):
        for pat, wh in [
            (r"0201", (0.6, 0.3)), (r"0402", (1.0, 0.5)), (r"0603", (1.6, 0.8)), (r"0805", (2.0, 1.25)),
            (r"1206", (3.2, 1.6)), (r"SMA|SMB|SMC|DO-?214", (4.5, 2.7)), (r"TO-?92", (4.5, 4.5)),
        ]:
            if re.search(pat, pk):
                return wh
        return (2.0, 1.25)
    if pre in ("Y", "X", "XTAL"):
        return (5.0, 3.2)
    if pre in ("SW", "K", "KEY"):
        return (6, 6)
    if pre in ("BZ", "LS", "SPK"):
        return (12, 12)
    if pre in ("Q", "T", "VT"):
        return (10, 4.6) if re.search(r"TO-?220", pk) else (4.5, 3.0)
    if re.search(r"TO-?92", pk):
        return (4.5, 4.5)
    return (4.5, 3.5)


def build_parts(spec):
    """按封装生成焊盘几何；引脚编号来自网表。"""
    pin_nums = {}
    for n in spec.get("nets", []):
        for pin in n.get("pins", []):
            if "." not in str(pin):
                continue
            ref, num = str(pin).split(".", 1)
            pin_nums.setdefault(ref, [])
            if num not in pin_nums[ref]:
                pin_nums[ref].append(num)
    out = []
    for p in spec.get("parts", []):
        ref = p.get("ref", "")
        if not ref:
            continue
        nums = sorted(pin_nums.get(ref, []), key=lambda s: (int(re.sub(r"\D", "", s) or 999), s))
        if len(nums) < 2:
            nums = nums + ["2"] if len(nums) == 1 else ["1", "2"]
        n = len(nums)
        w, h = _pkg_size(ref, p.get("package", ""))
        pre = ref_prefix(ref)
        pads = []
        smd = True
        if n <= 2:
            w = max(w, 1.2)
            h = max(h, 0.8)
            pw = min(1.1, max(0.45, w * 0.32))
            ph = min(1.2, max(0.4, h * 0.62))
            pads.append({"num": nums[0], "dx": -(w / 2 - pw / 2), "dy": 0.0, "pw": pw, "ph": ph})
            pads.append({"num": nums[1], "dx": (w / 2 - pw / 2), "dy": 0.0, "pw": pw, "ph": ph})
        else:
            pk = str(p.get("package", "")).upper()
            pitch = 0.5 if re.search(r"LQFP|QFN|TQFP", pk) else (2.54 if re.search(r"DIP|HEADER|HDR|2\.54|PIN", pk) else 1.27)
            if pre in ("J", "P", "CN", "H", "JP") and pitch < 2.0:
                pitch = 2.54
            rows = int(math.ceil(n / 2.0))
            h = max(h, rows * pitch + 1.2)
            w = max(w, 4.0)
            pw = min(1.6, max(0.45, 1.0 if pitch >= 2.0 else 0.65))
            ph = max(0.35, min(1.4, pitch * 0.55))
            n_left = (n + 1) // 2
            for i, num in enumerate(nums):
                if i < n_left:
                    dy = -h / 2 + 0.8 + i * pitch + (rows - (i + 1)) * 0  # 从上往下排
                    dy = -((n_left - 1) * pitch) / 2 + i * pitch
                    pads.append({"num": num, "dx": -(w / 2 - pw / 2), "dy": dy, "pw": pw, "ph": ph})
                else:
                    j = i - n_left
                    n_right = n - n_left
                    dy = -((n_right - 1) * pitch) / 2 + j * pitch
                    pads.append({"num": num, "dx": (w / 2 - pw / 2), "dy": dy, "pw": pw, "ph": ph})
        out.append({"ref": ref, "name": p.get("name", ""), "value": p.get("value", ""), "package": p.get("package", ""),
                    "w": round(w, 2), "h": round(h, 2), "pads": pads, "pre": pre})
    return out


def place_parts(parts, bw, bh, edge, clearance, hole_r):
    """硬约束求解：全部器件在板框内、不重叠、离板边 >= edge、避开安装孔。"""
    usable_x0, usable_y0 = edge, edge
    usable_x1, usable_y1 = bw - edge, bh - edge
    gap = max(clearance + 0.6, 1.2)
    holes = []
    if bw >= 24 and bh >= 24:
        for hx, hy in [(3.0, 3.0), (bw - 3.0, 3.0), (3.0, bh - 3.0), (bw - 3.0, bh - 3.0)]:
            holes.append((hx, hy, hole_r + clearance + 0.4))

    def hit_hole(x, y, w, h):
        for hx, hy, rr in holes:
            nx = min(max(hx, x), x + w)
            ny = min(max(hy, y), y + h)
            if (nx - hx) ** 2 + (ny - hy) ** 2 < rr * rr:
                return True
        return False

    def priority(p):
        if p["pre"] in ("J", "P", "CN", "H", "JP"):
            return 0
        if p["pre"] in ("U", "MOD", "M", "IC", "MCU", "N", "RELAY", "RY"):
            return 1
        if p["pre"] in ("Y", "X", "XTAL", "SW", "K", "KEY", "Q", "T", "VT", "BZ", "LS"):
            return 2
        return 3

    order = sorted(parts, key=lambda p: (priority(p), p["ref"]))
    for attempt_gap in [gap, max(clearance + 0.3, 0.8), clearance + 0.1]:
        placed = []
        x, y = usable_x0, usable_y0
        row_h = 0.0
        ok = True
        for p in order:
            w, h = p["w"], p["h"]
            if w > usable_x1 - usable_x0 + 1e-6 or h > usable_y1 - usable_y0 + 1e-6:
                ok = False
                break
            tries = 0
            while True:
                tries += 1
                if tries > 400:
                    ok = False
                    break
                if x + w > usable_x1 + 1e-6:
                    x = usable_x0
                    y += row_h + attempt_gap
                    row_h = 0.0
                if hit_hole(x, y, w, h):
                    x = x + 1.0
                    continue
                if y + h > usable_y1 + 1e-6:
                    ok = False
                    break
                break
            if not ok:
                break
            placed.append(dict(p, x=round(x, 2), y=round(y, 2)))
            x += w + attempt_gap
            row_h = max(row_h, h)
        if ok:
            return placed, holes
    raise RuntimeError("器件在给定板框和间距约束下放不下：请增大板子尺寸、减少器件或减小最小间距")


def write_bom(parts, path):
    with open(path, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["位号", "名称", "型号/值", "封装", "数量"])
        groups = {}
        for p in parts:
            k = (p["value"], p["name"], p["package"])
            groups.setdefault(k, []).append(p["ref"])
        for (val, name, pkg), refs in groups.items():
            w.writerow([",".join(refs), name, val, pkg, len(refs)])


def route(spec, parts, bw, bh, layers, min_trace, min_space, edge, clearance):
    """双层/多层网格 A* 自动布线：满足线宽、间距、边距；返回 track 段与 via 列表。"""
    g = 0.5
    nx = int(math.ceil(bw / g)) + 1
    ny = int(math.ceil(bh / g)) + 1
    nlayers = max(2, int(layers))
    # 布线层：顶层 F.Cu 与底层 B.Cu；4/6 层时内层不作为信号层（保持参考平面完整）
    layer_ids = [0, nlayers - 1]  # 0 = F.Cu, last = B.Cu ; simplified 2 routing layers
    owner = [[[0] * nx for _ in range(ny)] for _ in range(2)]
    BLOCK = -1
    def in_board(ix, iy):
        x, y = ix * g, iy * g
        return (edge <= x <= bw - edge) and (edge <= y <= bh - edge)
    for ly in range(2):
        for iy in range(ny):
            for ix in range(nx):
                if not in_board(ix, iy):
                    owner[ly][iy][ix] = BLOCK
    carve_r = 1.2 + min_space + clearance
    # 封装占位（禁止走线穿过器件本体）
    for p in parts:
        x0, y0, x1, y1 = p["x"], p["y"], p["x"] + p["w"], p["y"] + p["h"]
        pad_keep = []
        for pad in p["pads"]:
            pad_keep.append((p["x"] + p["w"] / 2 + pad["dx"], p["y"] + p["h"] / 2 + pad["dy"]))
        ix0 = max(0, int(math.floor(x0 / g)) + 1)
        ix1 = min(nx - 1, int(math.ceil(x1 / g)) - 1)
        iy0 = max(0, int(math.floor(y0 / g)) + 1)
        iy1 = min(ny - 1, int(math.ceil(y1 / g)) - 1)
        for iy in range(iy0, iy1 + 1):
            for ix in range(ix0, ix1 + 1):
                cx, cy = ix * g, iy * g
                near_pad = any((cx - px) ** 2 + (cy - py) ** 2 <= carve_r ** 2 for px, py in pad_keep)
                if not near_pad:
                    owner[0][iy][ix] = BLOCK
                    owner[1][iy][ix] = BLOCK
    # 安装孔禁布区
    if bw >= 24 and bh >= 24:
        for hx, hy in [(3.0, 3.0), (bw - 3.0, 3.0), (3.0, bh - 3.0), (bw - 3.0, bh - 3.0)]:
            for ly in range(2):
                for iy in range(ny):
                    for ix in range(nx):
                        cx, cy = ix * g, iy * g
                        if (cx - hx) ** 2 + (cy - hy) ** 2 <= (2.4) ** 2:
                            owner[ly][iy][ix] = BLOCK
    # 网络与焊盘定位
    net_index = {}
    for i, n in enumerate(spec.get("nets", [])):
        net_index[n["name"]] = i + 1
    ref_map = {p["ref"]: p for p in parts}
    net_pads = {n["name"]: [] for n in spec.get("nets", [])}
    pad_cell_used = {}
    for p in parts:
        for pad in p["pads"]:
            cx = p["x"] + p["w"] / 2 + pad["dx"]
            cy = p["y"] + p["h"] / 2 + pad["dy"]
            ix = max(1, min(nx - 2, int(round(cx / g))))
            iy = max(1, min(ny - 2, int(round(cy / g))))
            pad["gx"], pad["gy"] = ix, iy
            pin_full = p["ref"] + "." + pad["num"]
            netname = None
            for n in spec.get("nets", []):
                if pin_full in n.get("pins", []):
                    netname = n["name"]
                    break
            pad["net"] = netname
            key = (ix, iy)
            if key in pad_cell_used and pad_cell_used[key] != netname:
                # 两个不同网络的焊盘落到同一格：轻微错开，避免短路
                ix = min(nx - 2, ix + 1) if ix + 1 < nx - 1 else ix - 1
                pad["gx"], pad["gy"] = ix, iy
                key = (ix, iy)
            pad_cell_used[key] = netname
            if netname:
                net_pads.setdefault(netname, []).append((p["ref"], pad["num"], ix, iy))
                owner[0][iy][ix] = netname
                owner[1][iy][ix] = netname
    rc = max(1, int(math.ceil(min_space / g)))
    vias = []
    segments = []
    unrouted = []

    def blocked(ly, ix, iy, net):
        if ix < 0 or iy < 0 or ix >= nx or iy >= ny:
            return True
        for dy in range(-rc, rc + 1):
            for dx in range(-rc, rc + 1):
                if dx * dx + dy * dy > (rc + 0.2) ** 2:
                    continue
                jx, jy = ix + dx, iy + dy
                if jx < 0 or jy < 0 or jx >= nx or jy >= ny:
                    return True
                o = owner[ly][jy][jx]
                if o == BLOCK:
                    return True
                if o != 0 and o != net and not isinstance(o, str):
                    return True
                if isinstance(o, str) and o != net:
                    return True
        return False

    nets = [n for n in spec.get("nets", []) if len(n.get("pins", [])) >= 2]
    nets.sort(key=lambda n: (len(n["pins"]), n["name"].upper().endswith("GND")))
    seg_count = 0
    for n in nets:
        name = n["name"]
        net = net_index[name]
        pins = net_pads.get(name, [])
        if len(pins) < 2:
            continue
        connected = {(pins[0][2], pins[0][3])}
        remaining = list(pins[1:])
        for pin in remaining:
            tx, ty = pin[2], pin[3]
            target = (tx, ty)
            sources = list(connected)
            pq = []
            best = {}
            for (sx, sy) in sources:
                for ly in range(2):
                    st = (ly, sx, sy)
                    best[st] = 0.0
                    heapq.heappush(pq, (abs(sx - tx) + abs(sy - ty), 0.0, ly, sx, sy))
            prev = {}
            found = None
            pops = 0
            while pq and pops < 40000:
                f, cst, ly, x, y = heapq.heappop(pq)
                pops += 1
                if cst > best.get((ly, x, y), 1e18) + 1e-9:
                    continue
                if (x, y) == target:
                    found = (ly, x, y)
                    break
                # same layer moves
                for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    ax, ay = x + dx, y + dy
                    if (ax, ay) == target:
                        pass
                    elif blocked(ly, ax, ay, name):
                        continue
                    step = 1.0 if ((ly == 0 and dy == 0) or (ly == 1 and dx == 0)) else 1.18
                    nc = cst + step
                    st = (ly, ax, ay)
                    if nc < best.get(st, 1e18) - 1e-9:
                        best[st] = nc
                        prev[st] = (ly, x, y)
                        heapq.heappush(pq, (nc + abs(ax - tx) + abs(ay - ty), nc, ly, ax, ay))
                # via
                nl = 1 - ly
                if not blocked(nl, x, y, name):
                    nc = cst + 4.0
                    st = (nl, x, y)
                    if nc < best.get(st, 1e18) - 1e-9:
                        best[st] = nc
                        prev[st] = (ly, x, y)
                        heapq.heappush(pq, (nc + abs(x - tx) + abs(y - ty), nc, nl, x, y))
            if not found:
                unrouted.append({"net": name, "pin": pin[0] + "." + pin[1], "reason": "布线通道不足或需要更多层/手工调整"})
                continue
            # 回溯
            path = []
            cur = found
            while cur in prev:
                path.append(cur)
                cur = prev[cur]
            path.append(cur)
            path.reverse()
            # 标记占用并转换线段/过孔
            last_x = last_y = last_ly = None
            run_start = None
            for (ly, x, y) in path:
                owner[ly][y][x] = name
                connected.add((x, y))
                if last_ly is None:
                    last_ly, last_x, last_y = ly, x, y
                    run_start = (x, y)
                elif ly != last_ly:
                    if (run_start[0], run_start[1]) != (last_x, last_y):
                        segments.append({"net": name, "layer": "F.Cu" if last_ly == 0 else "B.Cu",
                                         "x1": run_start[0] * g, "y1": run_start[1] * g, "x2": last_x * g, "y2": last_y * g})
                        seg_count += 1
                    vias.append({"net": name, "x": x * g, "y": y * g})
                    last_ly, last_x, last_y = ly, x, y
                    run_start = (x, y)
                elif (x, y) != (last_x, last_y) and (last_x - x) != 0 and (last_y - y) != 0:
                    segments.append({"net": name, "layer": "F.Cu" if last_ly == 0 else "B.Cu",
                                     "x1": run_start[0] * g, "y1": run_start[1] * g, "x2": last_x * g, "y2": last_y * g})
                    seg_count += 1
                    run_start = (last_x, last_y)
                last_ly, last_x, last_y = ly, x, y
            if last_ly is not None and (run_start[0], run_start[1]) != (last_x, last_y):
                segments.append({"net": name, "layer": "F.Cu" if last_ly == 0 else "B.Cu",
                                 "x1": run_start[0] * g, "y1": run_start[1] * g, "x2": last_x * g, "y2": last_y * g})
                seg_count += 1
    return segments, vias, unrouted


def write_kicad_pcb(spec, parts, segments, vias, path, bw, bh, layers, thickness):
    ox, oy = 100.0, 100.0
    nets = spec.get("nets", [])
    net_id = {n["name"]: i + 1 for i, n in enumerate(nets)}
    L = []
    L.append('(kicad_pcb (version 20211014) (generator pcbnew)')
    L.append('  (general (thickness %s))' % thickness)
    L.append('  (paper "A4")')
    L.append('  (layers')
    L.append('    (0 "F.Cu" signal)')
    if layers >= 4:
        L.append('    (1 "In1.Cu" power)')
        L.append('    (2 "In2.Cu" power)')
    if layers >= 6:
        L.append('    (3 "In3.Cu" signal)')
        L.append('    (4 "In4.Cu" signal)')
    L.append('    (31 "B.Cu" signal)')
    L.append('    (37 "F.SilkS" user "F.Silkscreen")')
    L.append('    (44 "Edge.Cuts" user)')
    L.append('  )')
    L.append('  (setup (pad_to_mask_clearance 0))')
    L.append('  (net 0 "")')
    for n in nets:
        L.append('  (net %d %s)' % (net_id[n["name"]], q(n["name"])))
    for p in parts:
        px, py = ox + p["x"] + p["w"] / 2, oy + p["y"] + p["h"] / 2
        m = re.match(r"[A-Za-z]+", p["ref"])
        prefix = (m.group(0) if m else "U") + "_" + re.sub(r"[^A-Za-z0-9_.-]", "_", str(p.get("package") or "auto"))
        L.append('  (footprint %s (layer "F.Cu") (tstamp %s) (at %.3f %.3f)' % (q("auto:" + prefix), uid(), px, py))
        L.append('    (attr smd)')
        L.append('    (fp_text reference %s (at 0 %.3f) (layer "F.SilkS") (tstamp %s) (effects (font (size 1 1) (thickness 0.15))))' % (q(p["ref"]), -(p["h"] / 2 + 1.0), uid()))
        L.append('    (fp_text value %s (at 0 %.3f) (layer "F.Fab") hide (tstamp %s) (effects (font (size 1 1) (thickness 0.15))))' % (q(p["value"] or p["name"] or ""), p["h"] / 2 + 1.0, uid()))
        L.append('    (fp_rect (start %.3f %.3f) (end %.3f %.3f) (stroke (width 0.1) (type default)) (fill none) (layer "F.SilkS") (tstamp %s))' % (-p["w"] / 2, -p["h"] / 2, p["w"] / 2, p["h"] / 2, uid()))
        for pad in p["pads"]:
            netname = pad.get("net")
            netpart = (' (net %d %s)' % (net_id[netname], q(netname))) if netname and netname in net_id else ""
            L.append('    (pad %s smd rect (at %.3f %.3f) (size %.3f %.3f) (layers "F.Cu" "F.Paste" "F.Mask")%s (tstamp %s))' % (
                q(pad["num"]), pad["dx"], pad["dy"], pad["pw"], pad["ph"], netpart, uid()))
        L.append('  )')
    # 安装孔
    if bw >= 24 and bh >= 24:
        for i, (hx, hy) in enumerate([(3.0, 3.0), (bw - 3.0, 3.0), (3.0, bh - 3.0), (bw - 3.0, bh - 3.0)], 1):
            L.append('  (footprint "auto:MountingHole_M3" (layer "F.Cu") (tstamp %s) (at %.3f %.3f)' % (uid(), ox + hx, oy + hy))
            L.append('    (attr exclude_from_pos_files exclude_from_bom)')
            L.append('    (fp_text reference %s (at 0 2.6) (layer "F.SilkS") (tstamp %s) (effects (font (size 0.8 0.8) (thickness 0.12))))' % (q("H%d" % i), uid()))
            L.append('    (fp_text value "" (at 0 0) (layer "F.Fab") hide (tstamp %s))' % uid())
            L.append('    (pad "" np_thru_hole circle (at 0 0) (size 3.2 3.2) (drill 3.2) (layers "*.Cu" "*.Mask") (tstamp %s))' % uid())
            L.append('  )')
    # 板框
    L.append('  (gr_rect (start %.3f %.3f) (end %.3f %.3f) (stroke (width 0.12) (type default)) (fill none) (layer "Edge.Cuts") (tstamp %s))' % (ox, oy, ox + bw, oy + bh, uid()))
    # 走线
    for s in segments:
        L.append('  (segment (start %.3f %.3f) (end %.3f %.3f) (width %.3f) (layer %s) (net %d) (tstamp %s))' % (
            ox + s["x1"], oy + s["y1"], ox + s["x2"], oy + s["y2"], s["width"] if "width" in s else 0.25,
            q(s["layer"]), net_id.get(s["net"], 0), uid()))
    for v in vias:
        L.append('  (via (at %.3f %.3f) (size 0.7) (drill 0.35) (layers "F.Cu" "B.Cu") (net %d) (tstamp %s))' % (
            ox + v["x"], oy + v["y"], net_id.get(v["net"], 0), uid()))
    L.append(')')
    Path(path).write_text("\n".join(L) + "\n", encoding="utf-8")


def main():
    spec = SPEC or {}
    if not spec or not spec.get("parts"):
        print("没有内嵌设计数据。请在页面「画板」生成设计后再下载本脚本。")
        return 2
    out_dir = Path("pcb_auto_out")
    out_dir.mkdir(parents=True, exist_ok=True)
    b = spec.get("board", {})
    bw = float(b.get("width_mm", 60))
    bh = float(b.get("height_mm", 40))
    layers = int(b.get("layers", 2))
    thickness = float(b.get("thickness_mm", 1.6))
    min_trace = float(b.get("min_trace_mm", 0.2))
    min_space = float(b.get("min_space_mm", 0.2))
    edge = float(b.get("edge_clearance_mm", 1.0))
    width = max(0.25, min_trace)
    parts = build_parts(spec)
    report = []
    try:
        placed, holes = place_parts(parts, bw, bh, edge, min_space, 1.6)
    except Exception as e:
        report.append("# 自动设计报告\n\n摆放失败：" + str(e) + "\n")
        (out_dir / "report.md").write_text("\n".join(report), encoding="utf-8")
        print("摆放失败：", e)
        return 1
    segments, vias, unrouted = route(spec, placed, bw, bh, layers, min_trace, min_space, edge, min_space)
    for s in segments:
        s["width"] = width
    write_kicad_pcb(spec, placed, segments, vias, out_dir / "design.kicad_pcb", bw, bh, layers, thickness)
    write_bom(placed, out_dir / "bom.csv")
    (out_dir / "spec_used.json").write_text(json.dumps(spec, ensure_ascii=False, indent=1), encoding="utf-8")
    routed_ok = sum(1 for n in spec.get("nets", []) if len(n.get("pins", [])) >= 2) - len(set(u["net"] for u in unrouted))
    report.append("# 本地 EDA 自动设计报告\n")
    report.append("- 板框：%s × %s mm，%d 层，板厚 %s mm" % (bw, bh, layers, thickness))
    report.append("- 硬约束：最小线宽 %.2f mm，最小间距 %.2f mm，板边间距 %.2f mm，避开安装孔" % (min_trace, min_space, edge))
    report.append("- 器件：%d 个，全部摆放在板框内且互不重叠" % len(placed))
    report.append("- 走线：%d 段，过孔 %d 个；网络布通 %d / %d" % (len(segments), len(vias), max(0, routed_ok), sum(1 for n in spec.get("nets", []) if len(n.get("pins", [])) >= 2)))
    report.append("- 输出：design.kicad_pcb、bom.csv、spec_used.json")
    if unrouted:
        report.append("\n## 需要手工补线的网络\n")
        groups = {}
        for u in unrouted:
            groups.setdefault(u["net"], []).append(u["pin"])
        for k, v in groups.items():
            report.append("- `%s`：还有 %d 个引脚未连通（%s）——%s" % (k, len(v), "、".join(v[:6]) + ("…" if len(v) > 6 else ""), unrouted[0]["reason"]))
        report.append("\n可以在 KiCad 或嘉立创 EDA（导入 KiCad 工程）里打开 design.kicad_pcb 补线，或增大板框 / 层数后重新生成。")
    kicad_cli = shutil.which("kicad-cli") or shutil.which("kicad-cli.exe")
    if kicad_cli:
        try:
            r = subprocess.run([kicad_cli, "pcb", "drc", "--format", "report", "-o", str(out_dir / "drc.rpt"), str(out_dir / "design.kicad_pcb")],
                               capture_output=True, text=True, timeout=180)
            report.append("\n## kicad-cli DRC\n\n已自动运行 kicad-cli DRC，详情见 drc.rpt（返回码 %d）。" % r.returncode)
        except Exception as e:
            report.append("\n## kicad-cli DRC\n\n调用失败：%s（可手动在 KiCad 里打开 design.kicad_pcb 运行 DRC）" % e)
    else:
        report.append("\n## 下一步\n\n未检测到 kicad-cli：请用 KiCad 打开 pcb_auto_out/design.kicad_pcb 检查并运行 DRC；嘉立创 EDA 可用「导入 KiCad 工程」打开继续编辑。")
    (out_dir / "report.md").write_text("\n".join(report) + "\n", encoding="utf-8")
    print("完成：", out_dir.resolve() / "design.kicad_pcb")
    print("布通 %s / %s 个网络，未布通 %d 处；详见 report.md" % (max(0, routed_ok), sum(1 for n in spec.get("nets", []) if len(n.get("pins", [])) >= 2), len(unrouted)))
    return 0


if __name__ == "__main__":
    sys.exit(main())