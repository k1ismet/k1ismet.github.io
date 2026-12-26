#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""PCB 设计小助手 · 本地 EDA 自动设计包

用法：
  1. 在页面「画板」生成设计后，点「下载本地自动设计包」，得到本脚本（已内嵌当前设计的元件、网络和硬约束）。
  2. 本机装好 Python 3 和 KiCad（建议 7/8，带 kicad-cli）后运行：
         python pcb_auto_design.py
     Windows 默认输出到 E:\\pcb-projects\\<项目名>；也可用 --out 指定目录、--open 自动打开 KiCad、
         --list-eda 查看本机检测到的 EDA。
  3. 输出目录下会生成：
        design.kicad_pcb   可在 KiCad / 嘉立创 EDA（导入 KiCad 工程）里打开继续编辑的板文件
        design.net         KiCad 网表
        bom.csv / cpl.csv  元件清单 / 贴片坐标
        gerber.zip         整套 Gerber 与钻孔文件初稿（GND 为底层整板地平面）
        spec_used.json     本次使用的约束与网表
        report.md          约束检查、摆放与布线结果（含未能自动布通的网络）
        README_先看我.md   白话使用说明与检测到的本机 EDA
        _history.jsonl     输出目录上一级只追加一条历史记录，方便核对
  说明：自动设计按硬约束（板框、层数、边距、最小线宽/间距、安装孔、连接器靠边）求解摆放与布线；
        GND 由底层地平面承担；自动布线不保证 100% 布通，未布通的网络会在 report.md 里列出。
        Gerber 为自动初稿，投板前请在本地 EDA 里补齐位号丝印、复核封装并跑 DRC。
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


def ground_plane_net(spec):
    """只在地网络唯一且明确叫 GND / VSS / 0V 时使用底层整板地平面，避免把 AGND/PGND 短在一起。"""
    names = []
    for n in spec.get("nets", []):
        nm = str(n.get("name") or "").strip()
        if re.fullmatch(r"(GND|VSS|0V)", nm, re.I) and len(n.get("pins") or []) >= 2:
            names.append(n["name"])
    uniq = sorted(set(names))
    return uniq[0] if len(uniq) == 1 else None


def route(spec, parts, bw, bh, layers, min_trace, min_space, edge, clearance):
    """双层自动布线初稿：顶层走线 + 底层走线 + 底层整板 GND 地平面。

    硬约束：线宽、间距、板边；GND 焊盘各打一个过孔到底层地平面；非地过孔和底层走线
    在生成 Gerber 时会自动从地平面挖出安全间距。会尝试多种网络顺序取布通最多的结果。
    """
    g = 0.5
    nx = int(math.ceil(bw / g)) + 1
    ny = int(math.ceil(bh / g)) + 1
    nlayers = max(2, int(layers))
    BLOCK = -1
    gnd_net = ground_plane_net(spec)
    net_index = {}
    for i, n in enumerate(spec.get("nets", [])):
        net_index[n["name"]] = i + 1
    base_net_pads = {n["name"]: [] for n in spec.get("nets", [])}
    pin_pos = {}
    for p in parts:
        for pad in p["pads"]:
            pin_pos[p["ref"] + "." + str(pad["num"])] = (p["x"] + p["w"] / 2 + pad["dx"], p["y"] + p["h"] / 2 + pad["dy"])
            pin_full = p["ref"] + "." + str(pad["num"])
            netname = None
            for n in spec.get("nets", []):
                if pin_full in n.get("pins", []):
                    netname = n["name"]
                    break
            pad["_netname"] = netname
            if netname:
                base_net_pads.setdefault(netname, []).append((p["ref"], pad["num"]))

    def net_span(n):
        pts = [pin_pos[x] for x in n.get("pins", []) if x in pin_pos]
        if not pts:
            return 0.0
        return (max(p[0] for p in pts) - min(p[0] for p in pts)) + (max(p[1] for p in pts) - min(p[1] for p in pts))

    def route_once(order_names):
        owner = [[[0] * nx for _ in range(ny)] for _ in range(2)]

        def in_board(ix, iy):
            x, y = ix * g, iy * g
            return (edge <= x <= bw - edge) and (edge <= y <= bh - edge)

        for ly in range(2):
            for iy in range(ny):
                for ix in range(nx):
                    if not in_board(ix, iy):
                        owner[ly][iy][ix] = BLOCK
        carve_r = 1.2 + min_space + clearance
        # 封装占位：只有顶层被器件本体挡住；底层可以从器件下面穿线
        for p in parts:
            x0, y0, x1, y1 = p["x"], p["y"], p["x"] + p["w"], p["y"] + p["h"]
            pad_keep = [(p["x"] + p["w"] / 2 + pad["dx"], p["y"] + p["h"] / 2 + pad["dy"]) for pad in p["pads"]]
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
        # 安装孔禁布区
        holes = []
        if bw >= 24 and bh >= 24:
            holes = [(3.0, 3.0), (bw - 3.0, 3.0), (3.0, bh - 3.0), (bw - 3.0, bh - 3.0)]
            for hx, hy in holes:
                for ly in range(2):
                    for iy in range(ny):
                        for ix in range(nx):
                            cx, cy = ix * g, iy * g
                            if (cx - hx) ** 2 + (cy - hy) ** 2 <= (2.4) ** 2:
                                owner[ly][iy][ix] = BLOCK
        # 焊盘落格
        pad_cell_used = {}
        net_pads = {n["name"]: [] for n in spec.get("nets", [])}
        pad_rects = []
        for p in parts:
            for pad in p["pads"]:
                cx = p["x"] + p["w"] / 2 + pad["dx"]
                cy = p["y"] + p["h"] / 2 + pad["dy"]
                pad_rects.append((cx - pad["pw"] / 2, cy - pad["ph"] / 2, cx + pad["pw"] / 2, cy + pad["ph"] / 2, pad["_netname"]))
                ix = max(1, min(nx - 2, int(round(cx / g))))
                iy = max(1, min(ny - 2, int(round(cy / g))))
                pad["gx"], pad["gy"] = ix, iy
                netname = pad["_netname"]
                pad["net"] = netname
                key = (ix, iy)
                if key in pad_cell_used and pad_cell_used[key] != netname:
                    ix = min(nx - 2, ix + 1) if ix + 1 < nx - 1 else ix - 1
                    pad["gx"], pad["gy"] = ix, iy
                    key = (ix, iy)
                pad_cell_used[key] = netname
                if netname:
                    net_pads.setdefault(netname, []).append((p["ref"], pad["num"], ix, iy))
                    owner[0][iy][ix] = netname
        pad_cells_top = {(pad["gx"], pad["gy"]) for p in parts for pad in p["pads"]}
        fixed_segments = []
        fixed_vias = []
        # GND 地平面：先给每个 GND 焊盘找旁边空位打孔（避开焊盘，尽量不打在焊盘正上方）
        if gnd_net:
            used_via_pts = []
            for p in parts:
                pcx, pcy = p["x"] + p["w"] / 2, p["y"] + p["h"] / 2
                for pad in p["pads"]:
                    if pad.get("net") != gnd_net:
                        continue
                    px, py = pcx + pad["dx"], pcy + pad["dy"]
                    dx, dy = px - pcx, py - pcy
                    if abs(dx) + abs(dy) < 1e-6:
                        dx, dy = 1.0, 0.0
                    ln = math.hypot(dx, dy)
                    ux, uy = dx / ln, dy / ln
                    cand_pts = []
                    for dist in (0.9, 1.2, 1.5, 1.8, 2.2):
                        for ang in (0, 45, -45, 90, -90):
                            a = math.radians(ang)
                            vx = ux * math.cos(a) - uy * math.sin(a)
                            vy = ux * math.sin(a) + uy * math.cos(a)
                            cand_pts.append((px + vx * dist, py + vy * dist))
                    chosen = None
                    for (vx, vy) in cand_pts:
                        if not (edge + 0.4 <= vx <= bw - edge - 0.4 and edge + 0.4 <= vy <= bh - edge - 0.4):
                            continue
                        bad = False
                        for (rx0, ry0, rx1, ry1, rn) in pad_rects:
                            if rx0 - 0.45 <= vx <= rx1 + 0.45 and ry0 - 0.45 <= vy <= ry1 + 0.45:
                                bad = True
                                break
                        if bad:
                            continue
                        if any((vx - hx) ** 2 + (vy - hy) ** 2 < 2.3 ** 2 for hx, hy in holes):
                            continue
                        if any((vx - ax) ** 2 + (vy - ay) ** 2 < 0.9 ** 2 for ax, ay in used_via_pts):
                            continue
                        # 顶层连线从焊盘中心到过孔不能穿过别的网络焊盘
                        okline = True
                        steps = max(2, int(math.ceil(math.hypot(vx - px, vy - py) / 0.25)))
                        for k in range(1, steps + 1):
                            sx = px + (vx - px) * k / steps
                            sy = py + (vy - py) * k / steps
                            six, siy = int(round(sx / g)), int(round(sy / g))
                            if 0 <= six < nx and 0 <= siy < ny:
                                oo = owner[0][siy][six]
                                if oo not in (0, gnd_net, BLOCK) and isinstance(oo, str) and oo != gnd_net:
                                    okline = False
                                    break
                                if oo == BLOCK:
                                    # 允许穿出器件本体一点，但不能穿过别的器件本体
                                    okline = False
                                    break
                        if okline:
                            chosen = (vx, vy)
                            break
                    if not chosen:
                        chosen = (px, py)
                    vx, vy = chosen
                    used_via_pts.append((vx, vy))
                    fixed_vias.append({"net": gnd_net, "x": vx, "y": vy})
                    if abs(vx - px) + abs(vy - py) > 1e-6:
                        fixed_segments.append({"net": gnd_net, "layer": "F.Cu", "x1": px, "y1": py, "x2": vx, "y2": vy, "width": 0.35})
                        steps = max(2, int(math.ceil(math.hypot(vx - px, vy - py) / 0.25)))
                        for k in range(1, steps + 1):
                            six = int(round((px + (vx - px) * k / steps) / g))
                            siy = int(round((py + (vy - py) * k / steps) / g))
                            if 0 <= six < nx and 0 <= siy < ny:
                                owner[0][siy][six] = "__GND__"
                    for ly in (0, 1):
                        vix, viy = int(round(vx / g)), int(round(vy / g))
                        if 0 <= vix < nx and 0 <= viy < ny:
                            owner[ly][viy][vix] = "__GND__"
            # end GND pads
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
                    if o != 0 and o != net:
                        return True
            return False

        nets = [n for n in spec.get("nets", []) if len(n.get("pins", [])) >= 2 and not (gnd_net and n["name"] == gnd_net)]
        order_map = {name: i for i, name in enumerate(order_names)}
        nets.sort(key=lambda n: (order_map.get(n["name"], 9999), n["name"]))
        for n in nets:
            name = n["name"]
            net = net_index[name]
            pins = net_pads.get(name, [])
            if len(pins) < 2:
                continue
            connected = {(0, pins[0][2], pins[0][3])}
            remaining = list(pins[1:])
            while remaining:
                remaining.sort(key=lambda pp: min(abs(pp[2] - sx) + abs(pp[3] - sy) for _, sx, sy in connected))
                pin = remaining[0]
                target = (pin[2], pin[3])
                target_set = {(pp[2], pp[3]) for pp in remaining}
                pq = []
                best = {}
                for (ly, sx, sy) in connected:
                    st = (ly, sx, sy)
                    best[st] = 0.0
                    heapq.heappush(pq, (abs(sx - target[0]) + abs(sy - target[1]), 0.0, ly, sx, sy))
                prev = {}
                found = None
                pops = 0
                while pq and pops < 60000:
                    f, cst, ly, x, y = heapq.heappop(pq)
                    pops += 1
                    if cst > best.get((ly, x, y), 1e18) + 1e-9:
                        continue
                    if ly == 0 and (x, y) in target_set:
                        found = (ly, x, y)
                        break
                    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                        ax, ay = x + dx, y + dy
                        if ly == 0 and (ax, ay) in target_set:
                            pass
                        else:
                            escaping = (ly == 0 and (x, y) in pad_cells_top and 0 <= ax < nx and 0 <= ay < ny
                                        and owner[ly][ay][ax] in (0, net) and (ax, ay) not in pad_cells_top)
                            if not escaping and blocked(ly, ax, ay, name):
                                continue
                        step = 1.0 if ((ly == 0 and dy == 0) or (ly == 1 and dx == 0)) else 1.18
                        nc = cst + step
                        st = (ly, ax, ay)
                        if nc < best.get(st, 1e18) - 1e-9:
                            best[st] = nc
                            prev[st] = (ly, x, y)
                            heapq.heappush(pq, (nc + abs(ax - target[0]) + abs(ay - target[1]), nc, ly, ax, ay))
                    nl = 1 - ly
                    if ly == 0 and (x, y) in pad_cells_top:
                        pass
                    elif not blocked(nl, x, y, name):
                        nc = cst + 4.0
                        st = (nl, x, y)
                        if nc < best.get(st, 1e18) - 1e-9:
                            best[st] = nc
                            prev[st] = (ly, x, y)
                            heapq.heappush(pq, (nc + abs(x - target[0]) + abs(y - target[1]), nc, nl, x, y))
                if not found:
                    unrouted.append({"net": name, "pin": pin[0] + "." + pin[1], "reason": "布线通道不足或需要更多层/手工调整"})
                    remaining.pop(0)
                    continue
                path = []
                cur = found
                while cur in prev:
                    path.append(cur)
                    cur = prev[cur]
                path.append(cur)
                path.reverse()
                last_x = last_y = last_ly = None
                run_start = None
                for (ly, x, y) in path:
                    owner[ly][y][x] = name
                    connected.add((ly, x, y))
                    if last_ly is None:
                        last_ly, last_x, last_y = ly, x, y
                        run_start = (x, y)
                    elif ly != last_ly:
                        if (run_start[0], run_start[1]) != (last_x, last_y):
                            segments.append({"net": name, "layer": "F.Cu" if last_ly == 0 else "B.Cu",
                                             "x1": run_start[0] * g, "y1": run_start[1] * g, "x2": last_x * g, "y2": last_y * g})
                        vias.append({"net": name, "x": x * g, "y": y * g})
                        last_ly, last_x, last_y = ly, x, y
                        run_start = (x, y)
                    elif (x, y) != (last_x, last_y) and (last_x - x) != 0 and (last_y - y) != 0:
                        segments.append({"net": name, "layer": "F.Cu" if last_ly == 0 else "B.Cu",
                                         "x1": run_start[0] * g, "y1": run_start[1] * g, "x2": last_x * g, "y2": last_y * g})
                        run_start = (last_x, last_y)
                    last_ly, last_x, last_y = ly, x, y
                if last_ly is not None and (run_start[0], run_start[1]) != (last_x, last_y):
                    segments.append({"net": name, "layer": "F.Cu" if last_ly == 0 else "B.Cu",
                                     "x1": run_start[0] * g, "y1": run_start[1] * g, "x2": last_x * g, "y2": last_y * g})
                top_cells = {(x, y) for (ly, x, y) in path if ly == 0}
                remaining = [pp for pp in remaining if (pp[2], pp[3]) not in top_cells]
        return fixed_segments + segments, fixed_vias + vias, unrouted

    nets_all = [n for n in spec.get("nets", []) if len(n.get("pins", [])) >= 2 and not (gnd_net and n["name"] == gnd_net)]
    names = [n["name"] for n in nets_all]
    pwr_set = re.compile(r"(3V3|3\.3V|5V|1V8|1\.8V|12V|24V|VCC|VDD|VBAT|VIN|VSYS)", re.I)
    pwr = sorted([n["name"] for n in nets_all if pwr_set.search(n["name"])])
    rest = [n["name"] for n in nets_all if n["name"] not in pwr]
    by_span = [n["name"] for n in sorted(nets_all, key=net_span)]
    orders = []
    if names:
        orders.append(pwr + [x for x in by_span if x not in pwr])
        orders.append([x for x in by_span if x not in pwr] + pwr)
        orders.append([n["name"] for n in sorted(nets_all, key=lambda n: (len(n.get("pins", [])), n["name"]))])
        orders.append(pwr + [x for x in sorted(rest, key=lambda x: next((-len(n.get("pins", [])) for n in nets_all if n["name"] == x), 0))])
        import random
        two = [n["name"] for n in nets_all if len(n.get("pins", [])) == 2]
        rest_all = [n["name"] for n in nets_all if n["name"] not in two]
        for seed in range(12):
            rnd = random.Random(seed)
            tw = two[:]; rs = rest_all[:]
            rnd.shuffle(tw); rnd.shuffle(rs)
            order = tw[:]
            for pn in ("3V3", "5V"):
                if pn in rs:
                    order.insert(rnd.randint(0, len(order)), pn)
                    rs.remove(pn)
            order += rs
            orders.append(order)
    if not orders:
        return route_once([])
    best = None
    seen = set()
    for order in orders:
        key = tuple(order)
        if key in seen:
            continue
        seen.add(key)
        res = route_once(order)
        score = (-len(set(u["net"] for u in res[2])), -len(res[2]), -len(res[1]))
        if best is None or score > best[0]:
            best = (score, res)
        if not res[2]:
            break
    return best[1]


def write_kicad_pcb(spec, parts, segments, vias, path, bw, bh, layers, thickness, ground_net=None):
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
    if ground_net and ground_net in net_id:
        p = 0.5
        L.append('  (zone (net %d) (net_name %s) (layer "B.Cu") (tstamp %s) (hatch edge 0.508)' % (net_id[ground_net], q(ground_net), uid()))
        L.append('    (connect_pads (clearance %.3f)) (min_thickness 0.25) (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3))' % max(0.253, 0.3))
        L.append('    (polygon (pts (xy %.3f %.3f) (xy %.3f %.3f) (xy %.3f %.3f) (xy %.3f %.3f))))' % (
            ox + p, oy + p, ox + bw - p, oy + p, ox + bw - p, oy + bh - p, ox + p, oy + bh - p))
    L.append(')')
    Path(path).write_text("\n".join(L) + "\n", encoding="utf-8")


def _holes(bw, bh):
    if bw >= 24 and bh >= 24:
        return [(3.0, 3.0), (bw - 3.0, 3.0), (3.0, bh - 3.0), (bw - 3.0, bh - 3.0)]
    return []


def write_cpl(parts, bw, bh, path):
    """贴片坐标文件（兼容嘉立创 / JLCPCB 常见列名；本工具所有器件均放顶层）。"""
    with open(path, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["Designator", "Val", "Package", "Mid X", "Mid Y", "Rotation", "Layer"])
        for p in parts:
            w.writerow([
                p["ref"], p.get("value") or p.get("name") or "", p.get("package") or "",
                round(p["x"] + p["w"] / 2.0, 3), round(p["y"] + p["h"] / 2.0, 3), 0, "Top",
            ])


def write_netlist(spec, path):
    """导出通用 KiCad 网表（Eeschema 兼容的 S-expression，可用于继续导入 PCB）。"""
    parts = spec.get("parts") or []
    nets = spec.get("nets") or []
    L = ['(export (version "E")', '  (design)', '    (source "PCB 设计小助手")', '    (date "%s")' % _iso_now(), '  )', '  (components']
    for p in parts:
        if not p.get("ref"):
            continue
        L.append('    (comp (ref %s) (value %s) (footprint %s))' % (q(p["ref"]), q(p.get("value") or p.get("name") or ""), q("auto:" + str(p.get("package") or "auto"))))
    L.append('  )')
    L.append('  (nets')
    nid = 0
    for n in nets:
        pins = [x for x in (n.get("pins") or []) if "." in str(x)]
        if not pins:
            continue
        nid += 1
        L.append('    (net (code "%d") (name %s)' % (nid, q(n.get("name") or ("N%d" % nid))))
        for pin in pins:
            ref, num = str(pin).split(".", 1)
            L.append('      (node (ref %s) (pin %s))' % (q(ref), q(num)))
        L.append('    )')
    L.append('  )')
    L.append(')')
    Path(path).write_text("\n".join(L) + "\n", encoding="utf-8")


def _iso_now():
    return __import__("datetime").datetime.now().astimezone().isoformat(timespec="seconds")


class _Gerber:
    """最小但合法的 RS-274X 输出器：坐标单位 mm，4.6 格式，绝对坐标，Y 轴向上。"""

    def __init__(self, bh):
        self.bh = bh
        self.apertures = {}
        self.order = []
        self.body = []
        self.cur = None

    def _aperture(self, kind, params):
        key = (kind, tuple(round(float(v), 3) for v in params))
        if key not in self.apertures:
            d = 10 + len(self.order)
            self.apertures[key] = d
            p = "X".join("%.3f" % v for v in params)
            self.order.append("%%ADD%d%s,%s*%%" % (d, kind, p))
        return self.apertures[key]

    def use(self, d):
        if self.cur != d:
            self.body.append("D%d*" % d)
            self.cur = d

    def _xy(self, x, y):
        return "X%dY%d" % (int(round(x * 1e6)), int(round((self.bh - y) * 1e6)))

    def flash(self, kind, params, x, y):
        d = self._aperture(kind, params)
        self.use(d)
        self.body.append(self._xy(x, y) + "D03*")

    def line(self, kind, params, x1, y1, x2, y2):
        d = self._aperture(kind, params)
        self.use(d)
        self.body.append(self._xy(x1, y1) + "D02*")
        self.body.append(self._xy(x2, y2) + "D01*")

    def render(self):
        head = ["%FSLAX46Y46*%", "%MOMM*%", "%LPD*%"] + self.order + ["G01*"]
        return "\n".join(head + self.body + ["M02*"]) + "\n"


def write_gerbers(parts, segments, vias, bw, bh, layers, out_dir, notes=None, ground_net=None, plane_clearance=0.3):
    """从自动布局布线结果导出成套 Gerber / 钻孔文件，并打成 gerber.zip。

    如果有 GND 地平面，底层 B_Cu 输出整板地平面（Gerber LPC 挖空非地走线/过孔）。
    """
    import zipfile
    out_dir = Path(out_dir)
    gdir = out_dir / "gerber"
    gdir.mkdir(parents=True, exist_ok=True)
    holes = _holes(bw, bh)
    files = {}

    def save(name, text):
        p = gdir / name
        p.write_text(text, encoding="utf-8", newline="\n")
        files[name] = p

    # 顶层铜
    g = _Gerber(bh)
    for p in parts:
        cx0, cy0 = p["x"] + p["w"] / 2.0, p["y"] + p["h"] / 2.0
        for pad in p["pads"]:
            g.flash("R", (pad["pw"], pad["ph"]), cx0 + pad["dx"], cy0 + pad["dy"])
    for s in segments:
        if s.get("layer") == "F.Cu":
            g.line("C", (s.get("width", 0.25),), s["x1"], s["y1"], s["x2"], s["y2"])
    for v in vias:
        g.flash("C", (0.7,), v["x"], v["y"])
    save("design-F_Cu.gbr", g.render())

    # 底层铜
    g = _Gerber(bh)
    if ground_net:
        # 整板地平面（内缩 0.5mm 板边），再用 LPC 清除非地走线、非地过孔和安装孔
        p = 0.5
        g.body += ["%LPD*%", "G36*", g._xy(p, p) + "D02*", g._xy(bw - p, p) + "D01*",
                   g._xy(bw - p, bh - p) + "D01*", g._xy(p, bh - p) + "D01*", g._xy(p, p) + "D01*", "G37*"]
        g.body.append("%LPC*%")
        for s in segments:
            if s.get("layer") == "B.Cu":
                g.line("C", (s.get("width", 0.25) + 2 * plane_clearance,), s["x1"], s["y1"], s["x2"], s["y2"])
        for v in vias:
            if v.get("net") != ground_net:
                g.flash("C", (0.7 + 2 * plane_clearance,), v["x"], v["y"])
        if bw >= 24 and bh >= 24:
            for hx, hy in _holes(bw, bh):
                g.flash("C", (3.2 + 2 * 0.5,), hx, hy)
        g.body.append("%LPD*%")
    else:
        for s in segments:
            if s.get("layer") == "B.Cu":
                g.line("C", (s.get("width", 0.25),), s["x1"], s["y1"], s["x2"], s["y2"])
        for v in vias:
            g.flash("C", (0.7,), v["x"], v["y"])
    save("design-B_Cu.gbr", g.render())

    # 内层：4/6 层板这里只输出占位空层并提示在 EDA 中铺参考平面
    if layers >= 4:
        for lname in (["In1_Cu", "In2_Cu"] + (["In3_Cu", "In4_Cu"] if layers >= 6 else [])):
            save("design-%s.gbr" % lname, _Gerber(bh).render())

    # 阻焊与钢网
    g = _Gerber(bh); gp = _Gerber(bh)
    for p in parts:
        cx0, cy0 = p["x"] + p["w"] / 2.0, p["y"] + p["h"] / 2.0
        for pad in p["pads"]:
            g.flash("R", (pad["pw"] + 0.10, pad["ph"] + 0.10), cx0 + pad["dx"], cy0 + pad["dy"])
            gp.flash("R", (pad["pw"], pad["ph"]), cx0 + pad["dx"], cy0 + pad["dy"])
    save("design-F_Mask.gbr", g.render())
    save("design-F_Paste.gbr", gp.render())

    # 顶层丝印：器件外框 + 安装孔
    g = _Gerber(bh)
    for p in parts:
        x0, y0, x1, y1 = p["x"], p["y"], p["x"] + p["w"], p["y"] + p["h"]
        g.line("C", (0.12,), x0, y0, x1, y0); g.line("C", (0.12,), x1, y0, x1, y1)
        g.line("C", (0.12,), x1, y1, x0, y1); g.line("C", (0.12,), x0, y1, x0, y0)
    save("design-F_Silkscreen.gbr", g.render())

    # 板框
    g = _Gerber(bh)
    g.line("C", (0.12,), 0, 0, bw, 0); g.line("C", (0.12,), bw, 0, bw, bh)
    g.line("C", (0.12,), bw, bh, 0, bh); g.line("C", (0.12,), 0, bh, 0, 0)
    save("design-Edge_Cuts.gbr", g.render())

    # 钻孔（Excellon）：过孔 0.35 + 安装孔 3.2
    dl = ["M48", "METRIC,TZ", "T1C0.350", "T2C3.200", "%", "G90", "G05", "T1"]
    for v in vias:
        dl.append("X%.3fY%.3f" % (v["x"], bh - v["y"]))
    if holes:
        dl.append("T2")
        for hx, hy in holes:
            dl.append("X%.3fY%.3f" % (hx, bh - hy))
    dl.append("M30")
    save("design-PTH.drl", "\n".join(dl) + "\n")

    if notes:
        save("GERBER_说明.txt", notes)
    zpath = out_dir / "gerber.zip"
    with zipfile.ZipFile(zpath, "w", zipfile.ZIP_DEFLATED) as z:
        for name, p in files.items():
            z.write(p, name)
    return zpath


def detect_edas():
    """查找本机常见 EDA（不依赖注册表，扫描 PATH 与常见安装目录）。"""
    import glob
    found = []
    seen = set()

    def add(eid, name, path):
        if path and os.path.exists(path) and (eid, path) not in seen:
            seen.add((eid, path))
            found.append({"id": eid, "name": name, "path": path})

    for exe in ("kicad-cli", "kicad", "kicad-cli.exe", "kicad.exe"):
        add("kicad", "KiCad", shutil.which(exe))
    for pat, eid, name in [
        (r"C:\Program Files\KiCad\*\bin\kicad.exe", "kicad", "KiCad"),
        (r"D:\Program Files\KiCad\*\bin\kicad.exe", "kicad", "KiCad"),
        (r"E:\*\KiCad\*\bin\kicad.exe", "kicad", "KiCad"),
        (r"C:\Program Files\LCEDA-Pro\**\lceda-pro.exe", "lceda-pro", "嘉立创 EDA 专业版"),
        (r"C:\Program Files\LCEDA\**\*.exe", "lceda-std", "嘉立创 EDA 标准版"),
        (r"C:\Users\*\AppData\Local\Programs\**\*lceda*.exe", "lceda-pro", "嘉立创 EDA"),
        (r"C:\Users\*\AppData\Local\Programs\**\*easyeda*.exe", "easyeda", "EasyEDA"),
        (r"C:\Program Files\Altium\AD*\X2.EXE", "altium", "Altium Designer"),
        (r"C:\Program Files\Autodesk\EAGLE*\eagle.exe", "eagle", "Autodesk EAGLE"),
        (r"C:\Program Files\Fritzing\Fritzing.exe", "fritzing", "Fritzing"),
    ]:
        for p in glob.glob(pat)[:3]:
            add(eid, name, p)
    for exe, eid, name in (("kicad", "kicad", "KiCad"), ("lceda-pro", "lceda-pro", "嘉立创 EDA 专业版"), ("easyeda", "easyeda", "EasyEDA"), ("altium", "altium", "Altium Designer"), ("eagle", "eagle", "EAGLE"), ("fritzing", "fritzing", "Fritzing")):
        add(eid, name, shutil.which(exe))
    return found


def _slug(s):
    t = re.sub(r"[^A-Za-z0-9\u4e00-\u9fff_-]+", "_", str(s or "board")).strip("_")
    return (t or "board")[:48]


def _default_out_dir(spec):
    slug = _slug(spec.get("template_id") or spec.get("name") or "board")
    if os.name == "nt":
        drive = Path("E:\\")
        if drive.exists():
            return drive / "pcb-projects" / slug
        return Path.cwd() / "pcb_auto_out"
    return Path.cwd() / "pcb_auto_out"


def build_package(spec, out_dir, run_drc=True):
    """生成整套设计交付文件；返回统计信息。可被页面样板库生成脚本复用。"""
    out_dir = Path(out_dir)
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
    try:
        placed, _holes_list = place_parts(parts, bw, bh, edge, min_space, 1.6)
    except Exception as e:
        (out_dir / "report.md").write_text("# 自动设计报告\n\n摆放失败：" + str(e) + "\n", encoding="utf-8")
        raise
    segments, vias, unrouted = route(spec, placed, bw, bh, layers, min_trace, min_space, edge, min_space)
    for s in segments:
        if "width" not in s:
            s["width"] = width
    gnd_net = ground_plane_net(spec)
    write_kicad_pcb(spec, placed, segments, vias, out_dir / "design.kicad_pcb", bw, bh, layers, thickness, ground_net=gnd_net)
    write_bom(placed, out_dir / "bom.csv")
    write_cpl(placed, bw, bh, out_dir / "cpl.csv")
    write_netlist(spec, out_dir / "design.net")
    (out_dir / "spec_used.json").write_text(json.dumps(spec, ensure_ascii=False, indent=1), encoding="utf-8")
    gnotes = None
    if layers > 2:
        gnotes = "内层 Gerber 为占位空层：4/6 层板请在本地 EDA 中铺设参考地平面并重新导出 Gerber；自动布线仅使用 F.Cu / B.Cu。"
    if gnd_net:
        gnotes = (gnotes + "\n" if gnotes else "") + "底层 B_Cu 为%s 整板地平面：非地走线、非地过孔、安装孔已用 Gerber 清极性留出安全间距；少数不认 LPC 的看板软件可回 KiCad 重新铺铜导出。" % gnd_net
    gnotes = (gnotes + "\n" if gnotes else "") + "由 PCB 设计小助手按硬约束自动生成；投板前请在 KiCad / 嘉立创 EDA 里复核丝印位号、DRC 和封装。"
    gerber_zip = write_gerbers(placed, segments, vias, bw, bh, layers, out_dir, notes=gnotes.strip(),
                               ground_net=gnd_net, plane_clearance=max(0.25, min_space))
    total_nets = sum(1 for n in spec.get("nets", []) if len(n.get("pins", [])) >= 2)
    routed_ok = max(0, total_nets - len(set(u["net"] for u in unrouted)))
    report = []
    report.append("# 本地 EDA 自动设计报告\n")
    report.append("- 板框：%s × %s mm，%d 层，板厚 %s mm" % (bw, bh, layers, thickness))
    report.append("- 硬约束：最小线宽 %.2f mm，最小间距 %.2f mm，板边间距 %.2f mm，避开安装孔" % (min_trace, min_space, edge))
    report.append("- 器件：%d 个，全部摆放在板框内且互不重叠" % len(placed))
    report.append("- 走线：%d 段，过孔 %d 个；网络布通 %d / %d" % (len(segments), len(vias), routed_ok, total_nets))
    if gnd_net:
        report.append("- 地平面：%s 使用底层 B_Cu 整板铺地，GND 焊盘各打 1 个过孔到底层；非地走线/过孔在 Gerber 中自动留出安全间距" % gnd_net)
    report.append("- 输出：design.kicad_pcb、design.net、bom.csv、cpl.csv、gerber.zip、spec_used.json")
    if unrouted:
        report.append("\n## 需要手工补线的网络\n")
        groups = {}
        for u in unrouted:
            groups.setdefault(u["net"], []).append(u["pin"])
        for k, v in groups.items():
            report.append("- `%s`：还有 %d 个引脚未连通（%s）——%s" % (k, len(v), "、".join(v[:6]) + ("…" if len(v) > 6 else ""), unrouted[0]["reason"]))
        report.append("\n可以在 KiCad 或嘉立创 EDA（导入 KiCad 工程）里打开 design.kicad_pcb 补线，或增大板框 / 层数后重新生成。")
    drc_ran = False
    kicad_cli = shutil.which("kicad-cli") or shutil.which("kicad-cli.exe")
    if run_drc and kicad_cli:
        try:
            r = subprocess.run([kicad_cli, "pcb", "drc", "--format", "report", "-o", str(out_dir / "drc.rpt"), str(out_dir / "design.kicad_pcb")],
                               capture_output=True, text=True, timeout=180)
            drc_ran = True
            report.append("\n## kicad-cli DRC\n\n已自动运行 kicad-cli DRC，详情见 drc.rpt（返回码 %d）。" % r.returncode)
        except Exception as e:
            report.append("\n## kicad-cli DRC\n\n调用失败：%s（可手动在 KiCad 里打开 design.kicad_pcb 运行 DRC）" % e)
    else:
        report.append("\n## 下一步\n\n请用 KiCad 打开 design.kicad_pcb 检查并运行 DRC；嘉立创 EDA 可用「导入 KiCad 工程」打开继续编辑。Gerber 为自动生成初稿，投板前务必在 EDA 中复核。")
    (out_dir / "report.md").write_text("\n".join(report) + "\n", encoding="utf-8")
    stats = {
        "out_dir": str(out_dir), "board_w": bw, "board_h": bh, "layers": layers,
        "parts": len(placed), "segments": len(segments), "vias": len(vias),
        "total_nets": total_nets, "routed_nets": routed_ok, "unrouted": sorted(set(u["net"] for u in unrouted)),
        "gerber": str(gerber_zip), "drc_ran": drc_ran,
    }
    return stats


def _readme_text(spec, stats, edas, out_dir):
    b = spec.get("board", {})
    L = [
        "# " + (spec.get("name") or "PCB 设计") + " · 本地交付包",
        "",
        "这是由「PCB 设计小助手」按你的模板、约束和规则生成的自动设计初稿，可直接在本地 EDA 里接着改。",
        "",
        "## 文件说明",
        "- `design.kicad_pcb`：可在 KiCad 打开，也可在嘉立创 EDA 专业版里「导入 KiCad 工程」",
        "- `design.net`：KiCad 通用网表",
        "- `bom.csv`：元件清单；`cpl.csv`：贴片坐标",
        "- `gerber/` 与 `gerber.zip`：自动生成的 Gerber / 钻孔文件（初稿，投板前请复核）",
        "- `report.md`、`spec_used.json`：自动设计结果与本次使用的参数",
        "- `check_report.md` / `check_report.json`：打板前检查结果",
        "",
        "## 本次参数",
        "- 板框：%s × %s mm，%d 层" % (stats["board_w"], stats["board_h"], stats["layers"]),
        "- 元件 %d 个，走线 %d 段，过孔 %d 个" % (stats["parts"], stats["segments"], stats["vias"]),
        "- 布通网络：%d / %d" % (stats["routed_nets"], stats["total_nets"]),
    ]
    if stats.get("unrouted"):
        L.append("- 待手工补线：%s" % "、".join(stats["unrouted"][:10]))
    if b.get("warning"):
        L.append("- 注意：" + str(b["warning"]))
    L += ["", "## 本机检测到的 EDA", ""]
    if edas:
        for e in edas:
            L.append("- %s：`%s`" % (e["name"], e["path"]))
    else:
        L.append("- 没在常见安装目录找到 KiCad / 嘉立创 EDA 等；可以手动打开上面的工程文件，或安装后重跑本脚本。")
    L += ["", "## 打开方式", ""]
    L.append("1. KiCad：文件 → 打开项目 / 打开 `design.kicad_pcb`，先跑一遍 DRC。")
    L.append("2. 嘉立创 EDA 专业版：文件 → 导入 → KiCad 工程，选 `design.kicad_pcb`（或整个文件夹）。")
    L.append("3. 其他 EDA：Altium / Eagle / EasyEDA 等可导入 KiCad 工程或网表后继续编辑。")
    L.append("4. 输出位置：Windows 默认 `E:\\pcb-projects\\<项目名>`（只保留本项目文件和一条历史记录）；其他系统默认 `./pcb_auto_out`。")
    return "\n".join(L) + "\n"


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description="PCB 设计小助手 · 本地 EDA 接入与自动设计包")
    ap.add_argument("--out", default="", help="输出目录；Windows 默认 E:\\pcb-projects\\<项目名>，其他系统默认 ./pcb_auto_out")
    ap.add_argument("--open", action="store_true", help="生成后尝试用检测到的 KiCad 打开板文件")
    ap.add_argument("--list-eda", action="store_true", help="只列出本机检测到的 EDA 后退出")
    args = ap.parse_args(argv)
    spec = SPEC or {}
    edas = detect_edas()
    if args.list_eda:
        print("本机检测到的 EDA：")
        for e in edas:
            print(" - %s：%s" % (e["name"], e["path"]))
        if not edas:
            print(" - 未检测到常见 EDA（KiCad / 嘉立创 EDA / EasyEDA / Altium / Eagle / Fritzing）")
        return 0
    if not spec or not spec.get("parts"):
        print("没有内嵌设计数据。请在页面「画板」生成设计后再下载本脚本。")
        return 2
    out_dir = Path(args.out).expanduser() if args.out else _default_out_dir(spec)
    if os.name == "nt" and not args.out and not str(out_dir).lower().startswith("e:\\"):
        print("提示：本机没有 E 盘，已输出到当前目录；建议用 --out E:\\pcb-projects\\<项目名> 指定 E 盘目录。")
    try:
        stats = build_package(spec, out_dir)
    except Exception as e:
        print("自动设计失败：", e)
        return 1
    (out_dir / "README_先看我.md").write_text(_readme_text(spec, stats, edas, out_dir), encoding="utf-8")
    # 本机只留一条历史记录，便于核对；不复制额外数据到别处
    try:
        import hashlib
        files = {}
        for name in ("design.kicad_pcb", "design.net", "bom.csv", "cpl.csv", "gerber.zip", "spec_used.json"):
            p = out_dir / name
            if p.exists():
                files[name] = hashlib.sha256(p.read_bytes()).hexdigest()[:16]
        hist = out_dir.parent / "_history.jsonl"
        with open(hist, "a", encoding="utf-8") as f:
            f.write(json.dumps({"time": _iso_now(), "name": spec.get("name", ""), "template_id": spec.get("template_id", ""),
                                "out_dir": str(out_dir.resolve()), "files": files}, ensure_ascii=False) + "\n")
    except Exception:
        pass
    print("完成：", out_dir.resolve())
    print("文件：design.kicad_pcb / design.net / bom.csv / cpl.csv / gerber.zip / report.md / README_先看我.md")
    print("布通 %s / %s 个网络，未布通 %d 个；详见 report.md" % (stats["routed_nets"], stats["total_nets"], len(stats["unrouted"])))
    print("检测到的本地 EDA：" + ("、".join(e["name"] for e in edas) if edas else "未检测到（可手动打开工程文件）"))
    if args.open:
        k = next((e for e in edas if e["id"] == "kicad"), None)
        if k:
            try:
                subprocess.Popen([k["path"], str(out_dir / "design.kicad_pcb")])
            except Exception as e:
                print("启动 KiCad 失败：", e)
        else:
            try:
                if os.name == "nt":
                    os.startfile(str(out_dir))
                else:
                    print("已生成，请手动打开输出目录：", out_dir)
            except Exception:
                pass
    return 0


if __name__ == "__main__":
    sys.exit(main())