#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""监视 PnPDate.cpp 的 points3D：单独改一个点时，自动把同组另外三个点按矩形对称更新。

分组与象限符号（装甲板系，z 固定 0）：
  A 组: 0(+,-)  1(+,+)  6(-,+)  7(-,-)
  B 组: 2(+,+)  3(+,-)  4(-,-)  5(-,+)

规则：
  - 同一组里只有一个点变化 -> 用它的 |x|、|y| 作为矩形半宽/半高，重写整组；
  - 同一组里同时改了多个点 -> 跳过该组，避免覆盖你有意粘贴的非对称版本；
  - 只改坐标数值，保留文件原有排版；写回是原子替换，C++ 热重载会收到完整文件。

用法：
  python3 pnp_symmetrize.py
  python3 pnp_symmetrize.py --file /path/to/PnPDate.cpp --interval 0.3
"""

import argparse
import os
import re
import shutil
import sys
import tempfile
import time

# (编号, x 符号, y 符号)
GROUPS = [
    [(0, +1, -1), (1, +1, +1), (6, -1, +1), (7, -1, -1)],
    [(2, +1, +1), (3, +1, -1), (4, -1, -1), (5, -1, +1)],
]

DEFAULT_FILE = os.path.normpath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "lib", "src", "PnPDate.cpp")
)

NUM_RE = re.compile(r"[-+]?\d+(?:\.\d+)?")


def read_text(path):
    with open(path, "r", encoding="utf-8") as f:
        return f.read()


def _mask_line_comments(text):
    """把 // 行注释替换成空格，保持字符下标不变。"""
    buf = list(text)
    i, n = 0, len(text)
    while i < n:
        if buf[i] == "/" and i + 1 < n and buf[i + 1] == "/":
            while i < n and buf[i] != "\n":
                buf[i] = " "
                i += 1
        else:
            i += 1
    return "".join(buf)


def locate_points_block(text):
    """返回 points3D 初始化列表里 8 个 { } 的下标区间；失败返回 None。"""
    clean = _mask_line_comments(text)
    key = clean.find("points3D")
    if key < 0:
        return None
    lb = clean.find("{", key)
    if lb < 0:
        return None

    depth = 0
    rb = -1
    for i in range(lb, len(clean)):
        if clean[i] == "{":
            depth += 1
        elif clean[i] == "}":
            depth -= 1
            if depth == 0:
                rb = i
                break
    if rb < 0:
        return None

    spans = []
    p = lb + 1
    while p < rb:
        a = clean.find("{", p)
        if a < 0 or a >= rb:
            break
        b = clean.find("}", a + 1)
        if b < 0 or b > rb:
            break
        spans.append((a, b))
        p = b + 1
    return spans


def parse_points(text):
    """解析出 8 个 (x, y, z)；不合法返回 None。"""
    spans = locate_points_block(text)
    if not spans or len(spans) != 8:
        return None
    pts = []
    for a, b in spans:
        vals = NUM_RE.findall(text[a + 1:b])
        if len(vals) < 3:
            return None
        pts.append((float(vals[0]), float(vals[1]), float(vals[2])))
    return pts


def _fmt(v):
    if abs(v) < 5e-4:
        v = 0.0
    return "%.2f" % v


def rewrite_points(text, updates):
    """只替换 updates 里指定点的三个数值，保留其余排版；从后往前改，避免下标漂移。"""
    spans = locate_points_block(text)
    if not spans or len(spans) != 8:
        return None
    for idx in sorted(updates, reverse=True):
        a, b = spans[idx]
        body = text[a + 1:b]
        vals = iter((_fmt(updates[idx][0]), _fmt(updates[idx][1]), _fmt(updates[idx][2])))
        new_body = NUM_RE.sub(lambda _m: next(vals), body, count=3)
        text = text[:a + 1] + new_body + text[b:]
    return text


def atomic_write(path, text):
    d = os.path.dirname(os.path.abspath(path))
    fd, tmp = tempfile.mkstemp(prefix=".pnp_sym_", suffix=".tmp", dir=d, text=True)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            f.write(text)
        shutil.copymode(path, tmp)
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def _same(a, b, tol):
    return abs(a[0] - b[0]) <= tol and abs(a[1] - b[1]) <= tol and abs(a[2] - b[2]) <= tol


def main():
    ap = argparse.ArgumentParser(description="PnPDate points3D 矩形对称自动更新")
    ap.add_argument("--file", default=DEFAULT_FILE, help="PnPDate.cpp 路径")
    ap.add_argument("--interval", type=float, default=0.3, help="轮询间隔(s)，默认 0.3")
    ap.add_argument("--tol", type=float, default=1e-3, help="判定点变化的阈值(mm)，默认 0.001")
    args = ap.parse_args()

    path = os.path.abspath(args.file)
    if not os.path.isfile(path):
        sys.exit("找不到文件: %s" % path)

    text = read_text(path)
    last = parse_points(text)
    if last is None:
        sys.exit("解析 points3D 失败（需要 8 个 {x, y, z}）: %s" % path)

    last_mtime = os.stat(path).st_mtime_ns
    print("监视中: %s" % path, flush=True)
    print("A 组 0 1 6 7 / B 组 2 3 4 5，单独改一个点后按矩形对称写回", flush=True)
    for i, p in enumerate(last):
        print("  p%d = (%.2f, %.2f, %.2f)" % (i, p[0], p[1], p[2]), flush=True)

    try:
        while True:
            time.sleep(max(0.05, args.interval))
            try:
                mtime = os.stat(path).st_mtime_ns
            except FileNotFoundError:
                continue
            if mtime == last_mtime:
                continue
            last_mtime = mtime

            text = read_text(path)
            cur = parse_points(text)
            if cur is None:
                print("解析失败，跳过本次（文件可能正在保存）", flush=True)
                continue
            if all(_same(cur[i], last[i], args.tol) for i in range(8)):
                last = cur
                continue

            changed = [i for i in range(8) if not _same(cur[i], last[i], args.tol)]
            updates = {}
            for gi, group in enumerate(GROUPS, 1):
                idxs = [g[0] for g in group]
                hit = [i for i in idxs if i in changed]
                if not hit:
                    continue
                if len(hit) > 1:
                    print("组%d: 同时改了 %s，跳过（避免覆盖非对称编辑）" % (gi, hit), flush=True)
                    continue

                i = hit[0]
                hw, hh = abs(cur[i][0]), abs(cur[i][1])
                for j, sx, sy in group:
                    want = (sx * hw, sy * hh, 0.0)
                    if not _same(cur[j], want, 1e-6):
                        updates[j] = want
                print("组%d: 由 p%d=(%.2f, %.2f) 生成矩形 %.2f x %.2f"
                      % (gi, i, cur[i][0], cur[i][1], 2 * hw, 2 * hh), flush=True)

            if not updates:
                last = cur
                continue

            new_text = rewrite_points(text, updates)
            if new_text is None:
                print("写回失败：定位 points3D 失败", flush=True)
                last = cur
                continue

            atomic_write(path, new_text)
            last = parse_points(new_text) or cur
            last_mtime = os.stat(path).st_mtime_ns
            print("已写回: %s" % ", ".join(
                "p%d=(%.2f, %.2f)" % (i, updates[i][0], updates[i][1]) for i in sorted(updates)
            ), flush=True)
    except KeyboardInterrupt:
        print("\n已停止", flush=True)


if __name__ == "__main__":
    main()
