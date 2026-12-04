#!/usr/bin/env python3
"""Generates the README charts (docs/img/*.svg) from the numbers below.
Numbers: orion-bench on the host named in the README, 1600x1200, p50, detection only."""
import os
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "docs", "img")
INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"
ORION, STOCK = "#f47230", "#8c8c8c"
FONT = "font-family=\"Inter,Segoe UI,Helvetica,Arial,sans-serif\""

def bars(fname, title, subtitle, groups, unit, fmt, xmax, ticks, ref=None):
    W, left, right, top = 860, 190, 110, 96
    bh, gap, ggap = 18, 2, 22
    plot = W - left - right
    H = top + len(groups) * (2 * bh + gap + ggap) + 34
    x = lambda v: left + plot * v / xmax
    s = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" role="img" aria-label="{title}">',
         f'<rect width="{W}" height="{H}" rx="10" fill="#ffffff" stroke="{GRID}"/>',
         f'<text x="24" y="34" {FONT} font-size="17" font-weight="600" fill="{INK}">{title}</text>',
         f'<text x="24" y="55" {FONT} font-size="12.5" fill="{INK2}">{subtitle}</text>',
         f'<rect x="{left}" y="68" width="12" height="12" rx="3" fill="{ORION}"/><text x="{left+18}" y="78" {FONT} font-size="12.5" fill="{INK}">Orion</text>',
         f'<rect x="{left+74}" y="68" width="12" height="12" rx="3" fill="{STOCK}"/><text x="{left+92}" y="78" {FONT} font-size="12.5" fill="{INK}">AprilTag 3 (upstream, same settings)</text>']
    y0, y1 = top - 6, H - 30
    for t in ticks:
        s.append(f'<line x1="{x(t):.1f}" y1="{y0}" x2="{x(t):.1f}" y2="{y1}" stroke="{GRID}"/>')
        s.append(f'<text x="{x(t):.1f}" y="{H-12}" {FONT} font-size="11.5" fill="{INK2}" text-anchor="middle">{t:g}{unit if t else ""}</text>')
    if ref:
        rv, rl = ref
        s.append(f'<line x1="{x(rv):.1f}" y1="{y0}" x2="{x(rv):.1f}" y2="{y1}" stroke="{INK}" stroke-dasharray="4 3"/>')
        s.append(f'<text x="{x(rv)+6:.1f}" y="{y0+10}" {FONT} font-size="11.5" fill="{INK}">{rl}</text>')
    y = top
    for label, sub, a, b in groups:
        s.append(f'<text x="{left-14}" y="{y+bh-3}" {FONT} font-size="13" fill="{INK}" text-anchor="end">{label}</text>')
        s.append(f'<text x="{left-14}" y="{y+2*bh+gap-5}" {FONT} font-size="11.5" fill="{INK2}" text-anchor="end">{sub}</text>')
        for i, (v, c) in enumerate(((a, ORION), (b, STOCK))):
            yy = y + i * (bh + gap); w = max(3, x(v) - left)
            s.append(f'<path d="M{left},{yy} h{w-4:.1f} a4,4 0 0 1 4,4 v{bh-8} a4,4 0 0 1 -4,4 h-{w-4:.1f} z" fill="{c}"/>')
            s.append(f'<text x="{left+w+7:.1f}" y="{yy+bh-5}" {FONT} font-size="12" fill="{INK}" stroke="#ffffff" stroke-width="4" paint-order="stroke" stroke-linejoin="round" font-weight="{600 if i==0 else 400}">{fmt(v)}</text>')
        y += 2 * bh + gap + ggap
    s.append(f'<line x1="{left}" y1="{y0}" x2="{left}" y2="{y1}" stroke="{INK2}"/>')
    s.append('</svg>')
    open(os.path.join(OUT, fname), "w").write("\n".join(s) + "\n")

bars("detect-time.svg", "Detection time per 1600×1200 frame",
     "Milliseconds at p50, detection only, lower is better. Ryzen 9 PRO 8945HS (desktop CPU, not the Orange Pi).",
     [("Typical scene", "1 thread", 2.91, 96.2), ("Typical scene", "2 threads", 1.69, 51.5),
      ("Clutter scene", "1 thread", 10.0, 64.9), ("Clutter scene", "2 threads", 5.40, 37.5)],
     " ms", lambda v: f"{v:.1f} ms", 105, [0, 20, 40, 60, 80, 100], ref=(16.7, "60 fps frame (16.7 ms)"))

bars("corner-error.svg", "Corner error against ground truth",
     "Pixels RMS, lower is better. Synthetic frames with exact ground truth; same detector settings for both.",
     [("Typical scene", "24 frames, 98 tags", 0.060, 0.085), ("Clutter scene", "24 frames, 166 tags", 0.169, 0.206),
      ("Accuracy gate", "2000 frames, 8317 tags", 0.402, 0.666)],
     " px", lambda v: f"{v:.3f} px", 0.75, [0, 0.15, 0.30, 0.45, 0.60, 0.75])
