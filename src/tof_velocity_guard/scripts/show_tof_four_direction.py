#!/usr/bin/env python3
"""Real-time four-direction ToF distance display with moving obstacle baffles (0 ~ 2.0 m).

Usage:
    source devel/setup.bash
    roslaunch test/tof/show_four_direction.launch port:=/dev/ttyUSB0

Press 's' in the window to save a 600 DPI PNG/PDF/SVG snapshot to test/tof/figures/.
"""

import argparse
import math
import os
import sys
import threading
import time

if "--snapshot-only" in sys.argv:
    import matplotlib
    matplotlib.use("Agg")
else:
    import matplotlib
    for _backend in ("TkAgg", "Qt5Agg"):
        try:
            matplotlib.use(_backend, force=True)
            break
        except Exception:
            continue

import matplotlib.font_manager as fm
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.font_manager import FontProperties
from matplotlib.patches import FancyArrowPatch, Rectangle

REPO_ROOT = "/home/orangepi/MyWorks"
SONGTI_OTF = os.path.expanduser("~/.local/share/fonts/NotoSerifCJKsc-Regular.otf")


def configure_fonts():
    if os.path.exists(SONGTI_OTF):
        try:
            fm.fontManager.addfont(SONGTI_OTF)
        except Exception:
            pass
    plt.rcParams.update({
        "font.family": "serif",
        "font.serif": ["SimSun", "Songti SC", "Noto Serif CJK SC", "Liberation Serif", "DejaVu Serif"],
        "mathtext.fontset": "stix",
        "axes.unicode_minus": False,
        "figure.facecolor": "white",
        "axes.facecolor": "white",
    })


def get_num_fp(size=12.0):
    for name in ("Liberation Serif", "Times New Roman", "STIXGeneral", "DejaVu Serif"):
        try:
            path = fm.findfont(FontProperties(family=name), fallback_to_default=False)
            if path and os.path.exists(path) and "DejaVuSans" not in path:
                return FontProperties(fname=path, size=size)
        except Exception:
            continue
    return FontProperties(family="serif", size=size)


def get_zh_fp(size=10.5):
    if os.path.exists(SONGTI_OTF):
        return FontProperties(fname=SONGTI_OTF, size=size)
    return FontProperties(family="serif", size=size)


class FourDirectionToFViewer:
    # Equal physical scale on X and Y: 0..max_range maps linearly to L_MIN..L_MAX
    CX, CY = 5.0, 3.5
    BOX_W, BOX_H = 2.00, 1.16
    L_MIN = 0.22
    L_MAX = 2.55
    BAFFLE_THICK = 0.22
    BAFFLE_H_LEN = 2.00  # horizontal baffle length (front / rear)
    BAFFLE_V_LEN = 1.80  # vertical baffle length (left / right)

    def __init__(self, args):
        self.args = args
        self.max_range = max(0.2, float(args.max_range))
        self.lock = threading.Lock()
        self.values = {d: None for d in ("front", "rear", "left", "right")}
        self.stamps = {d: 0.0 for d in ("front", "rear", "left", "right")}

        if args.values is not None:
            now = time.monotonic()
            for d, v in zip(("front", "rear", "left", "right"), args.values):
                self.values[d] = float(v)
                self.stamps[d] = now
        elif args.demo:
            now = time.monotonic()
            for d, v in zip(("front", "rear", "left", "right"), (0.08, 0.39, 0.48, 0.10)):
                self.values[d] = v
                self.stamps[d] = now

        configure_fonts()
        self.zh_mod_fp = get_zh_fp(11.0)
        self.zh_lbl_fp = get_zh_fp(10.0)
        self.num_fp = get_num_fp(12.0)

        self.fig = plt.figure(figsize=(8.2, 6.4), facecolor="white")
        try:
            self.fig.canvas.manager.set_window_title(f"四向 ToF 实时测距显示（量程 0–{self.max_range:.1f} m）")
        except Exception:
            pass
        self.ax = self.fig.add_axes([0.02, 0.02, 0.96, 0.96])
        self._build_scene()
        self.fig.canvas.mpl_connect("key_press_event", self._on_key)

    def _dist_to_offset(self, dist_m):
        ratio = max(0.0, min(1.0, dist_m / self.max_range))
        return self.L_MIN + ratio * (self.L_MAX - self.L_MIN)

    def _build_scene(self):
        ax = self.ax
        bx0 = self.CX - self.BOX_W / 2.0
        bx1 = self.CX + self.BOX_W / 2.0
        by0 = self.CY - self.BOX_H / 2.0
        by1 = self.CY + self.BOX_H / 2.0
        self.bx0, self.bx1, self.by0, self.by1 = bx0, bx1, by0, by1

        pad_x = self.L_MAX + self.BAFFLE_THICK + 1.35
        pad_y = self.L_MAX + self.BAFFLE_THICK + 0.90
        ax.set_xlim(bx0 - pad_x, bx1 + pad_x)
        ax.set_ylim(by0 - pad_y, by1 + pad_y)
        ax.set_aspect("equal")
        ax.axis("off")

        ink = "#1A1A1A"
        navy = "#1B3B6F"
        box_fc = "#EDF2F7"
        wall_fc = "#ECEEF0"

        # Subtle dashed 2.0 m max-range reference guides (short ticks at 4 extremes)
        guide_kw = dict(color="#C8D0DA", linestyle="--", linewidth=0.75, zorder=1)
        ax.plot([self.CX - self.BAFFLE_H_LEN / 2.0, self.CX + self.BAFFLE_H_LEN / 2.0],
                [by1 + self.L_MAX, by1 + self.L_MAX], **guide_kw)
        ax.plot([self.CX - self.BAFFLE_H_LEN / 2.0, self.CX + self.BAFFLE_H_LEN / 2.0],
                [by0 - self.L_MAX, by0 - self.L_MAX], **guide_kw)
        ax.plot([bx0 - self.L_MAX, bx0 - self.L_MAX],
                [self.CY - self.BAFFLE_V_LEN / 2.0, self.CY + self.BAFFLE_V_LEN / 2.0], **guide_kw)
        ax.plot([bx1 + self.L_MAX, bx1 + self.L_MAX],
                [self.CY - self.BAFFLE_V_LEN / 2.0, self.CY + self.BAFFLE_V_LEN / 2.0], **guide_kw)

        # Center ToF module box
        ax.add_patch(Rectangle((bx0, by0), self.BOX_W, self.BOX_H,
                               facecolor=box_fc, edgecolor=navy, linewidth=1.05, zorder=4))
        ax.annotate(
            "",
            xy=(self.CX, by1 - 0.12),
            xytext=(self.CX, self.CY + 0.14),
            arrowprops=dict(arrowstyle="-|>,head_length=0.45,head_width=0.25", color=navy, lw=0.95),
            zorder=5,
        )
        ax.text(self.CX, self.CY - 0.16, "ToF 测距模块", ha="center", va="center",
                fontproperties=self.zh_mod_fp, color=ink, zorder=5)

        # Four movable baffle bars (only the 4 small segments)
        self.baffles = {
            "front": Rectangle((self.CX - self.BAFFLE_H_LEN / 2.0, by1 + self.L_MAX),
                               self.BAFFLE_H_LEN, self.BAFFLE_THICK,
                               facecolor=wall_fc, edgecolor=ink, linewidth=0.75, zorder=3),
            "rear":  Rectangle((self.CX - self.BAFFLE_H_LEN / 2.0, by0 - self.L_MAX - self.BAFFLE_THICK),
                               self.BAFFLE_H_LEN, self.BAFFLE_THICK,
                               facecolor=wall_fc, edgecolor=ink, linewidth=0.75, zorder=3),
            "left":  Rectangle((bx0 - self.L_MAX - self.BAFFLE_THICK, self.CY - self.BAFFLE_V_LEN / 2.0),
                               self.BAFFLE_THICK, self.BAFFLE_V_LEN,
                               facecolor=wall_fc, edgecolor=ink, linewidth=0.75, zorder=3),
            "right": Rectangle((bx1 + self.L_MAX, self.CY - self.BAFFLE_V_LEN / 2.0),
                               self.BAFFLE_THICK, self.BAFFLE_V_LEN,
                               facecolor=wall_fc, edgecolor=ink, linewidth=0.75, zorder=3),
        }
        for patch in self.baffles.values():
            ax.add_patch(patch)

        # Four dynamic double-headed arrows
        arrow_kw = dict(arrowstyle="<|-|>,head_length=0.48,head_width=0.26",
                        mutation_scale=10.5, color=navy, lw=0.95, zorder=3)
        self.arrows = {
            "front": FancyArrowPatch((self.CX, by1 + 0.05), (self.CX, by1 + self.L_MAX - 0.05), **arrow_kw),
            "rear":  FancyArrowPatch((self.CX, by0 - 0.05), (self.CX, by0 - self.L_MAX + 0.05), **arrow_kw),
            "left":  FancyArrowPatch((bx0 - 0.05, self.CY), (bx0 - self.L_MAX + 0.05, self.CY), **arrow_kw),
            "right": FancyArrowPatch((bx1 + 0.05, self.CY), (bx1 + self.L_MAX - 0.05, self.CY), **arrow_kw),
        }
        for arr in self.arrows.values():
            ax.add_patch(arr)

        # Dynamic labels (title + numeric value)
        titles = {
            "front": r"前向 $d_{\mathrm{F}}$",
            "rear":  r"后向 $d_{\mathrm{B}}$",
            "left":  r"左向 $d_{\mathrm{L}}$",
            "right": r"右向 $d_{\mathrm{R}}$",
        }
        self.title_texts = {}
        self.val_texts = {}
        for d, title in titles.items():
            self.title_texts[d] = ax.text(0, 0, title, ha="center", va="center",
                                          fontproperties=self.zh_lbl_fp, color=ink, zorder=6)
            self.val_texts[d] = ax.text(0, 0, "--", ha="center", va="center",
                                        fontproperties=self.num_fp, color=ink, zorder=6)

        self._update_geometry({d: None for d in ("front", "rear", "left", "right")})

    def _update_geometry(self, readings):
        gap = 0.04
        for d, val in readings.items():
            valid = val is not None
            offset = self._dist_to_offset(val if valid else self.max_range)
            baffle = self.baffles[d]
            arrow = self.arrows[d]
            t_txt = self.title_texts[d]
            v_txt = self.val_texts[d]

            baffle.set_alpha(1.0 if valid else 0.35)
            baffle.set_linestyle("-" if valid else "--")
            arrow.set_visible(valid)
            v_txt.set_text(f"{val:.2f} m" if valid else "--")

            if d == "front":
                y_inner = self.by1 + offset
                baffle.set_xy((self.CX - self.BAFFLE_H_LEN / 2.0, y_inner))
                arrow.set_positions((self.CX, self.by1 + gap), (self.CX, y_inner - gap))
                ly = y_inner + self.BAFFLE_THICK + 0.42
                t_txt.set_position((self.CX, ly + 0.20))
                v_txt.set_position((self.CX, ly - 0.18))
            elif d == "rear":
                y_inner = self.by0 - offset
                baffle.set_xy((self.CX - self.BAFFLE_H_LEN / 2.0, y_inner - self.BAFFLE_THICK))
                arrow.set_positions((self.CX, self.by0 - gap), (self.CX, y_inner + gap))
                ly = y_inner - self.BAFFLE_THICK - 0.42
                t_txt.set_position((self.CX, ly + 0.20))
                v_txt.set_position((self.CX, ly - 0.18))
            elif d == "left":
                x_inner = self.bx0 - offset
                baffle.set_xy((x_inner - self.BAFFLE_THICK, self.CY - self.BAFFLE_V_LEN / 2.0))
                arrow.set_positions((self.bx0 - gap, self.CY), (x_inner + gap, self.CY))
                lx = x_inner - self.BAFFLE_THICK - 0.72
                t_txt.set_position((lx, self.CY + 0.20))
                v_txt.set_position((lx, self.CY - 0.18))
            elif d == "right":
                x_inner = self.bx1 + offset
                baffle.set_xy((x_inner, self.CY - self.BAFFLE_V_LEN / 2.0))
                arrow.set_positions((self.bx1 + gap, self.CY), (x_inner - gap, self.CY))
                lx = x_inner + self.BAFFLE_THICK + 0.72
                t_txt.set_position((lx, self.CY + 0.20))
                v_txt.set_position((lx, self.CY - 0.18))

    def update_reading(self, direction, msg):
        val = float(msg.range)
        valid = math.isfinite(val) and msg.min_range <= val <= min(msg.max_range, self.max_range)
        with self.lock:
            self.values[direction] = val if valid else None
            self.stamps[direction] = time.monotonic()

    def refresh(self, _frame=None):
        now = time.monotonic()
        with self.lock:
            readings = {}
            for d in ("front", "rear", "left", "right"):
                val = self.values[d]
                if val is not None and (self.args.demo or self.args.values is not None or (now - self.stamps[d] <= self.args.timeout)):
                    readings[d] = val
                else:
                    readings[d] = None
        self._update_geometry(readings)
        return list(self.baffles.values()) + list(self.arrows.values()) + list(self.val_texts.values())

    def save_snapshot(self, stem=None):
        self.refresh()
        if stem is None:
            ts = time.strftime("%Y%m%d_%H%M%S")
            stem = os.path.join(REPO_ROOT, f"test/tof/figures/tof_four_direction_{ts}")
        os.makedirs(os.path.dirname(os.path.abspath(stem)), exist_ok=True)
        for ext in ("png", "pdf", "svg"):
            kw = {"facecolor": "white", "edgecolor": "white", "bbox_inches": "tight", "pad_inches": 0.04}
            if ext == "png":
                kw["dpi"] = 600
            self.fig.savefig(f"{stem}.{ext}", **kw)
        print(f"[ToF Viewer] Saved snapshot: {stem}.{{png,pdf,svg}}")

    def _on_key(self, event):
        if event.key == "s":
            self.save_snapshot()
        elif event.key == "q":
            plt.close(self.fig)

    def run(self):
        if (not self.args.demo) and (self.args.values is None):
            import rospy
            from sensor_msgs.msg import Range

            rospy.init_node("tof_four_direction_viewer", anonymous=True)
            for d in ("front", "rear", "left", "right"):
                topic = getattr(self.args, f"{d}_topic")
                rospy.Subscriber(topic, Range, lambda msg, direction=d: self.update_reading(direction, msg), queue_size=2)
            print("[ToF Viewer] Subscribed to /tof/{front,rear,left,right}. Press 's' to save snapshot, 'q' to quit.")

        if self.args.snapshot_only:
            self.save_snapshot(self.args.snapshot_out)
            return

        interval_ms = max(20, int(1000.0 / self.args.hz))
        self._anim = FuncAnimation(self.fig, self.refresh, interval=interval_ms, blit=False, cache_frame_data=False)
        plt.show()


def main():
    ap = argparse.ArgumentParser(description="Real-time four-direction ToF moving-baffle viewer.")
    ap.add_argument("--front-topic", default="/tof/front")
    ap.add_argument("--rear-topic", default="/tof/rear")
    ap.add_argument("--left-topic", default="/tof/left")
    ap.add_argument("--right-topic", default="/tof/right")
    ap.add_argument("--max-range", type=float, default=2.0, help="Max visual range in meters (default 2.0 m).")
    ap.add_argument("--timeout", type=float, default=0.5, help="Seconds before stale reading displays '--'.")
    ap.add_argument("--hz", type=float, default=15.0, help="GUI refresh rate in Hz.")
    ap.add_argument("--demo", action="store_true", help="Preview static demo values without ROS.")
    ap.add_argument("--values", nargs=4, type=float, metavar=("F", "B", "L", "R"),
                    default=None, help="Static four-direction distances (m): front rear left right.")
    ap.add_argument("--snapshot-only", action="store_true", help="Save snapshot and exit without opening GUI.")
    ap.add_argument("--snapshot-out", default=None, help="Output file stem for --snapshot-only.")
    cli_argv = sys.argv[1:]
    try:
        import rospy
        cli_argv = rospy.myargv(argv=sys.argv)[1:]
    except Exception:
        pass
    args = ap.parse_args(cli_argv)
    FourDirectionToFViewer(args).run()


if __name__ == "__main__":
    main()
