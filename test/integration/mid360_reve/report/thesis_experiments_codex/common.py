from pathlib import Path
import csv
import json
import re
import sys

import numpy as np

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[4]
REPORT = OUT.parent
LOG = ROOT / "logs/thesis-experiments"
SRC = ROOT / "src/FAST_LIO_GLOBAL/rosbags"
BAGS = {key:next(SRC.glob("*"+key+".bag")) for key in ("200534","165214","213601")}
sys.path.insert(0,str(OUT.parents[1]/"scripts"))
from thesis_plot_style import apply_thesis_style, format_axes, FIG_FULL_W, THESIS_STYLE
import matplotlib.pyplot as plt
from matplotlib.backends.backend_cairo import FigureCanvasCairo
from extract_experiment_data import (load_odom_bag, quat_to_rot, rot_to_euler_sxyz_deg,
                                     interp_vec, parse_chi2_log)

apply_thesis_style("zh")
BASE = THESIS_STYLE["fastlio2"]
METHOD = THESIS_STYLE["proposed"]
REF = THESIS_STYLE["reference"]


def folder(index):
    return next(OUT.glob(f"exp{index:02d}_*"))


def metrics(directory, payload):
    (directory/"metrics.json").write_text(json.dumps(payload,ensure_ascii=False,
        indent=2,allow_nan=False,default=lambda val:val.tolist())+"\n",encoding="utf-8")


def csv_out(path, columns, values):
    np.savetxt(path, values, delimiter=",", header=",".join(columns), comments="",fmt="%.17g")


def raw(directory, **arrays):
    np.savez_compressed(directory/"raw_data.npz", **arrays)


def finish(fig, directory, stem, *, dpi=600):
    figure = directory/"figures"
    figure.mkdir(exist_ok=True)
    for ax in fig.axes:
        format_axes(ax)
    fig.tight_layout(pad=.9)
    with plt.rc_context({"savefig.bbox":None}):
        fig.savefig(figure/(stem+".png"),dpi=dpi)
        fig.savefig(figure/(stem+".svg"))
    canvas = fig.canvas
    with (figure/(stem+".pdf")).open("wb") as out:
        FigureCanvasCairo(fig).print_pdf(out)
    fig.set_canvas(canvas)
    plt.close(fig)


def layout(r, c=1, height=3, **kwargs):
    return plt.subplots(r,c,figsize=(FIG_FULL_W,height),**kwargs)


def rmse(values, axis=0):
    return np.sqrt(np.mean(np.asarray(values)**2,axis=axis))


def distance(pos):
    return float(np.linalg.norm(np.diff(pos,axis=0),axis=1).sum())


def gate(path):
    stamp,accept,val,huber,speed=parse_chi2_log(str(path))
    physical_gate = re.compile(
        r"\[DEBUG\] \[(?:[0-9.]+,\s*)?([0-9.]+)\]: REVE velocity rejected: chi2=.*\bspeed="
    )
    with path.open(errors="ignore") as log:
        hard_stamps = {float(m[1]) for line in log if (m := physical_gate.search(line))}
    speed |= ~accept & np.isin(stamp, list(hard_stamps))
    arr=np.column_stack((stamp,accept,val,huber,speed))
    valid=np.isfinite(val) & (val>=0)
    return arr, dict(samples=len(val), passed=int(accept.sum()),
                     pass_pct=float(100*accept.mean()) if len(accept) else None,
                     rejected=int((~accept).sum()), hard_speed_rejected=int(speed.sum()),
                     huber=int(huber.sum()),
                     median_nis=float(np.median(val[valid])) if valid.any() else None)


def table(headers, rows):
    return "\n".join(["| "+" | ".join(headers)+" |","| "+" | ".join(["---"]*len(headers))+" |"]+
                     ["| "+" | ".join(map(str,r))+" |" for r in rows])


def report(dir, title, text):
    (dir/"SUMMARY.md").write_text("# "+title+"\n\n"+text.strip()+"\n",encoding="utf-8")
