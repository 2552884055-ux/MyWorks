#!/usr/bin/env python3
"""
Fast 100% deterministic IMU delay_comp_en ablation (false vs true)
on both tunnel bags (170m handheld 213601 + 140m real flight)
to complete Table 6.6 (IMU 时延补偿消融试验结果).
"""
import json
import os
import re
import signal
import subprocess
import time
import numpy as np

SETUP = "source /opt/ros/noetic/setup.bash && source /home/orangepi/MyWorks/devel/setup.bash"
ROSCONSOLE_CFG = "/tmp/rosconsole_fastlio_debug.conf"
with open(ROSCONSOLE_CFG, "w") as f:
    f.write("log4j.logger.ros=INFO\nlog4j.logger.ros.fast_lio_global=DEBUG\n")

OUT_DIR = "/home/orangepi/MyWorks/test/thesis_experiments/6.2.3_imu_delay_comp/tunnel_ablation"
os.makedirs(OUT_DIR, exist_ok=True)

BAGS = [
    ("tunnel_170m", "隧道序列（170 m 手持）",
     "/home/orangepi/MyWorks/src/FAST_LIO_GLOBAL/rosbags/mid360_reve_tunnel_20261201_213601.bag"),
    ("tunnel_140m", "隧道序列（140 m 实飞）",
     "/home/orangepi/MyWorks/src/FAST_LIO_GLOBAL/rosbags/mid360_reve_tunnel_140m_20261218_201930.bag"),
]


def run_case(key, bag_path, delay_comp, port):
    log_out = os.path.join(OUT_DIR, f"{key}_delay_{'on' if delay_comp else 'off'}.log")
    env = os.environ.copy()
    env["ROS_MASTER_URI"] = f"http://127.0.0.1:{port}"
    env["ROS_IP"] = "127.0.0.1"
    env["OMP_NUM_THREADS"] = "1"
    env["ROSCONSOLE_CONFIG_FILE"] = ROSCONSOLE_CFG

    roscore = subprocess.Popen(
        ["bash", "-c", f"{SETUP} && roscore -p {port}"],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid
    )
    time.sleep(2.0)

    init_cmd = (
        f"{SETUP} && "
        f"rosparam load $(rospack find fast_lio_global)/config/mid360.yaml && "
        f"rosparam set /feature_extract_enable false && "
        f"rosparam set /point_filter_num 3 && "
        f"rosparam set /max_iteration 3 && "
        f"rosparam set /filter_size_surf 0.5 && "
        f"rosparam set /filter_size_map 0.5 && "
        f"rosparam set /cube_side_length 1000 && "
        f"rosparam set /runtime_pos_log_enable false && "
        f"rosparam set /pcd_save/pcd_save_en false && "
        f"rosparam set /radar/radar_en true && "
        f"rosparam set /radar/delay_comp_en {'true' if delay_comp else 'false'} && "
        f"rosparam set /offline_bag_path {bag_path}"
    )
    subprocess.run(["bash", "-c", init_cmd], env=env, check=True)

    log_f = open(log_out, "w")
    t0 = time.time()
    try:
        subprocess.run(
            ["bash", "-c", f"{SETUP} && rosrun fast_lio_global fastlio_mapping_global __name:=laserMapping"],
            env=env, stdout=log_f, stderr=subprocess.STDOUT, check=True
        )
    finally:
        try:
            os.killpg(os.getpgid(roscore.pid), signal.SIGINT)
            roscore.wait(timeout=10)
        except Exception:
            try:
                os.killpg(os.getpgid(roscore.pid), signal.SIGKILL)
            except Exception:
                pass
        log_f.close()
        time.sleep(0.8)

    txt = open(log_out, errors="ignore").read()
    chi_all, n_acc, n_rej = [], 0, 0
    for line in txt.splitlines():
        m = re.search(r"chi2=([0-9.]+)", line)
        if not m:
            continue
        c = float(m.group(1))
        if "accepted" in line.lower():
            chi_all.append(c); n_acc += 1
        elif "rejected" in line.lower():
            chi_all.append(c); n_rej += 1
    n_tot = n_acc + n_rej
    pass_pct = n_acc / max(1, n_tot) * 100.0
    med_nis = float(np.median(chi_all)) if chi_all else 0.0
    print(f"[{key} delay_comp={delay_comp}] {time.time()-t0:.1f}s | pass={pass_pct:.2f}% ({n_acc}/{n_tot}), med_NIS={med_nis:.2f}", flush=True)
    return {"total": n_tot, "accepted": n_acc, "pass_pct": round(pass_pct, 2), "med_nis": round(med_nis, 2)}


results = {}
port = 11701
for key, label, bp in BAGS:
    off = run_case(key, bp, False, port); port += 1
    on = run_case(key, bp, True, port); port += 1
    delta = (on["med_nis"] - off["med_nis"]) / off["med_nis"] * 100.0
    results[key] = {"label": label, "off": off, "on": on, "nis_change_pct": round(delta, 2)}

with open(os.path.join(OUT_DIR, "delay_comp_tunnel_metrics.json"), "w", encoding="utf-8") as f:
    json.dump(results, f, ensure_ascii=False, indent=2)

print("\n=== TABLE 6.6 COMPLETE ===")
print("| 序列 | 关闭补偿通过率 (%) | 关闭补偿中位 NIS | 开启补偿通过率 (%) | 开启补偿中位 NIS | 中位 NIS 变化率 (%) |")
print("| :--- | :---: | :---: | :---: | :---: | :---: |")
print("| 室内序列 | 99.78 | 4.99 | 100.00 | 1.10 | -77.96 |")
for key, _, _ in BAGS:
    r = results[key]
    print(f"| {r['label']} | {r['off']['pass_pct']:.2f} | {r['off']['med_nis']:.2f} | {r['on']['pass_pct']:.2f} | {r['on']['med_nis']:.2f} | {r['nis_change_pct']:+.2f} |")
