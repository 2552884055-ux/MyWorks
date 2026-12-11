"""Archive the occupancy, directional limiter and offline controller recordings."""
import argparse
import rosbag
import rospy
from nav_msgs.msg import Path as PathMessage
from geometry_msgs.msg import PoseStamped
from sensor_msgs.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from geometry_msgs.msg import Vector3Stamped
from tf.transformations import euler_from_quaternion
from common import *

NAMES = ("front", "rear", "left", "right")
ZH = ("前", "后", "左", "右")
DIR = folder(7)
arrays = {}


def save_rviz_snapshot(mode, cloud, commands):
    stamp = rospy.Time(1)
    header = Header(stamp=stamp,frame_id="planning_map")
    track = PathMessage(header=header)
    for xyz in commands:
        pose = PoseStamped(header=header)
        pose.pose.position.x,pose.pose.position.y,pose.pose.position.z = map(float,xyz)
        pose.pose.orientation.w = 1
        track.poses.append(pose)
    with rosbag.Bag(str(LOG/f"ray_{mode}/rviz_snapshot.bag"),"w") as bag:
        bag.write("/grid_map/occupancy",create_cloud_xyz32(header,cloud),stamp)
        bag.write("/path",track,stamp)


def ray_comparison():
    fig, axes = layout(1, 2, height=3)
    results = {}
    for mode, ax, style in zip(("off", "on"), axes, (BASE, METHOD)):
        with np.load(LOG / f"ray_{mode}/grid.npz") as record:
            arrays.update({f"ray_{mode}_{k}":record[k] for k in record.files})
            t, counts, points = (record[k] for k in ("grid_t","grid_sizes","grid_points"))
            cmd, odom = record["commands"], record["odometry"]
            cuts = np.r_[0, np.cumsum(counts)]
            ix = np.argmin(abs(t-130))
            p = odom[np.argmin(abs(odom[:,0]-t[ix])), 1:3]
            snapshot = points[cuts[ix]:cuts[ix+1]]
            commands = cmd[abs(cmd[:,0]-130)<=4,1:4]
            dot, path = snapshot[:,:2]-p, commands[:,:2]-p
            save_rviz_snapshot(mode, snapshot, commands)
            ax.scatter(*dot.T, s=2, c="#555555", alpha=.38, linewidths=0, rasterized=True, label="占据体素")
            ax.plot(*path.T, color=style["color"], linestyle=style["linestyle"], label="EGO 指令轨迹")
            ax.scatter(0,0,c="#1A1A1A",s=10,marker="x",label="当前位姿")
            ax.set(xlabel="相对 X (m)",ylabel="相对 Y (m)",xlim=(-12,8),ylim=(-8,8),
                   title="开启射线清除" if mode=="on" else "关闭射线清除")
            ax.set_aspect("equal",adjustable="box")
            ax.legend()
            csv_out(DIR/f"ray_{mode}_per_frame.csv",["bag_relative_s","occupied_voxels"],np.c_[t,counts])
            csv_out(DIR/f"ray_{mode}_planning.csv",["bag_relative_s","x_m","y_m","z_m"],cmd)
            results[mode] = dict(frames=len(t),median_voxels=float(np.median(counts)),max_voxels=int(max(counts)),
                                 snapshot_time_s=float(t[ix]),snapshot_voxels=int(counts[ix]),
                                 snapshot_commands=len(path),spline_messages=len(record["splines"]))
    finish(fig,DIR,"01_ray_clearing_comparison")
    return results


def sweep():
    source = LOG / "tof-sweep-braking"
    rows = np.load(source / "sweep.npy")
    config = json.loads((source / "parameters.json").read_text())
    stop = config["stop_distance"]
    cruise = config["max_horizontal_speed"]
    deceleration = min(config["braking_deceleration"],
                       config["max_horizontal_acceleration"] / np.sqrt(2.0))
    delay = config["braking_delay"]
    if rows.shape != (241, 13) or not np.isfinite(rows).all():
        raise ValueError("Invalid or incomplete timestamped sweep")
    distances, limits, ages = rows[:, 1:9:2], rows[:, 2:9:2], rows[:, 9:]
    if (not np.allclose(distances[[0, -1]], [[2.0], [0.1]]) or
            np.any(ages < 0) or np.any(ages > config["range_timeout"])):
        raise ValueError("Unexpected measurement endpoints or frame ages")

    def theory(distance, age):
        clearance = np.maximum(distance - stop, 0.0)
        delay_speed = deceleration * (delay + age)
        numerator = 2.0 * deceleration * clearance
        denominator = np.hypot(delay_speed, np.sqrt(numerator)) + delay_speed
        speed = np.divide(numerator, denominator, out=np.zeros_like(numerator), where=denominator > 0)
        return np.minimum(cruise, speed)

    expected = theory(distances, ages)
    errors = {name: float(error) for name, error in zip(NAMES, np.max(abs(limits - expected), axis=0))}
    arrays["standalone_tof_sweep"] = rows
    arrays["standalone_tof_sweep_theory"] = expected
    csv_out(DIR / "tof_sweep_per_frame.csv", ["stamp_s"] +
            [key for name in NAMES for key in (name + "_range_m", name + "_limit_mps")] +
            [name + "_age_s" for name in NAMES] + [name + "_theory_mps" for name in NAMES],
            np.column_stack((rows, expected)))

    median_age = float(np.median(ages))
    fig, ax = layout(1, height=3.65)
    x = np.linspace(.1, 2.05, 450)
    ax.plot(x, theory(x, median_age), color="#1A1A1A", linewidth=1.25,
            label=f"理论包络（帧龄 {median_age*1000:.1f} ms）")
    ax.axvline(stop, color="#555555", linestyle="--", linewidth=.8)
    ax.axhline(cruise, color="#777777", linestyle="--", linewidth=.8)
    ax.text(stop + .03, 1.58, rf"停止距离 $d_{{\mathrm{{stop}}}}={stop:.2f}$ m", fontsize=8)
    ax.text(1.99, cruise - .06, rf"巡航上限 $v_{{\max}}={cruise:.2f}$ m/s",
            ha="right", va="top", fontsize=8)
    styles = (("#1B3B6F", "o"), ("#D94E28", "s"), ("#28715C", "^"), ("#73509B", "D"))
    for i, (name, label, (color, marker)) in enumerate(zip(NAMES, ZH, styles)):
        ix = slice(i, None, 7)
        ax.scatter(distances[ix, i], limits[ix, i], s=13, marker=marker,
                   edgecolors=color, facecolors="none", linewidths=.8, zorder=4,
                   label=f"{label}向 · 最大偏差 {errors[name]:.6f} m/s")
    ax.set(xlabel="ToF 测距距离 (m)", ylabel="允许水平速度上限 (m/s)",
           xlim=(.10, 2.05), ylim=(0, 1.08 * cruise))
    ax.set_xticks([.10, .35, .60, .85, 1.10, 1.35, 1.60, 1.85, 2.05])
    ax.legend(loc="lower right", framealpha=1, fontsize=8)
    finish(fig, DIR, "02_tof_distance_speed_limit", dpi=300)
    return dict(samples=len(rows), max_abs_error_mps=errors,
                min_range_m=float(distances.min()), max_range_m=float(distances.max()),
                max_measured_limit_mps=float(limits.max()), parameters=config,
                effective_braking_deceleration_mps2=float(deceleration),
                min_sample_age_s=float(ages.min()), max_sample_age_s=float(ages.max()),
                plotted_sample_age_s=median_age)


def first_zero(t, speed, start, end):
    zero = (t>=start) & (t<end) & (speed<=.005)
    for i in np.flatnonzero(zero):
        j = np.searchsorted(t, t[i]+.05)
        if j<len(t) and zero[i:j+1].all():
            return float(t[i])
    return None


def control():
    topics = {"/tof/"+name: [] for name in NAMES}
    cmd, debug, attitude, phases = [], [], [], []
    output = LOG/"control"
    with rosbag.Bag(str(output/"output.bag")) as bag, rosbag.Bag(str(output/"derived_guard_topics.bag"),"w") as derived:
        for topic, msg, received in bag.read_messages(topics=list(topics)+
                ["/position_cmd","/offline_control/debug","/offline_control/attitude_target","/thesis/tof_phase"]):
            if topic=="/thesis/tof_phase":
                phases.append((received.to_sec(),msg.data))
                continue
            t = msg.header.stamp.to_sec() or received.to_sec()
            if topic in topics:
                topics[topic].append((t,msg.range))
            elif topic=="/position_cmd":
                cmd.append((t,msg.velocity.x,msg.velocity.y,msg.velocity.z,msg.trajectory_flag))
            elif topic=="/offline_control/debug":
                vel = (msg.des_v_x,msg.des_v_y,msg.des_v_z)
                acc = (msg.des_a_x,msg.des_a_y,msg.des_a_z)
                debug.append((t,*vel,*acc))
                for name, vector in (("velocity",vel),("acceleration",acc)):
                    copied = Vector3Stamped(header=msg.header)
                    copied.vector.x,copied.vector.y,copied.vector.z = vector
                    derived.write("/tof/limited_"+name,copied,received)
            else:
                q = msg.orientation
                quat = [q.x,q.y,q.z,q.w]
                if np.linalg.norm(quat)>0:
                    roll,pitch,_ = np.degrees(euler_from_quaternion(quat))
                    attitude.append((t,roll,pitch,msg.thrust))
    cmd,debug,attitude = (np.asarray(a)[np.argsort(np.asarray(a)[:,0],kind="stable")] for a in (cmd,debug,attitude))
    phases.sort()
    notice = next(t for t,p in phases if p=="blocked")
    dropout = next(t for t,p in phases if p=="dropout")
    resumed = next(t for t,p in phases if p=="clear" and t>dropout)
    recovered = next(t for t,p in phases if p=="clear" and notice<t<dropout)
    ranges = [np.asarray(v) for v in topics.values()]
    blocked = min(a[(a[:,0]>=notice-.05)&(a[:,1]<.35),0][0] for a in ranges)
    last = max(a[a[:,0]<dropout,0][-1] for a in ranges)
    t = debug[:,0]
    speed = np.linalg.norm(debug[:,1:3],axis=1)
    near = first_zero(t,speed,blocked,recovered)
    expired = first_zero(t,speed,last,resumed)
    origin, end = blocked-1.1,resumed+.5
    fig,axes = layout(4,height=6.5,sharex=True)

    def visible(data):
        return data[(data[:,0]>=origin)&(data[:,0]<=end)]

    for i,(name,data) in enumerate(zip(NAMES,ranges)):
        values = visible(data)
        axes[0].plot(values[:,0]-origin,values[:,1],".",ms=(3.5,2.7,1.9,1.2)[i],
                     color=("#1B3B6F","#D94E28","#1A1A1A","#44774C")[i],label=ZH[i])
        arrays[f"control_range_{name}"] = data
        csv_out(DIR/f"control_{name}_per_frame.csv",["stamp_s","range_m"],data)
    axes[0].set_ylabel("ToF 距离 (m)")
    axes[0].legend(ncol=4,loc="upper right")
    for data,label,style in ((cmd,"EGO",BASE),(debug,"限幅后",METHOD)):
        view = visible(data)
        axes[1].plot(view[:,0]-origin,np.linalg.norm(view[:,1:3],axis=1),
                     color=style["color"],linestyle=style["linestyle"],label=label)
    axes[1].set_ylabel("水平速度 (m/s)")
    axes[1].legend(loc="upper right")
    view = visible(debug)
    axes[2].plot(view[:,0]-origin,np.linalg.norm(view[:,4:6],axis=1),color=METHOD["color"],ls="--")
    axes[2].set_ylabel("水平加速度 (m/s²)")
    view = visible(attitude)
    axes[3].plot(view[:,0]-origin,view[:,1],color=BASE["color"],label="Roll")
    axes[3].plot(view[:,0]-origin,view[:,2],color=METHOD["color"],ls="--",label="Pitch")
    twin = axes[3].twinx()
    twin.plot(view[:,0]-origin,view[:,3],color=REF["color"],label="推力")
    axes[3].legend(loc="lower left",ncol=2)
    twin.legend(loc="lower right")
    twin.set_ylabel("归一化推力")
    axes[3].set(xlabel="局部回放时间 (s)",ylabel="姿态角 (°)",xlim=(0,end-origin))
    for ax in axes:
        ax.axvspan(blocked-origin,recovered-origin,color="#F2BE91",alpha=.28)
        ax.axvspan((expired if expired is not None else dropout)-origin,resumed-origin,color="#A3BAD9",alpha=.28)
    axes[0].text((blocked+recovered)/2-origin,.69,"近障限幅",ha="center",fontsize=7)
    axes[0].text((dropout+resumed)/2-origin,.69,"ToF 超时",ha="center",fontsize=7)
    finish(fig,DIR,"03_control_pipeline_sync")
    for name,data,headers in [
            ("ego",cmd,["stamp_s","vx","vy","vz","trajectory_flag"]),
            ("controller",debug,["stamp_s","vx","vy","vz","ax","ay","az"]),
            ("attitude",attitude,["stamp_s","roll_deg","pitch_deg","thrust"])]:
        arrays[f"control_{name}"] = data
        csv_out(DIR/f"control_{name}_per_frame.csv",headers,data)
    arrays["control_phase_time"] = np.array([t for t,p in phases])
    arrays["control_phase_name"] = np.array([p for t,p in phases])
    with (DIR/"control_phases.csv").open("w") as file:
        writer = csv.writer(file)
        writer.writerow(["stamp_s","phase"])
        writer.writerows(phases)
    return dict(ego_samples=len(cmd),controller_samples=len(debug),attitude_samples=len(attitude),
                near_obstacle_latency_ms=None if near is None else 1000*(near-blocked),
                dropout_to_zero_ms=None if expired is None else 1000*(expired-last),
                block_start_stamp_s=blocked,last_range_stamp_s=last,near_zero_stamp_s=near,
                timeout_zero_stamp_s=expired,pre_block_speed_mps=float(speed[np.searchsorted(t,blocked)-1]),
                pre_dropout_speed_mps=float(speed[np.searchsorted(t,last)-1]),
                zero_threshold_mps=.005,zero_hold_ms=50)


def update_sweep_summary(result):
    destination = DIR / "SUMMARY.md"
    summary = destination.read_text()
    error = " / ".join(f"{result['max_abs_error_mps'][name]:.6f}" for name in NAMES)
    summary = re.sub(r"^\| 四向限幅 \|.*$", f"| 四向限幅 | 前、后、左、右与理论制动包络最大偏差 (m/s) | {error} |",
                     summary, count=1, flags=re.MULTILINE)
    destination.write_text(summary)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sweep", action="store_true", help="Update the sweep artifacts only.")
    args = parser.parse_args()
    sweep_result = sweep()
    if args.sweep:
        results = json.loads((DIR / "metrics.json").read_text())
        results["sweep"] = sweep_result
        with np.load(DIR / "raw_data.npz") as archive:
            previous = {key: archive[key] for key in archive.files if key not in arrays}
        raw(DIR, **previous, **arrays)
    else:
        results = dict(ray=ray_comparison(), sweep=sweep_result, control=control())
        raw(DIR, **arrays)
    metrics(DIR, results)
    update_sweep_summary(sweep_result)
