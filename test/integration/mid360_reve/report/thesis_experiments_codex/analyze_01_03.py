from common import *
import shutil
import rosbag
import yaml


def geometry():
    src=REPORT/"geometry_degeneracy"
    dst=folder(1)
    for filename in (src/"data").iterdir():
        shutil.copy2(filename,dst/filename.name)
    shutil.copytree(src/"figures",dst/"figures",dirs_exist_ok=True)
    m=json.loads((dst/"metrics.json").read_text())
    with np.load(dst/"raw_data.npz") as z:
        assert sum(len(z[k]) for k in ("tunnel_joint","tunnel_lidar","indoor_ground","indoor_air"))==4599
    rs=m["rows"]
    reduction=100*(1-rs[1]["axial_information_median"]/rs[0]["axial_information_median"])
    m["outbound_vs_portal_axial_reduction_pct"]=reduction
    metrics(dst,m)
    report(dst,"实验 1 · 激光平移几何退化",table(["场景","样本","ρ 中位数 [Q1, Q3]","ρ < 0.35 (%)","ρ ≤ 0.15 (%)","夹角中位数 (°)"],
        [(f"{r['dataset']} / {r['segment']}",r["n"],
          f"{r['rho_median']:.3f} [{r['rho_q25']:.3f}, {r['rho_q75']:.3f}]",
          f"{r['pct_rho_lt_035']:.2f}",f"{r['pct_rho_le_015']:.2f}",
          f"{r['axis_error_deg_median']:.2f}" if r["axis_error_deg_median"] is not None else "—") for r in rs])
          +f"\n\n隧道去程单位匹配轴向约束相对隧道口下降 **{reduction:.2f}%**。复用 4,599 帧已有诊断。"
          "\n\n复现入口见 [原始报告](../../geometry_degeneracy/TEST_REPORT.md)。")


def reve():
    dst=folder(2)
    archived=REPORT/"20261130_200534_indoor_calib_air/data/raw_data.npz"
    with np.load(archived) as z:
        t_ref,v_ref=z["t_rel"],z["v_I_b"]
        stored_t,stored_v=z["t_rv_rel"],z["v_I_reve"]
    tv,*_=load_odom_bag(str(BAGS["200534"]))
    assert len(tv)==len(t_ref)
    assert np.max(np.abs(tv-tv[0]-t_ref))<1e-5
    radar,gyro=[],[]
    with rosbag.Bag(str(BAGS["200534"])) as bag:
        for topic,msg,receipt in bag.read_messages(topics=["/livox/imu","/reve/velocity"]):
            stamp=msg.header.stamp.to_sec()-tv[0]
            if topic=="/livox/imu":
                v=msg.angular_velocity
                gyro.append([stamp,v.x,v.y,v.z])
            else:
                v=msg.twist.twist.linear
                radar.append([stamp,v.x,v.y,v.z,receipt.to_sec()-tv[0]])
    radar,gyro=np.array(radar),np.array(gyro)
    cfg=yaml.safe_load((ROOT/"src/FAST_LIO_GLOBAL/config/mid360.yaml").read_text())["radar"]
    rotation=np.reshape(cfg["extrinsic_R"],(3,3))
    lever=np.array(cfg["extrinsic_T"])
    bias=gyro[gyro[:,0]-gyro[0,0]<5,1:4].mean(axis=0)
    active=np.linalg.norm(radar[:,1:4],axis=1)>1e-6
    offsets=np.arange(-250,51,4)*.001
    common=active & (radar[:,0]+offsets[0]>=t_ref[0]) & (radar[:,0]+offsets[-1]<=t_ref[-1])

    def aligned(offset, mask):
        t=radar[mask,0]+offset
        gyro_interp=interp_vec(gyro[:,0],gyro[:,1:4]-bias,t)
        obs=radar[mask,1:4]@rotation.T-np.cross(gyro_interp,lever)
        ref=interp_vec(t_ref,v_ref,t)
        return t,obs,ref

    calibrated=float(cfg["time_offset"])
    mask=active & (radar[:,0]+calibrated>=t_ref[0]) & (radar[:,0]+calibrated<=t_ref[-1])
    t,obs,ref=aligned(calibrated,mask)
    assert np.allclose(t,stored_t,atol=1e-6) and np.allclose(obs,stored_v,atol=1e-5)
    err=(obs-ref)*1000
    scan=np.array([rmse(np.linalg.norm((o-r)*1000,axis=1)) for _,o,r in (aligned(x,common) for x in offsets)])
    _,ca,cb=aligned(calibrated,common)
    calibration_rmse=float(rmse(np.linalg.norm(ca-cb,axis=1))*1000)
    static=(radar[:,0]+calibrated>=1)&(radar[:,0]+calibrated<=13)
    # Static values retain any exact zero outputs of REVE.
    st_t,st,_=aligned(calibrated,static)
    # Causality and freshness at the first LiDAR scan after arrival.
    def causal(offset):
        x=radar[common]
        ts=x[:,0]+offset
        i=np.searchsorted(t_ref,x[:,4])
        valid=i<len(t_ref)
        dt=t_ref[i[valid]]-ts[valid]
        return float(100*np.mean((dt>=0)&(dt<=.25)))

    m=dict(calibration_offset_ms=calibrated*1000, grid_optimum_ms=float(offsets[scan.argmin()]*1000),
           grid_rmse_mm_s=float(scan.min()), calibration_common_rmse_mm_s=calibration_rmse,
           rmse_axis_mm_s=rmse(err), rmse_3d_mm_s=float(rmse(np.linalg.norm(err,axis=1))),
           stationary_raw_mean_mm_s=radar[static,1:4].mean(axis=0)*1000,
           stationary_raw_sd_mm_s=radar[static,1:4].std(axis=0,ddof=1)*1000,
           stationary_samples=len(st), stationary_zero_outputs=int((~active[static]).sum()),
           stationary_mean_mm_s=st.mean(axis=0)*1000, stationary_sd_mm_s=st.std(axis=0,ddof=1)*1000,
           causal_before_pct=causal(0),causal_after_pct=causal(calibrated),
           common_frames=int(common.sum()),motion_frames=len(t), dataset_174302="local raw bag/NPZ unavailable; historical report only")
    metrics(dst,m)
    raw(dst,t_reference=t_ref,v_reference=v_ref, archived_t_reve=stored_t,
        archived_v_reve=stored_v, raw_reve=radar, gyro=gyro, t=t,observed=obs,reference=ref,
        error_mm_s=err,stationary_t=st_t,stationary_velocity=st,offsets_s=offsets,scan_rmse_mm_s=scan)
    csv_out(dst/"speed_per_frame.csv",["t_s",*["reve_"+k for k in "xyz"],*["ref_"+k for k in "xyz"],"error_mm_s"],
            np.column_stack((t,obs,ref,np.linalg.norm(err,axis=1))))
    csv_out(dst/"static_per_frame.csv", ["t_s","vx_m_s","vy_m_s","vz_m_s"], np.column_stack((st_t,st)))
    csv_out(dst/"time_offset_scan.csv",["offset_ms","rmse_3d_mm_s"],np.column_stack((offsets*1000,scan)))
    fig,axes=layout(4,height=5.6,sharex=True)
    for i,ax in enumerate(axes[:3]):
        ax.plot(t_ref,v_ref[:,i],label="FAST-LIO2 参考",**REF)
        ax.plot(t,obs[:,i],label="REVE 观测",**BASE)
        ax.set_ylabel(rf"$v_{'xyz'[i]}$ (m/s)")
    axes[0].legend(ncol=2)
    axes[3].plot(t,np.linalg.norm(err,axis=1),**BASE)
    axes[3].set(ylabel="三维差值 (mm/s)",xlabel="时间 (s)")
    finish(fig,dst,"01_reve_vs_ref_velocity")
    fig,ax=layout(1,height=2.8)
    ax.plot(offsets*1000,scan,**BASE)
    ax.scatter(offsets[scan.argmin()]*1000,scan.min(),c="#1B3B6F",label="网格最小值",zorder=3)
    ax.scatter(calibrated*1000,calibration_rmse,marker="x",c="#D94E28",label="-112 ms 配置值",zorder=4)
    ax.set(xlabel="时间偏移 (ms)",ylabel="三维速度 RMSE (mm/s)")
    ax.legend()
    finish(fig,dst,"02_time_offset_scan")
    report(dst,"实验 2 · REVE 测速与时延",table(["指标","数值"],[
        ("逐轴 RMSE (mm/s)",", ".join(f"{v:.2f}" for v in m["rmse_axis_mm_s"])),
        ("三维 RMSE (mm/s)",f"{m['rmse_3d_mm_s']:.2f}"),
        ("静止三轴均值，外参及杆臂校正后 (mm/s)",", ".join(f"{v:.2f}" for v in m["stationary_mean_mm_s"])),
        ("静止三轴标准差，外参及杆臂校正后 (mm/s)",", ".join(f"{v:.2f}" for v in m["stationary_sd_mm_s"])),
        ("静止原始均值 / 标准差 (mm/s)", " / ".join(
            ", ".join(f"{v:.2f}" for v in m[key])
            for key in ("stationary_raw_mean_mm_s", "stationary_raw_sd_mm_s"))),
        ("因果匹配率，原始 → 校正 (%)",f"{m['causal_before_pct']:.2f} → {m['causal_after_pct']:.2f}"),
        ("4 ms 网格最优 / 工程配置 (ms)",f"{m['grid_optimum_ms']:.0f} / -112")])
        +"\n\n以录包中纯 FAST-LIO2 的速度作为室内参考。扫描各偏移采用同一组有效 REVE 样本。"
        " 因果匹配以观测到达后的首个激光时刻为基准，要求校正后的观测年龄处于 0–250 ms。"
        " 运动测速比较将原始 REVE 观测变换到 IMU 坐标并做杆臂修正，剔除零输出。静止段保留全部 120 帧，原始观测均为零。"
        " 174302 当前只有已归档报告与图片，缺少可重算的录包/NPZ。\n\n"
        "复现：`source devel/setup.bash && python3 test/integration/mid360_reve/report/thesis_experiments_codex/analyze_01_03.py 2`。")


def indoor():
    dst=folder(3)
    runs={"200534":(LOG/"air_joint/output.bag",LOG/"air_joint/launch.log"),
          "165214":(LOG/"ground_joint/output.bag",LOG/"ground_joint/launch.log")}
    arrays,all_metrics={},{}
    fig,axes=layout(2,2,height=4.9)
    fig2,axis2=layout(3,2,height=5.8,sharex="col")
    for i,(name,(candidate,log)) in enumerate(runs.items()):
        a=load_odom_bag(str(BAGS[name])); b=load_odom_bag(str(candidate))
        t,ia,ib=np.intersect1d(a[0],b[0],return_indices=True)
        assert len(t)>=750,(name,len(t),len(a[0]),len(b[0]))
        t=t-t[0]
        p,q,v,c=[x[ia] for x in a[1:]]
        p2,q2,v2,c2=[x[ib] for x in b[1:]]
        delta=np.linalg.norm(p2-p,axis=1)*1000
        angles=np.array([rot_to_euler_sxyz_deg(quat_to_rot(x).T@quat_to_rot(y)) for x,y in zip(q,q2)])
        sd=np.sqrt(np.maximum(c,0))*[1000,1000,1000,180/np.pi,180/np.pi,180/np.pi]
        sd2=np.sqrt(np.maximum(c2,0))*[1000,1000,1000,180/np.pi,180/np.pi,180/np.pi]
        g,stats=gate(log)
        moving=np.linalg.norm(v,axis=1)>.1
        sd_avg,sd2_avg=sd[moving].mean(0),sd2[moving].mean(0)
        all_metrics[name]=dict(frames=len(t),position_rmse_mm=rmse(delta),position_median_mm=np.median(delta),
            position_p95_mm=np.percentile(delta,95),euler_rmse_deg=rmse(angles),
            distance_fastlio_m=distance(p),distance_fused_m=distance(p2),distance_bias_pct=100*(distance(p2)/distance(p)-1),
            sigma_baseline=sd_avg,sigma_fused=sd2_avg,sigma_change_pct=100*(sd2_avg/sd_avg-1),gate=stats)
        arrays.update({name+"_"+key:val for key,val in dict(t=t,p_base=p,p_fused=p2,
            q_base=q,q_fused=q2,v_base=v,v_fused=v2,cov_base=c,cov_fused=c2,att_error=angles,delta=delta,nis=g).items()})
        csv_out(dst/f"{name}_per_frame.csv",["time_s",*["base_"+k for k in "xyz"],*["fused_"+k for k in "xyz"],
            "error_mm","roll_deg","pitch_deg","yaw_deg",*[f"{alg}_sigma_{k}" for alg in ("base","fused") for k in ("x","y","z","roll","pitch","yaw")]],
            np.column_stack((t,p,p2,delta,angles,sd,sd2)))
        top,bottom=axes[:,i]
        top.plot(*p[:,:2].T,label="FAST-LIO2",**BASE)
        top.plot(*p2[:,:2].T,label="本文算法",**METHOD)
        top.set(title=f"室内 {name}",xlabel="X (m)",ylabel="Y (m)",aspect="equal")
        top.legend()
        bottom.plot(t,delta,**METHOD)
        bottom.set(xlabel="时间 (s)",ylabel="三维位置差 (mm)")
        for j,l in enumerate(("横滚","俯仰","偏航")):
            axis2[0,i].plot(t,angles[:,j],label=l)
        axis2[0,i].set(title=f"室内 {name}",ylabel="姿态差 (°)")
        axis2[0,i].legend(ncol=3)
        for j,unit in enumerate(("mm","°")):
            part=slice(j*3,j*3+3)
            axis2[1+j,i].plot(t,np.linalg.norm(sd[:,part],axis=1),label="FAST-LIO2",**BASE)
            axis2[1+j,i].plot(t,np.linalg.norm(sd2[:,part],axis=1),label="本文算法",**METHOD)
            axis2[1+j,i].set(ylabel=f"1σ 范数 ({unit})"); axis2[1+j,i].legend()
        axis2[2,i].set_xlabel("时间 (s)")
    raw(dst,**arrays)
    metrics(dst,all_metrics)
    finish(fig,dst,"01_indoor_traj_and_err")
    finish(fig2,dst,"02_indoor_att_and_cov")
    report(dst,"实验 3 · 室内定位一致性",table(["数据集","帧数","位置 RMSE / 中位 / P95 (mm)","欧拉角 RMSE (°)","路程相对偏差 (%)","门控通过率 (%)","中位 NIS","位置与姿态 1σ 变化 (%)"],[
        [k,m['frames']," / ".join(f"{m[x]:.2f}" for x in ("position_rmse_mm","position_median_mm","position_p95_mm")),
         ", ".join(f"{x:.3f}" for x in m["euler_rmse_deg"]),f"{m['distance_bias_pct']:+.3f}",
         f"{m['gate']['pass_pct']:.2f}",f"{m['gate']['median_nis']:.2f}",
         ", ".join(f"{x:+.2f}" for x in m["sigma_change_pct"])] for k,m in all_metrics.items()])
         +"\n\n采用录包内纯 FAST-LIO2 里程计与当前联合 IESKF 的同时间戳输出；1σ 统计仅取基线速度大于 0.1 m/s 的帧。"
         "\n\n复现通过上级 `run_replay.sh`（200534 使用 `frame:=radar_reve`，165214 使用默认雷达帧），然后运行 `analyze_01_03.py 3`。")


if __name__=="__main__":
    tasks={1:geometry,2:reve,3:indoor}
    for i in sys.argv[1:]:
        tasks[int(i)]()
