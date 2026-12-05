from common import *
import re
import rosbag
import yaml

OLD=ROOT/"logs/mid360-reve/20261201_213601"
STUDY=OLD/"joint-study"


def tunnel_basis():
    t,p,*_=load_odom_bag(str(BAGS["213601"]))
    with np.load(OLD/"input_timing.npz") as z:
        radar,imu=z["rad"],z["imu"]
    origin=t[0]
    up=imu[(imu[:,0]>=origin)&(imu[:,0]<origin+10),5:8].mean(0)
    up/=np.linalg.norm(up)
    axis=p[np.argmin(abs(t-origin-29))]-p[np.argmin(abs(t-origin-20))]
    axis-=axis@up*up
    axis/=np.linalg.norm(axis)
    cfg=yaml.safe_load((ROOT/"src/FAST_LIO_GLOBAL/config/mid360.yaml").read_text())["radar"]
    rt=radar[:,0]+cfg["time_offset"]-origin
    gyr=interp_vec(imu[:,0]-origin,imu[:,2:5],rt)
    rv=radar[:,2:5]@np.reshape(cfg["extrinsic_R"],(3,3)).T-np.cross(gyr,cfg["extrinsic_T"])
    speed=np.linalg.norm(radar[:,2:5],axis=1)
    return origin,np.stack([axis,np.cross(up,axis),up]),rt,rv,speed


def tunnel_run(bag,log,context):
    origin,basis,rt,rv,speed=context
    t,p,q,v,c=load_odom_bag(str(bag))
    assert len(t)>=1500 and t[-1]-t[0]>152,(bag,len(t),t[-1]-t[0])
    t-=origin
    axis=basis[0]
    graph=p@basis.T
    graph-=graph[0]
    vax=v@axis
    selected=(speed>0)&(speed<=2.3)&(rt>t[0])&(rt<t[-1])
    tm=rt[selected]; obs=rv[selected]
    u=np.searchsorted(t,tm)
    low=u-1
    blend=((tm-t[low])/(t[u]-t[low]))[:,None]
    sign=np.where(np.sum(q[low]*q[u],axis=1)<0,-1,1)[:,None]
    orient=(1-blend)*q[low]+blend*sign*q[u]
    rd=np.array([axis@quat_to_rot(a)@b for a,b in zip(orient,obs)])
    ev=np.interp(tm,t,vax)
    nis,stat=gate(log) if log else (np.empty((0,5)),None)
    closed=np.linalg.norm(p[(t>=152)&(t<=153.1)].mean(0)-p[(t>=8)&(t<13)].mean(0))
    m=dict(frames=len(t),stationary_closure_m=closed,first_last_closure_m=np.linalg.norm(p[-1]-p[0]),
        relative_drift_pct=100*closed/170.4, gate=stat,
        outbound_bias_m_s=np.mean((ev-rd)[(tm>=40)&(tm<75)]),
        return_bias_m_s=-np.mean((ev-rd)[(tm>=85)&(tm<125)]),
        odom_source=str(bag.relative_to(ROOT)))
    return m,dict(t=t,p=p,q=q,v=v,cov=c,axis_position=graph,axis_v=vax,radar_t=tm,radar_ref_ax=rd,nis=nis)


def timing(run):
    p=LOG/run/"timing.csv"
    if not p.exists():
        return None,None
    a=np.loadtxt(p,skiprows=1,delimiter=",")
    assert len(a)>=1500
    dur=a[:,1]*1000
    return a,dict(frames=len(a),mean_ms=dur.mean(),p95_ms=np.percentile(dur,95),max_ms=dur.max(),
                 under_100ms_pct=100*np.mean(dur<=100))


def gate_csv(d,stem,g,origin):
    if len(g):
        vals=g.copy()
        vals[:,0]-=origin
        csv_out(d/(stem+"_nis.csv"),["t_s","accepted","nis","huber","speed_rejection"],vals)


def exp4():
    dst=folder(4)
    shared=tunnel_basis()
    bpath=LOG/"timing_pure/output.bag" if (LOG/"timing_pure/output.bag").is_file() else BAGS["213601"]
    fdir=LOG/"timing_joint" if (LOG/"timing_joint/output.bag").is_file() else LOG/"joint_loop"
    r0,b=tunnel_run(bpath,None,shared)
    r1,f=tunnel_run(fdir/"output.bag",fdir/"launch.log",shared)
    data={}
    for label,arr,row in (("base",b,r0),("joint",f,r1)):
        data.update({label+"_"+k:v for k,v in arr.items()})
        csv_out(dst/(label+"_per_frame.csv"),["t_s","axis_m","cross_m","height_m","axis_velocity_m_s"],
            np.column_stack((arr["t"],arr["axis_position"],arr["axis_v"])))
        duration,row["timing"]=timing("timing_pure" if label=="base" else "timing_joint")
        if duration is not None:
            data[label+"_timing_original_csv"]=duration
            csv_out(dst/(label+"_timing.csv"),["stamp_s","processing_s","points","incremental_s","search_s",
                    "deletions","deletion_s","tree_start","tree_end","added","preprocess_s"],duration)
        gate_csv(dst,label,arr["nis"],shared[0])
    pointclouds=ROOT/"test/integration/mid360_reve/figures"
    for label,filename in (("pure","tunnel_white_rviz_no_radar"),("joint","tunnel_white_rviz_pre_loop")):
        assert (pointclouds/(filename+".svg")).is_file()
    raw(dst,**data)
    metrics(dst,{"FAST-LIO2":r0,"联合 IESKF":r1,"nominal_roundtrip_m":170.4,
        "timing_scope":"激光帧主循环 t0–t5，独立于传感器采集与发布延迟，包含采集线程之外的地图更新",
        "pointclouds":{"pure":str((pointclouds/"tunnel_white_rviz_no_radar.svg").relative_to(ROOT)),
                       "joint":str((pointclouds/"tunnel_white_rviz_pre_loop.svg").relative_to(ROOT)),
                       "source":"既有等录包点云复用，回放轮次与本次耗时测量不同"}})
    fig,axes=layout(2,height=4.6)
    for vals,m,label,style in ((b,r0,"FAST-LIO2",BASE),(f,r1,"本文算法",METHOD)):
        p=vals["axis_position"]
        title=f"{label} ({m['stationary_closure_m']:.2f} m)"
        axes[0].plot(p[:,0],p[:,1],label=title,**style)
        axes[0].scatter(p[-1,0],p[-1,1],s=12,c=style["color"])
        axes[1].plot(p[:,0],p[:,2],**style)
    axes[0].legend(); axes[0].set(ylabel="横向位移 (m)")
    axes[1].set(xlabel="轴向位移 (m)",ylabel="高度变化 (m)")
    finish(fig,dst,"01_tunnel_traj_comparison")
    fig,axes=layout(2,height=4,sharex=True)
    for vals,label,style in ((b,"FAST-LIO2",BASE),(f,"本文算法",METHOD)):
        axes[0].plot(vals["t"],vals["axis_position"][:,0],label=label,**style)
        axes[1].plot(vals["t"],vals["axis_v"],label=label,**style)
    axes[1].plot(f["radar_t"],f["radar_ref_ax"],label="REVE 参考",lw=.55,color="#1A1A1A",alpha=.6)
    axes[0].set_ylabel("轴向位移 (m)"); axes[1].set(ylabel="轴向速度 (m/s)",xlabel="时间 (s)")
    axes[0].legend(); axes[1].legend(ncol=3)
    finish(fig,dst,"02_tunnel_axial_vel_disp")
    g=f["nis"]
    fig,axes=layout(1,2,height=2.6)
    vals=g[:,2]
    valid=vals>=0
    for mask,label,color in ((g[:,1]>0,"通过","#1B3B6F"),(g[:,1]==0,"拒绝","#D94E28")):
        chosen=mask&valid
        axes[0].scatter(g[chosen,0]-shared[0],vals[chosen],s=3,label=label,c=color)
    axes[0].axhline(16,ls="--",c="k",lw=.8)
    axes[0].set(yscale="symlog",xlabel="时间 (s)",ylabel="NIS"); axes[0].legend()
    bins=np.linspace(0,25,40)
    n,_=np.histogram(vals[valid],bins)
    axes[1].stairs(n/(valid.sum()*np.diff(bins)),bins,color="#1B3B6F",fill=True,alpha=.5) if hasattr(axes[1],"stairs") else axes[1].bar(bins[:-1],n/(valid.sum()*np.diff(bins)),width=np.diff(bins),align="edge",color="#AABDD4")
    x=np.linspace(0,25,251)
    axes[1].plot(x,np.sqrt(x)*np.exp(-x/2)/np.sqrt(2*np.pi),label=r"$\chi^2_3$",**REF)
    axes[1].set(xlabel="NIS",ylabel="概率密度"); axes[1].legend()
    finish(fig,dst,"03_tunnel_chi2_dist")
    rows=[]
    for name,r in (("FAST-LIO2",r0),("联合 IESKF",r1)):
        tt=r["timing"]; gs=r["gate"]
        rows.append([name,f"{r['stationary_closure_m']:.3f}",f"{r['relative_drift_pct']:.3f}",
            f"{r['outbound_bias_m_s']:+.3f}",f"{r['return_bias_m_s']:+.3f}",
            f"{gs['pass_pct']:.2f} / {gs['rejected']} / {gs['median_nis']:.2f}" if gs else "—",
            f"{tt['mean_ms']:.2f} / {tt['p95_ms']:.2f}" if tt else "缺失"])
    report(dst,"实验 4 · 长直隧道抗退化定位",table(["组","闭合差 (m)","相对漂移 (%)","去程偏差 (m/s)","返程偏差 (m/s)","通过率 (%) / 拒绝 / NIS 中位","单帧平均 / P95 (ms)"],rows)
      +"\n\n闭合差取 8–13 s 和 152–153.1 s 静止均值，漂移率用标称 170.4 m。去程、返程分别取 40–75 s、85–125 s，以经外参和杆臂校正的有效 REVE 轴向速度为参考，符号沿行进方向。计时为机载主循环处理耗时，100 ms 为 10 Hz 帧预算。NIS 密度图显示 0–25 区间，仍以全部非负观测归一。 "
      f"联合组拒绝帧中，物理速度门限触发 {r1['gate']['hard_speed_rejected']} 帧。两组最长单帧耗时分别为 {r0['timing']['max_ms']:.2f} 和 {r1['timing']['max_ms']:.2f} ms。"
      "\n\n配准点云的 [纯激光 PCD](pure_registered.pcd)、[联合 IESKF PCD](joint_registered.pcd) 与 [俯视图](figures/04_tunnel_pointcloud_plan.svg) 沿用已有 RViz 显示采样。原始视角见 [纯激光](../../../figures/tunnel_white_rviz_no_radar.svg) 与 [联合 IESKF 前端](../../../figures/tunnel_white_rviz_pre_loop.svg)，绘图回放与耗时回放各自有独立记录。"
      "\n\n复现：上级 `run_replay.sh` 分别用 `radar_en:=false timing:=true` 与 `timing:=true`，目录名 `timing_pure`、`timing_joint`，再运行 `analyze_04_06.py 4`。")


def exp5():
    dst=folder(5)
    ctx=tunnel_basis()
    sources=[
      ("纯 LIO",BAGS["213601"],None),
      ("Pre-ICP",None,None),
      ("协方差 ×0.5",LOG/"covariance_half/output.bag",LOG/"covariance_half/launch.log"),
      ("退化轴投影",LOG/"projection/output.bag",LOG/"projection/launch.log"),
      ("序贯更新",STUDY/"tunnel-post-recheck/odom.bag",STUDY/"tunnel-post-recheck/replay.log"),
      ("联合 IESKF",LOG/"timing_joint/output.bag",LOG/"timing_joint/launch.log")]
    rows,arrs,tunnel=[],{},{}
    def val(x,key):
        return f"{x[key]:.3f}" if x.get(key) is not None else "—"
    for i,(name,bag,log) in enumerate(sources):
        if bag is None:
            m=dict(stationary_closure_m=44.7,evidence="CODEX_HANDOFF.md §3 历史闭合差，窗口未知，原始记录缺失",
                   relative_drift_pct=None)
        else:
            m,d=tunnel_run(bag,log,ctx)
            arrs.update({f"variant{i+1}_"+k:v for k,v in d.items()})
            csv_out(dst/f"variant{i+1}_per_frame.csv",["t_s","axis_m","cross_m","up_m","velocity_m_s"],
                    np.column_stack((d["t"],d["axis_position"],d["axis_v"])))
            gate_csv(dst,f"variant{i+1}",d["nis"],ctx[0])
        tunnel[name]=m
        g=m.get("gate") or {}
        gap=val(m,"stationary_closure_m")+("†" if bag is None else "")
        rows.append([name,gap,*[val(m,k) for k in ("relative_drift_pct","outbound_bias_m_s","return_bias_m_s")],
            val(g,"pass_pct"),g.get("huber","—"),val(g,"median_nis")])
    delay={}
    fig,axs=layout(2,2,height=4.4)
    for col,(ds,prefix) in enumerate((("200534","air"),("165214","ground"))):
        delay[ds]={}
        t0=load_odom_bag(str(BAGS[ds]))[0][0]
        for flag,mode,style,label in (("关闭","no_delay",BASE,"关闭补偿"),("开启","joint",METHOD,"开启补偿")):
            nis,g=gate(LOG/f"{prefix}_{mode}/launch.log")
            assert len(nis)>300,(ds,mode,len(nis))
            delay[ds][flag]=g
            arrs[prefix+"_"+mode+"_nis"]=nis
            gate_csv(dst,prefix+"_"+mode,nis,t0)
            mask=nis[:,2]>=0
            n=nis[mask,2]
            axs[0,col].plot(nis[mask,0]-t0,n,label=label,**style)
            axs[1,col].step(np.sort(n),np.arange(1,len(n)+1)/len(n)*100,where="post",label=label,**style)
        axs[0,col].set(title=f"室内 {ds}",ylabel="NIS",xlabel="时间 (s)",yscale="symlog")
        axs[0,col].legend()
        axs[1,col].set(xlabel="NIS",ylabel="累积比例 (%)",xscale="symlog")
    finish(fig,dst,"02_delay_comp_nis_cdf")
    fig,axs=layout(2,height=4.3)
    positions=np.arange(len(tunnel))
    axs[0].bar(positions,[m["stationary_closure_m"] for m in tunnel.values()],color=["#1B3B6F","#B4BAC5","#7B8AA1","#7B8AA1","#7B8AA1","#D94E28"])
    axs[0].set(xticks=positions,xticklabels=["1","2†","3","4","5","6"],ylabel="闭合差 (m)")
    for key,offset,label,color in (("outbound_bias_m_s",-.17,"去程","#1B3B6F"),("return_bias_m_s",.17,"返程","#D94E28")):
        vals=np.array([m.get(key,np.nan) for m in tunnel.values()]); mask=np.isfinite(vals)
        axs[1].bar(positions[mask]+offset,vals[mask],width=.31,label=label,color=color)
    axs[1].set(xticks=positions,xticklabels=["1","2†","3","4","5","6"],ylabel="速度偏差 (m/s)",xlabel="实验组编号")
    axs[1].legend()
    finish(fig,dst,"01_ablation_loop_error")
    raw(dst,**arrs); metrics(dst,dict(tunnel=tunnel,delay=delay))
    report(dst,"实验 5 · 模块消融",table(["组","闭合差 (m)","漂移 (%)","去程 (m/s)","返程 (m/s)","通过率 (%)","Huber 帧","NIS 中位"],rows)
      +"\n\n† Pre-ICP 只有交接文档历史值，缺少原始记录和窗口定义，仅作历史参考。"
      " 特征值阈值 0.35 启用现有实现的渐进投影，0.15 以下为完全投影。"
      " 序贯更新复用既有同二进制回放。\n\n"+table(["数据集","关闭通过率 / NIS","开启通过率 / NIS"],
        [[k,*[f"{v[x]['pass_pct']:.2f}% / {v[x]['median_nis']:.2f}" for x in ("关闭","开启")]] for k,v in delay.items()])
      +"\n\n复现：参阅总索引的各组命令，然后运行 `analyze_04_06.py 5`。")


def exp6():
    dst=folder(6)
    d=LOG/"joint_loop"
    rows={key:{} for key in ("/Odometry","/body_odometry","/loop_backend/global_pose","/loop_backend/home")}
    transforms,static=[],[]
    with rosbag.Bag(str(d/"output.bag")) as bag:
        for topic,msg,_ in bag.read_messages(topics=[*rows,"/tf","/tf_static"]):
            if topic in rows:
                p=msg.pose.pose if topic in ("/Odometry","/body_odometry") else msg.pose
                x,q=p.position,p.orientation
                v=msg.twist.twist.linear if topic=="/Odometry" else None
                rows[topic][msg.header.stamp.to_nsec()]=[x.x,x.y,x.z,q.x,q.y,q.z,q.w]+([v.x,v.y,v.z] if v else [])
            else:
                for tf in msg.transforms:
                    trans,q=tf.transform.translation,tf.transform.rotation
                    record=[tf.header.stamp.to_sec(),trans.x,trans.y,trans.z,q.x,q.y,q.z,q.w]
                    if (tf.header.frame_id,tf.child_frame_id)==("map","planning_map"): transforms.append(record)
                    if (tf.header.frame_id,tf.child_frame_id)==("planning_map","camera_init"): static.append(record)
    A,B,G,H=(rows[k] for k in ("/Odometry","/body_odometry","/loop_backend/global_pose","/loop_backend/home"))
    shared=np.array(sorted(set(A)&set(B)&set(G)),dtype=np.int64)
    assert len(shared)>=1500 and (shared[-1]-shared[0])*1e-9>150
    a=np.array([A[t] for t in shared])
    b=np.array([B[t] for t in shared]); g=np.array([G[t] for t in shared])
    t=(shared-shared[0])*1e-9
    init=np.array(next(iter(H.values())))[:3]
    events=[json.loads(line) for line in (d/"loop_profile.jsonl").read_text().splitlines()]
    final_keys=events.pop()["final_keyframes"]
    et=np.array([e["stamp_s"]-shared[0]*1e-9 for e in events])
    duration=np.array([e["optimization_ms"] for e in events])
    pos_delta=np.linalg.norm(np.diff(a[:,:3],axis=0),axis=1)
    speed_delta=np.linalg.norm(np.diff(a[:,7:10],axis=0),axis=1)
    map_delta=np.linalg.norm(np.diff(g[:,:3],axis=0),axis=1)
    world_jump=np.linalg.norm(np.diff(g[:,:3]-b[:,:3],axis=0),axis=1)
    q=np.array(transforms); s=np.array(static)
    assert len(q)>1500 and len(s)>0
    tf=np.column_stack([q[:,0],q[:,1:4]+np.array([quat_to_rot(r[4:8])@s[0,1:4] for r in q]),
        np.array([(quat_to_rot(r[4:8])@quat_to_rot(s[0,4:8])).ravel() for r in q])])
    stats=[]
    for moment,dt in zip(et,duration):
        nearest=int(np.argmin(np.abs(t[1:]-moment)))
        start=max(0,nearest-1); stop=min(len(map_delta),nearest+3)
        window=slice(start,stop)
        peak=start+int(np.argmax(map_delta[window]))
        stats.append([moment,dt,t[peak+1],pos_delta[window].max()*1000,speed_delta[window].max()*1000,
                      map_delta[peak]*1000,world_jump[peak]*1000])
    stats=np.asarray(stats)
    m=dict(frames=len(a),local_closure_m=np.linalg.norm(a[-1,:3]-a[0,:3]),
        global_closure_m=np.linalg.norm(g[-1,:3]-init),keyframes=final_keys,loops=len(events),
        optimization_mean_ms=duration.mean(),optimization_max_ms=duration.max(),
        max_local_frame_delta_mm=stats[:,3].max(),max_local_velocity_delta_mm_s=stats[:,4].max(),
        max_map_frame_delta_mm=stats[:,5].max(),max_frame_correction_delta_mm=stats[:,6].max(),
        final_global_lag_s=(max(B)-shared[-1])*1e-9)
    metrics(dst,m)
    raw(dst,stamp_ns=shared,t=t,front_odom=a,body_planning=b,global_pose=g,
        map_camera_init=tf,reference_home=init,events=stats)
    csv_out(dst/"per_frame.csv",["t_s",*["local_"+k for k in "xyz"],*["global_"+k for k in "xyz"],
            *["local_v"+k for k in "xyz"]],np.column_stack((t,a[:,:3],g[:,:3],a[:,7:10])))
    csv_out(dst/"loop_events.csv",["opt_at_s","opt_duration_ms","peak_frame_s","max_local_pos_mm","max_local_velocity_mm_s","map_jump_mm","frame_correction_mm"],stats)
    csv_out(dst/"map_camera_init.csv",["stamp_s","x_m","y_m","z_m",*[f"r{i}{j}" for i in range(3) for j in range(3)]],tf)
    fig,ax=layout(1,height=3.2)
    ax.plot(*b[:,:2].T,label="局部里程计",**BASE); ax.plot(*g[:,:2].T,label="在线全局轨迹",**METHOD)
    ax.set(xlabel="X (m)",ylabel="Y (m)"); ax.legend(loc="upper center")
    i=ax.inset_axes([.65,.50,.32,.46])
    i.plot(*b[:,:2].T,**BASE); i.plot(*g[:,:2].T,**METHOD)
    i.scatter([b[0,0],b[-1,0],g[-1,0]],[b[0,1],b[-1,1],g[-1,1]],
              c=["#1A1A1A","#1B3B6F","#D94E28"],s=9)
    lim=np.vstack((b[0,:2],b[-1,:2],g[-1,:2]))
    margin=np.maximum(np.ptp(lim,axis=0)*.25,.15)
    i.set(xlim=(lim[:,0].min()-margin[0],lim[:,0].max()+margin[0]),
           ylim=(lim[:,1].min()-margin[1],lim[:,1].max()+margin[1]))
    finish(fig,dst,"01_loop_closure_traj")
    ix=int(np.argmax(stats[:,5])); around=stats[ix,2]
    mask=(t>=around-5)&(t<=around+5)
    jj=int(np.argmin(np.abs(t-(around-.11))))
    fig,axs=layout(2,height=4.1,sharex=True)
    # planning_map translation is used to show the same axes before and after correction.
    correction=g[:,:3]-b[:,:3]
    axs[0].plot(t[mask]-around,np.linalg.norm(correction[mask]-correction[jj],axis=1),label="全局修正位移",**METHOD)
    axs[0].plot(t[mask]-around,np.linalg.norm(b[mask,:3]-b[jj,:3],axis=1),label="局部累计位移",**BASE)
    axs[0].set_ylabel("相对位移 (m)"); axs[0].legend()
    axs[1].plot(t[mask]-around,np.linalg.norm(a[mask,7:10],axis=1),label="局部线速度",**BASE)
    axs[1].set(xlabel="相对最大修正帧的时间 (s)",ylabel="速度 (m/s)",xlim=(-5,5))
    for ax in axs:
        for ts in et:
            if abs(ts-around)<5:
                ax.axvline(ts-around,color="#555555",lw=.6,ls="--",alpha=.6)
    finish(fig,dst,"02_rep105_continuity")
    report(dst,"实验 6 · 回环与 REP-105",table(["指标","实测"],[
        ["前端 / 在线全局闭合差 (m)",f"{m['local_closure_m']:.3f} / {m['global_closure_m']:.3f}"],
        ["关键帧 / 回环",f"{m['keyframes']} / {m['loops']}"],
        ["优化平均 / 最大 (ms)",f"{m['optimization_mean_ms']:.2f} / {m['optimization_max_ms']:.2f}"],
        ["回环窗口局部位置增量最大 (mm)",f"{m['max_local_frame_delta_mm']:.2f}"],
        ["回环窗口局部速度增量最大 (mm/s)",f"{m['max_local_velocity_delta_mm_s']:.2f}"],
        ["同窗口全局帧跳变量最大 (mm)",f"{m['max_map_frame_delta_mm']:.2f}"],
        ["同窗口全局相对局部修正增量最大 (mm)",f"{m['max_frame_correction_delta_mm']:.2f}"]])
      +"\n\n前端取 /Odometry 首末帧，在线全局相对 home。对每次优化日志扫描时刻取相邻帧窗口，允许在线修正于下一个里程计发布生效。"
      " 局部速度取 /Odometry，图中局部位移统一到重力对齐系以与全局修正对照。局部增量保留了实测运动，数值没有置零。最大修正之后约 3.8 s 数据结束，±5 s 图的末尾保留该空白。"
      " CSV 中 map→camera_init 由动态与静态 TF 组合。优化计时为 optimize 方法体的实际墙钟时间。"
      "\n\n复现：上级 `run_replay.sh joint_loop 11501 <绝对 bag 路径> backend:=true`，再运行 `analyze_04_06.py 6`。")


if __name__=="__main__":
    tasks={4:exp4,5:exp5,6:exp6}
    for i in sys.argv[1:]:
        tasks[int(i)]()
