"""Export the archived RViz sampled registered clouds in a common XY view."""
from common import *

exports = ROOT/"logs/tunnel-rviz-export"
sources = (
    exports/"lidar-rviz-registered/points.xyz",
    exports/"closure-2m/rate1/pre-loop-render/points.xyz",
)
dst = folder(4)
fig,axes = layout(2,height=3.8,sharex=True,sharey=True)
clouds = [np.fromfile(source,dtype="<f4").reshape(-1,3) for source in sources]
height_min,height_max = np.percentile(np.concatenate(clouds)[:,2], [2,98])
for i,(ax,points) in enumerate(zip(axes,clouds)):
    ax.scatter(points[:,0],points[:,1],c=points[:,2],s=.3,cmap="viridis",vmin=height_min,
               vmax=height_max,linewidths=0,rasterized=True)
    ax.set(ylabel="Y (m)",title=("FAST-LIO2","联合 IESKF 前端")[i])
    ax.set_aspect("equal",adjustable="box")
    pcd = dst/("pure_registered.pcd","joint_registered.pcd")[i]
    with pcd.open("wb") as f:
        f.write((f"VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
                 f"WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
                 f"POINTS {len(points)}\nDATA binary\n").encode("ascii"))
        points.tofile(f)
axes[-1].set_xlabel("X (m)")
finish(fig,dst,"04_tunnel_pointcloud_plan")
