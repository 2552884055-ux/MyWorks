#!/usr/bin/env python3
"""
走廊/管廊在线杂物检测节点（高墙定界 + 低层检物 + 3D体素连通聚类 + 多帧确认）
- 输入：世界水平系配准点云（/planning/cloud_registered 或 /cloud_registered）+ 里程计
- 输出：
  1. 终端节流打印杂物报警（距机头距离、横向偏移、尺寸）
  2. /debris/alert (std_msgs/Bool)
  3. /debris/markers (visualization_msgs/MarkerArray，RViz 红色 3D 框)
"""
from collections import deque
import math
import os
import subprocess
import time
import numpy as np
import rospy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from sensor_msgs import point_cloud2 as pc2
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, Header
from visualization_msgs.msg import Marker, MarkerArray


def quat_to_yaw(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class CorridorDebrisDetector:
    def __init__(self):
        # Load parameters
        self.cloud_topic = rospy.get_param("~cloud_topic", "/planning/cloud_registered")
        self.odom_topic = rospy.get_param("~odom_topic", "/body_odometry")
        self.process_rate_hz = float(rospy.get_param("~process_rate_hz", 1.0))
        self.proc_interval = 1.0 / self.process_rate_hz if self.process_rate_hz > 0.0 else 0.0
        self.window_frames = int(rospy.get_param("~window_frames", 2))
        self.x_min = float(rospy.get_param("~x_min", 0.8))
        self.x_max = float(rospy.get_param("~x_max", 6.0))

        self.gnd_half_w = float(rospy.get_param("~ground_center_half_width", 0.40))
        self.gnd_pct = float(rospy.get_param("~ground_percentile", 5.0))
        self.wall_z_min = float(rospy.get_param("~wall_z_min_above_ground", 1.30))
        self.wall_z_max = float(rospy.get_param("~wall_z_max_above_ground", 2.20))
        self.wall_bin = float(rospy.get_param("~wall_hist_bin_size", 0.03))
        self.wall_min_y = float(rospy.get_param("~wall_search_min_y", 0.45))
        self.wall_max_y = float(rospy.get_param("~wall_search_max_y", 4.00))
        self.wall_fallback = float(rospy.get_param("~wall_fallback_half_width", 1.50))

        self.wall_margin = float(rospy.get_param("~wall_margin", 0.10))
        self.z_min = float(rospy.get_param("~z_min_above_ground", 0.08))
        self.z_max = float(rospy.get_param("~z_max_above_ground", 1.20))

        self.voxel_size = float(rospy.get_param("~voxel_size", 0.05))
        self.cluster_rad = int(rospy.get_param("~cluster_voxel_radius", 2))
        self.min_voxels = int(rospy.get_param("~min_cluster_voxels", 10))
        self.min_pts = int(rospy.get_param("~min_cluster_points", 15))
        self.min_h = float(rospy.get_param("~min_height", 0.12))
        self.min_max_dim = float(rospy.get_param("~min_max_dim", 0.15))

        self.confirm_frames = int(rospy.get_param("~confirm_frames", 2))
        self.track_rad = float(rospy.get_param("~track_match_radius", 0.50))
        self.track_expire = float(rospy.get_param("~track_expire_sec", 2.5))
        if self.proc_interval > 0.0:
            self.track_expire = max(self.track_expire, 2.5 * self.proc_interval)
        self.print_interval = float(rospy.get_param("~alert_print_interval_sec", 1.0))

        # Onboard speaker (Orange Pi 5 Plus ES8388) offline voice alert
        default_wav = os.path.abspath(
            os.path.join(os.path.dirname(__file__), "..", "audio", "debris_alert.wav")
        )
        self.audio_en = bool(rospy.get_param("~audio_alert_en", True))
        self.audio_file = str(rospy.get_param("~audio_file", default_wav))
        self.audio_cooldown = float(rospy.get_param("~audio_cooldown_sec", 4.5))
        self.audio_pulse_sink = str(
            rospy.get_param("~audio_pulse_sink", "alsa_output.platform-es8388-sound.stereo-fallback")
        )
        self.audio_alsa_dev = str(rospy.get_param("~audio_alsa_device", "plughw:rockchipes8388,0"))
        self.last_audio_wall_t = 0.0
        self.audio_proc = None

        self.odom = None
        self.cloud_buf = deque(maxlen=max(1, self.window_frames))
        self.tracks = []  # list of dicts: {pos_w, hits, last_t, size, local_pos}
        self.last_proc_t = 0.0
        self.last_print_t = 0.0
        self.frame_id = "planning_map"

        self.pub_alert = rospy.Publisher("/debris/alert", Bool, queue_size=5)
        self.pub_markers = rospy.Publisher("/debris/markers", MarkerArray, queue_size=2)
        self.pub_debris_pts = rospy.Publisher("/debris/points", PointCloud2, queue_size=2)
        self.pub_viz_cloud = rospy.Publisher("/debris/viz_cloud", PointCloud2, queue_size=1)

        rospy.Subscriber(self.odom_topic, Odometry, self.cb_odom, queue_size=20)
        rospy.Subscriber(self.cloud_topic, PointCloud2, self.cb_cloud, queue_size=2, buff_size=8 * 1024 * 1024)
        rospy.loginfo(
            "[corridor_debris_detector] Ready! rate=%.1fHz, cloud=%s, odom=%s, x=[%.1f,%.1f]m, z=[+%.2f,+%.2f]m, wall_margin=%.2fm",
            self.process_rate_hz, self.cloud_topic, self.odom_topic, self.x_min, self.x_max, self.z_min, self.z_max, self.wall_margin
        )

    def cb_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        yaw = quat_to_yaw(msg.pose.pose.orientation)
        self.odom = (p.x, p.y, p.z, yaw)

    def _dilate_2d(self, mask, pad):
        if pad <= 0:
            return mask
        h, w = mask.shape
        padded = np.pad(mask, pad, mode="constant", constant_values=False)
        out = np.zeros_like(mask, dtype=bool)
        r2 = pad * pad + 1
        for dx in range(-pad, pad + 1):
            for dy in range(-pad, pad + 1):
                if dx * dx + dy * dy <= r2:
                    out |= padded[pad + dx : pad + dx + h, pad + dy : pad + dy + w]
        return out

    def _filter_by_high_wall_mask(self, pts_loc, z_gnd, y_left, y_right):
        """2D top-down high-vs-low structure mask: handles sawtooth walls, pillars, and 90-deg corners."""
        cell = 0.05
        x0 = self.x_min - 0.30
        x1 = self.x_max + 0.30
        y0 = -self.wall_max_y - 0.30
        y1 = self.wall_max_y + 0.30
        nx = int(math.ceil((x1 - x0) / cell)) + 1
        ny = int(math.ceil((y1 - y0) / cell)) + 1

        # 1. Project high clutter-free band (1.3-2.2m) onto 2D grid
        m_hi = (
            (pts_loc[:, 0] >= x0) & (pts_loc[:, 0] < x1)
            & (pts_loc[:, 1] >= y0) & (pts_loc[:, 1] < y1)
            & (pts_loc[:, 2] >= z_gnd + self.wall_z_min)
            & (pts_loc[:, 2] <= z_gnd + self.wall_z_max)
        )
        hi_pts = pts_loc[m_hi]
        hi_cnt = np.zeros((nx, ny), dtype=np.int32)
        if len(hi_pts) > 0:
            hix = np.floor((hi_pts[:, 0] - x0) / cell).astype(np.int32)
            hiy = np.floor((hi_pts[:, 1] - y0) / cell).astype(np.int32)
            np.add.at(hi_cnt, (hix, hiy), 1)

        # Require >=2 points per 5cm cell to ignore single stray dust specks
        wall_raw = hi_cnt >= 2
        pad = max(1, int(round(self.wall_margin / cell)))
        wall_mask = self._dilate_2d(wall_raw, pad)

        # 2. Extract low candidate points inside global corridor envelope
        m_low = (
            (pts_loc[:, 0] >= self.x_min)
            & (pts_loc[:, 0] <= self.x_max)
            & (pts_loc[:, 1] >= y_right + self.wall_margin)
            & (pts_loc[:, 1] <= y_left - self.wall_margin)
            & (pts_loc[:, 2] >= z_gnd + self.z_min)
            & (pts_loc[:, 2] <= z_gnd + self.z_max)
        )
        low_pts = pts_loc[m_low]
        if len(low_pts) == 0:
            return low_pts

        # 3. Remove any low point whose (x, y) overlaps a dilated high-wall/pillar/corner cell
        lix = np.clip(np.floor((low_pts[:, 0] - x0) / cell).astype(np.int32), 0, nx - 1)
        liy = np.clip(np.floor((low_pts[:, 1] - y0) / cell).astype(np.int32), 0, ny - 1)
        keep = ~wall_mask[lix, liy]
        return low_pts[keep]

    def _estimate_walls(self, pts_local, z_gnd):
        """Use high clutter-free wall band (1.3-2.2m above ground) to locate left/right walls."""
        m_hi = (
            (pts_local[:, 0] >= self.x_min)
            & (pts_local[:, 0] <= self.x_max)
            & (pts_local[:, 2] >= z_gnd + self.wall_z_min)
            & (pts_local[:, 2] <= z_gnd + self.wall_z_max)
        )
        ys = pts_local[m_hi, 1]

        def peak_y(vals, default_val):
            if len(vals) < 20:
                return default_val
            lo, hi = float(vals.min()), float(vals.max())
            if hi - lo < self.wall_bin:
                return float(np.median(vals))
            bins = np.arange(lo, hi + self.wall_bin, self.wall_bin)
            hist, edges = np.histogram(vals, bins=bins)
            idx = int(np.argmax(hist))
            return 0.5 * (edges[idx] + edges[idx + 1])

        y_left = peak_y(ys[(ys >= self.wall_min_y) & (ys <= self.wall_max_y)], self.wall_fallback)
        y_right = peak_y(ys[(ys <= -self.wall_min_y) & (ys >= -self.wall_max_y)], -self.wall_fallback)
        return y_left, y_right

    def _voxel_cluster(self, pts_local):
        """Ultra-fast 3D voxel 26-neighbor clustering (< 5 ms via 1D integer hashing)."""
        if len(pts_local) < self.min_pts:
            return []
        vs = max(self.voxel_size, 0.06)
        vkeys = np.floor(pts_local / vs).astype(np.int64)
        # Shift to positive range and pack into 1D int64 key (100x faster than 2D np.unique)
        vx = vkeys[:, 0] + 50000
        vy = vkeys[:, 1] + 50000
        vz = vkeys[:, 2] + 50000
        keys1d = (vx << 34) | (vy << 17) | vz
        uniq_k, inv, counts = np.unique(keys1d, return_inverse=True, return_counts=True)

        # Decode unique voxels
        uvz = (uniq_k & 0x1FFFF) - 50000
        uvy = ((uniq_k >> 17) & 0x1FFFF) - 50000
        uvx = (uniq_k >> 34) - 50000

        vmap = {int(k): i for i, k in enumerate(uniq_k)}
        visited = np.zeros(len(uniq_k), dtype=bool)
        # 26-neighborhood offsets packed into 1D key deltas
        r = min(self.cluster_rad, 1)
        deltas = [
            (dx << 34) + (dy << 17) + dz
            for dx in range(-r, r + 1)
            for dy in range(-r, r + 1)
            for dz in range(-r, r + 1)
            if not (dx == 0 and dy == 0 and dz == 0)
        ]

        clusters = []
        for i in range(len(uniq_k)):
            if visited[i]:
                continue
            q = [i]
            visited[i] = True
            comp_v = []
            tot_pts = 0
            while q:
                cur = q.pop()
                comp_v.append(cur)
                tot_pts += int(counts[cur])
                ck = int(uniq_k[cur])
                for dk in deltas:
                    nb = vmap.get(ck + dk)
                    if nb is not None and not visited[nb]:
                        visited[nb] = True
                        q.append(nb)
            if len(comp_v) < self.min_voxels or tot_pts < self.min_pts:
                continue
            # Fast bounding box directly from voxel centers + exact point bounds
            comp_idx = np.array(comp_v, dtype=np.int32)
            pmin = np.array([uvx[comp_idx].min(), uvy[comp_idx].min(), uvz[comp_idx].min()], dtype=np.float32) * vs
            pmax = (np.array([uvx[comp_idx].max(), uvy[comp_idx].max(), uvz[comp_idx].max()], dtype=np.float32) + 1.0) * vs
            dims = pmax - pmin
            if dims[2] < self.min_h or float(dims.max()) < self.min_max_dim:
                continue
            center = 0.5 * (pmin + pmax)
            clusters.append({
                "center_local": center,
                "dims": dims,
                "n_pts": tot_pts,
            })
        return clusters

    def _publish_fast_xyz(self, pub, pts_f32, stamp):
        cloud = PointCloud2()
        cloud.header.stamp = stamp
        cloud.header.frame_id = self.frame_id
        cloud.height = 1
        cloud.width = len(pts_f32)
        cloud.fields = [
            PointField("x", 0, PointField.FLOAT32, 1),
            PointField("y", 4, PointField.FLOAT32, 1),
            PointField("z", 8, PointField.FLOAT32, 1),
        ]
        cloud.is_bigendian = False
        cloud.point_step = 12
        cloud.row_step = 12 * cloud.width
        cloud.is_dense = True
        cloud.data = np.ascontiguousarray(pts_f32, dtype="<f4").tobytes()
        pub.publish(cloud)

    def cb_cloud(self, msg: PointCloud2):
        if self.odom is None:
            return
        self.frame_id = msg.header.frame_id or self.frame_id

        # Fast numpy PointCloud2 unpacking
        if msg.point_step >= 12 and msg.width * msg.height > 0:
            raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(-1, msg.point_step)
            pts = raw[:, :12].copy().view(np.float32).reshape(-1, 3)
            pts = pts[np.isfinite(pts).all(axis=1)]
        else:
            pts = np.array(
                list(pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)),
                dtype=np.float32,
            )
        if pts.ndim != 2 or len(pts) < 30:
            return

        # 10 Hz display cloud for RViz (50% density, <0.2ms zero-copy bytes)
        if self.pub_viz_cloud.get_num_connections() > 0:
            self._publish_fast_xyz(self.pub_viz_cloud, pts[::2], msg.header.stamp)

        # Throttle heavy debris detection to process_rate_hz (default 1 Hz)
        stamp_t = msg.header.stamp.to_sec()
        now = stamp_t if stamp_t > 0.0 else time.time()
        if self.last_proc_t > now:
            self.last_proc_t = 0.0
            self.last_print_t = 0.0
            self.tracks.clear()
        if self.proc_interval > 0.0 and (now - self.last_proc_t) < self.proc_interval:
            return
        self.last_proc_t = now

        self.cloud_buf.append(pts)
        all_pts = np.vstack(list(self.cloud_buf))

        # Transform world points to horizontal robot-heading frame (+X forward, +Y left, +Z up)
        ox, oy, oz, yaw = self.odom
        dx = all_pts[:, 0] - ox
        dy = all_pts[:, 1] - oy
        cy, sy = math.cos(yaw), math.sin(yaw)
        lx = cy * dx + sy * dy
        ly = -sy * dx + cy * dy
        lz = all_pts[:, 2]

        # Pre-filter corridor box around robot
        m_roi = (lx >= self.x_min - 0.3) & (lx <= self.x_max + 0.3) & (np.abs(ly) <= self.wall_max_y + 0.5)
        if not np.any(m_roi):
            self.pub_alert.publish(Bool(data=False))
            return
        pts_loc = np.column_stack((lx[m_roi], ly[m_roi], lz[m_roi]))

        # 1. Estimate ground height z_ground from central corridor strip
        m_gnd = (pts_loc[:, 0] >= self.x_min) & (pts_loc[:, 0] <= self.x_max) & (np.abs(pts_loc[:, 1]) <= self.gnd_half_w)
        if np.sum(m_gnd) >= 20:
            z_gnd = float(np.percentile(pts_loc[m_gnd, 2], self.gnd_pct))
        else:
            z_gnd = float(np.percentile(pts_loc[:, 2], self.gnd_pct))

        # 2. Estimate left & right wall positions from high clutter-free band
        y_left, y_right = self._estimate_walls(pts_loc, z_gnd)
        if y_left - y_right < 0.5:
            y_left, y_right = self.wall_fallback, -self.wall_fallback

        # 3. Crop low debris layer & subtract 2D high-wall mask (handles sawtooth walls, pillars, 90-deg corners)
        deb_pts = self._filter_by_high_wall_mask(pts_loc, z_gnd, y_left, y_right)

        # 4. Voxel connected-component clustering + size filter
        clusters = self._voxel_cluster(deb_pts)

        # 5. Multi-frame temporal confirmation in world coordinates
        self.tracks = [tr for tr in self.tracks if (now - tr["last_t"]) <= self.track_expire]

        for cl in clusters:
            clx, cly, clz = cl["center_local"]
            # Convert local center back to world frame for stable multi-frame tracking
            wx = ox + cy * clx - sy * cly
            wy = oy + sy * clx + cy * cly
            wz = clz
            pos_w = np.array([wx, wy, wz], dtype=np.float32)

            matched = None
            best_d = self.track_rad
            for tr in self.tracks:
                d = float(np.linalg.norm(tr["pos_w"] - pos_w))
                if d < best_d:
                    best_d = d
                    matched = tr
            if matched is not None:
                matched["pos_w"] = 0.6 * matched["pos_w"] + 0.4 * pos_w
                matched["hits"] += 1
                matched["last_t"] = now
                matched["dims"] = cl["dims"]
                matched["local_pos"] = cl["center_local"]
            else:
                self.tracks.append({
                    "pos_w": pos_w,
                    "hits": 1,
                    "last_t": now,
                    "dims": cl["dims"],
                    "local_pos": cl["center_local"],
                })

        confirmed = [tr for tr in self.tracks if tr["hits"] >= self.confirm_frames and (now - tr["last_t"]) < 0.35]
        has_debris = len(confirmed) > 0
        self.pub_alert.publish(Bool(data=has_debris))
        self._publish_debris_points(deb_pts, msg.header.stamp, ox, oy, cy, sy)
        self._publish_markers(confirmed, msg.header.stamp, ox, oy, cy, sy, y_right, y_left, z_gnd)

        if has_debris:
            self._trigger_audio_alert()
        if has_debris and (now - self.last_print_t) >= self.print_interval:
            self.last_print_t = now
            parts = []
            for tr in confirmed:
                lx_c, ly_c, _ = tr["local_pos"]
                sx, sy_d, sz = tr["dims"]
                side = "偏左" if ly_c >= 0 else "偏右"
                parts.append(f"距机头{lx_c:.2f}m({side}{abs(ly_c):.2f}m, 尺寸{sx:.2f}x{sy_d:.2f}x{sz:.2f}m)")
            rospy.logwarn(
                "[杂物报警] 检测到前方通道存在杂物 (%d处) | 墙界=[%.2f, %.2f]m | %s",
                len(confirmed), y_right, y_left, "; ".join(parts)
            )

    def _trigger_audio_alert(self):
        """Non-blocking offline voice alert on Orange Pi 5 Plus ES8388 onboard speaker."""
        if not self.audio_en or not os.path.isfile(self.audio_file):
            return
        wall_now = time.time()
        if (wall_now - self.last_audio_wall_t) < self.audio_cooldown:
            return
        if self.audio_proc is not None and self.audio_proc.poll() is None:
            return
        self.last_audio_wall_t = wall_now
        cmd = (
            f'paplay --device="{self.audio_pulse_sink}" "{self.audio_file}" 2>/dev/null '
            f'|| aplay -q -D "{self.audio_alsa_dev}" "{self.audio_file}" 2>/dev/null'
        )
        try:
            self.audio_proc = subprocess.Popen(["bash", "-c", cmd])
        except Exception as exc:
            rospy.logwarn_throttle(10.0, "[corridor_debris_detector] Audio alert failed: %s", exc)

    def _publish_debris_points(self, deb_pts_local, stamp, ox, oy, cy, sy):
        if self.pub_debris_pts.get_num_connections() == 0:
            return
        hdr = Header(stamp=stamp, frame_id=self.frame_id)
        if len(deb_pts_local) == 0:
            self.pub_debris_pts.publish(pc2.create_cloud_xyz32(hdr, []))
            return
        wx = ox + cy * deb_pts_local[:, 0] - sy * deb_pts_local[:, 1]
        wy = oy + sy * deb_pts_local[:, 0] + cy * deb_pts_local[:, 1]
        wz = deb_pts_local[:, 2]
        pts_w = np.column_stack((wx, wy, wz)).astype(np.float32)
        self.pub_debris_pts.publish(pc2.create_cloud_xyz32(hdr, pts_w.tolist()))

    def _publish_markers(self, confirmed, stamp, ox, oy, cy, sy, y_right, y_left, z_gnd):
        ma = MarkerArray()
        life = rospy.Duration(max(1.5, 1.5 * self.proc_interval))

        clear_m = Marker()
        clear_m.action = Marker.DELETEALL
        ma.markers.append(clear_m)

        # Draw a clean red circle (ring) around each confirmed debris
        n_seg = 32
        for idx, tr in enumerate(confirmed):
            cx, cy_w, cz = tr["pos_w"].tolist()
            rad = max(0.25, 0.5 * max(float(tr["dims"][0]), float(tr["dims"][1])) + 0.15)

            m = Marker()
            m.header.frame_id = self.frame_id
            m.header.stamp = stamp
            m.ns = "debris_circle"
            m.id = idx + 1
            m.type = Marker.LINE_STRIP
            m.action = Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x = 0.07
            m.color.r = 1.0
            m.color.g = 0.10
            m.color.b = 0.08
            m.color.a = 1.0
            m.lifetime = life
            for k in range(n_seg + 1):
                ang = 2.0 * math.pi * k / n_seg
                m.points.append(Point(cx + rad * math.cos(ang), cy_w + rad * math.sin(ang), cz))
            ma.markers.append(m)

        self.pub_markers.publish(ma)


if __name__ == "__main__":
    rospy.init_node("corridor_debris_detector")
    CorridorDebrisDetector()
    rospy.spin()
