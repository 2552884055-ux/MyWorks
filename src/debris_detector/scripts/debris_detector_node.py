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
        self.use_parallel_wall_crop = bool(rospy.get_param("~use_parallel_wall_crop", False))
        self.inspect_half_w = float(rospy.get_param("~inspect_half_width", 2.50))
        self.wall_z_min = float(rospy.get_param("~wall_z_min_above_ground", 1.25))
        self.wall_z_max = float(rospy.get_param("~wall_z_max_above_ground", 2.20))
        self.wall_bin = float(rospy.get_param("~wall_hist_bin_size", 0.03))
        self.wall_min_y = float(rospy.get_param("~wall_search_min_y", 0.45))
        self.wall_max_y = float(rospy.get_param("~wall_search_max_y", 4.00))
        self.wall_fallback = float(rospy.get_param("~wall_fallback_half_width", 1.50))

        self.wall_margin = float(rospy.get_param("~wall_margin", 0.10))
        self.wall_mem_sec = float(rospy.get_param("~wall_memory_sec", 2.5))
        self.z_min = float(rospy.get_param("~z_min_above_ground", 0.08))
        self.z_max = float(rospy.get_param("~z_max_above_ground", 1.20))

        self.voxel_size = max(0.02, float(rospy.get_param("~voxel_size", 0.05)))
        self.cluster_rad = max(1, min(3, int(rospy.get_param("~cluster_voxel_radius", 2))))
        self.min_voxels = int(rospy.get_param("~min_cluster_voxels", 10))
        self.min_pts = int(rospy.get_param("~min_cluster_points", 15))
        self.min_h = float(rospy.get_param("~min_height", 0.12))
        self.min_max_dim = float(rospy.get_param("~min_max_dim", 0.15))

        # Precompute spherical 3D voxel neighbor key deltas (honors cluster_voxel_radius cleanly)
        r = self.cluster_rad
        r2 = r * r
        self._cluster_deltas = [
            (dx << 34) + (dy << 17) + dz
            for dx in range(-r, r + 1)
            for dy in range(-r, r + 1)
            for dz in range(-r, r + 1)
            if (dx != 0 or dy != 0 or dz != 0) and (dx * dx + dy * dy + dz * dz <= r2)
        ]

        self.confirm_frames = int(rospy.get_param("~confirm_frames", 6))
        self.max_turn_yaw_rate = math.radians(float(rospy.get_param("~max_turn_yaw_rate_deg", 20.0)))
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
        self.audio_cooldown = float(rospy.get_param("~audio_cooldown_sec", 8.0))
        self.audio_new_cooldown = float(rospy.get_param("~audio_new_cooldown_sec", 0.5))
        self.alert_same_rad = float(rospy.get_param("~alert_same_radius", 0.80))
        self.audio_pulse_sink = str(
            rospy.get_param("~audio_pulse_sink", "alsa_output.platform-es8388-sound.stereo-fallback")
        )
        self.audio_alsa_dev = str(rospy.get_param("~audio_alsa_device", "plughw:rockchipes8388,0"))
        self.last_audio_wall_t = 0.0
        self.audio_proc = None
        self.alerted_spots = []  # list of [pos_w, last_alert_wall_t] for per-debris cooldown

        self.odom_buf = deque(maxlen=100)  # (stamp_sec, x, y, z, yaw) for timestamp alignment
        self.cloud_buf = deque(maxlen=max(1, self.window_frames))
        self.tracks = []  # list of dicts: {pos_w, hits, last_t, dims, local_pos, yaw}
        self.wall_mem = {}  # world 5cm 2D cell (wxi, wyi) -> last_seen_t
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
            "[debris_detector] Ready! rate=%.1fHz, mode=%s, x=[%.1f,%.1f]m, half_w=%.2fm, z=[+%.2f,+%.2f]m, wall_margin=%.2fm",
            self.process_rate_hz,
            "parallel_wall" if self.use_parallel_wall_crop else "free_heading_warehouse",
            self.x_min, self.x_max, self.inspect_half_w, self.z_min, self.z_max, self.wall_margin
        )

    def cb_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        yaw = quat_to_yaw(msg.pose.pose.orientation)
        t = msg.header.stamp.to_sec()
        if self.odom_buf and t > 0.0 and t < self.odom_buf[-1][0] - 0.5:
            self.odom_buf.clear()
        self.odom_buf.append((t, p.x, p.y, p.z, yaw))

    def _lookup_odom_and_yaw_rate(self, target_t):
        if not self.odom_buf:
            return None, 0.0
        if target_t <= 0.0 or len(self.odom_buf) == 1:
            return self.odom_buf[-1][1:], 0.0
        best_idx = min(range(len(self.odom_buf)), key=lambda i: abs(self.odom_buf[i][0] - target_t))
        t_cur, ox, oy, oz, yaw_cur = self.odom_buf[best_idx]
        # Estimate |yaw_rate| over ~0.15-0.35s window before t_cur
        yaw_rate = 0.0
        for j in range(best_idx - 1, -1, -1):
            dt = t_cur - self.odom_buf[j][0]
            if dt >= 0.15:
                dyaw = math.atan2(math.sin(yaw_cur - self.odom_buf[j][4]), math.cos(yaw_cur - self.odom_buf[j][4]))
                yaw_rate = abs(dyaw) / dt
                break
        return (ox, oy, oz, yaw_cur), yaw_rate

    @staticmethod
    def _is_fast_xyz_f32(msg: PointCloud2):
        if msg.is_bigendian or msg.point_step < 12 or msg.width * msg.height == 0:
            return False
        if len(msg.fields) < 3:
            return False
        f0, f1, f2 = msg.fields[0], msg.fields[1], msg.fields[2]
        return (
            f0.name == "x" and f0.offset == 0 and f0.datatype == PointField.FLOAT32
            and f1.name == "y" and f1.offset == 4 and f1.datatype == PointField.FLOAT32
            and f2.name == "z" and f2.offset == 8 and f2.datatype == PointField.FLOAT32
        )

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

    def _estimate_ground_plane(self, pts_loc, y_half):
        """Fit robust 2D ground plane z_gnd(x, y) = ax * x + ay * y + b using 0.5m low-percentile grid cells.
        Handles both longitudinal ramps and lateral road camber / roll residual, immune to debris."""
        # Use low points across the inspection swath (reject ceilings/upper walls via lower 40% z)
        m_box = (
            (pts_loc[:, 0] >= self.x_min)
            & (pts_loc[:, 0] <= self.x_max)
            & (np.abs(pts_loc[:, 1]) <= y_half)
        )
        gpts = pts_loc[m_box]
        if len(gpts) < 30:
            return 0.0, 0.0, float(np.percentile(pts_loc[:, 2], self.gnd_pct))

        # Keep bottom band (within +0.8m of 5th percentile) to exclude walls/ceiling before gridding
        z_low = float(np.percentile(gpts[:, 2], self.gnd_pct))
        gpts = gpts[gpts[:, 2] <= z_low + 0.80]
        if len(gpts) < 20:
            return 0.0, 0.0, z_low

        # Partition into 0.5m x 0.5m cells and take low-percentile z per cell
        step = 0.5
        ix = np.floor((gpts[:, 0] - self.x_min) / step).astype(np.int32)
        iy = np.floor((gpts[:, 1] + y_half) / step).astype(np.int32)
        cell_id = ix * 100 + iy
        order = np.argsort(cell_id)
        cid_s = cell_id[order]
        pts_s = gpts[order]
        uniq, starts, counts = np.unique(cid_s, return_index=True, return_counts=True)

        samples = []
        for s_idx, cnt in zip(starts, counts):
            if cnt < 5:
                continue
            blk = pts_s[s_idx : s_idx + cnt]
            samples.append((
                float(np.mean(blk[:, 0])),
                float(np.mean(blk[:, 1])),
                float(np.percentile(blk[:, 2], self.gnd_pct)),
            ))

        if len(samples) < 4:
            return 0.0, 0.0, z_low

        arr = np.array(samples, dtype=np.float64)
        A = np.column_stack((arr[:, 0], arr[:, 1], np.ones(len(arr))))
        z_vec = arr[:, 2]

        # 2-pass trimmed least squares: pass 1 fits all cells, pass 2 rejects cells elevated by debris
        coef, _, _, _ = np.linalg.lstsq(A, z_vec, rcond=None)
        res = z_vec - A @ coef
        # Keep cells close to or below initial plane (debris only sticks UP)
        inliers = (res >= -0.10) & (res <= 0.08)
        if np.sum(inliers) >= 4:
            coef, _, _, _ = np.linalg.lstsq(A[inliers], z_vec[inliers], rcond=None)

        ax = max(-0.25, min(0.25, float(coef[0])))
        ay = max(-0.18, min(0.18, float(coef[1])))
        # Re-center intercept on inliers with clamped slopes
        used = inliers if np.sum(inliers) >= 4 else np.ones(len(arr), dtype=bool)
        b = float(np.median(z_vec[used] - ax * arr[used, 0] - ay * arr[used, 1]))
        return ax, ay, b

    def _filter_by_high_wall_mask(self, pts_loc, z_rel, y_min_roi, y_max_roi, ox, oy, cy, sy, now):
        """2D top-down high-vs-low structure mask with 2.5s world-frame memory (heading-independent for 3x3 warehouse & turns)."""
        cell = 0.05
        x0 = self.x_min - 0.30
        x1 = self.x_max + 0.30
        y_lim = max(self.wall_max_y, self.inspect_half_w) + 0.30
        y0 = -y_lim
        y1 = y_lim
        nx = int(math.ceil((x1 - x0) / cell)) + 1
        ny = int(math.ceil((y1 - y0) / cell)) + 1

        # 1. Project current high clutter-free band (1.3-2.2m above sloped ground) onto 2D grid
        m_hi = (
            (pts_loc[:, 0] >= x0) & (pts_loc[:, 0] < x1)
            & (pts_loc[:, 1] >= y0) & (pts_loc[:, 1] < y1)
            & (z_rel >= self.wall_z_min)
            & (z_rel <= self.wall_z_max)
        )
        hi_pts = pts_loc[m_hi]
        hi_cnt = np.zeros((nx, ny), dtype=np.int32)
        if len(hi_pts) > 0:
            hix = np.floor((hi_pts[:, 0] - x0) / cell).astype(np.int32)
            hiy = np.floor((hi_pts[:, 1] - y0) / cell).astype(np.int32)
            np.add.at(hi_cnt, (hix, hiy), 1)

        # Require >=2 points per 5cm cell to ignore single stray dust specks
        wall_raw = hi_cnt >= 2

        # 2. Update & recall world-frame short-term high-wall memory (prevents near-range tilt blind spots)
        if self.wall_mem_sec > 0.0:
            occ_ix, occ_iy = np.nonzero(wall_raw)
            if len(occ_ix) > 0:
                lx_c = x0 + (occ_ix + 0.5) * cell
                ly_c = y0 + (occ_iy + 0.5) * cell
                wx_i = np.floor((ox + cy * lx_c - sy * ly_c) / cell).astype(np.int32)
                wy_i = np.floor((oy + sy * lx_c + cy * ly_c) / cell).astype(np.int32)
                for a, b in zip(wx_i.tolist(), wy_i.tolist()):
                    self.wall_mem[(a, b)] = now

            # Prune expired world cells & project active memory cells into current local grid
            if self.wall_mem:
                cutoff = now - self.wall_mem_sec
                expired = [k for k, ts in self.wall_mem.items() if ts < cutoff]
                for k in expired:
                    del self.wall_mem[k]
                if self.wall_mem:
                    keys = np.fromiter((v for pair in self.wall_mem.keys() for v in pair),
                                       dtype=np.int32, count=2 * len(self.wall_mem)).reshape(-1, 2)
                    mdx = (keys[:, 0] + 0.5) * cell - ox
                    mdy = (keys[:, 1] + 0.5) * cell - oy
                    mlx = cy * mdx + sy * mdy
                    mly = -sy * mdx + cy * mdy
                    mm = (mlx >= x0) & (mlx < x1) & (mly >= y0) & (mly < y1)
                    if np.any(mm):
                        mix = np.floor((mlx[mm] - x0) / cell).astype(np.int32)
                        miy = np.floor((mly[mm] - y0) / cell).astype(np.int32)
                        wall_raw[mix, miy] = True

        pad = max(1, int(round(self.wall_margin / cell)))
        wall_mask = self._dilate_2d(wall_raw, pad)

        # Center-outward per-row ray-stop on wall_mask: automatically adapts to 2m corridors,
        # 3m 3x3 warehouse aisles (at any yaw/turn), and 7m wide tunnels with zero width tuning!
        iy_c = int(np.clip(round((0.0 - y0) / cell), 0, ny - 1))
        blocked_left = np.maximum.accumulate(wall_mask[:, iy_c:], axis=1)
        blocked_right = np.maximum.accumulate(wall_mask[:, : iy_c + 1][:, ::-1], axis=1)[:, ::-1]
        blocked = np.empty_like(wall_mask, dtype=bool)
        blocked[:, : iy_c + 1] = blocked_right
        blocked[:, iy_c:] = blocked_left

        # Extract inner boundary cells & adaptive green ROI polygon for RViz visualization
        boundary_w = None
        roi_poly_w = None
        if self.pub_markers.get_num_connections() > 0:
            if np.any(wall_mask):
                inner = np.zeros_like(wall_mask, dtype=bool)
                inner[1:-1, 1:-1] = (
                    wall_mask[1:-1, 1:-1]
                    & wall_mask[:-2, 1:-1]
                    & wall_mask[2:, 1:-1]
                    & wall_mask[1:-1, :-2]
                    & wall_mask[1:-1, 2:]
                )
                edge_mask = wall_mask & ~inner
                eix, eiy = np.nonzero(edge_mask)
                if len(eix) > 0:
                    elx = x0 + (eix + 0.5) * cell
                    ely = y0 + (eiy + 0.5) * cell
                    in_view = (elx >= self.x_min) & (elx <= self.x_max) & (ely >= y_min_roi - 0.3) & (ely <= y_max_roi + 0.3)
                    if np.any(in_view):
                        elx = elx[in_view]
                        ely = ely[in_view]
                        ewx = ox + cy * elx - sy * ely
                        ewy = oy + sy * elx + cy * ely
                        boundary_w = (elx, ely, ewx, ewy)

            # Build adaptive green inspection polygon along X (sampled every 0.20m)
            xs_poly, yr_poly, yl_poly = [], [], []
            iy_lo = max(0, int(math.floor((y_min_roi - y0) / cell)))
            iy_hi = min(ny - 1, int(math.ceil((y_max_roi - y0) / cell)))
            ix_start = max(0, int(math.floor((self.x_min - x0) / cell)))
            ix_end = min(nx - 1, int(math.ceil((self.x_max - x0) / cell)))
            for ix in range(ix_start, ix_end + 1, 4):
                row_free = ~blocked[ix]
                # Leftmost free cell from center up to iy_hi
                left_slice = row_free[iy_c : iy_hi + 1]
                n_l = int(np.argmin(left_slice)) if not np.all(left_slice) else len(left_slice)
                yl_val = min(y_max_roi, y0 + (iy_c + max(0, n_l - 1) + 0.5) * cell)
                # Rightmost free cell from center down to iy_lo
                right_slice = row_free[iy_lo : iy_c + 1][::-1]
                n_r = int(np.argmin(right_slice)) if not np.all(right_slice) else len(right_slice)
                yr_val = max(y_min_roi, y0 + (iy_c - max(0, n_r - 1) + 0.5) * cell)
                xs_poly.append(x0 + (ix + 0.5) * cell)
                yr_poly.append(yr_val)
                yl_poly.append(yl_val)
            if len(xs_poly) >= 2:
                # Light 3-point median smooth for clean visual contour
                def med3(vals):
                    if len(vals) < 3:
                        return vals
                    return [vals[0]] + [sorted(vals[i - 1 : i + 2])[1] for i in range(1, len(vals) - 1)] + [vals[-1]]
                yr_s = med3(yr_poly)
                yl_s = med3(yl_poly)
                poly_local = (
                    [(x, y) for x, y in zip(xs_poly, yr_s)]
                    + [(x, y) for x, y in zip(reversed(xs_poly), reversed(yl_s))]
                    + [(xs_poly[0], yr_s[0])]
                )
                roi_poly_w = poly_local

        # 3. Extract low candidate points inside lateral inspection bounds (relative to sloped ground)
        m_low = (
            (pts_loc[:, 0] >= self.x_min)
            & (pts_loc[:, 0] <= self.x_max)
            & (pts_loc[:, 1] >= y_min_roi)
            & (pts_loc[:, 1] <= y_max_roi)
            & (z_rel >= self.z_min)
            & (z_rel <= self.z_max)
        )
        low_pts = pts_loc[m_low]
        if len(low_pts) == 0:
            return low_pts, boundary_w, roi_poly_w

        # 4. Keep only low points inside reachable free aisle (removes walls/equipment & anything behind them)
        lix = np.clip(np.floor((low_pts[:, 0] - x0) / cell).astype(np.int32), 0, nx - 1)
        liy = np.clip(np.floor((low_pts[:, 1] - y0) / cell).astype(np.int32), 0, ny - 1)
        keep = ~blocked[lix, liy]
        return low_pts[keep], boundary_w, roi_poly_w

    def _estimate_walls(self, pts_local, z_rel):
        """Use high clutter-free wall band (1.3-2.2m above sloped ground) to locate left/right walls."""
        m_hi = (
            (pts_local[:, 0] >= self.x_min)
            & (pts_local[:, 0] <= self.x_max)
            & (z_rel >= self.wall_z_min)
            & (z_rel <= self.wall_z_max)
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
        """Ultra-fast 3D voxel spherical-neighbor clustering via 1D integer hashing."""
        if len(pts_local) < self.min_pts:
            return []
        vs = self.voxel_size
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
        deltas = self._cluster_deltas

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
        stamp_t = msg.header.stamp.to_sec()
        odom, yaw_rate = self._lookup_odom_and_yaw_rate(stamp_t)
        if odom is None:
            return
        self.frame_id = msg.header.frame_id or self.frame_id

        # Safe fast numpy PointCloud2 unpacking (verifies little-endian x/y/z float32 layout first)
        if self._is_fast_xyz_f32(msg):
            raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(-1, msg.point_step)
            pts = raw[:, :12].copy().view("<f4").reshape(-1, 3)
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

        # Throttle heavy debris detection to process_rate_hz (with 15% jitter tolerance so 10Hz doesn't drop to 5Hz)
        now = stamp_t if stamp_t > 0.0 else time.time()
        if self.last_proc_t > now:
            self.last_proc_t = 0.0
            self.last_print_t = 0.0
            self.tracks.clear()
            self.wall_mem.clear()
            self.alerted_spots.clear()
        if self.proc_interval > 0.0 and (now - self.last_proc_t) < 0.85 * self.proc_interval:
            return
        self.last_proc_t = now

        self.cloud_buf.append(pts)
        all_pts = np.vstack(list(self.cloud_buf))

        # Transform world points to horizontal robot-heading frame (+X forward, +Y left, +Z up)
        ox, oy, oz, yaw = odom
        dx = all_pts[:, 0] - ox
        dy = all_pts[:, 1] - oy
        cy, sy = math.cos(yaw), math.sin(yaw)
        lx = cy * dx + sy * dy
        ly = -sy * dx + cy * dy
        lz = all_pts[:, 2]

        # Pre-filter inspection box around robot
        y_prefilter = max(self.wall_max_y, self.inspect_half_w) + 0.5
        m_roi = (lx >= self.x_min - 0.3) & (lx <= self.x_max + 0.3) & (np.abs(ly) <= y_prefilter)
        if not np.any(m_roi):
            self.pub_alert.publish(Bool(data=False))
            self._publish_debris_points(np.empty((0, 3), dtype=np.float32), msg.header.stamp, ox, oy, cy, sy)
            self._publish_markers([], msg.header.stamp, ox, oy, oz, cy, sy, 0.0, 0.0, (0.0, 0.0, 0.0), None, None, False)
            return
        pts_loc = np.column_stack((lx[m_roi], ly[m_roi], lz[m_roi]))

        # 1. Estimate robust 2D ground plane z_gnd(x, y) = ax*x + ay*y + b (handles ramps + lateral camber/roll)
        g_ax, g_ay, g_intercept = self._estimate_ground_plane(pts_loc, min(self.inspect_half_w, 2.0))
        z_rel = pts_loc[:, 2] - (g_ax * pts_loc[:, 0] + g_ay * pts_loc[:, 1] + g_intercept)

        # 2. Lateral ROI bounds: adaptive free-aisle expansion up to inspect_half_w (or optional 1D parallel-wall crop)
        if self.use_parallel_wall_crop:
            y_left, y_right = self._estimate_walls(pts_loc, z_rel)
            if y_left - y_right < 0.5:
                y_left, y_right = self.wall_fallback, -self.wall_fallback
            y_min_roi = y_right + self.wall_margin
            y_max_roi = y_left - self.wall_margin
        else:
            y_right, y_left = -self.inspect_half_w, self.inspect_half_w
            y_min_roi, y_max_roi = y_right, y_left

        # 3. Crop low debris layer & subtract 2D high-structure mask with center-outward free-aisle adaptation
        deb_pts, boundary_w, roi_poly_w = self._filter_by_high_wall_mask(
            pts_loc, z_rel, y_min_roi, y_max_roi, ox, oy, cy, sy, now
        )
        gnd_plane = (g_ax, g_ay, g_intercept)

        # Turn guard: during fast yaw turns, keep updating high-wall memory & boundary display above,
        # but suppress debris confirmation to prevent rotational smear / newly-exposed wall false alarms.
        if self.max_turn_yaw_rate > 0.0 and yaw_rate > self.max_turn_yaw_rate:
            self.pub_alert.publish(Bool(data=False))
            self._publish_debris_points(np.empty((0, 3), dtype=np.float32), msg.header.stamp, ox, oy, cy, sy)
            self._publish_markers([], msg.header.stamp, ox, oy, oz, cy, sy, y_min_roi, y_max_roi, gnd_plane, boundary_w, roi_poly_w, True)
            return

        # 4. Voxel connected-component clustering + size filter
        clusters = self._voxel_cluster(deb_pts)

        # 5. Multi-frame temporal confirmation in world coordinates (max +1 hit/frame per track + miss decay)
        self.tracks = [tr for tr in self.tracks if (now - tr["last_t"]) <= self.track_expire]
        matched_ids = set()
        max_hits = self.confirm_frames + 3

        for cl in clusters:
            clx, cly, clz = cl["center_local"]
            # Convert local center back to world frame for stable multi-frame tracking
            wx = ox + cy * clx - sy * cly
            wy = oy + sy * clx + cy * cly
            wz = clz
            pos_w = np.array([wx, wy, wz], dtype=np.float32)

            matched_idx = None
            best_d = self.track_rad
            for idx, tr in enumerate(self.tracks):
                if idx in matched_ids:
                    continue
                d = float(np.linalg.norm(tr["pos_w"] - pos_w))
                if d < best_d:
                    best_d = d
                    matched_idx = idx
            if matched_idx is not None:
                matched_ids.add(matched_idx)
                tr = self.tracks[matched_idx]
                tr["pos_w"] = 0.6 * tr["pos_w"] + 0.4 * pos_w
                tr["hits"] = min(max_hits, tr["hits"] + 1)
                tr["last_t"] = now
                tr["dims"] = cl["dims"]
                tr["local_pos"] = cl["center_local"]
                tr["yaw"] = yaw
            else:
                matched_ids.add(len(self.tracks))
                self.tracks.append({
                    "pos_w": pos_w,
                    "hits": 1,
                    "last_t": now,
                    "dims": cl["dims"],
                    "local_pos": cl["center_local"],
                    "yaw": yaw,
                })

        # Decay unmatched tracks so vanished obstacles don't falsely re-trigger on a single stray point
        kept_tracks = []
        for idx, tr in enumerate(self.tracks):
            if idx not in matched_ids:
                tr["hits"] = max(0, tr["hits"] - 1)
            if tr["hits"] > 0:
                kept_tracks.append(tr)
        self.tracks = kept_tracks

        confirmed = [tr for tr in self.tracks if tr["hits"] >= self.confirm_frames and tr["last_t"] == now]
        has_debris = len(confirmed) > 0
        self.pub_alert.publish(Bool(data=has_debris))
        self._publish_debris_points(deb_pts, msg.header.stamp, ox, oy, cy, sy)
        self._publish_markers(confirmed, msg.header.stamp, ox, oy, oz, cy, sy, y_min_roi, y_max_roi, gnd_plane, boundary_w, roi_poly_w, False)

        has_new = False
        if has_debris:
            has_new = self._trigger_audio_alert(confirmed)
        if has_debris and (has_new or (now - self.last_print_t) >= self.print_interval):
            self.last_print_t = now
            parts = []
            for tr in confirmed:
                lx_c, ly_c, _ = tr["local_pos"]
                sx, sy_d, sz = tr["dims"]
                side = "偏左" if ly_c >= 0 else "偏右"
                parts.append(f"距机头{lx_c:.2f}m({side}{abs(ly_c):.2f}m, 尺寸{sx:.2f}x{sy_d:.2f}x{sz:.2f}m)")
            scope_tag = f"墙界=[{y_right:.2f}, {y_left:.2f}]m" if self.use_parallel_wall_crop else f"巡检宽=±{self.inspect_half_w:.2f}m"
            tag = "新杂物报警" if has_new else "杂物报警"
            rospy.logwarn(
                "[%s] 检测到前方过道存在杂物 (%d处) | %s | %s",
                tag, len(confirmed), scope_tag, "; ".join(parts)
            )

    def _trigger_audio_alert(self, confirmed, wall_now=None):
        """Per-debris smart cooldown: alert immediately for NEW debris, slower repeat for SAME debris."""
        if wall_now is None:
            wall_now = time.time()
        # Expire old remembered alert spots
        expire_s = max(30.0, 2.0 * self.audio_cooldown)
        self.alerted_spots = [sp for sp in self.alerted_spots if (wall_now - sp[1]) <= expire_s]

        has_new = False
        same_due = False
        for tr in confirmed:
            pos_w = tr["pos_w"]
            matched_sp = None
            best_d = self.alert_same_rad
            for sp in self.alerted_spots:
                d = float(np.linalg.norm(sp[0] - pos_w))
                if d < best_d:
                    best_d = d
                    matched_sp = sp
            if matched_sp is None:
                has_new = True
            elif (wall_now - matched_sp[1]) >= self.audio_cooldown:
                same_due = True

        should_speak = (
            (has_new and (wall_now - self.last_audio_wall_t) >= self.audio_new_cooldown)
            or same_due
        )
        if not should_speak:
            return False

        # Never overlap while previous clip is still playing (keep new debris unrecorded so it plays right after)
        if self.audio_proc is not None and self.audio_proc.poll() is None:
            return False

        # Record/refresh all currently confirmed debris positions
        for tr in confirmed:
            pos_w = tr["pos_w"]
            matched_sp = None
            best_d = self.alert_same_rad
            for sp in self.alerted_spots:
                d = float(np.linalg.norm(sp[0] - pos_w))
                if d < best_d:
                    best_d = d
                    matched_sp = sp
            if matched_sp is not None:
                matched_sp[0] = 0.5 * matched_sp[0] + 0.5 * pos_w
                matched_sp[1] = wall_now
            else:
                self.alerted_spots.append([pos_w.copy(), wall_now])

        self.last_audio_wall_t = wall_now
        if self.audio_en and os.path.isfile(self.audio_file):
            cmd = (
                f'paplay --device="{self.audio_pulse_sink}" "{self.audio_file}" 2>/dev/null '
                f'|| aplay -q -D "{self.audio_alsa_dev}" "{self.audio_file}" 2>/dev/null'
            )
            try:
                self.audio_proc = subprocess.Popen(["bash", "-c", cmd])
            except Exception as exc:
                rospy.logwarn_throttle(10.0, "[debris_detector] Audio alert failed: %s", exc)
        return has_new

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

    def _publish_markers(self, confirmed, stamp, ox, oy, oz, cy, sy, y_min_roi, y_max_roi, gnd_plane, boundary_w, roi_poly_w=None, turn_paused=False):
        ma = MarkerArray()
        life = rospy.Duration(max(1.5, 1.5 * self.proc_interval))
        g_ax, g_ay, g_b = gnd_plane

        clear_m = Marker()
        clear_m.action = Marker.DELETEALL
        ma.markers.append(clear_m)

        # 0. Detector status label floating above UAV (SCANNING / TURN PAUSE / DEBRIS!)
        st_m = Marker()
        st_m.header.frame_id = self.frame_id
        st_m.header.stamp = stamp
        st_m.ns = "detector_status"
        st_m.id = 0
        st_m.type = Marker.TEXT_VIEW_FACING
        st_m.action = Marker.ADD
        st_m.pose.position = Point(ox, oy, oz + 0.65)
        st_m.pose.orientation.w = 1.0
        st_m.scale.z = 0.28
        st_m.color.a = 1.0
        if turn_paused:
            st_m.text = "TURN PAUSE"
            st_m.color.r, st_m.color.g, st_m.color.b = 1.0, 0.85, 0.15
        elif confirmed:
            st_m.text = f"DEBRIS! ({len(confirmed)})"
            st_m.color.r, st_m.color.g, st_m.color.b = 1.0, 0.15, 0.10
        else:
            st_m.text = "SCANNING"
            st_m.color.r, st_m.color.g, st_m.color.b = 0.20, 0.92, 0.40
        st_m.lifetime = life
        ma.markers.append(st_m)

        # 0A. Adaptive green polygon on fitted 2D ground plane (auto-hugs 2m corridor / 3m warehouse / 7m tunnel!)
        if y_max_roi > y_min_roi:
            roi_m = Marker()
            roi_m.header.frame_id = self.frame_id
            roi_m.header.stamp = stamp
            roi_m.ns = "inspect_roi"
            roi_m.id = 0
            roi_m.type = Marker.LINE_STRIP
            roi_m.action = Marker.ADD
            roi_m.pose.orientation.w = 1.0
            roi_m.scale.x = 0.03
            roi_m.color.r = 0.15
            roi_m.color.g = 0.92
            roi_m.color.b = 0.35
            roi_m.color.a = 0.85
            roi_m.lifetime = life
            pts_poly = roi_poly_w if roi_poly_w else (
                (self.x_min, y_min_roi),
                (self.x_max, y_min_roi),
                (self.x_max, y_max_roi),
                (self.x_min, y_max_roi),
                (self.x_min, y_min_roi),
            )
            for lx_c, ly_c in pts_poly:
                wx_c = ox + cy * lx_c - sy * ly_c
                wy_c = oy + sy * lx_c + cy * ly_c
                wz_c = g_ax * lx_c + g_ay * ly_c + g_b + 0.05
                roi_m.points.append(Point(wx_c, wy_c, wz_c))
            ma.markers.append(roi_m)

        # 0B. Bright cyan contour showing detected aisle/equipment/wall boundaries (inner edge of 2D wall_mask)
        if boundary_w:
            elx, ely, ewx, ewy = boundary_w
            bm = Marker()
            bm.header.frame_id = self.frame_id
            bm.header.stamp = stamp
            bm.ns = "aisle_boundary"
            bm.id = 0
            bm.type = Marker.CUBE_LIST
            bm.action = Marker.ADD
            bm.pose.orientation.w = 1.0
            bm.scale.x = 0.055
            bm.scale.y = 0.055
            bm.scale.z = 0.08
            bm.color.r = 0.05
            bm.color.g = 0.85
            bm.color.b = 1.0
            bm.color.a = 0.85
            bm.lifetime = life
            ewz = g_ax * elx + g_ay * ely + g_b + 0.10
            bm.points = [Point(float(x), float(y), float(z)) for x, y, z in zip(ewx, ewy, ewz)]
            ma.markers.append(bm)

        # Draw a red 3D wireframe bounding cube + light translucent fill tightly hugging each confirmed debris
        cube_edges = (
            (0, 1), (1, 2), (2, 3), (3, 0),
            (4, 5), (5, 6), (6, 7), (7, 4),
            (0, 4), (1, 5), (2, 6), (3, 7),
        )
        for idx, tr in enumerate(confirmed):
            cx, cy_w, cz = tr["pos_w"].tolist()
            sx = max(0.15, float(tr["dims"][0]))
            sy_d = max(0.15, float(tr["dims"][1]))
            sz = max(0.15, float(tr["dims"][2]))
            tyaw = float(tr.get("yaw", 0.0))
            qz = math.sin(0.5 * tyaw)
            qw = math.cos(0.5 * tyaw)

            # 1. Light translucent red cube fill (lets you see debris points inside)
            fill_m = Marker()
            fill_m.header.frame_id = self.frame_id
            fill_m.header.stamp = stamp
            fill_m.ns = "debris_cube_fill"
            fill_m.id = idx + 1
            fill_m.type = Marker.CUBE
            fill_m.action = Marker.ADD
            fill_m.pose.position = Point(cx, cy_w, cz)
            fill_m.pose.orientation.z = qz
            fill_m.pose.orientation.w = qw
            fill_m.scale.x = sx
            fill_m.scale.y = sy_d
            fill_m.scale.z = sz
            fill_m.color.r = 1.0
            fill_m.color.g = 0.12
            fill_m.color.b = 0.08
            fill_m.color.a = 0.22
            fill_m.lifetime = life
            ma.markers.append(fill_m)

            # 2. Crisp bright-red 3D wireframe cube outline (12 edges)
            wire_m = Marker()
            wire_m.header.frame_id = self.frame_id
            wire_m.header.stamp = stamp
            wire_m.ns = "debris_cube_outline"
            wire_m.id = idx + 1
            wire_m.type = Marker.LINE_LIST
            wire_m.action = Marker.ADD
            wire_m.pose.position = Point(cx, cy_w, cz)
            wire_m.pose.orientation.z = qz
            wire_m.pose.orientation.w = qw
            wire_m.scale.x = 0.03
            wire_m.color.r = 1.0
            wire_m.color.g = 0.10
            wire_m.color.b = 0.08
            wire_m.color.a = 1.0
            wire_m.lifetime = life
            hx, hy, hz = 0.5 * sx, 0.5 * sy_d, 0.5 * sz
            corners = [
                Point(-hx, -hy, -hz), Point(hx, -hy, -hz),
                Point(hx, hy, -hz), Point(-hx, hy, -hz),
                Point(-hx, -hy, hz), Point(hx, -hy, hz),
                Point(hx, hy, hz), Point(-hx, hy, hz),
            ]
            for a, b in cube_edges:
                wire_m.points.append(corners[a])
                wire_m.points.append(corners[b])
            ma.markers.append(wire_m)

            # 3. Compact distance & side label floating above each red cube
            lx_c, ly_c, _ = tr["local_pos"]
            side = "L" if ly_c >= 0 else "R"
            txt_m = Marker()
            txt_m.header.frame_id = self.frame_id
            txt_m.header.stamp = stamp
            txt_m.ns = "debris_text"
            txt_m.id = idx + 1
            txt_m.type = Marker.TEXT_VIEW_FACING
            txt_m.action = Marker.ADD
            txt_m.pose.position = Point(cx, cy_w, cz + hz + 0.24)
            txt_m.pose.orientation.w = 1.0
            txt_m.scale.z = 0.24
            txt_m.color.r = 1.0
            txt_m.color.g = 0.92
            txt_m.color.b = 0.25
            txt_m.color.a = 1.0
            txt_m.text = f"{lx_c:.1f}m {side}{abs(ly_c):.1f}m"
            txt_m.lifetime = life
            ma.markers.append(txt_m)

        self.pub_markers.publish(ma)


if __name__ == "__main__":
    rospy.init_node("debris_detector")
    CorridorDebrisDetector()
    rospy.spin()
