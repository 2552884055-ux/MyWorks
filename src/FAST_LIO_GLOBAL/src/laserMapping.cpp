// This is an advanced implementation of the algorithm described in the
// following paper:
//   J. Zhang and S. Singh. LOAM: Lidar Odometry and Mapping in Real-time.
//     Robotics: Science and Systems Conference (RSS). Berkeley, CA, July 2014.

// Modifier: Livox               dev@livoxtech.com

// Copyright 2013, Ji Zhang, Carnegie Mellon University
// Further contributions copyright (c) 2016, Southwest Research Institute
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
// 3. Neither the name of the copyright holder nor the names of its
//    contributors may be used to endorse or promote products derived from this
//    software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
#include <omp.h>
#include <mutex>
#include <math.h>
#include <thread>
#include <fstream>
#include <csignal>
#include <unistd.h>
#include <Python.h>
#include <so3_math.h>
#include <ros/ros.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <Eigen/Core>
#include "IMU_Processing.hpp"
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <visualization_msgs/Marker.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>
#include <geometry_msgs/Vector3.h>
#include <geometry_msgs/TwistWithCovarianceStamped.h>
#include <Eigen/Cholesky>
#include <livox_ros_driver2/CustomMsg.h>
#include "preprocess.h"
#include <ikd-Tree/ikd_Tree.h>

#define INIT_TIME           (0.1)
#define LASER_POINT_COV     (0.001)
#define MAXN                (720000)
#define PUBFRAME_PERIOD     (20)

/*** Time Log Variables ***/
double kdtree_incremental_time = 0.0, kdtree_search_time = 0.0, kdtree_delete_time = 0.0;
double T1[MAXN], s_plot[MAXN], s_plot2[MAXN], s_plot3[MAXN], s_plot4[MAXN], s_plot5[MAXN], s_plot6[MAXN], s_plot7[MAXN], s_plot8[MAXN], s_plot9[MAXN], s_plot10[MAXN], s_plot11[MAXN];
double match_time = 0, solve_time = 0, solve_const_H_time = 0;
int    kdtree_size_st = 0, kdtree_size_end = 0, add_point_size = 0, kdtree_delete_counter = 0;
bool   runtime_pos_log = false, pcd_save_en = false, time_sync_en = false, extrinsic_est_en = true, path_en = true;
/**************************/

float res_last[100000] = {0.0};
float DET_RANGE = 300.0f;
const float MOV_THRESHOLD = 1.5f;
double time_diff_lidar_to_imu = 0.0;

mutex mtx_buffer;
condition_variable sig_buffer;

string root_dir = ROOT_DIR;
string map_file_path, lid_topic, imu_topic;

double res_mean_last = 0.05, total_residual = 0.0;
double last_timestamp_lidar = 0, last_timestamp_imu = -1.0;
double gyr_cov = 0.1, acc_cov = 0.1, b_gyr_cov = 0.0001, b_acc_cov = 0.0001;
double filter_size_corner_min = 0, filter_size_surf_min = 0, filter_size_map_min = 0, fov_deg = 0;
double cube_len = 0, HALF_FOV_COS = 0, FOV_DEG = 0, total_distance = 0, lidar_end_time = 0, first_lidar_time = 0.0;
int    effct_feat_num = 0, time_log_counter = 0, scan_count = 0, publish_count = 0;
int    iterCount = 0, feats_down_size = 0, NUM_MAX_ITERATIONS = 0, laserCloudValidNum = 0, pcd_save_interval = -1, pcd_index = 0;
bool   point_selected_surf[100000] = {0};
bool   lidar_pushed, flg_first_scan = true, flg_exit = false, flg_EKF_inited;
bool   scan_pub_en = false, dense_pub_en = false, scan_body_pub_en = false;

bool radar_en = false;
bool radar_joint_update_en = false;
bool radar_delay_comp_en = true;
bool radar_robust_recovery_en = true;
bool radar_gain_isolation_en = true;
string radar_topic = "/reve/velocity";
string radar_frame = "mmwave_radar";
double radar_chi2_thr = 16.0;
double radar_time_tol = 0.05;
double radar_time_offset = 0.0;  // Added to the reported REVE timestamp.
double radar_covariance_scale = 1.0;
double radar_max_speed = 3.5;             // Reject unphysical multipath velocity spikes (m/s).
double radar_degen_ratio_hi = 0.35;       // Start smooth LiDAR axial degeneracy damping below l0/l1 < hi.
double radar_degen_ratio_lo = 0.15;       // Full LiDAR axial degeneracy damping below l0/l1 <= lo.
double radar_consistency_dv = 0.45;       // Max frame-to-frame radar speed jump to count as self-consistent.
int    radar_recovery_min_frames = 3;     // Consecutive self-consistent frames required to break chi2 deadlock.
vector<double> radar_extrinT, radar_extrinR;
M3D Radar_R_wrt_IMU = M3D::Identity();
V3D Radar_T_wrt_IMU = V3D::Zero();

struct RadarVelocityObservation
{
    double stamp;
    V3D velocity;
    M3D covariance;
};
struct RadarImuSample
{
    double stamp;
    V3D acc;
    V3D gyr;
};
using RadarImuWindow = vector<RadarImuSample, Eigen::aligned_allocator<RadarImuSample>>;
using RadarJacobian = Eigen::Matrix<double, 3, state_ikfom::DOF>;
using StateCovariance = Eigen::Matrix<double, state_ikfom::DOF, state_ikfom::DOF>;
using StateIncrement = Eigen::Matrix<double, state_ikfom::DOF, 1>;

struct RadarGate
{
    bool accepted = false;
    double chi2 = 0.0;
    double noise_scale = 1.0;
};
deque<RadarVelocityObservation, Eigen::aligned_allocator<RadarVelocityObservation>> radar_buffer;
deque<RadarImuSample, Eigen::aligned_allocator<RadarImuSample>> radar_imu_history;
double last_radar_stamp = 0.0;
double last_radar_fused_obs_stamp = -1.0;
V3D last_radar_obs_vel = V3D::Zero();
int radar_consistent_count = 0;
int radar_consec_reject_count = 0;
mutex mtx_radar;

vector<vector<int>>  pointSearchInd_surf; 
vector<BoxPointType> cub_needrm;
vector<PointVector>  Nearest_Points; 
vector<double>       extrinT(3, 0.0);
vector<double>       extrinR(9, 0.0);
deque<double>                     time_buffer;
deque<PointCloudXYZI::Ptr>        lidar_buffer;
deque<sensor_msgs::Imu::ConstPtr> imu_buffer;

PointCloudXYZI::Ptr featsFromMap(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_undistort(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_body(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_world(new PointCloudXYZI());
PointCloudXYZI::Ptr normvec(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr laserCloudOri(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr corr_normvect(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr _featsArray;

pcl::VoxelGrid<PointType> downSizeFilterSurf;
pcl::VoxelGrid<PointType> downSizeFilterMap;

KD_TREE<PointType> ikdtree;

V3F XAxisPoint_body(LIDAR_SP_LEN, 0.0, 0.0);
V3F XAxisPoint_world(LIDAR_SP_LEN, 0.0, 0.0);
V3D euler_cur;
V3D position_last(Zero3d);
V3D Lidar_T_wrt_IMU(Zero3d);
M3D Lidar_R_wrt_IMU(Eye3d);

/*** EKF inputs and output ***/
MeasureGroup Measures;
esekfom::esekf<state_ikfom, 12, input_ikfom> kf;
state_ikfom state_point;
vect3 pos_lid;

nav_msgs::Path path;
nav_msgs::Odometry odomAftMapped;
geometry_msgs::Quaternion geoQuat;
geometry_msgs::PoseStamped msg_body_pose;

shared_ptr<Preprocess> p_pre(new Preprocess());
shared_ptr<ImuProcess> p_imu(new ImuProcess());

void SigHandle(int sig)
{
    flg_exit = true;
    ROS_WARN("catch sig %d", sig);
    sig_buffer.notify_all();
}

//打印lio的状态
inline void dump_lio_state_to_log(FILE *fp)  
{
    V3D rot_ang(Log(state_point.rot.toRotationMatrix()));
    fprintf(fp, "%lf ", Measures.lidar_beg_time - first_lidar_time);
    fprintf(fp, "%lf %lf %lf ", rot_ang(0), rot_ang(1), rot_ang(2));                   // Angle
    fprintf(fp, "%lf %lf %lf ", state_point.pos(0), state_point.pos(1), state_point.pos(2)); // Pos  
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // omega  
    fprintf(fp, "%lf %lf %lf ", state_point.vel(0), state_point.vel(1), state_point.vel(2)); // Vel  
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // Acc  
    fprintf(fp, "%lf %lf %lf ", state_point.bg(0), state_point.bg(1), state_point.bg(2));    // Bias_g  
    fprintf(fp, "%lf %lf %lf ", state_point.ba(0), state_point.ba(1), state_point.ba(2));    // Bias_a  
    fprintf(fp, "%lf %lf %lf ", state_point.grav[0], state_point.grav[1], state_point.grav[2]); // Bias_a  
    fprintf(fp, "\r\n");  
    fflush(fp);
}

//将点从body系转移到world系，通过ikfom
void pointBodyToWorld_ikfom(PointType const * const pi, PointType * const po, state_ikfom &s)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(s.rot * (s.offset_R_L_I*p_body + s.offset_T_L_I) + s.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

//将点从body系转移到world系
void pointBodyToWorld(PointType const * const pi, PointType * const po)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

template<typename T>
void pointBodyToWorld(const Matrix<T, 3, 1> &pi, Matrix<T, 3, 1> &po)
{
    V3D p_body(pi[0], pi[1], pi[2]);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po[0] = p_global(0);
    po[1] = p_global(1);
    po[2] = p_global(2);
}

void RGBpointBodyToWorld(PointType const * const pi, PointType * const po)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

void RGBpointBodyLidarToIMU(PointType const * const pi, PointType * const po)
{
    V3D p_body_lidar(pi->x, pi->y, pi->z);
    V3D p_body_imu(state_point.offset_R_L_I*p_body_lidar + state_point.offset_T_L_I);

    po->x = p_body_imu(0);
    po->y = p_body_imu(1);
    po->z = p_body_imu(2);
    po->intensity = pi->intensity;
}

void points_cache_collect()
{
    PointVector points_history;
    ikdtree.acquire_removed_points(points_history);
    // for (int i = 0; i < points_history.size(); i++) _featsArray->push_back(points_history[i]);
}

//动态调整地图（局部地图）
BoxPointType LocalMap_Points;
bool Localmap_Initialized = false;
void lasermap_fov_segment()
{
    cub_needrm.clear();
    kdtree_delete_counter = 0;
    kdtree_delete_time = 0.0;    
    pointBodyToWorld(XAxisPoint_body, XAxisPoint_world);
    V3D pos_LiD = pos_lid;
    if (!Localmap_Initialized){
        for (int i = 0; i < 3; i++){
            LocalMap_Points.vertex_min[i] = pos_LiD(i) - cube_len / 2.0;
            LocalMap_Points.vertex_max[i] = pos_LiD(i) + cube_len / 2.0;
        }
        Localmap_Initialized = true;
        return;
    }
    float dist_to_map_edge[3][2];
    bool need_move = false;
    for (int i = 0; i < 3; i++){
        dist_to_map_edge[i][0] = fabs(pos_LiD(i) - LocalMap_Points.vertex_min[i]);
        dist_to_map_edge[i][1] = fabs(pos_LiD(i) - LocalMap_Points.vertex_max[i]);
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE || dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE) need_move = true;
    }
    if (!need_move) return;
    BoxPointType New_LocalMap_Points, tmp_boxpoints;
    New_LocalMap_Points = LocalMap_Points;
    float mov_dist = max((cube_len - 2.0 * MOV_THRESHOLD * DET_RANGE) * 0.5 * 0.9, double(DET_RANGE * (MOV_THRESHOLD -1)));
    for (int i = 0; i < 3; i++){
        tmp_boxpoints = LocalMap_Points;
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE){
            New_LocalMap_Points.vertex_max[i] -= mov_dist;
            New_LocalMap_Points.vertex_min[i] -= mov_dist;
            tmp_boxpoints.vertex_min[i] = LocalMap_Points.vertex_max[i] - mov_dist;
            cub_needrm.push_back(tmp_boxpoints);
        } else if (dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE){
            New_LocalMap_Points.vertex_max[i] += mov_dist;
            New_LocalMap_Points.vertex_min[i] += mov_dist;
            tmp_boxpoints.vertex_max[i] = LocalMap_Points.vertex_min[i] + mov_dist;
            cub_needrm.push_back(tmp_boxpoints);
        }
    }
    LocalMap_Points = New_LocalMap_Points;

    points_cache_collect();
    double delete_begin = omp_get_wtime();
    if(cub_needrm.size() > 0) kdtree_delete_counter = ikdtree.Delete_Point_Boxes(cub_needrm);
    kdtree_delete_time = omp_get_wtime() - delete_begin;
}

//除了AVIA类型之外的雷达点云回调函数，将数据引入到buffer中
//标准点云数据回调
void standard_pcl_cbk(const sensor_msgs::PointCloud2::ConstPtr &msg) 
{
    mtx_buffer.lock();  //互斥锁
    scan_count ++;
    double preprocess_start_time = omp_get_wtime();
    if (msg->header.stamp.toSec() < last_timestamp_lidar)
    {
        ROS_ERROR("lidar loop back, clear buffer");
        lidar_buffer.clear();
    }

    PointCloudXYZI::Ptr  ptr(new PointCloudXYZI());
    p_pre->process(msg, ptr);
    lidar_buffer.push_back(ptr);
    time_buffer.push_back(msg->header.stamp.toSec());
    last_timestamp_lidar = msg->header.stamp.toSec();
    s_plot11[scan_count] = omp_get_wtime() - preprocess_start_time;
    mtx_buffer.unlock();
    sig_buffer.notify_all();
}
//livox点云数据回调
double timediff_lidar_wrt_imu = 0.0;
bool   timediff_set_flg = false;
void livox_pcl_cbk(const livox_ros_driver2::CustomMsg::ConstPtr &msg) 
{
    mtx_buffer.lock();
    double preprocess_start_time = omp_get_wtime();
    scan_count ++;
    //此帧数据的时间戳比上一帧时间戳早--（报错）
    if (msg->header.stamp.toSec() < last_timestamp_lidar)
    {
        ROS_ERROR("lidar loop back, clear buffer");
        lidar_buffer.clear();
    }
    last_timestamp_lidar = msg->header.stamp.toSec();
    //如果时间同步未开启，且lidar和imu数据时间戳相差10s
    if (!time_sync_en && abs(last_timestamp_imu - last_timestamp_lidar) > 10.0 && !imu_buffer.empty() && !lidar_buffer.empty() )
    {
        printf("IMU and LiDAR not Synced, IMU time: %lf, lidar header time: %lf \n",last_timestamp_imu, last_timestamp_lidar);
    }
    //如果开启时间同步，lidar和imu数据的时间戳相差大于1s
    if (time_sync_en && !timediff_set_flg && abs(last_timestamp_lidar - last_timestamp_imu) > 1 && !imu_buffer.empty())
    {
        timediff_set_flg = true;
        timediff_lidar_wrt_imu = last_timestamp_lidar + 0.1 - last_timestamp_imu;
        printf("Self sync IMU and LiDAR, time diff is %.10lf \n", timediff_lidar_wrt_imu);
    }

    //使用pcl点云格式保存livox激光雷达格式的数据
    PointCloudXYZI::Ptr  ptr(new PointCloudXYZI());
    p_pre->process(msg, ptr);
    lidar_buffer.push_back(ptr);
    time_buffer.push_back(last_timestamp_lidar);
    //点云预处理的总时间
    s_plot11[scan_count] = omp_get_wtime() - preprocess_start_time;
    mtx_buffer.unlock();
    //唤醒所有线程
    sig_buffer.notify_all();
}

void imu_cbk(const sensor_msgs::Imu::ConstPtr &msg_in) 
{
    publish_count ++;
    // cout<<"IMU got at: "<<msg_in->header.stamp.toSec()<<endl;
    sensor_msgs::Imu::Ptr msg(new sensor_msgs::Imu(*msg_in));

    msg->header.stamp = ros::Time().fromSec(msg_in->header.stamp.toSec() - time_diff_lidar_to_imu);
    //将imu和激光点云点时间戳对齐（将imu向点云时间对齐）
    if (abs(timediff_lidar_wrt_imu) > 0.1 && time_sync_en)
    {
        msg->header.stamp = \
        ros::Time().fromSec(timediff_lidar_wrt_imu + msg_in->header.stamp.toSec());
    }

    double timestamp = msg->header.stamp.toSec();

    mtx_buffer.lock();

    if (timestamp < last_timestamp_imu)
    {
        ROS_WARN("imu loop back, clear buffer");
        imu_buffer.clear();
        std::lock_guard<mutex> lock(mtx_radar);
        radar_imu_history.clear();
    }

    last_timestamp_imu = timestamp;

    imu_buffer.push_back(msg);
    mtx_buffer.unlock();
    {
        RadarImuSample sample;
        sample.stamp = timestamp;
        sample.acc = V3D(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
        sample.gyr = V3D(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
        std::lock_guard<mutex> lock(mtx_radar);
        if (radar_imu_history.empty() || sample.stamp > radar_imu_history.back().stamp)
        {
            radar_imu_history.push_back(sample);
            while (radar_imu_history.size() > 1000) radar_imu_history.pop_front();
        }
    }
    sig_buffer.notify_all();
}

void radar_vel_cbk(const geometry_msgs::TwistWithCovarianceStamped::ConstPtr &msg)
{
    if (msg->header.stamp.isZero() || msg->header.frame_id != radar_frame)
    {
        ROS_WARN_THROTTLE(2.0, "REVE observation has an invalid stamp or frame");
        return;
    }

    RadarVelocityObservation obs;
    obs.stamp = msg->header.stamp.toSec() + radar_time_offset;
    const auto &linear = msg->twist.twist.linear;
    obs.velocity = V3D(linear.x, linear.y, linear.z);
    // REVE does not publish a mode flag. Conservatively skip exact-zero samples.
    if (!obs.velocity.allFinite() || obs.velocity.isZero(0.0)) return;

    for (int row = 0; row < 3; ++row)
        for (int col = 0; col < 3; ++col)
            obs.covariance(row, col) = msg->twist.covariance[6 * row + col];

    if (!obs.covariance.allFinite() ||
        !obs.covariance.isApprox(obs.covariance.transpose(), 1e-6)) return;
    obs.covariance = (0.5 * (obs.covariance + obs.covariance.transpose())).eval();
    obs.covariance *= radar_covariance_scale;
    if (!obs.covariance.allFinite() || Eigen::LLT<M3D>(obs.covariance).info() != Eigen::Success) return;

    std::lock_guard<mutex> lock(mtx_radar);
    if (obs.stamp <= last_radar_stamp) return;
    last_radar_stamp = obs.stamp;
    radar_buffer.push_back(obs);
    if (radar_buffer.size() > 2000) radar_buffer.pop_front();
}

//时间戳对齐（imu数据和lidar数据）
double lidar_mean_scantime = 0.0;
int    scan_num = 0;
bool sync_packages(MeasureGroup &meas)
{
    if (lidar_buffer.empty() || imu_buffer.empty()) {
        return false;
    }

    /*** push a lidar scan ***/
    //判断雷达数据是否从buff放入meas(实际用于处理的数据)，如果没有则从buff中取出数据更新测量值
    if(!lidar_pushed)
    {
        meas.lidar = lidar_buffer.front();
        meas.lidar_beg_time = time_buffer.front();
        if (meas.lidar->points.size() <= 1) // time too little
        {
            lidar_end_time = meas.lidar_beg_time + lidar_mean_scantime;
            ROS_WARN("Too few input point cloud!\n");
        }
        else if (meas.lidar->points.back().curvature / double(1000) < 0.5 * lidar_mean_scantime)
        {
            lidar_end_time = meas.lidar_beg_time + lidar_mean_scantime;
        }
        else
        {
            scan_num ++;
            lidar_end_time = meas.lidar_beg_time + meas.lidar->points.back().curvature / double(1000);
            lidar_mean_scantime += (meas.lidar->points.back().curvature / double(1000) - lidar_mean_scantime) / scan_num;
        }

        meas.lidar_end_time = lidar_end_time;

        lidar_pushed = true;
    }

    if (last_timestamp_imu < lidar_end_time)
    {
        return false;
    }

    /*** push imu data, and pop from imu buffer ***/
    double imu_time = imu_buffer.front()->header.stamp.toSec();
    meas.imu.clear();
    while ((!imu_buffer.empty()) && (imu_time < lidar_end_time))
    {
        imu_time = imu_buffer.front()->header.stamp.toSec();
        if(imu_time > lidar_end_time) break;
        meas.imu.push_back(imu_buffer.front());
        imu_buffer.pop_front();
    }

    lidar_buffer.pop_front();   //将buff中的数据弹出
    time_buffer.pop_front();
    lidar_pushed = false;   //已将buff最新的数据放入meas
    return true;
}

//点插入与降采样插入
int process_increments = 0;
void map_incremental()
{
    PointVector PointToAdd;
    PointVector PointNoNeedDownsample;
    PointToAdd.reserve(feats_down_size);
    PointNoNeedDownsample.reserve(feats_down_size);
    for (int i = 0; i < feats_down_size; i++)
    {
        /* transform to world frame */
        pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
        /* decide if need add to map */
        if (!Nearest_Points[i].empty() && flg_EKF_inited)
        {
            const PointVector &points_near = Nearest_Points[i];
            bool need_add = true;
            BoxPointType Box_of_Point;
            PointType downsample_result, mid_point; 
            mid_point.x = floor(feats_down_world->points[i].x/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.y = floor(feats_down_world->points[i].y/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.z = floor(feats_down_world->points[i].z/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            float dist  = calc_dist(feats_down_world->points[i],mid_point);
            if (fabs(points_near[0].x - mid_point.x) > 0.5 * filter_size_map_min && fabs(points_near[0].y - mid_point.y) > 0.5 * filter_size_map_min && fabs(points_near[0].z - mid_point.z) > 0.5 * filter_size_map_min){
                PointNoNeedDownsample.push_back(feats_down_world->points[i]);
                continue;
            }
            for (int readd_i = 0; readd_i < NUM_MATCH_POINTS; readd_i ++)
            {
                if (points_near.size() < NUM_MATCH_POINTS) break;
                if (calc_dist(points_near[readd_i], mid_point) < dist)
                {
                    need_add = false;
                    break;
                }
            }
            if (need_add) PointToAdd.push_back(feats_down_world->points[i]);
        }
        else
        {
            PointToAdd.push_back(feats_down_world->points[i]);
        }
    }

    double st_time = omp_get_wtime();
    add_point_size = ikdtree.Add_Points(PointToAdd, true);
    ikdtree.Add_Points(PointNoNeedDownsample, false); 
    add_point_size = PointToAdd.size() + PointNoNeedDownsample.size();
    kdtree_incremental_time = omp_get_wtime() - st_time;
}


//消息发布
PointCloudXYZI::Ptr pcl_wait_pub(new PointCloudXYZI(500000, 1));    //创建智能指针对象，构造函数初始化参数为500000容量，维度为1
PointCloudXYZI::Ptr pcl_wait_save(new PointCloudXYZI());
void publish_frame_world(const ros::Publisher & pubLaserCloudFull)
{
    if(scan_pub_en)
    {
        //判断是否需要降采样
        PointCloudXYZI::Ptr laserCloudFullRes(dense_pub_en ? feats_undistort : feats_down_body);
        //获取待转换点云的大小
        int size = laserCloudFullRes->points.size();
        PointCloudXYZI::Ptr laserCloudWorld( \
                        new PointCloudXYZI(size, 1));   //创建一个点云用于存储将要装换到世界坐标系点云

        for (int i = 0; i < size; i++)
        {
            RGBpointBodyToWorld(&laserCloudFullRes->points[i], \
                                &laserCloudWorld->points[i]);
        }

        sensor_msgs::PointCloud2 laserCloudmsg;
        pcl::toROSMsg(*laserCloudWorld, laserCloudmsg);
        laserCloudmsg.header.stamp = ros::Time().fromSec(lidar_end_time);
        laserCloudmsg.header.frame_id = "camera_init";
        pubLaserCloudFull.publish(laserCloudmsg);
        publish_count -= PUBFRAME_PERIOD;
    }

    //把结果压入pcd中
    /**************** save map ****************/
    /* 1. make sure you have enough memories
    /* 2. noted that pcd save will influence the real-time performences **/
    if (pcd_save_en)
    {
        int size = feats_undistort->points.size();
        PointCloudXYZI::Ptr laserCloudWorld( \
                        new PointCloudXYZI(size, 1));

        for (int i = 0; i < size; i++)
        {
            RGBpointBodyToWorld(&feats_undistort->points[i], \
                                &laserCloudWorld->points[i]);
        }
        *pcl_wait_save += *laserCloudWorld;     //pcl库重定向"+="，意为将将两个点云对象中的点云数据添加到一个里

        static int scan_wait_num = 0;
        scan_wait_num ++;
        if (pcl_wait_save->size() > 0 && pcd_save_interval > 0  && scan_wait_num >= pcd_save_interval)
        {
            pcd_index ++;
            string all_points_dir(string(string(ROOT_DIR) + "PCD/scans_") + to_string(pcd_index) + string(".pcd"));
            pcl::PCDWriter pcd_writer;
            cout << "current scan saved to /PCD/" << all_points_dir << endl;
            pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
            pcl_wait_save->clear();
            scan_wait_num = 0;
        }
    }
}

//把去畸变的雷达系下的点云转到imu系下
void publish_frame_body(const ros::Publisher & pubLaserCloudFull_body)
{
    int size = feats_undistort->points.size();
    PointCloudXYZI::Ptr laserCloudIMUBody(new PointCloudXYZI(size, 1));

    for (int i = 0; i < size; i++)
    {
        RGBpointBodyLidarToIMU(&feats_undistort->points[i], \
                            &laserCloudIMUBody->points[i]);
    }

    sensor_msgs::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*laserCloudIMUBody, laserCloudmsg);
    laserCloudmsg.header.stamp = ros::Time().fromSec(lidar_end_time);
    laserCloudmsg.header.frame_id = "mid360_imu";
    pubLaserCloudFull_body.publish(laserCloudmsg);
    publish_count -= PUBFRAME_PERIOD;
}

//把起作用点特征点加载到地图
void publish_effect_world(const ros::Publisher & pubLaserCloudEffect)
{
    PointCloudXYZI::Ptr laserCloudWorld( \
                    new PointCloudXYZI(effct_feat_num, 1));
    for (int i = 0; i < effct_feat_num; i++)
    {
        RGBpointBodyToWorld(&laserCloudOri->points[i], \
                            &laserCloudWorld->points[i]);
    }
    sensor_msgs::PointCloud2 laserCloudFullRes3;
    pcl::toROSMsg(*laserCloudWorld, laserCloudFullRes3);
    laserCloudFullRes3.header.stamp = ros::Time().fromSec(lidar_end_time);
    laserCloudFullRes3.header.frame_id = "camera_init";
    pubLaserCloudEffect.publish(laserCloudFullRes3);
}

//发布ikd-tree地图
void publish_map(const ros::Publisher & pubLaserCloudMap)
{
    sensor_msgs::PointCloud2 laserCloudMap;
    pcl::toROSMsg(*featsFromMap, laserCloudMap);
    laserCloudMap.header.stamp = ros::Time().fromSec(lidar_end_time);
    laserCloudMap.header.frame_id = "camera_init";
    pubLaserCloudMap.publish(laserCloudMap);
}

//设置输出的变换矩阵
template<typename T>
void set_posestamp(T & out)
{
    out.pose.position.x = state_point.pos(0);   //传入eskf求得的位置
    out.pose.position.y = state_point.pos(1);
    out.pose.position.z = state_point.pos(2);
    out.pose.orientation.x = geoQuat.x;         //传入eskf求得的姿态
    out.pose.orientation.y = geoQuat.y;
    out.pose.orientation.z = geoQuat.z;
    out.pose.orientation.w = geoQuat.w;
    
}

//发布里程计
void publish_odometry(const ros::Publisher & pubOdomAftMapped)
{
    odomAftMapped.header.frame_id = "camera_init";
    odomAftMapped.child_frame_id = "mid360_imu";
    odomAftMapped.header.stamp = ros::Time().fromSec(lidar_end_time);// ros::Time().fromSec(lidar_end_time);
    set_posestamp(odomAftMapped.pose);
#if 1   // ====== [雷达速度融合-已启用] ======
    //输出速度(世界系), 便于下游(如EGO-Planner)使用; 退化方向已被雷达校正
    odomAftMapped.twist.twist.linear.x = state_point.vel(0);
    odomAftMapped.twist.twist.linear.y = state_point.vel(1);
    odomAftMapped.twist.twist.linear.z = state_point.vel(2);
#endif  // ====== [雷达速度融合-已注释] ======
    pubOdomAftMapped.publish(odomAftMapped);
    auto P = kf.get_P();
    //pose（先位置后旋转）中数据格式和P（先旋转后位置）中不一样，需要对调
    for (int i = 0; i < 6; i ++)
    {
        int k = i < 3 ? i + 3 : i - 3;
        odomAftMapped.pose.covariance[i*6 + 0] = P(k, 3);
        odomAftMapped.pose.covariance[i*6 + 1] = P(k, 4);
        odomAftMapped.pose.covariance[i*6 + 2] = P(k, 5);
        odomAftMapped.pose.covariance[i*6 + 3] = P(k, 0);
        odomAftMapped.pose.covariance[i*6 + 4] = P(k, 1);
        odomAftMapped.pose.covariance[i*6 + 5] = P(k, 2);
    }

    static tf::TransformBroadcaster br;
    tf::Transform                   transform;
    tf::Quaternion                  q;
    transform.setOrigin(tf::Vector3(odomAftMapped.pose.pose.position.x, \
                                    odomAftMapped.pose.pose.position.y, \
                                    odomAftMapped.pose.pose.position.z));
    q.setW(odomAftMapped.pose.pose.orientation.w);
    q.setX(odomAftMapped.pose.pose.orientation.x);
    q.setY(odomAftMapped.pose.pose.orientation.y);
    q.setZ(odomAftMapped.pose.pose.orientation.z);
    transform.setRotation( q );
    br.sendTransform( tf::StampedTransform( transform, odomAftMapped.header.stamp, "camera_init", "mid360_imu" ) );
}

//每隔10秒发布一次位姿
void publish_path(const ros::Publisher pubPath)
{
    set_posestamp(msg_body_pose);
    msg_body_pose.header.stamp = ros::Time().fromSec(lidar_end_time);
    msg_body_pose.header.frame_id = "camera_init";

    /*** if path is too large, the rvis will crash ***/
    static int jjj = 0;
    jjj++;
    if (jjj % 10 == 0) 
    {
        path.poses.push_back(msg_body_pose);
        pubPath.publish(path);
    }
}


void h_share_model(state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data)
{
    double match_start = omp_get_wtime();
    laserCloudOri->clear(); 
    corr_normvect->clear(); 
    total_residual = 0.0; 

    /** closest surface search and residual computation **/
    #ifdef MP_EN
        omp_set_num_threads(MP_PROC_NUM);
        #pragma omp parallel for
    #endif
    for (int i = 0; i < feats_down_size; i++)
    {
        PointType &point_body  = feats_down_body->points[i]; 
        PointType &point_world = feats_down_world->points[i]; 

        /* transform to world frame */
        V3D p_body(point_body.x, point_body.y, point_body.z);
        V3D p_global(s.rot * (s.offset_R_L_I*p_body + s.offset_T_L_I) + s.pos);
        point_world.x = p_global(0);
        point_world.y = p_global(1);
        point_world.z = p_global(2);
        point_world.intensity = point_body.intensity;

        vector<float> pointSearchSqDis(NUM_MATCH_POINTS);

        auto &points_near = Nearest_Points[i];

        if (ekfom_data.converge)
        {
            /** Find the closest surfaces in the map **/
            ikdtree.Nearest_Search(point_world, NUM_MATCH_POINTS, points_near, pointSearchSqDis);
            point_selected_surf[i] = points_near.size() < NUM_MATCH_POINTS ? false : pointSearchSqDis[NUM_MATCH_POINTS - 1] > 5 ? false : true;
        }

        if (!point_selected_surf[i]) continue;

        VF(4) pabcd;
        point_selected_surf[i] = false;
        if (esti_plane(pabcd, points_near, 0.1f))
        {
            float pd2 = pabcd(0) * point_world.x + pabcd(1) * point_world.y + pabcd(2) * point_world.z + pabcd(3);
            float s = 1 - 0.9 * fabs(pd2) / sqrt(p_body.norm());

            if (s > 0.9)
            {
                point_selected_surf[i] = true;
                normvec->points[i].x = pabcd(0);
                normvec->points[i].y = pabcd(1);
                normvec->points[i].z = pabcd(2);
                normvec->points[i].intensity = pd2;
                res_last[i] = abs(pd2);
            }
        }
    }
    
    effct_feat_num = 0;

    for (int i = 0; i < feats_down_size; i++)
    {
        if (point_selected_surf[i])
        {
            laserCloudOri->points[effct_feat_num] = feats_down_body->points[i];
            corr_normvect->points[effct_feat_num] = normvec->points[i];
            total_residual += res_last[i];
            effct_feat_num ++;
        }
    }

    if (effct_feat_num < 1)
    {
        ekfom_data.valid = false;
        ROS_WARN("No Effective Points! \n");
        return;
    }else
    {
        ROS_DEBUG("Effective Points num: %d \n", effct_feat_num);
    }

    res_mean_last = total_residual / effct_feat_num;
    match_time  += omp_get_wtime() - match_start;
    double solve_start_  = omp_get_wtime();
    
    /*** Computation of Measuremnt Jacobian matrix H and measurents vector ***/
    ekfom_data.h_x = MatrixXd::Zero(effct_feat_num, 12); //23
    ekfom_data.h.resize(effct_feat_num);

    for (int i = 0; i < effct_feat_num; i++)
    {
        const PointType &laser_p  = laserCloudOri->points[i];
        V3D point_this_be(laser_p.x, laser_p.y, laser_p.z);
        M3D point_be_crossmat;
        point_be_crossmat << SKEW_SYM_MATRX(point_this_be);
        V3D point_this = s.offset_R_L_I * point_this_be + s.offset_T_L_I;
        M3D point_crossmat;
        point_crossmat<<SKEW_SYM_MATRX(point_this);

        /*** get the normal vector of closest surface/corner ***/
        const PointType &norm_p = corr_normvect->points[i];
        V3D norm_vec(norm_p.x, norm_p.y, norm_p.z);

        /*** calculate the Measuremnt Jacobian matrix H ***/
        V3D C(s.rot.conjugate() *norm_vec);
        V3D A(point_crossmat * C);
        if (extrinsic_est_en)
        {
            V3D B(point_be_crossmat * s.offset_R_L_I.conjugate() * C); //s.rot.conjugate()*norm_vec);
            ekfom_data.h_x.block<1, 12>(i,0) << norm_p.x, norm_p.y, norm_p.z, VEC_FROM_ARRAY(A), VEC_FROM_ARRAY(B), VEC_FROM_ARRAY(C);
        }
        else
        {
            ekfom_data.h_x.block<1, 12>(i,0) << norm_p.x, norm_p.y, norm_p.z, VEC_FROM_ARRAY(A), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
        }

        /*** Measuremnt: distance to the closest surface/corner ***/
        ekfom_data.h(i) = -norm_p.intensity;
    }

    // Degeneracy-aware LiDAR translational projection (Zhang et al. ICRA 2016):
    // When radar fusion is active and the LiDAR translational Hessian A_tt = sum(n_i n_i^T)
    // becomes geometrically degenerate along its minimum eigenvector u0 (l0 / l1 < ratio_hi),
    // smoothly attenuate the u0 component of translational Jacobians so noisy tunnel-wall
    // matches do not drag pos/vel along the unobservable tunnel axis.
    if (radar_en && radar_robust_recovery_en && effct_feat_num >= 20 && radar_degen_ratio_hi > 0.0)
    {
        M3D A_tt = M3D::Zero();
        for (int i = 0; i < effct_feat_num; i++)
        {
            const V3D n = ekfom_data.h_x.block<1, 3>(i, 0).transpose();
            A_tt.noalias() += n * n.transpose();
        }
        Eigen::SelfAdjointEigenSolver<M3D> es(A_tt);
        if (es.info() == Eigen::Success)
        {
            const double l0 = std::max(0.0, es.eigenvalues()(0));
            const double l1 = std::max(1e-6, es.eigenvalues()(1));
            const double ratio = l0 / l1;
            double alpha = 0.0;
            if (ratio < radar_degen_ratio_hi)
            {
                const double span = std::max(1e-3, radar_degen_ratio_hi - radar_degen_ratio_lo);
                alpha = std::min(1.0, std::max(0.0, (radar_degen_ratio_hi - ratio) / span));
                const V3D u0 = es.eigenvectors().col(0);
                for (int i = 0; i < effct_feat_num; i++)
                {
                    Eigen::RowVector3d n_row = ekfom_data.h_x.block<1, 3>(i, 0);
                    const double proj = n_row.dot(u0);
                    ekfom_data.h_x.block<1, 3>(i, 0) = n_row - (alpha * proj) * u0.transpose();
                }
            }
            if (ekfom_data.converge)
            {
                ROS_DEBUG("LiDAR eig: l0=%.1f l1=%.1f r01=%.3f alpha=%.2f", l0, l1, ratio, alpha);
            }
        }
    }
    solve_time += omp_get_wtime() - solve_start_;
}

//反对称矩阵
static inline M3D skew_sym(const V3D &v)
{
    M3D m;
    m <<     0, -v(2),  v(1),
          v(2),     0, -v(0),
         -v(1),  v(0),     0;
    return m;
}

static bool interp_radar_imu(
    const RadarImuWindow &hist,
    double t, V3D &acc, V3D &gyr)
{
    if (hist.empty()) return false;
    if (t <= hist.front().stamp)
    {
        if (hist.front().stamp - t > 0.025) return false;
        acc = hist.front().acc;
        gyr = hist.front().gyr;
        return true;
    }
    if (t >= hist.back().stamp)
    {
        if (t - hist.back().stamp > 0.025) return false;
        acc = hist.back().acc;
        gyr = hist.back().gyr;
        return true;
    }
    auto it = std::lower_bound(hist.begin(), hist.end(), t,
        [](const RadarImuSample &s, double stamp) { return s.stamp < stamp; });
    if (it == hist.begin())
    {
        acc = it->acc;
        gyr = it->gyr;
        return true;
    }
    const auto &s1 = *it;
    const auto &s0 = *(it - 1);
    const double span = s1.stamp - s0.stamp;
    const double alpha = (span > 1e-9) ? (t - s0.stamp) / span : 0.0;
    acc = (1.0 - alpha) * s0.acc + alpha * s1.acc;
    gyr = (1.0 - alpha) * s0.gyr + alpha * s1.gyr;
    return true;
}

// Radar velocity measurement in radar axes, including lever arm and optional IMU backward
// propagation to compensate causal REVE delay (state_time - obs.stamp).
static bool linearize_radar_velocity(
    const state_ikfom &s, const RadarVelocityObservation &obs, double state_time,
    const RadarImuWindow &imu_hist, double acc_scale, V3D &residual, RadarJacobian &H)
{
    const M3D R_L = s.rot.toRotationMatrix();
    const M3D R_RI = Radar_R_wrt_IMU.transpose();
    const double dt_total = state_time - obs.stamp;

    V3D acc_o = V3D::Zero(), gyr_o = V3D::Zero();
    if (!interp_radar_imu(imu_hist, obs.stamp, acc_o, gyr_o)) return false;

    M3D R_o = R_L;
    M3D R_delta = M3D::Identity();
    V3D v_I_o = R_L.transpose() * s.vel;
    V3D u_I = v_I_o;

    if (radar_delay_comp_en && dt_total > 1e-4)
    {
        V3D acc_L = V3D::Zero(), gyr_L = V3D::Zero();
        if (interp_radar_imu(imu_hist, state_time, acc_L, gyr_L))
        {
            RadarImuWindow knots;
            knots.reserve(imu_hist.size() + 2);
            knots.push_back(RadarImuSample{obs.stamp, acc_o, gyr_o});
            for (const auto &smp : imu_hist)
            {
                if (smp.stamp > obs.stamp + 1e-6 && smp.stamp < state_time - 1e-6)
                    knots.push_back(smp);
            }
            knots.push_back(RadarImuSample{state_time, acc_L, gyr_L});

            M3D R_cur = R_L;
            V3D dv_W = V3D::Zero();
            const V3D grav(s.grav[0], s.grav[1], s.grav[2]);

            for (int k = static_cast<int>(knots.size()) - 2; k >= 0; --k)
            {
                const double h = knots[k + 1].stamp - knots[k].stamp;
                if (h <= 0.0) continue;
                const V3D omega_m = 0.5 * (knots[k].gyr + knots[k + 1].gyr) - s.bg;
                const V3D acc_m = 0.5 * (knots[k].acc + knots[k + 1].acc) * acc_scale - s.ba;
                const M3D R_mid = R_cur * Exp(omega_m, -0.5 * h);
                R_cur = R_cur * Exp(omega_m, -h);
                dv_W += (R_mid * acc_m + grav) * h;
            }

            R_o = R_cur;
            R_delta = R_o.transpose() * R_L;
            const V3D v_W_o = s.vel - dv_W;
            v_I_o = R_o.transpose() * v_W_o;
            u_I = R_o.transpose() * (s.vel - grav * dt_total);
        }
    }

    const V3D omega_o = gyr_o - s.bg;
    residual = obs.velocity - R_RI * (v_I_o + omega_o.cross(Radar_T_wrt_IMU));
    H.setZero();
    H.block<3, 3>(0, 12) = R_RI * R_o.transpose();
    H.block<3, 3>(0, 3)  = R_RI * skew_sym(u_I) * R_delta;
    H.block<3, 3>(0, 15) = R_RI * skew_sym(Radar_T_wrt_IMU);
    return residual.allFinite() && H.allFinite();
}

static RadarGate gate_radar_velocity(const RadarVelocityObservation &obs, const V3D &residual,
                                    const M3D &S, double state_time)
{
    // Track radar self-consistency across consecutive observations to distinguish multipath
    // spikes from persistent LiDAR-degeneracy drift.
    const double obs_speed = obs.velocity.norm();
    const bool physically_plausible = std::isfinite(obs_speed) && (obs_speed <= radar_max_speed);
    if (physically_plausible && last_radar_fused_obs_stamp > 0.0 &&
        (obs.stamp - last_radar_fused_obs_stamp) <= 0.35 &&
        (obs.velocity - last_radar_obs_vel).norm() <= radar_consistency_dv)
    {
        radar_consistent_count++;
    }
    else if (physically_plausible)
    {
        radar_consistent_count = 1;
    }
    else
    {
        radar_consistent_count = 0;
    }
    last_radar_fused_obs_stamp = obs.stamp;
    last_radar_obs_vel = obs.velocity;

    if (!S.allFinite()) return {};
    const Eigen::LLT<M3D> innovation(S);
    if (innovation.info() != Eigen::Success) return {};
    const double chi2 = residual.dot(innovation.solve(residual));
    const double dt_total = state_time - obs.stamp;
    if (!physically_plausible || !std::isfinite(chi2))
    {
        radar_consec_reject_count++;
        ROS_DEBUG("REVE velocity rejected: chi2=%.2f (dt=%.3fs, speed=%.2f)", chi2, dt_total, obs_speed);
        return {};
    }
    if (chi2 > radar_chi2_thr)
    {
        radar_consec_reject_count++;
        // Case 1: Mild LiDAR-drift tug-of-war (chi2 <= 100) while radar is physically
        // plausible and mutually self-consistent (>= 2 consecutive frames). Fuse
        // immediately at full weight (no lockout, no R inflation) to cut off
        // positive-feedback axial drift snowballing in degenerate tunnels.
        if (radar_robust_recovery_en &&
            chi2 <= 100.0 &&
            radar_consistent_count >= 2)
        {
            radar_consec_reject_count = 0;
        }
        // Case 2: Severe deadlock fallback (chi2 > 100) only after >= 3 consecutive
        // self-consistent radar frames, with bounded Huber inflation (max 2.0x).
        else if (radar_robust_recovery_en &&
                 radar_consec_reject_count >= radar_recovery_min_frames &&
                 radar_consistent_count >= radar_recovery_min_frames)
        {
            const double huber_scale = std::min(2.0, std::sqrt(chi2 / radar_chi2_thr));
            return {true, chi2, huber_scale};
        }
        else
        {
            ROS_DEBUG("REVE velocity rejected: chi2=%.2f (dt=%.3fs)", chi2, dt_total);
            return {};
        }
    }
    else
    {
        radar_consec_reject_count = 0;
    }
    return {true, chi2, 1.0};
}

static bool apply_radar_correction(const RadarJacobian &H, const V3D &residual,
                                   const M3D &noise, StateCovariance &P, StateIncrement &increment)
{
    const Eigen::Matrix<double, state_ikfom::DOF, 3> PHt = P * H.transpose();
    const Eigen::LLT<M3D> innovation(H * PHt + noise);
    if (innovation.info() != Eigen::Success) return false;

    // Schmidt-Kalman isolation: let radar velocity update pos (0..2), rot (3..5), vel (12..14),
    // while preventing LiDAR-vs-radar conflict during tunnel degeneracy from corrupting
    // LiDAR extrinsics (6..11), IMU biases (15..20), or gravity (21..22).
    Eigen::Matrix<double, state_ikfom::DOF, 3> K = innovation.solve(PHt.transpose()).transpose();
    if (radar_gain_isolation_en)
    {
        K.middleRows(6, 6).setZero();
        K.middleRows(15, 8).setZero();
    }

    const StateIncrement dx = K * residual;
    const StateCovariance A = StateCovariance::Identity() - K * H;
    const StateCovariance posterior = A * P * A.transpose() + K * noise * K.transpose();
    if (!dx.allFinite() || !posterior.allFinite()) return false;
    increment += dx;
    P = 0.5 * (posterior + posterior.transpose());
    return true;
}

static void log_radar_acceptance(const RadarGate &gate, double dt)
{
    if (gate.noise_scale > 1.0)
        ROS_DEBUG("REVE velocity accepted: chi2=%.2f (dt=%.3fs, huber_recovery)", gate.chi2, dt);
    else if (gate.chi2 > radar_chi2_thr)
        ROS_DEBUG("REVE velocity accepted: chi2=%.2f (dt=%.3fs, consistency_recovery)", gate.chi2, dt);
    else
        ROS_DEBUG("REVE velocity accepted: chi2=%.2f (dt=%.3fs)", gate.chi2, dt);
}

static void fuse_radar_velocity(const RadarVelocityObservation &obs, double state_time,
                                const RadarImuWindow &imu_hist, double acc_scale)
{
    state_ikfom s = kf.get_x();
    StateCovariance P = kf.get_P();
    RadarJacobian H;
    V3D residual;
    if (!linearize_radar_velocity(s, obs, state_time, imu_hist, acc_scale, residual, H)) return;
    const RadarGate gate = gate_radar_velocity(obs, residual, H * P * H.transpose() + obs.covariance,
                                              state_time);
    if (!gate.accepted) return;
    StateIncrement dx = StateIncrement::Zero();
    if (!apply_radar_correction(H, residual, gate.noise_scale * obs.covariance, P, dx)) return;
    s.boxplus(dx);
    kf.change_x(s);
    kf.change_P(P);
    log_radar_acceptance(gate, state_time - obs.stamp);
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "laserMapping");
    ros::NodeHandle nh;

    nh.param<bool>("publish/path_en",path_en, true);
    nh.param<bool>("publish/scan_publish_en",scan_pub_en, true);
    nh.param<bool>("publish/dense_publish_en",dense_pub_en, true);
    nh.param<bool>("publish/scan_bodyframe_pub_en",scan_body_pub_en, true);
    nh.param<int>("max_iteration",NUM_MAX_ITERATIONS,4);    //卡尔曼滤波最大迭代次数
    nh.param<string>("map_file_path",map_file_path,"");     //地图保存路径
    nh.param<string>("common/lid_topic",lid_topic,"/livox/lidar");  //雷达点云topic名称
    nh.param<string>("common/imu_topic", imu_topic,"/livox/imu");   //imu topic名称
    nh.param<bool>("common/time_sync_en", time_sync_en, false);     //时间同步使能（如果无外部同步，就要开启）
    nh.param<double>("common/time_offset_lidar_to_imu", time_diff_lidar_to_imu, 0.0);
    //voxelgrid降采样时的体素大小
    nh.param<double>("filter_size_corner",filter_size_corner_min,0.5);
    nh.param<double>("filter_size_surf",filter_size_surf_min,0.5);
    nh.param<double>("filter_size_map",filter_size_map_min,0.5);

    nh.param<double>("cube_side_length",cube_len,200);      //地图局部区域的长度
    //雷达硬件参数
    nh.param<float>("mapping/det_range",DET_RANGE,300.f);   //激光雷达的最大探测范围
    nh.param<double>("mapping/fov_degree",fov_deg,180);     //激光雷达的视场角   
    nh.param<double>("mapping/gyr_cov",gyr_cov,0.1);        //IMU陀螺仪的协方差
    nh.param<double>("mapping/acc_cov",acc_cov,0.1);        //imu加速度协方差
    nh.param<double>("mapping/b_gyr_cov",b_gyr_cov,0.0001); //偏置协方差
    nh.param<double>("mapping/b_acc_cov",b_acc_cov,0.0001);
    nh.param<double>("preprocess/blind", p_pre->blind, 0.01);   //最小距离阈值（雷达死角）
    nh.param<int>("preprocess/lidar_type", p_pre->lidar_type, AVIA);    
    nh.param<int>("preprocess/scan_line", p_pre->N_SCANS, 16);  //雷达线数
    nh.param<int>("preprocess/timestamp_unit", p_pre->time_unit, US);
    nh.param<int>("preprocess/scan_rate", p_pre->SCAN_RATE, 10);

    nh.param<int>("point_filter_num", p_pre->point_filter_num, 2);  //采样间隔（每隔point_filter_num取1个点）
    nh.param<bool>("feature_extract_enable", p_pre->feature_enabled, false);    //特征点提取使能（lio2默认不开）
    nh.param<bool>("runtime_pos_log_enable", runtime_pos_log, 0);   //log调试信息输出使能
    nh.param<bool>("mapping/extrinsic_est_en", extrinsic_est_en, true); //是否将点云地图保存到pcd文件
    nh.param<bool>("pcd_save/pcd_save_en", pcd_save_en, false); //雷达相对于imu的外参T
    nh.param<int>("pcd_save/interval", pcd_save_interval, -1);  //雷达相对于imu的外参R
    nh.param<vector<double>>("mapping/extrinsic_T", extrinT, vector<double>());
    nh.param<vector<double>>("mapping/extrinsic_R", extrinR, vector<double>());
    nh.param<bool>("radar/radar_en", radar_en, false);
    nh.param<bool>("radar/delay_comp_en", radar_delay_comp_en, true);
    nh.param<bool>("radar/joint_update_en", radar_joint_update_en, false);
    nh.param<bool>("radar/robust_recovery_en", radar_robust_recovery_en, true);
    nh.param<bool>("radar/gain_isolation_en", radar_gain_isolation_en, true);
    nh.param<string>("radar/radar_topic", radar_topic, "/reve/velocity");
    nh.param<string>("radar/frame_id", radar_frame, "mmwave_radar");
    nh.param<double>("radar/chi2_thr", radar_chi2_thr, 16.0);
    nh.param<double>("radar/max_speed", radar_max_speed, 3.5);
    nh.param<double>("radar/degen_ratio_hi", radar_degen_ratio_hi, 0.35);
    nh.param<double>("radar/degen_ratio_lo", radar_degen_ratio_lo, 0.15);
    nh.param<double>("radar/consistency_dv", radar_consistency_dv, 0.45);
    nh.param<int>("radar/recovery_min_frames", radar_recovery_min_frames, 3);
    nh.param<double>("radar/time_tol", radar_time_tol, 0.05);
    nh.param<double>("radar/time_offset", radar_time_offset, 0.0);
    nh.param<double>("radar/covariance_scale", radar_covariance_scale, 1.0);
    nh.getParam("radar/extrinsic_T", radar_extrinT);
    nh.getParam("radar/extrinsic_R", radar_extrinR);
    cout<<"p_pre->lidar_type "<<p_pre->lidar_type<<endl;
    
    path.header.stamp    = ros::Time::now();
    path.header.frame_id ="camera_init";

    /*** variables definition ***/
    /** 变量定义 
     * * effect_feat_num （后面的代码中没有用到该变量） * frame_num 雷达总帧数 
     * * deltaT （后面的代码中没有用到该变量） * deltaR （后面的代码中没有用到该变量） 
     * * aver_time_consu 每帧平均的处理总时间 * aver_time_icp 每帧中icp的平均时间 
     * * aver_time_match 每帧中匹配的平均时间 * aver_time_incre 每帧中ikd-tree增量处理的平均时间 
     * * aver_time_solve 每帧中计算的平均时间 * aver_time_const_H_time 每帧中计算的平均时间（当H恒定时） 
     * * flg_EKF_converged （后面的代码中没有用到该变量） * EKF_stop_flg （后面的代码中没有用到该变量） 
     * * FOV_DEG （后面的代码中没有用到该变量） * HALF_FOV_COS （后面的代码中没有用到该变量） * _featsArray （后面的代码中没有用到该变量） */
    int effect_feat_num = 0, frame_num = 0; //
    double deltaT, deltaR, aver_time_consu = 0, aver_time_icp = 0, aver_time_match = 0, aver_time_incre = 0, aver_time_solve = 0, aver_time_const_H_time = 0;
    bool flg_EKF_converged, EKF_stop_flg = 0;
    
    FOV_DEG = (fov_deg + 10.0) > 179.9 ? 179.9 : (fov_deg + 10.0);
    HALF_FOV_COS = cos((FOV_DEG) * 0.5 * PI_M / 180.0);

    _featsArray.reset(new PointCloudXYZI());

    memset(point_selected_surf, true, sizeof(point_selected_surf)); //将其中所有元素设置为ture（用于选择平面点）
    memset(res_last, -1000.0f, sizeof(res_last));       //用于平面拟合
    downSizeFilterSurf.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);   //voxelgrid滤波器参数
    downSizeFilterMap.setLeafSize(filter_size_map_min, filter_size_map_min, filter_size_map_min);
    memset(point_selected_surf, true, sizeof(point_selected_surf));
    memset(res_last, -1000.0f, sizeof(res_last));

    Lidar_T_wrt_IMU<<VEC_FROM_ARRAY(extrinT);
    Lidar_R_wrt_IMU<<MAT_FROM_ARRAY(extrinR);
    if (radar_en)
    {
        if (radar_extrinT.size() != 3 || radar_extrinR.size() != 9)
        {
            ROS_FATAL("REVE fusion requires calibrated radar/extrinsic_T and radar/extrinsic_R");
            return 1;
        }
        Radar_T_wrt_IMU << VEC_FROM_ARRAY(radar_extrinT);
        Radar_R_wrt_IMU << MAT_FROM_ARRAY(radar_extrinR);
        if (!Radar_T_wrt_IMU.allFinite() || !Radar_R_wrt_IMU.allFinite() ||
            !(Radar_R_wrt_IMU.transpose() * Radar_R_wrt_IMU).isApprox(M3D::Identity(), 1e-5) ||
            std::abs(Radar_R_wrt_IMU.determinant() - 1.0) > 1e-5 ||
            !std::isfinite(radar_time_offset) || !std::isfinite(radar_time_tol) || radar_time_tol <= 0.0 ||
            !std::isfinite(radar_covariance_scale) || radar_covariance_scale <= 0.0 ||
            !std::isfinite(radar_chi2_thr) || radar_chi2_thr <= 0.0)
        {
            ROS_FATAL("Invalid REVE extrinsics, timing or noise parameters");
            return 1;
        }
        ROS_INFO_STREAM("REVE velocity fusion enabled on " << radar_topic
                        << " (IMU delay_comp_en=" << (radar_delay_comp_en ? "true" : "false") << ")");
    }
    //设置IMU的参数，对p_imu初始化（p_imu为ImuProcess的智能指针）
    p_imu->set_extrinsic(Lidar_T_wrt_IMU, Lidar_R_wrt_IMU);
    p_imu->set_gyr_cov(V3D(gyr_cov, gyr_cov, gyr_cov));
    p_imu->set_acc_cov(V3D(acc_cov, acc_cov, acc_cov));
    p_imu->set_gyr_bias_cov(V3D(b_gyr_cov, b_gyr_cov, b_gyr_cov));
    p_imu->set_acc_bias_cov(V3D(b_acc_cov, b_acc_cov, b_acc_cov));

    double epsi[23] = {0.001};
    fill(epsi, epsi+23, 0.001); //从epsi到epsi+22都填充为0.001
    kf.init_dyn_share(get_f, df_dx, df_dw, h_share_model, NUM_MAX_ITERATIONS, epsi);    //传入不同函数用于初始化

    /*** debug record ***/
    FILE *fp;
    string pos_log_dir = root_dir + "/Log/pos_log.txt";
    fp = fopen(pos_log_dir.c_str(),"w");

    ofstream fout_pre, fout_out, fout_dbg;
    fout_pre.open(DEBUG_FILE_DIR("mat_pre.txt"),ios::out);
    fout_out.open(DEBUG_FILE_DIR("mat_out.txt"),ios::out);
    fout_dbg.open(DEBUG_FILE_DIR("dbg.txt"),ios::out);
    if (fout_pre && fout_out)
        cout << "~~~~"<<ROOT_DIR<<" file opened" << endl;
    else
        cout << "~~~~"<<ROOT_DIR<<" doesn't exist" << endl;

    /*** ROS subscribe initialization ***/
    ros::Subscriber sub_pcl = p_pre->lidar_type == AVIA ? \
        nh.subscribe(lid_topic, 200000, livox_pcl_cbk) : \
        nh.subscribe(lid_topic, 200000, standard_pcl_cbk);
    ros::Subscriber sub_imu = nh.subscribe(imu_topic, 200000, imu_cbk);
    ros::Subscriber sub_radar;
    if (radar_en) sub_radar = nh.subscribe(radar_topic, 2000, radar_vel_cbk);
    ros::Publisher pubLaserCloudFull = nh.advertise<sensor_msgs::PointCloud2>
            ("/cloud_registered", 100000);
    ros::Publisher pubLaserCloudFull_body = nh.advertise<sensor_msgs::PointCloud2>
            ("/cloud_registered_body", 100000);
    ros::Publisher pubLaserCloudEffect = nh.advertise<sensor_msgs::PointCloud2>
            ("/cloud_effected", 100000);
    ros::Publisher pubLaserCloudMap = nh.advertise<sensor_msgs::PointCloud2>
            ("/Laser_map", 100000);
    ros::Publisher pubOdomAftMapped = nh.advertise<nav_msgs::Odometry> 
            ("/Odometry", 100000);
    ros::Publisher pubPath          = nh.advertise<nav_msgs::Path> 
            ("/path", 100000);
//------------------------------------------------------------------------------------------------------
    signal(SIGINT, SigHandle);  //中断处理函数（如果有中断信号，则执行SigHandle函数）
    string offline_bag_path;
    nh.param<string>("offline_bag_path", offline_bag_path, "");

    auto process_one_measure = [&]() {
            if (flg_first_scan)
            {
                first_lidar_time = Measures.lidar_beg_time;
                p_imu->first_lidar_time = first_lidar_time;
                flg_first_scan = false;
                return;
            }

            double t0,t1,t2,t3,t4,t5,match_start, solve_start, svd_time;

            match_time = 0;
            kdtree_search_time = 0.0;
            solve_time = 0;
            solve_const_H_time = 0;
            svd_time   = 0;
            t0 = omp_get_wtime();

            p_imu->Process(Measures, kf, feats_undistort);
            state_point = kf.get_x();
            pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I;

            if (feats_undistort->empty() || (feats_undistort == NULL))
            {
                ROS_WARN("No point, skip this scan!\n");
                return;
            }

            flg_EKF_inited = (Measures.lidar_beg_time - first_lidar_time) < INIT_TIME ? \
                            false : true;
            /*** Segment the map in lidar FOV ***/
            lasermap_fov_segment();     //在拿到eskf前馈结果后，动态调整局部地图

            /*** downsample the feature points in a scan ***/
            downSizeFilterSurf.setInputCloud(feats_undistort);  //获得去畸变点点云数据
            downSizeFilterSurf.filter(*feats_down_body);        //滤波降采样后的点云数据
            t1 = omp_get_wtime();   //记录时间
            feats_down_size = feats_down_body->points.size();   //记录滤波后的点云数量
            /*** initialize the map kdtree ***/
            if(ikdtree.Root_Node == nullptr)
            {
                if(feats_down_size > 5)
                {
                    ikdtree.set_downsample_param(filter_size_map_min);
                    feats_down_world->resize(feats_down_size);
                    for(int i = 0; i < feats_down_size; i++)
                    {
                        pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
                    }
                    ikdtree.Build(feats_down_world->points);
                }
                return;
            }
            int featsFromMapNum = ikdtree.validnum();
            kdtree_size_st = ikdtree.size();
            
            // cout<<"[ mapping ]: In num: "<<feats_undistort->points.size()<<" downsamp "<<feats_down_size<<" Map num: "<<featsFromMapNum<<"effect num:"<<effct_feat_num<<endl;

            /*** ICP and iterated Kalman filter update ***/
            if (feats_down_size < 5)
            {
                ROS_WARN("No point, skip this scan!\n");
                return;
            }
            
            normvec->resize(feats_down_size);
            feats_down_world->resize(feats_down_size);

            V3D ext_euler = SO3ToEuler(state_point.offset_R_L_I);
            fout_pre<<setw(20)<<Measures.lidar_beg_time - first_lidar_time<<" "<<euler_cur.transpose()<<" "<< state_point.pos.transpose()<<" "<<ext_euler.transpose() << " "<<state_point.offset_T_L_I.transpose()<< " " << state_point.vel.transpose() \
            <<" "<<state_point.bg.transpose()<<" "<<state_point.ba.transpose()<<" "<<state_point.grav<< endl;

            if(0) // If you need to see map point, change to "if(1)"
            {
                PointVector ().swap(ikdtree.PCL_Storage);
                ikdtree.flatten(ikdtree.Root_Node, ikdtree.PCL_Storage, NOT_RECORD);
                featsFromMap->clear();
                featsFromMap->points = ikdtree.PCL_Storage;
            }

            pointSearchInd_surf.resize(feats_down_size);
            Nearest_Points.resize(feats_down_size);
            int  rematch_num = 0;
            bool nearest_search_en = true; //

            t2 = omp_get_wtime();
            
            /*** iterated state estimation ***/
            double t_update_start = omp_get_wtime();
            double solve_H_time = 0;
            RadarVelocityObservation obs;
            bool got = false;
            RadarImuWindow imu_window;
            if (radar_en && !Measures.imu.empty())
            {
                std::lock_guard<mutex> lock(mtx_radar);
                // Apply only the newest causal observation within the scan-end tolerance.
                while (!radar_buffer.empty() && radar_buffer.front().stamp <= lidar_end_time)
                {
                    obs = radar_buffer.front();
                    radar_buffer.pop_front();
                    got = true;
                }
                if (got && lidar_end_time - obs.stamp <= radar_time_tol)
                {
                    for (const auto &smp : radar_imu_history)
                    {
                        if (smp.stamp >= obs.stamp - 0.03 && smp.stamp <= lidar_end_time + 0.03)
                            imu_window.push_back(smp);
                    }
                }
            }

            const double acc_scale = p_imu->get_acc_scale();
            if (radar_joint_update_en && !imu_window.empty())
            {
                RadarGate gate;
                bool gated = false;
                bool applied = false;
                kf.update_iterated_dyn_share_modified(
                    LASER_POINT_COV, solve_H_time,
                    [&](const state_ikfom &s, StateCovariance &P, StateIncrement &dx) {
                        if (gated && !gate.accepted) return false;
                        RadarJacobian H;
                        V3D residual;
                        if (!linearize_radar_velocity(s, obs, lidar_end_time, imu_window, acc_scale,
                                                      residual, H)) return false;

                        // Block elimination of the stacked linearized system. Condition the
                        // radar innovation on the LiDAR increment and share the same iterate.
                        residual -= H * dx;
                        if (!gated)
                        {
                            gate = gate_radar_velocity(obs, residual,
                                                      H * P * H.transpose() + obs.covariance,
                                                      lidar_end_time);
                            gated = true;
                        }
                        if (!gate.accepted) return false;
                        const bool corrected = apply_radar_correction(H, residual,
                                                                      gate.noise_scale * obs.covariance,
                                                                      P, dx);
                        applied |= corrected;
                        return corrected;
                    });
                if (applied)
                    log_radar_acceptance(gate, lidar_end_time - obs.stamp);
                else if (!gated)
                    fuse_radar_velocity(obs, lidar_end_time, imu_window, acc_scale);
            }
            else
            {
                kf.update_iterated_dyn_share_modified(LASER_POINT_COV, solve_H_time);
                if (!imu_window.empty())
                    fuse_radar_velocity(obs, lidar_end_time, imu_window, acc_scale);
            }

            state_point = kf.get_x();
            euler_cur = SO3ToEuler(state_point.rot);
            pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I;
            geoQuat.x = state_point.rot.coeffs()[0];
            geoQuat.y = state_point.rot.coeffs()[1];
            geoQuat.z = state_point.rot.coeffs()[2];
            geoQuat.w = state_point.rot.coeffs()[3];

            double t_update_end = omp_get_wtime();

            /******* Publish odometry *******/
            publish_odometry(pubOdomAftMapped);

            /*** add the feature points to map kdtree ***/
            t3 = omp_get_wtime();
            map_incremental();
            t5 = omp_get_wtime();
            
            /******* Publish points *******/
            if (path_en)                         publish_path(pubPath);
            if (scan_pub_en || pcd_save_en)      publish_frame_world(pubLaserCloudFull);
            if (scan_pub_en && scan_body_pub_en) publish_frame_body(pubLaserCloudFull_body);
            // publish_effect_world(pubLaserCloudEffect);
            // publish_map(pubLaserCloudMap);

            /*** Debug variables ***/
            if (runtime_pos_log)
            {
                frame_num ++;
                kdtree_size_end = ikdtree.size();
                aver_time_consu = aver_time_consu * (frame_num - 1) / frame_num + (t5 - t0) / frame_num;
                aver_time_icp = aver_time_icp * (frame_num - 1)/frame_num + (t_update_end - t_update_start) / frame_num;
                aver_time_match = aver_time_match * (frame_num - 1)/frame_num + (match_time)/frame_num;
                aver_time_incre = aver_time_incre * (frame_num - 1)/frame_num + (kdtree_incremental_time)/frame_num;
                aver_time_solve = aver_time_solve * (frame_num - 1)/frame_num + (solve_time + solve_H_time)/frame_num;
                aver_time_const_H_time = aver_time_const_H_time * (frame_num - 1)/frame_num + solve_time / frame_num;
                T1[time_log_counter] = Measures.lidar_beg_time;
                s_plot[time_log_counter] = t5 - t0;
                s_plot2[time_log_counter] = feats_undistort->points.size();
                s_plot3[time_log_counter] = kdtree_incremental_time;
                s_plot4[time_log_counter] = kdtree_search_time;
                s_plot5[time_log_counter] = kdtree_delete_counter;
                s_plot6[time_log_counter] = kdtree_delete_time;
                s_plot7[time_log_counter] = kdtree_size_st;
                s_plot8[time_log_counter] = kdtree_size_end;
                s_plot9[time_log_counter] = aver_time_consu;
                s_plot10[time_log_counter] = add_point_size;
                time_log_counter ++;
                printf("[ mapping ]: time: IMU + Map + Input Downsample: %0.6f ave match: %0.6f ave solve: %0.6f  ave ICP: %0.6f  map incre: %0.6f ave total: %0.6f icp: %0.6f construct H: %0.6f \n",t1-t0,aver_time_match,aver_time_solve,t3-t1,t5-t3,aver_time_consu,aver_time_icp, aver_time_const_H_time);
                ext_euler = SO3ToEuler(state_point.offset_R_L_I);
                fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << state_point.pos.transpose()<< " " << ext_euler.transpose() << " "<<state_point.offset_T_L_I.transpose()<<" "<< state_point.vel.transpose() \
                <<" "<<state_point.bg.transpose()<<" "<<state_point.ba.transpose()<<" "<<state_point.grav<<" "<<feats_undistort->points.size()<<endl;
                dump_lio_state_to_log(fp);
            }
    };

    if (!offline_bag_path.empty())
    {
        ROS_INFO("[Offline Deterministic Mode] Reading bag synchronously: %s", offline_bag_path.c_str());
        rosbag::Bag bag;
        bag.open(offline_bag_path, rosbag::bagmode::Read);
        std::vector<std::string> topics = {lid_topic, imu_topic};
        if (radar_en) topics.push_back(radar_topic);
        rosbag::View view(bag, rosbag::TopicQuery(topics));
        for (const rosbag::MessageInstance &m : view)
        {
            if (flg_exit || !ros::ok()) break;
            const std::string &tp = m.getTopic();
            if (tp == lid_topic)
            {
                if (p_pre->lidar_type == AVIA)
                {
                    auto msg = m.instantiate<livox_ros_driver2::CustomMsg>();
                    if (msg) livox_pcl_cbk(msg);
                }
                else
                {
                    auto msg = m.instantiate<sensor_msgs::PointCloud2>();
                    if (msg) standard_pcl_cbk(msg);
                }
            }
            else if (tp == imu_topic)
            {
                auto msg = m.instantiate<sensor_msgs::Imu>();
                if (msg) imu_cbk(msg);
            }
            else if (radar_en && tp == radar_topic)
            {
                auto msg = m.instantiate<geometry_msgs::TwistWithCovarianceStamped>();
                if (msg) radar_vel_cbk(msg);
            }
            while (!flg_exit && sync_packages(Measures))
            {
                process_one_measure();
            }
        }
        bag.close();
        ROS_INFO("[Offline Deterministic Mode] Finished bag playback.");
    }
    else
    {
        ros::Rate rate(5000);       //ROS主循环速率5000hz
        bool status = ros::ok();
        while (status)
        {
            if (flg_exit) break;
            ros::spinOnce();
            if (sync_packages(Measures))
            {
                process_one_measure();
            }
            status = ros::ok();
            rate.sleep();
        }
    }

    /**************** save map ****************/
    /* 1. make sure you have enough memories
    /* 2. pcd save will largely influence the real-time performences **/
    if (pcl_wait_save->size() > 0 && pcd_save_en)
    {
        string file_name = string("scans.pcd");
        string all_points_dir(string(string(ROOT_DIR) + "PCD/") + file_name);
        pcl::PCDWriter pcd_writer;
        cout << "current scan saved to /PCD/" << file_name<<endl;
        pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
    }

    fout_out.close();
    fout_pre.close();

    if (runtime_pos_log)
    {
        vector<double> t, s_vec, s_vec2, s_vec3, s_vec4, s_vec5, s_vec6, s_vec7;    
        FILE *fp2;
        string log_dir = root_dir + "/Log/fast_lio_time_log.csv";
        fp2 = fopen(log_dir.c_str(),"w");
        fprintf(fp2,"time_stamp, total time, scan point size, incremental time, search time, delete size, delete time, tree size st, tree size end, add point size, preprocess time\n");
        for (int i = 0;i<time_log_counter; i++){
            fprintf(fp2,"%0.8f,%0.8f,%d,%0.8f,%0.8f,%d,%0.8f,%d,%d,%d,%0.8f\n",T1[i],s_plot[i],int(s_plot2[i]),s_plot3[i],s_plot4[i],int(s_plot5[i]),s_plot6[i],int(s_plot7[i]),int(s_plot8[i]), int(s_plot10[i]), s_plot11[i]);
            t.push_back(T1[i]);
            s_vec.push_back(s_plot9[i]);
            s_vec2.push_back(s_plot3[i] + s_plot6[i]);
            s_vec3.push_back(s_plot4[i]);
            s_vec5.push_back(s_plot[i]);
        }
        fclose(fp2);
    }

    return 0;
}
