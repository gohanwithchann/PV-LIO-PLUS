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

/*
 * PV-LIO-PLUS modifications retain the LOAM/Livox BSD-3-Clause notice above.
 * Local changes include MapManager dispatch, selectable local-map backends,
 * backend-specific residual construction, and result-file naming.
 * Modified: 2026-08-09; license notice updated: 2026-08-16.
 * See LICENSE and THIRD_PARTY_NOTICES.md.
 */

/**
 * @file mapping_geometry.cpp
 * @brief 扫描坐标转换及地图点协方差传播。
 */

#include "mapping.hpp"

#include <algorithm>
#include <cstddef>

#include "map_manager/map_types.h"

namespace pv_lio_plus
{
/** @brief 把 LiDAR 系扫描变换到世界系，保留强度。 */
void Mapping::transformLidar2World(const state_ikfom& state_point_, const PointCloudXYZI::Ptr& input_cloud,
                                   PointCloudXYZI::Ptr& trans_cloud) const
{
    trans_cloud->clear();
    trans_cloud->reserve(input_cloud->size());
    for (std::size_t i = 0; i < input_cloud->size(); ++i)
    {
        pcl::PointXYZINormal p_c = input_cloud->points[i];
        Eigen::Vector3d p_lidar(p_c.x, p_c.y, p_c.z);
        Eigen::Vector3d p_world =
            state_point_.rot * (state_point_.offset_R_L_I * p_lidar + state_point_.offset_T_L_I) + state_point_.pos;

        PointType pi;
        pi.x         = p_world(0);
        pi.y         = p_world(1);
        pi.z         = p_world(2);
        pi.intensity = p_c.intensity;
        trans_cloud->points.push_back(pi);
    }
}

/** @brief 用当前外参和位姿协方差传播 LiDAR 系点协方差。 */
M3D Mapping::transformLidarCovToWorld(Eigen::Vector3d& p_lidar, const esekfom::esekf<state_ikfom, 12, input_ikfom>& kf_,
                                      const Eigen::Matrix3d& COV_lidar) const
{
    M3D point_crossmat;
    point_crossmat << SKEW_SYM_MATRX(p_lidar);
    auto state = kf_.get_x();

    // lidar到body的方差传播
    // 注意外参的var是先rot 后pos
    M3D il_rot_var = kf_.get_P().block<3, 3>(6, 6);
    M3D il_t_var   = kf_.get_P().block<3, 3>(9, 9);

    M3D COV_body = state.offset_R_L_I * COV_lidar * state.offset_R_L_I.conjugate() +
                   state.offset_R_L_I * (-point_crossmat) * il_rot_var * (-point_crossmat).transpose() *
                       state.offset_R_L_I.conjugate() +
                   il_t_var;

    // body的坐标
    V3D p_body = state.offset_R_L_I * p_lidar + state.offset_T_L_I;

    // body到world的方差传播
    // 注意pose的var是先pos 后rot
    point_crossmat << SKEW_SYM_MATRX(p_body);
    M3D rot_var = kf_.get_P().block<3, 3>(3, 3);
    M3D t_var   = kf_.get_P().block<3, 3>(0, 0);

    // Eq. (3)
    M3D COV_world = state.rot * COV_body * state.rot.conjugate() +
                    state.rot * (-point_crossmat) * rot_var * (-point_crossmat).transpose() * state.rot.conjugate() +
                    t_var;

    return COV_world;
    // Voxel map 真实实现
    //    M3D cov_world = R_body * COV_lidar * R_body.conjugate() +
    //          (-point_crossmat) * rot_var * (-point_crossmat).transpose() + t_var;
}

/** @brief 按两份扫描的相同索引生成地图点，并传播可用的点协方差。 */
std::vector<MapPoint, Eigen::aligned_allocator<MapPoint>> Mapping::make_manager_points(
    const PointCloudXYZI::Ptr& points_lidar, const PointCloudXYZI::Ptr& points_world,
    const std::vector<M3D>& cov_lidar) const
{
    const std::size_t point_count = std::min(points_lidar->size(), points_world->size());
    pv_lio_plus::MapPointList result;
    result.reserve(point_count);
    for (std::size_t i = 0; i < point_count; ++i)
    {
        pv_lio_plus::MapPoint point;
        point.point_lidar << points_lidar->points[i].x, points_lidar->points[i].y, points_lidar->points[i].z;
        point.point_world << points_world->points[i].x, points_world->points[i].y, points_world->points[i].z;
        if (i < cov_lidar.size())
        {
            point.cov_lidar = cov_lidar[i];
            V3D lidar_point = point.point_lidar;
            point.cov_world = transformLidarCovToWorld(lidar_point, kf_, point.cov_lidar);
        }
        result.emplace_back(point);
    }
    return result;
}

}  // namespace pv_lio_plus
