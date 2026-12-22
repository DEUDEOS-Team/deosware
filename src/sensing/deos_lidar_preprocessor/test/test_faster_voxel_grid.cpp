/*
 * Copyright 2026 DEOS Autonomous Driving Team
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include "deos_lidar_preprocessor/faster_voxel_grid_core.hpp"
#include "deos_lidar_preprocessor/voxel_filter_node.hpp"

namespace {

using deos::lidar::core::FasterVoxelGridCore;
using deos::lidar::core::PointXYZI;
using deos::lidar::core::RawCloudView;
using deos::lidar::core::VoxelGridParams;

RawCloudView makeViewFromVector(const std::vector<PointXYZI> & pts) noexcept {
    return RawCloudView{
        reinterpret_cast<const std::byte *>(pts.data()),
        pts.size(),
        sizeof(PointXYZI),
        offsetof(PointXYZI, x),
        offsetof(PointXYZI, y),
        offsetof(PointXYZI, z),
        offsetof(PointXYZI, intensity)
    };
}

VoxelGridParams makeOpenParams(float leaf = 0.20f) {
    VoxelGridParams p{};
    p.leaf_size_x = leaf;
    p.leaf_size_y = leaf;
    p.leaf_size_z = leaf;
    p.enable_roi_filter = false;
    p.enable_ego_box_filter = false;
    p.min_range = 0.0f;
    p.max_range = 1000.0f;
    p.min_points_per_voxel = 1u;
    return p;
}

TEST(FasterVoxelGridCoreTest, ComputesExactArithmeticCentroidPerVoxel) {
    FasterVoxelGridCore core(1024u, makeOpenParams(1.0f));

    // Aynı [1,2) x [2,3) x [0,1) voxel'ine düşen 2 nokta + ayrı voxel'de 1 nokta
    const std::vector<PointXYZI> input{
        {1.2f, 2.2f, 0.1f, 10.0f},
        {1.8f, 2.6f, 0.5f, 30.0f},
        {5.3f, 0.4f, 0.2f, 50.0f},
    };

    std::vector<PointXYZI> out;
    const auto stats = core.filter(makeViewFromVector(input), out);

    ASSERT_EQ(stats.input_points, 3u);
    ASSERT_EQ(stats.occupied_voxels, 2u);
    ASSERT_EQ(out.size(), 2u);

    std::sort(out.begin(), out.end(), [](const PointXYZI & a, const PointXYZI & b) {
        return a.x < b.x;
    });

    EXPECT_NEAR(out[0].x, 1.5f, 1e-5f);
    EXPECT_NEAR(out[0].y, 2.4f, 1e-5f);
    EXPECT_NEAR(out[0].z, 0.3f, 1e-5f);
    EXPECT_NEAR(out[0].intensity, 20.0f, 1e-5f);

    EXPECT_NEAR(out[1].x, 5.3f, 1e-5f);
    EXPECT_NEAR(out[1].y, 0.4f, 1e-5f);
    EXPECT_NEAR(out[1].z, 0.2f, 1e-5f);
    EXPECT_NEAR(out[1].intensity, 50.0f, 1e-5f);
}

TEST(FasterVoxelGridCoreTest, UsesFloorNotTruncationAcrossZeroAxis) {
    // leaf = 0.20 m iken -0.05 m -> floor(-0.25) = -1, +0.05 m -> floor(+0.25) = 0.
    // static_cast<int> hatası yapılsaydı ikisi de 0'a düşüp tek voxel'de birleşirdi!
    FasterVoxelGridCore core(1024u, makeOpenParams(0.20f));

    const std::vector<PointXYZI> input{
        {-0.05f, 0.01f, 0.01f, 1.0f},
        {+0.05f, 0.01f, 0.01f, 2.0f},
    };

    std::vector<PointXYZI> out;
    const auto stats = core.filter(makeViewFromVector(input), out);

    EXPECT_EQ(stats.occupied_voxels, 2u);
    EXPECT_EQ(out.size(), 2u);
}

TEST(FasterVoxelGridCoreTest, RejectsNonFiniteRoiRangeAndEgoBoxPoints) {
    VoxelGridParams p{};
    p.leaf_size_x = 0.15f;
    p.leaf_size_y = 0.15f;
    p.leaf_size_z = 0.15f;
    p.enable_roi_filter = true;
    p.min_x = -10.0f;
    p.max_x = 10.0f;
    p.min_y = -10.0f;
    p.max_y = 10.0f;
    p.min_z = -2.0f;
    p.max_z = 2.0f;
    p.enable_ego_box_filter = true;
    p.ego_min_x = -1.5f;
    p.ego_max_x = 0.5f;
    p.ego_min_y = -1.0f;
    p.ego_max_y = 1.0f;
    p.ego_min_z = -1.5f;
    p.ego_max_z = 0.5f;
    p.min_range = 0.5f;
    p.max_range = 20.0f;
    p.min_points_per_voxel = 1u;

    FasterVoxelGridCore core(1024u, p);
    const float qnan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();

    const std::vector<PointXYZI> input{
        {qnan, 1.0f, 0.0f, 1.0f},   // NaN -> rejected_non_finite
        {inf, 1.0f, 0.0f, 1.0f},    // Inf -> rejected_non_finite
        {0.1f, 0.1f, 0.0f, 1.0f},   // r=0.14 < 0.5 -> rejected_roi_or_range
        {15.0f, 0.0f, 0.0f, 1.0f},  // x > max_x(10) -> rejected_roi_or_range
        {-1.0f, 0.2f, -0.5f, 1.0f}, // Ego-box içi -> rejected_ego_box
        {5.0f, 2.0f, 0.0f, 42.0f},  // Geçerli tek nokta!
    };

    std::vector<PointXYZI> out;
    const auto stats = core.filter(makeViewFromVector(input), out);

    EXPECT_EQ(stats.rejected_non_finite, 2u);
    EXPECT_EQ(stats.rejected_roi_or_range, 2u);
    EXPECT_EQ(stats.rejected_ego_box, 1u);
    ASSERT_EQ(out.size(), 1u);
    EXPECT_NEAR(out[0].x, 5.0f, 1e-5f);
    EXPECT_NEAR(out[0].intensity, 42.0f, 1e-5f);
}

TEST(FasterVoxelGridCoreTest, EnforcesMinPointsPerVoxelAndMultiFrameIsolation) {
    auto p = makeOpenParams(1.0f);
    p.min_points_per_voxel = 2u;
    FasterVoxelGridCore core(1024u, p);

    // Kare 1: 1. voxelde 2 nokta (geçer), 2. voxelde 1 nokta (elenir)
    const std::vector<PointXYZI> frame1{
        {1.1f, 1.1f, 0.1f, 10.0f},
        {1.9f, 1.9f, 0.9f, 20.0f},
        {9.5f, 9.5f, 0.5f, 99.0f},
    };
    std::vector<PointXYZI> out;
    const auto s1 = core.filter(makeViewFromVector(frame1), out);
    EXPECT_EQ(s1.occupied_voxels, 2u);
    ASSERT_EQ(out.size(), 1u);
    EXPECT_NEAR(out[0].x, 1.5f, 1e-5f);

    // Kare 2: Aynı (9.5, 9.5, 0.5) noktası tek başına yine elenmeli (Kare 1'den sızıntı YOK!)
    const std::vector<PointXYZI> frame2{
        {9.5f, 9.5f, 0.5f, 99.0f},
    };
    const auto s2 = core.filter(makeViewFromVector(frame2), out);
    EXPECT_EQ(s2.occupied_voxels, 1u);
    EXPECT_TRUE(out.empty());
}

TEST(FasterVoxelGridCoreTest, DynamicallyRehashesWithoutDroppingVoxels) {
    // Başlangıç kapasitesi 1024 (alpha=0.50 eşiği 512 voxel); 1500 benzersiz voxel ekle!
    FasterVoxelGridCore core(1024u, makeOpenParams(0.5f));
    std::vector<PointXYZI> input;
    input.reserve(1500u);
    for (int i = 0; i < 1500; ++i) {
        input.push_back(PointXYZI{static_cast<float>(i) + 0.25f, 0.25f, 0.25f, 1.0f});
    }

    std::vector<std::uint8_t> out_bytes;
    std::size_t out_count = 0u;
    const auto stats = core.filterIntoBuffer(makeViewFromVector(input), out_bytes, out_count);

    EXPECT_EQ(stats.occupied_voxels, 1500u);
    EXPECT_EQ(out_count, 1500u);
    EXPECT_EQ(out_bytes.size(), 1500u * sizeof(PointXYZI));
    EXPECT_GE(stats.rehash_count, 2u);
    EXPECT_GE(core.tableCapacity(), 4096u);
}

TEST(VoxelFilterNodeHelperTest, MakeRawCloudViewValidatesPointCloud2Fields) {
    sensor_msgs::msg::PointCloud2 msg;
    msg.width = 2u;
    msg.height = 1u;
    msg.is_bigendian = false;
    msg.point_step = static_cast<std::uint32_t>(sizeof(PointXYZI));
    msg.row_step = msg.width * msg.point_step;

    const char * names[4] = {"x", "y", "z", "intensity"};
    for (std::uint32_t i = 0; i < 4u; ++i) {
        sensor_msgs::msg::PointField f;
        f.name = names[i];
        f.offset = i * 4u;
        f.datatype = sensor_msgs::msg::PointField::FLOAT32;
        f.count = 1u;
        msg.fields.push_back(f);
    }
    msg.data.resize(msg.row_step, 0u);

    const auto view = deos::lidar::VoxelFilterNode::makeRawCloudView(msg);
    ASSERT_TRUE(view.has_value());
    EXPECT_EQ(view->point_count, 2u);
    EXPECT_EQ(view->offset_x, 0u);
    EXPECT_EQ(view->offset_y, 4u);
    EXPECT_EQ(view->offset_z, 8u);
    ASSERT_TRUE(view->offset_intensity.has_value());
    EXPECT_EQ(*view->offset_intensity, 12u);

    // Big-endian mesaj reddedilmeli
    msg.is_bigendian = true;
    EXPECT_FALSE(deos::lidar::VoxelFilterNode::makeRawCloudView(msg).has_value());
}

}  // namespace
