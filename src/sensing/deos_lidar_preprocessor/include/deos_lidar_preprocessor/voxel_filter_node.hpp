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

/**
 * @file voxel_filter_node.hpp
 * @brief Autoware `FasterVoxelGridDownsampleFilter` bileşen mimarisiyle uyumlu,
 *        CycloneDDS intra-process zero-copy destekli ROS 2 ComposableNode arayüzü.
 *
 * Mimari Tasarım İlkeleri:
 *  1) Header/Source ayrımı: Sınıf arayüzü ve veri sözleşmeleri `.hpp`'de, ROS 2 abonelik/yayın
 *     ve parametre akışı `.cpp`'de tutulur.
 *  2) Core/Node ayrımı: Saf VoxelGrid matematiği `FasterVoxelGridCore` içinde ROS'tan izole
 *     edilmiştir; bu düğüm yalnızca ROS 2 mesaj köprüsü, QoS ve dinamik parametre yönetimini yapar.
 *  3) CycloneDDS Zero-Copy Kuralı:
 *     - `sensor_msgs::msg::PointCloud2` dinamik `uint8[] data` ve `string frame_id` içerdiği için
 *       `has_fixed_size<PointCloud2> == false` olur (Iceoryx inter-process loaned desteklemez).
 *     - Bu yüzden aynı `component_container_mt` (`deos_perception_container`) içinde
 *       `use_intra_process_comms(true)` + `deos::publish_zero_copy` (`std::unique_ptr` devri)
 *       ile 0-kopyalı işaretçi aktarımı yapılır; container dışındaki abonelere (ör.
 *       `pcl_localization_ros2`) ise %75-85 küçültülmüş 16-byte XYZI bulutu `BEST_EFFORT` ile iletilir.
 */

#ifndef DEOS_LIDAR_PREPROCESSOR__VOXEL_FILTER_NODE_HPP_
#define DEOS_LIDAR_PREPROCESSOR__VOXEL_FILTER_NODE_HPP_

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "deos_lidar_preprocessor/faster_voxel_grid_core.hpp"

namespace deos::lidar {

/**
 * @brief Gerçek zamanlı C++20 Faster VoxelGrid Downsample ROS 2 bileşen düğümü.
 *
 * Girdi Topic'i (varsayılan, `deos_root` üzerinden):
 *   `/deos/sensors/lidar/cloud_unstructured_fullframe` (`sensor_msgs/msg/PointCloud2`, BEST_EFFORT)
 * Çıktı Topic'i (varsayılan, `deos_root` üzerinden):
 *   `/deos/sensors/lidar/points_downsampled` (`sensor_msgs/msg/PointCloud2`, BEST_EFFORT, 16-byte XYZI)
 *
 * Not: `licam_fusion` küçük/uzak trafik koni ve tabelalarını kaçırmamak için ham
 * `cloud_unstructured_fullframe` bulutunu kullanmaya devam eder; `pcl_localization_ros2`
 * (ve ilerideki engel haritaları) ise bu düğümün ürettiği `points_downsampled` bulutunu tüketir.
 */
class VoxelFilterNode final : public rclcpp::Node {
public:
    /**
     * @brief ComposableNode uyumlu kurucu.
     *
     * `rclcpp_components` konteyneri (`component_container_mt`) bileşeni dinamik olarak
     * yüklerken `const rclcpp::NodeOptions &` imzasını zorunlu kılar.
     */
    explicit VoxelFilterNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
    ~VoxelFilterNode() override = default;

    /**
     * @brief `PointCloud2` mesajının `fields` metadata'sından x, y, z ve opsiyonel intensity
     *        alanlarının byte ofsetlerini O(F) sürede çıkarır (F = alan sayısı, tipik 4-8).
     *
     * Kopya yapmaz; yalnızca ham `msg.data` tamponuna bakan `core::RawCloudView` döndürür.
     * Big-endian mesajlar, eksik x/y/z alanları, FLOAT32 olmayan koordinatlar veya boyutu
     * uyuşmayan tamponlar `std::nullopt` ile güvenli biçimde reddedilir.
     */
    [[nodiscard]] static std::optional<core::RawCloudView> makeRawCloudView(
        const sensor_msgs::msg::PointCloud2 & msg) noexcept;

private:
    /// YAML / launch parametrelerini tanımlar, doğrular ve `core_` motorunu yapılandırır.
    void declareAndLoadParameters();

    /// Çalışma zamanında `ros2 param set` ile leaf_size / ROI / ego-box değişikliklerini
    /// atomik olarak doğrular ve uygular (rebuild gerekmeden canlı ayar).
    rcl_interfaces::msg::SetParametersResult onSetParameters(
        const std::vector<rclcpp::Parameter> & parameters);

    /// Her gelen LiDAR taramasında çalışan ana callback (O(N + M) = O(N) beklenen).
    void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg);

    /// Çıktı `PointCloud2` mesajının header (PTP/host zaman damgası + frame_id) ve
    /// sabit 16-byte XYZI `PointField` tanımlarını O(1) sürede doldurur.
    static void populateOutputMetadata(
        const sensor_msgs::msg::PointCloud2 & in,
        std::size_t out_point_count,
        sensor_msgs::msg::PointCloud2 & out);

    // Çekirdek algoritma motoru ve çok iş parçacıklı executor koruma kilidi
    // (`component_container_mt` içinde parametre callback'i ile cloud callback'ini senkronize eder)
    std::mutex core_mutex_;
    core::FasterVoxelGridCore core_;

    // Çalışma zamanı yapılandırma bayrakları (lock-free okuma)
    std::atomic<bool> skip_when_no_subscribers_{true};
    std::atomic<std::int64_t> log_stats_period_ms_{5000};
    std::string input_topic_;
    std::string output_topic_;

    // Telemetri sayaçları (yalnızca core_mutex_ altında güncellenir)
    std::uint64_t processed_frames_{0};
    std::uint64_t skipped_frames_{0};
    std::uint64_t invalid_frames_{0};

    // ROS 2 iletişim arayüzleri
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
};

}  // namespace deos::lidar

#endif  // DEOS_LIDAR_PREPROCESSOR__VOXEL_FILTER_NODE_HPP_
