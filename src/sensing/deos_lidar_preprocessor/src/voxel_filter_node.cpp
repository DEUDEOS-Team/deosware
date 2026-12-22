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

#include "deos_lidar_preprocessor/voxel_filter_node.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <string_view>

#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include "deos_cpp_common/qos.hpp"
#include "deos_cpp_common/topic_layout.hpp"
#include "deos_cpp_common/zero_copy.hpp"

namespace deos::lidar {

namespace {

/// 16-byte `PointXYZI` çıktısı için sabit ROS 2 `PointField` şablonunu bir kez üretir (O(1)).
[[nodiscard]] const std::array<sensor_msgs::msg::PointField, 4> & xyziPointFields() noexcept {
    static const std::array<sensor_msgs::msg::PointField, 4> kFields = [] {
        std::array<sensor_msgs::msg::PointField, 4> f{};
        constexpr std::array<const char *, 4> kNames{"x", "y", "z", "intensity"};
        for (std::size_t i = 0; i < 4u; ++i) {
            f[i].name = kNames[i];
            f[i].offset = static_cast<std::uint32_t>(i * sizeof(float));
            f[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
            f[i].count = 1u;
        }
        return f;
    }();
    return kFields;
}

}  // namespace

VoxelFilterNode::VoxelFilterNode(const rclcpp::NodeOptions & options)
: Node("lidar_voxel_filter_node", options),
  core_(65536u, core::VoxelGridParams{}) {
    declareAndLoadParameters();

    // CycloneDDS QoS Politikası:
    //   `deos::qos::sensor_data(1)` -> BEST_EFFORT + KEEP_LAST(1) + VOLATILE.
    //   1) Giriş (Subscriber): BEST_EFFORT abonelik, DDS uyumluluk kuralları gereği hem
    //      BEST_EFFORT hem de RELIABLE yayın yapan SICK Multiscan165 sürücüsüne bağlanır.
    //   2) Çıkış (Publisher): `pcl_localization_ros2` de `rclcpp::SensorDataQoS()` (BEST_EFFORT)
    //      ile abone olduğu için %100 eşleşir; paket kaybında NACK/retransmit gecikmesi oluşmaz.
    //   3) Depth = 1: Eski LiDAR taramaları kuyrukta birikmez, her zaman en güncel tarama işlenir.
    const auto sensor_qos = deos::qos::sensor_data(1u);

    cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(output_topic_, sensor_qos);
    cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        input_topic_,
        sensor_qos,
        std::bind(&VoxelFilterNode::cloudCallback, this, std::placeholders::_1));

    // Çalışma zamanında `ros2 param set /lidar_voxel_filter_node leaf_size_x 0.20` gibi
    // canlı parametre değişikliklerini yakalayan callback kaydı.
    param_cb_handle_ = this->add_on_set_parameters_callback(
        std::bind(&VoxelFilterNode::onSetParameters, this, std::placeholders::_1));

    const auto & prm = core_.params();
    RCLCPP_INFO(
        this->get_logger(),
        "FasterVoxelGridNode hazir | in=%s -> out=%s | leaf=(%.3f, %.3f, %.3f) m | "
        "ROI=%s [x:%.1f..%.1f y:%.1f..%.1f z:%.2f..%.2f] | EgoBox=%s | Range=[%.2f..%.1f] m | "
        "min_pts=%u | hash_cap=%zu | intra_process=%s",
        input_topic_.c_str(),
        output_topic_.c_str(),
        static_cast<double>(prm.leaf_size_x),
        static_cast<double>(prm.leaf_size_y),
        static_cast<double>(prm.leaf_size_z),
        prm.enable_roi_filter ? "ON" : "OFF",
        static_cast<double>(prm.min_x),
        static_cast<double>(prm.max_x),
        static_cast<double>(prm.min_y),
        static_cast<double>(prm.max_y),
        static_cast<double>(prm.min_z),
        static_cast<double>(prm.max_z),
        prm.enable_ego_box_filter ? "ON" : "OFF",
        static_cast<double>(prm.min_range),
        static_cast<double>(prm.max_range),
        prm.min_points_per_voxel,
        core_.tableCapacity(),
        this->get_node_options().use_intra_process_comms() ? "ON (zero-copy)" : "OFF");
}

void VoxelFilterNode::declareAndLoadParameters() {
    // DEOS merkezi topic sözlüğü (`deos_cpp_common/topic_layout.hpp`) üzerinden tam uyumlu varsayılanlar
    const auto deos_root = this->declare_parameter<std::string>("deos_root", "/deos");
    const auto topics = deos::build_deos_topics(deos_root.empty() ? "/deos" : deos_root);

    const auto in_override = this->declare_parameter<std::string>("input_topic", "");
    const auto out_override = this->declare_parameter<std::string>("output_topic", "");
    input_topic_ = in_override.empty() ? topics.sensors_lidar_cloud_unstructured_fullframe : in_override;
    output_topic_ = out_override.empty() ? topics.sensors_lidar_points_downsampled : out_override;

    core::VoxelGridParams prm{};
    prm.leaf_size_x = static_cast<float>(this->declare_parameter<double>("leaf_size_x", 0.15));
    prm.leaf_size_y = static_cast<float>(this->declare_parameter<double>("leaf_size_y", 0.15));
    prm.leaf_size_z = static_cast<float>(this->declare_parameter<double>("leaf_size_z", 0.15));

    prm.enable_roi_filter = this->declare_parameter<bool>("enable_roi_filter", true);
    prm.min_x = static_cast<float>(this->declare_parameter<double>("min_x", -30.0));
    prm.max_x = static_cast<float>(this->declare_parameter<double>("max_x", 50.0));
    prm.min_y = static_cast<float>(this->declare_parameter<double>("min_y", -25.0));
    prm.max_y = static_cast<float>(this->declare_parameter<double>("max_y", 25.0));
    prm.min_z = static_cast<float>(this->declare_parameter<double>("min_z", -1.80));
    prm.max_z = static_cast<float>(this->declare_parameter<double>("max_z", 2.50));

    prm.enable_ego_box_filter = this->declare_parameter<bool>("enable_ego_box_filter", true);
    prm.ego_min_x = static_cast<float>(this->declare_parameter<double>("ego_min_x", -2.00));
    prm.ego_max_x = static_cast<float>(this->declare_parameter<double>("ego_max_x", 0.45));
    prm.ego_min_y = static_cast<float>(this->declare_parameter<double>("ego_min_y", -0.95));
    prm.ego_max_y = static_cast<float>(this->declare_parameter<double>("ego_max_y", 0.95));
    prm.ego_min_z = static_cast<float>(this->declare_parameter<double>("ego_min_z", -1.60));
    prm.ego_max_z = static_cast<float>(this->declare_parameter<double>("ego_max_z", 0.25));

    prm.min_range = static_cast<float>(this->declare_parameter<double>("min_range", 0.50));
    prm.max_range = static_cast<float>(this->declare_parameter<double>("max_range", 60.0));

    const auto min_pts_raw = this->declare_parameter<std::int64_t>("min_points_per_voxel", 1);
    prm.min_points_per_voxel = static_cast<std::uint32_t>(std::max<std::int64_t>(1, min_pts_raw));

    const auto hash_cap_raw = this->declare_parameter<std::int64_t>("initial_hash_table_capacity", 65536);
    const auto hash_cap = static_cast<std::size_t>(std::max<std::int64_t>(1024, hash_cap_raw));

    skip_when_no_subscribers_.store(
        this->declare_parameter<bool>("skip_when_no_subscribers", true),
        std::memory_order_relaxed);
    log_stats_period_ms_.store(
        std::max<std::int64_t>(0, this->declare_parameter<std::int64_t>("log_stats_period_ms", 5000)),
        std::memory_order_relaxed);

    // Çekirdeği YAML'dan okunan kapasite ve parametrelerle kur.
    core_ = core::FasterVoxelGridCore(hash_cap, prm);
}

rcl_interfaces::msg::SetParametersResult VoxelFilterNode::onSetParameters(
    const std::vector<rclcpp::Parameter> & parameters) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    result.reason = "ok";

    std::lock_guard<std::mutex> lock(core_mutex_);
    core::VoxelGridParams next = core_.params();
    bool next_skip = skip_when_no_subscribers_.load(std::memory_order_relaxed);
    std::int64_t next_log_period = log_stats_period_ms_.load(std::memory_order_relaxed);

    for (const auto & p : parameters) {
        const auto & name = p.get_name();
        if (name == "leaf_size_x") {
            const double v = p.as_double();
            if (!(v > 0.0) || !std::isfinite(v)) {
                result.successful = false;
                result.reason = "leaf_size_x sonlu ve > 0.0 olmalidir";
                return result;
            }
            next.leaf_size_x = static_cast<float>(v);
        } else if (name == "leaf_size_y") {
            const double v = p.as_double();
            if (!(v > 0.0) || !std::isfinite(v)) {
                result.successful = false;
                result.reason = "leaf_size_y sonlu ve > 0.0 olmalidir";
                return result;
            }
            next.leaf_size_y = static_cast<float>(v);
        } else if (name == "leaf_size_z") {
            const double v = p.as_double();
            if (!(v > 0.0) || !std::isfinite(v)) {
                result.successful = false;
                result.reason = "leaf_size_z sonlu ve > 0.0 olmalidir";
                return result;
            }
            next.leaf_size_z = static_cast<float>(v);
        } else if (name == "enable_roi_filter") {
            next.enable_roi_filter = p.as_bool();
        } else if (name == "min_x") {
            next.min_x = static_cast<float>(p.as_double());
        } else if (name == "max_x") {
            next.max_x = static_cast<float>(p.as_double());
        } else if (name == "min_y") {
            next.min_y = static_cast<float>(p.as_double());
        } else if (name == "max_y") {
            next.max_y = static_cast<float>(p.as_double());
        } else if (name == "min_z") {
            next.min_z = static_cast<float>(p.as_double());
        } else if (name == "max_z") {
            next.max_z = static_cast<float>(p.as_double());
        } else if (name == "enable_ego_box_filter") {
            next.enable_ego_box_filter = p.as_bool();
        } else if (name == "ego_min_x") {
            next.ego_min_x = static_cast<float>(p.as_double());
        } else if (name == "ego_max_x") {
            next.ego_max_x = static_cast<float>(p.as_double());
        } else if (name == "ego_min_y") {
            next.ego_min_y = static_cast<float>(p.as_double());
        } else if (name == "ego_max_y") {
            next.ego_max_y = static_cast<float>(p.as_double());
        } else if (name == "ego_min_z") {
            next.ego_min_z = static_cast<float>(p.as_double());
        } else if (name == "ego_max_z") {
            next.ego_max_z = static_cast<float>(p.as_double());
        } else if (name == "min_range") {
            next.min_range = static_cast<float>(p.as_double());
        } else if (name == "max_range") {
            next.max_range = static_cast<float>(p.as_double());
        } else if (name == "min_points_per_voxel") {
            const auto v = p.as_int();
            if (v < 1) {
                result.successful = false;
                result.reason = "min_points_per_voxel >= 1 olmalidir";
                return result;
            }
            next.min_points_per_voxel = static_cast<std::uint32_t>(v);
        } else if (name == "skip_when_no_subscribers") {
            next_skip = p.as_bool();
        } else if (name == "log_stats_period_ms") {
            if (p.as_int() < 0) {
                result.successful = false;
                result.reason = "log_stats_period_ms >= 0 olmalidir";
                return result;
            }
            next_log_period = p.as_int();
        }
    }

    // Çapraz tutarlılık doğrulaması (tüm değişiklikler atomik olarak reddedilir veya uygulanır)
    if (next.enable_roi_filter &&
        (next.min_x >= next.max_x || next.min_y >= next.max_y || next.min_z >= next.max_z)) {
        result.successful = false;
        result.reason = "ROI sinirlari min < max kosulunu saglamalidir";
        return result;
    }
    if (next.min_range < 0.0f || !(next.max_range > next.min_range)) {
        result.successful = false;
        result.reason = "0 <= min_range < max_range kosulu saglanmalidir";
        return result;
    }

    core_.configure(next);
    skip_when_no_subscribers_.store(next_skip, std::memory_order_relaxed);
    log_stats_period_ms_.store(next_log_period, std::memory_order_relaxed);
    return result;
}

std::optional<core::RawCloudView> VoxelFilterNode::makeRawCloudView(
    const sensor_msgs::msg::PointCloud2 & msg) noexcept {
    // Little-endian (ARM64/x86 yerel düzeni) ve boş tampon doğrulaması — O(1)
    if (msg.is_bigendian || msg.data.empty()) {
        return std::nullopt;
    }

    std::optional<std::size_t> off_x;
    std::optional<std::size_t> off_y;
    std::optional<std::size_t> off_z;
    std::optional<std::size_t> off_i;

    // `msg.fields` üzerinde tek geçiş — O(F), tipik F <= 8
    for (const auto & field : msg.fields) {
        if (field.name == "x") {
            if (field.datatype != sensor_msgs::msg::PointField::FLOAT32) {
                return std::nullopt;
            }
            off_x = static_cast<std::size_t>(field.offset);
        } else if (field.name == "y") {
            if (field.datatype != sensor_msgs::msg::PointField::FLOAT32) {
                return std::nullopt;
            }
            off_y = static_cast<std::size_t>(field.offset);
        } else if (field.name == "z") {
            if (field.datatype != sensor_msgs::msg::PointField::FLOAT32) {
                return std::nullopt;
            }
            off_z = static_cast<std::size_t>(field.offset);
        } else if (field.name == "intensity" &&
                   field.datatype == sensor_msgs::msg::PointField::FLOAT32) {
            off_i = static_cast<std::size_t>(field.offset);
        }
    }

    if (!off_x || !off_y || !off_z) {
        return std::nullopt;
    }

    const std::size_t count =
        static_cast<std::size_t>(msg.width) * static_cast<std::size_t>(msg.height);
    const std::size_t step = static_cast<std::size_t>(msg.point_step);
    const std::size_t max_off = std::max({*off_x, *off_y, *off_z, off_i.value_or(0u)});

    // Bellek sınırı koruması: okuma sırasında tampon taşması (buffer over-read) imkansız kılınır
    if (count == 0u || step < 12u || max_off + sizeof(float) > step ||
        msg.data.size() < count * step) {
        return std::nullopt;
    }

    return core::RawCloudView{
        reinterpret_cast<const std::byte *>(msg.data.data()),
        count,
        step,
        *off_x,
        *off_y,
        *off_z,
        off_i
    };
}

void VoxelFilterNode::populateOutputMetadata(
    const sensor_msgs::msg::PointCloud2 & in,
    std::size_t out_point_count,
    sensor_msgs::msg::PointCloud2 & out) {
    // KRİTİK: `header` (donanımsal PTP / host sistem zaman damgası ve `frame_id`) birebir korunur!
    // Aksi halde `pcl_localization_ros2` IMU undistortion ve TF2 zaman eşlemesi bozulur.
    out.header = in.header;
    out.height = 1u;
    out.width = static_cast<std::uint32_t>(out_point_count);
    out.is_bigendian = false;
    out.is_dense = true;  // Tüm NaN/Inf noktalar core_ içinde elendiği için kesinlikle yoğundur (dense)
    out.point_step = static_cast<std::uint32_t>(sizeof(core::PointXYZI));  // 16 byte
    out.row_step = out.point_step * out.width;

    const auto & fields = xyziPointFields();
    out.fields.assign(fields.begin(), fields.end());
}

void VoxelFilterNode::cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg) {
    // 1) Abone Yoksa Erken Çıkış (Lazy Processing — Autoware standardı, O(1)):
    //    Hem DDS dış aboneleri hem de aynı `component_container_mt` içindeki intra-process
    //    aboneleri kontrol edilir. Kimse dinlemiyorsa Raspberry Pi 5 CPU'su boşa harcanmaz.
    if (skip_when_no_subscribers_.load(std::memory_order_relaxed)) {
        const std::size_t total_subs =
            cloud_pub_->get_subscription_count() +
            cloud_pub_->get_intra_process_subscription_count();
        if (total_subs == 0u) {
            std::lock_guard<std::mutex> lock(core_mutex_);
            ++skipped_frames_;
            return;
        }
    }

    // 2) Sıfır-Kopyalı Alan Ofseti Çözümlemesi — O(F)
    const auto view = makeRawCloudView(*msg);
    if (!view.has_value()) {
        std::lock_guard<std::mutex> lock(core_mutex_);
        ++invalid_frames_;
        RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            2000,
            "Gecersiz veya bos PointCloud2 alindi (width=%u, height=%u, step=%u, bytes=%zu)",
            msg->width,
            msg->height,
            msg->point_step,
            msg->data.size());
        return;
    }

    const auto t0 = std::chrono::steady_clock::now();
    core::FilterStats stats{};
    std::size_t out_points = 0u;
    const bool intra_enabled = this->get_node_options().use_intra_process_comms();

    // 3) Zero-Copy Yayın + Doğrudan Tampona Yazım (`deos::publish_zero_copy`):
    //    `deos::publish_zero_copy` dahili olarak `std::make_unique<PointCloud2>()` ayırır,
    //    lambda içinde `core_.filterIntoBuffer()` ile centroid'leri doğrudan `out.data` içine
    //    yazar ve `cloud_pub_->publish(std::move(out))` ile yayınlar:
    //      - Aynı container (`deos_perception_container`) içi aboneler -> 0-kopya işaretçi devri
    //      - Ayrı proses aboneleri (`pcl_localization_ros2`) -> %75-85 küçültülmüş CycloneDDS paketi
    deos::PublishPath pub_path = deos::PublishPath::HeapSerialized;
    {
        std::lock_guard<std::mutex> lock(core_mutex_);
        pub_path = deos::publish_zero_copy(
            *cloud_pub_,
            intra_enabled,
            [&](sensor_msgs::msg::PointCloud2 & out) {
                stats = core_.filterIntoBuffer(*view, out.data, out_points);
                populateOutputMetadata(*msg, out_points, out);
            });
        ++processed_frames_;
    }

    const auto elapsed_us = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now() - t0).count();

    const std::int64_t log_period = log_stats_period_ms_.load(std::memory_order_relaxed);
    if (log_period > 0) {
        const double reduction_pct =
            (stats.input_points > 0u)
                ? (100.0 * (1.0 - static_cast<double>(stats.output_points) /
                                      static_cast<double>(stats.input_points)))
                : 0.0;
        const std::string_view path_sv = deos::to_string(pub_path);
        RCLCPP_INFO_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            log_period,
            "VoxelGrid [%.*s]: %zu -> %zu nokta (%%%.1f azalma) | sure=%lld us | "
            "elenen(nan=%zu, roi=%zu, ego=%zu) | probe=%zu | rehash=%zu",
            static_cast<int>(path_sv.size()),
            path_sv.data(),
            stats.input_points,
            stats.output_points,
            reduction_pct,
            static_cast<long long>(elapsed_us),
            stats.rejected_non_finite,
            stats.rejected_roi_or_range,
            stats.rejected_ego_box,
            stats.hash_probe_steps,
            stats.rehash_count);
    }
}

}  // namespace deos::lidar

// ROS 2 ComposableNode kaydı: `deos_perception_container` (component_container_mt)
// bu sınıfı paylaşımlı kütüphane (`libvoxel_filter_component.so`) içinden dinamik yükler.
RCLCPP_COMPONENTS_REGISTER_NODE(deos::lidar::VoxelFilterNode)
