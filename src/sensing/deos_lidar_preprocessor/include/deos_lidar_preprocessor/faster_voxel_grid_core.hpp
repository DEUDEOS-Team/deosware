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
 * @file faster_voxel_grid_core.hpp
 * @brief Autoware Universe `FasterVoxelGridDownsampleFilter` mimarisi baz alınarak
 *        geliştirilmiş, ROS bağımsız %100 C++20 sıfır-ayırmalı (zero-allocation)
 *        VoxelGrid nokta bulutu seyreltme çekirdeği.
 *
 * ============================================================================
 * ALGORİTMA KARŞILAŞTIRMASI VE ZAMAN / BELLEK KARMAŞIKLIĞI (BIG-O ANALİZİ)
 * ============================================================================
 *  N : Giriş nokta bulutundaki toplam nokta sayısı (SICK Multiscan165: ~25k-60k)
 *  M : Boş olmayan (aktif) voxel sayısı (tipik olarak M ≈ 0.15N - 0.30N)
 *  T : Düz hash tablosu kapasitesi (2'nin kuvveti; varsayılan T = 65536, T >= 2M)
 *
 *  1) Klasik `pcl::VoxelGrid`:
 *     - Min/Max tarama O(N) + Voxel indeks üretme O(N) + `std::sort` O(N log N)
 *       + sıralı grupları ortalama O(N) + `PointCloud2 <-> pcl::PointCloud` çift kopya.
 *     - Toplam Zaman: O(N log N), Bellek: Her karede çoklu heap ayırması.
 *
 *  2) Standart `std::unordered_map<uint64_t, Centroid>` (eski Autoware yaklaşımı):
 *     - Teorik Zaman: O(N + M) ortalama.
 *     - Pratik Sorun: `std::unordered_map` bağlı düğüm (node-based) yapısındadır;
 *       her yeni voxel için heap'ten `new` (O(M) malloc), kare sonunda `clear()`
 *       için O(M) `delete` yapar ve pointer-chasing yüzünden ARM64 L2/L3 önbellek
 *       ıskalarına (cache miss) yol açar.
 *
 *  3) DEOS `FasterVoxelGridCore` (Bu Uygulama — Autoware Faster Voxel Grid + Flat Hash):
 *     - Kare Sıfırlama (Generation Counter): O(1) — tabloyu memset etmez, `frame_gen_++` yapar!
 *     - Nokta Okuma + Filtreleme + Hash Ekleme: O(N) beklenen (nokta başı O(1)).
 *     - Centroid Hesabı + Çıktı Yazma: O(M) — tüm T tablosunu değil yalnızca `active_indices_`
 *       listesini gezer!
 *     - Kararlı Durumda (Steady-State) Heap Ayırması: 0 (sıfır malloc / sıfır free).
 *     - Toplam Zaman Karmaşıklığı: O(N + M) = O(N) beklenen (en kötü durum O(N) rehash ile).
 *     - Bellek Karmaşıklığı: O(T + M) = 65536 * 32 B (~2 MiB sabit önbellek-dostu blok).
 * ============================================================================
 */

#ifndef DEOS_LIDAR_PREPROCESSOR__FASTER_VOXEL_GRID_CORE_HPP_
#define DEOS_LIDAR_PREPROCESSOR__FASTER_VOXEL_GRID_CORE_HPP_

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace deos::lidar::core {

/**
 * @brief VoxelGrid seyreltme, ROI (ilgi alanı) ve araç gövdesi (ego-box) filtre parametreleri.
 *
 * Tüm koordinat sınırları gelen nokta bulutunun kendi koordinat çerçevesinde (DEOS'ta `laser`)
 * değerlendirilir.
 */
struct VoxelGridParams {
    // Voxel ızgara hücre boyutları [metre]: (Delta_x, Delta_y, Delta_z) > 0
    float leaf_size_x{0.15f};
    float leaf_size_y{0.15f};
    float leaf_size_z{0.15f};

    // İlgi Alanı (Region of Interest — eksen hizalı kutu) filtresi [metre]
    bool enable_roi_filter{true};
    float min_x{-30.0f};
    float max_x{50.0f};
    float min_y{-25.0f};
    float max_y{25.0f};
    float min_z{-1.80f};
    float max_z{2.50f};

    // Araç Gövdesi (Ego-Vehicle Exclusion / Autoware CropBox negative=true) filtresi [metre]
    // Kutu İÇİNDE kalan noktalar (kaput, tavan, sensör direği yansımaları) elenir.
    bool enable_ego_box_filter{true};
    float ego_min_x{-2.00f};
    float ego_max_x{0.45f};
    float ego_min_y{-0.95f};
    float ego_max_y{0.95f};
    float ego_min_z{-1.60f};
    float ego_max_z{0.25f};

    // Yatay (XY düzlemi) radyal mesafe filtresi [metre]: r_min^2 <= x^2 + y^2 <= r_max^2
    // Karesel karşılaştırma kullanıldığı için sıcak döngüde pahalı std::sqrt çağrılmaz.
    float min_range{0.50f};
    float max_range{60.0f};

    // Bir voxel'in çıktıya yazılabilmesi için içermesi gereken minimum nokta sayısı.
    // 1: tüm dolu voxeller korunur | >=2: tekil uçuşan gürültü (yağmur/toz) noktaları elenir.
    std::uint32_t min_points_per_voxel{1u};
};

/**
 * @brief `sensor_msgs::msg::PointCloud2` tamponuna sahip olmadan (non-owning) doğrudan
 *        erişim sağlayan sıfır-kopyalı ham görünüm.
 *
 * `pcl::fromROSMsg` çağrısının yaptığı O(N) ara vektör ayırmasını ve kopyasını ortadan kaldırır.
 */
struct RawCloudView {
    const std::byte * data{nullptr};                ///< PointCloud2::data başlangıç adresi
    std::size_t point_count{0};                     ///< Toplam nokta sayısı (width * height)
    std::size_t point_step{0};                      ///< Bir noktanın byte uzunluğu (stride)
    std::size_t offset_x{0};                        ///< FLOAT32 x alanı byte ofseti
    std::size_t offset_y{0};                        ///< FLOAT32 y alanı byte ofseti
    std::size_t offset_z{0};                        ///< FLOAT32 z alanı byte ofseti
    std::optional<std::size_t> offset_intensity{};  ///< Opsiyonel FLOAT32 intensity ofseti
};

/**
 * @brief 16-byte hizalı çıktı noktası (`x, y, z, intensity`, her biri IEEE-754 float32).
 *
 * Bu bellek yerleşimi `pcl::PointXYZI` ve standart 16-byte `PointCloud2` (XYZI) ile
 * doğrudan uyumludur; `pcl_localization_ros2` tarafından ek dönüşüm yapılmadan okunur.
 */
struct alignas(16) PointXYZI {
    float x{0.0f};
    float y{0.0f};
    float z{0.0f};
    float intensity{0.0f};
};
static_assert(sizeof(PointXYZI) == 16u, "PointXYZI tam 16 byte olmalidir");
static_assert(alignof(PointXYZI) == 16u, "PointXYZI 16-byte hizali olmalidir");

/**
 * @brief Her tarama karesi sonunda üretilen performans ve eleme istatistikleri.
 */
struct FilterStats {
    std::size_t input_points{0};          ///< Ham giriş nokta sayısı (N)
    std::size_t rejected_non_finite{0};   ///< NaN veya Inf olduğu için atılan noktalar
    std::size_t rejected_roi_or_range{0}; ///< ROI kutusu veya radyal mesafe dışı noktalar
    std::size_t rejected_ego_box{0};      ///< Araç gövdesi (ego-box) içine düşen noktalar
    std::size_t rejected_key_overflow{0}; ///< 21-bit voxel eksen sınırını aşan uç noktalar
    std::size_t occupied_voxels{0};       ///< En az 1 nokta alan benzersiz voxel sayısı (M)
    std::size_t output_points{0};         ///< min_points_per_voxel eşiğini geçen çıktı noktaları
    std::size_t hash_probe_steps{0};      ///< Toplam linear-probing çakışma adımı (telemetri)
    std::size_t rehash_count{0};          ///< Bu karede tablo büyütme (rehash) sayısı
};

/**
 * @brief Autoware `FasterVoxelGridDownsampleFilter::Centroid` yapısının düz hash tablosu
 *        için 32-byte hizalı (ARM64 64-byte önbellek satırına tam 2 slot sığan) karşılığı.
 *
 * Matematiksel görev:
 *   Bir voxel hücresine düşen n adet nokta {p_1, ..., p_n} için kümülatif toplam tutar:
 *     S_x = sum_{k=1..n} x_k,   S_y = sum_{k=1..n} y_k,
 *     S_z = sum_{k=1..n} z_k,   S_I = sum_{k=1..n} I_k
 *   Çıktı üretilirken aritmetik ağırlık merkezi (centroid) hesaplanır:
 *     p_bar = (S_x / n, S_y / n, S_z / n),  I_bar = S_I / n
 *
 * IEEE-754 Duyarlılık Notu:
 *   float32'nin 24-bit mantisi (~7 ondalık basamak) vardır. Bir voxel içinde tipik n <= 64
 *   nokta ve |x| <= 60 m için |S_x| <= 3840 m olur; mutlak yuvarlama hatası < 0.25 mm'dir
 *   (LiDAR ölçüm gürültüsü ~20 mm olduğundan 80 kat daha hassastır) ve slot boyutunu 32 byte
 *   tutarak L2/L3 önbellek verimliliğini iki katına çıkarır.
 */
struct alignas(32) VoxelCentroidSlot {
    std::uint64_t key{0};    ///< Paketlenmiş 63-bit benzersiz 3B voxel anahtarı (ix, iy, iz)
    std::uint32_t gen{0};    ///< Nesil sayacı: `gen == current_gen` ise slot bu karede doludur
    std::uint32_t count{0};  ///< Bu voxel hücresine biriken nokta sayısı (n)
    float sum_x{0.0f};       ///< Kümülatif X toplamı (S_x)
    float sum_y{0.0f};       ///< Kümülatif Y toplamı (S_y)
    float sum_z{0.0f};       ///< Kümülatif Z toplamı (S_z)
    float sum_i{0.0f};       ///< Kümülatif Intensity toplamı (S_I)

    /// O(1) — Voxel hücresine yeni bir nokta ekler (Autoware `Centroid::addPoint` karşılığı).
    inline void addPoint(float x, float y, float z, float intensity) noexcept {
        sum_x += x;
        sum_y += y;
        sum_z += z;
        sum_i += intensity;
        ++count;
    }

    /// O(1) — Biriken noktalardan aritmetik ağırlık merkezini üretir (`Centroid::calcCentroid`).
    /// Bölme yerine tek `inv_n = 1.0f / count` hesaplanıp 4 eksenle çarpılır (ARM64 fdiv 1 kez).
    [[nodiscard]] inline PointXYZI calcCentroid() const noexcept {
        const float inv_n = 1.0f / static_cast<float>(count);
        return PointXYZI{
            sum_x * inv_n,
            sum_y * inv_n,
            sum_z * inv_n,
            sum_i * inv_n
        };
    }
};
static_assert(sizeof(VoxelCentroidSlot) == 32u, "VoxelCentroidSlot tam 32 byte olmalidir");

/**
 * @brief Autoware `FasterVoxelGridDownsampleFilter` algoritmasının yüksek performanslı,
 *        sıfır-ayırmalı (zero-allocation) C++20 çekirdek motoru.
 *
 * Sınıf thread-safe değildir; çok iş parçacıklı ROS 2 executor'ında (component_container_mt)
 * dışarıdan mutex ile korunarak kullanılmalıdır.
 */
class FasterVoxelGridCore {
public:
    // Her eksen için 21-bit işaretli voxel indeksi aralığı: [-2^20, +2^20 - 1]
    // Örnek: leaf_size = 0.15 m iken her eksende ±157.286 metre menzili kayıpsız temsil eder.
    static constexpr std::int32_t kAxisBias = 1 << 20;            // 1,048,576
    static constexpr std::int32_t kMinVoxelCoord = -kAxisBias;    // -1,048,576
    static constexpr std::int32_t kMaxVoxelCoord = kAxisBias - 1; // +1,048,575
    static constexpr std::uint64_t kAxisMask = (1ULL << 21) - 1ULL;

    /**
     * @brief Çekirdek motoru belirtilen başlangıç hash tablosu kapasitesiyle kurar.
     *
     * @param initial_table_capacity Başlangıç slot sayısı (otomatik olarak en yakın üst
     *        2'nin kuvvetine yuvarlanır, en az 1024). Varsayılan 65536 (~2 MiB).
     * @param params İlk filtre ve voxel boyut parametreleri.
     *
     * Zaman Karmaşıklığı: O(T) (yalnızca düğüm başlangıcında 1 kez çalışır).
     */
    explicit FasterVoxelGridCore(
        std::size_t initial_table_capacity = 65536u,
        const VoxelGridParams & params = VoxelGridParams{});

    /**
     * @brief Parametreleri doğrular ve ters yaprak boyutlarını (1/Delta) ön-hesaplar.
     *
     * Matematiksel Optimizasyon:
     *   Sıcak döngüde her nokta için 3 kez float bölme (`x / leaf_size_x`) yapmak yerine
     *   ters değerler `inv_leaf_x = 1.0f / leaf_size_x` burada bir kez hesaplanır.
     *   ARM64 Cortex-A76'da float bölme (~10-14 döngü) yerine çarpma (~3 döngü) kullanılır.
     *
     * Zaman Karmaşıklığı: O(1).
     */
    void configure(const VoxelGridParams & params);

    [[nodiscard]] const VoxelGridParams & params() const noexcept { return params_; }
    [[nodiscard]] std::size_t tableCapacity() const noexcept { return table_.size(); }

    /**
     * @brief Giriş nokta bulutunu seyrelterek `PointXYZI` vektörüne yazar.
     *
     * Zaman Karmaşıklığı: O(N + M) = O(N) beklenen (kararlı durumda 0 heap allocation).
     * Bellek Karmaşıklığı: O(M) çıktı vektörü + önceden ayrılmış O(T) tablo.
     */
    [[nodiscard]] FilterStats filter(
        const RawCloudView & input,
        std::vector<PointXYZI> & output);

    /**
     * @brief Giriş nokta bulutunu seyrelterek doğrudan `PointCloud2::data` byte tamponuna yazar.
     *
     * Neden bu aşırı yükleme (overload) var?
     *   `filter(..., vector<PointXYZI>)` kullanıp sonra `PointCloud2::data` içine kopyalamak
     *   ekstra bir O(M) bellek kopyası doğurur. `filterIntoBuffer` ise centroid'leri doğrudan
     *   `out_bytes` (`sensor_msgs::msg::PointCloud2::data`) içine `std::memcpy` ile yazar.
     *
     * Zaman Karmaşıklığı: O(N + M) = O(N) beklenen.
     */
    [[nodiscard]] FilterStats filterIntoBuffer(
        const RawCloudView & input,
        std::vector<std::uint8_t> & out_bytes,
        std::size_t & out_point_count);

    /**
     * @brief 3B tam sayı voxel koordinatlarını (ix, iy, iz) çakışmasız (bire-bir / injective)
     *        63-bit tekil anahtara paketler.
     *
     * Matematiksel Formül:
     *   ix', iy', iz' = ix + 2^20, iy + 2^20, iz + 2^20   (işaretli -> işaretsiz [0, 2^21-1])
     *   K(ix, iy, iz) = (ix' << 42) | (iy' << 21) | iz'
     *
     * Autoware Kıyaslaması:
     *   Klasik PCL/Autoware lineer indekslemesi `idx = (ix-min_x) + (iy-min_y)*Dx + (iz-min_z)*Dx*Dy`
     *   için önce tüm bulutta min/max bulan ekstra bir O(N) geçiş (Pass 1) gerekir ve büyük
     *   alanlarda 32-bit `uint32_t` taşması yaşanabilir. 63-bit paketleme ise:
     *     - Tek geçişlidir (bellek bant genişliğini yarıya indirir),
     *     - [-2^20, 2^20-1]^3 aralığında matematiksel olarak bire-bir (bijective) eşler.
     *
     * Zaman Karmaşıklığı: O(1) (birkaç bit kaydırma ve maskeleme komutu).
     */
    [[nodiscard]] static inline std::optional<std::uint64_t> packVoxelKey(
        std::int32_t ix, std::int32_t iy, std::int32_t iz) noexcept {
        if (ix < kMinVoxelCoord || ix > kMaxVoxelCoord ||
            iy < kMinVoxelCoord || iy > kMaxVoxelCoord ||
            iz < kMinVoxelCoord || iz > kMaxVoxelCoord) {
            return std::nullopt;
        }
        const auto ux = static_cast<std::uint64_t>(ix + kAxisBias) & kAxisMask;
        const auto uy = static_cast<std::uint64_t>(iy + kAxisBias) & kAxisMask;
        const auto uz = static_cast<std::uint64_t>(iz + kAxisBias) & kAxisMask;
        return (ux << 42u) | (uy << 21u) | uz;
    }

    /**
     * @brief 64-bit paketlenmiş voxel anahtarını [0, 2^b - 1] tablo indeksine dağıtan
     *        Knuth / Fibonacci çarpımsal karıştırıcı (multiplicative hash).
     *
     * Matematiksel Formül:
     *   x' = K XOR (K >> 30)                              (üst bitleri alt bitlere yayar)
     *   h(K) = (x' * C) >> (64 - b),   C = floor(2^64 / phi) = 0x9E3779B97F4A7C15
     *   burada phi = (1 + sqrt(5)) / 2 ≈ 1.6180339887 (altın oran) ve T = 2^b tablo boyutudur.
     *
     * Neden modülo (%) değil sağa kaydırma (>>)?
     *   Altın oran çarpanı bitleri en yüksek anlamlara (MSB) homojen dağıttığından,
     *   sağa kaydırma hem 64-bit tamsayı bölmesinden (~15 döngü) çok daha hızlıdır (1 döngü)
     *   hem de ardışık (ix, iy, iz) koordinatlarının aynı kümede yığılmasını (clustering) önler.
     *
     * Zaman Karmaşıklığı: O(1).
     */
    [[nodiscard]] static inline std::size_t hashKey(
        std::uint64_t key, std::uint32_t right_shift_bits) noexcept {
        constexpr std::uint64_t kFibonacciMul = 0x9E3779B97F4A7C15ULL;
        const std::uint64_t mixed = (key ^ (key >> 30u)) * kFibonacciMul;
        return static_cast<std::size_t>(mixed >> right_shift_bits);
    }

private:
    /// O(1) kare başlangıcı: nesil sayacını artırır, aktif indeks listesini sıfırlar.
    void beginFrame() noexcept;

    /// O(1) beklenen: Giriş noktasını doğrular, filtreler ve düz hash tablosuna biriktirir.
    void ingestCloud(const RawCloudView & input, FilterStats & stats);

    /// O(1) amortize: Anahtarı linear probing ile tabloda bulur veya yeni slot açar.
    void accumulateVoxel(
        std::uint64_t key, float x, float y, float z, float intensity, FilterStats & stats);

    /// O(T_yeni + M): Doluluk oranı alpha > 0.50 olursa tabloyu 2 katına çıkarıp yeniden yerleştirir.
    /// Bu garanti sayesinde çok küçük leaf_size değerlerinde bile tek bir nokta kaybedilmez.
    void growAndRehash();

    VoxelGridParams params_{};

    // Ön-hesaplanmış matematiksel sabitler (sıcak döngüde bölme ve karekökü yok etmek için)
    float inv_leaf_x_{1.0f / 0.15f};
    float inv_leaf_y_{1.0f / 0.15f};
    float inv_leaf_z_{1.0f / 0.15f};
    float min_range_sq_{0.25f};
    float max_range_sq_{3600.0f};

    // Düz (flat) open-addressing hash tablosu ve aktif slot indeksleri
    std::vector<VoxelCentroidSlot> table_;
    std::vector<std::uint32_t> active_indices_;
    std::size_t table_mask_{0};         ///< T - 1 (bit-maskeli modülo için)
    std::uint32_t hash_shift_bits_{48}; ///< 64 - log2(T)
    std::uint32_t frame_gen_{0};        ///< O(1) sıfırlama nesil sayacı
};

}  // namespace deos::lidar::core

#endif  // DEOS_LIDAR_PREPROCESSOR__FASTER_VOXEL_GRID_CORE_HPP_
