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

#include "deos_lidar_preprocessor/faster_voxel_grid_core.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>
#include <stdexcept>

namespace deos::lidar::core {

namespace {

constexpr std::size_t kMinTableCapacity = 1024u;
constexpr std::size_t kMaxInitialCapacity = 1u << 22u;  // 4,194,304 slot (~128 MiB üst güvenlik sınırı)

/**
 * @brief Ham `std::byte` tamponundan belirli byte ofsetindeki IEEE-754 float32 değerini
 *        güvenli biçimde okur.
 *
 * Neden `reinterpret_cast<const float*>(ptr)` yerine `std::memcpy`?
 *   1) C++ strict-aliasing kuralını ihlal etmez (UB yoktur).
 *   2) PointCloud2 ofsetleri 4-byte hizalı olmasa bile ARM64/x86 üzerinde hizalanmamış
 *      erişim (unaligned load) hatası üretmez.
 *   3) GCC `-O3` derleyicisi 4-byte sabit boyutlu `std::memcpy` çağrısını otomatik olarak
 *      tek bir CPU register yükleme komutuna (`ldr s0, [x0, #off]`) indirger — sıfır ek maliyet!
 *
 * Zaman Karmaşıklığı: O(1) (tek makine komutu).
 */
[[nodiscard]] inline float readFloat32(const std::byte * base, std::size_t offset) noexcept {
    float value = 0.0f;
    std::memcpy(&value, base + offset, sizeof(float));
    return value;
}

}  // namespace

FasterVoxelGridCore::FasterVoxelGridCore(
    std::size_t initial_table_capacity,
    const VoxelGridParams & params) {
    // std::bit_ceil (C++20 <bit>): Verilen sayıyı en yakın üst 2'nin kuvvetine yuvarlar (O(1) CLZ).
    // 2'nin kuvveti kapasite (T = 2^b), modülo (%) yerine hızlı bit maskelemesi (& (T - 1)) sağlar.
    const std::size_t clamped = std::clamp(initial_table_capacity, kMinTableCapacity, kMaxInitialCapacity);
    const std::size_t capacity = std::bit_ceil(clamped);

    table_.resize(capacity);
    table_mask_ = capacity - 1u;

    // std::countr_zero (C++20 <bit>): T = 2^b için b = log2(T) değerini tek CPU komutuyla (RBIT+CLZ) bulur.
    // hash_shift_bits_ = 64 - b olduğundan hashKey üst b biti doğrudan [0, T-1] aralığına taşır.
    const auto log2_cap = static_cast<std::uint32_t>(std::countr_zero(capacity));
    hash_shift_bits_ = 64u - log2_cap;

    // Aktif voxel indeksleri en fazla doluluk eşiği kadar (T / 2) büyür; baştan reserve ederek
    // çalışma sırasında vector yeniden ayırmasını (reallocation) tamamen önlüyoruz.
    active_indices_.reserve(capacity / 2u);

    configure(params);
}

void FasterVoxelGridCore::configure(const VoxelGridParams & params) {
    if (!(params.leaf_size_x > 0.0f) || !std::isfinite(params.leaf_size_x) ||
        !(params.leaf_size_y > 0.0f) || !std::isfinite(params.leaf_size_y) ||
        !(params.leaf_size_z > 0.0f) || !std::isfinite(params.leaf_size_z)) {
        throw std::invalid_argument("leaf_size_x/y/z sonlu ve > 0.0 olmalidir");
    }
    if (params.min_points_per_voxel == 0u) {
        throw std::invalid_argument("min_points_per_voxel >= 1 olmalidir");
    }
    if (params.min_range < 0.0f || !(params.max_range > params.min_range)) {
        throw std::invalid_argument("0 <= min_range < max_range olmalidir");
    }
    if (params.enable_roi_filter &&
        (params.min_x >= params.max_x || params.min_y >= params.max_y || params.min_z >= params.max_z)) {
        throw std::invalid_argument("ROI sinirlari min < max kosulunu saglamalidir");
    }

    params_ = params;

    // Matematiksel dönüşüm: i_axis = floor(coord / leaf_size) == floor(coord * inv_leaf)
    // Çarpma tersini bir kez hesaplayarak O(N) nokta döngüsünden 3N adet float bölmeyi kaldırıyoruz.
    inv_leaf_x_ = 1.0f / params_.leaf_size_x;
    inv_leaf_y_ = 1.0f / params_.leaf_size_y;
    inv_leaf_z_ = 1.0f / params_.leaf_size_z;

    // Karesel mesafe sınırları: r_min <= sqrt(x^2 + y^2) <= r_max  <==>  r_min^2 <= x^2 + y^2 <= r_max^2
    // Monotonik (r >= 0 için x -> x^2 artan) fonksiyon olduğundan eşitsizlik birebir korunur.
    min_range_sq_ = params_.min_range * params_.min_range;
    max_range_sq_ = params_.max_range * params_.max_range;
}

void FasterVoxelGridCore::beginFrame() noexcept {
    // O(1) Kare Sıfırlama Tekniği (Generation Counter):
    //   2 MiB'lik `table_` dizisini her karede `std::memset` ile sıfırlamak O(T) bellek
    //   bant genişliği tüketir ve L2 önbelleğini kirletir. Bunun yerine `frame_gen_` sayacını
    //   1 artırmak yeterlidir: `slot.gen != frame_gen_` koşulu o slotun boş olduğunu O(1)'de bildirir.
    ++frame_gen_;
    if (frame_gen_ == 0u) {
        // 32-bit taşma koruması: 20 Hz'de (2^32 - 1) / 20 ≈ 6.8 yıl kesintisiz çalışma sonrası
        // tek seferlik O(T) temizleme yapar ve `frame_gen_ = 1` ile güvenle devam eder.
        for (auto & slot : table_) {
            slot.gen = 0u;
        }
        frame_gen_ = 1u;
    }

    // `std::vector::clear()` (C++ standardı): `size()` değerini 0 yapar ancak `capacity()`
    // değerini KORUR — yani bellek serbest bırakılmaz (0 free, sonraki karede 0 malloc).
    // Zaman Karmaşıklığı: Trivial tip (uint32_t) için O(1)!
    active_indices_.clear();
}

void FasterVoxelGridCore::growAndRehash() {
    // Tablo doluluk oranı alpha = M / T > 0.50 olduğunda linear probing ortalama adım sayısı
    //   E[probe] ≈ 0.5 * (1 + 1 / (1 - alpha)^2)
    // hızla büyümeye başlar (alpha=0.5 -> 2.5 adım; alpha=0.9 -> 50.5 adım).
    // Kapasiteyi 2 katına (T' = 2T) çıkararak alpha <= 0.25 seviyesine düşürüyoruz.
    // Zaman Karmaşıklığı: O(T' + M) — amortize O(1) ekleme maliyetini garanti eder.
    const std::size_t new_capacity = table_.size() * 2u;
    const std::size_t new_mask = new_capacity - 1u;
    const auto new_log2 = static_cast<std::uint32_t>(std::countr_zero(new_capacity));
    const std::uint32_t new_shift = 64u - new_log2;

    std::vector<VoxelCentroidSlot> new_table(new_capacity);
    std::vector<std::uint32_t> new_active;
    new_active.reserve(new_capacity / 2u);

    // Yalnızca bu karede dolu olan M adet slotu yeni tabloya taşır (O(M)).
    // Değişmez (invariant): beginFrame() sonrası frame_gen_ >= 1, new_table elemanları ise gen == 0.
    for (const std::uint32_t old_idx : active_indices_) {
        const VoxelCentroidSlot & src = table_[old_idx];
        std::size_t dst_idx = hashKey(src.key, new_shift);
        while (new_table[dst_idx].gen == frame_gen_) {
            dst_idx = (dst_idx + 1u) & new_mask;
        }
        new_table[dst_idx] = src;
        new_active.push_back(static_cast<std::uint32_t>(dst_idx));
    }

    table_.swap(new_table);
    active_indices_.swap(new_active);
    table_mask_ = new_mask;
    hash_shift_bits_ = new_shift;
}

void FasterVoxelGridCore::accumulateVoxel(
    std::uint64_t key,
    float x,
    float y,
    float z,
    float intensity,
    FilterStats & stats) {
    // Doluluk sınırı kontrolü (alpha <= 0.50): Tablo asla tıkanmaz ve sonsuz döngüye girmez.
    if (active_indices_.size() * 2u >= table_.size()) {
        growAndRehash();
        ++stats.rehash_count;
    }

    // Open-Addressing Linear Probing (O(1) beklenen):
    //   İlk aday indeks h(K). Çakışma varsa ardışık bellek adresleri (idx + 1) & mask taranır.
    //   Ardışık tarama CPU donanımsal önyükleyicisi (hardware prefetcher) ile tam uyumludur;
    //   her 64-byte önbellek satırında 2 adet 32-byte `VoxelCentroidSlot` bulunur.
    std::size_t idx = hashKey(key, hash_shift_bits_);
    for (std::size_t probe = 0; probe < table_.size(); ++probe) {
        VoxelCentroidSlot & slot = table_[idx];

        if (slot.gen != frame_gen_) {
            // Bu karede ilk kez ziyaret edilen boş slot -> yeni voxel başlat.
            slot.key = key;
            slot.gen = frame_gen_;
            slot.count = 1u;
            slot.sum_x = x;
            slot.sum_y = y;
            slot.sum_z = z;
            slot.sum_i = intensity;
            active_indices_.push_back(static_cast<std::uint32_t>(idx));
            stats.hash_probe_steps += probe;
            return;
        }

        if (slot.key == key) {
            // Aynı voxel hücresine düşen ek nokta -> centroid toplamına yerinde ekle (O(1)).
            slot.addPoint(x, y, z, intensity);
            stats.hash_probe_steps += probe;
            return;
        }

        idx = (idx + 1u) & table_mask_;
    }
}

void FasterVoxelGridCore::ingestCloud(const RawCloudView & input, FilterStats & stats) {
    stats.input_points = input.point_count;
    if (input.data == nullptr || input.point_count == 0u || input.point_step < 12u) {
        return;
    }

    const bool has_intensity = input.offset_intensity.has_value();
    const std::size_t off_i = has_intensity ? *input.offset_intensity : 0u;

    // Ana Nokta Tüketim Döngüsü — Zaman Karmaşıklığı: O(N) beklenen (tek geçiş / single-pass).
    // Her nokta bellekten yalnızca 1 kez okunur; PCL'nin 2-geçiş + sort yapısından çok daha az
    // bellek bant genişliği harcar.
    for (std::size_t k = 0; k < input.point_count; ++k) {
        const std::byte * pt_ptr = input.data + (k * input.point_step);

        const float x = readFloat32(pt_ptr, input.offset_x);
        const float y = readFloat32(pt_ptr, input.offset_y);
        const float z = readFloat32(pt_ptr, input.offset_z);

        // 1) Sonluluk (Finite) Kontrolü:
        //    `std::isfinite` IEEE-754 üstel bitlerinin hepsinin 1 olmadığını sınar (O(1) bit testi).
        //    SICK Multiscan165 boş ışınlarda NaN/Inf üretebilir; `std::floor(NaN)` sonrası
        //    tamsayıya dönüşüm C++'ta tanımsız davranış (UB) olduğundan ilk filtre bu olmalıdır.
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
            ++stats.rejected_non_finite;
            continue;
        }

        // 2) Yatay Radyal Mesafe Kontrolü (Karesel Öklid Normu: r^2 = x^2 + y^2):
        //    `std::sqrt` kullanılmadan `min_range^2 <= x^2 + y^2 <= max_range^2` sınanır (O(1)).
        const float range_sq = (x * x) + (y * y);
        if (range_sq < min_range_sq_ || range_sq > max_range_sq_) {
            ++stats.rejected_roi_or_range;
            continue;
        }

        // 3) ROI (İlgi Alanı) Kutu Filtresi — O(1):
        //    Haritalama/lokalizasyon dışı uzak veya tavan/zemin altı noktaları hash'e sokmadan eler.
        if (params_.enable_roi_filter) {
            if (x < params_.min_x || x > params_.max_x ||
                y < params_.min_y || y > params_.max_y ||
                z < params_.min_z || z > params_.max_z) {
                ++stats.rejected_roi_or_range;
                continue;
            }
        }

        // 4) Araç Gövdesi (Ego-Box) Çıkarma Filtresi — O(1):
        //    Sensörün kendi aracının kaputu/tavanı/direğine çarpan yansımaları atar;
        //    aksi halde NDT/GICP lokalizasyon algoritması kendi aracına kilitlenebilir.
        if (params_.enable_ego_box_filter) {
            if (x >= params_.ego_min_x && x <= params_.ego_max_x &&
                y >= params_.ego_min_y && y <= params_.ego_max_y &&
                z >= params_.ego_min_z && z <= params_.ego_max_z) {
                ++stats.rejected_ego_box;
                continue;
            }
        }

        // 5) Voxel Izgara Nicemleme (Floor Quantization) — O(1):
        //    Matematiksel formül:
        //      i_x = floor(x * s_x^-1),  i_y = floor(y * s_y^-1),  i_z = floor(z * s_z^-1)
        //    KRİTİK: `static_cast<int32_t>(x * inv)` KULLANILMAZ! Çünkü C++ tamsayı kesmesi
        //    sıfıra doğru yuvarlar (truncation toward zero): örneğin leaf=0.15 iken hem -0.05 m
        //    hem +0.05 m sıfıra (0) düşerek orijin etrafında 2 kat geniş (0.30 m) bozuk bir
        //    voxel oluşturur. `std::floor` her zaman -sonsuz yönüne yuvarlar (-0.05 -> -1, +0.05 -> 0);
        //    ARM64'te tek donanım komutu (`frintm` + `fcvtzs`) olarak derlenir.
        const float fx = std::floor(x * inv_leaf_x_);
        const float fy = std::floor(y * inv_leaf_y_);
        const float fz = std::floor(z * inv_leaf_z_);

        // 21-bit işaretli sınırlar (-2^20 .. +2^20-1), 24-bit float32 mantisinde tam temsil edilir.
        // Tamsayıya cast etmeden önce sınır denetimi yaparak uç değerlerde UB'yi tamamen engelliyoruz.
        constexpr float kMinCoordF = static_cast<float>(kMinVoxelCoord);
        constexpr float kMaxCoordF = static_cast<float>(kMaxVoxelCoord);
        if (fx < kMinCoordF || fx > kMaxCoordF ||
            fy < kMinCoordF || fy > kMaxCoordF ||
            fz < kMinCoordF || fz > kMaxCoordF) {
            ++stats.rejected_key_overflow;
            continue;
        }

        const auto ix = static_cast<std::int32_t>(fx);
        const auto iy = static_cast<std::int32_t>(fy);
        const auto iz = static_cast<std::int32_t>(fz);

        // 6) 63-Bit Tekil Voxel Anahtarı Paketleme — O(1):
        const auto maybe_key = packVoxelKey(ix, iy, iz);
        if (!maybe_key.has_value()) {
            ++stats.rejected_key_overflow;
            continue;
        }

        float intensity = 0.0f;
        if (has_intensity) {
            intensity = readFloat32(pt_ptr, off_i);
            if (!std::isfinite(intensity)) {
                intensity = 0.0f;
            }
        }

        // 7) Düz Hash Tablosunda Voxel Centroid Biriktirme — O(1) beklenen:
        accumulateVoxel(*maybe_key, x, y, z, intensity, stats);
    }

    stats.occupied_voxels = active_indices_.size();
}

FilterStats FasterVoxelGridCore::filter(
    const RawCloudView & input,
    std::vector<PointXYZI> & output) {
    FilterStats stats{};

    // Faz 1: O(1) nesil sayacı sıfırlaması
    beginFrame();

    // Faz 2: O(N) tek geçişli okuma, filtreleme ve hash biriktirme
    ingestCloud(input, stats);

    // Faz 3: O(M) centroid kesinleştirme (tüm T tablosu yerine yalnızca aktif M slot gezilir!)
    output.clear();
    output.reserve(active_indices_.size());

    const std::uint32_t min_pts = params_.min_points_per_voxel;
    for (const std::uint32_t slot_idx : active_indices_) {
        const VoxelCentroidSlot & slot = table_[slot_idx];
        if (slot.count >= min_pts) {
            output.push_back(slot.calcCentroid());
        }
    }

    stats.output_points = output.size();
    return stats;
}

FilterStats FasterVoxelGridCore::filterIntoBuffer(
    const RawCloudView & input,
    std::vector<std::uint8_t> & out_bytes,
    std::size_t & out_point_count) {
    FilterStats stats{};
    out_point_count = 0u;

    // Faz 1: O(1) nesil sayacı sıfırlaması
    beginFrame();

    // Faz 2: O(N) tek geçişli okuma, filtreleme ve hash biriktirme
    ingestCloud(input, stats);

    // Faz 3: O(M) — Çıktı tamponunu üst sınır M * 16 byte olarak tek seferde ayırıp
    // centroid'leri doğrudan `PointCloud2::data` içine yazar (ara PointXYZI vektörü yok!).
    constexpr std::size_t kPointStride = sizeof(PointXYZI);  // 16 byte
    const std::uint32_t min_pts = params_.min_points_per_voxel;

    out_bytes.resize(active_indices_.size() * kPointStride);
    std::size_t written = 0u;

    for (const std::uint32_t slot_idx : active_indices_) {
        const VoxelCentroidSlot & slot = table_[slot_idx];
        if (slot.count < min_pts) {
            continue;
        }
        const PointXYZI centroid = slot.calcCentroid();
        // `std::memcpy` ile 16-byte POD doğrudan hizalı hedefe aktarılır (ARM64 `stp`/`str q0`).
        std::memcpy(out_bytes.data() + (written * kPointStride), &centroid, kPointStride);
        ++written;
    }

    // min_points_per_voxel > 1 iken bazı voxeller elendiyse tamponu tam çıktı boyutuna kırp (O(1)).
    out_bytes.resize(written * kPointStride);
    out_point_count = written;
    stats.output_points = written;
    return stats;
}

}  // namespace deos::lidar::core
