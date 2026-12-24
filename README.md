# deosware

> **Deterministik, Gerçek Zamanlı ve Modüler Otonom Araç Yazılım Yığını**
> *DEOS Autonomous Driving Team — ROS 2 Jazzy · C++20 · CycloneDDS / Iceoryx · Hailo-8 NPU · STM32 VCU*

[![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy_Jalisco-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![C++](https://img.shields.io/badge/C%2B%2B-20-00599C?logo=cplusplus&logoColor=white)](https://isocpp.org/)
[![Python](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)](https://www.python.org/)
[![DDS](https://img.shields.io/badge/RMW-Eclipse_CycloneDDS-F7941E)](https://cyclonedds.io/)
[![AI Accelerator](https://img.shields.io/badge/NPU-Hailo--8_26_TOPS-00B4D8)](https://hailo.ai/)
[![Platform](https://img.shields.io/badge/Target-Raspberry_Pi_5_ARM64-C51A4A?logo=raspberrypi&logoColor=white)](https://www.raspberrypi.com/)
[![License](https://img.shields.io/badge/License-Apache_2.0-green.svg)](https://www.apache.org/licenses/LICENSE-2.0)

**deosware**, sınırlı güç ve hesaplama bütçesine sahip gömülü platformlarda (Raspberry Pi 5 + Hailo-8 AI HAT+) **yüksek frekanslı, deterministik ve donanım-güvenli** otonom sürüş sağlamak üzere Autoware katmanlı mimarisi temel alınarak sıfırdan tasarlanmış uçtan uca bir yazılım yığınıdır.

Kritik gerçek zamanlı veri yolları (3B LiDAR ön-işleme, 3B LiDAR-Kamera füzyonu, NDT harita lokalizasyonu, DDS zero-copy altyapısı) **%100 C++20** ile sıfır-ayırmalı (*zero-allocation*) ve tek konteyner içi sıfır-kopyalı (*intra-process zero-copy*) olarak geliştirilmiştir. Araç donanımı ve aktüatörlerle haberleşme, **Eclipse CycloneDDS** üzerinden [deos-ros2-bridge](../deos-ros2-bridge) C++ UDP ikili protokol köprüsü aracılığıyla Main STM32 VCU'ya bağlanır.

---

## İçindekiler

1. [Sistem Mimarisi ve Veri Akışı](#1-sistem-mimarisi-ve-veri-akışı)
2. [Donanım, Sensör ve Ağ Topolojisi](#2-donanım-sensör-ve-ağ-topolojisi)
3. [Katmanlı Paket Yapısı (18 Paket)](#3-katmanlı-paket-yapısı-18-paket)
4. [Gerçek Zamanlı Performans ve Zero-Copy Tasarımı](#4-gerçek-zamanlı-performans-ve-zero-copy-tasarımı)
5. [Karar ve Planlama Mekanizması](#5-karar-ve-planlama-mekanizması)
6. [Fonksiyonel Güvenlik ve Watchdog Mimarisi](#6-fonksiyonel-güvenlik-ve-watchdog-mimarisi)
7. [Koordinat Çerçeveleri (TF2) ve Sensör Kalibrasyonu](#7-koordinat-çerçeveleri-tf2-ve-sensör-kalibrasyonu)
8. [Kurulum, Derleme ve Çalıştırma](#8-kurulum-derleme-ve-çalıştırma)
9. [Test, Doğrulama ve Canlı Parametre Ayarı](#9-test-doğrulama-ve-canlı-parametre-ayarı)
10. [Operasyon ve İzleme Araçları](#10-operasyon-ve-izleme-araçları)

---

## 1. Sistem Mimarisi ve Veri Akışı

deosware, Autoware'in **Sensing $\rightarrow$ Perception $\rightarrow$ Localization $\rightarrow$ Planning $\rightarrow$ Control $\rightarrow$ Vehicle Interface** ayrımını izler ve tüm düğümler tek bir merkezi topic sözleşmesi (`/deos/...`, **71 topic**, Python $\leftrightarrow$ C++20 1:1 doğrulamalı) üzerinden haberleşir.

```mermaid
flowchart LR
    subgraph SENSING["1. Sensing Layer"]
        CAM["RealSense D415<br/>RGB 640x480"]
        LIDAR["SICK Multiscan165<br/>3D LiDAR (UDP/PTP)"]
        GNSS["Quectel L86<br/>NMEA GNSS"]
        IMU["STM32 9-DOF IMU<br/>(50 Hz via Bridge)"]
    end

    subgraph PERC["2. Perception & LiDAR Preprocessing"]
        HAILO["Hailo-8 Shared VDevice (ROUND_ROBIN)<br/>YOLOv8 2D + Road Segmentation"]
        subgraph CONT["deos_perception_container (C++20 Intra-Process Zero-Copy)"]
            VOXEL["deos_lidar_preprocessor<br/>FasterVoxelGrid"]
            FUSION["licam_fusion<br/>3D Frustum/Histogram Fusion"]
        end
    end

    subgraph LOC["3. Localization Layer"]
        EKF["EKF + NavSat Transform<br/>(GNSS + IMU + Wheel Twist)"]
        NDT["pcl_localization_ros2<br/>3D NDT/GICP Map Matching"]
        OSEL["odom_selector_node<br/>Level-3 Odometry Fusion"]
    end

    subgraph PLAN["4. Planning Layer"]
        MP["deos_mission_planner<br/>GeoJSON + Dijkstra"]
        BP["deos_behavior_planner<br/>Signs / Lights / Park / Slalom"]
    end

    subgraph CTRL["5. Control & Safety Layer"]
        LF["deos_trajectory_follower<br/>Lane Center Controller"]
        SM["deos_system_monitor<br/>MRM FSM + 10 Hz Heartbeat"]
        GATE["deos_vehicle_cmd_gate<br/>REP-103 Inverse-Ackermann"]
    end

    subgraph VCU["6. Vehicle Interface"]
        BRIDGE["deos-ros2-bridge<br/>(CycloneDDS <-> UDP v1.2)"]
        STM["Main STM32 VCU<br/>(500 ms Watchdog)"]
    end

    CAM --> HAILO
    LIDAR -->|fullframe| FUSION
    LIDAR -->|fullframe| VOXEL
    HAILO -->|detections_2d| FUSION
    VOXEL -->|points_downsampled| NDT
    GNSS --> EKF
    IMU --> EKF
    IMU --> NDT
    EKF --> OSEL
    NDT --> OSEL

    OSEL --> MP
    HAILO -->|lane_bounds| LF
    FUSION -->|detections_3d| BP
    HAILO -->|detections_2d| BP
    MP --> BP
    BP --> LF
    LF --> GATE
    SM -->|emergency_stop & speed_cap| GATE
    SM -->|/deos/vehicle/heartbeat 10 Hz| BRIDGE
    GATE -->|/deos/control/cmd_vel| BRIDGE
    BRIDGE <-->|Ethernet UDP| STM
```

---

## 2. Donanım, Sensör ve Ağ Topolojisi

| Bileşen | Donanım / Model | Arayüz & Adres | Önemli Detaylar |
| :--- | :--- | :--- | :--- |
| **Ana Bilgisayar** | Raspberry Pi 5 (16 GB RAM, ARM64 Cortex-A76) | Ubuntu 24.04 / Docker `host` | `rmw_cyclonedds_cpp`, 32 MB UDP kernel tamponu |
| **Yapay Zeka Hızlandırıcı** | Hailo-8 AI HAT+ (26 TOPS) | PCIe `/dev/hailo0` | `HailoRT v4.23.0`, paylaşımlı `VDevice` (`ROUND_ROBIN`) |
| **3B LiDAR** | SICK Multiscan165 | Ethernet `eth0`: LiDAR `10.10.10.211` $\rightarrow$ Pi `10.10.10.20:2115` | 16 katman 360°, host/PTP saat senkronizasyonu |
| **RGB Kamera** | Intel RealSense D415 | USB 3.1 (`/dev/bus/usb`) | `librealsense v2.56.3` (`RSUSB`), 640×480 `bgr8` |
| **GNSS** | Quectel L86 | UART/USB (`/dev/ttyUSB0`) | NMEA GGA/RMC, HDOP tabanlı dinamik kovaryans |
| **IMU & Araç Telemetrisi** | Main STM32 VCU | Ethernet `eth0`: Pi `192.168.1.20` $\leftrightarrow$ STM32 `192.168.1.10:5001` | 50 Hz 9-DOF IMU, hız, direksiyon açısı, BMS, VCU durumu |

> **Çift Alt-Ağ (Dual-Subnet) Ethernet:** Tek `eth0` arayüzü üzerinde hem SICK LiDAR alt ağı (`10.10.10.20/24`) hem de Main STM32 VCU alt ağı (`192.168.1.20/24`) birlikte tanımlanır.

---

## 3. Katmanlı Paket Yapısı (18 Paket)

```text
deosware/
├── config/
│   ├── colcon/defaults.yaml          # Release + ccache + compile_commands.json + parallel-workers=2
│   └── dds/                          # cyclonedds.xml, cyclonedds_shm.xml, roudi.toml (Iceoryx)
├── models/                           # Hailo-8 .hef modelleri (yolov8s.hef, model.hef) ve .txt sınıf listeleri
├── missions/                         # Yarışma görev GeoJSON dosyaları
├── ops/                              # Host ağ/sysctl, preflight, watchdog, web kamera/log araçları, systemd
└── src/
    ├── common/
    │   ├── deos_algorithms/          # Saf Python kural motoru, Dijkstra rota planlama ve 71-topic şeması
    │   ├── deos_cpp_common/          # Header-only C++20 topic sözlüğü, CycloneDDS QoS ve zero-copy yardımcıları
    │   ├── deos_shm_msgs/            # Iceoryx inter-process zero-copy için sabit boyutlu POD mesajlar
    │   └── deos_logging/             # Milisaniye damgalı DeosLogger + paylaşımlı Hailo-8 VDevice yöneticisi
    ├── sensing/
    │   ├── deos_camera_driver/       # Intel RealSense D415 RGB sürücüsü (realsense_camera_node)
    │   ├── deos_gnss_driver/         # Quectel L86 NMEA GNSS sürücüsü (gnss_driver_node)
    │   ├── deos_lidar_driver/        # SICK Multiscan165 sürücü launch paketi (sick_scan_xd)
    │   └── deos_lidar_preprocessor/  # C++20 Autoware FasterVoxelGridDownsampleFilter (O(N), 0-malloc)
    ├── perception/
    │   ├── deos_object_detector_2d/  # Hailo-8 YOLOv8 2B levha/ışık/nesne tespiti + canonical etiket eşleme
    │   ├── deos_road_segmentation/   # Hailo-8 şerit segmentasyonu + metrik şerit sınırları + birleşik pipeline
    │   └── licam_fusion/             # C++20 sıfır-ayırmalı 3B LiDAR-Kamera frustum/histogram füzyonu
    ├── localization/
    │   ├── pcl_localization_ros2/    # C++ 3B NDT/GICP harita lokalizasyonu (/deos/localization/odom/icp)
    │   └── deos_localization_fusion/ # EKF + NavSat + Tekerlek Twist füzyonu ve Seviye-3 odometri seçici
    ├── planning/
    │   ├── deos_mission_planner/     # GeoJSON görev okuyucu, dinamik Dijkstra yeniden planlama, tünel modu
    │   └── deos_behavior_planner/    # 3B engel + 2B levha/ışık + park/slalom + far/sinyal karar motoru
    ├── control/
    │   ├── deos_trajectory_follower/ # Şerit merkez takip kontrolcüsü (lane_follower_node)
    │   └── deos_vehicle_cmd_gate/    # Ters-Ackermann REP-103 Twist üreteci, donanım kilidi ve fren lambası
    ├── system/
    │   └── deos_system_monitor/      # Sağlık/MRM Fail-Safe FSM + 10 Hz /deos/vehicle/heartbeat watchdog
    └── launch/
        └── deos_bringup/             # Master launch (deos_system.launch.py) + 6 modüler katman launch'ı
```

---

## 4. Gerçek Zamanlı Performans ve Zero-Copy Tasarımı

- **C++20 LiDAR Ön-İşleme (`deos_lidar_preprocessor`):** Autoware'in `FasterVoxelGridDownsampleFilter` yaklaşımıyla geliştirilmiş C++20 bileşeni, ham LiDAR taramalarını ilgi alanı (ROI) ve araç gövdesi (ego-box) filtrelerinden geçirip seyreltir. Küçük ve uzak nesneleri (koni, tabela) kaybetmemek için `licam_fusion` ham nokta bulutuyla beslenmeye devam ederken, `pcl_localization_ros2` seyreltilmiş bulutu tüketerek hem ağ trafiğini hem de CPU yükünü ciddi ölçüde düşürür.
- **Tek Konteyner İçi Zero-Copy (`deos_perception_container`):** `licam_fusion_node` ve `lidar_voxel_filter_node` aynı çok iş parçacıklı bileşen konteynerinde (`component_container_mt`) çalışarak kopyasız bellek paylaşımı sağlar.
- **CycloneDDS ve QoS Politikası:** Yüksek frekanslı sensör akışlarında (LiDAR, kamera) düşük gecikme için `BEST_EFFORT`, kritik kontrol ve güvenlik komutlarında ise teslim garantisi için `RELIABLE` QoS profilleri kullanılır.
- **Paylaşımlı Hailo-8 NPU Kullanımı:** Nesne/tabela tespiti ve şerit segmentasyonu modelleri, varsayılan olarak tek bir paylaşımlı `VDevice` üzerinde donanımsal `ROUND_ROBIN` zamanlayıcıyla eşzamanlı çalıştırılır.

---

## 5. Karar ve Planlama Mekanizması

deosware, sürüş kararlarını üç katmanlı ve deterministik bir akışla üretir:

1. **Görev ve Rota Planlama (`deos_mission_planner`):** Yarışma görev noktalarını takip eder, algılanan dönüş yasakları ve trafik işaretlerine göre güzergâhı dinamik olarak günceller; tünel ve park bölgelerine giriş/çıkış durumlarını yönetir.
2. **Davranış Planlama ve Öncelik Hakemi (`deos_behavior_planner`):** 3B füzyon engelleri, 2B levha/trafik ışıkları, şerit sınırları ve gerçek araç hızını birlikte değerlendirir. Birden fazla durum aynı anda oluştuğunda yerleşik öncelik hakemi (`DecisionArbiter`) en güvenli aksiyonu seçer:
   - *Güvenlik ve donanım izinleri* her zaman en yüksek önceliğe sahiptir.
   - *Engel kaçınma, trafik ışıkları ve dur/yaya/girilmez levhaları* duruma göre yavaşlama, tam duruş veya şerit içi kaçınma manevrası üretir.
   - *Slalom ve park* görevlerinde özel yönlendirme devralınır; tünelde far, manevralarda sağ/sol sinyal ve acil duruş/park sonunda dörtlü flaşör otomatik kontrol edilir.
3. **Yörünge Takibi ve Komut Kapısı (`deos_trajectory_follower` $\rightarrow$ `deos_vehicle_cmd_gate`):** Normal sürüşte şerit merkezi takip edilir; davranış planlayıcıdan gelen acil duruş, hız tavanı veya kaçınma yönlendirmesi ile sistem denetçisinin fail-safe sınırları tek noktada birleştirilerek araca gönderilecek nihai sürüş komutu üretilir.

---

## 6. Fonksiyonel Güvenlik ve Watchdog Mimarisi

deosware, araç güvenliğini **üç bağımsız katmanda** garanti altına alır:

1. **Donanımsal Otonom Canlılık Watchdog'u (`/deos/vehicle/heartbeat`):**
   - `system_monitor_node`, ayrı bir arka plan thread'i yerine doğrudan ROS 2 ana executor timer'ından (`10 Hz` / `100 ms`) `std_msgs/msg/Empty` (`BEST_EFFORT | KEEP_LAST(1) | VOLATILE`) yayınlar.
   - `deos-ros2-bridge` bu topic'i dinleyip Main STM32'ye `DEOS_CMD_SYSTEM_HEARTBEAT` olarak iletir.
   - Otonom yığın çöker, kilitlenir veya container durursa heartbeat anında kesilir ve Main STM32 **`500 ms` içinde donanımsal `FAULT` (güvenli duruş)** moduna geçer.
2. **Yazılımsal MRM / Fail-Safe FSM (`system_monitor_node`):**
   - Kamera, LiDAR, STM32 IMU, 2B/3B algılama, planlama ve komut-hız takip hatasını `20 Hz` hızla denetler; ihlal durumunda `/deos/failsafe/out/speed_cap` ve `/deos/failsafe/out/emergency_stop` üretir.
3. **Aktüatör Güvenlik Kapısı (`vehicle_cmd_gate_node`):**
   - Main STM32'den gelen `/deos/hardware/autonomy_enable` ve `/deos/hardware/motion_enable` izinleri olmadan (veya timeout/E-Stop anında) `/deos/control/cmd_vel` komutunu sıfırlar ve fren lambasını aktif eder.

---

## 7. Koordinat Çerçeveleri (TF2) ve Sensör Kalibrasyonu

Tüm statik dönüşümler ROS REP-103 (`+X` ileri, `+Y` sol, `+Z` yukarı) standardında [sensor_kit_calibration.launch.py](src/launch/deos_bringup/launch/sensor_kit_calibration.launch.py) tarafından yayınlanır:

| Parent $\rightarrow$ Child | Translation `(x, y, z)` [m] | Rotation `(r, p, y)` / Quaternion | Açıklama |
| :--- | :---: | :---: | :--- |
| `base_link` $\rightarrow$ `laser` | `(0.95, 0.00, 1.47)` | `(0, 0, 0)` | SICK Multiscan165 montaj konumu |
| `laser` $\rightarrow$ `cloud` | `(0.00, 0.00, 0.00)` | `(0, 0, 0)` | `sick_scan_xd` nokta bulutu çerçeve takma adı |
| `base_link` $\rightarrow$ `camera_link` | `(0.95, 0.02, 1.37)` | `(0, 0, 0)` | RealSense D415 (LiDAR'ın 10 cm altında) |
| `camera_link` $\rightarrow$ `camera_color_frame` | `(0.00, 0.00, 0.00)` | `(-0.5, 0.5, -0.5, 0.5)` | ROS $\rightarrow$ Optik kamera çerçevesi (`+Z` ileri, `+Y` aşağı) |
| `base_link` $\rightarrow$ `imu_link` | `(0.00, 0.00, 0.35)` | `(0, 0, 0)` | STM32 9-DOF IMU konumu |
| `base_link` $\rightarrow$ `gps_link` | `(-0.20, 0.00, 1.45)` | `(0, 0, 0)` | Quectel L86 GNSS anten konumu |

---

## 8. Kurulum, Derleme ve Çalıştırma

### 8.1. Raspberry Pi 5 Host Ön Hazırlığı (İlk Kurulum)
```bash
# 1. Çekirdek UDP tamponlarını (32 MB) ve çift alt-ağ Ethernet IP'lerini yapılandır
sudo bash ops/scripts/configure_host_sysctl.sh
sudo bash ops/scripts/configure_ethernet_networks.sh eth0 10.10.10.20 192.168.1.20

# 2. STM32 C++ köprüsünü başlat (ayrı repo: deos-ros2-bridge)
cd ~/DEOS/deos-ros2-bridge
docker compose --env-file /dev/null -f deploy/compose.yaml up -d --build
```

### 8.2. deosware Geliştirme ve Derleme İş Akışı
`docker-compose.yml` dosyasında `./src:/ros2_ws/src` ve `./config:/ros2_ws/config` **bind-mount** olarak bağlıdır. Hazır container imajını (`deos_autonomy`) kod değişikliklerinde yeniden `docker compose build` etmeye gerek yoktur:

```bash
# Container kapalıysa imajı yeniden derlemeden başlat:
cd ~/DEOS/deosware
docker compose up -d --no-build

# Container içine gir ve yalnızca değişen paketleri derle (Release + ccache otomatiktir):
docker exec -it deos_autonomy bash
cd /ros2_ws
colcon build --packages-select deos_lidar_preprocessor deos_bringup
source install/setup.bash
```

### 8.3. Sistemi Başlatma (Konteyner İçi)
```bash
# Tam otonom yığını başlat (varsayılan: LiDAR 10.10.10.211, VoxelGrid ON, LiCam Fusion ON, Rosbag OFF)
ros2 launch deos_bringup deos_system.launch.py \
  mission_file:=/ros2_ws/missions/teknofest_gorev.geojson \
  centerlines_file:=/ros2_ws/missions/teknofest_centerlines.geojson

# Katmanları tek tek izole test etmek için:
ros2 launch deos_bringup sensor_kit_calibration.launch.py
ros2 launch deos_bringup sensing.launch.py
ros2 launch deos_bringup perception.launch.py
ros2 launch deos_bringup localization.launch.py
ros2 launch deos_bringup planning.launch.py
ros2 launch deos_bringup control.launch.py
```

**Önemli Launch Argümanları (`deos_system.launch.py`):**

| Argüman | Varsayılan | Açıklama |
| :--- | :--- | :--- |
| `lidar_hostname` / `lidar_udp_receiver_ip` | `10.10.10.211` / `10.10.10.20` | SICK Multiscan165 ve Pi `eth0` UDP hedefleri |
| `enable_voxel_downsample` | `true` | C++20 `deos_lidar_preprocessor` + `pcl_localization_ros2` otomatik yönlendirmesi |
| `enable_licam_fusion` | `true` | C++20 3B LiDAR-Kamera füzyonu |
| `enable_pcl_localization` | `true` | 3B NDT/GICP harita lokalizasyonu |
| `split_hailo_processes` | `false` | `false`: tek paylaşımlı VDevice; `true`: ayrı algılama prosesleri |
| `enable_rosbag` | `false` | `true` yapıldığında `/ros2_ws/bags/` altına zaman damgalı kayıt alır |

---

## 9. Test, Doğrulama ve Canlı Parametre Ayarı

### Birim Testleri ve Topic Sözleşmesi Doğrulaması
```bash
# Python <-> C++20 merkezi topic şeması 1:1 eşitlik kontrolü (71 topic)
python3 /ros2_ws/ops/scripts/verify_topic_contract.py

# C++20 GoogleTest paketleri (deos_cpp_common, deos_lidar_preprocessor, licam_fusion)
colcon test --packages-select deos_cpp_common deos_lidar_preprocessor licam_fusion --event-handlers console_direct+
colcon test-result --verbose
```

### Canlı Sistem Sağlık ve Performans Komutları
```bash
# ComposableNode container içeriği (/lidar_voxel_filter_node + /licam_fusion_node)
ros2 component list

# Watchdog heartbeat (10 Hz, BEST_EFFORT) ve LiDAR bant genişliği doğrulaması
ros2 topic hz /deos/vehicle/heartbeat
ros2 topic bw /deos/sensors/lidar/cloud_unstructured_fullframe
ros2 topic bw /deos/sensors/lidar/points_downsampled

# Rebuild gerekmeden çalışma anında VoxelGrid leaf_size ayarı
ros2 param set /lidar_voxel_filter_node leaf_size_x 0.20
ros2 param set /lidar_voxel_filter_node leaf_size_y 0.20
ros2 param set /lidar_voxel_filter_node leaf_size_z 0.20

# Hailo-8 saf donanım FPS testi (algılama düğümü kapalıyken)
hailortcli benchmark /ros2_ws/models/yolov8s.hef -t 15
```

---

## 10. Operasyon ve İzleme Araçları

| Betik (`ops/scripts/`) | Görevi |
| :--- | :--- |
| `configure_ethernet_networks.sh` | `eth0` arayüzüne LiDAR (`10.10.10.20/24`) ve STM32 (`192.168.1.20/24`) alt ağlarını silmeden tanımlar. |
| `configure_host_sysctl.sh` | CycloneDDS ve LiDAR UDP akışı için 32 MB Linux çekirdek soket tamponlarını ayarlar. |
| `configure_dds_env.sh` | `rmw_cyclonedds_cpp` ve opsiyonel Iceoryx `iox-roudi` ortamını yapılandırır. |
| `preflight_check.sh` | Hailo-8, RealSense, GNSS, `.hef` modelleri ve workspace kurulumunu kalkış öncesi denetler. |
| `verify_topic_contract.py` | Python ve C++20 merkezi topic şemalarının (**71 topic**) birebir eşitliğini doğrular. |
| `autostart_system.sh` | Konteyner başlangıcında ön kontrolleri yapıp MJPEG sunucusunu ve `deos_system.launch.py`'ı başlatır. |
| `system_health_watchdog.py` | Kritik düğümleri ve `deos_ros_bridge` bağlantısını izleyen host watchdog servisi. |
| `web_camera_streamer.py` | `:8080/stream` üzerinden düşük gecikmeli MJPEG kamera akışı sunar. |
| `web_log_viewer.py` | `:9000` portundan gerçek zamanlı düğüm logları ve kamera önizlemesi sağlar. |
| `benchmark_hailo_detector.py` | ROS bağımsız Hailo-8 `.hef` FPS ve sıcaklık kıyaslama aracı. |
| `install_systemd_services.sh` | `ops/systemd/` altındaki otomatik başlatma servislerini sisteme kurar. |

### Teknik Dokümantasyon (`docs/`)
- [docs/CPP_CYCLONEDDS_ICEORYX_REHBERI.md](docs/CPP_CYCLONEDDS_ICEORYX_REHBERI.md) — CycloneDDS + Iceoryx zero-copy ve C++20 performans rehberi
- [docs/LOCALIZATION_AND_PLANNING.md](docs/LOCALIZATION_AND_PLANNING.md) — EKF, NavSat, 3B NDT ve Dijkstra görev planlama mimarisi
- [docs/IYVS_karar_kontrol_guvenlik_bakim.md](docs/IYVS_karar_kontrol_guvenlik_bakim.md) — Karar, kontrol, fail-safe FSM ve bakım kılavuzu

---

## Maintainer ve Lisans

- **Maintainer:** DEOS Team
- **Lisans:** Bu proje [Apache License 2.0](LICENSE) ile lisanslanmıştır.
