# DEOS — Autoware Tipi Deterministik Otonom Araç Yazılım Yığını

Raspberry Pi 5 + Hailo-8 AI HAT üzerinde **ROS 2 Jazzy** ve **Eclipse CycloneDDS** ile çalışan, `deos-ros2-bridge` (STM32 VCU UDP Binary Protokol Köprüsü) ile tam entegre Autoware katmanlı otonom sürüş sistemi.

---

## Autoware Katmanlı Paket Yapısı (`src/`)

```text
src/
├── common/
│   ├── deos_algorithms/            # Saf Python kural motoru, Dijkstra rota planlama ve merkezi topic şeması
│   ├── deos_cpp_common/            # Header-only C++20 topic şeması, CycloneDDS/Iceoryx QoS ve zero-copy yardımcıları
│   ├── deos_shm_msgs/              # Sabit boyutlu Iceoryx zero-copy mesaj tipleri
│   └── deos_logging/               # Milisaniye damgalı DeosLogger + paylaşımlı Hailo-8 VDevice (ROUND_ROBIN) yöneticisi
├── sensing/
│   ├── deos_camera_driver/         # Intel RealSense D415 RGB kamera sürücüsü (realsense_camera_node)
│   ├── deos_gnss_driver/           # Quectel L86 NMEA GNSS sürücüsü, HDOP kovaryanslı (gnss_driver_node)
│   └── deos_lidar_driver/          # SICK Multiscan165 3B LiDAR, host saat senkronizasyonlu (sick_multiscan.launch.py)
├── perception/
│   ├── deos_object_detector_2d/    # Hailo-8 YOLOv8 2B levha/ışık/nesne tespiti (yolo_detector_2d_node)
│   ├── deos_road_segmentation/     # Hailo-8 şerit segmentasyonu + metrik şerit sınırları + birleşik Hailo yürütücüsü
│   └── licam_fusion/               # C++20 zero-allocation 3B LiDAR-Kamera füzyonu (licam_fusion::FusionNode)
├── localization/
│   ├── pcl_localization_ros2/      # C++ 3B NDT/GICP harita lokalizasyonu (/deos/localization/odom/icp + map->odom TF)
│   └── deos_localization_fusion/   # EKF + NavSat + Tekerlek Hızı füzyonu ve Seviye-3 odometri seçici (odom_selector_node)
├── planning/
│   ├── deos_mission_planner/       # GeoJSON görev okuyucu, kısıtlı Dijkstra yeniden planlama ve tünel takibi
│   └── deos_behavior_planner/      # licam_fusion 3B engeller + 2B levha/ışık + park/slalom + far/sinyal karar motoru
├── control/
│   ├── deos_trajectory_follower/   # Şerit merkez takip kontrolcüsü (lane_follower_node)
│   └── deos_vehicle_cmd_gate/      # Ters-Ackermann REP-103 Twist üreteci, güvenlik kapısı ve fren lambası
├── system/
│   └── deos_system_monitor/        # Sensör, 3B füzyon, planlama ve hız takip hatası denetçisi (system_monitor_node)
└── launch/
    └── deos_bringup/               # Modüler Autoware launch paketi (deos_system.launch.py + 6 alt katman launch dosyası)
```

---

## Hızlı Başlangıç

```bash
# 1. Host çekirdek UDP tamponlarını ve çift alt-ağ Ethernet IP'lerini ayarla (Pi üzerinde)
sudo bash ops/scripts/configure_host_sysctl.sh
sudo bash ops/scripts/configure_ethernet_networks.sh eth0 192.168.0.10 192.168.1.20

# 2. STM32 C++20 köprüsünü başlat (deos-ros2-bridge klasöründe)
cd ../deos-ros2-bridge
git submodule update --init --recursive
docker compose -f deploy/compose.yaml up -d --build

# 3. DEOS Otonom sürüş yığınını derle ve başlat
cd ../DEOS_MimariDev
docker compose build
docker compose -f docker-compose.yml -f ops/compose/docker-compose.autostart.yml up -d
```

---

## Modüler Başlatma Komutları (Konteyner İçi)

```bash
# Tüm sistemi başlat
ros2 launch deos_bringup deos_system.launch.py \
  mission_file:=/ros2_ws/missions/mission.geojson \
  centerlines_file:=/ros2_ws/missions/centerlines.geojson

# Katmanları tek tek test etmek için:
ros2 launch deos_bringup sensor_kit_calibration.launch.py
ros2 launch deos_bringup sensing.launch.py
ros2 launch deos_bringup perception.launch.py
ros2 launch deos_bringup localization.launch.py
ros2 launch deos_bringup planning.launch.py
ros2 launch deos_bringup control.launch.py
```

---

## Operasyon Betikleri (`ops/scripts/`)

| Betik | Görevi |
| :--- | :--- |
| `configure_ethernet_networks.sh` | `eth0` arayüzüne silmeden hem LiDAR (`192.168.0.10/24`) hem STM32 (`192.168.1.20/24`) IP'lerini tanımlar. |
| `configure_host_sysctl.sh` | CycloneDDS ve LiDAR/UDP paketleri için 32 MB Linux çekirdek soket tamponlarını ayarlar. |
| `configure_dds_env.sh` | `rmw_cyclonedds_cpp` ve opsiyonel Iceoryx `iox-roudi` ortamını kurar. |
| `preflight_check.sh` | Hailo-8, RealSense, GNSS, model dosyaları ve workspace derleme durumunu doğrular. |
| `autostart_system.sh` | Konteyner başlangıcında ön kontrolleri yapıp MJPEG sunucusunu ve `deos_system.launch.py`'ı başlatır. |
| `compose_up.sh` | Docker Compose ile otonom yığını ayağa kaldırır. |
| `system_health_watchdog.py` | Kritik Autoware düğümlerini ve `deos_ros_bridge` bağlantısını izleyen host watchdog servisi. |
| `verify_topic_contract.py` | Python ve C++20 merkezi topic şemalarının (`69 topic`) bire bir eşitliğini doğrular. |
| `web_camera_streamer.py` | `:8080/stream` üzerinden canlı MJPEG kamera yayını sunar. |
| `web_log_viewer.py` | `:9000` portundan gerçek zamanlı düğüm loglarını ve kamera akışını gösteren web arayüzü. |
| `benchmark_hailo_detector.py` | ROS bağımsız Hailo-8 `.hef` FPS ve sıcaklık test aracı. |
| `install_systemd_services.sh` | `systemd` otomatik başlatma birimlerini kurar. |
