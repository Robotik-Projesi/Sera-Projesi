# Sera Olgunluk Tarayıcısı Robotu

## Ekip
    |      Üye       | Öğrenci No |             Vize Görevi              |                         Final Görevi                              |
    |----------------|------------|--------------------------------------|-------------------------------------------------------------------|
    | Hacer Cansevdi | 1306220064 | LiDAR, robot gövdesi, launch         | Altyapı, SLAM, mapping launch, harita, README                     |
    | Edanur Çınar   | 1306220037 | Kamera, sera dünyası, domates sayımı | Final dünyaları, AMCL, konumlama testleri                         |
    | Hicran Demir   | 1306220039 | IMU, bumper, davranış entegrasyonu   | Nav2 parametreleri, navigation launch, hedefler, engelden kaçınma |

## Gereksinimler
Ubuntu 26.04, ROS 2 Lyrical, Gazebo Jetty

## Kurulum
ROS 2 Lyrical'ı resmi sayfadaki adımlarla kurun (apt deposu + ros-lyrical-desktop), sonra:

    sudo apt install ros-lyrical-ros-gz ros-lyrical-xacro \
      ros-lyrical-robot-state-publisher ros-lyrical-joint-state-publisher-gui \
      ros-lyrical-teleop-twist-keyboard python3-colcon-common-extensions \
      ros-lyrical-slam-toolbox ros-lyrical-nav2-bringup \
      ros-lyrical-nav2-map-server ros-lyrical-nav2-simple-commander

## Derleme
    mkdir -p ~/ws/src && cd ~/ws/src
    git clone https://github.com/Robotik-Projesi/Sera-Projesi.git my_robot_pkg
    cd ~/ws && colcon build --symlink-install
    source install/setup.bash

## Vize: Çalıştırma
    ros2 launch my_robot_pkg sim.launch.py

`sim.launch.py` içindeki `behavior_node` robotu otomatik sürer (`/cmd_vel`'in tek yayıncısı).
`behavior_node` çalışırken `/cmd_vel`'e yayın yapan başka bir düğüm (ör. teleop)
çalıştırmayın (iki yayıncı `/cmd_vel`'i çakıştırır).

`sim.launch.py` yalnızca vize içindir (`greenhouse.sdf`, `behavior_node`, `tomato_counter`).
`mapping.launch.py` veya `navigation.launch.py` ile aynı anda çalıştırmayın.

## Vize: Topic'ler
| Topic | Tip | Yayınlayan | Dinleyen |
|-------|-----|------------|----------|
| `/scan` | LaserScan | Gazebo (LiDAR) | behavior_node |
| `/odom` | Odometry | Gazebo | behavior_node |
| `/camera/image_raw` | Image | Gazebo (kamera) | tomato_counter |
| `/imu` | Imu | Gazebo | behavior_node |
| `/bumper` | ros_gz_interfaces/Contacts | Gazebo | behavior_node |
| `/ripe_count` | Int32 | tomato_counter | izleme |
| `/behavior_state` | String | behavior_node | izleme |
| `/cmd_vel` | Twist | yalnızca behavior_node | Gazebo |

## Vize: Davranış Mantığı
`behavior_node` her turda şu sırayla bakar, ilk komut veren kazanır:
1. `bumper_recovery`: çarpma olursa geri çekilir, sonra LiDAR şerit takibine yanal ofset verir
2. `tilt_guard`: IMU eğimi eşiği aşarsa durur; eğimde yavaşlatır (rampada durdurmaz)
3. `lidar_navigation`: şerit takibi ve engelden kaçış
4. varsayılan: ileri git

Eşikler `config/behavior_params.yaml` içindedir. Aktif davranışı canlı görmek için:

    ros2 topic echo /behavior_state

## Final: Haritalama, Konumlama ve Navigasyon
Derleme bölümündeki adımlardan sonra:

### Haritalama
Her yeni terminalde önce `source ~/ws/install/setup.bash` çalıştırın.

Terminal 1:

    ros2 launch my_robot_pkg mapping.launch.py

Terminal 2 (teleop):

    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.2 -p turn:=0.4

Harita tamamlanınca, launch açıkken Terminal 3'te kaydedin ve yeniden derleyin:

    cd ~/ws/src/my_robot_pkg
    ros2 run nav2_map_server map_saver_cli -f maps/greenhouse_map --ros-args -p use_sim_time:=true
    cd ~/ws && colcon build --symlink-install

### Konumlama ve navigasyon
    ros2 launch my_robot_pkg navigation.launch.py

- AMCL başlangıç pozunu kendisi yükler.
- **Yanlış başlangıç pozu testi:** RViz'de *2D Pose Estimate* ile robotu yanlış bir yere koyun, robotu sürüp `/particle_cloud`'u izleyin. Toparlanmazsa doğru pozu yine *2D Pose Estimate* ile verin.

### Hedefler
Robot konumlandıktan sonra:

    ros2 run my_robot_pkg goal_sender

`config/goals.yaml`'daki dört hedefe sırayla gider (dünya koordinatları):

| Sıra | Ad | x | y | yaw |
|---|---|---|---|---|
| 1 | salon_uzak_uc | 5.5 | 0.6 | 3.1416 |
| 2 | salon_giris_sag | -0.2 | -0.8 | 3.1416 |
| 3 | kontrol_odasi | -5.3 | -1.15 | 3.1416 |
| 4 | depo | -4.75 | 1.05 | 1.5708 |

### Engelden kaçınma
`greenhouse_nav.sdf`'te haritada olmayan bir engel (`nav_obstacle`, x = -1.0, y = -0.8) vardır; 2. hedeften sonraki yol bu engelin üzerinden geçer.

### Dünyalar
| Dosya | Kullanım |
|---|---|
| `greenhouse.sdf` | Vize |
| `greenhouse_final.sdf` | Haritalama |
| `greenhouse_nav.sdf` | Navigasyon (final + yeni engel) |

### Topic'ler
| Topic | Tip | Yayınlayan |
|-------|-----|------------|
| `/scan` | sensor_msgs/LaserScan | Gazebo LiDAR |
| `/odom` | nav_msgs/Odometry | Gazebo DiffDrive |
| `/cmd_vel` | geometry_msgs/Twist | teleop (haritalama), Nav2 (navigasyon) |
| `/tf`, `/tf_static` | tf2_msgs/TFMessage | DiffDrive, robot_state_publisher, slam_toolbox/amcl |
| `/clock` | rosgraph_msgs/Clock | Gazebo |
| `/map` | nav_msgs/OccupancyGrid | slam_toolbox / map_server |
| `/particle_cloud` | nav2_msgs/ParticleCloud | amcl |
| `/plan` | nav_msgs/Path | planner_server (global plan) |
| `/controller_server/optimal_path` | nav_msgs/Path | controller_server, MPPI (local plan) |
| `/global_costmap/costmap`, `/local_costmap/costmap` | nav_msgs/OccupancyGrid | costmap'ler |

### TF ağacı
`map → odom` (slam_toolbox / amcl) → `base_link` (DiffDrive) → `lidar_link` (robot_state_publisher)
