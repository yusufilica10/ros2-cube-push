# ISTUN — Otonom küp itme (ROS 2)

Sabit 6 × 4 m yarışma arenasında SLAM Toolbox ile haritalama, AMCL/Nav2 ile
navigasyon ve RGB kamera ile üç renkli küpün otonom teslimi. 11 Aralık 2026
tarihli iki ardışık koşuda 3/3 teslim 166,65 ve 180,66 gerçek saniyede
doğrulandı. Gazebo konum örneklerinde duvar çarpması ve görev dışı küp teması
görülmedi. Bu süre üç saniyelik hazır olma kontrolünden sonra başlar.

## Doğrulanan yazılım yığını

| Bileşen | Sürüm |
| --- | --- |
| Ubuntu | 26.04 LTS (Resolute, amd64) |
| ROS 2 | Lyrical Luth |
| Gazebo | Jetty, gz-sim 10.7.0 |
| ROS–Gazebo köprüsü | ros_gz 3.0.12 |
| SLAM Toolbox | 2.10.0 |
| Navigation2 | 1.5.3 |
| RViz | 15.3.1 |
| OpenCV / Python | 4.10.0 / 3.14 |
| İletişim | Cyclone DDS 11.0.1, rmw_cyclonedds_cpp 4.1.6 |

Ders brief’inde 24.04/Jazzy/Harmonic ve 22.04/Humble/Fortress seçenekleri
veriliyor. Ölçümler Lyrical/Jetty üzerinde alındı. Ders için sürüm kabulü
ders sorumlusuyla teyit edilmelidir.

## Yeni makinede derleme

Ubuntu 26.04 için [ROS 2 Lyrical kurulum kılavuzu](https://docs.ros.org/en/lyrical/Installation/Ubuntu-Install-Debs.html)
üzerinden ROS 2 APT deposunu ekleyin. ROS Desktop, ROS/Gazebo köprüsü ve
derleme araçlarını kurun. Paket manifestindeki SLAM Toolbox, Nav2, RViz,
Cyclone DDS, OpenCV ve diğer bağımlılıkları `rosdep` kurar.

```bash
sudo apt update
sudo apt install ros-lyrical-desktop ros-lyrical-ros-gz python3-rosdep   python3-colcon-common-extensions build-essential cmake
sudo rosdep init  # yalnızca ilk kurulumda
rosdep update
```

```bash
cd /path/to/ros2_ws
source /opt/ros/lyrical/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select cube_push_sim
source ./env.sh
```

Cyclone DDS gerekir. Bu makinede proje içine kuruldu. Yeni bilgisayarda:

```bash
sudo apt install ros-lyrical-rmw-cyclonedds-cpp
```

Sudo kullanmadan resmi paketleri çalışma alanına açmak için alternatif:

```bash
bash tools/install_middleware_local.sh
```

`env.sh` yerel kurulumu otomatik bulur; `.vendor/` Git deposuna girmez.

Her yeni terminalde `source ./env.sh`
çalıştırın; ROS 2, çalışma alanı ve proje iletişim ayarlarını (domain 47, Cyclone DDS) yükler. Python çalıştırılabilirlerinde değişiklikten sonra yeniden derleyin;
CMake RENAME ile kurulan dosyalar symlink-install'da da kopyalanabilir.

## Bu bilgisayarda yerel kurulumla açma

Bu bölüm mevcut Linux kullanıcı kurulumu içindir. Kaynak arşiviyle birlikte
dağıtılan bağımlılıklar üstteki standart kurulum yoluyla kurulur.

```bash
cd ~/Downloads/rosros/ros2_ws
python3 tools/stop_simulation.py
.vendor/lyrical/run env QT_QPA_PLATFORM=xcb ros2 launch cube_push_sim competition.launch.py
```

İkinci terminalde aynı dizine geçin. Nav2 hazır mesajından sonra:

```bash
.vendor/lyrical/run ros2 service call /mission/start std_srvs/srv/Trigger '{}'
.vendor/lyrical/run ros2 topic echo /mission/status --field data --full-length
```

## Tek komutla hazırlık

Önceki simülasyon, SLAM, Nav2, WASD ve görev süreçlerini kapatın. Aynı dünyayı
iki kere açmayın. Workspace kökünde:

```bash
python3 tools/stop_simulation.py
source ./env.sh
ros2 launch cube_push_sim competition.launch.py
```

Kapatma aracı yalnızca bu çalışma alanının süreçlerini ve onların alt süreçlerini
hedefler; önceki koşudan kalan Gazebo görüntüleyicilerini de kapatır. Listeyi
değişiklik yapmadan görmek için `python3 tools/stop_simulation.py --dry-run` kullanın.

Simülasyonda saat dağıtımı 50 Hz, teker eklem yayını 20 Hz ile sınırlıdır;
fizik adımı ve sensör ölçüm sıklıkları korunur.

Nav2, sensörler yayın yapmaya başladıktan sonra otomatik hazırlanır. Görev
kendiliğinden başlamaz. RViz'de harita ve başlangıç konumunu kontrol edin.
Sensörler ayrı ekransız sunucuda, Gazebo görüntüleyicisi küçük OGRE penceresinde
çalışır. Yazılımsal görüntüleme ve tek iş parçacığı ayarları otomatik uygulanır.
Gerekirse aynı ayarı açıkça vermek için:

```bash
LIBGL_ALWAYS_SOFTWARE=1 ros2 launch cube_push_sim competition.launch.py
```

İşlem yükünü azaltan ekransız test:

```bash
LIBGL_ALWAYS_SOFTWARE=1 EGL_PLATFORM=surfaceless ros2 launch cube_push_sim competition.launch.py headless:=true rviz:=false
```

### Görevi başlat / durdur

```bash
ros2 service call /mission/start std_srvs/srv/Trigger '{}'
ros2 topic echo /mission/status --field data --full-length
```

Acil durdurma:

```bash
ros2 service call /mission/stop std_srvs/srv/Trigger '{}'
```

Görev başladıktan sonra WASD, RViz hedefleri veya Gazebo poz değiştirme
kullanmayın. Test bittiğinde yeni deneme için tüm simülasyonu sıfırdan başlatın.
Süre hazırlık tamamlandıktan sonra başlar; 480 saniye duvar saatiyle sınırlıdır.
Sonuç `/tmp/cube_mission_latest.json` dosyasına yazılır; geçmiş testleri korumak
istiyorsanız bunu her yeni denemeden önce başka bir ada kopyalayın.

### Kamera

```bash
ros2 run rqt_image_view rqt_image_view /perception/debug_image
ros2 topic echo /perception/cubes --once --field data --full-length
```

320×240 RGB ve canlı CameraInfo kullanılır. Kamera üst yüzeyden konum hesaplar;
kısmen kesilen, örtülen veya beklenen 18 cm kareye uymayan yüzeyleri reddeder.
Gövde dönüşümü görüntü zamanından, AMCL map–odom düzeltmesi güncel TF’den
alınır; gerekli TF yoksa map konumu null olur. Yöntem düz zemin, bilinen küp ölçüsü ve bu dünyanın aydınlatmasına
bağlıdır. Gazebo nesne pozları görev algoritmasına verilmez.

## Bileşenleri ayrı açma

- `ros2 launch cube_push_sim sim.launch.py`
- `ros2 launch cube_push_sim mapping.launch.py` (yalnızca haritalamada)
- `ros2 run cube_push_sim teleop_wasd` (yalnızca hazırlık/haritalama)
- `ros2 launch cube_push_sim navigation.launch.py` (SLAM kapalı olmalı)
- `ros2 launch cube_push_sim perception.launch.py viewer:=true`

W/S ileri–geri 0.8 m/s, A/D dönüş 1.1 rad/s; boşluk dur, Q çıkış.
Tuş tekrarı kesildiğinde hız sıfırlanır. Nav2'nin hızı WASD'den bağımsızdır.
LiDAR 0.25 m yüksekte olduğundan 0.18 m küpleri görmemesi doğrudur.

Haritalama tamamlanınca:

```bash
mkdir -p maps
ros2 run nav2_map_server map_saver_cli -f "$PWD/maps/arena_new" --ros-args -p use_sim_time:=true -p map_subscribe_transient_local:=true
```

Varsayılan navigasyon haritası öğrencinin oluşturduğu gerçek SLAM kaydı
`src/cube_push_sim/maps/arena_check_20261122_153109.yaml` dosyasıdır.
Başlangıcı (0,0,0), Gazebo karşılığı (-2.4,-1.4,0). Başka bir SLAM haritasına
geçerseniz hedeflerin harita koordinatları için ötelemeyi tekrar kontrol edin.
`maps/arena_reference.yaml` ayrıca plandan türetilmiş bir referanstır; SLAM
başarısının kanıtı değildir ve görevde kullanılmaz.

## Testler ve kanıtlar

```bash
source ./env.sh
colcon test --packages-select cube_push_sim
colcon test-result --verbose
python3 src/cube_push_sim/test/check_clock_throttle.py
gz sdf -k src/cube_push_sim/worlds/competition.sdf
ros2 run cube_push_sim evaluate_run --output /tmp/physical_delivery_check.json
```

`evaluate_run` bağımsız test aracıdır. Gazebo gerçek pozlarından küpün sekiz
köşesinin eşleşen hedef sınırları içinde olduğunu kontrol eder; görev kodu bu
veriyi okumaz. Sayaç yalnızca merkez konumuna bakmaz.

Doğrulanmış kontroller: paket derlemesi, SDF/URDF dönüşümü, renk/üst yüzey
geometrisi ve sınır testleri; kayıtlı haritada kısa Nav2 hedefi. Son tamamlanan üç küplük
fizik testinde 3/3 teslim 381,58 gerçek saniyede doğrulandı (Gazebo açık, RViz kapalı).
Bu sonuç tek tam koşunun kanıtıdır. Güncel ayrıntılar ve bağımsız kontrol:
`docs/VALIDATION.md`.
Eski ön kamera örneği `docs/cube_detection_live.png`, kısa Nav2 action çıktısı
`docs/nav2_first_goal_test.txt`. Mimari: `docs/ARCHITECTURE.md`.

## Kaynaklar

- Verilen ISTUN_CSE412_BYM412_Simulation_Competition_EN.pdf
- https://github.com/gazebosim/ros_gz
- https://gazebosim.org/docs/jetty/ros_installation/
- Kurulu nav2_bringup Lyrical nav2_params.yaml (Apache-2.0): Nav2 ayarlarının başlangıç kaynağı
- https://github.com/ros-navigation/navigation2

24 Kasım görüntülü sürüm yedeği: `artifacts/cube_push_sim_gui_20261124.zip`.
Eski `cube_push_sim_20261124.zip`, önceki ekransız test sürümüdür.

Güncel tam koşu kanıtı: `docs/runs/red_safe_full/`. Kırmızı yeşilin solundan
geçer; teslim edilmiş alanlar ayrılır ve ara hedeflerde frenlenir. Gerçek
kamera karesiyle yan yüzey maskesi hatası regresyon testine alınmıştır.
Rapor taslağı: `output/pdf/ROS2_Kup_Itme_Teknik_Rapor_Taslak.pdf`.
Ekip alanları ve gerçek RViz ekran görüntüsü teslim öncesi tamamlanmalıdır.


## Tam koşu sonuçları

| Koşu | Teslim | Görev süresi | En küçük robot–duvar aralığı |
| --- | ---: | ---: | ---: |
| 11 Aralık, düzeltme sonrası | 3/3 | 166,65 s | 15,3 cm |
| 11 Aralık, sıfırdan tekrar | 3/3 | 180,66 s | 5,7 cm |

Aralık, örneklenen Gazebo pozlarından robot ve duvar geometrileriyle
hesaplanan en küçük ayırıcı eksen mesafesidir. Bağımsız teslim kontrolü
her küpün sekiz köşesini eşleşen hedefin sınırlarıyla karşılaştırır.
