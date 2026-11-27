# stm32_bridge

`twist_mux` ile tekerlek sürücüsü arasındaki **güvenlik köprüsü**.
Simülasyonda Gazebo `diff_drive` eklentisini, donanımda **Raspberry Pi 4 → micro-ROS
(UART 921600 baud, 50 Hz) → STM32F407G-DISC1 (FreeRTOS + 200 Hz PID + IWDG)** zincirini sürer.

```
velocity_smoother -> twist_mux -> /amr_X/cmd_vel_mux -> stm32_bridge -> /amr_X/cmd_vel
                        ^ locks: e_stop (255), estop_lock (255)
```

## Güvenlik davranışı (`bridge_core.py`, ROS bağımsız, `pytest`)

| İşlev | Davranış |
|---|---|
| Kilitli E-Stop (ISO 13850) | `/amr_X/e_stop` (`std_msgs/Bool`), `/fleet/estop` (`amr_msgs/FleetEStop`, RELIABLE + TRANSIENT_LOCAL) veya donanımda MCU kalp atışı kaybı → çıkış **anında** `(0, 0)` ve kilitli |
| Serbest bırakma | `reset_policy: manual` (varsayılan): **tüm kaynaklar `false`** olduktan sonra `ros2 service call /amr_X/reset_estop std_srvs/srv/Trigger`. Kaynak aktifken reset reddedilir. `auto_on_clear`: tüm kaynaklar `false` olunca kendiliğinden |
| Komut watchdog'u | `cmd_watchdog_timeout` (sim 0.5 s, donanım 0.25 s) içinde `cmd_vel_mux` gelmezse sıfır |
| MCU watchdog'u | `require_mcu_heartbeat` (sim `False`, donanım `True`): `mcu_heartbeat_timeout` (0.3 s) aşılırsa kilitli E-Stop (`mcu_heartbeat` kaynağı) |
| Hız kırpma | `min_vx ≤ vx ≤ max_vx` (−0.15 … 0.65 m/s), `|wz| ≤ max_wz` (1.9 rad/s); NaN/inf → sıfır |
| Motor çalışma süresi | Çıkış sıfırdan farklıyken geçen süre birikir; `/fleet/motor_runtime` (1 Hz) → Dispatcher → SQLite `motor_runtime` |

Çıkış `output_rate` (50 Hz) ile **sürekli** yayınlanır; sıfır komut da tekrarlanır
(Gazebo `diff_drive` ve STM32 tarafı son komutu tutar).

## Topic / servis sözleşmesi

| Ad | Tip | Yön | Açıklama |
|---|---|---|---|
| `/amr_X/cmd_vel_mux` | `geometry_msgs/Twist` | twist_mux → köprü | ham komut |
| `/amr_X/cmd_vel` | `geometry_msgs/Twist` | köprü → Gazebo / **STM32** | güvenli komut, 50 Hz |
| `/amr_X/e_stop` | `std_msgs/Bool` | operatör / **STM32 EXTI** → köprü + twist_mux | yerel E-Stop |
| `/fleet/estop` | `amr_msgs/FleetEStop` | Dispatcher → köprü | global E-Stop (`/fleet/set_estop`) |
| `/amr_X/mcu_heartbeat` | `std_msgs/UInt32` | **STM32** → köprü | sayaç, ≥ 10 Hz, best effort |
| `/amr_X/estop_lock` | `std_msgs/Bool` (latched) | köprü → twist_mux | kilit durumu (öncelik 255) |
| `/amr_X/estop_state` | `amr_msgs/FleetEStop` (latched) | köprü → Agent Card / CBAA | `engaged`, aktif kaynaklar |
| `/fleet/motor_runtime` | `amr_msgs/MotorRuntime` | köprü → Dispatcher | çalışma süresi + güvenlik durumu |
| `/amr_X/reset_estop` | `std_srvs/Trigger` | operatör → köprü | kilidi açar |

### STM32 (micro-ROS) tarafı beklentileri
- Düğüm adı `stm32_motor`, isim uzayı `amr_X` (ör. `rclc_node_init_default(&node, "stm32_motor", "amr_1", &support)`).
- Abonelik: `cmd_vel` (`geometry_msgs/Twist`, best effort) → diferansiyel kinematik → 200 Hz PID.
- Yayın: `mcu_heartbeat` (`std_msgs/UInt32`, ≥ 10 Hz), `e_stop` (`std_msgs/Bool`; limit switch /
  ultrasonik EXTI kesmesinde **önce motorları donanımda durdurur**, sonra `true` yayınlar).
- MCU tarafı güvenlik: 250 ms boyunca `cmd_vel` gelmezse motorlar durur; IWDG ~100 ms.
  Köprünün yazılım watchdog'u (0.25 s) bunun **yedeğidir**, yerine geçmez.

## Kullanım

Simülasyon (köprüyü `launch_sim.launch.py` başlatır, `hardware_mode: False`):
```bash
ros2 launch rob_one launch_sim.launch.py
ros2 topic pub --once /amr_1/e_stop std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /amr_1/e_stop std_msgs/msg/Bool "{data: false}"
ros2 service call /amr_1/reset_estop std_srvs/srv/Trigger
ros2 run stm32_bridge bridge_safety_test      # canlı güvenlik testi
```

Donanım (RPi 4):
```bash
ros2 launch stm32_bridge bridge.launch.py robots:=amr_1 hardware_mode:=true \
    start_agent:=true serial_device:=/dev/ttyACM0 baudrate:=921600
```

### micro-ROS agent kurulumu
`micro_ros_agent` bu geliştirme makinesinde kurulu değildir. RPi 4 üzerinde:
```bash
mkdir -p ~/uros_ws/src && cd ~/uros_ws/src
git clone -b humble https://github.com/micro-ROS/micro_ros_setup.git
cd .. && rosdep install --from-paths src -y && colcon build && source install/setup.bash
ros2 run micro_ros_setup create_agent_ws.sh && ros2 run micro_ros_setup build_agent.sh
```
Agent bulunamazsa `bridge.launch.py` uyarı verir; köprü kalp atışı alamadığı için
**kilitli E-Stop'ta kalır** (güvenli varsayılan).
