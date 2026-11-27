# stm32_bridge -> Dispatcher: periyodik motor çalışma süresi ve güvenlik durumu.
# Topic: /fleet/motor_runtime (Dispatcher SQLite 'motor_runtime' tablosuna yazar).

std_msgs/Header header
string agent_id
bool hardware_mode              # true: micro-ROS/STM32, false: Gazebo simülasyonu
float64 active_time_s           # sıfır olmayan hız komutu çıkışta iken biriken süre [s]
float64 uptime_s                # köprü çalışma süresi [s]
uint32 estop_count              # kilitli E-Stop'a giriş sayısı
bool estop_latched              # şu an kilitli E-Stop'ta mı
string[] estop_sources          # aktif kaynaklar: local, fleet, mcu_heartbeat
bool cmd_watchdog_active        # komut zaman aşımı nedeniyle sıfır çıkış
bool mcu_ok                     # kalp atışı tazeliği (simülasyonda gerekmiyorsa true)
float64 cmd_vx                  # son çıkış [m/s]
float64 cmd_wz                  # son çıkış [rad/s]
