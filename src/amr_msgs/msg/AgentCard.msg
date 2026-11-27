# Agent Card (A2A uyumlu): bir ajanın anlık kapasite ve konum özeti.
# Topic: /fleet/agent_cards (tüm ajanlar ve Dispatcher dinler).
# Tipli alanlar ROS 2 tarafında doğrudan kullanılır; card_json aynı bilginin
# JSON gösterimidir (A2A / V2V ve SQL loglama için).

uint8 STATE_IDLE = 0
uint8 STATE_BUSY = 1
uint8 STATE_CHARGING = 2
uint8 STATE_ERROR = 3
uint8 STATE_ESTOP = 4

std_msgs/Header header          # frame_id: "map", stamp: sim zamanı
string agent_id                 # "amr_1", "amr_2"
geometry_msgs/Pose2D pose       # map çerçevesinde x [m], y [m], theta [rad]
float32 battery                 # B_i, normalize [0.0, 1.0]
uint8 state                     # STATE_* sabitlerinden biri
string current_task_id          # boş = görev yok
string card_json                # {"agent_id":..,"pose":{..},"battery":..,"state":..,"current_task_id":..}
