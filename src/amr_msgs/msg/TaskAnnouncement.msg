# Dispatcher'ın filoya ilan ettiği görev ("Palet 1 -> Depo A").
# Topic: /fleet/task_announcements

std_msgs/Header header                  # stamp: ilan zamanı
string task_id
geometry_msgs/PoseStamped pickup        # frame_id: "map"
geometry_msgs/PoseStamped dropoff       # frame_id: "map"
uint8 priority                          # 0 = en düşük
string description
