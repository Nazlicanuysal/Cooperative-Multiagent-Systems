# Kilitlenme / çatışma olayı (DRPA düğümü ve Dispatcher). Topic: /fleet/deadlock_events
# Dispatcher bu olayları SQLite 'deadlock_events' tablosuna yazar.

uint8 TRAP = 0          # I_trap = 1 (stall veya livelock tespit edildi)
uint8 CONFLICT = 1      # d_12 < conflict_distance: öncelik kararı verildi
uint8 CLEAR = 2         # çatışma bitti (d_12 > clear_distance veya diğeri görevsiz)
uint8 OVERRIDE = 3      # merkezi /fleet/deadlock_override çağrısı
uint8 COMMAND = 4       # ajan bir DeadlockOverride komutunu uyguladı

uint8 ACTION_NONE = 255 # action alanı kullanılmıyorsa

std_msgs/Header header
string agent_id                 # olayı yaşayan / komutu alan ajan
string other_agent_id           # çatışmadaki diğer ajan (yoksa boş)
uint8 event                     # yukarıdaki olay sabitleri
uint8 action                    # DeadlockOverride.Request sabitleri (HOLD/RELEASE/YIELD/REPLAN) veya ACTION_NONE
string reason                   # "stall", "livelock", "priority", "operator"...
geometry_msgs/Pose2D pose       # olay anında ajan konumu (map)
float64 distance                # d_12 [m] (çatışmada) veya pencere içi net yer değiştirme
