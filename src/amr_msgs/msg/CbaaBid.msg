# CBAA teklif / uzlaşma mesajı. Topic: /fleet/cbaa_bids
# Dizilerin hepsi task_ids ile aynı uzunluktadır ve aynı sırayı izler.
#
#   Yerel teklif:  c_ij = w1 * exp(-alpha * d_ij) + w2 * B_i
#   Uzlaşma:       y_ij(t) = max_{k in N_i U {i}} y_kj(t-1)

std_msgs/Header header
string agent_id                 # gönderen ajan i
uint32 iteration                # uzlaşma turu t
string[] task_ids               # j
float64[] winning_bids          # y_ij: i'nin bildiği en yüksek teklif
string[] winning_agents         # z_ij: o teklifin sahibi ("" = yok)
float64[] own_bids              # c_ij: i'nin kendi yerel teklifi
float64[] path_lengths          # d_ij [m]: Nav2 rota uzunluğu (negatif = rota yok)
