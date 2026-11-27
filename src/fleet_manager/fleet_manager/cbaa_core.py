"""
CBAA (Consensus-Based Auction Algorithm) çekirdeği - ROS bağımsız.

Rapordaki denklemler birebir:

    Yerel teklif:   c_ij = w1 * exp(-alpha * d_ij) + w2 * B_i
    Uzlaşma:        y_ij(t) = max_{k in N_i U {i}} y_kj(t-1)

d_ij : Nav2 rota uzunluğu [m] (ajan i -> görev j'nin alış noktası).
B_i  : ajanın normalize batarya seviyesi [0, 1].

Eşitlik kuralı: aynı teklifte agent_id'si sözlük sırasına göre küçük olan
kazanır. Böylece tüm ajanlar aynı veriyle aynı kazananı seçer.

Her ajan aynı anda en fazla bir görev üstlenir (CBAA, Choi-Brunet-How 2009).
"""

import math

BID_EPS = 1e-9


def local_bid(d_ij, battery, w1, w2, alpha):
    """
    Return c_ij = w1 * exp(-alpha * d_ij) + w2 * B_i.

    Rota yoksa (d_ij < 0, NaN veya sonsuz) teklif 0.0'dır: negatif mesafe
    üstel terime sokulursa ulaşılamayan görev en yüksek skoru alırdı.
    B_i [0, 1] aralığına kırpılır.
    """
    if d_ij is None or not math.isfinite(d_ij) or d_ij < 0.0:
        return 0.0
    b = min(max(float(battery), 0.0), 1.0)
    return w1 * math.exp(-alpha * d_ij) + w2 * b


def path_length(points):
    """Return the length of a polyline given as [(x, y), ...]."""
    total = 0.0
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        total += math.hypot(x1 - x0, y1 - y0)
    return total


def outbids(bid_a, agent_a, bid_b, agent_b):
    """Return True if (bid_a, agent_a) beats (bid_b, agent_b)."""
    if not agent_a or bid_a <= 0.0:
        return False
    if not agent_b:
        return True
    if bid_a > bid_b + BID_EPS:
        return True
    if abs(bid_a - bid_b) <= BID_EPS:
        return agent_a < agent_b
    return False


def consensus(task_ids, vectors, eligible=None):
    """
    Max-consensus over N_i U {i}: y_ij(t) = max_k y_kj(t-1).

    vectors : her biri (y: dict task->bid, z: dict task->agent) olan liste;
              ajanın kendi vektörü ve komşularının son vektörleri.
    eligible: verilirse, kazananı bu kümede olmayan girdiler yok sayılır
              (artık teklif veremeyen / bağlantısı kopan ajanın bayat
              teklifleri uzlaşmayı kilitlemesin).
    Döndürür: (y, z) sözlükleri.
    """
    y_out, z_out = {}, {}
    for j in task_ids:
        best_y, best_z = 0.0, ''
        for y, z in vectors:
            agent = z.get(j, '')
            bid = y.get(j, 0.0)
            if eligible is not None and agent not in eligible:
                continue
            if outbids(bid, agent, best_y, best_z):
                best_y, best_z = bid, agent
        y_out[j], z_out[j] = best_y, best_z
    return y_out, z_out


class CbaaState:
    """Bir ajanın CBAA durumu: görevler, c_ij, y_ij, z_ij ve atama x_ij."""

    def __init__(self, agent_id):
        self.agent_id = agent_id
        self.tasks = []        # açık görevler (ilan sırası)
        self.c = {}            # c_ij  (kendi yerel teklifi)
        self.d = {}            # d_ij  (rota uzunluğu, -1 = rota yok)
        self.y = {}            # y_ij  (bilinen en yüksek teklif)
        self.z = {}            # z_ij  (o teklifin sahibi)
        self.assigned = None   # x_ij = 1 olan görev j (en fazla bir tane)

    # ------------------------------------------------------------------ görevler
    def add_task(self, task_id):
        if task_id not in self.tasks:
            self.tasks.append(task_id)
            self.y[task_id] = 0.0
            self.z[task_id] = ''

    def remove_task(self, task_id):
        if task_id in self.tasks:
            self.tasks.remove(task_id)
        for table in (self.c, self.d, self.y, self.z):
            table.pop(task_id, None)
        if self.assigned == task_id:
            self.assigned = None

    def set_bid(self, task_id, d_ij, battery, w1, w2, alpha):
        self.d[task_id] = d_ij if (d_ij is not None and d_ij >= 0.0) else -1.0
        self.c[task_id] = local_bid(d_ij, battery, w1, w2, alpha)

    def clear_bids(self):
        self.c.clear()
        self.d.clear()

    # ----------------------------------------------------------------- 1. faz
    def auction(self, can_bid):
        """
        Atanmamışsa, y'yi geçebildiği görevlerden c_ij'si en yüksek olanı seç.

        Döndürür: yeni seçilen görev ya da None.
        """
        if not can_bid:
            self.release_own()
            return None
        if self.assigned is not None:
            return None
        best = None
        for j in self.tasks:
            c = self.c.get(j)
            if c is None or c <= 0.0:
                continue
            if not outbids(c, self.agent_id, self.y.get(j, 0.0), self.z.get(j, '')):
                continue
            if best is None or c > self.c[best] + BID_EPS:
                best = j
        if best is not None:
            self.assigned = best
            self.y[best] = self.c[best]
            self.z[best] = self.agent_id
        return best

    def release_own(self):
        """Kendi adına tutulan teklifleri bırak (teklif veremez hale gelince)."""
        self.assigned = None
        for j in self.tasks:
            if self.z.get(j) == self.agent_id:
                self.y[j], self.z[j] = 0.0, ''

    # ----------------------------------------------------------------- 2. faz
    def update(self, neighbor_vectors, eligible=None):
        """
        Uzlaşma adımı; açık artırmada geçilirse atamayı bırak.

        Döndürür: (y, z) değişti mi.
        """
        before = (dict(self.y), dict(self.z))
        vectors = [(self.y, self.z)] + list(neighbor_vectors)
        self.y, self.z = consensus(self.tasks, vectors, eligible)
        if self.assigned is not None and self.z.get(self.assigned) != self.agent_id:
            self.assigned = None   # geçildi -> x_iJ = 0
        return (self.y, self.z) != before

    def winner_of(self, task_id):
        return self.z.get(task_id, '')
