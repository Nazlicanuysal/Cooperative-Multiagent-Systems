"""
DRPA (Dynamic Repulsive Potential Avoidance) çekirdeği - ROS bağımsız.

Kilitlenme göstergesi I_trap (kayan pencere, window_sec):
    net  = |p(t) - p(t - window_sec)|            (net yer değiştirme)
    path = sum |p_k+1 - p_k|                      (pencerede alınan yol)
    stall    : net < min_progress_m
    livelock : path >= livelock_min_path_m  ve  net <= livelock_ratio * path
    I_trap = 1  <=>  ajan aktif navigasyonda  ve  (stall veya livelock)

Yanlış pozitif koruması: yalnızca mode == 'navigating' iken değerlendirilir
(IDLE, yükleme beklemesi 'dwell', 'estop', 'hold', 'yield' iken I_trap = 0 ve
pencere sıfırlanır). Hedefe goal_exempt_radius'tan yakınken (son hizalama
dönüşü) tetiklenmez. Tetiklendikten sonra rearm_sec boyunca yeniden tetiklenmez.

Çatışma ve öncelik: iki görevli ajan arası mesafe d_12 < conflict_distance
olunca yüksek görev önceliği (eşitse alfabetik küçük agent_id) geçer, diğeri
yol verir; d_12 > clear_distance (histerezis) veya diğer ajan görevsiz kalınca
çatışma biter.

İtici potansiyel: komşu robotun gövde merkezine (base_footprint'ten
body_center_offset ileri; prototip footprint'i x in [-0.07, 0.32] olduğundan 0.125 m)
dolu bir nokta diski basılır. Yarıçap (komşu başına):

    R_rep = R_base + delta_R * I_trap * (1 - peer_yielding)

R_base = base_repulsive_radius (+ konum belirsizliği payı), delta_R =
trap_repulsive_radius - base_repulsive_radius, peer_yielding = 1 komşu YIELD /
HOLD'dayken. Yol veren komşunun diski genişletilmez (açtığı dar koridoru yeniden
kapatmasın); taban halka R_base her durumda korunur. Costmap'te disk + inflation
itici alan gibi davranır.
"""

from collections import deque
import math

# rob_one/config/nav2_params.yaml footprint'i (base_footprint çerçevesi): 4.67 kg
# prototip, şasi [-0.05, 0.30] x [-0.14, 0.14] + 2 cm pay.
DEFAULT_FOOTPRINT = ((0.32, 0.16), (0.32, -0.16), (-0.07, -0.16), (-0.07, 0.16))
# Gövde merkezinin base_footprint'e göre x ofseti: (0.32 + -0.07) / 2
BODY_CENTER_OFFSET = 0.125
# Gövde yarı köşegeni: hypot(0.195, 0.16) ~ 0.252 m. Varsayılan disk yarıçapları
# eski oranlarla ölçeklendi: R_base = yarı köşegen + 3 cm, delta_R ~ 0.55 x inflation.
DEFAULT_BASE_RADIUS = 0.28
DEFAULT_TRAP_RADIUS = 0.42
NAVIGATING = 'navigating'


# ================================================================ geometri
def transform_polygon(polygon, x, y, theta):
    c, s = math.cos(theta), math.sin(theta)
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in polygon]


def footprint_polygon(x, y, theta, footprint=DEFAULT_FOOTPRINT, margin=0.0):
    """Return the world-frame footprint polygon, optionally grown by margin."""
    if margin:
        footprint = [(px + math.copysign(margin, px - BODY_CENTER_OFFSET),
                      py + math.copysign(margin, py))
                     for px, py in footprint]
    return transform_polygon(footprint, x, y, theta)


def body_center(x, y, theta, offset=BODY_CENTER_OFFSET):
    return x + offset * math.cos(theta), y + offset * math.sin(theta)


def point_in_polygon(px, py, polygon):
    """Ray-casting point-in-polygon test (polygon: list of (x, y))."""
    inside = False
    n = len(polygon)
    for i in range(n):
        x0, y0 = polygon[i]
        x1, y1 = polygon[(i + 1) % n]
        if (y0 > py) != (y1 > py):
            xc = x0 + (py - y0) * (x1 - x0) / (y1 - y0)
            if px < xc:
                inside = not inside
    return inside


def convex_polygons_intersect(a, b):
    """Separating-axis test for two convex polygons."""
    for poly in (a, b):
        n = len(poly)
        for i in range(n):
            x0, y0 = poly[i]
            x1, y1 = poly[(i + 1) % n]
            ax, ay = y0 - y1, x1 - x0       # kenar normali
            pa = [ax * px + ay * py for px, py in a]
            pb = [ax * px + ay * py for px, py in b]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return False
    return True


def disk_points(cx, cy, radius, spacing=0.05):
    """Return points filling a disk: concentric rings every 2*spacing plus the rim."""
    pts = [(cx, cy)]
    if radius <= 0.0:
        return pts
    radii = []
    r = 2.0 * spacing
    while r < radius - 1e-9:
        radii.append(r)
        r += 2.0 * spacing
    radii.append(radius)
    for r in radii:
        n = max(8, int(math.ceil(2.0 * math.pi * r / spacing)))
        pts.extend((cx + r * math.cos(2.0 * math.pi * k / n),
                    cy + r * math.sin(2.0 * math.pi * k / n)) for k in range(n))
    return pts


def repulsive_radius(base_radius, delta_radius, trapped, peer_yielding):
    """R_rep = R_base + delta_R * I_trap * (1 - peer_yielding); I_trap, peer in {0, 1}."""
    i_trap = 1 if trapped else 0
    yielding = 1 if peer_yielding else 0
    return base_radius + delta_radius * i_trap * (1 - yielding)


# ============================================================ öncelik kuralı
def has_right_of_way(agent_id, priority, other_id, other_priority):
    """Return True if agent_id passes first: higher priority, then smaller id."""
    if priority != other_priority:
        return priority > other_priority
    return agent_id < other_id


# ==================================================================== I_trap
class TrapResult:

    def __init__(self, trapped=False, reason='', net=0.0, path=0.0):
        self.trapped = trapped
        self.reason = reason
        self.net = net
        self.path = path

    def __repr__(self):
        return (f'TrapResult(trapped={self.trapped}, reason={self.reason!r}, '
                f'net={self.net:.3f}, path={self.path:.3f})')


class ProgressMonitor:
    """Kayan pencerede ilerleme izleyerek I_trap üretir."""

    def __init__(self, window_sec=6.0, min_progress_m=0.15, livelock_min_path_m=0.8,
                 livelock_ratio=0.3, rearm_sec=6.0, goal_exempt_radius=0.5):
        self.window_sec = window_sec
        self.min_progress_m = min_progress_m
        self.livelock_min_path_m = livelock_min_path_m
        self.livelock_ratio = livelock_ratio
        self.rearm_sec = rearm_sec
        self.goal_exempt_radius = goal_exempt_radius
        self.samples = deque()
        self.rearm_until = -math.inf

    def reset(self):
        self.samples.clear()

    def add(self, t, x, y):
        if self.samples and t <= self.samples[-1][0]:
            return
        self.samples.append((t, x, y))
        # pencere başını kapsayan en yeni örneği koru, daha eskilerini at
        while len(self.samples) >= 2 and self.samples[1][0] <= t - self.window_sec:
            self.samples.popleft()

    def window_stats(self):
        if len(self.samples) < 2:
            return 0.0, 0.0
        pts = list(self.samples)
        net = math.hypot(pts[-1][1] - pts[0][1], pts[-1][2] - pts[0][2])
        path = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(pts, pts[1:]))
        return net, path

    def evaluate(self, t, mode, goal_distance=math.inf):
        """
        Return the I_trap result at time t.

        mode: ajan modu; yalnızca 'navigating' iken değerlendirilir.
        goal_distance: aktif hedefe uzaklık [m] (bilinmiyorsa inf).
        """
        if mode != NAVIGATING or goal_distance < self.goal_exempt_radius:
            self.reset()
            return TrapResult()
        if t < self.rearm_until or len(self.samples) < 2:
            return TrapResult()
        if t - self.samples[0][0] < self.window_sec - 1e-6:
            return TrapResult()   # pencere henüz dolmadı
        net, path = self.window_stats()
        reason = ''
        if net < self.min_progress_m:
            reason = 'stall'
        elif path >= self.livelock_min_path_m and net <= self.livelock_ratio * path:
            reason = 'livelock'
        if not reason:
            return TrapResult(False, '', net, path)
        self.rearm_until = t + self.rearm_sec
        self.reset()
        return TrapResult(True, reason, net, path)


# ================================================================== çatışma
class ConflictTracker:
    """Komşu başına histerezisli çatışma durumu."""

    def __init__(self, conflict_distance=1.8, clear_distance=2.2):
        if clear_distance <= conflict_distance:
            raise ValueError('clear_distance > conflict_distance olmalı')
        self.conflict_distance = conflict_distance
        self.clear_distance = clear_distance
        self.engaged = {}     # other_id -> bu ajanın geçiş üstünlüğü var mı

    def update(self, agent_id, priority, other_id, other_priority, distance, both_busy):
        """
        Return 'CONFLICT', 'CLEAR' or None for this neighbour.

        CONFLICT döndüğünde kararı self.engaged[other_id] verir
        (True: geç, False: yol ver).
        """
        if other_id in self.engaged:
            if not both_busy or distance > self.clear_distance:
                del self.engaged[other_id]
                return 'CLEAR'
            return None
        if both_busy and distance < self.conflict_distance:
            self.engaged[other_id] = has_right_of_way(agent_id, priority, other_id,
                                                      other_priority)
            return 'CONFLICT'
        return None

    def forget(self, other_id):
        """Komşu kaybolunca (kart zaman aşımı) çatışmayı kapat."""
        return self.engaged.pop(other_id, None) is not None

    def yielding_to(self):
        return sorted(o for o, go in self.engaged.items() if not go)


# ============================================================ sanal engeller
class VirtualObstacleField:
    """Komşu diskleri ve süreli tuzak engellerini nokta bulutuna çevirir."""

    def __init__(self, base_radius=DEFAULT_BASE_RADIUS, trap_radius=DEFAULT_TRAP_RADIUS,
                 ttl=12.0, spacing=0.05, body_offset=BODY_CENTER_OFFSET, own_margin=0.15,
                 footprint=DEFAULT_FOOTPRINT, pose_margin=0.0):
        # pose_margin: komşu konumu AMCL tahminidir; gövde köşeleri (yarı köşegen
        # ~0.25 m) diskin dışına taşmasın diye yarıçaplara eklenen belirsizlik payı.
        self.base_radius = base_radius + pose_margin
        self.trap_radius = trap_radius + pose_margin
        self.ttl = ttl
        self.spacing = spacing
        self.body_offset = body_offset
        self.own_margin = own_margin
        self.footprint = footprint
        self.blobs = []           # (x, y, r, bitiş zamanı)

    def add_trap_blob(self, t, x, y, radius):
        self.blobs.append((x, y, radius, t + self.ttl))

    def active_blobs(self, t):
        self.blobs = [b for b in self.blobs if b[3] > t]
        return list(self.blobs)

    def points(self, t, own_pose, neighbor_poses, trapped, peer_yielding=()):
        """
        Build the virtual obstacle point list (x, y) in the map frame.

        own_pose: (x, y, theta) veya None; neighbor_poses: [(x, y, theta)].
        peer_yielding: neighbor_poses ile aynı sıradaki bayraklar (komşu YIELD/HOLD);
        komşu yarıçapı repulsive_radius(R_base, delta_R, trapped, peer_yielding).
        Kendi footprint'inin (own_margin kadar büyütülmüş) içine düşen noktalar
        atılır: robot kendi sanal engelinin içinde kalıp planlayamaz hale gelmesin.
        """
        pts = []
        delta = self.trap_radius - self.base_radius
        flags = list(peer_yielding) + [False] * (len(neighbor_poses) - len(peer_yielding))
        for (nx, ny, nth), yielding in zip(neighbor_poses, flags):
            radius = repulsive_radius(self.base_radius, delta, trapped, yielding)
            cx, cy = body_center(nx, ny, nth, self.body_offset)
            pts.extend(disk_points(cx, cy, radius, self.spacing))
        for bx, by, br, _ in self.active_blobs(t):
            pts.extend(disk_points(bx, by, br, self.spacing))
        if own_pose is not None and pts:
            poly = footprint_polygon(*own_pose, self.footprint, self.own_margin)
            pts = [p for p in pts if not point_in_polygon(p[0], p[1], poly)]
        return pts

    def trap_blob_center(self, own_pose, ahead):
        """Robotun önünde, ahead metre ilerideki tuzak engeli merkezi."""
        x, y, th = own_pose
        return x + ahead * math.cos(th), y + ahead * math.sin(th)


# ========================================================= kenara çekilme
def yield_candidates(own_pose, lateral=(0.9, 0.7, 0.5), forward=0.3, yaw_offset=0.5):
    """
    Return pull-aside goal poses: right side first (keep-right), then left.

    Diferansiyel sürüş yana kayamaz; hedef hafif ileride ve yana dönük
    (yaw_offset) seçilir. Her lateral değer için önce sağ, sonra sol denenir.
    Döndürür: [(isim, x, y, yaw), ...]
    """
    x, y, th = own_pose
    hx, hy = math.cos(th), math.sin(th)
    out = []
    for lat in lateral:
        for name, side in (('sağ', -1.0), ('sol', 1.0)):
            lx, ly = -hy * side, hx * side
            out.append((f'{name} {lat:.1f} m', x + forward * hx + lat * lx,
                        y + forward * hy + lat * ly, th + side * yaw_offset))
    return out


def footprint_is_free(cost_at, pose, max_cost=200, margin=0.1, step=0.05,
                      footprint=DEFAULT_FOOTPRINT):
    """
    Check every cell inside the (margin-grown) footprint at pose.

    cost_at(x, y): ham costmap değeri (0-255) ya da harita dışıysa None.
    Lethal (254), inscribed (253), bilinmeyen (255) ve max_cost üstü -> dolu.
    """
    poly = footprint_polygon(*pose, footprint, margin)
    xs = [p[0] for p in poly]
    ys = [p[1] for p in poly]
    x = min(xs)
    while x <= max(xs) + 1e-9:
        y = min(ys)
        while y <= max(ys) + 1e-9:
            if point_in_polygon(x, y, poly):
                c = cost_at(x, y)
                if c is None or c > max_cost:
                    return False
            y += step
        x += step
    return True


def choose_yield_pose(own_pose, other_pose, cost_at, min_other_distance=1.2,
                      body_offset=BODY_CENTER_OFFSET, **kwargs):
    """
    Pick the first pull-aside pose that is free and far enough from the winner.

    Footprint'i boş ve kazananın gövde merkezine en az min_other_distance
    uzaklıkta kalan ilk aday döner; yoksa None.
    """
    oc = body_center(*other_pose, body_offset) if other_pose is not None else None
    for cand in yield_candidates(own_pose, **kwargs):
        _, x, y, yaw = cand
        if oc is not None:
            cx, cy = body_center(x, y, yaw, body_offset)
            if math.hypot(cx - oc[0], cy - oc[1]) < min_other_distance:
                continue
        if footprint_is_free(cost_at, (x, y, yaw)):
            return cand
    return None


# ======================================================== hayalet iz temizliği
class ClearingTracker:
    """
    Produce clearing points for virtual obstacles that are no longer published.

    Costmap ObstacleLayer işaretleri kalıcıdır; komşu hareket edince eski disk
    hücreleri lidar onları göremiyorsa (raf arkası, 12 m'yi aşan dönüşsüz ışın)
    hayalet engel olarak kalır. Bu sınıf son hold_sec içinde yayınlanmış ama artık
    yayınlanmayan her hücre için, robottan o hücreye uzanan ışını extend metre
    öteye taşıyan bir temizleme noktası üretir (raytrace bitiş hücresini silmez).
    Bu noktalar yalnızca clearing yapan bir gözlem kaynağına (virtual_clearing)
    verilir; aynı güncellemede işaretleme temizlemeden sonra yapıldığından güncel
    engeller korunur.
    """

    def __init__(self, hold_sec=4.0, extend=0.1, resolution=0.05):
        self.hold_sec = hold_sec
        self.extend = extend
        self.resolution = resolution
        self.last_seen = {}       # hücre anahtarı -> (x, y, son yayın zamanı)

    def _key(self, x, y):
        return (int(math.floor(x / self.resolution)), int(math.floor(y / self.resolution)))

    def update(self, t, points, origin):
        """
        Register the current points and return clearing points for stale cells.

        origin: (x, y) temizleme ışınlarının başladığı robot konumu (sensor_frame).
        """
        current = set()
        for x, y in points:
            k = self._key(x, y)
            current.add(k)
            self.last_seen[k] = (x, y, t)
        out = []
        for k, (x, y, ts) in list(self.last_seen.items()):
            if t - ts > self.hold_sec:
                del self.last_seen[k]
                continue
            if k in current or origin is None:
                continue
            dx, dy = x - origin[0], y - origin[1]
            d = math.hypot(dx, dy)
            if d < 1e-3:
                continue
            out.append((x + self.extend * dx / d, y + self.extend * dy / d))
        return out
