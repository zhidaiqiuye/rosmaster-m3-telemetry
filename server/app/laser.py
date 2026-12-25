"""Local laser geometry and bounded, eight-connected A* in odometry coordinates."""
import heapq
import math
import time

CELL = 0.08
BASE_MARGIN = .10
HALF_LENGTH, HALF_WIDTH = .125, .10  # base frame centred on the chassis
STOP_MARGIN = .05


def in_stop_zone(x, y):
    dx = max(abs(x) - HALF_LENGTH, 0.)
    dy = max(abs(y) - HALF_WIDTH, 0.)
    return math.hypot(dx, dy) <= STOP_MARGIN + 1e-6  # LaserScan uses float32


MAX_AGE = 0.35
RANGE = 6.0
BASE = {"base_link", "base_footprint"}


def transform(point, pose):
    x, y = point
    c, s = math.cos(pose["yaw"]), math.sin(pose["yaw"])
    return pose["x"] + c*x - s*y, pose["y"] + s*x + c*y


class Laser:
    def __init__(self):
        self.transforms = {}
        self.frame = ""
        self.at = self.stamp = self.offset = None
        self.points = []
        self.blind = []
        self.closest = None
        self.stop_hit = False
        self.needs_tf = False
        self.error = "等待 /scan"
        self.generation = 0

    def static_tf(self, msg):
        for item in msg.get("transforms", []):
            parent = item["header"]["frame_id"].lstrip("/")
            child = item["child_frame_id"].lstrip("/")
            t = item["transform"]["translation"]
            q = item["transform"]["rotation"]
            x, y, z, w = (float(q[k]) for k in "xyzw")
            vals = (x, y, z, w, t["x"], t["y"])
            if not all(map(math.isfinite, vals)) or abs(math.hypot(x,y,z,w)-1) > .001:
                continue
            # Accept horizontal scan planes only, including upside-down lasers.
            if abs(1-2*(x*x+y*y)) < .999:
                continue
            self.transforms[child] = (parent, t["x"], t["y"], 1-2*(y*y+z*z),
                                      2*(x*y-z*w), 2*(x*y+z*w), 1-2*(x*x+z*z))

    def matrix(self, frame):
        tx, ty, a, b, c, d = 0., 0., 1., 0., 0., 1.
        for _ in range(12):
            if frame in BASE:
                return tx, ty, a, b, c, d
            if frame not in self.transforms:
                break
            frame, x, y, u, v, r, s = self.transforms[frame]
            tx, ty = x+u*tx+v*ty, y+r*tx+s*ty
            a,b,c,d = u*a+v*c, u*b+v*d, r*a+s*c, r*b+s*d
        raise ValueError("缺少到车体的静态 TF")

    def ingest(self, msg, now):
        self.error = "雷达数据无效"
        try:
            header = msg["header"]
            self.frame = header["frame_id"].lstrip("/")
            stamp = header["stamp"]
            stamp = float(stamp["sec"]) + float(stamp["nanosec"]) / 1e9
            if not math.isfinite(stamp) or stamp <= 0:
                return
            if self.stamp is not None and stamp <= self.stamp:
                self.error = "雷达时间戳未更新"
                return
            self.stamp = stamp
            self.offset = min(now-stamp, self.offset if self.offset is not None else math.inf)
            if now-stamp-self.offset > .25:
                self.error = "雷达传输积压"
                return
            try:
                tx, ty, a, b, c, d = self.matrix(self.frame)
                self.needs_tf = False
            except ValueError:
                self.needs_tf = True
                self.error = "雷达坐标系未对齐：" + self.frame
                return
            lo, hi = float(msg["range_min"]), float(msg["range_max"])
            angle, step = float(msg["angle_min"]), float(msg["angle_increment"])
            ranges = msg["ranges"]
            if not (all(map(math.isfinite, (lo, hi, angle, step)))
                    and 0 <= lo < min(HALF_WIDTH, HALF_LENGTH) + STOP_MARGIN - 1e-6
                    and hi >= 1 and 90 <= len(ranges) <= 8192 and 0 < abs(step) <= .08
                    and 6.10 <= len(ranges)*abs(step) <= 6.40):
                self.error = "需要有效的全周 /scan"
                return
            cells, sectors = {}, set()
            for i, value in enumerate(ranges):
                if value is None:
                    continue
                dist = float(value)
                theta = angle + i*step
                if not (lo <= dist <= hi or dist == math.inf) or dist <= 0:
                    continue
                sectors.add(int((theta % math.tau) * 36 / math.tau) % 36)
                if dist > RANGE:
                    continue
                x, y = dist*math.cos(theta), dist*math.sin(theta)
                p = tx+a*x+b*y, ty+c*x+d*y
                # A closer centre return can be farther from the rectangular body.
                # Never merge a stop-zone hit with a safe return in the same cell.
                key = round(p[0]/.035), round(p[1]/.035), in_stop_zone(*p)
                if key not in cells or math.hypot(*p) < math.hypot(*cells[key]):
                    cells[key] = p
            if len(sectors) < 27 or not cells:
                self.error = "雷达存在盲区或无有效回波"
                return
            # rosbridge maps NaN and infinity to null. Do not treat an empty
            # sector as open space. Place a virtual barrier in that direction.
            blind = []
            for sector in set(range(36)) - sectors:
                theta = (sector + .5) * math.tau / 36
                x,y = .62*math.cos(theta), .62*math.sin(theta)
                blind.append((tx+a*x+b*y, ty+c*x+d*y))
            self.update(list(cells.values()), now, blind)
        except (ValueError, TypeError, OverflowError, KeyError, AttributeError):
            return

    def update(self, points, now, blind=None):
        self.blind = blind or []
        self.closest = min((math.hypot(*p) for p in points), default=None)
        self.stop_hit = any(in_stop_zone(*p) for p in points)
        self.points, self.at, self.error = points, now, None
        self.generation += 1

    def problem(self, now):
        if self.error:
            return self.error
        if now - self.at >= MAX_AGE:
            return "雷达断流，/scan 超过 350 ms"
        if self.stop_hit:
            return "障碍物进入车身外缘 5 cm 停车区"
        return None

    def snapshot(self, now):
        valid = self.at is not None and now-self.at < MAX_AGE and not self.error
        reason = self.problem(now)
        return dict(error=reason, frame=self.frame, blind=self.blind if valid else [],
                    closest=round(self.closest, 3) if valid and self.closest is not None else None,
                    points=[[round(x,3), round(y,3)] for x,y in self.points[::max(1, math.ceil(len(self.points)/500))]]
                    if valid else [])


def departure_clear(end, obstacles):
    # The swept rectangle plus a round 5 cm rim is the union of two
    # expanded strips and four disks swept along the corner trajectories.
    dx, dy = end
    length2 = dx*dx + dy*dy
    for x, y in obstacles:
        if in_stop_zone(x, y) or in_stop_zone(x-dx, y-dy):
            return False
        if not length2:
            continue
        for cx in (-HALF_LENGTH, HALF_LENGTH):
            for cy in (-HALF_WIDTH, HALF_WIDTH):
                t = ((x-cx)*dx + (y-cy)*dy) / length2
                if 0 < t < 1 and in_stop_zone(x-t*dx, y-t*dy):
                    return False
        # A segment may cross a flat side without passing near a corner.
        if not clear((0., 0.), end, [(x, y)], 0.):
            return False
    return True


def departure_point(target, obstacles, margin):
    # Prefer the target direction, then try adjacent headings to exit
    # the inflated start cell. The rest of the route uses full clearance.
    heading = math.atan2(target[1], target[0])
    limit = min(math.hypot(*target), .35)
    for i in range(17):
        angle = heading + ((i+1)//2) * (1 if i%2 else -1) * math.pi/8
        for distance in (.08, .16, .24, .32, .35):
            d = min(distance, limit)
            end = d*math.cos(angle), d*math.sin(angle)
            if clear(end, end, obstacles, margin) and departure_clear(end, obstacles):
                return end
            if d == limit:
                break
    return None


def margin_for(speed):
    # Design allowance: one scan watchdog interval plus braking at 1 m/s².
    return BASE_MARGIN + MAX_AGE * speed + speed * speed / 2


def clear(start, end, obstacles, margin=BASE_MARGIN):
    # Body-aligned coordinates. The swept box has three separating axes:
    # chassis X, chassis Y and the normal to the translation segment.
    x, y = start
    dx, dy = end[0]-x, end[1]-y
    hx, hy = HALF_LENGTH + margin + 1e-6, HALF_WIDTH + margin + 1e-6
    xmin, xmax = min(x, end[0])-hx, max(x, end[0])+hx
    ymin, ymax = min(y, end[1])-hy, max(y, end[1])+hy
    bound = abs(dy)*hx + abs(dx)*hy
    for ox, oy in obstacles:
        if xmin <= ox <= xmax and ymin <= oy <= ymax:
            if abs((ox-x)*dy - (oy-y)*dx) <= bound:
                return False
    return True


NEIGHBORS = [(x,y,math.hypot(x,y)) for x in (-1,0,1) for y in (-1,0,1) if x or y]


def smooth_route(start, route, obstacles, margin=BASE_MARGIN):
    # Trim at most half of each adjacent edge so consecutive blends never overlap.
    if len(route) < 2:
        return route
    result = []
    deadline = time.perf_counter() + .012
    for a, b, c in zip([start] + route, route, route[1:]):
        left, right = math.dist(a, b), math.dist(b, c)
        limit = min(.8, left * .5, right * .5)
        # For a fixed corner a larger trim shortens the detour and reduces
        # curvature. Try the largest safe candidate first.
        blend = [b]
        for scale in (1., .75, .5, .25, .125):
            trim = limit * scale
            if trim < .03 or time.perf_counter() >= deadline:
                break
            p = tuple(y + (x-y)*trim/left for x,y in zip(a,b))
            q = tuple(y + (z-y)*trim/right for y,z in zip(b,c))
            n = max(4, math.ceil(2*trim/.05))
            arc = [tuple((1-t)**2*x + 2*t*(1-t)*y + t*t*z
                         for x,y,z in zip(p,b,q)) for t in (i/n for i in range(n+1))]
            # Exact bound on the quadratic deviation from each sampled chord.
            error = math.hypot(*(x-2*y+z for x,y,z in zip(p,b,q))) / (4*n*n)
            if all(clear(u,v,obstacles,margin + .01 + error)
                   for u,v in zip(arc,arc[1:])):
                if result and math.dist(result[-1], p) < 1e-9:
                    arc = arc[1:]
                blend = arc
                break
        result.extend(blend)
    return result + [route[-1]]


def plan(start, end, obstacles, margin=BASE_MARGIN):
    if clear(start, end, obstacles, margin):
        return [end]
    if not clear(end, end, obstacles, margin) or not clear(start, start, obstacles, margin):
        return []
    def grid(p):
        return tuple(round((a-b)/CELL) for a,b in zip(p,start))
    def world(node):
        return (start[0]+CELL*node[0], start[1]+CELL*node[1])
    target = grid(end)
    blocked = set()
    # Rasterize from actual returns, avoiding a full extra cell of inflation
    # on both sides of a narrow passage. Validate all selected edges below.
    hx, hy = HALF_LENGTH + margin, HALF_WIDTH + margin
    for ox, oy in obstacles:
        x, y = ox-start[0], oy-start[1]
        xs = range(math.ceil((x-hx)/CELL), math.floor((x+hx)/CELL)+1)
        ys = range(math.ceil((y-hy)/CELL), math.floor((y+hy)/CELL)+1)
        blocked.update((i,j) for i in xs for j in ys)
    root = (0,0)
    # Allow valid endpoints affected by rounding. All edges are checked below.
    if root == target:
        return []
    blocked.difference_update((root, target))
    queue, cost, parent = [(0,0,root)], {root:0}, {}
    deadline = time.perf_counter() + .04
    while queue and len(cost) < 12000 and time.perf_counter() < deadline:
        _, g, node = heapq.heappop(queue)
        if g != cost[node]:
            continue
        if node == target:
            nodes = [end]
            while node != root:
                node = parent[node]
                nodes.append(world(node))
            # Greedy shortcutting checks the entire swept segment, not just endpoints.
            route = []
            i = len(nodes)-1
            while i:
                fallback = None
                for j in range(i):
                    if time.perf_counter() >= deadline:
                        return []
                    # Prefer an extra 6 cm for tracking error on corners.
                    if clear(nodes[i], nodes[j], obstacles, margin + .06):
                        fallback = j
                        break
                    if fallback is None and clear(nodes[i], nodes[j], obstacles, margin):
                        fallback = j
                if fallback is None:
                    return []
                i = fallback
                route.append(nodes[i])
            return smooth_route(start, route, obstacles, margin)
        x,y = node
        for dx,dy,step in NEIGHBORS:
            nxt = x+dx,y+dy
            if nxt in blocked or g+step >= cost.get(nxt, math.inf):
                continue
            if dx and dy and ((x+dx,y) in blocked or (x,y+dy) in blocked):
                continue
            cost[nxt], parent[nxt] = g+step, node
            heapq.heappush(queue, (g+step+math.dist(nxt,target), g+step, nxt))
    return []
