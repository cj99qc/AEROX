"""Local ENU occupancy from simulated horizontal lidar. No obstacle IDs enter planning."""
import math

from aerox_core.navigation_baselines import OccupancyGrid, astar

RANGE = 8.
RAYS = tuple((math.cos(i*math.pi/90), math.sin(i*math.pi/90)) for i in range(180))
WIDTH, HEIGHT = 57, 43


def cell(x, y):
    return round(2*x)+28, round(2*y)+18


def point(index):
    return index[0]/2-14, index[1]/2-9


def inside(index):
    return 0 <= index[0] < WIDTH and 0 <= index[1] < HEIGHT


def scan(scene, t, position):
    """Simulate nearest returns at cruise and street height, including occlusion."""
    x, y, _ = position
    high, low = [RANGE]*len(RAYS), [RANGE]*len(RAYS)
    for actor in scene.obstacles:
        ox, oy = actor.position_at(t)
        dx, dy = ox-x, oy-y
        r = actor.radius_m
        c = dx*dx + dy*dy - r*r
        if c > RANGE*RANGE+2*RANGE*r:
            continue
        for i, (u,v) in enumerate(RAYS):
            along = dx*u + dy*v
            disc = along*along-c
            if disc < 0 or along < 0:
                continue
            distance = max(0., along-math.sqrt(disc))
            low[i] = min(low[i], distance)
            if actor.kind == "tree":
                high[i] = min(high[i], distance)
    return high, low


class LocalMap:
    """Half-metre cells. Unknown space is provisional until the next scan."""
    def __init__(self):
        self.free = set()
        self.hits = set()
        self.street = set()
        self.blocked = set()
        self.path = []
        self.stamp = None
        self.reason = "Waiting for scan"
        self.replans = 0
        self.goal = None
        self.anchor = None

    def update(self, t, pos, high, low):
        if self.stamp is not None and t <= self.stamp:
            return
        if any(len(layer) != len(RAYS) or any(not 0 <= d <= RANGE for d in layer)
               for layer in (high,low)):
            return
        self.stamp = t
        self.street = set()
        x,y = pos[:2]
        for (u,v), d, ground in zip(RAYS,high,low):
            if ground < RANGE:
                self.street.add(cell(x+ground*u,y+ground*v))
            for step in range(int(d*4)):
                index = cell(x+step*u/4,y+step*v/4)
                if inside(index):
                    self.free.add(index)
            if d >= RANGE:
                continue
            index = cell(x+d*u,y+d*v)
            if index in self.hits:
                continue
            self.hits.add(index)
            for i in range(-3,4):
                for j in range(-3,4):
                    neighbor = index[0]+i,index[1]+j
                    if inside(neighbor) and i*i+j*j <= 9:
                        self.blocked.add(neighbor)

    def clear(self, a, b, known=False):
        count = max(1, math.ceil(math.dist(a,b)*8))
        for i in range(count+1):
            index = cell(*(s+(e-s)*i/count for s,e in zip(a,b)))
            if not inside(index) or index in self.blocked or (known and index not in self.free):
                return False
        return True

    def target(self, t, pos, goal):
        xy = pos[:2]
        start, end = cell(*xy), cell(*goal[:2])
        reason = None
        if self.stamp is None or t-self.stamp > .35:
            reason = "Scan stale"
        elif not inside(start) or not inside(end) or {start,end} & self.blocked:
            reason = "Position or goal inside obstacle buffer"
        elif self.goal != goal or not self.path or not self.clear(xy,self.path[0]):
            self.goal = goal
            self.replans += 1
            if self.clear(xy, goal[:2]):
                self.path = [goal[:2]]
            else:
                grid = OccupancyGrid(WIDTH, HEIGHT, frozenset(self.blocked))
                cells = astar(grid,start,end).path
                self.path = [point(c) for c in cells[1:]]
                if self.path:
                    self.path[-1] = goal[:2]
        if not reason and self.path:
            # Only command a visible segment. Revisit the rest as scans arrive.
            for i in reversed(range(len(self.path))):
                dest = self.path[i]
                if not self.clear(xy,dest):
                    continue
                dist = math.dist(xy,dest)
                ratio = min(1., 5./max(dist,.001))
                aim = tuple(a+(b-a)*ratio for a,b in zip(xy,dest))
                if self.clear(xy,aim,known=True):
                    self.path = self.path[i:]
                    self.reason = "Direct" if len(self.path)==1 else "Detour"
                    self.anchor = None
                    return (*aim,goal[2])
        self.reason = reason or "No observed corridor"
        self.path = []
        if self.anchor is None:
            self.anchor = pos
        return self.anchor

    def snapshot(self):
        return dict(free=sorted(self.free-self.blocked), hits=sorted(self.hits),
                    street=sorted(self.street), blocked=sorted(self.blocked),
                    path=self.path, stamp=self.stamp, reason=self.reason, replans=self.replans)
