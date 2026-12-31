"""Planar scan-to-map localization with a known heading and initial pad fix."""
from collections import defaultdict
import math
import random

from .local_map import LocalMap, RANGE, RAYS


class ScanSlam:
    """Integrate simulated velocity, then register range endpoints against prior scans."""

    def __init__(self, home, seed, source):
        self.grid = LocalMap()
        self.xy = home[:2]
        self.source = source
        self.rng = random.Random(seed ^ 0x51A)
        self.last = 0.
        self.landmarks = defaultdict(dict)
        self.matches = 0
        self.status = "Waiting for scan"
        self.frames = 0

    def predict(self, t, velocity):
        dt = t-self.last
        if not 0 < dt <= .1:
            return
        self.last = t
        self.xy = tuple(x + dt*(v+self.rng.gauss(0,.035))
                        for x,v in zip(self.xy,velocity))

    def observe(self, t, z, ranges, street):
        if (len(ranges) != len(RAYS) or len(street) != len(RAYS)
                or not all(0 <= d <= RANGE for d in (*ranges,*street))
                or (self.grid.stamp is not None and t <= self.grid.stamp)):
            return
        endpoints = [(self.xy[0]+u*d, self.xy[1]+v*d)
                     for (u,v),d in zip(RAYS,ranges) if .05 < d < RANGE]
        offsets = []
        for x,y in endpoints:
            i,j = math.floor(x), math.floor(y)
            nearby = (p for a in (i-1,i,i+1) for b in (j-1,j,j+1)
                      for p in self.landmarks.get((a,b),{}).values())
            closest = min(nearby, key=lambda p: math.dist(p,(x,y)), default=None)
            if closest and math.dist(closest,(x,y)) < .25:
                offsets.append((closest[0]-x,closest[1]-y))
        self.matches = len(offsets)
        self.status = "Velocity only"
        shift = (0.,0.)
        if self.matches >= 4:
            # Robust translation estimate, limited to 3 cm per scan.
            shift = tuple(max(-.03,min(.03, .35*sorted(axis)[len(axis)//2]))
                          for axis in zip(*offsets))
            self.xy = tuple(a+b for a,b in zip(self.xy,shift))
            self.status = "Scan matched"
        for x,y in endpoints:
            x,y = x+shift[0], y+shift[1]
            self.landmarks[math.floor(x),math.floor(y)].setdefault(
                (round(10*x),round(10*y)),(x,y))
        self.grid.update(t, (*self.xy,z), ranges, street)
        self.frames += 1

    def info(self):
        return dict(source=self.source, tracking=self.status, matches=self.matches,
                    scans=self.frames, xy=self.xy)
