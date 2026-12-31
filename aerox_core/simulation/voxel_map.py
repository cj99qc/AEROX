"""Bounded local 3D occupancy from calibrated depth images and an ENU pose."""
import math


class LocalVoxelMap:
    def __init__(self, resolution=.25, bounds=((-14,14),(-9,12),(0,12)), max_voxels=250_000):
        if resolution <= 0 or max_voxels < 1:
            raise ValueError("invalid voxel settings")
        self.resolution=resolution
        self.bounds=bounds
        self.max_voxels=max_voxels
        self.free=set()
        self.occupied=set()
        self.frames=0
        self.truncated=0

    def _key(self,p):
        if any(not a <= v <= b for v,(a,b) in zip(p,self.bounds)):
            return None
        return tuple(math.floor(v/self.resolution) for v in p)

    def integrate(self, pose, points_camera, camera_yaw=0.):
        """Integrate camera-frame forward/right/up endpoints at a known ENU pose."""
        if len(pose)!=3 or not all(math.isfinite(v) for v in (*pose,camera_yaw)):
            raise ValueError("invalid pose")
        c,s=math.cos(camera_yaw),math.sin(camera_yaw)
        offsets = ((f*c+r*s, f*s-r*c, up) for f,r,up in points_camera if 0 < f <= 12)
        return self.integrate_enu(pose, offsets)

    def integrate_enu(self, pose, offsets):
        """Fuse one panorama, clearing ray interiors once per capture."""
        if len(pose) != 3 or not all(map(math.isfinite, pose)):
            raise ValueError("invalid pose")
        added = 0
        for offset in offsets:
            if len(offset) != 3 or not all(map(math.isfinite, offset)) or math.hypot(*offset) > 20:
                continue
            end = tuple(a+b for a,b in zip(pose,offset))
            distance=math.dist(pose,end)
            steps=max(1,math.ceil(distance/(self.resolution*.7)))
            for i in range(steps):
                t=i/steps
                key=self._key(tuple(a+(b-a)*t for a,b in zip(pose,end)))
                if key is not None: self.free.add(key)
            key=self._key(end)
            if key is not None: self.occupied.add(key)
            added+=1
            if len(self.free)+len(self.occupied)>self.max_voxels:
                self.truncated+=1
                break
        self.free.difference_update(self.occupied)
        self.frames+=1
        return added

    def slice(self,z):
        layer=math.floor(z/self.resolution)
        return {"free":[k[:2] for k in self.free if k[2]==layer],
                "occupied":[k[:2] for k in self.occupied if k[2]==layer],
                "z_m":layer*self.resolution,"resolution_m":self.resolution,
                "frames":self.frames,"truncated":self.truncated}

    def layers(self):
        """Build a detached height index for concurrent pilot panel readers."""
        layers = {}
        for name, cells in (("free", self.free), ("occupied", self.occupied)):
            for x, y, z in cells:
                if z not in layers:
                    layers[z] = {"free": [], "occupied": []}
                layers[z][name].append((x, y))
        return layers
