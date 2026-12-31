"""Synchronized Isaac RTX panoramic depth for the urban pilot."""
import math
from aerox_core.simulation.local_map import RANGE, RAYS


class DepthRig:
    width, height = 96, 64

    def __init__(self):
        import omni.usd
        import omni.replicator.core as rep
        from pxr import UsdGeom, Gf
        self.rep = rep
        self.Gf = Gf
        stage = omni.usd.get_context().get_stage()
        rig = UsdGeom.Xform.Define(stage, "/UrbanDepth")
        self.translate = rig.AddTranslateOp()
        self.outputs = []
        # USD looks down -Z with +Y up. Rotate to north, west, south, east.
        for i in range(4):
            path = f"/UrbanDepth/View{i}"
            camera = UsdGeom.Camera.Define(stage,path)
            camera.CreateHorizontalApertureAttr(24.)
            camera.CreateVerticalApertureAttr(16.)
            camera.CreateFocalLengthAttr(12.)
            camera.CreateClippingRangeAttr(Gf.Vec2f(.35,80.))
            camera.AddRotateZOp().Set(float(90*i))
            camera.AddRotateXOp().Set(90.)
            product = rep.create.render_product(path,(self.width,self.height),force_new=True)
            depth = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane", device="cpu")
            depth.attach([product])
            self.outputs.append((product,depth))
        self.last = -1.

    def capture(self, t, pose):
        import numpy as np
        if t-self.last < .2-1e-8 or pose[2] < 4.1:
            return None
        self.last = t
        self.translate.Set(self.Gf.Vec3d(*pose))
        self.rep.orchestrator.step(rt_subframes=1, delta_time=0., wait_for_render=True)
        images = []
        for _,depth in self.outputs:
            image = depth.get_data()
            if image is None or image.size != self.width*self.height:
                return None
            image = image.reshape(self.height,self.width)
            # The lower rows should see the ground plane. Reject empty products.
            if not np.any(np.isfinite(image[-8:]) & (image[-8:] > 0)):
                return None
            if np.any(np.isnan(image)) or np.any(image < 0):
                return None
            # A clipped background can be encoded as zero or positive infinity.
            # Require ground support above before accepting no-return pixels.
            images.append(np.where(image == 0, np.inf, image))
        # One synchronized panorama, in east/north/up offsets from the rig.
        high, street, cloud = [], [], []
        for view, image in enumerate(images):
            for row in range(8, self.height, 4):
                for col in range(0, self.width, 4):
                    depth=float(image[row,col])
                    if not math.isfinite(depth) or not .35 < depth <= RANGE:
                        continue
                    # distance_to_image_plane is axial depth, not ray length.
                    right = (col + .5 - self.width/2) * depth / 48
                    up = (self.height/2 - row - .5) * depth / 48
                    east, north = ((right, depth), (-depth, right),
                                   (-right, -depth), (depth, -right))[view]
                    cloud.append((east, north, up))
        for u,v in RAYS:
            view = max(range(4), key=(v,-u,-v,u).__getitem__)
            forward = (v,-u,-v,u)[view]
            right = (u,v,-u,-v)[view]
            col = min(95,max(0,int(48+48*right/forward)))
            strip = images[view][:,max(0,col-1):col+2]
            # Project optical-axis depth to horizontal range along this ray.
            high.append(min(RANGE, float(strip[30:34].min())/forward))
            ground = strip[34:]
            z = pose[2] - ground*((np.arange(34,64)[:,None]+.5-32)/48)
            returns = ground[(z > .25) & (z < 2.4)]
            street.append(min(RANGE,float(returns.min())/forward) if returns.size else RANGE)
        return high, street, cloud

    def close(self):
        for product,depth in self.outputs:
            depth.detach([product])
            product.destroy()
