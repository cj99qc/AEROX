"""Procedural, asset-free Isaac view of the CPU urban scenario."""
import math


def build_block(stage, box, scenario, headless):
    from pxr import Gf, UsdGeom, UsdLux

    white = (.91, .9, .81)
    glass = (.06, .17, .23)
    asphalt = (.07, .09, .11)
    box("/Block/Park", (0, 0, -.009), (45, 45, .001), (.16, .31, .15))
    sun = UsdLux.DistantLight.Define(stage, "/Block/Sun")
    sun.CreateIntensityAttr(1750)
    sun.AddRotateXYZOp().Set(Gf.Vec3f(32, -24, 15))
    for i, y in enumerate((-7, -3)):
        box(f"/Block/Lane{i}", (0,y,-.006), (44,3,.003), asphalt)
        for j, x in enumerate(range(-20,21,3)):
            box(f"/Block/Stripe{i}_{j}", (x,y+1.33,-.003), (1.5,.08,.002), white)
        for j in range(6):
            box(f"/Block/Cross{i}_{j}", (7,y-1.2+j*.48,-.003), (2,.22,.002), white)
    for i, y in enumerate((-9.4, -.65, 4, 6.5)):
        box(f"/Block/Walk{i}", (0,y,-.006), (38,1.7,.002), (.51,.48,.41))

    # Brick terraces around the perimeter, outside the flight corridor.
    for i, x in enumerate(range(-16,17,5)):
        for side, y in enumerate((-15, 16)):
            path = f"/Block/House{side}_{i}"
            h = 5.5 + (i % 3)
            front = y - math.copysign(2.51, y)
            box(path+"/Brick", (x,y,h/2), (4.7,5,h), (.44,.15+.045*i,.095))
            box(path+"/Roof", (x,y,h), (4.9,5.2,.28), asphalt)
            box(path+"/Door", (x,front,1), (1,.08,2), glass)
            for j in (-1,1):
                for floor in range(2):
                    box(path+f"/Window{j+1}_{floor}", (x+j*1.4,front,1.4+floor*2.6),
                        (1.2,.1,1.5), glass if (i+floor)%3 else (1,.69,.29))

    movers = []
    for i, actor in enumerate(scenario.obstacles):
        path = f"/Block/Actor{i}"
        root = UsdGeom.Xform.Define(stage, path)
        move = root.AddTranslateOp()
        move.Set(Gf.Vec3d(*actor.position_at(0), 0))
        if actor.kind == "tree":
            box(path+"/Trunk", (0,0,1.6), (.26,.26,3.2), (.23,.1,.04))
            for j in range(3):
                cone = UsdGeom.Cone.Define(stage, path+f"/Branches{j}")
                cone.CreateRadiusAttr(.8-.1*j)
                cone.CreateHeightAttr(3.)
                cone.CreateDisplayColorAttr([(.035,.19+.05*j,.1)])
                cone.AddTranslateOp().Set(Gf.Vec3d(0,0,3.5+j*1.5))
            continue
        legs = []
        if actor.kind == "car":
            paint = (.76,.09,.055) if i%2 else (.13,.35,.7)
            box(path+"/Body", (0,0,.57), (2.4,1.32,.65), paint)
            box(path+"/Glass", (-.1,0,1.12), (1.48,1.19,.52), glass)
            box(path+"/Roof", (-.1,0,1.4), (1.5,1.22,.08), paint)
            for j in range(4):
                wheel = UsdGeom.Cylinder.Define(stage, path+f"/Wheel{j}")
                wheel.CreateAxisAttr("Y")
                wheel.CreateRadiusAttr(.29)
                wheel.CreateHeightAttr(.17)
                wheel.CreateDisplayColorAttr([(.018,.02,.025)])
                wheel.AddTranslateOp().Set(Gf.Vec3d((1 if j<2 else -1)*.77,(-1)**j*.65,.3))
        else:
            box(path+"/Coat", (0,0,1.13), (.34,.48,.74),
                ((.93,.43,.05),(.07,.27,.61),(.61,.08,.21))[i%3])
            head = UsdGeom.Sphere.Define(stage, path+"/Head")
            head.CreateRadiusAttr(.165)
            head.CreateDisplayColorAttr([(.62,.36,.21)])
            head.AddTranslateOp().Set(Gf.Vec3d(0,0,1.65))
            for j in range(2):
                hip = UsdGeom.Xform.Define(stage, path+f"/Hip{j}")
                hip.AddTranslateOp().Set(Gf.Vec3d(0,(-1)**j*.12,.8))
                legs.append(hip.AddRotateYOp())
                box(path+f"/Hip{j}/Leg", (0,0,-.4), (.16,.16,.8), glass)
        movers.append((actor,move,root.AddRotateZOp(),legs))

    if not headless:
        import omni.ui as ui
        window = ui.Window("AEROX | Ottawa • Simulation", width=330, height=105)
        with window.frame:
            with ui.VStack():
                status = ui.Label("Preparing flight")
                view = ui.CheckBox()
                ui.Label("Check for onboard view • uncheck for chase")

    def animate(record, sample):
        t = sample.time_s
        for actor, move, turn, legs in movers:
            x,y = actor.position_at(t)
            u,v = actor.position_at(t+.01)
            move.Set(Gf.Vec3d(x,y,0))
            turn.Set(math.degrees(math.atan2(v-y,u-x)))
            for j, leg in enumerate(legs):
                leg.Set((-1)**j*24*math.sin(t*actor.speed_m_s*6))
        if headless:
            return
        x,y,z = record.contract.position
        speed = math.hypot(*sample.state.velocity_m_s)
        status.text = f"{sample.phase.value}   {t:.1f} s   {z:.1f} m   {speed:.1f} m/s"
        if view.model.get_value_as_bool():
            return [x+.24,y,z+.13], [x+4,y,z-.6]
        return [x+1.65,y-3.4,z+2.05], [x,y,z-.15]

    if not headless:
        animate.window = window
    return animate
