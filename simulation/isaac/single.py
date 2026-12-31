"""LOW_RESOURCE delivery with live Isaac visualization and CPU flight dynamics."""
import argparse
import subprocess
from scripts.pads import package
import math
import json
from pathlib import Path
import sys
import os
import time
from uuid import uuid4

from aerox_core.contracts import (BatteryState, CompartmentState, DockState, FaultFlags,
                                  Job, MaintenanceState, TelemetryGate, Wind, make_snapshot)
from aerox_core.geometry import quaternion_from_yaw_pitch_roll
from aerox_core.models.config import DEFAULT
from aerox_core.models.energy import EnergyModel
from aerox_core.flight import FlightPhase, NavigationConfig, Waypoint, run_flight
from aerox_core.safety.interlocks import SafetyState
from aerox_core.simulation.landing import PadApproach
from aerox_core.handover import HandoverMachine

LOCATIONS = ((0.0, 0.0), (6.0, 0.0), (5.0, 4.0), (0.0, 6.0), (-5.0, 4.0))


def parse_route(text):
    try:
        points = tuple(tuple(map(float, pair.split(","))) for pair in text.split(";"))
        if len(points) < 2 or any(len(p) != 2 for p in points):
            raise ValueError
        if points[0] != (0., 0.) or any(not (-20 <= x <= 20 and -20 <= y <= 20) for x,y in points):
            raise ValueError
        if any(math.dist(a,b) < 1.6 for i,a in enumerate(points) for b in points[:i]):
            raise ValueError
        return points
    except ValueError:
        raise argparse.ArgumentTypeError("route must be x,y;x,y starting at 0,0 with at least two pads 1.6 m apart inside +/-20m")


def scene(app, headless, route, loaded, camera_folder=None, package_cm=(20.,10.,5.), inventory=True, preview=False, urban=None, live_map=False):
    import omni.usd
    from isaacsim.core.utils.viewports import set_camera_view
    from pxr import Gf, UsdGeom, UsdLux

    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdLux.DomeLight.Define(stage, "/Sky").CreateIntensityAttr(1100)
    root = UsdGeom.Xform.Define(stage, "/Drone")
    move = root.AddTranslateOp()
    turn = root.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)
    dark = (.035, .06, .09)
    orange = (1, .24, .02)

    def box(path, pos, size, color, angle=0):
        cube = UsdGeom.Cube.Define(stage, path)
        cube.CreateSizeAttr(1)
        cube.CreateDisplayColorAttr([color])
        cube.AddTranslateOp().Set(Gf.Vec3d(*pos))
        cube.AddRotateZOp().Set(float(angle))
        cube.AddScaleOp().Set(Gf.Vec3f(*size))
        return cube

    home = route[0]
    # Home is a visibly marked charging dock with a raised contact plate.
    box("/HomeCharger/Base", (*home,-.025), (1.18,.9,.035), (.04,.25,.32))
    box("/HomeCharger/Plate", (*home,-.005), (.72,.56,.012), (.04,.82,.68))
    box("/HomeCharger/Coil", (*home,.001), (.32,.32,.002), (.15,.92,.79))
    box("/Ground", (0, 0, -.06), (46, 46, .1), (.13, .16, .2))
    animate = None
    if urban:
        from .urban import build_block
        animate = build_block(stage, box, urban, headless)
        move.Set(Gf.Vec3d(*home, 0))
    white = (.95,.97,1.)
    # Guide lines on the ground make sideways travel visible in the chase view.
    segments = zip(route, route[1:]+route[:1]) if not live_map else ()
    for i, ((x,y), (u,v)) in enumerate(segments):
        length = math.hypot(u-x, v-y)
        angle = math.degrees(math.atan2(v-y, u-x))
        for k in range(1, int(length/.45)):
            t = k*.45/length
            box(f"/Line{i}_{k}", (x+t*(u-x), y+t*(v-y), .003 if urban else -.007),
                (.23,.055,.003), (.45,.61,.72), angle)
    parcels = {}
    for i, (x,y) in enumerate(route):
        if urban and i:
            box(f"/Beacon{i}", (x,y,.005), (.24,.24,.008), orange)
            continue
        pickup = (len(route)-i) % 2 == 0
        color = orange if pickup else (0,.48,.5) if i else (.18,.36,.95)
        box(f"/Pad{i}", (x,y,-.005), (1.45,1.15,.01), color)
        for j, dy in enumerate((-.18,.18,0)):
            box(f"/Mark{i}_{j}", (x,y+dy,.001), (.06,.36,.002) if j == 2
                else (.48,.06,.002), white)
        box(f"/Tray{i}", (x+.46,y,.004), (.32,.25,.008), dark)
        if loaded and (i > 0 if preview else pickup):
            path = f"/Cargo{i}"
            parcel = UsdGeom.Xform.Define(stage, path)
            translate = parcel.AddTranslateOp()
            dims = package((x,y), 0, package_cm)[2] if inventory else package_cm
            length, width, height = (v/100 for v in dims)
            translate.Set(Gf.Vec3d(x+.46,y,.008+height/2))
            parcels[i] = translate, parcel.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)
            box(path+"/Box", (0,0,0), (length,width,height), (1,.64,.025))
            box(path+"/Band", (0,0,0), (.032,width+.002,height+.002), (.74,.02,.05))
            box(path+"/Label", (.05,-width/2-.001,0), (.048,.002,min(.035,height*.75)), white)
    box("/Drone/Hull", (0, 0, .115), (.22, .14, .08), orange)
    for i, angle in enumerate((45, -45)):
        box(f"/Drone/Arm{i}", (0, 0, .12), (2*DEFAULT.arm_length_m, .026, .026), dark, angle)
        box(f"/Drone/Skid{i}", (0, (-1)**i*.075, .05), (.19, .014, .1), dark)
    a = DEFAULT.arm_length_m / 2**.5
    blades = []
    for i, (x, y) in enumerate(((a,a), (a,-a), (-a,-a), (-a,a))):
        box(f"/Drone/Motor{i}", (x, y, .145), (.04, .04, .055), dark)
        blade = UsdGeom.Xform.Define(stage, f"/Drone/Rotor{i}")
        blade.AddTranslateOp().Set(Gf.Vec3d(x, y, .18))
        blades.append(blade.AddRotateZOp())
        box(f"/Drone/Rotor{i}/Blade", (0,0,0), (2*DEFAULT.rotor_radius_m,.021,.006), dark)
    camera = None
    if camera_folder:
        from .rtx import PadCamera
        camera = PadCamera(camera_folder)
    angles = [0.] * 4
    previous = time.monotonic()

    def render():
        if hasattr(update, "world"):
            update.world.render()
        else:
            app.update()

    def transfer(index, position, pickup):
        # Move the same package between the loading tray and the stopped aircraft.
        translate, orient = parcels[index if pickup else index-1]
        orient.Set(Gf.Quatd(1,0,0,0))
        x,y,_ = position
        tx,ty = route[index]
        dims = package(route[index if pickup else index-1], 0, package_cm)[2] if inventory else package_cm
        tray_z = .008 + dims[2]/200
        for frame in range(61):
            if not app.is_running():
                raise RuntimeError("Isaac closed during transfer")
            u = min(1., max(0., (frame-12)/36))
            t = u*u*(3-2*u)
            if pickup:
                t = 1-t
            translate.Set(Gf.Vec3d(x+(tx+.46-x)*t, y+(ty-y)*t, .041+(tray_z-.041)*t))
            if not headless:
                set_camera_view(eye=[x+.45,y-.88,.31], target=[x+.19,y,.065])
                time.sleep(.035)
            if not headless or frame % 15 == 0:
                render()
        update.cargo = index if pickup else None

    def update(record, sample, dt):
        nonlocal previous
        if not app.is_running():
            raise RuntimeError("Isaac closed before mission completion")
        c = record.contract
        move.Set(Gf.Vec3d(*c.position))
        turn.Set(Gf.Quatd(*c.attitude))
        if update.cargo is not None:
            translate, orient = parcels[update.cargo]
            q = Gf.Quatd(*c.attitude)
            translate.Set(Gf.Vec3d(*c.position) + q.Transform(Gf.Vec3d(0,0,.041)))
            orient.Set(q)
        for i, speed in enumerate(sample.state.rotor_speed_rad_s):
            angles[i] = (angles[i] + (-1)**(i+1)*speed*dt*57.29578) % 360
            blades[i].Set(angles[i])
        if record.sequence_number % 2 == 0:
            camera_pose = animate(record, sample) if animate else None
            if not headless:
                x, y, z = c.position
                eye, aim = camera_pose or ([x+.68,y-1.38,z+.46], [x,y,z+.1])
                set_camera_view(eye=eye, target=aim)
                time.sleep(max(0, previous + 2*dt - time.monotonic()))
                previous = time.monotonic()
            render()
            if camera:
                camera.update(record)
    def overview():
        if headless:
            return
        xs, ys = zip(*route)
        x, y = (min(xs)+max(xs))/2, (min(ys)+max(ys))/2
        height = max(max(xs)-min(xs)+3, 1.8*(max(ys)-min(ys)+3))
        set_camera_view(eye=[x,y-.18*height,height], target=[x,y,0])
        for _ in range(50):
            if not app.is_running():
                break
            render()
            time.sleep(.04)

    def notify(message):
        if headless:
            return
        import omni.ui as ui
        update.notice = ui.Window("AEROX | Pickup refused", width=410, height=120)
        with update.notice.frame:
            ui.Label(message, word_wrap=True)
        render()

    def idle():
        if not app.is_running():
            raise RuntimeError("Isaac closed while docked")
        render()

    update.idle = idle
    update.notify = notify
    update.overview = overview
    update.cargo = None
    update.transfer = transfer
    return update


def run(args, folder, stream, display):
    energy = EnergyModel.from_config(DEFAULT)
    gate = TelemetryGate(max_age_s=.1, allow_legacy=False)
    route = args.route
    seq = 0
    elapsed = used = last = 0.
    phase = leg = None

    def emit(direction, sample):
        nonlocal seq, elapsed, used, phase, leg, last
        state = sample.state
        # The controller confirms zero RPM again at the same spin-down tick.
        if sample.phase.value == "LANDED" and 0 < max(state.rotor_speed_rad_s) <= .1:
            return
        dt = sample.time_s - (last if direction == leg else 0)
        last = sample.time_s
        elapsed += dt
        seq += 1

        name = sample.phase.value
        if (direction, name) != (leg, phase):
            print(f"{elapsed:6.2f}s {direction} {name}", flush=True)
            leg, phase = direction, name
        mode = {"TAKEOFF":"takeoff", "HOVER":"hover", "LANDING":"land",
                "LANDED":"land"}.get(name, "cruise")
        power = energy.power(DEFAULT.empty_mass_kg + payload, state.velocity_m_s,
                             airborne=name != "LANDED").battery_w
        used += power * dt / 3600
        record = make_snapshot(
            drone_id="d1", source_id="physx_state" if args.physx else "aerox_cpu_plant", mission_id=folder.name,
            sequence_number=seq, timestamp=elapsed, position=state.position_m,
            velocity=state.velocity_m_s, attitude=quaternion_from_yaw_pitch_roll(*reversed(state.attitude_rad)),
            flight_mode=mode, payload_mass=payload, job=job,
            battery_state=BatteryState(22.2, power/22.2, 1-used/DEFAULT.battery_capacity_wh, 25, 1),
            wind=Wind(0,0,0,0), fault_flags=FaultFlags(),
            compartment_state=CompartmentState("LOCKED", True, True, 25),
            dock_state=DockState("FREE", 25, True), maintenance_state=MaintenanceState("READY",0,0,1))
        ok, reason = gate.accept(record, elapsed, "ENU")
        if not ok:
            raise RuntimeError(reason)
        line = record.to_json()
        print(line, file=stream)
        if args.ros_stream:
            print(line, file=args.ros_stream, flush=True)
        if display:
            display(record, sample, dt)

    options = {}
    if args.physx:
        from .physx_drone import FlightPlant
        options["plant_step"] = FlightPlant(0.)
        display.world = options["plant_step"].world
    events = []
    legs = []
    position = (0.,0.,0.)
    payload = 0.
    success = True
    reason = "Route completed"
    if getattr(args, "urban", False):
        from aerox_core.simulation.urban import run_urban_flight
        job = Job("urban-loop", (*route[0],0.), (*route[1],0.), 0., 360. if args.pilot else 180., False)
        if display:
            display.overview()
        pilot = None
        server = None
        rig = slam = voxel = None
        estimates = []
        from aerox_core.simulation.voxel_map import LocalVoxelMap
        voxel = LocalVoxelMap(resolution=.5)
        if args.pilot:
            from .commands import Pilot
            from aerox_core.simulation.local_map import scan
            if args.slam:
                from aerox_core.simulation.scan_slam import ScanSlam
                if display:
                    from .depth_scan import DepthRig
                    rig = DepthRig()
                slam = ScanSlam(route[0], args.block.seed, "Isaac RTX depth" if rig else "CPU rays")
            pilot = Pilot(route, slam)
            pad = (*route[0], 0.)
            pilot.publish(0., pad, 0.)
            server = pilot.serve()

        def sample_update(sample):
            emit("urban", sample)
            if pilot:
                stamp = pilot.map.stamp
                pose = sample.state.position_m
                t = sample.time_s
                if slam:
                    slam.predict(t, sample.state.velocity_m_s)
                    if rig:
                        # Isaac updates the USD actors on even telemetry frames.
                        frame = rig.capture(t, pose) if seq % 2 == 0 else None
                        readings = frame[:2] if frame else None
                    elif pose[2] >= 4.1 and (stamp is None or t-stamp >= .2-1e-8):
                        readings = scan(args.block, t, pose)
                    else:
                        readings = None
                    if readings is not None:
                        slam.observe(t, pose[2], *readings)
                        if rig:
                            voxel.integrate_enu((*slam.xy, pose[2]), frame[2])
                            pilot.voxel = (voxel.resolution, voxel.frames, voxel.layers())
                        estimates.append(dict(time_s=t, **slam.info(),
                                              xy_error_m=math.dist(slam.xy, pose[:2])))
                    pose = (*slam.xy, pose[2])
                elif stamp is None or t-stamp >= .2-1e-8:
                    pilot.map.update(t, pose, *scan(args.block, t, pose))
                pilot.publish(t, pose, math.hypot(*sample.state.velocity_m_s))
                if not display or args.headless:
                    time.sleep(max(0., started + sample.time_s - time.monotonic()))

        try:
            if pilot:
                while pilot.mode == "Docked":
                    pilot.poll(0., pilot.home)
                    pilot.publish(0., pad, 0.)
                    if display:
                        display.idle()
                    time.sleep(.04)
            started = time.monotonic()
            result = run_urban_flight(args.block, args.policy, on_sample=sample_update,
                                      live_target=pilot.guide if pilot else None)
            if pilot:
                result["commands"] = pilot.events
                result["navigation"] = "live local occupancy"
                result["local_map"] = pilot.map.snapshot()
                if slam:
                    result["localization"] = slam.info()
                    result["localization_trace"] = estimates
                    result["voxel_map"] = dict(resolution_m=voxel.resolution,
                        free_voxels=len(voxel.free), occupied_voxels=len(voxel.occupied),
                        frames=voxel.frames, truncated=voxel.truncated)
                    result["final_xy_error_m"] = math.dist(slam.xy, result["flight"].position_m[:2])
        finally:
            if server:
                server.shutdown()
                server.server_close()
            if rig:
                rig.close()
        flight = result.pop("flight")
        gap = result["minimum_obstacle_clearance_m"]
        success = (flight.phase == FlightPhase.COMPLETED and result["contact_incidents"] == 0
                   and gap is not None and gap >= .5)
        result.update(label="SIMULATION RESULTS", success=success, state=flight.phase.value,
                      reason=flight.reason, elapsed_s=flight.elapsed_s, samples=seq,
                      flight_energy_wh=used, scenario=args.block.as_dict(),
                      dynamics="AEROX CPU", viewer="Isaac Sim" if display else "none")
        (folder / "result.json").write_text(json.dumps(result, indent=2))
        print(f"{flight.phase.value} clearance={gap} m contacts={result['contact_incidents']} "
              f"gate={'PASS' if success else 'FAIL'} {folder}", flush=True)
        if display:
            display.overview()
        return 0 if success else 1
    stops = list(range(len(route))) + [0]
    def parcel(i):
        if args.inventory:
            return package(route[i], args.payload, args.package_cm)
        return str(i), args.payload, args.package_cm

    refused = False
    estimate = sum(energy.estimate(DEFAULT.empty_mass_kg + DEFAULT.max_payload_kg,
                    math.dist(route[i],route[j])).total_wh for i,j in zip(stops, stops[1:]))
    if estimate > DEFAULT.battery_capacity_wh * (1-DEFAULT.reserve_fraction):
        raise ValueError("Route exceeds battery budget with reserve")

    def transfer(index, pickup):
        nonlocal payload
        if not args.payload:
            return
        if not pickup:
            handover = HandoverMachine.create("demo", 100., payload_mass_kg=payload)
            inputs = dict(armed=False, motor_rpm=0., pad_clear=True, power_available=True,
                          network_available=True, lid_closed=True, latch_confirmed=True,
                          measured_payload_mass_kg=payload)
            handover.transition("DISARM", 1., **inputs)
            handover.transition("VERIFY_CODE", 2., "demo", **inputs)
            inputs["lid_closed"] = False
            handover.transition("OPEN", 2.5, **inputs)
            inputs["measured_payload_mass_kg"] = 0.
            handover.transition("PARCEL_REMOVED", 3., **inputs)
            inputs["lid_closed"] = True
            handover.transition("RELOCK", 4., **inputs)
        action = "PICKUP" if pickup else "DELIVERY"
        print(action, index, route[index], flush=True)
        if display:
            display.transfer(index, position, pickup)
        payload = parcel(index)[1] if pickup else 0.
        events.append(dict(action=action, pad=index, time_s=elapsed, payload_after_kg=payload))

    if display:
        display.overview()
    for i,j in zip(stops, stops[1:]):
        pickup = (len(route)-i) % 2 == 0
        if pickup and args.payload:
            label, measured, dims = parcel(i)
            events.append(dict(action="WEIGH", pad=i, station=label, time_s=elapsed,
                               measured_kg=measured, dimensions_cm=dims))
            print(f"Scale at {label}: {measured:.3f} kg", flush=True)
            if measured > DEFAULT.max_payload_kg:
                refused = True
                j = 0
                pickup = False
                reason = (f"The package at pad {label} is too heavy. It weighs "
                          f"{measured*1000:.0f} grams. My limit is "
                          f"{DEFAULT.max_payload_kg*1000:.0f} grams. I'm returning home empty.")
                events.append(dict(action="OVERWEIGHT", pad=i, station=label,
                                   time_s=elapsed, payload_after_kg=0., message=reason))
                print("OVERWEIGHT " + reason, flush=True)
                if display and not args.headless:
                    display.notify(reason)
                    try:
                        subprocess.run(["spd-say", reason], check=True, timeout=2,
                                       env={k:v for k,v in os.environ.items()
                                            if k not in ("LD_LIBRARY_PATH", "LD_PRELOAD", "PYTHONPATH")})
                    except (OSError, subprocess.SubprocessError) as exc:
                        print(f"Voice unavailable: {exc}", flush=True)
            else:
                transfer(i, True)
        job = Job(f"leg-{i}", (*route[i],0.), (*route[j],0.), elapsed, elapsed+180., False)
        cfg = NavigationConfig(max_duration_s=180.)
        pad = PadApproach(route[j], seed=42+i, blocked=args.blocked and pickup)
        flight = run_flight((Waypoint((*route[j],cfg.hover_height_m)),), config=cfg,
            origin_m=position, landing_guidance=pad, safety=SafetyState(False,True,payload,
                battery_fraction=1-used/DEFAULT.battery_capacity_wh),
            observe=lambda sample: emit(f"{i}->{j}", sample), **options)
        position = flight.position_m
        legs.append(dict(start=i, target=j, payload_kg=payload, position_m=position,
                         state=flight.phase.value, events=flight.events))
        if flight.phase != FlightPhase.COMPLETED or pad.error(position) > DEFAULT.safety.pad_radius_m:
            success = False
            reason = flight.reason if flight.phase != FlightPhase.COMPLETED else "Outside pad"
            break
        if refused:
            events.append(dict(action="RETURNED_EMPTY", pad=0, time_s=elapsed))
            break
        if pickup:
            transfer(j, False)
    state = "COMPLETED" if success else "ABORTED"
    if success and refused:
        state = "RETURNED_EMPTY"
    report = dict(delivery_refused=refused, label="SIMULATION RESULTS", success=success, state=state, reason=reason,
                  route=route, legs=legs, events=events, samples=seq, flight_energy_wh=used,
                  dynamics="Isaac PhysX" if args.physx else "AEROX CPU", viewer="Isaac Sim" if display else "none")
    (folder / "result.json").write_text(json.dumps(report, indent=2))
    print(state, reason, folder, flush=True)
    if display:
        display.overview()
    return 0 if success else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--cpu", action="store_true")
    modes.add_argument("--headless", action="store_true")
    parser.add_argument("--console", action="store_true")
    parser.add_argument("--package-cm", type=lambda v: tuple(map(float,v.split(","))), default=None)
    parser.add_argument("--payload", type=float, default=None, metavar="KG")
    parser.add_argument("--physx", action="store_true")
    parser.add_argument("--camera", action="store_true")
    parser.add_argument("--blocked", action="store_true")
    parser.add_argument("--route", type=parse_route, default=LOCATIONS,
                        help="ordered x,y stops in metres, for example 0,0;6,0;5,4;0,6")
    parser.add_argument("--slam", action="store_true", help="pilot with scan matching and Isaac RTX depth (CPU uses simulated rays)")
    parser.add_argument("--pilot", action="store_true", help="interactive urban command panel")
    parser.add_argument("--urban", action="store_true", help="planned Ottawa-inspired flight loop")
    parser.add_argument("--seed", type=int)
    parser.add_argument("--hybrid", action="store_true", help="train and use urban Q residual")
    args = parser.parse_args()
    if args.slam:
        args.pilot = True
        if args.hybrid:
            parser.error("SLAM requires conventional tracking. The hybrid uses a separate synthetic sensor.")
    if args.pilot:
        args.urban = True
    args.block = None
    if args.urban:
        if (args.console or args.physx or args.blocked or args.route is not LOCATIONS
                or args.package_cm is not None or args.payload is not None):
            parser.error("--urban uses its own CPU route and empty aircraft")
        from aerox_core.simulation.urban import make_ottawa_block, _planned_route, train_urban_6dof_policy
        args.block = make_ottawa_block(17 if args.seed is None else args.seed)
        args.route = (((-12.,-5.), *args.block.route_m[1:-1]) if args.pilot
                      else _planned_route(args.block)[:-1])
        args.payload = 0.
        args.policy = None
        if args.hybrid:
            print("Training urban policy before Isaac startup", flush=True)
            args.policy, training = train_urban_6dof_policy(progress_callback=lambda row: print(row, flush=True))
            if not all(g["passed"] for g in training["stage_gates"]):
                parser.error("urban curriculum held")
    elif args.hybrid or args.seed is not None:
        parser.error("--seed and --hybrid require --urban")
    if args.console and (args.cpu or args.headless):
        parser.error("The console needs the Isaac desktop window")
    if args.cpu and (args.physx or args.camera):
        parser.error("PhysX and camera require Isaac")
    args.inventory = args.payload is None and args.package_cm is None
    args.package_cm = args.package_cm or (20.,10.,5.)
    if len(args.package_cm)!=3 or any(x<=0 or x>100 for x in args.package_cm):
        parser.error("Package dimensions must be three values from 0 to 100 cm")
    args.payload = math.prod(args.package_cm)/1e6*250 if args.payload is None else args.payload
    if not 0 <= args.payload <= DEFAULT.max_payload_kg:
        parser.error(f"Pre-arm refusal. Payload must be 0 to {DEFAULT.max_payload_kg} kg")
    args.ros_stream = os.fdopen(3, "w") if os.getenv("AEROX_ROS_PIPE") == "1" else None
    folder = Path("artifacts/single") / uuid4().hex
    folder.mkdir(parents=True)
    print("SIMULATION RESULTS | ", "PhysX" if args.physx else "AEROX CPU", folder, flush=True)
    app = None
    try:
        if not args.cpu:
            sys.argv = sys.argv[:1]
            from isaacsim import SimulationApp
            app = SimulationApp({"headless": args.headless, "width": 800, "height": 450,
                                 "multi_gpu": False, "anti_aliasing": 0, "active_gpu": 0})
        if args.console:
            from .console import wait_for_mission
            if not wait_for_mission(app, args, scene):
                return 0
        with (folder / "telemetry.jsonl").open("w") as stream:
            return run(args, folder, stream, scene(app, args.headless, args.route, args.payload > 0, folder if args.camera else None, args.package_cm, args.inventory, urban=args.block, live_map=args.pilot) if app else None)
    except Exception:
        import traceback
        (folder / "error.log").write_text(traceback.format_exc())
        print("Simulation error log", folder / "error.log", flush=True)
        raise
    finally:
        if args.ros_stream:
            args.ros_stream.close()
        if app is not None:
            app.close()


if __name__ == "__main__":
    sys.exit(main())
