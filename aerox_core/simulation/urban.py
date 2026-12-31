"""Low-cost deterministic urban obstacle scenarios for single-drone navigation.

This is a geographic sketch, not a surveyed Ottawa map or photorealistic world.
Coordinates are local ENU metres. Moving agents follow seeded, bounded paths.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import random


@dataclass(frozen=True)
class UrbanObstacle:
    obstacle_id: str
    kind: str
    radius_m: float
    path_start_m: tuple[float, float]
    path_end_m: tuple[float, float]
    speed_m_s: float
    phase_s: float = 0.0

    def position_at(self, time_s: float) -> tuple[float, float]:
        if self.speed_m_s == 0:
            return self.path_start_m
        length = math.dist(self.path_start_m, self.path_end_m)
        if length == 0:
            return self.path_start_m
        progress = ((time_s + self.phase_s) * self.speed_m_s / length) % 2.0
        fraction = progress if progress <= 1.0 else 2.0 - progress
        return tuple(a + fraction * (b - a)
                     for a, b in zip(self.path_start_m, self.path_end_m))


@dataclass(frozen=True)
class UrbanScenario:
    seed: int
    label: str
    route_m: tuple[tuple[float, float], ...]
    obstacles: tuple[UrbanObstacle, ...]
    map_note: str = "Ottawa-inspired compact block; illustrative geometry, not surveyed map data"

    def as_dict(self) -> dict:
        return {"seed": self.seed, "label": self.label,
                "route_m_enu": [list(p) for p in self.route_m],
                "obstacles": [{"id": o.obstacle_id, "kind": o.kind,
                               "radius_m": o.radius_m, "start_m": list(o.path_start_m),
                               "end_m": list(o.path_end_m), "speed_m_s": o.speed_m_s,
                               "phase_s": o.phase_s} for o in self.obstacles],
                "map_note": self.map_note}


def make_ottawa_block(seed: int = 42, *, people: int = 3, cars: int = 2,
                      trees: int = 4) -> UrbanScenario:
    """Create a small bounded block with capped, reproducible agent counts."""
    if type(seed) is not int or any(type(n) is not int or n < 0
                                    for n in (people, cars, trees)):
        raise ValueError("seed and nonnegative entity counts must be integers")
    if people > 8 or cars > 5 or trees > 12:
        raise ValueError("low-resource scenario entity cap exceeded")
    rng = random.Random(seed)
    route = ((-12.0, -4.0), (0.0, -4.0), (10.0, 3.0), (0.0, 11.0), (-12.0, -4.0))
    rows: list[UrbanObstacle] = []
    for i in range(people):
        y = rng.uniform(-1.0, 7.0)
        rows.append(UrbanObstacle(f"person-{i+1}", "person", .35,
            (-10.0, y), (9.0, y + rng.uniform(-2.0, 2.0)), rng.uniform(.7, 1.6),
            rng.uniform(0.0, 12.0)))
    for i in range(cars):
        y = -7.0 + i * 4.0
        rows.append(UrbanObstacle(f"car-{i+1}", "car", 1.2,
            (-14.0, y), (14.0, y), rng.uniform(3.0, 7.0), rng.uniform(0.0, 10.0)))
    tree_sites = ((-8., 5.), (-3., 8.), (5., 8.), (12., -2.), (2., -9.), (-9., -10.),
                  (12., 10.), (-13., 1.), (7., -11.), (-1., 2.), (10., 5.), (-6., -7.))
    for i, site in enumerate(tree_sites[:trees]):
        rows.append(UrbanObstacle(f"tree-{i+1}", "tree", .8, site, site, 0.0))
    return UrbanScenario(seed, "ottawa_compact_block", route, tuple(rows))


@dataclass(frozen=True)
class NavigationScore:
    seed: int
    policy: str
    completed: bool
    collisions: int
    minimum_clearance_m: float
    route_length_m: float
    elapsed_s: float
    fallback_steps: int


_TURN_ACTIONS = (-0.65, -0.32, 0.0, 0.32, 0.65)


def _observation_key(x: float, y: float, gx: float, gy: float,
                    observed: tuple[float, float, float] | None) -> tuple[int, ...]:
    """Coarse goal bearing and nearest observed obstacle, no scene truth."""
    goal_angle = math.atan2(gy-y, gx-x)
    nearest = observed if observed is not None else (8.0, 0.0, 0.0)
    distance, angle, speed = nearest
    angle = math.remainder(angle - goal_angle, math.tau)
    dist_bin = 0 if distance < 1.0 else 1 if distance < 2.5 else 2 if distance < 5 else 3
    angle_bin = min(3, max(0, int((angle + math.pi) / (math.pi / 2))))
    speed_bin = 0 if speed < .1 else 1 if speed < 2.5 else 2
    goal_bin = min(3, max(0, int((goal_angle + math.pi) / (math.pi / 2))))
    return goal_bin, dist_bin, angle_bin, speed_bin


def _observe_nearest(x: float, y: float, scenario: UrbanScenario, time_s: float,
                     rng: random.Random, history: list, *, latency_steps: int,
                     dropout_probability: float, camera_heading_rad: float = 0.0) -> tuple[float, float, float] | None:
    """Noisy range/bearing/speed observation with fixed sample delay and dropout."""
    sample=None
    if scenario.obstacles:
        # Render and detect through the small RGB camera interface. The renderer
        # sees scene geometry; policy input is derived only from detected pixels.
        from aerox_core.sensors.camera import (detect_urban_obstacles, urban_front_frame,
                                               urban_front_depth)
        forward=[]
        c,s=math.cos(camera_heading_rad),math.sin(camera_heading_rad)
        for obstacle in scenario.obstacles:
            ox,oy=obstacle.position_at(time_s); dx,dy=ox-x,oy-y
            f=dx*c+dy*s; lateral=-dx*s+dy*c
            if f>.1: forward.append((f,lateral,obstacle.kind))
        objects=tuple(forward)
        detected=detect_urban_obstacles(urban_front_frame(objects),urban_front_depth(objects))
        if detected:
            item=min(detected,key=lambda d:d.range_m)
            # Class prior only. Never read an actor's true speed.
            speed={"tree":0., "person":1.2, "car":5.}[item.kind]
            # Detector bearing is camera-relative; observation bins compare it
            # with the world-frame goal bearing, so rotate it back to ENU.
            world_bearing=camera_heading_rad+item.bearing_rad
            sample=(min(12.,max(0.,item.range_m+rng.gauss(0,.18))),
                    world_bearing+rng.gauss(0,.07),max(0.,speed+rng.gauss(0,.25)))
    history.append(sample)
    if len(history) <= latency_steps:
        return None
    delayed = history.pop(0)
    return None if rng.random() < dropout_probability else delayed


def _curriculum_scene(stage: int, seed: int) -> UrbanScenario:
    """Progress from one static obstacle to moving agents and full traffic."""
    from dataclasses import replace
    full=make_ottawa_block(seed)
    if stage == 1:
        obstacle=UrbanObstacle("tree-1","tree",.8,(-3.,-4.),(-3.,-4.),0.)
        return replace(full,label="curriculum_static_obstacle",obstacles=(obstacle,))
    if stage == 2:
        obstacle=UrbanObstacle("person-1","person",.35,(-8.,-4.),(8.,-4.),1.2,seed%7)
        return replace(full,label="curriculum_moving_agent",obstacles=(obstacle,))
    return replace(full,label="curriculum_urban_traffic")


def train_urban_policy(*, train_seeds: tuple[int, ...] = tuple(range(100, 112)),
                       episodes_per_seed: int = 2, alpha: float = .18,
                       gamma: float = .94, epsilon: float = .20,
                       latency_steps: int = 2, dropout_probability: float = .04,
                       progress_callback=None) -> tuple[dict, dict]:
    """Train a small tabular local-heading residual policy on seeded scenes."""
    if (not train_seeds or episodes_per_seed < 1 or not 0 < alpha <= 1 or not 0 <= gamma < 1
            or not 0 <= epsilon <= 1 or latency_steps < 0 or not 0 <= dropout_probability < 1):
        raise ValueError("invalid urban policy training configuration")
    q: dict[tuple[int, ...], list[float]] = {}
    rng = random.Random(0xA370)
    total_episodes=len(train_seeds)*episodes_per_seed
    episode_number=0
    for seed in train_seeds:
        for episode in range(episodes_per_seed):
            episode_number += 1
            stage_size=max(1,total_episodes//3)
            stage=min(3,(episode_number-1)//stage_size+1)
            scene = _curriculum_scene(stage,(seed * 1_000_003 + episode * 97_409) & 0x7fffffff)
            x, y = scene.route_m[0]
            segment, time_s = 1, 0.0
            history=[]; sensor_rng=random.Random(seed*71+episode*101)
            contacts=0; path_length=0.0; start=(x,y)
            for _ in range(900):
                if segment >= len(scene.route_m): break
                gx, gy = scene.route_m[segment]
                if math.dist((x,y),(gx,gy)) < .6:
                    if segment == len(scene.route_m)-1: break
                    segment += 1; continue
                observed=_observe_nearest(x,y,scene,time_s,sensor_rng,history,
                    latency_steps=latency_steps,dropout_probability=dropout_probability,
                    camera_heading_rad=math.atan2(gy-y,gx-x))
                key = _observation_key(x,y,gx,gy,observed)
                values = q.setdefault(key, [0.0] * len(_TURN_ACTIONS))
                action = rng.randrange(len(_TURN_ACTIONS)) if rng.random() < epsilon else max(range(len(values)), key=lambda i:(values[i],-abs(_TURN_ACTIONS[i])))
                angle = math.atan2(gy-y,gx-x) + _TURN_ACTIONS[action]
                nx, ny = x+2*math.cos(angle)*.1, y+2*math.sin(angle)*.1
                gap = min((math.hypot(nx-o.position_at(time_s+.1)[0],ny-o.position_at(time_s+.1)[1])-o.radius_m for o in scene.obstacles), default=8.0)
                progress = math.dist((x,y),(gx,gy))-math.dist((nx,ny),(gx,gy))
                reward = progress - .025 - (12.0 if gap <= 0 else 0.0) - (1.0 if gap < .5 else 0.0)
                contacts += int(gap <= 0)
                next_observed=_observe_nearest(nx,ny,scene,time_s+.1,sensor_rng,history,
                    latency_steps=latency_steps,dropout_probability=dropout_probability,
                    camera_heading_rad=math.atan2(gy-ny,gx-nx))
                next_key = _observation_key(nx,ny,gx,gy,next_observed)
                next_values = q.get(next_key, [0.0] * len(_TURN_ACTIONS))
                values[action] += alpha*(reward+gamma*max(next_values)-values[action])
                path_length += math.dist((x,y),(nx,ny))
                x,y,time_s=nx,ny,time_s+.1
            if progress_callback is not None:
                progress_callback({"episode": episode_number, "episodes": total_episodes,
                    "seed": seed, "episode_index_for_seed": episode+1,
                    "curriculum_stage": stage,
                    "contacts": contacts, "route_completed": segment == len(scene.route_m)-1,
                    "route_progress_m": round(math.dist(start,(x,y)),3),
                    "path_length_m": round(path_length,3), "q_states": len(q)})
    return q, {"train_seeds": list(train_seeds), "episodes_per_seed": episodes_per_seed,
               "q_states": len(q), "observation": "color detections from 64x48 synthetic front-camera RGB; noisy/delayed range/bearing and estimated class speed",
               "latency_steps": latency_steps, "dropout_probability": dropout_probability,
               "actions": list(_TURN_ACTIONS), "reward": "progress - step cost - 12-point collision penalty - 1-point clearance penalty below 0.5 m"}


def score_trained_navigation(scenario: UrbanScenario, q: dict, *, dt_s: float = .1,
                             speed_m_s: float = 2.0, latency_steps: int = 2,
                             dropout_probability: float = .04) -> NavigationScore:
    """Evaluate a trained policy on observation bins; unknown states go straight."""
    x,y=scenario.route_m[0]; segment=1; elapsed=length=0.0
    minimum=math.inf; collisions=fallbacks=0
    history=[]; sensor_rng=random.Random(scenario.seed ^ 0xC0FFEE)
    for _ in range(1200):
        if segment >= len(scenario.route_m): break
        gx,gy=scenario.route_m[segment]
        if math.dist((x,y),(gx,gy)) < .6:
            if segment == len(scenario.route_m)-1: break
            segment += 1; continue
        observed=_observe_nearest(x,y,scenario,elapsed,sensor_rng,history,
            latency_steps=latency_steps,dropout_probability=dropout_probability,
            camera_heading_rad=math.atan2(gy-y,gx-x))
        key=_observation_key(x,y,gx,gy,observed)
        values=q.get(key)
        action=max(range(len(values)),key=lambda i:(values[i],-abs(_TURN_ACTIONS[i]))) if values else 2
        if values is None: fallbacks+=1
        angle=math.atan2(gy-y,gx-x)+_TURN_ACTIONS[action]
        nx,ny=x+speed_m_s*math.cos(angle)*dt_s,y+speed_m_s*math.sin(angle)*dt_s
        length+=math.dist((x,y),(nx,ny)); x,y=nx,ny; elapsed+=dt_s
        for obstacle in scenario.obstacles:
            ox,oy=obstacle.position_at(elapsed); gap=math.hypot(x-ox,y-oy)-obstacle.radius_m
            minimum=min(minimum,gap)
            if gap<=0: collisions+=1
    return NavigationScore(scenario.seed,"trained_tabular",segment==len(scenario.route_m)-1 and math.dist((x,y),scenario.route_m[-1])<1.0,
        collisions,minimum if math.isfinite(minimum) else 0.0,length,elapsed,fallbacks)


def _clearance(scene, position, time_s):
    x, y, z = position
    gaps = []
    for obstacle in scene.obstacles:
        ox, oy = obstacle.position_at(time_s)
        height = {"person": 1.8, "car": 2.2, "tree": 8.0}[obstacle.kind]
        gaps.append(math.hypot(x-ox, y-oy, max(0., z-height, -z)) - obstacle.radius_m)
    return min(gaps, default=math.inf)


def _planned_route(scene):
    """Use a surveyed-in-simulation median pad and bypass mapped static trees."""
    pad = (-12., -5.)
    route = [pad]
    trees = [o for o in scene.obstacles if o.kind == "tree" and not o.speed_m_s]
    for goal in (*scene.route_m[1:-1], pad):
        x, y = route[-1]
        length = math.dist((x, y), goal)
        if not length:
            continue
        dx, dy = (goal[0]-x)/length, (goal[1]-y)/length
        bypasses = []
        for tree in trees:
            tx, ty = tree.path_start_m
            along = (tx-x)*dx + (ty-y)*dy
            side = (ty-y)*dx - (tx-x)*dy
            margin = tree.radius_m + 1.5
            if 0 < along < length and abs(side) < margin:
                offset = math.copysign(margin, side)
                bypasses.append((along, (tx+dy*offset, ty-dx*offset)))
        route.extend(point for _, point in sorted(bypasses))
        route.append(goal)
    return tuple(route)


def trained_velocity_residual(scenario, q, *, training_rng=None, alpha=.18, gamma=.94,
                              epsilon=0.):
    """Hold each action for 100 ms. End the Q transition at leg changes."""
    from aerox_core.flight.control import limit_xy
    history = []
    rng = random.Random(scenario.seed ^ 0xC0FFEE)
    pending = None
    next_time = 0.
    action = 2
    worst = math.inf

    def update(position, key=None):
        nonlocal pending, worst
        if pending is not None:
            old_key, old_action, goal, distance = pending
            progress = distance - math.dist(position, goal)
            reward = progress - .02 - .01*abs(_TURN_ACTIONS[old_action])
            reward -= 12. if worst <= 0 else 2.*max(0., .8-worst)
            values = q.setdefault(old_key, [0.]*len(_TURN_ACTIONS))
            future = 0. if key is None else gamma*max(q.get(key, [0.]))
            values[old_action] += alpha*(reward + future - values[old_action])
        pending = None
        worst = math.inf

    def residual(time_s, state, target, nominal_reference):
        nonlocal pending, next_time, action, worst
        pos = state.position_m
        x, y = pos[:2]
        gx, gy = target[:2]
        if pending is not None:
            worst = min(worst, _clearance(scenario, pos, time_s))
        if time_s + 1e-9 >= next_time:
            next_time = time_s + .1
            observed = _observe_nearest(x, y, scenario, time_s, rng, history,
                latency_steps=2, dropout_probability=.04,
                camera_heading_rad=math.atan2(gy-y, gx-x))
            key = _observation_key(x, y, gx, gy, observed) if observed else None
            update(pos, key if pending and pending[2] == target else None)
            action = 2
            if key is not None:
                values = q.get(key)
                if training_rng and training_rng.random() < epsilon:
                    action = training_rng.randrange(len(_TURN_ACTIONS))
                elif values:
                    action = max(range(len(values)), key=lambda i: (values[i], -abs(_TURN_ACTIONS[i])))
                if training_rng:
                    pending = key, action, target, math.dist(pos, target)
        vx, vy = nominal_reference[:2]
        angle = _TURN_ACTIONS[action]
        c, s = math.cos(angle), math.sin(angle)
        return (*limit_xy((c-1)*vx-s*vy, s*vx+(c-1)*vy, .25), 0.)
    residual.finish = update
    return residual


def run_urban_flight(scenario, q, *, altitude_m=None, training_rng=None, epsilon=0.,
                     planned=True, on_sample=None, live_target=None):
    from aerox_core.flight import NavigationConfig, Waypoint, run_flight
    if live_target:
        points = ((-12.,-5.), *scenario.route_m[1:-1], (-12.,-5.))
    else:
        points = _planned_route(scenario) if planned else ((0., 0.), *scenario.route_m[1:])
    height = altitude_m if altitude_m is not None else (4.6 if planned else 1.5)
    route = () if live_target else tuple(Waypoint((*xy, height), acceptance_radius_m=.8) for xy in points[1:])
    residual = trained_velocity_residual(scenario, q, training_rng=training_rng,
        epsilon=epsilon) if q is not None else None
    clearance = math.inf
    contacts = 0
    previous_contact = False

    def observe(sample):
        nonlocal clearance, contacts, previous_contact
        gap = _clearance(scenario, sample.state.position_m, sample.time_s)
        clearance = min(clearance, gap)
        contacts += int(gap <= 0 and not previous_contact)
        previous_contact = gap <= 0
        if on_sample is not None:
            on_sample(sample)
        if training_rng and residual and sample.phase.value != "WAYPOINT":
            residual.finish(sample.state.position_m)

    result = run_flight(route, origin_m=(*points[0], 0.),
        config=NavigationConfig(hover_height_m=height if planned else 1.,
                                max_duration_s=360. if live_target else 120.),
        live_target=live_target,
        velocity_residual=residual, observe=observe)
    if training_rng and residual:
        residual.finish(result.position_m)
    return {"flight": result, "route_xy_m": points, "altitude_m": height,
            "minimum_obstacle_clearance_m": clearance if math.isfinite(clearance) else None,
            "contact_incidents": contacts,
            "controller": "tabular residual + conventional" if q is not None else "conventional"}


def train_urban_6dof_policy(*, episodes_per_stage: int = 2, gate_episodes_per_stage: int = 10,
                            gate_pass_rate: float = .90, progress_callback=None):
    """Train the shared Q table directly through staged 6-DOF CPU episodes."""
    if type(episodes_per_stage) is not int or not 1 <= episodes_per_stage <= 8:
        raise ValueError("episodes_per_stage must be between 1 and 8")
    if type(gate_episodes_per_stage) is not int or gate_episodes_per_stage < 10 or not 0.9 <= gate_pass_rate <= 1:
        raise ValueError("curriculum gates require at least 10 episodes and a pass rate of at least 0.90")
    q={}; reports=[]; stage_gates=[]; episode_no=0
    for stage in (1,2,3):
        for index in range(episodes_per_stage):
            seed=500+stage*100+index
            rng=random.Random(seed ^ 0x61D0F)
            scene=_curriculum_scene(stage,seed)
            result=run_urban_flight(scene,q,training_rng=rng,epsilon=max(.08,.35-.08*stage))
            flight=result["flight"]
            row={"episode":episode_no+1,"episodes":3*episodes_per_stage,
                 "curriculum_stage":stage,"seed":seed,
                 "route_completed":flight.phase.value=="COMPLETED",
                 "contacts":result["contact_incidents"],
                 "minimum_clearance_m":result["minimum_obstacle_clearance_m"],
                 "q_states":len(q)}
            reports.append(row);episode_no+=1
            if progress_callback: progress_callback(row)
        gate_rows=[]
        for gate_index in range(gate_episodes_per_stage):
            gate_seed=10_000+stage*100+gate_index
            gate=run_urban_flight(_curriculum_scene(stage,gate_seed),q)
            gate_flight=gate["flight"]
            passed=(gate_flight.phase.value=="COMPLETED" and gate["contact_incidents"]==0
                    and gate["minimum_obstacle_clearance_m"] is not None
                    and gate["minimum_obstacle_clearance_m"]>=.5)
            gate_rows.append({"seed":gate_seed,"passed":passed,
                "completed":gate_flight.phase.value=="COMPLETED",
                "contacts":gate["contact_incidents"],
                "minimum_clearance_m":gate["minimum_obstacle_clearance_m"]})
            if progress_callback:
                progress_callback({"episode":episode_no,"episodes":3*episodes_per_stage,
                    "curriculum_stage":stage,"seed":gate_seed,"contacts":gate["contact_incidents"],
                    "route_completed":gate_flight.phase.value=="COMPLETED",
                    "minimum_clearance_m":gate["minimum_obstacle_clearance_m"],"q_states":len(q),
                    "gate":"PASS" if passed else "FAIL"})
        pass_rate=sum(row["passed"] for row in gate_rows)/len(gate_rows)
        stage_gates.append({"stage":stage,"episodes":gate_rows,"pass_rate":pass_rate,
                            "required_pass_rate":gate_pass_rate,"passed":pass_rate>=gate_pass_rate})
        if pass_rate < gate_pass_rate: break
    return q,{"method":"online tabular Q-learning in CPU 6-DOF flight loop",
              "curriculum_stages":["single_static_obstacle","single_moving_person","full_urban_traffic"],
              "episodes_per_stage":episodes_per_stage,"gate_episodes_per_stage":gate_episodes_per_stage,
              "gate_pass_rate":gate_pass_rate,"episodes":reports,
              "stage_gates":stage_gates,"q_states":len(q)}


def score_reference_navigation(scenario: UrbanScenario, *, policy: str = "conventional",
                               dt_s: float = .1, speed_m_s: float = 2.0,
                               safety_radius_m: float = 2.0) -> NavigationScore:
    """Score a 2D route-following baseline and bounded reactive hybrid.

    The hybrid adds a small repulsive velocity residual from obstacle truth as a
    deliberately optimistic first experiment. Sensor-observation integration
    is a subsequent step; results must not be presented as perception evidence.
    """
    if policy not in {"conventional", "hybrid"} or dt_s <= 0 or speed_m_s <= 0:
        raise ValueError("invalid navigation scoring configuration")
    points = scenario.route_m
    x, y = points[0]
    segment = 1
    elapsed = length = 0.0
    minimum = math.inf
    collisions = fallbacks = 0
    limit = 1200
    for _ in range(limit):
        gx, gy = points[segment]
        dx, dy = gx-x, gy-y
        distance = math.hypot(dx, dy)
        if distance < .6:
            if segment == len(points)-1:
                break
            segment += 1
            continue
        vx, vy = dx/distance*speed_m_s, dy/distance*speed_m_s
        if policy == "hybrid":
            rx = ry = 0.0
            for obstacle in scenario.obstacles:
                ox, oy = obstacle.position_at(elapsed)
                ax, ay = x-ox, y-oy
                gap = math.hypot(ax, ay) - obstacle.radius_m
                minimum = min(minimum, gap)
                if gap < safety_radius_m and math.hypot(ax, ay) > 1e-6:
                    strength = min(1.0, (safety_radius_m-gap)/safety_radius_m) * .8
                    rx += ax/math.hypot(ax, ay)*strength
                    ry += ay/math.hypot(ax, ay)*strength
            mag = math.hypot(rx, ry)
            if mag > .8:
                rx, ry = rx*.8/mag, ry*.8/mag
            vx += rx; vy += ry
            if mag > 0: fallbacks += 1
        norm = math.hypot(vx, vy)
        vx, vy = vx/norm*speed_m_s, vy/norm*speed_m_s
        nx, ny = x+vx*dt_s, y+vy*dt_s
        length += math.hypot(nx-x, ny-y)
        x, y = nx, ny
        elapsed += dt_s
        for obstacle in scenario.obstacles:
            ox, oy = obstacle.position_at(elapsed)
            gap = math.hypot(x-ox, y-oy)-obstacle.radius_m
            minimum = min(minimum, gap)
            if gap <= 0:
                collisions += 1
    return NavigationScore(scenario.seed, policy, segment == len(points)-1 and
        math.dist((x,y), points[-1]) < 1.0, collisions,
        minimum if math.isfinite(minimum) else 0.0, length, elapsed, fallbacks)
