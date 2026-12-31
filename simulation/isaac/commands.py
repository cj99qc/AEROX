"""Local simulation commands. Only the simulation thread mutates flight targets."""
import json
import math
import os
from pathlib import Path
from queue import Empty, Queue
import re
from threading import Thread
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlsplit
from urllib.request import urlopen, Request

MOVES = {"east": (1,0,0), "west": (-1,0,0), "north": (0,1,0), "south": (0,-1,0),
         "forward": (1,0,0), "back": (-1,0,0), "left": (0,1,0), "right": (0,-1,0),
         "up": (0,0,1), "down": (0,0,-1)}
ALIASES = {"takeoff":"take off", "launch":"take off", "stop":"hover", "pause":"hover",
           "hold":"hover", "continue":"resume", "land":"return home", "go home":"return home",
           "start mission":"start route", "fly the route":"start route", "return to base":"return home"}


def parse(text):
    text = " ".join(text.lower().strip(" .!?").split())
    text = ALIASES.get(text, text)
    coordinates = re.fullmatch(r"go to (-?\d+(?:\.\d+)?), *(-?\d+(?:\.\d+)?)", text)
    if coordinates:
        x,y = map(float, coordinates.groups())
        if not (-14 <= x <= 14 and -9 <= y <= 12):
            raise ValueError("Select a point inside the marked map bounds")
        return f"go to {x},{y}"
    if text in ("take off", "start route", "hover", "resume", "return home"):
        return text
    match = re.fullmatch(r"(?:go|fly|move) to (?:waypoint |marker )?([1-9])", text)
    if match:
        return "go to " + match[1]
    text = re.sub(r"^(?:move |fly |go )", "", text).replace("climb ", "up ").replace("descend ", "down ")
    for i, word in enumerate("one two three four five six seven eight nine ten".split(), 1):
        text = re.sub(r"\b" + word + r"\b", str(i), text)
    text = re.sub(r"^(\d+(?:\.\d+)?)\s*(?:m|meters?|metres?) ([a-z]+)$", r"\2 \1", text)
    match = re.fullmatch(r"([a-z]+) (\d+(?:\.\d+)?)\s*(?:m|meters?|metres?)?", text)
    if match and match[1] in MOVES and 0 < float(match[2]) <= 10:
        return match[1] + " " + match[2]
    raise ValueError("Use a listed command or a movement of up to 10 metres.")


def interpret(text, model):
    prompt = ("Translate this drone request to ONE command. Options: take off, start route, "
              "hover, resume, return home, go to N (numbered marker), or D N where D is "
              "east west north south forward back left right up down and N is metres. "
              "For unclear, negated, unsupported or multiple commands say unknown. "
              "Only output the command. Request: " + text)
    body = json.dumps(dict(model=model, prompt=prompt, stream=False, think=False,
                           options=dict(temperature=0, num_predict=32))).encode()
    request = Request("http://127.0.0.1:11434/api/generate", body, {"Content-Type":"application/json"})
    with urlopen(request, timeout=20) as response:
        return parse(json.load(response)["response"])


class Pilot:
    def __init__(self, route, slam=None):
        from aerox_core.simulation.local_map import LocalMap
        self.route = route
        self.home = (*route[0], 4.6)
        self.voxel = None
        self.slam = slam
        self.map = slam.grid if slam else LocalMap()
        self.map_view = self.map.snapshot()
        self.inbox = Queue(maxsize=1)
        self.pending = []
        self.saved = []
        self.landing = False
        self.mode = "Docked"
        self.message = "Ready for takeoff or start route"
        self.model = os.getenv("AEROX_OLLAMA_MODEL", "")
        self.state = {}
        self.events = []

    def publish(self, t, pos, speed):
        if (self.map_view["stamp"] != self.map.stamp
                or self.map_view["reason"] != self.map.reason
                or self.map_view["replans"] != self.map.replans):
            self.map_view = self.map.snapshot()
        self.state = dict(localization=self.slam.info() if self.slam else None, mapping=self.map_view, voxel=self.voxel, mode=self.mode, message=self.message, position=pos, speed=speed,
                          time=t, route=self.route, model=self.model, target=self.pending[:1])

    def poll(self, t, pos):
        try:
            command = self.inbox.get_nowait()
        except Empty:
            return
        try:
            self.apply(command, pos)
            self.message = "Accepted · " + command
        except ValueError as exc:
            self.message = str(exc)
        self.events.append(dict(time_s=t, command=command, result=self.message))

    def apply(self, command, pos):
        if self.mode == "Docked":
            if command not in ("take off", "start route"):
                raise ValueError("Take off first")
            self.mode = "Climbing"
            if command == "take off":
                return
        elif command == "take off":
            raise ValueError("Already airborne")
        if command == "hover":
            if self.pending:
                self.saved = (self.pending, self.landing)
            self.pending, self.landing = [], False
            self.anchor = pos
            self.mode = "Holding"
            return
        if command == "resume":
            if not self.saved:
                raise ValueError("No paused route")
            goals, land = self.saved
        elif command == "start route":
            goals, land = [(*xy,4.6) for xy in self.route[1:]] + [self.home], True
        elif command == "return home":
            goals, land = [self.home], True
        elif command.startswith("go to ") and "," in command:
            x,y = map(float, command[6:].split(","))
            goals, land = [(x,y,4.6)], False
        elif command.startswith("go to "):
            index = int(command.split()[-1])
            if index >= len(self.route):
                raise ValueError("Unknown marker")
            goals, land = [(*self.route[index],4.6)], False
        else:
            direction, amount = command.split()
            dest = tuple(v + d*float(amount) for v,d in zip(pos,MOVES[direction]))
            if not (-14 <= dest[0] <= 14 and -9 <= dest[1] <= 12 and 4.3 <= dest[2] <= 10.5):
                raise ValueError("Outside demo bounds. Use return home to land.")
            goals, land = [dest], False
        self.map.path = []
        self.map.anchor = None
        if command in ("resume","start route","return home"):
            self.saved = []
        elif self.pending and not self.saved:
            self.saved = (self.pending, self.landing)
        self.pending, self.landing = goals, land
        if self.mode != "Climbing":
            self.mode = "Returning" if command == "return home" else "Navigating"

    def guide(self, t, state):
        if not self.slam:
            return self._target(t, state.position_m, state.velocity_m_s)
        estimate = (*self.slam.xy, state.position_m[2])
        if self.map.stamp is None or t-self.map.stamp > .35:
            self.map.reason = "Depth unavailable · holding"
            self.map.path = []
            self.slam.status = "No fresh depth"
            if self.map.anchor is None:
                self.map.anchor = estimate
            goal = self.map.anchor
        else:
            goal = self._target(t, estimate, state.velocity_m_s)
        if goal is None:
            return None
        # Convert the estimated position error to the existing plant's reference.
        return tuple(actual + (target - estimated) for actual, target, estimated
                     in zip(state.position_m, goal, estimate))

    def _target(self, t, pos, velocity):
        if self.mode == "Climbing":
            self.mode = "Navigating" if self.pending else "Holding"
        if t >= 240 and self.mode != "Auto return":
            self.apply("return home", pos)
            self.mode = "Auto return"
            self.message = "Session time limit · returning home"
        if t < 240:
            self.poll(t, pos)
        if self.pending and math.dist(pos,self.pending[0]) < .16 and math.hypot(*velocity) < .12:
            self.anchor = self.pending.pop(0)
        if self.pending:
            return self.map.target(t, pos, self.pending[0])
        self.map.path = []
        self.map.reason = "Monitoring"
        if self.landing:
            self.mode = "Landing"
            return None
        self.mode = "Holding"
        return getattr(self,"anchor",self.home)

    def serve(self):
        pilot = self
        page = Path(__file__).with_name("pilot.html").read_bytes()

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def reply(self, data):
                self.send_response(200)
                self.send_header("Content-Type","application/json" if isinstance(data,dict) else "text/html; charset=utf-8")
                self.send_header("Cache-Control","no-store")
                self.end_headers()
                self.wfile.write(json.dumps(data).encode() if isinstance(data,dict) else data)

            def do_GET(self):
                url = urlsplit(self.path)
                if url.path != "/state":
                    return self.reply(page)
                state = pilot.state.copy()
                snapshot = state.get("voxel")
                if snapshot:
                    resolution, frames, layers = snapshot
                    try:
                        height = float(parse_qs(url.query).get("height", [state["position"][2]])[0])
                        if not 0 <= height <= 12:
                            raise ValueError
                    except ValueError:
                        return self.send_error(400, "Invalid map height")
                    layer = math.floor(height / resolution)
                    cells = layers.get(layer, {"free": [], "occupied": []})
                    state["voxel"] = dict(cells, z_m=layer*resolution,
                                          resolution_m=resolution, frames=frames)
                self.reply(state)

            def do_POST(self):
                if (self.headers.get("Origin") != pilot.url or self.headers.get("Content-Type") != "application/json"):
                    return self.send_error(403)
                try:
                    size = int(self.headers["Content-Length"])
                    if not 0 < size <= 1024:
                        raise ValueError("Invalid request")
                    text = json.loads(self.rfile.read(size))
                    if not isinstance(text,str):
                        raise ValueError("Expected text")
                    if self.path == "/interpret" and pilot.model:
                        return self.reply(dict(suggestion=interpret(text,pilot.model)))
                    command = parse(text)
                    if pilot.inbox.full() or pilot.mode in ("Landing","Auto return","Climbing"):
                        raise ValueError("Busy. Wait for the current phase to finish.")
                    pilot.inbox.put_nowait(command)
                    self.reply(dict(message="Queued · "+command))
                except ValueError as exc:
                    self.reply(dict(message=str(exc)))
                except Exception:
                    self.reply(dict(message="Command unavailable. Check local model or try a direct command."))

        server = ThreadingHTTPServer(("127.0.0.1",0),Handler)
        self.url = "http://127.0.0.1:"+str(server.server_port)
        Thread(target=server.serve_forever,daemon=True).start()
        print("Open",self.url,flush=True)
        return server
