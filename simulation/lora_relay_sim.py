#!/usr/bin/env python3
"""CENG 407 LoRa relay simulator. Run with --help for GUI and headless options.

The control chain follows the project wiki's local RSSI/SNR baseline. Best-path
mode is a graph-routing experiment. Radio parameters are illustrative and
uncalibrated. Packets use independent per-hop trials within a simulation tick.
Each client's phone reaches its LoRa radio through a separate short-range BLE hop.
There is no Meshtastic firmware, airtime, interference collision, or ACK model.
"""

import argparse
import csv
from dataclasses import dataclass, field
from itertools import combinations, permutations
import math
import random

WIDTH, HEIGHT = 1200, 800  # metres
NAMES = ("A", "R1", "R2", "R3", "B")
PAIRS = tuple(combinations(range(len(NAMES)), 2))
CHAIN = tuple(range(len(NAMES)))
START = ((120, 420), (335, 390), (600, 195), (865, 390), (1080, 420))
BLOCK = (455, 305, 745, 650)
DEFAULT_BLE_DISTANCE = 4.0
MAX_BLE_DISTANCE = 40.0
MAX_EXTRA_OBSTACLES = 40
GOALS = (
    ((120, 740), (265, 715), (275, 180), (120, 420)),
    ((1090, 745), (925, 720), (975, 120), (1080, 420)),
)
DT = 1.0
FLOOR = -15.0
HEALTHY = 5.0
BEACON_TIMEOUT = 4
MOVE_STEP = 10.0
SEARCH_LIMIT = 110.0
MIN_ROUTE_P = 0.02
DEFAULT_NOISE = 9.0
ROUTES = tuple((0, *order, 4) for count in range(4)
               for order in permutations((1, 2, 3), count))
CSV_HEADER = ("time_s", "event", "detail", "route", "estimated_delivery",
              "mesh_pdr", "direct_pdr", "lambda2", "client_distance_m") + tuple(
    f"{name}_{axis}_m" for name in NAMES for axis in ("x", "y")
) + tuple(f"{NAMES[a]}_{NAMES[b]}_{metric}" for a, b in PAIRS
          for metric in ("rssi_dbm", "snr_db", "margin_db", "state")) + (
    "obstacles", "ble_a_distance_m", "ble_b_distance_m", "ble_a_p",
    "ble_b_p", "phone_to_phone_pdr", "estimated_phone_to_phone_delivery",
)


@dataclass(frozen=True)
class Obstacle:
    bounds: tuple[int, int, int, int]
    kind: str
    loss: float
    fill: str


OBSTACLE_TYPES = (
    ("Building", 30, "#394852"),
    ("Trees", 12, "#2d594b"),
    ("Wall", 18, "#65534c"),
)
DEFAULT_OBSTACLES = (
    Obstacle(BLOCK, "Building", 36, "#34404d"),
    Obstacle((175, 490, 255, 605), *OBSTACLE_TYPES[0]),
    Obstacle((935, 235, 1035, 310), *OBSTACLE_TYPES[1]),
    Obstacle((575, 700, 695, 738), *OBSTACLE_TYPES[2]),
)


def route_text(route):
    return " → ".join(NAMES[i] for i in route) if route else "No route"


def move_toward(origin, target, step):
    distance = math.dist(origin, target)
    if distance <= step:
        return target
    return tuple(a + (b - a) * step / distance for a, b in zip(origin, target))


def crosses_block(start, end, bounds=BLOCK):
    """Check the segment against an axis-aligned rectangle using slab clipping."""
    low, high = 0.0, 1.0
    for a, b, left, right in zip(start, end, bounds[:2], bounds[2:]):
        delta = b - a
        if delta == 0:
            if not left <= a <= right:
                return False
            continue
        entry, exit_ = sorted(((left - a) / delta, (right - a) / delta))
        low, high = max(low, entry), min(high, exit_)
        if low > high:
            return False
    return True


def probability(margin):
    return 1 / (1 + math.exp(-max(-60, min(60, (margin - 2) / 2.6))))


def connectivity(weights):
    """Second-smallest eigenvalue of the weighted Laplacian via Jacobi rotations."""
    size = len(NAMES)
    matrix = [[0.0] * size for _ in range(size)]
    for (a, b), weight in weights.items():
        matrix[a][a] += weight
        matrix[b][b] += weight
        matrix[a][b] = matrix[b][a] = -weight
    for _ in range(100):
        a, b = max(PAIRS, key=lambda pair: abs(matrix[pair[0]][pair[1]]))
        off = matrix[a][b]
        if abs(off) < 1e-10:
            break
        angle = math.atan2(2 * off, matrix[b][b] - matrix[a][a]) / 2
        c, s = math.cos(angle), math.sin(angle)
        aa, bb = matrix[a][a], matrix[b][b]
        matrix[a][a] = c*c*aa - 2*c*s*off + s*s*bb
        matrix[b][b] = s*s*aa + 2*c*s*off + c*c*bb
        matrix[a][b] = matrix[b][a] = 0.0
        for i in range(size):
            if i != a and i != b:
                ia, ib = matrix[i][a], matrix[i][b]
                matrix[i][a] = matrix[a][i] = c*ia - s*ib
                matrix[i][b] = matrix[b][i] = s*ia + c*ib
    return max(0.0, sorted(matrix[i][i] for i in range(size))[1])


@dataclass
class Link:
    rssi: float = 0.0
    snr: float = 0.0
    last: int | None = None
    actual_p: float = 0.0
    fade: float = 0.0

    @property
    def margin(self):
        return self.snr - FLOOR

    def heard(self, tick):
        return self.last is not None and tick - self.last < BEACON_TIMEOUT

    def observe(self, rssi, snr, tick):
        alpha = 0.35 if self.heard(tick) else 1.0
        self.rssi += alpha * (rssi - self.rssi)
        self.snr += alpha * (snr - self.snr)
        self.last = tick

    def state(self, tick):
        if not self.heard(tick):
            return "Lost"
        return "Healthy" if self.margin >= HEALTHY else "Weak"


@dataclass
class Relay:
    stopped: bool = False
    last_healthy: tuple | None = None
    search_start: tuple | None = None
    search_distance: float = 0
    exhausted: bool = False
    best: tuple | None = None
    best_margin: float = -math.inf
    previous_margin: float | None = None
    worsening: int = 0
    returning: tuple | None = None
    distance: float = 0.0
    last_known: dict = field(default_factory=dict)


class Simulation:
    def __init__(self, seed=19, mode="mesh", noise=DEFAULT_NOISE,
                 ble_distances=(DEFAULT_BLE_DISTANCE, DEFAULT_BLE_DISTANCE)):
        self.seed, self.mode, self.noise = seed, mode, noise
        self.channel = random.Random(seed)
        self.traffic = random.Random(seed + 1)
        self.terrain = random.Random(seed + 2)
        self.ble_channel = random.Random(seed + 3)
        self.ble_traffic = random.Random(seed + 4)
        self.ble_distances = list(ble_distances)
        self.ble_fades = [0.0, 0.0]
        self.shadow = tuple(
            (self.channel.uniform(0, WIDTH), self.channel.uniform(0, HEIGHT),
             self.channel.gauss(0, 1), self.channel.uniform(95, 230))
            for _ in range(12)
        )
        self.positions = list(START)
        self.obstacles = list(DEFAULT_OBSTACLES)
        self.relays = {i: Relay() for i in (1, 2, 3)}
        self.links = {pair: Link() for pair in PAIRS}
        self.waypoint = [0, 0]
        self.clients_move = True
        self.client_speed = 1.35
        self.auto_traffic = True
        self.tick = 0
        self.route = ()
        self.weights = {}
        self.lambda2 = 0.0
        self.sent = self.received = self.direct_received = 0
        self.phone_received = 0
        self.route_changes = 0
        self.outage_since = self.last_recovery = self.longest_recovery = None
        self.events = []
        self.rows = []
        self.measure()
        self.update_route(initial=True)
        self.log("start", f"seed={seed}, mode={mode}, noise={noise:g}")

    def link(self, a, b):
        return self.links[min(a, b), max(a, b)]

    def shadow_at(self, x, y):
        return sum(gain * math.exp(-((x - cx)**2 + (y - cy)**2) / (2 * radius**2))
                   for cx, cy, gain, radius in self.shadow)

    def radio(self, a, b):
        distance = max(1.0, math.dist(a, b))
        shadow = sum(self.shadow_at(*(p + f * (q - p) for p, q in zip(a, b)))
                     for f in (0.2, 0.5, 0.8)) / 3
        rssi = 14 - 41.2 - 32.5 * math.log10(distance)
        obstruction = sum(obstacle.loss for obstacle in self.obstacles
                          if crosses_block(a, b, obstacle.bounds))
        rssi += self.noise * shadow - obstruction
        noise_floor = -113 + 0.65 * self.noise
        return rssi, rssi - noise_floor

    def measure(self, pairs=PAIRS):
        for a, b in pairs:
            link = self.links[a, b]
            rssi, snr = self.radio(self.positions[a], self.positions[b])
            link.fade = 0.67 * link.fade + self.channel.gauss(0, 0.45)
            fade = self.noise * link.fade
            link.actual_p = probability(snr + fade - FLOOR)
            if self.channel.random() < link.actual_p:
                link.observe(rssi + fade, snr + fade, self.tick)
                for i, neighbour in ((a, b), (b, a)):
                    if i in self.relays and abs(i - neighbour) == 1:
                        self.relays[i].last_known[neighbour] = self.positions[neighbour]

    def add_obstacle(self):
        if len(self.obstacles) >= len(DEFAULT_OBSTACLES) + MAX_EXTRA_OBSTACLES:
            return None
        for _ in range(150):
            kind, loss, fill = self.terrain.choice(OBSTACLE_TYPES)
            w = self.terrain.randint(55, 130)
            h = self.terrain.randint(20, 42) if kind == "Wall" else self.terrain.randint(55, 130)
            x = self.terrain.randint(35, WIDTH - w - 35)
            y = self.terrain.randint(35, HEIGHT - h - 35)
            bounds = (x, y, x + w, y + h)
            if any(x - 22 <= px <= x + w + 22 and y - 22 <= py <= y + h + 22
                   for px, py in self.positions):
                continue
            if any(x < right + 20 and x + w > left - 20
                   and y < bottom + 20 and y + h > top - 20
                   for left, top, right, bottom in (o.bounds for o in self.obstacles)):
                continue
            obstacle = Obstacle(bounds, kind, loss, fill)
            self.obstacles.append(obstacle)
            affected = [pair for pair in PAIRS
                        if crosses_block(*(self.positions[i] for i in pair), bounds)]
            for pair in affected:
                self.links[pair].last = None
            self.measure(affected)
            self.update_route()
            self.log("obstacle", f"{kind} at ({x}, {y}), {w} × {h} m")
            return obstacle
        return None

    def ble_quality(self, slot):
        # Approximate local 2.4 GHz path loss and time-varying body/interference loss.
        distance = max(1.0, self.ble_distances[slot])
        margin = 22 - 22 * math.log10(distance) + self.ble_fades[slot]
        return probability(margin)

    def phone_quality(self):
        return self.route_quality(self.route) * self.ble_quality(0) * self.ble_quality(1)

    def route_quality(self, route):
        if not route:
            return 0.0
        return math.prod(self.weights.get(tuple(sorted((a, b))), 0.0)
                         for a, b in zip(route, route[1:]))

    def update_route(self, initial=False):
        self.weights = {pair: probability(link.margin)
                        for pair, link in self.links.items()
                        if link.heard(self.tick) and link.margin >= 0}
        options = (CHAIN,) if self.mode == "chain" else ROUTES
        best = max(options, key=lambda route: (self.route_quality(route), -len(route)))
        previous = self.route
        self.route = best if self.route_quality(best) >= MIN_ROUTE_P else ()
        self.lambda2 = connectivity(self.weights)
        if not self.route and self.outage_since is None:
            self.outage_since = self.tick
        elif self.route and self.outage_since is not None:
            self.last_recovery = self.tick - self.outage_since
            self.longest_recovery = max(self.longest_recovery or 0, self.last_recovery)
            self.outage_since = None
            self.log("recovery", f"{self.last_recovery} s without a route")
        if self.route != previous and not initial:
            self.route_changes += 1
            self.log("route", route_text(self.route))

    def valid_move(self, index, target):
        x, y = target
        return (15 <= x <= WIDTH - 15 and 15 <= y <= HEIGHT - 15
                and not any(crosses_block(self.positions[index], target, obstacle.bounds)
                            for obstacle in self.obstacles)
                and all(math.dist(target, pos) >= 18
                        for i, pos in enumerate(self.positions) if i != index))

    def drag(self, index, target):
        if not self.valid_move(index, target):
            return False
        self.positions[index] = target
        if index in self.relays:
            relay = self.relays[index]
            self.relays[index] = Relay(stopped=relay.stopped, distance=relay.distance,
                                       last_known=relay.last_known)
        return True

    def finish_drag(self, index):
        for pair, link in self.links.items():
            if index in pair:
                link.last = None
        self.measure()
        self.update_route()
        self.log("drag", f"{NAMES[index]} moved")

    def reposition(self, index):
        relay = self.relays[index]
        if relay.stopped:
            return
        if relay.returning is not None:
            target = move_toward(self.positions[index], relay.returning, MOVE_STEP)
            if not self.relay_move(index, target) or target == relay.returning:
                relay.returning = None
            return

        neighbours = (index - 1, index + 1)
        links = [self.link(index, neighbour) for neighbour in neighbours]
        active = [link.heard(self.tick) for link in links]
        margins = [link.margin if heard else -math.inf for link, heard in zip(links, active)]
        current = self.positions[index]
        weakest = min(margins)
        if weakest >= HEALTHY:
            relay.last_healthy = current
            relay.best, relay.best_margin = current, weakest
            relay.worsening = 0

        if all(active):
            relay.search_start, relay.search_distance, relay.exhausted = None, 0, False
            if weakest >= HEALTHY:
                relay.previous_margin = None
                return
            if weakest > relay.best_margin:
                relay.best, relay.best_margin = current, weakest
            if relay.previous_margin is not None:
                relay.worsening = relay.worsening + 1 if weakest < relay.previous_margin - 0.5 else 0
            if relay.worsening >= 2:
                relay.returning = relay.best
                relay.worsening, relay.previous_margin = 0, None
                relay.best_margin = -math.inf
                return
            relay.previous_margin = weakest
        else:
            relay.previous_margin = None
            if relay.exhausted:
                return
            if relay.search_start is None:
                relay.search_start = current
            if relay.search_distance >= SEARCH_LIMIT:
                relay.exhausted = True
                relay.returning = relay.last_healthy or relay.search_start
                self.log("search exhausted", NAMES[index])
                return

        weak = margins.index(weakest)
        other = 1 - weak
        neighbour = neighbours[weak]
        goal = self.positions[neighbour] if active[weak] else relay.last_known.get(neighbour)
        if goal is None:
            return
        heading = math.atan2(goal[1] - current[1], goal[0] - current[0])
        step = MOVE_STEP if all(active) else min(MOVE_STEP, SEARCH_LIMIT - relay.search_distance)
        for offset in (0, math.pi / 4, -math.pi / 4, math.pi / 2, -math.pi / 2):
            target = (current[0] + step * math.cos(heading + offset),
                      current[1] + step * math.sin(heading + offset))
            if not self.valid_move(index, target):
                continue
            if active[other]:
                peer = self.positions[neighbours[other]]
                change = self.radio(target, peer)[1] - self.radio(current, peer)[1]
                if margins[other] + change < min(margins[other], HEALTHY) - 0.1:
                    continue
            if self.relay_move(index, target):
                if not all(active):
                    relay.search_distance += step
                break

    def relay_move(self, index, target):
        if not self.valid_move(index, target):
            return False
        self.relays[index].distance += math.dist(self.positions[index], target)
        self.positions[index] = target
        return True

    def step(self):
        self.tick += 1
        for slot, fade in enumerate(self.ble_fades):
            self.ble_fades[slot] = 0.65 * fade + self.ble_channel.gauss(0, 2)
        if self.clients_move:
            for slot, index in enumerate((0, 4)):
                goal = GOALS[slot][self.waypoint[slot]]
                target = move_toward(self.positions[index], goal, self.client_speed * DT)
                if self.valid_move(index, target):
                    self.positions[index] = target
                    if target != goal:
                        continue
                self.waypoint[slot] = (self.waypoint[slot] + 1) % len(GOALS[slot])
        self.reposition(1 + (self.tick - 1) % 3)
        self.measure()
        self.update_route()
        if self.auto_traffic:
            self.send()
        self.record("sample")

    def send(self, reverse=False, message=""):
        self.sent += 1
        draws = {pair: self.traffic.random() for pair in PAIRS}
        passed = {pair for pair, link in self.links.items() if draws[pair] < link.actual_p}
        route = self.route[::-1] if reverse else self.route
        failed = next((f"{NAMES[a]}→{NAMES[b]}" for a, b in zip(route, route[1:])
                       if tuple(sorted((a, b))) not in passed), "")
        lora_passed = bool(route) and not failed
        self.received += lora_passed
        self.direct_received += (0, 4) in passed
        ble_passed = [self.ble_traffic.random() < self.ble_quality(slot) for slot in (0, 1)]
        source, destination = (1, 0) if reverse else (0, 1)
        source_name, destination_name = ("B", "A") if reverse else ("A", "B")
        if not ble_passed[source]:
            detail = f"lost at BLE {source_name} (phone → radio)"
        elif not lora_passed:
            detail = f"lost at LoRa {failed}" if failed else "no LoRa route"
        elif not ble_passed[destination]:
            detail = f"lost at BLE {destination_name} (radio → phone)"
        else:
            self.phone_received += 1
            detail = "delivered to phone"
        where = route_text(route) if route else ("B → A" if reverse else "A → B")
        self.log("packet", f"#{self.sent} {where} | {detail}" + (f" | {message}" if message else ""))

    def log(self, event, detail):
        self.events.append(f"{self.tick:04d}s  {detail}")
        self.record(event, detail)

    def record(self, event, detail=""):
        row = [self.tick, event, detail, route_text(self.route),
               round(self.route_quality(self.route), 5),
               round(self.received / self.sent, 5) if self.sent else "",
               round(self.direct_received / self.sent, 5) if self.sent else "",
               round(self.lambda2, 5), round(math.dist(self.positions[0], self.positions[-1]), 2)]
        row.extend(round(value, 2) for pos in self.positions for value in pos)
        for link in self.links.values():
            row.extend((round(link.rssi, 2), round(link.snr, 2), round(link.margin, 2))
                       if link.last is not None else ("", "", ""))
            row.append(link.state(self.tick))
        row.extend((len(self.obstacles), *self.ble_distances,
                    round(self.ble_quality(0), 5), round(self.ble_quality(1), 5),
                    round(self.phone_received / self.sent, 5) if self.sent else "",
                    round(self.phone_quality(), 5)))
        self.rows.append(row)

    def export(self, path):
        with open(path, "w", encoding="utf-8", newline="") as output:
            writer = csv.writer(output)
            writer.writerow(CSV_HEADER)
            writer.writerows(self.rows)


def pdr(received, sent):
    return f"{received / sent:.1%}" if sent else "—"


def gui(args):
    import tkinter as tk
    from tkinter import filedialog, messagebox, ttk

    class App:
        def __init__(self, root):
            self.root = root
            self.sim = Simulation(args.seed, args.mode, args.noise, (args.ble_a, args.ble_b))
            self.paused = False
            self.grab = None
            self.dragged = False
            self.speed = tk.StringVar(value="12×")
            self.mode = tk.StringVar(value=args.mode)
            self.seed = tk.StringVar(value=str(args.seed))
            self.noise = tk.DoubleVar(value=args.noise)
            self.ble_distances = [tk.DoubleVar(value=args.ble_a), tk.DoubleVar(value=args.ble_b)]
            self.ble_status = [tk.StringVar(), tk.StringVar()]
            self.client_motion = tk.BooleanVar(value=True)
            self.auto_traffic = tk.BooleanVar(value=True)
            self.message = tk.StringVar()
            self.relay = tk.StringVar(value="R1")
            self.status = tk.StringVar()
            root.title("LoRa Relay Simulator")
            root.geometry("1160x790")
            root.minsize(900, 720)
            panel = ttk.Frame(root, padding=12)
            panel.pack(side="right", fill="y")
            self.map = tk.Canvas(root, bg="#111d28", highlightthickness=0)
            self.map.pack(side="left", fill="both", expand=True)
            self.map.bind("<Configure>", lambda _: self.draw_map())
            self.map.bind("<Button-1>", self.grab_node)
            self.map.bind("<B1-Motion>", self.drag_node)
            self.map.bind("<ButtonRelease-1>", self.release_node)

            ttk.Label(panel, text="LoRa relay network", font=("TkDefaultFont", 16, "bold")).pack(anchor="w")
            ttk.Label(panel, textvariable=self.status, justify="left").pack(anchor="w", pady=(8, 12))
            toolbar = ttk.Frame(panel)
            toolbar.pack(fill="x")
            self.pause_button = ttk.Button(toolbar, text="Pause", command=self.toggle_pause)
            self.pause_button.pack(side="left")
            ttk.Button(toolbar, text="Step", width=6, command=self.single_step).pack(side="left", padx=4)
            ttk.Combobox(toolbar, textvariable=self.speed, values=("1×", "4×", "12×", "30×"),
                         width=4, state="readonly").pack(side="left")

            config = ttk.Frame(panel)
            config.pack(fill="x", pady=(8, 4))
            mode = ttk.Combobox(config, textvariable=self.mode, values=("mesh", "chain"),
                                width=7, state="readonly")
            mode.pack(side="left")
            mode.bind("<<ComboboxSelected>>", self.change_mode)
            ttk.Label(config, text="Seed").pack(side="left", padx=(9, 3))
            ttk.Entry(config, textvariable=self.seed, width=8).pack(side="left")
            ttk.Button(config, text="Reset", width=6, command=self.reset).pack(side="left", padx=4)
            noise_row = ttk.Frame(panel)
            noise_row.pack(fill="x", pady=4)
            self.noise_label = ttk.Label(noise_row, width=13)
            self.noise_label.pack(side="left")
            ttk.Scale(noise_row, from_=0, to=24, variable=self.noise,
                      command=self.set_noise).pack(side="left", fill="x", expand=True)
            self.set_noise(args.noise)

            switches = ttk.Frame(panel)
            switches.pack(fill="x")
            ttk.Checkbutton(switches, text="Walk clients", variable=self.client_motion,
                            command=self.switches).pack(side="left")
            ttk.Checkbutton(switches, text="Auto packets", variable=self.auto_traffic,
                            command=self.switches).pack(side="left", padx=5)
            controls = ttk.Frame(panel)
            controls.pack(fill="x", pady=5)
            ttk.Combobox(controls, textvariable=self.relay, values=NAMES[1:4], width=4,
                         state="readonly").pack(side="left")
            ttk.Button(controls, text="Stop / resume relay", command=self.toggle_relay).pack(side="left", padx=4)
            ttk.Button(controls, text="Export CSV", command=self.export).pack(side="right")

            terrain = ttk.Frame(panel)
            terrain.pack(fill="x", pady=(0, 4))
            ttk.Button(terrain, text="Add random obstacle", command=self.add_obstacle).pack(side="left")
            self.obstacle_status = ttk.Label(terrain)
            self.obstacle_status.pack(side="left", padx=6)

            ttk.Label(panel, text="Phone ↔ LoRa radio (BLE)").pack(anchor="w")
            bluetooth = ttk.Frame(panel)
            bluetooth.pack(fill="x", pady=(0, 4))
            for slot in range(2):
                control = ttk.Frame(bluetooth)
                control.pack(side="left", expand=True, fill="x", padx=(0, 6))
                ttk.Label(control, textvariable=self.ble_status[slot]).pack(anchor="w")
                ttk.Scale(control, from_=0, to=MAX_BLE_DISTANCE, variable=self.ble_distances[slot],
                          command=lambda value, i=slot: self.set_ble(i, value)).pack(fill="x")

            self.table = ttk.Treeview(panel, columns=("link", "rssi", "snr", "margin", "state"),
                                      show="headings", height=len(PAIRS), selectmode="none")
            for col, label, width in zip(self.table["columns"],
                                         ("Link", "RSSI dBm", "SNR dB", "Margin dB", "State"),
                                         (65, 65, 60, 70, 68)):
                self.table.heading(col, text=label)
                self.table.column(col, width=width, stretch=False, anchor="center")
            for a, b in PAIRS:
                self.table.insert("", "end", iid=f"{a}-{b}")
            self.table.pack(fill="x", pady=(4, 8))

            send = ttk.Frame(panel)
            send.pack(fill="x")
            entry = ttk.Entry(send, textvariable=self.message, width=12)
            entry.pack(side="left", fill="x", expand=True)
            entry.bind("<Return>", lambda _: self.send(False))
            ttk.Button(send, text="A → B", width=6, command=lambda: self.send(False)).pack(side="left", padx=3)
            ttk.Button(send, text="B → A", width=6, command=lambda: self.send(True)).pack(side="left")
            self.events = tk.Listbox(panel, height=5, width=42, font=("TkFixedFont", 9))
            self.events.pack(fill="both", expand=True, pady=(8, 0))
            self.refresh()
            root.after(300, self.loop)

        def set_noise(self, value):
            self.sim.noise = float(value)
            self.noise_label.config(text=f"Noise {float(value):.1f} dB")

        def set_ble(self, slot, value):
            self.sim.ble_distances[slot] = round(float(value), 1)
            self.refresh()

        def switches(self):
            self.sim.clients_move = self.client_motion.get()
            self.sim.auto_traffic = self.auto_traffic.get()

        def change_mode(self, _event):
            self.sim.mode = self.mode.get()
            self.sim.update_route()
            self.sim.log("mode", self.sim.mode)
            self.refresh()

        def reset(self):
            try:
                seed = int(self.seed.get())
            except ValueError:
                messagebox.showerror("Invalid seed", "Enter a whole number.")
                return
            self.sim = Simulation(seed, self.mode.get(), self.noise.get(), self.sim.ble_distances)
            self.switches()
            self.refresh()

        def toggle_pause(self):
            self.paused = not self.paused
            self.pause_button.config(text="Resume" if self.paused else "Pause")

        def single_step(self):
            if not self.paused:
                self.toggle_pause()
            self.sim.step()
            self.refresh()

        def toggle_relay(self):
            index = NAMES.index(self.relay.get())
            relay = self.sim.relays[index]
            relay.stopped = not relay.stopped
            self.sim.log("override", f"{NAMES[index]} {'stopped' if relay.stopped else 'resumed'}")
            self.refresh()

        def add_obstacle(self):
            if self.sim.add_obstacle() is None:
                self.sim.log("obstacle", "No space for another obstacle")
            self.refresh()

        def send(self, reverse):
            self.sim.send(reverse, self.message.get().strip())
            self.message.set("")
            self.refresh()

        def export(self):
            path = filedialog.asksaveasfilename(defaultextension=".csv",
                                                filetypes=[("CSV file", "*.csv")])
            if path:
                try:
                    self.sim.export(path)
                except OSError as error:
                    messagebox.showerror("Export failed", str(error))

        def loop(self):
            if not self.paused and self.grab is None:
                self.sim.step()
                self.refresh()
            self.root.after(round(1000 / int(self.speed.get()[:-1])), self.loop)

        def transform(self):
            w, h = self.map.winfo_width(), self.map.winfo_height()
            scale = max(0.001, min((w - 38) / WIDTH, (h - 72) / HEIGHT))
            return scale, (w - WIDTH * scale) / 2, (h - HEIGHT * scale) / 2

        def grab_node(self, event):
            scale, x, y = self.transform()
            point = ((event.x - x) / scale, (event.y - y) / scale)
            index = min(range(len(NAMES)), key=lambda i: math.dist(point, self.sim.positions[i]))
            if math.dist(point, self.sim.positions[index]) * scale <= 20:
                self.grab = index
                self.dragged = False

        def drag_node(self, event):
            if self.grab is not None:
                scale, x, y = self.transform()
                if self.sim.drag(self.grab, ((event.x - x) / scale, (event.y - y) / scale)):
                    self.dragged = True
                    self.draw_map()

        def release_node(self, _event):
            if self.grab is not None:
                index, self.grab = self.grab, None
                if self.dragged:
                    self.sim.finish_drag(index)
                    self.refresh()

        def refresh(self):
            sim = self.sim
            recovery = "—" if sim.last_recovery is None else f"{sim.last_recovery} s"
            self.status.set(
                f"{route_text(sim.route)}\n"
                f"{sim.tick} s   ·   {math.dist(sim.positions[0], sim.positions[-1]):.0f} m apart"
                f"   ·   λ₂ {sim.lambda2:.3f}\n"
                f"LoRa PDR {pdr(sim.received, sim.sent)}"
                f"   ·   Direct LoRa {pdr(sim.direct_received, sim.sent)}\n"
                f"Phone PDR {pdr(sim.phone_received, sim.sent)}"
                f"   ·   Expected {sim.phone_quality():.0%}\n"
                f"LoRa expected {sim.route_quality(sim.route):.0%}"
                f"   ·   Last recovery {recovery}"
            )
            self.obstacle_status.config(text=f"{len(sim.obstacles)} on map")
            for slot, name in enumerate(("A", "B")):
                self.ble_status[slot].set(
                    f"{name}   {sim.ble_distances[slot]:g} m   ·   {sim.ble_quality(slot):.0%} delivery"
                )
            for (a, b), link in sim.links.items():
                readings = (f"{link.rssi:.1f}", f"{link.snr:.1f}", f"{link.margin:.1f}") if link.heard(sim.tick) else ("—", "—", "—")
                self.table.item(f"{a}-{b}", values=(f"{NAMES[a]}–{NAMES[b]}", *readings, link.state(sim.tick)))
            self.events.delete(0, "end")
            for line in sim.events[-8:]:
                self.events.insert("end", line)
            self.events.see("end")
            self.draw_map()

        def draw_map(self):
            canvas, sim = self.map, self.sim
            canvas.delete("all")
            scale, x, y = self.transform()

            def px(point):
                return x + point[0] * scale, y + point[1] * scale

            for gx in range(0, WIDTH + 1, 100):
                canvas.create_line(*px((gx, 0)), *px((gx, HEIGHT)), fill="#253644")
            for gy in range(0, HEIGHT + 1, 100):
                canvas.create_line(*px((0, gy)), *px((WIDTH, gy)), fill="#253644")
            for obstacle in sim.obstacles:
                left, top, right, bottom = obstacle.bounds
                canvas.create_rectangle(*px((left, top)), *px((right, bottom)),
                                        fill=obstacle.fill, outline="#687480")
                canvas.create_text(*px(((left + right) / 2, (top + bottom) / 2)),
                                   text=obstacle.kind, fill="#edf1f4")
            canvas.create_line(*px(sim.positions[0]), *px(sim.positions[-1]),
                               fill="#b47e80", dash=(5, 6), width=2)
            for (a, b), link in sim.links.items():
                if link.heard(sim.tick) and (a, b) != (0, 4):
                    canvas.create_line(*px(sim.positions[a]), *px(sim.positions[b]),
                                       fill="#567383" if link.margin >= HEALTHY else "#ac8b62",
                                       dash=(3, 5))
            for a, b in zip(sim.route, sim.route[1:]):
                canvas.create_line(*px(sim.positions[a]), *px(sim.positions[b]), fill="#56ebc2", width=4)
            for i, point in enumerate(sim.positions):
                sx, sy = px(point)
                relay = sim.relays.get(i)
                fill = "#eebc75" if relay is None else ("#b0bac3" if relay.stopped else "#83baf9")
                canvas.create_oval(sx - 13, sy - 13, sx + 13, sy + 13, fill=fill, outline="#0c161d", width=2)
                canvas.create_text(sx, sy, text=NAMES[i], fill="#10202b", font=("TkDefaultFont", 9, "bold"))
            canvas.create_text(x, max(12, y - 15), anchor="w", fill="#ccdce5",
                               text="Drag any node · Green: selected route · Dashed red: direct link")
            canvas.create_text(x, y + HEIGHT * scale + 15, anchor="w", fill="#9fb4c1",
                               text="Grid: 100 m · Yellow: clients · Blue: relays · Gray relay: stopped")

    try:
        root = tk.Tk()
    except tk.TclError as error:
        raise SystemExit(f"Could not start the desktop window: {error}. Use --headless for a batch run.")
    App(root)
    root.mainloop()


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--seed", type=int, default=19, help="random seed (default: 19)")
    parser.add_argument("--mode", choices=("mesh", "chain"), default="mesh", help="best path or fixed A–R1–R2–R3–B chain")
    parser.add_argument("--noise", type=float, default=DEFAULT_NOISE,
                        help=f"noise strength in dB, 0–24 (default: {DEFAULT_NOISE:g})")
    for endpoint in ("a", "b"):
        parser.add_argument(f"--ble-{endpoint}", type=float, default=DEFAULT_BLE_DISTANCE,
                            metavar="METRES", help=f"phone {endpoint.upper()} to LoRa radio distance "
                            f"(default: {DEFAULT_BLE_DISTANCE:g} m)")
    parser.add_argument("--obstacles", type=int, default=0, metavar="COUNT",
                        help="extra randomly placed obstacles for a headless run")
    parser.add_argument("--headless", type=int, metavar="SECONDS", help="run without Tk for this many simulated seconds")
    parser.add_argument("--csv", help="save a headless run's telemetry to this path")
    args = parser.parse_args()
    if not 0 <= args.noise <= 24:
        parser.error("--noise must be between 0 and 24")
    if not all(0 <= distance <= MAX_BLE_DISTANCE for distance in (args.ble_a, args.ble_b)):
        parser.error(f"BLE distances must be between 0 and {MAX_BLE_DISTANCE:g} m")
    if not 0 <= args.obstacles <= MAX_EXTRA_OBSTACLES:
        parser.error(f"--obstacles must be between 0 and {MAX_EXTRA_OBSTACLES}")
    if args.headless is None:
        if args.csv or args.obstacles:
            parser.error("--csv and --obstacles require --headless. The GUI has buttons for both.")
        try:
            gui(args)
        except ModuleNotFoundError as error:
            if error.name not in {"tkinter", "_tkinter"}:
                raise
            parser.exit(1, "Tkinter is required for the GUI. On Arch Linux install tk, or use --headless.\n")
        return
    if args.headless < 1:
        parser.error("--headless must be at least 1 second")

    sim = Simulation(args.seed, args.mode, args.noise, (args.ble_a, args.ble_b))
    for _ in range(args.obstacles):
        if sim.add_obstacle() is None:
            print(f"Placement stopped after {len(sim.obstacles) - len(DEFAULT_OBSTACLES)} extra obstacles.")
            break
    initial = route_text(sim.route)
    for _ in range(args.headless):
        sim.step()
    print(f"{args.headless} s | seed {args.seed} | mode {args.mode} | noise {args.noise:g} dB")
    print(f"Initial: {initial}\nFinal:   {route_text(sim.route)}")
    print(f"Selected LoRa PDR {pdr(sim.received, sim.sent)} ({sim.received}/{sim.sent}) | "
          f"Direct LoRa PDR {pdr(sim.direct_received, sim.sent)} ({sim.direct_received}/{sim.sent})")
    print(f"Phone-to-phone PDR {pdr(sim.phone_received, sim.sent)} ({sim.phone_received}/{sim.sent}) | "
          f"BLE distances A {args.ble_a:g} m, B {args.ble_b:g} m | {len(sim.obstacles)} obstacles")
    print(f"λ₂ {sim.lambda2:.3f} | route changes {sim.route_changes} | "
          f"longest completed outage {str(sim.longest_recovery) + ' s' if sim.longest_recovery is not None else '—'}")
    print("Relay travel  " + "  ".join(f"{NAMES[i]} {relay.distance:.0f} m" for i, relay in sim.relays.items()))
    if args.csv:
        try:
            sim.export(args.csv)
        except OSError as error:
            parser.exit(1, f"Could not export CSV: {error}\n")


if __name__ == "__main__":
    main()
