"""Movement: chain dashes on the floor and the walls.

`Pilot` keeps a queue of controls, one per tick. Once per block it is told where to dash (an order) and adds
the next block, worked out from where the car will be when the queue runs out.
"""
from __future__ import annotations

from dataclasses import dataclass
from math import atan2, cos, hypot, pi, sin, sqrt

from planner import BLOCK, KEEP_BOOST, Ctl, Planner, State
from surface import BACK, FLOOR, SIDE, dot, surface_of

HOP = 2               # jump value for the one jump that is meant to leave the ground
HOP_DODGE = 8         # tick of the opener's dodge: earlier, the wheels still count as grounded
WALL_ANGLE = 0.8      # radians from straight ahead towards the wall
SAFE_AIR = 2          # ticks off the ground before a jump press is sure to be a dodge; as in the planner
SLIDE_AT = 1.0        # radians off target from which a corner is taken with the handbrake
AIR_Z = 45.0          # with no wheel down, level the car above this height; below it the planner lands it
MAX_LEAN = 0.6        # radians the nose may be turned away from the direction of travel while in the air
ASTRAY = 0.5          # nose along travel (cosine) below which the car is going sideways and has to be turned
HOP_SPEED = 900.0     # drive up to this before the opener
HOP_ROOM = 1600.0     # an opener needs this much road
TRACK_STEER = 5.0
POUNCE = 1            # jump at a victim that jumps over the car (0: stay on the wheels, as in V2)
POUNCE_AIR = 0        # also in the hop of a dash, with the second jump (1 tested: no more demos, more misses)
POUNCE_LOW = 70.0     # the victim must be at least this high at the meeting (its centre); lower, the wheels still hit it
POUNCE_SPEED = 1900.0 # only this fast or faster: a demo needs supersonic speed at the touch
POUNCE_LOOK = 0.9     # seconds ahead in which a meeting in the air is looked for
POUNCE_HOLDS = ((1, False), (5, False), (10, False), (16, False), (24, False), (24, True), (10, True))   # ticks the jump is held, and a second jump
POUNCE_NOSE = (40.0, 200.0)   # the victim's centre this far ahead of ours along the nose: a nose-first touch
POUNCE_SIDE = 65.0    # and at most this far to the side
POUNCE_HIGH = 60.0    # and at most this far above or below
GRAVITY = 650.0
GLIDE = 116           # ticks of the chain starter that are scripted
SMOOTH = 1            # use it in a charge
PUSH = 2600.0         # with boost and less road than this to the victim, get up to speed on the wheels instead
CHARGE_ROOM = 2600.0  # and this much before a victim, or the car would still be up in the air


# ---- the order ----
@dataclass
class Dash:
    """Chain-dash through three points, the first with `radius` to spare.

    A point is a place in the arena (x, y, z), or (x, y) if it is already on the unfolded surface the car is on."""
    points: list
    radius: float = 175.0
    ram: float = 0.0      # how much nose-first speed matters on reaching the first point
    boost: bool = False   # burn boost as well
    track: bool = False   # the last stretch: stay on the wheels and follow the victim
    prey: list | None = None   # the victim's path, (seconds, position, heading, speed): to jump at it when it leaves the ground


# ---- helpers ----
def wrap(a: float) -> float:
    return (a + pi) % (2 * pi) - pi


def clip(v: float) -> float:
    return max(-1.0, min(1.0, v))


def cross(a, b):
    return a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]


def unit(a):
    n = max(sqrt(dot(a, a)), 1e-6)
    return tuple(v / n for v in a)


TURNS = ((0, .0069), (500, .00398), (1000, .00235), (1500, .001375), (1750, .0011), (2300, .00088))


def sharpest(v: float) -> float:
    """Tightest curvature (1/uu) four gripping wheels manage at speed v."""
    for (a, ka), (b, kb) in zip(TURNS, TURNS[1:]):
        if v <= b:
            return ka + (kb - ka) * (max(v, 0.0) - a) / (b - a)
    return TURNS[-1][1]


def bearing(car: State, point) -> tuple[float, float]:
    """Angle (right positive) and distance to a ground point, in the car's own plane."""
    d = (point[0] - car.pos[0], point[1] - car.pos[1], 17.0 - car.pos[2])
    f, r = dot(d, car.fwd), dot(d, car.right)
    return atan2(r, f), hypot(f, r)


def repeat(c: Ctl) -> list[Ctl]:
    return [Ctl.from_buffer_copy(c) for _ in range(BLOCK)]


def guard(c: Ctl, car: State, lag: int = 0) -> Ctl:
    """Last check before a control goes out: a dodge must not turn into a jump, nor a jump into a dodge.

    `lag`: ticks until the control takes effect, on top of the usual one."""
    if (c.jump == 1 and max(car.air_ticks, 0) + lag < SAFE_AIR) or (c.jump == HOP and not car.on_ground):
        c = Ctl.from_buffer_copy(c)
        c.jump = 0
    return c


# ---- moves ----
def glide(side: int) -> list[Ctl]:
    """A chain starter that keeps the nose along the way for the whole flip, found by a search. Ends before the landing,
    which the planner takes over."""
    out = []
    for k in range(GLIDE):
        c, m = Ctl(throttle=1.0), k - HOP_DODGE
        if k < 3:
            c.jump = HOP if k == 0 else 3
        if m == 0:
            c.pitch, c.yaw, c.jump = -cos(0.315), side * sin(0.315), 1
        elif 0 < m <= 25:
            c.pitch, c.yaw, c.roll = 1.0, -side, 0.91 * side
        elif m > 25:
            c.pitch, c.yaw, c.roll = 0.91, 0.0, side
        out.append(c)
    return out


def opener(angle: float, boost: bool = False) -> list[Ctl]:
    """From four flat wheels: a one-tick hop, then a dodge with the pitch cancelled so it lands flat."""
    out = []
    for k in range(BLOCK * 4):
        c = Ctl(throttle=1.0, boost=int(boost and k < HOP_DODGE))
        if k == 0:
            c.jump = HOP
        elif k == HOP_DODGE:
            c.pitch, c.yaw, c.jump = -cos(angle), sin(angle), 1
        elif k > HOP_DODGE:
            c.pitch = 1.0
        out.append(c)
    return out


def wall_dash(car: State, normal) -> list[Ctl] | None:
    """Hop off the wall and dodge straight back into it. Dodges push horizontally, so one aimed half forward and
    half at the wall lands all four wheels three ticks later, refunded and about 400 uu/s faster."""
    flat = hypot(car.fwd[0], car.fwd[1])
    if flat < 0.5:                             # climbing or diving: sideways is no longer "into the wall"
        return None
    fx, fy = car.fwd[0] / flat, car.fwd[1] / flat
    x, y = fx * cos(WALL_ANGLE) - normal[0] * sin(WALL_ANGLE), fy * cos(WALL_ANGLE) - normal[1] * sin(WALL_ANGLE)
    angle = atan2(y * fx - x * fy, x * fx + y * fy)
    out = [Ctl(throttle=1.0) for _ in range(BLOCK * 3)]
    out[0].jump = HOP
    c = out[HOP_DODGE]
    c.pitch, c.yaw, c.jump = -cos(angle), sin(angle), 1
    return out


def drive(car: State, point, boost: bool = False) -> list[Ctl]:
    """Plain driving, for corners and for points too close to chain to."""
    off, d = bearing(car, point)
    v = dot(car.vel, car.fwd)
    need = 2 * abs(sin(off)) / max(d, 1.0) if abs(off) < pi / 2 else 2 / max(d, 1.0)
    can = sharpest(v)
    c = Ctl(throttle=1.0, steer=clip(3.5 * off))
    if abs(off) > SLIDE_AT and v > 500:
        c.handbrake = 1
    elif need > can and v > 350:
        c.throttle = -1.0 if need > 1.6 * can else 0.0
    c.boost = int(car.boost > KEEP_BOOST or (boost and abs(off) < 0.3 and v < 2250 and c.throttle > 0))
    return repeat(c)


def attitude(car: State, nose, up) -> Ctl:
    """Air control that turns the car to point `nose` forward with `up` roughly above it."""
    f = unit(nose)
    r = unit(cross(up, f))
    err = [0.0, 0.0, 0.0]
    for have, want in ((car.fwd, f), (car.right, r), (car.up, cross(f, r))):
        for i, v in enumerate(cross(have, want)):
            err[i] += 0.5 * v
    if dot(car.up, cross(f, r)) < -0.9 and dot(car.fwd, f) > 0:   # on its back every way round looks equal, so pick one
        err = [a + 0.8 * b for a, b in zip(err, car.fwd)]

    def stick(axis, kp, kd):
        return clip(kp * dot(err, axis) - kd * dot(car.ang, axis))
    return Ctl(throttle=1.0, pitch=-stick(car.right, 5.0, 0.8), yaw=stick(car.up, 5.0, 0.8), roll=-stick(car.fwd, 4.0, 0.35))


def level(car: State, point) -> list[Ctl]:
    """In the air: land on the wheels, nose towards a ground point."""
    a = atan2(point[1] - car.pos[1], point[0] - car.pos[0])
    if hypot(car.vel[0], car.vel[1]) > 600:    # landing sideways costs more than turning after the landing
        going = atan2(car.vel[1], car.vel[0])
        a = going + max(-MAX_LEAN, min(MAX_LEAN, wrap(a - going)))
    c = attitude(car, (cos(a), sin(a), 0.0), (0.0, 0.0, 1.0))
    c.boost = int(car.boost > KEEP_BOOST)
    return repeat(c)


class Pilot:
    def __init__(self, planner: Planner, evals: int = 1_000_000, micros: int = 0):
        self.planner, self.evals, self.micros = planner, evals, micros
        self.reset()

    def reset(self):
        self.queue: list[Ctl] = [Ctl(throttle=1.0) for _ in range(BLOCK)]
        self.settled = 0
        self.tried = 0
        self.turning = False                  # in a hop to point the nose forwards again

    def think(self, now: State, order: Dash) -> None:
        """Adds one block (or a short scripted move) after whatever is still queued."""
        if len(self.queue) >= BLOCK * 2:
            return
        if POUNCE and order.prey and (script := self.pounce(now, order.prey)):
            self.queue += script
            self.settled = 0
            return
        ground = surface_of(now)
        points = [ground.flat(p) if len(p) == 3 else p for p in order.points]
        w = self.planner.weights
        w.radius, w.ram = order.radius, order.ram
        w.keep = 0.0 if order.boost else KEEP_BOOST
        w.hop = float(ground is FLOOR)            # a hop off a wall is a fall
        block, self.tried = self.planner.plan(now, (Ctl * len(self.queue))(*self.queue), points, self.micros, self.evals, ground.frame)
        s = ground.view(self.planner.predicted)
        if order.track and s.wheels >= 3 and s.up[2] > 0.95 and not s.flipping:
            self.settled = 0
            off, _ = bearing(s, points[0])
            c = Ctl(throttle=1.0, steer=clip(TRACK_STEER * off))
            c.boost = int(s.boost > 0 and abs(off) < 0.5 and dot(s.vel, s.fwd) < 2280)
            self.queue += repeat(c)
            return
        off, d = bearing(s, points[0])
        v = dot(s.vel, s.fwd)
        if self.climbs(s, points[0], ground):
            self.settled = 0
            self.queue += level(s, points[0]) if s.wheels == 0 and s.pos[2] > AIR_Z else drive(s, points[0], order.boost)
            return
        if (ground is not FLOOR and s.wheels >= 3 and s.up[2] > 0.96 and s.pos[2] < 24 and abs(off) < 0.35 and d > 500 and v < 2200
                and (script := wall_dash(self.planner.predicted, ground.axes[2])) and self.lands_well(now, script, points[0], ground)):
            self.queue += script
            self.settled = 0
            return
        flat = s.wheels == 4 and abs(dot(s.ang, s.fwd)) < 0.8
        self.settled = self.settled + 1 if flat else 0
        if s.wheels == 0 and (s.pos[2] > AIR_Z or s.up[2] < 0.3):
            self.queue += level(s, points[0])
            return
        # sideways or backwards at speed: the planner cannot see far enough ahead to get out of that, so hop and
        # turn in the air, where it costs no speed
        speed = sqrt(dot(s.vel, s.vel))
        along = v / max(speed, 1.0)
        if self.turning:
            if s.wheels == 0 and along < 0.95:
                self.queue += level(s, points[0])
                return
            self.turning = s.wheels > 0 and s.vel[2] > 100        # the hop may not have left the ground yet
        room = min(SIDE - abs(s.pos[0] + 0.6 * s.vel[0]), BACK - abs(s.pos[1] + 0.6 * s.vel[1]))    # do not fly into a wall
        if ground is FLOOR and speed > 900 and along < ASTRAY and s.pos[2] < AIR_Z and room > 0:
            turn = level(s, points[0])
            if s.on_ground and s.air_ticks <= -SAFE_AIR and s.up[2] > 0.8 and not any(c.jump for c in self.queue[-2:]):
                turn[0].jump = HOP
                self.turning = True
            self.queue += turn
            self.settled = 0
            return
        if self.settled >= 2:
            if order.ram and s.boost > 3 and d < PUSH and abs(off) < 0.5 and v > 1000 and ground is FLOOR and not self.climbs(s, points[0], ground):
                c = Ctl(throttle=1.0, steer=clip(TRACK_STEER * off), boost=int(v < 2280))
                self.queue += repeat(c)
                return
            still = abs(dot(s.ang, s.up)) < 0.8                   # a hop while turning lands on a corner and spins
            if (ground is FLOOR and still and s.up[2] > 0.985 and abs(off) < 0.3 and d > (CHARGE_ROOM if order.ram else HOP_ROOM) and v > HOP_SPEED
                    and not self.climbs(s, points[0], ground, 2200.0) and not any(c.jump for c in self.queue[-2:])):
                if SMOOTH > 1 or (order.ram and SMOOTH):
                    self.queue += glide(1 if off > 0 else -1)
                else:
                    self.queue += opener(off, order.boost)
                self.settled = 0
            else:
                self.queue += drive(s, points[0], order.boost)
            return
        self.queue += list(block)

    def pounce(self, now: State, prey) -> list[Ctl] | None:
        """The victim is jumping over us: a jump now, held just so long, puts our nose into it in the air. None if not."""
        s = self.planner.rehearse(now, (Ctl * len(self.queue))(*self.queue))
        if any(c.jump for c in self.queue[-3:]):
            return None
        second = (POUNCE_AIR and not s.on_ground and s.wheels == 0 and s.jumped and not s.flipped and not s.double_jumped
                  and s.since_jump < 1.2 and s.up[2] > 0.85 and s.pos[2] < 300)       # in the hop of a dash: the second jump is still there
        if not second and (surface_of(s) is not FLOOR or not s.on_ground or s.wheels < 3 or s.up[2] < 0.9):
            return None
        if dot(s.vel, s.fwd) < POUNCE_SPEED:
            return None
        f = unit((s.fwd[0], s.fwd[1], 0.0))
        d = len(self.queue) / 120
        push = 991.0 if s.boost > 1 else 0.0
        best = None
        for t, p, _, _ in prey:
            tt = t - d
            if tt < 0.05 or p[2] < POUNCE_LOW:
                continue
            if tt > POUNCE_LOOK:
                break
            for hold, double in (((1, False),) if second else POUNCE_HOLDS):
                c = rise(s, tt, hold / 120, double) if not second else lift(s, tt)
                g = (p[0] - c[0] - f[0] * push * tt * tt / 2, p[1] - c[1] - f[1] * push * tt * tt / 2, p[2] - c[2])
                ahead = g[0] * f[0] + g[1] * f[1]
                side = abs(-g[0] * f[1] + g[1] * f[0])
                if POUNCE_NOSE[0] < ahead < POUNCE_NOSE[1] and side < POUNCE_SIDE and abs(g[2]) < POUNCE_HIGH:
                    miss = abs(g[2]) + side + 0.5 * abs(ahead - 120)
                    if best is None or miss < best[0]:
                        best = miss, hold, double, tt
            if best is not None:
                break
        if best is None:
            return None
        _, hold, double, tt = best
        out = []
        for k in range(int((tt + 0.12) * 120) + 1):
            j = (3 if second else HOP if k == 0 else 3) if k < hold else (3 if double and k == hold + 3 else 0)
            out.append(Ctl(throttle=1.0, boost=int(s.boost > 1), jump=j))
        return out

    @staticmethod
    def climbs(s: State, point, ground, room: float = 700.0) -> bool:
        """About to go up a wall after something: the curve at its foot has to be taken on all four wheels."""
        if ground is not FLOOR:
            return False
        for at, going, to, edge in ((s.pos[0], s.vel[0], point[0], SIDE), (s.pos[1], s.vel[1], point[1], BACK)):
            if abs(to) > edge + 100 and at * to > 0 and edge - abs(at) < max(room, 0.4 * abs(going)):
                return True
        return False

    def lands_well(self, now: State, script, point, ground) -> bool:
        """Plays a scripted move in the simulator until the car is down again: no scraped nose, no sideways landing."""
        moves = self.queue + script
        for _ in range(8):
            s = ground.view(self.planner.rehearse(now, moves))
            if s.wheels >= 2:
                return s.up[2] > 0.8 and dot(s.vel, s.fwd) > 0.8 * sqrt(dot(s.vel, s.vel))
            moves = moves + level(s, point)
        return False


def rise(car: State, t: float, hold: float, double: bool):
    """Where the car's centre is t seconds after jumping off the floor, with the button held for `hold` seconds and perhaps a second jump."""
    h = min(hold, t)
    lift = 292.0 * t + 1458.0 * (h * t - h * h / 2) + (292.0 * max(0.0, t - hold - 0.03) if double else 0.0)
    q = [a + b * t + lift * u for a, b, u in zip(car.pos, car.vel, car.up)]
    q[2] -= 0.5 * GRAVITY * t * t
    return q


def lift(car: State, t: float):
    """Where the car's centre is t seconds after a second jump in the air."""
    q = [a + b * t + 292.0 * u * t for a, b, u in zip(car.pos, car.vel, car.up)]
    q[2] -= 0.5 * GRAVITY * t * t
    return q
