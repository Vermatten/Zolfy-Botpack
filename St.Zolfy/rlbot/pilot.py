"""Movement: chain dashes on floor and walls, touches, and dashing on the spot.

`Pilot` keeps a queue of controls, one per tick. Once per block it is told what to do (an order) and adds
the next block, worked out from where the car will be when the queue runs out.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from math import atan2, cos, hypot, pi, sin, sqrt

from dance import Dancer, Rocker
from speedflip import speedflip
from planner import Aim, BLOCK, KEEP_BOOST, Ctl, Planner, State
from surface import BACK, FLOOR, SIDE, dot, surface_of

HOP = 2               # jump value for the one jump that is meant to leave the ground
FORCE = 3             # jump value for a jump that is held, or a second one
HOP_DODGE = 8         # tick of the opener's dodge: earlier, the wheels still count as grounded
WALL_ANGLE = 0.8      # radians from straight ahead towards the wall
SAFE_AIR = 2          # ticks off the ground before a jump press is sure to be a dodge; as in the planner
SLIDE_AT = 1.0        # radians off target from which a corner is taken with the handbrake
AIR_Z = 45.0          # with no wheel down, level the car above this height; below it the planner lands it
MAX_LEAN = 0.6        # radians the nose may be turned away from the direction of travel while in the air
ASTRAY = 0.5          # nose along travel (cosine) below which the car is going sideways and has to be turned
LATE = 1              # the opener dodges just before the wheels touch again; an early dodge puts the nose on the floor and the car on its roof
LATE_AT = 0.07        # seconds before the landing
NOSE_UP = 0.25        # radians
HOP_SPEED = 500.0     # drive up to this before the opener
RUSH_ROOM = 2600.0    # the same two while a shot can come soon: in the air he cannot save
RUSH_SPEED = 900.0
RUSH_STRAIGHT = 0.2   # and first turn on the wheels, see STRAIGHT
HOP_ROOM = 1300.0     # an opener needs this much road
STRIKE_FROM = 2400.0  # a touch is looked for within this distance of the ball
STRIKE_TOP = 450.0    # and below this height
FLY_FROM = 3600.0     # the same when it may fly
STRIKE_OPTIONS = 160  # touches tried per block
GRACE = 0.08          # a touch under way may come this much later than that: the forecast of the goal jitters
KEEP_OPTIONS = 60     # the same once one has been found
SETTLE = 700.0        # this far from the ball, plus SETTLE_TIME at the current speed, the chain ends and the wheels take over
SETTLE_TIME = 0.5
FIFTY_AT = 0.2         # the 50 of a kickoff: jump this many seconds before the ball is there,
FIFTY_DODGE = 12       # and flip this many ticks later
BURN_TO = 2250.0      # kickoff: boost only below this speed
HIT_BOOST = 1100.0    # on the wheels, boost only up to this speed
THRIFT = 1000.0       # and not at all when this speed is enough to be on time: a flight needs it more
CORNER = 1.1          # room to spare in corners
SLOWEST = 250.0       # no corner is taken slower than this
STEER = 3.5
U_TURN = 900.0        # a point well off to the side or behind is turned to at least as tightly as if it were this near
BRAKE = 120.0         # this much too fast: brake rather than coast
GRAVITY = 650.0
SHORT = 1             # short ways to the ball: dodges chosen like those on the spot
HASTE = 0.012         # the weight of being there (see dance.W)
TIPPED_NOSE = 0.3     # only a real wheelie: nose up at least this much (sine)
TIPPED = 0.6          # on two wheels and this upright (a wheelie): drive on, it settles; 0: dash moves as before
LEAP_WAY = 1          # the jump of last resort keeps the throttle the way the car rolls (0: always forwards, which brakes a reversing car)
FLY_WITHIN = 0.0      # an aerial is only started when it meets the ball within this many seconds; a slow float lets the opponent there first (0: no limit)
LEAP = 125.0          # no planned touch, but a plain jump now gets the car's centre this near the ball's: block it
BACK_UP = 1500.0      # a spot behind the car and this near is backed up to
BEHIND = 1.7          # radians from the nose
ROCKING = 1           # dash forwards and backwards at the post (dance.Rocker); 0: the searched dodges of V2
ROCK_TURN = 0.25      # radians: the nose must be this close to straight across the goal first
ROCK_REST = 4         # ticks between two rounds
PARK_FROM = 1000.0    # this far from the post the chain ends and the wheels take over
CHECK = 1             # leave out dodges that would tip the car over
WALL_ROOM = 200.0     # no chain dashes this close to the back wall
PARK_BRAKE = 2400.0   # uu/s lost per second that braking is planned with
STRAIGHT = 3.2        # radians off up to which he chain dashes home
WIDE = 0.35           # on the way he aims this share of the distance outside the post,
CURVE = 0.15          # and this share in front of the goal line
THERE = 110.0         # near enough to the spot
ASKEW = 0.2           # radians off the right heading that need a turn; must be less than ROCK_TURN, or he stands still in between
TURN_HOP = 0.45       # radians off from which he turns in the air
LEASH = 330.0         # on the spot: further away than this, drive back
REST = 48             # ticks on the wheels between two rounds of dashes
LET_TURN = (0, 3, 6, 9, 12, 15, 18)    # in a flip after a touch: let it turn for so many blocks before levelling, whichever is down soonest
LAND_TILT = -0.25     # coming down without a dodge in hand: nose this much up (radians; below 0: down), so that the car bounces off one pair of wheels and dashes off the bounce
LAND_FROM = 0.4       # from this many seconds before the landing
DASH_LEVEL = 1        # in a chain the dodge has to be levelled out at once: letting it turn drops the nose on the floor
RECOVER_LOOK = 45     # blocks of that played out
DIVE = 0.9            # seconds of falling from which it pays to boost towards the ground


LANDING = dict(dash=-800.0, flat=-1500.0, rock=0.0, hop=0.0, ready=0.0, nose=600.0, turn=0.2, radius=60.0)


# ---- orders ----
@dataclass
class Strike:
    """What to do with the ball once it is within reach."""
    ball: tuple           # position, velocity and spin now
    aim: Aim
    least: float = 0.0    # a touch worth less than this is not taken
    path: list = field(default_factory=list)      # (seconds from now, position) of the ball while it can be met
    within: float = 9.0           # seconds before the touch from which the wheels take over; until then, dash
    after: float = 0.0            # seconds from now before which the ball is too far from home
    before: float = 9.0           # seconds from now at which it is too late: the ball is in our goal


@dataclass
class Dash:
    """Chain-dash through three points (x, y, z), the first with `radius` to spare."""
    points: list
    radius: float = 175.0
    strike: Strike | None = None
    burn: bool = False    # kickoff: use up the boost
    keep: float | None = None   # boost kept back while dashing (None: KEEP_BOOST)
    fifty: float | None = None       # kickoff: the opponent is there first; seconds until the ball, hit by him, is on us
    flip: int = 0         # kickoff: start with a speedflip; +1 when we attack towards +y, -1 the other way


@dataclass
class Post:
    """Stand on `spot` with the nose along `nose` (a flat unit vector). With `calm`, dash on the spot there, as long as `keep`."""
    spot: tuple
    nose: tuple
    calm: bool
    keep: bool = False
    burn_to: float | None = None   # going there in a hurry: boost may be used down to this (None: KEEP_BOOST)


@dataclass
class Hit:
    """Steer on to `spot`, then `touch` (car centre); chain-dash through `points` while still far away."""
    spot: tuple
    touch: tuple
    time: float | None    # seconds until the ball is there, if we have to wait for it
    points: list
    look: tuple | None = None
    radius: float = 200.0
    strike: Strike | None = None
    back: float | None = None  # a spot behind and nearer than this is backed up to (None: BACK_UP)
    keep: float | None = None  # boost may be used down to this on the way (None: KEEP_BOOST)


# ---- helpers ----
def wrap(a: float) -> float:
    return (a + pi) % (2 * pi) - pi


def clip(v: float) -> float:
    return max(-1.0, min(1.0, v))


def sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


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
def opener(angle: float) -> list[Ctl]:
    """From four flat wheels: a one-tick hop, then a dodge with the pitch cancelled so it lands flat."""
    out = []
    for k in range(BLOCK * 4):
        c = Ctl(throttle=1.0)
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


def drive(car: State, point) -> list[Ctl]:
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
    c.boost = int(car.boost > KEEP_BOOST)
    return repeat(c)


def steer_to(car: State, spot, way: float, left: float | None, keep: float = KEEP_BOOST) -> list[Ctl]:
    """Four wheels on the ground: on to `spot`, never faster than the corner allows. With `left`, be there (`way` uu
    further on) in that many seconds and not before."""
    off, d = bearing(car, spot)
    v, a = dot(car.vel, car.fwd), abs(off)
    want = 2300.0 if left is None else way / max(left, 0.05)
    need = CORNER * 2 * sin(min(a, pi / 2)) / max(min(d, U_TURN) if a > 1.2 else d, 1.0)
    while want > SLOWEST and sharpest(want) < need:
        want -= 50
    c = Ctl(throttle=1.0, steer=clip(STEER * off))
    if v > want + BRAKE:
        c.throttle = -1.0
    elif v > want + 15:
        c.throttle = 0.0
    c.boost = int((car.boost > keep and want > 2000 and a < 0.3) or (a < 0.3 and want > THRIFT and v < min(HIT_BOOST, want - 100)))
    return repeat(c)


def back_to(car: State, spot) -> list[Ctl] | None:
    """Four wheels on the ground and the spot behind: brake and reverse, which is quicker than going round."""
    off, _ = bearing(car, spot)
    if abs(off) < BEHIND:
        return None
    v = dot(car.vel, car.fwd)
    return repeat(Ctl(throttle=-1.0, steer=clip(3 * wrap(off - pi)) * (1 if v > 0 else -1)))


def room(car: State) -> float:
    """How far the nearest wall is, the slanted ones in the corners included."""
    x, y = abs(car.pos[0]), abs(car.pos[1])
    return min(SIDE - x, BACK - y if x > 800 else 9999.0, (8064 - x - y) / 1.414) - 60


def park(car: State, spot, entry, look, far: float, ahead: float) -> list[Ctl]:
    """Four wheels on the ground: drive, forwards or backwards, on to the spot and stop there, nose towards `look`."""
    v, off = dot(car.vel, car.fwd), bearing(car, look)[0]
    if far < THERE and abs(off) < ASKEW:
        return repeat(Ctl(throttle=-clip(v / 100)))
    if far < THERE:                                    # there, but facing the wrong way: shuffle round
        way = 1 if (car.pos[0] - spot[0]) * car.fwd[0] + (car.pos[1] - spot[1]) * car.fwd[1] < 0 else -1
        return repeat(Ctl(throttle=0.6 * way if abs(v) < 350 else -clip(v / 100), steer=clip(3 * off) * (1 if v * way >= 0 else -1) * way))
    front, back = bearing(car, entry)[0], wrap(bearing(car, (2 * spot[0] - entry[0], 2 * spot[1] - entry[1]))[0] - pi)
    wall = 1 if car.pos[1] > 0 else -1
    if abs(car.pos[0]) > 800 and BACK - abs(car.pos[1]) < 190 and car.fwd[1] * wall > 0.3:      # nose to the wall: back off, turning
        return repeat(Ctl(throttle=-1.0, steer=clip(3 * off) * (-1 if v < 0 else 1)))
    backwards = ahead > 0 and abs(back) < abs(front) and far < 1200
    want = min(1300.0 if backwards else 2300.0, sqrt(2 * PARK_BRAKE * max(far - 30.0, 10.0)))
    a = back if backwards else front
    need = CORNER * 2 * sin(min(abs(a), pi / 2)) / max(far, 250.0)
    if abs(a) > 0.5:                                   # turn in the room there is
        need = max(need, 1.0 / max(room(car) * 0.8, 160.0))
    while want > SLOWEST and sharpest(want) < need:
        want -= 50
    go = -v if backwards else v
    push = 1.0 if go < want - 60 else 0.0 if go < want + 60 else -1.0
    steer = clip(STEER * a) * (1 if v >= 0 else -1)
    return repeat(Ctl(throttle=-push if backwards else push, steer=steer))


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


def rise(car: State, t: float, hold: float, double: bool):
    """Where the car is t seconds after jumping, with the button held for `hold` seconds and perhaps a second jump."""
    h = min(hold, t)
    lift = 292.0 * t + 1458.0 * (h * t - h * h / 2) + (292.0 * max(0.0, t - hold - 0.03) if double else 0.0)
    p = [a + b * t + lift * u for a, b, u in zip(car.pos, car.vel, car.up)]
    p[2] -= 0.5 * GRAVITY * t * t
    return p


def falling_time(car: State) -> float:
    vz = car.vel[2]
    return (vz + sqrt(max(0.0, vz * vz + 2 * GRAVITY * max(0.0, car.pos[2] - 17)))) / GRAVITY


def level(car: State, point, tilt: float = 0.0) -> list[Ctl]:
    """In the air: land on the wheels, nose towards a ground point."""
    x, y = point[0] - car.pos[0], point[1] - car.pos[1]
    if DIVE and falling_time(car) > DIVE and car.boost > 10:      # a long fall: boost down first
        n = max(hypot(x, y), 1.0)
        nose = unit((x / n, y / n, -1.6))
        c = attitude(car, nose, (0.0, 0.0, 1.0))
        c.boost = int(dot(car.fwd, nose) > 0.75)
        return repeat(c)
    a = atan2(y, x)
    if hypot(car.vel[0], car.vel[1]) > 600:    # landing sideways costs more than turning after the landing
        going = atan2(car.vel[1], car.vel[0])
        a = going + max(-MAX_LEAN, min(MAX_LEAN, wrap(a - going)))
    c = attitude(car, (cos(a), sin(a), tilt), (0.0, 0.0, 1.0))
    c.boost = int(car.boost > KEEP_BOOST)
    return repeat(c)


class Pilot:
    def __init__(self, planner: Planner, evals: int = 1_000_000, micros: int = 0):
        self.planner, self.evals, self.micros = planner, evals, micros
        self.dancer = Dancer(planner, attitude)
        self.rocker = Rocker(planner, attitude)
        self.stride, self.phase = 1, 0        # the game asks for controls every so many ticks; how many of them are planned already
        self.reset()

    def reset(self):
        self.queue: list[Ctl] = [Ctl(throttle=1.0) for _ in range(BLOCK)]
        self.given = 0                        # controls in the queue before this round of thinking
        self.settled = 0
        self.opening = 0                      # blocks since the hop of an opener
        self.still()
        self.tried = 0
        self.striking = False                   # the last block was part of a planned touch
        self.script: list[Ctl] = []           # what is left of a jump at the ball
        self.kicking: list[Ctl] = []          # what is left of a speedflip
        self.rehearsed = None                 # the last answer of after(), with what it was asked
        self.meeting: list[Ctl] = []          # what is left of a flip into the ball
        self.rest = 0                         # ticks to stay on the wheels before the next round of dashes
        self.turning = False                  # in a hop to point the nose forwards again

    def think(self, now: State, order) -> None:
        """Adds one block (or a short scripted move) after whatever is still queued."""
        self.given = len(self.queue)
        if self.given >= BLOCK * 2:
            return
        if self.speedflip(now, getattr(order, "flip", 0)) or self.flip_into(now, order):
            self.still()
            self.striking, self.script = False, []
            return
        strike = getattr(order, "strike", None)
        self.striking = strike is not None and self.strike(now, strike, strike.least, self.striking)
        if self.striking:
            self.still()
            self.script = []
            return
        if strike is not None and not getattr(order, "flip", 0) and self.leap(now, strike):
            self.still()
            return
        self.script = []
        if isinstance(order, Post):
            self.guard_post(now, order)
            return
        if not isinstance(order, Hit):
            self.still()
        if isinstance(order, Hit):
            self.hit(now, order)
        else:
            self.dash(now, order)

    def flip_into(self, now: State, order) -> bool:
        """The 50 of a kickoff: up, and flip into the ball as it comes. Flat on the wheels the car is a ramp and the ball goes over it."""
        if not self.meeting:
            t = getattr(order, "fifty", None)
            if t is None:
                return False
            s = self.after(now)
            t -= len(self.queue) / 120
            off = bearing(s, order.points[0])[0]
            if s.wheels >= 3 and s.on_ground and s.up[2] > 0.95 and abs(off) < 0.6 and t < FIFTY_AT and not any(c.jump for c in self.queue[-2:]):
                dodge = FIFTY_DODGE
                self.meeting = [Ctl(throttle=1.0, boost=1, jump=HOP if k == 0 else 3 if k < dodge - 3 else 0) for k in range(dodge)]
            elif s.wheels == 0 and s.air_ticks >= SAFE_AIR and not s.flipped and s.up[2] > 0.8 and t < FIFTY_DODGE / 120:
                dodge = 0
            else:
                return False
            self.meeting += [Ctl(throttle=1.0, pitch=-cos(off), yaw=sin(off), jump=int(k == 0)) for k in range(6)] + [Ctl(throttle=1.0) for _ in range(6)]
            self.meeting += [Ctl(throttle=1.0) for _ in range(-len(self.meeting) % BLOCK)]
        self.queue += self.meeting[:BLOCK]
        self.meeting = self.meeting[BLOCK:]
        return True

    def speedflip(self, now: State, side: int) -> bool:
        """The next block of the kickoff flip. Every block the rest is played through in the simulator; if it would no
        longer land well, the planner takes over."""
        if not side:
            self.kicking = []
            return False
        if not self.kicking:
            s = self.after(now)
            if hypot(s.vel[0], s.vel[1]) > 300 or not s.on_ground:
                return False
            flip = speedflip(s.pos, side)
            # a few ticks may have gone by already: take the version that lands best
            found = [x for x in (self.flip_end(now, flip[k:]) for k in (0, 2, 4, 6, 8)) if x] if flip else []
            if not found:
                return False
            self.kicking = max(found, key=lambda x: x[0])[1]
        elif not self.flip_end(now, self.kicking):
            self.kicking = []
            return False
        self.queue += self.kicking[:BLOCK]
        self.kicking = self.kicking[BLOCK:]
        return True

    def flip_end(self, now: State, script: list[Ctl]):
        """How well a flip lands, and its controls up to the landing; None when it lands badly or not at all."""
        dodge = next((i for i, c in enumerate(script) if c.jump == 1), -20)
        for n in range(max(1, (dodge + 20) // BLOCK), len(script) // BLOCK + 1):
            s = self.planner.rehearse(now, self.queue + script[:n * BLOCK])
            if s.wheels >= 3:
                along = dot(s.vel, s.fwd) / max(sqrt(dot(s.vel, s.vel)), 1.0)
                if s.up[2] < 0.97 or along < 0.95:
                    return None
                return s.up[2] + along - 0.02 * sqrt(dot(s.ang, s.ang)), script[:n * BLOCK]
        return None

    def turn_round(self, s: State, point, ground) -> bool:
        """Sideways or backwards at speed: hop and turn in the air, where it costs no speed. True if a block was added."""
        speed = sqrt(dot(s.vel, s.vel))
        along = dot(s.vel, s.fwd) / max(speed, 1.0)
        if self.turning:
            if s.wheels == 0 and along < 0.95:
                self.queue += level(s, point)
                return True
            self.turning = s.wheels > 0 and s.vel[2] > 100        # the hop may not have left the ground yet
        room = min(SIDE - abs(s.pos[0] + 0.6 * s.vel[0]), BACK - abs(s.pos[1] + 0.6 * s.vel[1]))    # do not fly into a wall
        # sliding round to a point behind us is meant
        away = s.vel[0] * (point[0] - s.pos[0]) + s.vel[1] * (point[1] - s.pos[1]) < 0
        if ground is not FLOOR or speed < 900 or along > ASTRAY or s.pos[2] > AIR_Z or room < 0 or away:
            return False
        turn = level(s, point)
        if s.on_ground and s.air_ticks <= -SAFE_AIR and s.up[2] > 0.8 and not any(c.jump for c in self.queue[-2:]):
            turn[0].jump = HOP
            self.turning = True
        self.queue += turn
        self.settled = 0
        return True

    def recover(self, s: State, point) -> list[Ctl]:
        """In the air: the next block on the way to standing on the wheels. Levelling in the middle of a flip stops it with the car
        on its back, so play out in the simulator how long it is best left to turn."""
        if not (s.flipping or s.up[2] < 0.5):
            return level(s, point)
        best = None
        for wait in LET_TURN if s.flipping else (0, 4):
            x, first = s, None
            for k in range(best[0] if best else RECOVER_LOOK):
                c = level(x, point) if k >= wait and x.wheels < 3 else repeat(Ctl(throttle=1.0))
                first = first or c
                x = self.planner.rehearse(x, c)
                if x.wheels >= 3 and x.up[2] > 0.95:
                    best = k, first
                    break
            if best is None:
                best = RECOVER_LOOK, first
            if best[0] == 0:
                break
        return best[1]

    def lands_well(self, now: State, script, point, ground) -> bool:
        """Plays a scripted move in the simulator until the car is down again: no scraped nose, no sideways landing."""
        moves = self.queue + script
        for _ in range(8):
            s = ground.view(self.planner.rehearse(now, moves))
            if s.wheels >= 2:
                return s.up[2] > 0.8 and dot(s.vel, s.fwd) > 0.8 * sqrt(dot(s.vel, s.vel))
            moves = moves + level(s, point)
        return False

    def hit(self, now: State, order: Hit):
        """Cover the distance by chain dashing, then settle on the wheels and steer on to the ball."""
        s = self.after(now)
        d = hypot(order.spot[0] - s.pos[0], order.spot[1] - s.pos[1])
        near = d < (BACK_UP if order.back is None else order.back) and s.wheels >= 3 and abs(bearing(s, order.spot)[0]) > BEHIND
        if surface_of(s) is not FLOOR or (d > SETTLE + SETTLE_TIME * hypot(s.vel[0], s.vel[1]) and not near):
            self.still()
            self.dash(now, Dash(order.points, order.radius, keep=order.keep))
        elif (s.wheels >= 3 and s.up[2] > 0.9 or TIPPED and s.wheels == 2 and s.up[2] > TIPPED and s.fwd[2] > TIPPED_NOSE and s.pos[2] < 60) and not s.flipping:
            self.still()
            self.settled += 1
            if BACK_UP and d < (BACK_UP if order.back is None else order.back) and (back := back_to(s, order.spot)) is not None:
                self.queue += back
                return
            way = d + hypot(order.touch[0] - order.spot[0], order.touch[1] - order.spot[1])
            self.queue += steer_to(s, order.spot, way, None if order.time is None else order.time - len(self.queue) / 120, KEEP_BOOST if order.keep is None else order.keep)
        elif s.wheels == 0 and (s.pos[2] > AIR_Z or s.up[2] < 0.3):
            self.queue += self.recover(s, order.spot)
        elif SHORT:
            self.queue += self.dancer.block(s, order.spot, order.look or order.touch, False, self.micros, HASTE)
        else:
            self.land(now, order.spot)

    def land(self, now: State, spot):
        """Down on four wheels, nose towards `spot`: the planner again, but paid to stay flat and not to dodge."""
        w = self.planner.weights
        kept = {k: getattr(w, k) for k in LANDING}
        for k, v in LANDING.items():
            setattr(w, k, v)
        block, self.tried = self.planner.plan(now, (Ctl * len(self.queue))(*self.queue), [spot[:2]] * 3, self.micros, self.evals, FLOOR.frame)
        for k, v in kept.items():
            setattr(w, k, v)
        self.settled = 0
        self.queue += list(block)

    def strike(self, now: State, order: Strike, least: float, going: bool) -> bool:
        """The last second before a touch: tries touches in the simulator and adds a block of the best one."""
        b = order.ball
        if not going and (hypot(b[0] - now.pos[0], b[1] - now.pos[1]) > (FLY_FROM if order.aim.fly else STRIKE_FROM) or (b[2] > STRIKE_TOP and not order.aim.fly)):
            return False
        if not going:
            s = self.after(now)
            if s.up[2] < 0.3 or s.pos[2] > 200 or surface_of(s) is not FLOOR:
                return False
        t = self.planner.touch(now, b, self.queue, order.aim, going, self.micros, max(30, (KEEP_OPTIONS if going else STRIKE_OPTIONS) // self.planner.threads))
        if t.time is None or t.score < least:
            return False
        when = t.time + len(self.queue) / 120
        if when > order.before + (GRACE if going else 0.0) or (not going and when < order.after) or (not going and not t.flight and t.time > order.within) or (not going and t.flight and FLY_WITHIN and t.time > FLY_WITHIN):
            return False
        self.settled = 0
        self.queue += list(t.block)
        return True

    def leap(self, now: State, order: Strike) -> bool:
        """The block of last resort: when no touch was found, jump straight up at a ball that comes past above."""
        if not self.script:
            s = self.after(now)
            if not LEAP or s.wheels < 4 or not s.on_ground or s.up[2] < 0.95 or any(c.jump for c in self.queue[-2:]):
                return False
            at, best = len(self.queue) / 120, None
            for hold, double in ((1, False), (12, False), (24, False), (24, True)):
                for t, p in order.path:
                    if t - at < 0.1 or t > order.before:
                        continue
                    gap = sub(p, rise(s, t - at, hold / 120, double))
                    near = sqrt(dot(gap, gap))
                    if near < LEAP and (best is None or near < best[0]):
                        best = near, hold, double, t - at
            if best is None:
                return False
            _, hold, double, t = best
            way = (-1.0 if dot(s.vel, s.fwd) < 0 else 1.0) if LEAP_WAY else 1.0     # keep rolling the way it goes: rise() counts on that speed
            self.script = [Ctl(throttle=way, jump=FORCE if k < hold or (double and k == hold + 3) else 0) for k in range(BLOCK * max(8, int(t * 30) + 2))]
        self.queue += self.script[:BLOCK]
        self.script = self.script[BLOCK:]
        return True

    def after(self, now: State) -> State:
        """The car once the queue has been played. Asked several times per decision: played once."""
        q = self.queue
        k = (id(now), len(q), id(q), bytes(q[-1]) if q else b"")
        if self.rehearsed is None or self.rehearsed[0] != k or self.rehearsed[1] is not now:
            self.rehearsed = (k, now, self.planner.rehearse(now, q))
        return State.from_buffer_copy(self.rehearsed[2])

    # ---- on the ground and walls ----
    def dash(self, now: State, order: Dash):
        ground = surface_of(now)
        points = [ground.flat(p) for p in order.points]
        w = self.planner.weights
        w.radius = order.radius
        w.hop = float(ground is FLOOR)            # a hop off a wall is a fall
        burn = getattr(order, "burn", False) and dot(now.vel, now.fwd) < BURN_TO
        w.keep = 0.0 if burn else (KEEP_BOOST if getattr(order, "keep", None) is None else order.keep)
        block, self.tried = self.planner.plan(now, (Ctl * len(self.queue))(*self.queue), points, self.micros, self.evals, ground.frame)
        s = ground.view(self.planner.predicted)
        off, d = bearing(s, points[0])
        if ground is not FLOOR and s.wheels >= 3 and s.up[2] > 0.96 and s.pos[2] < 24 and abs(off) < 0.35 and d > 500:
            if dot(s.vel, s.fwd) < 2200 and (script := wall_dash(self.planner.predicted, ground.axes[2])) and self.lands_well(now, script, points[0], ground):
                self.queue += script
                self.settled = 0
                return
        if self.opening and self.open_up(s, points[0], ground):
            return
        flat = s.wheels == 4 and abs(dot(s.ang, s.fwd)) < 0.8
        self.settled = self.settled + 1 if flat else 0
        if s.wheels == 0 and (s.pos[2] > AIR_Z or s.up[2] < 0.3):
            self.queue += (level(s, points[0], LAND_TILT if s.flipped and falling_time(s) < LAND_FROM else 0.0) if DASH_LEVEL else self.recover(s, points[0]))
        elif self.turn_round(s, points[0], ground):
            pass
        elif self.settled >= 2:
            still = abs(dot(s.ang, s.up)) < 0.8                   # a hop while turning lands on a corner and spins
            room, speed = (HOP_ROOM, HOP_SPEED) if getattr(order, "calm", True) else (RUSH_ROOM, RUSH_SPEED)
            if (ground is FLOOR and still and s.up[2] > 0.985 and abs(off) < 0.3 and d > room and dot(s.vel, s.fwd) > speed
                    and not any(c.jump for c in self.queue[-2:])):
                if LATE:
                    self.queue += [Ctl(throttle=1.0, jump=HOP if k == 0 else 0) for k in range(BLOCK)]
                    self.opening = 1
                else:
                    self.queue += opener(off)
                self.settled = 0
            else:
                block = drive(s, points[0]) if ground is not FLOOR else steer_to(s, points[0], d, None)
                for c in block:
                    c.boost = int(c.boost or (burn and abs(off) < 0.3 and c.throttle > 0))
                self.queue += block
        elif CHECK and ground is FLOOR and any(c.jump for c in block) and self.topples(now, list(block), points[0]):
            for c in block:                                       # this dodge would end on the side or the roof
                c.jump = 0
            self.queue += list(block)
        else:
            self.queue += list(block)

    def open_up(self, s: State, point, ground) -> bool:
        """The rest of the opener: hang level with the nose a little up, then dodge at the point as the wheels come down."""
        self.opening += 1
        if ground is not FLOOR or self.opening > 32 or s.up[2] < 0.8 or (s.wheels > 0 and self.opening > 4):
            self.opening = 0                                      # bumped, or over
            return False
        a = atan2(point[1] - s.pos[1], point[0] - s.pos[0])
        if hypot(s.vel[0], s.vel[1]) > 600:
            going = atan2(s.vel[1], s.vel[0])
            a = going + max(-MAX_LEAN, min(MAX_LEAN, wrap(a - going)))
        out = repeat(attitude(s, (cos(a), sin(a), NOSE_UP), (0.0, 0.0, 1.0)))
        k = int((falling_time(s) - LATE_AT) * 120)                # ticks until the dodge
        if k < BLOCK and s.wheels == 0:
            off = clip(bearing(s, point)[0])
            c = out[max(0, k)]
            c.pitch, c.yaw, c.roll, c.jump = -cos(off), sin(off), 0.0, 1
            for c in out[max(0, k) + 1:]:
                c.pitch, c.yaw, c.roll = 1.0, 0.0, 0.0
            self.opening = 0
        self.queue += out
        return True

    def topples(self, now: State, block, point) -> bool:
        """Plays a dodge in the simulator until the car is down again: does it go over?"""
        s = self.planner.rehearse(now, self.queue + block)
        for _ in range(12):
            if s.up[2] < 0.5:
                return True
            if s.wheels >= 3 and s.up[2] > 0.9:
                return False
            s = self.planner.rehearse(s, level(s, point) if s.wheels == 0 else repeat(Ctl(throttle=1.0)))
        return s.up[2] < 0.8

    # ---- at the post ----
    def still(self):
        self.dancer.stop()
        self.rocker.stop()

    def rock(self, k: Rocker, s: State, spot, look, going: bool):
        k.stride, k.phase, k.before = self.stride, self.phase + len(self.queue) - self.given, self.queue[-1] if self.queue else Ctl()
        self.queue += k.block(s, spot, look, going)

    def guard_post(self, now: State, order: Post):
        """Chain dash to the post, park there with the nose across the goal, then `dance.Dancer` does the rest."""
        s, d, spot, nose = self.after(now), self.dancer, order.spot, order.nose
        look = (spot[0] + 5000 * nose[0], spot[1] + 5000 * nose[1], 17)
        x, y = s.pos[0] - spot[0], s.pos[1] - spot[1]
        far, speed = hypot(x, y), hypot(s.vel[0], s.vel[1])
        down = s.wheels >= 3 and s.up[2] > 0.95 and hypot(s.ang[0], s.ang[1]) < 1.5 and not s.flipping
        k = self.rocker
        if k.on:
            settled = s.wheels == 4 and down
            if s.up[2] < 0.5 or s.pos[2] > 120 or far > 2 * LEASH or (settled and (not order.keep or k.over())):
                k.stop()
                self.rest = ROCK_REST
            else:
                self.rock(k, s, spot, look, order.keep)
                return
        if d.on:
            if s.up[2] < 0.3 or s.pos[2] > 120:
                d.stop()                               # knocked away
            elif not d.hop and s.wheels == 4 and down and not (d.plan and d.plan.presses):
                d.stop()                               # a round of dashes is over
                self.rest = REST
        if d.on:
            self.queue += d.block(s, spot, look, False, self.micros, 0.0, order.calm)
            return
        ground = surface_of(s)
        if ground is not FLOOR:
            self.queue += drive(ground.view(s), ground.flat(spot))
            return
        # come in from outside the post, so as to arrive with the nose across the goal
        ahead = x * nose[0] + y * nose[1]
        back, out = WIDE * min(far, 1800.0), CURVE * min(far, 1800.0) * (1 if spot[1] < 0 else -1)
        if abs(nose[1]) > 0.5:                                        # nose to the field: straight there, then turn round
            back = out = 0.0
        entry = (spot[0] - nose[0] * back, spot[1] - nose[1] * back + out)
        entry = (max(-SIDE + 400, min(SIDE - 400, entry[0])), entry[1])
        turning = down and abs(bearing(s, entry)[0]) > (STRAIGHT if order.calm else RUSH_STRAIGHT)        # first turn on the wheels: chains swing wide
        if far > PARK_FROM + 0.2 * speed and BACK - abs(s.pos[1]) > WALL_ROOM and not turning:
            self.rest = 0
            o = Dash([(*entry, 17), spot, look], 400, keep=order.burn_to)
            o.calm = order.calm
            self.dash(now, o)
            return
        if s.wheels == 0 and (s.pos[2] > AIR_Z or s.up[2] < 0.3):
            self.queue += self.recover(s, look if far < 900 else entry)
            return
        if not down:
            self.land(now, look if far < 900 else entry)
            return
        off = bearing(s, look)[0]
        self.rest = max(0, self.rest - BLOCK)
        ready = speed < 240 and not any(c.jump for c in self.queue[-2:])
        turn = abs(off) > TURN_HOP                             # a hop turns the nose sooner than shuffling does
        if ROCKING and far < LEASH and ready and order.calm and abs(off) < ROCK_TURN and self.rest == 0 and s.wheels == 4 and s.pos[2] < 19 and abs(s.vel[2]) < 20:
            k.start()
            self.rock(k, s, spot, look, True)
            return
        if far < LEASH and ready and order.calm and (turn or self.rest == 0 and not ROCKING):
            block = d.block(s, spot, look, True, self.micros)
            if d.hop:
                self.queue += block
                return
            d.stop()
        if BACK - abs(s.pos[1]) < 60 and abs(s.pos[0]) < 900:       # in the goal: first out to the front, then back up to the post
            out = (0.55 * spot[0], spot[1] * (BACK - 350) / BACK, 17)
            self.queue += steer_to(s, out, 500.0, 0.6)
            return
        self.queue += park(s, spot, entry, look, far, ahead)
