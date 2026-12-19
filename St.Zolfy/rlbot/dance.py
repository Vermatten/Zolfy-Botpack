"""Dashing on the spot: one hop, then dodges this way and that off the rebound. Variations of the current plan are tried in
the simulator every block, and a dodge is only made when the whole plan ends clean: at rest on four wheels, near the spot,
nose the right way. Without such a plan the car just comes down on its wheels."""
from __future__ import annotations

from math import atan2, cos, hypot, pi, sin
from random import Random
from time import perf_counter

from planner import BLOCK, F3, Ctl, Planner, State

AHEAD = 24             # blocks looked ahead
TRIES = 100            # plans tried per block
HOP_AT = 88            # tick of the hop from which dodges are planned: the wheels touch again at about 108
LAST = 64              # no dodge is planned later than this many ticks from now, so that its landing is always seen
NEAR = 190.0           # a clean end: this near to the spot,
STRAIGHT = 0.35        # the nose this close (radians) to where it should point,
LEAN = 0.75            # the roof never further over than this (1: straight up) on the way
SLOW = 500.0           # and not faster than this
LINE = 0.12            # on the spot: only dodge forwards or backwards, give or take this (radians; 0: any way)
MIN_AIR = 2            # ticks off the ground before a press is a dodge
# what is good about the end of a plan: dodges on the way, roof up, little spin, a dodge in hand, near the spot (`lead`
# seconds on), nose towards the play, wheels down
W = dict(dash=20.0, clean=60.0, up=6.0, spin=0.08, ready=3.0, far=0.004, lead=0.25, turn=3.0, wheels=0.5)


class Plan:
    """Sticks (pitch, yaw, roll, steer, throttle) per block and dodge presses (tick, direction)."""
    __slots__ = ("sticks", "presses", "value")

    def __init__(self, sticks, presses, value=-1e9):
        self.sticks, self.presses, self.value = sticks, presses, value

    def controls(self, n: int = 99) -> list[Ctl]:
        out = []
        for p, y, r, s, t in self.sticks[:n]:
            out += [Ctl(t, s, p, y, r) for _ in range(BLOCK)]
        for k, a in self.presses:
            if k < len(out):
                c = out[k]
                c.jump, c.pitch, c.yaw, c.roll = 1, -cos(a), sin(a), 0.0
        return out


REST = (0.0, 0.0, 0.0, 0.0, 0.0)


class Dancer:
    def __init__(self, planner: Planner, attitude, seed: int = 1):
        self.planner, self.attitude, self.rng = planner, attitude, Random(seed)
        self.stop()

    def stop(self):
        self.plan: Plan | None = None
        self.on = False                        # dashing on the spot right now
        self.hop = 0                           # ticks of the hop still to go before dodges are planned

    def block(self, s: State, spot, look, may_hop: bool = True, micros: int = 0, far: float = 0.0, may_dash: bool = True) -> list[Ctl]:
        """The next block from state `s`. `micros`: time limit, 0 for none."""
        self.on, self.far = True, far or W["far"]
        if self.hop > 0:
            self.hop -= BLOCK
            return self.steady(s, look)
        if may_hop and may_dash and not (self.plan and self.plan.presses) and s.on_ground and s.wheels == 4 and s.up[2] > 0.98 and hypot(*s.vel[:2]) < 250 and hypot(*s.ang) < 1 and self.hop_ends_well(s, spot, look):
            self.plan, self.hop = None, HOP_AT
            return [Ctl(jump=2 * (k == 0)) for k in range(BLOCK)]
        until = perf_counter() + micros / 1e6
        old = self.plan
        base = Plan(old.sticks[1:] + [REST], [(k - BLOCK, a) for k, a in old.presses if k >= BLOCK]) if old else Plan([REST] * AHEAD, [])
        best = base
        self.judge(best, s, spot, look)
        for i in range(TRIES):
            if micros and i % 8 == 7 and perf_counter() > until:
                break
            new = self.vary(best if i % 3 else base, s, spot, may_dash)
            self.judge(new, s, spot, look)
            if new.value > best.value and (self.far != W["far"] or not new.presses or (self.upright(new, s) and self.stands_alone(new, s))):
                best = new
        if self.far == W["far"] and best.presses and best.presses[0][0] < BLOCK and not self.stands_alone(best, s):
            best = Plan(best.sticks, [])
        self.plan = best
        return best.controls(1)

    def steady(self, s: State, look) -> list[Ctl]:
        """In the air: level, turning the nose towards `look`."""
        x, y = look[0] - s.pos[0], look[1] - s.pos[1]
        n = max(hypot(x, y), 1.0)
        c = self.attitude(s, (x / n, y / n, 0.0), (0.0, 0.0, 1.0))
        c.throttle = 0.0
        return [Ctl.from_buffer_copy(c) for _ in range(BLOCK)]

    def hop_ends_well(self, s: State, spot, look) -> bool:
        x = self.planner.rehearse(s, [Ctl(jump=2 * (k == 0)) for k in range(BLOCK)])
        for _ in range(HOP_AT // BLOCK + 7):
            x = self.planner.rehearse(x, self.steady(x, look) if x.wheels == 0 else [Ctl()] * BLOCK)
        return self.clean(x, spot, look, max(NEAR, self.off_spot(s, spot) + 30))

    @staticmethod
    def clean(x: State, spot, look, near: float) -> bool:
        off = atan2(look[1] - x.pos[1], look[0] - x.pos[0]) - atan2(x.fwd[1], x.fwd[0])
        return (x.wheels == 4 and x.up[2] > 0.98 and hypot(*x.ang) < 1.0 and abs((off + pi) % (2 * pi) - pi) < STRAIGHT
                and hypot(x.vel[0], x.vel[1]) < SLOW and Dancer.off_spot(x, spot) < near)

    @staticmethod
    def off_spot(x: State, spot) -> float:
        """Distance from the spot; towards or away from the goal line counts more."""
        return hypot(x.pos[0] - spot[0], 1.7 * (x.pos[1] - spot[1]))

    def stands_alone(self, p: Plan, s: State) -> bool:
        """The next dodge must end on the wheels by itself, a tick late as well: the one after it may turn out not to be
        possible, since it needs the wheels to touch the ground in time."""
        k, a = p.presses[0]
        for late in (0, 1):
            x = self.planner.rehearse(s, Plan(p.sticks, [(k + late, a)]).controls())
            if x.wheels < 3 or x.up[2] < 0.95:
                return False
        return True

    def upright(self, p: Plan, s: State) -> bool:
        """Never far over on its side on the way."""
        c, last = p.controls(), p.presses[-1][0] if p.presses else 0
        return all(self.planner.rehearse(s, c[:k]).up[2] > LEAN for k in range(10, min(len(c), last + 48), 9))

    def vary(self, p: Plan, s: State, spot, may_dash: bool = True) -> Plan:
        r, line = self.rng, LINE if self.far == W["far"] else 0.0
        along = lambda a: (0.0 if cos(a) > 0 else pi) + r.gauss(0, line) if line else a        # nose or tail first
        sticks, presses = list(p.sticks), list(p.presses)
        x = r.random()
        if not may_dash:
            pass
        elif x < 0.45 or not presses:            # another dodge, mostly back towards the spot
            a = r.uniform(-pi, pi)
            if r.random() < 0.6:
                dx, dy = spot[0] - s.pos[0] - 0.4 * s.vel[0], spot[1] - s.pos[1] - 0.4 * s.vel[1]
                a = atan2(dx * s.right[0] + dy * s.right[1], dx * s.fwd[0] + dy * s.fwd[1]) + r.gauss(0, 0.6)
            k = r.randrange(0, LAST)
            if presses and r.random() < 0.6:   # off the rebound of the last one, the other way
                k, a = min(LAST, presses[-1][0] + r.randint(6, 18)), presses[-1][1] + pi + r.gauss(0, 0.6)
            presses = sorted([q for q in presses if abs(q[0] - k) > 4] + [(k, along(a))])
        elif x < 0.75:
            i = r.randrange(len(presses))
            k, a = presses[i]
            presses[i] = (max(0, min(LAST, k + r.randint(-3, 3))), along(a + r.gauss(0, 0.4)))
            presses.sort()
        elif x < 0.8:
            presses.pop(r.randrange(len(presses)))
        if r.random() < 0.6:
            i, n = r.randrange(AHEAD), r.randint(1, 4)
            new = (r.choice((-1.0, 0.0, 1.0, r.uniform(-1, 1))), r.choice((0.0, 0.0, r.uniform(-1, 1))), r.choice((-1.0, 0.0, 1.0, r.uniform(-1, 1))), r.uniform(-1, 1), r.choice((-1.0, 0.0, 1.0)))
            for j in range(i, min(AHEAD, i + n)):
                sticks[j] = new
        return Plan(sticks, presses)

    def judge(self, p: Plan, s: State, spot, look):
        c = p.controls()
        # always from `s` in one go: a State taken while the wheels are in contact does not carry on exactly
        v, good = 0.0, []
        for k, a in p.presses:
            x = self.planner.rehearse(s, c[:k]) if k else s
            if x.air_ticks >= MIN_AIR and not x.on_ground and not x.flipped and not x.double_jumped:
                v += W["dash"] * (1 - 0.01 * k)
                good.append((k, a))
            else:                              # would do nothing, or worse
                c[k].jump = 0                  # leave it out, its sticks too, exactly as it will be played
                c[k].pitch, c[k].yaw, c[k].roll = p.sticks[k // BLOCK][:3]
        p.presses = good
        x = self.planner.rehearse(s, c)
        if self.far == W["far"]:               # on the spot: dodges count for nothing unless it ends well
            if self.clean(x, spot, look, max(NEAR, self.off_spot(s, spot))):
                v += W["clean"]
            else:
                v = -5.0 if good else 0.0
        if x.up[2] < 0.5:
            v -= 3
        v += W["up"] * min(x.up[2], 0.97) - W["spin"] * hypot(x.ang[0], x.ang[1])
        v += W["ready"] * (x.on_ground or not x.flipped) + W["wheels"] * x.wheels
        v -= self.far * hypot(x.pos[0] + W["lead"] * x.vel[0] - spot[0], x.pos[1] + W["lead"] * x.vel[1] - spot[1])
        off = atan2(look[1] - x.pos[1], look[0] - x.pos[0]) - atan2(x.fwd[1], x.fwd[0])
        v -= W["turn"] * abs((off + pi) % (2 * pi) - pi)
        p.value = v


# The rocking rule. The rhythm: dodge forwards when the nose is higher than `hi`, backwards when it is lower than `lo`; in
# between `cut` for `n` ticks, then `push`. Tuned in the simulator (t/rk.py), as is the way into it from standing (t/en.py):
# a hop, nose up by `tilt`, a dodge (`d` 1: forwards) while still falling at height `z1`, then the pitches `p` (3 ticks a
# piece), a jump off the wheels `k2` ticks after the dodge, as they touch, and the rhythm `k3 - k2` later.
# The way in forgives little, so in every block variations of it are played through from where the car really is.
ROCK = dict(hi=0.187, lo=0.043, cut=0.624, n=5, push=1.0, kx=0.019, kv=0.004, ky=3.476, kr=1.558, yy=2.506)
ENTRIES = (dict(z1=56.5, d=1, tilt=0.50, k2=16, k3=23, th=1.0, p=(0.0, 1.0, 1.0, 1.0, 1.0, -1.0, -1.0, -1.0)),
           dict(z1=33.2, d=1, tilt=0.02, k2=4, k3=11, th=1.0, p=(0.0, 0.0, -1.0, -1.0, -1.0, 1.0, 1.0, 1.0)))
VARY = 8               # variations tried per block on the way in
OFF = ((0.4, 0.05), (-0.4, -0.05))    # a way in must also work this much higher (uu) and turning this much faster (rad/s)
ENOUGH = 5.0           # a way in worth this much is not changed any more
VARY_FROM = 48         # ticks after the hop from which they are tried
STALL = 40             # ticks without a dodge after which a round is over
SEE = 40               # ticks looked ahead in every block: if the car would go over, it comes down level instead
SEE_FIRST = 80         # ... and on the way in, when at least SEE_DODGES more must follow the first dodge
SEE_DODGES = 4


class Rocker:
    """Dashing forwards and backwards on the spot: one hop, then a dodge at every rebound, nose and tail by turns. A fixed
    rule instead of a search, so it costs next to nothing."""

    def __init__(self, planner: Planner, attitude):
        self.planner, self.attitude, self.x, self.rng = planner, attitude, State(), Random(5)
        self.stride, self.phase, self.before = 1, 0, Ctl()
        self.stop()

    def stop(self):
        self.on, self.quit = False, False
        self.way_in, self.worth = ENTRIES[0], -9.0
        self.mem = (0, -1, -1, 0, 1, 0)        # ticks since the hop, since the first dodge (-1: none yet), when the second came, ticks since the last one; its way; dodges

    def start(self):
        self.stop()
        self.on = True

    def play(self, s: State, n: int, spot, look, going: bool):
        """Play `n` ticks in the simulator. Returns the controls, the least the roof was up and the dodges made."""
        step, w = self.planner.lib.cd_world_step, self.planner.handle
        x, out, low, had = self.x, [], 1.0, self.mem[5]
        last = self.before
        step(w, s, None, x)
        for i in range(n):
            if (self.phase + i) % self.stride:                 # the game does not ask us on this tick: it goes on with the last controls
                c = Ctl.from_buffer_copy(last)
                c.jump = 3 if c.jump else 0                    # still held, not a new press
                t, k, two, since, way, dodges = self.mem
                self.mem = (t + (t > 0), k + (k >= 0), two, since + 1, way, dodges)
            else:
                c = Ctl.from_buffer_copy(self.tick(x, spot, look, going))
            last = c
            out.append(c)
            step(w, None, c, x)
            low = min(low, x.up[2])
            if low < 0.5:
                break
        return out, low, self.mem[5] - had

    def value(self, s: State, g, spot, look) -> float:
        """How well the way in `g` goes from here."""
        mem, old = self.mem, self.way_in
        self.way_in = g
        left = 100 - mem[0] if mem[1] < 0 else 0               # ticks until the first dodge, about
        _, low, n = self.play(s, SEE_FIRST + max(0, left), spot, look, True)
        self.mem, self.way_in = mem, old
        return -5.0 if low < 0.6 else n + (mem[1] >= 0) + low

    def sure(self, s: State, g, spot, look) -> float:
        """The least the way in is worth when the car is a little off from where it is thought to be."""
        v = self.value(s, g, spot, look)
        for high, spin in OFF:
            if v < SEE_DODGES:
                break
            x = State.from_buffer_copy(s)
            x.pos = F3(x.pos[0], x.pos[1], x.pos[2] + high)
            x.ang = F3(*(a + spin * b for a, b in zip(x.ang, x.right)))
            v = min(v, self.value(x, g, spot, look))
        return v

    def vary(self, g):
        r, g = self.rng, dict(g)
        for _ in range(r.randint(1, 3)):
            x = r.random()
            if x < 0.25:
                g["z1"] = min(62.0, max(26.0, g["z1"] + r.gauss(0, 3)))
            elif x < 0.4:
                g["tilt"] = min(0.5, max(-0.5, g["tilt"] + r.gauss(0, 0.08)))
            elif x < 0.65:
                d = g["k3"] - g["k2"]
                g["k2"] = max(4, min(24, g["k2"] + r.randint(-3, 3)))
                g["k3"] = g["k2"] + d
            else:
                p, i, v = list(g["p"]), r.randrange(len(g["p"])), r.choice((-1.0, 0.0, 1.0, r.uniform(-1, 1)))
                for j in range(i, min(len(p), i + r.randint(1, 4))):
                    p[j] = v
                g["p"] = tuple(p)
        return g

    def block(self, s: State, spot, look, going: bool = True) -> list[Ctl]:
        """The next block from state `s`. `going` False: no more dodges, come down level."""
        going = going and not self.quit
        coming_in = self.mem[0] >= VARY_FROM and self.mem[2] < 0
        if going and coming_in:
            self.worth = self.sure(s, self.way_in, spot, look)
            for i in range(VARY):
                if self.worth >= ENOUGH:
                    break
                g = ENTRIES[i] if i < len(ENTRIES) and self.mem[1] < 0 else self.vary(self.way_in if self.worth > 0 or i % 2 else self.rng.choice(ENTRIES))
                v = self.value(s, g, spot, look)
                if v > self.worth:
                    v = min(v, self.sure(s, g, spot, look))
                if v > self.worth:
                    self.way_in, self.worth = g, v
        mem = self.mem
        out, _, _ = self.play(s, BLOCK, spot, look, going)
        after = self.mem
        if going:
            if coming_in:
                bad = self.worth < SEE_DODGES if mem[1] < 0 <= after[1] else self.worth < 0 <= mem[1]
            else:
                self.mem = mem
                bad = self.play(s, SEE, spot, look, True)[1] < 0.6 if mem[1] >= 0 else False
                self.mem = after
            if bad:
                self.quit, self.mem = True, mem
                out, _, _ = self.play(s, BLOCK, spot, look, False)
        while len(out) < BLOCK:
            out.append(Ctl())
        return out

    def tick(self, x: State, spot, look, going: bool) -> Ctl:
        t, k, two, since, way, dodges = self.mem
        g = self.way_in
        one = lambda a: max(-1.0, min(1.0, a))
        free = x.air_ticks >= MIN_AIR and not x.on_ground and not x.flipped and not x.double_jumped
        if not going:
            c = Ctl() if x.wheels == 4 else self.level(x, look, 0.0)
        elif k < 0:                                            # hop and first dodge
            if t < BLOCK:
                c = Ctl(jump=2 * (t == 0))
            elif t > 40 and x.pos[2] < g["z1"] and x.vel[2] < 0 and free:
                c = Ctl(throttle=g["th"], pitch=-g["d"], jump=1)
                k, since, way, dodges = 0, 0, -g["d"], 1
            else:
                c = self.level(x, look, g["tilt"])
        else:
            k += 1
            since += 1
            q = ROCK
            off = (atan2(look[1] - x.pos[1], look[0] - x.pos[0]) - atan2(x.fwd[1], x.fwd[0]) + pi) % (2 * pi) - pi
            if two < 0 and k >= g["k2"]:
                c = Ctl(pitch=g["d"], jump=2)
                two, since, way = k, 0, g["d"]
            elif two < 0 or k < two + g["k3"] - g["k2"]:
                c = Ctl(throttle=g["th"], pitch=g["p"][min(len(g["p"]) - 1, k // 3)], yaw=one(2 * off), roll=one(-2 * x.right[2]))
            else:
                if k == two + g["k3"] - g["k2"]:
                    way = 1 if x.fwd[2] < 0 else -1
                ex = (spot[0] - x.pos[0]) * x.fwd[0] + (spot[1] - x.pos[1]) * x.fwd[1]
                v = x.vel[0] * x.fwd[0] + x.vel[1] * x.fwd[1]
                c = Ctl(throttle=one(q["kx"] * ex - q["kv"] * v), steer=one(q["ky"] * off * (1 if v > 0 else -1)),
                        yaw=one(q["yy"] * off), roll=one(-q["kr"] * x.right[2]))
                c.pitch = -way * q["cut"] if since <= q["n"] else way * q["push"]
                nose = x.fwd[2]
                if free and (nose > q["hi"] or nose < -q["lo"]):
                    f = 1 if nose > 0 else -1
                    c.jump, c.pitch, c.yaw, c.roll = 1, -f, 0.0, 0.0
                    since, way, dodges = 0, -f, dodges + 1
        self.mem = (t + 1, k, two, since, way, dodges)
        return c

    def level(self, x: State, look, tilt: float) -> Ctl:
        dx, dy = look[0] - x.pos[0], look[1] - x.pos[1]
        n = max(hypot(dx, dy), 1.0)
        c = self.attitude(x, (cos(tilt) * dx / n, cos(tilt) * dy / n, sin(tilt)), (0.0, 0.0, 1.0))
        c.throttle = 0.0
        return c

    def over(self) -> bool:
        """The rhythm is lost: the car has settled on its wheels."""
        return self.quit or (self.mem[3] > STALL if self.mem[1] >= 0 else self.mem[0] > 130)
