"""What to do: a goalkeeper and nothing else. All its speed comes from `pilot`.

* At home: chain dash to the better post and stand just in front of the goal line there, nose across the goal to the other
  post, so that straight ahead covers all of it. While there is no danger, dash on the spot.
* When the ball is a threat near our goal, go for it, on the ground or in the air, with any touch that clears it.
* Never go out further than REACH. Never attack.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from math import atan2, dist, hypot, pi, sin, sqrt

from pilot import Dash, Hit, Post, Strike, sharpest, wrap
from planner import Aim, State
from surface import BACK

REACH = 2500.0         # the ball is only met within this distance of the middle of our goal (uu)
OVERSHOOT = 400.0      # further out than this past REACH he goes home, unless the ball is going in
SOON = 1.3             # a ball that will be that close within this many seconds is a threat
LEAVING = 700.0        # uu/s away from our goal at which it no longer is
POST = 780.0           # the place at the post: this far from the middle (the post itself is at 893) ...
OUT = 150.0            # ... and this far out from the goal line
MIDDLE = 1             # alone, wait in the middle of the goal, as St. Peter does: 1 nose along the goal line, 2 nose to the field; 0: at a post
MID_OUT = 150.0        # there, this far out from the goal line
MID_SHIFT = 0.12       # and this share of the ball's x to its side, up to
MID_MOST = 400.0       # this far
FRONT = 1100.0         # a third goalkeeper stands this far out, in the middle
SWITCH = 0.6           # on the way home, the other post must be this much better (seconds) for a change of mind
FAR_POST = 0.3         # seconds in favour of the post away from the ball
CALM_NEAR = 2700.0     # ... nor the ball this near our goal. That is for the hop, half a second of which he can do nothing in;
KEEP_CALM = 0.6        # once he dashes his wheels touch all the time, so he goes on until these
KEEP_NEAR = 2300.0
SHOT_SPEED = 3000.0    # a quick shot (uu/s)
CALM = 1.1             # dash on the spot only when no shot can be at the goal within this many seconds
HURRY = 500.0          # uu/s of ball speed that a second of waiting is worth
LEAST = -1800.0          # what a touch must be worth (see pilot.Strike)
LATE = 0.04            # seconds before the ball is over the line at which it is too late
PLAN_FROM = 0.5        # plan the touch from this many seconds before the ball is within REACH; sooner, he leaves the ground for poor ones
IN_FRONT = 170.0       # stay this far in front of the goal line
EARLY = 0.15
FOE_FIRST = 0          # 1: a loose ball (not going in) that an opponent reaches first is not gone for, even when St. Peter would: he holds goal-side
DRIBBLE = 1            # no dashing on the spot while an opponent has the ball close in our half
DRIBBLE_NEAR = 450.0
DRIBBLE_HIGH = 300.0
DRIBBLE_HALF = 1000.0   # ball y (towards their goal) below this
SAVE_KEEP = 90.0       # going for a save, boost may be used down to this (as DashStriker V3.5); 90: kept, as before
HOME_KEEP = 90.0       # the same getting home while a shot can come
SAVE_BACK = 1500.0     # on a save he reverses to a spot behind him nearer than this (600 tested: he turns in a slow loop and concedes more)
SAVE_TOP = 250.0       # a ball above this is met later, or in the air
FLY_OVER = 200.0       # look for aerials when the ball gets this high
AIM_X = 2500.0         # clear towards the side the ball is on: this far from the middle of the field ...
AIM_Y = 5120.0         # ... at this distance from the half-way line towards the other goal
AIM_HALF = 2000.0      # within this much of it is as good
AIM_TOP = 3000.0
AIM_SPEED = 2500.0     # a clear faster than this is no better
TOUCHES = 3            # ways of going for the ball (bits): 1 boost, 2 also the handbrake, reversing, turning first and starting sooner
FOE_EDGE = 0.1         # leave a loose ball to an opponent only when he is more than this much (seconds) earlier; then get between it and the goal,
SHADOW = 900.0         # this far from the middle of the goal,
SHADOW_PART = 0.6      # but no more than this share of the way to the ball,
SHADOW_LEAST = 250.0   # and no less than this,
SHADOW_SPEED = 900.0   # at about this speed
MATE_EDGE = 0.5        # a team-mate this much earlier (seconds) gets the ball, unless it is going in
LOW_BOOST = 40.0       # with less than this, fetch a big pad when there is no danger
EMPTY = 25.0           # with less than this he takes more risk for it: the ball only has to be PAD_EMPTY from our goal
PAD_EMPTY = 4200.0
TOP_UP = 45.0          # with less than this, take the small pads this near the goal, if nothing can happen for a moment
TOP_REACH = 2000.0
TOP_FROM = 2600.0       # ... and only from this near our goal: on the way home it is not worth stopping
QUIET = 2.0            # a detour for boost needs this many seconds without a possible shot,
QUIET_NEAR = 5000.0    # nor the ball this near our goal in them,
QUIET_SPEED = 500.0    # nor the ball coming our way faster than this,
QUIET_HALF = 1000.0    # nor more than this far into our half
TOP_NEAR = 3600.0
PAD_NEAR = 3400.0      # only pads this close to our goal: the two in the corners
PAD_BRAKE = 1300.0     # this far from the pad he starts to brake for it
PAD_SAFE = 5500.0      # and only with the ball at least this far from it
# ---- from St. Peter, the goalkeeper of the Kamael family by Impossibum (RLBotPack); 0 switches each one off ----
PETER_TIMING = 1       # go for the ball, and break off, exactly when St. Peter does: when the ball, or the first point where he could meet
                       # it, is within PETER_RANGE of our goal, no matter who is nearer and whether it is going in
PETER_RANGE = 2000.0
PETER_GOAL = 5200.0    # he measures from here
PETER_TOP = 620.0      # the highest ball he meets: a double jump
MEET = 0.0             # a loose ball is only met this near our goal; further out he stays between it and the goal
POST_WAY = 0.0         # when the ball is met nearer to our goal than he is by this much, he first goes back by way of the nearest post
PAD_HALF = 0           # fetch boost whenever the ball is, and stays for PAD_AHEAD seconds, in the other half
PAD_AHEAD = 1.5
KICK = 2               # kickoffs without an attacker in the team. 0: stay home; 1: drive at the ball as St. Peter does (worse: too late); 2: speedflip and
                       # dash at it like DashStriker
KICK_SIDE = -4000.0    # from the spots just off the middle, send it this far to the side of their goal's middle
KICK_WITHIN = 0.6      # dash until this many seconds before the touch
FIFTY = 1              # flip into the ball when the opponent is there first, or not later than this
FIFTY_EDGE = 0.1
FIFTY_HOLD = 9         # decisions (four ticks each) after his touch for which we go on
COVER_MOST = 3000.0    # further out than this from our goal: not into the line of the shot but dash home
KICK_BURN = 1          # use up the boost on the way
KICK_HURRY = 3000.0    # being first counts for more than a solid hit
KICK_MID = 0           # wait for the kickoff in the middle of the goal, nose to the ball, rather than at a post
KICK_LINE = 0.0        # or: wait at the post, and step into the line of the first shot this many seconds before the opponent's kickoff touch;
                       # stay in the line until the ball is no danger any more
# ---- not caught on the way home ----
COVER = 4500.0         # with the ball this near our goal and a shot possible, he does not go to a post from out of place: first into the line of the shot,
COVER_OUT = 450.0      # this far from the middle of the goal
COVER_FROM = 450.0     # out of place: this far from the post
# ---- challenges ----
OVERHEAD = 250.0       # an opponent who has the ball higher than this (on a wall, in the air) is not run at: hold between the ball and the goal
AT_BALL = 450.0        # an opponent this near the ball has it
HOLD = 300.0           # hold this far from the middle of the goal
HOLD_NEAR = 3500.0     # and only with the ball this near our goal; further away, the post is the better place
OVER_LINE = 85.0       # the whole ball has to be over the line: its middle this far behind it
SHOT_IN = 9.0          # but a ball that is in the goal sooner than this is a shot: go for it

@dataclass
class Car:
    pos: tuple
    vel: tuple
    fwd: tuple
    boost: float
    index: int
    alive: bool = True
    keeper: bool = False                       # another DashSave


@dataclass
class World:
    me: State
    index: int
    side: int                                  # +1 when we attack towards +y
    mates: list[Car] = field(default_factory=list)      # without me
    foes: list[Car] = field(default_factory=list)
    ball: list = field(default_factory=list)   # (seconds from now, position, velocity), in order of time
    pads: list = field(default_factory=list)   # big pads: (x, y, seconds until ready)
    small: list = field(default_factory=list)  # small pads that are there now: (x, y)
    kickoff: bool = False
    ball_now: tuple | None = None              # position, velocity and spin


def travel(car, p) -> float:
    """Seconds for a car to get to a point on the floor; fitted to timed runs in the simulator."""
    d = hypot(p[0] - car.pos[0], p[1] - car.pos[1])
    v = hypot(car.vel[0], car.vel[1])
    head = atan2(car.vel[1], car.vel[0]) if v > 500 else atan2(car.fwd[1], car.fwd[0])
    turn = abs(wrap(atan2(p[1] - car.pos[1], p[0] - car.pos[0]) - head))
    if d < 2000:                                                                      # on the wheels, see pilot.Hit
        t = d / max(1300.0, v) + 0.35 * max(0.0, 1 - v / 1300) + 0.3 * turn
    else:
        t = d / 2200 + 1.1 * max(0.0, 1 - v / 2200) + 0.2 * turn
    if d < 3000 and 2 * sin(min(turn, pi / 2)) / max(d, 1.0) > 1.1 * sharpest(v):     # inside the turning circle
        t += v / 1000 * min(1.0, turn)
    if car.pos[2] > 120:                                                              # still has to come down
        t += 0.5 * sqrt(2 * (car.pos[2] - 17) / 650)
    return t


class Brain:
    def __init__(self):
        self.post = 0                          # which post he is at: the sign of its x
        self.pad = None
        self.kick_x, self.duel = 0.0, 0
        self.alert = False                     # in the line of the shot since the kickoff
        self.last = ""                         # what he is doing, for the log and tests

    def decide(self, w: World):
        me = Car(tuple(w.me.pos), tuple(w.me.vel), tuple(w.me.fwd), w.me.boost, w.index, keeper=True)
        home = self.home(me, w)
        if w.kickoff or not w.ball:
            if KICK == 2 and w.kickoff and w.ball_now and w.ball and all(m.keeper for m in w.mates) and self.kicks_off(me, w):
                self.last = "kickoff"
                p = w.ball[0][1]
                if hypot(me.vel[0], me.vel[1]) < 200:         # from the spots just off the middle, past the opponent
                    self.kick_x = KICK_SIDE * (1 if me.pos[0] > 0 else -1) if 100 < abs(me.pos[0]) < 500 else 0.0
                self.duel, self.kicked = FIFTY_HOLD, w.side
                return Dash([p, (p[0], p[1] + w.side * 800, 93), (p[0], p[1] + w.side * 1600, 93)], 60, burn=bool(KICK_BURN), fifty=self.fifty(me, w), flip=w.side,
                            strike=Strike(w.ball_now, Aim(self.kick_x, w.side * BACK, 620.0, 480.0, 2600.0, KICK_HURRY, 0.0, 0, 0), -1e5, within=KICK_WITHIN))
            if KICK == 1 and w.kickoff and w.ball_now and not w.mates:
                self.last = "kickoff"
                p = w.ball_now[:3]
                spot = (p[0], p[1] - w.side * 60, 17)
                return Hit(spot, spot, None, [spot, p, p], look=p, strike=Strike(w.ball_now, self.aim(p, w, False), LEAST))
            self.alert = bool(KICK_LINE and w.kickoff and w.ball and w.ball_now and not any(m.keeper for m in w.mates) and self.touch_in(w) < KICK_LINE)
            if self.alert:
                return self.in_line(me, w)
            if KICK_MID and w.kickoff and not any(m.keeper for m in w.mates):
                home = (0.0, -w.side * (BACK - OUT), 17), (0.0, float(w.side))
            return self.stay(me, w, home)
        if self.duel > 0:                                      # he was first: the ball comes at us, see it through
            self.duel -= 1
            p = w.ball[0][1]
            if hypot(p[0] - me.pos[0], p[1] - me.pos[1]) < 900 and (p[1] - me.pos[1]) * w.side > 0:
                self.last = "kickoff"
                return Dash([p, (p[0], p[1] + w.side * 800, 93), (p[0], p[1] + w.side * 1600, 93)], 60, burn=bool(KICK_BURN), fifty=self.fifty(me, w), flip=w.side)
            self.duel = 0
        if self.alert and (self.calm(w) or w.ball[0][2][1] * w.side > LEAVING):
            self.alert = False
        return (self.threat(me, w) or (self.in_line(me, w) if self.alert else None) or
                self.refill(me, w) or self.cover(me, w, home) or self.stay(me, w, home))

    def fifty(self, me: Car, w: World) -> float | None:
        """Kickoff: None when we are at the ball first, else the seconds until it is on us."""
        if not FIFTY:
            return None
        p = w.ball_now
        gap, speed = hypot(p[0] - me.pos[0], p[1] - me.pos[1]) - 190, hypot(me.vel[0], me.vel[1])
        if not w.kickoff:
            n = max(gap + 190, 1.0)
            closing = ((me.vel[0] - p[3]) * (p[0] - me.pos[0]) + (me.vel[1] - p[4]) * (p[1] - me.pos[1])) / n
            return max(0.0, gap) / max(closing, 500.0)
        foe = min((max(0.0, hypot(f.pos[0] - p[0], f.pos[1] - p[1]) - 190) / max(hypot(*f.vel[:2]), 500.0) for f in w.foes if f.alive), default=9.0)
        mine = max(0.0, gap) / max(speed, 500.0)
        if mine < foe - FIFTY_EDGE or foe > 1.0:
            return None
        return min(mine, foe + max(0.0, gap - foe * speed) / (3000.0 + speed))

    def kicks_off(self, me: Car, w: World) -> bool:
        """Of several goalkeepers the nearest to the ball goes."""
        far = lambda c: (round(hypot(c.pos[0], c.pos[1]), -1), c.index)
        return all(far(me) <= far(m) for m in w.mates)

    def quiet(self, w: World) -> bool:
        """Safe for a detour to boost: no shot can come for a while, and the ball is not on its way to our half."""
        return (self.calm(w, QUIET, QUIET_NEAR) and w.ball[0][2][1] * w.side > -QUIET_SPEED and
                all(p[1] * w.side > -QUIET_HALF for t, p, _ in w.ball if t < QUIET))

    def touch_in(self, w: World) -> float:
        """Seconds until an opponent can touch the ball lying on the kickoff spot."""
        p = w.ball_now
        return min((max(0.0, dist(f.pos[:2], p[:2]) - 170) / max(hypot(*f.vel[:2]) + 200, 600.0) for f in w.foes if f.alive), default=9.0)

    def in_line(self, me: Car, w: World):
        order = self.shadow(me, w, COVER_OUT)
        self.last = "cover"
        return order

    def cover(self, me: Car, w: World, home):
        """Caught between two places with a shot about to come: the line of the shot is nearer and better than a post."""
        line = -w.side * BACK
        p = w.ball[0][1]
        if (not COVER or hypot(me.pos[0], me.pos[1] - line) > COVER_MOST or hypot(p[0], p[1] - line) > COVER or self.last == "post" or
                dist(me.pos[:2], home[0][:2]) < COVER_FROM or self.calm(w)):
            return None
        return self.in_line(me, w)

    # ---- at home ----
    def home(self, me: Car, w: World) -> tuple:
        """The place at one of the posts and the way the nose points. He stays with the post he has while he is there or the
        other is no better; two goalkeepers take one each, and a third stands in front."""
        line = -w.side * (BACK - OUT)
        team = sorted([me.index] + [m.index for m in w.mates if m.keeper])
        n = team.index(me.index)
        if n > 1:
            return (0.0, -w.side * (BACK - FRONT), 17), (0.0, float(w.side))
        if len(team) > 1:
            self.post = 1 if n else -1
        else:
            cost = {p: self.cost(me, w, p, line) for p in (1, -1)}
            if not self.post or (self.last != "post" and cost[-self.post] < cost[self.post] - SWITCH):
                self.post = min(cost, key=cost.get)
        if MIDDLE and len(team) == 1:
            x = max(-MID_MOST, min(MID_MOST, MID_SHIFT * w.ball[0][1][0])) if w.ball else 0.0
            return (x, -w.side * (BACK - MID_OUT), 17), (0.0, float(w.side)) if MIDDLE == 2 else (-float(self.post), 0.0)
        return (self.post * POST, line, 17), (-float(self.post), 0.0)

    def cost(self, me: Car, w: World, post: int, line: float) -> float:
        """Seconds until he stands at this post facing the other one."""
        x, y = post * POST - me.pos[0], line - me.pos[1]
        turn = abs(wrap(atan2(y, x) - atan2(0.0, -post))) if hypot(x, y) > 300 else 0.0
        ball = w.ball[0][1][0] if w.ball else 0.0
        return travel(me, (post * POST, line)) + 0.35 * turn + (FAR_POST if ball * post > 300 else 0.0)

    def stay(self, me: Car, w: World, home):
        spot, nose = home
        d = hypot(spot[0] - me.pos[0], spot[1] - me.pos[1])
        self.last = "post" if d < (500 if self.last == "post" else 200) else "home"
        calm = self.calm(w)
        return Post(spot, nose, calm, keep=self.calm(w, KEEP_CALM, KEEP_NEAR), burn_to=None if calm else HOME_KEEP)

    def calm(self, w: World, seconds: float = 0.0, near: float = 0.0) -> bool:
        """Nobody can have the ball at our goal soon."""
        if w.kickoff or not w.ball:
            return False
        line, seconds, near = -w.side * BACK, seconds or CALM, near or CALM_NEAR
        if any(hypot(p[0], p[1] - line) < near for t, p, _ in w.ball if t < seconds + 0.3):
            return False
        if DRIBBLE:                         # an opponent with the ball at his feet in our half: be on the wheels, ready
            b = w.ball[0][1]
            if b[1] * w.side < DRIBBLE_HALF and b[2] < DRIBBLE_HIGH and any(f.alive and hypot(b[0] - f.pos[0], b[1] - f.pos[1]) < DRIBBLE_NEAR for f in w.foes):
                return False
        soonest = 9.0
        for t, p, _ in w.ball[::3]:
            if t > seconds:
                break
            shot = t + hypot(p[0], p[1] - line) / SHOT_SPEED
            if any(f.alive and hypot(p[0] - f.pos[0], p[1] - f.pos[1]) - 200 < 2300 * t for f in w.foes):
                soonest = min(soonest, shot)
        return soonest > seconds

    # ---- the ball ----
    def threat(self, me: Car, w: World):
        """Go for the ball when it is heading into our goal, or is loose close to it."""
        line = -w.side * BACK
        goes_in = next((t for t, p, _ in w.ball if p[1] * w.side < -BACK - OVER_LINE), None)
        near = [(t, p) for t, p, _ in w.ball if hypot(p[0], p[1] - line) < REACH and (goes_in is None or t < goes_in)]
        if OVERHEAD and (goes_in is None or goes_in > SHOT_IN) and self.held_high(w, line):
            return self.shadow(me, w, HOLD)
        if not near or (PETER_TIMING and not self.peter_goes(me, w)):
            return None
        t0 = near[0][0]
        if goes_in is None and not PETER_TIMING:
            v = w.ball[0][2]
            away = hypot(me.pos[0], me.pos[1] - line) > REACH + OVERSHOOT
            if t0 > SOON or away or (v[1] * w.side > LEAVING and t0 < 0.2):
                return None
        best = lambda c: min((max(0.0, travel(c, (*p[:2], 17)) - t) + 0.1 * t, t, p) for t, p in near if p[2] < SAVE_TOP or p is near[-1][1])
        mine = best(me)
        for m in w.mates:
            if m.alive and (m.keeper or goes_in is None) and best(m)[0] + (0.02 * (m.index - me.index) if m.keeper else MATE_EDGE) < mine[0]:
                return None
        if (not PETER_TIMING or FOE_FIRST) and goes_in is None and any(f.alive and best(f)[0] + FOE_EDGE < mine[0] for f in w.foes):
            return self.shadow(me, w)
        if MEET and goes_in is None and hypot(mine[2][0], mine[2][1] - line) > MEET:
            return self.shadow(me, w)
        if POST_WAY and goes_in is None and hypot(me.pos[0], me.pos[1] - line) > hypot(mine[2][0], mine[2][1] - line) + POST_WAY:
            x = POST if me.pos[0] > 0 else -POST
            post = (x, line + w.side * OUT, 17)
            if hypot(x - me.pos[0], post[1] - me.pos[1]) > 300:
                self.last = "back"
                return Hit(post, post, None, [post, mine[2], mine[2]], look=w.ball[0][1])
        self.last = "save" if goes_in is not None else "clear"
        _, t, p = mine
        # a loose ball: only until it rolls out of reach again
        until = goes_in if goes_in is not None else next((b[0] for b in w.ball if b[0] > t0 and hypot(b[1][0], b[1][1] - line) > REACH), 9.0)
        fly = any(q[2] > FLY_OVER for s, q in near)
        strike = None
        if w.ball_now and t0 < PLAN_FROM:
            strike = Strike(w.ball_now, self.aim(p, w, fly), LEAST, after=t0 - 0.1, before=until - LATE,
                            path=[(a, b) for a, b in near if a < t0 + 2.5] if goes_in is not None else [])
        y = p[1] - w.side * 60
        spot = (p[0], y if y * w.side > IN_FRONT - BACK else w.side * (IN_FRONT - BACK), 17)
        early = t - travel(me, spot) > EARLY                    # then be there on time, not sooner
        return Hit(spot, spot, t if early else None, [spot, p, p], look=w.ball[0][1], strike=strike, back=SAVE_BACK, keep=SAVE_KEEP)

    def peter_goes(self, me: Car, w: World) -> bool:
        """St. Peter's rule (Goalie.update). His first meeting point comes from a straight run at the ball with all the boost there is."""
        y = -w.side * PETER_GOAL
        p = w.ball[0][1]
        if hypot(p[0], p[1] - y) < PETER_RANGE:
            return True
        v, run, boost, last = sqrt(sum(c * c for c in me.vel)), 130.0, me.boost, 0.0
        down = 0.5 * sqrt(2 * (me.pos[2] - 17) / 650) if me.pos[2] > 60 else 0.0
        for t, p, _ in w.ball:
            dt, last = t - last, t
            if t > down:
                a = max(0.0, 1600 - v * 1.03) if v < 1400 else 0.0
                if boost > 0:
                    a += 992
                    boost -= 33.3 * dt
                v = min(2300.0, v + a * dt)
                run += v * dt
            if p[2] < PETER_TOP and hypot(p[0] - me.pos[0], p[1] - me.pos[1]) < run:
                break
        return hypot(p[0], p[1] - y) < PETER_RANGE

    def held_high(self, w: World, line: float) -> bool:
        """An opponent has the ball on a wall or in the air. Under it there is nothing to win: he boots it over us."""
        p = w.ball[0][1]
        return p[2] > OVERHEAD and hypot(p[0], p[1] - line) < HOLD_NEAR and any(f.alive and dist(f.pos, p) < AT_BALL for f in w.foes)

    def shadow(self, me: Car, w: World, most: float = 0.0):
        """An opponent gets there first: be on the line from the ball to the middle of the goal, close to it."""
        x, y, _ = w.ball[0][1]
        line = -w.side * BACK
        n = max(hypot(x, y - line), 1.0)
        out = max(SHADOW_LEAST, min(most or SHADOW, SHADOW_PART * n))
        spot = (x / n * out, line + w.side * max(IN_FRONT, abs(y - line) / n * out), 17)
        self.last = "shadow"
        d = hypot(spot[0] - me.pos[0], spot[1] - me.pos[1])
        if d < 150:
            x, y = w.ball[0][1][0] - spot[0], w.ball[0][1][1] - spot[1]
            n = max(hypot(x, y), 1.0)
            return Post(spot, (x / n, y / n), False)            # on the wheels, facing the ball: a shot may come any moment
        return Hit(spot, spot, d / SHADOW_SPEED, [spot, w.ball[0][1], w.ball[0][1]], look=w.ball[0][1])

    def aim(self, p, w: World, fly: bool) -> Aim:
        """Away from the middle, where the next shot would come from: to the side the ball is on already."""
        return Aim(AIM_X if p[0] > 0 else -AIM_X, w.side * AIM_Y, AIM_HALF, AIM_TOP, AIM_SPEED, HURRY, 0.0, TOUCHES, int(fly))

    def refill(self, me: Car, w: World):
        line = -w.side * BACK
        p = w.ball[0][1]
        safe = (all(q[1] * w.side > 0 for t, q, _ in w.ball if t < PAD_AHEAD) if PAD_HALF else
                min(hypot(q[0], q[1] - line) for _, q, _ in w.ball) > (PAD_EMPTY if me.boost < EMPTY and self.quiet(w) else PAD_SAFE))
        if me.boost < TOP_UP and not self.pad and self.quiet(w) and hypot(me.pos[0], me.pos[1] - line) < TOP_FROM:     # the small ones in front of the goal, on the way
            near = [(travel(me, q), q) for q in w.small if hypot(q[0], q[1] - line) < TOP_REACH]
            if near:
                self.last, q = "top up", min(near)[1]
                return Dash([(*q, 17), (0.0, line, 17), p], 60)
        if not safe or me.boost > (90 if self.pad else LOW_BOOST):
            self.pad = None
            return None
        best = None
        for x, y, wait in w.pads:
            t = travel(me, (x, y))
            if hypot(x, y - line) < PAD_NEAR and wait < t + 0.2 and (best is None or t < best[0]):
                best = t, (x, y)
        self.pad = best[1] if best else None
        if not best:
            return None
        self.last = "boost"
        x, y = self.pad[0] - me.pos[0], self.pad[1] - me.pos[1]
        d = hypot(x, y)
        if d < PAD_BRAKE and me.pos[2] < 200:                   # it is in the corner: do not run up the wall
            return Post((*self.pad, 17), (x / max(d, 1.0), y / max(d, 1.0)), False)
        home = (self.post * POST, -w.side * (BACK - OUT), 17)
        return Dash([(*self.pad, 17), home, p], 150)
