"""DashSave: an RLBot v5 goalkeeper that gets around by chain dashing.

Every 4 game ticks a background thread plans the 4 ticks after the ones already queued, so the
search never holds up the controls.

flight<n>.csv next to this file records the last matches, with the ball (see recorder.py).
"""
from __future__ import annotations

import os
from collections import deque
from concurrent.futures import Future, ThreadPoolExecutor, TimeoutError
from math import cos, hypot, sin

from rlbot import flat
from rlbot.managers import Bot

from brain import Brain, Car, World
from pilot import Pilot, guard
from planner import BLOCK, F2, F3, Ctl, Planner, State
from recorder import Recorder

# A plan must be ready within 4 ticks (33 ms). It takes about 5 ms on a fast computer; the time limit is for slow or busy ones.
THREADS = int(os.environ.get("CHAINDASH_THREADS", 1))
MICROS = int(os.environ.get("CHAINDASH_MICROS", 14_000))
OPTIONS = int(os.environ.get("CHAINDASH_OPTIONS", 130))      # stick sequences tried per plan
AGENT = "Vermatten/Zolfy/Goalie"
BIG_PAD_SECONDS = 10.0
LOOK_EVERY = 5                              # take every n-th slice of the ball prediction
DODGE_WINDOW = 1.25


def key(c) -> tuple:
    return tuple(round(float(v), 2) for v in (c.throttle, c.steer, c.pitch, c.yaw, c.roll)) + (bool(c.jump), bool(c.boost), bool(c.handbrake))


def vec(v) -> tuple:
    return v.x, v.y, v.z


class DashSave(Bot):
    def initialize(self):
        self.big = [i for i, p in enumerate(self.field_info.boost_pads) if p.is_full_boost]
        self.pad_at = [vec(self.field_info.boost_pads[i].location) for i in self.big]
        self.small = [(i, vec(p.location)) for i, p in enumerate(self.field_info.boost_pads) if not p.is_full_boost]
        self.side = 1 if self.team == 0 else -1
        self.brain = Brain()
        self.pilot = Pilot(Planner(THREADS), evals=OPTIONS, micros=MICROS)
        self.recorder = Recorder(self.index)
        self.aim = (0.0, 0.0)
        self.contacts = Planner(1, known=False)
        self.state_is_clear = False
        self.worker = ThreadPoolExecutor(1)
        self.frame = -1
        self.pace = 1.0                     # ticks between two packets, on average
        self.lag = 0                        # extra ticks between sending a control and the car using it
        self.votes = [0.0] * 4
        self.late = 0                       # ticks that had no planned control ready
        self.options = 0
        self.restart()
        self.ticks = 0
        self.logger.info("planning with %d options", OPTIONS)

    def retire(self):
        if hasattr(self, "worker"):
            self.worker.shutdown(wait=True, cancel_futures=True)
            self.logger.info("%d of %d ticks had no plan ready in time", self.late, self.ticks)
        if hasattr(self, "recorder"):
            self.recorder.close()

    def restart(self):
        self.queue: list[Ctl] = [Ctl(throttle=1.0) for _ in range(BLOCK)]
        self.sent: deque[Ctl] = deque(maxlen=8)
        self.keys: deque[tuple] = deque(maxlen=8)    # key() of each of them, for measure_lag
        self.plan: Future | None = None
        self.owed = 0                       # ticks already played of a plan that is still being made
        self.air_ticks = 0
        self.slide = 0.0
        self.jump_ticks = 0
        self.was_dodging = False
        self.since_dodge = 999              # ticks since the last dodge press
        self.dodge_dir = (1.0, 0.0)

    # ---- reading the game ----
    def read(self, me: flat.PlayerInfo, ticks: int) -> State:
        p, r, s = me.physics, me.physics.rotation, State()
        cp, sp, cy, sy, cr, sr = cos(r.pitch), sin(r.pitch), cos(r.yaw), sin(r.yaw), cos(r.roll), sin(r.roll)
        s.pos = F3(p.location.x, p.location.y, p.location.z)
        s.vel = F3(p.velocity.x, p.velocity.y, p.velocity.z)
        s.ang = F3(p.angular_velocity.x, p.angular_velocity.y, p.angular_velocity.z)
        s.fwd = F3(cp * cy, cp * sy, sp)
        s.right = F3(cy * sp * sr - cr * sy, sy * sp * sr + cr * cy, -cp * sr)
        s.up = F3(-cr * cy * sp - sr * sy, -cr * sy * sp + sr * cy, cp * cr)
        s.boost = me.boost
        s.jumping = int(me.air_state == flat.AirState.Jumping)
        s.flipping = int(me.air_state == flat.AirState.Dodging)
        s.jumped, s.double_jumped, s.flipped = int(me.has_jumped), int(me.has_double_jumped), int(me.has_dodged)
        s.flip_time = me.dodge_elapsed + 1 / 120 if me.has_dodged else 0.0      # the game counts from 0 on the first tick of a dodge, the planner from 1
        if me.has_jumped and not s.jumping:
            s.since_jump = min(DODGE_WINDOW, max(0.0, DODGE_WINDOW - me.dodge_timeout)) if me.dodge_timeout >= 0 else DODGE_WINDOW + 0.1
        s.on_ground = int(self.grounded(me, s))

        self.air_ticks = min(self.air_ticks, 0) - ticks if s.on_ground else max(self.air_ticks, 0) + ticks
        s.air_ticks = self.air_ticks
        # a button still held is not a new press
        s.held = self.sent[-1 - self.lag].jump if len(self.sent) > self.lag else 0
        self.jump_ticks = self.jump_ticks + ticks if s.jumping else 30 if s.jumped else 0
        s.jump_ticks = self.jump_ticks
        # the handbrake fades in over 0.2 s and out over 0.5 s
        used = self.sent[-1 - self.lag].handbrake if len(self.sent) > self.lag else 0
        self.slide = max(0.0, min(1.0, self.slide + ticks / 120 * (5.0 if used else -2.0)))
        s.handbrake = self.slide
        # a dodge goes where the sticks pointed on the tick of the press
        if s.flipping and not self.was_dodging:
            press = next((c for c in reversed(self.sent) if c.jump), None)
            if press is not None and (n := hypot(press.pitch, press.yaw + press.roll)) > 0.01:
                self.dodge_dir = (-press.pitch / n, (press.yaw + press.roll) / n)
        self.was_dodging = bool(s.flipping)
        s.flip_dir = F2(*self.dodge_dir)
        return s

    def grounded(self, me: flat.PlayerInfo, s: State) -> bool:
        """In a chain the car lands while the last dodge still turns it. It is not documented whether the game then
        reports OnGround or Dodging, so until OnGround has been seen that soon after a dodge, work it out."""
        if me.air_state == flat.AirState.OnGround:
            if 5 < self.since_dodge < 60:
                self.state_is_clear = True
            return True
        if self.state_is_clear or me.air_state != flat.AirState.Dodging or me.has_dodged:
            return False
        return self.contacts.grounded(s)

    def measure_lag(self, me: flat.PlayerInfo):
        """The game reports the controls it last used; find which of ours they are."""
        if len(self.sent) < 5:
            return
        recent = list(self.keys)[-5:]
        if len(set(recent)) < 3:
            return
        used = key(me.last_input)
        for lag in range(4):
            self.votes[lag] = 0.99 * self.votes[lag] + (recent[-1 - lag] == used)
        best = max(range(4), key=lambda i: self.votes[i])
        if best != self.lag and self.votes[best] > 1.5 * self.votes[self.lag] + 5:
            self.logger.info("controls arrive %d ticks late; planning for that", best)
            self.lag = best

    def look(self, now: State, packet: flat.GamePacket) -> World:
        w = World(now, self.index, self.side, kickoff=packet.match_info.match_phase == flat.MatchPhase.Kickoff)
        for i, p in enumerate(packet.players):
            if i == self.index:
                continue
            r = p.physics.rotation
            car = Car(vec(p.physics.location), vec(p.physics.velocity), (cos(r.yaw) * cos(r.pitch), sin(r.yaw) * cos(r.pitch), sin(r.pitch)),
                      p.boost, i, p.demolished_timeout < 0, p.name.startswith("DashSave"))
            (w.mates if p.team == self.team else w.foes).append(car)
        t0 = packet.match_info.seconds_elapsed
        for b in self.ball_prediction.slices[::LOOK_EVERY]:
            if b.game_seconds >= t0:
                w.ball.append((b.game_seconds - t0, vec(b.physics.location), vec(b.physics.velocity)))
        if packet.balls:
            b = packet.balls[0].physics
            w.ball_now = (*vec(b.location), *vec(b.velocity), *vec(b.angular_velocity))
        if not w.ball and packet.balls:
            b = packet.balls[0].physics
            w.ball.append((0.0, vec(b.location), vec(b.velocity)))
        for i, (x, y, _) in zip(self.big, self.pad_at):
            pad = packet.boost_pads[i]
            w.pads.append((x, y, 0.0 if pad.is_active else max(0.0, BIG_PAD_SECONDS - pad.timer)))
        w.small = [(x, y) for i, (x, y, _) in self.small if packet.boost_pads[i].is_active]
        return w

    # ---- playing ----
    def make_plan(self, world: World, pending: list[Ctl]) -> list[Ctl]:
        pilot = self.pilot
        pilot.queue = pending
        n = len(pending)
        order = self.brain.decide(world)
        at = getattr(order, "points", None) or [order.spot]
        self.aim = at[0][:2]
        pilot.think(world.me, order)
        return pilot.queue[n:]

    def collect(self, wait: float = 0.0):
        if self.plan is None:
            return
        try:
            new = self.plan.result(timeout=wait)
        except TimeoutError:
            return
        self.plan = None
        self.options = self.pilot.tried
        # on a busy computer plans come too late: give them less time at once, and more again bit by bit
        if self.pilot.micros:
            self.pilot.micros = int(max(MICROS * 0.4, self.pilot.micros * 0.8) if self.owed else min(MICROS, self.pilot.micros * 1.01 + 1))
        self.queue += new[self.owed:]
        self.owed = 0

    def get_output(self, packet: flat.GamePacket) -> flat.ControllerState:
        phase, me, frame = packet.match_info.match_phase, packet.players[self.index], packet.match_info.frame_num
        playing = phase in (flat.MatchPhase.Active, flat.MatchPhase.Kickoff) and me.demolished_timeout < 0
        ticks = frame - self.frame
        self.frame = frame
        if not playing or ticks < 0 or ticks > 30:
            if self.plan is not None:
                self.plan.result()          # let it finish: the planner is not reentrant
            self.restart()
            self.pilot.reset()
            self.recorder.flush()
            return flat.ControllerState()
        if ticks == 0:
            return self.output(self.sent[-1]) if self.sent else flat.ControllerState()

        self.collect()
        if self.sent:
            skipped = self.queue[1:ticks]
            del self.queue[:ticks]
            self.sent.extend([self.sent[-1]] * (ticks - 1))      # the game kept using the last one
            self.keys.extend([self.keys[-1]] * (ticks - 1))
            # a press that fell into a skipped frame is better late than never
            press = next((c for c in skipped if c.jump), None)
            if press is not None and self.queue and not any(c.jump for c in self.queue[:2]):
                self.queue[0] = press
            self.measure_lag(me)
        self.since_dodge += ticks
        self.ticks += 1
        self.pace += 0.05 * (min(ticks, 4) - self.pace)
        now = self.read(me, ticks)

        if not self.queue and self.plan is not None:
            self.collect(0.003)
        if self.plan is None and len(self.queue) <= BLOCK:
            pending = list(self.sent)[len(self.sent) - self.lag:] if self.lag else []
            world = self.look(now, packet)
            self.pilot.stride = max(1, round(self.pace))
            self.pilot.phase = len(self.queue)
            self.plan = self.worker.submit(self.make_plan, world, pending + self.queue)

        if self.queue:
            c = guard(self.queue[0], now, self.lag)
        else:
            self.late += 1
            self.owed += 1
            # keep doing the same: letting go of the sticks in the middle of a dodge tips the car over
            c = Ctl.from_buffer_copy(self.sent[-1]) if self.sent else Ctl(throttle=1.0)
            c.jump = 0
        self.sent.append(c)
        self.keys.append(key(c))
        if c.jump == 1:
            self.since_dodge = 0
        self.recorder.write(frame, ticks, me, self.air_ticks, self.lag, c, self.queue[0].jump if self.queue else -1, len(self.queue), self.late,
                            self.brain.last, self.aim, packet.balls[0].physics if packet.balls else None)
        return self.output(c)

    @staticmethod
    def output(c: Ctl) -> flat.ControllerState:
        return flat.ControllerState(throttle=c.throttle, steer=c.steer, pitch=c.pitch, yaw=c.yaw, roll=c.roll,
                                    jump=bool(c.jump), boost=bool(c.boost), handbrake=bool(c.handbrake))


if __name__ == "__main__":
    DashSave(AGENT).run(wants_match_communications=False)
