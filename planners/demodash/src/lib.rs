//! Chain-dash planner. Hand-written moves, checked against RocketSim; nothing here is learned.
//!
//! The game counts a car with two wheels or fewer touching as airborne, so a jump press is a dodge.
//! A dodge towards the ground puts a third wheel down, which refunds the dodge. This planner strings
//! those together: a plan is SEGS blocks of BLOCK ticks, each block holding one stick position and
//! optionally one dodge. It keeps the last plan, tries thousands of edits to it on every core it is
//! given, and returns the best. The caller executes one block, then asks again.
use rocketsim::*;
use std::ffi::{CStr, c_char};
use std::time::{Duration, Instant};

mod arena; // a full match to test bots in

const BLOCK: usize = 4;
const SEGS: usize = 10;
 const MAX_SPEED: f32 = 2300.0;
/// On the tick a car leaves the ground a jump press may still count as a jump, which ends a chain.
const SAFE_AIR: i32 = 2;

#[repr(C)]
#[derive(Clone, Copy)]
pub struct Ctl { pub throttle: f32, pub steer: f32, pub pitch: f32, pub yaw: f32, pub roll: f32, pub jump: i32, pub boost: i32, pub handbrake: i32 }

impl Ctl {
    fn controls(&self) -> CarControls { CarControls { throttle: self.throttle, steer: self.steer, pitch: self.pitch, yaw: self.yaw, roll: self.roll, jump: self.jump != 0, boost: self.boost != 0, handbrake: self.handbrake != 0 } }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct State {
    pub pos: [f32; 3], pub vel: [f32; 3], pub fwd: [f32; 3], pub right: [f32; 3], pub up: [f32; 3], pub ang: [f32; 3],
    pub boost: f32, pub flip_time: f32, pub flip_dir: [f32; 2], pub since_jump: f32, pub handbrake: f32,
    pub on_ground: i32, pub jumping: i32, pub jumped: i32, pub double_jumped: i32, pub flipped: i32, pub flipping: i32, pub wheels: i32,
    /// ticks in a row with fewer than three wheels down; negative: ticks in a row with three or more
    pub air_ticks: i32,
    /// was jump pressed on the last tick, and for how many ticks has the current jump run
    pub held: i32, pub jump_ticks: i32,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct Weights { pub dash: f32, pub height: f32, pub ready: f32, pub nose: f32, pub up: f32, pub turn: f32, pub pad: f32, pub drift: f32, pub min_gap: f32, pub keep: f32, pub aim: f32, pub radius: f32, pub hop: f32, pub slip: f32, pub ram: f32, pub rock: f32, pub flat: f32 }

#[derive(Clone, Copy)]
struct Seg { c: [f32; 5], slide: bool, dodge: Option<(f32, usize)>,
    /// press jump on this tick with the wheels down: on a rolling landing this bounces the car onto two wheels
    hop: Option<usize> }
type Plan = [Seg; SEGS];

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 { self.0 ^= self.0 << 13; self.0 ^= self.0 >> 7; self.0 ^= self.0 << 17; self.0 }
    fn f(&mut self) -> f32 { (self.next() >> 40) as f32 / 16_777_216.0 }
    fn k(&mut self, n: usize) -> usize { (self.next() >> 11) as usize % n }
    fn stick(&mut self) -> f32 { if self.f() < 0.8 { self.k(3) as f32 - 1.0 } else { self.f() * 2.0 - 1.0 } }
}

fn random_seg(r: &mut Rng, p_dodge: f32) -> Seg {
    let sign = if r.f() < 0.5 { -1.0 } else { 1.0 };
    let angle = sign * match r.k(8) { 0 => 0.0, 1 => 0.35, 2 => 0.6, 3 => 0.785, 4 => 1.0, 5 => 1.57, _ => r.f() * MAX_DODGE };
    Seg {
        c: [if r.f() < 0.85 { 1.0 } else { 0.0 }, r.stick(), r.stick(), r.stick(), r.stick()],
        slide: r.f() < 0.2,
        hop: (r.f() < 0.12).then(|| r.k(BLOCK)),
        dodge: (r.f() < p_dodge).then(|| (angle, if r.f() < 0.5 { 0 } else { r.k(3) })),
    }
}

fn may_dodge(q: &CarState, air: i32) -> bool { air >= SAFE_AIR && !q.is_on_ground() && !q.has_flipped && !q.has_double_jumped && (!q.has_jumped || q.air_time_since_jump < 1.2) }

/// `air` counts ticks off the ground, or (negative) ticks on it.
fn may_hop(q: &CarState, air: i32) -> bool { air <= -SAFE_AIR && q.is_on_ground() && !q.is_jumping }
fn next_air(q: &CarState, air: i32) -> i32 { if q.is_on_ground() { air.min(0) - 1 } else { air.max(0) + 1 } }

fn seg_controls(s: &Seg, tick: usize, can_dodge: bool, can_hop: bool) -> CarControls {
    let mut c = CarControls { throttle: s.c[0], steer: s.c[1], pitch: s.c[2], yaw: s.c[3], roll: s.c[4], jump: false, boost: false, handbrake: s.slide };
    if let Some((a, at)) = s.dodge && at == tick && can_dodge { c.pitch = -a.cos(); c.yaw = a.sin(); c.roll = 0.0; c.jump = true; }
    if s.hop == Some(tick) && can_hop { c.jump = true; }
    c
}

struct Worker { arena: Arena, car: usize, rng: Rng }
// each worker is only ever used by one thread at a time (see `plan`)
unsafe impl Send for Worker {}

#[derive(Clone, Copy)]
struct Goal { t: [[f32; 2]; 3], frame: Frame }

/// The surface driven on, turned into a floor: rows of `m` are its x, y and normal axes. Targets and scores
/// live in this frame, so dashing along a wall is planned exactly like dashing along the ground.
#[derive(Clone, Copy)]
struct Frame { o: Vec3A, m: [Vec3A; 3] }
impl Frame {
    fn read(p: *const f32) -> Frame {
        if p.is_null() { return Frame { o: Vec3A::ZERO, m: [Vec3A::X, Vec3A::Y, Vec3A::Z] }; }
        let a = unsafe { std::slice::from_raw_parts(p, 12) };
        let v = |i: usize| Vec3A::new(a[i], a[i + 1], a[i + 2]);
        Frame { o: v(0), m: [v(3), v(6), v(9)] }
    }
    fn dir(&self, v: Vec3A) -> Vec3A { Vec3A::new(self.m[0].dot(v), self.m[1].dot(v), self.m[2].dot(v)) }
    fn phys(&self, q: &PhysState) -> PhysState {
        PhysState { pos: self.dir(q.pos - self.o), vel: self.dir(q.vel), ang_vel: self.dir(q.ang_vel),
            rot_mat: Mat3A::from_cols(self.dir(q.rot_mat.x_axis), self.dir(q.rot_mat.y_axis), self.dir(q.rot_mat.z_axis)) }
    }
}

/// Distance to the nearest surface; the ramps between floor and walls are arcs of radius 256.
fn clearance(p: Vec3A) -> f32 {
    let wall = if p.x.abs() < 950.0 && p.z < 700.0 { 4096.0 - p.x.abs() } else { (4096.0 - p.x.abs()).min(5120.0 - p.y.abs()) };
    let (a, b) = (p.z.max(0.0), wall.max(0.0));
    if a < 256.0 && b < 256.0 { 256.0 - (256.0 - a).hypot(256.0 - b) } else { a.min(b) }
}

/// How close to a victim nose-forward speed starts to count.
const RAM_ZONE: f32 = 420.0;

/// Largest dodge angle from straight ahead. Further round than this, the car often ends up sideways.
const MAX_DODGE: f32 = 1.6;

struct Roll { score: f32 }

fn limited(v: Vec3A) -> Vec3A { let l = v.length(); if l > MAX_SPEED { v * (MAX_SPEED / l) } else { v } }
fn limited_spin(v: Vec3A) -> Vec3A { let l = v.length(); if l > 5.5 { v * (5.5 / l) } else { v } }
fn dist(a: [f32; 2], x: f32, y: f32) -> f32 { (a[0] - x).hypot(a[1] - y) }

/// Dashes do the work. Boost is only tapped when the tank is full, since a full car cannot take a pad.
fn wants_boost(q: &CarState, w: &Weights) -> bool { q.boost > w.keep }

impl Worker {
    fn restore(&mut self, s: CarState) { self.arena.seed_car_state(self.car, s); self.arena.refresh_car_sticky_gate(self.car); }
    fn state(&self) -> CarState { *self.arena.get_car_state(self.car) }

    fn rollout(&mut self, from: CarState, plan: &Plan, g: &Goal, w: &Weights, since_dash: f32, mut air: i32) -> Roll {
        self.restore(from);
        let remaining = |hit: usize, x: f32, y: f32| dist(g.t[hit], x, y) + if hit == 0 { dist(g.t[1], g.t[0][0], g.t[0][1]) } else { 0.0 };
        let first = g.frame.phys(&from.phys);
        let start = remaining(0, first.pos.x, first.pos.y);
        let (mut hit, mut pad_bonus, mut high, mut upright, mut drift) = (0usize, 0.0f32, 0.0f32, 0.0f32, 0.0f32);
        let (mut dashes, mut gap, mut was) = (0, since_dash, from.is_flipping);
        let (mut flat, mut slip) = (0.0f32, 0.0f32);
        let (mut slow, mut close) = (0.0f32, 0.0f32);
        let mut q = from;
        for (i, s) in plan.iter().enumerate() {
            for k in 0..BLOCK {
                let mut c = seg_controls(s, k, may_dodge(&q, air), w.hop > 0.0 && may_hop(&q, air));
                c.boost = wants_boost(&q, w);
                self.arena.set_car_controls(self.car, c);
                self.arena.step_tick();
                q = self.state();
                air = next_air(&q, air);
                let p = g.frame.dir(q.phys.pos - g.frame.o);
                high += (clearance(q.phys.pos) - 31.0).max(0.0);
                upright += g.frame.m[2].dot(q.phys.rot_mat.z_axis).min(0.85);
                if q.wheels_with_contact().iter().all(|w| w.is_some()) { flat += 1.0; }
                // the nose must stay near the direction of travel: the drift sideways is slow, so it has to cost from the start
                let speed = q.phys.vel.length();
                if speed > 500.0 { slip += (1.0 - q.phys.vel.dot(q.phys.rot_mat.x_axis) / speed).max(0.0); }
                // a demolition needs 2100 uu/s along the nose, so that is what counts just before a victim
                if w.ram > 0.0 && hit == 0 && dist(g.t[0], p.x, p.y) < RAM_ZONE { slow += (2220.0 - q.phys.vel.dot(q.phys.rot_mat.x_axis)).clamp(0.0, 600.0); close += 1.0; }
                gap += 1.0;
                if q.is_flipping && !was { if gap >= w.min_gap { dashes += 1; } gap = 0.0; }
                was = q.is_flipping;
                if hit == 0 && dist(g.t[0], p.x, p.y) < w.radius && p.z < 140.0 {
                    hit = 1;
                    pad_bonus = w.pad * (1.0 - (i * BLOCK + k) as f32 / (2 * SEGS * BLOCK) as f32);
                }
            }
        }
        let n = (SEGS * BLOCK) as f32;
        let end = g.frame.phys(&q.phys);
        let (p, v, f) = (end.pos, limited(end.vel), end.rot_mat.x_axis);
        let toward = |t: [f32; 2], a: Vec3A| { let (x, y) = (t[0] - p.x, t[1] - p.y); (a.x * x + a.y * y) / x.hypot(y).max(1.0) };
        let d = dist(g.t[hit], p.x, p.y);
        // near a pad, start caring about the way out of it
        let near = (1.0 - d / 1600.0).clamp(0.0, 1.0);
        let vt = toward(g.t[hit], v) * (1.0 - 0.5 * near) + toward(g.t[hit + 1], v) * 0.5 * near;
        let nose = toward(g.t[hit], f) * (1.0 - 0.6 * near) + toward(g.t[hit + 1], f) * 0.6 * near;
        // a pad coming up must lie on the line the car is travelling
        let sp = v.x.hypot(v.y).max(300.0);
        let miss = if hit == 0 { ((v.x * (g.t[0][1] - p.y) - v.y * (g.t[0][0] - p.x)) / sp).abs().min(d) } else { 0.0 };
        let off_line = ((1.0 - d / 2600.0).clamp(0.0, 1.0) * (miss - 0.57 * w.radius).max(0.0)).min(600.0);
        drift += (v.x * f.y - v.y * f.x).abs();
        // four still wheels are a dead end (only a slow hop leads out), so the plan should end rocking
        let a = limited_spin(end.ang_vel);
        let (m, low) = (end.rot_mat, p.z < 34.0);
        let rock = if low { ((m.y_axis.z / 0.35).powi(2) + (a.dot(m.x_axis) / 4.0).powi(2) + 0.5 * (m.x_axis.z / 0.2).powi(2) + 0.5 * (a.dot(m.y_axis) / 2.5).powi(2)).sqrt().min(1.0) } else { 0.0 };
        let ready = q.is_on_ground() || !q.has_flipped;
        let score = (start - remaining(hit, p.x, p.y)) / n * 120.0 + w.turn * vt + w.dash * dashes as f32
            - w.height * high / n + if ready { w.ready } else { 0.0 } + w.nose * nose + w.up * upright / n + pad_bonus - w.drift * drift
            + w.rock * rock - w.flat * flat / n - w.aim * off_line - w.slip * slip / n - w.ram * slow / close.max(6.0);
        Roll { score }
    }

    fn search(&mut self, from: CarState, warm: Plan, g: &Goal, w: &Weights, since: f32, air: i32, until: Option<Instant>, evals: usize, fresh: f32) -> (f32, Plan, usize) {
        let mut best = warm;
        let mut top = self.rollout(from, &best, g, w, since, air).score;
        let mut n = 1;
        while n < evals && until.is_none_or(|t| n % 8 != 0 || Instant::now() < t) {
            let mut p = best;
            let r = &mut self.rng;
            let u = r.f();
            if u < fresh {
                for s in p.iter_mut() { *s = random_seg(r, 0.15); }
            } else {
                for _ in 0..1 + r.k(3) {
                    let i = r.k(SEGS);
                    match r.k(5) {
                        4 => p[i].hop = if p[i].hop.is_some() && r.f() < 0.5 { None } else { Some(r.k(BLOCK)) },
                        0 | 1 => p[i] = random_seg(r, 0.3),
                        2 => { let j = r.k(5); p[i].c[j] = if j == 0 { 1.0 } else { r.stick() }; }
                        _ => p[i].dodge = match p[i].dodge { Some((a, k)) if r.f() < 0.7 => Some(((a + (r.f() - 0.5) * 0.6).clamp(-MAX_DODGE, MAX_DODGE), k)), _ => random_seg(r, 0.6).dodge },
                    }
                }
                if r.f() < 0.15 { let i = r.k(SEGS - 1); p.swap(i, i + 1); }
            }
            let s = self.rollout(from, &p, g, w, since, air).score;
            if s > top { top = s; best = p; }
            n += 1;
        }
        (top, best, n)
    }
}

pub struct Planner { workers: Vec<Worker>, warm: Plan, since: f32, air: i32 }

fn v3(a: [f32; 3]) -> Vec3A { Vec3A::new(a[0], a[1], a[2]) }
fn a3(v: Vec3A) -> [f32; 3] { [v.x, v.y, v.z] }

impl Planner {
    /// Loads the car and plays controls that are already settled.
    fn play(&mut self, now: &State, queued: &[Ctl]) -> CarState {
        let mut from = self.load(now);
        for q in queued {
            let mut c = q.controls();
            // the caller drops a press that would do the wrong thing, so it must not count here either
            match q.jump { 1 => c.jump = self.air >= SAFE_AIR, 2 => c.jump = from.is_on_ground(), _ => {} }
            let k = &mut self.workers[0];
            k.arena.set_car_controls(k.car, c);
            k.arena.step_tick();
            let was = from.is_flipping;
            from = k.state();
            self.since = if from.is_flipping && !was { 0.0 } else { self.since + 1.0 };
            self.air = next_air(&from, self.air);
        }
        from
    }

    fn load(&mut self, s: &State) -> CarState {
        self.air = s.air_ticks;
        let mut k = CarCore::DEFAULT;
        k.phys.pos = v3(s.pos); k.phys.vel = v3(s.vel); k.phys.ang_vel = v3(s.ang);
        k.phys.rot_mat = Mat3A::from_cols(v3(s.fwd), v3(s.right), v3(s.up));
        k.boost = s.boost; k.has_jumped = s.jumped != 0; k.has_double_jumped = s.double_jumped != 0;
        k.has_flipped = s.flipped != 0; k.is_flipping = s.flipping != 0; k.flip_time = s.flip_time;
        k.is_jumping = s.jumping != 0; k.air_time_since_jump = s.since_jump;
        k.controls.jump = s.held != 0; k.jump_ticks = s.jump_ticks.max(0) as u32;
        if s.flipped != 0 { k.flip_rel_torque = Vec3A::new(-s.flip_dir[1], s.flip_dir[0], 0.0); }
        let w = &mut self.workers[0];
        // The game decides "on the ground" from the wheels of the tick before, so read the contacts there.
        let dt = 1.0 / 120.0;
        let phys = k.phys;
        k.phys.pos -= phys.vel * dt;
        let back = |v: Vec3A| v - phys.ang_vel.cross(v) * dt;
        let x = back(phys.rot_mat.x_axis).normalize();
        let z = x.cross(back(phys.rot_mat.y_axis)).normalize();
        k.phys.rot_mat = Mat3A::from_cols(x, z.cross(x), z);
        w.arena.place_car(w.car, k);
        w.arena.reset_car_transient_contacts(w.car);
        w.arena.refresh_car_contacts(w.car);
        w.arena.refresh_car_sticky_gate(w.car);
        w.arena.edit_car_state(w.car, |c| {
            c.phys = phys;
            c.handbrake_val = s.handbrake;
            // where the reported flag still disagrees, believe the game: it decides jump or dodge
            let ground = s.on_ground > 0;
            if s.on_ground >= 0 && c.is_on_ground() != ground {
                let mut down = c.wheels_with_contact().map(|w| w.is_some());
                if ground { down = [true; 4]; }
                let (nose, side) = (phys.rot_mat.x_axis.z, phys.rot_mat.y_axis.z);
                let high = |i: usize| if i < 2 { nose } else { -nose } + if i % 2 == 1 { side } else { -side };
                while !ground && down.iter().filter(|d| **d).count() > 2 {
                    let top = (0..4).filter(|i| down[*i]).max_by(|a, b| high(*a).total_cmp(&high(*b))).unwrap();
                    down[top] = false;
                }
                c.set_contact_flags(ground, down);
            }
        });
        w.state()
    }
}

/// Loads the meshes once and starts one simulator per thread. Null when the meshes cannot be read.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn cd_new(meshes: *const c_char, threads: i32, seed: u64) -> *mut Planner {
    let Ok(path) = unsafe { CStr::from_ptr(meshes) }.to_str() else { return std::ptr::null_mut() };
    if let Err(e) = init(path, true) { eprintln!("chaindash: cannot load collision meshes from {path}: {e}"); return std::ptr::null_mut(); }
    let workers = (0..threads.max(1)).map(|i| {
        let mut arena = Arena::new(GameMode::Soccar);
        let car = arena.add_car(Team::Blue, CarBodyConfig::OCTANE);
        let mut b = *arena.get_ball_state(); b.phys.pos = Vec3A::new(0.0, 0.0, 1850.0); arena.set_ball_state(b); // out of the way
        Worker { arena, car, rng: Rng((seed + 1) * 7919 + 104_729 * (i as u64 + 1)) }
    }).collect::<Vec<_>>();
    let mut r = Rng(seed * 31 + 17);
    let warm = std::array::from_fn(|_| random_seg(&mut r, 0.1));
    Box::into_raw(Box::new(Planner { workers, warm, since: 99.0, air: 0 }))
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn cd_free(p: *mut Planner) { if !p.is_null() { drop(unsafe { Box::from_raw(p) }); } }

/// Plans the block after next.
/// `now`: the car. `queued[n_queued]`: controls already committed, simulated first. `targets`: 3 points (x, y)
/// in `frame` (12 floats: origin and axes of the surface; null for the floor).
/// `micros` > 0 bounds the time, `evals` the options per thread. `out`: BLOCK controls. Returns options tried.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn cd_plan(p: *mut Planner, now: *const State, queued: *const Ctl, n_queued: i32, targets: *const f32, frame: *const f32, w: *const Weights, micros: i64, evals: i32, out: *mut Ctl, predicted: *mut State) -> i32 {
    let t0 = Instant::now();
    let (p, now, w) = unsafe { (&mut *p, &*now, *w) };
    let t = unsafe { std::slice::from_raw_parts(targets, 6) };
    let g = Goal { t: [[t[0], t[1]], [t[2], t[3]], [t[4], t[5]]], frame: Frame::read(frame) };
    let from = p.play(now, unsafe { std::slice::from_raw_parts(queued, n_queued as usize) });
    if !predicted.is_null() { unsafe { *predicted = export(&from, p.air); } }
    let until = (micros > 0).then(|| t0 + Duration::from_micros(micros as u64));
    let (since, mut air, mut warm, per) = (p.since, p.air, p.warm, evals as usize);
    let (mut total, mut top) = (0, f32::MIN);
    // three rounds, sharing the best plan between threads after each
    for round in 0..3 {
        let stop = until.map(|u| if round == 2 { u } else { t0 + (u - t0) * (round + 1) / 3 });
        let results: Vec<_> = std::thread::scope(|s| {
            let hs: Vec<_> = p.workers.iter_mut().map(|k| { let g = &g; let w = &w; s.spawn(move || k.search(from, warm, g, w, since, air, stop, per / 3, if round == 0 { 0.4 } else { 0.05 })) }).collect();
            hs.into_iter().map(|h| h.join().unwrap()).collect()
        });
        for (s, plan, n) in results { total += n; if s > top { top = s; warm = plan; } }
    }
    // the controls of the first block, with the boost decisions the simulation made
    let k = &mut p.workers[0];
    k.restore(from);
    for i in 0..BLOCK {
        let q = k.state();
        let mut c = seg_controls(&warm[0], i, may_dodge(&q, air), w.hop > 0.0 && may_hop(&q, air));
        let hop = q.is_on_ground();
        c.boost = wants_boost(&q, &w);
        unsafe { *out.add(i) = Ctl { throttle: c.throttle, steer: c.steer, pitch: c.pitch, yaw: c.yaw, roll: c.roll, jump: if !c.jump { 0 } else if hop { 2 } else { 1 }, boost: c.boost as i32, handbrake: c.handbrake as i32 }; }
        k.arena.set_car_controls(k.car, c);
        k.arena.step_tick();
        air = next_air(&k.state(), air);
    }
    p.warm = warm;
    p.warm.rotate_left(1);
    let r = &mut p.workers[0].rng;
    p.warm[SEGS - 1] = random_seg(r, 0.1);
    total as i32
}

fn export(q: &CarState, air_ticks: i32) -> State {
    let (m, v) = (q.phys.rot_mat, limited(q.phys.vel));
    let w = limited_spin(q.phys.ang_vel);
    State { pos: a3(q.phys.pos), vel: a3(v), fwd: a3(m.x_axis), right: a3(m.y_axis), up: a3(m.z_axis), ang: a3(w), boost: q.boost, flip_time: q.flip_time,
        flip_dir: [q.flip_rel_torque.y, -q.flip_rel_torque.x], since_jump: q.air_time_since_jump, handbrake: q.handbrake_val, on_ground: q.is_on_ground() as i32, jumping: q.is_jumping as i32,
        jumped: q.has_jumped as i32, double_jumped: q.has_double_jumped as i32, flipped: q.has_flipped as i32, flipping: q.is_flipping as i32, wheels: q.wheels_with_contact().iter().filter(|w| w.is_some()).count() as i32, air_ticks,
        held: q.prev_controls().jump as i32, jump_ticks: q.jump_ticks as i32 }
}

/// Where the car ends up after `queued`, without planning anything.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn cd_rehearse(p: *mut Planner, now: *const State, queued: *const Ctl, n_queued: i32, out: *mut State) {
    let p = unsafe { &mut *p };
    let since = p.since;
    let from = p.play(unsafe { &*now }, unsafe { std::slice::from_raw_parts(queued, n_queued as usize) });
    unsafe { *out = export(&from, p.air); }
    p.since = since;
}

/// Are three wheels down? Worked out from the position alone, for when the game does not say.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn cd_grounded(p: *mut Planner, s: *const State) -> i32 {
    let mut s = unsafe { *s };
    s.on_ground = -1;
    unsafe { &mut *p }.load(&s).is_on_ground() as i32
}

// ---- a separate one-car world for tests: the "game" the planner is checked against ----
#[unsafe(no_mangle)]
pub unsafe extern "C" fn cd_world_step(p: *mut Planner, set: *const State, c: *const Ctl, out: *mut State) {
    // uses its own planner instance, so it shares no hidden state with the one being tested
    let p = unsafe { &mut *p };
    if !set.is_null() { p.load(unsafe { &*set }); }
    let k = &mut p.workers[0];
    if !c.is_null() {
        let c = unsafe { *c };
        k.arena.set_car_controls(k.car, c.controls());
        k.arena.step_tick();
        p.air = next_air(&k.state(), p.air);
    }
    unsafe { *out = export(&p.workers[0].state(), p.air); }
}
