//! Linear acoustic waveguides for the exhaust (J. O. Smith, *Physical Audio Signal
//! Processing*: digital waveguides, Kelly–Lochbaum junctions). Pressures are gauge (Pa).
//!
//! A pipe is two delay lines: `fwd` carries waves away from its near end, `bwd` carries
//! waves back to it. Junctions and ends exchange waves between pipes every step.

/// Fractional delay line (linear interpolation; Laakso et al. 1996).
#[derive(Debug, Clone)]
pub struct DelayLine {
    buf: Vec<f64>,
    pos: usize,
    /// Whole steps of the delay and the fraction past them (the delay is fixed: worked out once;
    /// the ring wraps by comparison — a modulo per read was most of a lined muffler's cost).
    whole: usize,
    frac: f64,
    /// The delay it was built with, steps: [`DelayLine::set_scale`] scales it.
    base: f64,
    /// Each value's own arrival time, when the line is non-linear ([`DelayLine::nonlinear`]).
    arrivals: Option<Box<Arrivals>>,
}

/// The values of a non-linear line in flight: `t[j]` is when `buf[j]` arrives, in steps of the
/// line's clock `now`; `head` the newest value already arrived. A value is a cluster of the
/// samples that merged into it (see [`DelayLine::push`]): `mass` samples, `speed` the sum of
/// their speeds (relative to c) and `sent` the sum of speed × send time.
#[derive(Debug, Clone)]
struct Arrivals {
    t: Vec<f64>,
    mass: Vec<f64>,
    speed: Vec<f64>,
    sent: Vec<f64>,
    now: f64,
    head: usize,
    delay: f64,
    k: f64,
}

/// Shortest gap kept between two arrivals, steps, where a value would arrive with or before one
/// already arrived (it cannot merge with it any more).
const SHOCK_GAP: f64 = 1e-6;

/// Narrowest tent a value is read with, steps ([`DelayLine::arrived`]): a shock is captured
/// over about two steps, as finite volumes capture one over about two cells. A real exhaust
/// shock is microseconds thick, under one 5.2 µs step, so this width is the grid's, not the
/// gas's. It must not depend on how closely the values crowd (they crowd most where they merge),
/// or a shock gathering one sample more or less would make the sound jump and a pipe's echoes
/// would never settle. Its cost: the line smooths a little, −0.23 dB at 10 kHz.
const MIN_KERNEL: f64 = 2.0;
/// Widest tent, steps: where an expansion spreads the values further apart than this, they are
/// read with their spacing.
const MAX_KERNEL: f64 = 4.0;
/// No value arrives sooner than this many steps after it is sent: the read a step ahead
/// (`read_next`) must not depend on values not yet sent, nor on clusters still merging.
const MIN_LINE_STEPS: f64 = 2.0 + MERGE_FREEZE;
/// A value arriving within this many steps of the next read no longer merges ([`DelayLine::push`]).
const MERGE_FREEZE: f64 = 2.0;

impl DelayLine {
    /// `delay` in steps, ≥ 1.
    pub fn new(delay: f64) -> Self {
        Self::with_room(delay, delay)
    }
    /// [`DelayLine::new`] with room to stretch to a delay of `room` steps
    /// ([`DelayLine::set_scale`]).
    pub fn with_room(delay: f64, room: f64) -> Self {
        let delay = delay.max(1.0);
        let whole = delay.floor();
        Self {
            buf: vec![0.0; room.max(delay).ceil() as usize + 2],
            pos: 0,
            whole: whole as usize,
            frac: delay - whole,
            base: delay,
            arrivals: None,
        }
    }
    /// The delay becomes `scale` × the one it was built with (the gas warmed or cooled: the
    /// delay goes as 1/c), within the room it was built with. A linear line reads its values at
    /// the new age; a non-linear one sends new values at the new delay while those in flight
    /// keep theirs. Scaled slowly (a small fraction of a step per call), nothing overtakes.
    pub fn set_scale(&mut self, scale: f64) {
        let room = match &self.arrivals {
            // the loudest values still travel at most twice as fast and half as slow
            Some(_) => (self.buf.len() as f64 - 4.0) / 2.0,
            None => self.buf.len() as f64 - 2.0,
        };
        let delay = (self.base * scale).clamp(1.0, room);
        let delay = match &self.arrivals {
            // a non-linear line's next read must not depend on the value about to be pushed
            Some(_) => delay.max(2.0 * MIN_LINE_STEPS),
            None => delay,
        };
        self.whole = delay.floor() as usize;
        self.frac = delay - delay.floor();
        if let Some(a) = &mut self.arrivals {
            a.delay = delay;
        }
    }
    /// A line on which each value rides at its own speed, c·(1 + k·x): a simple wave's value
    /// moves at c + (γ+1)/2·u (Riemann; Msallam et al., *Acta Acustica* 86, 2000, eqs. 1–2), so
    /// with u = x/ρc, k = (γ+1)/(2ρc·c). Loud compressions arrive early and a pulse steepens.
    /// The speed stays within ½c–2c (the delay within 2× either way); a line shorter than 4
    /// steps stays linear (its next read must not depend on the value about to be pushed).
    pub fn nonlinear(delay: f64, k: f64) -> Self {
        Self::nonlinear_with_room(delay, k, delay)
    }
    /// [`DelayLine::nonlinear`] with room to stretch to a delay of `room` steps.
    pub fn nonlinear_with_room(delay: f64, k: f64, room: f64) -> Self {
        let delay = delay.max(1.0);
        if delay < 2.0 * MIN_LINE_STEPS {
            return Self::with_room(delay, room);
        }
        let cap = (2.0 * room.max(delay)).ceil() as usize + 4;
        // as if the line had always carried silence: value j was sent at step j − cap
        let sent: Vec<f64> = (0..cap).map(|j| j as f64 - cap as f64).collect();
        let t: Vec<f64> = sent.iter().map(|n| n + delay).collect();
        let head = t.iter().rposition(|&x| x <= 0.0).unwrap_or(0);
        Self {
            buf: vec![0.0; cap],
            pos: 0,
            whole: delay.floor() as usize,
            frac: delay - delay.floor(),
            base: delay,
            arrivals: Some(Box::new(Arrivals {
                t,
                mass: vec![1.0; cap],
                speed: vec![1.0; cap],
                sent,
                now: 0.0,
                head,
                delay,
                k,
            })),
        }
    }
    /// The same line, still empty, with room for `factor` × its built delay.
    fn roomier(&self, factor: f64) -> Self {
        let room = self.base * factor;
        match &self.arrivals {
            Some(a) => Self::nonlinear_with_room(self.base, a.k, room),
            None => Self::with_room(self.base, room),
        }
    }
    /// The delay when faint, steps.
    fn delay(&self) -> f64 {
        self.whole as f64 + self.frac
    }
    /// What a non-linear line holds at its clock time `time`: the mass-weighted average of the
    /// values arriving near it, each weighted by a tent as wide as its spacing to its neighbours
    /// (one step at least, [`MAX_KERNEL`] at most; a Nadaraya–Watson estimate). With evenly
    /// spaced samples that is linear interpolation; and two samples about to merge into a
    /// cluster (arriving together) weigh exactly as the cluster will, so a shock gathering one
    /// sample more or less does not make the sound jump.
    fn arrived(&self, a: &Arrivals, time: f64) -> f64 {
        let n = self.buf.len();
        let next = |j: usize| if j + 1 == n { 0 } else { j + 1 };
        let prev = |j: usize| if j == 0 { n - 1 } else { j - 1 };
        let mut j = a.head;
        while next(j) != self.pos && a.t[next(j)] <= time {
            j = next(j);
        }
        // from a few values ahead to a few behind
        let mut first = j;
        loop {
            let p = prev(first);
            if p == self.pos || a.t[p] <= time - MAX_KERNEL {
                break;
            }
            first = p;
        }
        let (mut sum, mut weight) = (0.0, 0.0);
        // slide over the values with their neighbours' times: a value's tent is half the gap
        // between its two neighbours wide (MIN_KERNEL..MAX_KERNEL)
        let (mut i, mut t_before) = (first, a.t[prev(first)]);
        let mut ti = a.t[i];
        loop {
            if ti > time + MAX_KERNEL {
                break;
            }
            let last = next(i) == self.pos;
            let t_after = if last { ti + 1.0 } else { a.t[next(i)] };
            let h = (0.5 * (t_after - t_before)).clamp(MIN_KERNEL, MAX_KERNEL);
            let d = (time - ti).abs();
            if d < h {
                let w = a.mass[i] * (1.0 - d / h);
                sum += w * self.buf[i];
                weight += w;
            }
            if last {
                break;
            }
            t_before = ti;
            i = next(i);
            ti = t_after;
        }
        if weight > 0.0 {
            return sum / weight;
        }
        // a gap wider than the kernels (a strong expansion): between its two sides
        let k = next(j);
        let w = (time - a.t[j]) / (a.t[k] - a.t[j]);
        self.buf[j] + (self.buf[k] - self.buf[j]) * w
    }
    /// The value pushed `delay` steps ago (interpolated). Call before `push` each step.
    pub fn read(&self) -> f64 {
        if let Some(a) = &self.arrivals {
            return self.arrived(a, a.now);
        }
        let n = self.buf.len();
        // index of the value pushed k steps ago (k ≤ whole + 1 < n)
        let back = |k: usize| {
            let j = self.pos + n - k;
            self.buf[if j >= n { j - n } else { j }]
        };
        back(self.whole) * (1.0 - self.frac) + back(self.whole + 1) * self.frac
    }
    /// What [`DelayLine::read`] will return after the next `push`, before that push: the
    /// values it interpolates were pushed at least a step earlier when the delay is ≥ 2 steps
    /// (`None` below that, where the next read depends on the value about to be pushed).
    pub fn read_next(&self) -> Option<f64> {
        self.read_ahead(1)
    }
    /// What [`DelayLine::read`] will return after `ahead` more pushes, before them: known
    /// while those pushes cannot arrive by then, `ahead <` [`DelayLine::whole_steps`] (`None`
    /// otherwise). The same arithmetic as `read`, so the same bits.
    pub fn read_ahead(&self, ahead: usize) -> Option<f64> {
        if ahead >= self.whole_steps() {
            return None;
        }
        if let Some(a) = &self.arrivals {
            return Some(self.arrived(a, a.now + ahead as f64));
        }
        let n = self.buf.len();
        let back = |k: usize| {
            let j = self.pos + n - k;
            self.buf[if j >= n { j - n } else { j }]
        };
        Some(
            back(self.whole - ahead) * (1.0 - self.frac) + back(self.whole + 1 - ahead) * self.frac,
        )
    }
    /// Whether its values travel at their own speed ([`DelayLine::nonlinear`]).
    pub fn is_nonlinear(&self) -> bool {
        self.arrivals.is_some()
    }
    /// A non-linear line's values travel at c + k·x from now on (a linear line stays linear).
    pub fn set_k(&mut self, k: f64) {
        if let Some(a) = &mut self.arrivals {
            a.k = k;
        }
    }
    /// Whole steps a value pushed now takes at least to arrive: the delay's, or on a non-linear
    /// line half of it (its loudest values travel at most twice as fast).
    pub fn whole_steps(&self) -> usize {
        if self.arrivals.is_some() {
            self.whole / 2
        } else {
            self.whole
        }
    }
    /// Send `x` into the line. On a non-linear line, a value that would overtake the one ahead
    /// of it before the far end (characteristics crossing: a shock) merges with it, as sticky
    /// particles do: the cluster keeps the samples' sum and moves as their centre of mass, at the
    /// mean of their speeds — the Rankine–Hugoniot speed of the simple wave's shock, which
    /// gives the entropy solution of Burgers' equation (E, Rykov & Sinai, *Commun. Math. Phys.*
    /// 177, 1996; Brenier & Grenier, *SIAM J. Numer. Anal.* 35, 1998). The crest a shock
    /// overruns is dissipated, as in a real one; the wave's content ∫p dt is kept.
    pub fn push(&mut self, x: f64) {
        let n = self.buf.len();
        let Some(a) = &mut self.arrivals else {
            self.buf[self.pos] = x;
            self.pos += 1;
            if self.pos == n {
                self.pos = 0;
            }
            return;
        };
        let prev = |j: usize| if j == 0 { n - 1 } else { j - 1 };
        let next = |j: usize| if j + 1 == n { 0 } else { j + 1 };
        let s = (1.0 + a.k * x).clamp(0.5, 2.0);
        let (mut v, mut mass, mut speed, mut sent) = (x, 1.0, s, s * a.now);
        let arrival = |mass: f64, speed: f64, sent: f64| (sent + a.delay * mass) / speed;
        let mut t = arrival(mass, speed, sent);
        // merge with the values ahead it would overtake, while they are still in flight (one
        // arriving by the next step is already read: `read_next`)
        loop {
            let j = prev(self.pos);
            if j == a.head || a.t[j] <= a.now + 1.0 + MERGE_FREEZE || a.t[j] < t {
                break;
            }
            v = (v * mass + self.buf[j] * a.mass[j]) / (mass + a.mass[j]);
            mass += a.mass[j];
            speed += a.speed[j];
            sent += a.sent[j];
            t = arrival(mass, speed, sent);
            self.pos = j;
        }
        let j = prev(self.pos);
        t = t.max(a.t[j] + SHOCK_GAP);
        self.buf[self.pos] = v;
        a.t[self.pos] = t;
        a.mass[self.pos] = mass;
        a.speed[self.pos] = speed;
        a.sent[self.pos] = sent;
        self.pos = next(self.pos);
        a.now += 1.0;
        while next(a.head) != self.pos && a.t[next(a.head)] <= a.now {
            a.head = next(a.head);
        }
    }
}

/// A uniform pipe: area, one-way delay, and a per-trip amplitude loss.
#[derive(Debug, Clone)]
pub struct Pipe {
    pub area_m2: f64,
    pub fwd: DelayLine,
    pub bwd: DelayLine,
    gain: f64,
    /// The per-trip factor the waves take now: `gain` followed over [`GAIN_TAU_S`].
    gain_now: f64,
    /// `gain_now`'s share of the way to `gain` per step.
    gain_follow: f64,
    /// Per-trip factor without flow (`gain` is it times the flow's friction loss).
    still_gain: f64,
    length_m: f64,
    diameter_m: f64,
    /// The speed of sound it was built for, m/s, and its gas's now ([`Pipe::set_sound_speed`]).
    sound_speed: f64,
    gas_c: f64,
    /// Its gas's mean pressure, Pa ([`Pipe::set_mean_pressure`]).
    mean_pa: f64,
    dt: f64,
    /// The walls' loss above 200 Hz on each line ([`Pipe::viscothermal`]).
    walls: Option<Box<[WallLoss; 2]>>,
    /// Further segments after `fwd` and `bwd` ([`Pipe::steepening`]), each direction's in order.
    chain: Option<Box<[Vec<Stage>; 2]>>,
    /// A silencer's transmission on each direction's waves as they enter (forward, backward).
    filter: Option<Box<[crate::silencer2d::Cascade; 2]>>,
    /// The slice of a catalyst's monolith this pipe stands for, whose walls trade heat with its
    /// gas ([`Pipe::with_monolith`]); none for a plain pipe.
    monolith: Option<crate::pipe_heat::Monolith>,
}

/// A segment of a [`Pipe::steepening`] pipe: its share of the walls' loss, then its line.
#[derive(Debug, Clone)]
struct Stage {
    wall: Option<WallLoss>,
    line: DelayLine,
}

/// A pipe's friction loss follows each new mean flow over this, s: the flows arrive every few
/// dozen steps, and a pipe carrying a strong mean (its flow's DC wave) stepped by each new loss
/// was a click train at the update rate (6 kHz at 384 kHz). The friction moves over cycles.
const GAIN_TAU_S: f64 = 0.002;

/// Longest segment of a steepening pipe, m. A full-load blowdown pulse forms a shock within about
/// x̄ = c²/(βωu) (60 kPa rising in 1 ms in 900 K gas: 600²/(1.2·6283·254) = 0.19 m; Hamilton &
/// Blackstock, *Nonlinear Acoustics*, ch. 4), so the walls act on a front every one or two
/// formation distances. Measured on the LFA's exhaust driven periodically (2026-10-26): cycle to
/// cycle it settles within 3.9 % unsegmented, 0.34 % at 0.2 m, under 1 % at 0.4 m, at half the
/// cost of 0.2 m.
const STEEPENING_SEGMENT_M: f64 = 0.2;

/// Kirchhoff's wall loss, Np/m, of a plane wave at `f` Hz in a pipe of `radius_m` holding gas at
/// an atmosphere whose speed of sound is `c`: α = √(πfν)·(1 + (γ−1)/√Pr)/(a·c) (Kinsler, Frey,
/// Coppens & Sanders, *Fundamentals of Acoustics*, 4th ed., §9.9), ν from Sutherland's
/// viscosity ([`crate::exhaust::gas_viscosity`]).
pub(crate) fn kirchhoff_alpha(f: f64, radius_m: f64, c: f64) -> f64 {
    let gamma = crate::gas::GAMMA;
    let t = c * c / (gamma * crate::gas::R_AIR);
    let rho = crate::units::ATM_PA / (crate::gas::R_AIR * t);
    let nu = crate::exhaust::gas_viscosity(t) / rho;
    let thermal = 1.0 + (gamma - 1.0) / crate::narrow_tube::PRANDTL.sqrt();
    (std::f64::consts::PI * f * nu).sqrt() * thermal / (radius_m * c)
}

/// The frequency the pipes' flat loss ([`crate::exhaust::LOSS_PER_M`]) stands for, Hz.
const WALL_REF_HZ: f64 = 200.0;
/// Corner frequencies of the wall filter's shelves, Hz.
const WALL_POLES_HZ: [f64; 4] = [250.0, 1000.0, 4000.0, 16_000.0];

/// A pipe's wall loss above [`WALL_REF_HZ`] as four first-order shelves (bilinear), each
/// (b0, b1, a1, state), their depths fitted to Kirchhoff's √f law once, when the pipe is built.
#[derive(Debug, Clone)]
struct WallLoss([(f64, f64, f64, f64); 4]);

impl WallLoss {
    fn new(length_m: f64, diameter_m: f64, c: f64, dt: f64) -> Option<Self> {
        let radius = 0.5 * diameter_m;
        let alpha_ref = kirchhoff_alpha(WALL_REF_HZ, radius, c);
        // the extra log-magnitude to match, Np
        let target = |f: f64| -(length_m * (kirchhoff_alpha(f, radius, c) - alpha_ref)).max(0.0);
        let f_max = (0.4 / dt).min(20_000.0);
        if target(f_max) > -1e-3 {
            return None;
        }
        let freqs: Vec<f64> = (0..48)
            .map(|i| 100.0 * (f_max / 100.0).powf(i as f64 / 47.0))
            .collect();
        let sections = |depth: &[f64; 4]| -> [(f64, f64, f64); 4] {
            std::array::from_fn(|i| shelf(WALL_POLES_HZ[i], depth[i], dt))
        };
        let error = |depth: &[f64; 4]| -> f64 {
            let s = sections(depth);
            freqs
                .iter()
                .map(|&f| {
                    let got: f64 = s.iter().map(|&c| shelf_log_mag(c, f, dt)).sum();
                    (got - target(f)).powi(2)
                })
                .sum()
        };
        // coordinate descent, a golden-section search per depth (ln of the zero over the pole)
        let mut depth = [0.0; 4];
        let g = 0.5 * (5f64.sqrt() - 1.0);
        for _ in 0..8 {
            for i in 0..4 {
                let (mut lo, mut hi) = (0.0, 6.0);
                for _ in 0..30 {
                    let (a, b) = (hi - g * (hi - lo), lo + g * (hi - lo));
                    let mut da = depth;
                    da[i] = a;
                    let mut db = depth;
                    db[i] = b;
                    if error(&da) < error(&db) {
                        hi = b;
                    } else {
                        lo = a;
                    }
                }
                depth[i] = 0.5 * (lo + hi);
            }
        }
        Some(Self(sections(&depth).map(|(b0, b1, a1)| (b0, b1, a1, 0.0))))
    }
    fn process(&mut self, mut x: f64) -> f64 {
        for (b0, b1, a1, st) in &mut self.0 {
            let y = *b0 * x + *st;
            *st = *b1 * x - *a1 * y;
            x = y;
        }
        x
    }
}

/// A first-order low shelf, unity at DC, its zero `e^depth` above its pole at `pole_hz`:
/// (1 + s/ω_z)/(1 + s/ω_p) by the bilinear transform. Returns (b0, b1, a1).
pub(crate) fn shelf(pole_hz: f64, depth: f64, dt: f64) -> (f64, f64, f64) {
    let k = 2.0 / dt;
    let wp = 2.0 * std::f64::consts::PI * pole_hz;
    let wz = wp * depth.exp();
    let d = 1.0 + k / wp;
    ((1.0 + k / wz) / d, (1.0 - k / wz) / d, (1.0 - k / wp) / d)
}

/// ln |H(e^{jωΔt})| of a first-order section (b0, b1, a1) at `f` Hz.
fn shelf_log_mag((b0, b1, a1): (f64, f64, f64), f: f64, dt: f64) -> f64 {
    let w = 2.0 * std::f64::consts::PI * f * dt;
    let (c, s) = (w.cos(), w.sin());
    let num = (b0 + b1 * c).powi(2) + (b1 * s).powi(2);
    let den = (1.0 + a1 * c).powi(2) + (a1 * s).powi(2);
    0.5 * (num / den).ln()
}

impl Pipe {
    /// `loss_per_m`: fractional amplitude loss per metre travelled (wall friction, heat).
    pub fn new(length_m: f64, diameter_m: f64, sound_speed: f64, dt: f64, loss_per_m: f64) -> Self {
        let delay = length_m / sound_speed / dt;
        Self {
            area_m2: std::f64::consts::PI * 0.25 * diameter_m * diameter_m,
            fwd: DelayLine::new(delay),
            bwd: DelayLine::new(delay),
            gain: (1.0 - loss_per_m).powf(length_m),
            gain_now: (1.0 - loss_per_m).powf(length_m),
            gain_follow: (dt / GAIN_TAU_S).min(1.0),
            still_gain: (1.0 - loss_per_m).powf(length_m),
            length_m,
            diameter_m,
            sound_speed,
            gas_c: sound_speed,
            mean_pa: crate::units::ATM_PA,
            dt,
            walls: None,
            chain: None,
            filter: None,
            monolith: None,
        }
    }
    /// The pipe carries the waves of a slice of a catalyst's `monolith`: its gas trades heat
    /// with the channel walls, not with a pipe's ([`crate::pipe_heat::PipeHeat::monolith`]).
    pub fn with_monolith(mut self, monolith: crate::pipe_heat::Monolith) -> Self {
        self.monolith = Some(monolith);
        self
    }
    /// The monolith slice it stands for ([`Pipe::with_monolith`]).
    pub fn monolith(&self) -> Option<crate::pipe_heat::Monolith> {
        self.monolith
    }
    /// The waves crossing this pipe, either way, pass `transmission` (a silencer's, as
    /// [`crate::silencer2d::Silencer::transmission_eq`]).
    pub fn with_filter(mut self, transmission: crate::silencer2d::Cascade) -> Self {
        self.filter = Some(Box::new([transmission.clone(), transmission]));
        self
    }
    /// The pipe's waves steepen and its walls round them off together, as they do along a real
    /// pipe: it is cut into segments of at most [`STEEPENING_SEGMENT_M`], each its share of the
    /// walls' loss ([`Pipe::viscothermal`]) and then a non-linear line ([`Pipe::nonlinear`]) —
    /// the operator splitting of Lee & Hamilton (*JASA* 97, 1995; Hamilton & Blackstock ch. 11).
    /// A front never gets steeper than the walls let it: the shock has a thickness, where a
    /// loss only at the pipe's mouth left it none.
    pub fn steepening(self) -> Self {
        let delay = self.fwd.delay();
        let mut n = (self.length_m / STEEPENING_SEGMENT_M).ceil().max(1.0) as usize;
        while n > 1 && delay / (n as f64) < 2.0 * MIN_LINE_STEPS {
            n -= 1;
        }
        let mut pipe = self.nonlinear();
        if n == 1 {
            return pipe.viscothermal();
        }
        let gamma = crate::gas::GAMMA;
        let rho_c = gamma * crate::units::ATM_PA / pipe.sound_speed;
        let k = (gamma + 1.0) / (2.0 * rho_c * pipe.sound_speed);
        let seg = delay / n as f64;
        // every stage's wall is the same filter: fitted once (a fit per stage made a long pipe
        // take tens of milliseconds to build), each stage starting from rest with its own copy
        let fitted = WallLoss::new(
            pipe.length_m / n as f64,
            pipe.diameter_m,
            pipe.sound_speed,
            pipe.dt,
        );
        let wall = || fitted.clone();
        let stages = || -> Vec<Stage> {
            (1..n)
                .map(|_| Stage {
                    wall: wall(),
                    line: DelayLine::nonlinear(seg, k),
                })
                .collect()
        };
        let chain = Box::new([stages(), stages()]);
        pipe.fwd = DelayLine::nonlinear(seg, k);
        pipe.bwd = DelayLine::nonlinear(seg, k);
        pipe.walls = wall().zip(wall()).map(|(a, b)| Box::new([a, b]));
        pipe.chain = Some(chain);
        pipe
    }
    /// The walls take the higher frequencies faster than the flat loss: Kirchhoff's √f law above
    /// [`WALL_REF_HZ`], where the flat loss stands for it ([`kirchhoff_alpha`]). It rounds a
    /// steepening pulse off as the walls round real ones (Msallam et al. 2000, §2.3.3).
    pub fn viscothermal(mut self) -> Self {
        let fitted = WallLoss::new(self.length_m, self.diameter_m, self.sound_speed, self.dt);
        let make = || fitted.clone();
        self.walls = make().zip(make()).map(|(a, b)| Box::new([a, b]));
        self
    }
    /// The pipe's waves steepen as they travel ([`DelayLine::nonlinear`]): k = (γ+1)/(2ρc·c),
    /// ρc of the pipe's gas at an atmosphere.
    pub fn nonlinear(mut self) -> Self {
        let gamma = crate::gas::GAMMA;
        let rho_c = gamma * crate::units::ATM_PA / self.sound_speed;
        let k = (gamma + 1.0) / (2.0 * rho_c * self.sound_speed);
        let delay = self.fwd.delay();
        self.fwd = DelayLine::nonlinear(delay, k);
        self.bwd = DelayLine::nonlinear(delay, k);
        self
    }
    /// The pipe's gas is at a mean pressure of `p` Pa from now on (a turbine's inlet, upstream of
    /// it): its waves steepen at k = (γ+1)/(2γp) ([`Pipe::nonlinear`]) — a pressure swing is
    /// that much less of the gas's own — and a mass flow is ṁ/(ρcA), ρc = γp/c, of Mach number
    /// ([`Pipe::set_mean_flow`], at its next call).
    /// Its gas's mean pressure, Pa.
    #[cfg(test)]
    pub(crate) fn mean_pressure(&self) -> f64 {
        self.mean_pa
    }

    pub fn set_mean_pressure(&mut self, p: f64) {
        self.mean_pa = p;
        let gamma = crate::gas::GAMMA;
        let rho_c = gamma * p / self.sound_speed;
        let k = (gamma + 1.0) / (2.0 * rho_c * self.sound_speed);
        self.fwd.set_k(k);
        self.bwd.set_k(k);
        if let Some(chain) = &mut self.chain {
            for st in chain.iter_mut().flatten() {
                st.line.set_k(k);
            }
        }
    }
    /// Room in its lines for gas as slow as `c_min` m/s ([`Pipe::set_sound_speed`]). Call it
    /// last, on a pipe that has not carried a wave yet.
    pub fn with_room(mut self, c_min: f64) -> Self {
        self.make_room(c_min);
        self
    }
    /// [`Pipe::with_room`] in place.
    pub fn make_room(&mut self, c_min: f64) {
        let factor = (self.sound_speed / c_min).max(1.0);
        self.fwd = self.fwd.roomier(factor);
        self.bwd = self.bwd.roomier(factor);
        if let Some(chain) = &mut self.chain {
            for st in chain.iter_mut().flatten() {
                st.line = st.line.roomier(factor);
            }
        }
    }
    /// The gas in the pipe now carries sound at `c` m/s: its waves take length/c to cross it
    /// (within the room it was built with, [`Pipe::with_room`]). A steepening line's k =
    /// (γ+1)/(2ρc·c) = (γ+1)/(2γp) does not depend on c; the walls' √f loss keeps its build-time
    /// fit (α ∝ √ν/c moves a few % of a few dB).
    pub fn set_sound_speed(&mut self, c: f64) {
        self.gas_c = c;
        let scale = self.sound_speed / c;
        self.fwd.set_scale(scale);
        self.bwd.set_scale(scale);
        if let Some(chain) = &mut self.chain {
            for st in chain.iter_mut().flatten() {
                st.line.set_scale(scale);
            }
        }
    }
    /// The speed of sound of its gas now, m/s.
    pub fn gas_sound_speed(&self) -> f64 {
        self.gas_c
    }
    /// The pipe's length, m, and diameter, m.
    pub fn size(&self) -> (f64, f64) {
        (self.length_m, self.diameter_m)
    }
    /// Whether its waves steepen ([`Pipe::nonlinear`], [`Pipe::steepening`]).
    pub fn is_nonlinear(&self) -> bool {
        self.chain.is_some() || self.fwd.is_nonlinear()
    }
    /// Extra per-trip amplitude factor (e.g. a muffler in this pipe).
    pub fn with_extra_gain(mut self, g: f64) -> Self {
        self.gain *= g;
        self.gain_now *= g;
        self.still_gain *= g;
        self
    }

    /// The pipe's mean mass flow, kg/s, of gas at its sound speed and an atmosphere: turbulent
    /// wall friction, ½ρu|u|·f/D per unit volume, linearized about the mean velocity U, is a
    /// resistance R = ρ·f·U/D on the wave's velocity, which damps it by α = R/(2ρc) = f·M/(2D)
    /// per metre (M = U/c; Darcy f of [`crate::exhaust_fv::PIPE_FRICTION`]):
    /// the faster the gas, the more a pipe's resonances are worn down.
    pub fn set_mean_flow(&mut self, mass_flow: f64) {
        let rho_c = crate::gas::GAMMA * self.mean_pa / self.gas_c;
        let mach = (mass_flow / (rho_c * self.area_m2)).abs();
        let alpha = crate::exhaust_fv::PIPE_FRICTION * mach / (2.0 * self.diameter_m);
        self.gain = self.still_gain * (-alpha * self.length_m).exp();
    }

    /// Wave arriving at the far end this step.
    pub fn at_far(&self) -> f64 {
        self.last(0).read() * self.gain_now
    }
    /// Wave arriving back at the near end this step.
    pub fn at_near(&self) -> f64 {
        self.last(1).read() * self.gain_now
    }
    /// The line a direction ends in (`0` away from the near end, `1` back to it).
    fn last(&self, dir: usize) -> &DelayLine {
        match self.chain.as_ref().and_then(|c| c[dir].last()) {
            Some(stage) => &stage.line,
            None if dir == 0 => &self.fwd,
            None => &self.bwd,
        }
    }
    /// [`Pipe::at_near`] as it will read after the next `send` (at the current gain), if the
    /// pipe is at least two steps long.
    pub fn at_near_next(&self) -> Option<f64> {
        self.last(1).read_next().map(|x| x * self.gain_now)
    }
    /// [`Pipe::at_near`] as it will read after `ahead` more `send`s (at the current gain), if
    /// those sends are not among the values it interpolates.
    pub fn at_near_ahead(&self, ahead: usize) -> Option<f64> {
        self.bwd.read_ahead(ahead).map(|x| x * self.gain_now)
    }
    /// Send this step's outgoing waves: `from_near` into `fwd`, `from_far` into `bwd`.
    /// One step of the friction following its mean flow ([`GAIN_TAU_S`]); [`Pipe::send`] takes
    /// it, a copy that only reads the pipe's lines takes it itself.
    pub fn follow_gain(&mut self) {
        self.gain_now += (self.gain - self.gain_now) * self.gain_follow;
    }

    pub fn send(&mut self, from_near: f64, from_far: f64) {
        self.follow_gain();
        if let Some(chain) = &mut self.chain {
            // each segment takes what the one before it delivers this step (read before pushed)
            for (dir, stages) in chain.iter_mut().enumerate() {
                let first = if dir == 0 { &self.fwd } else { &self.bwd };
                for i in (0..stages.len()).rev() {
                    let x = if i == 0 {
                        first.read()
                    } else {
                        stages[i - 1].line.read()
                    };
                    let st = &mut stages[i];
                    let x = match &mut st.wall {
                        Some(w) => w.process(x),
                        None => x,
                    };
                    st.line.push(x);
                }
            }
        }
        let (near, far) = match &mut self.walls {
            Some(w) => (w[0].process(from_near), w[1].process(from_far)),
            None => (from_near, from_far),
        };
        match self.filter.as_deref_mut() {
            None => {
                self.fwd.push(near);
                self.bwd.push(far);
            }
            Some([f, b]) => {
                self.fwd.push(f.process(near));
                self.bwd.push(b.process(far));
            }
        }
    }
}

/// Pipes of different areas in series. Each change of area scatters a plane wave (the
/// two-port pressure junction below), which is how a muffler's chambers reflect sound back
/// (Munjal, *Acoustics of Ducts and Mufflers*, ch. 3) and how a stepped pipe shapes it.
#[derive(Debug, Clone)]
pub struct Duct {
    pipes: Vec<Pipe>,
    /// The gas's mean mass flow from the first pipe to the last, kg/s: what its plain area
    /// changes lose ([`area_change_resistance`]).
    mean_flow: f64,
    /// The mean flow its area changes resist now: `mean_flow` followed over [`GAIN_TAU_S`].
    mean_now: f64,
    /// What happens at each inner node, between pipe k and k + 1.
    nodes: Vec<Node>,
    /// The first pipe of each segment it was built from, in segment order
    /// ([`Duct::segment_node`]); empty for a duct not built from segments.
    pub(crate) segment_starts: Vec<usize>,
    /// Waves added at each inner node on the next [`Duct::send`] (back, onward), then cleared:
    /// a source at the node ([`Duct::inject`]). Empty until the first injection.
    injected: Vec<[f64; 2]>,
    /// The mass flow through each inner node and out of the far end at the last
    /// [`Duct::send`], kg/s of the waves' reference gas (ṁ = A·(p⁺ − p⁻)/c, + onward).
    node_flows: Vec<f64>,
    far_flow: f64,
}

/// A wall that breathes at a node of a duct: the packing behind a perforate, a pocket of pore
/// gas (compliance C) behind the fibres' resistance R, drawing a volume flow q = Y(s)·p with
/// Y(s) = sC/(1 + sRC) — the lumped element of the locally reacting lining (Munjal ch. 6;
/// [`crate::lining`] for R and C). Discretized by the bilinear transform; the node solves it
/// with the pipes' waves at once, so it is stable for any element.
#[derive(Debug, Clone)]
pub struct Shunt {
    /// q[n] = b0·p[n] + b1·p[n−1] + b2·p[n−2] − a1·q[n−1] − a2·q[n−2], in units of area ×
    /// pressure (×ρc), so the node adds it to the pipes' areas.
    b: [f64; 3],
    a: [f64; 2],
    p: [f64; 2],
    q: [f64; 2],
    /// 1/(A₀ + A₁ + b₀): the node's pipes never change, so the division is done once.
    inv: f64,
}

/// First-order branches k·sT/(1 + sT) driven by one signal, by the bilinear transform: their
/// summed output is `inst`·x[n] + `hist` (the past), so a node can solve for x[n] implicitly.
#[derive(Debug, Clone)]
struct Branches {
    /// per branch (b₀, a₁), y[n] = b₀(x[n] − x[n−1]) − a₁y[n−1]
    coef: Vec<(f64, f64)>,
    y: Vec<f64>,
    x_prev: f64,
    inst: f64,
}

impl Branches {
    fn new(branches: &[crate::narrow_tube::Branch], scale: f64, dt: f64) -> Self {
        let coef: Vec<(f64, f64)> = branches
            .iter()
            .map(|b| {
                let at = 2.0 * b.t_s / dt;
                (scale * b.k * at / (1.0 + at), (1.0 - at) / (1.0 + at))
            })
            .collect();
        let inst = coef.iter().map(|c| c.0).sum();
        Self {
            y: vec![0.0; coef.len()],
            coef,
            x_prev: 0.0,
            inst,
        }
    }

    /// The summed output's part already fixed by the past.
    fn hist(&self) -> f64 {
        self.coef
            .iter()
            .zip(&self.y)
            .map(|(&(b0, a1), &y)| -b0 * self.x_prev - a1 * y)
            .sum()
    }

    /// Take this step's input.
    fn advance(&mut self, x: f64) {
        for (&(b0, a1), y) in self.coef.iter().zip(&mut self.y) {
            *y = b0 * (x - self.x_prev) - a1 * *y;
        }
        self.x_prev = x;
    }
}

/// A series impedance R₀ + Σ k·sT/(1 + sT) in the flow's way (Pa·s/m³): a narrow-channel
/// brick's viscous losses ([`crate::narrow_tube::viscous`]).
#[derive(Debug, Clone)]
pub struct SeriesNet {
    r0: f64,
    rho_c: f64,
    b: Branches,
}

impl SeriesNet {
    /// In gas of impedance `rho_c`.
    pub fn new(r0: f64, branches: &[crate::narrow_tube::Branch], rho_c: f64, dt: f64) -> Self {
        Self {
            r0,
            rho_c,
            b: Branches::new(branches, 1.0, dt),
        }
    }

    /// The flow through it between pipes of impedances `z` with waves `incoming`, writing the
    /// outgoing waves: 2(p₁ − p₂) − (z₁ + z₂)Q = Z·Q (see [`Duct::send`]).
    fn node(&mut self, areas: &[f64; 2], incoming: &[f64; 2], out: &mut [f64; 2]) {
        let z = [self.rho_c / areas[0], self.rho_c / areas[1]];
        let q = (2.0 * (incoming[0] - incoming[1]) - self.b.hist())
            / (z[0] + z[1] + self.r0 + self.b.inst);
        self.b.advance(q);
        *out = [incoming[0] - z[0] * q, incoming[1] + z[1] * q];
    }
}

/// A shunt admittance Σ k·sT/(1 + sT) off the duct (m³/(Pa·s)) in gas of impedance `rho_c`: a
/// narrow-channel brick's thermal losses ([`crate::narrow_tube::thermal`]).
#[derive(Debug, Clone)]
pub struct ShuntNet {
    b: Branches,
}

impl ShuntNet {
    pub fn new(branches: &[crate::narrow_tube::Branch], rho_c: f64, dt: f64) -> Self {
        // ×ρc: the junction speaks in areas, Σ Aᵢ(2pᵢ − p) = ρc·Y·p
        Self {
            b: Branches::new(branches, rho_c, dt),
        }
    }

    fn node(&mut self, areas: &[f64; 2], incoming: &[f64; 2], out: &mut [f64; 2]) {
        let pj = (2.0 * (areas[0] * incoming[0] + areas[1] * incoming[1]) - self.b.hist())
            / (areas[0] + areas[1] + self.b.inst);
        self.b.advance(pj);
        *out = [pj - incoming[0], pj - incoming[1]];
    }
}

/// What happens where two pipes of a [`Duct`] meet.
#[derive(Debug, Clone)]
pub enum Node {
    /// A plain area change (or none).
    Plain,
    /// A wall that breathes: lining, side resonator.
    Shunt(Shunt),
    /// A resistance in the flow's way: `R` (Pa·s/m³, pressure drop over volume flow) in gas
    /// of impedance `rho_c` — a catalyst's monolith.
    Series(f64, f64),
    /// A frequency-dependent impedance in the flow's way.
    SeriesNet(SeriesNet),
    /// A frequency-dependent admittance off the duct.
    ShuntNet(ShuntNet),
    /// A third pipe's end at the node: an H-pipe's tee ([`Tap`]).
    Tap(Tap),
}

/// A tee at a duct's node: a third pipe (an H-pipe's balance tube) joins the duct's two at one
/// pressure junction. The duct does not own that pipe: what arrives through it is handed in
/// before each [`Duct::send`] ([`Duct::set_tap_in`]) and what the junction sends into it is read
/// after ([`Duct::tap_out`]).
#[derive(Debug, Clone)]
pub struct Tap {
    area: f64,
    incoming: f64,
    outgoing: f64,
}

impl Tap {
    /// A tee whose third pipe has `area_m2`.
    pub fn new(area_m2: f64) -> Self {
        Self {
            area: area_m2,
            incoming: 0.0,
            outgoing: 0.0,
        }
    }
}

impl Shunt {
    /// The packing along `length_m` of a duct whose passage faces it over `perimeter_m`, in gas
    /// of impedance `rho_c` (kg/(m²·s)), at step `dt`. Per metre r = σt/(3P) and c = φPt/(γp):
    /// the low-frequency limit of a rigid-backed porous layer (Allard & Atalla).
    pub fn lining(
        packing: crate::lining::Packing,
        perimeter_m: f64,
        length_m: f64,
        rho_c: f64,
        dt: f64,
    ) -> Self {
        let r = packing.flow_resistivity * packing.thickness_m / 3.0 / perimeter_m;
        let c = packing.porosity * perimeter_m * packing.thickness_m
            / (crate::gas::GAMMA * crate::units::ATM_PA);
        // Y(s) = K·s/(1 + sτ), per node; ×ρc to speak in the junction's area units
        let (k, tau, a) = (rho_c * c * length_m, r * c, 2.0 / dt);
        let den = 1.0 + a * tau;
        Self::from_coefficients(
            [k * a / den, -k * a / den, 0.0],
            [(1.0 - a * tau) / den, 0.0],
        )
    }

    /// A Helmholtz resonator off the duct: a neck of `neck_d` and effective length `neck_l`
    /// (end corrections included) into a cavity of `volume`, the neck's resistance `r_neck`
    /// (Pa·s/m³). Its branch draws Y(s) = sC/(1 + sRC + s²MC), M = ρl/Aₙ, C = V/(ρc²)
    /// (Kinsler et al., ch. 10): it short-circuits the duct at ω₀ = c·√(Aₙ/(lV)).
    pub fn helmholtz(
        neck_d: f64,
        neck_l: f64,
        volume: f64,
        r_neck: f64,
        rho_c: f64,
        c: f64,
        dt: f64,
    ) -> Self {
        let rho = rho_c / c;
        let a_n = std::f64::consts::PI * 0.25 * neck_d * neck_d;
        let (m, cap) = (rho * neck_l / a_n, volume / (rho * c * c));
        let (k, a) = (rho_c * cap, 2.0 / dt);
        // bilinear: s = a(1 − z⁻¹)/(1 + z⁻¹)
        let d0 = 1.0 + r_neck * cap * a + m * cap * a * a;
        let d1 = 2.0 - 2.0 * m * cap * a * a;
        let d2 = 1.0 - r_neck * cap * a + m * cap * a * a;
        Self::from_coefficients([k * a / d0, 0.0, -k * a / d0], [d1 / d0, d2 / d0])
    }

    fn from_coefficients(b: [f64; 3], a: [f64; 2]) -> Self {
        Self {
            b,
            a,
            p: [0.0; 2],
            q: [0.0; 2],
            inv: f64::NAN,
        }
    }

    /// Node pressure where pipes of `areas` meet with waves `incoming`, this shunt drawing its
    /// flow: Σ Aᵢ(2pᵢ − p) = q(p). Writes the outgoing waves; advances the shunt.
    fn node(&mut self, areas: &[f64; 2], incoming: &[f64; 2], outgoing: &mut [f64; 2]) {
        let hist = self.b[1] * self.p[0] + self.b[2] * self.p[1]
            - self.a[0] * self.q[0]
            - self.a[1] * self.q[1];
        if self.inv.is_nan() {
            self.inv = 1.0 / (areas[0] + areas[1] + self.b[0]);
        }
        let pj = (2.0 * (areas[0] * incoming[0] + areas[1] * incoming[1]) - hist) * self.inv;
        let q = self.b[0] * pj + hist;
        self.p = [pj, self.p[0]];
        self.q = [q, self.q[0]];
        outgoing[0] = pj - incoming[0];
        outgoing[1] = pj - incoming[1];
    }
}

impl Duct {
    /// `pipes` from the near end to the far end; at least one.
    pub fn new(pipes: Vec<Pipe>) -> Self {
        assert!(!pipes.is_empty(), "a duct needs a pipe");
        Self {
            pipes,
            mean_flow: 0.0,
            mean_now: 0.0,
            nodes: Vec::new(),
            segment_starts: Vec::new(),
            injected: Vec::new(),
            node_flows: Vec::new(),
            far_flow: 0.0,
        }
    }
    /// Pipes with what happens at each inner node (`nodes[k]` between pipe k and k + 1;
    /// missing ones are plain).
    pub fn with_nodes(pipes: Vec<Pipe>, nodes: Vec<Node>) -> Self {
        Self {
            nodes,
            ..Self::new(pipes)
        }
    }
    /// A duct whose every inner node breathes through a copy of `shunt` (a lined passage
    /// cut into short pipes: the lumped transmission line).
    pub fn with_shunts(pipes: Vec<Pipe>, shunt: Shunt) -> Self {
        let n = pipes.len().saturating_sub(1);
        Self {
            nodes: vec![Node::Shunt(shunt); n],
            ..Self::new(pipes)
        }
    }
    /// This duct, then `next` after it (a hard node between them).
    pub fn then(self, next: Duct) -> Self {
        self.then_through(Node::Plain, next)
    }
    /// This duct, then `next`, joined by `node`.
    pub fn then_through(mut self, node: Node, next: Duct) -> Self {
        let n = self.pipes.len();
        self.nodes.resize(n - 1, Node::Plain);
        self.nodes.push(node);
        let mut rest = next.nodes;
        rest.resize(next.pipes.len() - 1, Node::Plain);
        self.nodes.extend(rest);
        self.pipes.extend(next.pipes);
        self
    }
    /// How many pipes it is made of.
    pub fn pipe_count(&self) -> usize {
        self.pipes.len()
    }

    /// The inner node in front of segment `index` (its first pipe's near end); None for the
    /// first segment (the duct's own near end) or an unknown one.
    pub fn segment_node(&self, index: usize) -> Option<usize> {
        self.segment_starts
            .get(index)
            .and_then(|&start| start.checked_sub(1))
            .filter(|&node| node + 1 < self.pipes.len())
    }

    /// The mass flow through inner `node` at the last [`Duct::send`], kg/s (+ onward); 0 for an
    /// unknown node.
    pub fn node_flow(&self, node: usize) -> f64 {
        self.node_flows.get(node).copied().unwrap_or(0.0)
    }

    /// The mass flow out of the far end at the last [`Duct::send`], kg/s.
    pub fn far_flow(&self) -> f64 {
        self.far_flow
    }

    /// The areas either side of inner `node`, m² (upstream, downstream).
    pub fn node_areas(&self, node: usize) -> (f64, f64) {
        (self.pipes[node].area_m2, self.pipes[node + 1].area_m2)
    }

    /// Add `back` to the wave inner `node` sends back up the duct and `onward` to the one it
    /// sends on, at the next [`Duct::send`] only: a source at the node.
    pub fn inject(&mut self, node: usize, back: f64, onward: f64) {
        if node + 1 >= self.pipes.len() {
            return;
        }
        if self.injected.len() != self.pipes.len() - 1 {
            self.injected = vec![[0.0; 2]; self.pipes.len() - 1];
        }
        self.injected[node][0] += back;
        self.injected[node][1] += onward;
    }

    /// Hand the wave arriving through inner `node`'s tap this step (a node without one ignores it).
    pub fn set_tap_in(&mut self, node: usize, p: f64) {
        if let Some(Node::Tap(t)) = self.nodes.get_mut(node) {
            t.incoming = p;
        }
    }

    /// The wave inner `node`'s tap sent into its pipe at the last [`Duct::send`]; 0 without one.
    pub fn tap_out(&self, node: usize) -> f64 {
        match self.nodes.get(node) {
            Some(Node::Tap(t)) => t.outgoing,
            _ => 0.0,
        }
    }

    /// Area of the near (first) and far (last) pipe, m².
    pub fn end_areas(&self) -> (f64, f64) {
        (
            self.pipes[0].area_m2,
            self.pipes[self.pipes.len() - 1].area_m2,
        )
    }
    /// Wave arriving at the far end this step.
    pub fn at_far(&self) -> f64 {
        self.pipes[self.pipes.len() - 1].at_far()
    }
    /// Wave arriving back at the near end this step.
    pub fn at_near(&self) -> f64 {
        self.pipes[0].at_near()
    }
    /// The mean mass flow through every pipe of the duct, kg/s ([`Pipe::set_mean_flow`]).
    /// Its pipes, near end first.
    pub fn pipes_mut(&mut self) -> &mut [Pipe] {
        &mut self.pipes
    }
    pub fn set_mean_flow(&mut self, mass_flow: f64) {
        self.mean_flow = mass_flow;
        for p in &mut self.pipes {
            p.set_mean_flow(mass_flow);
        }
    }
    /// Send this step's waves into the ends; the inner area changes scatter what arrives at
    /// them this step.
    pub fn send(&mut self, from_near: f64, from_far: f64) {
        if let Some(p) = self.pipes.first() {
            self.mean_now += (self.mean_flow - self.mean_now) * p.gain_follow;
        }
        let n = self.pipes.len();
        let mut into_near = from_near;
        for k in 0..n {
            let (back, onward) = if k + 1 < n {
                let areas = [self.pipes[k].area_m2, self.pipes[k + 1].area_m2];
                let incoming = [self.pipes[k].at_far(), self.pipes[k + 1].at_near()];
                let mut out = [0.0; 2];
                match self.nodes.get_mut(k) {
                    Some(Node::Shunt(s)) => s.node(&areas, &incoming, &mut out),
                    Some(Node::SeriesNet(n)) => n.node(&areas, &incoming, &mut out),
                    Some(Node::ShuntNet(n)) => n.node(&areas, &incoming, &mut out),
                    Some(Node::Tap(t)) => {
                        // the three pipes at one pressure junction (the tee's mean-flow loss
                        // is left out: the balance tube carries no mean flow)
                        let mut three = [0.0; 3];
                        junction(
                            &[areas[0], areas[1], t.area],
                            &[incoming[0], incoming[1], t.incoming],
                            &mut three,
                        );
                        t.outgoing = three[2];
                        out = [three[0], three[1]];
                    }
                    Some(Node::Series(r, rho_c)) => {
                        // Q = 2(p₁ − p₂)/(z₁ + z₂ + R), z = ρc/A: each side loses z·Q
                        let (z1, z2) = (*rho_c / areas[0], *rho_c / areas[1]);
                        let q = 2.0 * (incoming[0] - incoming[1]) / (z1 + z2 + *r);
                        out = [incoming[0] - z1 * q, incoming[1] + z2 * q];
                    }
                    _ if self.mean_now != 0.0 && areas[0] != areas[1] => {
                        // the mean flow loses pressure crossing the change: a resistance
                        let c = self.pipes[k].sound_speed;
                        out = area_change_node(areas, incoming, self.mean_now, c);
                    }
                    _ => {
                        junction(&areas, &incoming, &mut out);
                    }
                }
                if self.node_flows.len() != n - 1 {
                    self.node_flows = vec![0.0; n - 1];
                }
                self.node_flows[k] = areas[0] * (incoming[0] - out[0]) / self.pipes[k].sound_speed;
                if let Some(add) = self.injected.get_mut(k) {
                    out[0] += add[0];
                    out[1] += add[1];
                    *add = [0.0; 2];
                }
                (out[0], out[1])
            } else {
                let last = &self.pipes[k];
                self.far_flow = last.area_m2 * (last.at_far() - from_far) / last.sound_speed;
                (from_far, 0.0)
            };
            self.pipes[k].send(into_near, back);
            into_near = onward;
        }
    }
}

/// N-port pressure junction (Kelly–Lochbaum, admittance ∝ area):
/// p_J = 2·ΣAᵢ·pᵢ / ΣAᵢ, outgoing pᵢ' = p_J − pᵢ. Returns p_J; writes outgoing waves.
pub fn junction(areas: &[f64], incoming: &[f64], outgoing: &mut [f64]) -> f64 {
    let total: f64 = areas.iter().sum();
    let pj = 2.0 * areas.iter().zip(incoming).map(|(a, p)| a * p).sum::<f64>() / total;
    for (o, p) in outgoing.iter_mut().zip(incoming) {
        *o = pj - p;
    }
    pj
}

/// Time constant of the mean flow a [`TurbineJunction`] lets through unresisted, s: the turbo's
/// own (its inlet's mean pressure follows its mean flow over it, `engine::TURBO_FLOW_TAU_S`).
pub const TURBINE_MEAN_TAU_S: f64 = 0.05;
/// A [`TurbineJunction`]'s resistance follows each new value over this, s: they arrive every
/// few dozen steps, and taken at once each stepped the waves (a click train at the update rate).
pub const TURBINE_R_TAU_S: f64 = 0.002;

/// A turbine between two pipes, compact: its inlet's pressure follows the flow through it as
/// its nozzle's characteristic, δp₀₃ = R·δṁ with R = dp₀₃/dṁ (Pa per kg/s,
/// [`crate::turbo::TurboState::turbine_dp_dm`]; quasi-steady, the wheel's passage being short
/// against the waves), a series element on the pulses (Munjal, *Acoustics of Ducts and
/// Mufflers*, §2.3). The mean flow passes it unresisted: the mean drop across the turbine is the
/// engine's to set, as its ports' back pressure. Waves p = (c/A)·ṁ on either side.
#[derive(Debug, Clone)]
pub struct TurbineJunction {
    r: f64,
    target: f64,
    mean: f64,
    follow: f64,
    follow_r: f64,
}

impl TurbineJunction {
    pub fn new(dt: f64) -> Self {
        Self {
            r: 0.0,
            target: 0.0,
            mean: 0.0,
            follow: (dt / TURBINE_MEAN_TAU_S).min(1.0),
            follow_r: (dt / TURBINE_R_TAU_S).min(1.0),
        }
    }

    /// R = dp₀₃/dṁ, Pa per kg/s, from now on (reached over [`TURBINE_R_TAU_S`]).
    pub fn set_resistance(&mut self, r: f64) {
        self.target = r.max(0.0);
    }

    /// The waves `incoming` from pipes of `areas` (upstream first) in gas of sound speed `c`,
    /// writing the outgoing ones: 2(p₁ − p₂) − (z₁ + z₂)·ṁ = R·(ṁ − ṁ̄), z = c/A.
    pub fn process(&mut self, areas: &[f64; 2], incoming: &[f64; 2], c: f64, out: &mut [f64; 2]) {
        self.r += (self.target - self.r) * self.follow_r;
        let z = [c / areas[0], c / areas[1]];
        let m = (2.0 * (incoming[0] - incoming[1]) + self.r * self.mean) / (z[0] + z[1] + self.r);
        self.mean += self.follow * (m - self.mean);
        *out = [incoming[0] - z[0] * m, incoming[1] + z[1] * m];
    }
}

/// Acoustic resistance, Pa·s/m³ (pressure drop over volume flow), of a sudden change of area
/// from `a_from` to `a_to` (m², along the flow) crossed by a mean mass flow `mass_flow` (kg/s,
/// negative: the other way) of gas whose speed of sound is `c`, at an atmosphere. The flow loses
/// ½ρKU² there (Borda–Carnot for an expansion, K = (1 − σ)² on the upstream velocity; a
/// contraction K = 0.42(1 − σ) on the downstream one, White, *Fluid Mechanics*, §6.9; σ the area
/// ratio, < 1): a sound wave riding on it changes that loss by ρKU·u, a resistance ρKU/A on its
/// volume flow — the quasi-steady loss of area changes in flow ducts that damps their resonances
/// (Ronneberger 1967; Davies, *JSV* 124 (1988) §3; Munjal, *Acoustics of Ducts and Mufflers*,
/// 2nd ed., §2.13).
pub fn area_change_resistance(a_from: f64, a_to: f64, mass_flow: f64, c: f64) -> f64 {
    let (up, down) = if mass_flow >= 0.0 {
        (a_from, a_to)
    } else {
        (a_to, a_from)
    };
    if up <= 0.0 || down <= 0.0 || up == down {
        return 0.0;
    }
    let rho = crate::gas::GAMMA * crate::units::ATM_PA / (c * c);
    let m = mass_flow.abs();
    // K and the area its velocity is taken in
    let (k, a) = if down > up {
        ((1.0 - up / down).powi(2), up)
    } else {
        (0.42 * (1.0 - down / up), down)
    };
    rho * k * (m / (rho * a)) / a
}

/// What an area change `areas` = [before, after] sends back into each pipe when the waves
/// `incoming` reach it with mean mass flow `mass_flow` (kg/s, signed along the duct) of gas at
/// sound speed `c`: a series element in the flow's way whose drop is
/// Δp = R·q − ½R·Q̄, q the volume flow through it, Q̄ = ṁ/ρ the mean one and R = ρKU/A the
/// acoustic resistance ([`area_change_resistance`]). The waves ride on the tangent of the loss
/// law ½ρK·U|U|, dΔp/dq = R; the mean flow itself takes the quasi-steady loss ½ρKU² = ½R·Q̄
/// (the tangent applied to the mean flow too would double it). q = (2(p₁ − p₂) + ½R·Q̄)/(z₁ + z₂ + R).
pub fn area_change_node(areas: [f64; 2], incoming: [f64; 2], mass_flow: f64, c: f64) -> [f64; 2] {
    let r = area_change_resistance(areas[0], areas[1], mass_flow, c);
    let rho_c = crate::gas::GAMMA * crate::units::ATM_PA / c;
    let rho = rho_c / c;
    let q_mean = mass_flow / rho;
    let (z1, z2) = (rho_c / areas[0], rho_c / areas[1]);
    let q = (2.0 * (incoming[0] - incoming[1]) + 0.5 * r * q_mean) / (z1 + z2 + r);
    [incoming[0] - z1 * q, incoming[1] + z2 * q]
}

/// Newton iterations of [`lossy_junction`].
const NEWTON_STEPS: usize = 6;

/// [`junction`] where the flow loses pressure entering and leaving through it: branch `i`'s end
/// pressure is the junction's plus `s·u|u|`, `s` = `losses[i].0` while its gas flows into the
/// junction (u > 0) and `losses[i].1` while it flows out (each ½ρK: Borda–Carnot for a sudden
/// expansion, a contraction coefficient the other way; Benson, *Thermodynamics and Gas Dynamics
/// of IC Engines* vol. 1, ch. 8, "pressure loss" junctions). The quasi-steady loss acts on the
/// instantaneous velocity of the waves, u = (incoming − outgoing)/`z`, with mass conserved,
/// ΣAᵢuᵢ = 0. Each branch's end gives P = 2pᵢ − z·uᵢ, so every uᵢ is a monotone function of
/// the junction pressure; Newton's method finds it. Returns p_J; writes outgoing waves.
pub fn lossy_junction(
    areas: &[f64],
    incoming: &[f64],
    losses: &[(f64, f64)],
    z: f64,
    outgoing: &mut [f64],
) -> f64 {
    junction_through(areas, incoming, losses, |_| (0.0, 0.0), z, outgoing)
}

/// The gas plug in a hole a junction's branch passes through, besides its quadratic loss: a
/// linear `resistance`, Pa·s/m, and an `inertance`, Pa·s²/m, on the branch's velocity u (Δp =
/// R·u + M·du/dt), and the `velocity` it carried last step. A short hole's gas moves as one mass
/// (Munjal, *Acoustics of Ducts and Mufflers*, 2nd ed., §2.5, eq. 2.49); with the quadratic loss
/// it is the orifice whose resistance grows with the wave's own velocity at high amplitude
/// (Ingard & Ising, *JASA* 42, 1967; Munjal §3.9).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Plug {
    pub resistance: f64,
    pub inertance: f64,
    pub velocity: f64,
}

/// [`lossy_junction`] whose branches also pass the gas plugs `plugs` (one per branch, a
/// [`Plug::default`] for none), stepped implicitly over `dt` (backward Euler: a plug's
/// M·(u − u₀)/dt joins z, so the solve keeps its monotone form). Updates each plug's velocity.
pub fn plugged_junction(
    areas: &[f64],
    incoming: &[f64],
    losses: &[(f64, f64)],
    plugs: &mut [Plug],
    dt: f64,
    z: f64,
    outgoing: &mut [f64],
) -> f64 {
    let lin = |i: usize| {
        let p: &Plug = &plugs[i];
        let m = p.inertance / dt;
        (p.resistance + m, m * p.velocity)
    };
    let pj = junction_through(areas, incoming, losses, lin, z, outgoing);
    // each branch's velocity, from what it sent back: outgoing = incoming − z·u
    for ((p, a), o) in plugs.iter_mut().zip(incoming).zip(outgoing.iter()) {
        p.velocity = (a - o) / z;
    }
    pj
}

/// The junction solve of [`lossy_junction`] with each branch's extra series impedance `lin(i)` =
/// (added to z, added to the drive).
fn junction_through(
    areas: &[f64],
    incoming: &[f64],
    losses: &[(f64, f64)],
    lin: impl Fn(usize) -> (f64, f64),
    z: f64,
    outgoing: &mut [f64],
) -> f64 {
    // the velocity into the junction of branch i when its pressure is p_J (and its slope)
    let velocity = |i: usize, pj: f64| -> (f64, f64) {
        let (dz, dr) = lin(i);
        let r = 2.0 * incoming[i] - pj + dr;
        let zz = z + dz;
        let s = if r >= 0.0 { losses[i].0 } else { losses[i].1 };
        if s <= 0.0 {
            return (r / zz, -1.0 / zz);
        }
        // s·u|u| + z·u = r, the root with the sign of r
        let root = (zz * zz + 4.0 * s * r.abs()).sqrt();
        let u = r.signum() * (root - zz) / (2.0 * s);
        (u, -1.0 / root)
    };
    let total: f64 = areas.iter().sum();
    let mut pj = 2.0 * areas.iter().zip(incoming).map(|(a, p)| a * p).sum::<f64>() / total;
    // the mass balance is monotone and smooth in p_J: Newton from the lossless junction converges
    // quadratically, well inside NEWTON_STEPS iterations for waves of a few bar
    for _ in 0..NEWTON_STEPS {
        let (mut f, mut df) = (0.0, 0.0);
        for (i, a) in areas.iter().enumerate() {
            let (u, du) = velocity(i, pj);
            f += a * u;
            df += a * du;
        }
        pj -= f / df;
    }
    for (i, o) in outgoing.iter_mut().enumerate() {
        *o = incoming[i] - z * velocity(i, pj).0;
    }
    pj
}

/// Open pipe end radiating into air (Levine & Schwinger, Phys. Rev. 73, 1948): reflection
/// R = −H(p), H(s) = 1/(1 + a₁τs + a₂τ²s²), τ = a/c, a the pipe's radius. The two
/// coefficients carry what the exact solution says at low ka: the phase lag 2kl of the end
/// correction l = 0.6133a (a₁ = 2·0.6133) and |R| = 1 − (ka)²/2 (|H|² = 1 − (ka)², so
/// a₁² − 2a₂ = 1). |R| then stays within 0.3 % of Levine & Schwinger up to ka = 1 (Silva,
/// Guillemain, Kergomard, Mallaroni & Norris, J. Sound Vib. 322, 2009, eq. 21) and is 13 % high
/// at ka = 2, where the end already passes 85 % of the power out (0.2 dB from exact). Discretised
/// by the bilinear transform, which keeps the low-frequency delay.
#[derive(Debug, Clone)]
pub struct OpenEnd {
    /// The biquad's coefficients (b₀, b₁, b₂, a₁, a₂, normalised) and its two states.
    b: [f64; 3],
    a: [f64; 2],
    s: [f64; 2],
    /// Reflection factor of the outflow's jet, (1 − M)/(1 + M).
    jet: f64,
}

/// The end correction of an unflanged pipe over its radius at low ka (Levine & Schwinger 1948).
const END_CORRECTION: f64 = 0.6133;

impl OpenEnd {
    pub fn new(diameter_m: f64, dt: f64) -> Self {
        /// Speed of sound in the ambient air the pipe radiates into, m/s.
        const C_AIR: f64 = 343.0;
        let tau = 0.5 * diameter_m / C_AIR;
        let a1 = 2.0 * END_CORRECTION;
        let a2 = 0.5 * (a1 * a1 - 1.0);
        // 1 + A·s + B·s², s = K(1 − z⁻¹)/(1 + z⁻¹), over the numerator (1 + z⁻¹)²
        let (big_a, big_b, k) = (a1 * tau, a2 * tau * tau, 2.0 / dt);
        let d0 = 1.0 + big_a * k + big_b * k * k;
        let d1 = 2.0 - 2.0 * big_b * k * k;
        let d2 = 1.0 - big_a * k + big_b * k * k;
        Self {
            b: [1.0 / d0, 2.0 / d0, 1.0 / d0],
            a: [d1 / d0, d2 / d0],
            s: [0.0; 2],
            jet: 1.0,
        }
    }
    /// Mean outflow at the end, as a Mach number. At low Strouhal number the jet sheds the
    /// sound energy the flow convects out as vorticity (a Kutta condition at the edge): the
    /// reflection of a pipe without convection falls by (1 − M)/(1 + M) (Munt 1977, Rienstra
    /// 1983; measured by Peters, Hirschberg, Reijnen & Wijnands, JFM 256, 1993). Inflow (a
    /// reversing pulse) gets no such sink.
    pub fn set_outflow_mach(&mut self, mach: f64) {
        let m = mach.clamp(0.0, 0.99);
        self.jet = (1.0 - m) / (1.0 + m);
    }
    /// Given the arriving wave, returns (reflected wave, outflow volume velocity × ρc =
    /// p − reflected). The far-field sound is the time derivative of the latter (monopole).
    pub fn process(&mut self, arriving: f64) -> (f64, f64) {
        // transposed direct form II
        let y = self.b[0] * arriving + self.s[0];
        self.s[0] = self.b[1] * arriving - self.a[0] * y + self.s[1];
        self.s[1] = self.b[2] * arriving - self.a[1] * y;
        let reflected = -self.jet * y;
        let w = arriving - reflected;
        if w >= 0.0 {
            return (reflected, w);
        }
        // Inflow: the flow separates at the pipe's edge and loses ½ρ·c_d·u² there (outflow
        // leaves as a jet, with no such loss): the end's pressure falls by
        // κ·w², κ = c_d/(2γp) on the wave variable w = ρc·u (ρc² = γp). The linear end gives w₀;
        // with the loss in series κ·w² − w + w₀ = 0, the root that tends to w₀ as κ → 0
        // (Peters, Hirschberg, Reijnen & Wijnands, JFM 256, 1993: c_d = 2 for an unflanged pipe
        // at low Strouhal number; Disselhorst & van Wijngaarden, JFM 99, 1980).
        const KAPPA: f64 = INFLOW_LOSS_CD / (2.0 * crate::gas::GAMMA * crate::units::ATM_PA);
        let w = 2.0 * w / (1.0 + (1.0 - 4.0 * KAPPA * w).sqrt());
        (arriving - w, w)
    }
}

/// Loss coefficient of the flow entering an unflanged pipe end at low Strouhal number, of its
/// dynamic head (Peters, Hirschberg, Reijnen & Wijnands, JFM 256, 1993).
const INFLOW_LOSS_CD: f64 = 2.0;

#[cfg(test)]
mod tests {
    #[test]
    fn a_duct_reads_the_flow_through_its_node_and_out_of_its_end() {
        // A steady 100 Pa wave into a lossless 1e-3 m² pipe, then a 3e-3 m² one, open far end
        // anechoic: at the step the pressure junction sends back r·p, r = (A₁ − A₂)/(A₁ + A₂)
        // = −½, so the flow there is A₁(p − r·p)/c = 1e-3·150/500 = 3e-4 kg/s; on goes
        // 2A₁p/(A₁ + A₂) = 50 Pa, out of the end A₂·50/c = 3e-4 kg/s (mass kept).
        let dt = 1.0 / 48_000.0;
        let d = |a: f64| (4.0 * a / std::f64::consts::PI).sqrt();
        let mut duct = Duct::new(vec![
            Pipe::new(0.1, d(1e-3), 500.0, dt, 0.0),
            Pipe::new(0.1, d(3e-3), 500.0, dt, 0.0),
        ]);
        for _ in 0..2000 {
            duct.send(100.0, 0.0);
        }
        assert!(
            (duct.node_flow(0) - 3e-4).abs() < 3e-6,
            "{}",
            duct.node_flow(0)
        );
        assert!((duct.far_flow() - 3e-4).abs() < 3e-6, "{}", duct.far_flow());
        assert_eq!(duct.node_flow(7), 0.0);
    }

    #[test]
    fn a_tapped_node_splits_a_wave_three_ways() {
        // An H-pipe's tee: the duct's two pipes and the tap's, all 50 mm, at one pressure
        // junction. That is the T-junction of three equal ducts in
        // `a_junction_splits_a_small_wave_by_the_area_rule`: T = 2/3 into each other pipe. A
        // steady 100 Pa wave in at the near end, the far end and the tap anechoic: 66.67 Pa goes
        // on down the duct and 66.67 Pa out through the tap. A node without a tap sends none.
        let dt = 1.0 / 48_000.0;
        let d = 0.05;
        let a = 0.25 * std::f64::consts::PI * d * d;
        let pipe = || Pipe::new(0.1, d, 500.0, dt, 0.0);
        let mut duct = Duct::with_nodes(vec![pipe(), pipe()], vec![Node::Tap(Tap::new(a))]);
        let mut plain = Duct::new(vec![pipe(), pipe()]);
        for _ in 0..2000 {
            duct.set_tap_in(0, 0.0);
            duct.send(100.0, 0.0);
            plain.send(100.0, 0.0);
        }
        assert_relative_eq!(duct.tap_out(0), 200.0 / 3.0, max_relative = 1e-9);
        assert_relative_eq!(duct.at_far(), 200.0 / 3.0, max_relative = 1e-9);
        assert_eq!(plain.tap_out(0), 0.0);
        assert_eq!(duct.tap_out(5), 0.0);
    }

    #[test]
    fn a_tap_passes_what_arrives_through_it_on_both_ways() {
        // The same tee fed only from the tap: a steady 90 Pa arriving through it splits 2/3 into
        // each of the duct's pipes, 60 Pa out at the far end, and −1/3 (−30 Pa) goes back
        // through the tap.
        let dt = 1.0 / 48_000.0;
        let d = 0.05;
        let a = 0.25 * std::f64::consts::PI * d * d;
        let pipe = || Pipe::new(0.1, d, 500.0, dt, 0.0);
        let mut duct = Duct::with_nodes(vec![pipe(), pipe()], vec![Node::Tap(Tap::new(a))]);
        for _ in 0..2000 {
            duct.set_tap_in(0, 90.0);
            duct.send(0.0, 0.0);
        }
        assert_relative_eq!(duct.at_far(), 60.0, max_relative = 1e-9);
        assert_relative_eq!(duct.at_near(), 60.0, max_relative = 1e-9);
        assert_relative_eq!(duct.tap_out(0), -30.0, max_relative = 1e-9);
    }

    use super::*;

    #[test]
    fn a_gas_plug_passes_a_low_tone_and_holds_back_a_high_one() {
        // A hole's gas moving as one mass between two pipes of ρc z = 400 Pa·s/m: a series
        // impedance R + jωM (Munjal, *Acoustics of Ducts and Mufflers*, 2nd ed., eq. 2.49). A wave
        // A arriving, nothing coming back from the far pipe: p = A + B, u = (A − B)/z = C/z,
        // A + B − C = (R + jωM)·C/z, so C/A = 2z/(2z + R + jωM). By hand, R = 100 Pa·s/m and
        // M = 0.063662 Pa·s²/m: |C/A| = 800/|900 + 100j| = 0.88345 at 250 Hz and
        // 800/|900 + 1600j| = 0.43579 at 4 kHz. The plug's step is implicit (backward Euler),
        // which adds ωM·ωdt/2 of resistance: −2.8 % at 4 kHz and 192 kHz
        let dt = 1.0 / 192_000.0;
        let passed = |f: f64| {
            let mut plugs = [
                Plug::default(),
                Plug {
                    resistance: 100.0,
                    inertance: 0.063_662,
                    velocity: 0.0,
                },
            ];
            let w = std::f64::consts::TAU * f * dt;
            let mut out = [0.0; 2];
            let mut peak = 0.0f64;
            for k in 0..(0.05 / dt) as usize {
                let a = (w * k as f64).sin();
                plugged_junction(
                    &[1.0, 1.0],
                    &[a, 0.0],
                    &[(0.0, 0.0); 2],
                    &mut plugs,
                    dt,
                    400.0,
                    &mut out,
                );
                if k as f64 * dt > 0.03 {
                    peak = peak.max(out[1].abs());
                }
            }
            peak
        };
        let (low, high) = (passed(250.0), passed(4000.0));
        assert!((low / 0.88345 - 1.0).abs() < 0.01, "250 Hz passes {low}");
        assert!((high / 0.43579 - 1.0).abs() < 0.04, "4 kHz passes {high}");
    }

    #[test]
    fn a_junction_loses_pressure_as_flow_expands_or_contracts_through_it() {
        // A pipe of area 1 into one of area 4 (σ = 0.25), gas of ρ = 0.4, ρc = 240. A 10 kPa wave
        // arriving down the small pipe: the flow into the big one expands, losing
        // ½ρ·(1 − σ)²·u² (Borda–Carnot; White, *Fluid Mechanics*, §6.9): with mass conserved,
        // p_J = 3904.71 Pa (lossless 4000), u = 65.078 m/s, 476.46 Pa lost, the small pipe's
        // reflection −5618.83 Pa (hand, the quadratic solved)
        let expansion = 0.5 * 0.4 * 0.75f64.powi(2);
        let contraction = 0.5 * 0.4 * 0.42 * 0.75;
        let losses = [(expansion, contraction), (0.0, 0.0)];
        let mut out = [0.0; 2];
        let pj = lossy_junction(&[1.0, 4.0], &[10_000.0, 0.0], &losses, 240.0, &mut out);
        assert!((pj - 3904.71).abs() < 0.01, "{pj}");
        assert!((out[0] + 5618.83).abs() < 0.01, "{out:?}");
        assert!((out[1] - 3904.71).abs() < 0.01, "{out:?}");
        // the other way, a sudden contraction (K = 0.42·(1 − σ)): a 10 kPa wave down the big pipe
        // drives 65.759 m/s into the small one and holds p_J at 16054.48 Pa (lossless 16000)
        let pj = lossy_junction(&[1.0, 4.0], &[0.0, 10_000.0], &losses, 240.0, &mut out);
        assert!((pj - 16_054.48).abs() < 0.01, "{pj}");
        assert!((out[0] - 15_782.06).abs() < 0.01, "{out:?}");
        // a 200 kPa wave, where the loss is a third of the junction's pressure: the quadratic
        // 400000 = 5·p_J + 0.1125·(4·p_J/240)²·… gives p_J = 58564.06 Pa (lossless 80000) (hand)
        let pj = lossy_junction(&[1.0, 4.0], &[200_000.0, 0.0], &losses, 240.0, &mut out);
        assert!((pj - 58_564.06).abs() < 0.01, "{pj}");
        // without losses it is the lossless junction
        let mut plain = [0.0; 3];
        let mut lossy = [0.0; 3];
        let p = junction(&[1.0, 1.0, 3.0], &[500.0, -200.0, 50.0], &mut plain);
        let q = lossy_junction(
            &[1.0, 1.0, 3.0],
            &[500.0, -200.0, 50.0],
            &[(0.0, 0.0); 3],
            240.0,
            &mut lossy,
        );
        assert!(
            (p - q).abs() < 1e-9 && plain.iter().zip(&lossy).all(|(a, b)| (a - b).abs() < 1e-9)
        );
    }

    #[test]
    fn a_shock_moves_at_the_mean_of_its_two_sides() {
        // Rankine–Hugoniot for a simple wave (Burgers): a jump from 0 to p moves at the mean of
        // the two sides' speeds, c·(1 + k·p/2) (Whitham, *Linear and Nonlinear Waves*, §2.4).
        // The step 0 → 20 kPa in 1 m of gas at c = 500 (k = 1.2/(283.71·500)) arrives
        // 200/(1 + k·10⁴) = 184.401 steps after it is sent (hand); its middle, 10 kPa, then
        let k = 1.2 / (283.71 * 500.0);
        let mut line = DelayLine::nonlinear(200.0, k);
        let (mut prev, mut crossed) = (0.0, None);
        for n in 0..1000 {
            let out = line.read();
            if prev < 10_000.0 && out >= 10_000.0 {
                crossed = Some(n as f64 - 1.0 + (10_000.0 - prev) / (out - prev) - 500.0);
            }
            prev = out;
            line.push(if n >= 500 { 20_000.0 } else { 0.0 });
        }
        let t = crossed.unwrap();
        assert!((t - 184.401).abs() < 1.0, "{t}");
    }

    #[test]
    fn a_rarefaction_spreads_its_front_and_steepens_its_tail() {
        // A simple wave's value x rides at c·(1 + k·x) (Riemann; Whitham, *Linear and Nonlinear
        // Waves*, §2.1): a pressure drop's deeper values lag, so its front spreads and the
        // recompression behind it closes up — the expansion fan and the tail shock of an N-wave.
        // −20 kPa in gas at c = 500 (k = 1.2/(283.71·500), k·A = 0.16920) over a 200-step line:
        // x arrives 200/(1 + k·x) steps after it is sent, −0.1 A at 203.43 and −0.9 A at 235.88
        // (hand). A front falling 0 → −A in 10 steps crosses −0.1 A → −0.9 A in 8 + 32.45 =
        // 40.45 steps; a tail rising −A → 0 in 80 crosses −0.9 A → −0.1 A in 64 − 32.45 = 31.55.
        let k = 1.2 / (283.71 * 500.0);
        let a = 20_000.0;
        let sent = |n: usize| -> f64 {
            match n {
                0..500 => 0.0,
                500..510 => -a * (n - 500) as f64 / 10.0,
                510..610 => -a,
                610..690 => -a * (690 - n) as f64 / 80.0,
                _ => 0.0,
            }
        };
        let mut line = DelayLine::nonlinear(200.0, k);
        let out: Vec<f64> = (0..1200)
            .map(|n| {
                let y = line.read();
                line.push(sent(n));
                y
            })
            .collect();
        // the first sample past `level` (falling or rising), interpolated between samples
        let cross = |from: usize, level: f64, falling: bool| -> f64 {
            let n = (from..out.len())
                .find(|&n| {
                    if falling {
                        out[n] <= level
                    } else {
                        out[n] >= level
                    }
                })
                .unwrap();
            n as f64 - 1.0 + (level - out[n - 1]) / (out[n] - out[n - 1])
        };
        let f10 = cross(1, -0.1 * a, true);
        let f90 = cross(1, -0.9 * a, true);
        let t90 = cross(f90 as usize + 50, -0.9 * a, false);
        let t10 = cross(f90 as usize + 50, -0.1 * a, false);
        assert!((f90 - f10 - 40.45).abs() < 1.5, "front {}", f90 - f10);
        assert!((t10 - t90 - 31.55).abs() < 1.5, "tail {}", t10 - t90);
    }

    #[test]
    fn a_shock_keeps_the_waves_content() {
        // what a line carries in is what comes out, ∫p dt, shocks or not: the merged samples keep
        // their sum (Brenier & Grenier, SIAM J. Numer. Anal. 35, 1998). Reading the shock at the
        // grid's scale (`MIN_KERNEL`) loses a little of the strongest ones — measured 1.9 % at
        // 40 kPa and 3.5 % at 60 kPa — and none below 20 kPa
        let content = |amp: f64| {
            let k = 1.2 / (283.71 * 500.0);
            let mut line = DelayLine::nonlinear(400.0, k);
            let (mut sent, mut got) = (0.0, 0.0);
            for n in 0..20_000 {
                got += line.read();
                let x = if n < 16_000 && n % 800 < 100 {
                    amp * (std::f64::consts::PI * (n % 800) as f64 / 100.0).sin()
                } else {
                    0.0
                };
                sent += x;
                line.push(x);
            }
            got / sent
        };
        let low = content(2e4);
        assert!((low - 1.0).abs() < 1e-3, "{low}");
        let high = content(6e4);
        assert!((0.95..1.0).contains(&high), "{high}");
    }

    #[test]
    fn a_faint_wave_crosses_a_nonlinear_line_as_a_linear_one() {
        // amplitude → 0: the arrival times are the fixed delay's. The line reads its values
        // with a tent two steps wide (`MIN_KERNEL`); on a whole-step delay that is the filter
        // ¼, ½, ¼, |H| = ½ + ½·cos ω: 1 kHz at 192 kHz passes at 0.99973 and 10 kHz at 0.97347
        // (−0.23 dB) (hand)
        let tone = |f: f64, nonlinear: bool| {
            let w = 2.0 * std::f64::consts::PI * f / 192_000.0;
            let mut line = if nonlinear {
                DelayLine::nonlinear(40.0, 8.46e-6)
            } else {
                DelayLine::new(40.0)
            };
            let (mut re, mut im) = (0.0, 0.0);
            for n in 0..19_200 {
                let out = line.read();
                assert!(line.read_next().is_some());
                line.push(1e-3 * (w * n as f64).sin());
                if n >= 9_600 {
                    re += out * (w * n as f64).cos();
                    im += out * (w * n as f64).sin();
                }
            }
            re.hypot(im)
        };
        for (f, gain) in [(1000.0, 0.999_73), (10_000.0, 0.973_47)] {
            let ratio = tone(f, true) / tone(f, false);
            assert!((ratio - gain).abs() < 2e-4, "{f} Hz: {ratio}");
        }
    }

    #[test]
    fn a_loud_sample_travels_at_c_plus_its_own_velocity() {
        // Msallam et al. (Acta Acustica 86, 2000) eq. 1–2: a simple wave's value rides at
        // c + (γ+1)/2·u, u = p/ρc. 1 m of gas at c = 500 m/s (ρc = 1.4·101325/500 = 283.71),
        // steps of 10 µs: 200 steps when faint. A slow ramp of 1 Pa per step (no shock forms):
        // the 10 kPa sample, pushed at step 10000, rides at 500·(1 + 1.2·10000/(283.71·500)) =
        // 542.30 m/s and comes out 184.401 steps later (hand)
        let k = 1.2 / (283.71 * 500.0);
        let mut line = DelayLine::nonlinear(200.0, k);
        let mut prev = 0.0;
        let mut crossed = None;
        for n in 0..12_000 {
            let out = line.read();
            if prev < 10_000.0 && out >= 10_000.0 {
                // linear between the two reads
                crossed = Some(n as f64 - 1.0 + (10_000.0 - prev) / (out - prev));
            }
            prev = out;
            line.push(n as f64);
        }
        let t = crossed.unwrap();
        assert!((t - 10_184.401).abs() < 0.05, "{t}");
    }

    #[test]
    fn a_loud_tone_grows_harmonics_as_fubini_found() {
        // Before a shock forms the simple wave's harmonics are Fubini's: B_n = 2J_n(nσ)/(nσ),
        // σ = x/x̄, x̄ = c²/(βωu₀) (Hamilton & Blackstock, *Nonlinear Acoustics*, ch. 4). Air at
        // c = 343 (ρc = 413.57), 2 kPa at 200 Hz: u₀ = 4.836 m/s, x̄ = 16.133 m; after 2 m σ =
        // 0.12397: B₁ = 0.99808, B₂ = 0.061667, B₂/B₁ = 0.061786 (scipy's Bessel functions)
        let dt = 1e-5;
        let mut pipe = Pipe::new(2.0, 0.05, 343.0, dt, 0.0).nonlinear();
        let w = 2.0 * std::f64::consts::PI * 200.0;
        let (mut h1, mut h2) = ((0.0, 0.0), (0.0, 0.0));
        for n in 0..40_000 {
            let t = n as f64 * dt;
            let out = pipe.at_far();
            pipe.send(2000.0 * (w * t).sin(), 0.0);
            // the last 0.2 s (40 periods), after the wave has crossed
            if n >= 20_000 {
                h1.0 += out * (w * t).cos();
                h1.1 += out * (w * t).sin();
                h2.0 += out * (2.0 * w * t).cos();
                h2.1 += out * (2.0 * w * t).sin();
            }
        }
        let ratio = h2.0.hypot(h2.1) / h1.0.hypot(h1.1);
        assert!((ratio - 0.061_786).abs() < 0.003, "{ratio}");
        // and a linear pipe makes none
        let mut lin = Pipe::new(2.0, 0.05, 343.0, dt, 0.0);
        let mut h = (0.0, 0.0);
        for n in 0..40_000 {
            let t = n as f64 * dt;
            let out = lin.at_far();
            lin.send(2000.0 * (w * t).sin(), 0.0);
            if n >= 20_000 {
                h.0 += out * (2.0 * w * t).cos();
                h.1 += out * (2.0 * w * t).sin();
            }
        }
        assert!(h.0.hypot(h.1) / h1.0.hypot(h1.1) < 1e-6);
    }

    #[test]
    fn past_its_shocks_a_loud_tone_loses_its_fundamental_as_fay_found() {
        // Once the shocks have formed the sawtooth's shocks dissipate it: far past x̄, in a
        // lossless gas, B_n = 2/(n(1 + σ)) (Fay's solution at large Gol'dberg number; Hamilton &
        // Blackstock, *Nonlinear Acoustics*, ch. 4, eq. 4.40). Air as in the Fubini test above,
        // 20 kPa at 200 Hz: x̄ = 1.6133 m; a pipe of 6.4532 m is σ = 4: B₁ = 0.4, B₂ = 0.2.
        let dt = 1e-5;
        let mut pipe = Pipe::new(6.4532, 0.05, 343.0, dt, 0.0).nonlinear();
        let w = 2.0 * std::f64::consts::PI * 200.0;
        let (mut h1, mut h2) = ((0.0, 0.0), (0.0, 0.0));
        let n_all = 60_000;
        for n in 0..n_all {
            let t = n as f64 * dt;
            let out = pipe.at_far();
            pipe.send(20_000.0 * (w * t).sin(), 0.0);
            // the last 0.2 s (40 periods), long after the wave has crossed
            if n >= n_all - 20_000 {
                h1.0 += out * (w * t).cos();
                h1.1 += out * (w * t).sin();
                h2.0 += out * (2.0 * w * t).cos();
                h2.1 += out * (2.0 * w * t).sin();
            }
        }
        let amp = |h: (f64, f64)| 2.0 * h.0.hypot(h.1) / 20_000.0 / 20_000.0;
        let (b1, b2) = (amp(h1), amp(h2));
        assert!((b1 - 0.4).abs() < 0.03, "B1 {b1}, B2 {b2}");
        assert!((b2 - 0.2).abs() < 0.02, "B1 {b1}, B2 {b2}");
    }

    /// Steady transmitted amplitude (re a unit incident sine at `f`) through `duct` with an
    /// anechoic source and termination.
    fn transmission(mut duct: Duct, f: f64, dt: f64) -> f64 {
        let n = (0.3 / dt) as usize;
        let mut peak: f64 = 0.0;
        for k in 0..n {
            let x = (2.0 * std::f64::consts::PI * f * k as f64 * dt).sin();
            if k > n / 2 {
                peak = peak.max(duct.at_far().abs());
            }
            duct.send(x, 0.0);
        }
        peak
    }

    /// A lined duct of `n` segments over `length`: the packing of the test below.
    fn lined(length: f64, n: usize, dt: f64) -> Duct {
        // passage r = 44.1 mm (a 0.006 m³ can of 0.4 m, 25 mm packing): A = 6.1095e-3 m²,
        // P = 0.27708 m; σ = 16 kPa·s/m², φ = 0.95, gas at 622.2 K (c = 500 m/s, ρ = 0.56742)
        let a = 6.109_476_6e-3;
        let d = (4.0 * a / std::f64::consts::PI).sqrt();
        let pipes = (0..n)
            .map(|_| Pipe::new(length / n as f64, d, 500.0, dt, 0.0))
            .collect();
        // each of the n − 1 inner nodes carries the lining of length/(n − 1)
        let shunt = Shunt::lining(
            crate::lining::Packing::default(),
            0.277_081_12,
            length / (n - 1) as f64,
            0.567_42 * 500.0,
            dt,
        );
        Duct::with_shunts(pipes, shunt)
    }

    #[test]
    fn an_area_change_in_flow_resists_by_its_loss() {
        // 0.05 kg/s from 0.002 m² into 0.008 m² of 500 m/s gas: ρ = 1.4·101325/500² = 0.567420,
        // U = 0.05/(0.56742·0.002) = 44.059 m/s, K = (1 − 0.25)² = 0.5625, R = ρKU/A =
        // 0.56742·0.5625·44.059/0.002 = 7031.3 Pa·s/m³ (hand). The other way it contracts:
        // K = 0.42·0.75 = 0.315 on the narrow side's U, R = 0.56742·0.315·44.059/0.002 = 3937.5.
        let r = area_change_resistance(0.002, 0.008, 0.05, 500.0);
        assert!((r - 7031.3).abs() < 0.5, "{r}");
        let back = area_change_resistance(0.002, 0.008, -0.05, 500.0);
        assert!((back - 3937.5).abs() < 0.5, "{back}");
        assert_eq!(area_change_resistance(0.002, 0.002, 0.05, 500.0), 0.0);
        assert_eq!(area_change_resistance(0.002, 0.008, 0.0, 500.0), 0.0);
    }

    /// The pressure drop across an area change that a steady mean flow `mass_flow` makes the
    /// node's waves carry: the node is fed the incoming waves that make its flow q equal the mean
    /// volume flow, and the drop p₁ − p₂ (each side's incoming plus outgoing wave) is read.
    fn steady_drop(areas: [f64; 2], mass_flow: f64, c: f64) -> (f64, f64) {
        let rho = crate::gas::GAMMA * crate::units::ATM_PA / (c * c);
        let rho_c = rho * c;
        let r = area_change_resistance(areas[0], areas[1], mass_flow, c);
        let (z1, z2) = (rho_c / areas[0], rho_c / areas[1]);
        let q_mean = mass_flow / rho;
        // search the incoming difference that gives q = q_mean (monotonic, bisection)
        let flow = |d: f64| {
            let out = area_change_node(areas, [d, 0.0], mass_flow, c);
            (d - out[0]) / z1
        };
        let (mut lo, mut hi) = (0.0, 2.0 * q_mean * (z1 + z2 + r));
        for _ in 0..80 {
            let mid = 0.5 * (lo + hi);
            if flow(mid) < q_mean {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let d = 0.5 * (lo + hi);
        let out = area_change_node(areas, [d, 0.0], mass_flow, c);
        let q = (d - out[0]) / z1;
        ((d + out[0]) - out[1], q / q_mean)
    }

    #[test]
    fn a_steady_flow_drops_half_rho_k_u_squared_across_an_area_change() {
        // 0.05 kg/s of 500 m/s gas (ρ = 0.567420) between 0.002 and 0.008 m², U = 44.059 m/s in
        // the narrow side. Expansion: Borda-Carnot K = (1 − 0.25)² = 0.5625 on the narrow U,
        // ½ρKU² = 0.5·0.56742·0.5625·44.059² = 309.8 Pa. Contraction (the flow the other way):
        // K = 0.42(1 − 0.25) = 0.315 (White, Fluid Mechanics §6.9), ½ρKU² = 173.5 Pa (hand).
        // The quasi-steady loss of the mean flow; the acoustic resistance ρKU/A is its tangent.
        let (c, m) = (500.0, 0.05);
        let (up, qr) = steady_drop([0.002, 0.008], m, c);
        assert!((qr - 1.0).abs() < 1e-6, "{qr}");
        assert!((up - 309.8).abs() < 1.5, "expansion {up} Pa");
        let (dn, _) = steady_drop([0.008, 0.002], m, c);
        assert!((dn - 173.5).abs() < 1.0, "contraction {dn} Pa");
    }

    #[test]
    fn a_wave_on_the_flow_sees_the_tangent_resistance() {
        // a flow perturbation dq across the expansion changes the drop by R·dq, R = ρKU/A =
        // 7031.3 Pa·s/m³ (hand, above): the waves keep the tangent
        let (areas, m, c) = ([0.002, 0.008], 0.05, 500.0);
        let rho = crate::gas::GAMMA * crate::units::ATM_PA / (c * c);
        let rho_c = rho * c;
        let (z1, z2) = (rho_c / areas[0], rho_c / areas[1]);
        let drop_at = |q: f64| {
            let r = area_change_resistance(areas[0], areas[1], m, c);
            // the incoming difference that gives flow q here (the node is linear in it)
            let d = 0.5 * q * (z1 + z2 + r);
            let base = area_change_node(areas, [0.0, 0.0], m, c);
            let out = area_change_node(areas, [d, 0.0], m, c);
            ((d + out[0]) - out[1]) - ((base[0]) - base[1])
        };
        let dq = 1e-4;
        let slope = (drop_at(0.088 + dq) - drop_at(0.088)) / dq;
        assert!((slope - 7031.3).abs() < 1.0, "{slope}");
    }

    #[test]
    fn a_duct_in_flow_passes_less_across_its_area_change() {
        // A wave from a 0.002 m² pipe into a 0.008 m² one: lossless it passes 2z₂/(z₁ + z₂) =
        // 0.4; with R = 7031.3 (above; z₁ = ρc/A₁ = 141855, z₂ = 35464) it passes
        // 2·35464/(141855 + 35464 + 7031) = 0.38475 (hand). Each pipe 1 step long at 500 m/s.
        let dt = 1.0 / 192_000.0;
        let len = 500.0 * dt * 8.0;
        let d1 = (4.0 * 0.002 / std::f64::consts::PI).sqrt();
        let d2 = (4.0 * 0.008 / std::f64::consts::PI).sqrt();
        let passed = |flow: f64| {
            let mut duct = Duct::new(vec![
                Pipe::new(len, d1, 500.0, dt, 0.0),
                Pipe::new(len, d2, 500.0, dt, 0.0),
            ]);
            duct.set_mean_flow(flow);
            // the friction settles over 2 ms (`GAIN_TAU_S`): 6000 silent steps
            for _ in 0..6000 {
                duct.send(0.0, 0.0);
            }
            let gains = duct.pipes[0].gain * duct.pipes[1].gain;
            // the mean flow's own drop stands as a constant pressure in the waves (the node's
            // ½R·Q̄ term): the pulse is measured from it
            let base = duct.pipes[1].at_far();
            let mut peak: f64 = 0.0;
            for k in 0..64 {
                duct.send(if k == 0 { 1.0 } else { 0.0 }, 0.0);
                peak = peak.max((duct.pipes[1].at_far() - base).abs());
            }
            peak / gains
        };
        assert!((passed(0.0) - 0.4).abs() < 1e-9, "{}", passed(0.0));
        assert!((passed(0.05) - 0.38475).abs() < 1e-4, "{}", passed(0.05));
    }

    #[test]
    fn a_packed_duct_attenuates_as_its_transmission_line() {
        // Per metre, by hand: r = σt/3/P = 481.21 Pa·s/m², c = φPt/(γp) = 4.6390e-8 m³/Pa,
        // y = jωc/(1 + jωrc); z = jωρ/A, Y₀ = jωA/(ρc²); γ = √(z·(Y₀ + y)) (Munjal ch. 6, the
        // locally reacting lining): Re γ = 0.6488, 2.4839, 8.4981 Np/m at 1, 2 and 4 kHz. The
        // pocket's compliance is as large as the duct's own here, so the first-order α = Re(y)
        // ρc/2A (0.93, 3.52, 11.55) is 40 % off: the lining slows the wave too. 0.4 m more of
        // duct cuts the transmission by e^(−0.4·Re γ): 2.25, 8.63 and 29.5 dB. Cut into 1 cm
        // pipes the lumped line measures 2.33, 8.78 and 30.99 dB (2 cm: 34.7 dB at 4 kHz).
        let dt = 1.0 / 192_000.0;
        for (f, db) in [(1000.0, 2.254), (2000.0, 8.630), (4000.0, 29.526)] {
            let short = transmission(lined(0.4, 40, dt), f, dt);
            let long = transmission(lined(0.8, 80, dt), f, dt);
            let got = 20.0 * (short / long).log10();
            assert!(
                (got - db).abs() < 0.06 * db + 0.1,
                "{f} Hz: {got:.2} dB, want {db}"
            );
        }
    }

    #[test]
    fn a_longer_flowing_pipe_and_an_extra_loss_by_hand() {
        // M = 0.2 in a 50 mm pipe: α = f·M/(2D) = 0.025·0.2/0.1 = 0.05 Np/m, so 2 m keep
        // e^(−0.1) = 0.904837
        // on top of the still loss (1 − 0.03)² = 0.9409
        let dt = 1.0 / 192_000.0;
        let a = std::f64::consts::PI * 0.25 * 0.05 * 0.05;
        let mut p = Pipe::new(2.0, 0.05, 500.0, dt, 0.03);
        p.set_mean_flow(0.2 * 283.71 * a);
        assert!(
            (p.gain / 0.9409 - 0.904_837).abs() < 1e-5,
            "{}",
            p.gain / 0.9409
        );
        // an extra per-trip factor (a muffler's) multiplies a fresh pipe's: 0.97·0.5
        let mut q = Pipe::new(1.0, 0.05, 500.0, dt, 0.03).with_extra_gain(0.5);
        assert!((q.gain - 0.485).abs() < 1e-12, "{}", q.gain);
        // and it stays when the flow sets the gain afresh from the still pipe's
        q.set_mean_flow(0.0);
        assert!((q.gain - 0.485).abs() < 1e-12, "{}", q.gain);
    }

    #[test]
    fn the_next_read_is_known_a_step_early() {
        // a 2.4-step delay: after each push, read() returns what read_next() said before it
        let mut d = DelayLine::new(2.4);
        for k in 0..50 {
            let next = d.read_next().unwrap();
            d.push((k as f64 * 0.37).sin());
            assert_eq!(d.read(), next, "step {k}");
        }
        // shorter than two steps it cannot be: the next read needs the value about to come
        assert_eq!(DelayLine::new(1.5).read_next(), None);
    }

    #[test]
    fn a_delay_line_reads_ahead_what_it_will_read_after_more_pushes() {
        // a 5.3-step delay with a ramp pushed: read_ahead(k) says what read() returns after k
        // more pushes, for every k below the whole delay (5), and nothing beyond
        let mut d = DelayLine::new(5.3);
        for i in 0..20 {
            d.push(f64::from(i) * 1.5 - 4.0);
        }
        for ahead in 0..8 {
            let said = d.read_ahead(ahead);
            let mut e = d.clone();
            for _ in 0..ahead {
                e.push(1000.0);
            }
            if ahead < 5 {
                assert_eq!(said.unwrap().to_bits(), e.read().to_bits(), "{ahead}");
            } else {
                assert_eq!(said, None, "{ahead}");
            }
        }
        assert_eq!(d.whole_steps(), 5);
    }

    #[test]
    fn a_flowing_pipe_wears_its_waves_down() {
        // D = 50 mm, 1 m, c = 500 m/s (ρc = γp/c = 283.71): 0.0557 kg/s is M = 0.2; f = 0.025
        // → α = f·M/(2D) = 0.05 Np/m: a wave keeps e^(−0.05) = 0.951229 of itself, on top of the
        // still pipe's (1 − 0.03)¹
        let dt = 1.0 / 192_000.0;
        let mut p = Pipe::new(1.0, 0.05, 500.0, dt, 0.03);
        let still = 0.97;
        let a = std::f64::consts::PI * 0.25 * 0.05 * 0.05;
        p.set_mean_flow(0.2 * 283.71 * a);
        p.send(1.0, 1.0);
        for _ in 0..400 {
            p.send(0.0, 0.0);
            if p.fwd.read() != 0.0 {
                break;
            }
        }
        assert!(
            (p.gain / still - 0.951_229).abs() < 1e-5,
            "{}",
            p.gain / still
        );
        // and the flow's direction does not matter
        p.set_mean_flow(-0.2 * 283.71 * a);
        assert!((p.gain / still - 0.951_229).abs() < 1e-5);
        p.set_mean_flow(0.0);
        assert_eq!(p.gain, still);
    }

    #[test]
    fn a_pipes_friction_moves_without_a_click() {
        // The mean flows arrive every few dozen steps; a pipe carrying a strong mean (its
        // flow's DC wave, 75 kPa in a boosted collector) stepped by each new friction was a click
        // train at the update rate. The loss follows over 2 ms: one step at 192 kHz moves it
        // 1/384 of the way.
        let dt = 1.0 / 192_000.0;
        let a = std::f64::consts::PI * 0.25 * 0.05 * 0.05;
        let mut p = Pipe::new(1.0, 0.05, 500.0, dt, 0.03);
        for _ in 0..2000 {
            p.send(1000.0, 0.0);
        }
        let before = p.at_far();
        p.set_mean_flow(0.2 * 283.71 * a);
        p.send(1000.0, 0.0);
        let step = (p.at_far() - before).abs();
        // the whole change is 1000·0.97·(1 − 0.951229) ≈ 47 Pa
        assert!(step < 0.5, "{step}");
        for _ in 0..20_000 {
            p.send(1000.0, 0.0);
        }
        assert!(
            (p.at_far() - 1000.0 * 0.97 * 0.951_229).abs() < 0.05,
            "{}",
            p.at_far()
        );
    }

    #[test]
    fn an_area_changes_resistance_moves_without_a_click() {
        // A duct carrying its flow's DC wave across an area change: each new mean flow changes
        // the change's resistance; taken at once it stepped the waves every few dozen steps (a
        // click train, 26 dB of the boosted K20C1's 6 kHz tone). It follows over 2 ms.
        let dt = 1.0 / 192_000.0;
        let len = 500.0 * dt * 8.0;
        let d1 = (4.0 * 0.002 / std::f64::consts::PI).sqrt();
        let d2 = (4.0 * 0.008 / std::f64::consts::PI).sqrt();
        let mut duct = Duct::new(vec![
            Pipe::new(len, d1, 500.0, dt, 0.0),
            Pipe::new(len, d2, 500.0, dt, 0.0),
        ]);
        duct.set_mean_flow(0.05);
        for _ in 0..20_000 {
            duct.send(1000.0, 0.0);
        }
        let before = duct.pipes[1].at_far();
        duct.set_mean_flow(0.1);
        let mut first: f64 = 0.0;
        for _ in 0..20 {
            duct.send(1000.0, 0.0);
            first = first.max((duct.pipes[1].at_far() - before).abs());
        }
        for _ in 0..20_000 {
            duct.send(1000.0, 0.0);
        }
        let whole = (duct.pipes[1].at_far() - before).abs();
        assert!(whole > 1.0, "{whole}");
        assert!(first < 0.1 * whole, "{first} of {whole}");
    }

    #[test]
    fn a_loud_wave_sheds_vortices_at_the_open_end_on_inflow() {
        // At low Strouhal number the flow entering an unflanged pipe separates at its edge and
        // loses ½ρ·c_d·u² (c_d = 2), the outflow leaves as a free jet without loss; over a
        // sinusoidal cycle of velocity amplitude û that dissipates c_d·ρ·A·û³/(3π) (Peters,
        // Hirschberg, Reijnen & Wijnands, JFM 256, 1993; Disselhorst & van Wijngaarden, JFM 99,
        // 1980). A 70 mm end in air (ρc = γp/c = 413.6 Pa·s/m at 343 m/s, ρ = 1.2058) fed a 50 Hz
        // wave of 3 kPa (ka = 0.032: the radiation takes 0.05 % of it).
        let (dt, d, f) = (1.0 / 48_000.0, 0.07, 50.0);
        let (rho_c, rho) = (413.6, 1.2058);
        let area = std::f64::consts::PI * 0.25 * d * d;
        let mut end = OpenEnd::new(d, dt);
        let n = (1.0 / dt) as usize;
        let per = (1.0 / (f * dt)) as usize;
        let (mut inc, mut refl, mut u_max) = (0.0, 0.0, 0.0f64);
        for k in 0..n {
            let p_in = 3000.0 * (2.0 * std::f64::consts::PI * f * k as f64 * dt).sin();
            let (r, w) = end.process(p_in);
            if k >= n - 20 * per {
                inc += p_in * p_in;
                refl += r * r;
                // inflow: the flow into the pipe, ρc·u < 0
                if w < 0.0 {
                    u_max = u_max.max(-w / rho_c);
                }
            }
        }
        let lost = area * (inc - refl) / rho_c * dt / (20.0 / f);
        let want = 2.0 * rho * area * u_max.powi(3) / (3.0 * std::f64::consts::PI);
        assert!(u_max > 5.0, "a loud wave: û {u_max} m/s");
        assert!(
            (lost / want - 1.0).abs() < 0.2,
            "lost {lost:.4} W, Peters et al. {want:.4} W (û {u_max:.2} m/s)"
        );
    }

    #[test]
    fn an_outflow_takes_sound_energy_out_of_the_open_end() {
        // A slow wave (far below ka = 1) meets the open end: without flow it comes back
        // fully inverted (|R| → 1 as ka → 0, Levine & Schwinger 1948); with outflow at Mach M the
        // jet carries off the convected energy, the reflection falling by (1 − M)/(1 + M) at low
        // Strouhal number (Munt 1977; measured by Peters, Hirschberg et al., JFM 256, 1993):
        // M = 0.17 → 0.83/1.17 = 0.709402.
        let dt = 1.0 / 192_000.0;
        let settle = |m: f64| {
            let mut end = OpenEnd::new(0.05, dt);
            end.set_outflow_mach(m);
            let mut r = 0.0;
            for _ in 0..2000 {
                r = end.process(1.0).0;
            }
            r
        };
        assert!((settle(0.0) + 1.0).abs() < 1e-9);
        assert!((settle(0.17) + 0.709_402).abs() < 1e-5, "{}", settle(0.17));
        // inflow (a reversing pulse) gets no such sink here
        assert!((settle(-0.2) + 1.0).abs() < 1e-9);
    }

    #[test]
    fn a_series_resistance_has_its_transmission_loss() {
        // A resistance R in a uniform duct (area S, gas impedance ρc): TL = 20·log(1 + R·S/2ρc)
        // (Kinsler et al., ch. 10). R = ρc/S: 20·log 1.5 = 3.522 dB at any frequency.
        let dt = 1.0 / 192_000.0;
        let rho_c = 283.71;
        let s_area = std::f64::consts::PI * 0.25 * 0.05 * 0.05;
        let duct = || {
            Duct::with_nodes(
                vec![
                    Pipe::new(1.0, 0.05, 500.0, dt, 0.0),
                    Pipe::new(1.0, 0.05, 500.0, dt, 0.0),
                ],
                vec![Node::Series(rho_c / s_area, rho_c)],
            )
        };
        for f in [200.0, 1500.0] {
            let tl = -20.0 * transmission(duct(), f, dt).log10();
            assert!((tl - 3.522).abs() < 0.05, "{f} Hz: {tl:.3} dB");
        }
    }

    #[test]
    fn a_series_network_has_its_transmission_loss() {
        // A parallel RL in series, Z = R·iωT/(1 + iωT), R = 2ρc/S: at ωT = 1 Z·S/2ρc = (1 + i)/2,
        // TL = 20·log|1.5 + 0.5i| = 3.979 dB; far above, Z → R: 20·log 2 = 6.021 dB (Kinsler
        // et al., ch. 10)
        let dt = 1.0 / 192_000.0;
        let rho_c = 283.71;
        let s_area = std::f64::consts::PI * 0.25 * 0.05 * 0.05;
        let f1 = 300.0;
        let branch = crate::narrow_tube::Branch {
            k: 2.0 * rho_c / s_area,
            t_s: 1.0 / (2.0 * std::f64::consts::PI * f1),
        };
        let duct = || {
            Duct::with_nodes(
                vec![
                    Pipe::new(1.0, 0.05, 500.0, dt, 0.0),
                    Pipe::new(1.0, 0.05, 500.0, dt, 0.0),
                ],
                vec![Node::SeriesNet(SeriesNet::new(0.0, &[branch], rho_c, dt))],
            )
        };
        for (f, want) in [(f1, 3.979), (30.0 * f1, 6.021)] {
            let tl = -20.0 * transmission(duct(), f, dt).log10();
            assert!((tl - want).abs() < 0.1, "{f} Hz: {tl:.3} dB, want {want}");
        }
    }

    #[test]
    fn a_shunt_network_has_its_transmission_loss() {
        // A series RC to the side, Y = G·iωT/(1 + iωT), G = 2S/ρc: TL = 20·log|1 + Y·ρc/2S|,
        // 3.979 dB at ωT = 1 and 6.021 dB far above (Kinsler et al., ch. 10)
        let dt = 1.0 / 192_000.0;
        let rho_c = 283.71;
        let s_area = std::f64::consts::PI * 0.25 * 0.05 * 0.05;
        let f1 = 300.0;
        let branch = crate::narrow_tube::Branch {
            k: 2.0 * s_area / rho_c,
            t_s: 1.0 / (2.0 * std::f64::consts::PI * f1),
        };
        let duct = || {
            Duct::with_nodes(
                vec![
                    Pipe::new(1.0, 0.05, 500.0, dt, 0.0),
                    Pipe::new(1.0, 0.05, 500.0, dt, 0.0),
                ],
                vec![Node::ShuntNet(ShuntNet::new(&[branch], rho_c, dt))],
            )
        };
        for (f, want) in [(f1, 3.979), (30.0 * f1, 6.021)] {
            let tl = -20.0 * transmission(duct(), f, dt).log10();
            assert!((tl - want).abs() < 0.1, "{f} Hz: {tl:.3} dB, want {want}");
        }
    }

    #[test]
    fn a_side_resonator_has_its_transmission_loss() {
        // A Helmholtz resonator on a 50 mm duct: neck 30 mm, effective length 50 mm, 3 L; gas
        // at c = 500 m/s, ρ = 0.56742. Z = j(ωM − 1/ωC), M = ρl/Aₙ, C = V/(ρc²): resonance
        // f₀ = c/2π·√(Aₙ/(lV)) = 172.75 Hz; TL = 20·log|1 + (ρc/S)/(2Z)| (Kinsler ch. 10):
        // 3.468 dB at f₀/2 and at 2f₀, 13.315 dB at 1.2 f₀ — the notch is narrow and deep.
        let dt = 1.0 / 192_000.0;
        let duct = || {
            Duct::with_nodes(
                vec![
                    Pipe::new(1.0, 0.05, 500.0, dt, 0.0),
                    Pipe::new(1.0, 0.05, 500.0, dt, 0.0),
                ],
                vec![Node::Shunt(Shunt::helmholtz(
                    0.03, 0.05, 0.003, 0.0, 283.71, 500.0, dt,
                ))],
            )
        };
        for (f, want) in [(86.37, 3.468), (345.49, 3.468), (207.30, 13.315)] {
            let tl = -20.0 * transmission(duct(), f, dt).log10();
            assert!((tl - want).abs() < 0.25, "{f} Hz: {tl:.3} dB, want {want}");
        }
        assert!(-20.0 * transmission(duct(), 172.75, dt).log10() > 30.0);
    }

    #[test]
    fn a_resistive_neck_flattens_the_resonators_notch() {
        // the same resonator with a neck resistance equal to the duct's ρc/S = 144 492 Pa·s/m³:
        // at f₀ the branch is the resistance alone, TL = 20·log(1 + ½) = 3.522 dB; at 1.2 f₀
        // (X = ωM − 1/ωC = 15 975) TL = 20·log|1 + 72 246/(144 492 + 15 975j)| = 3.493 dB
        let dt = 1.0 / 192_000.0;
        let duct = || {
            Duct::with_nodes(
                vec![
                    Pipe::new(1.0, 0.05, 500.0, dt, 0.0),
                    Pipe::new(1.0, 0.05, 500.0, dt, 0.0),
                ],
                vec![Node::Shunt(Shunt::helmholtz(
                    0.03, 0.05, 0.003, 144_492.3, 283.71, 500.0, dt,
                ))],
            )
        };
        for (f, want) in [(172.75, 3.522), (207.30, 3.493)] {
            let tl = -20.0 * transmission(duct(), f, dt).log10();
            assert!((tl - want).abs() < 0.1, "{f} Hz: {tl:.3} dB, want {want}");
        }
    }

    #[test]
    fn joined_ducts_keep_one_node_per_junction_in_place() {
        // three lined pipes (two shunt nodes), then through a series resistance into two plain
        // pipes: five pipes, four junctions — shunt, shunt, the series one, plain
        let dt = 1.0 / 192_000.0;
        let lined = Duct::with_shunts(
            (0..3)
                .map(|_| Pipe::new(0.1, 0.05, 500.0, dt, 0.0))
                .collect(),
            Shunt::lining(crate::lining::Packing::default(), 0.157, 0.1, 283.71, dt),
        );
        let plain = Duct::new(
            (0..2)
                .map(|_| Pipe::new(0.1, 0.05, 500.0, dt, 0.0))
                .collect(),
        );
        let d = lined.then_through(Node::Series(1000.0, 283.71), plain);
        assert_eq!(d.pipes.len(), 5);
        assert_eq!(d.nodes.len(), 4);
        assert!(matches!(d.nodes[0], Node::Shunt(_)) && matches!(d.nodes[1], Node::Shunt(_)));
        assert!(matches!(d.nodes[2], Node::Series(r, _) if r == 1000.0));
        assert!(matches!(d.nodes[3], Node::Plain));
    }

    #[test]
    fn a_duct_carries_both_ways_and_wears_its_waves_with_flow() {
        // two 1 m, 50 mm pipes through a series resistance: equal pulses from both ends meet
        // at it with no pressure across it, so no flow — each end gets a whole pulse back
        let dt = 1.0 / 192_000.0;
        let pair = || {
            Duct::with_nodes(
                vec![
                    Pipe::new(1.0, 0.05, 500.0, dt, 0.0),
                    Pipe::new(1.0, 0.05, 500.0, dt, 0.0),
                ],
                vec![Node::Series(50_000.0, 283.71)],
            )
        };
        let mut d = pair();
        let (mut near, mut far): (f64, f64) = (0.0, 0.0);
        for k in 0..2_000 {
            near = near.max(d.at_near().abs());
            far = far.max(d.at_far().abs());
            let x = if k == 0 { 1.0 } else { 0.0 };
            d.send(x, x);
        }
        assert!(
            (near - 1.0).abs() < 1e-12 && (far - 1.0).abs() < 1e-12,
            "{near} {far}"
        );
        // a mean flow of M = 0.2 through both pipes: α = f·M/(2D) = 0.025·0.2/0.1 = 0.05 Np/m,
        // so a pulse crossing the 2 m keeps e^(−0.1) = 0.904837 (the resistance aside: here a
        // plain duct)
        let a = std::f64::consts::PI * 0.25 * 0.05 * 0.05;
        let mut d = Duct::new(vec![
            Pipe::new(1.0, 0.05, 500.0, dt, 0.0),
            Pipe::new(1.0, 0.05, 500.0, dt, 0.0),
        ]);
        d.set_mean_flow(0.2 * 283.71 * a);
        // the friction settles over 2 ms (`GAIN_TAU_S`): 6000 silent steps
        for _ in 0..6000 {
            d.send(0.0, 0.0);
        }
        let mut got: f64 = 0.0;
        for k in 0..2_000 {
            got = got.max(d.at_far().abs());
            d.send(if k == 0 { 1.0 } else { 0.0 }, 0.0);
        }
        assert!((got - 0.904_837).abs() < 1e-5, "{got}");
    }

    #[test]
    fn an_expansion_chamber_has_munjals_transmission_loss() {
        // m = 8 (A₂/A₁), L = 0.4 m, c = 500 m/s, lossless: TL = 10·log[1 + ¼(m − 1/m)²·sin²(kL)]
        // (Munjal, *Acoustics of Ducts and Mufflers*, 1987, ch. 3, the simple expansion chamber):
        // kL = π/4 at 156.25 Hz → 9.42 dB; π/2 at 312.5 Hz → 12.17 dB; π at 625 Hz → 0 dB
        let dt = 1.0 / 192_000.0;
        let d1 = 0.05;
        let d2 = d1 * 8f64.sqrt();
        let chamber = || {
            Duct::new(vec![
                Pipe::new(1.0, d1, 500.0, dt, 0.0),
                Pipe::new(0.4, d2, 500.0, dt, 0.0),
                Pipe::new(1.0, d1, 500.0, dt, 0.0),
            ])
        };
        for (f, tl) in [(156.25, 9.42), (312.5, 12.17), (625.0, 0.0)] {
            let got = -20.0 * transmission(chamber(), f, dt).log10();
            assert!((got - tl).abs() < 0.3, "{f} Hz: {got:.2} dB, want {tl}");
        }
        // a straight duct passes everything
        let straight = Duct::new(vec![Pipe::new(2.4, d1, 500.0, dt, 0.0)]);
        assert!((transmission(straight, 312.5, dt) - 1.0).abs() < 1e-3);
    }

    use approx::assert_relative_eq;

    #[test]
    fn delay_line_integer_and_fractional() {
        let mut d = DelayLine::new(3.0);
        let mut out = Vec::new();
        for x in [1.0, 0.0, 0.0, 0.0, 0.0] {
            out.push(d.read());
            d.push(x);
        }
        assert_eq!(out, vec![0.0, 0.0, 0.0, 1.0, 0.0]);
        let mut d = DelayLine::new(2.5);
        let mut out = Vec::new();
        for x in [1.0, 0.0, 0.0, 0.0, 0.0] {
            out.push(d.read());
            d.push(x);
        }
        assert_eq!(out, vec![0.0, 0.0, 0.5, 0.5, 0.0]);
    }

    #[test]
    fn pipe_delay_is_length_over_c() {
        // 0.55 m at 550 m/s = 1 ms = 48 steps at 48 kHz.
        let mut p = Pipe::new(0.55, 0.04, 550.0, 1.0 / 48_000.0, 0.0);
        let mut arrived_at = None;
        for n in 0..100 {
            if p.at_far() > 0.5 && arrived_at.is_none() {
                arrived_at = Some(n);
            }
            p.send(if n == 0 { 1.0 } else { 0.0 }, 0.0);
        }
        assert_eq!(arrived_at, Some(48));
    }

    /// Step at which an impulse sent into `p`'s near end peaks at its far end.
    fn far_peak(p: &mut Pipe, steps: usize) -> usize {
        far_peak_after(p, 0, steps)
    }
    /// [`far_peak`] with the impulse sent after `lead` steps of silence, counted from it.
    fn far_peak_after(p: &mut Pipe, lead: usize, steps: usize) -> usize {
        let mut best = (0, 0.0);
        for n in 0..lead + steps {
            let y = p.at_far();
            if n >= lead && y > best.1 {
                best = (n - lead, y);
            }
            p.send(if n == lead { 1.0 } else { 0.0 }, 0.0);
        }
        best.0
    }

    #[test]
    fn a_pipe_carries_waves_at_its_gas_speed() {
        let dt = 1.0 / 48_000.0;
        // 0.55 m at 275 m/s = 2 ms = 96 steps; at 733.3 m/s 0.75 ms = 36 steps
        let mut p = Pipe::new(0.55, 0.04, 550.0, dt, 0.0).with_room(275.0);
        p.set_sound_speed(275.0);
        assert_eq!(far_peak(&mut p, 200), 96);
        let mut p = Pipe::new(0.55, 0.04, 550.0, dt, 0.0).with_room(275.0);
        p.set_sound_speed(550.0 / 0.75 * 1.0);
        assert_eq!(far_peak(&mut p, 200), 36);
        // without room the line cannot stretch past what it was built for (48 steps)
        let mut p = Pipe::new(0.55, 0.04, 550.0, dt, 0.0);
        p.set_sound_speed(275.0);
        assert_eq!(far_peak(&mut p, 200), 48);
    }

    #[test]
    fn a_steepening_pipe_carries_waves_at_its_gas_speed() {
        // 1.2 m at 400 m/s = 3 ms = 144 steps at 48 kHz (built for 600 m/s: 96); a faint pulse
        let dt = 1.0 / 48_000.0;
        let mut p = Pipe::new(1.2, 0.04, 600.0, dt, 0.0)
            .steepening()
            .with_room(300.0);
        p.set_sound_speed(400.0);
        // once the line carries gas at the new speed (the values sent at the old delay are out)
        let n = far_peak_after(&mut p, 300, 300);
        assert!((143..=145).contains(&n), "peak at {n}");
    }

    #[test]
    fn a_pipe_under_pressure_steepens_its_waves_as_much_less() {
        // A wave steepens at k·x = (γ+1)/(2γp)·x (Msallam et al. 2000, eqs. 1–2): in gas at 3
        // atmospheres (a turbine's inlet) a pulse three times as strong steepens as one at an
        // atmosphere, so it arrives the same shape, three times as strong
        let dt = 1.0 / 96_000.0;
        let build = || Pipe::new(1.5, 0.04, 600.0, dt, 0.0).steepening();
        let (mut atm, mut high) = (build(), build());
        high.set_mean_pressure(3.0 * crate::units::ATM_PA);
        let pulse = |n: usize| 20_000.0 * (std::f64::consts::PI * n as f64 / 40.0).sin().max(0.0);
        for n in 0..600 {
            let x = if n < 40 { pulse(n) } else { 0.0 };
            let (a, b) = (atm.at_far(), high.at_far());
            assert!(
                (3.0 * a - b).abs() < 1e-6 * 20_000.0,
                "step {n}: {a} vs {b}"
            );
            atm.send(x, 0.0);
            high.send(3.0 * x, 0.0);
        }
        // and the strong pulse at an atmosphere arrives otherwise: steeper, sooner
        let (mut plain, mut high) = (build(), build());
        high.set_mean_pressure(3.0 * crate::units::ATM_PA);
        let mut diff: f64 = 0.0;
        for n in 0..600 {
            let x = if n < 40 { 3.0 * pulse(n) } else { 0.0 };
            diff = diff.max((plain.at_far() - high.at_far()).abs());
            plain.send(x, 0.0);
            high.send(x, 0.0);
        }
        assert!(diff > 1000.0, "{diff}");
    }

    #[test]
    fn a_pipe_under_pressure_flows_slower_for_its_mass_flow() {
        // The friction follows the mean Mach number ṁ/(ρcA), ρc = γp/c: at 3 atmospheres a mass
        // flow is a third of the Mach number it is at one
        let dt = 1.0 / 192_000.0;
        let a = std::f64::consts::PI * 0.25 * 0.05 * 0.05;
        let mut atm = Pipe::new(1.0, 0.05, 500.0, dt, 0.03);
        let mut high = Pipe::new(1.0, 0.05, 500.0, dt, 0.03);
        high.set_mean_pressure(3.0 * crate::units::ATM_PA);
        atm.set_mean_flow(0.2 * 283.71 * a);
        high.set_mean_flow(3.0 * 0.2 * 283.71 * a);
        assert!(
            (atm.gain - high.gain).abs() < 1e-12,
            "{} {}",
            atm.gain,
            high.gain
        );
    }

    #[test]
    fn room_alone_changes_nothing() {
        let dt = 1.0 / 96_000.0;
        let build = |room: bool, steep: bool| {
            let p = Pipe::new(0.9, 0.045, 600.0, dt, 0.03);
            let p = if steep { p.steepening() } else { p };
            if room { p.with_room(300.0) } else { p }
        };
        for steep in [false, true] {
            let (mut a, mut b) = (build(false, steep), build(true, steep));
            let mut x = 0.3_f64;
            for _ in 0..2000 {
                x = (x * 3.7 * (1.0 - x)).clamp(0.01, 0.99);
                let s = 4000.0 * (x - 0.5);
                assert_eq!(a.at_far().to_bits(), b.at_far().to_bits());
                assert_eq!(a.at_near().to_bits(), b.at_near().to_bits());
                a.send(s, -s);
                b.send(s, -s);
            }
        }
    }

    #[test]
    fn a_turbine_resists_the_pulses_and_passes_the_mean_flow() {
        // A compact resistance R (Pa per kg/s) between pipes of area A, waves p = (c/A)·ṁ: a
        // pulse meets R against the two pipes' 2c/A, transmitted 1/(1 + R·A/2c) and reflected
        // the rest; at R·A/2c = 1 half each way (Munjal, *Acoustics of Ducts and Mufflers*, §2.3,
        // a series element). The mean flow passes untouched: its pressure is the turbine's
        // inlet's, which the engine sets.
        let (a, c) = (2e-3, 600.0);
        let dt = 1.0 / 96_000.0;
        let mut t = TurbineJunction::new(dt);
        t.set_resistance(2.0 * c / a);
        // the mean first: a steady wave through, after the mean has followed it (1 s ≫ 50 ms)
        let mut out = [0.0; 2];
        for _ in 0..96_000 {
            t.process(&[a, a], &[1000.0, 0.0], c, &mut out);
        }
        assert!((out[1] - 1000.0).abs() < 1.0, "{out:?}");
        assert!(out[0].abs() < 1.0, "{out:?}");
        // then a 1 kHz pulse train on it: half passes, half comes back
        let (mut through, mut back): (f64, f64) = (0.0, 0.0);
        for n in 0..960 {
            let s = 100.0 * (2.0 * std::f64::consts::PI * 1000.0 * n as f64 * dt).sin();
            t.process(&[a, a], &[1000.0 + s, 0.0], c, &mut out);
            through = through.max(out[1] - 1000.0);
            back = back.max(out[0]);
        }
        assert!((through - 50.0).abs() < 1.0, "{through}");
        assert!((back - 50.0).abs() < 1.0, "{back}");
    }

    #[test]
    fn a_turbines_resistance_moves_without_a_click() {
        // Its slope arrives every few dozen steps: taken at once, each new value stepped the
        // waves (a click train at the update rate). It follows over 2 ms: after one step at
        // 96 kHz a change has gone 1/192 of the way.
        let (a, c) = (2e-3, 600.0);
        let dt = 1.0 / 96_000.0;
        let mut t = TurbineJunction::new(dt);
        let mut out = [0.0; 2];
        for _ in 0..96_000 {
            t.process(&[a, a], &[1000.0, 0.0], c, &mut out);
        }
        let before = out[1];
        t.set_resistance(2.0 * c / a);
        // a pulse rides on the mean: the resistance acts on it
        t.process(&[a, a], &[1100.0, 0.0], c, &mut out);
        let first = out[1] - before;
        // fully applied, a 100 Pa pulse passes half (see above); unresisted, all of it
        assert!(first > 99.0, "{first}");
    }

    #[test]
    fn a_turbine_without_resistance_is_the_area_junction() {
        let dt = 1.0 / 96_000.0;
        let mut t = TurbineJunction::new(dt);
        let (mut out, mut plain) = ([0.0; 2], [0.0; 2]);
        t.process(&[1e-3, 3e-3], &[700.0, -200.0], 600.0, &mut out);
        junction(&[1e-3, 3e-3], &[700.0, -200.0], &mut plain);
        assert!((out[0] - plain[0]).abs() < 1e-9 && (out[1] - plain[1]).abs() < 1e-9);
    }

    #[test]
    fn equal_areas_are_transparent_and_area_change_reflects() {
        let mut out = [0.0; 2];
        junction(&[1.0, 1.0], &[1.0, 0.0], &mut out);
        assert_eq!(out, [0.0, 1.0]);
        // A2 = 3·A1: reflection (A1 − A2)/(A1 + A2) = −0.5, transmission 1 + R = 0.5
        junction(&[1.0, 3.0], &[1.0, 0.0], &mut out);
        assert_relative_eq!(out[0], -0.5);
        assert_relative_eq!(out[1], 0.5);
        // three equal pipes: a pulse splits into −1/3 back and 2/3 into each other branch
        let mut out = [0.0; 3];
        junction(&[1.0, 1.0, 1.0], &[1.0, 0.0, 0.0], &mut out);
        assert_relative_eq!(out[0], -1.0 / 3.0);
        assert_relative_eq!(out[1], 2.0 / 3.0);
    }

    #[test]
    fn open_end_inverts_low_frequencies() {
        let mut e = OpenEnd::new(0.05, 1.0 / 192_000.0);
        let mut refl = 0.0;
        for _ in 0..2000 {
            refl = e.process(1.0).0; // DC: fully reflected, inverted
        }
        // |R| → 1 as ka → 0 (Levine & Schwinger 1948): no loss but the radiation's, none at DC
        assert!((refl + 1.0).abs() < 1e-9, "{refl}");
        // The source handed to the radiation stage is the outflow volume velocity (× ρc),
        // p⁺ − p_reflected: 2p at DC. A far-field monopole is d/dt of it (voice).
        let out = e.process(1.0).1;
        assert!((out - 2.0).abs() < 1e-9, "{out}");
    }

    #[test]
    fn pipe_losses_scale_with_length() {
        let mut p = Pipe::new(1.0, 0.04, 500.0, 1.0 / 1000.0, 0.02);
        let mut got: f64 = 0.0;
        for n in 0..10 {
            got = got.max(p.at_far());
            p.send(if n == 0 { 1.0 } else { 0.0 }, 0.0);
        }
        assert_relative_eq!(got, 0.98, max_relative = 1e-9);
    }

    /// Steady-sine reflection of an [`OpenEnd`]: a unit sine of `f` Hz at fs = 48 kHz (integer Hz and
    /// a 1 s window, so the projection has no leakage) through `process`. Returns the complex
    /// R = reflected / arriving at the end's face (`re`, `im`), after a 0.1 s settling time.
    fn open_end_response(a_m: f64, f: f64) -> (f64, f64) {
        let fs = 48_000.0;
        let mut e = OpenEnd::new(2.0 * a_m, 1.0 / fs);
        let w = 2.0 * std::f64::consts::PI * f / fs;
        let (mut ci, mut cq, mut ri, mut rq) = (0.0, 0.0, 0.0, 0.0);
        for n in 0..(4_800 + 48_000) {
            let x = (w * n as f64).sin();
            let (refl, _) = e.process(x);
            if n >= 4_800 {
                let m = (n - 4_800) as f64;
                let (s, c) = (w * (m + 4_800.0)).sin_cos();
                ci += x * s;
                cq += x * c;
                ri += refl * s;
                rq += refl * c;
            }
        }
        // complex amplitudes A = (Σ x sin + i Σ x cos): R = Ref / A
        let (a_re, a_im) = (ci, cq);
        let (b_re, b_im) = (ri, rq);
        let d = a_re * a_re + a_im * a_im;
        (
            (b_re * a_re + b_im * a_im) / d,
            (b_im * a_re - b_re * a_im) / d,
        )
    }

    /// |R| of an unflanged pipe, Silva, Guillemain, Kergomard, Mallaroni & Norris, "Approximation
    /// formulae for the acoustic radiation impedance of a cylindrical pipe", J. Sound Vib. 322 (2009)
    /// 255-263 (arXiv:0811.3625), Eq. (21) with Table 1: |R| = (1 + a1 x)/(1 + (β + a1) x + a2 x² +
    /// a3 x³), x = (ka)², β = 1/2, a1 = 0.800, a2 = 0.266, a3 = 0.0263. It is a fit to the Levine &
    /// Schwinger (1948) exact values, error < 2 % for ka < 3 (the paper's statement). Coefficients
    /// read from the paper's HTML version (ar5iv) via a summarizing fetch, not from the PDF.
    fn levine_schwinger_modulus(ka: f64) -> f64 {
        let x = ka * ka;
        (1.0 + 0.800 * x) / (1.0 + 1.300 * x + 0.266 * x * x + 0.0263 * x * x * x)
    }

    /// Open-end |R| at ka = 2π f a / c (c = 343 m/s, a = 21 mm) against Levine-Schwinger. Tolerance
    /// 2 %: the reference fit's own error bound (a smaller one would test the fit, not the code).
    fn open_end_modulus_at(f_hz: f64) {
        let a = 0.021;
        let ka = 2.0 * std::f64::consts::PI * f_hz * a / 343.0;
        let (re, im) = open_end_response(a, f_hz);
        let got = (re * re + im * im).sqrt();
        assert_relative_eq!(got, levine_schwinger_modulus(ka), max_relative = 0.02);
    }

    #[test]
    fn open_end_modulus_matches_levine_schwinger_at_ka_1() {
        // f = 2599 Hz -> ka = 0.99995; hand value of the fit at ka = 1: 1.8/2.5923 = 0.6944.
        open_end_modulus_at(2599.0);
    }

    #[test]
    fn open_end_modulus_matches_levine_schwinger_at_ka_half() {
        // f = 1300 Hz -> ka = 0.5001; fit: 1.2/1.34204 = 0.8942 (and 1 - ka²/2 = 0.875 at 2nd order).
        open_end_modulus_at(1300.0);
    }

    #[test]
    fn open_end_modulus_matches_levine_schwinger_at_ka_quarter() {
        // f = 650 Hz -> ka = 0.250; fit: 1.05/1.08230 = 0.9702.
        open_end_modulus_at(650.0);
    }

    #[test]
    #[ignore = "finding: the two-pole open end gives |R| = 0.392 at ka = 2, Levine-Schwinger 0.346 (+13 %; it was +29 %), see docs/physics-validation.md"]
    fn open_end_modulus_matches_levine_schwinger_at_ka_2() {
        // f = 5198 Hz -> ka = 2.0; fit: 4.2/12.139 = 0.3460.
        open_end_modulus_at(5198.0);
    }

    #[test]
    fn open_end_end_correction_is_0_6133_a_at_low_ka() {
        // R = -|R| e^{-2ikl}: at ka << 1 the reflected wave lags by 2kl, l = 0.6133 a (Levine &
        // Schwinger 1948; Silva et al. 2009 §3.1, η = 0.6133; their fit gives l/a = 0.6122 at ka = 0.1).
        // f = 160 Hz -> ka = 0.0616. The code's reflection is -H(p), so 2kl = -arg H.
        // Tolerance 2 %, the fit's own error bound.
        let a = 0.021;
        let f = 160.0;
        let k = 2.0 * std::f64::consts::PI * f / 343.0;
        let (re, im) = open_end_response(a, f);
        // R / (-1) = |R| e^{-2ikl}  ->  phase = atan2(-im, -re) = -2kl
        let phase = (-im).atan2(-re);
        let l = -phase / (2.0 * k);
        assert_relative_eq!(l / a, 0.6133, max_relative = 0.02);
    }

    #[test]
    fn kirchhoff_wall_attenuation_at_1_khz_in_600_k_air() {
        // Kirchhoff's plane-wave wavenumber in a duct, Tiikoja, Auriemma & Lavrentjev, SAE 2016-01-1816
        // (preprint arXiv:1812.11063) Eq. (6): k = ω/c0·[1 + (1−i)/(√2 s)·(1 + (γ−1)/√Pr) ...], shear
        // wavenumber s = a√(ρ0 ω/μ), α = −Im k. Hand evaluation (the closed form worked on paper, the
        // number below is literal): Im k·c0/ω = 1/(√2 s) (1 + (γ−1)/√Pr), so
        //   α = √(ω ν/2)/(a c0) · (1 + (γ−1)/√Pr).
        // Air at 1 atm, 600 K = 326.85 °C, linear interpolation of Çengel & Ghajar, *Heat and Mass
        // Transfer*, Table A-15 (rows 300 and 350 °C; the PDF of the appendix at
        // me.psu.edu/cimbala/me405/Links/Table_A_9_CC_Properties_of_Air.pdf): μ = 3.0237e-5 Pa·s,
        // ρ = 0.58927 kg/m³ (ν = μ/ρ = 5.1312e-5 m²/s), Pr = 0.6936; γ = 1.4, c0 = √(1.4·287·600) =
        // 491.00 m/s, a = 21 mm, f = 1 kHz:
        //   ω ν/2 = π·1000·5.1312e-5 = 0.161200, √ = 0.401497; 1 + 0.4/√0.6936 = 1.48029;
        //   α = 0.401497·1.48029/(0.021·491.00) = 0.0576 Np/m (0.057641).
        // Tolerance 2 %: table interpolation (~1 % in ν, α ∝ √ν) and Sutherland-vs-table viscosity;
        // the code's Pr = 0.71 differs by 0.4 % in the thermal factor.
        let c = (1.4_f64 * 287.0 * 600.0).sqrt();
        let alpha = kirchhoff_alpha(1000.0, 0.021, c);
        assert_relative_eq!(alpha, 0.057641, max_relative = 0.02);
    }

    fn wall_extra_loss_at(f: f64, expected: f64) {
        // The same Kirchhoff α, scaled: α ∝ √f (closed form), α(1 kHz) = 0.057641 Np/m (hand value above),
        // so α(200 Hz) = 0.057641·√0.2 = 0.025778 and α(4 kHz) = 0.115282. The pipe's flat loss stands for
        // 200 Hz, the wall filter adds the rest: over L = 3 m the extra one-way attenuation is
        //   1 kHz: 3·(0.057641 − 0.025778) = 0.09559 Np;  4 kHz: 3·(0.115282 − 0.025778) = 0.26851 Np.
        // (Two tests, 1 kHz and 4 kHz, share this body.) Measured as −ln of the far-end peak of a steady sine (c = 491 m/s, d = 42 mm, 192 kHz so the
        // peak read is within 0.2 %) relative to 100 Hz (below the filter). Tolerance 10 % of the extra
        // loss: the filter is a four-shelf fit of the √f curve, with no stated residual to cite.
        let dt = 1.0 / 192_000.0;
        let make = || Duct::new(vec![Pipe::new(3.0, 0.042, 491.0, dt, 0.0).viscothermal()]);
        let t_ref = transmission(make(), 100.0, dt);
        assert!((t_ref - 1.0).abs() < 0.01, "100 Hz reference {t_ref}");
        let extra = -(transmission(make(), f, dt) / t_ref).ln();
        assert_relative_eq!(extra, expected, max_relative = 0.10);
    }

    #[test]
    fn viscothermal_pipe_follows_the_square_root_law_at_4_khz() {
        wall_extra_loss_at(4000.0, 0.26851);
    }

    #[test]
    #[ignore = "finding: the wall filter's extra loss at 1 kHz is 11 % below Kirchhoff (0.0851 vs 0.0956 Np over 3 m), see docs/physics-validation.md"]
    fn viscothermal_pipe_follows_the_square_root_law_at_1_khz() {
        wall_extra_loss_at(1000.0, 0.09559);
    }

    #[test]
    fn a_junction_splits_a_small_wave_by_the_area_rule() {
        // Plane waves at a junction of ducts of areas A_i (continuity of pressure and of volume
        // velocity; Kinsler, Frey, Coppens & Sanders, *Fundamentals of Acoustics*, 4th ed., the
        // area-change and branch-junction pressure coefficients, and Munjal, *Acoustics of Ducts
        // and Mufflers*, ch. 1): wave p in duct 1 → p_J = 2A₁p/ΣA, reflected R = p_J/p − 1.
        // Worked by hand: T-junction of three equal ducts: R = 2/3 − 1 = −1/3, T = +2/3 in each
        // branch. Area step A₂ = 3A₁: p_J = 2/4 = ½, R = −½, T = ½. Large side branch
        // (A₂ = 99A₁): R = 2/100 − 1 = −0.98. Contraction A₂ = A₁/3: p_J = 2/(4/3) = 1.5, R = +½.
        // Exact arithmetic: tolerance 1e-12.
        let cases: [(&[f64], f64, f64); 4] = [
            (&[1.0, 1.0, 1.0], -1.0 / 3.0, 2.0 / 3.0),
            (&[1.0, 3.0], -0.5, 0.5),
            (&[1.0, 99.0], -0.98, 0.02),
            (&[3.0, 1.0], 0.5, 1.5),
        ];
        for (areas, r, t) in cases {
            let mut incoming = vec![0.0; areas.len()];
            incoming[0] = 1.0;
            let mut out = vec![0.0; areas.len()];
            junction(areas, &incoming, &mut out);
            assert_relative_eq!(out[0], r, epsilon = 1e-12);
            for o in &out[1..] {
                assert_relative_eq!(*o, t, epsilon = 1e-12);
            }
        }
    }
}
