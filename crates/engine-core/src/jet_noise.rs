//! Turbulent mixing noise of the exhaust jet at a tail pipe: the broadband "rasp" on top of the
//! engine orders. A 1D model carries the pulses, not the turbulence; measured tailpipe noise at
//! high orders and speeds is dominated by this flow noise (see `docs/FINDINGS.md`).
//!
//! Level: the jet-mixing-noise correlation of SAE ARP876 (Stone's method, as reproduced e.g. in
//! arXiv:0804.4135 eq. 4), for a single round jet at sea level, 90° to its axis:
//! OASPL = 141 + 10·log((ρⱼ/ρₐ)^w) + 10·log((V/cₐ)^7.5 / (1 + 0.01·(V/cₐ)^4.5))
//!       + 10·log(Aⱼ) − 20·log(R)   [dB re 20 µPa; Aⱼ in m², R in m]
//! Its (V/c)^7.5 is Lighthill's eighth-power law (acoustic power K·ρ·D²·V⁸/c⁵); the 141 dB
//! corresponds to K ≈ 2.5e-5, against Lighthill's ≈ 3e-5. The density exponent
//! w = 3·M^3.5/(0.6 + M^3.5) − 1 (Hoch et al., 1973) makes a slow hot jet louder than a cold one
//! (w → −1). Exhaust jets (M ≈ 0.1–0.5) sit at the low end of the correlation's data; expect
//! ±3 dB.
//!
//! Spectrum: broadband around a Strouhal number f·D/V ≈ 0.2 (the peak of subsonic jet noise at
//! 90°), here a second-order band-pass (±6 dB/octave skirts), a stand-in for the measured
//! one-third-octave shape until the ARP876 table is in hand (PAPERS.md).

use std::f64::consts::PI;

/// Speed of sound and density of the ambient air, m/s and kg/m³ (20 °C, 1 atm).
const C_AMBIENT: f64 = 343.0;
const RHO_AMBIENT: f64 = 1.204;
/// Reference sound pressure, Pa.
const P_REF: f64 = 20e-6;
/// Strouhal number of the spectrum's peak, f·D/V.
const PEAK_STROUHAL: f64 = 0.2;
/// Quality factor of the band-pass: about two octaves between its −3 dB points.
const BAND_Q: f64 = 0.7;

/// Overall sound pressure level of a round jet of exit velocity `v` (m/s, outflow > 0), exit
/// diameter `d` (m) and density `rho_jet` (kg/m³), heard at `r` metres (dB re 20 µPa).
/// No outflow, no jet: −∞.
pub fn jet_oaspl_db(v: f64, d: f64, rho_jet: f64, r: f64) -> f64 {
    if v <= 0.0 || d <= 0.0 || r <= 0.0 {
        return f64::NEG_INFINITY;
    }
    let m = v / C_AMBIENT;
    let w = 3.0 * m.powf(3.5) / (0.6 + m.powf(3.5)) - 1.0;
    let area = PI * 0.25 * d * d;
    141.0 + 10.0 * w * (rho_jet / RHO_AMBIENT).log10() + 75.0 * m.log10()
        - 10.0 * (1.0 + 0.01 * m.powf(4.5)).log10()
        + 10.0 * area.log10()
        - 20.0 * r.log10()
}

/// [`jet_oaspl_db`] as an rms pressure, Pa, worked out in linear terms for the per-step path
/// (one `powf` where the decibel form takes four and five logarithms):
/// p = P_REF·10^7.05·(ρⱼ/ρₐ)^(w/2)·M^3.75/√(1 + 0.01·M^4.5)·√Aⱼ/R. No outflow: 0.
fn jet_p_rms(v: f64, d: f64, rho_jet: f64, r: f64) -> f64 {
    if v <= 0.0 || d <= 0.0 || r <= 0.0 {
        return 0.0;
    }
    // P_REF·10^(141/20)
    const P_141: f64 = P_REF * 11_220_184.543_019_63;
    let m = v / C_AMBIENT;
    let sm = m.sqrt();
    let m35 = m * m * m * sm;
    let w = 3.0 * m35 / (0.6 + m35) - 1.0;
    let area = PI * 0.25 * d * d;
    P_141 * (rho_jet / RHO_AMBIENT).powf(0.5 * w) * m * m * m * (sm * sm.sqrt())
        / (1.0 + 0.01 * m35 * m).sqrt()
        * area.sqrt()
        / r
}

/// The jet noise of one tail pipe as a pressure signal at the listener: seeded white noise
/// through a band-pass that follows the exit velocity, scaled to the correlation's level.
#[derive(Debug, Clone)]
pub struct JetNoise {
    rng: u64,
    // band-pass state (the SVF's two integrators)
    s1: f64,
    s2: f64,
}

impl JetNoise {
    pub fn new(seed: u64) -> Self {
        Self {
            rng: seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1,
            s1: 0.0,
            s2: 0.0,
        }
    }

    /// Uniform white noise of unit variance (xorshift64*).
    fn white(&mut self) -> f64 {
        white(&mut self.rng)
    }

    /// One step of `dt`: the jet's sound pressure at the listener, Pa.
    pub fn step(&mut self, v: f64, d: f64, rho_jet: f64, r: f64, dt: f64) -> f64 {
        let n = self.white();
        let p_rms = jet_p_rms(v, d, rho_jet, r);
        if p_rms == 0.0 {
            // nothing blows out: no jet, no sound. The band-pass runs down on silence, so the
            // next outflow starts from rest (its state is unit noise, not pascals)
            self.band(0.0, 20.0, dt);
            return 0.0;
        }
        let fs = 1.0 / dt;
        let fc = (PEAK_STROUHAL * v / d).clamp(20.0, 0.2 * fs);
        // white noise through the peak-gain-1 band-pass keeps α/(1 + α) of its variance (the
        // sum of its squared impulse response, exact; π·fc/(Q·fs) only while fc ≪ fs)
        let alpha = band_alpha(fc, dt);
        let norm = ((1.0 + alpha) / alpha).sqrt();
        p_rms * norm * self.band(n, fc, dt)
    }

    /// Band-pass (0 dB peak) at `fc`, Q = BAND_Q: the trapezoidal state-variable filter of
    /// A. Simper ("Linear trapezoidal integrated SVF", Cytomic, 2013). As a fixed filter it is
    /// the same prewarped bilinear transform as the RBJ cookbook's band-pass (so the variance
    /// kept, α/(1 + α), is unchanged); unlike a direct-form biquad its state stays bounded while
    /// `fc` jumps every sample, as it does when the exit flow keeps reversing.
    fn band(&mut self, x: f64, fc: f64, dt: f64) -> f64 {
        let g = (PI * fc * dt).tan();
        let k = 1.0 / BAND_Q;
        let a1 = 1.0 / (1.0 + g * (g + k));
        let (a2, a3) = (g * a1, g * g * a1);
        let v3 = x - self.s2;
        let v1 = a1 * self.s1 + a2 * v3;
        let v2 = self.s2 + a2 * self.s1 + a3 * v3;
        self.s1 = 2.0 * v1 - self.s1;
        self.s2 = 2.0 * v2 - self.s2;
        k * v1
    }
}

/// The RBJ band-pass's α = sin(ω₀)/(2Q) (Bristow-Johnson, "Audio EQ Cookbook").
fn band_alpha(fc: f64, dt: f64) -> f64 {
    (2.0 * PI * fc * dt).sin() / (2.0 * BAND_Q)
}

/// The fine-scale turbulence similarity spectrum of jet mixing noise, G(f/f_F) of Tam,
/// Golebiowski & Seiner (AIAA 96-1716, 1996, eq. 6; one shape for all their subsonic and
/// supersonic jet data, f_F its peak), as a filter whose peak follows a moving f_F: a first-order
/// high-pass at 0.1411·f_F and a second-order low-pass at 6.7866·f_F (Q 0.4094), fitted to
/// eq. (6) within 0.47 dB rms (1.5 dB at worst) from 0.02 to 50·f_F. (Eq. 6 as printed takes
/// log(f/f_F) between 10 and 30·f_F; it only joins its neighbours with log(f/10f_F), read so.)
#[derive(Debug, Clone, Default)]
pub struct FineScale {
    hp: (f64, f64),
    lp: [f64; 2],
    coef: [f64; 6],
    f_peak: f64,
}

impl FineScale {
    const HP: f64 = 0.1411;
    const LP: f64 = 6.7866;
    const Q: f64 = 0.4094;
    /// 10·log of the fitted shape at its peak (the fit's +0.105 dB offset taken out).
    const GAIN: f64 = 0.987_970_6;

    pub fn new() -> Self {
        Self::default()
    }

    /// One step of `dt` of `x` through the spectrum peaking at `f_peak` Hz.
    pub fn process(&mut self, x: f64, f_peak: f64, dt: f64) -> f64 {
        if (f_peak - self.f_peak).abs() > 0.005 * self.f_peak.max(1.0) {
            self.retune(f_peak, dt);
        }
        let [g, a1h, b0, b1, a1, a2] = self.coef;
        // first-order high-pass (bilinear): y = g·(x − x₁) − a1h·y₁
        let h = g * (x - self.hp.0) - a1h * self.hp.1;
        self.hp = (x, h);
        // second-order low-pass, transposed direct form II
        let y = b0 * h + self.lp[0];
        self.lp[0] = b1 * h - a1 * y + self.lp[1];
        self.lp[1] = b0 * h - a2 * y;
        Self::GAIN * y
    }

    fn retune(&mut self, f_peak: f64, dt: f64) {
        let nyq = 0.45 / dt;
        let w = |f: f64| (std::f64::consts::PI * f.min(nyq) * dt).tan();
        // high-pass s/(s + ω): bilinear with pre-warping
        let kh = w(Self::HP * f_peak);
        let g = 1.0 / (1.0 + kh);
        let a1h = (kh - 1.0) / (1.0 + kh);
        // low-pass 1/(1 + s/(Qω) + (s/ω)²)
        let k = w(Self::LP * f_peak);
        let norm = 1.0 / (1.0 + k / Self::Q + k * k);
        let b0 = k * k * norm;
        let b1 = 2.0 * b0;
        let a1 = 2.0 * (k * k - 1.0) * norm;
        let a2 = (1.0 - k / Self::Q + k * k) * norm;
        self.coef = [g, a1h, b0, b1, a1, a2];
        self.f_peak = f_peak;
    }
}

/// The jet through an open exhaust valve, heard inside the port: gas expanding from the
/// cylinder (`p_cyl`, `t_cyl`) to the port (`p_port`, `t_port`) through the curtain's effective
/// area `a_curtain`, isentropically, at most at c* (choked). Its turbulent mixing noise follows
/// the same correlation as a tail jet's ([`jet_oaspl_db`], ARP876), with the port's gas as the
/// medium (ρc² = γp: at one pressure the correlation needs no correction for hot gas); its
/// acoustic power W = 4πr²·p²/(ρc) goes into the primary of area `a_pipe` as plane waves (below
/// the first cut-on, 1.84c/πD), half downstream: p = √(½·W·ρc/A). The plane-wave rms pressure
/// it sends down the pipe, Pa; 0 with the valve shut or the flow reversed.
pub fn valve_jet_level(
    (p_cyl, t_cyl): (f64, f64),
    (p_port, t_port): (f64, f64),
    a_curtain: f64,
    a_pipe: f64,
) -> (f64, f64, f64) {
    use crate::gas::{CP, GAMMA, R_AIR};
    if a_curtain <= 0.0 || p_port >= p_cyl || t_cyl <= 0.0 || t_port <= 0.0 {
        return (0.0, 0.0, 0.0);
    }
    let ratio = (p_port / p_cyl).max(crate::gas::CRITICAL_PRESSURE_RATIO);
    // the step's hot path: the correlation's dB terms taken as one product (no logs), and
    // ratio^((γ−1)/γ) = ratio / ratio^(1/γ)
    let r_g = ratio.powf(1.0 / GAMMA);
    let u = (2.0 * CP * t_cyl * (1.0 - ratio / r_g)).sqrt();
    // ρ_jet / ρ_port, both ideal gas
    let density_ratio = p_cyl * r_g * t_port / (t_cyl * p_port);
    let c_a = (GAMMA * R_AIR * t_port).sqrt();
    let d = (4.0 * a_curtain / PI).sqrt();
    let m = u / c_a;
    let sqrt_m = m.sqrt();
    let m35 = m * m * m * sqrt_m;
    let w = 3.0 * m35 / (0.6 + m35) - 1.0;
    // p₁² = P_REF²·10^14.1·(ρ_j/ρ_a)^w·M^7.5/(1 + 0.01·M^4.5)·A; W = 4πr²p₁²/(ρc), half of it
    // down the pipe as a plane wave p = √(½Wρc/A_pipe): ρc cancels
    const P_REF_10_705: f64 = P_REF * 1.122_018_454_301_963_3e7;
    let p1_sq = density_ratio.powf(w) * m35 * m35 * sqrt_m / (1.0 + 0.01 * m35 * m) * a_curtain;
    (P_REF_10_705 * (2.0 * PI * p1_sq / a_pipe).sqrt(), u, d)
}

/// The noise of one exhaust valve's jet as a pressure signal in its primary: seeded white noise
/// through Tam's fine-scale spectrum ([`FineScale`]) peaking at the jet's Strouhal frequency
/// 0.2·u/d, scaled to [`valve_jet_level`].
#[derive(Debug, Clone)]
pub struct ValveJet {
    rng: u64,
    spectrum: FineScale,
}

impl ValveJet {
    /// ∫ of the fitted fine-scale shape's power over f/f_F (the filter's own, for its level).
    const SHAPE_INTEGRAL: f64 = 4.052_433_9;

    pub fn new(seed: u64) -> Self {
        Self {
            rng: seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1,
            spectrum: FineScale::new(),
        }
    }

    /// One step of `dt`: the pressure (Pa) the valve's jet sends down the primary.
    pub fn step(
        &mut self,
        cyl: (f64, f64),
        port: (f64, f64),
        a_curtain: f64,
        a_pipe: f64,
        dt: f64,
    ) -> f64 {
        let white = white(&mut self.rng);
        let (level, u, d) = valve_jet_level(cyl, port, a_curtain, a_pipe);
        if level == 0.0 {
            self.spectrum
                .process(0.0, self.spectrum.f_peak.max(1.0), dt);
            return 0.0;
        }
        // the shape (to 50·f_F) inside the band the steps resolve
        let f_peak = (PEAK_STROUHAL * u / d).min(0.05 / dt);
        // unit white noise through the shape keeps 2·f_F·∫G/fs of its variance
        let kept = (2.0 * f_peak * Self::SHAPE_INTEGRAL * dt).sqrt();
        level / kept * self.spectrum.process(white, f_peak, dt)
    }
}

/// The duct-flow constant K of [`duct_flow_power_w`], dimensionless, one for every engine:
/// the fraction of ρ·A·U³ (the jet's kinetic power flux, scaled by M) radiated as sound. Set
/// once against a measured production exhaust: Davies & Holland (JSV 223(3), 1999, Fig. 1(c)), a
/// 4-cylinder at 0.25 m reading ≈ 80 / 88 / 107 dB(A) at 1000 / 3000 / 6000 rpm full load.
/// (The open end no longer uses it, FINDINGS 2026-11-15: the free jet is [`jet_oaspl_db`]; 107 dB(A)
/// is broadband the far-field jet cannot make.) Three 4-cylinder presets with the rule-sized road
/// silencers on the FV exhaust fit it best at
/// 2.5·10⁻⁵ (6000 rpm: −1.2 dB mean; rms over the three speeds 5.7 dB, the rest the pulses'
/// own +8 dB at 3000; `scripts/realism/` and `docs/FINDINGS.md`, 2026-11-06). The treble's
/// firing-rhythm modulation does not set it: the flow noise follows the pulses it rides on.
pub const DUCT_FLOW_K: f64 = 2.5e-5;
/// Mach number up to which flow noise in ducts was measured to scale as U⁴/c (Davies &
/// Holland 1999, §4: "with M < 0.3, which is typical for intake and exhaust flows").
pub const DUCT_U4_MACH_LIMIT: f64 = 0.3;

/// Acoustic power of the flow noise made where a jet of area `a_jet` (m²) at speed `u` (m/s)
/// leaves an abrupt area expansion, in gas of density `rho` and sound speed `c`, W:
/// W = K·ρ·A·U⁴/c — the scaling measured in ducts carrying only plane waves (Davies & Holland,
/// "I.C. engine intake and exhaust system noise", JSV 223(3), 1999, §4; vortex shedding at the
/// expansion and shear-layer mixing). No flow, or flow back towards the jet: 0.
pub fn duct_flow_power_w(k: f64, rho: f64, a_jet: f64, u: f64, c: f64) -> f64 {
    if u <= 0.0 || c <= 0.0 {
        return 0.0;
    }
    let u2 = u * u;
    k * rho * a_jet * u2 * u2 / c
}

/// Speed of the gas carrying `m_dot` kg/s through `a_jet` m², m/s: u = ṁ/(ρA), its density
/// ρ = (γ·p₀/c²)·(p/p₀)^(1/γ) at `p` Pa on the isentrope of gas whose sound speed at an atmosphere
/// p₀ is `c` (a pressure pulse compresses the gas it carries; ideal gas, Anderson, *Modern
/// Compressible Flow*, §3.2). Gas taken at an atmosphere's density instead runs a 2-bar blowdown
/// pulse 1.6 times too fast — faster than sound in a primary — and its U⁴–U⁶ noise 8–12 dB loud.
pub fn duct_jet_speed(m_dot: f64, p: f64, c: f64, a_jet: f64) -> f64 {
    use crate::gas::GAMMA;
    use crate::units::ATM_PA;
    let rho_atm = GAMMA * ATM_PA / (c * c);
    // a deep rarefaction never empties the gas: its density bottoms at a tenth of an atmosphere's
    let ratio = (p / ATM_PA).max(0.1);
    m_dot / (rho_atm * ratio.powf(1.0 / GAMMA) * a_jet)
}

/// First cut-on of a round duct of diameter `d`, Hz: 1.84·c/(π·d), the first diametral mode
/// (Munjal, *Acoustics of Ducts and Mufflers*); below it only plane waves propagate.
pub fn duct_cut_on_hz(c: f64, d: f64) -> f64 {
    1.84 * c / (PI * d)
}

/// Sound power of the gas flow noise one silencer element makes, W (Green & Smith, "Gas flow
/// noise and pressure loss in heavy vehicle exhaust systems", IMechE 1988; quoted by Onorati in
/// Winterbone & Pearson, *Design Techniques for Engine Manifolds*, 1999, §6.12, eq. 6.36):
/// L_W = η_W + 10 log p[mmHg] − 17.5 log T + 20 log D + 45 log u − 26.9, dB re 1 pW, for the
/// element's measured efficiency factor `eta_db`, at pressure `p` (Pa), gas temperature `t` (K),
/// duct diameter `d` (m) and mean gas velocity `u` (m/s) in that duct. No flow (or flow back): 0.
pub fn green_smith_power_w(eta_db: f64, p: f64, t: f64, d: f64, u: f64) -> f64 {
    if u <= 0.0 || d <= 0.0 || t <= 0.0 || p <= 0.0 {
        return 0.0;
    }
    let p_mmhg = p / PA_PER_MMHG;
    let lw =
        eta_db + 10.0 * p_mmhg.log10() - 17.5 * t.log10() + 20.0 * d.log10() + 45.0 * u.log10()
            - 26.9;
    1e-12 * 10f64.powf(lw / 10.0)
}

/// Pascals per millimetre of mercury.
const PA_PER_MMHG: f64 = 133.322_387;

/// Onorati's Fig. 6.43 (Green & Smith's expansion chamber), read by eye: (L/D, η_W dB).
const CHAMBER_ETA: [(f64, f64); 12] = [
    (0.0, 65.0),
    (0.25, 69.5),
    (0.5, 72.8),
    (0.75, 75.2),
    (1.0, 77.0),
    (1.5, 79.6),
    (2.0, 81.0),
    (2.5, 81.7),
    (3.0, 82.0),
    (4.0, 82.0),
    (5.0, 81.7),
    (6.0, 81.2),
];

/// Green & Smith's efficiency factor η_W of a simple expansion chamber, dB, against its length
/// over its inlet pipe's diameter (Onorati, Fig. 6.43, read from the figure).
pub fn chamber_flow_eta_db(l_over_d: f64) -> f64 {
    let x = l_over_d.clamp(0.0, 6.0);
    CHAMBER_ETA
        .windows(2)
        .find(|w| x <= w[1].0)
        .map_or(CHAMBER_ETA[CHAMBER_ETA.len() - 1].1, |w| {
            let ((x0, y0), (x1, y1)) = (w[0], w[1]);
            y0 + (y1 - y0) * (x - x0) / (x1 - x0)
        })
}

/// Green & Smith's efficiency factor η_W of an expansion chamber bridged by a perforated tube of
/// 3 mm holes, dB, at open-area ratio `porosity` (0–1) and perforated length over the tube's
/// diameter `l_over_d` (Onorati, eq. 6.37 and Fig. 6.45; past Fig. 6.44's L/D 6, in proportion
/// to the length). These are the levels while the holes whistle: Green & Smith 1988 (IMechE
/// C17/88, §4.3 and conclusion 4) say a bridge that does not whistle is "very low, approaching
/// those of a straight pipe", so the exhaust's sites do not use this.
pub fn perforate_flow_eta_db(porosity: f64, l_over_d: f64) -> f64 {
    let sigma = 100.0 * porosity.max(0.0);
    let eta0 = if sigma < 5.9 {
        65.8 + 2.47 * (sigma - 4.2)
    } else if sigma < 20.0 {
        70.0 + 0.34 * (sigma - 5.9)
    } else {
        74.8 + 0.45 * (sigma - 20.0)
    };
    // eq. 6.37 over the figure's range; past it each extra hole adds its own monopole (Nelson;
    // Tsui & Flandro, in Onorati §6.12), so the power grows with the length, not 4 dB per L/D
    let x = l_over_d.max(0.0);
    let reach = PERFORATE_LD_MAX;
    if x <= reach {
        eta0 + 4.0 * x
    } else {
        eta0 + 4.0 * reach + 10.0 * (x / reach).log10()
    }
}

/// The flow-speed mean's window until the engine speed is known, s: one four-stroke cycle at
/// 1000 rpm ([`SilencerFlow::set_mean_window`]).
const DEFAULT_MEAN_S: f64 = 0.12;

/// The largest perforated length over diameter in Onorati's Fig. 6.44.
const PERFORATE_LD_MAX: f64 = 6.0;

/// The gas flow noise of one silencer element ([`green_smith_power_w`]) as the plane-wave
/// pressure it sends each way into a duct of **1 m²** (the caller scales it by 1/√A of each
/// side, as [`DuctJet`]). The power is spread evenly over Ver's octave bands, 63 Hz–8 kHz
/// centres ([`PINK_LO_HZ`]–[`PINK_HI_HZ`]): Green & Smith give only the overall level, and the
/// octave spectrum of silencer flow noise is flat, so Onorati (§6.12) takes it as pink noise.
/// Seeded white noise through a pinking filter (first-order sections, one pole and one zero per
/// octave), scaled by the level of the flow at each step.
#[derive(Debug, Clone)]
pub struct SilencerFlow {
    rng: u64,
    /// The pinking filter's sections and the gain that makes its in-band variance 1, built for
    /// the step `dt` they were made at (0: not yet).
    sections: [PinkSection; PINK_SECTIONS],
    norm: f64,
    dt: f64,
    /// The flow speed averaged over about one engine cycle, m/s ([`SilencerFlow::set_mean_window`]),
    /// and that window, s; NaN until the first step.
    u_mean: f64,
    mean_s: f64,
}

/// One first-order section (1 + s/Ω_z)/(1 + s/Ω_p) by the bilinear transform, pre-warped at both
/// corners; Ω_z = ∞ for a pole alone. Direct form I.
#[derive(Debug, Clone, Copy, Default)]
struct PinkSection {
    b0: f64,
    b1: f64,
    a1: f64,
    x1: f64,
    y1: f64,
}

impl PinkSection {
    fn new(f_pole: f64, f_zero: Option<f64>, dt: f64) -> Self {
        let k = 2.0 / dt;
        let warp = |f: f64| k * (PI * f * dt).tan();
        let kp = k / warp(f_pole);
        let kz = f_zero.map_or(0.0, |f| k / warp(f));
        let (n0, n1) = match f_zero {
            Some(_) => (1.0 + kz, 1.0 - kz),
            None => (1.0, 1.0),
        };
        Self {
            b0: n0 / (1.0 + kp),
            b1: n1 / (1.0 + kp),
            a1: (1.0 - kp) / (1.0 + kp),
            ..Self::default()
        }
    }

    fn process(&mut self, x: f64) -> f64 {
        let y = self.b0 * x + self.b1 * self.x1 - self.a1 * self.y1;
        (self.x1, self.y1) = (x, y);
        y
    }

    /// |H|² at `f` for the step `dt`.
    fn gain2(&self, f: f64, dt: f64) -> f64 {
        let w = 2.0 * PI * f * dt;
        let (c, s) = (w.cos(), w.sin());
        let num = (self.b0 + self.b1 * c).powi(2) + (self.b1 * s).powi(2);
        let den = (1.0 + self.a1 * c).powi(2) + (self.a1 * s).powi(2);
        num / den
    }
}

/// Octaves of Ver's bands; the pinking filter has a pole at each of their nine edges and a
/// zero half an octave above each of the first eight.
const PINK_OCTAVES: usize = 8;
const PINK_SECTIONS: usize = PINK_OCTAVES + 1;

/// Lowest edge of Ver's octave bands (63 Hz centre), Hz.
pub const PINK_LO_HZ: f64 = 44.194;
/// Highest edge of Ver's octave bands (8 kHz centre), Hz.
pub const PINK_HI_HZ: f64 = 11_313.7;

impl SilencerFlow {
    pub fn new(seed: u64) -> Self {
        Self {
            rng: seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1,
            sections: [PinkSection::default(); PINK_SECTIONS],
            norm: 0.0,
            dt: 0.0,
            u_mean: f64::NAN,
            mean_s: DEFAULT_MEAN_S,
        }
    }

    /// The window of [`SilencerFlow::set_mean_window`], s.
    pub fn mean_window(&self) -> f64 {
        self.mean_s
    }

    /// The time, s, the flow speed is averaged over: one engine cycle (`120/rpm`). Green & Smith
    /// measured on steady flow and Onorati (§6.12) applies eq. 6.36 with the mean gas velocity
    /// of the unsteady simulation; the speed's pulses would add ⟨u^4.5⟩ over ⟨u⟩^4.5 instead.
    pub fn set_mean_window(&mut self, s: f64) {
        if s > 0.0 {
            self.mean_s = s;
        }
    }

    /// The pinking filter for step `dt`, scaled to unit variance between [`PINK_LO_HZ`] and
    /// [`PINK_HI_HZ`] for unit white noise (one-sided density 2·dt).
    fn build(&mut self, dt: f64) {
        for (i, sec) in self.sections.iter_mut().enumerate() {
            let f_pole = PINK_LO_HZ * 2f64.powi(i as i32);
            let f_zero = (i < PINK_OCTAVES).then(|| f_pole * 2f64.sqrt());
            *sec = PinkSection::new(f_pole, f_zero, dt);
        }
        // in-band variance: ∫ |H|²·2dt df, trapezoids on a log grid
        let n = 2000;
        let f = |j: usize| PINK_LO_HZ * (PINK_HI_HZ / PINK_LO_HZ).powf(j as f64 / n as f64);
        let s = |f: f64| {
            2.0 * dt
                * self
                    .sections
                    .iter()
                    .map(|q| q.gain2(f, dt))
                    .product::<f64>()
        };
        let var: f64 = (0..n)
            .map(|j| 0.5 * (s(f(j)) + s(f(j + 1))) * (f(j + 1) - f(j)))
            .sum();
        self.norm = 1.0 / var.sqrt();
        self.dt = dt;
    }

    /// One step of `dt` for flow at `u` m/s (+ downstream; its mean over the window sets the power) in a duct of diameter `d`, in gas of
    /// density `rho`, sound speed `c` and pressure `p` (Pa), for an element of efficiency factor
    /// `eta_db`: the pressure, Pa, sent each way into a 1 m² duct, each carrying W: Green & Smith
    /// measured what leaves the element downstream (Onorati eq. 6.38, "at the exit to the
    /// silencer"), and a compact source sends as much back.
    #[allow(clippy::too_many_arguments)]
    pub fn step(&mut self, eta_db: f64, u: f64, rho: f64, c: f64, p: f64, d: f64, dt: f64) -> f64 {
        if self.dt != dt {
            self.build(dt);
        }
        let x = white(&mut self.rng);
        let y = self.sections.iter_mut().fold(x, |v, q| q.process(v)) * self.norm;
        // a one-pole mean over the window, started at the first speed it is given
        if self.u_mean.is_nan() {
            self.u_mean = u;
        }
        self.u_mean += (1.0 - (-dt / self.mean_s).exp()) * (u - self.u_mean);
        let t = c * c / (crate::gas::GAMMA * crate::gas::R_AIR);
        let w = green_smith_power_w(eta_db, p, t, d, self.u_mean);
        if w <= 0.0 {
            return 0.0;
        }
        plane_wave_rms_pa(2.0 * w, rho * c, 1.0) * y
    }
}

/// The rms pressure of the plane wave carrying half of `w` (W) along a duct of area `a` (m²)
/// in gas of impedance `rho_c`: W/2 = p²·A/(ρc), p = √(½·W·ρc/A).
pub fn plane_wave_rms_pa(w: f64, rho_c: f64, a: f64) -> f64 {
    (0.5 * w * rho_c / a).sqrt()
}

/// Uniform white noise of unit variance (xorshift64*), one step of `rng` (for other sources).
pub fn white_noise(rng: &mut u64) -> f64 {
    white(rng)
}

/// Uniform white noise of unit variance (xorshift64*), one step of `rng`.
fn white(rng: &mut u64) -> f64 {
    *rng ^= *rng >> 12;
    *rng ^= *rng << 25;
    *rng ^= *rng >> 27;
    let x = (rng.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 11) as f64 / (1u64 << 53) as f64;
    (x - 0.5) * 12f64.sqrt()
}

/// The flow noise of one abrupt area expansion ([`duct_flow_power_w`]) as the plane-wave
/// pressure it sends each way into a duct of **1 m²** — the caller scales it by 1/√A of each
/// side (p ∝ 1/√A, [`plane_wave_rms_pa`]). Seeded white noise through Tam's fine-scale shape
/// ([`FineScale`]) peaking at 0.2·U/D_jet (the shear layer's Strouhal number, as the valve jets);
/// above the downstream duct's cut-on its power density scales as U⁶/c³ instead (Davies &
/// Holland 1999 §4), so it is multiplied there by (M/[`DUCT_U4_MACH_LIMIT`])²: a first-order
/// shelf at the cut-on.
#[derive(Debug, Clone)]
pub struct DuctJet {
    rng: u64,
    spectrum: FineScale,
    /// One-pole low-pass state at the cut-on (the shelf's split).
    shelf: f64,
}

impl DuctJet {
    pub fn new(seed: u64) -> Self {
        Self {
            rng: seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1,
            spectrum: FineScale::new(),
            shelf: 0.0,
        }
    }

    /// One step of `dt` for a jet at `u` m/s (+ into the expansion) of diameter `d_jet` into a
    /// duct of diameter `d_down`, in gas of density `rho` and sound speed `c`: the pressure, Pa,
    /// sent each way into a 1 m² duct. 0 with no flow or reversed flow.
    pub fn step(&mut self, u: f64, rho: f64, c: f64, d_jet: f64, d_down: f64, dt: f64) -> f64 {
        let x = white(&mut self.rng);
        if u <= 0.0 || d_jet <= 0.0 {
            self.spectrum
                .process(0.0, self.spectrum.f_peak.max(1.0), dt);
            self.shelf = 0.0;
            return 0.0;
        }
        let a_jet = 0.25 * PI * d_jet * d_jet;
        let w = duct_flow_power_w(DUCT_FLOW_K, rho, a_jet, u, c);
        let level = plane_wave_rms_pa(w, rho * c, 1.0);
        let f_peak = (PEAK_STROUHAL * u / d_jet).min(0.05 / dt);
        let kept = (2.0 * f_peak * ValveJet::SHAPE_INTEGRAL * dt).sqrt();
        let y = level / kept * self.spectrum.process(x, f_peak, dt);
        // the shelf: below the cut-on as it is, above it × M/0.3 in amplitude
        let f_co = duct_cut_on_hz(c, d_down).min(0.45 / dt);
        let a = 1.0 - (-2.0 * PI * f_co * dt).exp();
        self.shelf += a * (y - self.shelf);
        let gain = u / c / DUCT_U4_MACH_LIMIT;
        self.shelf + gain * (y - self.shelf)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// One-sided power spectral density of `x` (sampled every `dt`) at `f`, Pa²/Hz: one Goertzel
    /// bin, 2·|X|²·dt/N.
    fn psd(x: &[f64], dt: f64, f: f64) -> f64 {
        let w = 2.0 * PI * f * dt;
        let (mut s1, mut s2) = (0.0, 0.0);
        for &v in x {
            let s0 = v + 2.0 * w.cos() * s1 - s2;
            s2 = s1;
            s1 = s0;
        }
        2.0 * (s1 * s1 + s2 * s2 - 2.0 * w.cos() * s1 * s2) * dt / x.len() as f64
    }

    /// Mean square of `x` in the octave centred on `fc`, from 48 log-spaced Goertzel bins.
    fn octave_power(x: &[f64], dt: f64, fc: f64) -> f64 {
        let (lo, hi) = (fc / 2f64.sqrt(), fc * 2f64.sqrt());
        let n = 48;
        (0..n)
            .map(|i| psd(x, dt, lo * (hi / lo).powf((i as f64 + 0.5) / n as f64)))
            .sum::<f64>()
            / n as f64
            * (hi - lo)
    }

    fn silencer_flow_run(u: f64) -> (Vec<f64>, f64) {
        let dt = 1.0 / 96_000.0;
        let mut s = SilencerFlow::new(7);
        let (rho, c) = (0.5, 530.0);
        let x: Vec<f64> = (0..96_000)
            .map(|_| s.step(85.0, u, rho, c, 101_325.0, 0.07, dt))
            .collect();
        (x, dt)
    }

    #[test]
    fn silencer_flow_noise_is_flat_per_octave() {
        // pink: every octave from 250 Hz to 8 kHz within ±1.5 dB of their mean (white noise
        // would rise 3 dB an octave, 15 dB across them)
        let (x, dt) = silencer_flow_run(75.0);
        let db: Vec<f64> = [250.0, 500.0, 1000.0, 2000.0, 4000.0, 8000.0]
            .iter()
            .map(|&f| 10.0 * octave_power(&x, dt, f).log10())
            .collect();
        let mean = db.iter().sum::<f64>() / db.len() as f64;
        for (i, v) in db.iter().enumerate() {
            assert!(
                (v - mean).abs() < 1.5,
                "octave {i}: {v:.2} dB against {mean:.2}"
            );
        }
    }

    #[test]
    fn silencer_flow_noise_carries_green_and_smith_power() {
        // η_W 85, 1 atm, 75 m/s in 70 mm of gas at c 530 m/s (T = c²/γR = 699.0 K), ρ 0.5:
        // W ≈ 6.92 mW (green_smith_flow_noise_by_hand, at 699 K: +0.01 dB); W each way through
        // 1 m² (what leaves the element downstream, and as much back), spread over 8 octaves:
        // p² per octave = (W/8)·ρc = 6.92e-3/8·265 = 0.2292 Pa²
        let (x, dt) = silencer_flow_run(75.0);
        let mean = [250.0, 500.0, 1000.0, 2000.0, 4000.0, 8000.0]
            .iter()
            .map(|&f| octave_power(&x, dt, f))
            .sum::<f64>()
            / 6.0;
        assert!(
            (10.0 * (mean / 0.2292).log10()).abs() < 1.0,
            "{mean} Pa² per octave"
        );
        // no flow, or flow back: silent
        assert!(silencer_flow_run(0.0).0.iter().all(|&v| v == 0.0));
        assert!(silencer_flow_run(-30.0).0.iter().all(|&v| v == 0.0));
    }

    #[test]
    fn silencer_flow_noise_follows_the_cycle_mean_velocity() {
        // Onorati §6.12 applies eq. 6.36 with "the mean gas velocity ... determined from the
        // unsteady values" of the simulation, as Green & Smith measured on steady flow: flow
        // pulsing 75·(1 + sin 2π·50 t) m/s, averaged over 0.04 s (two pulses), carries the
        // power of a steady 75 m/s, 0.2292 Pa² per octave (above). Its instantaneous speed
        // would give ⟨(1 + sin)^4.5⟩ = 2^4.5·Γ(5)/(√π·Γ(5.5)) = 5.853 times that, +7.7 dB.
        let dt = 1.0 / 96_000.0;
        let mut s = SilencerFlow::new(7);
        s.set_mean_window(0.04);
        let x: Vec<f64> = (0..96_000)
            .map(|k| {
                let u = 75.0 * (1.0 + (2.0 * PI * 50.0 * k as f64 * dt).sin());
                s.step(85.0, u, 0.5, 530.0, 101_325.0, 0.07, dt)
            })
            .collect();
        let mean = [250.0, 500.0, 1000.0, 2000.0, 4000.0, 8000.0]
            .iter()
            .map(|&f| octave_power(&x, dt, f))
            .sum::<f64>()
            / 6.0;
        assert!(
            (10.0 * (mean / 0.2292).log10()).abs() < 1.0,
            "{mean} Pa² per octave"
        );
    }

    #[test]
    fn green_smith_flow_noise_by_hand() {
        // η_W 85 dB, 1 atm (760 mmHg), 700 K, 70 mm, 75 m/s: 85 + 28.808 − 49.789 − 23.098
        // + 84.378 − 26.9 = 98.399 dB re 1 pW = 6.916 mW
        let w = green_smith_power_w(85.0, 101_325.0, 700.0, 0.07, 75.0);
        assert!((w / 6.916e-3 - 1.0).abs() < 1e-3, "{w} W");
        // u^4.5: twice the speed, +13.55 dB
        let w2 = green_smith_power_w(85.0, 101_325.0, 700.0, 0.07, 150.0);
        assert!((10.0 * (w2 / w).log10() - 13.546).abs() < 0.01);
        assert_eq!(green_smith_power_w(85.0, 101_325.0, 700.0, 0.07, 0.0), 0.0);
        assert_eq!(
            green_smith_power_w(85.0, 101_325.0, 700.0, 0.07, -20.0),
            0.0
        );
    }

    #[test]
    fn green_smith_efficiency_factors_from_the_figures() {
        // Fig. 6.43 read by eye: 65 dB at L/D 0, ≈ 77 at 1, ≈ 82 at 3, ≈ 81 at 6
        assert!((chamber_flow_eta_db(0.0) - 65.0).abs() < 0.5);
        assert!((chamber_flow_eta_db(1.0) - 77.0).abs() < 1.0);
        assert!((chamber_flow_eta_db(3.0) - 82.0).abs() < 0.5);
        assert!((chamber_flow_eta_db(6.0) - 81.0).abs() < 0.7);
        // Fig. 6.45 and eq. 6.37: 70.0 + 0.34 (8 − 5.9) + 4·3.57 = 84.994 dB
        assert!((perforate_flow_eta_db(0.08, 3.57) - 84.994).abs() < 1e-3);
        // 65.8 dB at 4.2 % (the first line's start); 74.8 + 0.45·7 + 4 = 81.95 at 27 %, L/D 1
        assert!((perforate_flow_eta_db(0.042, 0.0) - 65.8).abs() < 1e-9);
        assert!((perforate_flow_eta_db(0.27, 1.0) - 81.95).abs() < 1e-9);
        // past the figure's L/D 6, power grows with the holes (each a monopole, Onorati §6.12):
        // at 8 %, L/D 9: 70.714 + 24 + 10 log(9/6) = 96.475 dB, not 70.714 + 36
        assert!((perforate_flow_eta_db(0.08, 9.0) - 96.475).abs() < 1e-3);
    }

    #[test]
    fn a_choked_exhaust_valve_jet_by_hand() {
        // 3 bar, 1200 K in the cylinder, the port at 1 bar, 900 K: choked (1/3 < 0.528), the jet
        // at c* = √(2γRT/(γ + 1)) = 633.9 m/s with the throat's 0.8711·0.6339 = 0.5522 kg/m³,
        // into port gas of 0.38715 kg/m³ and c = 601.4 m/s: M = 1.0541, w = 1.0014. Through 4 cm²:
        // 141 + 1.5444 + 1.7163 − 0.0547 − 33.979 = 110.227 dB at 1 m (6.497 Pa), W =
        // 4π·6.497²/(0.38715·601.4) = 2.278 W, half of it down a 42 mm primary (1.3854e-3 m²):
        // √(½·2.278·232.83/1.3854e-3) = 437.5 Pa
        let a_pipe = PI * 0.25 * 0.042 * 0.042;
        let (p, u, _) = valve_jet_level((3e5, 1200.0), (1e5, 900.0), 4e-4, a_pipe);
        assert!((u - 633.9).abs() < 0.2, "{u} m/s");
        assert!((p / 437.5 - 1.0).abs() < 0.01, "{p} Pa");
        // shut, or the port above the cylinder (reversion): no jet
        assert_eq!(
            valve_jet_level((3e5, 1200.0), (1e5, 900.0), 0.0, a_pipe).0,
            0.0
        );
        assert_eq!(
            valve_jet_level((1e5, 900.0), (1.2e5, 900.0), 4e-4, a_pipe).0,
            0.0
        );
    }

    #[test]
    fn a_valve_jet_sends_its_level_down_the_pipe() {
        // the generated noise carries valve_jet_level's rms (within the variance of 0.2 s)
        let dt = 1.0 / 192_000.0;
        let a_pipe = PI * 0.25 * 0.042 * 0.042;
        let mut j = ValveJet::new(3);
        let n = (0.2 / dt) as usize;
        let cyl = (3e5, 1200.0);
        let port = (1e5, 900.0);
        let x: Vec<f64> = (0..n)
            .map(|_| j.step(cyl, port, 4e-4, a_pipe, dt))
            .collect();
        let rms = (x.iter().map(|v| v * v).sum::<f64>() / n as f64).sqrt();
        assert!((rms / 437.5 - 1.0).abs() < 0.1, "{rms} Pa");
        // and nothing while the valve is shut
        assert!((0..1000).all(|_| j.step(cyl, port, 0.0, a_pipe, dt) == 0.0));
    }

    #[test]
    fn the_fine_scale_spectrum_is_tams() {
        // a tone through the filter against eq. (6) of Tam, Golebiowski & Seiner (1996):
        // 10·log G = 0 at the peak; −5.57 dB at 0.1·f_F; −2.25 at 3·f_F; −11.8 at 10·f_F;
        // −26.6 at 30·f_F (at 0.1·f_F, the segment below 0.15: −3.5 + [11.874876 + 2.1202444·m +
        // 7.5211814·m²]·m with m = log(20·0.1/3) = −0.1761, = −3.5 − 2.067 = −5.57)
        let fs = 192_000.0;
        let f_peak = 1000.0;
        let level = |f: f64| {
            let mut g = FineScale::new();
            let n = (0.5 * fs) as usize;
            let mut peak = 0.0f64;
            for i in 0..n {
                let y = g.process((2.0 * PI * f * i as f64 / fs).sin(), f_peak, 1.0 / fs);
                if i > n / 2 {
                    peak = peak.max(y.abs());
                }
            }
            20.0 * peak.log10()
        };
        for (x, db) in [
            (0.1, -5.57),
            (1.0, 0.0),
            (3.0, -2.25),
            (10.0, -11.8),
            (30.0, -26.6),
        ] {
            let got = level(x * f_peak);
            assert!((got - db).abs() < 1.6, "{x}·f_F: {got:.2} dB, eq. 6 {db}");
        }
    }
    use approx::assert_relative_eq;

    #[test]
    fn a_duct_jets_speed_is_its_mass_flow_through_the_gas_as_dense_as_its_pressure_makes_it() {
        // 0.3 kg/s through a 40 mm bore (1.256637e-3 m²) of gas whose sound speed at an
        // atmosphere is 600 m/s: there ρ = γ·p/c² = 1.4·101325/600² = 0.394042 kg/m³ and
        // u = 0.3/(0.394042·1.256637e-3) = 605.86 m/s; squeezed to 2 bar along its isentrope,
        // ρ = 0.394042·(2e5/101325)^(1/1.4) = 0.394042·1.625342 = 0.640456 kg/m³ and
        // u = 0.3/(0.640456·1.256637e-3) = 372.76 m/s (a blowdown pulse's gas is denser, not
        // faster). Backflow keeps its sign.
        let a = PI * 0.25 * 0.04 * 0.04;
        assert_relative_eq!(
            duct_jet_speed(0.3, 101_325.0, 600.0, a),
            605.86,
            max_relative = 1e-4
        );
        assert_relative_eq!(
            duct_jet_speed(0.3, 2e5, 600.0, a),
            372.76,
            max_relative = 1e-4
        );
        assert_relative_eq!(
            duct_jet_speed(-0.3, 2e5, 600.0, a),
            -372.76,
            max_relative = 1e-4
        );
    }

    #[test]
    fn no_outflow_makes_no_jet_noise() {
        // an idling engine's tail flow swings through zero every pulse: while nothing blows out
        // there is no jet, so no mixing noise — not the band-pass's leftover state
        let dt = 1.0 / 192_000.0;
        let mut j = JetNoise::new(7);
        for _ in 0..2_000 {
            j.step(20.0, 0.05, 0.6, 3.0, dt);
        }
        for k in 0..2_000 {
            let p = j.step(-3.0, 0.05, 0.6, 3.0, dt);
            assert_eq!(p, 0.0, "step {k}: {p} Pa with the flow reversed");
        }
        // and blowing again, it is back at the correlation's level
        let n = 20_000;
        let rms = ((0..n)
            .map(|_| j.step(20.0, 0.05, 0.6, 3.0, dt).powi(2))
            .sum::<f64>()
            / n as f64)
            .sqrt();
        let want = jet_p_rms(20.0, 0.05, 0.6, 3.0);
        assert!((rms / want - 1.0).abs() < 0.15, "{rms} vs {want}");
    }

    #[test]
    fn a_cold_jet_has_the_correlations_level() {
        // V = 100 m/s (M = 0.29155), D = 50 mm (A = 1.9635e-3 m²), ambient density, R = 7.5 m:
        // 141 + 75·log(0.29155) − 10·log(1 + 0.01·0.29155^4.5) + 10·log(1.9635e-3) − 20·log(7.5)
        // = 141 − 40.150 − 0.0002 − 27.069 − 17.501 = 56.28 dB
        assert_relative_eq!(
            jet_oaspl_db(100.0, 0.05, 1.204, 7.5),
            56.282,
            epsilon = 0.01
        );
    }

    #[test]
    fn the_level_follows_lighthills_eighth_power() {
        // twice the speed: 75·log(2) = 22.58 dB (the 0.01·M^4.5 term changes it by < 0.01 dB)
        let up = jet_oaspl_db(160.0, 0.05, 1.204, 7.5) - jet_oaspl_db(80.0, 0.05, 1.204, 7.5);
        assert_relative_eq!(up, 22.58, epsilon = 0.02);
        // and twice the distance, −6.02 dB
        let far = jet_oaspl_db(100.0, 0.05, 1.204, 15.0) - jet_oaspl_db(100.0, 0.05, 1.204, 7.5);
        assert_relative_eq!(far, -6.021, epsilon = 0.001);
    }

    #[test]
    fn a_slow_hot_jet_is_louder_than_a_cold_one() {
        // M = 0.29155: w = 3·M^3.5/(0.6 + M^3.5) − 1 = −0.93456; exhaust gas at 0.567 kg/m³
        // against 1.204: 10·w·log(0.567/1.204) = +3.056 dB
        let hot = jet_oaspl_db(100.0, 0.05, 0.567, 7.5) - jet_oaspl_db(100.0, 0.05, 1.204, 7.5);
        assert_relative_eq!(hot, 3.056, epsilon = 0.005);
    }

    #[test]
    fn no_outflow_makes_no_jet() {
        assert_eq!(jet_oaspl_db(0.0, 0.05, 1.2, 7.5), f64::NEG_INFINITY);
        assert_eq!(jet_oaspl_db(-50.0, 0.05, 1.2, 7.5), f64::NEG_INFINITY);
        let mut j = JetNoise::new(1);
        let dt = 1.0 / 192_000.0;
        assert!((0..1000).all(|_| j.step(-50.0, 0.05, 1.2, 7.5, dt) == 0.0));
        // nor does a closed pipe or a listener at the outlet itself
        assert_eq!(jet_oaspl_db(100.0, 0.0, 1.2, 7.5), f64::NEG_INFINITY);
        assert_eq!(jet_oaspl_db(100.0, 0.05, 1.2, 0.0), f64::NEG_INFINITY);
    }

    #[test]
    fn the_linear_level_is_the_decibel_one() {
        // the per-step pressure is the correlation's level, 20 µPa·10^(L/20), to round-off
        for (v, d, rho, r) in [
            (100.0, 0.05, 1.204, 7.5),
            (100.0, 0.05, 0.567, 7.5),
            (686.0, 0.05, 1.204, 7.5),
            (30.0, 0.08, 0.4, 3.0),
            (300.0, 0.002, 1.204, 15.0),
        ] {
            assert_relative_eq!(
                jet_p_rms(v, d, rho, r),
                20e-6 * 10f64.powf(jet_oaspl_db(v, d, rho, r) / 20.0),
                max_relative = 1e-12
            );
        }
        assert_eq!(jet_p_rms(0.0, 0.05, 1.2, 7.5), 0.0);
        assert_eq!(jet_p_rms(100.0, 0.0, 1.2, 7.5), 0.0);
        assert_eq!(jet_p_rms(100.0, 0.05, 1.2, 0.0), 0.0);
    }

    #[test]
    fn a_fast_jet_loses_a_little_to_its_mach_term() {
        // M = 2 (V = 686 m/s), cold, D = 50 mm, R = 7.5 m: 141 + 75·log(2) − 10·log(1 + 0.01·2^4.5)
        // + 10·log(1.9635e-3) − 20·log(7.5) = 141 + 22.577 − 0.886 − 27.069 − 17.501 = 118.12 dB
        assert_relative_eq!(
            jet_oaspl_db(686.0, 0.05, 1.204, 7.5),
            118.120,
            epsilon = 0.01
        );
    }

    #[test]
    fn the_band_peaks_at_its_strouhal_frequency_two_octaves_wide() {
        // fc = 400 Hz ≪ fs = 192 kHz, so the analog band-pass H = (jω/Qω₀)/(1 − ω²/ω₀² + jω/Qω₀):
        // 1 at ω₀, and an octave either side (2/0.7)/√((1 − 4)² + (2/0.7)²) = 0.6897
        let dt = 1.0 / 192_000.0;
        let gain = |f: f64| {
            let mut j = JetNoise::new(1);
            let y: Vec<f64> = (0..192_000)
                .map(|n| j.band((2.0 * PI * f * n as f64 * dt).sin(), 400.0, dt))
                .collect();
            y[96_000..].iter().fold(0.0f64, |m, v| m.max(v.abs()))
        };
        assert_relative_eq!(gain(400.0), 1.0, max_relative = 2e-3);
        assert_relative_eq!(gain(800.0), 0.6897, max_relative = 2e-3);
        assert_relative_eq!(gain(200.0), 0.6897, max_relative = 2e-3);
    }

    #[test]
    fn the_noise_is_vignas_xorshift64_star() {
        // the first draws for seed 7, from the published algorithm (Vigna 2016, "An experimental
        // exploration of Marsaglia's xorshift generators, scrambled", xorshift64*: shifts 12, 25,
        // 27, multiplier 2685821657736338717) run independently, top 53 bits to [−√3, √3)
        let mut j = JetNoise::new(7);
        assert_eq!(
            [j.white(), j.white(), j.white()],
            [
                -0.336_660_087_749_421_47,
                -0.326_175_457_211_438,
                0.315_383_878_342_838_76
            ]
        );
    }

    #[test]
    fn a_thin_fast_jet_keeps_its_level_with_its_peak_past_nyquist() {
        // V = 300 m/s through D = 2 mm peaks at 0.2·V/D = 30 kHz, past the 24 kHz Nyquist of a
        // 48 kHz step: the band is held at 0.2·fs and the signal still carries the level
        let dt = 1.0 / 48_000.0;
        let mut j = JetNoise::new(3);
        let xs: Vec<f64> = (0..200_000)
            .map(|_| j.step(300.0, 0.002, 1.204, 7.5, dt))
            .skip(10_000)
            .collect();
        let rms = (xs.iter().map(|x| x * x).sum::<f64>() / xs.len() as f64).sqrt();
        let level = 20e-6 * 10f64.powf(jet_oaspl_db(300.0, 0.002, 1.204, 7.5) / 20.0);
        assert_relative_eq!(rms, level, max_relative = 0.1);
    }

    #[test]
    fn the_signal_carries_the_level_around_its_strouhal_peak() {
        // steady 100 m/s jet: rms within 5 % of 10^(56.282/20)·20 µPa = 0.013035 Pa, and most
        // of its energy near f = 0.2·V/D = 400 Hz (more within 200–800 Hz than outside)
        let dt = 1.0 / 192_000.0;
        let mut j = JetNoise::new(7);
        let xs: Vec<f64> = (0..400_000)
            .map(|_| j.step(100.0, 0.05, 1.204, 7.5, dt))
            .skip(20_000)
            .collect();
        let rms = (xs.iter().map(|x| x * x).sum::<f64>() / xs.len() as f64).sqrt();
        assert_relative_eq!(rms, 0.013_035, max_relative = 0.05);
        // energy in 200–800 Hz from the DFT power at a few bins inside and outside
        let power = |f: f64| {
            let w = 2.0 * PI * f * dt;
            let (mut re, mut im) = (0.0, 0.0);
            for (n, x) in xs.iter().enumerate() {
                re += x * (w * n as f64).cos();
                im += x * (w * n as f64).sin();
            }
            re * re + im * im
        };
        let inside: f64 = [300.0, 400.0, 550.0].iter().map(|f| power(*f)).sum();
        let outside: f64 = [50.0, 3_000.0, 6_000.0].iter().map(|f| power(*f)).sum();
        assert!(
            inside > 3.0 * outside,
            "inside {inside:.3e} outside {outside:.3e}"
        );
    }

    // --- duct flow noise (Davies & Holland 1999, §4) ---

    #[test]
    fn the_duct_law_by_hand() {
        // W = K·ρ·A·U⁴/c = 1e-4 · 0.6 · 2e-3 · 50⁴ / 500 = 1e-4 · 7500 / 500 = 1.5e-3 W
        let w = duct_flow_power_w(1e-4, 0.6, 2e-3, 50.0, 500.0);
        assert!((w - 1.5e-3).abs() < 1e-12, "{w}");
        // U⁴: twice the speed, sixteen times the power
        let w2 = duct_flow_power_w(1e-4, 0.6, 2e-3, 100.0, 500.0);
        assert!((w2 / w - 16.0).abs() < 1e-9, "{}", w2 / w);
    }

    #[test]
    fn cut_on_of_a_50mm_pipe_in_hot_gas() {
        // 1.84·500/(π·0.05) = 920/0.157080 = 5856.9 Hz
        let f = duct_cut_on_hz(500.0, 0.05);
        assert!((f - 5856.9).abs() < 0.2, "{f}");
    }

    #[test]
    fn plane_wave_level_by_hand() {
        // √(½·1.5e-3·400/2e-3) = √150 = 12.247 Pa
        let p = plane_wave_rms_pa(1.5e-3, 400.0, 2e-3);
        assert!((p - 150f64.sqrt()).abs() < 1e-9, "{p}");
    }

    #[test]
    fn no_flow_no_duct_noise() {
        let mut j = DuctJet::new(3);
        for u in [0.0, -20.0] {
            for _ in 0..1000 {
                assert_eq!(j.step(u, 0.6, 500.0, 0.05, 0.1, 1.0 / 48_000.0), 0.0);
            }
        }
    }

    #[test]
    fn a_duct_jet_is_deterministic() {
        let (mut a, mut b) = (DuctJet::new(7), DuctJet::new(7));
        for _ in 0..10_000 {
            let (x, y) = (
                a.step(40.0, 0.6, 500.0, 0.05, 0.1, 1.0 / 48_000.0),
                b.step(40.0, 0.6, 500.0, 0.05, 0.1, 1.0 / 48_000.0),
            );
            assert_eq!(x.to_bits(), y.to_bits());
        }
    }

    fn duct_rms(u: f64, d_jet: f64, d_down: f64, dt: f64) -> f64 {
        let mut j = DuctJet::new(11);
        let n = (0.5 / dt) as usize;
        let s: f64 = (0..n)
            .map(|_| j.step(u, 0.6, 500.0, d_jet, d_down, dt).powi(2))
            .sum();
        (s / n as f64).sqrt()
    }

    #[test]
    fn the_duct_jet_rms_follows_u_squared() {
        // p ∝ √W ∝ U²; a 20 mm downstream duct puts the cut-on at 14.6 kHz, out of the way
        let r =
            duct_rms(40.0, 0.05, 0.02, 1.0 / 48_000.0) / duct_rms(20.0, 0.05, 0.02, 1.0 / 48_000.0);
        assert!((r - 4.0).abs() < 0.4, "{r}");
    }

    #[test]
    fn a_coarse_step_stays_finite() {
        let mut j = DuctJet::new(5);
        let dt = 1.0 / 12_000.0;
        let mut s = 0.0;
        for _ in 0..12_000 {
            let x = j.step(300.0, 0.6, 500.0, 0.01, 0.05, dt);
            assert!(x.is_finite());
            s += x * x;
        }
        let coarse = (s / 12_000.0).sqrt();
        let fine = duct_rms(300.0, 0.01, 0.05, 1.0 / 48_000.0);
        assert!(coarse < 10.0 * fine, "coarse {coarse} fine {fine}");
    }
}
