//! Sound through turbulent air. Temperature and wind fluctuations scatter part of a wave out of
//! its coherent (mean) field: Ostashev & Wilson, *Acoustics in Moving Inhomogeneous Media*, 2nd ed.
//! (2016), §7.5.1, eq. 7.184 (von Kármán spectra), the mean field decays as e^{−γx} with
//!
//! γ = (√π Γ(5/6) / (4 Γ(1/3))) k² (β_c² σ_T² L_T / T₀² + 4 σ_v² L_v / c₀²),
//!
//! where σ_T, σ_v are the temperature and velocity fluctuations' standard deviations and L_T, L_v
//! their von Kármán length scales; β_c = 1 in air (their eq. 6.83). Scattering takes nothing
//! from the wave's power: what leaves the mean field reaches the ear as a field of random phase.
//! A path's random delay τ of variance s² does both: ⟨e^{iωτ}⟩ = e^{−ω²s²/2}, which is e^{−γx} at
//! every frequency when s² = 2γx/ω² (γ ∝ k² = ω²/c₀²).
//!
//! What turbulence the air holds: Ostashev & Wilson §6.2.4, eq. 6.52, for the shear-generated
//! surface layer (no heat flux, their "mostly cloudy" case): σ_v² = 3.0 u*², L_v = 1.8 z, and
//! the mean wind v(z) = (u*/κ) ln(z/z₀) (eq. 2.44 with Ψ_m = 0), κ = 0.40, z₀ = 0.01 m (flat
//! ground, short grass, their §2.2.3). Their reference cases take u* = 0.1, 0.3 and 0.6 m/s for
//! light, moderate and strong wind.

/// √π Γ(5/6) / (4 Γ(1/3)) = 1.772 454 × 1.128 787 / (4 × 2.678 939) = 0.186 709 (eq. 7.184).
pub const VON_KARMAN_EXTINCTION: f64 = 0.186_709;
/// von Kármán's constant (Ostashev & Wilson §2.2.3).
pub const KAPPA: f64 = 0.40;
/// Roughness length of flat ground with short grass, m (Ostashev & Wilson §2.2.3).
pub const ROUGHNESS_M: f64 = 0.01;

/// The fluctuations along a path: σ_T/T₀, L_T (m), σ_v (m/s), L_v (m).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Turbulence {
    pub sigma_t_rel: f64,
    pub l_t_m: f64,
    pub sigma_v_m_s: f64,
    pub l_v_m: f64,
}

impl Turbulence {
    /// The shear-generated surface layer at `height_m` under friction velocity `u_star` (eq. 6.52;
    /// no heat flux, so no temperature fluctuations).
    pub fn surface_layer(u_star: f64, height_m: f64) -> Self {
        Self {
            sigma_t_rel: 0.0,
            l_t_m: 0.0,
            sigma_v_m_s: 3f64.sqrt() * u_star,
            l_v_m: 1.8 * height_m,
        }
    }

    /// The extinction coefficient γ of the mean field at wavenumber `k` (rad/m) in air of sound
    /// speed `c0`, 1/m (eq. 7.184).
    pub fn extinction_per_m(&self, k: f64, c0: f64) -> f64 {
        VON_KARMAN_EXTINCTION * k * k * self.spectrum_weight(c0)
    }

    /// σ_T² L_T / T₀² + 4 σ_v² L_v / c₀², m: what eq. 7.184 multiplies k² by.
    fn spectrum_weight(&self, c0: f64) -> f64 {
        self.sigma_t_rel.powi(2) * self.l_t_m
            + 4.0 * self.sigma_v_m_s.powi(2) * self.l_v_m / (c0 * c0)
    }

    /// The variance of the random delay, s², that takes the mean field over `path_m` as
    /// [`Turbulence::extinction_per_m`] does at every frequency: s² = 2γx/ω².
    pub fn delay_variance_s2(&self, path_m: f64, c0: f64) -> f64 {
        // γ = A k² = A ω²/c₀², so 2γx/ω² = 2 A x/c₀² whatever the frequency
        2.0 * VON_KARMAN_EXTINCTION * self.spectrum_weight(c0) * path_m / (c0 * c0)
    }
}

/// The mean wind at `height_m` under friction velocity `u_star`, m/s: the logarithmic profile
/// (eq. 2.44, neutral).
pub fn wind_m_s(u_star: f64, height_m: f64) -> f64 {
    if height_m <= ROUGHNESS_M {
        return 0.0;
    }
    u_star / KAPPA * (height_m / ROUGHNESS_M).ln()
}

/// The Gaussian correlation scale of the eddies over their von Kármán length scale:
/// 2Γ(5/6)/Γ(1/3) = 2 × 1.128 787/2.678 939 = 0.8427 (Ostashev & Wilson eq. 6.49, equal integral
/// scales).
pub const GAUSSIAN_SCALE: f64 = 0.8427;

/// The random delays of several paths through the same eddies, in samples. Each path's delay is
/// a first-order (AR(1)) Gaussian process of its own variance and the eddies' correlation time
/// (the time the wind takes to carry one eddy across, Taylor's frozen turbulence). Two parallel
/// paths `d` apart see correlated delays: with the Gaussian correlation B(R) = σ² e^{−R²/ℓ²}
/// (eq. 6.39–6.40), the delays' covariance over a path X ≫ ℓ is X ∫ B(√(s² + d²)) ds, so their
/// correlation is e^{−d²/ℓ²}, ℓ = [`GAUSSIAN_SCALE`] · L_v.
#[derive(Debug, Clone)]
pub struct EddyDelays {
    /// Lower-triangular factor of the paths' correlation, each row scaled by its path's σ.
    mix: Vec<Vec<f64>>,
    /// Independent unit-variance AR(1) processes, one per path.
    state: Vec<f64>,
    /// e^{−dt/T} and √(1 − a²).
    a: f64,
    b: f64,
    rng: u64,
}

impl EddyDelays {
    /// `variances_s2`: each path's s²; `places_m`: where each path's source sits (two
    /// coordinates in the plane across the paths, m; the paths share their far end, the ear);
    /// `scale_m`: the eddies' von Kármán length L_v; `correlation_s`: their correlation time.
    pub fn new(
        variances_s2: &[f64],
        places_m: &[(f64, f64)],
        scale_m: f64,
        correlation_s: f64,
        dt: f64,
        seed: u64,
    ) -> Self {
        let n = variances_s2.len();
        let sd: Vec<f64> = variances_s2
            .iter()
            .map(|v| v.max(0.0).sqrt() / dt)
            .collect();
        let ell = GAUSSIAN_SCALE * scale_m;
        let rho = |i: usize, j: usize| {
            let (p, q) = (
                places_m.get(i).copied().unwrap_or_default(),
                places_m.get(j).copied().unwrap_or_default(),
            );
            let d2 = (p.0 - q.0).powi(2) + (p.1 - q.1).powi(2);
            if ell > 0.0 {
                (-d2 / (ell * ell)).exp()
            } else if d2 == 0.0 {
                1.0
            } else {
                0.0
            }
        };
        // Cholesky factor of the correlation (a column whose pivot vanishes, a path that
        // repeats an earlier one, takes nothing of its own), then each row scaled by its σ
        let mut mix = vec![vec![0.0; n]; n];
        for j in 0..n {
            let pivot = rho(j, j) - (0..j).map(|k| mix[j][k] * mix[j][k]).sum::<f64>();
            mix[j][j] = pivot.max(0.0).sqrt();
            for i in j + 1..n {
                let dot: f64 = (0..j).map(|k| mix[i][k] * mix[j][k]).sum();
                mix[i][j] = if mix[j][j] > 1e-9 {
                    (rho(i, j) - dot) / mix[j][j]
                } else {
                    0.0
                };
            }
        }
        for (row, s) in mix.iter_mut().zip(&sd) {
            row.iter_mut().for_each(|m| *m *= s);
        }
        let a = if correlation_s > 0.0 {
            (-dt / correlation_s).exp()
        } else {
            0.0
        };
        let mut d = Self {
            mix,
            state: vec![0.0; n],
            a,
            b: (1.0 - a * a).sqrt(),
            rng: seed.max(1),
        };
        // start every process at its stationary spread
        for k in 0..n {
            d.state[k] = d.gaussian();
        }
        d
    }

    /// The largest path's σ, samples.
    pub fn max_sd(&self) -> f64 {
        self.mix
            .iter()
            .map(|row| row.iter().map(|m| m * m).sum::<f64>().sqrt())
            .fold(0.0, f64::max)
    }

    /// Near-Gaussian draw of unit variance from three uniforms of ±1 (xorshift64*, as the
    /// engine's own generator): the processes' start.
    fn gaussian(&mut self) -> f64 {
        (0..3).map(|_| self.uniform()).sum()
    }

    /// Uniform in −1..1.
    fn uniform(&mut self) -> f64 {
        let r = &mut self.rng;
        *r ^= *r >> 12;
        *r ^= *r << 25;
        *r ^= *r >> 27;
        let x = r.wrapping_mul(0x2545_F491_4F6C_DD1D);
        (x >> 11) as f64 / (1u64 << 52) as f64 - 1.0
    }

    /// One step: each path's delay, samples, into `out`.
    pub fn next(&mut self, out: &mut [f64]) {
        // one uniform of unit variance per step: the process sums ~T/dt of them, Gaussian by
        // the central limit long before its correlation time
        for k in 0..self.state.len() {
            let g = 3f64.sqrt() * self.uniform();
            self.state[k] = self.a * self.state[k] + self.b * g;
        }
        for (i, o) in out.iter_mut().enumerate().take(self.mix.len()) {
            *o = self.mix[i]
                .iter()
                .zip(&self.state)
                .map(|(m, s)| m * s)
                .sum();
        }
    }
}

/// A fractional delay line read `offset + τ` samples back, τ within ±(offset − 1), through a
/// four-point Lagrange interpolator: a linear one would take (1 − cos ωΔt)/3 of the power on
/// average as τ wanders (4.5 % at 4 kHz and 48 kHz), the cubic under 0.1 %.
#[derive(Debug, Clone)]
pub struct DelayLine {
    buf: Vec<f64>,
    pos: usize,
    offset: f64,
}

impl DelayLine {
    /// Room for τ up to `reach` samples either way.
    pub fn new(reach: f64) -> Self {
        let offset = reach.max(0.0).ceil() + 2.0;
        Self {
            buf: vec![0.0; 2 * offset as usize + 3],
            pos: 0,
            offset,
        }
    }

    /// The most τ may stray, samples.
    pub fn reach(&self) -> f64 {
        self.offset - 1.0
    }

    /// One step: `x` in, the line read `offset + tau` back out.
    pub fn process(&mut self, x: f64, tau: f64) -> f64 {
        let len = self.buf.len();
        self.buf[self.pos] = x;
        let back = self.offset + tau.clamp(-self.reach(), self.reach());
        let whole = back.floor();
        let mu = back - whole;
        let at = |j: usize| self.buf[(self.pos + 2 * len + 1 - whole as usize - j) % len];
        let (p0, p1, p2, p3) = (at(0), at(1), at(2), at(3));
        let y = -mu * (mu - 1.0) * (mu - 2.0) / 6.0 * p0
            + (mu + 1.0) * (mu - 1.0) * (mu - 2.0) / 2.0 * p1
            - (mu + 1.0) * mu * (mu - 2.0) / 2.0 * p2
            + (mu + 1.0) * mu * (mu - 1.0) / 6.0 * p3;
        self.pos = (self.pos + 1) % len;
        y
    }
}

/// One path's random delay ([`EddyDelays`] of one path through a [`DelayLine`]).
#[derive(Debug, Clone)]
pub struct RandomDelay {
    line: DelayLine,
    eddies: EddyDelays,
    tau: [f64; 1],
}

impl RandomDelay {
    /// `variance_s2`: s²; `correlation_s`: the process's correlation time; `dt`: the step;
    /// `seed`: the generator's start (non-zero).
    pub fn new(variance_s2: f64, correlation_s: f64, dt: f64, seed: u64) -> Self {
        let eddies = EddyDelays::new(&[variance_s2], &[(0.0, 0.0)], 0.0, correlation_s, dt, seed);
        // τ stays within ±6σ (a Gaussian leaves it once in 5·10⁸ draws; clamped there)
        Self {
            line: DelayLine::new(6.0 * eddies.max_sd()),
            eddies,
            tau: [0.0],
        }
    }

    /// One step: the path's input in, what reaches its end out.
    pub fn process(&mut self, x: f64) -> f64 {
        self.eddies.next(&mut self.tau);
        self.line.process(x, self.tau[0])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    #[test]
    fn ostashev_s_jet_experiment_by_hand() {
        // Ostashev & Wilson §7.6.1: σ_v = 0.217·v, L_v = 8.97 cm; at v = 10 m/s and 25 kHz
        // (c₀ = 343 m/s): k = 2π·25 000/343 = 457.958 rad/m, k² = 209 725.5;
        // 4σ_v²L_v/c₀² = 4 × 2.17² × 0.0897 / 343² = 1.689 55/117 649 = 1.436 10e-5;
        // γ = 0.186 709 × 209 725.5 × 1.436 10e-5 = 0.5623 m⁻¹, inside the 0.35–2.13 m⁻¹ their
        // trials measured.
        let t = Turbulence {
            sigma_t_rel: 0.0,
            l_t_m: 0.0,
            sigma_v_m_s: 2.17,
            l_v_m: 0.0897,
        };
        let k = 2.0 * std::f64::consts::PI * 25_000.0 / 343.0;
        assert_relative_eq!(t.extinction_per_m(k, 343.0), 0.5623, max_relative = 1e-3);
    }

    #[test]
    fn a_temperature_fluctuation_scatters_as_its_share_of_the_sound_speed() {
        // σ_T/T₀ = 0.01 over L_T = 0.5 m, still air, at k = 10 rad/m:
        // γ = 0.186 709 × 100 × 1e-4 × 0.5 = 9.3355e-4 m⁻¹
        let t = Turbulence {
            sigma_t_rel: 0.01,
            l_t_m: 0.5,
            sigma_v_m_s: 0.0,
            l_v_m: 0.0,
        };
        assert_relative_eq!(
            t.extinction_per_m(10.0, 343.0),
            9.3355e-4,
            max_relative = 1e-4
        );
    }

    #[test]
    fn moderate_wind_over_short_grass() {
        // eq. 6.52 at u* = 0.3 m/s, z = 1 m: σ_v = √3 × 0.3 = 0.519 615 m/s, L_v = 1.8 m;
        // eq. 2.44: v = 0.3/0.40 × ln(1/0.01) = 0.75 × 4.605 170 = 3.453 878 m/s
        let t = Turbulence::surface_layer(0.3, 1.0);
        assert_relative_eq!(t.sigma_v_m_s, 0.519_615, max_relative = 1e-5);
        assert_relative_eq!(t.l_v_m, 1.8, max_relative = 1e-12);
        assert_eq!(t.sigma_t_rel, 0.0);
        assert_relative_eq!(wind_m_s(0.3, 1.0), 3.453_878, max_relative = 1e-6);
    }

    #[test]
    fn the_delay_takes_the_mean_field_as_the_extinction_does_at_every_frequency() {
        let (t, c0, x) = (Turbulence::surface_layer(0.3, 0.5), 343.0, 3.0);
        let s2 = t.delay_variance_s2(x, c0);
        assert!(s2 > 0.0, "{s2}");
        for f in [1000.0, 8000.0] {
            let w = 2.0 * std::f64::consts::PI * f;
            assert_relative_eq!(
                (-w * w * s2 / 2.0).exp(),
                (-t.extinction_per_m(w / c0, c0) * x).exp(),
                max_relative = 1e-9
            );
        }
    }

    #[test]
    fn paths_through_the_same_eddies_share_their_delays_as_far_apart_as_they_are() {
        // L_v = 1 m: ℓ = 0.8427 m. Two paths in one place move together; two ℓ apart correlate
        // as e^{−1} = 0.368; the third, far off, not at all.
        let dt = 1e-3;
        let ell = GAUSSIAN_SCALE;
        let mut e = EddyDelays::new(
            &[1e-6; 3],
            &[(0.0, 0.0), (0.0, 0.0), (0.6 * ell, 0.8 * ell)],
            1.0,
            0.01,
            dt,
            3,
        );
        let mut far = EddyDelays::new(&[1e-6; 2], &[(0.0, 0.0), (50.0, 0.0)], 1.0, 0.01, dt, 5);
        let (mut t, mut u) = ([0.0; 3], [0.0; 2]);
        let (mut s01, mut s02, mut s00, mut s22, mut f01, mut f00, mut f11) =
            (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        for _ in 0..400_000 {
            e.next(&mut t);
            far.next(&mut u);
            assert_eq!(t[0], t[1]);
            (s01, s02, s00, s22) = (
                s01 + t[0] * t[1],
                s02 + t[0] * t[2],
                s00 + t[0] * t[0],
                s22 + t[2] * t[2],
            );
            (f01, f00, f11) = (f01 + u[0] * u[1], f00 + u[0] * u[0], f11 + u[1] * u[1]);
        }
        let near = s02 / (s00 * s22).sqrt();
        assert!(
            (near - (-1f64).exp()).abs() < 0.05,
            "correlation one ℓ apart {near}"
        );
        assert!((s01 / s00 - 1.0).abs() < 1e-12);
        let apart = f01 / (f00 * f11).sqrt();
        assert!(apart.abs() < 0.05, "correlation 50 m apart {apart}");
        // each path keeps its own spread: s = 1 ms is 1 sample at this step
        assert!(
            ((s22 / 400_000.0).sqrt() - 1.0).abs() < 0.1,
            "{}",
            (s22 / 400_000.0).sqrt()
        );
    }

    #[test]
    fn a_random_delay_keeps_the_power_and_halves_the_mean_field_where_it_should() {
        // a 4 kHz tone through a delay of s² = 2 ln 2/ω²: ⟨e^{iωτ}⟩ = e^{−ln 2} = 0.5 of the
        // mean field is left, and the power stays (scattering only moves it)
        let (f, dt) = (4000.0, 1.0 / 192_000.0);
        let w = 2.0 * std::f64::consts::PI * f;
        let mut d = RandomDelay::new(2.0 * 2f64.ln() / (w * w), 0.002, dt, 7);
        let n = (8.0 / dt) as usize;
        let (mut zx, mut zy, mut px, mut py) = ((0.0, 0.0), (0.0, 0.0), 0.0, 0.0);
        for i in 0..n {
            let t = i as f64 * dt;
            let x = (w * t).sin();
            let y = d.process(x);
            if t > 0.5 {
                let (c, s) = ((w * t).cos(), (w * t).sin());
                zx = (zx.0 + x * c, zx.1 + x * s);
                zy = (zy.0 + y * c, zy.1 + y * s);
                px += x * x;
                py += y * y;
            }
        }
        let mean = (zy.0.hypot(zy.1)) / (zx.0.hypot(zx.1));
        assert!((mean - 0.5).abs() < 0.05, "mean field left {mean}");
        assert!((py / px - 1.0).abs() < 0.03, "power ratio {}", py / px);
    }
}
