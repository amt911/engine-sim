//! A circular chamber crossed between ports off its axis, its side wall lined, by modal
//! expansion in three dimensions (Selamet & Ji, *JSV* 213 (1998) 601; Munjal, *Acoustics of
//! Ducts and Mufflers*, 2nd ed., §7.4): each transverse mode J_m(k_r r)·cos mθ of the chamber
//! carries its own axial field exactly (cot and csc of k_z L between the end plates); the ports
//! are uniform pistons on the rigid end plates; the packing lines the shell as a locally reacting
//! wall (fibre `lining` deep on the rigid shell: Z_w = −j Z̃ cot(k̃ d), Nice's fit as in
//! [`crate::silencer2d`]), each mode's k_r found from the rigid one by Newton.
//!
//! What a straight-through can (1D, or 2D axisymmetric) cannot hold: above the first transverse
//! mode the treble crosses an open can down its axis (a rigid concentric can of Ø 213 mm on 50 mm
//! pipes passes 2.9–8 kHz at 0–4 dB). Ports off the axis on opposite sides leave no line of
//! sight: the treble reaches the outlet only through the chamber's modes, which the lining takes.

use crate::silencer2d::{Cascade, EqMemo, Gas};
use num_complex::Complex64 as C;

/// Circumferential orders and radial orders kept: a 50 mm port's piston average falls as
/// (k_r a)^−3/2, below 1 % of the plane mode's past k_r a ≈ 20 in a can of Ø 130 mm.
const M_MAX: usize = 25;
const N_MAX: usize = 14;

/// One chamber: air radius `radius` (inside the lining), length `len`, ports of radius
/// `port_radius` with their centres `offset` off the axis on opposite sides, and fibre of flow
/// resistivity (Pa·s/m²) lining the shell `depth` m deep behind the air (None: a rigid wall).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Chamber {
    pub radius: f64,
    pub len: f64,
    pub port_radius: f64,
    pub offset: f64,
    pub lining: Option<(f64, f64)>,
}

/// J_m(z) and J_m'(z) for integer m ≥ 0; NaN where they overflow.
fn jm(m: usize, z: C) -> (C, C) {
    let nan = C::new(f64::NAN, f64::NAN);
    let s = complex_bessel::Scaling::Unscaled;
    if m == 0 {
        return match complex_bessel::besselj_seq(0.0, z, 2, s) {
            Ok(v) if v.values.len() == 2 => (v.values[0], -v.values[1]),
            _ => (nan, nan),
        };
    }
    match complex_bessel::besselj_seq((m - 1) as f64, z, 3, s) {
        Ok(v) if v.values.len() == 3 => (v.values[1], 0.5 * (v.values[0] - v.values[2])),
        _ => (nan, nan),
    }
}

/// The mean over a disc of radius `a` centred `d` off the axis of J_m(k·r)·cos mθ (θ from the
/// disc's centre): J_m(k d)·2J₁(k a)/(k a), Graf's addition theorem (Abramowitz & Stegun 9.1.79).
pub fn piston_average(m: usize, k: C, d: f64, a: f64) -> C {
    let ka = k * a;
    let disc = if ka.norm() < 1e-12 {
        C::new(1.0, 0.0)
    } else {
        2.0 * jm(1, ka).0 / ka
    };
    jm(m, k * d).0 * disc
}

/// The rigid wall's zeros for every m ≤ [`M_MAX`], [`N_MAX`] each: found once, a pure function.
fn rigid_table() -> &'static [Vec<f64>] {
    static TABLE: std::sync::OnceLock<Vec<Vec<f64>>> = std::sync::OnceLock::new();
    TABLE.get_or_init(|| (0..=M_MAX).map(|m| rigid_zeros(m, N_MAX)).collect())
}

/// Zeros of J_m' on the real axis, ascending, `n` of them (for m = 0 the plane mode's 0 first).
fn rigid_zeros(m: usize, n: usize) -> Vec<f64> {
    let mut out = Vec::with_capacity(n);
    if m == 0 {
        out.push(0.0);
    }
    let d = |x: f64| jm(m, C::new(x, 0.0)).1.re;
    let mut x = (m as f64).max(0.5);
    let step = 0.05;
    let mut prev = d(x);
    while out.len() < n && x < 400.0 {
        let next = x + step;
        let v = d(next);
        if prev.signum() != v.signum() && prev != 0.0 {
            // bisect the bracket
            let (mut lo, mut hi, mut flo) = (x, next, prev);
            for _ in 0..60 {
                let mid = 0.5 * (lo + hi);
                let fm = d(mid);
                if fm.signum() == flo.signum() {
                    lo = mid;
                    flo = fm;
                } else {
                    hi = mid;
                }
            }
            out.push(0.5 * (lo + hi));
        }
        x = next;
        prev = v;
    }
    out
}

/// One transverse mode of a circular duct: J_m(k_r r)·cos mθ (and sin mθ for m ≥ 1), its
/// radial wavenumber `kr` (complex off a lined wall) and `lam`, (1/S)∫ψ² dS over the section
/// with no conjugate (the lined modes are orthogonal without it), halved for m ≥ 1.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Mode {
    pub m: usize,
    pub kr: C,
    pub lam: C,
}

/// The transverse modes of a duct of air radius `radius` at `f` Hz in `gas`, its shell rigid
/// or lined `lining` = (depth m, resistivity Pa·s/m²) as in [`Chamber`]: for every m ≤
/// [`M_MAX`] the roots of x·J_m'(x) + j kRβ·J_m(x) = 0, each found by Newton from the rigid
/// wall's zero (the plane mode off a soft wall: −x²/2 + j kRβ = 0).
pub(crate) fn modes(radius: f64, lining: Option<(f64, f64)>, f: f64, gas: Gas) -> Vec<Mode> {
    let k = 2.0 * std::f64::consts::PI * f / gas.c;
    let (rho, z0) = (gas.rho, gas.rho * gas.c);
    let r = radius;
    // the wall's admittance ratio β = ρc/Z_w: Z_w = −j Z̃ cot(k̃ d) over a rigid shell
    let beta = match lining {
        Some((d, res)) if d > 0.0 => {
            let (zt, kt) = crate::silencer2d::fibre(f, res, z0, k, rho);
            let zw = -C::i() * zt / (kt * d).tan();
            z0 / zw
        }
        _ => C::new(0.0, 0.0),
    };
    let jkrb = C::i() * k * r * beta;
    let mut out = Vec::new();
    for m in 0..=M_MAX {
        let mf = m as f64;
        let mut seen: Vec<C> = Vec::new();
        for &lam in &rigid_table()[m] {
            // F' = −(x − m²/x)J_m + j kRβ J_m'
            let mut x = if lam > 0.0 {
                C::new(lam, 0.0)
            } else {
                (2.0 * jkrb).sqrt()
            };
            let mut ok = x.norm() < 1e-12;
            for _ in 0..60 {
                if ok {
                    break;
                }
                let (j, jp) = jm(m, x);
                let fx = x * jp + jkrb * j;
                let dfx = -(x - mf * mf / x) * j + jkrb * jp;
                let step = fx / dfx;
                if !step.is_finite() {
                    break;
                }
                x -= step;
                ok = step.norm() < 1e-11 * x.norm().max(1.0);
            }
            if !ok || seen.iter().any(|y| (x - y).norm() < 1e-6) {
                continue;
            }
            seen.push(x);
            let (j, jp) = jm(m, x);
            // a cos mθ mode of m ≥ 1 holds half of the section's integral
            let norm = if x.norm() < 1e-12 {
                C::new(1.0, 0.0)
            } else {
                jp * jp + (1.0 - mf * mf / (x * x)) * j * j
            };
            out.push(Mode {
                m,
                kr: x / r,
                lam: if m == 0 { norm } else { 0.5 * norm },
            });
        }
    }
    out
}

/// The axial wavenumber of `mode` at wavenumber `k`, its imaginary part ≤ 0 (decaying).
pub(crate) fn axial(k: f64, mode: &Mode) -> C {
    let kz = (C::new(k * k, 0.0) - mode.kr * mode.kr).sqrt();
    if kz.im > 0.0 { -kz } else { kz }
}

impl Chamber {
    /// Transmission loss (dB) at `f` Hz in `gas`, between anechoic pipes of the ports' bore;
    /// None if no mode is found.
    pub fn transmission_loss_db(&self, f: f64, gas: Gas) -> Option<f64> {
        let w = 2.0 * std::f64::consts::PI * f;
        let k = w / gas.c;
        let (rho, z0) = (gas.rho, gas.rho * gas.c);
        let r = self.radius;
        let s_c = std::f64::consts::PI * r * r;
        let s_p = std::f64::consts::PI * self.port_radius * self.port_radius;
        let (mut a11, mut a12, mut a21, mut a22) =
            (C::default(), C::default(), C::default(), C::default());
        let mut found = 0;
        for mode in modes(r, self.lining, f, gas) {
            let p = piston_average(mode.m, mode.kr, self.offset, self.port_radius);
            let kz = axial(k, &mode);
            let (sin, cos) = ((kz * self.len).sin(), (kz * self.len).cos());
            let g = C::i() * w * rho / (s_c * mode.lam * kz);
            // the ports on opposite sides: cos(mπ)
            let ang = if mode.m % 2 == 0 { 1.0 } else { -1.0 };
            let (cot, csc) = (cos / sin, 1.0 / sin);
            let terms = [
                -g * p * p * s_p * cot,
                g * p * p * ang * s_p * csc,
                -g * p * p * ang * s_p * csc,
                g * p * p * s_p * cot,
            ];
            if terms.iter().all(|t| t.is_finite()) {
                a11 += terms[0];
                a12 += terms[1];
                a21 += terms[2];
                a22 += terms[3];
                found += 1;
            }
        }
        if found == 0 {
            return None;
        }
        // p₁ = A₁₁u₁ + A₁₂u₂, p₂ = A₂₁u₁ + A₂₂u₂ (u₂ leaving); the outlet anechoic: p₂ = ρc·u₂
        let u2 = a21 / (C::new(z0, 0.0) - a22);
        let p1 = a11 + a12 * u2;
        let tl = 20.0 * ((p1 + z0) / 2.0 / (z0 * u2)).norm().log10();
        tl.is_finite().then_some(tl)
    }

    /// [`Chamber::transmission_loss_db`] averaged (as power) over the third of an octave round
    /// `f`: a lined chamber's narrow resonances, which a graphic equalizer's bands would alias.
    pub fn band_loss_db(&self, f: f64, gas: Gas) -> Option<f64> {
        let mut sum = 0.0;
        let mut n = 0;
        for i in -2..=2 {
            let g = f * 2f64.powf(i as f64 / 12.0);
            if let Some(tl) = self.transmission_loss_db(g, gas) {
                sum += 10f64.powf(-tl / 10.0);
                n += 1;
            }
        }
        (n > 0).then(|| -10.0 * (sum / n as f64).log10())
    }

    /// The chamber's transmission as an equalizer at `fs` through `memo`.
    pub fn transmission_eq_in(&self, gas: Gas, fs: f64, memo: &mut EqMemo) -> Cascade {
        let (depth, res) = self.lining.unwrap_or((-1.0, -1.0));
        let key = [
            -3.0, // a chamber, not a straight-through silencer
            self.radius,
            self.len,
            self.port_radius,
            self.offset,
            depth,
            res,
            gas.c,
            gas.rho,
            fs,
            0.0,
        ]
        .map(f64::to_bits);
        memo.remember(key, || {
            crate::silencer2d::loss_eq_of(|f| self.band_loss_db(f, gas), fs)
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TAIL: Gas = Gas {
        c: 500.0,
        rho: 0.567_42,
    };

    #[test]
    fn a_rigid_concentric_can_below_its_first_cross_mode_is_the_plane_wave_chamber() {
        // Ø 212.8 mm × 0.45 m on 50 mm pipes, tail gas: m = (212.8/50)² = 18.11, at 300 Hz
        // kL = 2π·300·0.45/500 = 1.6965, TL = 10·log10(1 + ¼(m − 1/m)²·sin²kL) = 19.10 dB
        // (Munjal 2014, the simple expansion chamber of Fig. 2.22, eq. (xii)); the pistons' near
        // fields add a few hundredths
        let can = Chamber {
            radius: 0.1064,
            len: 0.45,
            port_radius: 0.025,
            offset: 0.0,
            lining: None,
        };
        let m: f64 = (0.1064f64 / 0.025).powi(2);
        let kl = 2.0 * std::f64::consts::PI * 300.0 * 0.45 / 500.0;
        let want = 10.0 * (1.0 + 0.25 * (m - 1.0 / m).powi(2) * kl.sin().powi(2)).log10();
        let got = can.transmission_loss_db(300.0, TAIL).unwrap();
        assert!((got - want).abs() < 0.1, "{got:.3} vs {want:.3}");
    }

    #[test]
    fn a_rigid_concentric_can_passes_its_cross_modes_as_the_2d_model_does() {
        // the same can by the axisymmetric mode matching (crate::silencer2d, validated against
        // JSV 262's measured cans) with a perforate open enough to vanish (porosity 1, no wall):
        // above the (0,1) cut-on (3.832·500/(2π·0.1064) = 2866 Hz) the treble crosses the axis
        let can = Chamber {
            radius: 0.1064,
            len: 0.45,
            port_radius: 0.025,
            offset: 0.0,
            lining: None,
        };
        let open = crate::silencer2d::Silencer {
            r1: 0.025,
            r2: 0.1064,
            len: 0.45,
            resistivity: None,
            perforate: crate::silencer2d::Perforate {
                porosity: 1.0,
                wall_m: 1e-6,
                hole_m: 1e-6,
            },
            lining_m: None,
        };
        for f in [1000.0, 2500.0, 3500.0] {
            let (a, b) = (
                can.transmission_loss_db(f, TAIL).unwrap(),
                open.transmission_loss_db(f, TAIL).unwrap(),
            );
            assert!((a - b).abs() < 1.0, "{f} Hz: 3D {a:.2}, 2D {b:.2}");
        }
    }

    #[test]
    fn a_port_on_the_first_radial_modes_nodal_circle_does_not_drive_it() {
        // J₀(3.8317·r/R) = 0 at r/R = 2.4048/3.8317 = 0.6276: a piston centred there averages
        // the (0,1) mode to nothing; Graf's mean against a quadrature over the disc
        let (r, a) = (0.1, 0.02);
        let k = C::new(3.831_706 / r, 0.0);
        let at = |d: f64| {
            let n = 400;
            let mut s = 0.0;
            let mut w = 0.0;
            for i in 0..n {
                for j in 0..n {
                    let (x, y) = (
                        -a + 2.0 * a * (i as f64 + 0.5) / n as f64,
                        -a + 2.0 * a * (j as f64 + 0.5) / n as f64,
                    );
                    if x * x + y * y <= a * a {
                        let rr = ((d + x).powi(2) + y * y).sqrt();
                        s += jm(0, C::new(k.re * rr, 0.0)).0.re;
                        w += 1.0;
                    }
                }
            }
            s / w
        };
        for d in [0.0, 0.03, 0.06] {
            let (graf, quad) = (piston_average(0, k, d, a).re, at(d));
            assert!((graf - quad).abs() < 2e-3, "d {d}: {graf} vs {quad}");
        }
        assert!(piston_average(0, k, 0.6276 * r, a).norm() < 1e-3);
    }

    #[test]
    fn a_lined_can_with_ports_off_its_axis_loses_as_the_prototype_does() {
        // the rear road box of a 2.0 L branch: 16 L over 0.45 m (Ø 212.8 mm) lined 41.7 mm
        // (16 kPa·s/m²) round air of Ø 129.4 mm, 50 mm ports 39.7 mm off the axis on opposite
        // sides, tail gas: the independent prototype (papers/silencers/offset-study/lined3d.py)
        // reads 11.19 / 15.67 / 29.19 / 53.65 dB at 100 / 500 / 1000 / 2000 Hz
        let can = Chamber {
            radius: 0.0647,
            len: 0.45,
            port_radius: 0.025,
            offset: 0.0397,
            lining: Some((0.0417, 16_000.0)),
        };
        for (f, want) in [
            (100.0, 11.19),
            (500.0, 15.67),
            (1000.0, 29.19),
            (2000.0, 53.65),
        ] {
            let got = can.transmission_loss_db(f, TAIL).unwrap();
            assert!(
                (got - want).abs() < 0.5 + 0.01 * want,
                "{f} Hz: {got:.2} vs {want}"
            );
        }
    }
}
