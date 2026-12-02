//! A production silencer by modes in three dimensions: a circular can cut by baffles into
//! chambers, with tubes through them (their ends open in the chambers, a perforated stretch, a
//! side hole, a packed sleeve), the pattern Yasuda et al. measured on a commercial four-cylinder
//! silencer (Appl. Acoust. 71 (2010) 701, Table 1 and Fig. 2).
//!
//! # Model
//!
//! Each chamber is a rigid-ended circular duct section ([`crate::chamber3d`]'s modes): its
//! ports are discs on its end plates or inside it (a tube's open end, a perforated stretch's
//! piece, a side hole), and the pressure over port i is Σⱼ Zᵢⱼ Uⱼ (Uⱼ the volume velocity into
//! the chamber at port j) with
//!
//! Zᵢⱼ = −jωρ/S · Σ_modes ψ̄ᵢψ̄ⱼ cos m(θᵢ − θⱼ) / Λ · cos(k_z z<)·cos(k_z (L − z>)) / (k_z sin k_z L),
//!
//! the closed duct's modal Green's function (Munjal 2014 §7.4; Morse & Ingard §9.2), ψ̄ the
//! mode's mean over the disc (Graf's theorem, [`crate::chamber3d::piston_average`]). The tubes
//! are plane-wave ducts between their nodes (the uniform tube's admittance, Munjal 2014 eq. 2.23).
//! A perforated stretch couples each 1 cm piece of the tube to the chamber through the
//! perforate's impedance (Sullivan & Crocker, Munjal 2014 eq. 3.129, as in
//! [`crate::silencer2d`]); a side hole is one such hole of full porosity. The packed sleeve is a
//! straight-through packed element in series (its own loss added, [`crate::silencer2d`]).
//!
//! # Limits
//!
//! A tube's wall is thin and transparent to the chamber's modes: the modes are those of the
//! whole section, the tubes crossing it do not block it (Yasuda's three Ø45 tubes take 15 % of
//! the Ø200 section). A perforated piece and a side hole are discs at the tube's place, not
//! holes on its wall. No mean flow, no wall losses: [`Can::band_loss_db`] averages over a
//! sixth of an octave each way, which is what an equalizer band can hold.

use crate::chamber3d::{axial, modes, piston_average};
use crate::silencer2d::{Cascade, EqMemo, Gas, Perforate};
use num_complex::Complex64 as C;
use std::f64::consts::PI;

/// A tube through the can, along its axis from `from_m` to `to_m` (0 at the can's inlet wall;
/// an end at or past a wall is outside, the can's inlet or outlet), `offset_m` off the axis at
/// `angle` rad.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Tube {
    pub diameter_m: f64,
    pub offset_m: f64,
    pub angle: f64,
    pub from_m: f64,
    pub to_m: f64,
    /// A perforated stretch (from, to, the perforate), within one chamber.
    pub perforated: Option<(f64, f64, Perforate)>,
    /// A side hole (at, diameter, wall thickness) m.
    pub side_hole: Option<(f64, f64, f64)>,
    /// A packed sleeve round the tube (from, to, thickness m, resistivity Pa·s/m²).
    pub sleeve: Option<(f64, f64, f64, f64)>,
}

/// A can of `radius` cut into `chambers` (their lengths, inlet wall first) by rigid baffles,
/// `tubes` through it; the sound enters by tube `inlet` and leaves by tube `outlet`.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Can {
    pub radius: f64,
    pub chambers: Vec<f64>,
    pub tubes: Vec<Tube>,
    pub inlet: usize,
    pub outlet: usize,
}

/// Yasuda et al.'s production silencer (Appl. Acoust. 71 (2010) 701, Table 1 and Fig. 2) in a
/// can `length_m` long and `diameter_m` across on pipes of `pipe_d`; None when its three tubes
/// do not fit side by side in it.
///
/// - Pipe 1 (Table 1: 400 mm, Ø45) enters through chamber 1 with a Ø15 diffluent hole into it,
///   crosses the set plate, is perforated in chamber 2 (300 holes of Ø3) and ends open in
///   chamber 3 (the Helmholtz chamber with the tube's end).
/// - Pipe 2 (200 mm, Ø45) joins chambers 1 and 2 through the set plate.
/// - Pipe 3 (400 mm, Ø40) runs from chamber 1 to the outlet wall in a glass-wool sleeve.
///
/// Table 1 gives the chambers (140, 150, 160 mm), the tubes' lengths and bores, the holes. The
/// axial places, the perforated stretch (120 mm, its porosity from the 300 holes), the sleeve
/// (0.21–0.36 m, 10 mm of 20 000 Pa·s/m² wool) and pipe 1's end 17.5 mm into chamber 3 (put
/// there by the 1D model to ring at his measured notch) are ESTIMATES from Fig. 2's proportions,
/// as in the waveguide study of 2026-11-14. Fig. 2 stacks the tubes one over another; here they
/// sit 120° apart on his circle (half the can's radius, wider if their bores need it), so that a
/// can narrower than his still holds them. Lengths scale with `length_m / 0.45`, bores and the
/// side hole and sleeve with `pipe_d / 0.045` (pipe 3 keeps its 40/45).
pub fn production_can(length_m: f64, diameter_m: f64, pipe_d: f64) -> Option<Can> {
    let (s, k, r) = (length_m / 0.45, pipe_d / 0.045, 0.5 * diameter_m);
    // three bores 120° apart on a circle: their centres √3·δ apart
    let delta = (0.5 * r).max(pipe_d / 3f64.sqrt());
    if length_m <= 0.0 || pipe_d <= 0.0 || delta + 0.5 * pipe_d > r {
        return None;
    }
    let at = |i: f64| 2.0 * PI * i / 3.0;
    let end = 0.3075 * s;
    let holes = 300.0 * PI * 0.25 * 0.003f64.powi(2);
    let porosity = holes / (PI * 0.045 * 0.12);
    Some(Can {
        radius: r,
        chambers: vec![0.14 * s, 0.15 * s, 0.16 * s],
        tubes: vec![
            Tube {
                diameter_m: pipe_d,
                offset_m: delta,
                angle: at(0.0),
                from_m: end - 0.4 * s,
                to_m: end,
                perforated: Some((
                    0.15 * s,
                    0.27 * s,
                    Perforate {
                        porosity,
                        wall_m: 0.001,
                        hole_m: 0.003,
                    },
                )),
                side_hole: Some((0.07 * s, 0.015 * k, 0.001)),
                sleeve: None,
            },
            Tube {
                diameter_m: pipe_d,
                offset_m: delta,
                angle: at(1.0),
                from_m: 0.04 * s,
                to_m: 0.24 * s,
                ..Tube::default()
            },
            Tube {
                diameter_m: 0.040 * k,
                offset_m: delta,
                angle: at(2.0),
                from_m: 0.05 * s,
                to_m: length_m,
                sleeve: Some((0.21 * s, 0.36 * s, 0.010 * k, 20_000.0)),
                ..Tube::default()
            },
        ],
        inlet: 0,
        outlet: 2,
    })
}

/// [`production_can`]'s transmission as an equalizer at `fs` through `memo`: its band losses
/// (each tube stretch and chamber at a sixth of an octave each way, the sleeve's smooth loss at
/// the band's centre) at the equalizer's points, kept for the process once computed (a pure
/// function of the can and the gas: every engine on the same box shares them).
pub fn production_eq_in(
    length_m: f64,
    diameter_m: f64,
    pipe_d: f64,
    gas: Gas,
    fs: f64,
    memo: &mut EqMemo,
) -> Cascade {
    let key = [
        -4.0, // a production box
        length_m, diameter_m, pipe_d, gas.c, gas.rho, fs, 0.0, 0.0, 0.0, 0.0,
    ]
    .map(f64::to_bits);
    memo.remember(key, || {
        static CURVES: std::sync::OnceLock<std::sync::Mutex<Designs>> = std::sync::OnceLock::new();
        let curves = CURVES.get_or_init(Default::default);
        if let Ok(c) = curves.lock()
            && let Some((_, eq)) = c.iter().find(|(k, _)| *k == key)
        {
            return eq.clone();
        }
        let net = production_can(length_m, diameter_m, pipe_d).and_then(|c| c.net());
        let eq = crate::silencer2d::loss_eq_of(
            |f| net.as_ref().and_then(|n| n.band_loss_db(f, gas)),
            fs,
        );
        if let Ok(mut c) = curves.lock() {
            c.push((key, eq.clone()));
        }
        eq
    })
}

/// Equalizers designed for production boxes, by their memo key.
type Designs = Vec<([u64; 11], Cascade)>;
/// A chamber's port: (offset, angle, disc radius, z in the chamber, node).
type PortAt = (f64, f64, f64, f64, usize);
/// A compiled chamber: its length, its ports (angle, z in it, node), per mode the ports' means.
type ChamberNet = (f64, Vec<(f64, f64, usize)>, Vec<Vec<C>>);

/// A can compiled once for every frequency: its nodes, the elements between them, and each
/// chamber's ports with every mode's mean over them (a rigid chamber's modes do not depend on
/// the frequency, only their axial wavenumbers do).
struct Net {
    nodes: usize,
    inlet: (usize, f64),
    outlet: (usize, f64),
    /// tube stretches: (node, node, length, section)
    ducts: Vec<(usize, usize, f64, f64)>,
    /// holes between a tube node and a chamber node: (node, node, open area, the perforate)
    holes: Vec<(usize, usize, f64, Perforate)>,
    sleeves: Vec<crate::silencer2d::Silencer>,
    section: f64,
    modes: Vec<crate::chamber3d::Mode>,
    /// per chamber: its length, its ports (angle, z in it, node) and per mode the ports' means
    chambers: Vec<ChamberNet>,
}

impl Can {
    /// Transmission loss (dB) at `f` Hz in `gas` between anechoic pipes of the inlet and outlet
    /// tubes' bores; None for a can it cannot assemble (a tube end on a baffle, a perforated
    /// stretch across one) or a singular system.
    pub fn transmission_loss_db(&self, f: f64, gas: Gas) -> Option<f64> {
        self.net()?.loss_db(f, gas)
    }

    /// [`Can::transmission_loss_db`] averaged (as power) over a sixth of an octave each way.
    pub fn band_loss_db(&self, f: f64, gas: Gas) -> Option<f64> {
        self.net()?.band_loss_db(f, gas)
    }

    fn net(&self) -> Option<Net> {
        let n_ch = self.chambers.len();
        if self.radius <= 0.0
            || n_ch == 0
            || self.chambers.iter().any(|&l| l <= 0.0)
            || self.inlet == self.outlet
            || self.inlet >= self.tubes.len()
            || self.outlet >= self.tubes.len()
        {
            return None;
        }
        let mut bounds = vec![0.0];
        for l in &self.chambers {
            bounds.push(bounds[bounds.len() - 1] + l);
        }
        let total = bounds[n_ch];
        const EPS: f64 = 1e-9;
        // the chamber holding axial place z and z within it; None on a baffle or outside
        let chamber_of = |z: f64| -> Option<(usize, f64)> {
            if z.abs() < EPS {
                return Some((0, 0.0));
            }
            if (z - total).abs() < EPS {
                return Some((n_ch - 1, self.chambers[n_ch - 1]));
            }
            (0..n_ch)
                .find(|&c| z > bounds[c] + EPS && z < bounds[c + 1] - EPS)
                .map(|c| (c, z - bounds[c]))
        };
        let mut nodes = 0usize;
        let mut ducts = Vec::new();
        let mut holes = Vec::new();
        let mut sleeves = Vec::new();
        // ports per chamber: (offset, angle, disc radius, z in the chamber, node)
        let mut ports: Vec<Vec<PortAt>> = vec![Vec::new(); n_ch];
        let (mut inlet, mut outlet) = (None, None);
        for (ti, t) in self.tubes.iter().enumerate() {
            let a = 0.5 * t.diameter_m;
            let s = PI * a * a;
            let (out_lo, out_hi) = (t.from_m <= EPS, t.to_m >= total - EPS);
            let is_port = ti == self.inlet || ti == self.outlet;
            if a <= 0.0
                || t.to_m <= t.from_m
                || (out_lo && out_hi)
                || ((out_lo || out_hi) != is_port)
            {
                return None;
            }
            let (lo, hi) = (t.from_m.max(0.0), t.to_m.min(total));
            // the tube's nodes along it: (z, node)
            let mut along: Vec<(f64, usize)> = Vec::new();
            let node_at = |along: &mut Vec<(f64, usize)>, nodes: &mut usize, z: f64| -> usize {
                if let Some(&(_, n)) = along.iter().find(|(x, _)| (x - z).abs() < EPS) {
                    return n;
                }
                along.push((z, *nodes));
                *nodes += 1;
                *nodes - 1
            };
            for (z, outside) in [(lo, out_lo), (hi, out_hi)] {
                let n = node_at(&mut along, &mut nodes, z);
                if outside {
                    if ti == self.inlet {
                        inlet = Some((n, s));
                    } else {
                        outlet = Some((n, s));
                    }
                } else {
                    let (c, zc) = chamber_of(z)?;
                    ports[c].push((t.offset_m, t.angle, a, zc, n));
                }
            }
            if let Some((p0, p1, pf)) = t.perforated {
                if p1 <= p0 || p0 < lo || p1 > hi || chamber_of(p0)?.0 != chamber_of(p1)?.0 {
                    return None;
                }
                let pieces = ((p1 - p0) / 0.01).ceil().max(1.0) as usize;
                let dl = (p1 - p0) / pieces as f64;
                for i in 0..pieces {
                    let z = p0 + (i as f64 + 0.5) * dl;
                    let n = node_at(&mut along, &mut nodes, z);
                    let (c, zc) = chamber_of(z)?;
                    ports[c].push((t.offset_m, t.angle, a, zc, nodes));
                    holes.push((n, nodes, PI * t.diameter_m * dl, pf));
                    nodes += 1;
                }
            }
            if let Some((at, dh, wall)) = t.side_hole {
                if at <= lo || at >= hi {
                    return None;
                }
                let n = node_at(&mut along, &mut nodes, at);
                let (c, zc) = chamber_of(at)?;
                ports[c].push((t.offset_m, t.angle, 0.5 * dh, zc, nodes));
                let one = Perforate {
                    porosity: 1.0,
                    wall_m: wall,
                    hole_m: dh,
                };
                holes.push((n, nodes, PI * 0.25 * dh * dh, one));
                nodes += 1;
            }
            if let Some((s0, s1, th, res)) = t.sleeve {
                sleeves.push(crate::silencer2d::Silencer {
                    r1: a,
                    r2: a + th,
                    len: s1 - s0,
                    resistivity: Some(res),
                    perforate: Perforate::default(),
                    lining_m: None,
                });
            }
            along.sort_by(|x, y| x.0.total_cmp(&y.0));
            for pair in along.windows(2) {
                ducts.push((pair[0].1, pair[1].1, pair[1].0 - pair[0].0, s));
            }
        }
        // a rigid section's modes hold at every frequency (the one given is a placeholder)
        let modes = modes(self.radius, None, 1.0, Gas { c: 1.0, rho: 1.0 });
        let chambers = ports
            .iter()
            .enumerate()
            .map(|(c, ps)| {
                let avg = modes
                    .iter()
                    .map(|md| {
                        ps.iter()
                            .map(|&(d, _, r, _, _)| piston_average(md.m, md.kr, d, r))
                            .collect()
                    })
                    .collect();
                let ports = ps.iter().map(|&(_, th, _, z, n)| (th, z, n)).collect();
                (self.chambers[c], ports, avg)
            })
            .collect();
        Some(Net {
            nodes,
            inlet: inlet?,
            outlet: outlet?,
            ducts,
            holes,
            sleeves,
            section: PI * self.radius * self.radius,
            modes,
            chambers,
        })
    }
}

impl Net {
    fn loss_db(&self, f: f64, gas: Gas) -> Option<f64> {
        let mut tl = self.network_loss_db(f, gas)?;
        for sl in &self.sleeves {
            tl += sl.transmission_loss_db(f, gas)?;
        }
        Some(tl)
    }

    /// The loss of the tubes and chambers alone (no sleeve).
    fn network_loss_db(&self, f: f64, gas: Gas) -> Option<f64> {
        let w = 2.0 * PI * f;
        let k = w / gas.c;
        let z0 = gas.rho * gas.c;
        let mut ym = vec![vec![C::default(); self.nodes]; self.nodes];
        // the uniform tube between two nodes (Munjal 2014 eq. 2.23), U into it at both ends
        for &(i, j, l, s) in &self.ducts {
            let yd = s / z0;
            let (sn, cs) = ((k * l).sin(), (k * l).cos());
            let (y11, y12) = (C::new(0.0, -yd * cs / sn), C::new(0.0, yd / sn));
            ym[i][i] += y11;
            ym[j][j] += y11;
            ym[i][j] += y12;
            ym[j][i] += y12;
        }
        // Sullivan & Crocker's perforate (Munjal 2014 eq. 3.129) over each hole's open area
        for &(i, j, area, pf) in &self.holes {
            let zeta = C::new(0.006, k * (pf.wall_m + 0.75 * pf.hole_m)) / pf.porosity;
            let y = area / (z0 * zeta);
            ym[i][i] += y;
            ym[j][j] += y;
            ym[i][j] -= y;
            ym[j][i] -= y;
        }
        // each chamber's impedance between its ports, inverted onto their nodes
        for (lc, ps, avg) in &self.chambers {
            let np = ps.len();
            if np == 0 {
                continue;
            }
            let mut zm = vec![vec![C::default(); np]; np];
            let mut add = vec![vec![C::default(); np]; np];
            for (md, av) in self.modes.iter().zip(avg) {
                let kz = axial(k, md);
                let e = |x: f64| (-2.0 * C::i() * kz * x).exp();
                let scale = -C::i() * w * gas.rho / (self.section * md.lam * kz);
                let mut finite = true;
                // reciprocal: Zᵢⱼ = Zⱼᵢ
                for i in 0..np {
                    for j in i..np {
                        let (zi, zj) = (ps[i].1, ps[j].1);
                        let (near, far) = (zi.min(zj), lc - zi.max(zj));
                        // cos(k_z z<)·cos(k_z (L − z>)) / sin(k_z L), in decaying exponentials
                        let g = 0.5
                            * C::i()
                            * (C::i() * kz * (near + far - lc)).exp()
                            * (1.0 + e(near))
                            * (1.0 + e(far))
                            / (1.0 - e(*lc));
                        let ang = if md.m == 0 {
                            1.0
                        } else {
                            (md.m as f64 * (ps[i].0 - ps[j].0)).cos()
                        };
                        let v = scale * av[i] * av[j] * ang * g;
                        finite &= v.is_finite();
                        add[i][j] = v;
                        add[j][i] = v;
                    }
                }
                if finite {
                    for i in 0..np {
                        for j in 0..np {
                            zm[i][j] += add[i][j];
                        }
                    }
                }
            }
            for j in 0..np {
                let mut e = vec![C::default(); np];
                e[j] = C::new(1.0, 0.0);
                let col = crate::silencer2d::solve(zm.clone(), e)?;
                for i in 0..np {
                    ym[ps[i].2][ps[j].2] += col[i];
                }
            }
        }
        // anechoic pipes at both ports, an incident wave of unit pressure into the inlet
        let ((n_in, s_in), (n_out, s_out)) = (self.inlet, self.outlet);
        ym[n_in][n_in] += s_in / z0;
        ym[n_out][n_out] += s_out / z0;
        let mut b = vec![C::default(); self.nodes];
        b[n_in] = C::new(2.0 * s_in / z0, 0.0);
        let p = crate::silencer2d::solve(ym, b)?;
        let tl = -20.0 * p[n_out].norm().log10() + 10.0 * (s_in / s_out).log10();
        tl.is_finite().then_some(tl)
    }

    /// [`Net::loss_db`] averaged (as power) over a sixth of an octave each way; the sleeves'
    /// smooth loss taken once, at `f`.
    fn band_loss_db(&self, f: f64, gas: Gas) -> Option<f64> {
        let mut sum = 0.0;
        let mut n = 0;
        for i in -2..=2 {
            let g = f * 2f64.powf(i as f64 / 12.0);
            if let Some(tl) = self.network_loss_db(g, gas) {
                sum += 10f64.powf(-tl / 10.0);
                n += 1;
            }
        }
        let mut sleeves = 0.0;
        for sl in &self.sleeves {
            sleeves += sl.transmission_loss_db(f, gas)?;
        }
        (n > 0).then(|| -10.0 * (sum / n as f64).log10() + sleeves)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TAIL: Gas = Gas {
        c: 500.0,
        rho: 0.567_42,
    };
    const COLD: Gas = Gas { c: 343.0, rho: 1.2 };

    fn pipe(d: f64, from_m: f64, to_m: f64) -> Tube {
        Tube {
            diameter_m: d,
            from_m,
            to_m,
            ..Tube::default()
        }
    }

    #[test]
    fn a_can_with_its_pipes_flush_on_its_walls_is_the_offset_chamber() {
        // one chamber, the inlet flush on its inlet wall and the outlet flush on its outlet
        // wall, on opposite sides: crate::chamber3d's two-port (validated there against the
        // plane-wave closed form, the 2D model and the prototype), rigid
        let (r, len, a, off) = (0.1064, 0.45, 0.025, 0.0397);
        let can = Can {
            radius: r,
            chambers: vec![len],
            tubes: vec![
                Tube {
                    offset_m: off,
                    angle: PI,
                    ..pipe(2.0 * a, -0.1, 0.0)
                },
                Tube {
                    offset_m: off,
                    ..pipe(2.0 * a, len, len + 0.1)
                },
            ],
            inlet: 0,
            outlet: 1,
        };
        let two_port = crate::chamber3d::Chamber {
            radius: r,
            len,
            port_radius: a,
            offset: off,
            lining: None,
        };
        for f in [100.0, 450.0, 1500.0, 3000.0, 5500.0] {
            let (got, want) = (
                can.transmission_loss_db(f, TAIL).unwrap(),
                two_port.transmission_loss_db(f, TAIL).unwrap(),
            );
            assert!((got - want).abs() < 1e-6, "{f} Hz: {got} vs {want}");
        }
    }

    #[test]
    fn an_extended_inlet_below_the_first_cross_mode_is_the_plane_wave_chamber() {
        // Ø200 × 0.30 m, 45 mm pipes on the axis, the inlet 0.10 m into the can, the outlet
        // flush, cold air: Munjal 2014 Fig. 2.13b, eqs 2.138–2.144 and 2.203, plane waves
        // (papers/silencers/reactive-study/expected.txt, tmm.py). The plane-wave model takes the
        // extension's annulus (S_can − S_pipe) and no end corrections; the modes take the whole
        // section and their near fields, which lower the extension's quarter-wave resonance
        // (858 Hz for 0.10 m): below 400 Hz they agree within 0.2 dB (0.12–0.14 dB above)
        let can = Can {
            radius: 0.1,
            chambers: vec![0.30],
            tubes: vec![pipe(0.045, -0.1, 0.10), pipe(0.045, 0.30, 0.40)],
            inlet: 0,
            outlet: 1,
        };
        for (f, want) in [
            (100.0, 14.398),
            (200.0, 19.387),
            (300.0, 21.162),
            (400.0, 20.619),
        ] {
            let got = can.transmission_loss_db(f, COLD).unwrap();
            assert!((got - want).abs() < 0.2, "{f} Hz: {got:.3} vs {want}");
        }
    }

    #[test]
    fn yasudas_silencer_rings_its_helmholtz_chamber_where_he_measured_the_notch() {
        // the 2nd order of his tail-pipe noise dips at 3700 rpm (Yasuda 2010 Fig. 4(a)):
        // 123.3 Hz, the Helmholtz chamber (chamber 3 and pipe 1's end) at its peak. The modes
        // see chamber 3's whole section; pipe 3 (Ø40) and pipe 1's end take ≈ 5 % of it, which
        // would raise the resonance ≈ 2.5 %: within 8 Hz
        let can = production_can(0.45, 0.2, 0.045).unwrap();
        let (mut best, mut at) = (0.0, 0.0);
        for i in 0..=240 {
            let f = 80.0 + 0.5 * i as f64;
            let tl = can.transmission_loss_db(f, TAIL).unwrap();
            if tl > best {
                (best, at) = (tl, f);
            }
        }
        assert!((at - 123.3f64).abs() < 8.0, "peak {best:.1} dB at {at} Hz");
    }
}
