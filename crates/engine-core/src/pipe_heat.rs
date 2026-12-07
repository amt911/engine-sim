//! Heat the exhaust gas loses to its pipes' walls, and the walls to the air outside: the gas
//! temperature that sets each pipe's speed of sound
//! (spec: `docs/superpowers/specs/2026-10-31-exhaust-gas-temperature-design.md`).

/// Laminar fully developed Nusselt number at a constant wall temperature (Incropera & DeWitt,
/// *Fundamentals of Heat and Mass Transfer*, eq. 8.55).
const NU_LAMINAR: f64 = 3.66;
/// Reynolds number where pipe flow turns turbulent (Incropera §8.1.1).
const RE_TURBULENT: f64 = 2300.0;
/// The wall: thin stainless sheet (AISI 304: ρ 7900 kg/m³, c 477 J/(kg·K), Incropera Table A.1),
/// 1.5 mm, a header's usual gauge. Heat capacity per unit area, J/(m²·K).
const WALL_HEAT_CAPACITY: f64 = 7900.0 * 477.0 * 0.0015;
/// Outside convection, W/(m²·K): between free convection of gases (2–25) and forced (25–250,
/// Incropera Table 1.1); under a car the air moves a little.
const OUTSIDE_HTC: f64 = 15.0;
/// Emissivity of oxidized steel (Incropera Table A.11).
const EMISSIVITY: f64 = 0.8;
/// Stefan–Boltzmann constant, W/(m²·K⁴).
const STEFAN_BOLTZMANN: f64 = 5.670e-8;
/// Air around the pipes, K.
pub const AMBIENT_K: f64 = 300.0;
/// Laminar fully developed Nusselt number of a square channel at a constant wall temperature
/// (Incropera & DeWitt, Table 8.1, b/a = 1.0). A catalyst's channels run laminar: a 400 cpsi
/// brick of a few litres splits ~0.1 kg/s into ~10⁴ channels of ~1 mm, Re ≈ 300.
const NU_SQUARE_CHANNEL: f64 = 2.98;
/// Density of a ceramic monolith's walls, kg/m³: cordierite (2520 kg/m³) at 35 % porosity
/// (US 8,632,872 B2, ceramic honeycomb structure: bulk density = density × (1 − porosity)).
const MONOLITH_WALL_DENSITY: f64 = 1640.0;
/// Net specific heat of a three-way catalyst's monolith, J/(kg·K): substrate, washcoat and can
/// together, fitted to a production converter's measured warm-up (Lock et al., *Emission
/// Control Science and Technology* 7, 2021, Table 8: 2318 for the front brick, 2360 the rear).
const MONOLITH_NET_CP: f64 = 2318.0;
/// A monolith's loss through its mat and can to the air, W/(m²·K) of can: the fitted effective
/// conductivity 0.421 W/(m·K) over the 10 mm insulation (Lock et al., 2021, eqs. 31–32, Table 8).
const MONOLITH_AMBIENT_U: f64 = 0.421 / 0.010;

/// A catalyst's ceramic monolith, or a slice of it along the flow: square channels on a
/// `pitch_m` grid with walls `wall_m` thick, across a face of `face_diameter_m`, `length_m`
/// long. Its walls hold far more heat, over far more surface, than a pipe's: the gas leaves it
/// at the walls' temperature (as Lock et al., 2021, eq. 27, model it).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Monolith {
    pub face_diameter_m: f64,
    pub length_m: f64,
    pub pitch_m: f64,
    pub wall_m: f64,
}

impl Monolith {
    /// A channel's width, m.
    fn channel(&self) -> f64 {
        (self.pitch_m - self.wall_m).max(1e-6)
    }
    fn volume(&self) -> f64 {
        std::f64::consts::PI * 0.25 * self.face_diameter_m.powi(2) * self.length_m
    }
    /// The open share of its face, w²/pitch².
    fn open_share(&self) -> f64 {
        (self.channel() / self.pitch_m).powi(2)
    }
    /// The channels' walls, m²: four sides of a channel per pitch² of face, 4w/pitch² per m³.
    fn wetted_area(&self) -> f64 {
        4.0 * self.channel() / self.pitch_m.powi(2) * self.volume()
    }
    /// The heat its walls hold, J/K.
    fn heat_capacity(&self) -> f64 {
        (1.0 - self.open_share()) * self.volume() * MONOLITH_WALL_DENSITY * MONOLITH_NET_CP
    }
    /// Its can, m²: where it loses heat outside ([`MONOLITH_AMBIENT_U`]).
    fn can_area(&self) -> f64 {
        std::f64::consts::PI * self.face_diameter_m * self.length_m
    }
    /// Gas at `t_gas` K to the channels' walls, W/(m²·K): Nu = 2.98 on the channel's width.
    fn htc(&self, t_gas: f64) -> f64 {
        let k = crate::exhaust::gas_viscosity(t_gas) * crate::gas::CP / crate::narrow_tube::PRANDTL;
        NU_SQUARE_CHANNEL * k / self.channel()
    }
}

/// Heat transfer coefficient from gas at `t_gas` K flowing at `mass_flow` kg/s to the wall of a
/// pipe of `diameter_m`, W/(m²·K): Dittus–Boelter for gas being cooled, Nu = 0.023·Re^0.8·Pr^0.3
/// (Incropera eq. 8.60), laminar Nu = 3.66 below Re 2300; Re = 4ṁ/(πDμ), k = μ·c_p/Pr.
pub fn inside_htc(mass_flow: f64, diameter_m: f64, t_gas: f64) -> f64 {
    let mu = crate::exhaust::gas_viscosity(t_gas);
    let pr = crate::narrow_tube::PRANDTL;
    let k = mu * crate::gas::CP / pr;
    let re = 4.0 * mass_flow.abs() / (std::f64::consts::PI * diameter_m * mu);
    let nu = if re < RE_TURBULENT {
        NU_LAMINAR
    } else {
        (0.023 * re.powf(0.8) * pr.powf(0.3)).max(NU_LAMINAR)
    };
    nu * k / diameter_m
}

/// Gas entering a pipe at `t_in` whose wall is at `t_wall`, after `ntu` = hπDL/(ṁc_p) transfer
/// units: T(x) = T_w + (T_in − T_w)·e^(−x/ℓ) (Incropera eq. 8.42b, constant wall temperature).
/// Returns (mean over the length, outlet), K.
pub fn profile(t_in: f64, t_wall: f64, ntu: f64) -> (f64, f64) {
    let d = t_in - t_wall;
    if ntu < 1e-9 {
        return (t_in, t_in);
    }
    let e = (-ntu).exp();
    (t_wall + d * (1.0 - e) / ntu, t_wall + d * e)
}

/// One pipe's wall and the gas through it.
#[derive(Debug, Clone)]
pub struct PipeHeat {
    length_m: f64,
    diameter_m: f64,
    /// The wall's temperature, K.
    pub wall_k: f64,
    /// Whether the wall has been set to its first operating point's steady state.
    settled: bool,
    /// The gas in the pipe, (mean, outlet) K: it follows the flow over its residence time.
    gas_k: Option<(f64, f64)>,
    /// A catalyst's monolith slice instead of a pipe ([`PipeHeat::monolith`]).
    monolith: Option<Monolith>,
}

impl PipeHeat {
    pub fn new(length_m: f64, diameter_m: f64) -> Self {
        Self {
            length_m,
            diameter_m,
            wall_k: AMBIENT_K,
            settled: false,
            gas_k: None,
            monolith: None,
        }
    }

    /// A slice of a catalyst's monolith: its channels' walls take the place of a pipe's.
    pub fn monolith(m: Monolith) -> Self {
        Self {
            monolith: Some(m),
            ..Self::new(m.length_m, m.face_diameter_m)
        }
    }

    /// Heat flux into the wall from gas entering at `t_in` with `mass_flow`, W/m², and the gas's
    /// (mean, outlet) temperatures, at the wall's temperature `t_wall`.
    fn exchange(&self, t_in: f64, mass_flow: f64, t_wall: f64) -> (f64, (f64, f64)) {
        let m = mass_flow.abs();
        let area = match &self.monolith {
            Some(mono) => mono.wetted_area(),
            None => std::f64::consts::PI * self.diameter_m * self.length_m,
        };
        if m < 1e-12 {
            // still gas: it sits at the wall's temperature and carries no heat
            return (0.0, (t_wall, t_wall));
        }
        let h = match &self.monolith {
            Some(mono) => mono.htc(t_in),
            None => inside_htc(m, self.diameter_m, t_in),
        };
        let ntu = h * area / (m * crate::gas::CP);
        let (mean, out) = profile(t_in, t_wall, ntu);
        (m * crate::gas::CP * (t_in - out) / area, (mean, out))
    }

    /// The wall at `t_wall` taking `q` W per m² of its gas side: (the heat it keeps, the heat
    /// it holds per kelvin), per m² of a pipe's sheet (which loses outside over the same area),
    /// or a monolith's whole (which loses through its mat and can): it warms at their ratio, K/s.
    fn balance(&self, q: f64, t_wall: f64) -> (f64, f64) {
        match &self.monolith {
            Some(m) => (
                q * m.wetted_area() - MONOLITH_AMBIENT_U * (t_wall - AMBIENT_K) * m.can_area(),
                m.heat_capacity(),
            ),
            None => (q - Self::loss(t_wall), WALL_HEAT_CAPACITY),
        }
    }

    /// Heat flux the wall at `t_wall` loses outside, W/m²: convection and radiation.
    fn loss(t_wall: f64) -> f64 {
        OUTSIDE_HTC * (t_wall - AMBIENT_K)
            + EMISSIVITY * STEFAN_BOLTZMANN * (t_wall.powi(4) - AMBIENT_K.powi(4))
    }

    /// Gas entering at `t_in` K with `mass_flow` kg/s for `dt` s: the wall warms or cools by the
    /// heat it takes from the gas less what it loses outside (a lumped wall, explicit Euler: `dt`
    /// is a few hundred µs against a time constant of tens of seconds). The first call sets the
    /// wall to that operating point's steady state, so a render does not start with cold pipes.
    /// Returns the gas's (mean, outlet) temperatures, K, moved toward that profile at
    /// [`gas_exchange_rate`].
    pub fn step(&mut self, t_in: f64, mass_flow: f64, dt: f64) -> (f64, f64) {
        if !self.settled {
            self.settled = true;
            self.wall_k = self.steady_wall(t_in, mass_flow);
        }
        let (q, (mean, out)) = self.exchange(t_in, mass_flow, self.wall_k);
        let (net, capacity) = self.balance(q, self.wall_k);
        self.wall_k += dt * net / capacity;
        // the gas moves toward the steady profile at its exchange rate (a cylinder's flow
        // pulses once a cycle: the gas in the pipe, renewed over several, does not)
        let (gm, go) = self.gas_k.unwrap_or((mean, out));
        let rate = match &self.monolith {
            Some(mono) => monolith_gas_rate(mono, mass_flow, gm),
            None => gas_exchange_rate(mass_flow, self.length_m, self.diameter_m, gm),
        };
        let f = 1.0 - (-rate * dt).exp();
        let gas = (gm + (mean - gm) * f, go + (out - go) * f);
        self.gas_k = Some(gas);
        gas
    }

    /// The wall temperature where the gas's heat balances the losses outside (bisection: the
    /// balance falls monotonically with the wall's temperature).
    fn steady_wall(&self, t_in: f64, mass_flow: f64) -> f64 {
        let (mut lo, mut hi) = (AMBIENT_K, t_in.max(AMBIENT_K));
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            if self.balance(self.exchange(t_in, mass_flow, mid).0, mid).0 > 0.0 {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        0.5 * (lo + hi)
    }
}

/// [`gas_exchange_rate`] in a monolith's channels: their gas (the open share of its volume)
/// renewed at ṁ/(ρV_open) and cooled to the walls at hA/(ρV_open·c_p).
fn monolith_gas_rate(m: &Monolith, mass_flow: f64, t_gas: f64) -> f64 {
    let rho = crate::units::ATM_PA / (crate::gas::R_AIR * t_gas);
    let mass = rho * m.open_share() * m.volume();
    mass_flow.abs() / mass + m.htc(t_gas) * m.wetted_area() / (mass * crate::gas::CP)
}

/// Rate, 1/s, at which the gas in a pipe of `length_m` × `diameter_m` at `t_gas` K moves toward
/// the temperature its inflow and wall set, with `mass_flow` kg/s through it: the pipe as one
/// well-stirred volume (Heywood, *Internal Combustion Engine Fundamentals*, §6.3, a plenum's
/// filling), renewed at ṁ/(ρV), plus the gas's own cooling to the wall at hA/(ρVc_p) (lumped,
/// Incropera §5.2), ρ at one atmosphere.
pub fn gas_exchange_rate(mass_flow: f64, length_m: f64, diameter_m: f64, t_gas: f64) -> f64 {
    let rho = crate::units::ATM_PA / (crate::gas::R_AIR * t_gas);
    let area = std::f64::consts::PI * diameter_m;
    let mass = rho * area * diameter_m / 4.0 * length_m;
    let h = inside_htc(mass_flow, diameter_m, t_gas);
    mass_flow.abs() / mass + h * area * length_m / (mass * crate::gas::CP)
}

/// Speed of sound in gas at `t` K, m/s: c = √(γRT).
pub fn sound_speed(t: f64) -> f64 {
    (crate::gas::GAMMA * crate::gas::R_AIR * t).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dittus_boelter_in_a_primary_matches_the_hand_value() {
        // 0.02 kg/s of 900 K gas in a 42 mm pipe: μ = 1.458e-6·900^1.5/1010.4 = 3.8961e-5 Pa·s,
        // Re = 4·0.02/(π·0.042·3.8961e-5) = 15 562, Nu = 0.023·15562^0.8·0.71^0.3 = 0.023·2257.6
        // ·0.90235 = 46.85, k = 3.8961e-5·1004.5/0.71 = 0.05512 W/(m·K): h = 46.85·0.05512/0.042
        // = 61.49 W/(m²·K)
        let h = inside_htc(0.02, 0.042, 900.0);
        assert!((h - 61.49).abs() < 0.3, "h = {h}");
    }

    #[test]
    fn slow_gas_transfers_heat_as_laminar_flow() {
        // 1e-4 kg/s: Re ≈ 78, Nu = 3.66: h = 3.66·0.05512/0.042 = 4.803 W/(m²·K)
        let h = inside_htc(1e-4, 0.042, 900.0);
        assert!((h - 4.803).abs() < 0.02, "h = {h}");
    }

    #[test]
    fn the_gas_cools_toward_the_wall_exponentially() {
        // 1000 K gas, 600 K wall, one transfer unit: outlet 600 + 400/e = 747.15 K, mean
        // 600 + 400·(1 − 1/e) = 852.85 K
        let (mean, out) = profile(1000.0, 600.0, 1.0);
        assert!((out - 747.15).abs() < 0.01, "outlet {out}");
        assert!((mean - 852.85).abs() < 0.01, "mean {mean}");
    }

    /// A 400 cpsi / 0.165 mm brick, Ø0.12 × 0.13 m.
    fn brick() -> Monolith {
        Monolith {
            face_diameter_m: 0.12,
            length_m: 0.13,
            pitch_m: 0.0254 / 20.0,
            wall_m: 0.000_165,
        }
    }

    #[test]
    fn a_monolith_has_the_hand_surface_and_heat() {
        // pitch 1.27 mm, channel 1.105 mm, open (1.105/1.27)² = 0.7570; 1.4703 L:
        // walls 4·1.105e-3/1.27e-3² · 1.4703e-3 = 4.0291 m²; 0.2430 of it cordierite at
        // 1640 kg/m³ = 0.5858 kg, × 2318 J/(kg·K) = 1358.0 J/K
        let m = brick();
        assert!(
            (m.wetted_area() - 4.0291).abs() < 1e-3,
            "{}",
            m.wetted_area()
        );
        assert!(
            (m.heat_capacity() - 1358.0).abs() < 0.5,
            "{}",
            m.heat_capacity()
        );
    }

    #[test]
    fn a_monolith_lets_its_gas_out_at_its_walls_temperature_and_cools_slowly() {
        // 0.05 kg/s (ṁc_p = 50.2 W/K) of 1100 K gas: NTU = hA/(ṁc_p), h = 2.98·k/1.105 mm,
        // k = μc_p/0.71, μ(1100 K) = 4.40e-5: h ≈ 168, NTU ≈ 13.5, the gas leaves at the walls;
        // they settle where 50.2·(1100 − T) = 42.1 W/(m²K)·0.0490 m²·(T − 300): T = 1068.4 K.
        // Then 330 K air (μ = 1.99e-5: h ≈ 76, NTU ≈ 6.1, out 0.2 % of the way from the walls
        // to the air: ≈ 1.7 K below them) for 0.2 s: the walls lose
        // 50.2·(1068.4 − 330)·0.998 + 2.06·768 ≈ 38.6 kW of their 1358 J/K: 28.4 K/s, ≈ 5.7 K.
        let mut m = PipeHeat::monolith(brick());
        m.step(1100.0, 0.05, 1e-3);
        assert!((m.wall_k - 1068.4).abs() < 0.5, "settled at {}", m.wall_k);
        let hot = m.wall_k;
        let mut out = 0.0;
        for _ in 0..200 {
            out = m.step(330.0, 0.05, 1e-3).1;
        }
        let drop = hot - m.wall_k;
        assert!((5.2..6.2).contains(&drop), "walls cooled {drop} K");
        assert!(
            (m.wall_k - out - 1.7).abs() < 0.3,
            "out {out}, walls {}",
            m.wall_k
        );
    }

    #[test]
    fn a_longer_pipe_lets_the_gas_out_colder() {
        let mut short = PipeHeat::new(0.5, 0.042);
        let mut long = PipeHeat::new(1.5, 0.042);
        let (_, out_s) = short.step(1000.0, 0.02, 1e-3);
        let (_, out_l) = long.step(1000.0, 0.02, 1e-3);
        assert!(out_l < out_s - 5.0, "short {out_s}, long {out_l}");
        assert!(out_s < 1000.0 && out_l > short.wall_k.min(long.wall_k));
    }

    #[test]
    fn the_wall_starts_where_its_heat_balances() {
        let mut p = PipeHeat::new(0.8, 0.042);
        p.step(1000.0, 0.02, 1e-3);
        let (q, _) = p.exchange(1000.0, 0.02, p.wall_k);
        let out = PipeHeat::loss(p.wall_k);
        assert!((q - out).abs() < 1e-3 * out, "in {q}, out {out}");
        // a 42 mm primary at full load glows: between the air and the gas
        assert!((600.0..1000.0).contains(&p.wall_k), "wall {}", p.wall_k);
    }

    #[test]
    fn the_wall_warms_over_tens_of_seconds() {
        // settled at a light load, then a full-load gas: its time constant is the heat capacity
        // over the conductances, 5653/(61 + 15 + ~60 radiating) ≈ 40 s
        let mut p = PipeHeat::new(0.8, 0.042);
        p.step(700.0, 0.004, 1e-3);
        let cold = p.wall_k;
        let mut t = 0.0;
        while t < 5.0 {
            p.step(1000.0, 0.02, 1e-3);
            t += 1e-3;
        }
        let after_5s = p.wall_k;
        while t < 300.0 {
            p.step(1000.0, 0.02, 1e-2);
            t += 1e-2;
        }
        let hot = p.wall_k;
        let frac = (after_5s - cold) / (hot - cold);
        // 1 − e^(−5/40) ≈ 0.12: neither instant nor stuck
        assert!(
            (0.05..0.3).contains(&frac),
            "{cold} → {after_5s} → {hot}: {frac}"
        );
    }

    #[test]
    fn still_gas_sits_at_the_wall_temperature() {
        let mut p = PipeHeat::new(0.8, 0.042);
        p.wall_k = 700.0;
        p.settled = true;
        let (mean, out) = p.step(1000.0, 0.0, 1e-3);
        assert_eq!((mean, out), (700.0, 700.0));
    }

    #[test]
    fn sound_speed_of_air_at_room_temperature() {
        // √(1.4·287·293.15) = 343.2 m/s
        assert!((sound_speed(293.15) - 343.2).abs() < 0.1);
    }

    #[test]
    fn the_gas_in_a_primary_renews_and_cools_at_the_hand_rate() {
        // 0.02 kg/s of 900 K gas in a 0.8 m × 42 mm pipe: ρ = 101325/(287·900) = 0.39228 kg/m³,
        // V = π/4·0.042²·0.8 = 1.10835e-3 m³, ρV = 4.3478e-4 kg: renewed at ṁ/ρV = 46.00 /s;
        // cooled at hA/(ρVc_p) = 61.49·(π·0.042·0.8)/(4.3478e-4·1004.5) = 6.4908/0.43674
        // = 14.862 /s: 60.86 /s in all
        let r = gas_exchange_rate(0.02, 0.8, 0.042, 900.0);
        assert!((r - 60.86).abs() < 0.3, "rate {r}");
    }

    #[test]
    fn a_pulsing_flow_moves_the_gas_temperature_gradually() {
        // idle: a cylinder's mean flow ripples once a cycle between a puff and almost nothing.
        // The gas in the pipe is one volume renewed over its residence time: its temperature
        // must not jump from one update (64 steps at 96 kHz) to the next as the flow does
        let mut p = PipeHeat::new(0.8, 0.042);
        let dt = 64.0 / 96_000.0;
        p.step(1000.0, 0.002, dt);
        let mut last: Option<f64> = None;
        let mut worst: f64 = 0.0;
        for k in 0..2000 {
            let m = if (k / 80) % 2 == 0 { 0.002 } else { 1e-7 };
            let (mean, _) = p.step(1000.0, m, dt);
            if let Some(l) = last {
                worst = worst.max((mean - l).abs());
            }
            last = Some(mean);
        }
        assert!(worst < 10.0, "worst jump {worst} K");
    }
}
