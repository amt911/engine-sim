//! What the listener hears beyond the exhaust's pulses, as levels of physical sources: the
//! jets' mixing noise, the intake mouth, combustion variability, the room. Every source is a
//! physical model; 1 is its physical level (the earlier ear-tuned layers — a throttle tone and
//! hiss, valvetrain clicks — are gone: they put most of the background "air" in).

use serde::{Deserialize, Serialize};

/// Levels of each texture source; 0 disables it, 1 is the calibrated default.
/// A room round the car and the listener: its volume, m³, and reverberation time, s (the time
/// its sound takes to fall 60 dB once the source stops). A dyno cell recorded at 3 m: 1.0–1.4 s
/// measured off the shifts of two YouTube chassis-dyno clips (2026-11-18).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct RoomDef {
    pub volume_m3: f64,
    pub rt60_s: f64,
}

impl Default for RoomDef {
    /// A large, treated hall: 1500 m³, RT60 0.4 s. The user's choice by ear (2026-11-18): the
    /// measured dyno cells (1.0–1.4 s in 240 m³), then 800 m³ at 0.6 s, sounded too reverberant.
    /// Both editable.
    fn default() -> Self {
        Self {
            volume_m3: 1500.0,
            rt60_s: 0.4,
        }
    }
}

impl RoomDef {
    /// The reverberant field's energy over the direct sound's at `distance_m` from the source:
    /// 16πr²/A, A = 0.161·V/RT60 the room's absorption area (Sabine; Kinsler et al.,
    /// *Fundamentals of Acoustics*, 4th ed., §12.4: ⟨p²⟩ = ρcW·(1/(4πr²) + 4/A) for A ≪ S).
    pub fn reverberant_to_direct(&self, distance_m: f64) -> f64 {
        if self.volume_m3 <= 0.0 || self.rt60_s <= 0.0 {
            return 0.0;
        }
        let a = 0.161 * self.volume_m3 / self.rt60_s;
        16.0 * std::f64::consts::PI * distance_m * distance_m / a
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct SoundDef {
    /// Turbulent mixing noise of the jets at the tail pipes ([`crate::jet_noise`]): 1 = the
    /// jet-noise correlation's level (physical), 0 = off. It replaced a heuristic layer that,
    /// with the throttle hiss, buried the engine orders (an inline-4 at full throttle went
    /// from 99 % to 55 % order energy).
    pub flow_noise: f64,
    /// The intake mouth: a monopole of the air the engine draws (1 = physical, 0 = off).
    pub intake: f64,
    /// The exhaust valves' jets ([`crate::jet_noise::valve_jet_level`]): the turbulent mixing
    /// noise of each blowdown through the valve's curtain, sent down the pipes with the pulse.
    /// 1 = physical, 0 = off.
    pub valve_jet: f64,
    /// Flow noise at the exhaust's abrupt area expansions ([`crate::jet_noise::DuctJet`]):
    /// vortex shedding and shear-layer mixing where the flow separates, W = K·ρ·A·U⁴/c (Davies &
    /// Holland 1999 §4) at each site's own instantaneous flow. 1 = that law at the one
    /// calibrated K, 0 = off.
    pub duct_flow: f64,
    /// Gas flow noise of the silencers' expansion chambers and perforated tubes
    /// ([`crate::jet_noise::SilencerFlow`]): Green & Smith's measured efficiency factor per
    /// element, W ∝ u^4.5, spread as pink noise over 63 Hz–8 kHz (Onorati in Winterbone &
    /// Pearson, *Design Techniques for Engine Manifolds*, 1999, §6.12), at each element's flow
    /// averaged over one engine cycle. 1 = that law, 0 = off (the chambers are then silent; the
    /// other expansions keep `duct_flow`). A perforated tube counts as a straight pipe: Green &
    /// Smith 1988 (IMechE C17/88, §4.3) measured perforates only while they whistle, which
    /// needs steady flow. On by default since 2026-11-29: the RENESIS then sits nearer its
    /// own engine's recordings, the K20A and the LFA barely move (docs/FACTS.md).
    pub silencer_flow: f64,
    /// Main bearings struck across their oil clearance at each load reversal, heard through
    /// the block ([`crate::mechanical`]): 1 = the measured petrol engine's mechanical noise
    /// (Lalor et al. 1980, shared with `piston_slap`), 0 = none.
    pub main_bearings: f64,
    /// Pistons slapping the liner at each side-thrust reversal ([`crate::mechanical`]): 1 =
    /// physical, 0 = none.
    pub piston_slap: f64,
    /// The block's radiated combustion noise ([`crate::structure`]): the cylinder pressure
    /// through the measured structure response of engine blocks, 1 = physical, 0 = off.
    pub block: f64,
    /// Valvetrain noise: each valve striking its seat shakes the block (Zheng et al. 2020),
    /// heard through its structure response. 1 = physical, 0 = none.
    pub mechanical: f64,
    /// Cycle-to-cycle combustion variability: 1 = the measured spreads of Heywood §9.4.2 (each
    /// cycle's charge, mixture, residual and turbulence near the plug), 0 = every cycle alike.
    pub combustion_jitter: f64,
    /// The chamber's gas ringing after a diesel lights ([`crate::combustion::RING_MODES`]): 1 =
    /// its estimated level, 0 = off. No effect on a spark engine.
    pub chamber_ring: f64,
    /// How much the block answers each cylinder with its own voice
    /// ([`crate::structure::BlockModes`]): 0 = all alike, 1 = by its wall modes.
    pub block_modes: f64,
    /// A turbo's blow-off valve venting on a lift-off ([`crate::turbo`]): the jet of the air it
    /// lets out. 1 = physical, 0 = off.
    pub blow_off: f64,
    /// A turbo's compressor tone ([`crate::turbo::CompressorTone`]). 1 = its estimated level,
    /// 0 = off.
    pub compressor_whine: f64,
    /// The tyres on the road (aerodynamic noise included) of the moving car
    /// ([`crate::rolling_noise`], CNOSSOS-EU): 1 = the Directive's level, 0 = off (the default:
    /// an engine is heard on its own). Silent with
    /// the car at rest.
    pub rolling: f64,
    /// Wet level of a room / car-body reverb applied in the voice; 0 (outdoors) by default.
    pub reverb: f64,
    /// The room the car stands in, if any (a dyno cell, a workshop): its reverberant field
    /// at the listener from its volume and reverberation time ([`RoomDef`]). None: outdoors
    /// (the default).
    pub room: Option<RoomDef>,
    /// How much the voice lifts quiet passages (idle) toward the full-load level, in dB:
    /// 1 = up to +12 dB, 0 = the raw dynamics of the physics (the default: idle, overrun and
    /// full load keep their real level differences).
    pub leveling: f64,
    /// Where the listener stands: distance from the tail pipes' centre, m, and angle off the
    /// car's axis, degrees (0 = straight behind, + to the left). Off the axis, several tails
    /// arrive with different delays.
    pub listener_distance_m: f64,
    pub listener_angle_deg: f64,
    /// The air between the tails and the ear: the friction velocity u* of a shear-generated
    /// surface layer, m/s (Ostashev & Wilson, *Acoustics in Moving Inhomogeneous Media*, 2016,
    /// eq. 6.52; their light, moderate and strong wind are 0.1, 0.3 and 0.6). Its eddies scatter
    /// the tails' sound out of its mean field (eq. 7.184) without taking its power
    /// ([`crate::listener::Listener::with_air_turbulence`]). 0 = still air.
    pub wind_friction_m_s: f64,
    /// The street: a rigid ground (asphalt) under the car and the listener returns each tail's
    /// sound from its image below the ground (ISO 9613-2) — the low end adds, the highs comb.
    /// Off by default: the image is coherent only for a still source and a still ear, and combs
    /// the highs 20 dB deep (LFA, 6000 rpm WOT, 2–7.5 kHz) where recordings of real cars ripple
    /// 4.5 dB (60 steady segments, FINDINGS 2026-11-06); the user heard it as "enlatado" and
    /// "ecos raros". Its cepstrum peaks 43 dB over the median at the image's 0.82 ms (inline-4),
    /// 20 dB without it, as real recordings (16–25 dB, the LFA's four exterior clips).
    /// Off = free field.
    pub ground: bool,
    /// Heights above the ground of the tail pipes and of the listener's ear, m. The ear stands
    /// low by default, half a metre up behind the tails, where the recordings the presets are
    /// judged against are made (a camera by the tail pipe): standing (1.6 m) it grazed the
    /// roof's rear edge, the body hid little of the block, and its combustion lines whistled
    /// over the exhaust (the K20A, 2026-11-20: 21 % of the 0.8–2 kHz band on cycle lines
    /// against the stock car's 9 %).
    pub tail_height_m: f64,
    pub listener_height_m: f64,
    /// The recording's low cut, Hz (0 = none): a second-order Butterworth high-pass on the
    /// engine's sound, as the microphones and cameras of the recordings the presets are judged
    /// against all cut (2026-11-20: every one falls 13–40 dB under its 200–400 Hz band below
    /// 40–120 Hz; the render stood flat there, the cycle-to-cycle swing of the exhaust's mean
    /// flow at 12–50 Hz, heard as a low wind the recordings never carry). The recording chain,
    /// not the engine: off, the listener hears the air as it moves.
    pub mic_low_cut_hz: f64,
    /// A street around the car and the listener: the distance between its façades, m (the car
    /// in the middle). 0 = open ground, nothing but the ground reflects.
    pub street_width_m: f64,
    /// Share of the sound pressure each façade returns (ISO 9613-2, Table 4: 0.8 for building
    /// walls with windows, 1 for flat hard walls).
    pub wall_reflection: f64,
}

impl SoundDef {
    /// (tail height, ear height) when the ground reflects, for [`crate::listener::Listener`].
    /// The street the listener stands in, if any ([`crate::listener::Street`]).
    pub fn street(&self) -> Option<crate::listener::Street> {
        (self.street_width_m > 0.0).then_some(crate::listener::Street {
            width_m: self.street_width_m,
            reflection: self.wall_reflection.clamp(0.0, 1.0),
        })
    }

    /// (tail height, ear height) above the ground, m: where the ear stands whether or not the
    /// ground reflects ([`crate::listener::Listener::with_heights`]).
    pub fn heights(&self) -> (f64, f64) {
        (self.tail_height_m, self.listener_height_m)
    }

    pub fn ground_heights(&self) -> Option<(f64, f64)> {
        self.ground
            .then_some((self.tail_height_m, self.listener_height_m))
    }
}

impl Default for SoundDef {
    fn default() -> Self {
        Self {
            flow_noise: 1.0,
            intake: 1.0,
            valve_jet: 1.0,
            duct_flow: 1.0,
            silencer_flow: 1.0,
            main_bearings: 1.0,
            piston_slap: 1.0,
            block: 1.0,
            mechanical: 1.0,
            chamber_ring: 1.0,
            block_modes: 0.0,
            combustion_jitter: 1.0,
            blow_off: 1.0,
            compressor_whine: 1.0,
            rolling: 0.0,
            reverb: 0.0,
            room: None,
            leveling: 0.0,
            listener_distance_m: 3.0,
            listener_angle_deg: 30.0,
            wind_friction_m_s: 0.3,
            ground: false,
            // a road car's tail pipe, and the ear by it as the recordings are made
            tail_height_m: 0.3,
            listener_height_m: 0.5,
            mic_low_cut_hz: 40.0,
            street_width_m: 0.0,
            wall_reflection: 0.8,
        }
    }
}

/// [`SoundDef::mic_low_cut_hz`]: a second-order Butterworth high-pass (Bristow-Johnson, "Audio
/// EQ Cookbook", HPF with Q = 1/√2), redesigned when the step changes; 0 Hz passes everything.
#[derive(Debug, Clone, Default)]
pub struct MicLowCut {
    design: (f64, f64),
    c: [f64; 5],
    x: [f64; 2],
    y: [f64; 2],
}

impl MicLowCut {
    pub fn process(&mut self, x: f64, fc: f64, dt: f64) -> f64 {
        if fc <= 0.0 {
            return x;
        }
        if self.design != (fc, dt) {
            let w0 = 2.0 * std::f64::consts::PI * fc * dt;
            let alpha = w0.sin() / std::f64::consts::SQRT_2;
            let a0 = 1.0 + alpha;
            let cw = w0.cos();
            self.c = [
                (1.0 + cw) / 2.0 / a0,
                -(1.0 + cw) / a0,
                (1.0 + cw) / 2.0 / a0,
                -2.0 * cw / a0,
                (1.0 - alpha) / a0,
            ];
            self.design = (fc, dt);
        }
        let c = self.c;
        let y =
            c[0] * x + c[1] * self.x[0] + c[2] * self.x[1] - c[3] * self.y[0] - c[4] * self.y[1];
        self.x = [x, self.x[0]];
        self.y = [y, self.y[0]];
        y
    }
}

#[cfg(test)]
mod tests {

    #[test]
    fn the_mic_low_cut_takes_a_butterworths_loss() {
        // second-order Butterworth: |H|² = f⁴/(f⁴ + fc⁴); at fc −3.01 dB, at fc/2 −12.30 dB,
        // at 2 fc −0.26 dB (by hand); 0 Hz cut passes the signal untouched
        let dt = 1.0 / 48_000.0;
        let level = |f: f64, fc: f64| {
            let mut m = super::MicLowCut::default();
            let (mut a, mut b) = (0.0, 0.0);
            let n = (4.0 / dt) as usize;
            for i in 0..n {
                let x = (2.0 * std::f64::consts::PI * f * i as f64 * dt).sin();
                let y = m.process(x, fc, dt);
                if i > n / 2 {
                    (a, b) = (a + x * x, b + y * y);
                }
            }
            10.0 * (b / a).log10()
        };
        for (f, want) in [(40.0, -3.01), (20.0, -12.30), (80.0, -0.26)] {
            let got = level(f, 40.0);
            assert!((got - want).abs() < 0.1, "{f} Hz: {got:.2} dB, want {want}");
        }
        assert!(level(20.0, 0.0).abs() < 1e-9);
        assert_eq!(super::SoundDef::default().mic_low_cut_hz, 40.0);
    }

    #[test]
    fn the_default_ear_stands_by_the_tail_as_the_recordings_are_made() {
        // half a metre up, behind the 0.3 m tails: under the roof's rear edge, where the body
        // screens the engine as it does for the camera behind a real car
        let s = SoundDef::default();
        assert_eq!((s.tail_height_m, s.listener_height_m), (0.3, 0.5));
    }
    use super::*;

    #[test]
    fn a_room_adds_its_reverberant_field_to_the_direct_sound() {
        // V = 1500 m³, RT60 0.4 s: A = 0.161·1500/0.4 = 603.75 m²; at 3 m, 16π·9/603.75 = 0.7493
        // (1.25 dB reverberant under direct). Outdoors (no room): none
        let room = RoomDef::default();
        assert!((room.reverberant_to_direct(3.0) - 0.7493).abs() < 0.0005);
        assert_eq!(SoundDef::default().room, None);
    }

    #[test]
    fn a_room_round_trips() {
        let s = SoundDef {
            room: Some(RoomDef::default()),
            ..SoundDef::default()
        };
        let json: SoundDef = serde_json::from_str(&serde_json::to_string(&s).unwrap()).unwrap();
        let yaml: SoundDef =
            serde_yaml_ng::from_str(&serde_yaml_ng::to_string(&s).unwrap()).unwrap();
        assert_eq!((json, yaml), (s.clone(), s));
    }

    #[test]
    fn a_street_round_trips_and_old_files_stand_in_the_open() {
        let d = SoundDef {
            street_width_m: 12.0,
            wall_reflection: 0.9,
            ..SoundDef::default()
        };
        let j: SoundDef = serde_json::from_str(&serde_json::to_string(&d).unwrap()).unwrap();
        let y: SoundDef = serde_yaml_ng::from_str(&serde_yaml_ng::to_string(&d).unwrap()).unwrap();
        assert_eq!(j, d);
        assert_eq!(y, d);
        assert_eq!(
            d.street(),
            Some(crate::listener::Street {
                width_m: 12.0,
                reflection: 0.9
            })
        );
        let old: SoundDef = serde_yaml_ng::from_str("reverb: 0.0\n").unwrap();
        assert_eq!(old.street(), None);
    }

    #[test]
    fn the_tyres_are_there_only_when_asked_for() {
        // an engine is heard on its own: the tyres of a moving car (`rolling`) are an option a
        // file turns on, off by default and in every built-in engine (user, 2026-11-16: "quitarlos
        // de los motores, pero que la opción exista"); old files without the field get it off
        assert_eq!(SoundDef::default().rolling, 0.0);
        let old: SoundDef = serde_yaml_ng::from_str("reverb: 0.0\n").unwrap();
        assert_eq!(old.rolling, 0.0);
        let on: SoundDef = serde_yaml_ng::from_str("rolling: 1.0\n").unwrap();
        assert_eq!(on.rolling, 1.0);
    }

    #[test]
    fn an_engine_is_heard_outdoors_without_a_room() {
        // the listener stands outside (ground reflection only): a room's reverberation has no
        // place in the default, it was heard as an echo (user, 2026-10-24); a file can add one
        assert_eq!(SoundDef::default().reverb, 0.0);
    }

    #[test]
    fn listener_round_trips_and_defaults_for_old_files() {
        let old: SoundDef = serde_yaml_ng::from_str("reverb: 0.2\n").unwrap();
        assert_eq!(
            (old.listener_distance_m, old.listener_angle_deg),
            (3.0, 30.0)
        );
        let s = SoundDef {
            listener_distance_m: 7.5,
            listener_angle_deg: -45.0,
            ..SoundDef::default()
        };
        let json: SoundDef = serde_json::from_str(&serde_json::to_string(&s).unwrap()).unwrap();
        let yaml: SoundDef =
            serde_yaml_ng::from_str(&serde_yaml_ng::to_string(&s).unwrap()).unwrap();
        assert_eq!((json, yaml), (s.clone(), s));
    }

    #[test]
    fn the_valve_jets_round_trip_and_old_files_hear_them() {
        let old: SoundDef = serde_yaml_ng::from_str("reverb: 0.2\n").unwrap();
        assert_eq!(old.valve_jet, 1.0);
        let s = SoundDef {
            valve_jet: 0.5,
            ..SoundDef::default()
        };
        let json: SoundDef = serde_json::from_str(&serde_json::to_string(&s).unwrap()).unwrap();
        let yaml: SoundDef =
            serde_yaml_ng::from_str(&serde_yaml_ng::to_string(&s).unwrap()).unwrap();
        assert_eq!((json, yaml), (s.clone(), s));
    }

    #[test]
    fn the_duct_flow_round_trips_and_old_files_hear_it() {
        let old: SoundDef = serde_yaml_ng::from_str("reverb: 0.2\n").unwrap();
        assert_eq!(old.duct_flow, 1.0);
        let s = SoundDef {
            duct_flow: 0.5,
            ..SoundDef::default()
        };
        let json: SoundDef = serde_json::from_str(&serde_json::to_string(&s).unwrap()).unwrap();
        let yaml: SoundDef =
            serde_yaml_ng::from_str(&serde_yaml_ng::to_string(&s).unwrap()).unwrap();
        assert_eq!((json, yaml), (s.clone(), s));
    }

    #[test]
    fn the_silencer_flow_round_trips_and_is_heard_by_default() {
        // on since 2026-11-29: Green & Smith's law with a non-whistling perforate (docs/FACTS.md)
        let old: SoundDef = serde_yaml_ng::from_str("reverb: 0.2\n").unwrap();
        assert_eq!(old.silencer_flow, 1.0);
        let s = SoundDef {
            silencer_flow: 0.5,
            ..SoundDef::default()
        };
        let json: SoundDef = serde_json::from_str(&serde_json::to_string(&s).unwrap()).unwrap();
        let yaml: SoundDef =
            serde_yaml_ng::from_str(&serde_yaml_ng::to_string(&s).unwrap()).unwrap();
        assert_eq!((json, yaml), (s.clone(), s));
    }

    #[test]
    fn the_air_s_turbulence_round_trips_and_old_files_get_a_moderate_wind() {
        // Ostashev & Wilson's moderate wind (u* = 0.3 m/s) unless a file says otherwise
        let old: SoundDef = serde_yaml_ng::from_str("reverb: 0.2\n").unwrap();
        assert_eq!(old.wind_friction_m_s, 0.3);
        let s = SoundDef {
            wind_friction_m_s: 0.6,
            ..SoundDef::default()
        };
        let json: SoundDef = serde_json::from_str(&serde_json::to_string(&s).unwrap()).unwrap();
        let yaml: SoundDef =
            serde_yaml_ng::from_str(&serde_yaml_ng::to_string(&s).unwrap()).unwrap();
        assert_eq!((json, yaml), (s.clone(), s));
    }

    #[test]
    fn the_impacts_round_trip_and_old_files_hear_them() {
        let old: SoundDef = serde_yaml_ng::from_str("reverb: 0.2\n").unwrap();
        assert_eq!((old.main_bearings, old.piston_slap), (1.0, 1.0));
        let s = SoundDef {
            main_bearings: 0.5,
            piston_slap: 0.25,
            ..SoundDef::default()
        };
        let json: SoundDef = serde_json::from_str(&serde_json::to_string(&s).unwrap()).unwrap();
        let yaml: SoundDef =
            serde_yaml_ng::from_str(&serde_yaml_ng::to_string(&s).unwrap()).unwrap();
        assert_eq!((json, yaml), (s.clone(), s));
    }

    #[test]
    fn the_block_round_trips_and_old_files_hear_it() {
        let old: SoundDef = serde_yaml_ng::from_str("reverb: 0.2\n").unwrap();
        assert_eq!(old.block, 1.0);
        let s = SoundDef {
            block: 0.25,
            block_modes: 0.5,
            ..SoundDef::default()
        };
        assert_eq!(old.block_modes, 0.0);
        let json: SoundDef = serde_json::from_str(&serde_json::to_string(&s).unwrap()).unwrap();
        let yaml: SoundDef =
            serde_yaml_ng::from_str(&serde_yaml_ng::to_string(&s).unwrap()).unwrap();
        assert_eq!((json, yaml), (s.clone(), s));
    }

    #[test]
    fn leveling_round_trips_and_defaults_to_the_raw_physics() {
        let old: SoundDef = serde_yaml_ng::from_str("reverb: 0.2\n").unwrap();
        assert_eq!(old.leveling, 0.0);
        let s = SoundDef {
            leveling: 0.3,
            ..SoundDef::default()
        };
        let json: SoundDef = serde_json::from_str(&serde_json::to_string(&s).unwrap()).unwrap();
        let yaml: SoundDef =
            serde_yaml_ng::from_str(&serde_yaml_ng::to_string(&s).unwrap()).unwrap();
        assert_eq!(json, s);
        assert_eq!(yaml, s);
    }

    #[test]
    fn the_street_round_trips_and_old_files_stand_in_the_free_field() {
        // the rigid ground's image combs the highs 20 dB deep at a standing listener; recordings
        // of real cars ripple 4.5 dB (FINDINGS 2026-11-06): off unless a file asks for it
        let old: SoundDef = serde_yaml_ng::from_str("reverb: 0.2\n").unwrap();
        assert_eq!(old.ground_heights(), None);
        let s = SoundDef {
            ground: true,
            tail_height_m: 0.45,
            listener_height_m: 1.2,
            ..SoundDef::default()
        };
        assert_eq!(s.ground_heights(), Some((0.45, 1.2)));
        let json: SoundDef = serde_json::from_str(&serde_json::to_string(&s).unwrap()).unwrap();
        let yaml: SoundDef =
            serde_yaml_ng::from_str(&serde_yaml_ng::to_string(&s).unwrap()).unwrap();
        assert_eq!((json, yaml), (s.clone(), s));
    }
}
