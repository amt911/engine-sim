//! Engine definition (data) and the running engine (0D crank-angle-resolved model).
//!
//! Per cylinder: plenum → intake valve → cylinder → exhaust valve → exhaust waveguides →
//! atmosphere. Mechanics: analytic crank-slider with a lumped flywheel inertia.
//! Model ladder and references: `docs/research/simulador-motor-rust.md`.

use crate::combustion::{
    AFR_STOICH, AFR_STOICH_DIESEL, Combustion, LHV_DIESEL, LHV_GASOLINE, RING_DECAY_S, RING_MODES,
    RING_SPREAD, WATSON_DURATION_DEG, Watson, draper_hz, flame_angle_scale, ignition_delay_deg,
    laminar_flame_speed, wiebe,
};
use crate::exhaust::{
    ArrivalProbe, BlockIn, BlockOut, ExhaustDef, ExhaustLink, ExhaustModel, ExhaustNet, Segment,
};
use crate::exhaust_fv::ExhaustFv;
use crate::gas::{Flow, GasVolume, Reservoir, exchange_with_reservoir, plan_exchange};
use crate::geometry::CylinderGeometry;
use crate::intake_fv::{IntakeDef, IntakeFv, IntakeModel};
use crate::jet_noise::JetNoise;
use crate::layout::Layout;
use crate::listener::Listener;
use crate::sound::SoundDef;
use crate::structure::{BlockModes, StructureResponse};
use crate::thermo::Composition;
use crate::units::{ATM_PA, deg_to_rad, rad_s_to_rpm, rpm_to_rad_s};
use crate::valve::ValveTiming;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

/// Everything that describes an engine. Pure data, (de)serializable.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct EngineDef {
    pub name: String,
    pub geometry: CylinderGeometry,
    /// Number of cylinders (inline for now).
    pub cylinders: usize,
    /// Firing order, 1-based cylinder numbers (`[1, 3, 4, 2]`). Empty = automatic
    /// ([`crate::config::default_firing_order`]).
    #[serde(default)]
    pub firing_order: Vec<usize>,
    /// How the cylinders stand (inline, V, flat): drawn by the app.
    #[serde(default)]
    pub layout: Layout,
    /// Spark-ignited premixed charge (the default) or a diesel's compression ignition.
    #[serde(default, skip_serializing_if = "Combustion::is_spark")]
    pub combustion: Combustion,
    pub intake_valve: ValveTiming,
    pub exhaust_valve: ValveTiming,
    /// Honda VTEC: when the valves' high lobes engage ([`ValveTiming::high`]); none: fixed lobes.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vtec: Option<crate::valve::Vtec>,
    /// Cam phasers (Toyota VVT-i, Honda VTC) on the intake and exhaust camshafts; none: fixed.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub intake_phaser: Option<crate::valve::Phaser>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub exhaust_phaser: Option<crate::valve::Phaser>,
    pub spark_advance_deg: f64,
    pub burn_duration_deg: f64,
    /// Everything that turns with the crank, referred to it: crank, the rods' rotating share,
    /// flywheel and clutch, kg·m². A car engine's is ≈ 0.15–0.25, mostly flywheel and clutch
    /// (Avtomobilʹnyj Transport 42 (2018), 0.178 for a car engine; Łódź University of
    /// Technology, measured flywheel assemblies at 80–90 % of the total).
    pub flywheel_inertia_kgm2: f64,
    pub plenum_volume_m3: f64,
    pub throttle_diameter_m: f64,
    /// Fraction of throttle area open at zero pedal (idle air), set by hand: 0 for the law
    /// every engine shares (the air it swallows at idle, `Engine::idle_base`).
    pub idle_throttle: f64,
    /// Idle speed the ECU's idle-speed control holds with the pedal released, rpm. Files
    /// written before it existed get a generic 900 rpm (not the default engine's).
    #[serde(default = "default_idle_rpm")]
    pub idle_rpm: f64,
    pub exhaust: ExhaustDef,
    /// Intake system (0D plenum, or 1D runners with ITBs / plenum).
    pub intake: IntakeDef,
    pub redline_rpm: f64,
    /// Speed at which the ECU shuts the fuel off (its rev limiter), rpm; 0: at the redline.
    /// Files written before it existed limit at their redline.
    #[serde(default)]
    pub shutoff_rpm: f64,
    pub starter_torque_nm: f64,
    /// How the engine is built, for its friction by components (Patton–Nitschke–Heywood as
    /// improved by Sandoval & Heywood): valvetrain, followers, valves, crankpins, rings, oil.
    pub friction: crate::friction::FrictionDef,
    /// Sound texture levels (noise, intake, mechanics, combustion variability).
    pub sound: SoundDef,
    /// Discharge-coefficient ratio for reverse flow through the exhaust valve (pipe → cylinder)
    /// relative to forward flow. Estimate (Blair, *Design and Simulation of Four-Stroke Engines*,
    /// separate inflow/outflow Cd maps); 1 = symmetric.
    pub exhaust_reverse_cd_ratio: f64,
    /// Deceleration fuel cut-off: with the throttle closed above this speed no fuel is injected
    /// (what production ECUs do on overrun); 0 disables it.
    pub overrun_fuel_cut_rpm: f64,
    /// The vehicle this engine drives (gearbox, mass, tyres). Files written before engines
    /// carried their vehicle get a generic car, never whatever was loaded before.
    #[serde(default = "crate::drivetrain::VehicleDef::default")]
    pub vehicle: crate::drivetrain::VehicleDef,
    /// A turbocharger between the exhaust and the intake ([`crate::turbo`]); none: naturally
    /// aspirated. Files without it have none.
    #[serde(default)]
    pub turbo: Option<crate::turbo::TurboDef>,
}

fn default_idle_rpm() -> f64 {
    900.0
}

impl Default for EngineDef {
    fn default() -> Self {
        Self::single()
    }
}

/// Peak force of a valve striking its seat at `SEAT_FORCE_RPM`, N: an exhaust valve of a
/// 4-cylinder petrol engine at 2500 rpm full load, 292 N in the head-coupled model validated
/// against the running engine (Zheng et al., Appl. Sci. 10(15) 5145, 2020, Fig. 22; 412 N
/// with a rigid head).
const SEAT_FORCE_N: f64 = 292.0;
const SEAT_FORCE_RPM: f64 = 2500.0;
/// Engine steps per turbocharger step (quasi-steady; at 192 kHz, ~0.33 ms).
const TURBO_EVERY: usize = 64;
/// The turbo sees the engine's flows averaged over this, s: the pulses die in the volumes
/// between (manifold, boost pipe), as mean-value engine models take them (Hendricks, SAE
/// 890564; ESTIMATE: a few cycles at idle, many at speed).
const TURBO_FLOW_TAU_S: f64 = 0.05;
/// What the engine sees of the turbo follows its steps over this, s: the turbo's state moves
/// on 50 ms means, so the lag is nothing; as a staircase every [`TURBO_EVERY`] steps it was a
/// click train at the update rate (6 kHz at 384 kHz). 2 ms takes a 6 kHz step train down by
/// ωτ ≈ 75, 37 dB.
const TURBO_SEEN_TAU_S: f64 = 0.002;
/// How far the manifold's pressure must fall under the boost to open a turbo's blow-off
/// valve, Pa: its diaphragm sees the manifold on one side and the boost on the other, held by
/// a spring (ESTIMATE: aftermarket and OEM valves crack at 5–10 inHg, 17–34 kPa; over the
/// throttle's drop at full load).
const BOV_CRACK_PA: f64 = 30_000.0;
/// Duration of the strike, s: the impulse m·Δv of the valve's equivalent mass (292 N /
/// 4474 m/s², Zheng Fig. 21: 0.065 kg) against a closing-ramp speed of ~0.3 m/s at 2500 rpm
/// (an estimate: ramps of ~0.02 mm/° at 15 000 °/s), as a half-sine of the peak:
/// τ = πmΔv/2F ≈ 0.1 ms; taken as 0.15 ms.
pub(crate) const SEAT_PULSE_S: f64 = 1.5e-4;

/// The force of a seat strike of `peak` N, `t` s after it began: a half-sine over
/// [`SEAT_PULSE_S`].
pub(crate) fn seat_pulse(peak: f64, t: f64) -> f64 {
    if (0.0..=SEAT_PULSE_S).contains(&t) {
        peak * (std::f64::consts::PI * t / SEAT_PULSE_S).sin()
    } else {
        0.0
    }
}

impl EngineDef {
    /// The engine as the friction model sees it. The definition lumps each cylinder's valves
    /// into one per side with the pair's curtain area (lift × √n); one real valve lifts L/√n.
    pub fn friction_engine(&self) -> crate::friction::FrictionEngine {
        let per_side = (f64::from(self.friction.valves_per_cylinder) / 2.0).max(1.0);
        crate::friction::FrictionEngine {
            bore_m: self.geometry.bore_m,
            stroke_m: self.geometry.stroke_m,
            cylinders: self.cylinders,
            vee: self.layout.bank_angle_deg != 0.0,
            compression_ratio: self.geometry.compression_ratio,
            valve_lift_m: self
                .intake_valve
                .max_lift_m
                .max(self.exhaust_valve.max_lift_m)
                / per_side.sqrt(),
        }
    }

    /// 500 cc four-stroke single (86 × 86 mm).
    pub fn single() -> Self {
        Self {
            name: "Single 500".into(),
            geometry: CylinderGeometry {
                bore_m: 0.086,
                stroke_m: 0.086,
                rod_m: 0.143,
                compression_ratio: 10.0,
                rotor: None,
            },
            cylinders: 1,
            firing_order: vec![1],
            layout: Layout::default(),
            combustion: Combustion::Spark,
            intake_valve: ValveTiming {
                open_deg: 356.6,
                duration_deg: 226.9,
                max_lift_m: 0.009,
                diameter_m: 0.034,
                lift_exponent: crate::valve::LIFT_EXPONENT,
                high: None,
            },
            exhaust_valve: ValveTiming {
                open_deg: 146.3,
                duration_deg: 222.3,
                max_lift_m: 0.008,
                diameter_m: 0.029,
                lift_exponent: crate::valve::LIFT_EXPONENT,
                high: None,
            },
            vtec: None,
            intake_phaser: None,
            exhaust_phaser: None,
            spark_advance_deg: 25.0,
            burn_duration_deg: 55.0,
            flywheel_inertia_kgm2: 0.12,
            plenum_volume_m3: 1.5e-3,
            throttle_diameter_m: 0.040,
            // the idle air every engine shares (`Engine::idle_base`)
            idle_throttle: 0.0,
            // motorcycle singles idle at 1200–1500 rpm (estimate)
            idle_rpm: 1200.0,
            exhaust: ExhaustDef {
                primary_length_m: 0.8,
                primary_diameter_m: 0.040,
                collectors: vec![],
                collector_length_m: 0.05,
                collector_diameter_m: 0.040,
                collector_extra_length_m: Vec::new(),
                primary_length_deviation_m: Vec::new(),
                tail_length_m: 1.0,
                tail_diameter_m: 0.045,
                tail_outlets: 1,
                muffler_transmission: 1.0,
                model: ExhaustModel::Waveguide,
                muffler_volume_m3: 0.003,
                muffler_packing: crate::lining::Packing::default(),
                // one tail: no spread
                tail_spacing_m: 0.9,
                after_collector: Vec::new(),
                steepening: true,
                gas_temperature: false,
                merge: None,
            },
            intake: IntakeDef::default(),
            redline_rpm: 7500.0,
            starter_torque_nm: 25.0,
            // the usual DOHC with bucket tappets and four valves (no particular engine)
            friction: crate::friction::FrictionDef::default(),
            sound: SoundDef::default(),
            overrun_fuel_cut_rpm: 1500.0,
            shutoff_rpm: 0.0,
            exhaust_reverse_cd_ratio: 0.75,
            vehicle: crate::drivetrain::VehicleDef::single(),
            turbo: None,
        }
        .with_road_exhaust()
    }

    /// 2.0 L inline four, firing order 1-3-4-2.
    pub fn inline4() -> Self {
        Self {
            name: "Inline-4 2.0".into(),
            cylinders: 4,
            firing_order: vec![1, 3, 4, 2],
            layout: Layout::default(),
            flywheel_inertia_kgm2: 0.15,
            plenum_volume_m3: 4.0e-3,
            throttle_diameter_m: 0.060,
            // the idle air every engine shares (`Engine::idle_base`)
            idle_throttle: 0.0,
            // a typical car idle (estimate)
            idle_rpm: 800.0,
            exhaust: ExhaustDef::default(),
            intake: IntakeDef::default(),
            redline_rpm: 7000.0,
            starter_torque_nm: 60.0,
            vehicle: crate::drivetrain::VehicleDef::inline4(),
            turbo: None,
            ..Self::single()
        }
        .with_road_exhaust()
    }

    /// VW 1.9 SDI (AEY/ASY, Golf IV / Polo, 1997–2005): a direct-injection, naturally aspirated
    /// diesel. 1896 cc from 79.5 × 95.5 mm, CR 19.5, 47 kW (64 PS) at 4200 rpm, 125 N·m at
    /// 2200–2600, firing 1-3-4-2, SOHC with two valves per cylinder (Wikipedia, "List of
    /// Volkswagen Group diesel engines"). Not public, estimated: rod, valves, cams, pump
    /// advance, intake and exhaust lengths, inertia.
    pub fn vw_sdi() -> Self {
        let mut d = Self {
            name: "VW 1.9 SDI (diesel inline-4)".into(),
            geometry: CylinderGeometry {
                bore_m: 0.0795,
                stroke_m: 0.0955,
                rod_m: 0.144,
                compression_ratio: 19.5,
                rotor: None,
            },
            cylinders: 4,
            firing_order: vec![1, 3, 4, 2],
            layout: Layout::default(),
            combustion: Combustion::Diesel(crate::combustion::DieselDef {
                // ESTIMATE, fitted: 4° brings the ALH's same-cylinder hit similarity at 1–2 kHz to 0.77 (recordings 0.70–0.86)
                spray_spread_deg: 4.0,
                ..crate::combustion::DieselDef::default()
            }),
            // one 36 mm intake and one 31 mm exhaust valve, lift a quarter of each (ESTIMATES);
            // a diesel's small overlap: IVO 10° BTDC, IVC 40° ABDC, EVO 45° BBDC, EVC 10° ATDC
            // (typical values; ESTIMATE)
            intake_valve: ValveTiming {
                open_deg: 360.6,
                duration_deg: 208.7,
                max_lift_m: 0.009,
                diameter_m: 0.036,
                lift_exponent: crate::valve::LIFT_EXPONENT,
                high: None,
            },
            exhaust_valve: ValveTiming {
                open_deg: 145.9,
                duration_deg: 213.2,
                max_lift_m: 0.0078,
                diameter_m: 0.031,
                lift_exponent: crate::valve::LIFT_EXPONENT,
                high: None,
            },
            // a dual-mass flywheel's engine side (estimate)
            flywheel_inertia_kgm2: 0.2,
            plenum_volume_m3: 3.0e-3,
            // the intake's bore where a petrol engine's throttle would be (there is none)
            throttle_diameter_m: 0.06,
            idle_throttle: 0.0,
            idle_rpm: 900.0,
            // a cast four-into-one manifold: short primaries (ESTIMATE); after it the road car's
            // catalyst and two silencers (below)
            exhaust: ExhaustDef {
                primary_length_m: 0.3,
                collector_length_m: 0.2,
                tail_length_m: 2.0,
                ..ExhaustDef::default()
            },
            // The air cleaner's box and its snorkel: with no throttle every intake pulse reaches
            // the mouth, and an open bore drowned the block's combustion noise by 6–18 dB from
            // 250 Hz to 4 kHz (FINDINGS 2026-10-31). Golf IV-sized box, ≈ 8 L, one Ø 65 mm duct
            // 0.5 m long: ESTIMATES
            intake: IntakeDef {
                model: IntakeModel::Fv,
                runner_length_m: 0.4,
                runner_diameter_m: 0.036,
                airbox: Some(crate::intake_fv::AirboxDef {
                    volume_m3: 0.008,
                    ducts: 1,
                    duct_length_m: 0.5,
                    duct_diameter_m: 0.065,
                    filter_resistance_pa_s_m3: 0.0,
                    wall: None,
                }),
                ..IntakeDef::default()
            },
            redline_rpm: 4800.0,
            starter_torque_nm: 90.0,
            vehicle: crate::drivetrain::VehicleDef::inline4(),
            friction: crate::friction::FrictionDef {
                valvetrain: crate::friction::Valvetrain::SohcDirectActing,
                ..crate::friction::FrictionDef::default()
            },
            ..Self::single()
        };
        // Its block is what is heard at idle, and each cylinder strikes it in its own place.
        d.sound.block_modes = 1.0;
        // A road car's exhaust: catalyst, centre and rear silencers sized by the rule of thumb
        // ([`crate::exhaust::road_exhaust`], 45 mm pipes; ESTIMATE). An open pipe left the
        // exhaust 36–45 dB over the block below 250 Hz.
        d.with_road_exhaust()
    }

    /// VW 1.9 TDI (ALH, Golf IV, 1997–2006): the SDI's block and direct injection with a Garrett
    /// VNT-15 and an intercooler. 66 kW at 4000 rpm, 210 N·m at 1800–1900 (kfz-tech.de; forum
    /// quotes of VW's sheet); bore, stroke and ratio from the same family's sheet (Vento 1.9 TDI).
    /// Not public, estimated: the wheel's sizes, the nozzle's range, the boost, the smoke limit.
    pub fn vw_tdi() -> Self {
        let mut d = Self::vw_sdi();
        d.name = "VW 1.9 TDI (diesel inline-4, VNT turbo)".into();
        // the Golf IV's pipes: its ALH intermediate section takes 60 mm clamps (Mecatechnic
        // GC20334), so about 55 mm of pipe (ESTIMATE). At the SDI's 45 mm the tail's jet hissed
        // 11 dB over at full boost, 4–16 kHz.
        d.exhaust.tail_diameter_m = 0.055;
        d = d.with_road_exhaust();
        d.combustion = Combustion::Diesel(crate::combustion::DieselDef {
            // a turbo diesel runs richer than the NA's 1.4: ESTIMATE
            full_load_lambda: 1.25,
            // The maker's torque, at a DI diesel's 210 g/kWh (Heywood §1.8, about its best):
            // 210 N·m at 1900 rpm is 41.8 kW, 2.44 g/s, 63.3 injections/s: 38.5 mg; 66 kW at 4000
            // is 3.85 g/s, 133 injections/s: 29 mg
            fuel_stop_kg: vec![(1900.0, 38.5e-6), (4000.0, 29.0e-6)],
            spray_spread_deg: 4.0,
            ..crate::combustion::DieselDef::default()
        });
        d.turbo = Some(crate::turbo::TurboDef {
            // ESTIMATES: a small passenger-diesel wheel, about 0.9 bar over the atmosphere
            compressor_tip_diameter_m: 0.046,
            inducer_diameter_m: 0.032,
            exit_width_m: 0.0035,
            wastegate_pa: 0.9e5,
            wastegate_area_m2: 0.0,
            turbine_area_m2: 1.5e-4,
            vnt_open_area_m2: 5.0e-4,
            // no throttle to close against the boost
            bov_area_m2: 0.0,
            ..crate::turbo::TurboDef::default()
        });
        d
    }

    /// Mazda 13B-MSP RENESIS (RX-8, 2003–2012): two rotors, e 15 mm, R 105 mm, B 80 mm →
    /// 654 cm³ per chamber, CR 10.0, 184 kW at 8200 rpm, 216 N·m at 5500 (Heywood, *ICE
    /// Fundamentals* 2nd ed., Fig. 1.23); side intake and exhaust ports, no overlap. Six
    /// chambers fired 1-4-2-5-3-6: each rotor's faces 240° of chamber angle apart, the rotors
    /// 120° (180° of shaft). Not public, estimated: port timing and area, runner, exhaust,
    /// inertia (spec `docs/superpowers/specs/2026-10-31-rotary-design.md`).
    pub fn mazda_renesis() -> Self {
        Self {
            name: "Mazda 13B RENESIS (two-rotor)".into(),
            geometry: CylinderGeometry::rotary(0.015, 0.105, 0.080, 10.0),
            cylinders: 6,
            firing_order: vec![1, 4, 2, 5, 3, 6],
            layout: Layout::default(),
            // Ports as valves, in chamber degrees (⅔ of the shaft's): intake opening at top
            // centre, closing 70° after bottom (the RENESIS's late-closing auxiliary ports);
            // exhaust opening 33° before bottom (50° of shaft), closing at top centre. Areas as
            // one equivalent opening each (lift a quarter of the diameter): three side intake
            // ports ≈ 2250 mm², two exhaust ≈ 1350 mm². ESTIMATES: 1500/900 mm² made 158 hp at
            // 6000 rpm; these 224 hp at 8500, the model's usual ≈ 90 % of the published
            intake_valve: ValveTiming {
                open_deg: 360.0,
                duration_deg: 250.0,
                max_lift_m: 0.0134,
                diameter_m: 0.0535,
                lift_exponent: crate::valve::LIFT_EXPONENT,
                high: None,
            },
            exhaust_valve: ValveTiming {
                open_deg: 147.0,
                duration_deg: 213.0,
                max_lift_m: 0.0104,
                diameter_m: 0.0416,
                lift_exponent: crate::valve::LIFT_EXPONENT,
                high: None,
            },
            flywheel_inertia_kgm2: 0.12,
            plenum_volume_m3: 4.0e-3,
            throttle_diameter_m: 0.065,
            // the idle air every engine shares (`Engine::idle_base`)
            idle_throttle: 0.0,
            idle_rpm: 800.0,
            // each rotor's three chambers share its exhaust port: their "primaries" are port
            // stubs joined at once (ESTIMATES), and both rotors' ports into the one collector
            exhaust: ExhaustDef {
                primary_length_m: 0.06,
                primary_diameter_m: 0.045,
                // both rotors' ports join in one manifold and one line runs to one main
                // silencer with two outlets (Mazda N3H1-40-100H, "Silencer, Main"; the
                // aftermarket kit for OE N3H1-40-600A: a "rear dual outlet muffler")
                collectors: vec![vec![1, 2, 3, 4, 5, 6]],
                collector_length_m: 0.45,
                // the one manifold pipe carries what each rotor's 50 mm pipe did: their two
                // areas (ESTIMATE; one 50 mm pipe choked it to 196 hp against Mazda's 247)
                collector_diameter_m: 0.05 * std::f64::consts::SQRT_2,
                tail_length_m: 1.6,
                // the line about 60 mm (2.25-2.36 in): aftermarket 3 in cat-backs are sold as
                // larger than the stock piping, one maker's rear section steps down to 60.5 mm
                // (ESTIMATE from parts listings, no factory figure found)
                tail_diameter_m: 0.060,
                tail_outlets: 2,
                // Steepening, as every preset: linear pipes (or the exact finite-volume solver)
                // left a rotary 98–99 % pure tones at 8000 rpm, "a wind instrument", where
                // recordings of ported 13Bs pulling are 29–51 % (their rasp is the port jet's
                // turbulence, which no 1D model carries); the steepening's highs land on the
                // recordings' (above 4 kHz 6 dB under the note, recordings 5–15 dB). FINDINGS
                // 2026-10-31.
                steepening: true,
                ..ExhaustDef::default()
            },
            intake: IntakeDef {
                model: IntakeModel::Fv,
                // ESTIMATE (0.40 m peaked the power at 6500 rpm)
                runner_length_m: 0.25,
                runner_diameter_m: 0.045,
                ..IntakeDef::default()
            },
            redline_rpm: 9000.0,
            starter_torque_nm: 60.0,
            vehicle: crate::drivetrain::VehicleDef::inline4(),
            turbo: None,
            ..Self::single()
        }
        .with_road_exhaust()
    }

    /// A tuned 13B as an RX-7 build (the user's wish, 2026-10-31: more revs and ported for a
    /// rougher sound; not a real engine's data): the RENESIS's rotors with a bridge-ported
    /// intake and peripheral exhaust ports — wide, early-opening ports whose overlap gives the
    /// ported rotary's lumpy "brap" idle — revving to 9500 rpm with no catalyst. Timings in shaft degrees, typical of such builds: intake 75° BTDC to 80°
    /// ABDC, exhaust 75° BBDC to 48° ATDC (≈ 120° of overlap); port areas 1.5× the RENESIS's;
    /// a sports silencer instead of the catalyst.
    pub fn mazda_13b_bridgeport() -> Self {
        let base = Self::mazda_renesis();
        let mut d = Self {
            name: "Mazda 13B RX-7 bridge-port (tuned)".into(),
            // in chamber degrees, ⅔ of the shaft's: IVO 50° BTDC, IVC 53° ABDC; EVO 50° BBDC,
            // EVC 32° ATDC
            intake_valve: ValveTiming {
                open_deg: 310.0,
                duration_deg: 283.0,
                max_lift_m: base.intake_valve.max_lift_m * 1.5f64.sqrt(),
                diameter_m: base.intake_valve.diameter_m * 1.5f64.sqrt(),
                lift_exponent: crate::valve::LIFT_EXPONENT,
                high: None,
            },
            exhaust_valve: ValveTiming {
                open_deg: 130.0,
                duration_deg: 262.0,
                max_lift_m: base.exhaust_valve.max_lift_m * 1.5f64.sqrt(),
                diameter_m: base.exhaust_valve.diameter_m * 1.5f64.sqrt(),
                lift_exponent: crate::valve::LIFT_EXPONENT,
                high: None,
            },
            redline_rpm: 9500.0,
            // the overlap dilutes the idle charge with the exhaust it pushes into the intake:
            // such builds idle higher on a cracked-open throttle, and lumpy
            idle_rpm: 1200.0,
            idle_throttle: 0.018,
            exhaust: ExhaustDef {
                // each rotor keeps its own pipe here: with both rotors in this short-primary,
                // open pipe the waveguide sustains a free ~69 Hz oscillation at 6200-7100 rpm
                // that is no order of the engine (expect.py K3 -15.6 dB, rule -20; issue #145),
                // so the build stays as it was until that is understood
                collectors: vec![vec![1, 2, 3], vec![4, 5, 6]],
                collector_diameter_m: 0.05,
                tail_diameter_m: 0.065,
                tail_outlets: 1,
                ..base.exhaust.clone()
            },
            ..base
        };
        // no catalyst, no silencer: an open 65 mm pipe, as such builds run. The crackle a
        // straight pipe once had came from the intake port's coupling and the steepening
        // waveguide (FINDINGS 2026-10-31); a silencer then took the scream with it (1–4 kHz
        // 33 dB under the note, a bridge port's dyno pull has it 5 dB under). Length: ESTIMATE
        d.exhaust.after_collector = vec![crate::exhaust::Segment::Pipe {
            length_m: 1.3,
            diameter_m: 0.065,
        }];
        d
    }

    /// Subaru EJ25 flat-four (EJ251, Impreza 2.5 RS 1999–2005): 99.5 × 79 mm, 2457 cc,
    /// CR 10.0, 165 hp at 5600 rpm, 225 N·m at 4000, SOHC with four valves per cylinder; firing
    /// 1-3-2-4, cylinders 1 and 3 on one bank, 2 and 4 on the other (Subaru EJ engine,
    /// Wikipedia). Its unequal-length headers are what make the boxer's rumble.
    pub fn subaru_ej25() -> Self {
        Self {
            name: "Subaru EJ25 2.5 (flat-four)".into(),
            geometry: CylinderGeometry {
                bore_m: 0.0995,
                stroke_m: 0.079,
                // commonly quoted (not a factory document)
                rod_m: 0.1305,
                compression_ratio: 10.0,
                rotor: None,
            },
            cylinders: 4,
            firing_order: vec![1, 3, 2, 4],
            layout: Layout {
                bank_angle_deg: 180.0,
                banks: vec![vec![1, 3], vec![2, 4]],
            },
            // two 36 mm intake and two 31 mm exhaust valves as one equivalent each (√2·D);
            // lift a quarter of the equivalent's diameter, as for the K20A. Timing: Heywood's
            // typical road-engine values (IVO 10° BTDC, IVC 50° ABDC, EVO 50° BBDC, EVC
            // 10° ATDC). Valve sizes and timing: ESTIMATES
            intake_valve: ValveTiming {
                open_deg: 361.1,
                duration_deg: 217.8,
                max_lift_m: 0.0127,
                diameter_m: 0.0509,
                lift_exponent: crate::valve::LIFT_EXPONENT,
                high: None,
            },
            exhaust_valve: ValveTiming {
                open_deg: 141.1,
                duration_deg: 217.8,
                max_lift_m: 0.011,
                diameter_m: 0.0438,
                lift_exponent: crate::valve::LIFT_EXPONENT,
                high: None,
            },
            flywheel_inertia_kgm2: 0.15,
            plenum_volume_m3: 4.0e-3,
            throttle_diameter_m: 0.065,
            // the idle air every engine shares (`Engine::idle_base`)
            idle_throttle: 0.0,
            // a typical car idle (estimate)
            idle_rpm: 700.0,
            // The stock headers: each bank's pipes run to one collector under the engine, the
            // front cylinders' short, the rear's long (the unequal-length "UEL" headers). Base
            // length and the ±0.2 m spread: ESTIMATES (no drawing found); one 4-into-1
            // collector, its own tail pipe
            exhaust: ExhaustDef {
                primary_length_m: 0.8,
                primary_length_deviation_m: vec![-0.2, -0.2, 0.2, 0.2],
                ..ExhaustDef::default()
            },
            // runners Helmholtz-tuned near the 4000 rpm torque peak (Engelman): ESTIMATE
            intake: IntakeDef {
                model: IntakeModel::Fv,
                runner_length_m: 0.35,
                ..IntakeDef::default()
            },
            redline_rpm: 6200.0,
            // ESTIMATE: the 2.0 L presets' 60 N·m scaled by starter power, a 2.5 L engine's
            // gear-reduction starter of about 1.4 kW against the 2.0 L's 1.0 kW; with the 2.0 L's
            // 60 N·m the 2.5 L's compression held it at 5–11 rpm on the starter
            starter_torque_nm: 84.0,
            vehicle: crate::drivetrain::VehicleDef::inline4(),
            turbo: None,
            friction: crate::friction::FrictionDef {
                valvetrain: crate::friction::Valvetrain::SohcRockerArm,
                ..crate::friction::FrictionDef::default()
            },
            ..Self::single()
        }
        .with_road_exhaust()
    }

    /// The K20A as tuners build it for the VTEC scream (the user's wish, 2026-10-31: not a real
    /// engine's data): stiffer valve springs and a wilder VTEC lobe — a typical "stage 2"
    /// cam's lift and duration over the stock lobe — engaging earlier, revving to 9200 rpm.
    /// Everything else is the fitted stock engine.
    pub fn honda_k20a_tuned() -> Self {
        let mut d = Self::honda_k20a();
        d.name = "Honda K20A tuned (VTEC, 9200 rpm)".into();
        d.redline_rpm = 9200.0;
        if let Some(hi) = &mut d.intake_valve.high {
            // 12.65 → 13.4 mm per valve and ~12° more duration, 6° of it as earlier opening (a
            // sin² window's degrees: on the real flank, `crate::valve::from_sin2_window`, 10.9°
            // more opening 5.4° earlier)
            hi.max_lift_m *= 13.4 / 12.65;
            hi.open_deg -= 5.4;
            hi.duration_deg += 10.9;
        }
        if let Some(v) = &mut d.vtec {
            v.engage_rpm = 5500.0;
        }
        d
    }

    /// Honda K20C1 (Civic Type R, FK8): the K20A's block and head as fitted, turbocharged.
    /// Published: 1996 cc, 86 × 85.9 mm, CR 9.8, 320 PS (228 kW) at 6500 rpm, 400 N·m from 2500
    /// to 4500 rpm, 7000 rpm redline, a mono-scroll turbo with an electric wastegate (Honda
    /// press kit, 2017). Its exhaust VTEC is not modelled (the K20A's exhaust lobes are not
    /// either) and its intake keeps the K20A's low lobe; the integrated 4-into-1 manifold
    /// (ESTIMATE 0.25 m primaries) leads straight to the turbine. The turbine is its mean back
    /// pressure only: a pipe of its nozzle's bore in the line reflected the pulses back to the
    /// valves and cost a third of the power at 6500 rpm on top of that pressure (a turbine's
    /// measured transmission, Tiikoja et al. SAE 2011-01-1525, is not at hand).
    pub fn honda_k20c1() -> Self {
        let mut d = Self::honda_k20a();
        d.name = "Honda K20C1 2.0 turbo (Civic Type R)".into();
        d.geometry.stroke_m = 0.0859;
        d.geometry.compression_ratio = 9.8;
        d.redline_rpm = 7000.0;
        d.vtec = None;
        d.intake_valve.high = None;
        // its four tracts cast into one outlet in the head, of very uneven lengths (JE Pistons / 4
        // Piston Racing on the K20C1 head); ESTIMATE from the 94 mm bore pitch and 80 mm of port:
        // 93 mm inner, 162 mm outer (equal 0.25 m pipes put every pulse in phase: a whistle of
        // the firing harmonics at 1–1.6 kHz over 6000 rpm)
        d.exhaust.primary_length_m = 0.13;
        d.exhaust.primary_length_deviation_m = vec![0.032, -0.032, -0.032, 0.032];
        // direct injection (EngineLabs; Mountune's K20C1 data): the fuel goes into the cylinder,
        // no port wall holds a film of it (the K20A's port injection did)
        d.intake.film_fraction = 0.0;
        // the FK8's factory pipework is 57 mm ("standard pipework of just 57mm", Real Speed
        // Engineering, FK8 titanium exhaust); at the turbo's flow the K20A's 50 mm blew its
        // jet 30 % faster (jet noise ∝ u⁸: a hiss over 1 kHz the recordings do not have)
        d.exhaust.tail_diameter_m = 0.057;
        // the flow leaves through the silencer's tips, not one pipe: the outer two are straight
        // through (Honda's product planner, via Mod Bargains), 86 mm inside (Tomei). What bore
        // feeds them is not published, so ESTIMATE: two of the pipe's, the least they can be
        d.exhaust.tail_outlets = 2;
        // its manifold is one 4-into-1 cast in the head, not the K20A's 4-2-1
        let one = ExhaustDef::default();
        d.exhaust.collectors.clear();
        d.exhaust.merge = None;
        d.exhaust.collector_length_m = one.collector_length_m;
        d.exhaust.collector_diameter_m = one.collector_diameter_m;
        // the road exhaust's rule on the FK8's own pipe
        d = d.with_road_exhaust();
        let turbo = crate::turbo::TurboDef {
            // the gate holds 1.35 bar (19.6 psi), fitted to the published 400 N·m from 2500 to
            // 4500 rpm (398–421 here); the 23 psi commonly quoted for the FK8, not a factory
            // figure, held 448–461 once the valves sent their waves at the gas's own density
            // (2026-11-19). The turbine's and the gate's areas are ESTIMATES fitted to the
            // published torque (a small turbine for the low end, a large gate to hold it)
            wastegate_pa: 1.35e5,
            turbine_area_m2: 4.0e-4,
            wastegate_area_m2: 1.0e-3,
            // a larger compressor than the default's for 0.22 kg/s at peak power: the stock
            // MHI wheel's 58 mm exducer (an upgrade's 65 mm is "+7 mm over stock", Hybrid Racing,
            // MHI Stage 2 for FK8); ESTIMATE its 5 mm exit and its inducer at 0.7 of the exducer
            compressor_tip_diameter_m: 0.058,
            exit_width_m: 0.005,
            inducer_diameter_m: 0.0406,
            ..crate::turbo::TurboDef::default()
        };
        d.turbo = Some(turbo);
        d.vehicle = crate::drivetrain::VehicleDef::civic_type_r_fk8();
        d
    }

    /// Honda K20A (Integra Type R, DC5): the published engine, its unpublished geometry sized
    /// by physics like the LFA's.
    pub fn honda_k20a() -> Self {
        Self {
            // Honda K20A (Integra Type R, DC5): 1998 cc, 86 × 86 mm, CR 11.5, 220 PS at 8000 rpm,
            // 206 N·m at 7000 rpm, 8400 rpm redline, firing 1-3-4-2 (Honda K engine,
            // Wikipedia; JDM spec sheets). Rod 139 mm and valves 35/30 mm (two each) as
            // commonly quoted (not a factory document); the Mach-index sizing at 8000 rpm gives
            // 34.3 mm — the method agrees with the engine.
            name: "Honda K20A 2.0 (inline-4)".into(),
            geometry: CylinderGeometry {
                bore_m: 0.086,
                stroke_m: 0.086,
                rod_m: 0.139,
                compression_ratio: 11.5,
                rotor: None,
            },
            cylinders: 4,
            firing_order: vec![1, 3, 4, 2],
            layout: Layout::default(),
            // two 35 mm intake and two 30 mm exhaust valves as one equivalent each (√2·D);
            // lift a quarter of each valve's diameter, kept as the pair's curtain area. The
            // intake's VTEC lobe opens 36° longer and lifts 12.65/8.84 as far (K20A: low 244°,
            // 8.84 mm; VTEC 280°, 12.65 mm — motorreviewer, a secondary source), opening 18°
            // earlier. The real engine switches its exhaust lobes too; here they lost torque at
            // every speed (with friction by components and real gas properties, ≈ 20 N·m less at
            // 6000 rpm), so until a primary source gives their timing the exhaust keeps one lobe
            // (spec 2026-10-26).
            intake_valve: ValveTiming {
                open_deg: 352.3,
                duration_deg: 240.5,
                max_lift_m: 0.0124,
                diameter_m: 0.0495,
                lift_exponent: crate::valve::LIFT_EXPONENT,
                high: Some(crate::valve::CamLobe {
                    open_deg: 335.9,
                    duration_deg: 273.1,
                    max_lift_m: 0.017_74,
                }),
            },
            // exhaust EVO 39.5° BBDC, EVC 23° ATDC: fitted within the usual 35–70° / 5–40° to
            // the recordings' firing harmonics (stock DC5 and EP3 chassis dynos) and an onboard
            // DC5 pull's other orders, the power held in the published range (2026-10-31)
            exhaust_valve: ValveTiming {
                open_deg: 151.7,
                duration_deg: 220.0,
                max_lift_m: 0.0106,
                diameter_m: 0.0424,
                lift_exponent: crate::valve::LIFT_EXPONENT,
                high: None,
            },
            flywheel_inertia_kgm2: 0.15,
            plenum_volume_m3: 4.0e-3,
            throttle_diameter_m: 0.062,
            // the idle air every engine shares (`Engine::idle_base`)
            idle_throttle: 0.0,
            // a typical car idle (estimate)
            idle_rpm: 800.0,
            // The stock manifold is a cast 4-2-1: cylinders 1 and 4, 2 and 3 (360° apart) pair
            // into two secondaries that meet before the catalyst ([`Self::with_four_two_one`]).
            // Primaries 0.40 m and secondaries 0.60 m × 45 mm: no drawing found, so fitted within
            // a 4-2-1's usual proportions (primaries 0.30–0.45, secondaries 0.30–0.60 m swept on the
            // finite-volume exhaust, 2026-11-23) to the stock EP3 clip's firing line: a dip at
            // 5000 rpm, 2–13 dB over it from 5500 (the clip: 8–11 dB); 0.45 m read 7–15 dB and its
            // treble too periodic for the real clips (FINDINGS 2026-11-23). Shorter pairs put the other
            // pair's path, shut at a valve, on the 2nd order as a quarter-wave side branch at
            // 6000–7500 rpm; so did the 4-into-1 of 0.624 m
            // (`the_k20a_keeps_its_second_order_through_vtec`). Not equal-length:
            // ±4 cm, an ESTIMATE from the 2026-10 fit (identical primaries leave the orders
            // between the firing harmonics 10–20 dB under the recordings')
            exhaust: ExhaustDef {
                primary_length_m: 0.40,
                primary_length_deviation_m: vec![0.0224, -0.0336, 0.0084, 0.042],
                collector_length_m: 0.55,
                collector_diameter_m: 0.045,
                tail_length_m: 1.84,
                ..ExhaustDef::default()
            },
            // runners Helmholtz-tuned to the 7000 rpm torque peak (Engelman; 42 mm): 0.255 m,
            // stepped as 1D pipes from a plenum behind the single throttle (as on the K20A)
            intake: IntakeDef {
                model: IntakeModel::Fv,
                runner_length_m: 0.255,
                ..IntakeDef::default()
            },
            redline_rpm: 8400.0,
            starter_torque_nm: 60.0,
            vehicle: crate::drivetrain::VehicleDef::inline4(),
            turbo: None,
            // engages at 6000 rpm (Integra Type R DC5; Wikipedia, Honda K engine); its
            // hysteresis and the pedal it waits for are estimates (no factory figure found)
            vtec: Some(crate::valve::Vtec {
                engage_rpm: 6000.0,
                hysteresis_rpm: 300.0,
                min_throttle: 0.3,
            }),
            // VTC on the intake camshaft (Honda R&D Technical Review 12-2, 2000, Niizato &
            // Hayashi): VTEC by speed, VTC by load. Its range spans intake openings over ~60°
            // (Fig. 8): 50° here; the 30 °/s rate is a control limit (US 7,467,611). At full load
            // "VTC establishes the valve timing which will optimize the torque in response to
            // engine speed" (§6.1, p. 51): the full-load advances are this model's own torque optimum,
            // swept in 10° steps on the dyno (low lobe below 6000 rpm, VTEC lobe above). At light
            // load the cam advances for internal EGR (Fig. 4); those degrees are estimates.
            intake_phaser: Some(crate::valve::Phaser {
                range_deg: 50.0,
                rate_deg_s: 30.0,
                map: vec![
                    crate::valve::PhaserPoint {
                        rpm: 1000.0,
                        full_load_deg: 10.0,
                        no_load_deg: 0.0,
                    },
                    crate::valve::PhaserPoint {
                        rpm: 1500.0,
                        full_load_deg: 35.0,
                        no_load_deg: 9.0,
                    },
                    crate::valve::PhaserPoint {
                        rpm: 2000.0,
                        full_load_deg: 20.0,
                        no_load_deg: 18.0,
                    },
                    crate::valve::PhaserPoint {
                        rpm: 3000.0,
                        full_load_deg: 35.0,
                        no_load_deg: 35.0,
                    },
                    crate::valve::PhaserPoint {
                        rpm: 3500.0,
                        full_load_deg: 20.0,
                        no_load_deg: 33.0,
                    },
                    crate::valve::PhaserPoint {
                        rpm: 4000.0,
                        full_load_deg: 10.0,
                        no_load_deg: 31.0,
                    },
                    crate::valve::PhaserPoint {
                        rpm: 5000.0,
                        full_load_deg: 5.0,
                        no_load_deg: 28.0,
                    },
                    crate::valve::PhaserPoint {
                        rpm: 5500.0,
                        full_load_deg: 5.0,
                        no_load_deg: 26.0,
                    },
                    crate::valve::PhaserPoint {
                        rpm: 6000.0,
                        full_load_deg: 20.0,
                        no_load_deg: 24.0,
                    },
                    crate::valve::PhaserPoint {
                        rpm: 6500.0,
                        full_load_deg: 10.0,
                        no_load_deg: 23.0,
                    },
                    crate::valve::PhaserPoint {
                        rpm: 7500.0,
                        full_load_deg: 10.0,
                        no_load_deg: 20.0,
                    },
                    crate::valve::PhaserPoint {
                        rpm: 8000.0,
                        full_load_deg: 0.0,
                        no_load_deg: 20.0,
                    },
                ],
            }),
            // roller rocker arms on both camshafts (Niizato & Hayashi, Honda R&D Technical Review
            // 12-2, 2000, Fig. 13), four valves
            friction: crate::friction::FrictionDef {
                valvetrain: crate::friction::Valvetrain::DohcFingerFollower,
                roller_followers: true,
                ..crate::friction::FrictionDef::default()
            },
            ..Self::single()
        }
        .with_road_exhaust()
        .with_four_two_one(&[&[1, 4], &[2, 3]], 0.05)
    }

    /// Lexus LFA, Toyota 1LR-GUE: 4.8 L 72° V10, 88 × 79 mm, CR 12.0, even firing,
    /// 9,000 rpm redline (Toyota LR engine, Wikipedia; PistonHeads LFA spec sheet).
    /// Not public, estimated: rod length, cam timing, valve sizes (4 valves/cyl lumped into
    /// one equivalent valve each), inertia. Firing order: placeholder (Audi 5.2 V10 order),
    /// pending confirmation.
    pub fn lfa_v10() -> Self {
        Self {
            name: "Lexus LFA V10".into(),
            geometry: CylinderGeometry {
                bore_m: 0.088,
                stroke_m: 0.079,
                rod_m: 0.140,
                compression_ratio: 12.0,
                rotor: None,
            },
            cylinders: 10,
            firing_order: vec![1, 6, 5, 10, 2, 7, 3, 8, 4, 9],
            // 72° V10 (Toyota LR); cylinders 1–5 on one bank and 6–10 on the other, the
            // numbering the firing order 1-6-5-10-2-7-3-8-4-9 belongs to (it alternates the banks:
            // each one fires every 144°); banks as the collectors
            layout: Layout {
                bank_angle_deg: 72.0,
                banks: vec![vec![1, 2, 3, 4, 5], vec![6, 7, 8, 9, 10]],
            },
            // Valve sizes are not published: sized as the engine's designers would, from its
            // published rated speed. Intake: Heywood's Mach index Z = (B/D)²·S̄p/(Cᵢ·a) at its
            // knee, Z ≈ 0.6 (ICE Fundamentals §6.3.2; mean flow coefficient Cᵢ ≈ 0.35) at
            // 8700 rpm (S̄p = 22.91 m/s): one equivalent valve of 49.6 mm, two of 35.1 mm.
            // Exhaust ≈ 0.83 of the intake (Heywood §6.3: exhaust valves ~70 % of the intake
            // area): 41.2 mm. Lift: Heywood's maximum, about 12 % of the bore (ICE Fundamentals
            // §6.3), 10.56 mm on every valve (L/D 0.30 intake, 0.36 exhaust; the equivalent
            // valve's lift keeps the two valves' curtain area). A quarter of each valve's diameter,
            // where the curtain reaches the port, left the top 12 % short of the published power:
            // the flow area dwells at the port only past it (2026-11-24). Timing: Heywood's typical high-output values
            // (IVO 20° BTDC, IVC 70° ABDC); the exhaust's EVO 43° BBDC, EVC 23° ATDC fitted
            // within the usual 40–70° / 10–45° to the recordings' firing harmonics and the
            // patent's muffler response, the power held in the published range.
            combustion: Combustion::Spark,
            // That is the timing floored; the cams turn there on dual VVT-i (Toyota). At idle the
            // intake sits retarded and the exhaust advanced, so the valves barely overlap and
            // the charge is not half residual: the 1LR-GUE's ranges are not published, those
            // of Toyota's 1UR-FE V8 with the same system are taken (intake opening 18° ATDC to
            // 22° BTDC, 40°; exhaust closing 8° BTDC to 24° ATDC, 32°). The base here is the
            // intake fully retarded; the maps give the high-output timing whenever the pedal is
            // down and above 2000 rpm, and at a light-load idle open the intake 10° ATDC and
            // close the exhaust 3° ATDC (7° apart: an ESTIMATE inside those ranges). Rate: the
            // measured 0.6 s snap to 9000 rpm (see the test) leaves the cams no more than half a
            // second to reach the high-output timing, ≥ 60 °/s; 30 °/s took 0.73 s.
            // The cams themselves: Okamoto et al. (SAE 2011-01-2024) §9 credit the high end's
            // torque to a "rapid acceleration cam profile and high lift (thanks to very low
            // inertia valve train)" and the low end's to a "narrow camshaft working angle". The
            // flank: the fullest sin^n that leaves the seat at a finite speed, n = 1, on the
            // timing above: each window keeps its duration above a tenth of the lift and its
            // centre, as `crate::valve::from_sin2_window` does for sin^1.4 — (1 − 2x₀) is 0.7952
            // of a sin² window and 0.9362 of a sin¹ one, so the sin² windows (380° + 270°,
            // 137° + 246°) shrink to 0.8493 of themselves, opening 0.0753 of them later. Held
            // WOT against Fig. 22's 432 / 480 / 452 N·m at 3800 / 7000 / 8700 rpm: +4 / +2 /
            // −6 % (sin^1.4: +3 / +1 / −8 %, the top 8 % under the published 412 kW), 2026-11-26.
            intake_valve: ValveTiming {
                open_deg: 400.34,
                duration_deg: 229.32,
                max_lift_m: 0.01493,
                diameter_m: 0.0496,
                lift_exponent: 1.0,
                high: None,
            },
            exhaust_valve: ValveTiming {
                open_deg: 155.53,
                duration_deg: 208.93,
                max_lift_m: 0.01493,
                diameter_m: 0.0412,
                lift_exponent: 1.0,
                high: None,
            },
            vtec: None,
            intake_phaser: Some(crate::valve::Phaser {
                range_deg: 40.0,
                rate_deg_s: 60.0,
                map: vec![
                    crate::valve::PhaserPoint {
                        rpm: 1000.0,
                        full_load_deg: 40.0,
                        no_load_deg: 10.0,
                    },
                    crate::valve::PhaserPoint {
                        rpm: 2000.0,
                        full_load_deg: 40.0,
                        no_load_deg: 40.0,
                    },
                ],
            }),
            exhaust_phaser: Some(crate::valve::Phaser {
                range_deg: 32.0,
                rate_deg_s: 60.0,
                map: vec![
                    crate::valve::PhaserPoint {
                        rpm: 1000.0,
                        full_load_deg: 0.0,
                        no_load_deg: 20.0,
                    },
                    crate::valve::PhaserPoint {
                        rpm: 2000.0,
                        full_load_deg: 0.0,
                        no_load_deg: 0.0,
                    },
                ],
            }),
            spark_advance_deg: 28.0,
            burn_duration_deg: 45.0,
            // from the measured unloaded snap, idle to 9000 rpm in 0.6 s (see the test)
            flywheel_inertia_kgm2: 0.28,
            plenum_volume_m3: 8.0e-3,
            // Ten individual throttle bodies of the runner's 45 mm bore, as one total bore:
            // √10 · 45 mm.
            throttle_diameter_m: 0.045 * std::f64::consts::SQRT_2 * 5f64.sqrt(),
            // the idle air every engine shares (`Engine::idle_base`)
            idle_throttle: 0.0,
            // no published figure; a typical high-revving V10 idle (estimate)
            idle_rpm: 900.0,
            // Equal-length primaries, one 5-into-1 collector per bank and an equal-length dual
            // system (Toyota, LFA press release, 2009-10-21; ja.wikipedia "トヨタ・LRエンジン").
            // Primary length not published: the second return of the blowdown's reflection
            // reaches the port at the overlap at the 8700 rpm power peak — 2·(2L)/c = (360° −
            // EVO)/(6N) with c ≈ 600 m/s in ~900 K gas (Blair, Design and Simulation of
            // Four-Stroke Engines, ch. 6): L ≈ 0.675 m. The shut primaries' zeros on the flow
            // the collector passes, odd multiples of c/4L (c ≈ 585 m/s in them at full load),
            // place it: the exterior recordings keep the firing line steady from 5500 to
            // 8000 rpm and the 2nd harmonic 13–25 dB under it from 6400 to 8000, so the third
            // zero sits above ≈ 8400 rpm (L ≤ 0.625 m); 0.60 m puts it at 8800 (the 0.8 m fit of
            // 2026-10-30, made while the open trumpets masked the exhaust's firing line, put it
            // at 7000–7500, the LFA's "viento"; `the_lfa_firing_tone_holds_its_share_…`).
            // Bores estimated.
            exhaust: ExhaustDef {
                primary_length_m: 0.60,
                primary_diameter_m: 0.042,
                collectors: vec![vec![1, 2, 3, 4, 5], vec![6, 7, 8, 9, 10]],
                collector_length_m: 0.4725,
                collector_diameter_m: 0.065,
                // the banks' lines are equal "within 500 mm" (JP 2008-180136 A): 7 cm is an ESTIMATE
                // inside that bound, from the fit. Identical lines cancel the half orders where
                // the banks meet (held 6700 WOT: order 5 at −35 dB vs the dyno clip's −14.5)
                collector_extra_length_m: vec![0.0, 0.07],
                // the equal-length primaries as built: ±3 cm (σ 1.8 cm), an ESTIMATE. Identical
                // ones leave the cycle orders between the firing harmonics 8–12 dB under the dyno
                // clip's (−19…−26 dB re H1) and its half orders 6 dB over; these bring both to it
                // (held through the gears: half orders −7 dB, floor −21 dB) and were picked by ear
                primary_length_deviation_m: vec![
                    0.016, -0.024, 0.006, 0.030, -0.012, -0.018, 0.022, -0.004, 0.010, -0.026,
                ],
                // the bank line below, catalyst to muffler (the last pipe refitted with the gas
                // at its own temperature: hotter gas carries sound faster, the same delays ask
                // for a longer pipe; 2026-10-31)
                tail_length_m: 0.50 + 0.25 + 1.13,
                tail_diameter_m: 0.070,
                tail_outlets: 1,
                // Sport muffler with bypass valves: less damping than a road car.
                muffler_transmission: 1.0,
                model: ExhaustModel::Waveguide,
                muffler_volume_m3: 0.010,
                muffler_packing: crate::lining::Packing::default(),
                // the tips sit together in the centre of the rear diffuser: one outlet
                tail_spacing_m: 0.0,
                // Each bank keeps its own line to the main muffler: close-coupled catalyst, pipe,
                // sub muffler, pipe (Torimoto & Mabuchi, JP 2008-180136 A; Lexus' "full dual
                // pipes" drawing; EPC 17410: two parallel pipes in one part). Lengths: ESTIMATE,
                // scaled off the Lexus drawing against the engine-to-tail distance (≈ 2.1 m
                // catalyst to muffler, the sub muffler ≈ 0.38 m a third of the way). The sub
                // muffler "takes the higher orders, mainly the 6th and above" (JP 2008-169751 A,
                // ¶0041; Fig. 7A: after it the 5th stands out as a peak): its size and packing
                // are not published. By the 2D model (`silencer2d`) a packed can of 0.38 m over
                // a 76 mm shell (a thin layer round the 70 mm pipe) passes the firing harmonics
                // up to the 5th at the recordings' 8000 rpm (≤ 4 dB to 2.1 kHz, 8 at 3.5) and
                // takes 18–27 dB from 5.6 to 8 kHz. A 105 mm shell (the road silencers'
                // smallest) took the H3 and H4 the car keeps 10–25 dB under its recordings
                // (2026-11-20, "le falta algún armónico"); 120 mm cut H2–H6 (FACTS). Behind
                // Okamoto's catalyst can it still took the 4th–6th 10 dB under the dyno clips;
                // fitted (2026-11-26, the user: fit it to the recordings' orders with the
                // patent's 6th-and-above): 0.25 m, the 1 m pipe after it 0.13 m longer.
                after_collector: vec![
                    crate::exhaust::Segment::Pipe {
                        length_m: 0.50,
                        diameter_m: 0.070,
                    },
                    crate::exhaust::Segment::Muffler {
                        length_m: 0.25,
                        diameter_m: 0.076,
                        tube_diameter_m: 0.070,
                        packing_resistivity: crate::lining::Packing::default().flow_resistivity,
                        packing_porosity: crate::lining::Packing::default().porosity,
                    },
                    crate::exhaust::Segment::Pipe {
                        length_m: 1.13,
                        diameter_m: 0.070,
                    },
                ],
                steepening: true,
                // each pipe's gas at its own temperature (the LFA's refit with it on: harmonics
                // H2–H4 1.5 dB from the dyno clips; the user chose it by ear, 2026-10-31)
                gas_temperature: true,
                // Both banks run into one rear muffler and leave through three tips together
                // (Okamoto et al., SAE 2011-01-2024, Fig. 19; Toyota EPC 17410/17430): a Y into
                // an 85 mm pipe, a transverse titanium muffler whose valve opens above 3000 rpm
                // (Lexus UK "Sounds Spectacular"; Torque.com.sg) so the gas goes straight from
                // the centre chamber to the tips, else round the end chambers. Bank pipes 70 mm,
                // centre pipe 85 mm, tips ≈ 105 mm outside (press summary the user found,
                // 2026-10-28). Chamber and tube sizes: ESTIMATE from the Motor-Fan cutaway's
                // proportions against the 85 mm inlet.
                // The muffler as patented (JP 2008-169751 A, Figs. 1–5): the banks' two inlets
                // join (38); the valve (46) opens a straight pipe (44) into a spherical final
                // chamber (30), else the gas goes round the inlet chamber (28), the side
                // chambers (32, 34) and their tubes (36) into it; the final chamber feeds three
                // tips, two short above and a lower one at least twice as long whose part inside
                // the chamber is wrapped in glass wool (cutting it above ≈ 1 kHz).
                merge: Some(crate::exhaust::Merge {
                    segments: vec![Segment::Pipe {
                        length_m: 0.15625,
                        diameter_m: 0.085,
                    }],
                    // three tips of 80 mm bore inside the 105 mm trims: their area as one. The
                    // bore and the tips' lengths are unpublished: fitted (user, 2026-11-25)
                    // within 55–80 mm and a scale of Fig. 1's lengths, to the exterior
                    // recordings' wind (the jet goes as d^−13 at a given flow) and the patent's
                    // measured Fig. 8 (FACTS 2026-11-25); the bore sits at the range's top
                    outlet_diameter_m: 0.080 * 3f64.sqrt(),
                    bypass: Some(crate::exhaust::Bypass {
                        closed: vec![
                            // inlet chamber (28)
                            Segment::Muffler {
                                length_m: 0.20,
                                diameter_m: 0.22,
                                tube_diameter_m: 0.0,
                                packing_resistivity: 0.0,
                                packing_porosity: 1.0,
                            },
                            Segment::Pipe {
                                length_m: 0.30,
                                diameter_m: 0.04125,
                            },
                            Segment::Muffler {
                                length_m: 0.12,
                                diameter_m: 0.22,
                                tube_diameter_m: 0.0,
                                packing_resistivity: 0.0,
                                packing_porosity: 1.0,
                            },
                            Segment::Pipe {
                                length_m: 0.55,
                                diameter_m: 0.04125,
                            },
                            Segment::Muffler {
                                length_m: 0.12,
                                diameter_m: 0.22,
                                tube_diameter_m: 0.0,
                                packing_resistivity: 0.0,
                                packing_porosity: 1.0,
                            },
                            Segment::Pipe {
                                length_m: 0.30,
                                diameter_m: 0.04125,
                            },
                        ],
                        open: vec![Segment::Pipe {
                            length_m: 0.1625,
                            diameter_m: 0.085,
                        }],
                        // final chamber (30): a sphere of ≈ 0.30 m (ESTIMATE, the patent's Fig. 1
                        // against tips first taken as 60 mm) as a cylinder of its volume
                        // carried as its published loss (JP 2008-169751 A, Fig. 6), which no 1D
                        // chamber gives (`Segment::Measured`)
                        tips: vec![Segment::Measured {
                            length_m: 0.25,
                            bore_m: 0.085,
                            transmission_loss_db: vec![
                                [50.0, 8.0],
                                [100.0, 15.0],
                                [150.0, 17.5],
                                [200.0, 18.5],
                                [300.0, 20.0],
                                [500.0, 21.0],
                                [700.0, 20.5],
                                [1000.0, 19.0],
                            ],
                        }],
                        // Fig. 1's proportion (L₂ ≈ 2.9·L₁ outside the chamber; the claim: L₂ ≥ 2·L₁)
                        // at 2.25 times the scale first read off it (fitted, above: the long tip
                        // has to cut the 1st order at ≈ 4800 rpm against the short pair and keep
                        // the 2nd, Fig. 8; refitted 2026-11-26 behind the catalyst can and the
                        // sub muffler, against the recordings' steady firing line and the
                        // crescendo: ×2 left a 7500 rpm hole, ×2.5 one at 8200), 80 mm bores
                        // (above); the lower one packed along its part inside the final chamber
                        // (56, 58: about half of it in Fig. 1)
                        outlets: vec![
                            vec![Segment::Pipe {
                                length_m: 0.2925,
                                diameter_m: 0.080,
                            }],
                            vec![Segment::Pipe {
                                length_m: 0.2925,
                                diameter_m: 0.080,
                            }],
                            vec![
                                Segment::Muffler {
                                    length_m: 0.27,
                                    diameter_m: 0.10,
                                    tube_diameter_m: 0.080,
                                    packing_resistivity: 16_000.0,
                                    packing_porosity: 0.95,
                                },
                                Segment::Pipe {
                                    length_m: 0.50625,
                                    diameter_m: 0.080,
                                },
                            ],
                        ],
                        // the small holes into the side chambers: ESTIMATE, a typical
                        // perforated baffle's open area
                        baffle_open_area: 0.03,
                        open_rpm: 3000.0,
                        // a vacuum diaphragm actuator: ESTIMATE
                        travel_s: 0.3,
                        // a butterfly's running clearance round its 85 mm disc
                        valve_clearance_m: crate::exhaust::BUTTERFLY_CLEARANCE_M,
                        // the titanium silencer's wall over its inlet chamber: 1 mm of
                        // titanium (4510 kg/m³; thickness ESTIMATE, a single-skin shell), the
                        // chamber's side π·0.22·0.20 m
                        shell_thickness_m: 0.001,
                        shell_density_kg_m3: 4510.0,
                        shell_area_m2: std::f64::consts::PI * 0.22 * 0.20,
                        // what moves its volume: the cylinder breathing against its hoop
                        // stiffness, first resonant at the ring frequency f = c_L/(2πR), c_L =
                        // √(E/(ρ(1 − ν²))) = √(105 GPa/(4510·(1 − 0.34²))) = 5130 m/s for
                        // commercially pure titanium, R = 0.11 m: 7420 Hz (Fahy & Gardonio,
                        // *Sound and Structural Vibration*, §2.10; Leissa, *Vibration of Shells*).
                        // Below it the wall is stiffness-held and pushes little air. (A 300 Hz
                        // panel resonance fitted to the 6700 rpm dyno lows rang the silencer at
                        // the 3000 rpm firing order, 18 dB over the tail, and the orders' guard
                        // stands better without it: 9.6 dB against 9.9.)
                        shell_resonance_hz: 7420.0,
                    }),
                }),
            },
            // Ten ITBs (Toyota). Runner length not published: Helmholtz-tuned to the torque peak
            // (Engelman: f = (a/2π)·√(A/(L·V)), V = V_d/2·(r + 1)/(r − 1), tuned at twice the
            // revolution frequency at 6800 rpm, 226.7 Hz; 45 mm bore): L = 0.325 m. (The fit to
            // the recordings liked 0.45 m, which tunes the peak to 5000 rpm and the power to
            // 6500: not the published curve.) The ten trumpets draw from one surge tank on
            // top of the V (`AirboxDef::lfa_v10_estimate`), whose ducts pass little of the
            // firing order (−24 dB at 558 Hz, FINDINGS 2026-10-29). Left out from 2026-10-30
            // (it costs 12 hp at the top, and the render then sounded the same without it),
            // the bare trumpets' tone came to drown the tips by 12 dB at 8000 rpm behind the
            // car; with the tank the orders and floor between the firing harmonics read within
            // 2 dB of four recordings of the car (FINDINGS 2026-11-20).
            intake: IntakeDef {
                model: IntakeModel::Fv,
                runner_length_m: 0.325,
                runner_diameter_m: 0.045,
                individual_throttles: true,
                airbox: Some(crate::intake_fv::AirboxDef::lfa_v10_estimate()),
                // no rule-sized air cleaner on top of the tank: the tank is the car's own box
                air_cleaner: crate::air_cleaner::AirCleanerDef {
                    fitted: false,
                    ..crate::air_cleaner::AirCleanerDef::default()
                },
                ..IntakeDef::default()
            },
            redline_rpm: 9000.0,
            starter_torque_nm: 150.0,
            // DOHC, four titanium valves a cylinder; Toyota has not published the valve drive, so
            // the usual bucket tappets
            friction: crate::friction::FrictionDef {
                // Ti-6Al-4V
                valve_density_kg_m3: 4430.0,
                ..crate::friction::FrictionDef::default()
            },
            sound: SoundDef::default(),
            overrun_fuel_cut_rpm: 1500.0,
            // Okamoto et al., SAE 2011-01-2024, Table 1: red zone 9000 rpm, shutoff 9500
            shutoff_rpm: 9500.0,
            exhaust_reverse_cd_ratio: 0.75,
            vehicle: crate::drivetrain::VehicleDef::lfa_v10(),
            turbo: None,
        }
        // its own bank lines (above), its catalyst can first
        .with_lfa_catalysts()
    }

    /// Flat-plane V8 after the Ferrari F136 F (458 Italia): 4,497 cc from 94 × 81 mm,
    /// 12.5:1, 570 PS at 9,000 rpm, 540 N·m at 6,000 (Ferrari press kit). The flat crank
    /// fires the banks alternately (1-5-3-7-4-8-2-6, banks 1–4 and 5–8): each bank is an
    /// even-firing inline-4, its order-4 pulses half a period from the other bank's, so order
    /// 8 dominates (the high, clean scream). Not public, estimated: rod, cams, valve sizes
    /// (4 valves lumped into one), exhaust lengths, inertia.
    pub fn flatplane_v8() -> Self {
        Self {
            name: "Flat-plane V8 4.5".into(),
            geometry: CylinderGeometry {
                bore_m: 0.094,
                stroke_m: 0.081,
                rod_m: 0.140,
                compression_ratio: 12.5,
                rotor: None,
            },
            cylinders: 8,
            firing_order: vec![1, 5, 3, 7, 4, 8, 2, 6],
            layout: Layout {
                bank_angle_deg: 90.0,
                banks: vec![vec![1, 2, 3, 4], vec![5, 6, 7, 8]],
            },
            combustion: Combustion::Spark,
            intake_valve: ValveTiming {
                open_deg: 352.5,
                duration_deg: 245.0,
                max_lift_m: 0.0115,
                diameter_m: 0.050,
                lift_exponent: crate::valve::LIFT_EXPONENT,
                high: None,
            },
            exhaust_valve: ValveTiming {
                open_deg: 137.3,
                duration_deg: 240.5,
                max_lift_m: 0.0105,
                diameter_m: 0.043,
                lift_exponent: crate::valve::LIFT_EXPONENT,
                high: None,
            },
            vtec: None,
            intake_phaser: None,
            exhaust_phaser: None,
            spark_advance_deg: 28.0,
            burn_duration_deg: 45.0,
            // a light, high-revving car engine: the LFA's class
            flywheel_inertia_kgm2: 0.2,
            plenum_volume_m3: 7.0e-3,
            throttle_diameter_m: 0.095,
            // the idle air every engine shares (`Engine::idle_base`)
            idle_throttle: 0.0,
            // a flat-plane supercar idle (estimate)
            idle_rpm: 1000.0,
            // One 4-into-1 per bank, short primaries for the top end, two tails.
            exhaust: ExhaustDef {
                primary_length_m: 0.45,
                primary_diameter_m: 0.042,
                collectors: vec![vec![1, 2, 3, 4], vec![5, 6, 7, 8]],
                collector_length_m: 0.3,
                collector_diameter_m: 0.065,
                collector_extra_length_m: Vec::new(),
                primary_length_deviation_m: Vec::new(),
                tail_length_m: 1.3,
                tail_diameter_m: 0.065,
                tail_outlets: 1,
                muffler_transmission: 1.0,
                model: ExhaustModel::Waveguide,
                muffler_volume_m3: 0.010,
                muffler_packing: crate::lining::Packing::default(),
                // the tips sit together in the centre (458 Italia)
                tail_spacing_m: 0.25,
                after_collector: Vec::new(),
                steepening: true,
                gas_temperature: false,
                merge: None,
            },
            intake: IntakeDef::default(),
            redline_rpm: 9000.0,
            starter_torque_nm: 150.0,
            // DOHC, four valves a cylinder; valve drive not published (bucket tappets assumed)
            friction: crate::friction::FrictionDef::default(),
            sound: SoundDef::default(),
            overrun_fuel_cut_rpm: 1500.0,
            shutoff_rpm: 0.0,
            exhaust_reverse_cd_ratio: 0.75,
            vehicle: crate::drivetrain::VehicleDef::flatplane_v8(),
            turbo: None,
        }
        .with_road_exhaust()
    }

    /// Cross-plane V8 after the GM LS3 (C6 Corvette): 6,162 cc from 103.25 × 92 mm, 10.7:1,
    /// 2 valves (55 / 40.4 mm, 14 mm lift), 6.098 in rods, 430 hp at 5,900 rpm, 575 N·m at
    /// 4,600, 6,600 rpm (GM Performance Parts LS3 spec). Fires 1-8-7-2-6-5-4-3 with the odd
    /// cylinders on the left bank: 90° apart overall, 90/180/180/270 within each bank — the
    /// uneven bank pulses are the burble. Estimated: cam timing, exhaust, inertia.
    pub fn crossplane_v8() -> Self {
        Self {
            name: "Cross-plane V8 6.2".into(),
            geometry: CylinderGeometry {
                bore_m: 0.10325,
                stroke_m: 0.092,
                rod_m: 0.1549,
                compression_ratio: 10.7,
                rotor: None,
            },
            cylinders: 8,
            firing_order: vec![1, 8, 7, 2, 6, 5, 4, 3],
            layout: Layout {
                bank_angle_deg: 90.0,
                banks: vec![vec![1, 3, 5, 7], vec![2, 4, 6, 8]],
            },
            combustion: Combustion::Spark,
            intake_valve: ValveTiming {
                open_deg: 361.6,
                duration_deg: 226.9,
                max_lift_m: 0.014,
                diameter_m: 0.055,
                lift_exponent: crate::valve::LIFT_EXPONENT,
                high: None,
            },
            exhaust_valve: ValveTiming {
                open_deg: 141.6,
                duration_deg: 226.9,
                max_lift_m: 0.0138,
                diameter_m: 0.0404,
                lift_exponent: crate::valve::LIFT_EXPONENT,
                high: None,
            },
            vtec: None,
            intake_phaser: None,
            exhaust_phaser: None,
            spark_advance_deg: 26.0,
            burn_duration_deg: 50.0,
            // heavy cross-plane counterweights and a street clutch: the top of the range
            flywheel_inertia_kgm2: 0.25,
            plenum_volume_m3: 6.0e-3,
            throttle_diameter_m: 0.090,
            // a 6.2 L on LS friction needs more bypass air (0.3 % stalls; 0.65 % idles ~1050)
            // the idle air every engine shares (`Engine::idle_base`)
            idle_throttle: 0.0,
            // a pushrod V8 idle (estimate)
            idle_rpm: 700.0,
            // One 4-into-1 per bank, dual exhaust.
            exhaust: ExhaustDef {
                primary_length_m: 0.75,
                primary_diameter_m: 0.044,
                collectors: vec![vec![1, 3, 5, 7], vec![2, 4, 6, 8]],
                collector_length_m: 0.3,
                collector_diameter_m: 0.075,
                collector_extra_length_m: Vec::new(),
                primary_length_deviation_m: Vec::new(),
                tail_length_m: 2.0,
                tail_diameter_m: 0.065,
                tail_outlets: 1,
                muffler_transmission: 1.0,
                model: ExhaustModel::Waveguide,
                muffler_volume_m3: 0.012,
                muffler_packing: crate::lining::Packing::default(),
                // two tips each side (C6 Corvette)
                tail_spacing_m: 1.1,
                after_collector: Vec::new(),
                steepening: true,
                gas_temperature: false,
                merge: None,
            },
            intake: IntakeDef::default(),
            redline_rpm: 6600.0,
            starter_torque_nm: 200.0,
            // pushrods, hydraulic roller lifters, two valves (GM LS3)
            friction: crate::friction::FrictionDef {
                valvetrain: crate::friction::Valvetrain::Ohv,
                roller_followers: true,
                valves_per_cylinder: 2,
                ..crate::friction::FrictionDef::default()
            },
            sound: SoundDef::default(),
            overrun_fuel_cut_rpm: 1300.0,
            shutoff_rpm: 0.0,
            exhaust_reverse_cd_ratio: 0.75,
            vehicle: crate::drivetrain::VehicleDef::crossplane_v8(),
            turbo: None,
        }
        .with_road_exhaust()
    }

    /// The ECU's spark advance (° BTDC) for a flame `flame_ratio` times as long in crank angle as
    /// at the reference state ([`flame_ratio`]): MBT timing puts the half-burned point a fixed
    /// [`CA50_ATDC_DEG`] after top centre (Heywood, *ICE Fundamentals*, §9.2.2), and spark to
    /// half-burned (delay + Wiebe 50 %) scales with the flame, so the advance is
    /// (`spark_advance_deg` + CA50)·ratio − CA50, `spark_advance_deg` being the reference's;
    /// within ±[`MAX_SPARK_ADVANCE_DEG`], as far as an ignition map reaches.
    /// Each chamber's cycle angle per shaft angle: 1 for pistons, ⅔ for a Wankel (its chamber
    /// completes four strokes in three turns of the eccentric shaft; Heywood 2nd ed. §1.8).
    pub fn chamber_ratio(&self) -> f64 {
        if self.geometry.rotor.is_some() {
            2.0 / 3.0
        } else {
            1.0
        }
    }

    pub fn spark_advance_for(&self, flame_ratio: f64) -> f64 {
        ((self.spark_advance_deg + CA50_ATDC_DEG) * flame_ratio - CA50_ATDC_DEG)
            .clamp(-MAX_SPARK_ADVANCE_DEG, MAX_SPARK_ADVANCE_DEG)
    }

    /// A road car's exhaust after each collector from one rule for every car
    /// ([`crate::exhaust::road_exhaust`]): a close-coupled catalyst and silencers of ten times
    /// the collector's swept volume, on the car's own pipe. With the finite-volume pipes and
    /// the free tail jet it reads the 2nd order of Davies & Holland's production car (1999,
    /// Fig. 1(c)) from 4500 to 6000 rpm (`a_production_exhaust_keeps_the_second_order_of_davies_from_4500_to_6000`).
    fn with_road_exhaust(mut self) -> Self {
        let branches = self.exhaust.groups(self.cylinders).len().max(1);
        self.exhaust.after_collector = crate::exhaust::road_exhaust(
            self.displacement_m3() / branches as f64,
            self.exhaust.tail_diameter_m,
        );
        self
    }

    /// The LFA's catalyst can first in each bank line ([`crate::exhaust::lfa_catalyst_can`]),
    /// the pipe after it shortened so the line still reaches its sub muffler where a 0.13 m
    /// brick and that pipe did.
    fn with_lfa_catalysts(mut self) -> Self {
        let can = crate::exhaust::lfa_catalyst_can(self.exhaust.tail_diameter_m);
        let long: f64 = can
            .iter()
            .map(|s| match s {
                crate::exhaust::Segment::Pipe { length_m, .. }
                | crate::exhaust::Segment::Catalyst { length_m, .. } => *length_m,
                _ => 0.0,
            })
            .sum();
        if let Some(crate::exhaust::Segment::Pipe { length_m, .. }) =
            self.exhaust.after_collector.first_mut()
        {
            *length_m = ((*length_m - (long - 0.13)) * 1e4).round() / 1e4;
        }
        self.exhaust.after_collector.splice(0..0, can);
        self
    }

    /// A 4-2-1 (or any staged) manifold: the primaries of each group meet in its secondary
    /// (`collector_length_m` × `collector_diameter_m`, then `secondary_tail_m` more of it), the
    /// secondaries in one pipe that carries the designed path to the open end
    /// ([`crate::exhaust::Merge`]). The path is the one built for the whole engine, so call it
    /// after `with_road_exhaust` on a single collector.
    fn with_four_two_one(mut self, groups: &[&[usize]], secondary_tail_m: f64) -> Self {
        let path = std::mem::take(&mut self.exhaust.after_collector);
        self.exhaust.collectors = groups.iter().map(|g| g.to_vec()).collect();
        self.exhaust.after_collector = vec![crate::exhaust::Segment::Pipe {
            length_m: secondary_tail_m,
            diameter_m: self.exhaust.collector_diameter_m,
        }];
        self.exhaust.merge = Some(crate::exhaust::Merge {
            segments: path,
            outlet_diameter_m: self.exhaust.tail_diameter_m,
            bypass: None,
        });
        self
    }

    /// `n` cylinders, the rest rebuilt so it stays one engine: an even firing order; a V keeps
    /// two banks, the first half on one and the second on the other (the numbering the
    /// default orders alternate between), at the even-firing angle 720°/n (two pistons on each
    /// crankpin), each bank on its own collector if they had one each; an inline engine keeps
    /// its single collector.
    pub fn set_cylinders(&mut self, n: usize) {
        self.cylinders = n;
        self.firing_order = crate::config::default_firing_order(n);
        if self.layout.banks.len() == 2 && n >= 2 {
            let half = n / 2;
            self.layout.banks = vec![(1..=half).collect(), (half + 1..=n).collect()];
            if n.is_multiple_of(2) {
                self.layout.bank_angle_deg = 720.0 / n as f64;
            }
            if self.exhaust.collectors.len() == 2 {
                self.exhaust.collectors = self.layout.banks.clone();
            }
        } else {
            self.exhaust.collectors.clear();
        }
    }

    pub fn displacement_m3(&self) -> f64 {
        self.geometry.displacement() * self.cylinders as f64
    }

    /// Crank angle (deg, within 720) at which each cylinder's cycle starts, in cylinder order.
    pub fn phase_offsets_deg(&self) -> Vec<f64> {
        let n = self.cylinders.max(1);
        let order: Vec<usize> = if self.firing_order.len() == n {
            self.firing_order.clone()
        } else {
            crate::config::default_firing_order(n)
        };
        let mut offsets = vec![0.0; n];
        for (slot, &cyl) in order.iter().enumerate() {
            if (1..=n).contains(&cyl) {
                offsets[cyl - 1] = slot as f64 * 720.0 / n as f64;
            }
        }
        offsets
    }
}

/// Driver inputs, set every block from the UI.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Controls {
    /// 0..=1 pedal.
    pub throttle: f64,
    pub ignition: bool,
    pub starter: bool,
    /// External load torque on the crank, N·m (positive opposes rotation).
    pub load_torque_nm: f64,
    /// Dyno speed hold: when set, crank speed is forced to this rpm.
    pub hold_rpm: Option<f64>,
    /// Inertia the crank drags along on top of the flywheel, kg·m² (e.g. the car reflected
    /// through a locked clutch, see `drivetrain`). Default 0.
    pub extra_inertia_kgm2: f64,
    /// Share of the engine's torque the gearbox asks the ECU to take away, 0..=1 (a shift's
    /// torque intervention), on both of its channels (Bosch, *Gasoline Engine Management*,
    /// torque structure): the air channel closes the electronic throttle to the pedal less
    /// that share, and the crank-synchronous one retards the spark meanwhile ([`retard_for`],
    /// [`MAX_RETARD_DEG`]). A full cut asks for no torque: a closed throttle at speed, which
    /// the overrun cut-off answers by cutting the fuel. Default 0.
    pub torque_cut: f64,
}

impl Default for Controls {
    fn default() -> Self {
        Self {
            throttle: 0.0,
            ignition: true,
            starter: false,
            load_torque_nm: 0.0,
            hold_rpm: None,
            extra_inertia_kgm2: 0.0,
            torque_cut: 0.0,
        }
    }
}

/// Public read-only view of one cylinder, for drawing.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CylinderView {
    pub cycle_deg: f64,
    pub piston_m: f64,
    pub pressure_pa: f64,
    pub temperature_k: f64,
    pub intake_lift_m: f64,
    pub exhaust_lift_m: f64,
    pub burning: bool,
}

/// Ignition delay between spark and the start of the Wiebe burn, degrees.
const IGNITION_DELAY_DEG: f64 = 5.0;
/// Half-burned point of an MBT-timed burn, ° after top centre (Heywood §9.2.2: 8–10°).
const CA50_ATDC_DEG: f64 = 8.0;
/// Furthest an ignition map advances or retards the spark, ° (production maps stay within
/// about 50° BTDC; Bosch, *Gasoline Engine Management*, "ignition map").
const MAX_SPARK_ADVANCE_DEG: f64 = 50.0;
/// Combustion efficiency of a spark-ignition engine at stoichiometric: 95–98 % of the fuel's
/// heating value is released (Heywood, *ICE Fundamentals*, §3.5.5, Fig. 3-9). It was a lumped
/// 0.85 while the residual gas counted as fresh charge; burning only the fresh charge, the
/// LFA makes 494 N·m against the published 480.
const COMBUSTION_EFFICIENCY: f64 = 0.96;
/// Cycle-to-cycle variation of released energy (±), drives the "lumpy" idle.
/// σ of the equivalence ratio near the plug each cycle, relative: 2–6 % (Heywood Fig. 9-34a).
const PHI_DISPERSION: f64 = 0.04;
/// σ of the residual fraction near the plug each cycle, relative: the CO₂ scatter of Heywood
/// Fig. 9-34b (≈ ±0.35 in ≈ 4 % CO₂).
const RESIDUAL_DISPERSION: f64 = 0.09;
/// σ of the turbulence intensity at the plug each cycle, relative. During compression the
/// cycle-by-cycle variation of the mean flow at a point is comparable in magnitude to the
/// turbulence intensity itself (Heywood §8.2, Fig. 8-9), and it carries the early flame kernel
/// (Ozdor, Dulger & Sher 1994: the kernel's development dominates cyclic variability). Its size is
/// set where the burn angles' σ comes out at Heywood's measured share of their mean, about 0.12 for
/// both the flame-development and the rapid-burning angle over many chambers and conditions
/// (Fig. 9-35), with the A/F and residual draws above.
const TURBULENCE_DISPERSION: f64 = 0.175;
/// σ of how much each cylinder breathes apart from the others, fixed: "typically a few
/// percent" (Heywood §9.4.2, §7.6).
const CYLINDER_IMBALANCE: f64 = 0.02;
/// σ of the charge a cylinder burns each cycle, relative: the "cyclic cylinder fuel and air
/// charging variations" of Heywood §9.4.1–9.4.2. Soltau (*Proc. IMechE (AD)* 1960–61 no. 2,
/// Table 4: wide-open throttle, 2000 rev/min, A/F 14, ten consecutive cycles) measured the
/// i.m.e.p. varying by a mean deviation of 1.18–1.53 %, σ = 1.2533 × that = 1.48–1.92 % for a
/// normal spread. Near MBT the burn's timing moves the work little (the model: 0.3 %), so the
/// charge carries the rest, √(1.7² − 0.3²) ≈ 1.7 %.
const CHARGE_DISPERSION: f64 = 0.017;
const WALL_TEMP_K: f64 = 400.0;
const AMBIENT_K: f64 = 300.0;
const DISCHARGE_CD: f64 = 0.8;
const TORQUE_AVG_TAU_S: f64 = 0.15;
/// Effective ring leak area as a fraction of piston area. 1e-4 bleeds a stopped 6 bar
/// charge in ~0.3 s and costs ~1–2 % of the trapped mass per cycle at WOT (typical
/// blow-by is ~1 % of intake flow; Heywood, ch. 8).
const BLOWBY_AREA_FRACTION: f64 = 1e-4;
/// Level of the 1D intake's induction source relative to the exhaust (lumped: trumpets sit in the
/// engine bay, further from the listener than the tail pipes). Estimate.
/// Manifold pressure of an engine turning with no load, in atmospheres: the throttle shut to
/// what holds the speed, 0.3–0.4 bar (Heywood, *Internal Combustion Engine Fundamentals*, §7.2:
/// idle and light-load manifold pressures; ESTIMATE, the low end). Where the mechanical noise
/// reads Raff & Perry's no-load curve ([`crate::mechanical::mechanical_dba_at_1m_loaded`]).
const NO_LOAD_MAP_RATIO: f64 = 0.3;
/// Density of the air the intake draws, kg/m³ (1 atm, 300 K).
const AIR_DENSITY: f64 = crate::units::ATM_PA / (crate::gas::R_AIR * 300.0);
/// Throttle plate actuator speed, full travel per second (0.1 s closed to wide open).
const PLATE_TRAVEL_PER_S: f64 = 10.0;
/// Throttle dashpot: when released, the plate is caught at a few percent of its *travel* and
/// closes from there with a time constant of about a second (Bosch, *Automotive Handbook*,
/// "dashpot function"; estimates). Through the plate's area curve 3 % of travel is
/// 1 − cos(0.03·π/2) = 0.11 % of its area.
const DASHPOT_HOLD_TRAVEL: f64 = 0.03;
const DASHPOT_TAU_S: f64 = 1.0;
/// Overrun fuel cut-off reactivates this far above the idle speed (Bosch, *Gasoline Engine
/// Management*, "overrun fuel cutoff": injection resumes above idle so the engine is caught
/// before it stalls; the cut-off speed itself is the engine's `overrun_fuel_cut_rpm`), and never
/// closer than `FUEL_CUT_HYSTERESIS_RPM` below the cut-off, so the two cannot chatter. Estimates.
/// Speed above which the deceleration air opens in proportion while injection is cut.
const DECEL_AIR_BASE_RPM: f64 = 1500.0;
const FUEL_REACTIVATION_ABOVE_IDLE_RPM: f64 = 300.0;
const FUEL_CUT_HYSTERESIS_RPM: f64 = 100.0;
/// The speed limiter cuts injection at the redline and resumes it this far below (Bosch,
/// *Gasoline Engine Management*, "engine-speed limitation"): a floored engine bounces off the
/// limiter in a rhythm instead of firing at random cylinders. Estimate.
const LIMITER_HYSTERESIS_RPM: f64 = 200.0;
/// Idle-speed control (Bosch, *Automotive Handbook*, "Idle-speed control"; Hrovat & Sun, "Models
/// and control methodologies for IC engine idle speed control design", Control Eng. Practice 5
/// (1997)): two paths on the relative speed error. The air path (bypass) carries the steady
/// state but acts through the manifold's filling delay, so it is slow and integral-led; the
/// spark path acts on the next firing, so it takes the fast proportional and damping action
/// from a retarded idle timing that keeps torque in reserve both ways.
///
/// Gains from sweeps over the five presets' start → idle → full-throttle blip → release
/// journey (smallest worst-case dip, then idle accuracy).
///
/// Air path: trim of the bypass, per unit of the air the engine swallows at idle.
/// Proportional term: 0.6 damps the integral working through the crank's inertia (a PI on an
/// integrating plant takes its damping from P). At 0.05 a flat-plane V8 released from a blip
/// hunted 32 % about its idle for seconds; a sweep of 0.05/0.3/0.6/1.0 over eleven presets
/// (2026-11-06) left 0.6 the smallest worst case of the piston engines (12 %).
const IAC_KP: f64 = 0.6;
/// The share of the target speed within which the proportional term acts (the idle's band: the
/// hunting it damps swung 10–30 %). ESTIMATE.
const IAC_P_BAND: f64 = 0.2;
/// A diesel's idle governor on its fuel share: proportional per relative speed error, integral
/// per second, and the most fuel it gives (my calls: an idle needs ~5–10 % of full fuel).
const DIESEL_IDLE_KP: f64 = 1.5;
const DIESEL_IDLE_KI_PER_S: f64 = 1.0;
const DIESEL_IDLE_MAX_FUEL: f64 = 0.4;
/// The top governor cuts the fuel to zero over this many rpm before the redline.
const DIESEL_GOVERNOR_DROOP_RPM: f64 = 300.0;
const IAC_KI_PER_S: f64 = 0.5;
/// An electronic throttle closes nearly to its stop (5 % of the base opening is left as the
/// plate's leakage), and an idle actuator passes a few percent of the bore at most.
const IAC_MIN: f64 = -0.95;
const IAC_MAX_AREA: f64 = 0.03;
/// Share of [`Engine::idle_air_scale`] (the air at 30 kPa and a volumetric efficiency of 1)
/// the idle bypass opens at its base. An engine swallows less at its idle — its manifold sits
/// nearer 22 kPa and its volumetric efficiency near 0.6 (Heywood §7.6 for the part-load
/// trend), 0.73 · 0.6 ≈ 0.45; eight presets idling on their trims took 0.37–0.51 (2026-11-06)
/// — and the base sits a little over the most of them, as an idle screw is set, so the loop
/// trims it down: ESTIMATE.
const IDLE_AIR_SHARE: f64 = 0.55;
/// Spark path: idle timing sits this far retarded from the engine's advance, and the loop
/// moves it by up to the reserve each way, degrees. All the retard there is: multiplied by a
/// further low-speed share of the advance as well, the burn ended so late (1400 K and 1.3 bar at
/// the exhaust's opening) that each cycle's scatter became a 13 dB swing of the pulse.
const IDLE_SPARK_RESERVE_DEG: f64 = 15.0;
const IDLE_SPARK_KP_DEG: f64 = 80.0;
const IDLE_SPARK_KD_DEG_S: f64 = 10.0;
/// Time constant of the speed-rate filter, s: longer than a firing interval at idle, so the
/// loop follows the mean speed, not the ripple between firings.
const IAC_RATE_TAU_S: f64 = 0.15;
/// How far ahead the air path looks before holding its integral on a fall, s: the delay it
/// acts through, the manifold's filling plus the loop's own response, about a second.
const IAC_LOOKAHEAD_S: f64 = 1.0;
/// Time constant of unburnt mixture burning in a hot primary, s: a deflagration of a few
/// milliseconds. Estimate (no measurement at hand; see PAPERS.md, afterfire).
const AFTERBURN_TAU_S: f64 = 2e-3;
/// Fraction of the equalising mass a valve may move per substep (see `step`).
const VALVE_RELAX: f64 = 0.5;

#[derive(Debug, Clone)]
struct Burn {
    start_deg: f64,
    duration_deg: f64,
    energy_j: f64,
    released: f64,
    /// The charge the flame burns through, fuel and air, kg: what it has not released when it
    /// ends leaves unburnt.
    fuel_kg: f64,
    air_kg: f64,
    /// A diesel's burn: the Watson double Wiebe over `duration_deg` instead of one Wiebe.
    watson: Option<Watson>,
}

impl Burn {
    /// What the flame leaves unburnt if it ends now.
    fn unburnt(&self) -> crate::fuel::ExhaustMixture {
        let (fuel_kg, air_kg) = crate::fuel::unburnt(self.fuel_kg, self.air_kg, self.released);
        crate::fuel::ExhaustMixture { fuel_kg, air_kg }
    }
}

/// Stagnation temperature of the gas leaving the tail, K: the waveguide's tail sound speed,
/// T = c²/(γR).
const TAIL_T_K: f64 =
    crate::exhaust::C_TAIL * crate::exhaust::C_TAIL / (crate::gas::GAMMA * crate::gas::R_AIR);
/// Speed of a sonic (choked) exit from gas at `t_k` K: c* = c·√(2/(γ+1)), m/s.
fn tail_sonic(t_k: f64) -> f64 {
    (crate::gas::GAMMA * crate::gas::R_AIR * t_k).sqrt() * 0.912_870_929_175_276_9
}

/// The way out after the collector, quasi-steady at the mean exhaust flow `m` (kg/s):
/// (backpressure, Pa; exit velocity, m/s). The open end is an orifice of the outlet's bore into
/// the atmosphere (the compressible orifice of [`crate::gas::orifice_mass_flow`], solved
/// backwards for the pressure that passes `m` — past the critical ratio it chokes, and the
/// pressure behind it climbs), plus the pipes' wall friction (Darcy) and the catalysts'
/// laminar resistance ([`crate::exhaust::ExitLosses`]). The jet leaves at the isentropic speed
/// of that expansion, at most sonic.
fn tail_exit(m: f64, losses: &crate::exhaust::ExitLosses, t_k: f64) -> (f64, f64) {
    if m <= 0.0 {
        return (0.0, 0.0);
    }
    use crate::gas::{CHOKED_FLOW_FACTOR, CRITICAL_PRESSURE_RATIO, GAMMA, R_AIR};
    let atm = crate::units::ATM_PA;
    let a = losses.outlet_area;
    // The orifice equation (`orifice_mass_flow`) solved for p₀ in closed form. Choked:
    // ṁ = A·p₀/√(RT)·Γ. Subsonic, with x = (p_a/p₀)^((γ−1)/γ) and n = 2γ/(γ−1):
    // ṁ·√(RT)/(A·p_a) = K = √(n(1 − x))/x, so K²x² + n·x − n = 0 and x = 2n/(n + √(n² + 4nK²))
    // (the root in (0, 1], written without the cancellation at small K).
    let rt = (R_AIR * t_k).sqrt();
    let choked = m * rt / (a * CHOKED_FLOW_FACTOR);
    // The jet leaves at √(2c_pT(1 − x)): sonic (c*) when choked.
    let (p0, u) = if atm / choked <= CRITICAL_PRESSURE_RATIO {
        (choked, tail_sonic(t_k))
    } else {
        let n = 2.0 * GAMMA / (GAMMA - 1.0);
        let k = m * rt / (a * atm);
        let x = 2.0 * n / (n + (n * n + 4.0 * n * k * k).sqrt());
        (
            atm / x.powf(GAMMA / (GAMMA - 1.0)),
            (2.0 * crate::gas::CP * t_k * (1.0 - x)).sqrt(),
        )
    };
    let rho = p0 / (crate::gas::R_AIR * t_k);
    let friction = losses.friction * m * m / (2.0 * rho);
    let laminar = losses.laminar * m / rho;
    (p0 - atm + friction + laminar, u)
}

/// Woschni's heat-transfer coefficient (SAE 670931; Heywood, *ICE Fundamentals*, eq. 12.19),
/// W/(m²·K): h = 3.26·B^−0.2·p^0.8·T^−0.55·w^0.8 with p in kPa, B in m, w in m/s.
fn woschni_htc(bore_m: f64, p_pa: f64, t_k: f64, w_m_s: f64) -> f64 {
    // in logarithms: three ln and one exp, not four pow (it runs per cylinder per step)
    let pw = p_pa.max(0.0) / 1000.0 * w_m_s.max(0.0);
    3.26 * (0.8 * pw.ln() - 0.55 * t_k.max(1.0).ln() - 0.2 * bore_m.ln()).exp()
}

/// Mean piston speed S̄p = 2·S·N, m/s (Heywood, *ICE Fundamentals*, eq. 2.2), whichever way the
/// crank turns.
/// This cycle's flame ratio ([`flame_ratio`]) for the charge as the spark finds it (Heywood
/// §9.4.2): its equivalence ratio (σ [`PHI_DISPERSION`]) and residual (σ [`RESIDUAL_DISPERSION`])
/// near the plug and the turbulence there (σ [`TURBULENCE_DISPERSION`]), each set by a draw of
/// unit σ in `(phi, residual, turbulence)`. The turbulence moves the angles as u′^(−2/3) (Hires
/// eqs. 6–7: Δt ∝ (L/u′)^⅓ (λ/S_L)^⅔ with λ ∝ (Lν/u′)^½). None if the flame is not finite.
fn cycle_flame(
    g: &crate::geometry::CylinderGeometry,
    piston_speed: f64,
    (p, t): (f64, f64),
    rho: f64,
    v: f64,
    (phi_mean, dilution): (f64, f64),
    (n_phi, n_res, n_u): (f64, f64, f64),
) -> Option<f64> {
    let phi = phi_mean * (1.0 + PHI_DISPERSION * n_phi);
    let f_local = (dilution * (1.0 + RESIDUAL_DISPERSION * n_res)).max(0.0);
    let u_turb = (1.0 + TURBULENCE_DISPERSION * n_u).max(0.3);
    let local = flame_ratio(g, piston_speed, (p, t), rho, v, (phi, f_local));
    let ratio = local * u_turb.powf(-2.0 / 3.0);
    ratio.is_finite().then_some(ratio)
}

/// Gas a cylinder pushed back into its intake port: it sits at the valve and is the first the
/// valve draws again (plug flow in the port; Heywood, *ICE Fundamentals*, §6.4: backflow into
/// the intake is re-inducted on the next draw). Tracks how much of it is burned.
#[derive(Debug, Clone, Copy, Default)]
struct PortReversion {
    mass_kg: f64,
    burned_kg: f64,
}

impl PortReversion {
    /// `dm` kg pushed back with burned share `burned`.
    fn push(&mut self, dm: f64, burned: f64) {
        self.mass_kg += dm;
        self.burned_kg += dm * burned.clamp(0.0, 1.0);
    }
    /// Draw `dm` kg through the port: the burned gas it brings back, kg.
    fn draw(&mut self, dm: f64) -> f64 {
        let take = dm.min(self.mass_kg);
        if take <= 0.0 {
            return 0.0;
        }
        let burned = take * self.burned_kg / self.mass_kg;
        self.mass_kg -= take;
        self.burned_kg = (self.burned_kg - burned).max(0.0);
        burned
    }
}

/// `dm` kg through a cylinder's intake valve (< 0: pushed back into the port): what it pushes
/// back waits at the valve and comes back first ([`PortReversion`]). Returns the burned share of
/// what comes in. `reinducted_burned_kg` counts the burned gas crossing inwards, net: after the
/// exhaust closes the cylinder's own gas going out and back was already in its residual.
fn intake_exchange(cs: &mut CylinderState, dm: f64) -> f64 {
    if dm < 0.0 {
        cs.intake_back.push(-dm, cs.comp.burned);
        cs.reinducted_burned_kg += dm * cs.comp.burned;
        0.0
    } else if dm > 0.0 {
        let b = cs.intake_back.draw(dm);
        cs.reinducted_burned_kg += b;
        b / dm
    } else {
        0.0
    }
}

/// The burned gas in a trapped charge, kg: the residual less its unburnt fuel and air, and the
/// burned gas the intake gave back after the exhaust closed.
fn burned_in_charge(cs: &CylinderState) -> f64 {
    ((cs.residual_kg - cs.residual_unburnt_kg).max(0.0) + cs.reinducted_burned_kg).max(0.0)
}

/// The burned share of a trapped charge ([`burned_in_charge`] over the trapped mass). A big
/// overlap pushes the chamber's gas into the intake at idle; drawn again, it dilutes the
/// charge as much as a residual.
fn dilution_of(cs: &CylinderState) -> f64 {
    if cs.trapped_kg > 0.0 {
        burned_in_charge(cs) / cs.trapped_kg
    } else {
        0.0
    }
}

/// The flame's crank angles relative to the reference state at which a preset's
/// `burn_duration_deg` and [`IGNITION_DELAY_DEG`] hold: Hires et al. (SAE 780232) eqs. 13/32,
/// (S_p·ν)^⅓·(h/S_L)^⅔ ([`flame_angle_scale`]), for the charge at the spark — pressure and
/// temperature `(p, t)`, density `rho`, volume `v` and residual mass fraction `dilution`,
/// compressed isentropically to top centre — over the same at the reference: S_p = 10 m/s, unburned gas
/// at 700 K and 20 atm, 8 % residual (a typical full-load figure, Heywood Fig. 6-21) and the
/// engine's own TDC chamber height. Stoichiometric (φ = 1), as the model runs.
fn flame_ratio(
    g: &crate::geometry::CylinderGeometry,
    piston_speed: f64,
    (p, t): (f64, f64),
    rho: f64,
    v: f64,
    (phi, dilution): (f64, f64),
) -> f64 {
    const T_REF: f64 = 700.0;
    const P_REF: f64 = 20.0 * ATM_PA;
    let nu = |t: f64, rho: f64| crate::exhaust::gas_viscosity(t) / rho;
    let rho_ref = P_REF / (crate::gas::R_AIR * T_REF);
    let reference = flame_angle_scale(
        10.0,
        nu(T_REF, rho_ref),
        g.clearance_volume() / g.piston_area(),
        laminar_flame_speed(1.0, T_REF, P_REF, 0.08),
    );
    // the charge as the flame meets it: taken from the spark to top centre isentropically
    // (Hires evaluates near TDC), where the reference state is
    let r = (v / g.clearance_volume()).max(1.0);
    let gamma = crate::gas::GAMMA;
    let (p, t, rho) = (p * r.powf(gamma), t * r.powf(gamma - 1.0), rho * r);
    let s_l = laminar_flame_speed(phi, t, p, dilution);
    if s_l <= 0.0 {
        // past the fit's zero the flame does not propagate: a misfire
        return f64::INFINITY;
    }
    let here = flame_angle_scale(
        piston_speed.max(0.1),
        nu(t, rho),
        g.clearance_volume() / g.piston_area(),
        s_l,
    );
    here / reference
}

/// The share of the flame's MBT advance a rotary's map gives at `rpm`: × (0.35 + 0.65·rpm/4000) up
/// to 1 (ESTIMATE; the low-speed shape the map had before the flame set MBT). The flame's scale is
/// a piston chamber's: at a rotor's idle it advances the spark so far the Renesis stalls. A piston
/// engine takes none of this: its idle retard is [`IDLE_SPARK_RESERVE_DEG`] alone.
fn rotary_spark_share(rpm: f64) -> f64 {
    (0.35 + 0.65 * rpm.max(0.0) / 4000.0).min(1.0)
}

/// The ECU's spark advance for a charge burning at `flame`, ° BTDC, at `rpm`: MBT for its flame,
/// a rotor's scaled by [`rotary_spark_share`].
fn spark_advance_deg(def: &EngineDef, flame: f64, rpm: f64) -> f64 {
    let share = if def.geometry.rotor.is_some() {
        rotary_spark_share(rpm)
    } else {
        1.0
    };
    def.spark_advance_for(flame) * share
}

/// The blow-off valve's jet: (velocity m/s, bore m, density kg/m³) of the air `s` vents through
/// a valve of `area` m², at the delivered air's density p/(R·T) — continuity, v = ṁ/ρA.
fn bov_jet(s: &crate::turbo::TurboState, area: f64) -> (f64, f64, f64) {
    let rho = s.boost_pa / (crate::gas::R_AIR * s.boost_t_k);
    (s.bov_m_dot / (rho * area), (4.0 * area / PI).sqrt(), rho)
}

/// The acoustic velocity a tail's pressure swing `p` Pa drives out of each of its `outlets`
/// exits of impedance `z` (Pa·s/m): u = p/(z·n), the swing shared between them.
fn tail_swing_velocity(p: f64, z: f64, outlets: f64) -> f64 {
    p / (z * outlets)
}

/// A first-order lag: `prev` moved toward `target` by `dt` over the time constant `tau`, at
/// most all the way (explicit Euler, clamped so a long step never overshoots).
fn lag(prev: f64, target: f64, dt: f64, tau: f64) -> f64 {
    prev + (target - prev) * (dt / tau).min(1.0)
}

/// The turbo's mean flows (exhaust kg/s, its temperature K, air kg/s) followed over
/// [`TURBO_FLOW_TAU_S`] by what the engine pushed and drew in `acc` = (steps, exhaust kg,
/// exhaust kg·K, air kg) of `dt` each. The temperature keeps its last mean while no exhaust left.
fn turbo_mean_flows(
    mean: (f64, f64, f64),
    acc: (usize, f64, f64, f64),
    dt: f64,
) -> (f64, f64, f64) {
    let (n, ex, ex_t, air) = acc;
    let span = n as f64 * dt;
    let t = if ex > 0.0 {
        lag(mean.1, ex_t / ex, span, TURBO_FLOW_TAU_S)
    } else {
        mean.1
    };
    (
        lag(mean.0, ex / span, span, TURBO_FLOW_TAU_S),
        t,
        lag(mean.2, air / span, span, TURBO_FLOW_TAU_S),
    )
}

/// Net imep relative to its value at MBT timing for a combustion retarded `retard_deg` crank
/// degrees from MBT (Heywood, *Internal Combustion Engine Fundamentals*, 2nd ed., eq. 9.29: a
/// fit over many fuels, mixtures, compression ratios and loads of naturally aspirated SI
/// engines, on the 50 %-burned point): 1 − 0.168·{[1 + 4.44·10⁻³·Δθ²]^½ − 1}.
pub fn ignition_efficiency(retard_deg: f64) -> f64 {
    1.0 - 0.168 * ((1.0 + 4.44e-3 * retard_deg * retard_deg).sqrt() - 1.0)
}

/// The retard from MBT, ° crank, that leaves `efficiency` of the torque ([`ignition_efficiency`]
/// inverted), 0 at full efficiency.
pub fn retard_for(efficiency: f64) -> f64 {
    let root = 1.0 + (1.0 - efficiency.min(1.0)) / 0.168;
    ((root * root - 1.0) / 4.44e-3).sqrt()
}

/// The most spark retard a torque cut takes, ° crank: the end of the data behind Heywood's
/// fit (Fig. 9.16, combustion retard to 40°). What it cannot take the air channel does
/// ([`Controls::torque_cut`]).
pub const MAX_RETARD_DEG: f64 = 40.0;

/// The crank-synchronous channel of a torque cut: the spark retard, ° crank, that takes away
/// what the charge left (`charge_share` of the charge before the cut) holds above the cut's
/// share, down to `ignition_efficiency(MAX_RETARD_DEG)` (Bosch: it "uses the cylinder charge
/// currently available"). The air channel closes the throttle on the rest
/// ([`Controls::torque_cut`]), so no charge is ever blanked out on its own:
/// skipping single charges at speed would beat the firing pattern into the sub-firing orders
/// the exhaust carries best (measured: a quarter blanked out at 6000 rpm put its 125 Hz line
/// 7 dB over the whole engine's firing order).
fn torque_intervention(cut: f64, charge_share: f64) -> f64 {
    let keep = 1.0 - cut.clamp(0.0, 1.0);
    let floor = ignition_efficiency(MAX_RETARD_DEG);
    retard_for((keep / charge_share.max(f64::MIN_POSITIVE)).clamp(floor, 1.0))
}

/// The air channel's charge loop: the throttle trim's rate per unit of charge-share error, 1/s.
/// ESTIMATE: as fast as the charge answers (one intake stroke, ≈ 20 ms at 6000 rpm) allows.
const AIR_TRIM_GAIN: f64 = 25.0;
/// Weight of each new charge in the air channel's pre-cut reference.
const CHARGE_REF_WEIGHT: f64 = 0.1;

fn mean_piston_speed(stroke_m: f64, omega: f64) -> f64 {
    2.0 * stroke_m * omega.abs() / (2.0 * PI)
}

/// The cylinder is exchanging gas while either valve is off its seat.
fn gas_exchange(a_in: f64, a_ex: f64) -> bool {
    a_in > 0.0 || a_ex > 0.0
}

/// Woschni's characteristic gas velocity, m/s: C₁·S̄p (C₁ = 6.18 with a valve open, 2.28 when
/// closed) plus 3.24e-3·`rise_k`, the combustion term V_d·T_r·(p − p_mot)/(p_r·V_r) in K.
fn woschni_velocity(mean_piston_speed: f64, gas_exchange: bool, rise_k: f64) -> f64 {
    let c1 = if gas_exchange { 6.18 } else { 2.28 };
    c1 * mean_piston_speed + 3.24e-3 * rise_k.max(0.0)
}

#[derive(Debug, Clone)]
struct CylinderState {
    offset_deg: f64,
    gas: GasVolume,
    trapped_kg: f64,
    /// Gas left in the cylinder when the exhaust valve closed: burnt, no fuel or oxygen to
    /// give (the residual; Heywood, *ICE Fundamentals*, §6.4).
    residual_kg: f64,
    /// The part of the residual that is unburnt fuel and air (a cut or misfired cycle's), not
    /// burnt diluent, kg.
    residual_unburnt_kg: f64,
    /// The trapped charge's flame, crank-angle ratio to the reference ([`flame_ratio`]): sets
    /// its spark (the ECU's MBT timing) and its burn.
    flame: f64,
    /// How much more or less this cylinder breathes than the mean, fixed (see
    /// [`CYLINDER_IMBALANCE`]).
    charge_bias: f64,
    /// The charge trapped at intake closing still awaits its spark: one spark per charge,
    /// whatever the ECU does with the timing meanwhile.
    armed: bool,
    /// The injection for the next charge was made: port injection puts a charge's fuel on
    /// the closed valve during the exhaust stroke before its intake (sequential injection,
    /// timed to end before the intake valve opens: Bosch, *Automotive Handbook*, "manifold
    /// injection, injection timing"; it starts as the exhaust valve opens — at full load the
    /// injector is open most of the stroke), so a cut-off reaches a cylinder at its next
    /// exhaust opening, up to a cycle after the cut, and the charges already injected burn.
    injected: bool,
    /// A diesel's injected fuel on its way to lighting: the ignition-delay integral's progress
    /// (Livengood–Wu, lights at 1) and the time since injection, s.
    delay: Option<(f64, f64)>,
    /// The chamber's modes ringing ([`RING_MODES`]), as (real, imaginary) pressure, Pa.
    ring: [(f64, f64); 3],
    /// This lighting's frequency scale ([`RING_SPREAD`]) on each mode.
    ring_scale: [f64; 3],
    /// Gas temperature in this cylinder's exhaust primary, and the primary's wall temperature,
    /// K: what reversion pushes back, and how much volume it is.
    port_t: f64,
    /// The exhaust port's last mass flow, kg/s: where the next step's port solve starts.
    port_flow: f64,
    /// What of that flow left the cylinder, kg/s, and the enthalpy it carried, W (mass flow ×
    /// specific total enthalpy); backflow counts as none.
    port_outflow: f64,
    port_enthalpy_flow: f64,
    /// The exhaust valve boundary's last root, where the next step's solve starts.
    valve_hint: f64,
    wall_t: f64,
    /// State at intake closing (p_r, V_r, T_r): Woschni's reference for the motored pressure.
    ref_p: f64,
    ref_v: f64,
    ref_t: f64,
    burn: Option<Burn>,
    cycle_deg: f64,
    /// The liquid fuel on this cylinder's port walls ([`crate::fuel::PortFilm`]).
    film: crate::fuel::PortFilm,
    /// The charge trapped at intake closing that awaits its spark: fuel and air, kg.
    fuel_kg: f64,
    air_kg: f64,
    /// Unburnt fuel and air in the cylinder's gas once its flame is over (a partial burn, a
    /// misfire, a lean charge's spare air), leaving with the gas through the exhaust valve.
    slip: crate::fuel::ExhaustMixture,
    /// Unburnt mixture in this cylinder's exhaust primary.
    port_mix: crate::fuel::PortMixture,
    /// The gas's sensible internal energy, J ([`crate::thermo`]); `gas` is its view for the
    /// flow code: true pressure, and R_air·T' = R·T so its orifices see the true √(R·T).
    u_j: f64,
    /// What the gas is made of: burned share (residual, reversion, the flame's products) and
    /// how much of the rest carries fuel.
    comp: Composition,
    /// The gas's true temperature, K.
    t_k: f64,
    /// `comp` as one mixture, recomputed by [`settle`] when `comp` has changed (`mix_stale`).
    mix: crate::thermo::Mixture,
    mix_stale: bool,
    /// Share of the trapped charge that was fresh at intake closing: what a flame turns into
    /// burned gas.
    fresh_share: f64,
    /// Burned share of the gas in the exhaust primary (what a reversion brings back): set by
    /// what leaves the cylinder, like `port_t` (air on overrun, products under power).
    port_xb: f64,
    /// The cylinder's gas pushed back into its intake port, waiting to be drawn again.
    intake_back: PortReversion,
    /// Burned gas the intake gave back since the exhaust closed, net, kg: part of the charge's
    /// dilution like the residual ([`dilution_of`]), and no air for the ECU to fuel.
    reinducted_burned_kg: f64,
}

/// How far the speed may move before the friction's speed terms are recomputed, rpm: at most
/// ≈ 0.02 kPa of fmep per rpm (the K20A at 8000 rpm), well under 0.1 % of it.
const FRICTION_RPM: f64 = 1.0;

/// Bring a cylinder's temperature and its `gas` view up to its true state (mass, internal
/// energy, burned share) through the real gas's properties.
fn settle(cs: &mut CylinderState, th: &crate::thermo::CylinderGas) {
    if cs.mix_stale {
        cs.mix = th.mixture(cs.comp);
        cs.mix_stale = false;
    }
    let m = cs.gas.mass_kg.max(1e-12);
    cs.t_k = cs.mix.temperature(cs.u_j / m, cs.t_k);
    // p = m·R·T/V; the view keeps it as p·V/(γ_air − 1)
    cs.gas.energy_j = m * cs.mix.r * cs.t_k / (crate::gas::GAMMA - 1.0);
}

/// `dm` kg leave the cylinder at its own enthalpy (its temperature does not jump).
fn cylinder_out(cs: &mut CylinderState, dm: f64) {
    cs.u_j -= dm * cs.mix.h(cs.t_k);
    cs.gas.mass_kg -= dm;
}

/// `dm` kg of gas `c_in` come in carrying `h` J/kg; the compositions mix by mass.
fn cylinder_in(cs: &mut CylinderState, dm: f64, h: f64, c_in: Composition) {
    let m = cs.gas.mass_kg.max(0.0);
    let (fresh, fresh_in) = (m * (1.0 - cs.comp.burned), dm * (1.0 - c_in.burned));
    cs.comp = Composition {
        burned: ((cs.comp.burned * m + c_in.burned * dm) / (m + dm)).clamp(0.0, 1.0),
        fuelled: if fresh + fresh_in > 0.0 {
            ((cs.comp.fuelled * fresh + c_in.fuelled * fresh_in) / (fresh + fresh_in))
                .clamp(0.0, 1.0)
        } else {
            cs.comp.fuelled
        },
    };
    cs.mix_stale = true;
    cs.gas.mass_kg += dm;
    cs.u_j += dm * h;
}

/// Apply a planned flow whose `dm` > 0 leaves the cylinder (and < 0 enters it, gas `c_in`). The flow code carries cold-air enthalpy, c_p,air·T; the gas enters at that
/// temperature with its own mixture's enthalpy, so a reversion neither cools nor heats the
/// cylinder by the model's convention alone.
fn cylinder_flow(
    cs: &mut CylinderState,
    th: &crate::thermo::CylinderGas,
    f: Flow,
    c_in: Composition,
) {
    if f.dm > 0.0 {
        cylinder_out(cs, f.dm);
    } else if f.dm < 0.0 {
        let t_in = f.h / crate::gas::CP;
        // the enthalpy of what comes in, mass-weighted over its parts
        let (a, u, b) = c_in.weights();
        let mut h = 0.0;
        for (m, w) in [(&th.air, a), (&th.unburned, u), (&th.burned, b)] {
            if w > 0.0 {
                h += w * m.h(t_in);
            }
        }
        cylinder_in(cs, -f.dm, h, c_in);
    }
}

/// How finely an engine is simulated (not part of its definition: the same engine at
/// another fidelity). The default is the reference.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Fidelity {
    /// Scheme of every 1D pipe (intake runners, FV exhaust).
    pub pipe_scheme: crate::fv::Scheme,
    /// Length of the waveguide silencers' lined segments, m (finer is closer to the
    /// transmission line at high frequencies, and dearer).
    pub lining_segment_m: f64,
    /// The packed silencers' transmission follows the mean flow through them (each Mach step
    /// designed once, a few tenths of a second: offline renders), else it stays at rest.
    pub silencer_flow: bool,
    /// Cell length of the FV exhaust's pipes, m ([`crate::exhaust_fv::ExhaustFv::with_cells`]).
    pub fv_cell_m: f64,
}

impl Default for Fidelity {
    fn default() -> Self {
        Self {
            pipe_scheme: crate::fv::Scheme::default(),
            lining_segment_m: crate::exhaust::LINING_SEGMENT_M,
            silencer_flow: false,
            fv_cell_m: crate::exhaust_fv::CELL_M,
        }
    }
}

/// The exhaust net's side of an [`Engine`] whose net runs elsewhere: the link to it, the
/// waves arriving at the valves (read from the copy of the primaries' lines), the block of
/// steps being collected for the net, and the steps whose sound waits for their tails.
///
/// The net runs a block of `block` steps behind the engine and the engine never reads what it
/// computes before two blocks later: a step's sound comes out `2·block` steps late, its waves
/// at the valves come from the lines' contents (see [`ArrivalProbe`]).
struct Remote {
    link: Box<dyn ExhaustLink>,
    probe: ArrivalProbe,
    arriving: Vec<f64>,
    /// The primaries' area, m².
    a_pipe: f64,
    /// Steps per block.
    block: usize,
    /// The inputs of the block being filled.
    stage: BlockIn,
    /// Blocks handed over and not yet collected (at most two).
    in_flight: usize,
    /// Steps taken since the net was detached, and those whose waves the probe has taken.
    taken: u64,
    applied: u64,
    /// Scratch for one block's results.
    out: BlockOut,
    /// The tails of the steps collected and not yet heard (per step, in order).
    tails: std::collections::VecDeque<f64>,
    /// Per tail: the signals of the step being finished.
    tails_now: Vec<f64>,
    /// The steps taken whose sound waits for their tails: (the intake mouth's and the block's
    /// sound, the cycle-mean constant, the tails' mean exit velocities).
    pending: std::collections::VecDeque<(f64, f64, Vec<f64>)>,
    /// Velocity buffers to reuse.
    spare: Vec<Vec<f64>>,
}

impl Remote {
    /// Send the staged block; with two in flight, take the older one back.
    fn hand_over(&mut self) {
        self.link.submit(&mut self.stage);
        self.in_flight += 1;
        if self.in_flight == 2 {
            self.take_oldest();
        }
    }

    /// Wait for the oldest block in flight: its waves go into the probe, its tails wait to be heard.
    fn take_oldest(&mut self) {
        self.link.collect(&mut self.out);
        self.in_flight -= 1;
        self.applied += self.out.steps as u64;
        self.probe.push(&self.out.from_far);
        self.tails.extend(self.out.tails.iter().copied());
    }
}

/// Holds a [`Remote`]. A clone of an engine does not carry it (the link is not cloneable): a
/// clone runs no exhaust until one is attached again.
struct RemoteSlot(Option<Box<Remote>>);

impl Clone for RemoteSlot {
    fn clone(&self) -> Self {
        RemoteSlot(None)
    }
}

impl std::fmt::Debug for RemoteSlot {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(if self.0.is_some() {
            "remote exhaust"
        } else {
            "-"
        })
    }
}

#[derive(Debug, Clone)]
pub struct Engine {
    def: EngineDef,
    fidelity: Fidelity,
    cyl: Vec<CylinderState>,
    plenum: GasVolume,
    atm: Reservoir,
    /// Crank angle, radians within [0, 4π).
    theta: f64,
    omega: f64,
    torque_avg: f64,
    /// Idle air the idle-speed control adds to `idle_throttle` (fraction of the full throttle
    /// area; negative closes the bypass), and its integral term (per idle-air scale).
    iac: f64,
    iac_integral: f64,
    /// Whether VTEC has the high lobes engaged ([`EngineDef::vtec`]).
    vtec_engaged: bool,
    /// The cam phasers' advance now, crank degrees (intake, exhaust).
    cam_advance: (f64, f64),
    /// Filtered d(rpm)/dt for the derivative action, rpm/s, and the rpm it was last taken at.
    iac_rate: f64,
    iac_last_rpm: f64,
    /// The ECU's injection cut-offs, each with its hysteresis: overrun (pedal released at
    /// speed) and the speed limiter.
    overrun_cut: bool,
    /// The ECU's air channel during a torque cut: the trapped charge it last saw, as a share
    /// of the charge before the cut (`charge_ref`, kg), and the trim on the pedal's throttle
    /// its charge loop holds.
    charge_ref: f64,
    charge_share: f64,
    air_trim: f64,
    limiter_cut: bool,
    /// The idle-speed control's spark trim, degrees (negative = retarded); 0 off idle.
    idle_spark_deg: f64,
    /// A diesel's fuel per cycle as a share of its full-load fuel (pedal and governors), and
    /// its idle governor's integral.
    diesel_fuel: f64,
    fuel_gov: f64,
    /// Opening the throttle dashpot holds (fraction of the plate's area), decaying.
    dashpot: f64,
    /// Throttle plate position in pedal units (0..=1), following the pedal at the actuator's
    /// speed.
    plate: f64,
    combustions: u64,
    /// Running totals for energy balances: heat lost to the walls, and fuel energy released, J.
    wall_heat_j: f64,
    fuel_energy_j: f64,
    /// The friction model at the last speed it was evaluated at ([`Self::friction_torque`]).
    friction_at: std::cell::Cell<crate::friction::AtSpeed>,
    /// The cylinder gas's properties (unburned charge and burned gas).
    thermo: crate::thermo::CylinderGas,
    /// Heat released by unburnt mixture burning in the exhaust primaries, J.
    afterburn_j: f64,
    /// Fuel ledger, kg: into the cylinders, burnt there, burnt in the primaries, and out of the
    /// primaries unburnt (the balance a test closes).
    fuel_ledger: FuelLedger,
    rng: u64,
    /// Exhaust waveguide network, built for the current step size.
    net: Option<ExhaustNet>,
    /// With the FV exhaust, the valves' jet noise rides a linear waveguide of the same pipes
    /// (a small perturbation, it superposes on the gas dynamics; the FV cells are too coarse to
    /// carry it), and what its tails radiate adds to the FV tails'. Its sources, per cylinder.
    jet_net: Option<ExhaustNet>,
    jet_flows: Vec<f64>,
    /// The FV exhaust's expansion sites' mass flows, handed to `jet_net` each step (scratch).
    site_flows: Vec<(f64, f64)>,
    /// Non-linear finite-volume exhaust, when `exhaust.model` is `fv`.
    fv: Option<ExhaustFv>,
    /// The silencers' designed equalizers, kept across rebuilds ([`Engine::adopt_exhaust_from`]).
    eq_memo: crate::silencer2d::EqMemo,
    /// 1D intake runners, when `intake.model` is `fv`.
    intake_net: Option<IntakeFv>,
    /// Tail pipes (one per collector group): each is its own jet for the flow noise.
    tail_pipes: usize,
    /// Where the listener hears the tails from, built for the step size it was made with.
    listener: Option<(f64, Listener)>,
    /// The block's structure response per bank at the step it was built for
    /// ([`crate::structure`]; each bank's side radiates its own cylinders' combustion).
    structure: Option<(f64, Vec<StructureResponse>)>,
    /// Each bank's wall modes, and a buffer of its cylinders' pressures.
    block_modes: Option<(f64, Vec<BlockModes>, Vec<f64>)>,
    /// Each cylinder's bank ([`crate::layout::Layout::place`]) and the number of banks, kept
    /// with the listener (rebuilt with it).
    bank_of: Vec<usize>,
    n_banks: usize,
    /// Valve strikes still ringing: (time since the strike, s; its peak force, N).
    seat_strikes: Vec<(f64, f64)>,
    /// The structure's mechanical impacts under way (age s, weight, bank): main journals and
    /// pistons thrown across their clearances ([`crate::mechanical`]).
    impacts: Vec<(f64, f64, usize, usize)>,
    /// The block's modes each bank's impacts strike ([`crate::mechanical::IMPACT_POINTS`]
    /// points), at their step, and the step's (point, pseudo-pressure) pairs (scratch).
    impact_modes: Option<(f64, Vec<crate::structure::BlockModes>)>,
    impact_inputs: Vec<(usize, f64)>,
    /// The draws of the points the impacts strike (seeded: deterministic).
    impact_rng: u64,
    /// The intake's air cleaner at its step, as built (`intake.air_cleaner`, resolved for this
    /// engine); none without one, or with a modelled surge tank.
    air_cleaner: Option<(f64, crate::air_cleaner::AirCleaner)>,
    /// Each cylinder's rod and side force at the last step, N (their sign changes are impacts).
    impact_forces: Vec<(f64, f64)>,
    /// Impacts counted (each at a point of its own: they add in power, one unit energy each),
    /// the time counted over since the rate was last taken, and that rate, per second
    /// ([`crate::mechanical`]: the level is shared among them).
    impact_count: (usize, f64, f64),
    /// The A-weighted energy at 1 m of one unit impact through the block, Pa²·s, for its step.
    impact_unit: Option<(f64, f64)>,
    /// The impacts' own path, the block radiating a point force (one per bank), at its step.
    impact_structure: Option<(f64, Vec<crate::mechanical::ImpactRadiation>)>,
    /// Impacts begun this step (for tests and probes).
    pub(crate) impacts_this_step: usize,
    /// What the structure radiated this step, Pa at 1 m, all banks (for tests and probes).
    pub(crate) structure_out: f64,
    /// The engine bay round each bank's side of the block ([`crate::engine_bay`]), built with
    /// the listener.
    bay: Vec<crate::engine_bay::BayFilter>,
    /// The texture layers' signal this step, in the tails' units, before it is radiated.
    texture_signal: f64,
    /// The intake's sound at the listener's side of the bay this step, Pa (before its delay).
    intake_heard: f64,
    /// The turbulent jet at each tail pipe.
    jets: Vec<JetNoise>,
    /// Each exhaust valve's jet ([`crate::jet_noise::ValveJet`]).
    valve_jets: Vec<crate::jet_noise::ValveJet>,
    /// Per tail: the cylinders blowing into it, their exhaust mass flow averaged over a cycle
    /// (kg/s), the waveguide signal's own average, and the exit velocity (m/s) the jets see.
    tail_groups: Vec<Vec<usize>>,
    tail_mean_flow: Vec<f64>,
    /// The gas leaving each tail, K: the pipes' heat balance with `exhaust.gas_temperature`
    /// ([`crate::exhaust::ExhaustNet::tail_gas_k`]), else the tail's reference gas.
    tail_k: Vec<f64>,
    tail_dc: Vec<f64>,
    tail_u: Vec<f64>,
    /// Each tail's mean exit velocity this step (mass continuity), m/s.
    tail_u_mean: Vec<f64>,
    /// The recording's low cut ([`crate::sound::SoundDef::mic_low_cut_hz`]).
    mic: crate::sound::MicLowCut,
    /// The tails' signals this step, kept between steps (no allocation per step).
    tails_buf: Vec<f64>,
    /// The exhaust net when it runs elsewhere ([`Engine::detach_exhaust`]).
    remote: RemoteSlot,
    /// Mean backpressure each tail puts on its cylinders' exhaust ports, Pa.
    tail_backpressure: Vec<f64>,
    /// The turbocharger, its state as of its last step, and what the engine has sent it since:
    /// steps, exhaust kg, exhaust kg·K, air drawn kg ([`TURBO_EVERY`]).
    turbo: Option<crate::turbo::Turbo>,
    turbo_state: Option<crate::turbo::TurboState>,
    /// What the engine sees of it: `turbo_state` followed over [`TURBO_SEEN_TAU_S`].
    turbo_seen: Option<crate::turbo::TurboState>,
    turbo_acc: (usize, f64, f64, f64),
    /// The compressor's flow, kg/s: the throttle's through the charge air ([`Engine::step`]).
    compressor_flow: f64,
    /// The flows the turbo sees, averaged over [`TURBO_FLOW_TAU_S`]: exhaust kg/s, its
    /// temperature K, air drawn kg/s.
    turbo_mean: (f64, f64, f64),
    /// The blow-off valve's jet ([`crate::jet_noise`]).
    bov_jet: JetNoise,
    compressor_tone: crate::turbo::CompressorTone,
    /// The exhaust's mean-flow losses after the collector (from its segments).
    exit_losses: Option<crate::exhaust::ExitLosses>,
    /// Mean exit Mach number of each tail (its open end absorbs sound with it).
    tail_mach: Vec<f64>,
    /// Each cylinder's exhaust flow averaged over a cycle, kg/s.
    cyl_mean_flow: Vec<f64>,
    /// Each cylinder's outflow and the enthalpy it carries averaged over a cycle, kg/s and W,
    /// and the outflow's temperature they make, K ([`crate::exhaust::ExhaustDef::gas_temperature`]).
    cyl_mean_outflow: Vec<f64>,
    cyl_mean_enthalpy_flow: Vec<f64>,
    cyl_port_k: Vec<f64>,
    /// Every port has let gas out since the start and the cycle means have run three cycles
    /// (95 % of the way from zero): `cyl_port_k` and the mean flows are the engine's, not the
    /// state they start from, and the exhaust's walls may settle on them.
    port_k_ready: bool,
    /// Engine cycles the cycle means have run, up to three ([`Engine::port_k_ready`]).
    mean_cycles: f64,
    /// Steps since the pipes' friction last followed the mean flows.
    friction_age: usize,
    flows: Vec<f64>,
    /// Total mass that flowed back from the exhaust into the cylinders, kg (diagnostics).
    reversion_kg: f64,
    /// Total air inducted from the atmosphere through the throttle(s), kg (diagnostics).
    inducted_kg: f64,
}

/// Gas held in one primary, kg: its volume π/4·d²·L at atmospheric pressure and `t_k`.
fn primary_gas_mass(ex: &crate::exhaust::ExhaustDef, t_k: f64) -> f64 {
    let v = PI * 0.25 * ex.primary_diameter_m.powi(2) * ex.primary_length_m;
    ATM_PA / (crate::gas::R_AIR * t_k) * v
}

/// Exhaust port gas: heat-transfer coefficient to the primary's wall, W/(m²·K) (Heywood, ICE
/// Fundamentals, §12.6: 100–500 in exhaust ports), and the wall's own time constant, s (a
/// steel pipe's thermal mass; estimate).
const PORT_HTC: f64 = 200.0;
const PIPE_WALL_TAU_S: f64 = 60.0;
/// Temperature the exhaust pipes start at, K (a cold engine).
const PIPE_COLD_K: f64 = 320.0;

/// Gas in a primary at `t` K (mass `m` kg, wall area `a_wall`) after `dm` kg at `t_in` mixes in
/// (outflow only: reversion takes the pipe's own gas out) and the wall at `t_wall` cools it for
/// `dt`, an exact first-order step with τ = m·c_p / (h·A).
fn port_gas_temperature(
    t: f64,
    m: f64,
    dm: f64,
    t_in: f64,
    t_wall: f64,
    a_wall: f64,
    dt: f64,
) -> f64 {
    let mixed = if dm > 0.0 {
        (m * t + dm * t_in) / (m + dm)
    } else {
        t
    };
    let tau = m.max(1e-9) * crate::gas::CP / (PORT_HTC * a_wall.max(1e-9));
    t_wall + (mixed - t_wall) * (-dt / tau).exp()
}

/// The waveguide exhaust's source for a valve mass flow `dm_dt` (kg/s) carrying specific total
/// enthalpy `h`: the mass of reference gas with the same volume. An open end radiates volume
/// velocity (monopole, p = ρ₀/4πr · dQ/dt; Kinsler et al., *Fundamentals of Acoustics*, §7.4),
/// and the linear pipes model gas at `C_PRIMARY`; at the pipe's pressure the volume of a flow
/// scales with its temperature, so a flow at T counts T/T_ref of its mass.
fn exhaust_source_flow(dm_dt: f64, h: f64) -> f64 {
    let t_ref = crate::exhaust::C_PRIMARY.powi(2) / (crate::gas::GAMMA * crate::gas::R_AIR);
    dm_dt * (h / crate::gas::CP).max(1.0) / t_ref
}

/// Where an engine's fuel went, kg.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct FuelLedger {
    into_cylinders: f64,
    burnt: f64,
    afterburnt: f64,
    exited: f64,
}

/// What heat `q` (J) released over `dt` in a primary's `m` kg of gas does: it warms that gas by
/// q/(m·c_p), and it expands it at constant pressure, Q = (γ − 1)/γ·q̇/p — in the waveguide's
/// reference-gas units q̇/(c_p·T_ref), the weight an enthalpy flux of q̇ has in
/// [`exhaust_source_flow`]. Returns (temperature rise, K; source).
fn primary_heat(q: f64, m: f64, dt: f64) -> (f64, f64) {
    let t_ref = crate::exhaust::C_PRIMARY.powi(2) / (crate::gas::GAMMA * crate::gas::R_AIR);
    (q / (m * crate::gas::CP), q / dt / (crate::gas::CP * t_ref))
}

/// Heat a flame releases burning all it can of `fuel` and `air` kg, J: LHV × the combustion
/// efficiency × the cylinder's breathing `bias` ([`CYLINDER_IMBALANCE`]).
fn burn_energy(fuel: f64, air: f64, bias: f64) -> f64 {
    crate::fuel::burnable(fuel, air) * LHV_GASOLINE * COMBUSTION_EFFICIENCY * bias
}

/// Fraction of the plate's area a pedal position opens: 1 − cos(t·π/2), progressive at the
/// bottom as a throttle cam is.
fn pedal_opening(t: f64) -> f64 {
    1.0 - (t * PI * 0.5).cos()
}

/// The generator's next draw, uniform in −1..1 (xorshift64*).
fn xorshift_noise(rng: &mut u64) -> f64 {
    *rng ^= *rng >> 12;
    *rng ^= *rng << 25;
    *rng ^= *rng >> 27;
    let x = rng.wrapping_mul(0x2545_F491_4F6C_DD1D);
    (x >> 11) as f64 / (1u64 << 52) as f64 - 1.0
}

/// Spread of a diesel's ignition delay from cycle to cycle, as a share of it, per unit jitter
/// (ESTIMATE: the spray's mixing varies as the flame's does; Heywood §9.4.2 for the petrol's).
const DELAY_DISPERSION: f64 = 0.05;

/// Crank angle `a` (deg) crossed in the step (prev, cur], on the 720° circle.
fn crossed(prev: f64, cur: f64, a: f64) -> bool {
    let span = crate::units::wrap(cur - prev, 720.0);
    let to_a = crate::units::wrap(a - prev, 720.0);
    to_a > 0.0 && to_a <= span
}

impl Engine {
    pub fn new(def: EngineDef, initial_rpm: f64, seed: u64) -> Self {
        let turbo = def.turbo.as_ref().map(crate::turbo::Turbo::new);
        let g = def.geometry;
        // an engine set running at `initial_rpm` has its cams where the map holds them there
        // with the pedal up (a phaser starting from its stop would take most of a second to
        // reach a high-speed timing the engine was meant to be running at)
        let cam = |p: &Option<crate::valve::Phaser>| {
            p.as_ref().map_or(0.0, |p| p.target(initial_rpm, 0.0))
        };
        let cams = (cam(&def.intake_phaser), cam(&def.exhaust_phaser));
        let thermo = crate::thermo::CylinderGas::default();
        let tail_pipes = def.exhaust.groups(def.cylinders).len();
        let cyl = def
            .phase_offsets_deg()
            .into_iter()
            .map(|offset_deg| {
                let cycle_deg = (0.0 - offset_deg).rem_euclid(720.0);
                CylinderState {
                    offset_deg,
                    gas: GasVolume::at(ATM_PA, AMBIENT_K, g.volume(deg_to_rad(cycle_deg))),
                    trapped_kg: 0.0,
                    residual_kg: 0.0,
                    residual_unburnt_kg: 0.0,
                    flame: 1.0,
                    charge_bias: 1.0,
                    armed: false,
                    injected: true,
                    delay: None,
                    ring: [(0.0, 0.0); 3],
                    ring_scale: [1.0; 3],
                    port_t: PIPE_COLD_K,
                    port_flow: 0.0,
                    port_outflow: 0.0,
                    port_enthalpy_flow: 0.0,
                    valve_hint: f64::NAN,
                    wall_t: PIPE_COLD_K,
                    ref_p: ATM_PA,
                    ref_v: 1.0,
                    ref_t: AMBIENT_K,
                    burn: None,
                    cycle_deg,
                    film: crate::fuel::PortFilm::default(),
                    fuel_kg: 0.0,
                    air_kg: 0.0,
                    slip: crate::fuel::ExhaustMixture::default(),
                    port_mix: crate::fuel::PortMixture::default(),
                    u_j: 0.0,
                    comp: Composition {
                        burned: 0.0,
                        fuelled: 0.0,
                    },
                    t_k: AMBIENT_K,
                    mix: thermo.air,
                    mix_stale: true,
                    fresh_share: 1.0,
                    port_xb: 0.0,
                    intake_back: PortReversion::default(),
                    reinducted_burned_kg: 0.0,
                }
            })
            .map(|mut cs: CylinderState| {
                // air at ambient, its internal energy at the model's datum
                cs.u_j = cs.gas.energy_j;
                settle(&mut cs, &thermo);
                cs
            })
            .collect();
        let mut e = Self {
            plenum: GasVolume::at(ATM_PA, AMBIENT_K, def.plenum_volume_m3),
            def,
            cyl,
            atm: Reservoir {
                pressure_pa: ATM_PA,
                temperature_k: AMBIENT_K,
            },
            theta: 0.0,
            omega: rpm_to_rad_s(initial_rpm),
            torque_avg: 0.0,
            iac: 0.0,
            iac_integral: 0.0,
            vtec_engaged: false,
            cam_advance: cams,
            iac_rate: 0.0,
            idle_spark_deg: 0.0,
            diesel_fuel: 0.0,
            fuel_gov: 0.0,
            dashpot: 0.0,
            plate: 0.0,
            iac_last_rpm: initial_rpm,
            overrun_cut: false,
            charge_ref: 0.0,
            charge_share: 1.0,
            air_trim: 1.0,
            limiter_cut: false,
            combustions: 0,
            wall_heat_j: 0.0,
            fuel_energy_j: 0.0,
            friction_at: std::cell::Cell::new(crate::friction::AtSpeed {
                rpm: f64::NEG_INFINITY,
                rest_pa: 0.0,
                gas_per_pa: 0.0,
            }),
            thermo,
            afterburn_j: 0.0,
            fuel_ledger: FuelLedger::default(),
            rng: seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1,
            net: None,
            jet_net: None,
            jet_flows: Vec::new(),
            site_flows: Vec::new(),
            fv: None,
            eq_memo: crate::silencer2d::EqMemo::default(),
            intake_net: None,
            tail_pipes,
            listener: None,
            structure: None,
            block_modes: None,
            bank_of: Vec::new(),
            n_banks: 1,
            seat_strikes: Vec::new(),
            impacts: Vec::new(),
            impact_modes: None,
            impact_inputs: Vec::new(),
            impact_rng: seed.wrapping_mul(0xD1B5_4A32_D192_ED03) | 1,
            air_cleaner: None,
            impact_forces: Vec::new(),
            impact_count: (0, 0.0, 0.0),
            impact_unit: None,
            impact_structure: None,
            impacts_this_step: 0,
            structure_out: 0.0,
            bay: Vec::new(),
            texture_signal: 0.0,
            intake_heard: 0.0,
            jets: Vec::new(),
            valve_jets: Vec::new(),
            tail_groups: Vec::new(),
            tail_mean_flow: Vec::new(),
            tail_dc: Vec::new(),
            tail_u: Vec::new(),
            tail_u_mean: Vec::new(),
            tail_k: Vec::new(),
            mic: crate::sound::MicLowCut::default(),
            tails_buf: Vec::new(),
            remote: RemoteSlot(None),
            tail_backpressure: Vec::new(),
            turbo,
            turbo_state: None,
            turbo_seen: None,
            turbo_acc: (0, 0.0, 0.0, 0.0),
            compressor_flow: 0.0,
            turbo_mean: (0.0, crate::intake_fv::AMBIENT_T_K, 0.0),
            bov_jet: JetNoise::new(seed.wrapping_add(0xB0F)),
            compressor_tone: crate::turbo::CompressorTone::default(),
            exit_losses: None,
            tail_mach: Vec::new(),
            cyl_mean_flow: Vec::new(),
            cyl_mean_outflow: Vec::new(),
            cyl_mean_enthalpy_flow: Vec::new(),
            cyl_port_k: Vec::new(),
            port_k_ready: false,
            mean_cycles: 0.0,
            friction_age: 0,
            flows: Vec::new(),
            reversion_kg: 0.0,
            inducted_kg: 0.0,
            fidelity: Fidelity::default(),
        };
        // each cylinder's share of the air, a fixed few percent apart (seeded: deterministic)
        for k in 0..e.cyl.len() {
            let n = e.noise() + e.noise() + e.noise();
            e.cyl[k].charge_bias = 1.0 + CYLINDER_IMBALANCE * n;
        }
        e
    }

    /// [`Engine::new`] at another [`Fidelity`].
    pub fn with_fidelity(def: EngineDef, initial_rpm: f64, seed: u64, fidelity: Fidelity) -> Self {
        Self {
            fidelity,
            ..Self::new(def, initial_rpm, seed)
        }
    }

    pub fn def(&self) -> &EngineDef {
        &self.def
    }

    /// Apply a new definition in place when the structure (cylinder count, geometry,
    /// volumes) is unchanged — timing, spark, throttle, limits. Returns false when the
    /// engine must be rebuilt instead.
    pub fn retune(&mut self, def: EngineDef) -> bool {
        let d = &self.def;
        let same = d.cylinders == def.cylinders
            && d.firing_order == def.firing_order
            && d.geometry == def.geometry
            && d.plenum_volume_m3 == def.plenum_volume_m3
            && d.exhaust == def.exhaust;
        if same {
            // the listener places the banks: a new layout moves them
            if self.def.sound != def.sound || self.def.layout != def.layout {
                self.listener = None;
            }
            self.def = def;
        }
        same
    }

    /// xorshift64*: uniform in [-1, 1). Seeded, so the sim stays deterministic.
    fn noise(&mut self) -> f64 {
        xorshift_noise(&mut self.rng)
    }

    /// Trim the idle air towards `idle_rpm` while the pedal is released and the engine runs
    /// on its own; hold the trim otherwise (pedal pressed, cranking, overrun above the dashpot,
    /// ignition off), so the loop does not wind up while it cannot act.
    /// The ECU's valve timing: VTEC engages or drops its high lobes ([`crate::valve::Vtec`]) and
    /// each cam phaser turns towards its map's advance at its rate ([`crate::valve::Phaser`]).
    fn valve_control(&mut self, rpm: f64, throttle: f64, dt: f64) {
        if let Some(v) = &self.def.vtec {
            self.vtec_engaged = v.next(self.vtec_engaged, rpm, throttle);
        }
        let turn = |p: &Option<crate::valve::Phaser>, now: f64| match p {
            Some(p) => p.step(now, p.target(rpm, throttle), dt),
            None => 0.0,
        };
        self.cam_advance = (
            turn(&self.def.intake_phaser, self.cam_advance.0),
            turn(&self.def.exhaust_phaser, self.cam_advance.1),
        );
    }

    /// The valves' timing now: their lobes (high while VTEC is engaged), each camshaft advanced
    /// by its phaser.
    pub fn valves(&self) -> (ValveTiming, ValveTiming) {
        (
            self.def
                .intake_valve
                .effective(self.vtec_engaged, self.cam_advance.0),
            self.def
                .exhaust_valve
                .effective(self.vtec_engaged, self.cam_advance.1),
        )
    }

    fn idle_control(&mut self, dt: f64, c: &Controls) {
        if self.def.combustion.diesel().is_some() {
            self.diesel_governor(dt, c);
            return;
        }
        let rpm = self.rpm();
        let target = self.def.idle_rpm;
        let raw = (rpm - self.iac_last_rpm) / dt;
        self.iac_last_rpm = rpm;
        self.iac_rate += (raw - self.iac_rate) * (dt / IAC_RATE_TAU_S).min(1.0);
        if c.throttle > 0.01 || !c.ignition || rpm < 0.4 * target || self.overrun_cut {
            self.idle_spark_deg = self.slew_spark(0.0, dt);
            return;
        }
        let err = (target - rpm) / target;
        // the bypass trim, in units of the air this engine swallows at its idle
        let scale = self.idle_air_scale();
        let base = self.idle_base();
        let lo = IAC_MIN * base / scale;
        let hi = (IAC_MAX_AREA - base).max(0.0) / scale;
        // Integrate towards the target, except while the speed is already falling fast enough
        // to reach it within IAC_LOOKAHEAD_S: falling from a blip, the spark path catches the
        // engine and the integral does not wind down into a stall; a slow drift above the
        // target (a heavy crank after its start flare) is still trimmed.
        if err > 0.0 || rpm + self.iac_rate * IAC_LOOKAHEAD_S > target {
            self.iac_integral = (self.iac_integral + IAC_KI_PER_S * err * dt).clamp(lo, hi);
        }
        // the proportional term damps the loop about its target; far above it (a start flare,
        // falling from a blip) shutting the air would starve the catch: there the dashpot
        // and the spark path act, so it sees the error within the idle band only
        let near = err.clamp(-IAC_P_BAND, IAC_P_BAND);
        self.iac = scale * (self.iac_integral + IAC_KP * near).clamp(lo, hi);
        let r = IDLE_SPARK_RESERVE_DEG;
        let trim = IDLE_SPARK_KP_DEG * err - IDLE_SPARK_KD_DEG_S * self.iac_rate / target;
        self.idle_spark_deg = self.slew_spark(trim.clamp(-r, r) - r, dt);
    }

    /// A diesel's fuel: the pedal's share of full-load fuel, never under what the idle governor
    /// asks (a PI holding the idle speed, as an injection pump's idle spring does) and cut over
    /// the last [`DIESEL_GOVERNOR_DROOP_RPM`] before the redline (the top governor's droop).
    fn diesel_governor(&mut self, dt: f64, c: &Controls) {
        let rpm = self.rpm();
        let target = self.def.idle_rpm;
        let err = (target - rpm) / target;
        self.fuel_gov =
            (self.fuel_gov + DIESEL_IDLE_KI_PER_S * err * dt).clamp(0.0, DIESEL_IDLE_MAX_FUEL);
        let idle = (self.fuel_gov + DIESEL_IDLE_KP * err).clamp(0.0, DIESEL_IDLE_MAX_FUEL);
        let top = ((self.def.redline_rpm - rpm) / DIESEL_GOVERNOR_DROOP_RPM).clamp(0.0, 1.0);
        let want = if c.ignition {
            c.throttle.clamp(0.0, 1.0).max(idle)
        } else {
            0.0
        };
        self.diesel_fuel = want * top;
    }

    /// The air an engine swallows at its idle speed, as a fraction of its full throttle area:
    /// ṁ = ρ·V_d·N/120 at a typical idle manifold (30 kPa, 300 K), through a choked orifice
    /// from the atmosphere. The idle loop's gains are per this, so they mean the same on a
    /// 500 cc single and a 6.2 L V8.
    /// The idle bypass's base opening, a share of the full throttle area: the engine's own
    /// `idle_throttle` when it has one set by hand (a tuned engine's opened idle screw),
    /// else [`IDLE_AIR_SHARE`] of the air it swallows at its idle ([`Self::idle_air_scale`]),
    /// one law for every engine; none on a diesel, which has no throttle to open.
    fn idle_base(&self) -> f64 {
        if self.def.idle_throttle > 0.0 || !self.def.combustion.is_spark() {
            self.def.idle_throttle
        } else {
            IDLE_AIR_SHARE * self.idle_air_scale()
        }
    }

    fn idle_air_scale(&self) -> f64 {
        let rho = 30e3 / (crate::gas::R_AIR * 300.0);
        let mdot =
            rho * self.def.displacement_m3() * self.def.chamber_ratio() * self.def.idle_rpm / 120.0;
        let flux = crate::gas::orifice_mass_flow(1.0, ATM_PA, 300.0, 30e3);
        let full = DISCHARGE_CD * PI * 0.25 * self.def.throttle_diameter_m.powi(2);
        (mdot / flux / full).max(1e-6)
    }

    /// Update the injection cut-offs from the speed and the pedal, each switching off only once
    /// the speed has crossed back past its hysteresis.
    fn fuel_cutoffs(&mut self, throttle: f64) {
        let rpm = self.rpm();
        let cut = self.def.overrun_fuel_cut_rpm;
        let resume = (self.def.idle_rpm + FUEL_REACTIVATION_ABOVE_IDLE_RPM)
            .min(cut - FUEL_CUT_HYSTERESIS_RPM);
        // a diesel's governor already gives no fuel above idle with the pedal up
        self.overrun_cut = self.def.combustion.is_spark()
            && cut > 0.0
            && throttle <= 0.01
            && (rpm > cut || (self.overrun_cut && rpm > resume));
        let red = if self.def.shutoff_rpm > 0.0 {
            self.def.shutoff_rpm
        } else {
            self.def.redline_rpm
        };
        self.limiter_cut = rpm >= red || (self.limiter_cut && rpm > red - LIMITER_HYSTERESIS_RPM);
    }

    /// The ECU's spark advance for cylinder `i`'s charge, ° BTDC: MBT for its flame.
    #[cfg(test)]
    fn spark_advance(&self, i: usize) -> f64 {
        spark_advance_deg(&self.def, self.cyl[i].flame, self.rpm())
    }

    /// Move the spark trim towards `want` no faster than half the crank's own travel this
    /// step: a spark angle that jumped ahead of the crank between two steps would never be
    /// crossed, and that cylinder would misfire.
    fn slew_spark(&self, want: f64, dt: f64) -> f64 {
        let max = 0.5 * self.omega.abs().to_degrees() * dt;
        self.idle_spark_deg + (want - self.idle_spark_deg).clamp(-max, max)
    }

    /// The throttle plate follows the pedal no faster than its actuator travels: an electronic
    /// throttle body sweeps closed to wide open in about 0.1 s (Bosch, *Automotive Handbook*,
    /// "electronic throttle control"), and a foot on a cable is no quicker. An instant opening
    /// steps the throttle's mass flow, which the induction sound turns into a click.
    fn plate_step(&mut self, throttle: f64, dt: f64) {
        let max = PLATE_TRAVEL_PER_S * dt;
        self.plate += (throttle.clamp(0.0, 1.0) - self.plate).clamp(-max, max);
    }

    /// The throttle's dashpot (the damper on a cable throttle, the closing follower of an
    /// electronic one; Bosch, *Automotive Handbook*): released, the plate is caught at a small
    /// opening and closes from it over about a second, so the manifold does not empty and drop
    /// a decelerating engine through its idle.
    fn dashpot_step(&mut self, throttle: f64, dt: f64) {
        let pedal = pedal_opening(throttle.clamp(0.0, 1.0));
        if pedal >= self.dashpot {
            self.dashpot = pedal.min(pedal_opening(DASHPOT_HOLD_TRAVEL));
        } else {
            self.dashpot *= (-dt / DASHPOT_TAU_S).exp();
        }
    }

    fn throttle_area(&self, throttle: f64) -> f64 {
        if self.def.combustion.diesel().is_some() {
            // no throttle: the intake stands open, the pedal meters fuel
            return DISCHARGE_CD * PI * 0.25 * self.def.throttle_diameter_m.powi(2);
        }
        let t = throttle.clamp(0.0, 1.0);
        // The idle bypass, trimmed by the idle-speed control. While the overrun cut-off holds,
        // the ECU opens it in proportion to speed above DECEL_AIR_BASE_RPM (its deceleration air):
        // the engine's pumping grows with speed, so the manifold holds ≈ 0.2–0.3 bar instead of
        // being pulled to a near vacuum that drives violent exhaust reversion.
        let decel = if self.overrun_cut {
            (self.rpm() / DECEL_AIR_BASE_RPM).max(1.0)
        } else {
            1.0
        };
        let idle = (self.idle_base() + self.iac) * decel;
        let open = idle + ((1.0 - idle) * pedal_opening(t)).max(self.dashpot);
        DISCHARGE_CD * PI * 0.25 * self.def.throttle_diameter_m.powi(2) * open
    }

    /// Friction torque from the engine's friction by components ([`crate::friction`]) at its
    /// speed and manifold pressure; T = FMEP·Vd / 4π. Pumping is not in it: the gas exchange is
    /// simulated. tanh fades it to zero at standstill so the crank does not reverse.
    fn friction_torque(&self) -> f64 {
        // the speed terms are recomputed only when the speed moves by more than FRICTION_RPM
        let rpm = rad_s_to_rpm(self.omega);
        let mut at = self.friction_at.get();
        if (rpm - at.rpm).abs() > FRICTION_RPM {
            at = self.def.friction.at_speed(&self.def.friction_engine(), rpm);
            self.friction_at.set(at);
        }
        at.fmep(self.plenum_pressure_pa()) * self.def.displacement_m3() * self.def.chamber_ratio()
            / (4.0 * PI)
            * (self.omega / 5.0).tanh()
    }

    /// Advance by `dt` seconds; returns the raw acoustic source sample (Pa).
    pub fn step(&mut self, dt: f64, c: &Controls) -> f64 {
        let g = self.def.geometry;
        // each chamber's cycle angle: the crank's, or ⅔ of a Wankel's eccentric shaft
        let shaft_k = self.def.chamber_ratio();
        let crank_deg = self.theta.to_degrees() * shaft_k;
        let rpm_now = self.rpm();
        self.impacts_this_step = 0;
        // the ECU's throttle demand: the pedal, trimmed by a torque cut's air channel towards
        // the charge whose most retarded burn gives the cut's share
        let cut = c.torque_cut.clamp(0.0, 1.0);
        self.air_trim = if cut > 0.0 {
            let want = ((1.0 - cut) / ignition_efficiency(MAX_RETARD_DEG)).min(1.0);
            (self.air_trim + AIR_TRIM_GAIN * dt * (want - self.charge_share)).clamp(0.0, 1.0)
        } else {
            1.0
        };
        let demand = c.throttle * self.air_trim;
        // the ECU first decides whether it injects, then trims the idle accordingly
        self.fuel_cutoffs(c.throttle);
        self.idle_control(dt, c);
        self.plate_step(demand, dt);
        self.dashpot_step(self.plate, dt);
        self.valve_control(rpm_now, demand, dt);
        let (intake_valve, exhaust_valve) = self.valves();
        let evo = crate::units::wrap(exhaust_valve.open_deg, 720.0);
        let ivc = crate::units::wrap(intake_valve.open_deg + intake_valve.duration_deg, 720.0);
        let evc = crate::units::wrap(exhaust_valve.open_deg + exhaust_valve.duration_deg, 720.0);
        // the cut-offs stop the injections to come (each cylinder's at its exhaust opening,
        // `injected`); the port film still feeds the cylinders
        let inject = !self.overrun_cut && !self.limiter_cut;
        let (film_x, film_tau) = (self.def.intake.film_fraction, self.def.intake.film_tau_s);
        let film_x = if film_tau > 0.0 { film_x } else { 0.0 };
        // one intake event per cycle per port: the film evaporates over the cycle's period
        let film_share = crate::fuel::evaporated_share(
            4.0 * PI / (shaft_k * self.omega.abs()).max(1e-3),
            film_tau,
        );
        let wall_area = 2.0 * g.piston_area();
        let mean_piston_speed = mean_piston_speed(g.stroke_m, shaft_k * self.omega);
        match self.def.intake.model {
            IntakeModel::ZeroD => self.intake_net = None,
            IntakeModel::Fv => {
                if self.intake_net.as_ref().is_none_or(|n| n.dt != dt) {
                    self.intake_net = Some(
                        // the intake keeps the real-time cells: on 1 cm a RENESIS starved at idle
                        // and stalled (not its port coupling's step; FINDINGS 2026-11-19)
                        IntakeFv::new(
                            &self.def.intake,
                            self.def.plenum_volume_m3,
                            self.cyl.len(),
                            dt,
                        )
                        .with_scheme(self.fidelity.pipe_scheme)
                        .coupled_to_port(self.def.intake_valve.max_flow_area()),
                    );
                }
            }
        }
        match self.def.exhaust.model {
            ExhaustModel::Waveguide => {
                self.fv = None;
                if self.remote.0.is_none() && self.net.as_ref().is_none_or(|n| n.dt != dt) {
                    self.net = Some(ExhaustNet::with_memo(
                        &self.def.exhaust,
                        self.cyl.len(),
                        dt,
                        self.fidelity.lining_segment_m,
                        &mut self.eq_memo,
                    ));
                    if let Some(n) = &mut self.net {
                        n.set_duct_flow(self.def.sound.duct_flow);
                        n.set_silencer_flow(self.def.sound.silencer_flow);
                        n.set_duct_exit(false);
                        if self.fidelity.silencer_flow {
                            n.follow_flow_in_silencers();
                        }
                    }
                }
            }
            ExhaustModel::Fv => {
                self.net = None;
                if self.fv.as_ref().is_none_or(|n| n.dt != dt) {
                    self.fv = Some(
                        ExhaustFv::with_cells(
                            &self.def.exhaust,
                            self.cyl.len(),
                            dt,
                            &mut self.eq_memo,
                            self.fidelity.fv_cell_m,
                        )
                        .with_scheme(self.fidelity.pipe_scheme),
                    );
                    if self.fidelity.silencer_flow
                        && let Some(f) = &mut self.fv
                    {
                        f.follow_flow_in_silencers();
                    }
                }
                if self.def.sound.valve_jet <= 0.0
                    && self.def.sound.duct_flow <= 0.0
                    && self.def.sound.silencer_flow <= 0.0
                {
                    self.jet_net = None;
                } else if self.jet_net.as_ref().is_none_or(|n| n.dt != dt) {
                    self.jet_net = Some(ExhaustNet::with_memo(
                        &self.def.exhaust,
                        self.cyl.len(),
                        dt,
                        self.fidelity.lining_segment_m,
                        &mut self.eq_memo,
                    ));
                    if let Some(n) = &mut self.jet_net {
                        n.set_duct_flow(self.def.sound.duct_flow);
                        n.set_silencer_flow(self.def.sound.silencer_flow);
                        n.set_duct_exit(false);
                    }
                    self.jet_flows = vec![0.0; self.cyl.len()];
                }
            }
        }
        if self.flows.len() != self.cyl.len() {
            self.flows = vec![0.0; self.cyl.len()];
        }
        let blowby_area = BLOWBY_AREA_FRACTION * g.piston_area();

        let mut gas_torque = 0.0;
        let spark_rpm = self.rpm();
        let retard = torque_intervention(c.torque_cut, self.charge_share);
        let diesel = self.def.combustion.diesel().cloned();
        let n_cyl = self.cyl.len();
        for i in 0..n_cyl {
            let arriving = match (&self.net, &self.remote.0) {
                (Some(n), _) => n.arriving(i),
                (None, Some(r)) => r.arriving[i],
                (None, None) => 0.0,
            };
            let back_at_port = self
                .tail_groups
                .iter()
                .position(|g| g.contains(&i))
                .and_then(|t| self.tail_backpressure.get(t))
                .copied()
                .unwrap_or(0.0)
                // the turbine's inlet, the restriction the exhaust passes first
                + self
                    .turbo_seen
                    .map_or(0.0, |s| s.turbine_inlet_pa - ATM_PA);
            let prev = self.cyl[i].cycle_deg;
            let cur = crate::units::wrap(crank_deg - self.cyl[i].offset_deg, 720.0);
            let theta_c = deg_to_rad(cur);
            // The rod's and the liner's loads: each sign change throws a journal or the piston
            // across its clearance, an impact on the structure ([`crate::mechanical`])
            if g.rotor.is_none() && self.omega > 0.0 {
                if self.impact_forces.len() != self.cyl.len() {
                    self.impact_forces = vec![(0.0, 0.0); self.cyl.len()];
                }
                let m = crate::mechanical::reciprocating_mass_kg(g.bore_m);
                let p_gauge = self.cyl[i].gas.pressure() - ATM_PA;
                let rod = crate::mechanical::rod_axial_force(&g, theta_c, p_gauge, self.omega, m);
                let side =
                    crate::mechanical::piston_side_force(&g, theta_c, p_gauge, self.omega, m);
                let (rod0, side0) = self.impact_forces[i];
                let bank = self.bank_of.get(i).copied().unwrap_or(0);
                let snd = &self.def.sound;
                for (crossed, weight) in [
                    (rod0 * rod < 0.0, snd.main_bearings),
                    (side0 * side < 0.0, snd.piston_slap),
                ] {
                    if crossed {
                        let r = &mut self.impact_rng;
                        *r ^= *r << 13;
                        *r ^= *r >> 7;
                        *r ^= *r << 17;
                        let at = (*r >> 33) as usize % crate::mechanical::IMPACT_POINTS;
                        self.impacts.push((0.0, weight, bank, at));
                        self.impacts_this_step += 1;
                    }
                }
                self.impact_forces[i] = (rod, side);
            }
            // the injection for the charge to come is made during the exhaust stroke, onto the
            // closed valve: it starts as the exhaust valve opens and is done before the intake
            // opens; a cut decided after it started no longer reaches this charge
            if crossed(prev, cur, evo) {
                self.cyl[i].injected = inject;
            }

            // Piston motion: adiabatic work p·dV.
            let v_new = g.volume(theta_c);
            let th = self.thermo;
            let cs = &mut self.cyl[i];
            let p = cs.gas.pressure();
            cs.u_j -= p * (v_new - cs.gas.volume_m3);
            cs.gas.set_volume(v_new);
            settle(cs, &th);

            // Valve and outlet flows.
            // Both valve flows are planned from the same state (Jacobi) and each may close
            // at most half the pressure gap: during overlap, sequential full equalisation
            // with plenum then runner ping-pongs every substep (loud numerical chatter).
            // a rotary's ports open as the rotor's edge sweeps them, a cam's valve on its lift
            let (a_in, a_ex) = match &g.rotor {
                Some(r) => {
                    let sweep = r.port_sweep_m_per_deg();
                    (
                        intake_valve.swept_port_area(cur, sweep),
                        exhaust_valve.swept_port_area(cur, sweep),
                    )
                }
                None => (intake_valve.flow_area(cur), exhaust_valve.flow_area(cur)),
            };
            // The intake valve draws from the 0D plenum, or from its runner's last cell (1D).
            let f_in = (a_in > 0.0).then(|| match &self.intake_net {
                Some(net) => plan_exchange(&net.port_volume(i), &cs.gas, a_in, dt, VALVE_RELAX),
                None => plan_exchange(&self.plenum, &cs.gas, a_in, dt, VALVE_RELAX),
            });
            // The exhaust valve is its primary's boundary, solved by characteristics (Benson;
            // `valve_boundary`): the wave the pipe sends to the valve — the FV's first cell, or the
            // waveguide's arriving wave on its quiet gas — meets the cylinder through the valve.
            let pipe_area = match (&self.fv, &self.net, &self.remote.0) {
                (Some(fv), _, _) => fv.primary_area(),
                (None, Some(n), _) => n.primary_area(),
                (None, None, Some(r)) => r.a_pipe,
                _ => PI * 0.25 * self.def.exhaust.primary_diameter_m.powi(2),
            };
            let (lambda, t_back) = match &self.fv {
                Some(fv) => fv.port_lambda(i, cs.gas.pressure()),
                None => (
                    // the arriving wave on the primary's gas at rest at the atmosphere's pressure
                    // plus the tail's mean backpressure
                    crate::valve_boundary::lambda_of_wave(
                        cs.gas.pressure(),
                        arriving,
                        cs.port_t,
                        ATM_PA + back_at_port,
                    ),
                    cs.port_t,
                ),
            };
            // the boundary starts from this valve's last root (`valve_hint`)
            let hint = std::cell::Cell::new(cs.valve_hint);
            let plan_ex = |area: f64| {
                let mut h = hint.get();
                let pipe = crate::valve_boundary::Pipe {
                    area: pipe_area,
                    lambda,
                    t_back,
                };
                let f = crate::valve_boundary::valve_flow(&cs.gas, area, pipe, dt, &mut h);
                hint.set(h);
                f
            };
            // Reverse flow (pipe → cylinder) passes the valve against the port's curve with a lower
            // discharge coefficient than forward flow (Blair measures separate in/out maps).
            let fb_ex = (a_ex > 0.0).then(|| {
                let fb = plan_ex(a_ex);
                if fb.0.dm < 0.0 && self.def.exhaust_reverse_cd_ratio < 1.0 {
                    plan_ex(a_ex * self.def.exhaust_reverse_cd_ratio)
                } else {
                    fb
                }
            });
            let f_ex = fb_ex.map(|fb| fb.0);
            cs.valve_hint = hint.get();
            // the FV primary's first face takes the boundary's momentum (p + ρu²)
            if let (Some(fv), Some((_, b))) = (&mut self.fv, fb_ex) {
                let rho = crate::gas::GAMMA * b.p / (b.a * b.a);
                fv.add_valve_boundary(i, b.p + rho * b.u * b.u, dt);
            }
            if let Some(f) = f_ex
                && f.dm < 0.0
            {
                self.reversion_kg -= f.dm;
            }
            if let Some(f) = f_in {
                // dm > 0: intake → cylinder (fresh charge); < 0: the cylinder's gas backflows
                let into_cyl = Flow { dm: -f.dm, h: f.h };
                match &mut self.intake_net {
                    Some(net) => net.add_valve_flow(i, f.dm, f.h),
                    None => {
                        self.plenum.mass_kg -= f.dm;
                        self.plenum.energy_j -= f.dm * f.h;
                    }
                }
                let burned = intake_exchange(cs, f.dm);
                // port injection: the charge carries fuel unless the ECU cut its injection
                // (a diesel breathes air; its fuel is injected at the end of compression)
                let fresh = Composition {
                    burned,
                    fuelled: if cs.injected && diesel.is_none() {
                        1.0
                    } else {
                        0.0
                    },
                };
                cylinder_flow(cs, &th, into_cyl, fresh);
            }
            cs.port_flow = f_ex.map_or(0.0, |f| f.dm / dt);
            // the primary's gas is what the cylinder let out: backflow returns gas the primary
            // already holds (at its own temperature, which the port's `port_t` does not track)
            let out = f_ex.filter(|f| f.dm > 0.0);
            cs.port_outflow = out.map_or(0.0, |f| f.dm / dt);
            cs.port_enthalpy_flow = out.map_or(0.0, |f| f.dm / dt * f.h);
            let cyl_state = (cs.gas.pressure(), cs.gas.temperature());
            let port_t = cs.port_t;
            self.flows[i] = f_ex.map_or(0.0, |f| {
                // a reversion brings back burned gas
                let port = Composition {
                    burned: cs.port_xb,
                    fuelled: cs.comp.fuelled,
                };
                cylinder_flow(cs, &th, f, port);
                exhaust_source_flow(f.dm / dt, f.h)
            });
            // The valve's jet: its mixing noise, generated in the port, rides down the primary
            // with the pulse — a pressure added to the wave the valve sends. With the FV exhaust
            // it rides the jet net (`jet_net`): a small perturbation, linear on the gas dynamics.
            let jet_level = self.def.sound.valve_jet;
            let a_pipe = match (&self.net, &self.remote.0, &self.jet_net) {
                (Some(n), _, _) => Some(n.primary_area()),
                (None, Some(r), _) => Some(r.a_pipe),
                (None, None, Some(j)) => Some(j.primary_area()),
                _ => None,
            };
            if let Some(a_pipe) = a_pipe
                && jet_level > 0.0
                && a_ex > 0.0
            {
                if self.valve_jets.len() != n_cyl {
                    let base = self.rng;
                    self.valve_jets = (0..n_cyl)
                        .map(|k| crate::jet_noise::ValveJet::new(base.wrapping_add(101 + k as u64)))
                        .collect();
                }
                let c = crate::exhaust::C_PRIMARY;
                match &self.fv {
                    None => {
                        // the port: the atmosphere, the wave arriving and the one the flow sends
                        // (p⁺ + p⁻, finite-amplitude)
                        let sent = crate::valve_boundary::sent_wave(
                            arriving,
                            self.flows[i],
                            a_pipe,
                            c,
                            ATM_PA,
                        );
                        let p_port = crate::valve_boundary::wave_pressure(arriving + sent, ATM_PA);
                        let port = (p_port, port_t);
                        let p = self.valve_jets[i].step(cyl_state, port, a_ex, a_pipe, dt);
                        self.flows[i] += jet_level * p * a_pipe / c;
                    }
                    Some(fv) => {
                        // the port is the first FV cell's gas
                        let port = fv.port_state(i);
                        let p = self.valve_jets[i].step(cyl_state, port, a_ex, a_pipe, dt);
                        self.jet_flows[i] = jet_level * p * a_pipe / c;
                    }
                }
            }
            {
                let ex = &self.def.exhaust;
                let m = primary_gas_mass(ex, cs.port_t);
                let (dm, t_in) = f_ex.map_or((0.0, cs.port_t), |f| (f.dm, f.h / crate::gas::CP));
                // The unburnt mixture rides with the gas out of the cylinder into the primary
                // (see `fuel::PortMixture`), and a reversion brings some back.
                let out = if dm > 0.0 {
                    cs.slip.take_share(dm / (cs.gas.mass_kg + dm))
                } else {
                    crate::fuel::ExhaustMixture::default()
                };
                let a_wall = PI * ex.primary_diameter_m * ex.primary_length_m;
                cs.port_t = port_gas_temperature(cs.port_t, m, dm, t_in, cs.wall_t, a_wall, dt);
                if dm > 0.0 {
                    // what leaves for the turbine, at the port's temperature
                    self.turbo_acc.1 += dm;
                    self.turbo_acc.2 += dm * cs.port_t;
                }
                if dm > 0.0 {
                    cs.port_xb = (m * cs.port_xb + dm * cs.comp.burned) / (m + dm);
                }
                let r =
                    cs.port_mix
                        .step(out, (m, dm), (t_in, cs.port_t, ATM_PA), dt, AFTERBURN_TAU_S);
                cs.slip.add(r.back);
                self.fuel_ledger.exited += r.exit.fuel_kg;
                if r.heat_j > 0.0 {
                    let (rise, source) = primary_heat(r.heat_j, m, dt);
                    cs.port_t += rise;
                    self.flows[i] += source;
                    self.afterburn_j += r.heat_j;
                    self.fuel_ledger.afterburnt += r.heat_j / LHV_GASOLINE;
                }
                cs.wall_t += (cs.port_t - cs.wall_t) * (dt / PIPE_WALL_TAU_S);
            }
            if let (Some(fv), Some(f)) = (&mut self.fv, f_ex) {
                fv.add_valve_flow(i, f.dm, f.h);
            }
            // Blow-by past the rings into the (vented) crankcase. Small while running, but it
            // is what lets a charge trapped at a stop bleed off so the starter can turn it.
            let f = crate::gas::plan_with_reservoir(&cs.gas, &self.atm, blowby_area, dt, 1.0);
            let air = Composition {
                burned: 0.0,
                fuelled: 0.0,
            };
            cylinder_flow(cs, &th, f, air);
            settle(cs, &th);

            // Combustion events.
            // a valve closing strikes its seat (both kinds: one valve each, conservative), as hard
            // as its mass allows: a closing ramp's speed v into a seat of contact stiffness k
            // peaks at F = v·√(k·m) (a linear contact's half-sine), so a lighter valve than
            // Zheng's steel one strikes by √(ρ/ρ_steel) (ESTIMATE: the whole equivalent mass
            // scaling with the valve's material)
            let strike = SEAT_FORCE_N
                * (rpm_now / SEAT_FORCE_RPM)
                * (self.def.friction.valve_density_kg_m3 / crate::friction::STEEL_KG_M3)
                    .max(0.0)
                    .sqrt();
            // (a rotary's ports have no valves to strike)
            if g.rotor.is_none() && (crossed(prev, cur, evc) || crossed(prev, cur, ivc)) {
                self.seat_strikes.push((0.0, strike));
            }
            if crossed(prev, cur, evc) {
                cs.residual_kg = cs.gas.mass_kg;
                cs.reinducted_burned_kg = 0.0;
            }
            if crossed(prev, cur, ivc) {
                cs.trapped_kg = cs.gas.mass_kg;
                // the air channel's measure: this charge against the charges before the cut
                if cut > 0.0 && self.charge_ref > 0.0 {
                    self.charge_share = cs.trapped_kg / self.charge_ref;
                } else if cut > 0.0 {
                    // cut from the start: the first charge, still at the pedal's throttle
                    self.charge_ref = cs.trapped_kg;
                } else {
                    self.charge_ref += (cs.trapped_kg - self.charge_ref) * CHARGE_REF_WEIGHT;
                    self.charge_share = 1.0;
                }
                cs.armed = true;
                // The ECU meters the fuel for a stoichiometric charge of the fresh air it
                // finds, compensating the port film (Aquino); a cut injects nothing and the film
                // still gives back its share. What the last cycle left unburnt stays in.
                // the burned gas the intake gave back is no air to fuel
                let fresh =
                    (cs.trapped_kg - cs.residual_kg - cs.reinducted_burned_kg.max(0.0)).max(0.0);
                let air = if diesel.is_some() {
                    fresh
                } else {
                    fresh * AFR_STOICH / (1.0 + AFR_STOICH)
                };
                let film_x =
                    crate::fuel::deposit_fraction(film_x, cs.gas.pressure(), self.omega.abs());
                let fuel = if diesel.is_some() {
                    0.0
                } else if cs.injected {
                    cs.film.meter(air / AFR_STOICH, film_x, film_share).1
                } else {
                    cs.film.intake(0.0, film_x, film_share)
                };
                cs.residual_unburnt_kg = cs.slip.fuel_kg + cs.slip.air_kg;
                self.fuel_ledger.into_cylinders += fuel;
                cs.fuel_kg = fuel + cs.slip.fuel_kg;
                cs.air_kg = air + cs.slip.air_kg;
                cs.slip = crate::fuel::ExhaustMixture::default();
                cs.ref_p = cs.gas.pressure();
                cs.ref_v = cs.gas.volume_m3;
                cs.ref_t = cs.t_k;
                cs.fresh_share = 1.0 - cs.comp.burned;
                // the ECU reads the charge (speed, manifold, temperature) and times its spark
                let dilution = dilution_of(cs);
                let ratio = flame_ratio(
                    &g,
                    mean_piston_speed,
                    (cs.ref_p, cs.ref_t),
                    cs.gas.mass_kg / cs.ref_v,
                    cs.ref_v,
                    (1.0, dilution),
                );
                if ratio.is_finite() {
                    cs.flame = ratio;
                }
            }
            let spark_deg = 720.0
                - (spark_advance_deg(&self.def, cs.flame, spark_rpm) + self.idle_spark_deg
                    - retard);
            let mut new_burn = false;
            // The spark fires on the first step at or past its angle (within the half cycle
            // after it), so a timing that moved earlier past the crank still fires this charge,
            // and one that moved later cannot fire it again. A cut cylinder's charge passes.
            if let Some(d) = &diesel {
                // the pump injects at its advance, once per charge, if this charge was fuelled
                let soi = 720.0 - d.soi_btdc(rpm_now, self.def.idle_rpm, self.def.redline_rpm);
                if cs.armed && crate::units::wrap(cur - soi, 720.0) < 360.0 {
                    cs.armed = false;
                    if cs.injected && self.diesel_fuel > 0.0 {
                        let j = self.def.sound.combustion_jitter;
                        let mut draw =
                            || -> f64 { (0..3).map(|_| xorshift_noise(&mut self.rng)).sum() };
                        let (quantity, delay) = (draw(), draw());
                        let fuel = self.diesel_fuel
                            * d.full_fuel_kg(rpm_now, cs.air_kg)
                            * (1.0 + CHARGE_DISPERSION * j * quantity);
                        self.fuel_ledger.into_cylinders += fuel;
                        cs.fuel_kg += fuel;
                        // the delay ends when its integral reaches 1: starting off 0 spreads it
                        cs.delay = Some((DELAY_DISPERSION * j * delay, 0.0));
                    }
                }
                // the delay runs in the air the compression heats (Livengood–Wu integral of the
                // Hardenberg–Hase delay at each step's p, T); at its end the fuel lights
                if let Some((progress, since)) = cs.delay {
                    let step_deg = crate::units::wrap(cur - prev, 720.0);
                    let tau = ignition_delay_deg(
                        cs.gas.pressure() / 1e5,
                        cs.t_k,
                        mean_piston_speed,
                        d.cetane,
                    );
                    let (progress, since) = (progress + step_deg / tau, since + dt);
                    cs.delay = Some((progress, since));
                    if progress >= 1.0 {
                        cs.delay = None;
                        let (fuel, air) = (cs.fuel_kg, cs.air_kg);
                        let phi = fuel * AFR_STOICH_DIESEL / air.max(1e-12);
                        cs.burn = Some(Burn {
                            start_deg: cur,
                            duration_deg: WATSON_DURATION_DEG,
                            energy_j: crate::fuel::burnable(fuel, air)
                                * LHV_DIESEL
                                * COMBUSTION_EFFICIENCY
                                * cs.charge_bias,
                            released: 0.0,
                            fuel_kg: fuel,
                            air_kg: air,
                            watson: Some(Watson {
                                spray_delay: std::array::from_fn(|_| {
                                    0.5 * (xorshift_noise(&mut self.rng) + 1.0)
                                        * d.spray_spread_deg
                                        * self.def.sound.combustion_jitter
                                        / WATSON_DURATION_DEG
                                }),
                                // Watson's K₂ fits the whole nozzle's burn, its sprays' spread
                                // in it: one spray alone is sharper (ESTIMATE: half as wide,
                                // width ∝ K₂^(−1/K₁) with K₁ ≈ 2)
                                k2: 4.0 * Watson::new(phi, since * 1e3, rpm_now).k2,
                                ..Watson::new(phi, since * 1e3, rpm_now)
                            }),
                        });
                        // the premixed burn's pressure step at about the clearance volume,
                        // (γ − 1)·Q/V, rings the chamber: each lighting strikes it differently
                        let watson = Watson::new(phi, since * 1e3, rpm_now);
                        let v_c = g.displacement() / (g.compression_ratio - 1.0).max(1.0);
                        let q =
                            crate::fuel::burnable(fuel, air) * LHV_DIESEL * COMBUSTION_EFFICIENCY;
                        let strike = crate::combustion::ring_strike_pa(
                            self.def.sound.chamber_ring,
                            watson.beta,
                            q,
                            v_c,
                        );
                        for ((z, scale), (_, share)) in
                            cs.ring.iter_mut().zip(&mut cs.ring_scale).zip(RING_MODES)
                        {
                            *scale = 1.0 + RING_SPREAD * xorshift_noise(&mut self.rng);
                            let phase = PI * xorshift_noise(&mut self.rng);
                            let hit = 1.0 + 0.5 * xorshift_noise(&mut self.rng);
                            *z = (
                                strike * share * hit * phase.cos(),
                                strike * share * hit * phase.sin(),
                            );
                        }
                        (cs.fuel_kg, cs.air_kg) = (0.0, 0.0);
                        self.combustions += 1;
                    }
                }
            } else if cs.armed && crate::units::wrap(cur - spark_deg, 720.0) < 360.0 {
                cs.armed = false;
                // an empty or fuelless charge has no flame (`cycle_flame`)
                new_burn = c.ignition;
            }
            if diesel.is_some() && cs.ring[0] != (0.0, 0.0) {
                let c_gas = (crate::gas::GAMMA * crate::gas::R_AIR * cs.t_k.max(1.0)).sqrt();
                let decay = (-dt / RING_DECAY_S).exp();
                for ((z, scale), (rho, _)) in cs.ring.iter_mut().zip(&cs.ring_scale).zip(RING_MODES)
                {
                    let w = 2.0 * PI * draper_hz(rho, c_gas * scale, g.bore_m) * dt;
                    let (sin, cos) = w.sin_cos();
                    *z = (
                        decay * (z.0 * cos - z.1 * sin),
                        decay * (z.0 * sin + z.1 * cos),
                    );
                }
                // under a pascal it is silent: stop turning it
                if cs.ring[0].0.hypot(cs.ring[0].1) < 1.0 {
                    cs.ring = [(0.0, 0.0); 3];
                }
            }
            // The exhaust valve opens on whatever the flame has not burnt yet: it leaves
            // unburnt with the gas (a partial burn), as does a charge that never lit.
            if crossed(prev, cur, exhaust_valve.open_deg) {
                // fuel still waiting to light leaves with the gas, unburnt (below)
                cs.delay = None;
                if let Some(b) = cs.burn.take() {
                    cs.slip.add(b.unburnt());
                }
                if !cs.armed {
                    cs.slip.add(crate::fuel::ExhaustMixture {
                        fuel_kg: cs.fuel_kg,
                        air_kg: cs.air_kg,
                    });
                    (cs.fuel_kg, cs.air_kg) = (0.0, 0.0);
                }
            }
            if let Some(b) = &mut cs.burn {
                // Signed angle since the burn start, in (−360, 360]: the burn is created at
                // the spark, a few degrees *before* it starts, and must not wrap to "done".
                let mut since = crate::units::wrap(cur - b.start_deg, 720.0);
                if since > 360.0 {
                    since -= 720.0;
                }
                let x = match &b.watson {
                    Some(w) => w.burned(since / b.duration_deg),
                    None => wiebe(since, b.duration_deg),
                };
                cs.u_j += b.energy_j * (x - b.released);
                // what burns turns the fresh charge into products
                cs.comp.burned =
                    (cs.comp.burned + cs.fresh_share * (x - b.released)).clamp(0.0, 1.0);
                cs.mix_stale = true;
                self.fuel_energy_j += b.energy_j * (x - b.released);
                self.fuel_ledger.burnt +=
                    crate::fuel::burnable(b.fuel_kg, b.air_kg) * (x - b.released);
                b.released = x;
                if since > 2.0 * b.duration_deg {
                    cs.slip.add(b.unburnt());
                    cs.burn = None;
                }
            }

            // Wall heat loss, Woschni. The combustion term compares the pressure with the
            // motored one, a polytropic (n = 1.32) compression from intake closing.
            // the gas as settled this step before the flame's increment (one substep behind it:
            // the wall loss settles together with the burn below)
            let t_gas = cs.t_k;
            let p_gas = cs.gas.pressure();
            let exchange = gas_exchange(a_in, a_ex);
            let rise_k = if exchange {
                0.0
            } else {
                let p_mot = cs.ref_p * (cs.ref_v / v_new).powf(1.32);
                g.displacement() * cs.ref_t * (p_gas - p_mot) / (cs.ref_p * cs.ref_v)
            };
            let w = woschni_velocity(mean_piston_speed, exchange, rise_k);
            let htc = woschni_htc(g.bore_m, p_gas, t_gas, w);
            let area = wall_area + PI * g.bore_m * (v_new / g.piston_area());
            let q = (htc * area * (t_gas - WALL_TEMP_K) * dt).min(0.5 * cs.u_j);
            cs.u_j -= q;
            settle(cs, &th);
            self.wall_heat_j += q;

            // on the shaft: dV/dφ = dV/dψ · dψ/dφ
            gas_torque +=
                (cs.gas.pressure() - ATM_PA) * g.piston_area() * g.dpos_dtheta(theta_c) * shaft_k;

            cs.cycle_deg = cur;

            if new_burn {
                // the flame this charge lights: its delay, burn and their dispersion scale
                // from the preset's values at the reference state (see `flame_ratio`)
                // This cycle's charge as the spark finds it (Heywood §9.4.2): the mixture near
                // the plug — its A/F (σ 2–6 % of the mean, Fig. 9-34a: 4 %) and its residual
                // (CO₂ scatter ±9 %, Fig. 9-34b) — and the turbulence there
                // ([`TURBULENCE_DISPERSION`]), which moves the flame's angles as u′^(−2/3)
                // (Hires eqs. 6–7). The flame the ECU timed (`cs.flame`) is the mean one. The
                // mean A/F is the charge's own: the injection and what the port film gave back.
                let (dilution, ref_p, ref_t, ref_v, bias) = (
                    dilution_of(cs),
                    cs.ref_p,
                    cs.ref_t,
                    cs.ref_v,
                    cs.charge_bias,
                );
                let (fuel, air) = (cs.fuel_kg, cs.air_kg);
                let phi = fuel * AFR_STOICH / air.max(1e-12);
                let rho_ivc = cs.trapped_kg / cs.ref_v;
                let j = self.def.sound.combustion_jitter;
                // three near-Gaussian draws of unit σ (each a sum of three uniforms of ±1)
                let mut draw = || -> f64 { (0..3).map(|_| self.noise()).sum() };
                let draws = (j * draw(), j * draw(), j * draw());
                let charge = 1.0 + CHARGE_DISPERSION * j * draw();
                let flame = cycle_flame(
                    &g,
                    mean_piston_speed,
                    (ref_p, ref_t),
                    rho_ivc,
                    ref_v,
                    (phi, dilution),
                    draws,
                );
                // the charge itself: each cylinder breathes a fixed few percent apart from the
                // others, and each cycle a little more or less ([`CHARGE_DISPERSION`])
                let var = bias * charge;
                let cs = &mut self.cyl[i];
                // a mixture whose flame cannot propagate does not light: it waits for the
                // exhaust valve, unburnt
                if let Some(ratio) = flame {
                    let duration = self.def.burn_duration_deg * ratio;
                    cs.burn = Some(Burn {
                        start_deg: crate::units::wrap(
                            spark_deg + IGNITION_DELAY_DEG * ratio,
                            720.0,
                        ),
                        duration_deg: duration,
                        energy_j: burn_energy(fuel, air, var),
                        released: 0.0,
                        fuel_kg: fuel,
                        air_kg: air,
                        watson: None,
                    });
                    (cs.fuel_kg, cs.air_kg) = (0.0, 0.0);
                    self.combustions += 1;
                }
            }
        }
        // Acoustic source: what the tail pipes radiate.
        // advance the exhaust; what each tail radiates is read below (`last_tails`)
        let rpm = self.rpm();
        // the gas before a turbine is at its inlet's pressure, its pulses that much less of it
        let upstream_pa = self.turbo_seen.map_or(ATM_PA, |s| s.turbine_inlet_pa);
        // and its pulses meet the turbine's nozzle on their way to the tail
        let turbine_dp_dm = self.turbo_seen.map_or(0.0, |s| s.turbine_dp_dm);
        match (&mut self.net, &mut self.fv, &mut self.remote.0) {
            (_, Some(fv), _) => {
                // the designed paths' friction and silencers follow the mean flow, as below
                self.friction_age += 1;
                if self.friction_age >= 64 {
                    self.friction_age = 0;
                    fv.set_mean_flow(&self.tail_mean_flow);
                }
                fv.set_outflow_mach(&self.tail_mach);
                fv.set_engine_speed(rpm);
                fv.set_turbine_resistance(turbine_dp_dm);
                fv.step();
                if let Some(j) = &mut self.jet_net {
                    // with the gas temperature the jet net walks the pipes' heat on the cycle
                    // means, as the waveguide net does: the gas the tails' jets leave at
                    let heat = self.def.exhaust.gas_temperature && self.friction_age == 0;
                    if heat && self.port_k_ready {
                        j.set_port_temperature(&self.cyl_port_k);
                    }
                    let mean = heat.then_some(crate::exhaust::NetMeans {
                        cylinders: &self.cyl_mean_flow,
                        branches: &self.tail_mean_flow,
                        rpm,
                        upstream_pa,
                        turbine_dp_dm,
                    });
                    j.prepare(&self.tail_mach, mean);
                    j.set_engine_speed(rpm);
                    // the duct flow noise rides the jet net on the FV gas's own flow
                    fv.site_flows(&mut self.site_flows);
                    j.set_site_flows(&self.site_flows);
                    j.step(&self.jet_flows);
                    self.jet_flows.iter_mut().for_each(|f| *f = 0.0);
                }
            }
            (Some(net), None, _) => {
                // the mean flows move over cycles: the pipes' friction follows them every 64 steps
                self.friction_age += 1;
                let due = self.friction_age >= 64;
                if due {
                    self.friction_age = 0;
                }
                let mean = due.then_some(crate::exhaust::NetMeans {
                    cylinders: &self.cyl_mean_flow,
                    branches: &self.tail_mean_flow,
                    rpm,
                    upstream_pa,
                    turbine_dp_dm,
                });
                if due && self.port_k_ready {
                    net.set_port_temperature(&self.cyl_port_k);
                }
                net.prepare(&self.tail_mach, mean);
                net.step(&self.flows);
            }
            (None, None, Some(r)) => {
                // the net runs elsewhere: stage this step; a full block goes out and the one
                // before it comes back; the next step's waves come from the primaries' lines
                self.friction_age += 1;
                let due = self.friction_age >= 64;
                if due {
                    self.friction_age = 0;
                }
                r.stage.steps += 1;
                r.stage.flows.extend_from_slice(&self.flows);
                r.stage.mach.extend_from_slice(&self.tail_mach);
                r.stage.has_mean.push(due);
                if due {
                    r.stage.mean.extend_from_slice(&self.cyl_mean_flow);
                    r.stage.mean.extend_from_slice(&self.tail_mean_flow);
                    r.stage.mean.push(rpm);
                    r.stage.mean.push(upstream_pa);
                    r.stage.mean.push(turbine_dp_dm);
                    r.probe.set_mean_pressure(upstream_pa);
                    r.probe.set_mean_flow(&self.cyl_mean_flow);
                }
                r.taken += 1;
                if r.stage.steps == r.block {
                    r.hand_over();
                }
                r.probe.advance();
                r.probe
                    .arriving((r.taken - r.applied) as usize, &mut r.arriving);
            }
            _ => {}
        }
        if self.listener.as_ref().is_none_or(|l| l.0 != dt) {
            let (ex, snd) = (&self.def.exhaust, &self.def.sound);
            let l = Listener::with_heights(
                self.tail_pipes,
                // a merged exhaust leaves through its one outlet: the branches' shares of it
                // radiate from one place, whatever the tails' spacing says
                if ex.merge.is_some() {
                    0.0
                } else {
                    ex.tail_spacing_m
                },
                snd.listener_distance_m,
                snd.listener_angle_deg,
                PI * 0.25 * ex.radiating_diameter().powi(2),
                dt,
                snd.heights(),
                snd.ground,
                snd.street(),
            )
            .with_engine_at(
                self.def.vehicle.engine_ahead_m,
                &self.engine_sources_across(),
            )
            // the wind's eddies on the way to the ear (a fixed seed: the engine stays
            // deterministic)
            .with_air_turbulence(snd.wind_friction_m_s, snd.heights(), 0x7E1B_A11E);
            // a bay in a car's body screens the engine from an ear behind it; the engine's
            // sources at half the roof's height (ESTIMATE: the bay's middle)
            let v = &self.def.vehicle;
            let l = if v.engine_bay.is_some() && v.body_height_m > 0.0 {
                // the screen is on the engine's own noise (the block's sides); the intake's
                // mouth, its last source, is heard as before (user, 2026-11-17: the body's
                // test isolated, intake and exhaust untouched)
                let mouth = l.engine_sources().saturating_sub(1);
                l.with_body(
                    v.body_height_m,
                    0.5 * v.body_height_m,
                    snd.listener_height_m,
                )
                .unscreened(mouth)
            } else {
                l
            };
            self.listener = Some((dt, l));
            self.bank_of = self
                .def
                .layout
                .place(self.cyl.len())
                .iter()
                .map(|p| p.0)
                .collect();
            self.n_banks = self.bank_of.iter().max().map_or(1, |b| b + 1);
            // one filter per bank's side of the block, and one more for the intake's mouth when
            // it draws inside the bay
            self.bay = match &self.def.vehicle.engine_bay {
                Some(b) => (0..self.n_banks + usize::from(b.intake_inside))
                    .map(|_| crate::engine_bay::BayFilter::new(b, dt))
                    .collect(),
                None => Vec::new(),
            };
        }
        let n_tails = match (&self.net, &self.fv, &self.remote.0) {
            (_, Some(fv), _) => fv.last_tails().len(),
            (Some(net), None, _) => net.last_tails().len(),
            (None, None, Some(r)) => r.tails_now.len(),
            _ => 0,
        };
        let throttle_area = self.throttle_area(self.plate);
        // 0D: throttle into the plenum. 1D: the network steps itself (ITBs take the same area each).
        let (throttle_dm, _induction, drawn) = match &mut self.intake_net {
            Some(net) => {
                // `throttle_diameter_m` is the total equivalent opening; ITBs share it.
                let area = if self.def.intake.individual_throttles {
                    throttle_area / self.cyl.len().max(1) as f64
                } else {
                    throttle_area
                };
                if let Some(s) = self.turbo_seen {
                    net.set_inlet(s.boost_pa, s.boost_t_k);
                }
                let induction = net.step(area);
                (-net.last_inducted(), induction, net.drawn_rate())
            }
            None => {
                // the throttle draws from the compressor's delivery, if there is a turbo
                let supply = self.turbo_seen.map_or(self.atm, |s| Reservoir {
                    pressure_pa: s.boost_pa,
                    temperature_k: s.boost_t_k,
                });
                let dm = exchange_with_reservoir(&mut self.plenum, &supply, throttle_area, dt);
                // `dm` is the atmosphere's change: negative drawing in
                (dm, 0.0, -dm / dt)
            }
        };

        // The turbo, stepped every [`TURBO_EVERY`] steps on what the engine sent it meanwhile
        // (quasi-steady: its shaft's lag is tenths of a second)
        // the blow-off valve's diaphragm: open while the manifold is under the boost by its
        // spring (the throttle shut, or nearly, on boost)
        let bov_open = self
            .turbo_state
            .is_some_and(|s| s.boost_pa - self.plenum_pressure_pa() > BOV_CRACK_PA);
        if let Some(t) = &mut self.turbo {
            self.turbo_acc.0 += 1;
            self.turbo_acc.3 += drawn.max(0.0) * dt;
            if self.turbo_acc.0 >= TURBO_EVERY {
                let span = self.turbo_acc.0 as f64 * dt;
                let m = turbo_mean_flows(self.turbo_mean, self.turbo_acc, dt);
                self.turbo_mean = m;
                self.turbo_state = Some(t.step(m.0, m.1, m.2, bov_open, span));
                self.turbo_acc = (0, 0.0, 0.0, 0.0);
            }
        }

        // what the engine sees of the turbo follows its steps continuously
        if let Some(target) = self.turbo_state {
            self.turbo_seen = Some(match self.turbo_seen {
                Some(s) => {
                    let f = |a: f64, b: f64| lag(a, b, dt, TURBO_SEEN_TAU_S);
                    crate::turbo::TurboState {
                        boost_pa: f(s.boost_pa, target.boost_pa),
                        boost_t_k: f(s.boost_t_k, target.boost_t_k),
                        turbine_inlet_pa: f(s.turbine_inlet_pa, target.turbine_inlet_pa),
                        turbine_dp_dm: f(s.turbine_dp_dm, target.turbine_dp_dm),
                        ..target
                    }
                }
                None => target,
            });
        }

        // what a valve took beyond its runner's reach was never in the runner: its cylinder
        // gives it back (mass conserved; a starved port otherwise fed its cylinder from nothing)
        if let Some(net) = &mut self.intake_net {
            let th = self.thermo;
            for (i, cs) in self.cyl.iter_mut().enumerate() {
                let m = net.take_unserved(i);
                if m > 0.0 {
                    cylinder_out(cs, m.min(0.5 * cs.gas.mass_kg));
                    settle(cs, &th);
                }
            }
        }

        self.inducted_kg -= throttle_dm;

        // The intake mouth is a sink of the air it draws in: a monopole of volume flow
        // −ṁ/ρ₀ (1D: what the trumpets take in; 0D: the throttle's flow), heard from the
        // tails' mean distance — no gain chosen by ear. `sound.intake` scales it (1 = physical).
        // `drawn`: the mouth's mass flow into the engine, kg/s (1D: held between FV steps). With
        // a turbo the air filter's flow is the compressor's: the throttle's swings reach it
        // through the charge air's low-pass (`TurboState::charge_tau_s`)
        let heard = match self.turbo_state {
            Some(s) => {
                self.compressor_flow = lag(self.compressor_flow, drawn, dt, s.charge_tau_s);
                self.compressor_flow
            }
            None => drawn,
        };
        // through the air cleaner's box and snorkel to its mouth ([`crate::air_cleaner`])
        let cleaner = self.cleaner_def();
        let heard = match cleaner {
            Some(def) => {
                if self.air_cleaner.as_ref().is_none_or(|c| c.0 != dt) {
                    self.air_cleaner = Some((dt, crate::air_cleaner::AirCleaner::new(&def, dt)));
                }
                self.air_cleaner
                    .as_mut()
                    .map_or(heard, |c| c.1.process(heard))
            }
            None => heard,
        };
        let snd = &self.def.sound;
        // the surge tank's wall breathes out beside the mouths ([`crate::intake_fv::TankWall`]):
        // heard from the same place, through the same bay openings
        let wall = self.intake_net.as_ref().map_or(0.0, |n| n.wall_rate());
        let intake_flow = snd.intake * (wall - heard / AIR_DENSITY);
        self.texture_signal = intake_flow;
        // each tail's jet: its exit velocity u = (ρc·u)/ρc, its own distance to the listener
        // Exit velocity at each tail: the mean is mass continuity, ṁ/(ρA), with ṁ the exhaust
        // valves' flow averaged over a cycle; the swing is the waveguide's, without its own
        // average (a linear line's DC is no flow: losses and reflections do not conserve it).
        if self.tail_groups.len() != n_tails {
            let mut groups = self.def.exhaust.groups(self.cyl.len());
            groups.resize(n_tails, Vec::new());
            self.tail_groups = groups;
            self.tail_mean_flow = vec![0.0; n_tails];
            self.tail_dc = vec![0.0; n_tails];
            self.tail_u = vec![0.0; n_tails];
            self.tail_u_mean = vec![0.0; n_tails];
            self.tail_k = vec![TAIL_T_K; n_tails];
            self.tail_backpressure = vec![0.0; n_tails];
            self.exit_losses = Some(self.def.exhaust.exit_losses());
            self.tail_mach = vec![0.0; n_tails];
        }
        // one engine cycle (two turns), bounded for a stopped or racing crank
        let k = (dt * shaft_k * self.omega.abs() / (4.0 * PI)).clamp(dt, 1.0);
        {
            if self.cyl_mean_flow.len() != self.cyl.len() {
                self.cyl_mean_flow = vec![0.0; self.cyl.len()];
            }
            for (mean, cs) in self.cyl_mean_flow.iter_mut().zip(&self.cyl) {
                *mean += (cs.port_flow - *mean) * k;
            }
            if self.def.exhaust.gas_temperature {
                if self.cyl_mean_enthalpy_flow.len() != self.cyl.len() {
                    self.cyl_mean_outflow = vec![0.0; self.cyl.len()];
                    self.cyl_mean_enthalpy_flow = vec![0.0; self.cyl.len()];
                    self.cyl_port_k = vec![crate::pipe_heat::AMBIENT_K; self.cyl.len()];
                }
                for (i, cs) in self.cyl.iter().enumerate() {
                    let m = &mut self.cyl_mean_outflow[i];
                    *m += (cs.port_outflow - *m) * k;
                    let m = *m;
                    let h = &mut self.cyl_mean_enthalpy_flow[i];
                    *h += (cs.port_enthalpy_flow - *h) * k;
                    // the outflow's mean temperature, h/c_p
                    if m > 1e-6 {
                        self.cyl_port_k[i] =
                            (*h / (m * crate::gas::CP)).clamp(crate::pipe_heat::AMBIENT_K, 2500.0);
                    }
                }
                self.mean_cycles = (self.mean_cycles + k).min(3.0);
                self.port_k_ready |=
                    self.mean_cycles >= 3.0 && self.cyl_mean_outflow.iter().all(|&m| m > 1e-6);
            }
            if self.def.exhaust.gas_temperature
                && let Some(n) = self.net.as_ref().or(self.jet_net.as_ref())
            {
                for (t, k) in self.tail_k.iter_mut().enumerate() {
                    if let Some(g) = n.tail_gas_k(t) {
                        *k = g;
                    }
                }
            }
            for t in 0..n_tails {
                let m: f64 = self.tail_groups[t]
                    .iter()
                    .map(|&i| self.cyl[i].port_flow)
                    .sum();
                self.tail_mean_flow[t] += (m - self.tail_mean_flow[t]) * k;
                let losses = self
                    .exit_losses
                    .get_or_insert_with(|| self.def.exhaust.exit_losses());
                let (back, u_mean) = tail_exit(self.tail_mean_flow[t], losses, self.tail_k[t]);
                self.tail_backpressure[t] = back;
                self.tail_mach[t] = u_mean / crate::exhaust::C_TAIL;
                self.tail_u_mean[t] = u_mean;
            }
            // Banks that merge (`exhaust.merge`) leave through the same outlets: one jet of
            // their summed area carries the whole flow (each tail's own would count it twice).
            if self.def.exhaust.merge.is_some() {
                let d = self.def.exhaust.jet_diameter();
                let outlets = crate::exhaust::ExitLosses {
                    outlet_area: std::f64::consts::PI * 0.25 * d * d,
                    friction: 0.0,
                    laminar: 0.0,
                };
                // one gas leaves them all: the tails' mean
                let t_k = self.tail_k.iter().sum::<f64>() / self.tail_k.len().max(1) as f64;
                let (_, u) = tail_exit(self.tail_mean_flow.iter().sum(), &outlets, t_k);
                self.tail_u_mean.iter_mut().for_each(|v| *v = u);
            }
        }
        if snd.flow_noise > 0.0 && self.listener.is_some() && self.jets.len() != n_tails {
            // seeded from the engine's own generator: deterministic for a seed
            let base = self.rng;
            self.jets = (0..n_tails)
                .map(|k| JetNoise::new(base.wrapping_add(k as u64 + 1)))
                .collect();
        }
        // The block: every cylinder's pressure shakes the same structure, which radiates it as
        // combustion noise, heard from the tails' mean distance like the intake mouth.
        // The valves striking their seats shake the same structure through the head, a force
        // F standing for a pressure F/A_bore on it (the path the gas force takes): the
        // valvetrain's ticking (`sound.mechanical`, 1 = physical).
        let mut seat_force = 0.0;
        for (t, peak) in self.seat_strikes.iter_mut() {
            seat_force += seat_pulse(*peak, *t);
            *t += dt;
        }
        self.seat_strikes.retain(|(t, _)| *t <= SEAT_PULSE_S);
        // The mechanical impacts: one level for all of them, the measured petrol engine's at
        // this speed and load (`mechanism_dba_at_1m_loaded`: Raff's crank mechanism alone), shared among the impacts of the last cycle — each
        // Ungar & Ross's decaying pulse (`mechanical::impact_pulse`) through the block's response, A-weighted
        // energy `impact_unit` at 1 m, so their train's power is the curve's.
        let mut impact = [0.0; 2];
        {
            let period = if rpm_now > 0.0 {
                120.0 / rpm_now
            } else {
                f64::INFINITY
            };
            self.impact_count.0 += self.impacts_this_step;
            self.impact_count.1 += dt;
            if self.impact_count.1 >= period {
                self.impact_count.2 = self.impact_count.0 as f64 / self.impact_count.1;
                self.impact_count.0 = 0;
                self.impact_count.1 = 0.0;
            } else if !period.is_finite() {
                self.impact_count = (0, 0.0, 0.0);
            }
            if self.impact_unit.is_none_or(|u| u.0 != dt) {
                self.impact_unit = Some((dt, crate::mechanical::unit_impact_energy(dt)));
            }
            let unit = self.impact_unit.map_or(0.0, |u| u.1);
            let rate = self.impact_count.2;
            // the measured curve is the mechanism's own: a gasoline engine's noise is mechanical
            // (Raff & Perry 1973 Fig. 11: motored without its head, as loud as fired; Anderton,
            // SAE 790270), so the impacts carry all of it whether the engine fires or not,
            // at the load the manifold says: shut (no load) at NO_LOAD_MAP_RATIO of an
            // atmosphere, full at one (a boosted engine reads full)
            let map = self.plenum_pressure_pa() / crate::units::ATM_PA;
            let load = (map - NO_LOAD_MAP_RATIO) / (1.0 - NO_LOAD_MAP_RATIO);
            let whole = crate::mechanical::rms_pa_from_dba(
                crate::mechanical::mechanism_dba_at_1m_loaded(rpm_now, load),
            );
            let target = whole * whole;
            let amp = if rate > 0.0 && unit > 0.0 {
                (target / (rate * unit)).sqrt()
            } else {
                0.0
            };
            let n_banks = self.n_banks.clamp(1, 2);
            if self
                .impact_modes
                .as_ref()
                .is_none_or(|m| m.0 != dt || m.1.len() != n_banks)
            {
                let modes = (0..n_banks)
                    .map(|_| {
                        crate::structure::BlockModes::new(crate::mechanical::IMPACT_POINTS, dt)
                    })
                    .collect();
                self.impact_modes = Some((dt, modes));
            }
            if let Some((_, modes)) = &mut self.impact_modes {
                for (b, m) in modes.iter_mut().enumerate() {
                    self.impact_inputs.clear();
                    for (t, weight, bank, at) in &self.impacts {
                        if (*bank).min(n_banks - 1) == b {
                            self.impact_inputs.push((
                                *at,
                                *weight * amp * crate::mechanical::impact_pulse(1.0, *t),
                            ));
                        }
                    }
                    impact[b] = m.process_at(&self.impact_inputs);
                }
            }
            for i in self.impacts.iter_mut() {
                i.0 += dt;
            }
            self.impacts
                .retain(|(t, _, _, _)| *t <= 12.0 * crate::mechanical::IMPACT_TAU_S);
        }
        // (always run: a few multiplies a step, and an engine without either is silent here).
        // Per bank: a bank's side of the block carries its own cylinders' combustion (Anderton's
        // response is the whole engine's for one cylinder's pressure, so each of the n banks'
        // sides radiates 1/n of it: at the firing orders the sides add up to the whole, and
        // what one bank fires and the other does not stays apart to be heard from either side).
        let n_banks = self.n_banks.clamp(1, 2);
        let mut block = [0.0; 2];
        if self
            .impact_structure
            .as_ref()
            .is_none_or(|s| s.0 != dt || s.1.len() != n_banks)
        {
            self.impact_structure = Some((
                dt,
                (0..n_banks)
                    .map(|_| crate::mechanical::ImpactRadiation::new(dt))
                    .collect(),
            ));
        }
        {
            if self
                .structure
                .as_ref()
                .is_none_or(|s| s.0 != dt || s.1.len() != 2 * n_banks)
            {
                // the combustion's block (the first n_banks) a petrol one when the engine
                // fires by spark ([`crate::structure::PETROL_EXTRA_SA_DB`]); the valve seats'
                // ticks (the rest) keep the structure their level was set through
                let spark = self.def.combustion.is_spark();
                let s = (0..2 * n_banks)
                    .map(|i| {
                        if spark && i < n_banks {
                            StructureResponse::petrol(dt)
                        } else {
                            StructureResponse::new(dt)
                        }
                    })
                    .collect();
                self.structure = Some((dt, s));
            }
            let seats = seat_force / g.piston_area() / n_banks as f64;
            // The seats tick in the head, under the valve cover, and the pistons and journals
            // knock in the bores and the crankcase: what they shake radiates into the bay and
            // leaves through it (`vehicle.engine_bay`; heard without it, a LFA idle's 2–4 kHz sat
            // 12–20 dB over recorded ones, docs/FINDINGS.md 2026-11-05). The combustion shakes the whole block, whose skirt and sump radiate into the open
            // underside: it is heard without the bay (ESTIMATE: the bay taken as closed above
            // the head only; with the whole block behind it the LFA at 6700 rpm full load loses
            // the 3–4 kHz orders the dyno recording has, docs/FINDINGS.md 2026-11-01).
            if let Some((_, s)) = &mut self.structure {
                let (comb, head) = s.split_at_mut(n_banks);
                for (b, out) in block.iter_mut().enumerate().take(n_banks) {
                    let bank = self.cyl.iter().zip(&self.bank_of).filter(|&(_, &k)| k == b);
                    let voice = snd.block_modes;
                    let p = if voice > 0.0 {
                        let n = self.cyl.len();
                        if self.block_modes.as_ref().is_none_or(|m| m.0 != dt) {
                            let modes = (0..n_banks)
                                .map(|_| BlockModes::new(n / n_banks, dt))
                                .collect();
                            self.block_modes = Some((dt, modes, Vec::with_capacity(n)));
                        }
                        // just filled when missing
                        let Some(bm) = self.block_modes.as_mut() else {
                            continue;
                        };
                        bm.2.clear();
                        bm.2.extend(bank.map(|(cs, _)| {
                            cs.gas.pressure() + cs.ring.iter().map(|z| z.0).sum::<f64>()
                        }));
                        let mean = bm.2.iter().sum::<f64>() / bm.2.len().max(1) as f64;
                        let modal = bm.1[b].process(&bm.2);
                        // the bank's cylinders as `combustion_drive` takes them, their sum over
                        // √n: the mean (or its modal voice) times √n
                        let root_n = (bm.2.len().max(1) as f64).sqrt();
                        crate::structure::combustion_drive(
                            [root_n * ((1.0 - voice) * mean + voice * modal)],
                            g.bore_m,
                        ) / n_banks as f64
                    } else {
                        crate::structure::combustion_drive(
                            bank.map(|(cs, _)| {
                                cs.gas.pressure() + cs.ring.iter().map(|z| z.0).sum::<f64>()
                            }),
                            g.bore_m,
                        ) / n_banks as f64
                    };
                    let ticks = head[b].process(snd.mechanical * seats);
                    let struck = self
                        .impact_structure
                        .as_mut()
                        .and_then(|s| s.1.get_mut(b))
                        .map_or(0.0, |r| r.process(impact[b]));
                    let inside = ticks + struck;
                    let inside = self.bay.get_mut(b).map_or(inside, |f| f.process(inside));
                    let burn = comb[b].process(snd.block * p);
                    *out = burn + inside;
                }
            }
        };
        self.structure_out = block.iter().sum();
        // the engine's own sources, heard from where it sits: each bank's side of the block, and
        // the intake mouth on the centre line. The mouth is the air box's inlet ducts if there
        // is one (their total area), else a runner's trumpet with individual throttles, else
        // the throttle bore. The trumpets are not split by bank: without the surge tank between
        // them and the air, a bank's five trumpets heard apart put the LFA's 5th cycle order
        // 16 dB over a real one's (docs/FINDINGS.md, 2026-10-29); one point cancels it as the
        // tank would damp it.
        let cleaner_mouth = self.cleaner_def().map(|c| c.mouth_area());
        let mouth_area = match (&self.def.intake.airbox, cleaner_mouth) {
            (Some(b), _) => b.ducts.max(1) as f64 * PI * 0.25 * b.duct_diameter_m.powi(2),
            (None, Some(a)) => a,
            (None, None) => {
                let d = if self.def.intake.individual_throttles {
                    self.def.intake.runner_diameter_m
                } else {
                    self.def.throttle_diameter_m
                };
                PI * 0.25 * d * d
            }
        };
        let rest = match &mut self.listener {
            Some((_, l)) => {
                let mut rest = 0.0;
                for (b, &p) in block.iter().enumerate().take(n_banks) {
                    rest += l.from_engine_at(b, l.spread_from_1m_at(b, p));
                }
                let at_mouth = l.radiate_mouth_at(n_banks, intake_flow, mouth_area);
                // a mouth in the bay is heard through its openings ([`EngineBay::intake_inside`])
                let at_mouth = match self.bay.get_mut(n_banks) {
                    Some(f) => f.process(at_mouth),
                    None => at_mouth,
                };
                self.intake_heard = at_mouth;
                // a turbo's blow-off valve venting to the air on a lift-off (a recirculating one
                // vents into the intake, unheard): the jet of what it lets out,
                // through its own bore at the delivered air's density (the turbulent mixing
                // noise as at the tails), heard from the engine with the mouths
                let bov = match (&self.def.turbo, self.turbo_state) {
                    (Some(t), Some(s))
                        if snd.blow_off > 0.0 && t.bov_area_m2 > 0.0 && !t.bov_recirculating =>
                    {
                        let (v, d, rho) = bov_jet(&s, t.bov_area_m2);
                        let p = self.bov_jet.step(v, d, rho, 1.0, dt);
                        snd.blow_off * l.spread_from_1m_at(n_banks, p)
                    }
                    _ => 0.0,
                };
                // the compressor's tone, heard from the engine with the mouths
                let whine = match (&self.def.turbo, self.turbo_state) {
                    (Some(t), Some(s)) if snd.compressor_whine > 0.0 => {
                        let p = self.compressor_tone.step(t, s.shaft_rpm, dt);
                        snd.compressor_whine * l.spread_from_1m_at(n_banks, p)
                    }
                    _ => 0.0,
                };
                rest + l.from_engine_at(n_banks, at_mouth + bov + whine)
            }
            None => 0.0,
        };
        let audio = if let Some(r) = self.remote.0.as_mut() {
            // the net runs elsewhere: the sound of the step `2·block` before is finished now
            // (the same samples, in the same order)
            let mut u = r.spare.pop().unwrap_or_default();
            u.clone_from(&self.tail_u_mean);
            r.pending.push_back((rest, k, u));
            if r.pending.len() > 2 * r.block {
                self.finish_remote_step(dt).unwrap_or(0.0)
            } else {
                0.0
            }
        } else {
            let mut tails = std::mem::take(&mut self.tails_buf);
            match (&self.net, &self.fv) {
                (_, Some(fv)) => {
                    tails.clear();
                    tails.extend_from_slice(fv.last_tails());
                    if let Some(j) = &self.jet_net {
                        for (t, &n) in tails.iter_mut().zip(j.last_tails()) {
                            *t += n;
                        }
                    }
                }
                (Some(net), None) => {
                    tails.clear();
                    tails.extend_from_slice(net.last_tails());
                }
                _ => tails.clear(),
            }
            let u = std::mem::take(&mut self.tail_u_mean);
            let a = self.tails_sound(&tails, &u, rest, k, dt);
            self.tail_u_mean = u;
            self.tails_buf = tails;
            a
        };

        // Crank dynamics.
        let starter = if c.starter && rad_s_to_rpm(self.omega) < 600.0 {
            self.def.starter_torque_nm
        } else {
            0.0
        };
        let net = gas_torque + starter - self.friction_torque() - c.load_torque_nm;
        let brake = gas_torque - self.friction_torque();
        let k = (dt / TORQUE_AVG_TAU_S).min(1.0);
        self.torque_avg += (brake - self.torque_avg) * k;
        match c.hold_rpm {
            Some(rpm) => self.omega = rpm_to_rad_s(rpm),
            None => {
                let j = self.def.flywheel_inertia_kgm2 + c.extra_inertia_kgm2;
                self.omega = (self.omega + net / j * dt).max(0.0);
            }
        }
        self.theta = crate::units::wrap(self.theta + self.omega * dt, 4.0 * PI / shaft_k);
        self.mic.process(audio, self.def.sound.mic_low_cut_hz, dt)
    }

    /// Where the engine's sound comes from, across the car's axis, m: one place per bank
    /// (positive towards the listener's side at positive angles), then the centre line for a
    /// common throttle's mouth. A bank's head stands at the top of its cylinder axis, about
    /// rod + stroke/2 + bore from the crank's axis (the crank's throw, a piston's compression
    /// height and the chamber with its valves, each about half a bore); on a V that axis leans
    /// half the bank angle from the vertical, so the head sits (rod + stroke/2 + bore)·sin(θ/2)
    /// from the centre line (the LFA's 72° V: 0.157 m; a flat engine: the whole length). An
    /// inline engine is one bank on the axis. A geometric estimate, no source measures it.
    fn engine_sources_across(&self) -> Vec<f64> {
        let g = self.def.geometry;
        let l = &self.def.layout;
        let n_banks = l
            .place(self.cyl.len())
            .iter()
            .map(|p| p.0 + 1)
            .max()
            .unwrap_or(1);
        let mut across = Vec::with_capacity(n_banks + 1);
        if n_banks >= 2 {
            let w = (g.rod_m + 0.5 * g.stroke_m + g.bore_m)
                * (0.5 * l.bank_angle_deg.to_radians()).sin();
            across.push(w);
            across.push(-w);
        } else {
            across.push(0.0);
        }
        across.push(0.0);
        across
    }

    /// The sound of a step whose tails are in: the listener hears them, each tail's jet swings
    /// with its wave around the mean exit velocity `u_mean`, and `rest` (intake mouth, block)
    /// adds. `k`: that step's cycle-mean constant.
    fn tails_sound(&mut self, tails: &[f64], u_mean: &[f64], rest: f64, k: f64, dt: f64) -> f64 {
        let heard = match &mut self.listener {
            Some((_, l)) => l.radiate(tails),
            None => 0.0,
        };
        let z = crate::exhaust::tail_impedance();
        let outlets = f64::from(self.def.exhaust.tail_outlets.max(1));
        for (t, &signal) in tails.iter().enumerate() {
            self.tail_dc[t] += (signal - self.tail_dc[t]) * k;
            // the swing rides on the mean; no exit blows past sound (it chokes first)
            let swing = tail_swing_velocity(signal - self.tail_dc[t], z, outlets);
            let t_k = self.tail_k.get(t).copied().unwrap_or(TAIL_T_K);
            self.tail_u[t] = (u_mean[t] + swing).min(tail_sonic(t_k));
        }
        let mut jets = 0.0;
        let snd = &self.def.sound;
        if snd.flow_noise > 0.0
            && let Some((_, l)) = &self.listener
        {
            // each outlet's own jet, all at the tail's speed
            let (n, d) = self.def.exhaust.jets();
            let outlets = f64::from(n).sqrt();
            for (t, ((jet, u), r)) in self
                .jets
                .iter_mut()
                .zip(&self.tail_u)
                .zip(l.distances())
                .enumerate()
            {
                // the jet's gas: the tail's, at the atmosphere's pressure
                let t_k = self.tail_k.get(t).copied().unwrap_or(TAIL_T_K);
                let rho = crate::units::ATM_PA / (crate::gas::R_AIR * t_k);
                jets += outlets * jet.step(*u, d, rho, *r, dt);
            }
            // a merged exhaust's one jet, its power shared by the tails' sources
            let share = match self.def.exhaust.merge {
                Some(_) => (self.jets.len().max(1) as f64).sqrt().recip(),
                None => 1.0,
            };
            jets *= snd.flow_noise * share;
        }
        heard + jets + rest
    }

    /// Finish the oldest step whose sound waits for its tails (they are in).
    fn finish_remote_step(&mut self, dt: f64) -> Option<f64> {
        let r = self.remote.0.as_mut()?;
        let (rest, k, u) = r.pending.pop_front()?;
        for t in r.tails_now.iter_mut() {
            *t = r.tails.pop_front().unwrap_or(0.0);
        }
        let tails = std::mem::take(&mut r.tails_now);
        let a = self.tails_sound(&tails, &u, rest, k, dt);
        if let Some(r) = self.remote.0.as_mut() {
            r.tails_now = tails;
            r.spare.push(u);
        }
        Some(a)
    }

    /// Run the waveguide exhaust elsewhere from now on: `link` is handed the net and the most
    /// steps a block can have (`max`: the block its link chooses is at most that) and receives
    /// the steps' work a block at a time ([`ExhaustLink`]). The sound comes out `2·block` steps
    /// late — each [`Engine::step`] returns the one that far back, 0 at first — and
    /// [`Engine::flush_exhaust`] gives the rest. The same samples, to the bit, as running it
    /// here. False (nothing changed) without a waveguide net, or with primaries too short for a
    /// block to be worth it ([`ExhaustNet::max_block`]).
    pub fn detach_exhaust(
        &mut self,
        link: impl FnOnce(ExhaustNet, usize) -> Box<dyn ExhaustLink>,
    ) -> bool {
        let Some(net) = self.net.as_ref() else {
            return false;
        };
        let n = self.cyl.len();
        let max = net.max_block();
        if self.remote.0.is_some() || max == 0 {
            return false;
        }
        let arriving = (0..n).map(|i| net.arriving(i)).collect();
        let a_pipe = net.primary_area();
        let tails_now = vec![0.0; net.last_tails().len()];
        let probe = ArrivalProbe::new(net);
        let Some(net) = self.net.take() else {
            return false;
        };
        let link = link(net, max);
        let block = link.block().clamp(1, max);
        self.remote = RemoteSlot(Some(Box::new(Remote {
            link,
            probe,
            arriving,
            a_pipe,
            block,
            stage: BlockIn::default(),
            in_flight: 0,
            taken: 0,
            applied: 0,
            out: BlockOut::default(),
            tails: std::collections::VecDeque::new(),
            tails_now,
            pending: std::collections::VecDeque::new(),
            spare: Vec::new(),
        })));
        true
    }

    /// The sounds of the steps taken with the net elsewhere that are still waiting for their
    /// tails, pushed to `out` in order (the partial block goes out and everything comes back):
    /// how many. Then the link has nothing outstanding.
    pub fn flush_exhaust(&mut self, dt: f64, out: &mut Vec<f64>) -> usize {
        let Some(r) = self.remote.0.as_mut() else {
            return 0;
        };
        if r.stage.steps > 0 {
            r.hand_over();
        }
        while r.in_flight > 0 {
            r.take_oldest();
        }
        let mut count = 0;
        while let Some(a) = self.finish_remote_step(dt) {
            out.push(a);
            count += 1;
        }
        count
    }

    /// Stop running the net elsewhere (after [`Engine::flush_exhaust`]): the link, to get the
    /// net back from wherever it runs and [`Engine::attach_exhaust`] it.
    pub fn end_detached(&mut self) -> Option<Box<dyn ExhaustLink>> {
        self.remote.0.take().map(|r| r.link)
    }

    /// Step the 1D intake's runners from `first` on elsewhere (individual throttles only):
    /// `link` is handed them ([`IntakeFv::detach_runners`]). The same samples, no delay.
    pub fn detach_runners(
        &mut self,
        first: usize,
        link: impl FnOnce(crate::intake_fv::RunnerSet) -> Box<dyn crate::intake_fv::RunnerLink>,
    ) -> bool {
        self.intake_net
            .as_mut()
            .is_some_and(|n| n.detach_runners(first, link))
    }

    /// Stop stepping runners elsewhere: the link, to get them back and attach them again.
    pub fn end_detached_runners(&mut self) -> Option<Box<dyn crate::intake_fv::RunnerLink>> {
        self.intake_net.as_mut().and_then(|n| n.end_detached())
    }

    /// The detached runners back.
    pub fn attach_runners(&mut self, set: crate::intake_fv::RunnerSet) {
        if let Some(n) = self.intake_net.as_mut() {
            n.attach_runners(set);
        }
    }

    /// The exhaust pipes' gas for the 3D view ([`ExhaustNet::probe`], [`ExhaustFv::probe`]):
    /// false (and `out` empty) when the net runs elsewhere (its own thread): no data.
    pub fn probe_exhaust(&self, out: &mut Vec<crate::exhaust::PipeState>) -> bool {
        match (&self.fv, &self.net) {
            (Some(fv), _) => {
                fv.probe(out);
                true
            }
            (None, Some(net)) => {
                net.probe(out);
                true
            }
            (None, None) => {
                out.clear();
                false
            }
        }
    }

    /// Take over `old`'s exhaust (its built network and the gas in it) when this engine's exhaust
    /// is the same: same exhaust definition, cylinder count and fidelity. Building a network
    /// designs its silencers' and catalysts' filters, which takes up to a second on a big
    /// exhaust; an edit elsewhere (a bore, a cam) should not pay it. True when it took it.
    pub fn adopt_exhaust_from(&mut self, old: &mut Engine) -> bool {
        // the silencers' designs come along whatever changed: the ones left alone are reused
        self.eq_memo = std::mem::take(&mut old.eq_memo);
        let same = old.def.exhaust == self.def.exhaust
            && old.cyl.len() == self.cyl.len()
            && old.fidelity == self.fidelity
            && old.remote.0.is_none();
        if !same || (old.net.is_none() && old.fv.is_none()) {
            return false;
        }
        self.net = old.net.take();
        self.fv = old.fv.take();
        self.jet_net = old.jet_net.take();
        self.jet_flows = std::mem::take(&mut old.jet_flows);
        true
    }

    /// Run the net here again.
    pub fn attach_exhaust(&mut self, net: ExhaustNet) {
        self.remote = RemoteSlot(None);
        self.net = Some(net);
    }

    /// The air cleaner the mouth draws through, resolved for this engine: none when it is not
    /// fitted or a surge tank (`intake.airbox`) is modelled instead.
    fn cleaner_def(&self) -> Option<crate::air_cleaner::AirCleanerDef> {
        let c = self.def.intake.air_cleaner;
        (c.fitted && self.def.intake.airbox.is_none()).then(|| {
            c.resolved(
                self.def.displacement_m3(),
                self.def.redline_rpm,
                self.def.throttle_diameter_m,
            )
        })
    }

    /// Exit velocity at each tail pipe this step, m/s (mean from mass continuity).
    pub fn tail_exit_velocity(&self) -> &[f64] {
        &self.tail_u
    }

    /// The mass flow out of each open end of the exhaust at the last step, kg/s (the linear
    /// path's reference gas); empty when the exhaust runs on its own thread.
    pub fn exit_flows(&self, out: &mut Vec<f64>) {
        match (&self.net, &self.fv) {
            (Some(n), _) => n.exit_flows(out),
            (None, Some(fv)) => fv.exit_flows(out),
            _ => out.clear(),
        }
    }

    /// How many cylinders the engine runs.
    pub fn cylinders(&self) -> usize {
        self.cyl.len()
    }

    pub fn rpm(&self) -> f64 {
        rad_s_to_rpm(self.omega)
    }
    /// Crank angle in degrees within the 720° cycle.
    pub fn crank_deg(&self) -> f64 {
        self.theta.to_degrees()
    }
    /// Brake torque (gas minus friction) averaged over ~0.15 s, N·m.
    pub fn torque_nm(&self) -> f64 {
        self.torque_avg
    }
    pub fn power_w(&self) -> f64 {
        self.torque_avg * self.omega
    }
    pub fn plenum_pressure_pa(&self) -> f64 {
        match &self.intake_net {
            Some(net) => net.manifold_pressure(),
            None => self.plenum.pressure(),
        }
    }
    /// Total air inducted through the throttle(s) so far, kg.
    pub fn inducted_kg(&self) -> f64 {
        self.inducted_kg
    }

    /// Whether the 1D intake is running.
    pub fn intake_is_fv(&self) -> bool {
        self.intake_net.is_some()
    }

    /// Total exhaust reversion (pipe → cylinder) so far, kg.
    pub fn exhaust_reversion_kg(&self) -> f64 {
        self.reversion_kg
    }

    /// The exhaust backend running (None before the first step).
    pub fn exhaust_model(&self) -> Option<ExhaustModel> {
        match (&self.net, &self.fv) {
            (_, Some(_)) => Some(ExhaustModel::Fv),
            (Some(_), None) => Some(ExhaustModel::Waveguide),
            (None, None) => None,
        }
    }

    /// Gauge pressure in cylinder `i`'s exhaust port (waves standing at the valve), Pa.
    /// The turbocharger as the engine sees it now (its steps followed continuously), if it has
    /// one.
    pub fn turbo(&self) -> Option<crate::turbo::TurboState> {
        self.turbo_seen
    }

    pub fn exhaust_port_gauge(&self, i: usize) -> f64 {
        match (&self.net, &self.fv) {
            (_, Some(fv)) => fv.port_state(i).0 - ATM_PA,
            (Some(n), None) => n.valve_pressure(i),
            (None, None) => 0.0,
        }
    }
    pub fn combustions(&self) -> u64 {
        self.combustions
    }

    /// Heat released by unburnt mixture burning in the exhaust primaries so far, J.
    pub fn afterburn_j(&self) -> f64 {
        self.afterburn_j
    }
    pub fn cylinder(&self, i: usize) -> CylinderView {
        let cs = &self.cyl[i];
        let g = self.def.geometry;
        CylinderView {
            cycle_deg: cs.cycle_deg,
            piston_m: g.piston_position(deg_to_rad(cs.cycle_deg)),
            pressure_pa: cs.gas.pressure(),
            temperature_k: cs.t_k,
            intake_lift_m: self.valves().0.lift(cs.cycle_deg),
            exhaust_lift_m: self.valves().1.lift(cs.cycle_deg),
            burning: cs
                .burn
                .as_ref()
                .is_some_and(|b| b.released > 0.0 && b.released < 0.99),
        }
    }
}

#[cfg(test)]
impl EngineDef {
    /// The inline-4 with its catalyst and one tail pipe after the collector, the path the
    /// hand-worked exhaust tests were written for (the preset now carries silencers).
    pub(crate) fn inline4_catalyst_only() -> EngineDef {
        let mut d = EngineDef::inline4();
        let branch = d.displacement_m3() / d.exhaust.collectors.len().max(1) as f64;
        d.exhaust.after_collector = vec![
            crate::exhaust::close_coupled_catalyst(branch, d.exhaust.tail_diameter_m),
            crate::exhaust::Segment::Pipe {
                length_m: d.exhaust.tail_length_m,
                diameter_m: d.exhaust.tail_diameter_m,
            },
        ];
        d
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_road_exhaust_takes_at_least_what_silencing_took_off_a_trucks_drive_by() {
        // Raff & Perry (JSV 28(3), 1973, Fig. 15): silencing the exhaust of a 5.9 L truck took its
        // ISO drive-by from 97.5 to 79.5 dB(A), 18 dB(A), and the silenced figure is the rest of
        // the vehicle sounding under it: a floor for what a silencer takes off, not its value
        // (read until 2026-11-19 as production silencing's 18–20 dB, which shrank the road
        // silencer to a third and left the 2nd order 6 dB over Davies' and the firing tone over
        // the K20A's recordings, docs/FINDINGS.md). The road exhaust against the same run of plain
        // pipe, the K20A held at full throttle from 5000 to 7000 rpm every 500 (the mean of the
        // five: one speed alone sits on the run's standing waves), A-weighted as theirs, its
        // silencer at the flow through it as rendered, the exhaust's own flow noise (tail jet,
        // valve jets, duct flow) sounding in both runs: at least 18 dB.
        use crate::exhaust::Segment;
        let quiet = |mut d: EngineDef| {
            let s = &mut d.sound;
            s.intake = 0.0;
            (s.main_bearings, s.piston_slap, s.block, s.mechanical) = (0.0, 0.0, 0.0, 0.0);
            (s.combustion_jitter, s.chamber_ring) = (0.0, 0.0);
            d.exhaust.model = crate::exhaust::ExhaustModel::Fv;
            d
        };
        let road = quiet(EngineDef::honda_k20a());
        let mut open = road.clone();
        let pipe_d = road.exhaust.tail_diameter_m;
        let shared = open
            .exhaust
            .merge
            .iter_mut()
            .flat_map(|m| m.segments.iter_mut());
        for s in open.exhaust.after_collector.iter_mut().chain(shared) {
            if let Segment::Catalyst { length_m, .. } | Segment::Muffler { length_m, .. } = *s {
                *s = Segment::Pipe {
                    length_m,
                    diameter_m: pipe_d,
                };
            }
        }
        let fidelity = Fidelity {
            silencer_flow: true,
            ..Fidelity::default()
        };
        let dt = 1.0 / 192_000.0;
        let level = |def: &EngineDef, fidelity: Fidelity| {
            let mut sum = 0.0;
            for rpm in [5000.0, 5500.0, 6000.0, 6500.0, 7000.0] {
                let mut e = Engine::with_fidelity(def.clone(), rpm, 1, fidelity);
                let c = Controls {
                    throttle: 1.0,
                    hold_rpm: Some(rpm),
                    ..Controls::default()
                };
                for _ in 0..(0.3 / dt) as usize {
                    e.step(dt, &c);
                }
                // what is heard: the audio band, a 2nd-order Butterworth low-pass at 16 kHz (RBJ
                // cookbook), as the render's decimation keeps it, A-weighted
                let w0 = 2.0 * PI * 16_000.0 * dt;
                let alpha = w0.sin() / std::f64::consts::SQRT_2;
                let a0 = 1.0 + alpha;
                let b = [(1.0 - w0.cos()) / 2.0 / a0, (1.0 - w0.cos()) / a0];
                let a = [-2.0 * w0.cos() / a0, (1.0 - alpha) / a0];
                let (mut x1, mut x2, mut y1, mut y2) = (0.0, 0.0, 0.0, 0.0);
                let n = (0.3 / dt) as usize;
                let mut aw = crate::mechanical::AWeighting::new(dt);
                let mut ms = 0.0;
                for _ in 0..n {
                    let x = e.step(dt, &c);
                    let y = b[0] * x + b[1] * x1 + b[0] * x2 - a[0] * y1 - a[1] * y2;
                    (x2, x1, y2, y1) = (x1, x, y1, y);
                    let ya = aw.process(y);
                    ms += ya * ya / n as f64;
                }
                sum += 10.0 * ms.log10() / 5.0;
            }
            sum
        };
        let il = level(&open, fidelity) - level(&road, fidelity);
        assert!(il >= 18.0, "the road exhaust takes {il:.1} dB(A) off");
    }

    #[test]
    fn the_renders_silencers_follow_the_engines_flow() {
        // at full throttle the K20A's 0.13 kg/s through its 50 mm silencer tube runs near
        // Mach 0.2: the render's FV exhaust hands the mean flow to its designed path, whose
        // silencer takes the design of that flow; real time's stays at rest
        let mut d = EngineDef::honda_k20a();
        d.exhaust.model = crate::exhaust::ExhaustModel::Fv;
        let steps = |follow: bool| {
            let fidelity = Fidelity {
                silencer_flow: follow,
                ..Fidelity::default()
            };
            let mut e = Engine::with_fidelity(d.clone(), 6500.0, 1, fidelity);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(6500.0),
                ..Controls::default()
            };
            let dt = 1.0 / 192_000.0;
            for _ in 0..(0.3 / dt) as usize {
                e.step(dt, &c);
            }
            e.fv.as_ref().expect("FV").silencer_steps()
        };
        let followed = steps(true);
        assert!(
            !followed.is_empty() && followed.iter().all(|&k| k >= 4),
            "Mach steps of 0.025: {followed:?}"
        );
        assert!(steps(false).iter().all(|&k| k == 0));
    }

    /// A road car's designed path from one collector to the open end (through the shared duct
    /// when the collectors merge) and the swept volume it serves.
    fn road_path(d: &EngineDef) -> (Vec<crate::exhaust::Segment>, f64) {
        let mut path = d.exhaust.after_collector.clone();
        match &d.exhaust.merge {
            Some(m) => {
                path.extend(m.segments.iter().cloned());
                (path, d.displacement_m3())
            }
            None => {
                let branches = d.exhaust.groups(d.cylinders).len().max(1) as f64;
                (path, d.displacement_m3() / branches)
            }
        }
    }

    #[test]
    fn every_road_car_carries_a_catalyst_and_silencers_of_ten_swept_volumes() {
        // a road car has a catalyst and silencers totalling ten times its swept volume per
        // collector (US 3,318,412's rule of thumb, `road_exhaust`), whoever drew the car; the
        // LFA keeps its drawn valved silencer and the bridge-port race engine its open pipe
        use crate::exhaust::Segment;
        let road = [
            EngineDef::single(),
            EngineDef::inline4(),
            EngineDef::mazda_renesis(),
            EngineDef::subaru_ej25(),
            EngineDef::honda_k20a(),
            EngineDef::honda_k20a_tuned(),
            EngineDef::honda_k20c1(),
            EngineDef::flatplane_v8(),
            EngineDef::crossplane_v8(),
            EngineDef::vw_sdi(),
            EngineDef::vw_tdi(),
        ];
        for d in road {
            let (path, per_branch) = road_path(&d);
            let path = &path;
            let cats = path
                .iter()
                .filter(|s| matches!(s, Segment::Catalyst { .. }))
                .count();
            let volume: f64 = path
                .iter()
                .map(|s| match s {
                    Segment::Muffler {
                        length_m,
                        diameter_m,
                        ..
                    } => std::f64::consts::PI * 0.25 * diameter_m * diameter_m * length_m,
                    _ => 0.0,
                })
                .sum();
            assert_eq!(cats, 1, "{}: {cats} catalysts", d.name);
            // the shells are rounded, and never narrower than the pipe's 1.5×: within 10 %
            let pipe_d = d.exhaust.tail_diameter_m;
            let shell =
                |v: f64, l: f64| v.max(std::f64::consts::PI * 0.25 * (1.5 * pipe_d).powi(2) * l);
            let want = shell(2.0 * per_branch, 0.35) + shell(8.0 * per_branch, 0.45);
            assert!(
                (volume / want - 1.0).abs() < 0.1,
                "{}: silencers {volume} m³ for {per_branch} m³ swept",
                d.name
            );
            // their tubes are the car's own pipe
            for s in path {
                if let Segment::Muffler {
                    tube_diameter_m, ..
                } = s
                {
                    assert_eq!(*tube_diameter_m, d.exhaust.tail_diameter_m, "{}", d.name);
                }
            }
        }
        let silenced = |d: &EngineDef| {
            d.exhaust
                .after_collector
                .iter()
                .any(|s| matches!(s, Segment::Muffler { .. }))
        };
        // the LFA carries its patent's sub muffler, not the rule's two boxes; the bridge-port
        // race engine none
        let boxes = |d: &EngineDef| {
            d.exhaust
                .after_collector
                .iter()
                .filter(|s| matches!(s, Segment::Muffler { .. }))
                .count()
        };
        assert_eq!(boxes(&EngineDef::lfa_v10()), 1);
        assert!(!silenced(&EngineDef::mazda_13b_bridgeport()));
    }

    #[test]
    fn an_edit_to_the_exhaust_designs_only_the_silencers_it_changed() {
        use crate::exhaust::Segment;
        let mut def = EngineDef::inline4();
        def.exhaust.after_collector = vec![Segment::Muffler {
            length_m: 0.3,
            diameter_m: 0.15,
            tube_diameter_m: 0.05,
            packing_resistivity: 16_000.0,
            packing_porosity: 0.95,
        }];
        def.exhaust.merge = None;
        let mut old = Engine::new(def.clone(), 1500.0, 1);
        old.step(1.0 / 48_000.0, &Controls::default());
        assert_eq!(old.eq_memo.len(), 1, "its silencer designed once");
        // a longer primary: another exhaust, built anew, but its silencer is the same one
        let mut piped = def.clone();
        piped.exhaust.primary_length_m *= 1.2;
        let mut next = Engine::new(piped, 1500.0, 2);
        assert!(!next.adopt_exhaust_from(&mut old));
        assert_eq!(next.eq_memo.len(), 1, "the designs come along");
        next.step(1.0 / 48_000.0, &Controls::default());
        assert_eq!(next.eq_memo.len(), 1, "and are used, not designed again");
    }

    #[test]
    fn an_edit_that_leaves_the_exhaust_keeps_its_network() {
        let def = EngineDef::inline4();
        let mut old = Engine::new(def.clone(), 1500.0, 1);
        for _ in 0..50 {
            old.step(1.0 / 48_000.0, &Controls::default());
        }
        let model = old.exhaust_model();
        assert!(model.is_some());
        // a bigger bore: the same exhaust, taken over before the first step
        let mut bored = def.clone();
        bored.geometry.bore_m *= 1.05;
        let mut next = Engine::new(bored, 1500.0, 2);
        assert_eq!(next.exhaust_model(), None, "not built yet");
        assert!(next.adopt_exhaust_from(&mut old));
        assert_eq!(next.exhaust_model(), model);
        assert_eq!(old.exhaust_model(), None, "moved, not copied");
        // a longer primary is another exhaust: built anew
        let mut old = Engine::new(def.clone(), 1500.0, 1);
        old.step(1.0 / 48_000.0, &Controls::default());
        let mut piped = def.clone();
        piped.exhaust.primary_length_m *= 1.2;
        let mut next = Engine::new(piped, 1500.0, 2);
        assert!(!next.adopt_exhaust_from(&mut old));
        assert_eq!(next.exhaust_model(), None);
        // another cylinder count or fidelity: anew too
        let mut old = Engine::new(def.clone(), 1500.0, 1);
        old.step(1.0 / 48_000.0, &Controls::default());
        let mut fewer = def.clone();
        fewer.cylinders = 3;
        assert!(!Engine::new(fewer, 1500.0, 2).adopt_exhaust_from(&mut old));
        let cheap = Fidelity {
            lining_segment_m: 2.0 * Fidelity::default().lining_segment_m.max(0.01),
            ..Fidelity::default()
        };
        assert!(!Engine::with_fidelity(def, 1500.0, 2, cheap).adopt_exhaust_from(&mut old));
    }
    use crate::combustion::charge_energy;
    use approx::assert_relative_eq;

    const DT: f64 = 1.0 / 48_000.0 / 4.0;

    fn run(e: &mut Engine, seconds: f64, c: &Controls) -> Vec<f64> {
        let n = (seconds / DT) as usize;
        (0..n).map(|_| e.step(DT, c)).collect()
    }

    /// Each new burn of cylinder 1 over `seconds` at `throttle`, held at `rpm`: (ignition delay
    /// after the spark, duration), degrees.
    fn burns(throttle: f64, rpm: f64, seconds: f64) -> Vec<(f64, f64)> {
        let mut e = Engine::new(EngineDef::inline4(), rpm, 1);
        let c = Controls {
            throttle,
            hold_rpm: Some(rpm),
            ..Controls::default()
        };
        run(&mut e, 0.5, &c);
        let mut out = Vec::new();
        let mut last = None;
        for _ in 0..(seconds / DT) as usize {
            e.step(DT, &c);
            if let Some(b) = &e.cyl[0].burn {
                let key = (b.start_deg, b.duration_deg);
                if last != Some(key) {
                    last = Some(key);
                    let spark = 720.0 - e.spark_advance(0) - e.idle_spark_deg;
                    out.push(((b.start_deg - spark).rem_euclid(720.0), b.duration_deg));
                }
            }
        }
        out
    }

    #[test]
    fn burn_angles_vary_cycle_to_cycle_as_measured_engines_do() {
        // Heywood §9.4.2, Fig. 9-35 (many chambers and operating conditions): the standard
        // deviations of the flame-development and rapid-burning angles stay a near-constant
        // share of their means, about 0.12 (read: 1.5/15, 3/27, 5.5/40 for the development
        // angle; 3/30, 7/60, 13/100 for the burn), at fast and slow burns alike
        for (throttle, rpm) in [(1.0, 3000.0), (0.15, 2000.0)] {
            let b = burns(throttle, rpm, 2.0);
            let rel = |v: &[f64]| {
                let m = v.iter().sum::<f64>() / v.len() as f64;
                (v.iter().map(|x| (x - m).powi(2)).sum::<f64>() / v.len() as f64).sqrt() / m
            };
            let dev: Vec<f64> = b.iter().map(|x| x.0).collect();
            let burn: Vec<f64> = b.iter().map(|x| x.1).collect();
            let (d, r) = (rel(&dev), rel(&burn));
            assert!(
                (0.09..0.15).contains(&d) && (0.09..0.15).contains(&r),
                "throttle {throttle}: σ/mean development {d:.3}, burn {r:.3} over {} cycles",
                b.len()
            );
        }
    }

    #[test]
    fn a_light_load_burns_slower_and_less_repeatably_than_full_throttle() {
        // Hires et al. (SAE 780232) eqs. 13/32 with Metghalchi & Keck's flame speed: at the same
        // speed a part-throttle charge is thinner (lower p) and more diluted by residual gas, so
        // its laminar flame is slower and both the delay and the burn span more crank angle
        // (Heywood §9.3: the flame-development angle grows with dilution); the early flame's
        // dispersion grows with its time scale
        let stats = |v: &[(f64, f64)], k: usize| {
            let xs: Vec<f64> = v.iter().map(|b| if k == 0 { b.0 } else { b.1 }).collect();
            let m = xs.iter().sum::<f64>() / xs.len() as f64;
            let sd = (xs.iter().map(|x| (x - m).powi(2)).sum::<f64>() / xs.len() as f64).sqrt();
            (m, sd)
        };
        let (light, full) = (burns(0.08, 2000.0, 1.5), burns(1.0, 2000.0, 1.5));
        assert!(light.len() > 10 && full.len() > 10);
        let ((d_l, sd_l), (d_f, sd_f)) = (stats(&light, 0), stats(&full, 0));
        let ((b_l, _), (b_f, _)) = (stats(&light, 1), stats(&full, 1));
        assert!(b_l > 1.15 * b_f, "burn {b_l:.1}° light vs {b_f:.1}° full");
        assert!(d_l > 1.15 * d_f, "delay {d_l:.2}° light vs {d_f:.2}° full");
        // the spread is a fixed share of each cycle's flame (Heywood §9.4.2's measured spreads,
        // not load-dependent in the model): in degrees it is at least the full-load one.
        // The measured growth at light load beyond that (partial burns) is a known gap
        assert!(
            sd_l >= sd_f,
            "delay spread {sd_l:.3}° of {d_l:.2}° light vs {sd_f:.3}° of {d_f:.2}° full"
        );
    }

    /// Peak pressure of each cycle of cylinder 1, held at `rpm` with `throttle`, over `secs`.
    fn cycle_peaks(d: EngineDef, rpm: f64, throttle: f64, secs: f64) -> Vec<f64> {
        let mut e = Engine::new(d, rpm, 1);
        let c = Controls {
            throttle,
            hold_rpm: Some(rpm),
            ..Controls::default()
        };
        run(&mut e, 1.0, &c);
        let (mut peaks, mut pk, mut prev) = (Vec::new(), 0.0f64, e.cyl[0].cycle_deg);
        for _ in 0..(secs / DT) as usize {
            e.step(DT, &c);
            let cur = e.cyl[0].cycle_deg;
            if cur < prev {
                peaks.push(pk);
                pk = 0.0;
            }
            pk = pk.max(e.cyl[0].gas.pressure());
            prev = cur;
        }
        peaks.remove(0);
        peaks
    }

    fn cov(x: &[f64]) -> f64 {
        let m = x.iter().sum::<f64>() / x.len() as f64;
        (x.iter().map(|v| (v - m).powi(2)).sum::<f64>() / x.len() as f64).sqrt() / m
    }

    #[test]
    fn each_cylinder_breathes_a_few_percent_apart() {
        // Heywood §9.4.2: the air and fuel each cylinder gets differ by "typically a few
        // percent", fixed — what puts sub-firing orders between a multi-cylinder engine's
        // harmonics. Seeded: the same engine twice is the same engine
        let e = Engine::new(EngineDef::lfa_v10(), 1000.0, 7);
        let b: Vec<f64> = e.cyl.iter().map(|c| c.charge_bias).collect();
        let m = b.iter().sum::<f64>() / b.len() as f64;
        let sd = (b.iter().map(|x| (x - m).powi(2)).sum::<f64>() / b.len() as f64).sqrt();
        assert!((0.005..0.05).contains(&sd), "spread {sd}: {b:?}");
        let again: Vec<f64> = Engine::new(EngineDef::lfa_v10(), 1000.0, 7)
            .cyl
            .iter()
            .map(|c| c.charge_bias)
            .collect();
        assert_eq!(b, again);
    }

    #[test]
    fn each_cycles_flame_follows_its_mixture_and_turbulence() {
        // the mean charge of an inline-4 at WOT, IVC state taken to TDC inside `flame_ratio`;
        // a richer mixture (φ 1.04, still lean of the 1.13 peak of S_L) burns faster, more
        // diluted burns slower, more turbulence shortens the angles (u′^(−2/3)): one σ each
        let g = EngineDef::inline4().geometry;
        let at = |n: (f64, f64, f64)| {
            cycle_flame(&g, 10.0, (0.9e5, 330.0), 0.95, 5.5e-4, (1.0, 0.07), n).unwrap()
        };
        let mean = at((0.0, 0.0, 0.0));
        assert!(at((1.0, 0.0, 0.0)) < mean, "richer burns faster");
        assert!(at((-1.0, 0.0, 0.0)) > mean, "leaner burns slower");
        assert!(at((0.0, 1.0, 0.0)) > mean, "more residual burns slower");
        // u′ × 1.175: the angles × 1.175^(−2/3) = 0.89807
        assert!((at((0.0, 0.0, 1.0)) / mean - 0.898_07).abs() < 1e-4);
        assert!(at((0.0, 0.0, -1.0)) > mean);
    }

    #[test]
    fn an_empty_charge_is_undiluted() {
        let mut e = Engine::new(EngineDef::single(), 1000.0, 1);
        e.cyl[0].trapped_kg = 0.0;
        e.cyl[0].residual_kg = 1e-5;
        assert_eq!(dilution_of(&e.cyl[0]), 0.0);
        e.cyl[0].trapped_kg = 4e-5;
        assert!((dilution_of(&e.cyl[0]) - 0.25).abs() < 1e-12);
    }

    #[test]
    fn unburnt_residual_does_not_dilute_the_flame() {
        // after a cut cycle the gas left in the cylinder is pumped air, not burnt gas: of a
        // 1e-5 kg residual holding 6e-6 kg of unburnt air, 4e-6 kg dilute a 4e-5 kg charge, 0.1
        let mut e = Engine::new(EngineDef::single(), 1000.0, 1);
        e.cyl[0].trapped_kg = 4e-5;
        e.cyl[0].residual_kg = 1e-5;
        e.cyl[0].residual_unburnt_kg = 6e-6;
        assert!((dilution_of(&e.cyl[0]) - 0.1).abs() < 1e-12);
    }

    /// Indicated work ∮p dV of each cycle of cylinder 1, held at `rpm` with `throttle`, over
    /// `secs`, J.
    fn cycle_works(d: EngineDef, rpm: f64, throttle: f64, secs: f64) -> Vec<f64> {
        let mut e = Engine::new(d, rpm, 1);
        let c = Controls {
            throttle,
            hold_rpm: Some(rpm),
            ..Controls::default()
        };
        run(&mut e, 1.0, &c);
        let (mut works, mut w) = (Vec::new(), 0.0);
        let (mut prev, mut v_prev) = (e.cyl[0].cycle_deg, e.cyl[0].gas.volume_m3);
        for _ in 0..(secs / DT) as usize {
            e.step(DT, &c);
            let cs = &e.cyl[0];
            w += cs.gas.pressure() * (cs.gas.volume_m3 - v_prev);
            v_prev = cs.gas.volume_m3;
            if cs.cycle_deg < prev {
                works.push(w);
                w = 0.0;
            }
            prev = cs.cycle_deg;
        }
        works.remove(0);
        works
    }

    /// The K20A's cams with VTEC's lobes (motorreviewer, K20A: low 244°/240° and 8.84/8.59 mm,
    /// VTEC 280°/278° and 12.65/12.14 mm, intake/exhaust), each lobe centred where the preset's
    /// single lobe is, VTEC engaging at `engage_rpm`.
    fn k20a_vtec(engage_rpm: f64) -> EngineDef {
        let mut d = EngineDef::honda_k20a();
        let centre = |v: &ValveTiming| v.open_deg + 0.5 * v.duration_deg;
        let (ci, ce) = (centre(&d.intake_valve), centre(&d.exhaust_valve));
        d.intake_valve = ValveTiming {
            open_deg: ci - 122.0,
            duration_deg: 244.0,
            max_lift_m: 0.008_84,
            diameter_m: d.intake_valve.diameter_m,
            lift_exponent: crate::valve::LIFT_EXPONENT,
            high: Some(crate::valve::CamLobe {
                open_deg: ci - 140.0,
                duration_deg: 280.0,
                max_lift_m: 0.012_65,
            }),
        };
        d.exhaust_valve = ValveTiming {
            open_deg: ce - 120.0,
            duration_deg: 240.0,
            max_lift_m: 0.008_59,
            diameter_m: d.exhaust_valve.diameter_m,
            lift_exponent: crate::valve::LIFT_EXPONENT,
            high: Some(crate::valve::CamLobe {
                open_deg: ce - 139.0,
                duration_deg: 278.0,
                max_lift_m: 0.012_14,
            }),
        };
        d.vtec = Some(crate::valve::Vtec {
            engage_rpm,
            hysteresis_rpm: 300.0,
            min_throttle: 0.5,
        });
        d
    }

    #[test]
    fn vtec_trades_low_speed_torque_for_high_speed_breathing() {
        // why VTEC exists: the long, high lobe breathes more at speed and less down low
        // (Heywood §6.3: longer opening and later intake closing move the volumetric
        // efficiency's peak to higher speed). Forced on (engages at 0 rpm) against never
        // (engages beyond any speed)
        let torque = |d: EngineDef, rpm: f64| {
            let mut e = Engine::new(d, rpm, 1);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(rpm),
                ..Controls::default()
            };
            run(&mut e, 1.0, &c);
            e.torque_nm()
        };
        let (high, low) = (k20a_vtec(0.0), k20a_vtec(1e9));
        let (h7, l7) = (torque(high.clone(), 7500.0), torque(low.clone(), 7500.0));
        let (h3, l3) = (torque(high, 2500.0), torque(low, 2500.0));
        assert!(h7 > l7 * 1.05, "7500 rpm: high {h7} low {l7}");
        assert!(h3 < l3, "2500 rpm: high {h3} low {l3}");
    }

    #[test]
    fn the_engine_rides_its_high_lobes_once_vtec_engages() {
        let mut e = Engine::new(k20a_vtec(6000.0), 5000.0, 1);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(5000.0),
            ..Controls::default()
        };
        run(&mut e, 0.05, &c);
        assert_eq!(e.valves().0.max_lift_m, 0.008_84);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(6500.0),
            ..Controls::default()
        };
        run(&mut e, 0.05, &c);
        assert_eq!(e.valves().0.max_lift_m, 0.012_65);
        // a phaser advances the effective intake timing
        let mut d = k20a_vtec(1e9);
        d.intake_phaser = Some(crate::valve::Phaser {
            range_deg: 50.0,
            rate_deg_s: 1e6,
            map: vec![crate::valve::PhaserPoint {
                rpm: 0.0,
                full_load_deg: 20.0,
                no_load_deg: 20.0,
            }],
        });
        let base = d.intake_valve.open_deg;
        let mut e = Engine::new(d, 3000.0, 1);
        run(&mut e, 0.01, &c);
        assert!((e.valves().0.open_deg - (base - 20.0)).abs() < 1e-9);
    }

    #[test]
    fn spark_retard_costs_torque_as_heywoods_fit() {
        // Heywood 2nd ed. §9.2.4, eq. 9.29 and its text: 5° of retard of the 50 %-burned point
        // from MBT costs 1 % of net imep, 10° costs 3 %; no retard, nothing
        assert!((ignition_efficiency(5.0) - 0.99).abs() < 0.002);
        assert!((ignition_efficiency(10.0) - 0.97).abs() < 0.005);
        assert_eq!(ignition_efficiency(0.0), 1.0);
        for r in [0.0, 3.0, 12.5, 25.0, 40.0] {
            assert!((retard_for(ignition_efficiency(r)) - r).abs() < 1e-9, "{r}");
        }
        // the fit's data reach 40°: about 31 % lost there, the most retard alone may take
        assert!((ignition_efficiency(MAX_RETARD_DEG) - 0.69).abs() < 0.01);
    }

    #[test]
    fn a_torque_cut_closes_the_throttle_and_retards_the_spark() {
        // what the engine gives at a cut is the share of the way from motoring (every charge
        // cut off) to full power that the cut leaves: the ECU's air channel closes the
        // electronic throttle and its crank-synchronous channel retards the spark (Bosch,
        // *Gasoline Engine Management*, torque structure), never blanking single charges out
        let torque = |cut: f64| {
            let mut e = Engine::new(EngineDef::lfa_v10(), 6000.0, 1);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(6000.0),
                torque_cut: cut,
                ..Controls::default()
            };
            run(&mut e, 0.4, &c);
            let n = (0.4 / DT) as usize;
            (0..n)
                .map(|_| {
                    e.step(DT, &c);
                    e.torque_nm()
                })
                .sum::<f64>()
                / n as f64
        };
        // and the cut is a retard: the burn, and its pressure peak, come later (Heywood §9.2.4:
        // at 20 % the spark moves back by retard_for(0.8) ≈ 29°)
        let peak_deg = |cut: f64| {
            let mut e = Engine::new(EngineDef::lfa_v10(), 6000.0, 1);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(6000.0),
                torque_cut: cut,
                ..Controls::default()
            };
            run(&mut e, 0.4, &c);
            let (mut best, mut at) = (0.0, 0.0);
            for _ in 0..(0.02 / DT) as usize {
                e.step(DT, &c);
                let cs = &e.cyl[0];
                if cs.gas.pressure() > best {
                    // ° from the firing top centre (0/720), before it negative
                    let deg = if cs.cycle_deg > 360.0 {
                        cs.cycle_deg - 720.0
                    } else {
                        cs.cycle_deg
                    };
                    (best, at) = (cs.gas.pressure(), deg);
                }
            }
            at
        };
        // the air channel: the plate follows the pedal less the cut
        let mut e = Engine::new(EngineDef::lfa_v10(), 6000.0, 1);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(6000.0),
            torque_cut: 0.7,
            ..Controls::default()
        };
        run(&mut e, 0.4, &c);
        // the charge settles where the most retarded burn gives the cut's share: 0.3/0.69
        let want = 0.3 / ignition_efficiency(MAX_RETARD_DEG);
        assert!(e.plate < 0.9, "plate {}", e.plate);
        assert!(
            (e.charge_share - want).abs() < 0.1 * want,
            "{} vs {want}",
            e.charge_share
        );
        assert!(!e.overrun_cut, "a partial cut keeps the fuel on");
        // a full cut closes the throttle but the pedal stays down: no overrun (that is the
        // driver's lift; Bosch, torque structure: blank-out "when the engine is overrunning"),
        // the charges keep burning, retarded, on what air the closed plate passes
        let c = Controls {
            torque_cut: 1.0,
            ..c
        };
        run(&mut e, 0.4, &c);
        assert!(e.plate < 0.05, "plate {}", e.plate);
        assert!(
            !e.overrun_cut,
            "a full cut with the pedal down keeps the fuel on"
        );
        // the spark takes what the charge holds over the cut's share, no more than its most
        assert!((torque_intervention(0.7, 1.0) - MAX_RETARD_DEG).abs() < 1e-9);
        assert!((torque_intervention(0.2, 1.0) - retard_for(0.8)).abs() < 1e-9);
        assert_eq!(torque_intervention(0.5, 0.5), 0.0, "the air took it all");
        let (early, late) = (peak_deg(0.0), peak_deg(0.2));
        assert!(late - early > 10.0, "peak at {early:.1}° → {late:.1}°");
        let (full, motoring) = (torque(0.0), torque(1.0));
        assert!(full > 300.0 && motoring < 0.0, "{full} {motoring}");
        for cut in [0.2, 0.7] {
            let want = motoring + (1.0 - cut) * (full - motoring);
            let got = torque(cut);
            assert!(
                (got - want).abs() < 0.08 * (full - motoring),
                "cut {cut}: {got:.1} N·m, want {want:.1}"
            );
        }
    }

    #[test]
    fn an_idle_does_not_bubble() {
        // Frames of 21 ms, energy over 600 Hz, 95th percentile over the median:
        // 2–8 dB in steady idles recorded close to real four-cylinders (Alfa 159, Escort RS1800,
        // Golf, Cruze; Sonniss GDC). 16–26 dB here with the burn retarded too far.
        let dt = 1.0 / 384_000.0;
        let mut e = Engine::new(EngineDef::honda_k20c1(), 800.0, 1);
        let c = Controls::default();
        (0..(2.0 / dt) as usize).for_each(|_| {
            e.step(dt, &c);
        });
        let (k, mut low) = (2.0 * PI * 600.0 * dt, 0.0);
        let high: Vec<f64> = (0..(3.0 / dt) as usize)
            .map(|_| {
                let x = e.step(dt, &c);
                low += (x - low) * k;
                x - low
            })
            .collect();
        let mut frames: Vec<f64> = high
            .as_chunks::<8192>()
            .0
            .iter()
            .map(|f| 10.0 * f.iter().map(|v| v * v).sum::<f64>().log10())
            .collect();
        frames.sort_by(f64::total_cmp);
        let burst = frames[frames.len() * 95 / 100] - frames[frames.len() / 2];
        assert!(burst < 8.0, "{burst} dB");
    }

    #[test]
    fn cycles_vary_as_measured_engines_do() {
        // Soltau (Proc. IMechE (AD) 1960–61 no. 2, Table 4), wide-open throttle, 2000 rev/min,
        // A/F 14, two compression ratios: mean deviations of the peak pressure 5.54–7.90 % and
        // of the i.m.e.p. 1.18–1.53 % — σ = 1.2533 × those for a normal spread: 6.9–9.9 % and
        // 1.48–1.92 %. Bands around those (ten cycles each in the paper). Near MBT the burn's
        // timing barely moves the work (Heywood §9.4.1), so the work's share is the charge.
        // Every cycle alike (combustion_jitter 0) is 0.
        let peaks = cov(&cycle_peaks(EngineDef::inline4(), 2500.0, 1.0, 4.0));
        assert!(
            (0.05..0.12).contains(&peaks),
            "full load COV of pmax {peaks}"
        );
        let work = cov(&cycle_works(EngineDef::inline4(), 2500.0, 1.0, 4.0));
        assert!(
            (0.012..0.024).contains(&work),
            "full load COV of the work {work}"
        );
        let mut flat = EngineDef::inline4();
        flat.sound.combustion_jitter = 0.0;
        assert!(cov(&cycle_peaks(flat, 2500.0, 1.0, 1.0)) < 1e-4);
    }

    #[test]
    fn the_wind_scatters_the_tails_sound_without_taking_its_level() {
        // the air's turbulence is a random delay on each tail's path (Ostashev & Wilson 2016,
        // eq. 7.184): the waveform changes, the level does not (strong wind, 10 m away)
        let render = |u_star: f64| {
            let mut d = EngineDef::inline4();
            d.sound.wind_friction_m_s = u_star;
            d.sound.listener_distance_m = 10.0;
            let mut e = Engine::new(d, 4000.0, 1);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(4000.0),
                ..Controls::default()
            };
            run(&mut e, 0.6, &c)
        };
        let (still, windy) = (render(0.0), render(0.6));
        let tail = |x: &[f64]| x[x.len() / 2..].iter().map(|v| v * v).sum::<f64>();
        let differ = still.iter().zip(&windy).filter(|(a, b)| a != b).count();
        assert!(
            differ > still.len() / 4,
            "{differ} of {} samples differ",
            still.len()
        );
        let db = 10.0 * (tail(&windy) / tail(&still)).log10();
        assert!(db.abs() < 0.3, "{db} dB");
    }

    /// The engine's sound with every source off but the valve seats at `mechanical` and the
    /// block at `block`, over 0.2 s at 3000 rpm, on `def`.
    fn seats_only(mut d: EngineDef, mechanical: f64, block: f64) -> Vec<f64> {
        d.sound = crate::sound::SoundDef {
            flow_noise: 0.0,
            intake: 0.0,
            combustion_jitter: 0.0,
            valve_jet: 0.0,
            duct_flow: 0.0,
            mechanical,
            block,
            // the seats and the combustion alone: the piston and journal impacts off
            piston_slap: 0.0,
            main_bearings: 0.0,
            // still air: the wind's random delays would smear a strike's onset
            wind_friction_m_s: 0.0,
            ..crate::sound::SoundDef::default()
        };
        let mut e = Engine::new(d, 3000.0, 1);
        let c = Controls {
            throttle: 0.3,
            hold_rpm: Some(3000.0),
            ..Controls::default()
        };
        run(&mut e, 0.2, &c)
    }

    /// What the valve seats add to `d`'s sound (with them on, minus off).
    fn ticks(d: &EngineDef) -> Vec<f64> {
        let off = seats_only(d.clone(), 0.0, 0.0);
        seats_only(d.clone(), 1.0, 0.0)
            .iter()
            .zip(&off)
            .map(|(a, b)| a - b)
            .collect()
    }

    #[test]
    fn a_turbo_boosts_the_charge_after_a_lag() {
        // The inline-4 held at 4000 rpm, full throttle, with the default turbo: the boost builds
        // over tenths of a second (the shaft's inertia), then the denser charge makes more torque
        // than the same engine breathing the atmosphere — with ~1 bar of boost, half as much
        // again at least (the turbine's back pressure and the hotter charge take some of the
        // doubled density back)
        let na = EngineDef::inline4();
        let turbo = EngineDef {
            turbo: Some(crate::turbo::TurboDef::default()),
            ..na.clone()
        };
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(4000.0),
            ..Controls::default()
        };
        let mut e = Engine::new(turbo, 4000.0, 1);
        let dt = 1.0 / 48_000.0;
        let mut boost = Vec::new();
        for k in 0..(3.0 / dt) as usize {
            e.step(dt, &c);
            if k % 480 == 0 {
                boost.push(e.turbo().map_or(ATM_PA, |s| s.boost_pa) - ATM_PA);
            }
            // flat out the manifold sits within the throttle's drop of the boost: the blow-off
            // valve stays shut
            assert_eq!(e.turbo().map_or(0.0, |s| s.bov_m_dot), 0.0, "vents at {k}");
        }
        let last = *boost.last().unwrap();
        assert!(last > 0.5e5, "boost {last} Pa");
        let t90 = boost.iter().position(|&b| b >= 0.9 * last).unwrap() as f64 * 0.01;
        assert!(t90 > 0.1, "boost at 90 % after {t90} s");
        let mut n = Engine::new(na, 4000.0, 1);
        for _ in 0..(3.0 / dt) as usize {
            n.step(dt, &c);
        }
        let (tt, tn) = (e.torque_nm(), n.torque_nm());
        assert!(tt > 1.5 * tn, "turbo {tt:.0} N·m, NA {tn:.0}");
    }

    #[test]
    fn a_blow_off_jet_and_a_tails_swing_by_hand() {
        // 2 bar at 300 K: ρ = 2e5 / (287.05·300) = 2.3225 kg/m³; 0.02 kg/s through 3 cm²
        // leaves at 0.02 / (2.3225·3e-4) = 28.70 m/s from a 19.54 mm bore (√(4·3e-4/π))
        let s = crate::turbo::TurboState {
            boost_pa: 2e5,
            boost_t_k: 300.0,
            turbine_inlet_pa: ATM_PA,
            turbine_inlet_t_k: 300.0,
            shaft_rpm: 0.0,
            bov_m_dot: 0.02,
            wastegate_open: 0.0,
            vanes_open: 0.0,
            turbine_dp_dm: 0.0,
            charge_tau_s: 0.05,
        };
        let (v, d, rho) = bov_jet(&s, 3e-4);
        assert_relative_eq!(rho, 2.3225, max_relative = 2e-4);
        assert_relative_eq!(v, 28.70, max_relative = 2e-4);
        assert_relative_eq!(d, 0.019544, max_relative = 2e-4);
        // 400 Pa on 400 Pa·s/m: 1 m/s from one exit, half from each of two
        assert_relative_eq!(tail_swing_velocity(400.0, 400.0, 1.0), 1.0);
        assert_relative_eq!(tail_swing_velocity(400.0, 400.0, 2.0), 0.5);
    }

    #[test]
    fn a_lag_moves_its_share_of_the_gap_and_never_past_it() {
        // dt/τ of the gap per step, by hand: 1/4 of 0→1, 1/4 of 2→6; a step longer than τ lands
        // on the target
        assert_relative_eq!(lag(0.0, 1.0, 1.0, 4.0), 0.25);
        assert_relative_eq!(lag(2.0, 6.0, 1.0, 4.0), 3.0);
        assert_relative_eq!(lag(0.0, 1.0, 8.0, 4.0), 1.0);
    }

    #[test]
    fn the_turbo_follows_the_engines_mean_flows_over_50_ms() {
        // 64 steps at 48 kHz span 1/750 s, k = span / 0.05 s = 1/37.5, by hand. The engine pushed
        // 0.2 kg/s at 1000 K and drew 0.3 kg/s against means of 0.1 kg/s, 900 K, 0.1 kg/s:
        // each mean moves 1/37.5 of its gap
        let dt = 1.0 / 48_000.0;
        let span = 64.0 * dt;
        let ex = 0.2 * span;
        let m = turbo_mean_flows((0.1, 900.0, 0.1), (64, ex, ex * 1000.0, 0.3 * span), dt);
        assert_relative_eq!(m.0, 0.1 + 0.1 / 37.5, max_relative = 1e-12);
        assert_relative_eq!(m.1, 900.0 + 100.0 / 37.5, max_relative = 1e-12);
        assert_relative_eq!(m.2, 0.1 + 0.2 / 37.5, max_relative = 1e-12);
        // nothing left: the flow decays, the temperature keeps its last mean
        let m = turbo_mean_flows((0.1, 900.0, 0.1), (64, 0.0, 0.0, 0.0), dt);
        assert_relative_eq!(m.0, 0.1 - 0.1 / 37.5, max_relative = 1e-12);
        assert_eq!(m.1, 900.0);
    }

    #[test]
    fn a_rotors_spark_follows_its_map_and_a_pistons_takes_mbt() {
        // the Renesis at 2000 rpm: 0.35 + 0.65·2000/4000 = 0.675 of MBT; at 8000, all of it; a
        // piston engine always all of it
        let r = EngineDef::mazda_renesis();
        let mbt = r.spark_advance_for(1.0);
        assert!(mbt > 10.0, "MBT {mbt}°");
        assert_relative_eq!(spark_advance_deg(&r, 1.0, 2000.0), 0.675 * mbt);
        assert_relative_eq!(spark_advance_deg(&r, 1.0, 8000.0), mbt);
        let p = EngineDef::inline4();
        assert_relative_eq!(spark_advance_deg(&p, 1.0, 2000.0), p.spark_advance_for(1.0));
    }

    #[test]
    fn the_engine_sees_the_turbo_through_a_2_ms_lag_and_steps_it_every_64_steps() {
        let dt = 1.0 / 48_000.0;
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(3000.0),
            ..Controls::default()
        };
        let mut e = Engine::new(EngineDef::honda_k20c1(), 3000.0, 1);
        for _ in 0..2400 {
            e.step(dt, &c);
        }
        let s0 = e.turbo_seen.expect("a turbo engine sees its turbo");
        let target = crate::turbo::TurboState {
            boost_pa: s0.boost_pa + 10_000.0,
            boost_t_k: s0.boost_t_k + 10.0,
            turbine_inlet_pa: s0.turbine_inlet_pa + 10_000.0,
            turbine_dp_dm: s0.turbine_dp_dm + 1000.0,
            ..s0
        };
        e.turbo_state = Some(target);
        e.turbo_acc.0 = 0;
        e.step(dt, &c);
        // not a 64th step: the turbo holds its state
        assert_eq!(e.turbo_state, Some(target));
        // dt / 2 ms = 1/96 of each gap, by hand
        let s = e.turbo_seen.unwrap();
        assert_relative_eq!(
            s.boost_pa - s0.boost_pa,
            10_000.0 / 96.0,
            max_relative = 1e-9
        );
        assert_relative_eq!(s.boost_t_k - s0.boost_t_k, 10.0 / 96.0, max_relative = 1e-9);
        assert_relative_eq!(
            s.turbine_inlet_pa - s0.turbine_inlet_pa,
            10_000.0 / 96.0,
            max_relative = 1e-9
        );
        assert_relative_eq!(
            s.turbine_dp_dm - s0.turbine_dp_dm,
            1000.0 / 96.0,
            max_relative = 1e-9
        );
        // the 64th step moves the turbo and starts a new span
        e.turbo_acc.0 = TURBO_EVERY - 1;
        e.step(dt, &c);
        assert_ne!(e.turbo_state, Some(target));
        assert_eq!(e.turbo_acc.0, 0);
    }

    #[test]
    fn the_exhaust_pushes_against_the_turbines_inlet() {
        // The inline-4 at 3000 rpm, full throttle, its ports seeing 1 bar more at the turbine's
        // inlet (the intake at the atmosphere): the pistons push the exhaust out against it, about
        // V_d·Δp/4π = 2.0e-3·1e5/4π ≈ 16 N·m of pumping work by hand; at least half of it shows
        let run = |inlet_pa: f64| {
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(3000.0),
                ..Controls::default()
            };
            let mut e = Engine::new(EngineDef::inline4(), 3000.0, 1);
            let seen = crate::turbo::TurboState {
                boost_pa: ATM_PA,
                boost_t_k: crate::intake_fv::AMBIENT_T_K,
                turbine_inlet_pa: inlet_pa,
                turbine_inlet_t_k: 300.0,
                shaft_rpm: 0.0,
                bov_m_dot: 0.0,
                wastegate_open: 0.0,
                vanes_open: 0.0,
                turbine_dp_dm: 0.0,
                charge_tau_s: 0.05,
            };
            let dt = 1.0 / 48_000.0;
            let mut sum = 0.0;
            let n = 48_000;
            for k in 0..n {
                e.turbo_seen = Some(seen);
                e.step(dt, &c);
                if k >= n / 2 {
                    sum += e.torque_nm();
                }
            }
            sum / (n / 2) as f64
        };
        let (free, back) = (run(ATM_PA), run(ATM_PA + 1e5));
        assert!(
            free - back > 8.0,
            "free {free:.1} N·m, against 1 bar {back:.1}"
        );
    }

    #[test]
    fn a_lift_off_under_boost_blows_off() {
        // A turbo engine heard with its blow-off valve's jet (`sound.blow_off` 1) and without
        // (0), the physics the same: identical while the pedal is down (the valve is shut), apart
        // once it lifts under boost
        let run = |blow_off: f64| {
            let mut d = EngineDef {
                turbo: Some(crate::turbo::TurboDef {
                    bov_recirculating: false,
                    ..crate::turbo::TurboDef::default()
                }),
                ..EngineDef::inline4()
            };
            d.sound.blow_off = blow_off;
            let mut e = Engine::new(d, 4000.0, 1);
            let dt = 1.0 / 48_000.0;
            let on = Controls {
                throttle: 1.0,
                hold_rpm: Some(4000.0),
                ..Controls::default()
            };
            let off = Controls {
                throttle: 0.0,
                ..on
            };
            let a: Vec<f64> = (0..(2.0 / dt) as usize).map(|_| e.step(dt, &on)).collect();
            let b: Vec<f64> = (0..(0.3 / dt) as usize).map(|_| e.step(dt, &off)).collect();
            (a, b)
        };
        let (on_heard, off_heard) = run(1.0);
        let (on_quiet, off_quiet) = run(0.0);
        assert_eq!(on_heard, on_quiet);
        let rms = |x: &[f64]| (x.iter().map(|v| v * v).sum::<f64>() / x.len() as f64).sqrt();
        let jet: Vec<f64> = off_heard
            .iter()
            .zip(&off_quiet)
            .map(|(a, b)| a - b)
            .collect();
        assert!(
            rms(&jet) > 0.01 * rms(&off_quiet),
            "{} vs {}",
            rms(&jet),
            rms(&off_quiet)
        );
    }

    /// The TDI's sound at idle for `seconds`, its first second of settling dropped.
    fn tdi_idle(edit: impl Fn(&mut crate::sound::SoundDef), seconds: f64) -> Vec<f64> {
        let mut d = EngineDef::vw_tdi();
        // the combustion path's own highs: the mechanical impacts left out
        (d.sound.main_bearings, d.sound.piston_slap) = (0.0, 0.0);
        edit(&mut d.sound);
        let mut e = Engine::new(d, 900.0, 1);
        let c = Controls::default();
        let dt = 1.0 / 48_000.0;
        let n = (seconds / dt) as usize;
        let out: Vec<f64> = (0..n).map(|_| e.step(dt, &c)).collect();
        out[48_000..].to_vec()
    }

    #[test]
    fn a_diesels_cycles_differ_from_each_other() {
        // cylinder 1's peak pressure, cycle by cycle at idle: identical cycles barely spread it
        let spread = |jitter: f64| {
            let mut d = EngineDef::vw_tdi();
            d.sound.combustion_jitter = jitter;
            let mut e = Engine::new(d, 900.0, 1);
            let c = Controls::default();
            for _ in 0..48_000 {
                e.step(DT, &c);
            }
            let (mut peaks, mut best, mut last) = (Vec::new(), 0.0_f64, e.cylinder(0).cycle_deg);
            while peaks.len() < 20 {
                e.step(DT, &c);
                let v = e.cylinder(0);
                if v.cycle_deg < last {
                    peaks.push(best);
                    best = 0.0;
                }
                last = v.cycle_deg;
                best = best.max(v.pressure_pa);
            }
            let peaks = &peaks[1..];
            let mean = peaks.iter().sum::<f64>() / peaks.len() as f64;
            (peaks.iter().map(|p| (p - mean).powi(2)).sum::<f64>() / peaks.len() as f64).sqrt()
        };
        let (on, off) = (spread(1.0), spread(0.0));
        // without jitter the idle governor's hunting still spreads it: the jitter adds to that
        assert!(on > 1.3 * off, "{on} Pa with, {off} Pa without");
    }

    #[test]
    fn a_diesels_chamber_rings_above_what_its_slow_burn_reaches() {
        let high = |x: &[f64]| {
            x.windows(3)
                .map(|w| (w[2] - 2.0 * w[1] + w[0]).powi(2))
                .sum::<f64>()
        };
        let on = high(&tdi_idle(|_| {}, 2.5));
        let off = high(&tdi_idle(|s| s.chamber_ring = 0.0, 2.5));
        // the second difference weighs the highs: at least 6 dB more of them with the ringing
        assert!(on > 4.0 * off, "{on} with, {off} without");
    }

    #[test]
    fn a_diesels_cylinders_each_strike_the_block_in_their_own_voice_at_the_same_level() {
        let high = |x: &[f64]| {
            x.windows(3)
                .map(|w| (w[2] - 2.0 * w[1] + w[0]).powi(2))
                .sum::<f64>()
        };
        let on = tdi_idle(|_| {}, 2.5);
        let off = tdi_idle(|s| s.block_modes = 0.0, 2.5);
        assert_ne!(on, off);
        // the modes keep the mean level of what they replace: within 3 dB
        let ratio = high(&on) / high(&off);
        assert!((0.5..2.0).contains(&ratio), "{ratio}");
    }

    #[test]
    fn a_diesels_sprays_change_how_each_cycle_strikes() {
        let hits = |spread: f64| {
            let mut d = EngineDef::vw_tdi();
            if let Combustion::Diesel(x) = &mut d.combustion {
                x.spray_spread_deg = spread;
            }
            let mut e = Engine::new(d, 900.0, 1);
            let c = Controls::default();
            (0..72_000).map(|_| e.step(DT, &c)).collect::<Vec<f64>>()
        };
        assert_ne!(hits(4.0), hits(0.0));
    }

    #[test]
    fn the_k20c1_casts_its_uneven_primaries_in_its_head() {
        // Four tracts cast into one outlet in the head, of very uneven lengths (JE Pistons / 4
        // Piston Racing's K20C1 head; BTCC's "Race Engine of the Year"). By hand from its 94 mm
        // bore pitch, the outlet central, 80 mm of port: inner √(47² + 80²) = 93 mm, outer
        // √(141² + 80²) = 162 mm; the mean of the pipes 0.13 m, ±0.032 m.
        let d = EngineDef::honda_k20c1();
        let lengths: Vec<f64> = d
            .exhaust
            .primary_length_deviation_m
            .iter()
            .map(|x| d.exhaust.primary_length_m + x)
            .collect();
        assert_eq!(lengths.len(), 4);
        for (l, want) in lengths.iter().zip([0.162, 0.098, 0.098, 0.162]) {
            assert!((l - want).abs() < 1e-9, "{lengths:?}");
        }
    }

    #[test]
    fn a_direct_injected_lift_off_stops_firing_with_its_injections() {
        // The K20C1 injects into the cylinder (EngineLabs; Mountune's K20C1 data: "direct fuel
        // injection"): no port wall holds a film for the cylinders to burn after the cut
        // (Aquino's x–τ is the port-injected engine's). Revved free to its limiter on full boost
        // and lifted off: after the charges already injected (0.1 s, 5 cycles a cylinder at
        // 6000 rpm), nothing fires and nothing burns in the exhaust. With the port film it
        // fired 121 times and burnt 4.8 kJ in the exhaust over that second.
        let mut e = Engine::new(EngineDef::honda_k20c1(), 3000.0, 1);
        let dt = 1.0 / 48_000.0;
        let c = |throttle| Controls {
            throttle,
            ..Controls::default()
        };
        (0..(2.0 / dt) as usize).for_each(|_| {
            e.step(dt, &c(1.0));
        });
        (0..(0.1 / dt) as usize).for_each(|_| {
            e.step(dt, &c(0.0));
        });
        let (n, q) = (e.combustions(), e.afterburn_j());
        (0..(0.9 / dt) as usize).for_each(|_| {
            e.step(dt, &c(0.0));
        });
        let (fired, burnt) = (e.combustions() - n, e.afterburn_j() - q);
        assert!(fired == 0 && burnt < 1.0, "{fired} fired, {burnt} J");
    }

    #[test]
    fn a_turbo_engine_is_heard_with_its_compressors_tone_at_blade_passing() {
        // With and without the tone, the physics the same: their difference is a tone at Z·N of
        // the shaft alone, here 6 blades at the speed the turbo reports.
        let run = |whine: f64| {
            let mut d = EngineDef {
                turbo: Some(crate::turbo::TurboDef::default()),
                ..EngineDef::inline4()
            };
            d.sound.compressor_whine = whine;
            let mut e = Engine::new(d, 4000.0, 1);
            let dt = 1.0 / 192_000.0;
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(4000.0),
                ..Controls::default()
            };
            let x: Vec<f64> = (0..(1.2 / dt) as usize).map(|_| e.step(dt, &c)).collect();
            (x, e.turbo().expect("a turbo").shaft_rpm)
        };
        let ((on, rpm), (off, _)) = (run(1.0), run(0.0));
        let tail = on.len() - 19_200;
        let diff: Vec<f64> = on[tail..]
            .iter()
            .zip(&off[tail..])
            .map(|(a, b)| a - b)
            .collect();
        let changes = diff.windows(2).filter(|w| w[0] * w[1] < 0.0).count() as f64;
        // 0.1 s, two sign changes a cycle
        let f = changes / (2.0 * 0.1);
        let expected = 6.0 * rpm / 60.0;
        assert!(expected > 1000.0, "the shaft spins: {rpm} rpm");
        assert!((f / expected - 1.0).abs() < 0.05, "{f} Hz vs {expected} Hz");
    }

    #[test]
    fn the_k20c1_blows_out_through_the_fk8s_outlets() {
        // The FK8's silencer ends in three tips, the outer two straight-through (Honda's product
        // planner, via Mod Bargains; Tomei lists them 86 mm inside); the K20C1 counts those two.
        assert_eq!(EngineDef::honda_k20c1().exhaust.tail_outlets, 2);
    }

    #[test]
    fn two_outlets_halve_the_jets_speed() {
        // Continuity at a fixed flow: twice the area, half the speed. On the correlation,
        // u^7.5·A, that is 2^-7.5·2 = 2^-6.5 in power: −19.6 dB.
        let speed = |outlets: u32| {
            let mut d = EngineDef::inline4();
            d.exhaust.tail_outlets = outlets;
            let mut e = Engine::new(d, 5000.0, 1);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(5000.0),
                ..Controls::default()
            };
            run(&mut e, 0.5, &c);
            let n = (0.2 / DT) as usize;
            let mut u = 0.0;
            for _ in 0..n {
                e.step(DT, &c);
                u += e.tail_exit_velocity()[0] / n as f64;
            }
            u
        };
        let (one, two) = (speed(1), speed(2));
        assert!((two / one - 0.5).abs() < 0.05, "{one} vs {two} m/s");
    }

    #[test]
    fn the_k20c1_breathes_out_through_the_fk8s_57_mm_pipe() {
        // The FK8's factory pipework is 57 mm (Real Speed Engineering, RSE titanium exhaust for
        // the FK8: "standard pipework of just 57mm"); the tail and the pipe after the catalyst
        // are that bore, not the 50 mm of the K20A it is built from.
        let d = EngineDef::honda_k20c1();
        assert_eq!(d.exhaust.tail_diameter_m, 0.057);
        let pipes: Vec<f64> = d
            .exhaust
            .after_collector
            .iter()
            .filter_map(|s| match s {
                crate::exhaust::Segment::Pipe { diameter_m, .. } => Some(*diameter_m),
                _ => None,
            })
            .collect();
        assert!(
            !pipes.is_empty() && pipes.iter().all(|&d| d == 0.057),
            "{pipes:?}"
        );
    }

    #[test]
    fn a_lift_off_under_boost_lets_the_boost_down_through_its_volume() {
        // The boost is the pressure of the air between compressor and throttle (intercooler and
        // pipes, 5 L): it moves at dp/dt = RT/V·(ṁ in − ṁ out), at most 287·320/0.005·0.3 kg/s ≈
        // 5.5 MPa/s, 7.4 kPa over one turbo step at 48 kHz (64 steps, 1.33 ms). Taken as the
        // compressor's instant delivery it jumped 75 kPa at every step after a lift-off, the
        // blow-off valve shut and open by turns (a 3 kHz square wave at 384 kHz: heard as a
        // burst at every shift).
        let mut e = Engine::new(EngineDef::honda_k20c1(), 6500.0, 1);
        let dt = 1.0 / 48_000.0;
        let on = Controls {
            throttle: 1.0,
            hold_rpm: Some(6500.0),
            ..Controls::default()
        };
        let off = Controls {
            throttle: 0.0,
            ..on
        };
        (0..(2.5 / dt) as usize).for_each(|_| {
            e.step(dt, &on);
        });
        let boost = |e: &Engine| e.turbo().expect("a turbo").boost_pa;
        let full = boost(&e);
        assert!(full > ATM_PA + 1e5, "{full}");
        let (mut last, mut jump): (f64, f64) = (full, 0.0);
        (0..(0.5 / dt) as usize).for_each(|_| {
            e.step(dt, &off);
            jump = jump.max((boost(&e) - last).abs());
            last = boost(&e);
        });
        assert!(jump < 10e3, "{jump}");
        // and with the throttle shut it does not climb (the shaft still spinning, the open
        // valve holds it near the compressor's delivery through it)
        assert!(last < full, "{last} vs {full}");
    }

    #[test]
    fn a_lift_off_under_boost_is_quieter_than_the_pull() {
        // Throttle shut on full boost: 0.4 bar in the manifold against 2.5 bar before the
        // turbine, the valves blow back and forth — pulses the turbine's nozzle meets before the
        // tail (a series element R = dp₀₃/dṁ, transmitting 1/(1 + R·A/2c): about a fifth at a
        // lift-off's low flow and high inlet pressure). Without it they reached the tail whole and
        // every shift was 13–16 dB over the pull it interrupted; a real car's falls silent.
        // On the FV exhaust, the model Ultra and the render run: since the valves send their
        // waves at the gas's own density the waveguide's linear duct carries the wave, not the
        // mass, and its full-throttle pull comes out under the gas dynamics' (FINDINGS,
        // 2026-11-19), the lift-off over it.
        let mut fv = EngineDef::honda_k20c1();
        fv.exhaust.model = crate::exhaust::ExhaustModel::Fv;
        let mut e = Engine::new(fv, 6500.0, 1);
        let dt = 1.0 / 48_000.0;
        let on = Controls {
            throttle: 1.0,
            hold_rpm: Some(6500.0),
            ..Controls::default()
        };
        let off = Controls {
            throttle: 0.0,
            ..on
        };
        let rms = |x: &[f64]| (x.iter().map(|v| v * v).sum::<f64>() / x.len() as f64).sqrt();
        (0..(2.0 / dt) as usize).for_each(|_| {
            e.step(dt, &on);
        });
        let pull: Vec<f64> = (0..(0.5 / dt) as usize).map(|_| e.step(dt, &on)).collect();
        let lift: Vec<f64> = (0..(0.4 / dt) as usize).map(|_| e.step(dt, &off)).collect();
        assert!(rms(&lift) < rms(&pull), "{} vs {}", rms(&lift), rms(&pull));
    }

    #[test]
    fn a_turbo_engines_induction_pulses_die_in_its_charge_air() {
        // What reaches the air filter is the compressor's flow, not the throttle's: between them
        // the charge air (5 L) is a compliance C = V/(RT) drained by the compressor's and the
        // engine's conductances, a low-pass of τ = C/(1/R_c + ṁ/p) ≈ 20 ms — the firing at 100 Hz
        // passes 1/√(1 + (2π·100·0.02)²) ≈ 0.08 of it. Taken straight from the throttle, the
        // K20C1's boosted pull was 10-12 dB louder at its intake than at its tail.
        let swing = |turbo: bool| {
            let mut d = EngineDef::honda_k20c1();
            if !turbo {
                d.turbo = None;
            }
            let mut e = Engine::new(d, 3000.0, 1);
            let dt = 1.0 / 48_000.0;
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(3000.0),
                ..Controls::default()
            };
            (0..(2.0 / dt) as usize).for_each(|_| {
                e.step(dt, &c);
            });
            let x: Vec<f64> = (0..(0.4 / dt) as usize)
                .map(|_| {
                    e.step(dt, &c);
                    e.texture_signal
                })
                .collect();
            let mean = x.iter().sum::<f64>() / x.len() as f64;
            (x.iter().map(|v| (v - mean).powi(2)).sum::<f64>() / x.len() as f64).sqrt()
        };
        let (boosted, natural) = (swing(true), swing(false));
        assert!(boosted < 0.25 * natural, "{boosted} vs {natural}");
    }

    #[test]
    fn the_ports_see_the_turbine_inlet_move_smoothly() {
        // The turbo steps every 64 engine steps on 50 ms means: handed over as a staircase, its
        // inlet pressure stepped the ports' back pressure and the turbine's resistance every 64
        // steps — a click train heard as a tone at the update rate (6 kHz at 384 kHz, with its
        // 12 kHz harmonic). What the engine sees follows it continuously.
        let mut e = Engine::new(EngineDef::honda_k20c1(), 5000.0, 1);
        let dt = 1.0 / 48_000.0;
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(5000.0),
            ..Controls::default()
        };
        (0..(1.0 / dt) as usize).for_each(|_| {
            e.step(dt, &c);
        });
        let seen = |e: &Engine| e.turbo().expect("a turbo").turbine_inlet_pa;
        let mut last = seen(&e);
        let mut held = 0;
        let n = 6400;
        for _ in 0..n {
            e.step(dt, &c);
            if seen(&e) == last {
                held += 1;
            }
            last = seen(&e);
        }
        assert!(held < n / 10, "held {held} of {n} steps");
    }

    #[test]
    fn the_k20c1_rides_in_a_civic_type_r() {
        // Its own car: the FK8's six ratios and final drive, and a clutch that holds the
        // engine's torque — the hatchback's 350 N·m clutch slipped under the turbo's ~445 N·m and
        // the gears scene sat at 6000 rpm in every gear
        let v = EngineDef::honda_k20c1().vehicle;
        assert_eq!(
            v.gear_ratios,
            vec![3.625, 2.115, 1.529, 1.125, 0.911, 0.734]
        );
        assert_eq!(v.final_drive, 4.105);
        assert!(v.clutch_capacity_nm > 445.0, "{}", v.clutch_capacity_nm);
    }

    #[test]
    fn a_recirculating_bypass_valve_is_not_heard() {
        // the factory valve vents into the intake: the same lift-off, heard or not, is the same
        let run = |blow_off: f64| {
            let mut d = EngineDef {
                turbo: Some(crate::turbo::TurboDef::default()),
                ..EngineDef::inline4()
            };
            d.sound.blow_off = blow_off;
            let mut e = Engine::new(d, 4000.0, 1);
            let dt = 1.0 / 48_000.0;
            let on = Controls {
                throttle: 1.0,
                hold_rpm: Some(4000.0),
                ..Controls::default()
            };
            let off = Controls {
                throttle: 0.0,
                ..on
            };
            for _ in 0..(2.0 / dt) as usize {
                e.step(dt, &on);
            }
            (0..(0.3 / dt) as usize)
                .map(|_| (e.step(dt, &off), e.turbo().map_or(0.0, |s| s.bov_m_dot)))
                .collect::<Vec<_>>()
        };
        let (heard, quiet) = (run(1.0), run(0.0));
        assert!(heard.iter().any(|v| v.1 > 0.0), "it vents");
        assert_eq!(heard, quiet);
    }

    #[test]
    fn a_turbo_round_trips_and_old_files_have_none() {
        let old: EngineDef = serde_yaml_ng::from_str("cylinders: 4\n").unwrap();
        assert_eq!(old.turbo, None);
        let d = EngineDef {
            turbo: Some(crate::turbo::TurboDef::default()),
            ..EngineDef::inline4()
        };
        let json: EngineDef = serde_json::from_str(&serde_json::to_string(&d).unwrap()).unwrap();
        let yaml: EngineDef =
            serde_yaml_ng::from_str(&serde_yaml_ng::to_string(&d).unwrap()).unwrap();
        assert_eq!((json, yaml), (d.clone(), d));
    }

    #[test]
    fn titanium_valves_strike_their_seats_softer() {
        // F = v·√(k·m): a valve of 4430 kg/m³ against steel's 7850 strikes by √(4430/7850) =
        // √0.564331 = 0.751220 of the force, and what the seats add is linear in it
        let steel = EngineDef::single();
        let mut ti = steel.clone();
        ti.friction.valve_density_kg_m3 = 4430.0;
        let (a, b) = (ticks(&steel), ticks(&ti));
        let peak = a.iter().fold(0.0f64, |m, x| m.max(x.abs()));
        assert!(peak > 0.0);
        for (a, b) in a.iter().zip(&b) {
            assert!((b - 0.751220 * a).abs() <= 1e-5 * peak, "{a} {b}");
        }
    }

    #[test]
    fn an_engine_bay_muffles_the_valve_ticking() {
        // The default bay takes 4.0 dB at 63 Hz and 14.2 dB at 4 kHz (`engine_bay`'s tests): the
        // ticks, broadband, come out between the two, nearer the highs they are made of.
        let open = EngineDef::single();
        let mut closed = open.clone();
        closed.vehicle.engine_bay = Some(crate::engine_bay::EngineBay::default());
        let rms = |x: &[f64]| (x.iter().map(|v| v * v).sum::<f64>() / x.len() as f64).sqrt();
        let loss = 20.0 * (rms(&ticks(&open)) / rms(&ticks(&closed))).log10();
        assert!((8.0..14.2).contains(&loss), "{loss:.1} dB");
        // the combustion's path, the block's skirt into the open underside, does not go through it
        assert_eq!(
            seats_only(open.clone(), 0.0, 1.0),
            seats_only(closed, 0.0, 1.0)
        );
    }

    #[test]
    fn the_valve_seats_tick_linearly_through_the_head() {
        // What the seats add (with them on, minus off) is linear in `sound.mechanical`, and a
        // force acting as F/A_bore on the head: the same strikes on a bore of twice the area
        // add half. The first strike pushes the structure positive (a compressive force).
        let d = EngineDef::single();
        let off = seats_only(d.clone(), 0.0, 0.0);
        let one: Vec<f64> = seats_only(d.clone(), 1.0, 0.0)
            .iter()
            .zip(&off)
            .map(|(a, b)| a - b)
            .collect();
        let two: Vec<f64> = seats_only(d.clone(), 2.0, 0.0)
            .iter()
            .zip(&off)
            .map(|(a, b)| a - b)
            .collect();
        let peak = one.iter().fold(0.0f64, |m, x| m.max(x.abs()));
        assert!(peak > 0.0, "the seats add nothing");
        for (a, b) in one.iter().zip(&two) {
            assert!((b - 2.0 * a).abs() <= 1e-9 * peak, "not linear: {a} {b}");
        }
        let first = one.iter().find(|x| x.abs() > 1e-6 * peak).copied().unwrap();
        assert!(first > 0.0, "first tick {first}");
        // twice the piston area: the bore × √2 (the strikes come at the same crank angles)
        let mut wide = d.clone();
        wide.geometry.bore_m *= 2f64.sqrt();
        let wide_off = seats_only(wide.clone(), 0.0, 0.0);
        let wide_one: Vec<f64> = seats_only(wide, 1.0, 0.0)
            .iter()
            .zip(&wide_off)
            .map(|(a, b)| a - b)
            .collect();
        let wide_peak = wide_one.iter().fold(0.0f64, |m, x| m.max(x.abs()));
        assert!(
            (wide_peak / peak - 0.5).abs() < 1e-6,
            "{} vs {}",
            wide_peak,
            peak
        );
    }

    #[test]
    fn the_block_sounds_without_the_seats() {
        let d = EngineDef::single();
        let quiet = seats_only(d.clone(), 0.0, 0.0);
        let block = seats_only(d, 0.0, 1.0);
        let diff = block
            .iter()
            .zip(&quiet)
            .fold(0.0f64, |m, (a, b)| m.max((a - b).abs()));
        assert!(diff > 0.0, "the block adds nothing on its own");
    }

    #[test]
    fn coasting_down_from_the_redline_stays_a_sound() {
        // Every engine lifted off at its redline and coasting down a quarter of it. A K20A from 8300 rpm (fuel cut, throttle closed): the tail
        // flow keeps swinging through zero and the jets' band-pass follows it every sample. As a
        // direct-form biquad it ran away at ~6860 rpm (2.3 kPa rms, 264 kPa peaks: the "rarísimo"
        // distortion); the output must stay at the engine's own level (its peaks at full throttle)
        for d in [
            EngineDef::single(),
            EngineDef::inline4(),
            EngineDef::honda_k20a(),
            EngineDef::lfa_v10(),
            EngineDef::flatplane_v8(),
            EngineDef::crossplane_v8(),
        ] {
            let top = d.redline_rpm - 100.0;
            let mut e = Engine::new(d, top, 1);
            let wot = Controls {
                throttle: 1.0,
                hold_rpm: Some(top),
                ..Controls::default()
            };
            let at_wot = run(&mut e, 1.0, &wot)
                .iter()
                .fold(0.0f64, |a, v| a.max(v.abs()));
            let mut peak = 0.0f64;
            for k in 0..40 {
                let c = Controls {
                    throttle: 0.0,
                    hold_rpm: Some(top * (1.0 - 0.25 * k as f64 / 40.0)),
                    ..Controls::default()
                };
                peak = run(&mut e, 0.1, &c)
                    .iter()
                    .fold(peak, |a, v| a.max(v.abs()));
            }
            assert!(
                peak < 3.0 * at_wot,
                "{}: coasting peak {peak:.1} Pa, WOT {at_wot:.1} Pa",
                e.def.name
            );
        }
    }

    #[test]
    fn a_seating_pulse_carries_its_impulse() {
        // a half-sine of peak F over τ carries ∫ = 2Fτ/π: 292 N over 0.15 ms is 27.885 mN·s
        let dt = 1e-6;
        let j: f64 = (0..200)
            .map(|k| seat_pulse(292.0, k as f64 * dt) * dt)
            .sum();
        assert!((j / 0.027885 - 1.0).abs() < 0.01, "{j}");
        assert_eq!(seat_pulse(292.0, -1e-6), 0.0);
        assert_eq!(seat_pulse(292.0, SEAT_PULSE_S + 1e-9), 0.0);
    }

    #[test]
    fn the_valves_tick_harder_as_the_engine_turns_faster() {
        // valve seating heard through the block alone (no combustion noise, no exhaust): each
        // seat strikes with a force ∝ its closing speed ∝ rpm, twice as often at twice the
        // speed, so the ticking's energy grows ~ rpm³: ×8 from 2000 to 4000 rpm
        let ticks = |rpm: f64| {
            let tick = |mech: f64| {
                let mut d = EngineDef::inline4();
                d.sound.block = 0.0;
                d.sound.mechanical = mech;
                let mut e = Engine::new(d, rpm, 1);
                let c = Controls {
                    throttle: 0.5,
                    hold_rpm: Some(rpm),
                    ..Controls::default()
                };
                run(&mut e, 0.3, &c);
                run(&mut e, 0.3, &c)
            };
            let (with, without) = (tick(1.0), tick(0.0));
            with.iter()
                .zip(&without)
                .map(|(a, b)| (a - b).powi(2))
                .sum::<f64>()
        };
        let (slow, fast) = (ticks(2000.0), ticks(4000.0));
        assert!(slow > 0.0, "no ticking at all");
        let r = fast / slow;
        assert!(
            (4.0..16.0).contains(&r),
            "energy ×{r} from 2000 to 4000 rpm"
        );
    }

    #[test]
    fn displacement_and_even_firing_offsets() {
        let d = EngineDef::inline4();
        // 4 × 4.99556e-4 = 1.99822e-3 m³
        assert_relative_eq!(d.displacement_m3(), 1.99822e-3, max_relative = 1e-5);
        // order 1-3-4-2 every 180°: cyl1 0°, cyl3 180°, cyl4 360°, cyl2 540°
        assert_eq!(d.phase_offsets_deg(), vec![0.0, 540.0, 180.0, 360.0]);
        assert_eq!(EngineDef::single().phase_offsets_deg(), vec![0.0]);
    }

    #[test]
    fn each_preset_names_itself_and_sizes_its_plenum_to_its_displacement() {
        // the multi-cylinder presets size their plenum at 1–3 times the displacement (our
        // estimate: big enough to damp the intake pulses, small enough for a quick throttle)
        for d in [EngineDef::inline4(), EngineDef::lfa_v10()] {
            let ratio = d.plenum_volume_m3 / d.displacement_m3();
            assert!((1.0..=3.0).contains(&ratio), "{}: {ratio}", d.name);
        }
        assert_eq!(EngineDef::inline4().name, "Inline-4 2.0");
    }

    #[test]
    fn a_moving_spark_fires_each_charge_exactly_once() {
        // The ECU moves the spark between cycles (rpm map, idle trim). A 30° jump earlier must
        // not skip the cylinder whose crank sits between the two angles, nor one later fire a
        // charge twice: one spark per charge. Each run jumps one way and creeps back the other
        // (slower than the crank, which is always safe), so misses and doubles cannot cancel.
        for jump_earlier in [true, false] {
            let mut e = Engine::new(EngineDef::inline4(), 3000.0, 1);
            let c = Controls {
                throttle: 0.5,
                hold_rpm: Some(3000.0),
                ..Controls::default()
            };
            run(&mut e, 0.2, &c);
            let c0 = e.combustions;
            let (lo, hi) = (5.0, 35.0);
            e.def.spark_advance_deg = if jump_earlier { lo } else { hi };
            for k in 0..(1.0 / DT) as usize {
                let a = &mut e.def.spark_advance_deg;
                if k % (0.02 / DT) as usize == 0 {
                    *a = if jump_earlier { hi } else { lo };
                } else {
                    // creep back over the 20 ms: 1.5 °/ms against the crank's 18 °/ms
                    let creep = (hi - lo) * DT / 0.02;
                    *a = if jump_earlier {
                        (*a - creep).max(lo)
                    } else {
                        (*a + creep).min(hi)
                    };
                }
                e.step(DT, &c);
            }
            // 3000 rpm, 4 cylinders: 25 cycles/s · 4 = 100 firings
            let fired = e.combustions - c0;
            assert!(
                (99..=101).contains(&fired),
                "jump earlier {jump_earlier}: {fired} firings"
            );
        }
    }

    #[test]
    fn a_primary_holds_its_volume_of_gas_at_one_atmosphere() {
        // 40 mm × 0.7 m: V = π/4·0.04²·0.7 = 8.7965e-4 m³; at 900 K,
        // ρ = 101 325/(287·900) = 0.39228 kg/m³ → 3.4506e-4 kg
        let ex = crate::exhaust::ExhaustDef::default();
        assert_relative_eq!(primary_gas_mass(&ex, 900.0), 3.4506e-4, max_relative = 1e-4);
    }

    #[test]
    fn the_primary_wall_warms_with_a_minute_time_constant() {
        // A first-order lag, dT_w/dt = (T_gas − T_w)/60 s: over one second from cold (320 K)
        // the wall rises by the mean excess of the gas over it divided by 60.
        let mut e = Engine::new(EngineDef::inline4(), 3000.0, 1);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(3000.0),
            ..Controls::default()
        };
        let (mut excess, n) = (0.0, (1.0 / DT) as usize);
        for _ in 0..n {
            excess += e.cyl[0].port_t - e.cyl[0].wall_t;
            e.step(DT, &c);
        }
        let rise = e.cyl[0].wall_t - 320.0;
        let want = excess / n as f64 / 60.0;
        assert!(want > 3.0, "the gas should be hot: {want} K/s");
        assert_relative_eq!(rise, want, max_relative = 0.02);
    }

    #[test]
    fn primary_gas_mixes_and_cools_to_its_wall() {
        // equal masses at 300 and 900 K mix to 600 K (no time for the wall)
        assert_relative_eq!(
            port_gas_temperature(300.0, 1e-3, 1e-3, 900.0, 400.0, 0.1, 0.0),
            600.0
        );
        // no inflow, one τ = m·c_p/(h·A) = 1e-3·1004.5/(200·0.1) = 0.0502 s: 900 → 400 + 500/e
        let t = port_gas_temperature(900.0, 1e-3, 0.0, 0.0, 400.0, 0.1, 0.050_225);
        assert_relative_eq!(t, 400.0 + 500.0 / std::f64::consts::E, max_relative = 1e-4);
        // reversion takes pipe gas out: the rest keeps its temperature
        assert_eq!(
            port_gas_temperature(700.0, 1e-3, -5e-4, 300.0, 700.0, 0.1, 1e-3),
            700.0
        );
    }

    #[test]
    fn reversion_gas_is_as_hot_as_the_primary_holds() {
        // At full power the primaries fill with burnt gas (~800 K and up); after a second of
        // fuel cut they hold pumped air cooled towards the wall, and that is what reversion
        // pushes back into the cylinder (it was a fixed 800 K).
        let mut e = Engine::new(EngineDef::inline4(), 4400.0, 1);
        let hold = |t: f64| Controls {
            throttle: t,
            hold_rpm: Some(4400.0),
            ..Controls::default()
        };
        run(&mut e, 0.5, &hold(1.0));
        let hot = e.cyl[0].port_t;
        run(&mut e, 1.0, &hold(0.0));
        let cold = e.cyl[0].port_t;
        assert!(hot > 700.0, "full power: {hot} K");
        assert!(cold < 600.0, "after a second of overrun: {cold} K");
    }

    #[test]
    fn the_exhaust_source_is_the_volume_flow() {
        // An open pipe end radiates its volume velocity (Q = ṁ·R·T/p at the pipe's pressure),
        // not its mass flow: the waveguide is linear about gas at C_PRIMARY = 600 m/s, i.e.
        // T_ref = 600² / (1.4 · 287) = 895.97 K. A kilogram of gas at twice that is twice the
        // volume; cold reversion gas at 300 K is a third of it.
        let cp = crate::gas::CP;
        assert_relative_eq!(
            exhaust_source_flow(0.1, cp * 895.97),
            0.1,
            max_relative = 1e-4
        );
        assert_relative_eq!(
            exhaust_source_flow(0.1, cp * 2.0 * 895.97),
            0.2,
            max_relative = 1e-4
        );
        assert_relative_eq!(
            exhaust_source_flow(-0.1, cp * 300.0),
            -0.03348,
            max_relative = 1e-3
        );
    }

    #[test]
    fn the_fv_exhaust_valve_does_not_chatter_on_overrun() {
        // Between pipe steps the valve must see the primary as its characteristic impedance,
        // not a port cell that only updates at the FV rate: against that stale cell the flow
        // flipped direction on every pipe step (127 reversals in 7 cycles). An honest exchange
        // turns around about twice a cycle (blowdown or reversion, then the exhaust stroke).
        let mut d = EngineDef::inline4();
        d.exhaust.model = ExhaustModel::Fv;
        let mut e = Engine::new(d, 4400.0, 1);
        let c = Controls {
            hold_rpm: Some(4400.0),
            ..Controls::default()
        };
        run(&mut e, 0.5, &c);
        let (mut flips, mut prev) = (0, 0.0_f64);
        for _ in 0..(0.2 / DT) as usize {
            e.step(DT, &c);
            let f = e.flows[0];
            if f * prev < 0.0 {
                flips += 1;
            }
            if f != 0.0 {
                prev = f;
            }
        }
        // 4400 rpm: 36.7 cycles/s · 0.2 s = 7.3 cycles
        assert!(flips <= 25, "{flips} reversals in 7 cycles");
    }

    #[test]
    fn overrun_pumps_less_volume_through_the_valve_than_full_power() {
        // Fuel cut on a closed throttle: the cylinder reaches its exhaust opening at ~0.3 bar
        // instead of ~4.7 bar, so the valve's volume flow swings far less: the blowdown step
        // (1 − 0.32) against (4.74 − 1) bar is 5.5×, 15 dB. Counted as mass, cold reversion
        // gas made it ~0 dB; as volume (the waveguide's source) it must be at least 8 dB down.
        let ac_source = |throttle: f64| {
            let mut e = Engine::new(EngineDef::inline4(), 4400.0, 1);
            let c = Controls {
                throttle,
                hold_rpm: Some(4400.0),
                ..Controls::default()
            };
            run(&mut e, 0.5, &c);
            let q: Vec<f64> = (0..(0.2 / DT) as usize)
                .map(|_| {
                    e.step(DT, &c);
                    e.flows[0]
                })
                .collect();
            let m = q.iter().sum::<f64>() / q.len() as f64;
            (q.iter().map(|v| (v - m) * (v - m)).sum::<f64>() / q.len() as f64).sqrt()
        };
        let db = 20.0 * (ac_source(0.0) / ac_source(1.0)).log10();
        assert!(db < -8.0, "overrun source {db:.1} dB against full power");
    }

    /// Diagnostic (prints): where the overrun-vs-full-power level difference is lost, from the
    /// valve's mass flow to what the tail radiates, per preset.
    /// `cargo test -p engine-core --release coast_chain -- --ignored --nocapture`
    #[test]
    #[ignore]
    fn coast_chain() {
        let ac = |v: &[f64]| {
            let m = v.iter().sum::<f64>() / v.len() as f64;
            (v.iter().map(|x| (x - m).powi(2)).sum::<f64>() / v.len() as f64).sqrt()
        };
        for (d, layers) in [
            EngineDef::inline4(),
            EngineDef::lfa_v10(),
            EngineDef::crossplane_v8(),
        ]
        .into_iter()
        .flat_map(|d| [(d.clone(), true), (d, false)])
        {
            let mut d = d;
            if !layers {
                d.sound.flow_noise = 0.0;
                d.sound.intake = 0.0;
                d.sound.mechanical = 0.0;
            }
            let rpm = (0.7 * d.redline_rpm).round();
            let probe = |throttle: f64| {
                let mut e = Engine::new(d.clone(), rpm, 1);
                let c = Controls {
                    throttle,
                    hold_rpm: Some(rpm),
                    ..Controls::default()
                };
                run(&mut e, 0.6, &c);
                let (mut m, mut q, mut out, mut pevo) = (vec![], vec![], vec![], 0.0f64);
                for _ in 0..(0.2 / DT) as usize {
                    out.push(e.step(DT, &c));
                    let f = e.flows[0];
                    m.push(f);
                    // `flows` already is the volume source (exhaust_source_flow in step)
                    q.push(f);
                    pevo = pevo.max(e.cylinder(0).pressure_pa);
                }
                (ac(&m), ac(&q), ac(&out), pevo, out, q, m)
            };
            let (w, c) = (probe(1.0), probe(0.0));
            if !layers {
                // per cycle order: tail and source, overrun relative to full power (dB)
                let amp = |x: &[f64], k: usize| {
                    let w0 = 2.0 * PI * rpm / 120.0 * k as f64 * DT;
                    let (mut re, mut im) = (0.0, 0.0);
                    for (n, v) in x.iter().enumerate() {
                        re += v * (w0 * n as f64).cos();
                        im += v * (w0 * n as f64).sin();
                    }
                    (re * re + im * im).sqrt()
                };
                let row: Vec<String> = (1..=12)
                    .map(|k| {
                        format!(
                            "{k}:{:+.0}/{:+.0}",
                            20.0 * (amp(&c.5, k) / amp(&w.5, k)).log10(),
                            20.0 * (amp(&c.4, k) / amp(&w.4, k)).log10()
                        )
                    })
                    .collect();
                eprintln!("   order: source/tail dB  {}", row.join(" "));
                let flips = |m: &[f64]| m.windows(2).filter(|w| w[0] * w[1] < 0.0).count();
                let cycles = 0.2 * rpm / 120.0;
                eprintln!(
                    "   valve flow reversals per cycle: full {:.1}, overrun {:.1}",
                    flips(&w.6) as f64 / cycles,
                    flips(&c.6) as f64 / cycles
                );
            }
            let db = |a: f64, b: f64| 20.0 * (b / a).log10();
            eprintln!(
                "{:22} layers {layers:5} {rpm}: mass {:+.1} dB, volume {:+.1} dB, radiated {:+.1} dB; peak p {:.1}/{:.1} bar",
                d.name,
                db(w.0, c.0),
                db(w.1, c.1),
                db(w.2, c.2),
                w.3 / 1e5,
                c.3 / 1e5
            );
        }
    }

    #[test]
    fn woschni_gives_the_published_correlation() {
        // h = 3.26·B^−0.2·p^0.8·T^−0.55·w^0.8 (Heywood eq. 12.19, p in kPa): B = 0.1 m,
        // p = 5000 kPa, T = 2000 K, w = 10 m/s → 3.26 · 1.58489 · 910.28 · 0.015291 · 6.30957
        // = 453.8 W/(m²·K)
        assert_relative_eq!(
            woschni_htc(0.1, 5.0e6, 2000.0, 10.0),
            453.76,
            max_relative = 1e-4
        );
        // the gas velocity: 2.28·S̄p while compressing; 6.18·S̄p during gas exchange; plus the
        // combustion term 3.24e-3·(V_d·T_r / p_r·V_r)·(p − p_mot)
        assert_relative_eq!(woschni_velocity(10.0, false, 0.0), 22.8);
        assert_relative_eq!(woschni_velocity(10.0, true, 0.0), 61.8);
        assert_relative_eq!(woschni_velocity(10.0, false, 1000.0), 22.8 + 3.24);
        // S̄p = 2·S·N (Heywood eq. 2.2): 86 mm at 3000 rpm (50 rev/s) → 8.6 m/s, either way round
        let w = rpm_to_rad_s(3000.0);
        assert_relative_eq!(mean_piston_speed(0.086, w), 8.6, max_relative = 1e-12);
        assert_relative_eq!(mean_piston_speed(0.086, -w), 8.6, max_relative = 1e-12);
        // gas exchange: either valve off its seat
        assert!(!gas_exchange(0.0, 0.0));
        assert!(gas_exchange(1e-6, 0.0));
        assert!(gas_exchange(0.0, 1e-6));
        assert!(gas_exchange(1e-6, 1e-6));
    }

    #[test]
    fn the_spark_slews_at_half_the_crank_travel() {
        // 3000 rpm = 18 000 °/s; a 0.1 ms step travels 1.8°, so the trim moves at most 0.9°,
        // and the same running backwards
        for rpm in [3000.0, -3000.0] {
            let mut e = Engine::new(EngineDef::inline4(), 3000.0, 1);
            e.omega = rpm_to_rad_s(rpm);
            e.idle_spark_deg = 2.0;
            assert_relative_eq!(e.slew_spark(12.0, 1e-4), 2.9, max_relative = 1e-12);
            assert_relative_eq!(e.slew_spark(-8.0, 1e-4), 1.1, max_relative = 1e-12);
            assert_relative_eq!(e.slew_spark(2.5, 1e-4), 2.5, max_relative = 1e-12);
        }
    }

    #[test]
    fn each_cylinder_fires_at_its_spark_angle_before_top_centre() {
        // A charge fires on the first step past its `spark_advance(i) + idle trim` degrees
        // before its firing top centre (crank angle 720°), not half a turn late, and a retarded
        // trim (negative) fires it later. At idle the ECU holds a retard, so the trim is real.
        let mut e = Engine::new(EngineDef::inline4(), 800.0, 1);
        let c = Controls::default();
        run(&mut e, 3.0, &c);
        let mut checked = 0;
        let mut trims = (f64::MAX, f64::MIN);
        for _ in 0..(0.5 / DT) as usize {
            let armed: Vec<bool> = e.cyl.iter().map(|cs| cs.armed).collect();
            e.step(DT, &c);
            // the crank's travel this step, degrees
            let travel = e.omega.abs().to_degrees() * DT;
            for (i, (cs, was)) in e.cyl.iter().zip(armed).enumerate() {
                let want = e.spark_advance(i) + e.idle_spark_deg;
                if was && !cs.armed {
                    // signed: an idle retard can put the spark just after top centre
                    let btdc = (720.0 - cs.cycle_deg + 360.0).rem_euclid(720.0) - 360.0;
                    assert!(
                        btdc <= want + 0.01 && btdc > want - travel - 0.01,
                        "fired {btdc:.3}° BTDC, spark at {want:.3}° (step {travel:.3}°)"
                    );
                    checked += 1;
                    trims = (trims.0.min(e.idle_spark_deg), trims.1.max(e.idle_spark_deg));
                }
            }
        }
        // 800 rpm, 4 cylinders: 6.7 cycles/s · 4 · 0.5 s ≈ 13 firings
        assert!(checked >= 12, "{checked} firings checked");
        assert!(trims.1 < -1.0, "idle trim {trims:?}° should be a retard");
    }

    #[test]
    fn the_walls_take_a_textbook_share_of_the_fuel_energy() {
        // Heat to the combustion-chamber walls is ~15–35 % of the fuel energy at part load
        // (Heywood, ICE Fundamentals, §12.1); a Woschni coefficient lands an inline-4 at
        // 3000 rpm, half throttle, inside that band. And it grows with load: h ∝ p^0.8, so a
        // full cylinder loses about (charge ratio)^0.8 more per cycle than a throttled one.
        let heat = |throttle: f64| {
            let mut e = Engine::new(EngineDef::inline4(), 3000.0, 1);
            let c = Controls {
                throttle,
                hold_rpm: Some(3000.0),
                ..Controls::default()
            };
            run(&mut e, 0.3, &c);
            let (q0, f0) = (e.wall_heat_j, e.fuel_energy_j);
            run(&mut e, 0.5, &c);
            (e.wall_heat_j - q0, e.fuel_energy_j - f0)
        };
        let (q, f) = heat(0.5);
        let share = q / f;
        assert!(
            (0.15..0.35).contains(&share),
            "wall heat {share:.3} of the fuel"
        );
        let ((q_full, f_full), (q_light, f_light)) = (heat(1.0), heat(0.15));
        let load = f_full / f_light;
        let ratio = q_full / q_light;
        assert!(
            (ratio / load.powf(0.8) - 1.0).abs() < 0.15,
            "heat ratio {ratio:.2} for a charge ratio {load:.2} (want ≈ {:.2})",
            load.powf(0.8)
        );
    }

    /// An inline-4 at `rpm` with the idle loop's state set by hand, for one controller step.
    /// The single with a hand-set 0.15 % idle screw: the throttle tests' round numbers.
    fn single_with_screw() -> EngineDef {
        EngineDef {
            idle_throttle: 0.0015,
            ..EngineDef::single()
        }
    }

    fn idling_at(rpm: f64, integral: f64, rate: f64, spark: f64) -> Engine {
        // a hand-set idle screw of 0.55 % keeps the loop's numbers round
        let d = EngineDef {
            idle_throttle: 0.0055,
            ..EngineDef::inline4()
        };
        let mut e = Engine::new(d, rpm, 1);
        e.omega = rpm_to_rad_s(rpm);
        e.iac_last_rpm = rpm;
        e.iac_integral = integral;
        e.iac_rate = rate;
        e.idle_spark_deg = spark;
        e
    }

    #[test]
    fn without_its_own_idle_screw_the_bypass_opens_by_the_air_the_engine_swallows() {
        // the inline-4's idle air scale is 0.0086787 (below); the base opens 0.55 of it:
        // 0.55 · 0.0086787 = 0.0047733
        let mut d = EngineDef::inline4();
        d.idle_throttle = 0.0;
        let e = Engine::new(d.clone(), 800.0, 1);
        assert_relative_eq!(e.idle_base(), 0.004_773_3, max_relative = 1e-4);
        // an idle screw set by hand stays
        d.idle_throttle = 0.018;
        assert_eq!(Engine::new(d, 800.0, 1).idle_base(), 0.018);
        // a diesel has no throttle to open
        let sdi = EngineDef::vw_sdi();
        assert_eq!(Engine::new(sdi.clone(), sdi.idle_rpm, 1).idle_base(), 0.0);
    }

    #[test]
    fn the_idle_air_scale_is_what_the_engine_swallows_at_idle() {
        // inline-4, 86 × 86 mm (1.9982 L), idle 800 rpm, Ø60 mm throttle:
        // ρ(30 kPa, 300 K) = 0.34843 kg/m³; ṁ = 0.34843 · 1.9982e-3 · 800/120 = 4.6416e-3 kg/s;
        // choked flux from the atmosphere 0.040418 · 101325/√300 = 236.45 kg/(s·m²);
        // Cd·A = 0.8 · π/4 · 0.06² = 2.2619e-3 m² → 4.6416e-3 / 236.45 / 2.2619e-3 = 0.0086787
        let e = Engine::new(EngineDef::inline4(), 800.0, 1);
        assert_relative_eq!(e.idle_air_scale(), 0.008_678_7, max_relative = 1e-4);
    }

    #[test]
    fn after_a_blip_the_idle_settles_instead_of_hunting() {
        // Released from a 0.3 s full-throttle blip, an ECU brings the idle back and holds it:
        // from 2 s on within 15 % of the target (a driveability bound, ESTIMATE: the engines
        // that hunted measured 16–32 % over these 4 s with the air path's proportional term at
        // 0.05, the flat-plane V8 worst)
        for d in [
            EngineDef::flatplane_v8(),
            EngineDef::lfa_v10(),
            EngineDef::honda_k20a(),
            EngineDef::subaru_ej25(),
        ] {
            let target = d.idle_rpm;
            let mut e = Engine::new(d.clone(), target, 1);
            run(&mut e, 6.0, &Controls::default());
            let blip = Controls {
                throttle: 1.0,
                ..Controls::default()
            };
            run(&mut e, 0.3, &blip);
            run(&mut e, 2.0, &Controls::default());
            let worst = (0..(4.0 / DT) as usize)
                .map(|_| {
                    e.step(DT, &Controls::default());
                    (e.rpm() / target - 1.0).abs()
                })
                .fold(0.0f64, f64::max);
            assert!(
                worst < 0.15,
                "{}: {:.0} % off its idle",
                d.name,
                100.0 * worst
            );
        }
    }

    #[test]
    fn one_idle_control_step_by_hand() {
        let dt = 1e-3;
        let scale = 0.008_678_7;
        // 780 rpm against 800: err = 0.025; falling at 400 rpm/s (filtered: no new change,
        // so the rate decays by dt/τ = 1/150 → 397.33)
        let mut e = idling_at(780.0, 0.0, -400.0, -8.0);
        e.idle_control(dt, &Controls::default());
        assert_relative_eq!(e.iac_rate, -397.333, max_relative = 1e-5);
        // integral 0.5 · 0.025 · 1e-3 = 1.25e-5; air = scale · (1.25e-5 + 0.6 · 0.025)
        assert_relative_eq!(e.iac_integral, 1.25e-5, max_relative = 1e-9);
        assert_relative_eq!(e.iac, scale * 1.50125e-2, max_relative = 1e-4);
        // spark: 80 · 0.025 + 10 · 397.33/800 = 6.9667 from the −15° reserve → −8.0333°
        assert_relative_eq!(e.idle_spark_deg, -8.0333, max_relative = 1e-4);
        // a new speed reading: 700 → 720 rpm in 1 ms is 20 000 rpm/s, filtered by 1/150
        let mut e = idling_at(720.0, 0.0, 0.0, -10.0);
        e.iac_last_rpm = 700.0;
        e.idle_control(dt, &Controls::default());
        assert_relative_eq!(e.iac_rate, 133.333, max_relative = 1e-5);
    }

    #[test]
    fn the_idle_integral_holds_while_falling_from_above_and_saturates() {
        // 100 rpm above the 800 target, falling at 400 rpm/s: within the 1 s look-ahead it gets
        // there (900 − 400 = 500), so it holds and the spark path catches the engine
        let mut e = idling_at(900.0, 0.1, -400.0, -10.0);
        e.idle_control(1e-3, &Controls::default());
        assert_eq!(e.iac_integral, 0.1);
        // just fast enough: 900 − 100.2 = 799.8 within the second, so it holds (the rate
        // filter takes 100.9 to 100.2 in this 1 ms step)
        let mut e = idling_at(900.0, 0.1, -100.9, -10.0);
        e.idle_control(1e-3, &Controls::default());
        assert_eq!(e.iac_integral, 0.1);
        // drifting down at 50 rpm/s it would still be at 850: it closes
        let mut e = idling_at(900.0, 0.1, -50.0, -10.0);
        e.idle_control(1e-3, &Controls::default());
        assert!(e.iac_integral < 0.1);
        // above target and steady: it closes
        let mut e = idling_at(900.0, 0.1, 0.0, -10.0);
        e.idle_control(1e-3, &Controls::default());
        assert!(e.iac_integral < 0.1);
        // the bypass stops at 3 % of the bore: 0.03 − 0.0055 added
        let mut e = idling_at(330.0, 5.0, 0.0, -10.0);
        e.idle_control(1e-3, &Controls::default());
        assert_relative_eq!(e.iac, 0.03 - 0.0055, max_relative = 1e-9);
        // and closes no further than its floor below the base bypass
        let mut e = idling_at(1400.0, -5.0, 0.0, -10.0);
        e.idle_control(1e-3, &Controls::default());
        assert_relative_eq!(e.iac, IAC_MIN * 0.0055, max_relative = 1e-9);
    }

    #[test]
    fn the_cut_offs_switch_with_their_hysteresis() {
        // Inline-4: idle 800, cut-off 1500 → reactivation at min(800 + 300, 1500 − 100) = 1100;
        // redline 7000 → the limiter resumes at 6800.
        let at = |e: &mut Engine, rpm: f64, throttle: f64| {
            e.omega = rpm_to_rad_s(rpm);
            e.fuel_cutoffs(throttle);
            (e.overrun_cut, e.limiter_cut)
        };
        let mut e = Engine::new(EngineDef::inline4(), 800.0, 1);
        assert_eq!(at(&mut e, 1200.0, 0.0), (false, false), "below the cut-off");
        assert_eq!(at(&mut e, 1600.0, 0.02), (false, false), "pedal pressed");
        assert_eq!(at(&mut e, 1600.0, 0.0), (true, false));
        assert_eq!(at(&mut e, 1200.0, 0.0), (true, false), "held down to 1100");
        assert_eq!(at(&mut e, 1090.0, 0.0), (false, false));
        assert_eq!(at(&mut e, 1200.0, 0.0), (false, false), "stays fuelled");
        assert_eq!(at(&mut e, 7000.0, 1.0), (false, true));
        assert_eq!(at(&mut e, 6900.0, 1.0), (false, true), "held down to 6800");
        assert_eq!(at(&mut e, 6790.0, 1.0), (false, false));
        assert_eq!(at(&mut e, 6900.0, 1.0), (false, false), "stays fuelled");
        // Single: idle 1200, cut-off 1500 → min(1500, 1400) = 1400
        let mut e = Engine::new(EngineDef::single(), 1200.0, 1);
        assert_eq!(at(&mut e, 1600.0, 0.0), (true, false));
        assert_eq!(at(&mut e, 1450.0, 0.0), (true, false));
        assert_eq!(at(&mut e, 1390.0, 0.0), (false, false));
        // the LFA shuts its fuel off at its published shutoff speed, over its red zone
        // (Okamoto et al., SAE 2011-01-2024, Table 1: red zone 9000 rpm, shutoff 9500 rpm)
        let mut e = Engine::new(EngineDef::lfa_v10(), 9000.0, 1);
        assert_eq!(
            at(&mut e, 9300.0, 1.0),
            (false, false),
            "in the red zone, fuelled"
        );
        assert_eq!(at(&mut e, 9500.0, 1.0), (false, true));
    }

    #[test]
    fn the_idle_loop_acts_only_on_a_released_pedal_and_a_running_engine() {
        let acts_cut = |rpm: f64, c: Controls, cut: bool| {
            let mut e = idling_at(rpm, 0.0, 0.0, -10.0);
            e.overrun_cut = cut;
            e.idle_control(1e-3, &c);
            e.iac_integral != 0.0
        };
        let acts = |rpm: f64, c: Controls| acts_cut(rpm, c, false);
        let idle = Controls::default();
        // 800 rpm target: above 0.4 · 800 = 320 rpm it runs on its own, at any speed while
        // fuelled; it rests while the overrun cut-off holds
        assert!(acts(321.0, idle));
        assert!(!acts(300.0, idle), "cranking");
        assert!(acts(1501.0, idle));
        assert!(!acts_cut(1501.0, idle, true), "overrun");
        assert!(acts(
            700.0,
            Controls {
                throttle: 0.01,
                ..idle
            }
        ));
        assert!(
            !acts(
                700.0,
                Controls {
                    throttle: 0.02,
                    ..idle
                }
            ),
            "pedal pressed"
        );
        assert!(
            !acts(
                700.0,
                Controls {
                    ignition: false,
                    ..idle
                }
            ),
            "ignition off"
        );
        // inactive, the spark trim returns towards 0 (slewed)
        let mut e = idling_at(700.0, 0.0, 0.0, -10.0);
        e.idle_control(
            1e-3,
            &Controls {
                throttle: 0.5,
                ..idle
            },
        );
        assert!(e.idle_spark_deg > -10.0);
    }

    /// The user's journey on one engine: crank on the starter, let it idle, floor it for 0.3 s,
    /// let go. The ECU's idle control must hold `idle_rpm`, and overrun fuel cut, the dashpot
    /// and the idle control must bring it back from the blip. The single used to stall at idle,
    /// the big engines on the way down.
    #[test]
    fn the_cheap_pipe_scheme_runs_the_same_engine() {
        // the LFA's 1D intake stepped with MUSCL-RK2: the same engine, finite and close in
        // level, but not the same numbers (the fidelity reaches the pipes)
        let run = |f: Fidelity| {
            let mut e = Engine::with_fidelity(EngineDef::lfa_v10(), 6000.0, 1, f);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(6000.0),
                ..Controls::default()
            };
            (0..(0.2 / DT) as usize)
                .map(|_| e.step(DT, &c))
                .collect::<Vec<f64>>()
        };
        let weno = run(Fidelity::default());
        let muscl = run(Fidelity {
            pipe_scheme: crate::fv::Scheme::MusclRk2,
            ..Fidelity::default()
        });
        assert!(muscl.iter().all(|x| x.is_finite()));
        let rms = |x: &[f64]| (x.iter().map(|v| v * v).sum::<f64>() / x.len() as f64).sqrt();
        assert!((rms(&muscl) / rms(&weno) - 1.0).abs() < 0.2);
        assert!(weno.iter().zip(&muscl).any(|(a, b)| a != b));
    }

    fn starts_idles_and_survives_a_blip(d: EngineDef) {
        let target = d.idle_rpm;
        let mut e = Engine::new(d.clone(), 0.0, 1);
        let crank = Controls {
            starter: true,
            ..Controls::default()
        };
        run(&mut e, 1.0, &crank);
        // after the start flare the ECU brings the idle down over ~10 s, as a car does
        run(&mut e, 11.0, &Controls::default());
        let idle: Vec<f64> = (0..(2.0 / DT) as usize)
            .map(|_| {
                e.step(DT, &Controls::default());
                e.rpm()
            })
            .collect();
        let mean = idle.iter().sum::<f64>() / idle.len() as f64;
        let low = idle.iter().copied().fold(f64::INFINITY, f64::min);
        assert!(
            (mean / target - 1.0).abs() < 0.08,
            "{}: idle {mean} vs {target}",
            d.name
        );
        // a lumpy idle swings; a stall is 0
        assert!(low > 0.55 * target, "{}: idle dipped to {low}", d.name);
        let blip = Controls {
            throttle: 1.0,
            ..Controls::default()
        };
        run(&mut e, 0.3, &blip);
        assert!(
            e.rpm() > 1.3 * target,
            "{}: blip only to {}",
            d.name,
            e.rpm()
        );
        let mut low = f64::INFINITY;
        for _ in 0..(4.0 / DT) as usize {
            e.step(DT, &Controls::default());
            low = low.min(e.rpm());
        }
        assert!(
            low > 0.3 * target,
            "{}: fell to {low} after the blip",
            d.name
        );
        assert!(
            (e.rpm() / target - 1.0).abs() < 0.25,
            "{}: back at {} vs {target}",
            d.name,
            e.rpm()
        );
    }

    /// Warm idle, then the pedal floored in neutral until `rpm`, then released: the time to
    /// get there, and the speed trace for `after` seconds once released.
    fn rev_and_release(d: EngineDef, rpm: f64, after: f64) -> (f64, Vec<f64>) {
        let mut e = Engine::new(d.clone(), d.idle_rpm, 1);
        run(&mut e, 4.0, &Controls::default());
        let wot = Controls {
            throttle: 1.0,
            ..Controls::default()
        };
        let mut t = 0.0;
        while e.rpm() < rpm && t < 3.0 {
            e.step(DT, &wot);
            t += DT;
        }
        let trace = (0..(after / DT) as usize)
            .map(|_| {
                e.step(DT, &Controls::default());
                e.rpm()
            })
            .collect();
        (t, trace)
    }

    #[test]
    fn the_lfa_snaps_from_idle_to_9000_in_six_tenths() {
        // Measured by the LFA's chief engineer (H. Tanahashi, quoted by evo and Road & Track,
        // 2009): unloaded, a stab of the pedal takes the V10 from idle to 9000 rpm in 0.6 s.
        let (t, _) = rev_and_release(EngineDef::lfa_v10(), 8990.0, 0.0);
        assert!((0.5..0.7).contains(&t), "idle to 9000 in {t:.3} s");
    }

    /// Crank degrees both valves stand open around top centre: exhaust closing past intake
    /// opening (negative: a gap between them).
    fn overlap_deg(e: &Engine) -> f64 {
        let (i, x) = e.valves();
        crate::units::wrap(x.open_deg + x.duration_deg - i.open_deg + 360.0, 720.0) - 360.0
    }

    /// A warm engine's exhaust ports: where the wall model settles after minutes of running.
    /// It relaxes towards the port gas (60 s) and loses nothing outside, so it settles where
    /// the gas no longer warms it: at the mean temperature of the gas the valve sends out,
    /// weighted by its flow (h/c_p of the enthalpy over the mass, over a second of running).
    fn warm_exhaust_walls(e: &mut Engine, c: &Controls) {
        for _ in 0..2 {
            let n = (1.0 / DT) as usize;
            let (mut m, mut h) = (vec![0.0; e.cyl.len()], vec![0.0; e.cyl.len()]);
            for _ in 0..n {
                e.step(DT, c);
                for ((m, h), cs) in m.iter_mut().zip(h.iter_mut()).zip(&e.cyl) {
                    *m += cs.port_outflow.max(0.0);
                    *h += cs.port_enthalpy_flow.max(0.0);
                }
            }
            for ((cs, m), h) in e.cyl.iter_mut().zip(m).zip(h) {
                if m > 0.0 {
                    cs.wall_t = h / m / crate::gas::CP;
                    cs.port_t = cs.wall_t;
                }
            }
        }
        run(e, 1.0, c);
    }

    #[test]
    fn the_lfa_closes_its_overlap_at_idle_and_opens_it_under_load() {
        // Dual VVT-i (Toyota, 1LR-GUE): at idle the intake cam sits retarded and the exhaust
        // advanced, so the valves barely overlap (Toyota 1UR-FE, the same system's published
        // ranges: intake opening 18° ATDC to 22° BTDC, exhaust closing 8° BTDC to 24° ATDC);
        // floored, the high-output timing (43° of overlap, see the preset).
        let d = EngineDef::lfa_v10();
        let mut e = Engine::new(d.clone(), d.idle_rpm, 1);
        run(&mut e, 4.0, &Controls::default());
        warm_exhaust_walls(&mut e, &Controls::default());
        assert!(overlap_deg(&e) < 0.0, "idle overlap {}", overlap_deg(&e));
        // the idle's charge: diluted as a warm idle's (Heywood Fig. 6-21: ≈ 20–30 % at 0.3
        // bar; §4.2: "some 30 % at idle"), on a warm exhaust: with the ports still at a cold
        // start's 320 K, their gas drawn back as the valve closed left a 494 K residual and
        // 33.9 % (read as an open item from 2026-11-06 to 2026-11-20); warm (walls 816 K),
        // 25.9 %
        let dil = e.cyl.iter().map(dilution_of).sum::<f64>() / e.cyl.len() as f64;
        assert!((0.20..=0.30).contains(&dil), "idle dilution {dil}");
        let wot = Controls {
            throttle: 1.0,
            hold_rpm: Some(3000.0),
            ..Controls::default()
        };
        run(&mut e, 3.0, &wot);
        // 43° between the sin² windows the timing was drawn on; between the LFA's sin¹ flanks'
        // windows (each 0.0753 of its old length shorter at each end, see the preset)
        // 43 − 0.0753 · (270 + 246) = 4.1°, the overlap above a tenth of the lift kept as it was
        assert!(
            (overlap_deg(&e) - 4.1).abs() < 0.5,
            "WOT overlap {}",
            overlap_deg(&e)
        );
    }

    /// Overrun fuel cut until injection reactivates near idle, then the idle control takes
    /// over (Bosch, Gasoline Engine Management): back at idle within a few seconds and staying
    /// there, not hung at the cut-off speed. One test per engine, so they run side by side.
    fn settles_at_its_idle_when_released(d: EngineDef) {
        let target = d.idle_rpm;
        // 10 s: with friction by components (half the old whole-engine fit, which held
        // pumping twice) the single's heavy estimated flywheel (0.12 kg·m²) coasts down slower
        let (_, trace) = rev_and_release(d.clone(), 0.8 * d.redline_rpm, 10.0);
        let tail = &trace[(8.0 / DT) as usize..];
        let mean = tail.iter().sum::<f64>() / tail.len() as f64;
        let low = tail.iter().copied().fold(f64::INFINITY, f64::min);
        assert!(
            (mean / target - 1.0).abs() < 0.1,
            "{}: settled at {mean:.0} vs {target}; trace {:?}",
            d.name,
            trace
                .iter()
                .step_by((0.25 / DT) as usize)
                .map(|r| *r as i64)
                .collect::<Vec<_>>()
        );
        assert!(low > 0.6 * target, "{}: dipped to {low:.0}", d.name);
    }

    #[test]
    fn released_from_high_revs_the_single_settles_at_its_idle() {
        settles_at_its_idle_when_released(EngineDef::single());
    }

    #[test]
    fn released_from_high_revs_the_inline4_settles_at_its_idle() {
        settles_at_its_idle_when_released(EngineDef::inline4());
    }

    #[test]
    fn released_from_high_revs_the_lfa_settles_at_its_idle() {
        settles_at_its_idle_when_released(EngineDef::lfa_v10());
    }

    #[test]
    fn released_from_high_revs_the_flatplane_settles_at_its_idle() {
        settles_at_its_idle_when_released(EngineDef::flatplane_v8());
    }

    #[test]
    fn released_from_high_revs_the_crossplane_settles_at_its_idle() {
        settles_at_its_idle_when_released(EngineDef::crossplane_v8());
    }

    #[test]
    fn the_rev_limiter_bounces_off_the_redline() {
        // A fuel cut-off limiter with hysteresis (Bosch, Gasoline Engine Management, "engine
        // speed limitation"): injection stops at the redline and resumes some way below, so a
        // floored engine in neutral bounces in a rhythm a few times a second.
        let d = EngineDef::inline4();
        let red = d.redline_rpm;
        let mut e = Engine::new(d, 3000.0, 1);
        let wot = Controls {
            throttle: 1.0,
            ..Controls::default()
        };
        run(&mut e, 1.5, &wot);
        let trace: Vec<f64> = (0..(1.0 / DT) as usize)
            .map(|_| {
                e.step(DT, &wot);
                e.rpm()
            })
            .collect();
        let hi = trace.iter().copied().fold(0.0, f64::max);
        let lo = trace.iter().copied().fold(f64::INFINITY, f64::min);
        assert!(hi < red + 150.0, "overshoot to {hi:.0}");
        assert!(lo < red - 100.0, "no bounce: down to {lo:.0} only");
        // bounces: crossings of the middle of the band, upwards
        let mid = 0.5 * (hi + lo);
        let ups = trace
            .windows(2)
            .filter(|w| w[0] < mid && w[1] >= mid)
            .count();
        assert!((2..=30).contains(&ups), "{ups} bounces in a second");
    }

    #[test]
    fn overrun_pulls_the_manifold_to_a_deep_vacuum() {
        // Closed throttle at speed: the engine pumps the manifold down to ~0.2–0.3 bar
        // (Heywood, ICE Fundamentals, §7.6.1 and Fig. 7-19, part-load intake vacuum); the idle
        // air alone cannot feed 5000 rpm.
        let mut e = Engine::new(EngineDef::inline4(), 5000.0, 1);
        let c = Controls {
            hold_rpm: Some(5000.0),
            ..Controls::default()
        };
        run(&mut e, 3.0, &c);
        let p = e.plenum_pressure_pa();
        assert!(p < 0.35e5, "manifold at {:.2} bar on overrun", p / 1e5);
    }

    #[test]
    fn every_preset_comes_in_its_own_vehicle() {
        use crate::drivetrain::VehicleDef;
        assert_eq!(EngineDef::single().vehicle, VehicleDef::single());
        assert_eq!(EngineDef::inline4().vehicle, VehicleDef::inline4());
        assert_eq!(EngineDef::lfa_v10().vehicle, VehicleDef::lfa_v10());
        assert_eq!(
            EngineDef::flatplane_v8().vehicle,
            VehicleDef::flatplane_v8()
        );
        assert_eq!(
            EngineDef::crossplane_v8().vehicle,
            VehicleDef::crossplane_v8()
        );
    }

    #[test]
    fn the_single_starts_idles_and_survives_a_blip() {
        starts_idles_and_survives_a_blip(EngineDef::single());
    }

    #[test]
    fn the_inline4_starts_idles_and_survives_a_blip() {
        starts_idles_and_survives_a_blip(EngineDef::inline4());
    }

    #[test]
    fn the_ej25_starts_idles_and_survives_a_blip() {
        // found 2026-11-05: on the starter it stalled to 0 rpm; started turning it idles
        starts_idles_and_survives_a_blip(EngineDef::subaru_ej25());
    }

    #[test]
    fn the_lfa_starts_idles_and_survives_a_blip() {
        starts_idles_and_survives_a_blip(EngineDef::lfa_v10());
    }

    #[test]
    fn the_flatplane_starts_idles_and_survives_a_blip() {
        starts_idles_and_survives_a_blip(EngineDef::flatplane_v8());
    }

    #[test]
    fn the_crossplane_starts_idles_and_survives_a_blip() {
        starts_idles_and_survives_a_blip(EngineDef::crossplane_v8());
    }

    #[test]
    fn idles_stably_without_nan() {
        let mut e = Engine::new(EngineDef::single(), 900.0, 1);
        let audio = run(&mut e, 3.0, &Controls::default());
        assert!(audio.iter().all(|x| x.is_finite()));
        let rpm = e.rpm();
        assert!((400.0..2000.0).contains(&rpm), "idle rpm {rpm}");
    }

    #[test]
    fn throttle_revs_it_up() {
        let mut e = Engine::new(EngineDef::single(), 900.0, 1);
        run(&mut e, 1.5, &Controls::default());
        let idle = e.rpm();
        run(
            &mut e,
            1.0,
            &Controls {
                throttle: 1.0,
                ..Controls::default()
            },
        );
        assert!(e.rpm() > idle + 1000.0, "idle {idle} → {}", e.rpm());
    }

    #[test]
    fn ignition_off_stalls() {
        let mut e = Engine::new(EngineDef::single(), 1500.0, 1);
        run(
            &mut e,
            5.0,
            &Controls {
                ignition: false,
                ..Controls::default()
            },
        );
        assert!(e.rpm() < 100.0, "rpm {}", e.rpm());
    }

    #[test]
    fn starter_cranks_from_rest() {
        let mut e = Engine::new(EngineDef::single(), 0.0, 1);
        run(
            &mut e,
            1.0,
            &Controls {
                starter: true,
                ignition: false,
                ..Controls::default()
            },
        );
        assert!(e.rpm() > 100.0, "cranking rpm {}", e.rpm());
    }

    #[test]
    fn motored_compression_pressure_is_plausible() {
        // Ideal adiabatic from 1 bar: 10^1.4 = 25 bar. Late IVC, heat loss and flow lower it.
        let mut e = Engine::new(EngineDef::single(), 1000.0, 1);
        let c = Controls {
            throttle: 1.0,
            ignition: false,
            hold_rpm: Some(1000.0),
            ..Controls::default()
        };
        run(&mut e, 0.5, &c);
        let mut peak: f64 = 0.0;
        for _ in 0..(0.2 / DT) as usize {
            e.step(DT, &c);
            peak = peak.max(e.cylinder(0).pressure_pa);
        }
        assert!((8e5..26e5).contains(&peak), "peak {peak}");
    }

    #[test]
    fn wot_torque_is_in_range_for_a_500cc_single() {
        // Real 500 cc singles make ~35–50 N·m; accept a wide band for a 0D model.
        let mut e = Engine::new(EngineDef::single(), 3000.0, 1);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(3000.0),
            ..Controls::default()
        };
        run(&mut e, 1.5, &c);
        let t = e.torque_nm();
        assert!((15.0..80.0).contains(&t), "torque {t}");
    }

    #[test]
    fn an_injection_cut_reaches_each_cylinder_a_cycle_later() {
        // Port injection puts a charge's fuel on the closed valve during the exhaust stroke
        // before its intake (sequential injection, from exhaust opening, done before the intake
        // valve opens: Bosch, *Automotive Handbook*, "manifold injection, injection timing"):
        // a cut-off stops the injections still to come, and every cylinder whose injection
        // has started burns once more: from exhaust opening (≈ 140°) to the spark (≈ 700°)
        // is 560° of the 720° cycle, 3.1 of the four.
        // Through an inline four at 4000 rpm the fuel cut-off's pulses thus stop one by one over
        // a cycle, not within the quarter cycle between intake closing and the spark (measured
        // 2026-10-30: the LFA's limiter and overrun cut-offs silenced all ten within 3 ms at
        // 9000 rpm, and their tail's mean flow collapsing that fast was heard as a thump at
        // every gear change).
        let mut e = Engine::new(EngineDef::inline4(), 4000.0, 1);
        let on = Controls {
            throttle: 1.0,
            hold_rpm: Some(4000.0),
            ..Controls::default()
        };
        run(&mut e, 0.5, &on);
        let off = Controls {
            throttle: 0.0,
            ..on
        };
        // 4000 rpm: a cycle is 0.03 s
        let before = e.combustions();
        run(&mut e, 0.03, &off);
        let first = e.combustions() - before;
        run(&mut e, 0.03, &off);
        let second = e.combustions() - before - first;
        assert!(
            first >= 3,
            "{first} of 4 charges already injected burnt in the cycle after the cut"
        );
        assert_eq!(second, 0, "the cycle after that is fuelless");
    }

    #[test]
    fn fires_once_per_two_revolutions_per_cylinder() {
        let mut e = Engine::new(EngineDef::inline4(), 2000.0, 1);
        let c = Controls {
            throttle: 0.3,
            hold_rpm: Some(2000.0),
            ..Controls::default()
        };
        let before = e.combustions();
        run(&mut e, 1.2, &c);
        // 2000 rpm → 1000 cycles/min → 16.67 cycles/s × 4 cylinders × 1.2 s = 80
        let n = e.combustions() - before;
        assert!((78..=82).contains(&n), "combustions {n}");
    }

    #[test]
    fn extra_inertia_slows_the_crank_response() {
        // From rest with the starter on and no fuel: one step gives ω = (T_gas + T_starter)·dt/J.
        // Both engines see the same torque, so doubling J (extra = flywheel inertia) halves ω.
        let run_one = |extra: f64| {
            let mut e = Engine::new(EngineDef::single(), 0.0, 1);
            let c = Controls {
                ignition: false,
                starter: true,
                extra_inertia_kgm2: extra,
                ..Controls::default()
            };
            e.step(DT, &c);
            e.rpm()
        };
        let (base, doubled) = (
            run_one(0.0),
            run_one(EngineDef::single().flywheel_inertia_kgm2),
        );
        assert!(base > 0.0);
        assert_relative_eq!(doubled, base / 2.0, max_relative = 1e-9);
    }

    #[test]
    fn deterministic_for_a_seed() {
        let mut a = Engine::new(EngineDef::single(), 900.0, 7);
        let mut b = Engine::new(EngineDef::single(), 900.0, 7);
        let c = Controls {
            throttle: 0.4,
            ..Controls::default()
        };
        assert_eq!(run(&mut a, 0.3, &c), run(&mut b, 0.3, &c));
    }

    #[test]
    fn rev_limiter_holds_redline() {
        let mut d = EngineDef::single();
        d.redline_rpm = 4000.0;
        let mut e = Engine::new(d, 3000.0, 1);
        run(
            &mut e,
            3.0,
            &Controls {
                throttle: 1.0,
                ..Controls::default()
            },
        );
        assert!(e.rpm() < 4400.0, "rpm {}", e.rpm());
    }

    #[test]
    fn combustion_peaks_after_tdc_and_is_visible() {
        // Regression: the burn used to wrap to "finished" one step after the spark and
        // release all heat at once (≈127 bar at TDC). A spark-ignition peak sits
        // ~5–25° after TDC at 40–90 bar at WOT (Heywood, ch. 9).
        let mut e = Engine::new(EngineDef::single(), 3000.0, 1);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(3000.0),
            ..Controls::default()
        };
        run(&mut e, 0.5, &c);
        let (mut peak, mut peak_deg, mut saw_burning) = (0.0f64, 0.0, false);
        for _ in 0..(0.04 / DT) as usize {
            e.step(DT, &c);
            let v = e.cylinder(0);
            saw_burning |= v.burning;
            if v.pressure_pa > peak {
                peak = v.pressure_pa;
                peak_deg = v.cycle_deg;
            }
        }
        assert!(saw_burning, "burn never visible");
        assert!((3.0..30.0).contains(&peak_deg), "peak at {peak_deg}°");
        assert!((30e5..95e5).contains(&peak), "peak {peak}");
    }

    #[test]
    fn crossed_detects_angles_including_wrap() {
        assert!(crossed(10.0, 20.0, 15.0));
        assert!(crossed(10.0, 20.0, 20.0));
        assert!(!crossed(10.0, 20.0, 10.0));
        assert!(!crossed(10.0, 20.0, 25.0));
        assert!(crossed(715.0, 3.0, 0.0));
        assert!(crossed(715.0, 3.0, 718.0));
        assert!(!crossed(715.0, 3.0, 5.0));
        assert!(!crossed(10.0, 10.0, 10.0));
    }

    #[test]
    fn friction_is_the_component_model_at_the_manifold_pressure() {
        // K20A at 8000 rpm, manifold at 1 atm: 2.144 bar by hand (friction::tests); its
        // 86² · π/4 · 86 · 4 = 1.99825e-3 m³ gives T = 2.144e5 · 1.99825e-3 / 4π = 34.10 N·m
        let e = Engine::new(EngineDef::honda_k20a(), 8000.0, 1);
        assert_relative_eq!(e.plenum_pressure_pa(), ATM_PA, max_relative = 1e-9);
        assert_relative_eq!(e.friction_torque(), 34.10, max_relative = 2e-3);
        // the old whole-engine fit gave 5.37 bar there: 85.4 N·m
        assert_eq!(
            Engine::new(EngineDef::single(), 0.0, 1).friction_torque(),
            0.0
        );
    }

    #[test]
    fn the_cycle_converts_fuel_like_a_real_engine_at_full_load() {
        // Net indicated fuel conversion efficiency at WOT: the fuel–air cycle's ≈ 47 % at
        // 11.5:1 (thermo::tests) less heat loss, finite burn and gas exchange — real engines
        // reach ≈ 0.8 of it, 35–40 % (Heywood, ICE Fundamentals, 2nd ed., ch. 5). With cold-air
        // properties (γ = 1.4) the model made 45 %. The cycle alone: fixed cams, so no fresh air
        // blows through the overlap (see `vtec_overlap_blows_some_fresh_air_through`).
        let mut d = EngineDef::honda_k20a();
        (d.vtec, d.intake_phaser, d.exhaust_phaser) = (None, None, None);
        let rpm = 6500.0;
        let mut e = Engine::new(d.clone(), rpm, 1);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(rpm),
            ..Controls::default()
        };
        run(&mut e, 1.5, &c);
        let (m0, f0, inj0) = (
            e.inducted_kg(),
            e.fuel_energy_j,
            e.fuel_ledger.into_cylinders,
        );
        let n = (0.5 / DT) as usize;
        let mut work = 0.0;
        for _ in 0..n {
            e.step(DT, &c);
            work += (e.torque_nm() + e.friction_torque()) * rpm_to_rad_s(rpm) * DT;
        }
        let fuel = (e.inducted_kg() - m0) / (1.0 + AFR_STOICH) * LHV_GASOLINE;
        let eta = work / fuel;
        assert!(
            (0.33..0.41).contains(&eta),
            "net indicated efficiency {eta:.3}"
        );
        // and what burnt is what was injected (the ledger agrees with the fuel)
        let injected = (e.fuel_ledger.into_cylinders - inj0) * LHV_GASOLINE;
        assert!(((e.fuel_energy_j - f0) / (injected * COMBUSTION_EFFICIENCY) - 1.0).abs() < 0.05);
    }

    #[test]
    fn vtec_overlap_blows_some_fresh_air_through() {
        // On its VTEC lobe the K20A's valves overlap widely at speed: part of the air drawn in
        // passes straight to the exhaust (scavenging), so the fuel the ECU meters on the trapped
        // charge falls under the inducted air's stoichiometric share. That share sits at
        // 14.7/15.7 = 0.936 with no overlap at all (the ECU meters the fresh charge as mixture,
        // the throttle counts air; 0.944 with the exhaust closed 40° early, its recompression
        // keeping a little more): what the overlap blows through is the fall from there. The VTEC lobe (opening 18° earlier, 36° longer) blows
        // through more than the low lobe at 6500 rpm, cams unphased (2026-11-20: 1.3 % against
        // 1.0 %; the VTC's 10° at 6500, a torque optimum, sends some of it back as reversion);
        // with the VTC its share stays a scavenging engine's.
        let share = |vtec: bool, vtc: bool, overlap: bool| {
            let mut d = EngineDef::honda_k20a();
            if !vtec {
                d.vtec = None;
            }
            if !vtc {
                (d.intake_phaser, d.exhaust_phaser) = (None, None);
            }
            if !overlap {
                d.exhaust_valve.duration_deg -= 40.0;
            }
            let mut e = Engine::new(d, 6500.0, 1);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(6500.0),
                ..Controls::default()
            };
            run(&mut e, 1.5, &c);
            let (m0, inj0) = (e.inducted_kg(), e.fuel_ledger.into_cylinders);
            run(&mut e, 0.5, &c);
            (e.fuel_ledger.into_cylinders - inj0) * AFR_STOICH / (e.inducted_kg() - m0)
        };
        let closed = share(false, false, false);
        assert!(
            (closed - AFR_STOICH / (1.0 + AFR_STOICH)).abs() < 0.01,
            "no overlap {closed}"
        );
        let blown = |vtec: bool| share(vtec, false, false) - share(vtec, false, true);
        let (high, low) = (blown(true), blown(false));
        assert!(low > 0.0 && high > low, "VTEC lobe {high}, low lobe {low}");
        let with = share(true, true, true);
        assert!(with < 0.97 && with > 0.85, "with VTEC/VTC {with}");
    }

    #[test]
    #[ignore]
    fn probe_lfa_overrun() {
        for (name, th) in [("WOT", 1.0), ("closed", 0.0)] {
            let d = EngineDef::lfa_v10();
            let mut e = Engine::new(d, 6800.0, 1);
            let c = Controls {
                throttle: th,
                hold_rpm: Some(6800.0),
                ..Controls::default()
            };
            run(&mut e, 1.5, &c);
            let (r0, m0) = (e.exhaust_reversion_kg(), e.inducted_kg());
            let (mut p, mut pmin, mut x2) = (0.0, f64::MAX, 0.0);
            let n = (0.5 / DT) as usize;
            for _ in 0..n {
                let x = e.step(DT, &c);
                x2 += x * x / n as f64;
                let pc = e.cyl[0].gas.pressure();
                pmin = pmin.min(pc);
                p += e.plenum_pressure_pa() / n as f64;
            }
            eprintln!(
                "{name:7}: MAP {:.1} kPa, cyl min {:.1} kPa, reversion {:.3e} kg/s, inducted {:.3e} kg/s, out rms {:.3} Pa",
                p / 1e3,
                pmin / 1e3,
                (e.exhaust_reversion_kg() - r0) / 0.5,
                (e.inducted_kg() - m0) / 0.5,
                x2.sqrt()
            );
        }
    }

    #[test]
    fn gas_coming_in_mixes_its_composition_by_mass() {
        // a cylinder holding 1 kg, half of it products and all its fresh part fuelled, takes
        // 0.6 kg of products-free gas that is ⅓ fuelled: burned (0.5·1 + 0)/(1.6) = 0.3125;
        // fresh 0.5 kg (fuelled 1) + 0.6 kg (fuelled ⅓): fuelled (0.5 + 0.2)/1.1 = 0.636 36
        // (hand); the mass and the energy carried add
        let mut e = Engine::new(EngineDef::inline4(), 1000.0, 1);
        let cs = &mut e.cyl[0];
        cs.gas.mass_kg = 1.0;
        cs.u_j = 5.0e5;
        cs.comp = Composition {
            burned: 0.5,
            fuelled: 1.0,
        };
        let c_in = Composition {
            burned: 0.0,
            fuelled: 1.0 / 3.0,
        };
        cylinder_in(cs, 0.6, 3.0e5, c_in);
        assert_relative_eq!(cs.comp.burned, 0.3125, max_relative = 1e-12);
        assert_relative_eq!(cs.comp.fuelled, 0.7 / 1.1, max_relative = 1e-12);
        assert_relative_eq!(cs.gas.mass_kg, 1.6, max_relative = 1e-12);
        assert_relative_eq!(cs.u_j, 5.0e5 + 0.6 * 3.0e5, max_relative = 1e-12);
        assert!(cs.mix_stale);
        // burned gas coming in counts: 1.6 kg at 0.3125 take 0.4 kg at 0.75 burned →
        // (0.5 + 0.3)/2.0 = 0.4
        cylinder_in(
            cs,
            0.4,
            3.0e5,
            Composition {
                burned: 0.75,
                fuelled: 0.0,
            },
        );
        assert_relative_eq!(cs.comp.burned, 0.4, max_relative = 1e-12);
        // a cylinder of products alone (no fresh part) takes fresh charge: its fresh part is
        // that charge's, fuelled 0.8
        cs.comp = Composition {
            burned: 1.0,
            fuelled: 0.0,
        };
        cylinder_in(
            cs,
            0.1,
            3.0e5,
            Composition {
                burned: 0.0,
                fuelled: 0.8,
            },
        );
        assert_relative_eq!(cs.comp.fuelled, 0.8, max_relative = 1e-12);
    }

    #[test]
    fn gas_flowing_in_brings_its_own_mixtures_enthalpy() {
        // 10 g of half-products, fuelled charge at 800 K (c_p,air·T = 803 600 J/kg in the flow
        // code's convention) enter: the cylinder gains 10 g × h of that mixture at 800 K
        let mut e = Engine::new(EngineDef::inline4(), 1000.0, 1);
        let th = e.thermo;
        let cs = &mut e.cyl[0];
        let c_in = Composition {
            burned: 0.5,
            fuelled: 1.0,
        };
        let u0 = cs.u_j;
        let f = Flow {
            dm: -0.01,
            h: crate::gas::CP * 800.0,
        };
        cylinder_flow(cs, &th, f, c_in);
        assert_relative_eq!(
            cs.u_j - u0,
            0.01 * th.mixture(c_in).h(800.0),
            max_relative = 1e-12
        );
    }

    #[test]
    fn friction_fades_out_at_standstill() {
        // T = FMEP·Vd/4π·tanh(ω/5): at 20 rpm, ω = 2.0944 rad/s and tanh(0.41888) = 0.39599
        let d = EngineDef::inline4();
        let e = Engine::new(d.clone(), 20.0, 1);
        let at = d.friction.at_speed(&d.friction_engine(), 20.0);
        let full = at.fmep(e.plenum_pressure_pa()) * d.displacement_m3() / (4.0 * PI);
        assert_relative_eq!(e.friction_torque() / full, 0.39599, max_relative = 1e-4);
    }

    #[test]
    fn the_primary_holds_products_under_power_and_air_after_a_fuel_cut() {
        let mut e = Engine::new(EngineDef::inline4(), 4400.0, 1);
        let wot = Controls {
            throttle: 1.0,
            hold_rpm: Some(4400.0),
            ..Controls::default()
        };
        run(&mut e, 0.5, &wot);
        assert!(e.cyl[0].port_xb > 0.9, "under power {}", e.cyl[0].port_xb);
        let cut = Controls {
            hold_rpm: Some(4400.0),
            ..Controls::default()
        };
        run(&mut e, 0.5, &cut);
        assert!(e.cyl[0].port_xb < 0.1, "after the cut {}", e.cyl[0].port_xb);
    }

    #[test]
    fn a_flame_turns_the_fresh_charge_into_products_as_it_burns() {
        // with the valves shut, the burned share is the residual plus the fresh share times
        // what the flame has released: x_b = (1 − f) + f·x
        let mut e = Engine::new(EngineDef::inline4(), 3000.0, 1);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(3000.0),
            ..Controls::default()
        };
        run(&mut e, 0.3, &c);
        let mut checked = 0;
        for _ in 0..(0.1 / DT) as usize {
            e.step(DT, &c);
            let cs = &e.cyl[0];
            if let Some(b) = &cs.burn
                && b.released > 0.05
                && b.released < 0.95
            {
                let want = (1.0 - cs.fresh_share) + cs.fresh_share * b.released;
                assert_relative_eq!(cs.comp.burned, want, max_relative = 1e-9);
                checked += 1;
            }
        }
        assert!(checked > 10, "{checked} burning steps seen");
    }

    #[test]
    fn throttle_area_spans_idle_to_full_bore() {
        let e = Engine::new(single_with_screw(), 900.0, 1);
        // full: 0.8 · π/4 · 0.04² = 1.00531e-3 m²; idle = 0.0015 of that
        assert_relative_eq!(e.throttle_area(1.0), 1.00531e-3, max_relative = 1e-5);
        assert_relative_eq!(
            e.throttle_area(0.0),
            0.0015 * 1.00531e-3,
            max_relative = 1e-5
        );
        // half pedal: 0.0015 + 0.9985 · (1 − cos 45°) = 0.29395
        assert_relative_eq!(
            e.throttle_area(0.5),
            0.29395 * 1.00531e-3,
            max_relative = 1e-4
        );
    }

    #[test]
    fn noise_is_uniform_in_unit_range_and_seeded() {
        let mut e = Engine::new(EngineDef::single(), 900.0, 3);
        let xs: Vec<f64> = (0..20_000).map(|_| e.noise()).collect();
        assert!(xs.iter().all(|x| (-1.0..1.0).contains(x)));
        let mean = xs.iter().sum::<f64>() / xs.len() as f64;
        assert!(mean.abs() < 0.02, "mean {mean}");
        let var = xs.iter().map(|x| x * x).sum::<f64>() / xs.len() as f64;
        assert!((var - 1.0 / 3.0).abs() < 0.01, "var {var}"); // uniform(-1,1): 1/3
        assert!(xs.iter().any(|x| *x < -0.9) && xs.iter().any(|x| *x > 0.9));
        let mut f = Engine::new(EngineDef::single(), 900.0, 3);
        assert_eq!(f.noise(), xs[0]);
    }

    #[test]
    fn retune_keeps_the_engine_running() {
        let mut e = Engine::new(EngineDef::single(), 2000.0, 1);
        let c = Controls {
            throttle: 0.5,
            hold_rpm: Some(2000.0),
            ..Controls::default()
        };
        run(&mut e, 0.3, &c);
        let (n, t) = (e.combustions(), e.torque_nm());
        let mut d = EngineDef::single();
        d.spark_advance_deg = 30.0;
        assert!(e.retune(d.clone()), "same structure retunes in place");
        assert_eq!(e.def().spark_advance_deg, 30.0);
        assert_eq!(e.combustions(), n);
        assert_eq!(e.torque_nm(), t);
        assert!(
            !e.retune(EngineDef::inline4()),
            "different structure needs a rebuild"
        );
    }

    #[test]
    fn accessors_report_running_state() {
        let mut e = Engine::new(EngineDef::single(), 1200.0, 1);
        let c = Controls {
            hold_rpm: Some(1200.0),
            ..Controls::default()
        };
        let before = e.crank_deg();
        e.step(DT, &c);
        // 1200 rpm = 7200 °/s → 7200 · DT degrees per step
        assert_relative_eq!(e.crank_deg() - before, 7200.0 * DT, max_relative = 1e-9);
        run(&mut e, 0.5, &c);
        assert_relative_eq!(
            e.power_w(),
            e.torque_nm() * rpm_to_rad_s(1200.0),
            max_relative = 1e-12
        );
        assert!(e.power_w() != 0.0);
        let p = e.plenum_pressure_pa();
        assert!(
            (0.1e5..0.9e5).contains(&p),
            "closed throttle → manifold vacuum, got {p}"
        );
    }

    #[test]
    fn retune_refuses_any_structural_change() {
        let base = EngineDef::single();
        let mut changes = Vec::new();
        let mut d = base.clone();
        d.geometry.bore_m = 0.09;
        changes.push(d);
        let mut d = base.clone();
        d.plenum_volume_m3 = 2e-3;
        changes.push(d);
        let mut d = base.clone();
        d.exhaust.primary_length_m = 1.2;
        changes.push(d);
        let mut d = base.clone();
        d.exhaust.collectors = vec![vec![1]];
        changes.push(d);
        for d in changes {
            let mut e = Engine::new(base.clone(), 900.0, 1);
            assert!(!e.retune(d), "structural change must rebuild");
        }
    }

    #[test]
    fn the_tuned_k20a_revs_higher_on_a_wilder_vtec_lobe() {
        let (stock, tuned) = (EngineDef::honda_k20a(), EngineDef::honda_k20a_tuned());
        assert!(tuned.redline_rpm >= stock.redline_rpm + 600.0);
        let (s, t) = (
            stock.intake_valve.high.unwrap(),
            tuned.intake_valve.high.unwrap(),
        );
        assert!(t.max_lift_m > s.max_lift_m && t.duration_deg > s.duration_deg);
        // more overlap: the VTEC lobe opens earlier
        assert!(t.open_deg < s.open_deg);
        assert!(tuned.vtec.unwrap().engage_rpm < stock.vtec.unwrap().engage_rpm);
        // the same engine otherwise
        assert_eq!(tuned.geometry.bore_m, stock.geometry.bore_m);
        assert_eq!(
            tuned.exhaust.primary_length_m,
            stock.exhaust.primary_length_m
        );
    }

    #[test]
    fn subaru_ej25_matches_published_specs() {
        // EJ251 (Impreza 2.5 RS, 1999–2005): 99.5 × 79 mm, 2457 cc, flat-four, firing 1-3-2-4
        // with 1 and 3 on one bank, 2 and 4 on the other (Subaru EJ engine, Wikipedia)
        let d = EngineDef::subaru_ej25();
        assert_eq!(d.cylinders, 4);
        assert!((d.displacement_m3() * 1e6 - 2457.0).abs() < 5.0);
        assert_eq!(d.layout.bank_angle_deg, 180.0);
        assert_eq!(d.layout.banks, vec![vec![1, 3], vec![2, 4]]);
        assert_eq!(d.firing_order, vec![1, 3, 2, 4]);
        // unequal-length headers: the front cylinders' primaries shorter than the rear's
        let dev = &d.exhaust.primary_length_deviation_m;
        assert!(
            dev[0] < 0.0 && dev[1] < 0.0 && dev[2] > 0.0 && dev[3] > 0.0,
            "{dev:?}"
        );
    }

    /// Power at cycle orders `ks` of the tails' sound, the EJ25 held at 3000 rpm WOT.
    fn ej25_tail_orders(def: EngineDef, ks: &[f64]) -> Vec<f64> {
        let rpm = 3000.0;
        let mut e = Engine::new(def, rpm, 1);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(rpm),
            ..Controls::default()
        };
        for _ in 0..(1.0 / DT) as usize {
            e.step(DT, &c);
        }
        let n = 30 * (120.0 / rpm / DT).round() as usize;
        let mut x = Vec::with_capacity(n);
        for _ in 0..n {
            e.step(DT, &c);
            x.push(
                e.net
                    .as_ref()
                    .map_or(0.0, |net| net.last_tails().iter().sum()),
            );
        }
        ks.iter()
            .map(|k| {
                let w = 2.0 * std::f64::consts::PI * rpm / 120.0 * k * DT;
                let (re, im) = x.iter().enumerate().fold((0.0, 0.0), |(re, im), (i, s)| {
                    (re + s * (w * i as f64).cos(), im + s * (w * i as f64).sin())
                });
                re * re + im * im
            })
            .collect()
    }

    #[test]
    fn a_merged_exhaust_is_heard_from_its_one_outlet_however_far_apart_its_tails_were() {
        // Two collectors joined in one duct leave through one open end: the tails' spacing,
        // which places separate tail pipes, must not split that one outlet into two sources
        // (0.9 m apart at 30° and 3 m it combed the sound every 1.3 ms, 2026-11-10).
        let heard = |spacing: f64| {
            let mut d = EngineDef::inline4();
            d.exhaust.collectors = vec![vec![1, 4], vec![2, 3]];
            d.exhaust.merge = Some(crate::exhaust::Merge {
                segments: vec![Segment::Pipe {
                    length_m: 0.5,
                    diameter_m: 0.05,
                }],
                outlet_diameter_m: 0.05,
                bypass: None,
            });
            d.exhaust.tail_spacing_m = spacing;
            let (rpm, dt) = (4000.0, 1.0 / 48_000.0);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(rpm),
                ..Controls::default()
            };
            let mut e = Engine::new(d, rpm, 1);
            (0..(0.3 / dt) as usize)
                .map(|_| e.step(dt, &c))
                .collect::<Vec<f64>>()
        };
        let (apart, together) = (heard(0.9), heard(0.0));
        let worst = apart
            .iter()
            .zip(&together)
            .map(|(a, b)| (a - b).abs())
            .fold(0.0, f64::max);
        assert!(worst < 1e-9, "the outlet heard differently: {worst}");
    }

    #[test]
    fn the_boxers_unequal_headers_make_its_rumble() {
        // an even-firing four's pulses reach an equal-length collector every 180°: order 4 and
        // its multiples only. Primaries of unequal length make them arrive alternately early
        // and late, so the collector sees a pattern repeating once a turn: order 2, the rumble
        let uel = EngineDef::subaru_ej25();
        let mut eq = uel.clone();
        eq.exhaust.primary_length_deviation_m = vec![0.0; 4];
        let (u, e) = (
            ej25_tail_orders(uel, &[2.0, 4.0]),
            ej25_tail_orders(eq, &[2.0, 4.0]),
        );
        let rel = |v: &[f64]| 10.0 * (v[0] / v[1]).log10();
        assert!(
            rel(&u) > rel(&e) + 10.0,
            "order 2 re 4: unequal {:.1} dB, equal {:.1} dB",
            rel(&u),
            rel(&e)
        );
    }

    /// Steepest rise of cylinder 0's pressure, bar per crank degree, held at `rpm` with the
    /// pedal at `pedal`, firing or (`fire` false) motored, after settling.
    fn peak_pressure_rise(def: EngineDef, rpm: f64, pedal: f64, fire: bool) -> f64 {
        let mut e = Engine::new(def, rpm, 1);
        let c = Controls {
            throttle: pedal,
            hold_rpm: Some(rpm),
            ignition: fire,
            ..Controls::default()
        };
        for _ in 0..(1.0 / DT) as usize {
            e.step(DT, &c);
        }
        let deg_per_step = rpm * 6.0 * DT;
        let (mut last, mut peak) = (e.cyl[0].gas.pressure(), 0.0f64);
        for _ in 0..(10.0 * 120.0 / rpm / DT) as usize {
            e.step(DT, &c);
            let p = e.cyl[0].gas.pressure();
            peak = peak.max((p - last) / 1e5 / deg_per_step);
            last = p;
        }
        peak
    }

    #[test]
    fn a_diesels_light_load_burn_spikes_and_its_full_load_burn_does_not() {
        // Lyn's two phases (Heywood 1988 §10.2, Fig. 10-9): the fuel mixed during the delay
        // burns at once — at light load a large share of little fuel, a pressure spike over the
        // compression's own rise (the knock that is the diesel's clatter); at full load most
        // fuel burns as it mixes, no faster than the compression rose
        let d = EngineDef::vw_sdi();
        let light = peak_pressure_rise(d.clone(), 1500.0, 0.2, true);
        let light_motored = peak_pressure_rise(d.clone(), 1500.0, 0.2, false);
        assert!(
            light > 1.5 * light_motored,
            "{light:.2} vs {light_motored:.2} bar/°"
        );
        let full = peak_pressure_rise(d.clone(), 2500.0, 1.0, true);
        let full_motored = peak_pressure_rise(d, 2500.0, 1.0, false);
        assert!(
            full < 1.2 * full_motored,
            "{full:.2} vs {full_motored:.2} bar/°"
        );
    }

    #[test]
    fn vw_sdi_matches_published_specs() {
        // 1896 cc from 79.5 × 95.5 mm, CR 19.5, a diesel
        let d = EngineDef::vw_sdi();
        assert!((d.displacement_m3() * 1e6 - 1896.0).abs() < 3.0);
        assert_eq!(d.geometry.compression_ratio, 19.5);
        assert!(d.combustion.diesel().is_some());
    }

    #[test]
    fn a_diesel_idles_on_its_governor_with_its_intake_open() {
        let mut e = Engine::new(EngineDef::vw_sdi(), 900.0, 1);
        let c = Controls::default();
        for _ in 0..(3.0 / DT) as usize {
            e.step(DT, &c);
        }
        let n = (1.0 / DT) as usize;
        let (mut fuel, mut lo, mut hi) = (0.0, f64::MAX, 0.0f64);
        // the mean over a whole cycle (133 ms at 900 rpm) cancels the ripple of the firings
        let cycle = (0.133 / DT) as usize;
        let mut rpms = Vec::with_capacity(n);
        for _ in 0..n {
            e.step(DT, &c);
            fuel += e.diesel_fuel / n as f64;
            lo = lo.min(e.rpm());
            hi = hi.max(e.rpm());
            rpms.push(e.rpm());
        }
        let means: Vec<f64> = rpms
            .windows(cycle)
            .step_by(cycle / 4)
            .map(|w| w.iter().sum::<f64>() / cycle as f64)
            .collect();
        let hunt = means.iter().cloned().fold(0.0, f64::max)
            - means.iter().cloned().fold(f64::MAX, f64::min);
        assert!(hunt < 20.0, "the governor hunts over {hunt:.0} rpm");
        // the firings' own ripple: four hits a cycle on a light flywheel
        assert!(hi - lo < 130.0, "idle {lo:.0}–{hi:.0}");
        let rpm = e.rpm();
        assert!((800.0..1000.0).contains(&rpm), "idle {rpm}");
        assert!(e.combustions > 10);
        // no throttle: the manifold stays near the atmosphere at idle
        assert!(
            e.plenum_pressure_pa() > 0.9 * ATM_PA,
            "{}",
            e.plenum_pressure_pa()
        );
        // a lean burn: the governor's idle fuel is a small share of full-load fuel
        assert!(fuel > 0.0 && fuel < 0.3, "{fuel}");
    }

    #[test]
    fn a_diesel_with_its_pedal_up_above_idle_gets_no_fuel() {
        // the governor, not a cut-off: above idle with no pedal it asks for nothing
        let mut e = Engine::new(EngineDef::vw_sdi(), 3000.0, 1);
        let c = Controls {
            hold_rpm: Some(3000.0),
            ..Controls::default()
        };
        for _ in 0..(0.5 / DT) as usize {
            e.step(DT, &c);
        }
        assert_eq!(e.diesel_fuel, 0.0);
    }

    /// Cylinder 0's pressure level in the 1/3 octave at 1 kHz, dB re 20 µPa (Anderton's CPR),
    /// held at `rpm` with the pedal at `pedal`.
    fn cylinder_pressure_level_1k(def: EngineDef, rpm: f64, pedal: f64) -> f64 {
        let mut e = Engine::new(def, rpm, 1);
        let c = Controls {
            throttle: pedal,
            hold_rpm: Some(rpm),
            ..Controls::default()
        };
        for _ in 0..(1.0 / DT) as usize {
            e.step(DT, &c);
        }
        let n = (20.0 * 120.0 / rpm / DT) as usize;
        let x: Vec<f64> = (0..n)
            .map(|_| {
                e.step(DT, &c);
                e.cyl[0].gas.pressure()
            })
            .collect();
        // power in 891–1122 Hz by direct DFT over the band's bins
        let fs = 1.0 / DT;
        let df = fs / n as f64;
        let (k0, k1) = ((891.0 / df) as usize, (1122.0 / df) as usize);
        let mut pw = 0.0;
        for k in k0..=k1 {
            let w = 2.0 * std::f64::consts::PI * k as f64 / n as f64;
            let (mut re, mut im) = (0.0, 0.0);
            for (i, v) in x.iter().enumerate() {
                re += v * (w * i as f64).cos();
                im += v * (w * i as f64).sin();
            }
            pw += 2.0 * (re * re + im * im) / (n as f64 * n as f64);
        }
        10.0 * (pw / (20e-6f64 * 20e-6)).log10()
    }

    #[test]
    fn a_diesel_shakes_its_block_as_anderton_measured() {
        // Anderton (SAE 790270): the cylinder pressure level at 1 kHz, 1000 rpm, averages 156 dB
        // for naturally aspirated DI diesels and 130 dB for petrol engines — the 26 dB that make
        // a diesel's combustion noise. Ours must keep at least 20 of them
        let sdi = cylinder_pressure_level_1k(EngineDef::vw_sdi(), 1000.0, 1.0);
        let k20 = cylinder_pressure_level_1k(EngineDef::honda_k20a(), 1000.0, 1.0);
        assert!(sdi - k20 > 20.0, "SDI {sdi:.1} dB, K20A {k20:.1} dB");
    }

    #[test]
    fn the_lfas_cams_lift_on_a_rapid_acceleration_flank() {
        // Okamoto et al. (SAE 2011-01-2024) §9: the high end's torque from a "rapid
        // acceleration cam profile and high lift (thanks to very low inertia valve train)": the
        // fullest flank of the sin^n lift that leaves the seat at a finite speed, n = 1
        let d = EngineDef::lfa_v10();
        assert_eq!(
            (d.intake_valve.lift_exponent, d.exhaust_valve.lift_exponent),
            (1.0, 1.0)
        );
        // the others keep Heywood's typical cam, sin^1.4 (ICE Fundamentals Fig. 6.16c)
        for p in [EngineDef::single(), EngineDef::inline4()] {
            assert_eq!(
                (p.intake_valve.lift_exponent, p.exhaust_valve.lift_exponent),
                (1.4, 1.4),
                "{}",
                p.name
            );
        }
    }

    #[test]
    fn the_lfas_tips_keep_fig_1s_proportions_at_the_fitted_scale() {
        // JP 2008-169751 A, Fig. 1 read at 0.13 m for the short tips and 0.12 m of wool + 0.225 m
        // for the long one outside the chamber (L₂ ≈ 2.9·L₁; the claim: L₂ ≥ 2·L₁); fitted
        // (2026-11-26, FACTS) at 2.25 times that: 0.2925 / 0.27 + 0.50625 m
        let d = EngineDef::lfa_v10();
        let b = d
            .exhaust
            .merge
            .and_then(|m| m.bypass)
            .expect("the LFA's bypass muffler");
        let len = |o: &[Segment]| {
            o.iter()
                .map(|s| match s {
                    Segment::Pipe { length_m, .. } | Segment::Muffler { length_m, .. } => *length_m,
                    other => panic!("a tip of pipe and wool only: {other:?}"),
                })
                .sum::<f64>()
        };
        let l: Vec<f64> = b.outlets.iter().map(|o| len(o)).collect();
        assert_eq!(l.len(), 3);
        assert!(
            (l[0] - 0.2925).abs() < 1e-9 && (l[1] - 0.2925).abs() < 1e-9,
            "{l:?}"
        );
        assert!((l[2] - (0.27 + 0.50625)).abs() < 1e-9, "{l:?}");
        assert!(l[2] >= 2.0 * l[0], "{l:?}");
    }

    #[test]
    fn the_lfas_bank_lines_carry_their_sub_muffler() {
        // JP 2008-169751 A, ¶0041: "a sub muffler (not shown) between the engine and the main
        // muffler takes the higher orders (mainly the 6th and above)": on each bank's line, a
        // third of the way from the catalyst (the Lexus drawing), a packed can of 0.25 m over
        // a 76 mm shell: it passes the firing harmonics up to the 5th and takes the treble
        // above, as the patent's Fig. 7A shows (FINDINGS 2026-11-20)
        use crate::exhaust::Segment;
        let path = EngineDef::lfa_v10().exhaust.after_collector;
        let kinds: Vec<&str> = path
            .iter()
            .map(|s| match s {
                Segment::Catalyst { .. } => "cat",
                Segment::Pipe { .. } => "pipe",
                Segment::Muffler { .. } => "muffler",
                _ => "other",
            })
            .collect();
        // after the catalyst can (its two bricks, `road_presets_carry_close_coupled_catalysts`)
        assert_eq!(kinds.iter().filter(|k| **k == "cat").count(), 2);
        assert_eq!(kinds[kinds.len() - 3..], ["pipe", "muffler", "pipe"]);
        assert!(matches!(
            path[path.len() - 2],
            Segment::Muffler { length_m, diameter_m, tube_diameter_m, .. }
                if length_m == 0.25 && diameter_m == 0.076 && tube_diameter_m == 0.07
        ));
    }

    #[test]
    fn the_recordings_low_cut_takes_the_slow_air_and_leaves_the_tone() {
        // the K20A at 7000 rpm WOT: its 5–25 Hz (the exhaust's mean flow swinging cycle to
        // cycle) falls by the Butterworth's 12 dB an octave under 40 Hz, its firing line at
        // 233 Hz keeps within 0.2 dB (|H|² = f⁴/(f⁴ + fc⁴): −0.02 dB there)
        let heard = |cut: f64| {
            let mut d = EngineDef::honda_k20a();
            d.sound.mic_low_cut_hz = cut;
            let mut e = Engine::new(d, 7000.0, 1);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(7000.0),
                ..Controls::default()
            };
            run(&mut e, 0.5, &c);
            run(&mut e, 1.0, &c)
        };
        let band = |x: &[f64], lo: f64, hi: f64| {
            let mut p = 0.0;
            let mut f = lo;
            while f <= hi {
                p += line_amplitude(x, f).powi(2);
                f += 1.0;
            }
            p
        };
        let (on, off) = (heard(40.0), heard(0.0));
        let slow = 10.0 * (band(&on, 5.0, 25.0) / band(&off, 5.0, 25.0)).log10();
        let tone = 20.0
            * (line_amplitude(&on, 7000.0 / 30.0) / line_amplitude(&off, 7000.0 / 30.0)).log10();
        assert!(slow < -10.0, "slow air {slow:.1} dB");
        assert!(tone.abs() < 0.2, "firing line {tone:.2} dB");
    }

    #[test]
    fn the_lfas_trumpets_draw_from_its_surge_tank() {
        // the car's ten ITBs breathe from one surge tank on top of the V, not the open air:
        // bare, their firing tone drowned the tips 12 dB at 8000 rpm behind the car, and the
        // orders between the firing harmonics sat 14 dB under four recordings of the car; with
        // the tank the render reads them within 2 dB (docs/FINDINGS.md, 2026-11-20)
        let d = EngineDef::lfa_v10();
        assert_eq!(
            d.intake.airbox,
            Some(crate::intake_fv::AirboxDef::lfa_v10_estimate())
        );
    }

    #[test]
    fn the_sdi_breathes_through_its_air_box_and_silencers() {
        // without them its open intake and tail drowned the block's clatter (FINDINGS)
        let d = EngineDef::vw_sdi();
        assert!(d.intake.airbox.is_some());
        let mufflers = d
            .exhaust
            .after_collector
            .iter()
            .filter(|s| matches!(s, crate::exhaust::Segment::Muffler { .. }))
            .count();
        // the road exhaust's centre resonator and rear box (`road_exhaust`)
        assert_eq!(mufflers, 2);
    }

    #[test]
    fn the_renesis_matches_heywoods_figures() {
        let d = EngineDef::mazda_renesis();
        assert!((d.geometry.displacement() * 1e6 - 654.7).abs() < 0.1);
        assert_eq!(d.cylinders, 6);
        assert!((d.chamber_ratio() - 2.0 / 3.0).abs() < 1e-12);
    }

    #[test]
    fn a_rotary_fires_once_per_rotor_per_shaft_turn() {
        // Heywood 2nd ed. §1.8: "for each eccentric (output) shaft revolution, there is one
        // torque pulse" per rotor: two rotors, two combustions a turn
        let rpm = 3000.0;
        let mut e = Engine::new(EngineDef::mazda_renesis(), rpm, 1);
        let c = Controls {
            throttle: 0.5,
            hold_rpm: Some(rpm),
            ..Controls::default()
        };
        for _ in 0..(0.5 / DT) as usize {
            e.step(DT, &c);
        }
        let before = e.combustions;
        let secs = 1.0;
        for _ in 0..(secs / DT) as usize {
            e.step(DT, &c);
        }
        let turns = rpm / 60.0 * secs;
        let fired = (e.combustions - before) as f64;
        assert!(
            (fired / turns - 2.0).abs() < 0.05,
            "{fired} in {turns} turns"
        );
    }

    #[test]
    fn the_bridge_ported_13b_overlaps_its_ports_and_revs_higher() {
        let (stock, tuned) = (
            EngineDef::mazda_renesis(),
            EngineDef::mazda_13b_bridgeport(),
        );
        let (iv, ev) = (&tuned.intake_valve, &tuned.exhaust_valve);
        // the bridge opens the intake before the exhaust closes: overlap, the "brap" idle
        let overlap = (ev.open_deg + ev.duration_deg) - iv.open_deg;
        assert!(overlap > 60.0, "overlap {overlap}° of chamber angle");
        let s = &stock.intake_valve;
        assert!(
            stock.exhaust_valve.open_deg + stock.exhaust_valve.duration_deg - s.open_deg <= 0.0
        );
        assert!(iv.diameter_m > s.diameter_m && tuned.redline_rpm > stock.redline_rpm);
        // an open straight pipe: no catalyst, no silencer
        assert!(
            tuned
                .exhaust
                .after_collector
                .iter()
                .all(|x| matches!(x, crate::exhaust::Segment::Pipe { .. }))
        );
        assert_eq!(tuned.geometry, stock.geometry);
    }

    #[test]
    fn the_renesis_catches_its_idle_after_the_start_flare_at_the_low_quality_step() {
        // Low and Medium quality step the physics at twice the 48 kHz audio rate. Started there,
        // the RENESIS flared to 2300 rpm, its injection cut on the way down (overrun), and the
        // fuel came back at a fixed 1100 rpm while the rotor fell at ~2800 rpm/s: too late to
        // catch it, it stalled. An ECU brings the fuel back earlier the faster the engine falls.
        let dt = 1.0 / 96_000.0;
        let d = EngineDef::mazda_renesis();
        let mut e = Engine::new(d.clone(), 0.0, 1);
        let crank = Controls {
            starter: true,
            ..Controls::default()
        };
        (0..(1.0 / dt) as usize).for_each(|_| {
            e.step(dt, &crank);
        });
        let mut low = f64::INFINITY;
        for k in 0..(5.0 / dt) as usize {
            e.step(dt, &Controls::default());
            if k as f64 * dt > 1.0 {
                low = low.min(e.rpm());
            }
        }
        assert!(low > 0.4 * d.idle_rpm, "fell to {low:.0} rpm");
        assert!(
            (e.rpm() / d.idle_rpm - 1.0).abs() < 0.25,
            "idles at {:.0}",
            e.rpm()
        );
    }

    #[test]
    fn the_renesis_rotors_leave_through_one_pipe_and_its_firing_leads() {
        // the RX-8 carries both rotors' gas down one line to one dual-outlet main silencer
        // (Mazda N3H1-40-100H, "Silencer, Main"; the aftermarket kit for OE N3H1-40-600A lists
        // a "rear dual outlet muffler"): one collector, two outlets
        let d = EngineDef::mazda_renesis();
        assert_eq!(d.exhaust.collectors.len(), 1);
        assert_eq!(d.exhaust.tail_outlets, 2);
        // the rotors fire half a shaft turn apart: in one pipe their pulses alternate, so the
        // firing order (twice a turn) stands over the shaft's own (once a turn), which only
        // the rotors' differences make. Two separate lines left the shaft order on top (−0.6 dB
        // of the exhaust's whole at 6800 rpm, the firing −10)
        let mut d = d;
        let s = &mut d.sound;
        (
            s.flow_noise,
            s.intake,
            s.valve_jet,
            s.duct_flow,
            s.main_bearings,
            s.piston_slap,
            s.block,
            s.mechanical,
            s.combustion_jitter,
            s.chamber_ring,
        ) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        let rpm = 6800.0;
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(rpm),
            ..Controls::default()
        };
        let mut e = Engine::new(d, rpm, 1);
        run(&mut e, 0.5, &c);
        let x = run(&mut e, 0.3, &c);
        let shaft = rpm / 60.0;
        let over = lines_db(&x, &[2.0 * shaft], shaft);
        assert!(over > 6.0, "firing {over:.1} dB over the shaft order");
    }

    #[test]
    fn the_bridge_ported_13b_idles_on_its_overlap() {
        let mut e = Engine::new(EngineDef::mazda_13b_bridgeport(), 1200.0, 1);
        let c = Controls::default();
        for _ in 0..(4.0 / DT) as usize {
            e.step(DT, &c);
        }
        let rpm = e.rpm();
        assert!((800.0..2000.0).contains(&rpm), "idle {rpm}");
    }

    #[test]
    fn gas_pushed_back_into_the_intake_port_is_drawn_again_first() {
        // 2e-5 kg of 80 % burned gas pushed back, then 1e-5 of 50 %: 2.1e-5 kg burned in
        // 3e-5. A draw of 1.5e-5 takes half of it: 1.05e-5 kg burned; the next 2e-5 take the
        // other 1.5e-5 (1.05e-5 burned) then 5e-6 of fresh air.
        let mut p = PortReversion::default();
        p.push(2e-5, 0.8);
        p.push(1e-5, 0.5);
        assert!((p.draw(1.5e-5) - 1.05e-5).abs() < 1e-18);
        assert!((p.draw(2e-5) - 1.05e-5).abs() < 1e-18);
        assert_eq!(p.draw(1e-5), 0.0);
    }

    #[test]
    fn only_burned_gas_the_cylinder_lost_before_its_exhaust_closed_dilutes_again() {
        // pushed back during the overlap (before EVC: not in the residual), drawn after it:
        // 1e-5 kg at 60 % burned counts, 6e-6 kg
        let mut e = Engine::new(EngineDef::single(), 1000.0, 1);
        let cs = &mut e.cyl[0];
        cs.comp.burned = 0.6;
        intake_exchange(cs, -1e-5);
        cs.reinducted_burned_kg = 0.0; // the exhaust closes: the residual is counted
        assert!(
            (intake_exchange(cs, 1e-5) - 0.6).abs() < 1e-12,
            "comes back 60 % burned"
        );
        assert!((cs.reinducted_burned_kg - 6e-6).abs() < 1e-18);
        // after EVC the cylinder's own gas going out and back in was counted in the residual
        let mut e = Engine::new(EngineDef::single(), 1000.0, 1);
        let cs = &mut e.cyl[0];
        cs.comp.burned = 0.3;
        intake_exchange(cs, -2e-6);
        intake_exchange(cs, 2e-6);
        assert!(
            cs.reinducted_burned_kg.abs() < 1e-18,
            "{}",
            cs.reinducted_burned_kg
        );
    }

    #[test]
    fn burned_gas_drawn_back_dilutes_the_flame_and_is_no_air_to_fuel() {
        // a 1e-5 kg residual and 1e-5 kg of burned gas the intake gave back, in a 4e-5 charge
        let mut e = Engine::new(EngineDef::single(), 1000.0, 1);
        e.cyl[0].trapped_kg = 4e-5;
        e.cyl[0].residual_kg = 1e-5;
        e.cyl[0].reinducted_burned_kg = 1e-5;
        assert!((dilution_of(&e.cyl[0]) - 0.5).abs() < 1e-12);
        assert!((burned_in_charge(&e.cyl[0]) - 2e-5).abs() < 1e-18);
    }

    #[test]
    fn lfa_v10_matches_published_specs() {
        let d = EngineDef::lfa_v10();
        // 10 · π/4 · 0.088² · 0.079 = 4.8048e-3 m³ (published: 4,805 cc)
        assert_relative_eq!(d.displacement_m3(), 4.8048e-3, max_relative = 1e-4);
        assert_eq!(d.geometry.compression_ratio, 12.0);
        let mut offsets = d.phase_offsets_deg();
        offsets.sort_by(f64::total_cmp);
        let expected: Vec<f64> = (0..10).map(|k| 72.0 * k as f64).collect();
        assert_eq!(offsets, expected, "even firing every 72°");
    }

    #[test]
    fn lfa_v10_breathes_through_ten_unrestrictive_itbs() {
        // The LR engine has one throttle body per cylinder at the trumpet (Toyota LFA press kit).
        let d = EngineDef::lfa_v10();
        assert_eq!(d.intake.model, IntakeModel::Fv);
        assert!(d.intake.individual_throttles);
        // Helmholtz-tuned to the 6800 rpm torque peak (Engelman; see the preset): 0.325 m
        assert_eq!(d.intake.runner_length_m, 0.325);
        assert_eq!(d.intake.runner_diameter_m, 0.045);
        // throttle_diameter_m is the total bore the ten share: wide open, each throttle body
        // is at least as wide as its runner (√10 · 45 mm = 142.3 mm), so the runner sets the flow
        assert!(d.throttle_diameter_m.powi(2) / 10.0 >= d.intake.runner_diameter_m.powi(2));
        // and they draw from the car's surge tank (`the_lfas_trumpets_draw_from_its_surge_tank`:
        // kept out until 2026-11-20 for its walls not radiating, its open trumpets drowned the
        // tips)
        assert!(d.intake.airbox.is_some());
    }

    /// Firing intervals (deg) between consecutive pulses into each exhaust bank, sorted.
    fn bank_intervals(d: &EngineDef) -> Vec<Vec<f64>> {
        let off = d.phase_offsets_deg();
        d.exhaust
            .groups(d.cylinders)
            .into_iter()
            .map(|g| {
                let mut a: Vec<f64> = g.iter().map(|&c| off[c]).collect();
                a.sort_by(f64::total_cmp);
                let mut iv: Vec<f64> = a.windows(2).map(|w| w[1] - w[0]).collect();
                iv.push(720.0 - a[a.len() - 1] + a[0]);
                iv.sort_by(f64::total_cmp);
                iv
            })
            .collect()
    }

    #[test]
    fn the_k20a_is_hondas() {
        // Honda K20A: 4 · π/4 · 0.086² · 0.086 = 1.9983e-3 m³ (1998 cc), CR 11.5, 8400 rpm,
        // firing 1-3-4-2, valves 2 × 35 mm intake / 2 × 30 mm exhaust as one equivalent each
        let d = EngineDef::honda_k20a();
        assert!(d.name.contains("K20A"));
        assert_relative_eq!(d.displacement_m3(), 1.9983e-3, max_relative = 1e-4);
        assert_eq!(d.geometry.compression_ratio, 11.5);
        assert_eq!(d.geometry.rod_m, 0.139);
        assert_eq!(d.redline_rpm, 8400.0);
        assert_eq!(d.firing_order, [1, 3, 4, 2]);
        assert!((d.intake_valve.diameter_m - 0.035 * 2f64.sqrt()).abs() < 2e-4);
        assert!((d.exhaust_valve.diameter_m - 0.030 * 2f64.sqrt()).abs() < 2e-4);
        assert_eq!(d.intake.model, IntakeModel::Fv);
    }

    #[test]
    fn the_lfa_fires_each_bank_evenly() {
        // A 72° V10 firing evenly (Toyota): 1-6-5-10-2-7-3-8-4-9 alternates the banks when
        // cylinders 1–5 sit on one and 6–10 on the other (the numbering this order belongs to,
        // as on Audi/Lamborghini V10s), so each bank's 5-into-1 collector gets a pulse every
        // 720/5 = 144°.
        let d = EngineDef::lfa_v10();
        assert_eq!(bank_intervals(&d), vec![vec![144.0; 5]; 2]);
    }

    #[test]
    fn a_v10_grown_to_twelve_stays_one_even_firing_v() {
        // two pistons a crankpin: a V fires evenly at 720/n between its banks — 60° for twelve.
        // Cylinders 1–6 and 7–12 on the banks, 1-7-5-11-3-9-6-12-2-8-4-10 alternating them,
        // each bank's collector getting a pulse every 120°, all twelve in a collector
        let mut d = EngineDef::lfa_v10();
        d.set_cylinders(12);
        assert_eq!(d.cylinders, 12);
        assert_eq!(d.layout.bank_angle_deg, 60.0);
        assert_eq!(
            d.layout.banks,
            [vec![1, 2, 3, 4, 5, 6], vec![7, 8, 9, 10, 11, 12]]
        );
        assert_eq!(d.exhaust.collectors, d.layout.banks);
        assert_eq!(bank_intervals(&d), vec![vec![120.0; 6]; 2]);
        // an inline engine stays inline, one collector for all
        let mut i = EngineDef::inline4();
        i.set_cylinders(6);
        assert!(i.layout.banks.is_empty());
        assert_eq!(i.firing_order, [1, 5, 3, 6, 2, 4]);
        assert!(i.exhaust.collectors.is_empty());
    }

    #[test]
    fn flatplane_v8_fires_each_bank_evenly() {
        // A flat crank is two inline-4s at 90°: every bank gets a pulse each 180°.
        let d = EngineDef::flatplane_v8();
        // 8 · π/4 · 0.094² · 0.081 = 4.4966e-3 m³ (Ferrari F136 F: 4,497 cc)
        assert_relative_eq!(d.displacement_m3(), 4.4966e-3, max_relative = 1e-4);
        assert_eq!(bank_intervals(&d), vec![vec![180.0; 4]; 2]);
    }

    #[test]
    fn crossplane_v8_fires_each_bank_unevenly() {
        // The cross crank fires 90° apart overall but 90/180/180/270 within a bank: the burble.
        let d = EngineDef::crossplane_v8();
        // 8 · π/4 · 0.10325² · 0.092 = 6.1625e-3 m³ (GM LS3: 6,162 cc)
        assert_relative_eq!(d.displacement_m3(), 6.1625e-3, max_relative = 1e-4);
        let mut off = d.phase_offsets_deg();
        off.sort_by(f64::total_cmp);
        assert_eq!(off, (0..8).map(|k| 90.0 * k as f64).collect::<Vec<_>>());
        assert_eq!(bank_intervals(&d), vec![vec![90.0, 180.0, 180.0, 270.0]; 2]);
    }

    #[test]
    fn both_v8s_idle_and_make_power() {
        // Published: F136 F 540 N·m @ 6000; LS3 575 N·m @ 4600. Model bands, not calibration.
        for (d, rpm) in [
            (EngineDef::flatplane_v8(), 6000.0),
            (EngineDef::crossplane_v8(), 4600.0),
        ] {
            let mut e = Engine::new(d.clone(), 1000.0, 1);
            run(&mut e, 2.0, &Controls::default());
            assert!(
                (450.0..1800.0).contains(&e.rpm()),
                "{}: idle {}",
                d.name,
                e.rpm()
            );
            let mut e = Engine::new(d.clone(), rpm, 1);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(rpm),
                ..Controls::default()
            };
            run(&mut e, 1.0, &c);
            assert!(
                (300.0..800.0).contains(&e.torque_nm()),
                "{}: {}",
                d.name,
                e.torque_nm()
            );
        }
    }

    /// Output of `def` at 3000 rpm WOT with the listener at `angle` (texture off: tonal only).
    fn heard_at(mut def: EngineDef, angle: f64) -> Vec<f64> {
        def.sound = crate::sound::SoundDef {
            flow_noise: 0.0,
            intake: 0.0,
            mechanical: 0.0,
            combustion_jitter: 0.0,
            listener_angle_deg: angle,
            // the listener's plumbing to the bit: the recording's low cut off
            mic_low_cut_hz: 0.0,
            ..crate::sound::SoundDef::default()
        };
        let mut e = Engine::new(def, 3000.0, 1);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(3000.0),
            ..Controls::default()
        };
        run(&mut e, 0.3, &c)
    }

    #[test]
    fn the_engine_is_heard_through_the_listener() {
        // One tail and the engine at it: where you stand changes nothing (only the common
        // path, which is dropped). (to rounding: √(sin² + cos²)·r is r in the last bit)
        let mut at_tail = EngineDef::inline4();
        at_tail.vehicle.engine_ahead_m = 0.0;
        let (a, b) = (heard_at(at_tail.clone(), 0.0), heard_at(at_tail, 60.0));
        for (x, y) in a.iter().zip(&b) {
            assert_relative_eq!(x, y, max_relative = 1e-12, epsilon = 1e-15);
        }
        // Two tails heard from the side: the far one arrives later, so the sum changes.
        let a = heard_at(EngineDef::crossplane_v8(), 0.0);
        let b = heard_at(EngineDef::crossplane_v8(), 60.0);
        let diff: f64 = a.iter().zip(&b).map(|(x, y)| (x - y).powi(2)).sum();
        let total: f64 = a.iter().map(|x| x * x).sum();
        assert!(
            diff > 0.01 * total,
            "listener angle had no effect: {diff} vs {total}"
        );
    }

    /// Power at the given frequencies of `x` (sampled at 1/DT) by direct DFT, re the power at
    /// `reference_hz`, dB.
    fn lines_db(x: &[f64], hz: &[f64], reference_hz: f64) -> f64 {
        let power = |f: f64| {
            let (mut re, mut im) = (0.0, 0.0);
            for (k, &v) in x.iter().enumerate() {
                let ph = 2.0 * PI * f * k as f64 * DT;
                re += v * ph.cos();
                im += v * ph.sin();
            }
            re * re + im * im
        };
        10.0 * (hz.iter().map(|&f| power(f)).sum::<f64>() / power(reference_hz)).log10()
    }

    #[test]
    fn a_v_engines_banks_are_heard_from_either_side_of_the_car() {
        // The LFA (its banks' exhausts merge into one outlet, so the tails carry no bank; the
        // intake off, so only the block and the exhaust speak) held at 6000 rpm (cycle 50 Hz,
        // firing 500 Hz), heard 3 m abeam of the engine (90°, the engine at the tails' station):
        // the banks fire in turn, each once per 144° of crank, so a bank's side of the block
        // carries the 250 Hz half-firing orders, which cancel between two identical banks heard
        // from one point. With the banks 0.157 m either side of the axis the paths differ by
        // √(3.157² + 1.3²) − √(2.843² + 1.3²) = 0.29 m, 0.84 ms: the two sides' odd orders add
        // as |1 − e^{−iωτ}|, −10 dB of a side's line at 250 Hz and within ±6 dB from 750 Hz
        // up, where the block's response (1–3 kHz) is: the V's half orders sit near its block
        // lines. The same engine drawn inline (one bank) keeps only what the 2 % cylinder
        // imbalance leaves, ~34 dB under the lines — at least 10 dB apart.
        let half_orders: Vec<f64> = (0..12).map(|m| 250.0 * (2 * m + 1) as f64).collect();
        let heard = |bank_angle: f64| {
            let mut d = EngineDef::lfa_v10();
            d.layout.bank_angle_deg = bank_angle;
            // equal bank lines: the exhaust's own half orders (its banks 10 cm apart) aside
            d.exhaust.collector_extra_length_m.clear();
            d.sound.combustion_jitter = 0.0;
            d.sound.intake = 0.0;
            d.sound.listener_angle_deg = 90.0;
            d.vehicle.engine_ahead_m = 0.0;
            let mut e = Engine::new(d, 6000.0, 1);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(6000.0),
                ..Controls::default()
            };
            run(&mut e, 0.5, &c);
            // 20 whole cycles: every order falls on a bin
            run(&mut e, 0.4, &c)
        };
        let (v, inline) = (heard(72.0), heard(0.0));
        let (v_db, inline_db) = (
            lines_db(&v, &half_orders, 500.0),
            lines_db(&inline, &half_orders, 500.0),
        );
        assert!(
            v_db - inline_db > 10.0,
            "half-firing orders re the firing line: V {v_db:.1} dB, inline {inline_db:.1} dB"
        );
    }

    #[test]
    fn moving_the_listener_retunes_in_place() {
        // A tuning change, not a rebuild: the engine keeps running and builds a new listener.
        let mut e = Engine::new(EngineDef::crossplane_v8(), 3000.0, 1);
        run(&mut e, 0.01, &Controls::default());
        assert!(e.listener.is_some());
        let mut d = EngineDef::crossplane_v8();
        d.sound.listener_angle_deg = 75.0;
        assert!(e.retune(d));
        assert!(e.listener.is_none());
        run(&mut e, 0.001, &Controls::default());
        assert!(e.listener.is_some());
        // so does a new layout: the banks' places are the listener's
        let mut d = EngineDef::crossplane_v8();
        d.sound.listener_angle_deg = 75.0;
        d.layout.bank_angle_deg = 60.0;
        assert!(e.retune(d));
        assert!(e.listener.is_none());
    }

    #[test]
    fn the_intake_model_in_use_is_reported() {
        let mut e = Engine::new(EngineDef::inline4(), 1000.0, 1);
        run(&mut e, 0.001, &Controls::default());
        assert!(!e.intake_is_fv());
        let mut e = Engine::new(EngineDef::lfa_v10(), 1000.0, 1);
        run(&mut e, 0.001, &Controls::default());
        assert!(e.intake_is_fv());
    }

    #[test]
    fn the_trumpets_draw_what_the_engine_breathes() {
        // 1D intake: the mouth's volume flow is what the trumpets take in, −ṁ/ρ₀ with
        // ρ₀ = 101325/(287·300) = 1.1768 kg/m³; its mean is the inducted mass rate's
        let out = |level: f64| {
            let mut d = EngineDef::lfa_v10();
            d.sound = crate::sound::SoundDef {
                flow_noise: 0.0,
                mechanical: 0.0,
                combustion_jitter: 0.0,
                intake: level,
                ..crate::sound::SoundDef::default()
            };
            let mut e = Engine::new(d, 4000.0, 1);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(4000.0),
                ..Controls::default()
            };
            run(&mut e, 0.5, &c);
            let m0 = e.inducted_kg();
            let y: Vec<f64> = (0..(0.3 / DT) as usize)
                .map(|_| {
                    e.step(DT, &c);
                    e.texture_signal
                })
                .collect();
            (y, (e.inducted_kg() - m0) / 0.3)
        };
        let ((quiet, _), (heard, mdot)) = (out(0.0), out(1.0));
        let mean = heard.iter().zip(&quiet).map(|(a, b)| a - b).sum::<f64>() / heard.len() as f64;
        let want = -mdot / 1.1768;
        assert!(
            (mean / want - 1.0).abs() < 0.1,
            "mean {mean} vs {want} (ṁ {mdot})"
        );
    }

    #[test]
    fn the_vee_presets_stand_in_their_banks() {
        // LFA: 72° V10 (Toyota LR); both V8s: 90°; the flat plane's banks 1–4 / 5–8, the
        // cross plane's odd/even, as their collectors
        let lfa = EngineDef::lfa_v10();
        assert_eq!(lfa.layout.bank_angle_deg, 72.0);
        assert_eq!(lfa.layout.banks, lfa.exhaust.collectors);
        for d in [EngineDef::flatplane_v8(), EngineDef::crossplane_v8()] {
            assert_eq!(d.layout.bank_angle_deg, 90.0, "{}", d.name);
            assert_eq!(d.layout.banks, d.exhaust.collectors, "{}", d.name);
            assert!(crate::config::validate(&d).is_ok());
        }
        assert_eq!(
            EngineDef::inline4().layout,
            crate::layout::Layout::default()
        );
    }

    #[test]
    fn every_preset_revs_up_from_idle_at_full_throttle() {
        // Flooring it from 900 rpm must not stall (the flat-plane did on a fixed 28° advance:
        // see `spark_advance_follows_an_rpm_curve`).
        for d in [
            EngineDef::single(),
            EngineDef::inline4(),
            EngineDef::lfa_v10(),
            EngineDef::flatplane_v8(),
            EngineDef::crossplane_v8(),
        ] {
            let mut e = Engine::new(d.clone(), 900.0, 1);
            let c = Controls {
                throttle: 1.0,
                ..Controls::default()
            };
            run(&mut e, 0.5, &c);
            assert!(e.rpm() > 2000.0, "{}: {} rpm", d.name, e.rpm());
        }
    }

    #[test]
    fn the_listener_hears_the_tails_through_one_delay_line() {
        // Textures off, the output is the listener's mix of the tail signals. Standing to the
        // side of the LFA's two tails delays the far one: the line must persist across steps.
        let mut d = EngineDef::lfa_v10();
        d.sound = crate::sound::SoundDef {
            flow_noise: 0.0,
            mechanical: 0.0,
            main_bearings: 0.0,
            piston_slap: 0.0,
            block: 0.0,
            combustion_jitter: 0.0,
            intake: 0.0,
            listener_angle_deg: 90.0,
            // the output rebuilt from the tails through a bare listener: no recording's low cut,
            // still air
            mic_low_cut_hz: 0.0,
            wind_friction_m_s: 0.0,
            ..crate::sound::SoundDef::default()
        };
        let mut e = Engine::new(d.clone(), 3000.0, 1);
        let c = Controls {
            throttle: 0.5,
            ..Controls::default()
        };
        run(&mut e, 0.05, &c);
        let mut l = crate::listener::Listener::with_heights(
            2,
            // the LFA's banks leave through their merged outlet: one place
            0.0,
            d.sound.listener_distance_m,
            90.0,
            PI * 0.25 * d.exhaust.merge.as_ref().unwrap().outlet_diameter_m.powi(2),
            DT,
            d.sound.heights(),
            d.sound.ground,
            None,
        );
        let mut tails = Vec::new();
        let (mut got, mut want) = (Vec::new(), Vec::new());
        for _ in 0..4_000 {
            got.push(e.step(DT, &c));
            tails.push(match (&e.net, &e.fv) {
                (_, Some(fv)) => fv.last_tails().to_vec(),
                (Some(net), None) => net.last_tails().to_vec(),
                (None, None) => vec![],
            });
        }
        // the engine's line was primed during warm-up; ours starts from the same point after
        // it has been filled once
        let warm = 2_000;
        for t in &tails {
            want.push(l.radiate(t));
        }
        for k in warm..got.len() {
            assert!(
                (got[k] - want[k]).abs() <= 1e-9 * want[k].abs().max(1e-3),
                "sample {k}: {} vs {}",
                got[k],
                want[k]
            );
        }
    }

    #[test]
    fn the_ecu_times_the_spark_for_the_flame_it_has() {
        // MBT: half-burned 8° after top centre. Configured 28° at the reference flame; a flame
        // 1.5× as long needs (28 + 8)·1.5 − 8 = 46°, half as long (28 + 8)·0.5 − 8 = 10°
        let d = EngineDef::flatplane_v8();
        assert_relative_eq!(d.spark_advance_for(1.0), 28.0);
        assert_relative_eq!(d.spark_advance_for(1.5), 46.0);
        assert_relative_eq!(d.spark_advance_for(0.5), 10.0);
    }

    #[test]
    fn a_retarded_idle_spark_lets_a_light_flywheel_rev_up() {
        // The flat-plane stalled when floored from idle on a fixed 28° with 0.08 kg·m².
        let mut d = EngineDef::flatplane_v8();
        d.flywheel_inertia_kgm2 = 0.08;
        let mut e = Engine::new(d, 900.0, 1);
        let c = Controls {
            throttle: 1.0,
            ..Controls::default()
        };
        run(&mut e, 0.5, &c);
        assert!(e.rpm() > 2000.0, "{} rpm", e.rpm());
    }

    #[test]
    fn each_collector_is_a_tail_pipe_jet() {
        // two 5-into-1 banks, two tails; the inline-4's 4-into-1 has one
        assert_eq!(Engine::new(EngineDef::lfa_v10(), 1000.0, 1).tail_pipes, 2);
        assert_eq!(Engine::new(EngineDef::inline4(), 1000.0, 1).tail_pipes, 1);
    }

    #[test]
    fn lfa_v10_idles_and_makes_big_power() {
        let mut e = Engine::new(EngineDef::lfa_v10(), 1000.0, 1);
        run(&mut e, 2.0, &Controls::default());
        assert!((500.0..1800.0).contains(&e.rpm()), "idle {}", e.rpm());
        // Published: 480 N·m @ 6,800 rpm. A 0D model without tuned headers lands lower.
        let mut e = Engine::new(EngineDef::lfa_v10(), 6800.0, 1);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(6800.0),
            ..Controls::default()
        };
        run(&mut e, 1.0, &c);
        assert!(
            (280.0..600.0).contains(&e.torque_nm()),
            "torque {}",
            e.torque_nm()
        );
    }

    /// Stall with ignition off after `idle_s` of running; returns the stalled engine.
    fn stalled(def: EngineDef, seed: u64, idle_s: f64) -> Engine {
        let mut e = Engine::new(def, 900.0, seed);
        run(&mut e, idle_s, &Controls::default());
        run(
            &mut e,
            4.0,
            &Controls {
                ignition: false,
                ..Controls::default()
            },
        );
        assert!(e.rpm() < 1.0, "did not stall: {}", e.rpm());
        e
    }

    #[test]
    fn compression_bleeds_off_when_stopped() {
        // Regression: a cylinder sealed on its compression stroke kept ~6 bar forever, a gas
        // spring the starter could not push through. Rings leak (blow-by), so it decays.
        // Find a stall where the starter traps a charge (which seed does depends on the dynamics).
        let max_p = |e: &Engine| {
            (0..4)
                .map(|i| e.cylinder(i).pressure_pa)
                .fold(0.0, f64::max)
        };
        let crank = Controls {
            ignition: false,
            starter: true,
            ..Controls::default()
        };
        let trapped = (0..20u64).find_map(|seed| {
            let mut e = stalled(EngineDef::inline4(), seed, 0.5 + 0.013 * seed as f64);
            run(&mut e, 0.4, &crank);
            (max_p(&e) > 4e5).then_some(e)
        });
        let mut e = trapped.expect("no stall position trapped a compression charge");
        run(
            &mut e,
            2.0,
            &Controls {
                ignition: false,
                ..Controls::default()
            },
        );
        assert!(max_p(&e) < 1.5e5, "still {} Pa", max_p(&e));
    }

    /// Cranked from where it stalled (`seed` picks the position), the engine starts.
    fn restarts_from_stall_position(def: EngineDef, k: u64) {
        let mut e = stalled(def.clone(), k, 0.5 + 0.013 * k as f64);
        run(
            &mut e,
            1.5,
            &Controls {
                starter: true,
                ..Controls::default()
            },
        );
        run(&mut e, 1.5, &Controls::default());
        assert!(
            e.rpm() > 400.0,
            "{} seed {k}: {} rpm after start",
            def.name,
            e.rpm()
        );
    }

    // Seeds 0, 7, 9 stalled the I4 against compression (found by sweeping 60 positions).
    #[test]
    fn the_inline4_restarts_from_stall_position_0() {
        restarts_from_stall_position(EngineDef::inline4(), 0);
    }

    #[test]
    fn the_inline4_restarts_from_stall_position_7() {
        restarts_from_stall_position(EngineDef::inline4(), 7);
    }

    #[test]
    fn the_single_restarts_from_stall_position_38() {
        restarts_from_stall_position(EngineDef::single(), 38);
    }

    #[test]
    fn the_lfa_restarts_from_stall_position_0() {
        restarts_from_stall_position(EngineDef::lfa_v10(), 0);
    }

    #[test]
    fn exhaust_source_has_no_sample_to_sample_oscillation() {
        // Regression: the valve-to-pipe coupling used last step's wave; near equal pressures
        // the orifice slope made a period-2 instability (±20 kPa alternating every sample),
        // heard as hiss and making closed throttle louder than WOT.
        for (def, throttle) in [
            (EngineDef::single(), 0.0),
            (EngineDef::single(), 1.0),
            (EngineDef::lfa_v10(), 0.0),
        ] {
            let mut e = Engine::new(def.clone(), 3000.0, 1);
            let c = Controls {
                throttle,
                hold_rpm: Some(3000.0),
                ..Controls::default()
            };
            run(&mut e, 0.3, &c);
            let xs = run(&mut e, 0.1, &c);
            // second difference catches alternation; smooth waves give small values
            let worst = xs
                .windows(3)
                .map(|w| (w[2] - 2.0 * w[1] + w[0]).abs())
                .fold(0.0, f64::max);
            assert!(
                worst < 3000.0,
                "{} throttle {throttle}: second difference {worst} Pa",
                def.name
            );
        }
    }

    #[test]
    fn exhaust_port_never_goes_below_vacuum() {
        // Regression (review of PR #4): linear waves superposed to −154 kPa gauge at the port
        // (−53 kPa absolute) at closed throttle, 7000 rpm — pulling gas out of a 0.06 bar cylinder.
        let mut e = Engine::new(EngineDef::lfa_v10(), 7000.0, 1);
        let c = Controls {
            throttle: 0.0,
            hold_rpm: Some(7000.0),
            ..Controls::default()
        };
        run(&mut e, 0.3, &c);
        let (mut worst, mut swing) = (f64::MAX, 0.0f64);
        for _ in 0..(0.1 / DT) as usize {
            e.step(DT, &c);
            for i in 0..10 {
                worst = worst.min(ATM_PA + e.exhaust_port_gauge(i));
                swing = swing.max(e.exhaust_port_gauge(i).abs());
            }
        }
        assert!(worst > 0.0, "absolute port pressure {worst} Pa");
        assert!(swing > 1e4, "port waves expected, max |gauge| {swing}");
    }

    /// Crank angle (cycle °) of the pressure peak of each of the next `n` cycles, cylinder 1.
    fn peak_angles(e: &mut Engine, c: &Controls, n: usize) -> Vec<f64> {
        let mut out = Vec::new();
        let (mut best, mut best_deg, mut last) = (0.0, 0.0, e.cylinder(0).cycle_deg);
        while out.len() < n + 1 {
            e.step(DT, c);
            let v = e.cylinder(0);
            if v.cycle_deg < last {
                out.push(best_deg);
                best = 0.0;
            }
            last = v.cycle_deg;
            if v.pressure_pa > best && (v.cycle_deg < 90.0 || v.cycle_deg > 630.0) {
                best = v.pressure_pa;
                best_deg = if v.cycle_deg > 360.0 {
                    v.cycle_deg - 720.0
                } else {
                    v.cycle_deg
                };
            }
        }
        out.remove(0); // the first cycle is incomplete
        out
    }

    fn std(x: &[f64]) -> f64 {
        let m = x.iter().sum::<f64>() / x.len() as f64;
        (x.iter().map(|v| (v - m).powi(2)).sum::<f64>() / x.len() as f64).sqrt()
    }

    #[test]
    fn burn_timing_varies_cycle_to_cycle() {
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(3000.0),
            ..Controls::default()
        };
        let mut e = Engine::new(EngineDef::single(), 3000.0, 1);
        run(&mut e, 0.3, &c);
        let jittered = std(&peak_angles(&mut e, &c, 30));
        let mut d = EngineDef::single();
        d.sound.combustion_jitter = 0.0;
        let mut e = Engine::new(d, 3000.0, 1);
        run(&mut e, 0.3, &c);
        let steady = std(&peak_angles(&mut e, &c, 30));
        assert!((0.3..5.0).contains(&jittered), "peak angle std {jittered}°");
        assert!(
            steady < 0.5 * jittered,
            "without jitter {steady}° vs {jittered}°"
        );
    }

    #[test]
    fn texture_adds_high_frequency_energy_under_load() {
        let hf = |sound: crate::sound::SoundDef, throttle: f64| {
            let mut d = EngineDef::inline4();
            d.sound = sound;
            // over linear pipes: a steepening exhaust's shocks carry highs of their own, and
            // the textures' share of them is what this test is not about; nor the silencers'
            // flow noise, a broadband source of its own
            d.exhaust.steepening = false;
            d.sound.silencer_flow = 0.0;
            let mut e = Engine::new(d, 5000.0, 1);
            let c = Controls {
                throttle,
                hold_rpm: Some(5000.0),
                ..Controls::default()
            };
            run(&mut e, 0.3, &c);
            let xs = run(&mut e, 0.2, &c);
            (xs.windows(2).map(|w| (w[1] - w[0]).powi(2)).sum::<f64>() / xs.len() as f64).sqrt()
        };
        let off = crate::sound::SoundDef {
            flow_noise: 0.0,
            intake: 0.0,
            mechanical: 0.0,
            combustion_jitter: 0.0,
            reverb: 0.0,
            leveling: 0.0,
            valve_jet: 0.0,
            duct_flow: 0.0,
            ..crate::sound::SoundDef::default()
        };
        // the flow textures (the valvetrain's clicks do not depend on load)
        let on = crate::sound::SoundDef {
            mechanical: 0.0,
            ..crate::sound::SoundDef::default()
        };
        let (dry_wot, wet_wot) = (hf(off.clone(), 1.0), hf(on.clone(), 1.0));
        let (dry_coast, wet_coast) = (hf(off, 0.0), hf(on, 0.0));
        assert!(wet_wot > 1.3 * dry_wot, "WOT: {dry_wot} → {wet_wot}");
        assert!(
            wet_wot - dry_wot > wet_coast - dry_coast,
            "texture should grow with load"
        );
    }

    fn fv(mut d: EngineDef) -> EngineDef {
        d.exhaust.model = ExhaustModel::Fv;
        d
    }

    #[test]
    fn the_exhaust_model_in_use_follows_the_definition() {
        let mut e = Engine::new(fv(EngineDef::single()), 1000.0, 1);
        run(&mut e, 0.01, &Controls::default());
        assert_eq!(e.exhaust_model(), Some(ExhaustModel::Fv));
        let mut e = Engine::new(EngineDef::single(), 1000.0, 1);
        run(&mut e, 0.01, &Controls::default());
        assert_eq!(e.exhaust_model(), Some(ExhaustModel::Waveguide));
    }

    #[test]
    fn fv_exhaust_engine_idles_and_makes_comparable_torque() {
        let mut e = Engine::new(fv(EngineDef::lfa_v10()), 1000.0, 1);
        let xs = run(&mut e, 2.0, &Controls::default());
        assert!(xs.iter().all(|x| x.is_finite()));
        assert!((500.0..2500.0).contains(&e.rpm()), "idle {}", e.rpm());
        let torque = |d: EngineDef| {
            let mut e = Engine::new(d, 6800.0, 1);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(6800.0),
                ..Controls::default()
            };
            run(&mut e, 0.8, &c);
            e.torque_nm()
        };
        let (wg, fvt) = (
            torque(EngineDef::lfa_v10()),
            torque(fv(EngineDef::lfa_v10())),
        );
        assert!(
            (fvt / wg - 1.0).abs() < 0.25,
            "waveguide {wg} N·m vs fv {fvt} N·m"
        );
    }

    #[test]
    fn fv_exhaust_is_free_of_sample_oscillation_and_vacuum() {
        let mut e = Engine::new(fv(EngineDef::single()), 3000.0, 1);
        let c = Controls {
            throttle: 0.0,
            hold_rpm: Some(3000.0),
            ..Controls::default()
        };
        run(&mut e, 0.3, &c);
        let mut worst_p = f64::MAX;
        let mut xs = Vec::new();
        for _ in 0..(0.1 / DT) as usize {
            xs.push(e.step(DT, &c));
            worst_p = worst_p.min(ATM_PA + e.exhaust_port_gauge(0));
        }
        assert!(worst_p > 0.0, "port {worst_p}");
        assert!(xs.iter().all(|x| x.is_finite()));
    }

    #[test]
    fn the_throttle_plate_takes_a_tenth_of_a_second_to_open() {
        let mut e = Engine::new(EngineDef::inline4(), 3000.0, 1);
        for _ in 0..(0.05 / DT) as usize {
            e.plate_step(1.0, DT);
        }
        assert_relative_eq!(e.plate, 0.5, max_relative = 1e-3);
        for _ in 0..(0.06 / DT) as usize {
            e.plate_step(1.0, DT);
        }
        assert_eq!(e.plate, 1.0);
        // and back down at the same speed (the dashpot then holds the last few percent)
        for _ in 0..(0.05 / DT) as usize {
            e.plate_step(0.0, DT);
        }
        assert_relative_eq!(e.plate, 0.5, max_relative = 1e-3);
    }

    #[test]
    fn the_dashpot_lets_the_throttle_close_slowly() {
        // Lifting off WOT, the plate is caught at 3 % of its travel, 1 − cos(0.03·π/2) =
        // 1.11013e-3 of its area, and closes from there with τ = 1 s: e^−1 = 0.368 of the hold
        // after 1 s. Pressing again opens it at once.
        let mut e = Engine::new(EngineDef::inline4(), 3000.0, 1);
        let full = e.throttle_area(1.0);
        let idle = e.throttle_area(0.0);
        let wot = Controls {
            throttle: 1.0,
            hold_rpm: Some(3000.0),
            ..Controls::default()
        };
        run(&mut e, 0.1, &wot);
        e.dashpot_step(0.0, DT);
        let held = e.throttle_area(0.0);
        assert_relative_eq!(held, idle + 1.11013e-3 * full, max_relative = 1e-3);
        for _ in 0..(1.0 / DT) as usize {
            e.dashpot_step(0.0, DT);
        }
        assert_relative_eq!(
            e.throttle_area(0.0),
            idle + 1.11013e-3 * 0.3679 * full,
            max_relative = 1e-3
        );
        e.dashpot_step(1.0, DT);
        assert_relative_eq!(e.throttle_area(1.0), full, max_relative = 1e-9);
    }

    /// The LFA held at 8000 rpm, at full throttle for a second and then lifted off for
    /// `lift_s`: (combustions, afterburn heat J) over the last 0.5 s at WOT, then over each
    /// 0.25 s of the lift-off.
    fn lift_off(lift_s: f64) -> ((u64, f64), Vec<(u64, f64)>) {
        let mut e = Engine::new(EngineDef::lfa_v10(), 8000.0, 1);
        let hold = |throttle| Controls {
            throttle,
            hold_rpm: Some(8000.0),
            ..Controls::default()
        };
        run(&mut e, 1.0, &hold(1.0));
        let window = |e: &mut Engine, s: f64, t: f64| {
            let (n, q) = (e.combustions(), e.afterburn_j());
            run(e, s, &hold(t));
            (e.combustions() - n, e.afterburn_j() - q)
        };
        let wot = window(&mut e, 0.5, 1.0);
        let lift = (0..(lift_s / 0.25) as usize)
            .map(|_| window(&mut e, 0.25, 0.0))
            .collect();
        (wot, lift)
    }

    #[test]
    fn a_lift_off_fires_on_the_port_film_for_a_while() {
        // Aquino's x–τ (Heywood §7.6.3): the fuel cut stops the injection, not the fuel. The film
        // the port walls hold gives back e·film each intake, so the cylinders keep firing for a
        // while, leaner and leaner, and then stop. A cut that stopped the fuel at once fired none.
        let (_, lift) = lift_off(3.0);
        assert!(
            lift[0].0 > 20,
            "the film fires nothing after the lift-off: {lift:?}"
        );
        assert!(
            lift[lift.len() - 1].0 < lift[0].0 / 4,
            "the film never runs dry: {lift:?}"
        );
    }

    #[test]
    fn a_lift_off_afterburns_in_the_exhaust_and_steady_wot_does_not() {
        // A flame too slow to finish before the exhaust valve opens, or a charge too lean to
        // take, sends unburnt mixture into a primary still above 873 K, where it burns (Heywood
        // §11.6.3): the pops of a lift-off. At steady full throttle every flame finishes.
        let (wot, lift) = lift_off(1.0);
        assert!(wot.1 < 1.0, "afterburn at steady WOT: {} J", wot.1);
        let total: f64 = lift.iter().map(|w| w.1).sum();
        assert!(total > 10.0, "no afterburn on the lift-off: {lift:?}");
    }

    #[test]
    fn heat_in_a_primary_warms_and_expands_its_gas() {
        // 100 J in 1e-3 kg over 1e-4 s: 100/(1e-3·1004.5) = 99.552 K; c_p·T_ref = c²/(γ − 1)
        // = 600²/0.4 = 9e5, so the source is 1e6/9e5 = 1.11111 (hand)
        let (rise, source) = primary_heat(100.0, 1e-3, 1e-4);
        assert!((rise - 99.552).abs() < 1e-3, "{rise}");
        assert!((source - 1.111_111).abs() < 1e-6, "{source}");
    }

    #[test]
    fn a_flame_releases_the_fuel_its_air_can_burn() {
        // lean 1e-5 kg × 44e6 × 0.96 × 1.02 = 430.848 J; rich 2e-5 kg in 1.47e-4 kg air burns
        // 1e-5: 422.4 J (hand)
        assert!((burn_energy(1e-5, 3e-4, 1.02) - 430.848).abs() < 1e-9);
        assert!((burn_energy(2e-5, 1.47e-4, 1.0) - 422.4).abs() < 1e-9);
    }

    /// Fuel still held anywhere in `e`, kg: the charges awaiting their spark, the flames'
    /// unreleased share, the gas leaving the cylinders and the primaries.
    fn fuel_held(e: &Engine) -> f64 {
        e.cyl
            .iter()
            .map(|c| {
                let flame = c.burn.as_ref().map_or(0.0, |b| b.unburnt().fuel_kg);
                c.fuel_kg + flame + c.slip.fuel_kg + c.port_mix.fuel_kg()
            })
            .sum()
    }

    #[test]
    fn every_kilogram_of_fuel_is_accounted_for() {
        // Mass balance through a pull, a lift-off and the limiter: what the ports delivered
        // is burnt in the cylinders, burnt in the primaries, out of the primaries, or still held
        for d in [EngineDef::lfa_v10(), EngineDef::inline4()] {
            let top = d.redline_rpm;
            let mut e = Engine::new(d, 3000.0, 1);
            for (t, s) in [(1.0, 1.5), (0.0, 1.5), (1.0, 1.0)] {
                let c = Controls {
                    throttle: t,
                    ..Controls::default()
                };
                run(&mut e, s, &c);
            }
            assert!(
                e.rpm() > 0.9 * top,
                "never reached the limiter: {}",
                e.rpm()
            );
            let l = e.fuel_ledger;
            let out = l.burnt + l.afterburnt + l.exited + fuel_held(&e);
            assert!(
                l.into_cylinders > 0.0 && l.afterburnt > 0.0 && l.exited > 0.0,
                "{l:?}"
            );
            assert!(
                (out / l.into_cylinders - 1.0).abs() < 1e-9,
                "{}: {l:?}, held {}",
                e.def.name,
                fuel_held(&e)
            );
        }
    }

    #[test]
    fn a_film_of_no_time_constant_holds_no_fuel() {
        // τ = 0 disables the film: a cut delivers nothing at all
        let mut d = EngineDef::lfa_v10();
        d.intake.film_tau_s = 0.0;
        let mut e = Engine::new(d, 8000.0, 1);
        let hold = |throttle| Controls {
            throttle,
            hold_rpm: Some(8000.0),
            ..Controls::default()
        };
        run(&mut e, 0.5, &hold(1.0));
        run(&mut e, 0.05, &hold(0.0));
        let fed = e.fuel_ledger.into_cylinders;
        run(&mut e, 0.25, &hold(0.0));
        assert_eq!(e.fuel_ledger.into_cylinders, fed);
        assert!(e.cyl.iter().all(|c| c.film.film_kg == 0.0));
    }

    #[test]
    fn road_presets_carry_close_coupled_catalysts() {
        // every road car has catalysts: one per branch right after its collector, of about the
        // branch's swept volume (the sizing rule of `exhaust::road_exhaust`), 0.13 m long. The
        // LFA's own, by Okamoto et al. (SAE 2011-01-2024): a front and a rear metal-support
        // brick per bank ("less cell number"), in one can with a waist between them and cones
        // at both ends (Fig. 19). From that drawing against its 70 mm outlet pipe: can Ø 112 mm,
        // waist 0.8 of it, bricks fitted at 80 mm long (2026-11-26, the user: fit within ±20 %
        // of the drawing to the recordings' orders); the can and the pipe after it still reach
        // the sub muffler 0.63 m from the collector.
        let lfa = EngineDef::lfa_v10();
        let path = &lfa.exhaust.after_collector;
        let bricks: Vec<_> = path
            .iter()
            .filter_map(|s| match s {
                crate::exhaust::Segment::Catalyst {
                    length_m,
                    diameter_m,
                    cells_per_in2,
                    wall_m,
                } => Some((*length_m, *diameter_m, *cells_per_in2, *wall_m)),
                _ => None,
            })
            .collect();
        assert_eq!(bricks, vec![(0.08, 0.112, 200.0, 0.000_05); 2]);
        let to_sub: f64 = path
            .iter()
            .take_while(|s| !matches!(s, crate::exhaust::Segment::Muffler { .. }))
            .map(|s| match s {
                crate::exhaust::Segment::Pipe { length_m, .. }
                | crate::exhaust::Segment::Catalyst { length_m, .. } => *length_m,
                _ => 0.0,
            })
            .sum();
        assert!((to_sub - 0.63).abs() < 1e-9, "{to_sub}");
        for d in [
            EngineDef::inline4(),
            EngineDef::honda_k20a(),
            EngineDef::flatplane_v8(),
            EngineDef::crossplane_v8(),
        ] {
            // first after its downpipe
            assert!(
                matches!(
                    road_path(&d)
                        .0
                        .iter()
                        .find(|s| !matches!(s, crate::exhaust::Segment::Pipe { .. })),
                    Some(crate::exhaust::Segment::Catalyst { .. })
                ),
                "{}",
                d.name
            );
        }
    }

    #[test]
    fn a_mixture_whose_flame_cannot_propagate_misfires() {
        // Metghalchi–Keck's S_L0 = 0.2758 − 0.7834(φ − 1.13)² falls to zero at φ = 0.537 and
        // 1.723 (hand): there the flame has no speed and its angles no finite ratio
        let g = EngineDef::lfa_v10().geometry;
        let at = |phi: f64| flame_ratio(&g, 15.0, (1e5, 350.0), 1.0, 4e-4, (phi, 0.08));
        assert!(at(1.0).is_finite());
        assert!(at(0.6).is_finite());
        assert!(!at(0.5).is_finite(), "{}", at(0.5));
        assert!(!at(1.8).is_finite(), "{}", at(1.8));
    }

    #[test]
    fn overrun_cuts_fuel_above_the_threshold_only() {
        // Deceleration fuel cut-off: closed throttle above `overrun_fuel_cut_rpm` → no combustion;
        // at idle (below it) the engine keeps firing.
        let fires = |rpm: f64, throttle: f64| {
            let mut e = Engine::new(EngineDef::inline4(), rpm, 1);
            let c = Controls {
                throttle,
                hold_rpm: Some(rpm),
                ..Controls::default()
            };
            run(&mut e, 0.2, &c);
            let n = e.combustions();
            run(&mut e, 0.3, &c);
            e.combustions() - n
        };
        assert_eq!(fires(4000.0, 0.0), 0, "overrun at 4000 rpm must not fire");
        assert!(fires(900.0, 0.0) > 5, "idle keeps firing");
        assert!(fires(4000.0, 0.3) > 30, "on throttle it fires");
        let mut d = EngineDef::inline4();
        d.overrun_fuel_cut_rpm = 0.0;
        let mut e = Engine::new(d, 4000.0, 1);
        let c = Controls {
            hold_rpm: Some(4000.0),
            ..Controls::default()
        };
        run(&mut e, 0.3, &c);
        assert!(e.combustions() > 20, "0 disables the cut");
    }

    #[test]
    fn the_valve_jets_hiss_through_the_fv_exhaust_too() {
        // The valves' mixing noise rides down the primaries in both exhaust models. With every
        // other random source off, an engine held at speed repeats every cycle; the jets' hiss
        // is what does not: the energy of x(t) − x(t + one cycle) must rise with them on the FV
        // exhaust as it does on the waveguide.
        let aperiodic = |model: ExhaustModel, jet: f64| {
            let mut d = EngineDef::inline4();
            d.exhaust.model = model;
            let s = &mut d.sound;
            (s.flow_noise, s.block, s.mechanical, s.combustion_jitter) = (0.0, 0.0, 0.0, 0.0);
            (s.duct_flow, s.silencer_flow) = (0.0, 0.0);
            (s.main_bearings, s.piston_slap) = (0.0, 0.0);
            // still air: the wind's turbulence would make every cycle differ too
            s.wind_friction_m_s = 0.0;
            s.valve_jet = jet;
            let rpm = 6000.0;
            let mut e = Engine::new(d, rpm, 1);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(rpm),
                ..Controls::default()
            };
            run(&mut e, 0.3, &c);
            let x = run(&mut e, 0.2, &c);
            let cycle = (120.0 / rpm / DT).round() as usize;
            x.windows(cycle + 1)
                .map(|w| (w[cycle] - w[0]).powi(2))
                .sum::<f64>()
        };
        // and at about the same level: the same jets through the same pipes. ±6 dB: the ports'
        // gas states differ between the models, and in the waveguide the hiss rides on pulses
        // that steepen (`waveguide::DelayLine::nonlinear`), which squeeze it, while the FV
        // exhaust carries its jets through a parallel linear net — measured 3.6 dB apart
        // (2026-10-26; the waveguide without jets repeats to 5e-6 of that)
        let (wg, fv) = (
            aperiodic(ExhaustModel::Waveguide, 1.0),
            aperiodic(ExhaustModel::Fv, 1.0),
        );
        let apart = 10.0 * (fv / wg).log10();
        assert!(
            apart.abs() < 6.0,
            "FV hiss {apart:+.1} dB from the waveguide's"
        );
        for model in [ExhaustModel::Waveguide, ExhaustModel::Fv] {
            let gain = 10.0 * (aperiodic(model, 1.0) / aperiodic(model, 0.0)).log10();
            assert!(
                gain > 6.0,
                "{model:?}: the valve jets add {gain:.1} dB of hiss"
            );
        }
    }

    #[test]
    fn a_motored_fv_exhaust_repeats_every_cycle() {
        // Held speed, fuel cut, no random source: the engine is a periodic system, so what it
        // radiates must repeat from one cycle to the next. Before the open end's inflow was
        // isentropic from the atmosphere, the tail's flow reversals (~600 a second on the LFA's
        // overrun) left it 0.49–0.81 correlated and 10 dB over full power.
        for d in [EngineDef::inline4(), EngineDef::lfa_v10()] {
            let mut d = fv(d);
            let s = &mut d.sound;
            (s.flow_noise, s.block, s.mechanical, s.intake) = (0.0, 0.0, 0.0, 0.0);
            (s.valve_jet, s.combustion_jitter) = (0.0, 0.0);
            // the impacts strike random points and the duct noise is noise: random sources too
            (s.piston_slap, s.main_bearings, s.duct_flow) = (0.0, 0.0, 0.0);
            let rpm = 0.85 * d.redline_rpm;
            let mut e = Engine::new(d, rpm, 1);
            let c = Controls {
                throttle: 0.0,
                hold_rpm: Some(rpm),
                ..Controls::default()
            };
            run(&mut e, 1.0, &c);
            let x = run(&mut e, 0.4, &c);
            let cycle = 120.0 / rpm / DT;
            let at = |k: usize| &x[(k as f64 * cycle) as usize..][..cycle as usize];
            let n = (x.len() as f64 / cycle) as usize - 1;
            let corr = |a: &[f64], b: &[f64]| {
                let m = |v: &[f64]| v.iter().sum::<f64>() / v.len() as f64;
                let (ma, mb) = (m(a), m(b));
                let cov: f64 = a.iter().zip(b).map(|(x, y)| (x - ma) * (y - mb)).sum();
                let va: f64 = a.iter().map(|x| (x - ma).powi(2)).sum();
                let vb: f64 = b.iter().map(|y| (y - mb).powi(2)).sum();
                cov / (va * vb).sqrt()
            };
            let mean = (0..n - 1).map(|k| corr(at(k), at(k + 1))).sum::<f64>() / (n - 1) as f64;
            assert!(
                mean > 0.95,
                "{}: cycle-to-cycle correlation {mean:.3}",
                e.def.name
            );
        }
    }

    #[test]
    fn fv_exhaust_survives_sustained_overrun_at_high_rpm() {
        // Regression: closed throttle at 7000 rpm drove FV cells into near-vacuum with
        // |u| + c beyond the fixed step's CFL limit; a primary reached 1000 bar after 0.4 s.
        let mut e = Engine::new(fv(EngineDef::lfa_v10()), 7000.0, 1);
        let c = Controls {
            hold_rpm: Some(7000.0),
            ..Controls::default()
        };
        let xs = run(&mut e, 0.6, &c);
        assert!(xs.iter().all(|x| x.is_finite()));
        let worst = (0..10)
            .map(|i| e.cylinder(i).pressure_pa)
            .fold(0.0, f64::max);
        assert!(worst < 50e5, "cylinder at {worst} Pa while motoring");
    }

    #[test]
    fn idle_air_opens_with_speed_on_overrun() {
        // 0.0015 of the bore up to 1500 rpm; at 7000 rpm with injection cut,
        // 7000/1500 × 0.0015 = 0.007 (hand); fuelled, it stays the idle bypass
        let full = 1.00531e-3;
        let e = Engine::new(single_with_screw(), 900.0, 1);
        assert_relative_eq!(e.throttle_area(0.0), 0.0015 * full, max_relative = 1e-5);
        let mut e = Engine::new(single_with_screw(), 7000.0, 1);
        assert_relative_eq!(e.throttle_area(0.0), 0.0015 * full, max_relative = 1e-5);
        e.overrun_cut = true;
        assert_relative_eq!(e.throttle_area(0.0), 0.007 * full, max_relative = 1e-5);
        assert_relative_eq!(e.throttle_area(1.0), full, max_relative = 1e-5);
    }

    #[test]
    fn overrun_manifold_pressure_stays_realistic() {
        // Regression: closed throttle at 7000 rpm pulled the manifold to 0.06 bar (fixed idle air,
        // 8× the pumping of idle), driving violent exhaust reversion. ECUs open the idle valve on
        // deceleration (dashpot): real overrun MAP ≈ 0.2–0.3 bar.
        for def in [EngineDef::inline4(), EngineDef::lfa_v10()] {
            let mut e = Engine::new(def.clone(), 7000.0, 1);
            let c = Controls {
                hold_rpm: Some(7000.0),
                ..Controls::default()
            };
            run(&mut e, 0.5, &c);
            let map = e.plenum_pressure_pa() / 1e5;
            assert!(
                (0.12..0.45).contains(&map),
                "{}: overrun MAP {map:.3} bar",
                def.name
            );
        }
    }

    #[test]
    fn the_fv_exhaust_keeps_its_waves_between_steps() {
        // The FV network is built once and carries the pulses: its tailpipe makes sound comparable
        // to the waveguide's (a network rebuilt every step would sit at rest and stay silent).
        let rms = |d: EngineDef| {
            let mut e = Engine::new(d, 4000.0, 1);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(4000.0),
                ..Controls::default()
            };
            run(&mut e, 0.3, &c);
            let xs = run(&mut e, 0.1, &c);
            (xs.iter().map(|x| x * x).sum::<f64>() / xs.len() as f64).sqrt()
        };
        let (wg, fv_rms) = (rms(EngineDef::inline4()), rms(fv(EngineDef::inline4())));
        assert!(fv_rms > 0.2 * wg, "fv {fv_rms} vs waveguide {wg}");
        // and the port gauge reads those waves: blowdown pulses of tens of kPa at WOT
        let mut e = Engine::new(fv(EngineDef::inline4()), 4000.0, 1);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(4000.0),
            ..Controls::default()
        };
        run(&mut e, 0.2, &c);
        let mut peak: f64 = 0.0;
        for _ in 0..(0.03 * 192_000.0) as usize {
            e.step(1.0 / 192_000.0, &c);
            peak = peak.max(e.exhaust_port_gauge(0));
        }
        assert!(
            (10_000.0..300_000.0).contains(&peak),
            "port gauge peak {peak} Pa"
        );
    }

    #[test]
    fn a_resting_fv_port_reads_atmospheric() {
        let mut e = Engine::new(fv(EngineDef::single()), 0.0, 1);
        let c = Controls {
            ignition: false,
            ..Controls::default()
        };
        run(&mut e, 0.001, &c);
        let g = e.exhaust_port_gauge(0);
        assert!(g.abs() < 2000.0, "gauge {g} Pa");
    }

    #[test]
    fn the_reverse_cd_ratio_leaves_forward_exhaust_flow_alone() {
        // At WOT the exhaust flow is forward: throttling only the reverse flow barely moves torque
        // (throttling the forward flow too would raise pumping losses by several percent).
        let torque = |ratio: f64| {
            let mut d = EngineDef::inline4();
            d.exhaust_reverse_cd_ratio = ratio;
            let mut e = Engine::new(d, 6000.0, 1);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(6000.0),
                ..Controls::default()
            };
            run(&mut e, 0.5, &c);
            e.torque_nm()
        };
        let (full, half) = (torque(1.0), torque(0.4));
        assert!((half / full - 1.0).abs() < 0.02, "{half} vs {full}");
    }

    #[test]
    fn reverse_flow_through_the_exhaust_valve_is_throttled() {
        // Same overrun state, reverse-flow Cd ratio 1.0 vs 0.5: reversion mass into the cylinders
        // over the exhaust valve drops (choked inflow ∝ area); forward flow is unaffected.
        let reverted = |ratio: f64, model: ExhaustModel| {
            let mut d = EngineDef::inline4();
            d.exhaust_reverse_cd_ratio = ratio;
            d.exhaust.model = model;
            let mut e = Engine::new(d, 6000.0, 1);
            let c = Controls {
                hold_rpm: Some(6000.0),
                ..Controls::default()
            };
            run(&mut e, 0.3, &c);
            let before = e.exhaust_reversion_kg();
            run(&mut e, 0.2, &c);
            e.exhaust_reversion_kg() - before
        };
        for model in [ExhaustModel::Waveguide, ExhaustModel::Fv] {
            let (full, half) = (reverted(1.0, model), reverted(0.5, model));
            assert!(full > 0.0, "{model:?}: no reversion measured");
            assert!(half < 0.8 * full, "{model:?}: {half} vs {full}");
        }
    }

    /// Output of an inline-4 held at `rpm` with only the given texture levels (jitter and reverb
    /// off), 0.2 s after settling.
    fn textured(flow: f64, intake: f64, mech: f64, rpm: f64, throttle: f64) -> Vec<f64> {
        let mut d = EngineDef::inline4();
        d.sound = crate::sound::SoundDef {
            flow_noise: flow,
            intake,
            mechanical: mech,
            combustion_jitter: 0.0,
            reverb: 0.0,
            leveling: 0.0,
            ..crate::sound::SoundDef::default()
        };
        let mut e = Engine::new(d, rpm, 1);
        let c = Controls {
            throttle,
            hold_rpm: Some(rpm),
            ..Controls::default()
        };
        run(&mut e, 0.3, &c);
        // the layers' own signal, before radiation turns it into pressure at the listener
        (0..(0.2 / DT) as usize)
            .map(|_| {
                e.step(DT, &c);
                e.texture_signal
            })
            .collect()
    }

    /// The LFA held at 6000 rpm, full throttle, with `snd`: (audio, texture signal) per step.
    fn heard_with(snd: crate::sound::SoundDef) -> (Vec<f64>, Vec<f64>) {
        let mut d = EngineDef::lfa_v10();
        d.sound = snd;
        let mut e = Engine::new(d, 6000.0, 1);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(6000.0),
            ..Controls::default()
        };
        run(&mut e, 0.2, &c);
        (0..(0.1 / DT) as usize)
            .map(|_| (e.step(DT, &c), e.texture_signal))
            .unzip()
    }

    #[test]
    fn the_jets_add_to_the_sound_in_proportion_to_their_level() {
        // flow_noise only scales the jets' pressure at the listener (the gas does not hear it):
        // with the same seed, the sound at level 2 minus the sound at 0 is exactly twice the
        // sound at level 1 minus it, and not nothing
        let at = |k: f64| {
            heard_with(crate::sound::SoundDef {
                flow_noise: k,
                ..crate::sound::SoundDef::default()
            })
            .0
        };
        let (a0, a1, a2) = (at(0.0), at(1.0), at(2.0));
        let (_, one) = mean_rms_of_difference(&a1, &a0);
        let (_, two) = mean_rms_of_difference(&a2, &a0);
        assert!(one > 1e-6, "no jets: {one}");
        assert_relative_eq!(two, 2.0 * one, max_relative = 1e-9);
    }

    #[test]
    fn a_merged_exhaust_blows_one_jet_through_its_outlets() {
        // The LFA's banks join before the rear muffler and leave through its three 80 mm tips
        // together (JP 2008-169751 A, Figs. 1–5): one jet of the tips' summed area carries both
        // banks' flow. Continuity, u = ṁ/(ρA) in the gas leaving the tail (the pipes' heat
        // balance, ρ = p_a/(RT)), gives its speed from the whole engine's exhaust flow, and SAE
        // ARP876 (Stone) its level from that speed, area and density; the listener's tail sources
        // share its power. A jet of the whole area on each bank, at one bank's flow through its
        // own 70 mm pipe, was 6 dB louder (2026-11-24).
        let rpm = 6000.0;
        let run_at = |k: f64| {
            let mut d = EngineDef::lfa_v10();
            d.sound = crate::sound::SoundDef {
                flow_noise: k,
                ..crate::sound::SoundDef::default()
            };
            let mut e = Engine::new(d, rpm, 1);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(rpm),
                ..Controls::default()
            };
            run(&mut e, 0.3, &c);
            let out: Vec<f64> = (0..(0.5 / DT) as usize).map(|_| e.step(DT, &c)).collect();
            (out, e)
        };
        let (quiet, _) = run_at(0.0);
        let (loud, e) = run_at(1.0);
        let (_, jets) = mean_rms_of_difference(&loud, &quiet);
        let heard = 20.0 * (jets / 20e-6).log10();
        // three 80 mm tips: 15 080 mm², the bore of one jet of that area 138.6 mm
        let area = 3.0 * std::f64::consts::PI * 0.25 * 0.080 * 0.080;
        let bore = 0.080 * 3f64.sqrt();
        let t_k = e.tail_k.iter().sum::<f64>() / e.tail_k.len() as f64;
        let rho = crate::units::ATM_PA / (crate::gas::R_AIR * t_k);
        let u = e.tail_mean_flow.iter().sum::<f64>() / (rho * area);
        let distances = e.listener.as_ref().map(|(_, l)| l.distances().to_vec());
        let distances = distances.expect("a listener");
        let power: f64 = distances
            .iter()
            .map(|&r| 10f64.powf(0.1 * crate::jet_noise::jet_oaspl_db(u, bore, rho, r)))
            .sum::<f64>()
            / distances.len() as f64;
        let expected = 10.0 * power.log10();
        assert!(
            (heard - expected).abs() < 1.5,
            "jets {heard:.1} dB, one jet of the tips {expected:.1} dB (u {u:.1} m/s, {t_k:.0} K)"
        );
    }

    #[test]
    fn the_lfas_tips_blow_jets_of_their_own_bore() {
        // Three 80 mm tips are three jets of 80 mm at the shared speed, not one of their summed
        // area (138.6 mm): the same power (∝ area, SAE ARP876), its spectrum peaking at
        // St·u/d (St 0.2) of an 80 mm jet, √3 higher. The jets' sound (with less without) holds
        // more around the 80 mm jet's peak than around the 138.6 mm one's.
        let rpm = 6000.0;
        let run_at = |k: f64| {
            let mut d = EngineDef::lfa_v10();
            d.sound = crate::sound::SoundDef {
                flow_noise: k,
                ..crate::sound::SoundDef::default()
            };
            let mut e = Engine::new(d, rpm, 1);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(rpm),
                ..Controls::default()
            };
            run(&mut e, 0.3, &c);
            let out: Vec<f64> = (0..(0.5 / DT) as usize).map(|_| e.step(DT, &c)).collect();
            (out, e)
        };
        let (quiet, _) = run_at(0.0);
        let (loud, e) = run_at(1.0);
        let jets: Vec<f64> = loud.iter().zip(&quiet).map(|(a, b)| a - b).collect();
        // mean square within a sixth of an octave of `f`, Goertzel bins every 5 Hz
        let around = |f: f64| -> f64 {
            let (mut g, mut sum) = (f / 2f64.powf(1.0 / 6.0), 0.0);
            while g < f * 2f64.powf(1.0 / 6.0) {
                let w = 2.0 * std::f64::consts::PI * g * DT;
                let (mut s1, mut s2) = (0.0, 0.0);
                for &v in &jets {
                    let s0 = v + 2.0 * w.cos() * s1 - s2;
                    s2 = s1;
                    s1 = s0;
                }
                sum += s1 * s1 + s2 * s2 - 2.0 * w.cos() * s1 * s2;
                g += 5.0;
            }
            sum
        };
        let u = e.tail_u_mean[0];
        let (tip, summed) = (0.2 * u / 0.080, 0.2 * u / 0.138_564);
        let (at_tip, at_summed) = (around(tip), around(summed));
        assert!(
            at_tip > at_summed,
            "u {u:.0} m/s: around {tip:.0} Hz {:.1} dB, around {summed:.0} Hz {:.1} dB",
            10.0 * at_tip.log10(),
            10.0 * at_summed.log10()
        );
    }

    #[test]
    fn the_texture_radiates_like_a_monopole_from_the_tails() {
        // The intake layer's share of the sound (level 1 minus level 0) is the shared
        // radiation of its share of the texture signal: a monopole, p ∝ dQ/dt with a positive
        // constant, so it follows the signal's rate of change with the same polarity.
        let quiet = crate::sound::SoundDef {
            flow_noise: 0.0,
            intake: 0.0,
            ..crate::sound::SoundDef::default()
        };
        let (a0, t0) = heard_with(quiet.clone());
        let (a1, t1) = heard_with(crate::sound::SoundDef {
            intake: 1.0,
            ..quiet
        });
        let heard: Vec<f64> = a1.iter().zip(&a0).map(|(x, y)| x - y).collect();
        let rate: Vec<f64> = t1
            .iter()
            .zip(&t0)
            .map(|(x, y)| x - y)
            .collect::<Vec<_>>()
            .windows(2)
            .map(|w| w[1] - w[0])
            .collect();
        // the listener's delay shifts it; take the best lag within 30 ms
        let corr = |lag: usize| {
            let (x, y) = (&heard[lag + 1..], &rate[..rate.len() - lag]);
            let n = x.len().min(y.len());
            let dot: f64 = (0..n).map(|i| x[i] * y[i]).sum();
            let nx: f64 = x[..n].iter().map(|v| v * v).sum::<f64>().sqrt();
            let ny: f64 = y[..n].iter().map(|v| v * v).sum::<f64>().sqrt();
            dot / (nx * ny)
        };
        let best = (0..(0.03 / DT) as usize).map(corr).fold(f64::MIN, f64::max);
        assert!(best > 0.9, "best correlation {best}");
    }

    fn mean_rms_of_difference(a: &[f64], b: &[f64]) -> (f64, f64) {
        let d: Vec<f64> = a.iter().zip(b).map(|(x, y)| x - y).collect();
        let m = d.iter().sum::<f64>() / d.len() as f64;
        (
            m,
            (d.iter().map(|v| (v - m).powi(2)).sum::<f64>() / d.len() as f64).sqrt(),
        )
    }

    #[test]
    fn the_jets_blow_at_the_mean_flow_the_engine_pushes_out() {
        // The tail's mean exit velocity is mass continuity, ṁ/(ρA): a 2.0 L at 5000 rpm WOT
        // with η_v ≈ 0.9 breathes 2.0e-3·0.9·1.18·5000/120 = 0.0885 kg/s of air, + fuel/14.7
        // = 0.094 kg/s, out through 50 mm (A = 1.963e-3 m²) at 622 K (ρ = 0.567): 84 m/s. The
        // waveguide's own DC is not a flow (a lossy or reflecting line does not conserve it).
        let mut e = Engine::new(EngineDef::inline4(), 5000.0, 1);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(5000.0),
            ..Controls::default()
        };
        run(&mut e, 0.5, &c);
        let n = (0.2 / DT) as usize;
        let mut u = 0.0;
        for _ in 0..n {
            e.step(DT, &c);
            u += e.tail_exit_velocity()[0] / n as f64;
        }
        assert!((70.0..100.0).contains(&u), "mean exit velocity {u} m/s");
    }

    /// Brake torque and the tail's exit velocities of an inline-4 at 5000 rpm WOT with a tail
    /// of `d` metres.
    fn with_tail(d: f64) -> (f64, Vec<f64>) {
        let mut def = EngineDef::inline4();
        *def.exhaust.tail_mut().1 = d;
        let mut e = Engine::new(def, 5000.0, 1);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(5000.0),
            ..Controls::default()
        };
        run(&mut e, 0.6, &c);
        let mut u = Vec::new();
        for _ in 0..(0.2 / DT) as usize {
            e.step(DT, &c);
            u.push(e.tail_exit_velocity()[0]);
        }
        (e.torque_nm(), u)
    }

    #[test]
    fn a_choked_tail_pipe_holds_the_engine_back() {
        // 0.094 kg/s through 15 mm would leave at ~900 m/s: past sonic (c = 500 m/s in the
        // 622 K gas), so the exit chokes — the pressure behind it rises until the sonic flow
        // passes it (p* = 0.528 p₀): ≈ 2.9 bar of backpressure, which costs torque. The exit
        // never blows faster than sound; a 50 mm tail barely notices (≈ 2 kPa).
        let (t50, u50) = with_tail(0.050);
        let (t15, u15) = with_tail(0.015);
        let fastest = u15.iter().cloned().fold(f64::MIN, f64::max);
        assert!(
            fastest <= 1.05 * crate::exhaust::C_TAIL,
            "exit at {fastest} m/s"
        );
        assert!(t15 < 0.8 * t50, "torque {t15} with a 15 mm tail vs {t50}");
        let mean50 = u50.iter().sum::<f64>() / u50.len() as f64;
        assert!(
            (70.0..100.0).contains(&mean50),
            "50 mm mean exit {mean50} m/s"
        );
    }

    #[test]
    fn the_inline4_has_its_own_flywheel() {
        // a car's dual-mass flywheel and clutch, heavier than the single's 0.12 kg·m²
        assert_eq!(EngineDef::inline4().flywheel_inertia_kgm2, 0.15);
    }

    #[test]
    fn the_mean_exhaust_flows_are_the_valves_cycle_averages() {
        // mass conservation over a cycle: what leaves each tail on average is what its cylinders'
        // exhaust valves pass, averaged over exactly whole cycles (5000 rpm: 24 ms per cycle).
        // The running means follow one cycle's window, so they sit within a few percent of it.
        let mut e = Engine::new(EngineDef::inline4(), 5000.0, 1);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(5000.0),
            ..Controls::default()
        };
        run(&mut e, 0.4, &c);
        let cycle = (0.024 / DT).round() as usize;
        let (mut tail, mut cyl0, mut track) = (0.0, 0.0, Vec::new());
        for _ in 0..4 * cycle {
            e.step(DT, &c);
            tail += e.cyl.iter().map(|cs| cs.port_flow).sum::<f64>();
            cyl0 += e.cyl[0].port_flow;
            track.push((e.tail_mean_flow[0], e.cyl_mean_flow[0]));
        }
        let (tail, cyl0) = (tail / (4 * cycle) as f64, cyl0 / (4 * cycle) as f64);
        // four cylinders' pulses overlap: the tail's running mean barely ripples
        for &(t, _) in &track {
            assert!(
                (t / tail - 1.0).abs() < 0.05,
                "tail mean {t} vs {tail} kg/s"
            );
        }
        // one cylinder pulses once a cycle: its running mean ripples, but over whole cycles it
        // averages to the valve's flow
        let c0 = track.iter().map(|p| p.1).sum::<f64>() / track.len() as f64;
        assert!(
            (c0 / cyl0 - 1.0).abs() < 0.01,
            "cylinder mean {c0} vs {cyl0} kg/s"
        );
        let hi = track.iter().map(|p| p.1).fold(f64::MIN, f64::max);
        let lo = track.iter().map(|p| p.1).fold(f64::MAX, f64::min);
        // a one-cycle time constant (24 ms): between pulses the mean decays by at most e^(−1)
        // per cycle, so its ripple stays under a factor e (measured 2.05; at 0.57 cycle, 3.57)
        assert!(hi / lo < std::f64::consts::E, "ripple {hi}/{lo}");
    }

    #[test]
    fn the_tail_jet_swings_with_the_tail_wave_around_its_mean() {
        // u = ū + (s − s̄)/ρc: over whole cycles the swing averages out (the mean exit velocity
        // is the continuity one, Mach ū/c), and it follows the outgoing wave s = ρc·u with slope
        // 1/ρc, ρc = 1.4·101325/500 = 283.71 kg/(m²·s) in the tail's reference gas
        let mut e = Engine::new(EngineDef::inline4_catalyst_only(), 5000.0, 1);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(5000.0),
            ..Controls::default()
        };
        run(&mut e, 0.4, &c);
        let n = 4 * (0.024 / DT).round() as usize;
        let (mut swing, mut wave, mut us, mut mach) = (Vec::new(), Vec::new(), 0.0, 0.0);
        for _ in 0..n {
            e.step(DT, &c);
            let s = e.net.as_ref().unwrap().last_tails()[0];
            // ū this step is the continuity one, c·Mach
            swing.push(e.tail_u[0] - 500.0 * e.tail_mach[0]);
            wave.push(s);
            us += e.tail_u[0];
            mach += e.tail_mach[0];
        }
        let (us, u_bar) = (us / n as f64, 500.0 * mach / n as f64);
        // the wave against its own average over the whole cycles
        let s_bar = wave.iter().sum::<f64>() / n as f64;
        for s in &mut wave {
            *s -= s_bar;
        }
        assert!(
            (us / u_bar - 1.0).abs() < 0.03,
            "mean exit {us} vs ū {u_bar} m/s"
        );
        let cov: f64 = swing.iter().zip(&wave).map(|(u, s)| u * s).sum();
        let var: f64 = wave.iter().map(|s| s * s).sum();
        let slope = cov / var;
        assert!(
            (slope * 283.71 - 1.0).abs() < 0.04,
            "slope {slope} vs 1/283.71"
        );
    }

    #[test]
    fn a_throttled_port_hands_no_gas_hotter_than_its_cylinder_let_out() {
        // at a 0.2 bar manifold the overlap pulls gas back from the primary into the cylinder;
        // the gas the primary receives still comes from the cylinder at or after its exhaust
        // opening, which it leaves no hotter than the cylinder's gas then (it expands as it goes)
        let mut def = EngineDef::inline4_catalyst_only();
        def.exhaust.gas_temperature = true;
        let mut e = Engine::new(def, 3000.0, 1);
        let c = Controls {
            throttle: 0.1,
            hold_rpm: Some(3000.0),
            ..Controls::default()
        };
        run(&mut e, 0.5, &c);
        let (mut t_open, mut n, mut was_open) = (0.0, 0.0, false);
        for _ in 0..(0.04 / DT) as usize {
            e.step(DT, &c);
            let cs = &e.cyl[0];
            let open = cs.port_flow > 0.0;
            if open && !was_open {
                t_open += cs.gas.temperature();
                n += 1.0;
            }
            was_open = open;
        }
        let t_open = t_open / n;
        let port = e.cyl_port_k[0];
        assert!(
            port <= 1.02 * t_open,
            "port {port} K, cylinder at opening {t_open} K"
        );
    }

    #[test]
    fn the_ports_outflow_sets_the_primaries_speed_of_sound() {
        // with the gas temperature on, each port hands its primary the cycle-mean temperature of
        // what it lets out: the enthalpy-weighted mean of the outflow, and the primary's gas
        // lies between its wall's and the port's
        let mut def = EngineDef::inline4();
        def.exhaust.gas_temperature = true;
        let mut e = Engine::new(def, 5000.0, 1);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(5000.0),
            ..Controls::default()
        };
        run(&mut e, 0.4, &c);
        // outflow over the next cycle, measured apart (24 ms at 5000 rpm)
        let (mut h, mut m) = (0.0, 0.0);
        for _ in 0..(0.024 / DT) as usize {
            e.step(DT, &c);
            h += e.cyl[0].port_enthalpy_flow;
            m += e.cyl[0].port_flow.max(0.0);
        }
        let measured = h / m / crate::gas::CP;
        let port = e.cyl_port_k[0];
        assert!(
            (port / measured - 1.0).abs() < 0.03,
            "{port} K vs {measured} K"
        );
        // hot burnt gas, under the adiabatic flame temperature of a stoichiometric hydrocarbon in
        // air from ambient (≈ 2270 K for isooctane; Turns, *An Introduction to Combustion*,
        // Table 2.1) and far over the air
        assert!((800.0..2300.0).contains(&port), "port {port} K");
        while e.friction_age != 0 {
            e.step(DT, &c);
        }
        let net = e.net.as_mut().unwrap();
        // (handed over before this step's means moved on: within a step's change)
        let handed = net.port_temperatures();
        assert_eq!(handed.len(), e.cyl_port_k.len());
        for (h, k) in handed.iter().zip(&e.cyl_port_k) {
            assert!(
                (h / k - 1.0).abs() < 1e-3,
                "{handed:?} vs {:?}",
                e.cyl_port_k
            );
        }
        let c0 = net.gas_sound_speeds()[0];
        let (air, gas) = (
            crate::pipe_heat::sound_speed(crate::pipe_heat::AMBIENT_K),
            crate::pipe_heat::sound_speed(port),
        );
        assert!(
            c0 > air && c0 < gas,
            "primary {c0} m/s between {air} and {gas}"
        );
        assert!(
            (c0 - crate::exhaust::C_PRIMARY).abs() > 1.0,
            "still the fixed speed"
        );
    }

    #[test]
    fn the_exhaust_walls_start_at_the_running_engines_heat() {
        // The first walk sets each wall to its operating point's steady state, so a render does
        // not start with cold pipes: the point the port's measured outflow sets, not the air the
        // port temperature starts from. Hand balance for the inline-4's primary at 5000 rpm,
        // full load (ṁ ≈ 0.025 kg/s through 40 mm, gas ≈ 1000 K): Dittus–Boelter inside,
        // h ≈ 94 W/(m²·K) (Incropera eq. 8.60), against 15 W/(m²·K) and radiation at ε 0.8
        // outside, balances near 765 K.
        let mut def = EngineDef::inline4();
        def.exhaust.gas_temperature = true;
        let mut e = Engine::new(def, 5000.0, 1);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(5000.0),
            ..Controls::default()
        };
        run(&mut e, 0.4, &c);
        let mut pipes = Vec::new();
        assert!(e.probe_exhaust(&mut pipes));
        let wall = pipes[0].wall_k.expect("a wall");
        assert!(wall > 600.0, "primary wall {wall:.0} K");
    }

    #[test]
    fn the_tail_jet_leaves_at_the_tails_gas_temperature() {
        // With the gas temperature on, the jet leaves at the tail's own gas, not the fixed 622 K
        // reference: continuity at the outlet, u = ṁRT/(p_a·A) at low Mach, T the gas the pipes'
        // heat balance leaves at the tail. At full load that is over 650 K: burnt gas near
        // 1000 K from the ports through walls near 750 K (hand balance above; the gas leaves
        // between its inlet and its wall, Incropera eq. 8.42b). Both exhaust models.
        for model in [ExhaustModel::Waveguide, ExhaustModel::Fv] {
            let mut def = EngineDef::inline4();
            def.exhaust.gas_temperature = true;
            def.exhaust.model = model;
            let mut e = Engine::new(def, 5000.0, 1);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(5000.0),
                ..Controls::default()
            };
            run(&mut e, 0.5, &c);
            let t = e.tail_k[0];
            assert!(t > 650.0, "{model:?}: tail gas {t:.0} K");
            let a = e.exit_losses.as_ref().expect("losses").outlet_area;
            let continuity =
                e.tail_mean_flow[0] * crate::gas::R_AIR * t / (crate::units::ATM_PA * a);
            assert!(
                (e.tail_u_mean[0] / continuity - 1.0).abs() < 0.05,
                "{model:?}: jet {:.1} m/s, continuity at {t:.0} K {continuity:.1} m/s",
                e.tail_u_mean[0]
            );
        }
    }

    #[test]
    fn the_engine_hands_its_mean_flows_to_the_exhaust_pipes() {
        // the pipes' friction follows the cycle-mean flows: the net holds what it was last
        // given, refreshed every 64 steps — the cylinders' and the tails' running means
        let mut e = Engine::new(EngineDef::inline4(), 5000.0, 1);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(5000.0),
            ..Controls::default()
        };
        run(&mut e, 0.3, &c);
        while e.friction_age != 0 {
            e.step(DT, &c);
        }
        // (handed over before this step's means moved on: within a step's change)
        let (cyl, tails) = e.net.as_ref().unwrap().mean_flows();
        let close = |a: &[f64], b: &[f64]| {
            a.len() == b.len() && a.iter().zip(b).all(|(x, y)| (x / y - 1.0).abs() < 1e-3)
        };
        assert!(
            close(cyl, &e.cyl_mean_flow),
            "{cyl:?} vs {:?}",
            e.cyl_mean_flow
        );
        assert!(
            close(tails, &e.tail_mean_flow),
            "{tails:?} vs {:?}",
            e.tail_mean_flow
        );
        // a 2.0 L at 5000 rpm WOT breathes ~0.09 kg/s through its one tail
        assert!((0.05..0.15).contains(&tails[0]), "{tails:?}");
    }

    #[test]
    fn an_exhaust_run_in_blocks_elsewhere_gives_the_same_samples_late() {
        // the net behind a block link (here run in order, as a thread would) against the net in
        // the engine: identical samples to the bit, each one `2·block` steps later; flushing gives
        // the rest. A blip midway moves the mean flows the pipes' friction follows; the run ends
        // in the middle of a block.
        for def in [EngineDef::lfa_v10(), EngineDef::inline4()] {
            // linear pipes at fixed speeds: a steepening exhaust or one whose gas follows its
            // walls is never handed off (max_block)
            let mut def = def;
            def.exhaust.steepening = false;
            def.exhaust.gas_temperature = false;
            // the samples compared to the bit: the recording's low cut off, and still air (the
            // wind's delays run on the listener's clock, so late samples meet other eddies)
            def.sound.mic_low_cut_hz = 0.0;
            def.sound.wind_friction_m_s = 0.0;
            let mut a = Engine::new(def.clone(), 3000.0, 1);
            let mut b = Engine::new(def.clone(), 3000.0, 1);
            let n = (0.15 / DT) as usize + 7;
            let c = |k: usize| Controls {
                throttle: if (n / 3..n / 2).contains(&k) {
                    1.0
                } else {
                    0.2
                },
                ..Controls::default()
            };
            // a few steps in place first (the net is built on the first step)
            for k in 0..10 {
                assert_eq!(a.step(DT, &c(k)), b.step(DT, &c(k)));
            }
            let mut block = 0;
            assert!(b.detach_exhaust(|net, max| {
                block = max.min(16);
                Box::new(crate::exhaust::LocalLink::new(net, block))
            }));
            assert!(block >= 8, "{}: block {block}", def.name);
            let lag = 2 * block;
            let mut want = Vec::new();
            let mut got = Vec::new();
            for k in 10..n {
                want.push(a.step(DT, &c(k)));
                got.push(b.step(DT, &c(k)));
            }
            let flushed = b.flush_exhaust(DT, &mut got);
            assert_eq!(flushed, lag, "{}", def.name);
            assert_eq!(got.len(), want.len() + lag);
            for (k, (w, g)) in want.iter().zip(&got[lag..]).enumerate() {
                assert_eq!(w.to_bits(), g.to_bits(), "{} step {k}", def.name);
            }
            assert!(got[..lag].iter().all(|x| *x == 0.0));
            assert_eq!(b.flush_exhaust(DT, &mut got), 0);
            assert_eq!(a.rpm(), b.rpm());
        }
    }

    #[test]
    fn runners_stepped_elsewhere_give_the_same_samples() {
        // half the LFA's ITB runners behind a link (stepped in order here, as a thread would):
        // identical samples step by step, through a blip; then back in place, still identical
        let def = EngineDef::lfa_v10();
        let mut a = Engine::new(def.clone(), 3000.0, 1);
        let mut b = Engine::new(def, 3000.0, 1);
        let n = (0.12 / DT) as usize;
        let c = |k: usize| Controls {
            throttle: if (n / 3..n / 2).contains(&k) {
                1.0
            } else {
                0.2
            },
            ..Controls::default()
        };
        for k in 0..10 {
            assert_eq!(a.step(DT, &c(k)), b.step(DT, &c(k)));
        }
        assert!(b.detach_runners(5, |set| Box::new(crate::intake_fv::LocalRunners::new(set))));
        for k in 10..n {
            assert_eq!(a.step(DT, &c(k)), b.step(DT, &c(k)), "step {k}");
            assert_eq!(a.plenum_pressure_pa(), b.plenum_pressure_pa(), "step {k}");
        }
        let _ = b.end_detached_runners();
        assert!(
            b.intake_net
                .as_ref()
                .is_some_and(|n| n.manifold_pressure() > 0.0)
        );
        assert_eq!(a.rpm(), b.rpm());
    }

    #[test]
    fn an_engine_detached_and_taken_back_runs_as_one_never_detached() {
        // the net and half the runners handed out and straight back (a render block's start and
        // end with nothing in between): the same samples as an engine that kept them
        // a steepening net is never handed off (its waves arrive when their own speed says,
        // not a fixed block later), so the LFA's exhaust goes to the thread only linear
        let mut def = EngineDef::lfa_v10();
        let c = Controls {
            throttle: 0.3,
            ..Controls::default()
        };
        let mut steep = Engine::new(def.clone(), 3000.0, 1);
        for _ in 0..10 {
            steep.step(DT, &c);
        }
        assert!(
            !steep.detach_exhaust(|n, max| {
                Box::new(crate::exhaust::LocalLink::new(n, max.min(16)))
            })
        );
        def.exhaust.steepening = false;
        def.exhaust.gas_temperature = false;
        let mut a = Engine::new(def.clone(), 3000.0, 1);
        let mut b = Engine::new(def, 3000.0, 1);
        for _ in 0..10 {
            a.step(DT, &c);
            b.step(DT, &c);
        }
        assert_eq!(b.cylinders(), 10);
        let (mut net, mut set) = (None, None);
        assert!(b.detach_exhaust(|n, max| {
            assert_eq!(n.valves(), 10);
            net = Some(n.clone());
            Box::new(crate::exhaust::LocalLink::new(n, max.min(16)))
        }));
        assert!(format!("{b:?}").contains("remote exhaust"));
        assert!(b.detach_runners(5, |s| {
            set = Some(s.clone());
            Box::new(crate::intake_fv::LocalRunners::new(s))
        }));
        assert_eq!(b.flush_exhaust(DT, &mut Vec::new()), 0);
        assert!(b.end_detached().is_some());
        assert!(b.end_detached_runners().is_some());
        b.attach_exhaust(net.unwrap());
        b.attach_runners(set.unwrap());
        for k in 0..2000 {
            assert_eq!(a.step(DT, &c), b.step(DT, &c), "step {k}");
        }
        // an engine with a plenum or a 0D intake keeps its runners
        assert!(
            !Engine::new(EngineDef::inline4(), 3000.0, 1)
                .detach_runners(2, |s| Box::new(crate::intake_fv::LocalRunners::new(s)))
        );
    }

    /// Sign flips of cylinder 1's exhaust-valve flow over 0.2 s of the LFA held at idle, stepped
    /// at `fs`, while the valve is open (steps with flow either side).
    fn idle_exhaust_flips(fs: f64) -> (usize, usize) {
        let dt = 1.0 / fs;
        let mut e = Engine::new(EngineDef::lfa_v10(), 1100.0, 1);
        let c = Controls {
            throttle: 0.0,
            hold_rpm: Some(1100.0),
            ..Controls::default()
        };
        for _ in 0..(1.0 / dt) as usize {
            e.step(dt, &c);
        }
        let (mut flips, mut open, mut prev) = (0, 0, 0.0f64);
        for _ in 0..(0.2 / dt) as usize {
            e.step(dt, &c);
            let f = e.cyl[0].port_flow;
            if f != 0.0 && prev != 0.0 {
                open += 1;
                flips += usize::from(f.signum() != prev.signum());
            }
            prev = f;
        }
        (flips, open)
    }

    /// RMS of the second difference ÷ dt² of cylinder 0's exhaust flow over its outflow, idle
    /// LFA held at 1100 rpm, at the physics rate `fs`: the flow's curvature, kg/s³.
    fn idle_outflow_curvature(fs: f64) -> f64 {
        idle_outflow_curvature_of(EngineDef::lfa_v10(), fs)
    }

    fn idle_outflow_curvature_of(def: EngineDef, fs: f64) -> f64 {
        let dt = 1.0 / fs;
        let mut e = Engine::new(def, 1100.0, 1);
        let c = Controls {
            throttle: 0.0,
            hold_rpm: Some(1100.0),
            ..Controls::default()
        };
        for _ in 0..(1.0 / dt) as usize {
            e.step(dt, &c);
        }
        let (mut sum, mut n) = (0.0, 0usize);
        let mut w = [0.0f64; 3];
        for _ in 0..(0.3 / dt) as usize {
            e.step(dt, &c);
            w = [w[1], w[2], e.cyl[0].port_flow];
            if w.iter().all(|f| *f > 0.0) {
                let d2 = (w[2] - 2.0 * w[1] + w[0]) / (dt * dt);
                sum += d2 * d2;
                n += 1;
            }
        }
        assert!(n > 100, "outflow steps: {n}");
        (sum / n as f64).sqrt()
    }

    #[test]
    fn the_valve_flow_is_smooth_through_the_exhaust_stroke_at_a_coarse_step() {
        // At idle the piston pushes the gas out at ~0.01 kg/s over ~140° (21 ms at 1100 rpm): a
        // smooth event curves at about 0.01·(2π/0.021 s)² ≈ 1e3 kg/s³, sharper features up to
        // ~1e4. Where the step switched between the explicit and the implicit exchange it jumped
        // a few per cent from one step to the next, curvature ~6e5 at 96 kHz: 6–24 kHz hiss
        // 13–20 dB over a fine step's in the port flow, and Medium 6 dB from Reference at idle
        for fs in [96_000.0, 192_000.0] {
            let k = idle_outflow_curvature(fs);
            assert!(k < 5e4, "{fs} Hz: {k:.3e} kg/s³");
        }
    }

    #[test]
    fn the_valve_flow_does_not_chatter_at_a_coarse_step() {
        // at idle, near the pressure balance with the piston pushing, the valve's flow is
        // smooth whatever the step: at Low/Medium's 96 kHz it chattered on and off (103 flips in
        // 0.2 s against 5 at 192 kHz, +45 dB of hiss at 5–10 kHz). A real reversal or two per
        // event is physics; the flips per open step must not grow as the step coarsens
        let (fine, open_fine) = idle_exhaust_flips(192_000.0);
        let (coarse, open_coarse) = idle_exhaust_flips(96_000.0);
        let rate = |f: usize, o: usize| f as f64 / o.max(1) as f64;
        assert!(
            rate(coarse, open_coarse) <= 2.0 * rate(fine, open_fine) + 1e-3,
            "96 kHz: {coarse} flips in {open_coarse} steps; 192 kHz: {fine} in {open_fine}"
        );
    }

    #[test]
    fn an_fv_exhaust_is_heard() {
        // the finite-volume exhaust's tails reach the listener as the waveguide's do
        let mut d = EngineDef::inline4();
        d.exhaust.model = ExhaustModel::Fv;
        d.sound.flow_noise = 0.0;
        d.sound.intake = 0.0;
        d.sound.block = 0.0;
        let mut e = Engine::new(d, 3000.0, 1);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(3000.0),
            ..Controls::default()
        };
        run(&mut e, 0.2, &c);
        let x = run(&mut e, 0.1, &c);
        let rms = (x.iter().map(|v| v * v).sum::<f64>() / x.len() as f64).sqrt();
        assert!(rms > 0.05, "{rms} Pa");
    }

    #[test]
    fn the_fv_and_waveguide_exhausts_agree_on_torque_and_loudness() {
        // two models of the same pipes: at 4000 rpm WOT they give the same torque within 2 %
        // (143.6 N·m waveguide, 144.2 FV) and tail levels within a factor of two (4.1 and 2.8 Pa
        // rms; the FV's shocks and losses differ from the linear lines). The valve's momentum
        // flux p + ρu² on the FV's first face, with ρ = γp/a², keeps it there; ρ off by a²
        // makes the FV five times louder
        let at = |model: ExhaustModel| {
            let mut d = EngineDef::inline4();
            d.exhaust.model = model;
            let mut e = Engine::new(d, 4000.0, 1);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(4000.0),
                ..Controls::default()
            };
            run(&mut e, 0.3, &c);
            let n = (0.1 / DT) as usize;
            let (mut tq, mut ss) = (0.0, 0.0);
            for _ in 0..n {
                let x = e.step(DT, &c);
                tq += e.torque_nm();
                ss += x * x;
            }
            (tq / n as f64, (ss / n as f64).sqrt())
        };
        let (tq_w, rms_w) = at(ExhaustModel::Waveguide);
        let (tq_f, rms_f) = at(ExhaustModel::Fv);
        assert_relative_eq!(tq_f, tq_w, max_relative = 0.02);
        assert!(
            rms_f > 0.5 * rms_w && rms_f < 2.0 * rms_w,
            "FV {rms_f} Pa, waveguide {rms_w} Pa"
        );
    }

    /// The Davies scene: the exhaust's own sources alone (FV exhaust, the rule-sized road
    /// silencers of [`crate::exhaust::road_exhaust`], the open end left to the free jet
    /// `sound.flow_noise`), WOT held at `rpm`, the listener's 3 m with the ground under it
    /// (Davies' bench had a floor; in the free field these sit about 4 dB lower, FINDINGS
    /// 2026-11-10). Returns 1 s of the listener signal, spread to 0.25 m by 1/r (+21.6 dB),
    /// the firing frequency, and the mean exit speed of the tail jet, m/s.
    fn davies_scene(mut d: EngineDef, rpm: f64) -> (Vec<f64>, f64, f64) {
        let branches = d.exhaust.groups(d.cylinders).len().max(1);
        let swept = d.displacement_m3() / branches as f64;
        d.exhaust.after_collector = crate::exhaust::road_exhaust(swept, d.exhaust.tail_diameter_m);
        d.exhaust.model = ExhaustModel::Fv;
        let s = &mut d.sound;
        (s.intake, s.block, s.mechanical) = (0.0, 0.0, 0.0);
        (s.piston_slap, s.main_bearings) = (0.0, 0.0);
        // the jet law and Davies' 2nd order: the silencers' own flow noise (Green & Smith) is
        // another source, measured by its own tests
        s.silencer_flow = 0.0;
        s.ground = true;
        let f = rpm / 60.0 * d.cylinders as f64 / 2.0;
        let mut e = Engine::new(d, rpm, 1);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(rpm),
            ..Controls::default()
        };
        run(&mut e, 0.5, &c);
        // a whole number of firing periods near 1 s
        let n = ((f.floor() / f) / DT) as usize;
        let (mut x, mut u) = (Vec::with_capacity(n), 0.0);
        for _ in 0..n {
            x.push(e.step(DT, &c));
            u += e.tail_u[0];
        }
        (x, f, u / n as f64)
    }

    /// Amplitude of `x` at `f` Hz (Hann-windowed lock-in; `x` sampled at [`DT`]).
    fn line_amplitude(x: &[f64], f: f64) -> f64 {
        let n = x.len() as f64;
        let (mut re, mut im, mut sw) = (0.0, 0.0, 0.0);
        for (i, v) in x.iter().enumerate() {
            let h = 0.5 - 0.5 * (2.0 * PI * i as f64 / n).cos();
            let w = 2.0 * PI * f * i as f64 * DT;
            (re, im, sw) = (re + h * v * w.cos(), im + h * v * w.sin(), sw + h);
        }
        2.0 * re.hypot(im) / sw
    }

    const DAVIES_SPREAD_DB: f64 = 21.583_124_951_194_2; // 20 log10(3 / 0.25)

    #[test]
    fn the_k20a_keeps_its_second_order_through_vtec() {
        // A stock EP3's rolling-road clip (same_engine.py / lineabs, 2026-11-23): its firing line
        // stands 8.4–10.8 dB over its 5000 rpm level from 5500 to 8000 rpm (VTEC from 5800), and
        // Davies' production four rises 6 dB from 4500 to 6000 (Fig. 1(c)). On the 4-into-1 the
        // other three primaries, shut at their valves, are quarter-wave side branches that took
        // the 2nd order 22 dB under 5000's at 6500 rpm (85.2 against 107.0 dB): the treble jet
        // was left alone ("viento"). At 0.25 m, 45 deg, full load: 6500 and 7500 rpm within
        // 3 dB of 5000 or over it.
        let at = |rpm: f64| {
            let (x, f, _) = davies_scene(EngineDef::honda_k20a(), rpm);
            20.0 * line_amplitude(&x, f).log10()
        };
        let base = at(5000.0);
        for rpm in [6500.0, 7500.0] {
            let l = at(rpm);
            assert!(
                l > base - 3.0,
                "{rpm} rpm: 2nd order {:.1} dB re 5000",
                l - base
            );
        }
    }

    #[test]
    fn a_production_exhaust_keeps_the_second_order_of_davies_from_4500_to_6000() {
        // Davies & Holland, JSV 223(3), 1999, Fig. 1(c): a production 4-cylinder at 0.25 m,
        // 45 deg, full load, the 2nd order's level in dB (linear), read off the figure at 4500,
        // 5000, 5500 and 6000 rpm: 92.9, 97.4, 98.8, 99.0, mean 97.0 (±2 each; the dip of 84 at
        // 4000 is its pipes' standing wave). The three 4-cylinders of the exhaust's tests over
        // the same four speeds, the mean of their 2nd order, within 3 dB of it: the reading and
        // a dB for the engines not being Davies'. One speed alone sits on each exhaust's own
        // standing waves (the K20A's ten-volume rule reads 107.7 at 4500 and 93.6 at 6000). The
        // bench's floor is in the scene (`davies_scene`). This is what sizes the road silencer:
        // the ten-volume rule reads 97.1, one box of a third of it 107.6 (2026-11-19).
        //
        // Why not the 107 dB(A) OVERALL this test used to hold (FINDINGS 2026-11-15): the 2nd
        // order is a 200 Hz line, 88 dB(A) after weighting; the 19 dB between it and 107 is
        // broadband, and the tail jet cannot make it (the next test: it would need 182 m/s
        // at the exit, the engine's flow gives 107). The in-duct flow-noise law at the open
        // end (K = 2.5e-5, one point fitted to that 107) was making it up, a second source
        // for the same jet. The user decided (2026-11-14) that the bound follows what the
        // physics gives, with the reason here.
        let runs: Vec<(EngineDef, f64)> = [
            EngineDef::inline4(),
            EngineDef::honda_k20a(),
            EngineDef::subaru_ej25(),
        ]
        .into_iter()
        .flat_map(|d| [4500.0, 5000.0, 5500.0, 6000.0].map(|rpm| (d.clone(), rpm)))
        .collect();
        let sum: f64 = std::thread::scope(|sc| {
            let hs: Vec<_> = runs
                .iter()
                .map(|(d, rpm)| {
                    sc.spawn(move || {
                        let (x, f, _) = davies_scene(d.clone(), *rpm);
                        let a = line_amplitude(&x, f);
                        20.0 * (a / 2f64.sqrt() / 2e-5).log10() + DAVIES_SPREAD_DB
                    })
                })
                .collect();
            hs.into_iter().map(|h| h.join().unwrap()).sum()
        });
        let mean = sum / runs.len() as f64;
        assert!(
            (mean - 97.0).abs() < 3.0,
            "2nd order {mean:.1} dB Lin at 0.25 m"
        );
    }

    #[test]
    fn the_tail_broadband_reads_the_jet_law_at_6000() {
        // The broadband at the tail, 0.25 m, = the A-weighted overall less the cycle orders
        // (every line of the 720 deg cycle up to 16 kHz), against the free jet's
        // textbook level for the exit the engine really has. Hand calculation, SAE ARP876
        // (Stone), as in arXiv:0804.4135 eq. 4, 90 deg to the axis:
        //   OASPL = 141 + 10 w log10(rho_j/rho_a) + 75 log10 M - 10 log10(1 + 0.01 M^4.5)
        //           + 10 log10 A_j - 20 log10 R,  M = U/343, w = 3 M^3.5/(0.6 + M^3.5) - 1.
        // K20A at 6000 rpm WOT: D = 0.05 m, T = 622 K (rho_j = 101325/(287 · 622) = 0.567,
        // rho_a = 1.204), R = 0.25 m, U = 107 m/s (mdot 0.12 kg/s / (0.567 · 1.96e-3 m²)):
        // M = 0.312, w = -0.935, 141 + 3.0 - 38.0 - 0.0 - 27.1 + 12.0 = 91.0 dB. Lighthill's
        // eighth-power law (K = 3e-5) gives 86 dB spherical, 90 dB at 45 deg. Each engine
        // against the formula at ITS mean exit speed, within 3 dB (a dB(A) against an
        // overall level: the jet's band peaks near 0.2 U/D = 430 Hz, A ≈ -1 dB).
        // Davies' 107 dB(A) overall cannot be the tail jet: ARP876 needs U = 182 m/s for it.
        let arp876 = |u: f64| {
            let (d, rho_j, rho_a, r) = (0.05f64, 0.567f64, 1.204f64, 0.25f64);
            let m = u / 343.0;
            let w = 3.0 * m.powf(3.5) / (0.6 + m.powf(3.5)) - 1.0;
            141.0 + 10.0 * w * (rho_j / rho_a).log10() + 75.0 * m.log10()
                - 10.0 * (1.0 + 0.01 * m.powf(4.5)).log10()
                + 10.0 * (PI * 0.25 * d * d).log10()
                - 20.0 * r.log10()
        };
        assert!((arp876(107.0) - 91.0).abs() < 0.1, "the hand calculation");
        let defs = [
            EngineDef::inline4(),
            EngineDef::honda_k20a(),
            EngineDef::subaru_ej25(),
        ];
        let rows: Vec<(String, f64, f64)> = std::thread::scope(|sc| {
            let hs: Vec<_> = defs
                .iter()
                .map(|d| {
                    sc.spawn(move || {
                        let (x, f, u) = davies_scene(d.clone(), 6000.0);
                        let mut a = crate::mechanical::AWeighting::new(DT);
                        let xa: Vec<f64> = x.iter().map(|v| a.process(*v)).collect();
                        let total = xa.iter().map(|v| v * v).sum::<f64>() / xa.len() as f64;
                        // every cycle order (720 deg: a quarter of an inline four's firing
                        // frequency), not the firing series alone: a 4-2-1's two pairs are
                        // not alike, and their orders between the firing ones are lines
                        let cycle = f * 2.0 / d.cylinders as f64;
                        let orders: f64 = (1..=(16_000.0 / cycle) as usize)
                            .map(|k| line_amplitude(&xa, cycle * k as f64).powi(2) / 2.0)
                            .sum();
                        let db =
                            10.0 * ((total - orders).max(1e-30) / 4e-10).log10() + DAVIES_SPREAD_DB;
                        (d.name.clone(), db, arp876(u))
                    })
                })
                .collect();
            hs.into_iter().map(|h| h.join().unwrap()).collect()
        });
        for (name, sim, hand) in &rows {
            assert!(
                (sim - hand).abs() < 3.0,
                "{name}: broadband {sim:.1} dB(A) against ARP876 {hand:.1} dB"
            );
        }
    }

    #[test]
    fn the_fv_exhaust_merges_its_banks_into_the_valved_silencer() {
        // after the collectors both models run the same linear path: the LFA's banks merge into
        // its valved silencer. Measured on the FV with its own per-bank tails: +14.5 dB over the
        // waveguide at 3000 rpm WOT (5.9 against 1.75 Pa). Same bound as the inline-4's: a
        // factor of two
        let def = EngineDef::lfa_v10();
        let at = |model: ExhaustModel| {
            let mut d = def.clone();
            d.exhaust.model = model;
            let mut e = Engine::new(d, 3000.0, 1);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(3000.0),
                ..Controls::default()
            };
            run(&mut e, 0.5, &c);
            let x = run(&mut e, 0.2, &c);
            (x.iter().map(|v| v * v).sum::<f64>() / x.len() as f64).sqrt()
        };
        let (w, f) = (at(ExhaustModel::Waveguide), at(ExhaustModel::Fv));
        assert!(
            f > 0.5 * w && f < 2.0 * w,
            "{}: FV {f} Pa, waveguide {w} Pa",
            def.name
        );
    }
    #[test]
    fn the_fv_exhaust_sends_its_pulses_through_the_turbine() {
        // the turbine sits between the collector and the tail on both models, a series
        // resistance on the pulses (Munjal §2.3). Measured on the FV without it: K20C1 +10.9 dB,
        // TDI +10.9 over the waveguide at 3000 rpm WOT. Same bound: a factor of two
        for def in [EngineDef::honda_k20c1(), EngineDef::vw_tdi()] {
            let at = |model: ExhaustModel| {
                let mut d = def.clone();
                d.exhaust.model = model;
                let mut e = Engine::new(d, 3000.0, 1);
                let c = Controls {
                    throttle: 1.0,
                    hold_rpm: Some(3000.0),
                    ..Controls::default()
                };
                run(&mut e, 0.5, &c);
                let x = run(&mut e, 0.2, &c);
                (x.iter().map(|v| v * v).sum::<f64>() / x.len() as f64).sqrt()
            };
            let (w, f) = (at(ExhaustModel::Waveguide), at(ExhaustModel::Fv));
            assert!(
                f > 0.5 * w && f < 2.0 * w,
                "{}: FV {f} Pa, waveguide {w} Pa",
                def.name
            );
        }
    }

    #[test]
    fn the_valve_jets_ride_the_blowdowns() {
        // what the valve jets add at the listener: broadband (zero-mean), and it comes with the
        // blowdowns — its envelope, a cycle at a time, follows the valves' outflow. On the
        // plain pipe: what a silencer takes off them is the silencer's tests' business (the road
        // exhaust's two boxes leave 1.0e-3 Pa of them here)
        let heard = |jet: f64| {
            let mut d = EngineDef::inline4();
            d.exhaust.after_collector.clear();
            d.sound.valve_jet = jet;
            let mut e = Engine::new(d, 4000.0, 1);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(4000.0),
                ..Controls::default()
            };
            run(&mut e, 0.3, &c);
            run(&mut e, 0.2, &c)
        };
        let (m, r) = mean_rms_of_difference(&heard(1.0), &heard(0.0));
        assert!(
            r > 1e-3 && m.abs() < 0.05 * r,
            "valve jets: mean {m} rms {r} Pa"
        );
    }

    /// The structure's mechanical impacts alone (everything else the structure radiates off),
    /// held at `rpm` full load for 0.5 s after 0.3 s: their A-weighted level at 1 m, dB.
    /// Whatever bay `d` has stays: the measured curve is a bare engine's (a test bed), so the
    /// tests against it take the bay out.
    fn impacts_dba(d: EngineDef, rpm: f64) -> (f64, usize) {
        impacts_dba_at(d, rpm, 1.0)
    }

    /// [`impacts_dba`] at a throttle of `throttle`.
    fn impacts_dba_at(mut d: EngineDef, rpm: f64, throttle: f64) -> (f64, usize) {
        d.sound.block = 0.0;
        d.sound.mechanical = 0.0;
        let mut e = Engine::new(d, rpm, 1);
        let c = Controls {
            throttle,
            hold_rpm: Some(rpm),
            ..Controls::default()
        };
        run(&mut e, 0.3, &c);
        let mut a = crate::mechanical::AWeighting::new(DT);
        let n = (0.5 / DT) as usize;
        let mut sum = 0.0;
        let mut strikes = 0;
        for _ in 0..n {
            e.step(DT, &c);
            let y = a.process(e.structure_out);
            sum += y * y;
            strikes += e.impacts_this_step;
        }
        (10.0 * (sum / n as f64 / 4e-10).log10(), strikes)
    }

    #[test]
    fn an_impact_train_reads_the_measured_curve() {
        // a bare engine on the test bed: the pistons' and journals' noise as Raff & Perry
        // measured it alone (JSV 28(3) 1973, Fig. 11: a 1500 cc petrol engine motored without
        // its head and valve gear, 88.5 dB(A) at 4000 rev/min), with Lalor et al.'s slopes
        for rpm in [3000.0, 4000.0, 6000.0] {
            let mut d = EngineDef::inline4();
            d.vehicle.engine_bay = None;
            let (db, strikes) = impacts_dba(d, rpm);
            let want = crate::mechanical::mechanism_dba_at_1m(rpm);
            if rpm == 4000.0 {
                assert!((want - 88.5).abs() < 0.05, "{want}");
            }
            assert!(strikes > 0);
            assert!(
                (db - want).abs() < 1.0,
                "{rpm}: {db:.1} dB(A) against {want:.1}"
            );
        }
    }

    #[test]
    fn the_impacts_keep_their_level_while_the_engine_fires() {
        // Raff & Perry (JSV 28(3), 1973, Fig. 11): a 1500 cc engine motored without its head and
        // valvetrain made 88.5 dB(A) at 4000 rev/min, the same as fired — the mechanism's noise
        // does not wait for the combustion to fall silent; Anderton (SAE 790270): in gasoline
        // engines "mechanical noise tends to dominate the total noise". So the impacts read the
        // measured curve with the block's combustion heard too, not what it leaves of it. The
        // impacts alone: the same engine and seed with and without them (the rest identical).
        let rpm = 4000.0;
        let heard = |slap: f64| {
            let mut d = EngineDef::inline4();
            d.vehicle.engine_bay = None;
            d.sound.mechanical = 0.0;
            (d.sound.piston_slap, d.sound.main_bearings) = (slap, slap);
            let mut e = Engine::new(d, rpm, 1);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(rpm),
                ..Controls::default()
            };
            run(&mut e, 0.3, &c);
            let mut a = crate::mechanical::AWeighting::new(DT);
            (0..(0.5 / DT) as usize)
                .map(|_| {
                    e.step(DT, &c);
                    a.process(e.structure_out)
                })
                .collect::<Vec<f64>>()
        };
        let (with, without) = (heard(1.0), heard(0.0));
        let power = with
            .iter()
            .zip(&without)
            .map(|(x, y)| (x - y) * (x - y))
            .sum::<f64>()
            / with.len() as f64;
        let db = 10.0 * (power / 4e-10).log10();
        let want = crate::mechanical::mechanism_dba_at_1m(rpm);
        assert!((db - want).abs() < 1.0, "{db:.1} dB(A) against {want:.1}");
    }

    #[test]
    fn the_impacts_sound_like_a_motored_engines_mechanism() {
        // Raff & Perry (JSV 28(3), 1973, Fig. 11): a 1500 cc petrol engine motored at 4000
        // rev/min with its head and valve gear removed, the pistons' and journals' noise alone,
        // in third octaves at 1 m (read off the figure ±2 dB, the 125 Hz pumping peak of its
        // gas-exchange box left out): 315 Hz 79, 500 Hz 75, 1 kHz 78, 1.6 kHz 75, 2.5 kHz 74,
        // 5 kHz 65 dB: flat from 300 Hz to 3 kHz within ±4 dB of its 1 kHz, 13 dB under at 5 kHz.
        // The impacts alone (bare engine, no bay), the K20A at 4000 rev/min: each band from
        // 500 Hz to 2.5 kHz within 6 dB of the 1 kHz band, and 5 kHz at least 6 dB under it.
        // (Below 400 Hz Raff's rig pumped through its perspex box, and our block's wall modes
        // start at 300 Hz: not compared.)
        let rpm = 4000.0;
        let dt = 1.0 / 96_000.0;
        let mut d = EngineDef::honda_k20a();
        d.vehicle.engine_bay = None;
        (d.sound.block, d.sound.mechanical) = (0.0, 0.0);
        let mut e = Engine::new(d, rpm, 1);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(rpm),
            ..Controls::default()
        };
        run(&mut e, 0.3, &c);
        let x: Vec<f64> = (0..(0.5 / dt) as usize)
            .map(|_| {
                e.step(dt, &c);
                e.structure_out
            })
            .collect();
        let n = x.len() as f64;
        let band = |fc: f64| {
            let (lo, hi) = (fc / 2f64.powf(1.0 / 6.0), fc * 2f64.powf(1.0 / 6.0));
            let (mut p, mut f) = (0.0, (lo / 2.0).ceil() * 2.0);
            while f < hi {
                let (mut re, mut im) = (0.0, 0.0);
                for (i, v) in x.iter().enumerate() {
                    let ph = 2.0 * PI * f * i as f64 * dt;
                    re += v * ph.cos();
                    im += v * ph.sin();
                }
                p += (re * re + im * im) / (n * n);
                f += 2.0;
            }
            10.0 * p.log10()
        };
        let one_k = band(1000.0);
        let levels: Vec<(f64, f64)> = [500.0, 800.0, 1600.0, 2500.0, 5000.0]
            .iter()
            .map(|&f| (f, band(f) - one_k))
            .collect();
        for &(f, l) in &levels[..4] {
            assert!(l.abs() < 6.0, "{f} Hz: {l:.1} dB re 1 kHz; {levels:.1?}");
        }
        assert!(
            levels[4].1 < -6.0,
            "5 kHz: {:.1} dB re 1 kHz; {levels:.1?}",
            levels[4].1
        );
    }

    #[test]
    fn no_built_in_hides_its_engine_behind_a_body() {
        // the user heard the engine screened by the car's body and rejected it twice: "es solo un
        // motor" (2026-11-16), and chose to take the screen off again on 2026-11-27, when the ear by
        // the tails behind a screened bay left only the exhaust and K20C1, RENESIS and both V8s
        // lost physgate's load or crescendo (K20C1 5200 rpm full over closed +7.9 dB(A) unscreened,
        // +2.3 screened, +8.4 with the screen off; FACTS). The screen stays for a user's own car.
        for def in [
            EngineDef::single(),
            EngineDef::inline4(),
            EngineDef::honda_k20a(),
            EngineDef::honda_k20a_tuned(),
            EngineDef::honda_k20c1(),
            EngineDef::subaru_ej25(),
            EngineDef::mazda_renesis(),
            EngineDef::mazda_13b_bridgeport(),
            EngineDef::lfa_v10(),
            EngineDef::flatplane_v8(),
            EngineDef::crossplane_v8(),
            EngineDef::vw_sdi(),
            EngineDef::vw_tdi(),
        ] {
            assert_eq!(
                def.vehicle.body_height_m, 0.0,
                "{}: its body screens the engine",
                def.name
            );
        }
    }

    #[test]
    fn the_body_screens_the_engines_own_noise_and_not_its_intake() {
        // the intake alone sounds the same with the car's body as without it; the block's
        // impacts (their 0.5–3 kHz, where Maekawa's loss over the roof's rear edge is several
        // dB; its hand values are the barrier's own test) are quieter behind it
        let heard = |intake: bool, body: f64| {
            let mut d = EngineDef::honda_k20a();
            let s = &mut d.sound;
            (s.flow_noise, s.valve_jet, s.duct_flow) = (0.0, 0.0, 0.0);
            (s.mechanical, s.block) = (0.0, 0.0);
            let i = if intake { 1.0 } else { 0.0 };
            (s.intake, s.main_bearings, s.piston_slap) = (i, 1.0 - i, 1.0 - i);
            d.vehicle.body_height_m = body;
            let mut e = Engine::new(d, 5000.0, 1);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(5000.0),
                ..Controls::default()
            };
            run(&mut e, 0.3, &c);
            run(&mut e, 0.2, &c)
        };
        let rms = |x: &[f64]| (x.iter().map(|v| v * v).sum::<f64>() / x.len() as f64).sqrt();
        let (open, screened) = (heard(true, 0.0), heard(true, 1.4));
        for (a, b) in open.iter().zip(&screened) {
            assert!((a - b).abs() <= 1e-12 * a.abs().max(1e-9), "{a} vs {b}");
        }
        // the impacts' part: with them less without them (the exhaust's pulses are always on)
        let base = |body: f64| {
            let mut d = EngineDef::honda_k20a();
            let s = &mut d.sound;
            (s.flow_noise, s.valve_jet, s.duct_flow, s.intake) = (0.0, 0.0, 0.0, 0.0);
            (s.main_bearings, s.piston_slap, s.mechanical, s.block) = (0.0, 0.0, 0.0, 0.0);
            d.vehicle.body_height_m = body;
            let mut e = Engine::new(d, 5000.0, 1);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(5000.0),
                ..Controls::default()
            };
            run(&mut e, 0.3, &c);
            run(&mut e, 0.2, &c)
        };
        let part = |body: f64| {
            let (w, o) = (heard(false, body), base(body));
            rms(&w.iter().zip(&o).map(|(a, b)| a - b).collect::<Vec<_>>())
        };
        let (open, screened) = (part(0.0), part(1.4));
        // Maekawa's loss is 4.8 dB at the least (|H|² ≤ 1/3)
        assert!(screened < 0.6 * open, "impacts {screened} vs {open} Pa");
    }

    #[test]
    fn the_impacts_do_not_repeat_cycle_to_cycle() {
        // each impact strikes the block at a point of its own (its clearance and oil film, the
        // journal it lands on): one cycle's mechanical noise is not the last one's — measured,
        // a deterministic train correlates 0.99 between cycles and buzzes as a comb of lines;
        // successive hits of real engines correlate 0.5–0.65 (docs/FINDINGS.md, 2026-11-02)
        let mut d = EngineDef::inline4();
        (d.sound.block, d.sound.mechanical) = (0.0, 0.0);
        let rpm = 3000.0;
        let mut e = Engine::new(d, rpm, 1);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(rpm),
            ..Controls::default()
        };
        run(&mut e, 0.3, &c);
        let cycle = (120.0 / rpm / DT).round() as usize;
        let x: Vec<f64> = (0..4 * cycle)
            .map(|_| {
                e.step(DT, &c);
                e.structure_out
            })
            .collect();
        let (a, b) = (&x[cycle..2 * cycle], &x[2 * cycle..3 * cycle]);
        let dot: f64 = a.iter().zip(b).map(|(p, q)| p * q).sum();
        let na: f64 = a.iter().map(|p| p * p).sum::<f64>().sqrt();
        let nb: f64 = b.iter().map(|p| p * p).sum::<f64>().sqrt();
        let corr = dot / (na * nb);
        assert!(corr.abs() < 0.65, "cycle-to-cycle correlation {corr:.2}");
    }

    #[test]
    fn the_whole_structure_reads_the_measured_curve() {
        // The bare engine's whole structure-borne noise (the block's combustion, the crank
        // mechanism's impacts and the valve gear) at 1 m, 4000 rev/min full load, between the
        // measured petrol engines: Raff & Perry's two fired 1500 cc engines (JSV 28(3) 1973,
        // Fig. 11: 87 and 89 dB(A)) and Lalor et al.'s larger one (SAE 800402 Fig. 7: 96.2),
        // a dB either side
        let rpm = 4000.0;
        let mut d = EngineDef::inline4();
        d.vehicle.engine_bay = None;
        let mut e = Engine::new(d, rpm, 1);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(rpm),
            ..Controls::default()
        };
        run(&mut e, 0.3, &c);
        let mut a = crate::mechanical::AWeighting::new(DT);
        let n = (0.5 / DT) as usize;
        let s: f64 = (0..n)
            .map(|_| {
                e.step(DT, &c);
                a.process(e.structure_out).powi(2)
            })
            .sum();
        let db = 10.0 * (s / n as f64 / 4e-10).log10();
        let lalor = crate::mechanical::mechanical_dba_at_1m(rpm);
        assert!(
            (86.0..lalor + 1.0).contains(&db),
            "{db:.1} dB(A) against 87–{lalor:.1}"
        );
    }

    #[test]
    fn unloaded_at_low_speed_the_impacts_read_raffs_lower_curve() {
        // throttle shut at 1000 rev/min the manifold sits near a third of an atmosphere: no load,
        // so the impacts read the no-load curve, 3.8 dB under the full-load one (Raff & Perry
        // 1973, Fig. 1), not the full-load curve
        let mut d = EngineDef::inline4();
        d.vehicle.engine_bay = None;
        let rpm = 1000.0;
        let (db, _) = impacts_dba_at(d, rpm, 0.0);
        let want = crate::mechanical::mechanism_dba_at_1m_loaded(rpm, 0.0);
        assert!((db - want).abs() < 1.0, "{db:.1} dB(A) against {want:.1}");
    }

    #[test]
    fn the_engine_bay_muffles_the_impacts() {
        // the pistons slap the bores and the journals knock in the crankcase: the block's walls,
        // inside the bay, radiate them, so they leave through the bay as the valve ticking does.
        // The default bay takes 4.0 dB at 63 Hz and 14.2 dB at 4 kHz (`engine_bay`'s tests);
        // the impacts' A-weighted level, mostly 1–4 kHz, loses most of the latter. Heard with
        // no bay (an open engine), a LFA idle's 2 and 4 kHz octaves sat 12–20 dB over four
        // recorded ones (docs/FINDINGS.md, 2026-11-05).
        let rpm = 3000.0;
        let mut bare = EngineDef::inline4();
        bare.vehicle.engine_bay = None;
        let mut bayed = EngineDef::inline4();
        bayed.vehicle.engine_bay = Some(crate::engine_bay::EngineBay::default());
        let (open, _) = impacts_dba(bare, rpm);
        let (shut, _) = impacts_dba(bayed, rpm);
        assert!(
            open - shut > 8.0 && open - shut < 15.0,
            "bay took {:.1} dB(A) off the impacts",
            open - shut
        );
    }

    #[test]
    fn rotaries_have_no_piston_impacts() {
        let (_, strikes) = impacts_dba(EngineDef::mazda_renesis(), 3000.0);
        assert_eq!(strikes, 0);
    }

    #[test]
    fn a_stopped_engine_makes_no_impacts() {
        // the starter turns a new engine by default: the impacts come only while the crank turns
        let mut e = Engine::new(EngineDef::inline4(), 0.0, 1);
        let c = Controls::default();
        for _ in 0..2000 {
            let still = e.omega <= 0.0;
            e.step(DT, &c);
            if still {
                assert_eq!(e.impacts_this_step, 0);
            }
            assert!(e.structure_out.is_finite());
        }
        let mut e = Engine::new(EngineDef::inline4(), 0.0, 1);
        e.omega = 0.0;
        let held = Controls {
            hold_rpm: Some(0.0),
            ..Controls::default()
        };
        for _ in 0..200 {
            e.step(DT, &held);
            assert_eq!(e.impacts_this_step, 0);
        }
    }

    #[test]
    fn a_diesel_keeps_its_combustion_level() {
        // the mechanical curve is a petrol engine's: on the TDI at 2000 rev/min it stays under
        // the diesel's own combustion noise (Anderton: diesels ≈ 15 dB(A) above petrol)
        let level = |on: f64| {
            let mut d = EngineDef::vw_tdi();
            d.sound.main_bearings = on;
            d.sound.piston_slap = on;
            let mut e = Engine::new(d, 2000.0, 1);
            let c = Controls {
                throttle: 0.3,
                hold_rpm: Some(2000.0),
                ..Controls::default()
            };
            run(&mut e, 0.3, &c);
            let mut a = crate::mechanical::AWeighting::new(DT);
            let n = (0.5 / DT) as usize;
            let s: f64 = (0..n)
                .map(|_| {
                    e.step(DT, &c);
                    a.process(e.structure_out).powi(2)
                })
                .sum();
            10.0 * (s / n as f64).log10()
        };
        let d = level(1.0) - level(0.0);
        assert!(d.abs() < 1.0, "{d:.2} dB");
    }

    /// The intake mouth alone (every other source off but the exhaust pulses, which the mouth
    /// tops at 3000 WOT on a bare inline-4), A-weighted power of the output over 0.4 s.
    fn mouth_power(mut d: EngineDef, rpm: f64) -> f64 {
        let s = &mut d.sound;
        (s.flow_noise, s.valve_jet, s.block, s.mechanical) = (0.0, 0.0, 0.0, 0.0);
        (s.main_bearings, s.piston_slap, s.chamber_ring) = (0.0, 0.0, 0.0);
        let with = |intake: f64| {
            let mut d = d.clone();
            d.sound.intake = intake;
            let mut e = Engine::new(d, rpm, 1);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(rpm),
                ..Controls::default()
            };
            run(&mut e, 0.3, &c);
            run(&mut e, 0.4, &c)
        };
        let (on, off) = (with(1.0), with(0.0));
        let mut a = crate::mechanical::AWeighting::new(DT);
        on.iter()
            .zip(&off)
            .map(|(x, y)| a.process(x - y).powi(2))
            .sum()
    }

    #[test]
    fn an_air_cleaner_takes_off_at_least_what_raff_measured() {
        // Raff & Perry 1973 Fig. 14: a 5.9 L diesel truck's drive-by, open intake 89.0 dB(A),
        // standard air cleaner 80.5, a special air silencer 79.5: the special one gaining 1 dB
        // more says the rest of the truck sounds under them, so the cleaner's 8.5 dB(A) is a
        // floor of what it takes off (read until 2026-11-20 as a value bounding 5–15). A drive-by
        // sweeps the speeds: the mean of the mouth's power over 2000–5000 rpm every 1000 (one
        // speed alone sits on the box's and the runners' standing waves). Car intake boxes take
        // 15–25 dB above their Helmholtz frequency; the inline-4's reads 18.7.
        let mut bare = EngineDef::inline4();
        bare.intake.air_cleaner.fitted = false;
        let speeds = [2000.0, 3000.0, 4000.0, 5000.0];
        let mean = |d: &EngineDef| {
            speeds
                .iter()
                .map(|&r| mouth_power(d.clone(), r))
                .sum::<f64>()
                / speeds.len() as f64
        };
        let il = 10.0 * (mean(&bare) / mean(&EngineDef::inline4())).log10();
        assert!(il >= 8.5, "{il:.1} dB(A)");
    }

    #[test]
    fn the_turbo_cleaner_sits_before_the_compressor() {
        // the K20C1's mouth draws through its cleaner too: quieter than bare, and finite
        let mut bare = EngineDef::honda_k20c1();
        bare.intake.air_cleaner.fitted = false;
        let (fitted, bare) = (
            mouth_power(EngineDef::honda_k20c1(), 3000.0),
            mouth_power(bare, 3000.0),
        );
        assert!(fitted.is_finite() && fitted < bare, "{fitted} vs {bare}");
    }

    #[test]
    fn a_turbo_engine_keeps_its_downstream_sites() {
        // the K20C1's turbine sits between collector and tail: its path's sites still sound
        let d = EngineDef::honda_k20c1();
        let want = crate::exhaust::expansion_sites(&d.exhaust, 4).len();
        let mut e = Engine::new(d, 3000.0, 1);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(3000.0),
            ..Controls::default()
        };
        let x = run(&mut e, 0.3, &c);
        assert!(x.iter().all(|v| v.is_finite()));
        let net = e
            .net
            .as_ref()
            .or(e.jet_net.as_ref())
            .expect("a waveguide net");
        assert_eq!(net.duct_sites(), want);
        assert_eq!(net.duct_flow_gain(), 1.0);
    }

    #[test]
    fn the_engine_leaves_the_tail_jet_to_the_free_jet() {
        // the open end's flow noise is `sound.flow_noise`'s free jet, on both exhaust models
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(3000.0),
            ..Controls::default()
        };
        for model in [ExhaustModel::Waveguide, ExhaustModel::Fv] {
            let mut d = EngineDef::inline4();
            d.exhaust.model = model;
            let mut e = Engine::new(d, 3000.0, 1);
            run(&mut e, 0.02, &c);
            let net = e.net.as_ref().or(e.jet_net.as_ref()).expect("a net");
            assert!(!net.duct_exit(), "{model:?}");
        }
    }

    #[test]
    fn an_edited_exhaust_brings_its_own_sites() {
        // an edit builds a new engine that takes the old one's exhaust only when it is the same:
        // a silencer added, the new net has the new sites and the sound's mix
        let c = Controls {
            throttle: 0.5,
            hold_rpm: Some(3000.0),
            ..Controls::default()
        };
        let mut old = Engine::new(EngineDef::inline4(), 3000.0, 1);
        run(&mut old, 0.05, &c);
        let mut d = EngineDef::inline4();
        d.sound.duct_flow = 0.5;
        d.exhaust
            .after_collector
            .push(crate::exhaust::Segment::Muffler {
                length_m: 0.3,
                diameter_m: 0.15,
                tube_diameter_m: 0.0,
                packing_resistivity: 0.0,
                packing_porosity: 1.0,
            });
        let want = crate::exhaust::expansion_sites(&d.exhaust, 4).len();
        let mut e = Engine::new(d, 3000.0, 1);
        assert!(!e.adopt_exhaust_from(&mut old));
        run(&mut e, 0.05, &c);
        let net = e.net.as_ref().expect("the inline-4's waveguide");
        assert_eq!(net.duct_sites(), want);
        assert_eq!(net.duct_flow_gain(), 0.5);
    }

    #[test]
    fn the_fv_site_flows_follow_the_cells() {
        // FV inline-4 at 3000 WOT: over whole cycles what each primary jets into the collector
        // is a quarter of what the collector sends into the catalyst (mass conserved through
        // the junction, both read from FV cells); the exit, read from the designed path's waves
        // (their own reference gas), carries flow out
        let mut d = EngineDef::inline4_catalyst_only();
        d.exhaust.model = ExhaustModel::Fv;
        let mut e = Engine::new(d.clone(), 3000.0, 1);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(3000.0),
            ..Controls::default()
        };
        run(&mut e, 0.3, &c);
        let sites = crate::exhaust::expansion_sites(&d.exhaust, 4);
        let mut sum = vec![0.0; sites.len()];
        let mut peak = vec![0.0f64; sites.len()];
        let mut flows = Vec::new();
        let steps = (0.2 / DT).round() as usize; // five cycles at 3000 rpm
        for _ in 0..steps {
            e.step(DT, &c);
            e.fv.as_ref().expect("FV").site_flows(&mut flows);
            assert_eq!(flows.len(), sites.len());
            for ((s, pk), f) in sum.iter_mut().zip(peak.iter_mut()).zip(&flows) {
                *s += f.0 / steps as f64;
                *pk = pk.max(f.1);
            }
        }
        // each primary's jet carries its cells' pressure: the blowdown pulses lift it over an
        // atmosphere (a full-load pulse is tenths of a bar)
        for (s, p) in sites.iter().zip(&peak) {
            if matches!(s.at, crate::exhaust::SiteAt::Collector { .. }) {
                assert!(*p > 1.1 * crate::units::ATM_PA, "{s:?}: peak {p:.0} Pa");
            }
        }
        let at = |want: crate::exhaust::SiteAt| {
            sites.iter().position(|s| s.at == want).expect("the site")
        };
        let exit = at(crate::exhaust::SiteAt::Exit);
        let into_catalyst = at(crate::exhaust::SiteAt::Segment { index: 0 });
        assert!(sum[exit] > 0.0, "exit {}", sum[exit]);
        for (s, m) in sites.iter().zip(&sum) {
            if matches!(s.at, crate::exhaust::SiteAt::Collector { .. }) {
                let r: f64 = m / (sum[into_catalyst] / 4.0);
                assert!(
                    (r - 1.0).abs() < 0.15,
                    "collector site {s:?}: {r:.3} of a quarter"
                );
            }
        }
    }

    #[test]
    fn the_fv_engines_hiss_at_their_expansions_too() {
        // the inner sites only (the open end is the free jet's, FINDINGS 2026-11-15): at 3000 rpm
        // they read 0.9 mPa rms, under the 1 mPa that says they exist; at 6000 the flow is twice
        // and U^4 sixteen times the power
        let heard = |gain: f64| {
            let mut d = EngineDef::inline4();
            d.exhaust.model = ExhaustModel::Fv;
            d.sound.duct_flow = gain;
            let mut e = Engine::new(d, 6000.0, 1);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(6000.0),
                ..Controls::default()
            };
            run(&mut e, 0.3, &c);
            run(&mut e, 0.2, &c)
        };
        let (m, r) = mean_rms_of_difference(&heard(1.0), &heard(0.0));
        assert!(
            r > 1e-3 && m.abs() < 0.05 * r,
            "duct flow on FV: mean {m} rms {r} Pa"
        );
    }

    #[test]
    fn the_exhaust_pulses_alone_reach_the_listener() {
        // every other source off: the pulses travel the pipes to the tails and out — a waveguide
        // kept from step to step carries them (rebuilt each step it would hold nothing). They
        // read 0.074 Pa here (2026-11-20); the block and the impacts, left on until the body
        // came to screen them from an ear behind the car, had carried the total over 0.1 Pa
        let mut d = EngineDef::inline4();
        let s = &mut d.sound;
        (s.flow_noise, s.intake, s.valve_jet, s.duct_flow) = (0.0, 0.0, 0.0, 0.0);
        (s.block, s.mechanical, s.piston_slap, s.main_bearings) = (0.0, 0.0, 0.0, 0.0);
        s.chamber_ring = 0.0;
        let mut e = Engine::new(d, 5000.0, 1);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(5000.0),
            ..Controls::default()
        };
        run(&mut e, 0.3, &c);
        let x = run(&mut e, 0.1, &c);
        let rms = (x.iter().map(|v| v * v).sum::<f64>() / x.len() as f64).sqrt();
        assert!(rms > 0.03, "{rms} Pa");
    }

    #[test]
    fn the_tail_exit_by_hand() {
        // Gas at c = 500 m/s: T = 500²/(1.4·287) = 622.22 K. Through a 50 mm outlet
        // (A = 1.9635e-3 m²) the choked flow from p₀ = 3 atm is
        // A·p₀/√(R·T)·0.68473 = 1.9635e-3·303975/422.58·0.68473 = 0.96711 kg/s: the pressure
        // that passes it is 2 atm over the street's, and the jet leaves at c* = 500·√(2/2.4)
        let losses = |friction: f64, laminar: f64| crate::exhaust::ExitLosses {
            outlet_area: 1.963_495e-3,
            friction,
            laminar,
        };
        let (back, u) = tail_exit(0.967_11, &losses(0.0, 0.0), TAIL_T_K);
        assert!((back / 202_650.0 - 1.0).abs() < 1e-3, "{back} Pa");
        assert!((u - 456.435).abs() < 0.05, "{u} m/s");
        // the pipes' friction and the catalyst's laminar resistance add at ρ = p₀/(R·T) =
        // 1.70222 kg/m³: 1000·m²/(2ρ) = 274.73 Pa and 1000·m/ρ = 568.15 Pa
        let (with, _) = tail_exit(0.967_11, &losses(1000.0, 1000.0), TAIL_T_K);
        assert!((with - back - 842.88).abs() < 1.0, "{} Pa", with - back);
        // subsonic: 1.1 atm behind the outlet passes (pr = 1/1.1, q = pr^(2/7) = 0.973136)
        // A·p₀/√(RT)·(pr/q)·√(7(1 − q)) = 0.209798 kg/s, leaving at √(2·c_p·T·(1 − q)) =
        // 183.249 m/s with 10 132.5 Pa behind it
        let (back, u) = tail_exit(0.209_798, &losses(0.0, 0.0), TAIL_T_K);
        assert!((back / 10_132.5 - 1.0).abs() < 1e-3, "{back} Pa");
        assert!((u - 183.249).abs() < 0.05, "{u} m/s");
        // no flow, no backpressure
        assert_eq!(
            tail_exit(0.0, &losses(1000.0, 1000.0), TAIL_T_K),
            (0.0, 0.0)
        );
    }

    #[test]
    fn the_tail_exit_inverts_the_orifice() {
        // the backpressure found for a flow passes exactly that flow through the outlet, from a
        // trickle to deep choking
        let losses = crate::exhaust::ExitLosses {
            outlet_area: 1.963_495e-3,
            friction: 0.0,
            laminar: 0.0,
        };
        for m in [1e-3, 0.05, 0.2, 0.4, 0.5, 0.6, 1.0, 3.0] {
            let (back, _) = tail_exit(m, &losses, TAIL_T_K);
            let p0 = crate::units::ATM_PA + back;
            let through =
                crate::gas::orifice_mass_flow(1.963_495e-3, p0, TAIL_T_K, crate::units::ATM_PA);
            assert_relative_eq!(through, m, max_relative = 1e-9);
        }
    }

    #[test]
    fn no_tail_blows_past_sound() {
        // a 15 mm tail at full throttle: the pulses would drive it far past sonic, but a choked
        // exit leaves at c* = 500·√(2/2.4) = 456.435 m/s, and no faster
        let (_, u15) = with_tail(0.015);
        let fastest = u15.iter().cloned().fold(f64::MIN, f64::max);
        assert!((fastest - 456.435).abs() < 0.01, "exit at {fastest} m/s");
    }

    #[test]
    fn each_preset_carries_only_the_exhaust_it_has_data_for() {
        // the LFA, whose silencer is drawn at its bank merge: after each collector its catalyst
        // can (Okamoto's Fig. 19, `exhaust::lfa_catalyst_can`), then its bank line of its own
        // bore with the patent's sub muffler, the whole as long as the rule's 0.13 m brick and
        // the line's own length
        // (`the_lfas_bank_lines_carry_their_sub_muffler`; the road cars without a drawn
        // silencer carry the rule's,
        // `every_road_car_carries_a_catalyst_and_silencers_of_ten_swept_volumes`)
        let d = EngineDef::lfa_v10();
        let can = crate::exhaust::lfa_catalyst_can(d.exhaust.tail_diameter_m);
        assert_eq!(
            d.exhaust.after_collector[..can.len()],
            can[..],
            "{}",
            d.name
        );
        let line: f64 = d
            .exhaust
            .after_collector
            .iter()
            .map(|s| match s {
                crate::exhaust::Segment::Pipe { length_m, .. }
                | crate::exhaust::Segment::Catalyst { length_m, .. }
                | crate::exhaust::Segment::Muffler { length_m, .. } => *length_m,
                _ => 0.0,
            })
            .sum();
        assert!(
            (line - (d.exhaust.tail_length_m + 0.13)).abs() < 1e-9,
            "{line}"
        );
        assert_eq!(EngineDef::inline4().exhaust.tail_length_m, 1.5);
        // the LFA's bank line, catalyst to muffler: 0.50 + 0.25 (sub muffler) + 1.13 m, the
        // 1.88 m it was before the sub muffler's fit
        let lfa = EngineDef::lfa_v10().exhaust.tail_length_m;
        assert_eq!(lfa, 0.50 + 0.25 + 1.13);
        assert!((lfa - 1.88).abs() < 1e-12, "{lfa}");
    }

    #[test]
    fn only_the_fresh_charge_burns() {
        // At part throttle the residual (the mass left when the exhaust valve closed) is a fair
        // share of what is trapped (measured 7.3 % here): each burn's energy is the fresh
        // charge's, (m_IVC − m_EVC − burned gas drawn back)/(1 + AFR)·LHV·η, within the ±4 %
        // cycle variation — the whole trapped mass's would be 7.9 % more.
        let mut e = Engine::new(EngineDef::inline4(), 3000.0, 1);
        let c = Controls {
            throttle: 0.15,
            hold_rpm: Some(3000.0),
            ..Controls::default()
        };
        run(&mut e, 0.5, &c);
        let mut checked = 0;
        let mut was_burning = e.cyl[0].burn.is_some();
        for _ in 0..(0.5 / DT) as usize {
            e.step(DT, &c);
            let cs = &e.cyl[0];
            if !was_burning && let Some(b) = &cs.burn {
                // less the burned gas the intake gave back after the exhaust closed
                let fresh = cs.trapped_kg - cs.residual_kg - cs.reinducted_burned_kg.max(0.0);
                assert!(
                    cs.residual_kg > 0.05 * cs.trapped_kg,
                    "residual {} of {}",
                    cs.residual_kg,
                    cs.trapped_kg
                );
                let want = charge_energy(fresh, AFR_STOICH, COMBUSTION_EFFICIENCY);
                assert!(
                    (b.energy_j / want - 1.0).abs() <= 0.041,
                    "{} vs {want}",
                    b.energy_j
                );
                checked += 1;
            }
            was_burning = cs.burn.is_some();
        }
        assert!(checked >= 5, "{checked} burns");
    }

    #[test]
    fn the_block_radiates_the_cylinder_pressure() {
        // what the block adds at the listener: inline-4, 5000 rpm WOT. By hand: each cylinder's
        // pressure as a Gaussian pulse, 7 MPa peak, 60° wide at half height (σ = 0.85 ms), once
        // per 24 ms cycle; its harmonic k has 2Pσ√(2π)/T·exp(−(2πfσ)²/2): one cylinder's, at the
        // firing orders, 0.83 MPa at 167 Hz, 0.25 MPa at 333 Hz, 0.035 MPa at 500 Hz (Anderton,
        // SAE 790270 eq. 3: the attenuation links one cylinder's pressure to the whole engine's
        // noise). The figure's structure response there (26, 39.5, 47 dB for 1 kPa) gives 0.33,
        // 0.47, 0.16 Pa at 1 m: 0.43 Pa rms, × (86/100 mm)^2.5 = 0.686 for the bore (the curve is
        // for 100 mm, noise ∝ bore⁵): 0.29 Pa, 0.089 Pa at the 3.27 m to the ear. Raised by the
        // 6.3 dB (×2.07) that bring the curve to Anderton's eq. 9, and the four cylinders summed
        // over √4 (×2 at the firing orders): 0.37 Pa; a petrol block attenuates 13.4 dB more
        // (×0.214, `structure::PETROL_EXTRA_SA_DB`, Yoon & Yoon 2005): 0.079 Pa. The real pulse
        // rises faster than a Gaussian (more above 300 Hz), so up to a few times that
        let heard = |block: f64, distance: f64| {
            let mut d = EngineDef::inline4();
            d.sound.block = block;
            d.sound.listener_distance_m = distance;
            // heard from the tails' place by a standing ear 1.3 m over them, as the hand figures
            // below assume (the default ear stands low by the tails since 2026-11-20)
            d.vehicle.engine_ahead_m = 0.0;
            d.sound.listener_height_m = 1.6;
            let mut e = Engine::new(d, 5000.0, 1);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(5000.0),
                ..Controls::default()
            };
            run(&mut e, 0.3, &c);
            run(&mut e, 0.2, &c)
        };
        let (m, near) = mean_rms_of_difference(&heard(1.0, 3.0), &heard(0.0, 3.0));
        assert!(
            (0.032..0.235).contains(&near) && m.abs() < 0.05 * near,
            "block: mean {m} rms {near} Pa"
        );
        // a spherical spreader, 1/r: the ear 1.3 m above the tails, so 3 m and 6 m out are
        // √(3² + 1.3²) = 3.27 m and √(6² + 1.3²) = 6.14 m away: 0.533 of the pressure
        let (_, far) = mean_rms_of_difference(&heard(1.0, 6.0), &heard(0.0, 6.0));
        assert!(
            (far / near - 0.533).abs() < 0.005,
            "{far} at 6 m vs {near} at 3 m"
        );
    }

    #[test]
    fn each_texture_source_adds_to_the_output() {
        let dry = textured(0.0, 0.0, 0.0, 5000.0, 1.0);
        // the tail jets: zero-mean broadband pressure at the listener. By hand, a 2.0 L at
        // 5000 rpm WOT blows ~0.09 kg/s through a 50 mm tail (u ≈ 81 m/s mean): ≈ 61 dB at 3 m
        // (0.02 Pa), more with the pulse peaks weighing as u^7.5; measured ≈ 0.04 Pa
        let heard = |flow: f64| {
            let mut d = EngineDef::inline4();
            d.sound.flow_noise = flow;
            d.sound.intake = 0.0;
            d.sound.mechanical = 0.0;
            d.sound.combustion_jitter = 0.0;
            let mut e = Engine::new(d, 5000.0, 1);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(5000.0),
                ..Controls::default()
            };
            run(&mut e, 0.3, &c);
            run(&mut e, 0.2, &c)
        };
        let (m, r) = mean_rms_of_difference(&heard(1.0), &heard(0.0));
        assert!(
            (0.01..0.2).contains(&r) && m.abs() < 0.05 * r,
            "jets: mean {m} rms {r} Pa"
        );
        // intake: the mouth is a sink of the air drawn in, −ṁ/ρ₀. A 2.0 L at 5000 rpm WOT with
        // η_v ≈ 0.9 breathes 2.0e-3·0.9·1.177·5000/120 = 0.088 kg/s: −0.075 m³/s
        let (m, _) = mean_rms_of_difference(&textured(0.0, 1.0, 0.0, 5000.0, 1.0), &dry);
        assert!(
            (-0.09..-0.06).contains(&m),
            "intake mouth mean flow {m} m³/s"
        );
        // valvetrain: no physical model yet, so the level does nothing
        let (m, r) = mean_rms_of_difference(&textured(0.0, 0.0, 1.0, 5000.0, 1.0), &dry);
        assert_eq!((m, r), (0.0, 0.0));
    }

    #[test]
    fn the_intake_mouth_follows_the_throttle_flow() {
        // −ṁ/ρ₀: more air at full throttle than at a light one, at the same speed
        let draw = |throttle: f64| {
            let dry = textured(0.0, 0.0, 0.0, 4000.0, throttle);
            -mean_rms_of_difference(&textured(0.0, 1.0, 0.0, 4000.0, throttle), &dry).0
        };
        let (light, wot) = (draw(0.1), draw(1.0));
        assert!(
            wot > 2.0 * light && light > 0.0,
            "light {light} vs WOT {wot} m³/s"
        );
    }

    #[test]
    fn burns_complete_with_jitter_on() {
        // The burn must run to the end (Wiebe ≥ 99 %) every cycle with jitter enabled: the
        // mean of the cycles' peak pressures with and without jitter within 15 % (a burn dropped
        // early would collapse it). The mean, not the highest: with a peak pressure varying
        // ~8 % per cycle (`cycles_vary_as_measured_engines_do`) the highest of a dozen cycles
        // sits ~1.6σ, 13 %, above it.
        let peak = |jitter: f64| {
            let mut d = EngineDef::single();
            d.sound.combustion_jitter = jitter;
            let p = cycle_peaks(d, 3000.0, 1.0, 0.5);
            p.iter().sum::<f64>() / p.len() as f64
        };
        let (a, b) = (peak(0.0), peak(1.0));
        assert!((b / a - 1.0).abs() < 0.15, "peak without {a} with {b}");
    }

    fn fv_intake(mut d: EngineDef, individual: bool, runner_m: f64) -> EngineDef {
        d.intake.model = crate::intake_fv::IntakeModel::Fv;
        d.intake.individual_throttles = individual;
        d.intake.runner_length_m = runner_m;
        d
    }

    fn wot_torque(d: EngineDef, rpm: f64) -> f64 {
        let mut e = Engine::new(d, rpm, 1);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(rpm),
            ..Controls::default()
        };
        run(&mut e, 0.8, &c);
        e.torque_nm()
    }

    #[test]
    fn fv_intake_makes_comparable_torque_and_is_used() {
        let d = fv_intake(EngineDef::inline4(), false, 0.3);
        let mut e = Engine::new(d.clone(), 3000.0, 1);
        run(&mut e, 0.01, &Controls::default());
        assert!(e.intake_is_fv());
        let (zero_d, one_d) = (
            wot_torque(EngineDef::inline4(), 4000.0),
            wot_torque(d, 4000.0),
        );
        assert!(
            (one_d / zero_d - 1.0).abs() < 0.3,
            "0D {zero_d} vs 1D {one_d} N·m"
        );
    }

    #[test]
    fn longer_runners_favour_low_rpm() {
        // Ram tuning: a longer runner's pressure wave returns later, so it helps at lower rpm
        // (Heywood ch. 7; Winterbone & Pearson). Compare the 3000/6500 rpm torque ratio.
        let ratio = |runner: f64| {
            let d = fv_intake(EngineDef::inline4(), true, runner);
            wot_torque(d.clone(), 3000.0) / wot_torque(d, 6500.0)
        };
        let (short, long) = (ratio(0.15), ratio(0.6));
        assert!(long > short * 1.05, "short {short:.3} vs long {long:.3}");
    }

    #[test]
    fn itb_engine_idles_with_a_realistic_manifold() {
        let mut e = Engine::new(fv_intake(EngineDef::lfa_v10(), true, 0.25), 1000.0, 1);
        let xs = run(&mut e, 2.0, &Controls::default());
        assert!(xs.iter().all(|x| x.is_finite()));
        assert!((500.0..2500.0).contains(&e.rpm()), "idle {}", e.rpm());
        let map = e.plenum_pressure_pa() / 1e5;
        assert!((0.1..0.8).contains(&map), "idle MAP {map:.3} bar");
    }

    #[test]
    fn itb_volumetric_efficiency_stays_physical() {
        // Regression: a 60 mm throttle feeding a 42 mm runner through the orifice law pushed twice
        // the runner's choked flux: VE 1.5 at 2000 rpm. An NA engine stays ≲ 1.1.
        for rpm in [2000.0, 4000.0] {
            let d = fv_intake(EngineDef::inline4(), true, 0.3);
            let mut e = Engine::new(d, rpm, 1);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(rpm),
                ..Controls::default()
            };
            run(&mut e, 0.6, &c);
            let m0 = e.inducted_kg();
            run(&mut e, 0.2, &c);
            let ideal = 1.18 * e.def().displacement_m3() * rpm / 120.0 * 0.2;
            let ve = (e.inducted_kg() - m0) / ideal;
            assert!((0.6..1.15).contains(&ve), "{rpm} rpm: VE {ve:.2}");
        }
    }

    /// The share (dB) of the firing line in 100 Hz–4 kHz of the time derivative of the flow the
    /// banks send into their merge (on a merged exhaust `exit_flows` is the muffler's inflow,
    /// FINDINGS 2026-11-24), the LFA held at `rpm` at full load on the offline render's
    /// finite-volume exhaust, every cycle alike.
    fn lfa_firing_share_db(rpm: f64) -> f64 {
        let mut d = EngineDef::lfa_v10();
        d.exhaust.model = ExhaustModel::Fv;
        d.sound.combustion_jitter = 0.0;
        // the offline render's (engine-app Quality::Reference)
        let fid = Fidelity {
            lining_segment_m: 0.005,
            silencer_flow: true,
            fv_cell_m: 0.01,
            ..Fidelity::default()
        };
        let fs = 48_000.0;
        let dt = 1.0 / fs;
        let mut e = Engine::with_fidelity(d, rpm, 1, fid);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(rpm),
            ..Controls::default()
        };
        run(&mut e, 1.5, &c);
        let cycle = 120.0 / rpm;
        let n = ((1.0 / cycle).floor() * cycle * fs).round() as usize;
        let (mut x, mut out, mut prev) = (Vec::with_capacity(n), Vec::new(), None);
        for _ in 0..n {
            e.step(dt, &c);
            e.exit_flows(&mut out);
            let s: f64 = out.iter().sum();
            if let Some(p) = prev {
                x.push((s - p) * fs);
            }
            prev = Some(s);
        }
        // every cycle alike: the power lies on the cycle orders
        let line = |f: f64| {
            let (mut re, mut im) = (0.0, 0.0);
            for (i, v) in x.iter().enumerate() {
                let w = 2.0 * PI * f * i as f64 / fs;
                re += v * w.cos();
                im += v * w.sin();
            }
            re * re + im * im
        };
        let f_cycle = rpm / 120.0;
        let band: f64 = (1..)
            .map(|k| k as f64 * f_cycle)
            .skip_while(|&f| f < 100.0)
            .take_while(|&f| f <= 4000.0)
            .map(line)
            .sum();
        10.0 * (line(10.0 * f_cycle) / band).log10()
    }

    #[test]
    #[ignore = "offline-render fidelity, minutes: cargo test --release -p engine-core lfa_firing -- --ignored"]
    fn the_lfa_firing_tone_holds_its_share_through_six_to_eight_thousand() {
        // Two exterior recordings of the car accelerating (`lfaref/WWa441avBHs`,
        // `cmP42s56PKc`, tracked 0.2 s windows) keep the firing line at −2.4…−3.0 dB of their
        // 100 Hz–4 kHz from 5500 to 8000 rpm, within 0.6 dB of each other. A 5-into-1
        // collector's shut primaries put zeros at odd multiples of c/4L on the flow it passes
        // (closed side branches): with 0.8 m primaries the third fell on the firing line at
        // 7000–7500 rpm (−10 dB, "viento" on the LFA, 2026-11-24), with 0.675 m at 7800.
        let a = lfa_firing_share_db(6000.0);
        for rpm in [7000.0, 7500.0, 8000.0] {
            let b = lfa_firing_share_db(rpm);
            assert!(
                b > a - 3.0,
                "firing share {a:.1} dB at 6000, {b:.1} at {rpm}"
            );
        }
    }
}

#[cfg(test)]
mod probe {
    //! Scratch probe (ignored): the LFA held at 6700 rpm WOT — cycle orders of the banks' valve
    //! flows, of the exhaust net's radiated tails and of the whole output.
    //! `cargo test -p engine-core --release probe_lfa_orders -- --ignored --nocapture`
    use super::*;
    const DT: f64 = 1.0 / 192_000.0;

    fn orders(x: &[f64], rpm: f64, ks: &[f64]) -> Vec<f64> {
        ks.iter()
            .map(|k| {
                let w = 2.0 * std::f64::consts::PI * rpm / 120.0 * k * DT;
                let (mut re, mut im) = (0.0, 0.0);
                for (n, s) in x.iter().enumerate() {
                    re += s * (w * n as f64).cos();
                    im += s * (w * n as f64).sin();
                }
                re * re + im * im
            })
            .collect()
    }

    fn report(name: &str, def: EngineDef, rpm: f64) {
        let mut e = Engine::new(def, rpm, 1);
        let c = Controls {
            throttle: 1.0,
            hold_rpm: Some(rpm),
            ..Controls::default()
        };
        for _ in 0..(1.5 / DT) as usize {
            e.step(DT, &c);
        }
        let cycle = (120.0 / rpm / DT).round() as usize;
        let n = 100 * cycle;
        let (mut fa, mut fb, mut tails, mut out) =
            (vec![0.0; n], vec![0.0; n], vec![0.0; n], vec![0.0; n]);
        for i in 0..n {
            out[i] = e.step(DT, &c);
            fa[i] = e.flows[..5].iter().sum();
            fb[i] = e.flows[5..].iter().sum();
            tails[i] = e
                .net
                .as_ref()
                .map_or(0.0, |net| net.last_tails().iter().sum());
        }
        let ks = [5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 40.0, 50.0];
        let db = |v: &[f64]| -> String {
            v.iter()
                .map(|p| format!("{:6.1}", 10.0 * (p / v[1]).log10()))
                .collect::<Vec<_>>()
                .join(" ")
        };
        let sum: Vec<f64> = fa.iter().zip(&fb).map(|(a, b)| a + b).collect();
        println!("{name}: orders 5 10 15 20 25 30 40 50, dB re order 10");
        println!("  bank A flow  {}", db(&orders(&fa, rpm, &ks)));
        println!("  both flows   {}", db(&orders(&sum, rpm, &ks)));
        println!("  tails        {}", db(&orders(&tails, rpm, &ks)));
        println!("  output       {}", db(&orders(&out, rpm, &ks)));
        let t = orders(&tails, rpm, &ks);
        let s = orders(&sum, rpm, &ks);
        let tf: Vec<String> = t
            .iter()
            .zip(&s)
            .map(|(a, b)| format!("{:6.1}", 10.0 * (a / b).log10()))
            .collect();
        println!("  tails/flows  {}", tf.join(" "));
    }

    #[test]
    fn a_surge_tanks_breathing_wall_is_heard_with_its_mouths() {
        // An inline four at 4000 rpm (firing tone 133.3 Hz) drawing through a 10 L box whose
        // wall (1 mm of steel over 0.2 m², an ESTIMATE of a thin box) breathes at that tone:
        // the wall's volume velocity joins the mouth's, so the tone heard is stronger.
        let heard = |wall: bool| {
            let mut d = EngineDef::inline4();
            d.intake.model = crate::intake_fv::IntakeModel::Fv;
            d.intake.airbox = Some(crate::intake_fv::AirboxDef {
                wall: wall.then_some(crate::intake_fv::TankWall {
                    thickness_m: 0.001,
                    density_kg_m3: 7850.0,
                    area_m2: 0.2,
                    resonance_hz: 133.3,
                }),
                ..crate::intake_fv::AirboxDef::default()
            });
            let (rpm, dt) = (4000.0, 1.0 / 48_000.0);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(rpm),
                ..Controls::default()
            };
            let mut e = Engine::new(d, rpm, 1);
            for _ in 0..(0.5 / dt) as usize {
                e.step(dt, &c);
            }
            let w = 2.0 * PI * rpm / 30.0;
            let (mut re, mut im) = (0.0f64, 0.0f64);
            for j in 0..(0.3 / dt) as usize {
                e.step(dt, &c);
                let t = j as f64 * dt;
                (re, im) = (
                    re + e.intake_heard * (w * t).cos(),
                    im + e.intake_heard * (w * t).sin(),
                );
            }
            re.hypot(im)
        };
        let gain = 20.0 * (heard(true) / heard(false)).log10();
        assert!(gain > 1.0, "the wall adds {gain:.2} dB to the firing tone");
    }

    #[test]
    fn an_intake_mouth_in_the_bay_is_heard_through_the_bays_loss() {
        // A road car's air box sits in the engine bay: its mouth's sound leaves through the
        // bay's openings as the block's does, so at the firing tone (an inline four at 4000
        // rpm: 133.3 Hz) it is heard the bay's insertion loss there quieter than an open mouth.
        let heard = |inside: bool| {
            let mut d = EngineDef::inline4();
            d.vehicle.engine_bay.as_mut().unwrap().intake_inside = inside;
            let (rpm, dt) = (4000.0, 1.0 / 48_000.0);
            let c = Controls {
                throttle: 1.0,
                hold_rpm: Some(rpm),
                ..Controls::default()
            };
            let mut e = Engine::new(d, rpm, 1);
            for _ in 0..(1.0 / dt) as usize {
                e.step(dt, &c);
            }
            let w = 2.0 * PI * rpm / 30.0;
            let (mut re, mut im) = (0.0f64, 0.0f64);
            for j in 0..(0.6 / dt) as usize {
                e.step(dt, &c);
                let t = j as f64 * dt;
                (re, im) = (
                    re + e.intake_heard * (w * t).cos(),
                    im + e.intake_heard * (w * t).sin(),
                );
            }
            re.hypot(im)
        };
        let loss = 20.0 * (heard(false) / heard(true)).log10();
        let want = crate::engine_bay::EngineBay::default().insertion_loss_db(4000.0 / 30.0);
        assert!(
            (loss - want).abs() < 1.5,
            "{loss:.2} dB against the bay's {want:.2} dB"
        );
    }

    #[test]
    #[ignore]
    fn probe_lfa_orders() {
        let mut d = EngineDef::lfa_v10();
        d.intake.airbox = Some(crate::intake_fv::AirboxDef::lfa_v10_estimate());
        report("LFA + tank", d.clone(), 6700.0);
        let mut nm = d.clone();
        nm.exhaust.merge = None;
        report("LFA + tank, no merge", nm, 6700.0);
        let mut nc = d.clone();
        nc.exhaust.merge = None;
        nc.exhaust.after_collector = vec![Segment::Pipe {
            length_m: 1.98,
            diameter_m: 0.07,
        }];
        report("LFA + tank, no merge, no cat", nc, 6700.0);
        report("LFA + tank, 4800", d, 4800.0);
    }

    #[test]
    #[ignore]
    fn probe_lfa_bare_line() {
        let mut d = EngineDef::lfa_v10();
        d.intake.airbox = Some(crate::intake_fv::AirboxDef::lfa_v10_estimate());
        for rpm in [6000.0, 7400.0] {
            report(&format!("LFA + tank, {rpm}"), d.clone(), rpm);
        }
        let mut bare = d.clone();
        bare.exhaust.merge = None;
        bare.exhaust.after_collector = vec![Segment::Pipe {
            length_m: 1.98,
            diameter_m: 0.07,
        }];
        let mut v = bare.clone();
        v.exhaust.after_collector = vec![Segment::Pipe {
            length_m: 1.5,
            diameter_m: 0.07,
        }];
        report("bare, tail 1.5", v, 6700.0);
        let mut v = bare.clone();
        v.exhaust.collector_length_m = 0.1;
        report("bare, collector 0.1", v, 6700.0);
        let mut v = bare.clone();
        v.exhaust.primary_length_m = 0.5;
        report("bare, primaries 0.5", v, 6700.0);
        let mut v = bare.clone();
        v.exhaust.steepening = false;
        report("bare, linear", v, 6700.0);
    }

    #[test]
    fn the_engine_hands_its_exhaust_gas_to_the_view() {
        // an inline-4 running: four primaries and its collectors, every gas warmer than the
        // air and finite
        let def = EngineDef::inline4();
        let groups = def.exhaust.groups(def.cylinders).len();
        let mut e = Engine::new(def, 2000.0, 1);
        let c = Controls {
            throttle: 0.5,
            ..Controls::default()
        };
        for _ in 0..4800 {
            e.step(1.0 / 48_000.0, &c);
        }
        let mut out = Vec::new();
        assert!(e.probe_exhaust(&mut out));
        assert_eq!(out.len(), 4 + groups);
        assert!(
            out.iter()
                .all(|p| p.temperature_k > 300.0 && p.velocity_m_s.is_finite())
        );
    }

    #[test]
    fn a_finite_volume_exhaust_shows_its_gas_too() {
        // the FV pipes (K20A, LFA… run them) report their gas as the waveguide's do
        let mut def = EngineDef::inline4();
        def.exhaust.model = crate::exhaust::ExhaustModel::Fv;
        let groups = def.exhaust.groups(def.cylinders).len();
        let mut e = Engine::new(def, 2000.0, 1);
        for _ in 0..4800 {
            e.step(1.0 / 48_000.0, &Controls::default());
        }
        let mut out = Vec::new();
        assert!(e.probe_exhaust(&mut out));
        assert_eq!(out.len(), 4 + groups);
        assert!(
            out.iter()
                .all(|p| p.temperature_k > 300.0 && p.velocity_m_s.is_finite())
        );
    }
}
