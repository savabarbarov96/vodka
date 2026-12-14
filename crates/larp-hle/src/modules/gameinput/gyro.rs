// SPDX-License-Identifier: GPL-3.0-or-later
//! Native 6-DOF gyro aiming integrated per HID/SDL report, independent of
//! gamepad polls. Supports DualSense, DualSense Edge, DualShock 4 (USB, BT,
//! dongle / Apollo virtual DS4), and SDL3 motion controllers with gravity-space
//! projection, automatic rest calibration, configurable smoothing/tightening/
//! deadzone, L2 hold on foot & in passenger seats, and R3 toggle while driving.
//! Calibration and report layouts reference libsdl-org/SDL release-3.4.20
//! (`SDL_hidapi_ps5.c` and `SDL_hidapi_ps4.c`).

use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use super::RIGHT_STICK;
use super::playstation::Sony;

const MAX_AGE: Duration = Duration::from_millis(50);
const START_L2: f32 = 0.15;
const STOP_L2: f32 = 0.10;
const STICK_NOISE_DPS: f32 = 0.8;
const COUNTS_PER_DPS: f32 = 16.0;
const ACCEL_COUNTS_PER_G: f32 = 8192.0;
const PS5_SENSOR_HZ: f32 = 3_000_000.0;
const DS4_SENSOR_HZ: f32 = 187_500.0; // 1 tick = 16 / 3 us = 5.333 us
const MAX_STEP: Duration = Duration::from_millis(12);
const FULL_SCALE_DPS: f32 = 120.0;
const STICK_DEADZONE: f32 = 0.20;
const STANDARD_GRAVITY: f32 = 9.80665;
const DEFAULT_SMOOTHING_MS: f32 = 10.0;
const DEFAULT_TIGHTENING_DPS: f32 = 3.0;
const DEFAULT_DEADZONE_DPS: f32 = 0.5;
const DEFAULT_ACCEL_MAX: f32 = 1.0;
const DEFAULT_ACCEL_MIN_DPS: f32 = 5.0;
const DEFAULT_ACCEL_MAX_DPS: f32 = 75.0;
const AUTO_CAL_MAX_BIAS_DPS: f32 = 15.0;

static DRIVING_SEAT: AtomicBool = AtomicBool::new(false);
static WEAPON_HELD: AtomicBool = AtomicBool::new(false);
static WEAPON_DETECTION_READY: AtomicBool = AtomicBool::new(false);
static WORLD_PAUSED: AtomicBool = AtomicBool::new(false);

pub(crate) fn enabled_from_env() -> bool {
    std::env::var("LARP_DS_GYRO").as_deref() == Ok("1")
}

pub(crate) fn set_driving_seat(driving: bool) {
    DRIVING_SEAT.store(driving, Ordering::Release);
}

pub(crate) fn set_weapon_held(held: bool) {
    WEAPON_HELD.store(held, Ordering::Release);
}

pub(crate) fn set_weapon_detection_ready(ready: bool) {
    WEAPON_DETECTION_READY.store(ready, Ordering::Release);
}

pub(crate) fn set_world_paused(paused: bool) {
    WORLD_PAUSED.store(paused, Ordering::Release);
}

#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct SampleContext {
    pub in_driving_seat: bool,
    pub weapon_held: bool,
    pub weapon_detection_ready: bool,
    pub paused: bool,
}

impl SampleContext {
    fn from_globals() -> Self {
        Self {
            in_driving_seat: DRIVING_SEAT.load(Ordering::Acquire),
            weapon_held: WEAPON_HELD.load(Ordering::Acquire),
            weapon_detection_ready: WEAPON_DETECTION_READY.load(Ordering::Acquire),
            paused: WORLD_PAUSED.load(Ordering::Acquire),
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ActivationMode {
    #[default]
    L2Hold,
    WeaponHeld,
    L2OrWeapon,
    AlwaysOn,
}

impl ActivationMode {
    fn from_env(raw: Option<&str>) -> Self {
        match raw.map(str::trim).unwrap_or_default().to_ascii_lowercase().as_str() {
            "weapon" | "weapon_held" | "armed" => Self::WeaponHeld,
            "l2_or_weapon" | "l2_weapon" | "weapon_or_l2" | "aim_or_weapon" => Self::L2OrWeapon,
            "always" | "always_on" | "on" => Self::AlwaysOn,
            _ => Self::L2Hold,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum GyroSpace {
    #[default]
    Player,
    World,
    Local,
}

impl GyroSpace {
    fn from_env(raw: Option<&str>) -> Self {
        match raw.map(str::trim).unwrap_or_default().to_ascii_lowercase().as_str() {
            "world" => Self::World,
            "local" => Self::Local,
            _ => Self::Player,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum DrivingMode {
    #[default]
    R3Toggle,
    L2Hold,
    Off,
}

impl DrivingMode {
    fn from_env(raw: Option<&str>) -> Self {
        match raw.map(str::trim).unwrap_or_default().to_ascii_lowercase().as_str() {
            "l2_hold" | "same" | "hold" => Self::L2Hold,
            "off" | "disabled" => Self::Off,
            _ => Self::R3Toggle,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Settings {
    pub gain_x: f32,
    pub gain_y: f32,
    pub smoothing_ms: f32,
    pub tightening_dps: f32,
    pub deadzone_dps: f32,
    pub accel_max: f32,
    pub accel_min_dps: f32,
    pub accel_max_dps: f32,
    pub activation: ActivationMode,
    pub space: GyroSpace,
    pub driving: DrivingMode,
    pub auto_calibrate: bool,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            gain_x: 1.0,
            gain_y: 1.0,
            smoothing_ms: DEFAULT_SMOOTHING_MS,
            tightening_dps: DEFAULT_TIGHTENING_DPS,
            deadzone_dps: DEFAULT_DEADZONE_DPS,
            accel_max: DEFAULT_ACCEL_MAX,
            accel_min_dps: DEFAULT_ACCEL_MIN_DPS,
            accel_max_dps: DEFAULT_ACCEL_MAX_DPS,
            activation: ActivationMode::L2Hold,
            space: GyroSpace::Player,
            driving: DrivingMode::R3Toggle,
            auto_calibrate: true,
        }
    }
}

impl Settings {
    pub fn from_env() -> Option<Self> {
        if !enabled_from_env() {
            return None;
        }
        let gain = |key: &str| {
            std::env::var(key)
                .ok()
                .and_then(|v| v.parse::<i32>().ok())
                .unwrap_or(100)
                .clamp(1, 300) as f32
                / 100.0
        };
        let env_f32 = |key: &str, default: f32, min: f32, max: f32| {
            std::env::var(key)
                .ok()
                .and_then(|v| v.trim().parse::<f32>().ok())
                .filter(|v| v.is_finite())
                .unwrap_or(default)
                .clamp(min, max)
        };
        let invert = std::env::var("LARP_DS_GYRO_INVERT_Y").as_deref() == Ok("1");
        let smoothing_ms = parse_smoothing_ms(std::env::var("LARP_DS_GYRO_SMOOTHING").ok().as_deref());
        let tightening_dps = env_f32("LARP_DS_GYRO_TIGHTENING", DEFAULT_TIGHTENING_DPS, 0.0, 20.0);
        let deadzone_dps = env_f32("LARP_DS_GYRO_DEADZONE", DEFAULT_DEADZONE_DPS, 0.0, 5.0);
        let accel_max = env_f32("LARP_DS_GYRO_ACCEL", DEFAULT_ACCEL_MAX, 1.0, 4.0);
        let accel_min_dps = env_f32("LARP_DS_GYRO_ACCEL_MIN", DEFAULT_ACCEL_MIN_DPS, 0.0, 100.0);
        let accel_max_dps = env_f32("LARP_DS_GYRO_ACCEL_MAX", DEFAULT_ACCEL_MAX_DPS, 0.0, 300.0);
        let activation = ActivationMode::from_env(std::env::var("LARP_DS_GYRO_ACTIVATION").ok().as_deref());
        let space = GyroSpace::from_env(std::env::var("LARP_DS_GYRO_SPACE").ok().as_deref());
        let driving = DrivingMode::from_env(std::env::var("LARP_DS_GYRO_DRIVING").ok().as_deref());
        let auto_calibrate = std::env::var("LARP_DS_GYRO_AUTOCAL").as_deref() != Ok("0");
        Some(Self {
            gain_x: gain("LARP_DS_GYRO_X"),
            gain_y: gain("LARP_DS_GYRO_Y") * if invert { -1.0 } else { 1.0 },
            smoothing_ms,
            tightening_dps,
            deadzone_dps,
            accel_max,
            accel_min_dps,
            accel_max_dps,
            activation,
            space,
            driving,
            auto_calibrate,
        })
    }

    #[inline]
    fn accel_scale(self, speed_dps: f32) -> f32 {
        if !speed_dps.is_finite() || self.accel_max <= 1.0 || speed_dps <= self.accel_min_dps {
            return 1.0;
        }
        let span = self.accel_max_dps - self.accel_min_dps;
        if span <= 1e-3 {
            return self.accel_max;
        }
        let t = ((speed_dps - self.accel_min_dps) / span).clamp(0.0, 1.0);
        1.0 + t * (self.accel_max - 1.0)
    }
}

fn parse_smoothing_ms(raw: Option<&str>) -> f32 {
    let Some(val) = raw.map(str::trim) else {
        return DEFAULT_SMOOTHING_MS;
    };
    match val.to_ascii_lowercase().as_str() {
        "" => DEFAULT_SMOOTHING_MS,
        "off" => 0.0,
        "low" => 8.0,
        "medium" => 16.0,
        "high" => 32.0,
        _ => val
            .parse::<f32>()
            .ok()
            .filter(|v| v.is_finite())
            .unwrap_or(DEFAULT_SMOOTHING_MS)
            .clamp(0.0, 50.0),
    }
}

#[derive(Clone, Copy, Debug)]
struct Axis {
    bias: f32,
    scale: f32,
}

#[inline]
fn signed(bytes: &[u8], at: usize) -> f32 {
    f32::from(i16::from_le_bytes([bytes[at], bytes[at + 1]]))
}

impl Axis {
    fn gyro_default() -> Self {
        Self { bias: 0.0, scale: 1.0 / COUNTS_PER_DPS }
    }

    fn accel_default() -> Self {
        Self { bias: 0.0, scale: 1.0 / ACCEL_COUNTS_PER_G }
    }

    fn parse_gyro(bias: f32, plus: f32, minus: f32, speed: f32) -> Self {
        let span = (plus - bias).abs() + (minus - bias).abs();
        if span > 0.0 && bias.abs() <= 1024.0 {
            let scale = speed / span;
            if (0.5 / COUNTS_PER_DPS..=1.5 / COUNTS_PER_DPS).contains(&scale) {
                return Self { bias, scale };
            }
        }
        Self::gyro_default()
    }

    fn parse_accel(plus: f32, minus: f32) -> Self {
        let range_2g = plus - minus;
        if range_2g > 0.0 {
            let bias = plus - range_2g * 0.5;
            let scale = 2.0 / range_2g;
            if bias.abs() <= 2048.0
                && (0.5 / ACCEL_COUNTS_PER_G..=1.5 / ACCEL_COUNTS_PER_G).contains(&scale)
            {
                return Self { bias, scale };
            }
        }
        Self::accel_default()
    }

    fn rate(self, raw: f32) -> f32 {
        (raw - self.bias) * self.scale
    }
}

#[derive(Clone, Copy, Debug)]
pub struct ImuCalibration {
    gyro: [Axis; 3],
    accel: [Axis; 3],
}

impl Default for ImuCalibration {
    fn default() -> Self {
        Self {
            gyro: [Axis::gyro_default(); 3],
            accel: [Axis::accel_default(); 3],
        }
    }
}

impl ImuCalibration {
    pub fn from_feature(pad: Sony, data: &[u8], bluetooth: bool, dongle: bool) -> Self {
        let valid_header = match pad {
            Sony::DualSense => data.len() >= 35 && data[0] == 0x05,
            Sony::DualShock4 => data.len() >= 35 && matches!(data[0], 0x02 | 0x05),
        };
        if !valid_header {
            return Self::default();
        }
        let pitch_bias = signed(data, 1);
        let yaw_bias = signed(data, 3);
        let roll_bias = signed(data, 5);
        // DualShock 4 stores (P+, Y+, R+, P-, Y-, R-) over BT/dongle, versus
        // paired +/- axes over wired USB (`SDL_hidapi_ps4.c:549-563`).
        let (p_plus, p_minus, y_plus, y_minus, r_plus, r_minus) =
            if pad == Sony::DualShock4 && (bluetooth || dongle) {
                (
                    signed(data, 7),
                    signed(data, 13),
                    signed(data, 9),
                    signed(data, 15),
                    signed(data, 11),
                    signed(data, 17),
                )
            } else {
                (
                    signed(data, 7),
                    signed(data, 9),
                    signed(data, 11),
                    signed(data, 13),
                    signed(data, 15),
                    signed(data, 17),
                )
            };
        let speed = signed(data, 19) + signed(data, 21);
        let gyro = [
            Axis::parse_gyro(pitch_bias, p_plus, p_minus, speed),
            Axis::parse_gyro(yaw_bias, y_plus, y_minus, speed),
            Axis::parse_gyro(roll_bias, r_plus, r_minus, speed),
        ];
        let accel = [
            Axis::parse_accel(signed(data, 23), signed(data, 25)),
            Axis::parse_accel(signed(data, 27), signed(data, 29)),
            Axis::parse_accel(signed(data, 31), signed(data, 33)),
        ];
        Self { gyro, accel }
    }
}

/// Gravity vector in controller local coordinates (pointing down, i.e. `-accel_norm`),
/// updated continuously via complementary gyro+accel fusion so Player/World-Space
/// projections are immediately accurate when gyro aiming activates.
#[derive(Clone, Copy, Debug, Default)]
struct GravityFusion {
    grav: [f32; 3],
    ready: bool,
}

impl GravityFusion {
    fn update(&mut self, gyro_dps: [f32; 3], accel_g: [f32; 3], dt_s: f32) {
        let a_mag = (accel_g[0] * accel_g[0] + accel_g[1] * accel_g[1] + accel_g[2] * accel_g[2]).sqrt();
        if !a_mag.is_finite() || a_mag < 0.05 {
            self.ready = false;
            return;
        }
        let target = [-accel_g[0] / a_mag, -accel_g[1] / a_mag, -accel_g[2] / a_mag];
        if !self.ready || dt_s <= 0.0 || dt_s > 0.1 {
            self.grav = target;
            self.ready = true;
            return;
        }
        // Rotate existing gravity vector by inverse controller rotation (-gyro * dt).
        let to_rad = std::f32::consts::PI / 180.0 * dt_s;
        let wx = gyro_dps[0] * to_rad;
        let wy = gyro_dps[1] * to_rad;
        let wz = gyro_dps[2] * to_rad;
        let [gx, gy, gz] = self.grav;
        let rx = gx - (wy * gz - wz * gy);
        let ry = gy - (wz * gx - wx * gz);
        let rz = gz - (wx * gy - wy * gx);
        // Pull gently toward accelerometer down vector when near 1 g (less when shaken).
        let accel_dev = (a_mag - 1.0).abs();
        let gain = if accel_dev < 0.15 { 1.0 - (-dt_s * 4.0).exp() } else { 1.0 - (-dt_s * 0.5).exp() };
        let bx = rx + gain * (target[0] - rx);
        let by = ry + gain * (target[1] - ry);
        let bz = rz + gain * (target[2] - rz);
        let len = (bx * bx + by * by + bz * bz).sqrt();
        if len > 1e-5 {
            self.grav = [bx / len, by / len, bz / len];
            self.ready = true;
        } else {
            self.grav = target;
        }
    }

    fn project(&self, space: GyroSpace, gyro_dps: [f32; 3]) -> (f32, f32) {
        let [gx, gy, gz] = gyro_dps;
        if !self.ready || space == GyroSpace::Local {
            return (-gy, gx);
        }
        let [vx, vy, vz] = self.grav;
        match space {
            GyroSpace::Local => (-gy, gx),
            GyroSpace::Player => {
                // World gravity yaw (relaxed 1.41x up to full Y/Z norm) + local pitch.
                // Ref: GamepadMotionHelpers::CalculatePlayerSpaceGyro (MIT).
                let world_yaw = -(vy * gy + vz * gz);
                let yz = gy.hypot(gz);
                let yaw = (world_yaw.abs() * 1.41).min(yz).copysign(world_yaw);
                (-yaw, gx)
            }
            GyroSpace::World => {
                // Full gravity-axis yaw + gravity-plane pitch projection.
                // Ref: GamepadMotionHelpers::CalculateWorldSpaceGyro (MIT).
                let world_yaw = -(vx * gx + vy * gy + vz * gz);
                let px = 1.0 - vx * vx;
                let py = -vy * vx;
                let pz = -vz * vx;
                let p_len2 = px * px + py * py + pz * pz;
                let pitch = if p_len2 > 1e-6 {
                    let inv = p_len2.sqrt().recip();
                    let dot = (px * gx + py * gy + pz * gz) * inv;
                    let side_reduce = ((vy.abs().max(vz.abs()) - 0.125) / 0.125).clamp(0.0, 1.0);
                    side_reduce * dot
                } else {
                    0.0
                };
                (-world_yaw, pitch)
            }
        }
    }
}

/// Time-weighted 250 ms window stillness estimator for automatic rest-bias learning.
#[derive(Clone, Copy, Debug, Default)]
struct StillnessBias {
    bias: [f32; 3],
    elapsed: f32,
    samples: u32,
    mean_g: [f32; 3],
    var_g: [f32; 3],
    mean_a: [f32; 3],
    var_a: [f32; 3],
    has_accel: bool,
}

impl StillnessBias {
    fn reset_window(&mut self) {
        self.elapsed = 0.0;
        self.samples = 0;
        self.mean_g = [0.0; 3];
        self.var_g = [0.0; 3];
        self.mean_a = [0.0; 3];
        self.var_a = [0.0; 3];
        self.has_accel = false;
    }

    fn update(&mut self, gyro_dps: [f32; 3], accel_g: Option<[f32; 3]>, dt_s: f32) {
        if dt_s <= 0.0 || dt_s > 0.1 {
            self.reset_window();
            return;
        }
        let res = (gyro_dps[0] - self.bias[0]).hypot(gyro_dps[1] - self.bias[1]);
        let res = res.hypot(gyro_dps[2] - self.bias[2]);
        let accel_bad = accel_g.is_some_and(|a| {
            let mag = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
            !mag.is_finite() || (mag - 1.0).abs() > 0.20
        });
        if res > 6.0 || accel_bad {
            self.reset_window();
            return;
        }
        self.elapsed += dt_s;
        self.samples += 1;
        for i in 0..3 {
            let dg = gyro_dps[i] - self.mean_g[i];
            self.mean_g[i] += dg * dt_s / self.elapsed;
            self.var_g[i] += dt_s * dg * (gyro_dps[i] - self.mean_g[i]);
        }
        if let Some(a) = accel_g {
            self.has_accel = true;
            for i in 0..3 {
                let da = a[i] - self.mean_a[i];
                self.mean_a[i] += da * dt_s / self.elapsed;
                self.var_a[i] += dt_s * da * (a[i] - self.mean_a[i]);
            }
        }
        if self.elapsed < 0.25 {
            return;
        }
        let g_var = (self.var_g[0] + self.var_g[1] + self.var_g[2]) / self.elapsed;
        let a_var = (self.var_a[0] + self.var_a[1] + self.var_a[2]) / self.elapsed;
        let a_norm = (self.mean_a[0] * self.mean_a[0]
            + self.mean_a[1] * self.mean_a[1]
            + self.mean_a[2] * self.mean_a[2])
        .sqrt();
        let mean_res = (self.mean_g[0] - self.bias[0])
            .hypot(self.mean_g[1] - self.bias[1])
            .hypot(self.mean_g[2] - self.bias[2]);
        let accel_steady = !self.has_accel || ((a_norm - 1.0).abs() < 0.08 && a_var < 0.025 * 0.025);
        // Tight threshold (variance < 0.9 deg/s^2, mean residual < 3 deg/s) prevents learning while intentionally panning.
        if self.samples >= 10 && g_var < 0.9 && mean_res < 3.0 && accel_steady {
            let alpha = 1.0 - (-self.elapsed / 1.5).exp();
            for i in 0..3 {
                let next = self.bias[i] + alpha * (self.mean_g[i] - self.bias[i]);
                self.bias[i] = next.clamp(-AUTO_CAL_MAX_BIAS_DPS, AUTO_CAL_MAX_BIAS_DPS);
            }
        }
        self.reset_window();
    }
}

#[derive(Clone, Copy)]
pub struct Motion {
    at: Instant,
    x: f32,
    y: f32,
    radians: [f32; 2],
}

impl Motion {
    // Replace the fallback stick velocity, but sum *all* angular increments
    // until the camera drains them. None means release/lost sensor, not rest.
    pub fn record(slot: &mut Option<Self>, next: Option<Self>) {
        *slot = next.map(|mut current| {
            if let Some(previous) = slot.as_ref()
                && current.at.saturating_duration_since(previous.at) < MAX_AGE
            {
                current.radians[0] += previous.radians[0];
                current.radians[1] += previous.radians[1];
            }
            current
        });
    }

    pub fn drain(&mut self, now: Instant) -> [f32; 2] {
        let angle = std::mem::take(&mut self.radians);
        if now.saturating_duration_since(self.at) < MAX_AGE {
            angle
        } else {
            [0.0; 2]
        }
    }

    // Apply to a fresh copy on every game poll. A stalled HID/SDL reader must
    // never keep turning the camera or accumulate input between polls.
    pub fn blend(self, now: Instant, x: &mut f32, y: &mut f32) {
        if now.saturating_duration_since(self.at) < MAX_AGE {
            *x = (*x + self.x).clamp(-1.0, 1.0);
            *y = (*y + self.y).clamp(-1.0, 1.0);
        }
    }
}

#[derive(Clone, Copy)]
enum TimestampKind {
    DualSense3Mhz,
    Ds4Tick,
}

pub struct Tracker {
    cal: ImuCalibration,
    settings: Settings,
    last_sample: Option<Instant>,
    last_active: Option<Instant>,
    sensor_tick: u32,
    tick_initialized: bool,
    last_sdl_ns: u64,
    sdl_ts_initialized: bool,
    native: bool,
    filtered: (f32, f32),
    fusion: GravityFusion,
    stillness: StillnessBias,
    driving_toggle_on: bool,
    prev_r3_down: bool,
}

impl Tracker {
    pub fn from_env(pad: Sony, feature: &[u8], bluetooth: bool, dongle: bool) -> Option<Self> {
        let settings = Settings::from_env()?;
        let cal = ImuCalibration::from_feature(pad, feature, bluetooth, dongle);
        Some(Self::with_settings(cal, settings))
    }

    pub fn sdl_from_env() -> Option<Self> {
        let settings = Settings::from_env()?;
        Some(Self::with_settings(ImuCalibration::default(), settings))
    }

    #[cfg(test)]
    pub(crate) fn new(feature: &[u8], gain_x: f32, gain_y: f32, smoothing_ms: f32) -> Self {
        Self::with_settings(
            ImuCalibration::from_feature(Sony::DualSense, feature, false, false),
            Settings {
                gain_x,
                gain_y,
                smoothing_ms,
                tightening_dps: 0.0,
                deadzone_dps: 0.0,
                accel_max: 1.0,
                activation: ActivationMode::L2Hold,
                space: GyroSpace::Local,
                driving: DrivingMode::L2Hold,
                auto_calibrate: false,
                ..Settings::default()
            },
        )
    }

    pub(crate) fn with_settings(cal: ImuCalibration, settings: Settings) -> Self {
        Self {
            cal,
            settings,
            last_sample: None,
            last_active: None,
            sensor_tick: 0,
            tick_initialized: false,
            last_sdl_ns: 0,
            sdl_ts_initialized: false,
            native: false,
            filtered: (0.0, 0.0),
            fusion: GravityFusion::default(),
            stillness: StillnessBias::default(),
            driving_toggle_on: false,
            prev_r3_down: false,
        }
    }

    pub fn use_native_look(&mut self) {
        self.native = true;
    }

    /// Reads one Sony HID input report (DualSense USB `0x01`/BT `0x31`, or
    /// DualShock 4 USB `0x01`/BT `0x11`), using global game context.
    pub fn sample_sony(
        &mut self,
        pad: Sony,
        data: &[u8],
        bluetooth: bool,
        l2: f32,
        buttons: u32,
        now: Instant,
    ) -> Option<Motion> {
        self.sample_sony_with_context(pad, data, bluetooth, l2, buttons, SampleContext::from_globals(), now)
    }

    #[cfg(test)]
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn sample_sony_at_seat(
        &mut self,
        pad: Sony,
        data: &[u8],
        bluetooth: bool,
        l2: f32,
        buttons: u32,
        in_driving_seat: bool,
        now: Instant,
    ) -> Option<Motion> {
        self.sample_sony_with_context(
            pad,
            data,
            bluetooth,
            l2,
            buttons,
            SampleContext {
                in_driving_seat,
                ..SampleContext::default()
            },
            now,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn sample_sony_with_context(
        &mut self,
        pad: Sony,
        data: &[u8],
        bluetooth: bool,
        l2: f32,
        buttons: u32,
        ctx: SampleContext,
        now: Instant,
    ) -> Option<Motion> {
        let Some((gyro_off, accel_off, tick, ts_kind)) = sony_sensor_layout(pad, data, bluetooth) else {
            self.reset_active();
            self.tick_initialized = false;
            self.last_sample = None;
            return None;
        };
        let dt_step = self.compute_tick_dt(tick, ts_kind, now);
        let raw_gyro = [
            self.cal.gyro[0].rate(signed(data, gyro_off)),
            self.cal.gyro[1].rate(signed(data, gyro_off + 2)),
            self.cal.gyro[2].rate(signed(data, gyro_off + 4)),
        ];
        let raw_accel = [
            self.cal.accel[0].rate(signed(data, accel_off)),
            self.cal.accel[1].rate(signed(data, accel_off + 2)),
            self.cal.accel[2].rate(signed(data, accel_off + 4)),
        ];
        self.process_sample(raw_gyro, Some(raw_accel), dt_step, l2, buttons, ctx, now)
    }

    /// Reads one pre-calibrated SDL3 sensor sample (`gyro_rad_s` in rad/s,
    /// `accel_mps2` in m/s^2) using the host clock.
    #[cfg(test)]
    pub fn sample_sdl(
        &mut self,
        gyro_rad_s: [f32; 3],
        accel_mps2: Option<[f32; 3]>,
        l2: f32,
        buttons: u32,
        now: Instant,
    ) -> Option<Motion> {
        self.sample_sdl_ts(gyro_rad_s, accel_mps2, 0, l2, buttons, now)
    }

    /// Reads one pre-calibrated SDL3 sensor sample using SDL's monotonic
    /// `sensor_timestamp` in nanoseconds when non-zero (preventing stale/duplicate
    /// integration), falling back to `now` when `0`.
    pub fn sample_sdl_ts(
        &mut self,
        gyro_rad_s: [f32; 3],
        accel_mps2: Option<[f32; 3]>,
        sensor_ns: u64,
        l2: f32,
        buttons: u32,
        now: Instant,
    ) -> Option<Motion> {
        self.sample_sdl_with_context(
            gyro_rad_s,
            accel_mps2,
            sensor_ns,
            l2,
            buttons,
            SampleContext::from_globals(),
            now,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn sample_sdl_with_context(
        &mut self,
        gyro_rad_s: [f32; 3],
        accel_mps2: Option<[f32; 3]>,
        sensor_ns: u64,
        l2: f32,
        buttons: u32,
        ctx: SampleContext,
        now: Instant,
    ) -> Option<Motion> {
        let host_dt = self
            .last_sample
            .map(|t| now.saturating_duration_since(t))
            .filter(|dt| *dt < MAX_AGE)
            .map(|dt| dt.min(MAX_STEP));
        self.last_sample = Some(now);
        let dt_step = if sensor_ns != 0 {
            let prev = self.last_sdl_ns;
            let was_init = self.sdl_ts_initialized;
            self.last_sdl_ns = sensor_ns;
            self.sdl_ts_initialized = true;
            if was_init {
                if sensor_ns <= prev {
                    Some(Duration::ZERO)
                } else {
                    let delta = Duration::from_nanos(sensor_ns - prev);
                    if delta < MAX_AGE { Some(delta.min(MAX_STEP)) } else { host_dt }
                }
            } else {
                host_dt
            }
        } else {
            host_dt
        };
        let rad_to_deg = 180.0 / std::f32::consts::PI;
        let gyro_dps = [
            gyro_rad_s[0] * rad_to_deg,
            gyro_rad_s[1] * rad_to_deg,
            gyro_rad_s[2] * rad_to_deg,
        ];
        let accel_g = accel_mps2.map(|a| {
            [
                a[0] / STANDARD_GRAVITY,
                a[1] / STANDARD_GRAVITY,
                a[2] / STANDARD_GRAVITY,
            ]
        });
        self.process_sample(
            gyro_dps,
            accel_g,
            dt_step,
            l2,
            buttons,
            ctx,
            now,
        )
    }

    /// Backwards-compatible DualSense entry point used by existing tests.
    #[cfg(test)]
    pub fn sample(&mut self, data: &[u8], bluetooth: bool, l2: f32, now: Instant) -> Option<Motion> {
        self.sample_sony_at_seat(Sony::DualSense, data, bluetooth, l2, 0, false, now)
    }

    fn reset_active(&mut self) {
        self.last_active = None;
        self.filtered = (0.0, 0.0);
    }

    fn compute_tick_dt(&mut self, tick: u32, kind: TimestampKind, now: Instant) -> Option<Duration> {
        let host_dt = self
            .last_sample
            .map(|t| now.saturating_duration_since(t))
            .filter(|dt| *dt < MAX_AGE);
        self.last_sample = Some(now);

        let dt = if self.tick_initialized {
            match kind {
                TimestampKind::DualSense3Mhz => {
                    let ticks = tick.wrapping_sub(self.sensor_tick);
                    if ticks == 0 && tick != 0 {
                        Some(Duration::ZERO)
                    } else if (1..=36_000).contains(&ticks) {
                        Some(Duration::from_secs_f32(ticks as f32 / PS5_SENSOR_HZ))
                    } else {
                        host_dt.map(|d| d.min(MAX_STEP))
                    }
                }
                TimestampKind::Ds4Tick => {
                    let ticks = (tick as u16).wrapping_sub(self.sensor_tick as u16);
                    if ticks == 0 && tick != 0 {
                        Some(Duration::ZERO)
                    } else if (1..=3_000).contains(&ticks) {
                        Some(Duration::from_secs_f32(ticks as f32 / DS4_SENSOR_HZ))
                    } else {
                        host_dt.map(|d| d.min(MAX_STEP))
                    }
                }
            }
        } else {
            host_dt.map(|d| d.min(MAX_STEP))
        };
        self.sensor_tick = tick;
        self.tick_initialized = true;
        dt
    }

    fn l2_held(&self, l2: f32, now: Instant) -> bool {
        let was_active = self
            .last_active
            .is_some_and(|t| now.saturating_duration_since(t) < MAX_AGE);
        let threshold = if was_active { STOP_L2 } else { START_L2 };
        l2 >= threshold
    }

    fn update_activation(&mut self, l2: f32, buttons: u32, ctx: SampleContext, now: Instant) -> bool {
        let r3_down = buttons & RIGHT_STICK != 0;
        let r3_rising = r3_down && !self.prev_r3_down;
        self.prev_r3_down = r3_down;

        if !ctx.in_driving_seat {
            self.driving_toggle_on = false;
        }
        if ctx.paused {
            return false;
        }

        if matches!(self.settings.activation, ActivationMode::WeaponHeld | ActivationMode::L2OrWeapon)
            && ctx.weapon_detection_ready
            && ctx.weapon_held
        {
            return true;
        }

        if !ctx.in_driving_seat {
            return match self.settings.activation {
                ActivationMode::L2Hold => self.l2_held(l2, now),
                ActivationMode::WeaponHeld => {
                    if ctx.weapon_detection_ready {
                        ctx.weapon_held
                    } else {
                        self.l2_held(l2, now)
                    }
                }
                ActivationMode::L2OrWeapon => {
                    (ctx.weapon_detection_ready && ctx.weapon_held) || self.l2_held(l2, now)
                }
                ActivationMode::AlwaysOn => true,
            };
        }

        match self.settings.driving {
            DrivingMode::Off => {
                self.driving_toggle_on = false;
                false
            }
            DrivingMode::L2Hold => {
                self.driving_toggle_on = false;
                self.l2_held(l2, now)
            }
            DrivingMode::R3Toggle => {
                if r3_rising {
                    self.driving_toggle_on = !self.driving_toggle_on;
                }
                self.driving_toggle_on
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn process_sample(
        &mut self,
        raw_gyro_dps: [f32; 3],
        accel_g: Option<[f32; 3]>,
        step_dt: Option<Duration>,
        l2: f32,
        buttons: u32,
        ctx: SampleContext,
        now: Instant,
    ) -> Option<Motion> {
        let sensor_dt_s = step_dt.unwrap_or_default().as_secs_f32();
        let active = self.update_activation(l2, buttons, ctx, now);
        // Only learn rest bias while gyro aiming is inactive so steady, slow pans
        // (< 3 deg/s while active) can never be learned as sensor bias.
        if self.settings.auto_calibrate && !active && sensor_dt_s > 0.0 {
            self.stillness.update(raw_gyro_dps, accel_g, sensor_dt_s);
        } else {
            self.stillness.reset_window();
        }
        let cal_gyro = [
            raw_gyro_dps[0] - self.stillness.bias[0],
            raw_gyro_dps[1] - self.stillness.bias[1],
            raw_gyro_dps[2] - self.stillness.bias[2],
        ];
        if let Some(accel) = accel_g {
            self.fusion.update(cal_gyro, accel, sensor_dt_s);
        }

        if !active {
            self.reset_active();
            return None;
        }

        let active_dt = self
            .last_active
            .map(|t| now.saturating_duration_since(t))
            .filter(|dt| *dt < MAX_AGE)
            .and(step_dt);
        self.last_active = Some(now);

        let (mut x, mut y) = self.fusion.project(self.settings.space, cal_gyro);
        if self.native {
            // Ignore one count at rest, fading to full response at two. Apply before
            // smoothing so brief corrections keep their angle across reports.
            let fraction = ((x.hypot(y) * COUNTS_PER_DPS - 1.125) / 0.875).clamp(0.0, 1.0);
            let weight = fraction * fraction * (3.0 - 2.0 * fraction);
            x *= weight;
            y *= weight;
        }

        // First active report after pressing L2/R3 has no active elapsed dt: clear
        // the filter instead of seeding a trigger-squeeze impulse.
        if self.native && active_dt.is_none() {
            self.filtered = (0.0, 0.0);
        } else if let Some(dt) = active_dt.filter(|_| self.settings.smoothing_ms > 0.0) {
            let alpha = 1.0 - (-dt.as_secs_f32() * 1000.0 / self.settings.smoothing_ms).exp();
            self.filtered.0 += alpha * (x - self.filtered.0);
            self.filtered.1 += alpha * (y - self.filtered.1);
            if self.native
                && x == 0.0
                && y == 0.0
                && self.filtered.0.abs().max(self.filtered.1.abs()) < 1e-6
            {
                self.filtered = (0.0, 0.0);
            }
        } else {
            self.filtered = (x, y);
        }

        let (mut x, mut y) = self.filtered;
        let speed = x.hypot(y);
        if self.native {
            if self.settings.deadzone_dps > 0.0 && speed <= self.settings.deadzone_dps {
                return Some(Motion {
                    at: now,
                    x: 0.0,
                    y: 0.0,
                    radians: [0.0; 2],
                });
            }
            if self.settings.tightening_dps > 0.0 && speed < self.settings.tightening_dps {
                let s = speed / self.settings.tightening_dps;
                x *= s;
                y *= s;
            }
            let accel = self.settings.accel_scale(x.hypot(y));
            let scale = active_dt.unwrap_or_default().as_secs_f32()
                * (std::f32::consts::PI / 180.0)
                * accel;
            return Some(Motion {
                at: now,
                x: 0.0,
                y: 0.0,
                radians: [x * self.settings.gain_x * scale, y * self.settings.gain_y * scale],
            });
        }

        let min_dps = STICK_NOISE_DPS.max(self.settings.deadzone_dps);
        if speed <= min_dps {
            return None;
        }
        if self.settings.tightening_dps > 0.0 && speed < self.settings.tightening_dps {
            let s = speed / self.settings.tightening_dps;
            x *= s;
            y *= s;
        }
        let filtered_speed = x.hypot(y).max(1e-6);
        let accel = self.settings.accel_scale(filtered_speed);
        let scale = (filtered_speed - min_dps).max(0.0) / filtered_speed / FULL_SCALE_DPS * accel;
        let (x, y) = (x * self.settings.gain_x * scale, y * self.settings.gain_y * scale);
        let radius = x.hypot(y);
        if radius <= 1e-6 {
            return None;
        }
        let factor = (STICK_DEADZONE + (1.0 - STICK_DEADZONE) * radius.min(1.0)) / radius;
        Some(Motion {
            at: now,
            x: x * factor,
            y: y * factor,
            radians: [0.0; 2],
        })
    }
}

/// Returns `(gyro_off, accel_off, tick, ts_kind)` for a DualSense or DualShock 4 HID input report.
fn sony_sensor_layout(
    pad: Sony,
    data: &[u8],
    bluetooth: bool,
) -> Option<(usize, usize, u32, TimestampKind)> {
    let report_id = *data.first()?;
    match (pad, bluetooth, report_id, data.len()) {
        (Sony::DualSense, false, 0x01, 64..) => {
            let tick = u32::from_le_bytes([data[28], data[29], data[30], data[31]]);
            Some((16, 22, tick, TimestampKind::DualSense3Mhz))
        }
        (Sony::DualSense, true, 0x31, 78..) => {
            let tick = u32::from_le_bytes([data[29], data[30], data[31], data[32]]);
            Some((17, 23, tick, TimestampKind::DualSense3Mhz))
        }
        (Sony::DualShock4, false, 0x01, 25..) => {
            let tick = u32::from(u16::from_le_bytes([data[10], data[11]]));
            Some((13, 19, tick, TimestampKind::Ds4Tick))
        }
        (Sony::DualShock4, true, 0x11, 27..) => {
            let tick = u32::from(u16::from_le_bytes([data[12], data[13]]));
            Some((15, 21, tick, TimestampKind::Ds4Tick))
        }
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn dualsense_usb(pitch: i16, yaw: i16) -> [u8; 64] {
        let mut data = [0; 64];
        data[0] = 1;
        data[16..18].copy_from_slice(&pitch.to_le_bytes());
        data[18..20].copy_from_slice(&yaw.to_le_bytes());
        // Flat on desk: +Y = +1g (8192 counts)
        data[24..26].copy_from_slice(&8192_i16.to_le_bytes());
        data
    }

    fn ds4_usb(pitch: i16, yaw: i16, roll: i16, tick: u16) -> [u8; 64] {
        let mut data = [0; 64];
        data[0] = 0x01;
        data[10..12].copy_from_slice(&tick.to_le_bytes());
        data[13..15].copy_from_slice(&pitch.to_le_bytes());
        data[15..17].copy_from_slice(&yaw.to_le_bytes());
        data[17..19].copy_from_slice(&roll.to_le_bytes());
        // Flat: AccelY = +1g
        data[21..23].copy_from_slice(&8192_i16.to_le_bytes());
        data
    }

    #[test]
    fn short_rotation_between_polls_survives_a_rest_report_and_drains_once() {
        let mut pad = Tracker::new(&[], 2.5, -1.0, 0.0);
        pad.use_native_look();
        let now = Instant::now();
        let mut pending = None;
        for (tick, pitch, yaw) in [(0_u32, 0, 0), (3000, 16, -10), (6000, 0, 0)] {
            let mut data = dualsense_usb(pitch, yaw);
            data[28..32].copy_from_slice(&tick.to_le_bytes());
            Motion::record(&mut pending, pad.sample(&data, false, 1.0, now));
        }
        let mut motion = pending.unwrap();
        let (mut x, mut y) = (0.1, -0.3);
        motion.blend(now, &mut x, &mut y);
        assert_eq!((x, y), (0.1, -0.3));
        let [dx, dy] = motion.drain(now);
        assert!((dx.to_degrees() - 0.0015625).abs() < 1e-6);
        assert!((dy.to_degrees() + 0.001).abs() < 1e-6);
        assert_eq!(motion.drain(now), [0.0; 2]);
    }

    #[test]
    fn native_angle_is_independent_of_report_and_camera_rates() {
        for step in [1_u32, 4, 8] {
            for frame in [8_u32, 16, 32] {
                let mut pad = Tracker::new(&[], 2.5, 1.0, 0.0);
                pad.use_native_look();
                let mut pending = None;
                let start = Instant::now();
                let mut degrees = 0.0_f32;
                for ms in (0_u32..=320).step_by(step as usize) {
                    let mut data = dualsense_usb(0, -160);
                    let tick = (u32::MAX - 6000).wrapping_add(ms * 3000);
                    data[28..32].copy_from_slice(&tick.to_le_bytes());
                    let now = start + Duration::from_millis(u64::from(ms));
                    Motion::record(&mut pending, pad.sample(&data, false, 1.0, now));
                    if ms % frame == 0 {
                        degrees += pending.as_mut().unwrap().drain(now)[0].to_degrees();
                    }
                }
                assert!((degrees - 8.0).abs() < 0.0001);
            }
        }
    }

    #[test]
    fn native_usb_rejects_one_count_and_preserves_two_in_either_direction() {
        let mut pad = Tracker::new(&[], 1.0, 1.0, 0.0);
        pad.use_native_look();
        let now = Instant::now();
        let mut first = pad.sample(&dualsense_usb(0, -2), false, 1.0, now).unwrap();
        assert_eq!(first.drain(now), [0.0; 2]);
        for (i, yaw) in [0, -1, -2, 2, -4, -10].into_iter().enumerate() {
            let at = now + Duration::from_millis(4 * (i as u64 + 1));
            let mut motion = pad.sample(&dualsense_usb(0, yaw), false, 1.0, at).unwrap();
            let degrees = motion.drain(at)[0].to_degrees();
            if yaw == -1 {
                assert_eq!(degrees, 0.0);
            } else {
                let expected = -f32::from(yaw) / 16.0 * 0.004;
                assert!((degrees - expected).abs() < 1e-8);
            }
        }
    }

    #[test]
    fn native_l2_squeeze_does_not_seed_high_smoothing() {
        let mut pad = Tracker::new(&[], 1.0, 1.0, 32.0);
        pad.use_native_look();
        let start = Instant::now();
        for ms in (0..=64).step_by(4) {
            let at = start + Duration::from_millis(ms);
            let report = dualsense_usb(if ms == 0 { 160 } else { 1 }, 0);
            let mut motion = pad.sample(&report, false, 1.0, at).unwrap();
            assert_eq!(motion.drain(at), [0.0; 2]);
        }
        let at = start + Duration::from_millis(68);
        let mut motion = pad.sample(&dualsense_usb(2, 0), false, 1.0, at).unwrap();
        assert!(motion.drain(at)[1] > 0.0);
    }

    #[test]
    fn native_low_smoothing_keeps_a_brief_correction_between_frames() {
        for step in [1_u32, 4] {
            let mut pad = Tracker::new(&[], 2.5, 2.5, 8.0);
            pad.use_native_look();
            let start = Instant::now();
            let mut pending = None;
            let mut total = 0.0;
            for ms in (0_u32..=128).step_by(step as usize) {
                let mut data = match ms {
                    1..=4 => dualsense_usb(2, 0),
                    5..=12 if ms % (2 * step) == 0 => dualsense_usb(0, 1),
                    5..=12 => dualsense_usb(0, -1),
                    _ => dualsense_usb(0, 0),
                };
                data[28..32].copy_from_slice(&(ms * 3000).to_le_bytes());
                let now = start + Duration::from_millis(u64::from(ms));
                Motion::record(&mut pending, pad.sample(&data, false, 1.0, now));
                if ms % 32 == 0 {
                    let [dx, dy] = pending.as_mut().unwrap().drain(now);
                    if ms == 32 {
                        assert!(dy.to_degrees() > 0.0012);
                    } else if ms == 128 {
                        assert_eq!([dx, dy], [0.0; 2]);
                    }
                    total += dy.to_degrees();
                    assert!(dx.to_degrees().abs() < 0.00001);
                }
            }
            assert!((total - 0.00125).abs() < 1e-7);
        }
    }

    #[test]
    fn release_silence_and_stale_samples_never_replay_motion() {
        let mut pad = Tracker::new(&[], 1.0, 1.0, 0.0);
        pad.use_native_look();
        let now = Instant::now();
        let later = now + Duration::from_millis(4);
        let mut pending = pad.sample(&dualsense_usb(0, -160), false, 1.0, now);
        Motion::record(&mut pending, pad.sample(&dualsense_usb(0, -160), false, 1.0, later));
        assert!(pending.unwrap().radians[0] > 0.0);
        assert_eq!(pending.unwrap().drain(later + MAX_AGE), [0.0; 2]);
        Motion::record(&mut pending, pad.sample(&dualsense_usb(0, -160), false, 0.0, later));
        assert!(pending.is_none());
        let mut rest = pad.sample(&dualsense_usb(0, -160), false, 1.0, later + MAX_AGE).unwrap();
        assert_eq!(rest.drain(later + MAX_AGE), [0.0; 2]);
    }

    #[test]
    fn usb_l2_hysteresis_and_release_are_per_pad() {
        let now = Instant::now();
        let data = dualsense_usb(160, -320);
        let mut pad = Tracker::new(&[], 1.0, 1.0, 8.0);
        let mut other = Tracker::new(&[], 1.0, 1.0, 8.0);
        assert!(pad.sample(&data, false, 0.12, now).is_none());
        let motion = pad.sample(&data, false, 0.2, now).unwrap();
        assert!(motion.x > motion.y && motion.y > 0.0);
        assert!(pad.sample(&data, false, 0.12, now).is_some());
        assert!(other.sample(&data, false, 0.0, now).is_none());
        assert!(pad.sample(&data, false, 0.09, now).is_none());
        assert!(pad.sample(&dualsense_usb(0, 0), false, 1.0, now).is_none());
    }

    #[test]
    fn calibration_corrects_bias_and_invalid_calibration_is_bounded() {
        let mut feature = [0; 41];
        feature[0] = 5;
        for (i, n) in [(1, 80_i16), (3, -120), (7, 1600), (9, -1600), (11, 1600), (13, -1600), (19, 100), (21, 100)] {
            feature[i..i + 2].copy_from_slice(&n.to_le_bytes());
        }
        let mut pad = Tracker::new(&feature, 1.0, 1.0, 0.0);
        let now = Instant::now();
        assert!(pad.sample(&dualsense_usb(82, -121), false, 1.0, now).is_none());
        assert_eq!(pad.cal.gyro[0].rate(240.0), 10.0);
        feature[7..11].fill(0);
        let fallback = ImuCalibration::from_feature(Sony::DualSense, &feature, false, false);
        assert_eq!(fallback.gyro[0].rate(160.0), 10.0);
    }

    #[test]
    fn dualshock4_usb_bt_and_calibration_order_work_accurately() {
        // DS4 BT swaps +/- feature order (P+, Y+, R+, P-, Y-, R-) compared to wired USB.
        let mut bt_feat = [0u8; 37];
        bt_feat[0] = 0x05;
        for (i, n) in [
            (1, 10_i16),
            (3, -20),
            (5, 5),
            (7, 1600),   // P+
            (9, 1600),   // Y+
            (11, 1600),  // R+
            (13, -1600), // P-
            (15, -1600), // Y-
            (17, -1600), // R-
            (19, 100),
            (21, 100),
        ] {
            bt_feat[i..i + 2].copy_from_slice(&n.to_le_bytes());
        }
        let cal = ImuCalibration::from_feature(Sony::DualShock4, &bt_feat, true, false);
        assert_eq!(cal.gyro[0].bias, 10.0);
        assert_eq!(cal.gyro[1].bias, -20.0);
        assert_eq!(cal.gyro[0].rate(170.0), 10.0);

        let mut pad = Tracker::with_settings(
            ImuCalibration::default(),
            Settings {
                smoothing_ms: 0.0,
                tightening_dps: 0.0,
                deadzone_dps: 0.0,
                space: GyroSpace::Local,
                auto_calibrate: false,
                ..Settings::default()
            },
        );
        pad.use_native_look();
        let t0 = Instant::now();
        // 750 DS4 ticks @ 187.5 kHz = 4 ms; yaw = -160 -> +10 deg/s right -> 0.04 deg
        assert!(pad.sample_sony_at_seat(Sony::DualShock4, &ds4_usb(0, -160, 0, 0), false, 1.0, 0, false, t0).is_some());
        let t1 = t0 + Duration::from_millis(4);
        let mut m = pad
            .sample_sony_at_seat(Sony::DualShock4, &ds4_usb(0, -160, 0, 750), false, 1.0, 0, false, t1)
            .unwrap();
        let [dx, _] = m.drain(t1);
        assert!((dx.to_degrees() - 0.04).abs() < 1e-5);

        // Bluetooth 0x11 packet (+2 byte offset)
        let usb = ds4_usb(0, -160, 0, 1500);
        let mut bt = vec![0x11, 0xC0, 0x00];
        bt.extend(&usb[1..]);
        let t2 = t1 + Duration::from_millis(4);
        let mut m_bt = pad
            .sample_sony_at_seat(Sony::DualShock4, &bt, true, 1.0, 0, false, t2)
            .unwrap();
        let [dx_bt, _] = m_bt.drain(t2);
        assert!((dx_bt.to_degrees() - 0.04).abs() < 1e-5);
    }

    #[test]
    fn driving_uses_r3_toggle_while_passengers_and_on_foot_use_l2_hold() {
        let mut pad = Tracker::with_settings(
            ImuCalibration::default(),
            Settings {
                smoothing_ms: 0.0,
                tightening_dps: 0.0,
                deadzone_dps: 0.0,
                space: GyroSpace::Local,
                driving: DrivingMode::R3Toggle,
                auto_calibrate: false,
                ..Settings::default()
            },
        );
        pad.use_native_look();
        let start = Instant::now();
        let r = dualsense_usb(0, -160);

        // Driving seat: holding L2 to brake/reverse does NOT activate gyro.
        assert!(pad.sample_sony_at_seat(Sony::DualSense, &r, false, 1.0, 0, true, start).is_none());
        // Pressing R3 toggles driving gyro ON (even with L2 released).
        assert!(
            pad.sample_sony_at_seat(Sony::DualSense, &r, false, 0.0, RIGHT_STICK, true, start + Duration::from_millis(4))
                .is_some()
        );
        // Releasing R3 keeps it ON.
        assert!(
            pad.sample_sony_at_seat(Sony::DualSense, &r, false, 0.0, 0, true, start + Duration::from_millis(8))
                .is_some()
        );
        // Pressing R3 again toggles it OFF.
        assert!(
            pad.sample_sony_at_seat(Sony::DualSense, &r, false, 0.0, RIGHT_STICK, true, start + Duration::from_millis(12))
                .is_none()
        );
        // Release R3 while still driving, then press R3 to toggle back ON, then exit driver seat.
        assert!(
            pad.sample_sony_at_seat(Sony::DualSense, &r, false, 0.0, 0, true, start + Duration::from_millis(16))
                .is_none()
        );
        assert!(
            pad.sample_sony_at_seat(Sony::DualSense, &r, false, 0.0, RIGHT_STICK, true, start + Duration::from_millis(20))
                .is_some()
        );
        assert!(
            pad.sample_sony_at_seat(Sony::DualSense, &r, false, 0.0, 0, false, start + Duration::from_millis(24))
                .is_none()
        );
        // Passenger / on-foot activates cleanly on L2 hold.
        assert!(
            pad.sample_sony_at_seat(Sony::DualSense, &r, false, 1.0, 0, false, start + Duration::from_millis(28))
                .is_some()
        );
    }

    #[test]
    fn player_space_projects_yaw_around_gravity_and_auto_cal_learns_rest_bias() {
        let mut pad = Tracker::with_settings(
            ImuCalibration::default(),
            Settings {
                smoothing_ms: 0.0,
                tightening_dps: 0.0,
                deadzone_dps: 0.0,
                space: GyroSpace::Player,
                driving: DrivingMode::L2Hold,
                auto_calibrate: true,
                ..Settings::default()
            },
        );
        pad.use_native_look();
        let start = Instant::now();
        // Feed ~1.25s of tiny constant +2.0 deg/s sensor bias at rest (+1g Y accel).
        for step in 0..320 {
            let now = start + Duration::from_millis(step * 4);
            assert!(
                pad.sample_sdl(
                    [0.0, (2.0_f32).to_radians(), 0.0],
                    Some([0.0, STANDARD_GRAVITY, 0.0]),
                    0.0,
                    0,
                    now
                )
                .is_none()
            );
        }
        // Rest bias should have learned noticeably toward +2.0 deg/s.
        assert!(pad.stillness.bias[1] > 0.8);

        // Holding L2 with a steady slow pan (< 3 deg/s) must NOT learn pan rate as bias.
        for step in 320..640 {
            let now = start + Duration::from_millis(step * 4);
            let _ = pad.sample_sdl(
                [0.0, (2.0_f32).to_radians(), 0.0],
                Some([0.0, STANDARD_GRAVITY, 0.0]),
                1.0,
                0,
                now,
            );
        }
        // Check a fresh tracker holding L2 from zero bias: bias must remain 0.0.
        let mut active_pan = Tracker::with_settings(
            ImuCalibration::default(),
            Settings {
                smoothing_ms: 0.0,
                tightening_dps: 0.0,
                deadzone_dps: 0.0,
                space: GyroSpace::Local,
                driving: DrivingMode::L2Hold,
                auto_calibrate: true,
                ..Settings::default()
            },
        );
        for step in 0..320 {
            let now = start + Duration::from_millis(step * 4);
            let _ = active_pan.sample_sdl(
                [0.0, (2.0_f32).to_radians(), 0.0],
                Some([0.0, STANDARD_GRAVITY, 0.0]),
                1.0,
                0,
                now,
            );
        }
        assert_eq!(active_pan.stillness.bias[1], 0.0);

        // Hardware SDL nanosecond timestamps avoid duplicate reads and compute exact angles.
        let mut ts_pad = Tracker::with_settings(
            ImuCalibration::default(),
            Settings {
                smoothing_ms: 0.0,
                tightening_dps: 0.0,
                deadzone_dps: 0.0,
                space: GyroSpace::Local,
                driving: DrivingMode::L2Hold,
                auto_calibrate: false,
                ..Settings::default()
            },
        );
        ts_pad.use_native_look();
        let t_a = Instant::now();
        assert!(
            ts_pad
                .sample_sdl_ts([0.0, -(10.0_f32).to_radians(), 0.0], None, 1_000_000, 1.0, 0, t_a)
                .is_some()
        );
        // Same timestamp -> zero dt -> 0 radians
        let mut dup = ts_pad
            .sample_sdl_ts([0.0, -(10.0_f32).to_radians(), 0.0], None, 1_000_000, 1.0, 0, t_a + Duration::from_millis(8))
            .unwrap();
        assert_eq!(dup.drain(t_a + Duration::from_millis(8)), [0.0; 2]);
        // +4 ms timestamp -> 0.04 deg even when host clock moved 1 ms
        let mut ok = ts_pad
            .sample_sdl_ts([0.0, -(10.0_f32).to_radians(), 0.0], None, 5_000_000, 1.0, 0, t_a + Duration::from_millis(9))
            .unwrap();
        assert!((ok.drain(t_a + Duration::from_millis(9))[0].to_degrees() - 0.04).abs() < 1e-5);

        // Tilted 90 degrees forward: gravity points down in -Z (+1g on +Z -> grav = -Z),
        // rotating around local roll (-Z) produces world yaw in Player Space.
        let mut p2 = Tracker::with_settings(
            ImuCalibration::default(),
            Settings {
                smoothing_ms: 0.0,
                tightening_dps: 0.0,
                deadzone_dps: 0.0,
                space: GyroSpace::Player,
                driving: DrivingMode::L2Hold,
                auto_calibrate: false,
                ..Settings::default()
            },
        );
        p2.use_native_look();
        let t0 = Instant::now();
        let _ = p2.sample_sdl([0.0, 0.0, 0.5], Some([0.0, 0.0, STANDARD_GRAVITY]), 1.0, 0, t0);
        let t1 = t0 + Duration::from_millis(8);
        let mut m = p2
            .sample_sdl([0.0, 0.0, 0.5], Some([0.0, 0.0, STANDARD_GRAVITY]), 1.0, 0, t1)
            .unwrap();
        let [dx, _] = m.drain(t1);
        assert!(dx.abs() > 0.001);
    }

    #[test]
    fn deadzone_and_tightening_suppress_noise_and_scale_small_motions() {
        let mut pad = Tracker::with_settings(
            ImuCalibration::default(),
            Settings {
                smoothing_ms: 0.0,
                tightening_dps: 4.0,
                deadzone_dps: 1.0,
                space: GyroSpace::Local,
                driving: DrivingMode::L2Hold,
                auto_calibrate: false,
                ..Settings::default()
            },
        );
        pad.use_native_look();
        let t0 = Instant::now();
        let _ = pad.sample_sdl([0.0, -(0.8_f32).to_radians(), 0.0], None, 1.0, 0, t0);
        let mut below = pad
            .sample_sdl([0.0, -(0.8_f32).to_radians(), 0.0], None, 1.0, 0, t0 + Duration::from_millis(10))
            .unwrap();
        assert_eq!(below.drain(t0 + Duration::from_millis(10)), [0.0; 2]);

        let t2 = t0 + Duration::from_millis(20);
        let mut tightened = pad
            .sample_sdl([0.0, -(2.0_f32).to_radians(), 0.0], None, 1.0, 0, t2)
            .unwrap();
        // Speed 2.0 deg/s with tightening 4.0 -> 0.5x scale -> effective 1.0 deg/s over 10 ms = 0.01 deg
        assert!((tightened.drain(t2)[0].to_degrees() - 0.01).abs() < 1e-4);
    }

    #[test]
    fn acceleration_ramps_linearly_and_preserves_diagonal_direction() {
        let mut pad = Tracker::with_settings(
            ImuCalibration::default(),
            Settings {
                smoothing_ms: 0.0,
                tightening_dps: 0.0,
                deadzone_dps: 0.0,
                accel_max: 3.0,
                accel_min_dps: 10.0,
                accel_max_dps: 50.0,
                activation: ActivationMode::AlwaysOn,
                space: GyroSpace::Local,
                driving: DrivingMode::Off,
                auto_calibrate: false,
                ..Settings::default()
            },
        );
        pad.use_native_look();
        assert_eq!(pad.settings.accel_scale(0.0), 1.0);
        assert_eq!(pad.settings.accel_scale(10.0), 1.0);
        assert!((pad.settings.accel_scale(30.0) - 2.0).abs() < 1e-5);
        assert!((pad.settings.accel_scale(90.0) - 3.0).abs() < 1e-5);

        let t0 = Instant::now();
        let _ = pad.sample_sdl_with_context([0.0; 3], None, 1_000_000, 0.0, 0, SampleContext::default(), t0);

        // Slow turn (<= 10 deg/s): 1.0x gain -> 0.08 deg over 10 ms.
        let t1 = t0 + Duration::from_millis(10);
        let mut slow = pad
            .sample_sdl_with_context(
                [0.0, -(8.0_f32).to_radians(), 0.0],
                None,
                11_000_000,
                0.0,
                0,
                SampleContext::default(),
                t1,
            )
            .unwrap();
        assert!((slow.drain(t1)[0].to_degrees() - 0.08).abs() < 1e-5);

        // Midpoint speed = 30 deg/s (24 yaw, 18 pitch -> 3-4-5 triangle) -> 2.0x accel -> diagonal ratio 4:3 preserved.
        let t2 = t1 + Duration::from_millis(10);
        let mut mid = pad
            .sample_sdl_with_context(
                [(18.0_f32).to_radians(), -(24.0_f32).to_radians(), 0.0],
                None,
                21_000_000,
                0.0,
                0,
                SampleContext::default(),
                t2,
            )
            .unwrap();
        let [dx, dy] = mid.drain(t2);
        assert!((dx.to_degrees() - 0.48).abs() < 1e-4);
        assert!((dy.to_degrees() - 0.36).abs() < 1e-4);

        // Fast flick (>= 50 deg/s) clamps at 3.0x accel -> 60 * 3.0 * 0.01 = 1.8 deg.
        let t3 = t2 + Duration::from_millis(10);
        let mut fast = pad
            .sample_sdl_with_context(
                [0.0, -(60.0_f32).to_radians(), 0.0],
                None,
                31_000_000,
                0.0,
                0,
                SampleContext::default(),
                t3,
            )
            .unwrap();
        assert!((fast.drain(t3)[0].to_degrees() - 1.8).abs() < 1e-4);
    }

    #[test]
    fn always_on_and_weapon_held_activation_respect_pauses_and_driving() {
        let now = Instant::now();
        let data = dualsense_usb(0, -160);

        let mut always = Tracker::with_settings(
            ImuCalibration::default(),
            Settings {
                smoothing_ms: 0.0,
                tightening_dps: 0.0,
                deadzone_dps: 0.0,
                activation: ActivationMode::AlwaysOn,
                space: GyroSpace::Local,
                driving: DrivingMode::R3Toggle,
                auto_calibrate: true,
                ..Settings::default()
            },
        );
        always.use_native_look();
        // On foot without L2: active.
        assert!(always.sample_sony_with_context(Sony::DualSense, &data, false, 0.0, 0, SampleContext::default(), now).is_some());
        // Driving seat still follows DrivingMode (R3 toggle off -> inactive).
        assert!(always.sample_sony_with_context(Sony::DualSense, &data, false, 0.0, 0, SampleContext { in_driving_seat: true, ..SampleContext::default() }, now + Duration::from_millis(4)).is_none());
        // Toggle R3 on, then pause: gyro suspends while driving toggle survives pause.
        assert!(always.sample_sony_with_context(Sony::DualSense, &data, false, 0.0, RIGHT_STICK, SampleContext { in_driving_seat: true, ..SampleContext::default() }, now + Duration::from_millis(8)).is_some());
        assert!(always.sample_sony_with_context(Sony::DualSense, &data, false, 0.0, 0, SampleContext { in_driving_seat: true, paused: true, ..SampleContext::default() }, now + Duration::from_millis(12)).is_none());
        assert!(always.sample_sony_with_context(Sony::DualSense, &data, false, 0.0, 0, SampleContext { in_driving_seat: true, paused: false, ..SampleContext::default() }, now + Duration::from_millis(16)).is_some());

        let mut weapon = Tracker::with_settings(
            ImuCalibration::default(),
            Settings {
                smoothing_ms: 0.0,
                tightening_dps: 0.0,
                deadzone_dps: 0.0,
                activation: ActivationMode::WeaponHeld,
                space: GyroSpace::Local,
                driving: DrivingMode::Off,
                auto_calibrate: false,
                ..Settings::default()
            },
        );
        weapon.use_native_look();
        let ready = SampleContext { weapon_detection_ready: true, ..SampleContext::default() };
        // Unarmed (even while holding L2): off.
        assert!(weapon.sample_sony_with_context(Sony::DualSense, &data, false, 1.0, 0, ready, now).is_none());
        // Holding weapon (without L2): on.
        assert!(weapon.sample_sony_with_context(Sony::DualSense, &data, false, 0.0, 0, SampleContext { weapon_held: true, ..ready }, now + Duration::from_millis(4)).is_some());
        // Holding weapon while driving (even with DrivingMode::Off): on; holstering while driving drops back to DrivingMode.
        assert!(weapon.sample_sony_with_context(Sony::DualSense, &data, false, 0.0, 0, SampleContext { in_driving_seat: true, weapon_held: true, ..ready }, now + Duration::from_millis(6)).is_some());
        assert!(weapon.sample_sony_with_context(Sony::DualSense, &data, false, 0.0, 0, SampleContext { in_driving_seat: true, weapon_held: false, ..ready }, now + Duration::from_millis(7)).is_none());
        // Weapon paused (menu/wheel): off.
        assert!(weapon.sample_sony_with_context(Sony::DualSense, &data, false, 0.0, 0, SampleContext { weapon_held: true, paused: true, ..ready }, now + Duration::from_millis(8)).is_none());
        // Unsupported build (!weapon_detection_ready): falls back gracefully to L2 hold.
        assert!(weapon.sample_sony_with_context(Sony::DualSense, &data, false, 0.0, 0, SampleContext::default(), now + Duration::from_millis(12)).is_none());
        assert!(weapon.sample_sony_with_context(Sony::DualSense, &data, false, 1.0, 0, SampleContext::default(), now + Duration::from_millis(16)).is_some());

        let mut l2_or_weapon = Tracker::with_settings(
            ImuCalibration::default(),
            Settings {
                smoothing_ms: 0.0,
                tightening_dps: 0.0,
                deadzone_dps: 0.0,
                activation: ActivationMode::L2OrWeapon,
                space: GyroSpace::Local,
                driving: DrivingMode::Off,
                auto_calibrate: false,
                ..Settings::default()
            },
        );
        l2_or_weapon.use_native_look();
        // On foot unarmed without L2: off.
        assert!(l2_or_weapon.sample_sony_with_context(Sony::DualSense, &data, false, 0.0, 0, ready, now).is_none());
        // On foot unarmed WITH L2: on.
        assert!(l2_or_weapon.sample_sony_with_context(Sony::DualSense, &data, false, 1.0, 0, ready, now + Duration::from_millis(4)).is_some());
        // Holding weapon without L2 (on foot and while driving): on.
        assert!(l2_or_weapon.sample_sony_with_context(Sony::DualSense, &data, false, 0.0, 0, SampleContext { weapon_held: true, ..ready }, now + Duration::from_millis(8)).is_some());
        assert!(l2_or_weapon.sample_sony_with_context(Sony::DualSense, &data, false, 0.0, 0, SampleContext { in_driving_seat: true, weapon_held: true, ..ready }, now + Duration::from_millis(12)).is_some());
        // Unarmed driving with L2 held stays off when DrivingMode::Off (brake doesn't trigger gyro).
        assert!(l2_or_weapon.sample_sony_with_context(Sony::DualSense, &data, false, 1.0, 0, SampleContext { in_driving_seat: true, ..ready }, now + Duration::from_millis(16)).is_none());
    }
}
