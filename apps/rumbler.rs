//! Rumbler — kick-following rumble generator for Ohm Force Bohm + Groove.
//!
//! Channels: 1 Kick In → 2 HIT Out (to Bohm) → 3 Tap Clock (to Groove CLOCK)
//! → 4 Taps CV (to Groove TAPS CV) → 5 Filter CV (to Groove FX).
//!
//! Each kick is forwarded to Bohm HIT and starts a rumble: N clock pulses to
//! the Groove, spaced at a fraction of the beat (measured from the kick
//! interval, or from the Faderpunk clock), with a per-tap level on Taps CV
//! and a decaying filter sweep on Filter CV. The HIT fader is an intensity
//! macro scaling both the tap levels and the sweep.

use embassy_futures::{
    join::join5,
    select::{select, select3},
};
use embassy_sync::{blocking_mutex::raw::NoopRawMutex, signal::Signal};
use embassy_time::{Duration, Instant};
use heapless::Vec;
use libfp::{
    ext::FromValue, latch::LatchLayer, AppIcon, Brightness, ClockDivision, Color, Config, Param,
    Range, Value, APP_MAX_PARAMS,
};
use serde::{Deserialize, Serialize};

use crate::app::{
    App, AppParams, AppStorage, ClockEvent, Led, ManagedStorage, ParamStore, SceneEvent,
};

pub const CHANNELS: usize = 5;
pub const PARAMS: usize = 3;

const CH_KICK: usize = 0;
const CH_HIT: usize = 1;
const CH_CLOCK: usize = 2;
const CH_TAPS: usize = 3;
const CH_FILTER: usize = 4;
/// Channels whose fader has a Shift layer
const HAS_ALT: [bool; CHANNELS] = [false, false, true, true, true];

const TIMING_CLOCK: usize = 1;

/// Tap spacing as beat divisors: 1/8, 1/8T, 1/16, 1/16T, 1/32
const DIVISIONS: [u32; 5] = [2, 3, 4, 6, 8];
const MAX_TAPS: u32 = 7;

const SHAPE_DECAY: u8 = 0;
const SHAPE_SWELL: u8 = 1;
const SHAPE_ACCENT: u8 = 2;
const SHAPE_COUNT: u8 = 4;

/// Kick input thresholds (0-10V range): rise above ~1V, fall below ~0.5V
const KICK_HIGH: u16 = 410;
const KICK_LOW: u16 = 205;

/// Accepted beat period range: 400 BPM down to 30 BPM
const MIN_PERIOD_MS: u32 = 150;
const MAX_PERIOD_MS: u32 = 2000;
const DEFAULT_PERIOD_MS: u32 = 500;

/// Gate level for HIT and CLOCK: 5V of the 10V full scale, Bohm's inputs are rated +/-5V
const GATE_LEVEL: u16 = 2048;

const LED_FLASH_MS: u64 = 30;
/// Level LEDs stay below the flashes (Mid, 180), full brightness is glaring
const LEVEL_BRIGHTNESS: f32 = 120.0;
/// Fixed, so no 'Color' choice can hide the shape or the direction
const SHAPE_COLORS: [Color; SHAPE_COUNT as usize] =
    [Color::White, Color::Yellow, Color::SkyBlue, Color::Blue];
const CLOSING_COLOR: Color = Color::White;
const OPENING_COLOR: Color = Color::Blue;
/// Taps CV is set this long before its clock pulse fires
const CV_LEAD: Duration = Duration::from_millis(1);

pub static CONFIG: Config<PARAMS> = Config::new(
    "Rumbler",
    "Kick-following rumble taps and CV for Bohm + Groove",
    Color::Orange,
    AppIcon::Fader,
)
.add_param(Param::Enum {
    name: "Tap timing",
    variants: &["Kick tempo", "Faderpunk clock"],
})
.add_param(Param::i32 {
    name: "Gate length (ms)",
    min: 1,
    max: 50,
})
.add_param(Param::Color {
    name: "Color",
    variants: &[
        Color::White,
        Color::Yellow,
        Color::SkyBlue,
        Color::Blue,
        Color::Red,
        Color::Orange,
        Color::Pink,
        Color::Violet,
        Color::Cyan,
        Color::Green,
    ],
});

pub struct Params {
    timing: usize,
    trig_len: i32,
    color: Color,
}

impl AppParams for Params {
    fn from_values(values: &[Value]) -> Option<Self> {
        if values.len() < PARAMS {
            return None;
        }
        Some(Self {
            timing: usize::from_value(values[0]),
            trig_len: i32::from_value(values[1]),
            color: Color::from_value(values[2]),
        })
    }

    fn to_values(&self) -> Vec<Value, APP_MAX_PARAMS> {
        let mut vec = Vec::new();
        // PARAMS (3) <= APP_MAX_PARAMS, so these pushes cannot overflow
        vec.push(self.timing.into()).unwrap();
        vec.push(self.trig_len.into()).unwrap();
        vec.push(self.color.into()).unwrap();
        vec
    }
}

#[derive(Serialize, Deserialize)]
pub struct Storage {
    /// Fader values per channel: tap count, intensity, spacing, tap slope, sweep amount
    main: [u16; CHANNELS],
    /// Shift layer values: -, -, swing, tap depth, sweep time
    alt: [u16; CHANNELS],
    rumble_on: bool,
    kick_on: bool,
    shape: u8,
    /// Filter sweep direction: true = starts high and closes, false = starts low and opens
    closing: bool,
}

impl Default for Storage {
    fn default() -> Self {
        Self {
            // 3 taps, full intensity, 1/16, medium slope, medium sweep
            main: [1800, 4095, 2048, 2048, 2048],
            alt: [0, 0, 0, 4095, 1024],
            rumble_on: true,
            kick_on: true,
            shape: SHAPE_DECAY,
            closing: true,
        }
    }
}

impl AppStorage for Storage {}

/// One rumble in progress: taps 1..=count after the kick at `start`
struct Rumble {
    start: Instant,
    count: u8,
    /// Next tap to fire, 1-based
    next: u8,
    /// Highest tap whose Taps CV level has been set
    cv_set: u8,
}

fn median3(values: [u32; 3]) -> u32 {
    let mut sorted = values;
    sorted.sort_unstable();
    sorted[1]
}

fn fraction(value: u16) -> f32 {
    value as f32 / 4095.0
}

fn level_brightness(level: f32) -> Brightness {
    Brightness::Custom((level.clamp(0.0, 1.0) * LEVEL_BRIGHTNESS) as u8)
}

fn tap_count(value: u16) -> u8 {
    (value as u32 * (MAX_TAPS + 1) / 4096) as u8
}

fn divisor(value: u16) -> u32 {
    DIVISIONS[(value as usize * DIVISIONS.len() / 4096).min(DIVISIONS.len() - 1)]
}

/// When tap `k` (1-based) fires. The kick is position 0, so the offbeats that
/// swing pushes late are the odd taps
fn tap_time(start: Instant, k: u8, spacing: Duration, swing: f32) -> Instant {
    let mut at = start + spacing * k as u32;
    if !k.is_multiple_of(2) {
        at += Duration::from_micros((spacing.as_micros() as f32 * swing) as u64);
    }
    at
}

/// Level (0..1) of tap `k` of `count` for the given shape, slope and depth
fn tap_level(shape: u8, k: u8, count: u8, slope: f32, depth: f32, random: f32) -> f32 {
    let ratio = 1.0 - slope;
    let steps = match shape {
        SHAPE_DECAY => k - 1,
        SHAPE_SWELL => count - k,
        SHAPE_ACCENT => (k + 1) % 2,
        // Random: each tap independently between full depth and (1 - slope)
        _ => return depth * (1.0 - slope * random),
    };
    let mut level = depth;
    for _ in 0..steps {
        level *= ratio;
    }
    level
}

/// Unipolar 0..1 to 0..+5V on a -5..+5V jack
fn unipolar_out(level: f32) -> u16 {
    (2047.0 + level.clamp(0.0, 1.0) * 2048.0) as u16
}

/// Bipolar -1..1 to -5..+5V
fn bipolar_out(level: f32) -> u16 {
    (2047.0 + level.clamp(-1.0, 1.0) * 2047.0) as u16
}

/// Sweep time: 20ms..2s, finer at the short end
fn sweep_tau_ms(value: u16) -> f32 {
    let f = fraction(value);
    20.0 + f * f * 1980.0
}

#[embassy_executor::task(pool_size = 16/CHANNELS)]
pub async fn wrapper(app: App<CHANNELS>, exit_signal: &'static Signal<NoopRawMutex, bool>) {
    let param_store = ParamStore::<Params>::new(
        app.app_id,
        app.layout_id,
        Params {
            timing: 0,
            trig_len: 10,
            color: Color::Orange,
        },
    );
    let storage = ManagedStorage::<Storage>::new(app.app_id, app.layout_id);

    param_store.load().await;
    storage.load().await;

    let app_loop = async {
        loop {
            select3(
                run(&app, &param_store, &storage),
                param_store.param_handler(),
                storage.saver_task(),
            )
            .await;
        }
    };

    select(app_loop, app.exit_handler(exit_signal)).await;
}

pub async fn run(
    app: &App<CHANNELS>,
    params: &ParamStore<Params>,
    storage: &ManagedStorage<Storage>,
) {
    let (timing, trig_len, led_color) = params.query(|p| (p.timing, p.trig_len, p.color));
    let trig = Duration::from_millis(trig_len.clamp(1, 50) as u64);

    let buttons = app.use_buttons();
    let faders = app.use_faders();
    let leds = app.use_leds();
    let die = app.use_die();

    let kick_in = app.make_in_jack(CH_KICK, Range::_0_10V).await;
    let hit_out = app.make_gate_jack(CH_HIT, GATE_LEVEL).await;
    let clock_out = app.make_gate_jack(CH_CLOCK, GATE_LEVEL).await;
    // Gate jacks start high: a held HIT would sustain the kick, a high CLOCK would
    // swallow the first tap
    hit_out.set_low().await;
    clock_out.set_low().await;
    let taps_out = app.make_out_jack(CH_TAPS, Range::_Neg5_5V).await;
    let filter_out = app.make_out_jack(CH_FILTER, Range::_Neg5_5V).await;
    taps_out.set_value(unipolar_out(0.0));
    filter_out.set_value(bipolar_out(0.0));

    // Beat period from the Faderpunk clock, 0 while it isn't running
    let clock_period_glob = app.make_global(0u32);

    let engine = async {
        let mut kick_high = false;
        let mut last_kick: Option<Instant> = None;
        let mut intervals = [DEFAULT_PERIOD_MS; 3];
        let mut interval_idx = 0;
        // True until a usable interval follows a gap, so the first one fills the history
        let mut fresh = true;
        let mut kick_period_ms = DEFAULT_PERIOD_MS;

        let mut rumble: Option<Rumble> = None;
        let mut hit_off: Option<Instant> = None;
        let mut clock_off: Option<Instant> = None;
        // When the last tap of a burst ends and Taps CV returns to 0V
        let mut taps_off: Option<Instant> = None;
        let mut kick_flash = Instant::MIN;
        let mut hit_flash = Instant::MIN;
        let mut tap_flash = Instant::MIN;
        let mut taps_level = 0.0f32;
        let mut filter_env = 0.0f32;

        loop {
            app.delay_millis(1).await;
            let now = Instant::now();
            let (main, alt, rumble_on, kick_on, shape, closing) =
                storage.query(|s| (s.main, s.alt, s.rumble_on, s.kick_on, s.shape, s.closing));
            let intensity = fraction(main[CH_HIT]);

            let period_ms = match clock_period_glob.get() {
                p if timing == TIMING_CLOCK && p > 0 => p,
                _ => kick_period_ms,
            };
            let spacing =
                Duration::from_micros(period_ms as u64 * 1000 / divisor(main[CH_CLOCK]) as u64);
            let swing = fraction(alt[CH_CLOCK]) * 0.5;

            // Kick detection with hysteresis
            let value = kick_in.get_value();
            let high = value > if kick_high { KICK_LOW } else { KICK_HIGH };
            let rising = high && !kick_high;
            kick_high = high;

            if rising {
                if let Some(last) = last_kick {
                    let interval = (now - last).as_millis() as u32;
                    if interval > MAX_PERIOD_MS {
                        fresh = true;
                    } else if interval >= MIN_PERIOD_MS {
                        if fresh {
                            intervals = [interval; 3];
                            fresh = false;
                        } else if interval * 2 >= kick_period_ms {
                            // Much earlier kicks (flams, fills) restart the rumble
                            // without pulling the tempo
                            intervals[interval_idx] = interval;
                            interval_idx = (interval_idx + 1) % intervals.len();
                        }
                        kick_period_ms = median3(intervals);
                    }
                }
                last_kick = Some(now);
                kick_flash = now + Duration::from_millis(LED_FLASH_MS);

                if kick_on {
                    hit_out.set_high().await;
                    hit_off = Some(now + trig);
                    hit_flash = now + Duration::from_millis(LED_FLASH_MS);
                }

                // Keep the downbeat clear of the previous burst's last tap
                taps_level = 0.0;
                taps_out.set_value(unipolar_out(taps_level));
                taps_off = None;

                let count = tap_count(main[CH_KICK]);
                rumble = if rumble_on && count > 0 {
                    filter_env = 1.0;
                    Some(Rumble {
                        start: now,
                        count,
                        next: 1,
                        cv_set: 0,
                    })
                } else {
                    None
                };
            }

            if hit_off.is_some_and(|at| now >= at) {
                hit_out.set_low().await;
                hit_off = None;
            }
            if clock_off.is_some_and(|at| now >= at) {
                clock_out.set_low().await;
                clock_off = None;
            }
            if !rumble_on || taps_off.is_some_and(|at| now >= at) {
                // Groove's reverb and noise sources follow this CV, a held level drones
                rumble = None;
                taps_level = 0.0;
                taps_out.set_value(unipolar_out(taps_level));
                taps_off = None;
            }

            if let Some(r) = rumble.as_mut() {
                let at = tap_time(r.start, r.next, spacing, swing);
                if r.cv_set < r.next && now + CV_LEAD >= at {
                    let random = fraction(die.roll());
                    taps_level = tap_level(
                        shape,
                        r.next,
                        r.count,
                        fraction(main[CH_TAPS]),
                        fraction(alt[CH_TAPS]) * intensity,
                        random,
                    );
                    taps_out.set_value(unipolar_out(taps_level));
                    r.cv_set = r.next;
                }
                if now >= at {
                    // Keep pulses shorter than the gap so consecutive taps stay distinct
                    let len = trig.min(spacing / 4).max(Duration::from_millis(1));
                    clock_out.set_high().await;
                    clock_off = Some(now + len);
                    tap_flash = now + Duration::from_millis(LED_FLASH_MS);
                    r.next += 1;
                }
                if r.next > r.count {
                    taps_off = Some(at + spacing);
                    rumble = None;
                }
            }

            // Filter sweep: exponential decay towards 0V
            filter_env *= (1.0 - 1.0 / sweep_tau_ms(alt[CH_FILTER])).max(0.0);
            let direction = if closing { 1.0 } else { -1.0 };
            let filter_level = direction * filter_env * fraction(main[CH_FILTER]) * intensity;
            filter_out.set_value(bipolar_out(filter_level));

            // LEDs
            let shift = buttons.is_shift_pressed();
            let flash = |until: Instant| now < until;

            let count_brightness = level_brightness(fraction(main[CH_KICK]));
            if flash(kick_flash) {
                leds.set(CH_KICK, Led::Top, led_color, Brightness::Mid);
            } else {
                leds.set(CH_KICK, Led::Top, led_color, count_brightness);
            }
            if flash(hit_flash) {
                leds.set(CH_HIT, Led::Top, Color::White, Brightness::Mid);
            } else {
                let b = level_brightness(fraction(main[CH_HIT]));
                leds.set(CH_HIT, Led::Top, led_color, b);
            }

            for chan in [CH_CLOCK, CH_TAPS, CH_FILTER] {
                if shift {
                    let b = level_brightness(fraction(alt[chan]));
                    leds.set(chan, Led::Top, Color::Red, b);
                    leds.unset(chan, Led::Bottom);
                }
            }
            if !shift {
                if flash(tap_flash) {
                    leds.set(CH_CLOCK, Led::Top, Color::White, Brightness::Mid);
                } else {
                    let b = level_brightness(fraction(main[CH_CLOCK]));
                    leds.set(CH_CLOCK, Led::Top, led_color, b);
                }
                leds.unset(CH_CLOCK, Led::Bottom);

                let b = level_brightness(taps_level);
                leds.set(CH_TAPS, Led::Top, led_color, b);
                leds.unset(CH_TAPS, Led::Bottom);

                let b = level_brightness(filter_level.abs());
                if filter_level >= 0.0 {
                    leds.set(CH_FILTER, Led::Top, led_color, b);
                    leds.unset(CH_FILTER, Led::Bottom);
                } else {
                    leds.set(CH_FILTER, Led::Bottom, led_color, b);
                    leds.unset(CH_FILTER, Led::Top);
                }
            }

            // Button LEDs: on/off states, tap shape and sweep direction
            if rumble_on {
                leds.set(CH_KICK, Led::Button, led_color, Brightness::Mid);
            } else {
                leds.unset(CH_KICK, Led::Button);
            }
            if kick_on {
                leds.set(CH_HIT, Led::Button, led_color, Brightness::Mid);
            } else {
                leds.unset(CH_HIT, Led::Button);
            }
            leds.unset(CH_CLOCK, Led::Button);
            let shape_color = SHAPE_COLORS[(shape % SHAPE_COUNT) as usize];
            leds.set(CH_TAPS, Led::Button, shape_color, Brightness::Mid);
            let direction_color = if closing {
                CLOSING_COLOR
            } else {
                OPENING_COLOR
            };
            leds.set(CH_FILTER, Led::Button, direction_color, Brightness::Mid);
        }
    };

    let fader_handler = async {
        let mut latch = [
            app.make_latch(faders.get_value_at(0)),
            app.make_latch(faders.get_value_at(1)),
            app.make_latch(faders.get_value_at(2)),
            app.make_latch(faders.get_value_at(3)),
            app.make_latch(faders.get_value_at(4)),
        ];

        loop {
            let chan = faders.wait_for_any_change().await;
            // Without a Shift layer the fader keeps working while Shift is held
            let layer = LatchLayer::from(buttons.is_shift_pressed() && HAS_ALT[chan]);
            let target = match layer {
                LatchLayer::Main => storage.query(|s| s.main[chan]),
                _ => storage.query(|s| s.alt[chan]),
            };
            if let Some(value) = latch[chan].update(faders.get_value_at(chan), layer, target) {
                storage.modify_and_save(|s| match layer {
                    LatchLayer::Main => s.main[chan] = value,
                    _ => s.alt[chan] = value,
                });
            }
        }
    };

    let button_handler = async {
        loop {
            let (chan, shift) = buttons.wait_for_any_down().await;
            if shift {
                continue;
            }
            match chan {
                CH_KICK => storage.modify_and_save(|s| s.rumble_on = !s.rumble_on),
                CH_HIT => storage.modify_and_save(|s| s.kick_on = !s.kick_on),
                CH_TAPS => storage.modify_and_save(|s| s.shape = (s.shape + 1) % SHAPE_COUNT),
                CH_FILTER => storage.modify_and_save(|s| s.closing = !s.closing),
                _ => {}
            }
        }
    };

    let clock_handler = async {
        if timing != TIMING_CLOCK {
            core::future::pending::<()>().await;
        }
        let mut clock = app.use_clock();
        let mut last_beat: Option<Instant> = None;
        loop {
            match clock.wait_for_event(ClockDivision::_24).await {
                ClockEvent::Tick(_) => {
                    let now = Instant::now();
                    if let Some(last) = last_beat {
                        let ms = (now - last).as_millis() as u32;
                        if (MIN_PERIOD_MS..=MAX_PERIOD_MS).contains(&ms) {
                            clock_period_glob.set(ms);
                        }
                    }
                    last_beat = Some(now);
                }
                ClockEvent::Stop | ClockEvent::Reset => {
                    last_beat = None;
                    clock_period_glob.set(0);
                }
                ClockEvent::Start => {}
            }
        }
    };

    let scene_handler = async {
        loop {
            match app.wait_for_scene_event().await {
                SceneEvent::LoadScene(scene) => storage.load_from_scene(scene).await,
                SceneEvent::SaveScene(scene) => storage.save_to_scene(scene).await,
            }
        }
    };

    join5(
        engine,
        fader_handler,
        button_handler,
        clock_handler,
        scene_handler,
    )
    .await;
}
