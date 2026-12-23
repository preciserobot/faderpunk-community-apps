//! Dropzone — build and drop macro with phrase cues.
//!
//! - Fader: builds. Moves up to three CCs together, each on its own channel and
//!   from its own Start to its own End value, plus the jack as rising CV.
//! - Tap: arms the drop for the next bar line, tap again to cancel.
//! - Hold: drops immediately.
//! - Shift+Fader: phrase length, 8, 16, 32 or 64 bars.
//! - Shift+Tap: "this is the 1", realigns the phrase to the nearest beat.
//!
//! A drop returns every CC to Start and ignores the fader until it is pulled to
//! the bottom. The button LED counts through the phrase: blue groove, yellow
//! blink (get ready), yellow pulse (build), red flash (last bar), white (new
//! phrase). The jack follows the build as CV, or fires a trigger just before the
//! drop, e.g. to queue the next kick on Bohm's FUNCTION input.

use embassy_futures::{
    join::join,
    select::{select, select3},
};
use embassy_sync::{blocking_mutex::raw::NoopRawMutex, signal::Signal};
use embassy_time::{Duration, Instant};
use heapless::Vec;
use libfp::{
    ext::FromValue, latch::LatchLayer, AppIcon, Brightness, Color, Config, MidiCc, MidiChannel,
    MidiOut, Param, Range, Value, APP_MAX_PARAMS,
};
use serde::{Deserialize, Serialize};

use crate::app::{App, AppParams, AppStorage, Led, ManagedStorage, ParamStore, SceneEvent};

pub const CHANNELS: usize = 1;
pub const PARAMS: usize = 15;

const TARGETS: usize = 3;

const TICKS_PER_BEAT: u32 = 24;
/// 4/4
const TICKS_PER_BAR: u32 = 96;
/// Every phrase length divides this one, so one offset aligns them all
const MAX_PHRASE_TICKS: u32 = 64 * TICKS_PER_BAR;
const PHRASE_BARS: [u32; 4] = [8, 16, 32, 64];
/// Same order and colours as the ES9Mixer destinations
const PHRASE_COLORS: [Color; 4] = [Color::White, Color::Yellow, Color::SkyBlue, Color::Blue];
const BUILD_BARS: [u32; 3] = [4, 8, 16];

/// A tap this shortly after the bar line still counts as on it (a 32nd note)
const LATE_TICKS: u32 = 3;
/// The drop trigger fires a 16th early, so it lands before the kick on the 1
const TRIGGER_LEAD_TICKS: u64 = 6;
const TRIGGER_LEN: Duration = Duration::from_millis(10);
/// 5V of the 10V full scale
const GATE_LEVEL: u16 = 2048;

const HOLD: Duration = Duration::from_millis(400);
const DROP_FLASH: Duration = Duration::from_millis(250);
const SEND_INTERVAL: Duration = Duration::from_millis(5);
/// Repeat the CCs after a drop: a full MIDI queue discards messages silently
const RESEND_AFTER: Duration = Duration::from_millis(50);
/// Fader positions up to here count as the bottom
const FADER_BOTTOM: u16 = 50;

/// Full brightness is glaring, stay at the level of `Brightness::Mid`
const MAX_BRIGHTNESS: u8 = 180;

const JACK_TRIGGER: usize = 1;

pub static CONFIG: Config<PARAMS> = Config::new(
    "Dropzone",
    "Build and drop macro with phrase cues",
    Color::Red,
    AppIcon::Fader,
)
.add_param(Param::MidiChannel {
    name: "CC 1 Channel",
})
.add_param(Param::MidiCc {
    name: "CC 1 Number",
})
.add_param(Param::i32 {
    name: "CC 1 Start",
    min: 0,
    max: 127,
})
.add_param(Param::i32 {
    name: "CC 1 End",
    min: 0,
    max: 127,
})
.add_param(Param::MidiChannel {
    name: "CC 2 Channel",
})
.add_param(Param::MidiCc {
    name: "CC 2 Number",
})
.add_param(Param::i32 {
    name: "CC 2 Start",
    min: 0,
    max: 127,
})
.add_param(Param::i32 {
    name: "CC 2 End",
    min: 0,
    max: 127,
})
.add_param(Param::MidiChannel {
    name: "CC 3 Channel",
})
.add_param(Param::MidiCc {
    name: "CC 3 Number",
})
.add_param(Param::i32 {
    name: "CC 3 Start",
    min: 0,
    max: 127,
})
.add_param(Param::i32 {
    name: "CC 3 End",
    min: 0,
    max: 127,
})
.add_param(Param::Enum {
    name: "Build length",
    variants: &["4 bars", "8 bars", "16 bars"],
})
.add_param(Param::Enum {
    name: "Jack",
    variants: &["Build CV", "Drop trigger"],
})
.add_param(Param::MidiOut);

#[derive(Clone, Copy)]
struct Target {
    channel: MidiChannel,
    cc: MidiCc,
    start: i32,
    end: i32,
}

pub struct Params {
    targets: [Target; TARGETS],
    build_length: usize,
    jack: usize,
    midi_out: MidiOut,
}

impl AppParams for Params {
    fn from_values(values: &[Value]) -> Option<Self> {
        if values.len() < PARAMS {
            return None;
        }
        Some(Self {
            targets: core::array::from_fn(|i| Target {
                channel: MidiChannel::from_value(values[i * 4]),
                cc: MidiCc::from_value(values[1 + i * 4]),
                start: i32::from_value(values[2 + i * 4]),
                end: i32::from_value(values[3 + i * 4]),
            }),
            build_length: usize::from_value(values[12]),
            jack: usize::from_value(values[13]),
            midi_out: MidiOut::from_value(values[14]),
        })
    }

    fn to_values(&self) -> Vec<Value, APP_MAX_PARAMS> {
        let mut vec = Vec::new();
        // PARAMS (15) <= APP_MAX_PARAMS, so these pushes cannot overflow
        for target in &self.targets {
            vec.push(target.channel.into()).unwrap();
            vec.push(target.cc.into()).unwrap();
            vec.push(target.start.into()).unwrap();
            vec.push(target.end.into()).unwrap();
        }
        vec.push(self.build_length.into()).unwrap();
        vec.push(self.jack.into()).unwrap();
        vec.push(self.midi_out.into()).unwrap();
        vec
    }
}

#[derive(Serialize, Deserialize)]
pub struct Storage {
    /// Build level
    level: u16,
    /// Shift layer fader value selecting the phrase length
    phrase: u16,
}

impl Default for Storage {
    fn default() -> Self {
        Self {
            level: 0,
            // 32 bars
            phrase: 2560,
        }
    }
}

impl AppStorage for Storage {}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Cue {
    Groove,
    Ready,
    Build,
    LastBar,
}

fn phrase_index(value: u16) -> usize {
    (value.min(4095) as usize * PHRASE_BARS.len()) / 4096
}

/// Position in the phrase in ticks
fn phrase_pos(tick: u64, offset: u32, bars: u32) -> u32 {
    ((tick + offset as u64) % (bars * TICKS_PER_BAR) as u64) as u32
}

/// Offset that puts the start of the phrase on the beat nearest to `tick`
fn align_offset(tick: u64) -> u32 {
    let beat = TICKS_PER_BEAT as u64;
    let nearest = (tick + beat / 2) / beat * beat;
    let max = MAX_PHRASE_TICKS as u64;
    ((max - nearest % max) % max) as u32
}

/// Tick of the drop for a tap at `tick`: the next bar line, or right away when
/// the tap came just after one
fn drop_tick(tick: u64, offset: u32) -> u64 {
    let in_bar = phrase_pos(tick, offset, 1);
    if in_bar < LATE_TICKS {
        tick
    } else {
        tick + (TICKS_PER_BAR - in_bar) as u64
    }
}

/// Which part of the phrase `pos` is in. The build takes at most half of it.
fn cue(pos: u32, bars: u32, build_bars: u32) -> Cue {
    let bar = pos / TICKS_PER_BAR;
    let build_start = bars - build_bars.min(bars / 2);
    if bar + 1 == bars {
        Cue::LastBar
    } else if bar >= build_start {
        Cue::Build
    } else if bar + 1 == build_start {
        Cue::Ready
    } else {
        Cue::Groove
    }
}

/// Button colour and brightness. Every cue also has its own rhythm.
fn cue_led(pos: u32, bars: u32, build_bars: u32) -> (Color, u8) {
    let in_beat = pos % TICKS_PER_BEAT;
    if pos < TICKS_PER_BEAT / 2 {
        return (Color::White, MAX_BRIGHTNESS);
    }
    let on = |lit: bool| if lit { MAX_BRIGHTNESS } else { 0 };
    match cue(pos, bars, build_bars) {
        Cue::Groove => (Color::Blue, 80),
        Cue::Ready => (Color::Yellow, on((pos / TICKS_PER_BEAT).is_multiple_of(2))),
        Cue::Build => (Color::Yellow, MAX_BRIGHTNESS - in_beat as u8 * 6),
        // Beats, then 16ths on the last one
        Cue::LastBar if pos % TICKS_PER_BAR < 3 * TICKS_PER_BEAT => (Color::Red, on(in_beat < 12)),
        Cue::LastBar => (Color::Red, on(in_beat % 6 < 3)),
    }
}

/// 7-bit CC value between `start` and `end` for a build level of 0..=4095
fn target_value(start: i32, end: i32, level: u16) -> u16 {
    (start + (end - start) * level.min(4095) as i32 / 4095).clamp(0, 127) as u16
}

#[embassy_executor::task(pool_size = 16/CHANNELS)]
pub async fn wrapper(app: App<CHANNELS>, exit_signal: &'static Signal<NoopRawMutex, bool>) {
    let param_store = ParamStore::<Params>::new(
        app.app_id,
        app.layout_id,
        Params {
            targets: core::array::from_fn(|i| Target {
                channel: MidiChannel::default(),
                // 100 is one of ES9Mixer's CCs
                cc: MidiCc::from(101 + i as u8),
                start: 0,
                end: 127,
            }),
            build_length: 1,
            jack: 0,
            midi_out: MidiOut::default(),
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
    let (targets, build_length, jack_mode, midi_out) =
        params.query(|p| (p.targets, p.build_length, p.jack, p.midi_out));
    let build_bars = BUILD_BARS[build_length.min(BUILD_BARS.len() - 1)];

    let buttons = app.use_buttons();
    let fader = app.use_faders();
    let leds = app.use_leds();
    let midi = targets.map(|t| app.use_midi_output(midi_out, t.channel, false));

    let (cv_out, trigger_out) = if jack_mode == JACK_TRIGGER {
        let jack = app.make_gate_jack(0, GATE_LEVEL).await;
        // Gate jacks start high
        jack.set_low().await;
        (None, Some(jack))
    } else {
        (Some(app.make_out_jack(0, Range::_Neg5_5V).await), None)
    };

    let scene_loaded = app.make_global(false);

    let main_loop = async {
        let mut latch = app.make_latch(fader.get_value());
        // After a drop the fader is ignored until it reaches the bottom
        let mut locked = storage.query(|s| s.level) <= FADER_BOTTOM;

        let mut offset = 0u32;
        let mut last_tick = 0u64;
        let mut armed: Option<u64> = None;
        let mut triggered = false;
        let mut trigger_off: Option<Instant> = None;
        // Button press waiting to become a tap or a hold
        let mut press: Option<(Instant, Option<u64>)> = None;
        let mut was_down = buttons.is_button_pressed(0);
        let mut drop_flash = Instant::MIN;

        let mut last_sent: [Option<u16>; TARGETS] = [None; TARGETS];
        let mut next_send = Instant::now();
        let mut resend_at: Option<Instant> = None;

        loop {
            app.delay_millis(1).await;
            let now = Instant::now();
            let shift = buttons.is_shift_pressed();
            let value = fader.get_value();
            // None while there is no clock to count
            let tick = app.current_tick().filter(|_| app.is_clock_running());
            let mut drop_now = false;

            if scene_loaded.get() {
                scene_loaded.set(false);
                locked = storage.query(|s| s.level) <= FADER_BOTTOM;
                armed = None;
            }

            if let Some(t) = tick {
                if t < last_tick {
                    // The clock was reset: this is the 1, and a bar line
                    offset = 0;
                    drop_now = armed.is_some();
                }
                last_tick = t;
            }

            // Button
            let down = buttons.is_button_pressed(0);
            if down && !was_down {
                if shift {
                    if let Some(t) = tick {
                        offset = align_offset(t);
                        if armed.is_some() {
                            armed = Some(drop_tick(t, offset));
                        }
                    }
                } else {
                    press = Some((now, tick));
                }
            }
            if let Some((since, pressed_tick)) = press {
                if now - since >= HOLD {
                    press = None;
                    drop_now = true;
                } else if !down {
                    press = None;
                    match pressed_tick {
                        _ if armed.is_some() => {
                            armed = None;
                            triggered = false;
                        }
                        Some(t) if tick.is_some() => {
                            armed = Some(drop_tick(t, offset));
                            triggered = false;
                        }
                        // Without a clock there is no bar line to wait for
                        _ => drop_now = true,
                    }
                }
            }
            was_down = down;

            // Drop
            if let (Some(at), Some(t)) = (armed, tick) {
                drop_now |= t >= at;
            }
            let trigger_due = match (armed, tick) {
                (Some(at), Some(t)) => t + TRIGGER_LEAD_TICKS >= at,
                _ => false,
            };
            if let Some(jack) = &trigger_out {
                if (trigger_due || drop_now) && !triggered {
                    jack.set_high().await;
                    trigger_off = Some(now + TRIGGER_LEN);
                    triggered = true;
                }
                if trigger_off.is_some_and(|at| now >= at) {
                    jack.set_low().await;
                    trigger_off = None;
                }
            }
            if drop_now {
                armed = None;
                triggered = false;
                locked = true;
                storage.modify_and_save(|s| s.level = 0);
                drop_flash = now + DROP_FLASH;
                next_send = now;
                resend_at = Some(now + RESEND_AFTER);
            }

            // Fader
            if locked && value <= FADER_BOTTOM {
                locked = false;
                latch = app.make_latch(value);
            }
            if shift {
                let target = storage.query(|s| s.phrase);
                if let Some(new) = latch.update(value, LatchLayer::Alt, target) {
                    storage.modify_and_save(|s| s.phrase = new);
                }
            } else if !locked {
                let target = storage.query(|s| s.level);
                if let Some(new) = latch.update(value, LatchLayer::Main, target) {
                    storage.modify_and_save(|s| s.level = new);
                }
            }
            let (level, phrase) = storage.query(|s| (s.level, s.phrase));

            // Outputs
            if let Some(jack) = &cv_out {
                // 0V to +5V
                jack.set_value(2047 + level / 2);
            }
            if resend_at.is_some_and(|at| now >= at) {
                resend_at = None;
                last_sent = [None; TARGETS];
            }
            if now >= next_send {
                for ((target, midi), last) in targets.iter().zip(&midi).zip(&mut last_sent) {
                    // Start equal to End switches a CC off
                    if target.start == target.end {
                        continue;
                    }
                    let cc_value = target_value(target.start, target.end, level);
                    if *last != Some(cc_value) {
                        // send_cc takes 12 bits and divides by 32
                        midi.send_cc(target.cc, cc_value * 32).await;
                        *last = Some(cc_value);
                        next_send = now + SEND_INTERVAL;
                    }
                }
            }

            // LEDs
            let index = phrase_index(phrase);
            let bars = PHRASE_BARS[index];
            if shift {
                leds.set(0, Led::Top, PHRASE_COLORS[index], Brightness::Mid);
            } else {
                let brightness =
                    Brightness::Custom((level as u32 * MAX_BRIGHTNESS as u32 / 4095) as u8);
                leds.set(0, Led::Top, Color::Yellow, brightness);
            }

            if armed.is_some() {
                let lit = (now.as_millis() / 80).is_multiple_of(2);
                let brightness = Brightness::Custom(if lit { MAX_BRIGHTNESS } else { 0 });
                leds.set(0, Led::Bottom, Color::White, brightness);
            } else if locked && value > FADER_BOTTOM {
                leds.set(0, Led::Bottom, Color::White, Brightness::Custom(60));
            } else {
                leds.unset(0, Led::Bottom);
            }

            let (color, brightness) = if now < drop_flash {
                (Color::White, MAX_BRIGHTNESS)
            } else if let Some(t) = tick {
                cue_led(phrase_pos(t, offset, bars), bars, build_bars)
            } else {
                (Color::Blue, 40)
            };
            leds.set(0, Led::Button, color, Brightness::Custom(brightness));
        }
    };

    let scene_handler = async {
        loop {
            match app.wait_for_scene_event().await {
                SceneEvent::LoadScene(scene) => {
                    storage.load_from_scene(scene).await;
                    scene_loaded.set(true);
                }
                SceneEvent::SaveScene(scene) => storage.save_to_scene(scene).await,
            }
        }
    };

    join(main_loop, scene_handler).await;
}
