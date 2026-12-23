//! Foundry — drum pattern player for one instrument per channel: kick, snare,
//! hi-hat or tom, with velocity dynamics, fills and a velocity gate output.
//!
//! - Fader: selects one of 8 patterns, switching on the next bar.
//! - Shift+Fader: dynamics. Bottom is flat full velocity, the middle plays the
//!   pattern's accents and ghosts, above that velocities get more and more random.
//! - Hold Button+Fader: fill density.
//! - Tap: mute. Shift+Tap: fill on the next bar.
//!
//! To add an instrument, append to `Instrument` param variants, `PATTERNS`,
//! `FILLS`, `DEFAULT_NOTES` and `INSTRUMENT_COLORS`. Never reorder: the
//! instrument is stored by index.

use core::cell::Cell;

use embassy_futures::{
    join::join3,
    select::{select, select3},
};
use embassy_sync::{blocking_mutex::raw::NoopRawMutex, signal::Signal};
use embassy_time::{Duration, Instant};
use heapless::Vec;
use libfp::{
    ext::FromValue, latch::LatchLayer, AppIcon, Brightness, ClockDivision, Color, Config,
    MidiChannel, MidiNote, MidiOut, Param, Range, Value, APP_MAX_PARAMS,
};
use serde::{Deserialize, Serialize};

use crate::app::{
    App, AppParams, AppStorage, ClockEvent, Led, ManagedStorage, ParamStore, SceneEvent,
};

pub const CHANNELS: usize = 1;
pub const PARAMS: usize = 9;

const INSTRUMENTS: usize = 4;
const PATTERN_COUNT: usize = 8;
const BAR_STEPS: usize = 16;
/// Patterns are two bars long
const PATTERN_STEPS: usize = 32;
/// A 16th note at 24 PPQN
const STEP_TICKS: u64 = 6;

/// `X` accent, `x` normal hit, `o` ghost note, `.` rest
#[rustfmt::skip]
const PATTERNS: [[[u8; PATTERN_STEPS]; PATTERN_COUNT]; INSTRUMENTS] = [
    // Kick
    [
        *b"X...X...X...X...X...X...X...X...", // four to the floor
        *b"X...X...X...X...X...X...X...X..x", // with a pickup every other bar
        *b"X..oX...X..oX...X..oX...X..oX...", // pendulum: ghost before 2 and 4
        *b"X...X.x.X...X...X...X.x.X...X.o.", // off-beat push
        *b"X.....X...x.X...X.....X...x.X..o", // broken
        *b"X..x..X.X..x..X.X..x..X.X..x..Xo", // 3-3-2
        *b"X.......X..x....X.......X..x..x.", // half time
        *b"X.ooX.ooX.ooX.ooX.ooX.ooX.ooX.oo", // rolling
    ],
    // Snare, clap or rim
    [
        *b"....X.......X.......X.......X...", // backbeat
        *b"....X..o.o..X.......X..o.o..X..o", // backbeat with ghosts
        *b"..x...X...x...X...x...X...x..oX.", // off-beats
        *b"...x..X....x..X....x..X..o.x..X.", // syncopated 16ths
        *b"....X.......X..x....X..x....X.o.", // backbeat with answers
        *b"........X...............X....o.o", // half time
        *b"x..x..X...x..X..x..x..X...x..Xo.", // clave
        *b"o.o.X.o.o.o.X.ooo.o.X.o.o.ooX.ox", // driving
    ],
    // Hi-hat
    [
        *b"..X...X...X...X...X...X...X...X.", // off-beats
        *b"..X...X...X...Xo..X...X...X..oXo", // with pickups
        *b"x.X.x.X.x.X.x.X.x.X.x.X.x.X.x.X.", // 8ths
        *b"..Xo..Xo..Xo..Xo..Xo..Xo..Xo..Xo", // gallop
        *b"xoXoxoXoxoXoxoXoxoXoxoXoxoXoxoXo", // 16ths
        *b".oXo.oXo.oXo.oXo.oXo.oXo.oXo.oXo", // 16ths ducking the kick
        *b"X..x..x..x..x..x..x..x..x..x..x.", // 3 against 4
        *b"x.Xox..Xx.Xo.oX.x.Xox..Xx.Xo.oXo", // broken
    ],
    // Tom
    [
        *b"..............X...............X.", // last off-beat of the bar
        *b"......x.......X.......x...o.x.X.", // call and answer
        *b".oXo.oxo.oXo.oxo.oXo.oxo.oXo.oxX", // rolling 16ths
        *b"...x..x..X..x..x..X..x..x..X..x.", // 3 against 4
        *b"..x..x.X..x..xo...x..x.X..x.x.X.", // tribal
        *b"...X..x....X..x....X..x....X..xo", // 3-3-2 around the kick
        *b"........................x.x.xoXx", // turnaround every other bar
        *b"x.oxo.xoX.oxo.xox.oxo.xoX.oxoxXo", // dense
    ],
];

/// Steps a fill adds to the bar: `1` from the lowest density, `4` only at the highest
const FILLS: [[u8; BAR_STEPS]; INSTRUMENTS] = [
    *b"...4...3..4..231",
    *b"......4.34232121",
    *b"...4...3.4.3.2.1",
    *b"..4..3.4.32.4121",
];

/// General MIDI: bass drum, snare, closed hi-hat, low tom
const DEFAULT_NOTES: [u8; INSTRUMENTS] = [36, 38, 42, 45];

/// White, yellow, light blue and deep blue differ without telling red from green
const INSTRUMENT_COLORS: [Color; INSTRUMENTS] =
    [Color::White, Color::Yellow, Color::SkyBlue, Color::Blue];
/// Choices of the 'Color' param after "Instrument default", in the same order
const COLOR_CHOICES: [Color; 10] = [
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
];
/// Patterns 1-4, and again blinking for 5-8
const PATTERN_COLORS: [Color; 4] = [Color::White, Color::Yellow, Color::SkyBlue, Color::Blue];

/// 12-bit velocities, MIDI 127, 97 and 47
const ACCENT: u16 = 4095;
const NORMAL: u16 = 3120;
const GHOST: u16 = 1520;
const MIN_VELOCITY: u16 = 320;

/// Middle of the dynamics fader: the pattern as written, with some room to hit it
const AS_WRITTEN: u16 = 2048;
const AS_WRITTEN_ZONE: u16 = 100;

/// Bars between automatic fills, 0 is never
const FILL_EVERY: [u64; 5] = [0, 2, 4, 8, 16];

const JACK_VELOCITY_5V: usize = 1;
const JACK_VELOCITY_10V: usize = 2;
const JACK_ACCENTS: usize = 3;
/// 0-10V jack: 5V, and the 2V that the softest velocity gate still reaches, so
/// ghost notes keep triggering
const FIVE_VOLTS: u16 = 2048;
const TWO_VOLTS: u16 = 819;

const TAP_MAX: Duration = Duration::from_millis(400);
const HOLD_MOVE: u16 = 50;
const FLASH_MS: u64 = 60;

pub static CONFIG: Config<PARAMS> = Config::new(
    "Foundry",
    "Drum patterns: kick, snare, hi-hat, tom",
    Color::White,
    AppIcon::SequenceSquare,
)
.add_param(Param::Enum {
    name: "Instrument",
    variants: &["Kick", "Snare", "Hi-hat", "Tom"],
})
.add_param(Param::MidiChannel {
    name: "MIDI Channel",
})
.add_param(Param::bool {
    name: "Default note",
})
.add_param(Param::MidiNote { name: "MIDI Note" })
.add_param(Param::i32 {
    name: "GATE %",
    min: 1,
    max: 100,
})
.add_param(Param::Enum {
    name: "Fill every",
    variants: &["Off", "2 bars", "4 bars", "8 bars", "16 bars"],
})
.add_param(Param::Enum {
    name: "Jack",
    variants: &[
        "Gate",
        "Velocity gate 5V",
        "Velocity gate 10V",
        "Accents only",
    ],
})
.add_param(Param::Enum {
    name: "Color",
    variants: &[
        "Instrument default",
        "White",
        "Yellow",
        "Light blue",
        "Blue",
        "Red",
        "Orange",
        "Pink",
        "Violet",
        "Cyan",
        "Green",
    ],
})
.add_param(Param::MidiOut);

pub struct Params {
    instrument: usize,
    midi_channel: MidiChannel,
    default_note: bool,
    note: MidiNote,
    gate: i32,
    fill_every: usize,
    jack: usize,
    /// 0 is the instrument's default, then `COLOR_CHOICES`
    color: usize,
    midi_out: MidiOut,
}

impl AppParams for Params {
    fn from_values(values: &[Value]) -> Option<Self> {
        // Exact, so settings saved by the version with 10 params aren't misread
        if values.len() != PARAMS {
            return None;
        }
        Some(Self {
            instrument: usize::from_value(values[0]),
            midi_channel: MidiChannel::from_value(values[1]),
            default_note: bool::from_value(values[2]),
            note: MidiNote::from_value(values[3]),
            gate: i32::from_value(values[4]),
            fill_every: usize::from_value(values[5]),
            jack: usize::from_value(values[6]),
            color: usize::from_value(values[7]),
            midi_out: MidiOut::from_value(values[8]),
        })
    }

    fn to_values(&self) -> Vec<Value, APP_MAX_PARAMS> {
        let mut vec = Vec::new();
        // PARAMS (9) <= APP_MAX_PARAMS, so these pushes cannot overflow
        vec.push(self.instrument.into()).unwrap();
        vec.push(self.midi_channel.into()).unwrap();
        vec.push(self.default_note.into()).unwrap();
        vec.push(self.note.into()).unwrap();
        vec.push(self.gate.into()).unwrap();
        vec.push(self.fill_every.into()).unwrap();
        vec.push(self.jack.into()).unwrap();
        vec.push(self.color.into()).unwrap();
        vec.push(self.midi_out.into()).unwrap();
        vec
    }
}

#[derive(Serialize, Deserialize)]
pub struct Storage {
    pattern: u16,
    dynamics: u16,
    fill: u16,
    muted: bool,
}

impl Default for Storage {
    fn default() -> Self {
        Self {
            pattern: 0,
            // The pattern's own accents and ghosts, nothing random
            dynamics: 2048,
            // Density 2 of 4
            fill: 2048,
            muted: false,
        }
    }
}

impl AppStorage for Storage {}

fn pattern_index(value: u16) -> usize {
    value.min(4095) as usize * PATTERN_COUNT / 4096
}

/// 0 (no fill) to 4
fn fill_density(value: u16) -> u8 {
    (value.min(4095) as u32 * 5 / 4096) as u8
}

/// Written velocity of a step and whether it is an accent. Fills only add hits
/// on rests and get louder towards the end of the bar.
fn step_hit(
    instrument: usize,
    pattern: usize,
    step: usize,
    fill: Option<u8>,
) -> Option<(u16, bool)> {
    match PATTERNS[instrument][pattern][step % PATTERN_STEPS] {
        b'X' => return Some((ACCENT, true)),
        b'x' => return Some((NORMAL, false)),
        b'o' => return Some((GHOST, false)),
        _ => {}
    }
    let in_bar = step % BAR_STEPS;
    let needed = FILLS[instrument][in_bar];
    match fill {
        Some(density) if needed.is_ascii_digit() && needed - b'0' <= density => {
            Some((1800 + in_bar as u16 * 140, false))
        }
        _ => None,
    }
}

/// Dynamics fader value with the zone around the middle snapped to it
fn snap_dynamics(value: u16) -> u16 {
    if value.abs_diff(AS_WRITTEN) <= AS_WRITTEN_ZONE {
        AS_WRITTEN
    } else {
        value
    }
}

/// Applies the dynamics fader to a written velocity. `random` is 0..=4095.
fn play_velocity(written: u16, dynamics: u16, random: u16) -> u16 {
    let contrast = dynamics.min(2048) as i32;
    let spread = (dynamics.min(4095) as i32 - 2048).max(0);
    let velocity = 4095 - (4095 - written as i32) * contrast / 2048;
    // Up to about +/-30 MIDI velocity at the top of the fader
    let offset = (random.min(4095) as i32 - 2048) * spread / 2048 * 960 / 2048;
    (velocity + offset).clamp(MIN_VELOCITY as i32, 4095) as u16
}

/// Jack level for a hit on the 0-10V range, None when it doesn't fire
fn jack_level(mode: usize, velocity: u16, accent: bool) -> Option<u16> {
    let scaled =
        |max: u16| TWO_VOLTS + ((max - TWO_VOLTS) as u32 * velocity.min(4095) as u32 / 4095) as u16;
    match mode {
        JACK_VELOCITY_5V => Some(scaled(FIVE_VOLTS)),
        JACK_VELOCITY_10V => Some(scaled(4095)),
        JACK_ACCENTS => accent.then_some(FIVE_VOLTS),
        _ => Some(FIVE_VOLTS),
    }
}

/// Gate length in ticks, always ending before the next step
fn gate_ticks(percent: i32) -> u64 {
    (percent.clamp(1, 100) as u64 * STEP_TICKS / 100).clamp(1, STEP_TICKS - 1)
}

#[embassy_executor::task(pool_size = 16/CHANNELS)]
pub async fn wrapper(app: App<CHANNELS>, exit_signal: &'static Signal<NoopRawMutex, bool>) {
    let param_store = ParamStore::<Params>::new(
        app.app_id,
        app.layout_id,
        Params {
            instrument: 0,
            midi_channel: MidiChannel::default(),
            default_note: true,
            note: MidiNote::from(36),
            gate: 50,
            fill_every: 2,
            jack: 0,
            color: 0,
            midi_out: MidiOut::default(),
        },
    );
    let storage = ManagedStorage::<Storage>::new(app.app_id, app.layout_id);

    param_store.load().await;
    storage.load().await;

    // Note sounding when a settings change restarts `run`, and where it was sent
    let sounding: Cell<Option<(MidiNote, MidiChannel, MidiOut)>> = Cell::new(None);

    let app_loop = async {
        loop {
            select3(
                run(&app, &param_store, &storage, &sounding),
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
    sounding: &Cell<Option<(MidiNote, MidiChannel, MidiOut)>>,
) {
    let (instrument, midi_chan, note, gate_len, fill_every, jack_mode, color, midi_out) = params
        .query(|p| {
            let instrument = p.instrument.min(INSTRUMENTS - 1);
            let note = if p.default_note {
                MidiNote::from(DEFAULT_NOTES[instrument])
            } else {
                p.note
            };
            let color = p
                .color
                .checked_sub(1)
                .and_then(|i| COLOR_CHOICES.get(i).copied())
                .unwrap_or(INSTRUMENT_COLORS[instrument]);
            (
                instrument,
                p.midi_channel,
                note,
                gate_ticks(p.gate),
                FILL_EVERY[p.fill_every.min(FILL_EVERY.len() - 1)],
                p.jack,
                color,
                p.midi_out,
            )
        });

    let buttons = app.use_buttons();
    let fader = app.use_faders();
    let leds = app.use_leds();
    let die = app.use_die();
    let midi = app.use_midi_output(midi_out, midi_chan, false);
    let mut clock = app.use_clock();

    let jack = app.make_out_jack(0, Range::_0_10V).await;
    jack.set_value(0);
    if let Some((note, channel, out)) = sounding.take() {
        app.use_midi_output(out, channel, false)
            .send_note_off(note)
            .await;
    }

    let playing_pattern = app.make_global(pattern_index(storage.query(|s| s.pattern)));
    let fill_requested = app.make_global(false);
    let fill_playing = app.make_global(false);
    // Last hit, for the LED
    let hit_until = app.make_global(Instant::MIN);
    let hit_velocity = app.make_global(0u16);

    let sequencer = async {
        // Tick on which the sounding hit ends
        let mut note_off: Option<u64> = None;
        // The playing fill was requested, not automatic
        let mut requested = false;

        loop {
            match clock.wait_for_event(ClockDivision::_1).await {
                ClockEvent::Tick(tick) => {
                    if note_off.is_some_and(|at| tick >= at) {
                        note_off = None;
                        jack.set_value(0);
                        midi.send_note_off(note).await;
                        sounding.set(None);
                    }
                    if !tick.is_multiple_of(STEP_TICKS) {
                        continue;
                    }
                    let step = (tick / STEP_TICKS % PATTERN_STEPS as u64) as usize;
                    let (pattern, dynamics, fill, muted) =
                        storage.query(|s| (s.pattern, s.dynamics, s.fill, s.muted));

                    if step.is_multiple_of(BAR_STEPS) {
                        playing_pattern.set(pattern_index(pattern));
                        let bar = tick / (STEP_TICKS * BAR_STEPS as u64);
                        let due = fill_every > 0
                            && fill_density(fill) > 0
                            && (bar + 1).is_multiple_of(fill_every);
                        // Taken now, so a request during this fill is for the next bar
                        requested = fill_requested.get();
                        fill_requested.set(false);
                        fill_playing.set(due || requested);
                    }
                    // A requested fill is always audible, even at density 0
                    let density = fill_playing.get().then(|| {
                        let density = fill_density(fill);
                        if requested {
                            density.max(2)
                        } else {
                            density
                        }
                    });

                    let hit = step_hit(instrument, playing_pattern.get(), step, density);
                    if let (Some((written, accent)), false) = (hit, muted) {
                        let velocity = play_velocity(written, snap_dynamics(dynamics), die.roll());
                        if let Some(level) = jack_level(jack_mode, velocity, accent) {
                            jack.set_value(level);
                        }
                        sounding.set(Some((note, midi_chan, midi_out)));
                        midi.send_note_on(note, velocity).await;
                        note_off = Some(tick + gate_len);
                        hit_velocity.set(velocity);
                        hit_until.set(Instant::now() + Duration::from_millis(FLASH_MS));
                    }
                }
                ClockEvent::Stop | ClockEvent::Reset => {
                    if note_off.take().is_some() {
                        jack.set_value(0);
                        midi.send_note_off(note).await;
                        sounding.set(None);
                    }
                    fill_playing.set(false);
                }
                ClockEvent::Start => {}
            }
        }
    };

    let interface = async {
        let mut latch = app.make_latch(fader.get_value());
        // Button press that may still become a tap: when, and the fader position
        let mut press: Option<(Instant, u16)> = None;
        let mut tap = false;
        let mut was_down = buttons.is_button_pressed(0);

        loop {
            app.delay_millis(1).await;
            let now = Instant::now();
            let value = fader.get_value();
            let shift = buttons.is_shift_pressed();
            let down = buttons.is_button_pressed(0);

            if down && !was_down {
                if shift {
                    // Again cancels it, as long as it isn't playing yet
                    fill_requested.set(!fill_requested.get());
                } else {
                    press = Some((now, value));
                    tap = true;
                }
            }
            if !down {
                if let Some((since, _)) = press.take() {
                    if tap && now - since <= TAP_MAX {
                        storage.modify_and_save(|s| s.muted = !s.muted);
                    }
                }
            }
            was_down = down;

            let layer = if shift {
                tap = false;
                LatchLayer::Alt
            } else if let Some((_, start)) = press {
                if value.abs_diff(start) > HOLD_MOVE {
                    tap = false;
                }
                LatchLayer::Third
            } else {
                LatchLayer::Main
            };
            // While it can still be a tap the fader hasn't moved: leave the latch alone
            if !(tap && press.is_some()) {
                let target = storage.query(|s| match layer {
                    LatchLayer::Main => s.pattern,
                    LatchLayer::Alt => s.dynamics,
                    LatchLayer::Third => s.fill,
                });
                if let Some(new) = latch.update(value, layer, target) {
                    storage.modify_and_save(|s| match layer {
                        LatchLayer::Main => s.pattern = new,
                        LatchLayer::Alt => s.dynamics = new,
                        LatchLayer::Third => s.fill = new,
                    });
                }
            }

            // LEDs
            let (pattern, dynamics, fill, muted) =
                storage.query(|s| (s.pattern, s.dynamics, s.fill, s.muted));
            let millis = now.as_millis();

            let (top, brightness) = match layer {
                LatchLayer::Main if now < hit_until.get() => (color, 60 + hit_velocity.get() / 35),
                LatchLayer::Main => (color, 0),
                // White marks the middle, where velocities are as written
                LatchLayer::Alt if snap_dynamics(dynamics) == AS_WRITTEN => (Color::White, 120),
                LatchLayer::Alt => (Color::Blue, dynamics / 23),
                LatchLayer::Third => (Color::Red, fill_density(fill) as u16 * 45),
            };
            let brightness = Brightness::Custom(brightness.min(180) as u8);
            leds.set(0, Led::Top, top, brightness);

            // Selected pattern: blinking for 5-8, dim until it plays
            let index = pattern_index(pattern);
            let lit = index < PATTERN_COLORS.len() || (millis / 250).is_multiple_of(2);
            let brightness = match (lit, index == playing_pattern.get()) {
                (false, _) => 0,
                (true, false) => 70,
                (true, true) => 160,
            };
            let pattern_color = PATTERN_COLORS[index % PATTERN_COLORS.len()];
            leds.set(
                0,
                Led::Bottom,
                pattern_color,
                Brightness::Custom(brightness),
            );

            // Blinks while a fill is requested or playing
            let filling = fill_requested.get() || fill_playing.get();
            let brightness = if muted || (filling && !(millis / 80).is_multiple_of(2)) {
                Brightness::Off
            } else {
                Brightness::Mid
            };
            leds.set(0, Led::Button, color, brightness);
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

    join3(sequencer, interface, scene_handler).await;
}
