//! ES9Mixer — seven faders driving the Expert Sleepers ES-9 mixer over MIDI CC.
//!
//! - Fader: sends its channel's CC through the selected curve, scaled to the
//!   channel's ceiling.
//! - Shift+Fader: sets the channel's ceiling, CC 0-127. It defaults to the
//!   "0 dB CC" param (103): above that the ES-9 mixer adds up to +6 dB, which
//!   clips. While Shift is held the top LED shows the ceiling, fading with its
//!   level: blue below -6 dB, white from -6 dB to 0 dB, red above 0 dB.
//! - Button: mutes the channel (its current CC fades to 0); press again to unmute.
//! - Shift+Button: steps the channel's CC by +16 within its 64-CC block
//!   (4 positions), routing it to another ES-9 mix destination. The old CC keeps
//!   its last value. The LEDs show the position in one of four colours.
//!
//! The top LED shows the level and blinks while the CC sent is above 0 dB.

use embassy_futures::{
    join::join4,
    select::{select, select3},
};
use embassy_sync::{blocking_mutex::raw::NoopRawMutex, signal::Signal};
use embassy_time::{Duration, Instant};
use heapless::Vec;
use libfp::{
    ext::FromValue, latch::LatchLayer, AppIcon, Brightness, Color, MidiCc, MidiChannel, MidiOut,
    APP_MAX_PARAMS,
};
use serde::{Deserialize, Serialize};

use libfp::{Config, Curve, Param, Value};

use crate::app::{App, AppParams, AppStorage, Led, ManagedStorage, ParamStore, SceneEvent};

pub const CHANNELS: usize = 7;
pub const PARAMS: usize = 9;

/// Base CC per fader: the ES-9's seven stereo-linked mixer inputs
const BASE_CC: [u8; CHANNELS] = [0, 2, 4, 6, 64, 66, 68];

/// Default LED colour per offset step. Picked to stay distinct with red-green colour
/// blindness: neutral, yellow, light blue and deep blue differ along the
/// blue-yellow axis and in lightness, never only in red vs green.
const STEP_COLORS: [Color; 4] = [Color::White, Color::Yellow, Color::SkyBlue, Color::Blue];

/// CCs per 6 dB below 0 dB, assuming the ES-9's +6 dB spans the 24 CCs from
/// 103 to 127. ponytail: assumed dB-linear law, measure the ES-9 if it's off.
const CC_PER_6DB: u8 = 24;

/// On and off time of the above 0 dB blink
const BLINK_MS: u64 = 125;

/// Mute and unmute fade, to avoid clicks
const FADE_MS: u16 = 30;
/// One CC at most per interval: a full MIDI queue discards messages silently
const SEND_INTERVAL: Duration = Duration::from_millis(2);
/// Button brightness of a muted channel while Shift is held
const MUTED_BRIGHTNESS: Brightness = Brightness::Custom(60);

/// Stored ceiling meaning "not set: use the 0 dB CC param"
const CEILING_DEFAULT: u16 = u16::MAX;

pub static CONFIG: Config<PARAMS> = Config::new(
    "ES9Mixer",
    "Seven-fader ES-9 mixer over MIDI CC",
    Color::SkyBlue,
    AppIcon::Fader,
)
.add_param(Param::Curve {
    name: "Curve",
    variants: &[Curve::Linear, Curve::Logarithmic, Curve::Exponential],
})
.add_param(Param::MidiChannel {
    name: "MIDI Channel",
})
.add_param(Param::bool {
    name: "Store state",
})
.add_param(Param::i32 {
    name: "0 dB CC",
    min: 1,
    max: 127,
})
.add_param(Param::Color {
    name: "CC +0 color",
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
})
.add_param(Param::Color {
    name: "CC +16 color",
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
})
.add_param(Param::Color {
    name: "CC +32 color",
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
})
.add_param(Param::Color {
    name: "CC +48 color",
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
})
.add_param(Param::MidiOut);

pub struct Params {
    curve: Curve,
    midi_channel: MidiChannel,
    save_state: bool,
    zero_db_cc: i32,
    step_colors: [Color; 4],
    midi_out: MidiOut,
}

impl AppParams for Params {
    fn from_values(values: &[Value]) -> Option<Self> {
        if values.len() < PARAMS {
            return None;
        }
        Some(Self {
            curve: Curve::from_value(values[0]),
            midi_channel: MidiChannel::from_value(values[1]),
            save_state: bool::from_value(values[2]),
            zero_db_cc: i32::from_value(values[3]),
            step_colors: core::array::from_fn(|i| Color::from_value(values[4 + i])),
            midi_out: MidiOut::from_value(values[8]),
        })
    }

    fn to_values(&self) -> Vec<Value, APP_MAX_PARAMS> {
        let mut vec = Vec::new();
        // PARAMS (9) <= APP_MAX_PARAMS, so these pushes cannot overflow
        vec.push(self.curve.into()).unwrap();
        vec.push(self.midi_channel.into()).unwrap();
        vec.push(self.save_state.into()).unwrap();
        vec.push(self.zero_db_cc.into()).unwrap();
        for color in self.step_colors {
            vec.push(color.into()).unwrap();
        }
        vec.push(self.midi_out.into()).unwrap();
        vec
    }
}

#[derive(Serialize, Deserialize)]
pub struct Storage {
    fader: [u16; CHANNELS],
    /// Shift+Fader ceiling per channel (12-bit, 4095 = CC 127), or CEILING_DEFAULT
    ceiling: [u16; CHANNELS],
    muted: [bool; CHANNELS],
    /// CC offset step per channel, 0-3 (x16)
    step: [u8; CHANNELS],
}

impl Default for Storage {
    fn default() -> Self {
        Self {
            fader: [0; CHANNELS],
            ceiling: [CEILING_DEFAULT; CHANNELS],
            muted: [false; CHANNELS],
            step: [0; CHANNELS],
        }
    }
}

impl AppStorage for Storage {}

/// CC `base` shifted by `step * 16`, wrapping within its 64-CC block (0-63 or 64-127)
fn effective_cc(base: u8, step: u8) -> u8 {
    let block = base & 64;
    block + (base - block + step * 16) % 64
}

/// Next mute gain (0..=4095), called every millisecond
fn fade(gain: u16, muted: bool) -> u16 {
    let step = 4095 / FADE_MS + 1;
    if muted {
        gain.saturating_sub(step)
    } else {
        (gain + step).min(4095)
    }
}

/// CC and 12-bit value to send next, if any. `last` is the CC and 7-bit value sent
/// before. A muted channel that changes its CC mid-fade leaves the old one at 0.
fn next_cc(last: Option<(u8, u16)>, out: (u8, u16), muted: bool) -> Option<(u8, u16)> {
    match last {
        Some((cc, value)) if muted && cc != out.0 && value != 0 => Some((cc, 0)),
        _ => (last != Some((out.0, out.1 / 32))).then_some(out),
    }
}

/// Without 'Store state', start from the physical faders, unmuted, no offsets,
/// default ceilings
fn reset(app: &App<CHANNELS>, storage: &ManagedStorage<Storage>) {
    let faders = app.use_faders();
    storage.modify(|s| {
        *s = Storage {
            fader: core::array::from_fn(|chan| faders.get_value_at(chan)),
            ..Storage::default()
        }
    });
}

/// Ceiling LED colour: blue below -6 dB, white up to 0 dB, red above (clips)
fn zone_color(ceiling: u16, zero_db_cc: u8) -> Color {
    let cc = (ceiling / 32) as u8;
    if cc > zero_db_cc {
        Color::Red
    } else if cc + CC_PER_6DB >= zero_db_cc {
        Color::White
    } else {
        Color::Blue
    }
}

/// Dimmed top LED for a 12-bit value, at most as bright as the buttons. Starts at
/// a visible floor, since gamma makes low levels disappear.
fn meter_brightness(value: u16) -> Brightness {
    if value < 32 {
        return Brightness::Off;
    }
    Brightness::Custom((60 + value.min(4095) as u32 * 120 / 4095) as u8)
}

#[embassy_executor::task(pool_size = 16/CHANNELS)]
pub async fn wrapper(app: App<CHANNELS>, exit_signal: &'static Signal<NoopRawMutex, bool>) {
    let param_store = ParamStore::<Params>::new(
        app.app_id,
        app.layout_id,
        Params {
            curve: Curve::Logarithmic,
            midi_channel: MidiChannel::default(),
            save_state: true,
            zero_db_cc: 103,
            step_colors: STEP_COLORS,
            midi_out: MidiOut::default(),
        },
    );
    let storage = ManagedStorage::<Storage>::new(app.app_id, app.layout_id);

    param_store.load().await;
    storage.load().await;
    // Not in `run`, which restarts on every settings change
    if !param_store.query(|p| p.save_state) {
        reset(&app, &storage);
    }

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
    let (curve, midi_chan, save_state, zero_db_cc, step_colors, midi_out) = params.query(|p| {
        (
            p.curve,
            p.midi_channel,
            p.save_state,
            p.zero_db_cc.clamp(1, 127) as u8,
            p.step_colors,
            p.midi_out,
        )
    });
    // CC n is 12-bit n * 32 (send_cc scales 12 -> 7 bit by / 32)
    let default_ceiling = zero_db_cc as u16 * 32;
    let ceiling_of = |stored: u16| {
        if stored == CEILING_DEFAULT {
            default_ceiling
        } else {
            stored
        }
    };

    let buttons = app.use_buttons();
    let faders = app.use_faders();
    let leds = app.use_leds();
    let midi = app.use_midi_output(midi_out, midi_chan, false);

    let output_loop = async {
        // (cc, 7-bit value) last sent per channel
        let mut last_sent: [Option<(u8, u16)>; CHANNELS] = [None; CHANNELS];
        let mut gain = storage.query(|s| s.muted.map(|muted| if muted { 0 } else { 4095 }));
        let mut send_chan = 0;
        let mut next_send = Instant::now();

        loop {
            app.delay_millis(1).await;
            let now = Instant::now();
            let shift = buttons.is_shift_pressed();
            let blink_on = (now.as_millis() / BLINK_MS).is_multiple_of(2);
            let (fader, ceiling, muted, step) =
                storage.query(|s| (s.fader, s.ceiling, s.muted, s.step));

            let mut out = [(0u8, 0u16); CHANNELS];
            for chan in 0..CHANNELS {
                let ceiling = ceiling_of(ceiling[chan]);
                let cc = effective_cc(BASE_CC[chan], step[chan]);
                gain[chan] = if muted[chan] && last_sent[chan].is_some_and(|(last, _)| last != cc) {
                    0
                } else {
                    fade(gain[chan], muted[chan])
                };
                // Scale the whole fader travel to 0..=ceiling, keeping its resolution
                let level = curve.at(fader[chan]) as u32 * ceiling as u32 / 4095;
                let value = (level * gain[chan] as u32 / 4095) as u16;
                out[chan] = (cc, value);

                let color = step_colors[step[chan] as usize];
                if shift {
                    let zone = zone_color(ceiling, zero_db_cc);
                    // Ceiling in its zone colour, fading with its level as in Control
                    leds.set(chan, Led::Top, zone, meter_brightness(ceiling));
                    // Every channel's destination, dimmed when muted
                    let brightness = if muted[chan] {
                        MUTED_BRIGHTNESS
                    } else {
                        Brightness::Mid
                    };
                    leds.set(chan, Led::Button, color, brightness);
                } else {
                    // The CC as sent, blinking above 0 dB
                    let hot = value / 32 > zero_db_cc as u16;
                    let brightness = if hot && !blink_on {
                        Brightness::Off
                    } else {
                        meter_brightness(value)
                    };
                    leds.set(chan, Led::Top, color, brightness);
                    if muted[chan] {
                        leds.unset(chan, Led::Button);
                    } else {
                        leds.set(chan, Led::Button, color, Brightness::Mid);
                    }
                }
            }

            if now >= next_send {
                // Take turns, so one moving fader can't hold up the others
                for _ in 0..CHANNELS {
                    let chan = send_chan;
                    send_chan = (send_chan + 1) % CHANNELS;
                    if let Some((cc, value)) = next_cc(last_sent[chan], out[chan], muted[chan]) {
                        midi.send_cc(MidiCc::from(cc), value).await;
                        last_sent[chan] = Some((cc, value / 32));
                        next_send = now + SEND_INTERVAL;
                        break;
                    }
                }
            }
        }
    };

    let fader_handler = async {
        let mut latch: [_; CHANNELS] =
            core::array::from_fn(|chan| app.make_latch(faders.get_value_at(chan)));

        loop {
            let chan = faders.wait_for_any_change().await;
            let layer = LatchLayer::from(buttons.is_shift_pressed());
            let target = storage.query(|s| match layer {
                LatchLayer::Main => s.fader[chan],
                _ => ceiling_of(s.ceiling[chan]),
            });
            if let Some(value) = latch[chan].update(faders.get_value_at(chan), layer, target) {
                storage.modify_and_save(|s| match layer {
                    LatchLayer::Main => s.fader[chan] = value,
                    _ => s.ceiling[chan] = value,
                });
            }
        }
    };

    let button_handler = async {
        loop {
            let (chan, shift) = buttons.wait_for_any_down().await;
            if shift {
                storage.modify_and_save(|s| s.step[chan] = (s.step[chan] + 1) % 4);
            } else {
                storage.modify_and_save(|s| s.muted[chan] = !s.muted[chan]);
            }
        }
    };

    let scene_handler = async {
        loop {
            match app.wait_for_scene_event().await {
                SceneEvent::LoadScene(scene) => {
                    storage.load_from_scene(scene).await;
                    if !save_state {
                        reset(app, storage);
                    }
                }
                SceneEvent::SaveScene(scene) => storage.save_to_scene(scene).await,
            }
        }
    };

    join4(output_loop, fader_handler, button_handler, scene_handler).await;
}
