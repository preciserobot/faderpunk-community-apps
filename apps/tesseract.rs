//! Tesseract — performance control of the Ziqal Dimension MK3's internal
//! filter, VCA and their envelopes over MIDI CC (firmware 6.1.1 CC map).
//!
//! Four faders with three layers cover all 12 CCs:
//! - Fader: cutoff, resonance, filter env depth, VCA env depth.
//! - Shift+Fader: filter envelope A, D, S, R.
//! - Hold Button+Fader: VCA envelope A, D, S, R.
//! - Tap Button: toggles a punch value (filter open, resonance 0, filter env 0,
//!   VCA depth 0) and back to the fader value.
//!
//! The Dimension doesn't report its settings, so CCs are only sent when a value
//! or 'Max resonance' changes, when a scene loads, or at startup if 'Send on start' is enabled.

use core::cell::Cell;

use embassy_futures::{
    join::join,
    select::{select, select3},
};
use embassy_sync::{blocking_mutex::raw::NoopRawMutex, signal::Signal};
use embassy_time::{Duration, Instant};
use heapless::Vec;
use libfp::{
    ext::FromValue, latch::LatchLayer, utils::midi_gate, AppIcon, Brightness, Color, Config,
    MidiCc, MidiChannel, MidiOut, Param, Value, APP_MAX_PARAMS,
};
use serde::{Deserialize, Serialize};

use crate::app::{App, AppParams, AppStorage, Led, ManagedStorage, ParamStore, SceneEvent};

pub const CHANNELS: usize = 4;
pub const PARAMS: usize = 5;

const LAYERS: usize = 3;
const LAYER_MAIN: usize = 0;
const LAYER_FILTER_ENV: usize = 1;
const LAYER_VCA_ENV: usize = 2;
const CH_RESONANCE: usize = 1;

/// Dimension MK3 CCs per layer and fader. Filter mode (CC 25) is left out: the
/// 6.1.1 release notes list it as "not applied in code".
const CCS: [[u8; CHANNELS]; LAYERS] = [
    [26, 27, 28, 37], // cutoff, resonance, filter env depth, VCA env depth
    [29, 30, 31, 32], // filter A, D, S, R
    [33, 34, 35, 36], // VCA A, D, S, R
];

/// What a tap switches each main fader to
const PUNCH: [u16; CHANNELS] = [4095, 0, 0, 0];

/// Filter and VCA envelope layers. The main layer's colour is a param, yellow by
/// default: the three stay distinct with red-green colour blindness.
const FILTER_ENV_COLOR: Color = Color::Blue;
const VCA_ENV_COLOR: Color = Color::Red;

/// Full brightness is glaring, stay at the level of `Brightness::Mid`
const MAX_BRIGHTNESS: u32 = 180;
const PUNCHED_BRIGHTNESS: Brightness = Brightness::Custom(60);

/// A longer hold only shows the VCA layer, it isn't a tap
const TAP_MAX: Duration = Duration::from_millis(400);
/// Fader travel while the button is held that selects the VCA layer
const HOLD_MOVE: u16 = 50;
/// One CC at most per interval, so a full scene isn't dropped by the MIDI queue
const SEND_INTERVAL: Duration = Duration::from_millis(2);

pub static CONFIG: Config<PARAMS> = Config::new(
    "Tesseract",
    "Dimension MK3 filter, VCA and envelopes",
    Color::Yellow,
    AppIcon::KnobRound,
)
.add_param(Param::MidiChannel {
    name: "MIDI Channel",
})
.add_param(Param::i32 {
    name: "Max resonance",
    min: 1,
    max: 127,
})
.add_param(Param::bool {
    name: "Send on start",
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
})
.add_param(Param::MidiOut);

pub struct Params {
    midi_channel: MidiChannel,
    max_resonance: i32,
    send_on_start: bool,
    color: Color,
    midi_out: MidiOut,
}

impl AppParams for Params {
    fn from_values(values: &[Value]) -> Option<Self> {
        if values.len() < PARAMS {
            return None;
        }
        Some(Self {
            midi_channel: MidiChannel::from_value(values[0]),
            max_resonance: i32::from_value(values[1]),
            send_on_start: bool::from_value(values[2]),
            color: Color::from_value(values[3]),
            midi_out: MidiOut::from_value(values[4]),
        })
    }

    fn to_values(&self) -> Vec<Value, APP_MAX_PARAMS> {
        let mut vec = Vec::new();
        // PARAMS (5) <= APP_MAX_PARAMS, so these pushes cannot overflow
        vec.push(self.midi_channel.into()).unwrap();
        vec.push(self.max_resonance.into()).unwrap();
        vec.push(self.send_on_start.into()).unwrap();
        vec.push(self.color.into()).unwrap();
        vec.push(self.midi_out.into()).unwrap();
        vec
    }
}

#[derive(Serialize, Deserialize)]
pub struct Storage {
    /// Fader values per layer
    values: [[u16; CHANNELS]; LAYERS],
    punched: [bool; CHANNELS],
}

impl Default for Storage {
    fn default() -> Self {
        Self {
            values: [
                // Filter open, no resonance or filter envelope, full VCA envelope
                [4095, 0, 0, 4095],
                [0, 2048, 2048, 1024],
                [0, 2048, 3072, 1024],
            ],
            punched: [false; CHANNELS],
        }
    }
}

impl AppStorage for Storage {}

/// 12-bit value to send for a fader, with punch and the resonance limit applied
fn output_value(layer: usize, chan: usize, stored: u16, punched: bool, max_resonance: u8) -> u16 {
    if layer != LAYER_MAIN {
        return stored;
    }
    let value = if punched { PUNCH[chan] } else { stored };
    if chan == CH_RESONANCE {
        // CC n is 12-bit n * 32
        (value as u32 * max_resonance as u32 * 32 / 4095) as u16
    } else {
        value
    }
}

#[embassy_executor::task(pool_size = 16/CHANNELS)]
pub async fn wrapper(app: App<CHANNELS>, exit_signal: &'static Signal<NoopRawMutex, bool>) {
    let param_store = ParamStore::<Params>::new(
        app.app_id,
        app.layout_id,
        Params {
            midi_channel: MidiChannel::default(),
            max_resonance: 100,
            send_on_start: false,
            color: Color::Yellow,
            midi_out: MidiOut::default(),
        },
    );
    let storage = ManagedStorage::<Storage>::new(app.app_id, app.layout_id);

    param_store.load().await;
    storage.load().await;

    // Limit in use before a settings change restarted `run`, None at startup
    let last_max_resonance = Cell::new(None);

    let app_loop = async {
        loop {
            select3(
                run(&app, &param_store, &storage, &last_max_resonance),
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
    last_max_resonance: &Cell<Option<u8>>,
) {
    let (midi_chan, max_resonance, send_on_start, main_color, midi_out) = params.query(|p| {
        (
            p.midi_channel,
            p.max_resonance.clamp(1, 127) as u8,
            p.send_on_start,
            p.color,
            p.midi_out,
        )
    });

    let layer_colors: [Color; LAYERS] = [main_color, FILTER_ENV_COLOR, VCA_ENV_COLOR];

    let buttons = app.use_buttons();
    let faders = app.use_faders();
    let leds = app.use_leds();
    let midi = app.use_midi_output(midi_out, midi_chan, false);

    // Set to send all 12 CCs, whether or not they changed
    let send_all = app.make_global(send_on_start);

    let main_loop = async {
        let mut latch: [_; CHANNELS] =
            core::array::from_fn(|chan| app.make_latch(faders.get_value_at(chan)));

        // Button hold per channel: when it started, where the fader was, and
        // whether it can still become a tap
        let mut pressed: [Option<(Instant, u16)>; CHANNELS] = [None; CHANNELS];
        let mut tap: [bool; CHANNELS] = [false; CHANNELS];

        let outputs = || {
            let (values, punched) = storage.query(|s| (s.values, s.punched));
            let out: [[u16; CHANNELS]; LAYERS] = core::array::from_fn(|layer| {
                core::array::from_fn(|chan| {
                    let stored = values[layer][chan];
                    output_value(layer, chan, stored, punched[chan], max_resonance)
                })
            });
            out
        };
        let current = outputs();
        // 7-bit value last sent per CC; None forces a send
        let mut last_sent: [[Option<u16>; CHANNELS]; LAYERS] = core::array::from_fn(|layer| {
            core::array::from_fn(|chan| Some(midi_gate(current[layer][chan], false)))
        });
        // A new limit applies right away: it protects against loud self-oscillation
        if last_max_resonance
            .replace(Some(max_resonance))
            .is_some_and(|last| last != max_resonance)
        {
            last_sent[LAYER_MAIN][CH_RESONANCE] = None;
        }
        let mut send_idx = 0;
        let mut next_send = Instant::now();

        loop {
            app.delay_millis(1).await;
            let now = Instant::now();
            let shift = buttons.is_shift_pressed();

            for chan in 0..CHANNELS {
                let value = faders.get_value_at(chan);

                let down = buttons.is_button_pressed(chan);
                match (down, pressed[chan]) {
                    (true, None) => {
                        pressed[chan] = Some((now, value));
                        tap[chan] = !shift;
                    }
                    (false, Some((since, _))) => {
                        pressed[chan] = None;
                        if tap[chan] && now - since <= TAP_MAX {
                            storage.modify_and_save(|s| s.punched[chan] = !s.punched[chan]);
                        }
                    }
                    _ => {}
                }

                let (layer, latch_layer) = if shift {
                    tap[chan] = false;
                    (LAYER_FILTER_ENV, LatchLayer::Alt)
                } else if let Some((_, start)) = pressed[chan] {
                    if value.abs_diff(start) > HOLD_MOVE {
                        tap[chan] = false;
                    }
                    (LAYER_VCA_ENV, LatchLayer::Third)
                } else {
                    (LAYER_MAIN, LatchLayer::Main)
                };

                let (stored, punched) = storage.query(|s| (s.values[layer][chan], s.punched[chan]));
                // While it can still be a tap, the fader hasn't moved: leave the latch alone
                let maybe_tap = layer == LAYER_VCA_ENV && tap[chan];
                let mut shown = stored;
                if !maybe_tap {
                    if let Some(new) = latch[chan].update(value, latch_layer, stored) {
                        storage.modify_and_save(|s| s.values[layer][chan] = new);
                        shown = new;
                    }
                }

                let color = layer_colors[layer];
                leds.set(
                    chan,
                    Led::Top,
                    color,
                    Brightness::Custom((shown.min(4095) as u32 * MAX_BRIGHTNESS / 4095) as u8),
                );
                let brightness = if punched {
                    PUNCHED_BRIGHTNESS
                } else {
                    Brightness::Mid
                };
                leds.set(chan, Led::Button, color, brightness);
            }

            if send_all.get() {
                send_all.set(false);
                last_sent = [[None; CHANNELS]; LAYERS];
            }
            if now >= next_send {
                let out = outputs();
                // Take turns, so one moving fader can't hold up the others
                for _ in 0..LAYERS * CHANNELS {
                    let (layer, chan) = (send_idx / CHANNELS, send_idx % CHANNELS);
                    send_idx = (send_idx + 1) % (LAYERS * CHANNELS);
                    let value = out[layer][chan];
                    let sent = Some(midi_gate(value, false));
                    if last_sent[layer][chan] != sent {
                        midi.send_cc(MidiCc::from(CCS[layer][chan]), value).await;
                        last_sent[layer][chan] = sent;
                        next_send = now + SEND_INTERVAL;
                        break;
                    }
                }
            }
        }
    };

    let scene_handler = async {
        loop {
            match app.wait_for_scene_event().await {
                SceneEvent::LoadScene(scene) => {
                    storage.load_from_scene(scene).await;
                    send_all.set(true);
                }
                SceneEvent::SaveScene(scene) => storage.save_to_scene(scene).await,
            }
        }
    };

    join(main_loop, scene_handler).await;
}
