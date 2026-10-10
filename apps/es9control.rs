//! ES9Control — Control with a main/cue CC switch and a switchable main CC bank.
//!
//! Built for driving the Expert Sleepers ES-9 mixer over MIDI CC:
//! - Button mode "CC switch": the button swaps the fader value between the main
//!   CC and the cue CC. The active CC follows the fader, the other one gets 0.
//! - Shift+Button (any mode): steps the main CC by +16 within its 64-CC block
//!   (4 positions), selecting an alternate ES-9 mix destination. The old CC is
//!   sent 0 on change. Positions that would land on the cue CC are skipped.

use embassy_futures::{
    join::join4,
    select::{select, select3},
};
use embassy_sync::{blocking_mutex::raw::NoopRawMutex, signal::Signal};
use heapless::Vec;
use libfp::{
    ext::FromValue,
    latch::LatchLayer,
    utils::{
        attenuate, attenuate_bipolar, clickless, midi_gate, slew_exp, split_unsigned_value,
        SlewState,
    },
    AppIcon, Brightness, Color, MidiCc, MidiChannel, MidiOut, APP_MAX_PARAMS,
};
use serde::{Deserialize, Serialize};

use libfp::{Config, Curve, Param, Range, Value};

use crate::app::{App, AppParams, AppStorage, Led, ManagedStorage, ParamStore, SceneEvent};

pub const CHANNELS: usize = 1;
pub const PARAMS: usize = 13;

const MODE_MUTE: usize = 0;
const MODE_CC_TOGGLE: usize = 1;
const MODE_CC_MOMENTARY: usize = 2;
const MODE_INVERT_TOGGLE: usize = 3;
const MODE_INVERT_MOMENTARY: usize = 4;
const MODE_CC_SWITCH: usize = 5;

pub static CONFIG: Config<PARAMS> = Config::new(
    "ES9Control",
    "MIDI/CV controller with main/cue CC switch",
    Color::Violet,
    AppIcon::Fader,
)
.add_param(Param::Curve {
    name: "Curve",
    variants: &[Curve::Linear, Curve::Logarithmic, Curve::Exponential],
})
.add_param(Param::Range {
    name: "Range",
    variants: &[Range::_0_10V, Range::_Neg5_5V],
})
.add_param(Param::MidiChannel {
    name: "MIDI Channel",
})
.add_param(Param::MidiCc { name: "MIDI CC" })
.add_param(Param::bool {
    name: "Mute on release",
})
.add_param(Param::bool { name: "Invert" })
.add_param(Param::Color {
    name: "Color",
    variants: &[
        Color::Blue,
        Color::Green,
        Color::Rose,
        Color::Orange,
        Color::Cyan,
        Color::Pink,
        Color::Violet,
        Color::Yellow,
    ],
})
.add_param(Param::bool {
    name: "Store state",
})
.add_param(Param::Enum {
    name: "Button mode",
    variants: &[
        "Mute",
        "CC toggle",
        "CC momentary",
        "Invert toggle",
        "Invert momentary",
        "CC switch",
    ],
})
.add_param(Param::MidiChannel {
    name: "Button Channel",
})
.add_param(Param::MidiCc {
    name: "Button / Cue CC",
})
.add_param(Param::MidiNrpn)
.add_param(Param::MidiOut);

pub struct Params {
    curve: Curve,
    range: Range,
    midi_channel: MidiChannel,
    midi_cc: MidiCc,
    midi_out: MidiOut,
    on_release: bool,
    invert: bool,
    color: Color,
    save_state: bool,
    button_mode: usize,
    button_ch: MidiChannel,
    button_cc: MidiCc,
    nrpn: bool,
}

impl AppParams for Params {
    fn from_values(values: &[Value]) -> Option<Self> {
        if values.len() < PARAMS {
            return None;
        }
        Some(Self {
            curve: Curve::from_value(values[0]),
            range: Range::from_value(values[1]),
            midi_channel: MidiChannel::from_value(values[2]),
            midi_cc: MidiCc::from_value(values[3]),
            on_release: bool::from_value(values[4]),
            invert: bool::from_value(values[5]),
            color: Color::from_value(values[6]),
            save_state: bool::from_value(values[7]),
            button_mode: usize::from_value(values[8]),
            button_ch: MidiChannel::from_value(values[9]),
            button_cc: MidiCc::from_value(values[10]),
            nrpn: bool::from_value(values[11]),
            midi_out: MidiOut::from_value(values[12]),
        })
    }

    fn to_values(&self) -> Vec<Value, APP_MAX_PARAMS> {
        let mut vec = Vec::new();
        // PARAMS (13) <= APP_MAX_PARAMS, so these pushes cannot overflow
        vec.push(self.curve.into()).unwrap();
        vec.push(self.range.into()).unwrap();
        vec.push(self.midi_channel.into()).unwrap();
        vec.push(self.midi_cc.into()).unwrap();
        vec.push(self.on_release.into()).unwrap();
        vec.push(self.invert.into()).unwrap();
        vec.push(self.color.into()).unwrap();
        vec.push(self.save_state.into()).unwrap();
        vec.push(self.button_mode.into()).unwrap();
        vec.push(self.button_ch.into()).unwrap();
        vec.push(self.button_cc.into()).unwrap();
        vec.push(Value::MidiNrpn(self.nrpn)).unwrap();
        vec.push(self.midi_out.into()).unwrap();
        vec
    }
}

#[derive(Serialize, Deserialize)]
pub struct Storage {
    /// Mute state, or "cue active" in CC switch mode
    muted: bool,
    att_saved: u16,
    fad_val: u16,
    cc_offset_step: u8,
}

impl Default for Storage {
    fn default() -> Self {
        Self {
            muted: false,
            att_saved: 4095,
            fad_val: 4095,
            cc_offset_step: 0,
        }
    }
}

impl AppStorage for Storage {}

/// Main CC shifted by `step * 16`, wrapping within its 64-CC block (0-63 or 64-127)
fn effective_midi_cc(base: MidiCc, step: u8) -> MidiCc {
    let base_u8 = base.as_u16() as u8;
    let block_base: u8 = if base_u8 >= 64 { 64 } else { 0 };
    let block_offset = base_u8 - block_base;
    let new_offset = (block_offset + step * 16) % 64;
    MidiCc::from(block_base + new_offset)
}

/// Button LED while Shift is held: app color = no offset, orange = up, blue = wrapped down
fn offset_led_indicator(
    base: MidiCc,
    effective: MidiCc,
    configured_color: Color,
) -> (Color, Brightness) {
    let delta = effective.as_u16() as i16 - base.as_u16() as i16;
    match delta {
        16 => (Color::Orange, Brightness::Low),
        32 => (Color::Orange, Brightness::Mid),
        48 => (Color::Orange, Brightness::High),
        -16 => (Color::Blue, Brightness::Low),
        -32 => (Color::Blue, Brightness::Mid),
        -48 => (Color::Blue, Brightness::High),
        _ => (configured_color, Brightness::Mid),
    }
}

#[embassy_executor::task(pool_size = 16/CHANNELS)]
pub async fn wrapper(app: App<CHANNELS>, exit_signal: &'static Signal<NoopRawMutex, bool>) {
    let ch = app.start_channel as u8;
    let param_store = ParamStore::<Params>::new(
        app.app_id,
        app.layout_id,
        Params {
            curve: Curve::Linear,
            range: Range::_0_10V,
            midi_channel: MidiChannel::default(),
            midi_cc: MidiCc::from(32u8.saturating_add(ch)),
            midi_out: MidiOut::default(),
            on_release: false,
            invert: false,
            color: Color::Violet,
            save_state: true,
            button_mode: MODE_CC_SWITCH,
            button_ch: MidiChannel::default(),
            button_cc: MidiCc::from(48u8.saturating_add(ch)),
            nrpn: false,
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
    let (
        curve,
        midi_chan,
        midi_cc,
        midi_out,
        on_release,
        range,
        inverted,
        led_color,
        save_state,
        button_mode,
        button_ch,
        button_cc,
        nrpn,
    ) = params.query(|p| {
        (
            p.curve,
            p.midi_channel,
            p.midi_cc,
            p.midi_out,
            p.on_release,
            p.range,
            p.invert,
            p.color,
            p.save_state,
            p.button_mode,
            p.button_ch,
            p.button_cc,
            p.nrpn,
        )
    });

    let buttons = app.use_buttons();
    let fader = app.use_faders();
    let leds = app.use_leds();
    let midi = app.use_midi_output(midi_out, midi_chan, nrpn);
    // Button output never uses NRPN — hardcoded false regardless of the nrpn param
    let midi_button = app.use_midi_output(midi_out, button_ch, false);
    let i2c = app.use_i2c_output();

    let muted_glob = app.make_global(storage.query(|s| s.muted));
    let latch_layer_glob = app.make_global(LatchLayer::Main);
    let inv_state = app.make_global(false);
    // Button currently held, for the momentary modes' LED
    let held = app.make_global(false);

    if !save_state {
        storage.modify(|s| s.cc_offset_step = 0);
    }

    let bipolar = range.is_bipolar();

    let jack = if !bipolar {
        app.make_out_jack(0, Range::_0_10V).await
    } else {
        app.make_out_jack(0, Range::_Neg5_5V).await
    };

    let main_loop = async {
        let mut latch = app.make_latch(fader.get_value());
        let mut main_layer_value = fader.get_value();
        let mut fad_val = 0;
        let mut out = SlewState::new();
        let mut last_midi = u32::MAX;
        let mut last_button_midi = u32::MAX;
        let mut last_i2c = 0u16;
        let mut last_cc_offset_step = storage.query(|s| s.cc_offset_step);

        loop {
            app.delay_millis(1).await;

            let latch_active_layer =
                latch_layer_glob.set(LatchLayer::from(buttons.is_shift_pressed()));
            let att_layer_value = storage.query(|s| s.att_saved);
            if save_state {
                main_layer_value = storage.query(|s| s.fad_val);
            }

            let latch_target_value = match latch_active_layer {
                LatchLayer::Main => main_layer_value,
                LatchLayer::Alt => att_layer_value,
                LatchLayer::Third => 0,
            };

            if let Some(new_value) =
                latch.update(fader.get_value(), latch_active_layer, latch_target_value)
            {
                match latch_active_layer {
                    LatchLayer::Main => {
                        if save_state {
                            storage.modify(|s| s.fad_val = new_value);
                        } else {
                            main_layer_value = new_value;
                        }
                    }
                    LatchLayer::Alt => {
                        // Update storage but don't save yet
                        storage.modify(|s| s.att_saved = new_value);
                    }
                    LatchLayer::Third => {}
                }
            }

            // Calculate output values. In CC switch mode, "muted" means the cue
            // CC is active, so the main CC and the CV output are muted.
            let muted = if button_mode == MODE_MUTE || button_mode == MODE_CC_SWITCH {
                muted_glob.get()
            } else {
                false
            };
            let att_layer_value = storage.query(|s| s.att_saved);
            let val = if muted {
                if bipolar {
                    2047
                } else {
                    0
                }
            } else if !bipolar {
                fad_val = clickless(fad_val, curve.at(main_layer_value));
                fad_val
            } else if main_layer_value > 2047 {
                fad_val = clickless(fad_val, curve.at((main_layer_value - 2047) * 2) / 2 + 2047);
                fad_val
            } else {
                fad_val = clickless(fad_val, 2047 - curve.at((2047 - main_layer_value) * 2) / 2);
                fad_val
            };
            let mut attenuated = if bipolar {
                attenuate_bipolar(val, att_layer_value)
            } else {
                ((val as u32 * att_layer_value as u32) / 4095) as u16
            };
            if inverted {
                attenuated = 4095 - attenuated;
            }
            out = slew_exp(out, attenuated, 3, 3);
            let out_val = out.value();
            jack.set_value(out_val);

            // On a CC offset change, zero the previous main CC and resend on the new one
            let cc_offset_step = storage.query(|s| s.cc_offset_step);
            if cc_offset_step != last_cc_offset_step {
                let old_cc = effective_midi_cc(midi_cc, last_cc_offset_step);
                midi.send_cc(old_cc, 0).await;
                last_cc_offset_step = cc_offset_step;
                last_midi = u32::MAX;
            }
            let active_cc = effective_midi_cc(midi_cc, cc_offset_step);

            let fader_midi_val = if !bipolar {
                attenuate(main_layer_value, att_layer_value)
            } else {
                attenuate_bipolar(main_layer_value, att_layer_value)
            };
            let midi_out = if muted {
                if bipolar {
                    2047
                } else {
                    0
                }
            } else {
                fader_midi_val
            };
            let midi_val = midi_gate(midi_out, nrpn) as u32;
            if last_midi != midi_val {
                midi.send_cc(active_cc, midi_out).await;
                last_midi = midi_val;
            }
            if last_i2c != midi_out {
                i2c.send_fader_value(0, midi_out, range);
                last_i2c = midi_out;
            }

            // CC switch: the cue CC follows the fader while cue is active, else 0
            if button_mode == MODE_CC_SWITCH {
                let button_out = if muted_glob.get() { fader_midi_val } else { 0 };
                let button_midi_val = midi_gate(button_out, false) as u32;
                if last_button_midi != button_midi_val {
                    midi_button.send_cc(button_cc, button_out).await;
                    last_button_midi = button_midi_val;
                }
            }

            // Update LEDs
            match latch_active_layer {
                LatchLayer::Main => {
                    if bipolar {
                        let led1 = split_unsigned_value(out_val);
                        leds.set(0, Led::Top, led_color, Brightness::Custom(led1[0]));
                        leds.set(0, Led::Bottom, led_color, Brightness::Custom(led1[1]));
                    } else {
                        leds.set(
                            0,
                            Led::Top,
                            led_color,
                            Brightness::Custom((attenuated as f32 / 16.) as u8),
                        );
                        leds.unset(0, Led::Bottom);
                    }
                }
                LatchLayer::Alt => {
                    if bipolar {
                        leds.set(
                            0,
                            Led::Top,
                            Color::Red,
                            Brightness::Custom((att_layer_value / 16) as u8),
                        );
                        leds.set(
                            0,
                            Led::Bottom,
                            Color::Red,
                            Brightness::Custom((att_layer_value / 16) as u8),
                        );
                    } else {
                        leds.set(
                            0,
                            Led::Top,
                            Color::Red,
                            Brightness::Custom((att_layer_value / 16) as u8),
                        );
                        leds.unset(0, Led::Bottom);
                    }
                }
                LatchLayer::Third => {}
            }

            // Button LED: CC offset indicator while Shift is held, mode state otherwise
            if latch_active_layer == LatchLayer::Alt {
                let (color, brightness) = offset_led_indicator(midi_cc, active_cc, led_color);
                leds.set(0, Led::Button, color, brightness);
            } else {
                let (lit, brightness) = match button_mode {
                    MODE_CC_MOMENTARY => (held.get(), Brightness::Mid),
                    MODE_INVERT_TOGGLE => (!inv_state.get(), Brightness::Mid),
                    MODE_INVERT_MOMENTARY => (!held.get(), Brightness::Mid),
                    // Dim while the cue CC is active
                    MODE_CC_SWITCH if muted_glob.get() => (true, Brightness::Low),
                    MODE_CC_SWITCH => (true, Brightness::Mid),
                    _ => (!muted_glob.get(), Brightness::Mid),
                };
                if lit {
                    leds.set(0, Led::Button, led_color, brightness);
                } else {
                    leds.unset(0, Led::Button);
                }
            }
        }
    };

    let button_handler = async {
        loop {
            buttons.wait_for_down(0).await;

            if buttons.is_shift_pressed() {
                // Shift + Button: cycle the main CC offset, skipping any position
                // where it would collide with the button / cue CC
                let current_step = storage.query(|s| s.cc_offset_step);
                let mut new_step = (current_step + 1) % 4;
                for _ in 0..3 {
                    if effective_midi_cc(midi_cc, new_step) != button_cc {
                        break;
                    }
                    new_step = (new_step + 1) % 4;
                }
                storage.modify_and_save(|s| s.cc_offset_step = new_step);
                buttons.wait_for_up(0).await;
                continue;
            }

            match button_mode {
                MODE_CC_MOMENTARY => {
                    held.set(true);
                    midi_button.send_cc(button_cc, 4095).await;
                    buttons.wait_for_up(0).await;
                    held.set(false);
                    midi_button.send_cc(button_cc, 0).await;
                }
                MODE_INVERT_MOMENTARY => {
                    // Default = CC 127 + LED Mid; press = CC 0 + LED off
                    held.set(true);
                    midi_button.send_cc(button_cc, 0).await;
                    buttons.wait_for_up(0).await;
                    held.set(false);
                    midi_button.send_cc(button_cc, 4095).await;
                }
                MODE_INVERT_TOGGLE => {
                    // Default = CC 0 + LED Mid; press = CC 127 + LED off
                    if on_release {
                        buttons.wait_for_up(0).await;
                    }
                    let active = !inv_state.get();
                    inv_state.set(active);
                    midi_button
                        .send_cc(button_cc, if active { 4095 } else { 0 })
                        .await;
                }
                _ => {
                    // Mute, CC toggle or CC switch: toggle on the configured edge.
                    // CC switch sends its CCs from the main loop.
                    if on_release {
                        buttons.wait_for_up(0).await;
                    }
                    let muted = storage.modify_and_save(|s| {
                        s.muted = !s.muted;
                        s.muted
                    });
                    muted_glob.set(muted);

                    if button_mode == MODE_CC_TOGGLE {
                        midi_button
                            .send_cc(button_cc, if muted { 0 } else { 4095 })
                            .await;
                    }
                }
            }
        }
    };

    let save_handler = async {
        loop {
            app.delay_secs(1).await;
            storage.save().await;
        }
    };

    let scene_handler = async {
        loop {
            match app.wait_for_scene_event().await {
                SceneEvent::LoadScene(scene) => {
                    storage.load_from_scene(scene).await;
                    if save_state {
                        let muted = storage.query(|s| s.muted);
                        muted_glob.set(muted);
                    } else {
                        storage.modify(|s| s.cc_offset_step = 0);
                    }
                }
                SceneEvent::SaveScene(scene) => storage.save_to_scene(scene).await,
            }
        }
    };

    join4(main_loop, button_handler, save_handler, scene_handler).await;
}
