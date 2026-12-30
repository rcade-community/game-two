//! Knob haptics: spring the spinner toward the angle the player should face.
//!
//! - Grounded: toward lining up with the ground under it, at tension 1.
//! - Else, in a gravity field: toward lining up with the field, at tension
//!   0.2. This is what turns the player in a field: the motor turns the
//!   knob, and the knob's angle is the player's angle.
//! - Else: no pull.
//!
//! Each is a plain spring: force = tension × (target − angle), capped at
//! what the motor can give.

use bevy::prelude::*;
use rcade_plugin_input_spinners::{AngleSpan, Curve, Curves, P1, P2};

use crate::{game::PlayerID, physics::Body};

const GROUND_TENSION: f64 = 1.0;
const FIELD_TENSION: f64 = 0.2;
/// Only resend when the target angle moves this many degrees.
const RESEND_DEG: f64 = 0.5;

#[derive(Clone, Copy, PartialEq, Debug)]
enum Pull {
    Ground,
    Field,
}

impl Pull {
    fn tension(self) -> f64 {
        match self {
            Pull::Ground => GROUND_TENSION,
            Pull::Field => FIELD_TENSION,
        }
    }
}

/// What was last sent to the knob, if anything.
#[derive(Component, Default)]
pub struct Haptics {
    sent: Option<(Pull, f64)>,
}

pub fn update_knob(mut players: Query<(&PlayerID, &Body, &mut Haptics)>) {
    for (id, body, mut haptics) in &mut players {
        let knob = match id {
            PlayerID::A => P1,
            PlayerID::B => P2,
        };
        if !knob.connected() {
            haptics.sent = None;
            continue;
        }

        let want = if let Some(normal) = body.ground_normal {
            Some((Pull::Ground, angle_facing(normal)))
        } else {
            body.field.map(|field| (Pull::Field, angle_facing(field)))
        };

        match (want, haptics.sent) {
            (Some((pull, angle)), Some((sent_pull, sent_angle)))
                if pull == sent_pull && wrapped(angle - sent_angle).abs() < RESEND_DEG => {}
            (Some((pull, angle)), _) => match spring_curves(angle, pull.tension()) {
                Ok(curves) => {
                    // The command is sent now; the Ack only reports back.
                    let _ = knob.set_curves(&curves);
                    haptics.sent = want;
                }
                Err(error) => warn!("knob curves: {error}"),
            },
            (None, Some(_)) => {
                let _ = knob.reset();
                haptics.sent = None;
            }
            (None, None) => {}
        }
    }
}

/// The body angle, in knob degrees, at which its gravity points along
/// `down` (a ground normal into the surface, or a field's pull).
/// Gravity at angle a is (sin a, −cos a).
fn angle_facing(down: Vec2) -> f64 {
    (down.x as f64).atan2(-down.y as f64).to_degrees()
}

/// `degrees` brought into −180..180.
fn wrapped(degrees: f64) -> f64 {
    (degrees + 180.0).rem_euclid(360.0) - 180.0
}

/// A flat target at `angle`, at a flat `tension`.
fn spring_curves(angle: f64, tension: f64) -> Result<Curves, rcade_plugin_input_spinners::Error> {
    // The same value across one turn, repeating, so the knob is pulled to
    // the nearest turn's `angle`. A plain number would be one absolute angle.
    let target = Curve::uniform_over(angle, AngleSpan::new(angle - 180.0, angle + 180.0))?;
    Ok(Curves::create().target(target).tension(tension))
}
