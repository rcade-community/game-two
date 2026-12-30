use std::f32::consts::{PI, TAU};

use bevy::prelude::*;
use parry2d::{
    math::Pose,
    query::{self, ShapeCastOptions},
    shape::{Shape, SharedShape},
};

use crate::{
    game::PlayerID,
    rcade::{Controller, PlayerController},
};

const GRAVITY: f32 = 900.0;
/// Top walking speed.
const MAX_RUN: f32 = 150.0;
/// How fast walking speed changes toward the stick's target.
const RUN_ACCEL: f32 = 2250.0;
/// How fast speed above `MAX_RUN` bleeds off while still holding that way.
const RUN_REDUCE: f32 = 400.0;
/// Air control as a fraction of ground control.
const AIR_MULT: f32 = 0.65;
/// How fast sideways speed bleeds off with the stick released, on the ground.
const GROUND_FRICTION: f32 = 2250.0;
/// The same, in the air.
const AIR_FRICTION: f32 = 1000.0;
/// Below this impact speed, contacts don't bounce (stops resting jitter).
const BOUNCE_THRESHOLD: f32 = 20.0;
/// Gap kept between the body and surfaces. Contacts within it still count.
const SKIN: f32 = 0.01;
/// Max hits handled per tick (e.g. floor, then wall, then done).
const MAX_SLIDES: usize = 4;
/// A hit counts as ground if its normal is within ~45° of gravity.
const GROUND_COS: f32 = std::f32::consts::FRAC_1_SQRT_2; // cos 45°
/// A surface this close counts as ground, so a sub-pixel gap or a single
/// missed contact while walking doesn't drop `grounded`.
const GROUND_DIST: f32 = 1.0;
/// Normal top speed of `fall` (everything but walking), in any direction.
const MAX_SPEED: f32 = 900.0;
/// Up speed held during a jump.
const JUMP_SPEED: f32 = 200.0;
/// Max ticks a jump keeps setting up speed while held.
const JUMP_FRAMES: u8 = 4;

#[derive(Component, Clone)]
pub struct Collider(pub SharedShape);

/// A body's hitbox while ungrounded. Its `Collider` is used on the ground,
/// and always for ground detection. A circle here means turning in the air
/// can't swing a corner into a surface.
#[derive(Component, Clone)]
pub struct AirCollider(pub SharedShape);

/// Material of a static surface.
#[derive(Component, Clone, Copy)]
pub struct Surface {
    pub bounce: f32,
}

/// Which way a field pulls. World space: rotating or moving the field's
/// entity doesn't change it.
#[derive(Clone, Copy)]
pub enum Pull {
    /// The same direction everywhere (a unit vector).
    Fixed(Vec2),
    /// Toward a point, like a planet's center.
    Toward(Vec2),
}

/// A region that adds a pull to bodies whose center is inside it, at a
/// constant strength. Bodies pass through it: it has no `Surface`.
#[derive(Component, Clone, Copy)]
pub struct GravityField {
    pub pull: Pull,
    /// Acceleration in px/s², the same units as `GRAVITY`.
    pub strength: f32,
}

impl GravityField {
    /// The pull on something at `point`.
    pub fn pull_at(&self, point: Vec2) -> Vec2 {
        let direction = match self.pull {
            Pull::Fixed(direction) => direction,
            Pull::Toward(center) => (center - point).normalize_or_zero(),
        };
        direction * self.strength
    }
}

/// A dynamic body. Its angle is driven by the spinner, and gravity
/// always points toward the body's local "down".
#[derive(Component, Default)]
pub struct Body {
    /// Walking speed along the body's `right`. Only `run()` speeds it up
    /// or slows it down, so friction acts on walking and nothing else.
    pub walk: f32,
    /// Everything that isn't walking: gravity, fields, jumps. Friction
    /// never touches it in the air.
    pub fall: Vec2,
    pub angle: f32,
    /// Hit the ground (relative to its own gravity) during the last step.
    pub grounded: bool,
    /// The ground's normal under the body's center (along its gravity),
    /// pointing into the surface. Only set while grounded.
    pub ground_normal: Option<Vec2>,
    pub jump: Jump,
    /// The pull of the field the body's center is in this tick, if any.
    pub field: Option<Vec2>,
}

impl Body {
    /// The angle the body acts and is drawn at: the ground's while grounded,
    /// so it's flush with the floor, else the spinner's. `set_ground` only
    /// keeps ground within 45° of the spinner's angle, so this releases on
    /// exactly the tick `grounded` does. `ground_normal` is last tick's, so
    /// this is stable all tick.
    pub fn effective_angle(&self) -> f32 {
        let Some(n) = self.ground_normal else {
            return self.angle;
        };
        let ground = n.x.atan2(-n.y);
        // Shortest signed difference, -π..π, to stay on the spinner's turn.
        self.angle + (ground - self.angle + PI).rem_euclid(TAU) - PI
    }

    fn right(&self) -> Vec2 {
        Vec2::from_angle(self.effective_angle())
    }

    /// The total velocity: walking along `right`, plus everything else.
    pub fn velocity(&self) -> Vec2 {
        self.fall + self.right() * self.walk
    }

    /// Set the total velocity after a collision. Walking can only lose
    /// speed to a collision (never gain it or flip direction); the rest
    /// goes to `fall`.
    fn set_velocity(&mut self, velocity: Vec2) {
        let right = self.right();
        let along = velocity.dot(right);
        self.walk = if self.walk >= 0.0 { along.clamp(0.0, self.walk) } else { along.clamp(self.walk, 0.0) };
        self.fall = velocity - right * self.walk;
    }
}

/// A variable-height jump: while up is held, the up speed is set to
/// `JUMP_SPEED` for up to `JUMP_FRAMES` ticks. Releasing ends it early.
#[derive(Default, Clone, Copy)]
pub struct Jump {
    frames_left: u8,
}

impl Jump {
    /// Still pushing upward.
    pub fn active(&self) -> bool {
        self.frames_left > 0
    }

    /// Ticks of push left.
    pub fn frames_left(&self) -> u8 {
        self.frames_left
    }

    /// End the jump early (e.g. bonked a ceiling).
    pub fn cancel(&mut self) {
        self.frames_left = 0;
    }

    /// Run once per tick, before gravity.
    pub fn update(&mut self, held: bool, grounded: bool, velocity: &mut Vec2, up: Vec2) {
        if !held {
            self.frames_left = 0;
            return;
        }
        if grounded && !self.active() {
            self.frames_left = JUMP_FRAMES;
        }
        if self.active() {
            Self::apply(velocity, up);
            self.frames_left -= 1;
        }
    }

    fn apply(velocity: &mut Vec2, up: Vec2) {
        let v_up = velocity.dot(up);
        *velocity += up * (JUMP_SPEED - v_up);
    }
}

fn pose(t: &Transform) -> Pose {
    Pose::new(t.translation.truncate(), t.rotation.to_euler(EulerRot::ZYX).0)
}

type Surfaces<'w, 's> = Query<'w, 's, (&'static Transform, &'static Collider, &'static Surface), Without<Body>>;
type Fields<'w, 's> = Query<'w, 's, (&'static Transform, &'static Collider, &'static GravityField), Without<Body>>;

/// A body's local axes in world space, from its angle.
#[derive(Clone, Copy)]
struct Axes {
    right: Vec2,
    up: Vec2,
    down: Vec2,
}

impl Axes {
    fn from_angle(angle: f32) -> Self {
        let right = Vec2::from_angle(angle);
        let up = right.perp();
        Self { right, up, down: -up }
    }
}

/// The first surface a cast hits.
struct Hit {
    /// Seconds of the remaining motion until contact.
    toi: f32,
    /// Normal pointing from the body into the surface.
    normal: Vec2,
    surface: Surface,
}

pub fn step(
    time: Res<Time>,
    controller: Res<Controller>,
    mut bodies: Query<(&PlayerID, &mut Body, &mut Transform, &Collider, &AirCollider)>,
    surfaces: Surfaces,
    fields: Fields,
) {
    let dt = time.delta_secs();

    for (id, mut body, mut transform, collider, air) in &mut bodies {
        let body = &mut *body;
        let transform = &mut *transform;
        let flat = collider.0.as_ref();
        // Last tick's `grounded`, like everything else this tick.
        let shape = if body.grounded { flat } else { air.0.as_ref() };
        let control = controller.get(*id);

        let axes = set_angle(body, transform, control);
        apply_controls(body, &axes, control, dt);
        apply_gravity(body, transform, &axes, control, &fields, dt);
        ground_grip(body, &axes, dt);
        depenetrate(transform, shape, &surfaces);
        move_and_collide(body, transform, shape, &axes, &surfaces, dt);
        set_ground(body, transform, flat, &surfaces);
    }
}

/// The spinner sets the body's angle; the body acts and is drawn at its
/// effective angle.
fn set_angle(body: &mut Body, transform: &mut Transform, control: &PlayerController) -> Axes {
    body.angle = control.spinner.angle;
    let angle = body.effective_angle();
    transform.rotation = Quat::from_rotation_z(angle);
    Axes::from_angle(angle)
}

/// Run along `right`, jump along `up`. Reads last tick's `grounded`.
fn apply_controls(body: &mut Body, axes: &Axes, control: &PlayerController, dt: f32) {
    body.walk = run(body.walk, control.stick.x, body.grounded, dt);
    body.jump.update(control.up.pressed, body.grounded, &mut body.fall, axes.up);
}

/// Own gravity along the body's down, plus the pull of the field its
/// center is in, if any. Then cap the speed. The field
/// doesn't turn the body here: the knob does that (see haptics), so the
/// angle stays the knob's.
fn apply_gravity(
    body: &mut Body,
    transform: &Transform,
    axes: &Axes,
    control: &PlayerController,
    fields: &Fields,
    dt: f32,
) {
    body.field = field_at(transform.translation.truncate(), fields);
    body.fall += (axes.down * GRAVITY + body.field.unwrap_or(Vec2::ZERO)) * dt;

    // Cap its speed in any direction, keeping its direction.
    body.fall = body.fall.clamp_length_max(max_speed(control));
}

/// On the ground, your feet also stop sideways speed that isn't walking:
/// leftovers from a slope, a field, or standing slightly tilted, which
/// would otherwise slide you along the floor forever. Never in the air, so
/// a field's pull builds up freely there.
fn ground_grip(body: &mut Body, axes: &Axes, dt: f32) {
    if !body.grounded {
        return;
    }
    let side = body.fall.dot(axes.right);
    body.fall += axes.right * (approach(side, 0.0, GROUND_FRICTION * dt) - side);
}

/// Rotating can swing the body into a surface, and a cast can't fix
/// overlap caused by rotation, so push out of any of that first.
fn depenetrate(transform: &mut Transform, shape: &dyn Shape, surfaces: &Surfaces) {
    for (surface_transform, surface_collider, _) in surfaces {
        if let Ok(Some(contact)) = query::contact(
            &pose(transform),
            shape,
            &pose(surface_transform),
            surface_collider.0.as_ref(),
            0.0,
        ) && contact.dist < 0.0
        {
            // normal1 points from the body into the surface.
            transform.translation += (contact.normal1 * (contact.dist - SKIN)).extend(0.0);
        }
    }
}

/// Move through the tick: find the next hit, move up to it, resolve it,
/// and keep going with what's left of the tick and the new velocity.
fn move_and_collide(
    body: &mut Body,
    transform: &mut Transform,
    shape: &dyn Shape,
    axes: &Axes,
    surfaces: &Surfaces,
    dt: f32,
) {
    let mut remaining = dt;
    for _ in 0..MAX_SLIDES {
        let Some(hit) = first_hit(transform, shape, body.velocity(), remaining, surfaces) else {
            advance(transform, body.velocity(), remaining);
            break;
        };
        advance(transform, body.velocity(), hit.toi);
        remaining -= hit.toi;
        resolve(body, axes, &hit);
    }
}

/// The earliest surface the body hits moving at `velocity` for `remaining`
/// seconds, ignoring surfaces it's sliding along or leaving.
fn first_hit(
    transform: &Transform,
    shape: &dyn Shape,
    velocity: Vec2,
    remaining: f32,
    surfaces: &Surfaces,
) -> Option<Hit> {
    let body_pose = pose(transform);
    let options = ShapeCastOptions {
        max_time_of_impact: remaining,
        target_distance: SKIN,
        stop_at_penetration: false,
        compute_impact_geometry_on_penetration: true,
    };

    let mut first: Option<Hit> = None;
    for (surface_transform, surface_collider, surface) in surfaces {
        // Pass the motion as the surface moving at -velocity, not the body
        // moving at +velocity: parry 0.26's cast_shapes forgets to rotate
        // vel1 into the body's frame (fixed in later versions), so a rotated
        // body would cast in the wrong direction.
        let Ok(Some(cast)) = query::cast_shapes(
            &body_pose,
            Vec2::ZERO,
            shape,
            &pose(surface_transform),
            -velocity,
            surface_collider.0.as_ref(),
            options,
        ) else {
            continue;
        };
        // normal1 is in the body's local space; rotate it to world.
        let normal = body_pose.rotation * cast.normal1;
        if velocity.dot(normal) <= 1e-4 {
            continue;
        }
        if first.as_ref().is_none_or(|hit| cast.time_of_impact < hit.toi) {
            first = Some(Hit { toi: cast.time_of_impact, normal, surface: *surface });
        }
    }
    first
}

fn advance(transform: &mut Transform, velocity: Vec2, seconds: f32) {
    transform.translation += (velocity * seconds).extend(0.0);
}

/// React to a hit: a ceiling ends the jump, and the velocity into the
/// surface goes.
fn resolve(body: &mut Body, axes: &Axes, hit: &Hit) {
    if hit.normal.dot(axes.up) > GROUND_COS {
        // Ceiling: stop pushing up, or the jump pins us to it.
        body.jump.cancel();
    }
    let mut velocity = body.velocity();
    respond(&mut velocity, hit.normal, hit.surface);
    body.set_velocity(velocity);
}

/// What the body stands on, for next tick: the closest surface within
/// `GROUND_DIST` whose normal is within 45° of the spinner's down. It uses
/// the circle's own contact and the spinner's angle, never the effective
/// angle, so the result can't feed back into the angle it decides.
fn set_ground(body: &mut Body, transform: &Transform, shape: &dyn Shape, surfaces: &Surfaces) {
    let down = -Vec2::from_angle(body.angle).perp();
    let body_pose = pose(transform);
    body.ground_normal = surfaces
        .iter()
        .filter_map(|(surface_transform, surface_collider, _)| {
            query::contact(&body_pose, shape, &pose(surface_transform), surface_collider.0.as_ref(), GROUND_DIST)
                .ok()
                .flatten()
        })
        // normal1 points from the body into the surface.
        .filter(|contact| contact.normal1.dot(down) > GROUND_COS)
        .min_by(|a, b| a.dist.total_cmp(&b.dist))
        .map(|contact| contact.normal1);
    body.grounded = body.ground_normal.is_some();
}

/// The pull of the field containing `point`. Where fields overlap, the
/// strongest wins.
fn field_at(point: Vec2, fields: &Fields) -> Option<Vec2> {
    fields
        .iter()
        .filter(|(transform, collider, _)| collider.0.contains_point(&pose(transform), point))
        .map(|(_, _, field)| field.pull_at(point))
        .max_by(|a, b| a.length_squared().total_cmp(&b.length_squared()))
}

/// Celeste-style running: move the sideways speed toward `stick * MAX_RUN`
/// at a fixed rate. With the stick released it bleeds off at the friction
/// rate instead. Speed above `MAX_RUN` (e.g. from a launch) bleeds off
/// slower if you keep holding that direction.
fn run(walk: f32, stick: f32, grounded: bool, dt: f32) -> f32 {
    let target = stick * MAX_RUN;
    let rate = if stick == 0.0 {
        if grounded { GROUND_FRICTION } else { AIR_FRICTION }
    } else {
        let mult = if grounded { 1.0 } else { AIR_MULT };
        let rate = if walk.abs() > MAX_RUN && walk.signum() == stick {
            RUN_REDUCE
        } else {
            RUN_ACCEL
        };
        rate * mult
    };
    approach(walk, target, rate * dt)
}

/// Move `value` toward `target` by at most `step`.
fn approach(value: f32, target: f32, step: f32) -> f32 {
    if value < target {
        (value + step).min(target)
    } else {
        (value - step).max(target)
    }
}

/// The top speed of `fall` right now. Ground-pound will raise this.
fn max_speed(control: &PlayerController) -> f32 {
    let _ = control;
    MAX_SPEED
}

/// Remove (or bounce) the velocity going into a surface whose normal `n`
/// points from the body into it. Speed along the surface is untouched.
fn respond(velocity: &mut Vec2, n: Vec2, surface: Surface) {
    let vn = velocity.dot(n);
    if vn <= 0.0 {
        return;
    }

    let bounce = if vn > BOUNCE_THRESHOLD { surface.bounce } else { 0.0 };
    *velocity -= n * vn * (1.0 + bounce);
}
