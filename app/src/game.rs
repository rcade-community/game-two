use bevy::prelude::*;
use parry2d::shape::{Ball, Cuboid, SharedShape};

use crate::{
    haptics::{self, Haptics},
    physics::{self, AirCollider, Body, Collider, GravityField, Pull, Surface},
};

pub const SCREEN_WIDTH: f32 = 336.0;
pub const SCREEN_HEIGHT: f32 = 262.0;

pub struct Game;

impl Plugin for Game {
    fn build(&self, app: &mut App) {
        app.insert_resource(Time::<Fixed>::from_hz(60.0))
            .add_systems(Startup, setup)
            .add_systems(FixedUpdate, (physics::step, haptics::update_knob).chain());
    }
}

#[derive(Component, Clone, Copy, PartialEq, Eq, Debug)]
pub enum PlayerID {
    A,
    B,
}

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<ColorMaterial>>,
) {
    // Camera at the origin: world (0, 0) is the middle of the screen.
    commands.spawn(Camera2d);

    let ground = materials.add(Color::srgb(0.35, 0.35, 0.45));

    // Circle in the middle.
    let radius = 40.0;
    commands.spawn((
        Mesh2d(meshes.add(Circle::new(radius))),
        MeshMaterial2d(ground.clone()),
        Transform::default(),
        Collider(SharedShape::new(Ball::new(radius))),
        Surface { bounce: 0.0 },
    ));

    // Walls around the edges, and two platforms near the floor.
    let t = 8.0;
    let (hw, hh) = (SCREEN_WIDTH / 2.0, SCREEN_HEIGHT / 2.0);
    let floor_top = -hh + t;
    // Thin, so the player (16px tall) fits under it.
    let platform = Vec2::new(70.0, 4.0);
    // Top 30px above the floor: within a full jump (~31px).
    let platform_y = floor_top + 30.0 - platform.y / 2.0;
    let solids = [
        (Vec2::new(0.0, hh - t / 2.0), Vec2::new(SCREEN_WIDTH, t)),
        (Vec2::new(0.0, -hh + t / 2.0), Vec2::new(SCREEN_WIDTH, t)),
        (Vec2::new(-hw + t / 2.0, 0.0), Vec2::new(t, SCREEN_HEIGHT)),
        (Vec2::new(hw - t / 2.0, 0.0), Vec2::new(t, SCREEN_HEIGHT)),
        (Vec2::new(-100.0, platform_y), platform),
        (Vec2::new(100.0, platform_y), platform),
    ];
    for (pos, size) in solids {
        commands.spawn((
            Mesh2d(meshes.add(Rectangle::from_size(size))),
            MeshMaterial2d(ground.clone()),
            Transform::from_translation(pos.extend(0.0)),
            Collider(SharedShape::new(Cuboid::new(size / 2.0))),
            Surface { bounce: 0.0 },
        ));
    }

    // Gravity fields. Translucent, behind everything.
    let field_color = materials.add(Color::srgba(0.4, 0.6, 1.0, 0.15));
    let mut field = |shape: SharedShape, mesh: Mesh, pos: Vec2, gravity: GravityField| {
        commands.spawn((
            Mesh2d(meshes.add(mesh)),
            MeshMaterial2d(field_color.clone()),
            Transform::from_translation(pos.extend(-1.0)),
            Collider(shape),
            gravity,
        ));
    };

    // Across the top of the arena, pulling up.
    let top = Vec2::new(SCREEN_WIDTH - 2.0 * t, 70.0);
    field(
        SharedShape::new(Cuboid::new(top / 2.0)),
        Rectangle::from_size(top).into(),
        Vec2::new(0.0, hh - t - top.y / 2.0),
        GravityField { pull: Pull::Fixed(Vec2::Y), strength: 450.0 },
    );

    // Around the circle: a ring 30px deep, pulling to its center.
    let reach = radius + 30.0;
    field(
        SharedShape::new(Ball::new(reach)),
        Circle::new(reach).into(),
        Vec2::ZERO,
        GravityField { pull: Pull::Toward(Vec2::ZERO), strength: 900.0 },
    );

    // Under each platform, pulling up into it, so you can walk on the
    // underside. Stops 2px above where a standing player's center is, so
    // walking under doesn't trigger it.
    let under_top = platform_y - platform.y / 2.0;
    let under = Vec2::new(platform.x, under_top - (floor_top + PLAYER_RADIUS + 2.0));
    for x in [-100.0, 100.0] {
        field(
            SharedShape::new(Cuboid::new(under / 2.0)),
            Rectangle::from_size(under).into(),
            Vec2::new(x, under_top - under.y / 2.0),
            GravityField { pull: Pull::Fixed(Vec2::Y), strength: 900.0 },
        );
    }

    // Player: drawn as a half capsule, round top and a flat bottom as wide as
    // the circle. That's its hitbox on the ground; in the air it's the circle.
    let outline = player_outline(PLAYER_RADIUS);
    commands.spawn((
        PlayerID::A,
        Body::default(),
        Haptics::default(),
        Mesh2d(meshes.add(ConvexPolygon::new(outline.clone()).expect("convex"))),
        MeshMaterial2d(materials.add(Color::srgb(0.4, 0.9, 0.7))),
        // On the floor between the platforms, clear of the fields.
        Transform::from_xyz(0.0, floor_top + PLAYER_RADIUS + 1.0, 1.0),
        Collider(SharedShape::convex_polyline(outline).expect("convex")),
        AirCollider(SharedShape::new(Ball::new(PLAYER_RADIUS))),
    ));
}

const PLAYER_RADIUS: f32 = 8.0;
/// Segments in the drawn round top.
const ARC_SEGMENTS: usize = 12;

/// Counter-clockwise: bottom-right corner, the top semicircle from right to
/// left, bottom-left corner. Centered on the circle's center.
fn player_outline(r: f32) -> Vec<Vec2> {
    let arc = (0..=ARC_SEGMENTS)
        .map(|i| Vec2::from_angle(std::f32::consts::PI * i as f32 / ARC_SEGMENTS as f32) * r);
    std::iter::once(Vec2::new(r, -r))
        .chain(arc)
        .chain(std::iter::once(Vec2::new(-r, -r)))
        .collect()
}
