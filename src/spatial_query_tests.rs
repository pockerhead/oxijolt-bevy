//! Crate-internal test of hull query shapes: an uncooked hull is cooked once, on the first query
//! that uses it, and later queries take the published shape.

use bevy::ecs::system::RunSystemOnce;
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;

use crate::components::{Collider, RigidBody, ShapeRef};
use crate::plugin::{JoltPlugin, JoltSettings};
use crate::spatial_query::{SpatialQuery, SpatialQueryFilter};

#[test]
fn an_uncooked_hull_query_shape_is_cooked_once() {
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(JoltSettings::default()).expect("valid settings"))
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(1));
    app.world_mut().spawn((
        RigidBody::Static,
        Collider::cuboid(Vec3::new(5.0, 0.5, 5.0)).expect("valid ground"),
        Transform::from_xyz(0.0, -0.5, 0.0),
    ));
    app.update();
    app.update();
    let points: Vec<Vec3> = [-1.0, 1.0]
        .into_iter()
        .flat_map(|x| [-1.0, 1.0].map(|y| (x, y)))
        .flat_map(|(x, y)| [-1.0, 1.0].map(|z| Vec3::new(x * 0.3, y * 0.2, z * 0.4)))
        .collect();
    let hull = Collider::convex_hull(points).expect("the cheap checks pass");
    let ShapeRef::Hull(source) = hull.shape_ref() else {
        panic!("GATE broken: a hull collider has a hull source");
    };
    assert!(!source.is_cooked(), "GATE broken: the hull starts uncooked");
    let cast = |hull: Collider| {
        move |query: SpatialQuery| {
            query.cast_shape(
                &hull,
                Vec3::Y,
                Quat::IDENTITY,
                Dir3::NEG_Y,
                5.0,
                SpatialQueryFilter::new(),
            )
        }
    };
    let first = app
        .world_mut()
        .run_system_once(cast(hull.clone()))
        .expect("SpatialQuery is available");
    assert_eq!(source.cook_executions(), 1, "the first query cooks");
    let second = app
        .world_mut()
        .run_system_once(cast(hull.clone()))
        .expect("SpatialQuery is available");
    assert_eq!(
        source.cook_executions(),
        1,
        "the second query cooks nothing"
    );
    assert_eq!(first, second);
    let hit = first.expect("valid cast").expect("the ground is hit");
    assert!((hit.distance - 0.8).abs() < 1e-3, "{hit:?}");
}
