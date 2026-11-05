//! The property components of a body resolved against its motion type, and the per-body cache of
//! the values Jolt accepted.

use bevy::ecs::component::Component;
use bevy::ecs::lifecycle::Remove;
use bevy::ecs::observer::On;
use bevy::ecs::query::{Has, QueryData, With};
use bevy::ecs::system::{Query, ResMut};
use oxijolt::{BodyError, BodySettings, MotionQuality, ObjectLayer};

use crate::components::RigidBody;
use crate::ownership::BodyHandle;
use crate::properties::{
    Ccd, CollisionGroup, CollisionLayer, Damping, Friction, GravityScale, Mass, Restitution, Sensor,
};
use crate::systems::sync_candidates::SyncRecheck;

/// Observer: a body entity that loses the property component `T` is rechecked by
/// `sync_properties`, which applies the default. A removal leaves no change tick to find it by.
pub(crate) fn property_removed<T: Component>(
    on: On<Remove<T>>,
    bodies: Query<(), With<BodyHandle>>,
    mut recheck: ResMut<SyncRecheck>,
) {
    if bodies.contains(on.entity) {
        recheck.properties.insert(on.entity);
    }
}

/// The property components of one entity, each optional.
#[derive(QueryData)]
pub(crate) struct PropertyQuery {
    friction: Option<&'static Friction>,
    restitution: Option<&'static Restitution>,
    layer: Option<&'static CollisionLayer>,
    gravity: Option<&'static GravityScale>,
    sensor: Has<Sensor>,
    ccd: Has<Ccd>,
    damping: Option<&'static Damping>,
    group: Option<&'static CollisionGroup>,
    mass: Option<&'static Mass>,
}

impl PropertyQueryItem<'_, '_> {
    /// The properties a body of motion type `motion` gets from these components: absent ones take
    /// oxijolt's defaults, and a static body ignores the motion-only fields (gravity scale,
    /// damping, CCD, mass), which resolve to their defaults whatever the components hold.
    pub(crate) fn resolve(&self, motion: RigidBody) -> ResolvedProperties {
        let layer = self.layer.map_or(
            match motion {
                RigidBody::Static => ObjectLayer::NON_MOVING,
                RigidBody::Dynamic | RigidBody::Kinematic => ObjectLayer::MOVING,
            },
            |layer| layer.0,
        );
        let common = ResolvedProperties {
            friction: self.friction.copied().unwrap_or_default().0.to_bits(),
            restitution: self.restitution.copied().unwrap_or_default().0.to_bits(),
            layer,
            group: self.group.map(|group| group.0.clone()),
            sensor: self.sensor,
            ..ResolvedProperties::motion_defaults()
        };
        match motion {
            RigidBody::Static => common,
            RigidBody::Dynamic | RigidBody::Kinematic => {
                let damping = self.damping.copied().unwrap_or_default();
                ResolvedProperties {
                    gravity: self.gravity.copied().unwrap_or_default().0.to_bits(),
                    linear_damping: damping.linear.to_bits(),
                    angular_damping: damping.angular.to_bits(),
                    ccd: self.ccd,
                    mass: self.mass.map(|mass| mass.0.to_bits()),
                    ..common
                }
            }
        }
    }
}

/// The resolved properties of a body. Floats are kept as bits, so an unchanged NaN compares equal
/// to itself and a change of any bit is a change.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct ResolvedProperties {
    pub(crate) friction: u32,
    pub(crate) restitution: u32,
    pub(crate) layer: ObjectLayer,
    pub(crate) group: Option<oxijolt::CollisionGroup>,
    pub(crate) sensor: bool,
    pub(crate) gravity: u32,
    pub(crate) linear_damping: u32,
    pub(crate) angular_damping: u32,
    pub(crate) ccd: bool,
    /// `None`: the shape's own mass.
    pub(crate) mass: Option<u32>,
}

impl ResolvedProperties {
    /// oxijolt's defaults for every field; the common fields are overwritten by `resolve`.
    fn motion_defaults() -> Self {
        let damping = Damping::default();
        Self {
            friction: Friction::default().0.to_bits(),
            restitution: Restitution::default().0.to_bits(),
            layer: ObjectLayer::MOVING,
            group: None,
            sensor: false,
            gravity: GravityScale::default().0.to_bits(),
            linear_damping: damping.linear.to_bits(),
            angular_damping: damping.angular.to_bits(),
            ccd: false,
            mass: None,
        }
    }

    /// The motion quality the `ccd` flag stands for.
    pub(crate) fn motion_quality(&self) -> MotionQuality {
        if self.ccd {
            MotionQuality::LinearCast
        } else {
            MotionQuality::Discrete
        }
    }

    /// `settings` with these properties. The motion-only fields are passed only for a body that
    /// is not static.
    pub(crate) fn apply(&self, settings: BodySettings, motion: RigidBody) -> BodySettings {
        let settings = settings
            .friction(f32::from_bits(self.friction))
            .restitution(f32::from_bits(self.restitution))
            .object_layer(self.layer)
            .sensor(self.sensor);
        let settings = match &self.group {
            Some(group) => settings.collision_group(group.clone()),
            None => settings,
        };
        match motion {
            RigidBody::Static => settings,
            RigidBody::Dynamic | RigidBody::Kinematic => {
                let settings = settings
                    .gravity_factor(f32::from_bits(self.gravity))
                    .linear_damping(f32::from_bits(self.linear_damping))
                    .angular_damping(f32::from_bits(self.angular_damping))
                    .motion_quality(self.motion_quality());
                match self.mass {
                    Some(mass) => settings.mass(f32::from_bits(mass)),
                    None => settings,
                }
            }
        }
    }
}

/// The property values Jolt holds for one live body and the requests it refused.
#[derive(Debug)]
pub(crate) struct PropertyCache {
    /// What Jolt holds: the creation values, then every value a setter accepted.
    pub(crate) accepted: ResolvedProperties,
    /// The last refused request of each field; `None` after an accepted one.
    pub(crate) rejected: PropertyRejections,
}

impl PropertyCache {
    /// The cache of a body created with `properties`.
    pub(crate) fn created(properties: &ResolvedProperties) -> Self {
        Self {
            accepted: properties.clone(),
            rejected: PropertyRejections::default(),
        }
    }
}

/// The last refused request of each property field, so a refusal is reported (and, except for the
/// mass, tried) once per request.
#[derive(Debug, Default)]
pub(crate) struct PropertyRejections {
    pub(crate) friction: Option<u32>,
    pub(crate) restitution: Option<u32>,
    pub(crate) layer: Option<ObjectLayer>,
    pub(crate) group: Option<Option<oxijolt::CollisionGroup>>,
    pub(crate) gravity: Option<u32>,
    pub(crate) linear_damping: Option<u32>,
    pub(crate) angular_damping: Option<u32>,
    /// `(desired sensor, desired ccd)`: a change of the CCD request rearms the sensor request.
    pub(crate) sensor: Option<(bool, bool)>,
    /// `(desired ccd, desired sensor)`: a change of the sensor request rearms the CCD request.
    pub(crate) ccd: Option<(bool, bool)>,
    /// The refused mass request with its error; the mass is tried again on every tick, and
    /// reported again only for another request or another error.
    pub(crate) mass: Option<(Option<u32>, BodyError)>,
}
