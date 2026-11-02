//! The joint half of a law-4 tick digest: every live labelled joint's raw id, kind, native enabled
//! flag and impulse readout bits, with a fixed field count per kind, and its strict text codec.

use oxijolt::{
    AnyConstraintId, ConstraintType, DistanceConstraint, FixedConstraint, GearConstraint,
    HingeConstraint, PointConstraint, PulleyConstraint, RackAndPinionConstraint, SixDofConstraint,
    SliderConstraint,
};
use oxijolt_bevy::{JointImpulse, JoltWorld};

/// The physics state of one live joint after a tick: its raw constraint id, its kind code, the
/// native enabled flag and the `f32` bits of every impulse field in declaration order. Never an
/// `Entity`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct JointDigest {
    pub raw: u32,
    pub kind: u8,
    pub enabled: bool,
    pub impulses: Vec<u32>,
}

/// Kind codes, in the order of [`ARITY`].
pub const FIXED: u8 = 0;
pub const POINT: u8 = 1;
pub const DISTANCE: u8 = 2;
pub const HINGE: u8 = 3;
pub const SLIDER: u8 = 4;
pub const SIX_DOF: u8 = 5;
pub const GEAR: u8 = 6;
pub const RACK_AND_PINION: u8 = 7;
pub const PULLEY: u8 = 8;

/// The impulse field count of each kind code.
pub const ARITY: [usize; 9] = [6, 3, 1, 7, 7, 12, 1, 1, 1];

/// The kind code of a constraint type, `None` for a kind the plugin does not create.
pub fn kind_code(kind: ConstraintType) -> Option<u8> {
    Some(match kind {
        ConstraintType::Fixed => FIXED,
        ConstraintType::Point => POINT,
        ConstraintType::Distance => DISTANCE,
        ConstraintType::Hinge => HINGE,
        ConstraintType::Slider => SLIDER,
        ConstraintType::SixDof => SIX_DOF,
        ConstraintType::Gear => GEAR,
        ConstraintType::RackAndPinion => RACK_AND_PINION,
        ConstraintType::Pulley => PULLEY,
        _ => return None,
    })
}

/// The readout fields of `impulse` as `f32` bits, in declaration order.
pub fn impulse_bits(impulse: &JointImpulse) -> Vec<u32> {
    let v = |v: bevy::math::Vec3| v.to_array().to_vec();
    let values: Vec<f32> = match *impulse {
        JointImpulse::Fixed { position, rotation } => [v(position), v(rotation)].concat(),
        JointImpulse::Point { position } => v(position),
        JointImpulse::Distance { position } => vec![position],
        JointImpulse::Hinge {
            position,
            rotation,
            motor,
            rotation_limits,
        } => [v(position), rotation.to_vec(), vec![motor, rotation_limits]].concat(),
        JointImpulse::Slider {
            position,
            motor,
            position_limits,
            rotation,
        } => [position.to_vec(), vec![motor, position_limits], v(rotation)].concat(),
        JointImpulse::SixDof {
            position,
            rotation,
            motor_translation,
            motor_rotation,
        } => [
            v(position),
            v(rotation),
            v(motor_translation),
            v(motor_rotation),
        ]
        .concat(),
        JointImpulse::Gear { lambda } | JointImpulse::RackAndPinion { lambda } => vec![lambda],
        JointImpulse::Pulley { position } => vec![position],
        _ => Vec::new(),
    };
    values.into_iter().map(f32::to_bits).collect()
}

/// The native enabled flag of `id`, read through the `JoltWorld` hatch.
pub fn native_enabled(world: &JoltWorld, id: AnyConstraintId) -> Option<bool> {
    fn read<K: oxijolt::ConstraintKind>(world: &JoltWorld, id: AnyConstraintId) -> Option<bool> {
        Some(world.constraint(id.downcast::<K>()?).ok()?.is_enabled())
    }
    match id.kind() {
        ConstraintType::Fixed => read::<FixedConstraint>(world, id),
        ConstraintType::Point => read::<PointConstraint>(world, id),
        ConstraintType::Distance => read::<DistanceConstraint>(world, id),
        ConstraintType::Hinge => read::<HingeConstraint>(world, id),
        ConstraintType::Slider => read::<SliderConstraint>(world, id),
        ConstraintType::SixDof => read::<SixDofConstraint>(world, id),
        ConstraintType::Gear => read::<GearConstraint>(world, id),
        ConstraintType::RackAndPinion => read::<RackAndPinionConstraint>(world, id),
        ConstraintType::Pulley => read::<PulleyConstraint>(world, id),
        _ => None,
    }
}

/// Appends the record of `joint`: `joint <raw> <kind> <enabled> <n> <bits>...`.
pub fn encode(out: &mut String, joint: &JointDigest) {
    use std::fmt::Write as _;
    let _ = write!(
        out,
        "joint {:08x} {} {} {}",
        joint.raw,
        joint.kind,
        u8::from(joint.enabled),
        joint.impulses.len()
    );
    for bits in &joint.impulses {
        let _ = write!(out, " {bits:08x}");
    }
    out.push('\n');
}

/// Parses one joint record strictly: a known kind, its exact field count, a 0/1 flag and
/// 8-digit lowercase hex words.
pub fn parse(f: &[&str]) -> Result<JointDigest, String> {
    if f.len() < 5 || f[0] != "joint" {
        return Err(format!("bad joint record {:?}", f.first()));
    }
    let raw = super::codec::hex(f[1], 8)? as u32;
    let kind =
        u8::try_from(super::codec::decimal(f[2])?).map_err(|err| format!("joint kind: {err}"))?;
    let arity = *ARITY
        .get(usize::from(kind))
        .ok_or_else(|| format!("unknown joint kind {kind}"))?;
    let enabled = match f[3] {
        "0" => false,
        "1" => true,
        other => return Err(format!("joint enabled flag {other:?}")),
    };
    let n = usize::try_from(super::codec::decimal(f[4])?).map_err(|err| err.to_string())?;
    if n != arity {
        return Err(format!(
            "joint kind {kind} has {arity} fields, the record says {n}"
        ));
    }
    if f.len() - 5 != n {
        return Err(format!(
            "{} joint words where the count says {n}",
            f.len() - 5
        ));
    }
    let impulses = f[5..]
        .iter()
        .map(|w| super::codec::hex(w, 8).map(|v| v as u32))
        .collect::<Result<Vec<_>, _>>()?;
    Ok(JointDigest {
        raw,
        kind,
        enabled,
        impulses,
    })
}

/// The first difference between two ascending joint lists of one tick.
pub fn divergence(step: u64, a: &[JointDigest], b: &[JointDigest]) -> Option<String> {
    let raws = |joints: &[JointDigest]| joints.iter().map(|j| j.raw).collect::<Vec<_>>();
    if raws(a) != raws(b) {
        return Some(format!(
            "tick {step}: joint population {:08x?} vs {:08x?}",
            raws(a),
            raws(b)
        ));
    }
    for (x, y) in a.iter().zip(b) {
        let field = if x.kind != y.kind {
            format!("kind {} vs {}", x.kind, y.kind)
        } else if x.enabled != y.enabled {
            format!("enabled {} vs {}", x.enabled, y.enabled)
        } else if x.impulses != y.impulses {
            format!("impulses {:08x?} vs {:08x?}", x.impulses, y.impulses)
        } else {
            continue;
        };
        return Some(format!("tick {step}: joint {:08x} {field}", x.raw));
    }
    None
}
