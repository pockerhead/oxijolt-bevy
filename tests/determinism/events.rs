//! The canonical event stream of law 4: every raw batch ([`StepEvents`]), every collision
//! message and every [`JointBroken`] of a tick, encoded as tagged words. Floats are their bits (`Real` through
//! [`real_bits`]), never `Debug` text; no `Entity` bits and no `user_data` enter a word.

use oxijolt::{ActivationEvent, CollisionEstimate, ContactEvent, ContactSettings, SubShapeIdPair};
use oxijolt_bevy::{
    CollisionEnd, CollisionSide, CollisionStart, ImpactEstimate, JointBroken, StepEvents,
};

use super::record::real_bits;

/// Header of one raw batch: `step, maintenance, contacts, activations, soft_body_validations,
/// soft_body_contacts, rejected_contact_settings` (the last five are list lengths).
pub const BATCH: u8 = 1;
/// A raw `ContactEvent::Added`.
pub const ADDED: u8 = 2;
/// A raw `ContactEvent::Persisted`.
pub const PERSISTED: u8 = 3;
/// A raw `ContactEvent::Removed`: the key only.
pub const REMOVED: u8 = 4;
/// A raw activation: `kind (0 Activated, 1 Deactivated), raw body id`.
pub const ACTIVATION: u8 = 5;
/// A `CollisionStart` message.
pub const START: u8 = 6;
/// A `CollisionEnd` message: `key, step, side1, side2` (0 Live, 1 Removed), collider labels.
pub const END: u8 = 7;
/// A `JointBroken` message: `joint raw, body1 raw, body2 raw, force bits, torque bits, step`.
pub const BROKEN: u8 = 8;

/// `CollisionStart` impact tags.
pub const ESTIMATED: u64 = 0;
pub const SENSOR: u64 = 1;
pub const NO_POINTS: u64 = 2;
pub const NOT_RECORDED: u64 = 3;

/// One entry of the canonical event stream.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct EventDigest {
    pub tag: u8,
    pub words: Vec<u64>,
}

fn f(v: f32) -> u64 {
    u64::from(v.to_bits())
}

fn v3(out: &mut Vec<u64>, v: oxijolt::Vec3) {
    out.extend([v.x, v.y, v.z].map(f));
}

fn key(out: &mut Vec<u64>, pair: &SubShapeIdPair) {
    out.extend(
        [
            pair.body1.to_raw(),
            pair.sub_shape1.to_raw(),
            pair.body2.to_raw(),
            pair.sub_shape2.to_raw(),
        ]
        .map(u64::from),
    );
}

fn estimate(out: &mut Vec<u64>, e: &CollisionEstimate) {
    for v in [
        e.linear_velocity1,
        e.angular_velocity1,
        e.linear_velocity2,
        e.angular_velocity2,
    ] {
        v3(out, v);
    }
    out.push(e.contact_impulses.len() as u64);
    out.extend(e.contact_impulses.iter().copied().map(f));
    v3(out, e.tangent1);
    v3(out, e.tangent2);
    out.extend(
        [
            e.friction_impulse1,
            e.friction_impulse2,
            e.angular_friction_impulse,
        ]
        .map(f),
    );
}

fn manifold_and_settings(
    out: &mut Vec<u64>,
    manifold: &oxijolt::ContactManifold,
    settings: &ContactSettings,
) {
    key(out, &manifold.pair);
    v3(out, manifold.normal);
    out.push(f(manifold.penetration_depth));
    out.push(manifold.points.len() as u64);
    for point in &manifold.points {
        for p in [point.point_on1, point.point_on2] {
            out.extend([p.x, p.y, p.z].map(real_bits));
        }
    }
    for material in manifold.materials {
        out.extend([u64::from(material.is_some()), material.unwrap_or(0)]);
    }
    out.extend(
        [
            settings.combined_friction(),
            settings.combined_restitution(),
            settings.inverse_mass_scale1(),
            settings.inverse_inertia_scale1(),
            settings.inverse_mass_scale2(),
            settings.inverse_inertia_scale2(),
        ]
        .map(f),
    );
    out.push(u64::from(settings.is_sensor()));
    v3(out, settings.relative_linear_surface_velocity());
    v3(out, settings.relative_angular_surface_velocity());
}

/// A raw batch: its header, then its contacts and activations in oxijolt's canonical order.
pub fn batch(batch: &StepEvents) -> Vec<EventDigest> {
    let events = batch.events();
    let mut out = vec![EventDigest {
        tag: BATCH,
        words: vec![
            batch.step(),
            u64::from(batch.is_maintenance()),
            events.contacts.len() as u64,
            events.activations.len() as u64,
            events.soft_body_validations.len() as u64,
            events.soft_body_contacts.len() as u64,
            events.rejected_contact_settings.len() as u64,
        ],
    }];
    for contact in &events.contacts {
        let mut words = Vec::new();
        let tag = match contact {
            ContactEvent::Added {
                manifold,
                settings,
                estimate: e,
            } => {
                manifold_and_settings(&mut words, manifold, settings);
                words.push(u64::from(e.is_some()));
                if let Some(e) = e {
                    estimate(&mut words, e);
                }
                ADDED
            }
            ContactEvent::Persisted { manifold, settings } => {
                manifold_and_settings(&mut words, manifold, settings);
                PERSISTED
            }
            ContactEvent::Removed(pair) => {
                key(&mut words, pair);
                REMOVED
            }
        };
        out.push(EventDigest { tag, words });
    }
    for activation in &events.activations {
        let kind = match activation {
            ActivationEvent::Activated(_) => 0,
            ActivationEvent::Deactivated(_) => 1,
        };
        out.push(EventDigest {
            tag: ACTIVATION,
            words: vec![kind, u64::from(activation.body().to_raw())],
        });
    }
    out
}

/// A `CollisionStart`: key, step, recorded_at, normal, depth, points, impact tag and, when
/// estimated, the estimate, then the scene labels of `collider1` and `collider2` (`u64::MAX` for
/// an unlabelled collider).
pub fn start(start: &CollisionStart, colliders: [u64; 2]) -> EventDigest {
    let mut words = Vec::new();
    key(&mut words, &start.pair);
    words.extend([start.step, start.recorded_at]);
    words.extend([start.normal.x, start.normal.y, start.normal.z].map(f));
    words.push(f(start.penetration_depth));
    words.push(start.points.len() as u64);
    for point in &start.points {
        for p in point {
            words.extend([p.x, p.y, p.z].map(f));
        }
    }
    match &start.impact {
        ImpactEstimate::Estimated(e) => {
            words.push(ESTIMATED);
            estimate(&mut words, e);
        }
        ImpactEstimate::Sensor => words.push(SENSOR),
        ImpactEstimate::NoPoints => words.push(NO_POINTS),
        ImpactEstimate::NotRecorded => words.push(NOT_RECORDED),
        other => panic!("GATE broken: the codec has no tag for {other:?}"),
    }
    words.extend(colliders);
    EventDigest { tag: START, words }
}

/// A `CollisionEnd`: key, step, the two side tags and the scene labels of `collider1` and
/// `collider2` (`u64::MAX` for an unlabelled collider).
pub fn end(end: &CollisionEnd, colliders: [u64; 2]) -> EventDigest {
    let side = |side: CollisionSide| match side {
        CollisionSide::Live(_) => 0,
        CollisionSide::Removed(_) => 1,
    };
    let mut words = Vec::new();
    key(&mut words, &end.pair);
    words.extend([end.step, side(end.side1), side(end.side2)]);
    words.extend(colliders);
    EventDigest { tag: END, words }
}

/// A `JointBroken`: the raw ids of its joint and bodies (`u64::MAX` when one is not mapped), the
/// force and torque bits and the step.
pub fn broken(message: &JointBroken, joint: Option<u32>, bodies: [Option<u32>; 2]) -> EventDigest {
    let raw = |id: Option<u32>| id.map_or(u64::MAX, u64::from);
    EventDigest {
        tag: BROKEN,
        words: vec![
            raw(joint),
            raw(bodies[0]),
            raw(bodies[1]),
            f(message.force),
            f(message.torque),
            message.step,
        ],
    }
}

/// Reads words of a record front to back.
struct Cursor<'a> {
    words: &'a [u64],
    at: usize,
}

impl Cursor<'_> {
    fn skip(&mut self, n: usize) -> Result<(), String> {
        if self.words.len() - self.at < n {
            return Err(format!("record ends at word {} of {n} more", self.at));
        }
        self.at += n;
        Ok(())
    }

    fn word(&mut self) -> Result<u64, String> {
        let word = *self
            .words
            .get(self.at)
            .ok_or_else(|| format!("record ends at word {}", self.at))?;
        self.at += 1;
        Ok(word)
    }

    fn flag(&mut self) -> Result<bool, String> {
        match self.word()? {
            0 => Ok(false),
            1 => Ok(true),
            other => Err(format!("flag {other} at word {}", self.at - 1)),
        }
    }

    /// A count of items of `width` words each that must still fit in the record.
    fn count(&mut self, width: usize) -> Result<usize, String> {
        let n = self.word()?;
        match usize::try_from(n) {
            Ok(n) if n <= (self.words.len() - self.at) / width => Ok(n),
            _ => Err(format!("count {n} at word {} does not fit", self.at - 1)),
        }
    }

    fn estimate(&mut self) -> Result<(), String> {
        self.skip(12)?;
        let m = self.count(1)?;
        self.skip(m + 9)
    }

    fn manifold_and_settings(&mut self) -> Result<(), String> {
        self.skip(4 + 3 + 1)?;
        let n = self.count(6)?;
        self.skip(6 * n)?;
        for _ in 0..2 {
            let present = self.flag()?;
            let value = self.word()?;
            if !present && value != 0 {
                return Err("absent material with a value".to_owned());
            }
        }
        self.skip(6)?;
        self.flag()?;
        self.skip(6)
    }
}

/// Checks that `words` has the layout of `tag`; unknown tags are errors.
pub fn check(tag: u8, words: &[u64]) -> Result<(), String> {
    let mut c = Cursor { words, at: 0 };
    match tag {
        BATCH => {
            c.skip(1)?;
            c.flag()?;
            c.skip(5)?;
        }
        ADDED => {
            c.manifold_and_settings()?;
            if c.flag()? {
                c.estimate()?;
            }
        }
        PERSISTED => c.manifold_and_settings()?,
        REMOVED => c.skip(4)?,
        ACTIVATION => {
            c.flag()?;
            c.skip(1)?;
        }
        START => {
            c.skip(4 + 2 + 3 + 1)?;
            let n = c.count(6)?;
            c.skip(6 * n)?;
            match c.word()? {
                ESTIMATED => c.estimate()?,
                SENSOR | NO_POINTS | NOT_RECORDED => {}
                other => return Err(format!("impact tag {other}")),
            }
            c.skip(2)?;
        }
        END => {
            c.skip(5)?;
            c.flag()?;
            c.flag()?;
            c.skip(2)?;
        }
        BROKEN => c.skip(6)?,
        _ => return Err(format!("unknown event tag {tag}")),
    }
    if c.at != words.len() {
        return Err(format!(
            "event tag {tag}: {} words, layout takes {}",
            words.len(),
            c.at
        ));
    }
    Ok(())
}

impl EventDigest {
    /// The two raw body ids of a contact record or message key.
    pub fn bodies(&self) -> [u32; 2] {
        [self.words[0] as u32, self.words[2] as u32]
    }

    /// A Start's impact tag.
    pub fn impact(&self) -> u64 {
        assert_eq!(self.tag, START, "GATE broken: impact of a non-Start");
        let n = self.words[10] as usize;
        self.words[11 + 6 * n]
    }

    /// A Start's total normal impulse, `None` without an estimate.
    pub fn normal_impulse(&self) -> Option<f32> {
        if self.impact() != ESTIMATED {
            return None;
        }
        let n = self.words[10] as usize;
        let m_at = 12 + 6 * n + 12;
        let m = self.words[m_at] as usize;
        Some(
            self.words[m_at + 1..m_at + 1 + m]
                .iter()
                .map(|&bits| f32::from_bits(bits as u32))
                .sum(),
        )
    }

    /// A Start's or End's step stamp.
    pub fn step(&self) -> u64 {
        assert!(
            matches!(self.tag, START | END),
            "GATE broken: step of a tag {} record",
            self.tag
        );
        self.words[4]
    }

    /// A Broken's step, force and torque.
    pub fn broken(&self) -> (u64, f32, f32) {
        assert_eq!(self.tag, BROKEN, "GATE broken: break data of a non-Broken");
        let float = |word: u64| f32::from_bits(word as u32);
        (self.words[5], float(self.words[3]), float(self.words[4]))
    }

    /// A Start's or End's collider labels.
    pub fn colliders(&self) -> [u64; 2] {
        assert!(
            matches!(self.tag, START | END),
            "GATE broken: colliders of a tag {} record",
            self.tag
        );
        let n = self.words.len();
        [self.words[n - 2], self.words[n - 1]]
    }

    /// An End's side tags (0 Live, 1 Removed).
    pub fn sides(&self) -> [u64; 2] {
        assert_eq!(self.tag, END, "GATE broken: sides of a non-End");
        [self.words[5], self.words[6]]
    }
}
