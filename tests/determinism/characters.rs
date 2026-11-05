//! The character part of a law-4 tick digest: every native character, its state bytes, its inner
//! body and what it stands on and touches, as labels. Never an `Entity` or `user_data`.

use std::fmt::Write as _;

use super::codec::{decimal, hex};

/// A label of no labelled entity (no ground, a despawned collider, an unlabelled body).
pub const NO_LABEL: u32 = u32::MAX;

/// Added to a character's label when a contact or the ground is that character's inner body.
pub const INNER_BODY: u32 = 1 << 30;

/// One native character after a tick.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CharacterDigest {
    /// The raw `CharacterId`.
    pub raw: u32,
    /// FNV-1a 64 of `CharacterRef::save_state().to_bytes()` (pose, velocity, up, ground, contacts).
    pub state: u64,
    /// The raw `BodyId` of the inner body, 0 without one.
    pub inner: u32,
    /// The label of the ground collider (or `INNER_BODY + label`), [`NO_LABEL`] for none.
    pub ground: u32,
    /// The labels of the contact colliders, in the status's order.
    pub contacts: Vec<u32>,
}

/// FNV-1a 64 of `bytes`.
#[cfg(feature = "character")]
pub fn fnv1a(bytes: &[u8]) -> u64 {
    bytes.iter().fold(0xcbf2_9ce4_8422_2325, |hash, &byte| {
        (hash ^ u64::from(byte)).wrapping_mul(0x0000_0100_0000_01b3)
    })
}

pub fn encode(out: &mut String, c: &CharacterDigest) {
    let _ = write!(
        out,
        "character {:08x} {:016x} {:08x} {} {}",
        c.raw,
        c.state,
        c.inner,
        c.ground,
        c.contacts.len()
    );
    for label in &c.contacts {
        let _ = write!(out, " {label}");
    }
    out.push('\n');
}

pub fn parse(f: &[&str]) -> Result<CharacterDigest, String> {
    let ["character", raw, state, inner, ground, count, labels @ ..] = f else {
        return Err(format!("bad character record {f:?}"));
    };
    let count = decimal(count)?;
    if labels.len() as u64 != count {
        return Err(format!(
            "character record with {} of {count} contacts",
            labels.len()
        ));
    }
    let label = |s: &str| -> Result<u32, String> {
        u32::try_from(decimal(s)?).map_err(|err| format!("label {s:?}: {err}"))
    };
    Ok(CharacterDigest {
        raw: hex(raw, 8)? as u32,
        state: hex(state, 16)?,
        inner: hex(inner, 8)? as u32,
        ground: label(ground)?,
        contacts: labels.iter().map(|s| label(s)).collect::<Result<_, _>>()?,
    })
}

/// The first difference between two ticks' characters.
pub fn divergence(step: u64, a: &[CharacterDigest], b: &[CharacterDigest]) -> Option<String> {
    let raws = |c: &[CharacterDigest]| c.iter().map(|c| c.raw).collect::<Vec<_>>();
    if raws(a) != raws(b) {
        return Some(format!(
            "tick {step}: character population {:08x?} vs {:08x?}",
            raws(a),
            raws(b)
        ));
    }
    for (x, y) in a.iter().zip(b) {
        let field = if x.state != y.state {
            format!("state {:016x} vs {:016x}", x.state, y.state)
        } else if x.inner != y.inner {
            format!("inner body {:08x} vs {:08x}", x.inner, y.inner)
        } else if x.ground != y.ground {
            format!("ground {} vs {}", x.ground, y.ground)
        } else if x.contacts != y.contacts {
            format!("contacts {:?} vs {:?}", x.contacts, y.contacts)
        } else {
            continue;
        };
        return Some(format!("tick {step}: character {:08x} {field}", x.raw));
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> CharacterDigest {
        CharacterDigest {
            raw: 1,
            state: 0x0123_4567_89ab_cdef,
            inner: 0x0080_0002,
            ground: 7,
            contacts: vec![7, INNER_BODY],
        }
    }

    fn line(c: &CharacterDigest) -> String {
        let mut out = String::new();
        encode(&mut out, c);
        out
    }

    #[test]
    fn law4_character_digests_round_trip_and_are_strict() {
        let digest = sample();
        let text = line(&digest);
        let fields: Vec<&str> = text.trim_end().split(' ').collect();
        assert_eq!(parse(&fields), Ok(digest));
        for (what, from, to) in [
            ("contact count", " 7 2 7", " 7 3 7"),
            ("hex width", "character 00000001", "character 01"),
            ("state width", " 0123456789abcdef ", " 123456789abcdef "),
            ("label not decimal", " 7 2 7", " x 2 7"),
            ("kind", "character ", "characters "),
        ] {
            assert!(text.contains(from), "GATE broken: {from:?} not in {text:?}");
            let bad = text.replacen(from, to, 1);
            let fields: Vec<&str> = bad.trim_end().split(' ').collect();
            assert!(parse(&fields).is_err(), "{what}: {bad:?} was accepted");
        }
    }

    #[test]
    fn law4_character_divergence_names_the_field() {
        let reference = vec![sample()];
        assert_eq!(divergence(3, &reference, &reference), None);
        for field in ["state", "inner body", "ground", "contacts", "population"] {
            let mut other = reference.clone();
            let c = &mut other[0];
            match field {
                "state" => c.state ^= 1,
                "inner body" => c.inner ^= 1,
                "ground" => c.ground = 8,
                "contacts" => c.contacts.reverse(),
                _ => c.raw = 2,
            }
            let found = divergence(3, &reference, &other)
                .unwrap_or_else(|| panic!("one character {field} differs: no divergence"));
            assert!(
                found.contains("tick 3") && found.contains(field),
                "{field}: {found}"
            );
        }
    }
}
