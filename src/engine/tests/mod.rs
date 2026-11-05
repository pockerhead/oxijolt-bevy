//! The engine laws: creation order (law 1), the removal closure (law 2) and the engine part of the
//! events law (law 7), proven on a real `PhysicsWorld`.

mod batch;
mod breakables;
mod budget;
#[cfg(feature = "character")]
mod characters;
#[cfg(feature = "character")]
mod characters_live;
mod compound_contacts;
mod compounds;
mod contacts;
mod contacts_overflow;
mod contacts_sleep;
mod detach_batch;
mod detach_motion;
mod detach_moving;
mod joint_solver;
mod joints;
mod kinematic_set;
mod ordering;
mod properties;
mod queries;
mod removal;
mod sleep;
mod support;
