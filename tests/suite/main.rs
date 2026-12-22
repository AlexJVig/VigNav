//! The VigNav test suite: every public flow, end to end.
//!
//! There is one module per flow. To cover something new, add a test to the
//! module it belongs to, or add a module here.
//!
//! `support` holds what the tests share: the L-shaped mesh, maps drawn as
//! text ([`support::Map::drawn`]), random maps, and `check_path`, which
//! every route should be put through whatever else a test asserts.

mod avoidance;
mod build;
mod corners;
mod cost_following;
mod costs;
mod determinism;
mod following;
mod generation;
mod groups;
mod homing;
mod lookup;
mod motion;
mod obstacles;
mod paths;
mod random;
mod sight;
mod support;
