//! The VigNav test suite: every public flow, end to end.
//!
//! There is one module per flow. To cover something new, add a test to the
//! module it belongs to, or add a module here.
//!
//! `support` holds what the tests share: the L-shaped mesh, maps drawn as
//! text ([`support::Map::drawn`]), random maps, meshes with heights (a flyover,
//! a platform, and block maps of two storeys), and `check_path`, which
//! every route should be put through whatever else a test asserts.
//!
//! `town_map` makes a town from a seed and an order of 60 units across it. It
//! stands apart from `support`, because the timing example includes it too.
//!
//! `overlap` counts how far units stood inside each other over a run, for the
//! tests that hold driving units beside slowing ones.
//!
//! `orders` counts who arrives after an order on open ground, given to one big
//! group, to two that cross, or to many units one by one, with the default
//! settings, with the two switches that are off by default turned on, and with
//! those of `CrowdSettings::for_groups`.

mod avoidance;
mod build;
mod corners;
mod cost_following;
mod costs;
mod crowd_levels;
mod determinism;
mod firm;
mod following;
mod generation;
mod groups;
mod heights;
mod homing;
mod levels;
mod limits;
mod lookup;
mod motion;
mod obstacles;
mod orders;
mod overlap;
mod paths;
mod random;
mod sides;
mod sides_crowds;
mod sight;
mod support;
mod town;
mod town_map;
mod turning;
mod turning_corner;
mod turning_crowds;
mod turning_groups;
mod turning_routes;
mod turning_town;
