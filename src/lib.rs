//! VigNav: deterministic navigation for RTS games.
//!
//! Everything a lockstep simulation reads is exact integer arithmetic on
//! millimetre coordinates, so every peer computes the same bits. The crate
//! has no engine dependency.
//!
//! A [`NavMesh`] is one walkable layer of convex polygons. Build it from
//! polygons, then ask it where a point is and how to get from one point to
//! another. Obstacles can be laid over it and lifted again at any time:
//!
//! ```
//! use vignav::geom::grow_convex;
//! use vignav::{NavMesh, ObstacleKind, Point};
//!
//! // Two 10 m squares side by side, sharing the edge at x = 10 m.
//! let vertices = [
//!     Point::new(0, 0),
//!     Point::new(10_000, 0),
//!     Point::new(20_000, 0),
//!     Point::new(0, 10_000),
//!     Point::new(10_000, 10_000),
//!     Point::new(20_000, 10_000),
//! ];
//! let mut mesh = NavMesh::from_polygons(&vertices, &[[0, 1, 4, 3], [1, 2, 5, 4]])?;
//!
//! // Endpoints up to half a metre off the mesh are moved onto it.
//! let (start, goal) = (Point::new(1_000, 5_000), Point::new(19_000, 5_000));
//! let path = mesh.find_path(start, goal, 500)?;
//! assert_eq!(path.points, [start, goal]);
//! assert_eq!(path.corridor.len(), 2);
//!
//! // A building in the way, grown by the half metre these units need round them.
//! let building = [
//!     Point::new(9_000, 3_000),
//!     Point::new(11_000, 3_000),
//!     Point::new(11_000, 7_000),
//!     Point::new(9_000, 7_000),
//! ];
//! let id = mesh.add_obstacle(&grow_convex(&building, 500), ObstacleKind::Blocked)?;
//! assert!(mesh.find_path(start, goal, 500)?.points.len() > 2);
//!
//! // Gone again, and the route is straight again.
//! mesh.remove_obstacle(id);
//! assert_eq!(mesh.find_path(start, goal, 500)?.points, [start, goal]);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! Where a map has no mesh of its own, [`Terrain::generate`] builds one from a
//! grid of passable and blocked cells.
//!
//! A [`Mover`] carries a unit along the ground, a tick at a time, within the
//! limits of its [`Kinematics`]: it speeds up, brakes and turns by no more
//! than they allow, and slides along walls instead of going through them.
//! A [`Follow`] steers it along a route. Each tick, the route says what the
//! unit wants, the unit takes its step, and the route looks at where the
//! unit got to and reports when it has arrived, stalled or left its route:
//!
//! ```
//! use vignav::geom::dist;
//! use vignav::{Angle, Follow, FollowSettings, Kinematics, Mover, NavMesh, Point, Status};
//!
//! # let vertices = [
//! #     Point::new(0, 0),
//! #     Point::new(10_000, 0),
//! #     Point::new(20_000, 0),
//! #     Point::new(0, 10_000),
//! #     Point::new(10_000, 10_000),
//! #     Point::new(20_000, 10_000),
//! # ];
//! # let mesh = NavMesh::from_polygons(&vertices, &[[0, 1, 4, 3], [1, 2, 5, 4]])?;
//! let (start, goal) = (Point::new(1_000, 5_000), Point::new(19_000, 5_000));
//! let path = mesh.find_path(start, goal, 500)?;
//!
//! // A unit of half a metre's radius at 20 ticks a second: 5 m/s at most, 5 m/s
//! // faster each second, 10 m/s slower each second, turning 6 rad/s.
//! let limits = Kinematics::per_second(500, 5_000, 5_000, 10_000, 6_000, 20);
//! let settings = FollowSettings::default();
//! let mut mover = Mover::new(mesh.nearest(start, 0).ok_or("off the mesh")?, Angle::ZERO);
//! let mut follow = Follow::new(path);
//!
//! let mut tick = 0;
//! while follow.status() == Status::Moving {
//!     let want = follow.want(&mover, &limits);
//!     mover.step(&mesh, &limits, want);
//!     follow.update(&mesh, &mover, &settings, tick);
//!     tick += 1;
//! }
//! assert_eq!(follow.status(), Status::Arrived);
//! assert!(dist(mover.at.point, goal) <= 100 && tick < 150);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! The README carries the limits and the roadmap.

pub mod angle;
pub mod follow;
pub mod generate;
pub mod geom;
pub mod live;
pub mod mesh;
pub mod motion;
pub mod path;

pub use angle::Angle;
pub use follow::{Follow, FollowSettings, Status};
pub use generate::{GenerateError, Layer, Terrain};
pub use geom::{Coord, Point};
pub use live::{ObstacleEdit, ObstacleId, ObstacleKind};
pub use mesh::{Location, MeshError, NavMesh, PolyId};
pub use motion::{Hit, Kinematics, Mover, Velocity};
pub use path::{Path, PathError};
