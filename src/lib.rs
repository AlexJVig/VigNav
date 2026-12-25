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
//! A route bends round walls. [`NavMesh::wall_corners`] says which two
//! stretches of wall meet at each bend, and on which hand of the route they lie.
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
//! That unit slows for its turns, as a kind of unit does unless it says
//! otherwise, and where it is more than a quarter turn off it turns on the
//! spot. A kind can drive through its turns instead ([`Turning::Driving`], set
//! with [`Kinematics::driving`]): it keeps its speed while it turns, so it
//! drives an arc, and it stands to turn only while the turn left is more than
//! its pivot. A [`Follow`] and a [`Crowd`] allow for that. A unit that turns
//! about gets no nearer its goal meanwhile, so
//! [`FollowSettings::with_turn_time`] adds the ticks of a half turn to
//! [`stall_ticks`](FollowSettings::stall_ticks):
//!
//! ```
//! use vignav::{Angle, FollowSettings, Kinematics, Turning};
//!
//! // A unit 7 m across at 20 ticks a second, that turns 1.82 rad/s at most.
//! // With a pivot of a half turn it never stands to turn.
//! let limits = Kinematics::per_second(3500, 9000, 4500, 9000, 1820, 20).driving(Angle::HALF);
//! assert_eq!(limits.turning, Turning::Driving { pivot: Angle::HALF });
//!
//! // A half turn takes it 35 ticks, which are added to the default 40.
//! let settings = FollowSettings::default().with_turn_time(&limits);
//! assert_eq!(settings.stall_ticks, 75);
//! ```
//!
//! A [`Crowd`] moves many units at once, each along its own route, has each
//! steer round the others, and pushes apart those that still overlap. Two
//! units meet head on in ground just two units wide, and pass on the right:
//!
//! ```
//! use vignav::geom::dist;
//! use vignav::{AgentSpec, Angle, Crowd, CrowdSettings, Event, Follow, Kinematics, NavMesh, Point};
//!
//! // Ground 12 m long and 2 m wide, with room for two units of 1 m across
//! // side by side, and no more.
//! let corners = [
//!     Point::new(0, 0),
//!     Point::new(12_000, 0),
//!     Point::new(12_000, 2_000),
//!     Point::new(0, 2_000),
//! ];
//! let mesh = NavMesh::from_polygons(&corners, &[[0, 1, 2, 3]])?;
//! let limits = Kinematics::per_second(500, 5_000, 5_000, 10_000, 6_000, 20);
//! let unit = AgentSpec { layer: 0, limits, weight: 1 };
//!
//! let mut crowd = Crowd::new(CrowdSettings::default());
//! let (left, right) = (Point::new(500, 1_000), Point::new(11_500, 1_000));
//! let a = crowd.add(unit, mesh.nearest(left, 0).ok_or("off the mesh")?, Angle::ZERO);
//! let b = crowd.add(unit, mesh.nearest(right, 0).ok_or("off the mesh")?, Angle::HALF);
//! crowd.set_route(a, Follow::new(mesh.find_path(left, right, 500)?));
//! crowd.set_route(b, Follow::new(mesh.find_path(right, left, 500)?));
//!
//! // One call a tick for all of them. The events say who has arrived.
//! let (mut events, mut arrived, mut closest) = (Vec::new(), 0, i64::MAX);
//! for _ in 0..200 {
//!     crowd.tick(&[&mesh], &mut events);
//!     arrived += events.iter().filter(|event| matches!(event, Event::Arrived(_))).count();
//!     let apart = dist(crowd.agent(a).unwrap().at.point, crowd.agent(b).unwrap().at.point);
//!     closest = closest.min(apart);
//! }
//! assert_eq!(arrived, 2);
//! // Passing, they were never much nearer than a metre, the two radii.
//! assert!(closest >= 990);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! A unit at rest makes way for those that come at it, and a game says for
//! which. [`Crowd::set_firm`] tells a unit to stand firm, as one that fires or
//! builds does: while it is at rest it makes room for nobody.
//! [`Crowd::set_side`] puts a unit on a side, and a unit at rest makes room
//! for units of its own side only: one of another side that is on its way goes
//! round it and does not push it. See [Standing
//! firm](crate::crowd#standing-firm) and [Sides](crate::crowd#sides) in the
//! crowd docs.
//!
//! [`Crowd::set_limits`] gives a unit that is in the crowd new limits, as a
//! game needs for a unit that it slows or speeds up. The unit keeps its route
//! and its group, and moves by them from the next tick.
//!
//! Units sent to one place together are a group. The mesh gives each a spot
//! round the goal ([`NavMesh::spots_round`]), [`assign`] shares the spots out
//! so that the walks are as short as they can be and none cross, and
//! [`Crowd::move_group`] sends them. They go at the speed of the slowest, and
//! the crowd says [`Event::GroupArrived`] when all have arrived:
//!
//! ```
//! use vignav::geom::dist;
//! use vignav::{
//!     AgentSpec, Angle, Crowd, CrowdSettings, Event, Kinematics, NavMesh, Point, assign,
//! };
//!
//! // Open ground 30 m by 10 m.
//! let corners = [
//!     Point::new(0, 0),
//!     Point::new(30_000, 0),
//!     Point::new(30_000, 10_000),
//!     Point::new(0, 10_000),
//! ];
//! let mesh = NavMesh::from_polygons(&corners, &[[0, 1, 2, 3]])?;
//! let limits = Kinematics::per_second(500, 5_000, 5_000, 10_000, 6_000, 20);
//! let mut crowd = Crowd::new(CrowdSettings::default());
//! let mut units = Vec::new();
//! for k in 0..6 {
//!     let at = Point::new(2_000 + 1_200 * (k % 3), 3_000 + 1_200 * (k / 3));
//!     let spec = AgentSpec { layer: 0, limits, weight: 1 };
//!     units.push(crowd.add(spec, mesh.nearest(at, 0).ok_or("off the mesh")?, Angle::ZERO));
//! }
//!
//! // One route for the group, from the first unit, and a spot for each.
//! let goal = Point::new(26_000, 5_000);
//! let first = crowd.agent(units[0]).ok_or("no such unit")?.at;
//! let route = mesh.find_path_toward(first.point, goal, 500)?;
//! let spots = mesh.spots_round(first, goal, units.len(), 1_200);
//! assert_eq!(spots.len(), units.len());
//!
//! // Which unit takes which spot: the least walking, and no walks that cross.
//! let here: Vec<Point> = units.iter().map(|&id| crowd.agent(id).unwrap().at.point).collect();
//! let there: Vec<Point> = spots.iter().map(|spot| spot.point).collect();
//! let mine: Vec<_> = assign(&here, &there).iter().map(|&k| spots[k]).collect();
//!
//! let group = crowd.move_group(&[&mesh], &units, route, &mine).ok_or("not a group")?;
//! let mut events = Vec::new();
//! let mut ticks = 0;
//! while !events.contains(&Event::GroupArrived(group)) && ticks < 400 {
//!     crowd.tick(&[&mesh], &mut events);
//!     ticks += 1;
//! }
//! assert!(events.contains(&Event::GroupArrived(group)));
//! // Every member reached its spot. Members steer round each other, and one
//! // that is in place gives way, as a unit at rest does, to those that come
//! // after it, so when the last one arrives some are off their spots, here
//! // by up to 3.3 m. A unit at rest more than 300 mm from where it belongs
//! // goes back once it is quiet (unless it stands firm), round the others,
//! // and says nothing; and a
//! // member that cannot get to its spot, which a mate has closed in, swaps
//! // with a mate next to it. By 200 ticks later (10 s) every spot has a
//! // member within 200 mm of it, though not always the one it was given.
//! for _ in 0..200 {
//!     crowd.tick(&[&mesh], &mut events);
//! }
//! for spot in &mine {
//!     let near = units
//!         .iter()
//!         .filter(|&&id| dist(crowd.agent(id).unwrap().at.point, spot.point) <= 200)
//!         .count();
//!     assert_eq!(near, 1);
//! }
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! Those spots are made from the mesh, which knows nothing of units. A game
//! keeps them off units that stand with [`NavMesh::spots_round_where`], which
//! takes a test of its own for each place, and [`Crowd::taken`], which tells
//! whether one is taken.
//!
//! Where one surface passes over another, such as a deck over a road, a mesh
//! can carry a height for each vertex
//! ([`NavMesh::from_polygons_with_heights`]), and what goes by height tells the
//! two apart. A mesh with no heights answers as it always did. A lookup takes
//! the height of the surface meant ([`NavMesh::locate_at`],
//! [`NavMesh::nearest_at`] and [`NavMesh::nearest_reachable_at`]), where the
//! plain lookups take the lowest id, and [`NavMesh::spots_round_at`] gives a
//! group its spots round a centre found that way. A route records the height of
//! each of its points ([`Path::heights`]), and a [`Follow`] made from it sees,
//! passes and arrives at a point only on that point's level
//! ([`FollowSettings::level_gap`]). A [`Crowd`] keeps the levels apart too (see
//! [Levels](crate::crowd#levels) in the crowd docs). An obstacle laid with
//! [`NavMesh::add_obstacle_between`] cuts only the surfaces whose ground under
//! it is in a range of heights, where [`NavMesh::add_obstacle`] cuts every
//! surface it lies over:
//!
//! ```
//! use vignav::{Location, NavMesh, ObstacleKind, Point, PolyId};
//!
//! // A road 20 m long and 4 m wide, and a deck 5 m over it on the same ground.
//! let metres = |x: i32, y: i32| Point::new(x * 1_000, y * 1_000);
//! let ground = [metres(0, 0), metres(20, 0), metres(20, 4), metres(0, 4)];
//! let vertices = [ground, ground].concat();
//! let heights = [0, 0, 0, 0, 5_000, 5_000, 5_000, 5_000];
//! let polygons = [[0, 1, 2, 3], [4, 5, 6, 7]];
//! let mut mesh = NavMesh::from_polygons_with_heights(&vertices, &heights, &polygons)?;
//!
//! // A bare point takes the road, the lowest id; a height takes the surface meant.
//! assert_eq!(mesh.locate(metres(10, 2)), Some(PolyId(0)));
//! assert_eq!(mesh.locate_at(metres(10, 2), 5_000), Some(PolyId(1)));
//!
//! // A crate on the road, from the ground to 3 m, leaves the deck over it whole.
//! let shape = [metres(9, 1), metres(11, 1), metres(11, 3), metres(9, 3)];
//! mesh.add_obstacle_between(&shape, ObstacleKind::Blocked, 0, 3_000)?;
//! let deck = |x| Location { poly: PolyId(1), point: metres(x, 2) };
//! let path = mesh.find_path_between(deck(1), deck(19)).ok_or("no route")?;
//! assert_eq!((path.points.len(), path.heights), (2, vec![5_000, 5_000]));
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! One route is for units that walk on one mesh. A group of more than one class
//! of unit, each class on its own mesh, is sent with
//! [`Crowd::move_group_by_layer`], which takes a route for each layer and makes
//! the same group: one speed, the slowest member's, and one
//! [`Event::GroupArrived`].
//!
//! A crowd of bigger units, or a bigger group, can be set up for it.
//! [`CrowdSettings::for_radius`] makes four distances fit a bigger unit.
//! [`CrowdSettings::for_groups`] does that too, and turns on the rules for a big
//! order, which are off by default: [`wait_ticks`](CrowdSettings::wait_ticks)
//! leaves the ticks that a unit waits behind units on their way out of its
//! stall count, [`spot_swap_after`](CrowdSettings::spot_swap_after) lets a
//! member that mates keep out of its spot swap spots with one of them,
//! [`beside_reach`](CrowdSettings::beside_reach) and
//! [`beside_after`](CrowdSettings::beside_after) let a unit that units at rest
//! keep off its place arrive beside it, [`retries`](CrowdSettings::retries) has
//! the crowd plan for a unit before it reports, and
//! [`close_up_every`](CrowdSettings::close_up_every) has a group that is done
//! fill its block.
//!
//! The README carries the limits and the roadmap.

pub mod angle;
pub mod avoid;
pub mod corners;
pub mod crowd;
mod cut;
pub mod follow;
pub mod generate;
pub mod geom;
pub mod group;
pub mod live;
pub mod mesh;
pub mod motion;
pub mod path;

pub use angle::Angle;
pub use avoid::{AvoidSettings, Neighbour, Weights, Wish};
pub use corners::{Side, WallCorner};
pub use crowd::{AgentId, AgentSpec, AgentView, Crowd, CrowdSettings, Event};
pub use follow::{Follow, FollowSettings, Status};
pub use generate::{GenerateError, Layer, Terrain};
pub use geom::{Coord, Point};
pub use group::{GroupId, assign};
pub use live::{ORDINARY_COST, ObstacleEdit, ObstacleId, ObstacleKind};
pub use mesh::{Location, MeshError, NavMesh, PolyId};
pub use motion::{Hit, Kinematics, Mover, Turning, Velocity};
pub use path::{Path, PathError};
