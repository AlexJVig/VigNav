# VigNav

Deterministic navigation for RTS games, in Rust: navmesh, pathfinding and
steering that give the same result on every machine in a lockstep match.

**Status.** Loading a navmesh or generating one from terrain, looking points
up on it, finding paths across it, laying obstacles over it at run time,
moving units along a route over the ground, and keeping a crowd of units off
each other and off the walls, and sending units to one place together as a
group, work and are tested. A kind of unit may drive through its turns instead
of slowing for them, and followers and crowds allow for it. That works and is
tested. A game may tell a unit of a crowd to stand firm, and put each unit on a
side, so that a unit at rest makes room for its own side only. That works and
is tested too. A game may keep the spots of a group off units that stand, and
let a unit that units at rest keep off its place arrive beside it. That works
and is tested too. A crowd may plan again itself for a unit that would report,
and close a group up on its spots when it is done, so that one order for some
hundreds of units ends whole and in its block with no new route from the game.
That works and is tested too. A mesh built from polygons may also carry a
height for each vertex.
Where one surface passes over another, as a deck over a road, lookups, routes,
followers, obstacles and crowds then tell the two apart. That works and is
tested too. A generated mesh has no heights.

VigNav is an independent project built from published algorithms. Its feature
set is modelled on what commercial navigation middleware such as NavPower
offers; it is not affiliated with NavPower or BabelFlux and shares no code or
file formats with it.

## What it does today

- **Build.** `NavMesh::from_polygons` links convex polygons wherever two share
  an edge. `NavMesh::from_linked_polygons` takes links that are already known,
  as in a mesh exported from another tool. Both have a `_with_heights` form
  that takes one height for each vertex, and `height_at` reads the height of
  the ground at a place.
- **Generate.** `Terrain::generate` builds a mesh from a grid of passable and
  blocked cells, keeping a unit's radius clear of blocked ground.
- **Look up.** `locate` finds the polygon a point is on, and `locate_all` every
  polygon it is on, where surfaces overlap or two walls meet at a corner.
  `nearest` finds the closest point of the mesh, and `nearest_reachable` the
  closest one a given unit can get to. On a mesh with heights, `locate_at`,
  `nearest_at` and `nearest_reachable_at` take a height as well, and choose the
  surface nearest to it where one passes over another.
- **Route.** `find_path` and `find_path_between` return the corner points of a
  route and the polygons it crosses. `find_path` takes points and looks each
  up by itself; `find_path_between` takes places, so plan a unit's route from
  its own `Location` with it (see One point, two polygons under Limits).
  `find_path_toward` routes as near to the goal as the start can get when the
  goal itself is out of reach. A route pays the cost of the ground it crosses
  (see Obstacles). On a mesh with heights, a route also records the height of
  each of its points: `Path::heights`.
- **See.** `line_of_sight` tells whether a unit can walk straight from one
  point to another.
- **Corners.** `wall_corners` takes a route and says, for each of its points
  between the first and the last, which two stretches of wall meet there and
  on which hand of the route they lie. A point with no wall, such as one in
  open ground, gets `None`. A stretch that is the edge of ground to be avoided
  is marked.
- **Obstruct.** `add_obstacle` and `remove_obstacle` lay a convex shape over
  the mesh and lift it again. `edit_obstacles` changes many at once. On a mesh
  with heights, `add_obstacle_between` (`add_between` in an edit) lays a shape
  with a range of heights, so that a crate on a road does not cut the deck that
  passes over it.
  `geom::grow_convex` grows a shape by a unit's clearance. A shape can also
  be a cost area, ground that costs more to cross, and `cost_at` reads the
  cost back. Routes pay it, and followers keep to what their routes chose;
  nothing else reads it: see Obstacles.
- **Move.** `Mover` carries a unit over the ground a tick at a time, within
  the speed, acceleration, braking and turn rate of its `Kinematics`, sliding
  along walls. A kind of unit slows for its turns (`Turning::Slowing`, the
  default) or drives through them (`Turning::Driving`): see Turning under
  Moving units, and for the second also Driving units there and Units that
  drive under Crowds. `Follow` steers a unit along a route and says when it has
  arrived, stalled or left the route, or when the route is shown to be cut: a
  unit that cannot see the corner it steers for, and finds by straight walks
  that no way leads to it and that some way is cut, needs a new route at its
  next sight check. On a mesh with heights, a follower made from a route that
  records heights counts a point as seen, passed or arrived at only on that
  point's level (`level_gap`, 2 m). `cast`, `move_along` and `walls_near` are
  the queries behind them.
- **Steer.** `Crowd` runs many units at once, each along its own route. Each
  tick units choose their velocities among their neighbours and the walls near
  them (`avoid::choose`, sampled velocity obstacles), step, and are pushed
  apart where they still overlap. A heavy unit holds its line and a light one
  gives way; two units that meet head on both keep to the right. A unit that
  the game tells to stand firm (`Crowd::set_firm`) makes room for nobody while
  it is at rest, and no unit on its way pushes it. A unit at rest makes room
  for units of its own side only (`Crowd::set_side`): to a unit of another side
  that is on its way it is what a firm unit is. `Crowd::set_limits` gives a
  unit of the crowd new limits, for a slow or a speed-up, and the unit keeps
  its route and its group. `CrowdSettings::wait_ticks` (off by default) lets a
  unit that waits behind units on their way leave those ticks out of its count
  toward `Stalled`, and `CrowdSettings::for_radius` gives the default settings
  with four distances made to fit a bigger unit.
  `CrowdSettings::beside_reach` (off by default) lets a unit that units at rest
  keep off its place arrive where it stands, and `beside_after` with
  `beside_early_reach` (off by default) lets it do so before it would give up.
  On a mesh with
  heights, units on another level (a deck over a road) are not neighbours, are
  not pushed and do not keep a unit waiting, and each unit gets the walls of its
  own level (see Levels under Crowds).
- **Group.** `NavMesh::spots_round` gives a spot for each unit of a group round
  a goal (`spots_round_at` gives them round a centre that the caller has found,
  for a goal on a surface that passes over another), `assign` shares the spots
  out so that no walk is longer than it need be and none cross, and
  `Crowd::move_group` sends the units: one route for the group, the speed of its
  slowest member, and each member to its own spot. A group of more than one
  class of unit, each class on its own mesh, goes with
  `Crowd::move_group_by_layer`, which takes a route for each layer and makes the
  same group. The crowd says `GroupArrived` once each has arrived.
  `spots_round_where` with `Crowd::taken` keeps the spots off units that stand:
  see Spots under Groups. `CrowdSettings::spot_swap_after` (off by default) lets
  a member that is kept out of its spot by mates that have arrived swap spots
  with one of them. `CrowdSettings::retries` (off by default) has the crowd
  plan a route again for a unit before it reports, and `close_up_every` (off by
  default) has a group that is done fill its block. Members that have arrived
  can still be pushed off their spots by units of their own side, unless told
  to stand firm: see Groups below. A game that sends groups starts from
  `CrowdSettings::for_groups(radius)`: the settings of `for_radius`, with that
  swap, the retries, the closing up, and the waiting and the arriving beside
  (early too) of Steer above, all turned on. With it, on the empty ground of
  the tests, one group of 200 or of 400 units, and two groups of 200 that swap
  ground or cross, all arrive with no new route from the game, each group says
  `GroupArrived`, and every member ends on a spot of its group.
- **Heights.** A mesh built with a height for each vertex tells two surfaces
  apart where one passes over another, as a deck over a road. Build, Look up,
  Route, Obstruct, Move, Steer and Group above say what reads the heights. What
  they cannot tell apart is under Height in Limits.

```rust
use vignav::geom::grow_convex;
use vignav::{NavMesh, ObstacleKind, Point};

// Two 10 m squares side by side, sharing the edge at x = 10 m.
let vertices = [
    Point::new(0, 0),
    Point::new(10_000, 0),
    Point::new(20_000, 0),
    Point::new(0, 10_000),
    Point::new(10_000, 10_000),
    Point::new(20_000, 10_000),
];
let mut mesh = NavMesh::from_polygons(&vertices, &[[0, 1, 4, 3], [1, 2, 5, 4]])?;

// Endpoints up to half a metre off the mesh are moved onto it.
let (start, goal) = (Point::new(1_000, 5_000), Point::new(19_000, 5_000));
let path = mesh.find_path(start, goal, 500)?;
assert_eq!(path.points, [start, goal]);

// A building in the way, grown by the half metre these units need round them.
let building = [
    Point::new(9_000, 3_000),
    Point::new(11_000, 3_000),
    Point::new(11_000, 7_000),
    Point::new(9_000, 7_000),
];
let id = mesh.add_obstacle(&grow_convex(&building, 500), ObstacleKind::Blocked)?;
assert!(mesh.find_path(start, goal, 500)?.points.len() > 2);

// Gone again, and the route is straight again.
mesh.remove_obstacle(id);
assert_eq!(mesh.find_path(start, goal, 500)?.points, [start, goal]);
```

## Feeding it a mesh you already have

One `NavMesh` is one layer: the ground as one class of unit sees it. A game
with several unit classes keeps one mesh per class.

1. Convert coordinates to integer millimetres on the ground plane.
2. List each polygon's corners counter-clockwise, as indices into the vertex
   list.
3. If the data records which polygon lies across each edge, pass that to
   `from_linked_polygons`. Edge `i` of a polygon runs from its corner `i` to
   its corner `i + 1`. Otherwise use `from_polygons`.
4. If the data has heights, pass one for each vertex, in millimetres, to the
   `_with_heights` form of either. `from_polygons_with_heights` joins two
   edges only when their ends agree in height as well as in position, so a
   deck that lies exactly over a road is not joined to it.
   `from_linked_polygons_with_heights` keeps the links as given, and does not
   compare heights across them. A list that is not one height for each vertex
   is refused with `MeshError::HeightCount`, and a height beyond the coordinate
   limit with `MeshError::HeightOutOfRange`.

A corner may dent inwards by up to 2 mm (`CONVEX_SLACK`), which absorbs the
rounding of a mesh that was built in floating point. Anything else that is
wrong is reported as a `MeshError` naming the polygon and the corner or edge.

## Generating a mesh

Where a map has no mesh of its own, build one from a grid of square cells:

```rust
use vignav::{Layer, Point, Terrain};

// A 30 m by 20 m map of 1 m cells with a rock in the middle.
let mut terrain = Terrain::new(Point::new(0, 0), 1_000, 30, 20)?;
terrain.set_blocked(15, 10, true);

// Ground for units that need half a metre round them.
let mesh = terrain.generate(&Layer::new(500, 250))?;
assert!(mesh.locate(Point::new(15_500, 10_500)).is_none());
```

- **Cells.** Block them one at a time with `set_blocked`, by steepness from
  corner heights with `block_steep`, or under a building's footprint with
  `block_shape`. Things that come and go during a match are better laid as
  obstacles afterwards.
- **One mesh per unit class.** A `Layer` gives the class's radius. The radius
  is always kept clear of blocked cells and of the edge of the map. Corners
  are cut at 45 degrees, and the radius is rounded up to the lattice, so
  ground is only ever left out if it is nearer than
  `1.09 x radius + 2 x resolution` to something.
- **Resolution.** The lattice spacing must divide the cell size. Half the
  radius or finer keeps the rounding small; finer than that only costs time.
- **Pockets.** `Layer::min_island` leaves out patches of ground too small to
  matter that are cut off from everything else.

## Obstacles

An obstacle is a convex shape laid over a mesh after it is built. The
polygons of the mesh never change; lookups and routes see the ground the
obstacles leave.

- **Three kinds.** `Blocked` ground is off the mesh: a building, a wall, a
  rock. `Avoid` ground turns other routes away, but a route that starts on it
  may leave and a goal on it is moved to its edge: a unit standing still.
  `Costly` ground stays walkable and costs more to cross: see Cost areas.
- **Cost areas.** `Costly(cost)` is ground as good to walk on as any, but
  dearer. The cost is the price of the ground in thousandths of the ordinary
  price, a `u16`: `ORDINARY_COST` (1000) is ordinary, 2000 makes each metre
  count as two, and the top is 65 535. A cost below 1000 is refused with
  `MeshError::CostBelowOrdinary`, and nothing is laid. A cost area takes
  nothing off the mesh and cuts no way, so it changes no island. Where cost
  areas overlap the largest cost wins, whichever was laid first. `Avoid`
  ground laid over a cost area is avoided and keeps the cost, and a cost area
  laid over avoided ground leaves it avoided. `Blocked` ground over a cost
  area is off the mesh, as anywhere. To change a cost, lift the area and lay
  another in the same `edit_obstacles`.
- **Reading a cost.** `cost_at(location)` gives the cost of the ground a
  route from `location` starts on, found as `find_path_between` finds the
  start of a route. A location on no ground, under a `Blocked` shape or off
  the mesh, gives `None`.
- **Routes pay the cost.** The search prices each step across a piece of
  ground at the length of the step times the cost of the piece, so a route
  goes round a cost area where that is cheaper than crossing it, and crosses
  it where it is not: in open ground a 10 m square at 5000 is gone round, and
  at 1050 it is crossed in a straight line. A route is straight, and a corner
  is dropped because the corner before it can see past, only over ordinary
  ground (cost 1000), so a shortcut never costs more than the route it
  replaces. A goal or a start inside a cost area is reached where it is, not
  moved: only `Avoid` ground moves a goal. Its route is straight where the
  search finds the straight corridor. With no cost area on a mesh every route
  is as it was before there were any: the recorded fingerprints did not
  change. Costs choose the way a route goes; they do not bend it (see Limits).
- **Followers keep to the route's ground.** A `Follow` skips a corner that is
  in sight, and passes a corner it is near and can see past, only by a straight
  walk that never steps onto ground that costs more than the ground it steps
  from. A follower on ordinary ground therefore sees only over ordinary ground
  (cost 1000), and does not cut across a cost area that its route went round.
  A follower inside a cost area sees the whole of that area and out onto
  cheaper ground, but not into ground that costs more: it skips and cuts
  corners there as it does on ordinary ground, and is not held up by standing
  on dear ground. With no cost area on the mesh a follower behaves as it did
  before: the recorded fingerprints did not change. A route's own shortcut is
  stricter, over ordinary ground only, because it must never cost more than
  the corners it drops; a follower has no price to keep. What else a follower
  looks at, the sight check of its next corner and the walks that tell a cut
  route, treats the ground as ordinary, so a cost area never cuts a route and
  never stops a unit.
- **Nothing else reads it.** `line_of_sight`, `cast`, `move_along`, `Mover`,
  spots, going home, and the steering of followers and crowds treat ground that
  costs more as ordinary ground. A cost area is not a wall: a unit that steers
  round another, or is pushed, can walk onto it.
- **Laying a cost area under a crowd.** Call `Crowd::obstacles_changed` after
  any edit of the obstacles, cost areas included. A cost area makes no wall,
  but it cuts the polygons under it into pieces, and a wall that runs beside
  it is then reported in stretches that end at its border: the same wall, cut
  in other places. A crowd keeps nothing else that depends on how the ground is
  cut (a unit's place, home and spot are polygon ids and points, and a
  `Follow` keeps points of its own route), but it keeps these lists of walls,
  and takes the nearest `max_walls` of the stretches in them.
- **By height.** On a mesh with heights, an obstacle laid with `add_obstacle`
  cuts every surface it lies over: a crate on a road cuts the deck over the
  road too. `add_obstacle_between(corners, kind, low, high)` (`add_between` in
  an edit) gives the obstacle a bottom and a top, in millimetres, and lays it
  only on the polygons whose ground under the shape is in that range. For each
  polygon, take the part of the polygon as built that lies under the shape, and
  read the height of the ground at each corner of that part: the obstacle is
  laid on the polygon if the least of them is at most `high` and the greatest
  at least `low`, both ends included. The polygon is judged as built, never by
  the pieces other obstacles have left of it, so the ground still depends only
  on which obstacles are down. A ramp that the shape lies over only in part is
  judged by that part and not by the whole ramp. Give a range that reaches down
  to the ground the obstacle stands on, or a little below it: a bottom one
  millimetre over the ground misses it. A polygon that is not flat is judged at
  the corners of the part only. A `low` above `high` is refused with
  `MeshError::HeightsOutOfOrder`, after the other checks of `add`, and nothing
  is laid. A mesh with no heights does not read the range: there the obstacle
  is laid exactly as `add_obstacle` lays it. Obstacles laid with `add_obstacle`
  are as they were: the recorded fingerprints did not change.
- **Per unit class.** Lay an obstacle on the mesh of every class that cannot
  cross it, grown by that class's clearance, and leave it off the meshes of
  classes that crush it.
- **Cheap to change.** Only the polygons under an obstacle are cut again, and
  only those and their neighbours are joined up again. The islands are
  brought up to date from those polygons too, unless the change splits or
  joins islands, or makes or removes one. Then every piece of the mesh is
  numbered again, which on a large map makes the change about seven times as
  slow. Change many at once through `edit_obstacles`, which does that work
  once.
- **What cost areas cost.** In the timing example a cost area goes on or off
  in the time an `Avoid` obstacle takes, and 300 are laid in one edit over 600
  obstacles in about 2 ms. Routes among the 600 obstacles and the 300 cost
  areas take about 1.4 times as long between far points, and about 1.3 times
  as long between near ones, as routes among the obstacles alone: there is
  more ground to search, and fewer routes are straight. Pricing the search
  also made routes on ground with no cost area a little slower than they were
  before there were costs: the same routes take 2.3 to 2.9 per cent more
  instructions (counted on plain ground, among 600 obstacles and on generated
  ground), all of it in the two places that read a cost. The lines of the
  example moved by more than that, 0 to 7 per cent, because the machine was
  busy when they were timed.
- **Wedges thinner than a millimetre.** A side of an obstacle is cut along
  its whole line, so it can leave a wedge of ground narrower than a millimetre
  and many metres long, and another obstacle can lie across its thin end.
  Where a side of that one crosses the wedge, the two crossings can round to
  one point, and no whole millimetres hold the part past the side. If the wedge
  reaches more than a millimetre into a `Blocked` obstacle, that whole part
  goes: it is not ground (see Limits for what goes with it).
- **No ground lost to rounding.** Where two sides pass within a millimetre or
  two of each other's corners, rounding can leave a piece of the ground with a
  corner that folds back. A piece is read by the whole line of each of its
  edges, so a fold a few millimetres long could take metres of open ground out
  of it: no unit could be put there or routed to there. Such a corner is
  dropped once the fold reaches 8 mm.
- **No wall where no obstacle stands.** The ground is cut along the whole
  line of each side, so two cuts, or a cut and an edge of the mesh, can run
  within a millimetre of each other: two buildings with their sides all but in
  line, or a side whose line passes along the edge between two polygons.
  Rounding can then leave nothing between the ground on its two sides, under
  two names. It is one ground all the same where the two, as cut, are no more
  than 2 mm apart: a unit, a sight and a route pass there, except within about
  1 mm of a `Blocked` obstacle.
- **The same everywhere.** Obstacle ids are handed out in order and never
  reused, and the ground depends only on which obstacles are down, not on the
  order they came and went in.

## Moving units

A route says where to go; a unit still has to get there. `Mover` is a unit's
body on the ground and `Follow` is its route. A game calls three things each
tick for each unit that is on its way, and nothing else is needed:

```rust
use vignav::{Angle, Follow, FollowSettings, Kinematics, Mover, Status};

// On the mesh, `start` and `goal` of the first example, with the building gone.
let path = mesh.find_path(start, goal, 500)?;

// A unit of half a metre's radius, on a game that ticks 20 times a second:
// 5 m/s at most, speeding up by 5 m/s each second, braking by 10 m/s each
// second, turning 6 rad/s at most.
let limits = Kinematics::per_second(500, 5_000, 5_000, 10_000, 6_000, 20);
let settings = FollowSettings::default();

let mut mover = Mover::new(mesh.nearest(start, 0).ok_or("off the mesh")?, Angle::ZERO);
let mut follow = Follow::new(path);

for tick in 0..400 {
    let want = follow.want(&mover, &limits); // where it would like to go
    mover.step(&mesh, &limits, want); // where it can get to
    match follow.update(&mesh, &mover, &settings, tick) {
        Some(Status::NeedsRoute | Status::Stalled) => {
            // Left the route, or stuck: plan a new route from `mover.at`,
            // the unit's own place, with `find_path_between`, and follow it.
        }
        Some(Status::Arrived) => break,
        _ => {}
    }
}
assert_eq!(follow.status(), Status::Arrived);
```

- **Units.** Positions are millimetres, as everywhere. Speeds and velocities
  are micrometres a tick, so a slow unit or a gentle acceleration loses
  nothing to rounding; `Kinematics::per_second` turns a game's per-second
  values into them. A `Mover` keeps the micrometres a millimetre position
  cannot hold. Angles are `Angle`, 2^32 to a turn, 0 along +x and
  counter-clockwise, from an integer sine table: no floats and no platform
  sine.
- **Turning.** A unit turns by at most `turn` a tick, and its kind says what
  its speed does while it turns. With `Turning::Slowing`, the default, it
  slows while the turn it still has to make is large, and does not move at all
  while it is more than a quarter turn off the way it wants to go. It turns on
  the spot. A kind can opt in to `Turning::Driving { pivot }` with
  `Kinematics::driving(pivot)`, as in
  `Kinematics::per_second(3500, 9000, 4500, 9000, 1820, 20).driving(Angle::HALF)`.
  Such a unit keeps its speed while it turns, so it drives an arc of radius
  speed ÷ turn rate. It stands to turn on the spot only while the turn it still
  has to make is more than `pivot`, braking to a stop by no more than `brake`
  a tick. A pivot of a half turn never stands. `Follow` slows a driving unit
  only as much as its arc needs (see Driving units below), and a crowd slows
  one whose nose is not yet clear of another unit (see Units that drive under
  Crowds).
- **Walls.** `move_along` stops a unit at a wall and slides what is left of
  the move along it. `cast` is the same walk without the slide, and gives the
  point of impact and the wall that was hit. A walk can leave the ground at a
  corner, where several edges meet. If it runs along a wall on from there, to
  within a millimetre, that is the wall it hits and slides along, so a unit
  follows a wall from the point where it bends, on any slant. A walk from a
  point a hair off a thin wedge of ground does not run on past the wedge's
  point: it stops on the ground. Past such a point rounding can still put a
  stop or a slide off the ground, where nothing could move again: such a move
  is not taken, and the unit stays where it started. `walls_near` lists the
  walls round a point for steering that has to look at them.
- **Routes.** `Follow` heads for the next corner of a route, or for the point
  of the leg a little ahead of the unit when it is near the leg, so that it
  stays on a route that grazes a wall. It slows to stop on the goal, and for
  corners by how sharp they are: it takes a unit that slows for its turns round
  a corner at no more than its top speed times the cosine of the turn, which is
  nothing for a quarter turn or more. It skips corners that are already in
  sight, passes those it is near, and checks that the next corner is in sight
  every few ticks. Corners are skipped and passed by a sight that does not step
  up onto dearer ground, so a follower does not cut a corner over a cost area
  that its route went round (see Obstacles). `FollowSettings` has the reaches
  and the tick counts.
- **Driving units.** `Follow` slows a unit whose kind drives through its turns
  (`Turning::Driving`) only as much as the arc it drives needs, by three rules.
  The unit takes a corner at no more than the speed whose arc, for the angle of
  the corner, stays within its own radius of the corner. It goes no faster than
  lets it reach the point it heads for on the circle it turns in; this rule
  holds on the straight walk home of a crowd's unit too. When the follower
  steers for the goal and the unit is nearer to it than its turning radius at
  top speed, a third rule takes the place of the second: the unit is slowed for
  a turn as a slowing unit is, to its speed times the cosine of the turn that
  is left, and no less than 1 mm a tick, so that it goes on turning. A unit
  that kept its speed there could go round a goal that lies inside its turning
  circle.
- **Turning about and `stall_ticks`.** A unit that turns about gets no nearer
  its goal while it turns. A half turn of the large unit of the tests takes 35
  ticks, and the default `stall_ticks` is 40: sent back the way it came at top
  speed, that unit, slowing for its turns, is reported `Stalled`.
  `FollowSettings::with_turn_time(&limits)` adds the ticks of a half turn to
  `stall_ticks` (11, 10 and 35 for the three kinds of unit of the tests), and
  nothing for a unit whose `turn` is 0.
- **Lone driving units, measured.** Three kinds of unit, 0.5, 2 and 3.5 m in
  radius with turning radii of 0.83, 1.35 and 4.95 m at top speed, with a pivot
  of a half turn, beside the same units slowing for their turns. Each follows
  with the distances of `CrowdSettings::for_radius` for its radius, and a
  `stall_ticks` of 40 and the time of a half turn. None stood for a tick on a
  U-turn, on 300 routes a kind across the town of seed 1 of the tests, or, for
  the unit of 0.5 m, on 360 routes across random maps, where the slowing units
  stood for 372, 326 and 1,414 ticks in the town and for 364 on the random
  maps. Across the town the driving units took 528,646, 299,299 and 297,988
  ticks, against 529,356, 300,409 and 298,832. A wall held them (a tick on
  which a unit goes less than 99 per cent of its speed) on 492, 465 and 592
  ticks there, against 452, 442 and 300, the longest run of the large unit 27
  ticks against 15, and on 584 ticks on the random maps against 526. A U-turn
  at speed takes them 1.86, 1.92 and 1.84 turning radii to the side, against
  1.03, 1.54 and 0.56: 9.1 m for the large unit, against 2.8 m. The latest
  arrival of the large unit from 96 starts round its goal is 50 ticks over the
  time at top speed, against 40. A pivot of 15 degrees is slower than slowing
  for turns, because the unit stands where a slowing one creeps forward: by up
  to 12 per cent in a U-turn, by 3.2 per cent over the town routes for the
  large unit, and, where the trips are short, from the 96 starts round a goal,
  by 13.7, 6.7 and 15.5 per cent for the three kinds over all the starts
  together (the latest arrival is 8.5, 4.2 and 8.3 per cent later).
- **Cut routes.** At a sight check at which the corner is not in sight and the
  unit is within `lost_reach` of its route, `Follow` looks, by straight walks
  over the ground and with no search, for a way that leads to the corner and
  for a way that is cut. There are two ways. By the *anchor*, the place where
  the unit last saw the corner: if the corner is no longer in sight from there,
  the way is cut; if it is, and a straight walk leads from the unit to the
  anchor over any ground, the way leads; if no walk does, the unit cannot
  tell. By the *route*: a straight walk from the unit to the last corner it
  passed, over any ground (if none leads, the unit cannot tell), and then
  along each leg of the route to the corner over ordinary ground. If every leg
  can be walked the way leads. A leg that cannot be walked is cut, but only if
  the unit has passed a corner of its route: on the first stretch, nothing
  shows that the leg was ever open (a route may be made with a first leg that
  cannot be walked, and a unit may stand where its route begins), and the unit
  cannot tell until it has seen its point, when the anchor speaks. (So a route
  that has just been made is not called cut again at once.) The unit says
  `NeedsRoute` if no way leads and one is cut: a wall laid across the leg
  it is on, say, or across the next. A unit that cannot tell goes on as it
  would without the test: it steers for the corner, slides along walls, and
  says `Stalled` if that gets it nowhere. The walks are made at every such
  check, and nothing is kept between checks but the anchor, which is forgotten
  when the corner the unit steers for changes. A walk over more than 2048
  pieces of ground gives up, and counts as one that arrives: a route is not
  called cut for what no walk could see. Steering is the same with or without
  the test; it only adds the one `NeedsRoute`.
- **Levels.** On a mesh with heights, `Path::heights` holds the height of the
  ground at each point of a route, on the surface the route is on there. On a
  mesh with none it is empty. `Follow::new(path)` keeps the heights of the
  path. `Follow::through(points)` has none, and `Follow::through_at(points,
  heights)` takes them for a route from another planner. `new` and
  `through_at` panic if the heights are not one for each point, or none. Two
  places are on different levels when their heights differ by more than
  `FollowSettings::level_gap` (2 m by default, and a negative value is taken
  as 0) plus their distance on the plan. A follower that has heights, on a
  mesh that has them, sees a point only by a straight walk that arrives on the
  point's level, and a walk that reaches the surface under or over the point
  goes on. It passes a corner only on the corner's level, and arrives at the
  goal only on the goal's level, as well as near it. The walks that test a cut
  route arrive on the level of each point too. How near the unit is to its
  route (`lost_reach`), its progress (`stall_progress`) and where it steers
  (`want`) are still judged by the plan. A route with no heights, or a mesh
  with none, is judged by the plan as it always was. A follower judges and does
  not move the unit. A `Mover` goes over the links of the polygon it is on, so
  a unit that comes to a corner that several surfaces share on the wrong one
  stays on it. The foot of a ramp that lies flush against the plaza beside it,
  with a wall of no thickness between, is such a corner (see One point, two
  polygons under Limits). A unit that comes to it on the plaza goes on under
  the platform, and a follower with heights does not say `Arrived` under its
  goal there. It says `Stalled`. A mesh shrunk by the radius of its unit has
  no such wall.
- **Cost.** Each call is cheap enough for every unit on every tick: see the
  timing example.

### Crowds

A game that moves many units does not call those three things itself. It adds
each unit to a `Crowd`, gives it a route, and calls `tick` once a tick; the
crowd steps every unit and says what happened:

```rust
use vignav::{AgentSpec, Crowd, CrowdSettings, Event, Follow};

// With `limits` as above, and `left` and `right` two places on the mesh.
let mut crowd = Crowd::new(CrowdSettings::default());
let unit = AgentSpec { layer: 0, limits, weight: 1 };
let a = crowd.add(unit, mesh.nearest(left, 0).ok_or("off the mesh")?, Angle::ZERO);
let b = crowd.add(unit, mesh.nearest(right, 0).ok_or("off the mesh")?, Angle::HALF);
crowd.set_route(a, Follow::new(mesh.find_path(left, right, 500)?));
crowd.set_route(b, Follow::new(mesh.find_path(right, left, 500)?));

let mut events = Vec::new();
for _ in 0..200 {
    crowd.tick(&[&mesh], &mut events);
    for event in &events {
        match event {
            Event::Arrived(id) => { /* done: give it the next order */ }
            Event::Stalled(id) | Event::NeedsRoute(id) => {
                // Plan again from the unit's own place, `crowd.agent(id)`'s
                // `at`, with `find_path_between`.
            }
            Event::Corner { .. } | Event::GroupArrived(_) => {}
        }
    }
}
```

One tick goes in this order. Every decision in steps 2 to 4 reads what the
units were at the start of it, so the order in which the units are visited, or
given routes, changes nothing there. The order in which they were added does,
a little: it makes the ids, and an id sets the ticks on which a unit checks its
sight (`follow.sight_every`, step 7) and fetches its walls (`wall_refresh`,
step 3), and settles ties between units at exactly the same distance (step 2),
in exactly the same place, or with weights whose shares of a push add up to 9
eighths, such as 7 and 9 (step 6). Two steps also depend on the order in which
the units are visited, 1 and 7:

1. **Snapshot.** Each unit at rest decides whether it is going home (see
   Going home below); one that stands firm does not (Standing firm below).
   Each unit counts the ticks it has been at rest. Units that are going home
   and getting nowhere then swap homes with mates (Swapping homes below). They
   are taken in ascending id order, and a unit that swapped takes no other swap
   that tick: this is the one step that depends on the order of the units. Then
   each unit's position (to the micrometre), velocity, radius, weight, side,
   whether it stands firm, how long it has been at rest, and whether it is on
   its way: it has a route and the route is `Moving`, or it is going home, and
   whether a unit on a route is getting nowhere (Closing up, under Groups). With
   `wait_ticks` above 0, also, for
   each unit that has a `Moving` route, the vector from the unit to the corner
   it steers for.
2. **Neighbours.** Units are sorted into a grid of cells by counting sort, no
   hashing. A unit on its way looks at the nearest `max_neighbours` (6) units
   within `reach` (8 m), ties by id. A unit at rest looks too if a unit on its
   way has it among those, and otherwise stands still. Before it picks its
   nearest, it leaves out every unit of another side but one that stands firm
   and one that has been at rest longer than it (Sides below). A unit that waits
   to go home counts the ticks that no unit on its way has been near it.
3. **Walls.** A unit keeps the walls within `wall_reach` (6 m) of it, and
   fetches them again after it has moved a quarter of that, every
   `wall_refresh` (16) ticks, and after `obstacles_changed` or `place`. It
   looks at the nearest `max_walls` (8) of them.
4. **Choose.** The route says what the unit wants and how far it has to go, and
   `avoid::choose` picks the velocity that costs least among a fixed set of
   samples: the wish, a stop, the current velocity, 16 directions at two
   speeds, and eight more round the best of those. A sample costs its distance
   from the wish (2000), from the current velocity (750), a charge for passing
   on the left (750), and a charge for how soon it would touch something
   (2500), in thousandths. The costs are those of Mononen's Detour crowd; the
   "touch" is a velocity obstacle, shared between the two units by weight. Two
   things are added to Detour's method. A touch that is later than the unit
   would stop, at the end of its route, is not counted, so a goal that touches
   a unit at rest can be reached. And a unit that has been held up (slower than
   an eighth of its top speed on its way) pays up to 4000 more for standing
   still, over 20 ticks, so that two units that each wait for the other to
   move, because standing still costs nothing, go round each other in the end.
   A unit at rest that a unit on its way has among its neighbours chooses too,
   with a wish to stand still, and takes its share of the avoidance by weight:
   it gives way to units of its own side. A unit that stands firm does not: its
   velocity is zero, and a unit that chooses takes the whole of the avoidance
   against it. So does a unit on its way against a unit at rest of another side,
   and a unit at rest against one of another side that it keeps in view. Units
   on their way choose first, and what they choose does not depend on what the
   units at rest choose. For a unit that drives through its turns the velocity
   chosen may then be slowed (Units that drive, below). With `wait_ticks` above
   0, a unit on its way also decides, from the neighbours it has just looked at,
   whether it is held up by a unit ahead (Waiting, below).
5. **Step.** Each unit takes a `Mover::step` toward its chosen velocity, within
   its speed, acceleration and turn rate.
6. **Separation.** Units that still overlap are pushed apart along the line
   between their centres, by half the overlap a tick (`stiffness`), shared by
   weight: the lighter unit moves more. A unit that stands to the other, one
   that stands firm or one at rest against one of another side, takes none of
   the push, and the other takes all of it; of two that stand to each other,
   the one that has been at rest longer takes none, and two that have been at
   rest as long share it (Standing firm and Sides below). Where none of that
   settles it, a member of a group that has arrived takes none of the push of a
   mate that has not (see Groups). The pushes are summed and applied once per
   unit, so the order of the pairs does not matter.
7. **Update.** Each route looks at where its unit got to, and the crowd emits
   `Corner`, `Arrived`, `Stalled` and `NeedsRoute` events, in id order. A tick
   without progress in which a unit was held up in step 4 is not counted toward
   a stall, up to `wait_ticks` of them since the unit last made progress. With
   `spot_swap_after` above 0, a member of a group that is on its way and has
   got no nearer its spot for that many ticks, or would report `Stalled`,
   first tries to swap spots with a mate that has arrived (Swapping spots
   below), and says nothing if it does. Members are taken in ascending id
   order, each reading the crowd as the members before it left it, and a mate
   that swapped is taken by no other that tick: this is the other step that
   depends on the order of the units. With `beside_reach` above 0, a unit that
   would then report `Stalled` may instead arrive where it stands, and with
   `beside_after` above 0 so may a unit that is still on its way and has got no
   nearer for that many ticks (Arriving beside under Groups). With `retries`
   above 0, a unit that would still report `Stalled` or `NeedsRoute` may
   instead be given a route by the crowd (Trying again under Groups).
8. **Groups.** A group whose members have all arrived emits `GroupArrived`, after
   the events of the units, in ascending group order, and is dissolved.
9. **Closing up.** With `close_up_every` above 0, a group that was done in this
   tick, or whose next pairing falls in it, has its members paired with its
   spots again (Closing up under Groups). It reads the units as they are after
   step 8, their places and whether they stand, and sets the homes that step 1
   of the next tick reads. It says nothing. Groups are taken in the order in
   which they were done.

- **Weights.** Where neither of two units stands to the other (Sides below), a
  unit of weight `w_A` takes `8 · w_B / (w_A + w_B)` eighths of the avoiding in
  a meeting with a unit of weight `w_B`. Equal weights share
  it evenly, which is reciprocal velocity obstacles; a tank (100) meeting an
  infantryman (1) takes none of it and the infantryman takes all. A unit at
  rest has its weight like any other, so it gives way to its own side as much
  as a moving unit of the same weight does; a game that wants one to hold its
  place tells it to stand firm (next). One that is not told goes back to its
  place when it is quiet (Going home, below). `Neighbour::standing`, for a game
  that calls `avoid::choose` itself, takes a neighbour as immovable; the crowd
  sets it for a unit that stands firm, for a unit at rest of another side, and
  for the units at rest in their places that a unit going home passes (a member
  that has stopped trying to get home counts as one: see Going home).
- **Standing firm.** A unit that fires, builds or is rooted should stay where
  it is. `Crowd::set_firm` tells a unit to stand firm and releases it, and
  `Crowd::is_firm` reads what was set. The unit stands firm while it was told
  to and is not on a route that is `Moving`: it has arrived, been stopped or
  never been sent, or it has reported `Stalled` or `NeedsRoute`. Then:
  - it makes room for nobody: its velocity is zero (one that still has speed
    brakes to a halt), and a unit that chooses takes the whole of the avoidance
    against it;
  - it takes none of a push, and the other unit takes all of it. Of two units
    that stand firm and overlap, the one that has been at rest longer takes
    none, and two that have been at rest as long share the push by weight. The
    same goes for a firm unit and a unit of another side at rest (Sides, next).
    The count is of ticks in which a unit is neither on a `Moving` route nor
    going home, and `place` starts it again: a unit that the game puts somewhere
    is the newcomer there;
  - it does not walk home, and one that was walking home stops. It keeps its
    home, and once it is released it goes there, if it is away;
  - no unit sets out for a home that it is on (see Going home under Groups);
  - it is not taken as a mate for a swap of homes or of spots.

  The flag has no effect on the way: a unit that is sent goes as any unit does,
  and stands firm again where it comes to rest. The units that walk into it
  fare as they would against a unit a hundred times their weight: in the 138
  scenes of the `firm` tests, walkers of weight 1 and the units in their way
  take the same places at every tick whether those are of weight 1 and told to
  stand firm or of weight 100. The flag says it outright, holds against a unit
  of any weight, and is set and cleared without changing the unit's weight. One
  thing a weight does not do: a unit waits for a home that a firm unit is on,
  and sets out for one that a heavy unit of its own side is on. With
  no unit told to stand firm and every unit on one side, a crowd runs bit for
  bit as it did before there were the two calls. A unit that stands firm is not
  a wall, and routes know nothing of it: see Standing firm in Limits.
- **Sides.** A unit should make way for its own army and not for the enemy's.
  `Crowd::set_side` puts a unit on a side, a `u16`, and `Crowd::side` reads it;
  a unit that was never told is on side 0. Two units are of one side when the
  numbers are equal, so a game gives allied players one number. A unit at rest
  makes room for units of its own side only. A unit is at rest when it is
  neither on a route that is `Moving` nor going home. To a unit of another side
  that is on its way or going home, a unit at rest is what a unit that stands
  firm is:
  - it does not make room for it, and the other takes the whole of the
    avoidance against it, and goes round;
  - it takes none of a push from it, and the other takes all of it;
  - the other, pushed off its home, does not set out for it while this one is
    on it and stays there (see Going home under Groups).

  A unit stands to another when it will not make room for it: it stands firm,
  or it is at rest and the other is of another side. Of two units that stand to
  each other and overlap, as two units of two sides at rest do, the one that
  has been at rest longer takes none of the push, so the newcomer is the one
  that moves; two that have been at rest as long share it by weight.

  A unit at rest that makes way for its own goes by the same rule. Of the units
  of other sides it keeps in view those that will not move for it, one that
  stands firm and one that has been at rest longer than it, and goes round
  them, taking the whole of the avoidance. It leaves all others of other sides
  out before it picks its nearest `max_neighbours`, so they use up none of
  those. Two units of two sides at rest as long keep neither in view.

  Sides change nothing else. Units on their way avoid each other and push each
  other by weight whatever their sides, and units of one side are to each other
  as units are with no sides set. A unit at rest is not firm for being at rest:
  it gives way to its own side and goes home when it is quiet. With every unit
  on one side, whatever its number, a crowd runs bit for bit as it does with
  none set.

  A unit at rest differs from a firm unit in what it does itself: it can make
  way, for its own side, and its count of ticks at rest goes on while it
  does. So a unit that steps aside for its own can move a unit of another side
  that came to rest after it did: that one keeps it in view and
  gets out of its way, although it is of another side, or takes the push.
- **New limits.** A game can slow a unit or speed it up while it lives.
  `Crowd::set_limits` gives a unit new `Kinematics`, and the unit moves by them
  from the next tick. It keeps its route, its group, its spot, its home, its
  side, whether it stands firm and the ticks it has counted. Limits that are
  the same as before change nothing at all. The call returns `false` for a unit
  that is not in the crowd. It also returns `false`, and changes nothing, for a
  new radius. A radius belongs to the unit's layer and to the spots of its
  group. A game that changes it removes the unit and adds it again.
  - A group goes at the speed of its slowest member. So a slowed member can
    slow its whole group. When the slowest is made faster, the group goes at
    the speed of the member that is slowest then.
  - A unit keeps the speed it has and changes it by its new `accel` and
    `brake`. So a slowed unit brakes at its `brake` and does not jump to its
    new speed. With a `brake` of 0 it does not slow at all.
  - The crowd waits the same number of ticks before it gives up on a unit. So a
    unit that is slowed to a crawl can report `Stalled`, as a unit that was
    added that slow would.
- **Routes round units that stand.** VigNav lays no obstacle for a unit that
  stands, and its routes know nothing of units; nor do the spots of
  `spots_round` (Spots under Groups has what keeps spots off them). A game that
  wants routes to go round such units lays an `Avoid` area under each: with
  `add_obstacle` (`edit_obstacles` for several) when the unit comes to rest,
  taken off with `remove_obstacle` when the unit is sent or removed, and
  `Crowd::obstacles_changed` after either. The tests use a square whose edges
  are 5 radii of the units long, centred on the unit. The area is part of the
  mesh: every route found on that mesh goes round it, of every side, also of
  the unit's own side, for which the unit would have made way unless it stands
  firm; and a route found before is not changed. What it gives, and what it does
  not, is under Standing firm and Groups among units that stand in Limits. A
  goal under such an area is not on ordinary ground, so `find_path_toward` needs
  a reach that gets to ordinary ground from it (see there).
- **The right.** A sample to the left of the wish costs more than one to the
  right, so units that meet head on both go right, and do not take it in turns
  to dodge. The wall term counts the time to a wall four times over, where
  Detour counts it twice, so that a unit does not trade a neighbour for the
  wall beside it.
- **Units that drive.** A velocity is judged as if the unit could take it at
  once. A unit whose kind drives through its turns (`Turning::Driving`; see
  Turning under Moving units) cannot: its nose lags the choice, and until it
  has come round the unit goes where its nose points, at its speed. So once
  `avoid::choose` has chosen a velocity for such a unit, it looks along the
  heading the unit will have after this tick's turn. If at the chosen speed the
  unit would touch another unit there sooner than it can stop, it takes the
  chosen direction at that speed times the cosine of the turn left, as a unit
  that slows for its turns does, and at no less than 1 mm a tick, so that its
  nose goes on coming round. The choice stands if the nose reaches the chosen
  direction within the tick, or if the turn left is more than the unit's pivot
  (the unit stands anyway), or if its `brake` is 0. The rule looks at other
  units, not at walls, and it keeps no state. A unit that slows for its turns
  takes the velocity chosen.

  The velocity wanted follows the nose too: a follower asks for less speed the
  further the nose is off the way, and that changes what the choice weighs. So
  the choice at one heading can turn the nose to a heading at which the choice
  turns it back, and the unit can stand and turn to and fro for good, say by
  the corner of a building, a few centimetres from a point of its route. A
  crowd breaks this. A turn to a velocity that stays the same goes one way
  only, for a half turn at most. So the crowd counts, for a unit on its way or
  going home, the ticks that it stands and turns, and notes whether it has
  turned back. It forgets both when the unit comes to rest, or is going again:
  at an eighth of its top speed or more, and held up no longer. A unit with no
  neighbour that has turned back, and any unit that has turned for more than
  the ticks of a half turn and `avoid.patience` (20) together, weighs the
  velocities as if its nose were on the way already. Where the velocity wanted
  wins, it still asks for no more speed than its nose allows. Measured once,
  with a harness that is not in the repository, with the settings of
  `for_groups`, on one unit alone sent round the corner of a building from 1 cm
  to 5 m off, most with a second building by it, with pivots of 1 to 180
  degrees and turn rates of 0.5 to 6 rad/s: without this, 2,083 of 22,242 stood
  and turned for 15 s or more, and with it none did; and of 3,058 units going
  home past the corner, 2,948 got there without it and 3,022 with it.

  The figures below are for the five crowd runs of the `random` tests (40 units
  on a map, open ground and mazes), with every unit slowing and then every unit
  driving. Those on 12 maps a run are what the `turning_crowds` tests measure.
  Those on 36 maps a run were measured once, with a harness that is not in the
  repository. A pair is 50 or 100 mm deep if its two units stayed at least that
  far inside each other for 11 ticks running.

  | | Slowing | Driving, pivot of a half turn | Driving, pivot of a quarter turn |
  |---|---|---|---|
  | 12 maps: units that arrive | 1760 | 1836 | 1767 |
  | 12 maps: new routes given | 542 | 445 | 521 |
  | 12 maps: pairs 50 mm / 100 mm deep | 4 / 0 | 4 / 0 | 1 / 0 |
  | 36 maps: units that arrive | 4130 | 4264 | 4162 |
  | 36 maps: new routes given | 1473 | 1244 | 1380 |
  | 36 maps: pairs 50 mm / 100 mm deep | 5 / 1 | 7 / 1 | 3 / 2 |

  Without the rule driving units run into each other: measured once on the 36
  maps with the rule switched off, with a pivot of a half turn, 14 pairs were
  100 mm deep and 57 were 50 mm deep, against 1 and 7 with the rule.

  One figure is worse with driving units. On the 36 maps a pair was 100 mm
  deep, for 11 ticks running or not, on 868 ticks with a pivot of a half turn
  and on 761 with a quarter turn, against 191 for slowing units. Most of them
  are one pair of units half a gap wide that stays stuck in one maze: 603 of
  the 868 and 599 of the 761.
- **Waiting.** A unit that gets no `stall_progress` (500 mm) nearer its goal in
  `stall_ticks` (100 in a crowd) reports `Stalled` and stops. In a queue that
  is wrong: the units at the back stand still because the units in front have
  not gone yet, and each that reports is then in the way, and is planned the
  same route again. `CrowdSettings::wait_ticks` lets a unit leave such ticks
  out of the count. It is 0 by default, which is off, and a crowd with 0 runs
  exactly as it did before there was the setting. Above 0, a tick in which a
  unit on a `Moving` route makes no progress does not count toward its stall
  if the unit is held up in it, and only while fewer than `wait_ticks` such
  ticks have been spent since the unit last made progress (`stall_progress`
  nearer than ever); any other tick counts as before. A unit is held up in a
  tick when one of its neighbours of that tick (the nearest `max_neighbours`
  within `reach`, as at the start of the tick) fits all three of:
  - on its way: it has a route that is `Moving`. A unit at rest, going home,
    arrived or stalled is not;
  - ahead: the vector from the unit to it, `d`, and the vector from the unit to
    the point its route steers for, `t`, have `d · t > 0`; it is in the way, no
    more than the two radii together to one side of the line to that point
    (`|d × t| <= (r + r') · |t|`); and the two centres are no more than twice
    the two radii together apart;
  - going the unit's way: the vector from it to the point that its own route
    steers for, `t'`, has `t · t' > 0`. Whether it moves is no part of this, so
    a queue that stands still before a door waits, but two units that meet head
    on, each ahead of the other, go opposite ways, and neither waits for the
    other.

  It reads the snapshot of the tick and the unit's own route in exact integer
  arithmetic, so the order of the units changes nothing. A queue whose head is
  really stuck reports from the head back: the head is held up by nobody that
  goes its way, so it reports after `stall_ticks` as before, and stops, the
  unit behind it then counts its ticks as before, and so on, and no unit
  reports later than `wait_ticks + stall_ticks` ticks after it last made
  progress. Two columns that meet in a lane one unit wide still report, the two
  fronts at the same tick as with no waiting. `reach` limits how far it
  looks: the default 8 m is twice the two radii of units 2 m in radius, so for
  wider units the test reaches less far than that.
- **Levels.** On a mesh with heights, a crowd keeps two levels apart by the rule
  that a `Follow` keeps (see Levels under Moving units): two places are on
  different levels when their heights differ by more than `follow.level_gap` (2
  m by default, and a negative value is taken as 0) plus their distance on the
  plan. `follow.level_gap` is the crowd's one number for levels, and
  `for_radius` does not scale it. The height of a unit is the height of the
  ground under it. A unit on a mesh with no heights is on the same level as
  every unit, so a crowd on meshes with none runs bit for bit as it did, and a
  mesh whose heights are all 0 has one level and gives the run of a mesh with
  none. The test reads the heights of the two units first and compares them,
  and works out their distance only for a pair whose heights differ by more
  than the gap.
  - *Neighbours.* A unit on another level is not a neighbour: it is not steered
    round, does not take one of the `max_neighbours`, does not make a unit at
    rest give way, and does not hold a unit up (see Waiting).
  - *Quiet.* A unit on its way on another level is not traffic for a unit that
    waits to go home. A unit under a deck is not kept waiting by the units that
    cross the deck.
  - *Pushes.* Units on different levels are not pushed apart. Their heights are
    read again after the units have moved, and only for pairs that overlap on the
    plan.
  - *Walls.* A unit gets the walls on its level. Each stretch of wall is judged
    at its point nearest the unit on the plan, at the height of the ground of
    the polygon that the wall bounds: it is on the unit's level if that height
    and the unit's differ by no more than the gap plus the distance from the
    unit to that point. A unit on a plaza is given neither side of a ramp that
    climbs over it (1 m from the unit on the plan and 4.2 m over it, in the
    tests), and none of the walls of the platform at the top. A unit on the ramp
    has both its sides. A list is judged at the level the unit had when it was
    fetched. `walls_near` and `walls_near_into` still judge by the plan.
  - *Homes.* A home keeps the height of the ground it was set on. A unit is at
    home only on that level: within `home_reach` on the plan is not enough. It
    goes home only by a straight walk that arrives on the home's level. A unit
    under its home is away from it, waits, and has no way up in sight, so it
    does not go and does not settle. `Crowd::home` still gives the point.
  - *Members of a group.* See One route, one speed, under Groups.
- **Distances and the size of a unit.** The distances of
  `CrowdSettings::default()` suit units about half a metre in radius.
  `CrowdSettings::for_radius(radius)` is the default with four of them made to
  fit a bigger unit, the four that say where a unit's body is against a point
  of its route or its home: `follow.corner_reach` (500 mm), how near a corner
  counts as passed; `follow.arrive_reach` (100 mm), how near the goal counts as
  arrived; `follow.lost_reach` (6 m), how far from its route a unit is lost;
  and `home_reach` (300 mm), how far from its home a unit at rest may be
  before it goes back (one that stands firm does not go, nor does a member that
  has stopped trying: see Going home). Each is the default
  times `radius / 500`, in whole numbers, rounded down, never below the default
  and never over `Coord::MAX`: `for_radius(500)` is the default, so is any
  radius below 500, and `for_radius(3500)` gives 3500 mm, 700 mm, 42 000 mm and
  2100 mm. Everything else is the default's: `reach` (8 m), `wall_reach` (6 m),
  `home_quiet_reach` (4 m), `follow.stall_progress` (500 mm) and
  `follow.level_gap` (2 m), which are distances too (`follow.level_gap` is a
  height between surfaces, not the size of a unit), and every count, time,
  `stiffness` and the whole of `avoid` (`avoid.comfort`, whose default is 0,
  stays 0). `beside_reach` and `beside_early_reach` stay 0 too, as
  `wait_ticks`, `spot_swap_after`, `beside_after`, `retries`, `retry_cap`,
  `close_up_every` and `close_up_times` do: `for_groups` is `for_radius` with
  these turned on (see Groups).

  The other four are left alone because scaling them too was measured and made
  things worse. On the generated towns of the tests (60 units of 2 m and 3.5 m
  across each of three towns, 180 units in all, with a new route for each unit
  that reports), with the defaults 157 units arrived and 591 new routes were
  needed; with all eight distances seven times as long 142 arrived and 1141
  new routes were needed; with the four above alone 164 arrived and 524 new
  routes were needed (measured before `wait_ticks` and `spot_swap_after` were
  added, with both off). Scaling `reach` and `follow.stall_progress` did the
  harm. A `reach` of 56 m is how far a unit looks for neighbours, though it
  still takes only the nearest `max_neighbours`; and a `follow.stall_progress`
  of 3.5 m is the progress that a unit must make in `stall_ticks` (100 in a
  crowd) ticks if it is not to be called stalled. `wall_reach` and
  `home_quiet_reach`, like `reach`, are distances a unit looks over and not
  where its body is, and were left alone with them. The four that are scaled
  are those that help. With the defaults a unit 7 m across is lost when it is
  further than 6 m from its route, which is less than its own width, and with
  `follow.lost_reach` seven times as long the `NeedsRoute` reports went to 0 on
  those towns. A unit that turns slowly (the large units of the tests turn at
  1820 mrad/s) was seen circling its spot a few tenths of a metre off, at a
  speed that does not let it stop within the default `follow.arrive_reach` of
  100 mm; with 700 mm it did not.

  A crowd has one set of settings, so a crowd of units of several sizes takes
  the radius of its widest. This is a starting point, measured on one kind of
  map (the generated towns of the tests), not a tuned answer: a game measures
  with its own units and maps, and is free to set any field itself afterwards.

  ```rust
  let mut settings = CrowdSettings::for_radius(3500);
  settings.follow.stall_ticks = 200;
  let crowd = Crowd::new(settings);
  ```

- **What stays the game's.** Planning routes: on `Stalled` or `NeedsRoute` the
  game plans again, from the unit's own `Location` with `find_path_between`,
  and calls `set_route`. With `retries` above 0 the crowd tries that first,
  and the game hears of the units it could not help (Trying again under
  Groups). How long a unit may wait in a queue before that
  (`wait_ticks`), which the game picks by how long its queues take to clear.
  When a unit stands firm (`set_firm`), and which side it is on (`set_side`).
  Crushing and passing through, what a unit does at its goal, aircraft, and any
  rule about who has the right of way beyond weight, standing firm and sides.
  The crowd keeps units off each other, so it crushes none and lets none pass
  through. It does not decide who matters more, and it has no rule for an
  attacker and its target: a unit sent to where a unit of another side is at
  rest stops beside it and reports `Stalled`, as at a firm unit (with
  `beside_reach` above 0 it can arrive there: Arriving beside). A game that
  wants crushing, passing through or such a rule moves those units itself, or
  leaves them out of the crowd.

### Groups

Units that are sent to one place together go as a group. The mesh finds the
spots, `assign` shares them out, and the crowd sends the units:

```rust
use vignav::{assign, Crowd, CrowdSettings, Event};

// The settings for a game that sends groups, for units 500 mm in radius.
let mut crowd = Crowd::new(CrowdSettings::for_groups(500));

// With `mesh` as above, and `units` the ids of the units to send, which have
// been added to this crowd.
let first = crowd.agent(units[0]).unwrap().at;
let route = mesh.find_path_toward(first.point, goal, 500)?;
// A spot for each unit, 1.2 m apart, in sight of the goal and off the units
// that stand to the group's side.
let side = crowd.side(units[0]).unwrap();
let spots = mesh.spots_round_where(first, goal, units.len(), 1_200, |place| {
    !crowd.taken(&[&mesh], 0, place, 500, side)
});
// `assign` needs a spot for each unit. Where there is no room there are fewer,
// and a game says what then.
assert_eq!(spots.len(), units.len());
let here: Vec<Point> = units.iter().map(|&id| crowd.agent(id).unwrap().at.point).collect();
let there: Vec<Point> = spots.iter().map(|spot| spot.point).collect();
let mine: Vec<_> = assign(&here, &there).iter().map(|&k| spots[k]).collect();
let group = crowd.move_group(&[&mesh], &units, route, &mine).unwrap();
// ... and every tick, `Event::GroupArrived(group)` says they have all arrived.
```

`CrowdSettings::for_groups(radius)` is `for_radius(radius)` (see Distances and
the size of a unit, under Crowds) with the rules for a big order turned on,
which are off by default:

- `wait_ticks` 300: a unit that waits behind units on their way leaves those
  ticks out of its count toward `Stalled`.
- `spot_swap_after` 20: Swapping spots, below.
- `beside_reach` 16 times the radius, and `beside_after` 20 with
  `beside_early_reach` 8 times the radius: Arriving beside, below.
- `retries` 8 and `retry_cap` 4: Trying again, below.
- `close_up_every` 100 and `close_up_times` 24: Closing up, below.

None of them is on unless a game turns it on, and a game can set any field
afterwards. A crowd has one set of settings, so a crowd of units of several
sizes takes the radius of its widest. On the empty ground of the tests a group
sent with it needs no new route from the game: groups of 200 and of 400 arrive
whole and then fill their spots (see Big groups on open ground in Limits). In
0.11.0 `for_groups` set `wait_ticks`, `spot_swap_after` and `beside_reach`
only, and figures in this file that were measured with those three say so.

What it costs:

- `Arrived` does not mean in place: a unit that units at rest keep off its spot
  says it where it stands, as far from the spot as 16 times the radius (8 m for
  a radius of 500 mm, 56 m for one of 3500 mm), or half as far by the early
  test.
- A swap of spots and a route that the crowd gives each find a route, and that
  search allocates, as a pairing of closing up does, whose time grows as the
  cube of the size of the group.
- A unit that cannot get to its place is reported later: a real jam up to 300
  ticks of waiting later, and then only after up to 8 routes of the crowd's
  own.
- A group that is done moves again while it closes up, and a full block is
  harder to leave (see Closing up under Limits).

A route is found on one mesh, and units of different classes walk on different
meshes, so one route is right for one class only. A group with members of more
than one class goes with `move_group_by_layer`, which takes a route for each
layer. It is one group all the same: one `GroupId`, one speed (the slowest
member's, of whatever class), one band and one `GroupArrived`. The spots are
made on the mesh of the widest class, which as a rule has the least ground, and
each narrower member's spot is moved onto its own mesh with `nearest`, which
leaves it where it is if that is on the mesh and moves it onto the ground
nearby if it is not (where a thing blocks the narrower class only):

```rust
// With `small` and `large` the meshes of layers 0 and 1, `units` the ids of the
// group and `layers[k]` the layer of `units[k]`; `lead` is the place of the first
// large unit, and `first_small` and `first_large` the places of the first unit of
// each class.
let meshes = [&small, &large];
let spots = large.spots_round(lead, goal, units.len(), 8_000);
let here: Vec<Point> = units.iter().map(|&id| crowd.agent(id).unwrap().at.point).collect();
let there: Vec<Point> = spots.iter().map(|spot| spot.point).collect();
let mine: Vec<Location> = assign(&here, &there)
    .iter()
    .zip(&layers)
    .map(|(&k, &layer)| match layer {
        0 => small.nearest(spots[k].point, 10_000).unwrap(),
        _ => spots[k],
    })
    .collect();
// A route for each layer, each found on its own mesh.
let routes = [
    (0, small.find_path_toward(first_small, goal, 3_000)?),
    (1, large.find_path_toward(first_large, goal, 3_000)?),
];
let group = crowd.move_group_by_layer(&meshes, &units, &routes, &mine).unwrap();
```

- **Spots.** `spots_round(from, goal, count, spacing)` takes the point of
  ordinary ground nearest to `goal` that a unit at `from` can reach, within
  100 m, as the centre, and then the places of a square lattice of side
  `spacing` through it, nearest first (ties by the vertical step, then the
  horizontal one, so the order is exact). A place is kept if it is on ordinary
  ground and the centre can see it, so no spot is round a wall from the goal.
  The search stops at `count` spots or 32 lattice steps from the centre. The
  spots of a goal in a wall, on avoided ground, or on another island are on
  the nearest ground the group can use; with none within 100 m there are none.
  The centre is on the lowest id where one surface passes over another.
  `spots_round_at(centre, count, spacing)` is everything after the centre: the
  caller finds the centre, with `nearest_reachable_at(from, goal, height,
  reach)` on a mesh with heights, and the spots follow the centre's own
  surface, because sight walks from the centre's polygon. A centre that is on no
  ground, under a wall or on a polygon the mesh does not have, gives no spots.
  The centre is taken as given: it is the caller's care that the group can
  reach it. A centre that lies a rounding outside its ground, as a point
  moved onto a slanted edge can, is not itself a spot. The first spot is then
  the nearest place of the lattice that is on the ground.

  The mesh knows nothing of units. `spots_round_where(from, goal, count,
  spacing, keep)` and `spots_round_at_where(centre, count, spacing, keep)` keep
  a place only if `keep` takes it too, and `Crowd::taken(meshes, layer, place,
  radius, side)` tells whether a unit that stands to a unit of `side` (see
  Sides under Crowds) would overlap a unit of `radius` put at `place`. Such a
  unit stands firm, or it is of another side and at rest, neither on its way
  nor going home. It would overlap if its centre is nearer to the place than
  the two radii together, on the place's level. So a group's spots keep off the
  units that stand, as in the example above. Its units are 500 mm in radius; a
  group of several sizes asks with the widest.

  The centre, the lattice, its order, the sight from the centre and the 32
  steps are those of `spots_round`, and the centre stays where it is whether or
  not `keep` takes it. `keep` is asked once for each place that passes the other
  tests, in the order of the lattice, until `count` places are kept, and in a
  lockstep match it has to answer the same on every machine. Where it refuses
  places the search goes further out, so the spots lie further from the goal,
  and there can be fewer than `count`; `assign` needs a spot for each unit, so
  a game looks at their number first. What the test leaves undone is under
  Groups among units that stand in Limits.
- **Who takes which.** `assign` is the Hungarian method (Kuhn, Munkres, with
  potentials) on the walks in whole micrometres, so the total walk is the
  least there is, to a micrometre for each unit. Of answers with equal totals
  it takes one that depends on the order of its steps. It is always the same
  one for the same points in the same order, but it does not always give the
  lower spot to the unit with the lower index. The walks are then tested for
  crossing, exactly, and any two that cross are swapped, which is always
  shorter, so no two walks cross. The cost is about *n*² · *m* steps
  for *n* units and *m* spots; the times are given under Groups in Limits.
- **One route, one speed.** Every member follows the route's points after the
  first, then goes to its own spot; a member that cannot see the route's
  second point from where it stands first walks to the route's start. A member
  that can see it, but only by a walk that steps up onto dearer ground (a cost
  area lies across the straight walk), is not sent back to the start: it gets a
  route of its own to the second point, which goes round that ground where
  that is cheaper, and then follows the rest of the route; if there is none it
  heads straight for the second point. A member inside a cost area, with
  nothing dearer between it and the second point, heads straight for it, as it
  does where there is no cost area. The members' top speeds are all lowered to
  the slowest member's, in their steering and in their steps; acceleration,
  braking and turn stay their own. With `move_group_by_layer` a member follows
  the route of its own layer exactly as a member follows the one route of
  `move_group`, all of it over its own mesh, and the speed is the slowest
  member's of all the layers. The start of a route is found on the member's
  own mesh: the first polygon of the route's corridor is used for it only if
  the start is in that polygon on that mesh, because a route found on another
  mesh names that mesh's polygons. The call gives `None`, and changes nothing,
  where `move_group` does, and if a member's layer has no route or a layer is
  named twice; a route for a layer that no member walks on is not used. On a
  mesh with heights, a route that has heights gives a member that keeps its
  level, made with `Follow::through_at`: the member's own place has the height of
  the ground it stands on, the route's points have the route's heights, and the
  spot has the height of the ground of its polygon (the route's last height if
  the spot's polygon is not one of the member's mesh). The two sights above go
  to the level of the point they look at. A member sees, passes and arrives at a
  point only on its level, so it does not arrive on the ground under its spot or
  on the deck over it. A route with no heights, or a mesh with none, gives the
  member that goes by the plan, as it did.
- **Leaving.** A member leaves its group, and the speed of the rest goes up if
  it was the slowest, when it is given its own route with `set_route`, is
  stopped, is removed, or is put in another group. `disband` ends a group and
  leaves its members on their routes. A group with no member left ends without
  `GroupArrived`. `Stalled` and `NeedsRoute` members stay in the group, which
  is then not done: the game gives the member a route to its spot (with
  `retries` above 0 the crowd has tried that first: Trying again). In a group
  that stays not done, a member that is off its spot stops trying to get back
  when its patience runs out with no mate on its way (see Going home), and a
  game ends such a group (see A member of a group that is not done can rest off
  its spot under Limits). A group that is done is gone, but with closing up
  (below) the crowd still moves its members to its spots: a member that the
  game sends (`set_route`, `move_group` or `move_group_by_layer`), stops,
  places, removes or tells to stand firm in the meantime leaves the closing up,
  and the pairing of the others goes on without it.
- **Members steer round each other.** Members are neighbours to each other in
  avoidance like any other units. The other way, members pushed apart by
  separation alone and left out of each other's avoidance, was tried first
  and again later, and arrives more units but overlaps them: on open ground
  (48 groups of 10 on 12 random maps) 415 of 480 arrive against 359, and the
  gap scene (eight units through a gap one unit wide, one of them slower) is
  done by tick 100 against 149; but two members stayed overlapped by 559 mm
  of 1000 for half a second, and two units of different groups by 355 mm,
  where with avoidance it was 0 and 2 mm (it is 4 and 6 mm today). The units
  sent one by one to the same spots arrived 348 of 480.
- **Holding a spot, and going back to it.** A member that has arrived does not
  give way to a member of its group that has not in separation: the one still
  walking, or going back to its spot, takes the whole push. This holds between
  classes: in a group of more than one class, an arrived member holds its spot
  against a mate of any class, so a light member in its spot is not pushed off
  it by a heavier mate that is still walking, where a unit of its own side from
  another group, or from none, pushes it by weight. In avoidance it gives way
  as any unit at rest does (unless the game has told it to stand firm), to the
  members that come after it and to units of its side that pass, so when a
  group arrives its members are near their spots and not always on them: in the
  groups of 10, 42 of the 50 members of the 5 groups that arrive whole were more
  than 100 mm off (27 of 120 with separation alone), and in the gap scene one
  was 2.8 m off. Making members that are in place stand firm against those still
  walking jammed the gap (seven of eight arrive), so the crowd does not do that
  by itself: whether a member stands firm is the game's to say (Standing firm,
  under Crowds). Sending a member that was pushed off its spot back to it at
  once kept groups from ever being done. So a member goes back as any unit does,
  when it is quiet, and stays arrived while it does: see Going home. (A member
  that is still walking and kept out of its spot can take the spot of a mate
  that has arrived, and give it its own: see Swapping spots.) 100 ticks after
  the group arrives, 82 per cent of the members of those 5 groups are within 200
  mm of the nearest spot of their group (18 per cent of their own spots before),
  the median 3 mm (1634 mm), and 6 of the 50 are more than a metre away (34);
  300 ticks after, 96 per cent are within 200 mm, all are within 300 mm, and
  none is more than a metre away. In the gap scene 6 of 8 are within 200 mm and
  none is more than 800 mm away (the furthest was 2.8 m), all 8 are within 300
  mm 106 ticks after the group arrives and within 200 mm 150 ticks after, one on
  each spot; in the two groups crossing, all 12 are within 200 mm after 100.
  Where members are given new routes and many are still walking, 56 per cent are
  after 100 ticks (13 per cent before) and 73 per cent after 300. A bar of 90
  per cent within 200 mm, and none more than a metre away, 100 ticks after the
  group arrives is not met; it is met after 300: see Limits.
- **Going home.** Each unit has a home: where it was added or placed, where the
  last route that it arrived at ended (its goal, or its spot for a member of a
  group), or the place it gave up trying to get back to. A unit that is given
  a route, stopped, or reports `Stalled` or `NeedsRoute` has none until it next
  arrives. A unit at rest more than `home_reach` (300 mm) from its home, and
  not standing firm, waits until no unit on its way has been within
  `home_quiet_reach` (4 m) of it for `home_quiet` (20) ticks, units going home
  themselves not counting. Nor does it count a quiet tick while its home is
  *covered*: while a unit that stands to it (see Sides under Crowds) is on the
  home, on the home's level and nearer to it than the two radii together less
  `follow.arrive_reach`, and stays there, which is to say that it does not
  itself wait to go home, or that its own home is covered too. So it waits,
  keeps its home, and goes when the home is free, and units that rest on each
  other's homes all set out. Without the rule it could get within reach of the
  home, be pushed off, and set out again, for ever (see A home that a unit
  stands on under Limits). Then, if home is in line of sight, it goes there in
  a straight line, choosing among the others and the walls as any unit does,
  and stops within 100 mm (`follow.arrive_reach`). It has no route and
  allocates nothing, keeps its status, and says nothing when it goes or
  arrives. Others steer round a unit going home, and units at rest of its side
  give way to it, except units that stand firm, and units at rest in their
  places, which it goes round: they gave way and went back, and if it pushed
  them each would set out in turn. Group members keep their spots as homes
  after the group is gone, and closing up (below) gives them new ones. A member
  that a pairing of closing up has given a spot sets out for it from further
  than `follow.arrive_reach` (100 mm), not `home_reach`, once, and after that
  one setting out it is as any unit that goes home. Until it has set out it
  does not wait for a unit that is getting nowhere (see Closing up).
  A unit that walks for `home_patience` (200) ticks without getting 100 mm
  nearer than it has been takes the place it is at for its home, unless it can
  swap (see below). The ticks are counted over all its walks to that home, not
  over one. A unit can stop short of home and set out again, as it does when it
  loses sight of home or is told to stand firm: the count, and the nearest it
  has got, go on. Ticks in which it does not walk are not counted, and the tick
  in which it sets out again is. So what it gains over several walks adds up,
  and a unit whose sight of home comes and goes still comes to rest. The count
  ends when the unit is at home again, when it gives up, and when its home is
  set again: it arrives, it is placed, it swaps homes or spots, or closing up
  pairs it with another spot. And a unit that sets out from more than
  `home_reach` further off than where its count began has been pushed off
  again, and counts from there. A member of a group that is not done keeps its
  home, as a rule its spot. While a mate of its group is on its way it rests
  and tries again, with all its patience. When its patience runs out and no mate
  of its group is on a route that is `Moving`, it stops trying: it is at rest
  where it stands, and a unit going home goes round it as it goes round one in
  its place. It tries again when its group is done or ended, when it leaves the
  group, or when it gets a new route or spot. `Crowd::home` gives a unit's
  home. On open ground, 100 ticks after the time is up, 88 per
  cent of the units that arrived, each to a goal of its own, are within 200 mm
  of their goals (42.5 per cent before), the median 3 mm (381 mm), and 3 per
  cent are more than a metre away; 85 per cent of those sent again when
  stalled. The 300 mm is a middle course: 200 mm puts more units back within
  200 mm, but they get in each other's way, 3 groups of 48 arrive whole where 5
  do, and 471 of 480 units sent one by one with new routes arrive where 474 do.
  `Coord::MAX` turns it off.
- **Swapping spots.** The members that have arrived can close a spot in: spots
  are `2r + 100` mm apart for the largest unit, so a member that comes late,
  and a large one most of all, cannot pass between two of them, and either
  pushes its way in, late, or does not get in. `CrowdSettings::spot_swap_after`
  (0, off, by default) lets a member that is on its way and has got no nearer
  its spot for that many ticks (counted as `follow.stall_ticks` counts them,
  so that a tick in which it waited behind another is not counted), and again
  when it would report `Stalled`, swap spots with a mate: a member of the same
  group that walks on the same layer, has arrived, is not going home, does not
  stand firm and has not swapped that tick, and for which the two together are
  nearer to the spots they would have than to those they have (the squares of
  the distances, from where each stands, sum to less). Of these it takes the
  one whose spot is nearest to it, then the one nearest to it, then the lowest
  id, and if it has no route over its own mesh to that spot, the next; with
  none it reports `Stalled` as it did. A swap says nothing and replaces the
  report: the member gets a route from where it stands to its new spot
  (`Crowd::spot` says which), the mate stays `Arrived` and says nothing, and
  has the member's old spot for its spot and its home, which it goes to at once
  if it sees it (it does not wait to be quiet: the member is on its way to the
  mate's place, a few metres off, and would keep it from ever being quiet). The
  swap is for members of one layer, so every member has a spot of its own layer
  at all times, and no spot is lost or held twice. Each swap brings the two
  nearer together, so two that stand where they stood do not swap back; and
  while the members stand still each swap lowers the sum, over the group, of
  the squares of the distances to the spots, so a chain of swaps ends. It is
  not swapping homes (below), which is between units whose group has arrived
  and is gone, and a unit that is in no group is not touched. The town order of
  the tests uses 20 ticks, the default of `home_swap_after`. It costs the
  mate, which was in place and said `Arrived`, a walk to a spot that may
  be a long way off and behind others; a game that counts `Arrived` events
  counts a mate that is on its way to a spot. A swap finds a route, and that
  search allocates: measured once, in the ten groups of 50 of the timing
  example, a tick after the tenth makes 3.36 allocations on average with the
  two switches on, and none with `wait_ticks` 300 alone, with `beside_reach`
  or without.
- **Arriving beside.** A unit cannot always get to its *place*: the goal of its
  route, or its spot for a member of a group. Units at rest may be on it, or
  round it, and the unit walks at them until it reports `Stalled`.
  `CrowdSettings::beside_reach` is a distance in millimetres, one for the whole
  crowd. It is 0, off, by default. `for_radius` does not set it, and
  `for_groups` sets it to 16 times the radius. With it above 0, a unit that
  would report `Stalled`, after a swap of spots has had its turn and did not
  swap, arrives where it stands if all of this holds:
  1. It is no further than `beside_reach` from its place, the last point of its
     route.
  2. It sees its place, on the level of the place.
  3. A unit at rest is on its place: its centre is nearer to the place than the
     two radii together less `follow.arrive_reach`, and it is not on another
     level than the place. Or, of the units that lie ahead of it within the two
     radii of the straight walk to its place, and not on another level than it,
     the nearest to it is at rest.
  4. A unit is at rest here if it is not on its way: it has arrived or stalled,
     it has no route, or it is going home. Each is read as it was before this
     tick's reports changed any route, so the answer does not depend on the
     order of the units.

  **Early.** With `CrowdSettings::beside_after` above 0 (0, off, by default) a
  unit need not wait until it would report. A unit on its way that has got no
  nearer for that many ticks, as `follow.stall_ticks` counts them (so that a
  tick in which it waited behind another is not counted), is asked in every
  tick from then on, until it gets nearer again or reports. The four points
  above are read as they are, with `beside_early_reach` in place of
  `beside_reach`, and never more than `beside_reach`: so with `beside_reach` 0
  the early test is off too, and so it is with `beside_early_reach` at 0 or
  below, its default. In a tick in which the unit would swap spots and finds a
  mate, it swaps, and says nothing. The test reads only where the units are and
  were at the start of the tick, so the order of the units changes nothing. It
  is for every unit, in a group or not, and allocates nothing. A number of
  `follow.stall_ticks` or more never asks early. `for_radius` does not set
  either field, and `for_groups` sets them to 20 and to 8 times the radius,
  which served the tests.

  The game sees `Event::Arrived` and the status `Arrived`, as for any arrival,
  so a group can be done. `Crowd::home` is the place, and the unit is further
  than `follow.arrive_reach` from it. When it is further than `home_reach` too,
  it goes to the place when the place is free, by the rules of Going home, and
  says nothing. The rule is for every unit, in a group or not. It allocates
  nothing. The units near the walk are found in the grid of the push apart
  (step 6), so one that was pushed by more than twice the greatest radius in
  that tick can be missed. In the figures of this file it is off unless they
  say that it is on, and where it is on it is 16 times the radius of the units
  (of the widest, where there are two sizes).
- **Swapping homes.** A member that was pushed out of its spot by the members
  that came after it can find the spot closed in: with spots 100 mm apart
  edge to edge a unit cannot pass between two, and the unit that holds each
  has arrived and is where it belongs. So a member that is going home and
  gets no nearer by 100 mm in `home_swap_after` (20) ticks of walking, and
  again when it would give up, asks a mate to swap homes with it. Mates are the
  units of its *band*: the group it was last sent with, kept until it is given
  a route or stopped, also after the group is gone, so units sent alone have
  none and never swap. A mate is one that walks on the same layer as the unit
  (a home is a point, and a point of one class's ground need not be ground for
  another class: a unit that took the home of a mate of another layer could
  have no sight of it over its own mesh, and would wait for ever), at rest, not
  going home, not standing firm, with a home, whose home the unit is nearer to
  than its own, and such that the two together are nearer their homes after the
  swap than before (the squares of the distances sum to less); of these the
  unit takes the one whose home is nearest to it. The mate, now away from home,
  goes there when it is quiet, and may swap in its turn, so the hole is passed
  outward one mate at a time. A unit swaps at most `home_swaps` (8) times
  between setting its home by arriving, `place`, giving up or a pairing of
  closing up (below), so a chain ends, and `home_swaps` 0 turns swapping off.
  Swaps are made only once the group has arrived, and with closing up, only
  once it is closed up: while it walks a swap took mates out of spots that
  others had still to reach, and in the groups given new routes 433 of 480
  units arrived where 437 do. The one step of a tick that depends on the order
  of the units is this one: units that ask are taken in ascending id order, and
  a unit swaps once a tick at most. It allocates nothing. A member may end on
  another member's spot, and `Crowd::spot` is `None` by then. (A member that is
  still walking can swap *spots* with a mate that has arrived: Swapping spots,
  above.)
- **New routes for members.** `Crowd::spot` gives the spot a member was sent
  to (with `spot_swap_after` above 0, the one it has now: see Swapping spots),
  and `Crowd::set_member_route` gives it a route, from where it is to its
  spot, while it stays in its group with the group's speed. A game plans one
  for each member that reports `Stalled` or `NeedsRoute`, and does not send
  the whole group again. With `retries` above 0 the crowd plans it first
  (below), and the game hears only of the members it could not help.
- **Trying again.** A unit that reports `Stalled` or `NeedsRoute` waits for the
  game to plan. With `CrowdSettings::retries` above 0 the crowd plans for it
  first. It is 0, off, by default. `for_radius` does not set it, and
  `for_groups` sets it to 8, and `retry_cap` (below) to 4. Where step 7 of a
  tick would report a unit, after a swap of spots and arriving beside have had
  their turn, and the crowd has given the unit fewer than `retries` routes
  since the game's last order to it, the crowd finds a route on the unit's own
  mesh from where it stands to its place, gives it, and says nothing. The place
  of a member is its spot, and that of a unit in no group is the last point of
  its route, on the level of the route where the route and the mesh have
  heights (a route from `Follow::through` has none, and takes the polygon of
  the lowest id at that point). A member stays in its group at the group's
  speed. A unit in no group is as after `set_route`, but its count goes on. The
  game's orders (`set_route`, `move_group`, `move_group_by_layer` and
  `set_member_route`) start the count again; a swap of spots does not. With the
  count used up, or no route to the place, the unit reports as it does with
  `retries` 0, and the game decides: the crowd does not send it anywhere else.
  The rule is for every unit, in a group or not.

  The crowd does in step 7 what a game does that gives such a route in the tick
  of the report, and no more, taking units in ascending id order. In the
  `orders` tests, with the three settings that `for_groups` had in 0.11.0
  (`wait_ticks` 300, `spot_swap_after` 20 and `beside_reach` 16 times the
  radius), `retries` 5 and no new route from the game, two groups of 60 that
  cross get all 120 units in with no report, every unit ending where it ends
  when the game gives each member that reports up to 5 routes, and 60 units
  sent one by one to one point all arrive with none.
  With `retries` 5 too, all 60 units arrive in the first of the three towns of
  the `town` test with `beside_reach` 56 m, with no report. Measured once, and
  not in the suite for what the runs cost: the other two towns do the same
  (the three groups are done at ticks 3801, 3918 and 3873), and all 16 groups
  that `sides_crowds` sends onto units that stand are done, with the same
  settings and no report.

  With `retry_cap` above 0 (0, no cap, by default) no more than that many
  routes are looked for in a tick, in ascending id order, and a unit over the
  cap waits for a later tick and says nothing. Meanwhile it is as a unit that
  has reported: its status is `Stalled` or `NeedsRoute`, it has no home, and
  the other rules take it to be at rest. A route from the game ends the wait,
  and so does `stop`, after which the crowd gives it none. `place` moves it,
  and it is tried from where it was put. After `disband` it waits on, as a unit
  in no group. `set_firm` does not end the wait: it stands firm while it waits
  and sets out at its turn. A try finds a route, so a tick in which one is made
  allocates, as a swap of spots does.
- **Closing up.** When a group is done many of its members are off their spots:
  they arrived, made way for mates that walked further in, and went back later,
  or swapped homes. In the `orders` tests, with the three settings of
  `for_groups` in 0.11.0 and `retries` 8, 9 of 25 members, 27 of 60 and 59 of
  100 stand on a spot (within 200 mm, one to a spot) in the tick in which the
  group is done. With `CrowdSettings::close_up_every` above 0 the crowd fills
  the block. It is 0, off, by default. `for_radius` does not set it, and
  `for_groups` sets it to 100 ticks, with `close_up_times` 24, which served the
  tests. In the tick in which a group is done, after its `GroupArrived`, and
  every `close_up_every` ticks after, it pairs the group's members with the
  group's spots again:
  - The **spots** are those that the members had when the group was done, and
    the **members** those that it had then, but the ones told to stand firm. A
    member that the game sends, stops, places, removes or tells to stand firm
    afterwards leaves the closing up, for good, and its spot is free for the
    others.
  - The **pairs** are those with the least total of the squares of the straight
    distances from where each member stands to its spot (in whole square
    centimetres, and no more than that of a little over 231 m), so that a few
    short steps are taken rather than one long one. Each layer is paired with
    its own spots. Equal totals are settled by the order of the members, which
    is ascending id, and of the spots, which is that of the members that had
    them.
  - **Left out** is a spot with a unit on it that takes no part and stands to a
    member (the test of `Crowd::taken`, with the radius of the widest member of
    the layer; where the members are of more sides than one, any unit at rest),
    and a pair in which the member does not see the spot from where it stands,
    on the spot's level; a member within `follow.arrive_reach` of a spot needs
    no sight of it. A member with no spot that it may take keeps the place where
    it stands. Sight is asked of the pairs that an answer makes, not of every
    member for every spot: the unseen ones are barred and the whole is solved
    again, up to 8 times, and a member whose pair is then still unseen gets no
    spot.
  - **Going there.** The spot a member is paired with is its home
    (`Crowd::home`; `Crowd::spot` is `None`, as for any unit in no group). It
    sets out once when it is further than `follow.arrive_reach` (100 mm) from
    it, not `home_reach` (300 mm), and goes as a unit goes home: when it is
    quiet, in sight, and giving up after `home_patience` (200) ticks without
    progress. Until it has set out, a unit on its way that is *getting
    nowhere* does not keep it from being quiet: one that has got no nearer its
    goal for `home_quiet` (20) ticks, as its follower counts them (by
    `follow.stall_progress`, 500 mm, along its route, and no tick it was held
    up in a queue: see Waiting). Such a unit can be waiting for this very
    member to move, while the member waits for it to go by. The next pairing
    gives it a spot again. Members that are closed up swap no homes, and mates
    in their places do not give way to a mate that walks to its spot, as to no
    unit that goes home: it goes round them.
  - The **end**: a group is closed up when a pairing leaves every member within
    `follow.arrive_reach` of its home, and at the latest with its
    `close_up_times`th pairing after the first. From then on its members are as
    those of any group that is done, and can swap homes again.

  A group that is never done, or is disbanded, is not closed up, and nothing is
  said when a member is paired or goes, or at the end. In the `orders` tests
  with closing up every 100 ticks, 24 times, on top of those three settings and
  `retries` 8, all 25, 60 and 100 members of one group, and all 120 of two
  groups of 60 that cross, end on spots of their own group, one to a spot, with
  no report; a quarter of a group of 60 sent away 50 ticks after it is done
  leaves the other 45 on spots and arrives as a group of its own; and a member
  stopped, placed, removed or told to stand firm once the block is at rest
  moves no other. Measured once, with a harness that is not in the repository,
  on six scenes of one group, two that cross and two that swap ground, of 200
  and 400 units a group, from three starts each, with the three settings of
  0.11.0 and `retries` 8: with closing up every member of the 9,000 ends on a
  spot, against 44 per cent without (34 in the worst run), and the last unit
  stops 582 ticks after the last group is done at the median and 1,232 at the
  most, against 2,316 and 2,800. The arrivals, the ticks at which the groups
  are done and the deepest overlap held 11 ticks are the same. From ten starts
  each (60 runs, 30,000 units in 100 groups) 99.9 per cent end on a spot, and
  98.5 in the worst run, against 44.1 and 31.8. With `for_groups` as it is now,
  from ten starts each, 99.9 per cent end on a spot, and 98.8 in the worst run
  (see Closing up under Limits for the spots that stay empty).
- **Groups of units that drive.** A group of units whose kind drives through
  its turns (`Turning::Driving`; see Turning under Moving units) is sent as
  any group is, and its members steer by the rules of any unit that drives.

  The figures below are for the four group runs of the `random` tests (4
  groups of 10 on a map, on open ground with and without new routes and in
  mazes with them), with every unit slowing and then every unit driving. The
  arrivals, new routes and overlaps on 12 maps a run are what the
  `turning_groups` tests measure. The figures on 36 maps a run, the sweeps,
  the counts of units settled on their spots and the two scenes of the
  `groups` tests named below were measured once, with a harness that is not
  in the repository. A pair is 50 or 100 mm deep as under Units that drive
  (Crowds).

  | | Slowing | Driving, pivot of a half turn | Driving, pivot of a quarter turn |
  |---|---|---|---|
  | 12 maps: units that arrive in groups | 1305 | 1404 | 1337 |
  | 12 maps: new routes given | 1090 | 892 | 1014 |
  | 12 maps: pairs 50 mm / 100 mm deep | 4 / 0 | 5 / 0 | 9 / 4 |
  | 36 maps: units that arrive in groups | 3200 | 3401 | 3263 |
  | 36 maps: new routes given | 1793 | 1364 | 1655 |
  | 36 maps: pairs 50 mm / 100 mm deep | 23 / 12 | 23 / 8 | 21 / 12 |
  | Open ground, no new routes: arrive in groups / one by one | 360 / 354 | 382 / 371 | 373 / 364 |
  | Open ground, new routes: arrive in groups / one by one | 437 / 437 | 462 / 456 | 445 / 451 |

  On 12 maps the most that two units stay overlapped for 11 ticks running,
  in any of the four runs, is 82 mm slowing, 78 mm with a half turn and 142 mm
  with a quarter turn.

  The three towns of the `town` tests, with the order of Big groups under
  Limits, for seeds 1, 2 and 3 in turn (the `turning_town` tests measure
  these). The pairs are those of the three towns together, counted from the
  300th tick on, as the grid the units start in overlaps by design.

  | | Slowing | Driving, pivot of a half turn | Driving, pivot of a quarter turn |
  |---|---|---|---|
  | No new routes: units that arrive | 38, 33, 48 | 37, 43, 52 | 37, 36, 52 |
  | No new routes: pairs 100 mm deep | 66 | 113 | 82 |
  | New routes: units that arrive | 57, 58, 57 | 59, 60, 60 | 60, 60, 57 |
  | New routes: new routes given | 78, 74, 65 | 45, 46, 10 | 30, 58, 49 |
  | New routes: pairs 100 mm deep | 167 | 161 | 210 |

  One run of a small scene is a coin flip, so two were swept. Two groups that
  cross head on, over 68 runs (17 spacings, 4 pairs of goal rows): the group
  arrives in 61 slowing, 63 with a half turn and 60 with a quarter turn. Eight
  units that file through a gap onto a block of spots, over 50 runs: the group
  has not arrived within 600 ticks in 18 slowing, 14 with a half turn and 10
  with a quarter turn.

  What is worse than with slowing units:

  - Fewer groups end with every unit on its own spot. In the 68 runs of the
    crossing every unit is within 200 mm of its own spot 100 ticks after the
    group arrives in 15 slowing, 9 with a half turn and 12 with a quarter
    turn.
  - Settled units are less exact. On open ground with no new routes, 100
    ticks after a group arrives, 41 of 50 members of the groups that arrive
    whole are within 200 mm of a spot of their group slowing, 60 of 90 with a
    half turn and 38 of 60 with a quarter turn (the median 3, 3 and 4 mm).
    300 ticks after, none of 50, 5 of 90 and 2 of 60 are more than a metre
    away.
  - In a town with no new routes driving units overlap more: 113 pairs 100 mm
    deep with a half turn and 82 with a quarter turn, against 66.
  - With a half turn, in the crossing of two groups that the `groups` tests
    make, the furthest unit is 4.2 m from its spot when the second group
    arrives, against 4.0 m, and in their gap scene the group is done by tick
    191, against 149.

## Limits

- **Unit size.** Routes touch the corners of the mesh and of obstacles, so the
  mesh must already be shrunk, and each obstacle grown, by the unit's radius.
- **Height.** A mesh may carry heights, and `height_at` reads them (a
  generated mesh has none: see Generation). First what goes by height, then
  what goes by the plan, then what the level rule cannot tell apart, and last
  what the mesh maker must see to:
  - *Lookups.* `locate_at`, `nearest_at` and `nearest_reachable_at` take the
    height of the surface the caller means and choose the polygon whose ground
    there is nearest to it, a tie going to the lowest id, and `spots_round_at`
    stands a group round a centre found that way. `nearest_at` limits the
    distance on the plan, and the height chooses among what is within it. It
    judges each piece of ground at its point nearest on the plan, not at its
    best point, so on a ramp a place further up can suit the height better than
    the one it finds. A height beyond the coordinate limit is read as the
    limit. A mesh with no heights gives the same answers as the plain lookups.
    To route to a surface, find each end with `nearest_at` or
    `nearest_reachable_at` and route between the two places with
    `find_path_between`.
  - *Routes and followers.* A route on a mesh with heights records the height
    of each of its points, and a follower made from it with `Follow::new` keeps
    its level: it sees, passes and arrives at a point only on that point's
    level (see Levels under Moving units). A crowd on a mesh with heights makes
    the route of each member of a group with `Follow::through_at`, from a route
    that has heights, so that a member keeps its level too, and keeps the
    levels apart in the other things it does (see Levels under Crowds).
  - *Obstacles.* An obstacle laid with `add_obstacle` cuts every surface it
    lies over; one laid with `add_obstacle_between` cuts only the surfaces
    whose ground under it is in its range of heights (see By height under
    Obstacles). A polygon that is not flat is judged at the corners of the part
    under the shape only, so ground between them that is higher or lower than
    all of them is not read.
  - *By the plan.* The plain lookups (`locate`, `nearest`, `nearest_reachable`,
    `spots_round`, `find_path` and `find_path_toward`) take the lowest id where
    one surface passes over another. `walls_near` and `walls_near_into` judge
    by the plan too: a crowd leaves out the walls of another level itself, and
    a game that steers by `walls_near` has to do the same. A route followed
    with `Follow::through` has no heights and is judged by the plan, and can be
    reported arrived on the surface under or over its goal. `assign` shares the
    spots out by their distance on the plan, and does not tell two levels
    apart. Swapping homes and swapping spots choose mates by their distance on
    the plan too, so mates on two levels can swap across them. A unit that
    takes a home it cannot see waits. A slope does not slow a unit or lengthen
    a route: a move reads no height, and the length of a route is its length
    on the plan.
  - *Two levels taken for one.* Two surfaces whose heights differ by no more
    than `level_gap` plus the distance on the plan are taken for one level. A
    deck 6 m over the ground, as the platform is, is told apart from it only
    within 4 m on the plan (the 6 m less the gap of 2 m); further apart than
    that the units on the two steer round each other. In the tests, a unit that
    walks 14 m along the platform and one that walks the other way under it
    (both from 22 m to 36 m on the same line) go 0.62 and 0.63 m off the way
    they go alone, and arrive 2 ticks late (about 70 ticks a walk). With
    `level_gap` 0 they are told apart within 6 m, and go 0.27 and 0.28 m off
    and 1 tick late. A gap as great as the height between two surfaces takes
    them for one.
  - *One level taken for two.* Ground steeper than 1 in 1 can be taken for
    another level: two places on a ramp more than `level_gap / (slope - 1)`
    apart on the plan are more than the gap plus their distance apart in
    height, so a unit on a steep ramp is taken for one on another level by a
    unit far enough up or down the same ramp (4 m, at a slope of 1.5 and a gap
    of 2 m).
  - *The mesh maker's care.* A unit has no height of its own: it is on the
    ground under it. Headroom under a deck is the mesh maker's care. A follower
    cannot put a unit on another surface: a unit that comes to a corner several
    surfaces share on the wrong one goes on over that surface and is stalled
    under its goal. A ramp that lies flush against the ground beside it makes
    such a corner (see One point, two polygons).
- **One point, two polygons.** As where one surface passes over another, a
  point is on two polygons at a corner where two walls meet: the polygons on
  its two sides touch only there and do not join. `locate` and `find_path` take
  the lowest id, which may not be the polygon a unit standing there is on. A
  route planned from the point for a unit on the higher one starts on the
  lower, and its first leg can be one the unit cannot walk: it gets nowhere and
  reports `Stalled`. Plan a unit's route from its own `Location` with
  `find_path_between`, and for a goal it may not reach, find the point with
  `nearest_reachable` first. A wall with no thickness is the same case. Where
  two surfaces lie on two sides of one line and do not join, as a ramp does
  that lies flush against the ground beside it, a route can turn round the tip
  of the wall in one point. A unit that comes to the point on a polygon that
  does not join the next leg cannot go on. A mesh shrunk by the radius of its
  unit has no such wall. A `Location` does not tell two sides apart inside
  one polygon. Where two obstacles on one polygon meet at a point, the point
  reads as one side of them only: a unit that a game places exactly on it is
  taken to be on that side, whichever side the game meant. Nothing passes
  between the two obstacles: `line_of_sight` does not, and a move
  (`move_along`, or a step or a push of a `Mover`) never ends on a point that
  reads as another side. A unit that comes to the point from the other side
  ends beside it, on the nearest whole millimetre of its own ground within
  2 mm, or stays where the move began if there is none. That holds at whatever
  angle the two stand, though the ground is kept with its corners on whole
  millimetres: within 2 mm of such a point a corner is where the walls' own
  lines cross. Two cases are not covered. The ground is also cut along the
  lines of other obstacles' sides, on past their corners, and where such a line
  passes within a few millimetres of the point, whole millimetres may not hold
  the two sides apart, and a move can get through: on 4 in 1,000 maps drawn to
  try it. And an obstacle under 1 mm wide may not block at all, whether it
  meets another or not.
- **Thin wedges of ground.** The part of a wedge that goes because it is too
  thin to hold where an obstacle crosses it (see Wedges thinner than a
  millimetre under Obstacles) can reach past the far side of the obstacle, and
  all of it goes. It is less than a millimetre wide. But where it lay along an
  edge of a polygon it could be the only opening across that edge, and then
  there can be a wall there with no obstacle on it (see Walls with no
  obstacle). Under `Avoid` ground and a cost area such a wedge stays whole, as
  it was before that obstacle.
- **Walls with no obstacle.** A few are left. Where two cuts share a stretch
  and come out more than 2 mm apart along it (at both ends of its open ground,
  for cuts at a slope of no more than 1 in 16 to each other, about 3.6
  degrees), or share 4 mm of it or less, the ground on the two sides is not
  joined. Measured once, with a harness that is not in the repository, on
  10,000 random meshes built to make such cuts, drawn three times over: a cast
  could not cross 1 to 10 stretches of open ground, and on four maps of a game
  there was none.
  In the count of 0.12.4 (see the Roadmap), on 90,000 other random maps, 3
  casts stopped in open ground, against 911 with 0.12.2: two at a stub of wall
  about 6 mm long, past the corner of an obstacle on the line of its side, and
  one 2 mm short of a target that lay 1 mm off the ground.
- **Ground shut in behind a wall.** A sliver of ground under a millimetre
  wide can lie shut in behind the line of a wall. No unit walks into it: a
  move from open ground 3 mm away slides along the wall and goes on. But
  `nearest` can give a place on it, from a point inside an obstacle, and a
  unit put there does not get out. In the count of 0.12.4 (see the Roadmap)
  that was 4 moves on 3 of 90,000 maps, the same four with 0.12.2.
- **Shortest paths.** A route is straight whenever a straight walk over
  ordinary ground is clear. Otherwise it is the cheapest one through the
  ground A* picked, with any corner dropped that the corner before it can see
  past over ordinary ground. With no cost area on the mesh that is the
  shortest one. That is good, but not provably the cheapest.
- **A route through the corner of an obstacle.** Where a corner of the ground
  lies a fraction of a millimetre past the next opening on a route, which
  whole millimetres do not show, the route can be pulled tight on the wrong
  side of it, and a leg then passes through an obstacle. In the count of
  0.12.4 (see the Roadmap) that was 1 route of 1.18 million: a leg ran 3.3 m
  inside an obstacle, up to 28 mm deep. It is older than 0.12.3, and 0.12.4
  leaves it.
- **Kinds of ground.** Ground is ordinary, avoided or blocked, and may carry
  a cost from a cost area (see Obstacles). Routes pay the cost and followers
  keep to what their routes chose; nothing else reads it: straight walks,
  moves, steering, spots and going home treat ground that costs more as
  ordinary ground. A cost belongs to an area laid over the mesh, not to a
  polygon or a cell of the terrain, and no ground is cheaper than ordinary.
- **Cost does not change movement.** A cost area stops no unit and slows none:
  a `Mover` walks over it at its own speed, and a follower does not slow or
  turn early for it. A unit that turns at a corner of its route, or that steers
  round another, can swing onto dear ground beside the route. A follower driven
  round a 10 m square at 2000, 5000 and 20000 went no deeper than 0 mm into it
  (the test allows 20); units of a crowd that crossed head on beside such an
  area went up to 271 mm in, pushed by avoidance (the test allows 600).
- **Dear ground and corners.** A follower that stands on dear ground may skip
  ahead or cut a corner over ground that costs the same or less than where it
  stands. So where cost areas touch or overlap it can cross one that its route
  went round: a unit in a 5000 area, with a 2000 area beside it, sees back
  across the 2000 area and cuts over it (tested). Followers still arrive: 318
  of 318 routes arrived within 100 mm of the goal in each of two sets of random
  maps, with a fifth and two fifths of the cells dear (8 maps and about 40
  pairs of cells each).
- **Groups on dear ground.** Spots keep to the sight of the goal over ground of
  any cost as before, and may lie on dear ground. A group in a line sent to
  the middle of a 10 m cost area (four members 1.2 m apart, one with the goal
  for its spot) arrives whole at 1500 and at 5000, tested. A member still
  stalls sometimes, as it does on plain ground (see the Groups limit). Of 576
  groups of 3 to 8 units in 6 starting patterns, sent to 8 goals in and round
  such an area, 542 arrived whole, against 547 with the sight that followers
  had before this change and 462 with the stricter sight of a route's
  shortcut; arrangements of the same kinds on ground with no cost area arrived
  whole in 263 of 288. Which groups fail changes with the sight: 22 failed
  only with the new one and 17 only with the old (a one-off run, not kept).
  On random maps where a fifth or two fifths of the cells are dear, and in
  mazes with a fifth, groups of 8 arrive fewer units than they did with the
  sight of before: over 24 maps of each set 1421 of 2072 units against 1513,
  and 242 stall events in the two fifths set against 181 (a one-off run, not
  kept). The kept test is on 8 maps of each set, with floors a little below
  its counts of 221, 206 and 157 units arrived, of 256, 256 and 248. The units
  that do not arrive are stalled, not late: none was still moving at the end,
  and twice the ticks changed nothing. A stalled unit waits for the game to
  give it a new route, and these runs gave none. The loss is in the
  follower's skip-ahead, and that is also what keeps a unit out of a cost
  area. With the sight of before in the skip-ahead alone the same 24 maps
  give 1525 units, and a lone follower then goes 4875 mm into an area that
  its route went round; with it in the corner test alone they give 1485, and
  the follower goes 1206 mm in (one-off runs, not kept). So a unit keeps to
  the ground its route chose at the price of more stalls where a group moves
  through many cost areas.
- **Cost areas and `obstacles_changed`.** The call is still needed after any
  edit, cost areas included (see Obstacles): a crowd that is not told keeps
  the walls it fetched before the edit, which are the same walls cut in other
  places, and fetches them again by its own schedule. Runs are the same twice
  either way (tested).
- **Costs choose the way; they do not bend a route.** Inside the pieces the
  search chose, a route is pulled taut by length, and the search enters each
  piece at the point that aims at the goal, not at the point that is
  cheapest. So a route can clip the corner of a cost area that a route bent at
  its border would miss. The search also compares two ways into a piece by
  the price of getting in, and not by what is left from the point of entry, so
  near the price at which crossing and going round cost the same it may take
  either: across a band that costs the same to cross as to go round at 3000, a
  route goes round at 2800 and crosses at 2600. A start inside a cost area
  leaves it by a corner of the opening that its route bends round, and not
  always by the soonest way: from half a metre inside the edge of a 10 m
  square at 5000, with the goal beyond its far side, a route leaves by the
  corner 5 m away and costs about a third more than leaving by the edge.

  Measured on random maps of 20 by 14 cells (12 maps in each set, 80 pairs of
  cells in one region, each cost area one cell at 1500, 2500, 4000 or 8000),
  against the cheapest route over the centres of the cells in eight
  directions, both priced by walking them in steps of 10 mm:

  | Set | Routes | Together, against the grid routes | More than 10% dearer | Worst |
  |---|---|---|---|---|
  | open, a fifth of the free cells dear | 955 | 0.914 | 11 (1.2%) | 1.643 |
  | mazes, a fifth dear | 698 | 0.811 | 4 (0.6%) | 1.192 |
  | open, two fifths dear | 952 | 0.896 | 41 (4.3%) | 1.556 |

  The targets (together no dearer than the grid routes, at most 5 routes in
  100 more than 10% dearer, none more than twice as dear) are met in all three
  sets. The grid route goes in eight directions only, so a route that goes
  any way can beat it where the ground is open, and a route that clips a dear
  cell can lose to it: it is a mark to compare with, not a bound.
- **Line of sight.** `line_of_sight` answers yes or no. `cast` gives the point
  of impact, rounded to the millimetre, which is on the ground to within 2 mm.
- **Corners of wall.** A stretch of wall is the part along one piece of
  ground, so the wall may go on past its far end. A point with ground all round
  it has no corner, even if a corner of wall is a few millimetres away: that
  happens where an obstacle is cut. A route is good, not provably the
  shortest, so it can touch a corner and turn away from it. The wall is then
  on the other hand from the turn. On the random maps of the tests, 22 of 8228
  corners did.
- **Moving.** A unit that slows for its turns can turn on the spot: it has no
  minimum turning radius. One that drives through them takes room to turn: see
  Driving units below. A unit slides along one wall at a time, so a unit that
  is pushed into a corner stops in it. `walls_near` looks at no more than 256
  pieces of ground, and leaves out walls beyond that.
- **Walls of a dented polygon.** A walk takes a polygon for the ground on the
  inner side of the lines of all its edges. Where a corner dents (see Feeding
  it a mesh you already have), that is less than the outline holds, and beside
  a long edge it can be short by much more than the dent. A unit that follows a
  wall there can stop on it and be reported `Stalled`.
- **A unit can be held on the tip of a wedge of ground.** Measured once, with a
  harness that is not in the repository: a unit of either way of turning that
  stands on the tip of a wedge of ground, where two walls meet at 45 degrees
  (the generated mazes of the tests have such tips), can have its heading into
  one wall and its slide along that wall into the other. Every step then moves
  it 0 mm. The same was seen in an inner corner of 90 degrees. Avoidance keeps
  choosing such a heading: when the velocity a unit wishes for itself already
  meets a wall that the unit touches, the walls count for none of the
  velocities it tries, so only the neighbours decide. The held units were
  counted over the crowd and group runs of the `random` tests (5 crowd runs, 4
  group runs and the 4 with the same units sent one by one, 12 maps each), a
  tick being counted when the speed of a unit is a quarter of its top speed or
  more and its own step moves it less than a tenth of that speed: slowing units
  were held so on 45,950 unit-ticks, the longest run of one unit 502 ticks,
  nearly all of them in the mazes (1 tick on open ground). It is not what causes the deep overlaps of
  driving units: of 33 pairs of driving units 100 mm deep in an early form of
  the rules, 10 had a held unit.
- **Driving units.** These limit a unit whose kind drives through its turns
  (`Turning::Driving`; see Turning and Driving units under Moving units):
  - *Turning.* There is no fixed least turning radius: a driving unit that goes
    slower turns tighter, and one at rest turns on the spot. There is no
    reverse gear and no three-point turn. There is no turn acceleration: a unit
    reaches its turn rate at once. There is no arrival heading: a unit ends
    facing the way it came.
  - *Routes.* Routes are planned for a disc that can turn on the spot, not for
    a turning circle. So a unit that drives through its turns swings wide of
    its route where it turns about, nearly 2 turning radii to the side in a
    U-turn at speed, and is held by walls more than a unit that slows for its
    turns: the large unit of the tests on 592 ticks against 300 over the town
    routes (see Lone driving units, measured under Moving units).
  - *`stall_ticks`.* `stall_ticks` must be longer than the time of a half turn,
    or a unit that turns about can be reported `Stalled`:
    `FollowSettings::with_turn_time` adds that time.
  - *Slow turners.* A kind whose turning radius at top speed is many times its
    own radius is not served. The three kinds of the tests have one of at most
    1.7 times their own radius. A kind with a turning radius of 10 times its
    own radius was served by neither way of turning (measured while the rules
    were chosen, with a harness that is not in the repository). Slowing for its
    turns, it went round and round a goal that it had overshot. That is a limit
    of slow turners with `Turning::Slowing`, and it was so before a kind could
    drive through its turns.
  - *Avoidance.* Avoidance judges straight velocities, not the arc of a unit
    that drives through its turns, and the rule that slows such a unit (see
    Units that drive under Crowds) looks at units, not at walls.
  - *Turning to and fro.* The crowd's guard against it (see Units that drive
    under Crowds) is the crowd's alone. A game that steps its own units with a
    `Follow`, `avoid::choose` and a `Mover` can be left with a driving unit
    that turns to and fro by a corner and is reported `Stalled`: measured once,
    in the 22,242 cases above with no crowd, 2,292 driving units did not get
    past the corner, and every slowing unit did. In a crowd, with a neighbour
    within reach, the guard waits a half turn and `avoid.patience`, and with a
    short `stall_ticks` the unit can be reported `Stalled` first.
  - *Towns.* In a town with no new routes driving units overlap more: 113
    pairs 100 mm deep with a half turn and 82 with a quarter turn, against 66
    (see Groups of units that drive under Groups).
  - *Settling.* Driving units settle on their spots less exactly than slowing
    units (see Groups of units that drive under Groups). A kind that must hold
    a tight formation is best served by `Turning::Slowing`. A pivot of a
    quarter turn is between the two by one measure and no better than a half
    turn by another: in the crossing of two groups every unit ends on its own
    spot in 15 of 68 runs slowing, 12 with a quarter turn and 9 with a half
    turn; on open ground 41 of 50 settled units are within 200 mm of a spot
    slowing, 38 of 60 with a quarter turn and 60 of 90 with a half turn.
  - *A small pivot.* A pivot of 15 degrees is slower than slowing for turns:
    the figures are at the end of Lone driving units, measured under Moving
    units.
- **Avoiding.** Avoidance is sampled: a unit tries a fixed set of velocities, so
  in a crowd units can still touch, and separation resolves it. A unit looks
  at six neighbours and eight walls. Two units that meet head on in ground
  only one unit wide cannot pass: one waits, or both stall and the crowd
  reports `Stalled`; backing one off is the game's choice. A crowd stalls a
  unit after 100 ticks (5 s) without 500 mm of progress, not the 40 of a unit on
  its own, and a stalled unit stops for good until it is given a route. With
  `wait_ticks` set (0, off, by default; see Waiting above), a unit held up by a
  unit ahead that is on its way and goes its way does not count those ticks, so
  a real jam reports later, by up to `wait_ticks` ticks: a queue whose head is
  stuck reports from the head back, one unit after another, and no unit later
  than `wait_ticks + stall_ticks` ticks after it last made progress. A unit
  that no such unit holds up reports as before, and so do two units that meet
  head on. Two units whose routes cross at less than a quarter turn can each
  be ahead of the other and going its way, and hold each other up for the
  whole `wait_ticks`, so a game does not set it to `u32::MAX`. In a dense
  crowd, units that get stuck in doors, or in a pocket of units that have
  arrived, report `Stalled` too (with `beside_reach` above 0 some of those
  arrive beside their place). A unit reports `NeedsRoute` only at a sight
  check at which it cannot see the corner it steers for, and then in two cases.
  It is lost: it is more than 6 m (`FollowSettings::lost_reach`) from its
  route. Or its route is shown to be cut (see Cut routes above), as when a wall
  is laid across it. A unit pushed aside by a crowd goes on, and slides along
  walls, and reports `Stalled` if that gets it nowhere, whether or not it has a
  straight walk back to its route: a unit put behind a wall with no straight
  walk back cannot tell that its route is cut, and goes on as it would without
  the test, though a wall may have been laid across its route that it cannot
  know of. A wall laid across the first leg of a route before the unit has seen
  its first point (at most one sight check) is not found either, and the unit
  is stalled. A wall laid across a leg beyond the corner the unit steers for is
  found when the unit steers for the far end of that leg, and a leg over more
  than 2048 pieces is never found cut. A crowd needs its routes
  planned again, which a game does. Among many obstacles this happens often: in
  the timing example's two armies of 250 crossing 600 obstacles, the crowd
  asked for about 361 new routes in a minute (1100 when a unit pushed off its
  leg asked for one at once). Of those 361, 337 are for units that stalled and
  24 for units that were lost: the new routes a crowd asks for come from units
  stuck among other units, and no way of following a route frees those.
  Following a corridor of polygons was built to cut the number, measured and
  removed. A unit pushed out of sight of its corner kept the pieces of ground
  that led back to it, and steered for the first corner of the funnel through
  them (the method of the path corridor in Mononen's Detour). It made crowds
  worse: the two armies asked for 414 new routes and 253 arrived, against 365
  and 270 without it, and in the mazes one unit wide 265 units arrived against
  279 (233 when a unit headed exactly for the corner). The same corridor with
  the steering as it is now was level with no corridor (341 new routes, 273
  arrived): a unit that slides along the wall gets round it as well. These
  figures, and the 1100, were measured when the example planned a new route
  from a unit's point alone; planning it from the polygon the unit is on takes
  365 to 361 and 270 to 271 by itself, as one unit on a corner shared by two
  polygons was given five routes it could not start on (see One point, two
  polygons). The test for a cut route finds nothing on ground that has not
  changed. In each of the timing example's three crowd runs with routes (a, b
  and d) it is made at 15 900 to 19 500 sight checks and calls no route cut, and
  the crowds ask for the same new routes and stall the same units as without
  it. On the random maps of the tests, 480 units put out
  of sight of their corner within 5 m of their leg, with the ground as it was,
  do as they did before there was a test: 246 arrive, 234 stall and none says
  `NeedsRoute`. On
  open ground, with no route given again, 95.4 per cent of 480 units arrive
  (twelve crowds of 40, goals a metre apart), and 98.75 per cent when each is
  given up to five new routes. Units that have
  arrived, unless told to stand firm, give way to units of their own side that
  pass and are pushed aside by them, and go back to their places when it is
  quiet (see Going home): 100 ticks after the run ends, 88 per cent are within
  200 mm of their goals. The rest are blocked in by units in their places, which
  the straight walk home cannot get round, or wait on busy ground. Between two
  units, their weights, whether they stand firm, their sides and how long they
  have been at rest tell who gives way; a member of a group in its spot also
  holds it against the push of a mate (see Groups).
- **Standing firm.** A unit that stands firm (see Standing firm under Crowds)
  holds its place and no more:
  - *It is not a wall.* Walkers pressed against it by those behind overlap it.
    In the lines and blocks of the `firm` tests the units 7 m across are
    overlapped by up to 768 mm where routes go round, and by up to 1956 mm on
    straight routes, where the walkers pile up. When the walkers have come to
    rest, none is more than 1 mm inside one.
  - *Routes know nothing of units.* A game that wants routes to go round a unit
    that stands firm lays an `Avoid` area under it. In the same lines and
    blocks, 407 of 432 walkers pass the lines and 265 of 300 the blocks on
    straight routes, and 427 and 290 with an area under each unit that stands.
  - *A goal under it cannot be reached.* A unit sent to where it would overlap
    a unit that stands firm stops beside it and reports `Stalled`, or, with
    `beside_reach` above 0, can arrive there (see Arriving beside).
  - *Dead centre.* A unit that slows for its turns and meets one head on, dead
    centre, can stall once before it gets round: of the 24 cases of the `firm`
    tests in which one unit passes one, this happens in one, and the unit gets
    past on the route that it is then given again.
- **Sides.** A side (see Sides under Crowds) is one number:
  - *No alliances but equal numbers.* Two units are of one side when their
    numbers are equal and of two sides when they are not. No side is more of an
    enemy than another.
  - *A unit on its way never stands.* Two units of two sides that are both on
    their way avoid and push each other by weight, as two of one side do.
  - *Its own side still pushes it.* A unit at rest gives way to units of its
    own side, and they push it by weight. Only a unit that stands firm is
    spared, and a member of a group that has arrived, against a mate that has
    not (see Groups).
  - *As a firm unit, to another side.* What Standing firm above says of firm
    units holds for a unit at rest as units of other sides see it: it is not a
    wall, routes know nothing of units, and a goal under it cannot be reached.
  - *Another side can still move it.* A unit of another side that has been at
    rest longer moves it, also as that one steps aside for its own side: the
    unit gets out of its way, or is pushed.
  - *Crowded out of view.* A unit at rest sees its nearest `max_neighbours` (6)
    and no more, and the units of other sides that it keeps in view, firm or
    longer at rest, are neighbours like any other. With six of them nearer than
    a unit of its own that is coming, it does not see that unit, and makes no
    way for it until it is nearer than one of them.
- **Crowds of two sides get no help.** A unit at rest of the other side is not
  a wall, and routes know nothing of it. Measured once, on the five crowd runs
  of `random` (12 maps each, 480 units a run), with every second unit on one
  side and the others on another, and no area under any unit:

  | No sides / two sides | Units that arrive | New routes | Worst overlap that lasts |
  |---|---|---|---|
  | Open ground | 458 / 434 | 0 / 0 | 10 / 61 mm |
  | Open ground, new routes | 474 / 456 | 36 / 120 | 7 / 116 mm |
  | Mazes | 177 / 156 | 0 / 0 | 60 / 715 mm |
  | Mazes, new routes | 279 / 239 | 441 / 599 | 60 / 258 mm |
  | Narrow mazes, new routes | 372 / 362 | 65 / 118 | 73 / 75 mm |
  | All 2400 units | 1760 / 1647 | 542 / 837 | 73 / 715 mm |

  With no sides no two units stay 100 mm deep, and 4 pairs stay 50 mm deep;
  with two sides 19 pairs and 33. One pair decides the worst overlap. The
  `sides_crowds` test holds bars on the two sides (at least 1600 arrive, at
  most 40 pairs are 100 mm deep, the worst overlap is at most 750 mm) and the
  figures of one side exactly.
- **Groups among units that stand.** `spots_round` makes spots from the mesh
  alone. `spots_round_where` with `Crowd::taken` keeps them off units that stand
  (see Spots under Groups). Measured once, on groups of 24 or 25 units 1 m, 4 m
  and 7 m across, sent onto and through lines and blocks of units at rest of
  another side (the 30 such scenes of `firm`, 732 members each way): with the
  spots of `spots_round`; with spots kept off (*off*), asked with the full
  radius; and with the spots of `spots_round` and an `Avoid` area under each
  unit that stands (*`Avoid`*). The first two have straight routes, and the
  third routes round the areas. No unit that stands moves, and firm units of the
  group's own side give the same run (the `sides_crowds` test holds both in 8 of
  the scenes, with floors and ceilings on its own figures). Through the units no
  place that is asked about is taken, so with spots kept off those runs are the
  runs of the column Through, tick for tick.

  | | Onto | Onto, off | Onto, `Avoid` | Through | Through, `Avoid` |
  |---|---|---|---|---|---|
  | Spots on a unit that stands | 282 | 0 | 0 | 0 | 0 |
  | Members that arrive | 392 | 588 | 646 | 633 | 683 |
  | Groups that report `GroupArrived`, of 30 | 0 | 5 | 6 | 7 | 10 |
  | Furthest spot from the goal | 20.1 m | 35.5 m | 66.6 m | 20.1 m | 20.1 m |
  | Worst overlap with a unit that stands | 2753 mm | 2363 mm | 1070 mm | 1938 mm | 896 mm |
  | The same at the end | 1465 mm | 395 mm | 5 mm | 1 mm | 1 mm |
  | Worst overlap of two members | 2921 mm | 2545 mm | 1985 mm | 2577 mm | 2230 mm |
  | The same at the end | 1994 mm | 714 mm | 1975 mm | 1909 mm | 187 mm |

  - *With the three settings of `for_groups` in 0.11.0.* The runs of the table
    are with `for_radius`. Measured once, with a harness that is not in the
    repository, on the 30 scenes onto the units with spots kept off and up to
    five new routes a member (the column Onto, off: 588 members, 5 groups, 972
    new routes). With `spot_swap_after` 20 and `wait_ticks` 300 as well, 703
    members arrive and 18 groups are done. With `beside_reach` at 16 times the
    units' radius too, which makes the three, all 732 arrive and all 30 groups
    are done, on 13 new routes, and 130 members arrive beside their spots, the
    furthest 43.6 m off (units 7 m across, with 56 m of reach). No spot is on a
    unit that stands, no unit that stands moves, and every run comes to rest.
  - *A spot on a unit that stands stays taken.* This is the column Onto. Of the
    282 members with such a spot, 266 end `Stalled` after their five new routes,
    so their group is not done, and 16 say `Arrived`; 2 of the 282 end within
    200 mm of the spot. With `beside_reach` above 0 such a member can arrive
    beside it (see Arriving beside).
  - *A unit that stands is not a wall.* Members pressed against it overlap it,
    and members pressed among such units overlap each other and can stay so:
    the worst figures are of units 7 m across. It is so without `set_firm` and
    `set_side` as well: units of weight 100 in the place of the units that
    stand give the same figures in all 30 scenes through and in 28 onto. In the
    other 2 a member waits for its spot among units of another side or firm
    ones, where it sets out among heavy ones of its own side (see A home that a
    unit stands on). The worst figures of the column Onto are those of one of
    the 2, where, with one member waiting, another goes through the line on its
    way to its spot, 2753 mm into a unit that stands and 2921 mm into a mate;
    at the end of that scene no member is more than 6 mm inside a unit that
    stands, or 66 mm inside a mate. With heavy units in their place the worst
    of that column are 2049 mm and 2599 mm.
  - *They come to rest.* Each of the 40 runs of the `sides_crowds` test (8 of
    the scenes, onto and through, with and without the areas, and onto with
    spots kept off) is carried on for 4,000 ticks with no new route given, and
    in the last 500 no unit changes place. Measured once, the same holds in all
    150 runs of the 30 scenes. With the spots of `spots_round`, 0.10.0 still had
    a unit moving in 20 of the 32 such runs of the test and in 78 of the 120 of
    the scenes.
  - *Spots kept off against an `Avoid` area.* The area still brings more in,
    646 against 588, and one more group, and at the end no member is more than
    5 mm inside a unit that stands, where with spots kept off two members of one
    of the 30 scenes are further inside one, by up to 395 mm. But its spots lie
    further off, up to 66.6 m from the goal against 35.5 m, at the end two
    members can overlap each other by 1975 mm (714 mm with spots kept off), and
    the areas have to be laid and lifted.
  - *A firm member takes places too.* A member of the group that stands firm
    reads as taken until the game releases it. A game that wants its place
    free releases it before it asks.
  - *A unit counts where it stands.* A unit that waits to go home is at rest,
    and takes the place it is at, not its home. A unit on its way takes none,
    and nor does a unit of the group's own side that does not stand firm, which
    makes room: so two groups of one side sent to one goal can be given the same
    spots. The spots are asked for once, and a unit that comes to stand on one
    later is not seen. A game can test more in `keep`, such as whether another
    group's member has its `Crowd::spot` there.
  - *The centre can be under a unit.* The centre of the spots stays where it is
    whether or not the test takes it, so it, and the end of the group's route,
    can be under a unit that stands. In the scenes onto the units it is the
    goal, in the middle of them.
  - *Groups of more than one class.* A spot that is moved onto a narrower
    class's mesh with `nearest` (see `move_group_by_layer` under Groups) is not
    tested again unless the game does it.
  - *The cost.* `taken` looks at every unit for each place, and a search that is
    refused most places asks about many. The worst case measured, 25 spots in
    the middle of 400 units that stand, asks about 649 places and takes 8.2
    million instructions, where `spots_round` takes 19 thousand (measured with a
    probe that is not in the repository; the timing example times the same
    case).
  - *The route to a group with areas can end far from the goal.* The centre of
    the spots is the nearest ordinary ground that the first unit can reach,
    within 100 m. With the areas, a goal in the middle of a block of units 7 m
    across is up to 43.75 m from it, and `find_path_toward(…, goal, 500)`, as in
    the example under Groups, gives `GoalOffMesh`: it did in 24 of the 30
    scenes. Give it the reach of the spots, `find_path_toward(first.point, goal,
    100_000)`, which is the route to that centre; or find the centre with
    `nearest_reachable(first, goal, 100_000)`, route to it with
    `find_path_between` and make the spots with `spots_round_at`.
- **A home that a unit stands on.** A unit does not set out for a home that is
  covered (see Going home), and waits for as long as it is: it keeps its home,
  does not try to swap homes with a mate, as it is not going home, and keeps
  the crowd building its grid of units each tick. Spots kept off units that
  stand (`spots_round_where` with `Crowd::taken`) send no member to a spot
  that such a unit is on; a unit that comes to stand on a spot later covers it
  as it covers any home.
  - *Who stays.* A unit that stands to the one that waits covers its home only
    if it stays there: if it does not wait to go home (a firm unit, a unit at
    home or with no home, a member that has stopped trying), or if it waits and
    its own home is covered.
  - *One that waits and cannot go does not stay.* A unit that waits to go home,
    and whose own home is not covered, covers no other home, whether it can set
    out or not: it may have no sight of its home, or traffic may keep it
    waiting. A unit whose home it is on sets out as it would without the rule.
  - *A small overlap is not seen.* A unit that would overlap one on its home by
    `follow.arrive_reach` or less sets out: beside one such unit there is room
    within reach of the home.
  - *A walk already begun goes on.* A unit that is going home when another
    comes to stand on its home goes on with that try, and the rule holds it
    from then on. A mate in a swap of spots sets out at once, covered or not.
  - *A heavy unit of its own side* that is not firm takes only a small share of
    a push, and yet covers no home.
  - *Far off is not seen.* The unit on the home is looked for in the cells
    round it, which are at least `reach` (8 m) wide: one further from the home
    than that can be missed. Only units so wide that two radii less
    `follow.arrive_reach` are more than `reach` can be on a home from so far.
  - *`home_quiet` 0* turns the rule off: such a unit sets out without counting.
- **Patience over several walks.** A unit's patience is counted over all its
  walks to a home (see Going home), and two things follow.
  - *A push between two walks can leave little of it.* A unit that is pushed
    back while it does not walk, to no more than `home_reach` further off than
    where its count began, has what is left of its patience to get nearer than
    it had been. With little left it can give up on the way, as a unit that is
    pushed back while it walks can.
  - *A unit that barely walks takes long to give up.* One that is stopped in
    the tick after it sets out counts one tick for each setting out. A unit
    that is released for 21 ticks and told to stand firm for 21, by turns,
    walks in one tick of 42, and its 200 ticks of patience take 8,400 or more.
- **The overlap bars are noisy.** The tests of `random` hold their bars on
  overlaps over 12 maps a run, and one pair can decide a run. Measured once on
  36 maps, slowing units break some of those bars of 100 mm: 145 mm in the
  crowds of units half a gap wide in mazes, 412 mm between two units of one
  group in the groups of that width, and 125 mm between two units of different
  groups in the groups one gap wide.
- **One set of distances.** A crowd has one set of distances, so a crowd of
  very different sizes of unit uses those of its widest (see
  `CrowdSettings::for_radius`), and its smaller units pass corners, arrive and
  are lost at distances that are longer than they need. Those that
  `for_radius` makes were measured on one kind of map, the generated towns of
  the tests, and are a starting point.
- **Groups.** A group keeps no shape on the way: members go at the slowest
  member's speed, along one route (one for each layer, in a group of more than
  one class), and each takes its spot only at the end. A member pushed off its
  spot after it arrives goes back when it is quiet, which can take some seconds
  (see below), unless it stands firm or has stopped trying (see A member of a
  group that is not done can rest off its spot). Spots are on a square lattice
  in sight of the goal, so a goal in a small room has room for few, and a group
  of more than about 3,200 gets no more. The assignment costs about *n*³ steps:
  about 0.05 ms for 50 units, 1.4 ms for 200 and 9 ms for 400 (see the timing
  example), so a very large group should be split, and a group of a thousand
  units, about 0.12 s (measured once), is a call to make in parts, or over
  several ticks. In the test of 48 groups of 10 on open ground with no route
  given again, 75.0 per cent of the 480 units arrive and 5 of the groups arrive
  whole, against 73.8 per cent of the same units sent one by one to the same
  spots (stage 2's units, each to a goal of its own, do 95.4); with a route to
  its own spot for a member that stalls, up to five times, 91.0 against 91.0
  per cent. In mazes one unit wide, with members given routes up to five times,
  49 per cent of the 380 units arrive, against 55 per cent of the same units
  sent one by one and 73 per cent of units each sent to a goal; with units half
  as wide, 73 per cent of the 440, against 76 and 98. A member that has arrived
  is within 200 mm of a spot of its group 100 ticks after its group is done in
  82 per cent of the cases on open ground with no route given again, and in 56
  per cent where members are given routes again and many are still on their
  way, not the 90 per cent with none more than a metre away that would be
  wanted; 300 ticks after, it is 96 per cent and 73 per cent. A return takes
  longer than 100 ticks: a unit waits 20 ticks for quiet, 20 more to see that
  it is held up, and each swap of homes that passes a hole outward is about 50
  ticks more, with two or three mates between the hole and the unit. On 60
  maps, 100 ticks after, 68 per cent are within 200 mm and 87 per cent after
  300 (71 and 80 without swaps), and 18 of 280 are more than a metre away after
  300 (35 without). With a unit's own goal, which has no unit in place beside
  it, it is 88 per cent after 100. A member goes back only when no unit on its
  way has been within 4 m of it for a second, so on busy ground it waits: in
  the mazes with units half as wide, the 8 groups that arrive whole have 38 per
  cent of their members within 200 mm of a spot 100 ticks later, the median 826
  mm, and 45 per cent after 300 (the median 252 mm). Those figures are with the
  default settings. With the three settings that `for_groups` had in 0.11.0
  (see Groups), measured once with a harness that is not in the repository, 468
  of the 480 units arrive and 38 of the 48 groups are done on open ground with
  no route given again, against 425 and 21 with the two switches alone; with
  routes given again, 474 and 42 against 456 and 34. In mazes one unit wide the
  settings do little: 207 of the 380 arrive, against 195, and 1 of the 38
  groups is done with either. With `for_groups` as it is now, measured once in
  another way, each run carried on until all is at rest: on open ground with no
  route given, 478 of the 480 arrive and 46 of the 48 groups are done (469 and
  39 with the three settings of 0.11.0, measured the same way), and in mazes
  one unit wide with routes given up to five times, 286 of the 380 arrive and 8
  of the 38 groups are done (238 and 3). In the maze runs of both widths a
  group can hold units on ground that does not join its spots. Such a member is
  given, when it reports, a route toward its spot (`find_path_toward`) that
  ends at the nearest point it can reach, up to 3 m from the spot, and it
  counts as arrived there: 23 units with the default settings, measured once.
- **Swapping spots.** Off by default (`spot_swap_after` 0; `for_groups` turns
  it on), because it changes what a member of a group does while the group
  walks: where it is on, a member that is kept out of its spot by mates that
  have arrived takes the spot of the mate in its way, and the mate takes its
  place: `Crowd::spot` is not the spot a member was sent to for long, and a
  mate that said `Arrived` is then on its way to a spot, perhaps a long way off
  and behind others, so a game that counts `Arrived` events counts members that
  are not yet in place. It happens often: measured once, in the 36 runs on
  empty ground that Arriving beside, below, tells of, with 4660 units, a mate
  that has arrived is sent on 4580 times with the three settings of
  `for_groups` in 0.11.0 and 5083 times with the two switches alone.
  It helps a member that mates keep out. It does not help a member that cannot
  stop on its spot: a unit that turns slowly (the large units of the town order
  of the tests, 1820 mrad/s, with the default distances) was seen circling its
  spot at 0.1 to 0.4 m, at a speed that does not let it stop within
  `follow.arrive_reach` (100 mm) of it, which no swap changes; a wider
  `follow.arrive_reach` does (the town order of the tests has 700 mm, from
  `CrowdSettings::for_radius(3500)`). Nor does it help a member that no mate
  keeps out: a member with no mate to swap with, or none that makes the two
  nearer, reports `Stalled` as it did (with `beside_reach` above 0 it can
  arrive beside its spot instead). A swap finds a route, so a tick in which a
  member swaps allocates. Members ask in ascending id order, each reading the
  crowd as the members before it left it, and the answer depends on that order
  where two ask in one tick.
- **Trying again.** Off by default (`retries` 0; `for_groups` sets it to 8,
  with `retry_cap` 4). Where it is on:
  - *The game hears later.* A unit that cannot get to its place is reported
    only when its tries are used up. After each try it goes on until it would
    report again, which for a stall takes `stall_ticks` without progress, and
    more where it waits behind others (`wait_ticks`). With no way to its place
    it reports at once.
  - *It allocates.* A try finds a route. A tick in which none is made allocates
    nothing more than with the setting off.
  - *A unit over the cap waits.* With `retry_cap` above 0 it says nothing until
    its turn, so a game does not hear of it, or of a way that is cut, in the
    tick in which it stalls.
  - *It goes to its place or reports.* The crowd does not send a unit as near
    to its place as it can get, or to another place: that is the game's.
- **Closing up.** Off by default (`close_up_every` 0; `for_radius` does not set
  it, and `for_groups` turns it on, every 100 ticks, 24 times). Where it is on
  (every figure here measured once, on top of the three settings that
  `for_groups` had in 0.11.0, unless it names others):
  - *A tick with a pairing is longer.* A pairing takes time that grows as the
    cube of the size of the group. The one in the tick in which a group is done
    costs, on open ground, 0.65 million instructions for 100 members, 2.3 for
    200, 10 for 400 and 57 for 800, and a later one less; units that stand
    elsewhere add next to nothing. Where members do not see the spots that an
    answer gives them it is solved again, up to 8 times a layer.
  - *It allocates.* The first pairing of a group allocates 18 to 28 times, for
    groups of 25 to 800, and each later one 7 times, all in the solver. A tick
    with no pairing allocates nothing more than with the setting off.
  - *The block shuffles after it is done.* On the six scenes of Closing up
    under Groups the last unit stops 582 ticks (29 s at 20 a second) after the
    last group is done at the median, and 1,232 at the most; from ten starts
    each, 624 and 2,713, and with `for_groups` as it is now, 652 and 3,807.
    `GroupArrived` says no more than before: the block is not yet filled then,
    and nothing says when it is.
  - *A few spots stay empty.* On those scenes from ten starts each (60 runs,
    30,000 units), 23 spots are empty when all is at rest, in 7 of the runs: 2
    to 4 in a run, of 200 to 800. With `for_groups` as it is now, 35 spots are,
    in 7 of the runs, 3 to 9 in a run. The members that should fill them rest
    off them when the 24 pairings are used up. Why they do not get in was not
    looked into on the built code.
  - *A full block is harder to leave.* With every fourth member of a group at
    rest sent 40 m away from inside its block, 7 of 15 reach their new spots
    from a group of 60 that was closed up, against 10 without closing up, 5 of
    25 from one of 100, against 21, and 14 of 50 from one of 200, against 17.
  - *Another group's way may be shut.* A group that is closed up stands where
    another one may want to pass. In the 48 random runs of the `random` tests
    with the three settings of 0.11.0 and `retries` 8, no run has fewer units
    arrive than without closing up, and 1,579 of 1,780 arrive against 1,572.
    That is not so on every map: of 300 more runs of the same kind, 6 have
    fewer and 23 more. The rule of the unit that is getting nowhere (Closing up
    under Groups) is what holds this: without it 4 of the 48 runs had one unit
    fewer and 2 one more, and of the 300, 12 had fewer and 10 more.
  - *Two groups on one goal stay apart from their spots.* Each group is closed
    up on its own spots, and where those of two fall on one another neither can
    be filled. With two groups of 60 sent from opposite sides to goals 0 to 3 m
    apart, 21 to 37 of the 120 end on their own spots, against 15 to 24 without
    closing up, and the last unit stops 2,000 to 2,900 ticks later.
  - *A group that is never done is not closed up,* nor is one disbanded.
- **Arriving beside.** Off by default (`beside_reach` 0; `for_groups` turns it
  on). Where it is on (the figures here are with it on top of `spot_swap_after`
  20 and `wait_ticks` 300, the three settings that `for_groups` had in 0.11.0,
  and without the early test):
  - *`Arrived` does not mean in place.* A unit can say it from as far from its
    place as the reach. In the town order of the tests, with 56 m, 27 of the
    180 units say it further than `follow.arrive_reach` (700 mm) from their
    spot, the furthest 22.3 m off. In the 32 runs of groups among units that
    stand (below), 176 of 784 do, the furthest 24.2 m off. Measured once, with
    a harness that is not in the repository, in 36 runs on empty ground with
    those settings for 500 mm (one group of 10, 25, 60, 100 or 200 units, or
    two of 25 to 200 that cross, with spots 1.2 m or 1.1 m apart, with no new
    route and with up to five), 423 of 4660 units arrive beside. At rest, 106
    of them are within 200 mm of the spot that is then theirs, 229 within 200
    mm of a spot of their group, and 87 more than two radii from every spot.
  - *An order ends; a block is not filled.* In those 36 runs 1409 units end
    within 200 mm of their own spot, against 1803 with the two switches alone,
    while 2841 end within 200 mm of a spot of their group, against 2739. Of a
    group of 200 that goes alone, over its four runs, 429 of 800 end within
    200 mm of a spot, against 388 with the switches and 333 with the default
    settings. Closing up is what fills a block: with `for_groups(500)` as it is
    now all 4660 units of the 36 runs end on a spot of their group, one to a
    spot.
  - *The reach bounds the arrival, not where the unit ends.* The unit goes to
    its place when it can, and can end anywhere that walk leaves it. When the
    runs are at rest, 2 of the 27 are within 200 mm of the spot that they said
    it for, and 17 within 200 mm of their home, which a swap of homes can have
    changed. Of the 176 those are 9 and 70. Of the 423 on empty ground, 7 end
    further from their spot than the reach of 8 m, the furthest 11.8 m.
  - *A unit is asked once,* when it would report `Stalled`, unless
    `beside_after` is above 0 (Arriving beside early, below). One that stalls
    before units at rest take its place or close its way stays `Stalled`.
  - *One distance for the crowd.* `beside_reach` is one number, and a crowd of
    several sizes gives `for_groups` the radius of its widest (see Groups). So
    a narrower unit can say `Arrived` from further off, counted in its own
    radii.
  - *Overlaps.* Measured once. In the `random` groups, one run has two members
    250 mm deep for 11 ticks running, against 101 mm with the two switches
    alone and 82 mm with the default settings; 4,000 ticks later no pair is
    overlapped with any of the three. In the town orders the deepest that lasts
    11 ticks is 1362 mm, against 1325 mm without the reach; with new routes
    they come to rest with no pair more than 1 mm deep, and with none, one run
    rests 10 mm overlapped. In the 32 runs among units that stand it is 2788 mm
    against 2519 mm, and at rest the deepest is 1994 mm with the rule and
    without it, between units 7 m across; a pair is more than 100 mm deep at
    rest in 1 of those runs with the rule and in 3 without it. In the 36 runs
    on empty ground it is 123 mm, against 304 mm with the switches alone.
  - *It helps most onto units that stand.* The 8 scenes of the `sides_crowds`
    test, 196 members in all, each sent onto the units that stand and through
    them, on straight routes and round `Avoid` areas, with `spot_swap_after`
    20 and `wait_ticks` 300, measured once with a harness that is not in the
    repository. (With `for_groups` as it is now, onto them all 196 arrive and
    all 8 groups are done on each kind of route with no new route, 132 and 70
    arriving beside, which the `sides_crowds` test holds; through them 172 and
    195 arrive and 5 and 7 groups are done, on 49 and 2 new routes.)

    | | Onto | Onto, `Avoid` | Through | Through, `Avoid` |
    |---|---|---|---|---|
    | Members that arrive, no reach | 120 | 189 | 169 | 195 |
    | Members that arrive, with the reach | 196 | 196 | 170 | 195 |
    | Groups done of 8, no reach | 1 | 5 | 4 | 7 |
    | Groups done of 8, with the reach | 8 | 8 | 5 | 7 |
    | New routes, no reach | 434 | 90 | 183 | 41 |
    | New routes, with the reach | 2 | 8 | 160 | 14 |
    | Arrivals beside, with the reach | 116 | 31 | 13 | 16 |
  - *What was tried.* Before the rule was built, other forms of it were
    measured in prototypes, and these were dropped:
    - With no test of sight and no reach, a unit said `Arrived` 252 m from its
      place.
    - A reach taken from the spots of the unit's group is shorter for a spot in
      the middle than for one at a corner, and was 45 m where spots were
      spread.
    - A search of the pile of units at rest for a chain to the place had no
      bound on its length (40 m), and did no better than the plain reach.
    - An arrival beside that took its share of a mate's push left two units
      overlapped by 162 mm for good.
    - A rule for members of groups only gave the same figures for the groups,
      but left out lone units sent to one point, the plainest case of a place
      that is taken.

    The built rule was also measured with a reach of 8 m for every size: 738 of
    the 784 units of those 32 runs arrive and 23 of the 32 groups are done,
    against 757 and 28. For units 7 m across 8 m is little over 2 radii.
- **Arriving beside early.** Off by default (`beside_after` 0; `for_radius`
  does not set it, and `for_groups` turns it on, with 20 ticks and 8 radii).
  The figures here are with 20 ticks and 8 radii on top of the three settings
  that `for_groups` had in 0.11.0, `retries` 8 and closing up every 100 ticks,
  24 times (measured once, with a harness that is not in the repository, unless
  a test is named). `for_groups` adds `retry_cap` 4 to those: with it the six
  scenes below give 2.82 times a lone unit's walk (4.53 at the worst), and the
  last unit stops 2,642 ticks after the order in the mean.
  - *Orders end sooner.* On the six scenes of Closing up under Groups, from ten
    starts each (30,000 units in 100 groups), the last group of a run is done
    after 2.83 times a lone unit's walk in the mean (4.53 at the worst) against
    4.37 (8.97) without the early test, and the last unit stops 2,620 ticks
    after the order in the mean against 3,375. 10, 25 and 60 units sent one by
    one to one point all arrive with no route from the game, in 236, 335 and
    629 ticks (an `orders` test holds these) against 319, 614 and 927.
  - *But more arrive off their spots.* In those 60 runs 46 per cent of the
    members of a run stand on a spot in the tick in which their group is done,
    in the mean over the runs, against 60; 12,129 arrivals are beside, against
    5,097; and when the runs are at rest 35 spots are empty, against 23 (99.9
    per cent of the members end on a spot either way).
  - *A block can take longer to settle after it is done.* In the same runs the
    last unit stops 650 ticks after the last group is done at the median,
    against 624, and 3,807 at the most, against 2,713; 5 of the 60 come to
    rest later after the order than without.
  - *Further off.* The furthest that a unit says `Arrived` from its spot grows
    from 24.2 to 27.7 m in the 16 runs onto units that stand, from 11.5 to
    22.9 m in the 16 through them, and from 22.3 to 24.0 m in the town orders.
    A `sides_crowds` test holds the 27.7 m, in the run in which it grows most
    onto them: from 14.4 m.
  - *Overlaps.* The deepest that any two units are inside each other for 11
    ticks running is the worst of one pair in a few runs, and moves either way:
    3,216 mm against 2,788 in the 16 runs onto units that stand, 1,596 against
    1,362 in the three town orders, and 11 against 7 in two groups that start
    shifted. 0.11.0 has the same three as the runs without the early test, so
    each is more than 15 per cent deeper than 0.11.0's. Over 31 town maps, and
    over all 60 runs onto units that stand, the mean over the runs of the
    deepest in each is 1,298 against 1,332 mm and 541 against 548, and the
    worst 2,333 against 2,080 and 3,216 against 2,788. Asking a unit early only
    where it stands clear of other units was tried and dropped: onto units that
    stand the worst became 2,660 mm, and on the town maps 3,700.
  - *A single run can lose members.* A route takes no account of units at
    rest, so a unit that is still on its way when others come to rest across
    its route is shut out, and each new route of the crowd runs into them
    again. The early test brings units to rest sooner, and so changes which
    units this happens to. In the 48 random runs of the `random` tests 1,569
    of 1,780 arrive against 1,579 without it, and in one maze 31 of 40
    against 37. In the four of those runs that were traced, the units that
    shut the way mostly stand on their own spots, and the lost unit comes in
    when any one of several units is kept from arriving early. Of 300 more
    runs of the same kind 38 have fewer and 40 more (8,926 of 10,690 arrive
    against 8,920). With the early test off, a `spot_swap_after` of 19 or 21
    in place of 20 moves as many: 32 and 47 have fewer, 37 and 41 more.
  - *The reach matters.* With the early test as the only addition to those
    three, 4 of the 95 units sent one by one to one point report at 4 radii,
    and none at 8. With `retries` 8 and closing up too, the last group of a run
    on the six scenes, from three starts each, is done after 3.48 times a lone
    unit's walk in the mean at 4 radii, against 2.77 at 8; and at 16 radii a
    unit says `Arrived` up to 54 m from its spot onto units that stand, and 49
    m in the town orders.
- **A member of a group that is not done can rest off its spot.** A member that
  stays `Stalled` or `NeedsRoute` keeps its group not done (see Leaving). While
  it is not done, a member that has arrived, is off its spot and does not stand
  firm keeps its spot for its home. It tries to get back while a mate of its
  group is on its way, and stops trying when its patience runs out with none
  (see Going home). A member also waits off a spot that a unit which stands to
  it is on and stays on (see A home that a unit stands on). With
  `beside_reach` above 0 a member that units at rest keep off its spot can
  arrive where it stands, and more groups are done (Arriving beside).
  In the `groups` test five units 4 m across are sent to a
  goal on open ground, with `for_radius` and up to five new routes a member.
  The first is pushed off the spot in the middle onto the spot of the second,
  which stays `Stalled`. The first moves in 696 of 20,000 ticks, last in tick
  987, and then rests 4.4 m from its spot. The group is not done, and a game
  ends it: it calls `stop` for the member that stays `Stalled`, or sends it
  elsewhere with `set_route`, and the group reports `GroupArrived` if the others
  have arrived; or it calls `disband`, which reports nothing. After `stop` or
  `disband` the member that rested tries once more, gives up, takes the place it
  is at for its home, and rests. With `spot_swap_after` 20 the two swap spots and
  the group is done at tick 165. Among units that stand, with the default
  settings, groups are often not done (see Groups among units that stand).
  - *A game that gives routes without end.* While a mate is on its way a member
    keeps trying, so such a game keeps it trying.
  - *It rests off its spot.* A member that stopped can stand on a mate's spot.
    If it is pushed, it does not go back until its group is done or ended, it
    leaves the group, or it gets a new route or spot.
  - *A member that stalled can stay pressed among its mates.* A member that has
    arrived takes none of the push of a mate that has not (see Holding a spot),
    so a `Stalled` member among mates at rest takes all of it, and stays where
    the pushes cancel. Measured once, in one of the 30 scenes of Groups among
    units that stand (units 7 m across sent through a block, with `Avoid`
    areas): a `Stalled` member ends overlapped with three mates, by 187 mm
    with one, and stays so. Until 0.10.1 the mate that kept walking worked it
    loose: the overlap was 119 mm at the end of that run and 19 mm 2,000 ticks
    later. Over the 30 scenes this overlap at the end is less in 6, more in
    this one and the same in 23.
  - *A late new route.* The rule reads the crowd in the tick in which a
    member's patience runs out, and a mate that has reported is not on its way
    until it has its new route. So a game gives a member its new route in the
    tick of the report.
  - *Until 0.10.1* such a member set out again and again, for ever: in the test
    above the first unit moved in 16,863 of 20,000 ticks. Measured once with
    0.10.0, with the 144 runs of `turning_groups` carried on for 20,000 ticks
    past their end and no new route given in that time: 390 of their 534 groups
    were not done, and a unit still moved in 74 of the runs.
  - *At scale.* With no new route given after their end, the 48 group runs of
    `random` and the six runs of `town` come to rest: carried on for 4,000
    ticks, no unit changes place in the last 500. With 0.10.0 a unit still did
    in 31 of the 48 runs (129 units) and in 5 of the 6 town runs (23 units).
    Measured once, with the 144 runs of `turning_groups` carried on for 20,000
    ticks as above: no unit changes place more than 1,940 ticks past the end of
    its run, and 390 of their 534 groups are not done, as with 0.10.0.
  - *Sent again later.* In the same 48 runs, after those 4,000 ticks, the game
    gives each member that is `Stalled` or `NeedsRoute` a route to its spot,
    and one more each time it says so again, up to 5. 5,000 ticks later 1,460
    of the 1,780 members have arrived and 105 of the 178 groups are not done.
    With 0.10.0 it was 1,472 and 104, and a unit still moved in 25 of the
    runs. Both figures move with how long the game waits before it sends
    again. Measured once, for waits of 0 to 8,000 ticks in place of the 4,000:

    | Wait, ticks | 0 | 250 | 500 | 1,000 | 2,000 | 4,000 | 8,000 |
    |---|---|---|---|---|---|---|---|
    | Groups not done, 0.10.0 | 110 | 106 | 108 | 98 | 108 | 104 | 106 |
    | Groups not done, now | 102 | 108 | 105 | 104 | 105 | 105 | 105 |
    | Members arrived, 0.10.0 | 1,468 | 1,488 | 1,472 | 1,480 | 1,476 | 1,472 | 1,474 |
    | Members arrived, now | 1,483 | 1,472 | 1,463 | 1,464 | 1,460 | 1,460 | 1,460 |

    Over the seven waits 0.10.0 left 740 groups not done and had 10,330
    arrivals; now 734 are left and 10,262 arrive, 0.66 per cent fewer. The
    `random` test holds the wait of 4,000 ticks.
- **Big groups.** The measure of a big group is one order that sends 60 units
  of two classes, 2 m and 3.5 m in radius, across a town that a seed makes (the
  `town` tests: three towns, 5000 ticks at 20 a second). It is run twice on
  each, with no new routes, and with a new route from its own place for each
  unit that reports `Stalled` or `NeedsRoute`, as a game does. Before, the
  order was one group for each class, with the default settings. Now it is one
  group with a route for each layer, in a crowd with
  `CrowdSettings::for_radius(3500)`, `wait_ticks` 300 and `spot_swap_after` 20.
  The figures are for seeds 1, 2 and 3 in turn:

  | | Before | Now |
  |---|---|---|
  | No new routes: units that arrive | 18, 20, 23 | 38, 33, 48 |
  | No new routes: units that report in the first 300 ticks | 32, 31, 33 | 10, 8, 0 |
  | New routes: units that arrive | 54, 55, 56 | 57, 58, 57 |
  | New routes: new routes given | 182, 187, 165 | 78, 74, 65 |
  | New routes: units still moving at tick 5000 | 6, 5, 4 | 3, 2, 3 |

  The table is for units that slow for their turns. The aim, all 60 units
  arriving when a new route is given to each that reports, is not met for them
  with these settings: 3, 2 and 3 are still moving at the end, on the last route
  they were given. With the reach, below, it is met.
  Units that drive come nearer: with a pivot of a half turn 59, 60 and 60
  arrive, and one unit of the first town is still moving at the end (see Groups
  of units that drive under Groups). With no new routes 12 to 27 of the 60
  slowing units report and stop, so a unit that reports still wants a new
  route: from the game, or with `retries` above 0 from the crowd (Trying again
  under Groups), which these figures do not have. On the three towns together
  (180 units), with each part added to those before it, the waiting rule took
  the units that report in the first 300 ticks from 96 to 21 and the new routes
  from 591 to 412; swapping spots took the units that arrive with new routes
  from 160 to 171 and the new routes from 412 to 331; and `for_radius` took the
  units that arrive with no new routes from 96 to 119 and the new routes from
  331 to 217. One group with a route for each layer did not by itself bring
  more units in on these towns: with the default settings 165 arrived with new
  routes as two groups and 157 as one, because a member that has arrived holds
  its spot against a mate of the other class as well (see Groups). It is there
  because a route found on one class's mesh can cross ground that is blocked
  for the other (tested, in a hall with a fence that blocks the small class
  only). The two settings that are off by default stay off: what each costs is
  said under Avoiding and Swapping spots above. For the distances, see
  Distances and the size of a unit under Crowds, and One set of distances
  above. The towns are generated, and these figures say how this crowd does on
  them, not on a game's maps.

  With `beside_reach` at 56 m as well (Arriving beside), which makes the
  settings those that `for_groups(3500)` had in 0.11.0, the order with new
  routes brings in 60, 60 and 60 units, the group is done on each of the three
  towns, and 26, 27 and 6 new routes are given: 59, against 217 without the
  reach. 27 of the 180 units arrive beside their spots (see Arriving beside).
  With no new routes 42, 36 and 56 units arrive, against 38, 33 and 48,
  measured once, and no group is done. With `retries` 5 on top of the reach,
  and no new route from the game, all 60 arrive on each town, each group is
  done and no unit reports (the first town is in the suite, the other two were
  measured once). With `for_groups(3500)` as it is now all 60 arrive on each
  town with no new route, each group is done and no unit reports (measured
  once).
- **Big groups on open ground.** The `orders` tests send one group of 25, 60 or
  100 units 1 m across 150 m over empty ground, and two groups of 60 that cross
  (the figures are under Tests). The units start in a block, 1.2 m between
  centres. With the default settings none of the groups that go alone is done,
  with new routes or without: 21 of 25, 55 of 60 and 88 of 100 units arrive
  with no new route, and 24, 59 and 96 with new routes. The two groups that
  cross get 85 of their 120 units in with no new route, and are both done with
  new routes. With the two switches, `spot_swap_after` 20 and `wait_ticks` 300,
  both off by default, 24, 59, 98 and 114 units arrive with no new route, still
  with no group done, and with new routes every one of these groups is done, on
  1 or 2 new routes for a group that goes alone and 10 for the two that cross
  (10, 8, 35 and 62 with the default settings). So a game with the default
  settings cannot count on `GroupArrived` from a group of 25, 60 or 100 units
  that goes alone, even over open ground.

  More was measured once, with a harness that is not in the repository: groups
  started from the block and from five shifted starts, in each of which every
  start place is moved by up to 300 mm. The units that arrive, of one group of
  60 or 100 with no new route:

  | One group, no new route | Default | Two switches |
  |---|---|---|
  | 60 units, block | 55 | 59 |
  | 60 units, shifted | 35 to 43 | 52 to 59 |
  | 100 units, block | 88 | 98 |
  | 100 units, shifted | 52 to 71 | 85 to 97 |

  So the start in a block is kind to a group of 60 or 100 that goes alone and
  gets no new route: no shifted start brings in more units than the block does,
  and with the default settings the best of the five brings in 43, not 55, and
  71, not 88.

  Groups of 200 were measured the same way, with new routes and without:

  | | Default, no new route | Default, new routes | Two switches, no new route | Two switches, new routes |
  |---|---|---|---|---|
  | One group of 200, block | 149 | 181 | 185 | 199 |
  | One group of 200, shifted | 92 to 109 | 157 to 168 | 148 to 166 | 198 to 200 |
  | Two groups of 200 (400 units), block | 151 | 302 | 320 | 399 |
  | Two groups of 200 (400 units), shifted | 128 to 162 | 289 to 304 | 279 to 312 | 396 to 400 |

  A group of 200 is done only with the two switches and new routes. The one
  that goes alone is done from 3 of the 5 shifted starts and not from the
  block. Of the two that cross, 1 is done from the block, and 0 to 2 from a
  shifted start.

  With the three settings that `for_groups(500)` had in 0.11.0, which are the
  two switches and `beside_reach` 8 m, every group of 25, 60 and 100 that goes
  alone arrives whole and is done, with new routes and without, and the two of
  60 that cross are both done with new routes. Measured once, with the same
  harness:

  | With those three | No new route, block | No new route, shifted | New routes, block | New routes, shifted |
  |---|---|---|---|---|
  | One group of 60 | 60 | 57 to 60 | 60 | 60 |
  | One group of 100 | 100 | 99 to 100 | 100 | 100 |
  | One group of 200 | 199 | 193 to 198 | 200 | 200 |
  | Two groups of 200 (400 units) | 324 | 289 to 330 | 400 | 400 |

  With up to five new routes a member every group arrives whole and is done:
  groups of 10, 25, 60, 100 and 200 alone, and pairs of 25, 60, 100 and 200
  that cross, from the block and the five shifted starts, with spots 1.2 m and
  1.1 m apart. From the block, over both spacings, that takes 187 new routes and
  all 26 groups are done, against 589 new routes and 22 groups done with the two
  switches alone, and 3,421 new routes and 8 groups done with the default
  settings. With no new route a group of 60 or more is not always done: from
  the block, at both spacings, 4 of the 18 such groups are, and none with the
  two switches alone or with the default settings. Two big groups that cross
  with no new route fare worst: of two groups of 200, 324 of the 400 units
  arrive, and neither group is done.

  With `for_groups(500)` as it is now no group of these needs a route from the
  game. Measured once, with the same scenes: all 156 groups of them (13,980
  units) arrive whole and are done, no unit reports, and 13,975 of the units
  end on a spot of their own group, one to a spot.

  The `orders` tests hold four big orders with `for_groups(500)` and no route
  from the game: one group of 200, one of 400, two groups of 200 that swap
  ground (each is sent to where the other started, and they meet head on), and
  two of 200 that cross at right angles. In each every unit arrives, every
  group is done, no unit reports and every member ends on a spot of its group.
  The last group is done at ticks 892, 1252, 1526 and 1423, and the last unit
  stops at ticks 1317, 2909, 2452 and 2071.

  The ten groups of 50 of the timing example are sent over a map with
  obstacles. Measured once, with `for_groups(500)` in place of the default
  settings of that scene, 354 units arrive and 3 groups are done in the 1200
  ticks, against 315 and none; the game gives no route, against 615; a tick
  after the tenth makes 10.31 allocations on average, against none, as the
  crowd now finds the routes and pairs the spots inside the tick; and a tick
  takes about as long. Carried on until all is at rest, 499 of the 500 arrive
  and 9 of the 10 groups are done with no route from the game, against 353 and
  none with the three settings of 0.11.0.
- **Many units sent one by one to one point.** The `orders` tests send 10, 25 or
  60 units 1 m across, in no group, to one point on empty ground 40 m from the
  middle of their block. With the default settings 8 of 10, 8 of 25 and 17 of 60
  arrive when each is sent once, and 10, 13 and 25 when a unit that reports is
  sent there again, up to 5 times (on 5, 69 and 211 new routes); the others end
  `Stalled`. So with the default settings most of 60 units never get there.
  With `wait_ticks` 300 (`spot_swap_after` does nothing for a unit in no group)
  8, 13 and 22 arrive sent once, and 10, 21 and 46 sent again (on 6, 43 and 129
  new routes). With `beside_reach` 8 m as well (Arriving beside), the three
  settings that `for_groups(500)` had in 0.11.0, 10, 25 and 57 arrive sent once,
  and all of 10, 25 and 60 sent again, on 0, 0 and 10 new routes. With
  `for_groups(500)` as it is now all of 10, 25 and 60 arrive sent once, with no
  report, the last at ticks 236, 335 and 629 (an `orders` test holds this). A
  unit that cannot reach the point arrives beside it, of 60 units as far as 8 m
  from it with the three, and 7.2 m with `for_groups`.
- **Where a group starts.** A member that cannot see the second point of the
  route from where it stands first walks to the route's start (see Groups), so
  every member of a layer that starts without sight of that point heads for
  the same place: in the order above 44, 44 and 48 of the 60 do (tested). A
  rule by which such a member gets a route of its own to the second point, and
  none walks to the start, was built, measured and dropped; the old rule was
  its fallback where there is no such route. It was measured with `wait_ticks`
  300, before `spot_swap_after` and `for_radius` were added. On the three towns
  together (180 units) it brought no more units in: with no new routes 92
  arrived with the old rule and 87 with the new, and 21 and 45 reported in the
  first 300 ticks; with new routes 160 arrived with 412 new routes and 159
  with 432. It also broke a bar of the tests, that no two units stay
  overlapped by more than 100 mm for 11 ticks running: in
  `random::groups_half_a_gap_wide_given_new_routes_to_their_spots_mostly_arrive_through_random_mazes`
  two units of different groups stayed overlapped by 146 mm with the new rule
  and by 82 mm with the old. And the recorded run of groups lost whole
  groups, 4 to 2. No variant that was tried kept the bar and the gain, so the
  old rule stays.
- **Ground only.** A unit moves over one mesh, on the surface it is on. It
  does not climb or fall between surfaces that overlap.
- **Generation.** The input is a grid of square cells; blocked ground follows
  cell edges, and heights are used only to tell steep cells, so a generated
  mesh has none. Polygons are stacked from horizontal runs, so ground beside a
  ragged edge comes out as long thin strips.
- **Meshes cut elsewhere.** Every link must run along a whole edge on both
  sides. A mesh with obstacles already cut into it does not load; load the
  mesh without them and lay them as obstacles.
- **Tolerance.** A point within 2 mm of the mesh counts as on it when routing.

## Conventions

- Coordinates are integer millimetres (`i32`, 1 m = 1000) on the ground plane,
  and so are heights. Speeds are micrometres a tick, and angles 2^32 to a turn.
- Everything the simulation reads uses exact integer arithmetic. No floats, no
  platform math library.
- No iteration over hash containers. Ties break by polygon id.
- Polygons are convex and wound counter-clockwise.
- No engine dependency. The crate has zero dependencies.

## Using it from another project

```toml
[dependencies]
vignav = { git = "https://github.com/AlexJVig/VigNav" }
```

Or, with a checkout next to the consuming workspace:

```toml
[dependencies]
vignav = { path = "../VigNav" }
```

Rust 1.98 or newer, edition 2024; the toolchain is pinned in
`rust-toolchain.toml`.

## Roadmap

1. **Navmesh and queries.** Done, within the limits above.
2. **Generation.** Done for grids of cells, within the limits above.
3. **Obstacles.** Done, within the limits above.
4. **Steering.** Done, within the limits above.
5. **Corridors.** Done, within the limits above. The walls at each corner of a
   route are done, and so is a route that says within a sight check when it is
   shown to be cut. Following a corridor of polygons, repaired as a unit is
   pushed, was built and measured, made crowds worse, and was dropped: see
   Avoiding under Limits.
6. **A cost per area.** Done, within the limits above. Ground that carries a
   cost can be laid, combined, lifted and read back with `cost_at`, and routes
   pay it: they go round a cost area or cross it, whichever is cheaper, and
   take a straight shortcut only over ordinary ground. Followers keep to what
   their routes chose: they skip and cut corners only by a sight that never
   steps up onto dearer ground, and a member of a group that sees its route
   only by such a step gets a route of its own. Straight walks, moves,
   steering, spots and going home do not read the cost: see Kinds of ground
   under Limits.
7. **Big groups.** Done, within the limits above. A group of more than one
   class of unit is sent as one group with a route for each layer
   (`Crowd::move_group_by_layer`). A crowd can leave the ticks that a unit
   waits behind units on their way out of its stall count (`wait_ticks`), let
   a member that mates have kept out of its spot swap spots with one of them
   (`spot_swap_after`), and take distances that fit a bigger unit
   (`CrowdSettings::for_radius`); `wait_ticks` and `spot_swap_after` are 0,
   which is off, by default. On the generated towns of the tests, an order of
   60 units of two classes arrives 38, 33 and 48 with no new routes, where it
   was 18, 20 and 23, and 57, 58 and 57 when each unit that reports is given a
   new route, where it was 54, 55 and 56, with 78, 74 and 65 new routes where
   it was 182, 187 and 165. The aim, all 60, is not met by units that slow for
   their turns: 3, 2 and 3 units are still moving at the end, and a game still
   plans again for each unit that reports. Scaling all eight distances of the
   settings with the radius, and a start rule by which no member walks to the
   route's start, were built, measured and dropped: see Distances and the size
   of a unit under Crowds, and Where a group starts under Limits.
8. **Heights.** Done, within the limits above. A mesh built with a height for
   each vertex (`from_polygons_with_heights` and
   `from_linked_polygons_with_heights`) tells two surfaces apart where one
   passes over another. Lookups take the height of the surface meant
   (`locate_at`, `nearest_at`, `nearest_reachable_at`, `spots_round_at`); a
   route records the height of each of its points (`Path::heights`); a
   follower keeps its level (`Follow::through_at`, `level_gap`, 2 m by
   default); an obstacle can be laid on the surfaces in a range of heights only
   (`add_obstacle_between`); and a crowd keeps units on two levels out of each
   other's way. A mesh with no heights answers as it did, and the eight
   recorded fingerprints did not change; a ninth, `RECORDED_HEIGHTS`, holds
   what a mesh with heights answers.

   Lookups, on a flyover (a road with a deck 20 m over it) and a platform (6 m
   over a plaza, reached by a ramp): by a bare point, `locate` and `nearest`
   under the deck gave the road, whatever was meant, and all 6 spots round a
   point of the platform were on the plaza under it. With a height, each height
   gets its own surface, with the polygons numbered either way, and 6 of 6
   spots are on the platform. Obstacles, on the flyover: a crate 2 m square
   laid on the road with `add_obstacle` cuts the deck over it too, and bends
   the route along the deck from 2 points and 40,000 mm to 4 points and 40,053
   mm; laid with `add_obstacle_between` from 0 to 3 m, it leaves the deck route
   at 2 points and 40,000 mm.

   Followers, on block maps of two storeys (seeds 1 to 20, 600 routes): followed
   by the plan alone, one of the routes arrives on the storey under its goal;
   followed with heights, all 600 arrive on the level of their goal. A goal on
   ground to avoid on the deck of the flyover ended on the road under it, after
   a way round and down the ramp; it now ends on the deck.

   Crowds, on the flyover: a unit on the road and one on the deck that cross
   went up to 4.3 m and 2.6 m off the runs they make alone, and arrived 17 and
   10 ticks later; now each goes as it goes alone, tick for tick. A unit parked
   on the deck was pushed 2.2 m by a unit that drove under it; now it is not
   moved. Of two streams of 20, one along the road and one along the deck, 14
   and 10 arrived; now all 40 arrive, each as with its stream alone. Walls, on
   the platform: a unit on the plaza under the high end of the ramp was given
   both sides of the ramp, 1 m from it on the plan and 4.2 m over it; a crowd
   now gives it neither, and none of the platform's walls.

   Groups, on block maps of two storeys, measured with a loop that is not kept
   (7578 walks of a group of four from the ground to a deck, 1000 ticks, no new
   routes): 689 walks had a member that arrived on the wrong level (2094
   members); none has now. 6094 groups arrive, where 5886 did. Of the 6889
   walks in which no member arrived on the wrong level before, 6828 end the
   same on the same ticks, 26 end the same on other ticks, 31 end better and 4
   worse. The four were traced to the walls: a unit on a deck is no longer
   pushed by a wall of the ground 6 m under it.

   Speed: a mesh with no heights takes the time it took (see Tests for the
   figures of the timing example). On a mesh that carries heights (the same
   map with a height of 0 at every vertex), a tick of two armies of 250 takes
   about 0.05 ms longer than on a mesh with none, about 5 per cent.

   What stays a limit: a generated mesh has no heights; a slope does not slow a
   unit or lengthen a route; a unit has no height of its own; a deck is told
   from the ground under it only within its height less `level_gap` on the
   plan; a ramp that lies flush against the ground beside it can leave a
   follower stalled under its goal; `assign` and the swaps of homes and spots
   go by the plan, and so do the lookups by a bare point and `walls_near`. See
   Height, One point, two polygons and Generation under Limits.
9. **Units that turn on the move.** Done, within the limits above. A kind of
   unit says how its speed behaves in a turn (`Kinematics::turning`). With
   `Turning::Slowing`, the default, it slows for its turns, and turns on the
   spot where it is more than a quarter turn off, as every unit did before.
   With `Turning::Driving { pivot }`, set with `Kinematics::driving(pivot)`, it
   keeps its speed while it turns, so it drives an arc, and stands only while
   the turn left is more than `pivot`. `Follow` slows a driving unit only as
   its arc needs, `FollowSettings::with_turn_time` adds the ticks of a half
   turn to `stall_ticks`, and a crowd slows a driving unit whose nose is not
   yet clear of another unit. A unit that slows for its turns answers as it
   did, and the nine recorded fingerprints did not change; a tenth,
   `RECORDED_TURNING`, holds what driving units do.

   The figures that follow set driving units, with a pivot of a half turn
   where none is said, beside the same units slowing for their turns.

   Lone units, three kinds of 0.5, 2 and 3.5 m in radius: no driving unit
   stood for a tick on a U-turn or across the town of seed 1 of the tests,
   where the slowing units stood for 372, 326 and 1,414 ticks, and they crossed
   the town in about the same time (528,646, 299,299 and 297,988 ticks against
   529,356, 300,409 and 298,832). Walls held them more, on 492, 465 and 592
   ticks against 452, 442 and 300. A U-turn at speed takes them 1.84 to 1.92
   turning radii to the side, against 0.56 to 1.54: 9.1 m for the large unit,
   against 2.8 m. The latest arrival of the large unit from 96 starts round its
   goal is 50 ticks over the time at top speed, against 40. With a pivot of 15
   degrees a driving unit is slower than one that slows for its turns, by up to
   12 per cent in a U-turn and by 6.7 to 15.5 per cent over the starts round a
   goal. See Lone driving units, measured under Moving units.

   Crowds, the five crowd runs of the `random` tests on 36 maps each: 4264
   units arrive where 4130 did, with 1244 new routes where there were 1473
   (4162 and 1380 with a quarter turn). But a pair was 100 mm deep, for 11
   ticks running or not, on 868 ticks against 191 (761 with a quarter turn),
   most of them one stuck pair in one maze. See Units that drive under Crowds.

   Groups, the four group runs of the `random` tests on 36 maps each: 3401
   units arrive in groups where 3200 did, with 1364 new routes where there were
   1793 (3263 and 1655 with a quarter turn). Settled units are less exact: on
   open ground with no new routes, 60 of 90 members of the groups that arrive
   whole are within 200 mm of a spot 100 ticks later (38 of 60 with a quarter
   turn), against 41 of 50. In 68 runs of two groups that cross, every unit
   ends on its own spot in 9 (12 with a quarter turn), against 15. In the gap
   scene of the `groups` tests the group is done by tick 191, against 149. With
   a quarter turn, on 12 maps a run, 4 pairs were 100 mm deep, against none.
   See Groups of units that drive under Groups.

   Towns, the order of Big groups under Limits on the towns of seeds 1, 2 and
   3: with new routes 59, 60 and 60 of the 60 units arrive where 57, 58 and 57
   did, with 45, 46 and 10 new routes where there were 78, 74 and 65. With no
   new routes 37, 43 and 52 arrive where 38, 33 and 48 did, but the driving
   units overlap more: 113 pairs 100 mm deep over the three towns against 66
   (82 with a quarter turn). With new routes, a quarter turn leaves 210 pairs
   100 mm deep against 167. See Groups of units that drive under Groups.

   Speed: a unit that slows for its turns takes the time it took. The crowd
   lines of the timing example, and its line of a thousand followers, are
   within 3 per cent of what they were, with the same arrivals, new routes and
   allocations. A tick of a thousand driving followers takes about 0.02 ms
   longer than one of slowing ones, about 6 per cent, and a tick of the two
   armies of 250, driving, about 0.03 ms longer, about 3 per cent (five runs of
   each line, at a load of 5 to 14: see Tests).

   What stays a limit: a driving unit swings wide where it turns about and is
   held by walls more; there is no fixed least turning radius, reverse gear,
   turn acceleration or arrival heading; a kind whose turning radius is many
   times its own radius is not served; driving units settle less exactly, and
   overlap more in a town with no new routes; a pivot of 15 degrees is slower
   than slowing for turns; and a unit of either way of turning can be held on
   the tip of a wedge of ground. See Driving units and A unit can be held on
   the tip of a wedge of ground under Limits.
10. **Sides, and units that stand firm.** Done, within the limits above. A
    game says which units of a crowd hold their ground, and which units are
    whose. `Crowd::set_firm` tells a unit to stand firm: at rest it makes room
    for nobody, takes none of a push and does not walk home. `Crowd::set_side`
    puts a unit on a side: at rest it makes room for units of its own side
    only, and to a unit of another side on its way it is what a firm unit is.
    What was decided: a call for each, `set_firm` and `set_side`; of two units
    that stand to each other, the one longer at rest holds; a firm unit keeps
    its home; a unit that is blocked reports `Stalled`, with no new rule; and
    crushing and passing through are left out. With no unit told to stand firm
    and every unit on one side, a crowd answers as it did, and the ten recorded
    fingerprints did not change; an eleventh, `RECORDED_SIDES`, holds what
    units that stand firm and units on sides do. It closes as 0.10.0.

    One rule was refined while it was built. At first a unit at rest left every
    unit of another side out of its avoidance, and 3 of the 138 cases of the
    `firm` tests then differed from firm units: a stalled walker that made room
    for its own side stepped into a standing unit. Now it keeps in view those
    that will not move for it, one that stands firm and one longer at rest, and
    leaves the rest out before it picks its nearest. Keeping every resting unit
    of another side in view was ruled out by measurement: standing units
    crowded by stalled units of another side then moved up to 56 mm by their
    own choice.

    The figures that follow are told in full under Limits.

    Firm units, the 138 cases of the `firm` tests: no unit that stands firm is
    moved, and with units of another side in their place every unit goes the
    same, tick for tick. 407 of 432 walkers pass the lines and 265 of 300 the
    blocks on straight routes, and 427 and 290 with an `Avoid` area under each
    unit that stands. A walker goes up to 1956 mm into a unit on straight
    routes, and 768 mm on routes round. See Standing firm under Limits.

    Crowds, the five crowd runs of the `random` tests on 12 maps each, with
    every second unit on a second side and nothing laid under any unit: 1647
    units arrive where 1760 did, with 837 new routes where there were 542, and
    19 pairs are 100 mm deep where none was. See Crowds of two sides get no
    help under Limits.

    Groups of 24 or 25 sent at units that stand, in the 30 lines and blocks of
    the `firm` tests: sent onto them on straight routes, 282 of 732 spots are
    on a unit that stands, 392 members arrive and no group is done; with an
    `Avoid` area under each unit that stands, no spot is on one, 646 arrive and
    6 groups are done. Sent through, 633 and 683 arrive, and 7 and 10 groups
    are done. See Groups among units that stand under Limits.

    Speed: the lines that the timing example had print the same arrivals, new
    routes and allocations, and the median tick of each crowd line is within 2
    per cent of 0.9.0's, with the two builds run in turn. It has two new lines,
    the two armies on two sides and walkers past a row of firm units (see
    Tests).

    What stays a limit: a unit that stands is not a wall; routes know nothing
    of units; a unit on its way never stands; a side is one number, with no
    alliance but an equal one; units of one side at rest are still pushed by
    weight; there is no crushing, no passing through and no rule for an
    attacker and its target; and crowds of two sides get no help. Spots on
    units that stand, and a goal that such a unit takes, were limits here too:
    item 11 deals with both in part. See What stays the game's under Crowds,
    and Standing firm, Sides, Crowds of two sides get no help and Groups among
    units that stand under Limits.

    0.10.1 put right two ways in which a unit walked home for ever. A member
    of a group that is not done, off its spot, set out for it again and again.
    Now it tries again only while a mate of its group is on its way: with none
    it stops trying, keeps its spot for its home and rests where it stands,
    until its group is done or ended. And a unit pushed off a home by units
    that take none of the push got within reach of it, was pushed off and set
    out again. Now it does not set out for a home that a unit which stays is
    on: it waits, keeps its home, and goes when the home is free. See Going
    home and Leaving under Groups. There is no new call, setting or event.
    `RECORDED_SIDES` changed with the second rule, and no other fingerprint.

    Carried on with no new route, every group run of the `random`, `town` and
    `sides_crowds` tests comes to rest; with 0.10.0 a unit still moved in 31
    of 48, 5 of 6 and 20 of 32 of them. What it costs: a member that stopped
    rests off its spot; when a game sends the waiting members again later,
    0.66 per cent fewer arrive, over seven waits; and in one scene of 30 the
    worst overlap during the run is deeper. See A member of a group that is
    not done can rest off its spot, A home that a unit stands on and Groups
    among units that stand under Limits.

    Speed: the timing example prints the same arrivals, new routes and
    allocations as with 0.10.0, and each of its lines of units on their way
    runs within 2 per cent of the instructions that 0.10.0 ran. By the clock,
    at a load of 2.7 to 6.0, each line that moves units is within 2.5 per cent
    of 0.10.0's. One line that 0.10.1 did not touch, who takes which spot for
    50 units, reads 5.3 per cent longer, for where its code lies and not for
    what it does (see Tests).
11. **A place that is taken.** Done, within the limits above. A unit that is
    sent where others rest, and finds no room at its place, can end its order.
    `NavMesh::spots_round_where` and `spots_round_at_where`, with
    `Crowd::taken`, keep a group's spots off units that stand. With
    `CrowdSettings::beside_reach` above 0, a unit that units at rest keep off
    its place arrives where it stands, where it would report `Stalled`.
    `CrowdSettings::for_groups(radius)` turns on the reach and the two settings
    that Milestone 7 built, all three off by default. What was decided: all off
    by default; a reach of 16 radii; the rule for every unit, in a group or
    not; and no new event, as `Crowd::home` tells an arrival beside from one in
    place. With the reach at 0 a crowd answers as it did, and the eleven
    recorded fingerprints did not change; a twelfth, `RECORDED_ORDERS`, holds
    what a crowd with the settings of `for_groups` does. It closes as 0.11.0.

    The rule was tried in other forms first, in prototypes: see Arriving beside
    under Limits.

    The figures that follow are told in full under Limits.

    Town orders, the order of Big groups on the towns of seeds 1, 2 and 3,
    whose settings have the two switches already: with new routes 60, 60 and 60
    units arrive and each group is done, on 59 new routes in all, where 57, 58
    and 57 arrived, no group was done and 217 new routes were given.

    Units sent one by one to one point, and again up to five times when they
    report: of 10, 25 and 60, all arrive, on 0, 0 and 10 new routes, where 10,
    13 and 25 did with the default settings, on 5, 69 and 211.

    Groups among units that stand: in the 32 runs of the `sides_crowds` scenes
    757 of 784 members arrive and 28 groups are done, where 673 and 17 did with
    the two switches alone. In the 30 scenes onto units that stand, with spots
    kept off and up to five new routes, all 732 members arrive and all 30
    groups are done, where 588 and 5 did with `for_radius`.

    Big groups on open ground, from a block and from five shifted starts: with
    up to five new routes a member, every group of 10 to 200 arrives whole and
    is done, whether it goes alone or, from 25 up, crosses another.

    What it costs: a unit can say `Arrived` from as far from its place as 16
    times the radius; fewer units end on their own spot than with the two
    switches alone (1409 against 1803 of 4660, in the runs on empty ground of
    Arriving beside); a swap of spots sends a unit that said `Arrived` on its
    way again, and allocates; `taken` looks at every unit for each place; and
    in some runs an overlap that lasts is deeper.

    What stays a limit: a unit is asked once; with no new route a group of 60
    or more is not always done, nor are two big groups that cross; a unit that
    stands is not a wall, and routes know nothing of units; the centre of the
    spots can be under a unit that stands; mazes one unit wide gain little; of
    the ten groups of 50 of the timing example one is done; and `assign` costs
    what it did. See Arriving beside, Groups among units that stand, Big groups
    on open ground, Swapping spots and Groups under Limits.

    Speed: the lines that the timing example had print the same arrivals, new
    routes and allocations as with 0.10.1, and one line is new: spots for 25
    units past 400 that stand. The whole example runs the instructions that
    0.10.1's ran, to within 0.3 per cent, in two runs of each. By the clock,
    timed later with 0.12.0, every line that moves units is between 6.1 per
    cent shorter and 2.8 per cent longer than 0.10.1's on the least of seven
    runs: see the timing example under Tests.
12. **Big orders.** Done, within the limits above. One order for some hundreds
    of units ends whole and in its block, with no new route from the game. With
    `CrowdSettings::retries` above 0 the crowd plans a route itself for a unit
    that would report `Stalled` or `NeedsRoute`, up to that many times since
    the game's last order to it, and `retry_cap` bounds the routes of one tick.
    With `close_up_every` above 0 a group that is done is paired with its spots
    again, by the least total of the squares of the distances, until its block
    is full or `close_up_times` more pairings are used up. With `beside_after`
    above 0 a unit that units at rest hold off its place arrives beside it when
    it has got no nearer for that many ticks, within `beside_early_reach`, and
    not only when it would stall. `assign` gives the answers it gave at about a
    seventh of the cost. All of it is off by default, and
    `CrowdSettings::for_groups(radius)` turns it on: `retries` 8, `retry_cap`
    4, 20 ticks and 8 radii for the early test, and closing up every 100 ticks,
    24 times. What was decided: `assign` keeps its answers; `for_groups` turns
    the new rules on; where the crowd finds no route, or has used its tries,
    the unit reports as before and the game decides; and the early test stays,
    though it misses one bar that the milestone set (the overlaps, below). With
    the new settings off a crowd answers as it did, and no recorded fingerprint
    changed until `for_groups` took them in: then `RECORDED_ORDERS` changed,
    and no other. It closes as 0.12.0.

    The figures that follow are told in full under Limits and under Groups.

    Big orders on open ground: one group, two that cross and two that swap
    ground, of 200 and 400 units a group, each from ten starts (60 runs, 30,000
    units in 100 groups; measured once, with a harness that is not in the
    repository). With `for_groups(500)` and no route from the game every unit
    arrives, all 100 groups are done and no unit reports. The last group of a
    run is done after 2.82 times a lone unit's walk on the mean, and 4.53 at
    the worst; 99.9 per cent of the members end on a spot of their group (98.8
    in the worst run); and the last unit stops 2,642 ticks after the order on
    the mean. With 0.11.0 and no route from the game 24,624 of the 30,000
    arrive and no group is done. With 0.11.0 and up to five routes a member
    from the game, 5,036 in all, 98 groups are done, the last of a run after
    4.31 lone walks on the mean of the 58 runs in which all are (8.97 at the
    worst); 44.3 per cent of the members end on a spot (31.8 in the worst run);
    and the last unit stops 4,957 ticks after the order on the mean. The
    `orders` tests hold four of these orders.

    The scenes that the tests had, with `for_groups` and no route from the
    game, against 0.11.0 with no route, and in brackets with up to five from
    the game: two groups of 60 that cross bring in all 120 units, against 118
    (120); a group of 60 and one of 100 from a shifted start all 160, against
    156 (160); 10, 25 and 60 units sent one by one to one point all 95, against
    92 (95); the three town orders all 180, against 134 (180); the 16 groups
    sent onto units that stand all 392 members with all 16 groups done, against
    383 and 10 (392 and 16); the 48 random group runs 1,569 of 1,780 with 118
    of 178 groups done, against 1,397 and 87 (1,535 and 102); and the ten
    groups of 50 of the timing scene, carried on until all is at rest, 499 of
    500 with 9 of 10 groups done, against 353 and none (496 and 8). On empty
    ground every member of those groups ends on a spot, 465 of 465, against
    340 (394); among obstacles and units that stand more do than did, and not
    all: 96 of 180 in the towns, against 75 (75), and 156 of 392 onto units
    that stand, against 102 (111).

    What it costs: a block moves for some time after `GroupArrived` (652 ticks
    at the median in the 60 runs, 3,807 at the most), nothing says when it is
    full, and a full block is harder to leave; among obstacles and units that
    stand the last unit stops later than it did (in the town orders 6,204 ticks
    after the order on the mean, against 4,400 with 0.11.0 and a game's
    routes); a unit can say `Arrived` further from its spot (27.7 m against
    24.2 onto units that stand); the game hears of a unit that cannot get to
    its place only after the crowd's tries; and a tick in which the crowd finds
    a route or pairs a group allocates. The deepest that two units are inside
    each other for 11 ticks running is more than 15 per cent deeper than
    0.11.0's in three families of scenes: 3,216 mm against 2,788 onto units
    that stand, 1,596 against 1,362 in the town orders, and 11 against 7 in
    two groups from a shifted start. The milestone's own bar did not allow
    that, and the miss was accepted: over more maps the mean is no deeper, and
    the worst is.

    What stays a limit: a few spots stay empty (35 of 30,000 in the 60 runs);
    a group that is never done is not closed up; routes know nothing of units,
    so a unit that others at rest shut out is given the same route again, and
    groups sent through units that stand gain little (366 of 392 members
    arrive and 12 of 16 groups are done, where 365 and 12 did with 0.11.0 and
    a game's routes); a single run can lose members that it had before; two
    groups sent to one goal stay apart from their spots; two groups of 400
    that swap ground still take 3.4 to 4.5 lone walks; and `assign` still
    grows as the cube of the group. See Trying again, Closing up, Arriving
    beside early, Groups and Big groups on open ground under Limits.

    What was tried and dropped. A function beside `assign` that keeps the
    group's shape was built and measured: with it the last group of a run was
    done 9.6 per cent sooner on the mean, but one group of 200 in the 60 runs
    was never done, the worst run ended with 64 per cent of its members on a
    spot, and of three groups of 400 from a scattered start two were never
    done, so it was left out. An early test that asks only a unit that stands
    clear of other units made the worst overlap onto units that stand
    shallower and that on the town maps deeper (2,660 and 3,700 mm), and was
    left out too. A reach of 4 radii for the early test, and one of 16, did
    worse than 8: see Arriving beside early under Limits. Closing up was first
    built without the rule of the unit that is getting nowhere: a member that
    had a new spot then waited for a unit on its way, which the members in its
    way held, and in the 48 random group runs 4 runs lost a unit and 2 gained
    one (see Closing up under Groups). In prototypes before the build, which
    were not measured again on the built code, these forms of closing up did
    worse than the one that was built: holding a spot against mates, the
    nearest free spot first, pairing while the group is on its way, the least
    total of the distances in place of their squares, and mates in place that
    give way to members that close up.

    Speed: every line that the timing example had prints the same arrivals,
    new routes and allocations as with 0.11.0, so a crowd with the default
    settings allocates no more than it did, and three lines are new: the spots
    of 400 units, who takes which, and both. One call of `assign` runs 16.5 per
    cent of the instructions that 0.11.0's ran for 200 units, 13.4 for 400 and
    12.0 for 800, on the block of the `orders` tests from a shifted start. By
    the clock, on the least of seven runs, who takes which spot takes 0.045 ms
    for 50 units against 0.159 ms and 1.36 ms for 200 against 8.89 ms, and
    every line that moves units is between 5.4 per cent shorter and 4.2 per
    cent longer than 0.11.0's: see the timing example under Tests.

    0.12.1 added `Crowd::set_limits`: new limits for a unit that is in a crowd,
    as a game needs for a slow or a speed-up. Before it, a game had to remove
    the unit and add it again, and the unit lost its route, its group, its spot
    and its home. The unit moves by the new limits from the next tick. Its
    radius cannot change, and a group still goes at the speed of its slowest
    member. See New limits under Crowds. There is no new setting or event, and
    no recorded fingerprint changed.
    0.12.2 stops a unit that drives through its turns from standing and turning
    to and fro for good. A game showed it: a unit with a pivot of 5 degrees, at
    rest 48 mm from a corner of its route, turned left and right every tick
    until the crowd reported `Stalled`. The fault was the library's, and wider
    than that case: at every pivot that was tried from 1 to 90 degrees, from
    1 cm to 5 m from the corner. The crowd now counts the ticks that such a
    unit stands and turns, and notes whether it has turned back, and then the
    unit chooses as if its nose were on the way already. See Units that drive
    under Crowds. This is state that the crowd keeps for a unit, where the rule
    for driving units kept none before. The guard is the crowd's alone: a game
    that steps its own units with `avoid::choose` is not helped (see Driving
    units under Limits). In that game the fault was a small part of what holds
    units up: over 144 runs of its dense traffic, 108 lines reported a held
    order before and 115 after, which chance explains. There is no new setting
    or event, no recorded fingerprint changed, and no test that was there
    before gives another result.
    0.12.2 also counts a unit's patience over all its walks to a home, and not
    afresh at each setting out. A game showed it: a unit whose sight of its
    home came and went, as ground to keep off was laid and lifted near it, set
    out, stopped and set out again, and never gave up. See Going home under
    Crowds, and Patience over several walks under Limits. There is again no new
    setting or event, no recorded fingerprint changed, no count of the timing
    example changed, and no test that was there before gives another result.
    0.12.3 stops a unit from standing for good on a corner of a wall that it
    follows. A game showed it: a wall that bent very slightly, on a slant that
    no whole millimetres follow, so that each move along it ended just beyond
    it. Such a move left the ground at the corner by several edges at once, and
    the walk took the first of them: here an opening into the next polygon. The
    slide along that led off the ground, so the unit stayed where it was with
    status `Moving` until the crowd reported `Stalled`. The wall behind the
    corner could be taken in the same way, or the other side of a notch, which
    the unit then climbed. Now a walk that runs along a wall on from where it
    leaves the ground, with its end less than a millimetre beyond that wall,
    hits that wall (see Walls under Moving units). No other move changes. There
    is no new setting or event, no recorded fingerprint changed, no count of
    the timing example changed, and every test that was there before passes as
    it was.
    0.12.4 stops a unit from getting through where two walls meet at a point and
    stand at an angle. The ground round obstacles is kept with its corners on
    whole millimetres, and a later cut crossed those rounded edges and not the
    walls: a corner could come out to one side of the point, or further along
    where the lines were nearly one, and leave a way through. `line_of_sight`,
    a move, a step, a push and `find_path` all took it. Now, near a point where
    two walls meet, corners are worked out from the true lines, and an obstacle
    whose tip there has no area in whole millimetres is still cut out (see One
    point, two polygons under Limits). On maps of two triangles that share a
    corner, 20,000 drawn three times over, units pushed step by step got through
    on 2,544, 2,693 and 2,698 of them, and now on 1, 0 and 1, each with a
    triangle under 0.3 mm wide. Away from such points the ground is cut as
    before: no recorded fingerprint changed, no count of the timing example
    changed, and every test that was there before passes as it was. Laying
    obstacles can cost more: the 600 of the timing example go down in 2.24 ms
    against 2.11, and where obstacles stand end to end on one polygon, laying or
    lifting one takes from a quarter to a half longer.
    A further change takes away ground that lay inside a `Blocked` obstacle. A
    game showed it: a wedge of ground between the sides of two buildings, under
    2 mm wide, ran 1.1 m into a third, and a unit walked into that one. Where a
    side of the third crossed the wedge, both crossings rounded to one point,
    the cut took that for a miss, and it left the wedge whole. Such a wedge is
    now cut there (see Wedges thinner than a millimetre under Obstacles). There
    is no new setting or event, no recorded fingerprint changed, no count of
    the timing example changed, and every test that was there before passes as
    it was.
    Another takes away walls that stood where no obstacle did. The same game
    showed them: on three of its maps, up to 8 m long, a unit, a sight and a
    route stopped in open ground. The ground is cut along the whole line of
    each side, and where two such lines, or a line and an edge of the mesh, lie
    within a millimetre, rounding left nothing between the two sides and no
    opening from one to the other, since each bore the name of its own line.
    Such a stretch is now opened (see No wall where no obstacle stands under
    Obstacles). No recorded fingerprint changed, no count of the timing example
    changed, and every test that was there before passes as it was. Laying
    obstacles costs a little more: in the timing example the 600 go down in
    about 5 per cent more time, and one obstacle or cost area goes on or off in
    5 to 7 per cent more.
    A last one stops a move at the point of a thin wedge of ground. From a
    start a hair off such a wedge, `move_along`, `cast`, and a step or push of
    a `Mover` could end up to a metre beyond its point, inside a building: the
    walk took the place where the line passed out through one edge of the
    wedge for the place where it left the ground, though the line missed the
    wedge there. That place now counts only if the wedge is within 2 mm of it.
    It is older than 0.12.3. No recorded fingerprint changed, no count of the
    timing example changed, and every test that was there before passes as it
    was.
    Another gives back ground that rounding took. Where sides of obstacles
    pass within a millimetre or two of each other's corners, a cut could leave
    a piece with a corner folded back, and metres of open ground beside it
    were on no piece: in 10,000 random meshes built to crowd sides that way,
    86 to 217 had such a piece, and with the changes above 112 to 351. It is
    older than 0.12.3. A fold that reaches 8 mm is now dropped (see No ground
    lost to rounding under Obstacles), which leaves 2 to 6 meshes with a folded
    piece, each too small to matter. The four maps of the game had none. No
    recorded fingerprint changed, and every test that was there before passes
    as it was.
    Then the opening of such stretches was widened from 1 mm to 2: two sides
    within a millimetre of each other can be cut to corners 2 mm apart, so
    blocks standing in a row still left walls up to 15 m long on the line of
    their sides, and a corner dropped from a fold could leave a short one. A
    stretch that parts by more only further back, inside an obstacle, is now
    opened too: past the point of a block 2 mm wide there was a wall up to 0.6
    m long. No recorded fingerprint changed, no count of the timing example
    changed, and every test that was there before passes as it was. Laying
    obstacles costs about 2 to 5 per cent more again.
    One case was left: past the sharp end of a strip of ground 1 mm high, a
    move ended 3 mm off the ground, and a unit there never moved again. A
    stop or slide that is on no ground is now not taken: the unit stays where
    it started. It is looked for only when a wall stops a move.
    0.12.4 is all of these changes together. They are not meant to be taken
    one at a time: the change at meeting points, alone, put walls in open
    ground that the later changes take away (16 in the count that follows).
    That count was made once, with a harness that is not in the repository, on
    90,000 random maps: obstacles scattered, laid on a grid and laid in rows,
    10,000 maps of each, drawn three times over, with about 38 million places
    looked up, casts, moves and routes on them. From 0.12.2 to 0.12.4, places
    in the open that were on no ground went from 43 to 0; places inside a
    `Blocked` obstacle that were ground from 1,474 to 0; casts that went
    through an obstacle from 8 to 0; casts that stopped in open ground from
    911 to 3; moves that ended inside an obstacle from 467 to 0; moves that
    ended more than 2 mm off the ground from 75 to 0; routes with a leg
    through an obstacle from 78 to 1; and moves that ended where no move led
    away from 88 to 4. What is left is under Limits: Walls with no obstacle,
    Ground shut in behind a wall, and A route through the corner of an
    obstacle. The price is in laying obstacles, 12 to 19 per cent longer in
    the timing example, in a cast, about 8 per cent longer, and in a move,
    about 3 per cent: see the timing example under Tests.
13. **Later.** Heights for generated meshes; slopes that slow a unit or lengthen
    a route; a fixed least turning radius and a reverse gear; an approach to a
    spot that brakes for the turn ahead, so that a driving unit does not pass
    its spot and come round; freeing a unit that is held on the tip of a wedge
    of ground; an arrival heading; turn acceleration; routes planned for a
    turning circle; provably shortest routes; links along part of an edge;
    tiles, streaming and serialisation; jump and point-to-point links;
    generation from arbitrary 3D geometry; flying and swimming volumes; debug
    tooling; ORCA as a second avoider; formations that hold a shape on the way;
    flow fields for very large groups; saving a crowd to bytes; crushing and
    passing through; a rule for an attacker and its target.

## Tests

```bash
cargo test
cargo clippy --all-targets -- -D warnings
cargo fmt --check
```

CI runs all three on every push to `main`, with the tests on Linux, macOS and
Windows.

The tests are built with some optimisation (`opt-level = 1`, under
`[profile.test]` in `Cargo.toml`), because the suite runs whole crowds for
thousands of ticks: it takes about 20 seconds so, and about 4 minutes with
none. Overflow checks and debug assertions stay on.

The suite lives in `tests/suite/`, one module per flow:

| Module | What it covers |
|---|---|
| `build` | Both ways of building a mesh, and every way they refuse bad input |
| `generation` | Meshes built from terrain: clearance, cut corners, gaps, steep ground, footprints, pockets |
| `lookup` | `locate`, `nearest` and `contains` |
| `heights` | Heights on a mesh: `height_at` at corners, along shared edges and inside flat polygons, checked against a plane; no change when obstacles are laid or lifted; linking by height; and block maps of two storeys that join only at ramps, with nothing in the two cells at the sides of a ramp and no two surfaces within 2 m of one height that lie on two sides of an edge of a cell and do not join. Lookups by height (`locate_at`, `nearest_at`, `nearest_reachable_at`, `spots_round_at`): each height of a flyover and a platform gets its own surface, with the polygons numbered either way round, ties to the lowest id, a deck beside the point taken only within reach on the plan; on block maps, `locate_at` against `locate_all` and `height_at`, and `nearest_at` and `nearest_reachable_at` against a search of every polygon (no obstacles) and against sampled places (obstacles of three kinds laid); a height beyond the limit and the largest distances, with no overflow; on meshes with no heights, the same answers as the plain lookups, for random points, heights, reaches, counts and spacings; and groups stood on a platform or a deck by the height of their centre. Obstacles with a range of heights (`add_obstacle_between`): a crate on the road of the flyover with a range that takes the road leaves the deck over it whole (its route is still 2 points and 40,000 mm, where `add_obstacle` makes it 4 points and 40,053 mm), and a crate with a range that takes the deck leaves the road; both ends of a range included, and a bottom a millimetre over the ground missing it; the same on the flyover with its polygons numbered the other way round; a range that takes both surfaces giving the ground `add_obstacle` gives; a ramp judged by the ground under the shape (8333 mm to 11,667 mm) and not by the whole ramp (0 to 20 m); a polygon judged as built, whatever is laid before or after the obstacle; on block maps of seeds 1 to 20, 30 obstacles of all three kinds, axis-aligned and slanted, with and without ranges, that leave the same ground laid in one order or the reverse, in one edit or one at a time, and with ten more laid and lifted; a ranged wall laid on each polygon exactly where an independent working out of the part under it says (with the pairs on ramps and on decks counted); on meshes with no heights, a range that is not read; a range the wrong way round refused after the errors of `add`, with nothing laid and the next id unchanged; and lifting, with the second lift returning `false` |
| `paths` | Routes with known answers, on hand-made meshes and maps drawn as text |
| `obstacles` | Laying, lifting and routing round obstacles of both kinds; a wedge of ground too thin for whole millimetres that runs into a block, or through it, and is not ground inside it; no wall where a side of a block runs all but along an edge of the mesh, or along the side of another; no open ground lost where the sides of two blocks pass within millimetres of each other's corners; no wall on the line of the sides of blocks that stand in a row; and no wall past the point of a block too thin to hold the cuts along its sides together |
| `costs` | Cost areas: read back with `cost_at`; the largest cost where they overlap, in either order; `Avoid` and `Blocked` laid over them; lifting and changing them; an area that sticks out past the walls; costs below 1000 refused; a corridor they do not cut; random maps and which places connect. Routes that pay the cost: round a dear area and straight over a cheap one, and where the two cost the same; a goal or a start inside an area, and a start that leaves it by a corner; a strip with no way round; the largest cost where areas overlap; `Avoid` laid over an area; the same routes from a mesh built twice and from one moved; random maps with all three kinds of obstacle; and the price of routes on random cell maps against the cheapest route over the cells of a grid |
| `cost_following` | Followers on cost areas: one that goes round a dear area and keeps out of it (and fails if either of the places that read sight in `Follow` reads the cost-blind one); skip-ahead and passing a corner checked directly, from ordinary ground and from dear ground; a follower that sees over ground no dearer than where it stands, with a 4000 area round an 8000 one and with two areas side by side; a strip with no way round; corners that lie on dear ground; a start and a goal inside an area; random maps with a fifth and with two fifths of the cells dear, where every unit arrives; a member of a group that sees its route across an area, a group standing in one, a group in a line sent to a goal inside one, and groups of eight on random maps; parties crossing a map with an area, run twice; the walls beside a cost area; and an area laid during a run, with and without telling the crowd |
| `sight` | Straight-line tests, and ground that overlaps |
| `corners` | The walls at each corner of a route: worked out by hand on an L, a building passed on each hand, ground to be avoided and a winding corridor; ground that overlaps; routes that are stale or nonsense; and on random maps, the walls against `walls_near`, the hand of each wall worked out again, and the same answers when a map is built twice or moved |
| `motion` | Angles, limits, `cast`, `move_along`, `walls_near` and `Mover`, with known answers and on random maps; and two obstacles that meet at a point, which no move passes: a move through the point, a move to it and a slide along a wall into it, a `Mover` driven at it and one pushed at it, obstacles at an angle, walls at any angle and nearly in one line, a thin tip, and the line of a third obstacle close by, a point in the middle of an edge of the ground, two polygons that touch at a corner, and random grids of blocks laid corner to corner, where no move ends further off by route than it is long; a move and a cast past the point of a thin wedge of ground, from a start a hair off it; a move past the sharp end of a strip 1 mm high, which does not end off the ground; and a wall on a slant that rounds off the ground, followed on from the corner where it bends, between two polygons and inside one, and from the bottom of a notch, by a lone `Mover`, a `Crowd` and `cast`, all eight ways round |
| `turning` | Units whose kind drives through its turns (`Turning::Driving`), on open ground, for three kinds of unit and pivots of 15°, a quarter turn and a half turn: the pivot is exact (in 64 directions, a unit at rest does not move while the turn left after the tick's turn is more than the pivot, and moves on the first tick that it is not; a unit moves with a pivot that is exactly the turn left, and stands with a pivot `Angle(1)` smaller); with a pivot of a half turn a unit moves on the first tick in all 64 directions; asked for top speed a quarter turn to its left, a unit drives a circle whose radius is its top speed over its turn rate, within 2 per cent; through 4,000 ticks of scripted wishes the speed changes by no more than `accel` and `brake`, and a unit at speed that has to stand brakes to do it; the same run twice, and on ground moved by an offset; and `Turning::Slowing` is the default, which `driving` changes, with no other field |
| `turning_routes` | Lone units that drive through their turns (`Turning::Driving`) following routes, beside units that slow for their turns on the same ground and from the same start, for the kinds and pivots of `turning`, with the follow distances of `CrowdSettings::for_radius` for each radius. From 96 starts round a goal (six distances by 16 headings), with and without the time of a half turn added to `stall_ticks`, every unit arrives, and the worst of them takes no more ticks over the time at top speed than 1.35 times the worst slowing one, and 2 ticks. A U-turn from rest and one at speed, with a half-turn pivot: no tick standing, no later, no further to the side than 1 and 2.1 turning radii, and at speed no more than a quarter as far again past the place where the unit is turned round. L corridors 2 to 16 m wide and hairpins round walls 1 and 4 m thick, with quarter and half-turn pivots: no later, at least half as fast again at the slowest near an L corner (and, with a half-turn pivot, three times as fast in a hairpin), and held by a wall for no more than 8 ticks in the 2 m L, none in a wider one and 1 in a hairpin. 360 routes on random maps: every unit stops within 120 mm of its goal, ticks held by a wall are no more than 1.15 times a slowing unit's, and with a half-turn pivot no tick is spent standing. 300 routes a kind across the town of seed 1: every unit arrives and none needs a new route, the ticks of all units together are no more than 1.002 times a slowing unit's (1.04 for a 15° pivot), the ticks held by a wall no more than 1.15 times (2.1 for the large kind) with no run over 30, and with a half-turn pivot no tick is spent standing. With a 15° pivot, no more than 15 per cent later than a slowing unit on the U-turns, the corridors and the random maps, and from the 96 starts the last unit to arrive is no more than 15 per cent later than the last slowing one. A slowing unit of the large kind is reported `Stalled` in a U-turn at speed without the time of a half turn and arrives with it; the ticks that `with_turn_time` adds; and a driving unit passes a point where its route goes straight on at top speed, and a right-angled corner at the speed that the pace worked out for the corner allows, which is more than a slowing unit's |
| `turning_corner` | One large unit that drives through its turns, at rest 5 or 11.5 cm from the corner of a building that its route turns round, with pivots of 2 to 30 degrees, with a second building beside the corner and without, with the settings of `for_radius` and of `for_groups`: it arrives, is not reported `Stalled`, and stands for no longer than two half turns take; with a unit of another side standing firm within reach, for no longer than that and `avoid.patience` |
| `following` | One unit on a route: a run worked out by hand, corners, a unit put off its route, a stuck unit, a heavy one, units on overlapping surfaces, and a route that is cut: a unit put behind a wall that goes on as it did, a first leg that cannot be walked, a wall laid across the leg in front of a unit, across a later leg, between its anchor and the goal, behind it and while it is out of sight, an obstacle laid elsewhere, and the same run when a map is moved or a unit copied; and a unit on the corner where two walls meet, which a route planned by its point leaves stalled and one planned from its own place takes round |
| `avoidance` | Crowds: units passing head on, a gap one unit wide, eight swapping places, heavy against light, a unit at rest that gives way and one that holds its place, a goal that touches a unit at rest, separation, a wall laid in front of a unit, and routes given in a different order. Waiting (`wait_ticks`): a block of 24 units at a gap one unit wide, three of which report `Stalled` with no wait and none with it; two columns that meet head on in a lane one unit wide, which still report, the fronts at the same tick as with no wait and every unit within `wait_ticks + stall_ticks` of its last progress; a unit behind a unit at rest, which reports at the same tick; a queue pressed against a dead end, where the units report at the ticks worked out by hand, the longest wait being exactly `wait_ticks`; units added in other orders, which make the same run where the ids cannot matter, with a sight check and a wall fetch on every tick (an id staggers both: see Crowds) and no two units at one distance from another; and a wait of 0, which is the default and the run of the default settings. `CrowdSettings::for_radius`: the default for 500 and for any radius below it (zero and negative included), the four distances it scales (`follow.corner_reach`, `follow.lost_reach`, `follow.arrive_reach` and `home_reach`) each times the radius over 500 for 2000 and 3500, compared whole against settings made by hand, rounded down for 753, 999 and 501, the other four distances (`reach`, `wall_reach`, `home_quiet_reach` and `follow.stall_progress`) and every other field left as the default has them, the biggest radius without overflow (and a crowd that runs with it), and the order of the distances kept, none falling, over a sweep of radii |
| `random` | Random maps, checked against independent searches, units that follow routes across them, units put out of sight of their corner, and crowds and groups that cross open ground and mazes, with and without sending a stalled unit again. The group runs carried on past their end: every unit comes to rest once no more routes are given; and when the game sends the waiting members again later, how many of them arrive and how many groups are left not done, against 0.10.0, and every unit comes to rest again |
| `turning_crowds` | The five crowd runs of `random`, each on the same 12 maps with every unit slowing for its turns and with every unit driving through them, with a pivot of a half turn and of a quarter turn. With a half turn, no two units stay overlapped for 11 ticks running by as much as the bar of the run in `random`; with a quarter turn, by as much as that bar on open ground, or by 150 mm in the mazes. Over the five runs together, driving units are 100 mm deep in no more than 1 pair more than slowing units, and 50 mm deep in no more than 2 more; with a half turn at least 40 more units arrive, on at least 50 fewer new routes; with a quarter turn no more than 15 fewer arrive, on no more than 10 more new routes. No check of the harness stops a run, and a crowd of driving units built twice takes the same places, tick for tick |
| `turning_groups` | The four group runs of `random`, each on the same 12 maps with every unit slowing for its turns and with every unit driving through them, with a pivot of a half turn and of a quarter turn, and the two runs on open ground also with the same units sent one by one. With a half turn no two units, of one group or of two, stay overlapped for 11 ticks running by more than 100 mm; with a quarter turn, by more than 150 mm. On open ground, with a half turn no fewer units arrive in groups than one by one, and with a quarter turn no more than 10 fewer. Over the four runs together, with a half turn at least 50 more units arrive in groups than slowing ones, and with a quarter turn no fewer |
| `turning_town` | The three towns of `town`, with no new routes and with them, with every unit of both classes slowing and driving, with a pivot of a half turn and of a quarter turn. With new routes, with a half turn at least 59 of 60 units arrive in each town on no more than three quarters of the new routes of slowing units; with a quarter turn no fewer arrive in each town, and over the three no more than three quarters of the new routes are given. With no new routes, over the three towns at least 8 more units arrive with a half turn than slowing, and no fewer with a quarter turn, and in no town more than 2 fewer. From the 300th tick on, driving units are 100 mm deep in no more than twice as many pairs as slowing units with no new routes, and in no more than half as many again with them |
| `overlap` | The counts that `turning_crowds`, `turning_groups` and `turning_town` make of a run, with known answers: what a pair stayed overlapped by for 11 ticks running, the pairs that held 50 and 100 mm, the ticks of a pair 100 mm deep, some pairs only, and from a given tick on |
| `homing` | A unit going home: its home from where it starts, from a route's end, from `place` and with none while it is on a route; a unit pushed aside that waits for quiet and goes back; one that never gets quiet; no event while it goes; no sight of home; a crowd passing; members after their group is gone; giving up and taking its place; and two runs the same. The count of its patience over several walks: a unit that cannot get home gives up in a bounded time when its sight of home comes and goes, and when it is told to stand firm as soon as it sets out; one that gets nearer in walks too short to gain 100 mm each is not given up; and a unit counts afresh when it is pushed further off, has come back, is placed or is sent off |
| `firm` | Units that stand firm (`set_firm`). On open ground, for the three kinds of unit of `turning`, each slowing for its turns and driving with a pivot of a half turn: a walker sent past one, dead centre and 1 to 3 radii to the side, which is not moved, and the walker gets past with at most one new route, and no more than 11 % later than with no unit told where it needs none; a walker sent to where one stands or near it, which arrives where there is room for it and otherwise reports `Stalled` beside it, overlapping nothing; and lines of 8 and blocks of 25 of them with 24 and 25 walkers sent through, on straight routes and on routes round `Avoid` areas, none of them moved, at least 427 of 432 walkers past the lines and 290 of 300 past the blocks on the routes round and 407 and 265 on the straight ones, no walker more than 768 mm inside one on the routes round and 1956 mm on the straight ones, and none more than 1 mm inside one at the end. Each of these 138 cases is also run with units of weight 100, not told, in their place, and every unit is in the same place at every tick. A unit told to stand firm off its place, which does not walk home until it is released and then goes as one never told; one told on its way home, which stops; a unit sent while firm, which goes as any unit does and stands firm again where it arrives; two firm units that overlap, at rest as long and one longer, and one that the game puts on the other; a firm mate that no swap of spots takes; units that are not in the crowd; and the same run twice, and on ground moved by an offset |
| `sides` | Units on sides (`set_side`). The 138 cases of `firm` with the units that stand on side 1 and the walkers on side 2, tick for tick beside the same with the units that stand told to stand firm: every unit is in the same place at every tick. Every unit on side 7 beside nothing set, and sides 9 and 4 beside 1 and 2, tick for tick, on six of those cases and on a crowd of `random` in a maze. A unit at rest passed by a walker of its own side, which moves it as with no sides, and by one of another, which does not move it; two units of two sides that come to rest or are added against each other, of which the one that was there holds, and two added together, which share the push by weight; a unit that makes way for its own beside a third of another side, which it goes round without touching where the third has been at rest longer (by one tick) or stands firm, and steps into where the two have been at rest as long; where the third came to rest later, the third gets out of the unit's way; six units of another side round a unit, which use up none of its neighbours where it leaves them out, and all of them where they have been at rest longer or stand firm; a firm unit and a walker of one side; a side changed as a unit is about to make way, which then holds; units that are not in the crowd; the two armies of the timing example on two sides, which cross as they do on none, tick for tick, with 271 arrivals and 361 new routes; and the same run twice, and on ground moved by an offset |
| `sides_crowds` | Units on sides in crowds, and groups among units that stand. The five crowd runs of `random`, 12 maps each, with every second unit on side 1 and the others on side 2 and no area under any: at least 1600 of 2400 units arrive, at most 40 pairs stay 100 mm deep, and the worst overlap that lasts is at most 750 mm. With every unit on side 7: 1760 arrive with 542 new routes, as with no sides, and every map runs tick for tick as `random` runs it. One map of two sides run twice. Groups of 24 or 25 sent onto and through lines and blocks of units at rest, in 8 scenes of `firm`: no unit that stands moves, and a group goes the same among units of another side as among firm units of its own; sent onto, 86 of 196 spots are on a unit that stands, no group is done, and every member that has not arrived ends `Stalled`; with an `Avoid` square under each unit that stands, no spot is on a unit or in a square, at least 165 of 196 members arrive, the route to the group ends up to 43.75 m from the goal, and a reach of 500 mm gives `GoalOffMesh` in 7 of the 8; and ceilings on the overlaps with units that stand and between members. Sent onto them with spots that keep off (`spots_round_where` with `Crowd::taken`) and no squares: no spot on a unit, 172 places refused, at least 148 of 196 members arrive (153), at least 2 of the 8 groups are done, ceilings on the overlaps, and the same run among firm units; sent through them, the test refuses no place and the spots are those of `spots_round`. All 40 of these runs carried on 4,000 ticks with no new route, in which no unit changes place in the last 500; and one of them by itself, in which a member waits 4.6 m from its spot, on which two units that stand are. Groups sent onto the units that stand in the same 8 scenes, with and without the areas, in a crowd of `CrowdSettings::for_groups`: all 392 members arrive and all 16 groups are done, with no report and so no route from the game, 202 of them beside their spots; these counts are exact, and there are floors of 385 members and 15 groups; no unit says `Arrived` from further than the reach from its home; and each run ends at rest. Three of the runs are also held by the tick in which their group is done (602, 339 and 1,055) and the furthest arrival (27.7, 2.9 and 12.5 m off, none further than 8 radii). The 16 runs through the units are not in the suite: their figures, measured once, are under Arriving beside in Limits |
| `limits` | New limits for a unit in a crowd (`set_limits`), on open ground. A unit that the crowd does not have gets `false`, and so does a new radius, and the unit then goes tick for tick as one that was not asked. The limits that each unit has, given every tick to two walkers head on and to a group of three that crosses their way, change no place, velocity, heading or event. A call leaves what each unit is doing, its group, spot, home, side and firmness as they were. A unit slowed half way brakes from the next tick by its new `brake`, never goes above its new top speed again and arrives later; one sped up gains no more than its new `accel` a tick and arrives sooner. A group of three whose members are slowed and sped up goes at the speed of the slowest, and a member that leaves it goes at its own. A group of two layers has one speed. A copy of a crowd made after the call goes as the crowd does |
| `levels` | Routes that record heights and followers that keep their level. The platform, with a ramp 2 m wide in a gap of 4 m and a wall a metre thick at each side of it, as a mesh shrunk by the radius of its unit has: the route `[(35 m, 2 m), (10 m, 8 m), (10 m, 9 m), (30 m, 10 m)]` over polygons 1, 0, 4 and 5, heights 0, 0, 0 and 6 m; `Follow::new` of it, which comes within a metre of the foot of the ramp and arrives on the platform, with a level gap of 2 m, 0 and below 0; and the same points followed with `Follow::through`, which arrive on the platform too. The same platform with its ramp flush against the plaza, a wall of no thickness (the limit under One point, two polygons): `Follow::through` ends `Arrived` under the platform on tick 50; `Follow::new` does not say `Arrived` there and ends `Stalled`, because the mover reaches the end of the wall on polygon 1, which does not join the ramp; and the unit put on polygon 0 there climbs and arrives on the platform. On block maps of seeds 1 to 20 (30 routes a seed between cell centres, on the ground and on decks): all 600 routes followed with `Follow::new` arrive on the level of their goal, where one of 600 followed with `Follow::through` arrives under its goal. Heights of every route on a flyover, a platform, the hand-made mesh of `heights` and block maps, with and without obstacles of all three kinds: one for each point, the first and last read at the start and goal, each point on a polygon of its corridor in order with its height to 1 mm, and a route that passes `check_path` (`check_route` with obstacles); none on a mesh with no heights. Routes that do not move: the same `points` and `corridor` on block maps built with and without heights, with the same obstacles. A goal on `Avoid` ground over a deck stays on the deck. `through_at` and `new` the same tick for tick, and the panics for the wrong number of heights; the gap (10 m takes the plaza for the platform's level, and the run is the plan-only run tick for tick; 0 and below 0 the same; on a flush ramp 10 m says `Arrived` under the goal and 5 m does not); `for_radius` and the default of 2 m; heights on a mesh with none ignored; and a route cut on a deck found as it is on one surface. Unit tests of the walk that arrives on a level are in `src/path.rs` and of the walks that test a cut route in `src/cut.rs`. |
| `crowd_levels` | Crowds on two levels. On the flyover: a unit on the road and one on the deck that crosses over it, going as each goes with the other standing far off, tick for tick (place, velocity and heading) and arriving on the same ticks, where on a mesh built from the same polygons with no heights they go up to 4.3 m and 2.6 m off and arrive 17 and 10 ticks late; a unit parked on the deck that a unit drives under, which does not move, where on a mesh with no heights it is pushed 2.2 m; two streams of 20 units, one along the road and one along the deck, all 40 arriving and every unit as it is with its stream alone, tick for tick, where with no heights 14 and 10 arrive and none goes as it does alone; the same units added in another order of streams (ids that agree modulo 16, with stand-ins at rest between); a mesh whose heights are all 0, with the same two streams as a mesh with no heights; a unit pushed off its place under the deck that goes back on the tick it does alone though a unit crosses over it, where with no heights it is back 52 ticks later; and `place` of a unit on the road under its old home. On the platform: the lists `walls_near` gives, which judge by the plan (11 walls at (17 m, 10 m) with reach 8 m, both sides of the ramp among them); a unit on the platform and one that walks the other way under it, from 22 m to 36 m on one line, which go 0.62 and 0.63 m off the way they go alone and arrive 2 ticks late (0.27 and 0.28 m and 1 tick with `level_gap` 0), the limit under Height; and two units at rest, one over the other, which are not pushed. Groups: four units sent up a ramp to spots on a platform, and to spots on the other storey of six walks on block maps (seeds 2, 15, 16, 18 and 20), where every member arrives on the level of its spot and the group arrives. Measured once, with a loop that is not kept, before members were judged by the level: 689 of 7578 such walks (seeds 1 to 20, from each cell of ground with an even column plus row to each deck, four units standing 2.2 m apart round the middle of the cell) had a member that said `Arrived` on the ground under its spot or the deck over it, 2094 members in all, and none has now; the first of the six had 3 of 4 on the wrong level and a member that never arrived. |
| `groups` | Spots round a goal on open ground, in corners, round walls, on islands, in blocked and avoided ground; `assign` against hand-worked answers and brute force, with no two walks crossing; eight units through a gap with one slower than the rest; two groups crossing; members leaving by `set_route`, `stop`, `remove` and a new group; `spot` and `set_member_route`; `disband`; calls that cannot be made; and the order of calls. A group of two classes on two meshes of one hall, where a fence blocks the small class only: with one route for both classes (`move_group`) the small members report and do not arrive, and with a route for each layer (`move_group_by_layer`) every member arrives and the group says so once, after the last of either class; the speed of the slowest member of either class; a member whose layer has no route, a layer named twice and a layer that no member walks on; one layer and one route run tick for tick as `move_group` runs them; and a member whose layer is not among the meshes. Swapping spots (`spot_swap_after`): a pocket of nine units 1 m across on open ground, on spots 1100 mm apart, where the member for the middle spot finds it closed in by the eight others, which have arrived: it swaps with the mate whose spot is nearest, at the tick worked out by hand from where the two stand, and the group arrives, once, after it, 129 ticks before it does with swaps off; a pocket where the mates are too heavy to push, where a member that cannot swap reports `Stalled` and one that swaps in the tick it would report does not; a mate of another layer, which is never the partner, with every layer holding its own spots on every tick; a unit of no group in the way, which is left as it is; units sent alone, which run tick for tick as with the setting off; the same pocket with the units added the other way round; and a lattice of 5 by 5 where a member swaps twice and each swap brings the two nearer. A group that is not done: five units 4 m across on open ground, of which one is pushed onto the spot of another, which then stays `Stalled` after its five new routes, while the first tries to get back only until no mate is on its way, and then rests off its spot, which stays its home (it moves in 696 of 20,000 ticks, last in tick 987); `disband`, and `stop` for the member that is `Stalled`, after which it tries once more, takes the place it is at and rests; and `spot_swap_after` 20, with which the group is done at tick 165 |
| `orders` | A big group, and many units sent one by one to one point, on ground with nothing on it. One group of 25, 60 or 100 units 1 m across, sent 150 m as a game sends one, and two groups of 60 that cross, with no new route and with a new route to its spot for a member that reports, up to 5 times; and 10, 25 and 60 units in no group sent to a point 40 m off, once, and again when they report, up to 5 times. Each with the default settings, with `spot_swap_after` 20 and `wait_ticks` 300, and with the settings of `CrowdSettings::for_groups(500)`: exactly how many units arrive, end `Stalled` and are still moving, how many groups are done and how many new routes are given; every run comes to rest; and no unit says `Arrived` from further from its home than the reach or `follow.arrive_reach`. With `for_groups` no unit of the orders sent one by one reports, and the tick of the last arrival is held. The two runs of a scene (no new route and new routes, or sent once and sent again) are one run up to the first tick in which a unit reports, so that much is run once: the crowd is cloned there, and each copy carries on in its own way. And with `for_groups`, one group of 60 and one of 100 from a shifted start with no new route: at least 55 and 95 arrive (60 and 100). And four orders of record with `for_groups(500)` and no route from the game: one group of 200, one of 400, two groups of 200 that swap ground (each sent to where the other started), and two of 200 that cross at right angles: every unit arrives, every group is done and no unit reports, with the tick of the last `GroupArrived`, the members on a spot of their group when all is at rest (all of them) and the last tick in which a unit moves. With the three settings that `for_groups` had in 0.11.0 (`wait_ticks` 300, `spot_swap_after` 20 and `beside_reach` 8 m) and `retries` 5, and no new route from the game: two groups of 60 that cross get all 120 units in, both groups done with no report, every unit ending where it ends in the run in which the game gives up to 5 routes, after as many ticks; and 60 units sent to one point all arrive with no report. With closing up every 100 ticks, 24 times, on top of those three and `retries` 8: one group of 25, 60 or 100, and two groups of 60 that cross, end with every member on a spot of its group, one to a spot, with no report, and for the groups that go alone the members on spots in the tick in which the group is done are counted (9, 27 and 59); a quarter of a group of 60 sent away while it closes up leaves the rest on spots and arrives as a group of its own; and a member stopped, placed, removed or told to stand firm, at rest or while the group closes up, leaves every other on a spot, and at rest moves none |
| `town` | Towns generated from a seed (blocks and streets, open squares, lots joined across a street, dead ends, props on the small units' mesh only): the same town twice and different towns for different seeds, a way across for both classes of unit, and each town as generated. One order of 60 units of two classes across each town (one group of both classes with a route for each layer, 5000 ticks, the crowd with the settings of `CrowdSettings::for_radius(3500)`, waiting up to 300 ticks, `wait_ticks`, and swapping spots after 20 ticks, `spot_swap_after`), with no new routes and with a new route for each unit that reports `Stalled` or `NeedsRoute`: the units that arrive, the new routes given, the units that report in the first 300 ticks, the units still moving at the end, and the members that first head for the start of their layer's route; and no unit off its mesh. Each run carried on with no new route: every unit comes to rest. The three runs with new routes again with `beside_reach` 56 m, 16 times the radius that the settings are made for: all 60 units arrive and the group is done in each town, on 59 new routes in all; no unit says `Arrived` from further than the reach from its home; and each run ends at rest. The first town with `retries` 5 as well, and no new route from the game: all 60 units arrive, the group is done at tick 3801, and no unit reports |
| `determinism` | Recorded fingerprints of routes, of routes over cost areas, of generated meshes, of movement, of followers and a crowd on cost areas, of steering, of groups, of a town order, of what a mesh with heights answers (on block maps of two storeys: heights, lookups by height, obstacles with a range of heights, routes, followers and a crowd), of what units that drive through their turns do (on yards, a maze and open ground with obstacles laid: movers stepped through wishes, followers on routes round walls, the answers of `avoid::choose`, and crowds that mix them with units that slow for their turns) and of what units that stand firm and units on sides do (on a hall, a room and two mazes, all with walls: walkers past units that stand and through a door they stand in, a crowd of two sides across the mazes, a firm unit held, released, sent and put on another, spots and homes swapped, and units at rest among walkers and units of their own side and of others; in the mazes, and among units put on each other, a unit waits for a home that another stands on) and of what a crowd with the settings of `for_groups` does (on open ground: a group sent aside, whose members swap spots, wait and arrive beside; units sent one by one to one point, half of which arrive beside; and a group sent onto units that stand, of 750 mm radius, with spots from `spots_round_where` and `Crowd::taken`, and what `taken` answers for places all round; and a group of 20 whose way a wall cuts after it has set out, whose members the crowd gives routes in place of reports, no more than `retry_cap` in a tick), which must match on every platform. For the last three it is also checked that moving the maps moves every place by as much and changes nothing else, that the same things built twice answer the same, and, by counts read from outside, that the answers hold what they are for. For driving units: units that move while turned away and that stand for their pivot, the turn cap, the corner pace, the end of the way and the rule of avoidance at work, and units that slow for their turns arriving among them. For standing firm and sides: units that stand are touched and not moved by a millimetre, and walkers get past them; a firm unit holds off its home, keeps it, goes back when released, and no swap takes it; a unit at rest makes way for its own side and not for another, keeps clear of a unit of another side that will not move for it, and is not crowded out of view by units it leaves out; of two units that stand to each other only the newcomer moves; and units on their way go as they do with no sides. For `for_groups`: units arrive beside in each of the first three scenes, members swap spots and, in runs of the group sent aside with no retries and no early test, wait, spots keep off units that stand, no unit that stands moves, and the group whose way is cut arrives with no report, where with no retries its members report; some of them have to wait for their route under `retry_cap`, and none does with no cap |

The figures that `orders` asserts. A unit that has not arrived ends `Stalled`,
and none is still moving. The two switches are `spot_swap_after` 20 and
`wait_ticks` 300. `for_groups(500)` is all that `for_groups` turns on, for
units 1 m across (see Groups). For groups, each cell is units arrived, groups
done and new routes given:

| Groups | Default, no new route | Default, new routes | Two switches, no new route | Two switches, new routes | `for_groups`, no new route | `for_groups`, new routes |
|---|---|---|---|---|---|---|
| One group of 25 | 21, 0, 0 | 24, 0, 10 | 24, 0, 0 | 25, 1, 1 | 25, 1, 0 | 25, 1, 0 |
| One group of 60 | 55, 0, 0 | 59, 0, 8 | 59, 0, 0 | 60, 1, 1 | 60, 1, 0 | 60, 1, 0 |
| One group of 100 | 88, 0, 0 | 96, 0, 35 | 98, 0, 0 | 100, 1, 2 | 100, 1, 0 | 100, 1, 0 |
| Two groups of 60 that cross | 85, 0, 0 | 120, 2, 62 | 114, 0, 0 | 120, 2, 10 | 120, 2, 0 | 120, 2, 0 |

The four big orders of record run with `for_groups(500)` and no new route.
Every unit arrives, no unit reports and every member ends on a spot of its
group:

| Big order | Groups done | Last `GroupArrived` at tick | Last unit stops at tick |
|---|---|---|---|
| One group of 200 | 1 | 892 | 1317 |
| One group of 400 | 1 | 1252 | 2909 |
| Two groups of 200 that swap ground | 2 | 1526 | 2452 |
| Two groups of 200 that cross at right angles | 2 | 1423 | 2071 |

For units sent to one point, each cell is units arrived and new routes given:

| Units to one point | Default, sent once | Default, sent again | Two switches, sent once | Two switches, sent again | `for_groups`, sent once | `for_groups`, sent again |
|---|---|---|---|---|---|---|
| 10 | 8, 0 | 10, 5 | 8, 0 | 10, 6 | 10, 0 | 10, 0 |
| 25 | 8, 0 | 13, 69 | 13, 0 | 21, 43 | 25, 0 | 25, 0 |
| 60 | 17, 0 | 25, 211 | 22, 0 | 46, 129 | 60, 0 | 60, 0 |

Swapping homes is tested in `src/crowd.rs`, on lattices of units built by hand,
with one unit put outside the lattice: a game cannot do that without giving the
unit a new home. So is the swap of spots, on the same lattice sent as a group,
with the swap asked for by a call and no tick between: which mate it takes (by
the tests, and by the layer, the group, the state of the mate and whether it
has swapped), that the mate goes at once, that the pair do not swap back, and
that a unit in no group or with no spot swaps with nobody. That no swap takes a
mate that stands firm is tested beside these, and so is what the crowd keeps
for a unit told to stand firm: when it stands, for how many ticks it has been
at rest, as the others read it, and when a unit stands to another. So is a home
that a unit stands on: a unit pushed off its home waits, counts no quiet tick
and keeps the home while a firm unit of its own side or a unit of another side
at rest is on it, sets out when that one is removed or sent away, and is not
kept by one of its own side that is not firm, by one on its way over the home,
or by a firm unit that it would overlap there by no more than
`follow.arrive_reach`. Units that rest on each other's homes, two of two sides
and three in a ring, all set out; a unit whose home is under one whose own home
is covered waits until that one's is free; and the grid's look round any place
is checked against brute force. So is a member that stops trying to go home
(see Going home): in a group that a stalled member holds open, it stops when
its patience runs out, though a unit of another group is walking, keeps its
home, and does not set out again. It stays stopped while a mate walks, and it
is stopped no longer when its group is done, disbanded or ended by `stop`, when
it leaves the group, when the game places it or gives it a new route, or when a
swap of spots takes it as the mate. There too are the counts of a unit's
patience that only the crowd's own code sets: a member that rests and tries
again has all of it each time, a pairing of closing up with another spot begins
a new count, and so does a swap of spots for the mate that sets out. The test
for a unit held up (see Waiting) is tested there too, on bodies put where each
case needs them: ahead, behind,
head on, across, at rest, and each distance at its edge. The count of waiting
ticks is tested in `src/follow.rs`. Arriving beside is tested in
`src/crowd.rs`: off at 0 and just inside and outside the reach; a unit at rest
ahead, behind, to the side and beyond the place, each at its edge; a unit on
its way; the nearest ahead on its way with one at rest behind it; a unit on the
place; a unit going home; no sight; another level; the units added in other
orders; a unit that arrived and walks to its place once it is free; a spot swap
that has its turn first; and the units found near a walk against a look at every
unit, on 400 crowds drawn at random. The early test (`beside_after`) is tested
there too: off by default and at 0; the tick in which a unit that has stood
arrives, worked out by hand from `beside_after`; the ticks in which it waited
behind a unit, which do not count; just inside and just outside
`beside_early_reach`, one above `beside_reach` held to it, and 0 or below off;
a unit on its way ahead, no sight and nobody at rest, which hold early too; a
unit asked in every tick after; a swap of spots that has its turn first; and
the units added in other orders. Closing up is tested in `src/crowd.rs`,
with groups that are done at once, their members put where each case wants
them: off by default; the pairs by the least total of squares, in the tick the
group is done, worked out by hand, with a tie, and the same in any order of
adding; setting out once from further than `follow.arrive_reach`, and not
again until the next pairing; setting out past a unit on its way that is
getting nowhere, which a unit that was only pushed off its home waits for; the
two ends; no swap of homes between members
that are closed up, or with one that has left; a spot under a unit that stands
left out (by side and firmness, for the widest member, at the edge of the two
radii, and with members of two sides) and one without sight left out, but not
within `follow.arrive_reach`; both on the spot's level only; each layer with
its own spots; each of the game's calls
that takes a member out, which moves no other; a group that is not done or is
disbanded left alone; and the cost of a pair, at its edges. What a crowd does with levels is tested in
the suite (`crowd_levels`) where it shows in a unit's place, and in the source
where it does not: the walls of a level, on the platform and the flyover built
by hand in `src/motion.rs` (neither side of a ramp for a unit under it, both
for a unit on it, the walls of the platform for a unit on it, a wall judged at
its nearest point, and the same list as `walls_near` on a mesh with no heights,
for random places and reaches); in `src/crowd.rs`, the walls a unit is given, a
firm unit on a deck over a home (which does not keep a unit on the road below
waiting, 2 to 25 m from that home), a home that holds on its level only (a unit
moved under its home waits and does not go, and one moved 6 m off on the
platform goes and is home), a unit that waits to go home that is not kept
waiting by a unit over it, and a unit that is not held up by a unit ahead of it
on another level; and in `src/group.rs`, the heights of a member's route.

Trying again is tested in `src/crowd.rs`: off by default; a unit that stalls
gets as many routes as `retries` and then reports; each order of the game
starts the count again; with no way to its place a unit reports at once; a unit
that has lost its route gets one to where it was going; a member keeps its
group and speed; a unit in no group is sent to its place on the level of its
route; units over the cap take their turns in the order of their ids; what each
call of the game does to a unit that waits; and a swap of spots and arriving
beside have their turn before a route.
`CrowdSettings::for_groups` is tested in `src/crowd.rs`: it is `for_radius`
with the rules for a big order on, for several radii; a radius of 0 or below
leaves the two reaches off, and one too big for its radii holds a reach at the
most.
Whether a place is taken (`Crowd::taken`) is tested in `src/crowd.rs`: by a unit
that stands firm, of any side, and by a unit at rest of another side, not by one
of its own side, by one on its way or by one going home; only strictly nearer
than the two radii, with a smaller radius asked too; on its level only; and
which missing mesh panics. `spots_round_where` and
`spots_round_at_where` are tested in `src/group.rs`: a `keep` that takes every
place gives the spots of `spots_round`; a refused place is left out and the rest
keep their order; the centre stays; each place in sight is asked once, in that
order, until there are enough; and there are fewer where 32 steps run out.
What `assign` answers is tested there too, against the textbook form of its
method, which the tests keep: on 3,000 small cases with many ties (points on
lattices, on lines and on top of one another, units on the spots, more spots
than units), on 1,200 at the far ends of the coordinates and up to the whole
range apart, and on costs at the edge of what is counted in 32 bits, with the
overflow checks on. The case of two answers with one total in which the lower
unit takes the higher spot is there by itself. The test for a cut route has
unit tests in `src/cut.rs` and `src/follow.rs` too, on
rooms and a strip of 2500 squares built by hand: each way and each verdict, the
first stretch of a route, a leg of more pieces than a walk follows, the anchor,
and what is forgotten when the point changes.

To cover something new, add a test to the module it belongs to. A scenario is
usually a small map drawn as text:

```rust
let map = Map::drawn(&[
    "S.#..",
    "..#..",
    "....G",
]);
assert_eq!(route(&map).points, [map.at('S'), map.corner(2, 1), map.at('G')]);
```

If a change alters any route, any generated mesh, any answer of the movement
code, any height or lookup by height, or anything a crowd does, a fingerprint
test fails and prints the new value. Update it only when the change is meant.

For speed, `cargo run --release --example timing` prints rough timings of
route queries, obstacle changes (600 laid at once, and one on and off), routes
among those obstacles, cost areas, generation, `cast`, `move_along`,
`walls_near` and a thousand units following routes (and the same thousand
again, driving through their turns), on a map the size of a large one, and of
the spots round a goal and who takes which, for 50, 200 and 400 units (a goal
with fewer spots than units is left out: of 200 goals, the lines for 50 units
take 190, those for 200 take 117 and those for 400 take 33). A line of its own
gives the spots of 25 units round a goal in the middle of 400 units that
stand, from `spots_round_where` with `Crowd::taken`: 649 places asked, and 0.29
to 0.30 ms, the least of 20 calls, in eight runs at a load of 58 to 86. The
cost-area lines lay 300 more shapes of the size of the 600, at a
cost of 3000, over a copy of the mesh with the 600. They give the time to lay
them at once; the time of one cost area on and off, on the mesh with the 600
and no cost area, as the line for one obstacle (an `Avoid` one) is measured;
and the routes among the 600 obstacles and the 300 cost areas, between the same
pairs of points as the routes among the 600 alone, so that each line can be set
beside its twin. They work on copies and draw their shapes with a generator of
their own, so what the lines after them count is as it would be without them.
The example ends with crowds on the same map: two armies of 250 crossing (and
the same two armies again on a copy of the map with a height of 0 at every
vertex, where a crowd tells levels apart, though there is only one: 271 arrive
and no tick allocates, as without heights, and a median tick takes about
0.05 ms longer, 0.97 to 1.01 ms against 0.93 to 0.96 ms, measured at a load of
6 to 20; once more without heights, every unit driving through its turns; and
once more with each army on a side of its own), 2000 units with random goals,
ten groups of 50, and 500 standing still. As a game
does, it gives a unit that reports `Stalled` or `NeedsRoute` a new route,
planned from the polygon the unit is on (for a member of a group, a route to
its spot), up to five times, and times that apart from the tick. It counts
allocations too: in these runs a tick of a crowd allocates nothing after the
tenth tick, when its buffers have grown, but for a unit's first fetch of its
walls, which allocates the list once: in the 500 standing still, four units
that went home do it. Another line runs the order of the `town` tests on town 1:
60 units of two classes sent across a generated town as one group with a route
for each layer, in a crowd with the settings of `CrowdSettings::for_radius(3500)`,
`wait_ticks` 300 and `spot_swap_after` 20 (the crowd lines before it have the
default settings), each unit that reports given a new route to its spot every
time, with no limit. It takes a median tick of 0.06 ms (measured at a load of
3 to 8), and 57 of the 60 units arrive, with 78 new routes. A swap of spots
finds a route, so this line allocates in the ticks in which members swap, and
the others do not: 0.03 allocations a tick after the tenth, and at most 10 in
a tick. The two lines of driving units, with a pivot of a half turn, stand
beside the same lines with slowing units. Each time that follows is the range,
over five runs of the example, of the median tick of a run, measured at a load
of 5 to 14. The thousand followers take 0.34 to 0.38 ms driving, with 600
arrived, against 0.33 to 0.35 ms, with 598: about 6 per cent longer. The two
armies take 0.94 to 0.96 ms driving against 0.92 to 0.94 ms, about 3 per cent
longer; 309 arrive, with 252 new routes, against 271 and 361, and no tick
allocates after the tenth.

In the line of the two armies on two sides the armies meet while both are on
their way, where sides change nothing, and each comes to rest where the other
started and has left. So 271 arrive with 361 new routes, as with no sides, no
tick allocates after the tenth, and a median tick takes 0.94 to 0.96 ms. A last
line sends 500 walkers from the left fifth of the map to the right past a row
of 40 units that stand firm, one every 3 m from south to north across the
middle, on routes that know nothing of them: 253 walkers arrive, with 336 new
routes, no unit that stands firm is ever off its place, no tick allocates after
the tenth, and a median tick takes 1.15 to 1.18 ms. Both are ranges over five
runs at a load of 3.1 to 3.7, in which this build and the 0.9.0 build ran in
turn. In those runs the median tick of every crowd line that both builds have
is within 2 per cent of 0.9.0's, taking the middle run of the five: the two
armies take 0.94 ms in both, the 2000 units 4.96 ms against 4.90 ms, and the
ten groups of 50 1.20 ms against 1.18 ms.

0.10.1 was timed against 0.10.0 in seven runs of each build in turn, at a load
of 2.7 to 6.0. Each figure is the least of the seven: at that load the middle
runs of the two builds differ on a line from 9 per cent shorter to 6 per cent
longer, and the least runs agree. Every line that moves units is between 2.5
per cent shorter and 1.0 per cent longer than 0.10.0's: the two armies take
0.96 ms against 0.98 ms, the 2000 units 5.03 ms against 5.05 ms, and the ten
groups of 50 1.22 ms in both. The other lines, whose code 0.10.1 did not
touch, are within 4 per cent, but for the two lines with who takes which spot
for 50 units: 0.169 ms against 0.160 ms, 5.3 per cent longer. That function
has the same instructions in both builds and starts at another address. With
every function of both builds started on a 64-byte boundary
(`-C llvm-args=-align-all-functions=6`) it takes 0.160 ms against 0.161 ms,
and no line is more than 3.3 per cent longer (seven runs of each, at a load of
3.6 to 6.1). So the difference is where the code lies, not what it does, and
another change can move it back.

0.11.0 and 0.12.0 were timed with 0.10.1 in seven rounds, each build run once a
round in an order that turns, at a load of 2.2 to 6.3. Each figure is the least
of a build's seven runs, unless it is said to be of the middle run.

0.12.0 against 0.11.0: who takes which spot is what 0.12.0 made faster. It
takes 0.045 ms for 50 units against 0.159 ms, and 1.36 ms for 200 against 8.89
ms; for 400 units, on the lines that 0.12.0 added, it takes 8.62 ms. Every line
that moves units is between 5.4 per cent shorter and 4.2 per cent longer than
0.11.0's: the two armies take 0.99 ms against 0.97 ms, the 2000 units 4.94 ms
against 4.88 ms, and the ten groups of 50 1.23 ms against 1.18 ms. On the
middle run those lines are within 2.6 per cent: the two armies take 1.01 ms in
both builds, the 2000 units 5.15 ms against 5.14 ms, and the ten groups 1.24 ms
in both. Of the other lines one is more than 5 per cent longer: generation with
no radius on the 3000 mm lattice, 1.5 ms against 1.4 ms. That line is printed
to 0.1 ms, its middle run takes 1.5 ms in both builds, and its code did not
change. No other line is more than 3.7 per cent longer.

0.11.0 against 0.10.1, in the same rounds: every line that moves units is
between 6.1 per cent shorter and 2.8 per cent longer than 0.10.1's (the two
armies take 0.97 ms in both, the 2000 units 4.88 ms against 5.11 ms, and the
ten groups of 50 1.18 ms against 1.22 ms), and within 2.7 per cent on the
middle run. Of the other lines one is more than 5 per cent longer, the building
of the mesh, 1.40 ms against 1.31 ms: it is timed once in a run, and a build's
seven runs of it differ by 19 to 39 per cent. The spots of 200 units are 5.0
per cent longer (29.9 us against 28.5 us), and no other line more than 2.4. Who
takes which spot for 50 units, the line that 0.10.1 had 5.3 per cent longer
than 0.10.0 by where its code lay, takes 0.159 ms against 0.168 ms.

The three builds were also made with every function started on a 64-byte
boundary, as above, and those ran in the same rounds. There the generation line
takes 1.4 ms with 0.12.0 against 1.5 ms with 0.11.0, and the building of the
mesh 1.30 ms with 0.11.0 against 1.29 ms with 0.10.1, which points to where the
code lies, or to the clock, and not to what the code does. In the aligned
builds two lines are more than 5 per cent longer on the least run, and neither
is on the middle run: the spots of 200 units with 0.12.0, 29.5 us against 27.7
us, where the 27.7 is one run of 0.11.0's seven and its next is 29.2; and the
500 units standing still with 0.11.0, a line printed to 0.01 ms, 0.05 ms
against 0.04 ms.

A first run of the builds as they are made, the same evening, is left out:
other work on the machine took the load from 4.8 to 17 while it ran. In its
first four rounds, at a load of 4.8 to 6.8, seven of the lines that move units
were 5.4 to 13.7 per cent longer with 0.11.0 than with 0.10.1 on the least of
the four, which the seven rounds above do not show. Four runs at such a load
are too few.

0.12.4 was timed against 0.12.2 in ten rounds, each build run once a round in
turn, at a load of 4.5 to 12: other work was on the machine all the while. Each
figure is the least of a build's ten runs, and every count that the example
prints is the same in the two builds. Laying is what 0.12.4 made slower. The
600 obstacles go down in 2.56 ms against 2.15 ms, 19 per cent longer; one
obstacle goes on or off in 11.0 us against 9.6 us, 15 per cent; the 300 cost
areas go down in 2.32 ms against 2.05 ms, 13 per cent; and one cost area goes
on or off in 10.6 us against 9.5 us, 12 per cent. Two lines are too short for
the clock of the machine, which steps by 0.042 us: casts read 0.12 us against
0.08 us, three steps against two, and near routes on generated ground 0.42 us
against 0.38 us, ten steps against nine, with 0.42 us in both on the middle of
the ten runs. So casts and moves were timed in bulk, by a harness that is not
in the repository: 1.17 million casts and as many moves between random points
of 300 random maps, in 31 rounds with the builds in turn, the least of each. A
cast takes 128.1 ns against 119.0 ns, 7.6 per cent longer, and a move 192.1 ns
against 186.7 ns, 2.9 per cent; the middle ratios within a round are 1.072 and
1.026. On those maps, a few triangles that often overlap, laying one obstacle
takes 13.5 us against 10.7 us, 26 per cent longer. The first figure of every
other line of the example is no more than 2.5 per cent longer, but for two
that are printed to 0.001 ms (the new routes of the 2000 units, 0.020 ms a
tick against 0.019 ms, and those of the ten groups, 0.011 ms against 0.010
ms). Routes on plain ground take 9.04 us against 9.00 us between far points
and 1.21 us in both between near ones; routes among the 600 obstacles 14.58
us against 14.33 us, and 1.88 us in both; the two armies 0.99 ms against 0.98
ms, the 2000 units 4.96 ms against 4.93 ms, and the ten groups of 50 1.21 ms
against 1.19 ms. The 95th percentiles of the route lines are within 2 per
cent, but for far routes among the obstacles and the cost areas: 92.96 us
against 85.71 us, 8 per cent longer. The 95th percentiles and the worst ticks
of the crowd lines moved both ways, 0.70 to 1.43 times, which at such a load
says nothing of the code.

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or
[MIT license](LICENSE-MIT), at your option.

Unless you explicitly state otherwise, any contribution intentionally submitted
for inclusion in VigNav by you, as defined in the Apache-2.0 license, shall be
dual licensed as above, without any additional terms or conditions.
