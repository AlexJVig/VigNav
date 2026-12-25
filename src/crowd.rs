//! A crowd: many units on routes, kept off each other.
//!
//! A [`Crowd`] owns its units' bodies ([`Mover`]) and routes ([`Follow`]) and
//! moves them together a tick at a time, so that each steers round the others
//! ([`avoid`]) and any that still overlap are pushed apart. It
//! builds on [`Mover`], [`Follow`] and [`choose`](crate::avoid::choose), which
//! can each be used on their own; a game that has a mover of its own can take
//! those and leave the crowd.
//!
//! The sources are those of the parts: Reynolds, "Steering Behaviors for
//! Autonomous Characters", GDC 1999, for following a route and for separation
//! (units that overlap push each other apart); the sampled velocity
//! obstacles of [`avoid`] for steering round others; and
//! Mononen's Detour crowd (Recast & Detour, zlib; the method only) for what a
//! unit looks at: the nearest few neighbours and the nearest few walls, the
//! walls fetched again once the unit has moved a quarter of the reach.
//!
//! # One tick
//!
//! Every decision reads a snapshot taken at the start of the tick, so what
//! happens does not depend on the order the units are visited, and units are
//! visited in id order only because events come out that way. Two things do
//! depend on it, one in step 1 and one in step 7, and are said there. The
//! order the units were added in is another matter: it makes the ids, and an
//! id sets the ticks of a unit's sight checks and wall fetches (steps 7 and 3)
//! and settles ties between units at exactly the same distance (step 2), in
//! exactly the same place or with weights whose shares of a push add up to 9
//! eighths (step 6), so the same units added in another order can make another
//! run.
//!
//! 1. **Snapshot.** Each unit at rest decides whether it is going home (see
//!    [Going home](#going-home)); one that [stands firm](#standing-firm)
//!    neither waits nor goes. Each unit counts the ticks it has been at rest,
//!    neither on a route that is moving nor going home. Units that are going
//!    home and getting nowhere then swap homes with mates (see [Swapping
//!    homes](#going-home)): they are taken in ascending id order, and a unit
//!    that swapped takes no other swap that tick, so this is the one step that
//!    depends on the order of the units. Then each unit's exact position,
//!    velocity, radius and weight, its [side](#sides), whether it stands firm,
//!    and whether it is *on its way*: it has a route and the route is
//!    [`Moving`](Status::Moving), or it is going home. And whether a unit on a
//!    route is getting nowhere (see [Closing up](#closing-up)).
//!    If [`wait_ticks`](CrowdSettings::wait_ticks) is above 0, also where the
//!    route of each unit that is on its way steers it, as a vector from the
//!    unit to its next corner. On a mesh with heights, a unit is at home only on
//!    the level of its home, and sees home only by a walk that arrives on that
//!    level, and the snapshot has the height of the ground under each unit (see
//!    [Levels](#levels)).
//! 2. **Neighbours.** The units are put in a grid of cells as wide as the
//!    reach by counting sort. Each unit on its way looks in the nine cells
//!    round it for units within `reach` of it, sorted by distance and then id,
//!    and keeps the nearest `max_neighbours`. A unit that is not on its way
//!    looks too if a unit on its way has it among those it keeps, and
//!    otherwise stands still. Before it picks its nearest, it leaves out every
//!    unit of another [side](#sides) but one that [stands
//!    firm](#standing-firm) and one that has been at rest longer than it. (A
//!    unit that waits to go home counts the ticks in which no unit on its way
//!    is near it and its home is not covered, in the same grid: see [Going
//!    home](#going-home).) A unit on another level is not a neighbour, and a
//!    unit on its way on another level is not traffic for a unit that waits to
//!    go home (see [Levels](#levels)).
//! 3. **Walls.** A unit's walls are fetched again if it has moved more than a
//!    quarter of `wall_reach` since it last fetched them (a little more for
//!    some units, by id, so that units that set out together do not all
//!    fetch on one tick), every `wall_refresh`
//!    ticks (offset by its id, so that units do not all do it on the same
//!    tick), after [`obstacles_changed`](Crowd::obstacles_changed) and after
//!    [`place`](Crowd::place). On a mesh with heights, the walls are those on
//!    the unit's level (see [Levels](#levels)).
//! 4. **Choose.** A unit on a [`Moving`](Status::Moving) route asks its route
//!    what it wants and how far it has to go (a unit going home, to be
//!    stopped on its home in a straight line), and then
//!    [`choose`](crate::avoid::choose)s a velocity among its neighbours and
//!    its nearest `max_walls` walls. A unit that is not on its way, and that a
//!    unit on its way has among its neighbours, wants to stand still and
//!    chooses in the same way, so it gives way to a unit of its own
//!    [side](#sides) that is going to run into it. It takes the same share of
//!    the avoidance as any other unit does, by weight; units that are on their
//!    way choose first, and what they chose does not depend on what the units
//!    at rest choose. A unit that [stands firm](#standing-firm) chooses
//!    nothing: its velocity is zero, and a unit that chooses takes the whole
//!    of the avoidance against it. So does a unit on its way against a unit at
//!    rest of another side, and a unit at rest against one of another side
//!    that it keeps in view. A unit that has been held up for a while pays
//!    more for standing still ([`Weights::restless`](crate::Weights)), so that
//!    two units that each wait for the other do not wait for ever. If
//!    `wait_ticks` is above 0, a unit on its way also decides, from the
//!    snapshot and the neighbours it has just looked at, whether a unit ahead
//!    that is on its way holds it up (see [Waiting](#waiting)). A unit on
//!    another level holds no unit up, as it is no neighbour.
//! 5. **Step.** Each unit takes a [`Mover::step`] toward the velocity it
//!    chose.
//! 6. **Separation.** Every pair of units whose centres are now closer than
//!    their radii together are pushed apart, along the line between their
//!    centres, by `stiffness` thousandths of the overlap, shared in eighths
//!    by weight as in avoidance: the lighter unit moves more. A unit that
//!    [stands to](#sides) the other (it [stands firm](#standing-firm), or it
//!    is at rest and the other is of another side) takes none of the push, and
//!    the other all of it; of two that stand to each other, the one that has
//!    been at rest longer takes none, and two that have been at rest as long
//!    share it. Where none of that settles it, a member of a group that has
//!    arrived takes none of the push of a mate that has not (see
//!    [Groups](#groups)). Pushes are summed in whole micrometres and
//!    each unit is moved once, by [`Mover::push`], so the order of the pairs
//!    does not matter. Centres that coincide are pushed along x, the lower id
//!    toward -x. On a mesh with heights, units on different levels are not
//!    pushed (see [Levels](#levels)).
//! 7. **Update.** Each unit's route looks at where it got to. Events come out
//!    in id order, and for each unit in the order things happened:
//!    [`Event::Corner`] for every corner passed (those skipped count), then
//!    the change of [`Status`], if there is one. A unit that was held up in
//!    step 4 does not count a tick without progress toward a stall, for at
//!    most `wait_ticks` ticks. If
//!    [`spot_swap_after`](CrowdSettings::spot_swap_after) is above 0, a member
//!    of a group that is on its way and has got no nearer its spot for that
//!    many ticks, or would report [`Stalled`](Event::Stalled), first tries to
//!    swap spots with a mate that has arrived (see [Swapping
//!    spots](#groups)), and says nothing if it does. Members are taken in
//!    ascending id order, each reading the crowd as the members before it
//!    left it, and a mate that swapped is taken by no other that tick, so
//!    this is the other step that depends on the order of the units. If
//!    [`beside_reach`](CrowdSettings::beside_reach) is above 0, a unit that
//!    would report [`Stalled`](Event::Stalled) may instead arrive where it
//!    stands, and with [`beside_after`](CrowdSettings::beside_after) above 0
//!    so may a unit that is still on its way and has stood that long (see
//!    [Arriving beside](#arriving-beside)). If
//!    [`retries`](CrowdSettings::retries) is above 0, a unit that would still
//!    report [`Stalled`](Event::Stalled) or
//!    [`NeedsRoute`](Event::NeedsRoute) may instead be given a route by the
//!    crowd (see [Trying again](#trying-again)).
//! 8. **Groups.** A group whose members have all arrived says
//!    [`Event::GroupArrived`] and is dissolved, after the events of the units.
//!    Groups are taken in ascending id order, so their events are too.
//! 9. **Closing up.** With [`close_up_every`](CrowdSettings::close_up_every)
//!    above 0, a group that was done in this tick, or whose next pairing falls
//!    in it, has its members paired with its spots again (see [Closing
//!    up](#closing-up)), in the order in which the groups were done. It reads
//!    the units as they are after step 8, their places and whether they stand,
//!    and sets the homes that step 1 of the next tick reads. It says nothing.
//!
//! # Waiting
//!
//! A unit that gets no `stall_progress` nearer its goal in `stall_ticks` ticks
//! reports [`Event::Stalled`] and stops. In a queue that is a mistake: the
//! units at the back stand still because the units in front have not gone
//! yet, and when each reports and stops it is in the way, and the game plans
//! it the same route again. [`CrowdSettings::wait_ticks`], 0 and off by
//! default, lets a unit that is held up by a unit ahead that is on its way
//! and going its way leave those ticks out of the count, for at most that
//! many ticks since it last made progress. The test is made in step 4, from
//! the snapshot, with the unit's neighbours (see the setting for it, exactly).
//! It leaves out two things that look alike. A unit behind a unit that is not
//! on its way, at rest or stalled, counts as it did, and so does a unit that
//! meets another head on, which goes the other way: two columns that meet in a
//! lane one unit wide report together, the fronts at the tick they would have,
//! and the units behind them after the units in front have stopped. So a queue
//! with a head that is really stuck reports from the head back, and no unit
//! reports later than `wait_ticks + stall_ticks` ticks after it last made
//! progress.
//!
//! # Units that drive
//!
//! A unit whose kind drives through its turns (`Turning::Driving`) stands while
//! its nose is further than its pivot from the velocity it has chosen, and
//! turns to it. What it would like follows its nose too: a follower asks for
//! less speed the further the nose is off the way, and that changes what the
//! choice among velocities weighs. So the choice at one heading can turn the
//! nose to a heading at which the choice turns it back, and the unit can stand
//! and turn to and fro for good, say by a corner of a wall, a few centimetres
//! from a point of its route.
//!
//! A unit that turns to a velocity that stays the same turns one way only, and
//! for a half turn at most. So the crowd counts, for a unit on its way or going
//! home, the ticks it stands and turns, and notes whether it has turned back.
//! It forgets both when the unit comes to rest, or is going again: at an eighth
//! of its top speed or more, and held up no longer. A unit with no neighbour
//! that has turned back, and any unit that has turned for more than the ticks
//! of a half turn and `avoid.patience` together, weighs the velocities as if
//! its nose were on the way already, so what it wants no longer changes as it
//! turns. Where the velocity wanted wins, it still asks for no more speed than
//! its nose allows. Nothing changes for a unit that slows for its turns.
//!
//! # Groups
//!
//! [`Crowd::move_group`] sends units to one place together: each follows the
//! one route, and then walks to a spot of its own near the goal. The members
//! go at the speed of the slowest of them, and they do not keep a shape on
//! the way. See [`group`](crate::group) for choosing the spots. The mesh makes
//! the spots and knows nothing of units: a game keeps them off units that
//! stand with [`Crowd::taken`] and
//! [`spots_round_where`](NavMesh::spots_round_where).
//! [`CrowdSettings::for_groups`] turns on the settings that help the members of
//! a group to get in, and [closing up](#closing-up), which has them on their
//! spots afterwards.
//!
//! A route is found on one mesh, and units of different classes walk on
//! different meshes. A group of more than one class is sent with
//! [`Crowd::move_group_by_layer`], which takes a route for each layer: it is
//! one group all the same, with one speed (the slowest member's, of whatever
//! class) and one [`Event::GroupArrived`].
//!
//! Members steer round each other as they steer round any unit. The plan for
//! this crate had them pushed apart by separation alone, and that was tried
//! first, and then again once [`Follow`] stopped asking for a new route for a
//! unit that is pushed off its leg (see
//! [`FollowSettings::lost_reach`]). With members left out of each other's
//! neighbours, 48 groups of 10 units on open ground, on 12 random maps,
//! arrive 415 of 480 against 359 with full avoidance, and eight units file
//! through a gap one unit wide by tick 100 against 149; but two members of a
//! group stayed overlapped by 559 mm of 1000 for half a second, and two units
//! of different groups by 355 mm, where steering round each other it was 0 and
//! 2 mm (it is 4 and 6 mm today), and the members of two groups of six crossing
//! head on overlapped by 205 mm against 0. Sent one by one to the same spots,
//! the same units arrived 348 of 480.
//!
//! The price is that a member in place gives way, as a unit at rest does, to
//! the members that come after it. When a group arrives its members are near
//! their spots and not always on them: in the same groups of 10, 42 of the 50
//! members of the 5 groups that arrive whole were more than 100 mm off their
//! spots (against 27 of 120 with separation alone), and 2.8 m is the furthest
//! in the gap. Making members that are in place stand firm against those still
//! walking jammed the gap (seven of eight arrive), so the crowd does not do
//! that by itself: whether a member [stands firm](#standing-firm) is the
//! game's to say. Sending a member that was pushed off its spot back to it at
//! once kept the groups from ever being done: a member that went back no longer
//! counted as arrived, and its going back set the others moving. So members go
//! back as any unit does, when it
//! is quiet, and stay arrived while they do: see [Going
//! home](#going-home).
//!
//! A member that has arrived holds its spot against a mate that has not in
//! separation: the one still walking, or going back to its spot, takes the
//! whole push, so that the members that come after do not shove those already
//! in place so far. This holds between classes: in a group of more than one
//! class (see [`Crowd::move_group_by_layer`]), an arrived member holds its
//! spot against a mate of any class, so a light member in its spot is not
//! pushed off it by a heavier mate that is still walking, where a unit of
//! its own [side](#sides) from another group, or from none, pushes it by
//! weight. Once the group has arrived, the units are ordinary units again, and
//! their spots are still their homes.
//!
//! **Swapping spots.** The members that have arrived can close a spot in: spots
//! are `2r + 100` mm apart for the largest unit, so a member that comes late,
//! and a large one most of all, cannot pass between two of them, and either
//! pushes its way in, late, or does not get in. With
//! [`spot_swap_after`](CrowdSettings::spot_swap_after) above 0 (it is 0 and off
//! by default) a member that is on its way and has got no nearer its spot for
//! that many ticks, and again when it would report [`Stalled`](Event::Stalled),
//! asks to swap spots with a mate: a member of the same group that walks on the
//! same layer, has arrived, is not going home and does not [stand
//! firm](#standing-firm), and has not swapped in this tick. Of those mates for
//! which the two together are nearer to the spots they would have than to
//! those they have (the squares of the two distances, from where each stands,
//! sum to less), it takes the one whose spot is nearest to it, then the one
//! that stands nearest to it, then the lowest id, or, if it
//! has no route to that spot over its own mesh, the next. The two exchange
//! spots, so no spot is lost or given twice, and a member never has a spot of
//! another layer (a spot is a point, and a point of one layer's ground need not
//! be ground of another's). The member gets a route from where it stands to
//! its new spot, and is not stalled: it says nothing, and its group is still
//! walking until it arrives. The mate says nothing and stays
//! [`Arrived`](Status::Arrived), and its spot and its [home](Crowd::home) are
//! the member's old spot, which it goes to at once if it can see it, and
//! otherwise when it is quiet. The mate does not wait to be quiet when it sees
//! its new spot because the member that asked is on its way to the mate's
//! place, a few metres off, and would keep it from being quiet for as long as
//! the mate stands in the way. [`Crowd::spot`] says where a member's spot is
//! now. A swap is made only if it brings the two nearer, so two members that
//! stand where they stood do not swap back; and while the members of a pocket
//! stand still, each swap lowers the sum, over the group, of the squares of the
//! distances to the spots, so the swaps of a pocket end.
//! It is not [swapping homes](#going-home), which is between units that have
//! arrived and whose group is gone, and it changes nothing for a unit that is
//! in no group, or for a member that finds no mate: a member that does
//! reports [`Stalled`](Event::Stalled) as it did. The price is that the mate,
//! which was in place and said [`Arrived`](Event::Arrived), has a spot that may
//! be a long way off and behind others, and is not in place until it has got
//! there: a game that counts the events counts a mate that is on its way to a
//! spot.
//!
//! # Arriving beside
//!
//! A unit cannot always get to its place: the goal of its route, or its spot,
//! for a member of a group. Units at rest may be on it, or round it. Then the
//! unit walks at them until it reports [`Stalled`](Event::Stalled), and has no
//! home. With [`beside_reach`](CrowdSettings::beside_reach) above 0 (it is 0
//! and off by default) it arrives where it stands instead, if all of this
//! holds, in the tick in which it would report:
//!
//! 1. It is no further than `beside_reach` from its place, the last point of
//!    its route.
//! 2. It sees its place, on the level of the place (see [Levels](#levels)).
//! 3. A unit at rest is on the place: its centre is nearer to the place than
//!    the two radii together less `follow.arrive_reach`, and it is not on
//!    another level than the place. Or, of the units that lie ahead of the unit
//!    within the two radii of the straight walk from it to its place, and not
//!    on another level than it, the nearest to it is at rest.
//! 4. A unit is *at rest* here if it is not on its way: one that has arrived or
//!    stalled, one with no route, and one that is going home. Each is read as
//!    it was before the step 7 of this tick changed any route, so the answer
//!    does not depend on the order of the units.
//!
//! Then the unit says [`Event::Arrived`], its status is
//! [`Arrived`](Status::Arrived), and all else is as for any arrival: its
//! [home](Crowd::home) is its place. It is further than `follow.arrive_reach`
//! from that home, and may be further than `home_reach`, so it goes there when
//! the place is free, by the rules of [Going home](#going-home). A spot swap,
//! if it is on, has its turn first, and a unit that swaps says nothing. It is
//! for every unit, in a group or not. A unit is asked when it would report
//! `Stalled`: one that stalls before its place is taken stays stalled.
//!
//! **Early.** With [`beside_after`](CrowdSettings::beside_after) above 0 (it
//! is 0 and off by default) a unit is also asked while it is still on its
//! way: once it has got no nearer for that many ticks, as
//! `follow.stall_ticks` counts them, it is asked in every tick until it gets
//! nearer again or reports. The early test is the four points above with
//! [`beside_early_reach`](CrowdSettings::beside_early_reach) in place of
//! `beside_reach`, and never more than `beside_reach`. It comes after the swap
//! of spots, as the other does.
//!
//! The units near the walk are found in the grid of step 6, in the box round
//! the walk grown by the unit's radius, the greatest radius of the crowd and
//! one cell, so one that step 6 pushed by more than a cell's width, at least
//! twice the greatest radius, can be missed.
//!
//! # Trying again
//!
//! A unit that reports [`Event::Stalled`] or [`Event::NeedsRoute`] waits for
//! the game to plan. With [`CrowdSettings::retries`] above 0 (0, off, by
//! default) the crowd plans for it first: up to that many times between two
//! orders of the game, it finds a route on the unit's mesh from where the unit
//! stands to its place (a member's spot, or the end of its route) and gives it
//! in place of the report. It does in step 7 what a game does that gives such
//! a route in the tick of the report, and no more. With the tries used up, or
//! no route to the place, the unit reports as before, and the game decides.
//! With [`retry_cap`](CrowdSettings::retry_cap) above 0, no more than that
//! many routes are looked for in a tick, in ascending id order, and a unit
//! over the cap waits and says nothing.
//!
//! # Closing up
//!
//! When a group is done many of its members are off their spots: they arrived,
//! made way for mates that walked further in, and took the place where they
//! stood for their home, or swapped homes. With
//! [`CrowdSettings::close_up_every`] above 0 (0, off, by default) the crowd
//! fills the block. In the tick in which a group is done, after its
//! [`Event::GroupArrived`], and every `close_up_every` ticks after, it pairs
//! the group's members with the group's spots again.
//!
//! - **The spots** are those that the members had when the group was done,
//!   each for the layer of the member that had it. A member that had left the
//!   group before took its spot with it.
//! - **The members** are those that the group had then, but those told to
//!   [stand firm](#standing-firm). A member that the game then sends
//!   ([`set_route`](Crowd::set_route), [`move_group`](Crowd::move_group) or
//!   [`move_group_by_layer`](Crowd::move_group_by_layer)),
//!   [`stop`](Crowd::stop)s, [`place`](Crowd::place)s,
//!   [`remove`](Crowd::remove)s or tells to stand firm leaves the closing up,
//!   for good. Its spot is free for the others, and the pairing of the others
//!   goes on.
//! - **The pairs** are those with the least total of the squares of the
//!   straight distances from where each member stands to its spot, so a few
//!   short steps are taken rather than one long one. A distance counts in whole
//!   square centimetres, rounded down, and no more than that of a little over
//!   231 m. Among equal totals the answer depends on the order of the members
//!   (ascending id) and of the spots (that of the members that had them), and
//!   on nothing else.
//! - **Left out** is a spot that has a unit on it which takes no part in this
//!   closing up and [stands to](#sides) a member: the test of
//!   [`Crowd::taken`], with the radius of the widest of the members of the
//!   layer. (Where the members are of more sides than one, any such unit at
//!   rest counts.) And left out is a pair in which the member does not see the
//!   spot from where it stands, on the spot's level; a member within
//!   `follow.arrive_reach` of a spot needs no sight of it. A member with no
//!   spot that it may take keeps the place where it stands for its home. (Sight
//!   is asked of the pairs that an answer makes, not of every member for every
//!   spot: those unseen are barred and the whole is solved again, up to 8
//!   times, and a member whose pair is then still unseen gets no spot.)
//! - **Going there.** The spot that a member is paired with is its
//!   [home](Crowd::home). ([`Crowd::spot`] is `None`, as for any unit in no
//!   group.) It sets out once when it is further than `follow.arrive_reach`
//!   from it, not `home_reach`, and goes as a unit goes home: when it is
//!   quiet, in sight, choosing among the others, and giving up after
//!   `home_patience`, when it takes the place it is at. Until it has set out,
//!   a unit on its way that is *getting nowhere* does not keep it from being
//!   quiet: one that has got no nearer its goal for `home_quiet` ticks, as
//!   its follower counts them (by `follow.stall_progress` along its route, and
//!   no tick it was held up in a queue: see [Waiting](#waiting)). Such a unit
//!   can be waiting for this very member to move, while the member waits for it
//!   to go by. The next pairing gives it a spot again. Members that are closed
//!   up swap no homes. Mates that are in their places do not give way to a mate
//!   that walks to its spot, as they do not to any unit that goes home: it goes
//!   round them.
//! - **The end.** A group is closed up when a pairing leaves every member
//!   within `follow.arrive_reach` of its home, and at the latest with its
//!   [`close_up_times`](CrowdSettings::close_up_times)th pairing after the
//!   first. From then on the crowd does nothing more to it: its members are as
//!   those of any group that is done, and can swap homes again.
//!
//! A group that is never done, and one that is [disbanded](Crowd::disband), is
//! not closed up. Nothing is said when a member is paired, when it goes, or at
//! the end.
//!
//! What it does not do. It is for the block of a group on its own: the spots
//! of two groups that fall together are each group's own, and a spot under a
//! unit of another group of the same side is not left out (that unit gives
//! way), so both can be paired with one place. The block shuffles for some
//! seconds after it is done, and a full block is harder to get out of. A
//! pairing takes time that grows as the cube of the size of the group, and
//! allocates.
//!
//! # Going home
//!
//! A unit at rest that does not [stand firm](#standing-firm) gives way to the
//! units of its [side](#sides) that come its way, and stays where it gave way
//! to unless it goes back. Each unit has a
//! *home* ([`Crowd::home`]): where it was added or
//! [`place`](Crowd::place)d, where the last route that it
//! [`Arrived`](Status::Arrived) at ended (its goal, or its spot, for a member
//! of a group), the place that it gave up trying to get back to, or the spot
//! that [closing up](#closing-up) paired it with. A unit that
//! is given a route, is [`stop`](Crowd::stop)ped, or reports
//! [`Stalled`](Event::Stalled) or [`NeedsRoute`](Event::NeedsRoute)
//! has none, until it next comes to rest in one of those ways. The home is the
//! unit's and not its group's, so a unit goes on going back after its group
//! has arrived and gone.
//!
//! A unit at rest more than `home_reach` (300 mm) from its home, and not
//! [standing firm](#standing-firm), waits until it is quiet: no unit that is
//! on its way, not counting those going home themselves, has been within
//! `home_quiet_reach` (4 m) of it for `home_quiet` ticks (20, a second). (A
//! member that [closing up](#closing-up) has yet to send does not count a unit
//! that is getting nowhere.) Then, if home is in
//! [`line_of_sight`](NavMesh::line_of_sight), it goes home: it asks for the
//! velocity that is straight at home and stops on it, and
//! [`choose`](crate::avoid::choose)s as any unit does, among the others and the
//! walls. There is no route, and nothing is allocated. It stops within
//! `follow.arrive_reach` of home. If it walks for `home_patience` ticks (200,
//! ten seconds) without getting that much nearer than it has been, it gives
//! up, and takes the place it is at for its home; if home goes out of sight it
//! waits again. Members of a band may swap homes before they give up, and a
//! member of a group that is not done keeps its home: see below.
//!
//! Those ticks are counted over all its walks to a home. A unit that has
//! stopped short of it, because it lost sight of it or was told to stand firm,
//! goes on with the count, and with the nearest it has got, when it sets out
//! again. The ticks in which it does not walk are not counted, and the one in
//! which it sets out again is. So a unit whose sight of home comes and goes
//! still comes to rest. The count ends when the unit is at home again, when it
//! gives up, and when its home is set again: it arrives, is placed, swaps
//! homes or spots, or closing up pairs it with another spot. And a unit that
//! sets out from more than `home_reach` further off than where its count began
//! has been pushed off again, and counts from there.
//!
//! A unit does not set out for a home that a unit which [stands to](#sides) it
//! is on and stays on. It counts no quiet tick while its home is *covered*:
//! while such a unit, not on another level than the home, is nearer to the home
//! than the two radii together less `follow.arrive_reach`. A unit that waits
//! to go home itself is about to leave, and covers no home unless its own is
//! covered. So a unit under a unit that stays waits, keeps its home, and goes
//! when the home is free, and units that rest on each other's homes all set
//! out. Without this rule a unit could walk home, get within reach, be pushed
//! off by the unit that takes none of the push, and set out again, for ever, as
//! every one of those tries succeeds.
//!
//! Other units treat a unit that is going home as one that is on its way: they
//! steer round it, and units at rest of its side give way to it, but for those
//! that stand firm. A unit going home does not ask the units at rest that are
//! in their places (within `home_reach` of their own homes) to give way: it
//! goes round them, as they count as standing to it. They gave way to the
//! others and went back, and a unit that moved them would send each of them
//! on its way back in turn. A member that has stopped trying to get home
//! (below) counts as one in its place. It does not count as traffic for
//! another unit that waits to go home, so that units that are going home do
//! not keep each other waiting.
//!
//! **Swapping homes.** A spot of a group is a hole in a formation that
//! the members that are in place can close round: a member that arrived,
//! was pushed out of its spot by those that came after it, and found it
//! walled in by them (spots are `2r + 100` mm apart, so a unit cannot pass
//! between two of them) cannot walk home, and no route or direction sampled
//! gets it in. So the hole is passed outward. Each member keeps a *band*,
//! the group it was last sent with by [`move_group`](Crowd::move_group),
//! until it is given a route, stopped, or sent with another group; it
//! outlasts the group. A unit of a band that is going home and has got no
//! nearer by `follow.arrive_reach` in `home_swap_after` ticks (20, one
//! second), and again when it would give up, asks to swap homes with a mate:
//! a unit of the same band that walks on the same layer, at rest, not going
//! home and not [standing firm](#standing-firm), with a home. A home is a
//! point, and a point of one layer's ground need
//! not be ground of another layer's, where a group has more than one class of
//! unit: a unit that took the home of a mate of another layer could have no
//! sight of it over its own mesh, and would wait for ever. Of those
//! mates for which it is nearer to the mate's home than to its own, and for
//! which the two together are nearer to their homes after the swap than
//! before (the squares of the two distances sum to less), it takes the one
//! whose home is nearest to the unit, then the one nearest to it, then the
//! lowest id. The two exchange homes. The mate is now away from home, which is
//! the hole next to it, and goes there when it is quiet; the unit goes for the
//! place that the mate leaves. A swap can be asked for again by either, and so
//! the hole passes outward to the unit, one mate at a time. Each unit counts
//! its swaps since its home was set, by arriving, by
//! [`place`](Crowd::place), by giving up or by a pairing of [closing
//! up](#closing-up), and takes part in no more than
//! `home_swaps` (8) of them, so the chain ends; a unit that cannot swap gives
//! up as before. A unit that was sent alone has no band, so a game's own goal
//! for a lone unit never moves. A swap is made between the units that are not
//! in a group, once the group has arrived, and, with [closing
//! up](#closing-up), once it is closed up: while it walks, swaps took
//! mates out of spots that others had yet to reach, and fewer units arrived
//! (433 of 480 in the groups with new routes, against 437), so a member whose
//! group has not arrived does not take the place it is at for its home either:
//! it keeps its spot. It rests and tries again while a mate of its group is on
//! its way. When its patience runs out and no mate of its group is on a route
//! that is [`Moving`](Status::Moving), it stops trying, and is at rest where it
//! stands. It tries again when its group is done or ended, when it leaves the
//! group, or when it gets a new route or spot. (A member that
//! is on its way can swap *spots* with a mate that has arrived: see [Swapping
//! spots](#groups).) Swapping
//! is the one step in a tick that depends on the order of the units: units
//! that ask are taken in ascending id order, and a unit swaps no more than
//! once a tick, so the answer is the same for the same crowd. It allocates
//! nothing.
//!
//! A unit that goes home keeps its status. One that has arrived is still
//! [`Arrived`](Status::Arrived) in its [`AgentView`], and there is no event
//! when it goes or when it is back; a group that has said
//! [`Event::GroupArrived`] has said it, and says nothing when a member goes
//! back to its spot.
//!
//! What it does, on the 12 random maps of the tests, 40 units on a 20 by 14 m
//! map: 100 ticks after the end of 600, 88 per cent of the units that arrived
//! on open ground, each to a goal of its own, are within 200 mm of their goals
//! (42 per cent without), the median 3 mm (381 mm); and 100 ticks after a
//! group of 10 arrived, 82 per cent of its members, in the groups that arrive
//! whole, are within 200 mm of their spots (18 per cent), 88 per cent within
//! 300 mm, or 300 ticks after, 96 per cent within 200 mm and none more than
//! 278 mm away. Where members are given new routes and many are still
//! walking, 56 per cent at 100 ticks and 73 per cent at 300. The number of
//! units that arrive is no lower by more than noise (360 of 480 in groups
//! against 359, 437 against 441).
//!
//! What it does not do: it is slow. A member goes only after 20 quiet
//! ticks, a swap is asked for after 20 more, and a hole that is passed out
//! through two or three mates takes about 50 ticks a mate (a second to be
//! quiet, a second to be sure, and the walk), so a hundred ticks after the
//! group arrived, 68 per cent of the members are within 200 mm of their
//! spots on the 60 random maps of a larger run (87 per cent at 300 ticks;
//! without swaps 71 and 80), and a unit waits while any unit that is on
//! its way is within 4 m of it, so in a busy place it waits a long time.
//! `home_reach` is a middle course between the two costs of a smaller one,
//! more units going back and getting in the way of each other (with 200 mm,
//! 3 groups of 48 arrive whole where 5 do, and 471 of 480 units sent one by
//! one with new routes arrive where 474 do), and a larger one, units left
//! further off. `Coord::MAX` turns going home off.
//!
//! # Standing firm
//!
//! A unit that fires, builds or is rooted should stay where it is. A game tells
//! it to stand firm with [`Crowd::set_firm`], and releases it with the same
//! call; [`Crowd::is_firm`] reads what was set. The unit *stands firm* while it
//! was told to and is not on a route that is still [`Moving`](Status::Moving):
//! it has arrived, been stopped or never been sent, or it has reported
//! [`Stalled`](Event::Stalled) or [`NeedsRoute`](Event::NeedsRoute). Then:
//!
//! - it makes room for nobody: it takes a velocity of zero (one that still has
//!   speed brakes to a halt), and a unit that chooses takes the whole of the
//!   avoidance against it ([`Neighbour::standing`](crate::Neighbour::standing));
//! - it takes none of a push, and the other unit takes all of it. Of two units
//!   that stand firm and overlap, the one that has been at rest longer takes
//!   none, and two that have been at rest as long share the push as other units
//!   do. The same goes for a firm unit and a unit of another side at rest,
//!   which [stand to](#sides) each other. A unit that the game puts somewhere
//!   with [`Crowd::place`] counts as at rest from then only;
//! - it does not walk home, and one that was walking home stops. It keeps its
//!   home, and once it is released it goes there, if it is away, as any unit
//!   does;
//! - no other unit sets out for a home that it is on (see [Going
//!   home](#going-home));
//! - it is not taken as a mate for a swap of homes or of spots.
//!
//! On its way, a unit that was told to stand firm is as any other unit, and it
//! stands firm when it comes to rest. With no unit told to stand firm, and
//! every unit on one [side](#sides), a crowd does what it did before there
//! were the two calls, bit for bit.
//!
//! What it does not do. A unit that stands firm is not a wall: units that are
//! pressed against it by others behind them can overlap it. Routes know nothing
//! of units, so a game that wants routes to go round a unit that stands firm
//! lays an [`Avoid`](crate::ObstacleKind::Avoid) area under it. A goal where a
//! unit would overlap one that stands firm cannot be reached: the unit sent
//! there stops beside it and reports [`Stalled`](Event::Stalled).
//!
//! # Sides
//!
//! A unit should make way for its own army and not for the enemy's. A game
//! puts each unit on a side with [`Crowd::set_side`], and [`Crowd::side`] reads
//! it: a `u16`, 0 for a unit that was never told. Two units are of one side
//! when the numbers are equal, so a game gives allied players one number. The
//! rule is that **a unit at rest makes room for units of its own side only**.
//! A unit is at rest while it is neither on a route that is still
//! [`Moving`](Status::Moving) nor [going home](#going-home). To a unit of
//! another side that is on its way or going home, then, a unit at rest is what
//! a unit that [stands firm](#standing-firm) is:
//!
//! - it does not make room for it, and the other takes the whole of the
//!   avoidance against it
//!   ([`Neighbour::standing`](crate::Neighbour::standing));
//! - it takes none of a push from it, and the other takes all of it;
//! - the other, pushed off its home and waiting to go back, does not set out
//!   while this one is on the home and stays there (see [Going
//!   home](#going-home)).
//!
//! A unit *stands to* another when it will not make room for it: it stands
//! firm, or it is at rest and the other is of another side. Of two units that
//! stand to each other and overlap, as two units of two sides at rest do, the
//! one that has been at rest longer takes none of the push, so a unit that
//! comes to rest against one that was there is the one that moves; two that
//! have been at rest as long share it as other units do.
//!
//! A unit at rest that makes way for its own goes by the same rule. Of the
//! units of other sides it keeps in view those that will not move for it, one
//! that stands firm and one that has been at rest longer than it, and goes
//! round them: they are [`standing`](crate::Neighbour::standing) to it. It
//! leaves all other units of other sides out, and does so before it picks its
//! nearest `max_neighbours`, so they use up none of those. Two units of two
//! sides that have been at rest as long keep neither in view.
//!
//! Sides change nothing else. Units on their way avoid each other and push
//! each other by weight whatever their sides, and units of one side are to
//! each other as units are with no sides set: at rest they give way to each
//! other and push by weight, unless one stands firm. Nor is a unit firm for
//! being at rest: it gives way to its own side, and goes home when it is
//! quiet, and on its way there it stands to nobody. With every unit on one
//! side, whatever its number, a crowd does what it does with none set, bit for
//! bit.
//!
//! What it does not do. [Standing firm](#standing-firm)'s limits hold for a
//! unit at rest too, as the units of other sides see it: it is not a wall,
//! routes know nothing of it, and a unit cannot arrive where it would have to
//! overlap one that was there. The count of ticks at rest goes on while a unit
//! makes way, so a unit that steps aside for its own can move a unit of
//! another side that came to rest after it did: that one keeps it in view and
//! gets out of its way, or takes the push. And a unit at rest sees its nearest
//! `max_neighbours` and no more: the units of other sides that it keeps in
//! view are neighbours like any other, and with that many of them nearer than
//! a unit of its own that is coming, it does not see that unit.
//!
//! # Levels
//!
//! Where one surface passes over another, a deck over a road, the plan has two
//! places at one point, and units at that point can be 20 m apart. On a mesh
//! with heights a crowd keeps the two apart.
//!
//! Two places are on *different levels* when their heights differ by more than
//! `follow.level_gap` plus their distance on the plan. That is the rule of
//! [`FollowSettings::level_gap`], which a [`Follow`] keeps for a route that has
//! heights, and `follow.level_gap` of [`CrowdSettings`] (2 m, and 0 if it is
//! negative) is the one number the crowd has for levels: it is not scaled by
//! [`CrowdSettings::for_radius`]. The height of a unit is the height of the
//! ground under it, [`height_at`](NavMesh::height_at) its place. Only places on
//! a mesh with heights are told apart. A unit on a mesh with no heights is on
//! the same level as every unit, so a crowd on meshes with none does what it did
//! before there were heights, bit for bit. A mesh whose heights are all 0 has
//! one level.
//!
//! - **Neighbours.** A unit on another level is not a neighbour: it is not
//!   steered round, does not use up one of the `max_neighbours`, does not make
//!   a unit at rest give way, and does not hold a unit up (see
//!   [Waiting](#waiting)).
//! - **Quiet.** A unit on its way on another level is not traffic for a unit
//!   that waits to go home, so a unit under a deck is not kept waiting by the
//!   units that cross the deck.
//! - **Pushes.** Units on different levels are not pushed apart, if they
//!   overlap on the plan. The heights are read afresh in step 6, from the
//!   places the units have moved to, and only for pairs that overlap.
//! - **Walls.** A unit is given the walls on its level only. Each stretch of
//!   wall is judged at its point nearest the unit on the plan: the height of
//!   the wall there is the height of the ground of the polygon that the wall
//!   bounds, and the wall is on the unit's level if the unit and that point
//!   are, by the rule above, with their distance on the plan. So the sides of a
//!   ramp are not walls of the plaza under it, and the walls of a platform are
//!   not walls of the ground under the platform. A list is judged at the level
//!   the unit had when it fetched it (see step 3 for when that is).
//!   [`NavMesh::walls_near`] and [`NavMesh::walls_near_into`] judge by the plan,
//!   as they did: a game that steers by them itself has to leave out the walls
//!   of another level too.
//! - **Homes.** A home is a point, and a point on a mesh with heights is on
//!   more than one surface where one passes over another, so a home keeps the
//!   height of the ground it was set on: where the unit was added or
//!   [placed](Crowd::place), the last height of the route it arrived at, or
//!   the place it gave up at. A unit is *at home* if it is within `home_reach`
//!   of its home on the plan and on the level of its home. It goes home only
//!   by a straight walk that arrives on that level. So a unit that is under its
//!   home, say after it was pushed off a ramp, is away from home, and with no
//!   way up in sight it waits, and does not settle there. [`Crowd::home`] still
//!   gives the point.
//! - **Members of a group.** A member of a group walks the group's route as it
//!   always did, through its own place, and the route's points after the first.
//!   If the route has heights, so do its points, the member's own place and its
//!   spot have the height of the ground there, and the member follows them by
//!   level: it sees a point, passes it and arrives at it only on that point's
//!   level, and so does not arrive on the ground under its spot, or on the deck
//!   over it. See [`move_group`](Crowd::move_group).
//!
//! What it does not do. Surfaces whose heights differ by less than `level_gap`
//! plus the distance on the plan are taken for one level: a deck 6 m over the
//! ground is told apart from it only where the two are within 4 m on the
//! plan (see the README for what that costs). Ground steeper than 1 in 1 can be
//! taken for another level, as the gap is a height and a ramp rises a height
//! over a short run. A unit has no height of its own, only the ground under it:
//! headroom is for the mesh's maker. Swapping homes and swapping spots choose
//! mates by their distance on the plan, so mates on different levels can swap
//! across them. A game that wants units to take no notice of heights sets
//! `follow.level_gap` as high as the greatest height of its map.
//!
//! # What stays the game's
//!
//! - **Planning.** A crowd plans no route in place of a report unless
//!   [`retries`](CrowdSettings::retries) is above 0 (see [Trying
//!   again](#trying-again)). On [`Event::NeedsRoute`] and
//!   [`Event::Stalled`] the game plans again, from the unit's own place
//!   ([`AgentView::at`]) with
//!   [`find_path_between`](NavMesh::find_path_between), and calls
//!   [`set_route`](Crowd::set_route); on [`Event::Arrived`] there is nothing
//!   to do. A route planned from the unit's point alone starts on the lowest
//!   polygon the point is on, which at a corner where two walls meet may not
//!   be the unit's: see [`find_path`](NavMesh::find_path).
//! - **Crushing and passing through.** Units never pass through each other
//!   here. A game where a tank crushes infantry, or friends pass through
//!   each other, moves those units itself, or leaves them out of the crowd.
//! - **Aircraft and heights.** A unit walks on one mesh, on one surface: it
//!   has no height of its own, and is on the ground the mesh has under it (see
//!   [Levels](#levels)).
//! - **Holding a place.** A unit at rest gives way to units of its own side,
//!   as a unit that is on its way does, and goes back to its home when it is
//!   quiet (see [Going home](#going-home)). It gives no way to the units of
//!   other [sides](#sides) that are on their way. When a unit holds its place
//!   against its own is the game's to say: it tells the unit to stand firm,
//!   and releases it (see [Standing firm](#standing-firm)). A game that wants
//!   a unit back at its place at once sends it there.
//! - **Moving a unit out of a doorway.** The crowd moves a unit at rest only
//!   to give way, to go home and by separation. Where a unit [stands
//!   to](#sides) another, separation moves it only if the other stands to it
//!   too and has been at rest at least as long. Clearing a doorway is the
//!   game's choice.
//!
//! Avoidance is sampled, so units can still touch in crowds; separation
//! resolves that. Two units head on in a gap one unit wide cannot both pass,
//! and report [`Event::Stalled`], with [`wait_ticks`](CrowdSettings::wait_ticks)
//! or without.

use crate::angle::Angle;
use crate::avoid::{self, AvoidSettings, Neighbour, Wish};
use crate::follow::{self, Follow, FollowSettings, Status};
use crate::geom::{Coord, Point, dist_sq};
use crate::group::{GroupId, least_total, member_route};
use crate::mesh::{CONVEX_SLACK, Location, NavMesh, PolyId};
use crate::motion::{Kinematics, Mover, Turning, Velocity};
use crate::path::{Path, same_level};

/// The furthest, in micrometres, that two units are looked at as neighbours.
const MOST_REACH: i64 = 1 << 26;

/// The id of a unit in a [`Crowd`], handed out in order and never reused.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct AgentId(u32);

impl AgentId {
    /// The number of the id: the first unit added to a crowd is 0.
    pub const fn index(self) -> u32 {
        self.0
    }
}

/// What a unit is, as the crowd needs to know.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AgentSpec {
    /// The place in the list of meshes given to [`Crowd::tick`] of the ground
    /// it walks on.
    pub layer: u16,
    /// What it can do, and how big it is.
    pub limits: Kinematics,
    /// How heavy it is. Of two units that meet, each takes a share of the
    /// avoidance in proportion to the other's weight, so a heavy unit holds
    /// its line and a light one steps aside. Equal weights share equally. A
    /// unit that stands firm (see [`Crowd::set_firm`]) takes none of it,
    /// whatever the weights, and nor does a unit at rest against one of
    /// another side that is on its way (see [`Crowd::set_side`]).
    pub weight: u16,
}

/// What a crowd looks at, and how often.
///
/// The distances of [`CrowdSettings::default`] suit units half a metre in
/// radius. For bigger units, start from [`CrowdSettings::for_radius`]. For a
/// game that sends groups, start from [`CrowdSettings::for_groups`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CrowdSettings {
    /// How routes are followed. Its [`level_gap`](FollowSettings::level_gap) is
    /// also the crowd's one number for levels: see [Levels](crate::crowd#levels)
    /// in the module docs.
    pub follow: FollowSettings,
    /// How units choose a velocity among others.
    pub avoid: AvoidSettings,
    /// How near, in millimetres between centres, another unit must be to
    /// count as a neighbour. No more than 67 m.
    pub reach: Coord,
    /// The most neighbours a unit looks at: the nearest.
    pub max_neighbours: u8,
    /// How far, in millimetres, round a unit to fetch walls. A unit fetches
    /// them again when it has gone a quarter of this, or a little more, and
    /// avoidance looks at walls up to a quarter of the horizon's travel at
    /// top speed away, so this should be at least a half more than that: 6 m
    /// serves a unit of 5 m/s at 20 ticks a second and the default horizon.
    pub wall_reach: Coord,
    /// The most walls a unit looks at: the nearest.
    pub max_walls: u8,
    /// Ticks between fetches of a unit's walls. 0 is taken as 1.
    pub wall_refresh: u32,
    /// The part of an overlap, in thousandths, that separation removes each
    /// tick, no more than 1000.
    pub stiffness: u32,
    /// The most ticks, since a unit last made progress, that it may spend held
    /// up by a unit ahead of it that is on its way without those ticks
    /// counting toward `follow.stall_ticks`. 0 turns this off, and is the
    /// default: every tick without progress counts, and a crowd is as it was
    /// before there was this setting, tick for tick.
    ///
    /// A unit in a queue stands still because the units in front of it have not
    /// gone yet, not because it is stuck; but a unit that reports
    /// [`Stalled`](Event::Stalled) stops, and is then in the way, and the game
    /// plans it the same route again. With this above 0, a tick of a unit on a
    /// [`Moving`](Status::Moving) route that makes no progress is not counted
    /// toward `follow.stall_ticks` if the unit is *held up* in it, and only
    /// while fewer than `wait_ticks` such ticks have been spent since the unit
    /// last made progress (the progress that sets its count back to zero:
    /// `follow.stall_progress` nearer the goal than ever). A tick it is not
    /// held up in, and every tick after the `wait_ticks`th, counts as it does
    /// without this.
    ///
    /// A unit is held up in a tick when, of the neighbours it looks at in that
    /// tick (the nearest `max_neighbours` within `reach`, as they were at the
    /// start of the tick), there is one that fits all three of these:
    ///
    /// - is *on its way*: it has a route and the route is
    ///   [`Moving`](Status::Moving). A unit at rest, one going home, one that has
    ///   arrived and one that has reported [`Stalled`](Event::Stalled) is not;
    /// - is *ahead*: the vector from the unit to it, `d`, makes less than a
    ///   quarter turn with the vector from the unit to the point it steers for
    ///   (the next corner of its route), `t` (`d · t > 0`); it is in the way,
    ///   no further to one side of the line to that point than the two radii
    ///   together (`|d × t| <= (r + r') · |t|`); and the two centres are no
    ///   more than twice the two radii together apart. A neighbour beyond
    ///   `reach` is not looked at: the default 8 m is twice the two radii of
    ///   units 2 m in radius, so for wider units the test reaches less far
    ///   than that;
    /// - *goes the unit's way*: the vector from it to the point that it steers
    ///   for, `t'`, makes less than a quarter turn with `t` (`t · t' > 0`).
    ///   Whether it moves is no part of this, so a queue that stands still
    ///   before a door waits. Two units that meet head on, each ahead of the
    ///   other, go opposite ways, so neither waits for the other.
    ///
    /// All of it is read from the snapshot of the tick and from the unit's own
    /// route, in exact integer arithmetic, so the order of the units changes
    /// nothing. A queue whose head is really stuck still reports, from the
    /// head back: the head is held up by no unit that goes its way, so it
    /// reports after `follow.stall_ticks` as it does without this, and stops;
    /// the unit behind it is then held up by a unit that is not on its way, and
    /// counts its ticks from then, and so on down the queue. No unit reports
    /// later than `wait_ticks + follow.stall_ticks` ticks after its last
    /// progress, and one that is never held up reports exactly as it does
    /// without this.
    ///
    /// A game picks it by how long its longest queue takes to clear. Too low,
    /// and units at the back of a queue report [`Stalled`](Event::Stalled)
    /// when they have only waited their turn; too high, and a real jam (two
    /// units in a doorway that does not let both through, or a unit stuck
    /// against a wall with others passing it) reports up to that many ticks
    /// later than it would, and its units stay in the way for so long. With
    /// `follow.stall_ticks` at 100 and 20 ticks a second, 300 (15 s) is a
    /// queue of a few units, or a minute of slow going, ahead of its stall.
    /// Do not use `u32::MAX`: two units whose routes cross at less than a
    /// quarter turn can each be ahead of the other and going its way, and hold
    /// each other up, and would then never report.
    /// [`for_groups`](CrowdSettings::for_groups) sets it to 300.
    pub wait_ticks: u32,
    /// How many ticks a member of a group that is on its way may get no nearer
    /// its spot before it swaps spots with a mate that has arrived, if there
    /// is one it should swap with. 0 turns it off, and is the default: a
    /// member keeps the spot it was given, and a crowd is as it was before
    /// there was this setting, tick for tick.
    ///
    /// A member *gets no nearer* as `follow.stall_ticks` counts it: its route
    /// has not got `follow.stall_progress` shorter in that many ticks, not
    /// counting a tick in which it was held up (see `wait_ticks`). It asks in
    /// the tick that count reaches this number, and again in the tick it would
    /// report [`Stalled`](Event::Stalled); a number of `follow.stall_ticks` or
    /// more asks only then. A member that is in no group, or finds no mate,
    /// does what it did without this setting.
    ///
    /// A *mate* is a member of the same group, on the same layer, that has
    /// [arrived](Status::Arrived), is not going home, does not [stand
    /// firm](crate::crowd#standing-firm) and is not in another swap in this
    /// tick, and with which the swap brings the two nearer to the spots they
    /// would have: the squares of the two distances, from where each
    /// stands to its spot after the swap, sum to less than before. Of such
    /// mates the member takes the one whose spot is nearest to it, then the
    /// one that stands nearest to it, then the lowest id; and if it has no
    /// route from where it stands to that spot over its own mesh, the next.
    /// Members are taken in ascending id order.
    ///
    /// The two exchange spots, so no spot is lost or shared, and a member
    /// never has a spot of another layer. The member gets a route to its new
    /// spot, as [`set_member_route`](Crowd::set_member_route) gives one, and
    /// says nothing: no [`Stalled`](Event::Stalled). The mate stays
    /// [`Arrived`](Status::Arrived) and says nothing; its spot and its
    /// [home](Crowd::home) are the member's old spot, and it goes there at once
    /// if it can see it (it does not wait to be quiet, as the member is on its
    /// way to the mate's place, within a few metres, and would keep it from
    /// ever being quiet), and otherwise as a unit goes home that has been
    /// pushed off its home, when it is quiet. [`Crowd::spot`] gives the spots
    /// as they are now.
    ///
    /// The reason is the pocket. Members that come late, and large ones,
    /// cannot get between members that have arrived, and a spot that is closed
    /// in stays empty. The member takes the spot of the mate that is in its
    /// way, and the mate takes the one beyond, where it can go. The pair
    /// are nearer to their spots together after each swap, so two members that
    /// stand where they stood do not swap back.
    ///
    /// About 20 (a second at 20 ticks a second, as `home_swap_after`) asks
    /// early. A swap finds a route, so a tick in which one is made allocates;
    /// a tick in which none is made allocates nothing, as before.
    /// [`for_groups`](CrowdSettings::for_groups) sets it to 20.
    pub spot_swap_after: u32,
    /// How many routes the crowd may give a unit itself, in place of a report,
    /// between one order of the game and the next. 0, the default, is off: the
    /// crowd gives none.
    ///
    /// Where a tick would report [`Stalled`](Event::Stalled) or
    /// [`NeedsRoute`](Event::NeedsRoute) for a unit, after a swap of spots and
    /// arriving beside have had their turn, and the crowd has given the unit
    /// fewer than this many routes since the game's last order to it, the crowd
    /// finds a route on the unit's own mesh from where it stands to its place,
    /// gives it, and sends no event. The place of a member of a group is its
    /// [spot](Crowd::spot), and the member stays in the group at its speed, as
    /// with [`set_member_route`](Crowd::set_member_route). The place of a unit
    /// in no group is the last point of its route, on the level of the route
    /// where the route and the mesh have heights, and the unit is then as
    /// after [`set_route`](Crowd::set_route), but the count goes on.
    ///
    /// The game's orders start the count again: [`set_route`](Crowd::set_route),
    /// [`move_group`](Crowd::move_group),
    /// [`move_group_by_layer`](Crowd::move_group_by_layer) and
    /// [`set_member_route`](Crowd::set_member_route). A swap of spots does not.
    /// With the count used up, or no route to the place, the unit reports as it
    /// does with this at 0, and the game decides: the crowd does not send it
    /// anywhere else. So a game hears of a unit that cannot arrive only after
    /// the tries are used up, which is later.
    ///
    /// A try finds a route, so a tick in which one is made allocates, as a tick
    /// in which spots are swapped does. See [Trying
    /// again](crate::crowd#trying-again).
    /// [`for_groups`](CrowdSettings::for_groups) sets it to 8.
    pub retries: u32,
    /// The most routes that are looked for in one tick for the units that
    /// [`retries`](CrowdSettings::retries) serves, which are taken in ascending
    /// id order; 0, the default, is no cap. It means nothing with `retries` at
    /// 0.
    ///
    /// A unit that would report in a tick whose searches have all been made
    /// waits for a later tick, and says nothing meanwhile. It is as a unit that
    /// has reported: [`AgentView::status`] is [`Stalled`](Status::Stalled) or
    /// [`NeedsRoute`](Status::NeedsRoute), it has no home, and the other rules
    /// take it to be at rest. A route from the game
    /// ([`set_route`](Crowd::set_route),
    /// [`set_member_route`](Crowd::set_member_route),
    /// [`move_group`](Crowd::move_group) or
    /// [`move_group_by_layer`](Crowd::move_group_by_layer)) ends the wait, and
    /// so does [`stop`](Crowd::stop), after which the crowd gives it no route.
    /// [`place`](Crowd::place) moves it and it waits on, to be tried from where
    /// it was put. After [`disband`](Crowd::disband) it waits on, as a unit in
    /// no group. [`set_firm`](Crowd::set_firm) does not end the wait: it stands
    /// firm while it waits, and sets out at its turn.
    /// [`for_groups`](CrowdSettings::for_groups) sets it to 4.
    pub retry_cap: u32,
    /// How far, in millimetres, a unit at rest may be from its home before it
    /// goes back: more than this, and it waits for it to be quiet. It goes
    /// until it is within `follow.arrive_reach`. A unit that [stands
    /// firm](crate::crowd#standing-firm) does not go back while it does, nor
    /// does a member that has stopped trying (see `home_patience`). See
    /// [`Crowd::home`] and [Going home](crate::crowd#going-home).
    /// `Coord::MAX` turns going home off, all but the one walk that each
    /// pairing of [`close_up_every`](CrowdSettings::close_up_every) gives a
    /// member.
    pub home_reach: Coord,
    /// How many ticks in a row a unit that is away from home waits, with no
    /// unit on its way within `home_quiet_reach` of it, before it goes back.
    /// Units that are going home themselves do not count, so that two of them
    /// do not keep each other waiting. Nor does it count a tick in which a
    /// unit that [stands to](crate::crowd#sides) it is on its home and stays
    /// there (see [Going home](crate::crowd#going-home)). `u32::MAX` makes it
    /// wait for ever, and with 0 it waits for neither. It is also for how long
    /// a unit on its way must have got no nearer its goal to be no traffic to a
    /// member that closing up has yet to send (see [Closing
    /// up](crate::crowd#closing-up)).
    pub home_quiet: u32,
    /// How near, in millimetres between centres, a unit on its way must be to
    /// a unit that waits to go home to keep it waiting. No more than `reach`,
    /// which is as far as units look at each other.
    pub home_quiet_reach: Coord,
    /// How many ticks a unit that is going home may walk without getting
    /// nearer home, by `follow.arrive_reach`, than it has been, before it
    /// gives up and takes the place it is at for its home. They are counted
    /// over all its walks to that home. A member of a band first tries to swap
    /// homes with a mate (see `home_swaps`). A member of a group that is not
    /// done keeps its home instead: it tries again while a mate of its group
    /// is on its way, and stops trying when none is, until its group is done
    /// or ended, it leaves the group, or it gets a new route or spot (see
    /// [Going home](crate::crowd#going-home)).
    pub home_patience: u32,
    /// How many ticks a unit of a band that is going home may walk without
    /// getting nearer home before it tries to swap homes with a mate, counted
    /// as `home_patience` counts them; it tries again when it would give up. A
    /// number of `home_patience` or more makes it try only then.
    pub home_swap_after: u32,
    /// The most swaps of homes that a unit takes part in between the time its
    /// home was set (by arriving, by [`place`](Crowd::place), by giving up or
    /// by a pairing of [`close_up_every`](CrowdSettings::close_up_every)) and
    /// the next time it is set, so that a chain of swaps ends. 0 turns
    /// swapping off. See [Going home](crate::crowd#going-home).
    pub home_swaps: u8,
    /// How far from its place, in millimetres, a unit may be and still arrive
    /// beside it, when units at rest hold it off the place. A unit that would
    /// report [`Stalled`](Event::Stalled) arrives where it stands instead if it
    /// is no further than this from its place, sees it, and a unit at rest is
    /// on it, or is the nearest unit ahead of it on the straight walk to it
    /// (see [Arriving beside](crate::crowd#arriving-beside)). It is one
    /// distance for the whole crowd, whatever the size of a unit. 0, the
    /// default, or less is off. [`for_groups`](CrowdSettings::for_groups) sets
    /// it to 16 times the radius.
    pub beside_reach: Coord,
    /// The ticks that a unit on its way may get no nearer its place before it
    /// is asked to *arrive beside* it early, in every tick from then on. 0,
    /// the default, is off: a unit is asked only in the tick in which it would
    /// report [`Stalled`](Event::Stalled), and a crowd is as it was before
    /// there was this setting, tick for tick.
    ///
    /// A unit *gets no nearer* as `follow.stall_ticks` counts it: its route
    /// has not got `follow.stall_progress` shorter in that many ticks, not
    /// counting a tick in which it was held up (see `wait_ticks`). From the
    /// tick in which that count reaches this number, until the unit gets
    /// nearer again, it arrives where it stands if units at rest hold it off
    /// its place, by the rules of
    /// [`beside_reach`](CrowdSettings::beside_reach), with
    /// [`beside_early_reach`](CrowdSettings::beside_early_reach) in its place.
    /// A swap of spots has its turn first. It is for every unit, in a group or
    /// not. A number of `follow.stall_ticks` or more never asks early, as the
    /// unit reports by then.
    ///
    /// A unit that would wait until it reports stands near its place for
    /// `follow.stall_ticks` ticks first, and in a big group most of the time
    /// is lost in chains of swaps of spots. About 20 (a second at 20 ticks a
    /// second) served the tests. The test allocates nothing. See [Arriving
    /// beside](crate::crowd#arriving-beside).
    /// [`for_groups`](CrowdSettings::for_groups) sets it to 20.
    pub beside_after: u32,
    /// The reach of the early test of
    /// [`beside_after`](CrowdSettings::beside_after), in millimetres: it is
    /// used in place of [`beside_reach`](CrowdSettings::beside_reach), and
    /// never more than it. 0, the default, or less is off, as `beside_reach`
    /// at 0 is: with `beside_after` above 0 and no reach given here, no unit
    /// arrives early. 8 times the radius of the units served the tests. It
    /// means nothing with `beside_after` at 0.
    /// [`for_groups`](CrowdSettings::for_groups) sets it to 8 times the
    /// radius.
    pub beside_early_reach: Coord,
    /// The ticks from one pairing of *closing up* to the next. 0, the default,
    /// is off: the crowd closes no group up, and is as it was before there was
    /// this setting, tick for tick.
    ///
    /// When a group is done many of its members are off their spots: they
    /// arrived, made way for mates, and took the place where they stood for
    /// their home. With this above 0, in the tick in which a group is done
    /// (after its [`Event::GroupArrived`]), and every this many ticks after,
    /// the crowd pairs the group's members with the group's spots again, by the
    /// least total of the squares of the straight distances from where each
    /// member stands, and each member takes the spot it is paired with for its
    /// [home](Crowd::home). It sets out once for it from further than
    /// `follow.arrive_reach`, not `home_reach`, and goes as a unit goes home.
    /// Members that are closed up swap no homes. Closing up ends when a pairing
    /// leaves every member within `follow.arrive_reach` of its home, or after
    /// [`close_up_times`](CrowdSettings::close_up_times) more pairings.
    /// [Closing up](crate::crowd#closing-up) has the whole rule.
    ///
    /// A tick with a pairing takes time that grows as the cube of the size of
    /// the group, and allocates. 100 (5 s at 20 ticks a second), 24 times,
    /// served the tests. [`for_groups`](CrowdSettings::for_groups) sets it to
    /// 100.
    pub close_up_every: u32,
    /// The most pairings of [`close_up_every`](CrowdSettings::close_up_every)
    /// that follow the first one, which is made in the tick in which a group is
    /// done. With 0, the default, there is only that one. It means nothing with
    /// `close_up_every` at 0. [`for_groups`](CrowdSettings::for_groups) sets it
    /// to 24.
    pub close_up_times: u32,
}

/// The walls a unit's list has room for to begin with.
const WALLS_ROOM: usize = 64;

impl CrowdSettings {
    /// The default settings with four distances made to fit units of `radius`
    /// millimetres, for a game whose units are bigger than the half a metre
    /// that the defaults suit.
    ///
    /// The four are the distances that say where a unit's *body* is against a
    /// point of its route or of its home, so they grow with the body:
    ///
    /// - `follow.corner_reach` (500 mm): how near a corner counts as passed;
    /// - `follow.arrive_reach` (100 mm): how near the goal counts as arrived;
    /// - `follow.lost_reach` (6 m): how far from its route a unit is lost;
    /// - `home_reach` (300 mm): how far from its home a unit at rest may be
    ///   before it goes back.
    ///
    /// Each is the default times `radius / 500`, worked out in whole numbers
    /// and rounded down, and then the larger of that and the default, and no
    /// more than [`Coord::MAX`]. So `for_radius(500)` is exactly the default;
    /// a radius below 500, zero or negative gives the default; and
    /// `for_radius(3500)` makes each of the four seven times as long: 3500 mm,
    /// 700 mm, 42 000 mm and 2100 mm. The order of the defaults is kept:
    /// `follow.lost_reach` is no less than `follow.corner_reach` (as its field
    /// says), and `home_reach` no less than `follow.arrive_reach`.
    ///
    /// **What it does not scale.** Everything else is the default's: the other
    /// distances `reach` (8 m), `wall_reach` (6 m), `home_quiet_reach` (4 m),
    /// `follow.stall_progress` (500 mm) and `follow.level_gap` (2 m, a height
    /// between surfaces and not the size of a unit); the counts (`max_neighbours`,
    /// `max_walls`, `home_swaps`, `retries`, `retry_cap`, `close_up_times`,
    /// and the samples
    /// `avoid.directions` and `avoid.rings`); the times (`wall_refresh`,
    /// `wait_ticks`, `spot_swap_after`, `beside_after`, `home_quiet`,
    /// `home_patience`, `home_swap_after`, `close_up_every`,
    /// `follow.sight_every`, `follow.stall_ticks`, `avoid.horizon` and
    /// `avoid.patience`); `stiffness`; and the rest of `avoid`, whose
    /// `avoid.comfort` is a distance with a default of 0 and so stays 0, as
    /// do `beside_reach` and `beside_early_reach`.
    /// [`for_groups`](CrowdSettings::for_groups) is this with the rules for a
    /// big order turned on, for a game that sends groups.
    ///
    /// **Why not the other four.** Scaling them too made things worse. On the
    /// generated towns of the tests (60 units of 2 m and 3.5 m in radius across
    /// each of three towns, 180 units in all, with a new route for each unit
    /// that reports), with the defaults 157 units arrived and 591 new routes
    /// were needed; with all eight distances seven times as long, 142 arrived
    /// and 1141 new routes were needed; with the four above alone, 164 arrived
    /// and 524 new routes were needed. (These were measured before `wait_ticks`
    /// and `spot_swap_after` were added to a crowd, with both off.) Scaling
    /// `reach` and `follow.stall_progress` did the harm. A `reach` of 56 m is
    /// how far a unit looks for neighbours, though it still takes only the
    /// nearest `max_neighbours`; and a `follow.stall_progress` of 3.5 m is the
    /// progress that a unit must make in `follow.stall_ticks` (100 in a crowd)
    /// ticks if it is not to be called stalled. `wall_reach` and
    /// `home_quiet_reach`, like `reach`, are distances a unit looks over and
    /// not where its body is, and were left alone with them.
    ///
    /// **Why these four.** With the defaults a unit that is 7 m across is lost
    /// when it is further than 6 m from its route, which is less than its own
    /// width: `follow.lost_reach` is what ends the [`Event::NeedsRoute`]
    /// reports of units that wide, and with it seven times as long they went
    /// to 0 on the generated towns of the tests. A unit that turns slowly (the
    /// large units of the tests turn at 1820 mrad/s) was seen circling its spot
    /// a few tenths of a metre off, at a speed that does not let it stop within
    /// the default `follow.arrive_reach` of 100 mm; with 700 mm it did not.
    ///
    /// **One set for a crowd.** A crowd has one set of settings, so a crowd of
    /// units of several sizes takes the radius of its widest. The smaller
    /// units then pass corners, arrive and are lost at distances that are
    /// longer than their size needs.
    ///
    /// This is a starting point, not a tuned answer. It was measured on one
    /// kind of map only, the generated towns of the tests with units of 2 m
    /// and 3.5 m, and nothing shows that these four should grow in step, or by
    /// exactly `radius / 500`. A game measures with its own units and maps,
    /// and is free to set any field itself afterwards:
    ///
    /// ```
    /// use vignav::CrowdSettings;
    ///
    /// let mut settings = CrowdSettings::for_radius(3500);
    /// assert_eq!(settings.follow.corner_reach, 3500);
    /// assert_eq!(settings.follow.arrive_reach, 700);
    /// assert_eq!(settings.follow.lost_reach, 42_000);
    /// assert_eq!(settings.home_reach, 2100);
    /// assert_eq!(settings.reach, 8000); // not scaled
    /// settings.follow.stall_ticks = 200;
    /// settings.avoid.comfort = 300;
    /// ```
    pub fn for_radius(radius: Coord) -> Self {
        // `default * radius` is at most 6000 * 2^31, which fits in an `i64`. A
        // negative radius gives a negative number, which is below the default
        // and so becomes the default.
        let scale = |default: Coord| -> Coord {
            let scaled = i64::from(default) * i64::from(radius) / 500;
            scaled.clamp(i64::from(default), i64::from(Coord::MAX)) as Coord
        };
        let base = Self::default();
        Self {
            follow: FollowSettings {
                corner_reach: scale(base.follow.corner_reach),
                lost_reach: scale(base.follow.lost_reach),
                arrive_reach: scale(base.follow.arrive_reach),
                ..base.follow
            },
            home_reach: scale(base.home_reach),
            ..base
        }
    }

    /// The settings for a game that sends units in groups:
    /// [`for_radius`](CrowdSettings::for_radius) of `radius`, with the rules
    /// that help a big order turned on. Every other field is as `for_radius`
    /// has it. Nothing is on unless a game calls this: neither
    /// [`CrowdSettings::default`] nor `for_radius` turns any of them on.
    ///
    /// - [`wait_ticks`](CrowdSettings::wait_ticks) 300 (15 s at 20 ticks a
    ///   second): a unit that waits behind units on their way does not count
    ///   that time toward [`Stalled`](Event::Stalled), so a queue is not
    ///   called stuck.
    /// - [`spot_swap_after`](CrowdSettings::spot_swap_after) 20: a member of a
    ///   group that mates keep out of its spot swaps spots with one of them.
    /// - [`beside_reach`](CrowdSettings::beside_reach) 16 times `radius`: a
    ///   unit that units at rest keep off its place arrives beside it (see
    ///   [Arriving beside](crate::crowd#arriving-beside)).
    /// - [`beside_after`](CrowdSettings::beside_after) 20 and
    ///   [`beside_early_reach`](CrowdSettings::beside_early_reach) 8 times
    ///   `radius`: within this shorter reach, a unit that has got no nearer for
    ///   20 ticks arrives beside its place without waiting until it would
    ///   report.
    /// - [`retries`](CrowdSettings::retries) 8 and
    ///   [`retry_cap`](CrowdSettings::retry_cap) 4: the crowd gives a unit that
    ///   would report `Stalled` or `NeedsRoute` a route itself, up to 8 times
    ///   between two orders of the game, and for no more than 4 units in a tick
    ///   (see [Trying again](crate::crowd#trying-again)).
    /// - [`close_up_every`](CrowdSettings::close_up_every) 100 and
    ///   [`close_up_times`](CrowdSettings::close_up_times) 24: after a group is
    ///   done its members are paired with its spots again, every 5 s at 20
    ///   ticks a second and up to 24 times more, so that the block fills (see
    ///   [Closing up](crate::crowd#closing-up)).
    ///
    /// The two reaches are no less than 0, which is off, and no more than
    /// [`Coord::MAX`], so a radius of 0 or below leaves them off, as
    /// `for_radius` leaves its distances at the default. A radius below 500 has
    /// the distances of `for_radius` at their default and reaches of 16 and 8
    /// times itself.
    ///
    /// `radius` is that of the units, or of the widest where they are of
    /// several sizes, as for `for_radius`: a crowd has one set of settings. A
    /// game can set any field itself afterwards.
    ///
    /// # What it costs
    ///
    /// - **`Arrived` does not mean in place.** A unit may say
    ///   [`Arrived`](Event::Arrived) from as far from its place as the reach:
    ///   8 m for units 1 m across, and 56 m for units 7 m across (half as far
    ///   by the early test). It goes to its place when the place is free (see
    ///   [Going home](crate::crowd#going-home)). A game that needs a unit at
    ///   its place compares where it is with its [home](Crowd::home).
    /// - **Some ticks allocate.** A swap of spots and a try of the crowd each
    ///   find a route, and that search allocates, and so does a pairing of
    ///   closing up, which also takes time that grows as the cube of the size
    ///   of the group. A tick with none of these allocates nothing, as without
    ///   them.
    /// - **A member in place may be moved.** A swap of spots gives the mate,
    ///   which was in place, another spot, perhaps a long way off (see
    ///   `spot_swap_after`); and for some seconds after `GroupArrived` members
    ///   walk to the spots they are paired with, and a full block is harder to
    ///   get out of.
    /// - **A real jam reports later.** A unit that is held up may report
    ///   `Stalled` up to 300 ticks later than it would (see `wait_ticks`), and
    ///   a unit that cannot get to its place is given routes by the crowd, up
    ///   to 8, before the game hears of it.
    ///
    /// ```
    /// use vignav::CrowdSettings;
    ///
    /// // For units 1 m across.
    /// let settings = CrowdSettings::for_groups(500);
    /// assert_eq!(settings.wait_ticks, 300);
    /// assert_eq!(settings.spot_swap_after, 20);
    /// assert_eq!(settings.beside_reach, 8_000);
    /// assert_eq!((settings.beside_after, settings.beside_early_reach), (20, 4_000));
    /// assert_eq!((settings.retries, settings.retry_cap), (8, 4));
    /// assert_eq!((settings.close_up_every, settings.close_up_times), (100, 24));
    ///
    /// // All else is as `for_radius` has it, and a game may change any field.
    /// let mut large = CrowdSettings::for_groups(3_500);
    /// assert_eq!(large.follow, CrowdSettings::for_radius(3_500).follow);
    /// assert_eq!(large.beside_reach, 56_000);
    /// assert_eq!(large.beside_early_reach, 28_000);
    /// large.beside_reach = 0; // no unit arrives beside its place
    /// ```
    pub fn for_groups(radius: Coord) -> Self {
        // `saturating_mul` does not wrap, and `max` turns a negative product,
        // which is from a negative radius, into the default of 0.
        let radii = |n: Coord| radius.saturating_mul(n).max(0);
        Self {
            wait_ticks: 300,
            spot_swap_after: 20,
            beside_reach: radii(16),
            retries: 8,
            retry_cap: 4,
            beside_after: 20,
            beside_early_reach: radii(8),
            close_up_every: 100,
            close_up_times: 24,
            ..Self::for_radius(radius)
        }
    }
}

impl Default for CrowdSettings {
    /// Neighbours within 8 m, the nearest 6 of them; walls within 6 m
    /// fetched every 16 ticks, the nearest 8 of them (Detour's counts); half
    /// of an overlap removed each tick; a unit goes home when it is more than
    /// 300 mm from it and no unit on its way has been within 4 m of it for 20
    /// ticks (1 s), asks a mate of its band and layer to swap homes after 20
    /// ticks (1 s)
    /// of getting no nearer (at most 8 swaps), and gives up after 200 ticks
    /// (10 s) of getting no nearer.
    /// A unit is stalled after 100 ticks
    /// (5 s at 20 ticks a second) without 500 mm of progress, not the 40 of a
    /// unit on its own: in a crowd a unit can wait that long for others to
    /// pass, and a unit that is called stalled stops, and is then in the way.
    /// A unit that waits behind another that is on its way counts every tick
    /// without progress (`wait_ticks` 0); see `wait_ticks`. A member of a group
    /// keeps the spot it was given (`spot_swap_after` 0). No unit arrives
    /// beside its place (`beside_reach` 0, and `beside_after` and
    /// `beside_early_reach` 0 for the early test). The crowd gives no route in
    /// place of a report (`retries` 0, and `retry_cap` 0). No group is closed
    /// up (`close_up_every` 0, and `close_up_times` 0).
    /// [`for_groups`](CrowdSettings::for_groups) turns all of these on.
    fn default() -> Self {
        Self {
            follow: FollowSettings {
                stall_ticks: 100,
                ..FollowSettings::default()
            },
            avoid: AvoidSettings::default(),
            reach: 8000,
            max_neighbours: 6,
            wall_reach: 6000,
            max_walls: 8,
            wall_refresh: 16,
            stiffness: 500,
            wait_ticks: 0,
            spot_swap_after: 0,
            retries: 0,
            retry_cap: 0,
            home_reach: 300,
            home_quiet: 20,
            home_quiet_reach: 4000,
            home_patience: 200,
            home_swap_after: 20,
            home_swaps: 8,
            beside_reach: 0,
            beside_after: 0,
            beside_early_reach: 0,
            close_up_every: 0,
            close_up_times: 0,
        }
    }
}

/// Something a crowd noticed in a tick.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Event {
    /// A unit passed a corner of its route, or skipped one it could see
    /// past. `index` is the place of the corner in the route's points.
    Corner {
        /// The unit.
        agent: AgentId,
        /// The corner.
        index: usize,
    },
    /// A unit is within reach of the end of its route, once for each route.
    /// A unit that goes back home afterwards (see [`Crowd::home`]) does not
    /// say it again. With [`beside_reach`](CrowdSettings::beside_reach) above
    /// 0 a unit also says it where units at rest hold it off the end of its
    /// route, up to that far from it (see [Arriving
    /// beside](crate::crowd#arriving-beside)).
    Arrived(AgentId),
    /// A unit has made no progress along its route for too long: a wall, a
    /// crowd or too little speed. Plan again, from the unit's own place
    /// ([`AgentView::at`]) with [`find_path_between`](NavMesh::find_path_between).
    /// With [`retries`](CrowdSettings::retries) above 0 the crowd first tries
    /// that itself (see [Trying again](crate::crowd#trying-again)), and this is
    /// said when the tries have not served.
    Stalled(AgentId),
    /// A unit has left its route: it cannot see the corner it steers for and
    /// is further than [`FollowSettings::lost_reach`] from the route. Or its
    /// route is shown to be cut: it cannot see the corner, and straight walks
    /// show that no way leads to it and that some way is cut (a wall was laid
    /// across the route, say; see [`Follow::update`]). Plan again, from the
    /// unit's own place ([`AgentView::at`]) with
    /// [`find_path_between`](NavMesh::find_path_between). A unit that is
    /// pushed off its route by a crowd, and is nearer than that, and cannot
    /// tell that the route is cut, goes on, and is [`Stalled`](Event::Stalled)
    /// if it gets nowhere. So does one on the first stretch of a route that
    /// cannot be walked, until it has seen its point. With
    /// [`retries`](CrowdSettings::retries) above 0 the crowd first tries a new
    /// route itself, as for [`Stalled`](Event::Stalled).
    NeedsRoute(AgentId),
    /// Every member still in a group has arrived. The group is dissolved. It
    /// comes after the events of the units, groups in ascending id order. With
    /// [`close_up_every`](CrowdSettings::close_up_every) above 0 the crowd
    /// then [closes the group up](crate::crowd#closing-up), and says nothing of
    /// that.
    GroupArrived(GroupId),
}

/// What a unit is doing, as a game reads it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AgentView {
    /// Where it is.
    pub at: Location,
    /// How far it moved last tick, in micrometres. A push by another unit is
    /// not part of it.
    pub velocity: Velocity,
    /// The way it faces.
    pub heading: Angle,
    /// The speed it was commanded last tick, in micrometres a tick.
    pub speed: u32,
    /// Where its route stands, or `None` if it has no route.
    pub status: Option<Status>,
    /// The point of its route it is steering for, while it is
    /// [`Moving`](Status::Moving).
    pub next_corner: Option<Point>,
    /// The group it moves with, if it is in one. See
    /// [`move_group`](Crowd::move_group).
    pub group: Option<GroupId>,
}

/// One unit of a crowd.
#[derive(Clone, Debug)]
struct Agent {
    id: AgentId,
    spec: AgentSpec,
    mover: Mover,
    follow: Option<Follow>,
    /// The walls round where the unit was when it last fetched them.
    walls: Vec<(Point, Point)>,
    /// Where it was then.
    walls_at: Point,
    /// Whether `walls` can be used.
    walls_valid: bool,
    /// For how many ticks it has been held up: on its way, but going slowly.
    /// Never more than `settings.avoid.patience`.
    waited: u32,
    /// Its turning on the spot.
    spin: Spin,
    /// It is held up this tick by a unit ahead that is on its way and goes its
    /// way: its tick without progress does not count toward a stall (see
    /// `CrowdSettings::wait_ticks`). Set in step 4, and only when
    /// `wait_ticks` is above 0.
    held: bool,
    /// The group it is in, if any.
    group: Option<GroupId>,
    /// The spot it was given with its group, which means something only
    /// while `group` is `Some`.
    spot: Option<Location>,
    /// The most speed, in micrometres a tick, that its group lets it have:
    /// the slowest member's top speed. `u32::MAX` if it is in no group.
    cap: u32,
    /// Where it goes back to when it has been pushed off, if it has a place.
    home: Option<Point>,
    /// The height of the ground at `home`, or the polygon to read it from: it
    /// means something only while `home` is `Some`, and is read only on a
    /// mesh with heights.
    home_ground: HomeGround,
    /// It is away from home, at rest, and waiting for it to be quiet.
    waiting: bool,
    /// It is walking home.
    homing: bool,
    /// For how many ticks no unit on its way, and not walking home, has been
    /// within reach of it, while it is `waiting`.
    quiet: u32,
    /// How far from home, in millimetres, it set out from when the count of
    /// its walks there began, or `None` if no count is open: see
    /// `Agent::decide_home`. `home_best` and `home_idle` are the count, and
    /// mean something only while there is one.
    home_from: Option<i64>,
    /// How near home it has got since the count began, in millimetres.
    home_best: i64,
    /// For how many ticks of walking it has got no nearer by `arrive_reach`.
    home_idle: u32,
    /// The group it was last sent with, until it is given a route, stopped or
    /// sent with another group: its mates are the units with the same band
    /// that walk on its layer, and it may swap homes with them. It lasts after
    /// the group is gone.
    band: Option<GroupId>,
    /// How many times its home has changed by a swap since it was set.
    swaps: u8,
    /// Whether its home changed by a swap in this tick's swapping.
    swapped: bool,
    /// It is a member of a group that is not done and has stopped trying to go
    /// home: its patience ran out with no mate of its group on its way (see
    /// [`swap_homes`]). It keeps its home, and neither waits nor goes, until it
    /// is in no group, is given a route or put in a group, or its home is set
    /// again. `Agent::decide_home` clears it for a unit in no group, so nothing
    /// that ends a group or takes a unit out of one has to.
    stopped: bool,
    /// What it asks for this tick, going home and getting nowhere.
    stuck: Stuck,
    /// The side it is on (see [`Crowd::set_side`]). At rest it makes room
    /// for units of its own side only: see [`Agent::stands_to`].
    side: u16,
    /// The game has told it to stand firm (see [`Crowd::set_firm`]). It is in
    /// effect only while the unit is at rest: see [`Agent::stands_firm`].
    firm: bool,
    /// For how many ticks it has been at rest: 0 while it is on its way or
    /// going home, and when the game [`place`](Crowd::place)s it, and one more
    /// each tick that it is not. Of two units that stand to each other and
    /// overlap, the one with more holds.
    rested: u32,
    /// The routes the crowd has given it in place of a report since the game's
    /// last order to it, no more than `settings.retries`.
    tries: u32,
    /// It would have reported `Stalled` or `NeedsRoute`, which is its route's
    /// status, but `settings.retry_cap` routes had been looked for in that
    /// tick: it says nothing, and is tried or reports in a later one.
    queued: bool,
    /// The group that the crowd is closing up, if it is one of the members
    /// that are paired (see `CrowdSettings::close_up_every`): it was a member
    /// when the group was done, and the game has given it no order since (see
    /// [`Agent::quit_closing`]). It swaps no homes meanwhile. Some
    /// `Crowd::closing` has this group.
    closing: Option<GroupId>,
    /// A pairing has given it a spot, and it has neither set out since nor
    /// been found within `arrive_reach` of home: until then it sets out from
    /// further than that, and not only from further than `home_reach`.
    fresh: bool,
}

/// A unit's turning on the spot, on its way or going home, since it was last
/// going and held up no longer: see [Units that
/// drive](crate::crowd#units-that-drive).
#[derive(Clone, Copy, Debug)]
struct Spin {
    /// The way it faced when it last chose.
    faced: Angle,
    /// For how many ticks it has turned.
    ticks: u32,
    /// The hand of its last turn: 1, -1, or 0 before the first.
    hand: i32,
    /// It has turned one way and then back.
    back: bool,
}

impl Spin {
    fn new(faced: Angle) -> Self {
        Self {
            faced,
            ticks: 0,
            hand: 0,
            back: false,
        }
    }

    /// Takes note of a unit that stands and now faces `heading`.
    fn note(&mut self, heading: Angle) {
        let hand = (heading.0.wrapping_sub(self.faced.0) as i32).signum();
        if hand != 0 {
            self.ticks = self.ticks.saturating_add(1);
            self.back |= hand == -self.hand;
            self.hand = hand;
        }
    }
}

/// What is known of the height of the ground at a unit's home. A home is a
/// point, and where one surface passes over another a point is on more than one
/// surface, so the home keeps the height of the one it was set on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum HomeGround {
    /// Not read yet: the ground of this polygon at the home. A unit that is
    /// added or placed has no mesh at hand to read it from, so the first tick
    /// that needs it reads it.
    Of(PolyId),
    /// The height of the ground at the home, in millimetres.
    Height(Coord),
}

/// What a unit that is going home and getting nowhere asks for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Stuck {
    /// Nothing: it is getting on, or not going.
    No,
    /// To swap homes with a mate, if one will; otherwise it goes on.
    Swap,
    /// To swap homes with a mate, if one will; otherwise to take the place it
    /// is at for its home.
    GiveUp,
}

impl Agent {
    /// Whether it is a member of a group that has arrived, and is not going
    /// back to its spot: it holds its spot.
    fn holds(&self) -> bool {
        self.group.is_some()
            && !self.homing
            && self.follow.as_ref().map(Follow::status) == Some(Status::Arrived)
    }

    /// Whether it stands firm: it was told to, and it is not on a route that
    /// is still [`Moving`](Status::Moving).
    fn stands_firm(&self) -> bool {
        self.firm && !self.on_its_way()
    }

    /// Whether it *stands to* `other`, which is to say will not make room for
    /// it: see [`Agent::stands_to_side`].
    fn stands_to(&self, other: &Agent) -> bool {
        self.stands_to_side(other.side)
    }

    /// Whether it *stands to* a unit of `side`: it stands firm, or it is at
    /// rest, neither on its way nor going home, and `side` is not its own.
    fn stands_to_side(&self, side: u16) -> bool {
        self.stands_firm() || (!self.on_its_way() && !self.homing && self.side != side)
    }

    /// What it can do now: its own limits, with a top speed no more than its
    /// group's.
    fn limits(&self) -> Kinematics {
        Kinematics {
            top_speed: self.spec.limits.top_speed.min(self.cap),
            ..self.spec.limits
        }
    }

    /// Whether it is on a route that is still [`Moving`](Status::Moving).
    fn on_its_way(&self) -> bool {
        self.follow
            .as_ref()
            .is_some_and(|follow| follow.status() == Status::Moving)
    }

    /// Takes it out of the closing up of its group, if it is in one: the game
    /// has sent it, stopped it, moved it or told it to stand firm. The pairing
    /// of the others goes on.
    fn quit_closing(&mut self) {
        self.closing = None;
        self.fresh = false;
    }

    /// Whether a unit of `radius` put at `place` would be on this one: their
    /// centres strictly nearer than the two radii together, and the two not on
    /// different levels. `level` is the height of the ground at the place, and
    /// `own` that under this unit, which is asked only of a unit near enough.
    fn is_on(
        &self,
        place: Point,
        level: Option<Coord>,
        radius: Coord,
        gap: Coord,
        own: impl FnOnce(&Agent) -> Option<Coord>,
    ) -> bool {
        let near = i64::from(radius) + i64::from(self.spec.limits.radius);
        if near <= 0 {
            return false;
        }
        let apart = apart_from(self.mover.exact(), place);
        apart < (i128::from(near) * 1000).pow(2) && !other_level(level, own(self), gap, apart)
    }

    /// If it is on its way, the vector, in micrometres, from where it is to
    /// the point its route steers for. A unit going home has none.
    fn wants(&self) -> Option<(i64, i64)> {
        let corner = self.follow.as_ref()?.next_corner()?;
        let (x, y) = self.mover.exact();
        Some((
            i64::from(corner.x) * 1000 - x,
            i64::from(corner.y) * 1000 - y,
        ))
    }

    /// Whether a pairing of closing up may give it `spot`, a place of `mesh`:
    /// it is within `arrive` of the spot and on its level, or it sees the spot
    /// from where it stands, on the spot's level.
    fn may_take(&self, mesh: &NavMesh, spot: Location, arrive: Coord, gap: Coord) -> bool {
        let level = height_of(mesh, spot).map(|height| (height, gap));
        let apart = apart_from(self.mover.exact(), spot.point);
        at_home(mesh, self.mover.at, apart, arrive, level)
            || sees_home(mesh, self.mover.at, spot.point, level)
    }

    /// Takes what a pairing of closing up gives it, and returns its home: the
    /// point of `spot`, or with none the place where it stands. Where that is
    /// another home than it had, it starts on it afresh. With a spot it then
    /// sets out from further than `arrive_reach`, unless it is on its way
    /// there already.
    fn take_pair(&mut self, mesh: &NavMesh, spot: Option<Location>) -> Point {
        let (home, ground) = match spot {
            Some(spot) => (
                spot.point,
                height_of(mesh, spot).map_or(HomeGround::Of(spot.poly), HomeGround::Height),
            ),
            None => (self.mover.at.point, HomeGround::Of(self.mover.at.poly)),
        };
        if self.home != Some(home) {
            self.homing = false;
            self.waiting = false;
            self.quiet = 0;
            self.home_from = None;
            self.home_best = 0;
            self.home_idle = 0;
        }
        self.home = Some(home);
        self.home_ground = ground;
        self.swaps = 0;
        self.fresh = spot.is_some() && !self.homing;
        home
    }

    /// Looks for a route from where it is to its place, the spot of a member of
    /// a group and else the last point of its route, and gives it as the game
    /// would, with `set_member_route`, or with `set_route` for a unit in no
    /// group, counting it in `tries`. Returns whether there was a route.
    fn try_again(&mut self, mesh: &NavMesh) -> bool {
        let place = match self.group {
            Some(_) => self.spot,
            None => self.end_of_route(mesh),
        };
        let Some(path) = place.and_then(|place| mesh.find_path_between(self.mover.at, place))
        else {
            return false;
        };
        self.follow = Some(Follow::new(path).with_stagger(self.id.0));
        self.home = None;
        match self.group {
            Some(_) => self.stopped = false,
            None => self.band = None,
        }
        self.tries += 1;
        true
    }

    /// The last point of its route, on the mesh: on the level of the route,
    /// where the route and the mesh have heights. `None` if it is off the mesh,
    /// as under a building laid since.
    fn end_of_route(&self, mesh: &NavMesh) -> Option<Location> {
        let follow = self.follow.as_ref()?;
        let end = *follow.points().last()?;
        // A point of a route is on the mesh, or a hair off it.
        let slack = CONVEX_SLACK as Coord;
        match follow.heights().last() {
            Some(&height) => mesh.nearest_at(end, height, slack),
            None => mesh.nearest(end, slack),
        }
    }

    /// The height of the ground at the unit's home, on a mesh with heights: read
    /// from the polygon it was set on the first time it is asked, and kept.
    /// `None` on a mesh with no heights, for a unit with no home, and for a home
    /// on a polygon the mesh does not have.
    fn home_height(&mut self, mesh: &NavMesh) -> Option<Coord> {
        if !mesh.has_heights() {
            return None;
        }
        let home = self.home?;
        match self.home_ground {
            HomeGround::Height(height) => Some(height),
            HomeGround::Of(poly) => {
                let height = (poly.index() < mesh.polygon_count())
                    .then(|| mesh.height_in(poly.index(), home))?;
                self.home_ground = HomeGround::Height(height);
                Some(height)
            }
        }
    }

    /// Begins the count of its walks home, `left` millimetres from there: see
    /// `Agent::decide_home`.
    fn start_count(&mut self, left: i64) {
        self.home_from = Some(left);
        self.home_best = left;
        self.home_idle = 0;
    }

    /// Counts a tick of walking home that finds it `left` millimetres from
    /// there, and sets what it asks for where it is getting nowhere.
    fn count_tick(&mut self, left: i64, settings: &CrowdSettings) {
        if left + i64::from(settings.follow.arrive_reach) < self.home_best {
            self.home_best = left;
            self.home_idle = 0;
        } else {
            self.home_idle += 1;
        }
        if self.home_idle >= settings.home_patience {
            self.stuck = Stuck::GiveUp;
        } else if self.band.is_some() && self.home_idle == settings.home_swap_after {
            self.stuck = Stuck::Swap;
        }
    }

    /// Step 1, for one unit: whether it is away from home and waiting for it
    /// to be quiet, and whether it is on its way home, this tick.
    ///
    /// A unit at rest with a home that is more than `home_reach` from it
    /// waits, and once it has had `home_quiet` quiet ticks, and sees home,
    /// goes. It goes until it is within `arrive_reach` of home, or it has got
    /// no nearer by that for `home_patience` ticks, when it asks to swap homes
    /// with a mate or take the place it is at for its home (see
    /// [`swap_homes`]), or it loses sight of home, when it waits again.
    ///
    /// Those ticks, and the nearest it has got, are a count that outlasts a
    /// walk: a unit that loses sight of home, or is told to stand firm, and
    /// sets out again goes on with it. Ticks in which it does not walk are not
    /// in it, and the tick in which it sets out again is. It ends when the
    /// unit is at home, when it gives up and when its home is set again. And a
    /// unit that sets out from more than `home_reach` further off than it did
    /// when the count began has been pushed off again, and counts from there.
    /// A count that began at each setting out would never run out for a unit
    /// whose sight of home came and went.
    ///
    /// On a mesh with heights a unit is at home only on its home's level: it
    /// is within the reach on the plan, and its height and the height of its
    /// home differ by no more than `follow.level_gap` plus the distance (see
    /// [`same_level`]). It sees home only by a walk that arrives on that level.
    /// A unit under its home, say, is away from home, and has no sight of it.
    ///
    /// A unit that stands firm neither waits nor goes: one that was walking
    /// home stops, and keeps its home. Nor does a member that has stopped
    /// trying (see [`swap_homes`] and `Agent::stopped`).
    fn decide_home(&mut self, settings: &CrowdSettings, mesh: &NavMesh) {
        self.waiting = false;
        self.swapped = false;
        self.stuck = Stuck::No;
        // Only a member of a group stays stopped: once its group is done or
        // ended, or it has left it, it tries again.
        if self.group.is_none() {
            self.stopped = false;
        }
        if self.stands_firm() || self.stopped {
            self.homing = false;
            self.quiet = 0;
            return;
        }
        let Some(home) = self.home.filter(|_| !self.on_its_way()) else {
            self.homing = false;
            self.quiet = 0;
            return;
        };
        let (x, y) = self.mover.exact();
        let (dx, dy) = (
            i128::from(x) - i128::from(home.x) * 1000,
            i128::from(y) - i128::from(home.y) * 1000,
        );
        let apart = dx * dx + dy * dy;
        let level = self
            .home_height(mesh)
            .map(|height| (height, settings.follow.level_gap));
        let arrive = settings.follow.arrive_reach;
        if self.homing {
            if at_home(mesh, self.mover.at, apart, arrive, level) {
                self.homing = false;
                self.quiet = 0;
                self.home_from = None;
                return;
            }
            let left = (apart.unsigned_abs().isqrt() / 1000) as i64;
            self.count_tick(left, settings);
            if self.stuck != Stuck::GiveUp && !sees_home(mesh, self.mover.at, home, level) {
                self.homing = false;
                self.waiting = true;
            }
        } else if !at_home(
            mesh,
            self.mover.at,
            apart,
            // A unit that a pairing has just given a spot goes to it from
            // nearer than it would go back.
            if self.fresh {
                arrive
            } else {
                settings.home_reach
            },
            level,
        ) {
            self.waiting = true;
            if self.quiet >= settings.home_quiet && sees_home(mesh, self.mover.at, home, level) {
                self.homing = true;
                self.fresh = false;
                self.waiting = false;
                // It goes on with the count of its walks to this home, if it
                // has one and has not been pushed further off since. The tick
                // in which it sets out again is one of walking too, so that a
                // walk which is stopped in the next tick counts.
                let left = (apart.unsigned_abs().isqrt() / 1000) as i64;
                let further = i64::from(settings.home_reach);
                match self.home_from {
                    Some(from) if left <= from + further => self.count_tick(left, settings),
                    _ => self.start_count(left),
                }
            }
        } else {
            self.quiet = 0;
            self.fresh = false;
            self.home_from = None;
        }
    }
}

/// Whether the unit at `at` is at home: within `reach` of it, and on its level.
/// `apart` is the square of the distance on the plan from the unit to its home,
/// in micrometres, and `level` the height of the home and the gap, on a mesh
/// with heights. The height under the unit is read only where it is within
/// reach.
fn at_home(
    mesh: &NavMesh,
    at: Location,
    apart: i128,
    reach: Coord,
    level: Option<(Coord, Coord)>,
) -> bool {
    apart <= (i128::from(reach) * 1000).pow(2)
        && level.is_none_or(|(height, gap)| {
            height_of(mesh, at).is_none_or(|own| {
                same_level(
                    own,
                    height,
                    gap,
                    (apart.unsigned_abs().isqrt() / 1000) as i64,
                )
            })
        })
}

/// The height of the ground under a unit at `at`, on a mesh with heights; `None`
/// on a mesh with none, and for a place on no polygon of the mesh. A unit with
/// no height is on the same level as everything.
fn height_of(mesh: &NavMesh, at: Location) -> Option<Coord> {
    (mesh.has_heights() && at.poly.index() < mesh.polygon_count()).then(|| mesh.height_at(at))
}

/// Whether the unit at `at` can walk straight to `home`: on a mesh with
/// heights, to the home's level (its height and the gap), as the sight of a
/// follower that keeps its level does.
fn sees_home(mesh: &NavMesh, at: Location, home: Point, level: Option<(Coord, Coord)>) -> bool {
    match level {
        Some((height, gap)) => mesh.line_of_sight_at(at, home, height, gap),
        None => mesh.line_of_sight(at, home),
    }
    .is_some()
}

/// Whether two units are on different levels: both stand on ground that has
/// heights, and their heights differ by more than `gap` plus their distance on
/// the plan (see [`same_level`]). `apart_squared` is the square of the distance
/// between them, in micrometres. It is worked out as a distance only where the
/// heights differ by more than `gap`, so for two units on one level the test is
/// a subtraction and a comparison, with no square root.
fn other_level(a: Option<Coord>, b: Option<Coord>, gap: Coord, apart_squared: i128) -> bool {
    let (Some(a), Some(b)) = (a, b) else {
        return false;
    };
    !same_level(a, b, gap, 0)
        && !same_level(
            a,
            b,
            gap,
            (apart_squared.unsigned_abs().isqrt() / 1000) as i64,
        )
}

/// A set of units that move together: see [`Crowd::move_group`].
#[derive(Clone, Debug)]
struct Group {
    id: GroupId,
    /// The members, in ascending id order.
    members: Vec<AgentId>,
    /// How many members have not arrived, as of the last tick's count.
    waiting: u32,
}

/// What the other units see of one, at the start of a tick.
#[derive(Clone, Copy, Debug)]
struct Body {
    at: (i64, i64),
    velocity: Velocity,
    radius: Coord,
    weight: u16,
    /// It is on its way, or going home: units at rest near it have to see
    /// where it is going.
    active: bool,
    /// It is going home, so it is not traffic to a unit that waits to go.
    homing: bool,
    /// It is at rest in its place: it has a home, and is within reach of it.
    /// A unit going home goes round it, and does not push it off. A member
    /// that has stopped trying to get home (see `Agent::stopped`) counts as
    /// in its place too.
    settled: bool,
    /// The height of the ground under it, in millimetres, if its mesh has
    /// heights; `None` on a mesh with none, and then it is on the same level as
    /// every unit.
    height: Option<Coord>,
    /// If it is on its way, where its route steers it, as a vector in
    /// micrometres from where it is: what a unit held up by it reads to tell
    /// that it goes the same way. `None` for a unit that is not on its way, and
    /// for every unit when `wait_ticks` is 0.
    wants: Option<(i64, i64)>,
    /// The side it is on.
    side: u16,
    /// For how many ticks it has been at rest, as of this tick: a unit at rest
    /// keeps one of another side in view if that one's count is the greater.
    rested: u32,
    /// It stands firm: it will not move out of any unit's way.
    firm: bool,
    /// It is on its way and has got no nearer its goal for `home_quiet` ticks,
    /// as its follower counts them: it is not traffic to a member that closing
    /// up has yet to send (see [`neighbours_and_quiet`]).
    getting_nowhere: bool,
}

impl Body {
    /// Whether the unit was not on its way at the start of the tick: it has
    /// arrived or stalled, or has no route, or is going home.
    fn at_rest(&self) -> bool {
        !self.active || self.homing
    }
}

/// Points sorted into square cells by counting sort, so that the points near
/// one are found without looking at all of them.
#[derive(Clone, Debug, Default)]
struct Grid {
    origin: (i64, i64),
    side: i64,
    columns: i64,
    rows: i64,
    /// Where each cell's points start in `items`, and one more for the end.
    start: Vec<u32>,
    /// The points, cell by cell, each cell in ascending order.
    items: Vec<u32>,
    /// The cell of each point.
    cell: Vec<u32>,
}

impl Grid {
    /// Sorts `points` into cells at least `side` wide. The cells grow if the
    /// points are spread so thin that there would be many more cells than
    /// points; each cell is then a power of two times as wide.
    fn build(&mut self, points: &[(i64, i64)], side: i64) {
        let first = points.first().copied().unwrap_or((0, 0));
        let (mut low, mut high) = (first, first);
        for &(x, y) in points {
            low = (low.0.min(x), low.1.min(y));
            high = (high.0.max(x), high.1.max(y));
        }
        let cap = (4 * points.len() as i128).max(64);
        let mut side = side.max(1);
        let size = |side: i64| {
            (
                i128::from((high.0 - low.0) / side + 1),
                i128::from((high.1 - low.1) / side + 1),
            )
        };
        while {
            let (columns, rows) = size(side);
            columns * rows > cap
        } {
            side *= 2;
        }
        let (columns, rows) = size(side);
        self.origin = low;
        self.side = side;
        self.columns = columns as i64;
        self.rows = rows as i64;
        let cells = (columns * rows) as usize;
        self.start.clear();
        self.start.resize(cells + 1, 0);
        self.cell.clear();
        for &(x, y) in points {
            let cell = ((y - low.1) / side) * self.columns + (x - low.0) / side;
            self.cell.push(cell as u32);
            self.start[cell as usize + 1] += 1;
        }
        for c in 0..cells {
            self.start[c + 1] += self.start[c];
        }
        self.items.clear();
        self.items.resize(points.len(), 0);
        // Fill each cell from its start, so points stay in ascending order.
        // `start[c]` counts up to the start of the next cell and is put back
        // afterwards.
        for (i, &cell) in self.cell.iter().enumerate() {
            let slot = &mut self.start[cell as usize];
            self.items[*slot as usize] = i as u32;
            *slot += 1;
        }
        for c in (1..=cells).rev() {
            self.start[c] = self.start[c - 1];
        }
        self.start[0] = 0;
    }

    /// Calls `visit` with every point in the nine cells round point `i`'s,
    /// that one included, cell by cell.
    fn around(&self, i: usize, visit: impl FnMut(usize)) {
        let cell = i64::from(self.cell[i]);
        self.block(cell % self.columns, cell / self.columns, visit);
    }

    /// The same round the cell that `at` is in. `at` need not be one of the
    /// points, and its cell need not be one of the grid's: those of the nine
    /// that are, are visited.
    fn around_point(&self, at: (i64, i64), visit: impl FnMut(usize)) {
        let column = (at.0 - self.origin.0).div_euclid(self.side);
        let row = (at.1 - self.origin.1).div_euclid(self.side);
        self.block(column, row, visit);
    }

    /// Calls `visit` with every point in those cells of the grid that the box
    /// from `low` to `high` touches, row by row. The box need not be inside the
    /// grid.
    fn within(&self, low: (i64, i64), high: (i64, i64), mut visit: impl FnMut(usize)) {
        let column = |x: i64| (x - self.origin.0).div_euclid(self.side);
        let row = |y: i64| (y - self.origin.1).div_euclid(self.side);
        let first = column(low.0).max(0);
        let last = column(high.0).min(self.columns - 1);
        if first > last {
            return;
        }
        for y in row(low.1).max(0)..=row(high.1).min(self.rows - 1) {
            // The cells of a row, and so their points, follow one another.
            let start = self.start[(y * self.columns + first) as usize] as usize;
            let end = self.start[(y * self.columns + last) as usize + 1] as usize;
            for &j in &self.items[start..end] {
                visit(j as usize);
            }
        }
    }

    /// Calls `visit` with every point in those cells of the grid that are in
    /// the block of three by three round (`column`, `row`).
    fn block(&self, column: i64, row: i64, mut visit: impl FnMut(usize)) {
        for y in (row - 1).max(0)..=(row + 1).min(self.rows - 1) {
            for x in (column - 1).max(0)..=(column + 1).min(self.columns - 1) {
                let at = (y * self.columns + x) as usize;
                for &j in &self.items[self.start[at] as usize..self.start[at + 1] as usize] {
                    visit(j as usize);
                }
            }
        }
    }
}

/// Working memory, kept between ticks so that a tick allocates nothing once
/// these have grown.
#[derive(Clone, Debug, Default)]
struct Scratch {
    bodies: Vec<Body>,
    points: Vec<(i64, i64)>,
    grid: Grid,
    /// Candidate neighbours of one unit: squared distance and place.
    near: Vec<(i64, u32)>,
    neighbours: Vec<Neighbour>,
    walls: Vec<(Point, Point)>,
    chosen: Vec<Velocity>,
    /// Which units that are not active have an active one within reach.
    disturbed: Vec<bool>,
    /// Which units that wait to go home have their home covered, so that they
    /// do not set out: see [`neighbours_and_quiet`].
    covered: Vec<bool>,
    pushes: Vec<(i64, i64)>,
    /// The greatest radius of the units, in millimetres, as step 6 found it
    /// for the grid that step 7 reads (see [`arrives_beside`]).
    widest: i64,
    /// For a pairing of a group that is closing up (see [`pair_group`]): its
    /// members that are paired, by their places in the list; the spots of one
    /// layer that may be taken; and the cost of each member taking each spot.
    /// Kept so that a later pairing has no need to allocate them.
    paired: Vec<usize>,
    open: Vec<Location>,
    costs: Vec<i64>,
}

/// Makes `list` able to hold `most` items without growing.
fn room<T>(list: &mut Vec<T>, most: usize) {
    if list.capacity() < most {
        list.reserve(most - list.len());
    }
}

impl Scratch {
    /// Gives every list room for `units` units at once, so that the first
    /// tick in which a unit that was at rest sets out (and so needs the grid,
    /// the neighbours and the rest) does not allocate after the others have
    /// stopped doing so. A no-op once they have grown.
    fn reserve(&mut self, units: usize, settings: &CrowdSettings) {
        room(&mut self.bodies, units);
        room(&mut self.points, units);
        room(&mut self.near, units);
        room(&mut self.chosen, units);
        room(&mut self.disturbed, units);
        room(&mut self.covered, units);
        room(&mut self.pushes, units);
        room(&mut self.neighbours, usize::from(settings.max_neighbours));
        room(&mut self.walls, usize::from(settings.max_walls));
        // The grid has at most four cells for each unit, or 64, and one more.
        room(&mut self.grid.start, 4 * units.max(16) + 1);
        room(&mut self.grid.items, units);
        room(&mut self.grid.cell, units);
    }
}

/// Many units on routes, steering round each other.
///
/// Add units, give them routes, and call [`tick`](Crowd::tick) once a tick.
/// See the [module](self) for what a tick does. A crowd is `Clone`, so a
/// snapshot of one carries on exactly as the original would.
#[derive(Clone, Debug)]
pub struct Crowd {
    settings: CrowdSettings,
    /// In ascending id order.
    agents: Vec<Agent>,
    /// In ascending id order.
    groups: Vec<Group>,
    /// The groups that are done and that the crowd is closing up, in the order
    /// in which they were done.
    closing: Vec<Closing>,
    next_id: u32,
    next_group: u32,
    ticks: u64,
    scratch: Scratch,
}

impl Crowd {
    /// An empty crowd.
    pub fn new(settings: CrowdSettings) -> Self {
        Self {
            settings,
            agents: Vec::new(),
            groups: Vec::new(),
            closing: Vec::new(),
            next_id: 0,
            next_group: 0,
            ticks: 0,
            scratch: Scratch::default(),
        }
    }

    /// Adds a unit standing at `at`, facing `heading`, with no route. Ids go
    /// 0, 1, 2 and so on and are never reused. Where it stands is its
    /// [home](Crowd::home).
    pub fn add(&mut self, spec: AgentSpec, at: Location, heading: Angle) -> AgentId {
        let id = AgentId(self.next_id);
        self.next_id = self
            .next_id
            .checked_add(1)
            .expect("a crowd cannot hold more than 2^32 units over its life");
        self.agents.push(Agent {
            id,
            spec,
            mover: Mover::new(at, heading),
            follow: None,
            walls: Vec::new(),
            walls_at: at.point,
            walls_valid: false,
            waited: 0,
            spin: Spin::new(heading),
            held: false,
            group: None,
            spot: None,
            cap: u32::MAX,
            home: Some(at.point),
            home_ground: HomeGround::Of(at.poly),
            waiting: false,
            homing: false,
            quiet: 0,
            home_from: None,
            home_best: 0,
            home_idle: 0,
            band: None,
            swaps: 0,
            swapped: false,
            stopped: false,
            stuck: Stuck::No,
            side: 0,
            firm: false,
            rested: 0,
            tries: 0,
            queued: false,
            closing: None,
            fresh: false,
        });
        id
    }

    fn slot(&self, id: AgentId) -> Option<usize> {
        self.agents.binary_search_by_key(&id, |a| a.id).ok()
    }

    /// Takes a unit out of the crowd. Returns whether it was there.
    pub fn remove(&mut self, id: AgentId) -> bool {
        match self.slot(id) {
            Some(slot) => {
                self.leave(slot);
                self.agents.remove(slot);
                true
            }
            None => false,
        }
    }

    /// Gives a unit a route, in place of any it had. Its sight checks are
    /// staggered by its id, as [`Follow::with_stagger`] does. A unit in a
    /// group leaves it, and its band: see [`move_group`](Crowd::move_group). The unit has no
    /// [home](Crowd::home) until it arrives. Returns whether the unit is in the
    /// crowd.
    pub fn set_route(&mut self, id: AgentId, route: Follow) -> bool {
        let Some(slot) = self.slot(id) else {
            return false;
        };
        self.leave(slot);
        self.agents[slot].follow = Some(route.with_stagger(id.0));
        self.agents[slot].home = None;
        self.agents[slot].band = None;
        self.agents[slot].tries = 0;
        self.agents[slot].queued = false;
        self.agents[slot].quit_closing();
        true
    }

    /// Drops a unit's route. It brakes to a halt, and from then on is at
    /// rest: it gives way to others of its [side](crate::crowd#sides) that
    /// come near it, in proportion to its weight (unless it [stands
    /// firm](crate::crowd#standing-firm)), and has no [home](Crowd::home) to
    /// go back to. A unit in a group leaves it, and its band: see
    /// [`move_group`](Crowd::move_group). Returns whether the unit is in the
    /// crowd.
    pub fn stop(&mut self, id: AgentId) -> bool {
        let Some(slot) = self.slot(id) else {
            return false;
        };
        self.leave(slot);
        self.agents[slot].follow = None;
        self.agents[slot].home = None;
        self.agents[slot].band = None;
        self.agents[slot].queued = false;
        self.agents[slot].quit_closing();
        true
    }

    /// Tells a unit to stand firm, as a unit that fires, builds or is rooted
    /// does, or releases it: see [Standing
    /// firm](crate::crowd#standing-firm). Returns whether the unit is in the
    /// crowd.
    ///
    /// The unit stands firm while it is not on a route that is still
    /// [`Moving`](Status::Moving): when it has arrived, been
    /// [`stop`](Crowd::stop)ped or never been sent, and also when it has
    /// reported [`Stalled`](Event::Stalled) or
    /// [`NeedsRoute`](Event::NeedsRoute). Then it makes room for nobody, takes
    /// none of a push from another unit and does not walk home (of two units
    /// that [stand to](crate::crowd#sides) each other, such as two firm ones,
    /// the one longer at rest takes none). Others go round it, and none sets
    /// out for a home that it is on. It keeps its [home](Crowd::home), and
    /// goes back to it, as any unit does, once it is released.
    ///
    /// It can be set at any time, and stays set until it is cleared:
    /// [`set_route`](Crowd::set_route), [`stop`](Crowd::stop),
    /// [`place`](Crowd::place) and a group leave it as it is. It has no effect
    /// while the unit is on a route that is still moving, so the unit walks as
    /// it would, and stands firm when it has come to rest.
    ///
    /// It does not stop a unit where it is: one that still has speed brakes to
    /// a halt as any unit does. It is not a wall: units that are pressed
    /// against it by others behind them can overlap it. Routes know nothing of
    /// it, so a game that wants routes to go round a unit that stands firm
    /// lays an [`Avoid`](crate::ObstacleKind::Avoid) area under it.
    ///
    /// A member of a group that the crowd is [closing
    /// up](crate::crowd#closing-up) that is told to stand firm leaves the
    /// closing up, and releasing it does not bring it back.
    pub fn set_firm(&mut self, id: AgentId, firm: bool) -> bool {
        let Some(slot) = self.slot(id) else {
            return false;
        };
        self.agents[slot].firm = firm;
        if firm {
            self.agents[slot].quit_closing();
        }
        true
    }

    /// Whether a unit was told to stand firm, with
    /// [`set_firm`](Crowd::set_firm), and has not been released since. It is
    /// what the game set, not whether it is in effect: a unit on its way that
    /// was told to stand firm does not stand yet. `false` for a unit that is
    /// not in the crowd.
    pub fn is_firm(&self, id: AgentId) -> bool {
        self.slot(id).is_some_and(|slot| self.agents[slot].firm)
    }

    /// Puts a unit on a side, as a game does with the units of each of its
    /// players, giving allied players the same number: see
    /// [Sides](crate::crowd#sides). Every unit is on side 0 when it is added.
    /// Returns whether the unit is in the crowd.
    ///
    /// Two units are of one side when their numbers are equal, and the numbers
    /// mean nothing else. A unit at rest, neither on a route that is still
    /// [`Moving`](Status::Moving) nor walking home, makes room for units of
    /// its own side only: a unit of another side that is on its way has to go
    /// round it, and does not push it, and one of another side that waits to go
    /// home does not set out while this unit is on its home and stays there
    /// (see [Going home](crate::crowd#going-home)). Of two units of two sides
    /// at rest, the one that has been at rest longer holds its place against
    /// the other. On their way, units of two sides avoid and push each other by
    /// weight, as units of one side do.
    ///
    /// It can be set at any time, and stays set until it is set again. With
    /// every unit on one side, whatever its number, a crowd runs as it does
    /// with none set.
    pub fn set_side(&mut self, id: AgentId, side: u16) -> bool {
        let Some(slot) = self.slot(id) else {
            return false;
        };
        self.agents[slot].side = side;
        true
    }

    /// The side a unit is on: what was last given to
    /// [`set_side`](Crowd::set_side), and 0 if nothing was. `None` for a unit
    /// that is not in the crowd.
    pub fn side(&self, id: AgentId) -> Option<u16> {
        self.slot(id).map(|slot| self.agents[slot].side)
    }

    /// Gives a unit new limits, as a game does with a unit that it slows or
    /// speeds up while it lives. From the next [`tick`](Crowd::tick) the unit
    /// moves by them. Returns whether the unit has them: `false`, and nothing
    /// changes, if it is not in the crowd, or if `limits.radius` is not the
    /// radius that it was added with. A radius belongs to the unit's layer,
    /// whose mesh is cut for it, and to the spots that a group was given, so a
    /// game that changes it [`remove`](Crowd::remove)s the unit and adds it
    /// again.
    ///
    /// Nothing else about the unit changes: it keeps its route, its group, its
    /// spot, its [home](Crowd::home), its [side](Crowd::set_side), whether it
    /// stands [firm](Crowd::set_firm), and the ticks it has counted. Giving it
    /// the limits it has changes nothing at all.
    ///
    /// The unit keeps the speed it has. From there it gains speed by the new
    /// `accel` and loses it by the new `brake`, so a unit that is slowed
    /// brakes to its new speed and does not jump to it. One with a `brake` of
    /// 0 does not slow at all.
    ///
    /// A group goes at the speed of its slowest member (see
    /// [`move_group`](Crowd::move_group)), and new limits for a member count
    /// at once: a member that is slowed below the others slows them all, and
    /// when the slowest is made faster the group goes at the speed of the
    /// member that is slowest then.
    pub fn set_limits(&mut self, id: AgentId, limits: Kinematics) -> bool {
        let Some(slot) = self.slot(id) else {
            return false;
        };
        let agent = &mut self.agents[slot];
        if limits.radius != agent.spec.limits.radius {
            return false;
        }
        // The limits it has: there is nothing to do, and no group to read.
        if limits == agent.spec.limits {
            return true;
        }
        agent.spec.limits = limits;
        if let Some(group) = agent.group {
            let at = self
                .groups
                .binary_search_by_key(&group, |g| g.id)
                .expect("a unit's group is in the crowd");
            limit(&mut self.agents, &self.groups[at].members);
        }
        true
    }

    /// Whether a place is taken: whether a unit that [stands
    /// to](crate::crowd#sides) a unit of `side` would overlap a unit of
    /// `radius` put at `place`, which is a place on `meshes[layer]`. A unit
    /// stands to a unit of `side` if it [stands
    /// firm](crate::crowd#standing-firm), or if it is at rest, neither on a
    /// route that is still [`Moving`](Status::Moving) nor [going
    /// home](crate::crowd#going-home), and of another side. It would overlap
    /// the unit put there if its centre is strictly nearer to the place than
    /// the two radii together, and it is not on [another
    /// level](crate::crowd#levels) than the place, by `follow.level_gap`.
    ///
    /// A unit that waits to go home is at rest, and counts where it stands. A
    /// unit that stands firm counts whatever its side, also a member of the
    /// group that the game is about to send. `meshes` are those of
    /// [`tick`](Crowd::tick). The call changes nothing and allocates nothing.
    /// It looks at every unit of the crowd, so its cost goes up with their
    /// number.
    ///
    /// With [`spots_round_where`](NavMesh::spots_round_where), or
    /// [`spots_round_at_where`](NavMesh::spots_round_at_where), it gives a
    /// group spots that keep off units that stand:
    ///
    /// ```
    /// use vignav::geom::dist;
    /// use vignav::{AgentSpec, Angle, Crowd, CrowdSettings, Kinematics, NavMesh, Point};
    ///
    /// // Open ground 30 m square, with a unit of side 1 at rest in the middle.
    /// let corners = [
    ///     Point::new(0, 0),
    ///     Point::new(30_000, 0),
    ///     Point::new(30_000, 30_000),
    ///     Point::new(0, 30_000),
    /// ];
    /// let mesh = NavMesh::from_polygons(&corners, &[[0, 1, 2, 3]])?;
    /// let limits = Kinematics::per_second(500, 5_000, 5_000, 10_000, 6_000, 20);
    /// let unit = AgentSpec { layer: 0, limits, weight: 1 };
    /// let mut crowd = Crowd::new(CrowdSettings::default());
    /// let middle = Point::new(15_000, 15_000);
    /// let there = mesh.nearest(middle, 0).ok_or("off the mesh")?;
    /// let other = crowd.add(unit, there, Angle::ZERO);
    /// crowd.set_side(other, 1);
    ///
    /// // Six spots round it for a group of side 0 that comes from the west.
    /// let from = mesh.nearest(Point::new(2_000, 15_000), 0).ok_or("off the mesh")?;
    /// let spots = mesh.spots_round_where(from, middle, 6, 1_200, |place| {
    ///     !crowd.taken(&[&mesh], 0, place, limits.radius, 0)
    /// });
    /// assert_eq!(spots.len(), 6);
    /// // None is under the unit, where the first spot would otherwise be.
    /// assert!(spots.iter().all(|spot| dist(spot.point, middle) >= 1_000));
    /// assert_eq!(mesh.spots_round(from, middle, 6, 1_200)[0].point, middle);
    /// # Ok::<(), Box<dyn std::error::Error>>(())
    /// ```
    ///
    /// # Panics
    ///
    /// If `layer`, or the layer of a unit that stands near enough to overlap,
    /// is not in `meshes`.
    pub fn taken(
        &self,
        meshes: &[&NavMesh],
        layer: u16,
        place: Location,
        radius: Coord,
        side: u16,
    ) -> bool {
        let mesh_of = |layer: u16| -> &NavMesh {
            let Some(mesh) = meshes.get(usize::from(layer)) else {
                panic!(
                    "taken needs the mesh of layer {layer}, but was given {} meshes",
                    meshes.len()
                );
            };
            mesh
        };
        let level = height_of(mesh_of(layer), place);
        let gap = self.settings.follow.level_gap;
        self.agents.iter().any(|unit| {
            unit.stands_to_side(side)
                && unit.is_on(place.point, level, radius, gap, |unit| {
                    height_of(mesh_of(unit.spec.layer), unit.mover.at)
                })
        })
    }

    /// Puts a unit somewhere else: the game moved it by its own rules. See
    /// [`Mover::place`]. The route is kept, and reports
    /// [`NeedsRoute`](Event::NeedsRoute) if the unit is further than
    /// [`FollowSettings::lost_reach`] from it and cannot see where it was
    /// going, or if it is nearer and cannot see where it was going and
    /// straight walks show that the route is cut (see [`Follow::update`]). The
    /// place is the unit's [home](Crowd::home), until a route that it is on
    /// arrives. The unit is new to the place: its count of ticks at rest
    /// starts again, so that of two units that [stand
    /// to](crate::crowd#sides) each other the one that was there holds.
    /// Returns whether the unit is in the crowd.
    pub fn place(&mut self, id: AgentId, at: Location) -> bool {
        let Some(slot) = self.slot(id) else {
            return false;
        };
        let agent = &mut self.agents[slot];
        agent.mover.place(at);
        agent.walls_valid = false;
        agent.home = Some(at.point);
        agent.home_ground = HomeGround::Of(at.poly);
        agent.home_from = None;
        agent.swaps = 0;
        agent.stopped = false;
        agent.rested = 0;
        agent.quit_closing();
        true
    }

    /// Says that obstacles were laid or lifted on any mesh: every unit
    /// fetches its walls again on the next tick.
    ///
    /// Call it after any such edit, obstacles of every kind, cost areas
    /// included. A cost area takes no ground away and makes no wall, but it
    /// cuts the polygons it lies on into pieces, and the walls of a unit are
    /// the edges of pieces: a wall that runs beside a cost area is reported in
    /// stretches that end at its border, and a list that was fetched before
    /// the area was laid is the same wall in other stretches. The crowd keeps
    /// nothing else that depends on how the ground is cut: a unit's place, its
    /// home and its spot are polygon ids and points, and a [`Follow`] keeps
    /// points and indices into its own route. So a crowd that is not told is
    /// not wrong, but it keeps walls that a fresh fetch would not give, and
    /// takes them from the nearest `max_walls` of the stretches it has.
    pub fn obstacles_changed(&mut self) {
        for agent in &mut self.agents {
            agent.walls_valid = false;
        }
    }

    /// Moves units as one group: one route for all of them, at the speed of
    /// the slowest, each ending on a spot of its own. Returns the id of the
    /// group, or `None`, changing nothing, if `members` is empty, names a unit
    /// twice or a unit that is not in the crowd, or if `spots` is not as long
    /// as `members`. Group ids go 0, 1, 2 and so on and are never reused.
    ///
    /// `route` is one route for the whole group, from near the members to the
    /// goal, as [`find_path`](NavMesh::find_path) gives from one of them.
    /// `spots[k]` is the spot of `members[k]`: the caller finds them with
    /// [`spots_round`](NavMesh::spots_round) and says who takes which with
    /// [`assign`](crate::assign). `meshes[spec.layer]` is the ground each
    /// member walks on, as for [`tick`](Crowd::tick), and is used to see
    /// whether a member can see the route. The mesh is needed here, and not
    /// only at each tick, because a member is given its own route now.
    ///
    /// Each member gets a [`Follow`] through its own place, then the points of
    /// `route` after the first, with the last of them, the goal, followed by
    /// its own spot. A route skips corners that are in sight, goal included,
    /// so a member heads for its spot as soon as it can see it, and the members
    /// fan out to their spots instead of all passing through the goal. Sight
    /// here never steps onto ground that costs more than the ground it steps
    /// from (see [`Follow::update`]), so a member on ordinary ground does not
    /// cut across a cost area, and one inside a cost area sees all of it and
    /// out onto cheaper ground. A member that cannot see the route's second
    /// point from where it stands (for a route of one point, the point itself)
    /// first walks to the route's start, by
    /// [`find_path_between`](NavMesh::find_path_between); if there is no way to
    /// the start, it heads for the second point as it is, and its route reports
    /// what is wrong. A member that can see the second point, but only by a
    /// walk that steps up onto ground that costs more than the ground it steps
    /// from, is not sent to the start: it gets its own route to the second
    /// point by [`find_path_between`](NavMesh::find_path_between), which goes
    /// round that ground where that is cheaper, and then follows the rest of
    /// the route; if there is no route, it heads for the second point as it
    /// is. Any route a member had is replaced.
    ///
    /// On a mesh with heights, a `route` that has heights (see
    /// [`Path::heights`]) gives a member that keeps its level (see
    /// [Levels](crate::crowd#levels)): the member's own place is at the height
    /// of the ground it stands on, the points of the route at the route's
    /// heights, and its spot at the height of the ground of the spot's polygon,
    /// and the member sees, passes and arrives at each only on that point's
    /// level ([`Follow::through_at`]). The two sights above go to the level of
    /// the point they look at. So a member does not arrive on the ground under
    /// its spot, or on the deck over it; one that cannot get to its spot's level
    /// does not arrive, and reports [`Stalled`](Event::Stalled) or
    /// [`NeedsRoute`](Event::NeedsRoute) as any member does. A route with no
    /// heights, or a mesh with none, gives a member that goes by the plan, as
    /// it did.
    ///
    /// The members move at the same speed: none goes faster than the slowest
    /// member's `top_speed`, in its steering ([`Follow::want`] and
    /// [`avoid::choose`]) and in its step ([`Mover::step`]). Its acceleration,
    /// braking and turn stay its own, so a member that was going faster slows
    /// down at its own rate. When a member leaves the group, the rest take the
    /// speed of the slowest of those left.
    ///
    /// Members steer round each other as they steer round any unit. A member
    /// that has arrived holds its spot against a mate that has not in
    /// separation (the one still walking, or going back to its spot, takes the
    /// whole push), but in avoidance it gives way like any unit at rest
    /// (unless it [stands firm](crate::crowd#standing-firm)), so that when the
    /// group has arrived its members can be a few metres from
    /// their spots. A member's spot is its [home](Crowd::home) once it has
    /// arrived, and a member that is more than `home_reach` from it, and does
    /// not stand firm, goes back
    /// when it is quiet, with its status still [`Arrived`](Status::Arrived)
    /// and no event, also after the group is dissolved; see [Going
    /// home](crate::crowd#going-home) in the module docs for what that gets
    /// and what it does not, and for when a member of a group that is not done
    /// stops trying. A member keeps the group as its *band* until it
    /// is given a route, stopped, or sent with another group, also after the
    /// group is dissolved, and when the group is gone a member that cannot
    /// get back to its spot, which a mate has closed in, may swap homes with
    /// a mate of its band that walks on its layer, so it may end on another
    /// member's spot, of its own layer. With
    /// [`close_up_every`](CrowdSettings::close_up_every) above 0 the crowd
    /// pairs the members with the spots again once the group is done, and they
    /// swap no homes while it does (see [Closing
    /// up](crate::crowd#closing-up)).
    ///
    /// With [`spot_swap_after`](CrowdSettings::spot_swap_after) above 0 (it is
    /// 0, and off, by default), a member that is on its way and has got no
    /// nearer its spot for that many ticks swaps spots with a mate that has
    /// arrived, if there is a mate that it should swap with: of its own group
    /// and layer, and such that the two are nearer to their spots together
    /// afterwards. It gets a route to the mate's spot, the mate gets its spot
    /// and goes there, no event is said for either, and [`Crowd::spot`] gives
    /// the new spots. See [Swapping spots](crate::crowd#groups) in the module
    /// docs. Where it is 0, a member keeps the spot it was given for as long as
    /// the group walks.
    ///
    /// A member leaves its group, and so this one, when it is given its own
    /// route ([`set_route`](Crowd::set_route)), is [`stop`](Crowd::stop)ped, is
    /// [`remove`](Crowd::remove)d, or is put in another group. A member that
    /// has arrived stays in the group, and is still in it until every member
    /// has arrived; then the crowd says [`Event::GroupArrived`] and the group
    /// is dissolved. A group that is left with no members is dissolved without
    /// the event. A member that reports [`Event::Stalled`] or
    /// [`Event::NeedsRoute`] stays in the group, which is then not done: the
    /// game can give the group a new route with another call of this method,
    /// for the same members, with a new route and new spots, or give that
    /// member a route to its [`spot`](Crowd::spot) with
    /// [`set_member_route`](Crowd::set_member_route), which keeps it in the
    /// group.
    ///
    /// The one route is for members that all walk on the same ground. A route
    /// is found on one mesh, and a mesh is one class of unit's ground: a thing
    /// that blocks small units and not large ones is laid on the small mesh
    /// only, and large units need gaps that small ones do not. A group of more
    /// than one class (members whose `layer` differs) would follow a route
    /// that is wrong for all but one class, so send it with
    /// [`move_group_by_layer`](Crowd::move_group_by_layer), which takes a
    /// route for each layer and makes the same group.
    ///
    /// # Panics
    ///
    /// If a member's layer is not in `meshes`.
    pub fn move_group(
        &mut self,
        meshes: &[&NavMesh],
        members: &[AgentId],
        route: Path,
        spots: &[Location],
    ) -> Option<GroupId> {
        self.send_group("move_group", meshes, members, spots, |_| Some(&route))
    }

    /// Moves units as one group, with a route for each layer: for a group of
    /// more than one class of unit, each class on its own mesh. Everything
    /// that [`move_group`](Crowd::move_group) says of a group holds here: it is
    /// one group, with one [`GroupId`], one band, the speed of the slowest
    /// member of all the classes, and one [`Event::GroupArrived`], which comes
    /// once every member of every class has arrived.
    ///
    /// So a member that has arrived holds its spot against a mate of any
    /// class that has not (see [`move_group`](Crowd::move_group)): a light
    /// member in its spot is not pushed off it by a heavier mate that is still
    /// walking, where a unit of its own side from another group, or from none,
    /// pushes it by weight. A member swaps homes only with a mate of its own layer, once the
    /// group is gone, and swaps spots (see
    /// [`spot_swap_after`](CrowdSettings::spot_swap_after)) only with a mate of
    /// its own layer, while the group walks, because a home and a spot are
    /// points and a point of one layer's ground need not be ground of
    /// another's: every member has a spot of its own layer all the time.
    ///
    /// `routes` says, for a layer, the route of the members that walk on it:
    /// `(layer, route)`, each found on `meshes[layer]` as
    /// [`find_path`](NavMesh::find_path) gives from one of those members.
    /// `spots[k]` is the spot of `members[k]`, and is a place on that member's
    /// own mesh. A member follows the route of its own layer exactly as a
    /// member follows `route` in [`move_group`](Crowd::move_group): through
    /// its own place, then the points of its layer's route after the first,
    /// then its own spot, and a member that cannot see the route's second
    /// point first walks to the route's start, over its own mesh. Nothing of
    /// another layer's route is used for it.
    ///
    /// Returns the id of the group, or `None`, changing nothing, in every case
    /// where [`move_group`](Crowd::move_group) does (`members` is empty, names
    /// a unit twice or a unit that is not in the crowd, or `spots` is not as
    /// long as `members`), and also if a member's layer has no route in
    /// `routes`, or `routes` names a layer twice, whether or not a member
    /// walks on it. A layer in `routes` that no member walks on is not an
    /// error: its route is not used.
    ///
    /// To make the spots of a group of two classes, find them on the mesh of
    /// the widest class with [`spots_round`](NavMesh::spots_round), share them
    /// out with [`assign`](crate::assign), and move the spot of each member of
    /// a narrower class onto its own mesh with
    /// [`nearest`](NavMesh::nearest). The widest class has the least ground,
    /// so its spots are, as a rule, on the ground of the narrower ones; where
    /// a thing blocks the narrower class only, the spot moves off it.
    ///
    /// # Panics
    ///
    /// If a member's layer is not in `meshes`. A call that returns `None` for
    /// any of the reasons above does so first: it panics only if it would
    /// otherwise have made the group.
    pub fn move_group_by_layer(
        &mut self,
        meshes: &[&NavMesh],
        members: &[AgentId],
        routes: &[(u16, Path)],
        spots: &[Location],
    ) -> Option<GroupId> {
        for (k, (layer, _)) in routes.iter().enumerate() {
            if routes[..k].iter().any(|(earlier, _)| earlier == layer) {
                return None;
            }
        }
        self.send_group("move_group_by_layer", meshes, members, spots, |layer| {
            routes
                .iter()
                .find(|(named, _)| *named == layer)
                .map(|(_, route)| route)
        })
    }

    /// Makes the group of [`move_group`](Crowd::move_group) and
    /// [`move_group_by_layer`](Crowd::move_group_by_layer), which differ only
    /// in the route a member follows: `route_for(layer)` is the route of the
    /// members that walk on `layer`, or `None` if there is none, which refuses
    /// the group. `call` names the method for the message of a panic.
    fn send_group<'r>(
        &mut self,
        call: &str,
        meshes: &[&NavMesh],
        members: &[AgentId],
        spots: &[Location],
        route_for: impl Fn(u16) -> Option<&'r Path>,
    ) -> Option<GroupId> {
        if members.is_empty() || spots.len() != members.len() {
            return None;
        }
        // Where each member is, and where it is to go.
        let mut chosen: Vec<(usize, Location)> = Vec::with_capacity(members.len());
        for (&id, &spot) in members.iter().zip(spots) {
            chosen.push((self.slot(id)?, spot));
        }
        // The places of the members, in ascending order, which is also the
        // order of their ids.
        let mut slots: Vec<usize> = chosen.iter().map(|&(slot, _)| slot).collect();
        slots.sort_unstable();
        if slots.windows(2).any(|pair| pair[0] == pair[1]) {
            return None;
        }
        // A member whose layer has no route refuses the group.
        if slots
            .iter()
            .any(|&slot| route_for(self.agents[slot].spec.layer).is_none())
        {
            return None;
        }
        for &slot in &slots {
            let agent = &self.agents[slot];
            assert!(
                usize::from(agent.spec.layer) < meshes.len(),
                "unit {} walks on layer {}, but {call} was given {} meshes",
                agent.id.0,
                agent.spec.layer,
                meshes.len()
            );
        }

        for &slot in &slots {
            self.leave(slot);
        }
        let id = GroupId(self.next_group);
        self.next_group = self
            .next_group
            .checked_add(1)
            .expect("a crowd cannot make more than 2^32 groups over its life");
        let gap = self.settings.follow.level_gap;
        for &(slot, spot) in &chosen {
            let agent = &mut self.agents[slot];
            let mesh = meshes[usize::from(agent.spec.layer)];
            let route = route_for(agent.spec.layer).expect("a route for the layer, checked above");
            let route = member_route(mesh, agent.mover.at, route, spot, gap);
            agent.follow = Some(route.with_stagger(agent.id.0));
            agent.home = None;
            agent.stopped = false;
            agent.group = Some(id);
            agent.band = Some(id);
            agent.spot = Some(spot);
            agent.tries = 0;
            agent.queued = false;
            agent.quit_closing();
        }
        let members: Vec<AgentId> = slots.iter().map(|&slot| self.agents[slot].id).collect();
        limit(&mut self.agents, &members);
        self.groups.push(Group {
            id,
            members,
            waiting: 0,
        });
        Some(id)
    }

    /// The group a unit is in, if it is in the crowd and in a group.
    pub fn group_of(&self, id: AgentId) -> Option<GroupId> {
        self.slot(id).and_then(|slot| self.agents[slot].group)
    }

    /// The spot a unit was given when it was sent with its group, if it is in
    /// one. A game that wants a new route for one member, because it stalled
    /// or lost its way, plans one from where the member is ([`AgentView::at`])
    /// to this spot with [`find_path_between`](NavMesh::find_path_between) and
    /// gives it with [`set_member_route`](Crowd::set_member_route). It is the
    /// spot that was given, unless
    /// [`spot_swap_after`](CrowdSettings::spot_swap_after) is above 0: then a
    /// member that is on its way, and one that has arrived, can swap spots
    /// (see [Swapping spots](crate::crowd#groups)), and this is the spot it has
    /// now, the one its route ends at. So a game reads it when it needs it,
    /// and does not keep it. Members swap homes (see [Going
    /// home](crate::crowd#going-home)) only when their group has arrived and
    /// is gone, and then this is `None`. So it is while the crowd [closes the
    /// group up](crate::crowd#closing-up): the group is gone, and the spot a
    /// member is paired with is its [`home`](Crowd::home).
    pub fn spot(&self, id: AgentId) -> Option<Location> {
        let agent = &self.agents[self.slot(id)?];
        agent.group.and(agent.spot)
    }

    /// Gives a member of a group a new route, which should end at its
    /// [`spot`](Crowd::spot), in place of the one it has. Unlike
    /// [`set_route`](Crowd::set_route) the unit stays in its group, so it
    /// keeps the group's speed, and the group is not done until it has
    /// arrived. The unit has no [home](Crowd::home) until it arrives, and then
    /// its spot is. Returns whether the unit is in the crowd and in a group; if
    /// not, nothing is changed.
    pub fn set_member_route(&mut self, id: AgentId, route: Path) -> bool {
        let Some(slot) = self.slot(id) else {
            return false;
        };
        let agent = &mut self.agents[slot];
        if agent.group.is_none() {
            return false;
        }
        agent.follow = Some(Follow::new(route).with_stagger(id.0));
        agent.home = None;
        agent.stopped = false;
        agent.tries = 0;
        agent.queued = false;
        true
    }

    /// Where a unit goes back to if it is pushed off: the place it was added
    /// at or [`place`](Crowd::place)d at, or the end of the last route that
    /// it arrived at (its goal, or its spot for a member of a group), or the
    /// place it gave up trying to get back to; for a unit of a band, also the
    /// home of a mate that it swapped with (see [Going
    /// home](crate::crowd#going-home)), so after a group has arrived a
    /// member's home can be another member's spot; for a member of a group
    /// that the crowd [closes up](crate::crowd#closing-up), the spot it was
    /// paired with last, or, if there was none that it might take, the place
    /// where it stood then. `None` for a unit that has been given a route,
    /// [`stop`](Crowd::stop)ped, or reported [`Event::Stalled`] or
    /// [`Event::NeedsRoute`] since, or is not in the crowd. See
    /// [`CrowdSettings::home_reach`].
    ///
    /// A unit that [stands firm](crate::crowd#standing-firm) keeps its home,
    /// and does not go back to it until it is released. A unit whose home is
    /// covered, by a unit that stands to it and stays there, keeps it too, and
    /// waits, and so does a member of a group that has stopped trying to get
    /// back (see [Going home](crate::crowd#going-home)).
    ///
    /// It is a point. On a mesh with heights the unit's home is also on a level,
    /// the ground it was set on, and a unit is at home only there (see
    /// [Levels](crate::crowd#levels)); the point does not say which.
    pub fn home(&self, id: AgentId) -> Option<Point> {
        self.agents[self.slot(id)?].home
    }

    /// The members of a group, in ascending id order, if there is such a
    /// group: it has not arrived, or been disbanded, or lost all its members.
    pub fn members(&self, group: GroupId) -> Option<&[AgentId]> {
        let at = self.groups.binary_search_by_key(&group, |g| g.id).ok()?;
        Some(&self.groups[at].members)
    }

    /// Dissolves a group. Its members keep their routes, and their speeds are
    /// their own again. There is no [`Event::GroupArrived`] for it. Returns
    /// whether there was such a group.
    pub fn disband(&mut self, group: GroupId) -> bool {
        let Ok(at) = self.groups.binary_search_by_key(&group, |g| g.id) else {
            return false;
        };
        let group = self.groups.remove(at);
        for id in group.members {
            if let Some(slot) = self.slot(id) {
                let agent = &mut self.agents[slot];
                agent.group = None;
                agent.cap = u32::MAX;
            }
        }
        true
    }

    /// Takes the unit in `slot` out of its group, if it is in one. The group
    /// ends if it has no member left, and the members that are left take the
    /// top speed of the slowest of them.
    fn leave(&mut self, slot: usize) {
        let Self { agents, groups, .. } = self;
        let agent = &mut agents[slot];
        let Some(group) = agent.group.take() else {
            return;
        };
        agent.cap = u32::MAX;
        let id = agent.id;
        let at = groups
            .binary_search_by_key(&group, |g| g.id)
            .expect("a unit's group is in the crowd");
        let members = &mut groups[at].members;
        if let Ok(k) = members.binary_search(&id) {
            members.remove(k);
        }
        if members.is_empty() {
            groups.remove(at);
        } else {
            limit(agents, &groups[at].members);
        }
    }

    /// What a unit is doing, if it is in the crowd.
    pub fn agent(&self, id: AgentId) -> Option<AgentView> {
        self.slot(id).map(|slot| self.agents[slot].view())
    }

    /// Every unit, in ascending id order.
    pub fn agents(&self) -> impl Iterator<Item = (AgentId, AgentView)> + '_ {
        self.agents.iter().map(|agent| (agent.id, agent.view()))
    }

    /// How many units there are.
    pub fn len(&self) -> usize {
        self.agents.len()
    }

    /// Whether there are no units.
    pub fn is_empty(&self) -> bool {
        self.agents.is_empty()
    }

    /// How many ticks have been run.
    pub fn tick_count(&self) -> u64 {
        self.ticks
    }

    /// One tick: units choose their velocities and move, units that overlap
    /// are pushed apart, and each route looks at where its unit got to. See
    /// the [module](self) for the order and for who gives way to whom. `events` is cleared and then holds what
    /// happened, in ascending id order.
    ///
    /// `meshes[spec.layer]` is the ground each unit walks on, and must have
    /// the same obstacles laid from one tick to the next unless
    /// [`obstacles_changed`](Crowd::obstacles_changed) says otherwise.
    ///
    /// # Panics
    ///
    /// If a unit's layer is not in `meshes`.
    pub fn tick(&mut self, meshes: &[&NavMesh], events: &mut Vec<Event>) {
        events.clear();
        for agent in &self.agents {
            assert!(
                usize::from(agent.spec.layer) < meshes.len(),
                "unit {} walks on layer {}, but the tick was given {} meshes",
                agent.id.0,
                agent.spec.layer,
                meshes.len()
            );
        }
        let Self {
            settings,
            agents,
            groups,
            closing,
            ticks,
            scratch,
            ..
        } = self;

        scratch.reserve(agents.len(), settings);
        snapshot(settings, agents, scratch, meshes);
        neighbours_and_quiet(settings, agents, scratch);
        choose_velocities(settings, agents, scratch, meshes, *ticks);

        // Step.
        for (agent, &want) in agents.iter_mut().zip(&scratch.chosen) {
            let mesh = meshes[usize::from(agent.spec.layer)];
            agent.mover.step(mesh, &agent.limits(), want);
        }

        separate(settings, agents, scratch, meshes);
        update_routes(settings, agents, scratch, meshes, *ticks, events);
        finish_groups(settings, agents, groups, closing, *ticks, events);
        close_up(settings, agents, meshes, scratch, closing, *ticks);
        *ticks += 1;
    }
}

impl Agent {
    fn view(&self) -> AgentView {
        AgentView {
            at: self.mover.at,
            velocity: self.mover.velocity,
            heading: self.mover.heading,
            speed: self.mover.speed,
            status: self.follow.as_ref().map(Follow::status),
            next_corner: self.follow.as_ref().and_then(Follow::next_corner),
            group: self.group,
        }
    }
}

/// Squared distance, in square micrometres, from a unit's exact place to a
/// point.
fn apart_from(at: (i64, i64), point: Point) -> i128 {
    let dx = i128::from(at.0) - i128::from(point.x) * 1000;
    let dy = i128::from(at.1) - i128::from(point.y) * 1000;
    dx * dx + dy * dy
}

/// Step 1, after every unit has decided: the units that are going home and
/// getting nowhere ask to swap homes with a mate of their band. This is the
/// one step in which the order of the units counts: they are taken in
/// ascending id order, and one that swapped is taken by no other that tick.
///
/// One that has run out of patience and swaps with no mate gives up: it takes
/// the place it is at for its home. A member of a group that is not done keeps
/// its home. If a mate of its group is on its way it rests and tries again;
/// otherwise it stops trying (see `Agent::stopped`).
fn swap_homes(settings: &CrowdSettings, agents: &mut [Agent]) {
    for i in 0..agents.len() {
        if agents[i].stuck == Stuck::No {
            continue;
        }
        let swapped = swap_with_mate(settings, agents, i);
        if !swapped && agents[i].stuck == Stuck::GiveUp {
            // A member whose group has not arrived keeps its home, for no mate
            // swaps while the group walks. It tries again while a mate of its
            // group is on its way, and with none it stops trying.
            let unit = &agents[i];
            let member = unit.band.is_some() && unit.group.is_some();
            let stops = member
                && !agents.iter().any(|mate| {
                    mate.id != unit.id && mate.group == unit.group && mate.on_its_way()
                });
            let agent = &mut agents[i];
            agent.homing = false;
            agent.quiet = 0;
            // A member that rests and tries again has its patience again.
            agent.home_from = None;
            agent.stopped = stops;
            if !member {
                agent.home = Some(agent.mover.at.point);
                agent.home_ground = HomeGround::Of(agent.mover.at.poly);
                agent.swaps = 0;
            }
        }
    }
}

/// Swaps the home of the unit in `slot`, which is going home and getting
/// nowhere, with a mate's, if there is a mate that it should. Neither is in a
/// group that is still walking or that the crowd is closing up, and neither
/// has swapped the most it may. The
/// mate is of the same band and walks on the same layer, is at rest and not
/// going home, does not stand firm, has a home, and has not swapped this tick;
/// the unit is nearer to the mate's home than to its own, and the two are,
/// taken together, nearer to their homes after the swap (the squares of the
/// distances sum to less). Of such mates it takes the one whose home is
/// nearest to the unit, then the one nearest to it, then the lowest id.
/// Returns whether it swapped.
///
/// A home is a point, and a point of one layer's ground need not be ground of
/// another layer's: a home beside a wall where a large unit cannot stand, or
/// one inside a thing that blocks small units only. A unit that took the home
/// of a mate of another layer would have no line of sight to it over its own
/// mesh, and would wait for ever (see `Agent::decide_home`). So mates of
/// another layer are not mates for this.
fn swap_with_mate(settings: &CrowdSettings, agents: &mut [Agent], slot: usize) -> bool {
    let unit = &agents[slot];
    let (Some(band), Some(own)) = (unit.band, unit.home) else {
        return false;
    };
    if unit.swaps >= settings.home_swaps || unit.group.is_some() || unit.closing.is_some() {
        return false;
    }
    let layer = unit.spec.layer;
    let at = unit.mover.exact();
    let own_apart = apart_from(at, own);
    let mut best: Option<((i128, i128), usize)> = None;
    for (j, mate) in agents.iter().enumerate() {
        let Some(theirs) = mate.home else {
            continue;
        };
        if j == slot
            || mate.band != Some(band)
            || mate.spec.layer != layer
            || mate.homing
            || mate.swapped
            || mate.swaps >= settings.home_swaps
            || mate.on_its_way()
            || mate.group.is_some()
            || mate.closing.is_some()
            || mate.firm
        {
            continue;
        }
        let near = apart_from(at, theirs);
        if near >= own_apart {
            continue;
        }
        let there = mate.mover.exact();
        if near + apart_from(there, own) >= own_apart + apart_from(there, theirs) {
            continue;
        }
        let key = (near, apart_from(at, mate.mover.at.point));
        if best.is_none_or(|(kept, _)| key < kept) {
            best = Some((key, j));
        }
    }
    let Some((_, mate)) = best else {
        return false;
    };
    let (low, high) = (slot.min(mate), slot.max(mate));
    let (before, after) = agents.split_at_mut(high);
    let (a, b) = (&mut before[low], &mut after[0]);
    std::mem::swap(&mut a.home, &mut b.home);
    std::mem::swap(&mut a.home_ground, &mut b.home_ground);
    for agent in [a, b] {
        agent.swaps += 1;
        agent.swapped = true;
        agent.homing = false;
        agent.quiet = 0;
        agent.home_from = None;
        agent.home_best = 0;
        agent.home_idle = 0;
        agent.stopped = false;
    }
    true
}

/// Step 1: which units are going home, how long each has been at rest, and
/// what each unit looks like to the others.
fn snapshot(
    settings: &CrowdSettings,
    agents: &mut [Agent],
    scratch: &mut Scratch,
    meshes: &[&NavMesh],
) {
    let mut stuck = false;
    for agent in agents.iter_mut() {
        agent.decide_home(settings, meshes[usize::from(agent.spec.layer)]);
        stuck |= agent.stuck != Stuck::No;
        // Counted after `decide_home`, which says whether it goes home.
        agent.rested = if agent.on_its_way() || agent.homing {
            0
        } else {
            agent.spin = Spin::new(agent.mover.heading);
            agent.rested.saturating_add(1)
        };
    }
    if stuck {
        swap_homes(settings, agents);
    }
    scratch.bodies.clear();
    scratch.bodies.extend(agents.iter().map(|agent| Body {
        at: agent.mover.exact(),
        velocity: agent.mover.velocity,
        radius: agent.spec.limits.radius,
        weight: agent.spec.weight,
        active: agent.on_its_way() || agent.homing,
        homing: agent.homing,
        settled: !agent.on_its_way() && !agent.homing && !agent.waiting && agent.home.is_some(),
        height: height_of(meshes[usize::from(agent.spec.layer)], agent.mover.at),
        wants: if settings.wait_ticks > 0 {
            agent.wants()
        } else {
            None
        },
        side: agent.side,
        rested: agent.rested,
        firm: agent.stands_firm(),
        getting_nowhere: agent.follow.as_ref().is_some_and(|follow| {
            follow.status() == Status::Moving && follow.idle() >= settings.home_quiet
        }),
    }));
}

/// Step 2, before the units look: the units are put in the grid, if any is on
/// its way, or going home, or waiting to go, and each unit that waits counts
/// a quiet tick if no unit that is on its way, and not going home, is within
/// reach of it, and its home is not covered, and none otherwise.
///
/// For a member that a pairing of closing up has given a spot, and that has not
/// set out for it (see `Agent::fresh`), a unit that is getting nowhere (see
/// `Body::getting_nowhere`) is not counted: that unit and the member can each
/// wait for the other to move, the one because the member is in its way, the
/// other because the unit is on its way and near.
///
/// The home of a unit that waits is *covered* if a unit is on it that stays
/// there (see [`home_covered`]). A unit stays where it is if it does not itself
/// wait to go home, or if its own home is covered. So the covered homes are
/// found from none up: a pass goes over the waiting units whose homes are not
/// marked, and another pass follows one that marked any. Marks are only ever
/// added, so this ends, and which homes it marks does not depend on the order
/// of the units. Units that wait on each other's homes, with none that stays
/// among them, are not marked.
fn neighbours_and_quiet(settings: &CrowdSettings, agents: &mut [Agent], scratch: &mut Scratch) {
    let Scratch {
        bodies,
        points,
        grid,
        covered,
        ..
    } = scratch;
    let any_waiting = agents.iter().any(|agent| agent.waiting);
    if !any_waiting && !bodies.iter().any(|body| body.active) {
        return;
    }
    let reach = (i64::from(settings.reach) * 1000).clamp(0, MOST_REACH);
    let quiet = (i64::from(settings.home_quiet_reach) * 1000).clamp(0, reach);
    let gap = settings.follow.level_gap;
    points.clear();
    points.extend(bodies.iter().map(|body| body.at));
    grid.build(points, reach);
    if !any_waiting {
        return;
    }
    covered.clear();
    covered.resize(agents.len(), false);
    let mut marked = true;
    while marked {
        marked = false;
        for (i, agent) in agents.iter().enumerate() {
            let (true, Some(home)) = (agent.waiting && !covered[i], agent.home) else {
                continue;
            };
            // A unit that waits has had the height of its home read by
            // `decide_home` this tick (see `Agent::home_height`), so on a mesh
            // with heights it is `Height` here. It is `Of` on a mesh with none,
            // and for a home on a polygon that the mesh does not have: such a
            // home counts as on the level of every unit.
            let level = match agent.home_ground {
                HomeGround::Height(height) => Some(height),
                HomeGround::Of(_) => None,
            };
            let stays = |j: usize| !agents[j].waiting || covered[j];
            if home_covered(settings, bodies, grid, i, (home, level), stays) {
                covered[i] = true;
                marked = true;
            }
        }
    }
    for (i, agent) in agents.iter_mut().enumerate() {
        if !agent.waiting {
            continue;
        }
        let here = bodies[i].at;
        // It does not set out for a home that it could not stop on.
        let mut busy = covered[i];
        let fresh = agent.fresh;
        grid.around(i, |j| {
            let body = &bodies[j];
            if j != i && body.active && !body.homing && !(fresh && body.getting_nowhere) {
                let (dx, dy) = (body.at.0 - here.0, body.at.1 - here.1);
                // Each is at most 2^26, so the squares are at most 2^52. A unit
                // on another level is not traffic.
                let apart = dx * dx + dy * dy;
                busy |= apart <= quiet * quiet
                    && !other_level(bodies[i].height, body.height, gap, i128::from(apart));
            }
        });
        agent.quiet = if busy {
            0
        } else {
            agent.quiet.saturating_add(1)
        };
    }
}

/// Whether the home of unit `i` is covered: a unit that stands to unit `i` is
/// on it, and stays there, as `stays` says of it. The home is `home.0`, on the
/// level of the height `home.1`. A unit is on it if it is not on another level
/// than the home and its centre is nearer to the home than the two radii
/// together less `follow.arrive_reach`, so that unit `i` could not come to
/// stop on the home without overlapping it. It is looked for in the nine cells
/// of `grid` round the home, so one that is further from the home than a cell
/// is wide, which is at least the reach for neighbours, can be missed.
fn home_covered(
    settings: &CrowdSettings,
    bodies: &[Body],
    grid: &Grid,
    i: usize,
    home: (Point, Option<Coord>),
    stays: impl Fn(usize) -> bool,
) -> bool {
    let (home, level) = home;
    let unit = &bodies[i];
    let at = (i64::from(home.x) * 1000, i64::from(home.y) * 1000);
    let mut covered = false;
    grid.around_point(at, |j| {
        let other = &bodies[j];
        // What `Agent::stands_to` says, from what the others see of a unit: one
        // that is on its way or going home is `active`.
        let stands = other.firm || (!other.active && other.side != unit.side);
        if j == i || !stands || !stays(j) {
            return;
        }
        let near = i64::from(unit.radius) + i64::from(other.radius)
            - i64::from(settings.follow.arrive_reach);
        let apart = apart_from(other.at, home);
        if near <= 0 || apart >= (i128::from(near) * 1000).pow(2) {
            return;
        }
        covered |= !other_level(level, other.height, settings.follow.level_gap, apart);
    });
    covered
}

/// What a tick's choosing shares between units.
struct Round<'a> {
    settings: &'a CrowdSettings,
    meshes: &'a [&'a NavMesh],
    tick: u64,
    /// The reach for neighbours, in micrometres.
    reach: i64,
    /// A quarter of the reach for walls, in millimetres.
    quarter: i64,
    bodies: &'a [Body],
    grid: &'a Grid,
}

/// Steps 2 to 4: each unit on its way finds its neighbours and walls and
/// chooses a velocity. A unit that is at rest and has no unit on its way
/// within reach stands still. The velocities are in `scratch.chosen`, one for
/// each unit.
fn choose_velocities(
    settings: &CrowdSettings,
    agents: &mut [Agent],
    scratch: &mut Scratch,
    meshes: &[&NavMesh],
    tick: u64,
) {
    let Scratch {
        bodies,
        grid,
        near,
        neighbours,
        walls,
        chosen,
        disturbed,
        ..
    } = scratch;
    chosen.clear();
    chosen.resize(agents.len(), Velocity::ZERO);
    if !bodies.iter().any(|body| body.active) {
        return;
    }
    disturbed.clear();
    disturbed.resize(agents.len(), false);
    // No unit has more candidates than there are other units, so this is
    // the last time that `near` can need more room.
    near.clear();
    near.reserve(agents.len());

    let reach = (i64::from(settings.reach) * 1000).clamp(0, MOST_REACH);
    let round = Round {
        settings,
        meshes,
        tick,
        reach,
        quarter: i64::from(settings.wall_reach.max(0)) / 4,
        bodies,
        grid,
    };

    // Units that are active choose first, and say which of the others are
    // near them. Those choose afterwards, to give way if they are in the way:
    // a unit at rest takes its share of the avoidance, as any other does,
    // against the units of its own side.
    for pass in 0..2 {
        for (i, agent) in agents.iter_mut().enumerate() {
            let wanted = if pass == 0 {
                round.bodies[i].active
            } else {
                !round.bodies[i].active && disturbed[i]
            };
            if wanted {
                chosen[i] = choose_one(&round, i, agent, near, neighbours, walls, disturbed);
            }
        }
    }
}

/// One unit's turn of [`choose_velocities`]: what it would like, and what it
/// chooses among the others and the walls. An active unit marks the units at
/// rest near it in `disturbed`. A unit that stands firm chooses nothing: its
/// velocity is zero.
fn choose_one(
    round: &Round,
    i: usize,
    agent: &mut Agent,
    near: &mut Vec<(i64, u32)>,
    neighbours: &mut Vec<Neighbour>,
    walls: &mut Vec<(Point, Point)>,
    disturbed: &mut [bool],
) -> Velocity {
    let Round {
        settings,
        meshes,
        tick,
        reach,
        quarter,
        bodies,
        grid,
    } = *round;
    let mesh = meshes[usize::from(agent.spec.layer)];
    let limits = agent.limits();
    // A unit that stands firm makes room for nobody.
    if agent.stands_firm() {
        agent.waited = 0;
        return Velocity::ZERO;
    }

    // How long it has been held up: the ticks it was on its way, or going
    // home, and went slower than an eighth of its top speed, less those it
    // did not.
    let on_its_way = agent.on_its_way();
    if on_its_way || agent.homing {
        let top = u64::from(limits.top_speed);
        let v = agent.mover.velocity;
        let (vx, vy) = (i64::from(v.x), i64::from(v.y));
        let speed = ((vx * vx + vy * vy) as u64).isqrt();
        let going = speed * 8 >= top;
        agent.waited = if going {
            agent.waited.saturating_sub(1)
        } else {
            (agent.waited + 1).min(settings.avoid.patience)
        };
        // What it has done standing and turning (see below).
        if going && agent.waited == 0 {
            agent.spin = Spin::new(agent.mover.heading);
        } else if agent.mover.speed == 0 {
            agent.spin.note(agent.mover.heading);
        }
    } else {
        agent.waited = 0;
    }
    agent.spin.faced = agent.mover.heading;

    // Walls, fetched again when it is time.
    // How far it may go before it fetches them again: a quarter of the
    // reach, and for some units a little more, by id, so that units that
    // set out together do not all fetch on the same tick. Even at the
    // most, 7/16 of the reach, what is left of it is more than the walls
    // that matter to avoidance are away.
    let every = u64::from(settings.wall_refresh.max(1));
    let moved = dist_sq(agent.mover.at.point, agent.walls_at);
    let allowed = quarter + quarter / 4 * i64::from(agent.id.0 % 4);
    if !agent.walls_valid
        || moved > allowed * allowed
        || (tick + u64::from(agent.id.0)).is_multiple_of(every)
    {
        // Room for the usual number of walls at once, so that a list does
        // not grow a little at a time.
        agent
            .walls
            .reserve(WALLS_ROOM.saturating_sub(agent.walls.len()));
        // On a mesh with heights, only the walls on the unit's level.
        if mesh.has_heights() {
            mesh.walls_on_level_into(
                agent.mover.at,
                settings.wall_reach,
                settings.follow.level_gap,
                &mut agent.walls,
            );
        } else {
            mesh.walls_near_into(agent.mover.at, settings.wall_reach, &mut agent.walls);
        }
        agent.walls_at = agent.mover.at.point;
        agent.walls_valid = true;
    }

    // Neighbours: the nearest within reach, ties by id. A unit on another
    // level is none.
    let most_neighbours = usize::from(settings.max_neighbours);
    let active = bodies[i].active;
    near.clear();
    let (here, height) = (bodies[i].at, bodies[i].height);
    let gap = settings.follow.level_gap;
    let (side, rested) = (agent.side, agent.rested);
    grid.around(i, |j| {
        if j != i {
            // A unit at rest makes room for units of its own side only. Of the
            // other sides it keeps those that will not move for it, to go
            // round them: one that stands firm, and one that has been at rest
            // longer than it. The rest it leaves out, and they do not use up
            // its neighbours.
            let other = &bodies[j];
            if !active
                && other.side != side
                && !(other.firm || (!other.active && other.rested > rested))
            {
                return;
            }
            let there = bodies[j].at;
            let (dx, dy) = (there.0 - here.0, there.1 - here.1);
            if dx.abs() <= reach && dy.abs() <= reach {
                // Each is at most 2^26, so the squares are at most 2^52.
                let apart = dx * dx + dy * dy;
                if apart <= reach * reach
                    && !other_level(height, bodies[j].height, gap, i128::from(apart))
                {
                    near.push((apart, j as u32));
                }
            }
        }
    });
    if near.len() > most_neighbours {
        if most_neighbours > 0 {
            near.select_nth_unstable(most_neighbours - 1);
        }
        near.truncate(most_neighbours);
    }
    near.sort_unstable();
    if settings.wait_ticks > 0 && on_its_way {
        agent.held = held_up(bodies, i, near);
    }
    let homing = agent.homing;
    if active {
        for &(_, j) in near.iter() {
            let body = &bodies[j as usize];
            if !body.active && !(homing && body.settled) {
                disturbed[j as usize] = true;
            }
        }
    }
    neighbours.clear();
    neighbours.extend(
        near.iter()
            .map(|&(_, j)| &bodies[j as usize])
            .map(|body| Neighbour {
                at: body.at,
                velocity: body.velocity,
                radius: body.radius,
                weight: body.weight,
                // A unit that stands firm will not move, nor will a unit at
                // rest of another side, nor a unit in its place that one going
                // home passes. Every other unit, one of its own side at rest
                // too, takes its share of the avoidance by weight.
                standing: (homing && body.settled)
                    || body.firm
                    || (!body.active && body.side != side),
            }),
    );

    // Walls: the nearest few.
    let most_walls = usize::from(settings.max_walls);
    let nearest: &[(Point, Point)] = if agent.walls.len() > most_walls {
        avoid::nearest_walls(agent.mover.at.point, &agent.walls, most_walls, walls);
        walls
    } else {
        &agent.walls
    };

    // A unit that drives wants less speed the further its nose is from the
    // way, so what it chooses follows its nose, and where it stands to turn
    // its nose follows what it chooses: the two can chase each other for good.
    // A unit that turns to a way that stays put turns one way only, and is
    // done within a half turn. One with nobody near that has turned back, or
    // any that has turned for longer than that and `patience` more, chooses as
    // if its nose were on the way already.
    let half_turn = Angle::HALF.0.div_ceil(limits.turn.0.max(1));
    let chasing = (agent.spin.back && neighbours.is_empty())
        || agent.spin.ticks > half_turn.saturating_add(settings.avoid.patience);
    let nose_on = chasing && matches!(limits.turning, Turning::Driving { .. });

    // `pace` is what the unit asks for if the velocity wanted wins: no faster
    // than its nose allows.
    let (wish, pace) = match (&agent.follow, agent.home) {
        (Some(follow), _) if on_its_way => {
            let pace = follow.want(&agent.mover, &limits);
            let velocity = if nose_on {
                follow.want_nose_on(&agent.mover, &limits)
            } else {
                pace
            };
            let wish = Wish {
                velocity,
                left: u32::try_from(follow.left(&agent.mover)).unwrap_or(u32::MAX),
                waited: agent.waited,
            };
            (wish, pace)
        }
        // Straight home, to stop on it: no route, so nothing to allocate.
        (_, Some(home)) if agent.homing => {
            let (pace, left) = follow::toward(&agent.mover, &limits, home, true);
            let velocity = if nose_on {
                follow::toward(&agent.mover, &limits, home, false).0
            } else {
                pace
            };
            let wish = Wish {
                velocity,
                left,
                waited: agent.waited,
            };
            (wish, pace)
        }
        _ => {
            let wish = Wish {
                waited: agent.waited,
                ..Wish::of(Velocity::ZERO)
            };
            (wish, Velocity::ZERO)
        }
    };
    avoid::choose_at_pace(
        &agent.mover,
        &limits,
        agent.spec.weight,
        wish,
        pace,
        neighbours,
        nearest,
        &settings.avoid,
    )
}

/// Step 4, for a unit on its way, when `wait_ticks` is above 0: whether it is
/// held up this tick, which is whether one of its neighbours `near` (the
/// nearest few within reach, as squared distance in micrometres and place) is
/// on its way, ahead of it and going its way. See [`CrowdSettings::wait_ticks`]
/// for the three tests in words.
///
/// With `d` the vector from the unit to the neighbour, `t` the vector from the
/// unit to the point it steers for, `t'` the neighbour's, and `r` the two
/// radii together, all in micrometres: the neighbour is on its way if it has a
/// `t'`; ahead if `d · t > 0`, `|d × t| <= r · |t|` and `|d|² <= 4 r²`; and
/// goes the unit's way if `t · t' > 0`.
fn held_up(bodies: &[Body], i: usize, near: &[(i64, u32)]) -> bool {
    let me = &bodies[i];
    let Some((tx, ty)) = me.wants else {
        return false;
    };
    let (tx, ty) = (i128::from(tx), i128::from(ty));
    // The parts of t are below 2^42, so the squares fit, and so does r * |t|.
    let length = (tx * tx + ty * ty).unsigned_abs().isqrt() as i128;
    near.iter().any(|&(apart, j)| {
        let other = &bodies[j as usize];
        let Some((ux, uy)) = other.wants else {
            return false;
        };
        let together = (i128::from(me.radius.max(0)) + i128::from(other.radius.max(0))) * 1000;
        // The parts of d are at most 2^26, so the products are below 2^69.
        let (dx, dy) = (
            i128::from(other.at.0 - me.at.0),
            i128::from(other.at.1 - me.at.1),
        );
        let ahead = dx * tx + dy * ty > 0
            && (dx * ty - dy * tx).abs() <= together * length
            && i128::from(apart) <= 4 * together * together;
        ahead && tx * i128::from(ux) + ty * i128::from(uy) > 0
    })
}

/// Step 6: pushes every pair of overlapping units apart.
fn separate(
    settings: &CrowdSettings,
    agents: &mut [Agent],
    scratch: &mut Scratch,
    meshes: &[&NavMesh],
) {
    let Scratch {
        points,
        grid,
        pushes,
        widest: kept,
        ..
    } = scratch;
    points.clear();
    points.extend(agents.iter().map(|agent| agent.mover.exact()));
    // Two units can only overlap if they are within the two widest radii of
    // each other.
    let widest = agents
        .iter()
        .map(|agent| i64::from(agent.spec.limits.radius.max(0)))
        .max()
        .unwrap_or(0);
    *kept = widest;
    // The grid is built here in every tick, and step 7 reads it too (see
    // `arrives_beside`).
    grid.build(points, 2 * widest * 1000);
    pushes.clear();
    pushes.resize(agents.len(), (0, 0));
    let stiffness = u128::from(settings.stiffness.min(1000));
    // Whether any mesh has heights: if none has, no pair is on another level.
    let levels = meshes.iter().any(|mesh| mesh.has_heights());
    let gap = settings.follow.level_gap;

    let mut any = false;
    for i in 0..agents.len() {
        let (a, radius_a) = (points[i], i64::from(agents[i].spec.limits.radius.max(0)));
        grid.around(i, |j| {
            if j <= i {
                return;
            }
            let radius_b = i64::from(agents[j].spec.limits.radius.max(0));
            let together = (radius_a + radius_b) * 1000;
            let (dx, dy) = (a.0 - points[j].0, a.1 - points[j].1);
            if dx.abs() >= together || dy.abs() >= together {
                return;
            }
            let apart = i128::from(dx) * i128::from(dx) + i128::from(dy) * i128::from(dy);
            if apart >= i128::from(together) * i128::from(together) {
                return;
            }
            // Units on different levels do not push each other. The heights
            // are read now, from where the units are after their steps, and
            // only for a pair that overlaps on the plan.
            if levels {
                let height =
                    |unit: &Agent| height_of(meshes[usize::from(unit.spec.layer)], unit.mover.at);
                if other_level(height(&agents[i]), height(&agents[j]), gap, apart) {
                    return;
                }
            }
            // The overlap in micrometres, from the distance rounded down, so
            // it is at least a micrometre.
            let distance = apart.unsigned_abs().isqrt() as i64;
            let overlap = (together - distance) as u128;
            let total = overlap * stiffness / 1000;
            // This unit takes its share, in eighths, of the push that the
            // two share by weight; the other unit takes the rest. A unit that
            // stands to the other (it stands firm, or is at rest and of
            // another side) takes none of it, and of two that stand to each
            // other, the one that has been at rest longer takes none. A
            // member of a group that has arrived holds its spot against a mate
            // that has not: the one still walking takes the whole push.
            let mates = agents[i].group.is_some() && agents[i].group == agents[j].group;
            let (rest_i, rest_j) = (agents[i].rested, agents[j].rested);
            let stands_i = agents[i].stands_to(&agents[j]);
            let stands_j = agents[j].stands_to(&agents[i]);
            let k = match (stands_i, stands_j) {
                (true, false) => 0,
                (false, true) => 8,
                (true, true) if rest_i > rest_j => 0,
                (true, true) if rest_i < rest_j => 8,
                _ => match (mates, agents[i].holds(), agents[j].holds()) {
                    (true, true, false) => 0,
                    (true, false, true) => 8,
                    _ => avoid::share(agents[i].spec.weight, agents[j].spec.weight) as u128,
                },
            };
            let (mine, theirs) = (total * k / 8, total * (8 - k) / 8);
            let (push_i, push_j) = if distance == 0 {
                // On top of each other: the lower id goes toward -x.
                ((-(mine as i64), 0), (theirs as i64, 0))
            } else {
                // The parts of d are below 2^42 and the push is below 2^42, so
                // the products are below 2^84.
                let along = |part: i64, amount: u128| {
                    (i128::from(part) * amount as i128 / i128::from(distance)) as i64
                };
                (
                    (along(dx, mine), along(dy, mine)),
                    (-along(dx, theirs), -along(dy, theirs)),
                )
            };
            pushes[i] = (pushes[i].0 + push_i.0, pushes[i].1 + push_i.1);
            pushes[j] = (pushes[j].0 + push_j.0, pushes[j].1 + push_j.1);
            any = true;
        });
    }
    if !any {
        return;
    }
    for (agent, &push) in agents.iter_mut().zip(pushes.iter()) {
        if push != (0, 0) {
            let mesh = meshes[usize::from(agent.spec.layer)];
            agent.mover.push(mesh, push);
        }
    }
}

/// Step 7: each route looks at where its unit got to, and says what changed.
///
/// With `spot_swap_after` above 0, a member of a group that is on its way and
/// has got no nearer its spot for that many ticks, or would report `Stalled`,
/// first tries to swap spots with a mate that has arrived (see [`swap_spots`]),
/// and says nothing if it does. Members are taken in ascending id order. With
/// `beside_reach` above 0, a unit that would report `Stalled` then arrives
/// where it stands if units at rest hold it off its place (see
/// [`arrives_beside`]). With `beside_after` above 0 as well, so may a unit that
/// is still on its way and has got no nearer for that many ticks, within the
/// shorter `beside_early_reach`; its turn comes after the swap of spots. With
/// `retries` above 0, a unit that would still report `Stalled` or `NeedsRoute`
/// may be given a route instead (see [`try_or_report`]).
fn update_routes(
    settings: &CrowdSettings,
    agents: &mut [Agent],
    scratch: &Scratch,
    meshes: &[&NavMesh],
    tick: u64,
    events: &mut Vec<Event>,
) {
    // The routes looked for in this tick for `retries`.
    let mut searches = 0;
    for slot in 0..agents.len() {
        let agent = &mut agents[slot];
        if agent.queued {
            // It would have reported in an earlier tick, and had had a swap of
            // spots and arriving beside then: its turn is all that is left.
            try_or_report(settings, agent, meshes, &mut searches, events);
            continue;
        }
        let Some(follow) = &mut agent.follow else {
            continue;
        };
        let mesh = meshes[usize::from(agent.spec.layer)];
        let before = follow.next_index();
        let status = follow.update_held(
            mesh,
            &agent.mover,
            &settings.follow,
            tick,
            agent.held,
            settings.wait_ticks,
        );
        for index in before..follow.next_index() {
            events.push(Event::Corner {
                agent: agent.id,
                index,
            });
        }
        // Still on its way, and has got no nearer for `beside_after` ticks.
        let stood = settings.beside_after > 0
            && follow.status() == Status::Moving
            && follow.idle() >= settings.beside_after;
        let asks = settings.spot_swap_after > 0
            && agent.group.is_some()
            && match status {
                Some(Status::Stalled) => true,
                None => {
                    follow.status() == Status::Moving && follow.idle() == settings.spot_swap_after
                }
                Some(_) => false,
            };
        if asks && swap_spots(agents, meshes, settings.follow.level_gap, slot) {
            // The member has a new spot and a route to it, and is not stalled.
            continue;
        }
        // How far from its place it may be and arrive beside it in this tick:
        // `beside_reach` when it would report `Stalled`, no more than
        // `beside_early_reach` when it has only stood, and 0 or less when it
        // is not asked.
        let reach = if status == Some(Status::Stalled) {
            settings.beside_reach
        } else if stood {
            settings.beside_early_reach.min(settings.beside_reach)
        } else {
            0
        };
        let beside = reach > 0 && arrives_beside(settings, reach, agents, scratch, meshes, slot);
        let agent = &mut agents[slot];
        let mut status = status;
        if beside && let Some(follow) = &mut agent.follow {
            follow.arrive_here();
            status = Some(Status::Arrived);
        }
        match status {
            Some(Status::Arrived) => {
                events.push(Event::Arrived(agent.id));
                // Where the route ended, its goal or its spot, is home.
                let route = agent.follow.as_ref();
                agent.home = route.and_then(|f| f.points().last().copied());
                // On the level of the goal, or, for a route that has no
                // heights, of the ground the unit is on.
                agent.home_ground = match route.and_then(|f| f.heights().last()) {
                    Some(&height) => HomeGround::Height(height),
                    None => HomeGround::Of(agent.mover.at.poly),
                };
                agent.home_from = None;
                agent.swaps = 0;
                agent.stopped = false;
            }
            Some(Status::Stalled | Status::NeedsRoute) => {
                agent.home = None;
                try_or_report(settings, agent, meshes, &mut searches, events);
            }
            Some(Status::Moving) | None => {}
        }
    }
}

/// Step 7, for a unit that would report `Stalled` or `NeedsRoute`, which is
/// its route's status: gives it a route in place of the report, or reports.
///
/// With fewer than `settings.retries` routes given to it since the game's last
/// order, a route is looked for and given if there is one (see
/// [`Agent::try_again`]). If `settings.retry_cap` routes have been looked for
/// in this tick, which `searches` counts, the unit is queued instead, and says
/// nothing.
fn try_or_report(
    settings: &CrowdSettings,
    agent: &mut Agent,
    meshes: &[&NavMesh],
    searches: &mut u32,
    events: &mut Vec<Event>,
) {
    agent.queued = false;
    if agent.tries < settings.retries {
        if settings.retry_cap > 0 && *searches >= settings.retry_cap {
            agent.queued = true;
            return;
        }
        *searches = searches.saturating_add(1);
        if agent.try_again(meshes[usize::from(agent.spec.layer)]) {
            return;
        }
    }
    events.push(match agent.follow.as_ref().map(Follow::status) {
        Some(Status::NeedsRoute) => Event::NeedsRoute(agent.id),
        _ => Event::Stalled(agent.id),
    });
}

/// Step 7, for the member of a group in `slot`, which is on its way and has
/// got no nearer its spot (see `CrowdSettings::spot_swap_after`): swaps spots
/// with a mate if there is one that it should, and returns whether it did.
///
/// The mate is of the same group and layer, has arrived and is not going home,
/// does not stand firm, has a spot, has not swapped in this tick, and is such
/// that the member and the mate are, taken together, nearer to their spots
/// after the swap than before (the squares of the two distances, from where
/// each stands to the spot it would have, sum to less; so two that have
/// swapped do not swap back while they stand where they did). Of such mates
/// the member takes the one whose spot is nearest to it, then the one nearest
/// to it, then the lowest id; and if it has no route over its own mesh to that
/// spot, the next.
///
/// The member gets that route, from where it stands, and the spot, and no
/// home until it arrives. The mate keeps its status and has the member's spot
/// for its spot and its home, and goes there at once if it sees it, and
/// otherwise when it is quiet (see `decide_home`).
fn swap_spots(agents: &mut [Agent], meshes: &[&NavMesh], gap: Coord, slot: usize) -> bool {
    let unit = &agents[slot];
    let (Some(group), Some(own)) = (unit.group, unit.spot) else {
        return false;
    };
    let layer = unit.spec.layer;
    let mesh = meshes[usize::from(layer)];
    let (from, at) = (unit.mover.at, unit.mover.exact());
    let own_apart = apart_from(at, own.point);
    // The mates are tried in the order of their keys, one after another, so
    // that nothing is allocated.
    let mut tried: Option<(i128, i128, usize)> = None;
    loop {
        let mut best: Option<((i128, i128, usize), usize)> = None;
        for (j, mate) in agents.iter().enumerate() {
            let Some(theirs) = mate.spot else {
                continue;
            };
            if j == slot
                || mate.group != Some(group)
                || mate.spec.layer != layer
                || mate.homing
                || mate.swapped
                || mate.firm
                || mate.follow.as_ref().map(Follow::status) != Some(Status::Arrived)
            {
                continue;
            }
            let near = apart_from(at, theirs.point);
            let there = mate.mover.exact();
            if near + apart_from(there, own.point) >= own_apart + apart_from(there, theirs.point) {
                continue;
            }
            let key = (near, apart_from(at, mate.mover.at.point), j);
            if tried.is_some_and(|last| key <= last) {
                continue;
            }
            if best.is_none_or(|(kept, _)| key < kept) {
                best = Some((key, j));
            }
        }
        let Some((key, j)) = best else {
            return false;
        };
        tried = Some(key);
        let theirs = agents[j].spot.expect("a mate has a spot, checked above");
        let Some(path) = mesh.find_path_between(from, theirs) else {
            continue;
        };
        let unit = &mut agents[slot];
        unit.follow = Some(Follow::new(path).with_stagger(unit.id.0));
        unit.spot = Some(theirs);
        unit.home = None;
        unit.swapped = true;
        // The mate is at rest, and not going home. It goes at once if it sees
        // its new spot, and does not wait to be quiet: the member that asked
        // is on its way to the mate's place, a few metres off, and would keep
        // it from ever being quiet while the mate keeps the place. If it does
        // not see it, it waits to be quiet as a unit does that was pushed
        // off its home.
        let mate = &mut agents[j];
        mate.spot = Some(own);
        mate.home = Some(own.point);
        mate.swapped = true;
        mate.quiet = 0;
        mate.home_idle = 0;
        mate.swaps = 0;
        mate.stopped = false;
        // On a mesh with heights, the mate keeps the level of the spot: it
        // sees the spot only on that level.
        let level = height_of(mesh, own).map(|height| (height, gap));
        mate.home_ground = match level {
            Some((height, _)) => HomeGround::Height(height),
            None => HomeGround::Of(own.poly),
        };
        mate.homing = sees_home(mesh, mate.mover.at, own.point, level);
        mate.waiting = false;
        if mate.homing {
            let left = apart_from(mate.mover.exact(), own.point);
            mate.start_count((left.unsigned_abs().isqrt() / 1000) as i64);
        } else {
            mate.home_from = None;
            mate.home_best = 0;
        }
        return true;
    }
}

/// Step 7, for the unit in `slot`, which would report `Stalled` or has stood
/// for `beside_after` ticks: whether it arrives where it stands instead (see
/// [Arriving beside](crate::crowd#arriving-beside)). `reach` is how far from
/// its place it may be. The units near the walk to its place
/// are those the grid of step 6 has in the box round the walk grown by the
/// unit's radius, the greatest radius of the units and one cell.
///
/// Step 6 builds that grid in every tick, from the places the units stepped to,
/// before it pushes them apart. So a unit is read where it is now, and is in
/// the grid where it was before its push. The one cell is room for that push.
/// A unit that was pushed by more than a cell's width, which is at least twice
/// the greatest radius, can be missed: it takes a deep pile.
fn arrives_beside(
    settings: &CrowdSettings,
    reach: Coord,
    agents: &[Agent],
    scratch: &Scratch,
    meshes: &[&NavMesh],
    slot: usize,
) -> bool {
    let Some(mut walk) = Walk::of(settings, reach, agents, meshes, slot) else {
        return false;
    };
    let grid = &scratch.grid;
    // All are below 2^43 micrometres, or so.
    let margin = (walk.radius + scratch.widest) * 1000 + grid.side;
    let low = (walk.from.0.min(walk.to.0), walk.from.1.min(walk.to.1));
    let high = (walk.from.0.max(walk.to.0), walk.from.1.max(walk.to.1));
    grid.within(
        (low.0 - margin, low.1 - margin),
        (high.0 + margin, high.1 + margin),
        |j| walk.look(settings, agents, meshes, j, scratch.bodies[j].at_rest()),
    );
    walk.held()
}

/// The straight walk from a unit that may arrive beside its place to the place,
/// and what has been found of the units by it: see [`arrives_beside`].
///
/// Nothing here overflows. A unit is on a mesh, so its place in micrometres is
/// below 2^39 on each axis (a mesh is within 2^29 mm). The place is a point of
/// a route, which is below 2^41 on each axis, as any point is. The walk is no
/// longer than the reach asked for, which is no more than `beside_reach`, below
/// 2^41 micrometres, and the radii of two
/// units together are below 2^42 micrometres. So each product and sum of two
/// below is under 2^86, in an `i128`.
struct Walk {
    /// The unit, by its place in the crowd's list.
    slot: usize,
    /// Where it is, in micrometres.
    from: (i64, i64),
    /// Its place, the last point of its route: in millimetres, and in
    /// micrometres.
    place: Point,
    to: (i64, i64),
    /// Its radius, in millimetres.
    radius: i64,
    /// From `from` to `to`, the square of that length, and the length rounded
    /// up.
    along: (i64, i64),
    length_squared: i128,
    length: i128,
    /// The heights of the ground at the place and under the unit, on a mesh
    /// with heights.
    level: Option<Coord>,
    own: Option<Coord>,
    /// Whether a unit at rest is on the place.
    taken: bool,
    /// Of the units ahead of the unit in the way of its walk, the nearest to
    /// it: the square of its distance, in square micrometres, its place in the
    /// list and whether it is at rest.
    ahead: Option<(i128, usize, bool)>,
}

impl Walk {
    /// The walk of the unit in `slot`, if it is no further than `reach` from
    /// its place and sees it, on the level of the place.
    fn of(
        settings: &CrowdSettings,
        reach: Coord,
        agents: &[Agent],
        meshes: &[&NavMesh],
        slot: usize,
    ) -> Option<Self> {
        let unit = &agents[slot];
        let follow = unit.follow.as_ref()?;
        let place = *follow.points().last()?;
        let from = unit.mover.exact();
        if apart_from(from, place) > (i128::from(reach) * 1000).pow(2) {
            return None;
        }
        let mesh = meshes[usize::from(unit.spec.layer)];
        // The level an arrival would give the home: that of the end of the
        // route, or, for a route that has no heights, of the ground of the
        // polygon the unit is on.
        let poly = unit.mover.at.poly.index();
        let level = if !mesh.has_heights() {
            None
        } else if let Some(&height) = follow.heights().last() {
            Some(height)
        } else {
            (poly < mesh.polygon_count()).then(|| mesh.height_in(poly, place))
        };
        let gap = settings.follow.level_gap;
        if !sees_home(
            mesh,
            unit.mover.at,
            place,
            level.map(|height| (height, gap)),
        ) {
            return None;
        }
        let to = (i64::from(place.x) * 1000, i64::from(place.y) * 1000);
        let along = (to.0 - from.0, to.1 - from.1);
        let length_squared = apart_from(from, place);
        Some(Self {
            slot,
            from,
            place,
            to,
            radius: i64::from(unit.spec.limits.radius.max(0)),
            along,
            length_squared,
            length: length_squared.unsigned_abs().isqrt() as i128 + 1,
            level,
            own: height_of(mesh, unit.mover.at),
            taken: false,
            ahead: None,
        })
    }

    /// Takes in the unit in `j`, which was at rest at the start of the tick or
    /// not. The order in which the units are taken in does not matter.
    fn look(
        &mut self,
        settings: &CrowdSettings,
        agents: &[Agent],
        meshes: &[&NavMesh],
        j: usize,
        rests: bool,
    ) {
        if j == self.slot || self.taken {
            return;
        }
        let other = &agents[j];
        let there = other.mover.exact();
        let radius = i64::from(other.spec.limits.radius.max(0));
        let gap = settings.follow.level_gap;
        let height = || height_of(meshes[usize::from(other.spec.layer)], other.mover.at);
        // On the place.
        let near = self.radius + radius - i64::from(settings.follow.arrive_reach);
        if rests && near > 0 {
            let apart = apart_from(there, self.place);
            if apart < (i128::from(near) * 1000).pow(2)
                && !other_level(self.level, height(), gap, apart)
            {
                self.taken = true;
                return;
            }
        }
        // In the way: ahead of the unit, and within the two radii of the walk.
        let rel = (there.0 - self.from.0, there.1 - self.from.1);
        let apart = i128::from(rel.0) * i128::from(rel.0) + i128::from(rel.1) * i128::from(rel.1);
        if self
            .ahead
            .is_some_and(|(kept, at, _)| (apart, j) >= (kept, at))
        {
            return;
        }
        let dot = i128::from(rel.0) * i128::from(self.along.0)
            + i128::from(rel.1) * i128::from(self.along.1);
        if dot <= 0 {
            return;
        }
        let both = i128::from(self.radius + radius) * 1000;
        let within = if dot >= self.length_squared {
            // Beyond the place: within the two radii of it.
            apart_from(there, self.place) <= both * both
        } else {
            // Beside the walk: the cross product is the distance from the line
            // times the length of the walk, here rounded up.
            let cross = i128::from(rel.0) * i128::from(self.along.1)
                - i128::from(rel.1) * i128::from(self.along.0);
            cross.abs() <= both * self.length
        };
        if within && !other_level(self.own, height(), gap, apart) {
            self.ahead = Some((apart, j, rests));
        }
    }

    /// Whether units at rest hold the unit off its place: one is on the place,
    /// or the nearest of those in the way of the walk is at rest.
    fn held(&self) -> bool {
        self.taken || self.ahead.is_some_and(|(_, _, rests)| rests)
    }
}

/// [`arrives_beside`] by looking at every unit, the reference for tests.
#[cfg(test)]
fn arrives_beside_by_all(
    settings: &CrowdSettings,
    reach: Coord,
    agents: &[Agent],
    scratch: &Scratch,
    meshes: &[&NavMesh],
    slot: usize,
) -> bool {
    let Some(mut walk) = Walk::of(settings, reach, agents, meshes, slot) else {
        return false;
    };
    for (j, body) in scratch.bodies.iter().enumerate() {
        walk.look(settings, agents, meshes, j, body.at_rest());
    }
    walk.held()
}

/// Step 8: a group whose members have all arrived says so, and ends. Groups
/// are taken in ascending id order, so their events are too. With
/// `close_up_every` above 0 the crowd sets out to close up each that ends so,
/// from this tick on (see [`close_up`]).
fn finish_groups(
    settings: &CrowdSettings,
    agents: &mut [Agent],
    groups: &mut Vec<Group>,
    closing: &mut Vec<Closing>,
    tick: u64,
    events: &mut Vec<Event>,
) {
    if groups.is_empty() {
        return;
    }
    for group in groups.iter_mut() {
        group.waiting = 0;
    }
    for agent in agents.iter() {
        if let Some(id) = agent.group {
            let arrived = agent.follow.as_ref().map(Follow::status) == Some(Status::Arrived);
            if !arrived && let Ok(at) = groups.binary_search_by_key(&id, |g| g.id) {
                groups[at].waiting += 1;
            }
        }
    }
    if groups.iter().all(|group| group.waiting > 0) {
        return;
    }
    for group in groups.iter().filter(|group| group.waiting == 0) {
        events.push(Event::GroupArrived(group.id));
        if settings.close_up_every > 0 {
            closing.push(Closing::start(agents, group, tick, settings.close_up_times));
        }
    }
    for agent in agents.iter_mut() {
        let Some(id) = agent.group else {
            continue;
        };
        if let Ok(at) = groups.binary_search_by_key(&id, |g| g.id)
            && groups[at].waiting == 0
        {
            agent.group = None;
            agent.cap = u32::MAX;
        }
    }
    groups.retain(|group| group.waiting > 0);
}

/// A group that is done and that the crowd is closing up: see [Closing
/// up](crate::crowd#closing-up). The members that take part are those whose
/// `Agent::closing` names it.
#[derive(Clone, Debug)]
struct Closing {
    /// The id that the group had.
    group: GroupId,
    /// The tick of the next pairing.
    next: u64,
    /// How many pairings are to come after the next.
    left: u32,
    /// The spots that the members had when the group was done, each with the
    /// layer of the member that had it, in the order of those members, which
    /// is ascending id.
    spots: Vec<(u16, Location)>,
}

impl Closing {
    /// The closing up of `group`, which is done in this tick, with the first
    /// pairing in it and up to `times` after. Its spots are those of the
    /// members it has, and those of them that are not told to stand firm take
    /// part.
    fn start(agents: &mut [Agent], group: &Group, tick: u64, times: u32) -> Self {
        let mut spots = Vec::with_capacity(group.members.len());
        for agent in agents.iter_mut() {
            if agent.group != Some(group.id) {
                continue;
            }
            spots.extend(agent.spot.map(|spot| (agent.spec.layer, spot)));
            if !agent.firm {
                agent.closing = Some(group.id);
            }
        }
        Self {
            group: group.id,
            next: tick,
            left: times,
            spots,
        }
    }
}

/// Step 9: each group that the crowd is closing up and whose next pairing is
/// due is paired (see [`pair_group`]). One whose pairing leaves every member
/// within `arrive_reach` of its home, or was its last, is done with: from then
/// on its members are as those of any group that is done. Groups are taken in
/// the order in which they were done.
fn close_up(
    settings: &CrowdSettings,
    agents: &mut [Agent],
    meshes: &[&NavMesh],
    scratch: &mut Scratch,
    closing: &mut Vec<Closing>,
    tick: u64,
) {
    closing.retain_mut(|group| {
        if tick < group.next {
            return true;
        }
        let settled = pair_group(settings, agents, meshes, scratch, group);
        if !settled && group.left > 0 {
            group.left -= 1;
            group.next += u64::from(settings.close_up_every);
            return true;
        }
        for agent in agents.iter_mut() {
            if agent.closing == Some(group.group) {
                agent.closing = None;
            }
        }
        false
    });
}

/// The most that a pair costs in a pairing of closing up, which a pair a little
/// over 231 m apart reaches (see [`pair_cost`]).
const FARTHEST: i64 = (1 << 29) - 2;

/// The cost of a pair that is not to be made: above every cost that is. All
/// costs are then less than `2^29` apart, so [`least_total`] counts in 32 bits
/// however far the members are from the spots.
const NO_PAIR: i64 = (1 << 29) - 1;

/// The most times that one layer of one pairing is solved, where members turn
/// out not to see the spots that they are given (see [`pair_group`]).
const MOST_LOOKS: u32 = 8;

/// What it costs to pair a unit that is at `at`, in micrometres, with `spot`:
/// the square of the distance on the plan in whole square centimetres, rounded
/// down, and no more than [`FARTHEST`].
fn pair_cost(at: (i64, i64), spot: Point) -> i64 {
    let dx = (at.0 - i64::from(spot.x) * 1000).unsigned_abs();
    let dy = (at.1 - i64::from(spot.y) * 1000).unsigned_abs();
    // From 2^28 micrometres (268 m) on an axis the square alone is past the
    // most. Below that the two squares and their sum fit 57 bits.
    if dx >= 1 << 28 || dy >= 1 << 28 {
        return FARTHEST;
    }
    (((dx * dx + dy * dy) / 100_000_000) as i64).min(FARTHEST)
}

/// One pairing of one group (see [Closing up](crate::crowd#closing-up)). The
/// members that take part, a layer at a time, are paired with the spots of
/// their layer, and each takes its pair for its home, or, where there is none
/// that it may take, the place where it stands. Returns whether every one of
/// them is then within `arrive_reach` of its home.
///
/// The pairs are those with the least total of [`pair_cost`], by
/// [`least_total`], which takes the members in ascending id order and, among
/// equal ways, the earlier spot of [`Closing::spots`] first. Left out are the
/// spots that a unit which takes no part and [stands
/// to](crate::crowd#sides) one of the members would be under, and the pairs in
/// which the member does not see the spot.
///
/// Sight is not asked of every pair, which would be a walk for each member and
/// each spot. The pairs are solved, the ones that are made are looked at, those
/// that are not seen are barred, and the whole is solved again. Where every
/// pair of an answer is seen, it is the least of all the answers that have no
/// pair unseen. After [`MOST_LOOKS`] answers, a member whose pair is still
/// unseen gets no spot.
fn pair_group(
    settings: &CrowdSettings,
    agents: &mut [Agent],
    meshes: &[&NavMesh],
    scratch: &mut Scratch,
    group: &Closing,
) -> bool {
    let Scratch {
        paired,
        open,
        costs,
        grid,
        widest,
        ..
    } = scratch;
    // The members that take part, a layer at a time, and in a layer in
    // ascending id order, which is the order of their places in the list.
    paired.clear();
    paired.extend((0..agents.len()).filter(|&i| agents[i].closing == Some(group.group)));
    paired.sort_unstable_by_key(|&i| (agents[i].spec.layer, i));

    let gap = settings.follow.level_gap;
    let arrive = settings.follow.arrive_reach;
    let mut settled = true;
    let mut first = 0;
    while first < paired.len() {
        let layer = agents[paired[first]].spec.layer;
        let count = paired[first..]
            .iter()
            .take_while(|&&i| agents[i].spec.layer == layer)
            .count();
        let members = &paired[first..first + count];
        first += count;
        let mesh = meshes[usize::from(layer)];

        // The spots that may be taken: those of the layer with no unit on
        // them that takes no part and will not make room for one of the
        // members (where the members are of more sides than one, no unit at
        // rest), tested for the widest of the members.
        let side = agents[members[0]].side;
        let sides = members.iter().any(|&i| agents[i].side != side);
        let radius = members
            .iter()
            .map(|&i| agents[i].spec.limits.radius)
            .max()
            .unwrap_or(0);
        // A unit on a spot is within the two radii of it, and is in the grid of
        // step 6 where it was before its push: one cell is room for that, as
        // for [`arrives_beside`].
        let margin = (i64::from(radius) + *widest) * 1000 + grid.side;
        open.clear();
        open.extend(
            group
                .spots
                .iter()
                .filter(|&&(of, _)| of == layer)
                .map(|&(_, spot)| spot)
                .filter(|&spot| {
                    let level = height_of(mesh, spot);
                    let x = i64::from(spot.point.x) * 1000;
                    let y = i64::from(spot.point.y) * 1000;
                    let mut covered = false;
                    grid.within((x - margin, y - margin), (x + margin, y + margin), |j| {
                        let unit = &agents[j];
                        covered = covered
                            || (unit.closing != Some(group.group)
                                && (unit.stands_to_side(side)
                                    || (sides && !unit.on_its_way() && !unit.homing))
                                && unit.is_on(spot.point, level, radius, gap, |unit| {
                                    height_of(meshes[usize::from(unit.spec.layer)], unit.mover.at)
                                }));
                    });
                    !covered
                }),
        );

        // A row for each member and a column for each spot, and, where there
        // are fewer spots than members, columns that stand for none.
        let (n, m) = (members.len(), members.len().max(open.len()));
        costs.clear();
        costs.resize(n * m, NO_PAIR);
        for (row, &i) in costs.chunks_exact_mut(m).zip(members) {
            let at = agents[i].mover.exact();
            for (cost, spot) in row.iter_mut().zip(open.iter()) {
                *cost = pair_cost(at, spot.point);
            }
        }
        let mut looks = 1;
        let spot_of = loop {
            let spot_of = least_total(n, m, costs);
            let mut unseen = false;
            for ((row, &i), &k) in costs.chunks_exact_mut(m).zip(members).zip(&spot_of) {
                if row[k] < NO_PAIR && !agents[i].may_take(mesh, open[k], arrive, gap) {
                    row[k] = NO_PAIR;
                    unseen = true;
                }
            }
            if !unseen || looks == MOST_LOOKS {
                break spot_of;
            }
            looks += 1;
        };

        for ((row, &i), &k) in costs.chunks_exact(m).zip(members).zip(&spot_of) {
            let agent = &mut agents[i];
            let home = agent.take_pair(mesh, (row[k] < NO_PAIR).then(|| open[k]));
            let level = agent.home_height(mesh).map(|height| (height, gap));
            let apart = apart_from(agent.mover.exact(), home);
            settled &= at_home(mesh, agent.mover.at, apart, arrive, level);
        }
    }
    paired.clear();
    open.clear();
    costs.clear();
    settled
}

/// Gives every one of `members`, which are in the crowd, the top speed of
/// the slowest of them.
fn limit(agents: &mut [Agent], members: &[AgentId]) {
    let place = |agents: &[Agent], id: AgentId| {
        agents
            .binary_search_by_key(&id, |a| a.id)
            .expect("a member of a group is in the crowd")
    };
    let cap = members
        .iter()
        .map(|&id| agents[place(agents, id)].spec.limits.top_speed)
        .min()
        .unwrap_or(u32::MAX);
    for &id in members {
        let at = place(agents, id);
        agents[at].cap = cap;
    }
}

#[cfg(test)]
mod tests {
    //! Swapping homes, on lattices that are built by hand. A game cannot put
    //! a unit somewhere without giving it a new home, and the state to test
    //! is a unit that is away from its home, with the home walled in by
    //! mates, so the tests move a unit with the crowd's own `Mover`.

    use super::*;
    use crate::generate::{Layer, Terrain};

    pub(super) const CENTRE: Point = Point::new(20_000, 10_000);

    fn p(x: Coord, y: Coord) -> Point {
        Point::new(x, y)
    }

    /// The spots of a square lattice, `2n + 1` across, 1100 mm apart (100 mm
    /// between two units of 1 m): the centre first, then the others row by
    /// row.
    pub(super) fn lattice(n: Coord) -> Vec<Point> {
        let mut spots = vec![CENTRE];
        for dy in -n..=n {
            for dx in -n..=n {
                if dx != 0 || dy != 0 {
                    spots.push(p(CENTRE.x + 1100 * dx, CENTRE.y + 1100 * dy));
                }
            }
        }
        spots
    }

    /// A lattice of units, each at rest on its own spot and at home there,
    /// and the means to push the first out of it.
    struct Scene {
        mesh: NavMesh,
        crowd: Crowd,
        units: Vec<AgentId>,
        spots: Vec<Point>,
        group: Option<GroupId>,
        events: Vec<Event>,
    }

    impl Scene {
        /// The lattice of `2n + 1` across. With `grouped`, its units are sent
        /// as a group to the spots they are on, so that each arrives at once,
        /// and they are run until the group has arrived and is gone. Without,
        /// they are units of no band.
        fn new(n: Coord, settings: CrowdSettings, grouped: bool) -> Self {
            Self::with_layers(n, settings, grouped, |_| 0)
        }

        /// The same, with unit `k` on layer `layer_of(k)`. The meshes of the
        /// crowd are `[mesh, mesh]`, the one mesh twice, so that only the layer
        /// of a unit differs.
        fn with_layers(
            n: Coord,
            settings: CrowdSettings,
            grouped: bool,
            layer_of: impl Fn(usize) -> u16,
        ) -> Self {
            let mesh = Terrain::new(p(0, 0), 1000, 40, 20)
                .unwrap()
                .generate(&Layer::new(500, 250))
                .unwrap();
            let mut crowd = Crowd::new(settings);
            let spots = lattice(n);
            let spec = AgentSpec {
                layer: 0,
                limits: crate::Kinematics::per_second(500, 5_000, 5_000, 10_000, 6_000, 20),
                weight: 1,
            };
            let units: Vec<AgentId> = spots
                .iter()
                .enumerate()
                .map(|(k, &spot)| {
                    let spec = AgentSpec {
                        layer: layer_of(k),
                        ..spec
                    };
                    crowd.add(spec, mesh.nearest(spot, 0).unwrap(), Angle::ZERO)
                })
                .collect();
            let mut scene = Self {
                mesh,
                crowd,
                units,
                spots,
                group: None,
                events: Vec::new(),
            };
            if grouped {
                let places: Vec<Location> = scene
                    .spots
                    .iter()
                    .map(|&spot| scene.mesh.nearest(spot, 0).unwrap())
                    .collect();
                let route = scene.mesh.find_path_toward(CENTRE, CENTRE, 500).unwrap();
                let group = scene
                    .crowd
                    .move_group(&[&scene.mesh, &scene.mesh], &scene.units, route, &places)
                    .unwrap();
                scene.group = Some(group);
                scene.run(10);
                assert!(
                    scene.events.contains(&Event::GroupArrived(group)),
                    "{:?}",
                    scene.events
                );
                assert!(scene.crowd.members(group).is_none());
                scene.events.clear();
            }
            for (&unit, &spot) in scene.units.iter().zip(&scene.spots) {
                assert_eq!(scene.crowd.home(unit), Some(spot));
            }
            scene
        }

        /// Puts unit `k` where it is 1100 mm outside the lattice, below the
        /// centre, as if it had been pushed there, and leaves its home as it
        /// was.
        fn push_out(&mut self, k: usize, n: Coord) {
            let to = p(CENTRE.x, CENTRE.y - 1100 * (n + 2));
            let at = self.mesh.nearest(to, 0).unwrap();
            let slot = self.crowd.slot(self.units[k]).unwrap();
            self.crowd.agents[slot].mover.place(at);
            self.crowd.agents[slot].walls_valid = false;
        }

        fn run(&mut self, ticks: u32) {
            let mut events = Vec::new();
            for _ in 0..ticks {
                self.crowd.tick(&[&self.mesh, &self.mesh], &mut events);
                self.events.extend(events.iter().copied());
            }
        }

        /// How many units stand within 200 mm of each spot.
        fn on_spots(&self) -> Vec<usize> {
            self.spots
                .iter()
                .map(|&spot| {
                    self.units
                        .iter()
                        .filter(|&&id| dist(self.crowd.agent(id).unwrap().at.point, spot) <= 200)
                        .count()
                })
                .collect()
        }

        fn homes(&self) -> Vec<Option<Point>> {
            self.units.iter().map(|&id| self.crowd.home(id)).collect()
        }

        fn places(&self) -> Vec<Point> {
            self.units
                .iter()
                .map(|&id| self.crowd.agent(id).unwrap().at.point)
                .collect()
        }
    }

    fn dist(a: Point, b: Point) -> i64 {
        crate::geom::dist(a, b)
    }

    /// Runs the scene for `ticks` ticks, and checks on every tick that no
    /// unit has swapped more than `cap` times since its home was set, and
    /// that each swap was between two units of which the one that asked was
    /// nearer to the other's home than to its own, and which were nearer to
    /// their homes together.
    /// Says how many times each unit's home changed, and in which tick the
    /// last change was.
    fn watch(scene: &mut Scene, ticks: u32, cap: u8) -> (Vec<u32>, u32) {
        let mut changes = vec![0; scene.units.len()];
        let mut last = 0;
        for tick in 0..ticks {
            let (homes, places) = (scene.homes(), scene.places());
            scene.run(1);
            let now = scene.homes();
            for (a, home) in now.iter().enumerate() {
                if *home == homes[a] {
                    continue;
                }
                changes[a] += 1;
                last = tick;
                // A swap: another unit's home before is this unit's home now,
                // and the other way round.
                let Some(b) = (0..a)
                    .find(|&b| now[b] == homes[a] && homes[b] == now[a] && now[b] != homes[b])
                else {
                    continue;
                };
                // The two walk on the same layer.
                assert_eq!(
                    scene.crowd.agents[a].spec.layer, scene.crowd.agents[b].spec.layer,
                    "tick {tick}: {a} and {b} swapped homes across layers"
                );
                let (home_a, home_b) = (homes[a].unwrap(), homes[b].unwrap());
                let (own_a, own_b) = (dist(places[a], home_a), dist(places[b], home_b));
                let (other_a, other_b) = (dist(places[a], home_b), dist(places[b], home_a));
                // The unit that asked is nearer to the other's home than to its
                // own.
                assert!(
                    other_a < own_a || other_b < own_b,
                    "tick {tick}: neither of {a} and {b} is nearer to the other's home"
                );
                assert!(
                    other_a * other_a + other_b * other_b < own_a * own_a + own_b * own_b,
                    "tick {tick}: the swap of {a} and {b} does not bring them nearer home"
                );
            }
            for agent in &scene.crowd.agents {
                assert!(agent.swaps <= cap, "tick {tick}: {} swaps", agent.swaps);
            }
        }
        (changes, last)
    }

    /// The homes of the units of `scene`, sorted, are the spots, one each.
    fn homes_are_the_spots(scene: &Scene) -> bool {
        let mut homes: Vec<Point> = scene.homes().into_iter().map(Option::unwrap).collect();
        let mut spots = scene.spots.clone();
        homes.sort_by_key(|point| (point.x, point.y));
        spots.sort_by_key(|point| (point.x, point.y));
        homes == spots
    }

    #[test]
    fn a_member_walled_out_of_its_spot_swaps_homes_and_every_spot_is_filled() {
        let mut scene = Scene::new(1, CrowdSettings::default(), true);
        scene.push_out(0, 1);
        // The state: the centre is empty, closed in by the other eight, and
        // its unit is outside with the centre for its home.
        assert_eq!(scene.on_spots(), [0, 1, 1, 1, 1, 1, 1, 1, 1]);
        assert_eq!(scene.crowd.home(scene.units[0]), Some(CENTRE));
        assert!(
            scene
                .units
                .iter()
                .all(|&id| scene.crowd.group_of(id).is_none())
        );
        // The unit cannot get in. It swaps with a unit that is next to it, and
        // that unit is walled in the same way, and swaps with another, which
        // goes into the centre: two swaps, and 113 ticks.
        let (changes, last) = watch(&mut scene, 600, 8);
        assert_eq!(scene.on_spots(), [1; 9]);
        assert!(homes_are_the_spots(&scene));
        assert_ne!(scene.crowd.home(scene.units[0]), Some(CENTRE));
        assert_eq!(changes.iter().sum::<u32>(), 4, "{changes:?}");
        assert!(last < 200, "the last change was in tick {last}");
        // Nothing was said of it: a unit that goes home keeps its status, and
        // swapping gives a unit no spot to ask for.
        assert!(scene.events.is_empty(), "{:?}", scene.events);
        for &id in &scene.units {
            assert_eq!(scene.crowd.agent(id).unwrap().status, Some(Status::Arrived));
            assert_eq!(scene.crowd.spot(id), None);
        }
    }

    #[test]
    fn with_no_swaps_the_unit_walled_out_gives_up_and_its_spot_stays_empty() {
        let settings = CrowdSettings {
            home_swaps: 0,
            ..CrowdSettings::default()
        };
        let mut scene = Scene::new(1, settings, true);
        scene.push_out(0, 1);
        let (changes, _) = watch(&mut scene, 800, 0);
        assert_eq!(scene.on_spots(), [0, 1, 1, 1, 1, 1, 1, 1, 1]);
        // It gave up once, at the place it was at, and the others kept theirs.
        assert_eq!(changes, [1, 0, 0, 0, 0, 0, 0, 0, 0]);
        let (home, at) = (scene.crowd.home(scene.units[0]).unwrap(), scene.places()[0]);
        assert!(dist(home, at) <= 300, "{home:?} {at:?}");
        assert!(scene.spots.iter().all(|&spot| dist(home, spot) > 800));
    }

    #[test]
    fn units_that_were_sent_alone_never_swap_homes() {
        // The same lattice and the same push, with no group: no unit has a
        // band, and the one that is walled out does what it does with no
        // swaps allowed.
        let mut scene = Scene::new(2, CrowdSettings::default(), false);
        assert!(scene.crowd.agents.iter().all(|agent| agent.band.is_none()));
        scene.push_out(0, 2);
        let (changes, _) = watch(&mut scene, 800, 0);
        let mut want = vec![0; 25];
        want[0] = 1;
        assert_eq!(changes, want);
        let mut on = vec![1; 25];
        on[0] = 0;
        assert_eq!(scene.on_spots(), on);
        assert!(scene.crowd.agents.iter().all(|agent| agent.swaps == 0));
    }

    #[test]
    fn a_chain_of_swaps_ends_and_no_unit_swaps_more_than_it_may() {
        // A lattice 5 across: the unit for the centre has to get past two
        // rows, and the hole is passed out to it through the second.
        for (cap, filled) in [(8, true), (1, false)] {
            let settings = CrowdSettings {
                home_swaps: cap,
                ..CrowdSettings::default()
            };
            let mut scene = Scene::new(2, settings, true);
            scene.push_out(0, 2);
            let (changes, last) = watch(&mut scene, 1500, cap);
            let _ = &changes;
            // It ended: the last change came well before the end of the run,
            // and then nothing moved.
            assert!(last < 1000, "cap {cap}: the last change was in tick {last}");
            let places = scene.places();
            scene.run(100);
            assert!(
                places
                    .iter()
                    .zip(scene.places())
                    .all(|(&before, after)| dist(before, after) <= 5),
                "cap {cap}: still moving at the end"
            );
            if filled {
                assert_eq!(scene.on_spots(), [1; 25]);
                assert!(homes_are_the_spots(&scene));
            } else {
                // With one swap the hole is passed once, and the unit it
                // reaches gives up: the centre stays empty, and no other
                // spot is.
                let on = scene.on_spots();
                assert_eq!(on[0], 0, "{on:?}");
                assert!(on[1..].iter().all(|&count| count == 1), "{on:?}");
            }
        }
    }

    #[test]
    fn nothing_swaps_while_the_group_is_still_walking() {
        // A tenth member has 38 m to go, so the group is not done for 200
        // ticks, and while it is the unit walled out keeps its home (it
        // would have given up in 60 ticks, and swapped in 20), and tries
        // again; the group gets there, and then the swap is made.
        let settings = CrowdSettings {
            home_patience: 60,
            ..CrowdSettings::default()
        };
        let mut scene = Scene::new(1, settings, false);
        let far = scene.crowd.add(
            AgentSpec {
                layer: 0,
                limits: crate::Kinematics::per_second(500, 5_000, 5_000, 10_000, 6_000, 20),
                weight: 1,
            },
            scene.mesh.nearest(p(39_000, 3000), 0).unwrap(),
            Angle::ZERO,
        );
        let mut members = scene.units.clone();
        members.push(far);
        let mut places: Vec<Location> = scene
            .spots
            .iter()
            .map(|&spot| scene.mesh.nearest(spot, 0).unwrap())
            .collect();
        places.push(scene.mesh.nearest(p(1000, 3000), 0).unwrap());
        let route = scene.mesh.find_path_toward(CENTRE, CENTRE, 500).unwrap();
        let group = scene
            .crowd
            .move_group(&[&scene.mesh], &members, route, &places)
            .unwrap();
        scene.run(5);
        scene.push_out(0, 1);
        let homes = scene.homes();
        let (changes, _) = watch(&mut scene, 120, 8);
        assert!(scene.crowd.members(group).is_some(), "the group was done");
        assert_eq!(changes, [0; 9]);
        assert_eq!(scene.homes(), homes);
        // The member out of its spot has not taken the place it is in either.
        assert_eq!(scene.crowd.home(scene.units[0]), Some(CENTRE));
        scene.run(400);
        assert!(scene.crowd.members(group).is_none());
        assert_eq!(scene.on_spots(), [1; 9]);
        assert!(homes_are_the_spots(&scene));
    }

    // ------------------------------------- a member that stops trying to go home
    //
    // A member of a group that is not done, whose patience runs out with no
    // mate of its group on its way, stops trying (see `Agent::stopped`).

    /// The lattice of 3 across, sent as a group with a tenth member whose spot
    /// a unit that stands firm is on. The nine arrive at once, and the tenth
    /// walks 38 m and reports `Stalled` beside the unit that stands, so the
    /// group is not done and no mate is on its way. Returns the scene, the
    /// group, the tenth member and the unit that stands.
    fn held_open() -> (Scene, GroupId, AgentId, AgentId) {
        let settings = CrowdSettings {
            home_patience: 60,
            ..CrowdSettings::default()
        };
        let mut scene = Scene::new(1, settings, false);
        let spec = AgentSpec {
            layer: 0,
            limits: crate::Kinematics::per_second(500, 5_000, 5_000, 10_000, 6_000, 20),
            weight: 1,
        };
        let start = scene.mesh.nearest(p(39_000, 3000), 0).unwrap();
        let far = scene.crowd.add(spec, start, Angle::ZERO);
        let spot = scene.mesh.nearest(p(1000, 3000), 0).unwrap();
        let stands = scene.crowd.add(spec, spot, Angle::ZERO);
        scene.crowd.set_firm(stands, true);
        let mut members = scene.units.clone();
        members.push(far);
        let mut places: Vec<Location> = scene
            .spots
            .iter()
            .map(|&spot| scene.mesh.nearest(spot, 0).unwrap())
            .collect();
        places.push(spot);
        let route = scene.mesh.find_path_toward(CENTRE, CENTRE, 500).unwrap();
        let group = scene
            .crowd
            .move_group(&[&scene.mesh], &members, route, &places)
            .unwrap();
        let mut ticks = 0;
        while !scene.events.contains(&Event::Stalled(far)) {
            assert!(ticks < 600, "the tenth member did not report");
            scene.run(1);
            ticks += 1;
        }
        scene.events.clear();
        (scene, group, far, stands)
    }

    /// Unit 0 of the scene is pushed out of its spot, and the scene is run
    /// until it has stopped trying to get back.
    fn push_out_until_it_stops(scene: &mut Scene) {
        scene.push_out(0, 1);
        let mut ticks = 0;
        while !scene.crowd.agents[0].stopped {
            assert!(ticks < 600, "the member did not stop trying");
            scene.run(1);
            ticks += 1;
        }
    }

    /// `held_open`, with unit 0 pushed out and stopped.
    fn stopped_in_an_open_group() -> (Scene, GroupId, AgentId, AgentId) {
        let (mut scene, group, far, stands) = held_open();
        push_out_until_it_stops(&mut scene);
        (scene, group, far, stands)
    }

    /// Unit 0 of the scene sets out for its home again, after the quiet ticks
    /// that any unit waits for, and then every spot is filled, by the swaps of
    /// homes that are made where no group is walking.
    fn tries_again_and_fills_the_hole(scene: &mut Scene) {
        let mut ticks = 0;
        while !scene.crowd.agents[0].homing {
            assert!(ticks <= 21, "it did not set out again");
            scene.run(1);
            ticks += 1;
        }
        watch(scene, 600, 8);
        assert_eq!(scene.on_spots(), [1; 9]);
        assert!(homes_are_the_spots(scene));
    }

    #[test]
    fn a_member_stops_trying_when_no_mate_of_its_group_is_on_its_way() {
        let (mut scene, group, far, _) = held_open();
        let unit = scene.units[0];
        assert_eq!(
            scene.crowd.agent(far).unwrap().status,
            Some(Status::Stalled)
        );
        // A unit of another group is on its way all along, well clear of the
        // lattice: it is no mate, and it keeps nobody trying.
        let start = scene.mesh.nearest(p(39_000, 17_000), 0).unwrap();
        let goal = scene.mesh.nearest(p(1000, 17_000), 0).unwrap();
        let spec = scene.crowd.agents[0].spec;
        let other = scene.crowd.add(spec, start, Angle::ZERO);
        let route = scene.mesh.find_path_between(start, goal).unwrap();
        scene
            .crowd
            .move_group(&[&scene.mesh], &[other], route, &[goal])
            .unwrap();
        push_out_until_it_stops(&mut scene);
        assert_eq!(
            scene.crowd.agent(other).unwrap().status,
            Some(Status::Moving)
        );
        scene.crowd.remove(other);
        assert_eq!(scene.crowd.home(unit), Some(CENTRE));
        assert_eq!(scene.crowd.spot(unit).map(|spot| spot.point), Some(CENTRE));
        // It stopped in the tick in which its patience ran out, and brakes to
        // a halt in the next; then it does not set out again, nor move.
        assert_eq!(scene.crowd.agents[0].home_idle, 60);
        scene.run(1);
        let at = scene.places()[0];
        for _ in 0..1000 {
            scene.run(1);
            assert!(!scene.crowd.agents[0].homing);
            assert_eq!(scene.places()[0], at);
        }
        assert!(scene.crowd.members(group).is_some(), "the group was done");
        assert_eq!(scene.crowd.home(unit), Some(CENTRE));
        assert!(scene.events.is_empty(), "{:?}", scene.events);
    }

    #[test]
    fn a_member_that_stopped_stays_stopped_while_a_mate_walks_and_tries_when_the_group_is_done() {
        let (mut scene, group, far, stands) = stopped_in_an_open_group();
        // The unit that stands goes, and the game puts the tenth member back
        // where it started and gives it a new route to its spot.
        scene.crowd.remove(stands);
        let start = scene.mesh.nearest(p(39_000, 3000), 0).unwrap();
        let spot = scene.crowd.spot(far).unwrap();
        scene.crowd.place(far, start);
        let route = scene.mesh.find_path_between(start, spot).unwrap();
        assert!(scene.crowd.set_member_route(far, route));
        let mut ticks = 0;
        while scene.crowd.members(group).is_some() {
            assert!(ticks < 600, "the group was not done");
            assert!(scene.crowd.agents[0].stopped && !scene.crowd.agents[0].homing);
            assert_eq!(scene.crowd.home(scene.units[0]), Some(CENTRE));
            scene.run(1);
            ticks += 1;
        }
        assert!(scene.events.contains(&Event::GroupArrived(group)));
        tries_again_and_fills_the_hole(&mut scene);
    }

    #[test]
    fn a_member_that_stopped_tries_again_when_its_group_is_ended_or_it_leaves_it() {
        // The group is ended by `disband`.
        let (mut scene, group, _, _) = stopped_in_an_open_group();
        assert!(scene.crowd.disband(group));
        scene.run(1);
        assert!(!scene.crowd.agents[0].stopped);
        tries_again_and_fills_the_hole(&mut scene);

        // The group is ended by `stop` of the one member that has not arrived:
        // the others have, so it is done in that tick.
        let (mut scene, group, far, _) = stopped_in_an_open_group();
        assert!(scene.crowd.stop(far));
        scene.run(1);
        assert_eq!(scene.events, [Event::GroupArrived(group)]);
        scene.run(1);
        assert!(!scene.crowd.agents[0].stopped);
        tries_again_and_fills_the_hole(&mut scene);

        // The unit leaves its group, with a route of its own to open ground
        // beyond the lattice. It is then a unit of no group and no band: it
        // arrives, is at home there, and goes back there when it is pushed off.
        let (mut scene, group, _, _) = stopped_in_an_open_group();
        let unit = scene.units[0];
        let from = scene.crowd.agent(unit).unwrap().at;
        let goal = scene.mesh.nearest(p(20_000, 17_000), 0).unwrap();
        let route = scene.mesh.find_path_between(from, goal).unwrap();
        assert!(scene.crowd.set_route(unit, Follow::new(route)));
        scene.run(1);
        assert!(!scene.crowd.agents[0].stopped);
        assert_eq!(scene.crowd.group_of(unit), None);
        scene.run(100);
        assert_eq!(scene.crowd.home(unit), Some(goal.point));
        let pushed = scene.mesh.nearest(p(20_000, 15_000), 0).unwrap();
        scene.crowd.agents[0].mover.place(pushed);
        scene.run(100);
        assert!(
            dist(scene.places()[0], goal.point) <= 100,
            "{:?}",
            scene.places()[0]
        );
        assert_eq!(scene.crowd.agents[0].swaps, 0);
        assert!(scene.crowd.members(group).is_some());
    }

    #[test]
    fn a_member_that_stopped_tries_again_when_the_game_places_it() {
        let (mut scene, group, _, _) = stopped_in_an_open_group();
        let unit = scene.units[0];
        let at = scene.crowd.agent(unit).unwrap().at;
        assert!(scene.crowd.place(unit, at));
        assert!(!scene.crowd.agents[0].stopped);
        // Where it is placed is its home. Pushed off it, it goes back.
        assert_eq!(scene.crowd.home(unit), Some(at.point));
        let pushed = scene
            .mesh
            .nearest(p(at.point.x, at.point.y + 3000), 0)
            .unwrap();
        scene.crowd.agents[0].mover.place(pushed);
        scene.run(100);
        assert!(
            dist(scene.places()[0], at.point) <= 100,
            "{:?}",
            scene.places()[0]
        );
        assert!(scene.crowd.members(group).is_some(), "the group was done");
    }

    #[test]
    fn a_member_that_stopped_tries_again_when_it_is_given_a_route_or_a_spot() {
        // A new route to its spot, which keeps it in its group.
        let (mut scene, group, _, _) = stopped_in_an_open_group();
        let unit = scene.units[0];
        let from = scene.crowd.agent(unit).unwrap().at;
        let spot = scene.crowd.spot(unit).unwrap();
        let route = scene.mesh.find_path_between(from, spot).unwrap();
        assert!(scene.crowd.set_member_route(unit, route));
        assert!(!scene.crowd.agents[0].stopped);
        assert_eq!(scene.crowd.group_of(unit), Some(group));

        // A swap of spots takes it as the mate. The tenth member is put 10 m
        // to the right of the centre with a new route to its spot, at the far
        // left, and the other eight stand firm, so that no other mate is
        // taken. The stopped member gets the spot at the far left, sets out for
        // it at once, and goes on doing so.
        let (mut scene, _, far, _) = stopped_in_an_open_group();
        for &id in &scene.units[1..] {
            scene.crowd.set_firm(id, true);
        }
        let place = scene.mesh.nearest(p(30_000, 10_000), 0).unwrap();
        let there = scene.crowd.spot(far).unwrap();
        scene.crowd.place(far, place);
        let route = scene.mesh.find_path_between(place, there).unwrap();
        assert!(scene.crowd.set_member_route(far, route));
        let slot = scene.crowd.slot(far).unwrap();
        assert!(ask(&mut scene, slot, true));
        assert_eq!(spot_of(&scene, 0), Some(there.point));
        assert!(!scene.crowd.agents[0].stopped && scene.crowd.agents[0].homing);
        let before = scene.places()[0];
        scene.run(5);
        assert!(scene.crowd.agents[0].homing);
        assert!(dist(scene.places()[0], there.point) < dist(before, there.point));
    }

    // -------------------------------- the count of a unit's patience
    //
    // Where a home is set by the crowd itself, and where it is not set at all:
    // the rest of the count is tested in the `homing` tests.

    #[test]
    fn a_member_that_rests_and_tries_again_has_its_whole_patience_each_time() {
        // As `nothing_swaps_while_the_group_is_still_walking`, with a tenth
        // member that is so slow that the unit walled out has time for several
        // tries while the group walks. Each is of 60 ticks or more, its
        // patience: the count of one try is not carried into the next.
        let settings = CrowdSettings {
            home_patience: 60,
            ..CrowdSettings::default()
        };
        let mut scene = Scene::new(1, settings, false);
        let far = scene.crowd.add(
            AgentSpec {
                layer: 0,
                limits: crate::Kinematics::per_second(500, 500, 5_000, 10_000, 6_000, 20),
                weight: 1,
            },
            scene.mesh.nearest(p(39_000, 3000), 0).unwrap(),
            Angle::ZERO,
        );
        let mut members = scene.units.clone();
        members.push(far);
        let mut places: Vec<Location> = scene
            .spots
            .iter()
            .map(|&spot| scene.mesh.nearest(spot, 0).unwrap())
            .collect();
        places.push(scene.mesh.nearest(p(1000, 3000), 0).unwrap());
        let route = scene.mesh.find_path_toward(CENTRE, CENTRE, 500).unwrap();
        let group = scene
            .crowd
            .move_group(&[&scene.mesh], &members, route, &places)
            .unwrap();
        scene.run(5);
        scene.push_out(0, 1);
        let (mut tries, mut walked) = (Vec::new(), 0);
        for _ in 0..600 {
            scene.run(1);
            if scene.crowd.agents[0].homing {
                walked += 1;
            } else if walked > 0 {
                tries.push(walked);
                walked = 0;
            }
        }
        assert!(scene.crowd.members(group).is_some(), "the group was done");
        assert!(tries.len() >= 3, "{tries:?}");
        assert!(tries.iter().all(|&ticks| ticks >= 60), "{tries:?}");
    }

    #[test]
    fn a_pairing_with_another_spot_ends_the_count_and_one_with_the_same_does_not() {
        let mut scene = Scene::new(1, CrowdSettings::default(), false);
        let first = scene.mesh.nearest(scene.spots[1], 0).unwrap();
        let second = scene.mesh.nearest(scene.spots[2], 0).unwrap();
        let agent = &mut scene.crowd.agents[0];
        agent.take_pair(&scene.mesh, Some(first));
        agent.start_count(1500);
        agent.take_pair(&scene.mesh, Some(first));
        assert_eq!(agent.home_from, Some(1500));
        agent.take_pair(&scene.mesh, Some(second));
        assert_eq!(agent.home_from, None);
    }

    #[test]
    fn a_swap_of_homes_ends_the_count_of_both_units() {
        // The unit that is pushed out of the centre swaps homes with the mate
        // below it: what either had counted was of walks to another home.
        let mut scene = Scene::new(1, CrowdSettings::default(), true);
        scene.push_out(0, 1);
        for agent in &mut scene.crowd.agents {
            agent.start_count(1500);
        }
        let settings = scene.crowd.settings;
        assert!(swap_with_mate(&settings, &mut scene.crowd.agents, 0));
        let ended: Vec<bool> = scene
            .crowd
            .agents
            .iter()
            .map(|agent| agent.home_from.is_none())
            .collect();
        assert!(ended[0]);
        assert_eq!(ended.iter().filter(|&&ended| ended).count(), 2);
    }

    #[test]
    fn a_mate_that_a_swap_of_spots_sends_off_counts_from_where_it_is() {
        // The second swap of
        // `a_member_that_stopped_tries_again_when_it_is_given_a_route_or_a_spot`:
        // the mate sets out in the tick of the swap, and its count begins
        // there, at its distance from the new spot.
        let (mut scene, _, far, _) = stopped_in_an_open_group();
        for &id in &scene.units[1..] {
            scene.crowd.set_firm(id, true);
        }
        let place = scene.mesh.nearest(p(30_000, 10_000), 0).unwrap();
        let there = scene.crowd.spot(far).unwrap();
        scene.crowd.place(far, place);
        let route = scene.mesh.find_path_between(place, there).unwrap();
        assert!(scene.crowd.set_member_route(far, route));
        let slot = scene.crowd.slot(far).unwrap();
        assert!(ask(&mut scene, slot, true));
        let mate = &scene.crowd.agents[0];
        assert!(mate.homing);
        let left = dist(mate.mover.at.point, there.point);
        assert!((mate.home_best - left).abs() <= 1, "{}", mate.home_best);
        assert_eq!(mate.home_from, Some(mate.home_best));
        assert_eq!(mate.home_idle, 0);
    }

    #[test]
    fn swapping_homes_is_the_same_in_every_run() {
        let mut one = Scene::new(2, CrowdSettings::default(), true);
        let mut other = Scene::new(2, CrowdSettings::default(), true);
        one.push_out(0, 2);
        other.push_out(0, 2);
        for _ in 0..800 {
            one.run(1);
            other.run(1);
            assert_eq!(one.homes(), other.homes());
            assert_eq!(one.places(), other.places());
        }
        assert_eq!(one.events, other.events);
    }

    /// Pushes unit 0 out of the lattice of 3 across and runs `scene` until its
    /// home changes (at most 300 ticks). Says the tick, the place that unit 0
    /// had at the start of that tick, and the other units whose homes changed
    /// in it.
    fn first_swap(scene: &mut Scene) -> (u32, Point, Vec<usize>) {
        scene.push_out(0, 1);
        for tick in 0..300 {
            let before = scene.homes();
            let place = scene.crowd.agents[0].mover.at.point;
            scene.run(1);
            let after = scene.homes();
            if after[0] != before[0] {
                let others = (1..before.len())
                    .filter(|&k| after[k] != before[k])
                    .collect();
                return (tick, place, others);
            }
        }
        panic!("the home of unit 0 did not change in 300 ticks");
    }

    #[test]
    fn a_unit_walled_out_swaps_homes_with_the_nearest_mate_of_its_own_layer() {
        // The lattice is 3 across and the units are numbered from the centre:
        // 0 for the centre, 1, 2 and 3 along the bottom, 4 and 5 at the sides,
        // 6, 7 and 8 along the top, 1100 mm apart. Unit 0 is put 3300 mm below
        // the centre with the centre for its home. It sets off for it, meets
        // unit 2 head on, keeps to the right, and at tick 72, 20 ticks after it
        // last got nearer, stands at (22234, 8763), outside the lattice's
        // lower right corner, beside unit 3, with no way in. It asks for a swap
        // there.
        //
        // Worked out by hand from there. Its own home, the centre, is 2554 mm
        // away. The homes it is nearer to than that are unit 3's, 1142 mm away,
        // unit 5's, 1678 mm, and unit 2's, 2238 mm; every other home is further
        // (unit 8's, the nearest of them, 2598 mm). Each of the three passes
        // the second test, that the two are nearer home together after the
        // swap (the squares of the distances, in square metres, 3.72, 4.03 and
        // 6.22 against 6.52). So the order of the mates is 3, 5, 2.
        //
        // The same scene four times, with different units on layer 1 and the
        // rest on layer 0 (the one mesh serves both, so only the layer
        // differs): with none, and with unit 2, the last of the three, it swaps
        // with unit 3; with unit 3 on layer 1 it takes the next mate of its
        // own layer, unit 5; with units 3 and 5 it takes unit 2.
        for (other, partner) in [(&[][..], 3), (&[2][..], 3), (&[3][..], 5), (&[3, 5][..], 2)] {
            let mut scene = Scene::with_layers(1, CrowdSettings::default(), true, |k| {
                u16::from(other.contains(&k))
            });
            let (tick, place, others) = first_swap(&mut scene);
            assert_eq!(tick, 72, "layer 1: {other:?}");
            assert!(dist(place, p(22_234, 8763)) <= 2, "{place:?}");
            assert_eq!(others, [partner], "layer 1: {other:?}");
            // Unit 0 has its partner's spot for its home, and the partner has
            // the centre.
            let (own, theirs) = (scene.units[0], scene.units[partner]);
            assert_eq!(scene.crowd.home(own), Some(scene.spots[partner]));
            assert_eq!(scene.crowd.home(theirs), Some(CENTRE));

            // The rest of the run: every swap is between units of one layer
            // (`watch` checks it), and every spot is filled in the end, with
            // each unit of layer 1 still on the home it had.
            watch(&mut scene, 600, 8);
            assert_eq!(scene.on_spots(), [1; 9], "layer 1: {other:?}");
            assert!(homes_are_the_spots(&scene));
            for &k in other {
                assert_eq!(scene.crowd.home(scene.units[k]), Some(scene.spots[k]));
            }
        }
    }

    #[test]
    fn a_unit_with_no_mate_on_its_layer_gives_up_as_a_unit_with_no_mate_does() {
        // Unit 0 is on layer 0 and the eight others, which are its band, are on
        // layer 1: no mate is a mate for it, so it cannot swap, and when it
        // gets no nearer home for 200 ticks it gives up and takes the place it
        // is at, as a unit that is allowed no swaps does (see
        // `with_no_swaps_the_unit_walled_out_gives_up_and_its_spot_stays_empty`):
        // it is the only home that changes, once, and the centre stays empty.
        let mut scene = Scene::with_layers(1, CrowdSettings::default(), true, |k| u16::from(k > 0));
        scene.push_out(0, 1);
        let homes = scene.homes();
        let (changes, last) = watch(&mut scene, 800, 8);
        assert_eq!(changes, [1, 0, 0, 0, 0, 0, 0, 0, 0]);
        assert_eq!(scene.homes()[1..], homes[1..]);
        assert!(scene.crowd.agents.iter().all(|agent| agent.swaps == 0));
        let (home, at) = (scene.crowd.home(scene.units[0]).unwrap(), scene.places()[0]);
        assert!(dist(home, at) <= 300, "{home:?} {at:?}");
        assert!(scene.spots.iter().all(|&spot| dist(home, spot) > 800));
        assert_eq!(scene.on_spots(), [0, 1, 1, 1, 1, 1, 1, 1, 1]);
        // And it did it just when a unit with swaps turned off does, in the
        // same tick and on the same place.
        let off = CrowdSettings {
            home_swaps: 0,
            ..CrowdSettings::default()
        };
        let mut none = Scene::new(1, off, true);
        none.push_out(0, 1);
        let (_, none_last) = watch(&mut none, 800, 0);
        assert_eq!(last, none_last);
        assert_eq!(
            scene.crowd.home(scene.units[0]),
            none.crowd.home(none.units[0])
        );
    }

    // ------------------------------------------------------ swapping spots
    //
    // A member of a group that is on its way swaps spots with a mate that has
    // arrived (see `CrowdSettings::spot_swap_after`). These test the swap
    // itself, on the lattice of `Scene`, 3 by 3: the group is sent to the spots
    // its units stand on, with unit 0 (whose spot is the centre) pushed out,
    // 3300 mm below it, and the group's route is the one point `CENTRE`; the
    // swap is asked for by a call of `swap_spots`, with no tick between, so that
    // the answer is the one the rule gives for the state it is in. The runs
    // of the whole group are in `tests/suite/groups.rs`.

    /// The 3 by 3 lattice sent as a group, with `spot_swap_after` as given, its
    /// unit `k` on layer `layer_of(k)`, and one tick run, in which the eight on
    /// their spots arrive: unit 0, 3300 mm below the centre, is on its way.
    fn walking_group(spot_swap_after: u32, layer_of: impl Fn(usize) -> u16) -> Scene {
        let mut settings = CrowdSettings {
            spot_swap_after,
            ..CrowdSettings::default()
        };
        // The corner of the route is the centre, and the units on spots 1100
        // or 1556 mm from it have to be within reach of it to pass it where
        // they stand.
        settings.follow.corner_reach = 2000;
        let mut scene = Scene::with_layers(1, settings, false, layer_of);
        scene.push_out(0, 1);
        let places: Vec<Location> = scene
            .spots
            .iter()
            .map(|&spot| scene.mesh.nearest(spot, 0).unwrap())
            .collect();
        let route = scene.mesh.find_path_toward(CENTRE, CENTRE, 500).unwrap();
        let routes = [(0, route.clone()), (1, route)];
        let group = scene
            .crowd
            .move_group_by_layer(&[&scene.mesh, &scene.mesh], &scene.units, &routes, &places)
            .unwrap();
        scene.group = Some(group);
        scene.run(1);
        let arrived = scene
            .events
            .iter()
            .filter(|event| matches!(event, Event::Arrived(_)))
            .count();
        assert_eq!(arrived, 8, "{:?}", scene.events);
        scene.events.clear();
        scene
    }

    /// Unit `k` of the scene asks to swap spots, as `update_routes` does, and
    /// is answered; and `swapped` is cleared in every unit as the next tick
    /// does, if `next_tick`.
    fn ask(scene: &mut Scene, k: usize, next_tick: bool) -> bool {
        let Scene { mesh, crowd, .. } = scene;
        let gap = FollowSettings::default().level_gap;
        let swapped = swap_spots(&mut crowd.agents, &[&*mesh, &*mesh], gap, k);
        if next_tick {
            for agent in &mut crowd.agents {
                agent.swapped = false;
            }
        }
        swapped
    }

    fn spot_of(scene: &Scene, k: usize) -> Option<Point> {
        scene.crowd.spot(scene.units[k]).map(|spot| spot.point)
    }

    #[test]
    fn a_member_that_swapped_spots_does_not_swap_back_and_the_mate_goes_at_once() {
        let mut scene = walking_group(20, |_| 0);
        // Unit 0 is on its way, at (20000, 6700), 3300 mm below the centre (a
        // tick has not moved it a millimetre); the other eight are on their
        // spots, at rest, and arrived. The mates' spots, nearest to unit 0
        // first, are those of unit 2, (20000, 8900), at 2200 mm, then unit 1
        // and unit 3, at 2460 mm. Unit 2's is the nearest, and passes the
        // test: the distances from the two to the spots they would have are
        // 2200 mm and 1100 mm, 6.05 million mm squared, against 3300 mm and
        // 0 now, 10.89 million.
        let before = scene.places()[0];
        assert_eq!(before, p(20_000, 6700));
        assert!(scene.crowd.agents[0].group.is_some());
        let mate_home = scene.crowd.home(scene.units[2]);
        assert_eq!(mate_home, Some(p(20_000, 8900)));
        assert!(!scene.crowd.agents[2].homing);
        assert!(ask(&mut scene, 0, false));
        assert_eq!(spot_of(&scene, 0), Some(p(20_000, 8900)));
        assert_eq!(spot_of(&scene, 2), Some(CENTRE));
        // The unit has the route to its new spot, and no home until it gets
        // there; the mate has the centre for its home, and is on its way to it
        // at once, as it sees it, and is still arrived.
        let agents = &scene.crowd.agents;
        assert_eq!(agents[0].home, None);
        assert_eq!(
            agents[0].follow.as_ref().unwrap().points().last(),
            Some(&p(20_000, 8900))
        );
        assert_eq!(agents[0].follow.as_ref().unwrap().status(), Status::Moving);
        assert_eq!(agents[2].home, Some(CENTRE));
        assert!(agents[2].homing);
        assert_eq!(agents[2].follow.as_ref().unwrap().status(), Status::Arrived);
        assert!(agents[0].swapped && agents[2].swapped);
        // Asked again in the same tick, it is not answered by the mate that
        // swapped (the next tick clears the mark), and no other will do:
        // unit 0 is nearer to its new spot, 2200 mm, than to any of the others.
        assert!(!ask(&mut scene, 0, true));
        assert_eq!(spot_of(&scene, 0), Some(p(20_000, 8900)));
        // Asked again in the next tick, it still does not swap back: with unit
        // 2 the two would stand 3300 mm and 0 mm from the spots they would
        // have, 10.89 million, where now they stand 2200 and 1100 mm from
        // theirs, 6.05 million. Nor does it swap with any other mate, whose
        // spots are further from it than its own.
        assert!(!ask(&mut scene, 0, true));
        assert_eq!(spot_of(&scene, 0), Some(p(20_000, 8900)));
        assert_eq!(spot_of(&scene, 2), Some(CENTRE));
        for k in [1, 3, 4, 5, 6, 7, 8] {
            assert_eq!(spot_of(&scene, k), Some(scene.spots[k]), "unit {k}");
        }
    }

    #[test]
    fn the_mate_is_of_the_group_and_the_layer_arrived_and_not_taken_already() {
        // From unit 0, at (20000, 6700), the spots of units 1 and 3,
        // (18900, 8900) and (21100, 8900), are each 6.05 million mm squared
        // away (1100 across and 2200 up), and unit 2's, (20000, 8900), 4.84
        // million. Each of the three passes the second test, that the two are
        // nearer to the spots they would have together than now (10.89 million
        // now, and 6.05 + 1.21 = 7.26 with unit 2, 6.05 + 2.42 = 8.47 with
        // unit 1 or 3). The mates of units 4 to 8 do not: the spot of unit 4,
        // (18900, 10000), is 12.10 million away, and 12.10 + 1.21 is more than
        // 10.89. So the order is 2, then 1 and 3, who are as near to it and as
        // far from where unit 0 stands, and so come in the order of their ids.
        // Unit 0 takes the first of them that is a mate:
        //
        // - with nothing in the way, unit 2;
        // - with unit 2 on layer 1, unit 1;
        // - with unit 2 in no group, unit 1: it is not taken, and says nothing
        //   (it has no spot, and keeps its home);
        // - with unit 2 swapped already in this tick, unit 1;
        // - with unit 2 not arrived (it is still on its way), unit 1;
        // - with unit 2 going home, unit 1;
        // - with units 1, 2 and 3 on layer 1, none: unit 0 does not swap, and
        //   nothing about it or any unit changes.
        type Make = fn(&mut Scene);
        let cases: [(&str, Make, Option<usize>); 7] = [
            ("nothing in the way", |_| {}, Some(2)),
            (
                "unit 2 on layer 1",
                |scene| scene.crowd.agents[2].spec.layer = 1,
                Some(1),
            ),
            (
                "unit 2 in no group",
                |scene| scene.crowd.agents[2].group = None,
                Some(1),
            ),
            (
                "unit 2 swapped already",
                |scene| scene.crowd.agents[2].swapped = true,
                Some(1),
            ),
            (
                "unit 2 on its way",
                |scene| {
                    scene.crowd.agents[2].follow =
                        Some(Follow::through(vec![p(20_000, 8900), CENTRE]))
                },
                Some(1),
            ),
            (
                "unit 2 going home",
                |scene| scene.crowd.agents[2].homing = true,
                Some(1),
            ),
            (
                "units 1, 2 and 3 on layer 1",
                |scene| {
                    for k in 1..=3 {
                        scene.crowd.agents[k].spec.layer = 1;
                    }
                },
                None,
            ),
        ];
        for (what, make, partner) in cases {
            let mut scene = walking_group(20, |_| 0);
            make(&mut scene);
            let spots: Vec<Option<Location>> =
                scene.units.iter().map(|&id| scene.crowd.spot(id)).collect();
            let homes = scene.homes();
            assert_eq!(ask(&mut scene, 0, false), partner.is_some(), "{what}");
            match partner {
                Some(k) => {
                    assert_eq!(spot_of(&scene, 0), Some(scene.spots[k]), "{what}");
                    assert_eq!(scene.crowd.home(scene.units[k]), Some(CENTRE), "{what}");
                    assert!(scene.crowd.agents[k].swapped, "{what}");
                    // Units that did not swap changed in nothing.
                    for j in (1..9).filter(|&j| j != k) {
                        assert_eq!(scene.homes()[j], homes[j], "{what}: unit {j}");
                        assert_eq!(
                            scene.crowd.spot(scene.units[j]),
                            spots[j],
                            "{what}: unit {j}"
                        );
                    }
                }
                None => {
                    assert_eq!(scene.homes(), homes, "{what}");
                    let now: Vec<Option<Location>> =
                        scene.units.iter().map(|&id| scene.crowd.spot(id)).collect();
                    assert_eq!(now, spots, "{what}");
                    assert!(scene.crowd.agents.iter().all(|agent| !agent.swapped));
                }
            }
        }
    }

    #[test]
    fn a_unit_in_no_group_or_with_no_spot_has_nobody_to_swap_with() {
        // Unit 0 as it is would swap with unit 2 (see the test above). In no
        // group, or with no spot, it swaps with nobody, and no unit changes.
        for (what, make) in [
            (
                "in no group",
                (|agent: &mut Agent| agent.group = None) as fn(&mut Agent),
            ),
            ("with no spot", |agent| agent.spot = None),
        ] {
            let mut scene = walking_group(20, |_| 0);
            make(&mut scene.crowd.agents[0]);
            let homes = scene.homes();
            assert!(!ask(&mut scene, 0, false), "{what}");
            assert!(
                scene.crowd.agents.iter().all(|agent| !agent.swapped),
                "{what}"
            );
            assert_eq!(scene.homes(), homes, "{what}");
            assert_eq!(spot_of(&scene, 2), Some(scene.spots[2]), "{what}");
        }
    }

    // ------------------------------------------------------ standing firm
    //
    // What the crowd keeps for a unit that was told to stand firm, and the
    // swaps that do not take it. What it does among other units is in
    // `tests/suite/firm.rs`.

    #[test]
    fn a_unit_stands_firm_only_at_rest_and_counts_the_ticks_it_has_rested() {
        // One unit, on the centre, added and not yet ticked.
        let mut scene = Scene::new(0, CrowdSettings::default(), false);
        let id = scene.units[0];
        assert_eq!(scene.crowd.agents[0].rested, 0);
        scene.run(5);
        assert_eq!(scene.crowd.agents[0].rested, 5);
        // Told at rest, it stands firm at once.
        assert!(!scene.crowd.agents[0].stands_firm());
        assert!(scene.crowd.set_firm(id, true));
        assert!(scene.crowd.agents[0].stands_firm());
        // Sent, it is on its way: it was told, but does not stand, and counts
        // nothing.
        let to = p(CENTRE.x + 3000, CENTRE.y);
        let route = scene.mesh.find_path_toward(CENTRE, to, 500).unwrap();
        assert!(scene.crowd.set_route(id, Follow::new(route)));
        assert!(scene.crowd.is_firm(id));
        assert!(!scene.crowd.agents[0].stands_firm());
        scene.run(1);
        assert_eq!(scene.crowd.agents[0].rested, 0);
        // It goes, arrives, and stands again, and counts from there.
        for _ in 0..100 {
            scene.run(1);
            if scene.events.contains(&Event::Arrived(id)) {
                break;
            }
            assert_eq!(scene.crowd.agents[0].rested, 0);
        }
        assert!(scene.events.contains(&Event::Arrived(id)));
        assert!(scene.crowd.agents[0].stands_firm());
        scene.run(3);
        assert_eq!(scene.crowd.agents[0].rested, 3);
        // Released, it goes on counting.
        assert!(scene.crowd.set_firm(id, false));
        assert!(!scene.crowd.agents[0].stands_firm());
        scene.run(1);
        assert_eq!(scene.crowd.agents[0].rested, 4);
    }

    #[test]
    fn a_unit_going_home_is_not_at_rest_until_it_is_told_to_stand_firm() {
        // One unit, pushed 2200 mm below its home: after `home_quiet` ticks it
        // goes, and a unit on its way home counts nothing. Told to stand firm,
        // it stops going, and counts again.
        let mut scene = Scene::new(0, CrowdSettings::default(), false);
        scene.push_out(0, 0);
        let quiet = scene.crowd.settings.home_quiet;
        scene.run(quiet + 5);
        assert!(scene.crowd.agents[0].homing);
        assert_eq!(scene.crowd.agents[0].rested, 0);
        assert!(scene.crowd.set_firm(scene.units[0], true));
        scene.run(1);
        assert!(!scene.crowd.agents[0].homing);
        assert_eq!(scene.crowd.agents[0].rested, 1);
        assert_eq!(scene.crowd.home(scene.units[0]), Some(CENTRE));
    }

    #[test]
    fn a_mate_that_stands_firm_is_not_taken_for_a_swap_of_homes() {
        // The scene of
        // `a_unit_walled_out_swaps_homes_with_the_nearest_mate_of_its_own_layer`,
        // where the order of the mates is 3, 5, 2. With unit 3 told to stand
        // firm it takes unit 5, and with units 3 and 5 it takes unit 2. A
        // unit that stands firm is not moved either: not by unit 0, which
        // cannot push it.
        for (firm, partner) in [(&[3][..], 5), (&[3, 5][..], 2)] {
            let mut scene = Scene::new(1, CrowdSettings::default(), true);
            for &k in firm {
                assert!(scene.crowd.set_firm(scene.units[k], true));
            }
            let (_, _, others) = first_swap(&mut scene);
            assert_eq!(others, [partner], "firm: {firm:?}");
            watch(&mut scene, 600, 8);
            for &k in firm {
                assert_eq!(scene.places()[k], scene.spots[k], "firm: {firm:?}");
                assert_eq!(scene.crowd.home(scene.units[k]), Some(scene.spots[k]));
                assert_eq!(scene.crowd.agents[k].swaps, 0, "firm: {firm:?}");
            }
        }
        // With all eight told, there is no mate: unit 0 gives up and takes the
        // place it is at, and no other home changes.
        let mut scene = Scene::new(1, CrowdSettings::default(), true);
        for k in 1..9 {
            assert!(scene.crowd.set_firm(scene.units[k], true));
        }
        scene.push_out(0, 1);
        let (changes, _) = watch(&mut scene, 800, 0);
        assert_eq!(changes, [1, 0, 0, 0, 0, 0, 0, 0, 0]);
        assert_eq!(scene.places()[1..], scene.spots[1..]);
        let (home, at) = (scene.crowd.home(scene.units[0]).unwrap(), scene.places()[0]);
        assert!(dist(home, at) <= 300, "{home:?} {at:?}");
    }

    #[test]
    fn a_mate_that_stands_firm_is_not_taken_for_a_swap_of_spots() {
        // The state of
        // `the_mate_is_of_the_group_and_the_layer_arrived_and_not_taken_already`,
        // where the order of the mates is 2, 1, 3. With unit 2 told to stand
        // firm unit 0 takes unit 1, and with units 1, 2 and 3 none.
        for (firm, partner) in [(&[2][..], Some(1)), (&[1, 2, 3][..], None)] {
            let mut scene = walking_group(20, |_| 0);
            for &k in firm {
                assert!(scene.crowd.set_firm(scene.units[k], true));
            }
            let homes = scene.homes();
            assert_eq!(ask(&mut scene, 0, false), partner.is_some(), "{firm:?}");
            for &k in firm {
                assert_eq!(spot_of(&scene, k), Some(scene.spots[k]), "{firm:?}");
                assert_eq!(scene.homes()[k], homes[k], "{firm:?}");
                assert!(!scene.crowd.agents[k].swapped, "{firm:?}");
            }
            match partner {
                Some(k) => assert_eq!(spot_of(&scene, 0), Some(scene.spots[k])),
                None => assert_eq!(scene.homes(), homes),
            }
        }
    }

    // ------------------------------------------------------------ sides
    //
    // What makes a unit stand to another. What it does among other units is in
    // `tests/suite/sides.rs`.

    #[test]
    fn a_unit_stands_to_another_side_only_at_rest_and_to_its_own_only_when_firm() {
        // A unit on the centre and one 4 m below it, both at rest on side 0.
        let mut scene = Scene::new(0, CrowdSettings::default(), false);
        let id = scene.units[0];
        let spec = scene.crowd.agents[0].spec;
        let below = scene.mesh.nearest(p(CENTRE.x, CENTRE.y - 4000), 0).unwrap();
        let other = scene.crowd.add(spec, below, Angle::ZERO);
        let stands = |crowd: &Crowd| {
            let (a, b) = (&crowd.agents[0], &crowd.agents[1]);
            (a.stands_to(b), b.stands_to(a))
        };
        assert_eq!(stands(&scene.crowd), (false, false));
        assert!(scene.crowd.set_side(other, 1));
        assert_eq!(stands(&scene.crowd), (true, true));
        // Going home it stands to nobody, and the other stands to it still.
        scene.push_out(0, 0);
        scene.run(scene.crowd.settings.home_quiet + 5);
        assert!(scene.crowd.agents[0].homing);
        assert_eq!(stands(&scene.crowd), (false, true));
        // Told to stand firm it does, to a unit of either side.
        assert!(scene.crowd.set_firm(id, true));
        assert_eq!(stands(&scene.crowd), (true, true));
        assert!(scene.crowd.set_side(other, 0));
        assert_eq!(stands(&scene.crowd), (true, false));
        // Sent, it is on its way, and stands to nobody, firm or not.
        assert!(scene.crowd.set_side(other, 1));
        let to = p(CENTRE.x + 3000, CENTRE.y);
        let from = scene.crowd.agent(id).unwrap().at.point;
        let route = scene.mesh.find_path_toward(from, to, 500).unwrap();
        assert!(scene.crowd.set_route(id, Follow::new(route)));
        assert_eq!(stands(&scene.crowd), (false, true));
    }

    #[test]
    fn the_others_read_how_long_each_unit_has_been_at_rest() {
        // What a unit at rest reads of one of another side, to tell whether to
        // keep it in view, is the count of the same tick as its own.
        let mut scene = Scene::new(0, CrowdSettings::default(), false);
        let spec = scene.crowd.agents[0].spec;
        scene.run(5);
        let below = scene.mesh.nearest(p(CENTRE.x, CENTRE.y - 4000), 0).unwrap();
        scene.crowd.add(spec, below, Angle::ZERO);
        scene.run(2);
        let agents = scene.crowd.agents.iter().map(|agent| agent.rested);
        let bodies = scene.crowd.scratch.bodies.iter().map(|body| body.rested);
        assert_eq!(agents.collect::<Vec<_>>(), [7, 2]);
        assert_eq!(bodies.collect::<Vec<_>>(), [7, 2]);
    }

    // ------------------------------------------------------------ taken places

    /// Whether a unit of `radius` put at `at` would overlap a unit of the
    /// scene that stands to `side`. A unit of the scene is 500 mm in radius.
    fn taken(scene: &Scene, at: Point, radius: Coord, side: u16) -> bool {
        let place = scene.mesh.nearest(at, 0).unwrap();
        scene.crowd.taken(&[&scene.mesh], 0, place, radius, side)
    }

    #[test]
    fn a_place_is_taken_by_a_unit_that_stands_to_the_side_asked_for() {
        let mut scene = Scene::new(0, CrowdSettings::default(), false);
        let id = scene.units[0];
        // At rest on side 0: for another side, and not for its own.
        assert!(!taken(&scene, CENTRE, 500, 0));
        assert!(taken(&scene, CENTRE, 500, 1));
        // Told to stand firm: for every side.
        assert!(scene.crowd.set_firm(id, true));
        assert!(taken(&scene, CENTRE, 500, 0));
        assert!(taken(&scene, CENTRE, 500, 1));
        // Released and on side 7: the numbers mean nothing else.
        assert!(scene.crowd.set_firm(id, false));
        assert!(scene.crowd.set_side(id, 7));
        assert!(taken(&scene, CENTRE, 500, 0));
        assert!(!taken(&scene, CENTRE, 500, 7));
    }

    #[test]
    fn a_unit_on_its_way_or_going_home_takes_no_place() {
        let mut scene = Scene::new(0, CrowdSettings::default(), false);
        let id = scene.units[0];
        let pushed = p(CENTRE.x, CENTRE.y - 2200);
        scene.push_out(0, 0);
        scene.run(1);
        // Waiting to go home it is at rest, and counts where it stands.
        assert!(scene.crowd.agents[0].waiting);
        assert!(taken(&scene, pushed, 500, 1));
        assert!(!taken(&scene, CENTRE, 500, 1));
        // Going home, it takes none.
        scene.run(scene.crowd.settings.home_quiet);
        assert!(scene.crowd.agents[0].homing);
        assert!(!taken(&scene, scene.places()[0], 500, 1));
        // Sent, it is on its way, and takes none, firm or not.
        let from = scene.places()[0];
        let goal = p(CENTRE.x + 3000, CENTRE.y);
        let route = scene.mesh.find_path_toward(from, goal, 500).unwrap();
        assert!(scene.crowd.set_route(id, Follow::new(route)));
        assert!(!taken(&scene, from, 500, 1));
        assert!(scene.crowd.set_firm(id, true));
        assert!(!taken(&scene, from, 500, 0));
        assert!(!taken(&scene, from, 500, 1));
        // Arrived, it is at rest again.
        scene.run(100);
        assert_eq!(scene.crowd.agent(id).unwrap().status, Some(Status::Arrived));
        assert!(scene.crowd.set_firm(id, false));
        assert!(taken(&scene, goal, 500, 1));
        assert!(!taken(&scene, goal, 500, 0));
    }

    #[test]
    fn a_place_is_taken_only_strictly_nearer_than_the_two_radii() {
        // The unit at the centre is 500 mm in radius and of side 0. What is
        // asked is for side 1, of a place `x` mm east and `y` mm north of it.
        let scene = Scene::new(0, CrowdSettings::default(), false);
        for (x, y, radius, expected) in [
            (1000, 0, 500, false),
            (999, 0, 500, true),
            (600, 800, 500, false),
            (600, 799, 500, true),
            // A smaller radius asked leaves less room round the unit.
            (900, 0, 400, false),
            (899, 0, 400, true),
            (500, 0, 0, false),
            (499, 0, 0, true),
            // Two radii that add to nothing overlap nowhere.
            (0, 0, -500, false),
        ] {
            let at = p(CENTRE.x + x, CENTRE.y + y);
            assert_eq!(
                taken(&scene, at, radius, 1),
                expected,
                "{x}, {y}, radius {radius}"
            );
        }
    }

    #[test]
    #[should_panic(expected = "taken needs the mesh of layer 1, but was given 1 meshes")]
    fn taken_needs_the_mesh_of_the_layer_of_the_place() {
        let scene = Scene::new(0, CrowdSettings::default(), false);
        let place = scene.mesh.nearest(CENTRE, 0).unwrap();
        scene.crowd.taken(&[&scene.mesh], 1, place, 500, 1);
    }

    #[test]
    #[should_panic(expected = "taken needs the mesh of layer 1, but was given 1 meshes")]
    fn taken_needs_the_mesh_of_a_unit_that_is_near_enough_to_overlap() {
        // The unit walks on layer 1. A place far from it needs no mesh of its
        // layer, and a place on it does.
        let scene = Scene::with_layers(0, CrowdSettings::default(), false, |_| 1);
        let far = scene.mesh.nearest(p(CENTRE.x + 5000, CENTRE.y), 0).unwrap();
        assert!(!scene.crowd.taken(&[&scene.mesh], 0, far, 500, 1));
        taken(&scene, CENTRE, 500, 1);
    }

    // ------------------------------------------------------------ covered homes
    //
    // A unit does not set out for a home that a unit which stands to it is on,
    // and stays on (see `home_covered` and `neighbours_and_quiet`). Unit 0 of a scene of one unit is pushed 2200 mm
    // below its home, the centre. All units are 1 m across and arrive within
    // 100 mm, so one whose centre is less than 900 mm from the home covers it.

    /// That scene, with a second unit at rest `off` mm east of the home, on
    /// the same side and not told to stand firm. Returns the scene and it.
    fn pushed_from_a_home_with_a_unit_by_it(
        settings: CrowdSettings,
        off: Coord,
    ) -> (Scene, AgentId) {
        let mut scene = Scene::new(0, settings, false);
        scene.push_out(0, 0);
        let spec = scene.crowd.agents[0].spec;
        let at = scene.mesh.nearest(p(CENTRE.x + off, CENTRE.y), 0).unwrap();
        let other = scene.crowd.add(spec, at, Angle::ZERO);
        (scene, other)
    }

    /// Runs the scene for `ticks` ticks, and checks on every one that unit 0
    /// waits, counts no quiet tick, does not set out, stays where it is, keeps
    /// the centre for its home and goes on counting the ticks it has been at
    /// rest.
    fn waits(scene: &mut Scene, ticks: u32) {
        let at = scene.places()[0];
        let rested = scene.crowd.agents[0].rested;
        for tick in 1..=ticks {
            scene.run(1);
            let unit = &scene.crowd.agents[0];
            assert!(unit.waiting && !unit.homing, "tick {tick}");
            assert_eq!(unit.quiet, 0, "tick {tick}");
            assert_eq!(unit.rested, rested + tick);
            assert_eq!(scene.crowd.home(scene.units[0]), Some(CENTRE));
            assert_eq!(scene.places()[0], at, "tick {tick}");
        }
    }

    /// The number of ticks, this one counted, until unit 0 is on its way home.
    fn sets_out(scene: &mut Scene) -> u32 {
        (1..=1000)
            .find(|_| {
                scene.run(1);
                scene.crowd.agents[0].homing
            })
            .expect("the unit does not set out")
    }

    #[test]
    fn a_unit_waits_while_a_firm_unit_of_its_side_is_on_its_home() {
        let (mut scene, other) = pushed_from_a_home_with_a_unit_by_it(CrowdSettings::default(), 0);
        assert!(scene.crowd.set_firm(other, true));
        waits(&mut scene, 1000);
    }

    #[test]
    fn a_unit_waits_while_a_unit_of_another_side_is_at_rest_on_its_home() {
        let (mut scene, other) = pushed_from_a_home_with_a_unit_by_it(CrowdSettings::default(), 0);
        assert!(scene.crowd.set_side(other, 1));
        waits(&mut scene, 1000);
    }

    #[test]
    fn a_unit_goes_home_when_its_home_is_free_again() {
        // A firm unit is on the home for 1000 ticks, and then is removed, or
        // is sent 19 m east. With it removed, the unit sets out after its 20
        // quiet ticks, on the 21st; sent away, the other keeps it waiting as
        // traffic while it is within 4 m, and it sets out on the 44th. Either
        // way it walks for 20 ticks and ends 32 mm from home. 0.10.0 in this
        // scene set out at once, gave up in tick 243 and took for its home the
        // place it was then at, 1.1 m from the old one, and stayed there.
        for (sent_away, expected) in [(false, 21), (true, 44)] {
            let (mut scene, other) =
                pushed_from_a_home_with_a_unit_by_it(CrowdSettings::default(), 0);
            assert!(scene.crowd.set_firm(other, true));
            waits(&mut scene, 1000);
            if sent_away {
                let goal = p(39_000, CENTRE.y);
                let route = scene.mesh.find_path_toward(CENTRE, goal, 500).unwrap();
                assert!(scene.crowd.set_route(other, Follow::new(route)));
            } else {
                assert!(scene.crowd.remove(other));
            }
            let set_out = sets_out(&mut scene);
            let mut walked = 0;
            while scene.crowd.agents[0].homing {
                assert!(walked < 300, "the unit does not get home");
                scene.run(1);
                walked += 1;
            }
            let left = dist(scene.places()[0], CENTRE);
            assert_eq!(
                (set_out, walked, left),
                (expected, 20, 32),
                "sent away: {sent_away}"
            );
            assert!(left <= i64::from(scene.crowd.settings.home_reach));
        }
    }

    #[test]
    fn a_unit_at_rest_of_its_own_side_that_is_not_firm_covers_no_home() {
        // It gives way to the unit that comes home, which sets out with no
        // more than its 20 quiet ticks.
        let (mut scene, _) = pushed_from_a_home_with_a_unit_by_it(CrowdSettings::default(), 0);
        assert_eq!(sets_out(&mut scene), 21);
    }

    #[test]
    fn a_unit_on_its_way_over_a_home_does_not_cover_it() {
        // With `home_quiet_reach` 0 the unit that passes is no traffic, so
        // that only cover could keep the other waiting. It walks 25 mm a tick
        // and is on the home, firm when it stops and of another side, on the
        // tick on which the other sets out.
        let settings = CrowdSettings {
            home_quiet_reach: 0,
            ..CrowdSettings::default()
        };
        let mut scene = Scene::new(0, settings, false);
        scene.push_out(0, 0);
        let spec = AgentSpec {
            layer: 0,
            limits: crate::Kinematics::per_second(500, 500, 5_000, 10_000, 6_000, 20),
            weight: 1,
        };
        let start = p(CENTRE.x - 500, CENTRE.y);
        let goal = p(39_000, CENTRE.y);
        let other = scene
            .crowd
            .add(spec, scene.mesh.nearest(start, 0).unwrap(), Angle::ZERO);
        assert!(scene.crowd.set_side(other, 1));
        assert!(scene.crowd.set_firm(other, true));
        let route = scene.mesh.find_path_toward(start, goal, 500).unwrap();
        assert!(scene.crowd.set_route(other, Follow::new(route)));
        assert_eq!(sets_out(&mut scene), 21);
        // 13 mm from the home, as measured.
        let over = dist(scene.crowd.agent(other).unwrap().at.point, CENTRE);
        assert!(over < 900, "{over} mm");
    }

    #[test]
    fn a_firm_unit_covers_a_home_only_by_more_than_arrive_reach() {
        // 900 mm from the home it overlaps a unit on the home by 100 mm, which
        // is `arrive_reach`: that unit can get within reach beside it, and
        // sets out. One millimetre nearer and it waits.
        let (mut scene, other) =
            pushed_from_a_home_with_a_unit_by_it(CrowdSettings::default(), 900);
        assert!(scene.crowd.set_firm(other, true));
        assert_eq!(sets_out(&mut scene), 21);
        let (mut scene, other) =
            pushed_from_a_home_with_a_unit_by_it(CrowdSettings::default(), 899);
        assert!(scene.crowd.set_firm(other, true));
        waits(&mut scene, 1000);
    }

    /// A unit at rest at each of `homes`, the first of which is the centre, on
    /// sides 0, 1 and so on, and then unit `k` put where unit `on[k]` is.
    fn units_put_on(homes: &[Point], on: &[usize]) -> Scene {
        let mut scene = Scene::new(0, CrowdSettings::default(), false);
        let spec = scene.crowd.agents[0].spec;
        for (side, &home) in (1..).zip(&homes[1..]) {
            let at = scene.mesh.nearest(home, 0).unwrap();
            let id = scene.crowd.add(spec, at, Angle::ZERO);
            assert!(scene.crowd.set_side(id, side));
        }
        scene.run(5);
        let places: Vec<Location> = scene.crowd.agents.iter().map(|a| a.mover.at).collect();
        for (agent, &k) in scene.crowd.agents.iter_mut().zip(on) {
            agent.mover.place(places[k]);
            agent.walls_valid = false;
        }
        scene
    }

    /// Runs the scene for 500 ticks. For each of its first `homes.len()` units,
    /// the first tick on which it was going home, 0 if it never was, and how
    /// far from that home it ends.
    fn go_home(scene: &mut Scene, homes: &[Point]) -> Vec<(u32, i64)> {
        let mut set_out = vec![0; homes.len()];
        for tick in 1..=500 {
            scene.run(1);
            for (first, agent) in set_out.iter_mut().zip(&scene.crowd.agents) {
                if agent.homing && *first == 0 {
                    *first = tick;
                }
            }
        }
        set_out
            .into_iter()
            .zip(scene.crowd.agents().zip(homes))
            .map(|(tick, ((_, unit), &home))| (tick, dist(unit.at.point, home)))
            .collect()
    }

    #[test]
    fn units_that_rest_on_each_others_homes_all_go_home() {
        // Units of two sides, 3 m apart, each on the other's home: each stands
        // to the other, and neither stays, as both wait to go. So neither home
        // is covered, and both set out after their 20 quiet ticks. Then three
        // units of three sides in a ring, each on the home of the next. The
        // ticks and the places are those of a crowd with no rule for covered
        // homes.
        let east = p(CENTRE.x + 3000, CENTRE.y);
        let north = p(CENTRE.x + 1500, CENTRE.y + 2600);
        let two = (vec![CENTRE, east], vec![1, 0], vec![(21, 3), (21, 0)]);
        let three = (
            vec![CENTRE, east, north],
            vec![1, 2, 0],
            vec![(21, 1), (21, 3), (21, 0)],
        );
        for (homes, on, expected) in [two, three] {
            let mut scene = units_put_on(&homes, &on);
            let home = go_home(&mut scene, &homes);
            assert_eq!(home, expected);
            let reach = i64::from(scene.crowd.settings.home_reach);
            assert!(home.iter().all(|&(_, left)| left <= reach));
        }
    }

    #[test]
    fn a_unit_under_one_whose_own_home_is_covered_waits_until_that_is_free() {
        // Unit 1, of another side, waits 3 m from its home on the home of unit
        // 0, and a firm unit is on the home of unit 1. So the home of unit 1 is
        // covered, unit 1 stays where it is, and the home of unit 0 is covered
        // too. With the firm unit gone neither home is, and both units set out
        // on the same tick.
        let homes = [CENTRE, p(CENTRE.x + 3000, CENTRE.y)];
        let mut scene = units_put_on(&homes, &[0, 0]);
        scene.push_out(0, 0);
        let spec = scene.crowd.agents[0].spec;
        let at = scene.mesh.nearest(homes[1], 0).unwrap();
        let firm = scene.crowd.add(spec, at, Angle::ZERO);
        assert!(scene.crowd.set_firm(firm, true));
        let places = |scene: &Scene| -> Vec<Point> {
            let units = scene.crowd.agents();
            units.map(|(_, unit)| unit.at.point).collect()
        };
        let before = places(&scene);
        for tick in 1..=1000 {
            scene.run(1);
            for (k, unit) in scene.crowd.agents.iter().enumerate().take(2) {
                assert!(unit.waiting && !unit.homing, "unit {k}, tick {tick}");
                assert_eq!(unit.quiet, 0, "unit {k}, tick {tick}");
            }
            assert_eq!(places(&scene), before, "tick {tick}");
        }
        assert!(scene.crowd.remove(firm));
        assert_eq!(go_home(&mut scene, &homes), [(21, 2), (21, 2)]);
    }

    #[test]
    fn the_grid_finds_the_points_round_any_place() {
        // 200 points scattered over 40 by 20 m, on both sides of the origin,
        // in cells of 3 m, and places over them, beyond them on every side and
        // far off.
        let mut seed = 1_u64;
        let mut next = |span: i64| {
            seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
            ((seed >> 33) % span as u64) as i64
        };
        let points: Vec<(i64, i64)> = (0..200)
            .map(|_| {
                let x = next(40_000_000) - 15_000_000;
                (x, next(20_000_000) - 5_000_000)
            })
            .collect();
        let side = 3_000_000;
        let mut grid = Grid::default();
        grid.build(&points, side);
        assert_eq!(grid.side, side);
        let low = (
            points.iter().map(|q| q.0).min().unwrap(),
            points.iter().map(|q| q.1).min().unwrap(),
        );
        let cell = |q: (i64, i64)| {
            (
                (q.1 - low.1).div_euclid(side),
                (q.0 - low.0).div_euclid(side),
            )
        };
        let mut places: Vec<(i64, i64)> = (0..60)
            .flat_map(|i| (0..40).map(move |j| (i, j)))
            .map(|(i, j)| (i * 1_300_000 - 35_000_000, j * 1_300_000 - 20_000_000))
            .collect();
        places.extend([(-1 << 40, 0), (1 << 40, 1 << 40), (0, -1 << 40), low]);
        places.extend(&points);
        let (mut outside, mut found) = (0, 0);
        for at in places {
            let mut visited = Vec::new();
            grid.around_point(at, |j| visited.push(j));
            // By brute force: the points whose cell is next to the place's,
            // row by row, and in ascending order in each cell.
            let (row, column) = cell(at);
            let mut expected: Vec<usize> = (0..points.len())
                .filter(|&j| {
                    let (r, c) = cell(points[j]);
                    (r - row).abs() <= 1 && (c - column).abs() <= 1
                })
                .collect();
            expected.sort_by_key(|&j| (cell(points[j]), j));
            assert_eq!(visited, expected, "round {at:?}");
            // So every point within a cell's width of the place is among them.
            for (j, q) in points.iter().enumerate() {
                if (q.0 - at.0).abs() <= side && (q.1 - at.1).abs() <= side {
                    assert!(visited.contains(&j), "round {at:?}: {q:?}");
                }
            }
            let inside = column >= 0 && column < grid.columns && row >= 0 && row < grid.rows;
            outside += usize::from(!inside);
            found += usize::from(!inside && !visited.is_empty());
        }
        // Places outside the grid's cells, some next to them.
        assert!(outside > 100 && found > 100, "{outside} {found}");
        // Round a point of the grid it is what `around` gives, and with no
        // points there is nothing round anywhere.
        for (i, &at) in points.iter().enumerate() {
            let (mut by_index, mut by_place) = (Vec::new(), Vec::new());
            grid.around(i, |j| by_index.push(j));
            grid.around_point(at, |j| by_place.push(j));
            assert_eq!(by_index, by_place);
        }
        grid.build(&[], side);
        grid.around_point((0, 0), |j| panic!("point {j} of none"));
    }

    // ------------------------------------------------------------ waiting

    /// A unit of radius 500 mm at (`x`, `y`) mm that steers for the point
    /// (`to_x`, `to_y`) mm, or is not on its way if `to` is `None`.
    fn body(x: i64, y: i64, to: Option<(i64, i64)>) -> Body {
        Body {
            at: (x * 1000, y * 1000),
            velocity: Velocity::ZERO,
            radius: 500,
            weight: 1,
            active: to.is_some(),
            homing: false,
            settled: false,
            height: None,
            wants: to.map(|(tx, ty)| ((tx - x) * 1000, (ty - y) * 1000)),
            side: 0,
            rested: 0,
            firm: false,
            getting_nowhere: false,
        }
    }

    /// Whether unit 0 of `bodies` is held up by unit 1, which is the only
    /// neighbour it has.
    fn held_by_the_other(bodies: &[Body]) -> bool {
        let (dx, dy) = (
            bodies[1].at.0 - bodies[0].at.0,
            bodies[1].at.1 - bodies[0].at.1,
        );
        held_up(bodies, 0, &[(dx * dx + dy * dy, 1)])
    }

    #[test]
    fn a_unit_ahead_that_is_on_its_way_and_goes_the_same_way_holds_a_unit_up() {
        // The unit at 0 steers for 10 m on; the other is 1 m ahead of it and
        // steers for 20 m on, so both go east.
        let ahead = [
            body(0, 0, Some((10_000, 0))),
            body(1000, 0, Some((20_000, 0))),
        ];
        assert!(held_by_the_other(&ahead));
        // The one behind is not held up by the one ahead, nor the other way
        // round: the unit at 0 is behind.
        let behind = [
            body(0, 0, Some((10_000, 0))),
            body(-1000, 0, Some((20_000, 0))),
        ];
        assert!(!held_by_the_other(&behind));
        // Going the same way is a quarter turn or less: it steers
        // north-east, an eighth of a turn off, and holds the unit up; due north,
        // a quarter turn off, it does not.
        let slant = [
            body(0, 0, Some((10_000, 0))),
            body(1000, 0, Some((11_000, 10_000))),
        ];
        assert!(held_by_the_other(&slant));
        let across = [
            body(0, 0, Some((10_000, 0))),
            body(1000, 0, Some((1000, 10_000))),
        ];
        assert!(!held_by_the_other(&across));
    }

    #[test]
    fn a_unit_that_meets_another_head_on_is_not_held_up_by_it() {
        // Each is ahead of the other, and on its way: they go opposite ways.
        let head_on = [
            body(0, 0, Some((10_000, 0))),
            body(1000, 0, Some((-10_000, 0))),
        ];
        assert!(!held_by_the_other(&head_on));
        let reversed = [head_on[1], head_on[0]];
        assert!(!held_by_the_other(&reversed));
        // A little off the line they are on, they still go against each
        // other, and a unit that has not turned all the way round still goes
        // against the unit ahead of it.
        let off = [
            body(0, 0, Some((10_000, 0))),
            body(1000, 0, Some((-10_000, 9_000))),
        ];
        assert!(!held_by_the_other(&off));
    }

    #[test]
    fn what_stands_still_is_not_what_tells_a_unit_going_its_way() {
        // Both are at rest at the head of a queue (the same places as above,
        // and no speed): the test reads only where their routes steer them.
        let queue = [
            body(0, 0, Some((10_000, 0))),
            body(1000, 0, Some((20_000, 0))),
        ];
        assert!(queue.iter().all(|b| b.velocity == Velocity::ZERO));
        assert!(held_by_the_other(&queue));
    }

    #[test]
    fn a_unit_that_is_not_on_its_way_holds_nothing_up() {
        // At rest (and so arrived, stalled, or standing), or going home: no
        // route is steering it, so it has no `wants`.
        let at_rest = [body(0, 0, Some((10_000, 0))), body(1000, 0, None)];
        assert!(!held_by_the_other(&at_rest));
        // And a unit that is not on its way is held up by nothing.
        let unrouted = [body(0, 0, None), body(1000, 0, Some((10_000, 0)))];
        assert!(!held_by_the_other(&unrouted));
    }

    #[test]
    fn a_unit_holds_another_up_within_twice_the_two_radii_and_not_beyond() {
        // Two radii of 500 mm: 2000 mm is the furthest, centre to centre.
        let at = |x| [body(0, 0, Some((10_000, 0))), body(x, 0, Some((20_000, 0)))];
        assert!(held_by_the_other(&at(2000)));
        assert!(!held_by_the_other(&at(2001)));
        // The test is made on micrometres: 2000 mm and 1 um is out.
        let mut bodies = at(2000);
        bodies[1].at.0 += 1;
        assert!(!held_by_the_other(&bodies));
    }

    #[test]
    fn a_unit_holds_another_up_when_it_is_in_the_way_and_not_when_it_is_beside_it() {
        // The unit at 0 steers for 10 m east. A unit 1000 mm ahead and 1000 mm
        // to one side (the two radii together) is just in the way; one that is
        // 1001 mm to the side is not.
        let at = |y| {
            [
                body(0, 0, Some((10_000, 0))),
                body(1000, y, Some((20_000, y))),
            ]
        };
        for y in [1000, -1000] {
            assert!(held_by_the_other(&at(y)), "{y}");
        }
        for y in [1001, -1001] {
            assert!(!held_by_the_other(&at(y)), "{y}");
        }
        // Level with it, or just behind, it is not ahead.
        let level = [
            body(0, 0, Some((10_000, 0))),
            body(0, 1000, Some((10_000, 1000))),
        ];
        assert!(!held_by_the_other(&level));
    }

    #[test]
    fn the_neighbours_are_looked_at_in_any_order() {
        // A unit held up by one of three neighbours is held up whichever
        // place that one has in the list.
        let bodies = [
            body(0, 0, Some((10_000, 0))),
            body(-1000, 0, Some((20_000, 0))),
            body(1000, 0, Some((-10_000, 0))),
            body(1500, 0, Some((20_000, 0))),
        ];
        let near = |order: [u32; 3]| {
            order.map(|j| {
                let (dx, dy) = (bodies[j as usize].at.0, bodies[j as usize].at.1);
                (dx * dx + dy * dy, j)
            })
        };
        for order in [[1, 2, 3], [3, 2, 1], [2, 1, 3], [2, 3, 1]] {
            assert!(held_up(&bodies, 0, &near(order)), "{order:?}");
        }
        // And by none of them if the one going its way is not among them.
        assert!(!held_up(&bodies, 0, &near([1, 2, 1])));
    }
}

#[cfg(test)]
mod levels_tests {
    //! Units on two levels, on scenes built by hand (a platform over a plaza,
    //! and a flyover: see [`crate::motion::tests`]), where what is looked at is
    //! private: the walls a unit fetches, whether it waits for home, goes, and
    //! is held up. A game cannot put a unit away from its home without giving
    //! it a new one, so these move a unit with the crowd's own `Mover`.

    use super::*;
    use crate::geom::dist;
    use crate::motion::tests::{flyover, platform};

    fn on(poly: u32, x: Coord, y: Coord) -> Location {
        Location {
            poly: PolyId(poly),
            point: Point::new(x, y),
        }
    }

    fn add(crowd: &mut Crowd, at: Location) -> AgentId {
        let spec = AgentSpec {
            layer: 0,
            limits: crate::Kinematics::per_second(1000, 5_000, 5_000, 10_000, 6_000, 20),
            weight: 1,
        };
        crowd.add(spec, at, Angle::ZERO)
    }

    /// Gives the unit a route from its place to `to`.
    fn send(crowd: &mut Crowd, mesh: &NavMesh, id: AgentId, to: Location) {
        let from = crowd.agent(id).unwrap().at;
        let path = mesh.find_path_between(from, to).unwrap();
        assert!(crowd.set_route(id, Follow::new(path)));
    }

    /// Puts a unit at `at` and leaves its home as it was.
    fn move_to(crowd: &mut Crowd, id: AgentId, at: Location) {
        let slot = crowd.slot(id).unwrap();
        crowd.agents[slot].mover.place(at);
        crowd.agents[slot].walls_valid = false;
    }

    #[test]
    fn a_unit_is_given_the_walls_of_its_own_level() {
        // From (17 m, 10 m) on the plaza, the ramp's sides are 1 m away on the
        // plan and 4.2 m over it, and the platform's walls are 6 m over it.
        let settings = CrowdSettings {
            wall_reach: 8_000,
            ..CrowdSettings::default()
        };
        let unit = on(3, 17_000, 10_000);
        let sides = [
            (Point::new(10_000, 9_000), Point::new(20_000, 9_000)),
            (Point::new(20_000, 11_000), Point::new(10_000, 11_000)),
        ];
        for with_heights in [true, false] {
            let mesh = platform(with_heights);
            let mut crowd = Crowd::new(settings);
            let id = add(&mut crowd, unit);
            send(&mut crowd, &mesh, id, on(3, 30_000, 10_000));
            crowd.tick(&[&mesh], &mut Vec::new());
            let walls = &crowd.agents[0].walls;
            let by_plan = mesh.walls_near(unit, 8_000);
            if with_heights {
                let mut by_level = Vec::new();
                mesh.walls_on_level_into(unit, 8_000, settings.follow.level_gap, &mut by_level);
                assert_eq!(walls, &by_level);
                assert!(sides.iter().all(|side| !walls.contains(side)), "{walls:?}");
                assert!(walls.len() < by_plan.len());
            } else {
                assert_eq!(walls, &by_plan);
                assert!(sides.iter().all(|side| walls.contains(side)), "{walls:?}");
            }
        }
    }

    #[test]
    fn a_unit_on_the_ramp_is_given_the_walls_of_the_ramp() {
        let settings = CrowdSettings {
            wall_reach: 8_000,
            ..CrowdSettings::default()
        };
        let mesh = platform(true);
        let mut crowd = Crowd::new(settings);
        let id = add(&mut crowd, on(4, 15_000, 10_000));
        send(&mut crowd, &mesh, id, on(4, 18_000, 10_000));
        crowd.tick(&[&mesh], &mut Vec::new());
        let walls = &crowd.agents[0].walls;
        assert!(walls.contains(&(Point::new(10_000, 9_000), Point::new(20_000, 9_000))));
        assert!(walls.contains(&(Point::new(20_000, 11_000), Point::new(10_000, 11_000))));
    }

    #[test]
    fn a_home_holds_on_its_level_only() {
        let settings = CrowdSettings::default();
        let mesh = platform(true);
        let home = on(5, 30_000, 10_000);
        let mut events = Vec::new();

        // Under its home, on the plaza under the platform, a unit is within
        // `home_reach` of it on the plan and 6 m below it. It is away from
        // home, and waits, and has no way up in sight, so it does not go.
        let mut crowd = Crowd::new(settings);
        let id = add(&mut crowd, home);
        move_to(&mut crowd, id, on(3, 30_000, 10_000));
        for _ in 0..300 {
            crowd.tick(&[&mesh], &mut events);
            let unit = &crowd.agents[0];
            assert!(unit.waiting && !unit.homing);
            assert_eq!(unit.home, Some(home.point));
            assert_eq!(unit.mover.at, on(3, 30_000, 10_000));
        }
        // It had all the quiet it needs.
        assert!(crowd.agents[0].quiet >= settings.home_quiet);
        assert_eq!(crowd.home(id), Some(home.point));

        // The same unit 6 m off on the platform goes home, and is home.
        move_to(&mut crowd, id, on(5, 24_000, 10_000));
        let mut went = false;
        for _ in 0..300 {
            crowd.tick(&[&mesh], &mut events);
            went |= crowd.agents[0].homing;
        }
        let unit = &crowd.agents[0];
        assert!(went && !unit.waiting && !unit.homing);
        assert!(dist(unit.mover.at.point, home.point) <= i64::from(settings.follow.arrive_reach));
        assert_eq!(unit.mover.at.poly, home.poly);

        // On a mesh with no heights the same two places are one place, and
        // a unit under its home is at home.
        let flat = platform(false);
        let mut crowd = Crowd::new(settings);
        let id = add(&mut crowd, home);
        move_to(&mut crowd, id, on(3, 30_000, 10_000));
        for _ in 0..50 {
            crowd.tick(&[&flat], &mut events);
            assert!(!crowd.agents[0].waiting && !crowd.agents[0].homing);
        }
        assert_eq!(crowd.agent(id).unwrap().at, on(3, 30_000, 10_000));
    }

    #[test]
    fn a_unit_on_another_level_takes_no_place() {
        // A unit at rest on the platform, asked about for another side, at its
        // own place and on the plaza 6 m under it, at the same point of the
        // plan.
        let (top, under) = (on(5, 30_000, 10_000), on(3, 30_000, 10_000));
        for (with_heights, level_gap, under_taken) in [
            (true, 2_000, false),
            // With a level gap of 6 m the two are one level, and a mesh with no
            // heights has one level.
            (true, 6_000, true),
            (false, 2_000, true),
        ] {
            let mesh = platform(with_heights);
            let mut settings = CrowdSettings::default();
            settings.follow.level_gap = level_gap;
            let mut crowd = Crowd::new(settings);
            add(&mut crowd, top);
            assert!(crowd.taken(&[&mesh], 0, top, 1000, 1));
            assert_eq!(
                crowd.taken(&[&mesh], 0, under, 1000, 1),
                under_taken,
                "heights: {with_heights}, gap {level_gap}"
            );
        }
    }

    /// The tick on which unit 0 of `crowd`, which is away from home, first
    /// goes home, or `None`.
    fn tick_it_goes(crowd: &mut Crowd, mesh: &NavMesh, ticks: usize) -> Option<usize> {
        let mut events = Vec::new();
        (0..ticks).find(|_| {
            crowd.tick(&[mesh], &mut events);
            crowd.agents[0].homing
        })
    }

    #[test]
    fn a_unit_waiting_for_home_goes_when_the_only_traffic_is_on_another_level() {
        // Unit 0 is 2 m from its home on the road under the deck. Unit 1
        // walks north along the deck, over it, and is within 4 m of it, on the
        // plan, for its first 30 ticks or so.
        let settings = CrowdSettings::default();
        let road_home = on(1, 30_000, 3_000);
        let start = |mesh: &NavMesh, over: bool| {
            let mut crowd = Crowd::new(settings);
            let waiting = add(&mut crowd, road_home);
            move_to(&mut crowd, waiting, on(1, 32_000, 3_000));
            let deck = add(&mut crowd, on(8, 30_000, 0));
            if over {
                send(&mut crowd, mesh, deck, on(8, 30_000, 25_000));
            }
            crowd
        };
        let mesh = flyover(true);
        let alone = tick_it_goes(&mut start(&mesh, false), &mesh, 200);
        let over = tick_it_goes(&mut start(&mesh, true), &mesh, 200);
        assert_eq!(alone, Some(settings.home_quiet as usize));
        assert_eq!(over, alone);
        // On a mesh with no heights it is kept waiting till the deck unit has
        // gone by, and then the 20 quiet ticks.
        let flat = flyover(false);
        let kept = tick_it_goes(&mut start(&flat, true), &flat, 200);
        assert!(kept.is_some_and(|tick| tick > 40), "{kept:?}");
    }

    #[test]
    fn a_firm_unit_on_a_deck_over_a_home_does_not_cover_it() {
        // Unit 0 is on the road under the deck, 2 m, 18 m or 25 m from its home,
        // and a unit that stands firm is on the deck, 20 m over the home. With
        // heights it is on another level than the home, however far off unit 0
        // is: unit 0 sets out after its 20 quiet ticks. With none the two places
        // are one, and unit 0 waits.
        let settings = CrowdSettings::default();
        for with_heights in [true, false] {
            for (poly, x) in [(1, 32_000), (0, 12_000), (0, 5_000)] {
                let mesh = flyover(with_heights);
                let mut crowd = Crowd::new(settings);
                let id = add(&mut crowd, on(1, 30_000, 3_000));
                move_to(&mut crowd, id, on(poly, x, 3_000));
                let above = add(&mut crowd, on(8, 30_000, 3_000));
                assert!(crowd.set_firm(above, true));
                let goes = tick_it_goes(&mut crowd, &mesh, 500);
                let expected = with_heights.then_some(settings.home_quiet as usize);
                assert_eq!(goes, expected, "heights: {with_heights}, from {x}");
            }
        }
    }

    #[test]
    fn a_unit_is_not_held_up_by_a_unit_ahead_of_it_on_another_level() {
        // Unit 0 walks east along the plaza from (20 m, 10 m); 2.5 m ahead of it
        // on the plan, a unit walks the same way on the platform over it, and
        // another does on the plaza.
        let settings = CrowdSettings {
            wait_ticks: 300,
            ..CrowdSettings::default()
        };
        let held = |mesh: &NavMesh, ahead: Location, goal: Location| {
            let mut crowd = Crowd::new(settings);
            let unit = add(&mut crowd, on(3, 20_000, 10_000));
            send(&mut crowd, mesh, unit, on(3, 39_000, 10_000));
            let other = add(&mut crowd, ahead);
            send(&mut crowd, mesh, other, goal);
            crowd.tick(&[mesh], &mut Vec::new());
            crowd.agents[0].held
        };
        let mesh = platform(true);
        let (over, level) = (on(5, 22_500, 10_000), on(3, 22_500, 10_000));
        assert!(!held(&mesh, over, on(5, 37_000, 10_000)));
        assert!(held(&mesh, level, on(3, 37_000, 10_000)));
        // With no heights, they are one level.
        let flat = platform(false);
        assert!(held(&flat, over, on(5, 37_000, 10_000)));
    }
}

#[cfg(test)]
mod beside_tests {
    //! [Arriving beside](crate::crowd#arriving-beside), one clause at a time.
    //! The unit that is asked has a top speed of 0, so that it stands where it
    //! is put, on its way, and reports on its sixth tick. All units are 1 m
    //! across unless said, and arrive within 100 mm.

    use super::*;
    use crate::motion::tests::platform;

    fn p(x: Coord, y: Coord) -> Point {
        Point::new(x, y)
    }

    fn settings(beside_reach: Coord) -> CrowdSettings {
        let base = CrowdSettings::default();
        CrowdSettings {
            beside_reach,
            follow: FollowSettings {
                stall_ticks: 5,
                ..base.follow
            },
            ..base
        }
    }

    /// Open ground, `side` mm square.
    pub(super) fn open(side: Coord) -> NavMesh {
        let corners = [p(0, 0), p(side, 0), p(side, side), p(0, side)];
        NavMesh::from_polygons(&corners, &[vec![0, 1, 2, 3]]).unwrap()
    }

    fn unit(crowd: &mut Crowd, at: Location, radius: Coord, top: u32) -> AgentId {
        let spec = AgentSpec {
            layer: 0,
            limits: crate::Kinematics::per_second(radius, top, 5_000, 10_000, 6_000, 20),
            weight: 1,
        };
        crowd.add(spec, at, Angle::ZERO)
    }

    /// A unit of radius 500 mm at `at` that cannot move.
    pub(super) fn still(crowd: &mut Crowd, mesh: &NavMesh, at: Point) -> AgentId {
        unit(crowd, mesh.nearest(at, 0).unwrap(), 500, 0)
    }

    pub(super) fn send(crowd: &mut Crowd, mesh: &NavMesh, id: AgentId, to: Point) {
        let from = crowd.agent(id).unwrap().at;
        let to = mesh.nearest(to, 0).unwrap();
        let path = mesh.find_path_between(from, to).unwrap();
        assert!(crowd.set_route(id, Follow::new(path)));
    }

    /// Runs the crowd until unit `id` says it has arrived or stalled, or 20
    /// ticks have gone.
    fn report(crowd: &mut Crowd, mesh: &NavMesh, id: AgentId) -> Option<Event> {
        let mut events = Vec::new();
        for _ in 0..20 {
            crowd.tick(&[mesh], &mut events);
            let mine = [Event::Arrived(id), Event::Stalled(id)];
            if let Some(&event) = events.iter().find(|event| mine.contains(event)) {
                return Some(event);
            }
        }
        None
    }

    /// What stands by the walk in a case.
    #[derive(Clone, Copy, Debug)]
    enum By {
        /// A unit with no route.
        Resting(Point),
        /// A unit on its way, which cannot move and is sent two ticks after
        /// the unit that is asked, so that it is still on its way then.
        Moving(Point),
        /// A unit that has said `Stalled`.
        Stalled(Point),
    }

    /// What a unit at (1 m, 10 m) on open ground says, sent 5 m east to
    /// (6 m, 10 m), with `others` by its walk.
    fn says(beside_reach: Coord, others: &[By]) -> &'static str {
        let mesh = open(20_000);
        let mut crowd = Crowd::new(settings(beside_reach));
        let mut moving = Vec::new();
        for &by in others {
            match by {
                By::Resting(at) => {
                    still(&mut crowd, &mesh, at);
                }
                By::Moving(at) => moving.push(still(&mut crowd, &mesh, at)),
                By::Stalled(at) => {
                    let id = still(&mut crowd, &mesh, at);
                    send(&mut crowd, &mesh, id, p(at.x, at.y + 5_000));
                    assert_eq!(report(&mut crowd, &mesh, id), Some(Event::Stalled(id)));
                }
            }
        }
        let asked = still(&mut crowd, &mesh, p(1_000, 10_000));
        send(&mut crowd, &mesh, asked, p(6_000, 10_000));
        let mut events = Vec::new();
        for _ in 0..2 {
            crowd.tick(&[&mesh], &mut events);
        }
        for id in moving {
            let at = crowd.agent(id).unwrap().at.point;
            send(&mut crowd, &mesh, id, p(at.x, at.y + 5_000));
        }
        match report(&mut crowd, &mesh, asked) {
            Some(Event::Arrived(_)) => {
                assert_eq!(crowd.home(asked), Some(p(6_000, 10_000)));
                let status = crowd.agent(asked).unwrap().status;
                assert_eq!(status, Some(Status::Arrived));
                "arrives"
            }
            Some(Event::Stalled(_)) => {
                assert_eq!(crowd.home(asked), None);
                "stalls"
            }
            other => panic!("{other:?}"),
        }
    }

    /// On the walk, 1 m short of the place.
    const AHEAD: Point = Point::new(5_000, 10_000);

    #[test]
    fn a_unit_arrives_beside_only_with_the_setting_on_and_within_its_reach() {
        let others = [By::Resting(AHEAD)];
        assert_eq!(says(0, &others), "stalls");
        assert_eq!(says(-1, &others), "stalls");
        // The place is 5000 mm off.
        assert_eq!(says(4_999, &others), "stalls");
        assert_eq!(says(5_000, &others), "arrives");
        assert_eq!(says(Coord::MAX, &others), "arrives");
    }

    #[test]
    fn a_unit_at_rest_ahead_within_the_two_radii_of_the_walk_holds_a_unit() {
        let cases = [
            (By::Resting(AHEAD), "arrives"),
            (By::Stalled(AHEAD), "arrives"),
            (By::Moving(AHEAD), "stalls"),
            // Beside the walk: the two radii together are 1000 mm.
            (By::Resting(p(3_000, 11_000)), "arrives"),
            (By::Resting(p(3_000, 11_001)), "stalls"),
            (By::Resting(p(3_000, 8_999)), "stalls"),
            // Behind the unit.
            (By::Resting(p(0, 10_000)), "stalls"),
            // Beyond the place: not on it from 900 mm, and in the way to
            // 1000 mm.
            (By::Resting(p(6_950, 10_000)), "arrives"),
            (By::Resting(p(7_000, 10_000)), "arrives"),
            (By::Resting(p(7_001, 10_000)), "stalls"),
        ];
        for (by, expected) in cases {
            assert_eq!(says(8_000, &[by]), expected, "{by:?}");
        }
        assert_eq!(says(8_000, &[]), "stalls");
    }

    #[test]
    fn the_nearest_unit_ahead_decides_and_not_one_behind_it() {
        let (near, far) = (p(3_000, 10_000), p(4_500, 10_000));
        let behind_a_moving_one = [By::Moving(near), By::Resting(far)];
        assert_eq!(says(8_000, &behind_a_moving_one), "stalls");
        let before_a_moving_one = [By::Resting(near), By::Moving(far)];
        assert_eq!(says(8_000, &before_a_moving_one), "arrives");
    }

    #[test]
    fn a_unit_at_rest_on_the_place_holds_it_whatever_is_ahead() {
        // The nearest unit ahead is on its way, so only the unit on the place
        // can hold: it is on it while nearer to it than the two radii together
        // less `arrive_reach`, 900 mm.
        let moving = By::Moving(p(3_000, 10_000));
        for (y, expected) in [(10_000, "arrives"), (10_899, "arrives"), (10_900, "stalls")] {
            let others = [moving, By::Resting(p(6_000, y))];
            assert_eq!(says(8_000, &others), expected, "{y}");
        }
        let on_it_and_moving = [moving, By::Moving(p(6_000, 10_000))];
        assert_eq!(says(8_000, &on_it_and_moving), "stalls");
    }

    #[test]
    fn a_unit_going_home_is_at_rest_to_the_rule() {
        // The other unit is moved from its home to the walk. It cannot move,
        // so it is still going home, on the walk, when the unit that is asked
        // reports.
        let mesh = open(20_000);
        let mut crowd = Crowd::new(CrowdSettings {
            home_quiet: 1,
            home_quiet_reach: 0,
            ..settings(8_000)
        });
        let other = still(&mut crowd, &mesh, p(15_000, 10_000));
        let slot = crowd.slot(other).unwrap();
        crowd.agents[slot]
            .mover
            .place(mesh.nearest(AHEAD, 0).unwrap());
        crowd.agents[slot].walls_valid = false;
        let asked = still(&mut crowd, &mesh, p(1_000, 10_000));
        send(&mut crowd, &mesh, asked, p(6_000, 10_000));
        let said = report(&mut crowd, &mesh, asked);
        assert!(crowd.agents[slot].homing);
        assert_eq!(said, Some(Event::Arrived(asked)));
    }

    #[test]
    fn a_unit_that_does_not_see_its_place_stalls() {
        // Ground the shape of a U: two arms 2 m wide and 4 m apart, joined at
        // the bottom.
        let corners = [
            p(0, 0),
            p(2_000, 0),
            p(2_000, 2_000),
            p(2_000, 6_000),
            p(0, 6_000),
            p(6_000, 0),
            p(6_000, 2_000),
            p(8_000, 0),
            p(8_000, 6_000),
            p(6_000, 6_000),
        ];
        let polygons: [&[u32]; 3] = [&[0, 1, 2, 3, 4], &[1, 5, 6, 2], &[5, 7, 8, 9, 6]];
        let mesh = NavMesh::from_polygons(&corners, &polygons).unwrap();
        // At both heights the place is 6 m east of the unit, with a unit on
        // it: at y = 5 m over the gap between the arms, at y = 1 m along the
        // bottom.
        for (y, expected) in [(5_000, "stalls"), (1_000, "arrives")] {
            let mut crowd = Crowd::new(settings(8_000));
            still(&mut crowd, &mesh, p(7_000, y));
            let asked = still(&mut crowd, &mesh, p(1_000, y));
            send(&mut crowd, &mesh, asked, p(7_000, y));
            let said = report(&mut crowd, &mesh, asked);
            let arrives = said == Some(Event::Arrived(asked));
            assert_eq!(if arrives { "arrives" } else { "stalls" }, expected);
        }
    }

    #[test]
    fn a_unit_on_another_level_holds_no_unit() {
        // Under the platform, on the plaza, the unit is 3 m from its place. A
        // unit at rest is on the platform, 6 m over the place, or 6 m over the
        // walk to it. With heights it holds nothing; with none, it does.
        let on = |poly, x| Location {
            poly: PolyId(poly),
            point: p(x, 10_000),
        };
        for over in [30_000, 28_500] {
            for (with_heights, arrives) in [(true, false), (false, true)] {
                let mesh = platform(with_heights);
                let mut crowd = Crowd::new(settings(8_000));
                unit(&mut crowd, on(5, over), 500, 0);
                let asked = unit(&mut crowd, on(3, 27_000), 500, 0);
                let path = mesh
                    .find_path_between(on(3, 27_000), on(3, 30_000))
                    .unwrap();
                assert!(crowd.set_route(asked, Follow::new(path)));
                let said = report(&mut crowd, &mesh, asked);
                let expected = if arrives {
                    Event::Arrived(asked)
                } else {
                    Event::Stalled(asked)
                };
                assert_eq!(said, Some(expected), "{over}, heights: {with_heights}");
            }
        }
        // On the plaza under it, the unit holds the place.
        let mesh = platform(true);
        let mut crowd = Crowd::new(settings(8_000));
        unit(&mut crowd, on(3, 30_000), 500, 0);
        let asked = unit(&mut crowd, on(3, 27_000), 500, 0);
        let path = mesh
            .find_path_between(on(3, 27_000), on(3, 30_000))
            .unwrap();
        assert!(crowd.set_route(asked, Follow::new(path)));
        assert_eq!(
            report(&mut crowd, &mesh, asked),
            Some(Event::Arrived(asked))
        );
    }

    #[test]
    fn the_order_of_the_units_does_not_change_who_arrives() {
        // Two units report in the same tick, sent to the same place: the one
        // behind has the other for the nearest unit ahead, which was on its
        // way at the start of the tick, and stalls, though that one has
        // arrived by its turn if it was added first.
        let mesh = open(20_000);
        let at = [p(1_000, 10_000), p(3_000, 10_000), p(4_500, 10_000)];
        let orders = [
            [0, 1, 2],
            [0, 2, 1],
            [1, 0, 2],
            [1, 2, 0],
            [2, 0, 1],
            [2, 1, 0],
        ];
        for order in orders {
            let mut crowd = Crowd::new(settings(8_000));
            let mut ids = [None; 3];
            for k in order {
                ids[k] = Some(still(&mut crowd, &mesh, at[k]));
            }
            let [behind, front, rests] = ids.map(Option::unwrap);
            for id in [behind, front] {
                send(&mut crowd, &mesh, id, p(6_000, 10_000));
            }
            let mut events = Vec::new();
            for _ in 0..6 {
                crowd.tick(&[&mesh], &mut events);
            }
            events.sort_by_key(|&event| match event {
                Event::Stalled(id) | Event::Arrived(id) => id,
                _ => panic!("{event:?}"),
            });
            let mut expected = [Event::Stalled(behind), Event::Arrived(front)];
            expected.sort_by_key(|&event| match event {
                Event::Stalled(id) | Event::Arrived(id) => id,
                _ => panic!("{event:?}"),
            });
            assert_eq!(events, expected, "{order:?}");
            assert_eq!(crowd.agent(rests).unwrap().status, None);
        }
    }

    #[test]
    fn a_unit_that_arrived_beside_goes_to_its_place_once_it_is_free() {
        // A lane 400 mm wide, so that units cannot pass. A unit that stands
        // firm is on the place, 6 m along it; the other walks up to it, stops
        // short of it, and 100 ticks of no progress later arrives beside it.
        let corners = [p(0, 0), p(20_000, 0), p(20_000, 400), p(0, 400)];
        let mesh = NavMesh::from_polygons(&corners, &[vec![0, 1, 2, 3]]).unwrap();
        let (start, place) = (p(1_000, 200), p(7_000, 200));
        let mut crowd = Crowd::new(CrowdSettings {
            beside_reach: 3_000,
            ..CrowdSettings::default()
        });
        let firm = unit(&mut crowd, mesh.nearest(place, 0).unwrap(), 500, 0);
        assert!(crowd.set_firm(firm, true));
        let id = unit(&mut crowd, mesh.nearest(start, 0).unwrap(), 500, 5_000);
        send(&mut crowd, &mesh, id, place);
        let mut events = Vec::new();
        let mut all = Vec::new();
        for _ in 0..600 {
            crowd.tick(&[&mesh], &mut events);
            all.extend(events.iter().copied());
        }
        let said: Vec<&Event> = all
            .iter()
            .filter(|event| !matches!(event, Event::Corner { .. }))
            .collect();
        assert_eq!(said, [&Event::Arrived(id)]);
        // It keeps its place for its home, which the other covers, and stands
        // where it arrived, 2.5 m short.
        assert_eq!(crowd.home(id), Some(place));
        let beside = crowd.agent(id).unwrap().at.point;
        assert_eq!(crate::geom::dist(beside, place), 2475);
        assert!(crowd.remove(firm));
        for _ in 0..100 {
            crowd.tick(&[&mesh], &mut events);
            assert!(events.is_empty(), "{events:?}");
        }
        let at = crowd.agent(id).unwrap().at.point;
        assert!(crate::geom::dist(at, place) <= 100, "{at:?}");
        assert_eq!(crowd.home(id), Some(place));
    }

    #[test]
    fn a_spot_swap_has_its_turn_before_a_unit_arrives_beside() {
        // A group of two: one on its spot, 2 m ahead of the other, whose spot
        // is 5 m ahead. When that one would stall they swap, and the one that
        // was in place goes for the far spot, where it cannot get. The member
        // then has the other on its new spot, and arrives beside it when it
        // would stall again.
        let mesh = open(20_000);
        let mut crowd = Crowd::new(CrowdSettings {
            spot_swap_after: 100,
            ..settings(8_000)
        });
        let member = still(&mut crowd, &mesh, p(1_000, 10_000));
        let mate = still(&mut crowd, &mesh, p(3_000, 10_000));
        let spots = [p(6_000, 10_000), p(3_000, 10_000)].map(|at| mesh.nearest(at, 0).unwrap());
        let route = mesh
            .find_path_toward(p(1_000, 10_000), p(3_000, 10_000), 500)
            .unwrap();
        let group = crowd
            .move_group(&[&mesh], &[member, mate], route, &spots)
            .unwrap();
        let mut events = Vec::new();
        let mut said = Vec::new();
        for tick in 1..=30 {
            crowd.tick(&[&mesh], &mut events);
            let events = events.iter().copied();
            let events = events.filter(|event| !matches!(event, Event::Corner { .. }));
            said.extend(events.map(|event| (tick, event)));
            // In tick 6 the member would stall, and swaps.
            let new = if tick < 6 { spots[0] } else { spots[1] };
            assert_eq!(crowd.spot(member).unwrap_or(spots[1]), new, "tick {tick}");
        }
        assert_eq!(
            said,
            [
                (1, Event::Arrived(mate)),
                (12, Event::Arrived(member)),
                (12, Event::GroupArrived(group)),
            ]
        );
        assert_eq!(crowd.home(member), Some(spots[1].point));
        assert_eq!(crowd.home(mate), Some(spots[0].point));
    }

    #[test]
    fn the_grid_finds_every_unit_that_can_hold_one() {
        // Crowds of 2 to 120 units, of radii from 100 mm to 1.5 m, scattered
        // over open ground, some at rest, some going home and most on their
        // way. For each unit of each that is on its way, the answer from the
        // grid is that from looking at every unit.
        let side = 40_000;
        let mesh = open(side);
        let meshes: &[&NavMesh] = &[&mesh];
        let mut seed = 7_u64;
        let mut next = |span: i64| {
            seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
            ((seed >> 33) % span as u64) as Coord
        };
        let (mut yes, mut no, mut some_far) = (0, 0, 0);
        for round in 0..400 {
            // Spread so that the units overlap here and there, and not in a
            // pile, which step 6 would push further than a cell.
            let units = 2 + next(119);
            let least = (3_000 * units.isqrt()).min(side - 1_000);
            let spread = least + next(i64::from(side - least));
            let mut crowd = Crowd::new(settings(1_000 + next(20_000)));
            let mut ids = Vec::new();
            for _ in 0..units {
                let at = mesh.nearest(p(next(i64::from(spread)), next(i64::from(spread))), 0);
                let radius = 100 + next(1_400);
                ids.push(unit(&mut crowd, at.unwrap(), radius, 0));
            }
            for &id in &ids {
                if next(4) > 0 {
                    let from = crowd.agent(id).unwrap().at.point;
                    let to = p(
                        (from.x + next(12_000) - 6_000).clamp(0, side),
                        (from.y + next(12_000) - 6_000).clamp(0, side),
                    );
                    send(&mut crowd, &mesh, id, to);
                }
            }
            let Crowd {
                settings,
                agents,
                scratch,
                ..
            } = &mut crowd;
            snapshot(settings, agents, scratch, meshes);
            for body in &mut scratch.bodies {
                body.homing = next(8) == 0;
            }
            let before: Vec<(i64, i64)> = agents.iter().map(|a| a.mover.exact()).collect();
            separate(settings, agents, scratch, meshes);
            // The pushes are less than a cell, which the answer leans on.
            for (agent, was) in agents.iter().zip(&before) {
                let now = agent.mover.exact();
                let pushed = (now.0 - was.0).abs().max((now.1 - was.1).abs());
                assert!(pushed <= scratch.grid.side, "round {round}: {pushed}");
            }
            for slot in 0..agents.len() {
                let reach = settings.beside_reach;
                let by_grid = arrives_beside(settings, reach, agents, scratch, meshes, slot);
                let by_all = arrives_beside_by_all(settings, reach, agents, scratch, meshes, slot);
                assert_eq!(by_grid, by_all, "round {round}, unit {slot}");
                if agents[slot].on_its_way() {
                    yes += u32::from(by_all);
                    no += u32::from(!by_all);
                    some_far += u32::from(scratch.grid.columns > 6 && by_all);
                }
            }
        }
        // Many answers of each sort, and many in grids of more cells than one
        // box covers.
        assert!(
            yes > 1_000 && no > 1_000 && some_far > 500,
            "{yes} {no} {some_far}"
        );
    }
}

#[cfg(test)]
mod retry_tests {
    //! [Trying again](crate::crowd#trying-again), one clause at a time. A unit
    //! with a top speed of 0 stands where it is put, on its way, and would
    //! report on the sixth tick after it is given a route. All units are 1 m
    //! across.

    use super::*;
    use crate::ObstacleKind;
    use crate::motion::tests::platform;

    fn p(x: Coord, y: Coord) -> Point {
        Point::new(x, y)
    }

    fn settings(retries: u32, retry_cap: u32) -> CrowdSettings {
        let base = CrowdSettings::default();
        CrowdSettings {
            retries,
            retry_cap,
            follow: FollowSettings {
                stall_ticks: 5,
                ..base.follow
            },
            ..base
        }
    }

    /// Open ground, 20 m square.
    fn open() -> NavMesh {
        let corners = [p(0, 0), p(20_000, 0), p(20_000, 20_000), p(0, 20_000)];
        NavMesh::from_polygons(&corners, &[vec![0, 1, 2, 3]]).unwrap()
    }

    fn unit(crowd: &mut Crowd, at: Location, top: u32) -> AgentId {
        let spec = AgentSpec {
            layer: 0,
            limits: crate::Kinematics::per_second(500, top, 5_000, 10_000, 6_000, 20),
            weight: 1,
        };
        crowd.add(spec, at, Angle::ZERO)
    }

    fn agent(crowd: &Crowd, id: AgentId) -> &Agent {
        &crowd.agents[crowd.slot(id).unwrap()]
    }

    /// Gives the unit a route from its place to `to`.
    fn send(crowd: &mut Crowd, mesh: &NavMesh, id: AgentId, to: Point) {
        let from = crowd.agent(id).unwrap().at;
        let to = mesh.nearest(to, 0).unwrap();
        let path = mesh.find_path_between(from, to).unwrap();
        assert!(crowd.set_route(id, Follow::new(path)));
    }

    /// A unit that cannot move, at (1 m, `y`), sent 5 m east.
    fn walker(crowd: &mut Crowd, mesh: &NavMesh, y: Coord) -> AgentId {
        let id = unit(crowd, mesh.nearest(p(1_000, y), 0).unwrap(), 0);
        send(crowd, mesh, id, p(6_000, y));
        id
    }

    /// Runs one tick, and gives what was said but the corners.
    fn tick(crowd: &mut Crowd, mesh: &NavMesh) -> Vec<Event> {
        let mut events = Vec::new();
        crowd.tick(&[mesh], &mut events);
        events.retain(|event| !matches!(event, Event::Corner { .. }));
        events
    }

    /// Runs `ticks` ticks, and gives what was said, with the tick of each.
    fn said(crowd: &mut Crowd, mesh: &NavMesh, ticks: u64) -> Vec<(u64, Event)> {
        let mut all = Vec::new();
        for _ in 0..ticks {
            let events = tick(crowd, mesh);
            let now = crowd.tick_count();
            all.extend(events.into_iter().map(|event| (now, event)));
        }
        all
    }

    /// Cuts the ground from side to side at x from 3.5 to 4 m.
    fn cut(mesh: &mut NavMesh, crowd: &mut Crowd) {
        let wall = [p(3_500, 0), p(4_000, 0), p(4_000, 20_000), p(3_500, 20_000)];
        mesh.add_obstacle(&wall, ObstacleKind::Blocked).unwrap();
        crowd.obstacles_changed();
    }

    #[test]
    fn it_is_off_by_default_and_a_unit_reports_at_once() {
        let default = CrowdSettings::default();
        assert_eq!((default.retries, default.retry_cap), (0, 0));
        let mesh = open();
        let mut crowd = Crowd::new(settings(0, 0));
        let id = walker(&mut crowd, &mesh, 10_000);
        assert_eq!(said(&mut crowd, &mesh, 30), [(6, Event::Stalled(id))]);
    }

    #[test]
    fn a_unit_that_stalls_gets_a_route_and_reports_after_as_many_as_retries() {
        let mesh = open();
        let mut crowd = Crowd::new(settings(3, 0));
        let id = walker(&mut crowd, &mesh, 10_000);
        for tick in 1..24 {
            assert_eq!(self::tick(&mut crowd, &mesh), [], "tick {tick}");
            // A route in ticks 6, 12 and 18, and none other.
            assert_eq!(agent(&crowd, id).tries, tick / 6);
            assert_eq!(crowd.agent(id).unwrap().status, Some(Status::Moving));
            assert_eq!(crowd.home(id), None);
        }
        assert_eq!(said(&mut crowd, &mesh, 100), [(24, Event::Stalled(id))]);
        assert_eq!(crowd.agent(id).unwrap().status, Some(Status::Stalled));
    }

    #[test]
    fn a_route_of_the_game_starts_the_count_again() {
        // With both of its two routes used, 12 ticks in, the game gives its
        // own, and the unit reports 18 ticks later: after two more.
        let mesh = open();
        let spot = mesh.nearest(p(6_000, 10_000), 0).unwrap();
        let route = mesh.find_path(p(1_000, 10_000), spot.point, 500).unwrap();
        for order in 0..4 {
            let mut crowd = Crowd::new(settings(2, 0));
            let id = walker(&mut crowd, &mesh, 10_000);
            if order > 0 {
                let group = crowd.move_group(&[&mesh], &[id], route.clone(), &[spot]);
                group.unwrap();
            }
            assert_eq!(said(&mut crowd, &mesh, 12), [], "order {order}");
            assert_eq!(agent(&crowd, id).tries, 2);
            match order {
                0 => send(&mut crowd, &mesh, id, spot.point),
                1 => {
                    let group = crowd.move_group(&[&mesh], &[id], route.clone(), &[spot]);
                    group.unwrap();
                }
                2 => {
                    let by_layer = [(0, route.clone())];
                    let group = crowd.move_group_by_layer(&[&mesh], &[id], &by_layer, &[spot]);
                    group.unwrap();
                }
                _ => assert!(crowd.set_member_route(id, route.clone())),
            }
            assert_eq!(agent(&crowd, id).tries, 0);
            let all = said(&mut crowd, &mesh, 40);
            assert_eq!(all, [(30, Event::Stalled(id))], "order {order}");
        }
    }

    #[test]
    fn with_no_way_to_its_place_a_unit_reports_at_once() {
        // The ground is cut, or a building is laid on the place, before the
        // unit would report: a unit in no group and a member.
        for member in [false, true] {
            for built in [false, true] {
                let mut mesh = open();
                let mut crowd = Crowd::new(settings(3, 0));
                let id = walker(&mut crowd, &mesh, 10_000);
                if member {
                    let spot = mesh.nearest(p(6_000, 10_000), 0).unwrap();
                    let route = mesh.find_path(p(1_000, 10_000), spot.point, 500).unwrap();
                    crowd.move_group(&[&mesh], &[id], route, &[spot]).unwrap();
                }
                if built {
                    let house = [
                        p(5_000, 9_000),
                        p(7_000, 9_000),
                        p(7_000, 11_000),
                        p(5_000, 11_000),
                    ];
                    mesh.add_obstacle(&house, ObstacleKind::Blocked).unwrap();
                    crowd.obstacles_changed();
                } else {
                    cut(&mut mesh, &mut crowd);
                }
                let all = said(&mut crowd, &mesh, 30);
                assert_eq!(all.len(), 1, "{member} {built}: {all:?}");
                assert!(all[0].0 <= 6, "{all:?}");
                assert!(matches!(all[0].1, Event::Stalled(_) | Event::NeedsRoute(_)));
                assert_eq!(agent(&crowd, id).tries, 0);
            }
        }
    }

    #[test]
    fn a_unit_that_has_lost_its_route_gets_one_to_where_it_was_going() {
        // A wall from y 0 to 15 m. The unit is put west of it, far from its
        // route, which is all east of it.
        let mut mesh = open();
        let wall = [p(8_000, 0), p(8_500, 0), p(8_500, 15_000), p(8_000, 15_000)];
        mesh.add_obstacle(&wall, ObstacleKind::Blocked).unwrap();
        let (start, end) = (p(10_000, 5_000), p(15_000, 5_000));
        for retries in [0, 1] {
            // It moves, so it has the default time to make progress in.
            let mut crowd = Crowd::new(CrowdSettings {
                retries,
                ..CrowdSettings::default()
            });
            let id = unit(&mut crowd, mesh.nearest(start, 0).unwrap(), 5_000);
            send(&mut crowd, &mesh, id, end);
            let slot = crowd.slot(id).unwrap();
            let west = mesh.nearest(p(2_000, 5_000), 0).unwrap();
            crowd.agents[slot].mover.place(west);
            crowd.agents[slot].walls_valid = false;
            let all = said(&mut crowd, &mesh, 400);
            if retries == 0 {
                assert_eq!(all.len(), 1, "{all:?}");
                assert_eq!(all[0].1, Event::NeedsRoute(id));
                continue;
            }
            assert_eq!(all.len(), 1, "{all:?}");
            assert_eq!(all[0].1, Event::Arrived(id));
            assert_eq!(crowd.home(id), Some(end));
            assert_eq!(agent(&crowd, id).tries, 1);
            let at = crowd.agent(id).unwrap().at.point;
            assert!(crate::geom::dist(at, end) <= 100, "{at:?}");
        }
    }

    #[test]
    fn a_member_keeps_its_group_and_its_speed_and_the_group_is_done() {
        // A lane 400 mm wide, so that units cannot pass, with a unit that
        // stands firm in it for the first 100 ticks. The members would report
        // there, and do not.
        let corners = [p(0, 0), p(20_000, 0), p(20_000, 400), p(0, 400)];
        let mesh = NavMesh::from_polygons(&corners, &[vec![0, 1, 2, 3]]).unwrap();
        let at = |x| mesh.nearest(p(x, 200), 0).unwrap();
        let mut crowd = Crowd::new(CrowdSettings {
            follow: FollowSettings {
                stall_ticks: 20,
                ..FollowSettings::default()
            },
            retries: 20,
            ..CrowdSettings::default()
        });
        let firm = unit(&mut crowd, at(7_000), 0);
        assert!(crowd.set_firm(firm, true));
        let slow = unit(&mut crowd, at(1_000), 3_000);
        let fast = unit(&mut crowd, at(2_500), 5_000);
        let spots = [at(12_000), at(14_000)];
        let route = mesh.find_path(p(1_000, 200), p(13_000, 200), 500).unwrap();
        let group = crowd
            .move_group(&[&mesh], &[slow, fast], route, &spots)
            .unwrap();
        assert_eq!(said(&mut crowd, &mesh, 100), []);
        let speed = agent(&crowd, slow).spec.limits.top_speed;
        for (id, spot) in [(slow, spots[0]), (fast, spots[1])] {
            assert!(agent(&crowd, id).tries > 0, "{id:?}");
            assert_eq!(crowd.group_of(id), Some(group));
            assert_eq!(crowd.spot(id), Some(spot));
            assert_eq!(agent(&crowd, id).cap, speed);
        }
        assert!(crowd.remove(firm));
        let all = said(&mut crowd, &mesh, 400);
        assert_eq!(all.len(), 3, "{all:?}");
        for event in [
            Event::Arrived(slow),
            Event::Arrived(fast),
            Event::GroupArrived(group),
        ] {
            assert!(all.iter().any(|&(_, said)| said == event), "{all:?}");
        }
    }

    #[test]
    fn on_a_mesh_with_heights_a_unit_is_sent_to_its_place_on_its_level() {
        // One on the plaza sent up to the platform, and one on the platform
        // sent down to the plaza, to (30 m, 10 m), which is on both.
        let mesh = platform(true);
        let on = |poly, x, y| Location {
            poly: PolyId(poly),
            point: p(x, y),
        };
        let cases = [
            (on(3, 17_000, 10_000), on(5, 30_000, 10_000), 6_000),
            (on(5, 24_000, 10_000), on(3, 30_000, 10_000), 0),
        ];
        for (start, goal, height) in cases {
            let mut crowd = Crowd::new(settings(1, 0));
            let id = unit(&mut crowd, start, 0);
            let path = mesh.find_path_between(start, goal).unwrap();
            assert!(crowd.set_route(id, Follow::new(path)));
            assert_eq!(said(&mut crowd, &mesh, 6), []);
            let follow = agent(&crowd, id).follow.as_ref().unwrap();
            assert_eq!(agent(&crowd, id).tries, 1);
            assert_eq!(follow.points().last(), Some(&goal.point));
            assert_eq!(follow.heights().last(), Some(&height), "{goal:?}");
        }
    }

    #[test]
    fn over_the_cap_units_wait_their_turn_in_the_order_of_their_ids() {
        // Four units would report in tick 6. Each then gets its one route in
        // its turn, and reports in the sixth tick after it.
        let mesh = open();
        for (cap, turns) in [(1, [6, 7, 8, 9]), (2, [6, 6, 7, 7]), (4, [6; 4])] {
            let mut crowd = Crowd::new(settings(1, cap));
            let ids: Vec<AgentId> = (0..4)
                .map(|k| walker(&mut crowd, &mesh, 5_000 + 3_000 * k))
                .collect();
            let mut all = Vec::new();
            for tick in 1..=20_u64 {
                all.extend(self::tick(&mut crowd, &mesh).into_iter().map(|e| (tick, e)));
                for (&id, turn) in ids.iter().zip(turns) {
                    let waits = tick >= 6 && tick < turn;
                    assert_eq!(agent(&crowd, id).queued, waits, "{id:?} at {tick}");
                    if waits {
                        let status = crowd.agent(id).unwrap().status;
                        assert_eq!(status, Some(Status::Stalled));
                        assert_eq!(crowd.home(id), None);
                        assert!(!agent(&crowd, id).on_its_way());
                    }
                }
            }
            let expected: Vec<(u64, Event)> = ids
                .iter()
                .zip(turns)
                .map(|(&id, turn)| (turn + 6, Event::Stalled(id)))
                .collect();
            assert_eq!(all, expected, "cap {cap}");
        }

        // A unit of a lower id that would report later goes before one of a
        // higher id that waits.
        let mut crowd = Crowd::new(settings(1, 1));
        let late = unit(&mut crowd, mesh.nearest(p(1_000, 5_000), 0).unwrap(), 0);
        let first = walker(&mut crowd, &mesh, 8_000);
        let other = walker(&mut crowd, &mesh, 11_000);
        assert_eq!(said(&mut crowd, &mesh, 1), []);
        send(&mut crowd, &mesh, late, p(6_000, 5_000));
        assert_eq!(said(&mut crowd, &mesh, 5), []);
        // Tick 6: `first` is served, and `other` waits.
        assert!(agent(&crowd, other).queued);
        assert_eq!(said(&mut crowd, &mesh, 1), []);
        // Tick 7: `late` is served, and `other` waits on.
        assert_eq!(agent(&crowd, late).tries, 1);
        assert!(agent(&crowd, other).queued);
        assert_eq!(said(&mut crowd, &mesh, 1), []);
        assert!(!agent(&crowd, other).queued);
        assert_eq!(agent(&crowd, first).tries, 1);
    }

    /// What the game may do to a unit that waits for its turn.
    #[derive(Clone, Copy, Debug)]
    enum Call {
        Stop,
        Remove,
        Route,
        MemberRoute,
        Group,
        GroupByLayer,
        Place,
        Disband,
        Firm,
        Cut,
    }

    #[test]
    fn what_each_call_does_to_a_unit_that_waits() {
        for call in [
            Call::Stop,
            Call::Remove,
            Call::Route,
            Call::MemberRoute,
            Call::Group,
            Call::GroupByLayer,
            Call::Place,
            Call::Disband,
            Call::Firm,
            Call::Cut,
        ] {
            // Two members of a group would report in tick 6: the first has its
            // turn then, and the second waits, and has it in tick 7.
            let mut mesh = open();
            let mut crowd = Crowd::new(settings(1, 1));
            let first = walker(&mut crowd, &mesh, 8_000);
            let id = walker(&mut crowd, &mesh, 12_000);
            let spots = [p(6_000, 8_000), p(6_000, 12_000)].map(|at| mesh.nearest(at, 0).unwrap());
            let route = mesh
                .find_path(p(1_000, 8_000), p(6_000, 8_000), 500)
                .unwrap();
            let group = crowd
                .move_group(&[&mesh], &[first, id], route, &spots)
                .unwrap();
            // Each straight to its spot, so that both would report in tick 6.
            let own = mesh
                .find_path(p(1_000, 12_000), spots[1].point, 500)
                .unwrap();
            assert!(crowd.set_member_route(id, own.clone()));
            assert_eq!(said(&mut crowd, &mesh, 6), [], "{call:?}");
            assert!(agent(&crowd, id).queued, "{call:?}");
            assert_eq!(agent(&crowd, id).tries, 0);

            let from = crowd.agent(id).unwrap().at;
            let back = mesh.find_path_between(from, spots[1]).unwrap();
            let elsewhere = mesh.nearest(p(1_000, 16_000), 0).unwrap();
            match call {
                Call::Stop => assert!(crowd.stop(id)),
                Call::Remove => assert!(crowd.remove(id)),
                Call::Route => assert!(crowd.set_route(id, Follow::new(back))),
                Call::MemberRoute => assert!(crowd.set_member_route(id, back)),
                Call::Group => {
                    let group = crowd.move_group(&[&mesh], &[id], own, &[spots[1]]);
                    group.unwrap();
                }
                Call::GroupByLayer => {
                    let by_layer = [(0, own)];
                    let group = crowd.move_group_by_layer(&[&mesh], &[id], &by_layer, &[spots[1]]);
                    group.unwrap();
                }
                Call::Place => assert!(crowd.place(id, elsewhere)),
                Call::Disband => assert!(crowd.disband(group)),
                Call::Firm => assert!(crowd.set_firm(id, true)),
                Call::Cut => cut(&mut mesh, &mut crowd),
            }

            let events = tick(&mut crowd, &mesh);
            match call {
                // No route, ever.
                Call::Stop => {
                    assert_eq!(events, []);
                    // The other unit's report is all that is said.
                    let all = said(&mut crowd, &mesh, 30);
                    assert_eq!(all, [(12, Event::Stalled(first))]);
                    assert_eq!(crowd.agent(id).unwrap().status, None);
                    assert!(!agent(&crowd, id).queued);
                }
                Call::Remove => {
                    assert_eq!(events, []);
                    assert!(crowd.agent(id).is_none());
                }
                // A route of the game: the wait is over and the count is 0.
                Call::Route | Call::MemberRoute | Call::Group | Call::GroupByLayer => {
                    assert_eq!(events, [], "{call:?}");
                    assert!(!agent(&crowd, id).queued);
                    assert_eq!(agent(&crowd, id).tries, 0, "{call:?}");
                    assert_eq!(crowd.agent(id).unwrap().status, Some(Status::Moving));
                    // It would report six ticks after the route, gets its one
                    // route then, and reports six ticks after that.
                    let all = said(&mut crowd, &mesh, 20);
                    let mine: Vec<u64> = all
                        .iter()
                        .filter(|&&(_, event)| event == Event::Stalled(id))
                        .map(|&(tick, _)| tick)
                        .collect();
                    assert_eq!(mine, [18], "{call:?}");
                }
                // It waits on, and is tried from where it was put.
                Call::Place => {
                    assert_eq!(events, []);
                    assert!(!agent(&crowd, id).queued);
                    assert_eq!(agent(&crowd, id).tries, 1);
                    let follow = agent(&crowd, id).follow.as_ref().unwrap();
                    assert_eq!(follow.points()[0], elsewhere.point);
                    assert_eq!(follow.points().last(), Some(&spots[1].point));
                    assert_eq!(crowd.home(id), None);
                }
                // It waits on, as a unit in no group, and keeps its place.
                Call::Disband => {
                    assert_eq!(events, []);
                    assert_eq!(crowd.group_of(id), None);
                    assert_eq!(agent(&crowd, id).tries, 1);
                    let follow = agent(&crowd, id).follow.as_ref().unwrap();
                    assert_eq!(follow.points().last(), Some(&spots[1].point));
                    assert_eq!(agent(&crowd, id).band, None);
                }
                // It waits standing firm, and sets out at its turn.
                Call::Firm => {
                    assert_eq!(events, []);
                    assert_eq!(agent(&crowd, id).tries, 1);
                    assert_eq!(crowd.agent(id).unwrap().status, Some(Status::Moving));
                    assert!(agent(&crowd, id).firm && !agent(&crowd, id).stands_firm());
                }
                // No way at its turn: it reports then.
                Call::Cut => {
                    assert_eq!(events, [Event::Stalled(id)]);
                    assert!(!agent(&crowd, id).queued);
                    assert_eq!(agent(&crowd, id).tries, 0);
                }
            }
        }
    }

    #[test]
    fn set_member_route_refuses_a_unit_in_no_group_which_waits_on() {
        let mesh = open();
        let mut crowd = Crowd::new(settings(1, 1));
        let _first = walker(&mut crowd, &mesh, 8_000);
        let id = walker(&mut crowd, &mesh, 12_000);
        assert_eq!(said(&mut crowd, &mesh, 6), []);
        let route = mesh
            .find_path(p(1_000, 12_000), p(6_000, 12_000), 500)
            .unwrap();
        assert!(!crowd.set_member_route(id, route));
        assert!(agent(&crowd, id).queued);
    }

    #[test]
    fn arriving_beside_has_its_turn_before_a_route_is_given() {
        // A unit at rest 1 m short of the place holds the other off it.
        let mesh = open();
        let mut crowd = Crowd::new(CrowdSettings {
            beside_reach: 8_000,
            ..settings(3, 0)
        });
        let rests = unit(&mut crowd, mesh.nearest(p(5_000, 10_000), 0).unwrap(), 0);
        let id = walker(&mut crowd, &mesh, 10_000);
        assert_eq!(said(&mut crowd, &mesh, 30), [(6, Event::Arrived(id))]);
        assert_eq!(agent(&crowd, id).tries, 0);
        assert_eq!(crowd.agent(rests).unwrap().status, None);
    }

    #[test]
    fn a_swap_of_spots_has_its_turn_before_a_route_is_given() {
        // A group of two: one on its spot, 2 m ahead of the other, whose spot
        // is 5 m ahead. In tick 6 that one would report, and swaps spots. In
        // tick 12, with its spot the mate's old place and the mate at rest
        // ahead of it, it would report again and there is no one to swap with:
        // it gets a route.
        let mesh = open();
        let mut crowd = Crowd::new(CrowdSettings {
            spot_swap_after: 100,
            ..settings(1, 0)
        });
        let member = unit(&mut crowd, mesh.nearest(p(1_000, 10_000), 0).unwrap(), 0);
        let mate = unit(&mut crowd, mesh.nearest(p(3_000, 10_000), 0).unwrap(), 0);
        let spots = [p(6_000, 10_000), p(3_000, 10_000)].map(|at| mesh.nearest(at, 0).unwrap());
        let route = mesh
            .find_path(p(1_000, 10_000), p(3_000, 10_000), 500)
            .unwrap();
        crowd
            .move_group(&[&mesh], &[member, mate], route, &spots)
            .unwrap();
        assert_eq!(said(&mut crowd, &mesh, 11), [(1, Event::Arrived(mate))]);
        assert_eq!(crowd.spot(member), Some(spots[1]));
        assert_eq!(agent(&crowd, member).tries, 0);
        assert_eq!(said(&mut crowd, &mesh, 1), []);
        assert_eq!(agent(&crowd, member).tries, 1);
        assert_eq!(said(&mut crowd, &mesh, 6), [(18, Event::Stalled(member))]);
    }
}

#[cfg(test)]
mod closing_tests {
    //! [Closing up](crate::crowd#closing-up), one clause at a time. A group is
    //! done at once: its members are put where a test wants them and told that
    //! they have arrived, which leaves them as an arrival does, at rest with
    //! their spots for homes. The units are 1 m across unless a test says
    //! otherwise, on open ground 40 m by 20 m.

    use super::tests::{CENTRE, lattice};
    use super::*;
    use crate::ObstacleKind;

    fn p(x: Coord, y: Coord) -> Point {
        Point::new(x, y)
    }

    fn open() -> NavMesh {
        let corners = [p(0, 0), p(40_000, 0), p(40_000, 20_000), p(0, 20_000)];
        NavMesh::from_polygons(&corners, &[vec![0, 1, 2, 3]]).unwrap()
    }

    fn settings(every: u32, times: u32) -> CrowdSettings {
        CrowdSettings {
            close_up_every: every,
            close_up_times: times,
            ..CrowdSettings::default()
        }
    }

    /// A unit of `radius` on layer `layer` at `at`, with a top speed of `top`
    /// millimetres a second. One of 0 stays where it is put.
    fn unit_of(
        crowd: &mut Crowd,
        mesh: &NavMesh,
        at: Point,
        radius: Coord,
        layer: u16,
        top: u32,
    ) -> AgentId {
        let spec = AgentSpec {
            layer,
            limits: crate::Kinematics::per_second(radius, top, 5_000, 10_000, 6_000, 20),
            weight: 1,
        };
        crowd.add(spec, mesh.nearest(at, 0).unwrap(), Angle::ZERO)
    }

    /// Units 1 m across on layer 0 at `at`, that walk.
    fn walkers(crowd: &mut Crowd, mesh: &NavMesh, at: &[Point]) -> Vec<AgentId> {
        at.iter()
            .map(|&at| unit_of(crowd, mesh, at, 500, 0, 5_000))
            .collect()
    }

    /// Units 1 m across on layer 0 at `at`, that cannot move.
    fn standers(crowd: &mut Crowd, mesh: &NavMesh, at: &[Point]) -> Vec<AgentId> {
        at.iter()
            .map(|&at| unit_of(crowd, mesh, at, 500, 0, 0))
            .collect()
    }

    /// Sends `members` as a group to `spots` and, without their having walked,
    /// says of each that it has arrived, and where an arrival would put its
    /// home.
    fn sent_and_arrived(
        crowd: &mut Crowd,
        mesh: &NavMesh,
        members: &[AgentId],
        spots: &[Point],
    ) -> GroupId {
        let places: Vec<Location> = spots
            .iter()
            .map(|&spot| mesh.nearest(spot, 0).unwrap())
            .collect();
        let from = crowd.agent(members[0]).unwrap().at;
        let route = mesh.find_path_between(from, places[0]).unwrap();
        let group = crowd
            .move_group(&[mesh, mesh], members, route, &places)
            .unwrap();
        for (&id, spot) in members.iter().zip(&places) {
            let slot = crowd.slot(id).unwrap();
            let agent = &mut crowd.agents[slot];
            agent.follow.as_mut().unwrap().arrive_here();
            agent.home = Some(spot.point);
            agent.home_ground = HomeGround::Of(spot.poly);
        }
        group
    }

    /// Runs one tick, and gives what was said.
    fn tick(crowd: &mut Crowd, mesh: &NavMesh) -> Vec<Event> {
        let mut events = Vec::new();
        crowd.tick(&[mesh, mesh], &mut events);
        events
    }

    fn run(crowd: &mut Crowd, mesh: &NavMesh, ticks: u32) {
        for _ in 0..ticks {
            tick(crowd, mesh);
        }
    }

    /// [`sent_and_arrived`], and the tick in which the group is done.
    fn done(crowd: &mut Crowd, mesh: &NavMesh, members: &[AgentId], spots: &[Point]) -> GroupId {
        let group = sent_and_arrived(crowd, mesh, members, spots);
        assert_eq!(tick(crowd, mesh), [Event::GroupArrived(group)]);
        group
    }

    fn agent(crowd: &Crowd, id: AgentId) -> &Agent {
        &crowd.agents[crowd.slot(id).unwrap()]
    }

    fn homes(crowd: &Crowd, ids: &[AgentId]) -> Vec<Point> {
        ids.iter().map(|&id| crowd.home(id).unwrap()).collect()
    }

    fn place_of(crowd: &Crowd, id: AgentId) -> Point {
        crowd.agent(id).unwrap().at.point
    }

    /// Moves a unit as a push would: its home and all else stay. `Crowd::place`
    /// would take it out of the closing up.
    fn put(crowd: &mut Crowd, mesh: &NavMesh, id: AgentId, at: Point) {
        let slot = crowd.slot(id).unwrap();
        crowd.agents[slot].mover.place(mesh.nearest(at, 0).unwrap());
        crowd.agents[slot].walls_valid = false;
    }

    /// Three spots in a row, 2 m apart.
    const ROW: [Point; 3] = [
        Point::new(10_000, 5_000),
        Point::new(12_000, 5_000),
        Point::new(14_000, 5_000),
    ];

    /// Three units each 1.5 m above its own spot of [`ROW`].
    const ABOVE: [Point; 3] = [
        Point::new(10_000, 6_500),
        Point::new(12_000, 6_500),
        Point::new(14_000, 6_500),
    ];

    #[test]
    fn it_is_off_by_default_and_a_done_group_is_left_as_it_is() {
        let default = CrowdSettings::default();
        assert_eq!((default.close_up_every, default.close_up_times), (0, 0));
        assert_eq!(CrowdSettings::for_radius(3_500).close_up_every, 0);

        // Times alone do nothing.
        let mesh = open();
        let mut crowd = Crowd::new(settings(0, 24));
        let units = walkers(&mut crowd, &mesh, &ABOVE);
        let spots = [ROW[2], ROW[0], ROW[1]];
        done(&mut crowd, &mesh, &units, &spots);
        assert!(crowd.closing.is_empty());
        for &id in &units {
            assert_eq!(agent(&crowd, id).closing, None);
            assert!(!agent(&crowd, id).fresh);
        }
        assert_eq!(homes(&crowd, &units), spots);
    }

    #[test]
    fn a_done_group_is_paired_by_the_least_total_of_squares_in_that_tick() {
        let mesh = open();
        // Each unit 2 m short of the next spot. By lengths, one unit that goes
        // 6 m and two that stay walk as far in all as three that go 2 m. By
        // squares the three short steps are the less: 12 against 36.
        let at = [p(8_000, 5_000), p(10_000, 5_000), p(12_000, 5_000)];
        let mut crowd = Crowd::new(settings(100, 24));
        let units = walkers(&mut crowd, &mesh, &at);
        // The spots as they were shared out say the opposite.
        done(&mut crowd, &mesh, &units, &[ROW[2], ROW[0], ROW[1]]);
        assert_eq!(homes(&crowd, &units), ROW);
        for &id in &units {
            // The group is gone, so there is no spot to read.
            assert_eq!(crowd.group_of(id), None);
            assert_eq!(crowd.spot(id), None);
            assert!(agent(&crowd, id).fresh);
        }
        assert_eq!(crowd.closing.len(), 1);
        assert_eq!(crowd.closing[0].spots.len(), 3);
    }

    #[test]
    fn a_tie_goes_by_the_order_of_the_members_and_of_the_spots() {
        let mesh = open();
        // Two units, each as far from one spot as from the other.
        let at = [p(10_000, 4_000), p(10_000, 6_000)];
        let (west, east) = (p(9_000, 5_000), p(11_000, 5_000));
        for spots in [[west, east], [east, west]] {
            let mut crowd = Crowd::new(settings(100, 24));
            let units = walkers(&mut crowd, &mesh, &at);
            done(&mut crowd, &mesh, &units, &spots);
            // The first of the members takes the first of the spots, which is
            // the one it had.
            assert_eq!(homes(&crowd, &units), spots);
        }
    }

    #[test]
    fn the_same_units_added_in_another_order_are_paired_alike() {
        let mesh = open();
        let at = [p(8_000, 5_300), p(10_100, 6_000), p(12_200, 5_200)];
        let mut found = Vec::new();
        for order in [[0, 1, 2], [2, 0, 1], [1, 2, 0]] {
            let mut crowd = Crowd::new(settings(100, 24));
            let places: Vec<Point> = order.iter().map(|&k| at[k]).collect();
            let units = walkers(&mut crowd, &mesh, &places);
            let spots: Vec<Point> = order.iter().map(|&k| ROW[2 - k]).collect();
            done(&mut crowd, &mesh, &units, &spots);
            let mut pairs: Vec<(usize, Point)> =
                order.into_iter().zip(homes(&crowd, &units)).collect();
            pairs.sort_by_key(|&(k, _)| k);
            found.push(pairs);
        }
        assert_eq!(found[0], [(0, ROW[0]), (1, ROW[1]), (2, ROW[2])]);
        assert_eq!(found[1], found[0]);
        assert_eq!(found[2], found[0]);
    }

    #[test]
    fn a_member_sets_out_past_a_unit_that_gets_nowhere() {
        let mesh = open();
        let spot = p(10_000, 5_000);
        // With closing up off the member is a unit that was pushed off its
        // home, and waits as such a unit does.
        for (every, sets_out) in [(0, None), (100, Some(42))] {
            let mut made = settings(every, 24);
            made.follow.stall_ticks = 1_000;
            let mut crowd = Crowd::new(made);
            let member = walkers(&mut crowd, &mesh, &[p(10_000, 6_500)])[0];
            // 2 m from it, a unit that cannot move and is on its way: it gets
            // no nearer, and reports only after `stall_ticks`.
            let other = standers(&mut crowd, &mesh, &[p(12_000, 6_500)])[0];
            let from = crowd.agent(other).unwrap().at;
            let route = mesh.find_path_between(from, mesh.nearest(p(30_000, 6_500), 0).unwrap());
            crowd.set_route(other, Follow::new(route.unwrap()));
            done(&mut crowd, &mesh, &[member], &[spot]);
            // Under way for `home_quiet` ticks and no nearer, it is not traffic
            // any more, and the member counts its `home_quiet` quiet ticks.
            let mut first = None;
            while first.is_none() && crowd.tick_count() < 200 {
                tick(&mut crowd, &mesh);
                first = agent(&crowd, member).homing.then(|| crowd.tick_count());
            }
            assert_eq!(first, sets_out, "every {every}");
            assert_eq!(crowd.agent(other).unwrap().status, Some(Status::Moving));
        }
    }

    #[test]
    fn a_member_sets_out_once_from_further_than_arrive_reach() {
        let mesh = open();
        let spot = p(10_000, 5_000);
        // 200 mm off: further than `arrive_reach`, 100, and not so far as
        // `home_reach`, 300.
        let off = p(10_200, 5_000);
        let mut crowd = Crowd::new(settings(100, 3));
        let units = walkers(&mut crowd, &mesh, &[off]);
        done(&mut crowd, &mesh, &units, &[spot]);
        // It waits to be quiet, as any unit that goes home, and goes.
        while !agent(&crowd, units[0]).homing {
            assert!(agent(&crowd, units[0]).fresh);
            tick(&mut crowd, &mesh);
        }
        // Having set out, it is as any unit that goes home.
        assert!(!agent(&crowd, units[0]).fresh);
        while crowd.tick_count() < 61 {
            tick(&mut crowd, &mesh);
        }
        assert!(crate::geom::dist(place_of(&crowd, units[0]), spot) <= 100);
        // Pushed back to where it was, it stays there: it has set out once.
        put(&mut crowd, &mesh, units[0], off);
        for _ in 61..100 {
            tick(&mut crowd, &mesh);
            assert!(!agent(&crowd, units[0]).homing);
            assert_eq!(place_of(&crowd, units[0]), off);
        }
        // The next pairing, 100 ticks after the group was done, gives it the
        // spot again.
        assert_eq!(crowd.tick_count(), 100);
        assert!(!agent(&crowd, units[0]).fresh);
        tick(&mut crowd, &mesh);
        assert!(agent(&crowd, units[0]).fresh);
        run(&mut crowd, &mesh, 60);
        assert!(!agent(&crowd, units[0]).fresh);
        assert!(crate::geom::dist(place_of(&crowd, units[0]), spot) <= 100);
    }

    #[test]
    fn a_group_that_is_done_with_every_member_on_a_spot_is_closed_up_at_once() {
        let mesh = open();
        let mut crowd = Crowd::new(settings(100, 24));
        let at = [p(10_000, 5_000), p(12_000, 5_050), p(14_000, 4_950)];
        let units = walkers(&mut crowd, &mesh, &at);
        done(&mut crowd, &mesh, &units, &ROW);
        assert!(crowd.closing.is_empty());
        for &id in &units {
            assert_eq!(agent(&crowd, id).closing, None);
        }
        assert_eq!(homes(&crowd, &units), ROW);
    }

    #[test]
    fn closing_up_ends_after_the_most_pairings_and_then_nothing_more_is_done() {
        let mesh = open();
        let base = settings(100, 2);
        let mut crowd = Crowd::new(CrowdSettings {
            home_patience: 30,
            ..base
        });
        let at = p(10_000, 6_500);
        let units = standers(&mut crowd, &mesh, &[at]);
        done(&mut crowd, &mesh, &units, &[ROW[0]]);
        // Pairings at ticks 0, 100 and 200. In between the unit, which cannot
        // move, sets out, gives up after its patience and takes the place it
        // is at, and the next pairing gives it the spot again.
        for pairing in 0..3 {
            assert_eq!(crowd.home(units[0]), Some(ROW[0]), "pairing {pairing}");
            assert_eq!(crowd.closing.len(), usize::from(pairing < 2));
            run(&mut crowd, &mesh, 60);
            assert_eq!(crowd.home(units[0]), Some(at), "pairing {pairing}");
            run(&mut crowd, &mesh, 40);
        }
        // No pairing at tick 300, nor later.
        run(&mut crowd, &mesh, 300);
        assert_eq!(crowd.home(units[0]), Some(at));
        assert_eq!(agent(&crowd, units[0]).closing, None);
        assert!(crowd.closing.is_empty());
    }

    #[test]
    fn with_no_times_there_is_one_pairing() {
        let mesh = open();
        let mut crowd = Crowd::new(settings(100, 0));
        let units = standers(&mut crowd, &mesh, &ABOVE);
        done(&mut crowd, &mesh, &units, &[ROW[2], ROW[0], ROW[1]]);
        assert_eq!(homes(&crowd, &units), ROW);
        assert!(crowd.closing.is_empty());
        // The members set out from further than `arrive_reach` all the same.
        assert!(agent(&crowd, units[0]).fresh);
    }

    /// The lattice of 3 across as a group done at once, with unit 0 (whose
    /// spot is the centre) standing 3.3 m below it, and units that cannot
    /// move, so that each stays where it is put and gets no nearer any home.
    fn stuck(times: u32) -> (NavMesh, Crowd, Vec<AgentId>) {
        let mesh = open();
        let mut crowd = Crowd::new(settings(500, times));
        let spots = lattice(1);
        let mut at = spots.clone();
        at[0] = p(CENTRE.x, CENTRE.y - 3_300);
        let units = standers(&mut crowd, &mesh, &at);
        done(&mut crowd, &mesh, &units, &spots);
        (mesh, crowd, units)
    }

    #[test]
    fn members_that_are_closed_up_swap_no_homes() {
        let below = p(CENTRE.x, CENTRE.y - 1_100);
        let above = lattice(1)
            .iter()
            .position(|&spot| spot == p(CENTRE.x, CENTRE.y + 1_100))
            .unwrap();
        // All the members closed up; then unit 0 taken out of the closing up,
        // and then the mate that it would swap with. `place` takes a unit out
        // and leaves it in its band.
        for (times, placed) in [(0, None), (1, None), (1, Some(0)), (1, Some(above))] {
            let (mesh, mut crowd, units) = stuck(times);
            // The pairing has given unit 0 the spot below the centre.
            assert_eq!(crowd.home(units[0]), Some(below));
            if let Some(k) = placed {
                let at = crowd.agent(units[k]).unwrap().at;
                crowd.place(units[k], at);
            }
            // Unit 0 is put beyond the far side of the block, where mates that
            // are at rest have homes much nearer to it than its own.
            put(&mut crowd, &mesh, units[0], p(CENTRE.x, CENTRE.y + 3_300));
            let home = crowd.home(units[0]);
            // It waits 20 ticks, sets out, and asks after 20 more.
            run(&mut crowd, &mesh, 60);
            // With no more pairings the group is closed up in the tick it was
            // done, and then its members swap as before.
            let swapped = crowd.home(units[0]) != home;
            assert_eq!(swapped, times == 0, "{times} times, {placed:?} placed");
            assert_eq!(crowd.closing.len(), times as usize);
        }
    }

    #[test]
    fn a_spot_under_a_unit_that_stands_and_takes_no_part_is_left_out() {
        let mesh = open();
        // Two members, each 2 m above its own spot.
        let at = [p(10_000, 7_000), p(12_000, 7_000)];
        let spots = [ROW[0], ROW[1]];
        for (side, firm, covers) in [
            (1, false, true),  // another side, at rest
            (1, true, true),   // another side, firm
            (0, true, true),   // their side, firm
            (0, false, false), // their side, at rest: it gives way
        ] {
            let mut crowd = Crowd::new(settings(100, 24));
            let units = standers(&mut crowd, &mesh, &at);
            let other = standers(&mut crowd, &mesh, &[spots[0]])[0];
            crowd.set_side(other, side);
            crowd.set_firm(other, firm);
            done(&mut crowd, &mesh, &units, &spots);
            let expected = if covers {
                // The spot left goes to the unit nearer it, and the other has
                // none: it keeps the place where it stands.
                [at[0], spots[1]]
            } else {
                spots
            };
            assert_eq!(homes(&crowd, &units), expected, "side {side}, firm {firm}");
            assert_eq!(agent(&crowd, units[0]).fresh, !covers);
            assert!(agent(&crowd, units[1]).fresh);
        }
    }

    #[test]
    fn a_spot_is_covered_by_a_unit_nearer_to_it_than_the_two_radii() {
        let mesh = open();
        for (dx, dy, covers) in [
            (999, 0, true),
            (-999, 0, true),
            (0, 999, true),
            (0, -999, true),
            (700, 700, true),
            (1_000, 0, false),
            (-710, -710, false),
        ] {
            let mut crowd = Crowd::new(settings(100, 24));
            let units = standers(&mut crowd, &mesh, &[p(10_000, 9_000)]);
            let other = standers(&mut crowd, &mesh, &[p(10_000 + dx, 5_000 + dy)])[0];
            crowd.set_firm(other, true);
            done(&mut crowd, &mesh, &units, &[ROW[0]]);
            let home = crowd.home(units[0]).unwrap();
            assert_eq!(home == ROW[0], !covers, "{dx}, {dy}");
        }
    }

    #[test]
    fn with_members_of_two_sides_any_unit_at_rest_that_is_not_one_covers_a_spot() {
        let mesh = open();
        // The two members stand 300 mm above each other's spots, and do not
        // count as covering them.
        let at = [p(12_000, 5_300), p(10_000, 5_300)];
        let spots = [ROW[0], ROW[1]];
        for other in [None, Some(0)] {
            let mut crowd = Crowd::new(settings(100, 24));
            let units = standers(&mut crowd, &mesh, &at);
            crowd.set_side(units[1], 1);
            if let Some(side) = other {
                // A unit at rest of the first member's side, on the second
                // spot: it will not make room for the second member.
                let id = standers(&mut crowd, &mesh, &[p(12_000, 4_200)])[0];
                crowd.set_side(id, side);
            }
            done(&mut crowd, &mesh, &units, &spots);
            let expected = if other.is_some() {
                [at[0], spots[0]]
            } else {
                [spots[1], spots[0]]
            };
            assert_eq!(homes(&crowd, &units), expected, "{other:?}");
        }
    }

    #[test]
    fn a_spot_is_covered_for_the_widest_of_the_members() {
        let mesh = open();
        // A firm unit 1.2 m from the first spot: a unit of 0.5 m radius fits
        // beside it, one of 1 m does not.
        for (radius, covers) in [(500, false), (1_000, true)] {
            let mut crowd = Crowd::new(settings(100, 24));
            let first = unit_of(&mut crowd, &mesh, p(10_000, 9_000), 500, 0, 0);
            let second = unit_of(&mut crowd, &mesh, p(14_000, 9_000), radius, 0, 0);
            let other = standers(&mut crowd, &mesh, &[p(8_800, 5_000)])[0];
            crowd.set_firm(other, true);
            done(&mut crowd, &mesh, &[first, second], &[ROW[0], ROW[2]]);
            let home = crowd.home(first).unwrap();
            assert_eq!(home == ROW[0], !covers, "radius {radius}: {home:?}");
        }
    }

    #[test]
    fn a_firm_member_takes_no_part_and_a_spot_it_is_on_is_left_out() {
        let mesh = open();
        let mut crowd = Crowd::new(settings(100, 24));
        // The first member stands on the second's spot, the others above
        // theirs.
        let at = [p(12_000, 5_000), ABOVE[1], ABOVE[2]];
        let units = standers(&mut crowd, &mesh, &at);
        crowd.set_firm(units[0], true);
        done(&mut crowd, &mesh, &units, &ROW);
        // It keeps the home it had. Its own spot, which it is not on, is free:
        // the second member takes it, and its own is under the first.
        assert_eq!(agent(&crowd, units[0]).closing, None);
        assert_eq!(homes(&crowd, &units), [ROW[0], ROW[0], ROW[2]]);
    }

    /// Open ground with a wall across it from y 6 m to 6.2 m, open at its
    /// ends.
    fn walled() -> NavMesh {
        let mut mesh = open();
        let wall = [
            p(5_000, 6_000),
            p(30_000, 6_000),
            p(30_000, 6_200),
            p(5_000, 6_200),
        ];
        mesh.add_obstacle(&wall, ObstacleKind::Blocked).unwrap();
        mesh
    }

    #[test]
    fn a_member_is_given_only_a_spot_that_it_sees() {
        let mesh = walled();
        let mut crowd = Crowd::new(settings(100, 24));
        // Both spots are below the wall. One member is below it too and one
        // above, nearer to the spots, which it does not see.
        let at = [p(10_000, 1_000), p(11_000, 7_000)];
        let units = standers(&mut crowd, &mesh, &at);
        let spots = [p(10_000, 5_000), p(12_000, 5_000)];
        done(&mut crowd, &mesh, &units, &spots);
        assert_eq!(homes(&crowd, &units), [spots[0], at[1]]);
        assert!(!agent(&crowd, units[1]).fresh);
        // With a spot on its side of the wall, it is given that one.
        let mut crowd = Crowd::new(settings(100, 24));
        let at = [p(10_000, 1_000), p(11_000, 7_000)];
        let units = standers(&mut crowd, &mesh, &at);
        let spots = [p(20_000, 9_000), p(11_000, 5_000)];
        done(&mut crowd, &mesh, &units, &spots);
        assert_eq!(homes(&crowd, &units), [spots[1], spots[0]]);
    }

    #[test]
    fn a_member_within_arrive_reach_of_a_spot_needs_no_sight_of_it() {
        // A wall 20 mm thick, and a spot 80 mm from the unit beyond it.
        let mut mesh = open();
        let wall = [
            p(10_030, 4_000),
            p(10_050, 4_000),
            p(10_050, 6_000),
            p(10_030, 6_000),
        ];
        mesh.add_obstacle(&wall, ObstacleKind::Blocked).unwrap();
        let spot = p(10_080, 5_000);
        for (x, taken) in [(10_000, true), (9_900, false)] {
            let mut crowd = Crowd::new(settings(100, 24));
            let at = p(x, 5_000);
            let units = standers(&mut crowd, &mesh, &[at]);
            let from = crowd.agent(units[0]).unwrap().at;
            assert!(mesh.line_of_sight(from, spot).is_none());
            done(&mut crowd, &mesh, &units, &[spot]);
            let home = if taken { spot } else { at };
            assert_eq!(homes(&crowd, &units), [home]);
        }
    }

    #[test]
    fn a_spot_is_seen_and_covered_on_its_own_level_only() {
        // A platform 6 m over a plaza (see `crate::motion::tests`): polygon 3
        // is the plaza under it, and polygon 5 the deck.
        let mesh = crate::motion::tests::platform(true);
        let on = |poly, x, y| Location {
            poly: PolyId(poly),
            point: Point::new(x, y),
        };
        let spot = on(5, 30_000, 10_000);
        for (member, stander, given) in [
            // 50 mm from the spot on the plan and 6 m under it: it is not at
            // the spot, and sees no way up to it.
            (on(3, 30_050, 10_000), None, false),
            // On the deck.
            (on(5, 26_000, 10_000), None, true),
            // A firm unit under the spot does not cover it, and one on it
            // does.
            (on(5, 26_000, 10_000), Some(on(3, 30_000, 10_000)), true),
            (on(5, 26_000, 10_000), Some(on(5, 30_000, 10_000)), false),
        ] {
            let mut crowd = Crowd::new(settings(100, 24));
            let spec = AgentSpec {
                layer: 0,
                limits: crate::Kinematics::per_second(500, 0, 5_000, 10_000, 6_000, 20),
                weight: 1,
            };
            let id = crowd.add(spec, member, Angle::ZERO);
            if let Some(at) = stander {
                let other = crowd.add(spec, at, Angle::ZERO);
                crowd.set_firm(other, true);
            }
            let route = mesh.find_path_between(member, spot).unwrap();
            crowd.move_group(&[&mesh], &[id], route, &[spot]).unwrap();
            let slot = crowd.slot(id).unwrap();
            let agent = &mut crowd.agents[slot];
            agent.follow.as_mut().unwrap().arrive_here();
            agent.home = Some(spot.point);
            agent.home_ground = HomeGround::Of(spot.poly);
            tick(&mut crowd, &mesh);
            let home = if given { spot.point } else { member.point };
            assert_eq!(crowd.home(id), Some(home), "{member:?}, {stander:?}");
        }
    }

    #[test]
    fn each_layer_is_paired_with_its_own_spots() {
        let mesh = open();
        let mut crowd = Crowd::new(settings(100, 24));
        // Each of the two stands on the spot of the other.
        let (a, b) = (p(10_000, 5_000), p(20_000, 5_000));
        let first = unit_of(&mut crowd, &mesh, a, 500, 0, 0);
        let second = unit_of(&mut crowd, &mesh, b, 500, 1, 0);
        done(&mut crowd, &mesh, &[first, second], &[b, a]);
        assert_eq!(homes(&crowd, &[first, second]), [b, a]);
    }

    #[test]
    fn a_member_that_the_game_takes_leaves_the_closing_up_and_frees_its_spot() {
        let mesh = open();
        type Take = fn(&mut Crowd, &NavMesh, AgentId);
        let takes: [(&str, Take); 6] = [
            ("set_route", |crowd, mesh, id| {
                let from = crowd.agent(id).unwrap().at;
                let to = mesh.nearest(p(30_000, 15_000), 0).unwrap();
                let path = mesh.find_path_between(from, to).unwrap();
                assert!(crowd.set_route(id, Follow::new(path)));
            }),
            ("move_group", |crowd, mesh, id| {
                let from = crowd.agent(id).unwrap().at;
                let to = mesh.nearest(p(30_000, 15_000), 0).unwrap();
                let path = mesh.find_path_between(from, to).unwrap();
                assert!(crowd.move_group(&[mesh], &[id], path, &[to]).is_some());
            }),
            ("stop", |crowd, _, id| assert!(crowd.stop(id))),
            ("place", |crowd, _, id| {
                let at = crowd.agent(id).unwrap().at;
                assert!(crowd.place(id, at));
            }),
            ("remove", |crowd, _, id| assert!(crowd.remove(id))),
            ("set_firm", |crowd, _, id| {
                assert!(crowd.set_firm(id, true));
            }),
        ];
        for (call, take) in takes {
            let mut crowd = Crowd::new(settings(100, 24));
            let units = standers(&mut crowd, &mesh, &ABOVE);
            done(&mut crowd, &mesh, &units, &ROW);
            let (taken, stayers) = (units[0], &units[1..]);
            let before = |crowd: &Crowd| {
                stayers
                    .iter()
                    .map(|&id| (crowd.home(id), place_of(crowd, id)))
                    .collect::<Vec<_>>()
            };
            let kept = before(&crowd);
            take(&mut crowd, &mesh, taken);
            if call != "remove" {
                assert_eq!(agent(&crowd, taken).closing, None, "{call}");
                assert!(!agent(&crowd, taken).fresh, "{call}");
            }
            // The call moves no stayer, and no stayer's home.
            assert_eq!(before(&crowd), kept, "{call}");
            assert_eq!(crowd.closing.len(), 1, "{call}");
            run(&mut crowd, &mesh, 40);
            assert_eq!(before(&crowd), kept, "{call}");
            // The second member comes to stand by the spot that the first had,
            // and the next pairing gives it that spot.
            put(&mut crowd, &mesh, stayers[0], p(10_000, 5_200));
            run(&mut crowd, &mesh, 60);
            assert_eq!(crowd.home(stayers[0]), Some(ROW[0]), "{call}");
            if call == "set_firm" {
                // Releasing it does not bring it back.
                crowd.set_firm(taken, false);
                run(&mut crowd, &mesh, 100);
                assert_eq!(agent(&crowd, taken).closing, None);
            }
        }
    }

    #[test]
    fn a_group_that_is_not_done_or_is_disbanded_is_not_closed_up() {
        let mesh = open();
        // The third member is on its way and cannot move.
        let waiting = |crowd: &mut Crowd| {
            let units = standers(crowd, &mesh, &ABOVE);
            let group = sent_and_arrived(crowd, &mesh, &units, &ROW);
            let from = crowd.agent(units[2]).unwrap().at;
            let to = mesh.nearest(ROW[2], 0).unwrap();
            let path = mesh.find_path_between(from, to).unwrap();
            assert!(crowd.set_member_route(units[2], path));
            tick(crowd, &mesh);
            (units, group)
        };
        let mut crowd = Crowd::new(settings(10, 24));
        let (units, group) = waiting(&mut crowd);
        run(&mut crowd, &mesh, 50);
        assert!(crowd.members(group).is_some());
        assert!(crowd.closing.is_empty());
        assert_eq!(homes(&crowd, &units[..2]), [ROW[0], ROW[1]]);

        assert!(crowd.disband(group));
        run(&mut crowd, &mesh, 50);
        assert!(crowd.closing.is_empty());
        assert_eq!(homes(&crowd, &units[..2]), [ROW[0], ROW[1]]);

        // A group that is done because the member it waited for is stopped is
        // closed up, without that member and its spot.
        let mut crowd = Crowd::new(settings(10, 24));
        let (units, group) = waiting(&mut crowd);
        assert!(crowd.stop(units[2]));
        assert_eq!(tick(&mut crowd, &mesh), [Event::GroupArrived(group)]);
        assert_eq!(crowd.closing.len(), 1);
        assert_eq!(crowd.closing[0].spots.len(), 2);
        assert_eq!(agent(&crowd, units[2]).closing, None);
        assert_eq!(crowd.home(units[2]), None);
    }

    #[test]
    fn a_cost_is_the_square_of_the_distance_in_square_centimetres() {
        let cost = |dx: i64, dy: i64| pair_cost((dx, dy), p(0, 0));
        // Micrometres: 1 cm is 10,000.
        assert_eq!(cost(0, 0), 0);
        assert_eq!(cost(9_999, 0), 0);
        assert_eq!(cost(10_000, 0), 1);
        assert_eq!(cost(-10_000, 10_000), 2);
        // Rounded down: 1.4 cm squared is 1.96.
        assert_eq!(cost(14_000, 0), 1);
        assert_eq!(cost(3_000_000, -4_000_000), 250_000);
        // The most is reached a little past 231.7 m, and holds.
        assert_eq!(cost(231_700_000, 0), 536_848_900);
        assert_eq!(cost(231_710_000, 0), FARTHEST);
        assert_eq!(cost((1 << 28) - 1, (1 << 28) - 1), FARTHEST);
        assert_eq!(cost(1 << 28, 0), FARTHEST);
        // At the far ends of the coordinates nothing overflows.
        let far = i64::from(crate::geom::COORD_LIMIT) * 1000;
        let corner = p(crate::geom::COORD_LIMIT, crate::geom::COORD_LIMIT);
        assert_eq!(pair_cost((-far, -far), corner), FARTHEST);
        const { assert!(NO_PAIR > FARTHEST && NO_PAIR < 1 << 29) };
    }
}

#[cfg(test)]
mod for_groups_tests {
    //! `CrowdSettings::for_groups`: `for_radius` with the rules for a big order
    //! on.

    use super::*;

    /// `for_radius` of `radius` with what `for_groups` turns on, set by hand,
    /// with the two reaches as given: `CrowdSettings` compares field by field,
    /// so a comparison with this checks every field.
    fn by_hand(radius: Coord, reach: Coord, early: Coord) -> CrowdSettings {
        CrowdSettings {
            wait_ticks: 300,
            spot_swap_after: 20,
            beside_reach: reach,
            retries: 8,
            retry_cap: 4,
            beside_after: 20,
            beside_early_reach: early,
            close_up_every: 100,
            close_up_times: 24,
            ..CrowdSettings::for_radius(radius)
        }
    }

    #[test]
    fn for_groups_is_for_radius_with_the_rules_for_a_big_order_on() {
        // 16 and 8 times the radius, by hand.
        for (radius, reach, early) in [
            (1, 16, 8),
            (250, 4_000, 2_000),
            (499, 7_984, 3_992),
            (500, 8_000, 4_000),
            (753, 12_048, 6_024),
            (2_000, 32_000, 16_000),
            (3_500, 56_000, 28_000),
        ] {
            let made = CrowdSettings::for_groups(radius);
            assert_eq!(made, by_hand(radius, reach, early), "radius {radius}");
        }
    }

    #[test]
    fn for_groups_500_is_the_default_with_those_rules_on() {
        let default = CrowdSettings::default();
        assert_eq!(
            CrowdSettings::for_groups(500),
            CrowdSettings {
                wait_ticks: 300,
                spot_swap_after: 20,
                beside_reach: 8_000,
                retries: 8,
                retry_cap: 4,
                beside_after: 20,
                beside_early_reach: 4_000,
                close_up_every: 100,
                close_up_times: 24,
                ..default
            }
        );
        // And neither the default nor `for_radius` turns one of them on.
        for off in [default, CrowdSettings::for_radius(3_500)] {
            let counts = [
                off.wait_ticks,
                off.spot_swap_after,
                off.retries,
                off.retry_cap,
                off.beside_after,
                off.close_up_every,
                off.close_up_times,
            ];
            assert_eq!(counts, [0; 7]);
            assert_eq!([off.beside_reach, off.beside_early_reach], [0; 2]);
        }
    }

    #[test]
    fn a_radius_of_0_or_below_leaves_the_reaches_off() {
        for radius in [0, -1, -500, -134_217_729, Coord::MIN] {
            // As `for_radius` of such a radius, which is the default.
            let made = CrowdSettings::for_groups(radius);
            assert_eq!(made, by_hand(radius, 0, 0), "radius {radius}");
            assert_eq!(
                made,
                CrowdSettings {
                    wait_ticks: 300,
                    spot_swap_after: 20,
                    retries: 8,
                    retry_cap: 4,
                    beside_after: 20,
                    close_up_every: 100,
                    close_up_times: 24,
                    ..CrowdSettings::default()
                },
                "radius {radius}"
            );
        }
    }

    #[test]
    fn a_radius_too_big_for_its_radii_holds_a_reach_at_the_most() {
        // 16 times 134,217,727 is 15 under `Coord::MAX`, and 8 times
        // 268,435,455 is 7 under it: one more of either is over it. The tests
        // run in debug, where an overflow panics.
        for (radius, reach, early) in [
            (134_217_727, 2_147_483_632, 1_073_741_816),
            (134_217_728, Coord::MAX, 1_073_741_824),
            (268_435_455, Coord::MAX, 2_147_483_640),
            (268_435_456, Coord::MAX, Coord::MAX),
            (Coord::MAX, Coord::MAX, Coord::MAX),
        ] {
            let made = CrowdSettings::for_groups(radius);
            assert_eq!(made, by_hand(radius, reach, early), "radius {radius}");
        }
    }
}

#[cfg(test)]
mod early_beside_tests {
    //! [Arriving beside](crate::crowd#arriving-beside) early, after
    //! `beside_after` ticks without progress. As in `beside_tests`, a unit with
    //! a top speed of 0 stands where it is put, on its way. Its first tick on a
    //! route is progress and no other is, so it has got no nearer for 5 ticks
    //! on tick 6, and reports on tick 21: `stall_ticks` is 20 here. All units
    //! are 1 m across.

    use super::beside_tests::{open, send, still};
    use super::*;

    fn p(x: Coord, y: Coord) -> Point {
        Point::new(x, y)
    }

    /// Where the unit that is asked starts, and its place 5 m ahead.
    const START: Point = Point::new(1_000, 10_000);
    const PLACE: Point = Point::new(6_000, 10_000);

    fn settings(beside_after: u32, beside_early_reach: Coord) -> CrowdSettings {
        let base = CrowdSettings::default();
        CrowdSettings {
            beside_reach: 8_000,
            beside_after,
            beside_early_reach,
            follow: FollowSettings {
                stall_ticks: 20,
                ..base.follow
            },
            ..base
        }
    }

    /// Runs `ticks` ticks, and gives what was said but the corners, with the
    /// tick of each.
    fn said(crowd: &mut Crowd, mesh: &NavMesh, ticks: u32) -> Vec<(u64, Event)> {
        let (mut all, mut events) = (Vec::new(), Vec::new());
        for _ in 0..ticks {
            crowd.tick(&[mesh], &mut events);
            events.retain(|event| !matches!(event, Event::Corner { .. }));
            all.extend(events.iter().map(|&event| (crowd.tick_count(), event)));
        }
        all
    }

    /// The tick in which unit `id` says it has arrived or stalled, and which.
    fn first(crowd: &mut Crowd, mesh: &NavMesh, id: AgentId) -> (u64, &'static str) {
        for _ in 0..40 {
            for (tick, event) in said(crowd, mesh, 1) {
                if event == Event::Arrived(id) {
                    return (tick, "arrives");
                }
                if event == Event::Stalled(id) {
                    return (tick, "stalls");
                }
            }
        }
        panic!("unit {id:?} says nothing")
    }

    /// What a unit says that is sent from `START` to `PLACE` with units at rest
    /// at `resting`.
    fn alone(settings: CrowdSettings, resting: &[Point]) -> (u64, &'static str) {
        let mesh = open(20_000);
        let mut crowd = Crowd::new(settings);
        for &at in resting {
            still(&mut crowd, &mesh, at);
        }
        let asked = still(&mut crowd, &mesh, START);
        send(&mut crowd, &mesh, asked, PLACE);
        first(&mut crowd, &mesh, asked)
    }

    #[test]
    fn off_by_default_and_at_0_a_unit_is_asked_only_when_it_would_stall() {
        for made in [CrowdSettings::default(), CrowdSettings::for_radius(3_500)] {
            assert_eq!((made.beside_after, made.beside_early_reach), (0, 0));
        }
        assert_eq!(alone(settings(0, 8_000), &[PLACE]), (21, "arrives"));
    }

    #[test]
    fn a_unit_that_has_stood_arrives_in_the_tick_its_count_gets_there() {
        // A count of 20 is that of `stall_ticks`, so it is no earlier.
        for (after, tick) in [(1, 2), (5, 6), (19, 20), (20, 21), (100, 21)] {
            let said = alone(settings(after, 8_000), &[PLACE]);
            assert_eq!(said, (tick, "arrives"), "after {after}");
        }
    }

    #[test]
    fn a_tick_in_which_it_waited_behind_a_unit_does_not_count() {
        // A unit on its way 2 m ahead, going the same way, holds the unit up in
        // every tick, so `wait_ticks` of them are not counted. A unit at rest is
        // on the place.
        for (wait_ticks, tick) in [(0, 6), (1, 7), (3, 9), (10, 16)] {
            let mesh = open(20_000);
            let mut crowd = Crowd::new(CrowdSettings {
                wait_ticks,
                ..settings(5, 8_000)
            });
            still(&mut crowd, &mesh, PLACE);
            let asked = still(&mut crowd, &mesh, START);
            let ahead = still(&mut crowd, &mesh, p(3_000, 10_000));
            send(&mut crowd, &mesh, asked, PLACE);
            send(&mut crowd, &mesh, ahead, p(8_000, 14_000));
            let said = first(&mut crowd, &mesh, asked);
            assert_eq!(said, (tick, "arrives"), "wait {wait_ticks}");
        }
    }

    #[test]
    fn the_early_reach_is_used_in_place_of_the_reach_and_never_more_than_it() {
        // The place is 5000 mm off.
        let says = |beside_reach, early| {
            let settings = CrowdSettings {
                beside_reach,
                ..settings(5, early)
            };
            alone(settings, &[PLACE])
        };
        assert_eq!(says(8_000, 5_000), (6, "arrives"));
        assert_eq!(says(8_000, 4_999), (21, "arrives"));
        // 0 and less are off.
        assert_eq!(says(8_000, 0), (21, "arrives"));
        assert_eq!(says(8_000, -1), (21, "arrives"));
        // More than the reach is the reach.
        assert_eq!(says(5_000, Coord::MAX), (6, "arrives"));
        assert_eq!(says(4_999, Coord::MAX), (21, "stalls"));
        assert_eq!(says(0, 8_000), (21, "stalls"));
    }

    #[test]
    fn the_other_conditions_of_arriving_beside_hold_early_too() {
        // Nobody at rest.
        assert_eq!(alone(settings(5, 8_000), &[]), (21, "stalls"));
        // The nearest unit ahead is on its way, sent north, and a unit at rest
        // is beyond it.
        let mesh = open(20_000);
        let mut crowd = Crowd::new(settings(5, 8_000));
        let asked = still(&mut crowd, &mesh, START);
        let ahead = still(&mut crowd, &mesh, p(3_000, 10_000));
        still(&mut crowd, &mesh, p(4_500, 10_000));
        send(&mut crowd, &mesh, asked, PLACE);
        send(&mut crowd, &mesh, ahead, p(3_000, 18_000));
        assert_eq!(first(&mut crowd, &mesh, asked), (21, "stalls"));
        // No sight of the place: ground the shape of a U, with two arms 2 m
        // wide and 4 m apart, joined at the bottom. At y = 5 m the place is
        // over the gap between the arms, at y = 1 m along the bottom.
        let corners = [
            p(0, 0),
            p(2_000, 0),
            p(2_000, 2_000),
            p(2_000, 6_000),
            p(0, 6_000),
            p(6_000, 0),
            p(6_000, 2_000),
            p(8_000, 0),
            p(8_000, 6_000),
            p(6_000, 6_000),
        ];
        let polygons: [&[u32]; 3] = [&[0, 1, 2, 3, 4], &[1, 5, 6, 2], &[5, 7, 8, 9, 6]];
        let mesh = NavMesh::from_polygons(&corners, &polygons).unwrap();
        for (y, expected) in [(5_000, (21, "stalls")), (1_000, (6, "arrives"))] {
            let mut crowd = Crowd::new(settings(5, 8_000));
            still(&mut crowd, &mesh, p(7_000, y));
            let asked = still(&mut crowd, &mesh, p(1_000, y));
            send(&mut crowd, &mesh, asked, p(7_000, y));
            assert_eq!(first(&mut crowd, &mesh, asked), expected, "{y}");
        }
    }

    #[test]
    fn a_unit_that_has_stood_is_asked_in_every_tick_after() {
        // The nearest unit ahead is on its way, so the unit is not held off its
        // place on tick 6 or on the three after. That unit is stopped after
        // tick 9, and the unit arrives in the next.
        let mesh = open(20_000);
        let mut crowd = Crowd::new(settings(5, 8_000));
        let asked = still(&mut crowd, &mesh, START);
        let ahead = still(&mut crowd, &mesh, p(3_000, 10_000));
        send(&mut crowd, &mesh, asked, PLACE);
        send(&mut crowd, &mesh, ahead, p(3_000, 18_000));
        assert_eq!(said(&mut crowd, &mesh, 9), []);
        assert!(crowd.stop(ahead));
        assert_eq!(first(&mut crowd, &mesh, asked), (10, "arrives"));
    }

    #[test]
    fn a_swap_of_spots_has_its_turn_before_the_early_test() {
        // A group of two: the mate on its spot, 2 m ahead of the member, whose
        // spot is 5 m ahead. On tick 6 the member has got no nearer for 5 ticks
        // and could arrive beside its spot, as the mate is at rest on the walk
        // to it: with swaps off it does. With swaps on it swaps first, and on
        // tick 12, when the new route has got no nearer for 5 ticks, it arrives
        // beside its new spot, which the mate, that cannot move, is still on.
        for (spot_swap_after, tick) in [(0, 6), (5, 12)] {
            let mesh = open(20_000);
            let mut crowd = Crowd::new(CrowdSettings {
                spot_swap_after,
                ..settings(5, 8_000)
            });
            let member = still(&mut crowd, &mesh, START);
            let mate = still(&mut crowd, &mesh, p(3_000, 10_000));
            let spots = [PLACE, p(3_000, 10_000)].map(|at| mesh.nearest(at, 0).unwrap());
            let route = mesh.find_path_toward(START, p(3_000, 10_000), 500).unwrap();
            let group = crowd
                .move_group(&[&mesh], &[member, mate], route, &spots)
                .unwrap();
            assert_eq!(
                said(&mut crowd, &mesh, 30),
                [
                    (1, Event::Arrived(mate)),
                    (tick, Event::Arrived(member)),
                    (tick, Event::GroupArrived(group)),
                ],
                "swaps after {spot_swap_after}"
            );
            let (own, theirs) = if spot_swap_after == 0 {
                (spots[0], spots[1])
            } else {
                (spots[1], spots[0])
            };
            assert_eq!(crowd.home(member), Some(own.point));
            assert_eq!(crowd.home(mate), Some(theirs.point));
        }
    }

    #[test]
    fn the_order_of_the_units_does_not_change_who_arrives_early_or_when() {
        // Two units sent to one place, one behind the other, with a unit at rest
        // ahead of both. On tick 6 the front one arrives and the one behind does
        // not, as the front one was on its way at the start of the tick. On tick
        // 7 it is at rest, and the one behind arrives too.
        let mesh = open(20_000);
        let at = [START, p(3_000, 10_000), p(4_500, 10_000)];
        let orders = [
            [0, 1, 2],
            [0, 2, 1],
            [1, 0, 2],
            [1, 2, 0],
            [2, 0, 1],
            [2, 1, 0],
        ];
        for order in orders {
            let mut crowd = Crowd::new(settings(5, 8_000));
            let mut ids = [None; 3];
            for k in order {
                ids[k] = Some(still(&mut crowd, &mesh, at[k]));
            }
            let [behind, front, _] = ids.map(Option::unwrap);
            for id in [behind, front] {
                send(&mut crowd, &mesh, id, PLACE);
            }
            assert_eq!(
                said(&mut crowd, &mesh, 30),
                [(6, Event::Arrived(front)), (7, Event::Arrived(behind))],
                "{order:?}"
            );
        }
    }
}

#[cfg(test)]
mod spin_tests {
    //! A unit that drives, going home beside the corner of a building, does not
    //! turn to and fro for good: see "Units that drive" in the module docs. The
    //! home is set by hand, as no call sets a unit's home apart from its place.

    use super::*;
    use crate::live::ObstacleKind;

    /// The point `far` millimetres from (0, 0), `degrees` round from the east.
    fn along(degrees: u32, far: i32) -> Point {
        let (cos, sin) = angle(degrees).unit();
        let part = |unit: i32| ((i64::from(unit) * i64::from(far)) >> 30) as Coord;
        Point::new(part(cos), part(sin))
    }

    fn angle(degrees: u32) -> Angle {
        Angle(((u64::from(degrees) << 32) / 360) as u32)
    }

    #[test]
    fn a_driving_unit_goes_home_past_a_corner() {
        // Open ground with a building whose corner is at (0, 0), and another
        // whose face is 5 m from that corner to the north-east.
        let side = 100_000;
        let corners = [
            Point::new(-side, -side),
            Point::new(side, -side),
            Point::new(side, side),
            Point::new(-side, side),
        ];
        let mut mesh = NavMesh::from_polygons(&corners, &[[0, 1, 2, 3]]).unwrap();
        let building = [Point::new(0, 0), along(225, 10_000), along(300, 10_000)];
        mesh.add_obstacle(&building, ObstacleKind::Blocked).unwrap();
        let at = |out: i32, aside: i32| {
            let (a, b) = (along(45, out), along(135, aside));
            Point::new(a.x + b.x, a.y + b.y)
        };
        let second = [
            at(5_000, -5_000),
            at(15_000, -5_000),
            at(15_000, 5_000),
            at(5_000, 5_000),
        ];
        mesh.add_obstacle(&second, ObstacleKind::Blocked).unwrap();

        // At rest 3 m north of the corner, with its home a few centimetres off.
        let from = mesh.nearest(Point::new(0, 3_000), 0).unwrap();
        let home = mesh.nearest(Point::new(-100, 57), 0).unwrap();
        let limits =
            Kinematics::per_second(3_500, 12_000, 3_000, 6_000, 1_820, 20).driving(angle(10));
        let settings = CrowdSettings::for_groups(3_500);
        let mut crowd = Crowd::new(settings);
        let spec = AgentSpec {
            layer: 0,
            limits,
            weight: 1,
        };
        let unit = crowd.add(spec, from, Angle::HALF);
        crowd.agents[0].home = Some(home.point);
        crowd.agents[0].home_ground = HomeGround::Of(home.poly);

        let mut events = Vec::new();
        let reach = i64::from(settings.follow.arrive_reach);
        let there = (1..=600).find(|_| {
            crowd.tick(&[&mesh], &mut events);
            let at = crowd.agent(unit).unwrap().at.point;
            crate::geom::dist(at, home.point) <= reach
        });
        assert!(
            there.is_some(),
            "at {:?}",
            crowd.agent(unit).unwrap().at.point
        );
    }
}
