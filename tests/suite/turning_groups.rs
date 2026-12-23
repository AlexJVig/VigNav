//! The four group runs of `random`, with every unit driving through its turns,
//! beside the same runs with every unit slowing for them.
//!
//! Each run is 12 maps with 4 groups of 10 units on each, run with
//! `Turning::Slowing`, and with `Turning::Driving` with a pivot of a half turn
//! and of a quarter turn. The two runs on open ground are also made with the
//! same units sent one by one to the same spots. The maps are run on threads,
//! and a run is measured once however many tests ask for it.

use std::sync::OnceLock;

use super::overlap::{Overlaps, Tally};
use super::random::groups_cross_random_maps_turning;
use super::support::*;

/// How the units of a run turn, in the order of [`measured`].
const TURNINGS: [Turning; 3] = [
    Turning::Slowing,
    Turning::Driving { pivot: Angle::HALF },
    Turning::Driving {
        pivot: Angle::QUARTER,
    },
];

/// The units of a group. Two units are of one group if their places in the run,
/// over this, are the same.
const GROUP: usize = 10;

/// One of the group runs of `random`.
struct Run {
    radius: Coord,
    /// Whether the maps are mazes, with 9 to 20 per cent of the ground
    /// blocked, or open ground.
    mazes: bool,
    /// How many times a member that reports is given a new route to its spot.
    regroups: u32,
}

const RUNS: [Run; 4] = [
    // Open ground, with no new routes.
    Run {
        radius: 500,
        mazes: false,
        regroups: 0,
    },
    // Open ground, with new routes.
    Run {
        radius: 500,
        mazes: false,
        regroups: 5,
    },
    // Mazes, with units one gap wide.
    Run {
        radius: 500,
        mazes: true,
        regroups: 5,
    },
    // Mazes, with units half a gap wide.
    Run {
        radius: 250,
        mazes: true,
        regroups: 5,
    },
];

/// The ticks of a run, before the 300 more that `random` runs after it.
const TICKS: u32 = 600;

/// What came of one run with one way of turning.
#[derive(Clone, Copy, Debug, Default)]
struct Outcome {
    /// Units that were given a route and arrived.
    arrived: usize,
    /// Routes given again after `Stalled` or `NeedsRoute`.
    new_routes: usize,
    /// The overlaps of two units of one group.
    mates: Tally,
    /// The overlaps of two units of different groups.
    others: Tally,
}

impl Outcome {
    fn add(mut self, other: &Outcome) -> Outcome {
        self.arrived += other.arrived;
        self.new_routes += other.new_routes;
        self.mates.add(other.mates);
        self.others.add(other.others);
        self
    }
}

/// `run` on the map of `seed`, with every unit turning as `turning` says, in
/// groups or, with `singly`, each by itself.
fn crossing(run: &Run, seed: u64, turning: Turning, singly: bool) -> Outcome {
    let mut over = None;
    let crossing = groups_cross_random_maps_turning(
        run.radius,
        |seed| if run.mazes { 8 + seed as usize } else { 0 },
        run.regroups,
        TICKS,
        singly,
        turning,
        seed..=seed,
        &mut |scenario| over = Some(scenario),
    );
    let overlaps = Overlaps::of(&over.expect("one map is run"));
    let mates = overlaps.tally_of(|a, b| a / GROUP == b / GROUP);
    let others = overlaps.tally_of(|a, b| a / GROUP != b / GROUP);
    // The worst of each is what `random` holds its own bars against.
    assert_eq!(
        (mates.worst, others.worst),
        (crossing.sustained_mates, crossing.sustained_others)
    );
    Outcome {
        arrived: crossing.arrived,
        new_routes: crossing.regrouped,
        mates,
        others,
    }
}

/// Run `number` of [`RUNS`] over its 12 maps, for each of [`TURNINGS`], in
/// groups or, with `singly`, each unit by itself.
fn measured(number: usize, singly: bool) -> [Outcome; 3] {
    static MEASURED: [[OnceLock<[Outcome; 3]>; 2]; 4] =
        [const { [const { OnceLock::new() }; 2] }; 4];
    *MEASURED[number][usize::from(singly)].get_or_init(|| {
        let cases = TURNINGS
            .into_iter()
            .flat_map(|turning| (1..=12_u64).map(move |seed| (turning, seed)));
        let outcomes = on_threads(cases, |(turning, seed)| {
            crossing(&RUNS[number], seed, turning, singly)
        });
        std::array::from_fn(|turning| {
            outcomes[12 * turning..12 * (turning + 1)]
                .iter()
                .fold(Outcome::default(), Outcome::add)
        })
    })
}

/// Holds run `number` to its bars on overlap. No two units, of one group or of
/// two, stay overlapped for 11 ticks running by more than 100 mm with a pivot
/// of a half turn, which is what `random` allows slowing units, or by more
/// than 150 mm with a pivot of a quarter turn.
fn kept_apart(number: usize) {
    let [_, half, quarter] = measured(number, false);
    for (driving, most) in [(half, 100.0), (quarter, 150.0)] {
        assert!(
            driving.mates.worst <= most && driving.others.worst <= most,
            "more than {most} mm: {driving:?}"
        );
    }
}

/// Holds run `number`, on open ground, to its bars: kept apart, and with a
/// pivot of a half turn no fewer arrive in groups than one by one, with a
/// pivot of a quarter turn no more than 10 fewer.
fn kept_apart_and_arriving(number: usize) {
    let made = on_threads([false, true], |singly| measured(number, singly));
    let ([_, half, quarter], [_, half_alone, quarter_alone]) = (made[0], made[1]);
    kept_apart(number);
    assert!(
        half.arrived >= half_alone.arrived,
        "a pivot of a half turn: {} in groups, {} one by one",
        half.arrived,
        half_alone.arrived
    );
    assert!(
        quarter.arrived + 10 >= quarter_alone.arrived,
        "a pivot of a quarter turn: {} in groups, {} one by one",
        quarter.arrived,
        quarter_alone.arrived
    );
}

#[test]
fn driving_units_in_groups_on_open_ground_keep_apart_and_arrive_about_as_well_as_one_by_one() {
    // Of 480 units, in groups and one by one: 360 and 354 slowing, 382 and
    // 371 with a pivot of a half turn, 373 and 364 with a quarter turn. The
    // most that two units stayed overlapped, of one group and of two: 1 and 2
    // mm slowing, 28 and 20 with a half turn, 6 and 2 with a quarter turn.
    kept_apart_and_arriving(0);
}

#[test]
fn driving_units_in_groups_given_new_routes_keep_apart_and_arrive_about_as_well_as_one_by_one() {
    // The same with a new route to its spot for a member that reports, up to
    // 5 times. In groups and one by one: 437 and 437 slowing, 462 and 456
    // with a half turn, 445 and 451 with a quarter turn. Overlapped: 4 and 3
    // mm slowing, 64 and 8 with a half turn, 22 and 3 with a quarter turn.
    kept_apart_and_arriving(1);
}

#[test]
fn driving_units_in_groups_one_gap_wide_keep_within_the_bar_on_overlap_in_mazes() {
    // Of one group and of two: 65 and 21 mm slowing, 66 and 56 with a half
    // turn, 106 and 109 with a quarter turn.
    kept_apart(2);
}

#[test]
fn driving_units_in_groups_half_a_gap_wide_keep_within_the_bar_on_overlap_in_mazes() {
    // Of one group and of two: 69 and 82 mm slowing, 6 and 78 with a half
    // turn, 73 and 142 with a quarter turn. These are gaps that two units
    // cannot quite pass in.
    kept_apart(3);
}

#[test]
fn as_many_driving_units_arrive_in_groups_as_slowing_ones_and_more_with_a_half_turn() {
    // Over the four runs together: 1305 units arrive slowing, 1404 with a
    // pivot of a half turn and 1337 with a quarter turn, on 1090, 892 and
    // 1014 new routes.
    let runs = on_threads(0..RUNS.len(), |number| measured(number, false));
    let [slowing, half, quarter]: [Outcome; 3] = std::array::from_fn(|turning| {
        runs.iter()
            .fold(Outcome::default(), |sum, run| sum.add(&run[turning]))
    });
    let all = format!("slowing {slowing:?}\nhalf {half:?}\nquarter {quarter:?}");
    assert!(half.arrived >= slowing.arrived + 50, "{all}");
    assert!(quarter.arrived >= slowing.arrived, "{all}");
}
