//! Finding a robot on a map that it has.
mod common;
use common::*;
use std::time::Instant;
use thunderjaw_core::*;
use thunderjaw_mapping::*;
use thunderjaw_slam::{Error, *};

/// The world as a map at the lidar's height.
pub fn known(d: &Driven) -> OccupancyGrid {
    let mut map = OccupancyGrid::<f64>::new(MapSettings::default()).unwrap();
    let grid = map.grid_over(&Bounds::new([-0.2, -0.2], [d.size[0] + 0.2, d.size[1] + 0.2]));
    map.draw(&grid, |cell| { let p = grid.center(cell); if Occupancy::<3>::clearance(&d.world, &Point3::new(p.x, p.y, 0.45)).unwrap() > 0.0 { CellState::Free } else { CellState::Occupied } });
    map
}

#[derive(Debug, Default, Clone, Copy)]
pub struct Told { rms: f64, worst: f64, turned: f64, found: f64, driven: f64, wrong: f64, ms: f64, slowest: f64, sure: f64, fits: f64, least: f64, looks: usize }

/// `found` is the time from which on it was never again more than 0.5 m off.
pub fn track(d: &Driven, place: &Place, localizer: &Localizer, start: &dyn Fn(Transform2) -> Start, from: f64) -> Told {
    let begin = d.readings[0].time + Duration::from_secs(from);
    let mut tracked = localizer.start(place, &start(d.at(begin).to_planar())).unwrap();
    let mut told = Told { least: 1.0, ..Default::default() };
    let (mut offs, mut n) = (vec![], 0.0);
    for reading in d.readings.iter().filter(|reading| reading.time >= begin) {
        let clock = Instant::now();
        let Some(fits) = localizer.hear(place, &mut tracked, reading).unwrap() else { continue };
        let took = clock.elapsed().as_secs_f64() * 1e3;
        told.ms += took; told.slowest = told.slowest.max(took); n += 1.0; told.fits += fits; told.least = told.least.min(fits);
        let Some(at) = localizer.located(&tracked) else { offs.push((reading.time, 99.0, 0.0, 0.0)); continue };
        let off = at.pose.minus(&d.at(reading.time).to_planar());
        offs.push((reading.time, off.linear.norm(), off.angular.abs().to_degrees(), at.sure));
    }
    let bad = |off: &(Time, f64, f64, f64)| off.1 > 0.5 || off.2 > 10.0;
    let first = offs.iter().rposition(bad).map_or(0, |k| k + 1);
    let good = &offs[first..];
    let count = good.len().max(1) as f64;
    told.found = if good.len() < 5 { 999.0 } else { (good[0].0 - begin).as_secs::<f64>() };
    let until = good.first().map_or(d.truth.last().unwrap().0, |g| g.0);
    told.driven = d.truth.windows(2).filter(|t| t[0].0 >= begin && t[1].0 <= until).map(|t| (t[1].1.translation - t[0].1.translation).norm()).sum();
    told.wrong = offs[..first].iter().filter(|off| off.3 > 0.9).count() as f64;
    told.rms = (good.iter().map(|g| g.1 * g.1).sum::<f64>() / count).sqrt();
    told.turned = (good.iter().map(|g| g.2 * g.2).sum::<f64>() / count).sqrt();
    told.worst = good.iter().map(|g| g.1).fold(0.0, f64::max);
    told.sure = good.iter().map(|g| g.3).sum::<f64>() / count;
    (told.ms, told.fits, told.looks) = (told.ms / n, told.fits / n, offs.len());
    told
}

pub fn near(truth: Transform2) -> Start {
    Start::Near(truth.plus(&Twist2 { linear: Vector2::new(0.1, -0.1), angular: 0.05 }), Matrix::from_diagonal(&[0.01, 0.01, 0.0025].into()))
}

fn sum(name: &str, all: &[Told]) {
    let mean = |f: fn(&Told) -> f64| all.iter().map(f).sum::<f64>() / all.len() as f64;
    let most = |f: fn(&Told) -> f64| all.iter().map(f).fold(0.0, f64::max);
    let found = all.iter().filter(|t| t.found < 900.0).count();
    println!("{name:24} found {found}/{}, after {:.0} m (most {:.0}), sure of a wrong place {:.1}; rms {:.1} cm (most {:.1}), worst {:.0}, {:.2}°; sure {:.2}, fits {:.2}, least {:.2}; {:.2} ms, slowest {:.0}", all.len(), mean(|t| t.driven), most(|t| t.driven), mean(|t| t.wrong), mean(|t| t.rms) * 100.0, most(|t| t.rms) * 100.0, most(|t| t.worst) * 100.0, mean(|t| t.turned), mean(|t| t.sure), mean(|t| t.fits), all.iter().map(|t| t.least).fold(1.0, f64::min), mean(|t| t.ms), most(|t| t.slowest));
}

type Way<'a> = (&'a str, Localizer, &'a (dyn Fn(Transform2) -> Start + Sync), f64);
fn compare(trip: &Trip, seeds: std::ops::Range<u64>, ways: &[Way]) {
    let all: Vec<Vec<Told>> = std::thread::scope(|threads| {
        let jobs: Vec<_> = (0..4u64).map(|worker| { let seeds = seeds.clone(); threads.spawn(move || {
            let mut rows = vec![];
            for job in seeds.start * 3..seeds.end * 3 {
                if job % 4 != worker { continue }
                let Some((made, size)) = made(job % 3, job / 3) else { continue };
                let d = drive(&made, size, job / 3, trip);
                let place = Place::new(&known(&d), 0.3).unwrap();
                let row = ways.iter().map(|(_, localizer, start, from)| track(&d, &place, localizer, start, *from)).collect::<Vec<_>>();
                if row.iter().any(|t| t.driven > 30.0) { println!("  {}/{} {:.0?} of {:.0} m, wrong {:?}", job % 3, job / 3, row.iter().map(|t| t.driven).collect::<Vec<_>>(), d.long(), row.iter().map(|t| t.wrong).collect::<Vec<_>>()) }
                rows.push(row);
            }
            rows
        }) }).collect();
        jobs.into_iter().flat_map(|job| job.join().unwrap()).collect()
    });
    for (k, (name, ..)) in ways.iter().enumerate() { sum(name, &all.iter().map(|row| row[k]).collect::<Vec<_>>()) }
}

pub fn localizer() -> Localizer { Localizer { rig: rig(), ..Default::default() } }

/// One drive in each kind of place, side by side.
fn each(trip: &Trip, seed: u64, check: impl Fn(u64, &Driven, &Place) + Sync) {
    std::thread::scope(|threads| for kind in 0..3 { let check = &check; threads.spawn(move || {
        let (made, size) = made(kind, seed).unwrap();
        let d = drive(&made, size, seed, trip);
        check(kind, &d, &Place::new(&known(&d), 0.3).unwrap());
    }); });
}

#[test]
fn it_follows_a_robot() {
    for people in [0, 12] {
        each(&Trip { goals: 4, people, ..Trip::default() }, 1, |kind, d, place| {
            let told = track(d, place, &localizer(), &near, 0.0);
            assert!(told.found < 0.2 && told.rms < 0.05 && told.worst < 0.2 && told.turned < 1.0 && told.sure > 0.95, "{kind} {told:.3?}");
        });
    }
}

/// Offices with the same rooms on both sides, and aisles that look alike.
#[test]
fn it_finds_a_robot_that_was_put_down_anywhere() {
    each(&Trip { goals: 4, ..Trip::default() }, 1, |kind, d, place| {
        for start in [Start::Search, Start::Spread(10_000)] {
            let told = track(d, place, &localizer(), &|_| start.clone(), 0.0);
            assert!(told.driven < 40.0 && told.rms < 0.05, "{kind} {start:?} {told:.3?}");
        }
    });
}

#[test]
fn it_notices_that_it_was_told_wrong() {
    let far = |truth: Transform2| Start::Near(truth.plus(&Twist2 { linear: Vector2::new(4.0, 1.0), angular: 1.0 }), Matrix::from_diagonal(&[0.01, 0.01, 0.0025].into()));
    each(&Trip { goals: 4, people: 6, ..Trip::default() }, 1, |kind, d, place| {
        let told = track(d, place, &localizer(), &far, 0.0);
        assert!(told.driven < 20.0 && told.rms < 0.05, "{kind} {told:.3?}");
    });
}

/// A map that SLAM made, the next day.
#[test]
fn it_stands_on_a_map_that_slam_made() {
    each(&Trip { goals: 5, ..Trip::default() }, 0, |kind, d, _| {
        let slam = Slam2d { rig: rig(), ..Default::default() };
        let mut survey = slam.start().unwrap();
        for reading in &d.readings { slam.hear(&mut survey, reading).unwrap(); }
        let place = Place::new(survey.map(), 0.3).unwrap();
        let mut tracked = localizer().start(&place, &Start::Search).unwrap();
        let first = d.readings.iter().find(|reading| matches!(reading.value, Reading::Scan(_))).unwrap().time;
        let home = d.at(first).to_planar();
        let (mut worst, mut looks): (f64, _) = (0.0, 0);
        for reading in &d.readings {
            if localizer().hear(&place, &mut tracked, reading).unwrap().is_none() { continue }
            looks += 1;
            if looks < 150 { continue }
            let off = localizer().located(&tracked).unwrap().pose.minus(&(home.inverse() * d.at(reading.time).to_planar()));
            worst = worst.max(off.linear.norm());
        }
        assert!(looks > 300 && worst < 0.3, "{kind}: {worst} after {looks} looks");
    });
}

#[test]
fn it_says_when_it_knows_nothing() {
    each(&Trip { goals: 1, ..Trip::default() }, 1, |_, d, place| {
        let mut tracked = localizer().start(place, &Start::Search).unwrap();
        assert!(localizer().located(&tracked).is_none());
        for reading in d.readings.iter().filter(|reading| !matches!(reading.value, Reading::Scan(_))) { assert_eq!(localizer().hear(place, &mut tracked, reading).unwrap(), None) }
        assert!(localizer().located(&tracked).is_none());
        assert!(matches!(Localizer { beams: 0, ..localizer() }.start(place, &Start::Search), Err(Error::Setting(_))));
    });
    let nowhere = Place::new(&OccupancyGrid::<f64>::new(MapSettings::default()).unwrap(), 0.3).unwrap();
    assert!(localizer().start(&nowhere, &Start::Spread(100)).is_err());
}

#[test]
#[ignore]
fn counts() {
    let with = |count: usize, beams: usize, trust: f64| { let mut l = localizer(); l.filter.count = count; l.beams = beams; l.trust = trust; l };
    compare(&Trip::default(), 0..3, &[
        ("100", with(100, 60, 0.3), &near, 0.0), ("300", with(300, 60, 0.3), &near, 0.0), ("500", with(500, 60, 0.3), &near, 0.0), ("2000", with(2000, 60, 0.3), &near, 0.0),
        ("500, 30 beams", with(500, 30, 0.3), &near, 0.0), ("500, 180 beams", with(500, 180, 0.3), &near, 0.0),
        ("500, trust 0.1", with(500, 60, 0.1), &near, 0.0), ("500, trust 1", with(500, 60, 1.0), &near, 0.0),
    ]);
}

#[test]
#[ignore]
fn anywhere() {
    let with = |least: f64, trust: f64, places: usize| { let mut l = localizer(); l.least = least; l.trust = trust; l.places = places; l };
    let search: &(dyn Fn(Transform2) -> Start + Sync) = &|_| Start::Search;
    compare(&Trip::default(), 0..6, &[
        ("20 places", with(0.7, 0.3, 20), search, 0.0), ("5 places", with(0.7, 0.3, 5), search, 0.0), ("60 places", with(0.7, 0.3, 60), search, 0.0),
    ]);
}

/// Told a pose that is far from the truth, and with people walking about.
#[test]
#[ignore]
fn misled() {
    let with = |least: f64, spacing: f64| { let mut l = localizer(); l.least = least; l.search.spacing = spacing; l };
    let far = |truth: Transform2| Start::Near(truth.plus(&Twist2 { linear: Vector2::new(4.0, 1.0), angular: 1.0 }), Matrix::from_diagonal(&[0.01, 0.01, 0.0025].into()));
    let ways: &[Way] = &[("told wrong", with(0.7, 0.1), &far, 0.0), ("told right", with(0.7, 0.1), &near, 0.0), ("search", with(0.7, 0.1), &|_| Start::Search, 0.0), ("told wrong 0.6", with(0.6, 0.1), &far, 0.0), ("told wrong 0.8", with(0.8, 0.1), &far, 0.0)];
    compare(&Trip::default(), 0..2, ways);
    println!("with people");
    compare(&Trip { people: 12, ..Trip::default() }, 0..2, ways);
}
