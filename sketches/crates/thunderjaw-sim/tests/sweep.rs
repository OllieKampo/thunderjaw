//! Sweeping a round robot, against walking along the same line and measuring all the way.
use thunderjaw_core::{CellState, Occupancy, Point, Rng, Vector};
use thunderjaw_sim::{Place, World, WorldGen};

/// Only passes on what the default sweep needs.
struct Walked<'a>(&'a World);
impl<const D: usize> Occupancy<D> for Walked<'_> where World: Occupancy<D> {
    fn is_free(&self, p: &Point<f64, D>) -> bool { self.0.is_free(p) }
    fn is_segment_free(&self, a: &Point<f64, D>, b: &Point<f64, D>) -> bool { self.0.is_segment_free(a, b) }
    fn state(&self, p: &Point<f64, D>) -> CellState { self.0.state(p) }
    fn clearance(&self, p: &Point<f64, D>) -> Option<f64> { self.0.clearance(p) }
}

fn compare<const D: usize>(world: &World, size: [f64; D], reach: f64) where World: Occupancy<D> {
    let mut rng = Rng::new(3);
    let (mut free, mut other) = (0, 0);
    let mut worst: f64 = 0.0;
    let rounds = 20_000;
    let mut took = [0.0; 2];
    for _ in 0..rounds {
        let from = Point::<f64, D>::from(Vector::from_fn(|i, _| rng.uniform::<f64>() * size[i]));
        let to = from + Vector::from_fn(|_, _| (rng.uniform::<f64>() - 0.5) * reach);
        let radius = 0.05 + 0.4 * rng.uniform::<f64>();
        let begin = std::time::Instant::now();
        let swept = world.is_sweep_free(&from, &to, radius);
        took[0] += begin.elapsed().as_secs_f64();
        let begin = std::time::Instant::now();
        let walked = Walked(world).is_sweep_free(&from, &to, radius);
        took[1] += begin.elapsed().as_secs_f64();
        free += usize::from(swept);
        if swept != walked {
            // Then the robot has to pass so close that both are right.
            let least = (0..=4000).map(|i| world.clearance(&from.lerp(&to, f64::from(i) / 4000.0)).unwrap()).fold(f64::MAX, f64::min);
            worst = worst.max((least - radius).abs());
            other += 1;
        }
    }
    println!("{D}D: {free} of {rounds} free, {other} differ, at most {:.4} m from touching; {:.2} us swept, {:.2} us walked", worst, took[0] / f64::from(rounds) * 1e6, took[1] / f64::from(rounds) * 1e6);
    assert!(free > rounds as usize / 20);
    assert!(worst < 0.005);
}

#[test]
fn sweeping_agrees_with_walking() {
    for place in [Place::Office { rooms: [4, 3], door_width: 1.0 }, Place::Hall { crates: 40 }] {
        let world = WorldGen { place, size: [30.0, 20.0], seed: 1, robot_radius: 0.3 }.build().unwrap().world;
        compare::<2>(&world, [30.0, 20.0], 8.0);
        compare::<3>(&world, [30.0, 20.0, 1.5], 8.0);
    }
}
