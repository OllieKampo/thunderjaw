mod common;
use thunderjaw_core::*;
use thunderjaw_mapping::*;

struct Boxes<const D: usize> { grid: Grid<D>, blocked: Vec<bool> }
impl<const D: usize> Boxes<D> {
    fn any(size: [usize; D], share: f64, rng: &mut Rng) -> Self {
        let grid = Grid { low: Point::from([-1.3; D]), cell: 0.1, size };
        Self { blocked: (0..grid.len()).map(|_| rng.uniform::<f64>() < share).collect(), grid }
    }
    fn room(&self, p: &Point<f64, D>) -> f64 {
        (0..self.grid.len()).filter(|i| self.blocked[*i]).map(|i| {
            let c = self.grid.center(self.grid.cell(i));
            Bounds { low: c, high: c }.grown(0.05).distance(p)
        }).fold(f64::INFINITY, f64::min)
    }
}
impl<const D: usize> Occupancy<D> for Boxes<D> {
    fn is_free(&self, p: &Point<f64, D>) -> bool { self.grid.cell_at(p).is_some_and(|c| !self.blocked[self.grid.index(c)]) }
    fn is_segment_free(&self, _: &Point<f64, D>, _: &Point<f64, D>) -> bool { unreachable!() }
}

fn field_is_exact<const D: usize>(sizes: [[usize; D]; 3]) {
    let mut rng = Rng::new(3);
    for round in 0..60 {
        let size = sizes[round % 3];
        let mut world = Boxes::any(size, [0.0, 0.002, 0.02, 0.2, 0.9][round % 5], &mut rng);
        let reach = [0.35, 0.8, f64::INFINITY][round % 3];
        let mut field = DistanceField::new(&world, world.grid, reach).unwrap();
        for change in 0..3 {
            for i in 0..world.grid.len() {
                let expect = world.room(&world.grid.center(world.grid.cell(i))).min(reach);
                let told = field.distances()[i];
                assert!(told == expect || (told - expect).abs() < 1e-12, "{round} {change} {i}: {told} {expect}");
            }
            let mut boxes = vec![];
            for _ in 0..rng.below(4) {
                let low = std::array::from_fn(|i| rng.below(size[i] as u64) as usize);
                let high: [usize; D] = std::array::from_fn(|i| (low[i] + rng.below(4) as usize).min(size[i] - 1));
                let area = Bounds { low: world.grid.center(low), high: world.grid.center(high) }.grown(0.05);
                for cell in world.grid.cells_in(&area).collect::<Vec<_>>() { world.blocked[world.grid.index(cell)] = rng.below(2) == 0 }
                boxes.push(area);
            }
            field.update(&world, &boxes);
            assert!(field == DistanceField::new(&world, world.grid, reach).unwrap(), "{round} {change}");
        }
    }
}
#[test]
fn a_distance_field_is_exact_and_stays_so() {
    field_is_exact([[40, 1], [1, 30], [23, 37]]);
    field_is_exact([[9, 11, 7], [1, 1, 12], [6, 14, 3]]);
}
