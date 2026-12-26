use thunderjaw_core::{Float, Rng};
use thunderjaw_tracking::{Assignment, Costs, Greedy, Hungarian, gate};

/// Every way there is, by hand: the lowest total, with `price` for each row left out.
fn best<T: Float>(costs: &Costs<T>, price: T, row: usize, taken: u32) -> T {
    if row == costs.rows() {
        return T::zero();
    }
    let alone = price + best(costs, price, row + 1, taken);
    (0..costs.columns()).filter(|c| taken >> c & 1 == 0).fold(alone, |low, c| match costs.get(row, c) {
        Some(cost) => low.min(cost + best(costs, price, row + 1, taken | 1 << c)),
        None => low,
    })
}

fn total<T: Float>(costs: &Costs<T>, price: T, given: &[Option<usize>]) -> T {
    let mut taken = vec![false; costs.columns()];
    given.iter().enumerate().fold(T::zero(), |sum, (row, column)| {
        sum + column.map_or(price, |c| {
            assert!(!std::mem::replace(&mut taken[c], true), "a column was given out twice");
            costs.get(row, c).expect("a forbidden pair")
        })
    })
}

fn against_every_way<T: Float>(close: f64) {
    let mut rng = Rng::new(1);
    let (mut worse, mut skipped) = (0, 0);
    let runs = 40_000;
    for run in 0..runs {
        let (rows, columns) = (rng.below(6) as usize, rng.below(7) as usize);
        let forbidden = rng.uniform::<f64>() * 0.7;
        let whole = run % 3 == 0; // small whole numbers, so that many pairs cost the same
        let mut costs = Costs::<T>::new(rows, columns, |_, _| {
            let cost = rng.uniform::<f64>() * 20.0 - 10.0;
            if rng.uniform::<f64>() < forbidden { T::INFINITY } else { T::lit(if whole { cost.round() } else { cost }) }
        });
        let price = if run % 2 == 0 { T::lit(rng.uniform::<f64>() * 10.0 - 5.0) } else { T::lit(1000.0) };
        costs.skip = (run % 2 == 0).then_some(price);
        let given = Hungarian.solve(&costs);
        let (found, lowest) = (total(&costs, price, &given).to_f64(), best(&costs, price, 0, 0).to_f64());
        assert!((found - lowest).abs() <= close, "{costs:?}: {found} and {lowest}");
        let greedy = total(&costs, price, &Greedy.solve(&costs)).to_f64();
        assert!(greedy >= lowest - close);
        worse += usize::from(greedy > lowest + close);
        skipped += given.iter().filter(|c| c.is_none()).count();
    }
    println!("greedy was worse in {:.1}% of the runs, {skipped} rows went without", worse as f64 / runs as f64 * 100.0);
}

#[test]
fn hungarian_finds_the_lowest_total() {
    against_every_way::<f64>(1e-9);
    against_every_way::<f32>(1e-3);
}

#[test]
fn a_cheap_pair_can_force_a_dear_one() {
    let costs = Costs::new(2, 2, |r, c| [[1.0, 2.0], [2.0, 9.0]][r][c]);
    assert_eq!(Greedy.solve(&costs), [Some(0), Some(1)]);
    assert_eq!(Hungarian.solve(&costs), [Some(1), Some(0)]);
}

#[test]
fn gates_agree_with_the_tables() {
    for (share, numbers, table) in [
        (0.99, 1, 6.6349), (0.99, 2, 9.2103), (0.99, 3, 11.3449), (0.95, 1, 3.8415), (0.95, 2, 5.9915),
        (0.95, 3, 7.8147), (0.999, 2, 13.8155), (0.999, 3, 16.2662), (0.5, 6, 5.3481),
    ] {
        assert!((gate::<f64>(share, numbers) - table).abs() < 1e-4, "{share} {numbers}: {}", gate::<f64>(share, numbers));
        assert!((gate::<f32>(share as f32, numbers) - table as f32).abs() < 2e-2, "{share} {numbers}: {}", gate::<f32>(share as f32, numbers));
    }
}
