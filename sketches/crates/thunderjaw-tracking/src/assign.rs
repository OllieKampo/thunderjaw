use thunderjaw_core::Float;

/// What it costs to give each column to each row. Anything that is not a finite number, such as
/// infinity, forbids the pair.
#[derive(Clone, Debug, PartialEq)]
pub struct Costs<T: Float = f64> {
    rows: usize,
    columns: usize,
    values: Vec<T>, // row by row
    /// What it costs to leave a row with nothing. `None` leaves a row out only if it must be.
    pub skip: Option<T>,
}

impl<T: Float> Costs<T> {
    pub fn new(rows: usize, columns: usize, mut cost: impl FnMut(usize, usize) -> T) -> Self {
        let values = (0..rows * columns).map(|i| cost(i / columns, i % columns)).collect();
        Self { rows, columns, values, skip: None }
    }

    pub fn rows(&self) -> usize { self.rows }
    pub fn columns(&self) -> usize { self.columns }

    /// `None` for a pair that is forbidden.
    pub fn get(&self, row: usize, column: usize) -> Option<T> {
        Some(self.values[row * self.columns + column]).filter(|cost| cost.is_finite())
    }

    /// What `skip` stands for: with none given, more than any choice of pairs could ever save.
    fn price(&self) -> T {
        self.skip.unwrap_or_else(|| {
            let finite = || self.values.iter().copied().filter(|cost| cost.is_finite());
            let most = finite().fold(T::zero(), |a, b| a.max(b));
            let least = finite().fold(T::zero(), |a, b| a.min(b));
            (most - least) * T::lit(self.rows.min(self.columns) as f64 + 1.0) + T::one()
        })
    }
}

/// Decides who gets what. Trackers give detections to tracks this way, and a team of robots can
/// share out its goals with the same call.
pub trait Assignment<T: Float = f64> {
    /// The column that each row gets, if any. No column is given out twice.
    fn solve(&self, costs: &Costs<T>) -> Vec<Option<usize>>;
}

/// Takes the cheapest pair first, then the cheapest of what is left. Quick, and wrong whenever a
/// cheap pair forces a dear one. As a tracker's solver this is nearest-neighbour association.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Greedy;

impl<T: Float> Assignment<T> for Greedy {
    fn solve(&self, costs: &Costs<T>) -> Vec<Option<usize>> {
        let price = costs.price();
        let mut pairs: Vec<_> = (0..costs.rows)
            .flat_map(|row| (0..costs.columns).map(move |column| (row, column)))
            .filter_map(|(row, column)| Some((costs.get(row, column)?, row, column)))
            .filter(|(cost, ..)| *cost <= price)
            .collect();
        pairs.sort_by(|a, b| a.partial_cmp(b).expect("every cost is finite"));
        let (mut given, mut taken) = (vec![None; costs.rows], vec![false; costs.columns]);
        for (_, row, column) in pairs {
            if given[row].is_none() && !taken[column] {
                (given[row], taken[column]) = (Some(column), true);
            }
        }
        given
    }
}

/// Finds the lowest total there is. As a tracker's solver this is global-nearest-neighbour
/// association. Kuhn (1955) and Munkres (1957), in the form that adds one row at a time along
/// the shortest path, so its work grows with rows² × columns.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Hungarian;

impl<T: Float> Assignment<T> for Hungarian {
    fn solve(&self, costs: &Costs<T>) -> Vec<Option<usize>> {
        let price = costs.price();
        let mut given: Vec<Option<usize>> = vec![None; costs.rows];
        let mut owner: Vec<Option<usize>> = vec![None; costs.columns];
        // What each row pays and each column is worth. No pair ever costs less than the two
        // together, and the pairs in use cost exactly that, which proves that they are the best.
        let (mut pays, mut worth) = (vec![T::zero(); costs.rows], vec![T::zero(); costs.columns]);

        for start in 0..costs.rows {
            // The shortest way from the new row to each column, where each step forward takes a
            // column and each step back asks its owner to find another.
            let mut far = vec![T::INFINITY; costs.columns];
            let mut via = vec![start; costs.columns];
            let mut done = vec![false; costs.columns];
            let mut asked = vec![(start, T::zero())]; // rows on the way, and how far they are
            let mut without = (T::INFINITY, start); // the nearest row that would rather go without
            let end = loop {
                let (row, reached) = asked[asked.len() - 1];
                let alone = reached + price - pays[row];
                if alone < without.0 {
                    without = (alone, row);
                }
                let mut nearest: Option<usize> = None;
                for column in (0..costs.columns).filter(|c| !done[*c]) {
                    if let Some(cost) = costs.get(row, column) {
                        let length = reached + cost - pays[row] - worth[column];
                        if length < far[column] {
                            (far[column], via[column]) = (length, row);
                        }
                    }
                    if far[column] < nearest.map_or(T::INFINITY, |n| far[n]) {
                        nearest = Some(column);
                    }
                }
                match nearest.filter(|column| far[*column] <= without.0) {
                    None => break None,
                    Some(column) => match owner[column] {
                        None => break Some(column),
                        Some(next) => {
                            done[column] = true;
                            asked.push((next, far[column]));
                        }
                    },
                }
            };

            // Prices move so that the way just found costs nothing extra.
            let length = end.map_or(without.0, |column| far[column]);
            for (row, reached) in &asked {
                pays[*row] += length - *reached;
            }
            for column in (0..costs.columns).filter(|c| done[*c]) {
                worth[column] -= length - far[column];
            }
            // Then everyone on the way hands over, from the far end back to the new row.
            let mut free = end.or_else(|| given[without.1].take());
            while let Some(column) = free {
                let row = via[column];
                owner[column] = Some(row);
                free = given[row].replace(column);
                if row == start {
                    break;
                }
            }
        }
        given
    }
}
