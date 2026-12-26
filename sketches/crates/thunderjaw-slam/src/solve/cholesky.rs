use std::collections::BTreeSet;
use thunderjaw_core::{Float, Matrix, Vector};

/// A symmetric matrix of blocks, N by N numbers each, of which most are zero. A pose graph makes
/// one: a block for each pose, and one for each two poses that an edge joins.
#[derive(Clone, Debug)]
pub struct Blocks<const N: usize, T: Float> {
    pub diagonal: Vec<Matrix<T, N, N>>,
    /// The others, once each: row, column, and the block. The same place may come twice.
    pub others: Vec<(u32, u32, Matrix<T, N, N>)>,
}

/// The order in which to solve for the blocks, and which blocks the solution will touch. It
/// depends only on which blocks there are, not on what is in them.
#[derive(Clone, Debug)]
pub struct Order {
    place: Vec<u32>,        // of each block in the order
    columns: Vec<Vec<u32>>, // for each place, the later places that it reaches
}

impl Order {
    /// Always the block with the fewest neighbours next: solving for it joins all of them to each
    /// other, and that is what costs. Tinney and Walker (1967).
    pub fn new(size: usize, joined: impl Iterator<Item = (u32, u32)>) -> Self {
        let mut near = vec![BTreeSet::new(); size];
        for (a, b) in joined.filter(|(a, b)| a != b) {
            near[a as usize].insert(b);
            near[b as usize].insert(a);
        }
        let mut waiting: BTreeSet<(usize, u32)> = near.iter().enumerate().map(|(block, near)| (near.len(), block as u32)).collect();
        let mut place = vec![0; size];
        let mut columns = Vec::with_capacity(size);
        while let Some((_, block)) = waiting.pop_first() {
            place[block as usize] = columns.len() as u32;
            let around = std::mem::take(&mut near[block as usize]);
            for &a in &around {
                waiting.remove(&(near[a as usize].len(), a));
                near[a as usize].remove(&block);
                near[a as usize].extend(around.iter().filter(|&&b| b != a));
                waiting.insert((near[a as usize].len(), a));
            }
            columns.push(around.into_iter().collect::<Vec<_>>());
        }
        for column in &mut columns {
            column.iter_mut().for_each(|block| *block = place[*block as usize]);
            column.sort_unstable();
        }
        Self { place, columns }
    }

    /// Solves `matrix * x = right`, by Cholesky's way. Nothing if the matrix is not positive
    /// definite, with the block where that showed.
    pub fn solve<const N: usize, T: Float>(&self, matrix: &Blocks<N, T>, right: &[Vector<T, N>]) -> Result<Vec<Vector<T, N>>, usize> {
        let size = self.columns.len();
        // The matrix, in the order's own columns.
        let mut diagonal = vec![Matrix::<T, N, N>::zeros(); size];
        let mut below: Vec<Vec<Matrix<T, N, N>>> = self.columns.iter().map(|column| vec![Matrix::zeros(); column.len()]).collect();
        for (block, value) in matrix.diagonal.iter().enumerate() { diagonal[self.place[block] as usize] = *value }
        for (row, column, value) in &matrix.others {
            let (row, column) = (self.place[*row as usize], self.place[*column as usize]);
            let (low, high, value) = if row > column { (column, row, *value) } else { (row, column, value.transpose()) };
            let at = self.columns[low as usize].binary_search(&high).expect("the order knows every block");
            below[low as usize][at] += value;
        }
        let mut lower = Vec::with_capacity(size); // the factor's own diagonal
        for k in 0..size {
            let Some(factor) = diagonal[k].cholesky() else { return Err(self.place.iter().position(|&place| place as usize == k).unwrap_or(0)) };
            let factor = factor.unpack();
            let column = std::mem::take(&mut below[k]);
            let column: Vec<Matrix<T, N, N>> = column.iter().map(|value| {
                let mut across = value.transpose();
                factor.solve_lower_triangular_mut(&mut across);
                across.transpose()
            }).collect();
            // What this column takes away from the later ones that it reaches.
            for (i, &to) in self.columns[k].iter().enumerate() {
                let across = column[i].transpose();
                diagonal[to as usize] -= column[i] * across;
                let mut at = 0;
                for (j, &row) in self.columns[k].iter().enumerate().skip(i + 1) {
                    while self.columns[to as usize][at] != row { at += 1 }
                    below[to as usize][at] -= column[j] * across;
                }
            }
            below[k] = column;
            lower.push(factor);
        }
        let mut x: Vec<Vector<T, N>> = vec![Vector::zeros(); size];
        for (block, value) in right.iter().enumerate() { x[self.place[block] as usize] = *value }
        for k in 0..size {
            lower[k].solve_lower_triangular_mut(&mut x[k]);
            let here = x[k];
            for (value, &to) in below[k].iter().zip(&self.columns[k]) { x[to as usize] -= value * here }
        }
        for k in (0..size).rev() {
            let mut here = x[k];
            for (value, &to) in below[k].iter().zip(&self.columns[k]) { here -= value.tr_mul(&x[to as usize]) }
            lower[k].tr_solve_lower_triangular_mut(&mut here);
            x[k] = here;
        }
        Ok(self.place.iter().map(|&place| x[place as usize]).collect())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::{DMatrix, DVector};
    use thunderjaw_core::Rng;

    /// Against nalgebra's solver for full matrices.
    fn agrees<const N: usize, T: Float>(little: f64) {
        let mut rng = Rng::new(4);
        for size in 1..30 {
            let mut any = || T::lit(rng.uniform::<f64>() - 0.5);
            let mut full = DMatrix::<T>::zeros(size * N, size * N);
            let mut blocks = Blocks::<N, T> { diagonal: vec![], others: vec![] };
            for i in 0..size {
                let part = Matrix::<T, N, N>::from_fn(|_, _| any());
                blocks.diagonal.push(part * part.transpose() + Matrix::identity() * T::lit(size as f64));
                full.view_mut((i * N, i * N), (N, N)).copy_from(&blocks.diagonal[i]);
            }
            for _ in 0..size {
                let (i, j) = ((any().to_f64().abs() * 2.0 * size as f64) as usize, (any().to_f64().abs() * 2.0 * size as f64) as usize);
                if i == j { continue }
                let part = Matrix::<T, N, N>::from_fn(|_, _| any());
                blocks.others.push((i as u32, j as u32, part));
                let mut at = full.view_mut((i * N, j * N), (N, N));
                at += part;
                let mut at = full.view_mut((j * N, i * N), (N, N));
                at += part.transpose();
            }
            let right: Vec<Vector<T, N>> = (0..size).map(|_| Vector::from_fn(|_, _| any())).collect();
            let order = Order::new(size, blocks.others.iter().map(|&(a, b, _)| (a, b)));
            let found = order.solve(&blocks, &right).unwrap();
            let all = full.cholesky().unwrap().solve(&DVector::from_iterator(size * N, right.iter().flat_map(|part| part.iter().copied())));
            for (i, part) in found.iter().enumerate() { for k in 0..N { assert!((part[k] - all[i * N + k]).abs().to_f64() < little) } }
        }
    }
    #[test]
    fn it_solves_like_a_full_matrix() { agrees::<3, f64>(1e-13); agrees::<6, f64>(1e-13); agrees::<3, f32>(1e-5); agrees::<6, f32>(1e-5) }

    #[test]
    fn it_says_where_it_fails() {
        let mut blocks = Blocks::<3, f64> { diagonal: vec![Matrix::identity(); 4], others: vec![(0, 1, Matrix::identity() * 0.1)] };
        blocks.diagonal[2] = Matrix::zeros();
        assert_eq!(Order::new(4, [(0, 1)].into_iter()).solve(&blocks, &[Vector::zeros(); 4]), Err(2));
    }
}
