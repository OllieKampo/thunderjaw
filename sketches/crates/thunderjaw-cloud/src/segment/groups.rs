/// Which things belong together, while pairs of them are being joined: a disjoint set. Tarjan (1975).
pub struct Groups {
    above: Vec<usize>, // the way to the one that stands for the group, which has itself here
    size: Vec<usize>,  // of a group, kept at the one that stands for it
}

impl Groups {
    /// Each thing is a group of its own.
    pub fn new(count: usize) -> Self { Self { above: (0..count).collect(), size: vec![1; count] } }

    /// The one that stands for this one's group. Halves the way there, so the next look is quicker.
    fn top(&mut self, mut one: usize) -> usize {
        while self.above[one] != one {
            self.above[one] = self.above[self.above[one]];
            one = self.above[one];
        }
        one
    }

    pub fn join(&mut self, a: usize, b: usize) {
        let (mut large, mut small) = (self.top(a), self.top(b));
        if large == small { return }
        if self.size[large] < self.size[small] { (large, small) = (small, large) }
        self.above[small] = large;
        self.size[large] += self.size[small];
    }

    /// Every group, each with its members in rising order.
    pub fn lists(mut self) -> Vec<Vec<usize>> {
        let mut lists = vec![vec![]; self.above.len()];
        for one in 0..self.above.len() { lists[self.top(one)].push(one) }
        lists.retain(|list| !list.is_empty());
        lists
    }
}
