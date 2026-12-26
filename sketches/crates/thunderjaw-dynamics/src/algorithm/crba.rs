use crate::Snapshot;
use nalgebra::DMatrix;
use thunderjaw_core::Float;

impl<T: Float> Snapshot<'_, T> {
    /// How hard every joint is to move, and how much each one's motion loads the others. The rows
    /// are the base's twist, if it floats, and then the joints.
    /// The composite rigid body algorithm: Walker and Orin (1982).
    pub fn mass_matrix(&mut self) -> &DMatrix<T> {
        let (base, links) = self.body.data();
        let (size, first) = (self.body.freedoms(), self.body.freedoms() - links.len());
        let s = &mut *self.scratch;
        super::clear(&mut s.matrix, size, size);
        let m = &mut s.matrix;

        // Inward: each link becomes one with all that hangs on it.
        let whole = &mut s.whole;
        whole.clear();
        whole.extend(links.iter().map(|link| link.rigid).chain([*base]));
        for (i, link) in links.iter().enumerate().rev() {
            let moved = whole[i].to_parent(&s.looks[i].step);
            whole[link.parent.unwrap_or(links.len())].add(&moved);

            // What it takes to move only this joint, felt by every joint on the way to the base.
            let mut w = whole[i].times(&link.hinge.motion(T::one()));
            m[(first + i, first + i)] = link.hinge.along(&w) + link.hinge.rotor_inertia;
            let mut at = i;
            while let Some(parent) = links[at].parent {
                w = s.looks[at].step.wrench_to_parent(&w);
                at = parent;
                let load = links[at].hinge.along(&w);
                (m[(first + i, first + at)], m[(first + at, first + i)]) = (load, load);
            }
            if first > 0 {
                w = s.looks[at].step.wrench_to_parent(&w);
                for (row, load) in w.force.iter().chain(w.torque.iter()).enumerate() {
                    (m[(row, first + i)], m[(first + i, row)]) = (*load, *load);
                }
            }
        }
        if first > 0 {
            let whole = &whole[links.len()];
            let lever = whole.lever.cross_matrix();
            for i in 0..3 { m[(i, i)] = whole.mass }
            m.fixed_view_mut::<3, 3>(0, 3).copy_from(&-lever);
            m.fixed_view_mut::<3, 3>(3, 0).copy_from(&lever);
            m.fixed_view_mut::<3, 3>(3, 3).copy_from(&whole.moment);
        }
        m
    }
}
