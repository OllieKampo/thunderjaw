use std::cmp::Ordering;
use thunderjaw_core::Float;

/// Smallest first, in a heap that gives the largest first. Of two that are equal, the one that
/// has come further goes first, and then the lower number, so that no order is left to chance.
#[derive(Clone, Copy)]
pub(crate) struct Waiting<T> {
    pub promise: T, // the whole way through here, at best
    pub come: T,
    pub node: u32,
}
impl<T: Float> Ord for Waiting<T> {
    fn cmp(&self, other: &Self) -> Ordering {
        let by = |a: &T, b: &T| a.partial_cmp(b).unwrap_or(Ordering::Equal);
        by(&other.promise, &self.promise).then(by(&self.come, &other.come)).then(other.node.cmp(&self.node))
    }
}
impl<T: Float> PartialOrd for Waiting<T> {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> { Some(self.cmp(other)) }
}
impl<T: Float> PartialEq for Waiting<T> {
    fn eq(&self, other: &Self) -> bool { self.cmp(other).is_eq() }
}
impl<T: Float> Eq for Waiting<T> {}
