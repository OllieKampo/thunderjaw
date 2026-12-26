use super::{Hinge, Joint, State};
use crate::{Error, Inertia, Result, spatial::Rigid};
use thunderjaw_core::{Float, GRAVITY, Solid, Transform3, Twist3, Vector3};

/// A robot as data: links that hang on one another by joints, and a base that they all hang on.
/// It holds nothing that changes while the robot moves.
#[derive(Clone, Debug)]
pub struct ArticulatedBody<T: Float = f64> {
    pub gravity: Vector3<T>, // m/s²
    base: Base<T>,
    name: String,
    /// A parent always comes before its children, so every algorithm is a loop out or a loop in.
    links: Vec<Link<T>>,
    data: Vec<LinkData<T>>,
    base_data: Rigid<T>,
    /// The freedom that each freedom hangs on: the joints on one another, and all on the base.
    chain: Vec<Option<usize>>,
    sites: Vec<(String, Site<T>)>,
    parts: Vec<Part<T>>,
    feet: Option<Vec<usize>>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Base<T: Float = f64> {
    /// Bolted to the world, as an arm on a table.
    Fixed,
    /// Free to move, as the trunk of a robot that walks or flies.
    Floating(Inertia<T>),
}

#[derive(Clone, Debug, PartialEq)]
pub struct Link<T: Float = f64> {
    pub name: String,
    /// The link that it hangs on. `None` for the base.
    pub parent: Option<usize>,
    /// Where it is on its parent with the joint at zero. The joint sits at the link's origin.
    pub place: Transform3<T>,
    pub joint: Joint<T>,
    pub inertia: Inertia<T>,
}

/// A place on a link: a foot, a sensor, or the link itself.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Site<T: Float = f64> {
    /// `None` for the base.
    pub link: Option<usize>,
    pub place: Transform3<T>,
}

/// A solid part of a link, with which it touches the world.
#[derive(Clone, Debug, PartialEq)]
pub struct Part<T: Float = f64> {
    pub name: String,
    /// `None` for the base.
    pub link: Option<usize>,
    /// Its shape, and where that is on the link.
    pub solid: Solid<T>,
    /// How well it grips: the push along a surface that it stands, as a share of the push into it.
    pub friction: T,
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct LinkData<T: Float> {
    pub parent: Option<usize>,
    pub hinge: Hinge<T>,
    pub rigid: Rigid<T>,
}

impl<T: Float> ArticulatedBody<T> {
    pub fn new(name: &str, base: Base<T>) -> Result<Self> {
        let g = Vector3::new(T::zero(), T::zero(), T::lit(-GRAVITY));
        let inertia = match &base {
            Base::Fixed => Inertia::none(),
            Base::Floating(inertia) => {
                inertia.check(name)?;
                *inertia
            }
        };
        let root = Site { link: None, place: Transform3::identity() };
        Ok(Self {
            chain: (0..if let Base::Floating(_) = base { 6 } else { 0_usize }).map(|i| i.checked_sub(1)).collect(),
            gravity: g, base, name: name.to_owned(), links: vec![], data: vec![], base_data: Rigid::from(&inertia),
            sites: vec![(name.to_owned(), root)], parts: vec![], feet: None,
        })
    }

    /// Hangs a link on a part that is there already, and gives its number.
    pub fn add(&mut self, link: Link<T>) -> Result<usize> {
        let (at, name) = (self.links.len(), link.name.clone());
        link.inertia.check(&name)?;
        if link.parent.is_some_and(|parent| parent >= at) { return Err(Error::NoSuchName(format!("link {}", link.parent.unwrap()))) }
        if !(link.joint.axis.norm() - T::one()).abs().le(&T::lit(1e-3)) { return Err(Error::Impossible { link: name, why: "its joint has no axis" }) }
        if self.joint(&link.joint.name).is_ok() { return Err(Error::NameTaken(link.joint.name)) }
        self.mark(&name, Site { link: Some(at), place: Transform3::identity() })?;
        self.data.push(LinkData { parent: link.parent, hinge: Hinge::new(&link.joint, &link.place), rigid: Rigid::from(&link.inertia) });
        let first = self.first();
        self.chain.push(link.parent.map_or(first.checked_sub(1), |parent| Some(first + parent)));
        self.links.push(link);
        Ok(at)
    }

    /// Fixes something to a part of the body for good. It becomes one with the link, and its name
    /// still says where it is.
    pub fn weld(&mut self, name: &str, onto: Site<T>, inertia: &Inertia<T>) -> Result<Site<T>> {
        inertia.check(name)?;
        self.mark(name, onto)?;
        let moved = inertia.moved(&onto.place);
        let whole = self.inertia(onto.link).with(&moved);
        self.set_inertia(onto.link, whole)?;
        Ok(onto)
    }

    /// Gives a place a name.
    pub fn mark(&mut self, name: &str, site: Site<T>) -> Result<()> {
        if self.find(name).is_ok() { return Err(Error::NameTaken(name.to_owned())) }
        self.sites.push((name.to_owned(), site));
        Ok(())
    }

    /// Where a part with this name is: a link, the base, or something that was marked or welded on.
    pub fn find(&self, name: &str) -> Result<Site<T>> {
        let found = self.sites.iter().find(|(known, _)| known == name);
        found.map(|(_, site)| *site).ok_or_else(|| Error::NoSuchName(name.to_owned()))
    }

    /// The number of a joint, which is also the number of the link that it moves.
    pub fn joint(&self, name: &str) -> Result<usize> {
        self.links.iter().position(|link| link.joint.name == name).ok_or_else(|| Error::NoSuchName(name.to_owned()))
    }

    /// Gives a link, or the base, a part that touches things.
    pub fn cover(&mut self, part: Part<T>) -> Result<usize> {
        if part.link.is_some_and(|link| link >= self.links.len()) { return Err(Error::NoSuchName(format!("link {}", part.link.unwrap()))) }
        if self.part(&part.name).is_ok() { return Err(Error::NameTaken(part.name)) }
        self.parts.push(part);
        Ok(self.parts.len() - 1)
    }

    pub fn part(&self, name: &str) -> Result<usize> {
        self.parts.iter().position(|part| part.name == name).ok_or_else(|| Error::NoSuchName(name.to_owned()))
    }

    /// Says which parts it stands on, by name, where `feet` would not find the right ones.
    pub fn set_feet(&mut self, names: &[impl AsRef<str>]) -> Result<()> {
        self.feet = Some(names.iter().map(|name| self.part(name.as_ref())).collect::<Result<_>>()?);
        Ok(())
    }

    /// The parts that it stands on. If nobody said which: of every link that carries no other, the
    /// part that reaches furthest from its joint, and none on a body that is bolted down.
    pub fn feet(&self) -> Vec<usize> {
        if let Some(feet) = &self.feet { return feet.clone() }
        if !self.is_floating() { return vec![] }
        let is_last = |link: &usize| self.links.iter().all(|other| other.parent != Some(*link));
        let far = |&part: &usize| self.parts[part].solid.at.translation.norm();
        (0..self.links.len()).filter(is_last).filter_map(|link| {
            (0..self.parts.len()).filter(|&part| self.parts[part].link == Some(link)).max_by(|a, b| far(a).partial_cmp(&far(b)).expect("a finite place"))
        }).collect()
    }

    pub fn name(&self) -> &str { &self.name }
    pub fn base(&self) -> &Base<T> { &self.base }
    pub fn links(&self) -> &[Link<T>] { &self.links }
    pub fn parts(&self) -> &[Part<T>] { &self.parts }
    pub fn sites(&self) -> impl Iterator<Item = (&str, &Site<T>)> { self.sites.iter().map(|(name, site)| (name.as_str(), site)) }
    pub fn is_floating(&self) -> bool { matches!(self.base, Base::Floating(_)) }
    /// How many numbers its velocity has: one for each joint, and six for a base that floats.
    pub fn freedoms(&self) -> usize { self.first() + self.links.len() }
    /// The freedom of the first joint.
    pub(crate) fn first(&self) -> usize { if self.is_floating() { 6 } else { 0 } }
    pub(crate) fn chain(&self) -> &[Option<usize>] { &self.chain }

    pub fn inertia(&self, link: Option<usize>) -> Inertia<T> {
        match (link, &self.base) {
            (Some(link), _) => self.links[link].inertia,
            (None, Base::Floating(inertia)) => *inertia,
            (None, Base::Fixed) => Inertia::none(),
        }
    }

    /// Makes a link lighter or heavier, as training on many versions of a robot does.
    pub fn set_inertia(&mut self, link: Option<usize>, inertia: Inertia<T>) -> Result<()> {
        match link {
            Some(link) => {
                inertia.check(&self.links[link].name)?;
                self.links[link].inertia = inertia;
                self.data[link].rigid = Rigid::from(&inertia);
            }
            None => {
                inertia.check(&self.name)?;
                // What is welded to a bolted base moves nothing.
                if let Base::Floating(held) = &mut self.base {
                    *held = inertia;
                    self.base_data = Rigid::from(&inertia);
                }
            }
        }
        Ok(())
    }

    /// Changes what a joint is like: worn, stiffer, or with another range.
    pub fn change_joint(&mut self, link: usize, change: impl FnOnce(&mut Joint<T>)) {
        let Link { joint, place, .. } = &mut self.links[link];
        change(joint);
        self.data[link].hinge = Hinge::new(joint, place);
    }

    /// How well a part grips, for one that is wet or worn.
    pub fn set_friction(&mut self, part: usize, friction: T) { self.parts[part].friction = friction }

    pub fn mass(&self) -> T { self.links.iter().fold(self.base_data.mass, |sum, link| sum + link.inertia.mass) }

    /// At rest in this place, with every joint at zero.
    pub fn at_rest(&self, pose: Transform3<T>) -> State<T> {
        let zeros = vec![T::zero(); self.links.len()];
        State { pose, twist: Twist3::zero(), positions: zeros.clone(), velocities: zeros }
    }

    pub(crate) fn data(&self) -> (&Rigid<T>, &[LinkData<T>]) { (&self.base_data, &self.data) }

    /// Every number of the model in the other type.
    pub fn cast<U: Float>(&self) -> ArticulatedBody<U> {
        let n = |v: T| U::lit(v.to_f64());
        let v = |v: &Vector3<T>| v.map(n);
        let i = |i: &Inertia<T>| Inertia { mass: n(i.mass), center: v(&i.center), moment: i.moment.map(n) };
        let base = match &self.base { Base::Fixed => Base::Fixed, Base::Floating(inertia) => Base::Floating(i(inertia)) };
        let mut body = ArticulatedBody::new(&self.name, base).expect("it was fine before");
        body.gravity = v(&self.gravity);
        for link in &self.links {
            let j = &link.joint;
            let joint = Joint { axis: v(&j.axis).normalize(), kind: j.kind, name: j.name.clone(), damping: n(j.damping), rotor_inertia: n(j.rotor_inertia), friction: n(j.friction), range: j.range.map(|range| range.map(n)) };
            let link = Link { name: link.name.clone(), parent: link.parent, place: link.place.cast(), joint, inertia: i(&link.inertia) };
            body.data.push(LinkData { parent: link.parent, hinge: Hinge::new(&link.joint, &link.place), rigid: Rigid::from(&link.inertia) });
            body.links.push(link);
        }
        body.chain.clone_from(&self.chain);
        body.parts = self.parts.iter().map(|part| Part { name: part.name.clone(), link: part.link, solid: part.solid.cast(), friction: n(part.friction) }).collect();
        body.feet.clone_from(&self.feet);
        body.sites = self.sites.iter().map(|(name, site)| (name.clone(), Site { link: site.link, place: site.place.cast() })).collect();
        body
    }
}
