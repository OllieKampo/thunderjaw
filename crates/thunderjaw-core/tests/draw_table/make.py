"""Writes the layers of the ziggurat, and what the draws of some seeds must be.

`layers.rs` is part of the crate. `mod.rs` is what the crate is tested against,
made here from the design page (docs/core.md, "Seeded noise") with a ChaCha8 of
its own, so that the crate and this share no code.

    uv run --no-project python crates/thunderjaw-core/tests/draw_table/make.py
"""

import json
import math
from decimal import Decimal, getcontext
from itertools import count
from pathlib import Path

HERE = Path(__file__).parent
LAYERS = 256
# Far more digits than an f64 needs.
getcontext().prec = 60

LAYERS_HEADER = """\
//! The layers of the ziggurat. Written by `tests/draw_table/make.py`; do not edit.

/// How far each layer reaches, from the lowest up. The first is the width of
/// a box with the area of the lowest layer and its tail.
#[rustfmt::skip]
pub static EDGES: [f64; 257] = [
"""
LAYERS_MIDDLE = """\
];

/// The height of the curve exp(-x²/2) at each edge.
#[rustfmt::skip]
pub static HEIGHTS: [f64; 257] = [
"""
DRAWS_HEADER = """\
//! What the draws of some seeds must be. Written by `make.py`; do not edit.

/// The draws of one generator. Each kind starts from its first word.
pub struct Draws {
    pub seed: u64,
    /// The index of a child, then of a child of that one, and so on.
    pub children: &'static [u64],
    pub uniform: &'static [f64],
    /// A limit, and a number below it.
    pub below: &'static [(u64, u64)],
    /// A chance, and whether it came true.
    pub happens: &'static [(f64, bool)],
    /// A mean, and a count.
    pub poisson: &'static [(f64, u32)],
    /// The numbers from 0 to 9 in a random order.
    pub shuffled: [u32; 10],
    /// Some of the unit normals, each with its place in the order.
    pub normal: &'static [(usize, f64)],
    /// A covariance of three numbers, column after column, and a sample
    /// whose mean is zero.
    pub samples: &'static [([f64; 9], [f64; 3])],
}

#[rustfmt::skip]
pub const DRAWS: &[Draws] = &[
"""
NAMES_HEADER = """\
];

/// A seed, the name of a child, then of a child of that one, and so on, and
/// its first uniform draws.
pub type Named = (u64, &'static [&'static str], [f64; 4]);

#[rustfmt::skip]
pub const NAMED: &[Named] = &[
"""


# The layers


def height(x):
    return (-x * x / 2).exp()


def tail(x):
    """The area under the curve from x on, by its continued fraction."""
    below = x
    for k in range(400, 0, -1):
        below = x + k / below
    return height(x) / below


def edges(reach):
    """The edges if the lowest layer reaches this far, and what is left over
    under the peak: more than zero if it reaches too far."""
    area = reach * height(reach) + tail(reach)
    found = [area / height(reach), reach]
    while len(found) < LAYERS:
        top = area / found[-1] + height(found[-1])
        if top >= 1:
            return found, Decimal(-1)
        found.append((-2 * top.ln()).sqrt())
    return found, 1 - area / found[-1] - height(found[-1])


def layers():
    low, high = Decimal("3.6"), Decimal("3.7")
    while high - low > Decimal("1e-40"):
        middle = (low + high) / 2
        if edges(middle)[1] > 0:
            high = middle
        else:
            low = middle
    return [*edges(high)[0], Decimal(0)]


EDGES = layers()


# The generator


def chacha(key, block, stream, rounds=8):
    """The 64 bytes of one block."""
    mask = 2**32 - 1
    halves = [block & mask, block >> 32, stream & mask, stream >> 32]
    words = [int.from_bytes(key[i : i + 4], "little") for i in range(0, 32, 4)]
    start = [0x61707865, 0x3320646E, 0x79622D32, 0x6B206574, *words, *halves]
    now = start.copy()

    def step(a, b, c, d, turn):
        now[a] = (now[a] + now[b]) & mask
        mixed = now[d] ^ now[a]
        now[d] = (mixed << turn | mixed >> (32 - turn)) & mask

    def quarter(a, b, c, d):
        step(a, b, c, d, 16)
        step(c, d, a, b, 12)
        step(a, b, c, d, 8)
        step(c, d, a, b, 7)

    for _ in range(rounds // 2):
        for i in range(4):
            quarter(i, 4 + i, 8 + i, 12 + i)
        for i in range(4):
            quarter(i, 4 + (i + 1) % 4, 8 + (i + 2) % 4, 12 + (i + 3) % 4)
    ends = ((a + b) & mask for a, b in zip(start, now))
    return b"".join(end.to_bytes(4, "little") for end in ends)


class Generator:
    def __init__(self, key):
        self.key = key
        self.words = self.stream()

    def stream(self):
        for block in count():
            data = chacha(self.key, block, 0)
            for i in range(0, 64, 8):
                yield int.from_bytes(data[i : i + 8], "little")

    def child(self, index):
        return Generator(chacha(self.key, 2**63, index)[:32])

    def named(self, name):
        key, name = self.key, name.encode()
        parts = [name[i : i + 8] for i in range(0, len(name), 8)]
        for number in [len(name), *(int.from_bytes(p, "little") for p in parts)]:
            key = chacha(key, 2**63 + 1, number)[:32]
        return Generator(key)

    def uniform(self):
        return (next(self.words) >> 11) / 2**53

    def below(self, limit):
        while True:
            product = next(self.words) * limit
            if product % 2**64 >= 2**64 % limit:
                return product >> 64

    def poisson(self, mean):
        found = 0
        while mean > 0:
            piece = min(mean, 500.0)
            mean -= piece
            product = self.uniform()
            while product > math.exp(-piece):
                found += 1
                product *= self.uniform()
        return found

    def shuffled(self, items):
        for last in range(len(items) - 1, 0, -1):
            other = self.below(last + 1)
            items[last], items[other] = items[other], items[last]
        return items

    def logarithm(self):
        return -(1 - Decimal(self.uniform())).ln()

    def normal(self):
        """A unit normal, and the way it was found."""
        while True:
            word = next(self.words)
            layer = word % 256
            sign = -1 if word & 256 else 1
            x = (word >> 11) / 2**53 * float(EDGES[layer])
            if x < float(EDGES[layer + 1]):
                return sign * x, "inside"
            if layer == 0:
                while True:
                    a = self.logarithm() / EDGES[1]
                    if 2 * self.logarithm() > a * a:
                        return sign * float(EDGES[1] + a), "tail"
            low, high = height(EDGES[layer]), height(EDGES[layer + 1])
            if low + (high - low) * Decimal(self.uniform()) < height(Decimal(x)):
                return sign * x, "edge"


def root(covariance, epsilon):
    """The root of a covariance as a list of columns, or None if it has none."""
    size = len(covariance)
    every = range(size)
    variances = [covariance[i][i] for i in every]
    largest = max(0.0, *variances)
    limit = 32 * size * epsilon * largest

    def only_rounding(off):
        return all(abs(off(i, j)) <= limit for i in every for j in every)

    if not only_rounding(lambda i, j: covariance[i][j] - covariance[j][i]):
        return None
    left = [row.copy() for row in covariance]
    columns = [[0.0] * size for _ in every]
    taken = set()
    while True:
        has = {
            i: left[i][i]
            for i in every
            if i not in taken and left[i][i] > max(0.0, 8 * size * epsilon * variances[i])
        }
        if not has:
            break
        step = min(i for i in has if has[i] >= max(has.values()) / math.pi)
        deviation = math.sqrt(has[step])
        column = [0.0 if i in taken else left[i][step] / deviation for i in every]
        taken.add(step)
        if all(column[i] ** 2 <= left[i][i] + limit for i in every):
            columns[step] = column
            left = [[left[i][j] - column[i] * column[j] for j in every] for i in every]
    return columns if only_rounding(lambda i, j: left[i][j]) else None


def sample(generator, covariance):
    columns = root(covariance, 2**-52) or root(covariance, 2**-23)
    units = [generator.normal()[0] for _ in covariance]
    return [
        sum(column[i] * unit for column, unit in zip(columns, units))
        for i in range(len(covariance))
    ]


# What is written


CASES = [(0, []), (1, []), (2**64 - 1, []), (1, [0]), (1, [2**64 - 1]), (1, [3, 5])]
# Of the words for the last but one limit nearly half are not taken, and the
# low half of a product with the one before is often exactly zero.
LIMITS = [1, 2, 10, 1000, *[2**62] * 6, *[2**63 + 1] * 6, 2**64 - 1]
MEANS = [0.0, 0.5, 3.0, 20.0, 1234.5]
CHANCES = [0.0, 0.1, 0.25, 0.5, 0.5, 0.5, 0.75, 1.0]
NORMALS = 20_000
# Shorter than 8 bytes, as long, and longer, and one after another.
NAMES = [[""], ["rover"], ["platform"], ["rover/lidar"], ["warehouse-7/lidar"]]
NAMES += [["käfer/gps"], ["rover", "lidar"], ["rover/lidar", "noise", ""]]
# The first number has 0.75, 0.31832, 0.3183 and 0.1 of what the third has, around
# the 1/π = 0.31831 where a step takes the third before it. In the two after them
# the second is the first over again, but for what an f32 rounds.
COVARIANCES = [
    [[first, 0.5, 0.2], [0.5, 2.0, 0.3], [0.2, 0.3, 4.0]]
    for first in [3.0, 1.27328, 1.2732, 0.4]
]
COVARIANCES += [
    [[1.0, 1.0, 0.0], [1.0, 1.0 + off, 0.0], [0.0, 0.0, 4.0]]
    for off in (2**-25, -(2**-25))
]
# What a turn into another frame and back leaves of a number without variance,
# in an f64, in an f32, and in an f32 where it is a number that explains too
# much of the next. Then a number that has little variance, but does have it,
# and a line that was turned in an f32 until it hardly goes along the first.
COVARIANCES += [
    [[0.04, 0.0, 0.0], [0.0, -5e-19, 0.0], [0.0, 0.0, 0.01]],
    [[-1e-9, 2e-9, 0.0], [2e-9, 0.04, 1e-9], [0.0, 1e-9, 0.01]],
    [[1e-12, 1e-7, 0.0], [1e-7, 0.0, 0.0], [0.0, 0.0, 1.0]],
    [[1e-8, 0.0, 5e-5], [0.0, 0.04, 0.0], [5e-5, 0.0, 1.0]],
    [
        [0.00013924, 0.05015002, -0.02426787],
        [0.05015002, 18.0625, -8.740549],
        [-0.02426787, -8.740549, 4.229604],
    ],
]


def rows(numbers):
    return "".join(f"    {float(number)!r},\n" for number in numbers)


def listed(items):
    return "&[" + ", ".join(items) + "]"


def case(seed, children):
    def fresh():
        generator = Generator(seed.to_bytes(8, "little") + bytes(24))
        for index in children:
            generator = generator.child(index)
        return generator

    uniform, below, happens, poisson = fresh(), fresh(), fresh(), fresh()
    normal, samples = fresh(), fresh()
    kept, edge = [], 0
    for place in range(NORMALS):
        value, how = normal.normal()
        edge += how == "edge"
        # Every one in the tail, the first few of each other way, and one now
        # and then, which is wrong if a word too many was taken before it.
        if (
            how == "tail"
            or place < 10
            or how == "edge"
            and edge <= 10
            or place % 1000 == 999
        ):
            kept.append(f"({place}, {value!r})")
    parts = [
        f"seed: {seed}",
        f"children: {listed(map(str, children))}",
        f"uniform: {listed(repr(uniform.uniform()) for _ in range(20))}",
        f"below: {listed(f'({limit}, {below.below(limit)})' for limit in LIMITS)}",
        f"happens: {listed(f'({chance}, {str(happens.uniform() < chance).lower()})' for chance in CHANCES)}",
        f"poisson: {listed(f'({mean!r}, {poisson.poisson(mean)})' for mean in MEANS)}",
        f"shuffled: {fresh().shuffled(list(range(10)))}",
        f"normal: {listed(kept)}",
        f"samples: {listed(f'({[x for column in zip(*c) for x in column]}, {sample(samples, c)})' for c in COVARIANCES)}",
    ]
    return (
        "    Draws {\n" + "".join(f"        {part},\n" for part in parts) + "    },\n"
    )


def named_case(seed, names):
    generator = Generator(seed.to_bytes(8, "little") + bytes(24))
    for name in names:
        generator = generator.named(name)
    uniform = [generator.uniform() for _ in range(4)]
    texts = listed(json.dumps(name, ensure_ascii=False) for name in names)
    return f"    ({seed}, {texts}, {uniform}),\n"


def write(path, text):
    path.write_text(text, encoding="utf-8", newline="\n")


def main():
    # Test vector TC1 of draft-strombergson-chacha-test-vectors-00.
    first = chacha(bytes(32), 0, 0)
    assert first.hex().startswith("3e00ef2f895f40d67f5bb8e81f09a5a1")
    heights = map(height, EDGES)
    text = LAYERS_HEADER + rows(EDGES) + LAYERS_MIDDLE + rows(heights) + "];\n"
    write(HERE.parents[1] / "src" / "noise" / "layers.rs", text)
    draws = "".join(case(*c) for c in CASES)
    names = "".join(named_case(seed, n) for seed in (0, 2**64 - 1) for n in NAMES)
    write(HERE / "mod.rs", DRAWS_HEADER + draws + NAMES_HEADER + names + "];\n")


if __name__ == "__main__":
    main()
