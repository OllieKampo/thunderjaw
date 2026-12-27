"""Writes mod.rs, the table of motions and where each one ends.

A motion is written as a 4 by 4 matrix, and where it ends is the exponential
of that matrix. This sums the exponential's own series in exact fractions, so
it shares no formula with the crate that is tested against it.

    uv run --no-project python crates/thunderjaw-core/tests/exp_table/make.py
"""

import math
import struct
from decimal import Decimal, localcontext
from fractions import Fraction
from pathlib import Path

HEADER = """\
//! Motions and where each one ends. Written by `make.py`; do not edit.

/// The straight part and the turn of a motion, each as x, y and z, and where
/// it ends: x, y and z, and the quaternion as x, y, z and w. Both types hold
/// each number of a motion exactly.
pub type Row = ([f64; 3], [f64; 3], [f64; 3], [f64; 4]);

#[rustfmt::skip]
pub const TABLE: &[Row] = &[
"""

# From no turn at all to just under half a turn, in radians.
ANGLES = [0, 1e-30, 1e-12, 1e-7, 1e-6, 1e-4, 1e-3, 0.01, 0.09, 0.1, 0.5, 1, 2, 3]
ANGLES += [math.pi - 1e-3, math.pi - 1e-6]
# An axis and the straight part that goes with it. The last is a motion on
# the floor, which the transforms in the plane are held to as well.
WAYS = [
    ((0.48, -0.6, 0.64), (1.5, 0.3, -0.8)),
    ((-2 / 3, 1 / 3, -2 / 3), (-0.2, 40.0, 7.0)),
    ((0, 0, 1), (0.7, -0.4, 0)),
]
# Far more than an f64 needs, and it keeps the fractions short.
BITS = 500


def single(value):
    """The f32 nearest to a number, as a fraction."""
    return Fraction(struct.unpack("f", struct.pack("f", value))[0])


def times(a, b):
    """The product of two 4 by 4 matrices, to BITS binary places."""
    scale = 2**BITS
    four = range(4)
    return [
        [
            Fraction(round(scale * sum(a[i][k] * b[k][j] for k in four)), scale)
            for j in four
        ]
        for i in four
    ]


def exponential(straight, turn):
    """1 + m + m²/2! + m³/3! + ..., until nothing is left to add."""
    (x, y, z), (a, b, c) = straight, turn
    zero = Fraction(0)
    motion = [[zero, -c, b, x], [c, zero, -a, y], [-b, a, zero, z], [zero] * 4]
    term = total = [[Fraction(int(i == j)) for j in range(4)] for i in range(4)]
    count = 0
    while any(map(any, term)):
        count += 1
        share = Fraction(1, count)
        term = times(term, [[share * entry for entry in row] for row in motion])
        total = [[p + q for p, q in zip(*rows)] for rows in zip(total, term)]
    return total


def quaternion(m):
    """The quaternion of a rotation matrix whose turn is under half a turn."""
    with localcontext(prec=120):
        square = 1 + m[0][0] + m[1][1] + m[2][2]
        root = (Decimal(square.numerator) / Decimal(square.denominator)).sqrt()
        root = Fraction(root)
    apart = (m[2][1] - m[1][2], m[0][2] - m[2][0], m[1][0] - m[0][1])
    return [*(value / (2 * root) for value in apart), root / 2]


def written(numbers):
    return "[" + ", ".join(repr(float(number)) for number in numbers) + "]"


def main():
    rows = []
    for angle in ANGLES:
        for axis, straight in WAYS:
            straight = [single(value) for value in straight]
            turn = [single(angle * value) for value in axis]
            assert math.hypot(*turn) < math.pi, "f32 rounded it past half a turn"
            end = exponential(straight, turn)
            place = [row[3] for row in end[:3]]
            parts = straight, turn, place, quaternion(end)
            rows.append(f"    ({', '.join(map(written, parts))}),\n")
    text = HEADER + "".join(rows) + "];\n"
    Path(__file__).with_name("mod.rs").write_text(text, encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
