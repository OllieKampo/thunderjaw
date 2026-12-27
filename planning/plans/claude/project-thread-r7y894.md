# Plan: `claude/project-thread-r7y894`

**Status:** Agreed 2026-12-27

**Part of:** phase 3 of the [core crate's roadmap](../../roadmaps/core.md), for G8 of [0.1.0](../../milestones/0.1.md)

## Objective

`thunderjaw-core` gets its clock, its random generator, its Gaussian and its error type. Every simulator, filter and planner takes its time steps and its noise from them, so a seed must mean the same run on every machine and in every later release. After 0.1.0 is published, a change to a draw changes what every seed means.

## Scope

- **In:** `Time`, `Duration`, `Rng`, `Gaussian` and `Error`, with the names of [sketch 1](../../../docs/sketches/01-core-types.md). `serde` for all but `Rng`.
- **Out:** the errors of frames (phase 4). A public square root of a covariance, and many draws from one, which come with the filters that need them (0.2.0, 0.3.0). Saving a generator part way through a run. A wall clock. Benchmarks.

## Acceptance criteria

1. A million steps of 2 ms land on exactly 2,000 s. At the end of its range a time stays there, and never wraps round or panics.
2. A time written as seconds comes back to the nanosecond if it is shorter than 97 days. The trial code loses some from 26 days.
3. A rate gives the nearest whole nanosecond. The trial code rounds 7 Hz the wrong way.
4. ChaCha8 gives the keystream of the published test vector. `uniform`, `below` and `gaussian` give what a separate Python program, written from the design page alone, gives for the same seeds.
5. A child generator gives the same draws however many its parent has made. The indexes 0 and `u64::MAX` give draws of their own. In the trial code the last index repeats its parent's.
6. An `f32` run sees the same noise as an `f64` run, rounded.
7. A million normal draws have the mean, variance, skew and kurtosis of the normal distribution within 4 standard errors, and as many in each of 100 equal shares as chance allows. A billion pass the same test, run by hand.
8. 100,000 samples of a `Gaussian` have its mean and covariance within 5 standard errors, also when one number has no variance or two always move together. A matrix that is no covariance is refused.
9. Draws give the stored bits on Linux, macOS and Windows.
10. `just check` passes, and `just targets` builds the crate without the standard library.

## Approach

1. **Errors.** `src/error.rs`: `Error` and `Result<T>`. It takes in the two reasons a stored transform is refused, and adds a time out of range and a matrix that is no covariance. Each says what was received and what is valid.
2. **Time.** `src/time.rs`: whole nanoseconds in an `i64`. `from_secs` panics on a number that is no time, as the standard library's does, and `try_from_secs` returns an error. Seconds are split into the whole and the rest before they are rounded, which is what keeps criterion 2. `div_steps` rounds down. Text files hold seconds, binary ones nanoseconds.
3. **The generator.** `src/noise.rs`, on `rand_chacha` without its default features. No type of it shows.
   - The seed is the first 8 bytes of ChaCha's key, and the rest are zero. Each draw takes 64-bit words in order.
   - `child(i)` takes its key from stream `i`, half way round the counter, where the parent's own draws never come.
   - `uniform` keeps as many top bits as the type holds. `below` follows Lemire (2019), `poisson` Knuth (1969), and `shuffle` is Fisher and Yates.
   - `gaussian` is the ziggurat of Marsaglia and Tsang (2000) with 256 layers. One word gives the layer, the sign and 53 bits of place. It is drawn in `f64` and then rounded.
4. **The tables and the second program.** `tests/draw_table/make.py` finds the layers in 60 digits, writes them to `src/noise/layers.rs`, and makes the expected draws with a ChaCha8 of its own.
5. **The Gaussian.** `Gaussian<N, T>`: `mean`, `covariance`, `sample`, `cast`, `is_finite`. Its root is Cholesky's with the largest share first, which allows no variance in some direction. Reading a stored one checks it.
6. **Stored bits.** Rows in `tests/same_bits.rs` for each kind of draw.

The core page gives each draw step by step. The README, changelog, decision and 0.1.0's *To settle* line change with the code.

## Commit points

- [x] `feat(core): add the error type`: step 1
- [x] `feat(core): add time in whole nanoseconds`: step 2
- [x] `feat(core): add the seeded generator`: steps 3 and 4
- [x] `feat(core): add the Gaussian`: step 5
- [x] `test(core): hold the draws to stored bits`: step 6

## Checks

- Reference values: the ChaCha8 vector for a zero key in draft-strombergson-chacha-test-vectors; the outer layer's edge and area in Marsaglia and Tsang; closed-form shares of the normal distribution.
- The edges: `below(0)`, a mean of zero, a chance of 0 and of 1, both ends of `i64`, a rate of 0 Hz.
- Every test runs in `f32` and `f64`, except those of whole numbers.

## Next step

All five commit points are done. Finish the branch with the `finish-branch` skill: records, description, review, pull request.

## In progress

Nothing.

## Decisions

- 2026-12-27: the developer agreed the plan, chose our own draws with the ziggurat over Box and Muller and over the `rand` crates, and asked for the pull request to be opened once the branch is reviewed.
- 2026-12-27: the ziggurat was tried on a billion draws. Mean -3.5e-5, variance 1.00004, skew sum -2e-4 and fourth moment 3.0001 were all within 1.7 standard errors, and chi-squared over 1,000 bins was 940 where 999 ± 45 is expected.
- 2026-12-27: 98.5% of its draws use one word, one multiplication and one comparison. The others compare with an exponential, and only 0.03% return a logarithm. So a new version of `libm` can hardly change a stored draw. With Box and Muller each draw is a logarithm and a cosine.
- 2026-12-27: speeds of one `f64` normal draw on an Intel Xeon at 2.8 GHz: Box and Muller 36.5 ns, this ziggurat 8.1 ns, `rand_distr` 6.5 ns. A child takes 56 ns. The root of a 6 by 6 covariance takes 246 ns, and of a 15 by 15 one 1.8 µs, against 3.7 µs in the trial code.
- 2026-12-27: the root was tried on 20,000 covariances of every rank, with units a million times apart, for 3, 6 and 15 numbers in both types. None was refused, and the worst was 8 roundings for each number off. When a covariance came from a product in which most digits cancel, 0.7 to 1.4% were refused, for they were no longer covariances.
- 2026-12-27: `below(0)`, a step of zero, a rate of 0 Hz, and a mean or a chance that is no number are mistakes in the program, so they panic and say what is valid, as dividing by zero does.
- 2026-12-27: `happens` and `poisson` draw in `f64` for both types too. In `f32` the least number above zero is 6e-8, so a chance of 1e-9 would come true 60 times too often.
- 2026-12-27: `poisson` takes pieces of 500 and not of 16, which an `f64` allows and which takes fewer draws.
- 2026-12-27: the sign of a normal draw is looked up in a list of two. As an `if` it took the draw from 7 to 10.6 ns, for the processor guesses wrong half the time.
- 2026-12-27: the root takes the first number with at least half the largest share left, not the one with the largest. The same 20,000 covariances were as well off. On 20,000 flat discs that face anywhere, the largest share chose another number in `f32` than in `f64` 65 times, which changes all the noise, and this rule never did.

## Tried and dropped

- `rand` and `rand_distr` for the draws. Their own book says that a minor release may change the values, and `rand_distr` has done so.
- Taking a child's key from stream `i + 1`, as the trial code does. The last index comes round to stream 0, the parent's own.

## Open questions

- Assumption: normal numbers are drawn in `f64` for both types, which on a microcontroller without `f64` hardware is slow. No crate draws noise there.
- Assumption: a covariance may have no variance in some direction, such as sideways for wheels that cannot slide.
