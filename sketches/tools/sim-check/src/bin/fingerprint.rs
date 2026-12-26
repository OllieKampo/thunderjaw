//! One number for each of several long runs. Every platform has to print the same.
use thunderjaw_sim_check as check;

/// `fingerprint` prints all of them, and `fingerprint mapped held` those two, each in both number types.
fn main() {
    let wanted: Vec<String> = std::env::args().skip(1).collect();
    macro_rules! print {
        ($($name:ident)*) => { $(
            if wanted.is_empty() || wanted.iter().any(|name| name == stringify!($name)) {
                println!("{0}_f64 {1:016x}\n{0}_f32 {2:016x}", stringify!($name), check::$name::<f64>(), check::$name::<f32>());
            }
        )* };
    }
    print!(explored surveyed mapped scanned trained touched moved navigated held shaped planned sensors logged filtered others tracked);
    for (name, print) in [("tuned", check::tuned as fn() -> u64), ("raced", || check::raced_f64()), ("fetched", || check::fetched_f64()), ("shared", || check::shared_f64())] {
        if wanted.is_empty() || wanted.iter().any(|one| one == name) { println!("{name}_f64 {:016x}", print()) }
    }
    if wanted.is_empty() || wanted.iter().any(|name| name == "busy") {
        let (f64s, f32s) = check::busy_run();
        println!("busy_f64 {f64s:016x}\nbusy_f32 {f32s:016x}");
    }
}
