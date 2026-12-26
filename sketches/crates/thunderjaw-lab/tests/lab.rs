use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
use thunderjaw_core::Rng;
use thunderjaw_lab::*;

fn bowl(setting: &Setting, seed: u64) -> std::result::Result<Scores, Problem> {
    let (x, y) = (setting.real("x")?, setting.real("y")?);
    let luck = Rng::new(seed).gaussian(0.0, 0.3);
    Ok([("off", (x - 0.3).powi(2) + (y.ln() - 1.0).powi(2) + luck), ("cost", x + y)].into())
}
fn bowl_space() -> Space { Space::new().real("x", 0.0, 1.0).log("y", 0.1, 100.0) }
fn every_search() -> [Method; 5] {
    [Random::default().into(), Grid { steps: 6 }.into(), Halving::default().into(), CmaEs::default().into(), Bayes::default().into()]
}
fn bowl_experiment(search: Method) -> Experiment {
    let start = Setting::new().with("x", 0.9).with("y", 50.0);
    Experiment { seeds: 5, budget: 200, fresh: 20, start: Some(start), search, ..Experiment::new("bowl", bowl_space(), Goal::least("off")) }
}

#[test]
fn threads_do_not_matter() {
    let folder = std::env::temp_dir().join(format!("lab-{}", std::process::id()));
    std::fs::create_dir_all(&folder).unwrap();
    for (i, search) in every_search().into_iter().enumerate() {
        let e = bowl_experiment(search);
        let run = |threads: usize| {
            let path = folder.join(format!("{i}-{threads}.jsonl"));
            // Runs that end in another order than they began.
            let objective = |setting: &Setting, seed: u64| {
                std::thread::sleep(std::time::Duration::from_micros(seed * 37 % 200));
                bowl(setting, seed)
            };
            let results = Runner { threads, record: Some(path.clone()) }.run(&e, &objective).unwrap();
            (results, std::fs::read(path).unwrap())
        };
        let (one, one_file) = run(1);
        let (many, many_file) = run(7);
        assert_eq!(one, many);
        assert_eq!(one_file, many_file);
        let gain = one.gain().unwrap().unwrap();
        assert!(gain.sure() && gain.after < 0.5 && gain.change.runs == 20, "{gain}");
        // A record says as much as the results do.
        assert_eq!(Results::load(folder.join(format!("{i}-1.jsonl"))).unwrap(), one);
    }
    std::fs::remove_dir_all(folder).unwrap();
}

#[test]
fn goes_on_from_its_record() {
    let path = std::env::temp_dir().join(format!("lab-resume-{}.jsonl", std::process::id()));
    let e = bowl_experiment(CmaEs::default().into());
    let whole = Runner { threads: 3, record: Some(path.clone()) }.run(&e, &bowl).unwrap();
    let file = std::fs::read(&path).unwrap();
    // Cut off in the middle of a line, as when the power goes.
    std::fs::write(&path, &file[..file.len() / 2]).unwrap();
    let runs = AtomicU64::new(0);
    let counted = |setting: &Setting, seed: u64| { runs.fetch_add(1, Relaxed); bowl(setting, seed) };
    let again = Runner { threads: 2, record: Some(path.clone()) }.run(&e, &counted).unwrap();
    assert_eq!(again, whole);
    assert_eq!(std::fs::read(&path).unwrap(), file);
    let all = file.iter().filter(|byte| **byte == b'\n').count() as u64 - 1;
    assert!(runs.load(Relaxed) < all * 6 / 10, "{} of {all} runs were done again", runs.load(Relaxed));
    // Another experiment does not write into it.
    let other = Experiment { seed: 1, ..e };
    assert!(matches!(Runner { threads: 1, record: Some(path.clone()) }.run(&other, &bowl), Err(Error::OtherExperiment)));
    assert_eq!(std::fs::read(&path).unwrap(), file);
    std::fs::remove_file(path).unwrap();
}

#[test]
fn stops_when_asked() {
    let e = bowl_experiment(Random::default().into());
    let results = Runner { threads: 4, record: None }.run_watched(&e, &e.search, &bowl, &mut |run| {
        if run.done == 33 { std::ops::ControlFlow::Break(()) } else { std::ops::ControlFlow::Continue(()) }
    }).unwrap();
    assert!(results.stopped);
    assert_eq!(results.trials.iter().map(|trial| trial.runs.len()).sum::<usize>(), 33);
}

#[test]
fn budgets_are_kept_and_used() {
    for search in [Method::from(Random {}), Halving::default().into(), CmaEs::default().into(), Bayes::default().into(), Bayes { batch: 3, ..Default::default() }.into()] {
        for budget in [37, 200, 611] {
            let e = Experiment { seeds: 18, budget, fresh: 0, ..bowl_experiment(search.clone()) };
            let runs = AtomicU64::new(0);
            Runner::default().run(&e, &|s: &Setting, seed: u64| { runs.fetch_add(1, Relaxed); bowl(s, seed) }).unwrap();
            let runs = runs.load(Relaxed);
            assert!(runs <= budget.max(18), "{search:?} took {runs} of {budget}");
            if budget > 200 { assert!(runs * 10 >= budget * 7, "{search:?} took only {runs} of {budget}") }
        }
    }
    let big = Experiment { search: Grid { steps: 100 }.into(), ..bowl_experiment(Random {}.into()) };
    assert_eq!(Runner::default().run(&big, &bowl).unwrap_err().to_string(), "the grid has 10000 settings, and the budget has room for 39");
}

#[test]
fn what_makes_a_setting_worse() {
    let e = Experiment { seeds: 4, limits: vec![Limit::at_most("hits", 0.0), Limit { over: Over::Mean, ..Limit::at_least("room", 0.5) }], ..Experiment::new("", bowl_space(), Goal::least("time")) };
    let scores = |time: f64, hits: f64, room: f64| Scores::from([("time", time), ("hits", hits), ("room", room)]);
    let mark = |runs: Vec<Scores>| Trial { setting: Setting::new(), runs: (0..).zip(runs).collect() }.mark(&e, 0..4).unwrap().unwrap();
    let sorted = [
        mark(vec![scores(2.0, 0.0, 0.6), scores(3.0, 0.0, 0.4), scores(2.0, 0.0, 0.9), scores(3.0, 0.0, 0.9)]),
        mark(vec![scores(9.0, 0.0, 0.6); 4]),
        mark(vec![scores(1.0, 0.0, 0.4); 4]),                                       // too little room
        mark(vec![scores(1.0, 0.0, 0.9), scores(1.0, 0.0, 0.9), scores(1.0, 0.0, 0.9), scores(1.0, 1.0, 0.9)]), // one hit
        mark(vec![scores(1.0, 0.0, 0.9), scores(1.0, 0.0, 0.9), scores(1.0, 0.0, 0.9), Scores::failed("fell over")]),
        mark(vec![Scores::failed("fell over"); 4]),
    ];
    assert!(sorted.windows(2).all(|two| two[0].order(&two[1]).is_lt() && two[0].beats(&two[1])), "{sorted:#?}");
    // A score that is not a number is a run that failed.
    let e = Experiment { seeds: 1, budget: 30, fresh: 0, ..bowl_experiment(Random {}.into()) };
    let results = Runner::default().run(&e, &|s: &Setting, _| Ok([("off", if s.real("x")? > 0.4 { f64::NAN } else { s.real("x")? })])).unwrap();
    assert!(results.best().unwrap().unwrap().setting.real("x").unwrap() < 0.4);
    assert_eq!(results.trials[0].runs[&0].failed.as_deref(), Some("off is NaN"));
    // A goal that nobody measures is a mistake, and so is anything the objective returns as one.
    let error = Runner::default().run(&Experiment { goals: vec![Goal::least("of")], ..e.clone() }, &bowl).unwrap_err();
    assert_eq!(error.to_string(), "the objective gives no score called \"of\"");
    let error = Runner::default().run(&e, &|s: &Setting, _| Ok(s.real("z")?)).unwrap_err();
    assert_eq!(error.to_string(), "there is no parameter called \"z\", with seed 0 and x 0.9, y 50");
}

#[test]
fn spaces_go_both_ways() {
    let space = Space::new().real("a", -1.0, 1.0).log("b", 1e-3, 1e3).whole("c", 3, 9).one_of("d", ["near", "far", "all"]).one_of("e", [0.1, 0.5]);
    let mut rng = Rng::new(4);
    for _ in 0..1000 {
        let place: Vec<f64> = (0..5).map(|_| rng.uniform()).collect();
        let setting = space.setting(&place);
        let back = space.setting(&space.place(&setting).unwrap());
        for name in ["a", "b"] { assert!((back.real(name).unwrap() / setting.real(name).unwrap() - 1.0).abs() < 1e-9) }
        for name in ["c", "d", "e"] { assert_eq!(back.get(name), setting.get(name)) }
    }
    let ends = |u| space.setting(&[u; 5]).to_string();
    assert_eq!(ends(0.0), "a -1, b 0.001, c 3, d near, e 0.1");
    assert_eq!(ends(1.0), "a 1, b 1000, c 9, d all, e 0.5");
    for (name, value, why) in [("a", Value::from(2.0), "a cannot be 2"), ("c", 5.0.into(), "c cannot be 5"), ("d", "nearest".into(), "d cannot be nearest"), ("f", 1.0.into(), "the space has no parameter called \"f\"")] {
        assert_eq!(space.place(&space.setting(&[0.5; 5]).with(name, value)).unwrap_err().to_string(), why);
    }
    #[derive(serde::Deserialize, PartialEq, Debug)]
    struct Mine { a: f64, c: u8, d: String }
    let mine: Mine = space.setting(&[0.5; 5]).to().unwrap();
    assert_eq!(mine, Mine { a: 0.0, c: 6, d: "far".into() });
}

#[test]
fn a_file_is_the_same_experiment() {
    let text = r#"
        name = "bowl"
        seeds = 5
        budget = 200
        fresh = 20
        goals = [{ score = "off" }]
        [space]
        y = { log = [0.1, 100.0] }
        x = { real = [0.0, 1.0] }
        [start]
        x = 0.9
        y = 50.0
        [search.cma_es]
        width = 0.3
    "#;
    let path = std::env::temp_dir().join(format!("lab-{}.toml", std::process::id()));
    std::fs::write(&path, text).unwrap();
    let e = Experiment::load(&path).unwrap();
    assert_eq!(e, bowl_experiment(CmaEs::default().into()));
    e.save(&path).unwrap();
    assert_eq!(Experiment::load(&path).unwrap(), e);
    std::fs::write(&path, text.replace("budget", "budgett")).unwrap();
    assert!(Experiment::load(&path).unwrap_err().to_string().contains("budgett"));
    std::fs::remove_file(path).unwrap();
}

#[test]
fn searches_find_what_is_there() {
    // Two whole numbers and a real one that depend on each other.
    let space = Space::new().whole("n", 1, 40).whole("m", 1, 40).real("x", 0.0, 1.0);
    let off = |s: &Setting, _| Ok((s.real("n")? - 31.0).abs() + (s.real("m")? + s.real("n")? - 40.0).abs() + 10.0 * (s.real("x")? - 0.7).abs());
    for search in [Method::from(CmaEs::default()), Bayes::default().into()] {
        let found: Vec<f64> = (0..5).map(|seed| {
            let budget = if matches!(search, Method::Bayes(_)) { 80 } else { 600 };
            let e = Experiment { seeds: 1, budget, fresh: 0, seed, search: search.clone(), ..Experiment::new("", space.clone(), Goal::least("score")) };
            let results = Runner::default().run(&e, &off).unwrap();
            results.summary(results.best().unwrap().unwrap(), "score").mean
        }).collect();
        assert!(found.iter().sum::<f64>() / 5.0 < 0.8, "{search:?}: {found:?}");
    }
    let edge = Space::new().whole("n", 1, 9).whole("m", 1, 9).log("x", 1.0, 10.0).real("y", 0.0, 1.0);
    let e = Experiment { seeds: 1, budget: 60, fresh: 0, search: Bayes::default().into(), ..Experiment::new("", edge, Goal::least("score")) };
    let results = Runner::default().run(&e, &|s: &Setting, _| Ok((s.real("n")? - 4.0).powi(2) - s.real("m")? - s.real("x")? + (s.real("y")? - 0.5).powi(2))).unwrap();
    assert_eq!(results.at_the_edge().unwrap(), ["m", "x"]);
    // A choice with a number that means something else for each word.
    let space = Space::new().one_of("way", ["a", "b", "c"]).real("x", 0.0, 1.0);
    let off = |s: &Setting, _| Ok(match s.word("way")? { "a" => 1.0 + s.real("x")?, "b" => (s.real("x")? - 0.2).abs(), _ => 0.3 + (s.real("x")? - 0.9).abs() });
    let e = Experiment { seeds: 1, budget: 40, fresh: 0, search: Bayes::default().into(), ..Experiment::new("", space, Goal::least("score")) };
    let results = Runner::default().run(&e, &off).unwrap();
    let best = results.best().unwrap().unwrap();
    assert!(best.setting.word("way").unwrap() == "b" && results.summary(best, "score").mean < 0.01, "{}", best.setting);
    let refused = Runner::default().run(&Experiment { search: CmaEs::default().into(), ..e }, &off).unwrap_err();
    assert_eq!(refused.to_string(), "CMA-ES needs numbers it can go up and down in, and way is a choice");
}

#[test]
fn a_front_is_what_nothing_beats() {
    let space = Space::new().real("x", 0.0, 1.0).real("y", 0.0, 1.0);
    let e = Experiment { seeds: 1, budget: 60, fresh: 0, goals: vec![Goal::most("room"), Goal::least("time")], search: Pareto::default().into(), ..Experiment::new("", space, Goal::least("")) };
    let results = Runner::default().run(&e, &|s: &Setting, _| {
        let (x, y) = (s.real("x")?, s.real("y")?);
        Ok([("room", x - y), ("time", x * x + y)])
    }).unwrap();
    let front = results.front().unwrap();
    assert!(front.len() > 15);
    for trial in &front { assert!(trial.setting.real("y").unwrap() < 0.05, "{}", trial.setting) }
    let x: Vec<f64> = front.iter().map(|trial| trial.setting.real("x").unwrap()).collect();
    assert!(x[0] > 0.95 && x[x.len() - 1] < 0.05 && x.windows(2).all(|two| two[0] - two[1] < 0.2), "{x:?}");
}

#[test]
fn rules_and_ranges() {
    // From tables.
    let nine = Summary::of(&[1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0]);
    assert!((nine.high - 5.5 - 2.262157 * 3.0276504 / 10f64.sqrt()).abs() < 1e-5, "{nine:?}");
    let three = Acceptance { passed: true, failures: vec![(1, String::new()), (2, String::new()), (3, String::new())], runs: 100 };
    let (low, high) = three.chance();
    assert!((low - 0.0062298).abs() < 1e-6 && (high - 0.0851760).abs() < 1e-6, "{low} {high}");
    let rule = Rule { at_most: 3, of: 100 };
    for (chance, through) in [(0.01, 0.98163), (0.03, 0.64725), (0.06, 0.14302), (0.10, 0.00784)] {
        assert!((rule.lets_through(chance) - through).abs() < 1e-5, "{chance}: {}", rule.lets_through(chance));
    }
    let objective = |_: &Setting, seed: u64| Ok(if seed % 10 == 3 { Scores::failed("a three") } else { 1.0.into() });
    let runner = Runner { threads: 3, record: None };
    let refused = rule.check(&runner, &objective, &Setting::new(), &[], 1000).unwrap();
    assert!(!refused.passed && refused.runs == 34 && refused.failures[3] == (1033, "a three".into()), "{refused:?}");
    assert!(Rule { at_most: 10, of: 100 }.check(&runner, &objective, &Setting::new(), &[], 0).unwrap().passed);
    let late = Rule { at_most: 0, of: 3 }.check(&runner, &objective, &Setting::new(), &[Limit::at_most("score", 0.5)], 0).unwrap();
    assert_eq!(late.failures, [(0, "score is 1".into())]);
}

/// A 95% range has to hold the truth 95 times in 100, also for counts such as swaps.
#[test]
fn ranges_mean_what_they_say() {
    let mut rng = Rng::new(9);
    for runs in [10, 20, 50] {
        let held = (0..4000).filter(|_| {
            // The usual case: most runs have none, and a hard run is hard for both.
            let pairs: Vec<_> = (0..runs).map(|_| {
                let hard = 2.0 * rng.uniform::<f64>();
                (f64::from(rng.poisson(1.5 * hard)), f64::from(rng.poisson(hard)))
            }).collect();
            let change = Comparison::paired(&pairs).change;
            change.low <= -0.5 && change.high >= -0.5
        }).count();
        println!("{runs} runs: {:.1}%", held as f64 / 40.0);
        assert!((3720..3900).contains(&held), "{runs} runs: {held} of 4000");
    }
}

/// The settings types of the other crates can be filled as they are.
#[test]
fn settings_fill_types() {
    use thunderjaw_filters::{CoordinatedTurn, Unicycle};
    let setting = Setting::new().with("wander", 0.3).with("turn_wander", 0.2);
    let model: CoordinatedTurn = setting.to().unwrap();
    assert_eq!((model.wander, model.turn_wander), (0.3, 0.2));
    assert!(setting.to::<Unicycle>().is_err(), "it has other fields");
}
