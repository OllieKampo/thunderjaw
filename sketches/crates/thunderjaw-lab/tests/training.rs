//! A record of a network's training, as the gym's adapter writes it.
use thunderjaw_lab::Training;

const RECORD: &str = concat!(
    r#"{"lab": 1, "training": {"env": {"task": "Crouch"}, "envs": 512, "settings": {"steps": 24}}}"#, "\n",
    r#"{"round": 0, "steps": 12288, "episodes": 0, "scores": {}, "terms": {}, "losses": {"value": 0.17}}"#, "\n",
    r#"{"round": 1, "steps": 24576, "episodes": 225, "scores": {"reward": 1.5, "failed": 0.2}, "terms": {"height": 1.6}, "losses": {"value": 0.05}}"#, "\n",
);

#[test]
fn a_training_is_read_while_it_goes_on() {
    let path = std::env::temp_dir().join(format!("thunderjaw-training-{}.jsonl", std::process::id()));
    let load = |text: &str| { std::fs::write(&path, text).unwrap(); Training::load(&path) };
    let all = load(&format!("{RECORD}{}", r#"{"round": 2, "ste"#)).unwrap();
    assert_eq!((all.about.envs, all.rounds.len()), (512, 2));
    assert_eq!((all.rounds[1].steps, all.rounds[1].scores["reward"]), (24576, 1.5));
    assert!(all.rounds[0].scores.is_empty());

    for (wrong, says) in [("", "not a record"), ("{\"lab\": 2, \"training\": {\"env\": 1, \"envs\": 1, \"settings\": 1}}\n", "format 2"), (&*RECORD.replace("\"steps\": 24576", "\"steps\": -1"), "line 3")] {
        let error = load(wrong).unwrap_err().to_string();
        assert!(error.contains(says), "{error}");
    }
    std::fs::remove_file(&path).unwrap();
}
