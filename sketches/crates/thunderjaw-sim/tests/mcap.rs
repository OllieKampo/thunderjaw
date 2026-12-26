//! The exported file, read back with the format's own library.
#![cfg(feature = "mcap")]
use std::collections::BTreeMap;
use std::io::{BufReader, BufWriter, Cursor};
use thunderjaw_core::*;
use thunderjaw_sim::{Keep, Replay, Run};
use thunderjaw_sim_check::everything;

#[test]
fn a_log_becomes_an_mcap_file() {
    let path = std::env::temp_dir().join(format!("thunderjaw-{}.tjlog", std::process::id()));
    let mut run = Run::new(everything::<f64>()).unwrap();
    run.record(BufWriter::new(std::fs::File::create(&path).unwrap()), Keep::default()).unwrap();
    let mut live = BTreeMap::<String, usize>::new();
    let names: Vec<String> = run.simulation().sensor_names().map(str::to_owned).collect();
    let mut first_scan = None;
    while !run.done() {
        for (from, reading) in &run.step().unwrap().readings {
            *live.entry(format!("/{}", names[usize::from(*from)])).or_default() += 1;
            if let (Reading::Scan(scan), None) = (&reading.value, &first_scan) {
                first_scan = Some((reading.time, scan.clone()));
            }
        }
        run.note("two", 2.0).unwrap();
    }
    run.verdict().unwrap();
    let mut log = Replay::<_, f64>::open(BufReader::new(std::fs::File::open(&path).unwrap())).unwrap();
    let bytes = thunderjaw_sim::mcap::export(&mut log, Cursor::new(vec![])).unwrap().into_inner();
    let size = std::fs::metadata(&path).unwrap().len();
    std::fs::remove_file(path).unwrap();

    let (mut seen, mut encodings, mut scans) = (BTreeMap::<String, usize>::new(), BTreeMap::new(), 0);
    for message in mcap::MessageStream::new(&bytes).unwrap() {
        let message = message.unwrap();
        let (topic, channel) = (&message.channel.topic, &message.channel);
        *seen.entry(topic.clone()).or_default() += 1;
        encodings.insert(topic.clone(), (channel.message_encoding.clone(), channel.schema.as_ref().map(|s| s.name.clone())));
        if topic == "/rover/lidar" {
            use foxglove::Decode;
            let scan = foxglove::messages::LaserScan::decode(&message.data[..]).unwrap();
            let (time, live) = first_scan.as_ref().unwrap();
            if scans == 0 {
                assert_eq!(message.log_time as i64, time.as_nanos());
                assert!(scan.ranges.iter().zip(&live.ranges).all(|(a, b)| a.to_bits() == b.to_bits()));
                assert_eq!(scan.frame_id, "rover/lidar");
            }
            scans += 1;
        }
    }
    for (topic, encoding) in &encodings { println!("{topic}: {} of {encoding:?}", seen[topic]); }
    println!("log {size}, mcap {}", bytes.len());
    for (topic, count) in live { assert_eq!(seen[&topic], count, "{topic}"); }
    assert_eq!((seen["/tf"], seen["/orders"], seen["/notes/two"]), (201, 8, 2000));
}
