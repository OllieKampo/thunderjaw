//! What a robot learns from the posts of others.
use thunderjaw_core::*;
use thunderjaw_nav::FrontierBoard;

fn at(seconds: f64) -> Time { Time::ZERO + Duration::from_secs(seconds) }

fn post(robot: u16, seconds: f64, x: f64, squares: &[([i32; 2], CellState)]) -> Post {
    let mut tiles: Vec<Tile> = vec![];
    for (square, state) in squares {
        let place = tiles.iter().position(|tile| tile.at == Tile::of(*square)).unwrap_or_else(|| { tiles.push(Tile::new(Tile::of(*square))); tiles.len() - 1 });
        tiles[place].set(*square, *state);
    }
    Post {
        robot: RobotId(robot), time: at(seconds), pose: Transform3::from_translation(x, 0.0, 0.0), velocity: Vector3::new(1.0, 0.0, 0.0),
        radius: 0.3, way: vec![], claim: Some(Claim { place: Point2::new(x + 1.0, 0.0), away: 1.0 }), tiles,
    }
}

const FREE: CellState = CellState::Free;
const WALL: CellState = CellState::Occupied;

#[test]
fn posts_may_come_in_any_order() {
    // The second one draws one tile anew, and the third brings another one.
    let posts = [post(1, 1.0, 0.0, &[([3, 4], FREE), ([-1, -70], WALL)]), post(1, 2.0, 0.5, &[([3, 4], WALL)]), post(1, 3.0, 1.0, &[([200, 0], FREE)])];
    let boards: Vec<_> = [[0, 1, 2], [2, 1, 0], [1, 2, 0]].iter().map(|order| {
        let mut board = FrontierBoard::<f64>::default();
        for i in order { board.put(posts[*i].clone()) }
        board
    }).collect();
    for board in &boards {
        let last = &board.posts()[0];
        assert_eq!((board.posts().len(), last.time, last.pose.translation.x, last.tiles.len()), (1, at(3.0), 1.0, 3));
        for (square, state) in [([-1, -70], WALL), ([200, 0], FREE), ([5, 5], CellState::Unknown)] { assert_eq!(board.seen_by_others(None, &Tile::middle(square)), state) }
    }
    // A tile that comes late does not take the place of a newer one of the same robot, once that is there.
    assert_eq!(boards[0].seen_by_others(None, &Tile::middle([3, 4])), WALL);
}

#[test]
fn news_is_what_nobody_has_been_told() {
    let mut board = FrontierBoard::<f64>::default();
    assert!(board.news(RobotId(1)).is_none());
    board.put(post(1, 1.0, 0.0, &[([0, 0], FREE), ([100, 0], FREE)]));
    board.put(post(2, 1.0, 5.0, &[([0, 0], FREE)]));
    let tiles = |post: Option<Post>| post.unwrap().tiles.iter().map(|tile| tile.at).collect::<Vec<_>>();
    assert_eq!(tiles(board.news(RobotId(1))), [[0, 0], [1, 0]]);
    assert!(tiles(board.news(RobotId(1))).is_empty());
    board.put(post(1, 2.0, 0.0, &[([100, 0], WALL)]));
    let news = board.news(RobotId(1)).unwrap();
    assert_eq!((news.time, tiles(Some(news))), (at(2.0), vec![[1, 0]]));
    assert_eq!(board.posts()[0].tiles.len(), 2); // which it keeps
}

#[test]
fn a_robot_that_falls_silent_is_left_out_of_account() {
    let mut board = FrontierBoard::<f64>::default();
    for (robot, seconds) in [(0, 1.0), (1, 1.0), (2, 9.0)] { board.put(post(robot, seconds, f64::from(robot), &[([i32::from(robot), 0], WALL)])) }
    let others = |board: &FrontierBoard, seconds| board.others(RobotId(0), at(seconds)).map(|post| post.robot.0).collect::<Vec<_>>();
    assert_eq!((others(&board, 9.0), others(&board, 11.5)), (vec![1, 2], vec![2]));
    assert_eq!(board.seen_by_others(Some(RobotId(0)), &Tile::middle([1, 0])), WALL); // what it has seen stays
    // The others have moved on since they said where they were.
    let tracks = board.tracks(RobotId(0), at(9.5));
    assert_eq!(tracks.iter().map(|track| (track.id.0, track.position.x)).collect::<Vec<_>>(), [(1, 9.5), (2, 2.5)]);
}

#[test]
fn no_map_takes_another_robot_for_a_wall() {
    let mut board = FrontierBoard::<f64>::default();
    board.put(post(1, 1.0, 3.0, &[]));
    let ranges = vec![2.75, 2.75, 6.0, 2.75]; // along x, y, minus x and minus y
    let mut scan = LaserScan { start_angle: 0.0, angle_step: std::f64::consts::FRAC_PI_2, min_range: 0.0, max_range: 10.0, ranges, sweep: Duration::ZERO };
    let whole = scan.clone();
    board.without_robots(&mut scan, &Transform3::identity(), RobotId(1), at(1.0));
    assert_eq!(scan, whole); // it does not see itself
    board.without_robots(&mut scan, &Transform3::identity(), RobotId(0), at(1.0));
    assert!(scan.ranges[0].is_nan() && scan.ranges[1..] == whole.ranges[1..]);
}
