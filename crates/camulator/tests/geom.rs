use camulator::geom::Error;

fn error(line: Option<u32>) -> Error {
    Error { message: "bad word".to_string(), line }
}

#[test]
fn display_counts_lines_from_one_and_shows_only_a_known_line() {
    for (name, line, expected) in [
        ("a line", Some(11), "line 12: bad word"),
        ("the first line is line 1", Some(0), "line 1: bad word"),
        ("without a line, the message alone", None, "bad word"),
        // u32::MAX + 1 = 4294967296
        ("the largest line id does not overflow", Some(u32::MAX), "line 4294967296: bad word"),
    ] {
        assert_eq!(error(line).to_string(), expected, "{name}");
    }
}

#[test]
fn error_can_be_used_as_a_std_error() {
    let boxed: Box<dyn std::error::Error> = Box::new(error(Some(2)));
    assert_eq!(boxed.to_string(), "line 3: bad word");
}
