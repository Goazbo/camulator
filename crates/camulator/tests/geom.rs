use camulator::geom::Error;

fn error(line: Option<u32>) -> Error {
    Error { message: "bad word".to_string(), line }
}

#[test]
fn display_counts_lines_from_one() {
    assert_eq!(error(Some(11)).to_string(), "line 12: bad word");
}

#[test]
fn display_shows_the_first_line_as_line_1() {
    assert_eq!(error(Some(0)).to_string(), "line 1: bad word");
}

#[test]
fn display_without_a_line_is_the_message_alone() {
    assert_eq!(error(None).to_string(), "bad word");
}

#[test]
fn display_of_the_largest_line_id_does_not_overflow() {
    // u32::MAX + 1 = 4294967296
    assert_eq!(error(Some(u32::MAX)).to_string(), "line 4294967296: bad word");
}

#[test]
fn error_can_be_used_as_a_std_error() {
    let boxed: Box<dyn std::error::Error> = Box::new(error(Some(2)));
    assert_eq!(boxed.to_string(), "line 3: bad word");
}
