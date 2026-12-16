use firmware_common::line::{LINE_BYTES, Line, LineReader};

fn feed(reader: &mut LineReader, bytes: &[u8]) -> Option<Line> {
    bytes.iter().find_map(|byte| reader.feed(*byte))
}

#[test]
fn commands_can_span_packets_and_crlf_finishes_only_one_line() {
    let mut reader = LineReader::new(true);
    assert!(feed(&mut reader, b"CAN2 TAR").is_none());
    let line = feed(&mut reader, b"GET 1 20\r").unwrap();
    assert_eq!(line.as_str(), Some("CAN2 TARGET 1 20"));
    assert!(feed(&mut reader, b"\n\r\n").is_none());
}

#[test]
fn only_the_bench_edits_input_with_backspace_and_delete() {
    let input = b"STX\x08OY\x7fP\n";
    let bench = feed(&mut LineReader::new(true), input).unwrap();
    let arm = feed(&mut LineReader::new(false), input).unwrap();
    assert_eq!(bench.as_str(), Some("STOP"));
    assert_eq!(arm.as_str(), Some("STX\x08OY\x7fP"));
}

#[test]
fn a_full_line_fits_and_invalid_lines_do_not_leak_into_the_next_command() {
    let mut reader = LineReader::new(false);
    for _ in 0..2 {
        assert!(feed(&mut reader, &[b'A'; LINE_BYTES]).is_none());
        let line = reader.feed(b'\n').unwrap();
        assert_eq!(line.as_str().unwrap().len(), LINE_BYTES);
    }
    assert!(feed(&mut reader, &[b'A'; LINE_BYTES + 1]).is_none());
    assert!(reader.feed(b'\n').unwrap().as_str().is_none());
    assert!(feed(&mut reader, b"\xff\n").unwrap().as_str().is_none());
    assert_eq!(feed(&mut reader, b"PING\n").unwrap().as_str(), Some("PING"));
}
