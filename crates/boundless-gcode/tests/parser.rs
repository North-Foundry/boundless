use boundless_gcode::{ParseErrorKind, Parser};

/**
 * Parse source into flat address and raw-number pairs.
 */
fn words(source: &str) -> Vec<(String, String)> {
    Parser::new()
        .parse(source)
        .unwrap()
        .blocks()
        .iter()
        .flat_map(|block| block.words())
        .map(|word| {
            (
                word.address().as_str().to_owned(),
                word.value().raw().to_owned(),
            )
        })
        .collect()
}

/**
 * Parses standard spaced and compact blocks.
 */
#[test]
fn parses_standard_spaced_and_compact_blocks() {
    assert_eq!(
        words("G01 X10 Y20"),
        [
            ("G".into(), "01".into()),
            ("X".into(), "10".into()),
            ("Y".into(), "20".into())
        ]
    );
    assert_eq!(
        words("G01X10Y20"),
        [
            ("G".into(), "01".into()),
            ("X".into(), "10".into()),
            ("Y".into(), "20".into())
        ]
    );
    assert_eq!(
        words("G01 X.5 Y-.5"),
        [
            ("G".into(), "01".into()),
            ("X".into(), ".5".into()),
            ("Y".into(), "-.5".into())
        ]
    );
}

/**
 * Parses multi-letter addresses and case-insensitive words.
 */
#[test]
fn parses_multi_letter_addresses_and_case_insensitive_words() {
    assert_eq!(
        words("abc123 DEF456 g01 axis10"),
        [
            ("ABC".into(), "123".into()),
            ("DEF".into(), "456".into()),
            ("G".into(), "01".into()),
            ("AXIS".into(), "10".into())
        ]
    );
}

/**
 * Checks that scientific notation is not parsed.
 */
#[test]
fn does_not_parse_scientific_notation() {
    assert_eq!(
        words("X1E3"),
        [("X".into(), "1".into()), ("E".into(), "3".into())]
    );
}

/**
 * Preserves original number text and normalizes identifiers.
 */
#[test]
fn preserves_original_number_text_and_normalizes_identifiers() {
    let program = Parser::new().parse("G0001.00 G38.20 G38.02").unwrap();
    let block = &program.blocks()[0];
    assert_eq!(block.words()[0].value().raw(), "0001.00");
    assert_eq!(block.words()[0].value().canonical(), "1");
    assert_eq!(block.words()[1].value().canonical(), "38.2");
    assert_eq!(block.words()[2].value().canonical(), "38.02");
    assert_ne!(
        block.words()[1].value().canonical(),
        block.words()[2].value().canonical()
    );
}

/**
 * Parses both comment styles and empty lines.
 */
#[test]
fn parses_both_comment_styles_and_empty_lines() {
    let source = "; heading\n\nG01 X10 (Movement)\n(parenthesized) G01 X10 ; trailing\n";
    let program = Parser::new().parse(source).unwrap();
    assert_eq!(program.blocks().len(), 4);
    assert!(program.blocks()[0].is_empty());
    assert!(program.blocks()[1].is_empty());
    assert_eq!(program.blocks()[2].words().len(), 2);
    assert_eq!(program.blocks()[3].words().len(), 2);
}

/**
 * Parses LF, CRLF, and CR line endings.
 */
#[test]
fn parses_lf_crlf_and_cr_line_endings() {
    let program = Parser::new()
        .parse("G01 X1\nG01 X2\r\nG01 X3\rG01 X4")
        .unwrap();
    assert_eq!(program.blocks().len(), 4);
    assert_eq!(program.blocks()[2].span().line(), 3);
    assert_eq!(program.blocks()[3].span().line(), 4);
}

/**
 * Reports missing numbers.
 */
#[test]
fn reports_missing_numbers() {
    for source in ["G01 X", "G01 X;", "G01 X(comment)", "G"] {
        let error = Parser::new().parse(source).unwrap_err();
        assert!(matches!(error.kind(), ParseErrorKind::MissingNumber));
    }
}

/**
 * Reports invalid numbers.
 */
#[test]
fn reports_invalid_numbers() {
    for source in ["X.", "X+", "X-", "X..5"] {
        let error = Parser::new().parse(source).unwrap_err();
        assert!(matches!(error.kind(), ParseErrorKind::InvalidNumber(_)));
    }
}

/**
 * Reports comment errors.
 */
#[test]
fn reports_comment_errors() {
    let error = Parser::new().parse("G01 X10 (unfinished").unwrap_err();
    assert!(matches!(error.kind(), ParseErrorKind::UnterminatedComment));
    let error = Parser::new().parse("G01 X10 (a(b)c)").unwrap_err();
    assert!(matches!(error.kind(), ParseErrorKind::NestedComment));
    let error = Parser::new().parse("G01 X10 (line\nbreak)").unwrap_err();
    assert!(matches!(error.kind(), ParseErrorKind::UnterminatedComment));
}

/**
 * Reports unexpected characters.
 */
#[test]
fn reports_unexpected_characters() {
    let error = Parser::new().parse("G01 ! X10").unwrap_err();
    assert!(matches!(
        error.kind(),
        ParseErrorKind::UnexpectedCharacter('!')
    ));
    assert_eq!(error.span().line(), 1);
    assert_eq!(error.span().column(), 5);
}

/**
 * Reports accurate word spans.
 */
#[test]
fn reports_accurate_word_spans() {
    let program = Parser::new().parse("  G01 X-10.25\n").unwrap();
    let block = &program.blocks()[0];
    assert_eq!(block.span().start(), 0);
    assert_eq!(block.span().end(), 13);
    let g = &block.words()[0];
    assert_eq!((g.span().start(), g.span().end()), (2, 5));
    assert_eq!((g.span().line(), g.span().column()), (1, 3));
    let x = &block.words()[1];
    assert_eq!((x.span().start(), x.span().end()), (6, 13));
    assert_eq!((x.span().line(), x.span().column()), (1, 7));
}

/**
 * Accepts unknown instructions without a dialect.
 */
#[test]
fn accepts_unknown_instructions_without_a_dialect() {
    let program = Parser::new().parse("G00 Q99 M999 ABC123").unwrap();
    assert_eq!(program.blocks()[0].words().len(), 4);
}

/**
 * Accepts an empty program and represents a lone newline as one empty block.
 */
#[test]
fn accepts_empty_program_and_empty_line() {
    assert!(Parser::new().parse("").unwrap().blocks().is_empty());
    assert_eq!(Parser::new().parse("\n").unwrap().blocks().len(), 1);
}
