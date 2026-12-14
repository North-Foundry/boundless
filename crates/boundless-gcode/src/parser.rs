use std::fmt::{Display, Formatter};

use thiserror::Error;

use crate::{Address, Block, NumericLiteral, Program, SourceSpan, Word};

/// Structured syntax failure with its exact source span.
#[derive(Clone, Debug, Error, PartialEq, Eq)]
pub struct ParseError {
    kind: ParseErrorKind,
    span: SourceSpan,
}

/// Classification of a malformed G-code line.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ParseErrorKind {
    /// An address was not followed by a numeric literal.
    MissingNumber,
    /// The numeric literal did not match the supported decimal grammar.
    InvalidNumber(String),
    /// A parenthesized comment reached the end of its line without `)`.
    UnterminatedComment,
    /// A parenthesized comment contained another opening parenthesis.
    NestedComment,
    /// A byte outside the grammar appeared at top level.
    UnexpectedCharacter(char),
}

impl Display for ParseErrorKind {
    /**
     * Format the value for diagnostics and display.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::MissingNumber => formatter.write_str("word address is missing a numeric value"),
            Self::InvalidNumber(value) => {
                write!(formatter, "invalid decimal numeric literal: {value:?}")
            }
            Self::UnterminatedComment => {
                formatter.write_str("parenthesized comment is not terminated on this line")
            }
            Self::NestedComment => {
                formatter.write_str("parenthesized comments cannot contain parentheses")
            }
            Self::UnexpectedCharacter(character) => {
                write!(formatter, "unexpected character {character:?}")
            }
        }
    }
}

impl ParseError {
    /**
     * Create a typed syntax error at an exact source span.
     */
    pub(crate) fn new(kind: ParseErrorKind, span: SourceSpan) -> Self {
        Self { kind, span }
    }

    /**
     * Borrow the syntax-error classification.
     */
    pub fn kind(&self) -> &ParseErrorKind {
        &self.kind
    }

    /**
     * Return the offending source span.
     */
    pub fn span(&self) -> SourceSpan {
        self.span
    }
}

impl Display for ParseError {
    /**
     * Format the value for diagnostics and display.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        write!(
            formatter,
            "{} at line {}, column {}",
            self.kind,
            self.span.line(),
            self.span.column()
        )
    }
}

/// Stateless sequential parser for word-address G-code.
#[derive(Clone, Copy, Debug, Default)]
pub struct Parser;

impl Parser {
    /**
     * Create a parser.
     */
    pub fn new() -> Self {
        Self
    }

    /**
     * Parse a complete source string, including empty and comment-only lines.
     */
    pub fn parse(&self, source: &str) -> Result<Program, ParseError> {
        let bytes = source.as_bytes();
        let mut blocks = Vec::new();
        let mut position = 0;
        let mut line = 1;
        while position < bytes.len() {
            let line_start = position;
            let mut column = 1;
            let mut words = Vec::new();
            while position < bytes.len() && !is_newline(bytes[position]) {
                match bytes[position] {
                    b' ' | b'\t' => {
                        position += 1;
                        column += 1;
                    }
                    b';' => {
                        while position < bytes.len() && !is_newline(bytes[position]) {
                            position += 1;
                            column += 1;
                        }
                    }
                    b'(' => {
                        let comment_start = position;
                        let comment_column = column;
                        position += 1;
                        column += 1;
                        loop {
                            if position >= bytes.len() || is_newline(bytes[position]) {
                                return Err(ParseError::new(
                                    ParseErrorKind::UnterminatedComment,
                                    SourceSpan::new(comment_start, position, line, comment_column),
                                ));
                            }
                            match bytes[position] {
                                b')' => {
                                    position += 1;
                                    column += 1;
                                    break;
                                }
                                b'(' => {
                                    return Err(ParseError::new(
                                        ParseErrorKind::NestedComment,
                                        SourceSpan::new(position, position + 1, line, column),
                                    ));
                                }
                                _ => {
                                    position += 1;
                                    column += 1;
                                }
                            }
                        }
                    }
                    byte if byte.is_ascii_alphabetic() => {
                        let word_start = position;
                        let word_column = column;
                        while position < bytes.len() && bytes[position].is_ascii_alphabetic() {
                            position += 1;
                            column += 1;
                        }
                        let address_source = &source[word_start..position];
                        let address = Address::new(address_source).map_err(|_| {
                            ParseError::new(
                                ParseErrorKind::InvalidNumber(address_source.to_owned()),
                                SourceSpan::new(word_start, position, line, word_column),
                            )
                        })?;

                        while position < bytes.len() && matches!(bytes[position], b' ' | b'\t') {
                            position += 1;
                            column += 1;
                        }
                        let number_start = position;
                        if position >= bytes.len() || is_newline(bytes[position]) {
                            return Err(ParseError::new(
                                ParseErrorKind::MissingNumber,
                                SourceSpan::new(word_start, position, line, word_column),
                            ));
                        }
                        if matches!(bytes[position], b'+' | b'-') {
                            position += 1;
                            column += 1;
                        }
                        let mut digits = 0usize;
                        while position < bytes.len() && bytes[position].is_ascii_digit() {
                            position += 1;
                            column += 1;
                            digits += 1;
                        }
                        if position < bytes.len() && bytes[position] == b'.' {
                            position += 1;
                            column += 1;
                            while position < bytes.len() && bytes[position].is_ascii_digit() {
                                position += 1;
                                column += 1;
                                digits += 1;
                            }
                        }
                        if digits == 0 {
                            let literal = &source[number_start..position];
                            let kind = if literal.is_empty() {
                                ParseErrorKind::MissingNumber
                            } else {
                                ParseErrorKind::InvalidNumber(literal.to_owned())
                            };
                            return Err(ParseError::new(
                                kind,
                                SourceSpan::new(word_start, position, line, word_column),
                            ));
                        }
                        let literal = &source[number_start..position];
                        let value = NumericLiteral::new(literal).map_err(|_| {
                            ParseError::new(
                                ParseErrorKind::InvalidNumber(literal.to_owned()),
                                SourceSpan::new(number_start, position, line, column),
                            )
                        })?;
                        words.push(Word::new(
                            address,
                            value,
                            SourceSpan::new(word_start, position, line, word_column),
                        ));
                    }
                    _ => {
                        let character = source[position..].chars().next().unwrap_or('\u{FFFD}');
                        return Err(ParseError::new(
                            ParseErrorKind::UnexpectedCharacter(character),
                            SourceSpan::new(
                                position,
                                position + character.len_utf8(),
                                line,
                                column,
                            ),
                        ));
                    }
                }
            }
            blocks.push(Block::new(
                words,
                SourceSpan::new(line_start, position, line, 1),
            ));
            if position < bytes.len() {
                if bytes[position] == b'\r' && bytes.get(position + 1) == Some(&b'\n') {
                    position += 2;
                } else {
                    position += 1;
                }
                line += 1;
            }
        }
        Ok(Program::new(blocks))
    }
}

/**
 * Report whether a byte begins a supported line ending.
 */
fn is_newline(byte: u8) -> bool {
    matches!(byte, b'\n' | b'\r')
}
