use std::fmt::{Display, Formatter};

/// Byte range and one-based line and column in the parsed source.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct SourceSpan {
    start: usize,
    end: usize,
    line: usize,
    column: usize,
}

impl SourceSpan {
    /**
     * Build a span from a byte range and its one-based source location.
     */
    pub(crate) fn new(start: usize, end: usize, line: usize, column: usize) -> Self {
        Self {
            start,
            end,
            line,
            column,
        }
    }

    /**
     * Return the inclusive start byte offset.
     */
    pub fn start(self) -> usize {
        self.start
    }

    /**
     * Return the exclusive end byte offset.
     */
    pub fn end(self) -> usize {
        self.end
    }

    /**
     * Return the one-based line number.
     */
    pub fn line(self) -> usize {
        self.line
    }

    /**
     * Return the one-based column of the first byte.
     */
    pub fn column(self) -> usize {
        self.column
    }

    /**
     * Return the span length in bytes.
     */
    pub fn len(self) -> usize {
        self.end - self.start
    }

    /**
     * Return whether the span contains no source bytes.
     */
    pub fn is_empty(self) -> bool {
        self.start == self.end
    }
}

impl Display for SourceSpan {
    /**
     * Format the value for diagnostics and display.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        write!(formatter, "{}:{}", self.line, self.column)
    }
}
