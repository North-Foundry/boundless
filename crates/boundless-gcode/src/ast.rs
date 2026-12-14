use crate::{Address, NumericLiteral, SourceSpan};

/// A parsed G-code program preserving block and word order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Program {
    blocks: Vec<Block>,
}

impl Program {
    /**
     * Build a program from parsed blocks.
     */
    pub(crate) fn new(blocks: Vec<Block>) -> Self {
        Self { blocks }
    }

    /**
     * Borrow the blocks in source order.
     */
    pub fn blocks(&self) -> &[Block] {
        &self.blocks
    }
}

/// One source line containing zero or more words.
#[derive(Clone, Debug, PartialEq)]
pub struct Block {
    words: Vec<Word>,
    span: SourceSpan,
}

impl Block {
    /**
     * Build a block from ordered words and its line span.
     */
    pub(crate) fn new(words: Vec<Word>, span: SourceSpan) -> Self {
        Self { words, span }
    }

    /**
     * Borrow words in their original source order.
     */
    pub fn words(&self) -> &[Word] {
        &self.words
    }

    /**
     * Borrow the complete line span.
     */
    pub fn span(&self) -> SourceSpan {
        self.span
    }

    /**
     * Report whether the line contains no words.
     */
    pub fn is_empty(&self) -> bool {
        self.words.is_empty()
    }
}

/// One alphabetic address and its numeric literal.
#[derive(Clone, Debug, PartialEq)]
pub struct Word {
    address: Address,
    value: NumericLiteral,
    span: SourceSpan,
}

impl Word {
    /**
     * Build a word from parsed components.
     */
    pub(crate) fn new(address: Address, value: NumericLiteral, span: SourceSpan) -> Self {
        Self {
            address,
            value,
            span,
        }
    }

    /**
     * Borrow the normalized word address.
     */
    pub fn address(&self) -> &Address {
        &self.address
    }

    /**
     * Borrow the exact numeric literal.
     */
    pub fn value(&self) -> &NumericLiteral {
        &self.value
    }

    /**
     * Borrow the word source span.
     */
    pub fn span(&self) -> SourceSpan {
        self.span
    }
}
