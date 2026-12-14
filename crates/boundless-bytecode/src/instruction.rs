/// One typed operation in a bytecode instruction sequence.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Instruction {
    /// Performs no operation.
    Nop,
    /// Pushes the constant at the given pool index onto the operand stack.
    PushConstant(u32),
    /// Pushes the value of the given local slot onto the operand stack.
    LoadLocal(u32),
    /// Pops the operand stack and stores the value in the given local slot.
    StoreLocal(u32),
    /// Unconditionally continues at the absolute instruction index.
    Jump(u32),
    /// Pops a boolean operand and continues at the absolute instruction index
    /// when the operand is false.
    JumpIfFalse(u32),
    /// Invokes the host function imported at the given program-local index.
    CallHost(u32),
    /// Terminates program execution.
    Halt,
}
