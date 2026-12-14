/// Configurable resource limits for one virtual machine.
///
/// Limits bound storage owned by a VM and are not architectural limits of the
/// bytecode representation. Zero limits are valid when the executed program does
/// not require the corresponding resource.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VmConfig {
    /// Maximum number of values permitted on the operand stack.
    ///
    /// This limit also bounds the preallocated host result buffer because host
    /// return values are pushed onto the operand stack.
    pub max_stack_depth: usize,
    /// Maximum number of local variable slots permitted by the program.
    pub max_locals: usize,
}

impl Default for VmConfig {
    /**
     * Return the default VM limits of 1,024 stack values and 4,096 locals.
     */
    fn default() -> Self {
        Self {
            max_stack_depth: 1024,
            max_locals: 4096,
        }
    }
}
