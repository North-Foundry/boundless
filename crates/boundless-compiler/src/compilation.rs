use std::{convert::Infallible, sync::Arc};

use boundless_bytecode::{
    HostFunctionSignature, Instruction, Program, ProgramBuilder, ValidationError, Value, ValueType,
};
use boundless_gcode::{Block, Dialect, ModalState, ResolveError, ResolvedInstruction, SourceSpan};
use thiserror::Error;

/// One resolved invocation indexed by the program's host calls.
#[derive(Debug)]
pub struct Invocation {
    /// The resolved selector and its validated arguments.
    pub instruction: ResolvedInstruction,
    /// The selector word or the first claimed parameter of an implicit invocation.
    pub span: SourceSpan,
}

/// Unlinked bytecode and its associated invocation table.
///
/// The bytecode's host calls index into the table. Both parts remain valid
/// after the original parser output and dialect are dropped. Executing a
/// program requires a host that can handle the resolved instructions.
#[derive(Debug)]
pub struct CompiledProgram {
    bytecode: Arc<Program>,
    invocations: Vec<Invocation>,
}

impl CompiledProgram {
    /**
     * Borrow the shared bytecode allocation to pass to a host linker.
     */
    pub fn bytecode(&self) -> &Arc<Program> {
        &self.bytecode
    }

    /**
     * Borrow the invocation table in the order of the zero-based host arguments.
     */
    pub fn invocations(&self) -> &[Invocation] {
        &self.invocations
    }
}

/// A failure to resolve, validate, or encode the source program.
///
/// `InvocationError` is the error returned by an optional caller validation
/// policy. The default type is uninhabited.
#[derive(Debug, Error)]
pub enum CompileError<InvocationError = Infallible> {
    /// The dialect rejected a source block.
    #[error(transparent)]
    Resolve(#[from] ResolveError),
    /// The caller rejected a resolved invocation.
    #[error("invocation validation failed: {0}")]
    Validation(InvocationError),
    /// The invocation index cannot be represented as a bytecode integer.
    #[error("G-code invocation index exceeds the bytecode integer range")]
    InvocationIndexOverflow,
    /// The bytecode builder rejected the program.
    #[error(transparent)]
    Bytecode(#[from] ValidationError),
}

/**
 * Compile a parsed program in the supplied dialect's initial modal state.
 * The named host import receives one integer invocation index per call and
 * declares no return values. This method does not invoke dialect handlers.
 *
 * # Errors
 *
 * Returns a dialect resolution error or an error constructing the bytecode.
 * The host import name must be nonempty.
 */
pub fn compile<Context>(
    source_program: &boundless_gcode::Program,
    dialect: &Dialect<Context>,
    host_import_name: &str,
) -> Result<CompiledProgram, CompileError> {
    compile_with_validation(source_program, dialect, host_import_name, |_, _| Ok(()))
}

/**
 * Compile with an additional validation policy for resolved invocations.
 * The policy receives the original parsed block and the invocation in dialect
 * execution order, before encoding and before resolving later blocks.
 *
 * # Errors
 *
 * Returns the same errors as [`compile`] plus the first policy rejection as
 * [`CompileError::Validation`].
 */
pub fn compile_with_validation<Context, InvocationError>(
    source_program: &boundless_gcode::Program,
    dialect: &Dialect<Context>,
    host_import_name: &str,
    validate_invocation: impl FnMut(&Block, &Invocation) -> Result<(), InvocationError>,
) -> Result<CompiledProgram, CompileError<InvocationError>> {
    compile_from_state(
        source_program,
        dialect,
        host_import_name,
        &mut dialect.initial_state().clone(),
        validate_invocation,
    )
}

/**
 * Compile a complete source chunk with the preceding modal selections.
 * Advance the caller's selections only after successful bytecode construction.
 */
pub fn compile_from_state<Context, InvocationError>(
    source_program: &boundless_gcode::Program,
    dialect: &Dialect<Context>,
    host_import_name: &str,
    state: &mut ModalState,
    mut validate_invocation: impl FnMut(&Block, &Invocation) -> Result<(), InvocationError>,
) -> Result<CompiledProgram, CompileError<InvocationError>> {
    let mut modal_state = state.clone();
    let mut bytecode_builder = ProgramBuilder::new();
    let host_signature = HostFunctionSignature::new(vec![ValueType::Integer], vec![]);
    let host_import_index = bytecode_builder.add_host_import(host_import_name, host_signature)?;
    let mut invocations = Vec::new();

    for source_block in source_program.blocks() {
        let (_, instructions, resulting_modal_state) = dialect
            .resolve_block(source_block, &modal_state)?
            .into_parts();
        for instruction in instructions {
            let span = source_block.words()[instruction.origin().word_index()].span();
            let invocation = Invocation { instruction, span };
            validate_invocation(source_block, &invocation).map_err(CompileError::Validation)?;
            let invocation_index = i64::try_from(invocations.len())
                .map_err(|_| CompileError::InvocationIndexOverflow)?;
            let constant_index = bytecode_builder.add_constant(Value::Integer(invocation_index))?;
            bytecode_builder.push(Instruction::PushConstant(constant_index))?;
            bytecode_builder.push_host_call(host_import_index)?;
            invocations.push(invocation);
        }
        modal_state = resulting_modal_state;
    }

    bytecode_builder.push(Instruction::Halt)?;
    let bytecode = Arc::new(bytecode_builder.build()?);
    *state = modal_state;
    Ok(CompiledProgram {
        bytecode,
        invocations,
    })
}
