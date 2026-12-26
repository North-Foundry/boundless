//! Prepare and link a configured program for the runtime.

use std::fmt::{Debug, Formatter};
use std::sync::Arc;

use crate::{Runtime, setup::Environment};
use boundless_compiler::{CompileError, CompiledProgram};
use boundless_gcode::{ModalState, Parser, ResolveErrorKind};
use boundless_sdk::AxisSpace;
use boundless_vm::{HostRegistry, LinkedHost};

use crate::{
    Diagnostic,
    context::{Context, dispatch},
};

pub(crate) const DISPATCH: &str = "boundless.runtime.instruction";

/// Immutable, linked configured program, shareable across producer runs.
/// Runtime position, feed, distance mode, and planner state are never stored here.
pub struct Program {
    pub(crate) axes: AxisSpace,
    pub(crate) environment: Arc<Environment>,
    pub(crate) compiled: CompiledProgram,
    pub(crate) linked: LinkedHost<Context>,
}

impl Debug for Program {
    /**
     * Describe immutable program configuration without dumping source arguments.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        formatter
            .debug_struct("Program")
            .field("axes", &self.axes)
            .field("instruction_count", &self.compiled.invocations().len())
            .finish_non_exhaustive()
    }
}

impl Runtime {
    /**
     * Resolve against the already linked dialect. Neither compiling nor
     * downloading a snapshot runs an instruction or resets programmed state.
     */
    pub fn compile(&self, source: &str) -> Result<Program, Diagnostic> {
        self.compile_chunk(source, &mut self.inner.dialect.initial_state().clone())
    }

    /** Link one chunk with the session's active instruction selectors. */
    pub(crate) fn compile_chunk(
        &self,
        source: &str,
        state: &mut ModalState,
    ) -> Result<Program, Diagnostic> {
        let syntax = Parser::new()
            .parse(source)
            .map_err(|error| Diagnostic::at("gcode.syntax", error.span()))?;
        let compiled = boundless_compiler::compile_from_state(
            &syntax,
            &self.inner.dialect,
            DISPATCH,
            state,
            |_, _| Ok(()),
        )
        .map_err(diagnostic)?;
        let [dispatch_import] = compiled.bytecode().host_imports() else {
            return Err(Diagnostic::configuration("runtime.bytecode"));
        };
        let mut registry = HostRegistry::new();
        registry
            .register(
                dispatch_import.name(),
                dispatch_import.signature().clone(),
                dispatch,
            )
            .map_err(|_| Diagnostic::configuration("runtime.host_registration"))?;
        let linked = registry
            .link(compiled.bytecode())
            .map_err(|_| Diagnostic::configuration("runtime.host_link"))?;
        Ok(Program {
            axes: self.inner.axes.clone(),
            environment: self.inner.clone(),
            compiled,
            linked,
        })
    }
}
/**
 * Translate generic compilation errors into stable CNC diagnostic codes.
 */
fn diagnostic(error: CompileError) -> Diagnostic {
    match error {
        CompileError::Resolve(error) => {
            let code = match error.kind() {
                ResolveErrorKind::InstructionValidation { code } => *code,
                ResolveErrorKind::UnknownInstruction { .. } => "gcode.unknown_instruction",
                ResolveErrorKind::UnknownParameter { .. } => "gcode.unknown_parameter",
                ResolveErrorKind::DuplicateInstruction { .. } => "gcode.duplicate_instruction",
                ResolveErrorKind::DuplicateParameter { .. } => "gcode.duplicate_parameter",
                ResolveErrorKind::ModalConflict { .. } => "gcode.modal_conflict",
                _ => "gcode.invalid_parameter",
            };
            Diagnostic::at(code, error.span())
        }
        CompileError::Validation(error) => match error {},
        CompileError::InvocationIndexOverflow | CompileError::Bytecode(_) => {
            Diagnostic::configuration("runtime.bytecode")
        }
    }
}
