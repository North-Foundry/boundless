//! Prepare and link a standard-dialect program for the runtime.

use std::fmt::{Debug, Formatter};

use boundless_compiler::{CompileError, CompiledProgram, Invocation, compile_with_validation};
use boundless_gcode::{Block, Dialect, Parser, ResolveErrorKind};
use boundless_primitives::gcode::{ProgrammableCoordinates, standard_dialect};
use boundless_sdk::AxisSpace;
use boundless_vm::{HostRegistry, LinkedHost};

use crate::{
    Diagnostic,
    context::{Context, dispatch},
};

pub(crate) const DISPATCH: &str = "boundless.runtime.standard_instruction";

/// Immutable, linked standard-dialect program, shareable across producer runs.
/// Runtime position, feed, distance mode, and planner state are never stored here.
pub struct Program {
    pub(crate) axes: AxisSpace,
    pub(crate) dialect: Dialect<Context>,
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

/**
 * Parse and resolve the minimal standard dialect, then emit generic host-call
 * bytecode and link it to the runtime bridge. All axes use millimeters; names
 * map directly to case-insensitive G-code addresses, including multi-letter
 * names. Invalid or colliding addresses fail configuration at location 0:0.
 * Initial-position-dependent target and feed failures are reported by run.
 *
 * # Errors
 *
 * Returns a diagnostic for invalid axis configuration, source syntax,
 * dialect resolution, feed validation, or bytecode construction and linking.
 */
pub fn compile(axes: &[String], source: &str) -> Result<Program, Diagnostic> {
    let configuration = || Diagnostic::configuration("runtime.invalid_axes");
    let mut builder = AxisSpace::builder();
    for axis in axes {
        builder = builder.linear(axis);
    }
    let axes = builder.build().map_err(|_| configuration())?;
    let coordinates =
        ProgrammableCoordinates::from_axis_space(&axes).map_err(|_| configuration())?;
    let dialect = standard_dialect(coordinates).map_err(|_| configuration())?;
    let syntax = Parser::new()
        .parse(source)
        .map_err(|error| Diagnostic::at("gcode.syntax", error.span()))?;
    let compiled =
        compile_with_validation(&syntax, &dialect, DISPATCH, validate_feed).map_err(diagnostic)?;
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
        axes,
        dialect,
        compiled,
        linked,
    })
}

/**
 * Preserve the standard dialect's feed diagnostic at the F word.
 */
fn validate_feed(block: &Block, invocation: &Invocation) -> Result<(), Diagnostic> {
    if invocation
        .instruction
        .arguments()
        .optional_decimal("F")
        .ok()
        .flatten()
        .is_some_and(|feed| !feed.is_finite() || feed <= 0.0)
    {
        let span = block
            .words()
            .iter()
            .find(|word| word.address().as_str() == "F")
            .map_or(invocation.span, |word| word.span());
        return Err(Diagnostic::at("boundless.gcode.invalid_feed_rate", span));
    }
    Ok(())
}

/**
 * Translate generic compilation errors into stable CNC diagnostic codes.
 */
fn diagnostic(error: CompileError<Diagnostic>) -> Diagnostic {
    match error {
        CompileError::Resolve(error) => {
            let code = match error.kind() {
                ResolveErrorKind::UnknownInstruction { .. } => "gcode.unknown_instruction",
                ResolveErrorKind::UnknownParameter { .. } => "gcode.unknown_parameter",
                ResolveErrorKind::DuplicateInstruction { .. } => "gcode.duplicate_instruction",
                ResolveErrorKind::DuplicateParameter { .. } => "gcode.duplicate_parameter",
                ResolveErrorKind::ModalConflict { .. } => "gcode.modal_conflict",
                _ => "gcode.invalid_parameter",
            };
            Diagnostic::at(code, error.span())
        }
        CompileError::Validation(error) => error,
        CompileError::InvocationIndexOverflow | CompileError::Bytecode(_) => {
            Diagnostic::configuration("runtime.bytecode")
        }
    }
}
