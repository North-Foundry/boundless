# Conical orbit: future design

This document records the decisions for a future standard EDM strategy and
Boundless G-code instruction. Neither `ConicalOrbit` nor `G2001` is implemented
by Step 8D.4C.1. See [strategy interfaces](strategy-interfaces.md) for the public
reactive traversal boundary and [platform](platform.md#reactive-traversal-sequences)
for the existing sequence lifecycle.

## Geometry and standard API

The proposed public names are `boundless_standard::edm::ConicalOrbit`,
`ConicalOrbitConfig` and `ConicalOrbitError`. Keep the strategy in standard;
construct its geometry using the SDK and submit it through the same public
traversal API available to external callers. Core owns the geometry and motion
mathematics; CNC owns preparation, cyclic execution and lifecycle. No dependency
on standard is needed by either crate.

For an entry position O, radius R and signed relative height H, the proposed
construction uses independent lines from O to points on a circle centered at
O + H along Z. For angular sample i of V, the XYZ displacement is
`(R cos(theta_i), R sin(theta_i), H)`; other coordinates retain their entry
values. R is the radius of the endpoint circle in the XY plane. H < 0 selects
negative Z, H > 0 positive Z, and H = 0 gives the planar radial configuration.
The paths are independent generators of the cone, not a continuous circular
or helical move. Reuse the radial vector construction where applicable, with
explicit plane and axial axis selection. Define angular phase and direction
through the standard configuration; preserve the declared path order.

Use the existing axis-space and position contracts. Require distinct linear
millimeter axes for the plane and Z when H is nonzero. Validate finite positive
R, finite H, positive V, representable endpoints and distinct represented
samples before publishing any paths. Follow the radial strategy's capacity,
axis and numerical error conventions; return a `ConicalOrbitError` for failed
preparation without publishing partial geometry. Exact constructors and error
variants remain to be designed with the implementation.

## Mapping to public traversals

Prepare one `LinearPath` per vector and wrap it as a `TraversalPath` in a
`TraversalItem` with a `TraversalConfig`. Build a `TraversalSequence` in the
configured order. Every item starts at the same entry position. Pass the
sequence through the public controller configuration with the machine's
kinematic limits and compatibility check. Use the public status snapshots to
observe attempts and completion. Do not access CNC worker state or introduce a
separate scheduler for this strategy.

Map the maximum attempt time to `Duration`, the process signal channel to the
existing normalized input contract, and the advance, reactive retract and
automatic return speeds to the corresponding traversal velocity settings. Convert
G-code speeds in mm/min to the traversal's mm/s at the boundary. The external
input controls reactive direction and magnitude; the CNC applies kinematic
limits. Optional periodic or partial retraction and dwell use the existing
traversal configuration when explicitly configured. The future strategy does not
supply an internal gap regulator or a physical process model.

A successful item is marked complete only after reaching its endpoint, returning
to the common origin and confirming settlement. A timed out attempt returns to
origin and is retried in round-robin order; completed items are skipped. The
attempt timer includes the entire reactive phase, including reactive retracts,
zero requests and stalls, and excludes pauses and automatic return. Preserve
the existing pause, stop, resume and fault semantics. The orbit completes only
once all items have succeeded and the final return to the entry position has
been confirmed.

## Future G-code instruction

Reserve `G2001` in the official Boundless dialect for the conical orbit.
The proposed parameters are:

| Word | Meaning | Requirement or initial default |
| --- | --- | --- |
| R | Endpoint circle radius in mm | Required |
| H | Signed Z displacement in mm | Required |
| V | Number of vectors | Proposed default 16 |
| T | Maximum reactive attempt duration in milliseconds | Proposed default 1000 |
| F | Modal feed in mm/min, subject to the erosive limit | Use current modal feed |
| B | Maximum reactive retract speed in mm/min | Proposed default 120 |
| Q | Automatic return speed in mm/min | Proposed default equal to B |

Example: `G2001 R0.5 H-0.8 V16 T1000 B120 Q180`.

Geometry is relative to the position at instruction entry regardless of G90 or
G91. Resolve the entry position at execution as required by the existing program
model; do not treat R or H as absolute coordinates. Validate required words,
finite values, positive speeds and duration, and an integral positive vector
count before preparing motion. Follow the existing dialect and modal rules
for feed interpretation. The instruction and its parser, schema and runtime
integration are deferred.

## Machine feed limit

The maximum erosive feed must be configurable at machine level through generic
infrastructure. The proposed initial standard EDM simulation value is
30 mm/min. Set the reactive advance ceiling to the lesser of the modal feed and
the machine's erosive limit, then apply the existing kinematic constraints.
Keep the modal feed for traditional planned moves independent of this ceiling;
clamping the reactive speed must not overwrite that feed. Define the generic
machine configuration interface when implementing the integration, without
putting EDM policy in core or CNC.

These defaults are initial simulation settings, not validated technological
parameters. This design does not add `G2001`, a complete conical strategy,
new G-code modes, blending between independent traversals, or process regulation
in Step 8D.4C.1.

## EDM dialect and instruction selection

In the official Boundless dialect, reserve G2000–G2999 and M2000–M2999
for EDM features. This is a dialect convention; the parser and kernel do
not impose these ranges. Proprietary dialects may choose other numbers.
Other instruction families remain undecided. Use technical names for EDM
strategies in the repository.

The conventional implementation at `boundless_standard::gcode::G01`
remains a planned linear move, usable on mills and other machines without
EDM semantics. The implementation at
`boundless_standard::edm::gcode::G01` supports both conventional and
erosive linear motion and selects between them using the applicable modal
state. Share coordinate handling, target resolution, feed handling,
G90/G91 interpretation, line geometry and parameter validation. Factor
the common logic rather than copying the complete handler. A dialect selects
one implementation for G01; it must not register two incompatible handlers
for the same selector.

The future `boundless_standard::dialects::edm` factory will compose
the conventional handlers, explicitly replace G01 and install M2000, M2001
and G2001 from `boundless_standard::edm::gcode`. The independent strategy
`boundless_standard::edm::ConicalOrbit` remains usable without a parser
once implemented. No EDM dialect ships in this increment.

## Modal controls

| Instruction | Value | Effect |
| --- | --- | --- |
| M2000 (EdmMode) | P1 | Enable erosive linear motion |
| M2000 (EdmMode) | P0 | Disable erosive linear motion |
| M2001 (EdmRetractionScope) | P1 | Allow retraction across consecutive erosive G01 blocks |
| M2001 (EdmRetractionScope) | P0 | Limit retraction to the active reactive block's origin |

EdmMode defaults to disabled and persists during program execution. It does
not directly turn on a physical discharge generator. Apply effective state and
any associated outputs in CNC execution order, never as a look-ahead side
effect. EdmRetractionScope defaults to P1. A multi-block retraction cannot
cross the boundary of the permitted reactive group. Restricting retraction
to the active block does not necessarily require stopping between collinear
segments. The certification of dynamic retraction limits is deferred.

Before implementing these instructions, settle the precise modal feed
semantics across conventional and EDM modes.

The standard strategy should use the existing public traversal contracts
and controller boundaries described in [strategy interfaces](strategy-interfaces.md).
See [instruction context](instruction-context.md) for programmed state declarations,
authority and ordered process effects. The declarations and execution effects
must be resolved without granting standard code access to CNC internals.
