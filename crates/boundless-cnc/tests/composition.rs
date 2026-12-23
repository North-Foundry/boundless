use boundless_cnc::{
    AxisOwnership, AxisOwnershipError, Composite, CycleContext, Execution, Feedback, MotionOutput,
    MotionSource, Setpoint,
};
use std::cell::Cell;
use std::rc::Rc;
use std::time::Duration;

type Observation = (usize, usize, Duration, Execution);

/**
 * A public source with a fixed declaration and full machine command batch.
 */
struct Source {
    ownership: AxisOwnership,
    commands: Vec<Setpoint>,
    observations: Rc<Cell<(usize, Option<Observation>)>>,
}

impl MotionSource for Source {
    /**
     * Return the stored declaration, including when its width is dishonest.
     */
    fn axis_ownership(&self, _: usize) -> Result<AxisOwnership, AxisOwnershipError> {
        Ok(self.ownership)
    }

    /**
     * Record the supplied context and return the source's command batch.
     */
    fn evaluate(&mut self, context: CycleContext<'_>) -> MotionOutput<'_> {
        let observation = (
            context.feedback.as_ptr() as usize,
            context.feedback.len(),
            context.period,
            context.state,
        );
        self.observations
            .set((self.observations.get().0 + 1, Some(observation)));
        MotionOutput::Command(&self.commands)
    }
}

/**
 * Construct a source whose unrelated slots also contain finite commands.
 */
fn source(width: usize, indices: &[usize], base: f64) -> Source {
    Source {
        ownership: AxisOwnership::new(width, indices).unwrap(),
        commands: (0..width)
            .map(|axis| Setpoint {
                position: base + axis as f64,
                velocity: -base - axis as f64,
            })
            .collect(),
        observations: Rc::default(),
    }
}

/**
 * Reject overlapping or incorrectly sized declarations and references.
 */
#[test]
fn rejects_invalid_setup() {
    let stationary = [Setpoint::default(); 5];
    let rejected = |first, second, references: &[Setpoint]| {
        assert!(Composite::new(first, second, references, |_, _| true).is_err());
    };
    rejected(
        source(5, &[0, 3], 10.),
        source(5, &[2, 3], 20.),
        &stationary,
    );
    for (first, second) in [(4, 5), (5, 6), (4, 4)] {
        rejected(
            source(first, &[0], 10.),
            source(second, &[2], 20.),
            &stationary,
        );
    }
    rejected(source(5, &[0], 10.), source(5, &[2], 20.), &[]);
    rejected(
        source(5, &[0], 10.),
        source(5, &[2], 20.),
        &[Setpoint::default(); 17],
    );

    for invalid in [
        Setpoint {
            position: f64::NAN,
            velocity: 0.0,
        },
        Setpoint {
            position: 0.0,
            velocity: f64::INFINITY,
        },
        Setpoint {
            position: 0.0,
            velocity: 1.0,
        },
    ] {
        let mut references = stationary;
        references[4] = invalid;
        rejected(source(5, &[0], 10.), source(5, &[2], 20.), &references);
    }
}

/**
 * Require the caller to approve mechanical independence explicitly.
 */
#[test]
fn rejects_dependent_mechanisms() {
    let first = source(5, &[0, 3], 10.0);
    let second = source(5, &[1, 4], 20.0);
    let expected = (first.ownership, second.ownership);
    let mut checked = false;
    let result = Composite::new(first, second, &[Setpoint::default(); 5], |a, b| {
        checked = true;
        assert_eq!((a, b), expected);
        false
    });
    assert!(checked);
    assert!(result.is_err());
}

/**
 * Merge disjoint noncontiguous commands while holding the unowned slot.
 */
#[test]
fn combines_commands_with_shared_cycle_context() {
    let first = source(5, &[3, 0], 10.0);
    let second = source(5, &[4, 1], 20.0);
    let first_observations = Rc::clone(&first.observations);
    let second_observations = Rc::clone(&second.observations);
    let expected_ownership = (first.ownership, second.ownership);
    let references: Vec<_> = (0..5)
        .map(|axis| Setpoint {
            position: 100.0 + axis as f64,
            velocity: 0.0,
        })
        .collect();
    let mut composite = Composite::new(first, second, &references, |a, b| {
        assert_eq!((a, b), expected_ownership);
        true
    })
    .unwrap();
    assert!(
        composite
            .axis_ownership(5)
            .unwrap()
            .indices()
            .eq([0, 1, 3, 4])
    );

    assert_eq!(
        composite.axis_ownership(4),
        Err(AxisOwnershipError::AxisCountMismatch)
    );
    let mut feedback = [Feedback::default(); 5];
    for tick in 0..2 {
        // Feedback drifts away from the stationary reference.
        feedback[2].position = -50.0 - tick as f64;
        let period = Duration::from_millis(2 + tick);
        let state = if tick == 0 {
            Execution::Running
        } else {
            Execution::Pausing
        };
        let context = CycleContext {
            inputs: &boundless_cnc::ProcessInputs::default(),
            period,
            feedback: &feedback,
            state,
        };
        let MotionOutput::Command(commands) = composite.evaluate(context) else {
            panic!("expected combined command");
        };
        assert_eq!(commands.len(), 5);
        for (axis, base) in [(0, 10.0), (1, 20.0), (3, 10.0), (4, 20.0)] {
            assert_eq!(commands[axis].position, base + axis as f64);
            assert_eq!(commands[axis].velocity, -base - axis as f64);
        }
        assert_eq!(commands[2], references[2]);
        let observation = (feedback.as_ptr() as usize, feedback.len(), period, state);
        let expected = (tick as usize + 1, Some(observation));
        assert_eq!(first_observations.get(), expected);
        assert_eq!(second_observations.get(), expected);
    }
}
