use boundless_cnc::{AxisOwnership, AxisOwnershipError};

/**
 * Check single axis ownership and queries outside the machine.
 */
#[test]
fn single_axis() {
    let ownership = AxisOwnership::new(4, &[2]).unwrap();
    assert_eq!(ownership.axis_count(), 4);
    assert!(ownership.indices().eq([2]));
    assert!(!ownership.owns(0));
    assert!(ownership.owns(2));
    assert!(!ownership.owns(4));
    assert!(!ownership.owns(usize::MAX));
}

/**
 * Check that unsorted input is exposed in machine order.
 */
#[test]
fn multiple_axes_in_machine_order() {
    let ownership = AxisOwnership::new(8, &[6, 1, 4]).unwrap();
    assert!(ownership.indices().eq([1, 4, 6]));
    for axis in 0..8 {
        assert_eq!(ownership.owns(axis), [1, 4, 6].contains(&axis));
    }
}

/**
 * Check both constructors at the full machine capacity.
 */
#[test]
fn full_capacity() {
    let indices: [usize; 16] = std::array::from_fn(|i| 15 - i);
    let all = AxisOwnership::all(16).unwrap();
    assert_eq!(all, AxisOwnership::new(16, &indices).unwrap());
    assert!(all.indices().eq(0..16));
    assert!(all.owns(15));
    assert!(!all.owns(16));
}

/**
 * Check three disjoint assignments with gaps in machine order.
 */
#[test]
fn disjoint_assignments_with_gaps() {
    let assignments = [
        AxisOwnership::new(10, &[7, 0]).unwrap(),
        AxisOwnership::new(10, &[4, 2]).unwrap(),
        AxisOwnership::new(10, &[9]).unwrap(),
    ];
    assert_eq!(AxisOwnership::validate_disjoint(10, &assignments), Ok(()));
}

/**
 * Check conflicts in later assignments and the lowest common axis.
 */
#[test]
fn later_conflicts() {
    let assignments = [
        AxisOwnership::new(8, &[0]).unwrap(),
        AxisOwnership::new(8, &[6, 2, 4]).unwrap(),
        AxisOwnership::new(8, &[6, 5, 2]).unwrap(),
    ];
    assert_eq!(
        AxisOwnership::validate_disjoint(8, &assignments),
        Err(AxisOwnershipError::Overlap(2))
    );
}

/**
 * Check that assignments must match the machine axis count.
 */
#[test]
fn mismatched_counts() {
    let assignments = [
        AxisOwnership::new(4, &[0]).unwrap(),
        AxisOwnership::new(5, &[1]).unwrap(),
    ];
    assert_eq!(
        AxisOwnership::validate_disjoint(4, &assignments),
        Err(AxisOwnershipError::AxisCountMismatch)
    );
}

/**
 * Check invalid counts, empty ownership and invalid or repeated indices.
 */
#[test]
fn invalid_inputs() {
    for count in [0, 17, usize::MAX] {
        assert_eq!(
            AxisOwnership::validate_disjoint(count, &[]),
            Err(AxisOwnershipError::InvalidAxisCount)
        );
        assert_eq!(
            AxisOwnership::all(count),
            Err(AxisOwnershipError::InvalidAxisCount)
        );
        assert_eq!(
            AxisOwnership::new(count, &[0]),
            Err(AxisOwnershipError::InvalidAxisCount)
        );
    }
    assert_eq!(AxisOwnership::new(4, &[]), Err(AxisOwnershipError::Empty));
    for index in [4, usize::MAX] {
        assert_eq!(
            AxisOwnership::new(4, &[index]),
            Err(AxisOwnershipError::InvalidIndex(index))
        );
    }
    assert_eq!(
        AxisOwnership::new(4, &[3, 1, 3]),
        Err(AxisOwnershipError::Duplicate(3))
    );
}
