use crate::ValidationError;

/**
 * Return the largest collection length whose items all fit in a `u32` index.
 *
 * A collection of `u32::MAX + 1` elements uses indices from zero through
 * `u32::MAX`. Targets that cannot represent that length are capped by
 * `usize::MAX`.
 */
pub(crate) fn maximum_indexed_collection_length() -> usize {
    usize::try_from(u64::from(u32::MAX) + 1).unwrap_or(usize::MAX)
}

/**
 * Report whether a `u32` index lies outside a collection of the given length.
 *
 * An index that cannot be represented by `usize` cannot address a collection
 * on the current target and is therefore out of bounds.
 */
pub(crate) fn u32_index_out_of_bounds(index: u32, length: usize) -> bool {
    usize::try_from(index).map_or(true, |index| index >= length)
}

/**
 * Verify that every instruction in a collection can be addressed by a `u32`.
 */
pub(crate) fn validate_instruction_count(count: usize) -> Result<(), ValidationError> {
    if count > maximum_indexed_collection_length() {
        Err(ValidationError::InstructionCollectionTooLarge { count })
    } else {
        Ok(())
    }
}

/**
 * Verify that every constant in a collection can be addressed by a `u32`.
 */
pub(crate) fn validate_constant_count(count: usize) -> Result<(), ValidationError> {
    if count > maximum_indexed_collection_length() {
        Err(ValidationError::ConstantCollectionTooLarge { count })
    } else {
        Ok(())
    }
}

/**
 * Verify that every host import in a collection can be addressed by a `u32`.
 */
pub(crate) fn validate_host_import_count(count: usize) -> Result<(), ValidationError> {
    if count > maximum_indexed_collection_length() {
        Err(ValidationError::HostImportCollectionTooLarge { count })
    } else {
        Ok(())
    }
}

/**
 * Convert the next instruction index to `u32` without truncation.
 */
pub(crate) fn checked_instruction_index(count: usize) -> Result<u32, ValidationError> {
    u32::try_from(count).map_err(|_| ValidationError::InstructionIndexOverflow { count })
}

/**
 * Convert the next constant index to `u32` without truncation.
 */
pub(crate) fn checked_constant_index(count: usize) -> Result<u32, ValidationError> {
    u32::try_from(count).map_err(|_| ValidationError::ConstantIndexOverflow { count })
}

/**
 * Convert the next host import index to `u32` without truncation.
 */
pub(crate) fn checked_host_import_index(count: usize) -> Result<u32, ValidationError> {
    u32::try_from(count).map_err(|_| ValidationError::HostImportIndexOverflow { count })
}

#[cfg(test)]
mod tests {
    use super::*;

    /**
     * Verifies the largest fully addressable collection length is accepted.
     */
    #[test]
    fn maximum_collection_length_is_accepted() {
        let maximum = maximum_indexed_collection_length();

        assert_eq!(validate_instruction_count(maximum), Ok(()));
        assert_eq!(validate_constant_count(maximum), Ok(()));
        assert_eq!(validate_host_import_count(maximum), Ok(()));
    }

    /**
     * Verifies a representable collection length beyond the boundary is rejected.
     */
    #[test]
    fn collection_length_beyond_the_boundary_is_rejected() {
        let Some(count) = maximum_indexed_collection_length().checked_add(1) else {
            return;
        };

        assert_eq!(
            validate_instruction_count(count),
            Err(ValidationError::InstructionCollectionTooLarge { count })
        );
        assert_eq!(
            validate_constant_count(count),
            Err(ValidationError::ConstantCollectionTooLarge { count })
        );
        assert_eq!(
            validate_host_import_count(count),
            Err(ValidationError::HostImportCollectionTooLarge { count })
        );
    }

    /**
     * Verifies the largest representable instruction index is accepted.
     */
    #[test]
    fn checked_index_accepts_u32_maximum() {
        let Ok(maximum_index) = usize::try_from(u32::MAX) else {
            return;
        };

        assert_eq!(checked_instruction_index(maximum_index), Ok(u32::MAX));
        assert_eq!(checked_host_import_index(maximum_index), Ok(u32::MAX));
    }

    /**
     * Verifies the largest representable constant index is accepted.
     */
    #[test]
    fn checked_constant_index_accepts_u32_maximum() {
        let Ok(maximum_index) = usize::try_from(u32::MAX) else {
            return;
        };

        assert_eq!(checked_constant_index(maximum_index), Ok(u32::MAX));
    }

    /**
     * Verifies an unrepresentable next instruction index is rejected.
     */
    #[test]
    fn checked_index_rejects_values_beyond_u32() {
        let Some(count) = usize::try_from(u32::MAX)
            .ok()
            .and_then(|index| index.checked_add(1))
        else {
            return;
        };

        assert_eq!(
            checked_instruction_index(count),
            Err(ValidationError::InstructionIndexOverflow { count })
        );
        assert_eq!(
            checked_host_import_index(count),
            Err(ValidationError::HostImportIndexOverflow { count })
        );
    }

    /**
     * Verifies an unrepresentable next constant index is rejected.
     */
    #[test]
    fn checked_constant_index_rejects_values_beyond_u32() {
        let Some(count) = usize::try_from(u32::MAX)
            .ok()
            .and_then(|index| index.checked_add(1))
        else {
            return;
        };

        assert_eq!(
            checked_constant_index(count),
            Err(ValidationError::ConstantIndexOverflow { count })
        );
    }

    /**
     * Verifies index checks distinguish the last index from the collection length.
     */
    #[test]
    fn index_bounds_distinguish_last_index_from_length() {
        let Ok(full_length) = usize::try_from(u64::from(u32::MAX) + 1) else {
            return;
        };

        assert!(!u32_index_out_of_bounds(u32::MAX, full_length));
        assert!(u32_index_out_of_bounds(u32::MAX, full_length - 1));
    }
}
