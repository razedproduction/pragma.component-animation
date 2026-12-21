//! The error type of the animation component.

use pragma_core::base::BaseError;

/// Every failure of the animation component.
///
/// Nothing in the component panics: a failure is a value of this type, returned from the call
/// that observed it (DECISIONS.md #13, architecture §12). The enum is `#[non_exhaustive]`: it
/// gains variants as the milestones land (invalid clips and networks, missing extension nodes,
/// rig mismatches), so match it with a wildcard arm.
///
/// ```
/// use pragma_animation_core::AnimationError;
/// use pragma_animation_core::pragma_core::base::HandlePool;
///
/// // Errors of pragma_core's primitives convert with `?`; a stale handle is one of them.
/// fn stale() -> Result<(), AnimationError> {
///     let mut pool = HandlePool::new();
///     let id = pool.insert("walk")?;
///     pool.remove(id)?;
///     pool.remove(id)?; // the second removal names a stale handle
///     Ok(())
/// }
/// let error = stale().unwrap_err();
/// assert!(error.is_stale_id());
/// assert!(!error.is_out_of_memory());
/// ```
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
#[non_exhaustive]
pub enum AnimationError {
    /// A count or time interval exceeds the runtime budget.
    #[error("animation limit exceeded for {0}")]
    Limit(&'static str),
    /// A document, sample or operation violates a runtime invariant.
    #[error("invalid {0}")]
    Invalid(&'static str),
    /// The caller supplied buffers for another skeleton or curve layout.
    #[error("incompatible animation buffers")]
    Layout,
    /// All preallocated buffers are in use.
    #[error("pose pool exhausted")]
    Exhausted,
    /// A primitive of pragma_core failed: a stale handle, an exhausted pool, out of memory.
    #[error(transparent)]
    Base(#[from] BaseError),
}

impl AnimationError {
    /// Whether an allocation failed. The operation that needed the memory was not applied.
    ///
    /// ```
    /// use pragma_animation_core::AnimationError;
    /// use pragma_animation_core::pragma_core::base::BaseError;
    ///
    /// assert!(!AnimationError::from(BaseError::CapacityExhausted).is_out_of_memory());
    /// ```
    #[must_use]
    pub fn is_out_of_memory(&self) -> bool {
        matches!(self, Self::Base(BaseError::OutOfMemory { .. }))
    }

    /// Whether an id named something that no longer exists (an unloaded clip, a removed instance).
    #[must_use]
    pub fn is_stale_id(&self) -> bool {
        matches!(self, Self::Base(BaseError::StaleHandle { .. }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn errors_of_the_foundation_convert_and_keep_their_message() {
        let base = BaseError::CapacityExhausted;
        let error = AnimationError::from(base.clone());
        assert_eq!(error.to_string(), base.to_string());
        assert!(!error.is_out_of_memory());
        assert!(!error.is_stale_id());
    }
}
