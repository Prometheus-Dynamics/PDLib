//! Error types for PDLib.

use thiserror::Error;

/// Result alias using [`Error`].
pub type Result<T> = std::result::Result<T, Error>;

/// Errors returned by PDLib operations.
#[derive(Debug, Error)]
pub enum Error {
    /// Invalid argument, target, port name, or configuration value.
    #[error("invalid argument: {0}")]
    InvalidArgument(String),

    /// Target endpoint or device is not currently connected.
    #[error("disconnected: {0}")]
    Disconnected(String),

    /// An Orion transport, discovery, or action call failed.
    #[error("orion error: {0}")]
    Orion(String),

    /// Action or request timed out waiting for a reply.
    #[error("timeout: {0}")]
    Timeout(String),

    /// Requested resource, pipeline, port, or action was not found.
    #[error("not found: {0}")]
    NotFound(String),

    /// Payload could not be decoded into the expected representation.
    #[error("decode error: {0}")]
    Decode(String),

    /// Internal runtime error.
    #[error("internal error: {0}")]
    Internal(String),
}
