//! Test bridge for the DIAGNOSTIC toolkit in `rust/fbw/diagnostics`.
//!
//! The toolkit is owned by TEAM C / ROLE 2 and is not a control law. This file
//! only makes its `#[cfg(test)]` checks discoverable by `cargo test -p fbw`.
//! If the principal wires `pub mod diagnostics;` into `fbw/src/lib.rs`, this
//! bridge can be removed (or kept; the tests are deterministic and side-effect
//! free).

#[path = "../diagnostics/mod.rs"]
mod diagnostics;
