// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 KernelDev
//! # draper-step
//! STEP file parser, exporter, and converter for the 3Draper kernel.
//!
//! Supports STEP AP203/AP214 (geometric and topological entities).

#![warn(clippy::unwrap_used)]

pub mod parser;
pub mod exporter;
pub mod schema;
pub mod converter;
pub mod bait_file_gate;
pub mod validation;
pub mod pmi;
pub mod pmi_render;
pub mod export_validation;

pub use parser::*;
pub use exporter::*;
pub use schema::*;
pub use converter::*;
pub use validation::*;
pub use pmi::*;
pub use pmi_render::*;
pub use export_validation::{
    validate_exported_step, ExportValidationReport, ExportValidationIssue, ExportSeverity,
};
