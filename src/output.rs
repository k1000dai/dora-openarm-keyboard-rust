// Copyright 2026 Enactic, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

//! Arrow array builders for dora outputs, matching upstream `main.py`'s
//! `pa.array(...)` payloads exactly:
//!
//! - `pose_right` / `pose_left`: `StructArray` len 1 with one field,
//!   `pose: List<Float32>` of length 8, matching upstream's
//!   `pa.array([{"pose": pose}], type=pa.struct({"pose":
//!   pa.list_(pa.float32())}))`.
//! - `status`: `Utf8Array` len 1 (`"ready"` at startup, then control-key
//!   notes).
//!
//! Every tick's outputs carry a `timestamp` metadata key holding upstream's
//! `time.time_ns()` as [`Parameter::Integer`]; the one-time startup
//! `status` does not.

use std::sync::Arc;

use arrow::array::{ArrayRef, Float32Array, ListArray, StringArray, StructArray};
use arrow::buffer::OffsetBuffer;
use arrow::datatypes::{DataType, Field, Fields};
use dora_node_api::{MetadataParameters, Parameter};

/// Wraps a pose as a length-1 `StructArray`: `[{"pose": [...]}]`, upstream
/// `build_pose_output`.
#[must_use]
pub fn build_pose_output(pose: [f32; 8]) -> ArrayRef {
    let item_field = Arc::new(Field::new("item", DataType::Float32, true));
    let values: ArrayRef = Arc::new(Float32Array::from(pose.to_vec()));
    let offsets = OffsetBuffer::from_lengths([pose.len()]);
    let pose_list = ListArray::new(item_field.clone(), offsets, values, None);

    let pose_field = Arc::new(Field::new("pose", DataType::List(item_field), true));
    Arc::new(StructArray::new(
        Fields::from(vec![pose_field]),
        vec![Arc::new(pose_list)],
        None,
    ))
}

/// Wraps a status string as a length-1 `Utf8Array`, upstream
/// `pa.array([status])`.
#[must_use]
pub fn build_status_output(status: &str) -> ArrayRef {
    Arc::new(StringArray::from(vec![status]))
}

/// The metadata sent with every per-tick output: upstream's
/// `{"timestamp": time.time_ns()}`, carried as an integer parameter.
#[must_use]
pub fn timestamp_metadata(timestamp_ns: i64) -> MetadataParameters {
    let mut parameters = MetadataParameters::new();
    parameters.insert("timestamp".to_owned(), Parameter::Integer(timestamp_ns));
    parameters
}
