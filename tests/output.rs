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

#![allow(missing_docs)]

use std::sync::Arc;

use arrow::array::{Array, Float32Array, ListArray, StringArray, StructArray};
use arrow::datatypes::DataType;
use dora_node_api::{MetadataParameters, Parameter};
use dora_openarm_keyboard_rust::output::{
    build_pose_output, build_status_output, timestamp_metadata,
};

#[test]
fn pose_output_preserves_upstream_struct_list_float32_schema_and_values() {
    let output = build_pose_output([0.1, -0.2, 0.3, 1.0, 0.0, 0.0, 0.0, -0.785]);
    assert_eq!(output.len(), 1);
    assert_eq!(
        output.data_type(),
        &DataType::Struct(
            vec![arrow::datatypes::Field::new(
                "pose",
                DataType::List(Arc::new(arrow::datatypes::Field::new(
                    "item",
                    DataType::Float32,
                    true,
                ))),
                true,
            )]
            .into()
        )
    );

    let structure = output
        .as_any()
        .downcast_ref::<StructArray>()
        .expect("pose is a StructArray");
    let list = structure
        .column(0)
        .as_any()
        .downcast_ref::<ListArray>()
        .expect("pose field is a ListArray");
    assert_eq!(list.len(), 1);
    let value = list.value(0);
    let values = value
        .as_any()
        .downcast_ref::<Float32Array>()
        .expect("list values are Float32");
    assert_eq!(
        values.values(),
        &[0.1, -0.2, 0.3, 1.0, 0.0, 0.0, 0.0, -0.785]
    );
}

#[test]
fn status_is_a_length_one_utf8_array() {
    let output = build_status_output("ready");
    assert_eq!(output.data_type(), &DataType::Utf8);
    let values = output
        .as_any()
        .downcast_ref::<StringArray>()
        .expect("status is a StringArray");
    assert_eq!(values.len(), 1);
    assert_eq!(values.value(0), "ready");
}

#[test]
fn timestamp_metadata_is_an_integer_parameter() {
    let metadata: MetadataParameters = timestamp_metadata(42);
    assert!(matches!(
        metadata.get("timestamp"),
        Some(Parameter::Integer(42))
    ));
}
