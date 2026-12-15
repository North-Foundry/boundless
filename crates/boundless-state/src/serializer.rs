use std::fmt::Display;

use serde::ser::{
    Error as SerError, Impossible, Serialize, SerializeMap, SerializeSeq, SerializeStruct,
    SerializeStructVariant, SerializeTuple, SerializeTupleStruct, SerializeTupleVariant,
    Serializer,
};
use serde_json::{Error, Map, Number, Value};

/**
 * Serialize a value to JSON while validating every floating-point value in one pass.
 *
 * Conversion and map-key acceptance follow serde_json's default-feature `Value`
 * serializer, except that non-finite floats are rejected instead of becoming
 * null. Private struct encodings used by serde_json's optional `raw_value` and
 * `arbitrary_precision` features are outside this serializer's data model.
 */
pub(super) fn to_value<T: Serialize + ?Sized>(value: &T) -> Result<Value, Error> {
    value.serialize(StateSerializer)
}

fn non_finite_float() -> Error {
    <Error as SerError>::custom("non-finite floating point state")
}

fn key_must_be_a_string() -> Error {
    <Error as SerError>::custom("key must be a string")
}

fn integer_out_of_range() -> Error {
    <Error as SerError>::custom("integer out of range for JSON")
}

/**
 * Convert a finite floating-point value into a JSON number.
 */
fn finite_float(value: f64) -> Result<Value, Error> {
    Number::from_f64(value)
        .map(Value::Number)
        .ok_or_else(non_finite_float)
}

macro_rules! integer_values {
    ($($method:ident($type:ty) => $target:ident),* $(,)?) => {
        $(fn $method(self, value: $type) -> Result<Value, Error> { self.$target(value.into()) })*
    };
}

macro_rules! string_keys {
    ($($method:ident($type:ty)),* $(,)?) => {
        $(fn $method(self, value: $type) -> Result<String, Error> { Ok(value.to_string()) })*
    };
}

macro_rules! rejected_keys {
    ($($method:ident($($type:ty),*) -> $result:ty),* $(,)?) => {
        $(fn $method(self $(, _: $type)*) -> Result<$result, Error> { Err(key_must_be_a_string()) })*
    };
}

macro_rules! delegate_tuple {
    ($trait:ident, $method:ident) => {
        impl $trait for JsonArray {
            type Ok = Value;
            type Error = Error;
            fn $method<T: ?Sized + Serialize>(&mut self, value: &T) -> Result<(), Error> {
                SerializeSeq::serialize_element(self, value)
            }
            fn end(self) -> Result<Value, Error> {
                SerializeSeq::end(self)
            }
        }
    };
}

macro_rules! null_values {
    ($($method:ident($($type:ty),*)),* $(,)?) => {
        $(fn $method(self $(, _: $type)*) -> Result<Value, Error> { Ok(Value::Null) })*
    };
}

macro_rules! float_keys {
    ($($method:ident($type:ty)),* $(,)?) => {
        $(fn $method(self, value: $type) -> Result<String, Error> { if value.is_finite() { Ok(serde_json::to_string(&value)?) } else { Err(non_finite_float()) } })*
    };
}

/**
 * Convert serde data directly into JSON values while rejecting non-finite floats.
 */
struct StateSerializer;

impl Serializer for StateSerializer {
    type Ok = Value;
    type Error = Error;
    type SerializeSeq = JsonArray;
    type SerializeTuple = JsonArray;
    type SerializeTupleStruct = JsonArray;
    type SerializeTupleVariant = JsonTupleVariant;
    type SerializeMap = JsonMap;
    type SerializeStruct = JsonMap;
    type SerializeStructVariant = JsonStructVariant;

    fn serialize_bool(self, value: bool) -> Result<Value, Error> {
        Ok(Value::Bool(value))
    }

    integer_values!(
        serialize_i8(i8) => serialize_i64,
        serialize_i16(i16) => serialize_i64,
        serialize_i32(i32) => serialize_i64,
        serialize_u8(u8) => serialize_u64,
        serialize_u16(u16) => serialize_u64,
        serialize_u32(u32) => serialize_u64,
    );

    fn serialize_i64(self, value: i64) -> Result<Value, Error> {
        Ok(Value::Number(value.into()))
    }

    fn serialize_i128(self, value: i128) -> Result<Value, Error> {
        if let Ok(value) = u64::try_from(value) {
            Ok(Value::Number(value.into()))
        } else if let Ok(value) = i64::try_from(value) {
            Ok(Value::Number(value.into()))
        } else {
            Err(integer_out_of_range())
        }
    }

    fn serialize_u64(self, value: u64) -> Result<Value, Error> {
        Ok(Value::Number(value.into()))
    }

    fn serialize_u128(self, value: u128) -> Result<Value, Error> {
        if let Ok(value) = u64::try_from(value) {
            Ok(Value::Number(value.into()))
        } else {
            Err(integer_out_of_range())
        }
    }

    fn serialize_f32(self, value: f32) -> Result<Value, Error> {
        finite_float(f64::from(value))
    }

    fn serialize_f64(self, value: f64) -> Result<Value, Error> {
        finite_float(value)
    }

    fn serialize_char(self, value: char) -> Result<Value, Error> {
        Ok(Value::String(value.to_string()))
    }

    fn serialize_str(self, value: &str) -> Result<Value, Error> {
        Ok(Value::String(value.to_owned()))
    }

    fn serialize_bytes(self, value: &[u8]) -> Result<Value, Error> {
        Ok(Value::Array(
            value.iter().copied().map(Value::from).collect(),
        ))
    }

    null_values!(
        serialize_none(),
        serialize_unit(),
        serialize_unit_struct(&'static str)
    );

    fn serialize_some<T: ?Sized + Serialize>(self, value: &T) -> Result<Value, Error> {
        value.serialize(self)
    }

    fn serialize_unit_variant(
        self,
        _: &'static str,
        _: u32,
        variant: &'static str,
    ) -> Result<Value, Error> {
        Ok(Value::String(variant.to_owned()))
    }

    fn serialize_newtype_struct<T: ?Sized + Serialize>(
        self,
        _: &'static str,
        value: &T,
    ) -> Result<Value, Error> {
        value.serialize(self)
    }

    fn serialize_newtype_variant<T: ?Sized + Serialize>(
        self,
        _: &'static str,
        _: u32,
        variant: &'static str,
        value: &T,
    ) -> Result<Value, Error> {
        let value = value.serialize(self)?;
        let mut object = Map::with_capacity(1);
        object.insert(variant.to_owned(), value);
        Ok(Value::Object(object))
    }

    fn serialize_seq(self, len: Option<usize>) -> Result<JsonArray, Error> {
        Ok(JsonArray {
            elements: Vec::with_capacity(len.unwrap_or(0)),
        })
    }

    fn serialize_tuple(self, len: usize) -> Result<JsonArray, Error> {
        self.serialize_seq(Some(len))
    }

    fn serialize_tuple_struct(self, _: &'static str, len: usize) -> Result<JsonArray, Error> {
        self.serialize_seq(Some(len))
    }

    fn serialize_tuple_variant(
        self,
        _: &'static str,
        _: u32,
        variant: &'static str,
        len: usize,
    ) -> Result<JsonTupleVariant, Error> {
        Ok(JsonTupleVariant {
            name: variant,
            elements: Vec::with_capacity(len),
        })
    }

    fn serialize_map(self, len: Option<usize>) -> Result<JsonMap, Error> {
        Ok(JsonMap {
            map: Map::with_capacity(len.unwrap_or(0)),
            next_key: None,
        })
    }

    fn serialize_struct(self, _: &'static str, len: usize) -> Result<JsonMap, Error> {
        self.serialize_map(Some(len))
    }

    fn serialize_struct_variant(
        self,
        _: &'static str,
        _: u32,
        variant: &'static str,
        len: usize,
    ) -> Result<JsonStructVariant, Error> {
        Ok(JsonStructVariant {
            name: variant,
            map: Map::with_capacity(len),
        })
    }

    fn collect_str<T: ?Sized + Display>(self, value: &T) -> Result<Value, Error> {
        Ok(Value::String(value.to_string()))
    }
}

struct JsonArray {
    elements: Vec<Value>,
}

impl SerializeSeq for JsonArray {
    type Ok = Value;
    type Error = Error;

    fn serialize_element<T: ?Sized + Serialize>(&mut self, value: &T) -> Result<(), Error> {
        self.elements.push(value.serialize(StateSerializer)?);
        Ok(())
    }

    fn end(self) -> Result<Value, Error> {
        Ok(Value::Array(self.elements))
    }
}

delegate_tuple!(SerializeTuple, serialize_element);
delegate_tuple!(SerializeTupleStruct, serialize_field);

struct JsonTupleVariant {
    name: &'static str,
    elements: Vec<Value>,
}

impl SerializeTupleVariant for JsonTupleVariant {
    type Ok = Value;
    type Error = Error;

    fn serialize_field<T: ?Sized + Serialize>(&mut self, value: &T) -> Result<(), Error> {
        self.elements.push(value.serialize(StateSerializer)?);
        Ok(())
    }

    fn end(self) -> Result<Value, Error> {
        let mut object = Map::with_capacity(1);
        object.insert(self.name.to_owned(), Value::Array(self.elements));
        Ok(Value::Object(object))
    }
}

struct JsonMap {
    map: Map<String, Value>,
    next_key: Option<String>,
}

impl SerializeMap for JsonMap {
    type Ok = Value;
    type Error = Error;

    fn serialize_key<T: ?Sized + Serialize>(&mut self, key: &T) -> Result<(), Error> {
        self.next_key = Some(key.serialize(MapKeySerializer)?);
        Ok(())
    }

    fn serialize_value<T: ?Sized + Serialize>(&mut self, value: &T) -> Result<(), Error> {
        let key = self
            .next_key
            .take()
            .expect("serialize_value called before serialize_key");
        self.map.insert(key, value.serialize(StateSerializer)?);
        Ok(())
    }

    fn serialize_entry<K: ?Sized + Serialize, V: ?Sized + Serialize>(
        &mut self,
        key: &K,
        value: &V,
    ) -> Result<(), Error> {
        let key = key.serialize(MapKeySerializer)?;
        self.map.insert(key, value.serialize(StateSerializer)?);
        Ok(())
    }

    fn end(self) -> Result<Value, Error> {
        Ok(Value::Object(self.map))
    }
}

impl SerializeStruct for JsonMap {
    type Ok = Value;
    type Error = Error;

    fn serialize_field<T: ?Sized + Serialize>(
        &mut self,
        key: &'static str,
        value: &T,
    ) -> Result<(), Error> {
        let value = value.serialize(StateSerializer)?;
        self.map.insert(key.to_owned(), value);
        Ok(())
    }

    fn end(self) -> Result<Value, Error> {
        SerializeMap::end(self)
    }
}

struct JsonStructVariant {
    name: &'static str,
    map: Map<String, Value>,
}

impl SerializeStructVariant for JsonStructVariant {
    type Ok = Value;
    type Error = Error;

    fn serialize_field<T: ?Sized + Serialize>(
        &mut self,
        key: &'static str,
        value: &T,
    ) -> Result<(), Error> {
        let value = value.serialize(StateSerializer)?;
        self.map.insert(key.to_owned(), value);
        Ok(())
    }

    fn end(self) -> Result<Value, Error> {
        let mut object = Map::with_capacity(1);
        object.insert(self.name.to_owned(), Value::Object(self.map));
        Ok(Value::Object(object))
    }
}

struct MapKeySerializer;

impl Serializer for MapKeySerializer {
    type Ok = String;
    type Error = Error;
    type SerializeSeq = Impossible<String, Error>;
    type SerializeTuple = Impossible<String, Error>;
    type SerializeTupleStruct = Impossible<String, Error>;
    type SerializeTupleVariant = Impossible<String, Error>;
    type SerializeMap = Impossible<String, Error>;
    type SerializeStruct = Impossible<String, Error>;
    type SerializeStructVariant = Impossible<String, Error>;

    string_keys!(
        serialize_bool(bool),
        serialize_i8(i8),
        serialize_i16(i16),
        serialize_i32(i32),
        serialize_i64(i64),
        serialize_i128(i128),
        serialize_u8(u8),
        serialize_u16(u16),
        serialize_u32(u32),
        serialize_u64(u64),
        serialize_u128(u128),
        serialize_char(char),
        serialize_str(&str),
    );

    float_keys!(serialize_f32(f32), serialize_f64(f64));

    rejected_keys!(
        serialize_bytes(&[u8]) -> String,
        serialize_none() -> String,
        serialize_unit() -> String,
        serialize_unit_struct(&'static str) -> String,
        serialize_seq(Option<usize>) -> Self::SerializeSeq,
        serialize_tuple(usize) -> Self::SerializeTuple,
        serialize_tuple_struct(&'static str, usize) -> Self::SerializeTupleStruct,
        serialize_tuple_variant(&'static str, u32, &'static str, usize) -> Self::SerializeTupleVariant,
        serialize_map(Option<usize>) -> Self::SerializeMap,
        serialize_struct(&'static str, usize) -> Self::SerializeStruct,
        serialize_struct_variant(&'static str, u32, &'static str, usize) -> Self::SerializeStructVariant,
    );

    fn serialize_some<T: ?Sized + Serialize>(self, _: &T) -> Result<String, Error> {
        Err(key_must_be_a_string())
    }

    fn serialize_unit_variant(
        self,
        _: &'static str,
        _: u32,
        variant: &'static str,
    ) -> Result<String, Error> {
        Ok(variant.to_owned())
    }

    fn serialize_newtype_struct<T: ?Sized + Serialize>(
        self,
        _: &'static str,
        value: &T,
    ) -> Result<String, Error> {
        value.serialize(self)
    }

    fn serialize_newtype_variant<T: ?Sized + Serialize>(
        self,
        _: &'static str,
        _: u32,
        _: &'static str,
        _: &T,
    ) -> Result<String, Error> {
        Err(key_must_be_a_string())
    }

    fn collect_str<T: ?Sized + Display>(self, value: &T) -> Result<String, Error> {
        Ok(value.to_string())
    }
}
