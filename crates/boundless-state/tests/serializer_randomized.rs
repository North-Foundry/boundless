use std::collections::BTreeMap;

use serde::Serialize;
use serde::ser::{
    SerializeSeq, SerializeStruct, SerializeStructVariant, SerializeTupleStruct,
    SerializeTupleVariant, Serializer,
};

mod serializer_support;

use serializer_support::{
    SingleEntryMap, assert_json_equivalent, assert_matches_serde_json, assert_rejected,
    assert_rejected_like_serde_json,
};

const FLOAT_SEED: u64 = 0x5EED_1234_5678_9ABC;
const INTEGER_SEED: u64 = 0x1A2B_3C4D_5E6F_7081;
const MODEL_SEED: u64 = 0xA5A5_5A5A_0F0F_F0F0;
const RANDOM_FLOAT_CASES: usize = 100_000;
const RANDOM_INTEGER_CASES: usize = 10_000;
const RANDOM_MODEL_CASES: usize = 1_000;
const CHUNK_SIZE: usize = 4_096;

struct SplitMix64(u64);

impl SplitMix64 {
    /**
     * Advance the generator using SplitMix64 mixing.
     */
    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut value = self.0;
        value = (value ^ (value >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        value = (value ^ (value >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        value ^ (value >> 31)
    }

    /**
     * Return a bounded index derived from the next 64-bit draw.
     */
    fn below(&mut self, upper: usize) -> usize {
        (self.next_u64() % upper as u64) as usize
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct BitsF32(u32);

impl Serialize for BitsF32 {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: Serializer,
    {
        serializer.serialize_f32(f32::from_bits(self.0))
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct BitsF64(u64);

impl Serialize for BitsF64 {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: Serializer,
    {
        serializer.serialize_f64(f64::from_bits(self.0))
    }
}

/**
 * Serialize chunked maps and compare every chunk independently for useful failure paths.
 */
fn assert_chunked_maps_match<T>(chunks: &[BTreeMap<T, u32>], context: &str)
where
    T: Clone + Serialize + Ord + Send + Sync + 'static,
{
    let expected = serde_json::to_value(chunks).expect("serde_json chunked maps");
    let registry = boundless_state::Registry::new();
    registry
        .register("/chunks", chunks.to_vec())
        .expect("register chunked maps");
    let actual = registry.read("/chunks").expect("read chunked maps");
    let actual = actual.as_array().expect("actual chunks");
    let expected = expected.as_array().expect("expected chunks");
    assert_eq!(actual.len(), expected.len(), "{context}: chunk count");
    for (index, (actual, expected)) in actual.iter().zip(expected).enumerate() {
        assert_json_equivalent(actual, expected, &format!("{context} chunk {index}"));
    }
}

#[test]
/**
 * Verify sampled f32 exponent classes, random raw bit patterns, and map keys against serde_json.
 */
fn random_f32_bit_patterns_match_serde_json_values_and_keys() {
    let mut generator = SplitMix64(FLOAT_SEED);
    let mut finite_values = Vec::with_capacity(RANDOM_FLOAT_CASES + 4_000);
    let mut finite_keys = Vec::with_capacity(RANDOM_FLOAT_CASES + 4_000);
    let mut non_finite = Vec::new();

    for exponent in 0..=254_u32 {
        for sign in [0_u32, 0x8000_0000] {
            for fixed_mantissa in [0_u32, 1, 0x3F_FFFF, 0x7F_FFFF] {
                let random_mantissa = (generator.next_u64() as u32) & 0x7F_FFFF;
                for mantissa in [fixed_mantissa, random_mantissa] {
                    let bits = sign | (exponent << 23) | mantissa;
                    let value = f32::from_bits(bits);
                    assert!(value.is_finite());
                    finite_values.push(value);
                    finite_keys.push(BitsF32(bits));
                }
            }
        }
    }

    for _ in 0..RANDOM_FLOAT_CASES {
        let bits = generator.next_u64() as u32;
        let value = f32::from_bits(bits);
        if value.is_finite() {
            finite_values.push(value);
            finite_keys.push(BitsF32(bits));
        } else if non_finite.len() < 32 {
            non_finite.push(bits);
        }
    }
    assert!(
        !non_finite.is_empty(),
        "random sample must include non-finite f32"
    );

    for (index, chunk) in finite_values.chunks(CHUNK_SIZE).enumerate() {
        let chunk = chunk.to_vec();
        assert_matches_serde_json(chunk, &format!("random f32 values chunk {index}"));
    }
    let key_chunks: Vec<BTreeMap<BitsF32, u32>> = finite_keys
        .chunks(CHUNK_SIZE)
        .enumerate()
        .map(|(chunk_index, chunk)| {
            chunk
                .iter()
                .enumerate()
                .map(|(index, key)| (*key, (chunk_index * CHUNK_SIZE + index) as u32))
                .collect()
        })
        .collect();
    assert_chunked_maps_match(&key_chunks, "random f32 keys");

    for bits in non_finite {
        let value = f32::from_bits(bits);
        assert_eq!(
            serde_json::to_value(value).expect("serde_json value"),
            serde_json::Value::Null
        );
        assert_rejected(value, &format!("non-finite f32 bits={bits:#010x}"));
        let key = SingleEntryMap {
            key: BitsF32(bits),
            value: 1_u8,
        };
        assert_rejected_like_serde_json(key, &format!("non-finite f32 key bits={bits:#010x}"));
    }
}

#[test]
/**
 * Verify sampled f64 exponent classes, random raw bit patterns, and map keys against serde_json.
 */
fn random_f64_bit_patterns_match_serde_json_values_and_keys() {
    let mut generator = SplitMix64(FLOAT_SEED ^ 0xF64F_64F6_4F64_F64F);
    let mut finite_values = Vec::with_capacity(RANDOM_FLOAT_CASES + 32_000);
    let mut finite_keys = Vec::with_capacity(RANDOM_FLOAT_CASES + 32_000);
    let mut non_finite = Vec::new();

    for exponent in 0..=2046_u64 {
        for sign in [0_u64, 0x8000_0000_0000_0000] {
            for fixed_mantissa in [0_u64, 1, 0x000F_FFFF_FFFF_FFFF, 0x000F_FFFF_FFFF_FFFE] {
                let random_mantissa = generator.next_u64() & 0x000F_FFFF_FFFF_FFFF;
                for mantissa in [fixed_mantissa, random_mantissa] {
                    let bits = sign | (exponent << 52) | mantissa;
                    let value = f64::from_bits(bits);
                    assert!(value.is_finite());
                    finite_values.push(value);
                    finite_keys.push(BitsF64(bits));
                }
            }
        }
    }

    for _ in 0..RANDOM_FLOAT_CASES {
        let bits = generator.next_u64();
        let value = f64::from_bits(bits);
        if value.is_finite() {
            finite_values.push(value);
            finite_keys.push(BitsF64(bits));
        } else if non_finite.len() < 32 {
            non_finite.push(bits);
        }
    }
    assert!(
        !non_finite.is_empty(),
        "random sample must include non-finite f64"
    );

    for (index, chunk) in finite_values.chunks(CHUNK_SIZE).enumerate() {
        let chunk = chunk.to_vec();
        assert_matches_serde_json(chunk, &format!("random f64 values chunk {index}"));
    }
    let key_chunks: Vec<BTreeMap<BitsF64, u32>> = finite_keys
        .chunks(CHUNK_SIZE)
        .enumerate()
        .map(|(chunk_index, chunk)| {
            chunk
                .iter()
                .enumerate()
                .map(|(index, key)| (*key, (chunk_index * CHUNK_SIZE + index) as u32))
                .collect()
        })
        .collect();
    assert_chunked_maps_match(&key_chunks, "random f64 keys");

    for bits in non_finite {
        let value = f64::from_bits(bits);
        assert_eq!(
            serde_json::to_value(value).expect("serde_json value"),
            serde_json::Value::Null
        );
        assert_rejected(value, &format!("non-finite f64 bits={bits:#018x}"));
        let key = SingleEntryMap {
            key: BitsF64(bits),
            value: 1_u8,
        };
        assert_rejected_like_serde_json(key, &format!("non-finite f64 key bits={bits:#018x}"));
    }
}

#[test]
/**
 * Verify random 128-bit integers match serde_json value limits and full-width map keys.
 */
fn random_128_bit_integers_match_serde_json_values_and_keys() {
    let mut generator = SplitMix64(INTEGER_SEED);
    let mut i128_values = Vec::new();
    let mut rejected_i128 = Vec::new();
    let mut i128_keys = Vec::with_capacity(RANDOM_INTEGER_CASES);
    let mut u128_values = Vec::new();
    let mut rejected_u128 = Vec::new();
    let mut u128_keys = Vec::with_capacity(RANDOM_INTEGER_CASES);

    for index in 0..RANDOM_INTEGER_CASES {
        let signed = generator.next_u64() as i128 | ((generator.next_u64() as i128) << 64);
        i128_keys.push(signed);
        if signed >= i64::MIN as i128 && signed <= u64::MAX as i128 {
            i128_values.push(signed);
        } else if rejected_i128.len() < 32 {
            rejected_i128.push(signed);
        }

        let unsigned = generator.next_u64() as u128 | ((generator.next_u64() as u128) << 64);
        u128_keys.push(unsigned);
        if unsigned <= u64::MAX as u128 {
            u128_values.push(unsigned);
        } else if rejected_u128.len() < 32 {
            rejected_u128.push(unsigned);
        }
        if index % 97 == 0 {
            i128_keys.push(i128::from(index as i64) << 64);
            u128_keys.push(u128::from(index as u64) << 64);
        }
    }
    assert!(!rejected_i128.is_empty());
    assert!(!rejected_u128.is_empty());

    assert_matches_serde_json(i128_values, "random accepted i128 values");
    assert_matches_serde_json(u128_values, "random accepted u128 values");
    for value in rejected_i128 {
        assert_rejected_like_serde_json(value, &format!("rejected i128 value {value}"));
    }
    for value in rejected_u128 {
        assert_rejected_like_serde_json(value, &format!("rejected u128 value {value}"));
    }

    let signed_chunks: Vec<BTreeMap<i128, u32>> = i128_keys
        .chunks(512)
        .map(|chunk| {
            chunk
                .iter()
                .copied()
                .enumerate()
                .map(|(index, key)| (key, index as u32))
                .collect()
        })
        .collect();
    let unsigned_chunks: Vec<BTreeMap<u128, u32>> = u128_keys
        .chunks(512)
        .map(|chunk| {
            chunk
                .iter()
                .copied()
                .enumerate()
                .map(|(index, key)| (key, index as u32))
                .collect()
        })
        .collect();
    let key_suite = (signed_chunks, unsigned_chunks);
    assert_matches_serde_json(key_suite, "random i128 and u128 map keys");
}

#[derive(Clone)]
enum Model {
    Null,
    Bool(bool),
    Signed(i64),
    Unsigned(u64),
    Float32(f32),
    Float64(f64),
    Text(String),
    Bytes(Vec<u8>),
    Sequence(Vec<Model>),
    Map(BTreeMap<String, Model>),
    UnitStruct,
    TupleStruct(i32, bool),
    Newtype(Box<Model>),
    UnitVariant,
    NewtypeVariant(Box<Model>),
    TupleVariant(Vec<Model>),
    StructVariant { first: Box<Model>, second: i64 },
    Record { label: String, child: Box<Model> },
}

impl Serialize for Model {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: Serializer,
    {
        match self {
            Self::Null => serializer.serialize_unit(),
            Self::Bool(value) => serializer.serialize_bool(*value),
            Self::Signed(value) => serializer.serialize_i64(*value),
            Self::Unsigned(value) => serializer.serialize_u64(*value),
            Self::Float32(value) => serializer.serialize_f32(*value),
            Self::Float64(value) => serializer.serialize_f64(*value),
            Self::Text(value) => serializer.serialize_str(value),
            Self::Bytes(value) => serializer.serialize_bytes(value),
            Self::Sequence(values) => {
                let mut sequence = serializer.serialize_seq(Some(values.len()))?;
                for value in values {
                    sequence.serialize_element(value)?;
                }
                sequence.end()
            }
            Self::Map(values) => values.serialize(serializer),
            Self::UnitStruct => serializer.serialize_unit_struct("ModelUnit"),
            Self::TupleStruct(first, second) => {
                let mut tuple = serializer.serialize_tuple_struct("ModelTuple", 2)?;
                tuple.serialize_field(first)?;
                tuple.serialize_field(second)?;
                tuple.end()
            }
            Self::Newtype(value) => serializer.serialize_newtype_struct("ModelNewtype", value),
            Self::UnitVariant => serializer.serialize_unit_variant("Model", 0, "Unit"),
            Self::NewtypeVariant(value) => {
                serializer.serialize_newtype_variant("Model", 1, "Newtype", value)
            }
            Self::TupleVariant(values) => {
                let mut variant =
                    serializer.serialize_tuple_variant("Model", 2, "Tuple", values.len())?;
                for value in values {
                    variant.serialize_field(value)?;
                }
                variant.end()
            }
            Self::StructVariant { first, second } => {
                let mut variant = serializer.serialize_struct_variant("Model", 3, "Struct", 2)?;
                variant.serialize_field("first", first)?;
                variant.serialize_field("second", second)?;
                variant.end()
            }
            Self::Record { label, child } => {
                let mut record = serializer.serialize_struct("ModelRecord", 2)?;
                record.serialize_field("label", label)?;
                record.serialize_field("child", child)?;
                record.end()
            }
        }
    }
}

const MODEL_KEYS: [&str; 6] = ["", "alpha", "beta", "é", "line\nfeed", "🙂"];

/**
 * Generate a bounded random serde model with boolean, numeric, string and compound leaves.
 */
fn generate_model(generator: &mut SplitMix64, depth: u8, remaining: &mut usize) -> Model {
    if *remaining == 0 {
        return Model::Null;
    }
    *remaining -= 1;
    if depth == 0 || *remaining == 0 || generator.below(3) == 0 {
        return match generator.below(12) {
            0 => Model::Null,
            1 => Model::Bool(generator.next_u64() & 1 == 0),
            2 => Model::Signed(generator.next_u64() as i64),
            3 => Model::Unsigned(generator.next_u64()),
            4 => Model::Float32(finite_f32(generator)),
            5 => Model::Float64(finite_f64(generator)),
            6 => Model::Text(MODEL_KEYS[generator.below(MODEL_KEYS.len())].to_owned()),
            7 => Model::Bytes(vec![
                generator.next_u64() as u8,
                (generator.next_u64() >> 8) as u8,
            ]),
            8 => Model::Map(BTreeMap::new()),
            9 => Model::Sequence(Vec::new()),
            10 => Model::UnitStruct,
            11 => Model::UnitVariant,
            _ => Model::Null,
        };
    }
    match generator.below(12) {
        0 => Model::Bytes(
            (0..generator.below(5))
                .map(|_| generator.next_u64() as u8)
                .collect(),
        ),
        1 => Model::Sequence(
            (0..generator.below(4))
                .map(|_| generate_model(generator, depth - 1, remaining))
                .collect(),
        ),
        2 | 3 => {
            let entries = generator.below(4);
            let mut values = BTreeMap::new();
            for _ in 0..entries {
                let key = MODEL_KEYS[generator.below(MODEL_KEYS.len())].to_owned();
                values.insert(key, generate_model(generator, depth - 1, remaining));
            }
            Model::Map(values)
        }
        4 => Model::TupleStruct(generator.next_u64() as i32, generator.next_u64() & 1 == 0),
        5 => Model::Newtype(Box::new(generate_model(generator, depth - 1, remaining))),
        6 => Model::NewtypeVariant(Box::new(generate_model(generator, depth - 1, remaining))),
        7 => Model::TupleVariant(
            (0..generator.below(4))
                .map(|_| generate_model(generator, depth - 1, remaining))
                .collect(),
        ),
        8 => Model::StructVariant {
            first: Box::new(generate_model(generator, depth - 1, remaining)),
            second: generator.next_u64() as i64,
        },
        9 | 10 => Model::Record {
            label: MODEL_KEYS[generator.below(MODEL_KEYS.len())].to_owned(),
            child: Box::new(generate_model(generator, depth - 1, remaining)),
        },
        _ => Model::Float64(finite_f64(generator)),
    }
}

/**
 * Produce a finite f32 value while retaining signed zeros and varied exponents.
 */
fn finite_f32(generator: &mut SplitMix64) -> f32 {
    loop {
        let value = f32::from_bits(generator.next_u64() as u32);
        if value.is_finite() {
            return value;
        }
    }
}

/**
 * Produce a finite f64 value while retaining signed zeros and varied exponents.
 */
fn finite_f64(generator: &mut SplitMix64) -> f64 {
    loop {
        let value = f64::from_bits(generator.next_u64());
        if value.is_finite() {
            return value;
        }
    }
}

#[test]
/**
 * Verify deterministic random nested serde models match serde_json recursively.
 */
fn random_nested_structures_enums_and_bytes_match_serde_json() {
    let mut generator = SplitMix64(MODEL_SEED);
    let mut models = vec![
        Model::Bytes(vec![0, 1, 127, 255]),
        Model::Sequence(vec![Model::Null, Model::Bool(true)]),
        Model::Map(BTreeMap::from([("alpha".into(), Model::Signed(-7))])),
        Model::UnitStruct,
        Model::TupleStruct(-1, true),
        Model::Newtype(Box::new(Model::Float32(-0.0))),
        Model::UnitVariant,
        Model::NewtypeVariant(Box::new(Model::Unsigned(u64::MAX))),
        Model::TupleVariant(vec![Model::Signed(i64::MIN), Model::Text("é".into())]),
        Model::StructVariant {
            first: Box::new(Model::Float64(f64::MAX)),
            second: -1,
        },
        Model::Record {
            label: "nested".into(),
            child: Box::new(Model::Null),
        },
    ];
    for case in 0..RANDOM_MODEL_CASES {
        let mut remaining = 1 + (case % 48);
        models.push(generate_model(
            &mut generator,
            1 + (case % 5) as u8,
            &mut remaining,
        ));
    }
    assert_matches_serde_json(models, "random nested serde models");
}
