//! Symbolic channel declarations and typed indices for a fixed process layout.

use crate::{Channels, DriveFault, ProcessInputs, ProcessLayout, ProcessOutputs, Sample};
use std::collections::HashMap;
use std::marker::PhantomData;
use std::sync::atomic::{AtomicU64, Ordering};

static NEXT_LAYOUT: AtomicU64 = AtomicU64::new(1);

/// Identity of one independently built channel layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct LayoutId(u64);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Numeric,
    Integer,
    Digital,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Direction {
    Input,
    Output,
}

#[derive(Clone, Copy, Debug)]
struct Entry {
    kind: Kind,
    direction: Direction,
    index: usize,
}

mod sealed {
    use super::*;

    pub trait Sealed: Copy {
        const KIND: Kind;
        fn input(image: &ProcessInputs, index: usize) -> Result<Sample<Self>, DriveFault>;
        fn set_input(
            image: &mut ProcessInputs,
            index: usize,
            value: Sample<Self>,
        ) -> Result<(), DriveFault>;
        fn output(image: &ProcessOutputs, index: usize) -> Result<Self, DriveFault>;
        fn set_output(
            image: &mut ProcessOutputs,
            index: usize,
            value: Self,
        ) -> Result<(), DriveFault>;
    }
}

/// A supported process channel value: f64, i64, or bool.
pub trait ChannelValue: sealed::Sealed + Copy {}

macro_rules! channel_value {
    ($value:ty, $kind:ident, $read:ident, $set:ident) => {
        impl sealed::Sealed for $value {
            const KIND: Kind = Kind::$kind;
            /** Read a sample from the corresponding typed input buffer. */
            fn input(image: &ProcessInputs, index: usize) -> Result<Sample<Self>, DriveFault> {
                image.$read(index)
            }
            /** Write a sample to the corresponding typed input buffer. */
            fn set_input(
                image: &mut ProcessInputs,
                index: usize,
                value: Sample<Self>,
            ) -> Result<(), DriveFault> {
                image.$set(index, value)
            }
            /** Read the corresponding typed output buffer. */
            fn output(image: &ProcessOutputs, index: usize) -> Result<Self, DriveFault> {
                image.$read(index)
            }
            /** Write the corresponding typed output buffer. */
            fn set_output(
                image: &mut ProcessOutputs,
                index: usize,
                value: Self,
            ) -> Result<(), DriveFault> {
                image.$set(index, value)
            }
        }
        impl ChannelValue for $value {}
    };
}

channel_value!(f64, Numeric, numeric, set_numeric);
channel_value!(i64, Integer, integer, set_integer);
channel_value!(bool, Digital, digital, set_digital);

/// Typed index into the inputs of a particular layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Input<T: ChannelValue> {
    layout: LayoutId,
    index: usize,
    value: PhantomData<T>,
}

/// Typed index into the outputs of a particular layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Output<T: ChannelValue> {
    layout: LayoutId,
    index: usize,
    value: PhantomData<T>,
}

impl<T: ChannelValue> Input<T> {
    /** Return the index in the type-specific input buffer. */
    pub fn index(self) -> usize {
        self.index
    }

    /** Return the layout that owns this handle. */
    pub fn layout_id(self) -> LayoutId {
        self.layout
    }

    /** Read this slot after validating layout ownership during setup. */
    pub fn get(self, image: &ProcessInputs) -> Result<Sample<T>, DriveFault> {
        T::input(image, self.index)
    }

    /** Write this slot after validating layout ownership during setup. */
    pub fn set(self, image: &mut ProcessInputs, value: Sample<T>) -> Result<(), DriveFault> {
        T::set_input(image, self.index, value)
    }
}

impl<T: ChannelValue> Output<T> {
    /** Return the index in the type-specific output buffer. */
    pub fn index(self) -> usize {
        self.index
    }

    /** Return the layout that owns this handle. */
    pub fn layout_id(self) -> LayoutId {
        self.layout
    }

    /** Read this slot after validating layout ownership during setup. */
    pub fn get(self, image: &ProcessOutputs) -> Result<T, DriveFault> {
        T::output(image, self.index)
    }

    /** Write this slot after validating layout ownership during setup. */
    pub fn set(self, image: &mut ProcessOutputs, value: T) -> Result<(), DriveFault> {
        T::set_output(image, self.index, value)
    }
}

/// Immutable symbolic layout. Clones retain the same identity.
#[derive(Clone, Debug)]
pub struct ChannelLayout {
    id: LayoutId,
    layout: ProcessLayout,
    names: HashMap<String, Entry>,
}

/// Collect channel declarations before allocating process images.
#[derive(Debug)]
pub struct LayoutBuilder {
    channels: ChannelLayout,
}

impl ProcessLayout {
    /** Start a new symbolic layout with its own identity. */
    pub fn builder() -> LayoutBuilder {
        let id = NEXT_LAYOUT
            .try_update(Ordering::Relaxed, Ordering::Relaxed, |id| id.checked_add(1))
            .expect("layout identity space exhausted");
        LayoutBuilder {
            channels: ChannelLayout {
                id: LayoutId(id),
                layout: Self::default(),
                names: HashMap::new(),
            },
        }
    }
}

impl LayoutBuilder {
    /** Declare a uniquely named input. */
    pub fn input<T: ChannelValue>(&mut self, name: &str) -> Result<Input<T>, DriveFault> {
        let index = self.declare::<T>(name, Direction::Input)?;
        Ok(Input {
            layout: self.channels.id,
            index,
            value: PhantomData,
        })
    }

    /** Declare a uniquely named output. */
    pub fn output<T: ChannelValue>(&mut self, name: &str) -> Result<Output<T>, DriveFault> {
        let index = self.declare::<T>(name, Direction::Output)?;
        Ok(Output {
            layout: self.channels.id,
            index,
            value: PhantomData,
        })
    }

    /** Assign the next index in the requested direction and type. */
    fn declare<T: ChannelValue>(
        &mut self,
        name: &str,
        direction: Direction,
    ) -> Result<usize, DriveFault> {
        if name.is_empty() || self.channels.names.contains_key(name) {
            return Err(DriveFault::Configuration);
        }
        let counts = match direction {
            Direction::Input => &mut self.channels.layout.inputs,
            Direction::Output => &mut self.channels.layout.outputs,
        };
        let mut next = *counts;
        let count = match T::KIND {
            Kind::Numeric => &mut next.numeric,
            Kind::Integer => &mut next.integer,
            Kind::Digital => &mut next.digital,
        };
        let index = *count;
        *count = count.checked_add(1).ok_or(DriveFault::Configuration)?;
        next.validate()?;
        *counts = next;
        self.channels.names.insert(
            name.to_owned(),
            Entry {
                kind: T::KIND,
                direction,
                index,
            },
        );
        Ok(index)
    }

    /** Finish the layout after validating its raw dimensions. */
    pub fn build(self) -> Result<ChannelLayout, DriveFault> {
        self.channels.layout.validate()?;
        Ok(self.channels)
    }
}

impl ChannelLayout {
    /** Return the raw process image dimensions. */
    pub fn layout(&self) -> ProcessLayout {
        self.layout
    }

    /** Return the identity shared by this layout and its clones. */
    pub fn id(&self) -> LayoutId {
        self.id
    }

    /** Check that an input belongs to this layout and has the declared type. */
    pub fn contains_input<T: ChannelValue>(&self, handle: Input<T>) -> bool {
        handle.layout == self.id && handle.index < Self::count(self.layout.inputs, T::KIND)
    }

    /** Check that an output belongs to this layout and has the declared type. */
    pub fn contains_output<T: ChannelValue>(&self, handle: Output<T>) -> bool {
        handle.layout == self.id && handle.index < Self::count(self.layout.outputs, T::KIND)
    }

    /** Resolve an input by name and reject mismatched direction or type. */
    pub fn input<T: ChannelValue>(&self, name: &str) -> Result<Input<T>, DriveFault> {
        let index = self.resolve::<T>(name, Direction::Input)?;
        Ok(Input {
            layout: self.id,
            index,
            value: PhantomData,
        })
    }

    /** Resolve an output by name and reject mismatched direction or type. */
    pub fn output<T: ChannelValue>(&self, name: &str) -> Result<Output<T>, DriveFault> {
        let index = self.resolve::<T>(name, Direction::Output)?;
        Ok(Output {
            layout: self.id,
            index,
            value: PhantomData,
        })
    }

    /** Resolve a declaration with the expected type and direction. */
    fn resolve<T: ChannelValue>(
        &self,
        name: &str,
        direction: Direction,
    ) -> Result<usize, DriveFault> {
        self.names
            .get(name)
            .filter(|entry| entry.kind == T::KIND && entry.direction == direction)
            .map(|entry| entry.index)
            .ok_or(DriveFault::Configuration)
    }

    /** Read the size of one type-specific index space. */
    fn count(channels: Channels, kind: Kind) -> usize {
        match kind {
            Kind::Numeric => channels.numeric,
            Kind::Integer => channels.integer,
            Kind::Digital => channels.digital,
        }
    }
}
