//! Typed process images allocated during configuration.
use crate::DriveFault;

/// Counts in type-specific index spaces for one direction.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Channels {
    pub numeric: usize,
    pub integer: usize,
    pub digital: usize,
}
impl Channels {
    /** Reject arithmetic overflow and excessive per-direction allocations. */
    pub fn validate(self) -> Result<(), DriveFault> {
        self.numeric
            .checked_add(self.integer)
            .and_then(|n| n.checked_add(self.digital))
            .filter(|&n| n <= 1 << 20)
            .map(|_| ())
            .ok_or(DriveFault::Configuration)
    }
}

/// Fixed for the duration of a connection.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ProcessLayout {
    pub inputs: Channels,
    pub outputs: Channels,
}

impl ProcessLayout {
    /** Validate both directions before allocation. */
    pub fn validate(self) -> Result<(), DriveFault> {
        self.inputs.validate()?;
        self.outputs.validate()
    }
}

/// Only Value is usable for current control.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Sample<T> {
    #[default]
    Missing,
    Invalid,
    Stale,
    Value(T),
}
impl<T> Sample<T> {
    /** Preserve freshness when forwarding a tagged observation. */
    pub fn tagged(source: u64, current: u64, value: T) -> Self {
        if source == current {
            Self::Value(value)
        } else {
            Self::Stale
        }
    }
    /** Discard unusable samples without manufacturing a default. */
    pub fn value(self) -> Option<T> {
        if let Self::Value(value) = self {
            Some(value)
        } else {
            None
        }
    }
}

/** Reserve once, translating allocation failures into setup errors. */
fn slots<T: Default + Clone>(len: usize) -> Result<Vec<T>, DriveFault> {
    let mut buffer = Vec::new();
    buffer
        .try_reserve_exact(len)
        .map_err(|_| DriveFault::Configuration)?;
    buffer.resize(len, T::default());
    Ok(buffer)
}

macro_rules! image {
    ($name:ident, $float:ty, $int:ty, $bit:ty, $($extra:ident:$ty:ty),*) => {
        #[derive(Clone, Debug, Default, PartialEq)]
        pub struct $name {
            numeric: Vec<$float>,
            integer: Vec<$int>,
            digital: Vec<$bit>,
            $($extra:$ty,)*
        }
        impl $name{
            /** Allocate the typed buffers outside cyclic evaluation. */
            pub fn new(channels:Channels)->Result<Self,DriveFault>{
                channels.validate()?;
                Ok(Self{numeric:slots(channels.numeric)?,integer:slots(channels.integer)?,digital:slots(channels.digital)?,$($extra:Default::default(),)*})
            }
            /** Return the immutable shape of this image. */
            pub fn channels(&self)->Channels{
                Channels{numeric:self.numeric.len(),integer:self.integer.len(),digital:self.digital.len()}
            }
            /** Read one floating-point channel. */
            pub fn numeric(&self,index:usize)->Result<$float,DriveFault>{self.numeric.get(index).copied().ok_or(DriveFault::Batch)}
            /** Read one signed integer channel. */
            pub fn integer(&self,index:usize)->Result<$int,DriveFault>{self.integer.get(index).copied().ok_or(DriveFault::Batch)}
            /** Read one boolean channel. */
            pub fn digital(&self,index:usize)->Result<$bit,DriveFault>{self.digital.get(index).copied().ok_or(DriveFault::Batch)}
            /** Replace one signed integer channel. */
            pub fn set_integer(&mut self,index:usize,value:$int)->Result<(),DriveFault>{*self.integer.get_mut(index).ok_or(DriveFault::Batch)?=value;Ok(())}
            /** Replace one boolean channel. */
            pub fn set_digital(&mut self,index:usize,value:$bit)->Result<(),DriveFault>{*self.digital.get_mut(index).ok_or(DriveFault::Batch)?=value;Ok(())}
        }
    }
}
image!(ProcessInputs,Sample<f64>,Sample<i64>,Sample<bool>,exchange:u64);
image!(ProcessOutputs, f64, i64, bool,);

impl ProcessInputs {
    /** Invalidate every slot before an adapter starts writing this exchange. */
    pub fn begin(&mut self, exchange: u64) {
        self.exchange = exchange;
        self.numeric.fill(Sample::Missing);
        self.integer.fill(Sample::Missing);
        self.digital.fill(Sample::Missing);
    }
    /** Identify the exchange in progress. */
    pub fn exchange(&self) -> u64 {
        self.exchange
    }
    /** Nonfinite sensor readings are invalid even with a current tag. */
    pub fn set_numeric(&mut self, index: usize, value: Sample<f64>) -> Result<(), DriveFault> {
        *self.numeric.get_mut(index).ok_or(DriveFault::Batch)? = match value {
            Sample::Value(x) if !x.is_finite() => Sample::Invalid,
            other => other,
        };
        Ok(())
    }
}
impl ProcessOutputs {
    /** Reject nonfinite commands before changing the retained reference. */
    pub fn set_numeric(&mut self, index: usize, value: f64) -> Result<(), DriveFault> {
        if !value.is_finite() {
            return Err(DriveFault::Batch);
        }
        *self.numeric.get_mut(index).ok_or(DriveFault::Batch)? = value;
        Ok(())
    }
}
