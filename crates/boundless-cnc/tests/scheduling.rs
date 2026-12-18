//! Verify backend lifecycle and the exchange boundary through the public controller API.

#[path = "scheduling/lifecycle.rs"]
mod lifecycle;
#[path = "scheduling/prepared_exchange.rs"]
mod prepared_exchange;
#[path = "scheduling/recording_bus.rs"]
mod recording_bus;
