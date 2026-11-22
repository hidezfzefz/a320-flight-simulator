//! Deterministic, timestamped event bus.
//!
//! Events are delivered in **emission order** (`seq`), and every subscriber is
//! called in **subscription order** for each event. Both orders are explicit
//! and independent of hash-map iteration or thread scheduling. Timestamps are
//! supplied by the engine (never read from a wall clock) and are carried as
//! metadata on each event; they do not affect delivery order.
//!
//! Typical use in the fixed-step loop:
//!
//! ```
//! use sim_core::events::{EngineControl, EventBus};
//!
//! let mut bus: EventBus<EngineControl> = EventBus::new();
//! bus.set_time_s(1.0 / 120.0);
//! bus.emit(EngineControl::Fuel { engine: 0, on: true });
//! let events = bus.drain();
//! assert_eq!(events.len(), 1);
//! assert_eq!(events[0].seq, 0);
//! ```

use sim_types::SimError;
use std::collections::VecDeque;

/// Stable handle returned by [`EventBus::subscribe`].
pub type SubscriberId = u64;

/// A timestamped event with a deterministic sequence number.
#[derive(Clone, Debug, PartialEq)]
pub struct Event<T> {
    /// Monotonic emission counter, starting at 0 for each bus.
    pub seq: u64,
    /// Simulation time at emission, in seconds (supplied by the engine).
    pub timestamp_s: f64,
    /// Application payload.
    pub payload: T,
}

struct Subscriber<T> {
    id: SubscriberId,
    active: bool,
    callback: Box<dyn FnMut(&Event<T>)>,
}

/// Ordered fan-out bus with an explicit time source.
///
/// No `Clone` bound on `T` is required: [`Self::drain`] passes each event to
/// subscribers by reference and then returns the events by value.
pub struct EventBus<T> {
    subscribers: Vec<Subscriber<T>>,
    queue: VecDeque<Event<T>>,
    next_seq: u64,
    next_subscriber_id: u64,
    now_s: f64,
}

impl<T> Default for EventBus<T> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T> EventBus<T> {
    /// Create an empty bus with simulation time 0.
    pub fn new() -> Self {
        Self {
            subscribers: Vec::new(),
            queue: VecDeque::new(),
            next_seq: 0,
            next_subscriber_id: 0,
            now_s: 0.0,
        }
    }

    /// Set the current simulation time used by [`Self::emit`].
    pub fn set_time_s(&mut self, now_s: f64) {
        self.now_s = now_s;
    }

    /// Current simulation time used by [`Self::emit`].
    pub fn time_s(&self) -> f64 {
        self.now_s
    }

    /// Register a callback. Callbacks run in registration order during
    /// [`Self::drain`].
    pub fn subscribe<F>(&mut self, callback: F) -> SubscriberId
    where
        F: FnMut(&Event<T>) + 'static,
    {
        let id = self.next_subscriber_id;
        self.next_subscriber_id += 1;
        self.subscribers.push(Subscriber {
            id,
            active: true,
            callback: Box::new(callback),
        });
        id
    }

    /// Deactivate a subscription. Returns `true` if a live subscription was
    /// found. Ordering of the remaining subscribers is unchanged.
    pub fn unsubscribe(&mut self, id: SubscriberId) -> bool {
        match self.subscribers.iter_mut().find(|s| s.id == id && s.active) {
            Some(s) => {
                s.active = false;
                true
            }
            None => false,
        }
    }

    /// Number of registered (including deactivated) subscriptions.
    pub fn subscriber_count(&self) -> usize {
        self.subscribers.len()
    }

    /// Queue an event at the current simulation time. Returns its `seq`.
    pub fn emit(&mut self, payload: T) -> u64 {
        self.emit_at(self.now_s, payload)
    }

    /// Queue an event with an explicit timestamp. Returns its `seq`.
    ///
    /// The sequence number still comes from a monotonic counter, so delivery
    /// order is emission order even if timestamps go backwards. No `Clone`
    /// bound on `T` is needed: the payload is moved into the queue and only
    /// the sequence number is returned.
    pub fn emit_at(&mut self, timestamp_s: f64, payload: T) -> u64 {
        let seq = self.next_seq;
        self.next_seq += 1;
        self.queue.push_back(Event {
            seq,
            timestamp_s,
            payload,
        });
        seq
    }

    /// Number of events currently queued.
    pub fn pending(&self) -> usize {
        self.queue.len()
    }

    /// Whether there are no queued events.
    pub fn is_empty(&self) -> bool {
        self.queue.is_empty()
    }

    /// Remove and deliver all queued events.
    ///
    /// For each event in FIFO (`seq`) order, every active subscriber is invoked
    /// in subscription order. The delivered events are returned in the same
    /// order, which makes them convenient to feed into a replay log.
    ///
    /// Note: a callback cannot unsubscribe other callbacks during `drain`
    /// because the bus is mutably borrowed; queue such changes and apply them
    /// after the call.
    pub fn drain(&mut self) -> Vec<Event<T>> {
        let events: Vec<Event<T>> = self.queue.drain(..).collect();
        for event in &events {
            for subscriber in &mut self.subscribers {
                if subscriber.active {
                    (subscriber.callback)(event);
                }
            }
        }
        events
    }

    /// Discard all queued events without delivering them.
    pub fn clear(&mut self) {
        self.queue.clear();
    }

    /// Reset the sequence counter and clear the queue. Subscriptions, the time
    /// source and the subscriber-id counter are preserved.
    pub fn reset_sequence(&mut self) {
        self.next_seq = 0;
        self.queue.clear();
    }
}

/// A fuel / starter / igniter command for engine index 0 or 1.
///
/// These are the discrete engine-control events consumed by
/// [`crate::physics::PhysicsDriver`]. Each variant toggles one control;
/// [`Self::All`] sets all three at once (useful when restoring a saved flight).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum EngineControl {
    /// Fuel valve for `engine`.
    Fuel { engine: usize, on: bool },
    /// Starter for `engine`.
    Starter { engine: usize, on: bool },
    /// Igniter for `engine`.
    Igniter { engine: usize, on: bool },
    /// Set all three controls for `engine` in one event.
    All {
        engine: usize,
        fuel_on: bool,
        starter: bool,
        igniter: bool,
    },
}

impl EngineControl {
    /// Engine index carried by this event (0 or 1; validate with
    /// [`Self::validate`] before passing it to the FFI).
    pub fn engine(&self) -> usize {
        match *self {
            EngineControl::Fuel { engine, .. }
            | EngineControl::Starter { engine, .. }
            | EngineControl::Igniter { engine, .. }
            | EngineControl::All { engine, .. } => engine,
        }
    }

    /// Validate the engine index.
    pub fn validate(&self) -> Result<(), SimError> {
        if self.engine() <= 1 {
            Ok(())
        } else {
            Err(SimError::InvalidConfiguration(format!(
                "engine index must be 0 or 1, got {}",
                self.engine()
            )))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::RefCell;
    use std::rc::Rc;

    #[test]
    fn events_are_delivered_in_emission_order_to_subscribers_in_subscription_order() {
        let mut bus: EventBus<u32> = EventBus::new();
        let log: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));

        let l1 = log.clone();
        let id1 = bus.subscribe(move |e| {
            l1.borrow_mut().push(format!("a:{}:{}", e.seq, e.payload));
        });
        let l2 = log.clone();
        let id2 = bus.subscribe(move |e| {
            l2.borrow_mut().push(format!("b:{}:{}", e.seq, e.payload));
        });

        bus.set_time_s(0.25);
        bus.emit(10);
        bus.set_time_s(0.5);
        bus.emit_at(99.0, 20); // timestamp does not affect order
        bus.emit(30);

        assert_eq!(bus.pending(), 3);
        let delivered = bus.drain();
        assert_eq!(delivered.iter().map(|e| e.seq).collect::<Vec<_>>(), [0, 1, 2]);
        assert_eq!(
            delivered.iter().map(|e| e.payload).collect::<Vec<_>>(),
            [10, 20, 30]
        );
        assert_eq!(delivered[1].timestamp_s, 99.0);
        assert!(bus.is_empty());
        assert_eq!(
            log.borrow().as_slice(),
            [
                "a:0:10", "b:0:10", "a:1:20", "b:1:20", "a:2:30", "b:2:30"
            ]
        );

        assert!(bus.unsubscribe(id1));
        assert!(!bus.unsubscribe(id1));
        bus.emit(40);
        bus.drain();
        assert_eq!(log.borrow().last().unwrap(), "b:3:40");
        assert!(bus.unsubscribe(id2));
    }

    #[test]
    fn engine_control_validation() {
        assert!(EngineControl::Fuel { engine: 0, on: true }.validate().is_ok());
        assert!(EngineControl::Starter { engine: 1, on: false }.validate().is_ok());
        assert!(EngineControl::Igniter { engine: 2, on: true }.validate().is_err());
        assert_eq!(
            EngineControl::All {
                engine: 1,
                fuel_on: true,
                starter: true,
                igniter: false
            }
            .engine(),
            1
        );
    }

    #[test]
    fn clear_and_reset_sequence() {
        let mut bus: EventBus<i32> = EventBus::new();
        bus.emit(1);
        bus.clear();
        assert_eq!(bus.pending(), 0);
        bus.emit(2);
        assert_eq!(bus.drain()[0].seq, 1);
        bus.reset_sequence();
        bus.emit(3);
        assert_eq!(bus.drain()[0].seq, 0);
    }
}
