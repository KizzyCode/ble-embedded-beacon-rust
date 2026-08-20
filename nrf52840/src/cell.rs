//! A mutex cell

use core::cell::RefCell;
use cortex_m::interrupt::Mutex;

/// A small mutex cell
pub struct MutexCell<T> {
    slot: Mutex<RefCell<T>>,
}
impl<T> MutexCell<T> {
    /// Creates a new mutex cell
    pub const fn new(value: T) -> Self {
        Self { slot: Mutex::new(RefCell::new(value)) }
    }

    /// Sets the value
    pub fn set(&self, value: T) {
        self.update(|slot| *slot = value);
    }

    /// Gets a copy of the value
    pub fn get(&self) -> T
    where
        T: Copy,
    {
        self.update(|slot| *slot)
    }

    /// Updates the cell within the given short-lived scope
    ///
    /// # Important
    /// As this function pauses all interrupts, it is **crucial** that the scope returns as quickly as possible
    pub fn update<Scope, Result>(&self, short_lived_scope: Scope) -> Result
    where
        Scope: FnOnce(&mut T) -> Result,
    {
        cortex_m::interrupt::free(|cs| {
            let slot = self.slot.borrow(cs);
            let mut value = slot.borrow_mut();
            short_lived_scope(&mut value)
        })
    }

    /// Gets the raw pointer address of the underlying contained value
    #[cfg(target_pointer_width = "32")]
    pub fn raw_addr(&'static self) -> u32 {
        cortex_m::interrupt::free(|cs| {
            let cell = self.slot.borrow(cs);
            cell.as_ptr() as u32
        })
    }
}
