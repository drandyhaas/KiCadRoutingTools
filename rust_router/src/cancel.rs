//! Cancelling a search whose answer will never be read.
//!
//! The parallel rescue ladder (py_router/net_rescue.py, KRT_RESCUE_WORKERS)
//! searches rungs ahead of the one being read. When a rung is accepted, the
//! searches still running for later rungs are abandoned; without a stop they
//! run to their iteration cap, competing with the main thread for cores and
//! memory bandwidth and holding up process exit. A worker thread installs a
//! CancelToken before its search (set_search_cancel); GridSearch::step polls
//! it every CANCEL_POLL iterations and ends the search when it is set.
//! Searches on a thread with no token installed never stop early, so every
//! answer that is read is the same as without tokens.

use pyo3::prelude::*;
use std::cell::RefCell;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

/// Iterations between polls of the thread's token (power of two).
pub(crate) const CANCEL_POLL: u32 = 1024;

thread_local! {
    static CURRENT: RefCell<Option<Arc<AtomicBool>>> = const { RefCell::new(None) };
}

/// A flag a search on another thread polls; cancel() stops it.
#[pyclass]
pub struct CancelToken {
    flag: Arc<AtomicBool>,
}

#[pymethods]
impl CancelToken {
    #[new]
    fn new() -> Self {
        Self { flag: Arc::new(AtomicBool::new(false)) }
    }

    fn cancel(&self) {
        self.flag.store(true, Ordering::Relaxed);
    }

    fn cancelled(&self) -> bool {
        self.flag.load(Ordering::Relaxed)
    }
}

/// Install `token` for the searches this thread runs next (None removes it).
#[pyfunction]
#[pyo3(signature = (token=None))]
pub fn set_search_cancel(token: Option<PyRef<'_, CancelToken>>) {
    let flag = token.map(|t| t.flag.clone());
    CURRENT.with(|c| *c.borrow_mut() = flag);
}

/// True iff this thread's installed token has been cancelled.
#[inline]
pub(crate) fn search_cancelled() -> bool {
    CURRENT.with(|c| c.borrow().as_ref().is_some_and(|f| f.load(Ordering::Relaxed)))
}
