//! 3D compute kernel of the T3 Build studio: room around the model, grips of the hand, picking, free fall and stress.
//!
//! The same source gives `assets/studio/t3_kernel.wasm` for the page and a library that Python calls with ctypes.
//! Plain C functions over plain memory: arrays are passed as pointers that stay the property of the caller and have to
//! live as long as the kernel uses them, single numbers go through the block `io()`. One thread only.
#![no_std]
#![allow(static_mut_refs, clippy::too_many_arguments, clippy::needless_range_loop, clippy::missing_safety_doc, clippy::type_complexity)]
extern crate alloc;
#[cfg(not(target_arch = "wasm32"))]
extern crate std;

pub mod bvh;
pub mod fea;
pub mod grip;
pub mod hand;
pub mod math;
#[cfg(target_arch = "wasm32")]
mod mem;
#[cfg(not(target_arch = "wasm32"))]
pub mod native;
pub mod plan;
pub mod rig;
pub mod scene;
pub mod sim;
pub mod space;

/// Arguments and results that are no arrays.
pub static mut IO: [f64; 256] = [0.0; 256];
#[no_mangle]
pub extern "C" fn io() -> *mut f64 {
    core::ptr::addr_of_mut!(IO) as *mut f64
}
pub(crate) unsafe fn io3(k: usize) -> math::V3 {
    [IO[k], IO[k + 1], IO[k + 2]]
}
pub(crate) unsafe fn view<T>(p: *const T, n: usize) -> &'static [T] {
    if n == 0 { &[] } else { core::slice::from_raw_parts(p, n) }
}
pub(crate) unsafe fn view_mut<T>(p: *mut T, n: usize) -> &'static mut [T] {
    if n == 0 { &mut [] } else { core::slice::from_raw_parts_mut(p, n) }
}
