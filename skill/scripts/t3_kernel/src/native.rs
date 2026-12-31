//! What the browser build takes from WebAssembly and from the page, for a build on the machine itself (tests, Python, CLI).
use std::alloc::{alloc, dealloc, Layout};

#[inline(always)] pub fn sqrt(x: f64) -> f64 { x.sqrt() }
#[inline(always)] pub fn sqrtf(x: f32) -> f32 { x.sqrt() }
#[inline(always)] pub fn floor(x: f64) -> f64 { x.floor() }
#[inline(always)] pub fn ceil(x: f64) -> f64 { x.ceil() }
pub fn sin(x: f64) -> f64 { x.sin() }
pub fn cos(x: f64) -> f64 { x.cos() }
pub fn acos(x: f64) -> f64 { x.acos() }
pub fn cbrt(x: f64) -> f64 { x.cbrt() }
pub fn exp(x: f64) -> f64 { x.exp() }

// Four lanes that the compiler turns into NEON or SSE.
#[allow(non_camel_case_types)]
#[derive(Clone, Copy)]
#[repr(C, align(16))]
pub struct v128([f32; 4]);
#[inline(always)] pub fn f32x4(a: f32, b: f32, c: f32, d: f32) -> v128 { v128([a, b, c, d]) }
#[inline(always)] pub fn f32x4_splat(x: f32) -> v128 { v128([x; 4]) }
#[inline(always)] fn each(a: v128, b: v128, f: impl Fn(f32, f32) -> f32) -> v128 { v128(core::array::from_fn(|k| f(a.0[k], b.0[k]))) }
#[inline(always)] pub fn f32x4_mul(a: v128, b: v128) -> v128 { each(a, b, |x, y| x * y) }
#[inline(always)] pub fn f32x4_add(a: v128, b: v128) -> v128 { each(a, b, |x, y| x + y) }
#[inline(always)] pub fn f32x4_pmax(a: v128, b: v128) -> v128 { each(a, b, |x, y| if x < y { y } else { x }) }
#[inline(always)] pub fn f32x4_extract_lane<const K: usize>(a: v128) -> f32 { a.0[K] }
/// # Safety
/// `p` has room for 16 bytes; it need not be aligned.
#[inline(always)] pub unsafe fn v128_store(p: *mut v128, a: v128) { p.write_unaligned(a) }

/// # Safety
/// Give it back with `release` and the same size.
#[no_mangle]
pub unsafe extern "C" fn reserve(bytes: usize) -> *mut u8 { alloc(Layout::from_size_align_unchecked(bytes, 16)) }
/// # Safety
/// `p` came from `reserve(bytes)`.
#[no_mangle]
pub unsafe extern "C" fn release(p: *mut u8, bytes: usize) { dealloc(p, Layout::from_size_align_unchecked(bytes, 16)) }
