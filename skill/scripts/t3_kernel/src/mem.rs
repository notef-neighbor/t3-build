//! First-fit allocator with coalescing. The kernel holds a few dozen blocks, so a list is enough.
use alloc::alloc::{alloc, dealloc, GlobalAlloc, Layout};

struct Node { size: usize, next: *mut Node }
struct Heap;
static mut FREE: *mut Node = core::ptr::null_mut();
static mut TOP: usize = 0;

extern "C" { static __heap_base: u8; }

unsafe impl GlobalAlloc for Heap {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        let size = (l.size().max(1) + 15) & !15;
        let mut link = core::ptr::addr_of_mut!(FREE);
        while !(*link).is_null() {
            let n = *link;
            if (*n).size >= size {
                if (*n).size > size {
                    let rest = (n as usize + size) as *mut Node;
                    *rest = Node { size: (*n).size - size, next: (*n).next };
                    *link = rest;
                } else { *link = (*n).next; }
                return n as *mut u8;
            }
            link = core::ptr::addr_of_mut!((*n).next);
        }
        if TOP == 0 { TOP = (core::ptr::addr_of!(__heap_base) as usize + 15) & !15; }
        let at = TOP;
        TOP += size;
        let have = core::arch::wasm32::memory_size(0) << 16;
        if TOP > have && core::arch::wasm32::memory_grow(0, (TOP - have + 0xffff) >> 16) == usize::MAX { return core::ptr::null_mut(); }
        at as *mut u8
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        let size = (l.size().max(1) + 15) & !15;
        let n = p as *mut Node;
        let (mut prev, mut next) = (core::ptr::null_mut::<Node>(), FREE);
        while !next.is_null() && (next as usize) < p as usize { prev = next; next = (*next).next; }
        *n = Node { size, next };
        if !next.is_null() && p as usize + size == next as usize { (*n).size += (*next).size; (*n).next = (*next).next; }
        if prev.is_null() { FREE = n; }
        else if prev as usize + (*prev).size == p as usize { (*prev).size += (*n).size; (*prev).next = (*n).next; }
        else { (*prev).next = n; }
    }
}
#[global_allocator]
static HEAP: Heap = Heap;
#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! { core::arch::wasm32::unreachable() }

#[no_mangle]
pub unsafe extern "C" fn reserve(bytes: usize) -> *mut u8 { alloc(Layout::from_size_align_unchecked(bytes, 16)) }
#[no_mangle]
pub unsafe extern "C" fn release(p: *mut u8, bytes: usize) { dealloc(p, Layout::from_size_align_unchecked(bytes, 16)) }
