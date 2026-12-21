// SPDX-License-Identifier: GPL-2.0-or-later
// Private immutable blocks. Preserve IEEE-754 bits, including signed zero.
// Full native-endian wire row: i64 line, 9+9 positions, feed, 3 offsets.
#[path = "preview.rs"]
mod preview;

const FULL: usize = 23;
const XYZ: usize = 11;
const LIMIT: usize = 4096;
pub struct Block {
    words: Vec<u64>,
    stride: usize,
    low: i64,
    high: i64,
}

fn encode(rows: &[[u64; FULL]]) -> Option<Block> {
    if rows.is_empty() || rows.len() > LIMIT { return None; }
    let compact = rows.iter().all(|r| r[4..10].iter().chain(&r[13..19]).all(|&v| v == 0));
    let stride = if compact { XYZ } else { FULL };
    let mut words = Vec::new();
    words.try_reserve_exact(rows.len() * stride).ok()?;
    let mut low = i64::MAX;
    let mut high = i64::MIN;
    for r in rows {
        low = low.min(r[0] as i64);
        high = high.max(r[0] as i64);
        if compact {
            words.extend_from_slice(&r[..4]);
            words.extend_from_slice(&r[10..13]);
            words.extend_from_slice(&r[19..]);
        } else {
            words.extend_from_slice(r);
        }
    }
    Some(Block { words, stride, low, high })
}

// All pointers are private to pv_store.py. Input lives only for this call.
#[no_mangle]
pub unsafe extern "C" fn pv_restore_block(data: *const u8, bytes: usize, width: usize) -> *mut Block {
    if data.is_null() || ![XYZ * 8, FULL * 8].contains(&width)
        || bytes == 0 || bytes % width != 0 || bytes / width > LIMIT {
        return std::ptr::null_mut();
    }
    let stride = width / 8;
    let mut words = vec![0u64; bytes / 8];
    std::ptr::copy_nonoverlapping(data, words.as_mut_ptr().cast::<u8>(), bytes);
    let mut low = i64::MAX;
    let mut high = i64::MIN;
    for row in words.chunks_exact(stride) {
        low = low.min(row[0] as i64);
        high = high.max(row[0] as i64);
    }
    Box::into_raw(Box::new(Block { words, stride, low, high }))
}

#[no_mangle]
pub unsafe extern "C" fn pv_block_new(p: *const [u64; FULL], n: usize) -> *mut Block {
    if p.is_null() || n == 0 || n > LIMIT { return std::ptr::null_mut(); }
    match encode(std::slice::from_raw_parts(p,n)) {
        Some(b) => Box::into_raw(Box::new(b)),
        None => std::ptr::null_mut(),
    }
}

#[no_mangle]
pub unsafe extern "C" fn pv_block_stride(p:*const Block)->usize { (*p).stride * 8 }

#[no_mangle]
pub unsafe extern "C" fn pv_block_data(p:*const Block)->*const u64 { (*p).words.as_ptr() }

#[no_mangle]
pub unsafe extern "C" fn pv_block_find(p:*const Block, line:i64, out:*mut u32, capacity:usize)->usize {
    let b=&*p;
    if line < b.low || line > b.high || out.is_null() { return 0; }
    let mut count=0;
    for (i,row) in b.words.chunks_exact(b.stride).enumerate() {
        if row[0] as i64 == line && count < capacity {
            out.add(count).write(i as u32);
            count+=1;
        }
    }
    count
}

#[no_mangle]
pub unsafe extern "C" fn pv_block_free(p:*mut Block) {
    if !p.is_null() { drop(Box::from_raw(p)); }
}

#[test]
fn record_layout() {
    let mut row=[0u64;FULL];
    row[0]=(-1i64) as u64;
    for i in [1,2,3,10,11,12,19,20,21,22] { row[i]=i as u64; }
    let b=encode(&[row]).unwrap();
    assert_eq!(b.words,vec![u64::MAX,1,2,3,10,11,12,19,20,21,22]);
    let mut idx=[99u32;1];
    unsafe { assert_eq!(pv_block_find(&b,-1,idx.as_mut_ptr(),1),1); }
    assert_eq!(idx[0],0);
    row[18]=(-0.0f64).to_bits();
    assert_eq!(encode(&[row]).unwrap().words.as_slice(),&row[..]);
    assert!(encode(&[]).is_none());
}
