// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Pure-Rust TCP/loopback Distributed-Memory Parallelism (DMP) transport.
//!
//! No system MPI SDK or `mpi` feature flag required — works identically on
//! Windows MSVC and Linux workstations/LANs. Each frame carries:
//! `[tag: u32 LE][src_rank: u32 LE][len: u32 LE][sha256: 32 B][payload: len B]`.
//! Corrupted frames, truncated streams, and peer timeouts fail loudly.

use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use std::time::Duration;

use blackbird_core::scene::sha256_hex;

use crate::comm::ClusterError;

pub const DEFAULT_TCP_TIMEOUT: Duration = Duration::from_secs(15);

/// Send a checksummed `Vec<f64>` payload tagged with `(tag, src_rank)` over TCP.
pub fn tcp_send_f64(
    stream: &mut TcpStream,
    src_rank: usize,
    tag: u32,
    data: &[f64],
) -> Result<(), ClusterError> {
    let mut payload = Vec::with_capacity(data.len() * 8);
    for &v in data {
        payload.extend_from_slice(&v.to_le_bytes());
    }
    let checksum = sha256_hex(&payload);
    let check_bytes = checksum.as_bytes(); // 64 ASCII hex bytes
    let len_u32 = u32::try_from(payload.len())
        .map_err(|_| ClusterError::ChannelClosed)?;
    stream
        .write_all(&tag.to_le_bytes())
        .map_err(|_| ClusterError::ChannelClosed)?;
    stream
        .write_all(&(src_rank as u32).to_le_bytes())
        .map_err(|_| ClusterError::ChannelClosed)?;
    stream
        .write_all(&len_u32.to_le_bytes())
        .map_err(|_| ClusterError::ChannelClosed)?;
    stream
        .write_all(&check_bytes[..32])
        .map_err(|_| ClusterError::ChannelClosed)?;
    stream
        .write_all(&payload)
        .map_err(|_| ClusterError::ChannelClosed)?;
    stream.flush().map_err(|_| ClusterError::ChannelClosed)?;
    Ok(())
}

/// Receive and verify a checksummed `Vec<f64>` payload over TCP.
pub fn tcp_recv_f64(stream: &mut TcpStream) -> Result<(usize, u32, Vec<f64>), ClusterError> {
    let mut hdr = [0u8; 44];
    stream
        .read_exact(&mut hdr)
        .map_err(|_| ClusterError::ChannelClosed)?;
    let tag = u32::from_le_bytes([hdr[0], hdr[1], hdr[2], hdr[3]]);
    let src_rank = u32::from_le_bytes([hdr[4], hdr[5], hdr[6], hdr[7]]) as usize;
    let len = u32::from_le_bytes([hdr[8], hdr[9], hdr[10], hdr[11]]) as usize;
    if !len.is_multiple_of(8) {
        return Err(ClusterError::LengthMismatch {
            field: "tcp_payload_bytes",
            expected: len - (len % 8),
            got: len,
        });
    }
    let mut payload = vec![0u8; len];
    stream
        .read_exact(&mut payload)
        .map_err(|_| ClusterError::ChannelClosed)?;
    let expected = sha256_hex(&payload);
    if expected.as_bytes()[..32] != hdr[12..44] {
        return Err(ClusterError::ChannelClosed);
    }
    let mut out = Vec::with_capacity(len / 8);
    for chunk in payload.as_chunks::<8>().0 {
        out.push(f64::from_le_bytes(*chunk));
    }
    Ok((src_rank, tag, out))
}

/// Bind an ephemeral loopback listener for deterministic local DMP tests.
pub fn bind_loopback_listener() -> Result<TcpListener, ClusterError> {
    TcpListener::bind("127.0.0.1:0").map_err(|_| ClusterError::ChannelClosed)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tcp_loopback_halo_exchange_matches_bit_exactly() {
        let listener = bind_loopback_listener().unwrap();
        let addr = listener.local_addr().unwrap();
        let send_vec = vec![1.25_f64, -3.5, std::f64::consts::PI, 42.0];
        let expected = send_vec.clone();
        let handle = std::thread::spawn(move || {
            let (mut conn, _) = listener.accept().unwrap();
            conn.set_read_timeout(Some(DEFAULT_TCP_TIMEOUT)).unwrap();
            tcp_recv_f64(&mut conn).unwrap()
        });
        let mut client = TcpStream::connect(addr).unwrap();
        client.set_write_timeout(Some(DEFAULT_TCP_TIMEOUT)).unwrap();
        tcp_send_f64(&mut client, 0, 77, &send_vec).unwrap();
        let (src, tag, got) = handle.join().unwrap();
        assert_eq!(src, 0);
        assert_eq!(tag, 77);
        assert_eq!(got, expected);
    }
}
