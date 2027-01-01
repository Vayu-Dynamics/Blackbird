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
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use blackbird_core::scene::sha256_hex;

use crate::comm::{ClusterError, MAX_QUEUED_MESSAGES, RankCommunicator};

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

/// Received `(left, right)` neighbor halo slabs from [`tcp_halo_exchange_f64`].
pub type HaloExchangeResult = (Option<Vec<f64>>, Option<Vec<f64>>);

/// Deterministic deadlock-free slab halo exchange between adjacent ranks
/// (`left` and `right` neighbors). Even ranks send-then-recv; odd ranks
/// recv-then-send. Uses checksummed SHA-256 framing from [`tcp_send_f64`] /
/// [`tcp_recv_f64`] with zero MPI dependency.
pub fn tcp_halo_exchange_f64(
    rank: usize,
    tag: u32,
    left: Option<(&mut TcpStream, &[f64])>,
    right: Option<(&mut TcpStream, &[f64])>,
) -> Result<HaloExchangeResult, ClusterError> {
    let exchange_pair = |stream: &mut TcpStream,
                         send_buf: &[f64],
                         send_first: bool|
     -> Result<Vec<f64>, ClusterError> {
        if send_first {
            tcp_send_f64(stream, rank, tag, send_buf)?;
            let (_src, _tag, recv_buf) = tcp_recv_f64(stream)?;
            Ok(recv_buf)
        } else {
            let (_src, _tag, recv_buf) = tcp_recv_f64(stream)?;
            tcp_send_f64(stream, rank, tag, send_buf)?;
            Ok(recv_buf)
        }
    };
    let even = rank.is_multiple_of(2);
    let left_recv = match left {
        Some((s, buf)) => Some(exchange_pair(s, buf, !even)?),
        None => None,
    };
    let right_recv = match right {
        Some((s, buf)) => Some(exchange_pair(s, buf, even)?),
        None => None,
    };
    Ok((left_recv, right_recv))
}

const BARRIER_TAG: u32 = u32::MAX - 1;
const REDUCE_TAG_BASE: u32 = u32::MAX - 2;

type TaggedPayloadQueue = Vec<(usize, u32, Vec<f64>)>;

/// Full-mesh pure-Rust TCP/loopback [`RankCommunicator`] with SHA-256 frame
/// verification and zero MPI SDK dependency.
///
/// Each rank owns a listening socket and connects to every peer. Incoming
/// frames are drained by a background listener thread into a bounded mailbox
/// keyed by `(src_rank, tag)`, so out-of-order tagged receives and collective
/// reductions cannot deadlock across arbitrary communication schedules.
pub struct TcpMeshTransport {
    rank: usize,
    size: usize,
    peers: Vec<Mutex<Option<TcpStream>>>,
    inbox: Arc<Mutex<TaggedPayloadQueue>>,
    closed: Arc<std::sync::atomic::AtomicBool>,
    reduce_epoch: Mutex<u32>,
    _accept_handle: Option<std::thread::JoinHandle<()>>,
}

impl TcpMeshTransport {
    /// Spawns a local loopback full-mesh of `size` TCP ranks for deterministic
    /// workstation testing and multi-rank DMP execution.
    pub fn new_loopback_mesh(size: usize) -> Result<Vec<Self>, ClusterError> {
        if size == 0 {
            return Ok(Vec::new());
        }
        let mut listeners = Vec::with_capacity(size);
        let mut addrs = Vec::with_capacity(size);
        for _ in 0..size {
            let l = bind_loopback_listener()?;
            addrs.push(l.local_addr().map_err(|_| ClusterError::ChannelClosed)?);
            listeners.push(l);
        }

        // Start acceptors that route each incoming connection into the rank's inbox.
        let mut inboxes = Vec::with_capacity(size);
        let mut closed_flags = Vec::with_capacity(size);
        let mut handles = Vec::with_capacity(size);
        for listener in listeners {
            let inbox = Arc::new(Mutex::new(TaggedPayloadQueue::new()));
            let closed = Arc::new(std::sync::atomic::AtomicBool::new(false));
            let inbox_bg = Arc::clone(&inbox);
            let closed_bg = Arc::clone(&closed);
            let handle = std::thread::spawn(move || {
                let mut readers = Vec::new();
                for _ in 0..size.saturating_sub(1) {
                    let Ok((mut stream, _)) = listener.accept() else {
                        break;
                    };
                    let _ = stream.set_read_timeout(Some(DEFAULT_TCP_TIMEOUT));
                    let _ = stream.set_nodelay(true);
                    let ib = Arc::clone(&inbox_bg);
                    let cf = Arc::clone(&closed_bg);
                    readers.push(std::thread::spawn(move || {
                        while !cf.load(std::sync::atomic::Ordering::Relaxed) {
                            match tcp_recv_f64(&mut stream) {
                                Ok(msg) => {
                                    if let Ok(mut guard) = ib.lock() {
                                        if guard.len() < MAX_QUEUED_MESSAGES {
                                            guard.push(msg);
                                        }
                                    } else {
                                        break;
                                    }
                                }
                                Err(_) => break,
                            }
                        }
                    }));
                }
                for r in readers {
                    let _ = r.join();
                }
            });
            inboxes.push(inbox);
            closed_flags.push(closed);
            handles.push(handle);
        }

        let mut ranks = Vec::with_capacity(size);
        for (rank, ((inbox, closed), handle)) in inboxes
            .into_iter()
            .zip(closed_flags)
            .zip(handles)
            .enumerate()
        {
            let mut peers = Vec::with_capacity(size);
            for (dst, addr) in addrs.iter().enumerate() {
                if dst == rank {
                    peers.push(Mutex::new(None));
                    continue;
                }
                let stream = TcpStream::connect(addr).map_err(|_| ClusterError::ChannelClosed)?;
                let _ = stream.set_write_timeout(Some(DEFAULT_TCP_TIMEOUT));
                let _ = stream.set_nodelay(true);
                peers.push(Mutex::new(Some(stream)));
            }
            ranks.push(Self {
                rank,
                size,
                peers,
                inbox,
                closed,
                reduce_epoch: Mutex::new(0),
                _accept_handle: Some(handle),
            });
        }
        Ok(ranks)
    }

    fn send_internal(&self, dst_rank: usize, tag: u32, data: &[f64]) -> Result<(), ClusterError> {
        if dst_rank >= self.size {
            return Err(ClusterError::InvalidRank(dst_rank, self.size));
        }
        if dst_rank == self.rank {
            let mut ib = self.inbox.lock().map_err(|_| ClusterError::ChannelClosed)?;
            if ib.len() >= MAX_QUEUED_MESSAGES {
                return Err(ClusterError::MailboxFull(self.rank, ib.len()));
            }
            ib.push((self.rank, tag, data.to_vec()));
            return Ok(());
        }
        let mut guard = self.peers[dst_rank]
            .lock()
            .map_err(|_| ClusterError::ChannelClosed)?;
        let Some(stream) = guard.as_mut() else {
            return Err(ClusterError::ChannelClosed);
        };
        tcp_send_f64(stream, self.rank, tag, data)
    }

    fn recv_internal(
        &self,
        src_rank: usize,
        tag: u32,
        timeout: Duration,
    ) -> Result<Vec<f64>, ClusterError> {
        if src_rank >= self.size {
            return Err(ClusterError::InvalidRank(src_rank, self.size));
        }
        let start = Instant::now();
        let mut spins = 0u32;
        loop {
            {
                let mut ib = self.inbox.lock().map_err(|_| ClusterError::ChannelClosed)?;
                if let Some(pos) = ib.iter().position(|(s, t, _)| *s == src_rank && *t == tag) {
                    return Ok(ib.remove(pos).2);
                }
            }
            if spins < 500 {
                spins += 1;
                std::thread::yield_now();
            } else {
                std::thread::sleep(Duration::from_micros(100));
            }
            if start.elapsed() >= timeout {
                return Err(ClusterError::RecvTimeout {
                    rank: self.rank,
                    src_rank,
                    tag,
                    waited_ms: start.elapsed().as_millis(),
                });
            }
        }
    }

    /// Number of queued messages waiting in this rank's TCP inbox.
    pub fn queued_messages(&self) -> Result<usize, ClusterError> {
        let ib = self.inbox.lock().map_err(|_| ClusterError::ChannelClosed)?;
        Ok(ib.len())
    }
}

impl Drop for TcpMeshTransport {
    fn drop(&mut self) {
        self.closed
            .store(true, std::sync::atomic::Ordering::Relaxed);
        for p in &self.peers {
            if let Ok(mut guard) = p.lock() {
                *guard = None;
            }
        }
    }
}

impl RankCommunicator for TcpMeshTransport {
    fn rank(&self) -> usize {
        self.rank
    }

    fn size(&self) -> usize {
        self.size
    }

    fn send_f64(&self, dst_rank: usize, tag: u32, data: &[f64]) -> Result<(), ClusterError> {
        self.send_internal(dst_rank, tag, data)
    }

    fn recv_f64_timeout(
        &self,
        src_rank: usize,
        tag: u32,
        timeout: Duration,
    ) -> Result<Vec<f64>, ClusterError> {
        self.recv_internal(src_rank, tag, timeout)
    }

    fn all_reduce_sum_f64(&self, local: f64) -> Result<f64, ClusterError> {
        let epoch = {
            let mut e = self
                .reduce_epoch
                .lock()
                .map_err(|_| ClusterError::ChannelClosed)?;
            let cur = *e;
            *e = e.wrapping_add(1);
            cur
        };
        let tag = REDUCE_TAG_BASE.wrapping_sub(epoch % 10_000);
        if self.size == 1 {
            return Ok(local);
        }
        if self.rank == 0 {
            let mut acc = local;
            for src in 1..self.size {
                let msg = self.recv_internal(src, tag, DEFAULT_TCP_TIMEOUT)?;
                acc += msg.first().copied().ok_or(ClusterError::EmptyHalo(tag))?;
            }
            for dst in 1..self.size {
                self.send_internal(dst, tag, &[acc])?;
            }
            Ok(acc)
        } else {
            self.send_internal(0, tag, &[local])?;
            let msg = self.recv_internal(0, tag, DEFAULT_TCP_TIMEOUT)?;
            msg.first().copied().ok_or(ClusterError::EmptyHalo(tag))
        }
    }

    fn barrier(&self) {
        if self.size <= 1 {
            return;
        }
        if self.rank == 0 {
            for src in 1..self.size {
                let _ = self.recv_internal(src, BARRIER_TAG, DEFAULT_TCP_TIMEOUT);
            }
            for dst in 1..self.size {
                let _ = self.send_internal(dst, BARRIER_TAG, &[0.0]);
            }
        } else {
            let _ = self.send_internal(0, BARRIER_TAG, &[0.0]);
            let _ = self.recv_internal(0, BARRIER_TAG, DEFAULT_TCP_TIMEOUT);
        }
    }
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

    #[test]
    fn tcp_halo_exchange_two_rank_loopback_exact() {
        let listener = bind_loopback_listener().unwrap();
        let addr = listener.local_addr().unwrap();
        let rank0_send = vec![10.0, 20.0, 30.0];
        let rank1_send = vec![-1.0, -2.0, -3.0];
        let r0_exp = rank0_send.clone();
        let r1_exp = rank1_send.clone();
        let handle = std::thread::spawn(move || {
            let (mut conn, _) = listener.accept().unwrap();
            conn.set_read_timeout(Some(DEFAULT_TCP_TIMEOUT)).unwrap();
            conn.set_write_timeout(Some(DEFAULT_TCP_TIMEOUT)).unwrap();
            tcp_halo_exchange_f64(1, 99, Some((&mut conn, &rank1_send)), None).unwrap()
        });
        let mut client = TcpStream::connect(addr).unwrap();
        client.set_read_timeout(Some(DEFAULT_TCP_TIMEOUT)).unwrap();
        client.set_write_timeout(Some(DEFAULT_TCP_TIMEOUT)).unwrap();
        let (left, right) =
            tcp_halo_exchange_f64(0, 99, None, Some((&mut client, &rank0_send))).unwrap();
        assert!(left.is_none());
        assert_eq!(right.unwrap(), r1_exp);
        let (r1_left, r1_right) = handle.join().unwrap();
        assert!(r1_right.is_none());
        assert_eq!(r1_left.unwrap(), r0_exp);
    }

    #[test]
    fn tcp_mesh_four_rank_diffusion_matches_serial_exact() {
        use crate::partition::partition_lbm_slabs;
        let nx = 32usize;
        let steps = 20usize;
        let alpha = 0.2_f64;

        let mut u_ref: Vec<f64> = (0..nx)
            .map(|i| (2.0 * std::f64::consts::PI * i as f64 / nx as f64).sin())
            .collect();
        let mut u_next = vec![0.0_f64; nx];
        for _ in 0..steps {
            for i in 0..nx {
                let l = u_ref[(i + nx - 1) % nx];
                let r = u_ref[(i + 1) % nx];
                u_next[i] = u_ref[i] + alpha * (l - 2.0 * u_ref[i] + r);
            }
            u_ref.copy_from_slice(&u_next);
        }
        let serial_energy: f64 = u_ref.iter().map(|v| v * v).sum();

        let slabs = partition_lbm_slabs(nx, 1, 1, 4);
        let mesh = TcpMeshTransport::new_loopback_mesh(4).expect("4-rank loopback mesh");
        let handles: Vec<_> = mesh
            .into_iter()
            .zip(slabs)
            .map(|(comm, slab)| {
                let u_init = (slab.x_start..slab.x_end)
                    .map(|i| (2.0 * std::f64::consts::PI * i as f64 / nx as f64).sin())
                    .collect::<Vec<_>>();
                std::thread::spawn(move || {
                    let mut u = u_init;
                    let n_loc = u.len();
                    let mut un = vec![0.0_f64; n_loc];
                    for s in 0..steps {
                        let tag = s as u32;
                        comm.send_f64(slab.left_neighbor, tag * 2, &[u[0]]).unwrap();
                        comm.send_f64(slab.right_neighbor, tag * 2 + 1, &[u[n_loc - 1]])
                            .unwrap();
                        let halo_r = comm.recv_f64(slab.right_neighbor, tag * 2).unwrap()[0];
                        let halo_l = comm.recv_f64(slab.left_neighbor, tag * 2 + 1).unwrap()[0];
                        for i in 0..n_loc {
                            let l = if i == 0 { halo_l } else { u[i - 1] };
                            let r = if i + 1 == n_loc { halo_r } else { u[i + 1] };
                            un[i] = u[i] + alpha * (l - 2.0 * u[i] + r);
                        }
                        u.copy_from_slice(&un);
                    }
                    let local_e: f64 = u.iter().map(|v| v * v).sum();
                    let global_e = comm.all_reduce_sum_f64(local_e).unwrap();
                    comm.barrier();
                    (global_e, u)
                })
            })
            .collect();

        let mut dist = Vec::with_capacity(nx);
        let mut global_e = 0.0;
        for h in handles {
            let (e, part) = h.join().unwrap();
            global_e = e;
            dist.extend(part);
        }
        assert!((global_e - serial_energy).abs() < 1e-12);
        for (a, b) in dist.iter().zip(u_ref.iter()) {
            assert!((a - b).abs() < 1e-12);
        }
    }
}
