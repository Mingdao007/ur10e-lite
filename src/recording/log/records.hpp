#pragma once

#include <cstdint>

#include "log/schema.hpp"

namespace tase::log {

enum KwrFlag : std::uint32_t {
  kKwrTimeKnown = 1u << 0,
  kKwrVendorValid = 1u << 1,
  kKwrWireValid = 1u << 2,
};

#define TASE_KWR_FIELDS(S, A, M)                                                                    \
  S(std::int64_t, sequence, "", "host parse ordinal")                                               \
  S(std::int64_t, kernel_rx_ns, "ns", "SO_TIMESTAMPNS mapped to CLOCK_MONOTONIC")                    \
  S(std::int64_t, recv_return_ns, "ns", "host recv() return of the chunk")                          \
  S(std::int64_t, parsed_ns, "ns", "frame parsed")                                                  \
  S(std::uint64_t, recv_chunk, "", "recv ordinal which completed this frame")                       \
  S(std::uint64_t, dropped_bytes, "", "bytes discarded while resynchronising before this frame")   \
  A(double, wrench, 6, "N,N*m", "raw SI wrench (raw_kg * 9.80665)")                                 \
  A(double, vendor_wrench, 6, "N,N*m", "vendor adaptive bank output after this frame (SI)")         \
  A(float, raw_kg, 6, "kg,kg*m", "decoded float32 values; use wire for exact input bytes")          \
  S(std::uint32_t, flags, "", "KwrFlag bits")                                                       \
  S(std::uint16_t, batch_index, "", "decoded index among frames completed by this recv")             \
  S(std::uint16_t, batch_count, "", "frames decoded by this recv before any fault")                  \
  A(std::uint8_t, wire, 28, "", "exact 28-byte input frame when kKwrWireValid")                     \
  A(std::uint8_t, pad_, 4, "", "padding")

TASE_LOG_RECORD(KwrRecord, "kwr", 2, TASE_KWR_FIELDS)

#define TASE_KWR_FAULT_FIELDS(S, A, M)                                              \
  S(std::int64_t, host_ns, "ns", "recvmsg return, CLOCK_MONOTONIC")             \
  S(std::int64_t, kernel_ns, "ns", "kernel receive stamp, or -1")               \
  S(std::uint64_t, recv_chunk, "", "one-based KWR receive chunk")              \
  S(std::uint32_t, length, "B", "valid byte count")                              \
  S(std::uint32_t, source_fault, "", "KwrFault code")                            \
  A(std::uint8_t, bytes, 8192, "", "exact recv bytes up to length")

TASE_LOG_RECORD(KwrFaultRecord, "kwr_fault", 1, TASE_KWR_FAULT_FIELDS)

enum EventKind : std::int32_t {
  kEvText = 0,
  kEvPhase = 1,
  kEvFault = 2,
  kEvRingDrops = 3,
  kEvRunStart = 4,
  kEvRunEnd = 5,
  kEvLifecycle = 6,
  kEvStreamClose = 7,
};

#define TASE_EVENT_FIELDS(S, A, M)                                                   \
  S(std::int64_t, t_ns, "ns", "CLOCK_MONOTONIC")                                     \
  S(std::int64_t, tick, "", "control tick at emission (-1 outside the loop)")        \
  S(std::int64_t, a, "", "kind-specific")                                            \
  S(std::int64_t, b, "", "kind-specific")                                            \
  S(double, x, "", "kind-specific")                                                  \
  S(double, y, "", "kind-specific")                                                  \
  S(std::int32_t, kind, "", "EventKind")                                             \
  S(std::int32_t, code, "", "kind-specific code")                                    \
  S(std::int32_t, phase, "", "phase-machine state at emission")                      \
  S(std::int32_t, tp_state, "", "TP state at emission")                              \
  A(char, text, 112, "", "NUL-padded UTF-8")

TASE_LOG_RECORD(EventRecord, "events", 1, TASE_EVENT_FIELDS)

}
