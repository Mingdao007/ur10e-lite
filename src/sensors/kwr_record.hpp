#pragma once
#include "io/kwr_client.hpp"
#include "log/records.hpp"
#include <limits>

namespace tase::io {
inline log::KwrRecord rawRecord(const KwrFrame& f) noexcept {
    log::KwrRecord k{};
    k.sequence=std::int64_t(f.sequence);
    k.kernel_rx_ns=f.kernel_rx_ns;
    k.recv_return_ns=f.recv_return_ns;
    k.parsed_ns=f.decoded_ns;
    k.recv_chunk=f.recv_chunk;
    k.dropped_bytes=f.dropped_bytes_before;
    for(int i=0;i<6;++i) {
        k.wrench[i]=f.wrench[i];
        k.raw_kg[i]=float(f.raw_kg[i]);
        k.vendor_wrench[i]=std::numeric_limits<double>::quiet_NaN();
    }
    k.flags=(f.kernel_rx_ns>=0?log::kKwrTimeKnown:0u)|(f.wire_valid?log::kKwrWireValid:0u);
    if(f.wire_valid) k.wire=f.wire;
    k.batch_index=f.batch_index;
    k.batch_count=f.batch_count;
    return k;
}

inline log::KwrFaultRecord faultRecord(const KwrClient& client) {
    const auto& chunk=client.fault_chunk();
    log::KwrFaultRecord raw{};
    raw.host_ns=chunk.host_ns;
    raw.kernel_ns=chunk.kernel_ns;
    raw.recv_chunk=chunk.recv_chunk;
    raw.length=static_cast<std::uint32_t>(chunk.length);
    raw.source_fault=static_cast<std::uint32_t>(client.fault());
    raw.bytes=chunk.bytes;
    return raw;
}
}
