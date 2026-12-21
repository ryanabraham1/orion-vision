// Orion Vision robot library — version of the NetworkTables contract (docs/NT_SCHEMA.md) this
// library was written for. The coprocessor publishes its own as /orion/devices/<id>/protocol;
// OrionAlerts compares the two.
#pragma once

namespace orion {

/// Raised together with OrionNt::kProtocolVersion in daemon/src/nt/orion_nt.h whenever an old
/// library and a new daemon (or the other way round) would misunderstand each other.
inline constexpr int kProtocolVersion = 1;

}  // namespace orion
