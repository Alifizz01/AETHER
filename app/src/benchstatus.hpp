#pragma once
#include <QString>
#include <QStringList>

// The status word of the bench bridge (STATUS field of the telemetry line). One table, the values are the BR_ST_*
// defines of firmware/bench_bridge/core/bridge_core.h (the self-test compares them with the header).
struct StatusBit {
    unsigned value;
    const char* name;     // short name, shown in the status bar and the Diagnostic Viewer
    const char* meaning;  // one line
};
extern const StatusBit kStatusBits[11];

// The names of the bits set in `status`, in bit order. A bit that is not in the table reads "bit N", N counted from 0
// (so 0x800 is "bit 11").
QStringList statusNames(unsigned status);
// "over-temperature, not armed", or "none" for 0.
QString statusText(unsigned status);
// "0x08": two hex digits at least, upper case.
QString statusHex(unsigned status);
