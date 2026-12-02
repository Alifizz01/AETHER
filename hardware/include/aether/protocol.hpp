// Wire protocols of the propulsion testbench. Port of aether/hardware/protocol.py.
//
//   ASCII, one newline-terminated line per frame (Arduino / STM32 serial friendly):
//     command    SET:DUTY=<float>,U_BUS=<float>\n
//     telemetry  TLM:U_BUS=<float>,I_DC=<float>,RPM=<float>,TEMP_C=<float>,STATUS=<int>\n
//   JSON, one newline-terminated JSON object per frame (TCP).
//
// "Bytes" are std::string holding the raw bytes. Every encode function is byte-exact with the
// Python one (tests/golden/hardware.json holds the bytes Python produced).
//
// Python raises ProtocolError (a ValueError) for a frame that does not match the format. A few
// inputs make Python raise something else (a number like "1.2.3" matches the pattern but float()
// rejects it: ValueError; a non-ASCII byte: UnicodeDecodeError). The C++ port throws ProtocolError
// for every one of them, so the caller needs one catch.
#pragma once

#include <stdexcept>
#include <string>

#include <nlohmann/json.hpp>

namespace aether {

// JSON value that keeps the insertion order of object keys, like a Python dict.
using Json = nlohmann::ordered_json;

// Wire data violates frame encoding or decoding rules.
struct ProtocolError : std::invalid_argument {
    using std::invalid_argument::invalid_argument;
};

// One synchronized measurement frame: the dict of read_telemetry().
struct Telemetry {
    double u_bus = 0.0;     // bus voltage (V)
    double i_dc = 0.0;      // DC bus current (A)
    double rpm = 0.0;       // shaft speed (rpm)
    double temp_c = 0.0;    // motor temperature (degC)
    int status = 0;         // 0 ok, 1 open circuit, 2 injected fault (see VirtualBench)
};

// The command frame: the dict of decode_ascii_command().
struct AsciiCommand {
    double duty = 0.0;      // 0..1 as written on the wire (decode does not range check)
    double u_bus = 24.0;    // V, 24.0 when the frame has no U_BUS field
};

// ---------------------------------------------------------------- ASCII codec
// Throws ProtocolError if duty is outside 0..1 (or nan) or u_bus < 0.
std::string encode_ascii_command(double duty, double u_bus = 24.0);
// Throws ProtocolError if the frame does not match, or contains a non-ASCII byte.
AsciiCommand decode_ascii_command(const std::string& raw_bytes);
std::string encode_ascii_telemetry(double u_bus, double i_dc, double rpm, double temp_c, int status = 0);
Telemetry decode_ascii_telemetry(const std::string& raw_bytes);

// ----------------------------------------------------------------- JSON codec
// json.dumps(payload) + "\n". Same text as Python: ", " and ": " separators, ensure_ascii escapes,
// float repr ("1e-05", "24.0"), NaN / Infinity. Python int and float stay different: a Json
// integer prints "1", a Json float prints "1.0".
std::string encode_json_frame(const Json& payload);
// json.loads(text.strip()). Throws ProtocolError for any parse failure.
// Not ported: Python also accepts the tokens NaN, Infinity and -Infinity, this parser does not.
Json decode_json_frame(const std::string& raw_bytes);

// json.dumps with the options the Python code uses. indent < 0: one line. indent >= 0: pretty,
// like json.dumps(indent=n). sort_keys: like json.dumps(sort_keys=True).
std::string json_dumps(const Json& value, int indent = -1, bool sort_keys = false);

}  // namespace aether
