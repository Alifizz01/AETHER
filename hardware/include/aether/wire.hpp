// Everything of SocketBenchServer and SocketBenchClient that is not a socket, as functions over
// byte strings. The Qt app's socket code only has to move the bytes.
//
//   server side   bytes in  -> extract_lines() -> serve_request() per line -> bytes out
//   client side   client_command_frame() -> bytes out ... bytes in -> extract_lines() -> parse_telemetry_frame()
//
// Port of SocketBenchServer._serve_loop and SocketBenchClient.command_duty / read_telemetry in
// aether/hardware/emulator.py and interface.py. tests/golden/hardware.json holds request and
// response bytes captured from the running Python server.
#pragma once

#include <string>
#include <vector>

#include "aether/interface.hpp"

namespace aether {

enum class WireMode { Ascii, Json };

// Python: `mode.lower() == "ascii"` selects ASCII, any other text means JSON.
WireMode wire_mode_from_string(const std::string& mode);

// ----------------------------------------------------------------------------- server
// Handles one request line (with or without its trailing "\n"): decode the command, command the
// bench, read telemetry, return the response frame, "\n" included. An empty line returns "" and
// touches nothing (the Python server skips it).
//
// Throws ProtocolError for a bad frame, ConnectionError if the bench is not connected. The Python
// server thread dies with an exception there and closes the connection: the transport should do
// the same (close the connection) when this throws.
// JSON mode needs an object with a numeric "duty"; "u_bus" is optional (24.0). Python raises
// KeyError or TypeError for a missing or wrong-typed field, this port ProtocolError.
// A decoded duty that is nan is refused with ProtocolError before the bench is touched (Python
// would have sent full throttle). Every failure of a bad frame is a ProtocolError, which the
// transport treats as "close the connection". A ConnectionError comes from the bench itself.
// (VirtualBench::command_duty refuses nan with std::invalid_argument; this check keeps that
// plain invalid_argument from reaching the transport as something other than a bad frame.)
std::string serve_request(BenchInterface& bench, const std::string& request_line, WireMode mode = WireMode::Ascii);

// Splits received bytes into complete lines. Every complete line is removed from `buffer` (the
// "\n" is dropped), empty lines are skipped, an incomplete tail stays in `buffer` for the next
// call. The Python server does this with buffer.partition(b"\n"). The Python client keeps only
// the first line of what it received; use lines.front() for the same behaviour.
std::vector<std::string> extract_lines(std::string& buffer);

// ----------------------------------------------------------------------------- client
// The bytes SocketBenchClient.command_duty sends. In BOTH modes the duty must be finite and within
// 0..1 and u_bus finite and not negative, otherwise ProtocolError (Python checked only the ASCII duty
// and a negative ASCII u_bus; its JSON mode sent anything, nan included). JSON: {"duty": <float>,
// "u_bus": <float>}\n.
// Python sends whatever number type the caller passed (an int prints "1"), here both print as floats.
std::string client_command_frame(WireMode mode, double duty, double u_bus = 24.0);

// What SocketBenchClient.read_telemetry returns for one received line. JSON mode needs the keys
// u_bus, i_dc, rpm, temp_c; "status" is optional and defaults to 0. Throws ProtocolError.
Telemetry parse_telemetry_frame(WireMode mode, const std::string& line);

// The JSON object the server answers with in JSON mode: {"u_bus", "i_dc", "rpm", "temp_c", "status"}.
Json telemetry_to_json(const Telemetry& t);

}  // namespace aether
