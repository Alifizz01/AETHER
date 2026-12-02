#include "aether/wire.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>

#include "aether/pyformat.hpp"

namespace aether {

WireMode wire_mode_from_string(const std::string& mode) {
    std::string m = mode;
    for (char& c : m) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return m == "ascii" ? WireMode::Ascii : WireMode::Json;
}

Json telemetry_to_json(const Telemetry& t) {
    Json j = Json::object();
    j["u_bus"] = t.u_bus;
    j["i_dc"] = t.i_dc;
    j["rpm"] = t.rpm;
    j["temp_c"] = t.temp_c;
    j["status"] = t.status;
    return j;
}

namespace {

double number_field(const Json& obj, const char* key) {
    const auto it = obj.find(key);
    if (it == obj.end()) throw ProtocolError(std::string("JSON frame has no field '") + key + "'");
    if (it->is_boolean()) return it->get<bool>() ? 1.0 : 0.0;      // Python float(True) is 1.0
    if (!it->is_number()) throw ProtocolError(std::string("JSON field '") + key + "' is not a number");
    return it->get<double>();
}

}  // namespace

std::string serve_request(BenchInterface& bench, const std::string& request_line, WireMode mode) {
    std::string line = request_line;
    if (!line.empty() && line.back() == '\n') line.pop_back();
    if (line.empty()) return "";

    double duty = 0.0, u_bus = 24.0;
    if (mode == WireMode::Ascii) {
        const AsciiCommand cmd = decode_ascii_command(line + "\n");
        duty = cmd.duty;
        u_bus = cmd.u_bus;
    } else {
        const Json cmd = decode_json_frame(line + "\n");
        if (!cmd.is_object()) throw ProtocolError("JSON command frame is not an object");
        duty = number_field(cmd, "duty");
        if (cmd.contains("u_bus")) u_bus = number_field(cmd, "u_bus");
    }

    // safety: deviation from the Python reference, whose server passed any decoded duty on and so
    // turned a nan into full throttle. A nan duty is refused here as a bad frame (ProtocolError, the
    // type the transport already handles) before the bench is touched.
    if (std::isnan(duty)) throw ProtocolError("duty is not a number");
    bench.command_duty(duty, u_bus);
    const Telemetry tlm = bench.read_telemetry();

    if (mode == WireMode::Ascii) return encode_ascii_telemetry(tlm.u_bus, tlm.i_dc, tlm.rpm, tlm.temp_c, tlm.status);
    return encode_json_frame(telemetry_to_json(tlm));
}

std::vector<std::string> extract_lines(std::string& buffer) {
    std::vector<std::string> lines;
    std::size_t pos;
    while ((pos = buffer.find('\n')) != std::string::npos) {
        std::string line = buffer.substr(0, pos);
        buffer.erase(0, pos + 1);
        if (!line.empty()) lines.push_back(std::move(line));
    }
    return lines;
}

std::string client_command_frame(WireMode mode, double duty, double u_bus) {
    // safety: deviation from the Python reference, whose JSON mode sent any duty and u_bus without a
    // check (nan, 1.5, -0.1, a negative bus voltage) and whose ASCII mode let a nan or infinite u_bus
    // through. Both modes now refuse a duty that is not finite and within 0..1 and a u_bus that is not
    // finite and not negative.
    if (!(std::isfinite(duty) && 0.0 <= duty && duty <= 1.0)) throw ProtocolError("Duty must be within [0.0, 1.0], got " + fmt_repr(duty));
    if (u_bus < 0.0) throw ProtocolError("Bus voltage cannot be negative, got " + fmt_repr(u_bus));      // Python's text
    if (!std::isfinite(u_bus)) throw ProtocolError("Bus voltage must be finite, got " + fmt_repr(u_bus));
    if (mode == WireMode::Ascii) return encode_ascii_command(duty, u_bus);
    Json j = Json::object();
    j["duty"] = duty;
    j["u_bus"] = u_bus;
    return encode_json_frame(j);
}

Telemetry parse_telemetry_frame(WireMode mode, const std::string& line) {
    if (mode == WireMode::Ascii) return decode_ascii_telemetry(line);
    const Json j = decode_json_frame(line);
    if (!j.is_object()) throw ProtocolError("JSON telemetry frame is not an object");
    Telemetry t;
    t.u_bus = number_field(j, "u_bus");
    t.i_dc = number_field(j, "i_dc");
    t.rpm = number_field(j, "rpm");
    t.temp_c = number_field(j, "temp_c");
    t.status = j.contains("status") ? static_cast<int>(number_field(j, "status")) : 0;
    return t;
}

}  // namespace aether
