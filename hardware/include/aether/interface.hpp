// What every testbench looks like from the program's side. Port of aether/hardware/interface.py.
//
// Two real implementations: VirtualBench (in process, emulator.hpp) now, and a socket client in the
// Qt app later. The socket client is transport only: it moves the bytes that wire.hpp builds and
// parses.
#pragma once

#include <stdexcept>

#include "aether/protocol.hpp"

namespace aether {

// Python ConnectionError: command or read while not connected, or the link dropped.
struct ConnectionError : std::runtime_error {
    using std::runtime_error::runtime_error;
};

struct BenchInterface {
    virtual ~BenchInterface() = default;

    // Establish the connection to the bench.
    virtual void connect() = 0;
    // Disconnect and leave the bench in a safe idle state.
    virtual void disconnect() = 0;
    // Send the duty throttle demand (0..1) to the motor speed controller. u_bus is the supply
    // voltage the bench is told to use (V). Throws ConnectionError if not connected.
    virtual void command_duty(double duty, double u_bus = 24.0) = 0;
    // Latest synchronized measurement frame. Throws ConnectionError if not connected.
    virtual Telemetry read_telemetry() = 0;

    // Single shot: send the command, then read and return the measurement.
    Telemetry command_and_read(double duty, double u_bus = 24.0) {
        command_duty(duty, u_bus);
        return read_telemetry();
    }
};

}  // namespace aether
