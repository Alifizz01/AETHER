// Synthetic testbench. Port of VirtualBench in aether/hardware/emulator.py.
//
// What it imitates: settling to the torque-speed equilibrium, copper resistance rising with
// temperature, a bus that sags, Gaussian measurement noise (shunt, tachometer, bus), ADC
// quantisation, and injected faults. The socket server of the Python file is NOT here: see wire.hpp.
//
// NOISE: Python draws from random.Random(seed).gauss, this port from std::mt19937_64 and
// std::normal_distribution. The two sequences are not equal for the same seed, so the golden test
// compares the noise-free output (all four sigmas = 0, must match Python to 1e-6) and, for the
// noisy output, only checks mean and standard deviation against the configured sigma.
#pragma once

#include <cstdint>
#include <optional>
#include <random>
#include <string>

#include "aether/interface.hpp"

namespace aether {

// Every constructor argument of the Python class, with its defaults. All of these are calibration
// knobs of the emulated rig.
struct VirtualBenchParams {
    // Nominal physical parameters, slightly offset from the model constants on purpose
    double k_e = 0.0104;               // true back-EMF constant (V*s/rad), ~2 % below the model's 0.0106
    double r_phase_20c = 0.063;        // true phase resistance at 20 degC (ohm), 5 % above the model
    double r_internal_pack = 0.065;    // true pack / supply internal resistance (ohm)
    double c_q = 0.0077;               // true propeller torque coefficient (dimensionless)
    // Instrumentation noise (RMS) and ADC
    double noise_i_dc_std = 0.08;      // A, shunt current
    double noise_rpm_std = 6.0;        // rpm, optical sensor jitter
    double noise_v_std = 0.02;         // V, bus voltage
    // Python hard-codes this 0.2 degC; here it is a knob so that "noise off" really is off.
    double noise_temp_std = 0.2;       // degC, temperature sensor
    int adc_bits = 12;                 // ADC resolution for voltage and current
    double v_full_scale = 30.0;        // V, ADC full scale
    double i_full_scale = 50.0;        // A, ADC full scale
    double temp_ambient = 22.0;        // degC
    // Python: seed=42, None means a different sequence on every run (here: std::random_device).
    std::optional<std::uint64_t> seed = 42;
};

class VirtualBench : public BenchInterface {
public:
    explicit VirtualBench(const VirtualBenchParams& p = VirtualBenchParams());

    void connect() override { is_connected_ = true; }
    // Parks the motor (duty 0) and disconnects.
    void disconnect() override {
        duty_ = 0.0;
        is_connected_ = false;
    }

    // Inject a fault: "NONE", "OPEN_CIRCUIT", "OVER_TEMPERATURE", "STUCK_TACH". The text is upper
    // cased. Any other text behaves like NONE except that the status flag reads 2, as in Python.
    void inject_fault(const std::string& fault_type);

    // duty is clamped to 0..1 (inf and out-of-range values too, as in Python). A nan duty is refused:
    // throws std::invalid_argument("duty is not a number") and the bench state stays unchanged
    // (Python turned nan into full throttle, see the safety comment in emulator.cpp).
    // A nan u_bus is accepted, as in Python. Throws ConnectionError if not connected.
    void command_duty(double duty, double u_bus = 24.0) override;

    // Throws ConnectionError if not connected. Throws std::invalid_argument / std::overflow_error
    // if a value to be digitised is nan / inf (Python: ValueError / OverflowError from round()).
    //   OPEN_CIRCUIT: status 1, no current, no speed.
    //   duty <= 1e-4: motor at rest, only the bus voltage is read.
    //   otherwise:    settled rpm by bisection, current with sag and a 150 mA controller draw,
    //                 motor temperature updated, noise and quantisation applied.
    //   status: 0 with no fault, 2 with any injected fault except OPEN_CIRCUIT.
    Telemetry read_telemetry() override;

    // --- state, readable like the Python attributes ---
    bool connected() const { return is_connected_; }
    double duty() const { return duty_; }                  // last commanded duty after clamping
    double u_bus_source() const { return u_bus_source_; }  // last commanded supply voltage (V)
    const std::string& fault_mode() const { return fault_mode_; }

    // --- knobs, writable like the Python attributes ---
    double k_e, r_phase_20c, r_internal_pack, c_q;
    double noise_i_dc_std, noise_rpm_std, noise_v_std, noise_temp_std;
    double adc_v_lsb, adc_i_lsb;     // V and A per ADC step
    double temp_ambient;             // degC
    double motor_temp;               // degC, updated by every read at duty > 1e-4

private:
    double gauss(double sigma);      // sigma * N(0,1), exactly 0 for sigma = 0
    static double quantize(double value, double lsb);

    double duty_ = 0.0;
    double u_bus_source_ = 24.0;
    bool is_connected_ = false;
    std::string fault_mode_ = "NONE";
    std::mt19937_64 rng_;
    std::normal_distribution<double> unit_normal_{0.0, 1.0};
};

}  // namespace aether
