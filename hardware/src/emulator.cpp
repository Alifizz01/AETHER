#include "aether/emulator.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <stdexcept>

#include "aether/numeric.hpp"
#include "aether/pyformat.hpp"

namespace aether {

namespace {
// seed = None in Python: a different sequence on every run
std::uint64_t random_seed() {
    std::random_device rd;
    return (static_cast<std::uint64_t>(rd()) << 32) | static_cast<std::uint64_t>(rd());
}
}  // namespace

VirtualBench::VirtualBench(const VirtualBenchParams& p)
    : k_e(p.k_e), r_phase_20c(p.r_phase_20c), r_internal_pack(p.r_internal_pack), c_q(p.c_q),
      noise_i_dc_std(p.noise_i_dc_std), noise_rpm_std(p.noise_rpm_std), noise_v_std(p.noise_v_std),
      noise_temp_std(p.noise_temp_std),
      adc_v_lsb(p.v_full_scale / std::ldexp(1.0, p.adc_bits)),       // v_full_scale / 2**adc_bits
      adc_i_lsb(p.i_full_scale / std::ldexp(1.0, p.adc_bits)),
      temp_ambient(p.temp_ambient), motor_temp(p.temp_ambient),
      rng_(p.seed ? *p.seed : random_seed()) {}

void VirtualBench::inject_fault(const std::string& fault_type) {
    fault_mode_ = fault_type;
    for (char& c : fault_mode_) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
}

void VirtualBench::command_duty(double duty, double u_bus) {
    if (!is_connected_) throw ConnectionError("VirtualBench: Cannot command duty while disconnected.");
    // safety: deviation from the Python reference, which turned a nan duty into 1.0 (full throttle)
    // through max(0.0, min(1.0, nan)). A command that is not a number is refused and the bench state
    // stays as it was. inf and out-of-range values are still clamped to 0..1, as in Python.
    if (std::isnan(duty)) throw std::invalid_argument("duty is not a number");
    duty_ = std::max(0.0, std::min(1.0, duty));
    u_bus_source_ = u_bus;
}

double VirtualBench::gauss(double sigma) {
    if (sigma == 0.0) return 0.0;
    return sigma * unit_normal_(rng_);
}

// round(value / lsb) * lsb, with Python's round(): ties to even, and an error for nan and inf
double VirtualBench::quantize(double value, double lsb) {
    const double steps = value / lsb;
    if (std::isnan(steps)) throw std::invalid_argument("cannot convert float NaN to integer");
    if (std::isinf(steps)) throw std::overflow_error("cannot convert float infinity to integer");
    return std::nearbyint(steps) * lsb;
}

Telemetry VirtualBench::read_telemetry() {
    if (!is_connected_) throw ConnectionError("VirtualBench: Cannot read telemetry while disconnected.");

    Telemetry out;
    if (fault_mode_ == "OPEN_CIRCUIT") {
        out.u_bus = u_bus_source_;
        out.i_dc = 0.0;
        out.rpm = 0.0;
        out.temp_c = temp_ambient;
        out.status = 1;      // fault flag
        return out;
    }

    const double duty = duty_;
    const double u_source = u_bus_source_;

    if (duty <= 1e-4) {
        // idle motor at rest
        out.u_bus = quantize(u_source + gauss(noise_v_std), adc_v_lsb);
        out.i_dc = 0.0;
        out.rpm = 0.0;
        out.temp_c = temp_ambient;
        out.status = 0;
        return out;
    }

    // Copper resistance increases with temperature: alpha = +0.00393 / K
    const double temp_coeff = 0.00393;
    const double delta_t = std::max(0.0, motor_temp - 20.0);
    const double r_phase = r_phase_20c * (1.0 + temp_coeff * delta_t);

    // Equilibrium: find the rpm where motor torque equals propeller torque, including sag.
    const double rho = 1.225;
    const double D = 10.0 * 0.0254;

    // Bisection to find the true settling rpm on the rig
    double lo = 0.0, hi = (duty * u_source / k_e) * 60.0 / (2.0 * PI);
    double mid_rpm = lo;
    for (int k = 0; k < 40; ++k) {
        mid_rpm = 0.5 * (lo + hi);
        const double omega = mid_rpm * 2.0 * PI / 60.0;
        const double n_rev_sec = mid_rpm / 60.0;

        const double e_back = k_e * omega;
        // instantaneous bus with sag
        const double i_est = std::max(0.0, (duty * u_source - e_back) / r_phase);
        const double i_dc_est = duty * i_est;
        const double u_bus_sag = u_source - i_dc_est * r_internal_pack;

        const double u_ac = duty * u_bus_sag;
        const double i_motor = std::max(0.0, (u_ac - e_back) / r_phase);
        const double t_motor = k_e * std::max(0.0, i_motor - 0.8);
        const double t_prop = c_q * rho * std::pow(n_rev_sec, 2.0) * std::pow(D, 5.0);

        if (t_motor > t_prop) lo = mid_rpm;
        else hi = mid_rpm;
    }

    const double settled_rpm = mid_rpm;
    const double omega_settled = settled_rpm * 2.0 * PI / 60.0;
    const double e_back_settled = k_e * omega_settled;
    double u_bus_final = u_source;
    double i_dc_final = 0.0;
    double i_motor = 0.0;

    // refine the current with sag
    for (int k = 0; k < 10; ++k) {
        const double u_ac = duty * u_bus_final;
        i_motor = std::max(0.0, (u_ac - e_back_settled) / r_phase);
        i_dc_final = duty * i_motor + 0.15;      // 150 mA ESC quiescent loss
        u_bus_final = u_source - i_dc_final * r_internal_pack;
    }

    // thermal dissipation: motor heating
    const double p_loss_motor = std::pow(i_motor, 2.0) * r_phase;
    motor_temp = temp_ambient + p_loss_motor * 0.5;

    if (fault_mode_ == "OVER_TEMPERATURE") motor_temp = 125.0;

    // realistic instrumentation noise and quantisation (draw order as in Python: u, i, rpm, temp)
    const double u_bus_noisy = quantize(u_bus_final + gauss(noise_v_std), adc_v_lsb);
    const double i_dc_noisy = quantize(std::max(0.0, i_dc_final + gauss(noise_i_dc_std)), adc_i_lsb);
    double rpm_noisy = std::max(0.0, settled_rpm + gauss(noise_rpm_std));
    if (fault_mode_ == "STUCK_TACH") rpm_noisy = 0.0;

    const double temp_noisy = round_digits(motor_temp + gauss(noise_temp_std), 1);

    out.u_bus = u_bus_noisy;
    out.i_dc = i_dc_noisy;
    out.rpm = round_digits(rpm_noisy, 1);
    out.temp_c = temp_noisy;
    out.status = fault_mode_ == "NONE" ? 0 : 2;
    return out;
}

}  // namespace aether
