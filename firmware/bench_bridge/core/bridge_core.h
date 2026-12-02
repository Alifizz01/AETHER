/* AETHER bench bridge, hardware independent core. Plain C99, no hardware access, no dynamic
 * memory, no stdio. Compiles for the PC (tests/cpp/test_bridge.cpp) and for the STM32F407.
 *
 *   proto.c        ASCII protocol: line framer, command decoder, telemetry formatter
 *   supervisor.c   safety state machine: DISARMED, ARMING, RUNNING, TRIPPED
 *   conv.c         duty to pulse, INA226, DS18B20, speed signal
 *
 * Nothing in here has run on the chip. Everything in here is executed by the PC test.
 */
#ifndef BRIDGE_CORE_H
#define BRIDGE_CORE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------ status word
 * The STATUS field of the telemetry line. 0 means running normally. The PC side
 * (hardware/shadow.cpp) stops the run on any non-zero status, so every bit below is a stop.
 * Bits 0..6 are trip causes: latched, cleared only by a fresh arming command (duty 0) after
 * every cause is gone. Bits 7..9 are information, cleared by the next arming command. Bit 10 is
 * information that is not latched: it follows the last command. */
#define BR_ST_OVERCURRENT   0x001u  /* |I_DC| above i_max_a */
#define BR_ST_OVERVOLTAGE   0x002u  /* U_BUS above v_max_v (regeneration spike or wrong supply) */
#define BR_ST_UNDERVOLTAGE  0x004u  /* U_BUS below v_min_v while the throttle is applied */
#define BR_ST_OVERTEMP      0x008u  /* motor temperature above temp_max_c */
#define BR_ST_SENSOR_POWER  0x010u  /* INA226 read failed sensor_fail_ticks times in a row */
#define BR_ST_SENSOR_TEMP   0x020u  /* DS18B20 has no fresh reading (older than temp_stale_ms) */
#define BR_ST_OVERSPEED     0x040u  /* speed above rpm_max */
#define BR_ST_LINK_TIMEOUT  0x080u  /* no command for cmd_timeout_ms while running: disarmed */
#define BR_ST_NOT_ARMED     0x100u  /* a command with duty > 0 arrived but the bridge is not running */
#define BR_ST_WDG_RESET     0x200u  /* the last reset was the independent watchdog */
#define BR_ST_DUTY_LIMITED  0x400u  /* RUNNING and the last valid command asks for more than duty_max: output held at duty_max */
#define BR_ST_TRIP_MASK     0x07Fu

/* ------------------------------------------------------------------ configuration
 * Every limit and calibration knob of the bridge. Defaults are conservative guesses for a
 * 2212 920 kV motor on 3S with a 20 A ESC, NOT measured values: tune them on the bench. */
typedef struct {
    /* safety limits */
    double   i_max_a;              /* A, trip when |I_DC| is above this (regeneration counts too) */
    double   v_max_v;              /* V, trip when U_BUS is above this */
    double   v_min_v;              /* V, trip when U_BUS is below this while the throttle is applied */
    double   temp_max_c;           /* degC, trip when the motor temperature is above this */
    double   rpm_max;              /* rpm, trip when the shaft speed is above this */
    uint32_t sensor_fail_ticks;    /* control ticks, consecutive INA226 failures before the trip */
    uint32_t temp_stale_ms;        /* ms, a DS18B20 reading older than this counts as a sensor failure */
    /* throttle path */
    double   duty_max;             /* 0..1, hard maximum duty, no command can exceed it */
    double   rise_step;            /* duty per control tick, largest rise of the applied throttle */
    double   fall_step;            /* duty per control tick, normal ramp-down (timeout, command lowered) */
    double   fall_step_trip;       /* duty per control tick, ramp-down after a trip, the fastest allowed */
    uint32_t cmd_timeout_ms;       /* ms, a command older than this forces throttle 0 */
    uint32_t arm_hold_ms;          /* ms, the output stays at 0 after the arming command */
    /* ESC pulse, ESCs need calibration (throttle calibration of the ESC, see docs/bench/BRIDGE.md) */
    double   pulse_min_us;         /* us, pulse width of throttle 0 */
    double   pulse_max_us;         /* us, pulse width of duty 1 */
    /* INA226 */
    double   shunt_ohm;            /* ohm, shunt resistor of the INA226 module (0.002 on the planned module) */
    /* speed signal */
    uint32_t marks_per_rev;        /* edges (marks) of the speed sensor per shaft revolution */
    double   counts_per_s;         /* Hz, clock of the capture timer, must match the HAL (16 MHz on HSI) */
    double   speed_timeout_s;      /* s, no edge for this long reads 0 rpm */
    double   speed_filter_alpha;   /* 0..1, weight of a new speed sample in the low-pass filter (1 = no filter) */
    double   speed_glitch_rpm;     /* rpm, an edge that would mean a faster speed is ignored as noise */
    /* profile: what is connected. The ESC profile ignores the fields below except temp_sensor_present and speed_source. */
    int      profile;              /* BR_PROFILE_ESC or BR_PROFILE_DCMOTOR */
    int      temp_sensor_present;  /* 1: DS18B20 on the bench, temperature trip and sensor failure armed. 0: neither armed, telemetry carries BR_TEMP_NONE_C */
    int      speed_source;         /* BR_SPEED_NONE, BR_SPEED_EDGES (capture input) or BR_SPEED_BACKEMF (estimate from the motor voltage) */
    /* DC motor bench: the STM32's own ADC, conversions of core/conv.c */
    double   ke_v_s_per_rad;       /* V s/rad, back-EMF constant of the motor. 0 = not set: rpm from the back-EMF reads 0. NOT a measured value anywhere in this repo */
    double   vref_v;               /* V, ADC reference (VDDA). 3.3 is nominal: measure the 3V3 pin and set it */
    double   bus_divider;          /* ratio U_bus / U_adc of the bus voltage divider, (R1 + R2) / R2 */
    double   bus_offset_v;         /* V at the ADC pin that reads as 0 V bus */
    double   i_offset_v;           /* V at the ADC pin that reads as 0 A (the shunt drop at zero current) */
    double   emf_divider;          /* ratio U_motor / U_adc of the motor terminal divider */
    double   emf_offset_v;         /* V added to the motor terminal voltage. With both driver outputs high-Z the other terminal sits one diode drop below ground: add that drop here after calibrating */
    double   emf_duty_max;         /* duty above which the off-time is too short to sample the back-EMF: it then keeps its last value, flagged invalid */
    double   on_duty_min;          /* duty (above 0) below which the on-time is too short to sample the current: the last values are held */
    double   pwm_hz;               /* Hz, PWM frequency of the DC motor output */
    int      i_report_scaled;      /* 0: I_DC of the telemetry is the motor current in the on-time. 1: duty times that, the DC bus average the PC model predicts */
    uint32_t dir1_rest, dir1_run;  /* level (0 or 1) of the first direction output when undriven / while RUNNING */
    uint32_t dir2_rest, dir2_run;  /* same for the second direction output */
    uint32_t en_rest, en_run;      /* same for the enable or standby output */
} br_config;

#define BR_PROFILE_ESC      0
#define BR_PROFILE_DCMOTOR  1
#define BR_SPEED_NONE       0
#define BR_SPEED_EDGES      1
#define BR_SPEED_BACKEMF    2

/* The value written as TEMP_C when the bench has no temperature sensor. The PC decoder accepts it (it takes
 * any number made of digits, dot and minus) and it is below absolute zero, so it can never be a reading.
 * The PC program shows "--" for it. */
#define BR_TEMP_NONE_C   (-999.0)

/* ESC profile (the brushless bench): INA226, DS18B20, speed edges. */
void br_config_default(br_config *c);
/* DC motor profile (bench v0): ADC measurements, back-EMF speed, no temperature sensor, 5 to 6 V limits. Driver family DRV8833. */
void br_config_default_dcmotor(br_config *c);

/* Driver families of the DC motor profile: sets the six levels dir1/dir2/en (rest and run), see docs/bench/BRIDGE.md. */
#define BR_DRV_DRV8833  0
#define BR_DRV_L9110    1
#define BR_DRV_L298N    2
#define BR_DRV_TB6612   3
void br_dc_driver_preset(br_config *c, int family);

/* ------------------------------------------------------------------ protocol (proto.c) */
#define BR_LINE_MAX 64u            /* bytes of one line, the newline not counted: longer is dropped */
#define BR_TLM_MAX  128u           /* bytes a telemetry line may need at most */

typedef struct {
    double duty;                   /* as written on the wire, not range checked by the decoder */
    double u_bus;                  /* V, 24.0 when the frame has no U_BUS field; informational only */
} br_command;

#define BR_OK            0
#define BR_E_NONASCII    1
#define BR_E_FORMAT      2
#define BR_E_NUMBER      3
#define BR_E_RANGE       4

/* Same accept / reject and same values as aether::decode_ascii_command (hardware/src/protocol.cpp).
 * The text needs no terminator, the length counts. Returns BR_OK or a BR_E_* code. */
int br_decode_command(const char *s, size_t n, br_command *out);
/* BR_OK when duty is within 0..1 and u_bus is finite and not negative, else BR_E_RANGE.
 * Anything else never reaches the supervisor. */
int br_command_check(const br_command *c);

typedef struct {
    uint8_t  buf[BR_LINE_MAX];
    uint32_t len;                  /* bytes in buf */
    uint32_t overflow;             /* 1 while the current line is too long and being skipped */
    uint32_t n_ok;                 /* lines that became a valid command */
    uint32_t n_bad;                /* lines dropped as malformed or out of range */
    uint32_t n_overflow;           /* lines dropped as too long */
} br_rx;

void br_rx_init(br_rx *rx);
/* Feed one received byte. Returns 1 when this byte completed a valid command (stored in *out),
 * else 0. A malformed, out of range or over-long line is dropped and counted, never executed.
 * Empty lines are skipped silently, like extract_lines. */
int br_rx_feed(br_rx *rx, uint8_t byte, br_command *out);

/* Writes the telemetry line exactly as aether::encode_ascii_telemetry (2, 3, 1, 1 decimals, status
 * as a plain integer, "\n" at the end). No terminating zero. Returns the length, 0 if cap is too small
 * or a value is too large to print (simplification: |x| < 2^52, the bridge never gets near). */
size_t br_format_telemetry(char *out, size_t cap, double u_bus, double i_dc, double rpm,
                           double temp_c, uint32_t status);

/* ------------------------------------------------------------------ supervisor (supervisor.c) */
typedef enum { BR_DISARMED = 0, BR_ARMING = 1, BR_RUNNING = 2, BR_TRIPPED = 3 } br_state;

typedef struct {
    uint32_t seq;                  /* counts valid commands, 0 = none received since reset */
    uint32_t t_ms;                 /* time the command arrived (ms) */
    double   duty;                 /* 0..1, already checked by br_command_check */
    double   u_bus_v;              /* informational */
} br_cmd;

typedef struct {
    double   u_bus_v;              /* V, INA226 bus voltage */
    double   i_dc_a;               /* A, INA226 current, signed */
    double   rpm;                  /* rpm, filtered speed */
    double   temp_c;               /* degC, DS18B20 */
    int      ina_ok;               /* 1 when the INA226 read of this tick worked */
    uint32_t temp_age_ms;          /* ms since the last good DS18B20 reading, 0xFFFFFFFF if none yet */
} br_meas;

typedef struct {
    br_state state;
    double   out;                  /* applied throttle, 0..duty_max: the only value that reaches the ESC */
    uint32_t status;               /* status word for the telemetry line */
    uint32_t trip_bits;            /* latched causes */
    uint32_t info_bits;            /* LINK_TIMEOUT, WDG_RESET until the next arming */
    uint32_t seen_seq;             /* last command sequence number looked at */
    uint32_t arm_start_ms;
    uint32_t ina_fail;             /* consecutive INA226 failures */
} br_sup;

/* boot_info_bits: BR_ST_WDG_RESET when the reset cause was the watchdog, else 0. Starts DISARMED, out 0. */
void br_sup_init(br_sup *s, uint32_t boot_info_bits);
/* One control tick (call every 10 ms; the step sizes of the configuration are per call).
 * now_ms may wrap (unsigned differences only). */
void br_sup_step(br_sup *s, const br_config *c, uint32_t now_ms, const br_cmd *cmd, const br_meas *m);

/* ------------------------------------------------------------------ conversions (conv.c) */
/* Pulse width of a duty in timer ticks: (min + duty * (max - min)) * ticks_per_us, rounded to nearest.
 * Duty outside 0..1 or nan gives the nearest end of the range, nan gives the minimum. */
uint32_t br_duty_to_ticks(double duty, double min_us, double max_us, double ticks_per_us);
/* INA226 bus voltage register (0x02): 1.25 mV per count. */
double br_ina226_volts(uint16_t raw);
/* INA226 shunt voltage register (0x01, signed): 2.5 uV per count, amps = volts / shunt_ohm. */
double br_ina226_amps(int16_t raw, double shunt_ohm);
/* DS18B20 temperature register as a signed 16 bit value, 1/16 degC per count (12 bit resolution). */
double br_ds18b20_c(int16_t raw);
/* Dallas / Maxim CRC-8 (polynomial x^8 + x^5 + x^4 + 1, reflected 0x8C, start 0). A buffer that
 * ends with its own CRC gives 0. */
uint8_t br_crc8_maxim(const uint8_t *p, size_t n);
/* Scratchpad of 9 bytes to degC. Returns 0 when the CRC is right and the value is not the power-on
 * value 85.0 degC (a read before the conversion finished), else 1. */
int br_ds18b20_parse(const uint8_t sp[9], double *temp_c);

typedef struct {
    uint32_t last_ts;              /* timer count of the last accepted edge */
    uint32_t have_last;
    uint32_t have_rpm;
    double   rpm;
    uint32_t n_rejected;           /* edges ignored as noise */
} br_speed;

void br_speed_init(br_speed *sp);
/* One edge at timer count ts (a free-running 32 bit counter, wrap is fine). */
void br_speed_edge(br_speed *sp, const br_config *c, uint32_t ts);
/* Filtered rpm now. 0 when no edge came for speed_timeout_s or less than two accepted edges.
 * simplification: speed is held between edges, so a stopping motor reads high until the timeout. */
double br_speed_rpm(br_speed *sp, const br_config *c, uint32_t now_ts);
/* rpm = 60 * counts_per_s / (period_counts * marks_per_rev); 0 for period 0. */
double br_period_to_rpm(uint32_t period_counts, double counts_per_s, uint32_t marks_per_rev);

/* ---- DC motor profile: ADC conversions (conv.c). counts are averaged 12 bit ADC counts (0..4095). */
#define BR_ADC_FULL_SCALE 4095.0
double br_adc_volts(double counts, double vref_v);                       /* counts * vref / 4095 */
double br_dc_bus_v(double counts, const br_config *c);                   /* (adc volts - bus_offset_v) * bus_divider */
double br_dc_current_a(double counts, const br_config *c);               /* (adc volts - i_offset_v) / shunt_ohm */
double br_dc_motor_v(double counts, const br_config *c);                 /* adc volts * emf_divider + emf_offset_v */
/* rpm = emf / ke * 60 / (2 pi). 0 when ke is not set (<= 0) or the emf is not positive.
 * ESTIMATE: it is only as good as ke, a parameter the PC model also contains. */
double br_emf_to_rpm(double emf_v, double ke_v_s_per_rad);
uint32_t br_pwm_period_ticks(const br_config *c);                        /* counts_per_s / pwm_hz, rounded */
uint32_t br_duty_to_compare(double duty, uint32_t period_ticks);         /* duty * period, rounded, clamped to 0..period */

/* Levels of the four output pins of the DC motor profile. pwm_active 0: the PWM pin is a plain output held low. */
typedef struct {
    uint8_t pwm_active;
    uint8_t dir1, dir2, en;
} br_dc_levels;
/* driving = 1 only while the state is RUNNING. Anything else gives the levels that leave the motor undriven. */
void br_dc_outputs(const br_config *c, int driving, br_dc_levels *out);

/* ------------------------------------------------------------------ the whole bridge (bridge.c)
 * Everything main.c does per tick except the hardware access, so the firmware and the PC simulation run
 * the same code. Call sequence, with simulated or real time (now_ms may wrap):
 *
 *   br_bridge b;
 *   br_bridge_init(&b, 0, 16.0);                 // boot_info_bits, timer ticks per us (16 on the chip)
 *   // optional: change b.cfg fields here (the knobs of br_config)
 *   every received byte:   br_bridge_feed(&b, byte, now_ms);            // 1 when it completed a valid command
 *   every speed edge:      br_speed_edge(&b.spd, &b.cfg, timer_count);  // optional, rpm 0 without edges
 *   every 10 ms tick:      br_inputs in = {...};  in.rpm = br_speed_rpm(&b.spd, &b.cfg, timer_count_now);
 *                          br_bridge_tick(&b, now_ms, &in);             // supervisor step, pulse width
 *                          while ((n = br_bridge_reply(&b, buf, sizeof buf)) > 0) send(buf, n);
 *   the output:            b.sup.out (duty 0..duty_max), b.pulse_ticks (pulse width), b.sup.state, b.sup.status
 */
#define BR_MAX_PENDING 8u          /* answers waiting for the next tick; more are dropped and counted */

typedef struct {
    int      ina_ok;               /* 1 when the INA226 read of this tick worked; u_bus_v and i_dc_a are then valid */
    double   u_bus_v;              /* V */
    double   i_dc_a;               /* A, signed */
    int      temp_new;             /* 1 when a new good DS18B20 reading arrived this tick; temp_c is then valid */
    double   temp_c;               /* degC */
    double   rpm;                  /* rpm, from br_speed_rpm */
} br_inputs;

typedef struct {
    br_config cfg;                 /* br_config_default() at init: the knobs */
    br_sup    sup;                 /* state, out, status */
    br_rx     rx;                  /* line framer and its drop counters */
    br_speed  spd;                 /* speed filter: feed it with br_speed_edge(&b.spd, &b.cfg, count) */
    br_cmd    cmd;                 /* the last valid command */
    br_meas   meas;                /* what the supervisor saw in the last tick */
    uint32_t  pulse_ticks;         /* ESC pulse width of sup.out in timer ticks, after every tick */
    uint32_t  pending;             /* answers still to be read with br_bridge_reply */
    uint32_t  reply_dropped;       /* answers lost: more than BR_MAX_PENDING waiting, or too large to print */
    double    ticks_per_us;
    double    last_u, last_i, last_temp;
    uint32_t  have_temp, temp_good_ms;
    /* DC motor profile */
    double    emf_v;               /* V, last valid motor terminal voltage (with emf_offset_v) */
    int       emf_valid;           /* 1 when emf_v was measured in the last tick, 0 when it is held (duty above emf_duty_max, or no sample) */
    double    i_report;            /* A, the current of the telemetry line */
    uint32_t  pwm_compare;         /* DC profile: compare value of the PWM (duty * period ticks) */
    br_dc_levels dc;               /* DC profile: levels of the output pins after every tick */
} br_bridge;

/* Output at duty 0 (pulse_ticks is the throttle 0 pulse), state DISARMED. ESC profile. */
void br_bridge_init(br_bridge *b, uint32_t boot_info_bits, double ticks_per_us);
/* Same with a profile: BR_PROFILE_ESC (as above) or BR_PROFILE_DCMOTOR (br_config_default_dcmotor; the outputs are pwm_compare
 * and dc instead of pulse_ticks; ticks_per_us is not used, the PWM period comes from cfg.counts_per_s and cfg.pwm_hz). */
void br_bridge_init_profile(br_bridge *b, uint32_t boot_info_bits, double ticks_per_us, int profile);
/* One received byte. Returns 1 when it completed a valid command (stored with its arrival time, one answer queued). */
int br_bridge_feed(br_bridge *b, uint8_t byte, uint32_t now_ms);
/* One control tick (10 ms): sensor values in, supervisor step, pulse out. */
void br_bridge_tick(br_bridge *b, uint32_t now_ms, const br_inputs *in);
/* What the DC motor bench measures with the ADC in one control tick (sums over the sampled PWM periods). */
typedef struct {
    uint32_t n_on;                 /* periods sampled in the on-time (current and bus voltage), also at duty 0 */
    uint32_t sum_bus, sum_cur;     /* sums of the raw counts of those samples */
    uint32_t n_off;                /* periods sampled near the end of the off-time (motor terminal voltage) */
    uint32_t sum_emf;
    uint32_t faults;               /* ADC time outs since the last tick; any fault, or no sample at all, is a power sensor failure */
} br_adc_raw;
/* DC profile tick: converts the ADC sums with the knobs of b.cfg, applies the validity rules (on-time too short, off-time too short),
 * takes the speed from the back-EMF, the edges (edge_rpm) or none according to b.cfg.speed_source, then runs br_bridge_tick. */
void br_bridge_tick_dc(br_bridge *b, uint32_t now_ms, const br_adc_raw *raw, double edge_rpm);

/* The next queued answer as a telemetry line (values of the last tick, no negative U_BUS or RPM, no nan).
 * Returns its length, 0 when none is waiting. cap must be at least BR_TLM_MAX. */
size_t br_bridge_reply(br_bridge *b, char *out, size_t cap);

#ifdef __cplusplus
}
#endif
#endif
