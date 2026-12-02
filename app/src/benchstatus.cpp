#include "benchstatus.hpp"

const StatusBit kStatusBits[11] = {
    {0x001, "over-current", "the absolute DC current is above the bridge's i_max_a"},
    {0x002, "over-voltage", "bus voltage above v_max_v"},
    {0x004, "under-voltage", "bus voltage below v_min_v while a throttle is applied"},
    {0x008, "over-temperature", "motor temperature above temp_max_c"},
    {0x010, "power sensor failed", "the INA226 failed several reads in a row, or is not there"},
    {0x020, "temperature sensor failed", "the DS18B20 has no fresh reading"},
    {0x040, "over-speed", "shaft speed above rpm_max"},
    {0x080, "link timeout", "no command for cmd_timeout_ms: throttle ramped down, bridge disarmed"},
    {0x100, "not armed", "a command with duty above 0 arrived while the bridge is not running"},
    {0x200, "watchdog reset", "the last reset of the bridge was the watchdog"},
    {0x400, "duty limited", "the command asks for more than the bridge's duty_max, the output is held there"},
};

QStringList statusNames(unsigned status)
{
    QStringList out;
    for (unsigned bit = 0; bit < 32; ++bit) {
        if (!(status & (1u << bit))) continue;
        out << (bit < 11 ? QString(kStatusBits[bit].name) : QString("bit %1").arg(bit));
    }
    return out;
}

QString statusText(unsigned status) { return status == 0 ? QString("none") : statusNames(status).join(", "); }

QString statusHex(unsigned status) { return "0x" + QString::number(status, 16).rightJustified(2, '0').toUpper(); }
