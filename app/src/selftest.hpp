#pragma once
#include <QString>

class Studio;

// `aether_studio --selftest`: builds each vehicle, steps it through the same code path as the timer tick
// and checks the wiring with plain conditions. One line per check on stdout, returns 1 if any failed.
// Needs a QApplication (QT_QPA_PLATFORM=offscreen works), shows no window.
int runSelfTest();

namespace selftest {
// One line: PASS or FAIL, the name and an optional detail. Counted for the exit code.
void check(bool ok, const QString& name, const QString& detail = {});
int failures();
}  // namespace selftest

void runStudyTests(Studio& st);  // selftest_studies.cpp: every study, the chain sweep against the README, the mission
void runSerialTests(Studio& st); // selftest_serial.cpp: the serial bench over a fake bridge, the monitor, --bench
void runBridgeTests(Studio& st); // selftest_bridge.cpp: the firmware's own bridge logic in process behind the serial bench
void runBenchTests(Studio& st);  // selftest_bench.cpp: TCP loopback, safety, shadow run, Stop
