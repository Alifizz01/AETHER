// AETHER Studio: the Qt 6 desktop program on top of the model and sim layers.
#include "benchserver.hpp"
#include "hardwarecontroller.hpp"
#include "blockcanvas.hpp"
#include "mainwindow.hpp"
#include "paths.hpp"
#include "selftest.hpp"
#include "studio.hpp"
#include "theme.hpp"
#include "toolstrip.hpp"

#include <QApplication>
#include <QCommandLineParser>
#include <QEvent>
#include <QSpinBox>
#include <QTabWidget>
#include <QTimer>
#include <cstdio>
#include <cstring>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

namespace {
// --screenshot: the window ignores the mouse completely (no hover crosshair, tooltip or highlight), so a shot is the
// same wherever the cursor happens to be.
class MouseBlocker : public QObject {
public:
    bool eventFilter(QObject*, QEvent* e) override
    {
        switch (e->type()) {
        case QEvent::MouseMove:
        case QEvent::MouseButtonPress:
        case QEvent::MouseButtonRelease:
        case QEvent::MouseButtonDblClick:
        case QEvent::Wheel:
        case QEvent::HoverEnter:
        case QEvent::HoverMove:
        case QEvent::HoverLeave:
        case QEvent::Enter:
        case QEvent::Leave:
        case QEvent::ToolTip:
        case QEvent::ContextMenu:
            return true;
        default:
            return false;
        }
    }
};

int fail(const QString& text)
{
    std::fprintf(stderr, "aether_studio: %s\n", text.toUtf8().constData());
    return 2;
}

// --version: the exe is a GUI program and has no console of its own. Write to the redirected stdout when there is
// one (Start-Process -RedirectStandardOutput, a pipe), else to the console of the parent that started it.
void printVersion()
{
    const char text[] = "AETHER Studio " AETHER_STUDIO_VERSION "\n";
#ifdef _WIN32
    HANDLE out = GetStdHandle(STD_OUTPUT_HANDLE);
    if (!out || out == INVALID_HANDLE_VALUE) {
        if (AttachConsole(ATTACH_PARENT_PROCESS))
            out = CreateFileA("CONOUT$", GENERIC_WRITE, FILE_SHARE_WRITE, nullptr, OPEN_EXISTING, 0, nullptr);
    }
    DWORD written = 0;
    if (out && out != INVALID_HANDLE_VALUE) WriteFile(out, text, static_cast<DWORD>(std::strlen(text)), &written, nullptr);
#else
    std::fputs(text, stdout);
#endif
}
}  // namespace

int main(int argc, char** argv)
{
    for (int i = 1; i < argc; ++i)
        if (std::strcmp(argv[i], "--version") == 0) {
            printVersion();
            return 0;
        }
    QApplication app(argc, argv);
    app.setOrganizationName("AETHER");
    app.setApplicationName("Studio");
    app.setApplicationVersion(AETHER_STUDIO_VERSION);
    paths::init();  // before anything is loaded: AETHER_DATA_DIR
    applyTheme(app);

    QCommandLineParser cli;
    cli.addHelpOption();
    cli.addOption({"version", "Print the version and exit."});
    cli.addOption({"vehicle", "multirotor, plane or vtol.", "type"});
    cli.addOption({"rotors", "Rotor count of the multirotor: 4, 6 or 8.", "n"});
    cli.addOption({"mission", "Vehicle spec (JSON) for the vehicle.", "file"});
    cli.addOption({"set", "A control of the vehicle, key=value. Repeatable.", "key=value"});
    cli.addOption({"select", "Model Browser node to select, for example motor.", "id"});
    cli.addOption({"tab", "Toolstrip tab to show.", "name"});
    cli.addOption({"centre", "Centre tab to show: Model, Forces, Power Curve, Flight Path or an open study tab, for example Mission.", "name"});
    cli.addOption({"study", "Open a study tab: operating-point, chain-sweep, motor-map, inverter-map, capacity, load-types, mission, bench-campaign or shadow-run (virtual bench).", "name"});
    cli.addOption({"bench", "Bench to preselect in the HARDWARE tab, no connect: serial:<port>[:<baud>] or tcp:<host>:<port>.", "spec"});
    cli.addOption({"bottom", "Bottom dock tab in front: Scopes or Diagnostics.", "tab"});
    cli.addOption({"bench-server", "Run no window, serve a virtual bench on 127.0.0.1:<port> until killed.", "port"});
    cli.addOption({"wire", "Wire mode of --bench-server: ascii (default) or json.", "mode"});
    cli.addOption({"screenshot", "Run headless, save a 1440 x 900 screenshot and exit.", "file"});
    cli.addOption({"size", "Window size of --screenshot, <width>x<height>. Default 1440x900.", "WxH"});
    cli.addOption({"run-seconds", "Simulated seconds to advance before the screenshot, in steps of 0.1 s.", "s"});
    cli.addOption({"selftest", "Run the self-test without a window and exit."});
    cli.process(app);

    if (cli.isSet("selftest")) return runSelfTest();
    if (cli.isSet("bench-server")) {
        bool ok = false;
        const int port = cli.value("bench-server").toInt(&ok);
        if (!ok || port < 0 || port > 65535) return fail("bad --bench-server port");
        const QString wire = cli.isSet("wire") ? cli.value("wire").toLower() : "ascii";
        if (wire != "ascii" && wire != "json") return fail("--wire must be ascii or json");
        BenchServer server(wire == "ascii" ? aether::WireMode::Ascii : aether::WireMode::Json);
        QObject::connect(&server, &BenchServer::message, [](const QString& t) { std::fprintf(stderr, "%s\n", t.toUtf8().constData()); });
        if (!server.listen(static_cast<quint16>(port))) return fail("cannot listen on port " + cli.value("bench-server"));
        return app.exec();
    }

    const bool screenshot = cli.isSet("screenshot");
    MouseBlocker mouseBlocker;
    if (screenshot) app.installEventFilter(&mouseBlocker);
    MainWindow win;
    if (screenshot) win.setWindowFlag(Qt::WindowTransparentForInput);
    win.setPersistLayout(!screenshot);
    Studio studio(win);

    VehicleType type = VehicleType::Multirotor;
    int rotors = win.rotorsSpin()->value();
    if (cli.isSet("vehicle")) {
        const QString v = cli.value("vehicle").toLower();
        if (v == "multirotor") type = VehicleType::Multirotor;
        else if (v == "plane") type = VehicleType::Plane;
        else if (v == "vtol") type = VehicleType::Vtol;
        else return fail("unknown vehicle " + v);
    }
    if (cli.isSet("rotors")) {
        rotors = cli.value("rotors").toInt();
        if (rotors != 4 && rotors != 6 && rotors != 8) return fail("rotors must be 4, 6 or 8");
    }
    // the Studio built the default multirotor already: build again only for another vehicle (one log line per build)
    if ((type != studio.session().vehicleType() || rotors != studio.session().rotors()) && !studio.setVehicle(type, rotors)) return fail("cannot build the vehicle, see the Diagnostic Viewer");
    if (cli.isSet("mission") && !studio.openMission(cli.value("mission"))) return fail("cannot load " + cli.value("mission"));
    for (const QString& kv : cli.values("set")) {
        const int eq = kv.indexOf('=');
        bool ok = false;
        const double value = kv.mid(eq + 1).toDouble(&ok);
        if (eq <= 0 || !ok || !studio.setControl("ctl|" + kv.left(eq), value)) return fail("bad --set " + kv);
    }
    if (cli.isSet("select")) {
        studio.window().selectNode(cli.value("select"));
        if (studio.currentNode() != cli.value("select")) return fail("unknown node " + cli.value("select"));
    }
    if (cli.isSet("bench")) {
        const QString err = studio.hardware()->selectBenchSpec(cli.value("bench"));
        if (!err.isEmpty()) return fail(err);
    }
    if (cli.isSet("study") && !studio.openStudy(cli.value("study"))) return fail("cannot open study " + cli.value("study") + ", see the Diagnostic Viewer");
    if (cli.isSet("tab") && !win.toolstrip()->setCurrentTab(cli.value("tab"))) return fail("unknown toolstrip tab " + cli.value("tab"));
    if (cli.isSet("centre")) {
        QTabWidget* tabs = win.centreTabs();
        int idx = -1;
        for (int i = 0; i < tabs->count(); ++i)
            if (tabs->tabText(i) == cli.value("centre")) idx = i;
        if (idx < 0) return fail("this vehicle has no centre tab " + cli.value("centre"));
        tabs->setCurrentIndex(idx);
    }

    if (!screenshot) win.restoreSavedLayout();
    else {
        int w = 1440, h = 900;
        if (cli.isSet("size") && std::sscanf(cli.value("size").toUtf8().constData(), "%dx%d", &w, &h) != 2) return fail("--size must be <width>x<height>");
        win.resize(w, h);
    }
    win.show();
    if (cli.isSet("bottom") && !win.showBottom(cli.value("bottom"))) return fail("--bottom must be Scopes or Diagnostics");

    if (cli.isSet("run-seconds")) {  // no timer: fixed steps through the same advance() the timer uses
        app.processEvents();
        studio.session().runFor(cli.value("run-seconds").toDouble());
    }
    if (screenshot) {
        for (int i = 0; i < 3; ++i) {
            app.processEvents();
            win.canvas()->fitAll();
        }
        studio.refresh(true);
        app.processEvents();
        return win.grab().save(cli.value("screenshot")) ? 0 : 1;
    }
    QTimer::singleShot(0, win.canvas(), &BlockCanvas::fitAll);
    return app.exec();
}
