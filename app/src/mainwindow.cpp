#include "mainwindow.hpp"

#include "blockcanvas.hpp"
#include "diagnosticviewer.hpp"
#include "propertyinspector.hpp"
#include "scopewidget.hpp"
#include "toolstrip.hpp"

#include <QAction>
#include <QApplication>
#include <QComboBox>
#include <QDockWidget>
#include <QDoubleSpinBox>
#include "jogbutton.hpp"
#include <QAbstractItemView>
#include <QHBoxLayout>
#include <QPushButton>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QSettings>
#include <QSpinBox>
#include <QStatusBar>
#include <QTabWidget>
#include <QTreeWidget>
#include <QVBoxLayout>
#include <cmath>
#include <limits>

namespace {
QIcon icon(const QString& name) { return QIcon(":/icons/" + name + ".svg"); }
constexpr int kNodeId = Qt::UserRole;
}  // namespace

MainWindow::MainWindow(QWidget* parent) : QMainWindow(parent)
{
    setWindowTitle("AETHER Studio");
    setWindowIcon(QIcon(":/app_icon.svg"));
    setDockNestingEnabled(false);
    setCorner(Qt::BottomLeftCorner, Qt::LeftDockWidgetArea);
    setCorner(Qt::BottomRightCorner, Qt::RightDockWidgetArea);

    canvas_ = new BlockCanvas;
    centre_ = new QTabWidget;
    centre_->setDocumentMode(true);
    centre_->addTab(canvas_, "Model");
    setCentralWidget(centre_);

    buildDocks();
    createActions();

    auto* top = new QWidget;
    auto* v = new QVBoxLayout(top);
    v->setContentsMargins(0, 0, 0, 0);
    v->setSpacing(0);
    auto* bar = new QMenuBar;
    v->addWidget(bar);
    toolstrip_ = new Toolstrip;
    v->addWidget(toolstrip_);
    setMenuWidget(top);
    buildToolstrip();
    buildMenus();

    // status bar
    stateLabel_ = new QLabel("Ready");
    timeLabel_ = new QLabel;
    socLabel_ = new QLabel;
    enduranceLabel_ = new QLabel;
    benchLabel_ = new QLabel("Bench: not connected");
    for (QLabel* l : {benchLabel_, stateLabel_, timeLabel_, socLabel_, enduranceLabel_}) l->setContentsMargins(6, 0, 6, 0);
    stateLabel_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);  // its text never widens the status bar
    stateLabel_->installEventFilter(this);
    for (QLabel* l : {timeLabel_, socLabel_, enduranceLabel_}) l->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    timeLabel_->setMinimumWidth(100);
    socLabel_->setMinimumWidth(90);
    enduranceLabel_->setMinimumWidth(170);
    statusBar()->setSizeGripEnabled(false);
    statusBar()->setStyleSheet("QStatusBar::item{border:0;} QStatusBar{border-top:1px solid #c8c8c8;}");
    statusBar()->addWidget(stateLabel_, 1);
    statusBar()->addPermanentWidget(benchLabel_);
    statusBar()->addPermanentWidget(timeLabel_);
    statusBar()->addPermanentWidget(socLabel_);
    statusBar()->addPermanentWidget(enduranceLabel_);
    setSimTime(0);
    setTelemetry(0, 1, std::numeric_limits<double>::quiet_NaN());
    setRunState(RunState::Ready);

    // browser and canvas selection stay in sync
    connect(tree_, &QTreeWidget::currentItemChanged, this, [this](QTreeWidgetItem* it) {
        if (!it || syncing_) return;
        const QString id = it->data(0, kNodeId).toString();
        syncing_ = true;
        canvas_->selectBlock(id);
        syncing_ = false;
        emit nodeSelected(id);
    });
    connect(canvas_, &BlockCanvas::blockSelected, this, [this](const QString& id) {
        if (syncing_) return;
        syncing_ = true;
        if (QTreeWidgetItem* it = nodes_.value(id)) tree_->setCurrentItem(it);
        syncing_ = false;
        emit nodeSelected(id);
    });

    applyDefaultLayout();
}

double MainWindow::speedFactor() const { return speed_->currentData().toDouble(); }

void MainWindow::buildDocks()
{
    tree_ = new QTreeWidget;
    tree_->setHeaderHidden(true);
    tree_->setFrameShape(QFrame::NoFrame);
    tree_->setIndentation(14);
    tree_->setUniformRowHeights(true);
    browserDock_ = new QDockWidget("Model Browser", this);
    browserDock_->setObjectName("dockBrowser");
    browserDock_->setWidget(tree_);

    inspector_ = new PropertyInspector;
    inspectorDock_ = new QDockWidget("Property Inspector", this);
    inspectorDock_->setObjectName("dockInspector");
    inspectorDock_->setWidget(inspector_);

    scopePanel_ = new ScopePanel;
    scopesDock_ = new QDockWidget("Scopes", this);
    scopesDock_->setObjectName("dockScopes");
    scopesDock_->setWidget(scopePanel_);

    connect(scopesDock_, &QDockWidget::visibilityChanged, this, [this](bool visible) {
        if (visible) scopesHiddenByStudy_ = false;  // shown again, by the user or by us
    });

    diag_ = new DiagnosticViewer;
    diagDock_ = new QDockWidget("Diagnostic Viewer", this);
    diagDock_->setObjectName("dockDiagnostics");
    diagDock_->setWidget(diag_);
}

void MainWindow::applyDefaultLayout()
{
    for (QDockWidget* d : {browserDock_, inspectorDock_, scopesDock_, diagDock_}) {
        d->setFloating(false);
        removeDockWidget(d);
    }
    addDockWidget(Qt::LeftDockWidgetArea, browserDock_);
    addDockWidget(Qt::RightDockWidgetArea, inspectorDock_);
    addDockWidget(Qt::BottomDockWidgetArea, scopesDock_);
    addDockWidget(Qt::BottomDockWidgetArea, diagDock_);
    tabifyDockWidget(scopesDock_, diagDock_);
    for (QDockWidget* d : {browserDock_, inspectorDock_, scopesDock_, diagDock_}) d->show();
    scopesDock_->raise();
    resizeDocks({browserDock_, inspectorDock_}, {200, 280}, Qt::Horizontal);
    resizeDocks({scopesDock_}, {340}, Qt::Vertical);
}

void MainWindow::resetLayout() { applyDefaultLayout(); }

void MainWindow::restoreSavedLayout()
{
    QSettings s;
    if (s.contains("geometry")) restoreGeometry(s.value("geometry").toByteArray());
    if (s.contains("state")) restoreState(s.value("state").toByteArray(), 1);
}

void MainWindow::closeEvent(QCloseEvent* e)
{
    if (persist_) {
        QSettings s;
        s.setValue("geometry", saveGeometry());
        s.setValue("state", saveState(1));
    }
    QMainWindow::closeEvent(e);
}

void MainWindow::createActions()
{
    auto mk = [this](const QString& text, const QString& ic, bool enabled, const QKeySequence& ks = {}) {
        auto* a = new QAction(icon(ic), text, this);
        a->setEnabled(enabled);
        if (!ks.isEmpty()) a->setShortcut(ks);
        return a;
    };
    Actions& a = act_;
    a.openMission = mk("Open Mission", "open", true, QKeySequence::Open);
    a.save = mk("Save", "save", true, QKeySequence::Save);
    a.exit = new QAction("Exit", this);
    a.exit->setShortcut(QKeySequence::Quit);
    a.run = mk("Run", "run", true, Qt::Key_F5);
    a.pause = mk("Pause", "pause", false, Qt::Key_F6);
    a.step = mk("Step", "step", true, Qt::Key_F10);
    a.reset = mk("Reset", "reset", false, Qt::CTRL | Qt::Key_R);
    a.launch = mk("Launch", "launch", false);
    a.scopes = mk("Scopes", "scopes", true);
    a.diagnostics = mk("Diagnostics", "diagnostics", true);
    a.fitView = mk("Fit View", "fit", true, Qt::CTRL | Qt::Key_0);
    a.zoomIn = mk("Zoom In", "zoom_in", true, QKeySequence::ZoomIn);
    a.zoomOut = mk("Zoom Out", "zoom_out", true, QKeySequence::ZoomOut);
    a.signalValues = mk("Signal Values", "values", true);
    a.signalValues->setCheckable(true);
    a.signalValues->setChecked(true);
    a.connectHw = mk("Connect", "connect", true);
    a.disconnectHw = mk("Disconnect", "disconnect", false);
    a.shadowRun = mk("Shadow Run", "shadow", false);
    a.stopShadow = mk("Stop", "stop", false);
    a.operatingPoint = mk("Operating Point", "operating_point", true);
    a.sweep = mk("Chain Sweep", "sweep", true);
    a.motorMap = mk("Motor Map", "motor_map", true);
    a.inverterMap = mk("Inverter Map", "inverter_map", true);
    a.capacity = mk("Capacity", "capacity", true);
    a.loadTypes = mk("Load Types", "load_types", true);
    a.runMission = mk("Run Mission", "mission", true);
    a.validate = mk("Bench Campaign", "validate", true);
    a.openReport = mk("Open Report", "report", true);
    a.resetLayout = mk("Reset Layout", "reset_layout", true);
    a.clearDiagnostics = new QAction("Clear Diagnostics", this);
    a.clearScopes = new QAction("Clear Scopes", this);
    a.about = new QAction("About AETHER Studio", this);

    a.toggleBrowser = browserDock_->toggleViewAction();
    a.toggleBrowser->setIcon(icon("dock_browser"));
    a.toggleInspector = inspectorDock_->toggleViewAction();
    a.toggleInspector->setIcon(icon("dock_inspector"));
    a.toggleScopes = scopesDock_->toggleViewAction();
    a.toggleScopes->setIcon(icon("scopes"));
    a.toggleDiagnostics = diagDock_->toggleViewAction();
    a.toggleDiagnostics->setIcon(icon("diagnostics"));

    // behaviour that lives in the shell
    connect(a.exit, &QAction::triggered, this, &QWidget::close);
    connect(a.scopes, &QAction::triggered, this, [this] {
        scopesDock_->show();
        scopesDock_->raise();
    });
    connect(a.diagnostics, &QAction::triggered, this, [this] {
        diagDock_->show();
        diagDock_->raise();
    });
    connect(a.fitView, &QAction::triggered, canvas_, &BlockCanvas::fitAll);
    connect(a.zoomIn, &QAction::triggered, canvas_, &BlockCanvas::zoomIn);
    connect(a.zoomOut, &QAction::triggered, canvas_, &BlockCanvas::zoomOut);
    connect(a.signalValues, &QAction::toggled, canvas_, &BlockCanvas::setSignalValuesVisible);
    connect(a.resetLayout, &QAction::triggered, this, &MainWindow::resetLayout);
    connect(a.clearDiagnostics, &QAction::triggered, diag_, &QTreeWidget::clear);
    connect(a.clearScopes, &QAction::triggered, scopePanel_, &ScopePanel::clearAll);
    connect(a.about, &QAction::triggered, this, [this] {
        QMessageBox::about(this, "About AETHER Studio",
                           "AETHER Studio\nVersion " AETHER_STUDIO_VERSION "\nMIT licence");
    });
}

void MainWindow::buildToolstrip()
{
    const Actions& a = act_;

    vehicle_ = new QComboBox;
    vehicle_->addItems({"Multirotor", "Fixed wing", "VTOL"});
    vehicle_->setFixedWidth(112);
    rotors_ = new QSpinBox;
    rotors_->setRange(4, 8);
    rotors_->setSingleStep(2);
    rotors_->setValue(4);
    rotors_->setFixedWidth(56);
    speed_ = new QComboBox;
    for (double f : {0.5, 1.0, 2.0, 5.0, 10.0}) speed_->addItem(QString::number(f) + "x", f);
    speed_->setCurrentIndex(1);
    speed_->setFixedWidth(64);

    ToolstripPage* p = toolstrip_->addTab("Simulation");
    p->beginSection("File");
    p->addButton(a.openMission);
    p->addButton(a.save);
    p->beginSection("Vehicle");
    p->addForm({{"Type", vehicle_}, {"Rotors", rotors_}});
    p->beginSection("Simulate");
    p->addButton(a.run);
    p->addButton(a.pause);
    p->addButton(a.step);
    p->addButton(a.reset);
    p->addButton(a.launch);
    p->addForm({{"Speed", speed_}});
    p->beginSection("Review");
    p->addButton(a.scopes);
    p->addButton(a.diagnostics);

    p = toolstrip_->addTab("Model");
    p->beginSection("Navigate");
    p->addButton(a.fitView);
    p->addButton(a.zoomIn);
    p->addButton(a.zoomOut);
    p->beginSection("Display");
    p->addButton(a.signalValues);

    bench_ = new QComboBox;
    bench_->addItems({"Virtual bench", "TCP bench", "Serial bench"});
    bench_->setFixedWidth(112);
    wire_ = new QComboBox;
    wire_->addItems({"ASCII", "JSON"});
    wire_->setFixedWidth(112);
    host_ = new QLineEdit("127.0.0.1");
    host_->setFixedWidth(104);
    port_ = new QSpinBox;
    port_->setRange(1, 65535);
    port_->setValue(8888);
    port_->setButtonSymbols(QAbstractSpinBox::NoButtons);
    port_->setFixedWidth(104);

    p = toolstrip_->addTab("Hardware");
    p->beginSection("Bench");
    serialPort_ = new QComboBox;
    serialPort_->setFixedWidth(250);
    serialPort_->view()->setMinimumWidth(340);  // the open list shows the whole description
    serialPort_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    refresh_ = new QPushButton("Refresh");
    refresh_->setFixedSize(56, 22);
    baud_ = new QComboBox;
    for (int b : {115200, 57600, 230400}) baud_->addItem(QString::number(b), b);
    baud_->setFixedWidth(112);
    auto* portRow = new QWidget;
    auto* portLay = new QHBoxLayout(portRow);
    portLay->setContentsMargins(0, 0, 0, 0);
    portLay->setSpacing(4);
    portLay->addWidget(serialPort_);
    portLay->addWidget(refresh_);
    p->addForm({{"Bench", bench_}, {"Wire", wire_}});
    tcpForm_ = p->addForm({{"Host", host_}, {"Port", port_}});
    serialForm_ = p->addForm({{"Port", portRow}, {"Baud", baud_}});
    serialForm_->hide();
    p->addButton(a.connectHw);
    p->addButton(a.disconnectHw);
    p->beginSection("Run");
    p->addButton(a.shadowRun);
    p->addButton(a.stopShadow);
    jogSpin_ = new QDoubleSpinBox;
    jogSpin_->setRange(0.0, 0.25);  // the maximum follows the throttle ceiling
    jogSpin_->setSingleStep(0.01);
    jogSpin_->setLocale(QLocale::c());  // a point, like every number of the program
    jogSpin_->setDecimals(2);
    jogSpin_->setValue(0.0);
    jogSpin_->setFixedWidth(64);
    jogButton_ = new JogButton("Jog");
    jogButton_->setFixedSize(64, 22);
    p->addForm({{"Jog throttle", jogSpin_}, {"Jog", jogButton_}});

    p = toolstrip_->addTab("Analysis");
    p->beginSection("Studies");
    p->addButton(a.operatingPoint);
    p->addButton(a.sweep);
    p->addButton(a.motorMap);
    p->addButton(a.inverterMap);
    p->addButton(a.capacity);
    p->addButton(a.loadTypes);
    p->beginSection("Mission");
    p->addButton(a.runMission);
    p->beginSection("Validation");
    p->addButton(a.validate);
    p->addButton(a.openReport);

    p = toolstrip_->addTab("View");
    p->beginSection("Panels");
    p->addButton(a.toggleBrowser);
    p->addButton(a.toggleInspector);
    p->addButton(a.toggleScopes);
    p->addButton(a.toggleDiagnostics);
    p->beginSection("Layout");
    p->addButton(a.resetLayout);
}

void MainWindow::buildMenus()
{
    const Actions& a = act_;
    auto* bar = menuWidget()->findChild<QMenuBar*>();
    QMenu* m = bar->addMenu("File");
    m->addActions({a.openMission, a.save});
    m->addSeparator();
    m->addAction(a.exit);

    m = bar->addMenu("Edit");
    m->addActions({a.clearDiagnostics, a.clearScopes});

    m = bar->addMenu("View");
    m->addActions({a.fitView, a.zoomIn, a.zoomOut, a.signalValues});
    m->addSeparator();
    m->addActions({a.toggleBrowser, a.toggleInspector, a.toggleScopes, a.toggleDiagnostics});
    m->addSeparator();
    m->addAction(a.resetLayout);

    m = bar->addMenu("Simulation");
    m->addActions({a.run, a.pause, a.step, a.reset});
    m->addSeparator();
    m->addActions({a.operatingPoint, a.sweep, a.motorMap, a.inverterMap, a.capacity, a.loadTypes, a.runMission, a.validate, a.openReport});
    m->addSeparator();
    m->addActions({a.connectHw, a.disconnectHw, a.shadowRun, a.stopShadow});

    m = bar->addMenu("Help");
    m->addAction(a.about);
    m->addAction("About Qt", qApp, &QApplication::aboutQt);
}

void MainWindow::addModelNode(const QString& id, const QString& label, const QString& parentId)
{
    QTreeWidgetItem* parent = nodes_.value(parentId);
    auto* it = parent ? new QTreeWidgetItem(parent) : new QTreeWidgetItem(tree_);
    it->setText(0, label);
    it->setData(0, kNodeId, id);
    nodes_.insert(id, it);
    if (parent) parent->setExpanded(true);
}

void MainWindow::selectNode(const QString& id)
{
    QTreeWidgetItem* it = nodes_.value(id);
    if (!it) return;
    if (tree_->currentItem() == it)
        emit nodeSelected(id);
    else
        tree_->setCurrentItem(it);
}

void MainWindow::setRunState(RunState s)
{
    state_ = s;
    updateStateLabel();
    act_.run->setEnabled(s != RunState::Running);
    act_.pause->setEnabled(s == RunState::Running);
    act_.reset->setEnabled(s != RunState::Ready);
    act_.step->setEnabled(s != RunState::Running);
}

void MainWindow::setSimTime(double seconds) { timeLabel_->setText(QString("T = %1 s").arg(seconds, 0, 'f', 2)); }

void MainWindow::updateStateLabel()
{
    static const char* const names[] = {"Ready", "Running", "Paused"};
    const QString base = QString(names[static_cast<int>(state_)]) + (simStatus_.isEmpty() ? "" : "  |  " + simStatus_);
    QString text = base;
    if (!warnings_.isEmpty()) {
        const QString sep = "  |  ";
        const QFontMetrics fm(stateLabel_->font());
        // before the first layout the label has no width yet: show them all, the resize event fits them
        const int room = stateLabel_->isVisible() && stateLabel_->width() > 50
                             ? stateLabel_->width() - 12 - fm.horizontalAdvance(base + sep)
                             : 1 << 20;
        text += sep + warningsText(warnings_, fm, room);
    }
    if (text != stateLabel_->text()) stateLabel_->setText(text);
}

void MainWindow::setWarnings(const QStringList& warnings)
{
    warnings_ = warnings;
    updateStateLabel();
}

QString MainWindow::statusText() const { return stateLabel_->text(); }

QString MainWindow::warningsText(const QStringList& warnings, const QFontMetrics& fm, int room)
{
    if (warnings.isEmpty()) return {};
    const QString all = warnings.join(", ");
    if (fm.horizontalAdvance(all) <= room) return all;
    if (warnings.size() > 1) {
        const QString first = warnings.first() + QString(" +%1 more").arg(warnings.size() - 1);
        if (fm.horizontalAdvance(first) <= room) return first;
    }
    return warnings.size() == 1 ? QString("1 warning") : QString("%1 warnings").arg(warnings.size());
}

bool MainWindow::eventFilter(QObject* o, QEvent* e)
{
    if (o == stateLabel_ && e->type() == QEvent::Resize) updateStateLabel();
    return QMainWindow::eventFilter(o, e);
}

bool MainWindow::showBottom(const QString& name)
{
    QDockWidget* d = name.compare("Scopes", Qt::CaseInsensitive) == 0        ? scopesDock_
                     : name.compare("Diagnostics", Qt::CaseInsensitive) == 0 ? diagDock_
                                                                             : nullptr;
    if (!d) return false;
    if (d == scopesDock_) scopesHiddenByStudy_ = false;
    d->show();
    d->raise();
    return true;
}

void MainWindow::setSimStatus(const QString& text)
{
    simStatus_ = text;
    updateStateLabel();
}

void MainWindow::setTelemetry(double seconds, double soc, double enduranceSeconds)
{
    setSimTime(seconds);
    socLabel_->setText(QString("SOC %1 %").arg(soc * 100, 0, 'f', 1));
    enduranceLabel_->setText(std::isfinite(enduranceSeconds)
                                 ? QString("Endurance %1 min").arg(enduranceSeconds / 60.0, 0, 'f', 1)
                                 : QString("Endurance --"));
}

void MainWindow::setBenchStatus(const QString& text) { benchLabel_->setText(text); }

QString MainWindow::benchStatusText() const { return benchLabel_->text(); }

// The live scopes need about 340 px, a study tab needs the height: only the Diagnostic Viewer stays (the Scopes button brings the other back).
void MainWindow::shrinkBottomDocks()
{
    scopesHiddenByStudy_ = scopesHiddenByStudy_ || !scopesDock_->isHidden();  // a dock the user closed stays closed
    scopesDock_->hide();
    diagDock_->show();
    diagDock_->raise();
    resizeDocks({diagDock_}, {100}, Qt::Vertical);
}

void MainWindow::restoreScopesAfterStudy()
{
    if (!scopesHiddenByStudy_) return;
    scopesHiddenByStudy_ = false;
    scopesDock_->show();
    scopesDock_->raise();
}

void MainWindow::setSpecTitle(const QString& title)
{
    setWindowTitle(title.isEmpty() ? "AETHER Studio" : "AETHER Studio - " + title);
}

void MainWindow::clearModelNodes()
{
    tree_->clear();
    nodes_.clear();
}
