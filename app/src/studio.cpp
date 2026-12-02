#include "studio.hpp"

#include "analysiscontroller.hpp"
#include "blockcanvas.hpp"
#include "diagnosticviewer.hpp"
#include "forcediagram.hpp"
#include "hardwarecontroller.hpp"
#include "mainwindow.hpp"
#include "paramtable.hpp"
#include "paths.hpp"
#include "plotwidget.hpp"
#include "propertyinspector.hpp"
#include "scopewidget.hpp"
#include "studytab.hpp"
#include "theme.hpp"

#include <QAbstractButton>
#include <QAction>
#include <QComboBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QPainter>
#include <QSpinBox>
#include <QTabBar>
#include <QTabWidget>
#include <QTimer>
#include <QTreeWidget>
#include <algorithm>
#include <cmath>

namespace {
const char* typeName(VehicleType t)
{
    switch (t) {
    case VehicleType::Multirotor: return "multirotor";
    case VehicleType::Plane: return "fixed wing";
    case VehicleType::Vtol: return "VTOL";
    }
    return "";
}

// Raised while the code itself moves tabs: currentChanged is then not the user switching tabs.
struct Quiet {
    int& n;
    explicit Quiet(int& v) : n(v) { ++n; }
    ~Quiet() { --n; }
};

// The close button of a study tab: a plain dark grey x, the accent colour under the mouse, the same everywhere.
class TabClose : public QAbstractButton {
public:
    explicit TabClose(QWidget* parent = nullptr) : QAbstractButton(parent)
    {
        setFixedSize(16, 16);
        setFocusPolicy(Qt::NoFocus);
        setCursor(Qt::ArrowCursor);
        setAttribute(Qt::WA_Hover);
        setToolTip("Close this tab");
    }

protected:
    void paintEvent(QPaintEvent*) override
    {
        QPainter p(this);
        p.setPen(QPen(underMouse() ? theme::accent : QColor("#555555"), 1.5, Qt::SolidLine, Qt::FlatCap));
        p.drawLine(QPointF(4.5, 4.5), QPointF(11.5, 11.5));
        p.drawLine(QPointF(11.5, 4.5), QPointF(4.5, 11.5));
    }
    void enterEvent(QEnterEvent*) override { update(); }
    void leaveEvent(QEvent*) override { update(); }
};
}  // namespace

Studio::Studio(MainWindow& win, QObject* parent)
    : QObject(parent), win_(win), session_(this), forces_(new ForceDiagram), curve_(new PlotWidget("Pack power and drag power against airspeed")),
      path_(new PlotWidget("Flight path"))
{
    curve_->setAxisTitles("Airspeed (m/s)", "Power (W)");
    path_->setAxisTitles("Distance flown (m)", "Altitude (m)");
    const MainWindow::Actions& a = win_.actions();

    connect(a.run, &QAction::triggered, &session_, &Session::start);
    connect(a.pause, &QAction::triggered, &session_, &Session::pause);
    connect(a.step, &QAction::triggered, &session_, &Session::stepOnce);
    connect(a.reset, &QAction::triggered, &session_, &Session::reset);
    connect(a.launch, &QAction::triggered, &session_, &Session::launch);
    connect(a.openMission, &QAction::triggered, this, &Studio::openMissionDialog);
    connect(a.save, &QAction::triggered, this, &Studio::saveMissionDialog);
    connect(a.clearScopes, &QAction::triggered, this, [this] { lastSampleT_ = -1; });
    connect(win_.speedCombo(), &QComboBox::currentIndexChanged, this, [this] { session_.setSpeed(win_.speedFactor()); });
    connect(win_.vehicleCombo(), &QComboBox::currentIndexChanged, this, &Studio::chooseVehicleFromToolstrip);
    connect(win_.rotorsSpin(), &QSpinBox::valueChanged, this, &Studio::chooseVehicleFromToolstrip);
    connect(&win_, &MainWindow::nodeSelected, this, &Studio::showNode);
    connect(win_.inspector(), &PropertyInspector::paramChanged, this, &Studio::onParam);
    connect(&session_, &Session::message, this, &Studio::log);
    connect(&session_, &Session::runChanged, this, &Studio::onRunChanged);
    connect(&session_, &Session::ticked, this, [this] { refresh(false); });
    connect(&session_, &Session::modelRebuilt, this, &Studio::rebuildViews);
    connect(&session_, &Session::modelReset, this, [this] {
        win_.scopes()->clearAll();
        lastSampleT_ = -1;
        samples_ = 0;
        activeWarnings_.clear();
        rebuildTabs();
        refresh(true);
    });

    win_.centreTabs()->setTabsClosable(true);
    connect(win_.centreTabs(), &QTabWidget::currentChanged, this, [this](int i) {
        if (quietTabs_ == 0 && i >= 0 && !qobject_cast<StudyTab*>(win_.centreTabs()->widget(i))) win_.restoreScopesAfterStudy();
    });
    connect(win_.centreTabs(), &QTabWidget::tabCloseRequested, this, [this](int i) {
        QWidget* w = win_.centreTabs()->widget(i);
        if (!qobject_cast<StudyTab*>(w)) return;
        win_.centreTabs()->removeTab(i);
        delete w;
    });
    hardware_ = std::make_unique<HardwareController>(*this);
    analysis_ = std::make_unique<AnalysisController>(*this);

    session_.setSpeed(win_.speedFactor());
    liveClock_.start();
    log(DiagnosticViewer::Info, "AETHER Studio started");
    setVehicle(VehicleType::Multirotor, win_.rotorsSpin()->value());
}

Studio::~Studio() = default;

void Studio::fixCloseButtons()
{
    QTabWidget* tabs = win_.centreTabs();
    for (int i = 0; i < tabs->count(); ++i) {
        if (!qobject_cast<StudyTab*>(tabs->widget(i))) {
            tabs->tabBar()->setTabButton(i, QTabBar::RightSide, nullptr);
        } else if (!dynamic_cast<TabClose*>(tabs->tabBar()->tabButton(i, QTabBar::RightSide))) {
            auto* b = new TabClose;
            connect(b, &QAbstractButton::clicked, this, [this, b] {
                QTabBar* bar = win_.centreTabs()->tabBar();
                for (int k = 0; k < bar->count(); ++k)
                    if (bar->tabButton(k, QTabBar::RightSide) == b) {
                        emit win_.centreTabs()->tabCloseRequested(k);
                        return;
                    }
            });
            tabs->tabBar()->setTabButton(i, QTabBar::RightSide, b);
        }
    }
}

bool Studio::showStudy(const StudyResult& r, bool activate)
{
    Quiet quiet(quietTabs_);
    QTabWidget* tabs = win_.centreTabs();
    int idx = -1;
    for (int i = 1; i < tabs->count(); ++i)
        if (qobject_cast<StudyTab*>(tabs->widget(i)) && tabs->tabText(i) == r.name) idx = i;
    if (!r.ok) {
        log(DiagnosticViewer::Error, QString("%1 cannot run: %2").arg(r.name, r.error));
        if (idx >= 0) {
            QWidget* old = tabs->widget(idx);
            tabs->removeTab(idx);
            delete old;
        }
        return false;
    }
    auto* tab = new StudyTab(r);
    if (idx >= 0) {
        QWidget* old = tabs->widget(idx);
        tabs->removeTab(idx);
        delete old;
        tabs->insertTab(idx, tab, r.name);
    } else {
        idx = tabs->addTab(tab, r.name);
        win_.shrinkBottomDocks();
    }
    fixCloseButtons();
    if (activate) tabs->setCurrentIndex(idx);
    return true;
}

bool Studio::openStudy(const QString& name)
{
    if (name == "shadow-run") return hardware_->shadowOnVirtualBench();
    return analysis_->run(name);
}

void Studio::log(int severity, const QString& text)
{
    win_.diagnostics()->log(static_cast<DiagnosticViewer::Severity>(severity), text);
}

bool Studio::setVehicle(VehicleType t, int rotors)
{
    QString err;
    const bool ok = session_.selectVehicle(t, rotors, &err);
    if (ok) {
        specName_ = paths::demoSpecName(t);
        win_.setSpecTitle(session_.model()->title().isEmpty() ? specName_ : session_.model()->title());
        log(DiagnosticViewer::Info, QString("Vehicle: %1, spec %2").arg(typeName(t), specName_));
    } else {
        log(DiagnosticViewer::Error, QString("Cannot build the %1: %2").arg(typeName(t), err));
    }
    return ok;
}

bool Studio::openMission(const QString& path)
{
    QString err;
    if (!session_.loadSpecFile(path, &err)) {
        log(DiagnosticViewer::Error, QString("Cannot build a %1 from %2: %3. The running model is unchanged.")
                                         .arg(typeName(session_.vehicleType()), QFileInfo(path).fileName(), err));
        return false;
    }
    specName_ = QFileInfo(path).fileName();
    win_.setSpecTitle(session_.model()->title().isEmpty() ? specName_ : session_.model()->title());
    log(DiagnosticViewer::Info, "Mission loaded: " + specName_);
    return true;
}

bool Studio::saveMission(const QString& path)
{
    QString err;
    if (!session_.saveSpecFile(path, &err)) {
        log(DiagnosticViewer::Error, "Cannot save: " + err);
        return false;
    }
    log(DiagnosticViewer::Info, "Spec saved: " + QFileInfo(path).fileName());
    return true;
}

void Studio::openMissionDialog()
{
    const QString f = QFileDialog::getOpenFileName(&win_, "Open Mission", paths::missionsDir(), "Vehicle spec (*.json)");
    if (!f.isEmpty()) openMission(f);
}

void Studio::saveMissionDialog()
{
    const QString f = QFileDialog::getSaveFileName(&win_, "Save", paths::missionsDir() + "/" + specName_, "Vehicle spec (*.json)");
    if (!f.isEmpty()) saveMission(f);
}

void Studio::chooseVehicleFromToolstrip()
{
    if (building_) return;
    const auto t = static_cast<VehicleType>(win_.vehicleCombo()->currentIndex());
    if (t == session_.vehicleType() && (t != VehicleType::Multirotor || win_.rotorsSpin()->value() == session_.rotors()))
        return;
    if (!setVehicle(t, win_.rotorsSpin()->value())) {  // keep the toolstrip in step with the model that stays
        building_ = true;
        win_.vehicleCombo()->setCurrentIndex(static_cast<int>(session_.vehicleType()));
        win_.rotorsSpin()->setValue(session_.rotors());
        building_ = false;
    }
}

bool Studio::setControl(const QString& key, double value)
{
    const bool ok = session_.setControl(key, value);
    if (ok) {
        win_.inspector()->setValue(key.startsWith("ctl|") ? key : "ctl|" + key, session_.model()->controlValues().value(key.mid(key.startsWith("ctl|") ? 4 : 0)));
        refresh(false);
    }
    return ok;
}

bool Studio::editSpec(const QString& block, const QString& key, double value)
{
    QString err;
    if (!session_.editSpec(block, key, value, &err)) {
        log(DiagnosticViewer::Error, QString("Parameter %1.%2 rejected: %3. The running model is unchanged.").arg(block, key, err));
        showNode(node_);  // back to the values of the model that stays
        return false;
    }
    log(DiagnosticViewer::Info, QString("Model rebuilt: %1.%2 = %3 (controls kept, pack full again)").arg(block, key).arg(value));
    return true;
}

void Studio::onParam(const QString& key, double value)
{
    QString block, name;
    if (paramtable::splitSpecKey(key, block, name)) {
        // The inspector is still inside its own edit signal: rebuild after it has returned.
        QTimer::singleShot(0, this, [this, block, name, value] { editSpec(block, name, value); });
    } else if (key.startsWith("ctl|")) {
        setControl(key, value);
    } else if (key.startsWith("shd|")) {
        if (!hardware_->setParam(key, value)) {
            log(DiagnosticViewer::Warning, "Shadow run options cannot change during a run");
            showNode(node_);
        }
    }
}

void Studio::onRunChanged(Session::Run r)
{
    win_.setRunState(r == Session::Run::Ready ? MainWindow::RunState::Ready
                     : r == Session::Run::Running ? MainWindow::RunState::Running
                                                  : MainWindow::RunState::Paused);
    refresh(false);
}

// ------------------------------------------------------------------------------ views
void Studio::rebuildViews()
{
    VehicleModel* m = session_.model();
    const Layout& L = m->layout();
    const QString keep = node_;
    building_ = true;

    BlockCanvas* c = win_.canvas();
    c->clear();
    win_.clearModelNodes();
    for (const BlockDef& b : L.blocks) c->addBlock(b.id, b.name, b.kind, b.pos, vm::blockSize());
    for (const WireDef& w : L.wires) c->addWire(w.id, w.from, w.to);
    for (const NodeDef& n : L.nodes) win_.addModelNode(n.id, n.label, n.parent);
    win_.addModelNode("bench", "Bench");  // the shadow run options, not a block of the vehicle
    win_.modelBrowser()->expandAll();

    ScopePanel* sp = win_.scopes();
    sp->removeAll();
    for (const ScopeDef& d : L.scopes) {
        ScopeWidget* s = sp->addScope(d.title, d.unit);
        for (const QString& name : d.series) s->addSeries(name);
    }
    lastSampleT_ = -1;
    samples_ = 0;
    activeWarnings_.clear();

    QSignalBlocker b1(win_.vehicleCombo()), b2(win_.rotorsSpin());
    win_.vehicleCombo()->setCurrentIndex(static_cast<int>(m->type()));
    win_.rotorsSpin()->setValue(session_.rotors());
    win_.rotorsSpin()->setEnabled(m->type() == VehicleType::Multirotor);
    win_.actions().launch->setEnabled(m->canLaunch());
    win_.setSpecTitle(m->title().isEmpty() ? specName_ : m->title());

    rebuildTabs();
    building_ = false;
    bool known = false;
    for (const NodeDef& n : L.nodes) known = known || n.id == keep;
    known = known || keep == "bench";
    node_.clear();
    win_.selectNode(known ? keep : "vehicle");
    QTimer::singleShot(0, c, &BlockCanvas::fitAll);
    refresh(true);
}

// Tabs that do not apply to the vehicle are removed. Study tabs stay where they are.
void Studio::rebuildTabs()
{
    Quiet quiet(quietTabs_);
    QTabWidget* tabs = win_.centreTabs();
    const QString current = tabs->tabText(tabs->currentIndex());
    for (QWidget* w : {static_cast<QWidget*>(forces_), static_cast<QWidget*>(curve_), static_cast<QWidget*>(path_)}) {
        const int i = tabs->indexOf(w);
        if (i >= 0) tabs->removeTab(i);
    }
    int at = 1;
    tabs->insertTab(at++, forces_, "Forces");
    const VehicleType t = session_.vehicleType();
    if (t == VehicleType::Plane) {
        curve_->clearAll();
        tabs->insertTab(at++, curve_, "Power Curve");
    }
    if (t == VehicleType::Vtol) {
        path_->clearAll();
        path_->addSeries("Altitude");
        tabs->insertTab(at++, path_, "Flight Path");
    }
    fixCloseButtons();
    for (int i = 0; i < tabs->count(); ++i)
        if (tabs->tabText(i) == current) tabs->setCurrentIndex(i);
}

void Studio::showNode(const QString& id)
{
    VehicleModel* m = session_.model();
    if (!m || id.isEmpty()) return;
    node_ = id;
    if (id == "bench") {
        win_.inspector()->setObject("Bench: shadow run", hardware_->params());
        return;
    }
    QVector<Param> ps;
    const QStringList hidden = m->controlledSpecKeys();
    for (const auto& blk : m->specBlocks(id))
        for (const Param& p : paramtable::specParams(session_.spec(), blk.first, blk.second)) {
            QString b, k;
            paramtable::splitSpecKey(p.key, b, k);
            if (!hidden.contains(b + "|" + k)) ps.push_back(p);
        }
    ps += m->controls(id);
    ps += m->live(id);
    win_.inspector()->setObject(m->nodeTitle(id), ps);
}

void Studio::updateWarnings()
{
    VehicleModel* m = session_.model();
    QSet<QString> now;
    QHash<QString, bool> faults;
    for (const BlockDef& b : m->layout().blocks) faults.insert(b.id, false);
    for (const Warning& w : m->warnings()) {
        now.insert(w.text);
        faults[w.block] = true;
        // a status that ends the flight is logged by the session as an Error: not twice
        if (!activeWarnings_.contains(w.text) && w.text != m->reason())
            log(DiagnosticViewer::Warning, w.text + " (" + m->nodeTitle(w.block) + ")");
    }
    for (const QString& t : activeWarnings_)
        if (!now.contains(t)) log(DiagnosticViewer::Info, "Cleared: " + t);
    activeWarnings_ = now;
    for (auto it = faults.begin(); it != faults.end(); ++it) win_.canvas()->setBlockFault(it.key(), it.value());
}

void Studio::updateCentre()
{
    VehicleModel* m = session_.model();
    forces_->setSketch(m->sketch());
    if (m->type() == VehicleType::Plane) {
        CurveData cd;
        if (m->curve(cd)) {  // only when a control that moves the curve changed
            curve_->clearAll();
            const int pack = curve_->addSeries("p_pack_in");
            const int drag = curve_->addSeries("p_drag", SeriesStyle::Dashed);
            curve_->setData(pack, cd.v, cd.pPack);
            curve_->setData(drag, cd.v, cd.pDrag);
            curve_->addVLine(cd.vStall, QString("Stall speed %1 m/s").arg(cd.vStall, 0, 'f', 1));
            if (cd.hasBest) {
                curve_->addVLine(cd.vBestEndurance, QString("Best endurance %1 m/s").arg(cd.vBestEndurance, 0, 'f', 2));
                curve_->addVLine(cd.vBestRange, QString("Best range %1 m/s").arg(cd.vBestRange, 0, 'f', 2));
            }
        }
        if (cd.hasOp)
            curve_->setMarkerPoint("Operating point", cd.opV, cd.opP);
        else
            curve_->setMarkerPoint({}, std::nan(""), std::nan(""));
    } else if (m->type() == VehicleType::Vtol) {
        PathData pd;
        m->path(pd);
        path_->setData(0, pd.x, pd.y);
        if (pd.hasNow) {  // a little room left and right, so that a vertical climb is not drawn on the axis
            const double hi = std::max(100.0, pd.nowX > 0 ? *std::max_element(pd.x.begin(), pd.x.end()) : 0.0);
            path_->setXRange(-0.04 * hi, 1.04 * hi);
        }
        if (pd.hasNow)
            path_->setMarkerPoint("Position", pd.nowX, pd.nowY);
        else
            path_->setMarkerPoint({}, std::nan(""), std::nan(""));
    }
}

void Studio::refresh(bool forceInspector)
{
    VehicleModel* m = session_.model();
    if (!m || building_) return;
    BlockCanvas* c = win_.canvas();
    const QMap<QString, QString> labels = m->wireLabels(), badges = m->badges();
    for (auto it = labels.begin(); it != labels.end(); ++it) c->setWireLabel(it.key(), it.value());
    for (auto it = badges.begin(); it != badges.end(); ++it) c->setBlockBadge(it.key(), it.value());
    updateWarnings();

    if (m->hasRecord() && m->recordTime() > lastSampleT_) {
        lastSampleT_ = m->recordTime();
        const auto& scopes = win_.scopes()->scopes();
        for (const Sample& s : m->samples()) {
            scopes.at(s.scope)->append(s.series, lastSampleT_, s.value);
            ++samples_;
        }
    }
    updateCentre();

    const QString reason = m->reason();
    win_.setSimStatus(m->status() + (reason.isEmpty() ? QString() : ": " + reason));
    QStringList active;  // the end of a flight is the status itself: not listed twice
    for (const Warning& w : m->warnings())
        if (w.text != reason) active << w.text;
    win_.setWarnings(active);
    win_.setTelemetry(m->time(), m->soc(), m->enduranceS());

    if (forceInspector || liveClock_.elapsed() >= 200) {  // live values about 5 times per second
        liveClock_.restart();
        if (node_ != "bench")
            for (const Param& p : m->live(node_)) win_.inspector()->setValue(p.key, p.value, p.hasValue);
    }
}
