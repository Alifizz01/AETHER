#pragma once
#include <QHash>
#include <QMainWindow>
#include <QStringList>

class BlockCanvas;
class DiagnosticViewer;
class PropertyInspector;
class QAction;
class QComboBox;
class QDockWidget;
class QLineEdit;
class JogButton;
class QDoubleSpinBox;
class QLabel;
class QPushButton;
class QSpinBox;
class QTabWidget;
class QTreeWidget;
class QTreeWidgetItem;
class ScopePanel;
class Toolstrip;

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    enum class RunState { Ready, Running, Paused };

    // Every toolstrip button and menu entry is one of these. Connect to `triggered`.
    // Disabled ones have no behaviour yet; the integrator enables them when it wires them.
    struct Actions {
        QAction *openMission, *save, *exit;                                // FILE
        QAction *run, *pause, *step, *reset, *launch;                      // SIMULATE (launch: VTOL only)
        QAction *scopes, *diagnostics;                                     // REVIEW
        QAction *fitView, *zoomIn, *zoomOut, *signalValues;               // MODEL (signalValues is checkable)
        QAction *connectHw, *disconnectHw, *shadowRun, *stopShadow;       // HARDWARE
        QAction *operatingPoint, *sweep, *motorMap, *inverterMap, *capacity, *loadTypes;  // ANALYSIS, studies
        QAction *runMission;                                               // ANALYSIS, mission
        QAction *validate, *openReport;                                    // ANALYSIS, validation (validate = Bench Campaign)
        QAction *toggleBrowser, *toggleInspector, *toggleScopes, *toggleDiagnostics;  // VIEW (checkable)
        QAction *resetLayout;                                              // VIEW
        QAction *clearDiagnostics, *clearScopes, *about;                   // Edit and Help menus
    };

    explicit MainWindow(QWidget* parent = nullptr);

    const Actions& actions() const { return act_; }
    QComboBox* vehicleCombo() const { return vehicle_; }  // Multirotor / Fixed wing / VTOL
    QSpinBox* rotorsSpin() const { return rotors_; }      // 4, 6, 8
    QComboBox* speedCombo() const { return speed_; }      // item data = factor (double)
    double speedFactor() const;
    // HARDWARE tab: bench choice (0 virtual, 1 TCP), host, port, wire mode (0 ASCII, 1 JSON)
    QComboBox* benchCombo() const { return bench_; }
    QLineEdit* hostEdit() const { return host_; }
    QSpinBox* portSpin() const { return port_; }
    QComboBox* wireCombo() const { return wire_; }
    // serial bench: port (item data = port name), baud, Refresh; the two forms are shown by the bench choice
    QComboBox* serialPortCombo() const { return serialPort_; }
    QComboBox* baudCombo() const { return baud_; }
    QPushButton* serialRefreshButton() const { return refresh_; }
    // RUN section: the jog (real benches only). The spin box is the jog throttle, 0 to the throttle ceiling.
    QDoubleSpinBox* jogSpin() const { return jogSpin_; }
    JogButton* jogButton() const { return jogButton_; }
    QWidget* tcpForm() const { return tcpForm_; }
    QWidget* serialForm() const { return serialForm_; }
    void setBenchStatus(const QString& text);  // status bar, right
    QString benchStatusText() const;
    void shrinkBottomDocks();                  // gives the centre the height a study tab needs
    // Brings one bottom dock tab to the front, "Scopes" or "Diagnostics" (any case), and shows the dock if it was hidden.
    // False for another name.
    bool showBottom(const QString& name);
    void restoreScopesAfterStudy();            // back on a live tab: the Scopes dock returns if a study hid it

    QTabWidget* centreTabs() const { return centre_; }  // "Model" is tab 0
    Toolstrip* toolstrip() const { return toolstrip_; }
    BlockCanvas* canvas() const { return canvas_; }
    PropertyInspector* inspector() const { return inspector_; }
    ScopePanel* scopes() const { return scopePanel_; }
    DiagnosticViewer* diagnostics() const { return diag_; }
    QTreeWidget* modelBrowser() const { return tree_; }

    // Model Browser nodes. The id of a node that is also a canvas block is the block id.
    void addModelNode(const QString& id, const QString& label, const QString& parentId = QString());
    void selectNode(const QString& id);  // selects tree node and canvas block, emits nodeSelected

    RunState runState() const { return state_; }
    void setRunState(RunState s);  // updates status bar and enabled state of Run / Pause / Reset
    void setSimTime(double seconds);
    void setSimStatus(const QString& text);  // status bar, left: run state, then this text
    // status bar, left, after the status: the active warnings, as many as fit, else the first and "+N more"
    void setWarnings(const QStringList& warnings);
    QString statusText() const;              // what the status bar shows on the left
    // "a, b" when it fits in `room` px, else "a +1 more", else "2 warnings". Empty list: empty string.
    static QString warningsText(const QStringList& warnings, const QFontMetrics& fm, int room);
    // status bar, right. NaN endurance shows "--".
    void setTelemetry(double seconds, double soc, double enduranceSeconds);
    void setSpecTitle(const QString& title);  // window title
    void clearModelNodes();

    void restoreSavedLayout();
    void setPersistLayout(bool on) { persist_ = on; }
    void resetLayout();

signals:
    void nodeSelected(const QString& id);  // from the browser or the canvas

protected:
    void closeEvent(QCloseEvent*) override;
    bool eventFilter(QObject*, QEvent*) override;  // the status label was resized: fit the warnings again

private:
    void createActions();
    void buildToolstrip();
    void buildMenus();
    void buildDocks();
    void applyDefaultLayout();
    void updateStateLabel();

    Actions act_{};
    Toolstrip* toolstrip_ = nullptr;
    QTabWidget* centre_ = nullptr;
    BlockCanvas* canvas_ = nullptr;
    PropertyInspector* inspector_ = nullptr;
    ScopePanel* scopePanel_ = nullptr;
    DiagnosticViewer* diag_ = nullptr;
    QTreeWidget* tree_ = nullptr;
    bool scopesHiddenByStudy_ = false;  // false when the user had closed the Scopes dock by hand
    QDockWidget *browserDock_ = nullptr, *inspectorDock_ = nullptr, *scopesDock_ = nullptr, *diagDock_ = nullptr;
    QComboBox *vehicle_ = nullptr, *speed_ = nullptr, *bench_ = nullptr, *wire_ = nullptr;
    QComboBox *serialPort_ = nullptr, *baud_ = nullptr;
    QPushButton* refresh_ = nullptr;
    QDoubleSpinBox* jogSpin_ = nullptr;
    JogButton* jogButton_ = nullptr;
    QWidget *tcpForm_ = nullptr, *serialForm_ = nullptr;
    QLineEdit* host_ = nullptr;
    QSpinBox* port_ = nullptr;
    QSpinBox* rotors_ = nullptr;
    QLabel *benchLabel_ = nullptr, *stateLabel_ = nullptr, *timeLabel_ = nullptr, *socLabel_ = nullptr, *enduranceLabel_ = nullptr;
    QString simStatus_;
    QStringList warnings_;
    QHash<QString, QTreeWidgetItem*> nodes_;
    RunState state_ = RunState::Ready;
    bool syncing_ = false;
    bool persist_ = true;
};
