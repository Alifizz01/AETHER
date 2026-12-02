#pragma once
#include <QHash>
#include <QString>
#include <QVector>
#include <QWidget>

class QLabel;
class QTreeWidget;
class QTreeWidgetItem;

struct Param {
    QString key, label, unit, group;
    double value = 0, min = 0, max = 0;
    int decimals = 2;
    bool readOnly = false;
    QString text = QString();  // shown instead of the number when not empty (a decoded status)
    bool hex = false;      // shown as a hexadecimal number, "0x04" (a status word)
    bool hasValue = true;  // false: no result yet, the cell shows "--"
};

// Two-column table (Property | Value) with group header rows.
// Values are edited in place; the editor clamps to [min, max].
class PropertyInspector : public QWidget {
    Q_OBJECT
public:
    explicit PropertyInspector(QWidget* parent = nullptr);
    void setObject(const QString& title, const QVector<Param>& params);
    void setValue(const QString& key, double v, bool hasValue = true);  // does not emit paramChanged
    // True when a label or a value of the current object is cut: the Property column is as wide as the longest label,
    // the widget's minimum width keeps room for the longest value. Never true after setObject (the self-test checks it).
    bool anyElided() const;

protected:
    bool eventFilter(QObject*, QEvent*) override;  // the viewport was resized: the Value column takes the rest

signals:
    void paramChanged(const QString& key, double value);

private:
    void fitColumns(const QVector<Param>& params);
    void stretchValueColumn();
    QLabel* title_;
    QTreeWidget* tree_;
    QHash<QString, QTreeWidgetItem*> items_;
    bool loading_ = false;
    int valueNeeded_ = 0;  // px the Value column needs for the longest value with its unit
};
