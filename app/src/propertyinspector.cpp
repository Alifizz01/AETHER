#include "propertyinspector.hpp"

#include "theme.hpp"

#include <QDoubleSpinBox>
#include <QEvent>
#include <QHeaderView>
#include <QLabel>
#include <QLocale>
#include <QPainter>
#include <QStyledItemDelegate>
#include <QTreeWidget>
#include <QVBoxLayout>
#include <algorithm>

namespace {
enum Role { KeyRole = Qt::UserRole, MinRole, MaxRole, DecimalsRole, UnitRole, HasValueRole, HexRole, TextRole };

QString formatValue(const QModelIndex& i)
{
    if (i.data(HasValueRole).isValid() && !i.data(HasValueRole).toBool()) return "--";
    if (!i.data(TextRole).toString().isEmpty()) return i.data(TextRole).toString();
    if (i.data(HexRole).toBool()) return QString("0x%1").arg(static_cast<int>(i.data(Qt::EditRole).toDouble()), 2, 16, QChar('0')).toUpper().replace("0X", "0x");
    const QString unit = i.data(UnitRole).toString();
    return QLocale::c().toString(i.data(Qt::EditRole).toDouble(), 'f', i.data(DecimalsRole).toInt())
           + (unit.isEmpty() ? QString() : " " + unit);
}

class Delegate : public QStyledItemDelegate {
public:
    using QStyledItemDelegate::QStyledItemDelegate;

    QWidget* createEditor(QWidget* parent, const QStyleOptionViewItem&, const QModelIndex& i) const override
    {
        if (i.column() != 1) return nullptr;
        auto* sp = new QDoubleSpinBox(parent);
        sp->setLocale(QLocale::c());
        sp->setFrame(false);
        sp->setButtonSymbols(QAbstractSpinBox::NoButtons);
        sp->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        sp->setKeyboardTracking(false);
        sp->setDecimals(i.data(DecimalsRole).toInt());
        sp->setRange(i.data(MinRole).toDouble(), i.data(MaxRole).toDouble());
        const QString unit = i.data(UnitRole).toString();
        if (!unit.isEmpty()) sp->setSuffix(" " + unit);
        return sp;
    }
    void setEditorData(QWidget* e, const QModelIndex& i) const override
    {
        static_cast<QDoubleSpinBox*>(e)->setValue(i.data(Qt::EditRole).toDouble());
    }
    void setModelData(QWidget* e, QAbstractItemModel* m, const QModelIndex& i) const override
    {
        auto* sp = static_cast<QDoubleSpinBox*>(e);
        sp->interpretText();
        m->setData(i, sp->value(), Qt::EditRole);
    }
    void initStyleOption(QStyleOptionViewItem* o, const QModelIndex& i) const override
    {
        QStyledItemDelegate::initStyleOption(o, i);
        if (i.column() == 1 && i.parent().isValid()) {
            o->text = formatValue(i);
            o->displayAlignment = Qt::AlignRight | Qt::AlignVCenter;
        }
    }
    QSize sizeHint(const QStyleOptionViewItem& o, const QModelIndex& i) const override
    {
        return QSize(QStyledItemDelegate::sizeHint(o, i).width(), 20);
    }
    void updateEditorGeometry(QWidget* e, const QStyleOptionViewItem& o, const QModelIndex&) const override
    {
        e->setGeometry(o.rect);
    }
    void paint(QPainter* p, const QStyleOptionViewItem& o, const QModelIndex& i) const override
    {
        QStyledItemDelegate::paint(p, o, i);
        p->setPen(QColor("#e4e4e4"));
        p->drawLine(o.rect.bottomLeft(), o.rect.bottomRight());
    }
};
}  // namespace

PropertyInspector::PropertyInspector(QWidget* parent) : QWidget(parent)
{
    title_ = new QLabel(this);
    QFont f = title_->font();
    f.setBold(true);
    title_->setFont(f);
    title_->setContentsMargins(8, 4, 8, 4);

    tree_ = new QTreeWidget(this);
    tree_->setColumnCount(2);
    tree_->setHeaderLabels({"Property", "Value"});
    tree_->setRootIsDecorated(false);
    tree_->setItemsExpandable(false);
    tree_->setIndentation(12);
    tree_->setUniformRowHeights(true);
    tree_->setFrameShape(QFrame::NoFrame);
    tree_->setItemDelegate(new Delegate(tree_));
    tree_->setEditTriggers(QAbstractItemView::DoubleClicked | QAbstractItemView::SelectedClicked
                           | QAbstractItemView::EditKeyPressed);
    tree_->header()->setSectionResizeMode(0, QHeaderView::Fixed);  // as wide as the longest label, see fitColumns
    tree_->header()->setSectionResizeMode(1, QHeaderView::Fixed);  // set by stretchValueColumn: the rest of the width
    tree_->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    tree_->viewport()->installEventFilter(this);
    tree_->header()->setSectionsMovable(false);
    tree_->setTextElideMode(Qt::ElideNone);

    auto* lay = new QVBoxLayout(this);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->setSpacing(0);
    lay->addWidget(title_);
    lay->addWidget(tree_);

    connect(tree_, &QTreeWidget::itemChanged, this, [this](QTreeWidgetItem* it, int col) {
        if (loading_ || col != 1 || !it->parent()) return;
        const double v = std::clamp(it->data(1, Qt::EditRole).toDouble(), it->data(1, MinRole).toDouble(),
                                    it->data(1, MaxRole).toDouble());
        emit paramChanged(it->data(0, KeyRole).toString(), v);
    });
}

void PropertyInspector::setObject(const QString& title, const QVector<Param>& params)
{
    loading_ = true;
    tree_->clear();
    items_.clear();
    title_->setText(title);

    QHash<QString, QTreeWidgetItem*> groups;
    for (const Param& p : params) {
        QTreeWidgetItem*& g = groups[p.group];
        if (!g) {
            g = new QTreeWidgetItem(tree_);
            g->setText(0, p.group);
            g->setFlags(Qt::ItemIsEnabled);
            QFont f = g->font(0);
            f.setBold(true);
            g->setFont(0, f);
            for (int c = 0; c < 2; ++c) g->setBackground(c, QColor("#e6e6e6"));
            g->setFirstColumnSpanned(true);
            g->setExpanded(true);
        }
        auto* it = new QTreeWidgetItem(g);
        it->setText(0, p.label);
        it->setData(0, KeyRole, p.key);
        it->setData(1, Qt::EditRole, std::clamp(p.value, p.min, p.max));
        it->setData(1, MinRole, p.min);
        it->setData(1, MaxRole, p.max);
        it->setData(1, DecimalsRole, p.decimals);
        it->setData(1, UnitRole, p.unit);
        it->setData(1, HasValueRole, p.hasValue);
        it->setData(1, HexRole, p.hex);
        it->setData(1, TextRole, p.text);
        Qt::ItemFlags fl = Qt::ItemIsEnabled | Qt::ItemIsSelectable;
        if (p.readOnly)
            it->setForeground(1, theme::mutedText);
        else
            fl |= Qt::ItemIsEditable;
        it->setFlags(fl);
        items_.insert(p.key, it);
    }
    loading_ = false;
    fitColumns(params);
}

// A property label is never elided: column 0 is the longest label plus the indent of a child row and its margins.
// Column 1 takes the rest of the width but never less than the longest value with its unit (a live value can grow:
// a 5 digit number with the decimals of the row is reserved). The widget's minimum width is the sum, so the dock follows.
void PropertyInspector::fitColumns(const QVector<Param>& params)
{
    const QFontMetrics fm(tree_->font());
    constexpr int kIndent = 12, kPad = 16;
    int label = 0, value = 0;
    for (const Param& p : params) {
        label = std::max(label, fm.horizontalAdvance(p.label));
        if (!p.text.isEmpty()) {
            value = std::max(value, fm.horizontalAdvance(p.text));
            continue;
        }
        const QString unit = p.unit.isEmpty() ? QString() : " " + p.unit;
        auto text = [&](double v) { return QLocale::c().toString(v, 'f', p.decimals) + unit; };
        value = std::max({value, fm.horizontalAdvance(text(p.value)), fm.horizontalAdvance(text(p.readOnly ? -99999.0 : p.min)),
                          fm.horizontalAdvance(text(p.readOnly ? 99999.0 : p.max))});
    }
    if (params.isEmpty()) return;
    valueNeeded_ = value + kPad;
    tree_->header()->resizeSection(0, label + kIndent + kPad);
    setMinimumWidth(label + kIndent + kPad + valueNeeded_);
    stretchValueColumn();
}

void PropertyInspector::stretchValueColumn()
{
    const int rest = tree_->viewport()->width() - tree_->header()->sectionSize(0);
    tree_->header()->resizeSection(1, std::max(rest, valueNeeded_));
}

bool PropertyInspector::eventFilter(QObject* o, QEvent* e)
{
    if (o == tree_->viewport() && e->type() == QEvent::Resize) stretchValueColumn();
    return QWidget::eventFilter(o, e);
}

bool PropertyInspector::anyElided() const
{
    const QFontMetrics fm(tree_->font());
    const int col0 = tree_->header()->sectionSize(0);
    bool cut = minimumWidth() < col0 + valueNeeded_;
    for (auto it = items_.begin(); it != items_.end(); ++it)
        cut = cut || fm.horizontalAdvance(it.value()->text(0)) + 12 + 8 > col0;
    return cut;
}

void PropertyInspector::setValue(const QString& key, double v, bool hasValue)
{
    QTreeWidgetItem* it = items_.value(key);
    if (!it) return;
    loading_ = true;
    it->setData(1, HasValueRole, hasValue);
    it->setData(1, Qt::EditRole, std::clamp(v, it->data(1, MinRole).toDouble(), it->data(1, MaxRole).toDouble()));
    loading_ = false;
}
