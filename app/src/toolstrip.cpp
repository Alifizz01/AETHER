#include "toolstrip.hpp"

#include <QAction>
#include <QFrame>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QStackedWidget>
#include <QTabBar>
#include <QToolButton>
#include <QVBoxLayout>

namespace {
constexpr int kStripHeight = 90;

QFrame* hline()
{
    auto* f = new QFrame;
    f->setFixedHeight(1);
    f->setStyleSheet("background:#c8c8c8;");
    return f;
}
}  // namespace

ToolstripPage::ToolstripPage(QWidget* parent) : QWidget(parent)
{
    pageLayout_ = new QHBoxLayout(this);
    pageLayout_->setContentsMargins(4, 2, 4, 2);
    pageLayout_->setSpacing(0);
    pageLayout_->addStretch(1);
}

void ToolstripPage::beginSection(const QString& caption)
{
    if (pageLayout_->count() > 1) {  // separator before every section but the first
        auto* sep = new QFrame;
        sep->setFixedWidth(1);
        sep->setStyleSheet("background:#c8c8c8;");
        pageLayout_->insertWidget(pageLayout_->count() - 1, sep);
    }
    auto* sec = new QWidget;
    auto* v = new QVBoxLayout(sec);
    v->setContentsMargins(8, 4, 8, 2);
    v->setSpacing(2);
    content_ = new QHBoxLayout;
    content_->setContentsMargins(0, 0, 0, 0);
    content_->setSpacing(2);
    v->addLayout(content_, 1);
    auto* cap = new QLabel(caption.toUpper());
    QFont f = cap->font();
    f.setPointSizeF(7);
    cap->setFont(f);
    cap->setStyleSheet("color:#6a6a6a;");
    cap->setAlignment(Qt::AlignHCenter);
    cap->setFixedHeight(14);
    v->addWidget(cap);
    pageLayout_->insertWidget(pageLayout_->count() - 1, sec);
}

void ToolstripPage::addButton(QAction* action)
{
    auto* b = new QToolButton;
    b->setDefaultAction(action);
    b->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
    b->setIconSize(QSize(24, 24));
    b->setAutoRaise(true);
    b->setFixedSize(qMax(48, b->fontMetrics().horizontalAdvance(action->text()) + 16), 64);
    b->setStyleSheet(
        "QToolButton{border:1px solid transparent;background:transparent;padding:2px;}"
        "QToolButton:hover{border-color:#c8c8c8;background:#e6e6e6;}"
        "QToolButton:pressed{background:#d8d8d8;}"
        "QToolButton:checked{border-color:#1f4e79;background:#e6e6e6;}"
        "QToolButton:disabled{color:#9a9a9a;}");
    content_->addWidget(b, 0, Qt::AlignTop);
}

QWidget* ToolstripPage::addForm(const QVector<QPair<QString, QWidget*>>& rows)
{
    auto* w = new QWidget;
    auto* g = new QGridLayout(w);
    g->setContentsMargins(4, 4, 0, 0);
    g->setHorizontalSpacing(8);
    g->setVerticalSpacing(4);
    int r = 0;
    for (const auto& row : rows) {
        g->addWidget(new QLabel(row.first), r, 0, Qt::AlignVCenter | Qt::AlignLeft);
        g->addWidget(row.second, r, 1, Qt::AlignVCenter);
        ++r;
    }
    content_->addWidget(w, 0, Qt::AlignTop);
    return w;
}

Toolstrip::Toolstrip(QWidget* parent) : QWidget(parent)
{
    bar_ = new QTabBar;
    bar_->setDrawBase(false);
    bar_->setExpanding(false);
    bar_->setFocusPolicy(Qt::NoFocus);
    bar_->setStyleSheet(
        "QTabBar::tab{padding:5px 14px 3px 14px;margin:0;border:0;border-bottom:2px solid transparent;"
        "background:transparent;color:#1a1a1a;}"
        "QTabBar::tab:hover{background:#e6e6e6;}"
        "QTabBar::tab:selected{color:#1f4e79;border-bottom:2px solid #1f4e79;}");
    stack_ = new QStackedWidget;
    stack_->setFixedHeight(kStripHeight);

    auto* v = new QVBoxLayout(this);
    v->setContentsMargins(0, 0, 0, 0);
    v->setSpacing(0);
    auto* barRow = new QHBoxLayout;
    barRow->setContentsMargins(4, 0, 4, 0);
    barRow->addWidget(bar_);
    barRow->addStretch(1);
    v->addLayout(barRow);
    v->addWidget(hline());
    v->addWidget(stack_);
    v->addWidget(hline());
    connect(bar_, &QTabBar::currentChanged, stack_, &QStackedWidget::setCurrentIndex);
}

ToolstripPage* Toolstrip::addTab(const QString& name)
{
    auto* page = new ToolstripPage;
    bar_->addTab(name.toUpper());
    stack_->addWidget(page);
    return page;
}

bool Toolstrip::setCurrentTab(const QString& name)
{
    for (int i = 0; i < bar_->count(); ++i)
        if (bar_->tabText(i).compare(name, Qt::CaseInsensitive) == 0) {
            bar_->setCurrentIndex(i);
            return true;
        }
    return false;
}
