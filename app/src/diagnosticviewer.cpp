#include "diagnosticviewer.hpp"

#include <QHeaderView>
#include <QPixmap>
#include <QTime>

DiagnosticViewer::DiagnosticViewer(QWidget* parent) : QTreeWidget(parent)
{
    setColumnCount(3);
    setHeaderLabels({"Time", "Severity", "Message"});
    setRootIsDecorated(false);
    setUniformRowHeights(true);
    setIconSize(QSize(8, 8));
    setEditTriggers(NoEditTriggers);
    setSelectionMode(ExtendedSelection);
    setFrameShape(QFrame::NoFrame);
    header()->setStretchLastSection(true);
    header()->setSectionsMovable(false);
    setColumnWidth(0, 96);
    setColumnWidth(1, 88);
}

void DiagnosticViewer::log(Severity severity, const QString& message)
{
    static const char* const words[] = {"Info", "Warning", "Error"};
    static const char* const colours[] = {"#808080", "#c98a00", "#c0392b"};
    QPixmap square(8, 8);
    square.fill(QColor(colours[severity]));

    auto* item = new QTreeWidgetItem(this);
    item->setText(0, QTime::currentTime().toString("HH:mm:ss.zzz"));
    item->setText(1, words[severity]);
    item->setIcon(1, QIcon(square));
    item->setText(2, message);

    constexpr int maxRows = 2000;
    while (topLevelItemCount() > maxRows) delete takeTopLevelItem(0);
    scrollToItem(item);
}
