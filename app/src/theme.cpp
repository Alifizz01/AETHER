#include "theme.hpp"

#include <QApplication>
#include <QFont>
#include <QPalette>
#include <QStyleFactory>

void applyTheme(QApplication& app)
{
    app.setStyle(QStyleFactory::create("Fusion"));
    QPalette p;
    p.setColor(QPalette::Window, QColor("#f0f0f0"));
    p.setColor(QPalette::Base, Qt::white);
    p.setColor(QPalette::AlternateBase, QColor("#f7f7f7"));
    p.setColor(QPalette::Button, QColor("#f0f0f0"));
    p.setColor(QPalette::WindowText, theme::text);
    p.setColor(QPalette::Text, theme::text);
    p.setColor(QPalette::ButtonText, theme::text);
    p.setColor(QPalette::ToolTipBase, Qt::white);
    p.setColor(QPalette::ToolTipText, theme::text);
    p.setColor(QPalette::Highlight, theme::accent);
    p.setColor(QPalette::HighlightedText, Qt::white);
    p.setColor(QPalette::Link, theme::accent);
    p.setColor(QPalette::Mid, theme::line);
    p.setColor(QPalette::Dark, theme::line);
    for (auto role : {QPalette::WindowText, QPalette::Text, QPalette::ButtonText})
        p.setColor(QPalette::Disabled, role, QColor("#9a9a9a"));
    app.setPalette(p);
    app.setFont(QFont("Segoe UI", 9));
}
