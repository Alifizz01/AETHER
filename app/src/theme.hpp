#pragma once
#include <QColor>

class QApplication;

// Fusion style, light palette, Segoe UI 9 pt, one accent colour.
void applyTheme(QApplication& app);

namespace theme {
inline const QColor accent("#1f4e79");
inline const QColor line("#c8c8c8");
inline const QColor text("#1a1a1a");
inline const QColor mutedText("#6a6a6a");
}  // namespace theme
