#include "jogbutton.hpp"

#include <QKeyEvent>
#include <QMouseEvent>

JogButton::JogButton(const QString& text, QWidget* parent) : QPushButton(text, parent)
{
    setFocusPolicy(Qt::StrongFocus);
    setAutoDefault(false);
    setToolTip("Hold the button (or Space with the button focused) to jog. Releasing it, or leaving it, sets the throttle to 0.");
}

void JogButton::setHeld(bool on)
{
    if (held_ == on) return;
    held_ = on;
    setDown(on);
    emit holdChanged(on);
}

void JogButton::mousePressEvent(QMouseEvent* e)
{
    if (e->button() == Qt::LeftButton && isEnabled()) setHeld(true);
    e->accept();
}

void JogButton::mouseReleaseEvent(QMouseEvent* e)
{
    if (e->button() == Qt::LeftButton) setHeld(false);
    e->accept();
}

void JogButton::keyPressEvent(QKeyEvent* e)
{
    if (e->key() == Qt::Key_Space && !e->isAutoRepeat() && isEnabled())
        setHeld(true);
    else if (e->key() != Qt::Key_Space)
        QPushButton::keyPressEvent(e);
}

void JogButton::keyReleaseEvent(QKeyEvent* e)
{
    if (e->key() == Qt::Key_Space && !e->isAutoRepeat())
        setHeld(false);
    else if (e->key() != Qt::Key_Space)
        QPushButton::keyReleaseEvent(e);
}

void JogButton::focusOutEvent(QFocusEvent* e)
{
    setHeld(false);
    QPushButton::focusOutEvent(e);
}

void JogButton::hideEvent(QHideEvent* e)
{
    setHeld(false);
    QPushButton::hideEvent(e);
}

bool JogButton::event(QEvent* e)
{
    if (e->type() == QEvent::WindowDeactivate || (e->type() == QEvent::EnabledChange && !isEnabled())) setHeld(false);
    return QPushButton::event(e);
}
