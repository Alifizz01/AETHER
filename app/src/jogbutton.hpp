#pragma once
#include <QPushButton>

// The dead-man button of the jog: held means "hold". holdChanged(true) while the mouse button is down on it, or Space is held
// with the button focused. holdChanged(false) the moment that stops, and also when the button loses the keyboard focus, the
// window is deactivated, or the button is hidden or disabled.
class JogButton : public QPushButton {
    Q_OBJECT
public:
    explicit JogButton(const QString& text, QWidget* parent = nullptr);
    bool held() const { return held_; }

signals:
    void holdChanged(bool held);

protected:
    void mousePressEvent(QMouseEvent*) override;
    void mouseReleaseEvent(QMouseEvent*) override;
    void keyPressEvent(QKeyEvent*) override;
    void keyReleaseEvent(QKeyEvent*) override;
    void focusOutEvent(QFocusEvent*) override;
    void hideEvent(QHideEvent*) override;
    bool event(QEvent*) override;

private:
    void setHeld(bool on);
    bool held_ = false;
};
