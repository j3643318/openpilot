#pragma once

#include <QPushButton>

#include "selfdrive/ui/ui.h"

const int btn_size = 192;
const int img_size = (btn_size / 4) * 3;

class ExperimentalButton : public QPushButton {
  Q_OBJECT

public:
  explicit ExperimentalButton(QWidget *parent = 0);
  void updateState(const UIState &s);

private:
  void paintEvent(QPaintEvent *event) override;
  void changeMode();

  Params params;
  QPixmap experimental_img;
  bool experimental_mode;
  bool engageable;
};

// The dim button is as wide as the MAX speed box and the automatic brake hold panel (outline included), so their edges line up.
const int dim_btn_size = 206;

// Quick screen dimming button at the bottom left of the driving screen.
// Tap to hold the screen down to the brightness picked in the settings, tap again for normal brightness.
class BrightnessButton : public QPushButton {
public:
  explicit BrightnessButton(QWidget *parent = 0);
  void updateState();

private:
  void paintEvent(QPaintEvent *event) override;

  bool dim = false;
};

// Quick switch for the cut-in early slowdown, at the bottom right.
// It is only offered while the early slowdown is switched on in the settings ("CutInBrake"): available() says so.
// Tapping it pauses and resumes the slowdown ("CutInBrakeOn"); green while it is working.
// radard picks the change up within a second.
class CutInBrakeButton : public QPushButton {
public:
  explicit CutInBrakeButton(QWidget *parent = 0);
  void updateState(const UIState &s);
  bool available() const { return enabled_in_settings; }

private:
  void paintEvent(QPaintEvent *event) override;

  Params params;
  bool enabled_in_settings = false;
  bool on = false;
};

void drawIcon(QPainter &p, const QPoint &center, const QPixmap &img, const QBrush &bg, float opacity);
