#pragma once

#include <QColor>

#include "selfdrive/ui/qt/onroad/alerts.h"
#include "selfdrive/ui/qt/onroad/annotated_camera.h"
#include "selfdrive/ui/qt/onroad/cut_in_frame.h"

static int personalityProfile;
class OnroadWindow : public QWidget {
  Q_OBJECT

  const int DP_INDICATOR_BLINK_RATE_STD = 8;
  const int DP_INDICATOR_BLINK_RATE_FAST = 4;
  const QColor DP_INDICATOR_COLOR_BLINKER = QColor(0, 0xff, 0, 255);
  const QColor DP_INDICATOR_COLOR_BSM = QColor(0xff, 0xff, 0, 255);

public:
  OnroadWindow(QWidget* parent = 0);

private:
  void paintEvent(QPaintEvent *event);
  void mousePressEvent(QMouseEvent* e) override;
  void resizeEvent(QResizeEvent *event) override;
  OnroadAlerts *alerts;
  AnnotatedCameraWidget *nvg;
  CutInFrame *cut_in_frame;
  bool cut_in_frame_enabled = false;
  // turn signal line blinking: when each side's signal came on, and whether it was on at the last update
  double blink_t0[2] = {0.0, 0.0};
  bool blink_prev[2] = {false, false};
  QColor bg = bg_colors[STATUS_DISENGAGED];
  QHBoxLayout* split;

  void updateDpIndicatorSideState(bool blinker_state, bool bsm_state, bool &show, bool &show_prev, int &count, QColor &color);
  void updateDpIndicatorStates(const UIState &s);
  // left
  int dp_indicator_count_left = 0;
  QColor dp_indicator_color_left = DP_INDICATOR_COLOR_BLINKER;
  bool dp_indicator_show_left = false;
  bool dp_indicator_show_left_prev = false;
  // right
  int dp_indicator_count_right = 0;
  QColor dp_indicator_color_right = DP_INDICATOR_COLOR_BLINKER;
  bool dp_indicator_show_right = false;
  bool dp_indicator_show_right_prev = false;

private slots:
  void offroadTransition(bool offroad);
  void updateState(const UIState &s);
};
