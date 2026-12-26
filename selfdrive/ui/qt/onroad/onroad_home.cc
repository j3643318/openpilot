#include "selfdrive/ui/qt/onroad/onroad_home.h"

#include <chrono>
#include <QElapsedTimer>
#include <QMouseEvent>
#include <QPainter>
#include <QStackedLayout>
#include <QTimer>

#include "selfdrive/ui/qt/util.h"

OnroadWindow::OnroadWindow(QWidget *parent) : QWidget(parent) {
  QVBoxLayout *main_layout  = new QVBoxLayout(this);
  main_layout->setMargin(UI_BORDER_SIZE);
  QStackedLayout *stacked_layout = new QStackedLayout;
  stacked_layout->setStackingMode(QStackedLayout::StackAll);
  main_layout->addLayout(stacked_layout);

  nvg = new AnnotatedCameraWidget(VISION_STREAM_ROAD, this);

  QWidget * split_wrapper = new QWidget;
  split = new QHBoxLayout(split_wrapper);
  split->setContentsMargins(0, 0, 0, 0);
  split->setSpacing(0);
  split->addWidget(nvg);

  if (getenv("DUAL_CAMERA_VIEW")) {
    CameraWidget *arCam = new CameraWidget("camerad", VISION_STREAM_ROAD, this);
    split->insertWidget(0, arCam);
  }

  stacked_layout->addWidget(split_wrapper);

  alerts = new OnroadAlerts(this);
  alerts->setAttribute(Qt::WA_TransparentForMouseEvents, true);
  stacked_layout->addWidget(alerts);

  // setup stacking order
  alerts->raise();

  // red frame shown when a car from the next lane cuts in, and the turn signal line: covers the whole window, border included
  cut_in_frame = new CutInFrame(this);
  cut_in_frame->setGeometry(rect());
  cut_in_frame->raise();

  setAttribute(Qt::WA_OpaquePaintEvent);
  QObject::connect(uiState(), &UIState::uiUpdate, this, &OnroadWindow::updateState);
  QObject::connect(uiState(), &UIState::offroadTransition, this, &OnroadWindow::offroadTransition);
}

void OnroadWindow::updateDpIndicatorSideState(bool blinker_state, bool bsm_state, bool &show, bool &show_prev, int &count, QColor &color) {
  if (!blinker_state && !bsm_state) {
    show = false;
    count = 0;
  } else {
    count += 1;
  }
  if (bsm_state && blinker_state) {
    show = count % DP_INDICATOR_BLINK_RATE_FAST == 0? !show : show;
    color = DP_INDICATOR_COLOR_BSM;
  } else if (blinker_state) {
    show = count % DP_INDICATOR_BLINK_RATE_STD == 0? !show : show;
    color = DP_INDICATOR_COLOR_BLINKER;
  } else if (bsm_state) {
    show = true;
    color = DP_INDICATOR_COLOR_BSM;
  } else {
    show = false;
  }
}

void OnroadWindow::updateDpIndicatorStates(const UIState &s) {
  const auto cs = (*s.sm)["carState"].getCarState();
  // With the turn signal display on, our own turn signal is shown by the blinking line at the screen edge (see updateState),
  // so the border only keeps its blind spot colour.
  const bool border_blinker = !s.scene.tim_signals;
  updateDpIndicatorSideState(border_blinker && cs.getLeftBlinker(), cs.getLeftBlindspot(), dp_indicator_show_left, dp_indicator_show_left_prev, dp_indicator_count_left, dp_indicator_color_left);
  updateDpIndicatorSideState(border_blinker && cs.getRightBlinker(), cs.getRightBlindspot(), dp_indicator_show_right, dp_indicator_show_right_prev, dp_indicator_count_right, dp_indicator_color_right);
}

void OnroadWindow::updateState(const UIState &s) {
  if (!s.scene.started) {
    return;
  }

  dp_indicator_show_left_prev = dp_indicator_show_left;
  dp_indicator_show_right_prev = dp_indicator_show_right;
  updateDpIndicatorStates(s);
  bool indicator_states_changed = dp_indicator_show_left != dp_indicator_show_left_prev || dp_indicator_show_right != dp_indicator_show_right_prev;

  alerts->updateState(s);
  nvg->updateState(s);

  QColor bgColor = bg_colors[s.scene.alka_active && s.status == STATUS_DISENGAGED? STATUS_ALKA : s.status];
  if (bg != bgColor || indicator_states_changed) {
    // repaint border
    bg = bgColor;
    update();
  }

  // marks at the screen edge: red C-shaped frame for a cut-in, a line for our own turn signal
  int frame_left = FRAME_NONE, frame_right = FRAME_NONE;
  SubMaster &sm = *(s.sm);
  // our own turn signal: an amber line down that side. Red when the blind spot on that side reports a car.
  // The line blinks like a turn signal: lit for 0.35 s, dark for 0.35 s, starting lit the moment the signal comes on.
  // The car only reports that the signal is on, not when the lamp itself is lit, so the pace is a typical one.
  if (s.scene.tim_signals) {
    const auto car_state = sm["carState"].getCarState();
    const double now = millis_since_boot();
    const bool signal[2] = {car_state.getLeftBlinker(), car_state.getRightBlinker()};
    const bool blind_spot[2] = {car_state.getLeftBlindspot(), car_state.getRightBlindspot()};
    for (int i = 0; i < 2; i++) {
      if (signal[i] && !blink_prev[i]) {
        // a side that comes on while the other one is already blinking joins its rhythm, so hazards blink together
        const int o = 1 - i;
        blink_t0[i] = (signal[o] && blink_prev[o]) ? blink_t0[o] : now;
      }
    }
    bool lit[2];
    for (int i = 0; i < 2; i++) {
      blink_prev[i] = signal[i];
      lit[i] = signal[i] && (static_cast<long long>((now - blink_t0[i]) / 350.0) % 2 == 0);
    }
    if (lit[0]) frame_left = blind_spot[0] ? LINE_RED : LINE_AMBER;
    if (lit[1]) frame_right = blind_spot[1] ? LINE_RED : LINE_AMBER;
  }
  // cut-in alert: red C-shaped frame on the side the car is coming from, shown instead of the turn signal line
  if (cut_in_frame_enabled && sm.alive("radarState")) {
    const auto radar_state = sm["radarState"].getRadarState();
    if (radar_state.getCutInLeft()) frame_left = FRAME_RED;
    if (radar_state.getCutInRight()) frame_right = FRAME_RED;
  }
  cut_in_frame->setSides(frame_left, frame_right);
}

void OnroadWindow::resizeEvent(QResizeEvent *event) {
  QWidget::resizeEvent(event);
  cut_in_frame->setGeometry(rect());
}

void OnroadWindow::mousePressEvent(QMouseEvent* e) {
  const auto &scene = uiState()->scene;
  // const SubMaster &sm = *uiState()->sm;
  static auto params = Params();
  // const bool isDrivingPersonalitiesViaUI = scene.driving_personalities_ui_wheel;
  const bool isExperimentalModeViaUI = scene.experimental_mode_via_wheel && !scene.steering_wheel_car;
  static bool propagateEvent = false;
  static bool recentlyTapped = false;
  const bool isToyotaCar = scene.steering_wheel_car;
  const int y_offset = 70;
  // bool rightHandDM = sm["driverMonitoringState"].getDriverMonitoringState().getIsRHD();

  // Driving personalities button
  int x = rect().left() + (btn_size - 24) / 2 - (UI_BORDER_SIZE * 2) + 100;
  const int y = rect().bottom() - y_offset;
  // Give the button a 25% offset so it doesn't need to be clicked on perfectly
  bool isDrivingPersonalitiesClicked = (e->pos() - QPoint(x, y)).manhattanLength() <= btn_size * 2 && !isToyotaCar;

  // Check if the button was clicked
  if (isDrivingPersonalitiesClicked) {
    personalityProfile = (params.getInt("LongitudinalPersonality") + 2) % 3;
    params.putInt("LongitudinalPersonality", personalityProfile);
    propagateEvent = false;
  // If the click wasn't on the button for drivingPersonalities, change the value of "ExperimentalMode"
  } else if (recentlyTapped && isExperimentalModeViaUI) {
    bool experimentalMode = params.getBool("ExperimentalMode");
    params.putBool("ExperimentalMode", !experimentalMode);
    recentlyTapped = false;
    propagateEvent = true;
  } else {
    recentlyTapped = true;
    propagateEvent = true;
  }

  if (propagateEvent) {
    QWidget::mousePressEvent(e);
  }
}

void OnroadWindow::offroadTransition(bool offroad) {
  alerts->clear();

  cut_in_frame_enabled = !offroad && Params().getBool("CutInAlert");
  cut_in_frame->setSides(FRAME_NONE, FRAME_NONE);
}

void OnroadWindow::paintEvent(QPaintEvent *event) {
  QPainter p(this);
  p.fillRect(rect(), QColor(bg.red(), bg.green(), bg.blue(), 180));
  if (dp_indicator_show_left) p.fillRect(QRect(0, 0, width() * 0.2, height()), dp_indicator_color_left);
  if (dp_indicator_show_right) p.fillRect(QRect(width() * 0.8, 0, width() * 0.2, height()), dp_indicator_color_right);
}
