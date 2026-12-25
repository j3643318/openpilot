#include "selfdrive/ui/qt/onroad/onroad_home.h"

#include <chrono>
#include <QElapsedTimer>
#include <QMouseEvent>
#include <QPainter>
#include <QStackedLayout>
#include <QTimer>

#ifdef ENABLE_MAPS
#include "selfdrive/ui/qt/maps/map_helpers.h"
#include "selfdrive/ui/qt/maps/map_panel.h"
#endif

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
    CameraWidget *arCam = new CameraWidget("camerad", VISION_STREAM_ROAD, true, this);
    split->insertWidget(0, arCam);
  }

  if (getenv("MAP_RENDER_VIEW")) {
    CameraWidget *map_render = new CameraWidget("navd", VISION_STREAM_MAP, false, this);
    split->insertWidget(0, map_render);
  }

  stacked_layout->addWidget(split_wrapper);

  alerts = new OnroadAlerts(this);
  alerts->setAttribute(Qt::WA_TransparentForMouseEvents, true);
  stacked_layout->addWidget(alerts);

  // setup stacking order
  alerts->raise();

  // red frame shown when a car from the next lane cuts in: covers the whole window, border included
  cut_in_frame = new CutInFrame(this);
  cut_in_frame->setGeometry(rect());
  cut_in_frame->raise();

  setAttribute(Qt::WA_OpaquePaintEvent);
  QObject::connect(uiState(), &UIState::uiUpdate, this, &OnroadWindow::updateState);
  QObject::connect(uiState(), &UIState::offroadTransition, this, &OnroadWindow::offroadTransition);
  QObject::connect(uiState(), &UIState::primeChanged, this, &OnroadWindow::primeChanged);
}

bool mapVisible;
void OnroadWindow::updateState(const UIState &s) {
  if (!s.scene.started) {
    return;
  }

  if (s.scene.map_on_left) {
    split->setDirection(QBoxLayout::LeftToRight);
  } else {
    split->setDirection(QBoxLayout::RightToLeft);
  }

  alerts->updateState(s);
  nvg->updateState(s);
  mapVisible = isMapVisible();

  QColor bgColor = bg_colors[s.status];
  if (s.status == STATUS_DISENGAGED && Params().getBool("LateralAllowed")){
    bgColor = bg_colors[STATUS_LAT_ALLOWED];
  }

  if (bg != bgColor) {
    // repaint border
    bg = bgColor;
    update();
  }

  // marks at the screen edge: red C-shaped frame for a cut-in, a line for our own turn signal
  int frame_left = FRAME_NONE, frame_right = FRAME_NONE;
  // our own turn signal: an amber line down that side. Red when the blind spot on that side reports a car,
  // like the turn signal icon it replaces, which turned red in that case.
  // The line blinks like a turn signal: lit for 0.35 s, dark for 0.35 s, starting lit the moment the signal comes on.
  // The car only reports that the signal is on, not when the lamp itself is lit, so the pace is a typical one.
  if (s.scene.tim_signals) {
    const double now = millis_since_boot();
    const bool signal[2] = {s.scene.turn_signal_left, s.scene.turn_signal_right};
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
    if (lit[0]) frame_left = s.scene.blind_spot_left ? LINE_RED : LINE_AMBER;
    if (lit[1]) frame_right = s.scene.blind_spot_right ? LINE_RED : LINE_AMBER;
  }
  // cut-in alert: red C-shaped frame on the side the car is coming from, shown instead of the turn signal line
  SubMaster &sm = *(s.sm);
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
  const int y_offset = scene.mute_dm ? 70 : 300;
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

#ifdef ENABLE_MAPS
  if (map != nullptr) {
    bool sidebarVisible = geometry().x() > 0;
    bool show_map = !sidebarVisible;
    map->setVisible(show_map && !map->isVisible() && !isDrivingPersonalitiesClicked);
  }
#endif
  // propagation event to parent(HomeWindow)
  if (propagateEvent) {
    QWidget::mousePressEvent(e);
  }
}

void OnroadWindow::createMapWidget() {
#ifdef ENABLE_MAPS
  auto m = new MapPanel(get_mapbox_settings());
  map = m;
  QObject::connect(m, &MapPanel::mapPanelRequested, this, &OnroadWindow::mapPanelRequested);
  QObject::connect(nvg->map_settings_btn, &MapSettingsButton::clicked, m, &MapPanel::toggleMapSettings);
  nvg->map_settings_btn->setEnabled(true);

  m->setFixedWidth(topWidget(this)->width() / 2 - UI_BORDER_SIZE);
  split->insertWidget(0, m);
  // hidden by default, made visible when navRoute is published
  m->setVisible(false);
#endif
}

void OnroadWindow::offroadTransition(bool offroad) {
#ifdef ENABLE_MAPS
  if (!offroad) {
    bool custom_mapbox = Params().getBool("fleetmanager") && QString::fromStdString(Params().get("MapboxSecretKey")) != "";
    if (map == nullptr && (uiState()->hasPrime() || !MAPBOX_TOKEN.isEmpty() || custom_mapbox)) {
      createMapWidget();
    }
  }
#endif
  alerts->clear();

  cut_in_frame_enabled = !offroad && Params().getBool("CutInAlert");
  cut_in_frame->setSides(FRAME_NONE, FRAME_NONE);
}

void OnroadWindow::primeChanged(bool prime) {
#ifdef ENABLE_MAPS
  if (map && (!prime && MAPBOX_TOKEN.isEmpty())) {
    nvg->map_settings_btn->setEnabled(false);
    nvg->map_settings_btn->setVisible(false);
    map->deleteLater();
    map = nullptr;
  } else if (!map && (prime || !MAPBOX_TOKEN.isEmpty())) {
    createMapWidget();
  }
#endif
}

void OnroadWindow::paintEvent(QPaintEvent *event) {
  QPainter p(this);
  p.fillRect(rect(), QColor(bg.red(), bg.green(), bg.blue(), 255));
}
