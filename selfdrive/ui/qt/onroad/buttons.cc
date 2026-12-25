#include "selfdrive/ui/qt/onroad/buttons.h"

#include <chrono>
#include <QElapsedTimer>
#include <QPainter>
#include <QPainterPath>
#include <QTimer>
#include <QtMath>

#include "selfdrive/ui/qt/util.h"

void drawIcon(QPainter &p, const QPoint &center, const QPixmap &img, const QBrush &bg, float opacity) {
  p.setRenderHint(QPainter::Antialiasing);
  p.setOpacity(1.0);  // bg dictates opacity of ellipse
  p.setPen(Qt::NoPen);
  p.setBrush(bg);
  p.drawEllipse(center, btn_size / 2, btn_size / 2);
  p.setOpacity(opacity);
  p.drawPixmap(center - QPoint(img.width() / 2, img.height() / 2), img);
  p.setOpacity(1.0);
}

// ExperimentalButton
ExperimentalButton::ExperimentalButton(QWidget *parent) : experimental_mode(false), engageable(false), QPushButton(parent) {
  setFixedSize(btn_size, btn_size);

  experimental_img = loadPixmap("../assets/img_experimental.svg", {img_size, img_size});
  QObject::connect(this, &QPushButton::clicked, this, &ExperimentalButton::changeMode);
}

void ExperimentalButton::changeMode() {
  const auto cp = (*uiState()->sm)["carParams"].getCarParams();
  bool can_change = hasLongitudinalControl(cp) && params.getBool("ExperimentalModeConfirmed");
  if (can_change) {
    params.putBool("ExperimentalMode", !experimental_mode);
  }
}

void ExperimentalButton::updateState(const UIState &s) {
  const auto cs = (*s.sm)["controlsState"].getControlsState();
  bool eng = cs.getEngageable() || cs.getEnabled();
  if ((cs.getExperimentalMode() != experimental_mode) || (eng != engageable)) {
    engageable = eng;
    experimental_mode = cs.getExperimentalMode();
    update();
  }
}

void ExperimentalButton::paintEvent(QPaintEvent *event) {
  // No logo on the driving screen. Only the experimental mode icon is drawn, while that mode is on.
  // The button itself still works as before: tapping the corner switches experimental mode.
  if (!experimental_mode) return;

  QPainter p(this);
  drawIcon(p, QPoint(btn_size / 2, btn_size / 2), experimental_img, QColor(25, 120, 150, 0), (isDown() || !engageable) ? 0.6 : 1.0);
}

// BrightnessButton
BrightnessButton::BrightnessButton(QWidget *parent) : QPushButton(parent) {
  setFixedSize(btn_size, btn_size);
  setVisible(false);  // shown and placed by the driving screen
  QObject::connect(this, &QPushButton::clicked, [this]() {
    device()->setDim(!device()->dimOn());
    updateState();
  });
}

void BrightnessButton::updateState() {
  const bool d = device()->dimOn();
  if (d != dim) {
    dim = d;
    update();
  }
}

void BrightnessButton::paintEvent(QPaintEvent *event) {
  QPainter p(this);
  p.setRenderHint(QPainter::Antialiasing);
  const QPointF c(btn_size / 2.0, btn_size / 2.0);
  p.setPen(Qt::NoPen);
  p.setBrush(QColor(0, 0, 0, 166));
  p.drawEllipse(c, btn_size / 2.0, btn_size / 2.0);
  p.setOpacity(isDown() ? 0.6 : 1.0);

  if (dim) {
    // crescent moon: the screen is dimmed
    QPainterPath moon, cut;
    moon.addEllipse(c + QPointF(-4, 2), 46, 46);
    cut.addEllipse(c + QPointF(20, -16), 40, 40);
    p.setBrush(QColor(255, 214, 102));
    p.drawPath(moon.subtracted(cut));
  } else {
    // sun: normal brightness
    p.setBrush(Qt::white);
    p.drawEllipse(c, 24, 24);
    p.setPen(QPen(Qt::white, 10, Qt::SolidLine, Qt::RoundCap));
    for (int i = 0; i < 8; i++) {
      const qreal a = i * M_PI / 4;
      p.drawLine(c + QPointF(40 * qCos(a), 40 * qSin(a)), c + QPointF(56 * qCos(a), 56 * qSin(a)));
    }
  }
}

// MapSettingsButton
MapSettingsButton::MapSettingsButton(QWidget *parent) : QPushButton(parent) {
  setFixedSize(btn_size, btn_size);
  settings_img = loadPixmap("../assets/navigation/icon_directions_outlined.svg", {img_size, img_size});

  // hidden by default, made visible if map is created (has prime or mapbox token)
  setVisible(false);
  setEnabled(false);
}

void MapSettingsButton::paintEvent(QPaintEvent *event) {
  QPainter p(this);
  drawIcon(p, QPoint(btn_size / 2, btn_size / 2), settings_img, QColor(0, 0, 0, 166), isDown() ? 0.6 : 1.0);
}
