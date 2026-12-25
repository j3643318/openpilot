#pragma once

#include <QImage>
#include <QLinearGradient>
#include <QPainter>
#include <QPainterPath>
#include <QResizeEvent>
#include <QWidget>
#include <QtMath>

// Red C-shaped frame along the left screen edge, shown when a car from the next lane is cutting in.
// For a car coming from the right the same picture is drawn mirrored.
inline QImage makeCutInFrameImage(const QSize &sz) {
  const qreal w = sz.width(), h = sz.height();
  const qreal t = 46;          // thickness of the frame
  const qreal r = 70;          // radius of the outer corners
  const qreal arm = w * 0.30;  // how far the top and bottom arms reach toward the middle
  const QColor red(255, 66, 64);   // the frame itself
  const QColor glow(255, 40, 40);  // soft glow around it

  QImage img(QSize(qMax(1, qCeil(arm) + 1), qMax(1, sz.height())), QImage::Format_ARGB32_Premultiplied);
  img.fill(Qt::transparent);

  QPainterPath outer, inner;
  outer.addRoundedRect(QRectF(0, 0, arm + 2 * r, h), r, r);
  inner.addRoundedRect(QRectF(t, t, arm + 2 * r, h - 2 * t), r - t / 2, r - t / 2);
  const QPainterPath shape = outer.subtracted(inner);

  QPainter p(&img);
  p.setRenderHint(QPainter::Antialiasing);

  // soft glow: outlines that get wider and wider, each one faint
  p.setBrush(Qt::NoBrush);
  for (int i = 1; i <= 10; i++) {
    p.setPen(QPen(QColor(glow.red(), glow.green(), glow.blue(), 11), i * 12, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    p.drawPath(shape);
  }
  p.setPen(Qt::NoPen);
  p.fillPath(shape, red);

  // fade the two arms out toward the middle of the screen
  QLinearGradient fade(0, 0, arm, 0);
  fade.setColorAt(0.0, QColor(0, 0, 0, 255));
  fade.setColorAt(0.55, QColor(0, 0, 0, 255));
  fade.setColorAt(0.70, QColor(0, 0, 0, 210));
  fade.setColorAt(0.85, QColor(0, 0, 0, 128));
  fade.setColorAt(1.0, QColor(0, 0, 0, 0));
  p.setCompositionMode(QPainter::CompositionMode_DestinationIn);
  p.fillRect(img.rect(), fade);
  return img;
}

// Transparent overlay covering the whole driving screen, border included. side: 0 = hidden, 1 = left, 2 = right
class CutInFrame : public QWidget {
public:
  explicit CutInFrame(QWidget *parent = nullptr) : QWidget(parent) {
    setAttribute(Qt::WA_TransparentForMouseEvents, true);
    setAttribute(Qt::WA_NoSystemBackground, true);
    hide();
  }

  void setSide(int side) {
    if (side != side_) {
      side_ = side;
      setVisible(side_ != 0);
      update();
    }
  }

protected:
  void resizeEvent(QResizeEvent *event) override {
    img_ = makeCutInFrameImage(event->size());
  }

  void paintEvent(QPaintEvent *event) override {
    if (side_ == 0 || img_.isNull()) return;
    QPainter p(this);
    if (side_ == 2) {
      p.translate(width(), 0);
      p.scale(-1, 1);
    }
    p.drawImage(0, 0, img_);
  }

private:
  int side_ = 0;
  QImage img_;
};
