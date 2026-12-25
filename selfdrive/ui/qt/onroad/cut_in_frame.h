#pragma once

#include <QImage>
#include <QLinearGradient>
#include <QPainter>
#include <QPainterPath>
#include <QResizeEvent>
#include <QWidget>
#include <QtMath>

// Marks along the left screen edge. For the right side the same picture is drawn mirrored.
// FRAME_RED: red C-shaped frame, a car from the next lane is cutting in.
// LINE_AMBER: amber line down the edge, our own turn signal on that side is on.
// LINE_RED: the same line in red, the turn signal is on and the blind spot on that side reports a car.
enum SideFrameColor { FRAME_NONE = 0, FRAME_RED = 1, LINE_AMBER = 2, LINE_RED = 3 };

inline QImage makeCutInFrameImage(const QSize &sz, const QColor &red, const QColor &glow) {
  const qreal w = sz.width(), h = sz.height();
  const qreal t = 46;          // thickness of the frame
  const qreal r = 70;          // radius of the outer corners
  const qreal arm = w * 0.30;  // how far the top and bottom arms reach toward the middle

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

// A line down the left screen edge, as thick as the C-shaped frame and following the same rounded corners.
inline QImage makeSideLineImage(const QSize &sz, const QColor &line, const QColor &glow) {
  const qreal h = sz.height();
  const qreal t = 46;   // thickness, same as the frame
  const qreal r = 70;   // radius of the outer corners, same as the frame

  QImage img(QSize(qCeil(t) + 80, qMax(1, sz.height())), QImage::Format_ARGB32_Premultiplied);
  img.fill(Qt::transparent);

  QPainterPath outer, strip;
  outer.addRoundedRect(QRectF(0, 0, sz.width(), h), r, r);
  strip.addRect(QRectF(0, 0, t, h));
  const QPainterPath shape = outer.intersected(strip);

  QPainter p(&img);
  p.setRenderHint(QPainter::Antialiasing);
  p.setBrush(Qt::NoBrush);
  for (int i = 1; i <= 10; i++) {
    p.setPen(QPen(QColor(glow.red(), glow.green(), glow.blue(), 11), i * 12, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    p.drawPath(shape);
  }
  p.setPen(Qt::NoPen);
  p.fillPath(shape, line);
  return img;
}

// Transparent overlay covering the whole driving screen, border included. Each side has its own mark (SideFrameColor).
class CutInFrame : public QWidget {
public:
  explicit CutInFrame(QWidget *parent = nullptr) : QWidget(parent) {
    setAttribute(Qt::WA_TransparentForMouseEvents, true);
    setAttribute(Qt::WA_NoSystemBackground, true);
    hide();
  }

  void setSides(int left, int right) {
    left = qBound(0, left, 3);
    right = qBound(0, right, 3);
    if (left != left_ || right != right_) {
      left_ = left;
      right_ = right;
      setVisible(left_ != FRAME_NONE || right_ != FRAME_NONE);
      update();
    }
  }

protected:
  void resizeEvent(QResizeEvent *event) override {
    img_[FRAME_RED] = makeCutInFrameImage(event->size(), QColor(255, 66, 64), QColor(255, 40, 40));
    img_[LINE_AMBER] = makeSideLineImage(event->size(), QColor(255, 170, 0), QColor(255, 140, 0));
    img_[LINE_RED] = makeSideLineImage(event->size(), QColor(255, 66, 64), QColor(255, 40, 40));
  }

  void paintEvent(QPaintEvent *event) override {
    QPainter p(this);
    if (left_ != FRAME_NONE) {
      p.drawImage(0, 0, img_[left_]);
    }
    if (right_ != FRAME_NONE) {
      p.translate(width(), 0);
      p.scale(-1, 1);
      p.drawImage(0, 0, img_[right_]);
    }
  }

private:
  int left_ = FRAME_NONE;
  int right_ = FRAME_NONE;
  QImage img_[4];
};
