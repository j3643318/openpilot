#pragma once

#include <QImage>
#include <QLinearGradient>
#include <QPainter>
#include <QPainterPath>
#include <QResizeEvent>
#include <QWidget>
#include <QtMath>

// C-shaped frame along the left screen edge. For the right side the same picture is drawn mirrored.
// Red: a car from the next lane is cutting in. Amber: our own turn signal on that side is on.
enum SideFrameColor { FRAME_NONE = 0, FRAME_RED = 1, FRAME_AMBER = 2 };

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

// Transparent overlay covering the whole driving screen, border included. Each side has its own colour (SideFrameColor).
class CutInFrame : public QWidget {
public:
  explicit CutInFrame(QWidget *parent = nullptr) : QWidget(parent) {
    setAttribute(Qt::WA_TransparentForMouseEvents, true);
    setAttribute(Qt::WA_NoSystemBackground, true);
    hide();
  }

  void setSides(int left, int right) {
    left = qBound(0, left, 2);
    right = qBound(0, right, 2);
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
    img_[FRAME_AMBER] = makeCutInFrameImage(event->size(), QColor(255, 170, 0), QColor(255, 140, 0));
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
  QImage img_[3];
};
