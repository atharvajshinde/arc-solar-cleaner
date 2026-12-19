#pragma once

#include <QColor>
#include <QFont>
#include <QIcon>
#include <QPalette>
#include <QStyle>

#include "Protocol.h"

// Colours and fonts on top of the desktop palette (Breeze in light or dark), so
// the custom widgets look native and stay legible in either scheme.
namespace Theme {

enum class Tone { Neutral, Info, Good, Warning, Danger, Muted };

bool isDark(const QPalette &p);
bool isDark();
QColor tone(Tone t);
QColor toneBackground(Tone t);  // a faint tint for message bars and banners
QColor stateColor(RobotState s);
Tone stateTone(RobotState s);
QColor mix(const QColor &a, const QColor &b, double t);
QColor alpha(QColor c, int a);
QColor text();
QColor mutedText();
QColor frame();
QColor surface();      // card background
QColor sunken();       // chart plot area

QFont monoFont(double pointSizeScale = 1.0);
QFont scaledFont(double scale, bool bold = false);

// Freedesktop icon from the theme (Breeze), else a Qt standard icon.
QIcon icon(const QString &name, QStyle::StandardPixmap fallback = QStyle::SP_CustomBase);
// First of several theme names that exists.
QIcon iconAny(const QStringList &names, QStyle::StandardPixmap fallback = QStyle::SP_CustomBase);
QIcon appIcon();
// Style sheet for a red STOP button (object name selector).
// A white square "stop" glyph that reads on the red STOP buttons.
QIcon stopGlyph();
QString stopButtonStyle(const QString &className, const QString &objectName);
QPixmap mark(int px, const QColor &color);

// Breeze icons for the offscreen platform or a desktop without a theme.
void ensureIconTheme();

QString formatClock(qint64 ms);              // 14:03:20
QString formatDurationShort(qint64 ms);      // 4:05 or 1:02:03
QString formatAgo(qint64 ms);                // "12 s ago"

}  // namespace Theme
