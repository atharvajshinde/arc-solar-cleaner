#include "Theme.h"

#include <QApplication>
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QFontDatabase>
#include <QPainter>
#include <QSvgRenderer>

namespace Theme {

bool isDark(const QPalette &p)
{
    return p.color(QPalette::Window).lightnessF() < 0.45;
}

bool isDark()
{
    return isDark(QApplication::palette());
}

QColor mix(const QColor &a, const QColor &b, double t)
{
    t = std::clamp(t, 0.0, 1.0);
    return QColor::fromRgbF(float(a.redF() + (b.redF() - a.redF()) * t), float(a.greenF() + (b.greenF() - a.greenF()) * t),
                            float(a.blueF() + (b.blueF() - a.blueF()) * t), float(a.alphaF() + (b.alphaF() - a.alphaF()) * t));
}

QColor alpha(QColor c, int a)
{
    c.setAlpha(std::clamp(a, 0, 255));
    return c;
}

QColor text()
{
    return QApplication::palette().color(QPalette::WindowText);
}

QColor mutedText()
{
    const QPalette p = QApplication::palette();
    return mix(p.color(QPalette::WindowText), p.color(QPalette::Window), 0.42);
}

QColor frame()
{
    const QPalette p = QApplication::palette();
    return mix(p.color(QPalette::WindowText), p.color(QPalette::Window), isDark(p) ? 0.78 : 0.82);
}

QColor surface()
{
    const QPalette p = QApplication::palette();
    return isDark(p) ? mix(p.color(QPalette::Window), p.color(QPalette::Base), 0.55) : p.color(QPalette::Base);
}

QColor sunken()
{
    const QPalette p = QApplication::palette();
    return isDark(p) ? p.color(QPalette::Base).darker(108) : mix(p.color(QPalette::Base), p.color(QPalette::Window), 0.35);
}

QColor tone(Tone t)
{
    const bool dark = isDark();
    switch (t) {
    case Tone::Info: return dark ? QColor(0x3d, 0xae, 0xe9) : QColor(0x29, 0x80, 0xb9);
    case Tone::Good: return dark ? QColor(0x2e, 0xcc, 0x71) : QColor(0x1e, 0x9e, 0x52);
    case Tone::Warning: return dark ? QColor(0xf6, 0x9b, 0x22) : QColor(0xd3, 0x6b, 0x00);
    case Tone::Danger: return dark ? QColor(0xf0, 0x55, 0x60) : QColor(0xda, 0x44, 0x53);
    case Tone::Muted: return mutedText();
    case Tone::Neutral: break;
    }
    return text();
}

QColor toneBackground(Tone t)
{
    const QColor base = QApplication::palette().color(QPalette::Window);
    return mix(base, tone(t), isDark() ? 0.22 : 0.12);
}

Tone stateTone(RobotState s)
{
    switch (s) {
    case RobotState::Advance:
    case RobotState::Return:
    case RobotState::Reversal: return Tone::Info;
    case RobotState::Paused:
    case RobotState::Parking:
    case RobotState::Cooldown: return Tone::Warning;
    case RobotState::EStop: return Tone::Danger;
    case RobotState::Idle: return Tone::Good;
    case RobotState::Unknown: break;
    }
    return Tone::Muted;
}

QColor stateColor(RobotState s)
{
    const bool dark = isDark();
    switch (s) {
    case RobotState::Idle: return dark ? QColor(0x95, 0xa5, 0xa6) : QColor(0x7f, 0x8c, 0x8d);
    case RobotState::Advance: return dark ? QColor(0x3d, 0xae, 0xe9) : QColor(0x29, 0x80, 0xb9);
    case RobotState::Reversal: return dark ? QColor(0xb3, 0x7f, 0xe0) : QColor(0x8e, 0x44, 0xad);
    case RobotState::Return: return dark ? QColor(0x1a, 0xbc, 0x9c) : QColor(0x16, 0xa0, 0x85);
    case RobotState::Paused: return dark ? QColor(0xfd, 0xbc, 0x4b) : QColor(0xc9, 0x8b, 0x00);
    case RobotState::EStop: return tone(Tone::Danger);
    case RobotState::Parking: return tone(Tone::Warning);
    case RobotState::Cooldown: return dark ? QColor(0xe6, 0x7e, 0x22) : QColor(0xc0, 0x5a, 0x00);
    case RobotState::Unknown: break;
    }
    return mutedText();
}

QFont monoFont(double scale)
{
    QFont f = QFontDatabase::systemFont(QFontDatabase::FixedFont);
    if (scale != 1.0) f.setPointSizeF(f.pointSizeF() * scale);
    return f;
}

QFont scaledFont(double scale, bool bold)
{
    QFont f = QApplication::font();
    f.setPointSizeF(f.pointSizeF() * scale);
    f.setBold(bold);
    return f;
}

void ensureIconTheme()
{
    if (!QIcon::themeName().isEmpty() && QIcon::themeName() != QLatin1String("hicolor")) return;
    // Without a desktop platform theme (offscreen, bare X11) Qt only searches its own resources.
    QStringList paths = QIcon::themeSearchPaths();
    QStringList dataDirs = qEnvironmentVariable("XDG_DATA_DIRS", QStringLiteral("/usr/local/share:/usr/share")).split(QLatin1Char(':'));
    dataDirs.prepend(QDir::homePath() + QStringLiteral("/.local/share"));
    for (const QString &d : std::as_const(dataDirs)) {
        const QString icons = d + QStringLiteral("/icons");
        if (!paths.contains(icons) && QDir(icons).exists()) paths << icons;
    }
    QIcon::setThemeSearchPaths(paths);
    QIcon::setFallbackThemeName(QStringLiteral("hicolor"));
    const bool dark = isDark();
    for (const QString &name : dark ? QStringList{QStringLiteral("breeze-dark"), QStringLiteral("breeze")}
                                    : QStringList{QStringLiteral("breeze"), QStringLiteral("breeze-dark")}) {
        if (QDir(QStringLiteral("/usr/share/icons/") + name).exists()) {
            QIcon::setThemeName(name);
            return;
        }
    }
}

QIcon icon(const QString &name, QStyle::StandardPixmap fallback)
{
    if (QIcon::hasThemeIcon(name)) return QIcon::fromTheme(name);
    if (fallback != QStyle::SP_CustomBase) return QApplication::style()->standardIcon(fallback);
    return {};
}

QIcon iconAny(const QStringList &names, QStyle::StandardPixmap fallback)
{
    for (const QString &n : names) {
        if (QIcon::hasThemeIcon(n)) return QIcon::fromTheme(n);
    }
    return fallback != QStyle::SP_CustomBase ? QApplication::style()->standardIcon(fallback) : QIcon();
}

QIcon stopGlyph()
{
    QIcon ic;
    for (int px : {16, 22, 32, 44}) {
        QPixmap pm(px, px);
        pm.fill(Qt::transparent);
        QPainter p(&pm);
        p.setRenderHint(QPainter::Antialiasing);
        p.setPen(Qt::NoPen);
        p.setBrush(Qt::white);
        const qreal m = px * 0.22;
        p.drawRoundedRect(QRectF(m, m, px - 2 * m, px - 2 * m), px * 0.1, px * 0.1);
        ic.addPixmap(pm);
    }
    return ic;
}

QString stopButtonStyle(const QString &className, const QString &objectName)
{
    const QString sel = className + QLatin1Char('#') + objectName;
    return QStringLiteral("%1{background:#da4453;color:white;border:1px solid #b8323f;border-radius:5px;"
                          "padding:5px 16px;font-weight:bold;}"
                          "%1:hover{background:#e5505f;}"
                          "%1:pressed{background:#b8323f;}"
                          "%1:disabled{background:palette(button);color:palette(mid);border-color:palette(mid);}")
        .arg(sel);
}

QIcon appIcon()
{
    static const QIcon ic(QStringLiteral(":/arc/icons/arc-control-center.svg"));
    return ic;
}

QPixmap mark(int px, const QColor &color)
{
    QFile f(QStringLiteral(":/arc/icons/arc_mark.svg"));
    if (!f.open(QIODevice::ReadOnly)) return {};
    QByteArray svg = f.readAll();
    svg.replace("#ECEAE4", color.name().toLatin1());
    QSvgRenderer r(svg);
    const qreal dpr = qApp->devicePixelRatio();
    const QSizeF size = r.defaultSize().scaled(px, px, Qt::KeepAspectRatio);
    QPixmap pm((size * dpr).toSize());
    pm.fill(Qt::transparent);
    QPainter p(&pm);
    r.render(&p);
    pm.setDevicePixelRatio(dpr);
    return pm;
}

QString formatClock(qint64 ms)
{
    return QDateTime::fromMSecsSinceEpoch(ms).toString(QStringLiteral("HH:mm:ss"));
}

QString formatDurationShort(qint64 ms)
{
    const qint64 s = std::max<qint64>(0, ms / 1000);
    if (s >= 3600) return QStringLiteral("%1:%2:%3").arg(s / 3600).arg((s % 3600) / 60, 2, 10, QLatin1Char('0'))
                              .arg(s % 60, 2, 10, QLatin1Char('0'));
    return QStringLiteral("%1:%2").arg(s / 60).arg(s % 60, 2, 10, QLatin1Char('0'));
}

QString formatAgo(qint64 ms)
{
    if (ms < 0) return QApplication::translate("Theme", "never");
    if (ms < 1500) return QApplication::translate("Theme", "just now");
    if (ms < 90000) return QApplication::translate("Theme", "%1 s ago").arg(ms / 1000);
    if (ms < 5400000) return QApplication::translate("Theme", "%1 min ago").arg(ms / 60000);
    return QApplication::translate("Theme", "%1 h ago").arg(ms / 3600000);
}

}  // namespace Theme
