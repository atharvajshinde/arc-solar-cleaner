#pragma once

#include <QString>

namespace AppInfo {

inline QString version()
{
    return QStringLiteral(ARC_CC_VERSION);
}

inline QString appId()
{
    return QStringLiteral(ARC_CC_APP_ID);
}

inline QString displayName()
{
    return QStringLiteral("A.R.C. Control Center");
}

inline QString nameAndVersion()
{
    return displayName() + QLatin1Char(' ') + version();
}

}  // namespace AppInfo
