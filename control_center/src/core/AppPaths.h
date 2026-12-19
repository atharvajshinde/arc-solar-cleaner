#pragma once

#include <QString>
#include <QStringList>

// Where the Control Center keeps its data (XDG: ~/.local/share/ProjectARC/arc-control-center/).
namespace AppPaths {
QString dataDir();
QString sessionsDir();
QString recordingsDir();
QString journalDir();
QString documentsDir();  // default for exported reports
// firmware.bin files PlatformIO built in this checkout, newest first.
QStringList firmwareBuildCandidates();
}  // namespace AppPaths
