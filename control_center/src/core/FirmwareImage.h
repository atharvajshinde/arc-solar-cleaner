#pragma once

#include <QByteArray>
#include <QDateTime>
#include <QString>

// What a firmware.bin is, before it is sent to the robot.
struct FirmwareImage {
    QString path;
    qint64 size = 0;
    QDateTime modified;
    QByteArray sha256;
    bool espImage = false;     // starts with the ESP32 image magic byte (0xE9)
    QString chip;              // "ESP32", "ESP32-S3", ...
    bool arcFirmware = false;  // contains the A.R.C. firmware's own strings
    QString arcVersion;        // e.g. "2.1.0", detected next to the boot banner (may be empty)
    QString idfVersion;        // from esp_app_desc_t (the Arduino core's, for PlatformIO builds)
    QString error;             // why it must not be uploaded; empty when fine
    QString warning;           // uploadable, but the operator should know

    bool uploadable() const { return error.isEmpty(); }

    static FirmwareImage inspect(const QString &path);
    static constexpr qint64 kMaxAppSize = 0x140000;  // default 1.25 MB OTA app partition
};
