#pragma once

#include <QString>

struct Recording;
struct SessionSummary;

// PDF reports: a cleaning run (summary, charts, event log) and the
// commissioning record. Laid out with QTextDocument, printed with QPdfWriter.
namespace ReportBuilder {

// screen = for the Runs page (follows the light/dark palette) rather than paper.
QString sessionHtml(const SessionSummary &s, bool withChart, bool screen = false);
bool writeSessionPdf(const QString &path, const SessionSummary &s, const Recording *recording, QString *error = nullptr);
bool writeHtmlPdf(const QString &path, const QString &title, const QString &bodyHtml, QString *error = nullptr);

}  // namespace ReportBuilder
