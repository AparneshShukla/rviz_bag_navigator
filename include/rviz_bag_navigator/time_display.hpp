// Showing bag times as wall-clock times in a chosen time zone, and finding epoch times in
// messages.
#ifndef RVIZ_BAG_NAVIGATOR__TIME_DISPLAY_HPP_
#define RVIZ_BAG_NAVIGATOR__TIME_DISPLAY_HPP_

#include <QByteArray>
#include <QString>
#include <QTimeZone>

#include <cstdint>
#include <optional>

namespace rviz_bag_navigator
{

/// How bag times are shown. Process-wide: every panel and message view uses the same one.
struct TimeDisplay
{
  bool clock{false};     // false: mm:ss from the bag start; true: wall clock in `zone_id`
  QByteArray zone_id;    // IANA id such as "Asia/Kolkata"; empty = the system time zone
};

const TimeDisplay & timeDisplay();
void setTimeDisplay(const TimeDisplay & d);

/// The chosen zone (falls back to the system zone if the id is unknown).
QTimeZone displayZone();
/// Short name of the chosen zone at time `ns`, e.g. "IST", "UTC", "+0530".
QString zoneAbbrev(int64_t ns);
/// Name for menus: "Asia/Kolkata (IST)".
QString zoneLabel(const QByteArray & id);

/// Nanoseconds since 1970 that fall between 2000 and 2100: a real date, not sim time or
/// time since boot.
bool isEpochNs(int64_t ns);

/// "14:32:05.12" (short) or "2026-12-09 14:32:05.123 IST" (full), in the chosen zone.
QString fmtClock(int64_t ns, bool full);

/// Clock time typed by the user, in the chosen zone: "14:32", "14:32:05.5", or with a date
/// "2026-12-09 14:32:05". Without a date, the day is the one that puts the time inside
/// [start_ns, end_ns]. Returns nothing (and sets `error`) if it cannot be read or is
/// outside the bag.
std::optional<int64_t> parseClock(
  const QString & text, int64_t start_ns, int64_t end_ns, QString * error);

/// For a message field: if `key` names a time (contains "time" or "stamp") and `value` is a
/// number of seconds, ms, µs or ns since 1970 within 2000..2100, its nanoseconds.
std::optional<int64_t> epochFieldNs(const QString & key, const QString & value);

/// For a sec / nanosec pair (builtin_interfaces/Time; also ROS 1 style secs / nsecs).
std::optional<int64_t> epochPairNs(const QString & sec, const QString & nanosec);

}  // namespace rviz_bag_navigator

#endif  // RVIZ_BAG_NAVIGATOR__TIME_DISPLAY_HPP_
