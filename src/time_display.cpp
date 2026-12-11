#include "rviz_bag_navigator/time_display.hpp"

#include <QDate>
#include <QDateTime>
#include <QRegularExpression>
#include <QTime>

namespace rviz_bag_navigator
{

namespace
{

constexpr int64_t kNs = 1000000000LL;
constexpr int64_t kEpochLo = 946684800LL;    // 2000-01-01, in seconds
constexpr int64_t kEpochHi = 4102444800LL;   // 2100-01-01

TimeDisplay & state()
{
  static TimeDisplay d;
  return d;
}

QTimeZone & cachedZone()
{
  static QTimeZone z = QTimeZone::systemTimeZone();
  return z;
}

QTimeZone zoneFor(const QByteArray & id)
{
  if (!id.isEmpty() && QTimeZone::isTimeZoneIdAvailable(id)) {
    return QTimeZone(id);
  }
  return QTimeZone::systemTimeZone();
}

QDateTime toDateTime(int64_t ns, const QTimeZone & zone)
{
  return QDateTime::fromMSecsSinceEpoch(ns / 1000000, zone);
}

}  // namespace

const TimeDisplay & timeDisplay()
{
  return state();
}

void setTimeDisplay(const TimeDisplay & d)
{
  state() = d;
  cachedZone() = zoneFor(d.zone_id);
}

QTimeZone displayZone()
{
  return cachedZone();
}

QString zoneAbbrev(int64_t ns)
{
  const QTimeZone & zone = cachedZone();
  const QDateTime dt = toDateTime(ns, zone);
  const QString a = zone.abbreviation(dt);
  return a.isEmpty() ? zone.displayName(dt, QTimeZone::OffsetName) : a;
}

QString zoneLabel(const QByteArray & id)
{
  const QTimeZone zone = zoneFor(id);
  const QString abbrev = zone.abbreviation(QDateTime::currentDateTime());
  const QString name = id.isEmpty() ?
    "System zone: " + QString::fromUtf8(QTimeZone::systemTimeZoneId()) : QString::fromUtf8(id);
  return abbrev.isEmpty() ? name : name + " (" + abbrev + ")";
}

bool isEpochNs(int64_t ns)
{
  return ns >= kEpochLo * kNs && ns < kEpochHi * kNs;
}

QString fmtClock(int64_t ns, bool full)
{
  const QDateTime dt = toDateTime(ns, cachedZone());
  const int64_t sub = ns % kNs;
  if (full) {
    return dt.toString("yyyy-MM-dd HH:mm:ss") +
           QString(".%1 ").arg(sub / 1000000, 3, 10, QChar('0')) + zoneAbbrev(ns);
  }
  return dt.toString("HH:mm:ss") + QString(".%1").arg(sub / 10000000, 2, 10, QChar('0'));
}

std::optional<int64_t> parseClock(
  const QString & text, int64_t start_ns, int64_t end_ns, QString * error)
{
  static const QRegularExpression re(
    R"(^(?:(\d{4})-(\d{1,2})-(\d{1,2})[ T]+)?(\d{1,2}):(\d{2})(?::(\d{2})(?:\.(\d{1,9}))?)?$)");
  const auto m = re.match(text.trimmed());
  if (!m.hasMatch()) {
    if (error) {
      *error = "use a clock time such as 14:32, 14:32:05.5 or 2026-12-09 14:32:05";
    }
    return std::nullopt;
  }
  const QTime tod(
    m.captured(4).toInt(), m.captured(5).toInt(),
    m.captured(6).isEmpty() ? 0 : m.captured(6).toInt());
  if (!tod.isValid()) {
    if (error) {
      *error = "not a valid time of day";
    }
    return std::nullopt;
  }
  const int64_t frac_ns = m.captured(7).isEmpty() ? 0 :
    m.captured(7).leftJustified(9, QChar('0')).toLongLong();
  const QTimeZone & zone = cachedZone();
  auto at = [&](const QDate & date) {
      return QDateTime(date, tod, zone).toMSecsSinceEpoch() * 1000000 + frac_ns;
    };
  // A minute either side: "14:00" should still find a bag that starts at 14:00:00.4.
  const int64_t slack = 60 * kNs;
  auto inside = [&](int64_t ns) {return ns >= start_ns - slack && ns <= end_ns + slack;};
  auto outside = [&]() {
      if (error) {
        *error = QString("%1 is not in this bag, which runs from %2 to %3")
          .arg(text.trimmed(), fmtClock(start_ns, true), fmtClock(end_ns, true));
      }
      return std::nullopt;
    };

  if (!m.captured(1).isEmpty()) {
    const QDate date(m.captured(1).toInt(), m.captured(2).toInt(), m.captured(3).toInt());
    if (!date.isValid()) {
      if (error) {
        *error = "not a valid date";
      }
      return std::nullopt;
    }
    const int64_t ns = at(date);
    if (!inside(ns)) {
      return outside();
    }
    return ns;
  }
  // No date: the day (in the chosen zone) that puts it inside the bag.
  const QDate first = toDateTime(start_ns, zone).date().addDays(-1);
  const QDate last = toDateTime(end_ns, zone).date().addDays(1);
  for (QDate d = first; d <= last; d = d.addDays(1)) {
    const int64_t ns = at(d);
    if (inside(ns)) {
      return ns;
    }
  }
  return outside();
}

std::optional<int64_t> epochFieldNs(const QString & key, const QString & value)
{
  const QString k = key.toLower();
  if (!k.contains("time") && !k.contains("stamp")) {
    return std::nullopt;
  }
  const QString v = value.trimmed();
  bool ok = false;
  const qlonglong i = v.toLongLong(&ok);
  if (ok) {
    // seconds, ms, µs or ns since 1970: the ranges for 2000..2100 do not overlap
    for (const int64_t unit : {kNs, int64_t{1000000}, int64_t{1000}, int64_t{1}}) {
      const int64_t per_s = kNs / unit;
      if (i >= kEpochLo * per_s && i < kEpochHi * per_s) {
        return static_cast<int64_t>(i) * unit;
      }
    }
    return std::nullopt;
  }
  const double d = v.toDouble(&ok);
  if (!ok) {
    return std::nullopt;
  }
  for (const double per_s : {1.0, 1e3, 1e6}) {
    if (d >= kEpochLo * per_s && d < kEpochHi * per_s) {
      return static_cast<int64_t>(d / per_s * 1e9);
    }
  }
  return std::nullopt;
}

std::optional<int64_t> epochPairNs(const QString & sec, const QString & nanosec)
{
  bool ok_s = false, ok_n = false;
  const qlonglong s = sec.trimmed().toLongLong(&ok_s);
  const qlonglong n = nanosec.trimmed().toLongLong(&ok_n);
  if (!ok_s || !ok_n || n < 0 || n >= kNs || s < kEpochLo || s >= kEpochHi) {
    return std::nullopt;
  }
  return static_cast<int64_t>(s) * kNs + n;
}

}  // namespace rviz_bag_navigator
