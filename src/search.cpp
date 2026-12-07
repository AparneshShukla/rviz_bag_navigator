// SPDX-License-Identifier: Apache-2.0
#include "rviz_bag_navigator/search.hpp"

#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonValue>
#include <QStringList>

#include <algorithm>

namespace rviz_bag_navigator
{

RuleMatcher::RuleMatcher(const SearchRule & rule, bool case_sensitive)
: regex_(rule.regex),
  cs_(case_sensitive ? Qt::CaseSensitive : Qt::CaseInsensitive)
{
  for (QString t : rule.pattern.split(';')) {
    t = t.trimmed();
    if (t.isEmpty()) {
      continue;
    }
    Term term;
    if (t.startsWith('!')) {
      term.negate = true;
      t = t.mid(1).trimmed();
      if (t.isEmpty()) {
        continue;
      }
    }
    term.plain = t;
    if (regex_) {
      QRegularExpression::PatternOptions opts = QRegularExpression::MultilineOption;
      if (!case_sensitive) {
        opts |= QRegularExpression::CaseInsensitiveOption;
      }
      term.re = QRegularExpression(t, opts);
      if (!term.re.isValid()) {
        error_ = QString("bad regex '%1': %2").arg(t, term.re.errorString());
        return;
      }
    }
    terms_.push_back(term);
  }
}

bool RuleMatcher::termMatches(const Term & term, const QString & text) const
{
  return regex_ ? term.re.match(text).hasMatch() : text.contains(term.plain, cs_);
}

bool RuleMatcher::matches(const QString & text) const
{
  for (const auto & term : terms_) {
    if (termMatches(term, text) == term.negate) {
      return false;
    }
  }
  return true;
}

int RuleMatcher::termIndex(const Term & term, const QString & text, int * len) const
{
  if (regex_) {
    const auto m = term.re.match(text);
    if (!m.hasMatch()) {
      return -1;
    }
    *len = m.capturedLength();
    return m.capturedStart();
  }
  *len = term.plain.size();
  return text.indexOf(term.plain, 0, cs_);
}

QString RuleMatcher::snippet(const QString & text) const
{
  // Messages are often one long line (e.g. a JSON string), so the start of the line says
  // nothing: show a window around the first match instead, "...before MATCH after...".
  constexpr int kBefore = 24;
  constexpr int kTotal = 160;
  for (const auto & term : terms_) {
    if (term.negate) {
      continue;
    }
    int len = 0;
    const int at = termIndex(term, text, &len);
    if (at < 0) {
      continue;
    }
    int from = text.lastIndexOf('\n', at) + 1;  // start of the matching line
    const bool cut_front = at - from > kBefore;
    if (cut_front) {
      from = at - kBefore;
    }
    int to = text.indexOf('\n', at + len);
    if (to < 0) {
      to = text.size();
    }
    const bool cut_back = to - from > kTotal;
    if (cut_back) {
      to = from + std::max(kTotal, at + len - from);
    }
    // escaped quotes of JSON-in-a-string are just noise in a one-line preview
    QString out = text.mid(from, to - from).simplified().replace("\\\"", "\"");
    if (cut_front) {
      out.prepend(QStringLiteral("…"));
    }
    if (cut_back) {
      out.append(QStringLiteral("…"));
    }
    return out;
  }
  // No positive term: show the start of the message on one line.
  return text.simplified().left(kTotal);
}

QRegularExpression RuleMatcher::highlightPattern() const
{
  QStringList parts;
  for (const auto & term : terms_) {
    if (!term.negate) {
      parts << (regex_ ? "(?:" + term.plain + ")" : QRegularExpression::escape(term.plain));
    }
  }
  if (parts.isEmpty()) {
    return QRegularExpression();
  }
  QRegularExpression::PatternOptions opts = QRegularExpression::NoPatternOption;
  if (cs_ == Qt::CaseInsensitive) {
    opts |= QRegularExpression::CaseInsensitiveOption;
  }
  return QRegularExpression(parts.join('|'), opts);
}

namespace
{

// `"..."` as written by MessageFormatter::quote (only \" and \\ are escaped).
QString unquote(const QString & q)
{
  QString out;
  out.reserve(q.size());
  for (int i = 1; i + 1 < q.size(); ++i) {
    if (q[i] == '\\' && i + 2 < q.size()) {
      ++i;
    }
    out += q[i];
  }
  return out;
}

bool looksLikeJson(const QString & s)
{
  const QString t = s.trimmed();
  return (t.startsWith('{') && t.endsWith('}')) || (t.startsWith('[') && t.endsWith(']'));
}

// "  key: "<json>"" -> (indent+key, json). Empty json when the line is not such a field.
const QRegularExpression & quotedFieldRe()
{
  static const QRegularExpression re(R"(^(\s*(?:-\s+)?[\w\[\]]*:?\s*)(".*")\s*$)");
  return re;
}

QString jsonOf(const QString & text)
{
  if (looksLikeJson(text)) {
    return text.trimmed();
  }
  for (const auto & line : text.split('\n')) {
    const auto m = quotedFieldRe().match(line);
    if (m.hasMatch()) {
      const QString inner = unquote(m.captured(2));
      if (looksLikeJson(inner)) {
        return inner;
      }
    }
  }
  return QString();
}

}  // namespace

QString reindentJson(const QString & json)
{
  QString out;
  out.reserve(json.size() * 2);
  int depth = 0;
  bool in_str = false;
  auto newline = [&out, &depth]() {
      out += '\n';
      out += QString(depth * 2, ' ');
    };
  for (int i = 0; i < json.size(); ++i) {
    const QChar c = json[i];
    if (in_str) {
      out += c;
      if (c == '\\' && i + 1 < json.size()) {
        out += json[++i];
      } else if (c == '"') {
        in_str = false;
      }
      continue;
    }
    if (c.isSpace()) {
      continue;
    }
    switch (c.unicode()) {
      case '"': in_str = true; out += c; break;
      case '{': case '[': {
          int j = i + 1;
          while (j < json.size() && json[j].isSpace()) {++j;}
          if (j < json.size() && (json[j] == '}' || json[j] == ']')) {  // {} / []
            out += c;
            out += json[j];
            i = j;
            break;
          }
          out += c;
          ++depth;
          newline();
          break;
        }
      case '}': case ']': depth = std::max(0, depth - 1); newline(); out += c; break;
      case ',': out += c; newline(); break;
      case ':': out += ": "; break;
      default: out += c;
    }
  }
  return out;
}

QString prettyMessageText(const QString & text)
{
  if (looksLikeJson(text)) {
    return reindentJson(text);
  }
  QStringList out;
  for (const auto & line : text.split('\n')) {
    const auto m = quotedFieldRe().match(line);
    if (m.hasMatch()) {
      const QString inner = unquote(m.captured(2));
      if (looksLikeJson(inner)) {
        const QString head = m.captured(1).trimmed();
        const int indent = static_cast<int>(line.size() - line.trimmed().size());
        // keep the field name on its own line, the JSON below it
        const QString pad(indent + 2, ' ');
        out << QString(indent, ' ') + head;
        for (const auto & jl : reindentJson(inner).split('\n')) {
          out << pad + jl;
        }
        continue;
      }
    }
    out << line;
  }
  return out.join('\n');
}

QString jqQuery(const QString & text, const QString & path, QString * error)
{
  const QString json = jsonOf(text);
  if (json.isEmpty()) {
    *error = "no JSON in this message";
    return QString();
  }
  QJsonParseError perr;
  const QJsonDocument doc = QJsonDocument::fromJson(json.toUtf8(), &perr);
  if (doc.isNull()) {
    *error = "JSON does not parse (" + perr.errorString() + "); the message may be cut off";
    return QString();
  }
  QList<QJsonValue> cur{doc.isObject() ? QJsonValue(doc.object()) : QJsonValue(doc.array())};

  const QString p = path.trimmed();
  int i = 0;
  auto fail = [&](const QString & why) {
      const QString rest = p.mid(i).left(20);
      *error = rest.isEmpty() ? why : QString("%1 (at '%2')").arg(why, rest);
      return QString();
    };
  while (i < p.size()) {
    QList<QJsonValue> next;
    if (p[i] == '.' && (i + 1 >= p.size() || p[i + 1] == '.' || p[i + 1] == '[')) {
      ++i;  // "." alone / ".[0]"
      continue;
    }
    if (p[i] == '.') {
      ++i;
      QString key;
      if (i < p.size() && p[i] == '"') {
        const int end = p.indexOf('"', i + 1);
        if (end < 0) {
          return fail("unclosed quote");
        }
        key = p.mid(i + 1, end - i - 1);
        i = end + 1;
      } else {
        const int start = i;
        while (i < p.size() && p[i] != '.' && p[i] != '[') {++i;}
        key = p.mid(start, i - start).trimmed();
      }
      for (const auto & v : cur) {
        if (!v.isObject()) {
          return fail("not an object");
        }
        if (!v.toObject().contains(key)) {
          QStringList keys = v.toObject().keys();
          return fail("no key '" + key + "'; keys: " + keys.join(", "));
        }
        next << v.toObject().value(key);
      }
    } else if (p[i] == '[') {
      const int end = p.indexOf(']', i);
      if (end < 0) {
        return fail("unclosed [");
      }
      const QString idx = p.mid(i + 1, end - i - 1).trimmed();
      i = end + 1;
      for (const auto & v : cur) {
        if (!v.isArray()) {
          return fail("not an array");
        }
        const QJsonArray a = v.toArray();
        if (idx.isEmpty()) {
          for (const auto & e : a) {next << e;}
          continue;
        }
        bool ok = false;
        int n = idx.toInt(&ok);
        if (!ok) {
          return fail("index must be a number");
        }
        if (n < 0) {
          n += a.size();
        }
        if (n < 0 || n >= a.size()) {
          return fail(QString("index out of range (size %1)").arg(a.size()));
        }
        next << a.at(n);
      }
    } else if (p[i].isSpace()) {
      ++i;
      continue;
    } else {
      return fail("expected '.' or '['");
    }
    cur = next;
  }

  QStringList out;
  for (const auto & v : cur) {
    if (v.isObject()) {
      out << reindentJson(QString::fromUtf8(QJsonDocument(v.toObject()).toJson()));
    } else if (v.isArray()) {
      out << reindentJson(QString::fromUtf8(QJsonDocument(v.toArray()).toJson()));
    } else {
      // scalars: wrap in an array to serialise, then strip it
      const QString one = QString::fromUtf8(
        QJsonDocument(QJsonArray{v}).toJson(QJsonDocument::Compact));
      out << one.mid(1, one.size() - 2);
    }
  }
  return out.join('\n');
}

QColor ruleColor(int index)
{
  static const QColor palette[] = {
    QColor(220, 50, 47),    // red
    QColor(38, 139, 210),   // blue
    QColor(133, 153, 0),    // green
    QColor(211, 54, 130),   // magenta
    QColor(203, 75, 22),    // orange
    QColor(42, 161, 152),   // teal
    QColor(108, 113, 196),  // violet
    QColor(181, 137, 0),    // amber
  };
  constexpr int n = sizeof(palette) / sizeof(palette[0]);
  return palette[((index % n) + n) % n];
}

}  // namespace rviz_bag_navigator
