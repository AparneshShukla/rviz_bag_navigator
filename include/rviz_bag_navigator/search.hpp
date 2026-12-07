// SPDX-License-Identifier: Apache-2.0
#ifndef RVIZ_BAG_NAVIGATOR__SEARCH_HPP_
#define RVIZ_BAG_NAVIGATOR__SEARCH_HPP_

#include <QColor>
#include <QRegularExpression>
#include <QString>

#include <string>
#include <vector>

namespace rviz_bag_navigator
{

/// One search rule: which topic, what to look for, and the colour used on the timeline.
///
/// Pattern syntax (grep-like), terms separated by ';':
///   lost              message text contains "lost"
///   lost; zone_2      contains "lost" AND "zone_2"
///   lost; !recovered  contains "lost" AND NOT "recovered"
///   (empty)           every message on the topic
/// With `regex` on, every term is a regular expression, e.g.  data: "(lost|error)"
/// For OR, add a second rule for the same topic (it may use the same colour).
struct SearchRule
{
  bool enabled{true};
  std::string topic;
  QString pattern;
  bool regex{false};
  bool only_changes{false};  // skip messages identical to the previous one (timestamps ignored)
  bool plot{false};          // show its hits on the map (where the robot was)
  QColor color;
};

class RuleMatcher
{
public:
  RuleMatcher(const SearchRule & rule, bool case_sensitive);

  bool valid() const {return error_.isEmpty();}
  const QString & error() const {return error_;}

  bool matches(const QString & text) const;

  /// The line of `text` that matched (first positive term), for the results list.
  QString snippet(const QString & text) const;

  /// Matches any positive term, to highlight hits in the full message. Empty if none.
  QRegularExpression highlightPattern() const;

private:
  struct Term
  {
    bool negate{false};
    QString plain;
    QRegularExpression re;
  };
  bool termMatches(const Term & term, const QString & text) const;
  /// Where `term` matches in `text`: start, or -1; `len` gets the match length.
  int termIndex(const Term & term, const QString & text, int * len) const;

  std::vector<Term> terms_;
  bool regex_{false};
  Qt::CaseSensitivity cs_{Qt::CaseInsensitive};
  QString error_;
};

struct SearchHit
{
  double offset_s;   // seconds from bag start
  int rule;          // index into the rule list
  QString topic;
  QString snippet;   // the matching part of the message, on one line
  QString full;      // whole message text (capped)
};

/// Readable form of a formatted message: string fields that hold JSON (e.g. a std_msgs/String
/// `data: "{\"a\": 1}"`) are unescaped and indented, key order kept. Other lines are unchanged.
QString prettyMessageText(const QString & text);

/// Indent JSON text (2 spaces), keeping key order and number formatting. Tolerates cut-off JSON.
QString reindentJson(const QString & json);

/// jq-like query on the JSON in `text` (the message itself, or the first string field holding
/// JSON). Path: `.` `.key` `."odd key"` `[2]` `[]` (every element), chained, e.g.
/// `.summary.state`, `.items[].name`. Returns the pretty result, or an empty string with `error`.
QString jqQuery(const QString & text, const QString & path, QString * error);

/// Distinct, readable colours for rules 0, 1, 2, ...
QColor ruleColor(int index);

}  // namespace rviz_bag_navigator

#endif  // RVIZ_BAG_NAVIGATOR__SEARCH_HPP_
