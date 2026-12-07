// SPDX-License-Identifier: Apache-2.0
#include "rviz_bag_navigator/search.hpp"

#include <QStringList>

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

QString RuleMatcher::snippet(const QString & text) const
{
  const QStringList lines = text.split('\n');
  for (const auto & term : terms_) {
    if (term.negate) {
      continue;
    }
    for (const auto & line : lines) {
      if (termMatches(term, line)) {
        return line.trimmed();
      }
    }
  }
  // No positive term (or it spans lines): show the start of the message on one line.
  return text.simplified().left(200);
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
