// SPDX-License-Identifier: Apache-2.0
#include "rviz_bag_navigator/message_view.hpp"

#include <QApplication>
#include <QClipboard>
#include <QComboBox>
#include <QFontDatabase>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QPlainTextEdit>
#include <QScrollBar>
#include <QStackedWidget>
#include <QSyntaxHighlighter>
#include <QTextCursor>
#include <QToolButton>
#include <QTreeWidget>
#include <QStyledItemDelegate>
#include <QVBoxLayout>
#include <QStyle>
#include <QWheelEvent>
#include <QSplitter>
#include <QShortcut>
#include <QPushButton>
#include <QDialog>
#include <QAbstractTextDocumentLayout>
#include <QFrame>
#include <QMouseEvent>
#include <QTextBlock>
#include <QTextDocument>
#include <QTimer>

#include <algorithm>
#include <functional>
#include <utility>

#include "rviz_bag_navigator/profile.hpp"
#include "rviz_bag_navigator/search.hpp"
#include "rviz_bag_navigator/time_display.hpp"

namespace rviz_bag_navigator
{

namespace
{

// Mid-tone colours: readable on light and dark themes.
const QColor kKeyColor(38, 139, 210);
const QColor kStringColor(110, 140, 0);
const QColor kNumberColor(211, 54, 130);
const QColor kDimColor(130, 130, 130);
const QColor kMarkColor(255, 214, 0);

constexpr int kPathRole = Qt::UserRole;        // field path ("header.stamp" / ".a.b" for JSON)
constexpr int kValueRole = Qt::UserRole + 1;   // full value, for Copy
constexpr int kJsonRole = Qt::UserRole + 2;    // node lives inside JSON (jq path usable)
constexpr int kEntryRole = Qt::UserRole + 3;   // top-level item of a history entry
constexpr int kLazyRole = Qt::UserRole + 4;    // body of a history entry not built yet


bool looksLikeJson(const QString & s)
{
  const QString t = s.trimmed();
  return (t.startsWith('{') && t.endsWith('}')) || (t.startsWith('[') && t.endsWith(']'));
}

// `"..."` as written by MessageFormatter (only \" and \\ are escaped).
QString unquote(const QString & q)
{
  QString out;
  out.reserve(q.size());
  const int end = q.endsWith('"') && q.size() > 1 ? q.size() - 1 : q.size();
  for (int i = 1; i < end; ++i) {
    if (q[i] == '\\' && i + 1 < end) {
      ++i;
    }
    out += q[i];
  }
  return out;
}

bool isIdentifier(const QString & k)
{
  static const QRegularExpression re("^[A-Za-z_][A-Za-z0-9_]*$");
  return re.match(k).hasMatch();
}

QTreeWidgetItem * newItem(QTreeWidgetItem * parent, const QString & key)
{
  auto * item = new QTreeWidgetItem(parent);
  item->setText(0, key);
  item->setForeground(0, kKeyColor);
  return item;
}

void setValue(QTreeWidgetItem * item, const QString & shown, const QColor & color)
{
  item->setText(1, shown);
  item->setForeground(1, color);
  item->setData(1, kValueRole, shown);
  if (shown.size() > 60) {
    item->setToolTip(1, shown.left(3000));
  }
}

// Order-preserving JSON reader that builds tree items as it goes. Copes with cut-off text:
// whatever was read stays, and the rest is shown as "(cut off)".
class JsonTree
{
public:
  explicit JsonTree(const QString & s)
  : s_(s) {}

  bool fill(QTreeWidgetItem * item, const QString & path) {return value(item, path);}

private:
  void ws()
  {
    while (i_ < s_.size() && s_[i_].isSpace()) {++i_;}
  }

  bool str(QString * out)
  {
    if (i_ >= s_.size() || s_[i_] != '"') {
      return false;
    }
    ++i_;
    while (i_ < s_.size()) {
      const QChar c = s_[i_++];
      if (c == '"') {
        return true;
      }
      if (c != '\\' || i_ >= s_.size()) {
        *out += c;
        continue;
      }
      const QChar e = s_[i_++];
      switch (e.unicode()) {
        case 'n': *out += '\n'; break;
        case 't': *out += '\t'; break;
        case 'r': *out += '\r'; break;
        case 'b': *out += '\b'; break;
        case 'f': *out += '\f'; break;
        case 'u':
          if (i_ + 4 <= s_.size()) {
            *out += QChar(s_.mid(i_, 4).toUShort(nullptr, 16));
            i_ += 4;
          }
          break;
        default: *out += e;
      }
    }
    return false;
  }

  bool value(QTreeWidgetItem * item, const QString & path)
  {
    item->setData(0, kPathRole, path.isEmpty() ? QString(".") : path);
    item->setData(0, kJsonRole, true);
    ws();
    if (i_ >= s_.size()) {
      setValue(item, "(cut off)", kDimColor);
      return false;
    }
    const QChar c = s_[i_];
    if (c == '{' || c == '[') {
      const bool obj = c == '{';
      const QChar close = obj ? '}' : ']';
      ++i_;
      int n = 0;
      bool ok = true;
      while (true) {
        ws();
        if (i_ < s_.size() && s_[i_] == close) {
          ++i_;
          break;
        }
        QString key;
        QString cpath;
        if (obj) {
          if (!str(&key)) {
            ok = false;
            break;
          }
          ws();
          if (i_ >= s_.size() || s_[i_] != ':') {
            ok = false;
            break;
          }
          ++i_;
          cpath = path + (isIdentifier(key) ? "." + key : ".\"" + key + "\"");
        } else {
          key = QString("[%1]").arg(n);
          cpath = path + key;
        }
        auto * child = newItem(item, key);
        ++n;
        if (!value(child, cpath)) {
          ok = false;
          break;
        }
        ws();
        if (i_ < s_.size() && s_[i_] == ',') {
          ++i_;
          continue;
        }
        if (i_ < s_.size() && s_[i_] == close) {
          ++i_;
          break;
        }
        ok = false;
        break;
      }
      const QString summary = obj ? QString("{%1 fields}").arg(n) : QString("[%1 items]").arg(n);
      setValue(item, ok ? summary : summary + " (cut off)", kDimColor);
      return ok;
    }
    if (c == '"') {
      QString v;
      const bool ok = str(&v);
      if (ok && looksLikeJson(v)) {  // JSON inside a JSON string: open it up too
        JsonTree inner(v);
        inner.fill(item, path);
        item->setData(0, kJsonRole, false);  // jq cannot reach inside a string
        return true;
      }
      setValue(item, "\"" + v + "\"", kStringColor);
      item->setData(1, kValueRole, v);
      return ok;
    }
    const int start = i_;
    while (i_ < s_.size() && s_[i_] != ',' && s_[i_] != '}' && s_[i_] != ']' &&
      !s_[i_].isSpace())
    {
      ++i_;
    }
    setValue(item, s_.mid(start, i_ - start), kNumberColor);
    return true;
  }

  const QString & s_;
  int i_{0};
};

// Times since 1970 in the fields under `item`, shown as dates in the chosen time zone:
// a sec / nanosec pair (builtin_interfaces/Time) on its parent ("stamp"), and number fields
// named like *time* / *stamp* holding s, ms, µs or ns next to the number. Copy still gives
// the plain number.
void annotateTimes(QTreeWidgetItem * item, bool is_root)
{
  QString sec, nanosec;
  bool has_sec = false, has_nanosec = false;
  for (int i = 0; i < item->childCount(); ++i) {
    QTreeWidgetItem * c = item->child(i);
    if (c->childCount() > 0) {
      annotateTimes(c, false);
      continue;
    }
    const QString key = c->text(0);
    const QString raw = c->data(1, kValueRole).toString();
    if (key == "sec" || key == "secs") {
      sec = raw;
      has_sec = true;
    } else if (key == "nanosec" || key == "nsec" || key == "nsecs") {
      nanosec = raw;
      has_nanosec = true;
    } else if (const auto ns = epochFieldNs(key, raw)) {
      c->setText(1, c->text(1) + "   = " + fmtClock(*ns, true));
      c->setToolTip(1, raw + "\n= " + fmtClock(*ns, true) + "  (time since 1970)");
    }
  }
  if (!is_root && has_sec && has_nanosec) {
    if (const auto ns = epochPairNs(sec, nanosec)) {
      const QString old = item->text(1);
      item->setText(1, old.isEmpty() ? fmtClock(*ns, true) : fmtClock(*ns, true) + "   " + old);
      item->setForeground(1, kDimColor);
      item->setToolTip(1, QString("sec %1, nanosec %2\n= %3").arg(sec, nanosec, fmtClock(*ns, true)));
    }
  }
}

void fillTreeItems(QTreeWidgetItem * root, const QString & text);

// MessageFormatter's YAML-like text as tree items under `root`, with epoch times marked.
void fillTree(QTreeWidgetItem * root, const QString & text)
{
  fillTreeItems(root, text);
  annotateTimes(root, true);
}

// MessageFormatter's YAML-like text ("key: value", nested by 2 spaces, "-" list items),
// as tree items under `root`. String fields holding JSON become JSON subtrees.
void fillTreeItems(QTreeWidgetItem * root, const QString & text)
{
  if (looksLikeJson(text)) {  // a jq result, or a JSON message
    JsonTree(text).fill(root, QString());
    return;
  }
  std::vector<std::pair<int, QTreeWidgetItem *>> stack{{-1, root}};
  QHash<QTreeWidgetItem *, int> list_index;
  for (const QString & line : text.split('\n')) {
    const QString t = line.trimmed();
    if (t.isEmpty()) {
      continue;
    }
    const int indent = static_cast<int>(line.indexOf(t.at(0)));
    while (stack.size() > 1 && stack.back().first >= indent) {
      stack.pop_back();
    }
    QTreeWidgetItem * parent = stack.back().second;
    const QString ppath = parent == root ? QString() : parent->data(0, kPathRole).toString();
    if (t == "-") {
      const int n = list_index[parent]++;
      auto * item = newItem(parent, QString("[%1]").arg(n));
      item->setData(0, kPathRole, ppath + QString("[%1]").arg(n));
      stack.emplace_back(indent, item);
      continue;
    }
    const int colon = t.indexOf(':');
    if (colon <= 0 || t.startsWith("...")) {  // "... (40 items)" or something unexpected
      auto * item = newItem(parent, QString());
      setValue(item, t, kDimColor);
      continue;
    }
    const QString key = t.left(colon);
    const QString rest = t.mid(colon + 1).trimmed();
    auto * item = newItem(parent, key);
    item->setData(0, kPathRole, ppath.isEmpty() ? key : ppath + "." + key);
    if (rest.isEmpty()) {
      stack.emplace_back(indent, item);  // nested message follows
    } else if (rest.startsWith('"')) {
      const QString v = unquote(rest);
      if (looksLikeJson(v)) {
        JsonTree(v).fill(item, QString());
        item->setText(1, item->text(1) + "  (JSON)");
      } else {
        setValue(item, "\"" + v + "\"", kStringColor);
        item->setData(1, kValueRole, v);
      }
    } else {
      setValue(item, rest, rest.startsWith('[') ? kDimColor : kNumberColor);
      item->setData(1, kValueRole, rest);
    }
  }
}

QString filterLines(const QString & text, const QRegularExpression & re)
{
  QStringList out;
  for (const QString & line : text.split('\n')) {
    if (re.match(line).hasMatch()) {
      out << line;
    }
  }
  return out.join('\n');
}

// One line for a collapsed history entry: the message without its std_msgs/Header (stamps
// are already in the entry's time), JSON unescaped.
QString previewText(const QString & text)
{
  QStringList kept;
  bool in_header = false;
  for (const QString & line : text.split('\n')) {
    if (line == "header:") {
      in_header = true;
      continue;
    }
    if (in_header && line.startsWith(' ')) {
      continue;
    }
    in_header = false;
    kept << line;
  }
  return prettyMessageText(kept.join('\n')).simplified().left(300);
}

bool active(const QRegularExpression & re)
{
  return !re.pattern().isEmpty() && re.isValid();
}

}  // namespace

static QString nodeKey(QTreeWidgetItem * item);

// ================================================================ MessageHighlighter
// Readable view: long values wrap onto more lines instead of being cut off with "...". The
// one-line previews of closed history entries stay one line.
class WrapDelegate : public QStyledItemDelegate
{
public:
  using QStyledItemDelegate::QStyledItemDelegate;

protected:
  void initStyleOption(QStyleOptionViewItem * option, const QModelIndex & index) const override
  {
    QStyledItemDelegate::initStyleOption(option, index);
    if (index.sibling(index.row(), 0).data(kEntryRole).toBool()) {
      option->features &= ~QStyleOptionViewItem::WrapText;
    }
  }
};

class MessageHighlighter : public QSyntaxHighlighter
{
public:
  explicit MessageHighlighter(QTextDocument * doc)
  : QSyntaxHighlighter(doc)
  {
    match_.setBackground(kMarkColor);
    match_.setForeground(Qt::black);
    header_.setForeground(kDimColor);
    header_.setFontWeight(QFont::Bold);
    key_.setForeground(kKeyColor);
    key_.setFontWeight(QFont::Bold);
    string_.setForeground(kStringColor);
    number_.setForeground(kNumberColor);
  }

  void setPattern(const QRegularExpression & re) {re_ = re;}
  void setSyntax(bool on) {syntax_ = on;}

protected:
  void highlightBlock(const QString & text) override
  {
  BAGNAV_PROFILE("view.highlight");
    if (text.startsWith("--- ") || text.startsWith("=== ")) {
      setFormat(0, text.size(), header_);
      return;
    }
    if (syntax_) {
      static const QRegularExpression str_re(R"("(?:[^"\\]|\\.)*")");
      static const QRegularExpression num_re(
        R"((?<![\w.])(-?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?|true|false|null)(?![\w.]))");
      static const QRegularExpression key_re(R"(("(?:[^"\\]|\\.)*"|^\s*(?:-\s+)?[\w\[\]]+)\s*:)");
      for (auto it = num_re.globalMatch(text); it.hasNext(); ) {
        const auto m = it.next();
        setFormat(m.capturedStart(1), m.capturedLength(1), number_);
      }
      for (auto it = str_re.globalMatch(text); it.hasNext(); ) {
        const auto m = it.next();
        setFormat(m.capturedStart(), m.capturedLength(), string_);
      }
      for (auto it = key_re.globalMatch(text); it.hasNext(); ) {
        const auto m = it.next();
        setFormat(m.capturedStart(1), m.capturedLength(1), key_);
      }
    }
    if (!active(re_)) {
      return;
    }
    for (auto it = re_.globalMatch(text); it.hasNext(); ) {
      const auto m = it.next();
      if (m.capturedLength() > 0) {
        setFormat(m.capturedStart(), m.capturedLength(), match_);
      }
    }
  }

private:
  QRegularExpression re_;
  bool syntax_{true};
  QTextCharFormat match_, header_, key_, string_, number_;
};

// ================================================================ MessageView
MessageView::MessageView(QWidget * parent)
: QWidget(parent)
{
  auto * v = new QVBoxLayout(this);
  v->setContentsMargins(0, 0, 0, 0);
  v->setSpacing(2);

  // [Readable v] [filter, or .jq.path ......] [history] [window] [...]
  auto * bar = new QHBoxLayout;
  bar->setSpacing(2);
  mode_combo_ = new QComboBox;
  mode_combo_->addItems({"Readable", "Text", "Raw"});
  mode_combo_->setToolTip(
    "Readable: fields as an expandable tree; JSON inside text fields is opened up too.\n"
    "Text: the message as text, JSON indented, with colours.\n"
    "Raw: exactly as recorded (formatted from the bag).");
  bar->addWidget(mode_combo_);
  jq_edit_ = new QLineEdit;
  jq_edit_->setClearButtonEnabled(true);
  jq_edit_->setPlaceholderText("filter, or .path");
  jq_edit_->setToolTip(
    "Text: show only the lines (fields) that contain it, marked.\n"
    "Starting with '.': show only that part of the JSON in the message, like jq:\n"
    "  .summary            a field\n"
    "  .summary.reason     nested field\n"
    "  .\"odd key\"          key with spaces or dots\n"
    "  .items[0]  .items[-1]   one element\n"
    "  .items[].name       that field of every element\n"
    "In a history, applies to every message: a quick timeline of one value.\n"
    "Tip: right-click a field in the Readable view > Show only this.");
  bar->addWidget(jq_edit_, 1);

  history_btn_ = new QToolButton;
  history_btn_->setAutoRaise(true);
  history_btn_->setCheckable(true);
  QIcon hist = QIcon::fromTheme("document-open-recent");
  history_btn_->setIcon(
    hist.isNull() ? style()->standardIcon(QStyle::SP_FileDialogDetailedView) : hist);
  history_btn_->setToolTip(
    "History: a scrollable list of messages, like `ros2 topic echo`. The last ones before the "
    "current position are read from the bag (no need to play); new ones are added while "
    "playing. Scroll to the top for older ones.");
  history_btn_->hide();
  bar->addWidget(history_btn_);

  popout_btn_ = new QToolButton;
  popout_btn_->setAutoRaise(true);
  QIcon full = QIcon::fromTheme("view-fullscreen");
  popout_btn_->setIcon(full.isNull() ? style()->standardIcon(QStyle::SP_TitleBarMaxButton) : full);
  popout_btn_->setToolTip("Open in its own big window (click again, or close it, to bring it back)");
  bar->addWidget(popout_btn_);

  auto * more_btn = new QToolButton;
  more_btn->setText("⋯");
  more_btn->setAutoRaise(true);
  more_btn->setPopupMode(QToolButton::InstantPopup);
  more_btn->setToolTip("More: expand / collapse, filter options, history, copy, text size");
  auto * menu = new QMenu(more_btn);
  expand_act_ = menu->addAction(
    "Expand all", [this]() {
      for (int i = 0; i < tree_->topLevelItemCount(); ++i) {
        fillLazy(tree_->topLevelItem(i));
      }
      tree_->expandAll();
    });
  collapse_act_ = menu->addAction("Collapse all", [this]() {tree_->collapseAll();});
  menu->addSeparator();
  regex_act_ = menu->addAction("Filter: regular expression");
  regex_act_->setCheckable(true);
  case_act_ = menu->addAction("Filter: match case");
  case_act_->setCheckable(true);
  history_sep_ = menu->addSeparator();
  older_act_ = menu->addAction("Load older messages", [this]() {Q_EMIT olderRequested();});
  clear_act_ = menu->addAction("Clear history", [this]() {Q_EMIT clearHistoryRequested();});
  batch_menu_ = menu->addMenu("Messages per load");
  for (int n : {10, 20, 50}) {
    QAction * a = batch_menu_->addAction(QString::number(n), [this, n]() {
          batch_ = n;
          for (QAction * b : batch_menu_->actions()) {
            b->setChecked(b->text().toInt() == n);
          }
          Q_EMIT batchChanged(n);
        });
    a->setCheckable(true);
    a->setChecked(n == batch_);
  }
  menu->addSeparator();
  menu->addAction("Copy", [this]() {QApplication::clipboard()->setText(shownText());});
  menu->addSeparator();
  menu->addAction("Larger text\tCtrl++", [this]() {setFontDelta(font_delta_ + 1);});
  menu->addAction("Smaller text\tCtrl+-", [this]() {setFontDelta(font_delta_ - 1);});
  menu->addAction("Normal text size\tCtrl+0", [this]() {setFontDelta(0);});
  more_btn->setMenu(menu);
  bar->addWidget(more_btn);
  close_btn_ = new QToolButton;
  close_btn_->setAutoRaise(true);
  QIcon close_icon = QIcon::fromTheme("window-close");
  close_btn_->setIcon(
    close_icon.isNull() ? style()->standardIcon(QStyle::SP_TitleBarCloseButton) : close_icon);
  close_btn_->setToolTip("Close");
  close_btn_->hide();
  connect(close_btn_, &QToolButton::clicked, this, [this]() {
      if (window_) {
        window_->reject();
      }
      Q_EMIT closeRequested();
    });
  bar->addWidget(close_btn_);
  for (QToolButton * b : {history_btn_, popout_btn_, more_btn, close_btn_}) {
    b->setIconSize(QSize(16, 16));
  }
  v->addLayout(bar);

  stack_ = new QStackedWidget;
  tree_ = new QTreeWidget;
  tree_->setHeaderLabels({"Field", "Value"});
  tree_->setHeaderHidden(true);  // more room for the message
  tree_->setFrameShape(QFrame::NoFrame);
  tree_->setUniformRowHeights(false);  // wrapped values make taller rows
  tree_->setWordWrap(true);
  tree_->setItemDelegate(new WrapDelegate(tree_));
  tree_->setAlternatingRowColors(true);
  tree_->setTextElideMode(Qt::ElideRight);
  tree_->setContextMenuPolicy(Qt::CustomContextMenu);
  tree_->header()->setStretchLastSection(true);
  tree_->setColumnWidth(0, 180);
  text_ = new QPlainTextEdit;
  text_->setReadOnly(true);
  text_->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
  text_->setFrameShape(QFrame::NoFrame);
  highlighter_ = new MessageHighlighter(text_->document());
  stack_->addWidget(tree_);
  stack_->addWidget(text_);
  v->addWidget(stack_, 1);

  auto * grip = new QFrame;
  grip->setFrameShape(QFrame::HLine);
  grip->setFrameShadow(QFrame::Sunken);
  grip->setFixedHeight(7);
  grip->setCursor(Qt::SizeVerCursor);
  grip->setToolTip("Drag to resize. Double-click: fit the message again.");
  grip->installEventFilter(this);
  grip->hide();  // shown with setAutoHeight()
  grip_ = grip;
  v->addWidget(grip_);

  connect(mode_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this]() {
      render();
      Q_EMIT settingsChanged();
    });
  auto filter_changed = [this]() {
      updateFilter();
      render();
      Q_EMIT settingsChanged();
    };
  connect(jq_edit_, &QLineEdit::textChanged, this, filter_changed);
  connect(regex_act_, &QAction::toggled, this, filter_changed);
  connect(case_act_, &QAction::toggled, this, filter_changed);
  connect(history_btn_, &QToolButton::toggled, this, [this](bool on) {
      setHistoryControls(true, on);
      Q_EMIT historyToggled(on);
    });
  connect(popout_btn_, &QToolButton::clicked, this, &MessageView::togglePopOut);
  // text size: Ctrl + wheel, Ctrl+= / Ctrl++ / Ctrl+- / Ctrl+0
  tree_->viewport()->installEventFilter(this);
  text_->viewport()->installEventFilter(this);
  auto shortcut = [this](const QKeySequence & k, std::function<void()> f) {
      auto * sc = new QShortcut(k, this);
      sc->setContext(Qt::WidgetWithChildrenShortcut);
      connect(sc, &QShortcut::activated, this, f);
    };
  shortcut(QKeySequence::ZoomIn, [this]() {setFontDelta(font_delta_ + 1);});
  shortcut(QKeySequence("Ctrl+="), [this]() {setFontDelta(font_delta_ + 1);});
  shortcut(QKeySequence::ZoomOut, [this]() {setFontDelta(font_delta_ - 1);});
  shortcut(QKeySequence("Ctrl+0"), [this]() {setFontDelta(0);});
  connect(tree_, &QTreeWidget::customContextMenuRequested, this, &MessageView::showTreeMenu);
  connect(tree_, &QTreeWidget::itemExpanded, this, [this](QTreeWidgetItem * item) {
      fillLazy(item);
      if (!rendering_) {
        rememberExpanded();
        fitHeight();
      }
    });
  connect(tree_, &QTreeWidget::itemCollapsed, this, [this](QTreeWidgetItem *) {
      if (!rendering_) {
        rememberExpanded();
        fitHeight();
      }
    });
  for (QScrollBar * sb : {text_->verticalScrollBar(), tree_->verticalScrollBar()}) {
    connect(sb, &QScrollBar::valueChanged, this, [this, sb](int value) {
        if (rendering_) {
          return;
        }
        if (value == 0 && sb->maximum() > 0) {
          Q_EMIT reachedTop();
        }
        // The user's place. Not a clamp to a shorter content (value pinned at the maximum
        // below where the user was): that is the view's doing, not a scroll.
        const bool tree = sb == tree_->verticalScrollBar();
        int & wanted = tree ? wanted_tree_pos_ : wanted_text_pos_;
        if (value == sb->maximum() && wanted > value) {
          return;
        }
        wanted = value;
        if (tree) {
          QTreeWidgetItem * top = tree_->itemAt(2, 2);
          anchor_key_ = top && value > 0 ? nodeKey(top) : QString();
        }
      });
  }
  setHistoryControls(false, false);
  render();
}

void MessageView::updateFilter()
{
  const QString t = jq_edit_->text().trimmed();
  filter_ = QRegularExpression();
  bool ok = true;
  if (!t.isEmpty() && !t.startsWith('.')) {
    filter_ = QRegularExpression(
      regex_act_->isChecked() ? t : QRegularExpression::escape(t),
      case_act_->isChecked() ? QRegularExpression::NoPatternOption :
      QRegularExpression::CaseInsensitiveOption);
    ok = filter_.isValid();
    if (!ok) {
      filter_ = QRegularExpression();
    }
  }
  jq_edit_->setStyleSheet(ok ? QString() : "color: rgb(220, 50, 47);");
}

QRegularExpression MessageView::marks() const
{
  return active(filter_) ? filter_ : highlight_;
}

QString MessageView::filterText() const
{
  return jq_edit_->text();
}

bool MessageView::filterRegex() const
{
  return regex_act_->isChecked();
}

bool MessageView::filterCase() const
{
  return case_act_->isChecked();
}

void MessageView::setFilter(const QString & text, bool regex, bool match_case)
{
  const QSignalBlocker b1(jq_edit_), b2(regex_act_), b3(case_act_);
  regex_act_->setChecked(regex);
  case_act_->setChecked(match_case);
  jq_edit_->setText(text);
  updateFilter();
  render();
}

void MessageView::setHistoryControls(bool available, bool on)
{
  history_btn_->setVisible(available);
  {
    const QSignalBlocker block(history_btn_);
    history_btn_->setChecked(on);
  }
  history_sep_->setVisible(available);
  older_act_->setVisible(available);
  older_act_->setEnabled(on);
  clear_act_->setVisible(available);
  clear_act_->setEnabled(on);
  batch_menu_->menuAction()->setVisible(available);
}

void MessageView::setBatch(int n)
{
  batch_ = n;
  for (QAction * b : batch_menu_->actions()) {
    b->setChecked(b->text().toInt() == n);
  }
}

void MessageView::setAutoHeight(int min, int max)
{
  auto_min_ = min;
  auto_max_ = max;
  grip_->setVisible(max > 0 && !window_);
  fitHeight();
}

void MessageView::setUserHeight(int h)
{
  user_height_ = std::max(0, h);
  fitHeight();
}

int MessageView::textContentHeight(int limit) const
{
  // Lines as shown, wrapped ones included (blockCount() counts each long line once).
  const QTextDocument * doc = text_->document();
  QAbstractTextDocumentLayout * layout = doc->documentLayout();
  qreal h = 0;
  for (QTextBlock b = doc->begin(); b.isValid() && h <= limit; b = b.next()) {
    h += layout->blockBoundingRect(b).height();
  }
  return static_cast<int>(h) + 2 * text_->frameWidth() + 4;
}

// As tall as the content (one short message: a few lines), between auto_min_ and auto_max_.
void MessageView::fitHeight()
{
  BAGNAV_PROFILE("view.fitHeight");
  if (auto_max_ <= 0 || window_) {
    return;
  }
  const int bar_h = mode_combo_->sizeHint().height() + 4 + (grip_->isVisible() ? 7 : 0);
  if (user_height_ > 0) {
    const int h = std::max(auto_min_, user_height_);
    if (h != height() || minimumHeight() != h) {
      setFixedHeight(h);
      Q_EMIT heightChanged(h);
    }
    return;
  }
  int content = 0;
  if (mode() == Readable) {
    // rows as laid out (wrapped ones are taller); stops once past the most it may grow to
    tree_width_ = tree_->viewport()->width();
    const int row_min = tree_->fontMetrics().height() + 4;
    int rows_h = 0;
    for (QTreeWidgetItemIterator it(tree_, QTreeWidgetItemIterator::NotHidden);
      *it && rows_h <= auto_max_; ++it)
    {
      bool shown = true;
      for (auto * p = (*it)->parent(); p && shown; p = p->parent()) {
        shown = p->isExpanded();
      }
      if (shown) {
        rows_h += std::max(row_min, tree_->visualItemRect(*it).height());
      }
    }
    content = std::max(rows_h, row_min) + 6;
  } else {
    text_width_ = text_->viewport()->width();
    content = textContentHeight(auto_max_);
  }
  const int h = std::clamp(bar_h + content, auto_min_, auto_max_);
  if (h != height() || minimumHeight() != h) {
    setFixedHeight(h);
    Q_EMIT heightChanged(h);
  }
}

MessageView::Mode MessageView::mode() const
{
  return static_cast<Mode>(mode_combo_->currentIndex());
}

void MessageView::setMode(Mode m)
{
  mode_combo_->setCurrentIndex(static_cast<int>(m));
}

QString MessageView::jqPath() const
{
  const QString t = jq_edit_->text().trimmed();
  return t.startsWith('.') ? t : QString();
}

void MessageView::setJqPath(const QString & path)
{
  jq_edit_->setText(path);
}

void MessageView::setPlaceholder(const QString & text)
{
  placeholder_ = text;
  text_->setPlaceholderText(text);
  if (entries_.empty()) {
    render();
  }
}

void MessageView::setEntries(std::vector<Entry> entries)
{
  entries_.assign(
    std::make_move_iterator(entries.begin()), std::make_move_iterator(entries.end()));
  render();
}

void MessageView::clear()
{
  entries_.clear();
  anchor_key_.clear();
  wanted_tree_pos_ = wanted_text_pos_ = -1;
  render();
}

void MessageView::setHighlight(const QRegularExpression & re, bool scroll_to_first)
{
  highlight_ = re;
  scroll_to_match_ = scroll_to_first;
  highlighter_->setPattern(marks());
}

void MessageView::setLineFilter(const QRegularExpression & re)
{
  filter_ = re;
  render();
}

QString MessageView::entryText(const Entry & e) const
{
  if (e.text.isEmpty() && e.header.startsWith("===")) {
    return e.header;
  }
  QString body;
  const QString path = jqPath();
  if (!path.isEmpty() && path != ".") {
    QString err;
    body = jqQuery(e.text, path, &err);
    if (!err.isEmpty()) {
      body = "jq: " + err;
    }
  } else {
    body = mode() == Raw ? e.text : prettyMessageText(e.text);
  }
  if (active(filter_)) {
    body = filterLines(body, filter_);
    if (body.isEmpty()) {
      return QString();
    }
  }
  return e.header.isEmpty() ? body : "--- " + e.header + " ---\n" + body;
}

QString MessageView::shownText() const
{
  if (mode() != Readable) {
    return text_->toPlainText();
  }
  QStringList parts;
  for (const auto & e : entries_) {
    const QString t = entryText(e);
    if (!t.isEmpty()) {
      parts << t;
    }
  }
  return parts.join('\n');
}

void MessageView::refresh()
{
  if (!entries_.empty()) {
    render();
  }
}

void MessageView::render()
{
  BAGNAV_PROFILE("view.render");
  const bool tree = mode() == Readable;
  expand_act_->setEnabled(tree);
  collapse_act_->setEnabled(tree);
  // jq errors: red text
  const QString path = jqPath();
  QString err;
  if (!path.isEmpty() && path != "." && !entries_.empty()) {
    jqQuery(entries_.back().text, path, &err);
    jq_edit_->setStyleSheet(err.isEmpty() ? QString() : "color: rgb(220, 50, 47);");
  }
  highlighter_->setPattern(marks());
  stack_->setCurrentIndex(tree ? 0 : 1);
  if (tree) {
    renderTree();
  } else {
    renderText();
  }
  fitHeight();
}

void MessageView::renderText()
{
  rendering_ = true;
  highlighter_->setSyntax(mode() == Text);
  QScrollBar * bar = text_->verticalScrollBar();
  const int from_bottom = bar->maximum() - bar->value();
  const bool at_end = from_bottom <= 2;
  QStringList parts;
  for (const auto & e : entries_) {
    const QString t = entryText(e);
    if (!t.isEmpty()) {
      parts << t;
    }
  }
  text_->setPlaceholderText(
    entries_.empty() ? placeholder_ :
    active(filter_) ? QString("No line matches the filter") : placeholder_);
  text_->setPlainText(parts.join('\n'));
  bool scrolled = false;
  if (scroll_to_match_ && active(highlight_)) {
    const auto m = highlight_.match(text_->toPlainText());
    if (m.hasMatch()) {
      QTextCursor c(text_->document());
      c.setPosition(m.capturedStart());
      text_->setTextCursor(c);
      text_->centerCursor();
      scrolled = true;
    }
  }
  if (!scrolled) {
    if (entries_.size() > 1) {
      bar->setValue(at_end ? bar->maximum() : std::max(1, bar->maximum() - from_bottom));
    } else {
      // one message: stay at the line the user scrolled to, even after a shorter one
      bar->setValue(std::min(bar->maximum(), wanted_text_pos_ >= 0 ? wanted_text_pos_ : 0));
    }
  }
  scroll_to_match_ = false;  // once per setHighlight, not on every later update
  rendering_ = false;
}

QTreeWidgetItem * MessageView::entryItem(const Entry & e, bool history) const
{
  auto * item = new QTreeWidgetItem;
  if (e.text.isEmpty() && e.header.startsWith("===")) {  // marker
    item->setText(0, e.header);
    item->setForeground(0, kDimColor);
    item->setFirstColumnSpanned(true);
    return item;
  }
  QString body = e.text;
  const QString path = jqPath();
  if (!path.isEmpty() && path != ".") {
    QString err;
    body = jqQuery(e.text, path, &err);
    if (!err.isEmpty()) {
      setValue(item, "jq: " + err, QColor(220, 50, 47));
      item->setText(0, e.header);
      return item;
    }
  }
  if (history) {
    item->setText(0, e.header);
    item->setData(0, kEntryRole, true);
    QFont f = item->font(0);
    f.setBold(true);
    item->setFont(0, f);
    // one-line preview, so a collapsed history is still readable
    setValue(item, previewText(body), kDimColor);
  }
  if (!looksLikeJson(body) && !body.contains(':') && !body.contains('\n')) {
    setValue(item, body, body.startsWith('"') ? kStringColor : kNumberColor);  // jq scalar
  } else if (history && !active(filter_) && !active(marks()) &&
    !expanded_.contains(e.header + "|" + e.header))
  {
    // A closed history entry: its fields are built when it is first opened. A full history
    // holds hundreds of messages; most are never opened.
    item->setData(0, kLazyRole, body);
    item->setChildIndicatorPolicy(QTreeWidgetItem::ShowIndicator);
  } else {
    fillTree(item, body);
  }
  return item;
}

void MessageView::fillLazy(QTreeWidgetItem * item)
{
  const QVariant body = item->data(0, kLazyRole);
  if (!body.isValid()) {
    return;
  }
  item->setData(0, kLazyRole, QVariant());
  item->setChildIndicatorPolicy(QTreeWidgetItem::DontShowIndicatorWhenChildless);
  const bool was = rendering_;
  rendering_ = true;  // its children open as remembered, without storing that again
  fillTree(item, body.toString());
  restoreExpanded(item);
  if (active(filter_)) {
    filterTree(item);
  }
  if (active(marks())) {
    markTree(item);
  }
  rendering_ = was;
}

bool MessageView::filterTree(QTreeWidgetItem * item)
{
  bool any = false;
  for (int i = 0; i < item->childCount(); ++i) {
    any = filterTree(item->child(i)) || any;
  }
  const bool entry = item->data(0, kEntryRole).toBool();
  const bool self = !entry && (filter_.match(item->text(0)).hasMatch() ||
    filter_.match(item->text(1)).hasMatch());
  const bool show = any || self;
  item->setHidden(!show);
  if (any) {
    item->setExpanded(true);
  }
  return show;
}

void MessageView::markTree(QTreeWidgetItem * item)
{
  for (int c = 0; c < 2; ++c) {
    if (marks().match(item->text(c)).hasMatch()) {
      item->setBackground(c, kMarkColor);
      item->setForeground(c, Qt::black);
    }
  }
  for (int i = 0; i < item->childCount(); ++i) {
    markTree(item->child(i));
  }
}

// Rows an item takes on screen: itself, and its open children.
static int shownRows(QTreeWidgetItem * item)
{
  if (item->isHidden()) {
    return 0;
  }
  int n = 1;
  if (item->isExpanded()) {
    for (int i = 0; i < item->childCount(); ++i) {
      n += shownRows(item->child(i));
    }
  }
  return n;
}

// Expanded nodes are remembered by "entry header|field path", so a message that updates
// (or a history that grows) keeps what the user opened.
static QString nodeKey(QTreeWidgetItem * item)
{
  QTreeWidgetItem * top = item;
  while (top->parent()) {
    top = top->parent();
  }
  const QString head = top->data(0, kEntryRole).toBool() ? top->text(0) + "|" : QString();
  const QString path = item->data(0, kPathRole).toString();
  return head + (path.isEmpty() ? item->text(0) : path);
}

void MessageView::rememberExpanded()
{
  expanded_.clear();
  std::function<void(QTreeWidgetItem *)> walk = [&](QTreeWidgetItem * it) {
      for (int i = 0; i < it->childCount(); ++i) {
        QTreeWidgetItem * c = it->child(i);
        if (c->childCount() > 0) {
          // stored: the nodes that differ from the default (see restoreExpanded)
          const bool def = !c->data(0, kEntryRole).toBool();
          if (c->isExpanded() != def) {
            expanded_.insert(nodeKey(c));
          }
        }
        walk(c);
      }
    };
  walk(tree_->invisibleRootItem());
}

void MessageView::restoreExpanded(QTreeWidgetItem * item)
{
  // Default: fields open, history entries closed.
  for (int i = 0; i < item->childCount(); ++i) {
    QTreeWidgetItem * c = item->child(i);
    if (c->childCount() > 0) {
      const bool def = !c->data(0, kEntryRole).toBool();
      c->setExpanded(expanded_.contains(nodeKey(c)) ? !def : def);
    }
    restoreExpanded(c);
  }
}

void MessageView::renderTree()
{
  rendering_ = true;
  QScrollBar * bar = tree_->verticalScrollBar();
  const int from_bottom = bar->maximum() - bar->value();
  const bool at_end = from_bottom <= 1;
  const int pos = bar->value();
  tree_->clear();
  const bool history = entries_.size() > 1 || (entries_.size() == 1 && !entries_[0].header.isEmpty());
  QList<QTreeWidgetItem *> tops;
  if (!history && !entries_.empty()) {
    // single message: its fields are the top level
    QTreeWidgetItem * holder = entryItem(entries_[0], false);
    if (holder->childCount() == 0) {
      tops << holder;  // scalar / error
    } else {
      tops = holder->takeChildren();
      delete holder;
    }
  } else {
    for (const auto & e : entries_) {
      tops << entryItem(e, true);
    }
  }
  tree_->addTopLevelItems(tops);
  for (auto * t : tops) {
    if (t->text(0).startsWith("===")) {
      t->setFirstColumnSpanned(true);  // only works once the item is in the tree
    }
  }
  restoreExpanded(tree_->invisibleRootItem());
  if (active(filter_)) {
    for (auto * t : tops) {
      filterTree(t);
    }
  }
  if (active(marks())) {
    for (auto * t : tops) {
      markTree(t);
    }
  }
  if (entries_.empty() && !placeholder_.isEmpty()) {
    auto * p = new QTreeWidgetItem(tree_);
    p->setText(0, placeholder_);
    p->setForeground(0, kDimColor);
    p->setFirstColumnSpanned(true);
  }
  tree_->resizeColumnToContents(0);
  tree_->setColumnWidth(0, std::min(tree_->columnWidth(0) + 12, std::max(140, tree_->width() / 2)));

  bool scrolled = false;
  if (scroll_to_match_ && active(highlight_)) {
    QTreeWidgetItemIterator it(tree_);
    for (; *it; ++it) {
      if ((*it)->background(0) == QBrush(kMarkColor) || (*it)->background(1) == QBrush(kMarkColor)) {
        for (auto * p = (*it)->parent(); p; p = p->parent()) {
          p->setExpanded(true);
        }
        tree_->scrollToItem(*it, QAbstractItemView::PositionAtCenter);
        tree_->setCurrentItem(*it);
        scrolled = true;
        break;
      }
    }
  }
  if (!scrolled) {
    if (history) {
      bar->setValue(at_end ? bar->maximum() : std::max(1, bar->maximum() - from_bottom));
    } else {
      // One message, updating: keep the field the user scrolled to at the top. Messages
      // differ in length (arrays grow and shrink), so a row number alone drifts, and a
      // short message clamps it: the remembered field (or position) comes back after.
      QTreeWidgetItem * anchor = nullptr;
      if (!anchor_key_.isEmpty()) {
        for (QTreeWidgetItemIterator it(tree_, QTreeWidgetItemIterator::NotHidden); *it; ++it) {
          if (nodeKey(*it) == anchor_key_) {
            anchor = *it;
            break;
          }
        }
        for (auto * p = anchor ? anchor->parent() : nullptr; p && anchor; p = p->parent()) {
          if (!p->isExpanded()) {
            anchor = nullptr;  // folded away: not on screen
          }
        }
      }
      if (anchor) {
        tree_->scrollToItem(anchor, QAbstractItemView::PositionAtTop);
      } else {
        bar->setValue(std::min(bar->maximum(), wanted_tree_pos_ >= 0 ? wanted_tree_pos_ : pos));
      }
    }
  }
  scroll_to_match_ = false;  // once per setHighlight, not on every later update
  rendering_ = false;
}

void MessageView::appendEntries(std::vector<Entry> entries)
{
  BAGNAV_PROFILE("view.append");
  if (entries.empty()) {
    return;
  }
  const bool was_single = entries_.size() <= 1 &&
    (entries_.empty() || entries_[0].header.isEmpty());
  for (auto & e : entries) {
    entries_.push_back(std::move(e));
  }
  // grow the shown view instead of rebuilding it (live history can be fast)
  const size_t added = entries.size();
  // No rebuild once it is long: dropOldest() keeps it as long as the history. (Rebuilding a
  // full history on every new message took ~270 ms each time and stalled RViz's drawing.)
  if (was_single) {
    render();
    return;
  }
  rendering_ = true;
  if (mode() == Readable) {
    QScrollBar * bar = tree_->verticalScrollBar();
    const bool at_end = bar->value() >= bar->maximum() - 1;
    for (size_t i = entries_.size() - added; i < entries_.size(); ++i) {
      QTreeWidgetItem * item = entryItem(entries_[i], true);
      tree_->addTopLevelItem(item);
      item->setFirstColumnSpanned(item->text(0).startsWith("==="));
      if (item->childCount() > 0) {
        item->setExpanded(expanded_.contains(nodeKey(item)));  // entries default closed
      }
      restoreExpanded(item);
      if (active(filter_)) {
        filterTree(item);
      }
      if (active(marks())) {
        markTree(item);
      }
    }
    if (at_end) {
      bar->setValue(bar->maximum());
    }
  } else {
    QScrollBar * bar = text_->verticalScrollBar();
    const bool at_end = bar->value() >= bar->maximum() - 2;
    QStringList parts;
    for (size_t i = entries_.size() - added; i < entries_.size(); ++i) {
      const QString t = entryText(entries_[i]);
      if (!t.isEmpty()) {
        parts << t;
      }
    }
    if (!parts.isEmpty()) {
      text_->appendPlainText(parts.join('\n'));
    }
    if (at_end) {
      bar->setValue(bar->maximum());
    }
  }
  rendering_ = false;
  // Growing: once as tall as it may get, it stays so (and measuring a long history is not free).
  if (user_height_ == 0 && !(auto_max_ > 0 && height() >= auto_max_)) {
    fitHeight();
  }
}

void MessageView::prependEntries(std::vector<Entry> entries)
{
  for (auto it = entries.rbegin(); it != entries.rend(); ++it) {
    entries_.push_front(std::move(*it));
  }
  render();  // keeps the distance from the bottom, so what was on screen stays there
}

void MessageView::dropOldest(size_t n)
{
  BAGNAV_PROFILE("view.drop");
  n = std::min(n, entries_.size());
  if (n == 0) {
    return;
  }
  const bool history = entries_.size() > 1 || !entries_[0].header.isEmpty();
  if (!history || n == entries_.size()) {
    entries_.erase(entries_.begin(), entries_.begin() + static_cast<long>(n));
    render();
    return;
  }
  rendering_ = true;
  if (mode() == Readable) {
    // one top-level item per entry; the rows they took leave the scroll position too
    QScrollBar * bar = tree_->verticalScrollBar();
    const bool at_end = bar->value() >= bar->maximum() - 1;
    int rows = 0;
    for (size_t i = 0; i < n && tree_->topLevelItemCount() > 0; ++i) {
      QTreeWidgetItem * top = tree_->topLevelItem(0);
      rows += shownRows(top);
      delete tree_->takeTopLevelItem(0);
    }
    bar->setValue(at_end ? bar->maximum() : std::max(0, bar->value() - rows));
  } else {
    // the text of each dropped entry, as rendered: that many lines go from the top
    int lines = 0;
    for (size_t i = 0; i < n; ++i) {
      const QString t = entryText(entries_[i]);
      if (!t.isEmpty()) {
        lines += t.count('\n') + 1;
      }
    }
    QScrollBar * bar = text_->verticalScrollBar();
    const bool at_end = bar->value() >= bar->maximum() - 2;
    const int old_value = bar->value();
    QTextDocument * doc = text_->document();
    if (lines >= doc->blockCount()) {
      text_->clear();
    } else if (lines > 0) {
      QTextCursor c(doc);
      c.movePosition(QTextCursor::Start);
      c.movePosition(QTextCursor::NextBlock, QTextCursor::KeepAnchor, lines);
      c.removeSelectedText();
    }
    bar->setValue(at_end ? bar->maximum() : std::max(0, old_value - lines));
  }
  entries_.erase(entries_.begin(), entries_.begin() + static_cast<long>(n));
  rendering_ = false;
}

bool MessageView::eventFilter(QObject * watched, QEvent * event)
{
  if (watched == grip_) {
    switch (event->type()) {
      case QEvent::MouseButtonPress: {
          auto * me = static_cast<QMouseEvent *>(event);
          if (me->button() == Qt::LeftButton) {
            grip_start_y_ = me->globalPos().y();
            grip_start_h_ = height();
            return true;
          }
          break;
        }
      case QEvent::MouseMove: {
          auto * me = static_cast<QMouseEvent *>(event);
          if (me->buttons() & Qt::LeftButton) {
            user_height_ = std::clamp(
              grip_start_h_ + me->globalPos().y() - grip_start_y_, std::max(40, auto_min_), 3000);
            fitHeight();
            return true;
          }
          break;
        }
      case QEvent::MouseButtonRelease:
        if (static_cast<QMouseEvent *>(event)->button() == Qt::LeftButton) {
          Q_EMIT userHeightChanged(user_height_);
          return true;
        }
        break;
      case QEvent::MouseButtonDblClick:
        user_height_ = 0;
        fitHeight();
        Q_EMIT userHeightChanged(0);
        return true;
      default:
        break;
    }
    return QWidget::eventFilter(watched, event);
  }
  // Readable: a new width wraps the values differently, so lay the rows out again.
  if (watched == tree_->viewport() && event->type() == QEvent::Resize &&
    tree_->viewport()->width() != tree_width_)
  {
    QTimer::singleShot(0, this, [this]() {
        if (tree_->viewport()->width() != tree_width_) {
          tree_width_ = tree_->viewport()->width();
          tree_->doItemsLayout();
          fitHeight();
        }
      });
  }
  // Wrapped text: a new width means a new number of lines, so fit the height again.
  if (watched == text_->viewport() && event->type() == QEvent::Resize &&
    auto_max_ > 0 && user_height_ == 0 && mode() != Readable &&
    text_->viewport()->width() != text_width_)
  {
    QTimer::singleShot(0, this, [this]() {
        if (text_->viewport()->width() != text_width_) {
          fitHeight();
        }
      });
  }
  if (event->type() == QEvent::Wheel &&
    (static_cast<QWheelEvent *>(event)->modifiers() & Qt::ControlModifier))
  {
    const int dy = static_cast<QWheelEvent *>(event)->angleDelta().y();
    if (dy != 0) {
      setFontDelta(font_delta_ + (dy > 0 ? 1 : -1));
    }
    return true;
  }
  return QWidget::eventFilter(watched, event);
}

void MessageView::setFontDelta(int delta)
{
  font_delta_ = std::max(-6, std::min(16, delta));
  QFont tf = QApplication::font();
  tf.setPointSizeF(std::max(5.0, tf.pointSizeF() + font_delta_));
  tree_->setFont(tf);
  QFont mf = QFontDatabase::systemFont(QFontDatabase::FixedFont);
  mf.setPointSizeF(std::max(5.0, mf.pointSizeF() + font_delta_));
  text_->setFont(mf);
  if (mode() == Readable) {
    render();  // column widths follow the font
  }
  Q_EMIT settingsChanged();
}

void MessageView::setClosable(bool on)
{
  close_btn_->setVisible(on);
}

void MessageView::setTitle(const QString & title)
{
  title_ = title;
  if (window_) {
    window_->setWindowTitle(title_);
  }
}

// The view itself moves into a window of its own (so a live Watch keeps updating there), and
// a button takes its place until it comes back.
void MessageView::togglePopOut()
{
  if (window_) {
    window_->reject();  // finished() puts the view back
    return;
  }
  QWidget * host = parentWidget();
  if (!host) {
    return;
  }
  home_ = host;
  home_splitter_ = qobject_cast<QSplitter *>(host);
  auto * home_box = qobject_cast<QBoxLayout *>(host->layout());
  if (home_splitter_) {
    home_index_ = home_splitter_->indexOf(this);
    home_sizes_ = home_splitter_->sizes();
  } else if (home_box) {
    home_index_ = home_box->indexOf(this);
  } else {
    return;
  }
  auto * back = new QPushButton("Shown in its own window — click to bring it back");
  back->setFlat(true);
  connect(back, &QPushButton::clicked, this, &MessageView::togglePopOut);
  placeholder_widget_ = back;

  window_ = new QDialog(host, Qt::Window);
  window_->setWindowTitle(title_.isEmpty() ? QString("Message") : title_);
  auto * l = new QVBoxLayout(window_);
  l->setContentsMargins(4, 4, 4, 4);
  if (home_splitter_) {
    home_splitter_->replaceWidget(home_index_, back);
  } else {
    home_box->insertWidget(home_index_, back, 1);
  }
  setMinimumHeight(0);
  setMaximumHeight(QWIDGETSIZE_MAX);
  grip_->hide();  // the window has its own size
  l->addWidget(this);  // reparents
  window_->resize(
    std::max(900, home_->window()->width() / 2), std::max(650, home_->window()->height() * 2 / 3));
  connect(window_, &QDialog::finished, this, [this]() {
      QDialog * w = window_;
      window_ = nullptr;
      if (home_splitter_) {
        home_splitter_->replaceWidget(home_index_, this);
        home_splitter_->setSizes(home_sizes_);
      } else if (home_ && home_->layout()) {
        auto * box = qobject_cast<QBoxLayout *>(home_->layout());
        box->insertWidget(home_index_, this, 1);
      }
      show();
      grip_->setVisible(auto_max_ > 0);
      fitHeight();
      delete placeholder_widget_;
      placeholder_widget_ = nullptr;
      w->deleteLater();
      popout_btn_->setChecked(false);
      Q_EMIT poppedOut(false);
    });
  window_->show();
  Q_EMIT poppedOut(true);
}

void MessageView::showTreeMenu(const QPoint & pos)
{
  QTreeWidgetItem * item = tree_->itemAt(pos);
  if (!item) {
    return;
  }
  QMenu menu(this);
  const QString value = item->data(1, kValueRole).toString();
  const QString path = item->data(0, kPathRole).toString();
  if (!value.isEmpty()) {
    menu.addAction("Copy value", [value]() {QApplication::clipboard()->setText(value);});
  }
  if (!path.isEmpty()) {
    menu.addAction("Copy path  " + path, [path]() {QApplication::clipboard()->setText(path);});
  }
  if (item->data(0, kJsonRole).toBool() && !path.isEmpty()) {
    const QString base = jqPath();
    const QString full = (base.isEmpty() || base == ".") ? path :
      base + (path == "." ? QString() : path);
    menu.addAction("Show only this (jq " + full + ")", [this, full]() {jq_edit_->setText(full);});
  }
  menu.addSeparator();
  menu.addAction("Expand all", [this]() {tree_->expandAll();});
  menu.addAction("Collapse all", [this]() {tree_->collapseAll();});
  menu.exec(tree_->viewport()->mapToGlobal(pos));
}

}  // namespace rviz_bag_navigator
