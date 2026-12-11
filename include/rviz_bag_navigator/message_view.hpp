// SPDX-License-Identifier: Apache-2.0
#ifndef RVIZ_BAG_NAVIGATOR__MESSAGE_VIEW_HPP_
#define RVIZ_BAG_NAVIGATOR__MESSAGE_VIEW_HPP_

#include <QRegularExpression>
#include <QSet>
#include <QString>
#include <QList>
#include <QPointer>
#include <QWidget>

#include <deque>
#include <vector>

class QAction;
class QMenu;
class QComboBox;
class QDialog;
class QSplitter;
class QLineEdit;
class QPlainTextEdit;
class QStackedWidget;
class QToolButton;
class QTreeWidget;
class QTreeWidgetItem;

namespace rviz_bag_navigator
{

class MessageHighlighter;

/// Shows one message, or a history of messages, in one of three views:
///   Readable  an expandable tree of fields; JSON held in string fields is opened up into
///             fields too (key order kept)
///   Text      the message as text, JSON indented, with colours
///   Raw       exactly as formatted from the bag
/// plus a jq-like path (show only part of the JSON), a line filter, match marks and Copy.
class MessageView : public QWidget
{
  Q_OBJECT

public:
  enum Mode { Readable = 0, Text = 1, Raw = 2 };

  /// One message. `header` is e.g. "00:12.30" (empty for a single message). An entry with
  /// an empty text and a header starting with "===" is a marker line.
  struct Entry
  {
    QString header;
    QString text;
  };

  explicit MessageView(QWidget * parent = nullptr);

  void setEntries(std::vector<Entry> entries);
  void appendEntries(std::vector<Entry> entries);   // at the bottom; follows if at the bottom
  void prependEntries(std::vector<Entry> entries);  // on top; keeps the reading position
  /// Removes the `n` oldest entries without rebuilding the rest (a full history dropping
  /// its oldest messages).
  void dropOldest(size_t n);
  void clear();
  size_t entryCount() const {return entries_.size();}

  /// Marks these matches (yellow), and scrolls to the first one on the next setEntries.
  void setHighlight(const QRegularExpression & re, bool scroll_to_first = false);
  /// Only lines (Text/Raw) or fields (Readable) that match. Empty = everything.
  void setLineFilter(const QRegularExpression & re);
  void setPlaceholder(const QString & text);

  Mode mode() const;
  void setMode(Mode m);
  QString jqPath() const;
  void setJqPath(const QString & path);

  /// Draws the entries again (e.g. after the time zone changed).
  void refresh();

  /// Text of what is shown (Readable copies as Text).
  QString shownText() const;

  /// Text size relative to normal, in points (A- / A+, Ctrl+wheel).
  int fontDelta() const {return font_delta_;}
  void setFontDelta(int delta);
  /// Title of the pop-out window.
  void setTitle(const QString & title);
  /// Moves the view into its own window, or back.
  void togglePopOut();
  bool isPoppedOut() const {return window_ != nullptr;}

  /// The filter field: plain text filters lines (fields); text starting with '.' is a jq path.
  QString filterText() const;
  bool filterRegex() const;
  bool filterCase() const;
  void setFilter(const QString & text, bool regex, bool match_case);

  /// History button and menu (Watch): shown when available; `on` = history mode.
  void setHistoryControls(bool available, bool on);
  int batch() const {return batch_;}
  void setBatch(int n);

  /// Height follows the content, between min and max (0 = no auto height).
  void setAutoHeight(int min, int max);
  /// Height set by dragging the grip at the bottom; 0 = follow the content.
  int userHeight() const {return user_height_;}
  void setUserHeight(int h);
  /// Shows a close button (closeRequested()).
  void setClosable(bool on);

protected:
  bool eventFilter(QObject * watched, QEvent * event) override;

Q_SIGNALS:
  /// The user scrolled to the top (lazy loading of older messages).
  void reachedTop();
  /// View mode or jq path changed (to save them).
  void settingsChanged();
  void closeRequested();
  void historyToggled(bool on);
  void olderRequested();
  void clearHistoryRequested();
  void batchChanged(int n);
  void heightChanged(int h);
  /// The user dragged the grip (or reset it with a double-click: 0).
  void userHeightChanged(int h);
  /// Went into its own window (true) or came back (false).
  void poppedOut(bool out);

private:
  void render();
  void updateFilter();
  QRegularExpression marks() const;  // what to mark: the user's filter, else the highlight
  void fitHeight();
  QString entryText(const Entry & e) const;  // after mode / jq / filter; empty = filtered out
  void renderText();
  void renderTree();
  QTreeWidgetItem * entryItem(const Entry & e, bool expand) const;
  void fillLazy(QTreeWidgetItem * item);  // builds a history entry's fields on first expand
  int textContentHeight(int limit) const;  // wrapped lines, in pixels; stops past `limit`
  bool filterTree(QTreeWidgetItem * item);  // hides non-matching; true if anything shown
  void markTree(QTreeWidgetItem * item);
  void rememberExpanded();
  void restoreExpanded(QTreeWidgetItem * item);
  void showTreeMenu(const QPoint & pos);

  std::deque<Entry> entries_;
  QRegularExpression highlight_;
  QRegularExpression filter_;
  bool scroll_to_match_{false};
  // Where the user scrolled a single message to. Kept across updates, so a shorter message
  // (which has to clamp the view) does not lose the place: the next longer one goes back.
  QString anchor_key_;      // Readable: field at the top of the view
  int wanted_tree_pos_{-1};
  int wanted_text_pos_{-1};
  bool rendering_{false};
  QSet<QString> expanded_;  // paths of expanded tree nodes, kept across updates
  QString placeholder_;

  QComboBox * mode_combo_{nullptr};
  QLineEdit * jq_edit_{nullptr};
  QAction * expand_act_{nullptr};
  QAction * collapse_act_{nullptr};
  QToolButton * popout_btn_{nullptr};
  QToolButton * close_btn_{nullptr};
  QToolButton * history_btn_{nullptr};
  QAction * regex_act_{nullptr};
  QAction * case_act_{nullptr};
  QAction * history_sep_{nullptr};
  QAction * older_act_{nullptr};
  QAction * clear_act_{nullptr};
  QMenu * batch_menu_{nullptr};
  int batch_{20};
  int auto_min_{0};
  int auto_max_{0};
  int user_height_{0};
  QWidget * grip_{nullptr};
  int grip_start_y_{0};
  int grip_start_h_{0};
  int text_width_{-1};
  int tree_width_{-1};  // tree viewport width the rows were wrapped for  // text viewport width the height was fitted for
  int font_delta_{0};
  // pop-out window: where the view lives meanwhile, and where it goes back to
  QString title_;
  QDialog * window_{nullptr};
  QPointer<QWidget> home_;
  QSplitter * home_splitter_{nullptr};
  int home_index_{-1};
  QList<int> home_sizes_;
  QWidget * placeholder_widget_{nullptr};
  QStackedWidget * stack_{nullptr};
  QPlainTextEdit * text_{nullptr};
  QTreeWidget * tree_{nullptr};
  MessageHighlighter * highlighter_{nullptr};
};

}  // namespace rviz_bag_navigator

#endif  // RVIZ_BAG_NAVIGATOR__MESSAGE_VIEW_HPP_
