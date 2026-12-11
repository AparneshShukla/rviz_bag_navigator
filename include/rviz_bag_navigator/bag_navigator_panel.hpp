// SPDX-License-Identifier: Apache-2.0
#ifndef RVIZ_BAG_NAVIGATOR__BAG_NAVIGATOR_PANEL_HPP_
#define RVIZ_BAG_NAVIGATOR__BAG_NAVIGATOR_PANEL_HPP_

#include <QElapsedTimer>
#include <QColor>
#include <QDateTime>
#include <QPoint>
#include <QPointer>
#include <QRegularExpression>
#include <QString>
#include <QStringList>
#include <QWidget>

#include <atomic>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <thread>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/generic_publisher.hpp>
#include <rclcpp/generic_subscription.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rviz_common/panel.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <rosbag2_interfaces/srv/burst.hpp>
#include <rosbag2_interfaces/srv/is_paused.hpp>
#include <rosbag2_interfaces/srv/pause.hpp>
#include <rosbag2_interfaces/srv/resume.hpp>
#include <rosbag2_interfaces/srv/play_next.hpp>
#include <rosbag2_interfaces/srv/seek.hpp>
#include <rosbag2_interfaces/srv/set_rate.hpp>
#include <rosbag2_interfaces/srv/toggle_paused.hpp>

#include "rviz_bag_navigator/map_plot.hpp"
#include "rviz_bag_navigator/message_formatter.hpp"
#include "rviz_bag_navigator/search.hpp"

class QAbstractButton;
class QAction;
class QBoxLayout;
class QCheckBox;
class QResizeEvent;
class QComboBox;
class QDialog;
class QDockWidget;
class QDoubleSpinBox;
class QEvent;
class QFrame;
class QGroupBox;
class QLabel;
class QLineEdit;
class QListWidget;
class QListWidgetItem;
class QMainWindow;
class QPlainTextEdit;
class QProgressBar;
class QProcess;
class QPushButton;
class QSlider;
class QSpinBox;
class QSplitter;
class QScrollArea;
class QTableWidget;
class QToolButton;
class QVBoxLayout;
class QTableWidgetItem;
class QTimer;
class QTreeWidget;
class QTreeWidgetItem;

namespace rviz_bag_navigator
{

class WatchSyncWorker;  // defined in the .cpp
class MessageView;  // message_view.hpp

/// Thin strip above the timeline: one coloured lane per search rule, a tick per hit.
/// Lines up with the slider below it; clicking it seeks there.
class EventStrip : public QWidget
{
  Q_OBJECT

public:
  struct Lane
  {
    QColor color;
    std::vector<int> ms;  // slider values (ms from bag start)
  };

  explicit EventStrip(QSlider * slider, QWidget * parent = nullptr);
  void setLanes(std::vector<Lane> lanes);
  /// Slider value (ms from bag start) at x in this widget's coordinates; -1 if no bag.
  int valueAt(int x) const;
  QSize sizeHint() const override;
  QSize minimumSizeHint() const override {return sizeHint();}

Q_SIGNALS:
  void clicked(int ms);

protected:
  void paintEvent(QPaintEvent * event) override;
  void mousePressEvent(QMouseEvent * event) override;

private:
  bool grooveSpan(int & x0, int & span) const;  // in this widget's coordinates
  QSlider * slider_;
  std::vector<Lane> lanes_;
};

struct CachedMsg
{
  int64_t stamp_ns;
  std::shared_ptr<rclcpp::SerializedMessage> data;
};

/// A topic whose last message(s) must be re-sent after a seek (e.g. /map, /tf_static).
struct LatchedTopic
{
  std::string name;
  std::string type;
  std::vector<CachedMsg> msgs;   // sorted by time
  bool truncated{false};
  rclcpp::GenericPublisher::SharedPtr pub;
  int64_t sent_stamp{-1};  // bag time of the last message we re-sent (-1: none)
};

/// Latest message of a watched topic, written by the subscription callback.
struct WatchData
{
  std::mutex mutex;
  std::shared_ptr<rclcpp::SerializedMessage> msg;
  std::string text;      // msg formatted on the ROS thread; empty = the GUI formats it
  int64_t clock_ns{-1};  // bag time when it arrived
  uint64_t count{0};
  bool fresh{false};
  std::deque<int64_t> arrivals_ns;  // steady-clock receive times, last few seconds
  // History (see WatchEntry::history): every message, not only the latest, already
  // formatted (bag time, text), until the GUI shows them on its next tick.
  bool keep_history{false};
  std::deque<std::pair<int64_t, std::string>> backlog;
  bool synced{false};  // msg was read from the bag after a seek (not received live)
  bool track_rate{false};  // keep arrivals_ns (only while Hz or gaps are shown)
};

/// Optional columns of the Watch list (header right-click). Only the shown ones are measured.
enum WatchStat : unsigned
{
  kStatTime = 1,    // bag time of the latest message
  kStatAge = 2,     // seconds since it
  kStatHz = 4,      // rate
  kStatGap = 8,     // shortest / longest gap
  kStatCount = 16,  // messages received
  kStatType = 32,   // message type
};

struct WatchEntry
{
  std::string topic;
  std::string type;
  rclcpp::GenericSubscription::SharedPtr sub;
  std::shared_ptr<WatchData> data;
  int64_t last_clock_ns{-1};
  QString full_text;
  // Full-message view, per topic: filter (only matching lines) and history (all recent
  // messages, scrollable like `ros2 topic echo`, instead of only the latest).
  QString filter;
  bool filter_regex{false};
  bool filter_case{false};
  bool history{false};
  std::deque<QString> history_msgs;  // formatted, each starting with a "--- time ---" line
  // Row in the Watch list: one line, expandable into the full message view.
  bool expanded{false};
  int view_mode{0};   // MessageView::Mode, kept for the config
  QString jq;
  int font{0};
  int batch{20};      // messages per "load earlier"
  int height{0};      // view height set by dragging; 0 = fits the message
  int64_t detail_shown_ms{0};  // when the single-message view was last drawn
  bool detail_stale{false};    // a newer message waits for the view (drawn at most ~3 Hz)
  struct Ui
  {
    QWidget * card{nullptr};
    QWidget * body{nullptr};
    QToolButton * expand{nullptr};
    QLabel * dot{nullptr};
    QLabel * cols[6]{};  // optional columns (WatchStat order)
    QLabel * value{nullptr};
    MessageView * view{nullptr};
  } ui;
  // "Load earlier": older messages read from the bag file and put above the history.
  int64_t history_oldest_ns{-1};  // earliest message time in history_msgs, -1 = none
  bool history_at_start{false};   // nothing older in the bag
  bool history_loading{false};
  int history_batch{0};           // messages per load; 0 = not asked yet (no lazy loading)
  uint64_t history_load_id{0};    // drops a load finished after Clear / a newer load
};

class BagNavigatorPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  /// One message of the status line, kept for the status history.
  struct StatusEntry
  {
    QDateTime time;
    QString text;
    int sev{0};     // 0 info, 1 ok, 2 warning, 3 error
    int repeat{1};  // shown this many times in a row
  };

  explicit BagNavigatorPanel(QWidget * parent = nullptr);
  ~BagNavigatorPanel() override;

  void onInitialize() override;
  void load(const rviz_common::Config & config) override;
  void save(rviz_common::Config config) const override;

  /// What quitting RViz or switching config would stop: the bag player started from a
  /// panel, e.g. "the bag player (bag_001)". Empty if none.
  static QString busySummary();

protected:
  // Watches our dock's close button (see confirmClose).
  bool eventFilter(QObject * watched, QEvent * event) override;
  void resizeEvent(QResizeEvent * event) override;

private Q_SLOTS:
  void onBrowse();
  void onReset();
  void onStartPlayer();
  void onStopPlayer();
  void onTogglePause();
  void onStep();
  void onStepBack();
  void onRateChanged();
  void onGoTo();
  void onSliderReleased();
  void onSliderMoved(int value);
  void onTick();
  // search
  void onAddRule();
  void onRulesChanged();
  void onSearch();
  void onResultSelected();
  void onResultActivated(QTreeWidgetItem * item);
  void onPrevHit();
  void onNextHit();
  // watch
  void onAddWatch();
  // latched
  void onLatchedItemChanged(QListWidgetItem * item);
  void onResendLatched();

private:
  // RViz's X on a panel only hides its dock: the panel, its bag and its player stay alive.
  // Asks what to do with a running player. Returns false to keep the panel open.
  bool confirmClose();
  // "Add New Panel" while a BagNavigator is hidden: show that one again instead.
  void adoptHiddenTwin();
  static std::vector<BagNavigatorPanel *> & instances();
  QDockWidget * dock_{nullptr};

  // Search / Watch / Latched as foldable sections (like VS Code's side bar): any number
  // open at once, sharing the height; click a header to fold, double-click to show only it.
  // A section can also be popped out into its own RViz dock, and goes back when that closes.
  void addSection(QWidget * body, const QString & title);
  void setSectionOpen(int index, bool open);
  void popOutSection(int index);
  int sectionIndex(const QString & title) const;
  void dockBackSection(int index);
  QSplitter * section_split_{nullptr};
  QBoxLayout * page_box_{nullptr};
  QWidget * controls_box_{nullptr};
  std::vector<QString> section_titles_;
  std::vector<QPushButton *> section_heads_;
  std::vector<QWidget *> section_bodies_;
  std::vector<QWidget *> section_boxes_;
  std::vector<QPointer<QDockWidget>> section_docks_;  // set while popped out
  // Popped-out sections hidden because the panel was closed; shown again when it reopens.
  std::vector<QPointer<QDockWidget>> hidden_with_panel_;
  Qt::DockWidgetArea popOutArea(QMainWindow * main) const;
  bool loaded_from_config_{false};

  // bag + player
  bool loadBag(const QString & path);
  void clearBag();
  void refreshTopicCombos();
  void setPlayerBase(const QString & base);
  void discoverPlayer();
  bool playerReady() const;
  void stopOwnPlayer();
  bool stopForeignPlayers(const QString & purpose);
  bool playerSupportsRepeatTransientLocal();
  // Requests a seek. Requests closer together than kSeekSettleMs, or within kSeekMinGapMs of
  // the last seek sent, are merged into one: every seek makes RViz reset all its displays.
  bool ensurePaused();
  void burstFor(double seconds, const QString & what);
  void seekOffset(double offset_s);
  void flushSeek();
  void finishSeek(int64_t target, bool step, bool back, bool was_playing);
  void rebuildAfterJumpBack(int64_t at, bool was_playing, bool step);
  bool sendSeek(int64_t stamp_ns);
  double currentOffset() const;  // NaN when no /clock received yet
  // time display: mm:ss from the bag start, or wall clock in a chosen zone (time_display.hpp)
  bool clockShown() const;  // wall clock chosen, and this bag's times are real dates
  QString fmtAt(double offset_s, bool full = false) const;  // a time in the bag, as chosen
  void setTimeLabel(double offset_s);  // NaN = not playing
  QString timelineTip(int ms) const;
  void showTimeModeMenu();
  void setTimeDisplayAll(bool clock, const QByteArray & zone_id);  // every panel
  void onTimeDisplayChanged();
  void updateTimeControls();  // selector text, Go to hints, time label
  void noteTimeDisplay();     // status line after the user changed it
  double seekBase() const;       // where a relative jump starts: the pending seek, else now
  // latched
  QString writeLatchedQosOverrides();
  std::vector<std::string> checkedLatchedTopics() const;
  void cacheLatchedTopics();
  void republishLatched(int64_t up_to_ns, bool force);
  void scheduleRepublish(int64_t up_to_ns, bool force);
  // search
  void addRuleRow(const SearchRule & rule);
  std::vector<SearchRule> currentRules() const;
  int ruleIndexOf(QWidget * card) const;
  void removeRule(QWidget * card);
  void clearRules();
  void onSearchDone(std::vector<SearchHit> hits, QString note, uint64_t scanned, double secs);
  // search every bag in a folder (results in their own window)
  void onSearchFolder();
  void runFolderSearch(const QString & dir, bool include_compressed);
  void stopFolderSearch();
  void ensureFolderDialog();
  void addFolderBagResult(
    const QString & bag, std::vector<SearchHit> hits, const QString & note, int64_t bag_start);
  void stopSearch();
  void refillResults();
  // map: where the robot was when each hit happened, as RViz markers
  void ensurePoseTrack(std::function<void()> then = {});
  void updateMapMarkers(bool report = false);
  void publishMapMarkers();
  void reviveDisplays();
  void ensureMarkerDisplay();
  void showHitOnMap(size_t hit, bool focus);
  void setHitTicked(size_t hit, bool on);  // the tick box in the results list
  void focusView(double x, double y);
  void clearMapMarkers();
  void showResultsMenu(const QPoint & pos);
  // watch
  void addWatch(const std::string & topic);
  void updateWatchTable();
  // each watched topic's card: one line, expandable into its message view
  int watchIndex(const std::string & topic) const;  // -1 if not watched
  void buildWatchCard(WatchEntry & w);
  void removeWatch(const std::string & topic);
  void setWatchExpanded(WatchEntry & w, bool on);
  bool watchViewShown(const WatchEntry & w) const;  // expanded or popped out
  void setWatchColumns(unsigned cols);
  void showWatchColumnsMenu(const QPoint & global_pos);
  void alignWatchColumns();
  void moveWatch(const std::string & topic, int to);
  int watchDropIndex(int y) const;
  bool watchDragEvent(QObject * watched, QEvent * event);
  void applyWatchSettings(WatchEntry & w, const WatchEntry & saved);
  void renderWatchDetail(WatchEntry & w);
  void appendWatchDetail(WatchEntry & w, const QStringList & entries);
  void setWatchHistory(WatchEntry & w, bool on);
  QString historyHeader(int64_t clock_ns) const;
  void onLoadEarlierHistory(int index);
  void loadEarlierHistory(int index, int count);
  void noteHistoryTime(WatchEntry & w, int64_t clock_ns);
  // After a seek: show each watched topic's last message before `target_ns`, read from the
  // bag, instead of the value from before the jump (when "Follow seeks" is ticked).
  void syncWatchesTo(int64_t target_ns);
  MessageFormatter * formatterFor(const std::string & type);

  void setStatus(const QString & text);

  // Switching bags: load, play, and continue where that bag was left (or at `at` seconds).
  void switchToBag(const QString & path, std::optional<double> at = std::nullopt);
  void rememberPosition();  // where the loaded bag is now, for switching back to it
  static std::optional<double> savedPosition(const QString & bag);

  // Activity bar: what runs in the background (search, decompression, ...), with progress
  // and a stop button where stopping makes sense. Tasks shorter than show_after_ms never
  // show, so quick ones (most seeks) do not flicker.
  struct ActivityTask
  {
    int id{0};
    QString text;
    int percent{-1};  // -1: unknown (busy indicator)
    std::function<void()> cancel;  // empty: no stop button
    qint64 shown_at_ms{0};  // shown once the clock passes this
    QWidget * row{nullptr};
    QProgressBar * bar{nullptr};
    QLabel * label{nullptr};
  };
  int beginTask(const QString & text, std::function<void()> cancel = {}, int show_after_ms = 400);
  void setTask(int id, const QString & text, int percent = -1);
  void endTask(int id);
  void refreshActivity();  // on the tick: polls progress, shows/updates the rows
  std::vector<ActivityTask> tasks_;
  int next_task_id_{1};
  QWidget * activity_box_{nullptr};
  // progress sources polled by refreshActivity()
  int decompress_task_{0};
  int search_task_{0};
  std::shared_ptr<std::atomic<uint64_t>> search_done_;  // messages read by the search
  uint64_t search_total_{0};
  int latched_task_{0};
  std::shared_ptr<std::atomic<uint64_t>> latched_done_;
  std::shared_ptr<std::atomic<bool>> latched_cancel_;
  uint64_t latched_total_{0};
  int watch_task_{0};
  int prep_task_{0};  // preparing the bag for the player (decompression), off the GUI thread
  std::shared_ptr<std::atomic<bool>> prep_cancel_;
  void startPlayerProcess(const QString & play_path);
  void showStatus();  // status_text_, elided to fit the label
  void showStatusHistory();     // window with every kept status message in full
  void refreshStatusHistory();  // button count/tooltip, and the window if open

  // ROS. The panel has its own node, spun on its own thread: RViz's node is spun from the
  // GUI thread a few ms per frame, and falls far behind when RViz is busy (e.g. tf2 waiting
  // timers piling up after seeks back), which made the play/pause state and Watch lag.
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<rclcpp::Executor> executor_;
  std::thread spin_thread_;
  void startRos();
  void stopRos();  // stops the spin thread: no panel callback runs after this
  /// Asks the player whether it is paused. Replies to requests sent before the latest
  /// toggle / pause are ignored, so they cannot undo what the user just did.
  void queryPaused();
  std::shared_ptr<std::atomic<uint64_t>> paused_epoch_{std::make_shared<std::atomic<uint64_t>>(0)};
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr clock_sub_;
  rclcpp::Client<rosbag2_interfaces::srv::Seek>::SharedPtr seek_client_;
  rclcpp::Client<rosbag2_interfaces::srv::SetRate>::SharedPtr rate_client_;
  rclcpp::Client<rosbag2_interfaces::srv::TogglePaused>::SharedPtr toggle_client_;
  rclcpp::Client<rosbag2_interfaces::srv::PlayNext>::SharedPtr next_client_;
  rclcpp::Client<rosbag2_interfaces::srv::IsPaused>::SharedPtr paused_client_;
  rclcpp::Client<rosbag2_interfaces::srv::Pause>::SharedPtr pause_client_;
  rclcpp::Client<rosbag2_interfaces::srv::Resume>::SharedPtr resume_client_;
  rclcpp::Client<rosbag2_interfaces::srv::Burst>::SharedPtr burst_client_;
  std::shared_ptr<std::atomic<int64_t>> clock_;  // latest /clock, -1 = none
  std::atomic<int> paused_{-1};                  // -1 unknown, 0 playing, 1 paused
  QString player_base_;
  QString rejected_base_;  // last invalid Player node name, reported once

  // Bag
  QString bag_path_;
  std::string storage_id_;
  int64_t start_ns_{0};
  double duration_s_{0.0};
  double msg_rate_{0.0};  // average messages per second of the bag, all topics
  std::map<std::string, std::string> topic_types_;
  std::map<std::string, uint64_t> topic_counts_;  // messages per topic (metadata)
  std::vector<LatchedTopic> latched_;
  std::optional<bool> repeat_tl_supported_;
  QProcess * player_{nullptr};

  // Search
  std::vector<SearchHit> hits_;
  std::vector<double> shown_offsets_;
  std::shared_ptr<std::atomic<bool>> search_cancel_;
  bool searching_{false};

  // Map plot
  std::shared_ptr<const PoseTrack> pose_track_;  // for the loaded bag and pose_frame_
  QString pose_frame_;
  QString robot_frame_;           // empty = auto (base_footprint, else base_link)
  bool map_path_{true};           // draw the robot's path (faint grey line) for context
  bool pose_loading_{false};
  int pose_task_{0};
  std::shared_ptr<std::atomic<bool>> pose_cancel_;
  std::shared_ptr<std::atomic<uint64_t>> pose_done_;
  uint64_t pose_total_{0};
  std::vector<std::function<void()>> pose_waiters_;
  std::optional<size_t> map_selected_;  // ticked hit that is also selected: ringed on the map
  std::set<size_t> map_picked_;         // hits ticked in the results list (indices in hits_)
  bool map_shown_{false};               // something is published (clear it when it goes)
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr map_pub_;
  visualization_msgs::msg::MarkerArray map_markers_;
  int64_t map_last_clock_{-1};          // to republish after RViz resets (time jumped back)
  int64_t revive_last_clock_{-1};       // to rebuild the displays after such a reset
  uint64_t revive_gen_{0};              // a later jump replaces a pending rebuild
  bool jump_back_busy_{false};          // pausing, jumping back and rebuilding the displays

  // Folder search
  struct FolderHit
  {
    QString bag;
    SearchHit hit;
    int64_t bag_start{0};  // ns, for showing the hit as a clock time
  };
  std::vector<FolderHit> folder_hits_;
  std::vector<SearchRule> folder_rules_;  // as when the folder search started
  bool folder_case_{false};
  QString folder_dir_;
  int folder_skipped_compressed_{0};
  int folder_bags_with_hits_{0};
  std::shared_ptr<std::atomic<bool>> folder_cancel_;
  std::shared_ptr<std::atomic<int>> folder_index_;  // bags done
  std::shared_ptr<std::atomic<int>> folder_count_;  // bags found
  int folder_task_{0};
  QDialog * folder_dialog_{nullptr};
  QLabel * folder_label_{nullptr};
  QTreeWidget * folder_tree_{nullptr};
  MessageView * folder_view_{nullptr};
  QPushButton * folder_stop_btn_{nullptr};
  QPushButton * folder_compressed_btn_{nullptr};
  QPushButton * search_folder_btn_{nullptr};

  // Switching bags: seek here once the new player runs
  std::optional<double> pending_resume_s_;

  // Watch
  std::vector<WatchEntry> watches_;
  std::shared_ptr<std::atomic<uint64_t>> watch_sync_gen_{
    std::make_shared<std::atomic<uint64_t>>(0)};
  // One thread with one open reader serves every seek (instead of a new thread and reader
  // per seek); joined in the destructor.
  std::unique_ptr<WatchSyncWorker> watch_worker_;

  // Seek merging (see seekOffset)
  QTimer * seek_timer_{nullptr};
  std::optional<double> pending_seek_s_;
  bool step_after_seek_{false};
  QElapsedTimer last_seek_sent_;  // invalid until the first seek
  std::map<std::string, std::unique_ptr<MessageFormatter>> formatters_;
  std::vector<std::pair<SearchRule, RuleMatcher>> watch_matchers_;

  // Async bookkeeping
  std::shared_ptr<std::atomic<bool>> alive_;
  uint64_t load_gen_{0};
  uint64_t seek_gen_{0};
  uint64_t cache_gen_{0};
  int tick_count_{0};
  bool ros_dead_{false};  // RViz's rclcpp context was shut down (SIGINT): restart RViz
  int unreachable_ticks_{0};  // ticks our own player has run without its services visible

  // Widgets: bag / player / playback
  QLineEdit * bag_edit_{nullptr};
  QLineEdit * player_node_edit_{nullptr};
  QLabel * player_label_{nullptr};
  QPushButton * start_btn_{nullptr};
  QPushButton * stop_btn_{nullptr};
  QString playing_bag_;  // bag our own player plays (user's folder, not the cache copy)
  QString foreign_bag_;  // bag a player started elsewhere plays, if found
  QCheckBox * loop_check_{nullptr};
  QGroupBox * playback_box_{nullptr};
  QPushButton * play_btn_{nullptr};
  QDoubleSpinBox * rate_spin_{nullptr};
  QDoubleSpinBox * step_back_spin_{nullptr};
  QLineEdit * goto_edit_{nullptr};
  QSlider * slider_{nullptr};
  EventStrip * strip_{nullptr};
  QLabel * time_label_{nullptr};
  QToolButton * time_mode_btn_{nullptr};
  // search tab
  // One "card" per rule: two lines (on / colour / topic / remove, then find / regex / changes),
  // so the fields get the whole panel width instead of a seven-column table.
  struct RuleWidgets
  {
    QWidget * card{nullptr};
    QCheckBox * on{nullptr};
    QPushButton * color{nullptr};
    QComboBox * topic{nullptr};
    QLineEdit * pattern{nullptr};
    QAction * regex{nullptr};    // badges inside the find box
    QAction * changes{nullptr};
    QAction * map{nullptr};      // plot this rule's hits on the map
    QLabel * count{nullptr};  // hits in the last search
  };
  std::vector<RuleWidgets> rule_rows_;
  QScrollArea * rules_scroll_{nullptr};
  QVBoxLayout * rules_layout_{nullptr};
  QAbstractButton * case_check_{nullptr};  // "Aa" toggle
  QLabel * hits_label_{nullptr};
  QPushButton * search_btn_{nullptr};
  QDoubleSpinBox * preroll_spin_{nullptr};
  QTreeWidget * results_tree_{nullptr};
  MessageView * result_view_{nullptr};
  // watch tab
  QComboBox * watch_combo_{nullptr};
  QVBoxLayout * watch_list_layout_{nullptr};
  QLabel * watch_empty_label_{nullptr};
  QWidget * watch_header_{nullptr};
  QLabel * watch_head_topic_{nullptr};
  QLabel * watch_head_cols_[6]{};
  QWidget * watch_host_{nullptr};
  QFrame * watch_drop_line_{nullptr};
  QPoint drag_start_;
  unsigned watch_columns_{kStatTime};
  uint64_t history_load_seq_{0};
  QCheckBox * follow_seek_check_{nullptr};

  // Recent bags: kept per user (QSettings), not per RViz config, so every RViz shares them.
  void rememberRecentBag(const QString & path);
  void refreshRecentBags();
  QListWidget * recent_list_{nullptr};
  // Decompressed copies of compressed bags (see decompressedCopy in the .cpp).
  void refreshCacheInfo();
  void onClearCache();
  QLabel * cache_label_{nullptr};
  QDoubleSpinBox * cache_limit_spin_{nullptr};
  // latched tab
  QListWidget * latched_list_{nullptr};

  QLabel * status_label_{nullptr};
  QLabel * status_icon_{nullptr};
  QFrame * status_bar_{nullptr};
  QString status_text_;
  QToolButton * status_history_btn_{nullptr};
  QPointer<QDialog> status_history_dlg_;
  QListWidget * status_history_list_{nullptr};  // set while the history window is open
  std::deque<StatusEntry> status_history_;
  static constexpr size_t kStatusHistoryMax = 50;
  QTimer * tick_timer_{nullptr};
};

}  // namespace rviz_bag_navigator

#endif  // RVIZ_BAG_NAVIGATOR__BAG_NAVIGATOR_PANEL_HPP_
