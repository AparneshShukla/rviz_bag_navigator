// SPDX-License-Identifier: Apache-2.0
#ifndef RVIZ_BAG_NAVIGATOR__BAG_NAVIGATOR_PANEL_HPP_
#define RVIZ_BAG_NAVIGATOR__BAG_NAVIGATOR_PANEL_HPP_

#include <QColor>
#include <QPointer>
#include <QString>
#include <QWidget>

#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/generic_publisher.hpp>
#include <rclcpp/generic_subscription.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rviz_common/panel.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <rosbag2_interfaces/srv/is_paused.hpp>
#include <rosbag2_interfaces/srv/play_next.hpp>
#include <rosbag2_interfaces/srv/seek.hpp>
#include <rosbag2_interfaces/srv/set_rate.hpp>
#include <rosbag2_interfaces/srv/toggle_paused.hpp>

#include "rviz_bag_navigator/message_formatter.hpp"
#include "rviz_bag_navigator/search.hpp"

class QCheckBox;
class QComboBox;
class QDockWidget;
class QDoubleSpinBox;
class QEvent;
class QGroupBox;
class QLabel;
class QLineEdit;
class QListWidget;
class QListWidgetItem;
class QPlainTextEdit;
class QProcess;
class QPushButton;
class QSlider;
class QSplitter;
class QTableWidget;
class QTableWidgetItem;
class QTimer;
class QTreeWidget;
class QTreeWidgetItem;

namespace rviz_bag_navigator
{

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
};

/// Latest message of a watched topic, written by the subscription callback.
struct WatchData
{
  std::mutex mutex;
  std::shared_ptr<rclcpp::SerializedMessage> msg;
  int64_t clock_ns{-1};  // bag time when it arrived
  uint64_t count{0};
  bool fresh{false};
};

struct WatchEntry
{
  std::string topic;
  std::string type;
  rclcpp::GenericSubscription::SharedPtr sub;
  std::shared_ptr<WatchData> data;
  int64_t last_clock_ns{-1};
  QString full_text;
};

class BagNavigatorPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit BagNavigatorPanel(QWidget * parent = nullptr);
  ~BagNavigatorPanel() override;

  void onInitialize() override;
  void load(const rviz_common::Config & config) override;
  void save(rviz_common::Config config) const override;

protected:
  // Watches our dock's close button (see confirmClose).
  bool eventFilter(QObject * watched, QEvent * event) override;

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
  void onRemoveWatch();
  void onWatchSelected();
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
  std::vector<QString> section_titles_;
  std::vector<QPushButton *> section_heads_;
  std::vector<QWidget *> section_bodies_;
  std::vector<QWidget *> section_boxes_;
  std::vector<QPointer<QDockWidget>> section_docks_;  // set while popped out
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
  void seekOffset(double offset_s);
  bool sendSeek(int64_t stamp_ns);
  double currentOffset() const;  // NaN when no /clock received yet
  // latched
  QString writeLatchedQosOverrides();
  std::vector<std::string> checkedLatchedTopics() const;
  void cacheLatchedTopics();
  void republishLatched(int64_t up_to_ns);
  void scheduleRepublish(int64_t up_to_ns);
  // search
  void addRuleRow(const SearchRule & rule);
  std::vector<SearchRule> currentRules() const;
  int ruleRowOf(QWidget * cell_widget, int column) const;
  void onSearchDone(std::vector<SearchHit> hits, QString note);
  void refillResults();
  // watch
  void addWatch(const std::string & topic);
  void updateWatchTable();
  // After a seek: show each watched topic's last message before `target_ns`, read from the
  // bag, instead of the value from before the jump (when "Follow seeks" is ticked).
  void syncWatchesTo(int64_t target_ns);
  MessageFormatter * formatterFor(const std::string & type);

  void setStatus(const QString & text);

  // ROS
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr clock_sub_;
  rclcpp::Client<rosbag2_interfaces::srv::Seek>::SharedPtr seek_client_;
  rclcpp::Client<rosbag2_interfaces::srv::SetRate>::SharedPtr rate_client_;
  rclcpp::Client<rosbag2_interfaces::srv::TogglePaused>::SharedPtr toggle_client_;
  rclcpp::Client<rosbag2_interfaces::srv::PlayNext>::SharedPtr next_client_;
  rclcpp::Client<rosbag2_interfaces::srv::IsPaused>::SharedPtr paused_client_;
  std::shared_ptr<std::atomic<int64_t>> clock_;  // latest /clock, -1 = none
  std::atomic<int> paused_{-1};                  // -1 unknown, 0 playing, 1 paused
  QString player_base_;

  // Bag
  QString bag_path_;
  std::string storage_id_;
  int64_t start_ns_{0};
  double duration_s_{0.0};
  std::map<std::string, std::string> topic_types_;
  std::vector<LatchedTopic> latched_;
  std::optional<bool> repeat_tl_supported_;
  QProcess * player_{nullptr};

  // Search
  std::vector<SearchHit> hits_;
  std::vector<double> shown_offsets_;
  std::shared_ptr<std::atomic<bool>> search_cancel_;
  bool searching_{false};

  // Watch
  std::vector<WatchEntry> watches_;
  std::shared_ptr<std::atomic<uint64_t>> watch_sync_gen_{
    std::make_shared<std::atomic<uint64_t>>(0)};
  std::map<std::string, std::unique_ptr<MessageFormatter>> formatters_;
  std::vector<std::pair<SearchRule, RuleMatcher>> watch_matchers_;

  // Async bookkeeping
  std::shared_ptr<std::atomic<bool>> alive_;
  uint64_t load_gen_{0};
  uint64_t seek_gen_{0};
  uint64_t cache_gen_{0};
  int tick_count_{0};

  // Widgets: bag / player / playback
  QLineEdit * bag_edit_{nullptr};
  QLineEdit * player_node_edit_{nullptr};
  QLabel * player_label_{nullptr};
  QCheckBox * loop_check_{nullptr};
  QGroupBox * playback_box_{nullptr};
  QPushButton * play_btn_{nullptr};
  QDoubleSpinBox * rate_spin_{nullptr};
  QDoubleSpinBox * step_back_spin_{nullptr};
  QLineEdit * goto_edit_{nullptr};
  QSlider * slider_{nullptr};
  EventStrip * strip_{nullptr};
  QLabel * time_label_{nullptr};
  // search tab
  QTableWidget * rules_table_{nullptr};
  QCheckBox * case_check_{nullptr};
  QPushButton * search_btn_{nullptr};
  QDoubleSpinBox * preroll_spin_{nullptr};
  QTreeWidget * results_tree_{nullptr};
  QPlainTextEdit * result_detail_{nullptr};
  // watch tab
  QComboBox * watch_combo_{nullptr};
  QTableWidget * watch_table_{nullptr};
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
  QPlainTextEdit * watch_detail_{nullptr};
  // latched tab
  QListWidget * latched_list_{nullptr};

  QLabel * status_label_{nullptr};
  QTimer * tick_timer_{nullptr};
};

}  // namespace rviz_bag_navigator

#endif  // RVIZ_BAG_NAVIGATOR__BAG_NAVIGATOR_PANEL_HPP_
