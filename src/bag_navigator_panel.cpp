// SPDX-License-Identifier: Apache-2.0
#include "rviz_bag_navigator/bag_navigator_panel.hpp"
#include "rviz_bag_navigator/message_view.hpp"
#include "rviz_bag_navigator/profile.hpp"
#include "rviz_bag_navigator/time_display.hpp"

#include <QApplication>
#include <QCheckBox>
#include <QClipboard>
#include <QColorDialog>
#include <QComboBox>
#include <QCompleter>
#include <QCryptographicHash>
#include <QDateTime>
#include <QDockWidget>
#include <QDropEvent>
#include <QDragEnterEvent>
#include <QMimeData>
#include <QDrag>
#include <QEvent>
#include <QFrame>
#include <QDialog>
#include <QDir>
#include <QDirIterator>
#include <rviz_common/display.hpp>
#include <rviz_common/display_group.hpp>
#include <rviz_common/properties/property.hpp>
#include <rviz_common/properties/vector_property.hpp>
#include <rviz_common/view_controller.hpp>
#include <rviz_common/view_manager.hpp>
#include <rviz_common/visualization_manager.hpp>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QGroupBox>
#include <QElapsedTimer>
#include <QHelpEvent>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QIcon>
#include <QInputDialog>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QKeyEvent>
#include <QMainWindow>
#include <QMenuBar>
#include <QMenu>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPainter>
#include <QPlainTextEdit>
#include <QProgressBar>
#include <QProcess>
#include <QPushButton>
#include <QResizeEvent>
#include <QScrollArea>
#include <QScrollBar>
#include <QSyntaxHighlighter>
#include <QTextCharFormat>
#include <QTextCursor>
#include <QFontDatabase>
#include <QSettings>
#include <QSignalBlocker>
#include <QSlider>
#include <QSpinBox>
#include <QSplitter>
#include <QStorageInfo>
#include <QStyle>
#include <QStyleOptionSlider>
#include <QTableWidget>
#include <QTextStream>
#include <QTimer>
#include <QToolButton>
#include <QToolTip>
#include <QTreeWidget>
#include <QVBoxLayout>

#ifdef Q_OS_UNIX
#include <signal.h>
#include <sys/time.h>
#include <unistd.h>
#endif
#ifdef Q_OS_LINUX
#include <sys/prctl.h>
#endif

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <condition_variable>
#include <fstream>
#include <functional>
#include <iterator>
#include <limits>
#include <mutex>
#include <regex>
#include <set>
#include <thread>
#include <utility>

#include <lzma.h>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/panel_dock_widget.hpp>
#include <rcutils/error_handling.h>
#include <rosbag2_compression/compression_factory.hpp>
#include <rosbag2_compression/sequential_compression_reader.hpp>
#include <rosbag2_cpp/converter_options.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/metadata_io.hpp>
#include <rosbag2_storage/storage_filter.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <rviz_common/config.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>

namespace rviz_bag_navigator
{

namespace
{
constexpr int64_t kNs = 1000000000LL;
constexpr const char * kTfType = "tf2_msgs/msg/TFMessage";
constexpr const char * kSeekType = "rosbag2_interfaces/srv/Seek";
constexpr size_t kLatchedCacheLimit = 256u * 1024u * 1024u;  // bytes, all latched topics
constexpr size_t kTfRepublishMax = 100;
constexpr size_t kMaxHits = 20000;
constexpr size_t kMaxFolderHitsPerBag = 2000;  // folder search: per bag, to keep many bags light
constexpr int kMaxFolderBags = 1000;
constexpr int kMaxFolderDepth = 6;
constexpr int kMaxHitText = 8000;      // characters kept per hit for the detail view
constexpr size_t kSearchArrayItems = 64;
constexpr size_t kWatchArrayItems = 16;

// Watch table columns
constexpr int64_t kRateWindowNs = 10 * 1000000000LL;  // Hz / gaps over the last 10 s
constexpr size_t kRateWindowMax = 500;                // ... or the last 500 messages
constexpr size_t kHistoryMax = 500;      // messages kept per topic for the History view
constexpr int kHistoryBatchMax = 50;
const char * const kMapTopic = "/bag_navigator/search_markers";  // map plot (MarkerArray)
const char * const kAllTopics = "(all topics)";  // rule topic choice; stored as "*"     // messages per "Load earlier" (formatting cost)
constexpr qint64 kDetailMinMs = 300;   // single-message Watch view: redrawn at most this often
constexpr size_t kBacklogMax = 2000;     // received but not yet formatted (between ticks)

QString fmtTime(double sec)
{
  if (!std::isfinite(sec)) {
    return QStringLiteral("--:--");
  }
  sec = std::max(sec, 0.0);
  const int minutes = static_cast<int>(sec / 60.0);
  const double rest = sec - minutes * 60.0;
  return QString("%1:%2").arg(minutes, 2, 10, QChar('0')).arg(rest, 5, 'f', 2, QChar('0'));
}

// A time in another bag (folder search): mm:ss, or the clock time if that is chosen and the
// bag's times are real dates.
QString folderHitTime(double offset_s, int64_t bag_start, bool full)
{
  if (!timeDisplay().clock || !isEpochNs(bag_start)) {
    return fmtTime(offset_s);
  }
  return fmtClock(bag_start + static_cast<int64_t>(offset_s * 1e9), full);
}

// "8:30", "8:30.5" or plain seconds "510"
bool parseTime(const QString & text, double & out)
{
  const QString t = text.trimmed();
  bool ok = false;
  if (t.contains(':')) {
    const auto parts = t.split(':');
    if (parts.size() != 2) {
      return false;
    }
    bool ok_m = false;
    const int m = parts[0].toInt(&ok_m);
    const double s = parts[1].toDouble(&ok);
    out = m * 60.0 + s;
    return ok_m && ok;
  }
  out = t.toDouble(&ok);
  return ok;
}

// Message receive time across rosbag2 versions (`recv_timestamp` newer, `time_stamp` Humble).
template<typename MsgT>
auto messageTime(const MsgT & m, int) -> decltype(m.recv_timestamp, int64_t())
{
  return static_cast<int64_t>(m.recv_timestamp);
}
template<typename MsgT>
auto messageTime(const MsgT & m, long) -> decltype(m.time_stamp, int64_t())  // NOLINT
{
  return static_cast<int64_t>(m.time_stamp);
}

// Was a topic recorded from a TRANSIENT_LOCAL ("latched") publisher?
// Humble stores offered QoS as a YAML string, newer releases as rclcpp::QoS objects.
bool isTransientLocal(const std::string & qos_yaml)
{
  static const std::regex re(R"(durability:\s*(1\b|transient_local))", std::regex::icase);
  return std::regex_search(qos_yaml, re);
}
bool isTransientLocal(const std::vector<rclcpp::QoS> & profiles)
{
  return std::any_of(
    profiles.begin(), profiles.end(), [](const rclcpp::QoS & q) {
      return q.durability() == rclcpp::DurabilityPolicy::TransientLocal;
    });
}
template<typename T>
bool isTransientLocal(const T &)
{
  return false;
}

template<typename ClientPtrT, typename RequestPtrT>
bool callAsync(const ClientPtrT & client, const RequestPtrT & request)
{
  using ClientT = typename ClientPtrT::element_type;
  if (!client || !client->service_is_ready()) {
    return false;
  }
  client->async_send_request(request, [](typename ClientT::SharedFuture) {});
  return true;
}

std::string lowerCase(std::string s)
{
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {return std::tolower(c);});
  return s;
}

// Unpacks the .xz file `src` to `dst`. Throws on a read/write error or a corrupt/truncated .xz;
// `dst` may then be left partly written.
// What is being decompressed right now (any thread may start it), for the activity bar.
struct DecompressProgress
{
  std::mutex mutex;
  bool active{false};
  QString bag;        // bag folder name
  QString out_file;   // file being written (its size = progress for zstd)
  qint64 in_size{0};  // compressed size of that file
  int index{0};
  int count{0};
  std::atomic<qint64> in_done{0};  // compressed bytes read so far (xz only)
};
DecompressProgress & decompressProgress()
{
  static DecompressProgress p;
  return p;
}

void unxz(const QString & src, const QString & dst)
{
  QFile in(src);
  QFile out(dst);
  if (!in.open(QIODevice::ReadOnly)) {
    throw std::runtime_error("cannot read " + src.toStdString());
  }
  if (!out.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
    throw std::runtime_error("cannot write " + dst.toStdString());
  }
  lzma_stream s = LZMA_STREAM_INIT;
  if (lzma_stream_decoder(&s, UINT64_MAX, LZMA_CONCATENATED) != LZMA_OK) {
    throw std::runtime_error("cannot start the xz decoder");
  }
  std::unique_ptr<lzma_stream, void (*)(lzma_stream *)> guard(&s, lzma_end);

  std::vector<uint8_t> ibuf(1 << 20), obuf(1 << 20);
  lzma_action action = LZMA_RUN;
  s.next_out = obuf.data();
  s.avail_out = obuf.size();
  for (;;) {
    if (s.avail_in == 0 && action == LZMA_RUN) {
      const qint64 n = in.read(reinterpret_cast<char *>(ibuf.data()), ibuf.size());
      if (n < 0) {
        throw std::runtime_error("cannot read " + src.toStdString());
      }
      decompressProgress().in_done += n;
      s.next_in = ibuf.data();
      s.avail_in = static_cast<size_t>(n);
      if (in.atEnd()) {
        action = LZMA_FINISH;
      }
    }
    const lzma_ret r = lzma_code(&s, action);
    if (s.avail_out == 0 || r == LZMA_STREAM_END) {
      const qint64 n = static_cast<qint64>(obuf.size() - s.avail_out);
      if (out.write(reinterpret_cast<const char *>(obuf.data()), n) != n) {
        throw std::runtime_error(
                "cannot write " + dst.toStdString() + " (disk full?)");
      }
      s.next_out = obuf.data();
      s.avail_out = obuf.size();
    }
    if (r == LZMA_STREAM_END) {
      break;
    }
    if (r != LZMA_OK) {
      throw std::runtime_error(
              src.toStdString() + " is damaged or incomplete (xz error " +
              std::to_string(static_cast<int>(r)) + ")");
    }
  }
  if (!out.flush()) {
    throw std::runtime_error("cannot write " + dst.toStdString() + " (disk full?)");
  }
}

// A bag file named in metadata.yaml that is missing, but has a `<file>.xz` next to it: the
// BYD bag_recorder.sh records plain bags and later packs each .db3 with the `xz` command,
// leaving metadata.yaml unchanged.
bool packedWithXz(const QDir & bag, const std::string & rel)
{
  const QString f = bag.filePath(QString::fromStdString(rel));
  return !QFileInfo::exists(f) && QFileInfo::exists(f + ".xz");
}

// True when the bag cannot be read in place and needs decompressedCopy().
bool needsCopy(const std::string & uri, const rosbag2_storage::BagMetadata & md)
{
  if (lowerCase(md.compression_mode) == "file") {
    return true;
  }
  const QDir bag(QString::fromStdString(uri));
  return std::any_of(
    md.relative_file_paths.begin(), md.relative_file_paths.end(),
    [&bag](const std::string & rel) {return packedWithXz(bag, rel);});
}

// ---- Housekeeping of the decompressed copies (see decompressedCopy).
// Every copy made is listed in QSettings ("cache_dirs"), since they sit inside the bag
// folders all over the disk. When a new copy is made, the least recently used others are
// deleted until all of them together fit in "cache_limit_gb". A copy that some process still
// has open (a player, another RViz) is never deleted.

constexpr double kDefaultCacheLimitGb = 10.0;
const char * const kCacheFolder = ".rviz_bag_navigator";

// Held while a copy is written or copies are deleted.
std::mutex & cacheMutex()
{
  static std::mutex mutex;
  return mutex;
}

double cacheLimitGb()
{
  return QSettings("rviz_bag_navigator", "rviz_bag_navigator")
         .value("cache_limit_gb", kDefaultCacheLimitGb).toDouble();
}

// Only folders that we made: never delete anything else, whatever the settings file says.
bool isCacheDir(const QString & path)
{
  const QFileInfo fi(path);
  if (!fi.isDir() || fi.isSymLink()) {
    return false;
  }
  if (fi.fileName() == kCacheFolder) {
    return true;
  }
  return fi.fileName().startsWith("rviz_bag_navigator_") &&
         QDir(fi.absolutePath()) == QDir(QDir::tempPath());
}

void registerCache(const QString & dir)
{
  QSettings settings("rviz_bag_navigator", "rviz_bag_navigator");
  QStringList dirs = settings.value("cache_dirs").toStringList();
  const QString abs = QFileInfo(dir).absoluteFilePath();
  if (!dirs.contains(abs)) {
    dirs << abs;
    settings.setValue("cache_dirs", dirs);
  }
}

// All copies that still exist: the registered ones, plus any next to a recent bag or in the
// temp folder (e.g. made before the registry existed). Prunes the registry as it goes.
QStringList knownCaches()
{
  QSettings settings("rviz_bag_navigator", "rviz_bag_navigator");
  QStringList candidates = settings.value("cache_dirs").toStringList();
  for (const QString & bag : settings.value("recent_bags").toStringList()) {
    candidates << QDir(bag).filePath(kCacheFolder);
  }
  const QDir tmp(QDir::tempPath());
  for (const QString & name :
    tmp.entryList({"rviz_bag_navigator_*"}, QDir::Dirs | QDir::NoDotAndDotDot))
  {
    candidates << tmp.filePath(name);
  }
  QStringList found;
  for (const QString & c : candidates) {
    const QString abs = QFileInfo(c).absoluteFilePath();
    if (!found.contains(abs) && isCacheDir(abs)) {
      found << abs;
    }
  }
  if (found != settings.value("cache_dirs").toStringList()) {
    settings.setValue("cache_dirs", found);
  }
  return found;
}

qint64 dirSize(const QString & dir)
{
  qint64 total = 0;
  QDirIterator it(
    dir, QDir::Files | QDir::Hidden | QDir::System | QDir::NoSymLinks,
    QDirIterator::Subdirectories);
  while (it.hasNext()) {
    it.next();
    total += it.fileInfo().size();
  }
  return total;
}

// When a copy was last used: decompressedCopy touches its metadata.yaml on every use.
QDateTime cacheLastUsed(const QString & dir)
{
  const QFileInfo meta(QDir(dir).filePath("metadata.yaml"));
  return meta.exists() ? meta.lastModified() : QFileInfo(dir).lastModified();
}

void markCacheUsed(const QString & dir)
{
#ifdef Q_OS_UNIX
  ::utimes(QFile::encodeName(QDir(dir).filePath("metadata.yaml")).constData(), nullptr);
#else
  (void)dir;
#endif
}

// Copies that some process of this user has a file open in.
std::set<QString> cachesInUse(const QStringList & dirs)
{
  std::set<QString> used;
#ifdef Q_OS_LINUX
  std::vector<std::pair<QString, QString>> real;  // fd targets are canonical paths
  for (const QString & dir : dirs) {
    real.emplace_back(dir, QFileInfo(dir).canonicalFilePath() + '/');
  }
  const QDir proc("/proc");
  for (const QFileInfo & entry : proc.entryInfoList(QDir::Dirs | QDir::NoDotAndDotDot)) {
    bool is_pid = false;
    entry.fileName().toLongLong(&is_pid);
    if (!is_pid || entry.ownerId() != ::getuid()) {
      continue;
    }
    const QDir fds(entry.filePath() + "/fd");
    // fd entries are symlinks: AllEntries lists those to files, System the broken ones.
    for (const QFileInfo & fd :
      fds.entryInfoList(QDir::AllEntries | QDir::System | QDir::NoDotAndDotDot))
    {
      const QString target = fd.symLinkTarget();
      for (const auto & [dir, prefix] : real) {
        if (prefix.size() > 1 && target.startsWith(prefix)) {
          used.insert(dir);
        }
      }
    }
  }
#else
  (void)dirs;
#endif
  return used;
}

QString fmtBytes(qint64 bytes)
{
  return bytes >= 1000000000 ? QString("%1 GB").arg(bytes / 1e9, 0, 'f', 1) :
         QString("%1 MB").arg(bytes / 1e6, 0, 'f', 0);
}

// Deletes the least recently used copies, except `keep` and those in use, until the rest
// fits in `limit_bytes`. Call with cacheMutex() held.
void evictCaches(const QString & keep, qint64 limit_bytes)
{
  struct Entry
  {
    QString dir;
    qint64 size;
    QDateTime used;
  };
  const QStringList dirs = knownCaches();
  std::vector<Entry> entries;
  qint64 total = 0;
  for (const QString & d : dirs) {
    entries.push_back({d, dirSize(d), cacheLastUsed(d)});
    total += entries.back().size;
  }
  if (total <= limit_bytes) {
    return;
  }
  std::sort(
    entries.begin(), entries.end(),
    [](const Entry & a, const Entry & b) {return a.used < b.used;});
  const auto in_use = cachesInUse(dirs);
  const QString keep_abs = QFileInfo(keep).absoluteFilePath();
  for (const Entry & e : entries) {
    if (total <= limit_bytes) {
      break;
    }
    if (e.dir == keep_abs || in_use.count(e.dir)) {
      continue;
    }
    if (QDir(e.dir).removeRecursively()) {
      total -= e.size;
      RCLCPP_INFO(
        rclcpp::get_logger("rviz_bag_navigator"),
        "Cache over %.0f GB: deleted the decompressed copy %s (%s)",
        limit_bytes / 1e9, e.dir.toStdString().c_str(), fmtBytes(e.size).toStdString().c_str());
    }
  }
  knownCaches();  // drop the deleted ones from the registry
}

// Bags recorded with `--compression-mode file` hold e.g. `x.db3.zstd`. The stock decompressor
// writes `x.db3` next to it on every open, which is slow and races with a player doing the
// same. So keep one uncompressed copy in `<bag>/.rviz_bag_navigator` (the temp folder when the
// bag folder is read-only) and let the search, the latched cache and the player all use it.
// The same is done for bags whose files were packed with plain `xz` (see packedWithXz).
// Returns the folder of that copy. Throws on failure. May take a while the first time.
std::string decompressedCopy(const std::string & uri, rosbag2_storage::BagMetadata md)
{
  // One decompression at a time; later callers find the copy ready.
  std::lock_guard<std::mutex> lock(cacheMutex());

  const QDir bag(QString::fromStdString(uri));
  QString cache = bag.filePath(kCacheFolder);
  if (!QDir().mkpath(cache) || !QFileInfo(cache).isWritable()) {
    const QByteArray id = QCryptographicHash::hash(
      bag.absolutePath().toUtf8(), QCryptographicHash::Md5).toHex().left(12);
    cache = QDir(QDir::tempPath()).filePath("rviz_bag_navigator_" + QString::fromLatin1(id));
    if (!QDir().mkpath(cache)) {
      throw std::runtime_error("cannot create a folder for the decompressed bag");
    }
  }
  const QDir out(cache);
  const bool file_mode = lowerCase(md.compression_mode) == "file";
  const QString ext = QString::fromStdString(md.compression_format);

  enum class Packing { None, Rosbag2, Xz };
  struct Item
  {
    QFileInfo src;
    QString name;      // file name in the copy
    Packing packing;
  };
  std::vector<Item> items;
  bool ready = out.exists("metadata.yaml");
  // What the copy was made from: name, size and mtime of each source file. Compared for
  // equality, not "copy newer than source": bags off a robot often carry mtimes in the
  // future (wrong clock or timezone), which made every start decompress again.
  QString stamp;
  for (const auto & rel : md.relative_file_paths) {
    QFileInfo src(bag.filePath(QString::fromStdString(rel)));
    Item item{src, src.fileName(), Packing::None};
    if (packedWithXz(bag, rel)) {
      item.src = QFileInfo(src.filePath() + ".xz");
      item.packing = Packing::Xz;
    } else if (file_mode && src.suffix().compare(ext, Qt::CaseInsensitive) == 0) {
      item.name = src.completeBaseName();
      item.packing = Packing::Rosbag2;
    }
    const QFileInfo have(out.filePath(item.name));
    ready = ready && have.exists();
    stamp += QString("%1\t%2\t%3\n").arg(item.src.fileName()).arg(item.src.size())
      .arg(item.src.lastModified().toMSecsSinceEpoch());
    items.push_back(item);
  }
  const QString stamp_path = out.filePath("source.stamp");
  if (ready) {
    QFile f(stamp_path);
    ready = f.open(QIODevice::ReadOnly) && QString::fromUtf8(f.readAll()) == stamp;
  }
  if (ready) {
    registerCache(cache);
    markCacheUsed(cache);
    return cache.toStdString();
  }

  QFile::remove(out.filePath("metadata.yaml"));  // the copy is not valid until this is back
  QFile::remove(stamp_path);
  QDir tmp(out.filePath("tmp"));
  tmp.removeRecursively();
  if (!QDir().mkpath(tmp.path())) {
    throw std::runtime_error("cannot write to " + cache.toStdString());
  }
  struct ProgressOff  // the activity bar stops showing it, however this ends
  {
    ~ProgressOff()
    {
      std::lock_guard<std::mutex> l(decompressProgress().mutex);
      decompressProgress().active = false;
    }
  } progress_off;
  int index = 0;
  try {
    std::shared_ptr<rosbag2_compression::BaseDecompressorInterface> decompressor;
    if (file_mode) {
      rosbag2_compression::CompressionFactory factory;
      decompressor = factory.create_decompressor(md.compression_format);
      if (!decompressor) {
        throw std::runtime_error("no decompressor for '" + md.compression_format + "'");
      }
    }
    for (const auto & item : items) {
      const QString src = item.src.absoluteFilePath();
      if (!item.src.exists()) {
        throw std::runtime_error("missing bag file " + src.toStdString());
      }
      // The uncompressed file is at least as big as the compressed one.
      if (QStorageInfo(cache).bytesAvailable() < item.src.size()) {
        throw std::runtime_error("not enough free disk space in " + cache.toStdString());
      }
      {
        auto & pr = decompressProgress();
        std::lock_guard<std::mutex> l(pr.mutex);
        pr.active = true;
        pr.bag = bag.dirName();
        pr.out_file = tmp.filePath(item.name);  // where both unxz and rosbag2 write it
        pr.in_size = item.src.size();
        pr.index = ++index;
        pr.count = static_cast<int>(items.size());
        pr.in_done = 0;
      }
      QString produced;
      QString input;
      if (item.packing == Packing::Xz) {
        produced = tmp.filePath(item.name);
        unxz(src, produced);
      } else {
        // The decompressor writes next to its input: give it a link in our folder.
        input = tmp.filePath(item.src.fileName());
        if (!QFile::link(src, input) && !QFile::copy(src, input)) {
          throw std::runtime_error("cannot write to " + cache.toStdString());
        }
        produced = item.packing == Packing::Rosbag2 ?
          QString::fromStdString(decompressor->decompress_uri(input.toStdString())) : input;
      }
      QFile::remove(out.filePath(item.name));
      if (!QFile::rename(produced, out.filePath(item.name))) {
        throw std::runtime_error("cannot store " + item.name.toStdString());
      }
      if (item.packing == Packing::Rosbag2) {
        QFile::remove(input);
      }
    }
  } catch (...) {
    tmp.removeRecursively();  // also drops a partly written file (e.g. disk full)
    throw;
  }
  tmp.removeRecursively();

  md.compression_format.clear();
  md.compression_mode.clear();
  md.relative_file_paths.clear();
  for (const auto & item : items) {
    md.relative_file_paths.push_back(item.name.toStdString());
  }
  for (size_t i = 0; i < md.files.size() && i < items.size(); ++i) {
    md.files[i].path = items[i].name.toStdString();
  }
  {
    QFile f(stamp_path);
    if (!f.open(QIODevice::WriteOnly | QIODevice::Truncate) ||
      f.write(stamp.toUtf8()) != stamp.toUtf8().size())
    {
      throw std::runtime_error("cannot write to " + cache.toStdString());
    }
  }
  rosbag2_storage::MetadataIo().write_metadata(cache.toStdString(), md);
  registerCache(cache);
  // A new copy: make room under the limit by dropping the least recently used others.
  evictCaches(cache, static_cast<qint64>(cacheLimitGb() * 1e9));
  return cache.toStdString();
}

// Folder that `ros2 bag play` and a plain reader can use: the bag itself, or the uncompressed
// copy of a file-compressed or xz-packed bag.
std::string playableUri(const std::string & uri)
{
  rosbag2_storage::MetadataIo io;
  const auto md = io.read_metadata(uri);
  return needsCopy(uri, md) ? decompressedCopy(uri, md) : uri;
}

// Opens plain and compressed bags (file or message mode).
// rosbag2_cpp::Reader is not movable, so hand it out as a unique_ptr.
std::unique_ptr<rosbag2_cpp::Reader> openReader(
  const std::string & uri, const std::string & storage_id)
{
  rosbag2_storage::MetadataIo io;
  const auto md = io.read_metadata(uri);
  const std::string mode = lowerCase(md.compression_mode);

  rosbag2_storage::StorageOptions so;
  so.uri = needsCopy(uri, md) ? decompressedCopy(uri, md) : uri;
  so.storage_id = storage_id;
  rosbag2_cpp::ConverterOptions co;
  co.input_serialization_format = "cdr";
  co.output_serialization_format = "cdr";
  // rosbag2 (Humble) cannot open two readers at the same moment from different threads:
  // its storage plugin loading races ("No storage could be initialized", or a crash).
  // Search, Watch, Latched and History each read the bag from their own thread.
  static std::mutex open_mutex;
  std::lock_guard<std::mutex> open_lock(open_mutex);
  auto reader = mode == "message" ?
    std::make_unique<rosbag2_cpp::Reader>(
    std::make_unique<rosbag2_compression::SequentialCompressionReader>()) :
    std::make_unique<rosbag2_cpp::Reader>();
  reader->open(so, co);
  return reader;
}

void setButtonColor(QPushButton * b, const QColor & c)
{
  b->setProperty("color", c);
  b->setStyleSheet(QString("background-color: %1; border: 1px solid #555;").arg(c.name()));
}

#ifdef Q_OS_LINUX
// Runs in the freshly forked player, before exec: ask the kernel to stop the player when
// RViz dies for any reason (crash, kill -9), so no orphaned `ros2 bag play` is left behind.
void dieWithParent(pid_t parent)
{
  // Own session and process group: a Ctrl+C in RViz's terminal (or any signal sent to
  // RViz's process group) must not also reach the player, and a SIGINT meant for the
  // player must never reach RViz: rclcpp shuts RViz's ROS side down on SIGINT while the
  // window stays open, so every display and this panel silently stop receiving.
  ::setsid();
  ::prctl(PR_SET_PDEATHSIG, SIGTERM);
  if (::getppid() != parent) {  // RViz died between fork and prctl
    ::_exit(1);
  }
}
#endif

// QProcess whose child does not outlive this process.
class PlayerProcess : public QProcess
{
public:
  explicit PlayerProcess(QObject * parent)
  : QProcess(parent)
  {
#if defined(Q_OS_LINUX) && QT_VERSION >= QT_VERSION_CHECK(6, 0, 0)
    const pid_t self = ::getpid();
    setChildProcessModifier([self]() {dieWithParent(self);});
#endif
  }

#if defined(Q_OS_LINUX) && QT_VERSION < QT_VERSION_CHECK(6, 0, 0)

protected:
  void setupChildProcess() override {dieWithParent(self_);}

private:
  const pid_t self_{::getpid()};
#endif
};

struct LocalPlayer
{
  qint64 pid;
  QString cmdline;
  QString bag;  // the bag folder it plays ("" if not found)
};

// The bag a player plays, as the user knows it: our decompressed copy lives in
// <bag>/.rviz_bag_navigator, so show <bag>.
QString userBagPath(const QString & path)
{
  QFileInfo fi(path);
  if (fi.isFile()) {  // metadata.yaml, a .db3 ... inside the bag folder
    fi = QFileInfo(fi.absolutePath());
  }
  QString p = fi.absoluteFilePath();
  if (fi.fileName() == kCacheFolder) {
    p = fi.absolutePath();
  }
  return p;
}

// `ros2 bag play` processes of this user on this machine, except `except_pid`.
std::vector<LocalPlayer> findLocalPlayers(qint64 except_pid)
{
  std::vector<LocalPlayer> found;
#ifdef Q_OS_LINUX
  const QDir proc("/proc");
  for (const QFileInfo & entry : proc.entryInfoList(QDir::Dirs | QDir::NoDotAndDotDot)) {
    bool is_pid = false;
    const qint64 pid = entry.fileName().toLongLong(&is_pid);
    if (!is_pid || pid == except_pid || entry.ownerId() != ::getuid()) {
      continue;
    }
    std::ifstream in(("/proc/" + entry.fileName() + "/cmdline").toStdString(), std::ios::binary);
    const std::string raw((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    QStringList args;
    for (const QByteArray & a : QByteArray::fromStdString(raw).split('\0')) {
      if (!a.isEmpty()) {
        args << QString::fromLocal8Bit(a);
      }
    }
    // e.g. /usr/bin/python3 /opt/ros/<distro>/bin/ros2 bag play <bag> ...
    for (int i = 0; i + 2 < args.size() && i < 2; ++i) {
      const bool is_ros2 = args[i] == "ros2" || args[i].endsWith("/ros2");
      if (is_ros2 && args[i + 1] == "bag" && args[i + 2] == "play") {
        // The bag is the first argument after `play` that exists (options come with values).
        QString bag;
        for (int k = i + 3; k < args.size() && bag.isEmpty(); ++k) {
          if (!args[k].startsWith('-') && QFileInfo::exists(args[k])) {
            bag = userBagPath(args[k]);
          }
        }
        found.push_back({pid, args.mid(i).join(' '), bag});
        break;
      }
    }
  }
#else
  (void)except_pid;
#endif
  return found;
}

constexpr int kSeekSettleMs = 200;  // seek requests closer together than this become one
// Seeks actually sent are at least this far apart: every seek makes RViz reset all its
// displays, and resets in quick succession are what backed RViz up. Clicks in between
// merge into one jump to the last target.
constexpr int kSeekMinGapMs = 1000;
}  // namespace

// ================================================================ WatchSyncWorker
// Reads, for "Follow seeks", each watched topic's last message before a seek target.
// One thread and one reader, kept open across seeks: opening a reader loads the storage
// plugin and opens sqlite, and doing that on a fresh detached thread for every seek, while
// RViz resets all its displays for the same seek, coincided with RViz crashing in the
// logger. Only the newest job is kept. The destructor stops and joins the thread.
class WatchSyncWorker
{
public:
  // (bag time, own copy of the bytes) per topic. A copy, never rosbag2's message: that one's
  // memory is freed by code in the storage plugin, which is unloaded with its reader, so
  // releasing it after the reader is gone crashes (SIGSEGV / SIGFPE).
  using Found = std::map<std::string, std::pair<int64_t, std::shared_ptr<rclcpp::SerializedMessage>>>;
  struct Job
  {
    std::string uri;
    std::string storage;
    int64_t bag_start{0};
    int64_t target_ns{0};
    std::vector<std::string> topics;
    std::function<bool()> current;  // false once a newer seek made this one stale
    std::function<void(Found, QString)> done;  // called on this thread, only if still current
  };

  WatchSyncWorker()
  : thread_([this]() {run();}) {}

  ~WatchSyncWorker()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stop_ = true;
    }
    cv_.notify_all();
    thread_.join();
  }

  WatchSyncWorker(const WatchSyncWorker &) = delete;
  WatchSyncWorker & operator=(const WatchSyncWorker &) = delete;

  void post(Job job)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      job_ = std::move(job);  // replaces a job not started yet
    }
    cv_.notify_all();
  }

  // Lets go of the bag (e.g. on Reset), so its decompressed copy is no longer "in use".
  void closeReader()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      job_.reset();
      close_ = true;
    }
    cv_.notify_all();
  }

private:
  void run()
  {
    std::unique_ptr<rosbag2_cpp::Reader> reader;
    std::string open_uri;
    std::string open_storage;
    while (true) {
      std::optional<Job> job;
      bool close = false;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait(lock, [this]() {return stop_ || job_ || close_;});
        if (stop_) {
          break;
        }
        close = close_;
        close_ = false;
        job = std::move(job_);
        job_.reset();
      }
      if (close) {
        reader.reset();
        open_uri.clear();
      }
      if (!job) {
        continue;
      }
      auto current = [&]() {return !stop_ && job->current();};
      Found found;
      QString error;
      try {
        if (!reader || open_uri != job->uri || open_storage != job->storage) {
          reader.reset();
          open_uri.clear();
          reader = openReader(job->uri, job->storage);
          open_uri = job->uri;
          open_storage = job->storage;
        }
        std::set<std::string> missing(job->topics.begin(), job->topics.end());
        // Read a short stretch before the target; widen it for topics not found yet.
        for (int64_t window = 2 * kNs; !missing.empty() && current(); window *= 4) {
          const int64_t from = std::max(job->bag_start, job->target_ns - window);
          rosbag2_storage::StorageFilter filter;
          filter.topics.assign(missing.begin(), missing.end());
          reader->set_filter(filter);
          reader->seek(from);
          while (reader->has_next() && current()) {
            auto m = reader->read_next();
            if (messageTime(*m, 0) > job->target_ns) {
              break;
            }
            found[m->topic_name] = {
              messageTime(*m, 0), std::make_shared<rclcpp::SerializedMessage>(*m->serialized_data)};
          }
          for (const auto & kv : found) {
            missing.erase(kv.first);
          }
          if (from <= job->bag_start) {
            break;  // searched from the start: these topics have nothing before the target
          }
        }
      } catch (const std::exception & e) {
        error = e.what();
        reader.reset();  // reopen next time
        open_uri.clear();
      }
      if (current()) {
        job->done(std::move(found), error);
      }
    }
  }

  std::mutex mutex_;
  std::condition_variable cv_;
  std::optional<Job> job_;
  bool close_{false};
  std::atomic<bool> stop_{false};
  std::thread thread_;  // last: starts after the members above exist
};

// ================================================================ AdaptiveSplitter
// Stacks its parts when tall, puts them side by side when wide and short (e.g. the panel
// docked under the 3D view). Hysteresis keeps it from flipping back and forth.
class AdaptiveSplitter : public QSplitter
{
public:
  explicit AdaptiveSplitter(QWidget * parent = nullptr)
  : QSplitter(Qt::Vertical, parent)
  {
    setChildrenCollapsible(false);
  }

protected:
  void resizeEvent(QResizeEvent * event) override
  {
    QSplitter::resizeEvent(event);
    const int w = width();
    const int h = height();
    if (orientation() == Qt::Vertical && w > 2 * h && w > 560) {
      setOrientation(Qt::Horizontal);
    } else if (orientation() == Qt::Horizontal && (w < 1.4 * h || w < 480)) {
      setOrientation(Qt::Vertical);
    }
  }
};

// ================================================================ FitScrollArea
// As tall as its content, up to `max_height`; scrolls beyond that. For the rule list: a few
// rules take only their room, many rules do not push the hits out of view.
class FitScrollArea : public QScrollArea
{
public:
  explicit FitScrollArea(int max_height)
  : max_height_(max_height)
  {
    setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Maximum);
  }

  QSize sizeHint() const override
  {
    const int h = widget() ? widget()->sizeHint().height() + 2 * frameWidth() : 0;
    return {QScrollArea::sizeHint().width(), std::min(h, max_height_)};
  }
  // keep about two rules visible when space is short; the hit list gives way first
  QSize minimumSizeHint() const override {return {0, std::min(sizeHint().height(), 64)};}

protected:
  bool eventFilter(QObject * o, QEvent * e) override
  {
    if (o == widget() && (e->type() == QEvent::LayoutRequest || e->type() == QEvent::Resize)) {
      updateGeometry();
    }
    return QScrollArea::eventFilter(o, e);
  }

private:
  int max_height_;
};

// ================================================================ RuleRow
// One search rule. One line when there is room:
//   [x] [#] [topic.........] [find..................] [.*] [Δ]  9  [✕]
// two lines when narrow (find, toggles and count on the second line).
class RuleRow : public QWidget
{
public:
  RuleRow(QWidget * line1, QWidget * line2, QWidget * tail)
  : line1_(line1), line2_(line2), tail_(tail)
  {
    box_ = new QBoxLayout(QBoxLayout::TopToBottom, this);
    box_->setContentsMargins(0, 2, 0, 2);
    box_->setSpacing(2);
    box_->addWidget(line1_, 2);
    box_->addWidget(line2_, 3);
    reflow(false);
  }

protected:
  void resizeEvent(QResizeEvent * event) override
  {
    QWidget::resizeEvent(event);
    const bool wide = width() > 470;
    if (wide != wide_) {
      reflow(wide);
    }
  }

private:
  void reflow(bool wide)
  {
    wide_ = wide;
    box_->setDirection(wide ? QBoxLayout::LeftToRight : QBoxLayout::TopToBottom);
    // narrow: indent the second line under the topic
    line2_->layout()->setContentsMargins(wide ? 0 : 24, 0, 0, 0);
  }

  QBoxLayout * box_{nullptr};
  QWidget * line1_;
  QWidget * line2_;
  QWidget * tail_;
  bool wide_{true};
};

QIcon dotIcon(const QColor & c)
{
  QPixmap pm(12, 12);
  pm.fill(Qt::transparent);
  QPainter p(&pm);
  p.setRenderHint(QPainter::Antialiasing);
  p.setPen(Qt::NoPen);
  p.setBrush(c);
  p.drawEllipse(1, 1, 10, 10);
  return QIcon(pm);
}

// The desktop theme's icon; `text` instead when the theme has none.
void setIconOr(QAbstractButton * b, const char * icon, const QString & text)
{
  const QIcon i = QIcon::fromTheme(icon);
  if (i.isNull()) {
    b->setText(text);
  } else {
    b->setIcon(i);
  }
}

// Icon-only button: the desktop theme's icon (Qt's built-in one if the theme has none); the
// words go to the tooltip.
void iconize(
  QAbstractButton * b, const char * theme, QStyle::StandardPixmap fallback,
  const QString & tip, bool keep_text = false)
{
  QIcon i = QIcon::fromTheme(theme);
  if (i.isNull()) {
    i = b->style()->standardIcon(fallback);
  }
  b->setIcon(i);
  b->setIconSize(QSize(16, 16));
  if (!keep_text) {
    b->setText(QString());
  }
  b->setToolTip(tip);
}

// ================================================================ ElidedLabel
// One line, cut with "..." to the width it gets (a QLabel would push the layout wider).
class ElidedLabel : public QLabel
{
public:
  using QLabel::QLabel;
  QSize minimumSizeHint() const override {return {20, QLabel::minimumSizeHint().height()};}
  QSize sizeHint() const override {return {60, QLabel::sizeHint().height()};}

protected:
  void paintEvent(QPaintEvent *) override
  {
    QPainter p(this);
    p.setPen(palette().color(foregroundRole()));
    const QRect r = contentsRect();
    p.drawText(
      r, Qt::AlignVCenter | Qt::AlignLeft,
      fontMetrics().elidedText(text(), Qt::ElideRight, r.width()));
  }
};

// A small text badge as an icon, for on/off options shown inside a text box (".*", "Δ"):
// highlighted when on, grey when off.
QIcon badgeIcon(const QString & text, bool on, const QPalette & pal)
{
  const int h = 18;
  QFont f;
  f.setPointSizeF(f.pointSizeF() * 0.85);
  f.setBold(on);
  const int w = std::max(h, QFontMetrics(f).horizontalAdvance(text) + 8);
  QPixmap pm(w * 2, h * 2);
  pm.setDevicePixelRatio(2.0);
  pm.fill(Qt::transparent);
  QPainter p(&pm);
  p.setRenderHint(QPainter::Antialiasing);
  if (on) {
    p.setPen(Qt::NoPen);
    p.setBrush(pal.color(QPalette::Highlight));
    p.drawRoundedRect(QRectF(0.5, 1.5, w - 1, h - 3), 3, 3);
  }
  p.setPen(on ? pal.color(QPalette::HighlightedText) : QColor(140, 140, 140));
  p.setFont(f);
  p.drawText(QRect(0, 0, w, h), Qt::AlignCenter, text);
  return QIcon(pm);
}

// Checkable option shown as a badge inside `edit` (trailing); a click toggles it.
QAction * addBadge(QLineEdit * edit, const QString & text, const QString & tip, bool on)
{
  auto * a = new QAction(edit);
  a->setCheckable(true);
  a->setChecked(on);
  a->setToolTip(tip);
  a->setIcon(badgeIcon(text, on, edit->palette()));
  QObject::connect(a, &QAction::toggled, edit, [a, edit, text](bool checked) {
      a->setIcon(badgeIcon(text, checked, edit->palette()));
    });
  edit->addAction(a, QLineEdit::TrailingPosition);
  return a;
}

// ================================================================ WheelGuard
// Scrolling a list of rules over a combo box would silently change its topic. Wheel events
// go to the combo only once it has focus (clicked); otherwise they scroll the list.
class WheelGuard : public QObject
{
public:
  using QObject::QObject;

protected:
  bool eventFilter(QObject * watched, QEvent * event) override
  {
    if (event->type() == QEvent::Wheel) {
      auto * w = qobject_cast<QWidget *>(watched);
      if (w && !w->hasFocus()) {
        event->ignore();
        return true;
      }
    }
    return false;
  }
};

// ================================================================ AppGuard
// One per RViz window, owned by the window so it outlives our panels. Quitting RViz or
// opening another config destroys the panels, which stops the bag player started from a
// panel. Before that happens, say so and allow
// cancelling. Covers: window close (File > Quit, Ctrl+Q, the X), File > Open Config (click,
// Enter, Ctrl+O) and File > Recent Configs entries.
class AppGuard : public QObject
{
public:
  static void install(QMainWindow * window)
  {
    if (!window || window->findChild<AppGuard *>(QString(), Qt::FindDirectChildrenOnly)) {
      return;
    }
    new AppGuard(window);
  }

protected:
  bool eventFilter(QObject * watched, QEvent * event) override
  {
    if (watched == window_ && event->type() == QEvent::Close) {
      if (!confirm("Quit RViz?", "Quitting RViz stops it.", "Quit")) {
        event->ignore();
        return true;
      }
      return false;
    }
    if (watched == open_action_ && event->type() == QEvent::Shortcut) {  // Ctrl+O
      return !confirmConfigSwitch();
    }
    auto * menu = qobject_cast<QMenu *>(watched);
    if (!menu || (menu != file_menu_ && menu != recent_menu_)) {
      return false;
    }
    QAction * action = nullptr;
    if (event->type() == QEvent::MouseButtonRelease) {
      action = menu->actionAt(static_cast<QMouseEvent *>(event)->pos());
    } else if (event->type() == QEvent::KeyPress) {
      const int key = static_cast<QKeyEvent *>(event)->key();
      if (key == Qt::Key_Return || key == Qt::Key_Enter) {
        action = menu->activeAction();
      }
    }
    const bool switches_config = action && action->isEnabled() && !action->menu() &&
      !action->isSeparator() && (action == open_action_ || menu == recent_menu_);
    if (!switches_config || BagNavigatorPanel::busySummary().isEmpty()) {
      return false;
    }
    // Take the click; close the menus first so the dialog is not under an open popup.
    file_menu_->hide();
    if (recent_menu_) {
      recent_menu_->hide();
    }
    if (confirmConfigSwitch()) {
      QPointer<QAction> a = action;
      QTimer::singleShot(0, this, [a]() {
          if (a) {
            a->trigger();
          }
        });
    }
    return true;
  }

private:
  explicit AppGuard(QMainWindow * window)
  : QObject(window), window_(window)
  {
    window->installEventFilter(this);
    for (QAction * top : window->menuBar()->actions()) {
      if (top->menu() && top->text() == "&File") {
        file_menu_ = top->menu();
      }
    }
    if (!file_menu_) {
      return;  // unknown RViz layout: still guard quitting
    }
    file_menu_->installEventFilter(this);
    for (QAction * a : file_menu_->actions()) {
      if (a->text() == "&Open Config") {
        open_action_ = a;
        a->installEventFilter(this);
      } else if (a->menu() && a->text() == "&Recent Configs") {
        recent_menu_ = a->menu();
        recent_menu_->installEventFilter(this);
      }
    }
  }

  bool confirmConfigSwitch()
  {
    return confirm(
      "Open another config?",
      "Opening another config replaces this RViz setup, including the BagNavigator panel, "
      "and stops it. (A BagNavigator in the new config reopens its bag; press Start "
      "player there.)", "Open config");
  }

  // True: go ahead. Asks only when something would be stopped.
  bool confirm(const QString & title, const QString & consequence, const QString & go)
  {
    const QString busy = BagNavigatorPanel::busySummary();
    if (busy.isEmpty()) {
      return true;
    }
    QMessageBox box(
      QMessageBox::Warning, title, "Still running: " + busy + ".\n\n" + consequence,
      QMessageBox::NoButton, window_);
    QAbstractButton * ok = box.addButton(go, QMessageBox::AcceptRole);
    box.addButton(QMessageBox::Cancel);
    box.setDefaultButton(QMessageBox::Cancel);
    box.exec();
    return box.clickedButton() == ok;
  }

  QMainWindow * window_{nullptr};
  QMenu * file_menu_{nullptr};
  QMenu * recent_menu_{nullptr};
  QAction * open_action_{nullptr};
};

QString BagNavigatorPanel::busySummary()
{
  QStringList parts;
  for (const BagNavigatorPanel * p : instances()) {
    if (p->player_ && p->player_->state() != QProcess::NotRunning) {
      parts << "the bag player (" + QFileInfo(p->bag_path_).fileName() + ")";
    }
  }
  return parts.join(" and ");
}

// ================================================================ EventStrip
EventStrip::EventStrip(QSlider * slider, QWidget * parent)
: QWidget(parent), slider_(slider)
{
  setToolTip("Search hits, one coloured lane per rule. Click to jump there.");
}

void EventStrip::setLanes(std::vector<Lane> lanes)
{
  lanes_ = std::move(lanes);
  updateGeometry();
  update();
}

QSize EventStrip::sizeHint() const
{
  const int lanes = std::max<int>(1, static_cast<int>(lanes_.size()));
  return {100, 2 + lanes * 7};
}

bool EventStrip::grooveSpan(int & x0, int & span) const
{
  if (!slider_ || slider_->maximum() <= slider_->minimum()) {
    return false;
  }
  QStyleOptionSlider opt;
  opt.initFrom(slider_);
  opt.orientation = Qt::Horizontal;
  opt.minimum = slider_->minimum();
  opt.maximum = slider_->maximum();
  opt.sliderPosition = slider_->sliderPosition();
  const QRect groove =
    slider_->style()->subControlRect(QStyle::CC_Slider, &opt, QStyle::SC_SliderGroove, slider_);
  const QRect handle =
    slider_->style()->subControlRect(QStyle::CC_Slider, &opt, QStyle::SC_SliderHandle, slider_);
  // slider coordinates -> this widget's coordinates
  const int left = mapFromGlobal(slider_->mapToGlobal(QPoint(groove.left(), 0))).x();
  x0 = left + handle.width() / 2;
  span = std::max(1, groove.width() - handle.width());
  return true;
}

void EventStrip::paintEvent(QPaintEvent *)
{
  QPainter p(this);
  p.fillRect(rect(), palette().color(QPalette::Base));
  int x0 = 0, span = 1;
  if (lanes_.empty() || !grooveSpan(x0, span)) {
    return;
  }
  for (size_t i = 0; i < lanes_.size(); ++i) {
    const int top = 1 + static_cast<int>(i) * 7;
    p.setPen(QPen(lanes_[i].color, 2));
    for (int v : lanes_[i].ms) {
      const int x = x0 + QStyle::sliderPositionFromValue(
        slider_->minimum(), slider_->maximum(), v, span);
      p.drawLine(x, top, x, top + 5);
    }
  }
}

int EventStrip::valueAt(int x) const
{
  int x0 = 0, span = 1;
  if (!grooveSpan(x0, span)) {
    return -1;
  }
  return QStyle::sliderValueFromPosition(
    slider_->minimum(), slider_->maximum(), std::clamp(x - x0, 0, span), span);
}

void EventStrip::mousePressEvent(QMouseEvent * event)
{
  int x0 = 0, span = 1;
  if (!grooveSpan(x0, span)) {
    return;
  }
#if QT_VERSION >= QT_VERSION_CHECK(6, 0, 0)
  const int x = static_cast<int>(event->position().x());
#else
  const int x = event->x();
#endif
  Q_EMIT clicked(
    QStyle::sliderValueFromPosition(
      slider_->minimum(), slider_->maximum(), std::clamp(x - x0, 0, span), span));
}

// ================================================================ Panel: construction
BagNavigatorPanel::BagNavigatorPanel(QWidget * parent)
: rviz_common::Panel(parent),
  clock_(std::make_shared<std::atomic<int64_t>>(-1)),
  alive_(std::make_shared<std::atomic<bool>>(true))
{
  // Everything sits in a scroll area: when RViz gives the panel less height than the
  // controls need, it scrolls instead of squashing the buttons until they are cut off.
  auto * outer = new QVBoxLayout(this);
  outer->setContentsMargins(0, 0, 0, 0);
  auto * page_scroll = new QScrollArea;
  page_scroll->setWidgetResizable(true);
  page_scroll->setFrameShape(QFrame::NoFrame);
  auto * page = new QWidget;
  page_scroll->setWidget(page);
  outer->addWidget(page_scroll, 1);
  // controls above the sections; beside them when the panel is wide and short (resizeEvent)
  page_box_ = new QBoxLayout(QBoxLayout::TopToBottom, page);
  page_box_->setContentsMargins(0, 0, 0, 0);
  controls_box_ = new QWidget;
  page_box_->addWidget(controls_box_);
  auto * root = new QVBoxLayout(controls_box_);

  // --- bag
  auto * bag_row = new QHBoxLayout;
  bag_edit_ = new QLineEdit;
  bag_edit_->setPlaceholderText("bag folder");
  bag_edit_->setToolTip("Bag folder (the one with metadata.yaml). Paste a path and press Enter.");
  bag_row->addWidget(bag_edit_, 1);
  auto * browse_btn = new QPushButton("Browse");
  iconize(browse_btn, "document-open-folder", QStyle::SP_DirOpenIcon, "Choose a bag folder");
  bag_row->addWidget(browse_btn);
  auto * reset_btn = new QPushButton("Reset");
  iconize(
    reset_btn, "edit-clear-all", QStyle::SP_DialogResetButton,
    "Reset: stop the player and clear the navigator (rules and watches are kept)");
  bag_row->addWidget(reset_btn);
  root->addLayout(bag_row);

  // --- player
  auto * player_row = new QHBoxLayout;
  auto * start_btn = new QPushButton("Start player");
  auto * stop_btn = new QPushButton("Stop player");
  start_btn_ = start_btn;
  stop_btn_ = stop_btn;
  iconize(
    start_btn, "system-run", QStyle::SP_MediaPlay,
    "Start the bag player (ros2 bag play) for the bag above", true);
  start_btn->setText("Start");
  iconize(stop_btn, "process-stop", QStyle::SP_MediaStop, "Stop the bag player", true);
  stop_btn->setText("Stop");
  loop_check_ = new QCheckBox("Loop");
  loop_check_->setToolTip("Start again from the beginning at the end of the bag");
  loop_check_->setChecked(true);
  player_row->addWidget(start_btn);
  player_row->addWidget(stop_btn);
  player_row->addWidget(loop_check_);
  player_row->addStretch();
  player_node_edit_ = new QLineEdit;
  player_node_edit_->setPlaceholderText("player node: auto");
  player_node_edit_->setToolTip(
    "Node created by `ros2 bag play` (default /rosbag2_player). Leave empty to detect it "
    "automatically; set it only if you run several players.");
  player_node_edit_->setMaximumWidth(130);
  root->addLayout(player_row);

  auto * player_info_row = new QHBoxLayout;
  player_label_ = new QLabel("Player: not running");
  player_info_row->addWidget(player_label_, 1);
  player_info_row->addWidget(player_node_edit_);
  root->addLayout(player_info_row);

  // --- playback
  playback_box_ = new QGroupBox("Playback");
  auto * cl = new QVBoxLayout(playback_box_);
  auto * btn_row = new QHBoxLayout;
  play_btn_ = new QPushButton;
  iconize(play_btn_, "media-playback-start", QStyle::SP_MediaPlay, "Play / pause");
  auto * step_back_btn = new QPushButton;
  iconize(step_back_btn, "media-skip-backward", QStyle::SP_MediaSkipBackward, "");
  step_back_btn->setToolTip(
    "Pause and go back by the step size. rosbag2 cannot play backwards, so this seeks "
    "back two steps and plays one, which also updates the displays.");
  auto * step_btn = new QPushButton;
  iconize(
    step_btn, "media-skip-forward", QStyle::SP_MediaSkipForward,
    "Step forward: pause and play one step (all topics)");
  step_back_spin_ = new QDoubleSpinBox;
  step_back_spin_->setRange(0.01, 10.0);
  step_back_spin_->setSingleStep(0.05);
  step_back_spin_->setValue(0.10);
  step_back_spin_->setSuffix(" s");
  step_back_spin_->setToolTip("Step size, in bag time");
  auto * back_btn = new QPushButton;
  auto * fwd_btn = new QPushButton;
  // Transport in time order: back on the left, forward on the right.
  iconize(
    back_btn, "media-seek-backward", QStyle::SP_MediaSeekBackward,
    "Back 10 s (quick clicks add up into one jump)");
  iconize(
    fwd_btn, "media-seek-forward", QStyle::SP_MediaSeekForward,
    "Forward 10 s (quick clicks add up into one jump)");
  btn_row->addWidget(back_btn);
  btn_row->addWidget(step_back_btn);
  btn_row->addWidget(play_btn_);
  btn_row->addWidget(step_btn);
  btn_row->addWidget(fwd_btn);
  btn_row->addWidget(step_back_spin_);
  btn_row->addStretch();
  rate_spin_ = new QDoubleSpinBox;
  rate_spin_->setRange(0.05, 20.0);
  rate_spin_->setSingleStep(0.25);
  rate_spin_->setValue(1.0);
  rate_spin_->setSuffix(" ×");
  rate_spin_->setToolTip("Playback rate (Enter to apply)");
  btn_row->addWidget(rate_spin_);
  cl->addLayout(btn_row);

  // strip + slider share one column so their x positions line up
  auto * time_row = new QHBoxLayout;
  auto * time_col = new QVBoxLayout;
  time_col->setSpacing(1);
  slider_ = new QSlider(Qt::Horizontal);
  slider_->setRange(0, 0);
  strip_ = new EventStrip(slider_);
  time_col->addWidget(strip_);
  time_col->addWidget(slider_);
  time_row->addLayout(time_col, 1);
  time_label_ = new QLabel("--:-- / --:--");
  time_label_->setMinimumWidth(130);
  time_row->addWidget(time_label_);
  cl->addLayout(time_row);
  slider_->installEventFilter(this);  // tooltip: the time under the mouse, see eventFilter()
  strip_->installEventFilter(this);

  time_mode_btn_ = new QToolButton;
  time_mode_btn_->setAutoRaise(true);
  time_mode_btn_->setToolTip(
    "How times are shown: mm:ss from the bag start, or the wall-clock time in a time zone "
    "you choose (e.g. Asia/Kolkata)");
  time_row->addWidget(time_mode_btn_);

  goto_edit_ = new QLineEdit;
  goto_edit_->setPlaceholderText("go to");
  goto_edit_->setMaximumWidth(90);
  time_row->addWidget(goto_edit_);
  playback_box_->setEnabled(false);
  root->addWidget(playback_box_);

  root->addStretch();  // controls stay at the top of their column in the wide layout
  section_split_ = new QSplitter(Qt::Vertical);
  section_split_->setChildrenCollapsible(false);
  // Scrolls instead of being cut off when the open sections need more height than RViz gives.
  auto * section_scroll = new QScrollArea;
  section_scroll->setWidget(section_split_);
  section_scroll->setWidgetResizable(true);
  section_scroll->setFrameShape(QFrame::NoFrame);
  section_scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  page_box_->addWidget(section_scroll, 1);

  // --- Recent bags
  auto * recent_tab = new QWidget;
  auto * rl = new QVBoxLayout(recent_tab);
  recent_list_ = new QListWidget;
  recent_list_->setToolTip(
    "Double-click (or Enter): play that bag, continuing where you left it.\n"
    "Open: load it without playing.");
  recent_list_->setMinimumHeight(50);
  rl->addWidget(recent_list_, 1);
  auto * rrow = new QHBoxLayout;
  auto * recent_play_btn = new QPushButton("Play");
  iconize(
    recent_play_btn, "media-playback-start", QStyle::SP_MediaPlay,
    "Play the selected bag, continuing where you left it (stops the bag playing now)", true);
  auto * recent_open_btn = new QPushButton("Open");
  auto * recent_remove_btn = new QPushButton;
  auto * recent_clear_btn = new QPushButton;
  iconize(
    recent_open_btn, "document-open", QStyle::SP_DialogOpenButton,
    "Load the selected bag without playing it (for searching)", true);
  iconize(recent_remove_btn, "list-remove", QStyle::SP_DialogDiscardButton, "Remove from the list");
  iconize(recent_clear_btn, "edit-clear-all", QStyle::SP_DialogResetButton, "Clear the list");
  rrow->addWidget(recent_play_btn);
  rrow->addWidget(recent_open_btn);
  rrow->addStretch(1);
  rrow->addWidget(recent_remove_btn);
  rrow->addWidget(recent_clear_btn);
  rl->addLayout(rrow);
  // Uncompressed copies of compressed bags, kept so the next open is instant.
  auto * crow = new QHBoxLayout;
  cache_label_ = new QLabel;  // text and tooltip: refreshCacheInfo()
  cache_label_->setWordWrap(true);  // wraps instead of widening a narrow panel
  cache_limit_spin_ = new QDoubleSpinBox;
  cache_limit_spin_->setRange(1, 10000);
  cache_limit_spin_->setDecimals(0);
  cache_limit_spin_->setSuffix(" GB");
  cache_limit_spin_->setValue(cacheLimitGb());
  cache_limit_spin_->setToolTip(
    "When a new copy is made, the least recently used other copies are deleted\n"
    "until all of them fit in this size. Copies in use are never deleted.");
  auto * cache_clear_btn = new QPushButton;
  iconize(
    cache_clear_btn, "edit-delete", QStyle::SP_TrashIcon,
    "Delete the decompressed copies of compressed bags");
  cache_clear_btn->setToolTip("Delete all decompressed copies that are not in use");
  crow->addWidget(cache_label_, 1);
  crow->addWidget(new QLabel("Limit"));
  crow->addWidget(cache_limit_spin_);
  crow->addWidget(cache_clear_btn);
  rl->addLayout(crow);
  connect(
    cache_limit_spin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
    [this](double gb) {
      QSettings("rviz_bag_navigator", "rviz_bag_navigator").setValue("cache_limit_gb", gb);
      refreshCacheInfo();
    });
  connect(cache_clear_btn, &QPushButton::clicked, this, &BagNavigatorPanel::onClearCache);
  refreshCacheInfo();
  addSection(recent_tab, "Recent bags");
  auto open_recent = [this]() {
      if (auto * item = recent_list_->currentItem()) {
        loadBag(item->data(Qt::UserRole).toString());
      }
    };
  auto play_recent = [this]() {
      if (auto * item = recent_list_->currentItem()) {
        switchToBag(item->data(Qt::UserRole).toString());
      }
    };
  connect(recent_list_, &QListWidget::itemActivated, this, play_recent);
  connect(recent_play_btn, &QPushButton::clicked, this, play_recent);
  connect(recent_open_btn, &QPushButton::clicked, this, open_recent);
  connect(recent_remove_btn, &QPushButton::clicked, this, [this]() {
      auto * item = recent_list_->currentItem();
      if (!item) {
        return;
      }
      QSettings settings("rviz_bag_navigator", "rviz_bag_navigator");
      QStringList paths = settings.value("recent_bags").toStringList();
      paths.removeAll(item->data(Qt::UserRole).toString());
      settings.setValue("recent_bags", paths);
      refreshRecentBags();
    });
  connect(recent_clear_btn, &QPushButton::clicked, this, [this]() {
      QSettings("rviz_bag_navigator", "rviz_bag_navigator").remove("recent_bags");
      refreshRecentBags();
    });
  refreshRecentBags();

  // --- Search tab
  //  [+] [Aa]                         [Search]
  //  rules (one line each when wide)
  //  [<] [>]  9 hits          start [2.0 s] before
  //  hits | message      (side by side when the panel is wide and short)
  auto * search_tab = new QWidget;
  auto * sl = new QVBoxLayout(search_tab);
  sl->setContentsMargins(4, 4, 4, 4);
  sl->setSpacing(4);
  auto * srow = new QHBoxLayout;
  auto * add_rule_btn = new QToolButton;
  setIconOr(add_rule_btn, "list-add", "+");
  add_rule_btn->setText(add_rule_btn->icon().isNull() ? "+ Rule" : "Rule");
  add_rule_btn->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
  add_rule_btn->setAutoRaise(true);
  add_rule_btn->setToolTip(
    "Add a rule. A message is a hit if any enabled rule matches it.");
  auto * case_btn = new QToolButton;
  case_btn->setText("Aa");
  case_btn->setCheckable(true);
  case_btn->setAutoRaise(true);
  case_btn->setToolTip("Match case");
  case_check_ = case_btn;
  search_btn_ = new QPushButton("Search");
  search_btn_->setIcon(QIcon::fromTheme("edit-find"));
  search_btn_->setToolTip("Search the bag file with the rules (the player is not needed)");
  search_btn_->setDefault(true);
  search_folder_btn_ = new QPushButton("In folder…");
  search_folder_btn_->setIcon(QIcon::fromTheme("folder"));
  search_folder_btn_->setToolTip(
    "Search every bag in a folder (and its subfolders) with these rules. The results open in "
    "their own window; double-click a hit to play that bag from there.");
  srow->addWidget(add_rule_btn);
  srow->addWidget(case_btn);
  srow->addStretch();
  srow->addWidget(search_folder_btn_);
  srow->addWidget(search_btn_);
  sl->addLayout(srow);

  auto * rules_host = new QWidget;
  rules_layout_ = new QVBoxLayout(rules_host);
  rules_layout_->setContentsMargins(0, 0, 4, 0);
  rules_layout_->setSpacing(0);
  rules_layout_->addStretch();
  rules_scroll_ = new FitScrollArea(150);  // about four one-line (two two-line) rules, then scroll
  rules_scroll_->setWidgetResizable(true);
  rules_scroll_->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  rules_scroll_->setFrameShape(QFrame::NoFrame);
  rules_scroll_->setWidget(rules_host);
  rules_host->installEventFilter(rules_scroll_);

  auto * nav_row = new QHBoxLayout;
  auto * prev_btn = new QToolButton;
  prev_btn->setArrowType(Qt::LeftArrow);
  prev_btn->setToolTip("Previous hit");
  auto * next_btn = new QToolButton;
  next_btn->setArrowType(Qt::RightArrow);
  next_btn->setToolTip("Next hit");
  hits_label_ = new QLabel;
  hits_label_->setStyleSheet("color: gray;");
  nav_row->addWidget(prev_btn);
  nav_row->addWidget(next_btn);
  nav_row->addWidget(hits_label_);
  nav_row->addStretch();
  auto * map_btn = new QToolButton;
  map_btn->setText("◎ Map");
  map_btn->setAutoRaise(true);
  map_btn->setToolTip(
    "Tick the selected hit and move the view to it: a dot where the robot was, an arrow "
    "for the way it faced. Untick its box to remove it.\nOr tick any hits in the list "
    "yourself. To plot every hit of a rule, turn on ◎ in its find box.");
  connect(map_btn, &QToolButton::clicked, this, [this]() {
      const auto sel = results_tree_->selectedItems();
      if (sel.isEmpty()) {
        setStatus("Select a hit first, then Map shows where it happened.");
        return;
      }
      showHitOnMap(sel.front()->data(1, Qt::UserRole).toULongLong(), true);
    });
  nav_row->addWidget(map_btn);
  preroll_spin_ = new QDoubleSpinBox;
  preroll_spin_->setRange(0.0, 60.0);
  preroll_spin_->setValue(2.0);
  preroll_spin_->setDecimals(1);
  preroll_spin_->setPrefix("start ");
  preroll_spin_->setSuffix(" s before");
  preroll_spin_->setToolTip(
    "Going to a hit starts the bag this many seconds before it, so you see what led up "
    "to it. 0 = exactly at the hit.");
  nav_row->addWidget(preroll_spin_);

  results_tree_ = new QTreeWidget;
  results_tree_->setHeaderLabels({"Time", "Topic", "Match"});
  results_tree_->setRootIsDecorated(false);
  results_tree_->setUniformRowHeights(true);
  results_tree_->setAlternatingRowColors(true);
  results_tree_->setTextElideMode(Qt::ElideMiddle);
  results_tree_->header()->setStretchLastSection(true);
  results_tree_->setToolTip(
    "Tick: put the hit on the map (untick removes it). Click: see the message. "
    "Double-click: go there in the bag. Right-click: more.");
  results_tree_->setContextMenuPolicy(Qt::CustomContextMenu);
  connect(
    results_tree_, &QWidget::customContextMenuRequested, this,
    [this](const QPoint & pos) {showResultsMenu(pos);});
  result_view_ = new MessageView;
  result_view_->setPlaceholder("Select a hit to see its message");
  result_view_->setClosable(true);
  result_view_->hide();  // opens when a hit is clicked
  connect(result_view_, &MessageView::closeRequested, this, [this]() {
      result_view_->hide();
      results_tree_->clearSelection();
    });
  connect(result_view_, &MessageView::settingsChanged, this, [this]() {Q_EMIT configChanged();});

  // rules on top (as tall as they need); hits and message share the rest
  auto * lower = new QWidget;
  auto * lower_l = new QVBoxLayout(lower);
  lower_l->setContentsMargins(0, 0, 0, 0);
  lower_l->setSpacing(2);
  lower_l->addLayout(nav_row);
  auto * search_split = new AdaptiveSplitter;
  search_split->addWidget(results_tree_);
  search_split->addWidget(result_view_);
  search_split->setStretchFactor(0, 1);
  search_split->setStretchFactor(1, 1);
  lower_l->addWidget(search_split, 1);
  sl->addWidget(rules_scroll_);
  sl->addWidget(lower, 1);
  addSection(search_tab, "Search");

  // --- Watch tab: [topic v] [+] [follow]   then one card per topic (see buildWatchCard)
  auto * watch_tab = new QWidget;
  auto * wl = new QVBoxLayout(watch_tab);
  wl->setContentsMargins(4, 4, 4, 4);
  wl->setSpacing(4);
  auto * wrow = new QHBoxLayout;
  watch_combo_ = new QComboBox;
  watch_combo_->setEditable(true);
  watch_combo_->lineEdit()->setPlaceholderText("topic to watch");
  watch_combo_->setToolTip("Topics from the bag and live topics; you can also type a name");
  auto * add_watch_btn = new QToolButton;
  add_watch_btn->setAutoRaise(true);
  iconize(add_watch_btn, "list-add", QStyle::SP_FileDialogNewFolder, "Watch this topic");
  follow_seek_check_ = new QCheckBox("Follow seeks");
  follow_seek_check_->setChecked(true);
  follow_seek_check_->setToolTip(
    "When you jump in the bag (slider, -10 s / +10 s, Go to, step back, search hits), "
    "show each topic's last value before the new position, read from the bag.\n"
    "Untick to keep the last value received live until the topic publishes again.");
  wrow->addWidget(watch_combo_, 1);
  wrow->addWidget(add_watch_btn);
  wrow->addWidget(follow_seek_check_);
  wl->addLayout(wrow);

  // header: same columns as the rows; right-click (or the gear) chooses the optional ones
  watch_header_ = new QWidget;
  watch_header_->setContextMenuPolicy(Qt::CustomContextMenu);
  auto * hl = new QHBoxLayout(watch_header_);
  hl->setContentsMargins(0, 0, 0, 0);
  hl->setSpacing(4);
  hl->addSpacing(12);  // drag handle
  watch_head_topic_ = new QLabel("  Topic");
  hl->addWidget(watch_head_topic_);
  hl->addSpacing(12 + 4);  // rule dot
  const char * heads[] = {"Time", "Age", "Hz", "Gaps", "Msgs", "Type"};
  for (int k = 0; k < 6; ++k) {
    watch_head_cols_[k] = new QLabel(heads[k]);
    hl->addWidget(watch_head_cols_[k]);
  }
  auto * head_value = new QLabel("Latest message");
  head_value->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);  // may be cut
  hl->addWidget(head_value, 1);
  auto * cols_btn = new QToolButton;
  cols_btn->setAutoRaise(true);
  cols_btn->setText("⋮");
  cols_btn->setToolTip("Choose the columns (also: right-click the header)");
  hl->addWidget(cols_btn);
  for (QLabel * l : watch_header_->findChildren<QLabel *>()) {
    QFont f = l->font();
    f.setBold(true);
    l->setFont(f);
    l->setStyleSheet("color: gray;");
  }
  connect(watch_header_, &QWidget::customContextMenuRequested, this, [this](const QPoint & pos) {
      showWatchColumnsMenu(watch_header_->mapToGlobal(pos));
    });
  connect(cols_btn, &QToolButton::clicked, this, [this, cols_btn]() {
      showWatchColumnsMenu(cols_btn->mapToGlobal(QPoint(0, cols_btn->height())));
    });
  watch_header_->hide();
  wl->addWidget(watch_header_);

  auto * watch_host = new QWidget;
  watch_host_ = watch_host;
  watch_host->setAcceptDrops(true);
  watch_host->installEventFilter(this);  // drops, see watchDragEvent()
  watch_drop_line_ = new QFrame(watch_host);
  watch_drop_line_->setStyleSheet("background: palette(highlight);");
  watch_drop_line_->hide();
  watch_list_layout_ = new QVBoxLayout(watch_host);
  watch_list_layout_->setContentsMargins(0, 0, 0, 0);
  watch_list_layout_->setSpacing(0);
  watch_empty_label_ = new QLabel("Add a topic to see its latest message here.");
  watch_empty_label_->setStyleSheet("color: gray; padding: 8px;");
  watch_list_layout_->addWidget(watch_empty_label_);
  watch_list_layout_->addStretch();
  auto * watch_scroll = new QScrollArea;
  watch_scroll->setWidgetResizable(true);
  watch_scroll->setFrameShape(QFrame::NoFrame);
  watch_scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  watch_scroll->setWidget(watch_host);
  wl->addWidget(watch_scroll, 1);
  addSection(watch_tab, "Watch");

  // --- Latched tab
  auto * latched_tab = new QWidget;
  auto * ll = new QVBoxLayout(latched_tab);
  // One line, so it stays readable when the section is small; the details are in the tooltip.
  auto * latched_help = new QLabel("Ticked topics are re-sent after every seek (hover for more).");
  latched_help->setToolTip(
    "Ticked topics are re-published after every seek with their last value before the "
    "seek target, so RViz keeps the map and static TF. Topics recorded as latched "
    "(TRANSIENT_LOCAL) are ticked automatically.");
  latched_help->setWordWrap(true);  // must not widen a narrow panel
  ll->addWidget(latched_help);
  latched_list_ = new QListWidget;
  ll->addWidget(latched_list_, 1);
  auto * resend_btn = new QPushButton("Re-send");
  iconize(resend_btn, "view-refresh", QStyle::SP_BrowserReload, "", true);
  ll->addWidget(resend_btn);
  addSection(latched_tab, "Latched");


  // Activity bar: one row per running background task (hidden when nothing runs).
  activity_box_ = new QWidget;
  auto * activity_layout = new QVBoxLayout(activity_box_);
  activity_layout->setContentsMargins(0, 0, 0, 0);
  activity_layout->setSpacing(2);
  activity_box_->hide();
  // outside the scroll area: always visible, however short the panel is
  activity_box_->setContentsMargins(6, 0, 6, 0);
  outer->addWidget(activity_box_);

  // Status line: icon + one line of text, tinted by severity like RViz's status
  // (warning amber, error red, ok green); the whole text on hover.
  status_bar_ = new QFrame;
  status_bar_->setObjectName("bagnavStatus");
  auto * status_row = new QHBoxLayout(status_bar_);
  status_row->setContentsMargins(4, 2, 4, 2);
  status_row->setSpacing(6);
  status_icon_ = new QLabel;
  status_icon_->setFixedSize(16, 16);
  status_row->addWidget(status_icon_);
  status_label_ = new QLabel("Pick a bag folder, then Start player.");
  status_label_->setWordWrap(false);
  status_label_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
  status_row->addWidget(status_label_, 1);
  // History: the line above is replaced by every new message, so keep them (with time and
  // severity) and show them in full on demand.
  status_history_btn_ = new QToolButton;
  status_history_btn_->setAutoRaise(true);
  status_history_btn_->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
  status_history_btn_->setIcon(
    QIcon::fromTheme("document-open-recent", style()->standardIcon(QStyle::SP_FileDialogDetailedView)));
  status_history_btn_->setToolTip("Status history: every message in full, with time (click)");
  status_row->addWidget(status_history_btn_);
  connect(status_history_btn_, &QToolButton::clicked, this, &BagNavigatorPanel::showStatusHistory);
  status_label_->setCursor(Qt::PointingHandCursor);
  // At most two lines (the rest is elided, the whole text is the tooltip), so a long bag
  // path does not take the height the controls need.
  status_label_->installEventFilter(this);  // re-elide on resize, see eventFilter()
  outer->addWidget(status_bar_);
  setStatus(status_label_->text());

  // --- signals: bag / player / playback
  connect(browse_btn, &QPushButton::clicked, this, &BagNavigatorPanel::onBrowse);
  connect(reset_btn, &QPushButton::clicked, this, &BagNavigatorPanel::onReset);
  connect(bag_edit_, &QLineEdit::returnPressed, this, [this]() {
      loadBag(userBagPath(bag_edit_->text().trimmed()));
    });
  connect(start_btn, &QPushButton::clicked, this, &BagNavigatorPanel::onStartPlayer);
  connect(stop_btn, &QPushButton::clicked, this, &BagNavigatorPanel::onStopPlayer);
  connect(player_node_edit_, &QLineEdit::editingFinished, this, [this]() {discoverPlayer();});
  connect(play_btn_, &QPushButton::clicked, this, &BagNavigatorPanel::onTogglePause);
  connect(step_btn, &QPushButton::clicked, this, &BagNavigatorPanel::onStep);
  connect(step_back_btn, &QPushButton::clicked, this, &BagNavigatorPanel::onStepBack);
  connect(back_btn, &QPushButton::clicked, this, [this]() {
      const double c = seekBase();
      if (std::isfinite(c)) {seekOffset(c - 10.0);}
    });
  connect(fwd_btn, &QPushButton::clicked, this, [this]() {
      const double c = seekBase();
      if (std::isfinite(c)) {seekOffset(c + 10.0);}
    });
  connect(rate_spin_, &QDoubleSpinBox::editingFinished, this, &BagNavigatorPanel::onRateChanged);
  connect(goto_edit_, &QLineEdit::returnPressed, this, &BagNavigatorPanel::onGoTo);
  connect(time_mode_btn_, &QToolButton::clicked, this, &BagNavigatorPanel::showTimeModeMenu);
  updateTimeControls();
  connect(slider_, &QSlider::sliderReleased, this, &BagNavigatorPanel::onSliderReleased);
  connect(slider_, &QSlider::sliderMoved, this, &BagNavigatorPanel::onSliderMoved);
  connect(strip_, &EventStrip::clicked, this, [this](int ms) {seekOffset(ms / 1000.0);});
  // search
  connect(add_rule_btn, &QPushButton::clicked, this, &BagNavigatorPanel::onAddRule);
  connect(case_check_, &QAbstractButton::toggled, this, &BagNavigatorPanel::onRulesChanged);
  connect(search_btn_, &QPushButton::clicked, this, &BagNavigatorPanel::onSearch);
  connect(search_folder_btn_, &QPushButton::clicked, this, &BagNavigatorPanel::onSearchFolder);
  connect(
    results_tree_, &QTreeWidget::itemSelectionChanged, this,
    &BagNavigatorPanel::onResultSelected);
  connect(
    results_tree_, &QTreeWidget::itemChanged, this,
    [this](QTreeWidgetItem * item, int column) {
      if (column == 0) {
        setHitTicked(
          item->data(1, Qt::UserRole).toULongLong(), item->checkState(0) == Qt::Checked);
      }
    });
  connect(
    results_tree_, &QTreeWidget::itemDoubleClicked, this,
    &BagNavigatorPanel::onResultActivated);
  connect(prev_btn, &QToolButton::clicked, this, &BagNavigatorPanel::onPrevHit);
  connect(next_btn, &QToolButton::clicked, this, &BagNavigatorPanel::onNextHit);
  // watch
  connect(add_watch_btn, &QToolButton::clicked, this, &BagNavigatorPanel::onAddWatch);
  connect(watch_combo_->lineEdit(), &QLineEdit::returnPressed, this, &BagNavigatorPanel::onAddWatch);
  // latched
  connect(
    latched_list_, &QListWidget::itemChanged, this,
    &BagNavigatorPanel::onLatchedItemChanged);
  connect(resend_btn, &QPushButton::clicked, this, &BagNavigatorPanel::onResendLatched);

  tick_timer_ = new QTimer(this);
  connect(tick_timer_, &QTimer::timeout, this, &BagNavigatorPanel::onTick);
  seek_timer_ = new QTimer(this);
  seek_timer_->setSingleShot(true);
  seek_timer_->setInterval(kSeekSettleMs);
  connect(seek_timer_, &QTimer::timeout, this, &BagNavigatorPanel::flushSeek);

  onAddRule();  // start with one empty rule row
  instances().push_back(this);
}

BagNavigatorPanel::~BagNavigatorPanel()
{
  // Popped-out sections live in docks owned by the RViz window: take them back first.
  for (size_t i = 0; i < section_docks_.size(); ++i) {
    if (QDockWidget * d = section_docks_[i]) {
      section_docks_[i] = nullptr;
      section_bodies_[i]->setParent(section_boxes_[i]);
      delete d;
    }
  }
  auto & all = instances();
  all.erase(std::remove(all.begin(), all.end(), this), all.end());
  alive_->store(false);
  if (search_cancel_) {
    search_cancel_->store(true);
  }
  if (folder_cancel_) {
    folder_cancel_->store(true);
  }
  watches_.clear();  // drop subscriptions before anything else goes away
  stopRos();
  watch_worker_.reset();  // stops and joins its thread
  stopOwnPlayer();
}

void BagNavigatorPanel::startRos()
{
  static std::atomic<int> count{0};
  const std::string name =
    "rviz_bag_navigator_" + std::to_string(getpid()) + "_" + std::to_string(count++);
  node_ = std::make_shared<rclcpp::Node>(
    name, rclcpp::NodeOptions().start_parameter_services(false)
    .start_parameter_event_publisher(false));
  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);
  auto exec = executor_;
  spin_thread_ = std::thread([exec]() {
#ifdef __linux__
      prctl(PR_SET_NAME, "bagnav_ros", 0, 0, 0);
#endif
      try {
        exec->spin();
      } catch (const std::exception & e) {
        std::fprintf(stderr, "[rviz_bag_navigator] ROS thread stopped: %s\n", e.what());
      }
    });
}

void BagNavigatorPanel::stopRos()
{
  if (executor_) {
    executor_->cancel();
  }
  if (spin_thread_.joinable()) {
    spin_thread_.join();
  }
  if (executor_ && node_) {
    executor_->remove_node(node_);
  }
  executor_.reset();
}

void BagNavigatorPanel::onInitialize()
{
  startRos();
  auto clock = clock_;
  clock_sub_ = node_->create_subscription<rosgraph_msgs::msg::Clock>(
    "/clock", rclcpp::QoS(1).best_effort(),
    [clock](rosgraph_msgs::msg::Clock::ConstSharedPtr msg) {
      clock->store(static_cast<int64_t>(msg->clock.sec) * kNs + msg->clock.nanosec);
    });
  setPlayerBase("/rosbag2_player");
  discoverPlayer();
  map_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(
    kMapTopic, rclcpp::QoS(1).reliable().transient_local());
  // watches restored from the config before the node existed
  std::vector<WatchEntry> pending;
  for (auto & w : watches_) {
    if (!w.sub) {
      pending.push_back(std::move(w));
    }
  }
  watches_.clear();
  for (const auto & p : pending) {
    addWatch(p.topic);
    if (!watches_.empty() && watches_.back().topic == p.topic) {
      applyWatchSettings(watches_.back(), p);
    }
  }
  tick_timer_->start(100);

  for (QWidget * w = parentWidget(); w; w = w->parentWidget()) {
    if (auto * d = qobject_cast<QDockWidget *>(w)) {
      dock_ = d;
      dock_->installEventFilter(this);
      break;
    }
  }
  // RViz calls load() right after this when the panel comes from a config file; a panel
  // from "Add New Panel" gets no load(). Decide once that is known.
  QTimer::singleShot(0, this, &BagNavigatorPanel::adoptHiddenTwin);
  QTimer::singleShot(
    0, this, [this]() {
      // RViz's main window (window() is the dock itself while the panel floats).
      auto * main = qobject_cast<QMainWindow *>(window());
      for (QWidget * w : QApplication::topLevelWidgets()) {
        auto * mw = qobject_cast<QMainWindow *>(w);
        if (!main && mw && !mw->menuBar()->actions().isEmpty()) {
          main = mw;
        }
      }
      AppGuard::install(main);
    });
}

// ================================================================ closing / reopening
std::vector<BagNavigatorPanel *> & BagNavigatorPanel::instances()
{
  static std::vector<BagNavigatorPanel *> all;  // GUI thread only
  return all;
}

// Wide and short (docked under the 3D view): controls in a column on the left, sections side
// by side on the right. Otherwise everything stacked.
void BagNavigatorPanel::resizeEvent(QResizeEvent * event)
{
  rviz_common::Panel::resizeEvent(event);
  const int w = width();
  const int h = height();
  const bool wide = page_box_->direction() == QBoxLayout::LeftToRight;
  if (!wide && w > 900 && w > 1.8 * h) {
    page_box_->setDirection(QBoxLayout::LeftToRight);
    controls_box_->setMaximumWidth(520);
    section_split_->setOrientation(Qt::Horizontal);
    for (size_t i = 0; i < section_heads_.size(); ++i) {
      setSectionOpen(static_cast<int>(i), section_heads_[i]->isChecked());
    }
  } else if (wide && (w < 800 || w < 1.3 * h)) {
    page_box_->setDirection(QBoxLayout::TopToBottom);
    controls_box_->setMaximumWidth(QWIDGETSIZE_MAX);
    section_split_->setOrientation(Qt::Vertical);
    for (size_t i = 0; i < section_heads_.size(); ++i) {
      setSectionOpen(static_cast<int>(i), section_heads_[i]->isChecked());
    }
  }
}

void BagNavigatorPanel::addSection(QWidget * body, const QString & title)
{
  auto * box = new QWidget;
  auto * v = new QVBoxLayout(box);
  v->setContentsMargins(0, 0, 0, 0);
  v->setSpacing(0);
  auto * head = new QPushButton(title);
  head->setCheckable(true);
  head->setChecked(true);
  head->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  head->setStyleSheet(
    "QPushButton { text-align: left; font-weight: bold; padding: 4px 6px; border: none;"
    " border-top: 1px solid palette(mid); background: palette(button); }"
    "QPushButton:hover { background: palette(midlight); }");
  head->setToolTip("Click to fold or unfold. Double-click to show only this section.");
  head->installEventFilter(this);  // double-click, see eventFilter()
  auto * pop = new QToolButton;
  pop->setIcon(style()->standardIcon(QStyle::SP_TitleBarNormalButton));
  pop->setAutoRaise(true);
  pop->setToolTip(
    "Pop out into its own panel: drag it anywhere in RViz or float it as a window. "
    "Close that panel to put the section back here.");
  auto * head_row = new QHBoxLayout;
  head_row->setContentsMargins(0, 0, 0, 0);
  head_row->setSpacing(0);
  head_row->addWidget(head, 1);
  head_row->addWidget(pop);
  v->addLayout(head_row);
  v->addWidget(body, 1);
  v->addStretch(0);  // a folded section's header stays at the top (side by side layout)

  const int index = static_cast<int>(section_heads_.size());
  section_titles_.push_back(title);
  section_heads_.push_back(head);
  section_bodies_.push_back(body);
  section_boxes_.push_back(box);
  section_docks_.emplace_back();
  connect(head, &QPushButton::toggled, this, [this, index](bool open) {
      setSectionOpen(index, open);
    });
  connect(pop, &QToolButton::clicked, this, [this, index]() {popOutSection(index);});
  section_split_->addWidget(box);
  setSectionOpen(index, true);
}

void BagNavigatorPanel::setSectionOpen(int index, bool open)
{
  if (index < 0 || index >= static_cast<int>(section_heads_.size())) {
    return;
  }
  QPushButton * head = section_heads_[index];
  {
    const QSignalBlocker block(head);
    head->setChecked(open);
  }
  head->setIcon(style()->standardIcon(open ? QStyle::SP_ArrowDown : QStyle::SP_ArrowRight));
  section_bodies_[index]->setVisible(open);
  // A folded section keeps only its header; the splitter gives the rest to the open ones.
  // Side by side (wide layout) that means its header's width; stacked, its header's height.
  const bool side = section_split_->orientation() == Qt::Horizontal;
  section_boxes_[index]->setMaximumHeight(
    open || side ? QWIDGETSIZE_MAX : head->sizeHint().height());
  section_boxes_[index]->setMaximumWidth(
    open || !side ? QWIDGETSIZE_MAX : head->sizeHint().width() + 30);
}

int BagNavigatorPanel::sectionIndex(const QString & title) const
{
  for (size_t i = 0; i < section_titles_.size(); ++i) {
    if (section_titles_[i] == title) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

// Where a popped-out section goes: not into the dock area of this panel (both would be
// squeezed), but the left / right / bottom area with the fewest open panels. On a tie: the
// side opposite this panel, then the bottom (wide, good for tables).
Qt::DockWidgetArea BagNavigatorPanel::popOutArea(QMainWindow * main) const
{
  const Qt::DockWidgetArea own =
    (dock_ && !dock_->isFloating()) ? main->dockWidgetArea(dock_) : Qt::NoDockWidgetArea;
  const Qt::DockWidgetArea opposite =
    own == Qt::LeftDockWidgetArea ? Qt::RightDockWidgetArea : Qt::LeftDockWidgetArea;
  std::vector<Qt::DockWidgetArea> order{opposite, Qt::BottomDockWidgetArea,
    opposite == Qt::LeftDockWidgetArea ? Qt::RightDockWidgetArea : Qt::LeftDockWidgetArea};
  order.erase(std::remove(order.begin(), order.end(), own), order.end());
  auto used = [main](Qt::DockWidgetArea area) {
      int n = 0;
      for (QDockWidget * d : main->findChildren<QDockWidget *>()) {
        n += (d->isVisible() && !d->isFloating() && main->dockWidgetArea(d) == area) ? 1 : 0;
      }
      return n;
    };
  Qt::DockWidgetArea best = order.front();
  int best_n = used(best);
  for (const auto area : order) {
    const int n = used(area);
    if (n < best_n) {  // strictly fewer: earlier ones win ties
      best = area;
      best_n = n;
    }
  }
  return best;
}

void BagNavigatorPanel::popOutSection(int index)
{
  if (index < 0 || index >= static_cast<int>(section_docks_.size()) || section_docks_[index]) {
    return;
  }
  // The RViz window, also when this panel itself is floating.
  auto * main = qobject_cast<QMainWindow *>(dock_ ? dock_->parentWidget() : window());
  if (!main) {
    setStatus("Cannot pop out: the RViz main window was not found.");
    return;
  }
  const QString title = section_titles_[index];
  // RViz's own dock type, so the arrow buttons that hide a whole dock area (and RViz's
  // other dock handling) treat popped-out sections like any panel. A plain QDockWidget
  // stayed put when the area was hidden.
  auto * d = new rviz_common::PanelDockWidget(
    getName().isEmpty() ? title : title + " - " + getName());
  // Stable name: RViz saves and restores dock positions by object name.
  d->setObjectName(getName() + "/" + title);
  setSectionOpen(index, true);
  d->setWidget(section_bodies_[index]);
  section_boxes_[index]->hide();
  main->addDockWidget(popOutArea(main), d);
  d->installEventFilter(this);  // closing it puts the section back, see eventFilter()
  d->show();
  d->raise();
  section_docks_[index] = d;
  Q_EMIT configChanged();
}

void BagNavigatorPanel::dockBackSection(int index)
{
  if (index < 0 || index >= static_cast<int>(section_docks_.size())) {
    return;
  }
  QPointer<QDockWidget> d = section_docks_[index];
  if (!d) {
    return;
  }
  section_docks_[index] = nullptr;
  d->removeEventFilter(this);
  auto * layout = static_cast<QVBoxLayout *>(section_boxes_[index]->layout());
  layout->addWidget(section_bodies_[index], 1);  // takes it out of the dock
  section_boxes_[index]->show();
  setSectionOpen(index, true);
  d->deleteLater();
  Q_EMIT configChanged();
}

bool BagNavigatorPanel::eventFilter(QObject * watched, QEvent * event)
{
  if (watchDragEvent(watched, event)) {
    return true;
  }
  if ((watched == slider_ || watched == strip_) && event->type() == QEvent::ToolTip &&
    start_ns_ != 0)
  {
    auto * help = static_cast<QHelpEvent *>(event);
    const QPoint at = strip_->mapFromGlobal(help->globalPos());
    const int ms = strip_->valueAt(at.x());
    if (ms >= 0) {
      QString tip = timelineTip(ms);
      if (watched == strip_) {
        tip += "\n\n" + strip_->toolTip();
      }
      QToolTip::showText(help->globalPos(), tip, static_cast<QWidget *>(watched));
      return true;
    }
  }
  if (watched == status_label_ && event->type() == QEvent::MouseButtonRelease) {
    showStatusHistory();
    return true;
  }
  if (watched == status_label_ && event->type() == QEvent::Resize) {
    showStatus();
    return false;
  }
  if (event->type() == QEvent::Close) {
    for (int i = 0; i < static_cast<int>(section_docks_.size()); ++i) {
      if (section_docks_[i] && watched == section_docks_[i]) {
        dockBackSection(i);
        return false;
      }
    }
  }
  if (event->type() == QEvent::MouseButtonDblClick) {
    const auto it = std::find(section_heads_.begin(), section_heads_.end(), watched);
    if (it != section_heads_.end()) {
      const int solo = static_cast<int>(std::distance(section_heads_.begin(), it));
      for (int i = 0; i < static_cast<int>(section_heads_.size()); ++i) {
        setSectionOpen(i, i == solo);
      }
      return true;
    }
  }
  // Not while RViz itself is closing: it stops the player on the way out anyway.
  if (watched == dock_ && event->type() == QEvent::Close && window()->isVisible() &&
    !confirmClose())
  {
    event->ignore();
    return true;
  }
  // Closing the panel only hides its dock, so hide its popped-out sections with it and
  // bring them back when the panel is reopened (Panels menu).
  if (watched == dock_ && event->type() == QEvent::Close) {
    for (const auto & d : section_docks_) {
      if (d && d->isVisible()) {
        hidden_with_panel_.push_back(d);
        d->hide();
      }
    }
  }
  if (watched == dock_ && event->type() == QEvent::Show && !hidden_with_panel_.empty()) {
    for (const auto & d : hidden_with_panel_) {
      if (d && std::find(section_docks_.begin(), section_docks_.end(), d) !=
        section_docks_.end())
      {
        d->show();
      }
    }
    hidden_with_panel_.clear();
  }
  return rviz_common::Panel::eventFilter(watched, event);
}

bool BagNavigatorPanel::confirmClose()
{
  if (!player_ || player_->state() == QProcess::NotRunning) {
    return true;
  }
  QMessageBox box(
    QMessageBox::Question, "Bag player is still running",
    "The bag player started from this panel is still running.\n\n"
    "Closing only hides the panel: the bag, rules and watched topics stay loaded. "
    "Bring it back with Panels > " + getName() + ".",
    QMessageBox::NoButton, this);
  QAbstractButton * stop = box.addButton("Stop player and close", QMessageBox::AcceptRole);
  QAbstractButton * keep = box.addButton("Keep playing", QMessageBox::ActionRole);
  box.addButton(QMessageBox::Cancel);
  box.setDefaultButton(qobject_cast<QPushButton *>(stop));
  box.exec();
  if (box.clickedButton() == stop) {
    stopOwnPlayer();
    return true;
  }
  return box.clickedButton() == keep;
}

void BagNavigatorPanel::adoptHiddenTwin()
{
  if (loaded_from_config_ || !dock_) {
    return;
  }
  BagNavigatorPanel * twin = nullptr;
  for (BagNavigatorPanel * p : instances()) {
    if (p != this && p->dock_ && !p->dock_->isVisible()) {
      twin = p;
      break;
    }
  }
  if (!twin) {
    return;
  }
  // Find RViz's "Panels > Delete Panel > <our name>" entry, the only way to remove a panel
  // that also drops it from the saved config.
  QAction * remove_me = nullptr;
  for (QMenu * menu : window()->findChildren<QMenu *>()) {
    if (menu->title().remove('&') != "Delete Panel") {
      continue;
    }
    for (QAction * a : menu->actions()) {
      if (a->text() == getName()) {
        remove_me = a;
      }
    }
  }
  if (!remove_me) {
    return;  // keep both rather than guess
  }
  twin->dock_->show();
  twin->dock_->raise();
  twin->setStatus(
    "This BagNavigator was only hidden, so it was brought back instead of opening an empty "
    "one. Tip: reopen it from the Panels menu.");
  // Queued: deleting runs our destructor, which must not happen inside our own slot.
  QMetaObject::invokeMethod(remove_me, "trigger", Qt::QueuedConnection);
}

// ================================================================ config
void BagNavigatorPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  config.mapSetValue("BagPath", bag_path_);
  config.mapSetValue("PlayerNode", player_node_edit_->text());
  config.mapSetValue("Preroll", preroll_spin_->value());
  config.mapSetValue("StepBack", step_back_spin_->value());
  config.mapSetValue("Loop", loop_check_->isChecked());
  config.mapSetValue("CaseSensitive", case_check_->isChecked());
  config.mapSetValue("HitView", static_cast<int>(result_view_->mode()));
  config.mapSetValue("HitJqPath", result_view_->jqPath());
  config.mapSetValue("HitFont", result_view_->fontDelta());
  config.mapSetValue("WatchFollowSeeks", follow_seek_check_->isChecked());
  // By section name, so adding a section later does not mix up saved layouts.
  QStringList open, popped;
  for (size_t i = 0; i < section_titles_.size(); ++i) {
    if (section_heads_[i]->isChecked()) {
      open << section_titles_[i];
    }
    if (section_docks_[i]) {
      popped << section_titles_[i];
    }
  }
  config.mapSetValue("OpenSectionNames", open.join(','));
  config.mapSetValue(
    "AllSectionNames",
    QStringList(section_titles_.begin(), section_titles_.end()).join(','));
  config.mapSetValue("PoppedSectionNames", popped.join(','));
  config.mapSetValue(
    "SectionLayout", QString::fromLatin1(section_split_->saveState().toBase64()));

  config.mapSetValue("RobotFrame", robot_frame_);
  config.mapSetValue("MapShowPath", map_path_);
  rviz_common::Config rules = config.mapMakeChild("Rules");
  for (const auto & r : currentRules()) {
    rviz_common::Config c = rules.listAppendNew();
    c.mapSetValue("Enabled", r.enabled);
    c.mapSetValue("Topic", QString::fromStdString(r.topic));
    c.mapSetValue("Pattern", r.pattern);
    c.mapSetValue("Regex", r.regex);
    c.mapSetValue("OnlyChanges", r.only_changes);
    c.mapSetValue("PlotOnMap", r.plot);
    c.mapSetValue("Color", r.color.name());
  }
  config.mapSetValue("WatchColumns", static_cast<int>(watch_columns_));
  config.mapSetValue("TimeDisplay", timeDisplay().clock ? "clock" : "offset");
  config.mapSetValue("TimeZone", QString::fromUtf8(timeDisplay().zone_id));
  rviz_common::Config watch = config.mapMakeChild("Watch");
  for (const auto & w : watches_) {
    rviz_common::Config c = watch.listAppendNew();
    c.mapSetValue("Topic", QString::fromStdString(w.topic));
    c.mapSetValue("Filter", w.ui.view ? w.ui.view->filterText() : w.filter);
    c.mapSetValue("Regex", w.ui.view ? w.ui.view->filterRegex() : w.filter_regex);
    c.mapSetValue("CaseSensitive", w.ui.view ? w.ui.view->filterCase() : w.filter_case);
    c.mapSetValue("History", w.history);
    c.mapSetValue("Expanded", w.expanded);
    c.mapSetValue("View", w.ui.view ? static_cast<int>(w.ui.view->mode()) : w.view_mode);

    c.mapSetValue("Font", w.ui.view ? w.ui.view->fontDelta() : w.font);
    c.mapSetValue("Batch", w.batch);
    c.mapSetValue("Height", w.ui.view ? w.ui.view->userHeight() : w.height);
  }
}

void BagNavigatorPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  loaded_from_config_ = true;
  QString s;
  if (config.mapGetString("PlayerNode", &s)) {
    player_node_edit_->setText(s);
  }
  float f = 0.0f;
  if (config.mapGetFloat("Preroll", &f)) {
    preroll_spin_->setValue(f);
  }
  if (config.mapGetFloat("StepBack", &f)) {
    step_back_spin_->setValue(f);
  }
  bool b = true;
  if (config.mapGetBool("Loop", &b)) {
    loop_check_->setChecked(b);
  }
  if (config.mapGetBool("CaseSensitive", &b)) {
    case_check_->setChecked(b);
  }
  {
    QString v;
    int m = 0;
    if (config.mapGetInt("HitView", &m) && m >= 0 && m <= 2) {
      result_view_->setMode(static_cast<MessageView::Mode>(m));
    }
    if (config.mapGetInt("HitFont", &m)) {
      result_view_->setFontDelta(m);
    }
    if (config.mapGetString("HitJqPath", &v)) {
      result_view_->setJqPath(v);
    }
  }
  if (config.mapGetBool("WatchFollowSeeks", &b)) {
    follow_seek_check_->setChecked(b);
  }
  if (config.mapGetString("SectionLayout", &s)) {
    section_split_->restoreState(QByteArray::fromBase64(s.toLatin1()));
  }
  if (config.mapGetString("OpenSectionNames", &s)) {
    const QStringList open = s.split(',', Qt::SkipEmptyParts);
    // Sections the saved config did not know yet (added later) start open.
    QStringList known = {"Recent bags", "Search", "Watch", "Latched"};
    QString k;
    if (config.mapGetString("AllSectionNames", &k)) {
      known = k.split(',', Qt::SkipEmptyParts);
    }
    for (int i = 0; i < static_cast<int>(section_titles_.size()); ++i) {
      const QString & t = section_titles_[i];
      setSectionOpen(i, open.contains(t) || !known.contains(t));
    }
  }
  // RViz restores where these docks were from its saved window layout (by object name).
  if (config.mapGetString("PoppedSectionNames", &s)) {
    for (const QString & title : s.split(',', Qt::SkipEmptyParts)) {
      popOutSection(sectionIndex(title));
    }
  }
  if (config.mapGetString("BagPath", &s) && !s.isEmpty() && QDir(s).exists()) {
    loadBag(s);
  }

  config.mapGetString("RobotFrame", &robot_frame_);
  {
    QString mode, zone;
    if (config.mapGetString("TimeDisplay", &mode)) {
      config.mapGetString("TimeZone", &zone);
      setTimeDisplayAll(mode == "clock", zone.toUtf8());
    }
  }
  config.mapGetBool("MapShowPath", &map_path_);
  const rviz_common::Config rules = config.mapGetChild("Rules");
  if (rules.isValid() && rules.listLength() > 0) {
    clearRules();
    for (int i = 0; i < rules.listLength(); ++i) {
      const rviz_common::Config c = rules.listChildAt(i);
      SearchRule r;
      QString topic, color;
      c.mapGetBool("Enabled", &r.enabled);
      c.mapGetString("Topic", &topic);
      c.mapGetString("Pattern", &r.pattern);
      c.mapGetBool("Regex", &r.regex);
      c.mapGetBool("OnlyChanges", &r.only_changes);
      c.mapGetBool("PlotOnMap", &r.plot);
      c.mapGetString("Color", &color);
      r.topic = topic.toStdString();
      r.color = QColor(color).isValid() ? QColor(color) : ruleColor(i);
      addRuleRow(r);
    }
    onRulesChanged();
  }

  {
    int cols = 0;
    if (config.mapGetInt("WatchColumns", &cols)) {
      setWatchColumns(static_cast<unsigned>(cols));
    }
  }
  const rviz_common::Config watch = config.mapGetChild("Watch");
  for (int i = 0; watch.isValid() && i < watch.listLength(); ++i) {
    const rviz_common::Config c = watch.listChildAt(i);
    WatchEntry saved;
    if (c.getType() == rviz_common::Config::Map) {
      QString t;
      c.mapGetString("Topic", &t);
      saved.topic = t.toStdString();
      c.mapGetString("Filter", &saved.filter);
      c.mapGetBool("Regex", &saved.filter_regex);
      c.mapGetBool("CaseSensitive", &saved.filter_case);
      c.mapGetBool("History", &saved.history);
      c.mapGetBool("Expanded", &saved.expanded);
      c.mapGetInt("View", &saved.view_mode);
      c.mapGetString("JqPath", &saved.jq);
      c.mapGetInt("Font", &saved.font);
      c.mapGetInt("Batch", &saved.batch);
      c.mapGetInt("Height", &saved.height);
    } else {
      saved.topic = c.getValue().toString().toStdString();  // older configs: just the name
    }
    if (saved.topic.empty()) {
      continue;
    }
    if (node_) {
      addWatch(saved.topic);
      if (!watches_.empty() && watches_.back().topic == saved.topic) {
        applyWatchSettings(watches_.back(), saved);
      }
    } else {
      watches_.push_back(std::move(saved));  // subscribed in onInitialize()
    }
  }
}

// ================================================================ reset / bag
void BagNavigatorPanel::onReset()
{
  onStopPlayer();
  if (search_cancel_) {
    search_cancel_->store(true);
  }
  clearBag();
  ++seek_gen_;
  clock_->store(-1);
  paused_.store(-1);
  repeat_tl_supported_.reset();
  rate_spin_->setValue(1.0);
  goto_edit_->clear();
  setStatus("Navigator reset. Pick a bag folder to start again. Rules and watched topics are kept.");
}

void BagNavigatorPanel::clearBag()
{
  ++load_gen_;
  ++cache_gen_;
  ++*watch_sync_gen_;
  if (watch_worker_) {
    watch_worker_->closeReader();
  }
  seek_timer_->stop();
  pending_seek_s_.reset();
  pending_resume_s_.reset();
  step_after_seek_ = false;
  bag_path_.clear();
  storage_id_.clear();
  start_ns_ = 0;
  duration_s_ = 0.0;
  msg_rate_ = 0.0;
  topic_types_.clear();
  topic_counts_.clear();
  latched_.clear();   // also destroys our latched publishers
  if (latched_cancel_) {
    latched_cancel_->store(true);
  }
  endTask(latched_task_);
  endTask(search_task_);
  endTask(watch_task_);
  if (prep_cancel_) {
    prep_cancel_->store(true);  // the player for the old bag is not wanted any more
  }
  endTask(prep_task_);
  prep_task_ = 0;
  search_btn_->setText("Search");
  hits_.clear();
  shown_offsets_.clear();
  searching_ = false;
  search_btn_->setEnabled(true);
  bag_edit_->clear();
  {
    const QSignalBlocker block(latched_list_);
    latched_list_->clear();
  }
  results_tree_->clear();
  result_view_->clear();
  if (pose_cancel_) {
    pose_cancel_->store(true);
  }
  endTask(pose_task_);
  pose_task_ = 0;
  pose_loading_ = false;
  pose_waiters_.clear();
  pose_track_.reset();
  map_selected_.reset();
  map_picked_.clear();
  clearMapMarkers();
  strip_->setLanes({});
  slider_->setRange(0, 0);
  updateTimeControls();
  refreshTopicCombos();
}

void BagNavigatorPanel::onBrowse()
{
  const QString dir = QFileDialog::getExistingDirectory(
    this, "Select bag folder", bag_path_.isEmpty() ? QDir::homePath() : bag_path_);
  if (!dir.isEmpty()) {
    loadBag(dir);
  }
}

bool BagNavigatorPanel::loadBag(const QString & path)
{
  const std::string uri = QDir(path).absolutePath().toStdString();
  rosbag2_storage::MetadataIo io;
  if (!io.metadata_file_exists(uri)) {
    setStatus("No metadata.yaml in " + path);
    return false;
  }
  rosbag2_storage::BagMetadata md;
  try {
    md = io.read_metadata(uri);
  } catch (const std::exception & e) {
    setStatus(QString("Could not read bag metadata: %1").arg(e.what()));
    return false;
  }

  rememberPosition();  // of the bag being left, for switching back
  // A player started from this panel for another bag must not keep running.
  if (player_ && player_->state() != QProcess::NotRunning &&
    QString::fromStdString(uri) != bag_path_)
  {
    stopOwnPlayer();
  }
  clearBag();

  start_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
    md.starting_time.time_since_epoch()).count();
  duration_s_ = std::chrono::duration<double>(md.duration).count();
  storage_id_ = md.storage_identifier;
  msg_rate_ = duration_s_ > 0.0 ? static_cast<double>(md.message_count) / duration_s_ : 0.0;

  std::set<std::string> latched_by_qos;
  for (const auto & t : md.topics_with_message_count) {
    const auto & tm = t.topic_metadata;
    topic_types_[tm.name] = tm.type;
    topic_counts_[tm.name] = t.message_count;
    // /rosout is transient local too (a log history), but re-sending the whole log after
    // every seek is not what "latched" is for here: map, static TF, robot description.
    const bool is_log = tm.name == "/rosout" ||
      (tm.name.size() > 7 && tm.name.compare(tm.name.size() - 7, 7, "/rosout") == 0);
    if (!is_log && isTransientLocal(tm.offered_qos_profiles)) {
      latched_by_qos.insert(tm.name);
    }
  }
  // Older bags may carry no QoS info: fall back to the usual latched topics.
  const bool use_fallback = latched_by_qos.empty();
  const std::set<std::string> fallback{"/map", "/tf_static", "/robot_description"};
  {
    const QSignalBlocker block(latched_list_);
    for (const auto & [name, type] : topic_types_) {
      const bool by_qos = latched_by_qos.count(name) > 0;
      const bool checked = by_qos || (use_fallback && fallback.count(name) > 0);
      auto * item = new QListWidgetItem(
        QString::fromStdString(name) + (by_qos ? "   (latched in bag)" : ""));
      item->setData(Qt::UserRole, QString::fromStdString(name));
      item->setFlags(item->flags() | Qt::ItemIsUserCheckable);
      item->setCheckState(checked ? Qt::Checked : Qt::Unchecked);
      if (checked) {
        latched_list_->insertItem(0, item);
      } else {
        latched_list_->addItem(item);
      }
    }
  }

  bag_path_ = QString::fromStdString(uri);
  bag_edit_->setText(bag_path_);
  slider_->setRange(0, static_cast<int>(duration_s_ * 1000.0));
  updateTimeControls();  // the zone's short name, and whether this bag has real dates
  refreshTopicCombos();
  setStatus(
    QString("Bag loaded: %1 long, %2 topics. Press Start player, or Search.")
    .arg(fmtTime(duration_s_)).arg(topic_types_.size()));
  cacheLatchedTopics();
  rememberRecentBag(bag_path_);
  return true;
}

void BagNavigatorPanel::rememberRecentBag(const QString & path)
{
  constexpr int kMaxRecent = 20;
  QSettings settings("rviz_bag_navigator", "rviz_bag_navigator");
  QStringList paths = settings.value("recent_bags").toStringList();
  paths.removeAll(path);
  paths.prepend(path);
  while (paths.size() > kMaxRecent) {
    paths.removeLast();
  }
  settings.setValue("recent_bags", paths);
  // Other BagNavigator panels show the same list.
  for (BagNavigatorPanel * p : instances()) {
    p->refreshRecentBags();
  }
}

void BagNavigatorPanel::refreshRecentBags()
{
  if (!recent_list_) {
    return;
  }
  const QStringList paths =
    QSettings("rviz_bag_navigator", "rviz_bag_navigator").value("recent_bags").toStringList();
  recent_list_->clear();
  for (const QString & path : paths) {
    const QFileInfo info(path);
    const bool there = QFileInfo::exists(QDir(path).filePath("metadata.yaml"));
    // Bag folder name first; its parent folder (often the more telling name) after it.
    const auto pos = savedPosition(path);
    auto * item = new QListWidgetItem(
      info.fileName() + "    " + info.dir().dirName() + (there ? "" : "    (not found)") +
      (pos ? "    · at " + fmtTime(*pos) : QString()));
    item->setData(Qt::UserRole, path);
    item->setToolTip(
      path + (pos ? "\nDouble-click: play from " + fmtTime(*pos) + ", where you left it" :
      QString()));
    if (!there) {
      item->setForeground(palette().brush(QPalette::Disabled, QPalette::Text));
    }
    if (path == bag_path_) {
      QFont f = item->font();
      f.setBold(true);
      item->setFont(f);
    }
    recent_list_->addItem(item);
  }
}

void BagNavigatorPanel::refreshCacheInfo()
{
  if (!cache_label_) {
    return;
  }
  const QStringList dirs = knownCaches();
  qint64 total = 0;
  for (const QString & d : dirs) {
    total += dirSize(d);
  }
  cache_label_->setText(
    dirs.isEmpty() ? QString("Cache: empty") :
    QString("Cache: %1 in %2 bag%3").arg(fmtBytes(total)).arg(dirs.size())
    .arg(dirs.size() == 1 ? "" : "s"));
  cache_label_->setToolTip(
    "Compressed bags (.zstd / .xz) are decompressed once into a hidden\n"
    ".rviz_bag_navigator folder inside the bag folder, so the next open is instant." +
    (dirs.isEmpty() ? QString() : "\n\n" + dirs.join('\n')));
  // Another panel may have changed the limit.
  const QSignalBlocker block(cache_limit_spin_);
  cache_limit_spin_->setValue(cacheLimitGb());
}

void BagNavigatorPanel::onClearCache()
{
  QStringList dirs = knownCaches();
  if (dirs.isEmpty()) {
    setStatus("The cache is already empty.");
    return;
  }
  qint64 total = 0;
  for (const QString & d : dirs) {
    total += dirSize(d);
  }
  const auto answer = QMessageBox::question(
    this, "Clear cache",
    QString("Delete the decompressed copies of %1 bag%2 (%3)?\n\n"
    "The bags themselves are not touched. Copies in use are kept. "
    "A cleared bag is decompressed again the next time it is opened.")
    .arg(dirs.size()).arg(dirs.size() == 1 ? "" : "s").arg(fmtBytes(total)));
  if (answer != QMessageBox::Yes) {
    return;
  }
  // Not while a bag is being decompressed: that copy would be deleted half written.
  std::unique_lock<std::mutex> lock(cacheMutex(), std::try_to_lock);
  if (!lock.owns_lock()) {
    setStatus("A bag is being decompressed right now; clear the cache when it is done.");
    return;
  }
  dirs = knownCaches();
  const auto in_use = cachesInUse(dirs);
  qint64 freed = 0;
  int kept = 0;
  for (const QString & d : dirs) {
    if (in_use.count(d)) {
      ++kept;
      continue;
    }
    const qint64 size = dirSize(d);
    if (QDir(d).removeRecursively()) {
      freed += size;
    } else {
      ++kept;
    }
  }
  lock.unlock();
  setStatus(
    QString("Cache cleared: freed %1.").arg(fmtBytes(freed)) +
    (kept ? QString(" Kept %1 copy(ies) still in use (e.g. by a running player).").arg(kept) :
    QString()));
  for (BagNavigatorPanel * p : instances()) {
    p->refreshCacheInfo();
  }
}

void BagNavigatorPanel::refreshTopicCombos()
{
  QStringList topics;
  for (const auto & [name, type] : topic_types_) {
    topics << QString::fromStdString(name);
  }
  // rule topic combos (editable: keep what the user typed)
  for (const auto & row : rule_rows_) {
    QComboBox * combo = row.topic;
    const QString cur = combo->currentText();
    const QSignalBlocker block(combo);
    combo->clear();
    combo->addItem(kAllTopics);
    combo->addItems(topics);
    combo->setCurrentText(cur);
  }
  // watch combo: bag topics + live topics
  if (node_) {
    for (const auto & [name, types] : node_->get_topic_names_and_types()) {
      const QString q = QString::fromStdString(name);
      if (!topics.contains(q)) {
        topics << q;
      }
    }
  }
  const QString cur = watch_combo_->currentText();
  watch_combo_->clear();
  watch_combo_->addItems(topics);
  watch_combo_->setCurrentText(cur);
}

// ================================================================ player discovery
void BagNavigatorPanel::setPlayerBase(const QString & base)
{
  if (!node_) {
    player_base_ = base;
    paused_.store(-1);
    return;
  }
  // The name comes from the Player node box, so it can be anything the user typed (even
  // half typed: the tick re-reads the box every second). An invalid ROS name ("2", "a b")
  // makes create_client throw, and an exception escaping here aborts all of RViz.
  const std::string b = base.toStdString();
  try {
    auto seek = node_->create_client<rosbag2_interfaces::srv::Seek>(b + "/seek");
    auto rate = node_->create_client<rosbag2_interfaces::srv::SetRate>(b + "/set_rate");
    auto toggle = node_->create_client<rosbag2_interfaces::srv::TogglePaused>(b + "/toggle_paused");
    auto next = node_->create_client<rosbag2_interfaces::srv::PlayNext>(b + "/play_next");
    auto paused = node_->create_client<rosbag2_interfaces::srv::IsPaused>(b + "/is_paused");
    auto pause = node_->create_client<rosbag2_interfaces::srv::Pause>(b + "/pause");
    auto resume = node_->create_client<rosbag2_interfaces::srv::Resume>(b + "/resume");
    auto burst = node_->create_client<rosbag2_interfaces::srv::Burst>(b + "/burst");
    pause_client_ = pause;
    resume_client_ = resume;
    burst_client_ = burst;
    seek_client_ = seek;
    rate_client_ = rate;
    toggle_client_ = toggle;
    next_client_ = next;
    paused_client_ = paused;
  } catch (const std::exception & e) {
    rcutils_reset_error();
    if (base != rejected_base_) {  // once per bad name, not every tick
      rejected_base_ = base;
      setStatus(
        QString("Player node \"%1\" is not a valid ROS node name (letters, digits and _, "
        "not starting with a digit). Clear the box to auto-detect.").arg(base));
    }
    return;
  }
  rejected_base_.clear();
  player_base_ = base;
  paused_.store(-1);
}

void BagNavigatorPanel::discoverPlayer()
{
  if (!node_) {
    return;
  }
  const QString manual = player_node_edit_->text().trimmed();
  if (!manual.isEmpty()) {
    const QString base = manual.startsWith('/') ? manual : "/" + manual;
    if (base != player_base_ && base != rejected_base_) {
      setPlayerBase(base);
    }
    return;
  }
  // Auto: any service of type rosbag2_interfaces/srv/Seek named "<node>/seek"
  const std::string suffix = "/seek";
  for (const auto & [name, types] : node_->get_service_names_and_types()) {
    const bool is_seek = std::find(types.begin(), types.end(), kSeekType) != types.end();
    if (is_seek && name.size() > suffix.size() &&
      name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0)
    {
      const QString base = QString::fromStdString(name.substr(0, name.size() - suffix.size()));
      if (base != player_base_) {
        setPlayerBase(base);
      }
      return;
    }
  }
}

bool BagNavigatorPanel::playerReady() const
{
  return seek_client_ && seek_client_->service_is_ready();
}

// ================================================================ player process
bool BagNavigatorPanel::playerSupportsRepeatTransientLocal()
{
  if (!repeat_tl_supported_) {
    QProcess p;
    p.start("ros2", {"bag", "play", "--help"});
    const bool ok = p.waitForFinished(10000);
    const QString help = QString::fromUtf8(p.readAllStandardOutput());
    repeat_tl_supported_ = ok && help.contains("--repeat-all-transient-local");
  }
  return *repeat_tl_supported_;
}

void BagNavigatorPanel::onStartPlayer()
{
  // Play what the Bag box says: a path pasted there (without Enter) replaces the loaded bag.
  const QString typed = bag_edit_->text().trimmed();
  if (typed.isEmpty() && bag_path_.isEmpty()) {
    setStatus("Pick a bag folder first (Browse, Recent bags, or paste its path in the Bag box).");
    return;
  }
  if (!typed.isEmpty() && userBagPath(typed) != userBagPath(bag_path_)) {
    if (!loadBag(userBagPath(typed))) {
      return;  // loadBag said why
    }
  }
  if (player_ && player_->state() != QProcess::NotRunning) {
    setStatus("Player is already running.");
    return;
  }
  if (playerReady() && !stopForeignPlayers("start this bag")) {
    setStatus(
      "Another player is already running (" + player_base_ +
      "). Stop it first, or just use it: the controls work with it.");
    return;
  }
  if (prep_task_) {
    setStatus("The bag is still being prepared for the player; it starts when ready.");
    return;
  }
  // A compressed bag is played from its uncompressed copy, made here the first time. That
  // can take minutes, and may have to wait for a search doing the same: off the GUI thread,
  // so RViz stays responsive. Also probe the player's options there (runs `ros2`).
  if (prep_cancel_) {
    prep_cancel_->store(true);
  }
  prep_cancel_ = std::make_shared<std::atomic<bool>>(false);
  auto cancel = prep_cancel_;
  prep_task_ = beginTask(
    "Preparing the bag for the player (a compressed bag is decompressed once) ...",
    [this]() {
      if (prep_cancel_) {
        prep_cancel_->store(true);
      }
      endTask(prep_task_);
      prep_task_ = 0;
      setStatus("Player start cancelled. A decompression already running still finishes, "
      "so the next start is quick.");
    }, 0);
  setStatus("Preparing the bag for the player ...");
  start_btn_->setEnabled(false);  // right away, not on the next tick
  start_btn_->setText("Starting ...");
  const std::string uri = bag_path_.toStdString();
  const bool probe = !repeat_tl_supported_.has_value();
  const uint64_t gen = load_gen_;
  auto alive = alive_;
  std::thread([this, alive, cancel, uri, probe, gen]() {
      QString path, error;
      try {
        path = QString::fromStdString(playableUri(uri));
      } catch (const std::exception & e) {
        error = e.what();
      }
      std::optional<bool> repeat;
      if (probe && error.isEmpty() && !cancel->load()) {
        std::string help;
        if (FILE * f = ::popen("ros2 bag play --help 2>/dev/null", "r")) {
          char buf[4096];
          size_t n;
          while ((n = std::fread(buf, 1, sizeof(buf), f)) > 0) {
            help.append(buf, n);
          }
          ::pclose(f);
        }
        repeat = help.find("--repeat-all-transient-local") != std::string::npos;
      }
      QMetaObject::invokeMethod(
        qApp, [this, alive, cancel, path, error, repeat, gen]() {
          if (!alive->load()) {
            return;
          }
          if (repeat) {
            repeat_tl_supported_ = repeat;
          }
          if (cancel->load() || gen != load_gen_) {
            return;  // cancelled, or another bag was loaded meanwhile
          }
          endTask(prep_task_);
          prep_task_ = 0;
          if (!error.isEmpty()) {
            setStatus("Could not prepare the bag for the player: " + error);
            return;
          }
          startPlayerProcess(path);
        }, Qt::QueuedConnection);
    }).detach();
}

void BagNavigatorPanel::startPlayerProcess(const QString & play_path)
{
  if (player_ && player_->state() != QProcess::NotRunning) {
    return;
  }
  QStringList args{"bag", "play", play_path, "--clock", "--read-ahead-queue-size", "10000"};
  if (loop_check_->isChecked()) {
    args << "--loop";
  }
  if (playerSupportsRepeatTransientLocal()) {
    args << "--repeat-all-transient-local";  // newer distros (Lyrical+)
  }
  const QString qos_file = writeLatchedQosOverrides();
  if (!qos_file.isEmpty()) {
    args << "--qos-profile-overrides-path" << qos_file;
  }

  if (!player_) {
    player_ = new PlayerProcess(this);
    player_->setProcessChannelMode(QProcess::ForwardedChannels);
    connect(
      player_, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), this,
      [this](int code, QProcess::ExitStatus) {
        setStatus(
          QString("Player stopped (exit code %1). The bag stays loaded for searching; "
          "use Reset to clear it.").arg(code));
      });
  }
  player_->start("ros2", args);
  playing_bag_ = bag_path_;
  if (!player_->waitForStarted(5000)) {
    playing_bag_.clear();
    setStatus("Could not start `ros2 bag play`. Is ROS sourced in the shell that started RViz?");
    return;
  }
  setStatus("Player started: ros2 " + args.join(' '));
}

void BagNavigatorPanel::onStopPlayer()
{
  rememberPosition();
  if (player_ && player_->state() != QProcess::NotRunning) {
    stopOwnPlayer();
    return;
  }
  if (playerReady() && !stopForeignPlayers("stop it")) {
    setStatus(
      "This player (" + player_base_ + ") was not started from the panel and was not stopped. "
      "Stop it in its own terminal.");
  }
}

void BagNavigatorPanel::stopOwnPlayer()
{
  if (!player_ || player_->state() == QProcess::NotRunning) {
    return;
  }
#ifdef Q_OS_UNIX
  // pid <= 0 would signal RViz's own process group (or everything): never.
  const auto pid = static_cast<pid_t>(player_->processId());
  if (pid > 0) {
    ::kill(pid, SIGINT);  // clean shutdown like Ctrl+C
  } else {
    player_->terminate();
  }
#else
  player_->terminate();
#endif
  if (!player_->waitForFinished(3000)) {
    player_->kill();
    player_->waitForFinished(1000);
  }
  clock_->store(-1);
  paused_.store(-1);
}

// A player this panel did not start (another terminal, or left over from an RViz that
// crashed) blocks starting a new one. Offer to stop it. Returns true when it is gone.
bool BagNavigatorPanel::stopForeignPlayers(const QString & purpose)
{
  const qint64 own = (player_ && player_->state() != QProcess::NotRunning) ?
    player_->processId() : -1;
  const auto players = findLocalPlayers(own);
  if (players.empty()) {
    return false;  // not on this machine (or not found): nothing we can stop
  }
  QStringList lines;
  for (const auto & p : players) {
    lines << QString("pid %1:  %2").arg(p.pid).arg(p.cmdline);
  }
  const auto answer = QMessageBox::question(
    this, "Bag player already running",
    QString("A bag player that this panel did not start is running:\n\n%1\n\n"
    "Stop it to %2?").arg(lines.join("\n\n"), purpose),
    QMessageBox::Yes | QMessageBox::No, QMessageBox::Yes);
  if (answer != QMessageBox::Yes) {
    return false;
  }
#ifdef Q_OS_UNIX
  auto anyAlive = [&players]() {
      return std::any_of(
        players.begin(), players.end(),
        [](const LocalPlayer & p) {return ::kill(static_cast<pid_t>(p.pid), 0) == 0;});
    };
  for (int sig : {SIGINT, SIGKILL}) {  // like Ctrl+C first, force after 3 s
    for (const auto & p : players) {
      if (p.pid > 0 && p.pid != ::getpid()) {
        ::kill(static_cast<pid_t>(p.pid), sig);
      }
    }
    for (int i = 0; i < 30 && anyAlive(); ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    if (!anyAlive()) {
      break;
    }
  }
  clock_->store(-1);
  paused_.store(-1);
  return !anyAlive();
#else
  return false;
#endif
}

// ================================================================ latched topics
std::vector<std::string> BagNavigatorPanel::checkedLatchedTopics() const
{
  std::vector<std::string> names;
  for (int i = 0; i < latched_list_->count(); ++i) {
    const auto * item = latched_list_->item(i);
    if (item->checkState() == Qt::Checked) {
      names.push_back(item->data(Qt::UserRole).toString().toStdString());
    }
  }
  return names;
}

QString BagNavigatorPanel::writeLatchedQosOverrides()
{
  const auto names = checkedLatchedTopics();
  if (names.empty()) {
    return {};
  }
  const QString path = QDir(QDir::tempPath()).filePath("rviz_bag_navigator_qos.yaml");
  QFile f(path);
  if (!f.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
    return {};
  }
  QTextStream out(&f);
  for (const auto & name : names) {
    const bool is_tf = topic_types_[name] == kTfType;
    out << QString::fromStdString(name) << ":\n"
        << "  history: keep_last\n"
        << "  depth: " << (is_tf ? 100 : 1) << "\n"
        << "  reliability: reliable\n"
        << "  durability: transient_local\n";
  }
  return path;
}

void BagNavigatorPanel::onLatchedItemChanged(QListWidgetItem *)
{
  cacheLatchedTopics();
}

void BagNavigatorPanel::cacheLatchedTopics()
{
  const auto names = checkedLatchedTopics();
  latched_.clear();
  for (const auto & n : names) {
    latched_.push_back(LatchedTopic{n, topic_types_[n], {}, false, nullptr});
  }
  const uint64_t gen = ++cache_gen_;
  if (names.empty() || bag_path_.isEmpty()) {
    return;
  }
  const std::string uri = bag_path_.toStdString();
  const std::string storage = storage_id_;
  auto alive = alive_;
  if (latched_cancel_) {
    latched_cancel_->store(true);
  }
  latched_cancel_ = std::make_shared<std::atomic<bool>>(false);
  latched_done_ = std::make_shared<std::atomic<uint64_t>>(0);
  latched_total_ = 0;
  for (const auto & n : names) {
    latched_total_ += topic_counts_.count(n) ? topic_counts_[n] : 0;
  }
  endTask(latched_task_);
  latched_task_ = beginTask(
    "Caching latched topics (map, static TF) for re-sending after seeks ...",
    [this]() {
      if (latched_cancel_) {
        latched_cancel_->store(true);
      }
      ++cache_gen_;  // its result is dropped
      endTask(latched_task_);
      setStatus("Latched caching stopped: the map and static TF may vanish after a seek. "
      "Tick a topic in Latched to cache again.");
    });
  auto cancel = latched_cancel_;
  auto done = latched_done_;

  std::thread([this, alive, gen, names, uri, storage, cancel, done]() {
      std::map<std::string, std::vector<CachedMsg>> cache;
      std::set<std::string> truncated;
      QString error;
      try {
        auto reader = openReader(uri, storage);
        rosbag2_storage::StorageFilter filter;
        filter.topics = names;
        reader->set_filter(filter);
        size_t total = 0;
        while (reader->has_next() && alive->load() && !cancel->load()) {
          auto m = reader->read_next();
          ++*done;
          const size_t size = m->serialized_data->buffer_length;
          if (total + size > kLatchedCacheLimit) {
            truncated.insert(m->topic_name);
            continue;
          }
          total += size;
          cache[m->topic_name].push_back(
            {messageTime(*m, 0), std::make_shared<rclcpp::SerializedMessage>(*m->serialized_data)});
        }
      } catch (const std::exception & e) {
        error = e.what();
      }
      QMetaObject::invokeMethod(
        qApp, [this, alive, gen, cache = std::move(cache), truncated, error]() mutable {
          if (!alive->load() || gen != cache_gen_) {
            return;
          }
          endTask(latched_task_);
          if (!error.isEmpty()) {
            setStatus("Caching latched topics failed: " + error);
            return;
          }
          size_t count = 0;
          for (auto & lt : latched_) {
            auto it = cache.find(lt.name);
            if (it != cache.end()) {
              lt.msgs = std::move(it->second);
              std::sort(
                lt.msgs.begin(), lt.msgs.end(),
                [](const CachedMsg & a, const CachedMsg & b) {return a.stamp_ns < b.stamp_ns;});
              count += lt.msgs.size();
            }
            lt.truncated = truncated.count(lt.name) > 0;
          }
          QString msg = QString("Ready to re-send %1 latched topic(s) (%2 msgs) after seeks.")
          .arg(latched_.size()).arg(count);
          if (!truncated.empty()) {
            msg += " Cache limit reached: some later messages are not kept.";
          }
          setStatus(msg);
          // The player may already be past them: a start that resumes mid-bag jumps over the
          // map before this cache was ready (it waits for the decompression), and a seek
          // meanwhile found nothing to send. Send what applies at the current position now.
          const double off = currentOffset();
          if (playerReady() && std::isfinite(off)) {
            republishLatched(start_ns_ + static_cast<int64_t>(off * kNs), true);
          }
        }, Qt::QueuedConnection);
    }).detach();
}

// `force`: send even what RViz already has (after it reset, or when asked). Otherwise only
// topics whose latched message at `up_to_ns` differs from the one sent last: re-sending an
// unchanged map makes RViz rebuild its texture for nothing (a visible frame-rate dip).
void BagNavigatorPanel::republishLatched(int64_t up_to_ns, bool force)
{
  if (!node_) {
    return;
  }
  size_t sent = 0;
  for (auto & lt : latched_) {
    auto end = std::upper_bound(
      lt.msgs.begin(), lt.msgs.end(), up_to_ns,
      [](int64_t t, const CachedMsg & m) {return t < m.stamp_ns;});
    if (end == lt.msgs.begin()) {
      continue;  // not published yet at this point of the bag
    }
    const int64_t stamp = (end - 1)->stamp_ns;
    if (!force && stamp == lt.sent_stamp) {
      continue;  // RViz still shows this one
    }
    const bool is_tf = lt.type == kTfType;
    try {
      if (!lt.pub) {
        const size_t depth = is_tf ? kTfRepublishMax : 1;
        lt.pub = node_->create_generic_publisher(
          lt.name, lt.type, rclcpp::QoS(rclcpp::KeepLast(depth)).reliable().transient_local());
      }
      // TF statics come from several broadcasters: send them all. Others: last value only.
      auto begin = is_tf ?
        end - std::min<std::ptrdiff_t>(std::distance(lt.msgs.begin(), end), kTfRepublishMax) :
        end - 1;
      for (auto it = begin; it != end; ++it) {
        lt.pub->publish(*it->data);
        ++sent;
      }
      lt.sent_stamp = stamp;
    } catch (const std::exception & e) {
      setStatus(QString("Could not re-send %1: %2").arg(QString::fromStdString(lt.name), e.what()));
    }
  }
  (void)sent;
}

// After a seek; a newer seek cancels it. Jumping back makes RViz reset (it forgets the map
// and TF): send everything, then once more as a safety net in case the reset came later.
// Jumping forward: once, and only what changed.
void BagNavigatorPanel::scheduleRepublish(int64_t up_to_ns, bool force)
{
  const uint64_t gen = ++seek_gen_;
  const std::vector<int> delays = force ? std::vector<int>{300, 1200} : std::vector<int>{300};
  for (int delay_ms : delays) {
    QTimer::singleShot(
      delay_ms, this, [this, gen, up_to_ns, force]() {
        if (gen == seek_gen_) {
          republishLatched(up_to_ns, force);
        }
      });
  }
}

void BagNavigatorPanel::onResendLatched()
{
  if (start_ns_ == 0) {
    setStatus("Load a bag first.");
    return;
  }
  const double off = currentOffset();
  const int64_t target = std::isfinite(off) ?
    start_ns_ + static_cast<int64_t>(off * kNs) :
    start_ns_ + static_cast<int64_t>(duration_s_ * kNs);
  republishLatched(target, true);
  setStatus("Latched topics re-sent.");
}

// ================================================================ playback
double BagNavigatorPanel::currentOffset() const
{
  const int64_t c = clock_->load();
  if (c < 0 || start_ns_ == 0) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  return static_cast<double>(c - start_ns_) / kNs;
}

bool BagNavigatorPanel::sendSeek(int64_t stamp_ns)
{
  auto req = std::make_shared<rosbag2_interfaces::srv::Seek::Request>();
  req->time.sec = static_cast<int32_t>(stamp_ns / kNs);
  req->time.nanosec = static_cast<uint32_t>(stamp_ns % kNs);
  if (!callAsync(seek_client_, req)) {
    setStatus("Seek failed: no player found. Start the player first.");
    return false;
  }
  return true;
}

void BagNavigatorPanel::seekOffset(double offset_s)
{
  if (start_ns_ == 0) {
    setStatus("Load a bag first.");
    return;
  }
  pending_seek_s_ = std::clamp(offset_s, 0.0, duration_s_);
  const QSignalBlocker block(slider_);  // show the target now, the seek follows shortly
  slider_->setValue(static_cast<int>(*pending_seek_s_ * 1000.0));
  setTimeLabel(*pending_seek_s_);
  // (Re)starts: a further request before it fires replaces this one. Waits for the clicking
  // to stop (kSeekSettleMs) and for kSeekMinGapMs since the last seek sent.
  int delay = kSeekSettleMs;
  if (last_seek_sent_.isValid()) {
    delay = static_cast<int>(std::max<qint64>(delay, kSeekMinGapMs - last_seek_sent_.elapsed()));
  }
  seek_timer_->start(delay);
}

void BagNavigatorPanel::flushSeek()
{
  for (auto & w : watches_) {  // a jump is not a gap: start the rate window again
    if (w.data) {
      std::lock_guard<std::mutex> lock(w.data->mutex);
      w.data->arrivals_ns.clear();
    }
  }
  if (!pending_seek_s_ || start_ns_ == 0) {
    pending_seek_s_.reset();
    step_after_seek_ = false;
    return;
  }
  if (jump_back_busy_) {
    seek_timer_->start(kSeekSettleMs);  // the jump back before this one is still settling
    return;
  }
  const int64_t target = start_ns_ + static_cast<int64_t>(*pending_seek_s_ * kNs);
  pending_seek_s_.reset();
  const bool step = step_after_seek_;
  step_after_seek_ = false;
  const int64_t now = clock_->load();
  const bool back = now >= 0 && target < now;
  if (!back) {
    finishSeek(target, step, false, false);
    return;
  }
  // Back in time: RViz resets, clearing every display's TF queue. In Humble that clear can
  // deadlock with RViz's TF thread taking in /tf at the same moment (tf2_ros::MessageFilter
  // locks in the opposite order), which freezes RViz for good. So jump back only with the
  // player paused, and play on once the displays are rebuilt.
  const bool was_playing = paused_.load() == 0;
  jump_back_busy_ = true;
  ++revive_gen_;  // the tick's own rebuild is not needed for this jump
  const bool asked = ensurePaused();
  QTimer::singleShot(
    asked ? 250 : 0, this, [this, target, step, was_playing]() {
      finishSeek(target, step, true, was_playing);
    });
}

void BagNavigatorPanel::finishSeek(int64_t target, bool step, bool back, bool was_playing)
{
  if (!sendSeek(target)) {
    jump_back_busy_ = false;
    return;
  }
  {
    last_seek_sent_.start();
    const QString mark =
      "=== jumped to " + fmtAt(static_cast<double>(target - start_ns_) / kNs) + " ===";
    for (size_t i = 0; i < watches_.size(); ++i) {
      auto & w = watches_[i];
      if (!w.history) {
        continue;
      }
      if (w.data) {
        std::lock_guard<std::mutex> lock(w.data->mutex);
        w.data->backlog.clear();  // from before the jump
      }
      w.history_msgs.push_back(mark);
      if (watchViewShown(w)) {
        appendWatchDetail(w, {mark});
      }
    }
    syncWatchesTo(target);
    if (!back) {
      scheduleRepublish(target, false);
      return;
    }
    // RViz resets when /clock jumps; give it that moment, with nothing else arriving.
    ++revive_gen_;
    const uint64_t gen = revive_gen_;
    QTimer::singleShot(
      500, this, [this, gen, target, was_playing, step]() {
        if (gen == revive_gen_) {
          rebuildAfterJumpBack(target, was_playing, step);
        } else {
          jump_back_busy_ = false;
        }
      });
  }
}

// With the player paused (no /tf coming in): rebuild the displays, re-send the latched
// topics, then play on (or play the one step of a step back).
void BagNavigatorPanel::rebuildAfterJumpBack(int64_t at, bool was_playing, bool step)
{
  reviveDisplays();
  republishLatched(at, true);
  QTimer::singleShot(
    300, this, [this, was_playing, step]() {
      jump_back_busy_ = false;
      if (step) {
        burstFor(step_back_spin_->value(), "Stepped back");
      } else if (was_playing) {
        ++*paused_epoch_;
        if (callAsync(resume_client_, std::make_shared<rosbag2_interfaces::srv::Resume::Request>())) {
          paused_.store(0);
        }
      }
    });
}

double BagNavigatorPanel::seekBase() const
{
  return pending_seek_s_ ? *pending_seek_s_ : currentOffset();
}

void BagNavigatorPanel::onTogglePause()
{
  if (!toggle_client_ || !toggle_client_->service_is_ready()) {
    setStatus("No player found. Start the player first.");
    return;
  }
  ++*paused_epoch_;  // earlier IsPaused replies are out of date now
  const int p = paused_.load();
  if (p >= 0) {
    paused_.store(1 - p);  // show it at once; the check below confirms it
  }
  auto alive = alive_;
  toggle_client_->async_send_request(
    std::make_shared<rosbag2_interfaces::srv::TogglePaused::Request>(),
    [this, alive](rclcpp::Client<rosbag2_interfaces::srv::TogglePaused>::SharedFuture) {
      QMetaObject::invokeMethod(
        qApp, [this, alive]() {
          if (alive->load()) {
            queryPaused();  // the real state, right after the player acted
          }
        }, Qt::QueuedConnection);
    });
}

void BagNavigatorPanel::queryPaused()
{
  if (!paused_client_ || !paused_client_->service_is_ready()) {
    return;
  }
  auto alive = alive_;
  auto epoch = paused_epoch_;
  const uint64_t sent = epoch->load();
  paused_client_->async_send_request(
    std::make_shared<rosbag2_interfaces::srv::IsPaused::Request>(),
    [this, alive, epoch, sent](rclcpp::Client<rosbag2_interfaces::srv::IsPaused>::SharedFuture f) {
      if (!alive->load() || epoch->load() != sent) {
        return;  // the user toggled since this was asked
      }
      try {
        paused_.store(f.get()->paused ? 1 : 0);
      } catch (const std::exception &) {
        paused_.store(-1);
      }
    });
}

// rosbag2 steps only while paused. Returns true if a pause was just requested.
bool BagNavigatorPanel::ensurePaused()
{
  if (paused_.load() == 1) {
    return false;
  }
  ++*paused_epoch_;
  if (callAsync(pause_client_, std::make_shared<rosbag2_interfaces::srv::Pause::Request>())) {
    paused_.store(1);  // the once-a-second IsPaused check confirms it
  } else {
    callAsync(toggle_client_, std::make_shared<rosbag2_interfaces::srv::TogglePaused::Request>());
    paused_.store(1);
  }
  return true;
}

// Plays `seconds` of the bag while paused, in one go: the bag's average message rate times
// `seconds` messages, all topics. (One message alone is usually a /tf or similar, so the
// displays would not visibly move.)
void BagNavigatorPanel::burstFor(double seconds, const QString & what)
{
  const uint64_t n = msg_rate_ > 0.0 ?
    std::max<uint64_t>(1, static_cast<uint64_t>(std::llround(msg_rate_ * seconds))) : 1;
  if (!burst_client_ || !burst_client_->service_is_ready()) {
    // Player without the Burst service: one message.
    if (!callAsync(next_client_, std::make_shared<rosbag2_interfaces::srv::PlayNext::Request>())) {
      setStatus("No player found. Start the player first.");
    } else {
      setStatus(what + " by one message.");
    }
    return;
  }
  auto req = std::make_shared<rosbag2_interfaces::srv::Burst::Request>();
  req->num_messages = n;
  auto alive = alive_;
  burst_client_->async_send_request(
    req, [this, alive, seconds, what](
      rclcpp::Client<rosbag2_interfaces::srv::Burst>::SharedFuture future) {
      const uint64_t done = future.get()->actually_burst;
      QMetaObject::invokeMethod(
        qApp, [this, alive, seconds, what, done]() {
          if (!alive->load()) {
            return;
          }
          if (done == 0) {
            setStatus(what + ": nothing played. At the end of the bag, or the player is not paused.");
          } else {
            setStatus(
              QString("%1 %2 s (%3 messages). Paused.").arg(what)
              .arg(seconds, 0, 'f', 2).arg(done));
          }
        }, Qt::QueuedConnection);
    });
}

void BagNavigatorPanel::onStep()
{
  if (!playerReady()) {
    setStatus("No player found. Start the player first.");
    return;
  }
  const double step = step_back_spin_->value();
  if (ensurePaused()) {
    // Give the pause a moment to land before asking for the burst.
    QTimer::singleShot(150, this, [this, step]() {burstFor(step, "Paused, then stepped forward");});
  } else {
    burstFor(step, "Stepped forward");
  }
}

void BagNavigatorPanel::onStepBack()
{
  const double cur = seekBase();
  if (!std::isfinite(cur)) {
    setStatus("No bag time yet. Start the player first.");
    return;
  }
  if (!playerReady()) {
    setStatus("No player found. Start the player first.");
    return;
  }
  ensurePaused();
  // Seek two steps back, then play one step: lands one step back with the displays updated.
  const double step = step_back_spin_->value();
  seekOffset(cur - 2.0 * step);
  step_after_seek_ = true;  // flushSeek plays that one step
}

void BagNavigatorPanel::onRateChanged()
{
  auto req = std::make_shared<rosbag2_interfaces::srv::SetRate::Request>();
  req->rate = rate_spin_->value();
  if (!callAsync(rate_client_, req)) {
    setStatus("No player found. Start the player first.");
  }
}

void BagNavigatorPanel::onGoTo()
{
  QString text = goto_edit_->text().trimmed();
  // Wall clock shown: "14:32" is a clock time; "+8:30" or plain seconds are from the start.
  if (clockShown() && text.contains(':') && !text.startsWith('+')) {
    QString err;
    const auto ns = parseClock(
      text, start_ns_, start_ns_ + static_cast<int64_t>(duration_s_ * kNs), &err);
    if (!ns) {
      setStatus("Go to: " + err + ". Use +8:30 for 8:30 from the start.");
      return;
    }
    seekOffset(static_cast<double>(*ns - start_ns_) / kNs);
    return;
  }
  if (text.startsWith('+')) {
    text.remove(0, 1);
  }
  double t = 0.0;
  if (!parseTime(text, t)) {
    setStatus(
      clockShown() ? "Go to: use a clock time (14:32:05), or +mm:ss / seconds from the start." :
      "Go to: use mm:ss (e.g. 8:30) or seconds.");
    return;
  }
  seekOffset(t);
}

// ================================================================ time display
bool BagNavigatorPanel::clockShown() const
{
  return timeDisplay().clock && isEpochNs(start_ns_);
}

QString BagNavigatorPanel::fmtAt(double offset_s, bool full) const
{
  if (!clockShown() || !std::isfinite(offset_s)) {
    return fmtTime(offset_s);
  }
  return fmtClock(start_ns_ + static_cast<int64_t>(offset_s * kNs), full);
}

void BagNavigatorPanel::setTimeLabel(double offset_s)
{
  const QString offset = fmtTime(offset_s) + " / " + fmtTime(duration_s_);
  if (!clockShown()) {
    time_label_->setText(std::isfinite(offset_s) ? offset : "--:-- / " + fmtTime(duration_s_));
    time_label_->setToolTip({});
    return;
  }
  const double at = std::isfinite(offset_s) ? offset_s : 0.0;
  const int64_t ns = start_ns_ + static_cast<int64_t>(at * kNs);
  time_label_->setText(
    (std::isfinite(offset_s) ? fmtClock(ns, false) + " " + zoneAbbrev(ns) :
    QString("--:--:--")) + "\n" + (std::isfinite(offset_s) ? offset :
    "--:-- / " + fmtTime(duration_s_)));
  time_label_->setToolTip(
    std::isfinite(offset_s) ? fmtClock(ns, true) + "\n" + offset + " from the bag start" :
    "Bag runs from " + fmtClock(start_ns_, true) + "\nto " +
    fmtClock(start_ns_ + static_cast<int64_t>(duration_s_ * kNs), true));
}

QString BagNavigatorPanel::timelineTip(int ms) const
{
  const double off = ms / 1000.0;
  QString tip = fmtTime(off) + " from the start";
  if (isEpochNs(start_ns_)) {  // the clock time is useful even while mm:ss is chosen
    tip += "\n" + fmtClock(start_ns_ + static_cast<int64_t>(off * kNs), true);
  }
  return tip;
}

void BagNavigatorPanel::showTimeModeMenu()
{
  QMenu menu(this);
  const TimeDisplay cur = timeDisplay();
  auto add = [&](const QString & text, bool clock, const QByteArray & zone) {
      QAction * a = menu.addAction(text);
      a->setCheckable(true);
      a->setChecked(cur.clock == clock && (!clock || cur.zone_id == zone));
      connect(a, &QAction::triggered, this, [this, clock, zone, cur]() {
          // mm:ss keeps the zone, for the times marked in messages
          setTimeDisplayAll(clock, clock ? zone : cur.zone_id);
          noteTimeDisplay();
        });
    };
  add("Bag time: mm:ss from the start", false, {});
  menu.addSection("Wall clock (when the message was recorded)");
  QList<QByteArray> zones = {"Asia/Kolkata", "UTC", QByteArray()};
  if (!cur.zone_id.isEmpty() && !zones.contains(cur.zone_id)) {
    zones.insert(2, cur.zone_id);
  }
  for (const QByteArray & z : zones) {
    add(zoneLabel(z), true, z);
  }
  QAction * other = menu.addAction("Other time zone…");
  connect(other, &QAction::triggered, this, [this]() {
      QStringList ids;
      for (const QByteArray & id : QTimeZone::availableTimeZoneIds()) {
        ids << QString::fromUtf8(id);
      }
      bool ok = false;
      const QString id = QInputDialog::getItem(
        this, "Time zone", "Show times in (type to search, e.g. Europe/Berlin):", ids,
        std::max(0, static_cast<int>(ids.indexOf(QString::fromUtf8(timeDisplay().zone_id)))),
        true, &ok);
      if (!ok || id.isEmpty()) {
        return;
      }
      if (!QTimeZone::isTimeZoneIdAvailable(id.toUtf8())) {
        setStatus("Unknown time zone: " + id + ".");
        return;
      }
      setTimeDisplayAll(true, id.toUtf8());
      noteTimeDisplay();
    });
  menu.exec(time_mode_btn_->mapToGlobal(QPoint(0, time_mode_btn_->height())));
}

void BagNavigatorPanel::setTimeDisplayAll(bool clock, const QByteArray & zone_id)
{
  setTimeDisplay({clock, zone_id});
  for (BagNavigatorPanel * p : instances()) {
    p->onTimeDisplayChanged();
  }
  // Message views (also popped-out ones) mark stamps in the chosen zone.
  for (QWidget * w : QApplication::allWidgets()) {
    if (auto * v = qobject_cast<MessageView *>(w)) {
      v->refresh();
    }
  }
}

void BagNavigatorPanel::noteTimeDisplay()
{
  const TimeDisplay & d = timeDisplay();
  if (!d.clock) {
    setStatus("Times shown as mm:ss from the bag start.");
  } else if (start_ns_ != 0 && !isEpochNs(start_ns_)) {
    setStatus(
      "This bag's times are not real dates (recorded with sim time?), so it stays in mm:ss.");
  } else {
    setStatus("Times shown as wall clock in " + zoneLabel(d.zone_id) + ".");
  }
}

void BagNavigatorPanel::onTimeDisplayChanged()
{
  if (!time_mode_btn_) {
    return;
  }
  updateTimeControls();
  if (!hits_.empty()) {
    refillResults();
  }
  if (folder_tree_) {
    for (int t = 0; t < folder_tree_->topLevelItemCount(); ++t) {
      QTreeWidgetItem * top = folder_tree_->topLevelItem(t);
      for (int c = 0; c < top->childCount(); ++c) {
        QTreeWidgetItem * item = top->child(c);
        const auto i = item->data(1, Qt::UserRole).toULongLong();
        if (i < folder_hits_.size()) {
          item->setText(
            0, folderHitTime(folder_hits_[i].hit.offset_s, folder_hits_[i].bag_start, false));
        }
      }
    }
  }
}

void BagNavigatorPanel::updateTimeControls()
{
  const TimeDisplay & d = timeDisplay();
  time_mode_btn_->setText(
    d.clock ? zoneAbbrev(isEpochNs(start_ns_) ? start_ns_ :
    QDateTime::currentMSecsSinceEpoch() * 1000000) : QString("mm:ss"));
  goto_edit_->setToolTip(
    d.clock ?
    "Go to a time: type it and press Enter.\n"
    "  14:32  or  14:32:05.5  or  2026-12-09 14:32:05   wall clock in " + zoneLabel(d.zone_id) +
    "\n  +8:30  or  510   from the bag start" :
    "Go to a bag time: type it and press Enter, e.g. 8:30 or 510");
  goto_edit_->setPlaceholderText(d.clock ? "go to hh:mm" : "go to");
  if (start_ns_ == 0) {
    time_label_->setText("--:-- / --:--");
    time_label_->setToolTip({});
  } else {
    setTimeLabel(pending_seek_s_ ? *pending_seek_s_ : currentOffset());
  }
}

void BagNavigatorPanel::onSliderReleased()
{
  seekOffset(slider_->value() / 1000.0);
}

void BagNavigatorPanel::onSliderMoved(int value)
{
  setTimeLabel(value / 1000.0);
}

void BagNavigatorPanel::onTick()
{
  BAGNAV_PROFILE("panel.onTick");
  ++tick_count_;
  refreshActivity();
  // RViz got SIGINT (Ctrl+C in its terminal): rclcpp shut its ROS context down, but the
  // window lives on. Nothing is received any more (no /clock, no map, no service replies),
  // which otherwise looks like a stuck player. Only restarting RViz recovers.
  if (node_ && !ros_dead_ &&
    !node_->get_node_base_interface()->get_context()->is_valid())
  {
    ros_dead_ = true;
    const QString msg =
      "RViz's ROS connection was shut down (it received Ctrl+C / SIGINT). Displays, /clock "
      "and the player controls no longer receive anything. Restart RViz.";
    setStatus("⚠ " + msg);
    player_label_->setText("⚠ RViz's ROS side is shut down: restart RViz");
    player_label_->setToolTip(msg);
    RCLCPP_ERROR(rclcpp::get_logger("rviz_bag_navigator"), "%s", msg.toStdString().c_str());
  }
  if (ros_dead_) {
    playback_box_->setEnabled(false);
    return;
  }
  if (tick_count_ % 50 == 0) {  // a new decompressed copy may have appeared meanwhile
    refreshCacheInfo();
    rememberPosition();  // every 5 s: where to continue when switching back to this bag
  }
  if (folder_task_ && folder_index_ && folder_count_) {
    const int n = folder_count_->load();
    const int i = folder_index_->load();
    setTask(
      folder_task_, n < 0 ? QString("Folder search: looking for bags ...") :
      QString("Folder search: bag %1 of %2").arg(std::min(i + 1, n)).arg(n),
      n > 0 ? i * 100 / n : -1);
  }
  if (pose_task_ && pose_done_ && pose_total_ > 0) {
    const uint64_t d = pose_done_->load();
    setTask(
      pose_task_, QString("Map: reading where the robot was (%1 of %2 messages)")
      .arg(d).arg(pose_total_), static_cast<int>(std::min<uint64_t>(100, d * 100 / pose_total_)));
  }
  {
    // RViz clears every display when time jumps back (seek back, loop): send the markers again.
    const int64_t c = clock_->load();
    if (map_shown_ && c >= 0 && map_last_clock_ >= 0 && c < map_last_clock_ - kNs / 2) {
      for (int ms : {300, 1200}) {
        QTimer::singleShot(ms, this, [this]() {publishMapMarkers();});
      }
    }
    map_last_clock_ = c;
    // RViz resets on every jump back (seek back, step back, loop), and in Humble its
    // displays that wait for TF (scans, map, markers) often stay stuck after it while TF
    // itself keeps moving. Switching a display off and on rebuilds it as in a fresh RViz.
    // Once the jumping stops: wait for the player to settle on the new time first.
    // (A jump back made here is handled in flushSeek. This is for the others: the bag
    // looping, or a seek from elsewhere. Pause first, as there: see flushSeek.)
    if (c >= 0 && revive_last_clock_ >= 0 && c < revive_last_clock_ - kNs / 1000 &&
      !jump_back_busy_)
    {
      const bool was_playing = paused_.load() == 0;
      jump_back_busy_ = true;
      const bool asked = playerReady() && ensurePaused();
      const uint64_t gen = ++revive_gen_;
      QTimer::singleShot(asked ? 300 : 0, this, [this, gen, was_playing, asked]() {
        if (gen != revive_gen_) {
          jump_back_busy_ = false;
          return;
        }
        const int64_t now = clock_->load();
        rebuildAfterJumpBack(now >= 0 ? now : start_ns_, was_playing && asked, false);
      });
    }
    revive_last_clock_ = c;
  }
  if (tick_count_ % 10 == 0) {  // once per second: find the player, ask if paused
    discoverPlayer();
    queryPaused();
  }
  if (tick_count_ % 2 == 0) {
    updateWatchTable();
  }

  const bool ready = playerReady();
  playback_box_->setEnabled(ready);
  const bool own = player_ && player_->state() != QProcess::NotRunning;
  if (!own) {
    playing_bag_.clear();
  }
  // Switched to a bag: once its player runs, continue where that bag was left.
  if (pending_resume_s_ && ready && own && std::isfinite(currentOffset())) {
    double t = std::clamp(*pending_resume_s_, 0.0, duration_s_);
    pending_resume_s_.reset();
    if (t > duration_s_ - 2.0) {
      t = 0.0;  // left at the very end: start over
    }
    if (t > 0.5) {
      seekOffset(t);
      setStatus("Continuing " + QDir(bag_path_).dirName() + " at " + fmtTime(t) + ".");
    }
  }
  // Start only when the panel's player is not running (or being prepared); Stop when
  // anything plays.
  start_btn_->setEnabled(!own && !prep_task_);
  start_btn_->setText(prep_task_ ? "Starting…" : "Start");
  stop_btn_->setEnabled(own || ready);
  // Which bag a player started elsewhere plays: from its command line, once a second.
  if (ready && !own && tick_count_ % 10 == 0) {
    const auto players = findLocalPlayers(-1);
    foreign_bag_ = players.empty() ? QString() : players.front().bag;
  }
  if (ready) {
    const int p = paused_.load();
    const QString bag = own ? playing_bag_ : foreign_bag_;
    const QString state = p == 1 ? "paused" : p == 0 ? "playing" : "running";
    QString text = bag.isEmpty() ?
      QString("Player %1 (%2)").arg(state, player_base_) :
      QString("%1: %2").arg(state.left(1).toUpper() + state.mid(1), QDir(bag).dirName());
    if (!own) {
      text += "  (started outside this panel)";
    }
    const bool other_bag = !bag.isEmpty() && !bag_path_.isEmpty() &&
      userBagPath(bag) != userBagPath(bag_path_);
    if (other_bag) {
      text += "  ⚠ not the loaded bag";
    }
    player_label_->setText(text);
    player_label_->setToolTip(
      (bag.isEmpty() ? QString("Bag: unknown") : "Bag: " + bag) + "\nPlayer node: " +
      player_base_ +
      (other_bag ? "\n\nSearch, Watch and the timeline use the loaded bag (" + bag_path_ +
      "), not this one. Load the playing bag, or stop this player and start the loaded one." :
      QString()));
    iconize(
      play_btn_, p == 0 ? "media-playback-pause" : "media-playback-start",
      p == 0 ? QStyle::SP_MediaPause : QStyle::SP_MediaPlay, p == 0 ? "Pause" : "Play");
  } else if (own) {
    // Our process runs, but its control services are not visible (yet). Normal for a
    // moment after start; if it lasts, RViz and the player cannot discover each other.
    ++unreachable_ticks_;
    const QString bag = QDir(playing_bag_.isEmpty() ? bag_path_ : playing_bag_).dirName();
    if (unreachable_ticks_ < 100) {  // 10 s
      player_label_->setText("Starting: " + bag + "  (waiting for the player's services)");
      player_label_->setToolTip({});
    } else {
      player_label_->setText("⚠ Running, but RViz cannot reach it: " + bag);
      player_label_->setToolTip(
        "ros2 bag play is running (pid " + QString::number(player_->processId()) +
        "), but its control services (e.g. <node>/seek) are not visible from RViz, so the "
        "playback controls stay off.\n\n"
        "Usual cause: the network changed after RViz started (Wi-Fi, VPN such as Tailscale, "
        "IP change). DDS picks its interfaces at start, so the old RViz and the new player "
        "no longer discover each other.\n\n"
        "Fix: restart RViz. To avoid it for local playback, start RViz with "
        "ROS_LOCALHOST_ONLY=1.\n"
        "Also check ROS_DOMAIN_ID / RMW_IMPLEMENTATION match, and the Player node box.");
      if (unreachable_ticks_ == 100) {
        setStatus(
          "The player runs, but RViz cannot see its services. If the network changed since "
          "RViz started (Wi-Fi/VPN), restart RViz. Hover the player line for details.");
      }
    }
  } else {
    player_label_->setText(prep_task_ ? "Player: preparing the bag ..." : "Player: not running");
    player_label_->setToolTip({});
  }
  if (ready || !own) {
    unreachable_ticks_ = 0;
  }

  if (slider_->isSliderDown() || pending_seek_s_) {
    return;  // keep showing where the user is going
  }
  const double off = currentOffset();
  if (!ready || !std::isfinite(off)) {
    setTimeLabel(std::numeric_limits<double>::quiet_NaN());
    return;
  }
  const QSignalBlocker block(slider_);
  slider_->setValue(static_cast<int>(std::clamp(off, 0.0, duration_s_) * 1000.0));
  setTimeLabel(off);
}

// ================================================================ search: rules table
void BagNavigatorPanel::onAddRule()
{
  SearchRule r;
  r.color = ruleColor(static_cast<int>(rule_rows_.size()));
  if (!rule_rows_.empty()) {
    // new rules default to the topic of the last one
    r.topic = rule_rows_.back().topic->currentText().toStdString();
  }
  addRuleRow(r);
  rule_rows_.back().pattern->setFocus();
  QTimer::singleShot(0, this, [this]() {
      if (!rule_rows_.empty()) {
        rules_scroll_->ensureWidgetVisible(rule_rows_.back().card);
      }
    });
}

void BagNavigatorPanel::addRuleRow(const SearchRule & rule)
{
  static WheelGuard * wheel_guard = nullptr;
  if (!wheel_guard) {
    wheel_guard = new WheelGuard(qApp);
  }
  RuleWidgets w;

  // part 1: [on] [colour] [topic]
  auto * line1 = new QWidget;
  auto * l1 = new QHBoxLayout(line1);
  l1->setContentsMargins(0, 0, 0, 0);
  l1->setSpacing(3);
  w.on = new QCheckBox;
  w.on->setChecked(rule.enabled);
  w.on->setToolTip("On / off (off hides its hits)");
  connect(w.on, &QCheckBox::toggled, this, [this]() {onRulesChanged();});
  l1->addWidget(w.on);

  w.color = new QPushButton;
  w.color->setFixedSize(14, 14);
  w.color->setToolTip("Colour (click to change)");
  setButtonColor(
    w.color, rule.color.isValid() ? rule.color : ruleColor(static_cast<int>(rule_rows_.size())));
  QPushButton * color_btn = w.color;
  connect(
    color_btn, &QPushButton::clicked, this, [this, color_btn]() {
      const QColor c = QColorDialog::getColor(
        color_btn->property("color").value<QColor>(), this, "Rule colour");
      if (c.isValid()) {
        setButtonColor(color_btn, c);
        onRulesChanged();
      }
    });
  l1->addWidget(w.color);

  w.topic = new QComboBox;
  w.topic->setEditable(true);
  w.topic->setInsertPolicy(QComboBox::NoInsert);
  w.topic->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
  w.topic->setMinimumContentsLength(8);
  w.topic->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  w.topic->setFocusPolicy(Qt::StrongFocus);
  w.topic->installEventFilter(wheel_guard);
  w.topic->lineEdit()->setPlaceholderText("topic");
  w.topic->addItem(kAllTopics);
  w.topic->setItemData(0, "Search every topic of the bag (slower on big bags)", Qt::ToolTipRole);
  for (const auto & [name, type] : topic_types_) {
    w.topic->addItem(QString::fromStdString(name));
  }
  // type any part of the name: "diag" finds /localization/diagnostics
  auto * completer = new QCompleter(w.topic->model(), w.topic);
  completer->setCaseSensitivity(Qt::CaseInsensitive);
  completer->setFilterMode(Qt::MatchContains);
  completer->setCompletionMode(QCompleter::PopupCompletion);
  w.topic->setCompleter(completer);
  w.topic->setCurrentText(
    rule.topic == "*" ? QString(kAllTopics) : QString::fromStdString(rule.topic));
  w.topic->setToolTip(w.topic->currentText());
  w.topic->lineEdit()->setCursorPosition(0);
  QComboBox * topic = w.topic;
  connect(
    topic, &QComboBox::currentTextChanged, this, [this, topic](const QString & t) {
      topic->setToolTip(t);
      onRulesChanged();
    });
  l1->addWidget(w.topic, 1);

  // part 2: [find] [.*] [Δ] count [✕]
  auto * line2 = new QWidget;
  auto * l2 = new QHBoxLayout(line2);
  l2->setContentsMargins(0, 0, 0, 0);
  l2->setSpacing(2);
  w.pattern = new QLineEdit(rule.pattern);
  w.pattern->setPlaceholderText("find (empty = all)");
  w.pattern->setClearButtonEnabled(true);
  w.pattern->setToolTip(
    "Text to find. Enter runs the search.\n"
    "  lost             contains \"lost\"\n"
    "  lost; zone_2     contains both (;  = AND)\n"
    "  lost; !recovered contains lost, not recovered\n"
    "For OR, add another rule. With .* on, terms are regular expressions.");
  connect(w.pattern, &QLineEdit::editingFinished, this, [this]() {onRulesChanged();});
  connect(w.pattern, &QLineEdit::returnPressed, this, [this]() {onSearch();});
  l2->addWidget(w.pattern, 1);

  // options as badges inside the box: [find ............ .* Δ]
  w.changes = addBadge(
    w.pattern, "Δ", "Only changes: skip a message identical to the previous one "
    "(stamps ignored)", rule.only_changes);
  w.regex = addBadge(w.pattern, ".*", "Regular expression", rule.regex);
  w.map = addBadge(
    w.pattern, "◎", "Map: plot this rule's hits on the map, where the robot was at each one.\n"
    "Hits close together are grouped into one marker (bigger = more hits).\n"
    "Needs /tf (map → robot) or a pose topic such as /amcl_pose in the bag.", rule.plot);
  connect(w.map, &QAction::toggled, this, [this]() {onRulesChanged();});
  connect(w.regex, &QAction::toggled, this, [this]() {onRulesChanged();});
  connect(w.changes, &QAction::toggled, this, [this]() {onRulesChanged();});
  w.count = new QLabel;
  w.count->setStyleSheet("color: gray;");
  w.count->setMinimumWidth(QFontMetrics(w.count->font()).horizontalAdvance("9999"));
  w.count->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
  w.count->setToolTip("Hits in the last search");
  l2->addWidget(w.count);
  auto * del = new QToolButton;
  del->setText("✕");
  del->setStyleSheet("QToolButton { color: gray; }");
  del->setAutoRaise(true);
  del->setToolTip("Remove rule");
  l2->addWidget(del);

  auto * row = new RuleRow(line1, line2, del);
  w.card = row;
  connect(del, &QToolButton::clicked, this, [this, row]() {removeRule(row);});

  // before the trailing stretch
  rules_layout_->insertWidget(rules_layout_->count() - 1, row);
  rule_rows_.push_back(w);
}

int BagNavigatorPanel::ruleIndexOf(QWidget * card) const
{
  for (size_t i = 0; i < rule_rows_.size(); ++i) {
    if (rule_rows_[i].card == card) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

void BagNavigatorPanel::removeRule(QWidget * card)
{
  const int i = ruleIndexOf(card);
  if (i < 0) {
    return;
  }
  if (searching_) {
    stopSearch();  // its hits would refer to the old rule numbers
  }
  rule_rows_.erase(rule_rows_.begin() + i);
  card->hide();
  card->deleteLater();
  // hit indices refer to rule rows: drop this rule's hits, renumber the later ones
  std::vector<SearchHit> kept;
  kept.reserve(hits_.size());
  for (auto & h : hits_) {
    if (h.rule == i) {
      continue;
    }
    if (h.rule > i) {
      --h.rule;
    }
    kept.push_back(std::move(h));
  }
  hits_ = std::move(kept);
  map_selected_.reset();
  map_picked_.clear();
  {
    const QSignalBlocker block(results_tree_);
    results_tree_->clear();  // hit numbers changed: nothing to keep
  }
  onRulesChanged();
  setStatus("Rule removed.");
}

void BagNavigatorPanel::clearRules()
{
  for (auto & r : rule_rows_) {
    r.card->hide();
    r.card->deleteLater();
  }
  rule_rows_.clear();
}

std::vector<SearchRule> BagNavigatorPanel::currentRules() const
{
  std::vector<SearchRule> rules;
  for (const auto & w : rule_rows_) {
    SearchRule rule;
    rule.enabled = w.on->isChecked();
    rule.regex = w.regex->isChecked();
    rule.only_changes = w.changes->isChecked();
    rule.plot = w.map->isChecked();
    rule.color = w.color->property("color").value<QColor>();
    rule.topic = w.topic->currentText().trimmed() == kAllTopics ? std::string("*") :
      w.topic->currentText().trimmed().toStdString();
    rule.pattern = w.pattern->text();
    rules.push_back(rule);
  }
  return rules;
}

void BagNavigatorPanel::onRulesChanged()
{
  // Matchers used to highlight watched topics.
  watch_matchers_.clear();
  for (const auto & r : currentRules()) {
    if (!r.enabled || r.topic.empty()) {
      continue;
    }
    RuleMatcher m(r, case_check_->isChecked());
    if (m.valid()) {
      watch_matchers_.emplace_back(r, m);
    }
  }
  // Colours / On boxes changed: redraw results and timeline lanes.
  refillResults();
}

// ================================================================ search: run
// Reads one bag and returns the messages the rules match, at most `max_hits`. `done` counts
// the messages read. Types that cannot be decoded go to `bad_types`. Throws on read errors.
static std::vector<SearchHit> searchBagFile(
  const std::string & uri, const std::string & storage, int64_t start,
  const std::vector<std::string> & topics, const std::map<std::string, std::string> & types,
  const std::vector<SearchRule> & rules,
  const std::vector<std::pair<int, RuleMatcher>> & matchers,
  const std::atomic<bool> & cancel, std::atomic<uint64_t> * done, size_t max_hits,
  std::set<std::string> * bad_types)
{
  std::vector<SearchHit> hits;
  std::map<std::string, std::unique_ptr<MessageFormatter>> fmts;
  std::map<std::string, std::string> previous;  // last content per topic (no stamps)
  auto reader = openReader(uri, storage);
  rosbag2_storage::StorageFilter filter;
  filter.topics = topics;
  reader->set_filter(filter);
  while (reader->has_next() && !cancel.load() && hits.size() < max_hits) {
    auto m = reader->read_next();
    if (done) {
      ++*done;
    }
    const std::string & topic = m->topic_name;
    const auto type = types.find(topic);
    if (type == types.end()) {
      continue;
    }
    auto & fmt = fmts[topic];
    if (!fmt) {
      try {
        fmt = std::make_unique<MessageFormatter>(type->second);
      } catch (const std::exception &) {
        bad_types->insert(type->second);
        continue;
      }
    }
    rclcpp::SerializedMessage serialized(*m->serialized_data);
    const std::string text = fmt->format(serialized, kSearchArrayItems);
    const std::string key = MessageFormatter::withoutStamps(text);
    const bool changed = previous[topic] != key;
    previous[topic] = key;
    const QString qtext = QString::fromStdString(text);
    const double off = static_cast<double>(messageTime(*m, 0) - start) / kNs;

    for (const auto & [idx, matcher] : matchers) {
      const auto & r = rules[idx];
      if ((r.topic != topic && r.topic != "*") || (r.only_changes && !changed)) {
        continue;
      }
      if (matcher.matches(qtext)) {
        hits.push_back(
          {off, idx, QString::fromStdString(topic), matcher.snippet(qtext),
            qtext.left(kMaxHitText)});
      }
    }
  }
  return hits;
}

void BagNavigatorPanel::onSearch()
{
  if (searching_) {  // the button reads "Stop search" meanwhile
    stopSearch();
    return;
  }
  if (bag_path_.isEmpty()) {
    setStatus("Load a bag first.");
    return;
  }
  const auto rules = currentRules();
  const bool cs = case_check_->isChecked();
  std::vector<std::pair<int, RuleMatcher>> matchers;  // (rule index, matcher)
  std::vector<std::string> topics;
  std::map<std::string, std::string> types;
  QStringList skipped;
  for (size_t i = 0; i < rules.size(); ++i) {
    const auto & r = rules[i];
    if (!r.enabled || r.topic.empty()) {
      continue;
    }
    if (r.topic != "*" && !topic_types_.count(r.topic)) {
      skipped << QString::fromStdString(r.topic);
      continue;
    }
    RuleMatcher m(r, cs);
    if (!m.valid()) {
      setStatus(QString("Rule %1: %2").arg(i + 1).arg(m.error()));
      return;
    }
    matchers.emplace_back(static_cast<int>(i), m);
    for (const auto & [name, type] : topic_types_) {
      if ((r.topic == "*" || name == r.topic) && !types.count(name)) {
        topics.push_back(name);
        types[name] = type;
      }
    }
  }
  if (matchers.empty()) {
    setStatus("No enabled rule with a topic from this bag.");
    return;
  }

  if (search_cancel_) {
    search_cancel_->store(true);  // stop a search still running
  }
  search_cancel_ = std::make_shared<std::atomic<bool>>(false);
  search_done_ = std::make_shared<std::atomic<uint64_t>>(0);
  search_total_ = 0;
  for (const auto & t : topics) {
    search_total_ += topic_counts_.count(t) ? topic_counts_[t] : 0;
  }
  searching_ = true;
  search_btn_->setText("Stop search");
  endTask(search_task_);
  search_task_ = beginTask(
    QString("Searching %1 topic(s) ...").arg(topics.size()), [this]() {stopSearch();}, 0);
  setStatus(QString("Searching %1 topic(s) ...").arg(topics.size()));
  auto done = search_done_;
  const auto t0 = std::chrono::steady_clock::now();

  const std::string uri = bag_path_.toStdString();
  const std::string storage = storage_id_;
  const int64_t start = start_ns_;
  const uint64_t gen = load_gen_;
  auto alive = alive_;
  auto cancel = search_cancel_;
  QString note = skipped.isEmpty() ? QString() :
    " Not in this bag: " + skipped.join(", ") + ".";

  std::thread([this, alive, cancel, gen, uri, storage, start, topics, types, rules, matchers,
    note, done, t0]() mutable {
      std::vector<SearchHit> hits;
      std::set<std::string> bad_types;
      try {
        hits = searchBagFile(
          uri, storage, start, topics, types, rules, matchers, *cancel, done.get(), kMaxHits,
          &bad_types);
      } catch (const std::exception & e) {
        note += QString(" Error: %1").arg(e.what());
      }
      for (const auto & t : bad_types) {
        note += QString(" Cannot decode %1 (source its workspace before RViz).")
          .arg(QString::fromStdString(t));
      }
      if (hits.size() >= kMaxHits) {
        note += QString(" Stopped at %1 hits: narrow the rules.").arg(kMaxHits);
      }
      QMetaObject::invokeMethod(
        qApp, [this, alive, cancel, gen, hits = std::move(hits), note, done, t0]() mutable {
          if (alive->load() && !cancel->load() && gen == load_gen_) {
            const double secs = std::chrono::duration<double>(
              std::chrono::steady_clock::now() - t0).count();
            onSearchDone(std::move(hits), note, done->load(), secs);
          }
        }, Qt::QueuedConnection);
    }).detach();
}

void BagNavigatorPanel::onSearchDone(
  std::vector<SearchHit> hits, QString note, uint64_t scanned, double secs)
{
  searching_ = false;
  search_btn_->setText("Search");
  search_btn_->setEnabled(true);
  endTask(search_task_);
  hits_ = std::move(hits);
  map_selected_.reset();
  map_picked_.clear();
  {
    const QSignalBlocker block(results_tree_);
    results_tree_->clear();  // new hits: start at the top
  }
  refillResults();
  const QString where = QString("%1 message%2 in %3 s").arg(scanned)
    .arg(scanned == 1 ? "" : "s").arg(secs, 0, 'f', 1);
  if (hits_.empty()) {
    setStatus("Nothing found: searched " + where + ". Check the rules (topic, text, Regex)." +
      note);
  } else {
    setStatus(
      QString("Found %1 hit%2 in %3. Double-click a hit or click the coloured strip to jump.%4")
      .arg(hits_.size()).arg(hits_.size() == 1 ? "" : "s").arg(where).arg(note));
  }
}

void BagNavigatorPanel::stopSearch()
{
  if (!searching_) {
    return;
  }
  if (search_cancel_) {
    search_cancel_->store(true);
  }
  searching_ = false;
  search_btn_->setText("Search");
  search_btn_->setEnabled(true);
  endTask(search_task_);
  setStatus(
    QString("Search stopped after %1 of %2 messages. Earlier results are kept.")
    .arg(search_done_ ? search_done_->load() : 0).arg(search_total_));
}

void BagNavigatorPanel::refillResults()
{
  const auto rules = currentRules();
  // Keep the reader's place: the selected hit, and the hit at the top of the list. Turning a
  // rule off or on (or recolouring it) must not throw the list back to the top.
  std::optional<size_t> keep_sel;
  if (!results_tree_->selectedItems().isEmpty()) {
    keep_sel = results_tree_->selectedItems().front()->data(1, Qt::UserRole).toULongLong();
  }
  std::optional<size_t> keep_top;
  double keep_top_s = 0.0;
  if (QTreeWidgetItem * top = results_tree_->itemAt(2, 2)) {
    keep_top = top->data(1, Qt::UserRole).toULongLong();
    keep_top_s = top->data(0, Qt::UserRole).toDouble();
  }
  const QSignalBlocker block_tree(results_tree_);  // no "selection changed" for the rebuild
  results_tree_->clear();
  shown_offsets_.clear();
  std::vector<EventStrip::Lane> lanes(rules.size());
  for (size_t i = 0; i < rules.size(); ++i) {
    lanes[i].color = rules[i].color;
  }

  QList<QTreeWidgetItem *> items;
  for (size_t h = 0; h < hits_.size(); ++h) {
    const auto & hit = hits_[h];
    if (hit.rule < 0 || hit.rule >= static_cast<int>(rules.size()) || !rules[hit.rule].enabled) {
      continue;
    }
    const QColor color = rules[hit.rule].color;
    auto * item = new QTreeWidgetItem({fmtAt(hit.offset_s), hit.topic, hit.snippet});
    item->setToolTip(1, hit.topic);
    item->setToolTip(2, hit.snippet);
    item->setData(0, Qt::UserRole, hit.offset_s);
    item->setData(1, Qt::UserRole, static_cast<qulonglong>(h));
    item->setFlags(item->flags() | Qt::ItemIsUserCheckable);
    item->setCheckState(0, map_picked_.count(h) ? Qt::Checked : Qt::Unchecked);
    item->setToolTip(0, "Tick: show this hit on the map. Untick: remove it.");
    item->setIcon(0, dotIcon(color));
    item->setForeground(1, color);
    items << item;
    shown_offsets_.push_back(hit.offset_s);
    lanes[hit.rule].ms.push_back(static_cast<int>(hit.offset_s * 1000.0));
  }
  results_tree_->addTopLevelItems(items);
  {
    QTreeWidgetItem * top_item = nullptr;
    for (QTreeWidgetItem * it : items) {
      const size_t h = it->data(1, Qt::UserRole).toULongLong();
      if (keep_sel && h == *keep_sel) {
        it->setSelected(true);
        results_tree_->setCurrentItem(it);
      }
      // the same hit, else the first one after where the list was (its rule went off)
      if (keep_top && !top_item &&
        (h == *keep_top || it->data(0, Qt::UserRole).toDouble() >= keep_top_s))
      {
        top_item = it;
      }
    }
    if (top_item) {
      results_tree_->scrollToItem(top_item, QAbstractItemView::PositionAtTop);
    }
  }
  for (size_t r = 0; r < rule_rows_.size() && r < lanes.size(); ++r) {
    const size_t n = lanes[r].ms.size();
    rule_rows_[r].count->setText(hits_.empty() ? QString() : QString::number(n));
  }
  hits_label_->setText(
    items.isEmpty() ? QString() : items.size() == 1 ? QString("1 hit") :
    QString("%1 hits").arg(items.size()));
  results_tree_->resizeColumnToContents(0);
  results_tree_->resizeColumnToContents(1);
  // long topic names would push the match text out of view (full name in the tooltip)
  results_tree_->setColumnWidth(1, std::min(results_tree_->columnWidth(1), 150));
  std::sort(shown_offsets_.begin(), shown_offsets_.end());

  // A lane per rule that has hits; a rule turned off keeps its (empty) lane, so the strip
  // and everything under it do not move.
  std::vector<bool> has_hits(rules.size(), false);
  for (const auto & hit : hits_) {
    if (hit.rule >= 0 && hit.rule < static_cast<int>(rules.size())) {
      has_hits[hit.rule] = true;
    }
  }
  std::vector<EventStrip::Lane> visible;
  for (size_t i = 0; i < lanes.size(); ++i) {
    if (has_hits[i]) {
      visible.push_back(std::move(lanes[i]));
    }
  }
  strip_->setLanes(std::move(visible));
  updateMapMarkers(true);
}

void BagNavigatorPanel::onResultSelected()
{
  const auto sel = results_tree_->selectedItems();
  if (sel.isEmpty()) {
    return;
  }
  const auto h = sel.front()->data(1, Qt::UserRole).toULongLong();
  if (h >= hits_.size()) {
    return;
  }
  const auto & hit = hits_[h];
  QRegularExpression re;
  const auto rules = currentRules();
  if (hit.rule >= 0 && hit.rule < static_cast<int>(rules.size())) {
    re = RuleMatcher(rules[hit.rule], case_check_->isChecked()).highlightPattern();
  }

  result_view_->setTitle(QString("%1  @ %2").arg(hit.topic, fmtAt(hit.offset_s, true)));
  if (!result_view_->isPoppedOut()) {
    result_view_->show();
  }
  result_view_->setHighlight(re, true);
  result_view_->setEntries({{QString(), hit.full}});
  // A ticked hit gets a ring on the map while selected; clicking alone never adds markers.
  const std::optional<size_t> ring =
    map_picked_.count(h) ? std::optional<size_t>(h) : std::nullopt;
  if (ring != map_selected_) {
    map_selected_ = ring;
    updateMapMarkers();
  }
}

// ================================================================ search: map plot
namespace
{
rviz_common::properties::Property * childProp(
  rviz_common::properties::Property * parent, const QString & name)
{
  for (int i = 0; parent && i < parent->numChildren(); ++i) {
    if (parent->childAt(i)->getName() == name) {
      return parent->childAt(i);
    }
  }
  return nullptr;
}

// Enabled displays, groups opened up (a group itself is left as it is).
void enabledDisplays(rviz_common::DisplayGroup * group, std::vector<rviz_common::Display *> & out)
{
  for (int i = 0; group && i < group->numDisplays(); ++i) {
    rviz_common::Display * d = group->getDisplayAt(i);
    if (!d || !d->isEnabled()) {
      continue;
    }
    if (auto * sub = dynamic_cast<rviz_common::DisplayGroup *>(d)) {
      enabledDisplays(sub, out);
    } else {
      out.push_back(d);
    }
  }
}

bool hasMarkerDisplay(rviz_common::DisplayGroup * group)
{
  for (int i = 0; group && i < group->numDisplays(); ++i) {
    rviz_common::Display * d = group->getDisplayAt(i);
    if (auto * sub = dynamic_cast<rviz_common::DisplayGroup *>(d)) {
      if (hasMarkerDisplay(sub)) {
        return true;
      }
    }
    auto * topic = childProp(d, "Topic");
    if (topic && topic->getValue().toString() == kMapTopic) {
      return true;
    }
  }
  return false;
}
}  // namespace

// The robot's path for the loaded bag, read once (off the GUI thread) and kept; `then` runs
// when it is there. Read again when RViz's fixed frame or the robot frame changes.
void BagNavigatorPanel::ensurePoseTrack(std::function<void()> then)
{
  if (bag_path_.isEmpty()) {
    return;
  }
  const QString frame = getDisplayContext()->getFixedFrame();
  if (pose_track_ && pose_frame_ == frame) {
    if (then) {
      then();
    }
    return;
  }
  if (then) {
    pose_waiters_.push_back(std::move(then));
  }
  if (pose_loading_) {
    return;
  }
  pose_loading_ = true;
  pose_cancel_ = std::make_shared<std::atomic<bool>>(false);
  pose_done_ = std::make_shared<std::atomic<uint64_t>>(0);
  pose_total_ = 0;
  for (const auto & [name, type] : topic_types_) {
    if (type == "tf2_msgs/msg/TFMessage" || type == "nav_msgs/msg/Odometry" ||
      type == "geometry_msgs/msg/PoseStamped" ||
      type == "geometry_msgs/msg/PoseWithCovarianceStamped")
    {
      pose_total_ += topic_counts_.count(name) ? topic_counts_[name] : 0;
    }
  }
  auto cancel = pose_cancel_;
  endTask(pose_task_);
  pose_task_ = beginTask(
    "Map: reading where the robot was ...", [this, cancel]() {
      cancel->store(true);
      endTask(pose_task_);
      pose_task_ = 0;
      pose_loading_ = false;
      pose_waiters_.clear();
      setStatus("Map: stopped reading the robot path.");
    }, 0);
  const std::string uri = bag_path_.toStdString();
  const std::string storage = storage_id_;
  const auto types = topic_types_;
  const std::string fixed = frame.toStdString();
  const std::string robot = robot_frame_.trimmed().toStdString();
  const uint64_t gen = load_gen_;
  auto done = pose_done_;
  auto alive = alive_;
  std::thread([this, alive, cancel, done, gen, uri, storage, types, fixed, robot, frame]() {
      PoseTrack track;
      try {
        track = buildPoseTrack(
          [&uri, &storage]() {return openReader(uri, storage);}, types, fixed, robot, *cancel,
          done.get());
      } catch (const std::exception & e) {
        track.error = e.what();
      }
      QMetaObject::invokeMethod(
        qApp, [this, alive, cancel, gen, frame, track = std::move(track)]() mutable {
          if (!alive->load() || cancel->load() || gen != load_gen_) {
            return;
          }
          endTask(pose_task_);
          pose_task_ = 0;
          pose_loading_ = false;
          pose_track_ = std::make_shared<const PoseTrack>(std::move(track));
          pose_frame_ = frame;
          if (pose_track_->samples.empty()) {
            setStatus(
              "Map: cannot place hits: " + QString::fromStdString(pose_track_->error) +
              ". Check RViz's Fixed Frame, or right-click a hit → Robot frame.");
          }
          auto waiters = std::move(pose_waiters_);
          pose_waiters_.clear();
          for (auto & w : waiters) {
            w();
          }
        }, Qt::QueuedConnection);
    }).detach();
}

// Rebuilds the markers from the hits of rules with "map" on (and the selected hit).
// Grouping keeps it to a few hundred spots whatever the hit count (see buildMapMarkers).
void BagNavigatorPanel::updateMapMarkers(bool report)
{
  if (!map_pub_) {
    return;
  }
  const auto rules = currentRules();
  const bool any_rule = std::any_of(
    rules.begin(), rules.end(), [](const SearchRule & r) {return r.enabled && r.plot;});
  if (map_selected_ && (*map_selected_ >= hits_.size() || !map_picked_.count(*map_selected_))) {
    map_selected_.reset();
  }
  if ((!any_rule && map_picked_.empty()) || hits_.empty()) {
    if (map_shown_) {
      clearMapMarkers();
    }
    return;
  }
  if (!pose_track_ || pose_frame_ != getDisplayContext()->getFixedFrame()) {
    ensurePoseTrack([this]() {updateMapMarkers(true);});
    return;
  }
  if (pose_track_->samples.empty()) {
    if (map_shown_) {
      clearMapMarkers();
    }
    return;
  }

  std::vector<PlotColor> colors;
  for (const auto & r : rules) {
    colors.push_back(
      {static_cast<float>(r.color.redF()), static_cast<float>(r.color.greenF()),
        static_cast<float>(r.color.blueF())});
  }
  std::vector<PlotPoint> points, layout;  // layout: also rules turned off, see below
  size_t plotted = 0, no_pose = 0;
  for (const auto & hit : hits_) {
    if (hit.rule < 0 || hit.rule >= static_cast<int>(rules.size()) || !rules[hit.rule].plot) {
      continue;
    }
    const bool on = rules[hit.rule].enabled;
    plotted += on;
    const auto p = pose_track_->at(start_ns_ + static_cast<int64_t>(hit.offset_s * kNs));
    if (p) {
      layout.push_back({p->x, p->y, hit.rule});
      if (on) {
        points.push_back(layout.back());
      }
    } else {
      no_pose += on;
    }
  }
  // Grouping distance from every hit with "map" on, whether its rule is on or off: turning
  // a rule off then only hides its markers, the others stay where they are.
  const double cell = groupingCell(layout);
  // Ticked hits: each its own marker. Shown while their rule is on, like the list.
  std::vector<PlotSelected> picked;
  std::optional<PlotSelected> sel;
  size_t picked_no_pose = 0;
  for (size_t h : map_picked_) {
    if (h >= hits_.size()) {
      continue;
    }
    const auto & hit = hits_[h];
    if (hit.rule < 0 || hit.rule >= static_cast<int>(rules.size()) || !rules[hit.rule].enabled) {
      continue;
    }
    const auto p = pose_track_->at(start_ns_ + static_cast<int64_t>(hit.offset_s * kNs));
    if (!p) {
      ++picked_no_pose;
      continue;
    }
    const QColor c = rules[hit.rule].color;
    picked.push_back(
      {*p, {static_cast<float>(c.redF()), static_cast<float>(c.greenF()),
          static_cast<float>(c.blueF())}, std::string()});
    if (map_selected_ && *map_selected_ == h) {
      sel = picked.back();
    }
  }
  if (picked_no_pose > 0 && report) {
    setStatus(
      QString("Map: %1 ticked hit%2 had no robot pose within 3 s (not shown).")
      .arg(picked_no_pose).arg(picked_no_pose == 1 ? "" : "s"));
  }
  PlotStats st;
  map_markers_ = buildMapMarkers(
    pose_track_->frame, map_path_ ? pose_track_->samples : std::vector<PoseSample>{}, points,
    colors, picked, sel, &st, cell);
  publishMapMarkers();
  ensureMarkerDisplay();
  if (report && plotted > 0) {
    QString text = QString("Map: %1 hit%2 at %3 spot%4")
      .arg(points.size()).arg(points.size() == 1 ? "" : "s")
      .arg(st.spots).arg(st.spots == 1 ? "" : "s");
    if (st.spots < points.size()) {
      text += QString(" (hits within %1 m grouped into one: bigger = more hits)")
        .arg(st.cell_m, 0, 'g', 3);
    }
    text += ", robot pose from " + QString::fromStdString(pose_track_->source) + ".";
    if (no_pose > 0) {
      text += QString(" %1 hit%2 had no pose nearby (not plotted).")
        .arg(no_pose).arg(no_pose == 1 ? "" : "s");
    }
    setStatus(text);
  }
}

void BagNavigatorPanel::reviveDisplays()
{
  auto * vm = dynamic_cast<rviz_common::VisualizationManager *>(getDisplayContext());
  if (!vm) {
    return;
  }
  std::vector<rviz_common::Display *> displays;
  enabledDisplays(vm->getRootDisplayGroup(), displays);
  for (auto * d : displays) {
    d->setEnabled(false);
  }
  for (auto * d : displays) {
    d->setEnabled(true);  // subscribes again: latched topics (map, static TF) come back too
  }
}

void BagNavigatorPanel::publishMapMarkers()
{
  if (map_pub_ && !map_markers_.markers.empty()) {
    map_pub_->publish(map_markers_);
    map_shown_ = map_markers_.markers.size() > 1;  // more than the DELETEALL
  }
}

void BagNavigatorPanel::clearMapMarkers()
{
  map_markers_.markers.clear();
  visualization_msgs::msg::Marker clear;
  clear.header.frame_id = pose_track_ ? pose_track_->frame : std::string("map");
  clear.action = visualization_msgs::msg::Marker::DELETEALL;
  map_markers_.markers.push_back(clear);
  if (map_pub_) {
    map_pub_->publish(map_markers_);
  }
  map_shown_ = false;
}

// Adds a MarkerArray display for our topic the first time markers are shown, unless the
// config already has one (the user may have renamed, moved or turned it off).
void BagNavigatorPanel::ensureMarkerDisplay()
{
  auto * vm = dynamic_cast<rviz_common::VisualizationManager *>(getDisplayContext());
  if (!vm || hasMarkerDisplay(vm->getRootDisplayGroup())) {
    return;
  }
  rviz_common::Display * d =
    vm->createDisplay("rviz_default_plugins/MarkerArray", "Search hits (BagNavigator)", true);
  if (!d) {
    setStatus(QString("Map: add a MarkerArray display for %1 to see the hits.").arg(kMapTopic));
    return;
  }
  if (auto * topic = childProp(d, "Topic")) {
    topic->setValue(QString(kMapTopic));
  }
  for (int ms : {300, 1200}) {  // its subscription is new: send once it is up
    QTimer::singleShot(ms, this, [this]() {publishMapMarkers();});
  }
}

void BagNavigatorPanel::setHitTicked(size_t h, bool on)
{
  if (h >= hits_.size() || (map_picked_.count(h) > 0) == on) {
    return;
  }
  if (on) {
    map_picked_.insert(h);
  } else {
    map_picked_.erase(h);
  }
  // keep the box in step when ticked from elsewhere (Map button, right-click)
  for (int i = 0; i < results_tree_->topLevelItemCount(); ++i) {
    QTreeWidgetItem * it = results_tree_->topLevelItem(i);
    if (it->data(1, Qt::UserRole).toULongLong() == h) {
      const QSignalBlocker block(results_tree_);
      it->setCheckState(0, on ? Qt::Checked : Qt::Unchecked);
      if (on && it->isSelected()) {
        map_selected_ = h;
      }
      break;
    }
  }
  if (!on && map_selected_ == h) {
    map_selected_.reset();
  }
  updateMapMarkers(on && map_picked_.size() == 1);
}

void BagNavigatorPanel::showHitOnMap(size_t h, bool focus)
{
  if (h >= hits_.size()) {
    return;
  }
  ensurePoseTrack([this, h, focus]() {
      if (h >= hits_.size() || !pose_track_ || pose_track_->samples.empty()) {
        return;  // ensurePoseTrack said why
      }
      const auto & hit = hits_[h];
      const auto p = pose_track_->at(start_ns_ + static_cast<int64_t>(hit.offset_s * kNs));
      if (!p) {
        setStatus(
          QString("Map: no robot pose within 3 s of %1 (from %2).")
          .arg(fmtAt(hit.offset_s), QString::fromStdString(pose_track_->source)));
        return;
      }
      setHitTicked(h, true);  // ticks its box too: untick to remove it again
      map_selected_ = h;
      updateMapMarkers();
      if (focus) {
        focusView(p->x, p->y);
      }
      setStatus(
        QString("Map: %1 %2 happened at x %3, y %4 (%5).")
        .arg(fmtAt(hit.offset_s), hit.topic).arg(p->x, 0, 'f', 2).arg(p->y, 0, 'f', 2)
        .arg(QString::fromStdString(pose_track_->frame)));
    });
}

// Moves RViz's view to (x, y), keeping its zoom and angle: Orbit-type views by their focal
// point, the top-down view by X / Y.
void BagNavigatorPanel::focusView(double x, double y)
{
  auto * vm = getDisplayContext()->getViewManager();
  auto * vc = vm ? vm->getCurrent() : nullptr;
  if (!vc) {
    return;
  }
  using rviz_common::properties::VectorProperty;
  if (auto * fp = dynamic_cast<VectorProperty *>(childProp(vc, "Focal Point"))) {
    Ogre::Vector3 v = fp->getVector();
    v.x = static_cast<float>(x);
    v.y = static_cast<float>(y);
    fp->setVector(v);
    return;
  }
  auto * px = childProp(vc, "X");
  auto * py = childProp(vc, "Y");
  if (px && py) {
    px->setValue(x);
    py->setValue(y);
  }
}

void BagNavigatorPanel::showResultsMenu(const QPoint & pos)
{
  QTreeWidgetItem * item = results_tree_->itemAt(pos);
  QMenu menu(this);
  if (item) {
    results_tree_->setCurrentItem(item);
    const size_t h = item->data(1, Qt::UserRole).toULongLong();
    const double off = item->data(0, Qt::UserRole).toDouble();
    if (map_picked_.count(h)) {
      menu.addAction("Go to it on the map", this, [this, h]() {showHitOnMap(h, true);});
      menu.addAction("Remove from the map", this, [this, h]() {setHitTicked(h, false);});
    } else {
      menu.addAction("Show on map", this, [this, h]() {showHitOnMap(h, true);});
    }
    menu.addAction(
      "Go to this time", this, [this, off]() {seekOffset(off - preroll_spin_->value());});
    menu.addSeparator();
  }
  QAction * clear = menu.addAction("Clear the map (untick all)", this, [this]() {
        map_selected_.reset();
        map_picked_.clear();
        {
          const QSignalBlocker block(results_tree_);
          for (int i = 0; i < results_tree_->topLevelItemCount(); ++i) {
            results_tree_->topLevelItem(i)->setCheckState(0, Qt::Unchecked);
          }
        }
        for (auto & r : rule_rows_) {
          const QSignalBlocker block(r.map);
          r.map->setChecked(false);
        }
        onRulesChanged();
        clearMapMarkers();
        setStatus("Map cleared. Tick hits, or turn on ◎ in a rule, to plot again.");
      });
  clear->setEnabled(map_shown_);
  QAction * path = menu.addAction("Show the robot path on the map", this, [this](bool on) {
        map_path_ = on;
        Q_EMIT configChanged();
        updateMapMarkers();
      });
  path->setCheckable(true);
  path->setChecked(map_path_);
  path->setToolTip("The faint grey line: where the robot drove during the whole bag.");
  menu.addAction(
    QString("Robot frame: %1 ...").arg(robot_frame_.isEmpty() ? "auto" : robot_frame_), this,
    [this]() {
      bool ok = false;
      const QString f = QInputDialog::getText(
        this, "Robot frame",
        "TF frame of the robot, placed on the map at each hit.\n"
        "Empty = auto (base_footprint, else base_link).", QLineEdit::Normal, robot_frame_, &ok);
      if (!ok || f.trimmed() == robot_frame_) {
        return;
      }
      robot_frame_ = f.trimmed();
      pose_track_.reset();
      Q_EMIT configChanged();
      updateMapMarkers(true);
    });
  menu.exec(results_tree_->viewport()->mapToGlobal(pos));
}

void BagNavigatorPanel::onResultActivated(QTreeWidgetItem * item)
{
  seekOffset(item->data(0, Qt::UserRole).toDouble() - preroll_spin_->value());
}

void BagNavigatorPanel::onPrevHit()
{
  const double cur = currentOffset();
  if (!std::isfinite(cur)) {
    return;
  }
  // Skip the hit we just jumped to (we land `preroll` seconds before it).
  const double limit = cur + preroll_spin_->value() - 0.5;
  for (auto it = shown_offsets_.rbegin(); it != shown_offsets_.rend(); ++it) {
    if (*it < limit) {
      seekOffset(*it - preroll_spin_->value());
      return;
    }
  }
  setStatus("No earlier hit.");
}

void BagNavigatorPanel::onNextHit()
{
  const double cur = currentOffset();
  if (!std::isfinite(cur)) {
    return;
  }
  const double limit = cur + preroll_spin_->value() + 0.5;
  for (double off : shown_offsets_) {
    if (off > limit) {
      seekOffset(off - preroll_spin_->value());
      return;
    }
  }
  setStatus("No later hit.");
}

// ================================================================ switching bags
void BagNavigatorPanel::switchToBag(const QString & path, std::optional<double> at)
{
  const QString target = QDir(userBagPath(path)).absolutePath();
  if (!at) {
    at = savedPosition(target);
  }
  const bool own = player_ && player_->state() != QProcess::NotRunning;
  const QString playing = own ? playing_bag_ : foreign_bag_;
  if (target == userBagPath(bag_path_) && playerReady() && !playing.isEmpty() &&
    userBagPath(playing) == target)
  {
    if (at) {
      seekOffset(*at);  // already playing: just jump
    }
    return;
  }
  if (target != userBagPath(bag_path_) && !loadBag(target)) {
    return;  // loadBag said why
  }
  pending_resume_s_ = at;
  onStartPlayer();
  const bool starting = prep_task_ || (player_ && player_->state() != QProcess::NotRunning);
  if (!starting) {
    pending_resume_s_.reset();  // onStartPlayer said why
  } else if (at && *at > 0.5) {
    setStatus("Starting " + QDir(bag_path_).dirName() + "; it continues at " + fmtTime(*at) +
      " once the player runs.");
  }
}

void BagNavigatorPanel::rememberPosition()
{
  if (bag_path_.isEmpty() || !playerReady()) {
    return;
  }
  const bool own = player_ && player_->state() != QProcess::NotRunning;
  const QString playing = own ? playing_bag_ : foreign_bag_;
  if (playing.isEmpty() || userBagPath(playing) != userBagPath(bag_path_) ||
    pending_resume_s_ || pending_seek_s_)
  {
    return;  // not this bag playing, or about to jump: the position means nothing yet
  }
  const double off = currentOffset();
  if (!std::isfinite(off)) {
    return;
  }
  const QString key = userBagPath(bag_path_);
  QSettings settings("rviz_bag_navigator", "rviz_bag_navigator");
  QVariantMap pos = settings.value("bag_positions").toMap();
  pos[key] = off;
  // kept only for the bags in the recent list
  const QStringList recent = settings.value("recent_bags").toStringList();
  for (auto it = pos.begin(); it != pos.end(); ) {
    it = (it.key() == key || recent.contains(it.key())) ? std::next(it) : pos.erase(it);
  }
  settings.setValue("bag_positions", pos);
}

std::optional<double> BagNavigatorPanel::savedPosition(const QString & bag)
{
  const QVariant v = QSettings("rviz_bag_navigator", "rviz_bag_navigator")
    .value("bag_positions").toMap().value(QDir(bag).absolutePath());
  bool ok = false;
  const double off = v.toDouble(&ok);
  if (!v.isValid() || !ok || !std::isfinite(off)) {
    return std::nullopt;
  }
  return off;
}

// ================================================================ search in a folder
namespace
{
// Bag folders (with a metadata.yaml) in `dir` and below. Hidden folders (our decompressed
// copies) and symlinks (loops) are skipped.
void findBags(
  const QString & dir, int depth, QStringList & out, const std::atomic<bool> & cancel)
{
  if (cancel.load() || out.size() >= kMaxFolderBags) {
    return;
  }
  const QDir d(dir);
  if (d.exists("metadata.yaml")) {
    out << d.absolutePath();
    return;
  }
  if (depth >= kMaxFolderDepth) {
    return;
  }
  for (const QString & sub : d.entryList(QDir::Dirs | QDir::NoDotAndDotDot | QDir::NoSymLinks,
    QDir::Name))
  {
    findBags(d.filePath(sub), depth + 1, out, cancel);
  }
}

// A compressed bag already decompressed once (see decompressedCopy) reads quickly.
bool hasDecompressedCopy(const QString & bag)
{
  const QDir d(bag);
  if (QFileInfo::exists(d.filePath(QString(kCacheFolder) + "/metadata.yaml"))) {
    return true;
  }
  const QByteArray id = QCryptographicHash::hash(
    d.absolutePath().toUtf8(), QCryptographicHash::Md5).toHex().left(12);
  return QFileInfo::exists(
    QDir(QDir::tempPath()).filePath("rviz_bag_navigator_" + QString::fromLatin1(id) +
    "/metadata.yaml"));
}
}  // namespace

void BagNavigatorPanel::onSearchFolder()
{
  if (folder_task_) {  // the button reads "Stop folder search" meanwhile
    stopFolderSearch();
    return;
  }
  QSettings settings("rviz_bag_navigator", "rviz_bag_navigator");
  QString start = settings.value("folder_search_dir").toString();
  if (start.isEmpty() && !bag_path_.isEmpty()) {
    QDir d(userBagPath(bag_path_));
    d.cdUp();
    d.cdUp();
    start = d.absolutePath();
  }
  const QString dir = QFileDialog::getExistingDirectory(
    this, "Search every bag in this folder (and its subfolders)",
    start.isEmpty() ? QDir::homePath() : start);
  if (dir.isEmpty()) {
    return;
  }
  settings.setValue("folder_search_dir", dir);
  runFolderSearch(dir, false);
}

void BagNavigatorPanel::ensureFolderDialog()
{
  if (folder_dialog_) {
    return;
  }
  folder_dialog_ = new QDialog(this, Qt::Window);
  folder_dialog_->resize(950, 650);
  auto * v = new QVBoxLayout(folder_dialog_);
  v->setContentsMargins(6, 6, 6, 6);
  folder_label_ = new QLabel;
  folder_label_->setWordWrap(true);
  folder_label_->setTextInteractionFlags(Qt::TextSelectableByMouse);
  v->addWidget(folder_label_);
  auto * row = new QHBoxLayout;
  folder_stop_btn_ = new QPushButton("Stop");
  folder_compressed_btn_ = new QPushButton;
  folder_compressed_btn_->setToolTip(
    "These bags are compressed and were never opened here. Searching them decompresses each "
    "once (can take minutes per bag); the copies are kept within the cache limit (Recent "
    "bags section).");
  folder_compressed_btn_->hide();
  row->addWidget(folder_stop_btn_);
  row->addWidget(folder_compressed_btn_);
  row->addStretch(1);
  v->addLayout(row);

  auto * split = new QSplitter(Qt::Vertical);
  folder_tree_ = new QTreeWidget;
  folder_tree_->setHeaderLabels({"Bag / time", "Topic", "Match"});
  folder_tree_->setRootIsDecorated(true);
  folder_tree_->setUniformRowHeights(true);
  folder_tree_->setToolTip(
    "Double-click a hit: play that bag from just before it.\n"
    "Double-click a bag: play it, continuing where you left it.");
  folder_view_ = new MessageView;
  folder_view_->setPlaceholder("Click a hit to see its message.");
  split->addWidget(folder_tree_);
  split->addWidget(folder_view_);
  split->setStretchFactor(0, 3);
  split->setStretchFactor(1, 2);
  v->addWidget(split, 1);

  connect(folder_stop_btn_, &QPushButton::clicked, this, &BagNavigatorPanel::stopFolderSearch);
  connect(folder_compressed_btn_, &QPushButton::clicked, this, [this]() {
      const auto answer = QMessageBox::question(
        folder_dialog_, "Search compressed bags",
        QString("Decompress and search %1 compressed bag(s)?\n\nEach is decompressed once "
        "(this can take minutes per bag) and the copy is kept within the cache limit of "
        "%2 GB, deleting the least recently used copies. The bags already searched are "
        "searched again.")
        .arg(folder_skipped_compressed_).arg(cacheLimitGb()));
      if (answer == QMessageBox::Yes) {
        runFolderSearch(folder_dir_, true);
      }
    });
  connect(folder_tree_, &QTreeWidget::itemSelectionChanged, this, [this]() {
      const auto sel = folder_tree_->selectedItems();
      if (sel.isEmpty() || !sel.front()->data(1, Qt::UserRole).isValid()) {
        return;
      }
      const auto i = sel.front()->data(1, Qt::UserRole).toULongLong();
      if (i >= folder_hits_.size()) {
        return;
      }
      const auto & fh = folder_hits_[i];
      QRegularExpression re;
      if (fh.hit.rule >= 0 && fh.hit.rule < static_cast<int>(folder_rules_.size())) {
        re = RuleMatcher(folder_rules_[fh.hit.rule], folder_case_).highlightPattern();
      }
      folder_view_->setTitle(
        QString("%1  %2  @ %3").arg(QDir(fh.bag).dirName(), fh.hit.topic,
        folderHitTime(fh.hit.offset_s, fh.bag_start, true)));
      folder_view_->setHighlight(re, true);
      folder_view_->setEntries({{QString(), fh.hit.full}});
    });
  connect(folder_tree_, &QTreeWidget::itemDoubleClicked, this, [this](QTreeWidgetItem * item) {
      const QString bag = item->data(0, Qt::UserRole).toString();
      if (bag.isEmpty()) {
        return;
      }
      if (item->data(1, Qt::UserRole).isValid()) {
        const double off = item->data(0, Qt::UserRole + 1).toDouble();
        switchToBag(bag, std::max(0.0, off - preroll_spin_->value()));
      } else {
        switchToBag(bag);
      }
    });
}

void BagNavigatorPanel::runFolderSearch(const QString & dir, bool include_compressed)
{
  const auto rules = currentRules();
  const bool cs = case_check_->isChecked();
  std::vector<std::pair<int, RuleMatcher>> matchers;
  for (size_t i = 0; i < rules.size(); ++i) {
    const auto & r = rules[i];
    if (!r.enabled || r.topic.empty()) {
      continue;
    }
    RuleMatcher m(r, cs);
    if (!m.valid()) {
      setStatus(QString("Rule %1: %2").arg(i + 1).arg(m.error()));
      return;
    }
    matchers.emplace_back(static_cast<int>(i), m);
  }
  if (matchers.empty()) {
    setStatus("Add an enabled search rule first: the folder search uses the Search rules.");
    return;
  }
  stopFolderSearch();  // one at a time

  folder_hits_.clear();
  folder_rules_ = rules;
  folder_case_ = cs;
  folder_dir_ = dir;
  folder_skipped_compressed_ = 0;
  folder_bags_with_hits_ = 0;
  ensureFolderDialog();
  folder_tree_->clear();
  folder_view_->clear();
  folder_compressed_btn_->hide();
  folder_stop_btn_->setEnabled(true);
  folder_label_->setText("Looking for bags in " + dir + " ...");
  folder_dialog_->setWindowTitle("Search in folder: " + QDir(dir).dirName());
  folder_dialog_->show();
  folder_dialog_->raise();
  folder_dialog_->activateWindow();

  folder_cancel_ = std::make_shared<std::atomic<bool>>(false);
  folder_index_ = std::make_shared<std::atomic<int>>(0);
  folder_count_ = std::make_shared<std::atomic<int>>(-1);
  folder_task_ = beginTask("Folder search ...", [this]() {stopFolderSearch();}, 0);
  search_folder_btn_->setText("Stop folder search");
  setStatus("Searching the bags in " + dir + " (results in their own window) ...");

  auto alive = alive_;
  auto cancel = folder_cancel_;
  auto index = folder_index_;
  auto count = folder_count_;
  const auto t0 = std::chrono::steady_clock::now();
  std::thread([this, alive, cancel, index, count, dir, include_compressed, rules, matchers,
    t0]() {
      QStringList bags;
      findBags(dir, 0, bags, *cancel);
      count->store(bags.size());
      int skipped = 0;
      for (const QString & bag : bags) {
        if (cancel->load()) {
          break;
        }
        std::vector<SearchHit> hits;
        QString note;
        int64_t bag_start = 0;
        try {
          const std::string uri = bag.toStdString();
          rosbag2_storage::MetadataIo io;
          const auto md = io.read_metadata(uri);
          if (!include_compressed && needsCopy(uri, md) && !hasDecompressedCopy(bag)) {
            ++skipped;
            ++*index;
            continue;
          }
          std::vector<std::string> topics;
          std::map<std::string, std::string> types;
          for (const auto & t : md.topics_with_message_count) {
            const auto & tm = t.topic_metadata;
            for (const auto & [idx, matcher] : matchers) {
              const auto & r = rules[idx];
              if ((r.topic == "*" || r.topic == tm.name) && !types.count(tm.name)) {
                topics.push_back(tm.name);
                types[tm.name] = tm.type;
              }
            }
          }
          bag_start = std::chrono::duration_cast<std::chrono::nanoseconds>(
            md.starting_time.time_since_epoch()).count();
          if (!topics.empty()) {
            const int64_t start = bag_start;
            std::set<std::string> bad_types;
            hits = searchBagFile(
              uri, md.storage_identifier, start, topics, types, rules, matchers, *cancel,
              nullptr, kMaxFolderHitsPerBag, &bad_types);
            if (hits.size() >= kMaxFolderHitsPerBag) {
              note += QString("first %1 hits only. ").arg(kMaxFolderHitsPerBag);
            }
            for (const auto & t : bad_types) {
              note += QString("cannot decode %1. ").arg(QString::fromStdString(t));
            }
          }
        } catch (const std::exception & e) {
          note += QString("error: %1").arg(e.what());
        }
        ++*index;
        if (cancel->load()) {
          break;
        }
        if (!hits.empty() || !note.isEmpty()) {
          QMetaObject::invokeMethod(
            qApp, [this, alive, cancel, bag, hits = std::move(hits), note, bag_start]() mutable {
              if (alive->load() && !cancel->load()) {
                addFolderBagResult(bag, std::move(hits), note, bag_start);
              }
            }, Qt::QueuedConnection);
        }
      }
      const int n = bags.size();
      QMetaObject::invokeMethod(
        qApp, [this, alive, cancel, skipped, n, include_compressed, t0]() {
          if (!alive->load() || cancel->load() || folder_cancel_ != cancel) {
            return;
          }
          endTask(folder_task_);
          folder_task_ = 0;
          search_folder_btn_->setText("In folder…");
          folder_stop_btn_->setEnabled(false);
          folder_skipped_compressed_ = skipped;
          const double secs = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - t0).count();
          QString text = n == 0 ? QString("No bags (folders with a metadata.yaml) in %1.")
            .arg(folder_dir_) :
            QString("%1 hit%2 in %3 of %4 bag%5, in %6 s.")
            .arg(folder_hits_.size()).arg(folder_hits_.size() == 1 ? "" : "s")
            .arg(folder_bags_with_hits_).arg(n).arg(n == 1 ? "" : "s").arg(secs, 0, 'f', 1);
          if (skipped > 0 && !include_compressed) {
            text += QString(" %1 compressed bag%2 never opened here %3 skipped.")
              .arg(skipped).arg(skipped == 1 ? "" : "s").arg(skipped == 1 ? "was" : "were");
            folder_compressed_btn_->setText(
              QString("Search the %1 compressed bag%2 too").arg(skipped)
              .arg(skipped == 1 ? "" : "s"));
            folder_compressed_btn_->show();
          }
          if (!folder_hits_.empty()) {
            text += " Double-click a hit to play that bag from there.";
          }
          folder_label_->setText(text);
          setStatus("Folder search done: " + text);
        }, Qt::QueuedConnection);
    }).detach();
}

void BagNavigatorPanel::stopFolderSearch()
{
  if (!folder_task_) {
    return;
  }
  if (folder_cancel_) {
    folder_cancel_->store(true);
  }
  endTask(folder_task_);
  folder_task_ = 0;
  search_folder_btn_->setText("In folder…");
  if (folder_stop_btn_) {
    folder_stop_btn_->setEnabled(false);
  }
  if (folder_label_) {
    folder_label_->setText(
      QString("Stopped. %1 hit%2 in %3 bag%4 so far.").arg(folder_hits_.size())
      .arg(folder_hits_.size() == 1 ? "" : "s").arg(folder_bags_with_hits_)
      .arg(folder_bags_with_hits_ == 1 ? "" : "s"));
  }
}

void BagNavigatorPanel::addFolderBagResult(
  const QString & bag, std::vector<SearchHit> hits, const QString & note, int64_t bag_start)
{
  if (!folder_tree_) {
    return;
  }
  const QFileInfo info(bag);
  auto * top = new QTreeWidgetItem;
  top->setText(0, info.fileName() + "    " + info.dir().dirName());
  top->setText(
    1, hits.empty() ? QString() :
    QString("%1 hit%2").arg(hits.size()).arg(hits.size() == 1 ? "" : "s"));
  top->setText(2, note);
  top->setToolTip(0, bag);
  top->setToolTip(2, note);
  top->setData(0, Qt::UserRole, bag);
  QFont f = top->font(0);
  f.setBold(true);
  top->setFont(0, f);
  if (hits.empty()) {
    top->setForeground(2, QColor(220, 50, 47));
  }
  for (auto & hit : hits) {
    const size_t i = folder_hits_.size();
    auto * item = new QTreeWidgetItem(
      top, {folderHitTime(hit.offset_s, bag_start, false), hit.topic, hit.snippet});
    item->setData(0, Qt::UserRole, bag);
    item->setData(0, Qt::UserRole + 1, hit.offset_s);
    item->setData(1, Qt::UserRole, static_cast<qulonglong>(i));
    item->setToolTip(2, hit.snippet);
    if (hit.rule >= 0 && hit.rule < static_cast<int>(folder_rules_.size())) {
      const QColor color = folder_rules_[hit.rule].color;
      item->setIcon(0, dotIcon(color));
      item->setForeground(1, color);
    }
    folder_hits_.push_back({bag, std::move(hit), bag_start});
  }
  folder_tree_->addTopLevelItem(top);
  if (top->childCount() > 0) {
    ++folder_bags_with_hits_;
    if (folder_bags_with_hits_ == 1) {
      top->setExpanded(true);
    }
  }
  if (folder_tree_->topLevelItemCount() == 1) {
    folder_tree_->resizeColumnToContents(0);
    folder_tree_->setColumnWidth(0, std::min(folder_tree_->columnWidth(0) + 20, 380));
    folder_tree_->setColumnWidth(1, 170);
  }
  folder_label_->setText(
    QString("Searching ... %1 hit%2 in %3 bag%4 so far.").arg(folder_hits_.size())
    .arg(folder_hits_.size() == 1 ? "" : "s").arg(folder_bags_with_hits_)
    .arg(folder_bags_with_hits_ == 1 ? "" : "s"));
}

// ================================================================ watch
MessageFormatter * BagNavigatorPanel::formatterFor(const std::string & type)
{
  auto & f = formatters_[type];
  if (!f) {
    f = std::make_unique<MessageFormatter>(type);  // may throw
  }
  return f.get();
}

void BagNavigatorPanel::onAddWatch()
{
  const std::string topic = watch_combo_->currentText().trimmed().toStdString();
  if (topic.empty()) {
    refreshTopicCombos();  // pick up live topics
    return;
  }
  addWatch(topic);
}

void BagNavigatorPanel::addWatch(const std::string & topic)
{
  if (!node_) {
    return;
  }
  for (const auto & w : watches_) {
    if (w.topic == topic) {
      setStatus("Already watching " + QString::fromStdString(topic));
      return;
    }
  }
  // Type: live graph first, then the bag.
  std::string type;
  for (const auto & [name, types] : node_->get_topic_names_and_types()) {
    if (name == topic && !types.empty()) {
      type = types.front();
    }
  }
  if (type.empty() && topic_types_.count(topic)) {
    type = topic_types_[topic];
  }
  if (type.empty()) {
    setStatus(
      "Unknown type for " + QString::fromStdString(topic) +
      ": it is not published right now and not in the loaded bag.");
    return;
  }
  try {
    formatterFor(type);
  } catch (const std::exception & e) {
    setStatus(QString::fromStdString(e.what()));
    return;
  }

  auto data = std::make_shared<WatchData>();
  auto clock = clock_;
  // Messages are formatted on the ROS thread, not on the GUI thread that also draws the 3D
  // view. Its own formatter: MessageFormatter is not thread-safe.
  std::shared_ptr<MessageFormatter> formatter;
  try {
    formatter = std::make_shared<MessageFormatter>(type);
  } catch (const std::exception &) {
    // formatterFor() above loaded this type: should not happen. The GUI formats instead.
  }
  rclcpp::GenericSubscription::SharedPtr sub;
  try {
    // best effort + volatile is compatible with every publisher QoS
    sub = node_->create_generic_subscription(
      topic, type, rclcpp::QoS(rclcpp::KeepLast(50)).best_effort(),
      [data, clock, formatter](std::shared_ptr<rclcpp::SerializedMessage> msg) {
        std::string text;
        if (formatter) {
          try {
            text = formatter->format(*msg, kWatchArrayItems);
          } catch (const std::exception & e) {
            text = std::string("<") + e.what() + ">";
          }
        }
        const int64_t clk = clock->load();
        std::lock_guard<std::mutex> lock(data->mutex);
        if (data->keep_history && formatter) {
          data->backlog.emplace_back(clk, text);
          if (data->backlog.size() > kBacklogMax) {
            data->backlog.pop_front();
          }
        }
        data->synced = false;
        data->text = std::move(text);
        data->msg = std::move(msg);
        data->clock_ns = clock->load();
        ++data->count;
        if (data->track_rate) {  // only while Hz or gaps are shown
          const int64_t t = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
          data->arrivals_ns.push_back(t);
          while (data->arrivals_ns.size() > kRateWindowMax ||
          t - data->arrivals_ns.front() > kRateWindowNs)
          {
            data->arrivals_ns.pop_front();
          }
        }
        data->fresh = true;
      });
  } catch (const std::exception & e) {
    setStatus(QString("Cannot subscribe to %1: %2").arg(QString::fromStdString(topic), e.what()));
    return;
  }
  watches_.push_back(WatchEntry{topic, type, sub, data, -1, {}});
  buildWatchCard(watches_.back());
}

int BagNavigatorPanel::watchIndex(const std::string & topic) const
{
  for (size_t i = 0; i < watches_.size(); ++i) {
    if (watches_[i].topic == topic) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

bool BagNavigatorPanel::watchViewShown(const WatchEntry & w) const
{
  return w.ui.view && (w.expanded || w.ui.view->isPoppedOut());
}

namespace
{
// Optional Watch columns, in display order.
const struct {unsigned bit; const char * head; const char * menu; const char * tip;}
kWatchCols[] = {
  {kStatTime, "Time", "Time of the latest message", "Bag time of the latest message"},
  {kStatAge, "Age", "Age (seconds since it)", "Bag seconds since the latest message: large = the topic went quiet"},
  {kStatHz, "Hz", "Rate (Hz)", "Messages per second, last 10 s"},
  {kStatGap, "Gaps", "Gaps (shortest–longest)", "Shortest and longest time between messages, last 10 s"},
  {kStatCount, "Msgs", "Messages received", "Messages received since the topic was added"},
  {kStatType, "Type", "Message type", "Message type"},
};
constexpr int kWatchColCount = 6;
constexpr int kHandleW = 12;
constexpr int kDotW = 12;
const char * const kWatchMime = "application/x-bagnav-watch";
}  // namespace

// One row per watched topic, columns lined up with the header above the list:
//   :: > /topic        09:20.84   19.5 Hz   {latest value on one line ...}    [] x
// The arrow opens the topic's message view right below its row.
void BagNavigatorPanel::buildWatchCard(WatchEntry & w)
{
  const std::string topic = w.topic;
  auto & ui = w.ui;
  auto * card = new QWidget;
  card->setObjectName("watchCard");
  card->setAttribute(Qt::WA_StyledBackground);
  card->setStyleSheet("#watchCard { border-bottom: 1px solid palette(midlight); }");
  card->setContextMenuPolicy(Qt::CustomContextMenu);
  // exactly as tall as its content: extra room in the list goes below the last row
  card->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
  ui.card = card;
  auto * v = new QVBoxLayout(card);
  v->setContentsMargins(0, 1, 0, 1);
  v->setSpacing(1);

  auto * row = new QHBoxLayout;
  row->setSpacing(4);
  auto * handle = new QLabel("⠿");
  handle->setFixedWidth(kHandleW);
  handle->setAlignment(Qt::AlignCenter);
  handle->setStyleSheet("color: gray;");
  handle->setCursor(Qt::OpenHandCursor);
  handle->setToolTip("Drag to move this topic up or down");
  handle->setProperty("bagnavTopic", QString::fromStdString(topic));
  handle->installEventFilter(this);  // starts the drag, see eventFilter()
  row->addWidget(handle);
  ui.expand = new QToolButton;
  ui.expand->setAutoRaise(true);
  ui.expand->setArrowType(Qt::RightArrow);
  ui.expand->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
  ui.expand->setText(QString::fromStdString(topic));
  ui.expand->setToolTip(QString::fromStdString(topic) + "\nClick to show / hide the whole message");
  ui.expand->setStyleSheet("QToolButton { text-align: left; }");
  row->addWidget(ui.expand);
  ui.dot = new QLabel;
  ui.dot->setFixedWidth(kDotW);
  row->addWidget(ui.dot);
  for (int k = 0; k < kWatchColCount; ++k) {
    ui.cols[k] = new QLabel;
    ui.cols[k]->setStyleSheet("color: gray;");
    ui.cols[k]->setToolTip(kWatchCols[k].tip);
    row->addWidget(ui.cols[k]);
  }
  ui.value = new ElidedLabel("waiting…");
  ui.value->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
  row->addWidget(ui.value, 1);
  auto small = [](const QString & text, const QString & tip) {
      auto * b = new QToolButton;
      b->setAutoRaise(true);
      b->setText(text);
      b->setToolTip(tip);
      b->setStyleSheet("QToolButton { color: gray; }");
      return b;
    };
  auto * pop = small("⧉", "Open in its own window");
  auto * del = small("✕", "Stop watching");
  row->addWidget(pop);
  row->addWidget(del);
  v->addLayout(row);

  ui.body = new QWidget;
  auto * bl = new QVBoxLayout(ui.body);
  bl->setContentsMargins(kHandleW + 12, 0, 0, 2);
  ui.view = new MessageView;
  ui.view->setTitle("Watch: " + QString::fromStdString(topic));
  ui.view->setPlaceholder("No message yet");
  ui.view->setHistoryControls(true, false);
  ui.view->setBatch(w.batch);
  ui.view->setAutoHeight(60, 240);  // big messages scroll; drag the grip for more
  bl->addWidget(ui.view);
  ui.body->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
  connect(ui.view, &MessageView::heightChanged, card, [card]() {card->updateGeometry();});
  v->addWidget(ui.body);
  ui.body->hide();

  // before the empty label and the trailing stretch
  watch_list_layout_->insertWidget(watch_list_layout_->count() - 2, card);
  watch_empty_label_->hide();
  watch_header_->show();

  // Callbacks find their entry by topic: watches_ may move entries around.
  auto entry = [this, topic]() -> WatchEntry * {
      const int i = watchIndex(topic);
      return i >= 0 ? &watches_[i] : nullptr;
    };
  connect(ui.expand, &QToolButton::clicked, this, [this, entry]() {
      if (auto * e = entry()) {
        setWatchExpanded(*e, !e->expanded);
        Q_EMIT configChanged();
      }
    });
  auto pop_out = [this, entry]() {
      if (auto * e = entry()) {
        const bool out = !e->ui.view->isPoppedOut();
        e->ui.view->togglePopOut();
        if (out) {
          renderWatchDetail(*e);  // shown now even when the row is folded
        }
      }
    };
  connect(pop, &QToolButton::clicked, this, pop_out);
  connect(del, &QToolButton::clicked, this, [this, topic]() {removeWatch(topic);});
  connect(card, &QWidget::customContextMenuRequested, this,
    [this, topic, card, pop_out](const QPoint & pos) {
      QMenu menu;
      menu.addAction("Open in its own window", pop_out);
      menu.addAction("Move to top", [this, topic]() {moveWatch(topic, 0);});
      menu.addAction("Move to bottom", [this, topic]() {
          moveWatch(topic, static_cast<int>(watches_.size()));
        });
      menu.addSeparator();
      menu.addAction("Stop watching", [this, topic]() {removeWatch(topic);});
      menu.exec(card->mapToGlobal(pos));
    });
  connect(ui.view, &MessageView::historyToggled, this, [this, entry](bool on) {
      if (auto * e = entry()) {
        setWatchHistory(*e, on);
        renderWatchDetail(*e);
        if (on && !bag_path_.isEmpty()) {
          e->history_batch = e->batch;
          loadEarlierHistory(watchIndex(e->topic), e->batch);  // no need to play
        }
        Q_EMIT configChanged();
      }
    });
  connect(ui.view, &MessageView::userHeightChanged, this, [this, entry](int h) {
      if (auto * e = entry()) {
        e->height = h;
        Q_EMIT configChanged();
      }
    });
  connect(ui.view, &MessageView::batchChanged, this, [this, entry](int n) {
      if (auto * e = entry()) {
        e->batch = n;
        if (e->history_batch > 0) {
          e->history_batch = n;
        }
        Q_EMIT configChanged();
      }
    });
  connect(ui.view, &MessageView::olderRequested, this, [this, topic]() {
      onLoadEarlierHistory(watchIndex(topic));
    });
  connect(ui.view, &MessageView::clearHistoryRequested, this, [this, entry]() {
      if (auto * e = entry()) {
        e->history_msgs.clear();
        e->history_oldest_ns = -1;
        e->history_at_start = false;
        e->history_loading = false;
        e->history_batch = 0;
        ++e->history_load_id;  // a load still running is no longer wanted
        renderWatchDetail(*e);
      }
    });
  connect(ui.view, &MessageView::reachedTop, this, [this, entry]() {
      auto * e = entry();
      if (e && e->history && e->history_batch > 0 && !e->history_loading &&
      !e->history_at_start && e->history_msgs.size() < kHistoryMax)
      {
        loadEarlierHistory(watchIndex(e->topic), e->history_batch);
      }
    });
  connect(ui.view, &MessageView::settingsChanged, this, [this]() {Q_EMIT configChanged();});
  connect(ui.view, &MessageView::poppedOut, this, [entry](bool out) {
      auto * e = entry();
      if (e && !out && !e->expanded) {
        e->ui.view->clear();  // hidden again: stop drawing it
      }
    });
  setWatchColumns(watch_columns_);
}

void BagNavigatorPanel::setWatchExpanded(WatchEntry & w, bool on)
{
  w.expanded = on;
  w.ui.expand->setArrowType(on ? Qt::DownArrow : Qt::RightArrow);
  w.ui.body->setVisible(on);
  if (on) {
    renderWatchDetail(w);
  } else if (!w.ui.view->isPoppedOut()) {
    w.ui.view->clear();  // not shown: nothing to keep drawn
  }
}

// Which optional columns the Watch list shows (all topics). Only those are measured: the
// per-message timing for Hz / gaps runs only while one of them is shown.
void BagNavigatorPanel::setWatchColumns(unsigned cols)
{
  watch_columns_ = cols;
  const bool rate = cols & (kStatHz | kStatGap);
  for (auto & w : watches_) {
    if (w.data) {
      std::lock_guard<std::mutex> lock(w.data->mutex);
      w.data->track_rate = rate;
      if (!rate) {
        w.data->arrivals_ns.clear();
      }
    }
    for (int k = 0; k < kWatchColCount && w.ui.card; ++k) {
      w.ui.cols[k]->setVisible(cols & kWatchCols[k].bit);
    }
  }
  for (int k = 0; k < kWatchColCount; ++k) {
    watch_head_cols_[k]->setVisible(cols & kWatchCols[k].bit);
  }
  updateWatchTable();
}

void BagNavigatorPanel::showWatchColumnsMenu(const QPoint & global_pos)
{
  QMenu menu;
  menu.addSection("Columns");
  for (int k = 0; k < kWatchColCount; ++k) {
    QAction * a = menu.addAction(kWatchCols[k].menu);
    a->setCheckable(true);
    a->setChecked(watch_columns_ & kWatchCols[k].bit);
    const unsigned bit = kWatchCols[k].bit;
    connect(a, &QAction::toggled, this, [this, bit](bool on) {
        setWatchColumns(on ? (watch_columns_ | bit) : (watch_columns_ & ~bit));
        Q_EMIT configChanged();
      });
  }
  menu.exec(global_pos);
}

// Same width for a column in the header and in every row.
void BagNavigatorPanel::alignWatchColumns()
{
  BAGNAV_PROFILE("panel.alignWatchColumns");
  auto fit = [](QWidget * w, int width) {
      if (w->width() != width || w->minimumWidth() != width) {
        w->setFixedWidth(width);
      }
    };
  const QFontMetrics fm = watch_head_topic_->fontMetrics();
  int topic_w = fm.horizontalAdvance(watch_head_topic_->text()) + 8;
  for (const auto & w : watches_) {
    if (w.ui.card) {
      topic_w = std::max(topic_w, w.ui.expand->sizeHint().width());
    }
  }
  // at most a third of the list, so the latest message keeps room (full name in the tooltip)
  topic_w = std::min({topic_w, 280, std::max(110, watch_host_->parentWidget()->width() / 3)});
  fit(watch_head_topic_, topic_w);
  for (int k = 0; k < kWatchColCount; ++k) {
    int cw = fm.horizontalAdvance(watch_head_cols_[k]->text()) + 6;
    for (const auto & w : watches_) {
      if (w.ui.card) {
        cw = std::max(cw, w.ui.cols[k]->fontMetrics().horizontalAdvance(w.ui.cols[k]->text()) + 6);
      }
    }
    fit(watch_head_cols_[k], cw);
    for (auto & w : watches_) {
      if (w.ui.card) {
        fit(w.ui.cols[k], cw);
      }
    }
  }
  for (auto & w : watches_) {
    if (w.ui.card) {
      fit(w.ui.expand, topic_w);
    }
  }
}

void BagNavigatorPanel::moveWatch(const std::string & topic, int to)
{
  const int from = watchIndex(topic);
  if (from < 0) {
    return;
  }
  to = std::clamp(to, 0, static_cast<int>(watches_.size()));
  if (to > from) {
    --to;  // the entry itself leaves its old place first
  }
  if (to == from) {
    return;
  }
  WatchEntry moved = std::move(watches_[from]);
  watches_.erase(watches_.begin() + from);
  watches_.insert(watches_.begin() + to, std::move(moved));
  QWidget * card = watches_[to].ui.card;
  watch_list_layout_->removeWidget(card);
  watch_list_layout_->insertWidget(to, card);
  Q_EMIT configChanged();
}

// Where a dragged topic would land, from a y position in the list: index into watches_.
int BagNavigatorPanel::watchDropIndex(int y) const
{
  for (size_t i = 0; i < watches_.size(); ++i) {
    const QWidget * c = watches_[i].ui.card;
    if (c && y < c->y() + c->height() / 2) {
      return static_cast<int>(i);
    }
  }
  return static_cast<int>(watches_.size());
}

bool BagNavigatorPanel::watchDragEvent(QObject * watched, QEvent * event)
{
  // drag handle: start dragging its topic
  if (watched->property("bagnavTopic").isValid()) {
    auto * handle = static_cast<QWidget *>(watched);
    if (event->type() == QEvent::MouseButtonPress) {
      drag_start_ = static_cast<QMouseEvent *>(event)->pos();
      return true;
    }
    if (event->type() == QEvent::MouseMove &&
      (static_cast<QMouseEvent *>(event)->buttons() & Qt::LeftButton) &&
      (static_cast<QMouseEvent *>(event)->pos() - drag_start_).manhattanLength() >=
      QApplication::startDragDistance())
    {
      auto * mime = new QMimeData;
      mime->setData(kWatchMime, handle->property("bagnavTopic").toString().toUtf8());
      auto * drag = new QDrag(handle);
      drag->setMimeData(mime);
      for (QWidget * p = handle; p; p = p->parentWidget()) {
        if (p->objectName() == "watchCard") {
          drag->setPixmap(p->grab().scaledToWidth(std::min(p->width(), 400)));
          break;
        }
      }
      drag->exec(Qt::MoveAction);
      watch_drop_line_->hide();
      return true;
    }
    return false;
  }
  // the list: show where it would land, and move it there on drop
  if (watched != watch_host_) {
    return false;
  }
  switch (event->type()) {
    case QEvent::DragEnter: {
        auto * e = static_cast<QDragEnterEvent *>(event);
        if (e->mimeData()->hasFormat(kWatchMime)) {
          e->acceptProposedAction();
          return true;
        }
        return false;
      }
    case QEvent::DragMove: {
        auto * e = static_cast<QDragMoveEvent *>(event);
        const int i = watchDropIndex(e->pos().y());
        int y = 0;
        if (i < static_cast<int>(watches_.size())) {
          y = watches_[i].ui.card->y();
        } else if (!watches_.empty()) {
          y = watches_.back().ui.card->geometry().bottom();
        }
        watch_drop_line_->setGeometry(0, std::max(0, y - 1), watch_host_->width(), 2);
        watch_drop_line_->raise();
        watch_drop_line_->show();
        e->acceptProposedAction();
        return true;
      }
    case QEvent::DragLeave:
      watch_drop_line_->hide();
      return true;
    case QEvent::Drop: {
        auto * e = static_cast<QDropEvent *>(event);
        watch_drop_line_->hide();
        const std::string topic = QString::fromUtf8(e->mimeData()->data(kWatchMime)).toStdString();
        moveWatch(topic, watchDropIndex(e->pos().y()));
        e->acceptProposedAction();
        return true;
      }
    default:
      return false;
  }
}

void BagNavigatorPanel::applyWatchSettings(WatchEntry & w, const WatchEntry & saved)
{
  w.filter = saved.filter;
  w.filter_regex = saved.filter_regex;
  w.filter_case = saved.filter_case;
  w.batch = saved.batch;
  w.ui.view->setFilter(w.filter, w.filter_regex, w.filter_case);
  w.ui.view->setBatch(w.batch);
  w.ui.view->setMode(static_cast<MessageView::Mode>(std::clamp(saved.view_mode, 0, 2)));
  if (!saved.jq.isEmpty() && w.filter.isEmpty()) {
    w.ui.view->setJqPath(saved.jq);  // older configs kept the jq path apart
  }
  w.ui.view->setFontDelta(saved.font);
  w.height = saved.height;
  w.ui.view->setUserHeight(saved.height);
  w.ui.view->setHistoryControls(true, saved.history);
  setWatchHistory(w, saved.history);
  setWatchExpanded(w, saved.expanded);
}

void BagNavigatorPanel::removeWatch(const std::string & topic)
{
  const int i = watchIndex(topic);
  if (i < 0) {
    return;
  }
  QWidget * card = watches_[i].ui.card;
  if (watches_[i].ui.view && watches_[i].ui.view->isPoppedOut()) {
    watches_[i].ui.view->togglePopOut();  // back into the row, deleted with it
  }
  watches_.erase(watches_.begin() + i);
  card->hide();
  card->deleteLater();
  watch_empty_label_->setVisible(watches_.empty());
  watch_header_->setVisible(!watches_.empty());
  Q_EMIT configChanged();
}

// History entries are stored as "--- time ---\n<message>" or "=== mark ===".
static MessageView::Entry toViewEntry(const QString & e)
{
  if (e.startsWith("=== ")) {
    return {e, QString()};
  }
  if (e.startsWith("--- ")) {
    const int nl = e.indexOf('\n');
    const QString head = e.left(nl < 0 ? e.size() : nl);
    return {head.mid(4, head.size() - 8), nl < 0 ? QString() : e.mid(nl + 1)};
  }
  return {QString(), e};
}

void BagNavigatorPanel::renderWatchDetail(WatchEntry & w)
{
  BAGNAV_PROFILE("panel.renderWatchDetail");
  if (!watchViewShown(w)) {
    return;  // folded: nothing drawn, nothing spent
  }
  w.ui.view->setPlaceholder(
    w.history ? (w.history_loading ? "Reading messages from the bag…" :
    "No messages yet") : "No message yet");
  std::vector<MessageView::Entry> entries;
  if (!w.history) {
    if (!w.full_text.isEmpty()) {
      entries.push_back({QString(), w.full_text});
    }
  } else {
    for (const QString & e : w.history_msgs) {
      entries.push_back(toViewEntry(e));
    }
  }
  w.ui.view->setEntries(std::move(entries));
}

// History mode: add new entries at the bottom; follows them only if already at the bottom.
void BagNavigatorPanel::appendWatchDetail(WatchEntry & w, const QStringList & added)
{
  BAGNAV_PROFILE("panel.appendWatchDetail");
  if (!watchViewShown(w)) {
    return;
  }
  std::vector<MessageView::Entry> entries;
  for (const QString & e : added) {
    entries.push_back(toViewEntry(e));
  }
  // the history dropped its oldest entries: so does the view, without rebuilding the rest
  const size_t total = w.ui.view->entryCount() + entries.size();
  if (total > w.history_msgs.size()) {
    w.ui.view->dropOldest(total - w.history_msgs.size());
  }
  w.ui.view->appendEntries(std::move(entries));
}

void BagNavigatorPanel::noteHistoryTime(WatchEntry & w, int64_t clock_ns)
{
  if (clock_ns >= 0 && (w.history_oldest_ns < 0 || clock_ns < w.history_oldest_ns)) {
    w.history_oldest_ns = clock_ns;
  }
}

void BagNavigatorPanel::onLoadEarlierHistory(int i)
{
  if (i < 0) {
    return;
  }
  if (bag_path_.isEmpty()) {
    setStatus("Load a bag first: earlier messages are read from the bag file.");
    return;
  }
  auto & w = watches_[i];
  if (w.history_at_start) {
    setStatus("No earlier messages: the history already reaches the start of the bag.");
    return;
  }
  if (w.history_msgs.size() >= kHistoryMax) {
    setStatus(QString("History is full (%1 messages). Press Clear to start over.").arg(kHistoryMax));
    return;
  }
  const int n = w.batch;
  if (!w.history) {
    w.ui.view->setHistoryControls(true, true);
    setWatchHistory(w, true);
    renderWatchDetail(w);
    Q_EMIT configChanged();
  }
  w.history_batch = n;
  loadEarlierHistory(i, n);
}

// Reads the last `count` messages of the topic before the oldest one in the history (or
// before the current position) from the bag, off the GUI thread, and puts them on top.
void BagNavigatorPanel::loadEarlierHistory(int index, int count)
{
  auto & w = watches_[index];
  count = std::min<int>(count, static_cast<int>(kHistoryMax - w.history_msgs.size()));
  if (count <= 0 || w.history_loading) {
    return;
  }
  const int64_t clk = clock_->load();
  // strictly before the oldest shown message; else up to and including "now" (the player's
  // clock, or the slider when the player never ran); else the end of the bag
  const int64_t before = w.history_oldest_ns >= 0 ? w.history_oldest_ns :
    clk >= 0 ? clk + 1 :
    slider_->value() > 0 ? start_ns_ + static_cast<int64_t>(slider_->value()) * 1000000 + 1 :
    std::numeric_limits<int64_t>::max();
  w.history_loading = true;
  const uint64_t id = ++history_load_seq_;
  w.history_load_id = id;
  const int task = beginTask(
    QString("Reading %1 earlier message(s) of %2 ...").arg(count).arg(QString::fromStdString(w.topic)),
    {}, 300);

  const std::string uri = bag_path_.toStdString();
  const std::string storage = storage_id_;
  const int64_t bag_start = start_ns_;
  const std::string topic = w.topic;
  const std::string type = w.type;
  const int64_t bag_end = start_ns_ + static_cast<int64_t>(duration_s_ * kNs) + 1;
  const uint64_t gen = load_gen_;
  auto alive = alive_;
  std::thread([this, alive, gen, id, uri, storage, bag_start, bag_end, topic, type, before, count,
    task]() {
      // own copies (see WatchSyncWorker::Found): they outlive the reader
      std::deque<std::pair<int64_t, std::shared_ptr<rclcpp::SerializedMessage>>> got;
      bool at_start = false;
      QString error;
      try {
        auto reader = openReader(uri, storage);
        rosbag2_storage::StorageFilter filter;
        filter.topics = {topic};
        reader->set_filter(filter);
        const int64_t end = std::min(before, bag_end);
        // rosbag2 reads forward only: read a window ending at `end`, widen it until it holds
        // enough messages or reaches the start. Only the last `count` are kept.
        for (int64_t window = 2 * kNs; alive->load(); window *= 4) {
          const int64_t from = std::max(bag_start, end - window);
          got.clear();
          reader->seek(from);
          while (reader->has_next()) {
            auto m = reader->read_next();
            const int64_t t = messageTime(*m, 0);
            if (t >= before) {
              break;
            }
            got.emplace_back(t, std::make_shared<rclcpp::SerializedMessage>(*m->serialized_data));
            if (static_cast<int>(got.size()) > count) {
              got.pop_front();
            }
          }
          if (from <= bag_start) {
            at_start = static_cast<int>(got.size()) < count;
            break;
          }
          if (static_cast<int>(got.size()) >= count) {
            break;
          }
        }
      } catch (const std::exception & e) {
        error = e.what();
      }
      // format here, not on the GUI thread
      std::vector<std::pair<int64_t, QString>> texts;
      if (error.isEmpty()) {
        try {
          MessageFormatter fmt(type);
          for (const auto & [t, m] : got) {
            texts.emplace_back(t, QString::fromStdString(fmt.format(*m, kWatchArrayItems)));
          }
        } catch (const std::exception & e) {
          error = e.what();
        }
      }
      QMetaObject::invokeMethod(
        qApp, [this, alive, gen, id, topic, texts = std::move(texts), at_start, error, task]() {
          if (!alive->load()) {
            return;
          }
          endTask(task);
          if (gen != load_gen_) {
            return;
          }
          int index = -1;
          for (size_t i = 0; i < watches_.size(); ++i) {
            if (watches_[i].topic == topic && watches_[i].history_load_id == id) {
              index = static_cast<int>(i);
            }
          }
          if (index < 0) {
            return;  // cleared, removed, or a newer load
          }
          auto & w = watches_[index];
          w.history_loading = false;
          if (!error.isEmpty()) {
            setStatus("Could not read earlier messages: " + error);
            return;
          }
          w.history_at_start = at_start;
          for (auto it = texts.rbegin(); it != texts.rend(); ++it) {
            w.history_msgs.push_front(historyHeader(it->first) + "\n" + it->second);
            noteHistoryTime(w, it->first);
          }
          if (at_start) {
            w.history_msgs.push_front("=== start of the bag: no earlier message ===");
          }
          setStatus(
            QString("Loaded %1 earlier message(s) of %2%3").arg(texts.size())
            .arg(QString::fromStdString(topic))
            .arg(at_start ? " (reached the start of the bag)." :
            w.history_msgs.size() >= kHistoryMax ? " (history full)." :
            ". Scroll to the top for more."));
          renderWatchDetail(w);  // keeps the reading position (distance from the bottom)
        }, Qt::QueuedConnection);
    }).detach();
}

void BagNavigatorPanel::setWatchHistory(WatchEntry & w, bool on)
{
  w.history = on;
  w.history_msgs.clear();
  w.history_oldest_ns = -1;
  w.history_at_start = false;
  w.history_loading = false;
  w.history_batch = 0;
  ++w.history_load_id;
  if (on && !w.full_text.isEmpty()) {  // start from what is shown now
    w.history_msgs.push_back(historyHeader(w.last_clock_ns) + "\n" + w.full_text);
    noteHistoryTime(w, w.last_clock_ns);
  }
  if (w.data) {
    std::lock_guard<std::mutex> lock(w.data->mutex);
    w.data->keep_history = on;
    w.data->backlog.clear();
  }
}

QString BagNavigatorPanel::historyHeader(int64_t clock_ns) const
{
  const QString t = (clock_ns >= 0 && start_ns_ > 0) ?
    fmtAt(static_cast<double>(clock_ns - start_ns_) / kNs) : QString("?");
  return "--- " + t + " ---";
}

void BagNavigatorPanel::updateWatchTable()
{
  BAGNAV_PROFILE("panel.updateWatchTable");
  const int64_t now = clock_->load();
  for (auto & w : watches_) {
    if (!w.data || !w.ui.card) {
      continue;
    }
    std::shared_ptr<rclcpp::SerializedMessage> msg;
    std::string msg_text;
    uint64_t count = 0;
    std::vector<int64_t> arrivals;
    std::deque<std::pair<int64_t, std::string>> backlog;
    bool synced = false;
    {
      std::lock_guard<std::mutex> lock(w.data->mutex);
      count = w.data->count;
      if (w.data->track_rate) {
        arrivals.assign(w.data->arrivals_ns.begin(), w.data->arrivals_ns.end());
      }
      backlog.swap(w.data->backlog);
      if (w.data->fresh) {
        msg = w.data->msg;
        msg_text = w.data->text;
        synced = w.data->synced;
        w.last_clock_ns = w.data->clock_ns;
        w.data->fresh = false;
      }
    }
    if (msg) {
      if (!msg_text.empty()) {
        w.full_text = QString::fromStdString(msg_text);
      } else {
        try {
          const std::string text = formatterFor(w.type)->format(*msg, kWatchArrayItems);
          w.full_text = QString::fromStdString(text);
        } catch (const std::exception & e) {
          w.full_text = QString("<%1>").arg(e.what());
        }
      }
      // one line, JSON unescaped: the card's preview
      w.ui.value->setText(prettyMessageText(w.full_text).simplified().left(400));
      w.ui.value->setToolTip(w.full_text.left(3000));

      // Dot in the colour of the first enabled search rule the message matches.
      const SearchRule * hit = nullptr;
      for (const auto & [rule, matcher] : watch_matchers_) {
        if ((rule.topic == w.topic || rule.topic == "*") && matcher.matches(w.full_text)) {
          hit = &rule;
          break;
        }
      }
      if (hit) {
        w.ui.dot->setPixmap(dotIcon(hit->color).pixmap(12, 12));
        w.ui.dot->setToolTip(
          "Matches the search rule “" + (hit->pattern.isEmpty() ? QString("(any)") :
          hit->pattern) + "” (Search section)");
      } else {
        w.ui.dot->clear();
        w.ui.dot->setToolTip({});
      }
      if (!w.history) {
        w.detail_stale = true;
      }
    }
    // The single-message view at most ~3 times a second: rebuilding it for every message of
    // a fast topic would hold up RViz's drawing.
    if (!w.history && w.detail_stale) {
      const qint64 ms = QDateTime::currentMSecsSinceEpoch();
      if (ms - w.detail_shown_ms >= kDetailMinMs) {
        w.detail_shown_ms = ms;
        w.detail_stale = false;
        renderWatchDetail(w);  // only draws when expanded / popped out
      }
    }
    if (w.history) {
      QStringList added;
      if (msg && synced) {  // read from the bag at the jump target
        added << historyHeader(w.last_clock_ns) + "\n" + w.full_text;
        noteHistoryTime(w, w.last_clock_ns);
      }
      for (const auto & [clk, text] : backlog) {
        added << historyHeader(clk) + "\n" + QString::fromStdString(text);
        noteHistoryTime(w, clk);
      }
      for (const QString & e : added) {
        w.history_msgs.push_back(e);
      }
      while (w.history_msgs.size() > kHistoryMax) {
        w.history_msgs.pop_front();
      }
      if (!added.isEmpty()) {
        appendWatchDetail(w, added);
      }
    }

    // the optional columns, only those shown
    const unsigned cols = watch_columns_;
    QString texts[6];
    if (cols & kStatTime) {
      texts[0] = (w.last_clock_ns >= 0 && start_ns_ > 0) ?
        fmtAt(static_cast<double>(w.last_clock_ns - start_ns_) / kNs) : QString("-");
    }
    if (cols & kStatAge) {
      texts[1] = (w.last_clock_ns >= 0 && now >= 0) ?
        QString("%1 s").arg(std::max<double>(0.0, (now - w.last_clock_ns) / 1e9), 0, 'f', 1) :
        QString("-");
    }
    if (cols & (kStatHz | kStatGap)) {
      // Rate and gaps, measured on the wall clock and scaled to bag time by the play rate.
      const int64_t wall_now = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
      while (!arrivals.empty() && wall_now - arrivals.front() > kRateWindowNs) {
        arrivals.erase(arrivals.begin());
      }
      const double rate = playerReady() ? std::max(0.01, rate_spin_->value()) : 1.0;
      QString hz = "-", gaps = "-";
      const bool playing = paused_.load() != 1;  // paused: no rate rather than a stale one
      if (playing && arrivals.size() >= 2) {
        const double span_s = (arrivals.back() - arrivals.front()) / 1e9 * rate;
        int64_t lo = std::numeric_limits<int64_t>::max(), hi = 0;
        for (size_t k = 1; k < arrivals.size(); ++k) {
          lo = std::min(lo, arrivals[k] - arrivals[k - 1]);
          hi = std::max(hi, arrivals[k] - arrivals[k - 1]);
        }
        hi = std::max(hi, wall_now - arrivals.back());  // still waiting counts as a gap
        if (span_s > 0) {
          const double f = (arrivals.size() - 1) / span_s;
          hz = QString::number(f, 'f', f < 10 ? 2 : 1);
        }
        auto fmt = [rate](int64_t ns) {
            const double sec = ns / 1e9 * rate;
            return sec < 1.0 ? QString("%1 ms").arg(sec * 1000.0, 0, 'f', 0) :
                   QString("%1 s").arg(sec, 0, 'f', 1);
          };
        gaps = fmt(lo) + "–" + fmt(hi);
      }
      texts[2] = hz;
      texts[3] = gaps;
    }
    if (cols & kStatCount) {
      texts[4] = QString::number(count);
    }
    if (cols & kStatType) {
      texts[5] = QString::fromStdString(w.type);
    }
    for (int k = 0; k < 6; ++k) {
      if (w.ui.cols[k]->text() != texts[k]) {
        w.ui.cols[k]->setText(texts[k]);
      }
    }
  }
  alignWatchColumns();
}

void BagNavigatorPanel::syncWatchesTo(int64_t target_ns)
{
  if (!follow_seek_check_->isChecked() || bag_path_.isEmpty()) {
    return;
  }
  std::vector<std::string> topics;
  for (const auto & w : watches_) {
    if (w.data && topic_types_.count(w.topic)) {  // live-only topics are not in the bag
      topics.push_back(w.topic);
    }
  }
  if (topics.empty()) {
    return;
  }
  const uint64_t gen = ++*watch_sync_gen_;  // a newer seek cancels this one
  auto gen_now = watch_sync_gen_;
  auto alive = alive_;

  if (!watch_worker_) {
    watch_worker_ = std::make_unique<WatchSyncWorker>();
  }
  endTask(watch_task_);  // a newer seek replaces it
  watch_task_ = beginTask("Reading watched topics at the new position ...");
  const int task = watch_task_;
  WatchSyncWorker::Job job;
  job.uri = bag_path_.toStdString();
  job.storage = storage_id_;
  job.bag_start = start_ns_;
  job.target_ns = target_ns;
  job.topics = topics;
  job.current = [alive, gen, gen_now]() {return alive->load() && gen_now->load() == gen;};
  job.done = [this, alive, gen, gen_now, topics, task](
    WatchSyncWorker::Found found, QString error) {
      QMetaObject::invokeMethod(
        qApp, [this, alive, gen, gen_now, topics, found = std::move(found), error, task]() {
          if (!alive->load()) {
            return;
          }
          endTask(task);
          if (gen_now->load() != gen) {
            return;
          }
          if (!error.isEmpty()) {
            setStatus("Watch could not follow the seek: " + error);
            return;
          }
          for (size_t i = 0; i < watches_.size(); ++i) {
            auto & w = watches_[i];
            if (!w.data || std::find(topics.begin(), topics.end(), w.topic) == topics.end()) {
              continue;
            }
            auto it = found.find(w.topic);
            if (it != found.end()) {
              // Shown by updateWatchTable() like a message that just arrived.
              std::lock_guard<std::mutex> lock(w.data->mutex);
              w.data->msg = it->second.second;
              w.data->text.clear();  // read from the bag: the GUI formats it
              w.data->clock_ns = it->second.first;
              w.data->fresh = true;
              w.data->synced = true;
              continue;
            }
            // Nothing on this topic yet at the new position.
            {
              std::lock_guard<std::mutex> lock(w.data->mutex);
              w.data->fresh = false;
            }
            w.last_clock_ns = -1;
            w.full_text.clear();
            if (w.ui.value) {
              w.ui.value->setText("(none yet at this point of the bag)");
              w.ui.value->setToolTip({});
              w.ui.dot->clear();
            }
            if (w.history) {
              w.history_msgs.push_back("=== no message on this topic before this point ===");
            }
            renderWatchDetail(w);
          }
          updateWatchTable();
        }, Qt::QueuedConnection);
    };
  watch_worker_->post(std::move(job));
}

// ================================================================ activity bar
int BagNavigatorPanel::beginTask(
  const QString & text, std::function<void()> cancel, int show_after_ms)
{
  ActivityTask t;
  const int id = next_task_id_++;
  t.id = id;
  t.text = text;
  t.cancel = std::move(cancel);
  t.shown_at_ms = QDateTime::currentMSecsSinceEpoch() + show_after_ms;
  tasks_.push_back(std::move(t));
  if (show_after_ms <= 0) {
    // May add tasks of its own (the decompression row): return this task's id, not back()'s,
    // or the caller ends the wrong row and this one stays forever.
    refreshActivity();
  }
  return id;
}

void BagNavigatorPanel::setTask(int id, const QString & text, int percent)
{
  for (auto & t : tasks_) {
    if (t.id == id) {
      t.text = text;
      t.percent = percent;
    }
  }
}

void BagNavigatorPanel::endTask(int id)
{
  if (id <= 0) {
    return;
  }
  for (auto it = tasks_.begin(); it != tasks_.end(); ++it) {
    if (it->id == id) {
      if (it->row) {
        it->row->deleteLater();
      }
      tasks_.erase(it);
      break;
    }
  }
  activity_box_->setVisible(
    std::any_of(tasks_.begin(), tasks_.end(), [](const ActivityTask & t) {return t.row;}));
}

void BagNavigatorPanel::refreshActivity()
{
  BAGNAV_PROFILE("panel.refreshActivity");
  // Decompression runs inside whichever task needed the bag first: show it on its own.
  {
    auto & pr = decompressProgress();
    bool active = false;
    QString text;
    int percent = -1;
    {
      std::lock_guard<std::mutex> l(pr.mutex);
      active = pr.active;
      if (active) {
        const qint64 written = QFileInfo(pr.out_file).size();
        const qint64 read = pr.in_done.load();
        text = QString("Decompressing %1%2: %3 written").arg(pr.bag)
          .arg(pr.count > 1 ? QString(" (file %1 of %2)").arg(pr.index).arg(pr.count) : "")
          .arg(fmtBytes(written));
        if (read > 0 && pr.in_size > 0) {  // xz reports how far it read
          percent = static_cast<int>(std::min<qint64>(100, read * 100 / pr.in_size));
        } else {
          text += QString(" (compressed %1)").arg(fmtBytes(pr.in_size));
        }
        text += ". Done once per bag; searching and playing wait for it.";
      }
    }
    if (active && !decompress_task_) {
      decompress_task_ = beginTask(text, {}, 1);  // >0: no recursion into this function
    }
    if (active) {
      setTask(decompress_task_, text, percent);
    } else if (decompress_task_) {
      endTask(decompress_task_);
      decompress_task_ = 0;
    }
  }
  if (search_task_ && search_done_) {
    const uint64_t n = search_done_->load();
    setTask(
      search_task_,
      QString("Searching: %1 of %2 messages read").arg(n).arg(search_total_),
      search_total_ ? static_cast<int>(std::min<uint64_t>(100, n * 100 / search_total_)) : -1);
  }
  if (latched_task_ && latched_done_) {
    const uint64_t n = latched_done_->load();
    setTask(
      latched_task_,
      QString("Caching latched topics (map, static TF): %1 of %2 messages").arg(n)
      .arg(latched_total_),
      latched_total_ ? static_cast<int>(std::min<uint64_t>(100, n * 100 / latched_total_)) : -1);
  }

  const qint64 now = QDateTime::currentMSecsSinceEpoch();
  bool any = false;
  for (auto & t : tasks_) {
    if (!t.row && now >= t.shown_at_ms) {
      t.row = new QWidget;
      auto * h = new QHBoxLayout(t.row);
      h->setContentsMargins(0, 0, 0, 0);
      t.bar = new QProgressBar;
      t.bar->setFixedWidth(80);
      t.bar->setMaximumHeight(14);
      t.bar->setTextVisible(false);
      h->addWidget(t.bar);
      t.label = new QLabel;
      t.label->setWordWrap(true);
      h->addWidget(t.label, 1);
      if (t.cancel) {
        auto * stop = new QToolButton;
        stop->setText("✕");
        stop->setAutoRaise(true);
        stop->setToolTip("Stop this");
        const int id = t.id;
        connect(stop, &QToolButton::clicked, this, [this, id]() {
            for (auto & x : tasks_) {
              if (x.id == id && x.cancel) {
                auto cancel = x.cancel;  // may end (erase) the task
                cancel();
                endTask(id);
                return;
              }
            }
          });
        h->addWidget(stop);
      }
      activity_box_->layout()->addWidget(t.row);
    }
    if (t.row) {
      any = true;
      t.label->setText(t.text);
      if (t.percent < 0) {
        t.bar->setRange(0, 0);  // busy
      } else {
        t.bar->setRange(0, 100);
        t.bar->setValue(t.percent);
      }
    }
  }
  activity_box_->setVisible(any);
}

namespace
{
enum class Severity { Info, Ok, Warn, Error };

// The panel's messages are written in a few fixed patterns; their wording says how serious
// they are, so callers need not.
Severity severityOf(const QString & t)
{
  static const QRegularExpression error(
    R"(^(Could not|Cannot|Seek failed|Rule \d+:)|failed|[Ee]rror)");
  static const QRegularExpression warn(
    R"(^(No |Nothing|Load a bag|Pick a bag folder first|Already|Player is already|History is full|)"
    R"(The cache is already|Go to:|Latched caching stopped|The bag is still|A bag is being|)"
    R"(Player start cancelled)|nothing played|Not in this bag|Stopped at)");
  static const QRegularExpression ok(
    R"(^(Player started|Loaded|Found|Copied|Latched topics re-sent|Bag loaded|Rule removed|)"
    R"(Navigator reset)|by one message\.$)");
  if (error.match(t).hasMatch()) {
    return Severity::Error;
  }
  if (warn.match(t).hasMatch()) {
    return Severity::Warn;
  }
  if (ok.match(t).hasMatch()) {
    return Severity::Ok;
  }
  return Severity::Info;
}
}  // namespace

void BagNavigatorPanel::setStatus(const QString & text)
{
  status_text_ = text;
  // Same message again (a retry, a repeated click): count it rather than flood the history.
  if (!status_history_.empty() && status_history_.back().text == text) {
    auto & e = status_history_.back();
    ++e.repeat;
    e.time = QDateTime::currentDateTime();
    RCLCPP_DEBUG(
      rclcpp::get_logger("rviz_bag_navigator.status"), "(x%d) %s", e.repeat,
      text.toStdString().c_str());
  } else {
    const Severity sev = severityOf(text);
    // Mirror the panel's status line into the ROS log so it lands next to RViz's own output.
    const auto logger = rclcpp::get_logger("rviz_bag_navigator.status");
    const std::string line = text.toStdString();
    switch (sev) {
      case Severity::Error: RCLCPP_ERROR(logger, "%s", line.c_str()); break;
      case Severity::Warn: RCLCPP_WARN(logger, "%s", line.c_str()); break;
      default: RCLCPP_INFO(logger, "%s", line.c_str()); break;
    }
    status_history_.push_back(
      StatusEntry{QDateTime::currentDateTime(), text, static_cast<int>(sev), 1});
    while (status_history_.size() > kStatusHistoryMax) {
      status_history_.pop_front();
    }
  }
  showStatus();
  refreshStatusHistory();
}

namespace
{
QIcon severityIcon(int sev, const QStyle * style)
{
  static const std::pair<const char *, QStyle::StandardPixmap> icons[] = {
    {"dialog-information", QStyle::SP_MessageBoxInformation},
    {"emblem-ok", QStyle::SP_DialogApplyButton},
    {"dialog-warning", QStyle::SP_MessageBoxWarning},
    {"dialog-error", QStyle::SP_MessageBoxCritical},
  };
  const auto & [theme, fallback] = icons[std::clamp(sev, 0, 3)];
  QIcon icon = QIcon::fromTheme(theme);
  return icon.isNull() ? style->standardIcon(fallback) : icon;
}

QString statusEntryLine(const BagNavigatorPanel::StatusEntry & e)
{
  static const char * names[] = {"info", "ok", "WARN", "ERROR"};
  QString line = e.time.toString("HH:mm:ss") + "  [" + names[std::clamp(e.sev, 0, 3)] + "]  " +
    e.text;
  if (e.repeat > 1) {
    line += QString("  (×%1)").arg(e.repeat);
  }
  return line;
}
}  // namespace

void BagNavigatorPanel::refreshStatusHistory()
{
  if (!status_history_btn_) {
    return;
  }
  int problems = 0;
  for (const auto & e : status_history_) {
    problems += e.sev >= static_cast<int>(Severity::Warn) ? 1 : 0;
  }
  status_history_btn_->setText(QString::number(status_history_.size()));
  // Hover: the last 5 in full, newest first.
  QStringList tip{"Status history (newest first, click for all " +
    QString::number(status_history_.size()) + "):"};
  int n = 0;
  for (auto it = status_history_.rbegin(); it != status_history_.rend() && n < 5; ++it, ++n) {
    tip << statusEntryLine(*it).toHtmlEscaped();
  }
  if (problems > 0) {
    tip.insert(1, QString("<b>%1 warning/error message(s)</b>").arg(problems));
  }
  status_history_btn_->setToolTip("<p style='white-space:pre-wrap'>" + tip.join("<br>") + "</p>");
  if (!status_history_list_) {
    return;
  }
  status_history_list_->clear();
  for (auto it = status_history_.rbegin(); it != status_history_.rend(); ++it) {
    auto * item = new QListWidgetItem(severityIcon(it->sev, style()), statusEntryLine(*it));
    item->setToolTip(it->text);
    if (it->sev == static_cast<int>(Severity::Error)) {
      item->setForeground(QColor(220, 50, 47));
    } else if (it->sev == static_cast<int>(Severity::Warn)) {
      item->setForeground(QColor(200, 130, 0));
    }
    status_history_list_->addItem(item);
  }
}

void BagNavigatorPanel::showStatusHistory()
{
  if (status_history_dlg_) {
    status_history_dlg_->raise();
    status_history_dlg_->activateWindow();
    return;
  }
  auto * dlg = new QDialog(this);
  dlg->setAttribute(Qt::WA_DeleteOnClose);
  dlg->setWindowTitle("Bag Navigator: status history");
  dlg->resize(720, 360);
  auto * lay = new QVBoxLayout(dlg);
  auto * hint = new QLabel(
    QString("Newest first, last %1 messages. Repeats are counted (×N). "
    "Select rows and Ctrl+C, or Copy all.").arg(kStatusHistoryMax));
  hint->setWordWrap(true);
  lay->addWidget(hint);
  status_history_list_ = new QListWidget;
  status_history_list_->setWordWrap(true);
  status_history_list_->setTextElideMode(Qt::ElideNone);
  status_history_list_->setSelectionMode(QAbstractItemView::ExtendedSelection);
  status_history_list_->setAlternatingRowColors(true);
  lay->addWidget(status_history_list_, 1);
  auto * row = new QHBoxLayout;
  auto * copy_sel = new QPushButton("Copy selected");
  auto * copy_all = new QPushButton("Copy all");
  auto * clear = new QPushButton("Clear");
  auto * close = new QPushButton("Close");
  row->addWidget(copy_sel);
  row->addWidget(copy_all);
  row->addWidget(clear);
  row->addStretch(1);
  row->addWidget(close);
  lay->addLayout(row);
  auto copyRows = [this](bool selected_only) {
      QStringList lines;
      for (int i = 0; i < status_history_list_->count(); ++i) {
        auto * item = status_history_list_->item(i);
        if (!selected_only || item->isSelected()) {
          lines << item->text();
        }
      }
      QApplication::clipboard()->setText(lines.join('\n'));
    };
  connect(copy_sel, &QPushButton::clicked, dlg, [copyRows]() {copyRows(true);});
  connect(copy_all, &QPushButton::clicked, dlg, [copyRows]() {copyRows(false);});
  auto * shortcut = new QAction(dlg);
  shortcut->setShortcut(QKeySequence::Copy);
  dlg->addAction(shortcut);
  connect(shortcut, &QAction::triggered, dlg, [copyRows]() {copyRows(true);});
  connect(clear, &QPushButton::clicked, dlg, [this]() {
      status_history_.clear();
      refreshStatusHistory();
    });
  connect(close, &QPushButton::clicked, dlg, &QDialog::close);
  connect(dlg, &QObject::destroyed, this, [this]() {status_history_list_ = nullptr;});
  status_history_dlg_ = dlg;
  refreshStatusHistory();
  dlg->show();
}

void BagNavigatorPanel::showStatus()
{
  const Severity sev = severityOf(status_text_);
  struct Look
  {
    const char * theme;
    QStyle::StandardPixmap fallback;
    const char * sheet;
  };
  static const Look looks[] = {
    {"dialog-information", QStyle::SP_MessageBoxInformation, ""},
    {"emblem-ok", QStyle::SP_DialogApplyButton,
      "#bagnavStatus { background: rgba(60, 160, 60, 40); border-left: 3px solid rgb(60, 160, 60); }"},
    {"dialog-warning", QStyle::SP_MessageBoxWarning,
      "#bagnavStatus { background: rgba(230, 160, 0, 55); border-left: 3px solid rgb(230, 160, 0); }"},
    {"dialog-error", QStyle::SP_MessageBoxCritical,
      "#bagnavStatus { background: rgba(220, 50, 47, 50); border-left: 3px solid rgb(220, 50, 47); }"},
  };
  const Look & look = looks[static_cast<int>(sev)];
  QIcon icon = QIcon::fromTheme(look.theme);
  if (icon.isNull()) {
    icon = style()->standardIcon(look.fallback);
  }
  status_icon_->setPixmap(icon.pixmap(16, 16));
  status_bar_->setStyleSheet(look.sheet);

  const int width = status_label_->contentsRect().width();
  const QString shown = width <= 0 ? status_text_ :
    status_label_->fontMetrics().elidedText(status_text_, Qt::ElideRight, width);
  status_label_->setText(shown);
  status_bar_->setToolTip(shown == status_text_ ? QString() : status_text_);
}

}  // namespace rviz_bag_navigator

PLUGINLIB_EXPORT_CLASS(rviz_bag_navigator::BagNavigatorPanel, rviz_common::Panel)
