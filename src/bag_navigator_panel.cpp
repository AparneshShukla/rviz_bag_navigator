// SPDX-License-Identifier: Apache-2.0
#include "rviz_bag_navigator/bag_navigator_panel.hpp"

#include <QApplication>
#include <QCheckBox>
#include <QColorDialog>
#include <QComboBox>
#include <QCryptographicHash>
#include <QDateTime>
#include <QDockWidget>
#include <QEvent>
#include <QDir>
#include <QDirIterator>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMainWindow>
#include <QMenu>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPainter>
#include <QPlainTextEdit>
#include <QProcess>
#include <QPushButton>
#include <QScrollArea>
#include <QSettings>
#include <QSignalBlocker>
#include <QSlider>
#include <QSplitter>
#include <QStorageInfo>
#include <QStyle>
#include <QStyleOptionSlider>
#include <QTableWidget>
#include <QTextStream>
#include <QTimer>
#include <QToolButton>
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
#include <fstream>
#include <iterator>
#include <limits>
#include <mutex>
#include <regex>
#include <set>
#include <thread>
#include <utility>

#include <lzma.h>

#include <pluginlib/class_list_macros.hpp>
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
constexpr int kMaxHitText = 8000;      // characters kept per hit for the detail view
constexpr size_t kSearchArrayItems = 64;
constexpr size_t kWatchArrayItems = 16;

// Rule table columns
enum RuleCol { kColOn = 0, kColColor, kColTopic, kColPattern, kColRegex, kColChanges, kColDel };
// Watch table columns
enum WatchCol { kWTopic = 0, kWTime, kWAge, kWCount, kWValue };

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
    ready = ready && have.exists() && have.lastModified() >= item.src.lastModified();
    items.push_back(item);
  }
  if (ready) {
    registerCache(cache);
    markCacheUsed(cache);
    return cache.toStdString();
  }

  QFile::remove(out.filePath("metadata.yaml"));  // the copy is not valid until this is back
  QDir tmp(out.filePath("tmp"));
  tmp.removeRecursively();
  if (!QDir().mkpath(tmp.path())) {
    throw std::runtime_error("cannot write to " + cache.toStdString());
  }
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

QColor lightBackground(const QColor & c)
{
  QColor bg = c;
  bg.setAlpha(45);
  return bg;
}
#ifdef Q_OS_LINUX
// Runs in the freshly forked player, before exec: ask the kernel to stop the player when
// RViz dies for any reason (crash, kill -9), so no orphaned `ros2 bag play` is left behind.
void dieWithParent(pid_t parent)
{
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
};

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
        found.push_back({pid, args.mid(i).join(' ')});
        break;
      }
    }
  }
#else
  (void)except_pid;
#endif
  return found;
}
}  // namespace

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
  auto * root = new QVBoxLayout(this);

  // --- bag
  auto * bag_row = new QHBoxLayout;
  bag_row->addWidget(new QLabel("Bag"));
  bag_edit_ = new QLineEdit;
  bag_edit_->setPlaceholderText("bag folder (contains metadata.yaml)");
  bag_row->addWidget(bag_edit_, 1);
  auto * browse_btn = new QPushButton("Browse");
  bag_row->addWidget(browse_btn);
  auto * reset_btn = new QPushButton("Reset");
  reset_btn->setToolTip("Stop the player and clear the navigator, to start fresh with another bag");
  bag_row->addWidget(reset_btn);
  root->addLayout(bag_row);

  // --- player
  auto * player_row = new QHBoxLayout;
  auto * start_btn = new QPushButton("Start player");
  auto * stop_btn = new QPushButton("Stop player");
  loop_check_ = new QCheckBox("Loop");
  loop_check_->setChecked(true);
  player_row->addWidget(start_btn);
  player_row->addWidget(stop_btn);
  player_row->addWidget(loop_check_);
  player_row->addStretch();
  player_row->addWidget(new QLabel("Player node"));
  player_node_edit_ = new QLineEdit;
  player_node_edit_->setPlaceholderText("auto-detect");
  player_node_edit_->setToolTip(
    "Node created by `ros2 bag play` (default /rosbag2_player). Leave empty to detect it "
    "automatically; set it only if you run several players.");
  player_node_edit_->setMaximumWidth(150);
  player_row->addWidget(player_node_edit_);
  root->addLayout(player_row);

  player_label_ = new QLabel("Player: not running");
  root->addWidget(player_label_);

  // --- playback
  playback_box_ = new QGroupBox("Playback");
  auto * cl = new QVBoxLayout(playback_box_);
  auto * btn_row = new QHBoxLayout;
  play_btn_ = new QPushButton("Play / Pause");
  auto * step_back_btn = new QPushButton("◀ Step");
  step_back_btn->setToolTip(
    "Go back by the step size and publish one message. rosbag2 cannot play backwards, "
    "so this seeks back and steps forward once.");
  auto * step_btn = new QPushButton("Step ▶");
  step_btn->setToolTip("Publish the next message (while paused)");
  step_back_spin_ = new QDoubleSpinBox;
  step_back_spin_->setRange(0.01, 10.0);
  step_back_spin_->setSingleStep(0.05);
  step_back_spin_->setValue(0.10);
  step_back_spin_->setSuffix(" s");
  step_back_spin_->setToolTip("How far ◀ Step goes back");
  auto * back_btn = new QPushButton("-10 s");
  auto * fwd_btn = new QPushButton("+10 s");
  btn_row->addWidget(play_btn_);
  btn_row->addWidget(step_back_btn);
  btn_row->addWidget(step_back_spin_);
  btn_row->addWidget(step_btn);
  btn_row->addWidget(back_btn);
  btn_row->addWidget(fwd_btn);
  btn_row->addWidget(new QLabel("Rate"));
  rate_spin_ = new QDoubleSpinBox;
  rate_spin_->setRange(0.05, 20.0);
  rate_spin_->setSingleStep(0.25);
  rate_spin_->setValue(1.0);
  btn_row->addWidget(rate_spin_);
  btn_row->addStretch();
  btn_row->addWidget(new QLabel("Go to"));
  goto_edit_ = new QLineEdit;
  goto_edit_->setPlaceholderText("mm:ss");
  goto_edit_->setMaximumWidth(80);
  btn_row->addWidget(goto_edit_);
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
  playback_box_->setEnabled(false);
  root->addWidget(playback_box_);

  section_split_ = new QSplitter(Qt::Vertical);
  section_split_->setChildrenCollapsible(false);
  // Scrolls instead of being cut off when the open sections need more height than RViz gives.
  auto * section_scroll = new QScrollArea;
  section_scroll->setWidget(section_split_);
  section_scroll->setWidgetResizable(true);
  section_scroll->setFrameShape(QFrame::NoFrame);
  section_scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  root->addWidget(section_scroll, 1);

  // --- Recent bags
  auto * recent_tab = new QWidget;
  auto * rl = new QVBoxLayout(recent_tab);
  recent_list_ = new QListWidget;
  recent_list_->setToolTip("Double-click (or Enter) to open a bag");
  recent_list_->setMinimumHeight(50);
  rl->addWidget(recent_list_, 1);
  auto * rrow = new QHBoxLayout;
  auto * recent_open_btn = new QPushButton("Open");
  auto * recent_remove_btn = new QPushButton("Remove");
  auto * recent_clear_btn = new QPushButton("Clear all");
  rrow->addWidget(recent_open_btn);
  rrow->addStretch(1);
  rrow->addWidget(recent_remove_btn);
  rrow->addWidget(recent_clear_btn);
  rl->addLayout(rrow);
  // Uncompressed copies of compressed bags, kept so the next open is instant.
  auto * crow = new QHBoxLayout;
  cache_label_ = new QLabel;  // text and tooltip: refreshCacheInfo()
  cache_limit_spin_ = new QDoubleSpinBox;
  cache_limit_spin_->setRange(1, 10000);
  cache_limit_spin_->setDecimals(0);
  cache_limit_spin_->setSuffix(" GB");
  cache_limit_spin_->setValue(cacheLimitGb());
  cache_limit_spin_->setToolTip(
    "When a new copy is made, the least recently used other copies are deleted\n"
    "until all of them fit in this size. Copies in use are never deleted.");
  auto * cache_clear_btn = new QPushButton("Clear cache");
  cache_clear_btn->setToolTip("Delete all decompressed copies that are not in use");
  crow->addWidget(cache_label_);
  crow->addStretch(1);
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
  connect(recent_list_, &QListWidget::itemActivated, this, open_recent);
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
  auto * search_tab = new QWidget;
  auto * sl = new QVBoxLayout(search_tab);
  auto * srow = new QHBoxLayout;
  auto * add_rule_btn = new QPushButton("+ Rule");
  case_check_ = new QCheckBox("Case sensitive");
  search_btn_ = new QPushButton("Search bag");
  search_btn_->setToolTip("Reads the bag file; the player is not needed");
  srow->addWidget(add_rule_btn);
  srow->addWidget(case_check_);
  srow->addStretch();
  srow->addWidget(search_btn_);
  sl->addLayout(srow);

  rules_table_ = new QTableWidget(0, 7);
  rules_table_->setHorizontalHeaderLabels({"On", "Colour", "Topic", "Find", "Regex", "Changes", ""});
  rules_table_->horizontalHeaderItem(kColPattern)->setToolTip(
    "Terms separated by ';' must all match (AND). Prefix '!' = must NOT match.\n"
    "Examples:  lost      lost; zone_2      lost; !recovered\n"
    "Tick Regex to use regular expressions, e.g.  data: \"(lost|error)\"\n"
    "For OR, add another rule for the same topic. Empty = every message.");
  rules_table_->horizontalHeaderItem(kColChanges)->setToolTip(
    "Only messages whose content differs from the previous one on that topic "
    "(timestamps ignored)");
  rules_table_->horizontalHeader()->setSectionResizeMode(kColTopic, QHeaderView::Stretch);
  rules_table_->horizontalHeader()->setSectionResizeMode(kColPattern, QHeaderView::Stretch);
  for (int c : {kColOn, kColColor, kColRegex, kColChanges, kColDel}) {
    rules_table_->horizontalHeader()->setSectionResizeMode(c, QHeaderView::ResizeToContents);
  }
  rules_table_->verticalHeader()->setVisible(false);
  rules_table_->setMinimumHeight(90);
  sl->addWidget(rules_table_);

  auto * nav_row = new QHBoxLayout;
  auto * prev_btn = new QPushButton("< Prev hit");
  auto * next_btn = new QPushButton("Next hit >");
  nav_row->addWidget(prev_btn);
  nav_row->addWidget(next_btn);
  nav_row->addStretch();
  nav_row->addWidget(new QLabel("Jump before (s)"));
  preroll_spin_ = new QDoubleSpinBox;
  preroll_spin_->setRange(0.0, 60.0);
  preroll_spin_->setValue(2.0);
  nav_row->addWidget(preroll_spin_);
  sl->addLayout(nav_row);

  auto * search_split = new QSplitter(Qt::Vertical);
  results_tree_ = new QTreeWidget;
  results_tree_->setHeaderLabels({"Time", "Topic", "Match"});
  results_tree_->setRootIsDecorated(false);
  results_tree_->setUniformRowHeights(true);
  result_detail_ = new QPlainTextEdit;
  result_detail_->setReadOnly(true);
  result_detail_->setPlaceholderText("Select a hit to see the whole message");
  search_split->addWidget(results_tree_);
  search_split->addWidget(result_detail_);
  search_split->setStretchFactor(0, 3);
  search_split->setStretchFactor(1, 2);
  sl->addWidget(search_split, 1);
  addSection(search_tab, "Search");

  // --- Watch tab
  auto * watch_tab = new QWidget;
  auto * wl = new QVBoxLayout(watch_tab);
  auto * wrow = new QHBoxLayout;
  watch_combo_ = new QComboBox;
  watch_combo_->setEditable(true);
  watch_combo_->setToolTip("Topics from the bag and live topics; you can also type a name");
  auto * add_watch_btn = new QPushButton("Add");
  auto * remove_watch_btn = new QPushButton("Remove");
  wrow->addWidget(watch_combo_, 1);
  wrow->addWidget(add_watch_btn);
  wrow->addWidget(remove_watch_btn);
  wl->addLayout(wrow);
  follow_seek_check_ = new QCheckBox("Follow seeks");
  follow_seek_check_->setChecked(true);
  follow_seek_check_->setToolTip(
    "When you jump in the bag (slider, -10 s / +10 s, Go to, step back, search hits), "
    "show each topic's last value before the new position, read from the bag.\n"
    "Untick to keep the last value received live until the topic publishes again.");
  wl->addWidget(follow_seek_check_);
  auto * watch_split = new QSplitter(Qt::Vertical);
  watch_table_ = new QTableWidget(0, 5);
  watch_table_->setHorizontalHeaderLabels({"Topic", "Bag time", "Age (s)", "Msgs", "Latest value"});
  watch_table_->horizontalHeader()->setSectionResizeMode(kWValue, QHeaderView::Stretch);
  watch_table_->verticalHeader()->setVisible(false);
  watch_table_->setSelectionBehavior(QAbstractItemView::SelectRows);
  watch_table_->setSelectionMode(QAbstractItemView::SingleSelection);
  watch_table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  watch_detail_ = new QPlainTextEdit;
  watch_detail_->setReadOnly(true);
  watch_detail_->setPlaceholderText("Select a topic to see its whole latest message");
  watch_split->addWidget(watch_table_);
  watch_split->addWidget(watch_detail_);
  watch_split->setStretchFactor(0, 3);
  watch_split->setStretchFactor(1, 2);
  wl->addWidget(watch_split, 1);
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
  ll->addWidget(latched_help);
  latched_list_ = new QListWidget;
  ll->addWidget(latched_list_, 1);
  auto * resend_btn = new QPushButton("Re-send now");
  ll->addWidget(resend_btn);
  addSection(latched_tab, "Latched");

  status_label_ = new QLabel("Pick a bag folder, then Start player.");
  status_label_->setWordWrap(true);
  root->addWidget(status_label_);

  // --- signals: bag / player / playback
  connect(browse_btn, &QPushButton::clicked, this, &BagNavigatorPanel::onBrowse);
  connect(reset_btn, &QPushButton::clicked, this, &BagNavigatorPanel::onReset);
  connect(bag_edit_, &QLineEdit::returnPressed, this, [this]() {loadBag(bag_edit_->text());});
  connect(start_btn, &QPushButton::clicked, this, &BagNavigatorPanel::onStartPlayer);
  connect(stop_btn, &QPushButton::clicked, this, &BagNavigatorPanel::onStopPlayer);
  connect(player_node_edit_, &QLineEdit::editingFinished, this, [this]() {discoverPlayer();});
  connect(play_btn_, &QPushButton::clicked, this, &BagNavigatorPanel::onTogglePause);
  connect(step_btn, &QPushButton::clicked, this, &BagNavigatorPanel::onStep);
  connect(step_back_btn, &QPushButton::clicked, this, &BagNavigatorPanel::onStepBack);
  connect(back_btn, &QPushButton::clicked, this, [this]() {
      const double c = currentOffset();
      if (std::isfinite(c)) {seekOffset(c - 10.0);}
    });
  connect(fwd_btn, &QPushButton::clicked, this, [this]() {
      const double c = currentOffset();
      if (std::isfinite(c)) {seekOffset(c + 10.0);}
    });
  connect(rate_spin_, &QDoubleSpinBox::editingFinished, this, &BagNavigatorPanel::onRateChanged);
  connect(goto_edit_, &QLineEdit::returnPressed, this, &BagNavigatorPanel::onGoTo);
  connect(slider_, &QSlider::sliderReleased, this, &BagNavigatorPanel::onSliderReleased);
  connect(slider_, &QSlider::sliderMoved, this, &BagNavigatorPanel::onSliderMoved);
  connect(strip_, &EventStrip::clicked, this, [this](int ms) {seekOffset(ms / 1000.0);});
  // search
  connect(add_rule_btn, &QPushButton::clicked, this, &BagNavigatorPanel::onAddRule);
  connect(case_check_, &QCheckBox::toggled, this, &BagNavigatorPanel::onRulesChanged);
  connect(search_btn_, &QPushButton::clicked, this, &BagNavigatorPanel::onSearch);
  connect(rules_table_, &QTableWidget::itemChanged, this, &BagNavigatorPanel::onRulesChanged);
  connect(
    results_tree_, &QTreeWidget::itemSelectionChanged, this,
    &BagNavigatorPanel::onResultSelected);
  connect(
    results_tree_, &QTreeWidget::itemDoubleClicked, this,
    &BagNavigatorPanel::onResultActivated);
  connect(prev_btn, &QPushButton::clicked, this, &BagNavigatorPanel::onPrevHit);
  connect(next_btn, &QPushButton::clicked, this, &BagNavigatorPanel::onNextHit);
  // watch
  connect(add_watch_btn, &QPushButton::clicked, this, &BagNavigatorPanel::onAddWatch);
  connect(watch_combo_->lineEdit(), &QLineEdit::returnPressed, this, &BagNavigatorPanel::onAddWatch);
  connect(remove_watch_btn, &QPushButton::clicked, this, &BagNavigatorPanel::onRemoveWatch);
  connect(
    watch_table_, &QTableWidget::itemSelectionChanged, this,
    &BagNavigatorPanel::onWatchSelected);
  // latched
  connect(
    latched_list_, &QListWidget::itemChanged, this,
    &BagNavigatorPanel::onLatchedItemChanged);
  connect(resend_btn, &QPushButton::clicked, this, &BagNavigatorPanel::onResendLatched);

  tick_timer_ = new QTimer(this);
  connect(tick_timer_, &QTimer::timeout, this, &BagNavigatorPanel::onTick);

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
  watches_.clear();  // drop subscriptions before anything else goes away
  stopOwnPlayer();
}

void BagNavigatorPanel::onInitialize()
{
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  auto clock = clock_;
  clock_sub_ = node_->create_subscription<rosgraph_msgs::msg::Clock>(
    "/clock", rclcpp::QoS(1).best_effort(),
    [clock](rosgraph_msgs::msg::Clock::ConstSharedPtr msg) {
      clock->store(static_cast<int64_t>(msg->clock.sec) * kNs + msg->clock.nanosec);
    });
  setPlayerBase("/rosbag2_player");
  discoverPlayer();
  // watches restored from the config before the node existed
  std::vector<std::string> pending;
  for (const auto & w : watches_) {
    if (!w.sub) {
      pending.push_back(w.topic);
    }
  }
  watches_.clear();
  watch_table_->setRowCount(0);
  for (const auto & t : pending) {
    addWatch(t);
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
}

// ================================================================ closing / reopening
std::vector<BagNavigatorPanel *> & BagNavigatorPanel::instances()
{
  static std::vector<BagNavigatorPanel *> all;  // GUI thread only
  return all;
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
  section_boxes_[index]->setMaximumHeight(open ? QWIDGETSIZE_MAX : head->sizeHint().height());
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
  auto * d = new QDockWidget(getName().isEmpty() ? title : title + " - " + getName(), main);
  // Stable name: RViz saves and restores dock positions by object name.
  d->setObjectName(getName() + "/" + title);
  setSectionOpen(index, true);
  d->setWidget(section_bodies_[index]);
  section_boxes_[index]->hide();
  main->addDockWidget(Qt::RightDockWidgetArea, d);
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
  config.mapSetValue("PoppedSectionNames", popped.join(','));
  config.mapSetValue(
    "SectionLayout", QString::fromLatin1(section_split_->saveState().toBase64()));

  rviz_common::Config rules = config.mapMakeChild("Rules");
  for (const auto & r : currentRules()) {
    rviz_common::Config c = rules.listAppendNew();
    c.mapSetValue("Enabled", r.enabled);
    c.mapSetValue("Topic", QString::fromStdString(r.topic));
    c.mapSetValue("Pattern", r.pattern);
    c.mapSetValue("Regex", r.regex);
    c.mapSetValue("OnlyChanges", r.only_changes);
    c.mapSetValue("Color", r.color.name());
  }
  rviz_common::Config watch = config.mapMakeChild("Watch");
  for (const auto & w : watches_) {
    watch.listAppendNew().setValue(QString::fromStdString(w.topic));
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
  if (config.mapGetBool("WatchFollowSeeks", &b)) {
    follow_seek_check_->setChecked(b);
  }
  if (config.mapGetString("SectionLayout", &s)) {
    section_split_->restoreState(QByteArray::fromBase64(s.toLatin1()));
  }
  if (config.mapGetString("OpenSectionNames", &s)) {
    const QStringList open = s.split(',', Qt::SkipEmptyParts);
    for (int i = 0; i < static_cast<int>(section_titles_.size()); ++i) {
      setSectionOpen(i, open.contains(section_titles_[i]));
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

  const rviz_common::Config rules = config.mapGetChild("Rules");
  if (rules.isValid() && rules.listLength() > 0) {
    rules_table_->setRowCount(0);
    for (int i = 0; i < rules.listLength(); ++i) {
      const rviz_common::Config c = rules.listChildAt(i);
      SearchRule r;
      QString topic, color;
      c.mapGetBool("Enabled", &r.enabled);
      c.mapGetString("Topic", &topic);
      c.mapGetString("Pattern", &r.pattern);
      c.mapGetBool("Regex", &r.regex);
      c.mapGetBool("OnlyChanges", &r.only_changes);
      c.mapGetString("Color", &color);
      r.topic = topic.toStdString();
      r.color = QColor(color).isValid() ? QColor(color) : ruleColor(i);
      addRuleRow(r);
    }
    onRulesChanged();
  }

  const rviz_common::Config watch = config.mapGetChild("Watch");
  for (int i = 0; watch.isValid() && i < watch.listLength(); ++i) {
    const std::string topic = watch.listChildAt(i).getValue().toString().toStdString();
    if (node_) {
      addWatch(topic);
    } else {
      // remember it; subscribed in onInitialize()
      watches_.push_back(WatchEntry{topic, "", nullptr, nullptr, -1, {}});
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
  bag_path_.clear();
  storage_id_.clear();
  start_ns_ = 0;
  duration_s_ = 0.0;
  topic_types_.clear();
  latched_.clear();   // also destroys our latched publishers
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
  result_detail_->clear();
  strip_->setLanes({});
  slider_->setRange(0, 0);
  time_label_->setText("--:-- / --:--");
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

  std::set<std::string> latched_by_qos;
  for (const auto & t : md.topics_with_message_count) {
    const auto & tm = t.topic_metadata;
    topic_types_[tm.name] = tm.type;
    if (isTransientLocal(tm.offered_qos_profiles)) {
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
  time_label_->setText("--:-- / " + fmtTime(duration_s_));
  refreshTopicCombos();
  setStatus(
    QString("Bag loaded: %1 long, %2 topics. Press Start player, or Search bag.")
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
    auto * item = new QListWidgetItem(
      info.fileName() + "    " + info.dir().dirName() + (there ? "" : "    (not found)"));
    item->setData(Qt::UserRole, path);
    item->setToolTip(path);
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
  for (int r = 0; r < rules_table_->rowCount(); ++r) {
    auto * combo = qobject_cast<QComboBox *>(rules_table_->cellWidget(r, kColTopic));
    if (!combo) {
      continue;
    }
    const QString cur = combo->currentText();
    const QSignalBlocker block(combo);
    combo->clear();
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
  player_base_ = base;
  paused_.store(-1);
  if (!node_) {
    return;
  }
  const std::string b = base.toStdString();
  seek_client_ = node_->create_client<rosbag2_interfaces::srv::Seek>(b + "/seek");
  rate_client_ = node_->create_client<rosbag2_interfaces::srv::SetRate>(b + "/set_rate");
  toggle_client_ =
    node_->create_client<rosbag2_interfaces::srv::TogglePaused>(b + "/toggle_paused");
  next_client_ = node_->create_client<rosbag2_interfaces::srv::PlayNext>(b + "/play_next");
  paused_client_ = node_->create_client<rosbag2_interfaces::srv::IsPaused>(b + "/is_paused");
}

void BagNavigatorPanel::discoverPlayer()
{
  if (!node_) {
    return;
  }
  const QString manual = player_node_edit_->text().trimmed();
  if (!manual.isEmpty()) {
    const QString base = manual.startsWith('/') ? manual : "/" + manual;
    if (base != player_base_) {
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
  if (bag_path_.isEmpty() && !loadBag(bag_edit_->text())) {
    return;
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
  // A file-compressed bag is played from its uncompressed copy (made here if not there yet).
  QString play_path = bag_path_;
  setStatus("Preparing the bag (a compressed bag is decompressed once, this can take a while) ...");
  status_label_->repaint();
  QApplication::setOverrideCursor(Qt::WaitCursor);
  try {
    play_path = QString::fromStdString(playableUri(bag_path_.toStdString()));
    QApplication::restoreOverrideCursor();
  } catch (const std::exception & e) {
    QApplication::restoreOverrideCursor();
    setStatus(QString("Could not decompress the bag: %1").arg(e.what()));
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
  if (!player_->waitForStarted(5000)) {
    setStatus("Could not start `ros2 bag play`. Is ROS sourced in the shell that started RViz?");
    return;
  }
  setStatus("Player started: ros2 " + args.join(' '));
}

void BagNavigatorPanel::onStopPlayer()
{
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
  ::kill(static_cast<pid_t>(player_->processId()), SIGINT);  // clean shutdown like Ctrl+C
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
      ::kill(static_cast<pid_t>(p.pid), sig);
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

  std::thread([this, alive, gen, names, uri, storage]() {
      std::map<std::string, std::vector<CachedMsg>> cache;
      std::set<std::string> truncated;
      QString error;
      try {
        auto reader = openReader(uri, storage);
        rosbag2_storage::StorageFilter filter;
        filter.topics = names;
        reader->set_filter(filter);
        size_t total = 0;
        while (reader->has_next() && alive->load()) {
          auto m = reader->read_next();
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
        }, Qt::QueuedConnection);
    }).detach();
}

void BagNavigatorPanel::republishLatched(int64_t up_to_ns)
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
    } catch (const std::exception & e) {
      setStatus(QString("Could not re-send %1: %2").arg(QString::fromStdString(lt.name), e.what()));
    }
  }
  (void)sent;
}

void BagNavigatorPanel::scheduleRepublish(int64_t up_to_ns)
{
  // After RViz has noticed a time jump and reset its displays, then once more as a safety net.
  // A newer seek cancels both.
  const uint64_t gen = ++seek_gen_;
  for (int delay_ms : {300, 1200}) {
    QTimer::singleShot(
      delay_ms, this, [this, gen, up_to_ns]() {
        if (gen == seek_gen_) {
          republishLatched(up_to_ns);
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
  republishLatched(target);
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
  offset_s = std::clamp(offset_s, 0.0, duration_s_);
  const int64_t target = start_ns_ + static_cast<int64_t>(offset_s * kNs);
  if (sendSeek(target)) {
    scheduleRepublish(target);
    syncWatchesTo(target);
  }
}

void BagNavigatorPanel::onTogglePause()
{
  if (!callAsync(toggle_client_, std::make_shared<rosbag2_interfaces::srv::TogglePaused::Request>())) {
    setStatus("No player found. Start the player first.");
  }
}

void BagNavigatorPanel::onStep()
{
  if (!callAsync(next_client_, std::make_shared<rosbag2_interfaces::srv::PlayNext::Request>())) {
    setStatus("No player found. Start the player first.");
  }
}

void BagNavigatorPanel::onStepBack()
{
  const double cur = currentOffset();
  if (!std::isfinite(cur)) {
    setStatus("No bag time yet. Start the player first.");
    return;
  }
  seekOffset(cur - step_back_spin_->value());
  if (paused_.load() == 1) {
    // While paused a seek publishes nothing: publish one message so the displays update.
    QTimer::singleShot(150, this, [this]() {onStep();});
  }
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
  double t = 0.0;
  if (!parseTime(goto_edit_->text(), t)) {
    setStatus("Go to: use mm:ss (e.g. 8:30) or seconds.");
    return;
  }
  seekOffset(t);
}

void BagNavigatorPanel::onSliderReleased()
{
  seekOffset(slider_->value() / 1000.0);
}

void BagNavigatorPanel::onSliderMoved(int value)
{
  time_label_->setText(fmtTime(value / 1000.0) + " / " + fmtTime(duration_s_));
}

void BagNavigatorPanel::onTick()
{
  ++tick_count_;
  if (tick_count_ % 50 == 0) {  // a new decompressed copy may have appeared meanwhile
    refreshCacheInfo();
  }
  if (tick_count_ % 10 == 0) {  // once per second: find the player, ask if paused
    discoverPlayer();
    if (paused_client_ && paused_client_->service_is_ready()) {
      auto alive = alive_;
      paused_client_->async_send_request(
        std::make_shared<rosbag2_interfaces::srv::IsPaused::Request>(),
        [this, alive](rclcpp::Client<rosbag2_interfaces::srv::IsPaused>::SharedFuture f) {
          if (!alive->load()) {
            return;
          }
          try {
            paused_.store(f.get()->paused ? 1 : 0);
          } catch (const std::exception &) {
            paused_.store(-1);
          }
        });
    }
  }
  if (tick_count_ % 2 == 0) {
    updateWatchTable();
  }

  const bool ready = playerReady();
  playback_box_->setEnabled(ready);
  if (ready) {
    const int p = paused_.load();
    player_label_->setText(
      "Player: " + player_base_ + (p == 1 ? "  (paused)" : p == 0 ? "  (playing)" : ""));
    play_btn_->setText(p == 1 ? "Play" : p == 0 ? "Pause" : "Play / Pause");
  } else {
    player_label_->setText("Player: not running");
  }

  if (slider_->isSliderDown()) {
    return;
  }
  const double off = currentOffset();
  if (!ready || !std::isfinite(off)) {
    time_label_->setText("--:-- / " + fmtTime(duration_s_));
    return;
  }
  const QSignalBlocker block(slider_);
  slider_->setValue(static_cast<int>(std::clamp(off, 0.0, duration_s_) * 1000.0));
  time_label_->setText(fmtTime(off) + " / " + fmtTime(duration_s_));
}

// ================================================================ search: rules table
void BagNavigatorPanel::onAddRule()
{
  SearchRule r;
  r.color = ruleColor(rules_table_->rowCount());
  if (rules_table_->rowCount() > 0) {
    // new rules default to the topic of the last one
    if (auto * c = qobject_cast<QComboBox *>(
        rules_table_->cellWidget(rules_table_->rowCount() - 1, kColTopic)))
    {
      r.topic = c->currentText().toStdString();
    }
  }
  addRuleRow(r);
}

void BagNavigatorPanel::addRuleRow(const SearchRule & rule)
{
  const QSignalBlocker block(rules_table_);
  const int row = rules_table_->rowCount();
  rules_table_->insertRow(row);

  auto makeCheck = [](bool on) {
      auto * item = new QTableWidgetItem;
      item->setFlags(Qt::ItemIsUserCheckable | Qt::ItemIsEnabled);
      item->setCheckState(on ? Qt::Checked : Qt::Unchecked);
      return item;
    };
  rules_table_->setItem(row, kColOn, makeCheck(rule.enabled));
  rules_table_->setItem(row, kColRegex, makeCheck(rule.regex));
  rules_table_->setItem(row, kColChanges, makeCheck(rule.only_changes));

  auto * color_btn = new QPushButton;
  color_btn->setFixedWidth(36);
  setButtonColor(color_btn, rule.color.isValid() ? rule.color : ruleColor(row));
  connect(
    color_btn, &QPushButton::clicked, this, [this, color_btn]() {
      const QColor c = QColorDialog::getColor(
        color_btn->property("color").value<QColor>(), this, "Rule colour");
      if (c.isValid()) {
        setButtonColor(color_btn, c);
        onRulesChanged();
      }
    });
  rules_table_->setCellWidget(row, kColColor, color_btn);

  auto * topic = new QComboBox;
  topic->setEditable(true);
  for (const auto & [name, type] : topic_types_) {
    topic->addItem(QString::fromStdString(name));
  }
  topic->setCurrentText(QString::fromStdString(rule.topic));
  connect(topic, &QComboBox::currentTextChanged, this, [this]() {onRulesChanged();});
  rules_table_->setCellWidget(row, kColTopic, topic);

  auto * pattern = new QLineEdit(rule.pattern);
  pattern->setPlaceholderText("text; more text; !not this");
  pattern->setToolTip(rules_table_->horizontalHeaderItem(kColPattern)->toolTip());
  connect(pattern, &QLineEdit::editingFinished, this, [this]() {onRulesChanged();});
  connect(pattern, &QLineEdit::returnPressed, this, [this]() {onSearch();});
  rules_table_->setCellWidget(row, kColPattern, pattern);

  auto * del = new QPushButton("✕");
  del->setFixedWidth(28);
  del->setToolTip("Remove rule");
  connect(
    del, &QPushButton::clicked, this, [this, del]() {
      const int r = ruleRowOf(del, kColDel);
      if (r >= 0) {
        rules_table_->removeRow(r);
        // hit indices refer to rule rows: results are stale now
        hits_.clear();
        refillResults();
        onRulesChanged();
        setStatus("Rule removed. Search again to refresh the results.");
      }
    });
  rules_table_->setCellWidget(row, kColDel, del);
}

int BagNavigatorPanel::ruleRowOf(QWidget * cell_widget, int column) const
{
  for (int r = 0; r < rules_table_->rowCount(); ++r) {
    if (rules_table_->cellWidget(r, column) == cell_widget) {
      return r;
    }
  }
  return -1;
}

std::vector<SearchRule> BagNavigatorPanel::currentRules() const
{
  std::vector<SearchRule> rules;
  for (int r = 0; r < rules_table_->rowCount(); ++r) {
    SearchRule rule;
    auto checked = [this, r](int col) {
        const auto * item = rules_table_->item(r, col);
        return item && item->checkState() == Qt::Checked;
      };
    rule.enabled = checked(kColOn);
    rule.regex = checked(kColRegex);
    rule.only_changes = checked(kColChanges);
    if (auto * b = qobject_cast<QPushButton *>(rules_table_->cellWidget(r, kColColor))) {
      rule.color = b->property("color").value<QColor>();
    }
    if (auto * c = qobject_cast<QComboBox *>(rules_table_->cellWidget(r, kColTopic))) {
      rule.topic = c->currentText().trimmed().toStdString();
    }
    if (auto * p = qobject_cast<QLineEdit *>(rules_table_->cellWidget(r, kColPattern))) {
      rule.pattern = p->text();
    }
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
void BagNavigatorPanel::onSearch()
{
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
    if (!topic_types_.count(r.topic)) {
      skipped << QString::fromStdString(r.topic);
      continue;
    }
    RuleMatcher m(r, cs);
    if (!m.valid()) {
      setStatus(QString("Rule %1: %2").arg(i + 1).arg(m.error()));
      return;
    }
    matchers.emplace_back(static_cast<int>(i), m);
    if (!types.count(r.topic)) {
      topics.push_back(r.topic);
      types[r.topic] = topic_types_[r.topic];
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
  searching_ = true;
  search_btn_->setEnabled(false);
  setStatus(QString("Searching %1 topic(s) ...").arg(topics.size()));

  const std::string uri = bag_path_.toStdString();
  const std::string storage = storage_id_;
  const int64_t start = start_ns_;
  const uint64_t gen = load_gen_;
  auto alive = alive_;
  auto cancel = search_cancel_;
  QString note = skipped.isEmpty() ? QString() :
    " Not in this bag: " + skipped.join(", ") + ".";

  std::thread([this, alive, cancel, gen, uri, storage, start, topics, types, rules, matchers,
    note]() mutable {
      std::vector<SearchHit> hits;
      std::map<std::string, std::unique_ptr<MessageFormatter>> fmts;
      std::map<std::string, std::string> previous;  // last content per topic (no stamps)
      std::set<std::string> bad_types;
      try {
        auto reader = openReader(uri, storage);
        rosbag2_storage::StorageFilter filter;
        filter.topics = topics;
        reader->set_filter(filter);
        while (reader->has_next() && !cancel->load() && hits.size() < kMaxHits) {
          auto m = reader->read_next();
          const std::string & topic = m->topic_name;
          auto & fmt = fmts[topic];
          if (!fmt) {
            try {
              fmt = std::make_unique<MessageFormatter>(types[topic]);
            } catch (const std::exception &) {
              bad_types.insert(types[topic]);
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
            if (r.topic != topic || (r.only_changes && !changed)) {
              continue;
            }
            if (matcher.matches(qtext)) {
              hits.push_back(
                {off, idx, QString::fromStdString(topic), matcher.snippet(qtext),
                  qtext.left(kMaxHitText)});
            }
          }
        }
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
        qApp, [this, alive, cancel, gen, hits = std::move(hits), note]() mutable {
          if (alive->load() && !cancel->load() && gen == load_gen_) {
            onSearchDone(std::move(hits), note);
          }
        }, Qt::QueuedConnection);
    }).detach();
}

void BagNavigatorPanel::onSearchDone(std::vector<SearchHit> hits, QString note)
{
  searching_ = false;
  search_btn_->setEnabled(true);
  hits_ = std::move(hits);
  refillResults();
  setStatus(QString("%1 hit(s). Double-click a hit or click the coloured strip to jump.%2")
    .arg(hits_.size()).arg(note));
}

void BagNavigatorPanel::refillResults()
{
  const auto rules = currentRules();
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
    auto * item = new QTreeWidgetItem({fmtTime(hit.offset_s), hit.topic, hit.snippet});
    item->setData(0, Qt::UserRole, hit.offset_s);
    item->setData(1, Qt::UserRole, static_cast<qulonglong>(h));
    item->setForeground(1, color);
    for (int c = 0; c < 3; ++c) {
      item->setBackground(c, lightBackground(color));
    }
    items << item;
    shown_offsets_.push_back(hit.offset_s);
    lanes[hit.rule].ms.push_back(static_cast<int>(hit.offset_s * 1000.0));
  }
  results_tree_->addTopLevelItems(items);
  results_tree_->resizeColumnToContents(0);
  results_tree_->resizeColumnToContents(1);
  std::sort(shown_offsets_.begin(), shown_offsets_.end());

  // only lanes of enabled rules that have hits
  std::vector<EventStrip::Lane> visible;
  for (size_t i = 0; i < lanes.size(); ++i) {
    if (rules[i].enabled && !lanes[i].ms.empty()) {
      visible.push_back(std::move(lanes[i]));
    }
  }
  strip_->setLanes(std::move(visible));
}

void BagNavigatorPanel::onResultSelected()
{
  const auto sel = results_tree_->selectedItems();
  if (sel.isEmpty()) {
    return;
  }
  const auto h = sel.front()->data(1, Qt::UserRole).toULongLong();
  if (h < hits_.size()) {
    result_detail_->setPlainText(hits_[h].full);
  }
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
  rclcpp::GenericSubscription::SharedPtr sub;
  try {
    // best effort + volatile is compatible with every publisher QoS
    sub = node_->create_generic_subscription(
      topic, type, rclcpp::QoS(rclcpp::KeepLast(1)).best_effort(),
      [data, clock](std::shared_ptr<rclcpp::SerializedMessage> msg) {
        std::lock_guard<std::mutex> lock(data->mutex);
        data->msg = std::move(msg);
        data->clock_ns = clock->load();
        ++data->count;
        data->fresh = true;
      });
  } catch (const std::exception & e) {
    setStatus(QString("Cannot subscribe to %1: %2").arg(QString::fromStdString(topic), e.what()));
    return;
  }
  watches_.push_back(WatchEntry{topic, type, sub, data, -1, {}});

  const int row = watch_table_->rowCount();
  watch_table_->insertRow(row);
  watch_table_->setItem(row, kWTopic, new QTableWidgetItem(QString::fromStdString(topic)));
  for (int c = kWTime; c <= kWValue; ++c) {
    watch_table_->setItem(row, c, new QTableWidgetItem(c == kWValue ? "(waiting)" : ""));
  }
  watch_table_->resizeColumnToContents(kWTopic);
}

void BagNavigatorPanel::onRemoveWatch()
{
  const int row = watch_table_->currentRow();
  if (row < 0 || row >= static_cast<int>(watches_.size())) {
    return;
  }
  watches_.erase(watches_.begin() + row);
  watch_table_->removeRow(row);
  watch_detail_->clear();
}

void BagNavigatorPanel::onWatchSelected()
{
  const int row = watch_table_->currentRow();
  if (row >= 0 && row < static_cast<int>(watches_.size())) {
    watch_detail_->setPlainText(watches_[row].full_text);
  }
}

void BagNavigatorPanel::updateWatchTable()
{
  const int64_t now = clock_->load();
  const int selected = watch_table_->currentRow();
  for (size_t i = 0; i < watches_.size(); ++i) {
    auto & w = watches_[i];
    if (!w.data) {
      continue;
    }
    const int row = static_cast<int>(i);
    std::shared_ptr<rclcpp::SerializedMessage> msg;
    uint64_t count = 0;
    {
      std::lock_guard<std::mutex> lock(w.data->mutex);
      count = w.data->count;
      if (w.data->fresh) {
        msg = w.data->msg;
        w.last_clock_ns = w.data->clock_ns;
        w.data->fresh = false;
      }
    }
    if (msg) {
      try {
        const std::string text = formatterFor(w.type)->format(*msg, kWatchArrayItems);
        w.full_text = QString::fromStdString(text);
      } catch (const std::exception & e) {
        w.full_text = QString("<%1>").arg(e.what());
      }
      const QString one = QString::fromStdString(MessageFormatter::oneLine(
          w.full_text.toStdString()));
      auto * value = watch_table_->item(row, kWValue);
      value->setText(one.left(300));
      value->setToolTip(w.full_text.left(3000));
      watch_table_->item(row, kWTime)->setText(
        (w.last_clock_ns >= 0 && start_ns_ > 0) ?
        fmtTime(static_cast<double>(w.last_clock_ns - start_ns_) / kNs) : QString("-"));
      watch_table_->item(row, kWCount)->setText(QString::number(count));

      // Highlight the row in the colour of the first enabled rule it matches.
      QColor bg;
      for (const auto & [rule, matcher] : watch_matchers_) {
        if (rule.topic == w.topic && matcher.matches(w.full_text)) {
          bg = lightBackground(rule.color);
          break;
        }
      }
      for (int c = kWTopic; c <= kWValue; ++c) {
        watch_table_->item(row, c)->setBackground(bg.isValid() ? QBrush(bg) : QBrush());
      }
      if (row == selected) {
        watch_detail_->setPlainText(w.full_text);
      }
    }
    // Age keeps growing while nothing arrives.
    if (w.last_clock_ns >= 0 && now >= 0) {
      watch_table_->item(row, kWAge)->setText(
        QString::number(std::max<double>(0.0, (now - w.last_clock_ns) / 1e9), 'f', 1));
    }
  }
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
  const std::string uri = bag_path_.toStdString();
  const std::string storage = storage_id_;
  const int64_t bag_start = start_ns_;

  std::thread([this, alive, gen, gen_now, topics, uri, storage, bag_start, target_ns]() {
      auto current = [&]() {return alive->load() && gen_now->load() == gen;};
      std::map<std::string, std::shared_ptr<rosbag2_storage::SerializedBagMessage>> found;
      QString error;
      try {
        auto reader = openReader(uri, storage);
        std::set<std::string> missing(topics.begin(), topics.end());
        // Read a short stretch before the target; widen it for topics not found yet.
        for (int64_t window = 2 * kNs; !missing.empty() && current(); window *= 4) {
          const int64_t from = std::max(bag_start, target_ns - window);
          rosbag2_storage::StorageFilter filter;
          filter.topics.assign(missing.begin(), missing.end());
          reader->set_filter(filter);
          reader->seek(from);
          while (reader->has_next() && current()) {
            auto m = reader->read_next();
            if (messageTime(*m, 0) > target_ns) {
              break;
            }
            found[m->topic_name] = m;
          }
          for (const auto & kv : found) {
            missing.erase(kv.first);
          }
          if (from <= bag_start) {
            break;  // searched from the start: these topics have nothing before the target
          }
        }
      } catch (const std::exception & e) {
        error = e.what();
      }
      if (!current()) {
        return;
      }
      QMetaObject::invokeMethod(
        qApp, [this, alive, gen, gen_now, topics, found = std::move(found), error]() {
          if (!alive->load() || gen_now->load() != gen) {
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
              w.data->msg = std::make_shared<rclcpp::SerializedMessage>(
                *it->second->serialized_data);
              w.data->clock_ns = messageTime(*it->second, 0);
              w.data->fresh = true;
              continue;
            }
            // Nothing on this topic yet at the new position.
            {
              std::lock_guard<std::mutex> lock(w.data->mutex);
              w.data->fresh = false;
            }
            const int row = static_cast<int>(i);
            w.last_clock_ns = -1;
            w.full_text.clear();
            watch_table_->item(row, kWValue)->setText("(no message yet at this point of the bag)");
            watch_table_->item(row, kWValue)->setToolTip({});
            watch_table_->item(row, kWTime)->setText("-");
            watch_table_->item(row, kWAge)->setText("");
            for (int c = kWTopic; c <= kWValue; ++c) {
              watch_table_->item(row, c)->setBackground(QBrush());
            }
            if (row == watch_table_->currentRow()) {
              watch_detail_->clear();
            }
          }
          updateWatchTable();
        }, Qt::QueuedConnection);
    }).detach();
}

void BagNavigatorPanel::setStatus(const QString & text)
{
  status_label_->setText(text);
}

}  // namespace rviz_bag_navigator

PLUGINLIB_EXPORT_CLASS(rviz_bag_navigator::BagNavigatorPanel, rviz_common::Panel)
