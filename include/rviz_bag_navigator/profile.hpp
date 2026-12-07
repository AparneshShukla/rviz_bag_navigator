// SPDX-License-Identifier: Apache-2.0
#ifndef RVIZ_BAG_NAVIGATOR__PROFILE_HPP_
#define RVIZ_BAG_NAVIGATOR__PROFILE_HPP_

#include <QElapsedTimer>
#include <QtGlobal>

#include <cstdio>
#include <map>
#include <string>

namespace rviz_bag_navigator
{

// Time spent on the GUI thread, per named section, printed to stderr once a second.
// Off unless RViz runs with BAGNAV_PROFILE set; then each scope costs a few nanoseconds.
inline bool profileOn()
{
  static const bool on = qEnvironmentVariableIsSet("BAGNAV_PROFILE");
  return on;
}

inline void profileAdd(const char * name, qint64 ns)
{
  struct Stat {qint64 ns{0}; int calls{0}; qint64 max{0};};
  static std::map<std::string, Stat> stats;
  static QElapsedTimer since;
  if (!since.isValid()) {
    since.start();
  }
  auto & s = stats[name];
  s.ns += ns;
  ++s.calls;
  s.max = std::max(s.max, ns);
  if (since.elapsed() >= 1000) {
    std::fprintf(stderr, "[bagnav profile] per %lld ms:", static_cast<long long>(since.elapsed()));
    for (const auto & [n, st] : stats) {
      std::fprintf(
        stderr, "  %s=%.1fms/%d(max %.1f)", n.c_str(), st.ns / 1e6, st.calls, st.max / 1e6);
    }
    std::fprintf(stderr, "\n");
    stats.clear();
    since.restart();
  }
}

class ProfileScope
{
public:
  explicit ProfileScope(const char * name)
  : name_(name)
  {
    if (profileOn()) {
      t_.start();
    }
  }
  ~ProfileScope()
  {
    if (profileOn()) {
      profileAdd(name_, t_.nsecsElapsed());
    }
  }

private:
  const char * name_;
  QElapsedTimer t_;
};

}  // namespace rviz_bag_navigator

#define BAGNAV_PROFILE_CONCAT2(a, b) a ## b
#define BAGNAV_PROFILE_CONCAT(a, b) BAGNAV_PROFILE_CONCAT2(a, b)
#define BAGNAV_PROFILE(name) \
  ::rviz_bag_navigator::ProfileScope BAGNAV_PROFILE_CONCAT(bagnav_prof_, __LINE__)(name)

#endif  // RVIZ_BAG_NAVIGATOR__PROFILE_HPP_
