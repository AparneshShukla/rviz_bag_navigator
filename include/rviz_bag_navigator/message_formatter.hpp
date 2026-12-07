// SPDX-License-Identifier: Apache-2.0
#ifndef RVIZ_BAG_NAVIGATOR__MESSAGE_FORMATTER_HPP_
#define RVIZ_BAG_NAVIGATOR__MESSAGE_FORMATTER_HPP_

#include <memory>
#include <string>

#include <rclcpp/serialized_message.hpp>
#include <rcpputils/shared_library.hpp>
#include <rosidl_runtime_c/message_type_support_struct.h>

namespace rviz_bag_navigator
{

/// Turns a serialized message of any type into readable YAML-like text, e.g.
///   header:
///     frame_id: "map"
///   data: [1, 2, 3, ... (640 items)]
/// Uses the type's introspection support, so the message package must be sourced.
/// Not thread-safe: use one instance per thread.
class MessageFormatter
{
public:
  /// Throws std::runtime_error when the type support cannot be loaded.
  explicit MessageFormatter(const std::string & type);

  /// Multi-line text. Arrays longer than `max_array` items are cut.
  std::string format(const rclcpp::SerializedMessage & msg, size_t max_array = 16) const;

  /// Collapse multi-line text into one line ("a: 1 b: 2").
  static std::string oneLine(const std::string & text);

  /// Text with time fields (sec/nanosec lines) removed, for "has the content changed?" checks.
  static std::string withoutStamps(const std::string & text);

  const std::string & type() const {return type_;}

private:
  std::string type_;
  std::shared_ptr<rcpputils::SharedLibrary> ts_lib_;
  std::shared_ptr<rcpputils::SharedLibrary> intro_lib_;
  const rosidl_message_type_support_t * ts_{nullptr};
  const rosidl_message_type_support_t * intro_ts_{nullptr};
};

}  // namespace rviz_bag_navigator

#endif  // RVIZ_BAG_NAVIGATOR__MESSAGE_FORMATTER_HPP_
