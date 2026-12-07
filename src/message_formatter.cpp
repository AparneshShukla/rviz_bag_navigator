// SPDX-License-Identifier: Apache-2.0
#include "rviz_bag_navigator/message_formatter.hpp"

#include <algorithm>
#include <cstddef>
#include <cstring>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>

#include <rclcpp/typesupport_helpers.hpp>
#if __has_include(<rclcpp/version.h>)
#include <rclcpp/version.h>
#endif
#include <rmw/rmw.h>
#include <rosidl_runtime_cpp/message_initialization.hpp>
#include <rosidl_typesupport_introspection_cpp/field_types.hpp>
#include <rosidl_typesupport_introspection_cpp/message_introspection.hpp>

namespace rviz_bag_navigator
{

namespace
{
namespace ti = rosidl_typesupport_introspection_cpp;

const rosidl_message_type_support_t * typeSupportHandle(
  const std::string & type, const std::string & identifier, rcpputils::SharedLibrary & lib)
{
#if defined(RCLCPP_VERSION_MAJOR) && RCLCPP_VERSION_MAJOR >= 28  // Jazzy and newer
  return rclcpp::get_message_typesupport_handle(type, identifier, lib);
#else
  return rclcpp::get_typesupport_handle(type, identifier, lib);
#endif
}

void indent(std::ostringstream & out, int level)
{
  for (int i = 0; i < level; ++i) {
    out << "  ";
  }
}

std::string quote(const std::string & s)
{
  std::string q = "\"";
  for (char c : s) {
    if (c == '"' || c == '\\') {
      q += '\\';
    }
    q += (c == '\n') ? ' ' : c;
  }
  return q + "\"";
}

// Write one primitive value stored at `p`.
void writePrimitive(std::ostringstream & out, uint8_t type_id, const void * p)
{
  switch (type_id) {
    case ti::ROS_TYPE_FLOAT: out << *static_cast<const float *>(p); break;
    case ti::ROS_TYPE_DOUBLE: out << *static_cast<const double *>(p); break;
    case ti::ROS_TYPE_LONG_DOUBLE: out << *static_cast<const long double *>(p); break;
    case ti::ROS_TYPE_CHAR: out << static_cast<int>(*static_cast<const char *>(p)); break;
    case ti::ROS_TYPE_BOOLEAN: out << (*static_cast<const bool *>(p) ? "true" : "false"); break;
    case ti::ROS_TYPE_OCTET:
    case ti::ROS_TYPE_UINT8: out << static_cast<unsigned>(*static_cast<const uint8_t *>(p)); break;
    case ti::ROS_TYPE_INT8: out << static_cast<int>(*static_cast<const int8_t *>(p)); break;
    case ti::ROS_TYPE_UINT16: out << *static_cast<const uint16_t *>(p); break;
    case ti::ROS_TYPE_INT16: out << *static_cast<const int16_t *>(p); break;
    case ti::ROS_TYPE_UINT32: out << *static_cast<const uint32_t *>(p); break;
    case ti::ROS_TYPE_INT32: out << *static_cast<const int32_t *>(p); break;
    case ti::ROS_TYPE_UINT64: out << *static_cast<const uint64_t *>(p); break;
    case ti::ROS_TYPE_INT64: out << *static_cast<const int64_t *>(p); break;
    case ti::ROS_TYPE_STRING: out << quote(*static_cast<const std::string *>(p)); break;
    case ti::ROS_TYPE_WSTRING: out << "<wstring>"; break;
    default: out << "?"; break;
  }
}

void writeMessage(
  std::ostringstream & out, const ti::MessageMembers * members, const uint8_t * data,
  int level, size_t max_array);

void writeMember(
  std::ostringstream & out, const ti::MessageMember & m, const uint8_t * field,
  int level, size_t max_array)
{
  indent(out, level);
  out << m.name_ << ":";

  const bool is_msg = m.type_id_ == ti::ROS_TYPE_MESSAGE;
  const auto * sub = is_msg ?
    static_cast<const ti::MessageMembers *>(m.members_->data) : nullptr;

  if (!m.is_array_) {
    if (is_msg) {
      out << "\n";
      writeMessage(out, sub, field, level + 1, max_array);
    } else {
      out << " ";
      writePrimitive(out, m.type_id_, field);
      out << "\n";
    }
    return;
  }

  const bool fixed = m.array_size_ > 0 && !m.is_upper_bound_;
  const size_t n = (fixed || !m.size_function) ? m.array_size_ : m.size_function(field);
  const size_t shown = std::min(n, max_array);

  if (!is_msg) {
    out << " [";
    for (size_t i = 0; i < shown; ++i) {
      if (i) {
        out << ", ";
      }
      if (m.type_id_ == ti::ROS_TYPE_BOOLEAN && m.fetch_function) {
        bool b = false;  // std::vector<bool> has no element pointers
        m.fetch_function(field, i, &b);
        out << (b ? "true" : "false");
      } else if (m.get_const_function) {
        writePrimitive(out, m.type_id_, m.get_const_function(field, i));
      } else {
        out << "?";
      }
    }
    if (n > shown) {
      out << ", ... (" << n << " items)";
    }
    out << "]\n";
    return;
  }

  if (n == 0) {
    out << " []\n";
    return;
  }
  out << "\n";
  for (size_t i = 0; i < shown; ++i) {
    indent(out, level + 1);
    out << "-\n";
    const auto * elem = static_cast<const uint8_t *>(m.get_const_function(field, i));
    writeMessage(out, sub, elem, level + 2, max_array);
  }
  if (n > shown) {
    indent(out, level + 1);
    out << "... (" << n << " items)\n";
  }
}

void writeMessage(
  std::ostringstream & out, const ti::MessageMembers * members, const uint8_t * data,
  int level, size_t max_array)
{
  for (uint32_t i = 0; i < members->member_count_; ++i) {
    const auto & m = members->members_[i];
    writeMember(out, m, data + m.offset_, level, max_array);
  }
}

// Owns the memory of one deserialized message.
class MessageBuffer
{
public:
  explicit MessageBuffer(const ti::MessageMembers * members)
  : members_(members),
    storage_(new std::max_align_t[members->size_of_ / sizeof(std::max_align_t) + 1])
  {
    members_->init_function(storage_.get(), rosidl_runtime_cpp::MessageInitialization::ALL);
  }
  ~MessageBuffer() {members_->fini_function(storage_.get());}
  MessageBuffer(const MessageBuffer &) = delete;
  MessageBuffer & operator=(const MessageBuffer &) = delete;
  void * get() {return storage_.get();}

private:
  const ti::MessageMembers * members_;
  std::unique_ptr<std::max_align_t[]> storage_;
};
}  // namespace

MessageFormatter::MessageFormatter(const std::string & type)
: type_(type)
{
  // formatters are made on several threads; loading type support is not thread-safe
  static std::mutex load_mutex;
  std::lock_guard<std::mutex> lock(load_mutex);
  try {
    ts_lib_ = rclcpp::get_typesupport_library(type, "rosidl_typesupport_cpp");
    ts_ = typeSupportHandle(type, "rosidl_typesupport_cpp", *ts_lib_);
    intro_lib_ = rclcpp::get_typesupport_library(type, "rosidl_typesupport_introspection_cpp");
    intro_ts_ = typeSupportHandle(type, "rosidl_typesupport_introspection_cpp", *intro_lib_);
  } catch (const std::exception & e) {
    throw std::runtime_error(
            "cannot load type '" + type + "' (is its package sourced?): " + e.what());
  }
}

std::string MessageFormatter::format(const rclcpp::SerializedMessage & msg, size_t max_array) const
{
  const auto * members = static_cast<const ti::MessageMembers *>(intro_ts_->data);
  MessageBuffer buffer(members);
  const rmw_ret_t ret = rmw_deserialize(&msg.get_rcl_serialized_message(), ts_, buffer.get());
  if (ret != RMW_RET_OK) {
    return "<could not deserialize " + type_ + ">";
  }
  std::ostringstream out;
  out << std::setprecision(6);
  writeMessage(out, members, static_cast<const uint8_t *>(buffer.get()), 0, max_array);
  return out.str();
}

std::string MessageFormatter::oneLine(const std::string & text)
{
  std::string out;
  out.reserve(text.size());
  bool space = false;
  for (char c : text) {
    if (c == '\n' || c == ' ') {
      space = !out.empty();
      continue;
    }
    if (space) {
      out += ' ';
      space = false;
    }
    out += c;
  }
  return out;
}

std::string MessageFormatter::withoutStamps(const std::string & text)
{
  std::istringstream in(text);
  std::string line, out;
  while (std::getline(in, line)) {
    const auto first = line.find_first_not_of(' ');
    if (first != std::string::npos &&
      (line.compare(first, 4, "sec:") == 0 || line.compare(first, 8, "nanosec:") == 0))
    {
      continue;
    }
    out += line;
    out += '\n';
  }
  return out;
}

}  // namespace rviz_bag_navigator
