#pragma once

#include <stdexcept>

namespace quadnav {

/// Thrown when a caller breaks a documented precondition, such as passing a
/// non-finite state. Expected outcomes, such as "no path", are statuses instead.
class InvalidInput : public std::invalid_argument {
 public:
  using std::invalid_argument::invalid_argument;
};

}  // namespace quadnav
