#ifndef SEGMENT_HPP_
#define SEGMENT_HPP_


#include "line.hpp"

namespace amphix
{
namespace geometry
{

struct Segment : Line
{
  Segment() = default;
  using Line::Line;
};

using Segments = vector<Segment>;

}  // namespace geometry
}  // namespace amphix

#endif  // SEGMENT_HPP_
