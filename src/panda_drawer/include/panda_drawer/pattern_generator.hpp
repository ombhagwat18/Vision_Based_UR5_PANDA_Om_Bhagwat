#pragma once

#include <string>
#include <vector>

namespace panda_drawer
{

struct Point2D
{
  double x;
  double y;
};

/// Upper-case copy of `s`.
std::string toUpper(std::string s);

/// Names understood by generatePath(): CIRCLE, SQUARE, TRIANGLE, STAR, ZIGZAG.
const std::vector<std::string> & supportedPatterns();
bool isSupportedPattern(const std::string & name);

/// Corner/vertex polyline of a pattern centred on (0, 0) and rotated counter-clockwise by `rotation_rad`.
/// `size` meaning: circle = diameter, square = side, triangle = side (equilateral),
/// star = outer diameter, zigzag = total width.
/// Closed shapes repeat their first point at the end. Throws std::invalid_argument for unknown names.
std::vector<Point2D> generateOutline(const std::string & name, double size, double rotation_rad);

/// Re-sample a polyline so consecutive points are `spacing` apart (the last point is always kept).
std::vector<Point2D> resample(const std::vector<Point2D> & polyline, double spacing);

/// generateOutline() followed by resample().
std::vector<Point2D> generatePath(
  const std::string & name, double size, double rotation_rad, double spacing);

}  // namespace panda_drawer