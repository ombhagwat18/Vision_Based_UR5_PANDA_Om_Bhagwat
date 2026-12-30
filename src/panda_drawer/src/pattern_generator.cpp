#include "panda_drawer/pattern_generator.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <stdexcept>

namespace panda_drawer
{

namespace
{
constexpr double kPi = 3.14159265358979323846;

Point2D polar(double radius, double angle)
{
  return {radius * std::cos(angle), radius * std::sin(angle)};
}

void rotateOutline(std::vector<Point2D> & pts, double rotation_rad)
{
  const double c = std::cos(rotation_rad);
  const double s = std::sin(rotation_rad);
  for (auto & p : pts) {
    const double x = c * p.x - s * p.y;
    const double y = s * p.x + c * p.y;
    p = {x, y};
  }
}
}  // namespace

std::string toUpper(std::string s)
{
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {return std::toupper(c);});
  return s;
}

const std::vector<std::string> & supportedPatterns()
{
  static const std::vector<std::string> names = {"CIRCLE", "SQUARE", "TRIANGLE", "STAR", "ZIGZAG"};
  return names;
}

bool isSupportedPattern(const std::string & name)
{
  const auto & names = supportedPatterns();
  return std::find(names.begin(), names.end(), toUpper(name)) != names.end();
}

std::vector<Point2D> generateOutline(const std::string & name, double size, double rotation_rad)
{
  const std::string label = toUpper(name);
  const double h = size / 2.0;
  std::vector<Point2D> pts;

  if (label == "CIRCLE") {
    const int segments = 90;
    for (int i = 0; i <= segments; ++i) {
      pts.push_back(polar(h, 2.0 * kPi * i / segments));
    }
  } else if (label == "SQUARE") {
    pts = {{-h, -h}, {h, -h}, {h, h}, {-h, h}, {-h, -h}};
  } else if (label == "TRIANGLE") {
    const double r = size / std::sqrt(3.0);   // circumradius of an equilateral triangle, centroid at origin
    for (const double deg : {90.0, 210.0, 330.0, 90.0}) {
      pts.push_back(polar(r, deg * kPi / 180.0));
    }
  } else if (label == "STAR") {
    const double inner = h * 0.382;            // ratio that gives a regular five-pointed star
    for (int i = 0; i <= 10; ++i) {
      pts.push_back(polar(i % 2 == 0 ? h : inner, (90.0 + 36.0 * i) * kPi / 180.0));
    }
  } else if (label == "ZIGZAG") {
    const double amplitude = size / 6.0;
    for (int i = 0; i <= 6; ++i) {
      pts.push_back({-h + i * size / 6.0, (i % 2 == 0) ? -amplitude : amplitude});
    }
  } else {
    throw std::invalid_argument("unknown pattern: " + name);
  }

  rotateOutline(pts, rotation_rad);
  return pts;
}

std::vector<Point2D> resample(const std::vector<Point2D> & polyline, double spacing)
{
  if (polyline.size() < 2 || spacing <= 0.0) {
    return polyline;
  }
  std::vector<Point2D> out{polyline.front()};
  double carry = 0.0;   // distance travelled since the last emitted sample
  for (std::size_t i = 1; i < polyline.size(); ++i) {
    const Point2D a = polyline[i - 1];
    const Point2D b = polyline[i];
    const double seg = std::hypot(b.x - a.x, b.y - a.y);
    if (seg < 1e-12) {
      continue;
    }
    double d = spacing - carry;   // distance along this segment to the next sample
    while (d <= seg + 1e-12) {
      const double t = d / seg;
      out.push_back({a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)});
      d += spacing;
    }
    carry = seg - (d - spacing);
  }
  const Point2D last = polyline.back();
  if (std::hypot(out.back().x - last.x, out.back().y - last.y) > 1e-9) {
    out.push_back(last);
  }
  return out;
}

std::vector<Point2D> generatePath(
  const std::string & name, double size, double rotation_rad, double spacing)
{
  return resample(generateOutline(name, size, rotation_rad), spacing);
}

}  // namespace panda_drawer