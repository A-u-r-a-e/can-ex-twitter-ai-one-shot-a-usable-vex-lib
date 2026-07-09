/**
 * @file math.hpp
 * @brief Geometry and angle helpers for the gkcc chassis library.
 */
#ifndef GKCC_MATH_HPP
#define GKCC_MATH_HPP

#include <cmath>

namespace gkcc {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kDegToRad = kPi / 180.0;

inline double clamp(double value, double lo, double hi) {
	if (value < lo) return lo;
	if (value > hi) return hi;
	return value;
}

inline double sgn(double value) {
	if (value > 0.0) return 1.0;
	if (value < 0.0) return -1.0;
	return 0.0;
}

/** Wrap degrees into (-180, 180]. */
inline double wrap_deg(double deg) {
	while (deg > 180.0) deg -= 360.0;
	while (deg <= -180.0) deg += 360.0;
	return deg;
}

/** Wrap degrees into [0, 360). */
inline double wrap_deg_360(double deg) {
	while (deg >= 360.0) deg -= 360.0;
	while (deg < 0.0) deg += 360.0;
	return deg;
}

/** Shortest signed angular error from `from` to `to` in degrees. */
inline double ang_error_deg(double to, double from) {
	return wrap_deg(to - from);
}

inline double deg_to_rad(double deg) { return deg * kDegToRad; }
inline double rad_to_deg(double rad) { return rad * kRadToDeg; }

/**
 * 2D pose on the field.
 *
 * Coordinate system:
 * - Units are inches and degrees.
 * - +x and +y form a right-handed plane.
 * - theta = 0 deg faces +x; positive theta is counter-clockwise.
 * - Robot body +x is the robot's forward direction.
 */
struct Pose {
	double x = 0.0;
	double y = 0.0;
	double theta = 0.0;

	Pose() = default;
	Pose(double x_, double y_, double theta_ = 0.0) : x(x_), y(y_), theta(theta_) {}
};

inline double dist(const Pose& a, const Pose& b) {
	const double dx = b.x - a.x;
	const double dy = b.y - a.y;
	return std::sqrt(dx * dx + dy * dy);
}

inline double dist(double x1, double y1, double x2, double y2) {
	const double dx = x2 - x1;
	const double dy = y2 - y1;
	return std::sqrt(dx * dx + dy * dy);
}

/** Absolute heading (deg) from pose A toward point (x, y). */
inline double angle_to_point(const Pose& from, double x, double y) {
	return rad_to_deg(std::atan2(y - from.y, x - from.x));
}

} // namespace gkcc

#endif // GKCC_MATH_HPP
