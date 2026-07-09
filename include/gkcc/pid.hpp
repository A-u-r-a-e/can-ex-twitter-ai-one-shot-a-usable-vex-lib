/**
 * @file pid.hpp
 * @brief Discrete PID controller used by motion routines.
 */
#ifndef GKCC_PID_HPP
#define GKCC_PID_HPP

#include <cmath>

#include "gkcc/math.hpp"

namespace gkcc {

struct PIDGains {
	double kP = 0.0;
	double kI = 0.0;
	double kD = 0.0;
	/** Absolute error band (same units as measurement) where integral is allowed to accumulate. 0 disables the gate. */
	double integral_active_zone = 0.0;
	/** Clamp on integral accumulation magnitude. 0 disables clamping. */
	double integral_limit = 0.0;
	/** When true, integral is cleared if error flips sign. */
	bool sign_flip_reset = true;
};

class PID {
public:
	PID() = default;
	explicit PID(const PIDGains& gains) : gains_(gains) {}

	void set_gains(const PIDGains& gains) { gains_ = gains; }
	const PIDGains& gains() const { return gains_; }

	void reset() {
		integral_ = 0.0;
		prev_error_ = 0.0;
		has_prev_ = false;
	}

	/**
	 * @param error current error (setpoint - measurement convention expected by callers)
	 * @param dt_s sample time in seconds (must be > 0)
	 * @return controller output (units of kP * error)
	 */
	double update(double error, double dt_s) {
		if (dt_s <= 0.0) dt_s = 0.01;

		if (gains_.sign_flip_reset && has_prev_ && (error == 0.0 || (error > 0.0) != (prev_error_ > 0.0))) {
			integral_ = 0.0;
		}

		const bool in_i_zone = gains_.integral_active_zone <= 0.0 || std::fabs(error) <= gains_.integral_active_zone;
		if (in_i_zone) {
			integral_ += error * dt_s;
			if (gains_.integral_limit > 0.0) {
				integral_ = clamp(integral_, -gains_.integral_limit, gains_.integral_limit);
			}
		}

		const double derivative = has_prev_ ? (error - prev_error_) / dt_s : 0.0;
		prev_error_ = error;
		has_prev_ = true;

		return gains_.kP * error + gains_.kI * integral_ + gains_.kD * derivative;
	}

	double integral() const { return integral_; }

private:
	PIDGains gains_{};
	double integral_ = 0.0;
	double prev_error_ = 0.0;
	bool has_prev_ = false;
};

} // namespace gkcc

#endif // GKCC_PID_HPP
