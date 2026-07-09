/**
 * @file chassis.hpp
 * @brief Motion primitives for a differential drivetrain on top of @ref Odometry.
 *
 * Provided moves:
 * - move_to_point
 * - move_to_pose (boomerang / carrot point)
 * - turn_to_point
 * - turn_to_heading
 * - swing_to_heading
 */
#ifndef GKCC_CHASSIS_HPP
#define GKCC_CHASSIS_HPP

#include <atomic>
#include <cmath>
#include <cstdint>

#include "pros/motor_group.hpp"
#include "pros/rtos.hpp"

#include "gkcc/math.hpp"
#include "gkcc/odom.hpp"
#include "gkcc/pid.hpp"

namespace gkcc {

/** Settlement / timeout gate shared by all blocking moves. */
struct ExitConditions {
	/** Linear position error to be "close" (inches). */
	double lin_exit = 1.0;
	/** Angular error to be "close" (degrees). */
	double ang_exit = 2.0;
	/** How long close conditions must hold (ms). */
	std::uint32_t settle_ms = 250;
	/** Hard timeout (ms). */
	std::uint32_t timeout_ms = 5000;
	/** Linear velocity below this counts as settled (in/s). 0 disables. */
	double lin_vel_exit = 0.0;
	/** Angular velocity below this counts as settled (deg/s). 0 disables. */
	double ang_vel_exit = 0.0;
};

enum class SwingSide { Left, Right };

/**
 * High-level differential chassis controller.
 *
 * All blocking motion APIs call odom.update() each cycle unless an odom
 * background task is already running. Outputs are motor voltages in mV.
 */
class Chassis {
public:
	Chassis(pros::MotorGroup& left, pros::MotorGroup& right, Odometry& odom, const ChassisConfig& cfg = {})
		: left_(left), right_(right), odom_(odom), cfg_(cfg) {
		// Starter gains for a typical 3.25" V5 tank — tune per robot.
		linear_pid_.set_gains(PIDGains{900.0, 0.0, 90.0, 3.0, 50.0, true});
		angular_pid_.set_gains(PIDGains{180.0, 0.0, 18.0, 10.0, 50.0, true});
		left_.set_brake_mode_all(pros::MotorBrake::brake);
		right_.set_brake_mode_all(pros::MotorBrake::brake);
	}

	Odometry& odom() { return odom_; }
	const Odometry& odom() const { return odom_; }

	Pose get_pose() const { return odom_.get_pose(); }
	void set_pose(const Pose& p) { odom_.set_pose(p); }
	void set_pose(double x, double y, double theta) { odom_.set_pose(x, y, theta); }

	void set_linear_gains(const PIDGains& g) { linear_pid_.set_gains(g); }
	void set_angular_gains(const PIDGains& g) { angular_pid_.set_gains(g); }
	const PIDGains& linear_gains() const { return linear_pid_.gains(); }
	const PIDGains& angular_gains() const { return angular_pid_.gains(); }

	void set_boomerang_lead(double lead) { boom_lead_ = clamp(lead, 0.0, 1.0); }
	double boomerang_lead() const { return boom_lead_; }
	void set_config(const ChassisConfig& cfg) { cfg_ = cfg; }
	const ChassisConfig& config() const { return cfg_; }

	/** Request early abort of the active blocking move. */
	void cancel() { cancel_.store(true); }

	/** Tank drive with normalized inputs in [-1, 1]. */
	void tank(double left, double right) {
		drive_voltage(left * cfg_.max_voltage, right * cfg_.max_voltage);
	}

	/**
	 * Open-loop voltages with optional slew + min deadband-out. Prefer this over
	 * raw MotorGroup::move_voltage so teleop and autonomous share the same saturator.
	 */
	void drive_voltage(double left_mv, double right_mv) {
		const double max_v = cfg_.max_voltage;
		// Proportional desaturation keeps the L/R ratio (path curvature) intact.
		desaturate(left_mv, right_mv, max_v);
		left_mv = apply_min(left_mv, cfg_.min_voltage);
		right_mv = apply_min(right_mv, cfg_.min_voltage);

		if (cfg_.slew_mv > 0.0) {
			left_mv = slew_toward(prev_left_v_, left_mv, cfg_.slew_mv);
			right_mv = slew_toward(prev_right_v_, right_mv, cfg_.slew_mv);
		}
		prev_left_v_ = left_mv;
		prev_right_v_ = right_mv;

		left_.move_voltage(static_cast<std::int32_t>(left_mv));
		right_.move_voltage(static_cast<std::int32_t>(right_mv));
	}

	void stop() {
		prev_left_v_ = 0.0;
		prev_right_v_ = 0.0;
		left_.brake();
		right_.brake();
	}

	/**
	 * Drive to a field point. Ends facing roughly the approach direction.
	 * @param x target x (in)
	 * @param y target y (in)
	 * @param forwards true = nose first; false = reverse drive
	 * @param max_speed voltage scale in (0, 1]
	 * @param exit exit/timeout conditions
	 */
	void move_to_point(double x, double y, bool forwards = true, double max_speed = 1.0, ExitConditions exit = {}) {
		linear_pid_.reset();
		angular_pid_.reset();
		begin_motion(max_speed);

		const std::uint32_t start = pros::millis();
		std::uint32_t close_start = 0;
		Pose prev = refresh_pose();
		std::uint32_t prev_t = start;

		while (true) {
			if (cancel_.load()) break;
			const std::uint32_t now = pros::millis();
			if (now - start >= exit.timeout_ms) break;

			const Pose pose = refresh_pose();
			const double dt = std::max(0.001, (now - prev_t) / 1000.0);
			const double remaining = dist(pose.x, pose.y, x, y);

			const double heading_to_point = angle_to_point(pose, x, y);
			const double target_heading = forwards ? heading_to_point : wrap_deg(heading_to_point + 180.0);
			const double a_err = ang_error_deg(target_heading, pose.theta);
			// Signed distance along robot forward axis; negating for reverse makes reverse chase stable.
			double dist_err = remaining * std::cos(deg_to_rad(ang_error_deg(heading_to_point, pose.theta)));
			if (!forwards) dist_err = -dist_err;

			double linear_out = linear_pid_.update(dist_err, dt);
			double angular_out = angular_pid_.update(a_err, dt);
			// Prioritize turning when badly aimed
			linear_out *= std::max(0.0, std::cos(clamp(deg_to_rad(a_err), -kPi / 2.0, kPi / 2.0)));

			const double cap = cfg_.max_voltage * max_speed_;
			linear_out = clamp(linear_out, -cap, cap);
			angular_out = clamp(angular_out, -cap, cap);
			drive_voltage(linear_out - angular_out, linear_out + angular_out);

			const double lin_vel = dist(prev, pose) / dt;
			const double ang_vel = std::fabs(ang_error_deg(pose.theta, prev.theta)) / dt;
			const bool close = remaining <= exit.lin_exit &&
				(exit.lin_vel_exit <= 0.0 || lin_vel <= exit.lin_vel_exit) &&
				(exit.ang_vel_exit <= 0.0 || ang_vel <= exit.ang_vel_exit);
			if (settled(close, now, close_start, exit.settle_ms)) break;

			prev = pose;
			prev_t = now;
			pros::delay(10);
		}
		stop();
	}

	/**
	 * Boomerang (carrot-point) move to a full pose.
	 *
	 * A lead carrot is placed behind the target along the target heading by
	 * `lead * remaining_distance`. The robot steers toward the carrot, which
	 * naturally brings the chassis onto the final heading as distance shrinks.
	 *
	 * @param lead boomerang lead in [0, 1]; pass < 0 to use chassis default
	 */
	void move_to_pose(double x, double y, double theta, bool forwards = true, double lead = -1.0, double max_speed = 1.0, ExitConditions exit = {}) {
		linear_pid_.reset();
		angular_pid_.reset();
		begin_motion(max_speed);

		const double use_lead = (lead < 0.0) ? boom_lead_ : clamp(lead, 0.0, 1.0);
		// Pose theta is always the robot's nose heading at the goal, even when driving reverse.
		const double target_theta = wrap_deg(theta);

		const std::uint32_t start = pros::millis();
		std::uint32_t close_start = 0;
		Pose prev = refresh_pose();
		std::uint32_t prev_t = start;

		while (true) {
			if (cancel_.load()) break;
			const std::uint32_t now = pros::millis();
			if (now - start >= exit.timeout_ms) break;

			const Pose pose = refresh_pose();
			const double dt = std::max(0.001, (now - prev_t) / 1000.0);

			const double remaining = dist(pose.x, pose.y, x, y);
			const double h = use_lead * remaining;
			const double carrot_x = x - h * std::cos(deg_to_rad(target_theta));
			const double carrot_y = y - h * std::sin(deg_to_rad(target_theta));

			// Pursuit wants the *drive direction* aimed at the carrot. Reverse ⇒ drive axis is opposite the nose.
			double pursuit_heading = angle_to_point(pose, carrot_x, carrot_y);
			if (!forwards) pursuit_heading = wrap_deg(pursuit_heading + 180.0);

			// Blend drive-direction pursuit into the final nose heading near the goal
			const double settle_radius = std::max(exit.lin_exit * 3.0, 4.0);
			const double blend = clamp(1.0 - remaining / settle_radius, 0.0, 1.0);
			const double desired_heading = wrap_deg(pursuit_heading + blend * ang_error_deg(target_theta, pursuit_heading));

			const double a_err = ang_error_deg(desired_heading, pose.theta);
			const double heading_to_point = angle_to_point(pose, x, y);
			// Project distance onto forward axis so overshoot reverses; then flip sign for reverse drive.
			double dist_err = remaining * std::cos(deg_to_rad(ang_error_deg(heading_to_point, pose.theta)));
			if (!forwards) dist_err = -dist_err;

			double linear_out = linear_pid_.update(dist_err, dt);
			double angular_out = angular_pid_.update(a_err, dt);
			linear_out *= std::max(0.0, std::cos(clamp(deg_to_rad(a_err), -kPi / 2.0, kPi / 2.0)));

			const double cap = cfg_.max_voltage * max_speed_;
			linear_out = clamp(linear_out, -cap, cap);
			angular_out = clamp(angular_out, -cap, cap);
			drive_voltage(linear_out - angular_out, linear_out + angular_out);

			const double lin_vel = dist(prev, pose) / dt;
			const double ang_vel = std::fabs(ang_error_deg(pose.theta, prev.theta)) / dt;
			const bool close = remaining <= exit.lin_exit &&
				std::fabs(ang_error_deg(target_theta, pose.theta)) <= exit.ang_exit &&
				(exit.lin_vel_exit <= 0.0 || lin_vel <= exit.lin_vel_exit) &&
				(exit.ang_vel_exit <= 0.0 || ang_vel <= exit.ang_vel_exit);
			if (settled(close, now, close_start, exit.settle_ms)) break;

			prev = pose;
			prev_t = now;
			pros::delay(10);
		}
		stop();
	}

	/** Point-turn so the robot faces (or backs toward) a field point. */
	void turn_to_point(double x, double y, bool forwards = true, double max_speed = 1.0, ExitConditions exit = {}) {
		const Pose pose = refresh_pose();
		double heading = angle_to_point(pose, x, y);
		if (!forwards) heading = wrap_deg(heading + 180.0);
		turn_to_heading(heading, max_speed, exit);
	}

	/** Point-turn in place to an absolute field heading (deg). */
	void turn_to_heading(double heading, double max_speed = 1.0, ExitConditions exit = {}) {
		angular_pid_.reset();
		begin_motion(max_speed);
		const double target = wrap_deg(heading);

		const std::uint32_t start = pros::millis();
		std::uint32_t close_start = 0;
		Pose prev = refresh_pose();
		std::uint32_t prev_t = start;

		while (true) {
			if (cancel_.load()) break;
			const std::uint32_t now = pros::millis();
			if (now - start >= exit.timeout_ms) break;

			const Pose pose = refresh_pose();
			const double dt = std::max(0.001, (now - prev_t) / 1000.0);
			const double a_err = ang_error_deg(target, pose.theta);
			double angular_out = angular_pid_.update(a_err, dt);
			const double cap = cfg_.max_voltage * max_speed_;
			angular_out = clamp(angular_out, -cap, cap);
			drive_voltage(-angular_out, angular_out);

			const double ang_vel = std::fabs(ang_error_deg(pose.theta, prev.theta)) / dt;
			const bool close = std::fabs(a_err) <= exit.ang_exit && (exit.ang_vel_exit <= 0.0 || ang_vel <= exit.ang_vel_exit);
			if (settled(close, now, close_start, exit.settle_ms)) break;

			prev = pose;
			prev_t = now;
			pros::delay(10);
		}
		stop();
	}

	/**
	 * Swing turn: one side held (brake), the other side drives to reach `heading`.
	 * @param side which side is the pivot / held side
	 */
	void swing_to_heading(double heading, SwingSide side, double max_speed = 1.0, ExitConditions exit = {}) {
		angular_pid_.reset();
		begin_motion(max_speed);
		const double target = wrap_deg(heading);

		const std::uint32_t start = pros::millis();
		std::uint32_t close_start = 0;
		Pose prev = refresh_pose();
		std::uint32_t prev_t = start;

		if (side == SwingSide::Left) {
			left_.set_brake_mode_all(pros::MotorBrake::hold);
			left_.brake();
		} else {
			right_.set_brake_mode_all(pros::MotorBrake::hold);
			right_.brake();
		}

		while (true) {
			if (cancel_.load()) break;
			const std::uint32_t now = pros::millis();
			if (now - start >= exit.timeout_ms) break;

			const Pose pose = refresh_pose();
			const double dt = std::max(0.001, (now - prev_t) / 1000.0);
			const double a_err = ang_error_deg(target, pose.theta);
			double angular_out = angular_pid_.update(a_err, dt);
			const double cap = cfg_.max_voltage * max_speed_;
			angular_out = clamp(angular_out, -cap, cap);

			// Positive a_err (need CCW) → left reverse / right forward for a point turn.
			// Swing Left (pivot left): drive right with +angular
			// Swing Right (pivot right): drive left with -angular
			if (side == SwingSide::Left) {
				left_.brake();
				// Bypass shared drive_voltage so the held side stays parked
				const double drive = apply_min(angular_out, cfg_.min_voltage);
				prev_right_v_ = drive;
				prev_left_v_ = 0.0;
				right_.move_voltage(static_cast<std::int32_t>(drive));
			} else {
				right_.brake();
				const double drive = apply_min(-angular_out, cfg_.min_voltage);
				prev_left_v_ = drive;
				prev_right_v_ = 0.0;
				left_.move_voltage(static_cast<std::int32_t>(drive));
			}

			const double ang_vel = std::fabs(ang_error_deg(pose.theta, prev.theta)) / dt;
			const bool close = std::fabs(a_err) <= exit.ang_exit && (exit.ang_vel_exit <= 0.0 || ang_vel <= exit.ang_vel_exit);
			if (settled(close, now, close_start, exit.settle_ms)) break;

			prev = pose;
			prev_t = now;
			pros::delay(10);
		}

		left_.set_brake_mode_all(pros::MotorBrake::brake);
		right_.set_brake_mode_all(pros::MotorBrake::brake);
		stop();
	}

private:
	void begin_motion(double max_speed) {
		cancel_.store(false);
		max_speed_ = clamp(max_speed, 0.05, 1.0);
	}

	static bool settled(bool close, std::uint32_t now, std::uint32_t& close_start, std::uint32_t settle_ms) {
		if (close) {
			if (close_start == 0) close_start = now;
			else if (now - close_start >= settle_ms) return true;
		} else {
			close_start = 0;
		}
		return false;
	}

	/** Scale L/R so max(|L|,|R|) ≤ limit while preserving ratio. */
	static void desaturate(double& left, double& right, double limit) {
		const double peak = std::max(std::fabs(left), std::fabs(right));
		if (peak > limit && peak > 1e-9) {
			const double s = limit / peak;
			left *= s;
			right *= s;
		}
	}

	static double apply_min(double v, double min_v) {
		if (min_v <= 0.0) return v;
		if (std::fabs(v) < 1e-6) return 0.0;
		if (std::fabs(v) < min_v) return sgn(v) * min_v;
		return v;
	}

	static double slew_toward(double current, double target, double max_delta) {
		const double d = target - current;
		if (d > max_delta) return current + max_delta;
		if (d < -max_delta) return current - max_delta;
		return target;
	}

	Pose refresh_pose() {
		if (!odom_.task_running()) odom_.update();
		return odom_.get_pose();
	}

	pros::MotorGroup& left_;
	pros::MotorGroup& right_;
	Odometry& odom_;
	ChassisConfig cfg_{};
	PID linear_pid_{};
	PID angular_pid_{};
	double boom_lead_ = 0.6;
	double max_speed_ = 1.0;
	double prev_left_v_ = 0.0;
	double prev_right_v_ = 0.0;
	std::atomic<bool> cancel_{false};
};

} // namespace gkcc

#endif // GKCC_CHASSIS_HPP
