/**
 * @file odom.hpp
 * @brief Differential-drive odometry with optional tracking wheels and IMU fusion.
 *
 * Primary path: left + right tracking sources + IMU heading.
 * Optional third (lateral) tracking wheel removes sideslip error on strafes/arcs.
 * If no IMU is provided, heading is integrated from left/right wheel difference.
 */
#ifndef GKCC_ODOM_HPP
#define GKCC_ODOM_HPP

#include <atomic>
#include <cmath>
#include <mutex>
#include <vector>

#include "pros/imu.hpp"
#include "pros/motor_group.hpp"
#include "pros/rotation.hpp"
#include "pros/rtos.hpp"

#include "gkcc/math.hpp"

namespace gkcc {

/**
 * Chassis geometric constants used by odometry and motion.
 * Distances are inches. Angles in motion APIs are degrees.
 */
struct ChassisConfig {
	/** Distance between left and right drive/tracking centers (inches). */
	double track_width = 10.0;
	/** Drive wheel diameter in inches (used when motors supply odometry). */
	double wheel_diameter = 3.25;
	/**
	 * External gear ratio for motor-based odometry:
	 * wheel_turns / motor_turns. Use 1.0 for direct drive.
	 */
	double gear_ratio = 1.0;
	/** Lateral tracking-wheel diameter (inches). */
	double lateral_diameter = 2.75;
	/**
	 * Signed perpendicular distance (inches) from robot center to lateral wheel.
	 * Positive = wheel is to the left of center.
	 */
	double lateral_offset = 0.0;
	/** Maximum drive voltage magnitude used by motion clamps (mV). */
	double max_voltage = 12000.0;
	/**
	 * Minimum non-zero magnitude applied to each side once commanded above ~0 (mV).
	 * Helps overcome static friction near settle. 0 disables.
	 */
	double min_voltage = 0.0;
	/**
	 * Max |Δvoltage| per control cycle (mV). Smooths starts/stops and reduces brownouts.
	 * 0 disables slew.
	 */
	double slew_mv = 3000.0;
	/** Odometry task period (ms). */
	std::uint32_t odom_period_ms = 10;
};

/**
 * Differential odometry tracker.
 *
 * Sources (choose one pair for the longitudinal axis):
 * - Motor groups (internal encoders), diameters/gear ratio from ChassisConfig
 * - Rotation sensors with their own wheel diameters
 *
 * Heading:
 * - IMU `get_rotation()` is preferred (unbounded degrees, CCW +)
 * - Otherwise heading is integrated from (dr - dl) / track_width
 *
 * Coordinate frame matches @ref Pose.
 *
 * Threading: either call `update()` yourself from one place, or use `start_task()`.
 * Do not mix concurrent writers.
 */
class Odometry {
public:
	/**
	 * Motor-encoder odometry + optional IMU.
	 * @param left left drivetrain MotorGroup (reversed motors already handled by group)
	 * @param right right drivetrain MotorGroup
	 * @param imu optional IMU pointer; may be nullptr
	 * @param cfg geometry
	 */
	Odometry(pros::MotorGroup& left, pros::MotorGroup& right, pros::Imu* imu, const ChassisConfig& cfg = {})
		: left_mg_(&left), right_mg_(&right), imu_(imu), cfg_(cfg) {
		reset_sensors_baseline();
	}

	/**
	 * Tracking-wheel odometry (rotation sensors) + optional IMU + optional lateral wheel.
	 * @param left left vertical tracking rotation sensor
	 * @param right right vertical tracking rotation sensor
	 * @param lateral optional horizontal tracking wheel (nullptr ok)
	 * @param imu optional IMU
	 * @param left_diameter left wheel diameter inches
	 * @param right_diameter right wheel diameter inches
	 * @param cfg geometry (uses lateral_diameter / lateral_offset / track_width)
	 */
	Odometry(pros::Rotation& left, pros::Rotation& right, pros::Rotation* lateral, pros::Imu* imu, double left_diameter, double right_diameter, const ChassisConfig& cfg = {})
		: left_rot_(&left), right_rot_(&right), lateral_rot_(lateral), imu_(imu), cfg_(cfg), left_diam_(left_diameter), right_diam_(right_diameter) {
		reset_sensors_baseline();
	}

	Odometry(const Odometry&) = delete;
	Odometry& operator=(const Odometry&) = delete;

	~Odometry() {
		stop_task();
	}

	const ChassisConfig& config() const { return cfg_; }
	void set_config(const ChassisConfig& cfg) { cfg_ = cfg; }

	/** Seed absolute pose (inches / degrees). Does not touch encoder baselines. */
	void set_pose(const Pose& pose) {
		std::lock_guard<pros::Mutex> lock(mutex_);
		pose_ = pose;
		pose_.theta = wrap_deg(pose_.theta);
	}

	void set_pose(double x, double y, double theta) { set_pose(Pose{x, y, theta}); }

	Pose get_pose() const {
		std::lock_guard<pros::Mutex> lock(mutex_);
		return pose_;
	}

	/** One integration step. Single-writer only (task or caller — not both). */
	void update() {
		const SensorSample sample = read_sensors();
		const double dl = sample.left - last_.left;
		const double dr = sample.right - last_.right;
		const double dlat = sample.lateral - last_.lateral;
		last_ = sample;

		double dtheta_rad = 0.0;
		if (imu_ != nullptr) {
			const double heading_deg = imu_->get_rotation();
			if (std::isfinite(heading_deg) && std::fabs(heading_deg) < 1e8) {
				const double dtheta_deg = heading_deg - last_imu_heading_;
				last_imu_heading_ = heading_deg;
				dtheta_rad = deg_to_rad(dtheta_deg);
			} else if (cfg_.track_width > 1e-6) {
				dtheta_rad = (dr - dl) / cfg_.track_width;
			}
		} else if (cfg_.track_width > 1e-6) {
			dtheta_rad = (dr - dl) / cfg_.track_width;
		}

		// Arc-length average along drive axis (robot +x / forward)
		const double ds = 0.5 * (dl + dr);
		// Lateral slip measured by horizontal wheel, corrected for pure rotation about center
		const double dsy = dlat - dtheta_rad * cfg_.lateral_offset;

		std::lock_guard<pros::Mutex> lock(mutex_);
		const double theta_mid = deg_to_rad(pose_.theta) + 0.5 * dtheta_rad;
		const double c = std::cos(theta_mid);
		const double s = std::sin(theta_mid);
		// Body +x = forward, body +y = left → global
		pose_.x += ds * c - dsy * s;
		pose_.y += ds * s + dsy * c;
		pose_.theta = wrap_deg(pose_.theta + rad_to_deg(dtheta_rad));
	}

	/** Start background odometry task (no-op if already running). Safe to call after stop_task(). */
	void start_task() {
		if (task_running_.load()) return;
		// Ensure any previous task has fully exited before recreating.
		if (task_ != nullptr) {
			task_running_.store(false);
			pros::delay(cfg_.odom_period_ms + 5);
			delete task_;
			task_ = nullptr;
		}
		task_running_.store(true);
		task_ = new pros::Task([this]() {
			while (task_running_.load()) {
				update();
				pros::delay(cfg_.odom_period_ms);
			}
		});
	}

	/** Stop background odometry task and join it away. */
	void stop_task() {
		task_running_.store(false);
		if (task_ != nullptr) {
			pros::delay(cfg_.odom_period_ms + 5);
			delete task_;
			task_ = nullptr;
		}
	}

	bool task_running() const { return task_running_.load() && task_ != nullptr; }

	/** Zero encoder baselines without changing field pose. Call after hardware resets. */
	void reset_sensors_baseline() {
		last_ = read_sensors();
		if (imu_ != nullptr) {
			const double h = imu_->get_rotation();
			last_imu_heading_ = (std::isfinite(h) && std::fabs(h) < 1e8) ? h : 0.0;
		} else {
			last_imu_heading_ = 0.0;
		}
	}

private:
	struct SensorSample {
		double left = 0.0; // inches
		double right = 0.0;
		double lateral = 0.0;
	};

	double motor_group_inches(pros::MotorGroup* mg) const {
		if (mg == nullptr) return 0.0;
		// Average all motors in the group so one sticky encoder cannot skew the side.
		const std::vector<double> positions = mg->get_position_all();
		if (positions.empty()) return 0.0;
		double sum_deg = 0.0;
		for (double d : positions) {
			if (!std::isfinite(d)) continue;
			sum_deg += d;
		}
		const double motor_deg = sum_deg / static_cast<double>(positions.size());
		const double wheel_revs = (motor_deg / 360.0) * cfg_.gear_ratio;
		return wheel_revs * cfg_.wheel_diameter * kPi;
	}

	double rotation_inches(pros::Rotation* rot, double diameter) const {
		if (rot == nullptr) return 0.0;
		// Rotation::get_position → centidegrees
		const double deg = static_cast<double>(rot->get_position()) / 100.0;
		if (!std::isfinite(deg)) return 0.0;
		const double revs = deg / 360.0;
		return revs * diameter * kPi;
	}

	SensorSample read_sensors() const {
		SensorSample s;
		if (left_rot_ != nullptr) {
			s.left = rotation_inches(left_rot_, left_diam_);
			s.right = rotation_inches(right_rot_, right_diam_);
			s.lateral = rotation_inches(lateral_rot_, cfg_.lateral_diameter);
		} else {
			s.left = motor_group_inches(left_mg_);
			s.right = motor_group_inches(right_mg_);
			s.lateral = 0.0;
		}
		return s;
	}

	pros::MotorGroup* left_mg_ = nullptr;
	pros::MotorGroup* right_mg_ = nullptr;
	pros::Rotation* left_rot_ = nullptr;
	pros::Rotation* right_rot_ = nullptr;
	pros::Rotation* lateral_rot_ = nullptr;
	pros::Imu* imu_ = nullptr;
	ChassisConfig cfg_{};
	double left_diam_ = 2.75;
	double right_diam_ = 2.75;

	mutable pros::Mutex mutex_;
	Pose pose_{};
	SensorSample last_{};
	double last_imu_heading_ = 0.0;

	pros::Task* task_ = nullptr;
	std::atomic<bool> task_running_{false};
};

} // namespace gkcc

#endif // GKCC_ODOM_HPP
