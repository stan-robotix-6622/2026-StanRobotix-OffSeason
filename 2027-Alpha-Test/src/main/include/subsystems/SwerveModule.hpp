// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <rev/sim/SparkMaxSim.h>
#include <rev/SparkAbsoluteEncoder.h>
#include <rev/SparkClosedLoopController.h>
#include <rev/SparkMax.h>
#include <rev/SparkRelativeEncoder.h>
#include <wpi/math/controller/PIDController.hpp>
#include <wpi/math/controller/SimpleMotorFeedforward.hpp>
#include <wpi/math/geometry/Rotation2d.hpp>
#include <wpi/math/kinematics/SwerveModulePosition.hpp>
#include <wpi/math/kinematics/SwerveModuleVelocity.hpp>
#include <wpi/math/system/DCMotor.hpp>
#include <wpi/simulation/FlywheelSim.hpp>
#include <wpi/telemetry/TelemetryLoggable.hpp>
#include <wpi/telemetry/TelemetryTable.hpp>

#include <wpi/units/angle.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/velocity.hpp>
#include <wpi/units/voltage.hpp>

class SwerveModule : public wpi::telemetry::TelemetryLoggable {
 public:
	SwerveModule(int iDrivingMotorID, int iTurningMotorID, bool iDrivingInveryed = false, bool iTurningInverted = true);

	wpi::math::SwerveModulePosition getModulePosition();
	wpi::math::SwerveModuleVelocity getModuleVelocity();

	std::string_view GetTelemetryType() const override { return "SwerveModule"; }
	void LogTo(wpi::telemetry::TelemetryTable& table) const override;

	void setDesiredState(wpi::math::SwerveModuleVelocity iDesiredState);
	void setDesiredHeading(wpi::math::Rotation2d iDesiredHeading);

	void setDrivingVoltage(wpi::units::volt_t iVoltage);
	void setTurningVoltage(wpi::units::volt_t iVoltage);

	void seedEncoder();
	void refreshModule();

 private:
	wpi::math::Rotation2d getTurningRotation() const;
	wpi::units::radian_t getTurningPosition() const;
	wpi::units::radians_per_second_t getTurningVelocity() const;
	wpi::units::meter_t getDrivingPosition() const;
	wpi::units::meters_per_second_t getDrivingVelocity() const;

	rev::spark::SparkMax* mDrivingMotor;
	rev::spark::SparkMax* mTurningMotor;

	rev::spark::SparkClosedLoopController* mDrivingClosedLoopController;
	rev::spark::SparkClosedLoopController* mTurningClosedLoopController;

	rev::spark::SparkRelativeEncoder* mDrivingEncoder;
	rev::spark::SparkRelativeEncoder* mTurningEncoder;
	rev::spark::SparkAbsoluteEncoder* mTurningAbsoluteEncoder;

	wpi::telemetry::TelemetryTable* mTelemetry;

	// For simulation
	wpi::math::DCMotor* mDrivingGearBox;
	wpi::math::DCMotor* mTurningGearBox;
	rev::spark::SparkMaxSim* mDrivingMotorSim;
	rev::spark::SparkMaxSim* mTurningMotorSim;

	wpi::sim::FlywheelSim* mDrivingFlywheelSim;
	wpi::sim::FlywheelSim* mTurningFlywheelSim;

	wpi::math::SimpleMotorFeedforward<wpi::units::meters>* mDrivingFeedforward;
	wpi::math::SimpleMotorFeedforward<wpi::units::radians>* mTurningFeedforward;
	wpi::math::PIDController* mDrivingPID;
	wpi::math::PIDController* mTurningPID;

	wpi::math::Rotation2d mTurningCurrentAngle;

	wpi::math::SwerveModuleVelocity mOptimizedState;

	wpi::math::SwerveModuleVelocity mModuleVelocity;
	wpi::math::SwerveModulePosition mModulePosition;
};
