// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "subsystems/SwerveModule.hpp"

#include <wpi/framework/RobotBase.hpp>
#include <wpi/math/system/Models.hpp>
#include <wpi/telemetry/Telemetry.hpp>

#include <numbers>

#include "Configs.hpp"

SwerveModule::SwerveModule(int iDrivingMotorID, int iTurningMotorID, bool iDrivingInverted, bool iTurningInverted)
{
	mDrivingMotor = new rev::spark::SparkMax{wpi::CANPort::CAN_D0, iDrivingMotorID, ModuleConstants::kDrivingMotorType};
	mTurningMotor = new rev::spark::SparkMax{wpi::CANPort::CAN_D0, iTurningMotorID, ModuleConstants::kTurningMotorType};

	// Simulation
	if (wpi::RobotBase::IsSimulation()) {
		mDrivingGearBox = new wpi::math::DCMotor{wpi::math::DCMotor::NEO()};
		mTurningGearBox = new wpi::math::DCMotor{wpi::math::DCMotor::NEO550()};
		mDrivingMotorSim = new rev::spark::SparkMaxSim{mDrivingMotor, mDrivingGearBox};
		mTurningMotorSim = new rev::spark::SparkMaxSim{mTurningMotor, mTurningGearBox};
		mDrivingFlywheelSim = new wpi::sim::FlywheelSim{wpi::math::Models::FlywheelFromPhysicalConstants(*mDrivingGearBox, 0.025_kg_sq_m, ModuleConstants::kDrivingGearRatio), *mDrivingGearBox};
		mTurningFlywheelSim = new wpi::sim::FlywheelSim{wpi::math::Models::FlywheelFromPhysicalConstants(*mTurningGearBox, ChassisConstants::kModuleMOI, ModuleConstants::kTurningGearRatio), *mTurningGearBox};
	}

	mDrivingMotor->Configure(Configs::SwerveModule::DrivingConfig(iDrivingInverted),
	                         ModuleConstants::kDrivingResetMode,
	                         ModuleConstants::kDrivingPersistMode);
	mTurningMotor->Configure(Configs::SwerveModule::TurningConfig(iTurningInverted),
	                         ModuleConstants::kTurningResetMode,
	                         ModuleConstants::kTurningPersistMode);

	mDrivingFeedforward = new wpi::math::SimpleMotorFeedforward<wpi::units::meters>{0_V, 12_V / ModuleConstants::kDriveWheelMaxFreeSpeed};
	mTurningFeedforward = new wpi::math::SimpleMotorFeedforward<wpi::units::radians>{0_V, 12_V / ModuleConstants::kTurningWheelFreeSpeedRadps};
	mDrivingPID = new wpi::math::PIDController{2.4 * ModuleConstants::kDrivingP, ModuleConstants::kDrivingI, ModuleConstants::kDrivingD};
	mTurningPID = new wpi::math::PIDController{8, ModuleConstants::kTurningI, ModuleConstants::kTurningD};
	mTurningPID->EnableContinuousInput(ModuleConstants::Config::kTurningClosedLoopMinInput, ModuleConstants::Config::kTurningClosedLoopMaxInput);

	// Initialization of the motors' ClosedLoopController
	mDrivingClosedLoopController = new rev::spark::SparkClosedLoopController{mDrivingMotor->GetClosedLoopController()};
	mTurningClosedLoopController = new rev::spark::SparkClosedLoopController{mTurningMotor->GetClosedLoopController()};

	mDrivingEncoder = new rev::spark::SparkRelativeEncoder{mDrivingMotor->GetEncoder()};
	mTurningEncoder = new rev::spark::SparkRelativeEncoder{mTurningMotor->GetEncoder()};
	mTurningAbsoluteEncoder = new rev::spark::SparkAbsoluteEncoder{mTurningMotor->GetAbsoluteEncoder()};

	refreshModule();
	seedEncoder();
}

void SwerveModule::setDesiredState(wpi::math::SwerveModuleVelocity iDesiredState)
{
	mTurningCurrentAngle = getTurningRotation();
	mOptimizedState = iDesiredState;
	mOptimizedState = mOptimizedState.Optimize(mTurningCurrentAngle);
	mOptimizedState = mOptimizedState.CosineScale(mTurningCurrentAngle);

	mDrivingClosedLoopController->SetSetpoint(mOptimizedState.velocity.value(), ModuleConstants::kDrivingClosedLoopControlType);
	mTurningClosedLoopController->SetSetpoint(mOptimizedState.angle.Radians().value(), ModuleConstants::kTurningClosedLoopControlType);

	if (wpi::RobotBase::IsSimulation()) {
		wpi::telemetry::Log("Swerve/turning position", mTurningCurrentAngle.Radians());
		wpi::telemetry::Log("Swerve/turning pid target", mOptimizedState.angle.Radians());
		mDrivingPID->SetSetpoint(mOptimizedState.velocity.value());
		mTurningPID->SetSetpoint(mOptimizedState.angle.Radians().value());
		wpi::telemetry::Log("Swerve/turning pid output", mTurningPID->Calculate(getTurningPosition().value()));
		mDrivingFlywheelSim->SetInputVoltage(mDrivingFeedforward->Calculate(
				getDrivingVelocity(),
				wpi::units::meters_per_second_t(mDrivingPID->Calculate(getDrivingVelocity().value()))));
		mTurningFlywheelSim->SetInputVoltage(mTurningFeedforward->Calculate(
				getTurningVelocity(),
				wpi::units::radians_per_second_t(mTurningPID->Calculate(getTurningPosition().value()))));
		wpi::telemetry::Log("Swerve/module turning voltage", mTurningFeedforward->Calculate(
				getTurningVelocity(),
				wpi::units::radians_per_second_t(mTurningPID->Calculate(getTurningPosition().value()))));
		mDrivingFlywheelSim->Update(0.02_s);
		mTurningFlywheelSim->Update(0.02_s);
		mDrivingMotorSim->iterate(mDrivingFlywheelSim->GetAngularVelocity().value(), 12, 0.02);
		mTurningMotorSim->iterate(mTurningFlywheelSim->GetAngularVelocity().value(), 12, 0.02);
	}
}

void SwerveModule::setDesiredHeading(wpi::math::Rotation2d iDesiredHeading)
{
	mTurningClosedLoopController->SetSetpoint(iDesiredHeading.Radians().value(), ModuleConstants::kTurningClosedLoopControlType);

	if (wpi::RobotBase::IsSimulation()) {
		mTurningMotorSim->iterate((iDesiredHeading.Radians() - getTurningPosition()).value() / 0.02, 12, 0.02);
	}
}

void SwerveModule::setDrivingVoltage(wpi::units::volt_t iVoltage)
{
	mDrivingMotor->SetVoltage(iVoltage);
}

void SwerveModule::setTurningVoltage(wpi::units::volt_t iVoltage)
{
	mTurningMotor->SetVoltage(iVoltage);
}

wpi::math::SwerveModuleVelocity SwerveModule::getModuleVelocity()
{
	return mModuleVelocity;
}

wpi::math::SwerveModulePosition SwerveModule::getModulePosition()
{
	return mModulePosition;
}

wpi::math::Rotation2d SwerveModule::getTurningRotation() const
{
	return wpi::math::Rotation2d(getTurningPosition());
}

wpi::units::radian_t SwerveModule::getTurningPosition() const
{
	return wpi::units::turn_t(mTurningEncoder->GetPosition().Get() / ModuleConstants::kTurningGearRatio);
}

wpi::units::radians_per_second_t SwerveModule::getTurningVelocity() const
{
	return wpi::units::revolutions_per_minute_t(mTurningEncoder->GetVelocity().Get() / ModuleConstants::kTurningGearRatio);
}

wpi::units::meter_t SwerveModule::getDrivingPosition() const
{
	return ModuleConstants::kWheelPerimeter * mDrivingEncoder->GetPosition().Get() / ModuleConstants::kDrivingGearRatio;
}

wpi::units::meters_per_second_t SwerveModule::getDrivingVelocity() const
{
	return ModuleConstants::kWheelPerimeter * (mDrivingEncoder->GetVelocity().Get() / 1_s) / ModuleConstants::kDrivingGearRatio ;
}

void SwerveModule::seedEncoder()
{
	mTurningEncoder->SetPosition(mTurningAbsoluteEncoder->GetPosition().Get() * 2 * std::numbers::pi);
}

void SwerveModule::refreshModule()
{
	mModuleVelocity = wpi::math::SwerveModuleVelocity{getDrivingVelocity(), getTurningPosition()};
	mModulePosition = wpi::math::SwerveModulePosition{getDrivingPosition(), getTurningPosition()};
}

void SwerveModule::LogTo(wpi::telemetry::TelemetryTable& table) const
{
	table.Log("turning velocity", getTurningVelocity());
	table.Log("turning position", getTurningPosition());
	table.Log("driving velocity", getDrivingVelocity());
	table.Log("driving position", getDrivingPosition());
}
