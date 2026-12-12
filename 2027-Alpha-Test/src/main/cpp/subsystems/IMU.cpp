// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "subsystems/IMU.hpp"

#include "Constants.hpp"

IMU::IMU()
{
	mIMU = new ctre::phoenix6::hardware::Pigeon2{CANid::kIMUPigeonID, ctre::phoenix6::CANBus{wpi::CANPort::CAN_D0}};
	mSimIMU = &mIMU->GetSimState();
}

void IMU::advanceSimulation(wpi::units::radians_per_second_t iYawVelocity)
{
	mSimIMU->SetAngularVelocityX(0_rad_per_s);
	mSimIMU->SetAngularVelocityY(0_rad_per_s);
	mSimIMU->AddYaw(iYawVelocity * 0.02_s);
	mSimIMU->SetAngularVelocityZ(iYawVelocity);
}

wpi::math::Rotation2d IMU::getRotation2d()
{
	return mIMU->GetRotation2d();
}

wpi::units::degree_t IMU::getAngleYaw()
{
	return mIMU->GetYaw().GetValue();
}

wpi::units::degrees_per_second_t IMU::getYawRate()
{
	return mIMU->GetAngularVelocityZWorld().GetValue();
}

void IMU::reset()
{
	mIMU->Reset();
}

void IMU::setAngleYaw(wpi::units::degree_t iAngle)
{
	mIMU->SetYaw(iAngle);
}

void IMU::LogTo(wpi::telemetry::TelemetryTable& table) const
{
	table.Log("rotation", mIMU->GetYaw().GetValue());
	table.Log("angular velocity", mIMU->GetYaw().GetValue());
}
