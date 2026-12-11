package frc.robot.subsystems;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Optional;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.util.PathPlannerLogging;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.studica.frc.AHRS;

import edu.wpi.first.hal.FRCNetComm.tInstances;
import edu.wpi.first.hal.FRCNetComm.tResourceType;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.DriveConstants;
import frc.robot.utils.PPHolonomicDriveControllerCustom;

public class ARKAS_PID_TESTING extends SubsystemBase {

PIDController ArkasPIDCONTROLLER;
SparkMax m_testMotor;
SparkMaxConfig m_testMotorConfig;
SparkClosedLoopController m_testMotorClosedLoopController;
SimpleMotorFeedforward m_testMotorFeedforward;
NetworkTableInstance m_networkTableInstance;

public ARKAS_PID_TESTING() {
    ArkasPIDCONTROLLER = new PIDController(Constants.ARKAS_PID_TESTING.Amotorkp,Constants.ARKAS_PID_TESTING.AmotorKi,Constants.ARKAS_PID_TESTING.AmotorKd);
    m_testMotor = new SparkMax(Constants.ARKAS_PID_TESTING.Amotor, MotorType.kBrushless);
    m_testMotorConfig = new SparkMaxConfig();
    m_testMotorClosedLoopController = m_testMotor.getClosedLoopController();
    m_testMotorFeedforward = new SimpleMotorFeedforward(1, 1, 1);
    m_testMotorConfig.idleMode(IdleMode.kBrake);
    m_testMotorConfig.smartCurrentLimit(40);
    m_testMotorConfig.closedLoopRampRate(0.1);
    m_testMotorConfig.closedLoop.maxMotion.allowedProfileError(10);
    m_testMotor.configure(m_testMotorConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);

}

public void reachSpeed(double Velocity) {
    m_testMotorClosedLoopController.setSetpoint(Velocity, ControlType.kVelocity, m_testMotorClosedLoopController.getSelectedSlot(), m_testMotorFeedforward.calculate(Velocity));
    
}

public void reachTestSpeed(double testVelocity) {
    m_testMotor.set(testVelocity);
}
//
public void stopMotor(){
    m_testMotor.stopMotor();
}

}