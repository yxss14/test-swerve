package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.Pigeon2;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.SwerveConstants;

public class SwerveSubsystem extends SubsystemBase {
    // Init IMU
    private final Pigeon2 mImu = new Pigeon2(SwerveConstants.kImuID);

    private final SwerveModule mLeftFrontModule;
    private final SwerveModule mRightFrontModule;
    private final SwerveModule mLeftRearModule;
    private final SwerveModule mRightRearModule;

    private final SwerveDriveOdometry mOdometry;

    public SwerveSubsystem() {

        // 實例化（instantiate）swerve module - 個代表機器上四個其一
        mLeftFrontModule = new SwerveModule(
            SwerveConstants.kLeftFrontThrottleID,
            SwerveConstants.kLeftFrontRotorID,
            SwerveConstants.kLeftFrontCANCoderID,
            SwerveConstants.kLeftFrontRotorOffset,
            false,
            true
        );

        mRightFrontModule = new SwerveModule(
            SwerveConstants.kRightFrontThrottleID,
            SwerveConstants.kRightFrontRotorID,
            SwerveConstants.kRightFrontCANCoderID,
            SwerveConstants.kRightFrontRotorOffset,
            false,
            true
        );

        mLeftRearModule = new SwerveModule(
            SwerveConstants.kLeftRearThrottleID,
            SwerveConstants.kLeftRearRotorID,
            SwerveConstants.kLeftRearCANCoderID,
            SwerveConstants.kLeftRearRotorOffset,
            false,
            true
        );

        mRightRearModule = new SwerveModule(
            SwerveConstants.kRightRearThrottleID,
            SwerveConstants.kRightRearRotorID,
            SwerveConstants.kRightRearCANCoderID,
            SwerveConstants.kRightRearRotorOffset,
            false,
            true
        );

        // 實例化（instantiate）測程法（odometry） - 用於追踪位置
        mOdometry = new SwerveDriveOdometry(
            SwerveConstants.kSwerveKinematics,
            getHeading(),
            getModulePositions()
        );

        // 【修正】PathPlannerLib 2025 起移除了 configureHolonomic / HolonomicPathFollowerConfig /
        // ReplanningConfig，原本也沒有 import PIDConstants 等類別 → 編譯錯誤。
        // 2026 版改用 AutoBuilder.configure(..., PPHolonomicDriveController, RobotConfig, ...)
        AutoBuilder.configure(
            this::getPose,                 // Robot pose supplier
            this::setPose,                 // Method to reset odometry (will be called if your auto has a starting pose)
            this::getRobotRelativeSpeeds,  // ChassisSpeeds supplier. MUST BE ROBOT RELATIVE
            (speeds, feedforwards) -> driveRobotRelative(speeds), // 以 ROBOT RELATIVE ChassisSpeeds 驅動
            new PPHolonomicDriveController(
                new PIDConstants(SwerveConstants.kPathingTranslation_kP, SwerveConstants.kPathingTranslation_kI, SwerveConstants.kPathingTranslation_kD),
                new PIDConstants(SwerveConstants.kPathingTheta_kP, SwerveConstants.kPathingTheta_kI, SwerveConstants.kPathingTheta_kD)
            ),
            loadRobotConfig(),
            () -> {
                // Boolean supplier that controls when the path will be mirrored for the red alliance
                // This will flip the path being followed to the red side of the field.
                // THE ORIGIN WILL REMAIN ON THE BLUE SIDE
                var alliance = DriverStation.getAlliance();
                if (alliance.isPresent()) {
                    return alliance.get() == DriverStation.Alliance.Red;
                }
                return false;
            },
            this // Reference to this subsystem to set requirements
        );
    }

    /**
     * 優先讀取 PathPlanner GUI 的 Robot Config（deploy/pathplanner/settings.json），
     * 讀不到時改用 Constants 裡的數值建立，避免機器人程式在開機時直接崩潰。
     */
    private static RobotConfig loadRobotConfig() {
        try {
            return RobotConfig.fromGUISettings();
        } catch (Exception e) {
            DriverStation.reportWarning(
                "PathPlanner settings.json 讀取失敗，改用 Constants 內的 RobotConfig: " + e.getMessage(), false);
            return new RobotConfig(
                SwerveConstants.kRobotMassKg,
                SwerveConstants.kRobotMOI,
                new ModuleConfig(
                    SwerveConstants.kWheelDiameterMeters / 2.0,
                    SwerveConstants.kMaxVelocityMetersPerSecond,
                    SwerveConstants.kWheelCOF,
                    DCMotor.getKrakenX60(1).withReduction(SwerveConstants.kThrottleGearRatio),
                    SwerveConstants.kThrottleCurrentLimitAmps,
                    1
                ),
                SwerveConstants.kModuleTranslations
            );
        }
    }

    @Override
    public void periodic() {
        // Updates odometry with current module state
        // 使用當前Swerve module狀態更新測程法（odometry）。
        mOdometry.update(getHeading(), getModulePositions());

        SmartDashboard.putNumber("Swerve/Heading (deg)", getHeading().getDegrees());
        SmartDashboard.putString("Swerve/Pose", getPose().toString());
    }

    /** 陀螺儀角度（逆時針為正） */
    public Rotation2d getHeading() {
        return mImu.getRotation2d();
    }

    /** 將目前車頭方向設為 0 度（場地導向用） */
    public void zeroHeading() {
        mImu.setYaw(0);
    }

    /**
     * Drives the swerve - Input range: [-1, 1]
     *
     * @param xSpeed percent power in the X direction (X 方向的功率百分比)
     * @param ySpeed percent power in the Y direction (Y 方向的功率百分比)
     * @param zSpeed percent power for rotation (旋轉的功率百分比)
     * @param fieldOriented configure robot movement style (設置機器運動方式) (field or robot oriented)
     */
    public void drive(double xSpeed, double ySpeed, double zSpeed, boolean fieldOriented) {
        // 【修正】把 [-1, 1] 的搖桿值換算成實際單位 (m/s, rad/s)，
        // 讓手動駕駛與 PathPlanner 使用同一套單位。
        double vx = xSpeed * SwerveConstants.kMaxVelocityMetersPerSecond;
        double vy = ySpeed * SwerveConstants.kMaxVelocityMetersPerSecond;
        double omega = zSpeed * SwerveConstants.kMaxAngularVelocityRadPerSecond;

        ChassisSpeeds speeds = fieldOriented
            // IMU 用於 Field Oriented Control
            ? ChassisSpeeds.fromFieldRelativeSpeeds(vx, vy, omega, getHeading())
            : new ChassisSpeeds(vx, vy, omega);

        setModuleStates(SwerveConstants.kSwerveKinematics.toSwerveModuleStates(speeds));
    }

    /**
     * Get current swerve module states
     * 輸出 4 個 Swerve Module 的當前狀態 modules
     *
     * @return swerve module states
     */
    public SwerveModuleState[] getModuleStates() {
        return new SwerveModuleState[] {
            mLeftFrontModule.getState(),
            mRightFrontModule.getState(),
            mLeftRearModule.getState(),
            mRightRearModule.getState()
        };
    }

    /**
     * Get current swerve module positions
     *
     * @return swerve module positions
     */
    public SwerveModulePosition[] getModulePositions() {
        return new SwerveModulePosition[] {
            mLeftFrontModule.getPosition(),
            mRightFrontModule.getPosition(),
            mLeftRearModule.getPosition(),
            mRightRearModule.getPosition()
        };
    }

    /**
     * Sets swerve module states
     * 設置 4 個 Swerve module 的狀態。
     *
     * @param desiredStates array of desired states, order: [leftFront, rightFront, leftRear, rightRear]
     *                      （【修正】原註解順序寫錯，實際順序要和 kinematics 一致：左前、右前、左後、右後）
     */
    public void setModuleStates(SwerveModuleState[] desiredStates) {
        // 【修正】原本用 1 當上限，等於把所有速度限制在 1 m/s；改用真正的最大速度 (m/s)
        SwerveDriveKinematics.desaturateWheelSpeeds(desiredStates, SwerveConstants.kMaxVelocityMetersPerSecond);
        mLeftFrontModule.setState(desiredStates[0]);
        mRightFrontModule.setState(desiredStates[1]);
        mLeftRearModule.setState(desiredStates[2]);
        mRightRearModule.setState(desiredStates[3]);
    }

    public ChassisSpeeds getRobotRelativeSpeeds() {
        return SwerveConstants.kSwerveKinematics.toChassisSpeeds(getModuleStates());
    }

    public void driveRobotRelative(ChassisSpeeds speeds) {
        setModuleStates(SwerveConstants.kSwerveKinematics.toSwerveModuleStates(speeds));
    }

    /**
     * Get predicted pose
     * 獲取機器人的當前位置
     *
     * @return pose
     */
    public Pose2d getPose() {
        return mOdometry.getPoseMeters();
    }

    /**
     * Set robot pose
     * 將測程法（odometry）位置設置為給與的 x、y、位置和角度
     *
     * @param pose robot pose
     */
    public void setPose(Pose2d pose) {
        mOdometry.resetPosition(getHeading(), getModulePositions(), pose);
    }
}
