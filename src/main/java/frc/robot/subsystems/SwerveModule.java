package frc.robot.subsystems;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.robot.Constants;
import frc.robot.Constants.SwerveConstants;

public class SwerveModule {

    // 初始化 Rotor & throttle & Encoder & PID
    private final TalonFX mRotor;      // 轉向馬達（控制輪子方向）
    private final TalonFX mThrottle;   // 驅動馬達（控制輪子轉速）
    private final CANcoder mRotorEncoder;
    private final PIDController mRotorPID;

    /**
     * constructor for SwerveModule
     * @param throttleID 驅動馬達 ID
     * @param rotorID 轉向馬達 ID
     * @param rotorEncoderID CANcoder ID
     * @param rotorOffsetRotations CANcoder 偏移量，【注意】Phoenix 6 的 MagnetOffset 單位是「圈 (rotations)」，
     *                             範圍 [-1, 1]，不是角度。原本參數名稱 rotorOffsetAngleDeg 容易誤導。
     * @param throttleInverted 驅動馬達是否反向
     * @param rotorInverted 轉向馬達是否反向
     */
    public SwerveModule(int throttleID, int rotorID, int rotorEncoderID, double rotorOffsetRotations, boolean throttleInverted, boolean rotorInverted) {
        // instantiate motors and encoder
        mThrottle = new TalonFX(throttleID);
        mRotor = new TalonFX(rotorID);
        mRotorEncoder = new CANcoder(rotorEncoderID);

        // apply configs
        mRotor.getConfigurator().apply(SwerveConstants.RotorMotorConfig(rotorInverted));
        mThrottle.getConfigurator().apply(SwerveConstants.ThrottleMotorConfig(throttleInverted));
        mRotorEncoder.getConfigurator().apply(SwerveConstants.RotorEncoderConfig(rotorOffsetRotations));

        // apply parameters to PID controller
        mRotorPID = new PIDController(
            SwerveConstants.kRotor_kP,
            SwerveConstants.kRotor_kI,
            SwerveConstants.kRotor_kD
        );

        // ContinuousInput will consider min and max as the same point, automatically calculating the shortest path to the setpoint
        mRotorPID.enableContinuousInput(-180, 180);
    }

    /** get current rotor angle from  */
    private Rotation2d getAngle() {
        return Rotation2d.fromRotations(mRotorEncoder.getAbsolutePosition().getValueAsDouble());
    }

    // Return current state of module
    // @return module state
    public SwerveModuleState getState() {
        double throttleVelocity = mThrottle.getVelocity().getValueAsDouble() * SwerveConstants.kThrottleVelocityConversionFactor;
        return new SwerveModuleState(throttleVelocity, getAngle());
    }

    // Return current position of module
    // @return module position
    public SwerveModulePosition getPosition() {
        double throttlePosition = mThrottle.getPosition().getValueAsDouble() * SwerveConstants.kThrottlePositionConversionFactor;
        return new SwerveModulePosition(throttlePosition, getAngle());
    }

    // Set module state
    // @param state module state
    public void setState(SwerveModuleState state) {
        Rotation2d currentAngle = getAngle();

        // 【修正】static SwerveModuleState.optimize(...) 已被標為 deprecated，改用實例方法 optimize()
        // 優化狀態，使轉向馬達不必旋轉超過 90 度來獲得目標的角度
        state.optimize(currentAngle);
        // 輪子還沒轉到位時降低速度，減少側滑
        state.cosineScale(currentAngle);

        // 通過比較目前角度與目標角度來用 PID 控制器計算轉向馬達所需的輸出
        double rotorOutput = mRotorPID.calculate(currentAngle.getDegrees(), state.angle.getDegrees());
        mRotor.set(MathUtil.clamp(rotorOutput, -1.0, 1.0));

        // 【修正】TalonFX.set() 接受的是 -1 ~ 1 的百分比輸出，不是 m/s，
        // 必須除以最大速度換算成百分比；否則 PathPlanner 給 2 m/s 時馬達會直接全速。
        mThrottle.set(state.speedMetersPerSecond / SwerveConstants.kMaxVelocityMetersPerSecond);
    }

    /** 停止模組 */
    public void stop() {
        mRotor.stopMotor();
        mThrottle.stopMotor();
    }
}
