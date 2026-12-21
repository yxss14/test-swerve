package frc.robot;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;


public final class Constants {
  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
    public static final double kDeadband = 0.07;
  }

  public static final class SwerveConstants {

    //Rotor IDs
    public static final int kLeftFrontRotorID = 4;
    public static final int kRightFrontRotorID = 2;
    public static final int kLeftRearRotorID = 6;
    public static final int kRightRearRotorID = 8;

    //Throttle IDs
    public static final int kLeftFrontThrottleID = 3;
    public static final int kRightFrontThrottleID = 1;
    public static final int kLeftRearThrottleID = 5;
    public static final int kRightRearThrottleID = 7;

    //rotor Cancoder IDs
    public static final int kLeftFrontCANCoderID = 10;
    public static final int kRightFrontCANCoderID = 9;
    public static final int kLeftRearCANCoderID = 11;
    public static final int kRightRearCANCoderID = 12;

    // IMU ID
    public static final int kImuID = 13;

    // Rotor encoder & motor inversion
    public static final SensorDirectionValue kRotorEncoderDirection = SensorDirectionValue.CounterClockwise_Positive;
    public static final InvertedValue kRotorMotorInversion = InvertedValue.CounterClockwise_Positive;
    



    // recommand to adjust
    
    public static TalonFXConfiguration ThrottleMotorConfig(boolean inverted) {
      TalonFXConfiguration config = new TalonFXConfiguration();
      
      config.MotorOutput.Inverted = inverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
      config.MotorOutput.NeutralMode = NeutralModeValue.Brake;

      config.Slot0.kP = 0.1;
      config.Slot0.kI = 0.0;
      config.Slot0.kD = 0.0;
      config.Slot0.kV = 0.0;

      return config;
    }

    public static TalonFXConfiguration RotorMotorConfig(boolean inverted) {
      TalonFXConfiguration config = new TalonFXConfiguration();
      
      config.MotorOutput.Inverted = inverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
      config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
      config.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RotorSensor;
      
      config.Slot0.kP = 0.1;
      config.Slot0.kI = 0.0;
      config.Slot0.kD = 0.0;
      config.Slot0.kV = 0.0;

      return config;
    }

    public static CANcoderConfiguration RotorEncoderConfig(double offset) {
      CANcoderConfiguration config = new CANcoderConfiguration();
      
      config.MagnetSensor.MagnetOffset = offset;
      config.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
      config.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5;
      
      return config;
    }




    // Rotor encoder 偏移量
    // 【注意】單位是「圈 (rotations)」，範圍 [-1, 1]，不是角度！
    // 校正方式：把四顆輪子擺正朝前，在 Phoenix Tuner X 讀 CANcoder Absolute Position，填入「負的」讀值。
    public static final double kLeftFrontRotorOffset = 0.276123;
    public static final double kRightFrontRotorOffset = -0.050781;
    public static final double kLeftRearRotorOffset = 0.439941;
    public static final double kRightRearRotorOffset = 0.283447;

    // 【修正】原本四個模組座標都是 (0, 0)，kinematics 會無法計算（矩陣奇異 → NaN），機器人無法行駛或旋轉。
    // 座標以機器人中心為原點：+X 朝前、+Y 朝左。
    // TODO: 量測實際輪距 (左右輪中心距) 與軸距 (前後輪中心距)
    public static final double kTrackWidthMeters = 0.68;  // 左右輪中心距
    public static final double kWheelBaseMeters = 0.68;   // 前後輪中心距

    // 模組位置（順序：左前，右前，左後，右後）
    public static final Translation2d[] kModuleTranslations = {
      new Translation2d( kWheelBaseMeters / 2,  kTrackWidthMeters / 2), // 左前
      new Translation2d( kWheelBaseMeters / 2, -kTrackWidthMeters / 2), // 右前
      new Translation2d(-kWheelBaseMeters / 2,  kTrackWidthMeters / 2), // 左後
      new Translation2d(-kWheelBaseMeters / 2, -kTrackWidthMeters / 2)  // 右後
    };

    // Swerve kinematics（順序：左前，右前，左後，右後）
    public static final SwerveDriveKinematics kSwerveKinematics = new SwerveDriveKinematics(kModuleTranslations);

    // 機器人中心到最遠模組的距離
    public static final double kDriveBaseRadiusMeters = kModuleTranslations[0].getNorm();

    // Rotor PID constants
    // 【修正】kP 原本是 0，轉向馬達永遠輸出 0，輪子不會轉向。
    // 輸入單位是「度」，輸出是 -1~1 百分比，0.01 代表誤差 100 度時輸出 100%。TODO: 依實車調整
    public static final double kRotor_kP = 0.01;
    public static final double kRotor_kI = 0.0;
    public static final double kRotor_kD = 0.0;

    // Swerve 最大速度 / 加速度
    // 【注意】這裡應填馬達 100% 輸出時的「實際最高速度」，因為 throttle 使用開迴路 (speed / max) 輸出。
    // TODO: 實測或依 (馬達空轉轉速 / 齒輪比 * 輪周長 * 0.8) 估算
    public static final double kMaxVelocityMetersPerSecond = 4.5;
    public static final double kMaxAccelerationMetersPerSecond = 3.0;
    // 最大旋轉角速度 (rad/s)
    public static final double kMaxAngularVelocityRadPerSecond = kMaxVelocityMetersPerSecond / kDriveBaseRadiusMeters;

    // 輪徑
    // 【修正】原本是 0.0 → 速度/位置換算永遠是 0（或 NaN），odometry 完全失效。TODO: 量測（4 吋輪 = 0.1016 m）
    public static final double kWheelDiameterMeters = 0.1016;

    // Throttle 齒輪比率
    // （馬達轉動輪子一圈所需的圈數）
    // 【修正】原本是 0.0 → 下面 1/kThrottleGearRatio 會除以零。TODO: 依模組填寫（MK4i L2 = 6.75）
    public static final double kThrottleGearRatio = 6.75;

    // Throttle 速度轉換 Constant（馬達 rot/s → 輪子 m/s）
    public static final double
    kThrottleVelocityConversionFactor = (1 / kThrottleGearRatio) * kWheelDiameterMeters * Math.PI;

    // Throttle 位置轉換 Constant（馬達 rot → 輪子 m）
    public static final double
    kThrottlePositionConversionFactor = (1 / kThrottleGearRatio) * kWheelDiameterMeters * Math.PI;

    // PathPlanner RobotConfig 備援值（建議改用 PathPlanner GUI 的 Robot Config 設定）
    // TODO: 依實車修改
    public static final double kRobotMassKg = 50.0;
    public static final double kRobotMOI = 6.0;          // kg*m^2
    public static final double kWheelCOF = 1.0;          // 輪子摩擦係數
    public static final double kThrottleCurrentLimitAmps = 60.0;

    // Pathing PID constants
    // 【修正】PathPlanner 的 PPHolonomicDriveController 只有「平移」與「旋轉」兩組 PID，X/Y 共用同一組
    public static final double kPathingTranslation_kP = 5.0;
    public static final double kPathingTranslation_kI = 0.0;
    public static final double kPathingTranslation_kD = 0.0;

    public static final double kPathingTheta_kP = 5.0;
    public static final double kPathingTheta_kI = 0.0;
    public static final double kPathingTheta_kD = 0.0;

  }

  // Voltage compensation
  public static final double kVoltageCompensation = 12.0;

  // Controller port
  public static final int kControllerPort = 0;

  // 【修正】Phoenix 6 的 config apply timeout 單位是「秒」，原本 100. 代表等 100 秒，
  // CAN 裝置沒接上時機器人開機會卡住很久。改為 0.1 秒。
  public static final double kLongTimeoutSeconds = 0.1;

}
