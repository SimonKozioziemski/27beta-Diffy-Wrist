package first.robot.subsystems;

import org.wpilib.hardware.bus.CANPort;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.ClosedLoopGeneralConfigs;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.Slot1Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.mechanisms.DifferentialMotorConstants;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

public class SubsystemConstants {
    public static class DiffyWristConstants {
        //average axis is pivot
        public static final Slot0Configs averageGains = new Slot0Configs()
        .withKP(0).withKI(0).withKD(0)
        .withKG(0).withKS(0).withKV(0).withKA(0)
        .withGravityType(GravityTypeValue.Arm_Cosine);

        //difference axis is rotation
        public static final Slot1Configs differenceGains = new Slot1Configs()
        .withKP(30).withKI(0).withKD(0.1)
        .withKS(0.1).withKV(0.72);

        public static final double averageGearRatio = (34.0/15.0);
        public static final double differenceGearRatio = (34.0/15.0);

        public static final TalonFXConfiguration leaderInitConfigs = new TalonFXConfiguration()
        .withMotorOutput(
            new MotorOutputConfigs()
            .withNeutralMode(NeutralModeValue.Brake)
        )
        .withCurrentLimits(
            new CurrentLimitsConfigs()
            .withStatorCurrentLimit(80)
            .withStatorCurrentLimitEnable(true)
        )
        .withFeedback(
            new FeedbackConfigs()
            .withSensorToMechanismRatio(averageGearRatio)
        )
        .withClosedLoopGeneral(
            new ClosedLoopGeneralConfigs()
            // differential wrist is continuous on the difference axis
            .withDifferentialContinuousWrap(true)
        )
        .withSlot0(averageGains)
        .withSlot1(differenceGains)
        .withMotionMagic(
            new MotionMagicConfigs()
                .withMotionMagicCruiseVelocity(10)
                .withMotionMagicAcceleration(10)
        );

        public static final TalonFXConfiguration followerInitConfigs = new TalonFXConfiguration()
        .withFeedback(
            new FeedbackConfigs()
            .withSensorToMechanismRatio(averageGearRatio)
        );
        
        public static final DifferentialMotorConstants<TalonFXConfiguration> differentialConstants =
            new DifferentialMotorConstants<TalonFXConfiguration>()
                .withLeaderId(20)
                .withFollowerId(21)
                .withAlignment(MotorAlignmentValue.Opposed)
                .withSensorToDifferentialRatio(differenceGearRatio)
                .withClosedLoopRate(200.0)
                .withLeaderInitialConfigs(leaderInitConfigs)
                .withFollowerInitialConfigs(followerInitConfigs)
                .withFollowerUsesCommonLeaderConfigs(true);
  }
}
